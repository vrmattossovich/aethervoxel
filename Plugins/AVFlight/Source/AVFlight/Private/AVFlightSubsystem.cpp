// Copyright AetherVoxel. All rights reserved.

#include "AVFlightSubsystem.h"
#include "AVAircraft.h"
#include "AVFlightModule.h"
#include "AVFlightMovementComponent.h"
#include "Contracts/AVEnvironmentQuery.h"
#include "Contracts/AVInteractable.h"
#include "Services/AVServiceRegistry.h"
#include "Engine/Engine.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "GameFramework/Pawn.h"
#include "GameFramework/PlayerController.h"
#include "HAL/IConsoleManager.h"

static TAutoConsoleVariable<int32> CVarFlightAutoSpawn(
	TEXT("AV.Flight.AutoSpawn"), 1,
	TEXT("1 = spawn an aircraft next to the player once the terrain under them has collision."));

static TAutoConsoleVariable<FString> CVarFlightAircraftClass(
	TEXT("AV.Flight.AircraftClass"), TEXT("/Game/AVFlight/BP_AVAircraft.BP_AVAircraft_C"),
	TEXT("Aircraft class to spawn. Falls back to the native AAVAircraft if it does not load."));

static FAutoConsoleCommandWithWorld GAVFlightSpawnCmd(
	TEXT("AV.Flight.Spawn"),
	TEXT("Spawn (or move) the aircraft next to the player."),
	FConsoleCommandWithWorldDelegate::CreateLambda([](UWorld* World)
	{
		if (UAVFlightSubsystem* Flight = UAVFlightSubsystem::Get(World))
		{
			if (!Flight->SpawnNearPlayer())
			{
				UE_LOG(LogAVFlight, Warning, TEXT("AV.Flight.Spawn: no flat, clear ground with collision near the player yet."));
			}
		}
	}));

static FAutoConsoleCommandWithWorld GAVFlightRepairCmd(
	TEXT("AV.Flight.Repair"),
	TEXT("Clear a crash, refuel and stand the nearest aircraft upright."),
	FConsoleCommandWithWorldDelegate::CreateLambda([](UWorld* World)
	{
		if (UAVFlightSubsystem* Flight = UAVFlightSubsystem::Get(World))
		{
			if (AAVAircraft* Aircraft = Flight->FindNearestAircraft())
			{
				Aircraft->Repair();
			}
		}
	}));

static FAutoConsoleCommandWithWorld GAVFlightBoardCmd(
	TEXT("AV.Flight.Board"),
	TEXT("Board the nearest aircraft from wherever the player stands (tests, soak runs)."),
	FConsoleCommandWithWorldDelegate::CreateLambda([](UWorld* World)
	{
		UAVFlightSubsystem* Flight = UAVFlightSubsystem::Get(World);
		AAVAircraft* Aircraft = Flight ? Flight->FindNearestAircraft() : nullptr;
		APlayerController* PC = World ? World->GetFirstPlayerController() : nullptr;
		APawn* Pawn = PC ? PC->GetPawn() : nullptr;
		if (!Aircraft || !Pawn || Pawn == Aircraft)
		{
			UE_LOG(LogAVFlight, Warning, TEXT("AV.Flight.Board: needs a walking player and an aircraft (AV.Flight.Spawn)."));
			return;
		}
		if (!IAVInteractable::Execute_CanInteract(Aircraft, Pawn))
		{
			UE_LOG(LogAVFlight, Warning, TEXT("AV.Flight.Board: %s cannot be boarded now."), *Aircraft->GetName());
			return;
		}
		IAVInteractable::Execute_Interact(Aircraft, Pawn, EAVInteractionPhase::Pressed);
		UE_LOG(LogAVFlight, Log, TEXT("AV.Flight.Board: %s %s."), *Aircraft->GetName(), Aircraft->IsOccupied() ? TEXT("boarded") : TEXT("refused"));
	}));

UAVFlightSubsystem* UAVFlightSubsystem::Get(const UObject* WorldContext)
{
	const UWorld* World = GEngine ? GEngine->GetWorldFromContextObject(WorldContext, EGetWorldErrorMode::ReturnNull) : nullptr;
	return World ? World->GetSubsystem<UAVFlightSubsystem>() : nullptr;
}

bool UAVFlightSubsystem::DoesSupportWorldType(const EWorldType::Type WorldType) const
{
	return WorldType == EWorldType::Game || WorldType == EWorldType::PIE;
}

TStatId UAVFlightSubsystem::GetStatId() const
{
	RETURN_QUICK_DECLARE_CYCLE_STAT(UAVFlightSubsystem, STATGROUP_Tickables);
}

UClass* UAVFlightSubsystem::ResolveAircraftClass() const
{
	const FString Path = CVarFlightAircraftClass.GetValueOnGameThread();
	if (!Path.IsEmpty())
	{
		if (UClass* Cls = LoadClass<AAVAircraft>(nullptr, *Path, nullptr, LOAD_Quiet | LOAD_NoWarn))
		{
			return Cls;
		}
	}
	return AAVAircraft::StaticClass();
}

AAVAircraft* UAVFlightSubsystem::FindNearestAircraft() const
{
	const APlayerController* PC = GetWorld()->GetFirstPlayerController();
	const FVector From = PC && PC->GetPawn() ? PC->GetPawn()->GetActorLocation() : FVector::ZeroVector;
	AAVAircraft* Best = nullptr;
	double BestD = TNumericLimits<double>::Max();
	for (TActorIterator<AAVAircraft> It(GetWorld()); It; ++It)
	{
		const double D = FVector::DistSquared(From, It->GetActorLocation());
		if (D < BestD)
		{
			BestD = D;
			Best = *It;
		}
	}
	return Best;
}

bool UAVFlightSubsystem::FindSpot(const APawn& Pawn, FVector& OutLocation, FQuat& OutRotation) const
{
	UWorld* World = GetWorld();
	FVector Up = Pawn.GetActorUpVector();
	if (const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(World))
	{
		if (const IAVEnvironmentQuery* Env = Registry->Get<IAVEnvironmentQuery>())
		{
			const FVector G = Env->QueryEnvironment(Pawn.GetActorLocation()).Gravity;
			if (!G.IsNearlyZero())
			{
				Up = -G.GetSafeNormal();
			}
		}
	}
	FVector Fwd = FVector::VectorPlaneProject(Pawn.GetActorForwardVector(), Up).GetSafeNormal();
	if (Fwd.IsNearlyZero())
	{
		Fwd = FVector::VectorPlaneProject(FVector::ForwardVector, Up).GetSafeNormal();
	}
	const FVector Right = FVector::CrossProduct(Up, Fwd);

	FCollisionObjectQueryParams Objects;
	Objects.AddObjectTypesToQuery(ECC_WorldStatic);
	Objects.AddObjectTypesToQuery(ECC_WorldDynamic);
	FCollisionQueryParams Params(SCENE_QUERY_STAT(AVFlightSpawn), false, &Pawn);
	if (Spawned.IsValid())
	{
		Params.AddIgnoredActor(Spawned.Get());
	}

	const double RestingHeightUU = AV::Flight::RestingHeight(AV::Flight::MakeLightSportSpec(), 9.81) * 100.0;

	// Ground under a point: hit, and flat enough to roll on.
	auto Ground = [&](const FVector& Near, FHitResult& Hit, double MinFlatness)
	{
		const FVector Top = Near + Up * 3000.0;
		return World->LineTraceSingleByObjectType(Hit, Top, Top - Up * 8000.0, Objects, Params)
			&& FVector::DotProduct(Hit.ImpactNormal, Up) >= MinFlatness;
	};
	// Anything solid (terrain bumps, trees, rocks) in a 10 m slice of the airframe's swept volume,
	// from 0.4 m above the local ground to 3.4 m: wings sit ~0.8 m up, the fin tops out near 2.9 m.
	const FVector SliceHalf(500.0, 600.0, 150.0);
	auto SliceBlocked = [&](const FVector& GroundPoint, const FQuat& Rot)
	{
		return World->OverlapAnyTestByObjectType(GroundPoint + Up * 190.0, Rot, Objects, FCollisionShape::MakeBox(SliceHalf), Params);
	};

	constexpr int32 CorridorSlices = 12;      // 10 m each: a 120 m clear take-off run ahead
	constexpr double SliceLength = 1000.0;
	double BestScore = -1.0;
	int32 BestClear = -1;

	// Rings from 25 m out to 180 m; at each candidate try eight headings, the player's facing first.
	for (const double Radius : {2500.0, 4000.0, 6000.0, 9000.0, 13000.0, 18000.0})
	{
		for (int32 I = 0; I < 16; ++I)
		{
			const double A = I * (UE_DOUBLE_PI * 2.0 / 16.0);
			const FVector Offset = Right * (FMath::Cos(A) * Radius) + Fwd * (FMath::Sin(A) * Radius);
			FHitResult Hit;
			if (!Ground(Pawn.GetActorLocation() + Offset, Hit, 0.97))
			{
				continue;
			}
			for (int32 H = 0; H < 8; ++H)
			{
				const FVector Heading = Fwd.RotateAngleAxis(H * 45.0, Up);
				const FQuat Rot = FRotationMatrix::MakeFromXZ(Heading, Up).ToQuat();
				if (SliceBlocked(Hit.ImpactPoint, Rot))
				{
					continue; // the airframe itself does not fit here
				}
				int32 ClearSlices = 0;
				for (int32 K = 1; K <= CorridorSlices; ++K)
				{
					FHitResult G;
					const FVector Ahead = Hit.ImpactPoint + Heading * (K * SliceLength);
					if (!Ground(Ahead, G, 0.95) || FMath::Abs(FVector::DotProduct(G.ImpactPoint - Hit.ImpactPoint, Up)) > 300.0
						|| SliceBlocked(G.ImpactPoint, Rot))
					{
						break;
					}
					++ClearSlices;
				}
				const double Score = ClearSlices * 10.0 + FVector::DotProduct(Hit.ImpactNormal, Up) - Radius * 1e-5;
				if (Score > BestScore)
				{
					BestScore = Score;
					BestClear = ClearSlices;
					OutLocation = Hit.ImpactPoint + Up * (RestingHeightUU + 30.0);
					OutRotation = Rot;
				}
				if (ClearSlices == CorridorSlices)
				{
					UE_LOG(LogAVFlight, Log, TEXT("Spawn site %.0f m from the player with a clear %d m take-off run"), Radius / 100.0, ClearSlices * 10);
					return true;
				}
			}
		}
	}
	if (BestScore >= 0.0)
	{
		UE_LOG(LogAVFlight, Log, TEXT("Spawn site: no fully clear run found; best has %d m of clear ground ahead"), BestClear * 10);
		return true;
	}
	return false;
}

bool UAVFlightSubsystem::SpawnNearPlayer()
{
	UWorld* World = GetWorld();
	const APlayerController* PC = World ? World->GetFirstPlayerController() : nullptr;
	const APawn* Pawn = PC ? PC->GetPawn() : nullptr;
	if (!Pawn || Pawn->IsA<AAVAircraft>())
	{
		return false;
	}
	FVector Location;
	FQuat Rotation;
	if (!FindSpot(*Pawn, Location, Rotation))
	{
		return false;
	}

	if (AAVAircraft* Existing = Spawned.Get())
	{
		if (!Existing->IsOccupied())
		{
			Existing->Repair();
			Existing->SetActorLocationAndRotation(Location, Rotation, false, nullptr, ETeleportType::TeleportPhysics);
			Existing->GetFlightMovement()->Velocity = FVector::ZeroVector;
			Existing->GetFlightMovement()->ResetFromActor(false);
			return true;
		}
	}

	FActorSpawnParameters SpawnParams;
	SpawnParams.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
	AAVAircraft* Aircraft = World->SpawnActor<AAVAircraft>(ResolveAircraftClass(), Location, Rotation.Rotator(), SpawnParams);
	if (!Aircraft)
	{
		return false;
	}
	Spawned = Aircraft;
	UE_LOG(LogAVFlight, Log, TEXT("Spawned %s %.0f m from the player"), *Aircraft->GetName(), FVector::Dist(Location, Pawn->GetActorLocation()) / 100.0);
	return true;
}

void UAVFlightSubsystem::Tick(float DeltaTime)
{
	if (bAutoSpawnDone || CVarFlightAutoSpawn.GetValueOnGameThread() == 0)
	{
		return;
	}
	const APlayerController* PC = GetWorld()->GetFirstPlayerController();
	const APawn* Pawn = PC ? PC->GetPawn() : nullptr;
	if (!Pawn || Pawn->IsA<AAVAircraft>())
	{
		StillSeconds = 0.0f;
		return;
	}
	// The player is placed and the terrain has collision once it stops falling.
	StillSeconds = Pawn->GetVelocity().Size() < 50.0 ? StillSeconds + DeltaTime : 0.0f;
	RetrySeconds -= DeltaTime;
	if (StillSeconds < 2.0f || RetrySeconds > 0.0f)
	{
		return;
	}
	if (TActorIterator<AAVAircraft>(GetWorld()))
	{
		bAutoSpawnDone = true; // a level-placed aircraft already exists
		return;
	}
	if (SpawnNearPlayer())
	{
		bAutoSpawnDone = true;
	}
	else
	{
		RetrySeconds = 1.0f;
	}
}
