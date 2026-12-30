// Copyright AetherVoxel. All rights reserved.

#include "AVSaucerSubsystem.h"
#include "AVAircraft.h"
#include "AVRocket.h"
#include "AVFlightModule.h"
#include "AVFlightSubsystem.h"
#include "AVSaucer.h"
#include "AVSaucerMovementComponent.h"
#include "AVNaniteTwins.h"
#include "AVCoreConversions.h"
#include "Contracts/AVEnvironmentQuery.h"
#include "Contracts/AVInteractable.h"
#include "Contracts/AVPlanetSurface.h"
#include "Contracts/AVWaterQuery.h"
#include "Debug/AVDebugSubsystem.h"
#include "Frames/AVFrameAnchorComponent.h"
#include "Frames/AVFrameSubsystem.h"
#include "Pure/AVParking.h"
#include "Pure/AVGasGiantAtmosphere.h"
#include "Services/AVServiceRegistry.h"
#include "Services/AVStartHoldSubsystem.h"
#include "Time/AVUniversalClockSubsystem.h"

#include "Engine/Engine.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "GameFramework/Pawn.h"
#include "GameFramework/PlayerController.h"
#include "HAL/IConsoleManager.h"

static TAutoConsoleVariable<int32> CVarSaucerAutoSpawn(
	TEXT("AV.Saucer.AutoSpawn"), 1,
	TEXT("1 = place a gas-giant saucer next to the player once they stand still (once per session)."));

static TAutoConsoleVariable<FString> CVarSaucerClass(
	TEXT("AV.Saucer.Class"), TEXT("/Game/AVFlight/BP_AVSaucer.BP_AVSaucer_C"),
	TEXT("Class to spawn for the saucer (falls back to AAVSaucer)."));

static FAutoConsoleCommandWithWorld GAVSaucerSpawnCmd(TEXT("AV.Saucer.Spawn"), TEXT("Place the gas-giant saucer next to the player."),
	FConsoleCommandWithWorldDelegate::CreateLambda([](UWorld* World)
	{
		if (UAVSaucerSubsystem* S = World ? World->GetSubsystem<UAVSaucerSubsystem>() : nullptr) { S->SpawnNearPlayer(); }
	}));

static FAutoConsoleCommandWithWorld GAVSaucerRepairCmd(TEXT("AV.Saucer.Repair"), TEXT("New hull, full shield, upright: the nearest saucer."),
	FConsoleCommandWithWorldDelegate::CreateLambda([](UWorld* World)
	{
		UAVSaucerSubsystem* S = World ? World->GetSubsystem<UAVSaucerSubsystem>() : nullptr;
		if (AAVSaucer* Saucer = S ? (S->GetPilotedSaucer() ? S->GetPilotedSaucer() : S->FindNearestSaucer()) : nullptr)
		{
			Saucer->Repair();
		}
	}));

static FAutoConsoleCommandWithWorld GAVSaucerBoardCmd(TEXT("AV.Saucer.Board"), TEXT("Board the nearest saucer (on foot)."),
	FConsoleCommandWithWorldDelegate::CreateLambda([](UWorld* World)
	{
		UAVSaucerSubsystem* S = World ? World->GetSubsystem<UAVSaucerSubsystem>() : nullptr;
		AAVSaucer* Saucer = S ? S->FindNearestSaucer() : nullptr;
		APlayerController* PC = World ? World->GetFirstPlayerController() : nullptr;
		APawn* Pawn = PC ? PC->GetPawn() : nullptr;
		if (!Saucer || !Pawn || !Saucer->BoardPawn(Pawn))
		{
			UE_LOG(LogAVFlight, Warning, TEXT("AV.Saucer.Board: needs a saucer (AV.Saucer.Spawn) and the player on foot."));
		}
	}));

static FAutoConsoleCommandWithWorldAndArgs GAVSaucerDiveCmd(TEXT("AV.Saucer.Dive"),
	TEXT("AV.Saucer.Dive [km below the datum, default 10] [body, default CloudGiant] [shield 0/1]: put the piloted saucer inside a gas giant."),
	FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
	{
		if (UAVSaucerSubsystem* S = World ? World->GetSubsystem<UAVSaucerSubsystem>() : nullptr)
		{
			const double Km = Args.Num() > 0 ? FCString::Atod(*Args[0]) : 10.0;
			const FName Body = Args.Num() > 1 ? FName(*Args[1]) : FName(TEXT("CloudGiant"));
			const bool bShield = Args.Num() > 2 && FCString::Atoi(*Args[2]) != 0;
			S->Dive(Km, Body, bShield);
		}
	}));

static FAutoConsoleCommandWithWorld GAVSaucerSoakCmd(TEXT("AV.Saucer.Soak"),
	TEXT("Layer tour of CloudGiant with the piloted saucer (+5 .. -85 km must hold, -100 km bare must implode). Logs PASS/FAIL."),
	FConsoleCommandWithWorldDelegate::CreateLambda([](UWorld* World)
	{
		if (UAVSaucerSubsystem* S = World ? World->GetSubsystem<UAVSaucerSubsystem>() : nullptr) { S->StartSoak(); }
	}));

static AAVSaucer* PilotedSaucerFor(UWorld* World, const TCHAR* Cmd)
{
	UAVSaucerSubsystem* S = World ? World->GetSubsystem<UAVSaucerSubsystem>() : nullptr;
	AAVSaucer* Saucer = S ? S->GetPilotedSaucer() : nullptr;
	if (!Saucer)
	{
		UE_LOG(LogAVFlight, Warning, TEXT("%s: board a saucer first (AV.Saucer.Board)."), Cmd);
	}
	return Saucer;
}

static FAutoConsoleCommandWithWorld GAVSaucerRefitCmd(TEXT("AV.Saucer.Refit"), TEXT("What Z does in a wreck: a new hull, hovering where the wreck is, clear of ground and water."),
	FConsoleCommandWithWorldDelegate::CreateLambda([](UWorld* World)
	{
		if (AAVSaucer* Saucer = PilotedSaucerFor(World, TEXT("AV.Saucer.Refit")))
		{
			Saucer->Refit();
		}
	}));

static FAutoConsoleCommandWithWorldAndArgs GAVSaucerVectorCmd(TEXT("AV.Saucer.Vector"),
	TEXT("AV.Saucer.Vector <km/h>: Vector mode at that speed along the nose (0 = all stop and hold)."),
	FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
	{
		if (AAVSaucer* Saucer = PilotedSaucerFor(World, TEXT("AV.Saucer.Vector")))
		{
			Saucer->SetVectorSpeed(Args.Num() > 0 ? FCString::Atod(*Args[0]) / 3.6 : 0.0);
		}
	}));

static FAutoConsoleCommandWithWorld GAVSaucerHoldCmd(TEXT("AV.Saucer.Hold"), TEXT("All stop and hold position (Vector, setpoint 0)."),
	FConsoleCommandWithWorldDelegate::CreateLambda([](UWorld* World)
	{
		if (AAVSaucer* Saucer = PilotedSaucerFor(World, TEXT("AV.Saucer.Hold")))
		{
			Saucer->AllStop();
		}
	}));

static FAutoConsoleCommandWithWorldAndArgs GAVSaucerInputCmd(TEXT("AV.Saucer.Input"),
	TEXT("AV.Saucer.Input <Forward> <Strafe> <Yaw> <Collective> <Seconds>: scripted stick input (-1..1 each) for the boarded saucer; Station: collective = climb."),
	FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
	{
		AAVSaucer* Saucer = PilotedSaucerFor(World, TEXT("AV.Saucer.Input"));
		if (!Saucer || Args.Num() < 5)
		{
			return;
		}
		Saucer->SetScriptedInput(FCString::Atof(*Args[0]), FCString::Atof(*Args[1]), FCString::Atof(*Args[2]), FCString::Atof(*Args[3]), FCString::Atof(*Args[4]));
	}));

static FAutoConsoleCommandWithWorldAndArgs GAVSaucerHoverCmd(TEXT("AV.Saucer.Hover"),
	TEXT("AV.Saucer.Hover <HeightM> <Seconds>: climb or sink to that height above the ground and hold it (Station), scripted."),
	FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
	{
		AAVSaucer* Saucer = PilotedSaucerFor(World, TEXT("AV.Saucer.Hover"));
		if (!Saucer)
		{
			return;
		}
		Saucer->SetScriptedHover(Args.Num() > 0 ? FCString::Atod(*Args[0]) : 3.0, Args.Num() > 1 ? FCString::Atof(*Args[1]) : 20.0f);
	}));

static FAutoConsoleCommandWithWorld GAVSaucerExitCmd(TEXT("AV.Saucer.Exit"), TEXT("Leave the boarded saucer (onto the ground below, or into the air while hovering)."),
	FConsoleCommandWithWorldDelegate::CreateLambda([](UWorld* World)
	{
		if (AAVSaucer* Saucer = PilotedSaucerFor(World, TEXT("AV.Saucer.Exit")))
		{
			if (!Saucer->ExitSaucer(false))
			{
				Saucer->ExitSaucer(true);
			}
		}
	}));

static FAutoConsoleCommandWithWorldAndArgs GAVSaucerJumpCmd(TEXT("AV.Saucer.Jump"),
	TEXT("AV.Saucer.Jump [body]: open a wormhole and come out in front of body (default: the nav target)."),
	FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
	{
		if (AAVSaucer* Saucer = PilotedSaucerFor(World, TEXT("AV.Saucer.Jump")))
		{
			Saucer->StartWormholeJump(Args.Num() > 0 ? FName(*Args[0]) : NAME_None);
		}
	}));

static FAutoConsoleCommandWithWorldAndArgs GAVSaucerParkTestCmd(TEXT("AV.Saucer.ParkTest"),
	TEXT("AV.Saucer.ParkTest [Body=Moon]: parked saucer and aircraft stay on this body while the player visits Body and are back on return; then the saucer is flown through a wormhole to Body and back. Logs PASS/FAIL."),
	FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
	{
		if (UAVSaucerSubsystem* S = World ? World->GetSubsystem<UAVSaucerSubsystem>() : nullptr)
		{
			S->StartParkTest(Args.Num() > 0 ? FName(*Args[0]) : FName(TEXT("Moon")));
		}
	}));

static FAutoConsoleCommandWithWorld GAVSaucerJumpTourCmd(TEXT("AV.Saucer.JumpTour"),
	TEXT("Wormhole to every body, hold each, then a 32,400 km/h run and all stop. Logs PASS/FAIL."),
	FConsoleCommandWithWorldDelegate::CreateLambda([](UWorld* World)
	{
		if (UAVSaucerSubsystem* S = World ? World->GetSubsystem<UAVSaucerSubsystem>() : nullptr) { S->StartJumpTour(); }
	}));

namespace AVSaucerSubsystemLocal
{
	constexpr double SaucerPadRadius = 7.6;       // m: rim plus margin
	constexpr double SaucerPadTolerance = 1.2;    // m of height spread the legs can take
	constexpr double SaucerPadMinUp = 0.93;       // cos 21.6 deg
	constexpr double SaucerAircraftClearance = 25.0;
}

using namespace AVSaucerSubsystemLocal;

UAVSaucerSubsystem* UAVSaucerSubsystem::Get(const UObject* WorldContext)
{
	const UWorld* World = GEngine ? GEngine->GetWorldFromContextObject(WorldContext, EGetWorldErrorMode::ReturnNull) : nullptr;
	return World ? World->GetSubsystem<UAVSaucerSubsystem>() : nullptr;
}

bool UAVSaucerSubsystem::DoesSupportWorldType(const EWorldType::Type WorldType) const
{
	return WorldType == EWorldType::Game || WorldType == EWorldType::PIE;
}

TStatId UAVSaucerSubsystem::GetStatId() const
{
	RETURN_QUICK_DECLARE_CYCLE_STAT(UAVSaucerSubsystem, STATGROUP_Tickables);
}

void UAVSaucerSubsystem::OnWorldBeginPlay(UWorld& InWorld)
{
	Super::OnWorldBeginPlay(InWorld);
	if (UAVDebugSubsystem* Debug = InWorld.GetSubsystem<UAVDebugSubsystem>())
	{
		OverlayHandle = Debug->OnCollectOverlayLines.AddUObject(this, &UAVSaucerSubsystem::CollectOverlay);
	}
}

void UAVSaucerSubsystem::Deinitialize()
{
	if (UAVDebugSubsystem* Debug = GetWorld() ? GetWorld()->GetSubsystem<UAVDebugSubsystem>() : nullptr)
	{
		Debug->OnCollectOverlayLines.Remove(OverlayHandle);
	}
	Super::Deinitialize();
}

UClass* UAVSaucerSubsystem::ResolveSaucerClass() const
{
	const FString Path = CVarSaucerClass.GetValueOnGameThread();
	if (!Path.IsEmpty())
	{
		if (UClass* Cls = LoadClass<AAVSaucer>(nullptr, *Path, nullptr, LOAD_Quiet | LOAD_NoWarn))
		{
			return Cls;
		}
	}
	return AAVSaucer::StaticClass();
}

AAVSaucer* UAVSaucerSubsystem::FindNearestSaucer() const
{
	const APlayerController* PC = GetWorld()->GetFirstPlayerController();
	const FVector From = PC && PC->GetPawn() ? PC->GetPawn()->GetActorLocation() : FVector::ZeroVector;
	AAVSaucer* Best = nullptr;
	double BestD = TNumericLimits<double>::Max();
	for (TActorIterator<AAVSaucer> It(GetWorld()); It; ++It)
	{
		if (It->GetFrameAnchor() && It->GetFrameAnchor()->IsAway())
		{
			continue; // parked on another body
		}
		const double D = FVector::DistSquared(From, It->GetActorLocation());
		if (D < BestD)
		{
			BestD = D;
			Best = *It;
		}
	}
	return Best;
}

AAVSaucer* UAVSaucerSubsystem::GetPilotedSaucer() const
{
	const APlayerController* PC = GetWorld() ? GetWorld()->GetFirstPlayerController() : nullptr;
	return PC ? Cast<AAVSaucer>(PC->GetPawn()) : nullptr;
}

// --- Placement -----------------------------------------------------------------------------------

bool UAVSaucerSubsystem::TestPad(const FVector& Centre, const FVector& Up, double& OutGroundHeight) const
{
	const FVector E1 = FVector::VectorPlaneProject(FMath::Abs(Up.Z) < 0.9 ? FVector::UpVector : FVector::ForwardVector, Up).GetSafeNormal();
	const FVector E2 = FVector::CrossProduct(Up, E1);
	FCollisionObjectQueryParams Objects;
	Objects.AddObjectTypesToQuery(ECC_WorldStatic);
	Objects.AddObjectTypesToQuery(ECC_WorldDynamic);
	FCollisionQueryParams Params(SCENE_QUERY_STAT(AVSaucerPad), false);
	if (const APlayerController* PC = GetWorld()->GetFirstPlayerController())
	{
		Params.AddIgnoredActor(PC->GetPawn());
	}
	if (AAVSaucer* Old = Spawned.Get())
	{
		Params.AddIgnoredActor(Old);
	}

	// Never park in the sea or a lake: the ground trace finds the bed through the water surface,
	// which has no collision, so a flat shallow seabed would otherwise pass as a pad.
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	const IAVWaterQuery* Water = Registry ? Registry->Get<IAVWaterQuery>() : nullptr;

	double MinH = 1.0e9, MaxH = -1.0e9;
	auto Probe = [&](const FVector& At) -> bool
	{
		const FVector From = At + Up * (40.0 * AV::MetresToUU);
		const FVector To = At - Up * (60.0 * AV::MetresToUU);
		FHitResult Hit;
		if (!GetWorld()->LineTraceSingleByObjectType(Hit, From, To, Objects, Params) || Hit.bStartPenetrating)
		{
			return false;
		}
		if (FVector::DotProduct(Hit.ImpactNormal, Up) < SaucerPadMinUp)
		{
			return false; // steep: a slope, a rock face, a trunk
		}
		if (Water)
		{
			const FAVWaterSample W = Water->QueryWater(Hit.ImpactPoint + Up * (0.2 * AV::MetresToUU));
			if (W.bHasWater && W.MeanDepth > -0.3)
			{
				return false; // wet: under (or splash-close to) the water surface
			}
		}
		const double H = FVector::DotProduct(Hit.ImpactPoint - Centre, Up) * AV::UUToMetres;
		MinH = FMath::Min(MinH, H);
		MaxH = FMath::Max(MaxH, H);
		return MaxH - MinH <= SaucerPadTolerance;
	};
	if (!Probe(Centre))
	{
		return false;
	}
	for (const double Ring : {4.0, SaucerPadRadius})
	{
		for (int32 K = 0; K < 12; ++K)
		{
			const double A = (K + (Ring > 5.0 ? 0.5 : 0.0)) * (2.0 * PI / 12.0);
			const FVector At = Centre + (E1 * FMath::Cos(A) + E2 * FMath::Sin(A)) * (Ring * AV::MetresToUU);
			if (!Probe(At))
			{
				return false;
			}
		}
	}
	OutGroundHeight = MaxH;
	return true;
}

bool UAVSaucerSubsystem::FindPad(const APawn& Pawn, FVector& OutLocation, FQuat& OutRotation) const
{
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	if (!Frames)
	{
		return false;
	}
	const FVector P = Pawn.GetActorLocation();
	const AV::DVec3 UpD = Frames->EngineToFrameLocal(P).Normalized();
	const FVector Up(UpD.X, UpD.Y, UpD.Z);
	const FVector E1 = FVector::VectorPlaneProject(Pawn.GetActorForwardVector(), Up).GetSafeNormal();
	const FVector E2 = FVector::CrossProduct(Up, E1);
	const double Rest = AV::Saucer::RestingHeight(AV::Saucer::MakeGasGiantSaucerSpec(), 9.81);

	TArray<FVector> Aircraft;
	for (TActorIterator<AAVAircraft> It(GetWorld()); It; ++It)
	{
		if (!(It->GetFrameAnchor() && It->GetFrameAnchor()->IsAway()))
		{
			Aircraft.Add(It->GetActorLocation()); // one waiting on another body is not here
		}
	}
	for (double R = 20.0; R <= 90.0; R += 10.0)
	{
		const int32 Headings = 16;
		for (int32 K = 0; K < Headings; ++K)
		{
			const double A = (K + 0.5 * FMath::Fmod(R / 10.0, 2.0)) * (2.0 * PI / Headings);
			const FVector Dir = E1 * FMath::Cos(A) + E2 * FMath::Sin(A);
			const FVector C = P + Dir * (R * AV::MetresToUU);
			if (AV::Parking::InWalkingLane(R, A))
			{
				continue; // in view, but not in the way
			}
			bool bNearAircraft = false;
			for (const FVector& Ac : Aircraft)
			{
				bNearAircraft |= FVector::Dist(Ac, C) < SaucerAircraftClearance * AV::MetresToUU;
			}
			double Ground = 0.0;
			if (bNearAircraft || !TestPad(C, Up, Ground))
			{
				continue;
			}
			OutLocation = C + Up * ((Ground + Rest + 0.15) * AV::MetresToUU);
			// Face back toward the player: the boarding side (the exit point is behind the dome).
			OutRotation = FRotationMatrix::MakeFromXZ(-Dir, Up).ToQuat();
			return true;
		}
	}
	return false;
}

bool UAVSaucerSubsystem::PlaceSaucer(const FVector& Location, const FQuat& Rotation, bool bAirborne, const FString& Why)
{
	AAVSaucer* Saucer = Spawned.Get();
	if (Saucer && Saucer->GetFrameAnchor() && Saucer->GetFrameAnchor()->IsAway())
	{
		Saucer = nullptr; // the last one waits on another body: this one is new
	}
	if (Saucer && Saucer->IsOccupied())
	{
		UE_LOG(LogAVFlight, Warning, TEXT("AV.Saucer.Spawn: the saucer is being flown."));
		return false;
	}
	if (!Saucer)
	{
		FActorSpawnParameters Params;
		Params.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
		Saucer = GetWorld()->SpawnActor<AAVSaucer>(ResolveSaucerClass(), Location, Rotation.Rotator(), Params);
		Spawned = Saucer;
	}
	if (!Saucer)
	{
		return false;
	}
	Saucer->SetActorLocationAndRotation(Location, Rotation, false, nullptr, ETeleportType::TeleportPhysics);
	UAVSaucerMovementComponent* Move = Saucer->GetSaucerMovement();
	Move->Velocity = FVector::ZeroVector;
	Move->Repair(); // fresh hull, legs down
	Move->ResetFromActor(false);
	Move->GetControls().Assist = AV::Saucer::SaucerAssist::Station;
	Move->GetControls().bDriveOn = true;
	Move->GetControls().bLegsDown = true;
	if (!bAirborne)
	{
		Move->GetMutableState().Phase = AV::Saucer::SaucerPhase::Grounded;
	}
	UE_LOG(LogAVFlight, Log, TEXT("Saucer placed %.0f m from the player (%s)."),
		GetWorld()->GetFirstPlayerController() && GetWorld()->GetFirstPlayerController()->GetPawn()
			? FVector::Dist(GetWorld()->GetFirstPlayerController()->GetPawn()->GetActorLocation(), Location) * AV::UUToMetres : 0.0,
		*Why);
	return true;
}

FVector UAVSaucerSubsystem::FindHoverPlace(const APawn& Pawn, const FVector& Ground, const FVector& Up, const FVector& Side) const
{
	// The height of the ground under the saucer counts, not under the player: 30 m to the side a mountain can be 30 m
	// higher, and a hull put into it is lost at once (Kanpeki, 2026-12-26).
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	const IAVPlanetSurface* Surface = Frames && Registry ? Registry->Get<IAVPlanetSurface>(Frames->GetActiveFrameId()) : nullptr;
	if (!Surface || !Surface->HasSolidSurface())
	{
		return Ground + Side * (30.0 * AV::MetresToUU) + Up * (20.0 * AV::MetresToUU);
	}
	constexpr double Reach = 12.0; // m: the hull and some room
	const FVector Ahead = FVector::CrossProduct(Side, Up);
	const double Here = Frames->EngineToFrameLocal(Ground).Length();
	auto SurfaceRadius = [&](const FVector& At)
	{
		const AV::DVec3 D = Frames->EngineToFrameLocal(At).Normalized();
		const FAVSurfacePoint P = Surface->QuerySurface(FVector3d(D.X, D.Y, D.Z), 0);
		return Surface->GetMeanRadius() + (P.bUnderwater ? P.WaterSurfaceHeight : P.Height);
	};
	struct FPlace
	{
		FVector Foot;       // beside the player, at the player's height
		double Rise = 0.0;  // m from there to the highest ground below the hull
	};
	TArray<FPlace> Places;
	for (int32 K = 0; K < 8; ++K)
	{
		const double A = K * (2.0 * PI / 8.0);
		FPlace& Place = Places.AddDefaulted_GetRef();
		Place.Foot = Ground + (Side * FMath::Cos(A) + Ahead * FMath::Sin(A)) * (30.0 * AV::MetresToUU);
		double Highest = SurfaceRadius(Place.Foot);
		for (int32 J = 0; J < 8; ++J)
		{
			const double B = J * (2.0 * PI / 8.0);
			Highest = FMath::Max(Highest, SurfaceRadius(Place.Foot + (Side * FMath::Cos(B) + Ahead * FMath::Sin(B)) * (Reach * AV::MetresToUU)));
		}
		Place.Rise = Highest - Here;
	}
	Places.Sort([](const FPlace& A, const FPlace& B) { return FMath::Abs(A.Rise) < FMath::Abs(B.Rise); });
	FCollisionObjectQueryParams Objects;
	Objects.AddObjectTypesToQuery(ECC_WorldStatic);
	Objects.AddObjectTypesToQuery(ECC_WorldDynamic);
	FCollisionQueryParams Params(SCENE_QUERY_STAT(AVSaucerHoverPlace), false, &Pawn);
	if (const AAVSaucer* Old = Spawned.Get())
	{
		Params.AddIgnoredActor(Old);
	}
	for (const double Lift : {20.0, 35.0, 50.0}) // over the trees if need be
	{
		for (const FPlace& Place : Places)
		{
			const FVector At = Place.Foot + Up * ((Place.Rise + Lift) * AV::MetresToUU);
			if (!GetWorld()->OverlapAnyTestByObjectType(At, FQuat::Identity, Objects, FCollisionShape::MakeSphere(static_cast<float>(Reach * AV::MetresToUU)), Params))
			{
				return At;
			}
		}
	}
	return Places[0].Foot + Up * ((Places[0].Rise + 50.0) * AV::MetresToUU);
}

bool UAVSaucerSubsystem::SpawnNearPlayer()
{
	const APlayerController* PC = GetWorld()->GetFirstPlayerController();
	const APawn* Pawn = PC ? PC->GetPawn() : nullptr;
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	if (!Pawn || !Frames)
	{
		return false;
	}
	FVector Location;
	FQuat Rotation;
	if (FindPad(*Pawn, Location, Rotation))
	{
		return PlaceSaucer(Location, Rotation, false, TEXT("clear pad"));
	}
	// No pad: is there ground at all below the player?
	const AV::DVec3 UpD = Frames->EngineToFrameLocal(Pawn->GetActorLocation()).Normalized();
	const FVector Up(UpD.X, UpD.Y, UpD.Z);
	FCollisionObjectQueryParams Objects;
	Objects.AddObjectTypesToQuery(ECC_WorldStatic);
	Objects.AddObjectTypesToQuery(ECC_WorldDynamic);
	FCollisionQueryParams Params(SCENE_QUERY_STAT(AVSaucerSpawnGround), false, Pawn);
	FHitResult Hit;
	const bool bGround = GetWorld()->LineTraceSingleByObjectType(Hit, Pawn->GetActorLocation(),
		Pawn->GetActorLocation() - Up * (300.0 * AV::MetresToUU), Objects, Params);
	const FVector Side = FVector::VectorPlaneProject(Pawn->GetActorRightVector(), Up).GetSafeNormal();
	const FVector Fwd = FVector::VectorPlaneProject(Pawn->GetActorForwardVector(), Up).GetSafeNormal();
	const FQuat Level = FRotationMatrix::MakeFromXZ(Fwd.IsNearlyZero() ? Side : Fwd, Up).ToQuat();
	if (bGround)
	{
		// Somewhere crowded or steep: hover beside the player; landing is the pilot's.
		const FVector Above = FindHoverPlace(*Pawn, Hit.ImpactPoint, Up, Side);
		return PlaceSaucer(Above, Level, true, TEXT("no clear pad: hovering"));
	}
	return PlaceSaucer(Pawn->GetActorLocation() + Side * (40.0 * AV::MetresToUU), Level, true, TEXT("no ground: on station"));
}

// --- Dive and soak -------------------------------------------------------------------------------

bool UAVSaucerSubsystem::Dive(double DepthKm, FName BodyId, bool bShield)
{
	AAVSaucer* Saucer = GetPilotedSaucer();
	UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	if (!Saucer || !Frames)
	{
		UE_LOG(LogAVFlight, Warning, TEXT("AV.Saucer.Dive: fly the saucer first (AV.Saucer.Spawn, AV.Saucer.Board)."));
		return false;
	}
	if (!Frames->HasFrame(BodyId))
	{
		UE_LOG(LogAVFlight, Warning, TEXT("AV.Saucer.Dive: unknown body %s."), *BodyId.ToString());
		return false;
	}
	// 15 deg from the equator towards +Z (south in the AV::Geo compass), on the body's +X meridian: inside the equatorial jet's flank.
	const double Lat = FMath::DegreesToRadians(15.0);
	const AV::DVec3 Dir{FMath::Cos(Lat), 0.0, FMath::Sin(Lat)};
	double Radius = 0.0;
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	if (const IAVPlanetSurface* Surface = Registry ? Registry->Get<IAVPlanetSurface>(BodyId) : nullptr)
	{
		Radius = Surface->GetMeanRadius();
	}
	if (Radius <= 0.0)
	{
		if (!Frames->TeleportFocus(BodyId, Dir * 3.0e6))
		{
			return false;
		}
		const AV::BodyEnvironmentModel* M = Frames->GetActiveEnvironmentModel();
		Radius = M ? M->Radius : 0.0;
	}
	if (Radius <= 0.0)
	{
		return false;
	}
	if (Saucer->IsWrecked())
	{
		Saucer->Repair(); // a debug jump: start with a working hull (the dive itself keeps any later damage)
	}
	const AV::DVec3 Position = Dir * (Radius - DepthKm * 1000.0);
	if (!Frames->TeleportFocus(BodyId, Position))
	{
		UE_LOG(LogAVFlight, Warning, TEXT("AV.Saucer.Dive: the frame system refused the jump to %s."), *BodyId.ToString());
		return false;
	}

	// Arrive riding the local air mass: the jet's mean wind, level, facing east.
	AV::DVec3 Wind;
	FString Layer = TEXT("-");
	const AV::BodyEnvironmentModel* Model = Frames->GetActiveEnvironmentModel();
	const UAVUniversalClockSubsystem* Clock = UAVUniversalClockSubsystem::Get(this);
	if (Model && Model->bDeepAtmosphere && Clock)
	{
		FAVAtmosphereInfo Atmosphere;
		if (const IAVPlanetSurface* Surface = Registry ? Registry->Get<IAVPlanetSurface>(BodyId) : nullptr)
		{
			Surface->GetAtmosphere(Atmosphere);
		}
		else
		{
			Atmosphere.WindSpeed = 120.0;
			Atmosphere.CloudBase = 0.0;
			Atmosphere.CloudThickness = 20000.0;
			Atmosphere.Storminess = 0.8;
		}
		const AV::GasGiant::Sample S = AV::GasGiant::Evaluate(AV::GasGiant::MakeParams(Atmosphere, BodyId), *Model, Position, Clock->GetUniversalTime());
		Wind = S.MeanWind;
		Layer = UTF8_TO_TCHAR(AV::GasGiant::LayerName(S.LayerId));
	}
	const AV::DVec3 East = AV::Cross(AV::DVec3{0.0, 0.0, 1.0}, Position).Normalized();
	UAVSaucerMovementComponent* Move = Saucer->GetSaucerMovement();
	Move->SetSimKinematics(Position, Wind, AV::Flight::LevelOrientation(Position, East), {});
	AV::Saucer::SaucerControls& C = Move->GetControls();
	C.Assist = AV::Saucer::SaucerAssist::Drift;
	C.bDriveOn = true;
	C.bLegsDown = false;
	C.bShield = bShield;
	const double P = Model ? Model->Pressure(Position) : 0.0;
	const double T = Model ? Model->Temperature(Position) : 0.0;
	UE_LOG(LogAVFlight, Log, TEXT("Saucer dive: %s %.1f km %s the datum (%s): %.2f bar, %.0f K, jet %.0f m/s, shield %s."),
		*BodyId.ToString(), FMath::Abs(DepthKm), DepthKm >= 0.0 ? TEXT("below") : TEXT("above"), *Layer, P / 1.0e5, T,
		Wind.Length(), bShield ? TEXT("on") : TEXT("off"));
	return true;
}

void UAVSaucerSubsystem::StartSoak()
{
	SoakSteps.Reset();
	auto Add = [this](double Km, bool bShield, float Hold, bool bFail)
	{
		FSoakStep S;
		S.DepthKm = Km;
		S.bShield = bShield;
		S.HoldSeconds = Hold;
		S.bExpectFailure = bFail;
		SoakSteps.Add(S);
	};
	Add(-5.0, false, 20.0f, false);  // upper haze
	Add(5.0, false, 20.0f, false);   // ammonia decks
	Add(20.0, false, 20.0f, false);  // hydrosulfide
	Add(40.0, false, 20.0f, false);  // water clouds: storms, lightning
	Add(60.0, false, 20.0f, false);  // deep atmosphere
	Add(75.0, false, 20.0f, false);  // ~110 bar: caution, still within rating
	Add(85.0, true, 20.0f, false);   // ~150 bar: only with the shield
	Add(100.0, false, 6.0f, true);   // ~230 bar bare: must implode
	SoakIndex = -1;
	SoakTimer = 0.0f;
	SoakPassed = SoakFailed = 0;
	bSoakPendingBoard = false;
	if (!GetPilotedSaucer())
	{
		APlayerController* PC = GetWorld()->GetFirstPlayerController();
		APawn* Pawn = PC ? PC->GetPawn() : nullptr;
		if (!Pawn || !SpawnNearPlayer() || !Spawned.IsValid() || !Spawned->BoardPawn(Pawn))
		{
			UE_LOG(LogAVFlight, Warning, TEXT("Saucer soak: could not board a saucer. Board one (AV.Saucer.Board) and retry."));
			SoakSteps.Reset();
			return;
		}
		bSoakPendingBoard = true; // the seat blend takes a moment; dive once possessed
	}
	UE_LOG(LogAVFlight, Log, TEXT("Saucer soak: %d steps through CloudGiant."), SoakSteps.Num());
	SoakIndex = 0;
	SoakTimer = -1.0f; // dive on the next tick
}

void UAVSaucerSubsystem::TickSoak(float DeltaTime)
{
	if (SoakIndex < 0 || SoakIndex > SoakSteps.Num())
	{
		return;
	}
	AAVSaucer* Saucer = GetPilotedSaucer();
	if (!Saucer)
	{
		if (bSoakPendingBoard)
		{
			return;
		}
		UE_LOG(LogAVFlight, Warning, TEXT("Saucer soak: ABORTED (the pilot left the saucer)."));
		SoakIndex = -1;
		return;
	}
	bSoakPendingBoard = false;
	UAVSaucerMovementComponent* Move = Saucer->GetSaucerMovement();

	if (SoakIndex == SoakSteps.Num())
	{
		Saucer->Repair();
		Dive(-5.0, TEXT("CloudGiant"), false);
		UE_LOG(LogAVFlight, Log, TEXT("Saucer soak: %s (%d passed, %d failed)."), SoakFailed == 0 ? TEXT("PASS") : TEXT("FAIL"), SoakPassed, SoakFailed);
		SoakIndex = -1;
		return;
	}
	const FSoakStep& Step = SoakSteps[SoakIndex];
	if (SoakTimer < 0.0f)
	{
		Saucer->Repair();
		if (!Dive(Step.DepthKm, TEXT("CloudGiant"), Step.bShield))
		{
			UE_LOG(LogAVFlight, Warning, TEXT("Saucer soak: ABORTED (dive refused)."));
			SoakIndex = -1;
			return;
		}
		// A fresh hull for every layer, so each step tests that layer alone.
		AV::Saucer::HullState& H = Move->GetMutableState().Hull;
		H = AV::Saucer::HullState();
		H.ShieldEnergy = Move->GetPureSpec().Shield.Capacity;
		H.CabinPressure = Move->GetPureSpec().Hull.CabinPressure;
		SoakTimer = 0.0f;
		return;
	}
	SoakTimer += DeltaTime;
	const AV::Saucer::SaucerState& St = Move->GetState();
	const bool bFailed = St.Hull.Failure != AV::Saucer::HullFailure::None || St.Phase == AV::Saucer::SaucerPhase::Destroyed;
	if (SoakTimer < Step.HoldSeconds && !bFailed)
	{
		return;
	}
	const bool bPass = Step.bExpectFailure ? St.Hull.Failure == AV::Saucer::HullFailure::Implosion
		: (!bFailed && St.Hull.Integrity > 0.9);
	(bPass ? SoakPassed : SoakFailed)++;
	UE_LOG(LogAVFlight, Log, TEXT("Saucer soak step %d/%d %s: %.0f km%s, %.2f bar, %.0f K, hull %.0f%% (p %.0f%% t %.0f%% q %.0f%% n %.0f%%), skin %.0f K, %s after %.1f s."),
		SoakIndex + 1, SoakSteps.Num(), bPass ? TEXT("PASS") : TEXT("FAIL"), Step.DepthKm, Step.bShield ? TEXT(" shielded") : TEXT(""),
		St.Air.Pressure / 1.0e5, St.Air.Temperature, St.Hull.Integrity * 100.0, St.Hull.PressureStress * 100.0, St.Hull.ThermalStress * 100.0,
		St.Hull.QbarStress * 100.0, St.Hull.LoadStress * 100.0, St.Hull.SkinTemperature, UTF8_TO_TCHAR(AV::Saucer::FailureName(St.Hull.Failure)), SoakTimer);
	++SoakIndex;
	SoakTimer = -1.0f;
}

// --- Tick ----------------------------------------------------------------------------------------

// --- Jump tour -----------------------------------------------------------------------------------

void UAVSaucerSubsystem::StartJumpTour()
{
	AAVSaucer* Saucer = GetPilotedSaucer();
	if (!Saucer)
	{
		UE_LOG(LogAVFlight, Warning, TEXT("Saucer jump tour: board a saucer first (AV.Saucer.Board)."));
		return;
	}
	if (Saucer->IsWrecked())
	{
		Saucer->Repair();
	}
	TourBodies = {TEXT("Moon"), TEXT("DuneWorld"), TEXT("Cinder"), TEXT("CloudGiant"), TEXT("Rime"), TEXT("HomePlanet")};
	TourIndex = 0;
	TourTimer = 0.0f;
	TourPassed = TourFailed = 0;
	TourStage = EAVSaucerTourStage::LiftOff;
	Saucer->SetVectorSpeed(3.0); // Vector keeps 8 m of clearance while moving: lifts off the pad
	UE_LOG(LogAVFlight, Log, TEXT("Saucer jump tour: %d jumps, then a speed run."), TourBodies.Num());
}

// --- Park test -----------------------------------------------------------------------------------

namespace AVSaucerParkLocal
{
	FVector3d ParkBodyLocal(const UAVFrameSubsystem& Frames, const AActor& A)
	{
		const AV::DVec3 P = Frames.EngineToFrameLocal(A.GetActorLocation());
		return FVector3d(P.X, P.Y, P.Z);
	}

	bool ParkIsAway(const AActor* A)
	{
		const UAVFrameAnchorComponent* Anchor = A ? A->FindComponentByClass<UAVFrameAnchorComponent>() : nullptr;
		return Anchor && Anchor->IsAway();
	}
}

void UAVSaucerSubsystem::ParkCheck(bool bPass, const FString& What)
{
	ParkFails += bPass ? 0 : 1;
	UE_LOG(LogAVFlight, Log, TEXT("Park test: %s %s"), bPass ? TEXT("PASS") : TEXT("FAIL"), *What);
}

void UAVSaucerSubsystem::StartParkTest(FName OtherBody)
{
	UWorld* World = GetWorld();
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const APlayerController* PC = World ? World->GetFirstPlayerController() : nullptr;
	const APawn* Pawn = PC ? PC->GetPawn() : nullptr;
	if (!Frames || !Pawn || Pawn->IsA<AAVSaucer>() || Pawn->IsA<AAVAircraft>() || !Frames->HasFrame(OtherBody) || OtherBody == Frames->GetActiveFrameId())
	{
		UE_LOG(LogAVFlight, Warning, TEXT("AV.Saucer.ParkTest: needs the player on foot and another body to visit (got %s)."), *OtherBody.ToString());
		return;
	}
	AAVSaucer* Saucer = FindNearestSaucer();
	if (!Saucer && SpawnNearPlayer())
	{
		Saucer = Spawned.Get();
	}
	if (!Saucer)
	{
		UE_LOG(LogAVFlight, Warning, TEXT("AV.Saucer.ParkTest: no saucer here and no pad for one."));
		return;
	}
	const UAVFlightSubsystem* Flight = World->GetSubsystem<UAVFlightSubsystem>();
	AAVAircraft* Aircraft = Flight ? Flight->FindNearestAircraft() : nullptr;
	ParkHome = Frames->GetActiveFrameId();
	ParkOther = OtherBody;
	ParkSaucer = Saucer;
	ParkAircraft = Aircraft;
	ParkSaucerPos = AVSaucerParkLocal::ParkBodyLocal(*Frames, *Saucer);
	ParkAircraftPos = Aircraft ? AVSaucerParkLocal::ParkBodyLocal(*Frames, *Aircraft) : FVector3d::ZeroVector;
	ParkFails = 0;
	UE_LOG(LogAVFlight, Log, TEXT("Park test: leaving %s%s on %s, going to %s on foot."), *Saucer->GetName(),
		Aircraft ? *FString::Printf(TEXT(" and %s"), *Aircraft->GetName()) : TEXT(" (no aircraft here)"), *ParkHome.ToString(), *ParkOther.ToString());
	GEngine->Exec(World, *FString::Printf(TEXT("AV.Player.GotoBody %s"), *ParkOther.ToString()));
	ParkStage = 1;
	ParkTimer = 0.0f;
}

void UAVSaucerSubsystem::TickParkTest(float DeltaTime)
{
	using namespace AVSaucerParkLocal;
	if (ParkStage == 0)
	{
		return;
	}
	ParkTimer += DeltaTime;
	UWorld* World = GetWorld();
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	AAVSaucer* Saucer = ParkSaucer.Get();
	AActor* Aircraft = ParkAircraft.Get();
	auto Finish = [this]()
	{
		UE_LOG(LogAVFlight, Log, TEXT("Park test: %s (%d failed)."), ParkFails == 0 ? TEXT("PASSED") : TEXT("FAILED"), ParkFails);
		ParkStage = 0;
	};
	if (!Saucer || !Frames)
	{
		ParkCheck(false, TEXT("the saucer is gone"));
		Finish();
		return;
	}
	auto Hidden = [](const AActor* A) { return A && ParkIsAway(A) && A->IsHidden() && !A->GetActorEnableCollision(); };
	auto Back = [Frames](const AActor* A, const FVector3d& Pos, double& OutOff)
	{
		OutOff = A ? (ParkBodyLocal(*Frames, *A) - Pos).Length() : 0.0;
		return A && !ParkIsAway(A) && !A->IsHidden() && A->GetActorEnableCollision() && OutOff < 0.5;
	};
	APawn* Pawn = World->GetFirstPlayerController() ? World->GetFirstPlayerController()->GetPawn() : nullptr;
	switch (ParkStage)
	{
	case 1: // on the other body, on foot
		if (ParkTimer < 5.0f)
		{
			return;
		}
		ParkCheck(Frames->GetActiveFrameId() == ParkOther, FString::Printf(TEXT("player on %s"), *Frames->GetActiveFrameId().ToString()));
		ParkCheck(Hidden(Saucer), FString::Printf(TEXT("%s waits on %s (away, hidden, no collision)"), *Saucer->GetName(), *ParkHome.ToString()));
		if (Aircraft)
		{
			ParkCheck(Hidden(Aircraft), FString::Printf(TEXT("%s waits on %s"), *Aircraft->GetName(), *ParkHome.ToString()));
		}
		ParkCheck(FindNearestSaucer() != Saucer && !Saucer->CanInteract_Implementation(Pawn), TEXT("it cannot be found or boarded from here"));
		GEngine->Exec(World, *FString::Printf(TEXT("AV.Player.GotoBody %s"), *ParkHome.ToString()));
		ParkStage = 2;
		ParkTimer = 0.0f;
		return;
	case 2: // home again: both back where they stood; board the saucer
	{
		if (ParkTimer < 5.0f)
		{
			return;
		}
		double Off = 0.0;
		ParkCheck(Back(Saucer, ParkSaucerPos, Off), FString::Printf(TEXT("%s back where it stood (%.2f m off)"), *Saucer->GetName(), Off));
		if (Aircraft)
		{
			ParkCheck(Back(Aircraft, ParkAircraftPos, Off), FString::Printf(TEXT("%s back where it stood (%.2f m off)"), *Aircraft->GetName(), Off));
		}
		if (!Pawn || !Saucer->BoardPawn(Pawn))
		{
			ParkCheck(false, TEXT("could not board the saucer for the jump"));
			Finish();
			return;
		}
		ParkStage = 3;
		ParkTimer = 0.0f;
		return;
	}
	case 3: // seated: lift off
		if (ParkTimer < 2.0f)
		{
			return;
		}
		if (ParkTimer < 2.1f)
		{
			Saucer->SetVectorSpeed(3.0);
		}
		if (Saucer->GetSaucerMovement()->GetState().Phase == AV::Saucer::SaucerPhase::Airborne && ParkTimer > 5.0f)
		{
			Saucer->AllStop();
			ParkStage = 4;
			ParkTimer = 0.0f;
		}
		else if (ParkTimer > 25.0f)
		{
			ParkCheck(false, TEXT("the saucer could not lift off"));
			Finish();
		}
		return;
	case 4: // jump to the other body, riding the saucer
	case 6: // ...and back home
	{
		if (ParkTimer < 1.0f || Saucer->IsJumping())
		{
			return;
		}
		const FName Target = ParkStage == 4 ? ParkOther : ParkHome;
		UAVSaucerMovementComponent* Move = Saucer->GetSaucerMovement();
		Move->GetMutableState().Hull.ShieldEnergy = Move->GetPureSpec().Shield.Capacity; // test harness: refill
		FString Why;
		if (!Saucer->StartWormholeJump(Target, &Why))
		{
			if (ParkTimer > 20.0f)
			{
				ParkCheck(false, FString::Printf(TEXT("jump to %s refused: %s"), *Target.ToString(), *Why));
				Finish();
			}
			return; // the field recharging: retry
		}
		ParkStage += 1;
		ParkTimer = 0.0f;
		return;
	}
	case 5: // arrived on the other body in the saucer
	case 7: // arrived home in the saucer
	{
		if (Saucer->IsJumping() || ParkTimer < 3.0f)
		{
			if (ParkTimer > 40.0f)
			{
				ParkCheck(false, TEXT("the jump never completed"));
				Finish();
			}
			return;
		}
		const FName Target = ParkStage == 5 ? ParkOther : ParkHome;
		const UAVFrameAnchorComponent* Anchor = Saucer->GetFrameAnchor();
		ParkCheck(Frames->GetActiveFrameId() == Target && GetPilotedSaucer() == Saucer && Anchor && !Anchor->IsAway()
			&& Anchor->GetBodyId() == Target && !Saucer->IsHidden(),
			FString::Printf(TEXT("the ridden saucer travelled to %s and belongs there now"), *Target.ToString()));
		if (Aircraft)
		{
			double Off = 0.0;
			ParkCheck(ParkStage == 5 ? Hidden(Aircraft) : Back(Aircraft, ParkAircraftPos, Off),
				ParkStage == 5 ? FString::Printf(TEXT("%s still waits on %s"), *Aircraft->GetName(), *ParkHome.ToString())
					: FString::Printf(TEXT("%s back where it stood (%.2f m off)"), *Aircraft->GetName(), Off));
		}
		if (ParkStage == 7)
		{
			Finish(); // still seated in the saucer, in front of the home planet
			return;
		}
		ParkStage = 6;
		ParkTimer = 0.0f;
		return;
	}
	default:
		Finish();
		return;
	}
}

void UAVSaucerSubsystem::TourResult(bool bPass, const FString& What)
{
	(bPass ? TourPassed : TourFailed)++;
	UE_LOG(LogAVFlight, Log, TEXT("Saucer jump tour %s: %s"), bPass ? TEXT("PASS") : TEXT("FAIL"), *What);
}

void UAVSaucerSubsystem::TickJumpTour(float DeltaTime)
{
	if (TourStage == EAVSaucerTourStage::Off)
	{
		return;
	}
	AAVSaucer* Saucer = GetPilotedSaucer();
	if (!Saucer)
	{
		UE_LOG(LogAVFlight, Warning, TEXT("Saucer jump tour: ABORTED (the pilot left the saucer)."));
		TourStage = EAVSaucerTourStage::Off;
		return;
	}
	UAVSaucerMovementComponent* Move = Saucer->GetSaucerMovement();
	const AV::Saucer::SaucerState& St = Move->GetState();
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	TourTimer += DeltaTime;
	auto Finish = [this]()
	{
		UE_LOG(LogAVFlight, Log, TEXT("Saucer jump tour: %s (%d passed, %d failed)."), TourFailed == 0 ? TEXT("PASS") : TEXT("FAIL"), TourPassed, TourFailed);
		TourStage = EAVSaucerTourStage::Off;
	};
	if (St.Phase == AV::Saucer::SaucerPhase::Destroyed)
	{
		TourResult(false, FString::Printf(TEXT("hull lost (%s)"), UTF8_TO_TCHAR(AV::Saucer::FailureName(St.Hull.Failure))));
		Finish();
		return;
	}
	switch (TourStage)
	{
	case EAVSaucerTourStage::LiftOff:
		if (St.Phase == AV::Saucer::SaucerPhase::Airborne && TourTimer > 3.0f)
		{
			Saucer->AllStop();
			TourStage = EAVSaucerTourStage::Jump;
			TourTimer = 0.0f;
		}
		else if (TourTimer > 20.0f)
		{
			TourResult(false, TEXT("could not lift off"));
			Finish();
		}
		break;
	case EAVSaucerTourStage::Jump:
		if (TourTimer < 1.0f || Saucer->IsJumping())
		{
			break;
		}
		{
			Move->GetMutableState().Hull.ShieldEnergy = Move->GetPureSpec().Shield.Capacity; // test harness: refill
			FString Why;
			if (!Saucer->StartWormholeJump(TourBodies[TourIndex], &Why))
			{
				if (TourTimer > 15.0f)
				{
					TourResult(false, FString::Printf(TEXT("jump to %s refused: %s"), *TourBodies[TourIndex].ToString(), *Why));
					Finish();
				}
				break; // e.g. the field is still recovering: retry
			}
			TourStage = EAVSaucerTourStage::Settle;
			TourTimer = 0.0f;
		}
		break;
	case EAVSaucerTourStage::Settle:
		if (Saucer->IsJumping() || TourTimer < 3.0f)
		{
			if (TourTimer > 30.0f)
			{
				TourResult(false, FString::Printf(TEXT("jump to %s never completed"), *TourBodies[TourIndex].ToString()));
				Finish();
			}
			break;
		}
		if (Saucer->GetLastJumpTarget() != TourBodies[TourIndex] || !Frames || Frames->GetActiveFrameId() != TourBodies[TourIndex])
		{
			TourResult(false, FString::Printf(TEXT("jump to %s: arrived in %s"), *TourBodies[TourIndex].ToString(),
				Frames ? *Frames->GetActiveFrameId().ToString() : TEXT("?")));
			Finish();
			break;
		}
		TourStartPos[0] = St.Position.X;
		TourStartPos[1] = St.Position.Y;
		TourStartPos[2] = St.Position.Z;
		TourStage = EAVSaucerTourStage::Measure;
		TourTimer = 0.0f;
		break;
	case EAVSaucerTourStage::Measure:
		if (TourTimer < 10.0f)
		{
			break;
		}
		{
			const AV::DVec3 Start{TourStartPos[0], TourStartPos[1], TourStartPos[2]};
			const double Drift = (St.Position - Start).Length();
			const double Altitude = St.Position.Length() - (Frames ? Frames->GetActiveEnvironmentModel() ? Frames->GetActiveEnvironmentModel()->Radius : 0.0 : 0.0);
			TourResult(Drift < 5.0 && St.Velocity.Length() < 0.5 && St.bPositionHold,
				FString::Printf(TEXT("%s: %.0f km up, held 10 s, drift %.2f m, speed %.3f m/s, hull %.0f%%"), *TourBodies[TourIndex].ToString(),
					Altitude / 1000.0, Drift, St.Velocity.Length(), St.Hull.Integrity * 100.0));
		}
		if (++TourIndex < TourBodies.Num())
		{
			TourStage = EAVSaucerTourStage::Jump;
			TourTimer = 0.0f;
			break;
		}
		{
			// Speed run: turn the nose along the local horizon (east) and fly 32,400 km/h.
			const AV::DVec3 East = AV::Cross(AV::DVec3{0.0, 0.0, 1.0}, St.Position).Normalized();
			Move->SetSimKinematics(St.Position, {}, AV::Flight::LevelOrientation(St.Position, East.LengthSquared() > 0.5 ? East : AV::DVec3{1.0, 0.0, 0.0}), {});
			Saucer->SetVectorSpeed(9000.0);
			TourStage = EAVSaucerTourStage::SpeedRun;
			TourTimer = 0.0f;
		}
		break;
	case EAVSaucerTourStage::SpeedRun:
		if (St.Velocity.Length() > 0.99 * 9000.0)
		{
			const AV::DVec3 Nose = St.Orientation.Rotate({1.0, 0.0, 0.0});
			const double OffNose = FMath::RadiansToDegrees(FMath::Acos(FMath::Clamp(AV::Dot(St.Velocity.Normalized(), Nose), -1.0, 1.0)));
			TourResult(OffNose < 1.0 && St.Air.LoadFactor < 0.5, FString::Printf(TEXT("32,400 km/h reached in %.1f s, %.2f deg off the nose, %.2f g felt"),
				TourTimer, OffNose, St.Air.LoadFactor));
			Saucer->AllStop();
			TourStage = EAVSaucerTourStage::Stop;
			TourTimer = 0.0f;
		}
		else if (TourTimer > 60.0f)
		{
			TourResult(false, FString::Printf(TEXT("speed run reached only %.0f m/s (cap %.0f %s)"), St.Velocity.Length(), St.SpeedCap,
				UTF8_TO_TCHAR(AV::Saucer::SpeedLimitName(St.SpeedCapReason))));
			Finish();
		}
		break;
	case EAVSaucerTourStage::Stop:
		if (St.bPositionHold && St.Velocity.Length() < 0.5)
		{
			TourResult(true, FString::Printf(TEXT("all stop from 32,400 km/h in %.1f s, holding"), TourTimer));
			Finish();
		}
		else if (TourTimer > 60.0f)
		{
			TourResult(false, FString::Printf(TEXT("all stop: still %.1f m/s after 60 s"), St.Velocity.Length()));
			Finish();
		}
		break;
	default:
		break;
	}
}

void UAVSaucerSubsystem::Tick(float DeltaTime)
{
	TickSoak(DeltaTime);
	TickJumpTour(DeltaTime);
	TickParkTest(DeltaTime);
	const APlayerController* PC = GetWorld()->GetFirstPlayerController();
	const APawn* Pawn = PC ? PC->GetPawn() : nullptr;
	const bool bWanted = !bAutoSpawnDone && CVarSaucerAutoSpawn.GetValueOnGameThread() != 0;
	const bool bOnFoot = Pawn && !Pawn->IsA<AAVAircraft>() && !Pawn->IsA<AAVSaucer>() && !Pawn->IsA<AAVRocket>();
	UAVStartHoldSubsystem* Hold = GetWorld()->GetSubsystem<UAVStartHoldSubsystem>();
	const AV::Start::Phase Phase = Hold ? Hold->GetPhase() : AV::Start::Phase::Open;
	const bool bHidden = Phase == AV::Start::Phase::PlaceStands;
	if (Hold)
	{
		// Placed is not enough behind the curtain: its parts still turn into Nanite meshes over the next frames.
		const UAVNaniteTwins* Twins = bHidden && Spawned.IsValid() ? Spawned->FindComponentByClass<UAVNaniteTwins>() : nullptr;
		Hold->SetPending(AV::Start::Work::Saucer, (bWanted && bOnFoot && AutoTries == 0) || (Twins && !Twins->IsSettled()));
	}
	if (!bWanted)
	{
		return;
	}
	if (!bOnFoot)
	{
		StillSeconds = 0.0f;
		return;
	}
	StillSeconds = Pawn->GetVelocity().Size() < 50.0 ? StillSeconds + DeltaTime : 0.0f;
	RetrySeconds -= DeltaTime;
	// Behind the start curtain: not before the trees round the player are solid, then at once. After the aircraft, as always.
	if (Phase == AV::Start::Phase::Loading || (bHidden && Hold->GetHolds().IsPending(AV::Start::Work::Aircraft)))
	{
		return;
	}
	// Nobody sees it there, so a player who already walks gets it as well, not half a minute later in full view.
	if ((!bHidden && StillSeconds < 4.0f) || RetrySeconds > 0.0f)
	{
		return;
	}
	if (TActorIterator<AAVSaucer>(GetWorld()))
	{
		bAutoSpawnDone = true; // one is already in the level
		return;
	}
	FVector Location;
	FQuat Rotation;
	if (FindPad(*Pawn, Location, Rotation))
	{
		bAutoSpawnDone = PlaceSaucer(Location, Rotation, false, TEXT("auto"));
	}
	RetrySeconds = 3.0f;
	if (++AutoTries >= 10 && !bAutoSpawnDone)
	{
		UE_LOG(LogAVFlight, Log, TEXT("Saucer: no clear pad near the player after %d tries; AV.Saucer.Spawn places one hovering."), AutoTries);
		bAutoSpawnDone = true;
	}
}

void UAVSaucerSubsystem::CollectOverlay(TArray<FString>& Lines) const
{
	if (SoakIndex >= 0 && SoakIndex < SoakSteps.Num())
	{
		Lines.Add(FString::Printf(TEXT("Saucer soak: step %d/%d (%.0f km%s) %.0f s  passed %d failed %d"), SoakIndex + 1, SoakSteps.Num(),
			SoakSteps[SoakIndex].DepthKm, SoakSteps[SoakIndex].bShield ? TEXT(" shielded") : TEXT(""), FMath::Max(0.0f, SoakTimer), SoakPassed, SoakFailed));
	}
	const AAVSaucer* Saucer = Spawned.Get();
	const APlayerController* PC = GetWorld() ? GetWorld()->GetFirstPlayerController() : nullptr;
	if (Saucer && PC && PC->GetPawn() && PC->GetPawn() != Saucer)
	{
		Lines.Add(FString::Printf(TEXT("Saucer: %.0f m away (E to board, AV.Saucer.Board)"),
			FVector::Dist(PC->GetPawn()->GetActorLocation(), Saucer->GetActorLocation()) * AV::UUToMetres));
	}
}
