// Copyright AetherVoxel. All rights reserved.

#include "AVRocketSubsystem.h"
#include "Pure/AVParking.h"
#include "AVAircraft.h"
#include "AVFlightModule.h"
#include "AVRocket.h"
#include "AVRocketMovementComponent.h"
#include "AVSaucer.h"
#include "AVNaniteTwins.h"
#include "AVCoreConversions.h"
#include "Contracts/AVPlanetSurface.h"
#include "Contracts/AVWaterQuery.h"
#include "Debug/AVDebugSubsystem.h"
#include "Services/AVServiceRegistry.h"
#include "Services/AVStartHoldSubsystem.h"
#include "Frames/AVFrameAnchorComponent.h"
#include "Frames/AVFrameSubsystem.h"

#include "Engine/Engine.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "GameFramework/Pawn.h"
#include "GameFramework/PlayerController.h"
#include "HAL/IConsoleManager.h"

static TAutoConsoleVariable<float> CVarRocketPadSearchBudgetMs(
	TEXT("AV.Rocket.PadSearchBudgetMs"), 1.5f,
	TEXT("Game-thread milliseconds per frame the automatic rocket pad search may use (it resumes on the next frame)."));

static TAutoConsoleVariable<int32> CVarRocketAutoSpawn(
	TEXT("AV.Rocket.AutoSpawn"), 1,
	TEXT("1 = stand a Kestrel rocket up on a clear pad near the player once they stand still (once per session)."));

static TAutoConsoleVariable<FString> CVarRocketClass(
	TEXT("AV.Rocket.Class"), TEXT("/Game/AVFlight/BP_AVRocket.BP_AVRocket_C"),
	TEXT("Class to spawn for the rocket (falls back to AAVRocket)."));

static UAVRocketSubsystem* AVRocketSubsystemFor(UWorld* World)
{
	return World ? World->GetSubsystem<UAVRocketSubsystem>() : nullptr;
}

static AAVRocket* AVRocketForCommand(UWorld* World, const TCHAR* Cmd)
{
	UAVRocketSubsystem* S = AVRocketSubsystemFor(World);
	AAVRocket* Rocket = S ? S->GetCommandRocket() : nullptr;
	if (!Rocket)
	{
		UE_LOG(LogAVFlight, Warning, TEXT("%s: no rocket (AV.Rocket.Spawn)."), Cmd);
	}
	return Rocket;
}

static FAutoConsoleCommandWithWorld GAVRocketSpawnCmd(TEXT("AV.Rocket.Spawn"), TEXT("Stand the Kestrel rocket up on a clear pad near the player."),
	FConsoleCommandWithWorldDelegate::CreateLambda([](UWorld* World)
	{
		if (UAVRocketSubsystem* S = AVRocketSubsystemFor(World)) { S->SpawnNearPlayer(); }
	}));

static FAutoConsoleCommandWithWorld GAVRocketBoardCmd(TEXT("AV.Rocket.Board"), TEXT("Board the nearest rocket (on foot)."),
	FConsoleCommandWithWorldDelegate::CreateLambda([](UWorld* World)
	{
		UAVRocketSubsystem* S = AVRocketSubsystemFor(World);
		AAVRocket* Rocket = S ? S->FindNearestRocket() : nullptr;
		APlayerController* PC = World ? World->GetFirstPlayerController() : nullptr;
		APawn* Pawn = PC ? PC->GetPawn() : nullptr;
		if (!Rocket || !Pawn || !Rocket->BoardPawn(Pawn))
		{
			UE_LOG(LogAVFlight, Warning, TEXT("AV.Rocket.Board: needs a rocket (AV.Rocket.Spawn) and the player on foot."));
		}
	}));

static FAutoConsoleCommandWithWorldAndArgs GAVRocketRepairCmd(TEXT("AV.Rocket.Repair"),
	TEXT("AV.Rocket.Repair [ship]: refit where it stands - the full stack on its clamps, or the shuttle alone (ship)."),
	FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
	{
		if (AAVRocket* Rocket = AVRocketForCommand(World, TEXT("AV.Rocket.Repair")))
		{
			Rocket->Refit(!(Args.Num() > 0 && Args[0].Equals(TEXT("ship"), ESearchCase::IgnoreCase)));
		}
	}));

static FAutoConsoleCommandWithWorldAndArgs GAVRocketLaunchCmd(TEXT("AV.Rocket.Launch"),
	TEXT("AV.Rocket.Launch [km]: automatic ascent to a circular orbit (default: above the air; 30 km on airless worlds)."),
	FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
	{
		if (AAVRocket* Rocket = AVRocketForCommand(World, TEXT("AV.Rocket.Launch")))
		{
			Rocket->StartAscent(Args.Num() > 0 ? FCString::Atod(*Args[0]) : 0.0);
		}
	}));

static FAutoConsoleCommandWithWorld GAVRocketLandCmd(TEXT("AV.Rocket.Land"), TEXT("Automatic deorbit, entry and powered landing."),
	FConsoleCommandWithWorldDelegate::CreateLambda([](UWorld* World)
	{
		if (AAVRocket* Rocket = AVRocketForCommand(World, TEXT("AV.Rocket.Land")))
		{
			Rocket->StartLanding();
		}
	}));

static FAutoConsoleCommandWithWorldAndArgs GAVRocketOrbitCmd(TEXT("AV.Rocket.Orbit"),
	TEXT("AV.Rocket.Orbit [km]: debug - the shuttle alone in a circular orbit over the current body (default: the body's orbit)."),
	FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
	{
		UAVRocketSubsystem* S = AVRocketSubsystemFor(World);
		AAVRocket* Rocket = AVRocketForCommand(World, TEXT("AV.Rocket.Orbit"));
		if (S && Rocket)
		{
			S->PlaceInOrbit(Rocket, Args.Num() > 0 ? FCString::Atod(*Args[0]) : 0.0);
		}
	}));

static FAutoConsoleCommandWithWorldAndArgs GAVRocketMissionCmd(TEXT("AV.Rocket.Mission"),
	TEXT("AV.Rocket.Mission [full|ascent|land]: automatic launch-orbit-landing check, logs PASS/FAIL per leg."),
	FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
	{
		if (UAVRocketSubsystem* S = AVRocketSubsystemFor(World))
		{
			S->StartMission(Args.Num() > 0 ? Args[0].ToLower() : FString(TEXT("full")));
		}
	}));

static FAutoConsoleCommandWithWorldAndArgs GAVRocketBodyTestCmd(TEXT("AV.Rocket.BodyTest"),
	TEXT("AV.Rocket.BodyTest [Body=Moon]: a rocket left on this body stays here while the player visits Body, Body gets its own, and the first is back on return. Logs PASS/FAIL."),
	FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
	{
		if (UAVRocketSubsystem* S = AVRocketSubsystemFor(World))
		{
			S->StartBodyTest(Args.Num() > 0 ? FName(*Args[0]) : FName(TEXT("Moon")));
		}
	}));

namespace AVRocketSubsystemLocal
{
	constexpr double RocketPadInner = 2.0;        // m
	constexpr double RocketPadOuter = 4.0;        // m: fin feet at 2.7 m, plus margin
	constexpr double RocketPadTolerance = 0.8;    // m of height spread the feet can take (fins and legs level it)
	constexpr double RocketPadMinUp = 0.966;      // cos 15 deg
	constexpr double RocketPadProbeAbove = 150.0; // m: the ground 60-400 m away can sit well above or below the player
	constexpr double RocketPadProbeBelow = 250.0; // (crater rims and floors on the Moon)
	constexpr double RocketPadClearHeight = 45.0; // m swept above the pad
	constexpr double RocketVehicleClearance = 30.0;
	constexpr double RocketSearchMin = 60.0, RocketSearchMax = 400.0, RocketSearchStep = 15.0;

	double RocketTiltDeg(const AV::Rocket::RocketState& St)
	{
		const double C = AV::Dot(St.Orientation.Rotate(AV::DVec3{1.0, 0.0, 0.0}), St.Position.Normalized());
		return FMath::RadiansToDegrees(FMath::Acos(FMath::Clamp(C, -1.0, 1.0)));
	}
}

using namespace AVRocketSubsystemLocal;

UAVRocketSubsystem* UAVRocketSubsystem::Get(const UObject* WorldContext)
{
	const UWorld* World = GEngine ? GEngine->GetWorldFromContextObject(WorldContext, EGetWorldErrorMode::ReturnNull) : nullptr;
	return World ? World->GetSubsystem<UAVRocketSubsystem>() : nullptr;
}

bool UAVRocketSubsystem::DoesSupportWorldType(const EWorldType::Type WorldType) const
{
	return WorldType == EWorldType::Game || WorldType == EWorldType::PIE;
}

TStatId UAVRocketSubsystem::GetStatId() const
{
	RETURN_QUICK_DECLARE_CYCLE_STAT(UAVRocketSubsystem, STATGROUP_Tickables);
}

void UAVRocketSubsystem::OnWorldBeginPlay(UWorld& InWorld)
{
	Super::OnWorldBeginPlay(InWorld);
	if (UAVDebugSubsystem* Debug = InWorld.GetSubsystem<UAVDebugSubsystem>())
	{
		OverlayHandle = Debug->OnCollectOverlayLines.AddUObject(this, &UAVRocketSubsystem::CollectOverlay);
	}
}

void UAVRocketSubsystem::Deinitialize()
{
	if (UAVDebugSubsystem* Debug = GetWorld() ? GetWorld()->GetSubsystem<UAVDebugSubsystem>() : nullptr)
	{
		Debug->OnCollectOverlayLines.Remove(OverlayHandle);
	}
	Super::Deinitialize();
}

UClass* UAVRocketSubsystem::ResolveRocketClass() const
{
	const FString Path = CVarRocketClass.GetValueOnGameThread();
	if (!Path.IsEmpty())
	{
		if (UClass* Cls = LoadClass<AAVRocket>(nullptr, *Path, nullptr, LOAD_Quiet | LOAD_NoWarn))
		{
			return Cls;
		}
	}
	return AAVRocket::StaticClass();
}

AAVRocket* UAVRocketSubsystem::FindNearestRocket() const
{
	const APlayerController* PC = GetWorld()->GetFirstPlayerController();
	const FVector From = PC && PC->GetPawn() ? PC->GetPawn()->GetActorLocation() : FVector::ZeroVector;
	AAVRocket* Best = nullptr;
	double BestD = TNumericLimits<double>::Max();
	for (TActorIterator<AAVRocket> It(GetWorld()); It; ++It)
	{
		const UAVRocketMovementComponent* Move = It->GetRocketMovement();
		if (Move && Move->IsAway())
		{
			continue; // standing on another body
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

AAVRocket* UAVRocketSubsystem::GetPilotedRocket() const
{
	const APlayerController* PC = GetWorld() ? GetWorld()->GetFirstPlayerController() : nullptr;
	return PC ? Cast<AAVRocket>(PC->GetPawn()) : nullptr;
}

AAVRocket* UAVRocketSubsystem::GetCommandRocket() const
{
	if (AAVRocket* Piloted = GetPilotedRocket())
	{
		return Piloted;
	}
	if (AAVRocket* Mission = MissionRocket.Get())
	{
		return Mission;
	}
	return FindNearestRocket();
}

// --- Placement -----------------------------------------------------------------------------------

bool UAVRocketSubsystem::TestPad(const FVector& Centre, const FVector& Up, double& OutGroundHeight, int32& OutReason) const
{
	OutReason = 0;
	const FVector E1 = FVector::VectorPlaneProject(FMath::Abs(Up.Z) < 0.9 ? FVector::UpVector : FVector::ForwardVector, Up).GetSafeNormal();
	const FVector E2 = FVector::CrossProduct(Up, E1);
	FCollisionObjectQueryParams Objects;
	Objects.AddObjectTypesToQuery(ECC_WorldStatic);
	Objects.AddObjectTypesToQuery(ECC_WorldDynamic);
	FCollisionQueryParams Params(SCENE_QUERY_STAT(AVRocketPad), false);
	if (const APlayerController* PC = GetWorld()->GetFirstPlayerController())
	{
		Params.AddIgnoredActor(PC->GetPawn());
	}
	if (AAVRocket* Old = Spawned.Get())
	{
		Params.AddIgnoredActor(Old);
	}

	// Never in the sea or a lake: the water surface has no collision, so the trace finds the bed and a flat
	// shallow would pass as a pad.
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	const IAVWaterQuery* Water = Registry ? Registry->Get<IAVWaterQuery>() : nullptr;

	double MinH = 1.0e9, MaxH = -1.0e9;
	auto Probe = [&](const FVector& At) -> bool
	{
		const FVector From = At + Up * (RocketPadProbeAbove * AV::MetresToUU);
		const FVector To = At - Up * (RocketPadProbeBelow * AV::MetresToUU);
		FHitResult Hit;
		if (!GetWorld()->LineTraceSingleByObjectType(Hit, From, To, Objects, Params) || Hit.bStartPenetrating)
		{
			OutReason = 0;
			return false;
		}
		if (FVector::DotProduct(Hit.ImpactNormal, Up) < RocketPadMinUp)
		{
			OutReason = 1;
			return false;
		}
		if (Water)
		{
			const FAVWaterSample W = Water->QueryWater(Hit.ImpactPoint + Up * (0.2 * AV::MetresToUU));
			if (W.bHasWater && W.MeanDepth > -0.3)
			{
				OutReason = 5; // under the surface, or splash-close to it
				return false;
			}
		}
		const double H = FVector::DotProduct(Hit.ImpactPoint - Centre, Up) * AV::UUToMetres;
		MinH = FMath::Min(MinH, H);
		MaxH = FMath::Max(MaxH, H);
		OutReason = 2;
		return MaxH - MinH <= RocketPadTolerance;
	};
	if (!Probe(Centre))
	{
		return false;
	}
	for (const double Ring : {RocketPadInner, RocketPadOuter})
	{
		for (int32 K = 0; K < 12; ++K)
		{
			const double A = (K + (Ring > 3.0 ? 0.5 : 0.0)) * (2.0 * PI / 12.0);
			const FVector At = Centre + (E1 * FMath::Cos(A) + E2 * FMath::Sin(A)) * (Ring * AV::MetresToUU);
			if (!Probe(At))
			{
				return false;
			}
		}
	}
	// Nothing overhead: a sphere of the stack's radius plus a margin swept up its height.
	const FVector Base = Centre + Up * ((MaxH + 3.5) * AV::MetresToUU);
	FHitResult Hit;
	if (GetWorld()->SweepSingleByObjectType(Hit, Base, Base + Up * (RocketPadClearHeight * AV::MetresToUU), FQuat::Identity, Objects,
		FCollisionShape::MakeSphere(static_cast<float>(2.6 * AV::MetresToUU)), Params))
	{
		OutReason = 3;
		return false;
	}
	OutGroundHeight = MaxH;
	return true;
}

void UAVRocketSubsystem::BeginPadSearch(const APawn& Pawn, FPadSearch& Search) const
{
	Search = FPadSearch();
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	if (!Frames)
	{
		return;
	}
	Search.P = Pawn.GetActorLocation();
	const AV::DVec3 UpD = Frames->EngineToFrameLocal(Search.P).Normalized();
	Search.Up = FVector(UpD.X, UpD.Y, UpD.Z);
	Search.E1 = FVector::VectorPlaneProject(Pawn.GetActorForwardVector(), Search.Up).GetSafeNormal();
	Search.E2 = FVector::CrossProduct(Search.Up, Search.E1);
	for (TActorIterator<AAVAircraft> It(GetWorld()); It; ++It) { Search.Others.Add(It->GetActorLocation()); }
	for (TActorIterator<AAVSaucer> It(GetWorld()); It; ++It) { Search.Others.Add(It->GetActorLocation()); }
	Search.Ring = RocketSearchMin;
	Search.bActive = true;
}

int32 UAVRocketSubsystem::StepPadSearch(FPadSearch& Search, double BudgetSeconds, FVector& OutGround, FVector& OutUp, FVector& OutDorsal) const
{
	if (!Search.bActive)
	{
		return -1;
	}
	const double Start = FPlatformTime::Seconds();
	++Search.Frames;
	auto Spend = [&Search, Start]() { Search.Seconds += FPlatformTime::Seconds() - Start; };
	for (; Search.Ring <= RocketSearchMax; Search.Ring += RocketSearchStep, Search.Heading = 0)
	{
		const double R = Search.Ring;
		const int32 Headings = 16 + static_cast<int32>(R / 25.0) * 2;
		for (; Search.Heading < Headings; ++Search.Heading)
		{
			if (FPlatformTime::Seconds() - Start > BudgetSeconds)
			{
				Spend();
				return 0; // resume next frame at this candidate
			}
			const double A = (Search.Heading + 0.5 * FMath::Fmod(R / RocketSearchStep, 2.0)) * (2.0 * PI / Headings);
			const FVector Dir = Search.E1 * FMath::Cos(A) + Search.E2 * FMath::Sin(A);
			const FVector C = Search.P + Dir * (R * AV::MetresToUU);
			if (AV::Parking::InWalkingLane(R, A))
			{
				continue; // in view, but not in the way
			}
			++Search.Candidates;
			bool bNear = false;
			for (const FVector& O : Search.Others)
			{
				bNear |= FVector::Dist(O, C) < RocketVehicleClearance * AV::MetresToUU;
			}
			double Ground = 0.0;
			int32 Reason = 4;
			if (bNear || !TestPad(C, Search.Up, Ground, Reason))
			{
				++Search.Rejects[bNear ? 4 : FMath::Clamp(Reason, 0, 5)];
				continue;
			}
			OutGround = C + Search.Up * (Ground * AV::MetresToUU);
			OutUp = Search.Up;
			OutDorsal = -Dir; // windows and the exit side toward the player
			Search.bActive = false;
			Spend();
			UE_LOG(LogAVFlight, Log, TEXT("Rocket pad search: found at %.0f m after %d candidates, %.1f ms of game thread over %d frames."),
				R, Search.Candidates, Search.Seconds * 1000.0, Search.Frames);
			return 1;
		}
	}
	Search.bActive = false;
	Spend();
	if (Search.FoundNoGround())
	{
		UE_LOG(LogAVFlight, Verbose, TEXT("Rocket pad search: no ground around the player yet."));
		return -1;
	}
	UE_LOG(LogAVFlight, Warning, TEXT("Rocket pad search %.0f-%.0f m: rejected %d no ground, %d steep, %d uneven, %d obstructed overhead, %d near other craft, %d wet (%.1f ms over %d frames)."),
		RocketSearchMin, RocketSearchMax, Search.Rejects[0], Search.Rejects[1], Search.Rejects[2], Search.Rejects[3], Search.Rejects[4], Search.Rejects[5],
		Search.Seconds * 1000.0, Search.Frames);
	return -1;
}

bool UAVRocketSubsystem::FindPad(const APawn& Pawn, FVector& OutGround, FVector& OutUp, FVector& OutDorsal) const
{
	FPadSearch Search; // a console request: all at once
	BeginPadSearch(Pawn, Search);
	return StepPadSearch(Search, 1.0e9, OutGround, OutUp, OutDorsal) == 1;
}

bool UAVRocketSubsystem::PlaceRocket(const FVector& Ground, const FVector& Up, const FVector& Dorsal, const FString& Why)
{
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	if (!Frames)
	{
		return false;
	}
	AAVRocket* Rocket = Spawned.Get();
	if (Rocket && Rocket->GetRocketMovement()->IsAway())
	{
		Rocket = nullptr; // the last one stands on another body and stays there: this world gets its own
	}
	if (Rocket && Rocket->IsOccupied())
	{
		UE_LOG(LogAVFlight, Warning, TEXT("AV.Rocket.Spawn: the rocket is being flown."));
		return false;
	}
	const FQuat Upright = FRotationMatrix::MakeFromXZ(Up, Dorsal).ToQuat();
	const double PlaceStart = FPlatformTime::Seconds();
	if (!Rocket)
	{
		FActorSpawnParameters Params;
		Params.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
		Rocket = GetWorld()->SpawnActor<AAVRocket>(ResolveRocketClass(), Ground, Upright.Rotator(), Params);
		Spawned = Rocket;
	}
	if (!Rocket)
	{
		return false;
	}
	UAVRocketMovementComponent* Move = Rocket->GetRocketMovement();
	Rocket->Refit(true); // fresh tanks, look state and no debris...
	Move->PlaceOnGround(Frames->EngineToFrameLocal(Ground), AV::ToDVec(Dorsal), true); // ...standing on this pad
	const APlayerController* PC = GetWorld()->GetFirstPlayerController();
	UE_LOG(LogAVFlight, Log, TEXT("Rocket placed %.0f m from the player (%s); spawn, meshes and refit took %.1f ms."),
		PC && PC->GetPawn() ? FVector::Dist(PC->GetPawn()->GetActorLocation(), Ground) * AV::UUToMetres : 0.0, *Why,
		(FPlatformTime::Seconds() - PlaceStart) * 1000.0);
	return true;
}

bool UAVRocketSubsystem::SpawnNearPlayer()
{
	const APlayerController* PC = GetWorld()->GetFirstPlayerController();
	const APawn* Pawn = PC ? PC->GetPawn() : nullptr;
	if (!Pawn)
	{
		return false;
	}
	FVector Ground, Up, Dorsal;
	if (FindPad(*Pawn, Ground, Up, Dorsal))
	{
		return PlaceRocket(Ground, Up, Dorsal, TEXT("clear pad"));
	}
	UE_LOG(LogAVFlight, Warning, TEXT("AV.Rocket.Spawn: no clear, level pad 60-400 m from the player (try open ground)."));
	return false;
}

bool UAVRocketSubsystem::PlaceInOrbit(AAVRocket* Rocket, double AltitudeKm)
{
	if (!Rocket)
	{
		return false;
	}
	UAVRocketMovementComponent* Move = Rocket->GetRocketMovement();
	UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const AV::BodyEnvironmentModel* Model = Frames ? Frames->GetActiveEnvironmentModel() : nullptr;
	if (!Model || Model->bDeepAtmosphere)
	{
		UE_LOG(LogAVFlight, Warning, TEXT("AV.Rocket.Orbit: needs a solid body in the active frame."));
		return false;
	}
	const double R = Model->Radius;
	const double H = AltitudeKm > 0.0 ? AltitudeKm * 1000.0 : Rocket->DefaultOrbitAltitude();
	const double Mu = Model->SurfaceGravity * R * R;
	// Over the rocket's current place, heading east (with the spin), frame-relative velocity.
	AV::DVec3 Up = Move->GetState().Position.Normalized();
	if (Up.LengthSquared() < 0.5)
	{
		Up = {1.0, 0.0, 0.0};
	}
	const AV::FrameState& F = Frames->GetActiveFrameState();
	AV::DVec3 Spin = F.Orientation.Unrotate(F.AngularVelocity);
	AV::DVec3 Axis = Spin.LengthSquared() > 1e-18 ? Spin.Normalized() : AV::DVec3{0.0, 0.0, 1.0};
	AV::DVec3 East = AV::Cross(Axis, Up);
	if (East.LengthSquared() < 1e-6)
	{
		East = AV::Cross(AV::DVec3{1.0, 0.0, 0.0}, Up);
	}
	East = East.Normalized();
	const AV::DVec3 Position = Up * (R + H);
	const AV::DVec3 Inertial = East * FMath::Sqrt(Mu / (R + H));
	const AV::DVec3 Velocity = Inertial - AV::Cross(Spin, Position);

	AV::Rocket::RocketState& St = Move->GetMutableState();
	const AV::Rocket::RocketSpec& S = Move->GetPureSpec();
	Move->ClearDebris();
	AV::Rocket::ResetVehicle(S, St);
	for (int32 I = 0; I < S.ShipIndex(); ++I)
	{
		St.Propellant[I] = 0.0;
	}
	St.FirstStage = S.ShipIndex();
	St.Phase = AV::Rocket::RocketPhase::Flying;
	AV::Rocket::RocketControls& C = Move->GetControls();
	C.bEngineOn = false;
	C.Throttle = 0.0;
	C.Guidance = AV::Rocket::RocketGuidance::Prograde;
	// Nose prograde, belly toward the planet.
	const AV::DQuat Q = AV::Rocket::LookOrientation(Velocity.Normalized(), Up);
	// A 160 km jump: when the rocket is the focus, move it through the frame system so the engine
	// origin comes along (the pilot is attached and would otherwise sit 160 km from the origin).
	const UAVFrameAnchorComponent* Focus = Frames->GetFocus();
	if (Focus && Focus->GetOwner() == Rocket && !Frames->TeleportFocus(Frames->GetActiveFrameId(), Position))
	{
		UE_LOG(LogAVFlight, Warning, TEXT("AV.Rocket.Orbit: the frame system refused the move; placing the rocket directly."));
	}
	Move->SetSimKinematics(Position, Velocity, Q, AV::DVec3{});
	Watched.Reset(); // the phase log restarts from this state instead of reporting the jump as a change
	UE_LOG(LogAVFlight, Log, TEXT("Rocket: shuttle in a %.0f km circular orbit (%.0f m/s inertial)."), H / 1000.0, Inertial.Length());
	return true;
}

// --- Mission check -------------------------------------------------------------------------------

void UAVRocketSubsystem::StartMission(const FString& Part)
{
	MissionPart = Part == TEXT("ascent") || Part == TEXT("land") ? Part : FString(TEXT("full"));
	AAVRocket* Rocket = GetPilotedRocket();
	if (!Rocket)
	{
		Rocket = FindNearestRocket();
		if (!Rocket && SpawnNearPlayer())
		{
			Rocket = Spawned.Get();
		}
	}
	if (!Rocket)
	{
		UE_LOG(LogAVFlight, Warning, TEXT("Rocket mission: ABORTED (no rocket and no pad for one)."));
		return;
	}
	MissionRocket = Rocket;
	MissionPassed = MissionFailed = 0;
	MissionTimer = 0.0f;
	StageTimer = 0.0f;
	MaxTouchdownSpeed = 0.0;
	RestSeconds = 0.0f;
	// Fly it from the seat: the vehicle becomes the streaming focus, so the ground it lands on is loaded.
	if (!Rocket->IsOccupied())
	{
		const APlayerController* PC = GetWorld()->GetFirstPlayerController();
		if (APawn* Pawn = PC ? PC->GetPawn() : nullptr)
		{
			if (Pawn != Rocket && !Rocket->BoardPawn(Pawn))
			{
				UE_LOG(LogAVFlight, Log, TEXT("Rocket mission: could not board (flying unmanned; distant terrain uses the analytic surface)."));
			}
		}
	}
	MissionStage = EAVRocketMissionStage::Board;
	UE_LOG(LogAVFlight, Log, TEXT("Rocket mission (%s): starting with %s."), *MissionPart, *Rocket->GetName());
}

void UAVRocketSubsystem::MissionResult(bool bPass, const FString& What)
{
	(bPass ? MissionPassed : MissionFailed)++;
	UE_LOG(LogAVFlight, Log, TEXT("Rocket mission %s: %s"), bPass ? TEXT("PASS") : TEXT("FAIL"), *What);
}

void UAVRocketSubsystem::EndMission()
{
	UE_LOG(LogAVFlight, Log, TEXT("Rocket mission (%s): %s (%d passed, %d failed, %.0f s)."), *MissionPart,
		MissionFailed == 0 && MissionPassed > 0 ? TEXT("PASS") : TEXT("FAIL"), MissionPassed, MissionFailed, MissionTimer);
	MissionStage = EAVRocketMissionStage::Off;
}

void UAVRocketSubsystem::TickMission(float DeltaTime)
{
	if (MissionStage == EAVRocketMissionStage::Off)
	{
		return;
	}
	AAVRocket* Rocket = MissionRocket.Get();
	if (!Rocket)
	{
		MissionResult(false, TEXT("the rocket is gone"));
		EndMission();
		return;
	}
	UAVRocketMovementComponent* Move = Rocket->GetRocketMovement();
	if (Move->IsAway())
	{
		MissionResult(false, FString::Printf(TEXT("the player left %s without the rocket"), *Move->GetBodyId().ToString()));
		EndMission();
		return;
	}
	MissionTimer += DeltaTime;
	StageTimer += DeltaTime;
	const AV::Rocket::RocketState& St = Move->GetState();
	const AV::Rocket::RocketSpec& S = Move->GetPureSpec();
	const bool bDestroyed = St.Phase == AV::Rocket::RocketPhase::Destroyed;
	const double Target = Move->GetControls().TargetApoapsis;

	switch (MissionStage)
	{
	case EAVRocketMissionStage::Board:
		if (StageTimer < 1.5f)
		{
			return; // the seat blend; the frame focus moves to the vehicle
		}
		if (MissionPart == TEXT("land"))
		{
			PlaceInOrbit(Rocket, 0.0);
			Rocket->StartLanding();
			MissionStage = EAVRocketMissionStage::Land;
		}
		else
		{
			if (St.Phase != AV::Rocket::RocketPhase::Clamped)
			{
				Rocket->Refit(true);
			}
			Rocket->StartAscent(0.0);
			MissionStage = EAVRocketMissionStage::Ascent;
		}
		StageTimer = 0.0f;
		return;

	case EAVRocketMissionStage::Ascent:
		if (bDestroyed)
		{
			MissionResult(false, FString::Printf(TEXT("ascent: vehicle lost (%s) at %.1f km, %.0f m/s"), UTF8_TO_TCHAR(AV::Rocket::FailureName(St.Failure)),
				St.Air.AltitudeMean / 1000.0, St.Air.Orbit.Speed));
			EndMission();
			return;
		}
		if (St.Gd.Phase == AV::Rocket::GuidancePhase::Orbit)
		{
			const AV::Rocket::OrbitInfo& O = St.Air.Orbit;
			const bool bAir = Move->GetLastEnvironment().bAtmosphere;
			const double MinPe = bAir ? 0.75 * Target : 0.6 * Target;
			const bool bPass = O.bClosed && O.PeriapsisAltitude > MinPe && O.ApoapsisAltitude < 1.4 * Target + 20000.0;
			MissionResult(bPass, FString::Printf(TEXT("ascent: orbit %.1f x %.1f km (target %.0f), e %.4f, %.0f s, shuttle propellant %.0f kg, separations %d"),
				O.PeriapsisAltitude / 1000.0, O.ApoapsisAltitude / 1000.0, Target / 1000.0, O.Eccentricity, StageTimer,
				St.Propellant[S.ShipIndex()], St.Separations));
			if (MissionPart == TEXT("ascent") || !bPass)
			{
				EndMission();
				return;
			}
			MissionStage = EAVRocketMissionStage::Coast;
			StageTimer = 0.0f;
			return;
		}
		if (StageTimer > 1500.0f)
		{
			MissionResult(false, FString::Printf(TEXT("ascent: no orbit after %.0f s (phase %s, AP %.1f km, PE %.1f km)"), StageTimer,
				UTF8_TO_TCHAR(AV::Rocket::GuidancePhaseName(St.Gd.Phase)), St.Air.Orbit.ApoapsisAltitude / 1000.0, St.Air.Orbit.PeriapsisAltitude / 1000.0));
			EndMission();
		}
		return;

	case EAVRocketMissionStage::Coast:
		if (StageTimer < 30.0f)
		{
			return;
		}
		MissionResult(St.Air.Orbit.bClosed && !bDestroyed, FString::Printf(TEXT("coast: still in orbit after 30 s (PE %.1f km, AP %.1f km)"),
			St.Air.Orbit.PeriapsisAltitude / 1000.0, St.Air.Orbit.ApoapsisAltitude / 1000.0));
		Rocket->StartLanding();
		MissionStage = EAVRocketMissionStage::Land;
		StageTimer = 0.0f;
		return;

	case EAVRocketMissionStage::Land:
		if (const double Hit = Move->GetLastDiagnostics().MaxImpactSpeed; Hit > FMath::Max(1.5, MaxTouchdownSpeed))
		{
			UE_LOG(LogAVFlight, Log, TEXT("Rocket mission: a leg met the ground at %.2f m/s (vertical %.2f, across %.2f m/s, %d legs down, tilt %.1f deg, %s ground %.2f m under the axis, %s)."),
				Hit, AV::Dot(St.Velocity, St.Position.Normalized()), (St.Velocity - St.Position.Normalized() * AV::Dot(St.Velocity, St.Position.Normalized())).Length(),
				St.LegsOnGround, RocketTiltDeg(St), Move->IsUsingAnalyticGround() ? TEXT("analytic") : TEXT("terrain"), Move->GetGroundDistance(), UTF8_TO_TCHAR(AV::Rocket::GuidancePhaseName(St.Gd.Phase)));
		}
		MaxTouchdownSpeed = FMath::Max(MaxTouchdownSpeed, Move->GetLastDiagnostics().MaxImpactSpeed);
		if (bDestroyed)
		{
			MissionResult(false, FString::Printf(TEXT("landing: vehicle lost (%s) at %.1f km, %.0f m/s, phase %s"), UTF8_TO_TCHAR(AV::Rocket::FailureName(St.Failure)),
				St.Air.AltitudeMean / 1000.0, St.Velocity.Length(), UTF8_TO_TCHAR(AV::Rocket::GuidancePhaseName(St.Gd.Phase))));
			EndMission();
			return;
		}
		if (Rocket->GetDeorbitWaitSeconds() >= 0.0)
		{
			StageTimer = 0.0f; // coasting to the planned burn point: the landing clock starts at the burn
		}
		if (St.LegsOnGround > 0)
		{
			MissionStage = EAVRocketMissionStage::Settle;
			StageTimer = 0.0f;
			return;
		}
		if (StageTimer > 3000.0f)
		{
			MissionResult(false, FString::Printf(TEXT("landing: not down after %.0f s (phase %s, %.1f km)"), StageTimer,
				UTF8_TO_TCHAR(AV::Rocket::GuidancePhaseName(St.Gd.Phase)), St.Air.AltitudeMean / 1000.0));
			EndMission();
		}
		return;

	case EAVRocketMissionStage::Settle:
	{
		MaxTouchdownSpeed = FMath::Max(MaxTouchdownSpeed, Move->GetLastDiagnostics().MaxImpactSpeed);
		const bool bStill = !bDestroyed && St.LegsOnGround >= 3 && St.Velocity.Length() < 0.2 && St.AngularVelocity.Length() < 0.05;
		RestSeconds = bStill ? RestSeconds + DeltaTime : 0.0f;
		// Still for 15 s, not 3: a ship that is slowly leaning over is caught here, not after the verdict.
		if (bDestroyed || RestSeconds > 15.0f || StageTimer > 90.0f)
		{
			const double Tilt = RocketTiltDeg(St);
			// Tilt is against the local vertical, so it includes the slope the legs stand on (sites take
			// 4 deg at most): 10 deg leaves room for uneven ground, short of the legs' ~17 deg tip-over edge.
			const bool bPass = !bDestroyed && RestSeconds > 15.0f && Tilt < 10.0 && MaxTouchdownSpeed < 3.0;
			MissionResult(bPass, FString::Printf(TEXT("landing: touchdown %.2f m/s, tilt %.1f deg, %s, integrity %.0f%%, propellant %.0f kg, RCS %.0f kg, peak belly %.0f K"),
				MaxTouchdownSpeed, Tilt, bDestroyed ? UTF8_TO_TCHAR(AV::Rocket::FailureName(St.Failure)) : TEXT("standing"), St.Integrity * 100.0,
				St.Propellant[St.FirstStage], St.RcsPropellant, St.Belly.Peak));
			EndMission();
		}
		return;
	}
	default:
		return;
	}
}

// --- Phase log -----------------------------------------------------------------------------------

void UAVRocketSubsystem::LogPhaseChanges()
{
	AAVRocket* Rocket = GetPilotedRocket();
	if (!Rocket)
	{
		Rocket = MissionRocket.Get();
	}
	if (!Rocket)
	{
		Watched.Reset();
		return;
	}
	const AV::Rocket::RocketState& St = Rocket->GetRocketMovement()->GetState();
	if (Watched.Get() != Rocket)
	{
		Watched = Rocket;
		LastGuidancePhase = static_cast<uint8>(St.Gd.Phase);
		LastVehiclePhase = static_cast<uint8>(St.Phase);
		return;
	}
	const uint8 Gp = static_cast<uint8>(St.Gd.Phase);
	const uint8 Vp = static_cast<uint8>(St.Phase);
	// Parking after a mission is bookkeeping, not a flight event.
	const bool bJustParked = Gp == LastGuidancePhase && St.Phase == AV::Rocket::RocketPhase::Parked;
	if ((Gp != LastGuidancePhase || Vp != LastVehiclePhase) && !bJustParked)
	{
		const AV::Rocket::RocketAir& Air = St.Air;
		// Height above the ground under the feet when the probe sees it (alt is above the mean radius,
		// so it reads below zero over low terrain); speeds are surface-relative, inertial in brackets.
		const double Agl = Rocket->GetRocketMovement()->GetGroundDistance();
		const FString AglText = Agl < 1.0e8 ? FString::Printf(TEXT("  AGL %.0f m"), Agl) : FString();
		UE_LOG(LogAVFlight, Log, TEXT("Rocket %s: %s%s  alt %.1f km%s  v %.0f m/s (inertial %.0f)  AP %.1f PE %.1f km  q %.1f kPa  prop %.0f kg  T+%.0f s"),
			*Rocket->GetName(), UTF8_TO_TCHAR(AV::Rocket::GuidancePhaseName(St.Gd.Phase)),
			Vp != LastVehiclePhase ? *FString::Printf(TEXT(" [vehicle %d]"), Vp) : TEXT(""), Air.AltitudeMean / 1000.0, *AglText,
			St.Velocity.Length(), Air.Orbit.Speed, Air.Orbit.ApoapsisAltitude / 1000.0, Air.Orbit.PeriapsisAltitude / 1000.0,
			Air.Qbar / 1000.0, St.Propellant[St.FirstStage], St.Time);
		if (St.Gd.Phase == AV::Rocket::GuidancePhase::Touchdown && Gp != LastGuidancePhase)
		{
			LogTouchdownGround(*Rocket);
		}
	}
	LastGuidancePhase = Gp;
	LastVehiclePhase = Vp;
}

void UAVRocketSubsystem::LogTouchdownGround(const AAVRocket& Rocket) const
{
	// How far the real flight came down from where the deorbit plan aimed, and what grows here:
	// the plan judges open ground at its own point and in rings 1.5 and 4 km round it.
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	const IAVPlanetSurface* Surface = (Frames && Registry) ? Registry->Get<IAVPlanetSurface>(Frames->GetActiveFrameId()) : nullptr;
	if (!Surface || !Surface->HasSolidSurface())
	{
		return;
	}
	const AV::DVec3 Here = Rocket.GetRocketMovement()->GetState().Position.Normalized();
	const FAVSurfacePoint Pt = Surface->QuerySurface(FVector3d(Here.X, Here.Y, Here.Z), 3);
	FString Plan = TEXT("no deorbit plan");
	FVector3d Planned;
	if (Rocket.GetPlannedTouchdown(Planned))
	{
		const double Cos = FMath::Clamp(Here.X * Planned.X + Here.Y * Planned.Y + Here.Z * Planned.Z, -1.0, 1.0);
		Plan = FString::Printf(TEXT("%.2f km from the deorbit plan's point"), FMath::Acos(Cos) * Surface->GetMeanRadius() / 1000.0);
	}
	UE_LOG(LogAVFlight, Log, TEXT("Rocket touchdown ground: %s; %s%s, slope %.1f deg, height %.0f m."), *Plan, *Pt.Biome.ToString(),
		Pt.SecondBiomeWeight > 0.02 ? *FString::Printf(TEXT(" edging %s %.0f%%"), *Pt.SecondBiome.ToString(), Pt.SecondBiomeWeight * 100.0) : TEXT(""),
		Pt.SlopeDegrees, Pt.Height);
}

// --- Body test -----------------------------------------------------------------------------------

void UAVRocketSubsystem::BodyCheck(bool bPass, const FString& What)
{
	BodyTestFails += bPass ? 0 : 1;
	UE_LOG(LogAVFlight, Log, TEXT("Rocket body test: %s %s"), bPass ? TEXT("PASS") : TEXT("FAIL"), *What);
}

void UAVRocketSubsystem::StartBodyTest(FName OtherBody)
{
	UWorld* World = GetWorld();
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	if (!World || !Frames || !Frames->HasFrame(OtherBody) || OtherBody == Frames->GetActiveFrameId() || GetPilotedRocket())
	{
		UE_LOG(LogAVFlight, Warning, TEXT("AV.Rocket.BodyTest: needs the player on foot and another body to visit (got %s)."), *OtherBody.ToString());
		return;
	}
	BodyTestHome = Frames->GetActiveFrameId();
	BodyTestOther = OtherBody;
	BodyTestFails = 0;
	AAVRocket* First = FindNearestRocket();
	if (!First && SpawnNearPlayer())
	{
		First = Spawned.Get();
	}
	if (!First)
	{
		UE_LOG(LogAVFlight, Warning, TEXT("AV.Rocket.BodyTest: no rocket here and no pad for one."));
		return;
	}
	BodyTestFirst = First;
	BodyTestSecond.Reset();
	const AV::DVec3 P = First->GetRocketMovement()->GetState().Position;
	BodyTestFirstPos = FVector3d(P.X, P.Y, P.Z);
	UE_LOG(LogAVFlight, Log, TEXT("Rocket body test: leaving %s on %s, going to %s."), *First->GetName(), *BodyTestHome.ToString(), *BodyTestOther.ToString());
	GEngine->Exec(World, *FString::Printf(TEXT("AV.Player.GotoBody %s"), *BodyTestOther.ToString()));
	BodyTestStage = 1;
	BodyTestTimer = 0.0f;
}

void UAVRocketSubsystem::TickBodyTest(float DeltaTime)
{
	if (BodyTestStage == 0)
	{
		return;
	}
	BodyTestTimer += DeltaTime;
	UWorld* World = GetWorld();
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	AAVRocket* First = BodyTestFirst.Get();
	if (!First || !Frames)
	{
		BodyCheck(false, TEXT("the first rocket is gone"));
		BodyTestStage = 0;
		return;
	}
	const UAVRocketMovementComponent* FirstMove = First->GetRocketMovement();
	switch (BodyTestStage)
	{
	case 1: // arriving on the other body
		if (BodyTestTimer < 3.0f)
		{
			return;
		}
		BodyCheck(Frames->GetActiveFrameId() == BodyTestOther, FString::Printf(TEXT("player now on %s"), *Frames->GetActiveFrameId().ToString()));
		BodyCheck(FirstMove->IsAway() && First->IsHidden() && !First->GetActorEnableCollision(),
			FString::Printf(TEXT("%s stays on %s (away, hidden, no collision)"), *First->GetName(), *BodyTestHome.ToString()));
		BodyCheck(FindNearestRocket() != First, TEXT("commands here do not see it"));
		BodyCheck(!First->CanInteract_Implementation(World->GetFirstPlayerController() ? World->GetFirstPlayerController()->GetPawn() : nullptr),
			TEXT("it cannot be boarded from here"));
		{
			AAVRocket* Second = FindNearestRocket();
			if (!Second && SpawnNearPlayer())
			{
				Second = Spawned.Get();
			}
			BodyTestSecond = Second;
			BodyCheck(Second && Second != First && !Second->GetRocketMovement()->IsAway(),
				FString::Printf(TEXT("%s gets its own rocket (%s)"), *BodyTestOther.ToString(), Second ? *Second->GetName() : TEXT("none")));
		}
		BodyTestStage = 2;
		BodyTestTimer = 0.0f;
		return;
	case 2: // the other body's rocket stands; go home
		if (BodyTestTimer < 5.0f)
		{
			return;
		}
		if (AAVRocket* Second = BodyTestSecond.Get())
		{
			const AV::Rocket::RocketState& St = Second->GetRocketMovement()->GetState();
			BodyCheck(St.Phase != AV::Rocket::RocketPhase::Destroyed && RocketTiltDeg(St) < 10.0,
				FString::Printf(TEXT("%s stands on %s (tilt %.1f deg)"), *Second->GetName(), *BodyTestOther.ToString(), RocketTiltDeg(St)));
		}
		GEngine->Exec(World, *FString::Printf(TEXT("AV.Player.GotoBody %s"), *BodyTestHome.ToString()));
		BodyTestStage = 3;
		BodyTestTimer = 0.0f;
		return;
	case 3: // back home
		if (BodyTestTimer < 3.0f)
		{
			return;
		}
		{
			const AV::DVec3 P = FirstMove->GetState().Position;
			const double Moved = (FVector3d(P.X, P.Y, P.Z) - BodyTestFirstPos).Length();
			const AV::DVec3 Drawn = Frames->EngineToFrameLocal(First->GetActorLocation());
			const double DrawnOff = (FVector3d(Drawn.X, Drawn.Y, Drawn.Z) - BodyTestFirstPos).Length();
			BodyCheck(Frames->GetActiveFrameId() == BodyTestHome, FString::Printf(TEXT("player back on %s"), *Frames->GetActiveFrameId().ToString()));
			BodyCheck(!FirstMove->IsAway() && !First->IsHidden() && First->GetActorEnableCollision(),
				FString::Printf(TEXT("%s is back in the world"), *First->GetName()));
			BodyCheck(Moved < 1.0 && DrawnOff < 1.0, FString::Printf(TEXT("where it stood (sim %.2f m, drawn %.2f m off)"), Moved, DrawnOff));
			if (AAVRocket* Second = BodyTestSecond.Get())
			{
				BodyCheck(Second->GetRocketMovement()->IsAway(), FString::Printf(TEXT("%s stayed on %s"), *Second->GetName(), *BodyTestOther.ToString()));
			}
		}
		UE_LOG(LogAVFlight, Log, TEXT("Rocket body test: %s (%d failed)."), BodyTestFails == 0 ? TEXT("PASSED") : TEXT("FAILED"), BodyTestFails);
		BodyTestStage = 0;
		return;
	default:
		BodyTestStage = 0;
		return;
	}
}

// --- Tick ----------------------------------------------------------------------------------------

void UAVRocketSubsystem::Tick(float DeltaTime)
{
	TickMission(DeltaTime);
	TickBodyTest(DeltaTime);
	LogPhaseChanges();
	if (const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this))
	{
		if (Frames->GetActiveFrameId() != AutoSpawnBody)
		{
			// Arrived on another body: rockets left elsewhere do not count, so this one may get its own.
			AutoSpawnBody = Frames->GetActiveFrameId();
			bAutoSpawnDone = false;
			AutoTries = 0;
			StillSeconds = 0.0f;
			RetrySeconds = 0.0f;
			AutoSearch = FPadSearch();
		}
	}
	const APlayerController* PC = GetWorld()->GetFirstPlayerController();
	const APawn* Pawn = PC ? PC->GetPawn() : nullptr;
	const bool bWanted = !bAutoSpawnDone && CVarRocketAutoSpawn.GetValueOnGameThread() != 0;
	const bool bOnFoot = Pawn && !Pawn->IsA<AAVAircraft>() && !Pawn->IsA<AAVSaucer>() && !Pawn->IsA<AAVRocket>();
	UAVStartHoldSubsystem* Hold = GetWorld()->GetSubsystem<UAVStartHoldSubsystem>();
	const AV::Start::Phase Phase = Hold ? Hold->GetPhase() : AV::Start::Phase::Open;
	const bool bHidden = Phase == AV::Start::Phase::PlaceStands;
	if (Hold)
	{
		// Placed is not enough behind the curtain: its parts still turn into Nanite meshes over the next frames.
		const UAVNaniteTwins* Twins = bHidden && Spawned.IsValid() ? Spawned->FindComponentByClass<UAVNaniteTwins>() : nullptr;
		Hold->SetPending(AV::Start::Work::Rocket, (bWanted && bOnFoot && AutoTries == 0) || (Twins && !Twins->IsSettled()));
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
	if (StillSeconds <= 0.0f && !bHidden)
	{
		AutoSearch.bActive = false; // the player moved: search again around where they stop
	}
	RetrySeconds -= DeltaTime;
	// After the aircraft (2 s) and the saucer (4 s): their pads are taken into account here.
	// Behind the start curtain the same order holds, but without the pauses.
	if (Phase == AV::Start::Phase::Loading || (bHidden && (Hold->GetHolds().IsPending(AV::Start::Work::Aircraft) || Hold->GetHolds().IsPending(AV::Start::Work::Saucer))))
	{
		return;
	}
	// Nobody sees it there, so a player who already walks gets it as well, not half a minute later in full view.
	if ((!bHidden && StillSeconds < 6.0f) || RetrySeconds > 0.0f)
	{
		return;
	}
	if (FindNearestRocket())
	{
		bAutoSpawnDone = true; // one already stands on this body
		return;
	}
	// Spread over frames: a full search can run thousands of traces (Kanpeki: start-up frames at
	// 25-45 fps while the rocket was placed, next to the aircraft's own spawn search).
	if (!AutoSearch.bActive)
	{
		BeginPadSearch(*Pawn, AutoSearch);
	}
	FVector Ground, Up, Dorsal;
	const int32 Result = StepPadSearch(AutoSearch, FMath::Max(bHidden ? 20.0 : 0.1, double(CVarRocketPadSearchBudgetMs.GetValueOnGameThread())) / 1000.0, Ground, Up, Dorsal);
	if (Result == 0)
	{
		return; // more next frame
	}
	if (Result == 1)
	{
		bAutoSpawnDone = PlaceRocket(Ground, Up, Dorsal, TEXT("auto"));
	}
	RetrySeconds = 4.0f;
	if (Result != 1 && AutoSearch.FoundNoGround())
	{
		return; // the land is still being made: that was no try
	}
	if (++AutoTries >= 8 && !bAutoSpawnDone)
	{
		UE_LOG(LogAVFlight, Log, TEXT("Rocket: no clear pad near the player after %d tries; AV.Rocket.Spawn tries again from elsewhere."), AutoTries);
		bAutoSpawnDone = true;
	}
}

void UAVRocketSubsystem::CollectOverlay(TArray<FString>& Lines) const
{
	if (MissionStage != EAVRocketMissionStage::Off)
	{
		static const TCHAR* Names[] = {TEXT("off"), TEXT("boarding"), TEXT("ascent"), TEXT("coast"), TEXT("landing"), TEXT("settling")};
		Lines.Add(FString::Printf(TEXT("Rocket mission (%s): %s  %.0f s  passed %d failed %d"), *MissionPart,
			Names[static_cast<int32>(MissionStage)], MissionTimer, MissionPassed, MissionFailed));
	}
	const AAVRocket* Rocket = Spawned.Get();
	const APlayerController* PC = GetWorld() ? GetWorld()->GetFirstPlayerController() : nullptr;
	if (Rocket && PC && PC->GetPawn() && PC->GetPawn() != Rocket)
	{
		Lines.Add(FString::Printf(TEXT("Rocket: %.0f m away (E at its base, AV.Rocket.Board)"),
			FVector::Dist(PC->GetPawn()->GetActorLocation(), Rocket->GetActorLocation()) * AV::UUToMetres));
	}
}
