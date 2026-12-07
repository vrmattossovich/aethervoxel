// Copyright AetherVoxel. All rights reserved.

#include "AVOrbitalSubsystem.h"
#include "AVOrbitalModule.h"
#include "AVCoreConversions.h"
#include "Contracts/AVDensitySource.h"
#include "Contracts/AVEnvironmentQuery.h"
#include "Contracts/AVPlanetDescription.h"
#include "Debug/AVDebugSubsystem.h"
#include "Debug/AVStats.h"
#include "Events/AVCoreEvents.h"
#include "Frames/AVFrameAnchorComponent.h"
#include "Frames/AVFrameSource.h"
#include "Frames/AVFrameSubsystem.h"
#include "Pure/AVHash.h"
#include "Services/AVServiceRegistry.h"
#include "Stubs/AVStubServices.h"
#include "Time/AVUniversalClockSubsystem.h"

#include "Camera/PlayerCameraManager.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/Engine.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "GameFramework/PlayerController.h"
#include "HAL/IConsoleManager.h"
#include "HAL/PlatformTime.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Materials/MaterialInterface.h"
#include "Math/RotationMatrix.h"

DECLARE_CYCLE_STAT(TEXT("Orbital update"), STAT_AV_OrbitalUpdate, STATGROUP_AetherVoxel);
DECLARE_CYCLE_STAT(TEXT("Orbital cruise step"), STAT_AV_OrbitalCruise, STATGROUP_AetherVoxel);

static TAutoConsoleVariable<bool> CVarOrbitalEnable(
	TEXT("AV.Orbital.Enable"), true,
	TEXT("Register the Keplerian star system (AVOrbital) at BeginPlay. 0 leaves the WS0 test system alone."));

static TAutoConsoleVariable<bool> CVarOrbitalImpostors(
	TEXT("AV.Orbital.Impostors"), true,
	TEXT("Draw distant bodies (every body but the active one) as lit spheres."));

static TAutoConsoleVariable<float> CVarImpostorDistance(
	TEXT("AV.Orbital.ImpostorDistance"), 80000.0f,
	TEXT("Metres from the camera at which distant-body impostors are drawn (scaled to their true angular size)."));

static TAutoConsoleVariable<float> CVarActiveImpostorAltitude(
	TEXT("AV.Orbital.ActiveImpostorAltitude"), 2.0f,
	TEXT("Above this altitude (in body radii) the active body is drawn as an impostor too, covering terrain that has not streamed yet."));

static TAutoConsoleVariable<float> CVarSoakTimeout(
	TEXT("AV.Orbital.SoakTimeout"), 900.0f,
	TEXT("Real seconds each AV.Orbital.Soak leg may take before it counts as failed."));

namespace
{
	/** A body's rotating frame on Keplerian rails. Pure in T; shares the immutable system. */
	class FAVKeplerFrameSource final : public IAVFrameSource
	{
	public:
		FAVKeplerFrameSource(TSharedPtr<const AV::Orbital::StarSystem> InSystem, int32 InIndex)
			: System(MoveTemp(InSystem)), Index(InIndex) {}

		virtual AV::FrameState Evaluate(double UniversalTime) const override { return System->BodyFrame(Index, UniversalTime); }
		virtual double GetSphereOfInfluence() const override { return System->Body(Index).SoiRadius; }
		virtual const AV::BodyEnvironmentModel* GetEnvironmentModel() const override { return &System->Body(Index).Env; }

	private:
		TSharedPtr<const AV::Orbital::StarSystem> System;
		int32 Index;
	};

	/** Orientation (body -> frame) with body X along Forward and Z as close to UpHint as possible. */
	AV::DQuat BasisToQuat(const AV::DVec3& Forward, const AV::DVec3& UpHint)
	{
		const FVector F = AV::ToFVector(Forward).GetSafeNormal();
		FVector U = AV::ToFVector(UpHint);
		if (FMath::Abs(FVector::DotProduct(F, U.GetSafeNormal())) > 0.999)
		{
			U = FMath::Abs(F.Z) < 0.9 ? FVector::UpVector : FVector::ForwardVector;
		}
		return AV::ToDQuat(FRotationMatrix::MakeFromXZ(F, U).ToQuat());
	}

	FString FormatDuration(double Seconds)
	{
		if (!(Seconds >= 0.0) || Seconds > 1.0e12)
		{
			return TEXT("-");
		}
		if (Seconds < 120.0) { return FString::Printf(TEXT("%.0f s"), Seconds); }
		if (Seconds < 7200.0) { return FString::Printf(TEXT("%.1f min"), Seconds / 60.0); }
		if (Seconds < 172800.0) { return FString::Printf(TEXT("%.1f h"), Seconds / 3600.0); }
		return FString::Printf(TEXT("%.1f d"), Seconds / 86400.0);
	}

	FString FormatDistance(double Metres)
	{
		if (Metres < 0.0) { return TEXT("-"); }
		if (Metres < 1.0e4) { return FString::Printf(TEXT("%.0f m"), Metres); }
		if (Metres < 1.0e8) { return FString::Printf(TEXT("%.1f km"), Metres / 1000.0); }
		return FString::Printf(TEXT("%.2f Gm"), Metres / 1.0e9);
	}
}

// --- Console -----------------------------------------------------------------------------------------

static UAVOrbitalSubsystem* OrbitalFor(UWorld* World)
{
	return World ? World->GetSubsystem<UAVOrbitalSubsystem>() : nullptr;
}

static FAutoConsoleCommandWithWorldAndArgs GAVOrbitalWarpCmd(TEXT("AV.Orbital.Warp"),
	TEXT("AV.Orbital.Warp <factor>: request time warp (1, 2, 4 physics; 10..100000 on rails when coasting above the air)."),
	FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
	{
		if (UAVOrbitalSubsystem* O = OrbitalFor(World); O && Args.Num() > 0)
		{
			O->SetRequestedWarp(FCString::Atod(*Args[0]));
		}
	}));

static FAutoConsoleCommandWithWorld GAVOrbitalWarpUpCmd(TEXT("AV.Orbital.WarpUp"), TEXT("One time-warp level up."),
	FConsoleCommandWithWorldDelegate::CreateLambda([](UWorld* World) { if (UAVOrbitalSubsystem* O = OrbitalFor(World)) { O->StepWarp(1); } }));

static FAutoConsoleCommandWithWorld GAVOrbitalWarpDownCmd(TEXT("AV.Orbital.WarpDown"), TEXT("One time-warp level down."),
	FConsoleCommandWithWorldDelegate::CreateLambda([](UWorld* World) { if (UAVOrbitalSubsystem* O = OrbitalFor(World)) { O->StepWarp(-1); } }));

static FAutoConsoleCommandWithWorld GAVOrbitalCruiseCmd(TEXT("AV.Orbital.Cruise"),
	TEXT("Engage or leave the cruise drive (towards the nav target if set, else along the nose)."),
	FConsoleCommandWithWorldDelegate::CreateLambda([](UWorld* World) { if (UAVOrbitalSubsystem* O = OrbitalFor(World)) { O->ToggleCruise(); } }));

static FAutoConsoleCommandWithWorldAndArgs GAVOrbitalTargetCmd(TEXT("AV.Orbital.Target"),
	TEXT("AV.Orbital.Target <BodyId|None>: select the navigation target."),
	FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
	{
		if (UAVOrbitalSubsystem* O = OrbitalFor(World))
		{
			O->SetNavTarget(Args.Num() > 0 ? FName(*Args[0]) : NAME_None);
		}
	}));

static FAutoConsoleCommandWithWorldAndArgs GAVOrbitalAutopilotCmd(TEXT("AV.Orbital.Autopilot"),
	TEXT("AV.Orbital.Autopilot <BodyId> [altitude km]: fly the piloted vehicle to an orbit around a body (rails for planet <-> moon, cruise otherwise)."),
	FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
	{
		if (UAVOrbitalSubsystem* O = OrbitalFor(World); O && Args.Num() > 0)
		{
			O->StartAutopilot(FName(*Args[0]), Args.Num() > 1 ? FCString::Atod(*Args[1]) * 1000.0 : 0.0);
		}
	}));

static FAutoConsoleCommandWithWorld GAVOrbitalStopCmd(TEXT("AV.Orbital.Stop"), TEXT("Stop the autopilot, leave the cruise drive and drop to 1x."),
	FConsoleCommandWithWorldDelegate::CreateLambda([](UWorld* World) { if (UAVOrbitalSubsystem* O = OrbitalFor(World)) { O->StopAutopilot(); } }));

static FAutoConsoleCommandWithWorldAndArgs GAVOrbitalPlaceCmd(TEXT("AV.Orbital.PlaceInOrbit"),
	TEXT("AV.Orbital.PlaceInOrbit <BodyId> <altitude km>: debug, put the piloted vehicle in a circular orbit."),
	FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
	{
		if (UAVOrbitalSubsystem* O = OrbitalFor(World); O && Args.Num() > 0)
		{
			O->PlaceInOrbit(FName(*Args[0]), (Args.Num() > 1 ? FCString::Atod(*Args[1]) : 200.0) * 1000.0);
		}
	}));

static FAutoConsoleCommandWithWorld GAVOrbitalStatusCmd(TEXT("AV.Orbital.Status"), TEXT("Log the orbit readout and the star system."),
	FConsoleCommandWithWorldDelegate::CreateLambda([](UWorld* World) { if (UAVOrbitalSubsystem* O = OrbitalFor(World)) { O->LogStatus(); } }));

static FAutoConsoleCommandWithWorld GAVOrbitalSoakCmd(TEXT("AV.Orbital.Soak"),
	TEXT("Automated travel soak with the piloted vehicle: 200 km orbit -> Moon -> HomePlanet -> DuneWorld -> HomePlanet. Logs PASS/FAIL."),
	FConsoleCommandWithWorldDelegate::CreateLambda([](UWorld* World) { if (UAVOrbitalSubsystem* O = OrbitalFor(World)) { O->StartSoak(); } }));

// --- Lifecycle ---------------------------------------------------------------------------------------

UAVOrbitalSubsystem* UAVOrbitalSubsystem::Get(const UObject* WorldContext)
{
	const UWorld* World = GEngine ? GEngine->GetWorldFromContextObject(WorldContext, EGetWorldErrorMode::ReturnNull) : nullptr;
	return World ? World->GetSubsystem<UAVOrbitalSubsystem>() : nullptr;
}

bool UAVOrbitalSubsystem::DoesSupportWorldType(const EWorldType::Type WorldType) const
{
	return WorldType == EWorldType::Game || WorldType == EWorldType::PIE;
}

void UAVOrbitalSubsystem::Initialize(FSubsystemCollectionBase& Collection)
{
	Super::Initialize(Collection);
	Collection.InitializeDependency<UAVUniversalClockSubsystem>();
	Collection.InitializeDependency<UAVFrameSubsystem>(); // subscribes to the clock first: frames evaluate before we run
	Collection.InitializeDependency<UAVEventBus>();
	Collection.InitializeDependency<UAVServiceRegistry>();
	Collection.InitializeDependency<UAVDebugSubsystem>();

	if (UAVUniversalClockSubsystem* Clock = GetWorld()->GetSubsystem<UAVUniversalClockSubsystem>())
	{
		FixedStepHandle = Clock->OnFixedStep.AddUObject(this, &UAVOrbitalSubsystem::OnFixedStep);
		ClockHandle = Clock->OnClockAdvanced.AddUObject(this, &UAVOrbitalSubsystem::OnClockAdvanced);
	}
}

void UAVOrbitalSubsystem::Deinitialize()
{
	UWorld* World = GetWorld();
	if (UAVUniversalClockSubsystem* Clock = World ? World->GetSubsystem<UAVUniversalClockSubsystem>() : nullptr)
	{
		Clock->OnFixedStep.Remove(FixedStepHandle);
		Clock->OnClockAdvanced.Remove(ClockHandle);
	}
	if (UAVEventBus* Bus = World ? World->GetSubsystem<UAVEventBus>() : nullptr)
	{
		Bus->Unsubscribe(HandoffHandle);
		Bus->Unsubscribe(ServiceHandle);
	}
	if (UAVDebugSubsystem* Debug = World ? World->GetSubsystem<UAVDebugSubsystem>() : nullptr)
	{
		Debug->OnCollectOverlayLines.Remove(OverlayHandle);
	}
	if (UAVServiceRegistry* Registry = World ? World->GetSubsystem<UAVServiceRegistry>() : nullptr)
	{
		Registry->Unregister<IAVOrbitalNavigation>(this);
	}
	System.Reset();
	Super::Deinitialize();
}

void UAVOrbitalSubsystem::OnWorldBeginPlay(UWorld& InWorld)
{
	Super::OnWorldBeginPlay(InWorld);
	if (!CVarOrbitalEnable.GetValueOnGameThread())
	{
		return;
	}
	BuildSystem(true);
	RegisterFrames();

	if (UAVServiceRegistry* Registry = InWorld.GetSubsystem<UAVServiceRegistry>())
	{
		Registry->Register<IAVOrbitalNavigation>(this);
	}
	if (UAVEventBus* Bus = InWorld.GetSubsystem<UAVEventBus>())
	{
		TWeakObjectPtr<UAVOrbitalSubsystem> WeakThis(this);
		HandoffHandle = Bus->Subscribe<FAVFrameHandoffEvent>([WeakThis](const FAVFrameHandoffEvent&)
		{
			if (UAVOrbitalSubsystem* Self = WeakThis.Get()) { Self->OnHandoff(); }
		});
		// AVPlanetGen may register its descriptions after us: rebuild with them once they appear.
		ServiceHandle = Bus->Subscribe<FAVServiceChangedEvent>([WeakThis](const FAVServiceChangedEvent& E)
		{
			UAVOrbitalSubsystem* Self = WeakThis.Get();
			if (Self && E.bRegistered && E.Interface == UAVPlanetDescription::StaticClass() && Self->bBuilt)
			{
				Self->bDescriptionsApplied = false;
			}
		});
	}
	if (UAVDebugSubsystem* Debug = InWorld.GetSubsystem<UAVDebugSubsystem>())
	{
		OverlayHandle = Debug->OnCollectOverlayLines.AddUObject(this, &UAVOrbitalSubsystem::CollectOverlayLines);
	}
	bBuilt = true;
	LastRealTime = FPlatformTime::Seconds();
}

void UAVOrbitalSubsystem::BuildSystem(bool bLog)
{
	AV::Orbital::StarSystem S = AV::Orbital::MakeDefaultSystem();
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	int32 Described = 0;
	for (AV::Orbital::BodyDef& B : S.Bodies)
	{
		const FName Id(UTF8_TO_TCHAR(B.Id.c_str()));
		const IAVPlanetDescription* Desc = Registry ? Registry->Get<IAVPlanetDescription>(Id) : nullptr;
		if (!Desc)
		{
			continue;
		}
		const FAVPlanetDescriptionInfo& Info = Desc->GetPlanetDescription();
		if (Info.MeanRadius <= 0.0 || Info.SurfaceGravity <= 0.0)
		{
			continue;
		}
		B.Env = AV::MakeEnvironmentModel(Info);
		B.bSolidSurface = Info.bSolidSurface;
		B.Mu = 0.0; // recomputed from the described gravity
		++Described;
	}
	S.Finalize();
	// Keep the moon tidally locked to the (possibly re-described) planet.
	if (S.Bodies.size() > 1 && S.Bodies[1].Parent == 0)
	{
		AV::Orbital::BodyDef& Moon = S.Bodies[1];
		Moon.Spin.RotationPeriod = AV::Orbital::OrbitalPeriod(Moon.Orbit.SemiMajorAxis, S.Bodies[0].Mu);
	}

	const std::vector<std::string> Errors = S.Validate();
	if (!Errors.empty())
	{
		for (const std::string& E : Errors)
		{
			UE_LOG(LogAVOrbital, Error, TEXT("Star system: %hs"), E.c_str());
		}
		UE_LOG(LogAVOrbital, Error, TEXT("Star system invalid with planet descriptions; using the built-in values."));
		S = AV::Orbital::MakeDefaultSystem();
	}
	System = MakeShared<const AV::Orbital::StarSystem>(MoveTemp(S));
	bDescriptionsApplied = Described > 0;

	if (bLog)
	{
		for (const AV::Orbital::BodyDef& B : System->Bodies)
		{
			UE_LOG(LogAVOrbital, Log, TEXT("%hs: r %.0f km, g %.2f, SOI %.0f km, orbit a %.4g m e %.3f, air top %.0f km, day %.1f h"),
				B.Id.c_str(), B.Env.Radius / 1000.0, B.Env.SurfaceGravity, B.SoiRadius / 1000.0, B.Orbit.SemiMajorAxis,
				B.Orbit.Eccentricity, B.AtmosphereTop() / 1000.0, B.Spin.RotationPeriod / 3600.0);
		}
	}
}

void UAVOrbitalSubsystem::RegisterFrames()
{
	UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	if (!Frames || !System.IsValid())
	{
		return;
	}
	for (int32 I = 0; I < System->NumBodies(); ++I)
	{
		Frames->RegisterFrame(BodyName(I), MakeShared<FAVKeplerFrameSource>(System, I));
	}
	if (Frames->GetActiveFrameId() == AV::SystemFrameId)
	{
		// Nobody placed the world yet (WS0 test system off): engine origin at the home north pole.
		Frames->SetActiveFrameImmediate(BodyName(0), {0.0, 0.0, System->Body(0).Env.Radius});
	}
	UE_LOG(LogAVOrbital, Log, TEXT("Registered %d Kepler frames; active frame %s."), System->NumBodies(), *Frames->GetActiveFrameId().ToString());
}

bool UAVOrbitalSubsystem::RefreshFromDescriptions()
{
	BuildSystem(false);
	RegisterFrames();
	return bDescriptionsApplied;
}

void UAVOrbitalSubsystem::EnsureFallbackServices()
{
	UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	if (!Registry || !System.IsValid())
	{
		return;
	}
	if (!Registry->Get<IAVEnvironmentQuery>())
	{
		UAVEnvironmentStub* Env = NewObject<UAVEnvironmentStub>(this);
		FallbackEnvironment = Env;
		Registry->Register<IAVEnvironmentQuery>(Env, NAME_None, AV::StubServicePriority);
	}
	for (int32 I = 0; I < System->NumBodies(); ++I)
	{
		const AV::Orbital::BodyDef& B = System->Body(I);
		const FName Id = BodyName(I);
		if (!B.bSolidSurface || Registry->Get<IAVDensitySource>(Id))
		{
			continue;
		}
		UAVSphereDensityStub* Stub = NewObject<UAVSphereDensityStub>(this);
		AV::SphereDensityModel Model;
		Model.Radius = B.Env.Radius;
		Model.BumpAmplitude = 2.0;
		Stub->Configure(Id, 0x5EED0000ull + static_cast<uint64>(I), Model);
		FallbackDensity.Add(Stub);
		Registry->Register<IAVDensitySource>(Stub, Id, AV::StubServicePriority);
		UE_LOG(LogAVOrbital, Log, TEXT("%s has no terrain generator: using a sphere stub."), *Id.ToString());
	}
}

int32 UAVOrbitalSubsystem::BodyIndex(FName BodyId) const
{
	if (!System.IsValid() || BodyId == AV::SystemFrameId)
	{
		return -1;
	}
	return System->Find(TCHAR_TO_UTF8(*BodyId.ToString()));
}

FName UAVOrbitalSubsystem::BodyName(int32 Index) const
{
	if (!System.IsValid() || Index < 0 || Index >= System->NumBodies())
	{
		return Index == -1 ? AV::SystemFrameId : NAME_None;
	}
	return FName(UTF8_TO_TCHAR(System->Body(Index).Id.c_str()));
}
