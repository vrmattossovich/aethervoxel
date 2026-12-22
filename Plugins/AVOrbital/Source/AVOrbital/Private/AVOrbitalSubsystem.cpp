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
#include "Pure/AVWormhole.h"
#include "Services/AVServiceRegistry.h"
#include "Stubs/AVStubServices.h"
#include "Time/AVUniversalClockSubsystem.h"
#include "Render/AVGasGiantLookSubsystem.h"
#include "Pure/AVGasGiantLook.h"
#include "Pure/AVGeographic.h"

#include "Camera/PlayerCameraManager.h"
#include "Components/DirectionalLightComponent.h"
#include "Engine/Texture2D.h"
#include "UObject/UObjectIterator.h"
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

static TAutoConsoleVariable<float> CVarGasImpostorAltitude(
	TEXT("AV.Orbital.GasImpostorAltitude"), 150000.0f,
	TEXT("Metres above the datum of a body with no solid surface (gas giant) above which it is drawn as a clean ")
	TEXT("impostor sphere: from there the streamed islands and the core read as noise, not as a planet."));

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

static FAutoConsoleCommandWithWorldAndArgs GAVOrbitalGasStormsCmd(TEXT("AV.Orbital.GasStorms"),
	TEXT("AV.Orbital.GasStorms [goto]: log where the active gas giant's named storms are relative to the camera (latitude, longitude, "
		 "bearing and distance along the cloud tops from the point below you); goto parks the vehicle at rest at least 2,500 km "
		 "up, looking down at about 45 degrees with its nose on the great oval."),
	FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
	{
		if (UAVOrbitalSubsystem* O = OrbitalFor(World))
		{
			O->LogGasStorms(Args.Num() > 0 && Args[0].Equals(TEXT("goto"), ESearchCase::IgnoreCase));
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

static FAutoConsoleCommandWithWorldAndArgs GAVOrbitalCoastCmd(TEXT("AV.Orbital.Coast"),
	TEXT("AV.Orbital.Coast <minutes>: skip ahead along the current orbit at full rails warp (e.g. to the night side), then back to 1x."),
	FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
	{
		if (UAVOrbitalSubsystem* O = OrbitalFor(World))
		{
			O->CoastFor((Args.Num() > 0 ? FCString::Atod(*Args[0]) : 20.0) * 60.0);
		}
	}));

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
		// Nobody placed the world yet (WS0 test system off): engine origin at the home +Z pole (AV::Geo south pole).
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

// --- Focus ---------------------------------------------------------------------------------------------

bool UAVOrbitalSubsystem::ReadFocus(FFocus& Out) const
{
	Out = FFocus();
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const UAVFrameAnchorComponent* Anchor = Frames ? Frames->GetFocus() : nullptr;
	AActor* Owner = Anchor ? Anchor->GetOwner() : nullptr;
	if (!Owner || !System.IsValid())
	{
		return false;
	}
	const FName Active = Frames->GetActiveFrameId();
	Out.Body = BodyIndex(Active);
	if (Out.Body < 0 && Active != AV::SystemFrameId)
	{
		return false; // a frame we do not own (ship interior sub-frame): no orbit here
	}
	Out.Actor = Owner;
	Out.Vehicle = Cast<IAVOrbitalVehicle>(Owner);
	FAVVehicleKinematics K;
	if (Out.Vehicle && Out.Vehicle->GetOrbitalKinematics(K))
	{
		Out.Local = {K.Position, K.Velocity};
		Out.Orientation = K.Orientation;
		Out.Status = Out.Vehicle->GetVehicleStatus();
	}
	else
	{
		Out.Vehicle = nullptr;
		Out.Local = {Frames->EngineToFrameLocal(Owner->GetActorLocation()), AV::ToMetres(Anchor->GetEngineVelocity())};
		Out.Orientation = AV::ToDQuat(Owner->GetActorQuat());
		Out.Status.bGrounded = true; // walking: never on rails
	}
	Out.Bci = AV::Orbital::FrameLocalToBci(Frames->GetActiveFrameState(), Out.Local);
	Out.bValid = true;
	return true;
}

void UAVOrbitalSubsystem::WriteFocusBci(const FFocus& F, const AV::KinematicState& Bci, const AV::DQuat* OrientationOverride)
{
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	if (!Frames || !F.Vehicle)
	{
		return;
	}
	const AV::KinematicState Local = AV::Orbital::BciToFrameLocal(Frames->GetActiveFrameState(), Bci);
	FAVVehicleKinematics K;
	K.Position = Local.Position;
	K.Velocity = Local.Velocity;
	K.Orientation = OrientationOverride ? *OrientationOverride : F.Orientation;
	K.AngularVelocity = {};
	F.Vehicle->SetOrbitalKinematics(K);
}

// --- Rails ---------------------------------------------------------------------------------------------

void UAVOrbitalSubsystem::EnterRails(const FFocus& F, double T)
{
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	if (!F.Vehicle || !Frames)
	{
		return;
	}
	bRails = true;
	RailsActor = F.Actor;
	RailsBody = F.Body;
	RailsEpoch = T;
	RailsBci = F.Bci;
	RailsAttitudeBci = (Frames->GetActiveFrameState().Orientation * F.Orientation).Normalized();
	F.Vehicle->SetExternalControl(EAVExternalControl::Rails);
}

void UAVOrbitalSubsystem::LeaveRails()
{
	if (!bRails)
	{
		return;
	}
	bRails = false;
	if (IAVOrbitalVehicle* V = Cast<IAVOrbitalVehicle>(RailsActor.Get()))
	{
		V->SetExternalControl(Cruise.bEngaged ? EAVExternalControl::Cruise : EAVExternalControl::None);
	}
	RailsActor.Reset();
}

void UAVOrbitalSubsystem::UpdateRails(double T)
{
	if (!bRails)
	{
		return;
	}
	FFocus F;
	if (!ReadFocus(F) || F.Actor != RailsActor.Get() || !F.Vehicle)
	{
		LeaveRails();
		return;
	}
	UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	if (F.Body != RailsBody)
	{
		EnterRails(F, T); // handed off outside our notice: re-seed
		return;
	}
	const AV::KinematicState Bci = AV::Orbital::Propagate(RailsBci, System->MuOf(RailsBody), T - RailsEpoch);
	const AV::DQuat Attitude = (Frames->GetActiveFrameState().Orientation.Conjugate() * RailsAttitudeBci).Normalized();
	WriteFocusBci(F, Bci, &Attitude);
	// SOI handoff and rebasing for where the vehicle is NOW (the frame subsystem ran before we moved it).
	Frames->UpdateNow();
}

void UAVOrbitalSubsystem::OnHandoff()
{
	const UAVUniversalClockSubsystem* Clock = UAVUniversalClockSubsystem::Get(this);
	FFocus F;
	if (bRails && Clock && ReadFocus(F) && F.Vehicle)
	{
		EnterRails(F, Clock->GetUniversalTime()); // continue the same conic around the new body
	}
	NextEventRefresh = 0.0;
}

// --- Clock hooks ---------------------------------------------------------------------------------------

void UAVOrbitalSubsystem::OnFixedStep(double UniversalTime, double StepSeconds)
{
	if (!Cruise.bEngaged || !System.IsValid())
	{
		return;
	}
	AV_SCOPE_CYCLE(STAT_AV_OrbitalCruise, AetherVoxel_OrbitalCruise);
	FFocus F;
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	if (!Frames || !ReadFocus(F) || !F.Vehicle)
	{
		SetCruise(false, -2);
		return;
	}
	const AV::FrameState& Fs = Frames->GetActiveFrameState();
	const AV::DQuat AttitudeBci = (Fs.Orientation * F.Orientation).Normalized();
	const bool bTargeted = Cruise.Target >= -1;
	AV::DVec3 Heading = bTargeted
		? AV::Orbital::CruiseHeading(*System, F.Body, F.Bci.Position, Cruise.Target, UniversalTime)
		: AttitudeBci.Rotate({1.0, 0.0, 0.0});
	const double Throttle = bTargeted ? 1.0 : F.Status.Throttle01;

	AV::KinematicState Ship = F.Bci;
	const bool bArrived = AV::Orbital::StepCruise(*System, CruiseParams, Cruise, F.Body, Ship, Heading, Throttle, UniversalTime, StepSeconds);

	// With a target the drive also turns the nose onto the heading (60 deg/s); free cruise leaves
	// the attitude to the pilot (the vehicle keeps flying its attitude while we move it).
	const AV::DQuat* Attitude = nullptr;
	AV::DQuat Steered;
	if (bTargeted)
	{
		const AV::DVec3 Nose = AttitudeBci.Rotate({1.0, 0.0, 0.0});
		const double Angle = std::acos(FMath::Clamp(AV::Dot(Nose, Heading), -1.0, 1.0));
		const double MaxTurn = FMath::DegreesToRadians(60.0) * StepSeconds;
		AV::DVec3 NewNose = Heading;
		if (Angle > MaxTurn)
		{
			const AV::DVec3 Axis = AV::Cross(Nose, Heading);
			NewNose = Axis.LengthSquared() > 1e-18 ? AV::DQuat::FromAxisAngle(Axis, MaxTurn).Rotate(Nose) : Heading;
		}
		const AV::DVec3 UpBci = AttitudeBci.Rotate({0.0, 0.0, 1.0});
		Steered = (Fs.Orientation.Conjugate() * BasisToQuat(NewNose, UpBci)).Normalized();
		Attitude = &Steered;
	}
	if (bArrived)
	{
		AV::Orbital::DropOutOfCruise(*System, Cruise, F.Body, Ship, Heading);
	}
	WriteFocusBci(F, Ship, Attitude);
	if (bArrived)
	{
		SetCruise(false, -2);
		UE_LOG(LogAVOrbital, Log, TEXT("Cruise: arrived at %s, %.0f km circular orbit."), *BodyName(F.Body).ToString(),
			(Ship.Position.Length() - System->RadiusOf(F.Body)) / 1000.0);
		if (bCruiseAutopilot)
		{
			bCruiseAutopilot = false;
			Readout.AutopilotStatus = FString::Printf(TEXT("Arrived at %s"), *BodyName(F.Body).ToString());
			RequestedWarp = 1.0;
		}
	}
}

void UAVOrbitalSubsystem::OnClockAdvanced(double UniversalTime, double ScaledDelta)
{
	if (!bBuilt || !System.IsValid())
	{
		return;
	}
	AV_SCOPE_CYCLE(STAT_AV_OrbitalUpdate, AetherVoxel_OrbitalUpdate);
	const double Now = FPlatformTime::Seconds();
	LastRealDelta = FMath::Clamp(Now - LastRealTime, 1.0 / 240.0, 0.25);
	LastRealTime = Now;

	if (!bDescriptionsApplied)
	{
		RefreshFromDescriptions(); // AVPlanetGen registered (or re-registered) its descriptions
		bDescriptionsApplied = true;
	}
	if (!bFallbacksChecked)
	{
		EnsureFallbackServices(); // once: every BeginPlay has run by the first clock advance
		bFallbacksChecked = true;
	}

	UpdateRails(UniversalTime);
	UpdateAutopilot(UniversalTime);
	UpdateWarp(UniversalTime);
	UpdateReadout(UniversalTime);
	UpdateImpostors(UniversalTime);
	UpdateSoak(UniversalTime);
}

// --- Autopilot, warp, cruise -------------------------------------------------------------------------

void UAVOrbitalSubsystem::UpdateAutopilot(double T)
{
	NextActionTime = TNumericLimits<double>::Max();
	if (!Autopilot.IsActive())
	{
		return;
	}
	FFocus F;
	if (!ReadFocus(F) || !F.Vehicle)
	{
		Autopilot.Stop();
		Readout.AutopilotStatus = TEXT("Stopped: no piloted vehicle");
		return;
	}
	const AV::Orbital::AutopilotPhase Before = Autopilot.Phase;
	const AV::Orbital::AutopilotOutput Out = Autopilot.Update(*System, F.Body, F.Bci, T);
	if (Out.bSetState)
	{
		if (bRails && F.Body == RailsBody)
		{
			RailsBci = Out.State;
			RailsEpoch = T;
		}
		WriteFocusBci(F, Out.State);
		UE_LOG(LogAVOrbital, Log, TEXT("Autopilot burn %.1f m/s around %s (%hs)."), Out.BurnDeltaV, *BodyName(F.Body).ToString(),
			AV::Orbital::AutopilotPhaseName(Before));
	}
	NextActionTime = Out.NextActionTime < AV::Orbital::Infinity ? Out.NextActionTime : TNumericLimits<double>::Max();
	if (Autopilot.Phase != Before)
	{
		UE_LOG(LogAVOrbital, Log, TEXT("Autopilot: %hs -> %hs %hs"), AV::Orbital::AutopilotPhaseName(Before),
			AV::Orbital::AutopilotPhaseName(Autopilot.Phase), Autopilot.Status.c_str());
	}
	Readout.AutopilotStatus = FString::Printf(TEXT("%hs %s%s%hs"), AV::Orbital::AutopilotPhaseName(Autopilot.Phase),
		*BodyName(Autopilot.Target).ToString(), Autopilot.Status.empty() ? TEXT("") : TEXT(": "), Autopilot.Status.c_str());
	if (!Autopilot.IsActive())
	{
		RequestedWarp = 1.0;
	}
}

void UAVOrbitalSubsystem::UpdateWarp(double T)
{
	UAVUniversalClockSubsystem* Clock = UAVUniversalClockSubsystem::Get(this);
	if (!Clock)
	{
		return;
	}
	WarpLimitReason.Reset();
	FFocus F;
	const bool bFocus = ReadFocus(F);
	if (Cruise.bEngaged || !bFocus)
	{
		if (RequestedWarp > 1.0)
		{
			WarpLimitReason = Cruise.bEngaged ? TEXT("cruise drive") : TEXT("no focus");
		}
		LeaveRails();
		Clock->SetWarp(FMath::Min(RequestedWarp, 1.0));
		return;
	}
	const double Fd = FMath::Clamp(LastRealDelta * 2.0, 1.0 / 120.0, 0.25);
	AV::Orbital::WarpDecision D = AV::Orbital::DecideWarp(*System, F.Body, F.Bci, T, RequestedWarp, Fd, F.Vehicle != nullptr,
		F.Status.bThrusting, F.Status.bGrounded || F.Status.bCrashed);
	if (D.Warp < RequestedWarp)
	{
		if (!F.Vehicle) { WarpLimitReason = TEXT("on foot: physics warp only"); }
		else if (F.Status.bGrounded) { WarpLimitReason = TEXT("on the ground"); }
		else if (F.Status.bThrusting) { WarpLimitReason = TEXT("drive thrusting"); }
		else if (D.LimitedBy != AV::Orbital::PatchEnd::Horizon) { WarpLimitReason = FString::Printf(TEXT("%hs ahead"), AV::Orbital::PatchEndName(D.LimitedBy)); }
		else { WarpLimitReason = TEXT("below the safe altitude"); }
	}
	if (CoastUntil >= 0.0)
	{
		if (T >= CoastUntil - 0.5 || (!D.bRails && D.Warp <= 1.0 && T > CoastUntil - 60.0))
		{
			CoastUntil = -1.0;
			RequestedWarp = 1.0;
			D.Warp = FMath::Min(D.Warp, 1.0);
			D.bRails = false;
			UE_LOG(LogAVOrbital, Log, TEXT("AV.Orbital.Coast: arrived."));
		}
		else
		{
			const double Cap = FMath::Max(1.0, (CoastUntil - T) / (2.0 * Fd));
			if (D.Warp > Cap) { D.Warp = Cap; WarpLimitReason = TEXT("coast target"); }
		}
	}
	// Never jump far past an autopilot action (burns are retroactive, but keep them close).
	if (NextActionTime < TNumericLimits<double>::Max())
	{
		const double Cap = FMath::Max(1.0, (NextActionTime - T) / (2.0 * Fd));
		if (D.Warp > Cap)
		{
			D.Warp = Cap;
			WarpLimitReason = TEXT("autopilot action");
		}
	}
	Clock->SetWarp(D.Warp);
	if (D.bRails && !bRails)
	{
		EnterRails(F, T);
	}
	else if (!D.bRails && bRails)
	{
		LeaveRails();
	}
}

void UAVOrbitalSubsystem::StepWarp(int32 Direction)
{
	const int32 Level = FMath::Clamp(AV::Orbital::WarpLevelIndex(RequestedWarp) + Direction, 0, AV::Orbital::NumWarpLevels - 1);
	SetRequestedWarp(AV::Orbital::WarpLevels[Level]);
}

void UAVOrbitalSubsystem::SetRequestedWarp(double Warp)
{
	RequestedWarp = FMath::Clamp(Warp, 0.0, AV::Orbital::WarpLevels[AV::Orbital::NumWarpLevels - 1]);
	UE_LOG(LogAVOrbital, Log, TEXT("Time warp requested: %gx"), RequestedWarp);
}

void UAVOrbitalSubsystem::SetCruise(bool bEngage, int32 Target)
{
	FFocus F;
	ReadFocus(F);
	if (bEngage)
	{
		LeaveRails();
		Cruise.bEngaged = true;
		Cruise.Speed = 0.0;
		Cruise.Target = Target;
		RequestedWarp = 1.0;
		if (F.Vehicle) { F.Vehicle->SetExternalControl(EAVExternalControl::Cruise); }
		UE_LOG(LogAVOrbital, Log, TEXT("Cruise drive engaged%s%s."), Target >= -1 ? TEXT(" to ") : TEXT(""),
			Target >= -1 ? *BodyName(Target).ToString() : TEXT(""));
		return;
	}
	const bool bWas = Cruise.bEngaged;
	Cruise.bEngaged = false;
	Cruise.Speed = 0.0;
	Cruise.Target = -2;
	if (F.Vehicle && bWas)
	{
		F.Vehicle->SetExternalControl(EAVExternalControl::None);
	}
}

bool UAVOrbitalSubsystem::ToggleCruise()
{
	FFocus F;
	if (Cruise.bEngaged)
	{
		if (ReadFocus(F) && F.Vehicle)
		{
			// Manual drop-out: circular orbit of whatever we are near, along the nose.
			AV::KinematicState Ship = F.Bci;
			AV::Orbital::CruiseState Tmp = Cruise;
			const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
			const AV::DVec3 Nose = (Frames->GetActiveFrameState().Orientation * F.Orientation).Rotate({1.0, 0.0, 0.0});
			AV::Orbital::DropOutOfCruise(*System, Tmp, F.Body, Ship, Nose);
			WriteFocusBci(F, Ship);
		}
		SetCruise(false, -2);
		bCruiseAutopilot = false;
		UE_LOG(LogAVOrbital, Log, TEXT("Cruise drive off."));
		return true;
	}
	if (!ReadFocus(F) || !F.Vehicle)
	{
		UE_LOG(LogAVOrbital, Warning, TEXT("Cruise drive: only a piloted vehicle can engage it."));
		return false;
	}
	if (F.Status.MaxVacuumAccel <= 0.0)
	{
		UE_LOG(LogAVOrbital, Warning, TEXT("Cruise drive: this vehicle has no drive."));
		return false;
	}
	if (F.Status.bGrounded || !AV::Orbital::CanEngageCruise(*System, CruiseParams, F.Body, F.Bci.Position, Readout.UniversalTime))
	{
		UE_LOG(LogAVOrbital, Warning, TEXT("Cruise drive: climb above the atmosphere and the peaks first (safe altitude %.0f km)."),
			F.Body >= 0 ? (System->Body(F.Body).SafeRadius() - System->RadiusOf(F.Body)) / 1000.0 : 0.0);
		return false;
	}
	Autopilot.Stop();
	SetCruise(true, NavTarget);
	return true;
}

FName UAVOrbitalSubsystem::CycleNavTarget()
{
	if (!System.IsValid())
	{
		return NAME_None;
	}
	NavTarget = NavTarget + 1 >= System->NumBodies() ? -2 : (NavTarget < 0 ? 0 : NavTarget + 1);
	const FName Name = NavTarget >= 0 ? BodyName(NavTarget) : NAME_None;
	UE_LOG(LogAVOrbital, Log, TEXT("Nav target: %s"), *Name.ToString());
	return Name;
}

void UAVOrbitalSubsystem::SetNavTarget(FName BodyId)
{
	NavTarget = BodyId.IsNone() ? -2 : BodyIndex(BodyId);
	if (NavTarget < 0)
	{
		NavTarget = -2;
	}
}

bool UAVOrbitalSubsystem::StartAutopilot(FName BodyId, double ArrivalAltitude)
{
	const int32 Target = BodyIndex(BodyId);
	FFocus F;
	if (!System.IsValid() || Target < 0)
	{
		UE_LOG(LogAVOrbital, Warning, TEXT("Autopilot: unknown body %s."), *BodyId.ToString());
		return false;
	}
	if (!ReadFocus(F) || !F.Vehicle)
	{
		UE_LOG(LogAVOrbital, Warning, TEXT("Autopilot: board a vehicle first."));
		return false;
	}
	const AV::Orbital::BodyDef& B = System->Body(Target);
	AutopilotAltitude = ArrivalAltitude > 0.0 ? ArrivalAltitude : (B.SafeRadius() - B.Env.Radius) + 0.1 * B.Env.Radius;
	NavTarget = Target;
	SetCruise(false, -2);

	const bool bRelated = (F.Body >= 0 && System->Body(F.Body).Parent == Target) || B.Parent == F.Body || F.Body == Target;
	const AV::Orbital::OrbitDescription O = AV::Orbital::DescribeOrbit(F.Bci, System->MuOf(F.Body));
	const bool bInOrbit = F.Body >= 0 && O.IsClosed() && O.PeriapsisRadius > System->Body(F.Body).SafeRadius();
	if (bRelated && bInOrbit)
	{
		Autopilot.Start(Target, AutopilotAltitude);
		bCruiseAutopilot = false;
		RequestedWarp = AV::Orbital::WarpLevels[AV::Orbital::NumWarpLevels - 1];
		UE_LOG(LogAVOrbital, Log, TEXT("Autopilot (rails) to %s, %.0f km orbit."), *BodyId.ToString(), AutopilotAltitude / 1000.0);
		return true;
	}
	if (F.Status.MaxVacuumAccel > 0.0 && !F.Status.bGrounded
		&& AV::Orbital::CanEngageCruise(*System, CruiseParams, F.Body, F.Bci.Position, Readout.UniversalTime))
	{
		Autopilot.Stop();
		CruiseParams.ArrivalClearance = FMath::Max(AutopilotAltitude - (B.SafeRadius() - B.Env.Radius), 1000.0);
		SetCruise(true, Target);
		bCruiseAutopilot = true;
		Readout.AutopilotStatus = FString::Printf(TEXT("Cruise to %s"), *BodyId.ToString());
		return true;
	}
	UE_LOG(LogAVOrbital, Warning, TEXT("Autopilot: reach a stable orbit above %.0f km first (or climb above the air for the cruise drive)."),
		F.Body >= 0 ? (System->Body(F.Body).SafeRadius() - System->RadiusOf(F.Body)) / 1000.0 : 0.0);
	return false;
}

bool UAVOrbitalSubsystem::CoastFor(double Seconds)
{
	FFocus F;
	const UAVUniversalClockSubsystem* Clock = UAVUniversalClockSubsystem::Get(this);
	if (!Clock || !System.IsValid() || !ReadFocus(F) || !F.Vehicle || !(Seconds > 0.0))
	{
		UE_LOG(LogAVOrbital, Warning, TEXT("AV.Orbital.Coast: needs a piloted vehicle and a positive time."));
		return false;
	}
	const double T = Clock->GetUniversalTime();
	if (F.Status.bThrusting)
	{
		UE_LOG(LogAVOrbital, Warning, TEXT("AV.Orbital.Coast: cut the throttle first."));
		return false;
	}
	if (!AV::Orbital::CanUseRails(*System, F.Body, F.Bci, false, F.Status.bGrounded || F.Status.bCrashed))
	{
		UE_LOG(LogAVOrbital, Warning, TEXT("AV.Orbital.Coast: only from a coasting orbit above the air and the peaks."));
		return false;
	}
	CoastUntil = T + Seconds;
	RequestedWarp = AV::Orbital::WarpLevels[AV::Orbital::NumWarpLevels - 1];
	UE_LOG(LogAVOrbital, Log, TEXT("AV.Orbital.Coast: %s ahead."), *FormatDuration(Seconds));
	return true;
}

void UAVOrbitalSubsystem::StopAutopilot()
{
	Autopilot.Stop();
	if (Cruise.bEngaged)
	{
		ToggleCruise();
	}
	bCruiseAutopilot = false;
	CoastUntil = -1.0;
	RequestedWarp = 1.0;
	Readout.AutopilotStatus = TEXT("Off");
}

bool UAVOrbitalSubsystem::PlaceInOrbit(FName BodyId, double AltitudeM)
{
	const int32 Body = BodyIndex(BodyId);
	UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	FFocus F;
	if (!System.IsValid() || Body < 0 || !Frames || !ReadFocus(F) || !F.Vehicle)
	{
		UE_LOG(LogAVOrbital, Warning, TEXT("PlaceInOrbit: needs a known body and a piloted vehicle."));
		return false;
	}
	StopAutopilot();
	LeaveRails();
	AV::FrameState Target;
	if (!Frames->GetFrameState(BodyId, Target))
	{
		return false;
	}
	const AV::Orbital::BodyDef& B = System->Body(Body);
	// Equatorial, prograde with the spin, above the frame's +X meridian.
	const AV::DVec3 Dir = Target.Orientation.Rotate({1.0, 0.0, 0.0});
	const AV::DVec3 Along = Target.Orientation.Rotate({0.0, 1.0, 0.0});
	const AV::KinematicState Bci = AV::Orbital::CircularOrbitState(B.Mu, B.Env.Radius + AltitudeM, Dir, Along);
	const AV::KinematicState Local = AV::Orbital::BciToFrameLocal(Target, Bci);
	if (!Frames->TeleportFocus(BodyId, Local.Position))
	{
		return false;
	}
	FFocus After;
	if (!ReadFocus(After) || !After.Vehicle)
	{
		return false;
	}
	const AV::DQuat Attitude = (Frames->GetActiveFrameState().Orientation.Conjugate() * BasisToQuat(Bci.Velocity, Bci.Position)).Normalized();
	WriteFocusBci(After, Bci, &Attitude);
	UE_LOG(LogAVOrbital, Log, TEXT("Placed in a %.0f km circular orbit around %s (%.0f m/s)."), AltitudeM / 1000.0, *BodyId.ToString(), Bci.Velocity.Length());
	return true;
}

bool UAVOrbitalSubsystem::JumpTo(FName BodyId, FString& OutMessage)
{
	const int32 Body = BodyIndex(BodyId);
	UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const UAVUniversalClockSubsystem* Clock = UAVUniversalClockSubsystem::Get(this);
	FFocus F;
	if (!System.IsValid() || Body < 0 || !Frames || !Clock)
	{
		OutMessage = FString::Printf(TEXT("Unknown body %s."), *BodyId.ToString());
		return false;
	}
	if (!ReadFocus(F) || !F.Vehicle)
	{
		OutMessage = TEXT("Board a vehicle first.");
		return false;
	}
	const double T = Clock->GetUniversalTime();
	const AV::DVec3 FromSystem = Frames->GetActiveFrameState().ToParent(F.Local).Position;
	const AV::Orbital::JumpArrival A = AV::Orbital::PlanJumpArrival(*System, Body, FromSystem, T);
	if (!A.bValid)
	{
		OutMessage = FString::Printf(TEXT("No safe arrival at %s."), *BodyId.ToString());
		return false;
	}
	StopAutopilot();
	SetCruise(false, -2);
	LeaveRails();
	RequestedWarp = 1.0;
	if (!Frames->TeleportFocus(BodyId, A.PositionLocal))
	{
		OutMessage = TEXT("Frame teleport refused.");
		return false;
	}
	FFocus After;
	if (!ReadFocus(After) || !After.Vehicle)
	{
		OutMessage = TEXT("Lost the vehicle in the jump.");
		return false;
	}
	// At rest in the target's rotating frame, facing it: the saucer holds this point on its field drive.
	FAVVehicleKinematics K;
	K.Position = A.PositionLocal;
	K.Velocity = {};
	K.Orientation = A.OrientationLocal;
	K.AngularVelocity = {};
	After.Vehicle->SetOrbitalKinematics(K);
	Frames->UpdateNow();
	NextEventRefresh = 0.0;
	OutMessage = FString::Printf(TEXT("Jumped %s to %s: %.0f km above it, on the day side."),
		*FormatDistance(A.JumpDistance), *BodyId.ToString(), A.Altitude / 1000.0);
	UE_LOG(LogAVOrbital, Log, TEXT("%s"), *OutMessage);
	return true;
}

// --- Readout -------------------------------------------------------------------------------------------

void UAVOrbitalSubsystem::UpdateReadout(double T)
{
	FFocus F;
	Readout.UniversalTime = T;
	if (const UAVUniversalClockSubsystem* Clock = UAVUniversalClockSubsystem::Get(this))
	{
		Readout.Warp = Clock->GetWarp();
	}
	Readout.RequestedWarp = RequestedWarp;
	Readout.bOnRails = bRails;
	Readout.WarpLimit = WarpLimitReason;
	Readout.bCruise = Cruise.bEngaged;
	Readout.CruiseSpeed = Cruise.Speed;
	Readout.NavTarget = NavTarget >= -1 ? BodyName(NavTarget) : NAME_None;
	if (!Autopilot.IsActive() && !bCruiseAutopilot && Readout.AutopilotStatus.IsEmpty())
	{
		Readout.AutopilotStatus = TEXT("Off");
	}
	if (!ReadFocus(F))
	{
		return;
	}
	const double Mu = System->MuOf(F.Body);
	const double Radius = System->RadiusOf(F.Body);
	const AV::Orbital::OrbitDescription O = AV::Orbital::DescribeOrbitForReadout(F.Bci, Mu); // bound always reads closed (near-radial at rest on the Moon)
	Readout.BodyId = BodyName(F.Body);
	Readout.Altitude = O.Radius - Radius;
	Readout.OrbitalSpeed = O.Speed;
	Readout.SurfaceSpeed = F.Local.Velocity.Length();
	Readout.VerticalSpeed = O.RadialSpeed;
	Readout.bClosedOrbit = O.IsClosed();
	Readout.ApoapsisAltitude = O.IsClosed() ? O.ApoapsisRadius - Radius : -1.0;
	Readout.PeriapsisAltitude = O.PeriapsisRadius - Radius;
	Readout.Eccentricity = O.Eccentricity;
	Readout.InclinationDeg = FMath::RadiansToDegrees(O.Inclination);
	Readout.Period = O.IsClosed() ? O.Period : 0.0;
	Readout.TimeToApoapsis = O.IsClosed() ? O.TimeToApoapsis : -1.0;
	Readout.TimeToPeriapsis = O.TimeToPeriapsis < AV::Orbital::Infinity ? O.TimeToPeriapsis : -1.0;
	Readout.bCruiseAvailable = F.Vehicle && F.Status.MaxVacuumAccel > 0.0 && !F.Status.bGrounded
		&& AV::Orbital::CanEngageCruise(*System, CruiseParams, F.Body, F.Bci.Position, T);
	if (NavTarget >= -1)
	{
		Readout.NavTargetDistance = (F.Bci.Position + System->RelativeState(F.Body, NavTarget, T).Position).Length() - System->RadiusOf(NavTarget);
	}

	// Sun: elevation over the local horizon and whether the body shadows the focus.
	SunInfo.Reset();
	if (F.Body >= 0)
	{
		const AV::DVec3 ToStar = (System->StateInSystem(F.Body, T).Position * -1.0).Normalized();
		const AV::DVec3 P = F.Bci.Position;
		const double Along = AV::Dot(P, ToStar);
		const bool bShadow = Along < 0.0 && (P - ToStar * Along).Length() < Radius;
		const double Elev = FMath::RadiansToDegrees(std::asin(FMath::Clamp(AV::Dot(P.Normalized(), ToStar), -1.0, 1.0)));
		SunInfo = FString::Printf(TEXT("sun %+.0f deg%s"), Elev, bShadow ? TEXT(" (in shadow: night side)") : TEXT(""));
	}

	// Air and entry heating.
	if (F.Body >= 0)
	{
		const AV::Orbital::BodyDef& B = System->Body(F.Body);
		const double Rho = B.Env.AirDensity(F.Local.Position);
		const AV::Orbital::EntryReadout E = AV::Orbital::ComputeEntry(Rho, F.Local.Velocity.Length(), F.Status.NoseRadius);
		Readout.AtmosphereTopAltitude = B.AtmosphereTop();
		Readout.bInAtmosphere = Readout.Altitude < Readout.AtmosphereTopAltitude;
		Readout.HeatFlux = E.HeatFlux;
		Readout.Plasma01 = E.Plasma;
		Readout.bRadioBlackout = E.bBlackout;
	}
	else
	{
		Readout.AtmosphereTopAltitude = 0.0;
		Readout.bInAtmosphere = false;
		Readout.HeatFlux = Readout.Plasma01 = 0.0;
		Readout.bRadioBlackout = false;
	}

	// Next trajectory event: a few times a second is plenty.
	const double Now = FPlatformTime::Seconds();
	if (Now >= NextEventRefresh)
	{
		NextEventRefresh = Now + 0.5;
		Readout.NextEvent.Reset();
		Readout.NextEventBody = NAME_None;
		Readout.TimeToNextEvent = -1.0;
		if (!F.Status.bGrounded && !Cruise.bEngaged)
		{
			AV::Orbital::PredictOptions Opt;
			Opt.MaxPatches = 2;
			Opt.Horizon = 30.0 * 86400.0;
			const std::vector<AV::Orbital::ConicPatch> P = AV::Orbital::PredictTrajectory(*System, F.Body, F.Bci, T, Opt);
			if (!P.empty() && P.front().EndReason != AV::Orbital::PatchEnd::Horizon)
			{
				const AV::Orbital::ConicPatch& First = P.front();
				Readout.NextEvent = UTF8_TO_TCHAR(AV::Orbital::PatchEndName(First.EndReason));
				Readout.NextEventBody = BodyName(First.EndReason == AV::Orbital::PatchEnd::SoiExit || First.EndReason == AV::Orbital::PatchEnd::SoiEntry
					? First.NextBody : First.Body);
				Readout.TimeToNextEvent = First.EndTime - T;
			}
		}
	}

	if (UAVEventBus* Bus = UAVEventBus::Get(this))
	{
		FAVOrbitalStateEvent Event;
		Event.State = Readout;
		Bus->Publish(Event);
	}
}

void UAVOrbitalSubsystem::CollectOverlayLines(TArray<FString>& Lines)
{
	const FAVOrbitalState& R = Readout;
	Lines.Add(FString::Printf(TEXT("Orbit     %s  alt %s  v %.0f m/s  Ap %s  Pe %s  e %.3f  i %.1f  T %s"),
		*R.BodyId.ToString(), *FormatDistance(R.Altitude), R.OrbitalSpeed, *FormatDistance(R.ApoapsisAltitude), *FormatDistance(R.PeriapsisAltitude),
		R.Eccentricity, R.InclinationDeg, *FormatDuration(R.Period)));
	Lines.Add(FString::Printf(TEXT("Travel    warp %gx%s (asked %gx%s%s)  next %s %s in %s  cruise %s%s  nav %s %s  AP %s"),
		R.Warp, R.bOnRails ? TEXT(" rails") : TEXT(""), R.RequestedWarp, R.WarpLimit.IsEmpty() ? TEXT("") : TEXT(", "), *R.WarpLimit,
		R.NextEvent.IsEmpty() ? TEXT("-") : *R.NextEvent, *R.NextEventBody.ToString(), *FormatDuration(R.TimeToNextEvent),
		R.bCruise ? *FString::Printf(TEXT("%.3g m/s"), R.CruiseSpeed) : (R.bCruiseAvailable ? TEXT("ready") : TEXT("-")), TEXT(""),
		*R.NavTarget.ToString(), *FormatDistance(R.NavTargetDistance), *R.AutopilotStatus));
	if (!SunInfo.IsEmpty())
	{
		Lines.Add(FString::Printf(TEXT("Sun       %s"), *SunInfo));
	}
	if (!GasStatus.IsEmpty())
	{
		Lines.Add(FString::Printf(TEXT("Giant     %s"), *GasStatus));
	}
	if (R.bInAtmosphere && R.HeatFlux > 1000.0)
	{
		Lines.Add(FString::Printf(TEXT("Entry     heat %.0f kW/m2  plasma %.0f%%%s"), R.HeatFlux / 1000.0, R.Plasma01 * 100.0, R.bRadioBlackout ? TEXT("  RADIO BLACKOUT") : TEXT("")));
	}
}

void UAVOrbitalSubsystem::LogStatus() const
{
	TArray<FString> Lines;
	const_cast<UAVOrbitalSubsystem*>(this)->CollectOverlayLines(Lines);
	for (const FString& L : Lines)
	{
		UE_LOG(LogAVOrbital, Display, TEXT("%s"), *L);
	}
	if (System.IsValid())
	{
		for (int32 I = 0; I < System->NumBodies(); ++I)
		{
			const AV::Orbital::BodyDef& B = System->Body(I);
			UE_LOG(LogAVOrbital, Display, TEXT("  %hs: r %.0f km, SOI %.0f km, safe altitude %.0f km"), B.Id.c_str(), B.Env.Radius / 1000.0,
				B.SoiRadius / 1000.0, (B.SafeRadius() - B.Env.Radius) / 1000.0);
		}
	}
}

// --- Impostors -----------------------------------------------------------------------------------------

static TAutoConsoleVariable<float> CVarGasImpostorFade(
	TEXT("AV.Orbital.GasImpostorFade"), 60000.0f,
	TEXT("Altitude band (m) for a gas giant's hand-off to its volumetric cloud deck. With AV.Orbital.GasTrueDepth 1 the impostor "
		 "blends to true depth (the deck shows over it) between GasImpostorAltitude + 2x and + 1x this band; with 0 it dithers "
		 "out over the band above AV.Orbital.GasImpostorAltitude."));
static TAutoConsoleVariable<int32> CVarGasTrueDepth(
	TEXT("AV.Orbital.GasTrueDepth"), 1,
	TEXT("1: the active gas giant's impostor writes depth at the true distance of its deck, so the volumetric clouds draw over it "
		 "and it fills in only where they are not drawn (no hole between the near deck and the far disc). It blends in over "
		 "AV.Orbital.GasImpostorFade above that band and the impostor stays down to AV.Orbital.GasImpostorFloor. "
		 "0: the round 5 near-to-far dither hand-off."));
static TAutoConsoleVariable<float> CVarGasImpostorFloor(
	TEXT("AV.Orbital.GasImpostorFloor"), 40000.0f,
	TEXT("With AV.Orbital.GasTrueDepth 1: metres above a gas giant's datum below which its impostor is hidden (it dithers out over "
		 "AV.Orbital.GasImpostorFloorFade above this). Keep it over the cloud-layer top: the deck covers everything below."));
static TAutoConsoleVariable<float> CVarGasImpostorFloorFade(
	TEXT("AV.Orbital.GasImpostorFloorFade"), 20000.0f,
	TEXT("Altitude band (m) above AV.Orbital.GasImpostorFloor over which the true-depth impostor dithers out."));
static TAutoConsoleVariable<float> CVarGasActiveHaze(
	TEXT("AV.Orbital.GasActiveHaze"), 0.5f,
	TEXT("Haze optical depth kept in the active gas giant's impostor once it writes true depth: the sky's aerial perspective now "
		 "hazes it by the true distance, so the analytic haze would count twice (1 = keep all, 0 = none)."));
static TAutoConsoleVariable<float> CVarGasRim(
	TEXT("AV.Orbital.GasRim"), 1.0f,
	TEXT("Brightness of a gas giant's atmospheric rim against space (0 = off; 1 = physical single scattering)."));

static TAutoConsoleVariable<FString> CVarGasHandoffTint(
	TEXT("AV.Orbital.GasHandoffTint"), TEXT("0.74 0.68 0.6"),
	TEXT("Linear RGB gain the gas-giant impostor eases into as it fades out, matching the volumetric deck it hands over to "
		 "(Kanpeki PR 26 round 3: the deck read ~20 sRGB levels darker and warmer). 1 1 1 = no match."));

static const TCHAR* GasDiscMaterialPath = TEXT("/Game/AVOrbital/Materials/M_AVGasGiant.M_AVGasGiant");
static const TCHAR* GasRimMaterialPath = TEXT("/Game/AVOrbital/Materials/M_AVGasGiantRim.M_AVGasGiantRim");
// The engine sphere is a polygon: the analytic sphere the materials trace must fit inside it.
static constexpr double GasProxyMargin = 1.03;

void UAVOrbitalSubsystem::LogGasStorms(bool bGoto)
{
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	UAVGasGiantLookSubsystem* Looks = UAVGasGiantLookSubsystem::Get(this);
	const UWorld* World = GetWorld();
	const APlayerController* PC = World ? World->GetFirstPlayerController() : nullptr;
	if (!Frames || !Looks || !PC || !PC->PlayerCameraManager)
	{
		return;
	}
	const FName Body = Frames->GetActiveFrameId();
	const AV::GasGiant::Look* Look = Looks->GetLook(Body);
	if (!Look)
	{
		UE_LOG(LogAVOrbital, Display, TEXT("AV.Orbital.GasStorms: %s is not a gas giant (jump to one first: AV.Saucer.Jump CloudGiant)."), *Body.ToString());
		return;
	}
	// The active frame is the body's own rotating frame: frame-local directions are planet-fixed.
	const AV::DVec3 Cam = Frames->EngineToFrameLocal(PC->PlayerCameraManager->GetCameraLocation());
	const AV::DVec3 Up = Cam.Normalized();
	const double R = Look->Haze.DeckRadius;
	// Latitudes, longitudes and bearings in the AV::Geo compass (north = the -Z pole), like the HUD.
	UE_LOG(LogAVOrbital, Display, TEXT("AV.Orbital.GasStorms: below you lat %.1f lon %.1f, altitude %.0f km."),
		FMath::RadiansToDegrees(AV::Geo::LatitudeRad(Cam)), FMath::RadiansToDegrees(AV::Geo::LongitudeRad(Cam)), (Cam.Length() - R) / 1000.0);
	for (const AV::GasGiant::Vortex& V : Look->Vortices)
	{
		if (V.Kind == AV::GasGiant::VortexKind::Eddy || V.Kind == AV::GasGiant::VortexKind::PolarCyclone)
		{
			continue;
		}
		const double Arc = FMath::Acos(FMath::Clamp(AV::Dot(Up, V.Centre), -1.0, 1.0));
		const AV::DVec3 T = V.Centre - Up * AV::Dot(Up, V.Centre);
		const double Bearing = AV::Geo::HeadingDeg(Up, T);
		const TCHAR* Kind = V.Kind == AV::GasGiant::VortexKind::GreatOval ? TEXT("great oval") : (V.Kind == AV::GasGiant::VortexKind::WhiteOval ? TEXT("white oval") : TEXT("barge"));
		UE_LOG(LogAVOrbital, Display, TEXT("  %-10s lat %6.1f lon %7.1f  %5.0f km across  bearing %03.0f  %6.0f km away%s"), Kind,
			FMath::RadiansToDegrees(AV::Geo::LatitudeFromSpinAxisRad(V.Lat)), FMath::RadiansToDegrees(V.Lon), 2.0 * V.HalfLon * R / 1000.0,
			Bearing, Arc * R / 1000.0, Arc < 1.0 ? TEXT("  (on the visible face)") : TEXT(""));
	}

	if (!bGoto)
	{
		return;
	}
	// Park the focus vehicle at least 2,500 km up, equatorward of the great oval, at rest
	// in the rotating frame, nose on the oval: it fills the forward view and the chase camera.
	const AV::GasGiant::Vortex* Oval = nullptr;
	for (const AV::GasGiant::Vortex& V : Look->Vortices)
	{
		Oval = V.Kind == AV::GasGiant::VortexKind::GreatOval ? &V : Oval;
	}
	FFocus F;
	if (!Oval || !ReadFocus(F) || !F.Vehicle)
	{
		UE_LOG(LogAVOrbital, Display, TEXT("AV.Orbital.GasStorms goto: board a vehicle first."));
		return;
	}
	// Outside the air (the deep atmosphere drags and damages a parked saucer at ~200 km), far enough
	// out that the whole storm and its spiral fit the frame.
	const double Alt = FMath::Max(Cam.Length() - R, 2500000.0);
	// About one altitude of arc away, so the view looks down at ~45 deg (toward the equator side).
	const double Off = FMath::Clamp(Alt / R, FMath::DegreesToRadians(2.0), FMath::DegreesToRadians(15.0)) * (Oval->Lat < 0.0 ? 1.0 : -1.0);
	const AV::DVec3 Dir = (Oval->Centre * FMath::Cos(Off) + Oval->North * FMath::Sin(Off)).Normalized();
	const AV::DVec3 Pos = Dir * (R + Alt);
	const AV::DVec3 X = (Oval->Centre * R - Pos).Normalized();
	const AV::DVec3 Z = (Dir - X * AV::Dot(Dir, X)).Normalized();
	const AV::DVec3 Y = AV::Cross(Z, X);
	StopAutopilot();
	SetCruise(false, -2);
	LeaveRails();
	RequestedWarp = 1.0;
	UAVFrameSubsystem* MutableFrames = UAVFrameSubsystem::Get(this);
	if (!MutableFrames || !MutableFrames->TeleportFocus(Body, Pos))
	{
		return;
	}
	FFocus After;
	if (ReadFocus(After) && After.Vehicle)
	{
		FAVVehicleKinematics K;
		K.Position = Pos;
		K.Velocity = {};
		K.Orientation = AV::Orbital::QuatFromAxes(X, Y, Z);
		K.AngularVelocity = {};
		After.Vehicle->SetOrbitalKinematics(K);
		MutableFrames->UpdateNow();
		UE_LOG(LogAVOrbital, Display, TEXT("AV.Orbital.GasStorms goto: parked %.0f km up, nose on the great oval."), Alt / 1000.0);
	}
}

float UAVOrbitalSubsystem::SunIlluminance()
{
	// The atmosphere sun light (index 0) is the scene's sun; AVRender fades and hides it with the
	// local day at the camera, but a planet seen from orbit is lit regardless, so keep the brightest
	// value seen (the unfaded intensity).
	UDirectionalLightComponent* L = SceneSun.Get();
	if (!L || L->GetAtmosphereSunLightIndex() != 0)
	{
		L = nullptr;
		for (TObjectIterator<UDirectionalLightComponent> It; It; ++It)
		{
			if (It->GetWorld() == GetWorld() && It->IsUsedAsAtmosphereSunLight() && It->GetAtmosphereSunLightIndex() == 0)
			{
				L = *It;
				break;
			}
		}
		SceneSun = L;
	}
	if (L && L->IsVisible())
	{
		const FLinearColor C = L->GetLightColor();
		SunIlluminanceMax = FMath::Max(SunIlluminanceMax, L->Intensity * FMath::Max3(C.R, C.G, C.B));
		SunColour = C;
	}
	return SunIlluminanceMax > 0.0f ? SunIlluminanceMax : 10.0f; // engine default sun until one is seen
}

void UAVOrbitalSubsystem::UpdateImpostors(double T)
{
	UWorld* World = GetWorld();
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	if (!World || !Frames)
	{
		return;
	}
	const bool bEnabled = CVarOrbitalImpostors.GetValueOnGameThread();
	if (!ImpostorActor && bEnabled)
	{
		UStaticMesh* Sphere = LoadObject<UStaticMesh>(nullptr, TEXT("/Engine/BasicShapes/Sphere.Sphere"));
		UMaterialInterface* Base = LoadObject<UMaterialInterface>(nullptr, TEXT("/Engine/BasicShapes/BasicShapeMaterial.BasicShapeMaterial"));
		UMaterialInterface* GasDisc = LoadObject<UMaterialInterface>(nullptr, GasDiscMaterialPath, nullptr, LOAD_NoWarn | LOAD_Quiet);
		UMaterialInterface* GasRim = LoadObject<UMaterialInterface>(nullptr, GasRimMaterialPath, nullptr, LOAD_NoWarn | LOAD_Quiet);
		if (!Sphere)
		{
			return;
		}
		FActorSpawnParameters Params;
		Params.ObjectFlags |= RF_Transient;
		ImpostorActor = World->SpawnActor<AActor>(AActor::StaticClass(), FTransform::Identity, Params);
		USceneComponent* Root = NewObject<USceneComponent>(ImpostorActor, TEXT("ImpostorRoot"));
		Root->SetMobility(EComponentMobility::Movable);
		ImpostorActor->SetRootComponent(Root);
		Root->RegisterComponent();
#if WITH_EDITOR
		ImpostorActor->SetActorLabel(TEXT("AV_BodyImpostors"));
#endif
		auto MakeShell = [&](const FString& Name)
		{
			UStaticMeshComponent* C = NewObject<UStaticMeshComponent>(ImpostorActor, *Name);
			C->SetMobility(EComponentMobility::Movable);
			C->SetStaticMesh(Sphere);
			C->SetCollisionEnabled(ECollisionEnabled::NoCollision);
			C->SetCastShadow(false);
			C->SetupAttachment(Root);
			C->SetUsingAbsoluteLocation(true);
			C->SetUsingAbsoluteRotation(true);
			C->SetUsingAbsoluteScale(true);
			return C;
		};
		bool bWarnedGas = false;
		for (int32 I = 0; I < System->NumBodies(); ++I)
		{
			UStaticMeshComponent* C = MakeShell(FString::Printf(TEXT("Impostor_%s"), *BodyName(I).ToString()));
			UStaticMeshComponent* Rim = nullptr;
			const bool bGas = !System->Body(I).bSolidSurface;
			if (bGas && GasDisc)
			{
				// Analytic sphere: the material traces the view ray against the true deck, so the limb
				// is a perfect circle at any size, and shades it with the baked map and haze optics.
				C->SetMaterial(0, UMaterialInstanceDynamic::Create(GasDisc, C));
				C->SetTranslucentSortPriority(0);
				if (GasRim)
				{
					Rim = MakeShell(FString::Printf(TEXT("ImpostorRim_%s"), *BodyName(I).ToString()));
					Rim->SetMaterial(0, UMaterialInstanceDynamic::Create(GasRim, Rim));
					Rim->RegisterComponent();
				}
			}
			else if (Base)
			{
				if (bGas && !bWarnedGas)
				{
					UE_LOG(LogAVOrbital, Warning, TEXT("AVOrbital: no %s; gas giants draw as flat spheres. Run Tools/Editor/av_setup_orbital.py."), GasDiscMaterialPath);
					bWarnedGas = true;
				}
				UMaterialInstanceDynamic* Mid = UMaterialInstanceDynamic::Create(Base, C);
				const double* Col = System->Body(I).Colour;
				Mid->SetVectorParameterValue(TEXT("Color"), FLinearColor(static_cast<float>(Col[0]), static_cast<float>(Col[1]), static_cast<float>(Col[2])));
				C->SetMaterial(0, Mid);
			}
			C->RegisterComponent();
			Impostors.Add(C);
			GasRims.Add(Rim);
		}
	}
	if (!ImpostorActor)
	{
		return;
	}

	FVector Camera = FVector::ZeroVector;
	if (const APlayerController* PC = World->GetFirstPlayerController(); PC && PC->PlayerCameraManager)
	{
		Camera = PC->PlayerCameraManager->GetCameraLocation();
	}
	const int32 Active = BodyIndex(Frames->GetActiveFrameId());
	const AV::FrameState& Fs = Frames->GetActiveFrameState();
	const double MaxDistUU = static_cast<double>(CVarImpostorDistance.GetValueOnGameThread()) * AV::MetresToUU;
	const double ActiveAltitudeRadii = static_cast<double>(CVarActiveImpostorAltitude.GetValueOnGameThread());
	const double GasHide = static_cast<double>(CVarGasImpostorAltitude.GetValueOnGameThread());
	const double GasFade = static_cast<double>(CVarGasImpostorFade.GetValueOnGameThread());
	const bool bGasTrueDepth = CVarGasTrueDepth.GetValueOnGameThread() != 0;
	const double GasFloor = static_cast<double>(CVarGasImpostorFloor.GetValueOnGameThread());
	const double GasFloorFade = static_cast<double>(CVarGasImpostorFloorFade.GetValueOnGameThread());
	const AV::DVec3 CameraLocal = Frames->EngineToFrameLocal(Camera);
	UAVGasGiantLookSubsystem* Looks = UAVGasGiantLookSubsystem::Get(this);
	GasStatus.Reset();

	for (int32 I = 0; I < Impostors.Num(); ++I)
	{
		UStaticMeshComponent* C = Impostors[I];
		UStaticMeshComponent* Rim = GasRims.IsValidIndex(I) ? GasRims[I].Get() : nullptr;
		if (!C)
		{
			continue;
		}
		const double R = System->RadiusOf(I);
		// Body centre in the active frame (relative states never carry the star distance).
		const AV::DVec3 Rel = (Active == I) ? AV::DVec3{} : Fs.Orientation.Unrotate(System->RelativeState(I, Active, T).Position);
		const AV::DVec3 ToBody = Rel - CameraLocal;
		const double Dist = ToBody.Length();
		bool bShow = bEnabled && Dist > R * 1.02;
		// A gas giant has no terrain worth streaming from orbit: its impostor sits just above the
		// highest sky islands and hides them and the core under the cloud-top deck.
		const bool bGas = !System->Body(I).bSolidSurface;
		const double ShellR = bGas ? R + AV::GasGiant::ImpostorDeckHeight : R;
		double Opacity = 1.0;
		double TrueDepth = 0.0; // 0..1: depth written at the deck's true distance (clouds draw over it)
		if (I == Active)
		{
			if (bGas)
			{
				const double Hide = FMath::Min(ActiveAltitudeRadii * R, GasHide);
				if (bGasTrueDepth)
				{
					// The clouds composite over the impostor wherever they are drawn, so it stays as the
					// backdrop for the far deck down to the floor, just above the cloud layer.
					TrueDepth = 1.0 - AV::GasGiant::HandoffOpacity(Dist - R, Hide + GasFade, GasFade);
					Opacity = AV::GasGiant::HandoffOpacity(Dist - R, GasFloor, GasFloorFade);
				}
				else
				{
					// Fades out over the band above the hide altitude while the cloud deck takes over.
					Opacity = AV::GasGiant::HandoffOpacity(Dist - R, Hide, GasFade);
				}
				bShow = bShow && Opacity > 0.0;
			}
			else
			{
				bShow = bShow && (Dist - R) > ActiveAltitudeRadii * R; // terrain draws it nearer than this
			}
		}
		C->SetVisibility(bShow);
		if (Rim)
		{
			Rim->SetVisibility(bShow && CVarGasRim.GetValueOnGameThread() > 0.0f);
		}
		if (!bShow)
		{
			continue;
		}
		const double DistUU = Dist * AV::MetresToUU;
		const double Scale = DistUU > MaxDistUU ? MaxDistUU / DistUU : 1.0;
		const FVector Dir = AV::ToFVector(ToBody / Dist);
		const FVector Pos = Camera + Dir * (DistUU * Scale);
		const double RadiusUU = ShellR * AV::MetresToUU * Scale * (I == Active && !bGas ? 0.995 : 1.0);
		const FQuat Rot = AV::ToFQuat(Fs.Orientation.Conjugate() * System->BodyFrame(I, T).Orientation);
		C->SetWorldLocation(Pos);
		C->SetWorldRotation(Rot);
		UMaterialInstanceDynamic* Mid = Cast<UMaterialInstanceDynamic>(C->GetMaterial(0));
		const AV::GasGiant::Look* Look = (bGas && Looks) ? Looks->GetLook(BodyName(I)) : nullptr;
		if (!bGas || !Rim || !Mid)
		{
			// Rocky body, or a gas giant without the gas materials: a plain lit sphere.
			C->SetWorldScale3D(FVector(RadiusUU / 50.0)); // the engine sphere is 100 UU across
			continue;
		}

		// --- Gas giant: analytic deck + rim ---------------------------------------------------------
		AV::GasGiant::Optics O = Look ? Look->Haze : AV::GasGiant::Optics{};
		O.DeckRadius = ShellR;
		const double RimTop = AV::GasGiant::RimTopHeight(O);
		C->SetWorldScale3D(FVector(RadiusUU * GasProxyMargin / 50.0));
		Rim->SetWorldLocation(Pos);
		Rim->SetWorldRotation(Rot);
		Rim->SetWorldScale3D(FVector(RadiusUU * (1.0 + RimTop / ShellR) * GasProxyMargin / 50.0));

		// Sun direction from the body centre (the star is the System origin), in engine axes.
		const AV::DVec3 BodySys = System->StateInSystem(I, T).Position;
		const FVector SunDir = AV::ToFVector(Fs.Orientation.Unrotate(BodySys * -1.0).Normalized());
		const float E = SunIlluminance();
		FLinearColor Sun = SunColour * E;
		// How far into the hand-off: the near deck now shows (true depth), or the disc dithers out (legacy).
		const double Handoff = bGasTrueDepth ? TrueDepth : 1.0 - Opacity;
		if (I == Active && Handoff > 0.0)
		{
			// Ease into the deck's brightness and warmth while dithering out, so the near deck and the
			// far impostor read as one surface across the hand-off.
			FVector3f Gain(1.0f);
			TArray<FString> Parts;
			CVarGasHandoffTint.GetValueOnGameThread().ParseIntoArrayWS(Parts);
			for (int32 K = 0; K < 3 && K < Parts.Num(); ++K)
			{
				Gain[K] = FMath::Clamp(FCString::Atof(*Parts[K]), 0.0f, 2.0f);
			}
			const float W = static_cast<float>(Handoff);
			Sun.R *= FMath::Lerp(1.0f, Gain.X, W);
			Sun.G *= FMath::Lerp(1.0f, Gain.Y, W);
			Sun.B *= FMath::Lerp(1.0f, Gain.Z, W);
		}
		UTexture2D* Map = Looks ? Looks->GetMap(BodyName(I)) : nullptr;
		const double* Col = System->Body(I).Colour;
		const FLinearColor Flat(static_cast<float>(Col[0]), static_cast<float>(Col[1]), static_cast<float>(Col[2]));
		// Near-to-far hand-off: the disc dithers away inside a true distance that sweeps from the cloud
		// tops below out to the horizon as the altitude drops through the fade band, so the deck shows
		// where the volumetric clouds draw it and the impostor keeps the far deck beyond their reach.
		double FadeEdgeUU = -1.0e9, FadeBandUU = 1.0;
		if (I == Active && !bGasTrueDepth && Opacity < 1.0)
		{
			const double H = FMath::Max(1.0, Dist - ShellR);
			const double Horizon = FMath::Sqrt(H * H + 2.0 * ShellR * H) * AV::MetresToUU;
			FadeEdgeUU = ((1.0 - Opacity) * 1.25 - 0.25) * Horizon;
			FadeBandUU = 0.25 * Horizon;
		}
		const float Rim01 = CVarGasRim.GetValueOnGameThread();
		const double HazeKeep = FMath::Lerp(1.0, FMath::Clamp(static_cast<double>(CVarGasActiveHaze.GetValueOnGameThread()), 0.0, 1.0), TrueDepth);
		auto Vec = [](const FVector& V) { return FLinearColor(static_cast<float>(V.X), static_cast<float>(V.Y), static_cast<float>(V.Z), 0.0f); };
		for (UMaterialInstanceDynamic* M : {Mid, Cast<UMaterialInstanceDynamic>(Rim->GetMaterial(0))})
		{
			if (!M)
			{
				continue;
			}
			M->SetScalarParameterValue(TEXT("DeckRadius"), static_cast<float>(RadiusUU));
			M->SetVectorParameterValue(TEXT("AxisX"), Vec(Rot.GetAxisX()));
			M->SetVectorParameterValue(TEXT("AxisY"), Vec(Rot.GetAxisY()));
			M->SetVectorParameterValue(TEXT("AxisZ"), Vec(Rot.GetAxisZ()));
			M->SetVectorParameterValue(TEXT("SunDir"), Vec(SunDir));
			M->SetVectorParameterValue(TEXT("Sun"), Sun);
			M->SetVectorParameterValue(TEXT("Tau"), FLinearColor(float(O.Tau.R * HazeKeep), float(O.Tau.G * HazeKeep), float(O.Tau.B * HazeKeep)));
			M->SetVectorParameterValue(TEXT("Omega"), FLinearColor(float(O.Omega.R), float(O.Omega.G), float(O.Omega.B)));
			// g, Minnaert k, scale height / deck radius, rim top / deck radius
			M->SetVectorParameterValue(TEXT("Optics"), FLinearColor(float(O.G), float(O.MinnaertK), float(O.HazeScaleHeight / ShellR), float(RimTop / ShellR)));
			M->SetScalarParameterValue(TEXT("Opacity"), static_cast<float>(Opacity));
			M->SetScalarParameterValue(TEXT("TrueScale"), static_cast<float>(1.0 / Scale));
			M->SetScalarParameterValue(TEXT("TrueDepth"), static_cast<float>(TrueDepth));
			M->SetVectorParameterValue(TEXT("NearFade"), FLinearColor(static_cast<float>(FadeEdgeUU), static_cast<float>(FadeBandUU), 0.0f, 0.0f));
			M->SetScalarParameterValue(TEXT("RimGain"), Rim01);
			M->SetVectorParameterValue(TEXT("Color"), Flat);
			M->SetScalarParameterValue(TEXT("MapReady"), Map ? 1.0f : 0.0f);
			if (Map)
			{
				M->SetTextureParameterValue(TEXT("Map"), Map);
				M->SetScalarParameterValue(TEXT("MapWidth"), static_cast<float>(Map->GetSizeX()));
			}
		}
		GasStatus += FString::Printf(TEXT("%s %s, opacity %.2f, true depth %.2f, rim top %.0f km, sun %.0f lx  "),
			*BodyName(I).ToString(), Looks ? *Looks->Describe(BodyName(I)) : TEXT("-"), Opacity, TrueDepth, RimTop / 1000.0, E);
	}
}

// --- Soak ----------------------------------------------------------------------------------------------

void UAVOrbitalSubsystem::StartSoak()
{
	FFocus F;
	if (!ReadFocus(F) || !F.Vehicle)
	{
		UE_LOG(LogAVOrbital, Error, TEXT("AV.Orbital.Soak FAIL: board the aircraft first (AV.Flight.Spawn, AV.Flight.Board)."));
		return;
	}
	SoakStep = 0;
	SoakStart = SoakStepStart = FPlatformTime::Seconds();
	SoakLog.Reset();
	bSoakFailed = false;
	UE_LOG(LogAVOrbital, Display, TEXT("AV.Orbital.Soak: start."));
}

void UAVOrbitalSubsystem::UpdateSoak(double T)
{
	if (SoakStep < 0)
	{
		return;
	}
	const double Now = FPlatformTime::Seconds();
	FFocus F;
	const bool bFocus = ReadFocus(F);
	auto Leg = [&](const TCHAR* What, bool bOk)
	{
		UpdateReadout(T); // the leg may just have moved the vehicle (PlaceInOrbit): log where it is now
		const FString Line = FString::Printf(TEXT("%s %s after %.1f s real, t=%.2f d, at %s alt %s e %.4f"), bOk ? TEXT("ok  ") : TEXT("FAIL"), What,
			Now - SoakStepStart, T / 86400.0, *Readout.BodyId.ToString(), *FormatDistance(Readout.Altitude), Readout.Eccentricity);
		UE_LOG(LogAVOrbital, Display, TEXT("AV.Orbital.Soak: %s"), *Line);
		SoakLog.Add(Line);
		bSoakFailed |= !bOk;
		SoakStepStart = Now;
		++SoakStep;
	};
	const bool bTimeout = Now - SoakStepStart > static_cast<double>(CVarSoakTimeout.GetValueOnGameThread());
	const bool bApIdle = !Autopilot.IsActive() && !Cruise.bEngaged;
	const bool bApDone = Autopilot.Phase == AV::Orbital::AutopilotPhase::Done;
	auto InOrbitOf = [&](const TCHAR* Body)
	{
		return bFocus && BodyName(F.Body) == FName(Body) && Readout.bClosedOrbit && Readout.PeriapsisAltitude > Readout.AtmosphereTopAltitude;
	};

	switch (SoakStep)
	{
	case 0:
		Leg(TEXT("place in 200 km orbit"), PlaceInOrbit(TEXT("HomePlanet"), 200000.0));
		break;
	case 1:
		if (Now - SoakStepStart > 3.0) { Leg(TEXT("autopilot to Moon started"), StartAutopilot(TEXT("Moon"), 50000.0)); }
		break;
	case 2:
		if (bApIdle || bTimeout) { Leg(TEXT("arrive in lunar orbit"), bApDone && InOrbitOf(TEXT("Moon"))); }
		break;
	case 3:
		if (Now - SoakStepStart > 3.0) { Leg(TEXT("autopilot to HomePlanet started"), StartAutopilot(TEXT("HomePlanet"), 200000.0)); }
		break;
	case 4:
		if (bApIdle || bTimeout) { Leg(TEXT("arrive in home orbit"), bApDone && InOrbitOf(TEXT("HomePlanet"))); }
		break;
	case 5:
		if (Now - SoakStepStart > 3.0) { Leg(TEXT("cruise to DuneWorld started"), StartAutopilot(TEXT("DuneWorld"), 0.0)); }
		break;
	case 6:
		if (bApIdle || bTimeout) { Leg(TEXT("arrive at DuneWorld"), InOrbitOf(TEXT("DuneWorld"))); }
		break;
	case 7:
		if (Now - SoakStepStart > 3.0) { Leg(TEXT("cruise home started"), StartAutopilot(TEXT("HomePlanet"), 0.0)); }
		break;
	case 8:
		if (bApIdle || bTimeout) { Leg(TEXT("arrive home"), InOrbitOf(TEXT("HomePlanet"))); }
		break;
	default:
		UE_LOG(LogAVOrbital, Display, TEXT("AV.Orbital.Soak %s in %.1f s real (%d legs)."), bSoakFailed ? TEXT("FAIL") : TEXT("PASS"), Now - SoakStart, SoakLog.Num());
		SoakStep = -1;
		break;
	}
	if (bSoakFailed && SoakStep >= 0 && SoakStep < 9)
	{
		UE_LOG(LogAVOrbital, Display, TEXT("AV.Orbital.Soak FAIL at leg %d."), SoakStep);
		StopAutopilot();
		SoakStep = -1;
	}
}
