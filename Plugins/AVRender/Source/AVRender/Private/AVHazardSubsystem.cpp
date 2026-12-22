// Copyright AetherVoxel. All rights reserved.

#include "AVHazardSubsystem.h"
#include "AVRenderSettings.h"
#include "AVSkySubsystem.h"

#include "AVCoreConversions.h"
#include "AVCoreModule.h"
#include "Contracts/AVPlanetDescription.h"
#include "Contracts/AVPlanetSurface.h"
#include "Debug/AVDebugSubsystem.h"
#include "Debug/AVStats.h"
#include "Events/AVCoreEvents.h"
#include "Frames/AVFrameSubsystem.h"
#include "Services/AVServiceRegistry.h"
#include "Time/AVUniversalClockSubsystem.h"

#include "Camera/CameraTypes.h"
#include "Camera/PlayerCameraManager.h"
#include "Components/PointLightComponent.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "GameFramework/PlayerController.h"
#include "HAL/IConsoleManager.h"
#include "HAL/PlatformTime.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Materials/MaterialInterface.h"
#include "Misc/Crc.h"
#include "ProceduralMeshComponent.h"

#include <algorithm>

DECLARE_CYCLE_STAT(TEXT("Hazards update"), STAT_AV_HazardsUpdate, STATGROUP_AetherVoxel);

namespace Hz = AV::Hazard;

static TAutoConsoleVariable<bool> CVarHazardsEnable(TEXT("AV.Hazards.Enable"), true,
	TEXT("Climate eras and natural disasters (quakes, eruptions, meteor showers, ice storms, haboobs, solar storms, superstorms)."));
static TAutoConsoleVariable<float> CVarHazardsShake(TEXT("AV.Hazards.Shake"), 1.0f,
	TEXT("Scale of the quake camera shake (0 = off, for comfort)."));
static TAutoConsoleVariable<float> CVarHazardsEra(TEXT("AV.Hazards.Era"), -1.0f,
	TEXT("Debug: force the climate era severity 0 (calm) .. 1 (extreme); -1 = follow the body's cycle. Rates, temperature and weather follow."));
static TAutoConsoleVariable<bool> CVarHazardsMeteors(TEXT("AV.Hazards.Meteors"), true, TEXT("Draw meteor streaks and impact flashes."));
static TAutoConsoleVariable<bool> CVarHazardsLava(TEXT("AV.Hazards.LavaGlow"), true, TEXT("Lava glow lights at erupting vents."));
static TAutoConsoleVariable<bool> CVarHazardsVolumes(TEXT("AV.Hazards.Volumes"), true,
	TEXT("Draw eruption columns, cryovolcanic plumes and haboob walls as volumes."));
static TAutoConsoleVariable<float> CVarHazardsLavaNits(TEXT("AV.Hazards.LavaNits"), 25.0f,
	TEXT("Luminance (cd/m^2) of the lava-lit underside of an eruption column at full strength; the fountain in the crater is 30x this.")
	TEXT(" Barely visible against daylit ash, a strong orange glow at night (20000 blew the column out on Kanpeki)."));
static TAutoConsoleVariable<bool> CVarHazardsCloudVolumes(TEXT("AV.Hazards.CloudVolumes"), true,
	TEXT("Raymarch eruption columns, cryo plumes and haboob walls in the volumetric cloud pass (0 = billowing meshes, for A/B)."));
static TAutoConsoleVariable<bool> CVarHazardsDebugPaint(TEXT("AV.Hazards.DebugPaint"), false,
	TEXT("Debug: paint every disaster volume and meteor a flat, opaque magenta, so a screenshot shows exactly which pixels they cover."));
static TAutoConsoleVariable<bool> CVarHazardsCryoCloud(TEXT("AV.Hazards.CryoCloud"), false,
	TEXT("Raymarch cryovolcanic plumes in the cloud pass too (default: meshes; the volume did not show on Rime, Kanpeki round 6)."));
static TAutoConsoleVariable<float> CVarHazardsRefresh(TEXT("AV.Hazards.RefreshSeconds"), 2.0f,
	TEXT("Real seconds between event collections (a worker job)."));

namespace
{
	constexpr int32 MaxStreaks = 48;
	constexpr int32 MaxLavaLights = 4;
	constexpr double LavaLightRangeM = 400000.0;
	constexpr double ImpactRangeM = 40000.0;

	FVector HzToF(const AV::DVec3& V) { return FVector(V.X, V.Y, V.Z); }

	EAVHazardKind ToKind(Hz::Kind K) { return static_cast<EAVHazardKind>(K); }

	bool ParseKind(const FString& S, Hz::Kind& Out)
	{
		const FString L = S.ToLower();
		struct FEntry { const TCHAR* Name; Hz::Kind Kind; };
		static const FEntry Table[] = {
			{TEXT("quake"), Hz::Kind::Quake}, {TEXT("eruption"), Hz::Kind::Eruption}, {TEXT("cryo"), Hz::Kind::Eruption},
			{TEXT("meteors"), Hz::Kind::MeteorShower}, {TEXT("meteorshower"), Hz::Kind::MeteorShower},
			{TEXT("icestorm"), Hz::Kind::IceStorm}, {TEXT("blizzard"), Hz::Kind::IceStorm},
			{TEXT("haboob"), Hz::Kind::Haboob}, {TEXT("solarstorm"), Hz::Kind::SolarStorm}, {TEXT("solar"), Hz::Kind::SolarStorm},
			{TEXT("superstorm"), Hz::Kind::Superstorm}};
		for (const FEntry& E : Table)
		{
			if (L == E.Name)
			{
				Out = E.Kind;
				return true;
			}
		}
		return false;
	}

	UAVHazardSubsystem* HazardsOf(UWorld* World) { return World ? World->GetSubsystem<UAVHazardSubsystem>() : nullptr; }

	FAutoConsoleCommandWithWorldAndArgs CmdTrigger(TEXT("AV.Hazards.Trigger"),
		TEXT("AV.Hazards.Trigger <quake|eruption|cryo|meteors|blizzard|haboob|solar|superstorm> [severity 0..1 = 0.8] [distance km = 10] [duration s]: start a disaster near the camera now (warning first)."),
		FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
		{
			UAVHazardSubsystem* S = HazardsOf(World);
			Hz::Kind Kind;
			if (!S || Args.Num() < 1 || !ParseKind(Args[0], Kind))
			{
				UE_LOG(LogAetherVoxel, Warning, TEXT("AV.Hazards.Trigger: usage AV.Hazards.Trigger <kind> [severity] [km] [seconds]"));
				return;
			}
			const double Sev = Args.Num() > 1 ? FCString::Atod(*Args[1]) : 0.8;
			const double Km = Args.Num() > 2 ? FCString::Atod(*Args[2]) : 10.0;
			const double Dur = Args.Num() > 3 ? FCString::Atod(*Args[3]) : 0.0;
			if (!S->TriggerNearCamera(Kind, Sev, Km, Dur))
			{
				UE_LOG(LogAetherVoxel, Warning, TEXT("AV.Hazards.Trigger: no body or camera yet."));
			}
			else if (Args[0].ToLower() == TEXT("cryo"))
			{
				UE_LOG(LogAetherVoxel, Log, TEXT("AV.Hazards.Trigger: cryovolcanic plume (ice, no lava)."));
			}
		}));

	FAutoConsoleCommandWithWorldAndArgs CmdHazardQuiet(TEXT("AV.Hazards.Quiet"),
		TEXT("AV.Hazards.Quiet <seconds>: hide this body's natural events for that long (triggered ones stay); 0 ends it. For tests and screenshots."),
		FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
		{
			UAVHazardSubsystem* S = HazardsOf(World);
			const UAVUniversalClockSubsystem* Clock = UAVUniversalClockSubsystem::Get(World);
			if (!S || !Clock)
			{
				return;
			}
			const double Secs = Args.Num() > 0 ? FCString::Atod(*Args[0]) : 600.0;
			S->SetQuietUntil(Secs > 0.0 ? Clock->GetUniversalTime() + Secs : -1.0);
			UE_LOG(LogAetherVoxel, Log, TEXT("AV.Hazards.Quiet: natural events %s."), Secs > 0.0 ? *FString::Printf(TEXT("hidden for %.0f s"), Secs) : TEXT("back"));
		}));

	FAutoConsoleCommandWithWorld CmdHazardClear(TEXT("AV.Hazards.Clear"), TEXT("End every event started with AV.Hazards.Trigger on this body."),
		FConsoleCommandWithWorldDelegate::CreateLambda([](UWorld* World)
		{
			if (UAVHazardSubsystem* S = HazardsOf(World))
			{
				S->ClearTriggered();
				UE_LOG(LogAetherVoxel, Log, TEXT("AV.Hazards.Clear: triggered events ended."));
			}
		}));

	FAutoConsoleCommandWithWorldAndArgs CmdHazardList(TEXT("AV.Hazards.List"), TEXT("Log the live disaster events on the active body (distance, phase, time)."),
		FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>&, UWorld* World)
		{
			UAVHazardSubsystem* S = HazardsOf(World);
			const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(World);
			const UAVUniversalClockSubsystem* Clock = UAVUniversalClockSubsystem::Get(World);
			const APlayerController* PC = World ? World->GetFirstPlayerController() : nullptr;
			if (!S || !Frames || !Clock || !S->GetProfile() || !PC || !PC->PlayerCameraManager)
			{
				UE_LOG(LogAetherVoxel, Log, TEXT("AV.Hazards.List: no hazards here."));
				return;
			}
			const double T = Clock->GetUniversalTime();
			const AV::DVec3 Cam = Frames->EngineToFrameLocal(PC->PlayerCameraManager->GetCameraLocation()).Normalized();
			const Hz::BodyProfile& B = *S->GetProfile();
			const Hz::ClimateState Cl = S->GetClimate(T);
			UE_LOG(LogAetherVoxel, Log, TEXT("AV.Hazards.List: %s, era %.2f (%hs), %d events, %d vents"), *Frames->GetActiveFrameId().ToString(),
				Cl.Severity, Hz::RegimeName(Cl.Severity), int32(S->GetEvents().size()), int32(B.Vents.size()));
			for (const Hz::Event& E : S->GetEvents())
			{
				const bool bGlobal = Hz::PlacementOf(E.Type) == Hz::Placement::Global;
				const double Km = bGlobal ? 0.0 : Hz::Angle(Cam, E.CenterAt(T, B.Radius)) * B.Radius / 1000.0;
				const TCHAR* Phase = E.Active(T) ? TEXT("ACTIVE") : (E.Warning(T) ? TEXT("warning") : TEXT("later"));
				UE_LOG(LogAetherVoxel, Log, TEXT("  %-14hs %-7s sev %.2f  %7.1f km  r %6.1f km  %s %6.0f s"), Hz::KindName(E.Type), Phase,
					E.Severity, Km, E.Radius / 1000.0, E.Active(T) ? TEXT("ends in") : TEXT("starts in"), E.Active(T) ? E.End() - T : E.Start - T);
			}
		}));

	FAutoConsoleCommandWithWorld CmdHazardStats(TEXT("AV.Hazards.Stats"),
		TEXT("Log one line of what the disaster visuals are doing now (volumes, meteor streaks, lava lights, shake) and the hazard sample at the camera."),
		FConsoleCommandWithWorldDelegate::CreateLambda([](UWorld* World)
		{
			const UAVHazardSubsystem* S = HazardsOf(World);
			if (!S)
			{
				UE_LOG(LogAetherVoxel, Warning, TEXT("AV.Hazards.Stats: no hazard subsystem."));
				return;
			}
			const FAVHazardVisuals V = S->GetHazardVisuals();
			const FAVHazardSample& H = S->GetCameraSample();
			UE_LOG(LogAetherVoxel, Log,
				TEXT("AV.Hazards.Stats: volumes %d [%s] streaks alive %d born %d, lava lights %d, shake %.3f g (on ground %.2f) | sample: lead %s%s %.0f s sev %.2f, PGA %.3f g, ash %.2f plume %.2f icing %.2f wind x%.2f, meteors %.0f/min, rad %.2f mSv/h, static %.2f, era %.2f %s"),
				V.Volumes, *V.Description, V.StreaksAlive, V.StreaksBorn, V.LavaLightsOn, V.ShakePgaG, V.OnGround,
				AV::Hazard::LeadLabel(H), H.bLeadIsWarning ? TEXT(" (warning)") : TEXT(""), H.LeadSeconds, H.LeadSeverity, H.QuakePgaG, H.Ash, H.Plume,
				H.Icing, H.WindScale, H.MeteorsPerMinute, H.RadiationMsvPerHour, H.RadioInterference, H.EraSeverity, *H.EraName);
		}));
}

// --- Camera modifier ---------------------------------------------------------------------------

void UAVHazardCameraModifier::Kick(float Strength01)
{
	KickAmount = FMath::Clamp(FMath::Max(KickAmount, Strength01), 0.0f, 1.0f);
}

bool UAVHazardCameraModifier::ModifyCamera(float DeltaTime, FMinimalViewInfo& InOutPOV)
{
	KickAmount = FMath::Max(0.0f, KickAmount - DeltaTime / 1.5f);
	const float Scale = FMath::Max(0.0f, CVarHazardsShake.GetValueOnGameThread());
	// Perceived shaking grows roughly with log PGA (Modified Mercalli is ~log-linear in PGA).
	const float Felt = float(AV::Hazard::FeltShake(double(PgaG)));
	const float Amount = FMath::Max(Felt, KickAmount * KickAmount) * Scale;
	if (Amount <= 1e-4f)
	{
		return false;
	}
	Phase += double(DeltaTime) * double(FMath::Clamp(Hz, 0.5f, 12.0f)) * 2.0 * UE_DOUBLE_PI;
	auto Wobble = [this](int32 I, double Mul) { return float(FMath::Sin(Phase * Mul + PhaseOffsets[I]) * 0.65 + FMath::Sin(Phase * Mul * 2.31 + PhaseOffsets[(I + 3) % 6]) * 0.35); };
	// Up to 14 cm of camera travel and 1.6 degrees of rotation at violent shaking.
	const FVector Offset(Wobble(0, 1.0) * 14.0f, Wobble(1, 1.13) * 14.0f, Wobble(2, 0.87) * 7.0f);
	InOutPOV.Location += InOutPOV.Rotation.RotateVector(Offset * Amount);
	InOutPOV.Rotation += FRotator(Wobble(3, 1.21) * 1.6f, Wobble(4, 0.93) * 1.2f, Wobble(5, 1.07) * 1.6f) * Amount;
	return false;
}

// --- Subsystem lifecycle -----------------------------------------------------------------------

bool UAVHazardSubsystem::DoesSupportWorldType(const EWorldType::Type WorldType) const
{
	return WorldType == EWorldType::Game || WorldType == EWorldType::PIE;
}

TStatId UAVHazardSubsystem::GetStatId() const
{
	RETURN_QUICK_DECLARE_CYCLE_STAT(UAVHazardSubsystem, STATGROUP_Tickables);
}

void UAVHazardSubsystem::Initialize(FSubsystemCollectionBase& Collection)
{
	Super::Initialize(Collection);
	Collection.InitializeDependency<UAVFrameSubsystem>();
	Collection.InitializeDependency<UAVServiceRegistry>();
	Collection.InitializeDependency<UAVEventBus>();
	Collection.InitializeDependency<UAVDebugSubsystem>();
	Collection.InitializeDependency<UAVUniversalClockSubsystem>();
}

void UAVHazardSubsystem::OnWorldBeginPlay(UWorld& InWorld)
{
	Super::OnWorldBeginPlay(InWorld);
	if (UAVEventBus* Bus = UAVEventBus::Get(this))
	{
		HandoffHandle = Bus->Subscribe<FAVFrameHandoffEvent>([this](const FAVFrameHandoffEvent&) { bBodyDirty = true; });
		ServiceHandle = Bus->Subscribe<FAVServiceChangedEvent>([this](const FAVServiceChangedEvent& E)
		{
			if (E.Interface == UAVPlanetDescription::StaticClass() || E.Interface == UAVPlanetSurface::StaticClass())
			{
				bBodyDirty = true;
			}
		});
	}
	if (UAVDebugSubsystem* Debug = InWorld.GetSubsystem<UAVDebugSubsystem>())
	{
		OverlayHandle = Debug->OnCollectOverlayLines.AddUObject(this, &UAVHazardSubsystem::CollectOverlay);
	}
	if (UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this))
	{
		Registry->Register<IAVHazardQuery>(this, NAME_None, 0);
	}
}

void UAVHazardSubsystem::Deinitialize()
{
	if (bCollectInFlight)
	{
		CollectJob.Wait();
		bCollectInFlight = false;
	}
	if (UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this))
	{
		Registry->Unregister<IAVHazardQuery>(this, NAME_None);
	}
	if (UAVEventBus* Bus = UAVEventBus::Get(this))
	{
		Bus->Unsubscribe(HandoffHandle);
		Bus->Unsubscribe(ServiceHandle);
	}
	if (UAVDebugSubsystem* Debug = GetWorld() ? GetWorld()->GetSubsystem<UAVDebugSubsystem>() : nullptr)
	{
		Debug->OnCollectOverlayLines.Remove(OverlayHandle);
	}
	Super::Deinitialize();
}

bool UAVHazardSubsystem::CameraFrameLocal(AV::DVec3& Out, FVector* OutEngine) const
{
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const UWorld* World = GetWorld();
	const APlayerController* PC = World ? World->GetFirstPlayerController() : nullptr;
	if (!Frames || !PC || !PC->PlayerCameraManager)
	{
		return false;
	}
	const FVector Cam = PC->PlayerCameraManager->GetCameraLocation();
	Out = Frames->EngineToFrameLocal(Cam);
	if (OutEngine)
	{
		*OutEngine = Cam;
	}
	return true;
}

// --- Body and events ---------------------------------------------------------------------------

void UAVHazardSubsystem::ResetBody()
{
	bBodyDirty = false;
	if (bCollectInFlight)
	{
		CollectJob.Wait();
		bCollectInFlight = false;
	}
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	const FName NewBody = Frames ? Frames->GetActiveFrameId() : NAME_None;
	// A frame hand-off or a service re-registration on the SAME body (a teleport, an origin
	// rebase, a respawn) must not wipe what is already happening there: forced events and the
	// announce state survive, or a storm triggered before a teleport never reaches its onset
	// (Kanpeki round 2: the cloud-giant superstorm, whose camera is re-placed every 5 s).
	const bool bSameBody = NewBody == ActiveBody && NewBody != NAME_None;
	ActiveBody = NewBody;
	SurfaceObject = Registry ? Registry->GetRaw(UAVPlanetSurface::StaticClass(), ActiveBody) : nullptr;
	Profile.Reset();
	ClimateClass.Reset();
	Collected.clear();
	Events.clear();
	if (!bSameBody)
	{
		Forced.clear();
		Announced.Reset();
		QuietUntil = -1.0;
	}
	CollectedFrom = CollectedTo = -1.0e30;
	NextCollectRealSeconds = 0.0;
	CameraSample = FAVHazardSample();
	CameraState = Hz::PointState();
	LastUniversalTime = -1.0;
	Streaks.Reset();
	StreaksBorn = 0;
	VolumesDrawn = 0;
	VolumeLines.Reset();
	for (FLinearColor& C : CloudVolumeParams)
	{
		C = FLinearColor(0.0f, 0.0f, 0.0f, 0.0f);
	}
	CloudVolumeTopM = 0.0;
	CloudVolumesDrawn = 0;
	NextVolumeBuildSeconds = 0.0;
	if (VolumeMesh)
	{
		VolumeMesh->ClearAllMeshSections();
	}

	const IAVPlanetDescription* Desc = Registry ? Registry->Get<IAVPlanetDescription>(ActiveBody) : nullptr;
	if (Desc && Desc->GetPlanetDescription().HazardProfile.IsValid())
	{
		Profile = Desc->GetPlanetDescription().HazardProfile;
		ClimateClass = Desc->GetPlanetDescription().ClimateClass;
	}
	else if (const IAVPlanetSurface* S = Cast<IAVPlanetSurface>(SurfaceObject.Get()))
	{
		// A calm body (or one without AVPlanetGen): an empty profile so debug triggers still work.
		TSharedPtr<Hz::BodyProfile, ESPMode::ThreadSafe> Calm = MakeShared<Hz::BodyProfile, ESPMode::ThreadSafe>();
		Calm->Seed = AV::Mix64(uint64(FCrc::StrCrc32(*ActiveBody.ToString())) ^ 0x4A2A2Dull);
		Calm->Radius = S->GetMeanRadius();
		FAVAtmosphereInfo Air;
		Calm->bHasAtmosphere = S->GetAtmosphere(Air) && Air.SeaLevelDensity > 0.0;
		Calm->AirColumnMass = Calm->bHasAtmosphere ? 10300.0 * Air.SeaLevelDensity / 1.225 : 0.0;
		Profile = Calm;
	}
	if (const IAVPlanetSurface* S = Cast<IAVPlanetSurface>(SurfaceObject.Get()))
	{
		FAVAtmosphereInfo Air;
		if (S->GetAtmosphere(Air))
		{
			BodyDustColor = Air.DustColor;
		}
	}
	if (Profile.IsValid() && !Profile->Empty())
	{
		UE_LOG(LogAetherVoxel, Log, TEXT("AVRender: hazards for %s: %s climate, %d hazard kinds, %d vents."), *ActiveBody.ToString(),
			*ClimateClass, int32(Profile->Hazards.size()), int32(Profile->Vents.size()));
	}
}

Hz::ClimateState UAVHazardSubsystem::GetClimate(double T) const
{
	if (!Profile.IsValid())
	{
		return Hz::ClimateState();
	}
	Hz::ClimateState S = Hz::ClimateAt(*Profile, T);
	const float Force = CVarHazardsEra.GetValueOnGameThread();
	if (Force >= 0.0f && !Profile->Empty())
	{
		// Same mapping as the cycle, at the forced severity.
		const double Sev = FMath::Clamp(double(Force), 0.0, 1.0);
		const double Amp = Profile->Cycle.SeverityAmplitude;
		const double Sig = Amp > 1e-6 ? FMath::Clamp((Sev - Profile->Cycle.BaselineSeverity) / Amp, -1.0, 1.0) : 0.0;
		S.Severity = Sev;
		S.TemperatureOffsetC = Profile->Cycle.TemperatureSwingC * Sig;
		S.MoistureOffset = Profile->Cycle.MoistureSwing * Sig;
		S.RateScale = Hz::RateScaleFor(Sev);
		S.StormScale = S.DustScale = (0.6 + Sev) / (0.6 + Hz::Saturate(Profile->Cycle.BaselineSeverity));
	}
	return S;
}

void UAVHazardSubsystem::StartCollect(double T, double Span)
{
	if (!Profile.IsValid() || Profile->Hazards.empty())
	{
		return;
	}
	bCollectInFlight = true;
	TSharedPtr<const Hz::BodyProfile, ESPMode::ThreadSafe> P = Profile;
	const float ForceEra = CVarHazardsEra.GetValueOnGameThread();
	const Hz::ClimateState Forced01 = GetClimate(T);
	const bool bForcedEra = ForceEra >= 0.0f;
	CollectedFrom = T;
	CollectedTo = T + Span;
	const double Start = FPlatformTime::Seconds();
	CollectJob = UE::Tasks::Launch(UE_SOURCE_LOCATION, [P, T, Span, Forced01, bForcedEra, Start, this]()
	{
		TSharedPtr<std::vector<Hz::Event>, ESPMode::ThreadSafe> Out = MakeShared<std::vector<Hz::Event>, ESPMode::ThreadSafe>();
		for (int32 I = 0; I < int32(P->Hazards.size()); ++I)
		{
			Hz::CollectDef(*P, I, bForcedEra ? &Forced01 : nullptr, T, T + Span, *Out);
		}
		LastCollectMs = (FPlatformTime::Seconds() - Start) * 1000.0;
		return Out;
	}, UE::Tasks::ETaskPriority::BackgroundNormal);
}

bool UAVHazardSubsystem::TriggerNearCamera(Hz::Kind Kind, double Severity, double DistanceKm, double DurationS)
{
	AV::DVec3 Cam;
	const UAVUniversalClockSubsystem* Clock = UAVUniversalClockSubsystem::Get(this);
	if (!Profile.IsValid() || !Clock || !CameraFrameLocal(Cam, nullptr) || Cam.LengthSquared() < 1.0)
	{
		return false;
	}
	const double T = Clock->GetUniversalTime();
	const double R = Profile->Radius;
	const AV::DVec3 Dir = Cam.Normalized();
	AV::DVec3 East, North;
	Hz::LocalAxes(Dir, East, North);
	Hz::Event E;
	E.Type = Kind;
	E.Id = AV::Mix64(0xF0F0F0ull ^ ++ForcedCounter);
	E.Severity = FMath::Clamp(Severity, 0.0, 1.0);
	// 20 s of warning: long enough to read the countdown and turn toward it.
	E.WarningLead = 20.0;
	E.Start = T + E.WarningLead;
	const double Theta = FMath::Max(0.0, DistanceKm) * 1000.0 / R;
	E.Center = Hz::RotateAbout(Dir, North, Theta).Normalized(); // DistanceKm due east
	if (Kind == Hz::Kind::Eruption)
	{
		// A real vent at about the distance asked (within 25% or 3 km) beats a made-up one, because
		// lava comes out of a cone; otherwise erupt where asked (Kanpeki: 5 km asked snapped to a
		// vent 24 km away).
		const double Want = FMath::Max(0.0, DistanceKm) * 1000.0;
		double BestErr = FMath::Max(3000.0, 0.25 * Want);
		for (int32 I = 0; I < int32(Profile->Vents.size()); ++I)
		{
			const double Err = FMath::Abs(Hz::Angle(Dir, Profile->Vents[size_t(I)].Dir) * R - Want);
			if (Err < BestErr)
			{
				BestErr = Err;
				E.Center = Profile->Vents[size_t(I)].Dir;
				E.VentIndex = I;
			}
		}
		E.bCryo = !Profile->bHasAtmosphere || ClimateClass == TEXT("Glacial");
	}
	// Storms come toward the camera; ash blows toward it too, so it can be seen and felt.
	const AV::DVec3 Toward = (Dir - E.Center * AV::Dot(Dir, E.Center));
	E.Heading = Toward.LengthSquared() > 1e-18 ? Toward.Normalized() : East;
	switch (Kind)
	{
	case Hz::Kind::Quake:
		E.Radius = Hz::FeltRadiusM(Hz::QuakeMagnitude(E.Severity));
		E.Duration = DurationS > 0.0 ? DurationS : 10.0 * FMath::Pow(2.0, Hz::QuakeMagnitude(E.Severity) - 5.0);
		E.WarningLead = 3.0;
		E.Start = T + 3.0;
		break;
	case Hz::Kind::Eruption: E.Radius = 30000.0 + 60000.0 * E.Severity; E.Duration = DurationS > 0.0 ? DurationS : 1800.0; break;
	case Hz::Kind::IceStorm: E.Radius = 40000.0; E.MoveSpeed = 0.0; E.Duration = DurationS > 0.0 ? DurationS : 1800.0; break;
	case Hz::Kind::Haboob:
		// DistanceKm is to the wall (the leading edge), not to the storm's centre, so the wall is
		// seen coming and arrives after DistanceKm / 20 m/s.
		E.Radius = 40000.0;
		E.MoveSpeed = 20.0;
		E.Center = Hz::RotateAbout(Dir, North, (FMath::Max(0.0, DistanceKm) * 1000.0 + E.Radius) / R).Normalized();
		E.Heading = (Dir - E.Center * AV::Dot(Dir, E.Center)).Normalized();
		E.Duration = DurationS > 0.0 ? DurationS : 1800.0;
		break;
	case Hz::Kind::Superstorm: E.Radius = 300000.0; E.MoveSpeed = 0.0; E.Duration = DurationS > 0.0 ? DurationS : 3600.0; break;
	default: E.Radius = 4.0 * R; E.Center = AV::DVec3{0, 0, 1}; E.Duration = DurationS > 0.0 ? DurationS : 1800.0; break;
	}
	Forced.push_back(E);
	UE_LOG(LogAetherVoxel, Log, TEXT("AV.Hazards.Trigger: %hs, severity %.2f, %.1f km away, %.0f s, onset in %.0f s."), Hz::KindName(Kind),
		E.Severity, Hz::Angle(Dir, E.Center) * R / 1000.0, E.Duration, E.Start - T);
	return true;
}

double UAVHazardSubsystem::WindScaleAt(const AV::DVec3& Dir, double T) const
{
	if (!Profile.IsValid())
	{
		return 1.0;
	}
	double S = 1.0;
	for (const Hz::Event& E : Events)
	{
		if (E.Active(T) && (E.Type == Hz::Kind::Superstorm || E.Type == Hz::Kind::IceStorm || E.Type == Hz::Kind::Haboob))
		{
			S = FMath::Max(S, Hz::Contribute(Profile->Radius, E, Dir, T).WindScale);
		}
	}
	return S;
}

// --- Query -------------------------------------------------------------------------------------

FAVHazardSample UAVHazardSubsystem::MakeSample(const Hz::PointState& P, const AV::DVec3& Dir, double T) const
{
	FAVHazardSample S;
	S.BodyId = ActiveBody;
	S.EraSeverity = float(P.Climate.Severity);
	S.EraName = Profile.IsValid() && !Profile->Empty() ? FString(ANSI_TO_TCHAR(Hz::RegimeName(P.Climate.Severity))) : FString(TEXT("Calm"));
	S.ClimateClass = ClimateClass;
	S.TemperatureOffsetC = float(P.Climate.TemperatureOffsetC);
	S.QuakePgaG = float(P.PgaG);
	S.QuakeHz = float(P.QuakeHz);
	S.Ash = float(P.Ash);
	S.Plume = float(P.Plume);
	S.Icing = float(P.Icing);
	S.WindScale = float(P.WindScale);
	S.MeteorsPerMinute = float(P.MeteorsPerMinute);
	S.ImpactsPerHour = float(P.ImpactsPerHourPer100Km2);
	S.RadiationMsvPerHour = float(P.RadiationMsvPerHour);
	S.RadioInterference = float(P.RadioInterference);
	S.Aurora = float(P.Aurora);
	for (int32 K = 0; K < Hz::KindCount; ++K)
	{
		S.Intensity[K] = float(P.Intensity[K]);
	}
	if (P.Lead >= 0 && P.Lead < int32(Events.size()) && Profile.IsValid())
	{
		const Hz::Event& E = Events[size_t(P.Lead)];
		S.LeadKind = ToKind(E.Type);
		S.bLeadIsCryo = E.Type == Hz::Kind::Eruption && E.bCryo;
		// A moving storm counts down to when its edge gets here, not to its onset somewhere else.
		S.bLeadIsWarning = E.Warning(T) || P.LeadArrivalSeconds > 0.0;
		S.LeadSeconds = float(P.LeadArrivalSeconds > 0.0 ? P.LeadArrivalSeconds : (S.bLeadIsWarning ? E.Start - T : E.End() - T));
		S.LeadSeverity = float(E.Severity);
		S.LeadDistanceM = Hz::PlacementOf(E.Type) == Hz::Placement::Global ? 0.0f : float(Hz::Angle(Dir, E.CenterAt(T, Profile->Radius)) * Profile->Radius);
	}
	return S;
}

FAVHazardSample UAVHazardSubsystem::QueryHazards(const FVector& EnginePosition) const
{
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const UAVUniversalClockSubsystem* Clock = UAVUniversalClockSubsystem::Get(this);
	if (!Profile.IsValid() || !Frames || !Clock || !CVarHazardsEnable.GetValueOnGameThread())
	{
		FAVHazardSample S;
		S.BodyId = ActiveBody;
		S.EraName = TEXT("Calm");
		return S;
	}
	const AV::DVec3 P = Frames->EngineToFrameLocal(EnginePosition);
	const double T = Clock->GetUniversalTime();
	const AV::DVec3 Dir = P.LengthSquared() > 1.0 ? P.Normalized() : AV::DVec3{0, 0, 1};
	const Hz::PointState St = Hz::Evaluate(*Profile, Events, Dir, T, P.Length() - Profile->Radius);
	return MakeSample(St, Dir, T);
}

FVector UAVHazardSubsystem::EventEnginePosition(const Hz::Event& E, double T) const
{
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	if (!Frames || !Profile.IsValid())
	{
		return FVector::ZeroVector;
	}
	const AV::DVec3 C = E.CenterAt(T, Profile->Radius);
	return Frames->FrameLocalToEngine(C * GroundRadiusAt(C));
}

double UAVHazardSubsystem::GroundRadiusAt(const AV::DVec3& Dir) const
{
	const IAVPlanetSurface* S = Cast<IAVPlanetSurface>(SurfaceObject.Get());
	const double R = Profile.IsValid() ? Profile->Radius : 0.0;
	if (!S || !S->HasSolidSurface())
	{
		return R;
	}
	return S->GetMeanRadius() + S->QuerySurface(FVector3d(Dir.X, Dir.Y, Dir.Z), 4).Height;
}

// --- Tick --------------------------------------------------------------------------------------

void UAVHazardSubsystem::Tick(float DeltaTime)
{
	Super::Tick(DeltaTime);
	AV_SCOPE_CYCLE(STAT_AV_HazardsUpdate, AetherVoxel_HazardsUpdate);
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const UAVUniversalClockSubsystem* Clock = UAVUniversalClockSubsystem::Get(this);
	if (!Frames || !Clock || !CVarHazardsEnable.GetValueOnGameThread())
	{
		Events.clear();
		CloudVolumeTopM = 0.0;
		CloudVolumesDrawn = 0;
		for (FLinearColor& C : CloudVolumeParams)
		{
			C = FLinearColor(0.0f, 0.0f, 0.0f, 0.0f);
		}
		if (ShakeModifier)
		{
			ShakeModifier->PgaG = 0.0f;
		}
		if (VisualActor)
		{
			VisualActor->SetActorHiddenInGame(true);
		}
		return;
	}
	if (bBodyDirty || Frames->GetActiveFrameId() != ActiveBody)
	{
		ResetBody();
	}
	const double T = Clock->GetUniversalTime();
	const double Now = FPlatformTime::Seconds();

	if (bCollectInFlight && CollectJob.IsCompleted())
	{
		bCollectInFlight = false;
		TSharedPtr<std::vector<Hz::Event>, ESPMode::ThreadSafe> R = CollectJob.GetResult();
		if (R.IsValid())
		{
			Collected = MoveTemp(*R);
		}
	}
	// Re-collect on a timer, sooner when the clock jumped or warp outran the lookahead.
	const double Warp = FMath::Max(1.0, Clock->GetWarp());
	const double Refresh = FMath::Max(0.25, double(CVarHazardsRefresh.GetValueOnGameThread()));
	const double Span = FMath::Clamp(180.0 + 3.0 * Warp * Refresh, 180.0, 6.0 * 3600.0);
	if (!bCollectInFlight && (Now >= NextCollectRealSeconds || T < CollectedFrom - 1.0 || T > CollectedTo - 0.5 * Span))
	{
		StartCollect(T, Span);
		NextCollectRealSeconds = Now + Refresh;
	}

	// Forced events end on their own; merge with the collected ones.
	Forced.erase(std::remove_if(Forced.begin(), Forced.end(), [T](const Hz::Event& E) { return E.End() < T; }), Forced.end());
	// AV.Hazards.Quiet hides the natural events (a test wants only what it triggered).
	if (T < QuietUntil)
	{
		Events.clear();
	}
	else
	{
		Events = Collected;
	}
	Events.insert(Events.end(), Forced.begin(), Forced.end());
	Events.erase(std::remove_if(Events.begin(), Events.end(), [T](const Hz::Event& E) { return E.End() < T; }), Events.end());

	const double GameDt = LastUniversalTime < 0.0 ? 0.0 : FMath::Clamp(T - LastUniversalTime, 0.0, 3600.0);
	UpdateCamera(T, GameDt, DeltaTime);
	LastUniversalTime = T;
}

void UAVHazardSubsystem::UpdateCamera(double T, double GameDt, float RealDt)
{
	AV::DVec3 Cam;
	FVector CamEngine;
	if (!Profile.IsValid() || !CameraFrameLocal(Cam, &CamEngine) || Cam.LengthSquared() < 1.0)
	{
		return;
	}
	const AV::DVec3 Dir = Cam.Normalized();
	const double Now = FPlatformTime::Seconds();
	if (Now >= NextLocalRealSeconds)
	{
		NextLocalRealSeconds = Now + 0.1;
		CameraState = Hz::Evaluate(*Profile, Events, Dir, T, Cam.Length() - Profile->Radius);
		CameraSample = MakeSample(CameraState, Dir, T);
		PublishTransitions(T, Dir, Cam, CamEngine);
	}
	if (GameDt > 0.0 && GameDt < 600.0)
	{
		UpdateImpacts(T - GameDt, T, CameraState, Dir, Cam);
	}
	UpdateShake(CameraState, Cam, RealDt);
	UpdateMeteors(CameraState, Cam, CamEngine, RealDt);
	UpdateLavaGlow(T, Cam);
	UpdateVolumes(T, Cam);
}

void UAVHazardSubsystem::PublishTransitions(double T, const AV::DVec3& CamDir, const AV::DVec3& CamLocal, const FVector& CamEngine)
{
	UAVEventBus* Bus = UAVEventBus::Get(this);
	if (!Bus || !Profile.IsValid())
	{
		return;
	}
	const double R = Profile->Radius;
	TSet<uint64> Live;
	for (const Hz::Event& E : Events)
	{
		const bool bGlobal = Hz::PlacementOf(E.Type) == Hz::Placement::Global;
		const AV::DVec3 C = E.CenterAt(FMath::Max(T, E.Start), R);
		const double DistM = bGlobal ? 0.0 : Hz::Angle(CamDir, C) * R;
		// Eruptions are seen and heard from far away; everything else matters inside its footprint.
		const double Reach = bGlobal ? 1.0e30 : (E.Type == Hz::Kind::Eruption ? FMath::Max(E.Radius * 1.3, LavaLightRangeM) : E.Radius * 1.2);
		const bool bInReach = DistM <= Reach;
		uint8& State = Announced.FindOrAdd(E.Id);
		Live.Add(E.Id);
		auto Send = [&](EAVHazardPhase Phase, float Seconds, float Energy)
		{
			FAVHazardEvent Ev;
			Ev.BodyId = ActiveBody;
			Ev.Kind = ToKind(E.Type);
			Ev.Phase = Phase;
			Ev.EventId = E.Id;
			Ev.Severity = float(E.Severity);
			Ev.EnginePosition = bGlobal ? CamEngine : EventEnginePosition(E, T);
			// Eruptions: straight-line distance (sound delay, a column seen from altitude). Storms
			// and quakes: distance along the ground, so a camera 20 km up a gas giant's deck is
			// not told a storm overhead is "20 km away".
			Ev.DistanceM = bGlobal ? 0.0f
				: (E.Type == Hz::Kind::Eruption ? float(FVector::Dist(Ev.EnginePosition, CamEngine) / AV::MetresToUU) : float(DistM));
			Ev.Energy = Energy;
			Ev.Seconds = Seconds;
			Ev.UniversalTime = T;
			Bus->Publish(Ev);
			++EventsPublished;
		};
		if (!bInReach)
		{
			if (State != 0)
			{
				Send(EAVHazardPhase::Clear, 0.0f, 0.0f);
				State = 0;
			}
			continue;
		}
		if (E.Warning(T) && State == 0)
		{
			State = 1;
			Send(EAVHazardPhase::Warning, float(E.Start - T), 0.0f);
		}
		else if (E.Active(T) && State < 2)
		{
			State = 2;
			float Energy = float(E.Severity);
			if (E.Type == Hz::Kind::Quake)
			{
				// Quakes: how hard the ground shakes here (felt shaking at the peak PGA, faded out
				// above the ground), so audio's rumble matches the camera shake.
				Energy = float(Hz::FeltShake(Hz::PeakGroundAccelerationG(Hz::QuakeMagnitude(E.Severity), DistM)) * OnGround01);
			}
			Send(EAVHazardPhase::Onset, float(E.End() - T), Energy);
			if (E.Type == Hz::Kind::Eruption && !E.bCryo)
			{
				Send(EAVHazardPhase::Impulse, 0.0f, float(0.4 + 0.6 * E.Severity)); // the opening blast
			}
		}
	}
	// Ended or dropped events: clear them once.
	for (auto It = Announced.CreateIterator(); It; ++It)
	{
		if (!Live.Contains(It.Key()))
		{
			if (It.Value() != 0)
			{
				FAVHazardEvent Ev;
				Ev.BodyId = ActiveBody;
				Ev.Phase = EAVHazardPhase::Clear;
				Ev.EventId = It.Key();
				Ev.UniversalTime = T;
				Bus->Publish(Ev);
			}
			It.RemoveCurrent();
		}
	}
	(void)CamLocal;
}

void UAVHazardSubsystem::UpdateImpacts(double T0, double T1, const Hz::PointState& P, const AV::DVec3& CamDir, const AV::DVec3& CamLocal)
{
	if (P.ImpactsPerHourPer100Km2 <= 0.0 || !Profile.IsValid())
	{
		return;
	}
	std::vector<Hz::Impact> Hits;
	Hz::ImpactsNear(*Profile, CamDir, ImpactRangeM, T0, T1, P.ImpactsPerHourPer100Km2, Hits);
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	UAVEventBus* Bus = UAVEventBus::Get(this);
	for (const Hz::Impact& I : Hits)
	{
		++ImpactsSeen;
		const AV::DVec3 At = I.Dir * GroundRadiusAt(I.Dir);
		const double DistM = (At - CamLocal).Length();
		const float Energy = float(FMath::Clamp((FMath::LogX(10.0, I.EnergyKt) + 3.0) / 3.0, 0.0, 1.0));
		if (Bus && Frames)
		{
			FAVHazardEvent Ev;
			Ev.BodyId = ActiveBody;
			Ev.Kind = EAVHazardKind::MeteorShower;
			Ev.Phase = EAVHazardPhase::Impulse;
			Ev.EventId = I.Id;
			Ev.Severity = Energy;
			Ev.EnginePosition = Frames->FrameLocalToEngine(At);
			Ev.DistanceM = float(DistM);
			Ev.Energy = Energy;
			Ev.UniversalTime = I.Time;
			Bus->Publish(Ev);
		}
		// Flash (an unburnt impact on an airless body is a brief white-hot spark; through air a fireball).
		if (CVarHazardsMeteors.GetValueOnGameThread() && DistM < ImpactRangeM)
		{
			EnsureVisualActor();
			if (FlashLight && Frames)
			{
				FlashLight->SetWorldLocation(Frames->FrameLocalToEngine(At + I.Dir * 30.0));
				FlashPeak = float(2.0e6 + 6.0e8 * double(Energy) * double(Energy)); // candela
				FlashLeft = 0.25f + 0.5f * Energy;
			}
		}
		if (ShakeModifier && DistM < 8000.0)
		{
			ShakeModifier->Kick(Energy * float(1.0 - DistM / 8000.0));
		}
	}
}

void UAVHazardSubsystem::UpdateShake(const Hz::PointState& P, const AV::DVec3& CamLocal, float RealDt)
{
	UWorld* World = GetWorld();
	APlayerController* PC = World ? World->GetFirstPlayerController() : nullptr;
	if (!PC || !PC->PlayerCameraManager)
	{
		return;
	}
	if (!ShakeModifier || ShakeModifier->GetOwnerCamera() != PC->PlayerCameraManager)
	{
		ShakeModifier = Cast<UAVHazardCameraModifier>(PC->PlayerCameraManager->AddNewCameraModifier(UAVHazardCameraModifier::StaticClass()));
	}
	if (!ShakeModifier)
	{
		return;
	}
	// Only the ground shakes: fade out between 30 m and 300 m above it.
	const double Now = FPlatformTime::Seconds();
	const AV::DVec3 Dir = CamLocal.Normalized();
	// Kept fresh whenever the body has quakes (not only while shaking): a quake's onset uses it to
	// say how hard the ground shakes here before the first shaking frame.
	const bool bQuakeBody = P.PgaG > 0.0 || std::any_of(Profile->Hazards.begin(), Profile->Hazards.end(),
		[](const Hz::HazardDef& D) { return D.Type == Hz::Kind::Quake; });
	if (bQuakeBody && (Now >= NextGroundCheckSeconds || AV::Dot(Dir, GroundCheckDir) < 0.99999))
	{
		NextGroundCheckSeconds = Now + 0.25;
		GroundCheckDir = Dir;
		const IAVPlanetSurface* S = Cast<IAVPlanetSurface>(SurfaceObject.Get());
		CachedGroundRadius = (S && S->HasSolidSurface()) ? S->GetMeanRadius() + S->QuerySurface(FVector3d(Dir.X, Dir.Y, Dir.Z), 0).Height : 0.0;
	}
	const double Above = CachedGroundRadius > 0.0 ? CamLocal.Length() - CachedGroundRadius : 1.0e9;
	const double OnGround = 1.0 - FMath::SmoothStep(30.0, 300.0, Above);
	OnGround01 = float(OnGround);
	ShakeModifier->PgaG = float(P.PgaG * OnGround);
	ShakeModifier->Hz = float(FMath::Max(0.6, P.QuakeHz));
	(void)RealDt;
}

void UAVHazardSubsystem::EnsureVisualActor()
{
	if (VisualActor)
	{
		return;
	}
	UWorld* World = GetWorld();
	if (!World)
	{
		return;
	}
	FActorSpawnParameters SP;
	SP.Name = TEXT("AV_HazardVisuals");
	SP.ObjectFlags |= RF_Transient;
	VisualActor = World->SpawnActor<AActor>(AActor::StaticClass(), FTransform::Identity, SP);
	if (!VisualActor)
	{
		return;
	}
	MeteorMesh = NewObject<UProceduralMeshComponent>(VisualActor, TEXT("Meteors"));
	VisualActor->SetRootComponent(MeteorMesh);
	MeteorMesh->SetMobility(EComponentMobility::Movable);
	MeteorMesh->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	MeteorMesh->SetCastShadow(false);
	MeteorMesh->bVisibleInRayTracing = false;
	MeteorMesh->bAffectDistanceFieldLighting = false;
	MeteorMesh->RegisterComponent();
	const UAVRenderSettings* Settings = GetDefault<UAVRenderSettings>();
	if (UMaterialInterface* M = Settings->MeteorMaterial.LoadSynchronous())
	{
		MeteorMID = UMaterialInstanceDynamic::Create(M, this);
	}
	else
	{
		UE_LOG(LogAetherVoxel, Warning, TEXT("AVRender: no meteor material (%s). Run Tools/Editor/av_setup_sky.py."), *Settings->MeteorMaterial.ToString());
	}
	auto MakeLight = [this](const TCHAR* Name, const FLinearColor& Colour)
	{
		UPointLightComponent* L = NewObject<UPointLightComponent>(VisualActor, Name);
		L->SetMobility(EComponentMobility::Movable);
		L->SetupAttachment(MeteorMesh);
		L->SetUsingAbsoluteLocation(true);
		L->SetIntensityUnits(ELightUnits::Candelas);
		L->SetIntensity(0.0f);
		L->SetLightColor(Colour);
		L->SetCastShadows(false);
		L->SetAttenuationRadius(3.0e6f); // 30 km
		L->SetSourceRadius(20000.0f);    // a broad glowing area, not a point
		L->SetVisibility(false);
		L->RegisterComponent();
		return L;
	};
	for (int32 I = 0; I < MaxLavaLights; ++I)
	{
		LavaLights.Add(MakeLight(*FString::Printf(TEXT("LavaGlow%d"), I), FLinearColor(1.0f, 0.32f, 0.07f)));
	}
	FlashLight = MakeLight(TEXT("ImpactFlash"), FLinearColor(1.0f, 0.93f, 0.85f));
}

void UAVHazardSubsystem::UpdateMeteors(const Hz::PointState& P, const AV::DVec3& CamLocal, const FVector& CamEngine, float RealDt)
{
	const bool bOn = CVarHazardsMeteors.GetValueOnGameThread();
	// Impact flash decay.
	if (FlashLight)
	{
		FlashLeft = FMath::Max(0.0f, FlashLeft - RealDt);
		const float K = FlashLeft > 0.0f ? FMath::Square(FlashLeft / 0.75f) : 0.0f;
		FlashLight->SetIntensity(FlashPeak * FMath::Min(1.0f, K));
		FlashLight->SetVisibility(bOn && FlashLeft > 0.0f);
	}
	const double Rate = bOn ? P.MeteorsPerMinute / 60.0 : 0.0;
	if (Rate <= 0.0 && Streaks.Num() == 0)
	{
		if (MeteorMesh && MeteorMesh->GetNumSections() > 0)
		{
			MeteorMesh->ClearAllMeshSections();
		}
		return;
	}
	EnsureVisualActor();
	if (!MeteorMesh || !MeteorMID)
	{
		return;
	}
	VisualActor->SetActorHiddenInGame(false);
	const AV::DVec3 Up = CamLocal.Normalized();
	AV::DVec3 East, North;
	Hz::LocalAxes(Up, East, North);
	// Radiant: a fixed sky point per shower (deterministic from the lead shower event).
	uint64 ShowerId = 0;
	for (const Hz::Event& E : Events)
	{
		if (E.Type == Hz::Kind::MeteorShower && E.Active(LastUniversalTime))
		{
			ShowerId = E.Id;
			break;
		}
	}
	const double RA = AV::HashToUnit(AV::Mix64(ShowerId ^ 0x7AD1)) * AV::TwoPi;
	const double Dec = 0.2 + 0.6 * AV::HashToUnit(AV::Mix64(ShowerId ^ 0x7AD2));
	const AV::DVec3 Radiant = (East * (FMath::Cos(RA) * FMath::Cos(Dec)) + North * (FMath::Sin(RA) * FMath::Cos(Dec)) + Up * FMath::Sin(Dec)).Normalized();
	// Poisson births; each meteor burns at 80-110 km altitude, 30-250 km away, moving away from the radiant.
	// Only the sky in front of the camera is populated (azimuth within 75 degrees of the view), at
	// the all-sky rate times that share: what can be seen is statistically the same, and a streak
	// born behind the viewer is wasted (Kanpeki round 3: three shots, none had one in view).
	constexpr double ViewHalfAz = 75.0 * (AV::Pi / 180.0);
	double ViewAz = 0.0;
	{
		const APlayerController* PC = GetWorld() ? GetWorld()->GetFirstPlayerController() : nullptr;
		const FVector F = PC && PC->PlayerCameraManager ? PC->PlayerCameraManager->GetCameraRotation().Vector() : FVector::ForwardVector;
		const AV::DVec3 Fl{F.X, F.Y, F.Z};
		ViewAz = FMath::Atan2(AV::Dot(Fl, North), AV::Dot(Fl, East));
	}
	int32 Births = 0;
	double Expect = Rate * RealDt * (2.0 * ViewHalfAz / AV::TwoPi);
	while (Streaks.Num() < MaxStreaks && Expect > 0.0 && Births < 4)
	{
		if (VisualRng.FRand() >= float(FMath::Min(1.0, Expect)))
		{
			break;
		}
		Expect -= 1.0;
		++Births;
		const double Az = ViewAz + VisualRng.FRandRange(float(-ViewHalfAz), float(ViewHalfAz));
		const double Range = VisualRng.FRandRange(30000.0f, 250000.0f);
		const double Alt = VisualRng.FRandRange(80000.0f, 110000.0f);
		const AV::DVec3 Horiz = East * FMath::Cos(Az) + North * FMath::Sin(Az);
		const AV::DVec3 Pos = CamLocal + Horiz * Range + Up * Alt;
		// Away from the radiant, mostly downward through the air.
		const AV::DVec3 Out = (Pos - CamLocal).Normalized();
		const AV::DVec3 Dir = ((Out - Radiant * AV::Dot(Out, Radiant)).Normalized() * 0.6 - Up * 0.4).Normalized();
		const double Speed = VisualRng.FRandRange(30000.0f, 65000.0f); // m/s
		FStreak S;
		S.Start = CamEngine + HzToF(Pos - CamLocal) * AV::MetresToUU;
		S.Velocity = HzToF(Dir * Speed) * AV::MetresToUU;
		S.Life = VisualRng.FRandRange(0.25f, 1.2f);
		// Shower meteors seen by eye are mostly as bright as the brightest stars or brighter (the
		// faint ones are lost in the star field anyway); a few are fireballs.
		S.Brightness = FMath::Pow(VisualRng.FRand(), 2.0f) * 4.0f + 1.0f;
		S.LengthUU = float(Speed * 0.2 * AV::MetresToUU); // the glowing train trails ~0.2 s
		Streaks.Add(S);
		++StreaksBorn;
	}
	TArray<FVector> V, N;
	TArray<int32> Tri;
	TArray<FVector2D> UV;
	TArray<FLinearColor> Col;
	const FVector Origin = CamEngine;
	VisualActor->SetActorLocation(Origin);
	for (int32 I = Streaks.Num() - 1; I >= 0; --I)
	{
		FStreak& S = Streaks[I];
		S.Age += RealDt;
		if (S.Age >= S.Life)
		{
			Streaks.RemoveAtSwap(I);
			continue;
		}
		const FVector Head = S.Start + S.Velocity * S.Age;
		const FVector Tail = Head - S.Velocity.GetSafeNormal() * FMath::Min(S.LengthUU, float(S.Velocity.Size() * S.Age));
		const FVector Mid = 0.5 * (Head + Tail);
		const FVector ToCam = (Origin - Mid).GetSafeNormal();
		const FVector Side = FVector::CrossProduct(Head - Tail, ToCam).GetSafeNormal();
		// Half-width ~3 px whatever the distance (1.45 mrad per px at 1080p, 90 deg): the material's
		// soft profile leaves a 2-3 px core, which survives TSR at 83% screen percentage. At 1.5 px
		// a streak resolved to a faint dash in screenshots (Kanpeki round 2).
		const float Width = float(FVector::Dist(Mid, Origin)) * 0.0045f;
		const float Life01 = S.Age / S.Life;
		const float Fade = FMath::Sin(Life01 * UE_PI) * S.Brightness;
		const int32 B = V.Num();
		V.Append({Tail - Side * Width - Origin, Tail + Side * Width - Origin, Head + Side * Width - Origin, Head - Side * Width - Origin});
		UV.Append({FVector2D(0, 0), FVector2D(0, 1), FVector2D(1, 1), FVector2D(1, 0)});
		const bool bPaint = CVarHazardsDebugPaint.GetValueOnGameThread();
		const FLinearColor Hue = bPaint ? FLinearColor(1.0f, 0.0f, 1.0f, FMath::Max(Fade, 4.0f)) // AV.Hazards.DebugPaint
			: FLinearColor(0.75f, 0.9f, 1.0f, Fade); // magnesium-green to white
		Col.Append({Hue, Hue, Hue, Hue});
		N.Append({ToCam, ToCam, ToCam, ToCam});
		Tri.Append({B, B + 1, B + 2, B, B + 2, B + 3});
	}
	if (V.Num() == 0)
	{
		MeteorMesh->ClearAllMeshSections();
		return;
	}
	MeteorMesh->CreateMeshSection_LinearColor(0, V, Tri, N, UV, Col, TArray<FProcMeshTangent>(), false);
	MeteorMesh->SetMaterial(0, MeteorMID);
}

void UAVHazardSubsystem::UpdateLavaGlow(double T, const AV::DVec3& CamLocal)
{
	if (!Profile.IsValid())
	{
		return;
	}
	const bool bOn = CVarHazardsLava.GetValueOnGameThread();
	// The nearest active (non-cryo) eruptions within range get the lights.
	struct FPick { int32 Index; double Dist; };
	TArray<FPick, TInlineAllocator<16>> Picks;
	const AV::DVec3 Dir = CamLocal.Normalized();
	for (int32 I = 0; bOn && I < int32(Events.size()); ++I)
	{
		const Hz::Event& E = Events[size_t(I)];
		if (E.Type != Hz::Kind::Eruption || E.bCryo || !E.Active(T))
		{
			continue;
		}
		const double D = Hz::Angle(Dir, E.Center) * Profile->Radius;
		if (D < LavaLightRangeM)
		{
			Picks.Add({I, D});
		}
	}
	if (Picks.Num() == 0 && LavaLights.Num() == 0)
	{
		return;
	}
	Picks.Sort([](const FPick& A, const FPick& B) { return A.Dist < B.Dist; });
	EnsureVisualActor();
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	for (int32 L = 0; L < LavaLights.Num(); ++L)
	{
		UPointLightComponent* Light = LavaLights[L];
		if (!Light)
		{
			continue;
		}
		if (L >= Picks.Num() || !Frames)
		{
			Light->SetVisibility(false);
			continue;
		}
		const Hz::Event& E = Events[size_t(Picks[L].Index)];
		const double Cone = E.VentIndex >= 0 && E.VentIndex < int32(Profile->Vents.size()) ? Profile->Vents[size_t(E.VentIndex)].ConeHeight : 0.0;
		// The light stands for the glowing fountain and the lit underside of the column: ~500 m over
		// the rim, so it reaches the ground around the vent at a usable angle (at 250 m the ground a
		// few km out got it at grazing incidence and stayed dark).
		const double R = GroundRadiusAt(E.Center) + 0.1 * Cone + 500.0;
		Light->SetWorldLocation(Frames->FrameLocalToEngine(E.Center * R));
		// Flicker: lava fountains pulse on 1-5 s scales.
		const double Fl = 0.8 + 0.12 * FMath::Sin(T * 1.7 + double(E.Id % 97)) + 0.08 * FMath::Sin(T * 4.3 + double(E.Id % 31));
		const double Cd = 6.0e7 * E.Severity * E.Envelope(T) * Fl; // at 10 km: ~0.6 lux, a full moon's worth of red light
		Light->SetIntensity(float(Cd));
		Light->SetVisibility(Cd > 1.0);
	}
}

// --- Volumes: eruption columns, cryo plumes, haboob walls --------------------------------------
//
// The cloud atlas carries the regional effect (ash cloud, dust, cover) at ~10 km texels; these
// meshes carry what is seen from the ground: a column a few km wide rising to its plume height
// and spreading into an umbrella, a lava-lit base, a white geyser plume on icy moons, and the wall
// of a haboob. All are lathe or ribbon meshes in frame-local metres around an anchor (re-placed
// on origin rebases), shaded by M_AVHazardVolume (billowing noise, soft silhouettes, depth fade).

namespace
{
	struct FHzVolumeBuffers
	{
		TArray<FVector> V, N;
		TArray<int32> Tri;
		TArray<FVector2D> UV0, UV1;
		TArray<FLinearColor> Col;
	};

	struct FHzRing { double H, R, Alpha; };

	/** Lathe a profile of rings around Up at Base (frame-local), vertices relative to Anchor (cm). */
	void HzLathe(FHzVolumeBuffers& B, const AV::DVec3& Anchor, const AV::DVec3& Base, const AV::DVec3& Up, const AV::DVec3& Lean,
		const TArray<FHzRing>& Profile, const FLinearColor& Albedo, float Glow)
	{
		constexpr int32 Seg = 40;
		AV::DVec3 East, North;
		Hz::LocalAxes(Up, East, North);
		const double Top = FMath::Max(1.0, Profile.Last().H);
		const int32 First = B.V.Num();
		for (int32 I = 0; I < Profile.Num(); ++I)
		{
			const FHzRing& Rg = Profile[I];
			const FHzRing& Pv = Profile[FMath::Max(0, I - 1)];
			const FHzRing& Nx = Profile[FMath::Min(Profile.Num() - 1, I + 1)];
			const double H01 = FMath::Clamp(Rg.H / Top, 0.0, 1.0);
			const AV::DVec3 Centre = Base + Up * Rg.H + Lean * (H01 * H01);
			for (int32 J = 0; J <= Seg; ++J)
			{
				const double A = double(J) / Seg * AV::TwoPi;
				const AV::DVec3 Radial = East * FMath::Cos(A) + North * FMath::Sin(A);
				const AV::DVec3 P = Centre + Radial * Rg.R;
				AV::DVec3 Nn = Radial * (Nx.H - Pv.H) - Up * (Nx.R - Pv.R);
				Nn = Nn.LengthSquared() > 1e-12 ? Nn.Normalized() : Up;
				B.V.Add(HzToF(P - Anchor) * AV::MetresToUU);
				B.N.Add(HzToF(Nn));
				B.UV0.Add(FVector2D(A * FMath::Max(Rg.R, 1.0), Rg.H));
				B.UV1.Add(FVector2D(H01, Glow));
				B.Col.Add(FLinearColor(Albedo.R, Albedo.G, Albedo.B, float(FMath::Clamp(Rg.Alpha, 0.0, 1.0))));
			}
		}
		for (int32 I = 0; I + 1 < Profile.Num(); ++I)
		{
			for (int32 J = 0; J < Seg; ++J)
			{
				const int32 A0 = First + I * (Seg + 1) + J, A1 = A0 + 1, B0 = A0 + Seg + 1, B1 = B0 + 1;
				B.Tri.Append({A0, B0, A1, A1, B0, B1});
			}
		}
	}

	/** A curved wall along the leading edge of a moving storm disc, plus a deeper, taller layer behind. */
	void HzWall(FHzVolumeBuffers& B, const AV::DVec3& Anchor, const AV::DVec3& Ctr, const AV::DVec3& Heading, double DiscRadiusM,
		double BodyR, TFunctionRef<double(const AV::DVec3&)> GroundR, double HeightM, double Alpha, const FLinearColor& Albedo)
	{
		constexpr int32 Seg = 32;
		const AV::DVec3 Side = AV::Cross(Ctr, Heading).Normalized();
		for (int32 Layer = 0; Layer < 2; ++Layer)
		{
			const double Back = Layer == 0 ? 0.0 : 2500.0;
			const double Hl = HeightM * (Layer == 0 ? 1.0 : 1.35);
			const double Al = Alpha * (Layer == 0 ? 1.0 : 0.65);
			const double Rows[4] = {-60.0, 0.35, 0.75, 1.0};
			const double RowAlpha[4] = {1.0, 0.95, 0.6, 0.0};
			const int32 First = B.V.Num();
			for (int32 Row = 0; Row < 4; ++Row)
			{
				for (int32 J = 0; J <= Seg; ++J)
				{
					const double Phi = FMath::DegreesToRadians(-70.0 + 140.0 * double(J) / Seg);
					const AV::DVec3 D = (Heading * FMath::Cos(Phi) + Side * FMath::Sin(Phi)).Normalized();
					const AV::DVec3 EdgeDir = Hz::RotateAbout(Ctr, AV::Cross(Ctr, D).Normalized(), (DiscRadiusM - Back) / BodyR).Normalized();
					const double Hm = Row == 0 ? Rows[0] : Rows[Row] * Hl;
					// Taller in the middle of the front, lower toward the flanks; leans back at the top.
					const double Shape = 0.55 + 0.45 * FMath::Cos(Phi * 1.1);
					const AV::DVec3 Out = EdgeDir * (GroundR(EdgeDir) + Hm * (Row == 0 ? 1.0 : Shape)) - D * (0.25 * FMath::Max(0.0, Hm) * Shape);
					B.V.Add(HzToF(Out - Anchor) * AV::MetresToUU);
					B.N.Add(HzToF(D));
					B.UV0.Add(FVector2D(Phi * DiscRadiusM, FMath::Max(0.0, Hm)));
					B.UV1.Add(FVector2D(Row == 0 ? 0.0 : Rows[Row], 0.0));
					B.Col.Add(FLinearColor(Albedo.R, Albedo.G, Albedo.B, float(FMath::Clamp(Al * RowAlpha[Row], 0.0, 1.0))));
				}
			}
			for (int32 Row = 0; Row < 3; ++Row)
			{
				for (int32 J = 0; J < Seg; ++J)
				{
					const int32 A0 = First + Row * (Seg + 1) + J, A1 = A0 + 1, B0 = A0 + Seg + 1, B1 = B0 + 1;
					B.Tri.Append({A0, B0, A1, A1, B0, B1});
				}
			}
		}
	}
} // namespace

void UAVHazardSubsystem::EnsureVolumeActor()
{
	if (VolumeActor)
	{
		return;
	}
	UWorld* World = GetWorld();
	if (!World)
	{
		return;
	}
	FActorSpawnParameters SP;
	SP.Name = TEXT("AV_HazardVolumes");
	SP.ObjectFlags |= RF_Transient;
	VolumeActor = World->SpawnActor<AActor>(AActor::StaticClass(), FTransform::Identity, SP);
	if (!VolumeActor)
	{
		return;
	}
	VolumeMesh = NewObject<UProceduralMeshComponent>(VolumeActor, TEXT("Volumes"));
	VolumeActor->SetRootComponent(VolumeMesh);
	VolumeMesh->SetMobility(EComponentMobility::Movable);
	VolumeMesh->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	VolumeMesh->SetCastShadow(false);
	VolumeMesh->bVisibleInRayTracing = false;
	VolumeMesh->bAffectDistanceFieldLighting = false;
	VolumeMesh->RegisterComponent();
	const UAVRenderSettings* Settings = GetDefault<UAVRenderSettings>();
	if (UMaterialInterface* M = Settings->HazardVolumeMaterial.LoadSynchronous())
	{
		VolumeMID = UMaterialInstanceDynamic::Create(M, this);
	}
	else
	{
		UE_LOG(LogAetherVoxel, Warning, TEXT("AVRender: no hazard volume material (%s). Run Tools/Editor/av_setup_sky.py."),
			*Settings->HazardVolumeMaterial.ToString());
	}
}

void UAVHazardSubsystem::UpdateVolumes(double T, const AV::DVec3& CamLocal)
{
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	for (FLinearColor& C : CloudVolumeParams)
	{
		C = FLinearColor(0.0f, 0.0f, 0.0f, 0.0f);
	}
	CloudVolumeTopM = 0.0;
	CloudVolumesDrawn = 0;
	VolumeMarkers.Reset();
	if (!Profile.IsValid() || !Frames)
	{
		return;
	}
	// Keep the anchor on its frame-local spot through origin rebases (cheap, every frame).
	if (VolumeActor && VolumesDrawn > 0)
	{
		const FVector Want = Frames->FrameLocalToEngine(VolumeAnchor);
		if (!VolumeActor->GetActorLocation().Equals(Want, 1.0))
		{
			VolumeActor->SetActorLocation(Want);
		}
	}

	const double R = Profile->Radius;
	const AV::DVec3 CamDir = CamLocal.Normalized();
	constexpr double DrawRangeM = 400000.0;
	constexpr int32 MaxVolumes = 6;
	struct FPick { int32 Index; double Dist; };
	TArray<FPick, TInlineAllocator<16>> Picks;
	for (int32 I = 0; CVarHazardsVolumes.GetValueOnGameThread() && I < int32(Events.size()); ++I)
	{
		const Hz::Event& E = Events[size_t(I)];
		if (!E.Active(T) || (E.Type != Hz::Kind::Eruption && E.Type != Hz::Kind::Haboob && E.Type != Hz::Kind::Superstorm))
		{
			continue;
		}
		const double D = Hz::Angle(CamDir, E.CenterAt(T, R)) * R;
		if (D < DrawRangeM + E.Radius)
		{
			Picks.Add({I, D});
		}
	}
	Picks.Sort([](const FPick& A, const FPick& B) { return A.Dist < B.Dist; });
	if (Picks.Num() > MaxVolumes)
	{
		Picks.SetNum(MaxVolumes);
	}

	// Where the sky draws its volumetric cloud layer, the disasters ride in it: the cloud material
	// raymarches them with the clouds, so they are self-shadowed, lit by the sun and the sky with
	// multiple scattering, cast shadows on the ground, meet the terrain at its depth and have no
	// silhouette to give them away. Kanpeki round 2 showed what meshes do instead: a blown-out cone
	// with a hard edge where it met the ground. Meshes stay for bodies without clouds (airless moons).
	const UAVSkySubsystem* Sky = GetWorld() ? GetWorld()->GetSubsystem<UAVSkySubsystem>() : nullptr;
	const bool bCloudPass = CVarHazardsCloudVolumes.GetValueOnGameThread() && Sky && Sky->AreCloudsDrawn();
	// Superstorms only exist as cloud-pass volumes (bands in a gas giant's deck); no mesh fallback.
	if (!bCloudPass)
	{
		Picks.RemoveAll([this](const FPick& Pk) { return Events[size_t(Pk.Index)].Type == Hz::Kind::Superstorm; });
	}
	const AV::DVec3 CamGround = CamDir * GroundRadiusAt(CamDir);

	// Shared shape of each pick (metres; frame-local = planet-relative, since frames are planet-centred).
	struct FShape
	{
		bool bColumn = false, bCryo = false, bStorm = false;
		AV::DVec3 Base, Up, Lean;
		double H = 0.0, FullH = 0.0, VentR = 0.0, Umbrella = 0.0, Env = 0.0;
	};
	auto ShapeOf = [&](const Hz::Event& E) -> FShape
	{
		FShape S;
		S.Env = E.Envelope(T);
		const double Age = T - E.Start;
		if (E.Type == Hz::Kind::Eruption)
		{
			S.bColumn = true;
			S.bCryo = E.bCryo;
			S.Up = E.Center;
			const double Cone = E.VentIndex >= 0 && E.VentIndex < int32(Profile->Vents.size()) ? Profile->Vents[size_t(E.VentIndex)].ConeHeight : 0.0;
			// The vent is a summit crater ~30% of the cone below the rim.
			S.Base = S.Up * (GroundRadiusAt(S.Up) - 0.3 * Cone);
			S.FullH = Hz::PlumeHeightM(E.Severity) * (E.bCryo ? 0.45 : 1.0); // geysers: no buoyant column in thin, cold air
			// Explosive columns rise at ~120 m/s, then spread into the umbrella at ~25 m/s.
			S.H = FMath::Max(800.0, FMath::Min(S.FullH, 120.0 * Age));
			// Vent: a crater several hundred metres across; the plume then widens with height (half-
			// width ~0.1 z, Morton-Taylor-Turner entrainment, as M_AVClouds).
			S.VentR = E.bCryo ? 150.0 + 250.0 * E.Severity : 300.0 + 500.0 * E.Severity;
			const double NeckR = S.VentR + (E.bCryo ? 0.07 : 0.10) * 0.8 * S.FullH;
			const double UmbrellaMax = 6000.0 + 20000.0 * E.Severity;
			S.Umbrella = (!E.bCryo && Age > S.FullH / 120.0) ? FMath::Min(UmbrellaMax, NeckR + 25.0 * (Age - S.FullH / 120.0)) : 0.0;
			S.Lean = E.HeadingAt(T, R) * ((E.bCryo ? 0.03 : 0.12) * S.H); // geysers in thin air barely bend
		}
		else if (E.Type == Hz::Kind::Superstorm)
		{
			S.bStorm = true;
			S.Up = E.CenterAt(T, R);
			S.Base = S.Up * R;
			S.H = 0.0;
		}
		else
		{
			S.Up = E.CenterAt(T, R);
			S.Base = S.Up * CamGround.Length(); // dust hugs the ground around the camera
			S.H = (1500.0 + 1500.0 * E.Severity) * FMath::Clamp(S.Env * 1.5, 0.0, 1.0);
			S.FullH = S.H;
			S.Lean = E.HeadingAt(T, R);
		}
		return S;
	};

	// Which picks the cloud pass carries; the rest are meshes. Cryo plumes are meshes by default:
	// on Rime the raymarched plume did not show at all (Kanpeki round 6, 0% painted), while the
	// mesh read as a soft white column (AV.Hazards.CryoCloud 1 for the volume, to investigate).
	TArray<bool, TInlineAllocator<16>> InCloud;
	InCloud.Init(false, Picks.Num());
	if (bCloudPass)
	{
		const float LavaNits = FMath::Max(0.0f, CVarHazardsLavaNits.GetValueOnGameThread());
		const bool bCryoCloud = CVarHazardsCryoCloud.GetValueOnGameThread();
		bool bNeedsGround = false;
		for (int32 PickI = 0; PickI < Picks.Num(); ++PickI)
		{
			if (CloudVolumesDrawn >= MaxCloudVolumes)
			{
				break;
			}
			const Hz::Event& E = Events[size_t(Picks[PickI].Index)];
			const FShape S = ShapeOf(E);
			if (S.bCryo && !bCryoCloud)
			{
				continue;
			}
			InCloud[PickI] = true;
			FLinearColor* V = CloudVolumeParams + CloudVolumesDrawn * 4;
			const float Kind = S.bStorm ? 4.0f : (S.bColumn ? (S.bCryo ? 2.0f : 1.0f) : 3.0f);
			V[0] = FLinearColor(float(S.Base.X), float(S.Base.Y), float(S.Base.Z), Kind);
			bNeedsGround |= !S.bStorm;
			if (S.bStorm)
			{
				// Eye ~10% of the storm radius, the pattern turning once in ~40 min (visible drift
				// against the deck at x3 jets without strobing in the temporal reprojection).
				V[1] = FLinearColor(float(0.1 * E.Radius), float(E.Radius), float(AV::TwoPi / 2400.0), float(0.006 * S.Env));
				V[2] = FLinearColor(0.0f, 0.0f, 0.0f, float(E.Severity * S.Env));
				V[3] = FLinearColor(0.9f, 0.9f, 0.9f, 0.0f);
			}
			else if (S.bColumn)
			{
				// Extinction: fresh ash is opaque within ~150 m; a cryo jet is dense ice near the vent
				// (0.005 and 0.012 read as faint overcast on Kanpeki), thinning as it rises.
				const double Sigma = (S.bCryo ? 0.03 : 0.02) * S.Env;
				V[1] = FLinearColor(float(S.H), float(S.VentR), float(S.Umbrella), float(Sigma));
				// Lava light: fountains pulse on 1-5 s scales.
				const double Fl = 0.8 + 0.12 * FMath::Sin(T * 1.7 + double(E.Id % 97)) + 0.08 * FMath::Sin(T * 4.3 + double(E.Id % 31));
				const double Glow = S.bCryo || !CVarHazardsLava.GetValueOnGameThread() ? 0.0 : LavaNits * E.Severity * S.Env * Fl;
				V[2] = FLinearColor(float(S.Lean.X), float(S.Lean.Y), float(S.Lean.Z), float(Glow));
				// Single-scattering albedo. Ash particles scatter most of the light they intercept
				// (SSA ~0.8-0.9 in the visible); a column looks dark because it is optically thick
				// and shadows itself, which the renderer does. 0.30 killed the multiple scattering
				// and rendered a flat grey haze (Kanpeki round 3). Steam lightens it higher up.
				V[3] = S.bCryo ? FLinearColor(0.95f, 0.96f, 0.98f, float(S.FullH)) : FLinearColor(0.80f, 0.75f, 0.69f, float(S.FullH));
				CloudVolumeTopM = FMath::Max(CloudVolumeTopM, S.Base.Length() + S.H * 1.05 + S.Lean.Length() * 0.1 - R);
			}
			else
			{
				// Haboob: visibility inside a severe wall drops to a few hundred metres (sigma ~ 3.9 / V).
				const double Sigma = 0.012 * FMath::Clamp(S.Env * 1.5, 0.0, 1.0);
				V[1] = FLinearColor(float(S.H), float(E.Radius), 0.0f, float(Sigma));
				V[2] = FLinearColor(float(S.Lean.X), float(S.Lean.Y), float(S.Lean.Z), 0.0f);
				// Kept below 0.72: the sunlit head of the wall clipped at the dust colour's full
				// albedo (7-10% of the frame blown out, Kanpeki round 3).
				const FLinearColor Dust = BodyDustColor * 0.85f;
				V[3] = FLinearColor(FMath::Min(Dust.R, 0.72f), FMath::Min(Dust.G, 0.72f), FMath::Min(Dust.B, 0.72f), float(E.MoveSpeed));
				CloudVolumeTopM = FMath::Max(CloudVolumeTopM, S.Base.Length() + S.H * 1.35 - R);
			}
			++CloudVolumesDrawn;
		}
		// Only ground-based volumes stretch the traced layer to the ground (a superstorm lives in the deck).
		CloudVolumeTopM = bNeedsGround ? FMath::Max(CloudVolumeTopM, 500.0) : 0.0;
	}

	// Where each pick is, every frame, for tests and overlays (GetHazardVisuals().Markers).
	for (int32 I = 0; I < Picks.Num(); ++I)
	{
		const Hz::Event& E = Events[size_t(Picks[I].Index)];
		const FShape S = ShapeOf(E);
		const bool bViaCloud = InCloud[I];
		auto Mark = [&](const TCHAR* Label, const AV::DVec3& Base, const AV::DVec3& Top, double RadiusM)
		{
			FAVHazardMarker M;
			M.Label = Label;
			M.Kind = ToKind(E.Type);
			M.EngineBase = Frames->FrameLocalToEngine(Base);
			M.EngineTop = Frames->FrameLocalToEngine(Top);
			M.RadiusM = float(RadiusM);
			M.bCloudPass = bViaCloud;
			VolumeMarkers.Add(M);
		};
		if (S.bStorm)
		{
			// The deck spans the 1-bar level to ~20 km; the eye is ~10% of the storm radius, the
			// eyewall peaks at 1.35x that.
			Mark(TEXT("storm eye"), S.Up * R, S.Up * (R + 20000.0), 0.18 * E.Radius); // the eye and its eyewall
			Mark(TEXT("storm"), S.Up * R, S.Up * (R + 20000.0), E.Radius);
		}
		else if (S.bColumn)
		{
			const AV::DVec3 Top = S.Base + S.Up * S.H + S.Lean;
			const double NeckR = S.VentR + (S.bCryo ? 0.07 : 0.10) * 0.8 * S.H;
			Mark(S.bCryo ? TEXT("cryo plume") : TEXT("column"), S.Base, Top, NeckR);
			if (S.Umbrella > 0.0)
			{
				const AV::DVec3 C = S.Base + S.Up * (0.8 * S.FullH) + S.Lean * 1.2;
				Mark(TEXT("umbrella"), C - S.Up * (0.07 * S.FullH), C + S.Up * (0.07 * S.FullH), S.Umbrella);
			}
			if (!S.bCryo)
			{
				Mark(TEXT("vent"), S.Base, S.Base + S.Up * 300.0, S.VentR);
			}
		}
		else
		{
			Mark(TEXT("haboob"), S.Base, S.Base + S.Up * S.H, E.Radius);
		}
	}

	const double Now = FPlatformTime::Seconds();
	if (Now < NextVolumeBuildSeconds)
	{
		return;
	}
	NextVolumeBuildSeconds = Now + 0.25;

	// Description (all picks) and the mesh fallback (the picks the cloud pass does not carry).
	VolumeLines.Reset();
	int32 MeshPicks = 0;
	for (const bool bIn : InCloud)
	{
		MeshPicks += bIn ? 0 : 1;
	}
	for (int32 I = 0; I < Picks.Num(); ++I)
	{
		const Hz::Event& E = Events[size_t(Picks[I].Index)];
		const FShape S = ShapeOf(E);
		const TCHAR* Via = InCloud[I] ? TEXT("cloud pass") : TEXT("mesh");
		if (S.bStorm)
		{
			VolumeLines += FString::Printf(TEXT("superstorm bands, eye %.1f km away (%s); "), Picks[I].Dist / 1000.0, Via);
		}
		else if (S.bColumn)
		{
			VolumeLines += FString::Printf(TEXT("%s %.1f km away, %.1f km high%s (%s); "), S.bCryo ? TEXT("cryo plume") : TEXT("eruption column"),
				Picks[I].Dist / 1000.0, S.H / 1000.0, S.Umbrella > 0.0 ? *FString::Printf(TEXT(", umbrella %.0f km"), S.Umbrella / 1000.0) : TEXT(""), Via);
		}
		else
		{
			VolumeLines += FString::Printf(TEXT("haboob wall %.1f km away, %.1f km high (%s); "), FMath::Max(0.0, (Picks[I].Dist - E.Radius) / 1000.0), S.H / 1000.0, Via);
		}
	}
	if (MeshPicks == 0)
	{
		if (VolumeMesh && VolumeMesh->GetNumSections() > 0)
		{
			VolumeMesh->ClearAllMeshSections();
		}
		VolumesDrawn = Picks.Num();
		return;
	}
	EnsureVolumeActor();
	if (!VolumeMesh)
	{
		VolumesDrawn = Picks.Num() - MeshPicks;
		return;
	}
	// Anchor at the ground under the camera: vertex offsets stay within a few hundred km (cm floats).
	VolumeAnchor = CamDir * R;
	FHzVolumeBuffers B;
	auto Ground = [this](const AV::DVec3& D) { return GroundRadiusAt(D); };
	for (int32 I = 0; I < Picks.Num(); ++I)
	{
		if (InCloud[I])
		{
			continue;
		}
		const Hz::Event& E = Events[size_t(Picks[I].Index)];
		const FShape S = ShapeOf(E);
		if (S.bStorm)
		{
			continue;
		}
		if (S.bColumn)
		{
			const double H = S.H;
			const double A = 0.9 * S.Env;
			// Radius at height z: the vent widening by entrainment, rounded off at the overshooting top.
			auto Rz = [&](double Z) { return S.VentR + (S.bCryo ? 0.07 : 0.10) * Z; };
			TArray<FHzRing> Prof;
			if (S.bCryo)
			{
				Prof = {{0.0, Rz(0.0), A * 0.7}, {0.3 * H, Rz(0.3 * H), A * 0.6}, {0.7 * H, Rz(0.7 * H), A * 0.4},
					{0.92 * H, Rz(0.92 * H), A * 0.2}, {H, 0.5 * Rz(H), 0.0}};
				HzLathe(B, VolumeAnchor, S.Base - S.Up * 40.0, S.Up, S.Lean, Prof, FLinearColor(0.9f, 0.93f, 0.97f), 0.0f);
			}
			else
			{
				Prof = {{0.0, Rz(0.0), A}, {0.12 * H, Rz(0.12 * H), A}, {0.4 * H, Rz(0.4 * H), A}, {0.65 * H, Rz(0.65 * H), A * 0.95},
					{0.78 * H, Rz(0.78 * H), A * 0.9}};
				if (S.Umbrella > 0.0)
				{
					Prof.Append({{0.84 * H, FMath::Max(Rz(0.84 * H), 0.6 * S.Umbrella), A * 0.85}, {0.92 * H, S.Umbrella, A * 0.7},
						{0.98 * H, 0.85 * S.Umbrella, A * 0.4}, {H, 0.35 * S.Umbrella, 0.0}});
				}
				else
				{
					Prof.Append({{0.92 * H, 0.95 * Rz(0.92 * H), A * 0.6}, {H, 0.5 * Rz(H), 0.0}});
				}
				// The glow channel is the lava light at the vent (the material confines it to the lowest
				// ~300 m of the column, so a 20 km column no longer glows for its first kilometre).
				HzLathe(B, VolumeAnchor, S.Base - S.Up * 40.0, S.Up, S.Lean, Prof, FLinearColor(0.11f, 0.10f, 0.095f), float(S.Env));
			}
		}
		else
		{
			HzWall(B, VolumeAnchor, S.Up, S.Lean, E.Radius, R, Ground, FMath::Max(200.0, S.H), 0.92 * FMath::Min(1.0, S.Env * 1.5), BodyDustColor);
		}
	}
	VolumeActor->SetActorLocation(Frames->FrameLocalToEngine(VolumeAnchor));
	VolumeMesh->CreateMeshSection_LinearColor(0, B.V, B.Tri, B.N, B.UV0, B.UV1, {}, {}, B.Col, {}, false);
	if (VolumeMID)
	{
		VolumeMID->SetScalarParameterValue(TEXT("LavaNits"), FMath::Max(0.0f, CVarHazardsLavaNits.GetValueOnGameThread()));
		VolumeMesh->SetMaterial(0, VolumeMID);
	}
	VolumesDrawn = Picks.Num();
}

bool UAVHazardSubsystem::IsDebugPaint()
{
	return CVarHazardsDebugPaint.GetValueOnGameThread();
}

FAVHazardVisuals UAVHazardSubsystem::GetHazardVisuals() const
{
	FAVHazardVisuals S;
	S.Volumes = VolumesDrawn;
	S.StreaksAlive = Streaks.Num();
	S.StreaksBorn = StreaksBorn;
	for (const UPointLightComponent* L : LavaLights)
	{
		S.LavaLightsOn += (L && L->IsVisible()) ? 1 : 0;
	}
	S.ShakePgaG = ShakeModifier ? ShakeModifier->PgaG : 0.0f;
	S.OnGround = OnGround01;
	S.Description = VolumeLines;
	S.Markers = VolumeMarkers;
	for (const UPointLightComponent* L : LavaLights)
	{
		if (L && L->IsVisible())
		{
			FAVHazardMarker M;
			M.Label = TEXT("lava light");
			M.Kind = EAVHazardKind::Eruption;
			M.EngineBase = M.EngineTop = L->GetComponentLocation();
			S.Markers.Add(M);
		}
	}
	for (const FStreak& St : Streaks)
	{
		FAVHazardMarker M;
		M.Label = TEXT("meteor");
		M.Kind = EAVHazardKind::MeteorShower;
		M.EngineTop = St.Start + St.Velocity * St.Age;
		M.EngineBase = M.EngineTop - St.Velocity.GetSafeNormal() * FMath::Min(St.LengthUU, float(St.Velocity.Size() * St.Age));
		M.Age01 = St.Life > 0.0f ? St.Age / St.Life : 0.0f;
		M.Brightness = St.Brightness;
		S.Markers.Add(M);
	}
	return S;
}

void UAVHazardSubsystem::CollectOverlay(TArray<FString>& Lines) const
{
	if (!Profile.IsValid())
	{
		Lines.Add(TEXT("hazards   none (no body)"));
		return;
	}
	const FAVHazardSample& S = CameraSample;
	int32 Active = 0, Warn = 0;
	for (const Hz::Event& E : Events)
	{
		Active += E.Active(LastUniversalTime) ? 1 : 0;
		Warn += E.Warning(LastUniversalTime) ? 1 : 0;
	}
	Lines.Add(FString::Printf(TEXT("hazards   %s climate, era %.2f %s (%+.1f C)  events %d active %d warning %d  vents %d  collect %.1f ms"),
		ClimateClass.IsEmpty() ? TEXT("calm") : *ClimateClass, S.EraSeverity, *S.EraName, S.TemperatureOffsetC, int32(Events.size()), Active, Warn,
		int32(Profile->Vents.size()), LastCollectMs));
	Lines.Add(FString::Printf(TEXT("hazards   here: PGA %.3f g @ %.1f Hz  ash %.2f plume %.2f icing %.2f wind x%.2f  meteors %.0f/min impacts %.2f/h  rad %.2f mSv/h  static %.2f aurora %.2f"),
		S.QuakePgaG, S.QuakeHz, S.Ash, S.Plume, S.Icing, S.WindScale, S.MeteorsPerMinute, S.ImpactsPerHour, S.RadiationMsvPerHour,
		S.RadioInterference, S.Aurora));
	if (S.LeadKind != EAVHazardKind::None)
	{
		Lines.Add(FString::Printf(TEXT("hazards   lead: %s %s sev %.2f, %.1f km, %s %.0f s  (published %d, impacts %d)"), AV::Hazard::LeadLabel(S),
			S.bLeadIsWarning ? TEXT("WARNING") : TEXT("ACTIVE"), S.LeadSeverity, S.LeadDistanceM / 1000.0f, S.bLeadIsWarning ? TEXT("in") : TEXT("ends in"),
			S.LeadSeconds, EventsPublished, ImpactsSeen));
	}
}
