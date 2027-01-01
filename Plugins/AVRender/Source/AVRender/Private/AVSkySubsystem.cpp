// Copyright AetherVoxel. All rights reserved.

#include "AVSkySubsystem.h"
#include "Render/AVGasGiantLookSubsystem.h"
#include "Engine/Texture2D.h"
#include "AVRenderSettings.h"
#include "AVWeatherSubsystem.h"
#include "AVSurfaceTrailSubsystem.h"
#include "AVHazardSubsystem.h"
#include "AVAtmosphereSubsystem.h"

#include "AVCoreConversions.h"
#include "AVCoreModule.h"
#include "Debug/AVDebugSubsystem.h"
#include "Debug/AVStats.h"
#include "Events/AVCoreEvents.h"
#include "Frames/AVFrameSubsystem.h"
#include "Pure/AVSolar.h"
#include "Services/AVServiceRegistry.h"
#include "Time/AVUniversalClockSubsystem.h"

#include "Camera/PlayerCameraManager.h"
#include "Components/DirectionalLightComponent.h"
#include "Components/SkyLightComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Components/VolumetricCloudComponent.h" // also declares AVolumetricCloud
#include "Engine/DirectionalLight.h"
#include "Engine/Engine.h"
#include "Engine/PostProcessVolume.h"
#include "Engine/SkyLight.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "GameFramework/PlayerController.h"
#include "HAL/IConsoleManager.h"
#include "HAL/PlatformTime.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Materials/MaterialInterface.h"
#include "Materials/MaterialParameterCollection.h"
#include "Materials/MaterialParameterCollectionInstance.h"
#include "RHI.h"

DECLARE_CYCLE_STAT(TEXT("Sky update"), STAT_AV_SkyUpdate, STATGROUP_AetherVoxel);

static TAutoConsoleVariable<float> CVarGasDeckSaturation(
	TEXT("AV.Sky.GasDeckSaturation"), 0.45f,
	TEXT("Saturation of the gas-giant map colours fed to the cloud deck (multiple scattering amplifies chroma; 0.45 matches the orbital impostor)."));
static TAutoConsoleVariable<float> CVarGasDeckTint(
	TEXT("AV.Sky.GasDeckTint"), 1.0f,
	TEXT("How much a gas giant's cloud deck takes its colours from the body's cloud-top map (0..1); keeps the hand-off from orbit seamless."));

static TAutoConsoleVariable<float> CVarLensFlare(TEXT("AV.Sky.LensFlare"), 0.0f,
	TEXT("Lens flare intensity (the engine's ghost discs, mirrored about the frame's centre from every bright highlight). 0 (default) = off: ")
	TEXT("the sun's glints on water threw coloured discs along the frame's bottom edge and across the view (water PR 40). -1 = the engine's own setting."));
static TAutoConsoleVariable<bool> CVarSkyEnable(TEXT("AV.Sky.Enable"), true,
	TEXT("Drive the sun, night light, stars, clouds and exposure from the frames (day/night on the universal clock)."));
static TAutoConsoleVariable<bool> CVarCloudsEnable(TEXT("AV.Clouds.Enable"), true, TEXT("Volumetric clouds on the active body."));
static TAutoConsoleVariable<int32> CVarCloudQuality(TEXT("AV.Clouds.Quality"), 3,
	TEXT("0 off, 1 low (0.75x samples, 40 km), 2 medium (2x, 50 km; sunlit clouds look grainy), 3 default (6x, 80 km)."));
static TAutoConsoleVariable<float> CVarCloudSampleScale(TEXT("AV.Clouds.SampleScale"), 1.0f,
	TEXT("Multiplies the view samples AV.Clouds.Quality picks (0.5 at quality 2 = the engine's default count)."));
static TAutoConsoleVariable<float> CVarCloudExtinction(TEXT("AV.Clouds.Extinction"), 0.035f,
	TEXT("Cloud extinction per metre at full density (thicker, darker clouds when higher)."));
static TAutoConsoleVariable<float> CVarCloudCover(TEXT("AV.Clouds.CoverOffset"), 0.0f,
	TEXT("Added to the weather atlas cloud cover in the material (-1..1, debugging and tuning)."));
static TAutoConsoleVariable<bool> CVarCloudAirShadows(TEXT("AV.Clouds.AirShadows"), false,
	TEXT("Clouds shadow the air itself (light shafts). UE 5.8 looks these shadows up in the wrong place away from the planet's north pole\n")
	TEXT("and draws the clear sky from a small picture, so they show as blurred patches and hard vertical edges in the blue. 1 = on."));
static TAutoConsoleVariable<float> CVarCloudAirShadowsAboveKm(TEXT("AV.Clouds.AirShadowsAboveKm"), 15.0f,
	TEXT("Above the cloud tops by this much (km), neither terrain nor clouds shadow the atmosphere. From orbit those shadows\n")
	TEXT("drew dark streaks and jagged fins through the air over the whole disc. Negative = always on."));
static TAutoConsoleVariable<float> CVarCloudShadowMaxKm(TEXT("AV.Clouds.ShadowExtentMaxKm"), 1500.0f,
	TEXT("Largest cloud shadow map extent (km). It grows with altitude to cover the ground out to the horizon;\n")
	TEXT("at the engine's fixed 150 km the shadowed ground ended in a straight-edged square seen from orbit."));
static TAutoConsoleVariable<bool> CVarRainShafts(TEXT("AV.Clouds.RainShafts"), true,
	TEXT("Grey rain shafts below raining clouds (the traced layer extends to sea level on worlds that rain)."));
static TAutoConsoleVariable<bool> CVarUnderRain(TEXT("AV.Clouds.CheapUnderRain"), true,
	TEXT("While it rains or snows on the camera from a closed deck: no distant rain shafts and fewer cloud samples."));
static TAutoConsoleVariable<bool> CVarStars(TEXT("AV.Sky.Stars"), true, TEXT("Star field at night (and always on airless bodies)."));
static TAutoConsoleVariable<float> CVarStarBrightness(TEXT("AV.Sky.StarBrightness"), 1.0f, TEXT("Star field brightness scale."));
static TAutoConsoleVariable<float> CVarNightLight(TEXT("AV.Sky.NightLight"), 0.08f,
	TEXT("Full-moon light as a fraction of the sun's authored intensity (artistic: real moonlight is ~2e-6)."));
static TAutoConsoleVariable<float> CVarNightFill(TEXT("AV.Sky.NightFill"), 0.006f,
	TEXT("Starlight/airglow fill on moonless nights, as a fraction of the sun's authored intensity (0 = pitch dark)."));
static TAutoConsoleVariable<bool> CVarNightShadows(TEXT("AV.Sky.NightShadows"), true,
	TEXT("The night light casts shadows while the sun is down (only one directional light ever casts)."));
static TAutoConsoleVariable<bool> CVarPerPixelTransmittance(TEXT("AV.Sky.PerPixelTransmittance"), true,
	TEXT("Per-pixel atmosphere transmittance on the sun (correct sunset colours across a curved planet)."));
static TAutoConsoleVariable<float> CVarSunStep(TEXT("AV.Sky.SunStepDeg"), 0.06f,
	TEXT("Turn the shadow-casting sun / night light only once it has moved this far (degrees).\n")
	TEXT("Any change of a directional light's direction throws away every cached virtual shadow map page, so a light that\n")
	TEXT("turns a little every frame re-renders all of its shadows every frame. 0 = turn every frame (the old behaviour)."));
static TAutoConsoleVariable<bool> CVarExposure(TEXT("AV.Sky.Exposure"), true,
	TEXT("Unbound post-process: wide auto-exposure range, darker nights, overcast grading."));
static TAutoConsoleVariable<float> CVarNightExposureBias(TEXT("AV.Sky.NightExposureBias"), -0.75f,
	TEXT("Exposure compensation at full night (stops): keeps nights dark after auto exposure adapts."));
static TAutoConsoleVariable<float> CVarShadeFloor(TEXT("AV.Sky.DayShadeFloorEV"), -3.6f,
	TEXT("By day in the open the exposure opens no wider than for this average (EV100): a slope in evening shade stays darker than one in the sun. -10 = no limit."));
static TAutoConsoleVariable<float> CVarShadeWarmth(TEXT("AV.Sky.LowSunWarmth"), 1500.0f,
	TEXT("Kelvin the white balance moves toward shade while the sun is low: under blue sky light alone brown ground looked green. 0 = none."));
static TAutoConsoleVariable<float> CVarSnowExposureBias(TEXT("AV.Sky.SnowExposureBias"), 0.9f,
	TEXT("Exposure compensation by day while standing on snow (stops): auto exposure alone renders snow grey."));
static TAutoConsoleVariable<float> CVarShadeFill(TEXT("AV.Sky.ShadeFill"), 0.12f,
	TEXT("Sky light added where Lumen rays hit something, as a fraction of the sky. Stands in for sunlight bounced off the ground:\n")
	TEXT("the voxel terrain has no surface cache, so Lumen sees it black and daytime shade had no bounce at all. Off in caves, 0 = off."));
static TAutoConsoleVariable<bool> CVarRainGrading(TEXT("AV.Sky.RainGrading"), true,
	TEXT("Darker exposure and fuller colour on rainy days (AV.Sky.OvercastExposureBias, WetExposureBias). 0 = as before: auto exposure alone, a quarter less colour."));
static TAutoConsoleVariable<float> CVarOvercastExposureBias(TEXT("AV.Sky.OvercastExposureBias"), -0.4f,
	TEXT("Exposure compensation by day under a closed cloud deck (stops): auto exposure alone makes a rainy day as bright as a sunny one."));
static TAutoConsoleVariable<float> CVarWetExposureBias(TEXT("AV.Sky.WetExposureBias"), -0.6f,
	TEXT("Exposure compensation by day on soaked ground (stops): auto exposure alone takes back what the rain darkens."));
static TAutoConsoleVariable<float> CVarShadowContrast(TEXT("AV.Sky.LocalExposureShadows"), 0.7f,
	TEXT("Local exposure by day: contrast kept between shade and its surroundings (1 = none, lower = lighter shade)."));
static TAutoConsoleVariable<float> CVarHighlightContrast(TEXT("AV.Sky.LocalExposureHighlights"), 0.85f,
	TEXT("Local exposure by day: contrast kept between bright areas and their surroundings (1 = none, lower = calmer clouds and sand)."));

namespace
{
	FVector ToF(const AV::DVec3& V) { return FVector(V.X, V.Y, V.Z); }

	/**
	 * Shadow-cache-friendly light direction. Virtual shadow maps cache rendered pages across frames,
	 * but a directional light whose direction changes at all invalidates its whole clipmap. The sun
	 * follows the planet's spin (0.008 deg/s on the home world's 12 h day), so turning it every frame
	 * re-rendered every shadow page every frame. Instead the light turns in steps of SunStepDeg.
	 *
	 * Each step redraws every page once (+10 ms on the test PC, a visible hitch), so steps must be rare: at 0.06 degrees
	 * one every 7 s. That moves a shadow's edge by an eighth of its own blur whatever the sun's height, see
	 * Solar::ShadowJumpPerBlur. (Earlier versions shrank the step under a low or high sun: a hitch every 1.3 to 2 s.)
	 * Under clock warp the steps come every frame.
	 * Returns true when the light was turned.
	 */
	bool StepLightDirection(UDirectionalLightComponent* L, const FVector& WantDir, FVector& InOutApplied)
	{
		const double StepDeg = FMath::Max(0.0f, CVarSunStep.GetValueOnGameThread());
		const FVector Want = WantDir.GetSafeNormal();
		if (Want.IsNearlyZero())
		{
			return false;
		}
		const FVector Current = L->GetComponentTransform().GetUnitAxis(EAxis::X); // where the light points now
		if (StepDeg > 0.0 && !InOutApplied.IsNearlyZero() && Current.Equals(InOutApplied, 1e-6))
		{
			const double Step = FMath::DegreesToRadians(StepDeg);
			const double Angle = FMath::Atan2(FVector::CrossProduct(Want, InOutApplied).Size(), FVector::DotProduct(Want, InOutApplied));
			if (Angle < Step)
			{
				return false;
			}
		}
		L->SetWorldRotation(Want.Rotation());
		InOutApplied = L->GetComponentTransform().GetUnitAxis(EAxis::X);
		return true;
	}

	bool CameraEngine(const UWorld* World, FVector& Out)
	{
		const APlayerController* PC = World ? World->GetFirstPlayerController() : nullptr;
		if (!PC || !PC->PlayerCameraManager)
		{
			return false;
		}
		Out = PC->PlayerCameraManager->GetCameraLocation();
		return true;
	}

	void SetBoolCVar(const TCHAR* Name, bool bValue)
	{
		if (IConsoleVariable* V = IConsoleManager::Get().FindConsoleVariable(Name))
		{
			V->Set(bValue ? 1 : 0, ECVF_SetByConsole);
		}
	}

	void SetFloatCVar(const TCHAR* Name, float Value)
	{
		if (IConsoleVariable* V = IConsoleManager::Get().FindConsoleVariable(Name))
		{
			V->Set(Value, ECVF_SetByConsole);
		}
	}

	FAutoConsoleCommandWithWorldAndArgs GSetTimeCmd(TEXT("AV.Sky.SetTime"),
		TEXT("AV.Sky.SetTime <hours>: advance the universal clock to that local solar time at the camera (e.g. 6.5, 12, 19.75)."),
		FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
		{
			if (UAVSkySubsystem* Sky = World ? World->GetSubsystem<UAVSkySubsystem>() : nullptr)
			{
				Sky->SetLocalTime(Args.Num() > 0 ? FCString::Atod(*Args[0]) : 12.0);
			}
			else
			{
				UE_LOG(LogAetherVoxel, Warning, TEXT("AVRender: AV.Sky.SetTime ignored: world %s has no sky subsystem (run it in the game viewport console)."),
					World ? *World->GetName() : TEXT("(none)"));
			}
		}));

	FAutoConsoleCommandWithWorldAndArgs GWarpCmd(TEXT("AV.Sky.Warp"),
		TEXT("AV.Sky.Warp <factor>: holds the universal clock warp (600 = a 12 h day in 72 s); 1 = back to the flight computer's."),
		FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
		{
			if (UAVUniversalClockSubsystem* Clock = UAVUniversalClockSubsystem::Get(World))
			{
				const double Warp = Args.Num() > 0 ? FCString::Atod(*Args[0]) : 1.0;
				Clock->ForceWarp(Warp == 1.0 ? -1.0 : Warp);
			}
		}));

	FAutoConsoleCommandWithWorldAndArgs GBenchCmd(TEXT("AV.Render.Benchmark"),
		TEXT("AV.Render.Benchmark [frames]: GPU A/B of clouds, stars and rain on the current view (keep the camera still)."),
		FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
		{
			if (UAVSkySubsystem* Sky = World ? World->GetSubsystem<UAVSkySubsystem>() : nullptr)
			{
				Sky->StartBenchmark(Args.Num() > 0 ? FCString::Atoi(*Args[0]) : 240);
			}
		}));
} // namespace

bool UAVSkySubsystem::DoesSupportWorldType(const EWorldType::Type WorldType) const
{
	return WorldType == EWorldType::Game || WorldType == EWorldType::PIE;
}

TStatId UAVSkySubsystem::GetStatId() const
{
	RETURN_QUICK_DECLARE_CYCLE_STAT(UAVSkySubsystem, STATGROUP_Tickables);
}

void UAVSkySubsystem::Initialize(FSubsystemCollectionBase& Collection)
{
	Super::Initialize(Collection);
	Collection.InitializeDependency<UAVFrameSubsystem>();
	Collection.InitializeDependency<UAVServiceRegistry>();
	Collection.InitializeDependency<UAVEventBus>();
	Collection.InitializeDependency<UAVDebugSubsystem>();
	Collection.InitializeDependency<UAVUniversalClockSubsystem>();
	Collection.InitializeDependency<UAVWeatherSubsystem>();
}

void UAVSkySubsystem::OnWorldBeginPlay(UWorld& InWorld)
{
	Super::OnWorldBeginPlay(InWorld);
	if (UAVEventBus* Bus = UAVEventBus::Get(this))
	{
		HandoffHandle = Bus->Subscribe<FAVFrameHandoffEvent>([this](const FAVFrameHandoffEvent&) { NextBindSeconds = 0.0; });
	}
	if (UAVDebugSubsystem* Debug = InWorld.GetSubsystem<UAVDebugSubsystem>())
	{
		OverlayHandle = Debug->OnCollectOverlayLines.AddUObject(this, &UAVSkySubsystem::CollectOverlay);
	}
}

void UAVSkySubsystem::Deinitialize()
{
	if (UAVEventBus* Bus = UAVEventBus::Get(this))
	{
		Bus->Unsubscribe(HandoffHandle);
	}
	if (UAVDebugSubsystem* Debug = GetWorld() ? GetWorld()->GetSubsystem<UAVDebugSubsystem>() : nullptr)
	{
		Debug->OnCollectOverlayLines.Remove(OverlayHandle);
	}
	Super::Deinitialize();
}

// --- Scene binding -----------------------------------------------------------------------------

void UAVSkySubsystem::BindScene()
{
	UWorld* World = GetWorld();
	if (!World)
	{
		return;
	}
	const UAVRenderSettings* Settings = GetDefault<UAVRenderSettings>();

	// Sun: the atmosphere sun light (index 0) the atmosphere subsystem flagged; the night light is ours.
	if (!Sun.IsValid())
	{
		for (TActorIterator<ADirectionalLight> It(World); It; ++It)
		{
			UDirectionalLightComponent* L = Cast<UDirectionalLightComponent>(It->GetLightComponent());
			if (L && L->GetAtmosphereSunLightIndex() == 0)
			{
				Sun = L;
				SunBaseIntensity = L->Intensity;
				AppliedCloudShadowExtentKm = -1.0f; // a new light: apply the reach again
				break;
			}
		}
	}
	if (UDirectionalLightComponent* L = Sun.Get())
	{
		if (L->Mobility != EComponentMobility::Movable)
		{
			L->SetMobility(EComponentMobility::Movable);
		}
		const bool bPerPixel = CVarPerPixelTransmittance.GetValueOnGameThread();
		if (!L->bCastCloudShadows || !L->bCastShadowsOnClouds || L->bCastShadowsOnAtmosphere != bAtmosphereMeshShadows
			|| L->CloudShadowOnAtmosphereStrength != (bAtmosphereCloudShadows ? 1.0f : 0.0f)
			|| L->bPerPixelAtmosphereTransmittance != bPerPixel)
		{
			L->bCastCloudShadows = true;
			L->bCastShadowsOnClouds = true;
			// Two switches: the bool is about opaque meshes only, clouds have their own strength.
			L->bCastShadowsOnAtmosphere = bAtmosphereMeshShadows;
			L->CloudShadowOnAtmosphereStrength = bAtmosphereCloudShadows ? 1.0f : 0.0f;
			L->bPerPixelAtmosphereTransmittance = bPerPixel;
			L->MarkRenderStateDirty();
		}
	}
	if (!NightLight.IsValid() && Sun.IsValid())
	{
		FActorSpawnParameters SP;
		SP.Name = TEXT("AV_NightLight");
		SP.ObjectFlags |= RF_Transient;
		if (ADirectionalLight* A = World->SpawnActor<ADirectionalLight>(ADirectionalLight::StaticClass(), FTransform::Identity, SP))
		{
			if (UDirectionalLightComponent* L = Cast<UDirectionalLightComponent>(A->GetLightComponent()))
			{
				L->SetMobility(EComponentMobility::Movable);
				L->SetAtmosphereSunLight(true);
				L->SetAtmosphereSunLightIndex(1);
				L->SetLightColor(FLinearColor(0.80f, 0.88f, 1.0f)); // moonlight reads blue to dark-adapted eyes
				L->SetLightSourceAngle(0.5f);
				L->SetIntensity(0.0f);
				L->SetVisibility(false);
				L->bCastShadowsOnClouds = true;
				L->bCastShadowsOnAtmosphere = true;
				L->MarkRenderStateDirty();
				NightLight = L;
			}
		}
	}

	if (!SkyLightActor.IsValid())
	{
		for (TActorIterator<ASkyLight> It(World); It; ++It)
		{
			SkyLightActor = *It;
			break;
		}
	}

	if (!Clouds.IsValid())
	{
		for (TActorIterator<AVolumetricCloud> It(World); It; ++It)
		{
			Clouds = It->FindComponentByClass<UVolumetricCloudComponent>();
			break;
		}
		if (!Clouds.IsValid())
		{
			FActorSpawnParameters SP;
			SP.Name = TEXT("AV_VolumetricCloud");
			SP.ObjectFlags |= RF_Transient;
			if (AVolumetricCloud* A = World->SpawnActor<AVolumetricCloud>(AVolumetricCloud::StaticClass(), FTransform::Identity, SP))
			{
				Clouds = A->FindComponentByClass<UVolumetricCloudComponent>();
			}
		}
	}
	if (UVolumetricCloudComponent* C = Clouds.Get())
	{
		if (!CloudMID)
		{
			if (UMaterialInterface* M = Settings->CloudMaterial.LoadSynchronous())
			{
				CloudMID = UMaterialInstanceDynamic::Create(M, this);
				BoundWeatherTexture = nullptr;
			}
		}
		if (CloudMID && MaterialAppliedTo.Get() != C)
		{
			C->SetMaterial(CloudMID);
			MaterialAppliedTo = C;
			AppliedQuality = -1;
			CloudBottomKm = CloudHeightKm = -1.0;
		}
	}

	if (!Parameters)
	{
		Parameters = Settings->SkyParameters.LoadSynchronous();
	}

	// Stars: an after-tonemapping post-process material on its own unbound volume. A translucent
	// dome showed through trees at night on Kanpeki and smeared under TSR during warp; a
	// post-process pass sees the final scene depth (sky pixels only) and runs after upscaling.
	if (!StarVolume)
	{
		if (UMaterialInterface* StarMat = Settings->StarMaterial.LoadSynchronous())
		{
			FActorSpawnParameters SP;
			SP.Name = TEXT("AV_StarsPostProcess");
			SP.ObjectFlags |= RF_Transient;
			StarVolume = World->SpawnActor<APostProcessVolume>(APostProcessVolume::StaticClass(), FTransform::Identity, SP);
			if (StarVolume)
			{
				StarVolume->bUnbound = true;
				StarVolume->Priority = -9.0f;
				StarVolume->BlendWeight = 1.0f;
				StarVolume->Settings.WeightedBlendables.Array.Add(FWeightedBlendable(1.0f, StarMat));
			}
		}
	}

	// Night fill: starlight and airglow, a dim non-atmosphere light from the zenith, so moonless
	// nights are dark but readable (Kanpeki: the moon was below the horizon all night, ground black).
	if (!NightFill.IsValid())
	{
		FActorSpawnParameters SP;
		SP.Name = TEXT("AV_NightFill");
		SP.ObjectFlags |= RF_Transient;
		if (ADirectionalLight* A = World->SpawnActor<ADirectionalLight>(ADirectionalLight::StaticClass(), FTransform::Identity, SP))
		{
			if (UDirectionalLightComponent* L = Cast<UDirectionalLightComponent>(A->GetLightComponent()))
			{
				L->SetMobility(EComponentMobility::Movable);
				L->SetAtmosphereSunLight(false);
				L->SetAtmosphereSunLightIndex(2); // never picked as the sun (index 0) or night light (1)
				L->SetCastShadows(false);
				L->SetLightColor(FLinearColor(0.55f, 0.65f, 1.0f));
				L->SetLightSourceAngle(60.0f); // broad, soft: reads as sky light rather than a sun
				L->SetIntensity(0.0f);
				L->SetVisibility(false);
				NightFill = L;
			}
		}
	}

	if (!PostVolume && CVarExposure.GetValueOnGameThread())
	{
		FActorSpawnParameters SP;
		SP.Name = TEXT("AV_SkyPostProcess");
		SP.ObjectFlags |= RF_Transient;
		PostVolume = World->SpawnActor<APostProcessVolume>(APostProcessVolume::StaticClass(), FTransform::Identity, SP);
		if (PostVolume)
		{
			PostVolume->bUnbound = true;
			PostVolume->Priority = -10.0f; // level-authored volumes win where they override
			PostVolume->BlendWeight = 1.0f;
		}
	}

	if (!bWarnedMaterials && (!CloudMID || !Parameters || !StarVolume))
	{
		bWarnedMaterials = true;
		UE_LOG(LogAetherVoxel, Warning, TEXT("AVRender: sky assets missing (clouds %s, MPC %s, stars %s). Run Tools/Editor/av_setup_sky.py."),
			CloudMID ? TEXT("ok") : TEXT("missing"), Parameters ? TEXT("ok") : TEXT("missing"), StarVolume ? TEXT("ok") : TEXT("missing"));
	}
}

// --- Tick --------------------------------------------------------------------------------------

void UAVSkySubsystem::Tick(float DeltaTime)
{
	Super::Tick(DeltaTime);
	AV_SCOPE_CYCLE(STAT_AV_SkyUpdate, AetherVoxel_SkyUpdate);
	TickBenchmark(DeltaTime);
	UWorld* World = GetWorld();
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	FVector Cam;
	if (!World || !Frames || !CVarSkyEnable.GetValueOnGameThread() || !CameraEngine(World, Cam))
	{
		return;
	}
	const double Now = FPlatformTime::Seconds();
	if (Now >= NextBindSeconds)
	{
		BindScene();
		NextBindSeconds = Now + 5.0;
	}

	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	const IAVPlanetSurface* Surface = Registry ? Registry->Get<IAVPlanetSurface>(Frames->GetActiveFrameId()) : nullptr;
	double SeaR = 0.0;
	const double BottomR = Surface ? (Surface->GetSeaLevelRadius(SeaR) ? SeaR : Surface->GetMeanRadius()) : 0.0;
	const double Alt = Frames->EngineToFrameLocal(Cam).Length() - BottomR;

	if (bHaveLastCam && FVector::DistSquared(Cam, LastCam) > FMath::Square(FMath::Max(20000.0, 3000.0 * DeltaTime * 100.0)))
	{
		MotionBlurHoldSeconds = 0.5f; // moved > 200 m in a frame (or > 3 km/s): a cut, not motion
	}
	MotionBlurHoldSeconds = FMath::Max(0.0f, MotionBlurHoldSeconds - DeltaTime);
	LastCam = Cam;
	bHaveLastCam = true;

	double Daylight = 1.0;
	UpdateSunAndNight(Cam, Daylight);
	UpdateClouds(Cam, Alt, BottomR);
	UpdateStars(Cam, Daylight);
	UpdateSkyLight(Cam);
	UpdatePostProcess(Daylight);
	LastDaylight = float(Daylight);
	UpdateParameters(Cam, BottomR);
}

void UAVSkySubsystem::UpdateSunAndNight(const FVector& CamEngine, double& OutDaylight)
{
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const UAVWeatherSubsystem* Weather = GetWorld()->GetSubsystem<UAVWeatherSubsystem>();
	const AV::FrameState& State = Frames->GetActiveFrameState();
	const AV::DVec3 P = Frames->EngineToFrameLocal(CamEngine);
	const AV::DVec3 SunDir = AV::Solar::StarDirectionLocal(State, P);
	const double Elev = AV::Solar::Elevation(P, SunDir);
	SunElevationDeg = float(FMath::RadiansToDegrees(Elev));
	LocalHours = float(AV::Solar::LocalSolarHours(P, SunDir));
	const bool bAir = Weather && Weather->HasAtmosphere();
	// Two factors. Daylight (exposure, stars, night light) fades from +4 to -10 degrees. The sun
	// light itself stays on until -14 degrees on worlds with air: the atmosphere keeps scattering
	// it into the twilight sky (the Kanpeki build went straight from sunset to black), while
	// per-pixel transmittance and terrain shadows keep it off the ground once it has set.
	// Airless: the disc drops behind a sharp horizon.
	const bool bPerPixel = CVarPerPixelTransmittance.GetValueOnGameThread();
	OutDaylight = bAir ? AV::Solar::DaylightFactor(Elev, 4.0, 10.0) : AV::Solar::DaylightFactor(Elev, 0.3, 0.3);
	const double SunFactor = !bAir ? OutDaylight : (bPerPixel ? AV::Solar::DaylightFactor(Elev, 0.5, 14.0) : AV::Solar::DaylightFactor(Elev, 3.0, 4.0));
	SunLightFactor = float(SunFactor);

	if (UDirectionalLightComponent* L = Sun.Get())
	{
		if (SunBaseIntensity < 0.0f)
		{
			SunBaseIntensity = L->Intensity;
		}
		StepLightDirection(L, -ToF(SunDir), AppliedSunDir);
		const float I = SunBaseIntensity * float(SunFactor);
		if (!FMath::IsNearlyEqual(L->Intensity, I, FMath::Max(0.001f, 0.005f * SunBaseIntensity)))
		{
			L->SetIntensity(I);
		}
		const bool bVisible = SunFactor > 0.001;
		if (L->IsVisible() != bVisible)
		{
			L->SetVisibility(bVisible);
		}
	}

	// Night light: the brightest listed body by phase / distance^2.
	UDirectionalLightComponent* N = NightLight.Get();
	if (!N)
	{
		return;
	}
	const AV::DVec3 PSystem = State.ToParent({P, AV::DVec3{}}).Position;
	double Best = 0.0, BestPhase = 0.0;
	AV::DVec3 BestDir;
	NightBody = NAME_None;
	for (const FName& Body : GetDefault<UAVRenderSettings>()->NightLightBodies)
	{
		AV::FrameState B;
		if (Body == Frames->GetActiveFrameId() || !Frames->GetFrameState(Body, B))
		{
			continue;
		}
		const AV::DVec3 ToObs = PSystem - B.Origin;
		const double D2 = ToObs.LengthSquared();
		if (D2 <= 1.0)
		{
			continue;
		}
		const double Phase = AV::Solar::IlluminatedFraction(-B.Origin, ToObs);
		const double Score = Phase / D2;
		if (Score > Best)
		{
			Best = Score;
			BestPhase = Phase;
			BestDir = AV::Solar::BodyDirectionLocal(State, P, B);
			NightBody = Body;
		}
	}
	NightPhase = float(BestPhase);
	NightElevationDeg = NightBody.IsNone() ? -90.0f : float(FMath::RadiansToDegrees(AV::Solar::Elevation(P, BestDir)));
	const double MoonUp = NightBody.IsNone() ? 0.0 : AV::Solar::DaylightFactor(AV::Solar::Elevation(P, BestDir), 2.0, 2.0);
	const float NI = SunBaseIntensity * CVarNightLight.GetValueOnGameThread() * float(BestPhase * MoonUp * (1.0 - OutDaylight));
	const bool bNightVisible = NI > 1e-4f;
	if (bNightVisible)
	{
		// Stepped only while it casts (at night); a shadowless night light can follow every frame.
		if (N->CastShadows)
		{
			StepLightDirection(N, -ToF(BestDir), AppliedNightDir);
		}
		else
		{
			N->SetWorldRotation((-ToF(BestDir)).Rotation());
			AppliedNightDir = FVector::ZeroVector;
		}
		if (!FMath::IsNearlyEqual(N->Intensity, NI, FMath::Max(1e-4f, 0.01f * NI)))
		{
			N->SetIntensity(NI);
		}
	}
	if (N->IsVisible() != bNightVisible)
	{
		N->SetVisibility(bNightVisible);
	}
	// Night fill: tops up whatever the moon does not provide, from the zenith at the camera.
	if (UDirectionalLightComponent* F = NightFill.Get())
	{
		const float MoonShare = FMath::Clamp(NI / FMath::Max(1e-6f, SunBaseIntensity * CVarNightLight.GetValueOnGameThread()), 0.0f, 1.0f);
		const float FI = SunBaseIntensity * CVarNightFill.GetValueOnGameThread() * float(1.0 - OutDaylight) * (1.0f - 0.7f * MoonShare);
		const bool bFill = FI > 1e-5f;
		if (bFill)
		{
			F->SetWorldRotation((-ToF(P.Normalized())).Rotation());
			if (!FMath::IsNearlyEqual(F->Intensity, FI, FMath::Max(1e-5f, 0.01f * FI)))
			{
				F->SetIntensity(FI);
			}
		}
		if (F->IsVisible() != bFill)
		{
			F->SetVisibility(bFill);
		}
	}

	// One shadow-casting directional light at a time: the night light casts only when the sun is off.
	const bool bNightShadows = CVarNightShadows.GetValueOnGameThread() && SunFactor <= 0.001;
	if (N->CastShadows != bNightShadows)
	{
		N->SetCastShadows(bNightShadows);
	}

	// Forward shading, translucency, water and volumetric fog use a single directional light; UE warns
	// that lights are competing when two visible lights share the highest ForwardShadingPriority.
	// The brightest visible light gets priority 1 and the rest 0. Changing a priority recreates the
	// light's render proxy, so the leader only changes when another light is 1.5x brighter
	// (hysteresis): flipping every frame at dusk under warp is a suspect for Kanpeki's black frame.
	UDirectionalLightComponent* Lights[3] = {Sun.Get(), N, NightFill.Get()};
	auto Weight = [](const UDirectionalLightComponent* L) { return L && L->IsVisible() ? L->Intensity : -1.0f; };
	UDirectionalLightComponent* Leader = ForwardLeader.Get();
	for (UDirectionalLightComponent* L : Lights)
	{
		if (L && (!Leader || Weight(Leader) < 0.0f || Weight(L) > 1.5f * Weight(Leader)))
		{
			Leader = L;
		}
	}
	ForwardLeader = Leader;
	for (UDirectionalLightComponent* L : Lights)
	{
		const int32 Priority = L == Leader ? 1 : 0;
		if (L && L->ForwardShadingPriority != Priority)
		{
			L->ForwardShadingPriority = Priority;
			L->MarkRenderStateDirty();
		}
	}
}

void UAVSkySubsystem::UpdateClouds(const FVector& CamEngine, double AltitudeM, double BottomRadiusM)
{
	UVolumetricCloudComponent* C = Clouds.Get();
	const UAVWeatherSubsystem* Weather = GetWorld()->GetSubsystem<UAVWeatherSubsystem>();
	if (!C)
	{
		return;
	}
	const int32 Q = FMath::Clamp(CVarCloudQuality.GetValueOnGameThread(), 0, 3);
	const bool bOn = CVarCloudsEnable.GetValueOnGameThread() && Q > 0 && Weather && Weather->HasAtmosphere() && CloudMID
		&& Weather->GetWeatherTexture() && BottomRadiusM > 0.0;
	if (C->IsVisible() != bOn)
	{
		C->SetVisibility(bOn);
	}
	CloudQuality = bOn ? float(Q) : 0.0f;
	if (!bOn)
	{
		return;
	}
	const FAVAtmosphereInfo& Info = Weather->GetAtmosphereInfo();
	const double BottomKm = FMath::Max(0.0, Info.CloudBase) / 1000.0;
	const double HeightKm = FMath::Max(500.0, Info.CloudThickness) / 1000.0;
	// Rain shafts hang below the cloud base, outside the cloud layer: when the world can rain, the
	// traced layer reaches down to sea level and the material draws shafts under raining cells
	// (the cloud base itself stays CloudBase, passed through MPC_AVSky).
	// Only while such a cell is in reach: the extra kilometre or more of empty air under the base
	// takes samples (and march distance) from the clouds.
	const double Now = FPlatformTime::Seconds();
	if (Now >= NextShaftCheckSeconds)
	{
		NextShaftCheckSeconds = Now + 2.0;
		if (Weather->HasRainShaftsWithin(bAppliedShafts ? 110000.0 : 90000.0))
		{
			ShaftsWantedUntil = Now + 20.0;
		}
	}
	// Rain or snow falls on the camera from a closed deck: the storm's own curtains are lost in it, and the deck
	// is even and close. So leave out the empty air below it and take fewer samples: in heavy snowfall the clouds
	// cost 5.1 ms, against 1.8 without (Kanpeki, 4ab3a10). Each state holds a while, so showers don't flip it.
	const FAVLocalWeather& Here = Weather->GetLocal();
	const bool bDeckOver = CVarUnderRain.GetValueOnGameThread() && AltitudeM < Info.CloudBase
		&& Here.Cell.Precipitation > (bUnderRain ? 0.25 : 0.45) && Here.Cell.Coverage > (bUnderRain ? 0.75 : 0.85);
	if (bDeckOver != bUnderRain && Now >= UnderRainHoldUntil)
	{
		bUnderRain = bDeckOver;
		UnderRainHoldUntil = Now + 10.0;
	}
	const bool bShafts = !bUnderRain && CVarRainShafts.GetValueOnGameThread() && Info.Precipitation > 0.0 && BottomKm > 0.2 && Now < ShaftsWantedUntil;
	// Disaster volumes (eruption columns, cryo plumes, haboob walls) are raymarched in this layer
	// too: while one is live the traced layer reaches the ground and up past its top. The top is
	// stepped in 2 km so a rising column does not re-dirty the component every frame.
	double HazardTopM = 0.0;
	if (const UAVHazardSubsystem* Hazards = GetWorld()->GetSubsystem<UAVHazardSubsystem>())
	{
		Hazards->GetCloudVolumes(HazardTopM);
	}
	const double HazardTopKm = HazardTopM > 0.0 ? 2.0 * FMath::CeilToDouble((HazardTopM / 1000.0 + 1.0) / 2.0) : 0.0;
	const bool bLow = bShafts || HazardTopKm > 0.0;
	// The engine counts cloud altitudes from the atmosphere's ground, which lies a little under the sea.
	const UAVAtmosphereSubsystem* Ground = GetWorld()->GetSubsystem<UAVAtmosphereSubsystem>();
	const double GroundKm = Ground ? Ground->GetBelowSeaKm() : 0.0;
	if (GroundKm != AppliedGroundKm || !FMath::IsNearlyEqual(BottomKm, CloudBottomKm, 1e-3) || !FMath::IsNearlyEqual(HeightKm, CloudHeightKm, 1e-3) || bShafts != bAppliedShafts
		|| HazardTopKm != AppliedHazardTopKm)
	{
		AppliedGroundKm = GroundKm;
		CloudBottomKm = BottomKm;
		CloudHeightKm = HeightKm;
		bAppliedShafts = bShafts;
		AppliedHazardTopKm = HazardTopKm;
		C->SetLayerBottomAltitude(float(GroundKm + (bLow ? 0.0 : BottomKm)));
		C->SetLayerHeight(float(bLow ? FMath::Max(BottomKm + HeightKm, HazardTopKm) : HeightKm));
		C->SetbUsePerSampleAtmosphericLightTransmittance(true);
		C->SetSkyLightCloudBottomOcclusion(0.35f); // 0.6 made partly cloudy days dim
		C->SetStopTracingTransmittanceThreshold(0.005f);
	}
	// Quality: sample counts and how far rays march inside the layer.
	static const float ViewScale[4] = {0.0f, 0.75f, 2.0f, 6.0f}; // 6 = the engine's cap of 768; 3 left grain in cloud undersides at sea
	static const float ShadowScale[4] = {0.0f, 0.5f, 0.75f, 1.0f};
	static const float ReflectScale[4] = {0.0f, 0.25f, 0.5f, 1.0f};
	static const float MarchKm[4] = {0.0f, 40.0f, 50.0f, 80.0f};
	// Above the layer (flying high, orbit) grazing rays cross 100+ km of cloud at the limb: march
	// a shorter distance with more samples (the deck is opaque within a few km anyway), which
	// removes the step streaks seen from orbit. Terrain is cheap from up there.
	const double LayerTopM = (BottomKm + HeightKm) * 1000.0;
	const bool bAbove = AltitudeM > LayerTopM + 2000.0;
	const int32 Key = Q * 2 + (bAbove ? 1 : 0);
	const float SampleScale = FMath::Clamp(CVarCloudSampleScale.GetValueOnGameThread(), 0.1f, 4.0f) * (bUnderRain ? 0.6f : 1.0f);
	if (AppliedQuality != Key || AppliedSampleScale != SampleScale)
	{
		AppliedQuality = Key;
		AppliedSampleScale = SampleScale;
		static const float AboveScale[4] = {0.0f, 1.125f, 3.0f, 4.5f};
		C->SetViewSampleCountScale((bAbove ? AboveScale[Q] : ViewScale[Q]) * SampleScale);
		C->SetShadowViewSampleCountScale(ShadowScale[Q]);
		C->SetReflectionViewSampleCountScale(ReflectScale[Q]);
		C->SetShadowReflectionViewSampleCountScale(ReflectScale[Q] * 0.5f);
		C->SetTracingMaxDistance(bAbove ? 30.0f : MarchKm[Q]);
	}
	// From altitude the layer is seen across the whole visible disc: start tracing up to the horizon.
	const double H = FMath::Max(0.0, AltitudeM - LayerTopM);
	const double HorizonKm = FMath::Sqrt(H * H + 2.0 * BottomRadiusM * H) / 1000.0;
	const float StartMax = float(FMath::Clamp(HorizonKm + 200.0, 350.0, 4000.0));
	if (!FMath::IsNearlyEqual(AppliedStartMaxKm, StartMax, 25.0f))
	{
		AppliedStartMaxKm = StartMax;
		C->SetTracingStartMaxDistance(StartMax);
	}
	UpdateCloudShadowReach(AltitudeM, LayerTopM, BottomRadiusM);
	if (UTexture2D* Tex = Weather->GetWeatherTexture())
	{
		if (BoundWeatherTexture != Tex)
		{
			CloudMID->SetTextureParameterValue(TEXT("WeatherMap"), Tex);
			BoundWeatherTexture = Tex;
		}
	}
	// Gas giant: tint the deck from the shared cloud-top map (same belts and storms as from orbit).
	GasLookAmount = 0.0f;
	if (UAVGasGiantLookSubsystem* Looks = UAVGasGiantLookSubsystem::Get(this))
	{
		const FName Body = UAVFrameSubsystem::Get(this)->GetActiveFrameId();
		const AV::GasGiant::Look* Look = Looks->GetLook(Body);
		UTexture2D* Map = Look ? Looks->GetMap(Body) : nullptr;
		if (Map)
		{
			if (BoundGasMap != Map)
			{
				CloudMID->SetTextureParameterValue(TEXT("GasMap"), Map);
				BoundGasMap = Map;
			}
			double ZoneMax = 0.05;
			for (const AV::GasGiant::Rgb& Z : Look->Zone)
			{
				ZoneMax = FMath::Max(ZoneMax, Z.Max());
			}
			GasLookAmount = CVarGasDeckTint.GetValueOnGameThread();
			GasZoneInv = float(1.0 / ZoneMax);
		}
	}
	(void)CamEngine;
}

void UAVSkySubsystem::UpdateCloudShadowReach(double AltitudeM, double LayerTopM, double BottomRadiusM)
{
	UDirectionalLightComponent* L = Sun.Get();
	if (!L)
	{
		return;
	}
	// The cloud shadow map is a square of CloudShadowExtent around the camera, seen along the
	// sun. On the ground it suits flight under or near the clouds. From orbit the visible disc
	// reaches the horizon (1,200 km at 150 km on a 500 km planet), so the map grows to cover it:
	// past its edge the ground lost its cloud shadows along a straight line. Its texels grow with
	// it (2,048 px over 1,500 km: ~0.7 km), still finer than a cloud from up there.
	const double Horizon = FMath::Sqrt(FMath::Max(0.0, AltitudeM) * (FMath::Max(0.0, AltitudeM) + 2.0 * BottomRadiusM)) / 1000.0;
	const float ExtentKm = float(FMath::Clamp(Horizon + 50.0, 150.0, FMath::Max(150.0, double(CVarCloudShadowMaxKm.GetValueOnGameThread()))));
	// Seen from far above, shadows on the atmosphere become streaks and fins through the whole
	// disc (light shafts are a view from under the clouds). Off well above the tops.
	const float AirAboveKm = CVarCloudAirShadowsAboveKm.GetValueOnGameThread();
	const bool bMeshAir = AirAboveKm < 0.0f || AltitudeM < LayerTopM + double(AirAboveKm) * 1000.0;
	const bool bCloudAir = bMeshAir && CVarCloudAirShadows.GetValueOnGameThread();
	// Changing either re-creates the light's render state (and its cached shadow pages): only in
	// 20% extent steps, so a climb to orbit does it a dozen times, not every frame.
	const bool bExtentStep = AppliedCloudShadowExtentKm < 0.0f || ExtentKm > AppliedCloudShadowExtentKm * 1.2f || ExtentKm < AppliedCloudShadowExtentKm / 1.2f;
	if (!bExtentStep && bMeshAir == bAtmosphereMeshShadows && bCloudAir == bAtmosphereCloudShadows)
	{
		return;
	}
	if (bExtentStep)
	{
		AppliedCloudShadowExtentKm = ExtentKm;
		L->CloudShadowExtent = ExtentKm;
	}
	bAtmosphereMeshShadows = bMeshAir;
	bAtmosphereCloudShadows = bCloudAir;
	L->bCastShadowsOnAtmosphere = bMeshAir;
	L->CloudShadowOnAtmosphereStrength = bCloudAir ? 1.0f : 0.0f;
	L->MarkRenderStateDirty();
}

void UAVSkySubsystem::UpdateStars(const FVector& CamEngine, double Daylight)
{
	if (!StarVolume)
	{
		return;
	}
	const UAVWeatherSubsystem* Weather = GetWorld()->GetSubsystem<UAVWeatherSubsystem>();
	const bool bAir = Weather && Weather->HasAtmosphere();
	const float Vis = CVarStars.GetValueOnGameThread() ? float(bAir ? FMath::Square(1.0 - Daylight) : 1.0) : 0.0f;
	const bool bShow = Vis > 0.002f; // the pass costs nothing by day
	if (bool(StarVolume->bEnabled) != bShow)
	{
		StarVolume->bEnabled = bShow;
	}
	(void)CamEngine;
}

void UAVSkySubsystem::UpdateSkyLight(const FVector& CamEngine)
{
	// The real-time capture is taken at the sky light actor: keep it with the camera.
	if (AActor* A = SkyLightActor.Get())
	{
		if (FVector::DistSquared(A->GetActorLocation(), CamEngine) > FMath::Square(1000.0))
		{
			A->SetActorLocation(CamEngine);
		}
	}
}

bool UAVSkySubsystem::ControlsExposure() const
{
	return PostVolume && PostVolume->bEnabled;
}

float UAVSkySubsystem::GetExposureBias() const
{
	return PostVolume ? PostVolume->Settings.AutoExposureBias : 0.0f;
}

void UAVSkySubsystem::UpdatePostProcess(double Daylight)
{
	if (!PostVolume)
	{
		return;
	}
	PostVolume->bEnabled = CVarExposure.GetValueOnGameThread();
	if (!PostVolume->bEnabled)
	{
		return;
	}
	const UAVWeatherSubsystem* Weather = GetWorld()->GetSubsystem<UAVWeatherSubsystem>();
	const float Cover = Weather ? float(Weather->GetLocal().Cell.Coverage) : 0.0f;
	const float Wet = Weather ? FMath::Max(Weather->GetLocal().Rain, Weather->GetLocal().Snow) : 0.0f;
	const float Overcast = FMath::Clamp((Cover - 0.6f) / 0.4f, 0.0f, 1.0f) * float(Daylight);
	FPostProcessSettings& S = PostVolume->Settings;
	// The limits are EV100 only with the project's extended luminance range. Without it, as here, they are luminances: -10 was
	// no number at all (the log of a negative one), and 18 was EV 4.2, which stays.
	static const IConsoleVariable* Extended = IConsoleManager::Get().FindConsoleVariable(TEXT("r.DefaultFeature.AutoExposure.ExtendDefaultLuminanceRange"));
	const bool bEV = Extended && Extended->GetInt() != 0;
	// -10: moonlit nights can adapt (-4 left them black), and so can eyes in a cave.
	const float LowestEV = FMath::Lerp(-10.0f, FMath::Clamp(CVarShadeFloor.GetValueOnGameThread(), -10.0f, 4.0f), float(Daylight) * ShadeOpenness);
	S.bOverride_AutoExposureMinBrightness = true;
	S.AutoExposureMinBrightness = bEV ? LowestEV : FMath::Pow(2.0f, LowestEV);
	S.bOverride_AutoExposureMaxBrightness = true;
	S.AutoExposureMaxBrightness = 18.0f;
	S.bOverride_AutoExposureSpeedUp = true;
	S.AutoExposureSpeedUp = 2.0f;
	S.bOverride_AutoExposureSpeedDown = true;
	S.AutoExposureSpeedDown = 1.0f;
	S.bOverride_AutoExposureBias = true;
	// A meter turns a view full of snow mid-grey, so open up over deep snow, as a photographer does.
	// Low over the ground only: from the air the snow is one part of the view.
	const double Now = FPlatformTime::Seconds();
	if (Now >= NextSnowCheckSeconds)
	{
		NextSnowCheckSeconds = Now + 0.5;
		const UAVSurfaceTrailSubsystem* Trails = GetWorld()->GetSubsystem<UAVSurfaceTrailSubsystem>();
		const float Depth = Trails && Weather && Weather->GetLocal().HeightAboveGroundM < 200.0f ? Trails->QueryGround(LastCam).SnowDepthM : 0.0f;
		SnowUnderfoot = FMath::Clamp(Depth / 0.15f, 0.0f, 1.0f);
	}
	SnowExposure += (SnowUnderfoot * ShadeOpenness - SnowExposure) * FMath::Clamp(GetWorld()->GetDeltaSeconds(), 0.0f, 1.0f);
	// The ground is wet through at a quarter of the scale (TERRAIN_WEATHER_HLSL). Low over it only, as for snow.
	const float Soaked = Weather && Weather->GetLocal().HeightAboveGroundM < 200.0f ? FMath::Clamp(Weather->GetLocal().Wetness * 4.0f, 0.0f, 1.0f) * (1.0f - SnowExposure) : 0.0f;
	WetExposure += (Soaked * ShadeOpenness - WetExposure) * FMath::Clamp(GetWorld()->GetDeltaSeconds(), 0.0f, 1.0f);
	const bool bRainGrading = CVarRainGrading.GetValueOnGameThread();
	const float RainBias = CVarWetExposureBias.GetValueOnGameThread() * WetExposure + CVarOvercastExposureBias.GetValueOnGameThread() * Overcast * (1.0f - SnowExposure);
	const float DayBias = CVarSnowExposureBias.GetValueOnGameThread() * SnowExposure + (bRainGrading ? RainBias : 0.0f);
	S.AutoExposureBias = FMath::Lerp(CVarNightExposureBias.GetValueOnGameThread(), DayBias, float(Daylight));
	// Daytime shade: eased back to the plain image at night (which must stay dark) and in caves.
	// The camera going under cover is a switch, so follow it over about a second.
	const float Open = Weather && Weather->GetLocal().bUnderCover ? 0.0f : 1.0f;
	ShadeOpenness += (Open - ShadeOpenness) * FMath::Clamp(GetWorld()->GetDeltaSeconds() * 2.0f, 0.0f, 1.0f);
	S.bOverride_LumenSkylightLeaking = true;
	S.LumenSkylightLeaking = FMath::Clamp(CVarShadeFill.GetValueOnGameThread(), 0.0f, 1.0f) * float(Daylight) * ShadeOpenness;
	S.bOverride_LocalExposureShadowContrastScale = true;
	S.LocalExposureShadowContrastScale = FMath::Lerp(1.0f, FMath::Clamp(CVarShadowContrast.GetValueOnGameThread(), 0.0f, 1.0f), float(Daylight));
	S.bOverride_LocalExposureHighlightContrastScale = true;
	S.LocalExposureHighlightContrastScale = FMath::Lerp(1.0f, FMath::Clamp(CVarHighlightContrast.GetValueOnGameThread(), 0.0f, 1.0f), float(Daylight));
	{
		const float Flare = CVarLensFlare.GetValueOnGameThread();
		S.bOverride_LensFlareIntensity = Flare >= 0.0f;
		S.LensFlareIntensity = FMath::Max(Flare, 0.0f);
	}
	S.bOverride_ColorSaturation = true;
	S.ColorSaturation = FVector4(1.0, 1.0, 1.0, bRainGrading ? 1.0 - 0.08 * Overcast - 0.03 * Wet : 1.0 - 0.18 * Overcast - 0.07 * Wet);
	S.bOverride_WhiteTemp = true;
	// Full from 8 degrees of sun down, none from 25 up, and none at night.
	const float LowSun = float(Daylight) * (1.0f - FMath::SmoothStep(8.0f, 25.0f, SunElevationDeg));
	S.WhiteTemp = 6500.0f + 600.0f * Overcast + FMath::Clamp(CVarShadeWarmth.GetValueOnGameThread(), 0.0f, 6000.0f) * LowSun * (1.0f - Overcast);
	// Motion blur off for a moment after camera jumps (teleports, rebases, respawns) and while the
	// clock is warped: the sky moves without velocity there and streaked radially.
	const UAVUniversalClockSubsystem* Clock = UAVUniversalClockSubsystem::Get(this);
	const bool bNoBlur = MotionBlurHoldSeconds > 0.0f || (Clock && Clock->GetWarp() > 20.0);
	S.bOverride_MotionBlurAmount = bNoBlur;
	S.MotionBlurAmount = 0.0f;
}

void UAVSkySubsystem::UpdateParameters(const FVector& CamEngine, double BottomRadiusM)
{
	UWorld* World = GetWorld();
	UMaterialParameterCollectionInstance* I = Parameters ? World->GetParameterCollectionInstance(Parameters) : nullptr;
	if (!I)
	{
		return;
	}
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const UAVWeatherSubsystem* Weather = World->GetSubsystem<UAVWeatherSubsystem>();
	const AV::FrameState& State = Frames->GetActiveFrameState();
	const FVector Centre = Frames->FrameLocalToEngine(AV::DVec3{0.0, 0.0, 0.0});
	const AV::DVec3 P = Frames->EngineToFrameLocal(CamEngine);
	const AV::DVec3 SunDir = AV::Solar::StarDirectionLocal(State, P);
	const FAVLocalWeather* L = Weather ? &Weather->GetLocal() : nullptr;
	const FAVAtmosphereInfo Info = Weather ? Weather->GetAtmosphereInfo() : FAVAtmosphereInfo();
	const bool bAir = Weather && Weather->HasAtmosphere();

	// Engine positions stay within tens of km of the origin (rebasing), so float is enough here.
	I->SetVectorParameterValue(TEXT("PlanetCentre"), FLinearColor(float(Centre.X), float(Centre.Y), float(Centre.Z), float(BottomRadiusM * AV::MetresToUU)));
	I->SetVectorParameterValue(TEXT("CloudLayer"), FLinearColor(float(FMath::Max(0.0, CloudBottomKm) * 1000.0), float(FMath::Max(0.0, CloudHeightKm) * 1000.0),
		CVarCloudCover.GetValueOnGameThread(), CVarCloudExtinction.GetValueOnGameThread()));
	const FVector Wind = Weather ? Weather->GetCloudWindOffset() : FVector::ZeroVector;
	I->SetVectorParameterValue(TEXT("CloudWind"), FLinearColor(float(Wind.X), float(Wind.Y), float(Wind.Z), 0.0f));
	// Surface wind at the camera for foliage sway (engine axes, m/s; w = gustiness).
	const FVector SurfaceWind = L ? L->WindEngine / AV::MetresToUU : FVector::ZeroVector;
	const float Gust = L ? float(FMath::Clamp(0.15 + L->Cell.Storm * 0.7 + L->Cell.Dust * 0.5, 0.0, 1.0)) : 0.0f;
	I->SetVectorParameterValue(TEXT("Wind"), FLinearColor(float(SurfaceWind.X), float(SurfaceWind.Y), float(SurfaceWind.Z), Gust));
	I->SetVectorParameterValue(TEXT("CloudTint"), Info.CloudTint);
	// w: inside a gas giant's decks the deep haze is the medium near the camera (AVAtmosphereSubsystem).
	const UAVAtmosphereSubsystem* DeepAtmo = GetWorld()->GetSubsystem<UAVAtmosphereSubsystem>();
	I->SetVectorParameterValue(TEXT("GasLook"), FLinearColor(GasLookAmount, GasZoneInv, CVarGasDeckSaturation.GetValueOnGameThread(),
		DeepAtmo ? DeepAtmo->GetDeepHazeBlend() : 0.0f));
	// Columns of the frame-local -> System rotation, so stars stay fixed while the planet turns.
	const AV::DVec3 CX = State.DirectionToParent({1, 0, 0}), CY = State.DirectionToParent({0, 1, 0}), CZ = State.DirectionToParent({0, 0, 1});
	I->SetVectorParameterValue(TEXT("FrameToSystemX"), FLinearColor(float(CX.X), float(CX.Y), float(CX.Z), 0.0f));
	I->SetVectorParameterValue(TEXT("FrameToSystemY"), FLinearColor(float(CY.X), float(CY.Y), float(CY.Z), 0.0f));
	I->SetVectorParameterValue(TEXT("FrameToSystemZ"), FLinearColor(float(CZ.X), float(CZ.Y), float(CZ.Z), 0.0f));
	const double Daylight = bAir ? AV::Solar::DaylightFactor(AV::Solar::Elevation(P, SunDir), 4.0, 10.0) : 1.0;
	I->SetVectorParameterValue(TEXT("SunDirection"), FLinearColor(float(SunDir.X), float(SunDir.Y), float(SunDir.Z), float(Daylight)));
	// No stars inside a gas giant's deep haze (its fog does not reach the post-process star pass).
	const UAVAtmosphereSubsystem* Atmo = GetWorld()->GetSubsystem<UAVAtmosphereSubsystem>();
	const float Deep = Atmo ? Atmo->GetDeepHazeBlend() : 0.0f;
	const float StarVis = (CVarStars.GetValueOnGameThread() ? float(bAir ? FMath::Square(1.0 - Daylight) : 1.0) : 0.0f) * (1.0f - Deep);
	const float Airmass = bAir ? float(FMath::Clamp(Info.SeaLevelDensity / 1.225, 0.0, 4.0)) : 0.0f;
	I->SetVectorParameterValue(TEXT("StarParams"), FLinearColor(StarVis, CVarStarBrightness.GetValueOnGameThread(), Airmass,
		L ? float(L->Cell.Coverage) : 0.0f));
	I->SetVectorParameterValue(TEXT("Weather"), L ? FLinearColor(L->Wetness, L->SnowCover, FMath::Max(L->Rain, L->Snow), L->Dust) : FLinearColor::Transparent);
	// Lightning glow as a luminance: a flashing cloud reaches about 3% of what the sun would light a
	// white surface to (illuminance / pi). Bright against a night sky, a faint pulse by day.
	const float SunLux = SunBaseIntensity > 0.0f ? SunBaseIntensity : 10.0f;
	I->SetScalarParameterValue(TEXT("Lightning"), L ? L->Flash * SunLux * 0.03f / PI : 0.0f);
	// Rain curtains scatter the diffuse light under an overcast deck: ~3% of the sun's illuminance / pi
	// (8% read near-white, brighter than the cloud base).
	I->SetScalarParameterValue(TEXT("RainGlow"), SunLux * 0.03f / PI * LastDaylight);
	// Disaster volumes for M_AVClouds (layout: UAVHazardSubsystem::GetCloudVolumes).
	static const FName HzNames[UAVHazardSubsystem::MaxCloudVolumes * 4] = {
		TEXT("HzVol0"), TEXT("HzVol1"), TEXT("HzVol2"), TEXT("HzVol3"), TEXT("HzVol4"), TEXT("HzVol5"), TEXT("HzVol6"), TEXT("HzVol7"),
		TEXT("HzVol8"), TEXT("HzVol9"), TEXT("HzVol10"), TEXT("HzVol11"), TEXT("HzVol12"), TEXT("HzVol13"), TEXT("HzVol14"), TEXT("HzVol15")};
	const UAVHazardSubsystem* Hazards = World->GetSubsystem<UAVHazardSubsystem>();
	double HazardTopM = 0.0;
	const FLinearColor* HzVols = Hazards ? Hazards->GetCloudVolumes(HazardTopM) : nullptr;
	for (int32 K = 0; K < UAVHazardSubsystem::MaxCloudVolumes * 4; ++K)
	{
		I->SetVectorParameterValue(HzNames[K], HzVols ? HzVols[K] : FLinearColor(0.0f, 0.0f, 0.0f, 0.0f));
	}
	// Debug paint: an opaque magenta at a few times the daylit cloud luminance (at least 30 cd/m^2
	// at night), bright and saturated whatever the exposure, so the test can count its pixels.
	I->SetScalarParameterValue(TEXT("HzDebug"), UAVHazardSubsystem::IsDebugPaint() ? FMath::Max(SunLux * 0.25f / PI * LastDaylight, 30.0f) : 0.0f);
}

// --- Commands ----------------------------------------------------------------------------------

void UAVSkySubsystem::SetLocalTime(double Hours)
{
	UWorld* World = GetWorld();
	UAVUniversalClockSubsystem* Clock = UAVUniversalClockSubsystem::Get(this);
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	FVector Cam;
	if (!Clock || !Frames || !CameraEngine(World, Cam))
	{
		UE_LOG(LogAetherVoxel, Warning, TEXT("AVRender: AV.Sky.SetTime ignored (%s)."),
			!Clock ? TEXT("no universal clock") : (!Frames ? TEXT("no frame subsystem") : TEXT("no player camera in this world")));
		return;
	}
	const AV::FrameState& State = Frames->GetActiveFrameState();
	const AV::DVec3 P = Frames->EngineToFrameLocal(Cam);
	const double Now = AV::Solar::LocalSolarHours(P, AV::Solar::StarDirectionLocal(State, P));
	const double Day = AV::Solar::SolarDaySeconds(State);
	const double Wait = AV::Solar::SecondsUntilLocalTime(Now, FMath::Fmod(FMath::Max(0.0, Hours), 24.0), Day);
	Clock->SetUniversalTime(Clock->GetUniversalTime() + Wait);
	UE_LOG(LogAetherVoxel, Log, TEXT("AVRender: local time %.2f h -> %.2f h (clock +%.0f s, solar day %.2f h)."), Now, Hours, Wait, Day / 3600.0);
}

void UAVSkySubsystem::StartBenchmark(int32 FramesPerPhase)
{
	BenchFrames = FMath::Clamp(FramesPerPhase, 30, 5000);
	Bench = {
		{TEXT("baseline (no clouds, stars, rain)"), false, false, false},
		{TEXT("+ clouds"), true, false, false},
		{TEXT("+ stars"), true, true, false},
		{TEXT("+ heavy rain (forced)"), true, true, true},
	};
	BenchPhase = 0;
	BenchFrame = 0;
	UE_LOG(LogAetherVoxel, Log, TEXT("AVRender: benchmark started, %d frames per phase. Keep the camera still."), BenchFrames);
}

void UAVSkySubsystem::TickBenchmark(float DeltaTime)
{
	if (BenchPhase < 0 || BenchPhase >= Bench.Num())
	{
		return;
	}
	FBenchPhase& Ph = Bench[BenchPhase];
	if (BenchFrame == 0)
	{
		SetBoolCVar(TEXT("AV.Clouds.Enable"), Ph.bClouds);
		SetBoolCVar(TEXT("AV.Sky.Stars"), Ph.bStars);
		SetFloatCVar(TEXT("AV.Weather.ForceRain"), Ph.bPrecip ? 1.0f : 0.0f);
	}
	constexpr int32 Warmup = 45;
	if (BenchFrame >= Warmup)
	{
		const double Ms = FPlatformTime::ToMilliseconds64(RHIGetGPUFrameCycles(0));
		if (Ms > 0.0 && Ms < 1000.0)
		{
			Ph.SumMs += Ms;
			++Ph.Count;
		}
	}
	if (++BenchFrame >= Warmup + BenchFrames)
	{
		BenchFrame = 0;
		if (++BenchPhase >= Bench.Num())
		{
			SetBoolCVar(TEXT("AV.Clouds.Enable"), true);
			SetBoolCVar(TEXT("AV.Sky.Stars"), true);
			SetFloatCVar(TEXT("AV.Weather.ForceRain"), -1.0f);
			double Prev = 0.0;
			for (int32 K = 0; K < Bench.Num(); ++K)
			{
				const double Avg = Bench[K].Count ? Bench[K].SumMs / Bench[K].Count : 0.0;
				const FString Line = FString::Printf(TEXT("AV benchmark  %-36s GPU %6.2f ms  (%+.2f ms)"), Bench[K].Name, Avg, K == 0 ? 0.0 : Avg - Prev);
				UE_LOG(LogAetherVoxel, Display, TEXT("%s"), *Line);
				if (GEngine)
				{
					GEngine->AddOnScreenDebugMessage(-1, 30.0f, FColor::Cyan, Line);
				}
				Prev = Avg;
			}
			BenchPhase = -1;
		}
	}
	(void)DeltaTime;
}

void UAVSkySubsystem::CollectOverlay(TArray<FString>& Lines) const
{
	const int32 HH = int32(LocalHours) % 24;
	const int32 MM = int32((LocalHours - FMath::FloorToFloat(LocalHours)) * 60.0f);
	Lines.Add(FString::Printf(TEXT("sky       %02d:%02d local  sun %+.1f deg (light %.2f)  night light %s %.0f%% at %+.0f deg  clouds q%d %.1f-%.1f km%s"),
		HH, MM, SunElevationDeg, SunLightFactor, NightBody.IsNone() ? TEXT("none") : *NightBody.ToString(), NightPhase * 100.0f, NightElevationDeg, int32(CloudQuality),
		CloudBottomKm, CloudBottomKm + CloudHeightKm, BenchPhase >= 0 ? TEXT("  [benchmark running]") : TEXT("")));
	if (CloudQuality > 0.0f)
	{
		Lines.Add(FString::Printf(TEXT("          cloud shadows %.0f km  on air %s"), AppliedCloudShadowExtentKm, bAtmosphereCloudShadows ? TEXT("yes") : TEXT("no")));
	}
}
