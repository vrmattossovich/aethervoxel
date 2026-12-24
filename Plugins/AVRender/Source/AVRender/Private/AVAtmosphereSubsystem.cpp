// Copyright AetherVoxel. All rights reserved.

#include "AVAtmosphereSubsystem.h"

#include "AVWeatherSubsystem.h"

#include "AVCoreModule.h"
#include "Debug/AVDebugSubsystem.h"
#include "Events/AVCoreEvents.h"
#include "Frames/AVFrameSubsystem.h"
#include "Services/AVServiceRegistry.h"

#include "Components/DirectionalLightComponent.h"
#include "Components/ExponentialHeightFogComponent.h"
#include "Components/SkyAtmosphereComponent.h" // also declares ASkyAtmosphere
#include "Components/SkyLightComponent.h"
#include "Engine/DirectionalLight.h"
#include "Engine/ExponentialHeightFog.h"
#include "Engine/SkyLight.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "HAL/IConsoleManager.h"
#include "HAL/PlatformTime.h"

static TAutoConsoleVariable<int32> CVarLowerHemisphere(TEXT("AV.Sky.LowerHemisphere"), 2,
	TEXT("Dark lower half of the sky light, which keeps the sea from turning grey. The engine cuts it along world -Z, while up on a\n")
	TEXT("planet is any direction: on the equator it removes half of the sky's light, on the south side all of it (near-black shade).\n")
	TEXT("0 = never dark, 1 = always, 2 = only where up is close enough to +Z. Takes up to 5 s to apply."));
static TAutoConsoleVariable<bool> CVarAtmoEnable(TEXT("AV.Atmosphere.Enable"), true,
	TEXT("Fit SkyAtmosphere to the active body (planet-centred) and hide flat height fog."));
static TAutoConsoleVariable<bool> CVarKeepFog(TEXT("AV.Atmosphere.KeepHeightFog"), false,
	TEXT("Keep ExponentialHeightFog visible on bodies (it assumes +Z up and walls off tilted views)."));
static TAutoConsoleVariable<float> CVarHeightScales(TEXT("AV.Atmosphere.HeightScaleHeights"), 12.0f,
	TEXT("Atmosphere top, in scale heights above the bottom radius."));

bool UAVAtmosphereSubsystem::DoesSupportWorldType(const EWorldType::Type WorldType) const
{
	return WorldType == EWorldType::Game || WorldType == EWorldType::PIE;
}

TStatId UAVAtmosphereSubsystem::GetStatId() const
{
	RETURN_QUICK_DECLARE_CYCLE_STAT(UAVAtmosphereSubsystem, STATGROUP_Tickables);
}

void UAVAtmosphereSubsystem::Initialize(FSubsystemCollectionBase& Collection)
{
	Super::Initialize(Collection);
	Collection.InitializeDependency<UAVFrameSubsystem>();
	Collection.InitializeDependency<UAVServiceRegistry>();
	Collection.InitializeDependency<UAVEventBus>();
	Collection.InitializeDependency<UAVDebugSubsystem>();
}

void UAVAtmosphereSubsystem::OnWorldBeginPlay(UWorld& InWorld)
{
	Super::OnWorldBeginPlay(InWorld);
	if (UAVEventBus* Bus = UAVEventBus::Get(this))
	{
		HandoffHandle = Bus->Subscribe<FAVFrameHandoffEvent>([this](const FAVFrameHandoffEvent&) { bRebind = true; });
		ServiceHandle = Bus->Subscribe<FAVServiceChangedEvent>([this](const FAVServiceChangedEvent& E)
		{
			if (E.Interface == UAVPlanetSurface::StaticClass())
			{
				bRebind = true;
			}
		});
	}
	if (UAVDebugSubsystem* Debug = InWorld.GetSubsystem<UAVDebugSubsystem>())
	{
		OverlayHandle = Debug->OnCollectOverlayLines.AddUObject(this, &UAVAtmosphereSubsystem::CollectOverlay);
	}
}

void UAVAtmosphereSubsystem::Deinitialize()
{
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

void UAVAtmosphereSubsystem::Bind()
{
	UWorld* World = GetWorld();
	if (!World)
	{
		return;
	}
	if (!Sky.IsValid())
	{
		for (TActorIterator<ASkyAtmosphere> It(World); It; ++It)
		{
			Sky = It->GetComponent();
			break;
		}
		if (!Sky.IsValid())
		{
			FActorSpawnParameters Params;
			Params.Name = TEXT("AV_SkyAtmosphere");
			Params.ObjectFlags |= RF_Transient;
			if (ASkyAtmosphere* A = World->SpawnActor<ASkyAtmosphere>(ASkyAtmosphere::StaticClass(), FTransform::Identity, Params))
			{
				Sky = A->GetComponent();
			}
		}
	}
	for (TActorIterator<ADirectionalLight> It(World); It; ++It)
	{
		UDirectionalLightComponent* L = Cast<UDirectionalLightComponent>(It->GetLightComponent());
		if (L && L->GetAtmosphereSunLightIndex() != 0)
		{
			continue; // the sky subsystem's night light (atmosphere light 1)
		}
		if (L)
		{
			// Movable: the sun will move (day/night), and a static or stationary light needs a
			// lighting build that streamed terrain can never have.
			if (L->Mobility != EComponentMobility::Movable)
			{
				L->SetMobility(EComponentMobility::Movable);
			}
			if (!L->IsUsedAsAtmosphereSunLight())
			{
				L->SetAtmosphereSunLight(true);
			}
			break;
		}
	}
	for (TActorIterator<ASkyLight> It(World); It; ++It)
	{
		if (USkyLightComponent* L = It->GetLightComponent())
		{
			if (L->Mobility != EComponentMobility::Movable)
			{
				L->SetMobility(EComponentMobility::Movable);
			}
			// Real-time capture follows the atmosphere: on with a sky, off on airless bodies (it
			// warns when there is no sky to capture). Set in ApplyBody.
			if (L->bRealTimeCapture != bHasAtmosphere)
			{
				L->SetRealTimeCaptureEnabled(bHasAtmosphere);
				if (!bHasAtmosphere)
				{
					L->RecaptureSky(); // one capture of the black sky and the scene
				}
			}
			// A movable real-time sky light captures the atmosphere's "ground" below the horizon
			// (grey 0.4 albedo by default). That grey lower hemisphere fed the ambient of the
			// Single Layer Water and turned the ocean grey; the terrain and sea below are lit from
			// above, so the lower hemisphere is a dark solid colour instead. "Lower" there is engine -Z,
			// not down: see WantsDarkLowerHemisphere.
			// The ocean is a mirror: Lumen reflection rays that miss the scene read the sky
			// light's cubemap, so at the default 128 px the clouds reflected in calm water show
			// as large blurred squares (Kanpeki, PR 28). 256 px costs little with the
			// time-sliced real-time capture.
			if (L->CubemapResolution < 256)
			{
				L->CubemapResolution = 256;
				L->SetCaptureIsDirty();
				L->MarkRenderStateDirty();
			}
			const bool bBlack = WantsDarkLowerHemisphere();
			if (L->bLowerHemisphereIsBlack != bBlack)
			{
				L->bLowerHemisphereIsBlack = bBlack;
				L->LowerHemisphereColor = FLinearColor(0.01f, 0.015f, 0.02f);
				L->MarkRenderStateDirty();
			}
		}
	}
}

bool UAVAtmosphereSubsystem::WantsDarkLowerHemisphere()
{
	const int32 Mode = CVarLowerHemisphere.GetValueOnGameThread();
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	if (Mode == 0 || Mode == 1 || !bHasAtmosphere || !Frames || ActiveBody.IsNone())
	{
		return Mode != 0;
	}
	// The engine origin stays near the player, so up is the way from the planet's centre to it.
	const double UpZ = -Frames->FrameLocalToEngine(AV::DVec3{0.0, 0.0, 0.0}).GetSafeNormal().Z;
	bDarkLowerHemisphere = UpZ > (bDarkLowerHemisphere ? 0.35 : 0.45); // no flicker at the limit
	return bDarkLowerHemisphere;
}

void UAVAtmosphereSubsystem::ApplyBody()
{
	bRebind = false;
	Bind(); // finds or spawns the SkyAtmosphere; sky light capture mode is refreshed below
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	ActiveBody = Frames ? Frames->GetActiveFrameId() : NAME_None;
	const IAVPlanetSurface* Surface = Cast<IAVPlanetSurface>(Registry ? Registry->GetRaw(UAVPlanetSurface::StaticClass(), ActiveBody) : nullptr);
	USkyAtmosphereComponent* S = Sky.Get();
	bHasAtmosphere = false;
	if (!Surface || !S)
	{
		return;
	}

	FAVAtmosphereInfo Info;
	bHasAtmosphere = Surface->GetAtmosphere(Info);
	double SeaRadius = 0.0;
	const double Bottom = Surface->GetSeaLevelRadius(SeaRadius) ? SeaRadius : Surface->GetMeanRadius();
	BottomRadiusKm = Bottom / 1000.0;

	if (S->Mobility != EComponentMobility::Movable)
	{
		S->SetMobility(EComponentMobility::Movable);
	}
	S->TransformMode = ESkyAtmosphereTransformMode::PlanetCenterAtComponentTransform;
	S->SetBottomRadius(float(BottomRadiusKm));
	// The atmosphere's planet ground (seen from altitude and in sky-light captures) should look
	// like this body from afar: deep sea on ocean worlds, dusty rock otherwise.
	S->SetGroundAlbedo(SeaRadius > 0.0 ? FColor(8, 18, 30) : FColor(90, 82, 72));
	S->SetVisibility(bHasAtmosphere);
	if (bHasAtmosphere)
	{
		// Earth reference: 8 km Rayleigh / 1.2 km Mie distributions at 1.225 kg/m^3.
		const double ScaleKm = FMath::Max(Info.ScaleHeight, 100.0) / 1000.0;
		const float DensityRatio = float(FMath::Clamp(Info.SeaLevelDensity / 1.225, 0.01, 20.0));
		S->SetAtmosphereHeight(float(ScaleKm * CVarHeightScales.GetValueOnGameThread()));
		S->SetRayleighExponentialDistribution(float(ScaleKm * (8.0 / 8.5)));
		S->SetMieExponentialDistribution(float(ScaleKm * (1.2 / 8.5)));
		const FLinearColor EarthRayleigh(0.175287f, 0.409607f, 1.0f);
		S->SetRayleighScattering(EarthRayleigh * Info.SkyTint);
		S->SetRayleighScatteringScale(0.0331f * DensityRatio);
		S->SetMieScatteringScale(0.003996f * DensityRatio);
		BaseMieScale = 0.003996f * DensityRatio;
		BaseMieAbsorption = 0.000444f * DensityRatio;
		DustTint = Info.DustColor;
		AppliedHaze = -1.0f;
	}
	S->MarkRenderStateDirty();
	Bind(); // sky light capture mode for this body's bHasAtmosphere
	UE_LOG(LogAetherVoxel, Log, TEXT("AVRender: atmosphere for %s: %s, bottom radius %.1f km."),
		*ActiveBody.ToString(), bHasAtmosphere ? TEXT("on") : TEXT("airless"), BottomRadiusKm);
}

void UAVAtmosphereSubsystem::Tick(float DeltaTime)
{
	Super::Tick(DeltaTime);
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	if (!Frames || !CVarAtmoEnable.GetValueOnGameThread())
	{
		return;
	}
	const double Now = FPlatformTime::Seconds();
	if (bRebind || Frames->GetActiveFrameId() != ActiveBody || !Sky.IsValid())
	{
		ApplyBody();
		NextBindSeconds = Now + 5.0;
	}
	else if (Now >= NextBindSeconds)
	{
		Bind(); // pick up lights that appear later (guarded setters: no render-state churn)
		NextBindSeconds = Now + 5.0;
	}

	// Planet centre in engine space; moves with every origin rebase.
	if (USkyAtmosphereComponent* S = Sky.Get())
	{
		const FVector Centre = Frames->FrameLocalToEngine(AV::DVec3{0.0, 0.0, 0.0});
		if (!S->GetComponentLocation().Equals(Centre, 100.0))
		{
			S->SetWorldLocation(Centre);
		}
	}

	// Weather haze: rain and dust thicken the Mie layer (aerial perspective) and tint it.
	ApplyHaze(DeltaTime);

	// Flat height fog cannot follow a sphere: hide it while a body is active.
	HiddenFogs = 0;
	const bool bHide = !CVarKeepFog.GetValueOnGameThread() && !ActiveBody.IsNone();
	for (TActorIterator<AExponentialHeightFog> It(GetWorld()); It; ++It)
	{
		if (UExponentialHeightFogComponent* F = It->GetComponent())
		{
			if (F->IsVisible() == bHide)
			{
				F->SetVisibility(!bHide);
			}
			HiddenFogs += bHide ? 1 : 0;
		}
	}
}

void UAVAtmosphereSubsystem::ApplyHaze(float DeltaTime)
{
	USkyAtmosphereComponent* S = Sky.Get();
	const UAVWeatherSubsystem* Weather = GetWorld() ? GetWorld()->GetSubsystem<UAVWeatherSubsystem>() : nullptr;
	if (!S || !bHasAtmosphere || !Weather)
	{
		return;
	}
	const FAVLocalWeather& L = Weather->GetLocal();
	// Koschmieder-ish: heavy rain cuts visibility ~20x, a dust storm ~100x at the camera. The
	// Mie layer is planet-wide, so this is a local look, applied smoothly.
	const float Precip = FMath::Max(L.Rain, L.Snow * 2.0f);
	// Rain haze is mostly absorbing grey, not bright scattering: the SkyAtmosphere's in-scatter is lit
	// by the unshadowed sun, so scattering-heavy haze washed storm ground out to pale green on
	// Kanpeki (x4.8) under a near-black sky. Overcast adds absorption only, which dims the haze.
	const float Overcast = FMath::SmoothStep(0.7f, 1.0f, float(L.Cell.Coverage));
	const float TargetHaze = 1.2f * Precip + 40.0f * L.Dust * L.Dust;
	const float TargetAbsorb = 3.0f * Precip + 4.0f * Overcast;
	SmoothedHaze += (TargetHaze - SmoothedHaze) * (1.0f - FMath::Exp(-DeltaTime / 2.0f));
	SmoothedAbsorb += (TargetAbsorb - SmoothedAbsorb) * (1.0f - FMath::Exp(-DeltaTime / 2.0f));
	if (FMath::Abs(SmoothedHaze - AppliedHaze) < 0.02f * FMath::Max(1.0f, AppliedHaze)
		&& FMath::Abs(SmoothedAbsorb - AppliedAbsorb) < 0.02f * FMath::Max(1.0f, AppliedAbsorb))
	{
		return;
	}
	AppliedHaze = SmoothedHaze;
	AppliedAbsorb = SmoothedAbsorb;
	const float DustShare = FMath::Clamp(40.0f * L.Dust * L.Dust / FMath::Max(SmoothedHaze, 1e-3f), 0.0f, 1.0f);
	S->SetMieScatteringScale(BaseMieScale * (1.0f + SmoothedHaze));
	S->SetMieAbsorptionScale(BaseMieAbsorption * (1.0f + SmoothedHaze * 2.0f * DustShare) + BaseMieScale * SmoothedAbsorb);
	S->SetMieScattering(FMath::Lerp(FLinearColor::White, DustTint, DustShare));
	S->SetMieAbsorption(FMath::Lerp(FLinearColor::White, FLinearColor::White - DustTint * 0.6f, DustShare));
}

void UAVAtmosphereSubsystem::CollectOverlay(TArray<FString>& Lines) const
{
	Lines.Add(FString::Printf(TEXT("atmo      %s  bottom %.1f km  height fog hidden %d  haze x%.1f"),
		!Sky.IsValid() ? TEXT("no SkyAtmosphere") : (bHasAtmosphere ? TEXT("planet-centred") : TEXT("airless")), BottomRadiusKm, HiddenFogs, 1.0f + AppliedHaze));
}
