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
#include "GameFramework/PlayerController.h"
#include "Camera/PlayerCameraManager.h"
#include "EngineUtils.h"
#include "HAL/IConsoleManager.h"
#include "HAL/PlatformTime.h"

static TAutoConsoleVariable<bool> CVarLowerHemisphere(TEXT("AV.Sky.LowerHemisphere"), false,
	TEXT("Replace the lower half of the sky light by a dark colour (the old way to keep the sea from turning grey). The engine cuts\n")
	TEXT("it along world -Z, while up on a planet is any direction, so part of the real sky went dark, also in water reflections.\n")
	TEXT("Takes up to 5 s to apply. Airless worlds always use it."));
static TAutoConsoleVariable<bool> CVarAtmoEnable(TEXT("AV.Atmosphere.Enable"), true,
	TEXT("Fit SkyAtmosphere to the active body (planet-centred) and hide flat height fog."));
static TAutoConsoleVariable<bool> CVarKeepFog(TEXT("AV.Atmosphere.KeepHeightFog"), false,
	TEXT("Keep ExponentialHeightFog visible on bodies (it assumes +Z up and walls off tilted views)."));
static TAutoConsoleVariable<bool> CVarDeepHaze(TEXT("AV.Atmosphere.DeepHaze"), true,
	TEXT("Inside a gas giant below its cloud deck, fill the view with the deep haze (Pure/AVGasGiantDepth.h): fog with the\n")
	TEXT("depth's visibility and diffuse light, the sun dimmed and softened to what gets through the decks, stars hidden."));
static TAutoConsoleVariable<float> CVarDeepFogScale(TEXT("AV.Atmosphere.DeepFogScale"), 1.0f,
	TEXT("Multiplies the deep haze's fog density (1 = the visibility the saucer's VIS instrument shows)."));
static TAutoConsoleVariable<float> CVarDeepHazeGain(TEXT("AV.Atmosphere.DeepHazeGain"), 1.0f,
	TEXT("Multiplies the deep haze's brightness (1 = physical: diffuse daylight through the decks above)."));
static TAutoConsoleVariable<bool> CVarLocalSunColour(TEXT("AV.Atmosphere.LocalSunColour"), true,
	TEXT("Colour the sunlight on water by how high the sun stands where the camera is. Water does not get the air's colour per\n")
	TEXT("pixel but one value for the whole scene, which the engine works out as if up were world +Z: at 15 degrees latitude the\n")
	TEXT("glint was gold in the early afternoon, and far south it would be nearly out. 0 = the engine's value."));
static TAutoConsoleVariable<float> CVarHeightScales(TEXT("AV.Atmosphere.HeightScaleHeights"), 12.0f,
	TEXT("Atmosphere top, in scale heights above the bottom radius."));
static TAutoConsoleVariable<float> CVarBelowSea(TEXT("AV.Atmosphere.BelowSea"), 100.0f,
	TEXT("How far under sea level the atmosphere's ground lies, in metres. No sunlight reaches what is below that ground (per-pixel\n")
	TEXT("transmittance), so with 0 every sea bed is black right from the waterline, and so is the water where its mesh sags under\n")
	TEXT("the true sphere. The sun also sets a little later over the sea (about 1 degree at 100 m on a 500 km world)."));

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
			SunLight = L;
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
			// The capture sees the atmosphere's "ground" below the horizon. Grey by default, it once turned the
			// sea grey; its colour now follows the body (SetGroundAlbedo in ApplyBody), so the whole capture
			// is used (AV.Sky.LowerHemisphere).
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
			const bool bBlack = !bHasAtmosphere || CVarLowerHemisphere.GetValueOnGameThread();
			if (L->bLowerHemisphereIsBlack != bBlack)
			{
				L->bLowerHemisphereIsBlack = bBlack;
				L->LowerHemisphereColor = FLinearColor(0.01f, 0.015f, 0.02f);
				L->MarkRenderStateDirty();
			}
		}
	}
}

void UAVAtmosphereSubsystem::ApplyBody()
{
	bRebind = false;
	bDeepBody = false;
	Bind(); // finds or spawns the SkyAtmosphere; sky light capture mode is refreshed below
	AppliedBelowSea = CVarBelowSea.GetValueOnGameThread();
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
	bDeepBody = bHasAtmosphere && !Surface->HasSolidSurface();
	if (bDeepBody)
	{
		GasParams = AV::GasGiant::MakeParams(Info, ActiveBody);
	}
	double SeaRadius = 0.0;
	const double Bottom = Surface->GetSeaLevelRadius(SeaRadius) ? SeaRadius : Surface->GetMeanRadius();
	BelowSeaKm = SeaRadius > 0.0 ? FMath::Clamp(double(AppliedBelowSea), 0.0, 1000.0) / 1000.0 : 0.0;
	BottomRadiusKm = Bottom / 1000.0 - BelowSeaKm;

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
	if (bRebind || Frames->GetActiveFrameId() != ActiveBody || !Sky.IsValid() || AppliedBelowSea != CVarBelowSea.GetValueOnGameThread())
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
	UpdateLocalSunColour();
	// Inside a gas giant below the cloud deck: the deep haze.
	UpdateDeepHaze();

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

void UAVAtmosphereSubsystem::UpdateLocalSunColour()
{
	USkyAtmosphereComponent* S = Sky.Get();
	const UDirectionalLightComponent* Sun = SunLight.Get();
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const APlayerController* PC = GetWorld() ? GetWorld()->GetFirstPlayerController() : nullptr;
	if (!S || !Frames)
	{
		return;
	}
	// The scene-wide value takes the sun's height over world XY, but never less than this property: raised to the sun's
	// height over the real ground, it is right whenever the sun really stands higher, which is by day nearly everywhere.
	float Want = -90.0f; // the engine's default
	if (CVarLocalSunColour.GetValueOnGameThread() && bHasAtmosphere && Sun && PC && PC->PlayerCameraManager)
	{
		const FVector Up = (PC->PlayerCameraManager->GetCameraLocation() - Frames->FrameLocalToEngine(AV::DVec3{0.0, 0.0, 0.0})).GetSafeNormal();
		Want = float(FMath::RadiansToDegrees(FMath::Asin(FMath::Clamp(FVector::DotProduct(-Sun->GetForwardVector(), Up), -1.0, 1.0))));
	}
	// Each change renews the sky's state, so in steps too small to see: the colour changes fast only near the horizon.
	const float Step = FMath::Abs(Want) < 12.0f ? 0.25f : 2.0f;
	if (FMath::Abs(Want - S->TransmittanceMinLightElevationAngle) >= Step)
	{
		S->SetTransmittanceMinLightElevationAngle(Want);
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

// --- Deep haze (inside a gas giant) --------------------------------------------------------------------
//
// The volumetric cloud layer spans a gas giant's datum to its cloud tops, and the SkyAtmosphere's
// ground is the datum: below it nothing in the scene stands for the air, so a saucer at 4 bar saw
// a black starfield under the cloud base (full playtest, PR 50). Inside the deck itself the
// volumetric march is dark and grainy (Kanpeki, 5 km up). Physically both are an optically thick
// haze lit only by daylight diffused down through the decks (Pure/AVGasGiantDepth.h): it is drawn
// from the top of the deck down, and the cloud material clears its density near the camera by
// the same blend (MPC GasLook.w, set by the sky subsystem).
//
// Drawn with an exponential height fog of our own (on a plain actor, so the flat-fog hiding in Tick
// leaves it alone). Height fog is flat along world Z, but here its density is set from the camera's
// depth each frame, its height follows the camera and its falloff is the engine minimum, so it is a
// uniform medium round the camera whatever way is up. Its inscattering is the haze luminance; the
// sun's remaining beam glows through it as directional inscattering. The sun light itself is dimmed
// and tinted to what reaches the camera (beam + downwelling diffuse) and its disc widened, so the
// saucer is lit softly from above instead of by a hard sun. Restored as soon as the camera rises back
// above the datum.

void UAVAtmosphereSubsystem::UpdateDeepHaze()
{
	UWorld* World = GetWorld();
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const APlayerController* PC = World ? World->GetFirstPlayerController() : nullptr;
	const AV::BodyEnvironmentModel* Model = Frames ? Frames->GetActiveEnvironmentModel() : nullptr;
	UDirectionalLightComponent* Sun = SunLight.Get();
	float Blend = 0.0f;
	float Mu0 = 1.0f;
	FVector Cam = FVector::ZeroVector;
	AV::GasGiant::DepthLook D;
	if (bDeepBody && Model && Model->bDeepAtmosphere && PC && PC->PlayerCameraManager && CVarDeepHaze.GetValueOnGameThread())
	{
		Cam = PC->PlayerCameraManager->GetCameraLocation();
		const AV::DVec3 P = Frames->EngineToFrameLocal(Cam);
		const double Alt = Model->Altitude(P);
		if (Alt < GasParams.CloudTop + 500.0)
		{
			const FVector Centre = Frames->FrameLocalToEngine(AV::DVec3{0.0, 0.0, 0.0});
			const FVector Up = (Cam - Centre).GetSafeNormal();
			Mu0 = Sun ? float(FVector::DotProduct(-Sun->GetForwardVector(), Up)) : 1.0f;
			D = AV::GasGiant::EvaluateDepth(GasParams, *Model, Alt, double(Mu0));
			Blend = float(D.Blend);
		}
	}
	DeepBlend = Blend;
	LastDepth = D;

	UExponentialHeightFogComponent* Fog = DeepFog.Get();
	if (Blend > 0.0f && !Fog && World)
	{
		FActorSpawnParameters SP;
		SP.Name = TEXT("AV_DeepHaze");
		SP.ObjectFlags |= RF_Transient;
		if (AActor* A = World->SpawnActor<AActor>(AActor::StaticClass(), FTransform::Identity, SP))
		{
			Fog = NewObject<UExponentialHeightFogComponent>(A, TEXT("DeepHazeFog"));
			Fog->SetMobility(EComponentMobility::Movable);
			A->SetRootComponent(Fog);
			Fog->RegisterComponent();
			Fog->SetFogHeightFalloff(0.001f);              // the engine minimum: as uniform as height fog gets
			Fog->SetFogMaxOpacity(1.0f);
			Fog->SetStartDistance(0.0f);
			Fog->SetDirectionalInscatteringExponent(6.0f);
			Fog->SetDirectionalInscatteringStartDistance(0.0f);
			Fog->SetVolumetricFog(false);
			Fog->SetSkyAtmosphereAmbientContributionColorScale(FLinearColor::Black); // the haze is its own sky
			DeepFog = Fog;
			DeepFogActor = A;
		}
	}
	if (Fog)
	{
		const bool bShow = Blend > 0.0f;
		if (Fog->IsVisible() != bShow)
		{
			Fog->SetVisibility(bShow);
		}
		if (bShow)
		{
			// Density at the fog's height = FogDensity / 1000 per UU (cm): sigma [1/m] = FogDensity / 10.
			Fog->SetWorldLocation(Cam);
			Fog->SetFogDensity(float(D.Extinction * 10.0) * CVarDeepFogScale.GetValueOnGameThread() * Blend);
			const float E = (Sun ? Sun->Intensity : 10.0f) * CVarDeepHazeGain.GetValueOnGameThread();
			Fog->SetFogInscatteringColor(FLinearColor(float(D.Luminance.R), float(D.Luminance.G), float(D.Luminance.B)) * E);
			const AV::GasGiant::Rgb Glow = D.Direct * D.Tint * (1.0 / PI);
			Fog->SetDirectionalInscatteringColor(FLinearColor(float(Glow.R), float(Glow.G), float(Glow.B)) * E);
		}
	}
	ApplySunUnderDeck(Blend, D, Mu0);
}

void UAVAtmosphereSubsystem::ApplySunUnderDeck(float Blend, const AV::GasGiant::DepthLook& D, float Mu0)
{
	UDirectionalLightComponent* Sun = SunLight.Get();
	if (!Sun)
	{
		bSunTouched = false;
		return;
	}
	if (Blend <= 0.0f)
	{
		if (bSunTouched)
		{
			Sun->SetLightColor(SunBaseColour);
			Sun->SetLightSourceAngle(SunBaseAngle);
			bSunTouched = false;
		}
		return;
	}
	if (!bSunTouched)
	{
		SunBaseColour = Sun->GetLightColor();
		SunBaseAngle = Sun->LightSourceAngle;
		bSunTouched = true;
	}
	// What lights a horizontal surface down here: the beam (E mu0 Direct) plus the diffuse field
	// (E Diffuse). The directional light delivers E colour mu0, so colour = Direct + Diffuse / mu0.
	const double Mu = FMath::Max(double(Mu0), 0.15);
	const AV::GasGiant::Rgb Down = D.Direct + D.Diffuse * (1.0 / Mu);
	const FLinearColor Under(float(FMath::Min(Down.R, 1.0)), float(FMath::Min(Down.G, 1.0)), float(FMath::Min(Down.B, 1.0)));
	const FLinearColor Want = FMath::Lerp(SunBaseColour, SunBaseColour * Under, Blend);
	if (!Sun->GetLightColor().Equals(Want, 0.004f))
	{
		Sun->SetLightColor(Want);
	}
	// The diffuse field has no sharp sun: widen the disc (soft shadows) as the beam fades.
	const float Angle = FMath::Lerp(SunBaseAngle, 20.0f, Blend * float(1.0 - D.Direct.G));
	if (FMath::Abs(Sun->LightSourceAngle - Angle) > 0.25f)
	{
		Sun->SetLightSourceAngle(Angle);
	}
}

void UAVAtmosphereSubsystem::CollectOverlay(TArray<FString>& Lines) const
{
	Lines.Add(FString::Printf(TEXT("atmo      %s  bottom %.1f km  height fog hidden %d  haze x%.1f"),
		!Sky.IsValid() ? TEXT("no SkyAtmosphere") : (bHasAtmosphere ? TEXT("planet-centred") : TEXT("airless")), BottomRadiusKm, HiddenFogs, 1.0f + AppliedHaze));
	if (DeepBlend > 0.0f)
	{
		Lines.Add(FString::Printf(TEXT("deep haze blend %.2f  visibility %.1f km  tau above %.1f  beam %.3f  diffuse %.3f %.3f %.3f"),
			DeepBlend, LastDepth.Visibility / 1000.0, LastDepth.TauAbove, LastDepth.Direct.G, LastDepth.Diffuse.R, LastDepth.Diffuse.G, LastDepth.Diffuse.B));
	}
}
