// Copyright AetherVoxel. All rights reserved.

#include "AVAudioSubsystem.h"

#include "AVSoundComponents.h"

#include "Camera/PlayerCameraManager.h"
#include "Components/SceneComponent.h"
#include "Contracts/AVCockpitBus.h"
#include "Contracts/AVEnvironmentQuery.h"
#include "Contracts/AVHazardQuery.h"
#include "Contracts/AVListenerContextProvider.h"
#include "Contracts/AVPlanetDescription.h"
#include "Contracts/AVSuitTelemetry.h"
#include "Contracts/AVPlanetSurface.h"
#include "Contracts/AVWaterQuery.h"
#include "Frames/AVFrameSubsystem.h"
#include "Contracts/AVWeatherQuery.h"
#include "EnhancedInputComponent.h"
#include "EnhancedInputSubsystems.h"
#include "Engine/Engine.h"
#include "Engine/LocalPlayer.h"
#include "Engine/World.h"
#include "Events/AVCoreEvents.h"
#include "GameFramework/Actor.h"
#include "GameFramework/PlayerController.h"
#include "HAL/IConsoleManager.h"
#include "InputAction.h"
#include "InputCoreTypes.h"
#include "InputMappingContext.h"
#include "Misc/App.h"
#include "Misc/ConfigCacheIni.h"
#include "Services/AVServiceRegistry.h"
#include "Time/AVUniversalClockSubsystem.h"

#include <type_traits>

using namespace AV::Audio;

namespace AVAudioPrivate
{
	TAutoConsoleVariable<int32> CVarAudioEnable(TEXT("AV.Audio.Enable"), 1, TEXT("AetherVoxel procedural audio and the 432 Hz radio (0 = all silent)."));
	TAutoConsoleVariable<int32> CVarAudioDebug(TEXT("AV.Audio.Debug"), 0, TEXT("On-screen readout of the acoustic mix, weather bed and radio."));
	TAutoConsoleVariable<float> CVarForceRain(TEXT("AV.Audio.ForceRain"), -1.0f, TEXT("Override precipitation 0..1 at the listener (-1 = from weather)."));
	TAutoConsoleVariable<float> CVarForceWind(TEXT("AV.Audio.ForceWind"), -1.0f, TEXT("Override wind speed m/s at the listener (-1 = from weather)."));
	TAutoConsoleVariable<int32> CVarForceSnow(TEXT("AV.Audio.ForceSnow"), 0, TEXT("With AV.Audio.ForceRain: precipitation falls as snow."));
	TAutoConsoleVariable<int32> CVarRadioToast(TEXT("AV.Radio.Toast"), 1, TEXT("Show the channel name on screen when tuning (until the AVUI radio widget lands)."));

	const TCHAR* ConfigSection = TEXT("AetherVoxel.Radio");

	AV::DVec3 ToMetres(const FVector& V)
	{
		return AV::DVec3{V.X * 0.01, V.Y * 0.01, V.Z * 0.01};
	}

	EAVAcousticSpace SpaceFromPure(Space S)
	{
		switch (S)
		{
		case Space::Cockpit: return EAVAcousticSpace::Cockpit;
		case Space::Helmet: return EAVAcousticSpace::Helmet;
		case Space::Underwater: return EAVAcousticSpace::Underwater;
		default: return EAVAcousticSpace::OpenAir;
		}
	}

	Space PureFromSpace(EAVAcousticSpace S)
	{
		switch (S)
		{
		case EAVAcousticSpace::Cockpit: return Space::Cockpit;
		case EAVAcousticSpace::Helmet: return Space::Helmet;
		case EAVAcousticSpace::Underwater: return Space::Underwater;
		default: return Space::OpenAir;
		}
	}

	template <typename TFn>
	void WithSubsystem(UWorld* World, TFn&& Fn)
	{
		if (UAVAudioSubsystem* S = World ? World->GetSubsystem<UAVAudioSubsystem>() : nullptr)
		{
			Fn(*S);
		}
	}

	FAutoConsoleCommandWithWorldAndArgs CmdPower(TEXT("AV.Radio.Power"), TEXT("AV.Radio.Power [0|1]: radio power (toggles without an argument)."),
		FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World) {
			WithSubsystem(World, [&](UAVAudioSubsystem& S) { S.SetRadioPower(Args.Num() > 0 ? FCString::Atoi(*Args[0]) != 0 : !S.GetRadioState().bPower); });
		}));
	FAutoConsoleCommandWithWorldAndArgs CmdChannel(TEXT("AV.Radio.Channel"), TEXT("AV.Radio.Channel N: tune to channel N (1-based)."),
		FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World) {
			WithSubsystem(World, [&](UAVAudioSubsystem& S) { if (Args.Num() > 0) S.TuneRadio(FCString::Atoi(*Args[0]) - 1); });
		}));
	FAutoConsoleCommandWithWorldAndArgs CmdNext(TEXT("AV.Radio.Next"), TEXT("Next radio channel."),
		FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>&, UWorld* World) {
			WithSubsystem(World, [](UAVAudioSubsystem& S) { S.StepRadioChannel(1); });
		}));
	FAutoConsoleCommandWithWorldAndArgs CmdPrev(TEXT("AV.Radio.Prev"), TEXT("Previous radio channel."),
		FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>&, UWorld* World) {
			WithSubsystem(World, [](UAVAudioSubsystem& S) { S.StepRadioChannel(-1); });
		}));
	FAutoConsoleCommandWithWorldAndArgs CmdVolume(TEXT("AV.Radio.Volume"), TEXT("AV.Radio.Volume V: radio volume 0..1."),
		FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World) {
			WithSubsystem(World, [&](UAVAudioSubsystem& S) { if (Args.Num() > 0) S.SetRadioVolume(FCString::Atof(*Args[0])); });
		}));
	FAutoConsoleCommandWithWorldAndArgs CmdThunder(TEXT("AV.Audio.TestThunder"), TEXT("AV.Audio.TestThunder [metres]: a lightning strike that far ahead (default 1500)."),
		FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World) {
			WithSubsystem(World, [&](UAVAudioSubsystem& S) {
				const double D = Args.Num() > 0 ? FCString::Atod(*Args[0]) : 1500.0;
				FVector Dir = FVector::ForwardVector;
				if (APlayerController* PC = World->GetFirstPlayerController())
				{
					if (PC->PlayerCameraManager)
					{
						Dir = PC->PlayerCameraManager->GetCameraRotation().Vector();
					}
				}
				S.QueueThunder(Dir, D, 1.0f, D < 3000.0);
			});
		}));
	FAutoConsoleCommandWithWorldAndArgs CmdChime(TEXT("AV.Audio.Chime"), TEXT("Play the suit warning chime."),
		FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>&, UWorld* World) {
			WithSubsystem(World, [](UAVAudioSubsystem& S) { S.TriggerChime(); });
		}));
}

using namespace AVAudioPrivate;

UAVAudioSubsystem* UAVAudioSubsystem::Get(const UObject* WorldContext)
{
	UWorld* World = GEngine ? GEngine->GetWorldFromContextObject(WorldContext, EGetWorldErrorMode::ReturnNull) : nullptr;
	return World ? World->GetSubsystem<UAVAudioSubsystem>() : nullptr;
}

bool UAVAudioSubsystem::DoesSupportWorldType(const EWorldType::Type WorldType) const
{
	return WorldType == EWorldType::Game || WorldType == EWorldType::PIE;
}

TStatId UAVAudioSubsystem::GetStatId() const
{
	RETURN_QUICK_DECLARE_CYCLE_STAT(UAVAudioSubsystem, STATGROUP_Tickables);
}

// --- Lifetime ---------------------------------------------------------------------------------------

void UAVAudioSubsystem::OnWorldBeginPlay(UWorld& InWorld)
{
	Super::OnWorldBeginPlay(InWorld);
	if (InWorld.GetNetMode() == NM_DedicatedServer || !FApp::CanEverRenderAudio())
	{
		return;
	}
	CreateSources(InWorld);

	if (UAVServiceRegistry* Registry = UAVServiceRegistry::Get(&InWorld))
	{
		Registry->Register<IAVRadioControl>(this);
	}
	if (UAVEventBus* Bus = UAVEventBus::Get(&InWorld))
	{
		LightningHandle = Bus->Subscribe<FAVLightningEvent>([this](const FAVLightningEvent& E) { OnLightning(E); });
		HazardHandle = Bus->Subscribe<FAVHazardEvent>([this](const FAVHazardEvent& E) { OnHazard(E); });
		SplashHandle = Bus->Subscribe<FAVWaterSplashEvent>([this](const FAVWaterSplashEvent& E) { OnWaterSplash(E); });
	}
}

void UAVAudioSubsystem::Deinitialize()
{
	if (bFallsInFlight)
	{
		FallsQuery.Wait(); // it reads the planet surface
		bFallsInFlight = false;
	}
	if (UWorld* World = GetWorld())
	{
		if (UAVEventBus* Bus = UAVEventBus::Get(World))
		{
			if (LightningHandle.IsValid())
			{
				Bus->Unsubscribe(LightningHandle);
			}
			if (HazardHandle.IsValid())
			{
				Bus->Unsubscribe(HazardHandle);
			}
			if (SplashHandle.IsValid())
			{
				Bus->Unsubscribe(SplashHandle);
			}
		}
		if (UAVServiceRegistry* Registry = UAVServiceRegistry::Get(World))
		{
			Registry->Unregister<IAVRadioControl>(this);
		}
	}
	if (InputController.IsValid() && InputComponent)
	{
		InputController->PopInputComponent(InputComponent);
	}
	SaveRadioSettings();
	StopSources();
	if (Host)
	{
		Host->Destroy();
		Host = nullptr;
	}
	Super::Deinitialize();
}

void UAVAudioSubsystem::CreateSources(UWorld& InWorld)
{
	FActorSpawnParameters SpawnParams;
	SpawnParams.Name = MakeUniqueObjectName(&InWorld, AActor::StaticClass(), TEXT("AV_AudioHost"));
	SpawnParams.ObjectFlags |= RF_Transient;
	SpawnParams.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
	Host = InWorld.SpawnActor<AActor>(AActor::StaticClass(), FTransform::Identity, SpawnParams);
	if (!Host)
	{
		return;
	}
	USceneComponent* Root = NewObject<USceneComponent>(Host, TEXT("Root"));
	Root->SetMobility(EComponentMobility::Movable);
	Host->SetRootComponent(Root);
	Root->RegisterComponent();

	auto Make = [this, Root](auto* Dummy, const TCHAR* Name) {
		using T = std::remove_pointer_t<decltype(Dummy)>;
		T* C = NewObject<T>(Host, Name);
		C->SetupAttachment(Root);
		C->RegisterComponent();
		return C;
	};

	Radio = Make(static_cast<UAVRadioComponent*>(nullptr), TEXT("AV_Radio"));
	int32 SavedChannel = 0;
	float SavedVolume = 0.7f;
	bool bSavedPower = true;
	if (GConfig)
	{
		GConfig->GetInt(ConfigSection, TEXT("Channel"), SavedChannel, GGameUserSettingsIni);
		GConfig->GetFloat(ConfigSection, TEXT("Volume"), SavedVolume, GGameUserSettingsIni);
		GConfig->GetBool(ConfigSection, TEXT("Power"), bSavedPower, GGameUserSettingsIni);
	}
	Radio->SetChannel(SavedChannel);
	Radio->SetVolume(SavedVolume);
	Radio->SetPower(bSavedPower);

	WeatherBed = Make(static_cast<UAVWeatherBedComponent*>(nullptr), TEXT("AV_WeatherBed"));
	Chime = Make(static_cast<UAVChimeComponent*>(nullptr), TEXT("AV_Chime"));
	Engine = Make(static_cast<UAVEngineSoundComponent*>(nullptr), TEXT("AV_Engine"));
	Wormhole = Make(static_cast<UAVWormholeSoundComponent*>(nullptr), TEXT("AV_Wormhole"));
	Water = Make(static_cast<UAVWaterSoundComponent*>(nullptr), TEXT("AV_Water"));
	for (int32 I = 0; I < 3; ++I)
	{
		ThunderPool.Add(Make(static_cast<UAVThunderComponent*>(nullptr), *FString::Printf(TEXT("AV_Thunder%d"), I)));
		ThunderBusyUntil.Add(0.0);
	}
	StartSources();
	LastPublished = GetRadioState();
}

void UAVAudioSubsystem::StartSources()
{
	if (bSourcesStarted || !Host)
	{
		return;
	}
	Radio->Start();
	WeatherBed->Start();
	Chime->Start();
	for (UAVThunderComponent* T : ThunderPool)
	{
		T->Start();
	}
	// The engine starts when a vehicle is piloted.
	bSourcesStarted = true;
}

void UAVAudioSubsystem::StopSources()
{
	if (!bSourcesStarted)
	{
		return;
	}
	for (UAVProceduralSoundComponent* C : TArray<UAVProceduralSoundComponent*>{Radio, WeatherBed, Chime, Engine, Wormhole, Water})
	{
		if (C)
		{
			C->Stop();
		}
	}
	for (UAVThunderComponent* T : ThunderPool)
	{
		if (T)
		{
			T->Stop();
		}
	}
	bSourcesStarted = false;
	bWaterRunning = false;
}

void UAVAudioSubsystem::SaveRadioSettings() const
{
	if (GConfig && Radio)
	{
		GConfig->SetInt(ConfigSection, TEXT("Channel"), Radio->Channel, GGameUserSettingsIni);
		GConfig->SetFloat(ConfigSection, TEXT("Volume"), Radio->Volume, GGameUserSettingsIni);
		GConfig->SetBool(ConfigSection, TEXT("Power"), Radio->bPower, GGameUserSettingsIni);
	}
}

// --- Tick -------------------------------------------------------------------------------------------

void UAVAudioSubsystem::Tick(float DeltaTime)
{
	if (!Host || !Radio)
	{
		return;
	}
	if (CVarAudioEnable.GetValueOnGameThread() == 0)
	{
		StopSources();
		return;
	}
	StartSources();

	InputTimer -= DeltaTime;
	if (InputTimer <= 0.0)
	{
		SetupInput();
		InputTimer = 1.0;
	}
	UpdateListener(DeltaTime);
	UpdateRadio();
	UpdateWeather(DeltaTime);
	UpdateEngine(DeltaTime);
	UpdateWormhole(DeltaTime);
	UpdateThunder();
	UpdateSuitCues();
	UpdateWorldRadios();
	UpdateWater(DeltaTime);

	const FAVRadioState State = GetRadioState();
	if (State.bPower != LastPublished.bPower || State.Channel != LastPublished.Channel || !FMath::IsNearlyEqual(State.Volume, LastPublished.Volume, 0.01f) ||
		FMath::Abs(State.Signal01 - LastPublished.Signal01) > 0.1f)
	{
		PublishRadioState();
	}
	if (CVarAudioDebug.GetValueOnGameThread() != 0)
	{
		DrawDebug();
	}
}

void UAVAudioSubsystem::UpdateListener(float DeltaTime)
{
	UWorld* World = GetWorld();
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(World);
	if (APlayerController* PC = World->GetFirstPlayerController())
	{
		if (PC->PlayerCameraManager)
		{
			ListenerPos = PC->PlayerCameraManager->GetCameraLocation();
		}
	}
	Host->SetActorLocation(ListenerPos);

	FAVListenerContext Context;
	ListenerObject.Reset();
	if (const IAVListenerContextProvider* Provider = Registry ? Registry->Get<IAVListenerContextProvider>() : nullptr)
	{
		Context = Provider->GetListenerContext();
		ListenerObject = Provider->_getUObject();
	}
	ListenerVel = Context.Velocity;
	ListenerSpace = Context.Space;
	CabinSeal = Context.CabinSeal01;

	// Outside air: the environment service at the camera, else the context's density.
	double Gamma = 1.4;
	Reception = 1.0f;
	Interference = 0.0f;
	if (const IAVEnvironmentQuery* Env = Registry ? Registry->Get<IAVEnvironmentQuery>() : nullptr)
	{
		const FAVEnvironmentSample S = Env->QueryEnvironment(ListenerPos);
		OutsideAir.Density = S.AirDensity;
		OutsideAir.Pressure = S.Pressure;
		OutsideAir.TemperatureK = S.Temperature;
		ListenerWind = S.Wind;
		if (const IAVPlanetDescription* Planet = Registry->Get<IAVPlanetDescription>(S.BodyId))
		{
			const FAVPlanetDescriptionInfo& D = Planet->GetPlanetDescription();
			Gamma = D.Atmosphere.HeatCapacityRatio > 1.0 ? D.Atmosphere.HeatCapacityRatio : 1.4;
			Reception = static_cast<float>(FMath::Clamp(D.Radio.Reception, 0.0, 1.0));
			Interference = static_cast<float>(FMath::Clamp(D.Radio.Interference, 0.0, 1.0));
		}
	}
	else
	{
		OutsideAir.Density = Context.ExternalAirDensity;
		OutsideAir.Pressure = EarthSeaLevelPressure * Context.ExternalAirDensity / EarthSeaLevelDensity;
		ListenerWind = FVector::ZeroVector;
	}
	OutsideAir.HeatCapacityRatio = Gamma;

	// Disasters add radio noise: solar storms (whole sunlit side), eruption-column lightning.
	HazardTimer -= DeltaTime;
	if (HazardTimer <= 0.0)
	{
		HazardTimer = 0.25;
		const IAVHazardQuery* Hazards = Registry ? Registry->Get<IAVHazardQuery>() : nullptr;
		HazardInterference = Hazards ? FMath::Clamp(Hazards->QueryHazards(ListenerPos).RadioInterference, 0.0f, 1.0f) : 0.0f;
	}
	Interference = FMath::Max(Interference, HazardInterference);

	ListenerInput In;
	In.Where = PureFromSpace(Context.Space);
	In.CabinSeal01 = Context.CabinSeal01;
	In.Outside = OutsideAir;
	In.bRadioBlackout = Context.bRadioBlackout;
	if (const IAVCockpitBus* Bus = Registry ? Registry->Get<IAVCockpitBus>() : nullptr)
	{
		In.Heating01 = Bus->GetCockpitState().Heating01;
	}
	Mix = ComputeAcousticMix(In);
}

void UAVAudioSubsystem::UpdateRadio()
{
	Radio->SetSpeaker(Mix.RadioLowHz, Mix.RadioHighHz, Mix.RadioDrive);
	Radio->SetConditions(Reception, Interference, Mix.RadioBlackout);

	SyncTimer -= GetWorld()->GetDeltaSeconds();
	if (SyncTimer <= 0.0)
	{
		SyncTimer = 0.5;
		if (const UAVUniversalClockSubsystem* Clock = UAVUniversalClockSubsystem::Get(GetWorld()))
		{
			Radio->SyncBroadcast(Clock->GetUniversalTime(), Clock->GetWarp());
			for (const TWeakObjectPtr<UAVRadioComponent>& W : WorldRadios)
			{
				if (W.IsValid())
				{
					W->SyncBroadcast(Clock->GetUniversalTime(), Clock->GetWarp());
				}
			}
		}
	}
}

void UAVAudioSubsystem::UpdateWeather(float DeltaTime)
{
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(GetWorld());
	WeatherTimer -= DeltaTime;
	if (WeatherTimer <= 0.0)
	{
		WeatherTimer = 0.25;
		if (const IAVWeatherQuery* Weather = Registry ? Registry->Get<IAVWeatherQuery>() : nullptr)
		{
			const FAVWeatherSample W = Weather->QueryWeather(ListenerPos);
			Precipitation = W.Precipitation;
			bSnow = W.PrecipitationType == EAVPrecipitation::Snow;
			WindMs = static_cast<float>(W.Wind.Size() * 0.01);
			Gustiness = W.Gustiness;
			Dust = W.Dust;
		}
		else
		{
			Precipitation = 0.0f;
			bSnow = false;
			WindMs = static_cast<float>(ListenerWind.Size() * 0.01);
			Gustiness = 0.3f;
			Dust = 0.0f;
		}
		if (CVarForceRain.GetValueOnGameThread() >= 0.0f)
		{
			Precipitation = FMath::Clamp(CVarForceRain.GetValueOnGameThread(), 0.0f, 1.0f);
			bSnow = CVarForceSnow.GetValueOnGameThread() != 0;
		}
		if (CVarForceWind.GetValueOnGameThread() >= 0.0f)
		{
			WindMs = CVarForceWind.GetValueOnGameThread();
			Gustiness = 0.6f;
		}
	}

	// Airflow: true airspeed in a piloted cockpit, else the listener's speed through the air.
	double Airspeed = (ToMetres(ListenerVel) - ToMetres(ListenerWind)).Length();
	const IAVCockpitBus* Bus = Registry ? Registry->Get<IAVCockpitBus>() : nullptr;
	if (Bus && ListenerSpace == EAVAcousticSpace::Cockpit)
	{
		Airspeed = Bus->GetCockpitState().TrueAirspeed;
	}
	const float Airflow = static_cast<float>(AirflowLoudness(OutsideAir.Density, Airspeed));

	WeatherBedParams P;
	P.Precipitation = Precipitation;
	P.bSnow = bSnow;
	P.bCanopy = ListenerSpace == EAVAcousticSpace::Cockpit && CabinSeal > 0.5f;
	P.WindMs = WindMs;
	P.Gustiness = Gustiness;
	P.Dust = Dust;
	P.ExternalGain = Mix.ExternalGain;
	P.ExternalLowpassHz = Mix.ExternalLowpassHz;
	P.AirspeedMs = static_cast<float>(Airspeed);
	P.Airflow = ListenerSpace == EAVAcousticSpace::Cockpit ? Airflow * 0.6f : (ListenerSpace == EAVAcousticSpace::Helmet ? Airflow * 0.4f : Airflow);
	const WeatherBedParams& Old = WeatherBed->GetParams();
	const bool bChanged = FMath::Abs(Old.Precipitation - P.Precipitation) > 0.01f || Old.bSnow != P.bSnow || Old.bCanopy != P.bCanopy ||
		FMath::Abs(Old.WindMs - P.WindMs) > 0.2f || FMath::Abs(Old.Gustiness - P.Gustiness) > 0.02f || FMath::Abs(Old.Dust - P.Dust) > 0.01f ||
		FMath::Abs(Old.ExternalGain - P.ExternalGain) > 0.005f || FMath::Abs(Old.ExternalLowpassHz - P.ExternalLowpassHz) > 0.02f * Old.ExternalLowpassHz ||
		FMath::Abs(Old.Airflow - P.Airflow) > 0.01f || FMath::Abs(Old.AirspeedMs - P.AirspeedMs) > 1.0f;
	if (bChanged)
	{
		WeatherBed->SetParams(P);
	}
}

void UAVAudioSubsystem::UpdateEngine(float DeltaTime)
{
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(GetWorld());
	const IAVCockpitBus* Bus = Registry ? Registry->Get<IAVCockpitBus>() : nullptr;
	AActor* Vehicle = Bus ? Cast<AActor>(Bus->_getUObject()) : nullptr;

	bool bRunning = false;
	double Throttle = 0.0;
	if (Vehicle)
	{
		const FAVCockpitState& State = Bus->GetCockpitState();
		bRunning = State.Fuel01 > 0.0;
		Throttle = State.Throttle01;
		if (EngineVehicle.Get() != Vehicle)
		{
			EngineVehicle = Vehicle;
			Engine->AttachToComponent(Vehicle->GetRootComponent(), FAttachmentTransformRules::SnapToTargetNotIncludingScale);
		}
		if (!Engine->IsPlaying())
		{
			Engine->Start();
		}
	}
	Spool.Step(bRunning, Throttle, DeltaTime);

	AActor* Source = Cast<AActor>(EngineVehicle.Get());
	if (!Source || (!Vehicle && Spool.Rpm01 < 0.005))
	{
		if (Engine->IsPlaying())
		{
			Engine->Stop();
		}
		if (!Source)
		{
			EngineVehicle.Reset();
		}
		return;
	}

	EngineParams P;
	P.Rpm01 = static_cast<float>(Spool.Rpm01);
	P.Throttle01 = static_cast<float>(bRunning ? Throttle : 0.0);
	P.bInterior = ListenerObject.Get() == Source && ListenerSpace == EAVAcousticSpace::Cockpit;
	if (P.bInterior)
	{
		P.PitchScale = 1.0f;
		P.Gain = 0.55f * Mix.InteriorGain;
		P.LowpassHz = 20000.0f;
	}
	else
	{
		const AV::DVec3 Wind = ToMetres(ListenerWind);
		const AV::DVec3 SrcPos = ToMetres(Source->GetActorLocation());
		const AV::DVec3 LisPos = ToMetres(ListenerPos);
		const double Dist = (SrcPos - LisPos).Length();
		P.PitchScale = static_cast<float>(DopplerRatio(SrcPos, ToMetres(Source->GetVelocity()) - Wind, LisPos, ToMetres(ListenerVel) - Wind, Mix.SpeedOfSound));
		P.Gain = static_cast<float>(DistanceGain(Dist, 12.0) * Mix.ExternalGain);
		P.LowpassHz = static_cast<float>(FMath::Min(AirAbsorptionCutoffHz(Dist, OutsideAir), static_cast<double>(Mix.ExternalLowpassHz)));
	}
	Engine->SetParams(P);
}

void UAVAudioSubsystem::UpdateWormhole(float DeltaTime)
{
	if (!Wormhole)
	{
		return;
	}
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(GetWorld());
	const IAVCockpitBus* Bus = Registry ? Registry->Get<IAVCockpitBus>() : nullptr;
	WormholeSoundParams P;
	if (Bus)
	{
		const FAVCockpitState& S = Bus->GetCockpitState();
		P.Glow = S.WormholeGlow01;
		P.Swirl = S.WormholeSwirl;
		P.Shake = S.WormholeShake01;
		P.Tunnel = S.WormholeTunnel01;
		P.Flash = S.WormholeFlash01;
	}
	P.bInterior = ListenerSpace == EAVAcousticSpace::Cockpit;
	P.Gain = P.bInterior ? 1.0f : 0.8f;
	const bool bSilent = WormholeSilent(P);
	WormholeSilentSeconds = bSilent ? WormholeSilentSeconds + DeltaTime : 0.0f;
	if (!bSilent && !Wormhole->IsPlaying())
	{
		Wormhole->Start();
	}
	if (Wormhole->IsPlaying())
	{
		Wormhole->SetParams(P);
		if (WormholeSilentSeconds > 10.0f) // the boom's tail is 78 dB down after 9 s
		{
			Wormhole->Stop();
		}
	}
}

void UAVAudioSubsystem::OnLightning(const FAVLightningEvent& Event)
{
	const FVector Dir = (Event.EnginePosition - ListenerPos).GetSafeNormal(UE_SMALL_NUMBER, FVector::ForwardVector);
	QueueThunder(Dir, Event.DistanceM, Event.Energy, Event.bCloudToGround);
}

void UAVAudioSubsystem::OnHazard(const FAVHazardEvent& Event)
{
	if (!GetWorld())
	{
		return;
	}
	const FVector Dir = (Event.EnginePosition - ListenerPos).GetSafeNormal(UE_SMALL_NUMBER, FVector::ForwardVector);
	if (Event.Phase == EAVHazardPhase::Impulse)
	{
		// Meteor impacts and eruption blasts: a pressure wave through the air, like a close strike
		// (delayed by distance, darkened by air absorption, silent in vacuum).
		QueueThunder(Dir, Event.DistanceM, Event.Energy, true);
		return;
	}
	if (Event.Phase == EAVHazardPhase::Onset && Event.Kind == EAVHazardKind::Quake)
	{
		const AV::Audio::ThunderPlan Plan = AV::Audio::PlanQuakeRumble(Event.Energy, Event.Seconds);
		if (Plan.DelaySeconds < 0.0)
		{
			return;
		}
		if (PendingThunder.Num() >= 8)
		{
			PendingThunder.RemoveAt(0);
		}
		FPendingThunder T;
		T.FireTime = GetWorld()->GetTimeSeconds();
		T.Direction = FVector(0.0, 0.0, -1.0); // from below
		T.Plan = Plan;
		T.Seed = ++ThunderCounter * 7919ull + Event.EventId;
		T.bGroundBorne = true;
		PendingThunder.Add(T);
	}
}

void UAVAudioSubsystem::UpdateFalls(WaterSoundParams& P)
{
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(GetWorld());
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(GetWorld());
	const IAVPlanetSurface* Surface = Registry ? Registry->Get<IAVPlanetSurface>() : nullptr;
	if (!Frames || !Surface || !Surface->HasSolidSurface())
	{
		return;
	}
	const AV::DVec3 Here = Frames->EngineToFrameLocal(ListenerPos);
	const FVector3d At(Here.X, Here.Y, Here.Z);
	if (bFallsInFlight && FallsQuery.IsCompleted())
	{
		Falls = MoveTemp(FallsQuery.GetResult());
		bFallsInFlight = false;
	}
	if (!bFallsInFlight && (FallsBody != Surface->GetBodyId() || (At - FallsAskedAt).Size() > 500.0))
	{
		if (FallsBody != Surface->GetBodyId())
		{
			Falls.Reset();
		}
		FallsBody = Surface->GetBodyId();
		FallsAskedAt = At;
		bFallsInFlight = true;
		FallsQuery = UE::Tasks::Launch(UE_SOURCE_LOCATION, [Surface, At]()
		{
			TArray<FFall> Out;
			TArray<FAVValley> Valleys;
			Surface->GetValleys(At, 4000.0, Valleys);
			for (const FAVValley& V : Valleys)
			{
				for (int32 I = 1; I < V.Stream.Num(); ++I)
				{
					const int32 Lip = I - 1;
					while (I < V.Stream.Num() && V.Stream[I].bFalling)
					{
						++I;
					}
					const double Drop = V.Stream[Lip].Position.Size() - V.Stream[I - 1].Position.Size();
					if (Drop > 3.0)
					{
						Out.Add({(V.Stream[Lip].Position + V.Stream[I - 1].Position) * 0.5, Drop});
					}
				}
			}
			return Out;
		}, UE::Tasks::ETaskPriority::BackgroundNormal);
	}
	// All drops together: powers add up, the direction follows the loudest.
	double Power = 0.0, Weighted = 0.0, Nearest = 1.0e9;
	const APlayerController* PC = GetWorld()->GetFirstPlayerController();
	const FVector Right = PC && PC->PlayerCameraManager ? PC->PlayerCameraManager->GetCameraRotation().Quaternion().GetRightVector() : FVector::RightVector;
	for (const FFall& F : Falls)
	{
		const FVector Offset = Frames->FrameLocalToEngine(AV::DVec3{F.Middle.X, F.Middle.Y, F.Middle.Z}) - ListenerPos;
		const double Distance = FMath::Max(Offset.Size() * 0.01 - 0.4 * F.Drop, 1.0);
		const double Gain = DistanceGain(Distance, 6.0 + 0.4 * F.Drop);
		Power += Gain * Gain;
		Weighted += Gain * Gain * (Offset.GetSafeNormal() | Right);
		Nearest = FMath::Min(Nearest, Distance);
	}
	if (Power < 1.0e-7)
	{
		return;
	}
	P.Falls = static_cast<float>(FMath::Min(FMath::Sqrt(Power), 1.0) * 0.6 * Mix.ExternalGain);
	P.FallsPan = static_cast<float>(Weighted / Power);
	P.FallsLowpassHz = FMath::Min(Mix.ExternalLowpassHz, static_cast<float>(AirAbsorptionCutoffHz(Nearest, OutsideAir)));
}

void UAVAudioSubsystem::UpdateWater(float DeltaTime)
{
	if (!Water)
	{
		return;
	}
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(GetWorld());
	const IAVWaterQuery* WaterQuery = Registry ? Registry->Get<IAVWaterQuery>() : nullptr;
	FAVWaterSample Sample;
	if (WaterQuery)
	{
		Sample = WaterQuery->QueryWater(ListenerPos);
	}
	WaterDepthM = Sample.bHasWater ? static_cast<float>(Sample.Depth) : -1000.0f;

	const bool bUnder = ListenerSpace == EAVAcousticSpace::Underwater;
	// Near the surface (eyes within ~1.5 m) while moving: churn and slosh.
	const float Speed = static_cast<float>(ListenerVel.Size() * 0.01);
	const bool bAtSurface = Sample.bHasWater && !bUnder && WaterDepthM > -1.5f && ListenerSpace != EAVAcousticSpace::Cockpit;
	WaterSoundParams P;
	UpdateFalls(P);
	const bool bWanted = bUnder || bAtSurface || P.Falls > 0.002f || (bWaterRunning && Water->GetParams().Submerged > 0.02f);
	if (bWanted)
	{
		WaterIdleSeconds = 0.0f;
		if (!bWaterRunning)
		{
			Water->Start();
			bWaterRunning = true;
		}
	}
	else if (bWaterRunning)
	{
		// Let splashes and bubble tails ring out before stopping.
		WaterIdleSeconds += DeltaTime;
		if (WaterIdleSeconds > 4.0f)
		{
			Water->Stop();
			bWaterRunning = false;
		}
	}
	if (!bWaterRunning)
	{
		return;
	}

	P.Submerged = bUnder ? 1.0f : 0.0f;
	P.DepthM = FMath::Max(WaterDepthM, 0.0f);
	P.Slosh = bAtSurface ? FMath::Clamp(Speed / 1.6f, 0.0f, 1.0f) * FMath::Clamp(1.0f - (-WaterDepthM) / 1.5f, 0.0f, 1.0f) : 0.0f;
	P.Exertion = FMath::Clamp(1.0f + Speed / 1.6f, 1.0f, 2.4f);
	P.bRegulator = false;
	if (const IAVSuitTelemetry* Suit = Registry ? Registry->Get<IAVSuitTelemetry>() : nullptr)
	{
		const FAVSuitReadout R = Suit->GetSuitReadout();
		P.bRegulator = bUnder && R.bHelmetSealed;
		if (R.bSubmerged)
		{
			P.DepthM = FMath::Max(P.DepthM, R.DepthM);
		}
	}
	P.MasterGain = 0.9f;
	const WaterSoundParams& Old = Water->GetParams();
	if (FMath::Abs(Old.Submerged - P.Submerged) > 0.01f || FMath::Abs(Old.DepthM - P.DepthM) > 0.25f || FMath::Abs(Old.Slosh - P.Slosh) > 0.03f ||
		FMath::Abs(Old.Falls - P.Falls) > 0.01f || (P.Falls > 0.0f) != (Old.Falls > 0.0f) || FMath::Abs(Old.FallsPan - P.FallsPan) > 0.04f ||
		FMath::Abs(Old.FallsLowpassHz - P.FallsLowpassHz) > 0.05f * Old.FallsLowpassHz || Old.bRegulator != P.bRegulator || FMath::Abs(Old.Exertion - P.Exertion) > 0.05f)
	{
		Water->SetParams(P);
	}
}

void UAVAudioSubsystem::OnWaterSplash(const FAVWaterSplashEvent& Event)
{
	if (!Water || CVarAudioEnable.GetValueOnGameThread() == 0)
	{
		return;
	}
	const bool bUnder = ListenerSpace == EAVAcousticSpace::Underwater;
	const FVector Offset = Event.EnginePosition - ListenerPos;
	const double DistanceM = Offset.Size() * 0.01;
	SplashSound S;
	S.Energy01 = Event.Energy01;
	S.bEntering = Event.bEntering;
	S.bHeardUnderwater = bUnder;
	if (bUnder)
	{
		// Water carries sound far (spherical spreading only); the splash itself is a muffled thump.
		S.Gain = static_cast<float>(FMath::Clamp(DistanceGain(DistanceM, 6.0), 0.0, 1.0)) * 0.9f;
		S.LowpassHz = 900.0f;
	}
	else
	{
		S.Gain = static_cast<float>(FMath::Clamp(DistanceGain(DistanceM, 4.0) * Mix.ExternalGain, 0.0, 1.0));
		S.LowpassHz = FMath::Min(Mix.ExternalLowpassHz, static_cast<float>(AirAbsorptionCutoffHz(DistanceM, OutsideAir)));
	}
	S.Gain *= 0.4f + 0.6f * FMath::Clamp(Event.Energy01, 0.0f, 1.0f);
	if (S.Gain < 0.003f)
	{
		return;
	}
	// Pan from the camera's right vector.
	if (APlayerController* PC = GetWorld() ? GetWorld()->GetFirstPlayerController() : nullptr)
	{
		if (PC->PlayerCameraManager && DistanceM > 0.5)
		{
			const FVector Right = PC->PlayerCameraManager->GetCameraRotation().Quaternion().GetRightVector();
			S.Pan = static_cast<float>(FVector::DotProduct(Offset.GetSafeNormal(), Right));
		}
	}
	if (!bWaterRunning)
	{
		Water->Start();
		bWaterRunning = true;
		WaterIdleSeconds = 0.0f;
	}
	Water->TriggerSplash(S);
}

void UAVAudioSubsystem::QueueThunder(const FVector& Direction, double DistanceM, float Energy01, bool bCloudToGround)
{
	const ThunderPlan Plan = PlanThunder(DistanceM, Energy01, bCloudToGround, OutsideAir);
	if (Plan.DelaySeconds < 0.0 || Plan.Gain < 0.002f || !GetWorld())
	{
		return; // no air to carry it, or too far to hear
	}
	if (PendingThunder.Num() >= 8)
	{
		PendingThunder.RemoveAt(0);
	}
	FPendingThunder T;
	T.FireTime = GetWorld()->GetTimeSeconds() + Plan.DelaySeconds;
	T.Direction = Direction.GetSafeNormal(UE_SMALL_NUMBER, FVector::ForwardVector);
	T.Plan = Plan;
	T.Seed = ++ThunderCounter * 7919ull + static_cast<uint64>(DistanceM);
	PendingThunder.Add(T);
}

void UAVAudioSubsystem::UpdateThunder()
{
	const double Now = GetWorld()->GetTimeSeconds();
	for (int32 I = PendingThunder.Num() - 1; I >= 0; --I)
	{
		const FPendingThunder& T = PendingThunder[I];
		if (T.FireTime > Now)
		{
			continue;
		}
		int32 Slot = INDEX_NONE;
		for (int32 S = 0; S < ThunderPool.Num(); ++S)
		{
			if (ThunderBusyUntil[S] <= Now)
			{
				Slot = S;
				break;
			}
		}
		if (Slot == INDEX_NONE)
		{
			continue; // all voices rumbling: try again next frame
		}
		UAVThunderComponent* C = ThunderPool[Slot];
		C->SetRelativeLocation(T.Direction * 3000.0); // a proxy 30 m away: direction only
		ThunderParams P;
		P.DurationSeconds = T.Plan.DurationSeconds;
		// The enclosure at arrival time, not at the flash. Ground-borne rumble reaches a seated or
		// standing listener through the structure, even with no outside air.
		P.Gain = T.Plan.Gain * (T.bGroundBorne ? FMath::Max(Mix.ExternalGain, 0.6f) : Mix.ExternalGain);
		P.LowpassHz = FMath::Min(T.Plan.LowpassHz, Mix.ExternalLowpassHz);
		P.Crack = T.Plan.Crack;
		P.Seed = T.Seed;
		if (!C->IsPlaying())
		{
			C->Start();
		}
		C->Trigger(P);
		ThunderBusyUntil[Slot] = Now + P.DurationSeconds + 1.6;
		PendingThunder.RemoveAt(I);
	}
}

void UAVAudioSubsystem::UpdateSuitCues()
{
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(GetWorld());
	const IAVSuitTelemetry* Suit = Registry ? Registry->Get<IAVSuitTelemetry>() : nullptr;
	if (!Suit)
	{
		return;
	}
	const FAVSuitReadout R = Suit->GetSuitReadout();
	if ((R.bO2Warning && !bLastO2Warning) || (R.bTemperatureWarning && !bLastTempWarning))
	{
		TriggerChime();
	}
	if (R.bDepthWarning && !bLastDepthWarning)
	{
		TriggerChime();
	}
	bLastDepthWarning = R.bDepthWarning;
	bLastO2Warning = R.bO2Warning;
	bLastTempWarning = R.bTemperatureWarning;
}

void UAVAudioSubsystem::TriggerChime(float Gain)
{
	if (Chime)
	{
		Chime->Trigger(Gain);
	}
}

void UAVAudioSubsystem::RegisterWorldRadio(UAVRadioComponent* WorldRadio)
{
	if (WorldRadio)
	{
		WorldRadios.AddUnique(WorldRadio);
	}
}

void UAVAudioSubsystem::UnregisterWorldRadio(UAVRadioComponent* WorldRadio)
{
	WorldRadios.Remove(WorldRadio);
}

void UAVAudioSubsystem::UpdateWorldRadios()
{
	WorldRadios.RemoveAll([](const TWeakObjectPtr<UAVRadioComponent>& W) { return !W.IsValid(); });
	for (const TWeakObjectPtr<UAVRadioComponent>& W : WorldRadios)
	{
		const double Dist = FVector::Dist(W->GetComponentLocation(), ListenerPos) * 0.01;
		const double Gain = DistanceGain(Dist, 2.0) * Mix.ExternalGain;
		const double Lp = FMath::Min(AirAbsorptionCutoffHz(Dist, OutsideAir), static_cast<double>(Mix.ExternalLowpassHz));
		W->SetPath(static_cast<float>(Gain), static_cast<float>(Lp));
		W->SetConditions(Reception, Interference, 0.0f);
	}
}

// --- Radio control ----------------------------------------------------------------------------------

FAVRadioState UAVAudioSubsystem::GetRadioState() const
{
	FAVRadioState S;
	S.NumChannels = UAVRadioComponent::GetNumChannels();
	S.ReferencePitchHz = static_cast<float>(A4Hz432);
	if (Radio)
	{
		S.bPower = Radio->bPower;
		S.Channel = Radio->Channel;
		S.Volume = Radio->Volume;
		S.Signal01 = Radio->GetSignal01();
		S.ChannelName = UAVRadioComponent::GetChannelName(S.Channel);
		S.Tagline = UAVRadioComponent::GetChannelTagline(S.Channel);
	}
	return S;
}

FString UAVAudioSubsystem::GetRadioChannelName(int32 Channel) const
{
	return UAVRadioComponent::GetChannelName(Channel);
}

FString UAVAudioSubsystem::GetRadioChannelTagline(int32 Channel) const
{
	return UAVRadioComponent::GetChannelTagline(Channel);
}

void UAVAudioSubsystem::SetRadioPower(bool bOn)
{
	if (Radio)
	{
		Radio->SetPower(bOn);
		ShowRadioToast();
		SaveRadioSettings();
	}
}

void UAVAudioSubsystem::TuneRadio(int32 Channel)
{
	if (Radio)
	{
		if (!Radio->bPower)
		{
			Radio->SetPower(true);
		}
		Radio->SetChannel(Channel);
		ShowRadioToast();
		SaveRadioSettings();
	}
}

void UAVAudioSubsystem::StepRadioChannel(int32 Delta)
{
	if (Radio)
	{
		TuneRadio(Radio->Channel + Delta);
	}
}

void UAVAudioSubsystem::SetRadioVolume(float Volume01)
{
	if (Radio)
	{
		Radio->SetVolume(Volume01);
		ShowRadioToast();
		SaveRadioSettings();
	}
}

void UAVAudioSubsystem::PublishRadioState()
{
	LastPublished = GetRadioState();
	if (UAVEventBus* Bus = UAVEventBus::Get(GetWorld()))
	{
		FAVRadioStateEvent E;
		E.State = LastPublished;
		Bus->Publish(E);
	}
}

void UAVAudioSubsystem::ShowRadioToast() const
{
	if (!GEngine || CVarRadioToast.GetValueOnGameThread() == 0)
	{
		return;
	}
	const FAVRadioState S = GetRadioState();
	const FString Text = S.bPower
		? FString::Printf(TEXT("432 Hz Radio  |  CH %d  %s  |  %s  |  vol %d%%"), S.Channel + 1, *S.ChannelName, *S.Tagline, FMath::RoundToInt(S.Volume * 100.0f))
		: FString(TEXT("432 Hz Radio  |  off"));
	GEngine->AddOnScreenDebugMessage(static_cast<uint64>(0xA432), 3.0f, FColor(150, 220, 255), Text);
}

void UAVAudioSubsystem::DrawDebug() const
{
	if (!GEngine)
	{
		return;
	}
	static const TCHAR* SpaceNames[] = {TEXT("Helmet"), TEXT("Cockpit"), TEXT("OpenAir"), TEXT("Underwater")};
	const FString Lines = FString::Printf(
		TEXT("AVAudio  space %s seal %.2f | air %.4f kg/m3 %.0f Pa c=%.0f m/s | ext gain %.2f lp %.0f Hz | interior %.1f\n")
		TEXT("radio CH%d %s vol %.2f signal %.2f blackout %.2f band %.0f-%.0f Hz\n")
		TEXT("weather rain %.2f%s wind %.1f m/s gust %.2f dust %.2f | engine rpm %.2f | thunder pending %d | water %s depth %.1f m"),
		SpaceNames[FMath::Clamp(static_cast<int32>(ListenerSpace), 0, 3)], CabinSeal, OutsideAir.Density, OutsideAir.Pressure, Mix.SpeedOfSound,
		Mix.ExternalGain, Mix.ExternalLowpassHz, Mix.InteriorGain,
		Radio->Channel + 1, *UAVRadioComponent::GetChannelName(Radio->Channel), Radio->Volume, Radio->GetSignal01(), Mix.RadioBlackout, Mix.RadioLowHz, Mix.RadioHighHz,
		Precipitation, bSnow ? TEXT(" (snow)") : TEXT(""), WindMs, Gustiness, Dust, Spool.Rpm01, PendingThunder.Num(), bWaterRunning ? TEXT("on") : TEXT("off"), WaterDepthM);
	GEngine->AddOnScreenDebugMessage(static_cast<uint64>(0xA433), 0.0f, FColor(200, 255, 200), Lines);
}

// --- Input --------------------------------------------------------------------------------------------

void UAVAudioSubsystem::SetupInput()
{
	UWorld* World = GetWorld();
	APlayerController* PC = World ? World->GetFirstPlayerController() : nullptr;
	ULocalPlayer* LP = PC ? PC->GetLocalPlayer() : nullptr;
	if (!LP)
	{
		return;
	}
	if (!MappingContext)
	{
		MappingContext = NewObject<UInputMappingContext>(this, TEXT("IMC_AVRadio"));
		auto AddAction = [this](const TCHAR* Name, std::initializer_list<FKey> Keys) {
			UInputAction* A = NewObject<UInputAction>(this, Name);
			A->ValueType = EInputActionValueType::Boolean;
			for (const FKey& K : Keys)
			{
				MappingContext->MapKey(A, K);
			}
			Actions.Add(A);
			return A;
		};
		AddAction(TEXT("IA_RadioPower"), {EKeys::R, EKeys::Gamepad_DPad_Up});
		// Brackets, not , and . : those are time warp in every vehicle (playtest: changing channel also warped).
		AddAction(TEXT("IA_RadioNext"), {EKeys::RightBracket, EKeys::Gamepad_DPad_Right});
		AddAction(TEXT("IA_RadioPrev"), {EKeys::LeftBracket, EKeys::Gamepad_DPad_Left});
		AddAction(TEXT("IA_RadioVolumeUp"), {EKeys::Equals});
		AddAction(TEXT("IA_RadioVolumeDown"), {EKeys::Hyphen});
	}
	if (UEnhancedInputLocalPlayerSubsystem* Input = LP->GetSubsystem<UEnhancedInputLocalPlayerSubsystem>())
	{
		// Re-added if anyone cleared all mappings (pawn changes do).
		if (!Input->HasMappingContext(MappingContext))
		{
			Input->AddMappingContext(MappingContext, 5);
		}
	}
	if (InputController.Get() != PC)
	{
		if (InputController.IsValid() && InputComponent)
		{
			InputController->PopInputComponent(InputComponent);
		}
		if (!InputComponent)
		{
			InputComponent = NewObject<UEnhancedInputComponent>(Host, TEXT("AV_RadioInput"));
			InputComponent->Priority = 5;
			InputComponent->BindAction(Actions[0], ETriggerEvent::Started, this, &UAVAudioSubsystem::HandleRadioPower);
			InputComponent->BindAction(Actions[1], ETriggerEvent::Started, this, &UAVAudioSubsystem::HandleRadioNext);
			InputComponent->BindAction(Actions[2], ETriggerEvent::Started, this, &UAVAudioSubsystem::HandleRadioPrev);
			InputComponent->BindAction(Actions[3], ETriggerEvent::Started, this, &UAVAudioSubsystem::HandleVolumeUp);
			InputComponent->BindAction(Actions[4], ETriggerEvent::Started, this, &UAVAudioSubsystem::HandleVolumeDown);
		}
		PC->PushInputComponent(InputComponent);
		InputController = PC;
	}
}

void UAVAudioSubsystem::HandleRadioPower() { SetRadioPower(!(Radio && Radio->bPower)); }
void UAVAudioSubsystem::HandleRadioNext() { StepRadioChannel(1); }
void UAVAudioSubsystem::HandleRadioPrev() { StepRadioChannel(-1); }
void UAVAudioSubsystem::HandleVolumeUp() { SetRadioVolume((Radio ? Radio->Volume : 0.7f) + 0.1f); }
void UAVAudioSubsystem::HandleVolumeDown() { SetRadioVolume((Radio ? Radio->Volume : 0.7f) - 0.1f); }
