// Copyright AetherVoxel. All rights reserved.
//
// UAVAudioSubsystem — the per-world audio director.
//
// Every frame it
//   1. finds the listener (camera position, IAVListenerContextProvider for the acoustic space,
//      IAVEnvironmentQuery for the outside air, IAVPlanetDescription for gamma and radio conditions),
//   2. evaluates AV::Audio::ComputeAcousticMix once (thin air, vacuum, cabin seal, helmet,
//      plasma blackout),
//   3. drives every source from that one mix:
//        radio        speaker band, reception, blackout; broadcast kept on universal time
//        weather bed  IAVWeatherQuery at the camera (4 Hz): rain/snow/wind/dust, canopy patter,
//                     airflow from airspeed and density
//        thunder      FAVLightningEvent -> delayed by distance / local speed of sound, darkened
//                     and quietened by distance and the enclosure
//        engine       the possessed vehicle's IAVCockpitBus: spool model, interior or exterior
//                     colour, Doppler from relative velocity
//        chime        suit warnings (IAVSuitTelemetry) on their rising edge
//        water        IAVWaterQuery at the camera: underwater rumble, regulator bubbles, slosh,
//                     FAVWaterSplashEvent splashes (thump when heard under water)
//
// It implements IAVRadioControl for AVUI and cockpit controls and publishes FAVRadioStateEvent.
// Default controls (Enhanced Input, built at runtime): R radio power, . / , next / previous
// channel, = / - volume; gamepad D-pad up power, left/right channel.
//
// Console: AV.Radio.Power 0|1, AV.Radio.Channel N, AV.Radio.Next, AV.Radio.Prev, AV.Radio.Volume V,
//          AV.Audio.Enable, AV.Audio.Debug, AV.Audio.TestThunder <metres>, AV.Audio.ForceRain,
//          AV.Audio.ForceWind, AV.Audio.Chime.

#pragma once

#include "CoreMinimal.h"
#include "Subsystems/WorldSubsystem.h"
#include "AVCoreTypes.h"
#include "Contracts/AVRadioControl.h"
#include "Events/AVEventBus.h"
#include "Pure/AVAcoustics.h"
#include "Pure/AVWaterSound.h"
#include "Tasks/Task.h"

#include "AVAudioSubsystem.generated.h"

class AActor;
class APlayerController;
class UAVChimeComponent;
class UAVEngineSoundComponent;
class UAVRadioComponent;
class UAVThunderComponent;
class UAVWeatherBedComponent;
class UAVWaterSoundComponent;
class UAVWormholeSoundComponent;
class UEnhancedInputComponent;
class UInputAction;
class UInputMappingContext;
struct FAVLightningEvent;
struct FAVHazardEvent;
struct FAVWaterSplashEvent;

UCLASS()
class AVAUDIO_API UAVAudioSubsystem final : public UTickableWorldSubsystem, public IAVRadioControl
{
	GENERATED_BODY()

public:
	static UAVAudioSubsystem* Get(const UObject* WorldContext);

	// UWorldSubsystem
	virtual bool DoesSupportWorldType(const EWorldType::Type WorldType) const override;
	virtual void OnWorldBeginPlay(UWorld& InWorld) override;
	virtual void Deinitialize() override;
	virtual void Tick(float DeltaTime) override;
	virtual TStatId GetStatId() const override;

	// IAVRadioControl
	virtual FAVRadioState GetRadioState() const override;
	virtual void SetRadioPower(bool bOn) override;
	virtual void TuneRadio(int32 Channel) override;
	virtual void StepRadioChannel(int32 Delta) override;
	virtual void SetRadioVolume(float Volume01) override;
	virtual FString GetRadioChannelName(int32 Channel) const override;
	virtual FString GetRadioChannelTagline(int32 Channel) const override;

	/** The acoustic mix evaluated this frame (debug, tests). */
	const AV::Audio::AcousticMix& GetAcousticMix() const { return Mix; }
	const AV::Audio::AirState& GetOutsideAir() const { return OutsideAir; }

	/** Schedule thunder for a strike at DistanceM along Direction (engine axes) from the camera. */
	void QueueThunder(const FVector& Direction, double DistanceM, float Energy01, bool bCloudToGround);
	void TriggerChime(float Gain = 0.6f);

	UAVRadioComponent* GetRadio() const { return Radio; }

	/** Radios placed in the world (UAVRadioComponent::bWorldRadio) register here to be heard through the air. */
	void RegisterWorldRadio(UAVRadioComponent* WorldRadio);
	void UnregisterWorldRadio(UAVRadioComponent* WorldRadio);

private:
	struct FPendingThunder
	{
		double FireTime = 0.0;
		FVector Direction = FVector::ForwardVector;
		AV::Audio::ThunderPlan Plan;
		uint64 Seed = 0;
		/** Quake rumble: heard by contact through the floor, so the outside-air gain does not mute it. */
		bool bGroundBorne = false;
	};

	void CreateSources(UWorld& InWorld);
	void SetupInput();
	void StartSources();
	void StopSources();
	void SaveRadioSettings() const;
	void UpdateListener(float DeltaTime);
	void UpdateRadio();
	void UpdateWeather(float DeltaTime);
	void UpdateEngine(float DeltaTime);
	void UpdateWormhole(float DeltaTime);
	void UpdateThunder();
	void UpdateSuitCues();
	void UpdateWorldRadios();
	void UpdateWater(float DeltaTime);
	void DrawDebug() const;
	void PublishRadioState();
	void ShowRadioToast() const;
	void OnLightning(const FAVLightningEvent& Event);
	/** Disasters (AVRender hazards): quake rumble, eruption blasts and meteor impacts. */
	void OnHazard(const FAVHazardEvent& Event);
	void OnWaterSplash(const FAVWaterSplashEvent& Event);

	// Input handlers
	void HandleRadioPower();
	void HandleRadioNext();
	void HandleRadioPrev();
	void HandleVolumeUp();
	void HandleVolumeDown();

	UPROPERTY() TObjectPtr<AActor> Host;
	UPROPERTY() TObjectPtr<UAVRadioComponent> Radio;
	UPROPERTY() TObjectPtr<UAVWeatherBedComponent> WeatherBed;
	UPROPERTY() TObjectPtr<UAVChimeComponent> Chime;
	UPROPERTY() TObjectPtr<UAVEngineSoundComponent> Engine;
	/** Runs only around a wormhole jump; stops once its reverb tail has rung out. */
	UPROPERTY() TObjectPtr<UAVWormholeSoundComponent> Wormhole;
	float WormholeSilentSeconds = 0.0f;
	/** Runs only while the listener is in or near water. */
	UPROPERTY() TObjectPtr<UAVWaterSoundComponent> Water;
	float WaterIdleSeconds = 0.0f;

	/** The falls near the listener: middle of each drop (frame-local m) and its height (m). */
	struct FFall
	{
		FVector3d Middle;
		double Drop = 0.0;
	};
	void UpdateFalls(AV::Audio::WaterSoundParams& P);
	UE::Tasks::TTask<TArray<FFall>> FallsQuery;
	TArray<FFall> Falls;
	FVector3d FallsAskedAt = FVector3d::ZeroVector;
	FName FallsBody;
	bool bFallsInFlight = false;
	bool bWaterRunning = false;
	float WaterDepthM = -1000.0f;
	bool bLastDepthWarning = false;
	FAVEventHandle SplashHandle;
	UPROPERTY() TArray<TObjectPtr<UAVThunderComponent>> ThunderPool;
	TArray<double> ThunderBusyUntil;

	UPROPERTY() TObjectPtr<UEnhancedInputComponent> InputComponent;
	UPROPERTY() TObjectPtr<UInputMappingContext> MappingContext;
	UPROPERTY() TArray<TObjectPtr<UInputAction>> Actions;
	TWeakObjectPtr<APlayerController> InputController;

	TWeakObjectPtr<UObject> EngineVehicle;
	AV::Audio::EngineSpool Spool;

	TArray<TWeakObjectPtr<UAVRadioComponent>> WorldRadios;
	TArray<FPendingThunder> PendingThunder;
	FAVEventHandle LightningHandle;
	FAVEventHandle HazardHandle;

	// Listener state, refreshed every tick.
	FVector ListenerPos = FVector::ZeroVector;
	FVector ListenerVel = FVector::ZeroVector;
	FVector ListenerWind = FVector::ZeroVector;
	TWeakObjectPtr<UObject> ListenerObject;
	EAVAcousticSpace ListenerSpace = EAVAcousticSpace::OpenAir;
	float CabinSeal = 0.0f;
	float Reception = 1.0f;
	float Interference = 0.0f;
	/** Radio noise from disasters (solar storms, eruption lightning), refreshed at 4 Hz. */
	float HazardInterference = 0.0f;
	double HazardTimer = 0.0;
	AV::Audio::AirState OutsideAir;
	AV::Audio::AcousticMix Mix;

	double WeatherTimer = 0.0;
	double SyncTimer = 0.0;
	double InputTimer = 0.0;
	float Precipitation = 0.0f;
	bool bSnow = false;
	float WindMs = 0.0f;
	float Gustiness = 0.0f;
	float Dust = 0.0f;
	bool bLastO2Warning = false;
	bool bLastTempWarning = false;
	bool bSourcesStarted = false;
	uint64 ThunderCounter = 0;
	FAVRadioState LastPublished;
};
