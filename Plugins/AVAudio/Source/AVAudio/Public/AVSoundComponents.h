// Copyright AetherVoxel. All rights reserved.
//
// AVSoundComponents.h — synth components that host AVAudio's pure generators.
//
// Threading
//   * Init() runs on the game thread before playback and builds the generator.
//   * OnGenerateAudio() runs on the audio render thread and only touches the generator.
//   * Every game-thread change is posted with SynthCommand (executed on the render thread
//     between buffers), carrying a copy of the parameters. The generator is shared-owned, so a
//     command queued just before the component dies cannot touch freed memory.
//
// Spatialisation: Unreal only places mono sources in 3D (no distance attenuation: gain,
// filtering and Doppler come from AVAcoustics so they follow the planet's air). Stereo sources
// (radio on the suit, weather bed) play 2D.

#pragma once

#include "CoreMinimal.h"
#include "Components/SynthComponent.h"
#include "Pure/AVAmbience.h"
#include "Pure/AVRadioSynth.h"
#include "Pure/AVWaterSound.h"
#include "Pure/AVWormholeSound.h"

#include <atomic>

#include "AVSoundComponents.generated.h"

UCLASS(Abstract, ClassGroup = AetherVoxel)
class AVAUDIO_API UAVProceduralSoundComponent : public USynthComponent
{
	GENERATED_BODY()

public:
	UAVProceduralSoundComponent(const FObjectInitializer& ObjectInitializer);

	/** Mono + 3D at the component (true), or stereo 2D (false). Call before the first Start(). */
	void SetSpatial(bool bInSpatial);
	bool IsSpatial() const { return bSpatial; }

	/** Output sample rate chosen by the mixer (valid after the first Start()). */
	int32 GetGeneratorSampleRate() const { return GeneratorSampleRate; }

protected:
	virtual bool Init(int32& SampleRate) override;
	virtual int32 OnGenerateAudio(float* OutAudio, int32 NumSamples) override;

	/** Build the generator (game thread, before playback). */
	virtual TSharedPtr<AV::Audio::IGenerator, ESPMode::ThreadSafe> CreateGenerator(int32 SampleRate);
	/** Called on the render thread after each buffer. */
	virtual void OnRendered() {}

	/** Run Fn(Generator) on the audio render thread. */
	template <typename TGen, typename TFn>
	void Post(TFn&& Fn)
	{
		if (!Generator.IsValid())
		{
			return;
		}
		TSharedPtr<AV::Audio::IGenerator, ESPMode::ThreadSafe> G = Generator;
		SynthCommand([G, Fn = MoveTemp(Fn)]() mutable { Fn(static_cast<TGen&>(*G)); });
	}

	TSharedPtr<AV::Audio::IGenerator, ESPMode::ThreadSafe> Generator;
	int32 GeneratorSampleRate = 0;
	bool bSpatial = false;
};

/**
 * A 432 Hz radio receiver. As the player's suit/cockpit radio it plays 2D through the speaker
 * band of the current acoustic space; placed in the world (bWorldRadio) it is a mono 3D source
 * that the audio subsystem attenuates through the air like any other.
 */
UCLASS(ClassGroup = AetherVoxel, meta = (BlueprintSpawnableComponent))
class AVAUDIO_API UAVRadioComponent : public UAVProceduralSoundComponent
{
	GENERATED_BODY()

public:
	UAVRadioComponent(const FObjectInitializer& ObjectInitializer);

	/** Shared by every radio in the universe so all of them carry the same broadcast. */
	UPROPERTY(EditAnywhere, Category = "AetherVoxel|Radio")
	int32 BroadcastSeed = 432;

	/** A radio placed in the world (heard through the air) rather than the player's own. */
	UPROPERTY(EditAnywhere, Category = "AetherVoxel|Radio")
	bool bWorldRadio = false;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Radio")
	int32 Channel = 0;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Radio", meta = (ClampMin = "0", ClampMax = "1"))
	float Volume = 0.7f;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Radio")
	bool bPower = true;

	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Radio") void SetChannel(int32 NewChannel);
	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Radio") void StepChannel(int32 Delta);
	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Radio") void SetPower(bool bOn);
	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Radio") void SetVolume(float NewVolume);

	UFUNCTION(BlueprintPure, Category = "AetherVoxel|Radio") static int32 GetNumChannels();
	UFUNCTION(BlueprintPure, Category = "AetherVoxel|Radio") static FString GetChannelName(int32 Index);
	UFUNCTION(BlueprintPure, Category = "AetherVoxel|Radio") static FString GetChannelTagline(int32 Index);

	/** Reception, interference and blackout (from the planet and the acoustic model). */
	void SetConditions(float Reception01, float Interference01, float Blackout01);
	/** The speaker it plays through (AV::Audio::AcousticMix radio band). */
	void SetSpeaker(float LowHz, float HighHz, float Drive);
	/** Air path for world radios: gain and low-pass. */
	void SetPath(float Gain, float LowpassHz);

	/**
	 * Keep the broadcast on universal time. Call every few frames with the clock; jumps (first
	 * start, time warp ended, save loaded) resync with a burst of static. While warping the radio
	 * keeps playing at normal speed.
	 */
	void SyncBroadcast(double UniversalTime, double Warp);

	/** Seconds the receiver is ahead (+) or behind (-) universal time, measured at the last buffer. */
	double GetBroadcastDrift(double UniversalTime) const;

	float GetSignal01() const;

protected:
	virtual void BeginPlay() override;
	virtual void EndPlay(const EEndPlayReason::Type Reason) override;
	virtual TSharedPtr<AV::Audio::IGenerator, ESPMode::ThreadSafe> CreateGenerator(int32 SampleRate) override;
	virtual void OnRendered() override;

private:
	void PushParams();

	AV::Audio::RadioParams Params;
	AV::Audio::GeneratorAdapter<AV::Audio::RadioReceiver>* Receiver = nullptr; // owned by Generator
	std::atomic<int64> RenderedPosition{0};
	bool bSynced = false;
};

/** Rain, snow, wind, dust and airflow around the listener (stereo, 2D). */
UCLASS(ClassGroup = AetherVoxel)
class AVAUDIO_API UAVWeatherBedComponent : public UAVProceduralSoundComponent
{
	GENERATED_BODY()

public:
	UAVWeatherBedComponent(const FObjectInitializer& ObjectInitializer);
	void SetParams(const AV::Audio::WeatherBedParams& P);
	const AV::Audio::WeatherBedParams& GetParams() const { return Params; }

protected:
	virtual TSharedPtr<AV::Audio::IGenerator, ESPMode::ThreadSafe> CreateGenerator(int32 SampleRate) override;

private:
	AV::Audio::WeatherBedParams Params;
};

/**
 * Water around the listener (stereo, 2D): the sea's rumble and the surf overhead while the head
 * is under, regulator breathing and exhale bubbles, slosh while swimming at the surface, and
 * splashes (Minnaert-tuned bubble clouds). Started only near water.
 */
UCLASS(ClassGroup = AetherVoxel)
class AVAUDIO_API UAVWaterSoundComponent : public UAVProceduralSoundComponent
{
	GENERATED_BODY()

public:
	UAVWaterSoundComponent(const FObjectInitializer& ObjectInitializer);
	void SetParams(const AV::Audio::WaterSoundParams& P);
	const AV::Audio::WaterSoundParams& GetParams() const { return Params; }
	void TriggerSplash(const AV::Audio::SplashSound& S);

protected:
	virtual TSharedPtr<AV::Audio::IGenerator, ESPMode::ThreadSafe> CreateGenerator(int32 SampleRate) override;

private:
	AV::Audio::WaterSoundParams Params;
};

/** One clap of thunder (mono, 3D). */
UCLASS(ClassGroup = AetherVoxel)
class AVAUDIO_API UAVThunderComponent : public UAVProceduralSoundComponent
{
	GENERATED_BODY()

public:
	UAVThunderComponent(const FObjectInitializer& ObjectInitializer);
	void Trigger(const AV::Audio::ThunderParams& P);

protected:
	virtual TSharedPtr<AV::Audio::IGenerator, ESPMode::ThreadSafe> CreateGenerator(int32 SampleRate) override;
};

/** Aircraft engine (mono, 3D on the aircraft; interior colour when heard from its cabin). */
UCLASS(ClassGroup = AetherVoxel)
class AVAUDIO_API UAVEngineSoundComponent : public UAVProceduralSoundComponent
{
	GENERATED_BODY()

public:
	UAVEngineSoundComponent(const FObjectInitializer& ObjectInitializer);
	void SetParams(const AV::Audio::EngineParams& P);

protected:
	virtual TSharedPtr<AV::Audio::IGenerator, ESPMode::ThreadSafe> CreateGenerator(int32 SampleRate) override;
};

/** The saucer's wormhole jump: charge hum, tunnel roar, boom (stereo, 2D: it fills the cabin). */
UCLASS(ClassGroup = AetherVoxel)
class AVAUDIO_API UAVWormholeSoundComponent : public UAVProceduralSoundComponent
{
	GENERATED_BODY()

public:
	UAVWormholeSoundComponent(const FObjectInitializer& ObjectInitializer);
	void SetParams(const AV::Audio::WormholeSoundParams& P);

protected:
	virtual TSharedPtr<AV::Audio::IGenerator, ESPMode::ThreadSafe> CreateGenerator(int32 SampleRate) override;

private:
	AV::Audio::WormholeSoundParams Params;
};

/** Suit warning chime (stereo, 2D). */
UCLASS(ClassGroup = AetherVoxel)
class AVAUDIO_API UAVChimeComponent : public UAVProceduralSoundComponent
{
	GENERATED_BODY()

public:
	UAVChimeComponent(const FObjectInitializer& ObjectInitializer);
	void Trigger(float Gain);

protected:
	virtual TSharedPtr<AV::Audio::IGenerator, ESPMode::ThreadSafe> CreateGenerator(int32 SampleRate) override;
};
