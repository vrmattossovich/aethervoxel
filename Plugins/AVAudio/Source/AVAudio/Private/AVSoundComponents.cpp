// Copyright AetherVoxel. All rights reserved.

#include "AVSoundComponents.h"

#include "AVAudioSubsystem.h"

#include "Pure/AVBroadcast.h"

using namespace AV::Audio;

// --- Base -----------------------------------------------------------------------------------------

UAVProceduralSoundComponent::UAVProceduralSoundComponent(const FObjectInitializer& ObjectInitializer)
	: Super(ObjectInitializer)
{
	bAutoActivate = false;
	NumChannels = 2;
	SetSpatial(false);
}

void UAVProceduralSoundComponent::SetSpatial(bool bInSpatial)
{
	bSpatial = bInSpatial;
	bAllowSpatialization = bInSpatial;
	bOverrideAttenuation = bInSpatial;
	if (bInSpatial)
	{
		// Spatialise only: distance, air and Doppler come from AVAcoustics.
		AttenuationOverrides = FSoundAttenuationSettings();
		AttenuationOverrides.bAttenuate = false;
		AttenuationOverrides.bSpatialize = true;
		AttenuationOverrides.bAttenuateWithLPF = false;
		AttenuationOverrides.bEnableOcclusion = false;
	}
}

bool UAVProceduralSoundComponent::Init(int32& SampleRate)
{
	NumChannels = bSpatial ? 1 : 2;
	// Keep the generator (and so a radio's broadcast state) across Stop/Start at the same rate.
	if (!Generator.IsValid() || GeneratorSampleRate != SampleRate)
	{
		GeneratorSampleRate = SampleRate;
		Generator = CreateGenerator(SampleRate);
	}
	return Generator.IsValid();
}

int32 UAVProceduralSoundComponent::OnGenerateAudio(float* OutAudio, int32 NumSamples)
{
	const int32 Channels = FMath::Max(NumChannels, 1);
	if (!Generator.IsValid())
	{
		FMemory::Memzero(OutAudio, sizeof(float) * NumSamples);
		return NumSamples;
	}
	Generator->Render(OutAudio, NumSamples / Channels, Channels);
	OnRendered();
	return NumSamples;
}

TSharedPtr<IGenerator, ESPMode::ThreadSafe> UAVProceduralSoundComponent::CreateGenerator(int32 SampleRate)
{
	return nullptr;
}

// --- Radio ----------------------------------------------------------------------------------------

UAVRadioComponent::UAVRadioComponent(const FObjectInitializer& ObjectInitializer)
	: Super(ObjectInitializer)
{
}

void UAVRadioComponent::BeginPlay()
{
	Super::BeginPlay();
	if (bWorldRadio)
	{
		SetSpatial(true);
		// A world radio is a little speaker: a bit boxier than the suit's.
		Params.SpeakerLowHz = 160.0f;
		Params.SpeakerHighHz = 7000.0f;
		Params.SpeakerDrive = 0.25f;
	}
	Params.bPower = bPower;
	Params.Volume = Volume;
	if (bWorldRadio)
	{
		if (UAVAudioSubsystem* Audio = UAVAudioSubsystem::Get(this))
		{
			Audio->RegisterWorldRadio(this);
		}
		Start();
	}
}

void UAVRadioComponent::EndPlay(const EEndPlayReason::Type Reason)
{
	if (bWorldRadio)
	{
		if (UAVAudioSubsystem* Audio = UAVAudioSubsystem::Get(this))
		{
			Audio->UnregisterWorldRadio(this);
		}
	}
	Stop();
	Super::EndPlay(Reason);
}

TSharedPtr<IGenerator, ESPMode::ThreadSafe> UAVRadioComponent::CreateGenerator(int32 SampleRate)
{
	auto G = MakeShared<GeneratorAdapter<RadioReceiver>, ESPMode::ThreadSafe>(static_cast<double>(SampleRate), static_cast<uint64_t>(BroadcastSeed));
	Receiver = &G.Get();
	Receiver->Inner.SetParams(Params);
	Receiver->Inner.SetChannel(Channel);
	bSynced = false;
	return G;
}

void UAVRadioComponent::OnRendered()
{
	if (Receiver)
	{
		RenderedPosition.store(Receiver->Inner.Position(), std::memory_order_relaxed);
	}
}

void UAVRadioComponent::PushParams()
{
	const RadioParams P = Params;
	Post<GeneratorAdapter<RadioReceiver>>([P](GeneratorAdapter<RadioReceiver>& G) { G.Inner.SetParams(P); });
}

void UAVRadioComponent::SetChannel(int32 NewChannel)
{
	const int32 C = ((NewChannel % NumStations) + NumStations) % NumStations;
	if (C == Channel)
	{
		return;
	}
	Channel = C;
	Post<GeneratorAdapter<RadioReceiver>>([C](GeneratorAdapter<RadioReceiver>& G) { G.Inner.SetChannel(C); });
}

void UAVRadioComponent::StepChannel(int32 Delta)
{
	SetChannel(Channel + Delta);
}

void UAVRadioComponent::SetPower(bool bOn)
{
	bPower = bOn;
	if (Params.bPower != bOn)
	{
		Params.bPower = bOn;
		PushParams();
	}
}

void UAVRadioComponent::SetVolume(float NewVolume)
{
	Volume = FMath::Clamp(NewVolume, 0.0f, 1.0f);
	if (!FMath::IsNearlyEqual(Params.Volume, Volume, 1.0e-3f))
	{
		Params.Volume = Volume;
		PushParams();
	}
}

int32 UAVRadioComponent::GetNumChannels()
{
	return NumStations;
}

FString UAVRadioComponent::GetChannelName(int32 Index)
{
	return FString(ANSI_TO_TCHAR(GetStationInfo(static_cast<StationId>(((Index % NumStations) + NumStations) % NumStations)).Name));
}

FString UAVRadioComponent::GetChannelTagline(int32 Index)
{
	return FString(ANSI_TO_TCHAR(GetStationInfo(static_cast<StationId>(((Index % NumStations) + NumStations) % NumStations)).Tagline));
}

void UAVRadioComponent::SetConditions(float Reception01, float Interference01, float Blackout01)
{
	const bool bChanged = !FMath::IsNearlyEqual(Params.Reception, Reception01, 0.01f) ||
		!FMath::IsNearlyEqual(Params.Interference, Interference01, 0.01f) ||
		!FMath::IsNearlyEqual(Params.Blackout, Blackout01, 0.01f);
	if (bChanged)
	{
		Params.Reception = Reception01;
		Params.Interference = Interference01;
		Params.Blackout = Blackout01;
		PushParams();
	}
}

void UAVRadioComponent::SetSpeaker(float LowHz, float HighHz, float Drive)
{
	if (bWorldRadio)
	{
		return; // a world radio keeps its own little speaker
	}
	const bool bChanged = !FMath::IsNearlyEqual(Params.SpeakerLowHz, LowHz, 1.0f) ||
		!FMath::IsNearlyEqual(Params.SpeakerHighHz, HighHz, 10.0f) || !FMath::IsNearlyEqual(Params.SpeakerDrive, Drive, 0.01f);
	if (bChanged)
	{
		Params.SpeakerLowHz = LowHz;
		Params.SpeakerHighHz = HighHz;
		Params.SpeakerDrive = Drive;
		PushParams();
	}
}

void UAVRadioComponent::SetPath(float Gain, float LowpassHz)
{
	const bool bChanged = !FMath::IsNearlyEqual(Params.PathGain, Gain, 0.005f) || FMath::Abs(Params.PathLowpassHz - LowpassHz) > 0.03f * Params.PathLowpassHz;
	if (bChanged)
	{
		Params.PathGain = Gain;
		Params.PathLowpassHz = LowpassHz;
		PushParams();
	}
}

double UAVRadioComponent::GetBroadcastDrift(double UniversalTime) const
{
	if (GeneratorSampleRate <= 0)
	{
		return 0.0;
	}
	return static_cast<double>(RenderedPosition.load(std::memory_order_relaxed)) / GeneratorSampleRate - UniversalTime;
}

void UAVRadioComponent::SyncBroadcast(double UniversalTime, double Warp)
{
	if (!Generator.IsValid() || GeneratorSampleRate <= 0)
	{
		return;
	}
	// Audio buffers lag the game clock by a few tens of ms; only real jumps resync.
	const bool bJump = FMath::Abs(GetBroadcastDrift(UniversalTime)) > 0.5;
	if (!bSynced || (bJump && FMath::IsNearlyEqual(Warp, 1.0, 1.0e-3)))
	{
		const int64 Target = SampleAt(UniversalTime, static_cast<double>(GeneratorSampleRate));
		RenderedPosition.store(Target, std::memory_order_relaxed);
		Post<GeneratorAdapter<RadioReceiver>>([Target](GeneratorAdapter<RadioReceiver>& G) { G.Inner.SyncTo(Target); });
		bSynced = true;
	}
}

float UAVRadioComponent::GetSignal01() const
{
	return FMath::Clamp(Params.Reception * (1.0f - Params.Blackout) * (1.0f - 0.5f * Params.Interference), 0.0f, 1.0f);
}

// --- Weather bed ------------------------------------------------------------------------------------

UAVWeatherBedComponent::UAVWeatherBedComponent(const FObjectInitializer& ObjectInitializer)
	: Super(ObjectInitializer)
{
}

TSharedPtr<IGenerator, ESPMode::ThreadSafe> UAVWeatherBedComponent::CreateGenerator(int32 SampleRate)
{
	auto G = MakeShared<WeatherBed, ESPMode::ThreadSafe>(static_cast<double>(SampleRate), 0x5EEDu);
	G->SetParams(Params);
	return G;
}

void UAVWeatherBedComponent::SetParams(const WeatherBedParams& P)
{
	Params = P;
	Post<WeatherBed>([P](WeatherBed& G) { G.SetParams(P); });
}

// --- Water -------------------------------------------------------------------------------------------

UAVWaterSoundComponent::UAVWaterSoundComponent(const FObjectInitializer& ObjectInitializer)
	: Super(ObjectInitializer)
{
}

TSharedPtr<IGenerator, ESPMode::ThreadSafe> UAVWaterSoundComponent::CreateGenerator(int32 SampleRate)
{
	auto G = MakeShared<WaterSound, ESPMode::ThreadSafe>(static_cast<double>(SampleRate), 0xB0BBu);
	G->SetParams(Params);
	return G;
}

void UAVWaterSoundComponent::SetParams(const WaterSoundParams& P)
{
	Params = P;
	Post<WaterSound>([P](WaterSound& G) { G.SetParams(P); });
}

void UAVWaterSoundComponent::TriggerSplash(const SplashSound& S)
{
	Post<WaterSound>([S](WaterSound& G) { G.TriggerSplash(S); });
}

// --- Wormhole -----------------------------------------------------------------------------------------

UAVWormholeSoundComponent::UAVWormholeSoundComponent(const FObjectInitializer& ObjectInitializer)
	: Super(ObjectInitializer)
{
}

TSharedPtr<IGenerator, ESPMode::ThreadSafe> UAVWormholeSoundComponent::CreateGenerator(int32 SampleRate)
{
	auto G = MakeShared<WormholeVoice, ESPMode::ThreadSafe>(static_cast<double>(SampleRate));
	G->SetParams(Params);
	return G;
}

void UAVWormholeSoundComponent::SetParams(const WormholeSoundParams& P)
{
	Params = P;
	Post<WormholeVoice>([P](WormholeVoice& G) { G.SetParams(P); });
}

// --- Thunder ------------------------------------------------------------------------------------------

UAVThunderComponent::UAVThunderComponent(const FObjectInitializer& ObjectInitializer)
	: Super(ObjectInitializer)
{
	SetSpatial(true);
}

TSharedPtr<IGenerator, ESPMode::ThreadSafe> UAVThunderComponent::CreateGenerator(int32 SampleRate)
{
	return MakeShared<ThunderVoice, ESPMode::ThreadSafe>(static_cast<double>(SampleRate));
}

void UAVThunderComponent::Trigger(const ThunderParams& P)
{
	Post<ThunderVoice>([P](ThunderVoice& G) { G.Trigger(P); });
}

// --- Engine -------------------------------------------------------------------------------------------

UAVEngineSoundComponent::UAVEngineSoundComponent(const FObjectInitializer& ObjectInitializer)
	: Super(ObjectInitializer)
{
	SetSpatial(true);
}

TSharedPtr<IGenerator, ESPMode::ThreadSafe> UAVEngineSoundComponent::CreateGenerator(int32 SampleRate)
{
	return MakeShared<EngineVoice, ESPMode::ThreadSafe>(static_cast<double>(SampleRate));
}

void UAVEngineSoundComponent::SetParams(const EngineParams& P)
{
	Post<EngineVoice>([P](EngineVoice& G) { G.SetParams(P); });
}

// --- Chime ----------------------------------------------------------------------------------------------

UAVChimeComponent::UAVChimeComponent(const FObjectInitializer& ObjectInitializer)
	: Super(ObjectInitializer)
{
}

TSharedPtr<IGenerator, ESPMode::ThreadSafe> UAVChimeComponent::CreateGenerator(int32 SampleRate)
{
	return MakeShared<ChimeVoice, ESPMode::ThreadSafe>(static_cast<double>(SampleRate));
}

void UAVChimeComponent::Trigger(float Gain)
{
	Post<ChimeVoice>([Gain](ChimeVoice& G) { G.Trigger(Gain); });
}
