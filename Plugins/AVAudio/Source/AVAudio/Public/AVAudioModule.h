// Copyright AetherVoxel. All rights reserved.
//
// AVAudio — WS7. The 432 Hz radio and all world sound. See Docs/Audio.md.
//
// Consumes (AVCore contracts): IAVListenerContextProvider, IAVEnvironmentQuery, IAVPlanetDescription,
//   IAVWeatherQuery, FAVLightningEvent, IAVCockpitBus, IAVSuitTelemetry, universal clock.
// Provides: IAVRadioControl + FAVRadioStateEvent (radio state for AVUI / cockpit controls).
//
// Layout
//   Public/Pure/          engine-free DSP, tuning, acoustics, generative music (tested in CI)
//   UAVProceduralSoundComponent and subclasses   host Pure generators on the audio render thread
//   UAVAudioSubsystem     per-world director: listener, acoustic mix, radio, weather, thunder, engine

#pragma once

#include "Modules/ModuleInterface.h"

class FAVAudioModule final : public IModuleInterface
{
public:
	virtual void StartupModule() override {}
	virtual void ShutdownModule() override {}
};
