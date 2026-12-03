// Copyright AetherVoxel. All rights reserved.
//
// AVAudio — WS7. Audio and 432 Hz radio: broadcast timelines on universal time, MetaSounds generative channels, acoustic spaces (helmet, cockpit, open air), Doppler, blackout.
//
// Contracts: Consumes IAVListenerContextProvider, IAVCockpitBus / FAVCockpitStateEvent, IAVEnvironmentQuery.

#pragma once

#include "Modules/ModuleInterface.h"

class FAVAudioModule final : public IModuleInterface
{
public:
	virtual void StartupModule() override {}
	virtual void ShutdownModule() override {}
};
