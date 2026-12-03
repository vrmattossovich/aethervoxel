// Copyright AetherVoxel. All rights reserved.
//
// AVPlayer — WS4. Player: gravity-aware character, camera rig, movement states, interaction, suit readouts.
//
// Contracts: Consumes IAVEnvironmentQuery, IAVInteractable; provides IAVStreamingFocus and IAVListenerContextProvider on foot.

#pragma once

#include "Modules/ModuleInterface.h"

class FAVPlayerModule final : public IModuleInterface
{
public:
	virtual void StartupModule() override {}
	virtual void ShutdownModule() override {}
};
