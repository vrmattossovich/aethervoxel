// Copyright AetherVoxel. All rights reserved.
//
// AVPlayer — WS4. The on-foot player: gravity-aware character on curved worlds, camera rig,
// movement states, interaction, suit readouts, and the foot-to-seat handshake.
//
// Consumes: IAVEnvironmentQuery (gravity, air), IAVInteractable, FAVFrameHandoffEvent.
// Provides while possessed: IAVStreamingFocus ("Player"), IAVListenerContextProvider,
//   IAVSuitTelemetry; implements IAVSeatOccupant for vehicles. See Plugins/AVPlayer/README.md.

#pragma once

#include "Modules/ModuleInterface.h"

DECLARE_LOG_CATEGORY_EXTERN(LogAVPlayer, Log, All);

class FAVPlayerModule final : public IModuleInterface
{
public:
	virtual void StartupModule() override {}
	virtual void ShutdownModule() override {}
};
