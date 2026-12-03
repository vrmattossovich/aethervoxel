// Copyright AetherVoxel. All rights reserved.
//
// AVOrbital — WS6. Orbital layer: Keplerian rails, SOI frame sources, patched-conic ship propagation, cruise drive, time warp.
//
// Contracts: Provides IAVFrameSource implementations to UAVFrameSubsystem (replaces the WS0 test system).

#pragma once

#include "Modules/ModuleInterface.h"

class FAVOrbitalModule final : public IModuleInterface
{
public:
	virtual void StartupModule() override {}
	virtual void ShutdownModule() override {}
};
