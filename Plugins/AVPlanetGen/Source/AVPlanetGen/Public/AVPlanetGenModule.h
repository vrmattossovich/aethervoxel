// Copyright AetherVoxel. All rights reserved.
//
// AVPlanetGen — WS2. Planet generation: planet archetypes, deterministic density functions, biomes, strata, caves, landmarks.
//
// Contracts: Provides IAVDensitySource per body (priority >= 0 replaces the WS0 sphere stub).

#pragma once

#include "Modules/ModuleInterface.h"

class FAVPlanetGenModule final : public IModuleInterface
{
public:
	virtual void StartupModule() override {}
	virtual void ShutdownModule() override {}
};
