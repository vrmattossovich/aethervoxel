// Copyright AetherVoxel. All rights reserved.
//
// AVPlanetGen — WS2. Planet generation: planet archetypes, deterministic density functions, biomes,
// strata, caves, landmarks, vegetation scatter, previews.
//
// Contracts: Provides IAVDensitySource per body (priority >= 0 replaces the WS0 sphere stub).
//
// Layout
//   Public/PlanetGen/*.h        engine-independent core (C++17): noise, archetype data, generator,
//                               presets, scatter, preview, shared test cases
//   Public/AVPlanetArchetype.h  UAVPlanetArchetype data asset (what designers edit)
//   Public/AVPlanetDensitySource.h, AVPlanetGenSubsystem.h, AVPlanetGenSettings.h
//   Public/AVPlanetPreviewLibrary.h  editor/Blueprint preview textures

#pragma once

#include "Modules/ModuleInterface.h"
#include "Logging/LogMacros.h"

AVPLANETGEN_API DECLARE_LOG_CATEGORY_EXTERN(LogAVPlanetGen, Log, All);

class FAVPlanetGenModule final : public IModuleInterface
{
public:
	virtual void StartupModule() override {}
	virtual void ShutdownModule() override {}
};
