// Copyright AetherVoxel. All rights reserved.
//
// AVRender — WS3. Rendering and atmosphere: terrain material, per-planet Sky Atmosphere and Volumetric Clouds, spherical ocean, weather visuals, post.
//
// Contracts: Reads frames/environment; may enrich IAVEnvironmentQuery with weather (wind, local density).

#pragma once

#include "Modules/ModuleInterface.h"

class FAVRenderModule final : public IModuleInterface
{
public:
	virtual void StartupModule() override {}
	virtual void ShutdownModule() override {}
};
