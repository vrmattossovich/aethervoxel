// Copyright AetherVoxel. All rights reserved.
//
// AVVoxel — WS1. Voxel engine: cube-sphere octree LOD, Surface Nets meshing with Transvoxel seams, streaming director, collision, delta persistence.
//
// Contracts: Consumes IAVDensitySource (per body) and IAVStreamingFocus; listens for FAVFrameHandoffEvent / FAVOriginRebasedEvent.

#pragma once

#include "Modules/ModuleInterface.h"

class FAVVoxelModule final : public IModuleInterface
{
public:
	virtual void StartupModule() override {}
	virtual void ShutdownModule() override {}
};
