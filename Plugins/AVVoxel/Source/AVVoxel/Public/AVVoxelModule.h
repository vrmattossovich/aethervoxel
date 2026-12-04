// Copyright AetherVoxel. All rights reserved.
//
// AVVoxel — WS1. Voxel engine: cube-sphere octree LOD, crack-free Surface Nets meshing,
// streaming director, collision, edit-log delta persistence. See Plugins/AVVoxel/README.md.
//
// Contracts: consumes IAVDensitySource (per body) and IAVStreamingFocus; follows
// FAVFrameHandoffEvent / FAVServiceChangedEvent. Entry point: UAVVoxelWorldSubsystem.

#pragma once

#include "Modules/ModuleInterface.h"

class FAVVoxelModule final : public IModuleInterface
{
public:
	virtual void StartupModule() override {}
	virtual void ShutdownModule() override {}
};
