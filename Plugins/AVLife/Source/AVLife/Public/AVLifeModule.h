// Copyright AetherVoxel. All rights reserved.
//
// AVLife — WS9. The living sea: generated reef plants for AVRender's vegetation (through
// IAVVegetationMeshProvider) and the animals around a diver. See Docs/SeaLife.md.
//
// Contracts: provides IAVVegetationMeshProvider; consumes IAVPlanetSurface (sea bed, climate, the
// world's fauna list), IAVWaterQuery (is the player in the water) and UAVFrameSubsystem.

#pragma once

#include "CoreMinimal.h"
#include "Modules/ModuleInterface.h"

AVLIFE_API DECLARE_LOG_CATEGORY_EXTERN(LogAVLife, Log, All);

class FAVLifeModule final : public IModuleInterface
{
public:
	virtual void StartupModule() override {}
	virtual void ShutdownModule() override {}
};
