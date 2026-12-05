// Copyright AetherVoxel. All rights reserved.
//
// AVPGMaterials.h — terrain material ids for AVPlanetGen. The table itself is shared through
// AVCore (Pure/AVTerrainMaterials.h) so AVVoxel and AVRender read the same ids.

#pragma once

#include "Pure/AVTerrainMaterials.h"

namespace AV::PlanetGen
{
	using AV::TerrainMaterialInfo;
	using AV::DefaultMaterialTable;
	using AV::DefaultMaterialCount;
	using AV::MaterialInfo;
	namespace Mat = AV::Mat;
} // namespace AV::PlanetGen
