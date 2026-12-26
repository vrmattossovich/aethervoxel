// Copyright AetherVoxel. All rights reserved.

#pragma once

#include "CoreMinimal.h"
#include "PlanetGen/AVPGArchetype.h"

namespace AV::PlanetGen
{
	/**
	 * The map an archetype names, from Content/AVPlanets: null without one, with AV.PlanetGen.TerrainMap 0, or
	 * when the file is missing or damaged (logged; the archetype's noise continents take over). Decoded on
	 * all cores, about 90 MB for 8192 x 4096. Two callers at once share one copy. Game thread.
	 */
	std::shared_ptr<const TerrainMap> LoadTerrainMap(const PlanetArchetype& Archetype);
}
