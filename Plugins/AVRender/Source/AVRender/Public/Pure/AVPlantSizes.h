// Copyright AetherVoxel. All rights reserved.
//
// AVPlantSizes.h — how big each kind of plant and rock really is.
//
// Meshes come from many packs, some authored at true size, some not, and an archetype's MinScale and
// MaxScale only say how much its plants vary. AVRender therefore measures the mesh and scales it into
// the species' natural range, so a fern is knee-high whichever pack it came from. The ranges are for
// plants as they stand in the wild, from young to full-grown, not record specimens.
//
// Plants: height above the ground. Rocks: longest side. Metres. Pure C++17, no Unreal types.

#pragma once

#include <algorithm>
#include <cstring>

namespace AV::Render::PlantSizes
{
	struct Range
	{
		const char* Name;
		float Min;
		float Max;
		bool Rock; // the longest side counts, not the height
	};

	/** The archetype's name for it (AVPGPresets.h). Sea life is built at true size and is not listed. */
	inline const Range* Find(const char* Name)
	{
		static const Range Table[] = {
			// Trees
			{"Broadleaf Tree", 10.0f, 20.0f, false},
			{"Lone Oak", 12.0f, 20.0f, false},
			{"Canopy Giant", 28.0f, 45.0f, false},
			{"Birch", 9.0f, 18.0f, false},
			{"Willow", 8.0f, 14.0f, false},
			{"Olive Tree", 4.0f, 8.0f, false},
			{"Acacia", 6.0f, 12.0f, false},
			{"Swamp Cypress", 14.0f, 28.0f, false},
			{"Conifer", 12.0f, 25.0f, false},
			{"Spruce", 12.0f, 28.0f, false},
			{"Palm", 8.0f, 15.0f, false},
			{"Beach Palm", 8.0f, 16.0f, false},
			{"Date Palm", 9.0f, 18.0f, false},
			{"Balloon Tree", 7.0f, 14.0f, false},
			{"Saguaro", 3.0f, 10.0f, false},
			// Shrubs and ferns
			{"Hedge Shrub", 1.2f, 2.5f, false},
			{"Maquis Shrub", 0.8f, 2.2f, false},
			{"Marsh Shrub", 0.8f, 2.0f, false},
			{"Blueberry Shrub", 0.25f, 0.6f, false},
			{"Dwarf Birch", 0.4f, 1.0f, false},
			{"Dry Shrub", 0.4f, 1.1f, false},
			{"Thorn Bush", 0.9f, 2.2f, false},
			{"Saltbush", 0.5f, 1.4f, false},
			{"Alpine Cushion", 0.04f, 0.12f, false},
			{"Fern", 0.4f, 1.1f, false},
			{"Giant Fern", 1.5f, 3.5f, false},
			{"Nettle", 0.6f, 1.6f, false},
			{"Burdock", 0.7f, 1.8f, false},
			{"Dry Stalks", 0.7f, 1.7f, false},
			{"Wild Grass", 1.25f, 1.9f, false}, // to the tip of its seed stalks; the leaves reach two thirds of it,
			// Grass, reeds and flowers
			{"Meadow Grass", 0.25f, 0.6f, false},
			{"Forest Grass", 0.15f, 0.4f, false},
			{"Tall Grass", 0.8f, 1.8f, false},
			{"Dry Grass", 0.25f, 0.6f, false},
			{"Bunch Grass", 0.3f, 0.7f, false},
			{"Tussock Grass", 0.3f, 0.6f, false},
			{"Dune Grass", 0.5f, 1.0f, false},
			{"Floating Grass", 0.3f, 0.7f, false},
			{"Moss Carpet", 0.03f, 0.08f, false},
			{"Reeds", 1.5f, 3.0f, false},
			{"Cattails", 1.3f, 2.4f, false},
			{"Jungle Undergrowth", 0.4f, 1.3f, false},
			{"Wildflowers", 0.2f, 0.6f, false},
			{"Orchid Vine", 0.3f, 0.8f, false},
			// Fungi and crystals (invented species keep the size their world was designed around)
			{"Giant Fungus", 2.5f, 6.0f, false},
			{"Glowcap", 0.15f, 0.4f, false},
			{"Spore Puff", 0.1f, 0.35f, false},
			{"Crystal Cluster", 0.8f, 4.5f, false},
			{"Sulphur Crystal", 0.2f, 0.7f, false},
			{"Ice Shard", 0.7f, 3.0f, false},
			{"Penitente Spike", 0.7f, 3.0f, false},
			{"Forest Mushroom", 0.07f, 0.2f, false},
			// Dead wood
			{"Fallen Log", 2.5f, 6.5f, true},
			{"Fallen Branch", 2.5f, 5.0f, true},
			{"Tree Stump", 0.35f, 0.9f, false},
			{"Leaf Litter", 1.4f, 2.8f, true},
			// Rocks
			{"Mossy Boulder", 0.6f, 2.8f, true},
			{"Sea Boulder", 0.6f, 3.0f, true},
			{"Lichen Boulder", 0.6f, 2.8f, true},
			{"Limestone Boulder", 0.6f, 3.0f, true},
			{"Desert Boulder", 0.6f, 3.5f, true},
			{"Wind-carved Boulder", 0.8f, 5.0f, true},
			{"Basalt Boulder", 0.4f, 3.5f, true},
			{"Lava Boulder", 0.5f, 5.0f, true},
			{"Volcanic Bomb", 0.3f, 2.0f, true},
			{"Pumice Block", 0.4f, 2.5f, true},
			{"Lava Spatter Cone", 2.0f, 6.0f, false},
			{"Fumarole Chimney", 0.6f, 2.0f, false},
			{"Ejecta Boulder", 0.4f, 5.0f, true},
			{"Ice Boulder", 0.4f, 2.6f, true},
		};
		for (const Range& R : Table)
		{
			if (Name && std::strcmp(R.Name, Name) == 0)
			{
				return &R;
			}
		}
		return nullptr;
	}

	/** Dead wood rests on the ground, wherever a scan keeps its pivot. */
	inline bool RestsOnGround(const char* Name) { return Name && (std::strcmp(Name, "Fallen Log") == 0 || std::strcmp(Name, "Tree Stump") == 0); }

	/** Lies down, also when the scan stands on end. */
	inline bool LiesDown(const char* Name) { return Name && std::strcmp(Name, "Fallen Log") == 0; }

	/**
	 * Uniform scale of one plant.
	 *   Vary01    where it stands in the range, 0 = smallest, 1 = largest
	 *   MeshSize  size of its own mesh, metres
	 *   Tallest   size of the largest of its species' meshes, metres
	 * A pack's variants keep their proportions to one another: a sapling mesh stays a sapling. One so
	 * small that it would leave the range by more than half (a loose leaf, a sprig) is grown to that.
	 */
	inline float ScaleFor(float Min, float Max, float Vary01, float MeshSize, float Tallest)
	{
		if (MeshSize <= 1.0e-4f || Tallest <= 1.0e-4f)
		{
			return 1.0f;
		}
		const float T = std::min(std::max(Vary01, 0.0f), 1.0f);
		const float Target = (Min + (Max - Min) * T) * std::min(MeshSize / Tallest, 1.0f);
		return std::max(Target, 0.5f * Min) / MeshSize;
	}
} // namespace AV::Render::PlantSizes
