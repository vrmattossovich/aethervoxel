// Copyright AetherVoxel. All rights reserved.
//
// AVTerrainMaterials.h — the shared terrain material table.
//
// FAVVoxelSample.Material is a uint8 id. AVPlanetGen writes these ids (archetypes reference them,
// generation never branches on them), AVVoxel carries them to the mesh (per-chunk palette +
// vertex weights) and AVRender maps each id to a texture set. The table lives in AVCore so the
// three plugins agree on ids without depending on each other. Append new ids; never renumber
// (saved edit logs and archetype assets store ids).

#pragma once

#include <cstdint>

namespace AV
{
	struct TerrainMaterialInfo
	{
		uint8_t Id;
		const char* Name;
		uint8_t R, G, B; // preview colour (sRGB)
	};

	namespace Mat
	{
		constexpr uint8_t None = 0;
		constexpr uint8_t Grass = 1;
		constexpr uint8_t Rock = 2;
		constexpr uint8_t Dirt = 3;
		constexpr uint8_t Sand = 4;
		constexpr uint8_t Snow = 5;
		constexpr uint8_t Ice = 6;
		constexpr uint8_t Basalt = 7;
		constexpr uint8_t Regolith = 8;
		constexpr uint8_t Gravel = 9;
		constexpr uint8_t Mud = 10;
		constexpr uint8_t ForestFloor = 11;
		constexpr uint8_t Sandstone = 12;
		constexpr uint8_t Limestone = 13;
		constexpr uint8_t Clay = 14;
		constexpr uint8_t Ash = 15;
		constexpr uint8_t Silt = 16;
		constexpr uint8_t DarkRegolith = 17;
		constexpr uint8_t Crystal = 18;
		constexpr uint8_t Salt = 19;
		constexpr uint8_t RedSand = 20;
		constexpr uint8_t Moss = 21;
		constexpr uint8_t Granite = 22;
		constexpr uint8_t Permafrost = 23;
		constexpr uint8_t SkyLoam = 24;
		constexpr uint8_t Pumice = 25;
		// Worked stone for ruins and constructed landmarks (AVPlanetGen ruin layers).
		constexpr uint8_t Masonry = 26;      // weathered limestone blocks
		constexpr uint8_t DarkMonolith = 27; // polished black stone (monoliths, shard rings)
		constexpr uint8_t SandstoneBlock = 28; // dressed sandstone (desert temples)
		/** Open water seen from far away: lakes smaller than the voxel size (AVPlanetGen, coarse LODs). */
		constexpr uint8_t Water = 29;
		/** Turf of dry and cold country: straw and olive, never lawn green. */
		constexpr uint8_t DryGrass = 30;
	} // namespace Mat

	inline constexpr TerrainMaterialInfo DefaultMaterialTable[] = {
		{Mat::None, "None", 0, 0, 0},
		{Mat::Grass, "Grass", 92, 140, 58},
		{Mat::Rock, "Rock", 112, 108, 102},
		{Mat::Dirt, "Dirt", 110, 82, 56},
		{Mat::Sand, "Sand", 218, 200, 150},
		{Mat::Snow, "Snow", 240, 244, 250},
		{Mat::Ice, "Ice", 180, 214, 236},
		{Mat::Basalt, "Basalt", 58, 58, 62},
		{Mat::Regolith, "Regolith", 150, 148, 142},
		{Mat::Gravel, "Gravel", 128, 122, 112},
		{Mat::Mud, "Mud", 84, 66, 44},
		{Mat::ForestFloor, "ForestFloor", 54, 92, 40},
		{Mat::Sandstone, "Sandstone", 196, 150, 100},
		{Mat::Limestone, "Limestone", 200, 196, 180},
		{Mat::Clay, "Clay", 170, 104, 74},
		{Mat::Ash, "Ash", 70, 68, 70},
		{Mat::Silt, "Silt", 120, 116, 96},
		{Mat::DarkRegolith, "DarkRegolith", 84, 84, 86},
		{Mat::Crystal, "Crystal", 150, 110, 220},
		{Mat::Salt, "Salt", 236, 232, 224},
		{Mat::RedSand, "RedSand", 200, 110, 62},
		{Mat::Moss, "Moss", 40, 110, 50},
		{Mat::Granite, "Granite", 150, 140, 136},
		{Mat::Permafrost, "Permafrost", 132, 140, 146},
		{Mat::SkyLoam, "SkyLoam", 96, 160, 110},
		{Mat::Pumice, "Pumice", 186, 180, 170},
		{Mat::Masonry, "Masonry", 168, 160, 146},
		{Mat::DarkMonolith, "DarkMonolith", 34, 33, 38},
		{Mat::SandstoneBlock, "SandstoneBlock", 204, 160, 112},
		{Mat::Water, "Water", 24, 48, 66},
		{Mat::DryGrass, "DryGrass", 136, 124, 78},
	};

	constexpr int32_t DefaultMaterialCount = static_cast<int32_t>(sizeof(DefaultMaterialTable) / sizeof(DefaultMaterialTable[0]));

	inline const TerrainMaterialInfo& MaterialInfo(uint8_t Id)
	{
		return Id < DefaultMaterialCount ? DefaultMaterialTable[Id] : DefaultMaterialTable[0];
	}

	/** Id for a name ("Grass"), or 0 (None) when unknown. Case-sensitive. */
	inline uint8_t MaterialIdByName(const char* Name)
	{
		for (int32_t I = 0; I < DefaultMaterialCount; ++I)
		{
			const char* A = DefaultMaterialTable[I].Name;
			const char* B = Name;
			while (*A && *A == *B)
			{
				++A;
				++B;
			}
			if (*A == 0 && *B == 0)
			{
				return DefaultMaterialTable[I].Id;
			}
		}
		return 0;
	}
} // namespace AV
