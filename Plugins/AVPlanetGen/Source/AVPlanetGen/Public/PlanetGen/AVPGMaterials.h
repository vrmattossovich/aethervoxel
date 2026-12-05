// Copyright AetherVoxel. All rights reserved.
//
// AVPGMaterials.h — the default terrain material table.
//
// FAVVoxelSample.Material is a uint8. These ids are what AVRender's terrain material array will
// index. The table is data (archetypes reference ids, generation code never branches on them);
// it lives here until a shared terrain-material contract is proposed to AVCore so AVRender can
// read the same ids without depending on AVPlanetGen.

#pragma once

#include <cstdint>

namespace AV::PlanetGen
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
	};

	constexpr int32_t DefaultMaterialCount = static_cast<int32_t>(sizeof(DefaultMaterialTable) / sizeof(DefaultMaterialTable[0]));

	inline const TerrainMaterialInfo& MaterialInfo(uint8_t Id)
	{
		return Id < DefaultMaterialCount ? DefaultMaterialTable[Id] : DefaultMaterialTable[0];
	}
} // namespace AV::PlanetGen
