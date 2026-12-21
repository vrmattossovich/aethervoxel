// Copyright AetherVoxel. All rights reserved.
//
// AVPGPresets.h — the built-in archetypes. They are starting data, not special cases: each one is
// an ordinary PlanetArchetype that a UAVPlanetArchetype asset can load and designers then edit.
// They double as the golden fixtures of the determinism tests.
//
//   TemperateHome  500 km garden world: oceans, temperate forest, rainforest, desert, savanna,
//                  tundra, glaciers, alpine ranges, mesas, sea stacks, caves
//   AirlessMoon    150 km airless moon: highlands, dark maria, polar cold traps, four crater scales,
//                  lava tubes, no life
//   DuneWorld      620 km hot arid world: sand seas, rock desert, salt flats, badlands, rare oases,
//                  mesas and hoodoos, dust storms
//   CloudGiant     2,400 km gas giant: no surface, a crushing core, floating sky islands with their
//                  own meadows, crystal reefs and spore forests

#pragma once

#include "AVPGArchetype.h"
#include "AVPGMaterials.h"

#include <string>

namespace AV::PlanetGen::Presets
{
	enum class Id : uint8_t
	{
		TemperateHome,
		AirlessMoon,
		DuneWorld,
		CloudGiant,
		Count
	};

	namespace Detail
	{
		inline NoiseLayer Layer(NoiseKind Kind, double Wavelength, int32_t Octaves, double Gain, uint64_t Salt, double Erosion = 0.0)
		{
			NoiseLayer L;
			L.Kind = Kind;
			L.Wavelength = Wavelength;
			L.Octaves = Octaves;
			L.Gain = Gain;
			L.Salt = Salt;
			L.Erosion = Erosion;
			return L;
		}

		inline BiomeDef Biome(const char* Name, Rgb8 Color, double TempC, double TempRange, double Moist, double MoistRange,
			uint8_t Surface, uint8_t Subsurface, uint8_t Cliff)
		{
			BiomeDef B;
			B.Name = Name;
			B.PreviewColor = Color;
			B.TempCenterC = TempC;
			B.TempRangeC = TempRange;
			B.MoistureCenter = Moist;
			B.MoistureRange = MoistRange;
			B.SurfaceMaterial = Surface;
			B.SubsurfaceMaterial = Subsurface;
			B.CliffMaterial = Cliff;
			return B;
		}

		inline VegetationEntry Veg(const char* Name, VegetationKind Kind, double Density, double MaxSlope, double MinScale, double MaxScale,
			double MinAlt = -1.0e9, double MaxAlt = 1.0e9, bool bAlign = false)
		{
			VegetationEntry V;
			V.Name = Name;
			V.Kind = Kind;
			V.DensityPer100m2 = Density;
			V.MaxSlope = MaxSlope;
			V.MinScale = MinScale;
			V.MaxScale = MaxScale;
			V.MinAltitude = MinAlt;
			V.MaxAltitude = MaxAlt;
			V.bAlignToNormal = bAlign;
			return V;
		}

		inline LandmarkLayer Landmark(const char* Name, LandmarkKind Kind, double Cell, double Prob, double RMin, double RMax,
			double HMin, double HMax, double DepthRatio = 0.2, double RimRatio = 0.25)
		{
			LandmarkLayer L;
			L.Name = Name;
			L.Kind = Kind;
			L.CellSize = Cell;
			L.Probability = Prob;
			L.RadiusMin = RMin;
			L.RadiusMax = RMax;
			L.HeightMin = HMin;
			L.HeightMax = HMax;
			L.DepthRatio = DepthRatio;
			L.RimRatio = RimRatio;
			return L;
		}

		/** A ruin layer: blueprints, lattice cell, probability, stone and cover materials (see RuinLayer). */
		inline RuinLayer Ruins(const char* Name, std::vector<std::string> Blueprints, double Cell, double Prob, uint8_t Stone, uint8_t Cover)
		{
			RuinLayer L;
			L.Name = Name;
			L.Blueprints = std::move(Blueprints);
			L.CellSize = Cell;
			L.Probability = Prob;
			L.StoneMaterial = Stone;
			L.CoverMaterial = Cover;
			return L;
		}

		inline ResourceDef Resource(const char* Name, const char* Host, double MinDepth, double MaxDepth, double Abundance)
		{
			ResourceDef R;
			R.Name = Name;
			R.HostBiome = Host;
			R.MinDepth = MinDepth;
			R.MaxDepth = MaxDepth;
			R.Abundance = Abundance;
			return R;
		}
	} // namespace Detail

	inline PlanetArchetype TemperateHome()
	{
		using namespace Detail;
		using VK = VegetationKind;
		PlanetArchetype A;
		A.Name = "TemperateHome";
		A.Description = "Garden world: blue oceans, forested continents, equatorial rainforest, subtropical deserts, alpine ranges and polar ice.";
		A.Kind = WorldKind::Rocky;
		A.DefaultRadius = 500000.0;
		A.SurfaceGravity = 9.81;

		TerrainShape& T = A.Terrain;
		T.Warp = Layer(NoiseKind::Fbm, 120000.0, 2, 0.5, 11);
		T.WarpAmplitude = 30000.0;
		T.Continents = Layer(NoiseKind::Fbm, 220000.0, 5, 0.5, 21);
		T.SeaLevelBias = -0.04;
		T.LandHeight = 700.0;
		T.OceanDepth = 3000.0;
		T.bHasOcean = true;
		T.Mountains = Layer(NoiseKind::Ridged, 45000.0, 6, 0.5, 31);
		T.MountainHeight = 2600.0;
		T.MountainMaskStart = 0.06;
		T.MountainMaskEnd = 0.38;
		T.Hills = Layer(NoiseKind::Fbm, 7000.0, 6, 0.5, 41, 0.4);
		T.HillHeight = 180.0;
		T.Detail = Layer(NoiseKind::Fbm, 300.0, 8, 0.5, 51);
		T.DetailHeight = 8.0;

		ClimateModel& C = A.Climate;
		C.EquatorTempC = 32.0;
		C.PoleTempC = -22.0;
		C.LatitudeCurve = 0.85;
		C.LapseRatePerKm = 6.5;
		C.TemperatureNoiseC = 5.0;
		C.MoistureBase = 0.52;
		C.MoistureNoiseAmount = 1.0;
		C.ContinentalDrying = 0.3;
		C.InlandScale = 3.0;

		BiomeDef Ocean = Biome("Ocean", {28, 70, 140}, 15.0, 40.0, 0.5, 1.0, Mat::Silt, Mat::Sand, Mat::Rock);
		Ocean.MaxAltitude = -8.0;
		Ocean.Vegetation = {
			Veg("Kelp", VK::Kelp, 0.6, 0.5, 0.6, 1.6, -40.0, -3.0),
			Veg("Coral", VK::Coral, 0.3, 0.4, 0.5, 1.4, -25.0, -2.0, true)};

		BiomeDef Beach = Biome("Beach", {226, 210, 160}, 18.0, 30.0, 0.5, 1.0, Mat::Sand, Mat::Sand, Mat::Rock);
		Beach.MinAltitude = -6.0;
		Beach.MaxAltitude = 3.0;
		Beach.Vegetation = {Veg("Beach Palm", VK::Tree, 0.08, 0.3, 0.8, 1.2, 1.0, 5.0)};

		BiomeDef Forest = Biome("Temperate Forest", {52, 110, 46}, 11.0, 7.0, 0.62, 0.2, Mat::ForestFloor, Mat::Dirt, Mat::Rock);
		Forest.MinAltitude = 0.0;
		Forest.MaxAltitude = 2200.0;
		Forest.Relief = Layer(NoiseKind::Fbm, 60.0, 3, 0.5, 201);
		Forest.ReliefHeight = 1.5;
		Forest.Vegetation = {
			Veg("Broadleaf Tree", VK::Tree, 2.5, 0.7, 0.8, 1.4),
			Veg("Conifer", VK::Tree, 1.2, 0.9, 0.8, 1.5),
			Veg("Fern", VK::Shrub, 6.0, 1.0, 0.6, 1.3),
			Veg("Forest Grass", VK::Grass, 60.0, 0.8, 0.7, 1.2, -1.0e9, 1.0e9, true),
			Veg("Wildflowers", VK::Flower, 8.0, 0.6, 0.7, 1.1, -1.0e9, 1.0e9, true),
			Veg("Mossy Boulder", VK::Rock, 0.15, 1.2, 0.5, 2.0, -1.0e9, 1.0e9, true)};

		BiomeDef Rainforest = Biome("Rainforest", {18, 96, 38}, 26.0, 5.0, 0.8, 0.2, Mat::Moss, Mat::Mud, Mat::Rock);
		Rainforest.MinAltitude = 0.0;
		Rainforest.MaxAltitude = 1600.0;
		Rainforest.Relief = Layer(NoiseKind::Billow, 40.0, 3, 0.5, 202);
		Rainforest.ReliefHeight = 2.0;
		Rainforest.Vegetation = {
			Veg("Canopy Giant", VK::Tree, 2.5, 0.8, 1.0, 1.8),
			Veg("Palm", VK::Tree, 1.5, 0.7, 0.8, 1.3),
			Veg("Giant Fern", VK::Shrub, 10.0, 1.1, 0.7, 1.5),
			Veg("Orchid Vine", VK::Flower, 6.0, 1.2, 0.6, 1.2),
			Veg("Jungle Undergrowth", VK::Grass, 80.0, 1.0, 0.8, 1.4, -1.0e9, 1.0e9, true)};

		BiomeDef Desert = Biome("Desert", {222, 186, 112}, 27.0, 9.0, 0.08, 0.17, Mat::Sand, Mat::Sandstone, Mat::Sandstone);
		Desert.MinAltitude = 0.0;
		Desert.Relief = Layer(NoiseKind::Billow, 220.0, 3, 0.45, 203);
		Desert.ReliefHeight = 18.0;
		Desert.CliffSlope = 0.9;
		Desert.Vegetation = {
			Veg("Saguaro", VK::Cactus, 0.15, 0.4, 0.7, 1.4),
			Veg("Dry Shrub", VK::Shrub, 0.3, 0.6, 0.6, 1.2),
			Veg("Desert Boulder", VK::Rock, 0.1, 1.5, 0.5, 2.5, -1.0e9, 1.0e9, true)};

		BiomeDef Savanna = Biome("Savanna", {170, 170, 80}, 21.0, 6.0, 0.36, 0.13, Mat::Grass, Mat::Dirt, Mat::Rock);
		Savanna.MinAltitude = 0.0;
		Savanna.Vegetation = {
			Veg("Acacia", VK::Tree, 0.2, 0.5, 0.8, 1.4),
			Veg("Tall Grass", VK::Grass, 140.0, 0.7, 0.8, 1.3, -1.0e9, 1.0e9, true),
			Veg("Thorn Bush", VK::Shrub, 1.0, 0.7, 0.6, 1.2)};

		BiomeDef Tundra = Biome("Tundra", {140, 150, 120}, -6.0, 6.0, 0.45, 0.4, Mat::Permafrost, Mat::Gravel, Mat::Rock);
		Tundra.MinAltitude = 0.0;
		Tundra.Vegetation = {
			Veg("Lichen Boulder", VK::Rock, 0.3, 1.2, 0.5, 2.0, -1.0e9, 1.0e9, true),
			Veg("Dwarf Birch", VK::Shrub, 2.0, 0.6, 0.5, 1.0),
			Veg("Tussock Grass", VK::Grass, 30.0, 0.7, 0.6, 1.1, -1.0e9, 1.0e9, true)};

		BiomeDef Glacier = Biome("Glacier", {236, 242, 250}, -24.0, 9.0, 0.5, 0.6, Mat::Snow, Mat::Ice, Mat::Ice);
		Glacier.MinAltitude = -8.0;
		Glacier.CliffSlope = 1.4;

		BiomeDef Alpine = Biome("Alpine", {128, 124, 118}, -2.0, 8.0, 0.5, 0.6, Mat::Gravel, Mat::Rock, Mat::Granite);
		Alpine.MinAltitude = 1400.0;
		Alpine.CliffSlope = 0.8;
		Alpine.Vegetation = {Veg("Alpine Cushion", VK::Shrub, 1.0, 0.7, 0.4, 0.9)};

		BiomeDef Boreal = Biome("Boreal Forest", {38, 84, 60}, 1.0, 6.0, 0.6, 0.25, Mat::ForestFloor, Mat::Dirt, Mat::Granite);
		Boreal.MinAltitude = 0.0;
		Boreal.MaxAltitude = 1800.0;
		Boreal.Relief = Layer(NoiseKind::Fbm, 80.0, 3, 0.5, 204);
		Boreal.ReliefHeight = 1.2;
		Boreal.Vegetation = {
			Veg("Spruce", VK::Tree, 3.0, 0.9, 0.8, 1.5),
			Veg("Birch", VK::Tree, 0.6, 0.7, 0.8, 1.2),
			Veg("Blueberry Shrub", VK::Shrub, 5.0, 0.8, 0.6, 1.1),
			Veg("Moss Carpet", VK::Grass, 40.0, 0.9, 0.7, 1.2, -1.0e9, 1.0e9, true),
			Veg("Lichen Boulder", VK::Rock, 0.2, 1.2, 0.5, 2.0, -1.0e9, 1.0e9, true)};

		BiomeDef Grassland = Biome("Temperate Grassland", {132, 168, 74}, 13.0, 7.0, 0.4, 0.1, Mat::Grass, Mat::Dirt, Mat::Rock);
		Grassland.MinAltitude = 0.0;
		Grassland.MaxAltitude = 1800.0;
		Grassland.Relief = Layer(NoiseKind::Fbm, 140.0, 3, 0.5, 205);
		Grassland.ReliefHeight = 2.0;
		Grassland.Vegetation = {
			Veg("Meadow Grass", VK::Grass, 160.0, 0.8, 0.7, 1.3, -1.0e9, 1.0e9, true),
			Veg("Wildflowers", VK::Flower, 20.0, 0.6, 0.7, 1.1, -1.0e9, 1.0e9, true),
			Veg("Lone Oak", VK::Tree, 0.04, 0.4, 0.9, 1.5),
			Veg("Hedge Shrub", VK::Shrub, 0.5, 0.6, 0.7, 1.2)};

		BiomeDef Wetland = Biome("Wetland", {64, 110, 84}, 18.0, 6.0, 0.7, 0.1, Mat::Mud, Mat::Clay, Mat::Rock);
		Wetland.MinAltitude = 0.0;
		Wetland.MaxAltitude = 300.0;
		Wetland.Vegetation = {
			Veg("Reeds", VK::Grass, 90.0, 0.4, 0.8, 1.3, -1.0e9, 1.0e9, true),
			Veg("Swamp Cypress", VK::Tree, 0.8, 0.4, 0.8, 1.4),
			Veg("Marsh Shrub", VK::Shrub, 4.0, 0.5, 0.6, 1.1)};

		BiomeDef Scrub = Biome("Mediterranean Scrub", {150, 140, 80}, 20.0, 5.0, 0.26, 0.09, Mat::Dirt, Mat::Clay, Mat::Limestone);
		Scrub.MinAltitude = 0.0;
		Scrub.MaxAltitude = 1500.0;
		Scrub.Vegetation = {
			Veg("Olive Tree", VK::Tree, 0.3, 0.6, 0.7, 1.2),
			Veg("Maquis Shrub", VK::Shrub, 4.0, 0.8, 0.6, 1.2),
			Veg("Dry Grass", VK::Grass, 50.0, 0.8, 0.6, 1.1, -1.0e9, 1.0e9, true),
			Veg("Limestone Boulder", VK::Rock, 0.2, 1.4, 0.5, 2.2, -1.0e9, 1.0e9, true)};

		A.Biomes = {Ocean, Beach, Forest, Rainforest, Desert, Savanna, Tundra, Glacier, Alpine, Boreal, Grassland, Wetland, Scrub};
		A.BiomeBlendWidth = 0.35;
		A.BiomeAltitudeSoftness = 60.0;

		A.Strata.Layers = {{Mat::Limestone, 30.0}, {Mat::Sandstone, 60.0}, {Mat::Clay, 15.0}, {Mat::Limestone, 90.0}};
		A.Strata.BedrockMaterial = Mat::Granite;
		A.Strata.Warp = Layer(NoiseKind::Fbm, 900.0, 3, 0.5, 91);
		A.Strata.WarpAmplitude = 25.0;

		A.Caves.bEnabled = true;
		A.Caves.Tunnels = Layer(NoiseKind::Fbm, 260.0, 3, 0.45, 101);
		A.Caves.Radius = 0.07;
		A.Caves.MinDepth = -4.0;
		A.Caves.MaxDepth = 500.0;
		A.Caves.RegionMask = Layer(NoiseKind::Fbm, 8000.0, 2, 0.5, 111);
		A.Caves.RegionThreshold = 0.15;
		A.Caves.MaxLod = 3;

		A.Landmarks = {
			Landmark("Ancient impact basins", LandmarkKind::Crater, 80000.0, 0.15, 3000.0, 9000.0, 0.0, 0.0, 0.08, 0.3),
			Landmark("Mesas", LandmarkKind::Mesa, 24000.0, 0.3, 600.0, 2000.0, 80.0, 220.0),
			Landmark("Sea stacks and spires", LandmarkKind::Spire, 6000.0, 0.25, 25.0, 60.0, 80.0, 260.0)};

		// Ruins of a vanished civilisation, reclaimed by moss and forest (Horizon-style overgrowth).
		{
			RuinLayer Old = Ruins("Overgrown ruins", {"ArchGate", "Colonnade", "Hall", "Watchtower", "Aqueduct"}, 2400.0, 0.6, Mat::Masonry, Mat::Moss);
			Old.DecayMin = 0.25;
			Old.DecayMax = 0.7; // Kanpeki: at 0.85 many sites read as a low wall under the canopy
			Old.MaxAltitude = 2600.0;
			Old.GladeClear = 9.0; // a clearing in the forest, so the stones read from afar
			Old.GladeThin = 14.0;
			Old.CoverAmount = 0.75;
			Old.ErosionAmount = 0.15;
			Old.Biomes = {"Temperate Forest", "Rainforest", "Temperate Grassland", "Mediterranean Scrub", "Savanna", "Boreal Forest", "Wetland", "Desert"};
			RuinLayer Stones = Ruins("Standing stones", {"StoneCircle"}, 4200.0, 0.45, Mat::Granite, Mat::Moss);
			Stones.DecayMin = 0.1;
			Stones.DecayMax = 0.6;
			Stones.ScaleMin = 0.8;
			Stones.ScaleMax = 1.25;
			Stones.CoverAmount = 0.5;
			Stones.ErosionAmount = 0.18;
			Stones.GladeClear = 7.0;
			Stones.GladeThin = 10.0;
			Stones.Biomes = {"Temperate Grassland", "Tundra", "Alpine", "Boreal Forest", "Temperate Forest", "Mediterranean Scrub", "Wetland"};
			RuinLayer Mono = Ruins("Monoliths", {"Monolith"}, 14000.0, 0.45, Mat::DarkMonolith, Mat::Moss);
			Mono.DecayMin = 0.0;
			Mono.DecayMax = 0.25;
			Mono.ScaleMin = 0.9;
			Mono.ScaleMax = 1.5;
			Mono.MaxSlope = 0.4;
			Mono.CoverAmount = 0.35;
			Mono.ErosionAmount = 0.05;
			Mono.GladeClear = 12.0;
			Mono.GladeThin = 16.0;
			Mono.Biomes = {"Desert", "Savanna", "Tundra", "Alpine", "Temperate Grassland", "Mediterranean Scrub", "Temperate Forest", "Rainforest", "Boreal Forest"};
			A.Ruins = {Old, Stones, Mono};
		}

		A.Lakes.bEnabled = true;
		A.Lakes.CellSize = 6000.0;
		A.Lakes.Probability = 0.55;
		A.Lakes.RadiusMin = 120.0;
		A.Lakes.RadiusMax = 650.0;
		A.Lakes.MinMoisture = 0.3;
		A.Lakes.ShoreVegetation = {
			Veg("Reeds", VK::Grass, 140.0, 0.35, 0.8, 1.3, -1.0e9, 1.0e9, true),
			Veg("Cattails", VK::Flower, 25.0, 0.35, 0.8, 1.2, -1.0e9, 1.0e9, true),
			Veg("Willow", VK::Tree, 0.8, 0.3, 0.8, 1.3)};

		A.Atmosphere = AtmosphereDef{};
		A.Atmosphere.CloudCoverage = 0.45;    // fair-weather cumulus is the usual sky
		A.Atmosphere.CloudBase = 1400.0;      // cumulus over temperate land
		A.Atmosphere.CloudThickness = 8500.0;
		A.Atmosphere.Precipitation = 1.0;
		A.Atmosphere.Storminess = 0.45;       // summer thunderstorms over the rainforest belt
		A.Atmosphere.WindSpeed = 14.0;

		WorldPossibilities& W = A.World;
		W.Resources = {
			Resource("Iron ore", "Alpine", 5.0, 80.0, 0.6),
			Resource("Copper", "Desert", 10.0, 60.0, 0.4),
			Resource("Timber", "Temperate Forest", 0.0, 0.0, 0.9),
			Resource("Medicinal flora", "Rainforest", 0.0, 0.0, 0.7),
			Resource("Fresh water", "", 0.0, 30.0, 0.8)};
		W.Hazards = {"Thunderstorms", "Cold exposure (poles, peaks)", "Heat exposure (deserts)"};
		W.Activities = {"Hiking", "Caving", "Canyon and coastline flying", "Mesa landings", "Sailing", "Ruin exploration"};
		W.MeanWindSpeed = 6.0;
		W.Turbulence = 0.25;
		W.RadioReception = 1.0;
		W.RadioInterference = 0.02;
		return A;
	}

	inline PlanetArchetype AirlessMoon()
	{
		using namespace Detail;
		PlanetArchetype A;
		A.Name = "AirlessMoon";
		A.Description = "Airless, cratered moon: bright highlands, dark basalt maria, ice in polar cold traps, lava tubes below.";
		A.Kind = WorldKind::Rocky;
		A.DefaultRadius = 150000.0;
		A.SurfaceGravity = 1.62;

		TerrainShape& T = A.Terrain;
		T.WarpAmplitude = 0.0;
		T.Continents = Layer(NoiseKind::Fbm, 60000.0, 4, 0.5, 21);
		T.SeaLevelBias = 0.1;
		T.LandHeight = 700.0;
		T.OceanDepth = 900.0;
		T.bHasOcean = false;
		T.Mountains = Layer(NoiseKind::Ridged, 18000.0, 5, 0.5, 31);
		T.MountainHeight = 900.0;
		T.MountainMaskStart = 0.15;
		T.MountainMaskEnd = 0.5;
		T.Hills = Layer(NoiseKind::Fbm, 3000.0, 5, 0.5, 41);
		T.HillHeight = 90.0;
		T.Detail = Layer(NoiseKind::Fbm, 120.0, 7, 0.5, 51);
		T.DetailHeight = 3.0;

		ClimateModel& C = A.Climate;
		C.EquatorTempC = 110.0;
		C.PoleTempC = -180.0;
		C.LatitudeCurve = 0.0;
		C.LapseRatePerKm = 0.0;
		C.TemperatureNoiseC = 0.0;
		C.MoistureBase = 0.5;
		C.MoistureNoiseAmount = 0.3;
		C.ContinentalDrying = 0.0;

		BiomeDef Highlands = Biome("Highlands", {168, 166, 160}, 40.0, 150.0, 0.5, 1.0, Mat::Regolith, Mat::Regolith, Mat::Rock);
		Highlands.MinAltitude = 0.0;
		Highlands.TopsoilDepth = 3.0;
		Highlands.SoilDepth = 8.0;
		Highlands.CliffSlope = 1.1;
		Highlands.Vegetation = {Veg("Ejecta Boulder", VegetationKind::Rock, 0.05, 1.5, 0.3, 4.0, -1.0e9, 1.0e9, true)};

		BiomeDef Maria = Biome("Maria", {78, 78, 82}, 40.0, 150.0, 0.5, 1.0, Mat::DarkRegolith, Mat::Basalt, Mat::Basalt);
		Maria.MaxAltitude = -80.0;
		Maria.TopsoilDepth = 2.0;
		Maria.SoilDepth = 6.0;
		Maria.Vegetation = {Veg("Basalt Boulder", VegetationKind::Rock, 0.03, 1.5, 0.3, 3.0, -1.0e9, 1.0e9, true)};

		BiomeDef Polar = Biome("Polar cold trap", {150, 180, 200}, -178.0, 12.0, 0.5, 1.0, Mat::Permafrost, Mat::Ice, Mat::Rock);
		Polar.TopsoilDepth = 1.0;
		Polar.SoilDepth = 20.0;

		A.Biomes = {Highlands, Maria, Polar};
		A.BiomeBlendWidth = 0.4;
		A.BiomeAltitudeSoftness = 80.0;

		A.Strata.Layers = {{Mat::Regolith, 4.0}, {Mat::Basalt, 80.0}, {Mat::Rock, 200.0}};
		A.Strata.BedrockMaterial = Mat::Basalt;
		A.Strata.WarpAmplitude = 15.0;

		A.Caves.bEnabled = true;
		A.Caves.Tunnels = Layer(NoiseKind::Fbm, 500.0, 2, 0.4, 101);
		A.Caves.Radius = 0.05;
		A.Caves.MinDepth = 15.0;
		A.Caves.MaxDepth = 250.0;
		A.Caves.RegionMask = Layer(NoiseKind::Fbm, 12000.0, 2, 0.5, 111);
		A.Caves.RegionThreshold = 0.3;
		A.Caves.MaxLod = 3;

		A.Landmarks = {
			Landmark("Impact basins", LandmarkKind::Crater, 48000.0, 0.45, 2500.0, 7500.0, 0.0, 0.0, 0.12, 0.2),
			Landmark("Large craters", LandmarkKind::Crater, 8000.0, 0.55, 300.0, 1200.0, 0.0, 0.0, 0.2, 0.25),
			Landmark("Small craters", LandmarkKind::Crater, 1600.0, 0.6, 50.0, 240.0, 0.0, 0.0, 0.22, 0.25),
			Landmark("Micro craters", LandmarkKind::Crater, 200.0, 0.5, 4.0, 30.0, 0.0, 0.0, 0.25, 0.2)};

		// Lifeless: no ruins of a people, only rare enigmatic black shards half-buried in dust.
		{
			RuinLayer Shards = Ruins("Enigmatic shards", {"ShardRing", "Monolith"}, 22000.0, 0.5, Mat::DarkMonolith, Mat::Regolith);
			Shards.MinAltitude = -1.0e9;
			Shards.MaxSlope = 0.35;
			Shards.DecayMin = 0.0;
			Shards.DecayMax = 0.3;
			Shards.BurialMin = 0.02;
			Shards.BurialMax = 0.12;
			Shards.ErosionAmount = 0.03;
			Shards.CoverHeight = 0.6;
			Shards.CoverAmount = 0.7;
			Shards.bCoverFollowsMoisture = false;
			Shards.BlendRadius = 0.5;
			A.Ruins = {Shards};
		}

		A.Atmosphere.SeaLevelDensity = 0.0;
		A.Atmosphere.SeaLevelPressure = 0.0;
		A.Atmosphere.SeaLevelTemperatureK = 250.0;
		A.Atmosphere.bBreathable = false;
		A.Atmosphere.Composition = "none";
		A.Atmosphere.CloudCoverage = 0.0;
		A.Atmosphere.SkyTint = {0, 0, 0};

		WorldPossibilities& W = A.World;
		W.Resources = {
			Resource("Helium-3", "Maria", 0.0, 3.0, 0.4),
			Resource("Water ice", "Polar cold trap", 0.0, 20.0, 0.7),
			Resource("Titanium (ilmenite)", "Maria", 0.0, 10.0, 0.5)};
		W.Hazards = {"Vacuum", "Radiation", "Thermal extremes", "Micrometeorites"};
		W.Activities = {"Low-g bounding", "Lava tube exploration", "Crater rim survey", "Earthrise viewing", "Shard ring survey"};
		W.MeanWindSpeed = 0.0;
		W.Turbulence = 0.0;
		W.RadioReception = 0.7;
		W.RadioInterference = 0.1;
		return A;
	}

	inline PlanetArchetype DuneWorld()
	{
		using namespace Detail;
		using VK = VegetationKind;
		PlanetArchetype A;
		A.Name = "DuneWorld";
		A.Description = "Hot arid world: red sand seas, rock deserts, salt flats in dry basins, badlands, mesas and hoodoos, rare oases.";
		A.Kind = WorldKind::Rocky;
		A.DefaultRadius = 620000.0;
		A.SurfaceGravity = 7.4;

		TerrainShape& T = A.Terrain;
		T.Warp = Layer(NoiseKind::Fbm, 90000.0, 2, 0.5, 11);
		T.WarpAmplitude = 20000.0;
		T.Continents = Layer(NoiseKind::Fbm, 160000.0, 5, 0.5, 21);
		T.SeaLevelBias = 0.25;
		T.LandHeight = 900.0;
		T.OceanDepth = 700.0;
		T.bHasOcean = false;
		T.Mountains = Layer(NoiseKind::Ridged, 30000.0, 6, 0.5, 31);
		T.MountainHeight = 1800.0;
		T.MountainMaskStart = 0.3;
		T.MountainMaskEnd = 0.7;
		T.Hills = Layer(NoiseKind::Fbm, 5000.0, 6, 0.5, 41, 0.3);
		T.HillHeight = 120.0;
		T.Detail = Layer(NoiseKind::Fbm, 250.0, 7, 0.5, 51);
		T.DetailHeight = 6.0;

		ClimateModel& C = A.Climate;
		C.EquatorTempC = 48.0;
		C.PoleTempC = 8.0;
		C.LatitudeCurve = 0.5;
		C.LapseRatePerKm = 7.0;
		C.TemperatureNoiseC = 5.0;
		C.MoistureBase = 0.14;
		C.MoistureNoiseAmount = 0.6;
		C.ContinentalDrying = 0.1;

		BiomeDef Erg = Biome("Erg (sand sea)", {214, 120, 66}, 40.0, 12.0, 0.06, 0.15, Mat::RedSand, Mat::Sand, Mat::Sandstone);
		Erg.MinAltitude = -100.0;
		Erg.Relief = Layer(NoiseKind::Billow, 260.0, 3, 0.4, 203);
		Erg.ReliefHeight = 35.0;
		Erg.CliffSlope = 1.3;
		Erg.TopsoilDepth = 3.0;
		Erg.SoilDepth = 12.0;
		Erg.Vegetation = {Veg("Dune Grass", VK::Grass, 0.2, 0.4, 0.6, 1.0, -1.0e9, 1.0e9, true)};

		BiomeDef Hamada = Biome("Hamada (rock desert)", {150, 112, 82}, 32.0, 10.0, 0.2, 0.12, Mat::Gravel, Mat::Sandstone, Mat::Sandstone);
		Hamada.Vegetation = {
			Veg("Wind-carved Boulder", VK::Rock, 0.2, 1.5, 0.5, 3.0, -1.0e9, 1.0e9, true),
			Veg("Dry Shrub", VK::Shrub, 0.3, 0.6, 0.5, 1.0)};

		BiomeDef Salt = Biome("Salt flats", {236, 230, 220}, 40.0, 30.0, 0.1, 0.5, Mat::Salt, Mat::Clay, Mat::Clay);
		Salt.MaxAltitude = -60.0;
		Salt.TopsoilDepth = 0.5;

		BiomeDef Badlands = Biome("Badlands", {176, 96, 70}, 30.0, 12.0, 0.15, 0.2, Mat::Clay, Mat::Sandstone, Mat::Sandstone);
		Badlands.MinAltitude = 400.0;
		Badlands.Relief = Layer(NoiseKind::Ridged, 180.0, 3, 0.5, 204);
		Badlands.ReliefHeight = 20.0;
		Badlands.CliffSlope = 0.7;

		BiomeDef Oasis = Biome("Oasis", {70, 140, 70}, 32.0, 12.0, 0.42, 0.12, Mat::Grass, Mat::Mud, Mat::Rock);
		Oasis.MaxAltitude = 600.0;
		Oasis.Vegetation = {
			Veg("Date Palm", VK::Tree, 1.5, 0.4, 0.8, 1.3),
			Veg("Reeds", VK::Grass, 10.0, 0.3, 0.7, 1.2, -1.0e9, 1.0e9, true)};

		BiomeDef Steppe = Biome("Cold steppe", {150, 140, 100}, 6.0, 10.0, 0.25, 0.2, Mat::Gravel, Mat::Dirt, Mat::Rock);
		Steppe.Vegetation = {
			Veg("Saltbush", VK::Shrub, 1.0, 0.6, 0.5, 1.0),
			Veg("Bunch Grass", VK::Grass, 4.0, 0.7, 0.6, 1.0, -1.0e9, 1.0e9, true)};

		A.Biomes = {Erg, Hamada, Salt, Badlands, Oasis, Steppe};

		// Rare oasis pools: only where the climate is wet enough (the oasis niche). No sea to breach.
		A.Lakes.bEnabled = true;
		A.Lakes.CellSize = 5000.0;
		A.Lakes.Probability = 0.6;
		A.Lakes.RadiusMin = 60.0;
		A.Lakes.RadiusMax = 300.0;
		A.Lakes.MaxDepth = 12.0;
		A.Lakes.MinAltitude = -1.0e4;
		A.Lakes.MinMoisture = 0.36;
		A.Lakes.BedMaterial = Mat::Mud;
		A.Lakes.ShoreMaterial = Mat::Sand;
		A.Lakes.ShoreVegetation = {
			Veg("Reeds", VegetationKind::Grass, 120.0, 0.35, 0.8, 1.3, -1.0e9, 1.0e9, true),
			Veg("Date Palm", VegetationKind::Tree, 2.0, 0.3, 0.8, 1.3)};
		A.BiomeBlendWidth = 0.3;
		A.BiomeAltitudeSoftness = 80.0;

		A.Strata.Layers = {{Mat::Sandstone, 40.0}, {Mat::Clay, 10.0}, {Mat::Sandstone, 70.0}, {Mat::Limestone, 60.0}};
		A.Strata.BedrockMaterial = Mat::Granite;
		A.Strata.WarpAmplitude = 35.0;

		A.Caves.bEnabled = true;
		A.Caves.Tunnels = Layer(NoiseKind::Fbm, 200.0, 3, 0.45, 101);
		A.Caves.Radius = 0.06;
		A.Caves.MinDepth = -3.0;
		A.Caves.MaxDepth = 300.0;
		A.Caves.RegionThreshold = 0.2;

		A.Landmarks = {
			Landmark("Old craters", LandmarkKind::Crater, 60000.0, 0.2, 2000.0, 6000.0, 0.0, 0.0, 0.1, 0.25),
			Landmark("Mesas", LandmarkKind::Mesa, 12000.0, 0.45, 300.0, 1100.0, 60.0, 260.0),
			Landmark("Hoodoos", LandmarkKind::Spire, 2000.0, 0.35, 8.0, 30.0, 25.0, 90.0)};

		// Sand-drowned temples and wind-scoured arches of a desert empire.
		{
			RuinLayer Temples = Ruins("Buried temples", {"StepTemple", "Colonnade", "Monolith"}, 6000.0, 0.5, Mat::SandstoneBlock, Mat::RedSand);
			Temples.MinAltitude = -1.0e9;
			Temples.BurialMin = 0.06;
			Temples.BurialMax = 0.3;
			Temples.DecayMin = 0.2;
			Temples.DecayMax = 0.7;
			Temples.ErosionAmount = 0.2;
			Temples.CoverHeight = 2.5;
			Temples.CoverAmount = 0.85;
			Temples.bCoverFollowsMoisture = false;
			Temples.BlendRadius = 1.4;
			RuinLayer Arches = Ruins("Desert arches", {"ArchGate", "Aqueduct", "Watchtower", "Hall"}, 3000.0, 0.45, Mat::SandstoneBlock, Mat::RedSand);
			Arches.MinAltitude = -1.0e9;
			Arches.BurialMin = 0.03;
			Arches.BurialMax = 0.25;
			Arches.DecayMin = 0.3;
			Arches.DecayMax = 0.85;
			Arches.ErosionAmount = 0.22;
			Arches.CoverHeight = 1.8;
			Arches.CoverAmount = 0.8;
			Arches.bCoverFollowsMoisture = false;
			Arches.BlendRadius = 1.2;
			A.Ruins = {Temples, Arches};
		}

		A.Atmosphere.SeaLevelDensity = 0.9;
		A.Atmosphere.ScaleHeight = 9500.0;
		A.Atmosphere.SeaLevelPressure = 76000.0;
		A.Atmosphere.SeaLevelTemperatureK = 315.0;
		A.Atmosphere.bBreathable = true;
		A.Atmosphere.Composition = "N2/O2/Ar, fine dust";
		A.Atmosphere.CloudCoverage = 0.1;
		A.Atmosphere.SkyTint = {220, 170, 120};
		A.Atmosphere.CloudBase = 4500.0;      // high, thin, dusty cloud deck
		A.Atmosphere.CloudThickness = 3000.0;
		A.Atmosphere.CloudTint = {240, 214, 186};
		A.Atmosphere.Precipitation = 0.05;    // a shower over an oasis, rarely
		A.Atmosphere.Storminess = 0.05;
		A.Atmosphere.DustStorms = 0.7;        // the haboob world
		A.Atmosphere.DustColor = {206, 140, 82};
		A.Atmosphere.WindSpeed = 22.0;

		WorldPossibilities& W = A.World;
		W.Resources = {
			Resource("Glass sand", "Erg (sand sea)", 0.0, 10.0, 0.9),
			Resource("Lithium salts", "Salt flats", 0.0, 5.0, 0.7),
			Resource("Iron oxide", "Badlands", 0.0, 40.0, 0.6),
			Resource("Water", "Oasis", 0.0, 30.0, 0.3)};
		W.Hazards = {"Sandstorms", "Extreme heat", "Dehydration", "Flash floods (badlands)"};
		W.Activities = {"Dune skimming", "Canyon racing", "Hoodoo climbing", "Oasis hunting", "Temple hunting"};
		W.MeanWindSpeed = 11.0;
		W.Turbulence = 0.45;
		W.RadioReception = 0.8;
		W.RadioInterference = 0.25;
		return A;
	}

	inline PlanetArchetype CloudGiant()
	{
		using namespace Detail;
		using VK = VegetationKind;
		PlanetArchetype A;
		A.Name = "CloudGiant";
		A.Description = "Gas giant with no surface: banded clouds over a crushing core, floating sky islands with meadows, crystal reefs and spore forests.";
		A.Kind = WorldKind::GasGiant;
		A.DefaultRadius = 2400000.0;
		A.SurfaceGravity = 11.0;

		ClimateModel& C = A.Climate;
		C.EquatorTempC = 20.0;
		C.PoleTempC = -30.0;
		C.LatitudeCurve = 0.5;
		C.LapseRatePerKm = 1.5;
		C.TemperatureNoiseC = 6.0;
		C.MoistureBase = 0.6;
		C.MoistureNoiseAmount = 0.8;
		C.ContinentalDrying = 0.0;

		BiomeDef Meadow = Biome("Sky meadow", {110, 180, 120}, 10.0, 12.0, 0.55, 0.3, Mat::SkyLoam, Mat::Dirt, Mat::Pumice);
		Meadow.Vegetation = {
			Veg("Balloon Tree", VK::Tree, 1.5, 0.6, 0.8, 1.6),
			Veg("Floating Grass", VK::Grass, 20.0, 0.8, 0.7, 1.2, -1.0e9, 1.0e9, true),
			Veg("Glowcap", VK::Fungus, 2.0, 0.8, 0.5, 1.2)};
		BiomeDef Reef = Biome("Crystal reef", {160, 120, 230}, -18.0, 12.0, 0.4, 0.4, Mat::Crystal, Mat::Pumice, Mat::Pumice);
		Reef.Vegetation = {Veg("Crystal Cluster", VK::Crystal, 1.0, 1.5, 0.5, 3.0, -1.0e9, 1.0e9, true)};
		BiomeDef Spore = Biome("Spore forest", {60, 120, 90}, 18.0, 8.0, 0.85, 0.15, Mat::Moss, Mat::Mud, Mat::Pumice);
		Spore.Vegetation = {
			Veg("Giant Fungus", VK::Fungus, 2.0, 0.7, 1.0, 2.5),
			Veg("Spore Puff", VK::Fungus, 8.0, 0.9, 0.4, 0.9)};
		A.Biomes = {Meadow, Reef, Spore};

		GasWorldDef& G = A.Gas;
		G.CoreRadiusFraction = 0.35;
		G.CoreMaterial = Mat::Basalt;
		G.IslandCellSize = 9000.0;
		G.IslandProbability = 0.4;
		G.IslandRadiusMin = 400.0;
		G.IslandRadiusMax = 1600.0;
		G.IslandAltitudeMin = 2000.0;
		G.IslandAltitudeMax = 12000.0;
		G.IslandNoiseAmount = 60.0;
		G.IslandRockMaterial = Mat::Pumice;
		G.BandColors = {{236, 226, 200}, {200, 160, 110}, {176, 96, 60}, {240, 236, 226}, {150, 110, 80}, {214, 196, 160}};

		A.Atmosphere.SeaLevelDensity = 1.6;
		A.Atmosphere.ScaleHeight = 27000.0;
		A.Atmosphere.SeaLevelPressure = 160000.0;
		A.Atmosphere.SeaLevelTemperatureK = 165.0;
		A.Atmosphere.bBreathable = false;
		A.Atmosphere.Composition = "H2/He, NH3 clouds";
		A.Atmosphere.CloudCoverage = 1.0;
		A.Atmosphere.SkyTint = {210, 180, 140};
		A.Atmosphere.CloudBase = 0.0;         // decks from the island tops upward
		A.Atmosphere.CloudThickness = 20000.0;
		A.Atmosphere.CloudTint = {236, 214, 176}; // ammonia ice, tan
		A.Atmosphere.Precipitation = 0.4;     // ammonia snow
		A.Atmosphere.Storminess = 0.8;        // giant convective storms, constant lightning
		A.Atmosphere.WindSpeed = 120.0;       // zonal jets

		WorldPossibilities& W = A.World;
		W.Resources = {
			Resource("Helium-3 (atmosphere scoop)", "", 0.0, 0.0, 0.9),
			Resource("Resonant crystal", "Crystal reef", 0.0, 15.0, 0.6),
			Resource("Spore extract", "Spore forest", 0.0, 0.0, 0.5)};
		W.Hazards = {"Crushing depths", "Toxic atmosphere", "Lightning storms", "Gale winds"};
		W.Activities = {"Island hopping", "Storm surfing", "Atmosphere skimming", "Sky-reef diving"};
		W.MeanWindSpeed = 45.0;
		W.Turbulence = 0.7;
		W.RadioReception = 0.5;
		W.RadioInterference = 0.6;
		return A;
	}

	inline PlanetArchetype Make(Id Preset)
	{
		switch (Preset)
		{
		case Id::TemperateHome: return TemperateHome();
		case Id::AirlessMoon: return AirlessMoon();
		case Id::DuneWorld: return DuneWorld();
		case Id::CloudGiant: return CloudGiant();
		case Id::Count: break;
		}
		return TemperateHome();
	}

	/** Seeds the WS0 test system uses for its bodies, so the preset planets replace the stubs 1:1. */
	constexpr uint64_t HomePlanetSeed = 0xAE7E4u;
	constexpr uint64_t MoonSeed = 0x4D00Eu;
	// WS6 star system (AVOrbital): the two outer worlds.
	constexpr uint64_t DuneWorldSeed = 0xD07E5u;
	constexpr uint64_t CloudGiantSeed = 0xC10D6u;
} // namespace AV::PlanetGen::Presets
