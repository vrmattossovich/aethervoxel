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
//   VolcanicWorld  420 km lifeless volcanic world (body "Cinder"): basalt lava fields, ash deserts,
//                  pumice slopes, fumarole fields, hundreds of erupting volcanoes, toxic thin air
//   FrozenMoon     260 km lifeless ice moon of the gas giant (body "Rime"): ice plains, blue-ice
//                  fields, penitente ridges, cryovolcanoes, blizzards in thin nitrogen air
//
// Every world also carries a HazardProfile (climate eras and natural disasters, AVCore
// Pure/AVHazards.h). TemperateHome keeps an empty one: the home planet stays calm.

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
		VolcanicWorld,
		FrozenMoon,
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

		/**
		 * Gives every altitude limit that has no fade yet one, so no two biomes meet along a hard contour.
		 * A hard limit changes the ground within one voxel and, where the reliefs differ, leaves a step
		 * (up to 13 m between DuneWorld's rock desert and badlands). Call after filling A.Biomes.
		 */
		inline void SoftenBiomeBorders(PlanetArchetype& A)
		{
			constexpr double Inland = 40.0; // m
			constexpr double Coast = 2.0;   // m; a beach is only a few metres high
			for (BiomeDef& B : A.Biomes)
			{
				if (B.MinAltitude > -1.0e8 && B.MinAltitudeFade == 0.0)
				{
					const bool bShore = A.Terrain.bHasOcean && B.MinAltitude == 0.0;
					if (bShore)
					{
						// Land plants and soil still stop at the waterline: the fade lies above it.
						B.MinAltitude = Coast;
					}
					B.MinAltitudeFade = bShore ? Coast : Inland;
				}
				if (B.MaxAltitude < 1.0e8 && B.MaxAltitudeFade == 0.0)
				{
					B.MaxAltitudeFade = A.Terrain.bHasOcean && B.MaxAltitude < 10.0 ? Coast : Inland;
				}
			}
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

		/** A plant or stone of the sea bed: temperature band, patches it shares, and how tall it stands. */
		/** Niche of a plant on a world with an ecology: light (0 deep shade .. 1 open) and soil moisture bands. */
		inline VegetationEntry In(VegetationEntry V, double MinLight, double MaxLight, double MinSoil = 0.0, double MaxSoil = 1.0)
		{
			V.MinLight = MinLight;
			V.MaxLight = MaxLight;
			V.MinSoil = MinSoil;
			V.MaxSoil = MaxSoil;
			return V;
		}

		/** Turf: a grass that paints the ground under it, too. */
		/**
		 * Share of the nominal tufts that are planted. The presets name densities at which 0.5 m tufts close the ground;
		 * half of them on ground in their own colour (av_terrain_layers.json, turf) look the same and cost less.
		 */
		constexpr double TurfShare = 0.5;

		/** The same turf in the ground's material from fewer tufts (Ecology::Turf counts them against CoverDensity). */
		inline void ThinTurf(std::vector<BiomeDef>& Biomes)
		{
			for (BiomeDef& B : Biomes)
			{
				for (VegetationEntry& V : B.Vegetation)
				{
					V.DensityPer100m2 *= V.bTurf ? TurfShare : 1.0;
				}
				B.CoverDensity *= TurfShare;
			}
		}

		inline VegetationEntry TurfOf(const char* Name, double Density, double MaxSlope, double MinScale, double MaxScale)
		{
			VegetationEntry V = Veg(Name, VegetationKind::Grass, Density, MaxSlope, MinScale, MaxScale, -1.0e9, 1.0e9, true);
			V.bTurf = true;
			return V;
		}

		/** Grows in patches of this size (see VegetationEntry::PatchSize). */
		/** Unmown grass, waist high. Density is the one inside a patch, where the tufts meet and little turf is left. */
		inline VegetationEntry TallGrassOf(const char* Name, double Density, double MinLight, double MinSoil, double MaxSoil, double Cover)
		{
			VegetationEntry V = In(Veg(Name, VegetationKind::Grass, Density, 0.5, 0.7, 1.3), MinLight, 1.0, MinSoil, MaxSoil);
			V.PatchSize = 15.0;
			V.PatchCover = Cover;
			V.PatchSalt = 24;
			V.bTallGrass = true;
			return V;
		}

		inline VegetationEntry Patchy(VegetationEntry V, double Size, double Cover, int32_t Salt)
		{
			V.PatchSize = Size;
			V.PatchCover = Cover;
			V.PatchSalt = Salt;
			return V;
		}

		inline VegetationEntry SeaVeg(VegetationEntry V, double MinTempC, double MaxTempC, double PatchSize, double PatchCover, int32_t PatchSalt, double GrowHeight)
		{
			V.bAquatic = true;
			V.MinTempC = MinTempC;
			V.MaxTempC = MaxTempC;
			V.PatchSize = PatchSize;
			V.PatchCover = PatchCover;
			V.PatchSalt = PatchSalt;
			V.GrowHeight = GrowHeight;
			return V;
		}

		inline FaunaEntry Sea(const char* Species, double PerHectare, int32_t GroupMin, int32_t GroupMax, double MinTempC, double MaxTempC,
			double MinDepth, double MaxDepth, double Reef = 0.0, double Kelp = 0.0)
		{
			FaunaEntry F;
			F.Species = Species;
			F.GroupsPerHectare = PerHectare;
			F.GroupMin = GroupMin;
			F.GroupMax = GroupMax;
			F.MinTempC = MinTempC;
			F.MaxTempC = MaxTempC;
			F.MinDepth = MinDepth;
			F.MaxDepth = MaxDepth;
			F.ReefAffinity = Reef;
			F.KelpAffinity = Kelp;
			return F;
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

		inline Hazard::HazardDef Hz(Hazard::Kind Kind, double MeanIntervalHours, double DurMin, double DurMax, double RMin, double RMax,
			double SevMin, double SevMax, double WarningLead, double MoveSpeed = 0.0, double LatMinDeg = 0.0, double LatMaxDeg = 90.0)
		{
			Hazard::HazardDef H;
			H.Type = Kind;
			H.MeanIntervalHours = MeanIntervalHours;
			H.DurationMin = DurMin;
			H.DurationMax = DurMax;
			H.RadiusMin = RMin;
			H.RadiusMax = RMax;
			H.SeverityMin = SevMin;
			H.SeverityMax = SevMax;
			H.WarningLead = WarningLead;
			H.MoveSpeed = MoveSpeed;
			H.LatitudeMinDeg = LatMinDeg;
			H.LatitudeMaxDeg = LatMaxDeg;
			return H;
		}

		inline Hazard::ClimateCycle Cycle(double Baseline, double Amplitude, double PeriodHours, double TempSwingC, double MoistureSwing = 0.0)
		{
			Hazard::ClimateCycle C;
			C.BaselineSeverity = Baseline;
			C.SeverityAmplitude = Amplitude;
			C.PeriodHours = PeriodHours;
			C.TemperatureSwingC = TempSwingC;
			C.MoistureSwing = MoistureSwing;
			return C;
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

		T.Map.File = "Aster.avmap";
		T.Map.StartLatitude = 43.07; // forest above a low plain with lakes, room for a take-off 325 m away, a cave at 850 m
		T.Map.StartLongitude = 59.19;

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
		Ocean.MaxAltitudeFade = 5.0; // silt runs into the beach's sand; with a hard limit it drew a stepped line on the reef
		// Warm shallows grow coral reefs, cool ones kelp forests; seagrass meadows fill the sand between.
		// The shelf crosses from the Beach biome into the Ocean biome, so both carry the same plants.
		constexpr double ReefSize = 55.0, KelpSize = 90.0;
		const std::vector<VegetationEntry> SeaFloor = {
			// Reef heads and gardens carry whole communities and make the reef; single colonies fill in between.
			SeaVeg(Veg("Reef Head", VK::Coral, 1.6, 0.8, 0.5, 1.6, -30.0, -3.0), 19.5, 40.0, ReefSize, 0.5, 1, 2.2),
			SeaVeg(Veg("Coral Garden", VK::Coral, 3.4, 0.7, 0.7, 1.5, -30.0, -1.8, true), 19.5, 40.0, ReefSize, 0.5, 1, 0.9),
			SeaVeg(Veg("Staghorn Coral", VK::Coral, 1.4, 0.7, 0.6, 1.8, -22.0, -2.0, true), 19.5, 40.0, ReefSize, 0.5, 1, 1.0),
			SeaVeg(Veg("Table Coral", VK::Coral, 0.9, 0.5, 0.7, 2.0, -18.0, -2.0), 19.5, 40.0, ReefSize, 0.5, 1, 0.8),
			SeaVeg(Veg("Brain Coral", VK::Coral, 0.8, 0.8, 0.5, 2.2, -28.0, -1.6, true), 19.5, 40.0, ReefSize, 0.55, 1, 0.6),
			SeaVeg(Veg("Plate Coral", VK::Coral, 0.8, 1.0, 0.7, 1.8, -32.0, -4.0, true), 19.5, 40.0, ReefSize, 0.5, 1, 0.7),
			SeaVeg(Veg("Sea Fan", VK::Coral, 0.9, 1.0, 0.6, 1.5, -32.0, -3.0), 19.5, 40.0, ReefSize, 0.5, 1, 1.2),
			SeaVeg(Veg("Tube Sponge", VK::Coral, 0.6, 0.9, 0.6, 1.5, -35.0, -4.0, true), 19.0, 40.0, ReefSize, 0.5, 1, 1.0),
			SeaVeg(Veg("Anemone", VK::Coral, 0.7, 0.9, 0.6, 1.4, -25.0, -2.0, true), 18.5, 40.0, ReefSize, 0.5, 1, 0.4),
			SeaVeg(Veg("Giant Kelp", VK::Kelp, 1.7, 0.7, 0.55, 1.8, -28.0, -4.5), 3.0, 17.5, KelpSize, 0.5, 2, 10.0),
			SeaVeg(Veg("Sea Boulder", VK::Rock, 0.5, 1.2, 0.5, 2.2, -60.0, -2.5, true), -5.0, 40.0, 0.0, 0.5, 0, 1.0),
			SeaVeg(Veg("Seagrass", VK::Grass, 26.0, 0.35, 0.6, 1.2, -12.0, -1.4, true), 8.0, 40.0, 70.0, 0.35, 3, 0.7)};
		Ocean.Vegetation = SeaFloor;

		BiomeDef Beach = Biome("Beach", {226, 210, 160}, 18.0, 30.0, 0.5, 1.0, Mat::Sand, Mat::Sand, Mat::Rock);
		Beach.MinAltitude = -6.0;
		Beach.MinAltitudeFade = 5.0;
		Beach.MaxAltitude = 3.0;
		Beach.Vegetation = {Veg("Beach Palm", VK::Tree, 0.08, 0.3, 0.8, 1.2, 1.0, 5.0)};
		Beach.Vegetation[0].MinTempC = 19.0; // no palms on the cool lakes and coasts beside the forests
		Beach.Vegetation.insert(Beach.Vegetation.end(), SeaFloor.begin(), SeaFloor.end());

		A.Fauna = {
			// Warm reefs
			Sea("Sergeant Major", 26.0, 8, 26, 19.5, 40.0, 2.0, 25.0, 1.0),
			Sea("Anthias", 28.0, 14, 44, 19.5, 40.0, 3.5, 40.0, 1.0),
			Sea("Blue Tang", 15.0, 3, 14, 19.5, 40.0, 2.5, 30.0, 1.0),
			Sea("Yellow Tang", 13.0, 1, 7, 19.5, 40.0, 2.5, 30.0, 1.0),
			Sea("Butterflyfish", 20.0, 2, 2, 19.5, 40.0, 2.0, 30.0, 1.0),
			Sea("Clownfish", 22.0, 2, 4, 19.5, 40.0, 2.0, 25.0, 1.0),
			Sea("Parrotfish", 11.0, 1, 5, 19.5, 40.0, 2.5, 25.0, 0.9),
			Sea("Moorish Idol", 10.0, 1, 3, 19.5, 40.0, 3.0, 35.0, 1.0),
			Sea("Reef Shark", 0.7, 1, 2, 19.0, 40.0, 4.0, 60.0, 0.6),
			Sea("Green Turtle", 0.8, 1, 1, 18.0, 40.0, 3.0, 40.0, 0.4),
			// Warm open water
			Sea("Sardine", 1.0, 70, 170, 13.0, 40.0, 7.0, 300.0),
			Sea("Barracuda", 0.5, 18, 45, 19.0, 40.0, 10.0, 120.0),
			Sea("Jack", 0.7, 20, 50, 17.0, 40.0, 9.0, 150.0),
			Sea("Yellowfin Tuna", 0.35, 6, 18, 17.0, 40.0, 30.0, 5000.0),
			Sea("Hammerhead", 0.3, 1, 4, 18.0, 40.0, 18.0, 400.0),
			Sea("Manta Ray", 0.35, 1, 3, 19.0, 40.0, 10.0, 300.0),
			Sea("Whale Shark", 0.1, 1, 1, 20.0, 40.0, 25.0, 5000.0),
			// Kelp forests and cold water
			Sea("Garibaldi", 20.0, 1, 4, 8.0, 19.0, 4.0, 30.0, 0.0, 1.0),
			Sea("Kelp Bass", 17.0, 2, 8, 5.0, 19.0, 4.0, 35.0, 0.0, 0.9),
			Sea("Herring", 1.4, 80, 180, -2.0, 13.0, 6.0, 300.0),
			Sea("Great White", 0.12, 1, 1, 6.0, 20.0, 14.0, 300.0),
			Sea("Moon Jelly", 0.9, 4, 16, 2.0, 24.0, 6.0, 300.0)};
		FaunaEntry LakePerch = Sea("Perch", 6.0, 6, 20, 1.0, 26.0, 1.6, 60.0);
		LakePerch.bLake = true;
		A.Fauna.push_back(LakePerch);

		BiomeDef Forest = Biome("Temperate Forest", {52, 110, 46}, 11.0, 7.0, 0.62, 0.2, Mat::ForestFloor, Mat::Dirt, Mat::Rock);
		Forest.MinAltitude = 0.0;
		Forest.MaxAltitude = 2200.0;
		Forest.Relief = Layer(NoiseKind::Fbm, 60.0, 3, 0.5, 201);
		Forest.ReliefHeight = 1.5;
		Forest.CoverMaterial = Mat::Grass;
		Forest.Vegetation = {
			Veg("Broadleaf Tree", VK::Tree, 2.5, 0.7, 0.8, 1.4),
			Veg("Conifer", VK::Tree, 1.2, 0.9, 0.8, 1.5),
			// Undergrowth: ferns in the shade, nettles in damp half shade where wood meets meadow, burdock in the open.
			// Densities are those inside a patch: a nettle bed closes to about 40 % of the ground, the rest is gaps.
			Patchy(In(Veg("Fern", VK::Shrub, 14.0, 1.0, 0.6, 1.3), 0.0, 0.6, 0.45), 16.0, 0.5, 11),
			Patchy(In(Veg("Nettle", VK::Shrub, 9.0, 0.5, 0.7, 1.3), 0.25, 0.8, 0.5), 11.0, 0.3, 21),
			Patchy(In(Veg("Burdock", VK::Shrub, 2.4, 0.5, 0.7, 1.3), 0.5, 1.0, 0.35, 0.9), 14.0, 0.25, 22),
			// In the glades and along the edge of the wood.
			TallGrassOf("Wild Grass", 36.0, 0.45, 0.3, 1.0, 0.25),
			In(Veg("Leaf Litter", VK::Shrub, 2.0, 0.45, 0.8, 1.3, -1.0e9, 1.0e9, true), 0.0, 0.5),
			In(TurfOf("Forest Grass", 130.0, 0.8, 0.7, 1.2), 0.3, 1.0, 0.3),
			In(TurfOf("Meadow Grass", 150.0, 0.8, 0.7, 1.2), 0.62, 1.0, 0.25),
			Patchy(In(Veg("Moss Carpet", VK::Grass, 45.0, 1.2, 0.7, 1.3, -1.0e9, 1.0e9, true), 0.0, 0.55, 0.5), 9.0, 0.45, 12),
			Patchy(In(Veg("Wildflowers", VK::Flower, 16.0, 0.6, 0.7, 1.1, -1.0e9, 1.0e9, true), 0.6, 1.0, 0.3, 0.85), 14.0, 0.5, 13),
			Patchy(In(Veg("Forest Mushroom", VK::Fungus, 3.0, 0.7, 0.7, 1.2), 0.0, 0.6, 0.5), 7.0, 0.35, 14),
			In(Veg("Fallen Log", VK::Rock, 0.12, 0.45, 0.8, 1.3, -1.0e9, 1.0e9, true), 0.0, 0.7),
			In(Veg("Tree Stump", VK::Rock, 0.1, 0.6, 0.8, 1.2), 0.0, 0.8),
			In(Veg("Fallen Branch", VK::Shrub, 2.2, 0.8, 0.7, 1.3, -1.0e9, 1.0e9, true), 0.0, 0.6),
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
			Patchy(In(Veg("Moss Carpet", VK::Grass, 50.0, 1.2, 0.7, 1.3, -1.0e9, 1.0e9, true), 0.0, 0.6, 0.55), 9.0, 0.5, 12),
			In(Veg("Fallen Log", VK::Rock, 0.12, 0.45, 0.8, 1.3, -1.0e9, 1.0e9, true), 0.0, 0.8),
			Veg("Jungle Undergrowth", VK::Grass, 150.0, 1.0, 0.8, 1.4, -1.0e9, 1.0e9, true)};

		BiomeDef Desert = Biome("Desert", {222, 186, 112}, 27.0, 9.0, 0.08, 0.17, Mat::Sand, Mat::Sandstone, Mat::Sandstone);
		Desert.MinAltitude = 0.0;
		Desert.Relief = Layer(NoiseKind::Billow, 220.0, 3, 0.45, 203);
		Desert.ReliefHeight = 18.0;
		Desert.CliffSlope = 0.9;
		Desert.Vegetation = {
			// Plants hold on where the sand lies still; between those places the dunes are bare.
			Patchy(Veg("Saguaro", VK::Cactus, 0.4, 0.4, 0.7, 1.4), 260.0, 0.4, 31),
			Patchy(Veg("Dry Shrub", VK::Shrub, 0.8, 0.6, 0.6, 1.2), 260.0, 0.4, 31),
			Veg("Desert Boulder", VK::Rock, 0.1, 1.5, 0.5, 2.5, -1.0e9, 1.0e9, true)};

		BiomeDef Savanna = Biome("Savanna", {170, 170, 80}, 21.0, 6.0, 0.36, 0.13, Mat::Dirt, Mat::Dirt, Mat::Rock);
		Savanna.MinAltitude = 0.0;
		Savanna.CoverMaterial = Mat::DryGrass;
		Savanna.CoverDensity = 130.0;
		Savanna.Vegetation = {
			Veg("Acacia", VK::Tree, 0.2, 0.5, 0.8, 1.4),
			In(TurfOf("Tall Grass", 200.0, 0.7, 0.8, 1.3), 0.0, 1.0, 0.22),
			In(TurfOf("Dry Grass", 90.0, 0.8, 0.7, 1.2), 0.0, 1.0, 0.0, 0.42),
			Veg("Thorn Bush", VK::Shrub, 1.0, 0.7, 0.6, 1.2)};

		BiomeDef Tundra = Biome("Tundra", {140, 150, 120}, -6.0, 6.0, 0.45, 0.4, Mat::Permafrost, Mat::Gravel, Mat::Rock);
		Tundra.MinAltitude = 0.0;
		Tundra.CoverMaterial = Mat::DryGrass;
		Tundra.CoverDensity = 170.0;
		Tundra.Vegetation = {
			Veg("Lichen Boulder", VK::Rock, 0.3, 1.2, 0.5, 2.0, -1.0e9, 1.0e9, true),
			Veg("Dwarf Birch", VK::Shrub, 2.0, 0.6, 0.5, 1.0),
			Patchy(In(Veg("Moss Carpet", VK::Grass, 40.0, 0.9, 0.7, 1.2, -1.0e9, 1.0e9, true), 0.0, 1.0, 0.45), 12.0, 0.45, 12),
			In(TurfOf("Tussock Grass", 190.0, 0.7, 0.6, 1.1), 0.0, 1.0, 0.1)};

		BiomeDef Glacier = Biome("Glacier", {236, 242, 250}, -24.0, 9.0, 0.5, 0.6, Mat::Snow, Mat::Ice, Mat::Ice);
		Glacier.MinAltitude = -8.0;
		Glacier.CliffSlope = 1.4;

		BiomeDef Alpine = Biome("Alpine", {128, 124, 118}, -2.0, 8.0, 0.5, 0.6, Mat::Gravel, Mat::Rock, Mat::Granite);
		Alpine.MinAltitude = 1400.0;
		Alpine.CliffSlope = 0.8;
		Alpine.CoverMaterial = Mat::DryGrass;
		VegetationEntry AlpineTurf = In(TurfOf("Tussock Grass", 170.0, 0.6, 0.5, 0.9), 0.0, 1.0, 0.35);
		AlpineTurf.MinTempC = -4.0; // short turf on the lower, moist ledges
		Alpine.Vegetation = {
			Veg("Alpine Cushion", VK::Shrub, 1.0, 0.7, 0.4, 0.9),
			AlpineTurf};

		BiomeDef Boreal = Biome("Boreal Forest", {38, 84, 60}, 1.0, 6.0, 0.6, 0.25, Mat::ForestFloor, Mat::Dirt, Mat::Granite);
		Boreal.MinAltitude = 0.0;
		Boreal.MaxAltitude = 1800.0;
		Boreal.Relief = Layer(NoiseKind::Fbm, 80.0, 3, 0.5, 204);
		Boreal.ReliefHeight = 1.2;
		Boreal.CoverMaterial = Mat::Grass;
		Boreal.Vegetation = {
			Veg("Spruce", VK::Tree, 3.0, 0.9, 0.8, 1.5),
			Veg("Birch", VK::Tree, 0.6, 0.7, 0.8, 1.2),
			Veg("Blueberry Shrub", VK::Shrub, 5.0, 0.8, 0.6, 1.1),
			In(Veg("Moss Carpet", VK::Grass, 90.0, 0.9, 0.7, 1.2, -1.0e9, 1.0e9, true), 0.0, 0.7, 0.35),
			In(TurfOf("Forest Grass", 170.0, 0.8, 0.7, 1.2), 0.4, 1.0, 0.25),
			Patchy(In(Veg("Forest Mushroom", VK::Fungus, 2.5, 0.7, 0.7, 1.2), 0.0, 0.6, 0.45), 7.0, 0.35, 14),
			In(Veg("Fallen Log", VK::Rock, 0.14, 0.45, 0.8, 1.3, -1.0e9, 1.0e9, true), 0.0, 0.7),
			In(Veg("Tree Stump", VK::Rock, 0.08, 0.6, 0.8, 1.2), 0.0, 0.8),
			In(Veg("Fallen Branch", VK::Shrub, 2.5, 0.8, 0.7, 1.3, -1.0e9, 1.0e9, true), 0.0, 0.6),
			Veg("Lichen Boulder", VK::Rock, 0.2, 1.2, 0.5, 2.0, -1.0e9, 1.0e9, true)};

		BiomeDef Grassland = Biome("Temperate Grassland", {132, 168, 74}, 13.0, 7.0, 0.4, 0.1, Mat::Dirt, Mat::Dirt, Mat::Rock);
		Grassland.CoverMaterial = Mat::Grass;
		Grassland.CoverDensity = 110.0;
		Grassland.MinAltitude = 0.0;
		Grassland.MaxAltitude = 1800.0;
		Grassland.Relief = Layer(NoiseKind::Fbm, 140.0, 3, 0.5, 205);
		Grassland.ReliefHeight = 2.0;
		Grassland.Vegetation = {
			In(TurfOf("Meadow Grass", 260.0, 0.9, 0.7, 1.3), 0.0, 1.0, 0.18),
			Patchy(In(Veg("Wildflowers", VK::Flower, 34.0, 0.6, 0.7, 1.1, -1.0e9, 1.0e9, true), 0.0, 1.0, 0.2, 0.7), 18.0, 0.5, 13),
			Veg("Lone Oak", VK::Tree, 0.04, 0.4, 0.9, 1.5),
			Veg("Hedge Shrub", VK::Shrub, 0.5, 0.6, 0.7, 1.2),
			Patchy(In(Veg("Dry Stalks", VK::Shrub, 4.0, 0.5, 0.7, 1.3), 0.4, 1.0, 0.0, 0.5), 20.0, 0.25, 23),
			Patchy(In(Veg("Burdock", VK::Shrub, 2.4, 0.5, 0.7, 1.3), 0.4, 1.0, 0.35, 0.9), 14.0, 0.2, 22),
			TallGrassOf("Wild Grass", 36.0, 0.0, 0.25, 1.0, 0.35),
			Patchy(In(Veg("Nettle", VK::Shrub, 7.0, 0.5, 0.7, 1.3), 0.0, 1.0, 0.55), 11.0, 0.2, 21)};

		BiomeDef Wetland = Biome("Wetland", {64, 110, 84}, 18.0, 6.0, 0.7, 0.1, Mat::Mud, Mat::Clay, Mat::Rock);
		Wetland.MinAltitude = 0.0;
		Wetland.MaxAltitude = 300.0;
		Wetland.CoverMaterial = Mat::Grass;
		Wetland.Pools = 0.9;
		Wetland.Vegetation = {
			// Wet meadow. The reeds in and around its pools are those of the lakes (Lakes.ShoreVegetation); here only the
			// wettest hollows have some, or dry reeds would stand all over it, far from any water.
			Patchy(In(Veg("Reeds", VK::Grass, 110.0, 0.4, 0.8, 1.3, -1.0e9, 1.0e9, true), 0.0, 1.0, 0.98), 38.0, 0.4, 21),
			In(TurfOf("Meadow Grass", 230.0, 0.8, 0.8, 1.3), 0.0, 1.0, 0.3),
			TallGrassOf("Wild Grass", 36.0, 0.2, 0.35, 0.85, 0.3),
			Patchy(In(Veg("Moss Carpet", VK::Grass, 40.0, 0.9, 0.7, 1.2, -1.0e9, 1.0e9, true), 0.0, 1.0, 0.6), 9.0, 0.45, 12),
			In(Veg("Swamp Cypress", VK::Tree, 0.35, 0.4, 0.8, 1.4), 0.0, 1.0, 0.0, 0.85), // roots need air: none on the hummocks
			Veg("Marsh Shrub", VK::Shrub, 4.0, 0.5, 0.6, 1.1),
			Patchy(In(Veg("Nettle", VK::Shrub, 7.0, 0.5, 0.7, 1.3), 0.0, 1.0, 0.4, 0.8), 11.0, 0.3, 21)};

		BiomeDef Scrub = Biome("Mediterranean Scrub", {150, 140, 80}, 20.0, 5.0, 0.26, 0.09, Mat::Dirt, Mat::Clay, Mat::Limestone);
		Scrub.MinAltitude = 0.0;
		Scrub.MaxAltitude = 1500.0;
		Scrub.CoverMaterial = Mat::DryGrass;
		Scrub.CoverDensity = 220.0;
		Scrub.Vegetation = {
			Veg("Olive Tree", VK::Tree, 0.3, 0.6, 0.7, 1.2),
			Veg("Maquis Shrub", VK::Shrub, 4.0, 0.8, 0.6, 1.2),
			Patchy(In(Veg("Dry Stalks", VK::Shrub, 3.0, 0.5, 0.7, 1.3), 0.4, 1.0), 20.0, 0.25, 23),
			In(TurfOf("Dry Grass", 150.0, 0.8, 0.6, 1.1), 0.0, 1.0, 0.12),
			Veg("Limestone Boulder", VK::Rock, 0.2, 1.4, 0.5, 2.2, -1.0e9, 1.0e9, true)};

		A.Biomes = {Ocean, Beach, Forest, Rainforest, Desert, Savanna, Tundra, Glacier, Alpine, Boreal, Grassland, Wetland, Scrub};
		ThinTurf(A.Biomes);
		SoftenBiomeBorders(A);
		A.BiomeBlendWidth = 0.35;
		A.BiomeAltitudeSoftness = 60.0;
		A.Ecology.bEnabled = true;

		// What animals leave behind in each biome: traffic, tread width and depth (m), material, braiding (m).
		A.Trails.bEnabled = true;
		auto Trodden = [&A](const char* Name, double Traffic, double Width, double Depth, uint8_t Material, double Braid)
		{
			for (BiomeDef& B : A.Biomes)
			{
				if (B.Name == Name)
				{
					B.TrailTraffic = Traffic;
					B.TrailWidth = Width;
					B.TrailDepth = Depth;
					B.TrailMaterial = Material;
					B.TrailBraid = Braid;
				}
			}
		};
		Trodden("Temperate Forest", 0.8, 0.6, 0.08, Mat::Dirt, 0.0);
		Trodden("Boreal Forest", 0.7, 0.55, 0.06, Mat::Dirt, 0.0);
		Trodden("Rainforest", 0.7, 0.8, 0.12, Mat::Mud, 0.0);
		Trodden("Temperate Grassland", 0.9, 0.6, 0.08, Mat::Dirt, 1.8);
		Trodden("Savanna", 1.0, 0.8, 0.06, Mat::Dirt, 2.5);
		Trodden("Wetland", 0.7, 0.7, 0.15, Mat::Mud, 0.0);
		Trodden("Mediterranean Scrub", 0.7, 0.5, 0.05, Mat::Gravel, 0.8);
		// Bare ground is trodden in its own stuff: another one across it looked like a painted line from the air.
		Trodden("Desert", 0.35, 1.0, 0.05, Mat::Sand, 3.0);
		Trodden("Tundra", 0.6, 0.7, 0.05, Mat::Permafrost, 2.0);
		Trodden("Alpine", 0.6, 0.45, 0.05, Mat::Gravel, 0.0);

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
			Patchy(Veg("Reeds", VK::Grass, 140.0, 0.35, 0.8, 1.3, -1.0e9, 1.0e9, true), 38.0, 0.4, 21),
			Patchy(Veg("Cattails", VK::Flower, 220.0, 0.35, 0.8, 1.2, -1.0e9, 1.0e9, true), 6.0, 0.25, 22), // clumps
			Veg("Willow", VK::Tree, 0.8, 0.3, 0.8, 1.3)};

		A.Valleys.bEnabled = true;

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
		SoftenBiomeBorders(A);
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
		W.Hazards = {"Vacuum", "Radiation", "Thermal extremes", "Micrometeorites", "Moonquakes", "Solar particle storms"};
		W.Activities = {"Low-g bounding", "Lava tube exploration", "Crater rim survey", "Earthrise viewing", "Shard ring survey"};
		W.MeanWindSpeed = 0.0;
		W.Turbulence = 0.0;
		W.RadioReception = 0.7;
		W.RadioInterference = 0.1;

		// Barren: no weather at all, but the sky still falls. Moonquakes ring for minutes in dry,
		// undamped rock; unburnt meteors hit everywhere during showers; nothing stops a solar storm.
		HazardProfileDef& Hp = A.HazardProfile;
		Hp.ClimateClass = "Barren";
		Hp.Cycle = Cycle(0.2, 0.15, 240.0, 0.0);
		using HK = Hazard::Kind;
		Hazard::HazardDef Moonquake = Hz(HK::Quake, 6.0, 0.0, 0.0, 15000.0, 40000.0, 0.15, 0.6, 30.0);
		Moonquake.Ringing = 8.0;
		Hp.Hazards = {
			Moonquake,
			Hz(HK::MeteorShower, 18.0, 1800.0, 5400.0, 0.0, 0.0, 0.3, 1.0, 600.0),
			Hz(HK::SolarStorm, 30.0, 1800.0, 7200.0, 0.0, 0.0, 0.3, 1.0, 900.0)};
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
			Veg("Date Palm", VK::Tree, 0.45, 0.4, 0.8, 1.3), // 45 a hectare: crowns 6-8 m wide leave sky between them
			Veg("Reeds", VK::Grass, 10.0, 0.3, 0.7, 1.2, -1.0e9, 1.0e9, true)};

		BiomeDef Steppe = Biome("Cold steppe", {150, 140, 100}, 6.0, 10.0, 0.25, 0.2, Mat::Gravel, Mat::Dirt, Mat::Rock);
		Steppe.Vegetation = {
			Veg("Saltbush", VK::Shrub, 1.0, 0.6, 0.5, 1.0),
			Veg("Bunch Grass", VK::Grass, 4.0, 0.7, 0.6, 1.0, -1.0e9, 1.0e9, true)};

		A.Biomes = {Erg, Hamada, Salt, Badlands, Oasis, Steppe};
		SoftenBiomeBorders(A);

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
		W.Hazards = {"Sandstorms", "Haboobs", "Extreme heat", "Dehydration", "Flash floods (badlands)", "Earthquakes"};
		W.Activities = {"Dune skimming", "Canyon racing", "Hoodoo climbing", "Oasis hunting", "Temple hunting"};
		W.MeanWindSpeed = 11.0;
		W.Turbulence = 0.45;
		W.RadioReception = 0.8;
		W.RadioInterference = 0.25;

		// Arid: hot and cool eras swing the dust; haboob walls roll in from the subtropics on the
		// westerlies; the old crust still quakes.
		HazardProfileDef& Hp = A.HazardProfile;
		Hp.ClimateClass = "Arid";
		Hp.Cycle = Cycle(0.45, 0.35, 120.0, 8.0, -0.05);
		using HK = Hazard::Kind;
		Hp.Hazards = {
			Hz(HK::Haboob, 8.0, 1800.0, 5400.0, 25000.0, 70000.0, 0.4, 1.0, 300.0, 14.0, 5.0, 50.0),
			Hz(HK::Quake, 30.0, 0.0, 0.0, 20000.0, 60000.0, 0.2, 0.75, 20.0),
			Hz(HK::MeteorShower, 60.0, 1800.0, 5400.0, 0.0, 0.0, 0.3, 0.9, 600.0),
			Hz(HK::SolarStorm, 80.0, 1800.0, 7200.0, 0.0, 0.0, 0.2, 0.7, 900.0)};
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
		SoftenBiomeBorders(A);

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

		// Tempestuous: superstorms hundreds of km across drift on the jets; showers and solar
		// storms light the deck and the poles.
		HazardProfileDef& Hp = A.HazardProfile;
		Hp.ClimateClass = "Tempestuous";
		Hp.Cycle = Cycle(0.55, 0.3, 72.0, 0.0);
		using HK = Hazard::Kind;
		Hp.Hazards = {
			Hz(HK::Superstorm, 6.0, 7200.0, 21600.0, 150000.0, 600000.0, 0.4, 1.0, 900.0, 30.0, 0.0, 70.0),
			Hz(HK::MeteorShower, 40.0, 1800.0, 5400.0, 0.0, 0.0, 0.3, 1.0, 600.0),
			Hz(HK::SolarStorm, 50.0, 1800.0, 7200.0, 0.0, 0.0, 0.3, 1.0, 900.0)};
		return A;
	}

	inline PlanetArchetype VolcanicWorld()
	{
		using namespace Detail;
		using VK = VegetationKind;
		PlanetArchetype A;
		A.Name = "VolcanicWorld";
		A.Description = "Lifeless volcanic world: black basalt lava fields, grey ash deserts, pumice slopes and steaming fumarole fields under a sulphurous sky, ringed by hundreds of active volcanoes.";
		A.Kind = WorldKind::Rocky;
		A.DefaultRadius = 420000.0;
		A.SurfaceGravity = 6.8;

		TerrainShape& T = A.Terrain;
		T.Warp = Layer(NoiseKind::Fbm, 80000.0, 2, 0.5, 11);
		T.WarpAmplitude = 18000.0;
		T.Continents = Layer(NoiseKind::Fbm, 140000.0, 5, 0.5, 21);
		T.SeaLevelBias = 0.2;
		T.LandHeight = 800.0;
		T.OceanDepth = 900.0;
		T.bHasOcean = false;
		T.Mountains = Layer(NoiseKind::Ridged, 26000.0, 6, 0.5, 31);
		T.MountainHeight = 1600.0;
		T.MountainMaskStart = 0.2;
		T.MountainMaskEnd = 0.6;
		T.Hills = Layer(NoiseKind::Ridged, 4000.0, 6, 0.5, 41, 0.2);
		T.HillHeight = 110.0;
		T.Detail = Layer(NoiseKind::Ridged, 180.0, 7, 0.5, 51);
		T.DetailHeight = 5.0;

		ClimateModel& C = A.Climate;
		C.EquatorTempC = 58.0;
		C.PoleTempC = -8.0;
		C.LatitudeCurve = 0.6;
		C.LapseRatePerKm = 5.0;
		C.TemperatureNoiseC = 9.0; // geothermal hot spots
		C.MoistureBase = 0.22;
		C.MoistureNoiseAmount = 0.7;
		C.ContinentalDrying = 0.05;

		BiomeDef Lava = Biome("Lava fields", {40, 38, 40}, 40.0, 30.0, 0.22, 0.3, Mat::Basalt, Mat::Basalt, Mat::Basalt);
		Lava.MaxAltitude = 500.0;
		Lava.Relief = Layer(NoiseKind::Ridged, 90.0, 4, 0.5, 201);
		Lava.ReliefHeight = 4.0; // ropy pahoehoe and blocky a'a
		Lava.CliffSlope = 0.9;
		Lava.TopsoilDepth = 0.5;
		Lava.SoilDepth = 3.0;
		Lava.Vegetation = {
			Veg("Lava Boulder", VK::Rock, 1.4, 1.4, 0.4, 2.5, -1.0e9, 1.0e9, true),
			Veg("Lava Spatter Cone", VK::Rock, 0.06, 0.6, 1.5, 4.0, -1.0e9, 1.0e9, true)};

		BiomeDef Ash = Biome("Ash desert", {96, 94, 96}, 35.0, 30.0, 0.12, 0.15, Mat::Ash, Mat::Ash, Mat::Basalt);
		Ash.Relief = Layer(NoiseKind::Billow, 300.0, 3, 0.45, 202);
		Ash.ReliefHeight = 12.0; // ash dunes
		Ash.TopsoilDepth = 4.0;
		Ash.SoilDepth = 10.0;
		Ash.Vegetation = {
			Veg("Volcanic Bomb", VK::Rock, 0.35, 1.0, 0.3, 1.6, -1.0e9, 1.0e9, true),
			Veg("Lava Boulder", VK::Rock, 0.12, 1.4, 0.4, 2.5, -1.0e9, 1.0e9, true)}; // half-buried flow blocks

		BiomeDef Pumice = Biome("Pumice slopes", {180, 174, 164}, 15.0, 20.0, 0.25, 0.5, Mat::Pumice, Mat::Ash, Mat::Basalt);
		Pumice.MinAltitude = 900.0;
		Pumice.CliffSlope = 0.8;
		Pumice.Vegetation = {Veg("Pumice Block", VK::Rock, 0.6, 1.2, 0.4, 2.0, -1.0e9, 1.0e9, true)};

		BiomeDef Fumarole = Biome("Fumarole fields", {170, 150, 90}, 45.0, 15.0, 0.55, 0.15, Mat::Clay, Mat::Ash, Mat::Basalt);
		Fumarole.MaxAltitude = 1200.0;
		Fumarole.Relief = Layer(NoiseKind::Fbm, 50.0, 3, 0.5, 203);
		Fumarole.ReliefHeight = 2.0;
		Fumarole.Vegetation = {
			Veg("Sulphur Crystal", VK::Crystal, 0.6, 1.0, 0.3, 1.2, -1.0e9, 1.0e9, true),
			Veg("Fumarole Chimney", VK::Rock, 0.1, 0.8, 0.6, 2.0)};

		BiomeDef Scoria = Biome("Scoria highlands", {92, 52, 44}, -2.0, 12.0, 0.3, 0.5, Mat::Gravel, Mat::Basalt, Mat::Granite);
		Scoria.MinAltitude = 1800.0;
		Scoria.CliffSlope = 0.75;
		Scoria.Vegetation = {Veg("Lava Boulder", VK::Rock, 0.5, 1.4, 0.4, 2.5, -1.0e9, 1.0e9, true)};

		A.Biomes = {Lava, Ash, Pumice, Fumarole, Scoria};
		SoftenBiomeBorders(A);
		A.BiomeBlendWidth = 0.3;
		A.BiomeAltitudeSoftness = 70.0;

		// Stacked lava flows with ash partings.
		A.Strata.Layers = {{Mat::Basalt, 25.0}, {Mat::Ash, 4.0}, {Mat::Basalt, 40.0}, {Mat::Pumice, 6.0}, {Mat::Basalt, 60.0}};
		A.Strata.BedrockMaterial = Mat::Basalt;
		A.Strata.WarpAmplitude = 20.0;

		// Lava tubes.
		A.Caves.bEnabled = true;
		A.Caves.Tunnels = Layer(NoiseKind::Fbm, 400.0, 2, 0.4, 101);
		A.Caves.Radius = 0.06;
		A.Caves.MinDepth = -2.0;
		A.Caves.MaxDepth = 200.0;
		A.Caves.RegionMask = Layer(NoiseKind::Fbm, 9000.0, 2, 0.5, 111);
		A.Caves.RegionThreshold = 0.15;

		// Layer 0 is the vent layer: every one of these cones can erupt (HazardProfile vents).
		A.Landmarks = {
			Landmark("Volcanoes", LandmarkKind::Volcano, 40000.0, 0.35, 4000.0, 9000.0, 1200.0, 3500.0),
			Landmark("Calderas", LandmarkKind::Crater, 64000.0, 0.2, 3000.0, 7000.0, 0.0, 0.0, 0.12, 0.35),
			Landmark("Cinder cones", LandmarkKind::Volcano, 6000.0, 0.3, 300.0, 1300.0, 60.0, 250.0),
			Landmark("Basalt columns", LandmarkKind::Spire, 2500.0, 0.25, 6.0, 20.0, 20.0, 70.0)};

		A.Atmosphere.SeaLevelDensity = 0.35;
		A.Atmosphere.ScaleHeight = 11000.0;
		A.Atmosphere.SeaLevelPressure = 30000.0;
		A.Atmosphere.SeaLevelTemperatureK = 330.0;
		A.Atmosphere.bBreathable = false;
		A.Atmosphere.Composition = "CO2/SO2/N2, volcanic ash";
		A.Atmosphere.CloudCoverage = 0.3;
		A.Atmosphere.SkyTint = {214, 160, 104}; // sulphur-aerosol amber
		A.Atmosphere.CloudBase = 2500.0;
		A.Atmosphere.CloudThickness = 6000.0;
		A.Atmosphere.CloudTint = {150, 146, 144}; // ash-grey decks
		A.Atmosphere.Precipitation = 0.15;    // acid rain, rarely
		A.Atmosphere.Storminess = 0.25;
		A.Atmosphere.DustStorms = 0.3;        // wind-blown ash
		A.Atmosphere.DustColor = {92, 88, 86};
		A.Atmosphere.WindSpeed = 16.0;

		WorldPossibilities& W = A.World;
		W.Resources = {
			Resource("Sulphur", "Fumarole fields", 0.0, 5.0, 0.9),
			Resource("Obsidian", "Lava fields", 0.0, 10.0, 0.7),
			Resource("Rare-earth basalt", "Scoria highlands", 5.0, 60.0, 0.5),
			Resource("Geothermal heat", "", 0.0, 200.0, 1.0)};
		W.Hazards = {"Eruptions", "Ash fall", "Earthquakes", "Toxic atmosphere", "Extreme heat", "Volcanic lightning"};
		W.Activities = {"Eruption chasing", "Lava tube caving", "Caldera diving", "Ash surfing"};
		W.MeanWindSpeed = 8.0;
		W.Turbulence = 0.5;
		W.RadioReception = 0.7;
		W.RadioInterference = 0.35;

		// Volcanic: hothouse and volcanic-winter eras; eruptions from every big cone, swarms of
		// quakes, wind-blown ash, the odd shower burning through the thin air.
		HazardProfileDef& Hp = A.HazardProfile;
		Hp.ClimateClass = "Volcanic";
		Hp.Cycle = Cycle(0.6, 0.35, 60.0, 15.0);
		Hp.VentLandmarkLayer = 0;
		using HK = Hazard::Kind;
		Hp.Hazards = {
			Hz(HK::Eruption, 120.0, 1200.0, 5400.0, 20000.0, 90000.0, 0.3, 1.0, 240.0),
			Hz(HK::Quake, 4.0, 0.0, 0.0, 20000.0, 60000.0, 0.2, 0.8, 15.0),
			Hz(HK::MeteorShower, 90.0, 1800.0, 5400.0, 0.0, 0.0, 0.3, 0.9, 600.0),
			Hz(HK::SolarStorm, 40.0, 1800.0, 7200.0, 0.0, 0.0, 0.3, 1.0, 900.0)};
		return A;
	}

	inline PlanetArchetype FrozenMoon()
	{
		using namespace Detail;
		using VK = VegetationKind;
		PlanetArchetype A;
		A.Name = "FrozenMoon";
		A.Description = "Lifeless ice moon of the gas giant: white nitrogen-snow plains, glassy blue-ice fields, penitente ridges and cryovolcanoes venting into thin, frigid air.";
		A.Kind = WorldKind::Rocky;
		A.DefaultRadius = 260000.0;
		A.SurfaceGravity = 1.3;

		TerrainShape& T = A.Terrain;
		T.Warp = Layer(NoiseKind::Fbm, 60000.0, 2, 0.5, 11);
		T.WarpAmplitude = 12000.0;
		T.Continents = Layer(NoiseKind::Fbm, 90000.0, 4, 0.5, 21);
		T.SeaLevelBias = 0.15;
		T.LandHeight = 500.0;
		T.OceanDepth = 600.0;
		T.bHasOcean = false; // the ocean is under the ice shell
		T.Mountains = Layer(NoiseKind::Ridged, 20000.0, 6, 0.5, 31);
		T.MountainHeight = 1400.0;
		T.MountainMaskStart = 0.25;
		T.MountainMaskEnd = 0.65;
		T.Hills = Layer(NoiseKind::Billow, 3500.0, 5, 0.5, 41, 0.2);
		T.HillHeight = 70.0;
		T.Detail = Layer(NoiseKind::Fbm, 140.0, 7, 0.5, 51);
		T.DetailHeight = 3.0;

		ClimateModel& C = A.Climate;
		C.EquatorTempC = -170.0;
		C.PoleTempC = -205.0;
		C.LatitudeCurve = 0.5;
		C.LapseRatePerKm = 1.0;
		C.TemperatureNoiseC = 3.0;
		C.MoistureBase = 0.45;
		C.MoistureNoiseAmount = 0.6;
		C.ContinentalDrying = 0.0;

		BiomeDef Plains = Biome("Snow plains", {236, 240, 246}, -185.0, 20.0, 0.5, 0.35, Mat::Snow, Mat::Ice, Mat::Ice);
		Plains.Relief = Layer(NoiseKind::Billow, 200.0, 3, 0.45, 201);
		Plains.ReliefHeight = 3.0; // sastrugi
		Plains.TopsoilDepth = 3.0;
		Plains.SoilDepth = 30.0;
		Plains.Vegetation = {Veg("Ice Boulder", VK::Rock, 0.05, 1.4, 0.3, 2.0, -1.0e9, 1.0e9, true)};

		BiomeDef BlueIce = Biome("Blue ice fields", {150, 196, 230}, -180.0, 20.0, 0.15, 0.2, Mat::Ice, Mat::Ice, Mat::Ice);
		BlueIce.MaxAltitude = 300.0;
		BlueIce.Relief = Layer(NoiseKind::Ridged, 120.0, 3, 0.5, 202);
		BlueIce.ReliefHeight = 1.5; // pressure ridges
		BlueIce.Vegetation = {Veg("Ice Shard", VK::Crystal, 0.1, 1.0, 0.4, 1.8, -1.0e9, 1.0e9, true)};

		BiomeDef Penitentes = Biome("Penitente ridges", {214, 222, 232}, -175.0, 12.0, 0.75, 0.2, Mat::Snow, Mat::Ice, Mat::Ice);
		Penitentes.MinAltitude = 200.0;
		Penitentes.Relief = Layer(NoiseKind::Ridged, 30.0, 3, 0.5, 203);
		Penitentes.ReliefHeight = 3.5;
		Penitentes.Vegetation = {Veg("Penitente Spike", VK::Crystal, 4.0, 1.2, 0.6, 2.4, -1.0e9, 1.0e9, false)};

		BiomeDef Regolith = Biome("Frost-dusted regolith", {120, 122, 128}, -190.0, 20.0, 0.3, 0.25, Mat::Permafrost, Mat::Rock, Mat::Rock);
		Regolith.MinAltitude = 900.0;
		Regolith.CliffSlope = 0.8;

		A.Biomes = {Plains, BlueIce, Penitentes, Regolith};
		SoftenBiomeBorders(A);
		A.BiomeBlendWidth = 0.35;
		A.BiomeAltitudeSoftness = 60.0;

		A.Strata.Layers = {{Mat::Snow, 6.0}, {Mat::Ice, 40.0}, {Mat::Permafrost, 10.0}, {Mat::Ice, 80.0}};
		A.Strata.BedrockMaterial = Mat::Ice;
		A.Strata.WarpAmplitude = 12.0;

		// Melt-water tunnels in the shell.
		A.Caves.bEnabled = true;
		A.Caves.Tunnels = Layer(NoiseKind::Fbm, 300.0, 3, 0.45, 101);
		A.Caves.Radius = 0.055;
		A.Caves.MinDepth = 8.0;
		A.Caves.MaxDepth = 300.0;
		A.Caves.RegionMask = Layer(NoiseKind::Fbm, 10000.0, 2, 0.5, 111);
		A.Caves.RegionThreshold = 0.25;

		// Layer 0 is the vent layer (cryovolcanoes).
		A.Landmarks = {
			Landmark("Cryovolcanoes", LandmarkKind::Volcano, 30000.0, 0.3, 2500.0, 6000.0, 400.0, 1500.0),
			Landmark("Impact craters", LandmarkKind::Crater, 40000.0, 0.3, 2000.0, 6000.0, 0.0, 0.0, 0.14, 0.25),
			Landmark("Small craters", LandmarkKind::Crater, 4000.0, 0.4, 100.0, 600.0, 0.0, 0.0, 0.2, 0.25),
			Landmark("Ice spires", LandmarkKind::Spire, 3000.0, 0.2, 10.0, 30.0, 30.0, 120.0)};

		A.Atmosphere.SeaLevelDensity = 0.3;
		A.Atmosphere.ScaleHeight = 18000.0;
		A.Atmosphere.SeaLevelPressure = 9000.0;
		A.Atmosphere.SeaLevelTemperatureK = 95.0;
		A.Atmosphere.bBreathable = false;
		A.Atmosphere.Composition = "N2/CH4";
		A.Atmosphere.CloudCoverage = 0.35;
		A.Atmosphere.SkyTint = {150, 196, 210}; // pale teal methane haze
		A.Atmosphere.CloudBase = 800.0;
		A.Atmosphere.CloudThickness = 4000.0;
		A.Atmosphere.CloudTint = {236, 242, 250};
		A.Atmosphere.Precipitation = 0.6;     // nitrogen-methane snow
		A.Atmosphere.Storminess = 0.05;
		A.Atmosphere.DustStorms = 0.0;
		A.Atmosphere.WindSpeed = 18.0;

		WorldPossibilities& W = A.World;
		W.Resources = {
			Resource("Water ice", "", 0.0, 100.0, 1.0),
			Resource("Methane clathrate", "Snow plains", 5.0, 40.0, 0.6),
			Resource("Ammonia", "Blue ice fields", 0.0, 20.0, 0.5),
			Resource("Subsurface ocean access", "", 200.0, 300.0, 0.2)};
		W.Hazards = {"Extreme cold", "Blizzards", "Cryovolcanic plumes", "Tidal quakes", "Crevasses", "Whiteout"};
		W.Activities = {"Ice skating flights", "Geyser chasing", "Penitente maze runs", "Giant-rise viewing"};
		W.MeanWindSpeed = 9.0;
		W.Turbulence = 0.35;
		W.RadioReception = 0.6;
		W.RadioInterference = 0.45; // the giant's magnetosphere

		// Glacial: blizzards and cryovolcanic plumes, tidal quakes from the giant, solar storms
		// weakened by the distance from the star.
		HazardProfileDef& Hp = A.HazardProfile;
		Hp.ClimateClass = "Glacial";
		Hp.Cycle = Cycle(0.4, 0.3, 90.0, 6.0);
		Hp.VentLandmarkLayer = 0;
		using HK = Hazard::Kind;
		Hazard::HazardDef Cryo = Hz(HK::Eruption, 150.0, 900.0, 3600.0, 10000.0, 40000.0, 0.3, 1.0, 180.0);
		Cryo.bCryo = true;
		Hazard::HazardDef Tidal = Hz(HK::Quake, 5.0, 0.0, 0.0, 15000.0, 40000.0, 0.15, 0.65, 20.0);
		Tidal.Ringing = 3.0;
		Hp.Hazards = {
			Hz(HK::IceStorm, 6.0, 1800.0, 7200.0, 20000.0, 60000.0, 0.35, 1.0, 300.0, 12.0),
			Cryo,
			Tidal,
			Hz(HK::MeteorShower, 40.0, 1800.0, 5400.0, 0.0, 0.0, 0.3, 1.0, 600.0),
			Hz(HK::SolarStorm, 70.0, 1800.0, 7200.0, 0.0, 0.0, 0.1, 0.5, 900.0)};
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
		case Id::VolcanicWorld: return VolcanicWorld();
		case Id::FrozenMoon: return FrozenMoon();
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
	// Wave 5 worlds: the volcanic inner world and the gas giant's ice moon.
	constexpr uint64_t CinderSeed = 0xC1DE4u;
	constexpr uint64_t RimeSeed = 0x41AE5u;
} // namespace AV::PlanetGen::Presets
