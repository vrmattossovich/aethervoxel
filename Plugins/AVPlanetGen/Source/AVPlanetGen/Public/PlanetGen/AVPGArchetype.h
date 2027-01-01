// Copyright AetherVoxel. All rights reserved.
//
// AVPGArchetype.h — what makes each planet its own world, as plain data.
//
// A planet = archetype + seed + overrides. The archetype holds everything that is a design choice:
// terrain recipe, climate model, biome palette (each biome with its own materials, relief and
// vegetation set), strata, caves, landmark layers, gas-world variant, atmosphere, and the world's
// gameplay "possibilities" (resources, hazards, activities, flight and radio conditions).
// Generation code (AVPGGenerator.h) only interprets this data: it never names a biome, a
// vegetation type or a material.
//
// This is the engine-independent mirror of UAVPlanetArchetype (the Data Asset designers edit).
// The Data Asset converts to this struct once when a planet is built, so worker threads never
// touch UObjects.

#pragma once

#include "AVPGTerrainMap.h"
#include "AVPGNoise.h"
#include "Pure/AVHazards.h"
#include "AVPGRuins.h"
#include "Pure/AVTerrainMaterials.h"

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace AV::PlanetGen
{
	enum class WorldKind : uint8_t
	{
		/** Solid body: terrain heightfield + caves + landmarks, optional ocean. */
		Rocky,
		/** No surface: a crushing-pressure core far below, floating islands in the cloud deck. */
		GasGiant,
	};

	struct Rgb8
	{
		uint8_t R = 0, G = 0, B = 0;
	};

	/** The large-scale shape of a rocky world. Heights are metres relative to the mean radius (= sea level). */
	/**
	 * A world whose continents, ranges, sea floor and lakes come from a terrain map (AVPGTerrainMap.h).
	 * It replaces Warp, Continents, Mountains and Hills, which stay as the fallback when the file is
	 * missing; the layers below add what lies between the map's texels and the metre-scale Detail.
	 */
	struct TerrainMapDef
	{
		std::string File; // name in Content/AVPlanets; empty = no map
		double HeightScale = 1.0;
		/** Bends what the map's texels would draw as smooth curves: coastlines, ridges. */
		NoiseLayer Warp{NoiseKind::Fbm, 1400.0, 3, 2.0, 0.5, 0.0, 811};
		double WarpAmplitude = 130.0; // m
		/** Spurs and gullies where the map is rugged: height = RidgeShare * the map's local relief, up to RidgeMax. */
		NoiseLayer Ridges{NoiseKind::Ridged, 1600.0, 4, 2.0, 0.5, 0.0, 821};
		double RidgeShare = 0.5;
		double RidgeMax = 170.0; // m
		/** Rolling ground everywhere, lower along the coasts. */
		NoiseLayer Hills{NoiseKind::Fbm, 1800.0, 4, 2.0, 0.5, 0.4, 831};
		double HillHeight = 26.0; // m
		/** Local variation on top of the map's moisture. */
		double MoistureNoise = 0.12;
		// Marshes: moisture rises to this much on land lower than MarshHeight (m) with less local relief than MarshRelief (m).
		double MarshMoisture = 0.76;
		double MarshHeight = 250.0;
		double MarshRelief = 45.0;
		double MarshLevelling = 0.92; // share of the hills a marsh has filled in
		// Where a game starts, degrees; both 0 = found by FindSpawnDirection. A map is one certain world, so its start
		// is chosen by hand: for what lies around it, which a quick search can't weigh.
		double StartLatitude = 0.0, StartLongitude = 0.0;
		/**
		 * A long meadow in the forest near that start, on level ground: without one no aircraft can take off there. Metres
		 * east and north of the start, degrees of its long axis from north, half its length and width. Width 0 = none.
		 */
		double MeadowEast = 280.0, MeadowNorth = -370.0;
		double MeadowAxis = 15.0;
		double MeadowHalfLength = 360.0, MeadowHalfWidth = 95.0;
		/** Take the place of ClimateModel's. A curve above 1: warm to the 40th parallel, quickly colder past the 60th. */
		double LatitudeCurve = 1.5;
		double EquatorTempC = 28.0;
		/**
		 * Wide biome borders: takes the place of PlanetArchetype::BiomeBlendWidth and brings in a third biome, so that nothing
		 * jumps where the second one changes. 0 = the archetype's two biomes.
		 */
		double BiomeBlendWidth = 0.8;
		/** Tree lines and other limits at a height fade over this many times BiomeDef's metres. */
		double HighFadeScale = 8.0;
		/** Lets borders wander instead of following one contour line. */
		NoiseLayer Borders{NoiseKind::Fbm, 420.0, 2, 2.0, 0.55, 0.0, 841};
		double BorderTempC = 0.6;
		double BorderMoisture = 0.015;
		/** Mountains (AVPGCrags.h): depth of the gullies in shares of their spacing; 0 = smooth. */
		double Gullies = 0.2;
		/** Metres of sand between the open sea and the plants on level ground. */
		double SandWidth = 60.0;
		/** From this LOD on (voxels of 64 m) a lake is flat ground of water material, not a bed. */
		int32_t FlatLakesFromLod = 7;
	};

	struct TerrainShape
	{
		/** Low-frequency domain warp applied to continents and mountains (bends coastlines and ranges). */
		NoiseLayer Warp{NoiseKind::Fbm, 120000.0, 2, 2.0, 0.5, 0.0, 11};
		double WarpAmplitude = 0.0; // m

		/** Continentalness c in ~[-1, 1] (+ bias). c > 0 is land. */
		NoiseLayer Continents{NoiseKind::Fbm, 180000.0, 5, 2.0, 0.5, 0.0, 21};
		/** Shifts c: positive = more land. Tune per world for ocean coverage. */
		double SeaLevelBias = 0.0;
		double LandHeight = 800.0;  // m at c = 1
		double OceanDepth = 2500.0; // m at c = -1
		/** Whether c < 0 is flooded (sea level = mean radius). Dry worlds keep lowlands as basins. */
		bool bHasOcean = true;

		/** Ridged mountain ranges, masked to continental interiors by c. */
		NoiseLayer Mountains{NoiseKind::Ridged, 40000.0, 6, 2.0, 0.5, 0.0, 31};
		double MountainHeight = 0.0;
		double MountainMaskStart = 0.05;
		double MountainMaskEnd = 0.35;

		/** Rolling relief everywhere. */
		NoiseLayer Hills{NoiseKind::Fbm, 6000.0, 6, 2.0, 0.5, 0.0, 41};
		double HillHeight = 0.0;

		/** Fine relief down to metre scale (band-limited per LOD). */
		NoiseLayer Detail{NoiseKind::Fbm, 400.0, 8, 2.0, 0.5, 0.0, 51};
		double DetailHeight = 0.0;

		TerrainMapDef Map;
	};

	/** Temperature and moisture fields that pick biomes. */
	struct ClimateModel
	{
		double EquatorTempC = 28.0;
		double PoleTempC = -25.0;
		/** 0: temperature falls linearly with sin(latitude); 1: with sin^2 (wider warm belt). */
		double LatitudeCurve = 0.6;
		/** Degrees C per km of altitude above sea level. */
		double LapseRatePerKm = 6.5;
		NoiseLayer TemperatureNoise{NoiseKind::Fbm, 300000.0, 3, 2.0, 0.5, 0.0, 61};
		double TemperatureNoiseC = 4.0;

		/** Moisture in [0, 1]. */
		double MoistureBase = 0.5;
		NoiseLayer MoistureNoise{NoiseKind::Fbm, 150000.0, 4, 2.0, 0.5, 0.0, 71};
		double MoistureNoiseAmount = 0.35;
		/** Moisture removed deep inland (c * InlandScale saturates to 1). */
		double ContinentalDrying = 0.2;
		double InlandScale = 3.0;
	};

	enum class VegetationKind : uint8_t
	{
		Tree,
		Shrub,
		Grass,
		Flower,
		Fungus,
		Cactus,
		Rock,
		Crystal,
		Coral,
		Kelp,
	};

	/** One scatterable thing in a biome. The renderer maps (biome, index) to a mesh. */
	struct VegetationEntry
	{
		std::string Name;
		VegetationKind Kind = VegetationKind::Tree;
		/** Instances per 100 m^2 on ideal ground. */
		double DensityPer100m2 = 1.0;
		/** Rise over run; 1.0 = 45 degrees. */
		double MaxSlope = 0.6;
		double MinAltitude = -1.0e9;
		double MaxAltitude = 1.0e9;
		double MinScale = 0.8;
		double MaxScale = 1.2;
		bool bAlignToNormal = false;
		/** Coarsest voxel LOD whose chunks still carry this entry; -1 = default for the kind. */
		int32_t MaxLod = -1;

		/** Mean ground (or water) temperature it tolerates. */
		double MinTempC = -1.0e9;
		double MaxTempC = 1.0e9;
		/**
		 * Grows in patches about this many metres across (0 = evenly). Entries with the same
		 * PatchSize and PatchSalt share their patches: that is how corals build one reef.
		 */
		double PatchSize = 0.0;
		/** Rough share of suitable ground inside patches, 0..1. */
		double PatchCover = 0.5;
		int32_t PatchSalt = 0;
		/** Lives on the bed under water and nowhere else (Coral and Kelp always do). */
		bool bAquatic = false;
		/** Height at scale 1, m. Under water the scale is limited so the tip stays below the surface (0 = no limit). */
		double GrowHeight = 0.0;

		// Niche. Read only on worlds with an ecology (EcologyDef); every band has soft edges.

		/** Light it grows in: 0 = under closed crowns, 1 = open sky. 0..1 = anywhere. */
		double MinLight = 0.0;
		double MaxLight = 1.0;
		/** Soil moisture it grows in: 0 = dust, 1 = waterlogged. */
		double MinSoil = 0.0;
		double MaxSoil = 1.0;
		/** Turf: where it stands, the ground takes the biome's CoverMaterial. */
		bool bTurf = false;
		/** Tall grass: in its patches it stands in the turf's place instead of on top of it (one entry per biome). */
		bool bTallGrass = false;
		/** Crown radius at scale 1, m: the shade it casts. 0 = default for the kind (trees 3 m, others none). */
		double CrownRadius = 0.0;
	};

	/** Shade a plant casts, m^2 of crown per plant at its mean scale. */
	inline double CrownArea(const VegetationEntry& V)
	{
		const double R = (V.CrownRadius > 0.0 ? V.CrownRadius : (V.Kind == VegetationKind::Tree ? 3.0 : 0.0)) * 0.5 * (V.MinScale + V.MaxScale);
		return 3.14159265358979 * R * R;
	}

	inline bool IsAquatic(const VegetationEntry& V)
	{
		return V.bAquatic || V.Kind == VegetationKind::Coral || V.Kind == VegetationKind::Kelp;
	}

	/** One kind of sea or lake animal of a world. Species names are matched by the renderer (AVLife). */
	struct FaunaEntry
	{
		std::string Species;
		/** Groups per hectare of suitable water. */
		double GroupsPerHectare = 1.0;
		int32_t GroupMin = 1;
		int32_t GroupMax = 1;
		double MinTempC = -5.0;
		double MaxTempC = 40.0;
		/** Depth of the water column it lives in, m. */
		double MinDepth = 2.0;
		double MaxDepth = 400.0;
		/** 0 = anywhere, 1 = only on coral reefs / in kelp forests. */
		double ReefAffinity = 0.0;
		double KelpAffinity = 0.0;
		/** Lives in lakes instead of the ocean. */
		bool bLake = false;
	};

	/** Default coarsest LOD per kind: small things only near the eye, trees out to a few km. */
	inline int32_t DefaultVegetationMaxLod(VegetationKind Kind)
	{
		switch (Kind)
		{
		case VegetationKind::Grass:
		case VegetationKind::Flower: return 1;
		case VegetationKind::Shrub:
		case VegetationKind::Fungus:
		case VegetationKind::Coral:
		case VegetationKind::Kelp: return 2;
		case VegetationKind::Rock:
		case VegetationKind::Crystal:
		case VegetationKind::Cactus: return 4;
		case VegetationKind::Tree: return 6; // forests stay visible from a few km up
		}
		return 2;
	}

	inline int32_t EffectiveMaxLod(const VegetationEntry& V)
	{
		return V.MaxLod >= 0 ? V.MaxLod : DefaultVegetationMaxLod(V.Kind);
	}

	/** Small scatter (grass, flowers) uses a finer cell grid so dense meadows stay exact. */
	inline bool IsSmallVegetation(VegetationKind Kind)
	{
		return Kind == VegetationKind::Grass || Kind == VegetationKind::Flower;
	}

	struct BiomeDef
	{
		std::string Name;
		Rgb8 PreviewColor;

		/** Climate niche: score = ((T-Tc)/Tr)^2 + ((M-Mc)/Mr)^2 + altitude penalty; lowest wins. */
		double TempCenterC = 15.0;
		double TempRangeC = 10.0;
		double MoistureCenter = 0.5;
		double MoistureRange = 0.25;
		/** Altitude band relative to sea level (soft edges, see BiomeAltitudeSoftness). */
		double MinAltitude = -1.0e9;
		double MaxAltitude = 1.0e9;
		/**
		 * Metres past that limit over which the biome gives way. 0 = at once: the ground then changes
		 * within one voxel, which shows as a stepped line where the neighbour looks different.
		 */
		double MinAltitudeFade = 0.0;
		double MaxAltitudeFade = 0.0;

		uint8_t SurfaceMaterial = 1;
		uint8_t SubsurfaceMaterial = 3;
		uint8_t CliffMaterial = 2;
		double TopsoilDepth = 0.75; // m of SurfaceMaterial
		double SoilDepth = 4.0;     // m down to the strata
		/** Slopes above this (rise/run) show CliffMaterial. */
		double CliffSlope = 1.0;

		/** Ground under dense turf (0 = the surface material). Blended in by the turf that grows there; needs an ecology. */
		uint8_t CoverMaterial = 0;
		/** Turf plants per 100 m^2 that hide the ground completely. */
		double CoverDensity = 150.0;

		// Animal trails (AVPGTrails.h). TrailTraffic 0 = none.
		/** Share of hubs in this biome that animals use, and how hard they wear the ground, 0..1. */
		double TrailTraffic = 0.0;
		double TrailWidth = 0.6;  // m of bare tread
		double TrailDepth = 0.06; // m
		uint8_t TrailMaterial = 3;
		/** Metres a second strand strays from the first in open country; 0 = one line. */
		double TrailBraid = 0.0;

		/** Share of this biome's level ground that is a marsh with open pools between hummocks (PlanetGenerator::FindPool). */
		double Pools = 0.0;

		/** Biome-local relief (dunes, karst, hummocks), blended across biome borders. */
		NoiseLayer Relief{NoiseKind::Billow, 120.0, 3, 2.0, 0.45, 0.0, 81};
		double ReliefHeight = 0.0;

		std::vector<VegetationEntry> Vegetation;
	};

	/**
	 * Ecological fields that decide ground cover (AVPGEcology.h): soil moisture, canopy, light and turf.
	 * Off: plants follow biome, slope, height and temperature only, and the world is generated as before.
	 */
	struct EcologyDef
	{
		bool bEnabled = false;
		/** Glades: openings in the canopy, where trees give way to grass. */
		NoiseLayer Glades{NoiseKind::Fbm, 130.0, 3, 2.0, 0.5, 0.0, 301};
		double GladeShare = 0.3;
		/** Trees left standing in the middle of a glade, 0..1. */
		double GladeTrees = 0.06;
		/** Wet and dry pockets. */
		NoiseLayer Soil{NoiseKind::Fbm, 48.0, 3, 2.0, 0.5, 0.0, 302};
		double SoilVariation = 0.4;
		/** Soil moisture added at a lake shore, fading out up the bank. */
		double ShoreWetness = 0.4;
		/** Soil moisture lost on a 45 degree slope, and on one that also faces the equator. */
		double SlopeDrying = 0.3;
		double SunDrying = 0.2;

		/** Lasting snow on heights: from SnowFromC down to SnowFullC, above SnowAltitude (m), where it can lie. */
		double SnowFromC = 0.5, SnowFullC = -3.5;
		double SnowAltitude = 700.0;
		uint8_t SnowMaterial = 5;
	};

	/** Animal trails (AVPGTrails.h). Needs an ecology. */
	struct TrailNetworkDef
	{
		bool bEnabled = false;
		double CellSize = 480.0; // m, one hub per cell
		/** On soil wetter than this the tread is mud. */
		double MudSoil = 0.68;
		uint8_t MudMaterial = 10;
	};

	/**
	 * Alpine valleys: a lake below a stepped headwall with a stream and falls, walls that rise into peaks on
	 * both sides, open downhill (AVPGValleys.h). They lie where the land has such a hollow: the best place of
	 * a lattice cell, if one is good enough.
	 */
	struct ValleyDef
	{
		bool bEnabled = false;
		double CellSize = 13600.0;  // m
		double Probability = 1.0;   // per cell crossing the surface (before site checks)
		double Reach = 3400.0;      // m, influence radius (must stay <= CellSize / 4)
		double LakeRadiusMin = 170.0, LakeRadiusMax = 320.0; // m
		double LakeDepth = 24.0;    // m
		int32_t Tries = 160;        // places looked at per cell
		double MinRugged = 60.0;    // m, local relief of the terrain map: no search on gentler land
		double WallsMin = 170.0;    // m the land must rise on three sides, 1.5 km from the lake
		double Sharpen = 0.5;       // the mountains around grow by about this share of their height over the lake
		double FallsMin = 70.0, FallsMax = 260.0;            // m, all steps of the falls together
		double MinAltitude = 120.0, MaxAltitude = 2000.0;    // m, of the ground before the valley
		double MinMoisture = 0.28;
		double MinTempC = -3.0, MaxTempC = 15.0;             // at the lake
		double PeakChill = 5.0;    // C colder on the peaks than their height alone makes them: snow from there up
		uint8_t StreamMaterial = 9;  // Gravel
		uint8_t WetRockMaterial = 7; // Basalt: dark, as rock is that never dries
	};

	struct Stratum
	{
		uint8_t Material = 2;
		double Thickness = 50.0; // m
	};

	/** Rock layers below the soil, warped so they fold and outcrop on cliffs. */
	struct StrataDef
	{
		std::vector<Stratum> Layers;
		uint8_t BedrockMaterial = 2;
		NoiseLayer Warp{NoiseKind::Fbm, 900.0, 3, 2.0, 0.5, 0.0, 91};
		double WarpAmplitude = 25.0; // m
	};

	/** "Spaghetti" tunnels: where two independent noise fields are both near zero, inside cave regions. */
	struct CaveDef
	{
		bool bEnabled = false;
		NoiseLayer Tunnels{NoiseKind::Fbm, 220.0, 3, 2.0, 0.45, 0.0, 101};
		/** Tunnel radius in noise units (~0.05..0.12). */
		double Radius = 0.08;
		/** Depth band below the surface. Negative MinDepth lets tunnels break the surface as entrances. */
		double MinDepth = 6.0;
		double MaxDepth = 600.0;
		/** Cave systems cluster where this mask exceeds RegionThreshold. */
		NoiseLayer RegionMask{NoiseKind::Fbm, 6000.0, 2, 2.0, 0.5, 0.0, 111};
		double RegionThreshold = 0.1;
		/** Coarser LODs skip caves (a 4 m tunnel does not exist at 8 m voxels). */
		int32_t MaxLod = 3;
	};

	enum class LandmarkKind : uint8_t
	{
		Crater, // bowl + raised rim (height stamp)
		Mesa,   // flat-topped plateau with steep sides (height stamp)
		Spire,  // free-standing rock pillar (3D SDF, can overhang)
		Volcano, // cone with a summit crater (height stamp); its sites are the body's eruption vents
	};

	/**
	 * One layer of procedurally placed landmarks. At most one per CellSize^3 lattice cell, placed
	 * so its influence never leaves the cell: a sample needs exactly one cell lookup per layer.
	 */
	struct LandmarkLayer
	{
		std::string Name;
		LandmarkKind Kind = LandmarkKind::Crater;
		double CellSize = 8000.0;    // m
		double Probability = 0.5;    // per cell crossing the surface
		double RadiusMin = 200.0;    // m
		double RadiusMax = 1000.0;   // m (influence must stay <= CellSize / 4)
		double HeightMin = 50.0;     // m (Mesa, Spire). Crater depth = radius * DepthRatio
		double HeightMax = 150.0;
		double DepthRatio = 0.2;     // Crater
		double RimRatio = 0.25;      // Crater rim height as a fraction of depth
		uint8_t Material = 0;        // 0 = use the biome's materials

		double InfluenceRadius() const
		{
			switch (Kind)
			{
			case LandmarkKind::Crater: return RadiusMax * 1.6;
			case LandmarkKind::Mesa: return RadiusMax * 1.15;
			case LandmarkKind::Spire: return RadiusMax * 1.6 + HeightMax * 0.2;
			case LandmarkKind::Volcano: return RadiusMax * 1.05;
			}
			return RadiusMax;
		}
	};

	/**
	 * One layer of ruins and constructed landmarks (see AVPGRuins.h for the blueprints).
	 *
	 * Placement works like the natural landmark layers: at most one site per CellSize^3 lattice
	 * cell, placed so its influence never leaves the cell, so a sample needs one cell lookup per
	 * layer. A site is kept only where the ground at its centre (decided on the LOD-3 surface, so it
	 * never depends on the viewing LOD) is dry land, gentle enough and inside the altitude band and
	 * biome list. Each site then hashes its blueprint, yaw, scale, decay and burial.
	 *
	 * Weathering: decay snaps breakable parts and drops optional ones; erosion noise roughens every
	 * surface; burial sinks the blueprint (sand seas); a cover material (moss, drifted sand, dust)
	 * creeps up from the ground and collects in patches. The ruin is smooth-unioned into the ground
	 * with BlendRadius, which reads as soil settled against the stones.
	 */
	struct RuinLayer
	{
		std::string Name;
		/** Library blueprint names; each site picks one by hash. */
		std::vector<std::string> Blueprints;
		double CellSize = 3000.0;   // m
		double Probability = 0.4;   // per cell crossing the surface (before ground checks)
		double ScaleMin = 0.9;
		double ScaleMax = 1.2;
		/** 0 = pristine, 1 = rubble. */
		double DecayMin = 0.2;
		double DecayMax = 0.7;
		/** Fraction of the blueprint height sunk into the ground. */
		double BurialMin = 0.0;
		double BurialMax = 0.05;
		/** Weathering relief, metres (grows with decay). */
		double ErosionAmount = 0.12;
		/** Ground filter at the site centre. */
		double MaxSlope = 0.3;
		double MinAltitude = 3.0;   // m above sea level
		double MaxAltitude = 1.0e9;
		/** Biome names allowed (empty = any). */
		std::vector<std::string> Biomes;
		uint8_t StoneMaterial = AV::Mat::Masonry;
		/** Secondary material that creeps up from the ground (0 = none). */
		uint8_t CoverMaterial = AV::Mat::Moss;
		double CoverHeight = 1.6;   // m above the ground where the cover fades out
		double CoverAmount = 0.6;   // 0..1
		/** Scale the cover by the site's moisture (moss); off for sand drifts and dust. */
		bool bCoverFollowsMoisture = true;
		/**
		 * Glade: trees stay this many metres clear of the footprint, then thin back to full density
		 * over GladeThin metres, so a site reads as a clearing in forest (0 = trees only keep
		 * RuinClearanceFor from the stones). Vegetation only: the terrain field never sees it.
		 */
		double GladeClear = 0.0;
		double GladeThin = 10.0;
		/** Smooth-union radius into the terrain, m. */
		double BlendRadius = 0.8;

		/** Farthest horizontal reach of any site of this layer from its centre, m (needs the library). */
		double InfluenceRadius() const
		{
			double Reach = 0.0;
			for (const std::string& N : Blueprints)
			{
				const int32_t I = FindRuinBlueprint(N);
				if (I >= 0)
				{
					const double R = RuinLibrary()[static_cast<size_t>(I)].FootprintRadius;
					Reach = R > Reach ? R : Reach;
				}
			}
			return Reach * ScaleMax + BlendRadius + ErosionAmount * 2.0 + 2.0;
		}

		/** Tallest site above its base, m. */
		double MaxHeight() const
		{
			double H = 0.0;
			for (const std::string& N : Blueprints)
			{
				const int32_t I = FindRuinBlueprint(N);
				if (I >= 0)
				{
					const double T = RuinLibrary()[static_cast<size_t>(I)].Height;
					H = T > H ? T : H;
				}
			}
			return H * ScaleMax + ErosionAmount * 2.0 + BlendRadius;
		}
	};

	/**
	 * Lakes: still water in natural hollows on land, at most one per CellSize^3 lattice cell.
	 *
	 * A lake is a cap of a sphere (flat water at a constant radius). Its level is the lowest of the
	 * large-scale ground at its centre and at six shoreline points, so the surrounding land holds
	 * it; the bed is a paraboloid below that level, and a bank zone blends the bed back into the
	 * terrain (raising a low levee where the land outside dips below the level). Placement is
	 * climate-aware: only wet enough, gentle, dry-land sites; cold ones freeze over.
	 */
	struct LakeDef
	{
		bool bEnabled = false;
		double CellSize = 6000.0;   // m
		double Probability = 0.4;   // per cell crossing the surface (before site checks)
		double RadiusMin = 120.0;   // m, shoreline radius
		double RadiusMax = 650.0;   // m (RadiusMax * (1 + BankWidth) must stay <= CellSize / 4)
		double DepthRatio = 0.06;   // centre depth = radius * DepthRatio, capped by MaxDepth
		double MaxDepth = 35.0;     // m
		double BankWidth = 0.6;     // bank zone outside the shore, fraction of the radius
		double BankHeight = 1.5;    // m the bank rises above the water at its outer edge
		double MinAltitude = 4.0;   // m above sea level (keeps lakes out of the ocean)
		double MaxAltitude = 3000.0;
		double MaxSlope = 0.12;     // large-scale slope at the centre (rise/run)
		double MinMoisture = 0.3;   // climate moisture at the centre
		double FreezeBelowC = -6.0; // frozen over below this temperature
		uint8_t BedMaterial = 16;   // Silt
		uint8_t ShoreMaterial = 4;  // Sand
		double ShoreBand = 0.12;    // shore material for |t - 1| < band (t = distance / radius)
		/** Reeds, rushes: grow in the band t in [1 - ShoreVegetationInner, 1 + ShoreVegetationOuter]. */
		std::vector<VegetationEntry> ShoreVegetation;
		double ShoreVegetationInner = 0.04;
		double ShoreVegetationOuter = 0.25;

		double InfluenceRadius() const { return RadiusMax * (1.0 + BankWidth); }
	};

	/** Surfaceless giant: islands float in the cloud deck above a crushing core. */
	struct GasWorldDef
	{
		/** Solid core radius as a fraction of the cloud-deck radius. Reaching it is fatal by design. */
		double CoreRadiusFraction = 0.35;
		uint8_t CoreMaterial = 7;

		double IslandCellSize = 9000.0;
		double IslandProbability = 0.35;
		double IslandRadiusMin = 400.0;
		double IslandRadiusMax = 1600.0;
		/** Altitude band above the cloud deck. */
		double IslandAltitudeMin = 2000.0;
		double IslandAltitudeMax = 12000.0;
		/** Underside depth as a fraction of the radius (islands are flat on top, tapered below). */
		double IslandDepthRatio = 0.8;
		double IslandTopThickness = 0.15; // fraction of radius above the centre
		NoiseLayer IslandNoise{NoiseKind::Fbm, 300.0, 4, 2.0, 0.5, 0.0, 121};
		double IslandNoiseAmount = 60.0; // m
		uint8_t IslandRockMaterial = 25;

		/** Preview / AVRender: zonal cloud bands from equator to pole. */
		std::vector<Rgb8> BandColors;
	};

	struct AtmosphereDef
	{
		double SeaLevelDensity = 1.225; // kg/m^3, 0 = airless
		double ScaleHeight = 8500.0;    // m
		double SeaLevelPressure = 101325.0;
		double SeaLevelTemperatureK = 288.15;
		bool bBreathable = true;
		std::string Composition = "N2/O2";
		double CloudCoverage = 0.5;
		Rgb8 SkyTint{120, 170, 235};

		// Weather personality (read by AVRender through IAVPlanetSurface::GetAtmosphere).
		double CloudBase = 1500.0;      // m above sea level
		double CloudThickness = 8000.0; // m
		Rgb8 CloudTint{255, 255, 255};
		double Precipitation = 1.0;     // 0 = never rains or snows
		double Storminess = 0.35;       // 0..1 convective storms where moist
		double DustStorms = 0.0;        // 0..1 dust storms where dry
		Rgb8 DustColor{190, 140, 90};
		double WindSpeed = 12.0;        // m/s at cloud level
	};

	struct ResourceDef
	{
		std::string Name;
		/** Biome name it forms in ("" = any). */
		std::string HostBiome;
		double MinDepth = 0.0;
		double MaxDepth = 50.0;
		/** Relative richness 0..1 (the resource system turns this into deposits). */
		double Abundance = 0.5;
	};

	/** What a world lets you do and what it does to you. Read by gameplay, flight, audio and UI. */
	struct WorldPossibilities
	{
		std::vector<ResourceDef> Resources;
		std::vector<std::string> Hazards;
		std::vector<std::string> Activities;
		double MeanWindSpeed = 5.0; // m/s at the surface
		double Turbulence = 0.2;    // 0..1
		double RadioReception = 1.0;    // 0..1 signal quality of broadcast channels
		double RadioInterference = 0.0; // 0..1 static
	};

	/**
	 * Climate eras and natural disasters (AVCore Pure/AVHazards.h). Data, like everything else in
	 * an archetype: the hazard model never looks at biome or world names.
	 */
	struct HazardProfileDef
	{
		/** Display class for UI and logs, e.g. "Barren", "Arid", "Volcanic"; empty = calm, no hazards. */
		std::string ClimateClass;
		Hazard::ClimateCycle Cycle;
		std::vector<Hazard::HazardDef> Hazards;
		/** Landmark layer whose sites are the eruption vents (a Volcano layer), -1 = none. */
		int32_t VentLandmarkLayer = -1;
	};

	struct PlanetArchetype
	{
		std::string Name;
		std::string Description;
		WorldKind Kind = WorldKind::Rocky;
		double DefaultRadius = 500000.0; // m
		double SurfaceGravity = 9.81;    // m/s^2

		TerrainShape Terrain;
		ClimateModel Climate;
		std::vector<BiomeDef> Biomes;
		/** Sea and lake animals. */
		std::vector<FaunaEntry> Fauna;
		/** Climate-space distance over which two biomes blend. */
		double BiomeBlendWidth = 0.35;
		/** Metres outside a biome's altitude band that cost one unit of score. */
		double BiomeAltitudeSoftness = 60.0;
		StrataDef Strata;
		CaveDef Caves;
		std::vector<LandmarkLayer> Landmarks;
		/** Ruins and constructed landmarks (rocky worlds only). */
		std::vector<RuinLayer> Ruins;
		LakeDef Lakes;
		EcologyDef Ecology;
		TrailNetworkDef Trails;
		ValleyDef Valleys;
		GasWorldDef Gas;
		AtmosphereDef Atmosphere;
		WorldPossibilities World;
		HazardProfileDef HazardProfile;

		/** Human-readable problems that would break determinism bounds or the density contract. */
		std::vector<std::string> Validate() const
		{
			std::vector<std::string> Errors;
			if (DefaultRadius <= 0.0)
			{
				Errors.push_back("DefaultRadius must be > 0");
			}
			if (Kind == WorldKind::Rocky && Biomes.empty())
			{
				Errors.push_back("A rocky world needs at least one biome");
			}
			for (const BiomeDef& B : Biomes)
			{
				if (B.MinAltitudeFade < 0.0 || B.MaxAltitudeFade < 0.0)
				{
					Errors.push_back("Biome '" + B.Name + "': altitude fades must be >= 0");
				}
				if (B.CoverDensity <= 0.0)
				{
					Errors.push_back("Biome '" + B.Name + "': CoverDensity must be > 0");
				}
				for (const VegetationEntry& V : B.Vegetation)
				{
					if (V.PatchSize < 0.0 || V.PatchCover < 0.0 || V.PatchCover > 1.0 || V.GrowHeight < 0.0 || V.MinTempC > V.MaxTempC)
					{
						Errors.push_back("Vegetation '" + V.Name + "' in '" + B.Name + "': invalid patch, height or temperature range");
					}
					if (V.MinLight > V.MaxLight || V.MinSoil > V.MaxSoil || V.CrownRadius < 0.0)
					{
						Errors.push_back("Vegetation '" + V.Name + "' in '" + B.Name + "': invalid niche");
					}
				}
			}
			for (const FaunaEntry& F : Fauna)
			{
				if (F.Species.empty() || F.GroupsPerHectare < 0.0 || F.GroupMin < 1 || F.GroupMin > F.GroupMax || F.MinTempC > F.MaxTempC || F.MinDepth > F.MaxDepth
					|| F.ReefAffinity < 0.0 || F.ReefAffinity > 1.0 || F.KelpAffinity < 0.0 || F.KelpAffinity > 1.0)
				{
					Errors.push_back("Fauna '" + F.Species + "': invalid group, temperature, depth or affinity range");
				}
			}
			if (Ecology.bEnabled && (Ecology.GladeShare < 0.0 || Ecology.GladeShare > 1.0 || Ecology.GladeTrees < 0.0 || Ecology.GladeTrees > 1.0
				|| Ecology.Glades.Wavelength <= 0.0 || Ecology.Soil.Wavelength <= 0.0))
			{
				Errors.push_back("Ecology: shares must be 0..1 and wavelengths > 0");
			}
			if (Trails.bEnabled && (!Ecology.bEnabled || Trails.CellSize < 100.0))
			{
				Errors.push_back("Trails need an ecology and cells of 100 m or more");
			}
			if (Valleys.bEnabled && (!Lakes.bEnabled || Valleys.Reach * 4.0 > Valleys.CellSize || Valleys.LakeRadiusMin <= 0.0 ||
				Valleys.LakeRadiusMax < Valleys.LakeRadiusMin || Valleys.LakeRadiusMax * 8.0 > Valleys.Reach))
			{
				Errors.push_back("Valleys need lakes, a reach of at most CellSize / 4 and lakes of at most an eighth of it");
			}
			int SpireLayers = 0;
			for (const LandmarkLayer& L : Landmarks)
			{
				SpireLayers += L.Kind == LandmarkKind::Spire ? 1 : 0;
				if (L.InfluenceRadius() * 4.0 > L.CellSize)
				{
					Errors.push_back("Landmark layer '" + L.Name + "': influence radius exceeds CellSize / 4");
				}
				if (L.RadiusMin > L.RadiusMax || L.HeightMin > L.HeightMax)
				{
					Errors.push_back("Landmark layer '" + L.Name + "': min > max");
				}
			}
			if (Ruins.size() > 8)
			{
				Errors.push_back("At most 8 ruin layers per world");
			}
			for (const RuinLayer& L : Ruins)
			{
				if (L.Blueprints.empty())
				{
					Errors.push_back("Ruin layer '" + L.Name + "': no blueprints");
				}
				for (const std::string& N : L.Blueprints)
				{
					if (FindRuinBlueprint(N) < 0)
					{
						Errors.push_back("Ruin layer '" + L.Name + "': unknown blueprint '" + N + "'");
					}
				}
				if (L.InfluenceRadius() * 4.0 > L.CellSize)
				{
					Errors.push_back("Ruin layer '" + L.Name + "': influence radius exceeds CellSize / 4");
				}
				if (L.GladeClear < 0.0 || L.GladeThin < 0.0 || (L.InfluenceRadius() + L.GladeClear + L.GladeThin) * 4.0 > L.CellSize)
				{
					Errors.push_back("Ruin layer '" + L.Name + "': glade must be >= 0 and influence + glade within CellSize / 4");
				}
				if (L.ScaleMin <= 0.0 || L.ScaleMin > L.ScaleMax || L.DecayMin > L.DecayMax || L.BurialMin > L.BurialMax || L.BurialMax >= 0.9)
				{
					Errors.push_back("Ruin layer '" + L.Name + "': invalid scale, decay or burial range");
				}
			}
			if (Lakes.bEnabled && (Lakes.InfluenceRadius() * 4.0 > Lakes.CellSize || Lakes.RadiusMin > Lakes.RadiusMax || Lakes.RadiusMin <= 0.0))
			{
				Errors.push_back("Lakes: radius range invalid or influence exceeds CellSize / 4");
			}
			if (SpireLayers > 8)
			{
				Errors.push_back("At most 8 spire landmark layers per world");
			}
			if (Kind == WorldKind::GasGiant)
			{
				const double Infl = (Gas.IslandRadiusMax + Gas.IslandNoiseAmount) * 1.2;
				if (Infl * 2.0 > Gas.IslandCellSize * 0.5)
				{
					Errors.push_back("Gas world: islands too large for IslandCellSize");
				}
			}
			const int32_t VentLayer = HazardProfile.VentLandmarkLayer;
			if (VentLayer >= 0 && (VentLayer >= static_cast<int32_t>(Landmarks.size()) || Landmarks[static_cast<size_t>(VentLayer)].Kind != LandmarkKind::Volcano))
			{
				Errors.push_back("HazardProfile: VentLandmarkLayer must name a Volcano landmark layer");
			}
			for (const Hazard::HazardDef& H : HazardProfile.Hazards)
			{
				if (H.Type == Hazard::Kind::Eruption && VentLayer < 0)
				{
					Errors.push_back("HazardProfile: eruptions need a VentLandmarkLayer");
				}
				if (H.MeanIntervalHours <= 0.0 || H.DurationMin > H.DurationMax || H.RadiusMin > H.RadiusMax || H.SeverityMin > H.SeverityMax)
				{
					Errors.push_back(std::string("HazardProfile: invalid ranges for ") + Hazard::KindName(H.Type));
				}
			}
			for (const BiomeDef& B : Biomes)
			{
				if (B.TempRangeC <= 0.0 || B.MoistureRange <= 0.0)
				{
					Errors.push_back("Biome '" + B.Name + "': ranges must be > 0");
				}
			}
			return Errors;
		}
	};

	/** A concrete planet: archetype + seed + overrides. */
	struct PlanetDesc
	{
		PlanetArchetype Archetype;
		uint64_t Seed = 0;
		double RadiusOverride = 0.0; // 0 = Archetype.DefaultRadius
		/** The data of Archetype.Terrain.Map. Null: the noise continents are used instead. */
		std::shared_ptr<const TerrainMap> Map;
	};
} // namespace AV::PlanetGen
