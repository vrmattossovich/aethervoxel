// Copyright AetherVoxel. All rights reserved.
//
// UAVPlanetArchetype — the Data Asset designers edit to make a world. One asset per kind of world;
// a planet is archetype + seed + overrides (see UAVPlanetGenSettings).
//
// Every field mirrors AV::PlanetGen::PlanetArchetype (PlanetGen/AVPGArchetype.h) 1:1 so the
// generator never touches UObjects on worker threads: ToPure() runs once when a planet is built.
// "Load Preset" fills the asset from one of the built-in worlds as a starting point.

#pragma once

#include "CoreMinimal.h"
#include "Engine/DataAsset.h"
#include "PlanetGen/AVPGArchetype.h"
#include "Contracts/AVPlanetSurface.h" // EAVVegetationKind (shared with AVRender)
#include "Contracts/AVHazardQuery.h"   // EAVHazardKind
#include "AVPlanetArchetype.generated.h"

class UStaticMesh;

UENUM(BlueprintType)
enum class EAVPlanetPreset : uint8
{
	TemperateHome,
	AirlessMoon,
	DuneWorld,
	CloudGiant,
	VolcanicWorld,
	FrozenMoon,
};

UENUM(BlueprintType)
enum class EAVWorldKind : uint8
{
	Rocky,
	GasGiant,
};

UENUM(BlueprintType)
enum class EAVNoiseKind : uint8
{
	Fbm,
	Ridged,
	Billow,
};

UENUM(BlueprintType)
enum class EAVLandmarkKind : uint8
{
	Crater,
	Mesa,
	Spire,
	Volcano,
};

USTRUCT(BlueprintType)
struct AVPLANETGEN_API FAVNoiseLayer
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Noise") EAVNoiseKind Kind = EAVNoiseKind::Fbm;
	/** Metres, first octave. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Noise", meta = (ClampMin = "0.01", Units = "m")) double Wavelength = 1000.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Noise", meta = (ClampMin = "1", ClampMax = "16")) int32 Octaves = 4;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Noise", meta = (ClampMin = "1.1")) double Lacunarity = 2.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Noise", meta = (ClampMin = "0", ClampMax = "1")) double Gain = 0.5;
	/** Derivative damping: smooth slopes, detail in valleys. 0 = off. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Noise", meta = (ClampMin = "0")) double Erosion = 0.0;
	/** Decorrelates layers that share parameters. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Noise") int32 Salt = 0;
};

USTRUCT(BlueprintType)
struct AVPLANETGEN_API FAVTerrainShape
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Warp") FAVNoiseLayer Warp;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Warp", meta = (Units = "m")) double WarpAmplitude = 0.0;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Continents") FAVNoiseLayer Continents;
	/** Positive = more land. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Continents", meta = (ClampMin = "-1", ClampMax = "1")) double SeaLevelBias = 0.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Continents", meta = (Units = "m")) double LandHeight = 800.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Continents", meta = (Units = "m")) double OceanDepth = 2500.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Continents") bool bHasOcean = true;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Mountains") FAVNoiseLayer Mountains;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Mountains", meta = (Units = "m")) double MountainHeight = 0.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Mountains") double MountainMaskStart = 0.05;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Mountains") double MountainMaskEnd = 0.35;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Hills") FAVNoiseLayer Hills;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Hills", meta = (Units = "m")) double HillHeight = 0.0;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Detail") FAVNoiseLayer Detail;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Detail", meta = (Units = "m")) double DetailHeight = 0.0;

	/** A terrain map in Content/AVPlanets (made by Tools/PlanetMap) that replaces continents, mountains and hills. Empty = none. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Map") FString MapFile;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Map", meta = (ClampMin = "0")) double MapHeightScale = 1.0;
	/** Where a game starts, degrees (north and east positive); both 0 = searched for. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Map") double MapStartLatitude = 0.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Map") double MapStartLongitude = 0.0;
};

USTRUCT(BlueprintType)
struct AVPLANETGEN_API FAVClimateModel
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Temperature") double EquatorTempC = 28.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Temperature") double PoleTempC = -25.0;
	/** 0: linear in sin(latitude); 1: sin^2 (wider warm belt). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Temperature", meta = (ClampMin = "0", ClampMax = "1")) double LatitudeCurve = 0.6;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Temperature") double LapseRatePerKm = 6.5;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Temperature") FAVNoiseLayer TemperatureNoise;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Temperature") double TemperatureNoiseC = 4.0;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Moisture", meta = (ClampMin = "0", ClampMax = "1")) double MoistureBase = 0.5;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Moisture") FAVNoiseLayer MoistureNoise;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Moisture") double MoistureNoiseAmount = 0.35;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Moisture") double ContinentalDrying = 0.2;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Moisture") double InlandScale = 3.0;
};

USTRUCT(BlueprintType)
struct AVPLANETGEN_API FAVVegetationEntry
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vegetation") FName Name;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vegetation") EAVVegetationKind Kind = EAVVegetationKind::Tree;
	/** Rendered by AVRender's foliage spawner. Not read by generation. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vegetation") TSoftObjectPtr<UStaticMesh> Mesh;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vegetation", meta = (ClampMin = "0")) double DensityPer100m2 = 1.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vegetation", meta = (ClampMin = "0", ClampMax = "89", Units = "deg")) double MaxSlopeDegrees = 31.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vegetation", meta = (Units = "m")) double MinAltitude = -1.0e9;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vegetation", meta = (Units = "m")) double MaxAltitude = 1.0e9;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vegetation") double MinScale = 0.8;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vegetation") double MaxScale = 1.2;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vegetation") bool bAlignToNormal = false;
	/** Coarsest voxel LOD whose chunks still carry this entry; -1 = default for the kind (grass 1, trees 4). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vegetation", meta = (ClampMin = "-1", ClampMax = "12")) int32 MaxLod = -1;
	/** Mean ground (or water) temperature it tolerates, C. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vegetation") double MinTempC = -1.0e9;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vegetation") double MaxTempC = 1.0e9;
	/** Grows in patches about this wide (0 = evenly). The same size and salt share patches, e.g. one coral reef. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vegetation", meta = (ClampMin = "0", Units = "m")) double PatchSize = 0.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vegetation", meta = (ClampMin = "0", ClampMax = "1")) double PatchCover = 0.5;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vegetation") int32 PatchSalt = 0;
	/** Lives on the bed under water and nowhere else (Coral and Kelp always do). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vegetation") bool bAquatic = false;
	/** Height at scale 1. Under water the scale is limited so the tip stays below the surface (0 = no limit). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vegetation", meta = (ClampMin = "0", Units = "m")) double GrowHeight = 0.0;

	/** Light it grows in on a world with an ecology: 0 under closed crowns, 1 open sky. Soft edges. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vegetation", meta = (ClampMin = "0", ClampMax = "1")) double MinLight = 0.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vegetation", meta = (ClampMin = "0", ClampMax = "1")) double MaxLight = 1.0;
	/** Soil moisture it grows in: 0 dust, 1 waterlogged. Soft edges. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vegetation", meta = (ClampMin = "0", ClampMax = "1")) double MinSoil = 0.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vegetation", meta = (ClampMin = "0", ClampMax = "1")) double MaxSoil = 1.0;
	/** Turf: where it stands, the ground takes the biome's CoverMaterial. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vegetation") bool bTurf = false;
	/** Crown radius at scale 1, the shade it casts; 0 = default for the kind (trees 3 m, others none). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vegetation", meta = (ClampMin = "0", Units = "m")) double CrownRadius = 0.0;
};

/** Fields that decide ground cover: soil moisture, glades, light (PlanetGen/AVPGEcology.h). */
USTRUCT(BlueprintType)
struct AVPLANETGEN_API FAVEcologyDef
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ecology") bool bEnabled = false;
	/** Openings in the canopy, where trees give way to grass. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ecology") FAVNoiseLayer Glades;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ecology", meta = (ClampMin = "0", ClampMax = "1")) double GladeShare = 0.3;
	/** Trees left standing in the middle of a glade. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ecology", meta = (ClampMin = "0", ClampMax = "1")) double GladeTrees = 0.06;
	/** Wet and dry pockets. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ecology") FAVNoiseLayer Soil;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ecology") double SoilVariation = 0.4;
	/** Soil moisture added at a lake shore. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ecology") double ShoreWetness = 0.4;
	/** Soil moisture lost on a 45 degree slope, and on one that also faces the equator. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ecology") double SlopeDrying = 0.3;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ecology") double SunDrying = 0.2;
	/** Lasting snow on heights: from SnowFromC down to SnowFullC, above SnowAltitude. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ecology") double SnowFromC = 0.5;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ecology") double SnowFullC = -3.5;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ecology", meta = (Units = "m")) double SnowAltitude = 700.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ecology") uint8 SnowMaterial = 5;
};

/** Animal trails between drinking, feeding and resting places (PlanetGen/AVPGTrails.h). Needs an ecology. */
USTRUCT(BlueprintType)
struct AVPLANETGEN_API FAVTrailNetworkDef
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Trails") bool bEnabled = false;
	/** One gathering place per cell of this size. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Trails", meta = (ClampMin = "100", Units = "m")) double CellSize = 480.0;
	/** On soil wetter than this the tread is MudMaterial. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Trails", meta = (ClampMin = "0", ClampMax = "1")) double MudSoil = 0.68;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Trails") uint8 MudMaterial = 10;
};

/** Alpine valleys with a lake, falls and peaks (PlanetGen/AVPGValleys.h). Metres and degrees C; needs lakes. */
USTRUCT(BlueprintType)
struct AVPLANETGEN_API FAVValleyDef
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Valleys") bool bEnabled = false;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Valleys") double CellSize = 13600.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Valleys") double Probability = 1.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Valleys") double Reach = 3400.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Valleys") double LakeRadiusMin = 170.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Valleys") double LakeRadiusMax = 320.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Valleys") double LakeDepth = 24.0;
	/** Places looked at per cell; the best one is taken if the land rises WallsMin (m) on three sides of it. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Valleys", meta = (ClampMin = "1", ClampMax = "1000")) int32 Tries = 160;
	/** Local relief of the terrain map (m) below which nothing is searched. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Valleys") double MinRugged = 60.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Valleys") double WallsMin = 170.0;
	/** The mountains around a valley grow by about this share of their height over the lake. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Valleys") double Sharpen = 0.5;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Valleys") double FallsMin = 70.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Valleys") double FallsMax = 260.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Valleys") double MinAltitude = 120.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Valleys") double MaxAltitude = 2000.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Valleys") double MinMoisture = 0.28;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Valleys") double MinTempC = -3.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Valleys") double MaxTempC = 15.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Valleys") double PeakChill = 11.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Valleys") uint8 StreamMaterial = 9;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Valleys") uint8 WetRockMaterial = 7;
};

namespace AV::PlanetGen
{
	/** The engine-side copy of one fauna entry (used by the asset and by IAVPlanetSurface::GetSeaLife). */
	inline FAVSeaLifeEntry ToSeaLifeEntry(const FaunaEntry& F)
	{
		FAVSeaLifeEntry E;
		E.Species = FName(UTF8_TO_TCHAR(F.Species.c_str()));
		E.GroupsPerHectare = float(F.GroupsPerHectare);
		E.GroupMin = F.GroupMin;
		E.GroupMax = F.GroupMax;
		E.MinTempC = float(F.MinTempC);
		E.MaxTempC = float(F.MaxTempC);
		E.MinDepth = float(F.MinDepth);
		E.MaxDepth = float(F.MaxDepth);
		E.ReefAffinity = float(F.ReefAffinity);
		E.KelpAffinity = float(F.KelpAffinity);
		E.bLake = F.bLake;
		return E;
	}
}

USTRUCT(BlueprintType)
struct AVPLANETGEN_API FAVBiomeDef
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Biome") FName Name;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Biome") FColor PreviewColor = FColor(120, 160, 90);

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Niche") double TempCenterC = 15.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Niche", meta = (ClampMin = "0.01")) double TempRangeC = 10.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Niche") double MoistureCenter = 0.5;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Niche", meta = (ClampMin = "0.01")) double MoistureRange = 0.25;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Niche", meta = (Units = "m")) double MinAltitude = -1.0e9;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Niche", meta = (Units = "m")) double MaxAltitude = 1.0e9;
	/** Metres past that limit over which the biome gives way; 0 = at once. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Niche", meta = (Units = "m", ClampMin = "0")) double MinAltitudeFade = 0.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Niche", meta = (Units = "m", ClampMin = "0")) double MaxAltitudeFade = 0.0;

	/** Terrain material ids (see PlanetGen/AVPGMaterials.h). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Materials") uint8 SurfaceMaterial = 1;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Materials") uint8 SubsurfaceMaterial = 3;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Materials") uint8 CliffMaterial = 2;
	/** Ground under dense turf; 0 = the surface material. Needs an ecology. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Materials") uint8 CoverMaterial = 0;
	/** Turf plants per 100 m^2 that hide the ground completely. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Materials", meta = (ClampMin = "1")) double CoverDensity = 150.0;

	/** Animal trails: share of hubs in use and how hard they wear the ground; 0 = none. Needs Trails.bEnabled. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Trails", meta = (ClampMin = "0", ClampMax = "1")) double TrailTraffic = 0.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Trails", meta = (ClampMin = "0.1", ClampMax = "3", Units = "m")) double TrailWidth = 0.6;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Trails", meta = (ClampMin = "0", ClampMax = "0.5", Units = "m")) double TrailDepth = 0.06;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Trails") uint8 TrailMaterial = 3;
	/** How far a second strand strays from the first in open country; 0 = one line. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Trails", meta = (ClampMin = "0", ClampMax = "4", Units = "m")) double TrailBraid = 0.0;
	/** Share of the level ground that is a marsh with open pools between hummocks. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Water", meta = (ClampMin = "0", ClampMax = "1")) double Pools = 0.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Materials", meta = (Units = "m")) double TopsoilDepth = 0.75;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Materials", meta = (Units = "m")) double SoilDepth = 4.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Materials", meta = (ClampMin = "0", ClampMax = "89", Units = "deg")) double CliffSlopeDegrees = 45.0;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Relief") FAVNoiseLayer Relief;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Relief", meta = (Units = "m")) double ReliefHeight = 0.0;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Vegetation") TArray<FAVVegetationEntry> Vegetation;
};

USTRUCT(BlueprintType)
struct AVPLANETGEN_API FAVStratum
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Strata") uint8 Material = 2;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Strata", meta = (Units = "m")) double Thickness = 50.0;
};

USTRUCT(BlueprintType)
struct AVPLANETGEN_API FAVStrataDef
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Strata") TArray<FAVStratum> Layers;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Strata") uint8 BedrockMaterial = 2;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Strata") FAVNoiseLayer Warp;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Strata", meta = (Units = "m")) double WarpAmplitude = 25.0;
};

USTRUCT(BlueprintType)
struct AVPLANETGEN_API FAVCaveDef
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Caves") bool bEnabled = false;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Caves") FAVNoiseLayer Tunnels;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Caves", meta = (ClampMin = "0")) double Radius = 0.08;
	/** Negative lets tunnels break the surface as entrances. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Caves", meta = (Units = "m")) double MinDepth = 6.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Caves", meta = (Units = "m")) double MaxDepth = 600.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Caves") FAVNoiseLayer RegionMask;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Caves") double RegionThreshold = 0.1;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Caves", meta = (ClampMin = "0")) int32 MaxLod = 3;
};

USTRUCT(BlueprintType)
struct AVPLANETGEN_API FAVLandmarkLayer
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Landmark") FName Name;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Landmark") EAVLandmarkKind Kind = EAVLandmarkKind::Crater;
	/** Influence radius must stay <= CellSize / 4 (validated). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Landmark", meta = (Units = "m")) double CellSize = 8000.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Landmark", meta = (ClampMin = "0", ClampMax = "1")) double Probability = 0.5;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Landmark", meta = (Units = "m")) double RadiusMin = 200.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Landmark", meta = (Units = "m")) double RadiusMax = 1000.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Landmark", meta = (Units = "m")) double HeightMin = 50.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Landmark", meta = (Units = "m")) double HeightMax = 150.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Landmark") double DepthRatio = 0.2;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Landmark") double RimRatio = 0.25;
	/** 0 = use the biome's materials. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Landmark") uint8 Material = 0;
};

/** Ruins and constructed landmarks (see AV::PlanetGen::RuinLayer and AVPGRuins.h for the blueprints). */
USTRUCT(BlueprintType)
struct AVPLANETGEN_API FAVRuinLayer
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ruins") FName Name;
	/** Library blueprints: ArchGate, Colonnade, StoneCircle, Watchtower, Hall, Aqueduct, Monolith, StepTemple, ShardRing. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ruins") TArray<FName> Blueprints;
	/** The largest blueprint's reach must stay <= CellSize / 4 (validated). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ruins", meta = (Units = "m")) double CellSize = 3000.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ruins", meta = (ClampMin = "0", ClampMax = "1")) double Probability = 0.4;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ruins", meta = (ClampMin = "0.1")) double ScaleMin = 0.9;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ruins", meta = (ClampMin = "0.1")) double ScaleMax = 1.2;
	/** 0 = pristine, 1 = rubble. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ruins", meta = (ClampMin = "0", ClampMax = "1")) double DecayMin = 0.2;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ruins", meta = (ClampMin = "0", ClampMax = "1")) double DecayMax = 0.7;
	/** Fraction of the blueprint height sunk into the ground. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ruins", meta = (ClampMin = "0", ClampMax = "0.89")) double BurialMin = 0.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ruins", meta = (ClampMin = "0", ClampMax = "0.89")) double BurialMax = 0.05;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ruins", meta = (Units = "m")) double ErosionAmount = 0.12;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ruins") double MaxSlope = 0.3;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ruins", meta = (Units = "m")) double MinAltitude = 3.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ruins", meta = (Units = "m")) double MaxAltitude = 1.0e9;
	/** Allowed biomes (empty = any). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ruins") TArray<FName> Biomes;
	/** AV terrain material ids (Pure/AVTerrainMaterials.h): 26 Masonry, 27 DarkMonolith, 28 SandstoneBlock. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ruins") uint8 StoneMaterial = 26;
	/** Creeps up from the ground: 21 Moss, 4 Sand, 8 Regolith ... 0 = none. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ruins") uint8 CoverMaterial = 21;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ruins", meta = (Units = "m")) double CoverHeight = 1.6;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ruins", meta = (ClampMin = "0", ClampMax = "1")) double CoverAmount = 0.6;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ruins") bool bCoverFollowsMoisture = true;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ruins", meta = (Units = "m")) double BlendRadius = 0.8;
	/** Trees keep this far beyond the footprint (a forest clearing); 0 = no glade. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ruins", meta = (Units = "m", ClampMin = "0")) double GladeClear = 0.0;
	/** Then thin back to full density over this distance. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ruins", meta = (Units = "m", ClampMin = "0")) double GladeThin = 10.0;
};

/** Lakes: still water in natural hollows on land (see AV::PlanetGen::LakeDef). */
USTRUCT(BlueprintType)
struct AVPLANETGEN_API FAVLakeDef
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Lakes") bool bEnabled = false;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Lakes", meta = (Units = "m")) double CellSize = 6000.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Lakes", meta = (ClampMin = "0", ClampMax = "1")) double Probability = 0.4;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Lakes", meta = (Units = "m")) double RadiusMin = 120.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Lakes", meta = (Units = "m")) double RadiusMax = 650.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Lakes") double DepthRatio = 0.06;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Lakes", meta = (Units = "m")) double MaxDepth = 35.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Lakes") double BankWidth = 0.6;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Lakes", meta = (Units = "m")) double BankHeight = 1.5;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Placement", meta = (Units = "m")) double MinAltitude = 4.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Placement", meta = (Units = "m")) double MaxAltitude = 3000.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Placement", meta = (ClampMin = "0", ClampMax = "89", Units = "deg")) double MaxSlopeDegrees = 6.8;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Placement", meta = (ClampMin = "0", ClampMax = "1")) double MinMoisture = 0.3;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Placement") double FreezeBelowC = -6.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Materials") uint8 BedMaterial = 16;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Materials") uint8 ShoreMaterial = 4;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Materials") double ShoreBand = 0.12;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Shore") TArray<FAVVegetationEntry> ShoreVegetation;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Shore") double ShoreVegetationInner = 0.04;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Shore") double ShoreVegetationOuter = 0.25;
};

USTRUCT(BlueprintType)
struct AVPLANETGEN_API FAVGasWorldDef
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Core", meta = (ClampMin = "0.01", ClampMax = "0.95")) double CoreRadiusFraction = 0.35;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Core") uint8 CoreMaterial = 7;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Islands", meta = (Units = "m")) double IslandCellSize = 9000.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Islands", meta = (ClampMin = "0", ClampMax = "1")) double IslandProbability = 0.35;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Islands", meta = (Units = "m")) double IslandRadiusMin = 400.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Islands", meta = (Units = "m")) double IslandRadiusMax = 1600.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Islands", meta = (Units = "m")) double IslandAltitudeMin = 2000.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Islands", meta = (Units = "m")) double IslandAltitudeMax = 12000.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Islands") double IslandDepthRatio = 0.8;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Islands") double IslandTopThickness = 0.15;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Islands") FAVNoiseLayer IslandNoise;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Islands", meta = (Units = "m")) double IslandNoiseAmount = 60.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Islands") uint8 IslandRockMaterial = 25;
	/** Zonal cloud bands, equator to pole (preview and AVRender). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Clouds") TArray<FColor> BandColors;
};

USTRUCT(BlueprintType)
struct AVPLANETGEN_API FAVAtmosphereDef
{
	GENERATED_BODY()

	/** kg/m^3; 0 = airless. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Atmosphere") double SeaLevelDensity = 1.225;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Atmosphere", meta = (Units = "m")) double ScaleHeight = 8500.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Atmosphere") double SeaLevelPressure = 101325.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Atmosphere") double SeaLevelTemperatureK = 288.15;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Atmosphere") bool bBreathable = true;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Atmosphere") FString Composition = TEXT("N2/O2");
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Atmosphere", meta = (ClampMin = "0", ClampMax = "1")) double CloudCoverage = 0.5;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Atmosphere") FColor SkyTint = FColor(120, 170, 235);

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Weather", meta = (Units = "m")) double CloudBase = 1500.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Weather", meta = (Units = "m")) double CloudThickness = 8000.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Weather") FColor CloudTint = FColor(255, 255, 255);
	/** Scales rain and snow; 0 = it never precipitates. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Weather", meta = (ClampMin = "0", ClampMax = "3")) double Precipitation = 1.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Weather", meta = (ClampMin = "0", ClampMax = "1")) double Storminess = 0.35;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Weather", meta = (ClampMin = "0", ClampMax = "1")) double DustStorms = 0.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Weather") FColor DustColor = FColor(190, 140, 90);
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Weather", meta = (Units = "MetersPerSecond")) double WindSpeed = 12.0;
};

USTRUCT(BlueprintType)
struct AVPLANETGEN_API FAVResourceDef
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Resource") FName Name;
	/** Biome name; None = any. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Resource") FName HostBiome;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Resource", meta = (Units = "m")) double MinDepth = 0.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Resource", meta = (Units = "m")) double MaxDepth = 50.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Resource", meta = (ClampMin = "0", ClampMax = "1")) double Abundance = 0.5;
};

/** What a world lets you do and what it does to you. Read by gameplay, flight, audio and UI. */
USTRUCT(BlueprintType)
struct AVPLANETGEN_API FAVWorldPossibilities
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Possibilities") TArray<FAVResourceDef> Resources;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Possibilities") TArray<FName> Hazards;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Possibilities") TArray<FName> Activities;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight") double MeanWindSpeed = 5.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight", meta = (ClampMin = "0", ClampMax = "1")) double Turbulence = 0.2;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Radio", meta = (ClampMin = "0", ClampMax = "1")) double RadioReception = 1.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Radio", meta = (ClampMin = "0", ClampMax = "1")) double RadioInterference = 0.0;
};

/** One kind of natural disaster (mirrors AV::Hazard::HazardDef). */
USTRUCT(BlueprintType)
struct AVPLANETGEN_API FAVHazardDef
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Hazard") EAVHazardKind Kind = EAVHazardKind::Quake;
	/** Mean game hours between events felt at one place (per vent for eruptions, per body for showers and solar storms), at era severity 0.5. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Hazard", meta = (ClampMin = "0.01")) double MeanIntervalHours = 24.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Hazard", meta = (Units = "s")) double DurationMin = 120.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Hazard", meta = (Units = "s")) double DurationMax = 600.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Hazard", meta = (Units = "m")) double RadiusMin = 20000.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Hazard", meta = (Units = "m")) double RadiusMax = 60000.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Hazard", meta = (ClampMin = "0", ClampMax = "1")) double SeverityMin = 0.2;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Hazard", meta = (ClampMin = "0", ClampMax = "1")) double SeverityMax = 1.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Hazard", meta = (Units = "deg")) double LatitudeMinDeg = 0.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Hazard", meta = (Units = "deg")) double LatitudeMaxDeg = 90.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Hazard", meta = (Units = "MetersPerSecond")) double MoveSpeed = 0.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Hazard", meta = (Units = "s")) double WarningLead = 120.0;
	/** Eruptions: cryovolcanic (ice and snow instead of ash and lava). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Hazard") bool bCryo = false;
	/** Quakes: duration multiplier for undamped bodies (the Moon rings for minutes). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Hazard", meta = (ClampMin = "0.1")) double Ringing = 1.0;
};

/** Climate eras and natural disasters (mirrors AV::PlanetGen::HazardProfileDef). */
USTRUCT(BlueprintType)
struct AVPLANETGEN_API FAVHazardProfile
{
	GENERATED_BODY()

	/** "Barren", "Arid", "Volcanic", ...; empty = a calm world with no hazards. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Climate") FString ClimateClass;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Climate", meta = (ClampMin = "0", ClampMax = "1")) double BaselineSeverity = 0.25;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Climate", meta = (ClampMin = "0", ClampMax = "0.5")) double SeverityAmplitude = 0.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Climate", meta = (ClampMin = "1")) double PeriodHours = 96.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Climate") double TemperatureSwingC = 0.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Climate") double MoistureSwing = 0.0;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Disasters") TArray<FAVHazardDef> Hazards;
	/** Index into Landmarks of the Volcano layer whose cones are the eruption vents; -1 = none. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Disasters") int32 VentLandmarkLayer = -1;
};

UCLASS(BlueprintType)
class AVPLANETGEN_API UAVPlanetArchetype : public UPrimaryDataAsset
{
	GENERATED_BODY()

public:
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "World") FText DisplayName;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "World", meta = (MultiLine = true)) FText Description;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "World") EAVWorldKind Kind = EAVWorldKind::Rocky;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "World", meta = (Units = "m", ClampMin = "1000")) double DefaultRadius = 500000.0;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "World") double SurfaceGravity = 9.81;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Terrain", meta = (EditCondition = "Kind == EAVWorldKind::Rocky")) FAVTerrainShape Terrain;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Climate") FAVClimateModel Climate;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Biomes") TArray<FAVBiomeDef> Biomes;
	/** Sea and lake animals: species, groups per hectare, and the water they live in. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Life") TArray<FAVSeaLifeEntry> Fauna;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Biomes") double BiomeBlendWidth = 0.35;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Biomes", meta = (Units = "m")) double BiomeAltitudeSoftness = 60.0;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Underground", meta = (EditCondition = "Kind == EAVWorldKind::Rocky")) FAVStrataDef Strata;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Underground", meta = (EditCondition = "Kind == EAVWorldKind::Rocky")) FAVCaveDef Caves;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Landmarks", meta = (EditCondition = "Kind == EAVWorldKind::Rocky")) TArray<FAVLandmarkLayer> Landmarks;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Ruins", meta = (EditCondition = "Kind == EAVWorldKind::Rocky")) TArray<FAVRuinLayer> Ruins;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Water", meta = (EditCondition = "Kind == EAVWorldKind::Rocky")) FAVLakeDef Lakes;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Biomes", meta = (EditCondition = "Kind == EAVWorldKind::Rocky")) FAVEcologyDef Ecology;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Biomes", meta = (EditCondition = "Kind == EAVWorldKind::Rocky")) FAVTrailNetworkDef Trails;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Landmarks", meta = (EditCondition = "Kind == EAVWorldKind::Rocky")) FAVValleyDef Valleys;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Gas World", meta = (EditCondition = "Kind == EAVWorldKind::GasGiant")) FAVGasWorldDef Gas;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Atmosphere") FAVAtmosphereDef Atmosphere;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Possibilities") FAVWorldPossibilities World;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Climate and Disasters") FAVHazardProfile HazardProfile;

	/** Convert to the engine-independent form the generator runs on. */
	void ToPure(AV::PlanetGen::PlanetArchetype& Out) const;

	/** Overwrite this asset from the engine-independent form (used by Load Preset). */
	void FromPure(const AV::PlanetGen::PlanetArchetype& In);

#if WITH_EDITORONLY_DATA
	UPROPERTY(EditAnywhere, Category = "Preset", meta = (DisplayPriority = "0"))
	EAVPlanetPreset PresetToLoad = EAVPlanetPreset::TemperateHome;
#endif

#if WITH_EDITOR
	/** Replace every field with the chosen built-in world (undoable). */
	UFUNCTION(CallInEditor, Category = "Preset")
	void LoadPreset();

	virtual EDataValidationResult IsDataValid(class FDataValidationContext& Context) const override;
#endif

	static AV::PlanetGen::PlanetArchetype MakePresetPure(EAVPlanetPreset Preset);
};
