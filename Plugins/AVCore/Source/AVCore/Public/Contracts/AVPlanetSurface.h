// Copyright AetherVoxel. All rights reserved.
//
// IAVPlanetSurface — what a body's surface is like, beyond the voxel density. Provided by
// AVPlanetGen (one per body, keyed by body id in UAVServiceRegistry); consumed by AVRender
// (ocean, lakes, vegetation), AVPlayer (spawn, swimming), and later AVFlight, AVAudio and AVUI.
//
// Contract
//   * Pure: every answer is a function of (seed, archetype, arguments). The same chunk always
//     scatters the same instances, so vegetation can be dropped and regenerated freely.
//   * Thread-safe: every const method may be called from worker threads concurrently.
//   * Positions are FrameLocal metres (body-centred, rotating frame), never engine cm.
//   * Vegetation type ids are indices into GetVegetationTypes(), stable for the body's lifetime.
//
// Why a separate contract: IAVDensitySource is the hot path AVVoxel calls millions of times; this
// one is the slow, descriptive side (biomes, water, life) that renderers and gameplay read.

#pragma once

#include "CoreMinimal.h"
#include "UObject/Interface.h"
#include "Misc/Crc.h"
#include "Pure/AVGasGiantAtmosphere.h"
#include "AVPlanetSurface.generated.h"

class UStaticMesh;

UENUM(BlueprintType)
enum class EAVVegetationKind : uint8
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

/** One scatterable kind of thing on a body (from the archetype's biome vegetation sets). */
USTRUCT(BlueprintType)
struct AVCORE_API FAVVegetationType
{
	GENERATED_BODY()

	/** Archetype name, e.g. "Broadleaf Tree". Renderers bind meshes by this name (then by Kind). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Vegetation") FName Name;
	/** Biome it grows in, e.g. "Temperate Forest", or "Lake shore". */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Vegetation") FName Biome;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Vegetation") EAVVegetationKind Kind = EAVVegetationKind::Tree;
	/** Coarsest voxel LOD whose chunks still scatter this type (grass ~1, trees ~4). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Vegetation") int32 MaxLod = 2;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Vegetation") float MinScale = 1.0f;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Vegetation") float MaxScale = 1.0f;
	/** Grows under water (kelp, coral). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Vegetation") bool bAquatic = false;
	/** Mesh the archetype asset assigned, if any (renderers fall back to their own library). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Vegetation") TSoftObjectPtr<UStaticMesh> Mesh;
};

/** One placed instance. Plain struct: scatter results are large and never reflected. */
struct AVCORE_API FAVScatterInstance
{
	FVector3d Position = FVector3d::ZeroVector; // frame-local metres, on the ground
	FVector3f Up = FVector3f::UnitZ();          // unit, frame-local axes
	float Scale = 1.0f;
	float Yaw01 = 0.0f;                         // rotation about Up, fraction of a turn
	int32 Type = INDEX_NONE;                    // index into GetVegetationTypes()
};

UENUM(BlueprintType)
enum class EAVWaterKind : uint8
{
	Ocean,
	Lake,
};

/** The surface of a piece of a lake that isn't round: a grid of points, row by row. Along a row x down the rows points up. */
struct AVCORE_API FAVWaterSheet
{
	int32 Steps = 0;            // (Steps + 1)^2 points
	TArray<FVector3f> Offsets;  // m from the body's CentreDirection * SurfaceRadius, frame-local axes
	TArray<uint8> Wet;          // 0: no part of the lake here, drop the triangles that touch it
};

/** A body of still water. The ocean is a sphere; a lake is a cap of a sphere (flat to the eye). */
USTRUCT(BlueprintType)
struct AVCORE_API FAVWaterBody
{
	GENERATED_BODY()

	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Water") EAVWaterKind Kind = EAVWaterKind::Ocean;
	/** Stable id (lake cell hash; 0 for the ocean). */
	uint64 Id = 0;
	/** Unit direction of the lake centre (frame-local). Unused for the ocean. */
	FVector3d CentreDirection = FVector3d::UnitZ();
	/** Water surface, metres from the body centre. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Water") double SurfaceRadius = 0.0;
	/** Shoreline radius along the surface in metres (0 = covers the whole sphere, the ocean). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Water") double ShoreRadius = 0.0;
	/** Deepest point, metres. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Water") double MaxDepth = 0.0;
	/** Frozen over (ice sheet instead of open water). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Water") bool bFrozen = false;
	/** Set for a lake of irregular shape, which comes as several bodies side by side; ShoreRadius is then half a side. */
	TSharedPtr<const FAVWaterSheet> Sheet;
	/** From GetPools: a marsh's water, drawn only near the camera. */
	bool bPool = false;
};

/** An alpine valley: its lake, and the stream that falls over its headwall into it. Plain struct: never reflected. */
struct AVCORE_API FAVValley
{
	struct FStreamPoint
	{
		FVector3d Position = FVector3d::ZeroVector; // frame-local metres, on the water, about half a metre apart
		FVector3f Across = FVector3f::UnitX();      // unit, level, to one side
		float Left = 0.0f, Right = 0.0f;            // m to the banks, against and along Across
		float Depth = 0.0f;                         // m in the middle
		bool bFalling = false;                      // the water falls from the point before to this one
		float Behind = 0.0f;                        // m back to the rock, where a fall lands
		float SkewLeft = 0.0f, SkewRight = 0.0f;    // m the water at the banks is ahead of the middle: sills run slanting
	};
	uint64 Id = 0;
	FVector3d Centre = FVector3d::UnitZ(); // unit direction of the lake's centre
	FVector3d Axis = FVector3d::UnitX();   // unit, up the valley
	double LakeRadius = 0.0;               // m
	double LakeSurface = 0.0;              // m from the body's centre
	double Reach = 0.0;                    // m, half the width of the whole landform
	double StreamHalfWidth = 0.0;          // m
	TArray<FStreamPoint> Stream;           // from the source down to the lake
};

/** Animal trails around one gathering place, and the places they lead to. Plain struct: never reflected. */
struct AVCORE_API FAVTrailGroup
{
	struct FTrail
	{
		TArray<FVector3d> Points; // frame-local metres on the mean radius (project onto the ground), about 3 m apart
		float Wear = 0.0f;        // 0..1 in the middle of the trail
	};
	TArray<FTrail> Trails;
	/** Unit directions. The hub is where water, open ground and shelter come together. */
	FVector3d Hub = FVector3d::UnitZ();
	TArray<FVector3d> Feeding, Bedding;
};

/** The ground and climate under one direction. */
USTRUCT(BlueprintType)
struct AVCORE_API FAVSurfacePoint
{
	GENERATED_BODY()

	/** Ground height, metres above the mean radius (= sea level on ocean worlds). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Surface") double Height = 0.0;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Surface") double SlopeDegrees = 0.0;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Surface") double TemperatureC = 0.0;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Surface") double Moisture = 0.0;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Surface") FName Biome;
	/** Near a biome edge: the neighbouring biome and its share (0..0.5). Vegetation mixes in its plants at that rate. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Surface") FName SecondBiome;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Surface") double SecondBiomeWeight = 0.0;
	/** Water surface height above the mean radius here, if any water covers this point. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Surface") bool bUnderwater = false;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Surface") double WaterSurfaceHeight = 0.0;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Surface") EAVWaterKind WaterKind = EAVWaterKind::Ocean;
	/** The lake here is frozen over: ice to walk on, not water. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Surface") bool bFrozenOver = false;
	/** Coral reef and kelp forest cover of the bed here, 0..1 (0 on land). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Surface") float ReefCover = 0.0f;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Surface") float KelpCover = 0.0f;
};

/**
 * One kind of sea or lake animal of a body (archetype data). The renderer of sea life (AVLife)
 * matches Species against its own library and ignores names it does not know.
 */
USTRUCT(BlueprintType)
struct AVCORE_API FAVSeaLifeEntry
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Life") FName Species;
	/** Groups per hectare of suitable water. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Life", meta = (ClampMin = "0")) float GroupsPerHectare = 1.0f;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Life", meta = (ClampMin = "1")) int32 GroupMin = 1;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Life", meta = (ClampMin = "1")) int32 GroupMax = 1;
	/** Water temperature band, C. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Life") float MinTempC = -5.0f;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Life") float MaxTempC = 40.0f;
	/** Depth of the water column it lives in. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Life", meta = (Units = "m")) float MinDepth = 2.0f;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Life", meta = (Units = "m")) float MaxDepth = 400.0f;
	/** 0 = anywhere, 1 = only on coral reefs / in kelp forests. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Life", meta = (ClampMin = "0", ClampMax = "1")) float ReefAffinity = 0.0f;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Life", meta = (ClampMin = "0", ClampMax = "1")) float KelpAffinity = 0.0f;
	/** Lives in lakes instead of the ocean. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Life") bool bLake = false;
};

/** What the sky of a body is like (archetype data; renderers map it onto their sky model). */
USTRUCT(BlueprintType)
struct AVCORE_API FAVAtmosphereInfo
{
	GENERATED_BODY()

	/** kg/m^3 at sea level; 0 = airless (black sky, no aerial perspective). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Atmosphere") double SeaLevelDensity = 1.225;
	/** Density e-folding height, metres (Earth ~8,500). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Atmosphere") double ScaleHeight = 8500.0;
	/** Overall sky colour bias (linear); white = Earth-like Rayleigh blue. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Atmosphere") FLinearColor SkyTint = FLinearColor::White;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Atmosphere") double CloudCoverage = 0.5;

	// --- Weather personality (archetype data; AVRender's clouds and weather read it) ---------

	/** Cloud layer base and thickness, metres above sea level / the bottom radius. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Atmosphere") double CloudBase = 1500.0;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Atmosphere") double CloudThickness = 8000.0;
	/** Cloud albedo colour (linear): white water clouds, tan ammonia, ochre dust-laden. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Atmosphere") FLinearColor CloudTint = FLinearColor::White;
	/** Scales rain and snow, 0 = it never precipitates. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Atmosphere") double Precipitation = 1.0;
	/** 0..1 how often convective storms (lightning) form where it is moist. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Atmosphere") double Storminess = 0.35;
	/** 0..1 how often dust storms form where it is dry. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Atmosphere") double DustStorms = 0.0;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Atmosphere") FLinearColor DustColor = FLinearColor(0.75f, 0.55f, 0.35f);
	/** Typical jet wind at cloud level, m/s (zonal bands follow the spin). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Atmosphere") double WindSpeed = 12.0;
	/**
	 * Gas giants: the cloud-band palette (linear), any order; empty = AV::GasGiant::DefaultPalette.
	 * Pure/AVGasGiantLook.h sorts it into zone and belt colours for the albedo map.
	 */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Atmosphere") TArray<FLinearColor> BandColors;
};

UINTERFACE(MinimalAPI, meta = (CannotImplementInterfaceInBlueprint))
class UAVPlanetSurface : public UInterface
{
	GENERATED_BODY()
};

class AVCORE_API IAVPlanetSurface
{
	GENERATED_BODY()

public:
	virtual FName GetBodyId() const = 0;

	/** False for surfaceless worlds (gas giants): no ocean, no ground scatter, islands only. */
	virtual bool HasSolidSurface() const = 0;

	virtual double GetMeanRadius() const = 0;

	/** Ocean surface radius in metres from the body centre; false when the body has no ocean. */
	virtual bool GetSeaLevelRadius(double& OutRadius) const = 0;

	/** The body's atmosphere; false when it has none worth drawing (airless or surfaceless edge cases). */
	virtual bool GetAtmosphere(FAVAtmosphereInfo& Out) const = 0;

	/** Ground, climate and water under a unit direction, as the voxel mesh at Lod sees it. */
	virtual FAVSurfacePoint QuerySurface(const FVector3d& UnitDirection, int32 Lod) const = 0;

	/**
	 * Lakes (never the ocean) whose shoreline circle comes within SearchRadius metres of
	 * FrameLocalPosition. Cost grows with (SearchRadius / lake cell size)^3: call from a worker
	 * and cache by FAVWaterBody::Id.
	 */
	virtual void GetLakes(const FVector3d& FrameLocalPosition, double SearchRadius, TArray<FAVWaterBody>& Out) const = 0;

	/**
	 * The still water between the hummocks of a marsh, as sheets (FAVWaterBody::Sheet). Too many and too small to be
	 * lakes: ask for those a walker can see. Some 80 ms for 900 m of marsh: call from a worker.
	 */
	virtual void GetPools(const FVector3d& FrameLocalPosition, double SearchRadius, TArray<FAVWaterBody>& Out) const {}

	/**
	 * Animal trails whose gathering place lies near FrameLocalPosition (at least those reaching within SearchRadius
	 * metres of it). The first call for an area simulates it, about 40 ms per half kilometre square: call from a worker.
	 */
	virtual void GetTrails(const FVector3d& FrameLocalPosition, double SearchRadius, TArray<FAVTrailGroup>& Out) const {}

	/**
	 * Alpine valleys whose lake lies within SearchRadius metres of FrameLocalPosition. The first call for a valley
	 * traces its stream (about 20 ms): call from a worker. Later ones are answered from memory.
	 */
	virtual void GetValleys(const FVector3d& FrameLocalPosition, double SearchRadius, TArray<FAVValley>& Out) const {}

	/** Every vegetation type of this body; FAVScatterInstance::Type indexes this array. */
	virtual TConstArrayView<FAVVegetationType> GetVegetationTypes() const = 0;

	/** The sea and lake animals of this body; empty where nothing swims. */
	virtual TConstArrayView<FAVSeaLifeEntry> GetSeaLife() const { return {}; }

	/**
	 * Vegetation inside the spherical quad spanned by four unit directions (counter-clockwise seen
	 * from outside, e.g. one voxel chunk's corners), placed on the ground the voxel mesh at Lod
	 * builds, keeping only types whose MaxLod >= Lod. Each instance belongs to exactly one quad of
	 * a tiling, so neighbouring chunks never duplicate. Appends to Out.
	 */
	virtual void ScatterVegetation(const FVector3d (&Corners)[4], int32 Lod, TArray<FAVScatterInstance>& Out) const = 0;

	/**
	 * A good place to start on foot: dry, gentle slope, mild climate, preferably among
	 * vegetation and near water. Deterministic per body. False when there is none (gas giants).
	 */
	virtual bool FindSpawnDirection(FVector3d& OutUnitDirection) const = 0;

	/**
	 * Worlds without a surface: a place to stand on a floating island near a direction (frame-local metres, on
	 * the ground). A few milliseconds: for arrivals, not for every frame. False where there is none.
	 */
	virtual bool FindIsland(const FVector3d& NearDirection, FVector3d& OutGround) const { return false; }
};

namespace AV::GasGiant
{
	/**
	 * Gas-giant layer and wind parameters from a body's atmosphere data, seeded by its id string, so
	 * every consumer (AVRender's weather, AVFlight's saucer instruments) sees the same jets and storms.
	 */
	inline Params MakeParams(const FAVAtmosphereInfo& Atmosphere, FName BodyId)
	{
		Params G;
		G.JetSpeed = Atmosphere.WindSpeed;
		G.CloudTop = Atmosphere.CloudBase + Atmosphere.CloudThickness;
		G.Convection = Atmosphere.Storminess < 0.0 ? 0.0 : (Atmosphere.Storminess > 1.0 ? 1.0 : Atmosphere.Storminess);
		G.Seed = Mix64(uint64_t(FCrc::StrCrc32(*BodyId.ToString())) ^ 0xC10D6ull);
		return G;
	}
}
