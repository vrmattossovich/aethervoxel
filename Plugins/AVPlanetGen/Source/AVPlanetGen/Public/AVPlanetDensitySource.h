// Copyright AetherVoxel. All rights reserved.
//
// UAVPlanetDensitySource — IAVDensitySource for one body, backed by an immutable
// AV::PlanetGen::PlanetGenerator. Registered in UAVServiceRegistry under the body id at
// DefaultServicePriority, so it replaces the WS0 sphere stub (priority -100) automatically.
//
// Thread safety: the generator is immutable after construction and shared by TSharedRef, so
// AVVoxel worker threads may call Sample / SampleBlock concurrently. SampleBlock keeps its node
// caches on the calling thread's stack.

#pragma once

#include "CoreMinimal.h"
#include "UObject/Object.h"
#include "Contracts/AVDensitySource.h"
#include "Contracts/AVPlanetSurface.h"
#include "Contracts/AVPlanetDescription.h"
#include "Contracts/AVPointsOfInterest.h"
#include "PlanetGen/AVPGGenerator.h"
#include "PlanetGen/AVPGScatter.h"
#include "PlanetGen/AVPGPointsOfInterest.h"
#include "AVPlanetDensitySource.generated.h"

/** What the ground is like at a point (debug overlay, gameplay probes, UI). */
USTRUCT(BlueprintType)
struct AVPLANETGEN_API FAVPlanetSurfaceInfo
{
	GENERATED_BODY()

	/** Metres above the mean radius (sea level). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Planet") double Height = 0.0;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Planet") double SlopeDegrees = 0.0;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Planet") double TemperatureC = 0.0;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Planet") double Moisture = 0.0;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Planet") FName Biome;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Planet") bool bUnderwater = false;
};

class UAVPlanetArchetype;

/**
 * One planet as the rest of the game sees it: the voxel density (IAVDensitySource, hot path for
 * AVVoxel) and the descriptive surface (IAVPlanetSurface: water, vegetation, spawn) for AVRender
 * and gameplay, and the body-wide facts (IAVPlanetDescription: air, wind, radio, hazards) for
 * AVAudio, AVFlight, AVPlayer and AVUI, and the places worth finding (IAVPointsOfInterest: ruins,
 * landmarks) for maps and the HUD. All read the same immutable generator, so they always agree.
 */
UCLASS(BlueprintType)
class AVPLANETGEN_API UAVPlanetDensitySource final : public UObject, public IAVDensitySource, public IAVPlanetSurface, public IAVPlanetDescription, public IAVPointsOfInterest
{
	GENERATED_BODY()

public:
	/** Archetype asset (optional) supplies per-entry vegetation meshes. */
	void Initialize(FName InBodyId, TSharedRef<const AV::PlanetGen::PlanetGenerator> InGenerator, const UAVPlanetArchetype* Asset = nullptr);

	const AV::PlanetGen::PlanetGenerator& GetGenerator() const { return *Generator; }
	TSharedPtr<const AV::PlanetGen::PlanetGenerator> GetGeneratorShared() const { return Generator; }

	// IAVDensitySource
	virtual FName GetBodyId() const override { return BodyId; }
	virtual uint64 GetPlanetSeed() const override;
	virtual double GetMeanRadius() const override;
	virtual void GetRadiusBounds(double& OutMin, double& OutMax) const override;
	virtual FAVVoxelSample Sample(double X, double Y, double Z, int32 Lod) const override;
	virtual void SampleBlock(double OriginX, double OriginY, double OriginZ, double Spacing, int32 Dim, int32 Lod, TArrayView<FAVVoxelSample> Out) const override;
	virtual void SampleColumns(TArrayView<const FVector3d> UnitDirections, TArrayView<const double> Radii, int32 Lod, TArrayView<FAVVoxelSample> Out) const override;
	virtual bool ColumnBounds(TArrayView<const FVector3d> UnitDirections, int32 Lod, double& OutSolidBelow, double& OutTunnelBelow, double& OutAirAbove) const override;
	virtual bool NoTunnel(TArrayView<const FVector3d> UnitDirections, double R0, double R1, int32 Lod) const override;

	/** Ground under a frame-local position (metres, body frame), as the LOD 0 mesh sees it. */
	FAVPlanetSurfaceInfo QuerySurfaceAt(const AV::DVec3& FrameLocal) const;

	// IAVPlanetSurface (GetBodyId and GetMeanRadius are shared with IAVDensitySource)
	virtual bool HasSolidSurface() const override;
	virtual bool GetSeaLevelRadius(double& OutRadius) const override;
	virtual bool GetAtmosphere(FAVAtmosphereInfo& Out) const override;
	virtual FAVSurfacePoint QuerySurface(const FVector3d& UnitDirection, int32 Lod) const override;
	virtual void GetLakes(const FVector3d& FrameLocalPosition, double SearchRadius, TArray<FAVWaterBody>& Out) const override;
	virtual void GetPools(const FVector3d& FrameLocalPosition, double SearchRadius, TArray<FAVWaterBody>& Out) const override;
	virtual void GetTrails(const FVector3d& FrameLocalPosition, double SearchRadius, TArray<FAVTrailGroup>& Out) const override;
	virtual void GetValleys(const FVector3d& FrameLocalPosition, double SearchRadius, TArray<FAVValley>& Out) const override;
	virtual TConstArrayView<FAVVegetationType> GetVegetationTypes() const override { return VegetationTypes; }
	virtual TConstArrayView<FAVSeaLifeEntry> GetSeaLife() const override { return SeaLife; }
	virtual void ScatterVegetation(const FVector3d (&Corners)[4], int32 Lod, TArray<FAVScatterInstance>& Out) const override;
	virtual bool FindSpawnDirection(FVector3d& OutUnitDirection) const override;
	virtual bool FindIsland(const FVector3d& NearDirection, FVector3d& OutGround) const override;

	// IAVPlanetDescription
	virtual const FAVPlanetDescriptionInfo& GetPlanetDescription() const override { return Description; }

	// IAVPointsOfInterest
	virtual void GetPointsOfInterest(const FVector3d& FrameLocalPosition, double SearchRadius, bool bIncludeNatural, TArray<FAVPointOfInterest>& Out) const override;

private:
	void BuildDescription();

	FName BodyId;
	TSharedPtr<const AV::PlanetGen::PlanetGenerator> Generator;
	TUniquePtr<AV::PlanetGen::VegetationCatalog> Catalog;
	UPROPERTY() TArray<FAVVegetationType> VegetationTypes;
	UPROPERTY() TArray<FAVSeaLifeEntry> SeaLife;
	UPROPERTY() FAVPlanetDescriptionInfo Description;
	FVector3d SpawnDirection = FVector3d::UnitZ();
	mutable FCriticalSection ValleyLock;
	mutable TMap<uint64, FAVValley> ValleyCache; // with their streams
	bool bHasSpawn = false;
};
