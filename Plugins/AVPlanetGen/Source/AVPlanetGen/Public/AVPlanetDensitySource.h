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
#include "PlanetGen/AVPGGenerator.h"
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

UCLASS(BlueprintType)
class AVPLANETGEN_API UAVPlanetDensitySource final : public UObject, public IAVDensitySource
{
	GENERATED_BODY()

public:
	void Initialize(FName InBodyId, TSharedRef<const AV::PlanetGen::PlanetGenerator> InGenerator);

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

	/** Ground under a frame-local position (metres, body frame), as the LOD 0 mesh sees it. */
	FAVPlanetSurfaceInfo QuerySurfaceAt(const AV::DVec3& FrameLocal) const;

private:
	FName BodyId;
	TSharedPtr<const AV::PlanetGen::PlanetGenerator> Generator;
};
