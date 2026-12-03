// Copyright AetherVoxel. All rights reserved.
//
// IAVDensitySource — provided by AVPlanetGen (one per body), consumed by AVVoxel.
//
// Contract
//   * Pure: the same (seed, position, lod) always returns the same sample.
//   * Thread-safe: called concurrently from voxel worker threads. Implementations hold only
//     immutable data after construction.
//   * Positions are FrameLocal metres (never engine cm), so rebasing never changes terrain.

#pragma once

#include "CoreMinimal.h"
#include "UObject/Interface.h"
#include "AVCoreTypes.h"
#include "AVDensitySource.generated.h"

UINTERFACE(MinimalAPI, meta = (CannotImplementInterfaceInBlueprint))
class UAVDensitySource : public UInterface
{
	GENERATED_BODY()
};

class AVCORE_API IAVDensitySource
{
	GENERATED_BODY()

public:
	virtual FName GetBodyId() const = 0;
	virtual uint64 GetPlanetSeed() const = 0;

	/** Mean surface radius in metres (for the heightfield shell and LOD bounds). */
	virtual double GetMeanRadius() const = 0;

	/** Bounds of the surface, metres from the centre: nothing solid above Max, nothing empty below Min. */
	virtual void GetRadiusBounds(double& OutMin, double& OutMax) const = 0;

	virtual FAVVoxelSample Sample(double X, double Y, double Z, int32 Lod) const = 0;

	/**
	 * Fill a dense block of samples: Out[x + y*Dim + z*Dim*Dim] = Sample(Origin + (x,y,z)*Spacing).
	 * The default loops over Sample(); generators override it for SIMD or GPU batches.
	 */
	virtual void SampleBlock(double OriginX, double OriginY, double OriginZ, double Spacing, int32 Dim, int32 Lod, TArrayView<FAVVoxelSample> Out) const
	{
		check(Out.Num() >= Dim * Dim * Dim);
		int32 Index = 0;
		for (int32 Z = 0; Z < Dim; ++Z)
		{
			for (int32 Y = 0; Y < Dim; ++Y)
			{
				for (int32 X = 0; X < Dim; ++X)
				{
					Out[Index++] = Sample(OriginX + X * Spacing, OriginY + Y * Spacing, OriginZ + Z * Spacing, Lod);
				}
			}
		}
	}
};
