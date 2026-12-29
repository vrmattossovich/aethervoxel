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

/** Feature macro: IAVDensitySource::SampleColumns exists (lets AVVoxel build before and after it lands). */
#define AV_DENSITY_SAMPLE_COLUMNS 1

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

	/**
	 * Fill radial columns: Out[R * NumDirs + D] = f(UnitDirections[D], Radii[R], Lod).
	 * Matches how AVVoxel lays out cube-sphere chunks (directions x radii), so a generator can
	 * evaluate the ground once per column.
	 *
	 * Contract: f is a pure function of (direction, radius, lod). A one-element call returns the
	 * same bits as that (direction, radius) inside any larger call, so neighbouring chunks agree on
	 * seams. It need not be bit-equal to Sample(direction * radius), only close (sub-millimetre);
	 * callers that need seam agreement route every read through this function. Directions are
	 * used as given (not renormalised). The default implementation evaluates Sample(dir * r).
	 * Lod -1 asks for LOD 0 without features that need costly preparation and show only near by (animal trails).
	 */
	virtual void SampleColumns(TArrayView<const FVector3d> UnitDirections, TArrayView<const double> Radii, int32 Lod, TArrayView<FAVVoxelSample> Out) const
	{
		const int32 NumDirs = UnitDirections.Num();
		check(Out.Num() >= NumDirs * Radii.Num());
		for (int32 R = 0; R < Radii.Num(); ++R)
		{
			for (int32 D = 0; D < NumDirs; ++D)
			{
				const FVector3d P = UnitDirections[D] * Radii[R];
				Out[R * NumDirs + D] = Sample(P.X, P.Y, P.Z, Lod);
			}
		}
	}

	/**
	 * Radii between which the surface of a set of columns lies: SampleColumns is solid at or below OutSolidBelow and air
	 * at or above OutAirAbove, in every given direction; at or below OutTunnelBelow it is solid where NoTunnel says so.
	 * Lets AVVoxel skip the many chunks that hold no surface at all. False = the source can't tell (the default).
	 */
	virtual bool ColumnBounds(TArrayView<const FVector3d> UnitDirections, int32 Lod, double& OutSolidBelow, double& OutTunnelBelow, double& OutAirAbove) const { return false; }

	/** True when no tunnel comes near these columns between the radii R0 and R1 (metres). */
	virtual bool NoTunnel(TArrayView<const FVector3d> UnitDirections, double R0, double R1, int32 Lod) const { return false; }
};
