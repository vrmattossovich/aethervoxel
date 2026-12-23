// Copyright AetherVoxel. All rights reserved.
//
// IAVWaterQuery — open water at a point: is there water, how deep below its moving surface, how
// the surface tilts and rises, how dense it is. Provided by AVRender's UAVWaterSubsystem (the
// same ocean, lakes and waves it draws, from Pure/AVWater.h); consumed by AVPlayer (buoyancy,
// swimming, suit depth), AVAudio (underwater listening) and anything that floats or splashes.
// One per world, registered in UAVServiceRegistry. Game thread only.
//
// Disturbances: anything may push the surface (a paddle, an anchor, a landing pontoon); the
// provider turns them into ripples, foam and, above SplashSpeed, a splash with spray and a
// FAVWaterSplashEvent. Pawns crossing the surface are picked up automatically.

#pragma once

#include "CoreMinimal.h"
#include "UObject/Interface.h"
#include "Contracts/AVPlanetSurface.h"
#include "AVWaterQuery.generated.h"

/** Water at one point. Engine axes for vectors; metres, m/s, kg/m^3 for values. */
USTRUCT(BlueprintType)
struct AVCORE_API FAVWaterSample
{
	GENERATED_BODY()

	/** The column at this point holds open water (ocean or unfrozen lake), whatever the height. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Water") bool bHasWater = false;

	/** Depth below the instantaneous (wavy) surface, metres; negative = above the water. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Water") double Depth = -1.0e9;

	/** Depth below the mean (calm) surface, metres. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Water") double MeanDepth = -1.0e9;

	/** Water depth of the column from the mean surface down to the bed, metres. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Water") double ColumnDepth = 0.0;

	/** Outward normal of the calm surface (unit, engine axes). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Water") FVector Up = FVector::UpVector;

	/** Normal of the wavy surface right above/below the point (unit, engine axes). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Water") FVector SurfaceNormal = FVector::UpVector;

	/** Engine position of the wavy surface on the vertical through the point. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Water") FVector SurfacePosition = FVector::ZeroVector;

	/** How fast the surface is rising here, m/s (waves). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Water") double SurfaceVerticalSpeed = 0.0;
	/** The water's vertical acceleration at the surface here (m/s^2): carries a floating body with the swell. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Water") double SurfaceVerticalAccel = 0.0;

	/** kg/m^3 (sea water 1025, fresh 1000). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Water") double Density = 1025.0;

	/** Current sea state (wave amplitude scale, 1 = moderate sea). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Water") double Chop = 0.0;

	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Water") EAVWaterKind Kind = EAVWaterKind::Ocean;

	bool IsSubmerged() const { return bHasWater && Depth > 0.0; }
};

/** The interactive surface around a point (diagnostics and tests). Negative values: unknown. */
struct FAVWaterSurfaceStats
{
	float MaxFoam = -1.0f;      // 0..1
	float FoamCover = -1.0f;    // share of the area with foam above 0.1 (0..1)
	float MaxSlope = -1.0f;     // steepest ripple slope (rise over run)
	float MaxHeight = -1.0f;    // largest ripple height, metres
};


UINTERFACE(MinimalAPI, meta = (CannotImplementInterfaceInBlueprint))
class UAVWaterQuery : public UInterface
{
	GENERATED_BODY()
};

class AVCORE_API IAVWaterQuery
{
	GENERATED_BODY()

public:
	/** Water at an engine position. Cheap enough for a few calls per actor per frame. */
	virtual FAVWaterSample QueryWater(const FVector& EnginePosition) const = 0;

	/**
	 * Disturb the surface near EnginePosition: RadiusM wide, pushed down by DisplacementM, with
	 * FoamAmount (0..1) of white water. VelocityCmS is the disturber's velocity (spray carry).
	 * A splash (droplets and FAVWaterSplashEvent) is made when SplashSpeedMs > 0.4.
	 */
	virtual void DisturbWater(const FVector& EnginePosition, float RadiusM, float DisplacementM, float FoamAmount,
		const FVector& VelocityCmS, float SplashSpeedMs) = 0;

	/** Foam and ripples within RadiusM of EnginePosition (for tests: is there a wake to look at?). */
	virtual FAVWaterSurfaceStats SampleSurfaceStats(const FVector& EnginePosition, float RadiusM) const
	{
		return FAVWaterSurfaceStats();
	}
};
