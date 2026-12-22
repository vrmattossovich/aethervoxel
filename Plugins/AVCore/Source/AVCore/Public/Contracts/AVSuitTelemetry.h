// Copyright AetherVoxel. All rights reserved.
//
// IAVSuitTelemetry — the player's suit readouts (gravity, pressure, temperature, oxygen) for the
// HUD (AVUI) and for audio cues (AVAudio). AVPlayer's character implements it and registers it
// in UAVServiceRegistry while possessed. Pull-style: readers poll at their own rate.

#pragma once

#include "CoreMinimal.h"
#include "UObject/Interface.h"
#include "AVSuitTelemetry.generated.h"

USTRUCT(BlueprintType)
struct AVCORE_API FAVSuitReadout
{
	GENERATED_BODY()

	/** Local gravity in standard gees (9.80665 m/s^2). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Suit") float GravityG = 0.0f;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Suit") float PressureKPa = 0.0f;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Suit") float TemperatureC = 0.0f;
	/** Suit oxygen reserve, 0..1 of capacity. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Suit") float O2Fraction = 1.0f;
	/** Seconds of oxygen left at the current consumption rate. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Suit") float O2SecondsRemaining = 0.0f;
	/** Outside air can be breathed: the helmet is open and the reserve refills. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Suit") bool bBreathable = true;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Suit") bool bHelmetSealed = false;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Suit") bool bO2Warning = false;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Suit") bool bTemperatureWarning = false;
	/** The helmet is under water (PressureKPa then includes the water above). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Suit") bool bSubmerged = false;
	/** Helmet depth below the water surface, metres (0 when not submerged). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Suit") float DepthM = 0.0f;
	/** Depth the suit is rated for, metres. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Suit") float MaxDepthM = 0.0f;
	/** Deeper than 80% of the rating. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Suit") bool bDepthWarning = false;
};

UINTERFACE(MinimalAPI, meta = (CannotImplementInterfaceInBlueprint))
class UAVSuitTelemetry : public UInterface
{
	GENERATED_BODY()
};

class AVCORE_API IAVSuitTelemetry
{
	GENERATED_BODY()

public:
	virtual FAVSuitReadout GetSuitReadout() const = 0;
};
