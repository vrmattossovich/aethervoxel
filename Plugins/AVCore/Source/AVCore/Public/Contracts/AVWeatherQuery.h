// Copyright AetherVoxel. All rights reserved.
//
// IAVWeatherQuery — the weather at a point: clouds, rain or snow, wind, dust, ground wetness and
// the time of day there. Provided by AVRender's weather subsystem (one per world, registered in
// UAVServiceRegistry); consumed by AVAudio (rain and wind beds, thunder), AVFlight (wind,
// turbulence, icing), AVPlayer (wet footsteps, visibility) and AVUI (forecast, local clock).
//
// Contract
//   * Game thread. Cheap: one bilinear lookup in the current weather map plus a little math.
//   * Deterministic per (body seed, universal time, position): two clients that agree on the
//     clock agree on the weather. Wetness and snow cover integrate over time at the camera only.
//   * Engine positions in, engine-axis vectors out (cm/s for wind), like IAVEnvironmentQuery.

#pragma once

#include "CoreMinimal.h"
#include "UObject/Interface.h"
#include "AVWeatherQuery.generated.h"

UENUM(BlueprintType)
enum class EAVPrecipitation : uint8
{
	None,
	Rain,
	Snow,
};

USTRUCT(BlueprintType)
struct AVCORE_API FAVWeatherSample
{
	GENERATED_BODY()

	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Weather") FName BodyId;
	/** Fraction of the sky covered by cloud overhead, 0..1. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Weather") float CloudCover = 0.0f;
	/** 0 = flat stratus, 1 = towering cumulonimbus. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Weather") float Convection = 0.0f;
	/** Precipitation intensity 0..1 (1 is about 30 mm/h of rain). 0 under cover (caves). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Weather") float Precipitation = 0.0f;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Weather") EAVPrecipitation PrecipitationType = EAVPrecipitation::None;
	/** Airborne dust/sand 0..1 (dust storms on dry worlds). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Weather") float Dust = 0.0f;
	/** Mean wind at the surface, engine axes, cm/s (tangent to the ground). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Weather") FVector Wind = FVector::ZeroVector;
	/** Gust strength 0..1 on top of the mean wind (turbulence for flight, sway for foliage). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Weather") float Gustiness = 0.0f;
	/** Horizontal visibility, metres. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Weather") float VisibilityM = 50000.0f;
	/** Thunderstorm activity 0..1 (lightning rate scales with it). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Weather") float Storm = 0.0f;
	/** Ground wetness 0..1 and snow cover 0..1 at the camera (integrated over time). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Weather") float GroundWetness = 0.0f;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Weather") float SnowCover = 0.0f;
	/** Star elevation above the local horizon, degrees, and local solar time, hours 0..24. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Weather") float SunElevationDeg = 0.0f;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Weather") float LocalSolarHours = 12.0f;
	/** Gas giants: the cloud layer at the query point (AV::GasGiant::LayerName); None on solid worlds. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Weather") FName GasLayer;
	/** Lightning strikes per minute within ~15 km (gas-giant water clouds). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Weather") float LightningPerMinute = 0.0f;
};

UINTERFACE(MinimalAPI, meta = (CannotImplementInterfaceInBlueprint))
class UAVWeatherQuery : public UInterface
{
	GENERATED_BODY()
};

class AVCORE_API IAVWeatherQuery
{
	GENERATED_BODY()

public:
	virtual FAVWeatherSample QueryWeather(const FVector& EnginePosition) const = 0;
};
