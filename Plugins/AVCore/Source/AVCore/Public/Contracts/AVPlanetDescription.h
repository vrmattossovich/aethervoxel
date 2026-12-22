// Copyright AetherVoxel. All rights reserved.
//
// IAVPlanetDescription — what a body IS, as data: identity, physical atmosphere, wind, radio
// conditions, hazards, resources and activities. Provided by AVPlanetGen (one per body, keyed by
// body id in UAVServiceRegistry, from the archetype); consumed by
//   * AVAudio  — speed of sound (Doppler), air density (attenuation, muffling, silence on airless
//                worlds), wind bed level, radio reception and static for the 432 Hz radio
//   * AVFlight — atmosphere physics and turbulence (lift and drag come from IAVEnvironmentQuery
//                per frame; this gives the body-wide constants and the scale of gusts)
//   * AVPlayer — breathable air, hazards (suit warnings)
//   * AVUI     — the planet card in the map and navigation UI
//   * AVRender — the hazard subsystem runs the climate eras and disasters from HazardProfile
//   * AVCore   — frame sources build their AV::BodyEnvironmentModel from it (MakeEnvironmentModel)
//
// What it deliberately does not repeat (no duplicated sources of truth):
//   * Ground, water, vegetation, sky tint and clouds  -> IAVPlanetSurface (GetAtmosphere, QuerySurface...)
//   * Gravity, air density, pressure, wind at a point -> IAVEnvironmentQuery (per-frame, per-position)
//   * Terrain material ids and names                  -> Pure/AVTerrainMaterials.h
//
// Contract
//   * Immutable for the body's lifetime: fill it once, cache it. Thread-safe.
//   * SI units throughout (m, s, kg, Pa, K), like the rest of AVCore.

#pragma once

#include "CoreMinimal.h"
#include "UObject/Interface.h"
#include "Pure/AVEnvironmentModel.h"
#include "Pure/AVHazards.h"
#include "AVPlanetDescription.generated.h"

/** The air itself (the sky's look lives in FAVAtmosphereInfo on IAVPlanetSurface). */
USTRUCT(BlueprintType)
struct AVCORE_API FAVAtmospherePhysics
{
	GENERATED_BODY()

	/** kg/m^3 at sea level; 0 = airless (no sound carries, no lift, no drag). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Planet") double SeaLevelDensity = 0.0;
	/** Density e-folding height, m. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Planet") double ScaleHeight = 8500.0;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Planet") double SeaLevelPressure = 0.0;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Planet") double SeaLevelTemperatureK = 288.15;
	/** Ratio of specific heats (1.4 for N2/O2, ~1.3 for CO2-rich air). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Planet") double HeatCapacityRatio = 1.4;
	/** sqrt(gamma * P / rho) at sea level, m/s; 0 when airless. Audio's Doppler reference. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Planet") double SpeedOfSound = 0.0;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Planet") bool bBreathable = false;
	/** Display text, e.g. "N2/O2", "CO2/N2". */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Planet") FString Composition;
};

/** Body-wide wind character. Local wind vectors come from IAVEnvironmentQuery. */
USTRUCT(BlueprintType)
struct AVCORE_API FAVWindProfile
{
	GENERATED_BODY()

	/** Typical surface wind, m/s. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Planet") double MeanSurfaceSpeed = 0.0;
	/** 0..1, scales gust strength and frequency for flight and the audio wind bed. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Planet") double Turbulence = 0.0;
};

/** How broadcast channels reach a receiver on this body (feeds the radio DSP chain). */
USTRUCT(BlueprintType)
struct AVCORE_API FAVRadioConditions
{
	GENERATED_BODY()

	/** 0..1 signal quality at the surface in the open (1 = clean). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Planet") double Reception = 1.0;
	/** 0..1 static / interference level mixed under the programme. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Planet") double Interference = 0.0;
};

USTRUCT(BlueprintType)
struct AVCORE_API FAVResourceInfo
{
	GENERATED_BODY()

	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Planet") FName Name;
	/** Biome it forms in (None = any). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Planet") FName HostBiome;
	/** Depth band below the ground, m. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Planet") double MinDepth = 0.0;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Planet") double MaxDepth = 0.0;
	/** Relative richness 0..1. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Planet") double Abundance = 0.0;
};

/** Everything a body is, in one immutable block. */
USTRUCT(BlueprintType)
struct AVCORE_API FAVPlanetDescriptionInfo
{
	GENERATED_BODY()

	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Planet") FName BodyId;
	/** Archetype display name, e.g. "Temperate Home". */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Planet") FString DisplayName;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Planet") FString Description;
	/** Generation seed (stable id for saves and debugging; also IAVDensitySource::GetPlanetSeed). */
	uint64 Seed = 0;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Planet") double MeanRadius = 0.0;
	/** m/s^2 at the mean radius. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Planet") double SurfaceGravity = 0.0;
	/** False for gas giants (islands only). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Planet") bool bSolidSurface = true;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Planet") bool bHasOcean = false;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Planet") FAVAtmospherePhysics Atmosphere;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Planet") FAVWindProfile Wind;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Planet") FAVRadioConditions Radio;
	/** Biome names, in archetype order. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Planet") TArray<FName> Biomes;
	/** e.g. "Vacuum", "Radiation", "Sandstorms". Gameplay maps names to effects. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Planet") TArray<FName> Hazards;
	/** e.g. "Caving", "Gliding", "Fishing". */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Planet") TArray<FName> Activities;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Planet") TArray<FAVResourceInfo> Resources;
	/** Climate class shown on the planet card ("Barren", "Arid", "Volcanic", ...); empty = calm world. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Planet") FString ClimateClass;
	/**
	 * Climate eras and natural disasters (AVCore Pure/AVHazards.h): cycle, hazard list, air column
	 * and eruption vents. Null or Empty() for calm worlds. Immutable and shared, safe on any thread.
	 */
	TSharedPtr<const AV::Hazard::BodyProfile, ESPMode::ThreadSafe> HazardProfile;
};

namespace AV
{
	/** The analytic environment a frame source should use for a described body. */
	inline BodyEnvironmentModel MakeEnvironmentModel(const FAVPlanetDescriptionInfo& D)
	{
		BodyEnvironmentModel E;
		E.Radius = D.MeanRadius;
		E.SurfaceGravity = D.SurfaceGravity;
		E.SeaLevelDensity = D.Atmosphere.SeaLevelDensity;
		E.ScaleHeight = D.Atmosphere.ScaleHeight;
		E.SeaLevelPressure = D.Atmosphere.SeaLevelPressure;
		E.SeaLevelTemperature = D.Atmosphere.SeaLevelTemperatureK;
		E.HeatCapacityRatio = D.Atmosphere.HeatCapacityRatio;
		E.bDeepAtmosphere = !D.bSolidSurface && D.Atmosphere.SeaLevelDensity > 0.0; // gas giant: air all the way down
		return E;
	}

	/** Speed of sound for an ideal gas, m/s (0 when there is no air). */
	inline double SpeedOfSound(double HeatCapacityRatio, double Pressure, double Density)
	{
		return (Density > 0.0 && Pressure > 0.0) ? std::sqrt(HeatCapacityRatio * Pressure / Density) : 0.0;
	}
} // namespace AV

UINTERFACE(MinimalAPI, meta = (CannotImplementInterfaceInBlueprint))
class UAVPlanetDescription : public UInterface
{
	GENERATED_BODY()
};

class AVCORE_API IAVPlanetDescription
{
	GENERATED_BODY()

public:
	/** The body's description. Immutable: callers may cache the reference for the body's lifetime. */
	virtual const FAVPlanetDescriptionInfo& GetPlanetDescription() const = 0;
};
