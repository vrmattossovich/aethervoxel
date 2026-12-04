// Copyright AetherVoxel. All rights reserved.
//
// Project Settings > AetherVoxel > Planet Generation. Binds body ids (the frame ids AVCore and
// AVOrbital use) to a world: archetype asset + seed + overrides. Until archetype assets exist,
// a binding falls back to a built-in preset, so the home planet and moon of the WS0 test system
// get real terrain out of the box.

#pragma once

#include "CoreMinimal.h"
#include "Engine/DeveloperSettings.h"
#include "AVPlanetArchetype.h"
#include "AVPlanetGenSettings.generated.h"

USTRUCT(BlueprintType)
struct AVPLANETGEN_API FAVPlanetBinding
{
	GENERATED_BODY()

	/** Frame id of the body (e.g. HomePlanet, Moon). */
	UPROPERTY(EditAnywhere, Config, Category = "Planet") FName BodyId;

	/** The world's archetype. Empty = use FallbackPreset. */
	UPROPERTY(EditAnywhere, Config, Category = "Planet") TSoftObjectPtr<UAVPlanetArchetype> Archetype;

	UPROPERTY(EditAnywhere, Config, Category = "Planet") EAVPlanetPreset FallbackPreset = EAVPlanetPreset::TemperateHome;

	/** Same seed + same archetype = same planet, on every machine. */
	UPROPERTY(EditAnywhere, Config, Category = "Planet") int64 Seed = 0;

	/** Metres; 0 = the archetype's default radius. Must match the body's frame radius. */
	UPROPERTY(EditAnywhere, Config, Category = "Planet", meta = (Units = "m")) double RadiusOverride = 0.0;
};

UCLASS(Config = Game, DefaultConfig, meta = (DisplayName = "Planet Generation"))
class AVPLANETGEN_API UAVPlanetGenSettings final : public UDeveloperSettings
{
	GENERATED_BODY()

public:
	UAVPlanetGenSettings();

	virtual FName GetCategoryName() const override { return TEXT("AetherVoxel"); }

	UPROPERTY(EditAnywhere, Config, Category = "Planets")
	TArray<FAVPlanetBinding> Planets;
};
