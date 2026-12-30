// Copyright AetherVoxel. All rights reserved.
//
// UAVRenderSettings — Project Settings > AetherVoxel > Render. Which assets the environment uses.
// Defaults point at what Tools/Editor/av_setup_environment.py creates under /Game/AVRender.

#pragma once

#include "CoreMinimal.h"
#include "Engine/DeveloperSettings.h"
#include "AVRenderSettings.generated.h"

class UMaterialInterface;
class UMaterialParameterCollection;
class UStaticMesh;
class UAVVegetationLibrary;

UCLASS(Config = Game, DefaultConfig, meta = (DisplayName = "AetherVoxel Render"))
class AVRENDER_API UAVRenderSettings : public UDeveloperSettings
{
	GENERATED_BODY()

public:
	virtual FName GetCategoryName() const override { return TEXT("AetherVoxel"); }

	/** Open water (Single Layer Water shading). Used for the ocean and unfrozen lakes. */
	UPROPERTY(Config, EditAnywhere, Category = "Water")
	TSoftObjectPtr<UMaterialInterface> WaterMaterial = TSoftObjectPtr<UMaterialInterface>(FSoftObjectPath(TEXT("/Game/AVRender/Materials/M_AVWater.M_AVWater")));

	/** Frozen lakes. */
	UPROPERTY(Config, EditAnywhere, Category = "Water")
	TSoftObjectPtr<UMaterialInterface> IceMaterial = TSoftObjectPtr<UMaterialInterface>(FSoftObjectPath(TEXT("/Game/AVRender/Materials/M_AVIce.M_AVIce")));

	/** Underwater view: post-process (absorption, Snell's window, caustics, light shafts, wet visor). */
	UPROPERTY(Config, EditAnywhere, Category = "Water")
	TSoftObjectPtr<UMaterialInterface> UnderwaterMaterial = TSoftObjectPtr<UMaterialInterface>(FSoftObjectPath(TEXT("/Game/AVRender/Materials/M_AVUnderwater.M_AVUnderwater")));

	/** Splash droplets: camera-facing quads streamed in one procedural mesh (UV 0..1 per quad, vertex alpha = fade). */
	UPROPERTY(Config, EditAnywhere, Category = "Water")
	TSoftObjectPtr<UMaterialInterface> SprayMaterial = TSoftObjectPtr<UMaterialInterface>(FSoftObjectPath(TEXT("/Game/AVRender/Materials/M_AVSpray.M_AVSpray")));

	/** Unused since the spray became streamed quads; kept so existing config still loads. */
	UPROPERTY(Config, EditAnywhere, Category = "Water")
	TSoftObjectPtr<UStaticMesh> SprayMesh = TSoftObjectPtr<UStaticMesh>(FSoftObjectPath(TEXT("/Engine/BasicShapes/Sphere.Sphere")));

	/** Meshes per vegetation type name and per kind (bound by Tools/Editor/av_bind_vegetation.py). */
	UPROPERTY(Config, EditAnywhere, Category = "Vegetation")
	TSoftObjectPtr<UAVVegetationLibrary> VegetationLibrary = TSoftObjectPtr<UAVVegetationLibrary>(FSoftObjectPath(TEXT("/Game/AVRender/Vegetation/DA_AVVegetationLibrary.DA_AVVegetationLibrary")));

	/**
	 * Optional machine-local library for licensed third-party packs (Fab/Marketplace) kept under the
	 * gitignored Content/ThirdParty/ folder (Tools/Editor/av_bind_vegetation.py --local writes it).
	 * Its bindings win over VegetationLibrary; when the asset is absent (CI, public clones) the
	 * shared library and placeholders are used unchanged.
	 */
	UPROPERTY(Config, EditAnywhere, Category = "Vegetation")
	TSoftObjectPtr<UAVVegetationLibrary> LocalVegetationLibrary = TSoftObjectPtr<UAVVegetationLibrary>(FSoftObjectPath(TEXT("/Game/ThirdParty/AVLocal/DA_AVVegetationLibrary_Local.DA_AVVegetationLibrary_Local")));

	/**
	 * This game copy's own version of LocalVegetationLibrary, in its gitignored Content/AVLocal/ folder. Several copies
	 * on one machine share Content/ThirdParty through a link, but not always the same code: bindings made for one
	 * must not change the others. The script starts it from the shared library, which it never writes again.
	 */
	UPROPERTY(Config, EditAnywhere, Category = "Vegetation")
	TSoftObjectPtr<UAVVegetationLibrary> OwnVegetationLibrary = TSoftObjectPtr<UAVVegetationLibrary>(FSoftObjectPath(TEXT("/Game/AVLocal/DA_AVVegetationLibrary_Local.DA_AVVegetationLibrary_Local")));

	/** The machine-local library to use: this copy's own when it has one, else the shared one. Null when neither exists. */
	TSoftObjectPtr<UAVVegetationLibrary> FindLocalVegetationLibrary() const;

	/** With no mesh bound for a type, show engine primitives (cones for trees, spheres for shrubs and rocks). */
	UPROPERTY(Config, EditAnywhere, Category = "Vegetation")
	bool bUsePlaceholderMeshes = true;

	// --- Sky and weather (Tools/Editor/av_setup_sky.py builds these) ---------------------------

	/** Shared sky/weather parameters (planet centre, cloud layer, wind, wetness, stars, lightning). */
	UPROPERTY(Config, EditAnywhere, Category = "Sky")
	TSoftObjectPtr<UMaterialParameterCollection> SkyParameters = TSoftObjectPtr<UMaterialParameterCollection>(FSoftObjectPath(TEXT("/Game/AVRender/Materials/MPC_AVSky.MPC_AVSky")));

	/** Volumetric cloud material (Volume domain) that reads the weather atlas on a sphere. */
	UPROPERTY(Config, EditAnywhere, Category = "Sky")
	TSoftObjectPtr<UMaterialInterface> CloudMaterial = TSoftObjectPtr<UMaterialInterface>(FSoftObjectPath(TEXT("/Game/AVRender/Materials/M_AVClouds.M_AVClouds")));

	/** Star field: after-tonemapping post-process material on sky pixels (fixed in the System frame). */
	UPROPERTY(Config, EditAnywhere, Category = "Sky")
	TSoftObjectPtr<UMaterialInterface> StarMaterial = TSoftObjectPtr<UMaterialInterface>(FSoftObjectPath(TEXT("/Game/AVRender/Materials/M_AVStars.M_AVStars")));

	/** Rain, snow and blowing dust on camera-centred cylinders. */
	UPROPERTY(Config, EditAnywhere, Category = "Weather")
	TSoftObjectPtr<UMaterialInterface> PrecipitationMaterial = TSoftObjectPtr<UMaterialInterface>(FSoftObjectPath(TEXT("/Game/AVRender/Materials/M_AVPrecipitation.M_AVPrecipitation")));

	/** Snow the wind carries over the ground (UAVBlowingSnowSubsystem). */
	UPROPERTY(Config, EditAnywhere, Category = "Weather")
	TSoftObjectPtr<UMaterialInterface> BlowingSnowMaterial = TSoftObjectPtr<UMaterialInterface>(FSoftObjectPath(TEXT("/Game/AVRender/Materials/M_AVBlowingSnow.M_AVBlowingSnow")));

	/** The running water of rivers and mountain streams (Single Layer Water). */
	UPROPERTY(Config, EditAnywhere, Category = "Water")
	TSoftObjectPtr<UMaterialInterface> RiverMaterial = TSoftObjectPtr<UMaterialInterface>(FSoftObjectPath(TEXT("/Game/AVRender/Materials/M_AVRiver.M_AVRiver")));

	/** Falling water (UAVValleySubsystem). */
	UPROPERTY(Config, EditAnywhere, Category = "Water")
	TSoftObjectPtr<UMaterialInterface> WaterfallMaterial = TSoftObjectPtr<UMaterialInterface>(FSoftObjectPath(TEXT("/Game/AVRender/Materials/M_AVWaterfall.M_AVWaterfall")));

	/** Mist over the lakes of mountain valleys and spray at the feet of falls (unlit, ray-marched boxes). */
	UPROPERTY(Config, EditAnywhere, Category = "Water")
	TSoftObjectPtr<UMaterialInterface> ValleyMistMaterial = TSoftObjectPtr<UMaterialInterface>(FSoftObjectPath(TEXT("/Game/AVRender/Materials/M_AVValleyMist.M_AVValleyMist")));
	UPROPERTY(Config, EditAnywhere, Category = "Water")
	TSoftObjectPtr<UMaterialInterface> FallSprayMaterial = TSoftObjectPtr<UMaterialInterface>(FSoftObjectPath(TEXT("/Game/AVRender/Materials/M_AVFallSpray.M_AVFallSpray")));

	/** Falling water from close by, clumps on soft cards (AV.Valley.FallNear). */
	UPROPERTY(Config, EditAnywhere, Category = "Water")
	TSoftObjectPtr<UMaterialInterface> FallDropsMaterial = TSoftObjectPtr<UMaterialInterface>(FSoftObjectPath(TEXT("/Game/AVRender/Materials/M_AVFallDrops.M_AVFallDrops")));

	/** Meteor streaks during showers (additive, unlit; vertex colour = hue and brightness). */
	UPROPERTY(Config, EditAnywhere, Category = "Hazards")
	TSoftObjectPtr<UMaterialInterface> MeteorMaterial = TSoftObjectPtr<UMaterialInterface>(FSoftObjectPath(TEXT("/Game/AVRender/Materials/M_AVMeteor.M_AVMeteor")));

	/** Eruption columns, cryovolcanic plumes and haboob dust walls (lit translucent, billowing; vertex
	 *  colour = albedo and density, UV1 = height fraction and lava glow). */
	UPROPERTY(Config, EditAnywhere, Category = "Hazards")
	TSoftObjectPtr<UMaterialInterface> HazardVolumeMaterial = TSoftObjectPtr<UMaterialInterface>(FSoftObjectPath(TEXT("/Game/AVRender/Materials/M_AVHazardVolume.M_AVHazardVolume")));

	/** Bodies that can light the night (moonlight, or planetshine seen from a moon). The brightest one wins. */
	UPROPERTY(Config, EditAnywhere, Category = "Sky")
	TArray<FName> NightLightBodies = {TEXT("Moon"), TEXT("HomePlanet"), TEXT("CloudGiant")};
};
