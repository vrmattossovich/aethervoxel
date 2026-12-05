// Copyright AetherVoxel. All rights reserved.
//
// UAVRenderSettings — Project Settings > AetherVoxel > Render. Which assets the environment uses.
// Defaults point at what Tools/Editor/av_setup_environment.py creates under /Game/AVRender.

#pragma once

#include "CoreMinimal.h"
#include "Engine/DeveloperSettings.h"
#include "AVRenderSettings.generated.h"

class UMaterialInterface;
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

	/** Meshes per vegetation type name and per kind (bound by Tools/Editor/av_bind_vegetation.py). */
	UPROPERTY(Config, EditAnywhere, Category = "Vegetation")
	TSoftObjectPtr<UAVVegetationLibrary> VegetationLibrary = TSoftObjectPtr<UAVVegetationLibrary>(FSoftObjectPath(TEXT("/Game/AVRender/Vegetation/DA_AVVegetationLibrary.DA_AVVegetationLibrary")));

	/** With no mesh bound for a type, show engine primitives (cones for trees, spheres for shrubs and rocks). */
	UPROPERTY(Config, EditAnywhere, Category = "Vegetation")
	bool bUsePlaceholderMeshes = true;
};
