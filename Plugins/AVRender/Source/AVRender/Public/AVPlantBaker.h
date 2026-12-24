// Copyright AetherVoxel. All rights reserved.
//
// UAVPlantBaker — turns the generated plants and rocks (Pure/AVPlantMesh.h) into Nanite static
// meshes. Called by Tools/Editor/av_setup_plants.py, one mesh at a time so the script can save each
// and pick up where it stopped. Baking does nothing outside the editor.
//
// Mesh data (M_AVPlantWood, M_AVPlantLeaf, M_AVPlantStone):
//   colour  sqrt(tint / 2), occlusion in alpha (8 bits of linear colour would band in dark leaves)
//   UV0     Vertex::U, V       UV1  flex and plant height (Plants::PackSway), surface (wood and stone) or glow (leaves)
//   UV2     local X, Y (m)     UV3  local Z (m), wrap     (Nanite keeps four UV sets, so no more)

#pragma once

#include "CoreMinimal.h"
#include "Kismet/BlueprintFunctionLibrary.h"
#include "AVPlantBaker.generated.h"

class UMaterialInterface;
class UStaticMesh;

UCLASS()
class AVRENDER_API UAVPlantBaker : public UBlueprintFunctionLibrary
{
	GENERATED_BODY()

public:
	/** Changes whenever the generated meshes do, so the setup script knows to bake again. */
	UFUNCTION(BlueprintPure, Category = "AetherVoxel|Editor")
	static int32 GetPlantVersion();

	/** Metres per texture tile of every baked surface, by id (the plant materials need it). */
	UFUNCTION(BlueprintPure, Category = "AetherVoxel|Editor")
	static TArray<float> GetSurfaceTileMetres();

	/** Species names, as the planet archetypes write them. */
	UFUNCTION(BlueprintPure, Category = "AetherVoxel|Editor")
	static TArray<FString> GetPlantNames();

	/** How many different shapes a species has; 0 for an unknown name. */
	UFUNCTION(BlueprintPure, Category = "AetherVoxel|Editor")
	static int32 GetPlantForms(const FString& Species);

	/** SM_AVPlant_<letters and digits of the name>_<form, two digits>. */
	UFUNCTION(BlueprintPure, Category = "AetherVoxel|Editor")
	static FString GetPlantAssetName(const FString& Species, int32 Form);

	/**
	 * Builds one shape as <Folder>/<asset name>. The caller saves it. Null on failure or outside the
	 * editor. Stones and crystals get Stone, a material without wind, so their shadows stay cached.
	 */
	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Editor")
	static UStaticMesh* BakePlant(const FString& Folder, const FString& Species, int32 Form, UMaterialInterface* Wood, UMaterialInterface* Leaf, UMaterialInterface* Stone);
};
