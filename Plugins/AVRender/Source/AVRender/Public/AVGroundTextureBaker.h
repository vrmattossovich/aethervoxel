// Copyright AetherVoxel. All rights reserved.
//
// UAVGroundTextureBaker — turns the generated ground surfaces (Pure/AVGroundTextures.h) into the
// two texture arrays M_AVTerrain samples. Called by Tools/Editor/av_setup_environment.py; does
// nothing outside the editor.

#pragma once

#include "CoreMinimal.h"
#include "Kismet/BlueprintFunctionLibrary.h"
#include "AVGroundTextureBaker.generated.h"

class UTexture2DArray;

UCLASS()
class AVRENDER_API UAVGroundTextureBaker : public UBlueprintFunctionLibrary
{
	GENERATED_BODY()

public:
	/** Changes whenever the generated surfaces do, so the setup script knows to bake again. */
	UFUNCTION(BlueprintPure, Category = "AetherVoxel|Editor")
	static int32 GetGroundTextureVersion();

	/**
	 * Bakes one slice per surface (id - 1: terrain materials 1-29, then the plants' bark) at Size x Size into
	 * <Folder>/TA_AVGround_ColourHeight and <Folder>/TA_AVGround_NormalRoughAo. The caller saves them.
	 * Returns four numbers per surface id (Ground::NumSurfaces ids): relief in metres and mean linear colour; empty on failure.
	 */
	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Editor")
	static TArray<float> BakeGroundTextures(const FString& Folder, int32 Size);
};
