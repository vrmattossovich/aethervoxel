// Copyright AetherVoxel. All rights reserved.
//
// UAVGroundTextureBaker — turns the generated ground surfaces (Pure/AVGroundTextures.h), and any
// scanned ones the machine has (Pure/AVGroundScan.h), into the two texture arrays M_AVTerrain samples. Called by Tools/Editor/av_setup_environment.py; does
// nothing outside the editor.

#pragma once

#include "CoreMinimal.h"
#include "Kismet/BlueprintFunctionLibrary.h"
#include "AVGroundTextureBaker.generated.h"

class UTexture2D;
class UTexture2DArray;

/**
 * A scanned surface from a local pack that takes the place of a generated one. Channels are 0-3 for
 * R, G, B, A, so packed maps (occlusion / roughness / metallic) can be named more than once.
 */
USTRUCT(BlueprintType)
struct FAVGroundScan
{
	GENERATED_BODY()

	/** Terrain material id (AVTerrainMaterials.h). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel") int32 Surface = 0;
	/** Metres across the scanned tile. Rounded so that a power-of-two count fits the terrain layer's tile. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel") float SizeM = 2.0f;
	/** Metres one texture layer covers; the terrain material must repeat it at this size. 0 = the generated surface's. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel") float TileM = 0.0f;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel") TObjectPtr<UTexture2D> Colour = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel") TObjectPtr<UTexture2D> Normal = nullptr;
	/** The normal map's green points up the image (OpenGL) instead of down (DirectX, Unreal's own). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel") bool OpenGlNormal = false;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel") TObjectPtr<UTexture2D> Roughness = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel") int32 RoughnessChannel = 0;
	/** Optional. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel") TObjectPtr<UTexture2D> Occlusion = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel") int32 OcclusionChannel = 0;
	/** Optional: without one the relief is worked out from the normal map. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel") TObjectPtr<UTexture2D> Height = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel") int32 HeightChannel = 0;
	/** Colour multiplier, to bring a scan to the biome's tone. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel") FLinearColor Tint = FLinearColor::White;
	/** Mean colour (linear) the scan is brought to before the tint; black = leave it as it is. One scan can stand for several rocks. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel") FLinearColor Tone = FLinearColor::Black;
};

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
	 * A surface with a readable scan uses it; the others, and scans that cannot be read (warned), are generated.
	 */
	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Editor")
	static TArray<float> BakeGroundTextures(const FString& Folder, int32 Size, const TArray<FAVGroundScan>& Scans);
};
