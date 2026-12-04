// Copyright AetherVoxel. All rights reserved.
//
// Blueprint / Editor Utility Widget access to the preview rasters, so designers can tune an
// archetype and see the world without streaming it: equirectangular height and biome maps and a
// vertical cross-section through the voxel field (materials, caves, spires, water).

#pragma once

#include "CoreMinimal.h"
#include "Kismet/BlueprintFunctionLibrary.h"
#include "AVPlanetPreviewLibrary.generated.h"

class UAVPlanetArchetype;
class UTexture2D;

UENUM(BlueprintType)
enum class EAVPlanetPreviewMap : uint8
{
	Height,
	Biomes,
};

UCLASS()
class AVPLANETGEN_API UAVPlanetPreviewLibrary final : public UBlueprintFunctionLibrary
{
	GENERATED_BODY()

public:
	/** Equirectangular map (Width x Width/2) of a world. Lod 10 (512 m voxels) suits overview maps. */
	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|PlanetGen|Preview")
	static UTexture2D* RenderPlanetMap(const UAVPlanetArchetype* Archetype, int64 Seed, EAVPlanetPreviewMap Map, int32 Width = 512, int32 Lod = 10);

	/**
	 * Vertical slice (Width x Width/4) centred on Direction (body frame), WidthMeters along the
	 * surface, from BottomMeters to TopMeters relative to the ground at the centre.
	 */
	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|PlanetGen|Preview")
	static UTexture2D* RenderPlanetSlice(const UAVPlanetArchetype* Archetype, int64 Seed, FVector Direction,
		double WidthMeters = 1600.0, double BottomMeters = -200.0, double TopMeters = 200.0, int32 Width = 512, int32 Lod = 1);
};
