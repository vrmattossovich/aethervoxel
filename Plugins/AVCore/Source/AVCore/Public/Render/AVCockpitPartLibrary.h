// Copyright AetherVoxel. All rights reserved.
//
// UAVCockpitPartLibrary — Nanite meshes for the small cockpit parts (lever tips, display frames,
// keys, knobs). The geometry is Pure/AVCockpitParts.h; Tools/Editor/av_setup_cockpit.py bakes it
// once into /Game/AVCore/Cockpit. Without those assets every caller keeps Unreal's plain shapes.

#pragma once

#include "CoreMinimal.h"
#include "Kismet/BlueprintFunctionLibrary.h"
#include "AVCockpitPartLibrary.generated.h"

class UMaterialInstanceDynamic;
class UStaticMesh;
class UStaticMeshComponent;

UCLASS()
class AVCORE_API UAVCockpitPartLibrary : public UBlueprintFunctionLibrary
{
	GENERATED_BODY()

public:
	/**
	 * Gives a component that holds a 1 m basic shape, scaled to SizeCm, the baked part of that size
	 * (if there is one) and a tinted material: vector parameter "Color". The scale stays right.
	 * Call at runtime, not in a constructor. Returns the material, or null when none loads.
	 */
	static UMaterialInstanceDynamic* Dress(UStaticMeshComponent& Component, const FVector& SizeCm, bool bKnob, const FLinearColor& Colour);

	/** Editor only: bakes every part again. The caller saves the meshes. */
	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Editor")
	static TArray<UStaticMesh*> BakeAll();
};
