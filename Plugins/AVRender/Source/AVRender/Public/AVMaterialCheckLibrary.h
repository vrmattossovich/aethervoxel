// Copyright AetherVoxel. All rights reserved.
//
// UAVMaterialCheckLibrary — says whether a material compiled, and with which errors.
//
// A material that fails is drawn as the grey default one, and the reason is easily lost in the log. The setup
// scripts ask after building one; AV.Materials.Check [name] asks in the game, for every material with that name.

#pragma once

#include "CoreMinimal.h"
#include "Kismet/BlueprintFunctionLibrary.h"
#include "AVMaterialCheckLibrary.generated.h"

class UMaterialInterface;

UENUM(BlueprintType)
enum class EAVMaterialState : uint8
{
	Compiled,
	Failed,
	/** No shaders are compiled in this kind of run (a script without a renderer), so nothing is known. */
	Unknown
};

UCLASS()
class AVRENDER_API UAVMaterialCheckLibrary : public UBlueprintFunctionLibrary
{
	GENERATED_BODY()

public:
	/** Waits for the material's shaders. Returns "ok", "unknown", or "failed: " and the compiler's messages. */
	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Editor")
	static FString DescribeMaterial(UMaterialInterface* Material);

	static EAVMaterialState CheckMaterial(UMaterialInterface* Material, TArray<FString>& OutErrors);
};
