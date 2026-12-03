// Copyright AetherVoxel. All rights reserved.
//
// IAVInteractable — anything the player can use: cockpit switches, the radio dial, doors,
// pickups, seats. Blueprint-implementable so content can add interactions without C++.
// AVPlayer traces for it; implementers live in any plugin or in content.

#pragma once

#include "CoreMinimal.h"
#include "UObject/Interface.h"
#include "AVCoreTypes.h"
#include "AVInteractable.generated.h"

UINTERFACE(MinimalAPI, BlueprintType)
class UAVInteractable : public UInterface
{
	GENERATED_BODY()
};

class AVCORE_API IAVInteractable
{
	GENERATED_BODY()

public:
	UFUNCTION(BlueprintNativeEvent, BlueprintCallable, Category = "AetherVoxel|Interaction")
	bool CanInteract(AActor* Interactor) const;

	UFUNCTION(BlueprintNativeEvent, BlueprintCallable, Category = "AetherVoxel|Interaction")
	FText GetInteractionPrompt(AActor* Interactor) const;

	/** Seconds the use input must be held; 0 = instant. */
	UFUNCTION(BlueprintNativeEvent, BlueprintCallable, Category = "AetherVoxel|Interaction")
	float GetHoldDuration() const;

	UFUNCTION(BlueprintNativeEvent, BlueprintCallable, Category = "AetherVoxel|Interaction")
	void Interact(AActor* Interactor, EAVInteractionPhase Phase);
};
