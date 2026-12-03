// Copyright AetherVoxel. All rights reserved.
//
// UAVLadderComponent — drop on any actor to make a climbable ladder. The box's local +Z is the
// climb direction and local +X points toward the climber. Use to grab on, use again (or jump)
// to let go; climbing past the top steps onto the ledge, climbing below the bottom lets go.
// Works on any planet orientation: everything is in the box's own axes.

#pragma once

#include "CoreMinimal.h"
#include "Components/BoxComponent.h"
#include "Contracts/AVInteractable.h"
#include "AVLadderComponent.generated.h"

UCLASS(ClassGroup = (AetherVoxel), meta = (BlueprintSpawnableComponent))
class AVPLAYER_API UAVLadderComponent : public UBoxComponent, public IAVInteractable
{
	GENERATED_BODY()

public:
	UAVLadderComponent();

	/** Engine-space rail for a capsule of the given size: the line its centre climbs along. */
	void GetClimbRail(float CapsuleRadius, float CapsuleHalfHeight, FVector& OutBottom, FVector& OutTop, FVector& OutOutward) const;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Ladder")
	FText Prompt = NSLOCTEXT("AVPlayer", "LadderPrompt", "Climb");

	virtual bool CanInteract_Implementation(AActor* Interactor) const override;
	virtual FText GetInteractionPrompt_Implementation(AActor* Interactor) const override { return Prompt; }
	virtual float GetHoldDuration_Implementation() const override { return 0.0f; }
	virtual void Interact_Implementation(AActor* Interactor, EAVInteractionPhase Phase) override;
};
