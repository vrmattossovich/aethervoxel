// Copyright AetherVoxel. All rights reserved.
//
// UAVFrameAnchorComponent — marks an actor as living in the active frame.
//
// Anchored actors are carried across SOI handoffs (position, velocity, orientation and spin
// re-expressed in the new frame). Origin rebasing moves the whole world, anchored or not.
// Exactly one anchor should be the streaming/handoff focus: the possessed pawn or vehicle.

#pragma once

#include "CoreMinimal.h"
#include "Components/ActorComponent.h"
#include "AVFrameAnchorComponent.generated.h"

UCLASS(ClassGroup = (AetherVoxel), meta = (BlueprintSpawnableComponent))
class AVCORE_API UAVFrameAnchorComponent final : public UActorComponent
{
	GENERATED_BODY()

public:
	UAVFrameAnchorComponent();

	/** The focus decides SOI handoffs and rebasing. Set on the possessed pawn/vehicle. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Frames")
	bool bIsFocus = false;

	/** Linear velocity in engine space (cm/s), from physics or the movement component. */
	FVector GetEngineVelocity() const;
	FVector GetEngineAngularVelocityRad() const;

	/** Teleport to a new engine-space state. Used by handoff; keeps physics consistent. */
	void ApplyEngineState(const FVector& Position, const FQuat& Rotation, const FVector& Velocity, const FVector& AngularVelocityRad);

protected:
	virtual void BeginPlay() override;
	virtual void EndPlay(const EEndPlayReason::Type Reason) override;
};
