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
#include "Pure/AVMath.h"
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

	/** A parked vehicle: it belongs to the body it stands on. When the player leaves that body without it,
	 *  it stays behind (hidden, no collision, its movement frozen) and is back where it stood on return.
	 *  The vehicle the player rides (the focus) travels and takes the new body. See AV::BodyResidency. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Frames")
	bool bStaysOnBody = false;

	/** The body (frame id) it belongs to: the active frame at BeginPlay, then wherever it travels as the focus. */
	FName GetBodyId() const { return BodyId; }
	/** Left behind on BodyId while the player is on another body. Movement components skip their step. */
	bool IsAway() const { return bAway; }

	/** Linear velocity in engine space (cm/s), from physics or the movement component. */
	FVector GetEngineVelocity() const;
	FVector GetEngineAngularVelocityRad() const;

	/** Teleport to a new engine-space state. Used by handoff; keeps physics consistent. */
	void ApplyEngineState(const FVector& Position, const FQuat& Rotation, const FVector& Velocity, const FVector& AngularVelocityRad);

	// Frame subsystem only.
	void SetBodyId(FName InBodyId) { BodyId = InBodyId; }
	void Leave(const AV::DVec3& BodyLocalPosition, const AV::DQuat& BodyLocalRotation);
	void Return(const FVector& EnginePosition, const FQuat& EngineRotation);
	const AV::DVec3& GetBodyLocalPosition() const { return BodyLocalPosition; }
	const AV::DQuat& GetBodyLocalRotation() const { return BodyLocalRotation; }

protected:
	virtual void BeginPlay() override;
	virtual void EndPlay(const EEndPlayReason::Type Reason) override;

private:
	FName BodyId;
	bool bAway = false;
	AV::DVec3 BodyLocalPosition;
	AV::DQuat BodyLocalRotation;
};
