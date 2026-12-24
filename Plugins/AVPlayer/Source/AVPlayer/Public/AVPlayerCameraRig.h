// Copyright AetherVoxel. All rights reserved.
//
// UAVPlayerCameraRig — the head. A scene component on the capsule with the camera as its child.
// Ticks after movement (TG_PostPhysics) and layers, on top of the character's view rotation:
//
//   * Up smoothing: the camera's up chases the body's up at CameraUpFollowRate, so a sudden
//     gravity change (stepping into a ship's artificial gravity, a frame handoff) swings the view
//     instead of snapping it. The body itself always matches gravity exactly (CMC needs that).
//   * Head spring (damped, z < 1): landing dips scaled by impact speed, and head bob whose
//     phase advances with distance walked (not time), so bob never plays while sliding or idle.
//   * Strafe lean: a small roll from lateral acceleration through a critical spring.
//   * Speed FOV: a few degrees wider at a sprint.
//
// All springs are from AV::Player (frame-rate independent; tested in AetherVoxel.Player.Math).

#pragma once

#include "CoreMinimal.h"
#include "Components/SceneComponent.h"
#include "Pure/AVPlayerMath.h"
#include "Contracts/AVWaterQuery.h"
#include "Pure/AVWater.h"
#include "AVPlayerCameraRig.generated.h"

class UCameraComponent;
class AAVPlayerCharacter;

UCLASS(ClassGroup = (AetherVoxel), meta = (BlueprintSpawnableComponent))
class AVPLAYER_API UAVPlayerCameraRig : public USceneComponent
{
	GENERATED_BODY()

public:
	UAVPlayerCameraRig();

	virtual void BeginPlay() override;
	virtual void TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction) override;

	void SetCamera(UCameraComponent* InCamera) { Camera = InCamera; }

	/** Head dip on landing; ImpactSpeed is the speed into the ground (cm/s, >= 0). */
	void AddLandingImpulse(float ImpactSpeed);

	/** How far the boots stand in snow, sand or mud (cm); the eye follows softly. */
	void SetGroundSink(float SinkCm) { GroundSink = FMath::Max(SinkCm, 0.0f); }
	float GetGroundSink() const { return static_cast<float>(SinkSpring.Value); }

	/** Drop all smoothing (teleport, frame handoff, leaving a seat). */
	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Player")
	void Snap();

	/** Current head offset from bob + landing (cm, along body up). For tests and debug. */
	float GetHeadOffset() const { return static_cast<float>(HeadSpring.Value); }

	/**
	 * Water at the head (the bobbing eye, before the lens is moved out of the meniscus band), from
	 * this frame's tick. This is where the helmet is, so the suit's depth and the HUD read it; the
	 * movement component's eye sample is the unbobbed body eye from the last movement tick (stale
	 * while movement is paused), which read up to 0.3 m off the camera (Kanpeki PR 40 round 3).
	 */
	const FAVWaterSample& GetHeadWater() const { return HeadWater; }
	/** How far the lens was moved out of the meniscus band this frame (m along water up; 0 = none). */
	double GetLensShiftM() const { return LensShiftM; }
	/** Times the lens has changed side of the surface (for the water test: flips while floating). */
	int32 GetLensSideFlips() const { return LensSideFlips; }

private:
	UPROPERTY(Transient)
	TObjectPtr<UCameraComponent> Camera = nullptr;

	AV::DVec3 SmoothedUp{0.0, 0.0, 1.0};
	AV::Player::DampedSpring<double> HeadSpring;
	AV::Player::CriticalSpring<double> LeanSpring;
	AV::Player::CriticalSpring<double> FovSpring;
	AV::Player::CriticalSpring<double> SinkSpring;
	float GroundSink = 0.0f;
	FVector PreviousVelocity = FVector::ZeroVector;
	double BobPhase = 0.0;
	double BobWeight = 0.0;
	bool bNeedsSnap = true;
	FAVWaterSample HeadWater;
	double LensShiftM = 0.0;
	AV::Water::MeniscusState Meniscus;
	int32 LensSideFlips = 0;
};
