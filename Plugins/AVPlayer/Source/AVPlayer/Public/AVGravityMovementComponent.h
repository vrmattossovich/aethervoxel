// Copyright AetherVoxel. All rights reserved.
//
// UAVGravityMovementComponent — CharacterMovementComponent for spherical (and any) gravity.
//
// Per tick, before movement:
//   1. Sample IAVEnvironmentQuery at the capsule (from UAVServiceRegistry; the WS0 stub until a
//      real one registers). A gravity override pushed by content (ship interiors, artificial
//      gravity plates) wins over the planet's field.
//   2. SetGravityDirection(g / |g|) and GravityScale = |g| / |world gravity|, so UE's built-in
//      gravity-space walking, falling, floor finding and step-up all work on a 500 km sphere,
//      upside down at the "south pole" included.
// Rotation: PhysicsRotation is replaced. The owning character computes a parallel-transported
// body frame (AV::Player::GravityBasis) and hands it over with SetDesiredBodyRotation(); the
// capsule's up therefore always equals -gravity, which CMC's floor checks require.
//
// Also: tuned acceleration curves, sprint, suit-thruster zero-g (MOVE_Flying), a ladder custom
// mode, and a swim custom mode. Swimming: every tick the water is sampled at the eye through
// IAVWaterQuery (AVRender's ocean, lakes and waves); AV::Water::ShouldSwim switches modes on the
// wading depth, and PhysSwim integrates AV::Water::StepSwim (buoyancy from a Boyle's-law diver,
// drag, added mass, swim thrust; waves lift you) then sweeps the capsule. A bank within reach of
// the surface is climbed out of with a measured hop (LedgeClimbSpeed). The rotating-frame pseudo-forces (centrifugal ~0.01 m/s^2, Coriolis) are below
// perception at the WS0 day length and are intentionally ignored.

#pragma once

#include "CoreMinimal.h"
#include "GameFramework/CharacterMovementComponent.h"
#include "AVCoreTypes.h"
#include "AVPlayerTypes.h"
#include "Contracts/AVWaterQuery.h"
#include "Pure/AVWater.h"
#include "AVGravityMovementComponent.generated.h"

class UAVPlayerTuning;

UCLASS(ClassGroup = (AetherVoxel), meta = (BlueprintSpawnableComponent))
class AVPLAYER_API UAVGravityMovementComponent : public UCharacterMovementComponent
{
	GENERATED_BODY()

public:
	UAVGravityMovementComponent();

	virtual void TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction) override;
	virtual float GetMaxSpeed() const override;
	virtual float GetMaxAcceleration() const override;

	/** Copy tuning into CMC properties. Called by the character on BeginPlay and when tuning changes. */
	void ApplyTuning(const UAVPlayerTuning& Tuning);

	// --- Gravity & environment ---------------------------------------------------------------

	/** Re-sample the environment and re-apply gravity now (also done every tick). */
	void RefreshGravity();

	/** Last environment sample at the capsule (air, pressure, temperature; planet gravity). */
	const FAVEnvironmentSample& GetEnvironment() const { return Environment; }

	/** Effective gravity acting on the player, engine axes, cm/s^2 (override or planet). */
	UFUNCTION(BlueprintPure, Category = "AetherVoxel|Player")
	FVector GetEffectiveGravity() const { return EffectiveGravity; }

	/** |gravity| in m/s^2. */
	UFUNCTION(BlueprintPure, Category = "AetherVoxel|Player")
	float GetGravityMagnitudeMs2() const { return static_cast<float>(EffectiveGravity.Size() * 0.01); }

	/**
	 * Interior hook: content (a ship interior volume, a gravity plate) overrides the planet's
	 * field while the player is inside. Highest priority wins; a destroyed Source drops out.
	 */
	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Player")
	void PushGravityOverride(UObject* Source, FVector GravityCmPerS2, int32 Priority = 0);

	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Player")
	void PopGravityOverride(UObject* Source);

	// --- Rotation ------------------------------------------------------------------------------

	void SetDesiredBodyRotation(const FQuat& Rotation) { DesiredBodyRotation = Rotation; bHasDesiredBodyRotation = true; }

	// --- Sprint ------------------------------------------------------------------------------

	void SetSprinting(bool bInSprinting) { bSprinting = bInSprinting; }
	bool IsSprinting() const { return bSprinting && IsMovingOnGround(); }
	bool IsSwimSprinting() const { return bSprinting && IsSwimming(); }

	// --- Water -------------------------------------------------------------------------------

	/** In the swim custom mode (CMC's MOVE_Swimming and water volumes are not used). */
	virtual bool IsSwimming() const override { return MovementMode == MOVE_Custom && CustomMovementMode == AVPlayerMove::Swim; }

	/** Water at the eye, sampled this tick (bHasWater false away from water or without a provider). */
	const FAVWaterSample& GetWaterAtEye() const { return WaterAtEye; }

	/** Water depth over the soles, metres (0 when dry). Ground speed falls with it (AV::Water::WadeSpeedFactor). */
	double GetWadeDepth() const { return WadeDepth; }

	/** Share of the ground speed that soft ground leaves (AV::Player::WalkOn; 1 on firm ground). */
	void SetGroundSpeedFactor(float Factor) { GroundSpeedFactor = FMath::Clamp(Factor, 0.3f, 1.0f); }
	float GetGroundSpeedFactor() const { return GroundSpeedFactor; }

	/** Eye depth below the wavy surface, metres (negative above; very negative away from water). */
	double GetEyeDepth() const { return WaterAtEye.bHasWater ? WaterAtEye.Depth : -1.0e9; }

	/** Forces of the last swim step (submerged fraction, buoyancy, pressure). */
	const AV::Water::SwimForces& GetSwimForces() const { return SwimForces; }

	/** Eye height above the capsule centre, cm (set by the character from tuning). */
	void SetEyeHeight(float InEyeHeight) { EyeHeight = InEyeHeight; }

	// --- Ladder ------------------------------------------------------------------------------

	/** Engine-space ladder rail (bottom/top at the climber's capsule centre line) and the
	 *  direction from the ladder toward the climber. */
	void BeginLadder(const FVector& Bottom, const FVector& Top, const FVector& OutwardNormal);
	void EndLadder(bool bJumpOff);
	bool IsOnLadder() const { return MovementMode == MOVE_Custom && CustomMovementMode == AVPlayerMove::Ladder; }
	/** -1..1, set every tick by the character from forward input. */
	void SetLadderInput(float Input) { LadderInput = FMath::Clamp(Input, -1.0f, 1.0f); }

protected:
	virtual void PhysicsRotation(float DeltaTime) override;
	virtual void PhysCustom(float DeltaTime, int32 Iterations) override;

private:
	void RefreshEnvironment();
	void RefreshWater();
	void UpdateSwimMode();
	void PhysLadder(float DeltaTime, int32 Iterations);
	void PhysSwim(float DeltaTime, int32 Iterations);
	/** At the surface against a bank: hop out if a walkable top is within reach. */
	bool TryClimbOutOfWater(const FVector& Forward);

	struct FGravityOverride
	{
		TWeakObjectPtr<UObject> Source;
		FVector Gravity = FVector::ZeroVector;
		int32 Priority = 0;
	};
	TArray<FGravityOverride> GravityOverrides;

	FAVEnvironmentSample Environment;
	FVector EffectiveGravity = FVector(0.0, 0.0, -981.0);

	FQuat DesiredBodyRotation = FQuat::Identity;
	bool bHasDesiredBodyRotation = false;

	UPROPERTY(Transient)
	TObjectPtr<const UAVPlayerTuning> Tuning = nullptr;

	bool bSprinting = false;

	FVector LadderBottom = FVector::ZeroVector;
	FVector LadderTop = FVector::ZeroVector;
	FVector LadderOutward = FVector::ForwardVector;
	float LadderInput = 0.0f;

	FAVWaterSample WaterAtEye;
	double WadeDepth = 0.0;
	float GroundSpeedFactor = 1.0f;
	AV::Water::SwimForces SwimForces;
	float EyeHeight = 68.0f;
	/** Seconds before another bank climb is tried (stops repeated hops against a wall). */
	float ClimbCooldown = 0.0f;
};
