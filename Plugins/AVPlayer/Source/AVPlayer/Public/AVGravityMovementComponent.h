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
// Also: tuned acceleration curves, sprint, suit-thruster zero-g (MOVE_Flying), and a ladder
// custom mode. The rotating-frame pseudo-forces (centrifugal ~0.01 m/s^2, Coriolis) are below
// perception at the WS0 day length and are intentionally ignored.

#pragma once

#include "CoreMinimal.h"
#include "GameFramework/CharacterMovementComponent.h"
#include "AVCoreTypes.h"
#include "AVPlayerTypes.h"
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
	void PhysLadder(float DeltaTime, int32 Iterations);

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
};
