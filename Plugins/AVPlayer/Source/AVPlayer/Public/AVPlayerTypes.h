// Copyright AetherVoxel. All rights reserved.
//
// AVPlayerTypes.h — Unreal-facing player enums mirroring the pure layer.

#pragma once

#include "CoreMinimal.h"
#include "Pure/AVPlayerMath.h"
#include "AVPlayerTypes.generated.h"

/** Mirrors AV::Player::MoveState (same order; static_assert in AVPlayerCharacter.cpp). */
UENUM(BlueprintType)
enum class EAVPlayerMoveState : uint8
{
	Grounded,
	Airborne,
	Swimming,
	/** Gravity below the zero-g threshold: suit thrusters, inertial drift. */
	ZeroG,
	/** In a vehicle or passenger seat (IAVSeatOccupant). */
	Seated,
	Ladder,
};

/** CharacterMovementComponent custom movement modes owned by AVPlayer. */
namespace AVPlayerMove
{
	constexpr uint8 Ladder = 1;
	/** In open water (IAVWaterQuery): buoyancy, drag and swim thrust (AV::Water::StepSwim). */
	constexpr uint8 Swim = 2;
}

FORCEINLINE EAVPlayerMoveState ToUnreal(AV::Player::MoveState S) { return static_cast<EAVPlayerMoveState>(S); }
FORCEINLINE AV::Player::MoveState ToPure(EAVPlayerMoveState S) { return static_cast<AV::Player::MoveState>(S); }
