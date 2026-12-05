// Copyright AetherVoxel. All rights reserved.
//
// IAVSeatOccupant — the foot-to-seat handshake between whoever walks (AVPlayer) and whatever
// can be sat in (AVFlight cockpits, passenger seats, turrets, rovers). Neither plugin includes
// the other: a seat is an IAVInteractable, and on Interact() it casts the Interactor to
// IAVSeatOccupant and calls EnterSeat(). The vehicle later calls ExitSeat() on the occupant it
// stored (canopy open, eject, or the player's own exit input routed through the vehicle).
//
// Ownership while seated
//   * The occupant attaches itself to Request.AttachTo, disables its own movement and blends
//     its view into the seat over Request.BlendSeconds.
//   * If Request.PossessPawn is set, the occupant hands its controller to that pawn. The vehicle
//     then becomes the streaming focus, frame-anchor focus and listener-context provider; the
//     occupant steps aside from all three until ExitSeat() hands the controller back.
//   * Without PossessPawn (passenger seats) the occupant keeps control and keeps providing those
//     services, reporting Request.AcousticSpace to audio.

#pragma once

#include "CoreMinimal.h"
#include "UObject/Interface.h"
#include "AVCoreTypes.h"
#include "AVSeatOccupant.generated.h"

class USceneComponent;
class APawn;

USTRUCT(BlueprintType)
struct AVCORE_API FAVSeatRequest
{
	GENERATED_BODY()

	/** Seat socket/component the occupant's root snaps to (its +X is the occupant's forward). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Seat")
	TObjectPtr<USceneComponent> AttachTo = nullptr;

	/** Pawn that takes the controller while seated (the vehicle), or null for a passenger seat. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Seat")
	TObjectPtr<APawn> PossessPawn = nullptr;

	/** Free-form id for UI and saves ("Pilot", "Gunner"). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Seat")
	FName SeatId;

	/** Seconds to blend the occupant from where it stands into the seat. 0 = snap. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Seat", meta = (ClampMin = "0"))
	float BlendSeconds = 0.6f;

	/** What audio hears while seated without possession (passenger seats). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Seat")
	EAVAcousticSpace AcousticSpace = EAVAcousticSpace::Cockpit;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Seat", meta = (ClampMin = "0", ClampMax = "1"))
	float CabinSeal01 = 1.0f;
};

UINTERFACE(MinimalAPI, meta = (CannotImplementInterfaceInBlueprint))
class UAVSeatOccupant : public UInterface
{
	GENERATED_BODY()
};

class AVCORE_API IAVSeatOccupant
{
	GENERATED_BODY()

public:
	virtual bool CanEnterSeat(const FAVSeatRequest& Request) const = 0;

	/** Returns false (and changes nothing) if the occupant cannot sit now. */
	virtual bool EnterSeat(const FAVSeatRequest& Request) = 0;

	/**
	 * Leave the seat and stand at ExitTransform (engine space). The occupant finds the nearest
	 * free spot if that one is blocked, inherits InheritedVelocity (cm/s, engine axes), and takes
	 * its controller back from the vehicle if it gave it away.
	 */
	virtual bool ExitSeat(const FTransform& ExitTransform, const FVector& InheritedVelocity) = 0;

	virtual bool IsSeated() const = 0;
};
