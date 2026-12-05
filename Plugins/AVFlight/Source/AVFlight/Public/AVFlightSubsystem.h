// Copyright AetherVoxel. All rights reserved.
//
// UAVFlightSubsystem — puts an aircraft next to the player so there is always something to fly.
//
// Voxel terrain streams in after BeginPlay and the player is moved to the planet's recommended
// start, so the aircraft cannot be placed in the level. Instead, once the local player's pawn has
// stood still for a moment with terrain collision under it, the subsystem looks around it for a
// flat, clear spot (ring of candidates, ground traces along local gravity) and spawns one there,
// nose in the player's facing, settling onto its gear.
//
//   AV.Flight.AutoSpawn 0/1      spawn automatically (default 1)
//   AV.Flight.AircraftClass      class path to spawn (default /Game/AVFlight/BP_AVAircraft, else AAVAircraft)
//   AV.Flight.Spawn              (re)spawn next to the player now
//   AV.Flight.Repair             clear a crash, refuel and stand the nearest aircraft upright

#pragma once

#include "CoreMinimal.h"
#include "Subsystems/WorldSubsystem.h"
#include "AVFlightSubsystem.generated.h"

class AAVAircraft;

UCLASS()
class AVFLIGHT_API UAVFlightSubsystem final : public UTickableWorldSubsystem
{
	GENERATED_BODY()

public:
	virtual void Tick(float DeltaTime) override;
	virtual TStatId GetStatId() const override;

	/** Spawn (or move) the aircraft next to the local player's pawn. False if no good spot yet. */
	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Flight")
	bool SpawnNearPlayer();

	UFUNCTION(BlueprintPure, Category = "AetherVoxel|Flight")
	AAVAircraft* GetSpawnedAircraft() const { return Spawned.Get(); }

	/** The aircraft nearest to the local player (any, spawned or placed). */
	AAVAircraft* FindNearestAircraft() const;

	static UAVFlightSubsystem* Get(const UObject* WorldContext);

protected:
	virtual bool DoesSupportWorldType(const EWorldType::Type WorldType) const override;

private:
	UClass* ResolveAircraftClass() const;
	bool FindSpot(const APawn& Pawn, FVector& OutLocation, FQuat& OutRotation) const;

	TWeakObjectPtr<AAVAircraft> Spawned;
	bool bAutoSpawnDone = false;
	float StillSeconds = 0.0f;
	float RetrySeconds = 0.0f;
};
