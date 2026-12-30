// Copyright AetherVoxel. All rights reserved.
//
// UAVFlightSubsystem — puts an aircraft next to the player so there is always something to fly.
//
// Voxel terrain streams in after BeginPlay and the player is moved to the planet's recommended
// start, so the aircraft cannot be placed in the level. Once the local player's pawn has stood
// still for a moment, the subsystem looks for a place to take off from.
//
// How a site is found (Pure/AVFlightSpawnPlanner.h has the maths)
//   1. The flight model flies a take-off in this body's gravity and air: the ground roll and the
//      distance to clear 15 m. That sets how long the clear run must be (home: ~280 m of
//      rollable ground, ~350 m free of obstacles; thin air asks for more).
//   2. On a worker thread, IAVPlanetSurface::ScatterVegetation lists every tree, shrub, rock,
//      cactus and crystal around the player out to 600 m plus the run (128 m tiles at LOD 2, so
//      grass is skipped). Collision is not used for this: vegetation and terrain only have
//      collision in the finest chunks, so a collision search called far sites clear because
//      their trees had not streamed in yet (Kanpeki round 2).
//   3. The planner walks rings outwards from 25 m, 72 headings per spot, and keeps sites whose
//      corridor (wingspan + margin) is free and whose ground (IAVPlanetSurface::QuerySurface,
//      LOD 0) is dry and gentle for the whole roll. Nearest first.
//   4. If nothing within 600 m, the search widens to 1 km, then 1.5 km (tiles scatter in parallel
//      and each step only adds its new ring); then it accepts a run that only
//      covers the ground roll; then it falls back to the old collision search.
//   5. Back on the game thread the chosen site is checked against collision where it exists
//      (exact ground height, the airframe fits) and the aircraft is placed with take-off flaps.
//
//   AV.Flight.AutoSpawn 0/1      spawn automatically (default 1)
//   AV.Flight.AircraftClass      class path to spawn (default /Game/AVFlight/BP_AVAircraft, else AAVAircraft)
//   AV.Flight.Spawn              (re)spawn next to the player now
//   AV.Flight.Repair             clear a crash, refuel and stand the nearest aircraft upright
//   AV.Debug.Overlay 1           shows where the aircraft is from the player

#pragma once

#include "CoreMinimal.h"
#include "Subsystems/WorldSubsystem.h"
#include "Events/AVEventBus.h"
#include "Tasks/Task.h"
#include "AVFlightSubsystem.generated.h"

class AAVAircraft;
class APawn;
struct FAVSpawnPlanJob;
struct FStreamableHandle;

UCLASS()
class AVFLIGHT_API UAVFlightSubsystem final : public UTickableWorldSubsystem
{
	GENERATED_BODY()

public:
	virtual void Initialize(FSubsystemCollectionBase& Collection) override;
	virtual void OnWorldBeginPlay(UWorld& InWorld) override;
	virtual void Deinitialize() override;
	virtual void Tick(float DeltaTime) override;
	virtual TStatId GetStatId() const override;

	/**
	 * Spawn (or move) the aircraft next to the local player's pawn. On a planet with surface
	 * data this starts a background search and places the aircraft when it finishes (true =
	 * started); without it, searches collision at once (true = placed).
	 */
	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Flight")
	bool SpawnNearPlayer();

	/**
	 * Log every obstacle near the take-off run ahead of Aircraft, twice: from the analytic
	 * scatter (what the spawn planner sees, LOD 0) and from the vegetation instances actually
	 * rendered, in run coordinates (metres along / right of the nose line). AV.Flight.RunCheck.
	 */
	void LogRunCheck(const AAVAircraft& Aircraft, double LengthM = 400.0, double HalfWidthM = 25.0) const;

	/**
	 * Metres from the aircraft along Heading (engine space, level) to the first tree, shrub or rock whose footprint
	 * comes within HalfWidthM of the line, up to LengthM. From the scatter, so it also sees plants too far away to
	 * have collision. About a tile of scatter per 100 m: not for every frame.
	 */
	double ClearOfPlants(const AAVAircraft& Aircraft, const FVector& Heading, double LengthM, double HalfWidthM) const;

	UFUNCTION(BlueprintPure, Category = "AetherVoxel|Flight")
	AAVAircraft* GetSpawnedAircraft() const { return Spawned.Get(); }

	/** The aircraft nearest to the local player (any, spawned or placed). */
	AAVAircraft* FindNearestAircraft() const;

	static UAVFlightSubsystem* Get(const UObject* WorldContext);

protected:
	virtual bool DoesSupportWorldType(const EWorldType::Type WorldType) const override;

private:
	UClass* ResolveAircraftClass() const;
	/** Collision-only search (worlds without IAVPlanetSurface, and the last fallback). */
	bool FindSpotByCollision(const APawn& Pawn, FVector& OutLocation, FQuat& OutRotation) const;
	bool StartPlan(const APawn& Pawn);
	void FinishPlan();
	void CancelPlan();
	/** Loads what the aircraft, saucer and rocket will need, in the background. */
	void PreloadCraft();
	bool PlaceAircraft(const FVector& Location, const FQuat& Rotation, const FString& Why);
	void CollectOverlay(TArray<FString>& Lines) const;

	TWeakObjectPtr<AAVAircraft> Spawned;
	TSharedPtr<FAVSpawnPlanJob, ESPMode::ThreadSafe> PlanJob;
	UE::Tasks::FTask PlanTask;
	FString SpawnNote;
	TSharedPtr<FStreamableHandle> CraftAssets; // keeps them loaded until a craft uses them
	FDelegateHandle OverlayHandle;
	FAVEventHandle ServiceHandle;
	FAVEventHandle HandoffHandle;
	bool bAutoSpawnDone = false;
	float StillSeconds = 0.0f;
	float RetrySeconds = 0.0f;
};
