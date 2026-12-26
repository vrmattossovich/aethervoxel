// Copyright AetherVoxel. All rights reserved.
//
// UAVRocketSubsystem — stands the Kestrel up on a launch site near the player, and the commands
// that fly it (and check that it flies).
//
// Placement: the full stack is 42 m tall on four fin feet 2.7 m from its axis, so it needs a small,
// level, open pad with nothing overhead. The search runs rings of candidate spots 60-250 m from
// the player (well clear of the exhaust), each probed by 25 vertical traces (centre, 12 at 2 m, 12
// at 4 m) that must land on near-level ground (normal within 14 deg, spread under 0.6 m), then a
// sphere swept up the stack's height (a tree or an overhang rejects the spot). Spots near an
// aircraft or a saucer are skipped. The vehicle is stood on its feet with AV::Rocket::StandingHeight,
// clamped, its windows (dorsal side) toward the player.
//
// Commands
//   AV.Rocket.AutoSpawn 0/1    stand one up near the player once they stand still (default 1)
//   AV.Rocket.Class            class path (default /Game/AVFlight/BP_AVRocket, else AAVRocket)
//   AV.Rocket.Spawn            (re)place the rocket near the player now (full stack, tanks full)
//   AV.Rocket.Board            board the nearest rocket (from foot)
//   AV.Rocket.Repair [ship]    refit where it stands: full stack on clamps, or "ship" = shuttle alone
//   AV.Rocket.Launch [km]      automatic ascent to a circular orbit (default: above the air, 30 km airless)
//   AV.Rocket.Land             automatic deorbit, belly-flop entry, flip and powered landing
//   AV.Rocket.Orbit [km]       debug: put the shuttle alone in a circular orbit over the current body
//   AV.Rocket.Mission [part]   automatic PASS/FAIL check, logged per leg and as a summary:
//                                full (default)  launch -> orbit -> coast 30 s -> land
//                                ascent          launch -> orbit only
//                                land            shuttle placed in orbit -> land only
//                              Boards the nearest rocket if the player is on foot.
//   AV.Rocket.FlipWinding 0/1  rebuild the meshes with the other triangle winding (AAVRocket)
//   AV.Rocket.PseudoForces 0/1 rotating-frame terms in the step (UAVRocketMovementComponent)
// Every guidance phase change of the rocket the player flies is logged (LIFTOFF, PITCH PROGRAM,
// stage separation, COAST TO APOAPSIS, CIRCULARIZE, ORBIT, DEORBIT BURN, ENTRY, LANDING BURN,
// TOUCHDOWN) with altitude, speed and propellant.

#pragma once

#include "CoreMinimal.h"
#include "Subsystems/WorldSubsystem.h"
#include "AVRocketSubsystem.generated.h"

class AAVRocket;
class APawn;

/** AV.Rocket.Mission stages (not reflected). */
enum class EAVRocketMissionStage : uint8 { Off, Board, Ascent, Coast, Land, Settle };

UCLASS()
class AVFLIGHT_API UAVRocketSubsystem final : public UTickableWorldSubsystem
{
	GENERATED_BODY()

public:
	virtual void OnWorldBeginPlay(UWorld& InWorld) override;
	virtual void Deinitialize() override;
	virtual void Tick(float DeltaTime) override;
	virtual TStatId GetStatId() const override;

	/** Stand the rocket up near the local player (moves the existing one). True when placed. */
	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Rocket")
	bool SpawnNearPlayer();

	AAVRocket* FindNearestRocket() const;
	/** The rocket the local player is flying, if any. */
	AAVRocket* GetPilotedRocket() const;
	/** The piloted rocket, else the nearest one (commands). */
	AAVRocket* GetCommandRocket() const;

	/** Put the rocket's shuttle alone into a circular orbit AltitudeKm over the current body. */
	bool PlaceInOrbit(AAVRocket* Rocket, double AltitudeKm);

	/** Part: "full", "ascent" or "land". */
	void StartMission(const FString& Part);

	/** AV.Rocket.BodyTest <Body>: leave a rocket here, travel to Body, check it stays behind and Body gets
	 *  its own, come back and check the first one is where it stood. Logs PASS/FAIL per check. */
	void StartBodyTest(FName OtherBody);

	static UAVRocketSubsystem* Get(const UObject* WorldContext);

protected:
	virtual bool DoesSupportWorldType(const EWorldType::Type WorldType) const override;

private:
	UClass* ResolveRocketClass() const;
	bool FindPad(const APawn& Pawn, FVector& OutGround, FVector& OutUp, FVector& OutDorsal) const;

	/** A pad search that can stop and resume: auto-spawn spreads it over frames (AV.Rocket.PadSearchBudgetMs). */
	struct FPadSearch
	{
		bool bActive = false;
		FVector P = FVector::ZeroVector, Up = FVector::UpVector, E1 = FVector::ForwardVector, E2 = FVector::RightVector;
		TArray<FVector> Others;
		double Ring = 0.0;
		int32 Heading = 0;
		int32 Rejects[6] = {0, 0, 0, 0, 0, 0};
		int32 Candidates = 0;
		int32 Frames = 0;
		double Seconds = 0.0; // game-thread time spent so far
		/** Every place failed for want of collision: the terrain is still streaming in. */
		bool FoundNoGround() const { return Candidates > 0 && Rejects[0] + Rejects[4] == Candidates && Rejects[0] > 0; }
	};
	void BeginPadSearch(const APawn& Pawn, FPadSearch& Search) const;
	/** Tests candidates until BudgetSeconds have passed. 1 = found, 0 = more to do, -1 = nothing within range. */
	int32 StepPadSearch(FPadSearch& Search, double BudgetSeconds, FVector& OutGround, FVector& OutUp, FVector& OutDorsal) const;
	/** OutReason on failure: 0 no ground hit, 1 too steep, 2 too uneven, 3 something overhead, 5 wet. */
	bool TestPad(const FVector& Centre, const FVector& Up, double& OutGroundHeight, int32& OutReason) const;
	bool PlaceRocket(const FVector& Ground, const FVector& Up, const FVector& Dorsal, const FString& Why);
	void TickMission(float DeltaTime);
	void MissionResult(bool bPass, const FString& What);
	void EndMission();
	void LogPhaseChanges();
	void LogTouchdownGround(const AAVRocket& Rocket) const;
	void TickBodyTest(float DeltaTime);
	void BodyCheck(bool bPass, const FString& What);
	void CollectOverlay(TArray<FString>& Lines) const;

	TWeakObjectPtr<AAVRocket> Spawned;
	FDelegateHandle OverlayHandle;
	bool bAutoSpawnDone = false;
	float StillSeconds = 0.0f;
	float RetrySeconds = 0.0f;
	int32 AutoTries = 0;
	FPadSearch AutoSearch;
	FName AutoSpawnBody; // the body the auto-spawn last ran for; a new body gets its own rocket

	// AV.Rocket.BodyTest.
	int32 BodyTestStage = 0; // 0 off
	float BodyTestTimer = 0.0f;
	FName BodyTestHome, BodyTestOther;
	TWeakObjectPtr<AAVRocket> BodyTestFirst, BodyTestSecond;
	FVector3d BodyTestFirstPos = FVector3d::ZeroVector; // body-local, metres
	int32 BodyTestFails = 0;

	// Phase log.
	TWeakObjectPtr<AAVRocket> Watched;
	uint8 LastGuidancePhase = 0;
	uint8 LastVehiclePhase = 0;

	// Mission.
	EAVRocketMissionStage MissionStage = EAVRocketMissionStage::Off;
	FString MissionPart;
	TWeakObjectPtr<AAVRocket> MissionRocket;
	float MissionTimer = 0.0f;
	float StageTimer = 0.0f;
	double MaxTouchdownSpeed = 0.0;
	float RestSeconds = 0.0f;
	int32 MissionPassed = 0;
	int32 MissionFailed = 0;
};
