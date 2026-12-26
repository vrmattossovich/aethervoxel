// Copyright AetherVoxel. All rights reserved.
//
// UAVSaucerSubsystem — puts the gas-giant saucer next to the player, and the debug tools that take
// it into a giant planet.
//
// Placement: the saucer lands vertically, so it needs a pad, not a runway: a 16 m disc of open,
// level ground. Close to the player (20-90 m) the terrain and vegetation have collision, so the
// search is direct: rings of candidate spots, each probed by 25 vertical traces (centre, 12 at
// 4 m, 12 at 7.6 m). Every trace must land on near-level ground within 1.2 m of the others; a
// tree, rock or ledge under the disc shows up as a high or steep hit and rejects the spot. Spots
// near an aircraft are skipped. Without ground below (a gas giant, or in the air) the saucer is
// put beside the player, hovering on station.
//
// Commands
//   AV.Saucer.AutoSpawn 0/1     place one next to the player once they stand still (default 1)
//   AV.Saucer.Class             class path (default /Game/AVFlight/BP_AVSaucer, else AAVSaucer)
//   AV.Saucer.Spawn             (re)place the saucer next to the player now
//   AV.Saucer.Board             board the nearest saucer (from foot)
//   AV.Saucer.Repair            new hull, full shield, upright
//   AV.Saucer.Refit             the same as Z in a wreck: new hull, hovering clear of ground and water
//   AV.Saucer.Dive [km] [body]  take the piloted saucer into a gas giant: km below the 1 bar-ish
//                               datum (negative = above it), default 10 km into CloudGiant; it
//                               arrives riding the local jet (Drift)
//   AV.Saucer.Soak              layer tour of CloudGiant with the piloted saucer (boards one if on
//                               foot): 5 km above the datum, then 5, 20, 40, 60, 75 km below it
//                               bare, 85 km shielded, then 100 km bare where the hull must implode.
//                               Logs PASS/FAIL per step and a summary line.
//   AV.Saucer.FlipWinding 0/1   rebuild the hull with the other triangle winding (0 = Unreal's, verified)
//   AV.Saucer.Vector <km/h>     Vector mode at that speed along the nose (0 = all stop and hold)
//   AV.Saucer.Hold              all stop and hold position (Vector, setpoint 0)
//   AV.Saucer.Jump [body]       wormhole jump of the piloted saucer to body (default: the nav target)
//   AV.Saucer.JumpTour          automatic check: wormhole to Moon, DuneWorld, CloudGiant, HomePlanet
//                               (hold each 10 s: drift < 5 m), then a 32,400 km/h run and all stop.
//                               Refills the field energy before each jump. Logs PASS/FAIL per leg.
//   AV.Saucer.Dive repairs a wrecked hull first (a debug jump); damage taken after it stays.

#pragma once

#include "CoreMinimal.h"
#include "Subsystems/WorldSubsystem.h"
#include "AVSaucerSubsystem.generated.h"

class AAVSaucer;
class APawn;

/** AV.Saucer.JumpTour stages (not reflected). */
enum class EAVSaucerTourStage : uint8 { Off, LiftOff, Jump, Settle, Measure, SpeedRun, Stop };

UCLASS()
class AVFLIGHT_API UAVSaucerSubsystem final : public UTickableWorldSubsystem
{
	GENERATED_BODY()

public:
	virtual void OnWorldBeginPlay(UWorld& InWorld) override;
	virtual void Deinitialize() override;
	virtual void Tick(float DeltaTime) override;
	virtual TStatId GetStatId() const override;

	/** Place (or move) the saucer next to the local player. True when placed. */
	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Saucer")
	bool SpawnNearPlayer();

	AAVSaucer* FindNearestSaucer() const;
	/** The saucer the local player is flying, if any. */
	AAVSaucer* GetPilotedSaucer() const;

	/** Put the piloted saucer DepthKm below BodyId's datum, riding the local wind. */
	bool Dive(double DepthKm, FName BodyId, bool bShield);

	void StartSoak();
	void StartJumpTour();
	/** AV.Saucer.ParkTest [Body]: parked saucer and aircraft stay on this body while the player visits Body, are
	 *  back where they stood on return, and a saucer flown through a wormhole to Body travels with the player. */
	void StartParkTest(FName OtherBody);

	static UAVSaucerSubsystem* Get(const UObject* WorldContext);

protected:
	virtual bool DoesSupportWorldType(const EWorldType::Type WorldType) const override;

private:
	UClass* ResolveSaucerClass() const;
	bool FindPad(const APawn& Pawn, FVector& OutLocation, FQuat& OutRotation) const;
	bool TestPad(const FVector& Centre, const FVector& Up, double& OutGroundHeight) const;
	/** Free air beside the player, 20 m or more above whatever ground is there. */
	FVector FindHoverPlace(const APawn& Pawn, const FVector& Ground, const FVector& Up, const FVector& Side) const;
	bool PlaceSaucer(const FVector& Location, const FQuat& Rotation, bool bAirborne, const FString& Why);
	void TickSoak(float DeltaTime);
	void TickJumpTour(float DeltaTime);
	void TourResult(bool bPass, const FString& What);
	void TickParkTest(float DeltaTime);
	void ParkCheck(bool bPass, const FString& What);
	void CollectOverlay(TArray<FString>& Lines) const;

	TWeakObjectPtr<AAVSaucer> Spawned;
	FDelegateHandle OverlayHandle;
	bool bAutoSpawnDone = false;
	float StillSeconds = 0.0f;
	float RetrySeconds = 0.0f;
	int32 AutoTries = 0;

	// Soak state.
	struct FSoakStep
	{
		double DepthKm = 0.0;
		bool bShield = false;
		float HoldSeconds = 20.0f;
		bool bExpectFailure = false;
	};
	TArray<FSoakStep> SoakSteps;
	int32 SoakIndex = -1;
	float SoakTimer = 0.0f;
	int32 SoakPassed = 0;
	int32 SoakFailed = 0;
	bool bSoakPendingBoard = false;

	// Park test state.
	int32 ParkStage = 0; // 0 off
	float ParkTimer = 0.0f;
	FName ParkHome, ParkOther;
	TWeakObjectPtr<AAVSaucer> ParkSaucer;
	TWeakObjectPtr<AActor> ParkAircraft;
	FVector3d ParkSaucerPos = FVector3d::ZeroVector, ParkAircraftPos = FVector3d::ZeroVector; // body-local metres
	int32 ParkFails = 0;

	// Jump tour state.
	EAVSaucerTourStage TourStage = EAVSaucerTourStage::Off;
	TArray<FName> TourBodies;
	int32 TourIndex = 0;
	float TourTimer = 0.0f;
	double TourStartPos[3] = {0.0, 0.0, 0.0};
	int32 TourPassed = 0;
	int32 TourFailed = 0;
};
