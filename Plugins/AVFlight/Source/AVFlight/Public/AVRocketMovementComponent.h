// Copyright AetherVoxel. All rights reserved.
//
// UAVRocketMovementComponent — runs AV::Rocket::Step for the Kestrel (booster + orbital shuttle)
// on the universal clock, and AV::Rocket::StepDebris for the stages it has dropped.
//
// Same architecture as UAVFlightMovementComponent and UAVSaucerMovementComponent: a kinematic
// actor whose state is frame-local double precision in the body's rotating frame, stepped at
// 120 Hz from UAVUniversalClockSubsystem::OnFixedStep and interpolated per frame. What differs:
//   * The simulated point is the vehicle's REFERENCE POINT (the shuttle's base on the axis), which
//     is also the actor's origin: the actor never jumps when propellant burns or a stage drops.
//   * The environment adds what guidance needs: the body's mean radius and gravitational
//     parameter (orbits, apoapsis targets), whether it has air (entry or airless landing), and the
//     radar distance from the lowest foot to the ground.
//   * Contacts (the booster's fin feet, later the shuttle's four legs) are scene traces within
//     80 m of the ground, with the planet's analytic surface as a safety net; above that, the
//     analytic sphere only (orbit). A fast vehicle near the ground also sweeps a sphere so it
//     cannot tunnel through terrain between steps.
//   * Dropped stages are simulated here too (StepDebris: tumbling finned cylinder with its feet as
//     contacts) and placed on the actors the pawn hands over (FAVOnRocketStageSeparated).
//   * Unpiloted and at rest on its legs it parks; on the pad, unpiloted and unlit, it is not
//     stepped at all (the clamps hold it).
//
// External control (IAVOrbitalVehicle via AAVRocket) is handled like the aircraft's and the
// saucer's: Rails = AVOrbital propagates, nothing here moves; Cruise = attitude only.

#pragma once

#include "CoreMinimal.h"
#include "GameFramework/MovementComponent.h"
#include "AVCoreTypes.h"
#include "Contracts/AVOrbitalTravel.h"
#include "Events/AVEventBus.h"
#include "Pure/AVRocketModel.h"
#include "Tasks/Task.h"
#include "AVRocketMovementComponent.generated.h"

class UAVFrameSubsystem;

DECLARE_MULTICAST_DELEGATE_OneParam(FAVOnRocketStepped, double /*StepSeconds*/);
/** A stage was dropped this step (St.LastDebris holds it). The handler returns the actor that shows it, or null. */
DECLARE_DELEGATE_RetVal_OneParam(AActor*, FAVOnRocketStageSeparated, const AV::Rocket::DebrisState& /*Debris*/);

/** One dropped stage being simulated (not reflected; the actor is owned by the level). */
struct FAVRocketDebrisSim
{
	AV::Rocket::DebrisState Now;
	AV::Rocket::DebrisState Prev;
	TWeakObjectPtr<AActor> Actor;
	double LandedSeconds = 0.0;
};

UCLASS(ClassGroup = (AetherVoxel), meta = (BlueprintSpawnableComponent))
class AVFLIGHT_API UAVRocketMovementComponent : public UMovementComponent
{
	GENERATED_BODY()

public:
	UAVRocketMovementComponent();

	virtual void BeginPlay() override;
	virtual void EndPlay(const EEndPlayReason::Type Reason) override;
	virtual void TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction) override;

	/** Re-seed the simulation from the actor's transform and Velocity (teleports, handoffs). */
	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Rocket")
	void ResetFromActor(bool bKeepAngularVelocity = false);

	void SetPiloted(bool bInPiloted);
	bool IsPiloted() const { return bPiloted; }
	void Unpark();

	/** The body this rocket stands on or orbits. Set at spawn; follows the player only while it carries the frame focus. */
	FName GetBodyId() const { return BodyId; }
	/** Left behind on another body: hidden, no collision, not simulated, until the player is back on BodyId. */
	bool IsAway() const { return bAway; }

	/** Teleport the simulation (orbital rails, cruise, debug). Wakes a parked or clamped vehicle; keeps a wreck. */
	void SetSimKinematics(const AV::DVec3& Position, const AV::DVec3& InVelocity, const AV::DQuat& Orientation, const AV::DVec3& AngularVelocity);

	void SetExternalControl(EAVExternalControl Mode) { ExternalControl = Mode; }
	EAVExternalControl GetExternalControl() const { return ExternalControl; }

	/**
	 * A fresh vehicle standing upright on the ground below (debug / respawn): the full stack on the
	 * pad clamps (bFullStack) or the shuttle alone on its legs, tanks full, tiles cold.
	 */
	void ResetOnGround(bool bFullStack);

	/** Put the vehicle at a frame-local ground point, upright (subsystem spawn). DorsalHint picks the roll. */
	void PlaceOnGround(const AV::DVec3& GroundPoint, const AV::DVec3& DorsalHint, bool bFullStack);

	AV::Rocket::RocketControls& GetControls() { return Controls; }
	const AV::Rocket::RocketControls& GetControls() const { return Controls; }
	const AV::Rocket::RocketState& GetState() const { return Sim; }
	AV::Rocket::RocketState& GetMutableState() { return Sim; }
	const AV::Rocket::RocketSpec& GetPureSpec() const { return Spec; }
	const AV::Rocket::RocketDiagnostics& GetLastDiagnostics() const { return LastDiag; }
	const AV::Rocket::RocketEnvironment& GetLastEnvironment() const { return LastEnv; }

	AV::DVec3 GetRenderPosition() const { return RenderPosition; }
	AV::DQuat GetRenderOrientation() const { return RenderOrientation; }

	/** Metres from the lowest foot down to the ground; 1e9 if unknown. */
	double GetGroundDistance() const { return GroundDistance; }
	bool IsUsingAnalyticGround() const { return bAnalyticGround; }
	const FAVEnvironmentSample& GetEnvironment() const { return Environment; }
	double GetBodyRadius() const { return LastEnv.BodyRadius; }

	const TArray<FAVRocketDebrisSim>& GetDebris() const { return Debris; }
	/** Forget every dropped stage (destroys their actors). */
	void ClearDebris();

	/** Fires after every fixed step (game thread). */
	FAVOnRocketStepped OnStepped;
	/** Bound by the pawn: makes the actor that shows a dropped stage. */
	FAVOnRocketStageSeparated OnStageSeparated;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Rocket") float ParkAfterSeconds = 1.5f;
	/** Above this speed (m/s) and within ContactRange of the ground, a sphere is swept along the step. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Rocket") float SweepMinSpeed = 25.0f;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Rocket") float SweepRadius = 1.4f;
	/** Debris that has lain still this long and is this far (m) from the vehicle is removed. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Rocket") float DebrisLingerSeconds = 600.0f;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Rocket") float DebrisCullDistance = 20000.0f;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Rocket") int32 MaxDebris = 4;

private:
	void OnFixedStep(double UniversalTime, double StepSeconds);
	/** Environment at a frame-local point (gravity, air, spin, body). Fills Environment when bMain. */
	void SampleEnvironment(const AV::DVec3& At, AV::Rocket::RocketEnvironment& Out, bool bMain);
	void UpdateGroundProbe(const UAVFrameSubsystem& Frames, const AV::DVec3& Foot, const AV::DVec3& Down);
	void StepDebris(const UAVFrameSubsystem& Frames, double StepSeconds);
	void PlaceActor(float Alpha);
	void PlaceDebris(const UAVFrameSubsystem& Frames, float Alpha);
	double AnalyticSurfaceRadius(const UAVFrameSubsystem& Frames, const AV::DVec3& Dir) const;
	/** A clear, level, dry spot for the legs near Predicted (frame-local): nearest first, out to
	 *  120 m, away from trees, shrubs and rocks (the planet's own scatter, so it works before
	 *  vegetation collision has streamed in). False when there is none. */
	void StartSiteSearch(const UAVFrameSubsystem& Frames, const AV::DVec3& Predicted);
	void PollSiteSearch(const UAVFrameSubsystem& Frames);
	void CollectIgnoredActors(TArray<AActor*>& Out) const;

	AV::Rocket::RocketSpec Spec;
	AV::Rocket::RocketControls Controls;
	AV::Rocket::RocketState Sim;
	AV::Rocket::RocketState PrevSim;
	AV::Rocket::RocketDiagnostics LastDiag;
	AV::Rocket::RocketEnvironment LastEnv;
	FAVEnvironmentSample Environment;

	AV::DVec3 RenderPosition;
	AV::DQuat RenderOrientation;

	TArray<FAVRocketDebrisSim> Debris;
	int32 SeenSeparations = 0;

	double GroundDistance = 1.0e9;
	double AnalyticGroundRadius = 0.0;
	bool bAnalyticGround = false;
	// Landing site chosen once per landing burn (see PickLandingSite).
	bool bLandSiteTried = false;
	bool bLandSite = false;
	AV::DVec3 LandSite;
	TSharedPtr<struct FAVRocketSiteJob, ESPMode::ThreadSafe> SiteJob;
	UE::Tasks::FTask SiteTask;
	bool bPiloted = false;
	bool bAway = false;
	FName BodyId;

	/** Frame handoff: true when handled here (the rocket stays on, or returns to, its own body). */
	bool HandleBodyChange(FName FromFrame, FName ToFrame);
	void SetAway(bool bInAway);
	float RestSeconds = 0.0f;
	bool bInitialised = false;
	EAVExternalControl ExternalControl = EAVExternalControl::None;

	FDelegateHandle StepHandle;
	FAVEventHandle HandoffHandle;
};
