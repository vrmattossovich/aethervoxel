// Copyright AetherVoxel. All rights reserved.
//
// UAVFlightMovementComponent — runs AV::Flight::Step for its actor on the universal clock.
//
// Why a kinematic actor and not Chaos: the simulation state lives in frame-local double precision
// (metres in the planet's rotating frame, origin at the planet centre), so it is untouched by
// floating-origin rebases, bit-deterministic, and correct to the millimetre 500 km from the
// planet centre. Each frame the component interpolates the last two fixed steps (the clock's
// alpha) and places the actor in engine space through UAVFrameSubsystem.
//
// Per fixed step (UAVUniversalClockSubsystem::OnFixedStep, 120 Hz, game thread):
//   1. Environment at the aircraft from IAVEnvironmentQuery: gravity, air density, wind,
//      temperature — per planet, so thin-air worlds fly differently and airless ones not at all.
//   2. Ground: contact rays become scene traces (WorldStatic + WorldDynamic objects: voxel terrain
//      and vegetation, never pawns). Where no collision has streamed in yet, the analytic surface
//      of IAVPlanetSurface stands in, so a fast aircraft can never fall through unloaded terrain.
//   3. AV::Flight::Step; then a swept sphere along the step catches obstacles the short contact
//      rays could tunnel past at speed (trees, cliffs) and turns them into a crash.
//
// External control (WS6, IAVOrbitalVehicle through AAVAircraft): on Rails the step is skipped and
// AVOrbital writes the state each frame; in Cruise the vehicle still flies its attitude (RCS, pilot
// stick) but AVOrbital owns translation, so position and velocity are restored after the step.
//
// UMovementComponent::Velocity always holds the engine-space velocity (cm/s), which is what
// UAVFrameAnchorComponent reads and writes during SOI handoffs.

#pragma once

#include "CoreMinimal.h"
#include "GameFramework/MovementComponent.h"
#include "AVCoreTypes.h"
#include "Contracts/AVOrbitalTravel.h"
#include "Events/AVEventBus.h"
#include "Pure/AVFlightModel.h"
#include "AVFlightMovementComponent.generated.h"

class UAVAircraftSpec;
class UAVFrameSubsystem;

DECLARE_MULTICAST_DELEGATE_OneParam(FAVOnFlightStepped, double /*StepSeconds*/);

UCLASS(ClassGroup = (AetherVoxel), meta = (BlueprintSpawnableComponent))
class AVFLIGHT_API UAVFlightMovementComponent : public UMovementComponent
{
	GENERATED_BODY()

public:
	UAVFlightMovementComponent();

	virtual void BeginPlay() override;
	virtual void EndPlay(const EEndPlayReason::Type Reason) override;
	virtual void TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction) override;
	/** Parked on another body while the player is away (its frame anchor says so): no step, no placement. */
	bool IsLeftOnAnotherBody() const;

	/** Rebuild the pure spec (after changing Spec at runtime). */
	void ApplySpec(const UAVAircraftSpec* InSpec);

	/** Re-seed the simulation from the actor's current transform and Velocity (teleports, handoffs). */
	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Flight")
	void ResetFromActor(bool bKeepAngularVelocity = false);

	/** A pilot is aboard: never park. Without one the aircraft freezes once it is at rest on its wheels. */
	void SetPiloted(bool bInPiloted);

	/** Wake a parked aircraft (boarding, being hit). */
	void Unpark();

	/**
	 * Teleport the simulation to a frame-local state and place the actor there now (orbital
	 * rails, cruise, autopilot burns, debug placement). Wakes a parked aircraft; keeps a crash.
	 */
	void SetSimKinematics(const AV::DVec3& Position, const AV::DVec3& InVelocity, const AV::DQuat& Orientation, const AV::DVec3& AngularVelocity);

	void SetExternalControl(EAVExternalControl Mode) { ExternalControl = Mode; }
	EAVExternalControl GetExternalControl() const { return ExternalControl; }

	/** Clear a crash and stand the aircraft upright at its current place (debug / respawn). */
	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Flight")
	void Repair();

	AV::Flight::Controls& GetControls() { return Controls; }
	const AV::Flight::Controls& GetControls() const { return Controls; }
	const AV::Flight::State& GetState() const { return Sim; }
	const AV::Flight::AircraftSpec& GetPureSpec() const { return Spec; }
	const AV::Flight::StepDiagnostics& GetLastDiagnostics() const { return LastDiag; }

	/** Interpolated render state, frame-local. */
	AV::DVec3 GetRenderPosition() const { return RenderPosition; }
	AV::DQuat GetRenderOrientation() const { return RenderOrientation; }

	/** Metres from the centre of mass straight down (gravity) to the ground; 1e9 if unknown. */
	double GetGroundDistance() const { return GroundDistance; }
	/** True while the analytic surface stands in for missing terrain collision. */
	bool IsUsingAnalyticGround() const { return bAnalyticGround; }

	/** Environment used by the last step (engine-space gravity in cm/s², density, ...). */
	const FAVEnvironmentSample& GetEnvironment() const { return Environment; }

	/** Fires after every fixed step (game thread) — cockpit bus publishing hangs off this. */
	FAVOnFlightStepped OnStepped;

	/** Seconds at rest on the wheels before an unpiloted aircraft is frozen. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Flight")
	float ParkAfterSeconds = 1.0f;

	/** Radius of the per-step obstacle sweep (m). Speeds below SweepMinSpeed skip it. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Flight")
	float ObstacleSweepRadius = 0.5f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Flight")
	float SweepMinSpeed = 20.0f;

private:
	void OnFixedStep(double UniversalTime, double StepSeconds);
	void SampleEnvironment(AV::Flight::Environment& Out);
	void UpdateGroundProbe(const UAVFrameSubsystem& Frames);
	void PlaceActor(float Alpha);
	/** Tyre tracks, belly gouges and prop wash for snow, sand and grass (IAVSurfaceTrails). */
	void EmitSurfaceTrails(const UAVFrameSubsystem& Frames);

	AV::Flight::AircraftSpec Spec;
	AV::Flight::Controls Controls;
	AV::Flight::State Sim;
	AV::Flight::State PrevSim;
	AV::Flight::StepDiagnostics LastDiag;
	FAVEnvironmentSample Environment;

	AV::DVec3 RenderPosition;
	AV::DQuat RenderOrientation;

	double GroundDistance = 1.0e9;
	double AnalyticGroundRadius = 0.0;
	bool bAnalyticGround = false;
	bool bPiloted = false;
	float RestSeconds = 0.0f;
	bool bInitialised = false;
	EAVExternalControl ExternalControl = EAVExternalControl::None;

	FDelegateHandle StepHandle;
	FAVEventHandle HandoffHandle;
};
