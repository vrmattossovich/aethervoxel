// Copyright AetherVoxel. All rights reserved.
//
// UAVSaucerMovementComponent — runs AV::Saucer::Step for the gas-giant saucer on the universal clock.
//
// Same architecture as UAVFlightMovementComponent (see its header): a kinematic actor whose state
// is frame-local double precision in the body's rotating frame, stepped at 120 Hz and interpolated
// per frame. What differs:
//   * Environment adds pressure and the radar altimeter, and splits the wind: the total wind from
//     IAVEnvironmentQuery (on gas giants: AV::GasGiant jets + gusts + storms, via AVRender) drives
//     the airframe, while a slow low-pass of it (MeanWindTau) is the air mass that Drift mode
//     rides — turbulence is not chased, so Drift is the smooth way through a storm.
//   * There may be no ground at all (gas giants): no probe hit and no IAVPlanetSurface solid
//     surface leaves GroundDistance unknown, and the saucer simply has nothing to land on.
//   * Hull: StepHull runs every step, parked too (heat soak, shield recharge, pressure).
//   * An unpiloted saucer only parks when it is at rest on its legs; one left flying holds station.
//
// External control (IAVOrbitalVehicle via AAVSaucer) is handled exactly like the aircraft's.

#pragma once

#include "CoreMinimal.h"
#include "GameFramework/MovementComponent.h"
#include "AVCoreTypes.h"
#include "Contracts/AVOrbitalTravel.h"
#include "Events/AVEventBus.h"
#include "Pure/AVSaucerModel.h"
#include "AVSaucerMovementComponent.generated.h"

class UAVFrameSubsystem;

DECLARE_MULTICAST_DELEGATE_OneParam(FAVOnSaucerStepped, double /*StepSeconds*/);

UCLASS(ClassGroup = (AetherVoxel), meta = (BlueprintSpawnableComponent))
class AVFLIGHT_API UAVSaucerMovementComponent : public UMovementComponent
{
	GENERATED_BODY()

public:
	UAVSaucerMovementComponent();

	virtual void BeginPlay() override;
	virtual void EndPlay(const EEndPlayReason::Type Reason) override;
	virtual void TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction) override;
	/** Parked on another body while the player is away (its frame anchor says so): no step, no placement. */
	bool IsLeftOnAnotherBody() const;

	/** Re-seed the simulation from the actor's transform and Velocity (teleports, handoffs). */
	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Saucer")
	void ResetFromActor(bool bKeepAngularVelocity = false);

	void SetPiloted(bool bInPiloted);
	void Unpark();

	/** Teleport the simulation (orbital rails, cruise, debug dives). Wakes a parked saucer; keeps a wreck. */
	void SetSimKinematics(const AV::DVec3& Position, const AV::DVec3& InVelocity, const AV::DQuat& Orientation, const AV::DVec3& AngularVelocity);

	void SetExternalControl(EAVExternalControl Mode) { ExternalControl = Mode; }
	EAVExternalControl GetExternalControl() const { return ExternalControl; }

	/** New hull, full shield, upright; on the ground if there is ground below, else hovering (debug / respawn). */
	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Saucer")
	void Repair();

	/** The same new hull, but hovering in Station where the wreck is, at least so many metres above land (trees) or water. */
	void Refit(double OverLand, double OverWater);

	/** Metres the centre is above open water (negative: under it); false where there is none below. */
	bool GetHeightAboveWater(double& OutMetres) const;

	AV::Saucer::SaucerControls& GetControls() { return Controls; }
	const AV::Saucer::SaucerControls& GetControls() const { return Controls; }
	const AV::Saucer::SaucerState& GetState() const { return Sim; }
	AV::Saucer::SaucerState& GetMutableState() { return Sim; }
	const AV::Saucer::SaucerSpec& GetPureSpec() const { return Spec; }
	const AV::Saucer::SaucerDiagnostics& GetLastDiagnostics() const { return LastDiag; }
	const AV::Saucer::SaucerEnvironment& GetLastEnvironment() const { return LastEnv; }

	AV::DVec3 GetRenderPosition() const { return RenderPosition; }
	AV::DQuat GetRenderOrientation() const { return RenderOrientation; }

	/** Metres from the centre of mass down (gravity) to the ground; 1e9 if there is none / unknown. */
	double GetGroundDistance() const { return GroundDistance; }
	bool IsUsingAnalyticGround() const { return bAnalyticGround; }
	const FAVEnvironmentSample& GetEnvironment() const { return Environment; }

	/** Fires after every fixed step (game thread). */
	FAVOnSaucerStepped OnStepped;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Saucer") float ParkAfterSeconds = 1.0f;
	/** Seconds: the air mass Drift mode rides is the total wind low-passed over this time. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Saucer") float MeanWindTau = 8.0f;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Saucer") float ObstacleSweepRadius = 3.0f;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Saucer") float SweepMinSpeed = 12.0f;

private:
	void OnFixedStep(double UniversalTime, double StepSeconds);
	void SampleEnvironment(double StepSeconds, AV::Saucer::SaucerEnvironment& Out);
	void UpdateGroundProbe(const UAVFrameSubsystem& Frames);
	void PlaceActor(float Alpha);
	double PadDepth() const;
	/** Pad imprints, hull gouges and field outwash for snow, sand and grass (IAVSurfaceTrails). */
	void EmitSurfaceTrails(const UAVFrameSubsystem& Frames);

	AV::Saucer::SaucerSpec Spec;
	AV::Saucer::SaucerControls Controls;
	AV::Saucer::SaucerState Sim;
	AV::Saucer::SaucerState PrevSim;
	AV::Saucer::SaucerDiagnostics LastDiag;
	AV::Saucer::SaucerEnvironment LastEnv;
	FAVEnvironmentSample Environment;
	AV::DVec3 MeanWind;
	bool bMeanWindValid = false;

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
