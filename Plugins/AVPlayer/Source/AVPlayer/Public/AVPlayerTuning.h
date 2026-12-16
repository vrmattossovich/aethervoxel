// Copyright AetherVoxel. All rights reserved.
//
// UAVPlayerTuning — every feel number of the on-foot player in one Data Asset, so designers
// tune movement, camera and suit without touching C++. Curves are FRuntimeFloatCurve so they
// can be edited inline. A character without an assigned asset uses this class's defaults.
//
// Units: Unreal units (cm, cm/s, cm/s^2) for movement, degrees for angles, SI for the suit.

#pragma once

#include "CoreMinimal.h"
#include "Engine/DataAsset.h"
#include "Curves/CurveFloat.h"
#include "Pure/AVPlayerMath.h"
#include "Pure/AVWater.h"
#include "AVPlayerTuning.generated.h"

UCLASS(BlueprintType)
class AVPLAYER_API UAVPlayerTuning : public UPrimaryDataAsset
{
	GENERATED_BODY()

public:
	UAVPlayerTuning();

	/** Evaluate a curve, or return Default when it has no keys. */
	static float EvalCurve(const FRuntimeFloatCurve& Curve, float X, float Default);

	// --- Locomotion ------------------------------------------------------------------------

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Locomotion", meta = (Units = "cm/s"))
	float WalkSpeed = 420.0f;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Locomotion", meta = (Units = "cm/s"))
	float RunSpeed = 720.0f;

	/** Peak ground acceleration before the curve below scales it. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Locomotion")
	float MaxAcceleration = 2600.0f;

	/**
	 * Acceleration multiplier vs (current speed / max speed). The default pushes off hard from a
	 * standstill and eases into top speed: the "tactile inertia" of a body with mass.
	 */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Locomotion")
	FRuntimeFloatCurve AccelerationBySpeed;

	/** Extra acceleration when input opposes velocity (planting a foot to turn around). */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Locomotion", meta = (ClampMin = "1"))
	float ReversalAccelerationScale = 1.6f;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Locomotion")
	float BrakingDeceleration = 2200.0f;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Locomotion")
	float GroundFriction = 8.0f;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Locomotion", meta = (ClampMin = "0", ClampMax = "1"))
	float AirControl = 0.3f;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Locomotion", meta = (Units = "Degrees"))
	float WalkableFloorAngle = 46.0f;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Locomotion", meta = (Units = "cm"))
	float MaxStepHeight = 45.0f;

	// --- Jump ------------------------------------------------------------------------------

	/** Launch speed along local up. 480 cm/s is a ~1.2 m hop at 1 g, ~7 m on the 0.16 g moon. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Jump", meta = (Units = "cm/s"))
	float JumpVelocity = 480.0f;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Jump", meta = (Units = "s"))
	float CoyoteTime = 0.12f;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Jump", meta = (Units = "s"))
	float JumpBufferTime = 0.15f;

	/** > 0 enables variable jump height (hold to jump higher). */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Jump", meta = (Units = "s"))
	float JumpMaxHoldTime = 0.0f;

	// --- Zero-g ----------------------------------------------------------------------------

	/** Below this gravity (m/s^2) an airborne player switches to suit thrusters. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "ZeroG")
	float ZeroGEnterThreshold = 0.05f;

	/** Above this gravity (m/s^2) normal falling resumes. Must be > enter threshold. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "ZeroG")
	float ZeroGExitThreshold = 0.15f;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "ZeroG", meta = (Units = "cm/s"))
	float ThrusterMaxSpeed = 500.0f;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "ZeroG")
	float ThrusterAcceleration = 300.0f;

	/** Low braking keeps Newtonian drift; raise for an assisted "stabilise" feel. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "ZeroG")
	float ThrusterBraking = 40.0f;

	// --- Ladder ----------------------------------------------------------------------------

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Ladder", meta = (Units = "cm/s"))
	float LadderClimbSpeed = 240.0f;

	// --- Look ------------------------------------------------------------------------------

	/** Degrees per unit of look input (mouse delta after Enhanced Input modifiers). */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Look")
	float LookSensitivity = 1.0f;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Look", meta = (Units = "Degrees"))
	float MinPitch = -88.0f;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Look", meta = (Units = "Degrees"))
	float MaxPitch = 88.0f;

	// --- Camera ----------------------------------------------------------------------------

	/** Eye height above the capsule centre. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Camera", meta = (Units = "cm"))
	float EyeHeight = 68.0f;

	/** How fast the camera's up follows a sudden gravity change (ship interiors, handoffs). */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Camera")
	float CameraUpFollowRate = 180.0f;

	/** Head spring: natural frequency (rad/s) and damping ratio. < 1 damping = slight bounce. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Camera")
	float HeadSpringFrequency = 14.0f;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Camera", meta = (ClampMin = "0.05", ClampMax = "2"))
	float HeadSpringDamping = 0.55f;

	/** Approximate head dip depth (cm) per cm/s of landing impact speed (a 1 g hop lands at ~480 cm/s). */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Camera")
	float LandingDipPerImpactSpeed = 0.012f;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Camera", meta = (Units = "cm"))
	float MaxLandingDip = 18.0f;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Camera", meta = (Units = "cm"))
	float HeadBobAmplitude = 1.1f;

	/** Ground distance per full step cycle (two footfalls). */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Camera", meta = (Units = "cm"))
	float HeadBobStrideLength = 150.0f;

	/** Camera roll (deg) at full lateral acceleration: the body leaning into a strafe. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Camera", meta = (Units = "Degrees"))
	float StrafeLeanDegrees = 1.2f;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Camera", meta = (Units = "Degrees"))
	float BaseFieldOfView = 90.0f;

	/** FOV added vs (speed / run speed). Subtle speed sense when sprinting. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Camera")
	FRuntimeFloatCurve FieldOfViewBoostBySpeed;

	// --- Interaction -----------------------------------------------------------------------

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Interaction", meta = (Units = "cm"))
	float InteractionRange = 260.0f;

	/** Sphere-trace radius: forgiving aim on small cockpit switches. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Interaction", meta = (Units = "cm"))
	float InteractionRadius = 6.0f;

	// --- Suit ------------------------------------------------------------------------------

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Suit", meta = (Units = "s"))
	float O2CapacitySeconds = 1800.0f;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Suit")
	float MinBreathablePressureKPa = 50.0f;

	/** Reserve seconds regained per second in breathable air. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Suit")
	float O2RefillRate = 60.0f;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Suit")
	float SprintO2Multiplier = 1.6f;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Suit", meta = (Units = "Celsius"))
	float ComfortMinC = -20.0f;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Suit", meta = (Units = "Celsius"))
	float ComfortMaxC = 45.0f;

	/** Depth the suit is rated for under water; the HUD warns past 80%. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Suit", meta = (Units = "m"))
	float SuitMaxDepth = 300.0f;

	// --- Swimming (physics in AVCore Pure/AVWater.h) ---------------------------------------

	/** Cruise speed with full input (a strong swimmer in a suit). */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Swim", meta = (Units = "cm/s"))
	float SwimSpeed = 160.0f;

	/** Sprint: the suit's hydro-jets. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Swim", meta = (Units = "cm/s"))
	float SwimSprintSpeed = 320.0f;

	/** Body + suit. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Swim", meta = (Units = "kg"))
	float DiverMass = 95.0f;

	/** Air in lungs and suit at the surface; it compresses with depth (Boyle), so you sink deeper down. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Swim", meta = (ToolTip = "Litres (UE has no litre unit)"))
	float DiverGasLitres = 10.0f;

	/** Depth of sea water at which the diver neither rises nor sinks; deeper you free-fall. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Swim", meta = (Units = "m"))
	float NeutralDepth = 12.0f;

	/** Start swimming when the water stands this high over the feet (chest deep). */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Swim", meta = (Units = "cm"))
	float SwimEnterWadeDepth = 125.0f;

	/** Stand up again (with a floor under the feet) below this. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Swim", meta = (Units = "cm"))
	float SwimExitWadeDepth = 105.0f;

	/** Highest bank above the water you can pull yourself onto. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Swim", meta = (Units = "cm"))
	float SwimLedgeClimbHeight = 110.0f;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Swim")
	float SwimO2Multiplier = 1.3f;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Swim")
	float SwimSprintO2Multiplier = 2.0f;

	AV::Player::SuitParams MakeSuitParams() const;
	AV::Water::DiverParams MakeDiverParams() const;
	AV::Water::SwimModeParams MakeSwimModeParams() const;
};
