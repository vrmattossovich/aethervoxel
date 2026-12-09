// Copyright AetherVoxel. All rights reserved.
//
// Orbital travel contracts between AVOrbital (WS6) and whatever flies (AVFlight today, ships later).
//
//   IAVOrbitalVehicle     implemented by a vehicle (AAVAircraft). Lets AVOrbital read and set its
//                         frame-local state and take over its motion while time warp runs it on
//                         rails or the cruise drive moves it. The vehicle keeps everything else
//                         (cockpit, input, contacts) and simply skips its own integration while
//                         externally controlled, re-seeding from the state AVOrbital wrote.
//   IAVOrbitalNavigation  service registered by AVOrbital: the orbit readout and the travel
//                         commands (warp, cruise drive, autopilot, nav target) for input and UI.
//   FAVOrbitalStateEvent  published by AVOrbital once per frame for the focus: HUD (WS8), radio
//                         blackout and re-entry sound (WS7), plasma glow (WS3).
//
// Units: SI (m, s, m/s). Positions/velocities in FAVVehicleKinematics are FRAME-LOCAL: metres in
// the active body's rotating frame, origin at the body centre (the same numbers AVFlight's
// simulation state holds), so nothing is lost to engine-space rounding or rebasing.

#pragma once

#include "CoreMinimal.h"
#include "UObject/Interface.h"
#include "Pure/AVMath.h"
#include "AVOrbitalTravel.generated.h"

/** Who moves the vehicle right now. */
UENUM(BlueprintType)
enum class EAVExternalControl : uint8
{
	None,    // the vehicle's own physics
	Rails,   // time warp: Kepler propagation by AVOrbital
	Cruise,  // cruise drive: kinematic motion by AVOrbital
};

/** Frame-local kinematic state of a vehicle (see header comment). */
struct FAVVehicleKinematics
{
	AV::DVec3 Position;          // m, active frame
	AV::DVec3 Velocity;          // m/s, relative to the rotating frame
	AV::DQuat Orientation;       // body -> frame (body X forward, Y right, Z up)
	AV::DVec3 AngularVelocity;   // rad/s, body axes
};

/** What AVOrbital needs to know to decide warp, cruise and heating. */
struct FAVVehicleStatus
{
	bool bPiloted = false;
	bool bGrounded = false;      // any contact with the ground
	bool bCrashed = false;
	bool bThrusting = false;     // any engine/drive producing thrust now (no rails while true)
	double Throttle01 = 0.0;     // pilot's throttle, used as the cruise throttle
	double MaxVacuumAccel = 0.0; // m/s^2 the vehicle can make in vacuum (0 = cannot leave the air)
	double NoseRadius = 0.5;     // m, for entry heating
};

/** The orbit readout for the focus vehicle (or the walking player). */
USTRUCT(BlueprintType)
struct AVCORE_API FAVOrbitalState
{
	GENERATED_BODY()

	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Orbit") FName BodyId;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Orbit") double UniversalTime = 0.0;
	/** m above the body's mean radius. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Orbit") double Altitude = 0.0;
	/** m/s, non-rotating (orbital) speed. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Orbit") double OrbitalSpeed = 0.0;
	/** m/s relative to the rotating surface. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Orbit") double SurfaceSpeed = 0.0;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Orbit") double VerticalSpeed = 0.0;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Orbit") bool bClosedOrbit = false;
	/** Altitudes (m above the mean radius). Apoapsis is -1 on an escape trajectory. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Orbit") double ApoapsisAltitude = -1.0;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Orbit") double PeriapsisAltitude = 0.0;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Orbit") double Eccentricity = 0.0;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Orbit") double InclinationDeg = 0.0;
	/** s; 0 when open. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Orbit") double Period = 0.0;
	/** s; negative when there is none ahead. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Orbit") double TimeToApoapsis = -1.0;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Orbit") double TimeToPeriapsis = -1.0;
	/** Next trajectory event: "SOI exit", "SOI entry", "Atmosphere", "Impact" or empty. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Orbit") FString NextEvent;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Orbit") FName NextEventBody;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Orbit") double TimeToNextEvent = -1.0;

	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Orbit") double AtmosphereTopAltitude = 0.0;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Orbit") bool bInAtmosphere = false;
	/** W/m^2 at the nose (Sutton-Graves). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Orbit") double HeatFlux = 0.0;
	/** 0..1 plasma glow intensity. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Orbit") double Plasma01 = 0.0;
	/** Plasma sheath: radio reception drops out (AVAudio). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Orbit") bool bRadioBlackout = false;

	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Orbit") double Warp = 1.0;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Orbit") double RequestedWarp = 1.0;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Orbit") bool bOnRails = false;
	/** Why the warp is lower than requested (empty when it is not). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Orbit") FString WarpLimit;

	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Orbit") bool bCruise = false;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Orbit") double CruiseSpeed = 0.0;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Orbit") bool bCruiseAvailable = false;

	/** Selected navigation target (cruise destination, autopilot target). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Orbit") FName NavTarget;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Orbit") double NavTargetDistance = 0.0;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Orbit") FString AutopilotStatus;
};

/** Published by AVOrbital every frame for the focus. */
USTRUCT(BlueprintType)
struct AVCORE_API FAVOrbitalStateEvent
{
	GENERATED_BODY()

	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Orbit") FAVOrbitalState State;
};

UINTERFACE(MinimalAPI, meta = (CannotImplementInterfaceInBlueprint))
class UAVOrbitalVehicle : public UInterface
{
	GENERATED_BODY()
};

class AVCORE_API IAVOrbitalVehicle
{
	GENERATED_BODY()

public:
	/** Current frame-local state. False if the vehicle cannot report one (not initialised). */
	virtual bool GetOrbitalKinematics(FAVVehicleKinematics& Out) const = 0;

	/** Teleport to a frame-local state and re-seed the vehicle's simulation from it. */
	virtual void SetOrbitalKinematics(const FAVVehicleKinematics& In) = 0;

	/** Hand motion to AVOrbital (Rails, Cruise) or take it back (None). */
	virtual void SetExternalControl(EAVExternalControl Mode) = 0;
	virtual EAVExternalControl GetExternalControl() const = 0;

	virtual FAVVehicleStatus GetVehicleStatus() const = 0;
};

UINTERFACE(MinimalAPI, meta = (CannotImplementInterfaceInBlueprint))
class UAVOrbitalNavigation : public UInterface
{
	GENERATED_BODY()
};

class AVCORE_API IAVOrbitalNavigation
{
	GENERATED_BODY()

public:
	virtual const FAVOrbitalState& GetOrbitalState() const = 0;

	/** One time-warp level up (+1) or down (-1): 1, 2, 4 (physics), 10 ... 100000 (rails). */
	virtual void StepWarp(int32 Direction) = 0;
	virtual void SetRequestedWarp(double Warp) = 0;

	/** Engage or leave the cruise drive (towards the nav target if one is set, else along the nose). */
	virtual bool ToggleCruise() = 0;

	/** Select the next body as navigation target (cycles through every body, then none). */
	virtual FName CycleNavTarget() = 0;
	virtual void SetNavTarget(FName BodyId) = 0;

	/**
	 * Fly to an orbit around BodyId: rails autopilot for planet <-> moon, cruise drive with
	 * arrival drop-out for anything else. False (with a log line) if it cannot start.
	 */
	virtual bool StartAutopilot(FName BodyId, double ArrivalAltitude) = 0;
	virtual void StopAutopilot() = 0;

	/**
	 * Wormhole jump (the saucer's): move the focus vehicle at once to a point in front of BodyId, on
	 * its day side, at rest in its rotating frame and facing it (AV::Orbital::PlanJumpArrival). Stops
	 * the autopilot, rails and cruise first. False with a reason in OutMessage if it cannot.
	 */
	virtual bool JumpTo(FName BodyId, FString& OutMessage)
	{
		OutMessage = TEXT("No orbital navigation service.");
		return false;
	}
};
