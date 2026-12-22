// Copyright AetherVoxel. All rights reserved.
//
// AVCoreTypes.h — Unreal-side data shared across the contracts.
//
// Position convention used by every contract:
//   * "Engine" positions are Unreal world space (cm), valid only for the current active frame
//     and rebase origin. Gameplay code uses these.
//   * "FrameLocal" positions are metres in the active body's rotating frame and never change
//     when the origin is rebased. World generation and persistence use these.
// UAVFrameSubsystem converts between them.

#pragma once

#include "CoreMinimal.h"
#include "AVCoreTypes.generated.h"

/** One voxel sample. Distance < 0 is solid, > 0 is air (metres). */
USTRUCT(BlueprintType)
struct AVCORE_API FAVVoxelSample
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Voxel")
	float Distance = 1.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Voxel")
	uint8 Material = 0;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Voxel")
	uint8 SecondaryMaterial = 0;

	/** 0..255 weight of SecondaryMaterial. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Voxel")
	uint8 Blend = 0;
};

/** Local environment at a point. Produced by IAVEnvironmentQuery. */
USTRUCT(BlueprintType)
struct AVCORE_API FAVEnvironmentSample
{
	GENERATED_BODY()

	/** Body whose frame this sample was taken in. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Environment")
	FName BodyId;

	/** Gravity acceleration in engine axes, cm/s^2 (Unreal units). Zero in deep space. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Environment")
	FVector Gravity = FVector::ZeroVector;

	/** Air velocity relative to the body surface, engine axes, cm/s. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Environment")
	FVector Wind = FVector::ZeroVector;

	/** kg/m^3. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Environment")
	double AirDensity = 0.0;

	/** Pa. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Environment")
	double Pressure = 0.0;

	/** K. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Environment")
	double Temperature = 0.0;

	/** Metres above the body's mean radius. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Environment")
	double Altitude = 0.0;
};

/** What the streaming director needs from anything that wants terrain around it. */
USTRUCT(BlueprintType)
struct AVCORE_API FAVStreamingFocusInfo
{
	GENERATED_BODY()

	UPROPERTY(BlueprintReadWrite, Category = "AetherVoxel|Streaming")
	FVector EnginePosition = FVector::ZeroVector;

	/** cm/s, engine axes. Drives velocity look-ahead. */
	UPROPERTY(BlueprintReadWrite, Category = "AetherVoxel|Streaming")
	FVector Velocity = FVector::ZeroVector;

	/** Seconds of predicted travel to pre-stream (2..5 s for aircraft, ~0.5 s on foot). */
	UPROPERTY(BlueprintReadWrite, Category = "AetherVoxel|Streaming")
	float LookAheadSeconds = 0.5f;

	/** Relative weight when several foci compete for the budget. */
	UPROPERTY(BlueprintReadWrite, Category = "AetherVoxel|Streaming")
	float Priority = 1.0f;

	/** Whether this focus needs collision (physics bodies) or only visuals (cameras). */
	UPROPERTY(BlueprintReadWrite, Category = "AetherVoxel|Streaming")
	bool bNeedsCollision = true;
};

/** Published flight state. AVFlight fills it; AVUI and AVAudio read it. */
USTRUCT(BlueprintType)
struct AVCORE_API FAVCockpitState
{
	GENERATED_BODY()

	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Cockpit") double UniversalTime = 0.0;
	/** m/s, true airspeed relative to the local air mass. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Cockpit") double TrueAirspeed = 0.0;
	/** m/s, speed in the active body frame. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Cockpit") double GroundSpeed = 0.0;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Cockpit") double AltitudeASL = 0.0;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Cockpit") double AltitudeAGL = 0.0;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Cockpit") double VerticalSpeed = 0.0;
	/** Attitude relative to the local horizon (up = away from body centre). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Cockpit") FRotator HorizonAttitude = FRotator::ZeroRotator;
	/** Radians. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Cockpit") float AngleOfAttack = 0.0f;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Cockpit") float LoadFactorG = 1.0f;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Cockpit") float Throttle01 = 0.0f;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Cockpit") float Fuel01 = 1.0f;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Cockpit") bool bGearDown = true;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Cockpit") bool bStallWarning = false;
	/** 1 = fully sealed cabin, 0 = canopy open / breached. Drives audio muffling. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Cockpit") float CabinSeal01 = 1.0f;
	/** Re-entry heating 0..1, drives plasma VFX and radio blackout. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Cockpit") float Heating01 = 0.0f;

	// Hull and outside air (pressure hulls: the gas-giant saucer; aircraft leave the defaults).
	/** Pa outside the hull. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Cockpit") double ExternalPressure = 0.0;
	/** K outside the hull (0 = vacuum). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Cockpit") double ExternalTemperature = 0.0;
	/** Structural integrity 1 = intact, 0 = failed. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Cockpit") float HullIntegrity01 = 1.0f;
	/** Worst of the hull's limits in use (pressure, heat, dynamic pressure, g): 1 = at the limit. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Cockpit") float HullStress01 = 0.0f;

	// --- Avionics (WS8 instruments). Defaults describe "no data", so older publishers stay valid. ---

	/** Enough dynamic pressure on the vane for AoA and stall speed to mean anything. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Cockpit") bool bAirData = true;
	/** m/s, 1 g stall speed at the current density, mass and flaps; 0 = unknown / no air. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Cockpit") float StallSpeed = 0.0f;
	/** m/s, never-exceed speed; 0 = unknown. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Cockpit") float NeverExceedSpeed = 0.0f;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Cockpit") float Mach = 0.0f;
	/** kg/m^3 outside. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Cockpit") float AirDensity = 0.0f;
	/** Engine spool 0..1 (N1-style), drive spool 0..1. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Cockpit") float EngineSpool01 = 0.0f;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Cockpit") float DriveSpool01 = 0.0f;
	/** 0..1 share of attitude control done by reaction thrusters (thin air / vacuum). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Cockpit") float RcsAuthority01 = 0.0f;
	/** 0..1 gear extension (in transit between 0 and 1). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Cockpit") float GearExtension01 = 1.0f;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Cockpit") int32 FlapStage = 0;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Cockpit") int32 MaxFlapStage = 0;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Cockpit") bool bEngineOn = false;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Cockpit") bool bDriveArmed = false;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Cockpit") bool bParkingBrake = false;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Cockpit") bool bLandingLight = false;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Cockpit") bool bOnGround = false;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Cockpit") bool bCrashed = false;
	/** Fly-by-wire mode as the pilot reads it ("ASSIST", "STAB", "DIRECT"). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Cockpit") FString AssistMode;

	// --- What this vehicle has, so shared instruments and alerts adapt (defaults = an aircraft). ---

	/** The pilot's camera is outside the vehicle (chase view): AVUI shows its flight strip then. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Cockpit") bool bExternalView = false;
	/** An engine that can be shut down (ENGINE OFF caution, THR readout). Saucers: false. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Cockpit") bool bHasEngine = true;
	/** Fuel01 is fuel (FUEL alerts). False when the vehicle uses Fuel01 for something else. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Cockpit") bool bHasFuel = true;
	/** Retractable gear or legs (GEAR readout and caution). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Cockpit") bool bHasGear = true;
	/** AltitudeAGL is measured (false: no ground in range, e.g. inside a gas giant). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Cockpit") bool bAglValid = true;

	// --- Wormhole jump (the saucer; 0 = none). The same channels drive the picture and AVAudio. ---

	/** Mouth charge 0..1, ring swirl (turns/s), camera shake 0..1, tunnel 0..1, white-out 0..1. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Cockpit") float WormholeGlow01 = 0.0f;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Cockpit") float WormholeSwirl = 0.0f;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Cockpit") float WormholeShake01 = 0.0f;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Cockpit") float WormholeTunnel01 = 0.0f;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Cockpit") float WormholeFlash01 = 0.0f;
};

UENUM(BlueprintType)
enum class EAVAcousticSpace : uint8
{
	/** Suit/helmet radio; the only path audible in vacuum. */
	Helmet,
	/** Inside a vehicle cabin. */
	Cockpit,
	/** Unenclosed, in an atmosphere. */
	OpenAir,
	/** Ears under water: airborne sound barely crosses the surface; water carries the rest. */
	Underwater,
};

/** Where and how the listener hears the world. Produced by AVPlayer/AVFlight, read by AVAudio. */
USTRUCT(BlueprintType)
struct AVCORE_API FAVListenerContext
{
	GENERATED_BODY()

	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Audio") EAVAcousticSpace Space = EAVAcousticSpace::OpenAir;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Audio") float CabinSeal01 = 0.0f;
	/** kg/m^3 outside the listener; 0 = vacuum. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Audio") float ExternalAirDensity = 1.225f;
	/** cm/s, engine axes, for Doppler. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Audio") FVector Velocity = FVector::ZeroVector;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Audio") bool bRadioBlackout = false;
};

UENUM(BlueprintType)
enum class EAVInteractionPhase : uint8
{
	Pressed,
	Held,
	Released,
	Cancelled,
};
