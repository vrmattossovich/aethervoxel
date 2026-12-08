// Copyright AetherVoxel. All rights reserved.
//
// UAVAircraftSpec — everything that makes one aircraft type fly the way it does, as a data asset.
// Defaults are the light sport plane from AV::Flight::MakeLightSportSpec (the placeholder
// airframe AAVAircraft builds). ToPure() turns it into the engine-free AV::Flight::AircraftSpec
// the simulation runs on. Units: SI, metres, body axes X forward, Y right, Z up from the centre
// of mass. Angles in degrees here, radians in the pure layer.

#pragma once

#include "CoreMinimal.h"
#include "Engine/DataAsset.h"
#include "Pure/AVFlightModel.h"
#include "AVAircraftSpec.generated.h"

UENUM(BlueprintType)
enum class EAVContactKind : uint8
{
	Gear,
	Hull,
};

/** One landing-gear leg or hull skid point (see AV::Flight::ContactSpec). */
USTRUCT(BlueprintType)
struct AVFLIGHT_API FAVContactPoint
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Contact") EAVContactKind Kind = EAVContactKind::Gear;
	/** Ray start, metres from the centre of mass, body axes. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Contact") FVector Attach = FVector(0, 0, -0.5);
	/** Ray direction, body axes (normalised on use). */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Contact") FVector Direction = FVector(0, 0, -1);
	/** Strut travel + wheel radius (gear) or skid depth (hull), metres. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Contact", meta = (ClampMin = "0.01")) double Length = 0.8;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Contact", meta = (ClampMin = "0")) double WheelRadius = 0.25;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Contact", meta = (ClampMin = "1")) double Stiffness = 40000.0;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Contact", meta = (ClampMin = "0")) double Damping = 5000.0;
	/** Extension (rebound) damping as a multiple of Damping: oleo struts meter rebound harder. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Contact", meta = (ClampMin = "0")) double ReboundDampingScale = 2.5;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Contact", meta = (ClampMin = "0")) double MaxCompression = 0.3;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Contact", meta = (ClampMin = "0")) double RollingFriction = 0.02;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Contact", meta = (ClampMin = "0")) double BrakeFriction = 0.7;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Contact", meta = (ClampMin = "0")) double LateralFriction = 0.9;
	/** Closing speed (m/s) that breaks this point on contact. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Contact", meta = (ClampMin = "0")) double CrashSpeed = 6.0;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Contact") bool bSteerable = false;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Contact") bool bBraked = false;

	static FAVContactPoint FromPure(const AV::Flight::ContactSpec& C);
	AV::Flight::ContactSpec ToPure() const;
};

UCLASS(BlueprintType)
class AVFLIGHT_API UAVAircraftSpec : public UPrimaryDataAsset
{
	GENERATED_BODY()

public:
	UAVAircraftSpec();

	/** The pure spec the simulation runs on. */
	AV::Flight::AircraftSpec ToPure() const;

	// --- Mass and geometry ---------------------------------------------------------------------

	/** Airframe + pilot, kg. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Mass", meta = (ClampMin = "10")) double EmptyMass;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Mass", meta = (ClampMin = "0")) double FuelCapacity;
	/** Principal moments of inertia about body X (roll), Y (pitch), Z (yaw), kg·m². */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Mass") FVector Inertia;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Wing", meta = (ClampMin = "0.1")) double WingArea;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Wing", meta = (ClampMin = "0.1")) double Span;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Wing", meta = (ClampMin = "0.1")) double Chord;

	// --- Aerodynamics ---------------------------------------------------------------------------

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Aero|Lift") double CLalpha;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Aero|Lift") double ZeroLiftAngleDeg;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Aero|Lift") double StallAngleDeg;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Aero|Drag") double CD0;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Aero|Drag") double OswaldEfficiency;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Aero|Drag") double GearCD;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Aero|Pitch") double Cm0;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Aero|Pitch") double CmAlpha;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Aero|Pitch") double CmQ;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Aero|Pitch") double CmElevator;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Aero|Roll") double ClBeta;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Aero|Roll") double ClP;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Aero|Roll") double ClAileron;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Aero|Yaw") double CYbeta;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Aero|Yaw") double CnBeta;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Aero|Yaw") double CnR;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Aero|Yaw") double CnRudder;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Aero|Surfaces") double MaxElevatorDeg;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Aero|Surfaces") double MaxAileronDeg;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Aero|Surfaces") double MaxRudderDeg;

	// --- Propulsion -----------------------------------------------------------------------------

	/** Sea-level static thrust, N. Scales with (rho / 1.225)^DensityExponent, so it depends on the planet. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Engine", meta = (ClampMin = "0")) double StaticThrust;
	/** Airspeed (m/s) where propeller thrust falls to zero. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Engine", meta = (ClampMin = "1")) double ThrustZeroSpeed;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Engine", meta = (ClampMin = "0")) double DensityExponent;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Engine", meta = (ClampMin = "0.01")) double SpoolTime;
	/** kg/s at full throttle, sea level. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Engine", meta = (ClampMin = "0")) double FuelBurnAtFull;
	/** Reaction-control torque about body X, Y, Z (N·m), active where the air is too thin for the surfaces. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Engine") FVector RcsTorque;

	// --- Fly-by-wire ----------------------------------------------------------------------------

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "FlyByWire") double MaxRollRateDeg;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "FlyByWire") double MaxPitchRateDeg;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "FlyByWire") double PitchUpLimitDeg;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "FlyByWire") double BankLimitDeg;

	// --- Ground -----------------------------------------------------------------------------------

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Ground") double MaxSteerAngleDeg;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Ground", meta = (ClampMin = "0.1")) double GearTransitTime;
	/** Landing gear legs first (the placeholder airframe draws wheels for the first three), then hull points. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Ground") TArray<FAVContactPoint> Contacts;
};
