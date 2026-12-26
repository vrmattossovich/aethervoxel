// Copyright AetherVoxel. All rights reserved.
//
// AVSaucerModel.h — the gas-giant flying saucer: flight model, hull limits and environmental
// protection. Engine-free, double precision, metres, the same frame and axis rules as
// AVFlightModel.h (frame-local rotating-body metres, body X forward / Y right / Z up, the DQuat
// algebra for angular velocity), and the same contact solver for its landing legs.
//
// The craft
//   A 14 m lenticular hull, 15.5 t, with a field lift drive along body +Z (works in any air and in
//   vacuum, 2 g at 11 m/s²), translation thrusters in the disc plane, and gyros for attitude. It has
//   no wings: an axisymmetric disc in a flow gives lift and drag by its incidence (the angle between
//   the airflow and the disc plane), whatever the heading, and a pitching moment that is unstable
//   (the centre of pressure sits ahead of the centre), which the fly-by-wire tames.
//
// Forces (per fixed step; same integrator and pseudo-forces as the aircraft):
//   a = (F_aero + F_drive + F_buoyancy + F_contacts)/m + g − 2Ω×v − Ω×(Ω×r)
//   Aero   q̄ = ½ρV²,  S = πr²,  α = incidence = atan2(−v_z, |v_xy|) in body axes (air-relative)
//          CL = (1−σ) CLα α + σ · 2 sin α |sin α| cos α
//          CD = CD0 + (1−σ) CL²/(π e AR) + σ · CDn sin² α + wave drag(M)   (AR = 4/π for a disc)
//          Cm = Cmα α (destabilising) about the axis that raises the leading edge; rate damping
//          ∝ q̄ S D (D/2V) ω.
//   Buoyancy  F = ρ V_hull |g|, against gravity: negligible at the cloud deck (0.5 t of 15.5 t),
//             a third of the weight at 120 bar — the deep air holds the hull up.
//   Drive  lift along body Z (0..MaxLift) + disc-plane translation (|F| ≤ MaxLateral), each with a
//          first-order spool lag; gyros give torque up to MaxTorque on every axis.
//
// Fly-by-wire modes (SaucerAssist):
//   Station  stick = horizontal velocity over the ground (frame), collective = climb rate, centred
//            collective holds altitude. Gravity, buoyancy, pseudo-forces and the aero force are fed
//            forward, PI loops trim the rest, and the disc tilts into the commanded acceleration
//            (up to 20°). Holds position against wind as far as the thrust allows.
//   Drift    the same, but velocities are relative to the mean wind: the saucer rides the jet
//            stream (the natural way to cross a gas giant) and only gusts rock it.
//   Direct   stick = attitude rates through the gyros, collective = lift drive throttle.
//   Vector   point and go: the stick turns the saucer (rates through the gyros, wings auto-level),
//            and the speed setpoint (0.1 m/s .. 12.5 km/s, 45,000 km/h) is flown along the nose by
//            the inertial field drive. Setpoint 0 holds the saucer at a fixed point of the frame:
//            hovering over a planet, in a jet stream, or in space ("in the ether").
//   In vacuum (|g| tiny) Station and Drift become body-axis translation commands.
//
// Inertial field drive (Vector mode, VectorSpec)
//   A field that accelerates every mass element of the craft alike, up to 500 m/s², the way gravity
//   does. Crew and structure are in free fall inside it, so it loads neither (the load factor and
//   the hull's g-stress see only aero, buoyancy, lift-drive and contact forces). It cancels gravity,
//   the frame's pseudo-forces, buoyancy and the aero force, and flies a velocity loop:
//     a_cmd = Kv (v_cmd − v) + ∫,  |a_cmd| ≤ a_max;   a_field = a_cmd − g − a_pseudo − (F_aero + F_buoy)/m
//   v_cmd = nose × min(setpoint, envelope), or Kp (r_hold − r) when holding. Turn rates are capped
//   at TurnAuthority · a_max / |v| so the velocity can always follow the nose (2.7°/s at 30,000 km/h).
//   Envelope protection (on by default, VectorEnvelope) keeps the setpoint where the hull survives:
//     drag load         ½ρv² S C_D(M) k_sheath / m ≤ f_n n_max g0  (the skin carries the drag: the
//                       field pushes the mass, the air pushes back on the hull — 8 g limit)
//     dynamic pressure  v ≤ sqrt(2 f_q q̄_max / (ρ k_sheath))
//     entry heating     Sutton–Graves flux on the nose ≤ f_h × the cooling power
//     terrain           v ≤ 150 m/s + 3 /s × height above the ground (streaming and reaction time)
//   The first three are limits on the speed through the air, the setpoint is speed over the frame, so
//   the headwind comes off them (a tailwind adds): near Mach 1 the drag is so steep that 10 m/s of
//   headwind take the load from 0.8 to 1.3 of the limit. Wind across the disc counts as well: the
//   incidence it makes is lift the hull carries on top of the drag. Both are held peaks (they rise at
//   once and fall over WindMemory), so gusts do not find the saucer at the edge.
//   Turning, the velocity is led round with the nose (a = ω × v), and the pitch rate is held back as
//   the incidence nears what the hull can still carry on top of the drag (AllowedIncidence): 12° at
//   300 m/s in thick air is twice the g limit. The same holds where the flare bends the path away from
//   the nose: diving at the ground, the speed comes down with the angle between the two.
//   The shield's field sheath parts the flow: with the shield on the aero force and q̄ load fall to
//   AeroFactor (30 %). So 30,000 km/h is open above ~85 km of a home-like atmosphere with the shield
//   on and anywhere in space; low in thick air the drag load keeps it near Mach 1.
//
// Hull & protection (HullModel / StepHull):
//   pressure  s_p = (P_ext − P_cabin) / (P_rated − P_cabin); the pressure shield multiplies P_rated
//   heat      skin: C dT/dt = h A (T_gas − T) + q_entry A_nose − cooling;  h = 4 (ρ V)^0.8 + 2 √ρ
//             (forced + natural convection); the shield also cuts h by ThermalShieldFactor.
//             Entry: Sutton–Graves q = k √(ρ/r_n) V³.
//   structure s_q = q̄ / q̄_max,  s_n = |n| / n_max
//   Integrity falls at 0.08 (s−1) + 0.5 (s−1)² per second for each stress above 1, together at most
//   MaxWearRate (a full hull lasts 7 s at worst: time to read the warning and slow down); s_p ≥ 1.3 or
//   integrity 0 destroys the craft (implosion / breach). Below 35 % integrity the cabin leaks.
//   Shield energy drains while the shield is on and recharges while it is off.

#pragma once

#include "Pure/AVFlightModel.h"

#include <cmath>
#include <cstdint>

namespace AV::Saucer
{
	using AV::Flight::Clamp;
	using AV::Flight::ContactKind;
	using AV::Flight::ContactSpec;
	using AV::Flight::ContactState;
	using AV::Flight::IGroundQuery;
	using AV::Flight::MaxContacts;
	using AV::Flight::DegToRad;
	using AV::Flight::RadToDeg;
	using AV::Flight::StandardGravity;

	constexpr double StefanBoltzmann = 5.670374419e-8;
	constexpr double SuttonGravesK = 1.7415e-4; // W/m^2 (kg/m^3)^-1/2 (m/s)^-3 m^1/2

	// --- Specification ----------------------------------------------------------------------------

	struct SaucerAeroSpec
	{
		double CLalpha = 1.83;                 // per rad: low aspect ratio (AR = 4/π) disc
		double AlphaStall = 32.0 * DegToRad;   // low-AR planforms stall late
		double StallBlendWidth = 4.0 * DegToRad;
		double CD0 = 0.045;                    // edge-on lenticular section
		double CDNormal = 1.17;                // broadside flat disc
		double OswaldEfficiency = 0.9;
		double CmAlpha = 0.03;                 // + = unstable (centre of pressure ahead of the CG; the dome and reflexed rim keep it small)
		double DampingCoeff = 1.2;             // rate damping, per normalised rate (ω D / 2V)
		double CriticalMach = 0.62;
		double WaveDragMax = 0.4;
	};

	struct DriveSpec
	{
		double MaxLift = 340000.0;             // N along body +Z: 2.0 g at the CloudGiant's 11 m/s², 2.2 g at home
		double ReverseFraction = 0.6;          // the field drive also pushes down (sinking through dense air)
		double MaxLateral = 95000.0;           // N in the disc plane (translation thrusters)
		double SpoolTime = 0.35;               // s
		DVec3 MaxTorque{600000.0, 600000.0, 400000.0}; // N·m gyros + field vanes, body X, Y, Z
	};

	struct HullSpec
	{
		double Volume = 300.0;                 // m^3 displaced (buoyancy)
		double WettedArea = 340.0;             // m^2 outer skin
		double NoseArea = 30.0;                // m^2 that sees stagnation heating on entry
		double NoseRadius = 7.0;               // m, the rim's effective bluntness for entry heating
		double CabinPressure = 101325.0;       // Pa
		double PressureRating = 1.2e7;         // Pa outside that the hull is built for (120 bar)
		double ImplosionStress = 1.3;          // s_p at which the hull fails at once
		double MaxSkinTemperature = 620.0;     // K, ceramic-matrix outer skin
		double SkinHeatCapacity = 6.0e6;       // J/K: outer skin + phase-change heat sink
		double CoolingPower = 1.5e6;           // W the active thermal regulation can reject
		double CoolingSetpoint = 300.0;        // K it holds the skin at when it can
		double SkinEmissivity = 0.8;
		double MaxQbar = 3.0e5;                // Pa structural dynamic pressure
		double MaxLoadFactor = 8.0;            // g
		double MaxWearRate = 0.15;             // 1/s of integrity, however far past the limits
		double LeakBelowIntegrity = 0.35;
		double LeakRate = 0.25;                // 1/s fraction of the pressure difference
	};

	struct ShieldSpec
	{
		double PressureFactor = 1.6;           // pressure rating multiplier while on (120 -> 192 bar)
		double ThermalFactor = 0.25;           // convective heat transfer multiplier while on
		double Capacity = 9.0e8;               // J
		double Drain = 1.5e6;                  // W while on (10 min from full)
		double Recharge = 5.0e5;               // W while off (~20 min to full)
		double AeroFactor = 0.3;               // field sheath: aero force and q̄ load multiplier while on
		// An emptied shield trips: it stays off until the pilot switches it off and on again.
	};

	struct FbwSpec
	{
		double MaxSpeed = 120.0;               // m/s at full stick, horizontal
		double MaxClimb = 40.0;                // m/s at full collective (dense deep air caps it lower)
		double MaxAccel = 7.0;                 // m/s^2 horizontal command
		double MaxVertAccel = 9.0;             // m/s^2 vertical command
		double MaxTilt = 20.0 * DegToRad;      // disc tilt into the commanded acceleration
		double TiltFadeQbar = 800.0;           // Pa: above this the disc stays edge-on to the air (tilt fades as 1/q̄)
		double Kv = 1.1, Ki = 0.25;            // horizontal velocity loop (1/s, 1/s^2)
		double Kvz = 1.6, Kiz = 0.6;           // vertical velocity loop
		double KAlt = 0.5;                     // 1/s altitude hold
		double DriftAltitudeFactor = 0.1;      // Drift: altitude hold this much softer (rides updrafts)
		double TouchdownSink = 1.2;            // m/s: descent limit at the ground (radar altitude flare)
		double FlareGain = 0.45;               // 1/s: descent limit grows by this per metre of height
		double FlareBrakeFraction = 0.5;       // of MaxVertAccel: the flare never asks for more braking than this
		double AttKp = 9.0, AttKd = 5.0;       // attitude loop (rad/s^2 per rad, per rad/s); aero moment fed forward
		double MaxRollPitchRate = 45.0 * DegToRad; // Direct mode
		double MaxYawRate = 40.0 * DegToRad;
		double YawKd = 3.0;
		double HeadingKp = 2.0;
	};

	/**
	 * Radar-altitude flare: the fastest descent allowed at Agl metres above the ground (m/s, > 0).
	 * Linear near the ground (TouchdownSink + FlareGain * Agl: an exponential approach), but never
	 * faster than a stop within the height left at FlareBrakeFraction of the vertical acceleration.
	 * Following the linear floor alone needs FlareGain * |Vz| of braking: 18 m/s^2 at full collective
	 * down (40 m/s), twice what the loop can give, so the saucer reached the ground at ~20 m/s.
	 */
	inline double FlareSinkLimit(const FbwSpec& F, double Agl)
	{
		const double H = Agl > 0.0 ? Agl : 0.0;
		const double Linear = F.TouchdownSink + F.FlareGain * H;
		const double Brake = F.FlareBrakeFraction * F.MaxVertAccel;
		const double Stop = std::sqrt(F.TouchdownSink * F.TouchdownSink + 2.0 * Brake * H);
		return Linear < Stop ? Linear : Stop;
	}

	/** Vector mode and the inertial field drive (see header). */
	struct VectorSpec
	{
		double FieldMaxAccel = 500.0;          // m/s^2 the field can give every mass element (no load)
		double FieldSpoolTime = 0.25;          // s
		double MaxSpeed = 12500.0;             // m/s setpoint ceiling (45,000 km/h)
		double Kv = 2.0;                       // 1/s velocity loop
		double Ki = 0.3;                       // 1/s^2 integral trim
		double MaxIntegral = 3.0;              // m/s^2
		double KPos = 0.5;                     // 1/s position hold
		double MaxHoldSpeed = 25.0;            // m/s the hold may use to get back
		double CaptureSpeed = 1.0;             // m/s: below this with setpoint 0 the hold captures
		double MaxTurnRate = 50.0 * DegToRad;  // rad/s pitch/yaw at low speed
		double MaxRollRate = 90.0 * DegToRad;
		double TurnAuthority = 0.8;            // share of the field kept for turning the velocity
		double LevelGain = 2.0;                // 1/s wings-level with the roll stick centred
		double MinClearance = 8.0;             // m: moving, it keeps this far off the ground
		double ClearanceGain = 1.0;            // 1/s
		// Envelope protection.
		double LoadFraction = 0.8;             // of the hull's g limit for the drag load
		double QbarFraction = 0.8;             // of the hull's q̄ limit
		double HeatFraction = 0.7;             // of the cooling power for the nose's entry flux
		double TerrainSpeedBase = 150.0;       // m/s at the ground
		double TerrainSpeedPerMetre = 3.0;     // 1/s
		double WindMemory = 6.0;               // s a gust's headwind is remembered
		double TurnLoadFraction = 0.92;        // of the hull's g limit for drag and turning together
		double IncidenceGain = 4.0;            // 1/s: pitch rate per rad of incidence still free
		// Speed setpoint ladder (StepSpeedSetpoint).
		double SetpointDecade = 2.0;           // s of full input per x10
		double SetpointLinear = 1.0;           // m/s^2 at the bottom of the ladder (fine control)
	};

	struct SaucerSpec
	{
		double EmptyMass = 15500.0;            // kg incl. pilot
		DVec3 Inertia{190000.0, 190000.0, 360000.0}; // kg·m² (thin disc: Izz ≈ 2 Ixx)
		double Diameter = 14.0;                // m
		double Thickness = 3.4;                // m at the centre (hull) without the dome
		double LegTransitTime = 3.0;           // s up <-> down
		SaucerAeroSpec Aero;
		DriveSpec Drive;
		HullSpec Hull;
		ShieldSpec Shield;
		FbwSpec Fbw;
		VectorSpec Vector;
		ContactSpec Contacts[MaxContacts];
		int NumContacts = 0;

		double RefArea() const { return Pi * 0.25 * Diameter * Diameter; }
		double AspectRatio() const { return 4.0 / Pi; }
		bool AddContact(const ContactSpec& C)
		{
			if (NumContacts >= MaxContacts) { return false; }
			Contacts[NumContacts++] = C;
			return true;
		}
	};

	/**
	 * The default saucer: three landing legs at 4.3 m radius, rim skids every 60°, a belly pad and the
	 * top of the canopy dome. Geometry matches the hull AAVSaucer builds (AVSaucerHullMesh.h).
	 */
	inline SaucerSpec MakeGasGiantSaucerSpec(double DesignGravity = 9.81)
	{
		SaucerSpec S;
		const double Weight = S.EmptyMass * DesignGravity;
		const double Static = 0.10; // m sag per leg at home
		for (int I = 0; I < 3; ++I)
		{
			const double A = (I * 120.0) * DegToRad; // leg 0 straight ahead
			ContactSpec Leg;
			Leg.Kind = ContactKind::Gear;
			Leg.Attach = {4.3 * std::cos(A), 4.3 * std::sin(A), -1.0};
			Leg.Length = 1.35;                       // strut + pad: belly 1.0 m clear of flat ground
			Leg.WheelRadius = 0.0;                   // pads, not wheels
			Leg.Stiffness = AV::Flight::SpringForStaticLoad(Weight / 3.0, Static);
			Leg.Damping = AV::Flight::DampingForRatio(Leg.Stiffness, S.EmptyMass / 3.0, 0.8);
			Leg.ReboundDampingScale = 2.0;
			Leg.MaxCompression = 0.35;
			Leg.RollingFriction = 0.55;              // pads scrub, they do not roll
			Leg.BrakeFriction = 0.3;
			Leg.LateralFriction = 0.8;
			Leg.CrashSpeed = 5.0;
			Leg.bBraked = true;
			S.AddContact(Leg);
		}
		auto Hull = [&S, Weight](DVec3 Point, DVec3 Outward, double Depth)
		{
			ContactSpec H;
			H.Kind = ContactKind::Hull;
			H.Dir = Outward.Normalized();
			H.Attach = Point - H.Dir * Depth;
			H.Length = Depth;
			H.WheelRadius = 0.0;
			H.Stiffness = AV::Flight::SpringForStaticLoad(Weight, 0.05);
			H.Damping = AV::Flight::DampingForRatio(H.Stiffness, S.EmptyMass * 0.5, 0.9);
			H.MaxCompression = Depth;
			H.LateralFriction = 0.5;
			H.CrashSpeed = 6.0;
			S.AddContact(H);
		};
		const double Rim = 0.5 * S.Diameter;
		for (int I = 0; I < 6; ++I)
		{
			const double A = (30.0 + I * 60.0) * DegToRad;
			Hull({Rim * std::cos(A), Rim * std::sin(A), -0.05}, {std::cos(A), std::sin(A), -0.6}, 0.4);
		}
		Hull({0.0, 0.0, -0.5 * S.Thickness}, {0.0, 0.0, -1.0}, 0.4); // belly
		Hull({0.0, 0.0, 2.75}, {0.0, 0.0, 1.0}, 0.4);                 // canopy dome top
		return S;
	}

	// --- Runtime inputs and state ----------------------------------------------------------------

	enum class SaucerAssist : uint8_t
	{
		Station,  // velocity over the ground, altitude hold
		Drift,    // velocity relative to the mean wind (rides the jets)
		Direct,   // attitude rates + lift throttle
		Vector,   // point and go: speed setpoint along the nose, inertial field drive, position hold
	};

	struct SaucerControls
	{
		double Pitch = 0.0;       // -1..1, +1 = stick back (Station/Drift: move backward; Direct: nose up)
		double Roll = 0.0;        // -1..1, +1 = right
		double Yaw = 0.0;         // -1..1, +1 = nose right
		double Collective = 0.0;  // -1..1 held (Station/Drift: climb rate)
		double Throttle = 0.0;    // 0..1 lift drive throttle (Direct)
		double TargetSpeed = 0.0; // m/s along the nose (Vector); 0 = hold this point of the frame
		bool bEnvelope = true;    // Vector: keep the speed inside what the hull and the terrain allow
		bool bDriveOn = true;
		bool bLegsDown = true;
		bool bShield = false;
		SaucerAssist Assist = SaucerAssist::Station;
	};

	struct SaucerEnvironment
	{
		DVec3 Gravity;            // m/s^2
		DVec3 Wind;               // m/s, mean + turbulence
		DVec3 MeanWind;           // m/s, mean only (Drift mode reference)
		double Density = 0.0;     // kg/m^3
		double Pressure = 0.0;    // Pa
		double Temperature = 0.0; // K (0 = vacuum: radiative only)
		DVec3 FrameSpin;          // rad/s
		double GroundDistance = 1.0e9; // m from the leg pads down to the ground (radar altimeter); 1e9 = none
	};

	/** What caps the Vector speed now. */
	enum class SpeedLimit : uint8_t
	{
		Design,          // the drive's own ceiling (or protection off)
		DragLoad,        // the drag the structure carries (the field does not unload it)
		DynamicPressure,
		Heating,
		Terrain,
	};

	inline const char* SpeedLimitName(SpeedLimit L)
	{
		switch (L)
		{
		case SpeedLimit::DragLoad: return "DRAG";
		case SpeedLimit::DynamicPressure: return "Q";
		case SpeedLimit::Heating: return "HEAT";
		case SpeedLimit::Terrain: return "TERRAIN";
		default: return "MAX";
		}
	}

	enum class SaucerPhase : uint8_t
	{
		Parked,
		Grounded,
		Airborne,
		Destroyed,
	};

	enum class HullFailure : uint8_t
	{
		None,
		Implosion,   // pressure beyond the hull at once
		Breach,      // integrity worn to zero
		Impact,      // hit the ground or an obstacle too hard
	};

	inline const char* FailureName(HullFailure F)
	{
		switch (F)
		{
		case HullFailure::Implosion: return "HULL IMPLOSION";
		case HullFailure::Breach: return "HULL BREACH";
		case HullFailure::Impact: return "IMPACT";
		default: return "";
		}
	}

	/** Everything the hull feels, for instruments, audio (creaks) and tests. */
	struct HullState
	{
		double Integrity = 1.0;          // 0..1
		double SkinTemperature = 288.0;  // K
		double CabinPressure = 101325.0; // Pa
		double ShieldEnergy = 9.0e8;     // J
		bool bShieldActive = false;
		bool bShieldTripped = false;     // ran empty; re-arm by switching the shield off
		double PressureStress = 0.0;     // s_p
		double ThermalStress = 0.0;      // s_t
		double QbarStress = 0.0;         // s_q
		double LoadStress = 0.0;         // s_n
		double HeatFlux = 0.0;           // W into the skin (net, before cooling)
		double EntryHeatFlux = 0.0;      // W/m^2 at the nose
		HullFailure Failure = HullFailure::None;

		double MaxStress() const
		{
			double M = PressureStress;
			M = ThermalStress > M ? ThermalStress : M;
			M = QbarStress > M ? QbarStress : M;
			return LoadStress > M ? LoadStress : M;
		}
		/** Caution at 85 % of any limit, warning beyond it. */
		bool Caution() const { return MaxStress() > 0.85; }
		bool Warning() const { return MaxStress() > 1.0; }
	};

	struct SaucerAir
	{
		double Density = 0.0;
		double Pressure = 0.0;
		double Temperature = 0.0;
		double TrueAirspeed = 0.0;
		double Qbar = 0.0;
		double Mach = 0.0;
		double Incidence = 0.0;          // rad, flow from below +
		double CL = 0.0, CD = 0.0;
		double Buoyancy = 0.0;           // N
		double Lift = 0.0;               // N drive output along body Z
		DVec3 Lateral;                   // N drive output in the disc plane (body)
		DVec3 SpecificForceBody;         // m/s^2 felt
		double LoadFactor = 1.0;         // g, |specific force| / g0
	};

	struct SaucerState
	{
		DVec3 Position;
		DVec3 Velocity;
		DQuat Orientation;
		DVec3 AngularVelocity;
		double LiftSpool = 0.0;          // -ReverseFraction..1 actual lift output
		DVec3 LateralSpool;              // body X/Y actual translation thrust, N
		double LegExtension = 1.0;
		DVec3 VelocityIntegrator;        // frame m/s^2, horizontal + vertical PI trims
		double AltitudeRef = 0.0;        // m from the body centre (altitude hold)
		bool bAltitudeHold = false;
		DVec3 HeadingRef{1.0, 0.0, 0.0}; // frame: heading held with the yaw stick centred
		bool bHeadingHold = false;
		DVec3 FieldAccel;                // m/s^2 frame: inertial field drive output (Vector)
		DVec3 HoldPosition;              // frame: Vector position hold
		bool bPositionHold = false;
		double SpeedCap = 0.0;           // m/s: Vector envelope now (diagnostics, instruments)
		SpeedLimit SpeedCapReason = SpeedLimit::Design;
		double Headwind = 0.0;           // m/s along the nose, held peak (Vector envelope); negative = tailwind
		double Crosswind = 0.0;          // m/s across the disc (body Z), held peak
		double CommandedSpeed = 0.0;     // m/s: min(setpoint, envelope)
		ContactState Contacts[MaxContacts];
		int LegsOnGround = 0;
		bool bHullContact = false;
		SaucerPhase Phase = SaucerPhase::Grounded;
		HullState Hull;
		SaucerAir Air;
		double Time = 0.0;

		bool HasWeightOnLegs() const { return LegsOnGround > 0; }
	};

	struct SaucerDiagnostics
	{
		DVec3 AeroForceFrame, DriveForceFrame, BuoyancyFrame, ContactForceFrame;
		DVec3 CommandForceFrame;   // what the fly-by-wire asked for
		DVec3 TorqueBody;
		double MaxImpactSpeed = 0.0;
	};

	// --- Aerodynamics ------------------------------------------------------------------------------

	inline double StallBlend(const SaucerAeroSpec& A, double Alpha)
	{
		const double X = (std::fabs(Alpha) - A.AlphaStall) / A.StallBlendWidth;
		return 1.0 / (1.0 + std::exp(-4.0 * X));
	}

	inline double LiftCoefficient(const SaucerSpec& S, double Alpha)
	{
		const double Sigma = StallBlend(S.Aero, Alpha);
		const double SinA = std::sin(Alpha);
		return (1.0 - Sigma) * S.Aero.CLalpha * Alpha + Sigma * 2.0 * SinA * std::fabs(SinA) * std::cos(Alpha);
	}

	inline double DragCoefficient(const SaucerSpec& S, double Alpha, double Mach)
	{
		const SaucerAeroSpec& A = S.Aero;
		const double Sigma = StallBlend(A, Alpha);
		const double Lin = A.CLalpha * Alpha;
		const double SinA = std::sin(Alpha);
		const double WaveRaw = Mach > A.CriticalMach ? 20.0 * std::pow(Mach - A.CriticalMach, 4.0) : 0.0;
		const double Wave = WaveRaw < A.WaveDragMax ? WaveRaw : A.WaveDragMax;
		return A.CD0 + (1.0 - Sigma) * Lin * Lin / (Pi * A.OswaldEfficiency * S.AspectRatio()) + Sigma * A.CDNormal * SinA * SinA + Wave;
	}

	/** Forced + natural convection coefficient, W/(m^2 K). */
	inline double ConvectionCoefficient(double Density, double Airspeed)
	{
		if (Density <= 0.0)
		{
			return 0.0;
		}
		const double V = Airspeed > 3.0 ? Airspeed : 3.0;
		return 4.0 * std::pow(Density * V, 0.8) + 2.0 * std::sqrt(Density);
	}

	/** Sutton–Graves stagnation heat flux, W/m^2. */
	inline double EntryHeatFlux(double Density, double Airspeed, double NoseRadius)
	{
		return Density > 0.0 ? SuttonGravesK * std::sqrt(Density / (NoseRadius > 0.1 ? NoseRadius : 0.1)) * Airspeed * Airspeed * Airspeed : 0.0;
	}

	inline double BuoyancyForce(const SaucerSpec& S, double Density, double GravityMagnitude)
	{
		return Density * S.Hull.Volume * GravityMagnitude;
	}

	/** Pressure rating with the shield state. */
	inline double EffectivePressureRating(const SaucerSpec& S, bool bShield)
	{
		return S.Hull.PressureRating * (bShield ? S.Shield.PressureFactor : 1.0);
	}

	/** How much any stress above 1 wears integrity per second. */
	inline double DamageRate(double Stress)
	{
		const double X = Stress - 1.0;
		return X > 0.0 ? 0.08 * X + 0.5 * X * X : 0.0;
	}

	/** Integrity lost per second to all of the hull's stresses together. */
	inline double WearRate(const HullSpec& S, const HullState& H)
	{
		const double Wear = DamageRate(H.PressureStress) + DamageRate(H.ThermalStress) + DamageRate(H.QbarStress) + DamageRate(H.LoadStress);
		return Wear < S.MaxWearRate ? Wear : S.MaxWearRate;
	}

	// --- Hull ----------------------------------------------------------------------------------------

	/**
	 * Advance the hull: shield energy, skin temperature, cabin pressure, stresses and damage.
	 * Air must already hold this step's air data and load factor.
	 */
	inline void StepHull(const SaucerSpec& S, const SaucerControls& C, const SaucerEnvironment& Env, double Dt, SaucerState& St)
	{
		HullState& H = St.Hull;
		const HullSpec& HS = S.Hull;
		const ShieldSpec& Sh = S.Shield;

		// Shield: on while asked for and charged; running empty trips it until switched off.
		if (!C.bShield)
		{
			H.bShieldTripped = false;
		}
		H.bShieldActive = C.bShield && !H.bShieldTripped && H.ShieldEnergy > 0.0 && St.Phase != SaucerPhase::Destroyed;
		H.ShieldEnergy += (H.bShieldActive ? -Sh.Drain : Sh.Recharge) * Dt;
		if (H.bShieldActive && H.ShieldEnergy <= 0.0)
		{
			H.bShieldTripped = true;
		}
		H.ShieldEnergy = Clamp(H.ShieldEnergy, 0.0, Sh.Capacity);

		// Skin temperature.
		const double V = St.Air.TrueAirspeed;
		const double Hc = ConvectionCoefficient(Env.Density, V) * (H.bShieldActive ? Sh.ThermalFactor : 1.0);
		const double Tg = Env.Temperature > 0.0 ? Env.Temperature : 3.0;
		H.EntryHeatFlux = EntryHeatFlux(Env.Density, V, HS.NoseRadius);
		const double Convective = Hc * HS.WettedArea * (Tg - H.SkinTemperature);
		const double Entry = H.EntryHeatFlux * HS.NoseArea * (H.bShieldActive ? Sh.ThermalFactor : 1.0);
		const double T4 = H.SkinTemperature * H.SkinTemperature * H.SkinTemperature * H.SkinTemperature;
		const double Tg4 = Tg * Tg * Tg * Tg;
		const double Radiative = -HS.SkinEmissivity * StefanBoltzmann * HS.WettedArea * (T4 - Tg4);
		H.HeatFlux = Convective + Entry + Radiative;
		// Cooling pulls toward the set point (heats too, when the skin is colder than it).
		const double CoolDemand = (H.SkinTemperature - HS.CoolingSetpoint) * HS.SkinHeatCapacity / 5.0; // 5 s to the set point if it could
		const double Cooling = Clamp(CoolDemand, -HS.CoolingPower, HS.CoolingPower);
		H.SkinTemperature += (H.HeatFlux - Cooling) / HS.SkinHeatCapacity * Dt;
		if (H.SkinTemperature < 3.0) { H.SkinTemperature = 3.0; }

		// Stresses.
		const double Rated = EffectivePressureRating(S, H.bShieldActive);
		H.PressureStress = Env.Pressure > HS.CabinPressure ? (Env.Pressure - HS.CabinPressure) / (Rated - HS.CabinPressure) : 0.0;
		H.ThermalStress = H.SkinTemperature > HS.CoolingSetpoint ? (H.SkinTemperature - HS.CoolingSetpoint) / (HS.MaxSkinTemperature - HS.CoolingSetpoint) : 0.0;
		H.QbarStress = St.Air.Qbar * (H.bShieldActive ? Sh.AeroFactor : 1.0) / HS.MaxQbar;
		H.LoadStress = St.Air.LoadFactor / HS.MaxLoadFactor;

		if (St.Phase == SaucerPhase::Destroyed)
		{
			return;
		}
		H.Integrity -= WearRate(HS, H) * Dt;
		if (H.PressureStress >= HS.ImplosionStress)
		{
			H.Integrity = 0.0;
			H.Failure = HullFailure::Implosion;
		}
		else if (H.Integrity <= 0.0)
		{
			H.Integrity = 0.0;
			H.Failure = HullFailure::Breach;
		}

		// Cabin: sealed until the hull is badly damaged, then it equalises with the outside.
		const double Outside = Env.Pressure > 0.0 ? Env.Pressure : 0.0;
		if (H.Integrity < HS.LeakBelowIntegrity)
		{
			const double Rate = HS.LeakRate * (1.0 - H.Integrity / HS.LeakBelowIntegrity);
			H.CabinPressure += (Outside - H.CabinPressure) * (1.0 - std::exp(-Rate * Dt));
		}
	}

	// --- Vector mode helpers -------------------------------------------------------------------------

	struct SpeedEnvelope
	{
		double Speed = 0.0;
		SpeedLimit Reason = SpeedLimit::Design;
	};

	/**
	 * The airspeed (m/s, at most Ceiling) where drag and lift together load the structure with LoadFraction
	 * of its g limit. Incidence: of the path flown to the disc (rad); Crosswind: wind through the disc (m/s).
	 */
	inline double LoadLimitedSpeed(const SaucerSpec& S, double Density, double Temperature, bool bShield,
		double Crosswind, double Incidence, double Ceiling)
	{
		const double Sheath = bShield ? S.Shield.AeroFactor : 1.0;
		const double Sound = AV::Flight::SpeedOfSound(Temperature > 1.0 ? Temperature : 288.15);
		const double Allowed = S.Vector.LoadFraction * S.Hull.MaxLoadFactor * StandardGravity * S.EmptyMass;
		auto Load = [&](double Speed)
		{
			const double Alpha = Clamp(std::fabs(Incidence) + std::atan2(std::fabs(Crosswind), Speed), 0.0, 0.5 * Pi);
			return 0.5 * Density * (Speed * Speed + Crosswind * Crosswind) * S.RefArea() * Sheath
				* std::hypot(DragCoefficient(S, Alpha, Speed / Sound), LiftCoefficient(S, Alpha));
		};
		if (Load(Ceiling) <= Allowed)
		{
			return Ceiling;
		}
		double Lo = 0.0, Hi = Ceiling; // the load grows with speed: bisection
		for (int I = 0; I < 48; ++I)
		{
			const double Mid = 0.5 * (Lo + Hi);
			(Load(Mid) > Allowed ? Hi : Lo) = Mid;
		}
		return Lo;
	}

	/**
	 * The fastest the saucer may fly here with envelope protection on: the lowest of the design
	 * ceiling, the dynamic-pressure limit, the entry-heating limit and the terrain limit. The speed is
	 * over the frame; Headwind (m/s against the nose, negative from behind) turns the air's limits into it,
	 * Crosswind (m/s through the disc) adds the lift of its incidence to the drag load.
	 */
	inline SpeedEnvelope VectorEnvelope(const SaucerSpec& S, double Density, double Temperature, double GroundDistance, bool bShield,
		double Headwind = 0.0, double Crosswind = 0.0)
	{
		const VectorSpec& V = S.Vector;
		SpeedEnvelope E{V.MaxSpeed, SpeedLimit::Design};
		if (Density > 0.0)
		{
			const double Sheath = bShield ? S.Shield.AeroFactor : 1.0;
			const double VL = LoadLimitedSpeed(S, Density, Temperature, bShield, Crosswind, 0.0, E.Speed);
			if (VL < E.Speed) { E = {VL, SpeedLimit::DragLoad}; }
			const double VQ = std::sqrt(2.0 * V.QbarFraction * S.Hull.MaxQbar / (Density * Sheath));
			if (VQ < E.Speed) { E = {VQ, SpeedLimit::DynamicPressure}; }
			const double Thermal = bShield ? S.Shield.ThermalFactor : 1.0;
			const double PerV3 = SuttonGravesK * std::sqrt(Density / (S.Hull.NoseRadius > 0.1 ? S.Hull.NoseRadius : 0.1)) * S.Hull.NoseArea * Thermal;
			const double VH = std::cbrt(V.HeatFraction * S.Hull.CoolingPower / PerV3);
			if (VH < E.Speed) { E = {VH, SpeedLimit::Heating}; }
			if (E.Reason != SpeedLimit::Design)
			{
				E.Speed -= Headwind;
				if (E.Speed < 1.0) { E.Speed = 1.0; } // a storm faster than the limit: creep, rather than flip into a hold
				if (E.Speed > V.MaxSpeed) { E = {V.MaxSpeed, SpeedLimit::Design}; }
			}
		}
		if (GroundDistance < 1.0e8)
		{
			const double VT = V.TerrainSpeedBase + V.TerrainSpeedPerMetre * (GroundDistance > 0.0 ? GroundDistance : 0.0);
			if (VT < E.Speed) { E = {VT, SpeedLimit::Terrain}; }
		}
		return E;
	}

	/**
	 * The incidence (rad) the hull can carry now on top of its edge-on drag before the two together reach
	 * TurnLoadFraction of the g limit. Large where the air is thin.
	 */
	inline double AllowedIncidence(const SaucerSpec& S, const SaucerAir& Air, bool bShield)
	{
		const double PerCoefficient = Air.Qbar * S.RefArea() * (bShield ? S.Shield.AeroFactor : 1.0) / (S.EmptyMass * StandardGravity); // g
		if (PerCoefficient < 1e-6)
		{
			return 0.5 * Pi;
		}
		const double Total = S.Vector.TurnLoadFraction * S.Hull.MaxLoadFactor / PerCoefficient;
		const double Drag = DragCoefficient(S, 0.0, Air.Mach);
		const double Free = Total * Total - Drag * Drag;
		return Free > 0.0 ? Clamp(std::sqrt(Free) / S.Aero.CLalpha, 0.0, 0.5 * Pi) : 0.0;
	}

	/**
	 * The speed setpoint ladder: holding the input changes the setpoint by x10 every SetpointDecade
	 * seconds plus a small linear term, so a tap moves it by tenths of a m/s near zero and a few
	 * seconds' hold takes it to orbital speeds. Releasing below 0.05 m/s snaps it to 0 (hold).
	 */
	inline double StepSpeedSetpoint(const VectorSpec& V, double Current, double Input, double Dt)
	{
		const double In = Clamp(Input, -1.0, 1.0);
		const double K = std::log(10.0) / (V.SetpointDecade > 0.1 ? V.SetpointDecade : 0.1);
		double S = Current > 0.0 ? Current : 0.0;
		S = S * std::exp(K * In * Dt) + V.SetpointLinear * In * Dt;
		S = Clamp(S, 0.0, V.MaxSpeed);
		return (In < 0.0 && S < 0.05) ? 0.0 : S;
	}

	/** Holds and trims re-capture (teleport, frame handoff, mode change). */
	inline void ResetHolds(SaucerState& St)
	{
		St.bAltitudeHold = false;
		St.bHeadingHold = false;
		St.bPositionHold = false;
		St.VelocityIntegrator = {};
		St.Headwind = 0.0;
		St.Crosswind = 0.0;
	}

	/**
	 * Switching into Vector: the field takes over whatever the lift drive and thrusters were doing
	 * (no drop or lurch), and the setpoint starts at the current speed along the nose.
	 */
	inline void EnterVector(const SaucerSpec& S, SaucerControls& C, SaucerState& St)
	{
		const DVec3 DriveBody{St.LateralSpool.X, St.LateralSpool.Y, St.LiftSpool * S.Drive.MaxLift};
		St.FieldAccel += St.Orientation.Rotate(DriveBody) / S.EmptyMass;
		St.LiftSpool = 0.0;
		St.LateralSpool = {};
		const double Along = Dot(St.Velocity, St.Orientation.Rotate({1.0, 0.0, 0.0}));
		C.TargetSpeed = Along > S.Vector.CaptureSpeed ? Along : 0.0;
		C.Assist = SaucerAssist::Vector;
		ResetHolds(St);
	}

	/** Leaving Vector for another mode: the lift drive and thrusters take the field's load back. */
	inline void LeaveVector(const SaucerSpec& S, SaucerControls& C, SaucerState& St, SaucerAssist Next)
	{
		const DVec3 Fb = St.Orientation.Unrotate(St.FieldAccel * S.EmptyMass);
		St.LiftSpool = S.Drive.MaxLift > 0.0 ? Clamp(Fb.Z / S.Drive.MaxLift, -S.Drive.ReverseFraction, 1.0) : 0.0;
		DVec3 Lat{Fb.X, Fb.Y, 0.0};
		const double L = Lat.Length();
		St.LateralSpool = L > S.Drive.MaxLateral ? Lat * (S.Drive.MaxLateral / L) : Lat;
		St.FieldAccel = {};
		C.Assist = Next;
		ResetHolds(St);
	}

	// --- Fly-by-wire ----------------------------------------------------------------------------------

	struct DriveCommand
	{
		double Lift = 0.0;        // N along body Z (negative: the field drive pushing down)
		DVec3 Lateral;            // N, body X/Y (Z = 0)
		DVec3 Torque;             // N·m body algebra
		DVec3 ForceFrame;         // requested non-gravitational force (diagnostics)
		DVec3 FieldAccel;         // m/s^2 frame, inertial field drive (Vector)
	};

	inline DVec3 ClampTorque(const DVec3& T, const DVec3& Max)
	{
		return {Clamp(T.X, -Max.X, Max.X), Clamp(T.Y, -Max.Y, Max.Y), Clamp(T.Z, -Max.Z, Max.Z)};
	}

	inline DVec3 ClampLength(const DVec3& V, double Max)
	{
		const double L = V.Length();
		return L > Max && L > 0.0 ? V * (Max / L) : V;
	}

	/** Vector mode: point and go on the inertial field drive (see header). */
	inline DriveCommand VectorFlyByWire(const SaucerSpec& S, const SaucerControls& C, const SaucerEnvironment& Env,
		const DVec3& AeroFrame, const DVec3& AeroTorqueBody, const DVec3& BuoyFrame, const DVec3& PseudoAccel, double Dt, SaucerState& St)
	{
		const VectorSpec& V = S.Vector;
		const FbwSpec& F = S.Fbw;
		const double Mass = S.EmptyMass;
		const DQuat& Q = St.Orientation;
		const DVec3 Xb = Q.Rotate({1.0, 0.0, 0.0});
		const DVec3& W = St.AngularVelocity;
		const DVec3& I = S.Inertia;
		DriveCommand Out;

		const double GMag = Env.Gravity.Length();
		const bool bGravity = GMag > 0.05;
		const DVec3 Up = bGravity ? Env.Gravity * (-1.0 / GMag) : St.Position.Normalized();
		const bool bOnGround = St.HasWeightOnLegs() || St.bHullContact;

		// Envelope and the speed actually flown.
		const double Forget = 1.0 - std::exp(-Dt / (V.WindMemory > 0.01 ? V.WindMemory : 0.01));
		auto Hold = [Forget](double& Peak, double Now) { Peak = Now > Peak ? Now : Peak + (Now - Peak) * Forget; };
		Hold(St.Headwind, -Dot(Env.Wind, Xb));
		Hold(St.Crosswind, std::fabs(Dot(Env.Wind, Q.Rotate({0.0, 0.0, 1.0}))));
		const SpeedEnvelope E = VectorEnvelope(S, Env.Density, Env.Temperature, Env.GroundDistance, St.Hull.bShieldActive,
			St.Headwind, St.Crosswind);
		St.SpeedCap = C.bEnvelope ? E.Speed : V.MaxSpeed;
		St.SpeedCapReason = C.bEnvelope ? E.Reason : SpeedLimit::Design;
		const double Speed = Clamp(C.TargetSpeed, 0.0, St.SpeedCap);
		St.CommandedSpeed = Speed;

		// Attitude: rate commands through the gyros; turn rates capped so the velocity can follow.
		const double VMag = St.Velocity.Length();
		const double TurnCap = std::fmin(V.MaxTurnRate, V.TurnAuthority * V.FieldMaxAccel / (VMag > 1.0 ? VMag : 1.0));
		const DVec3 Pqr = AV::Flight::RatesFromOmega(W);
		double PCmd = C.Roll * V.MaxRollRate;
		if (std::fabs(C.Roll) < 0.05 && bGravity)
		{
			const AV::Flight::HorizonAttitude H = AV::Flight::ComputeHorizon(St.Position, Q);
			// Level the wings unless the nose points almost straight up or down (roll is undefined there).
			if (std::cos(H.Pitch) > 0.3)
			{
				PCmd = Clamp(-V.LevelGain * H.Roll, -V.MaxRollRate, V.MaxRollRate);
			}
		}
		double QCmd = C.Pitch * TurnCap; // stick back (+) = nose up
		if (C.bEnvelope)
		{
			// Nose up raises the incidence at once, the velocity follows later. Only what the stick asks for is held back.
			const double Free = AllowedIncidence(S, St.Air, St.Hull.bShieldActive) - (QCmd > 0.0 ? St.Air.Incidence : -St.Air.Incidence);
			const double QMax = V.IncidenceGain * (Free > 0.0 ? Free : 0.0);
			QCmd = Clamp(QCmd, -QMax, QMax);
		}
		const double RCmd = C.Yaw * TurnCap;
		const DVec3 Moments{I.X * F.AttKd * (PCmd - Pqr.X), I.Y * F.AttKd * (QCmd - Pqr.Y), I.Z * F.YawKd * (RCmd - Pqr.Z)};
		Out.Torque = ClampTorque(AV::Flight::TorqueFromMoments(Moments.X, Moments.Y, Moments.Z) - AeroTorqueBody, S.Drive.MaxTorque);
		St.bHeadingHold = false;
		St.bAltitudeHold = false;

		const bool bSticks = std::fabs(C.Pitch) + std::fabs(C.Roll) + std::fabs(C.Yaw) > 0.05;
		if (bOnGround && Speed <= 0.0 && !bSticks)
		{
			// Settled on the legs with nothing asked: rest.
			St.VelocityIntegrator = {};
			St.bPositionHold = false;
			Out.Torque = Out.Torque * 0.2;
			return Out;
		}

		// Velocity command: along the nose, or back to the held point.
		DVec3 VCmd;
		if (Speed > 0.0)
		{
			VCmd = Xb * Speed;
			St.bPositionHold = false;
		}
		else
		{
			if (!St.bPositionHold && VMag < V.CaptureSpeed)
			{
				St.HoldPosition = St.Position;
				St.bPositionHold = true;
			}
			VCmd = St.bPositionHold ? ClampLength((St.HoldPosition - St.Position) * V.KPos, V.MaxHoldSpeed) : DVec3{};
		}
		// Near the ground: a sink-rate floor (as Station's flare) and, while moving, a minimum clearance.
		if (Env.GroundDistance < 1.0e8)
		{
			const double Agl = Env.GroundDistance > 0.0 ? Env.GroundDistance : 0.0;
			double Floor = -FlareSinkLimit(F, Agl);
			if (Speed > 0.0 && Agl < V.MinClearance)
			{
				Floor = V.ClearanceGain * (V.MinClearance - Agl);
			}
			const double Vz = Dot(VCmd, Up);
			if (Vz < Floor)
			{
				VCmd += Up * (Floor - Vz);
				// The path now leaves the nose, and the disc meets the air at that angle: at full speed 5° is the g limit.
				// Diving at the ground therefore slows down as it levels out.
				const double Along = VCmd.Length();
				if (C.bEnvelope && Speed > 0.0 && Env.Density > 0.0 && Along > 1.0)
				{
					const double Incidence = std::asin(Clamp(Dot(VCmd, Q.Rotate({0.0, 0.0, 1.0})) / Along, -1.0, 1.0));
					VCmd = ClampLength(VCmd, LoadLimitedSpeed(S, Env.Density, Env.Temperature, St.Hull.bShieldActive, St.Crosswind, Incidence, Along));
				}
			}
		}

		// Velocity loop -> field acceleration (gravity, pseudo-forces, aero and buoyancy fed forward).
		const DVec3 Err = VCmd - St.Velocity;
		DVec3 ACmd = Err * V.Kv + St.VelocityIntegrator;
		if (Speed > 0.0)
		{
			// Turning: the velocity goes round with the nose, not after it. The field answers with a first-order lag,
			// which this asks for ahead of time (its rate of change times the lag).
			const DVec3 Net = Out.Torque + AeroTorqueBody;
			const DVec3 Spin = Q.Rotate(W);
			const DVec3 SpinRate = Q.Rotate({Net.X / I.X, Net.Y / I.Y, Net.Z / I.Z});
			const DVec3 Round = Cross(Spin, Xb * Speed);
			ACmd += Round + (Cross(SpinRate, Xb * Speed) + Cross(Spin, Round)) * V.FieldSpoolTime;
		}
		const bool bSat = ACmd.Length() > V.FieldMaxAccel;
		ACmd = ClampLength(ACmd, V.FieldMaxAccel);
		if (!bSat)
		{
			St.VelocityIntegrator = ClampLength(St.VelocityIntegrator + Err * (V.Ki * Dt), V.MaxIntegral);
		}
		const DVec3 Field = ClampLength(ACmd - Env.Gravity - PseudoAccel - (AeroFrame + BuoyFrame) / Mass, V.FieldMaxAccel);
		Out.FieldAccel = C.bDriveOn ? Field : DVec3{};
		Out.ForceFrame = Out.FieldAccel * Mass;
		return Out;
	}

	/**
	 * Turns controls into drive and gyro commands. Inputs: the state, the forces the step has
	 * already found (aero and buoyancy, frame), the aero moment (body; Station and Drift cancel it),
	 * the pseudo-acceleration, and the environment.
	 */
	inline DriveCommand FlyByWire(const SaucerSpec& S, const SaucerControls& C, const SaucerEnvironment& Env,
		const DVec3& AeroFrame, const DVec3& AeroTorqueBody, const DVec3& BuoyFrame, const DVec3& PseudoAccel, double Dt, SaucerState& St)
	{
		const FbwSpec& F = S.Fbw;
		const DriveSpec& D = S.Drive;
		const double Mass = S.EmptyMass;
		const DQuat& Q = St.Orientation;
		const DVec3 Zb = Q.Rotate({0.0, 0.0, 1.0});
		const DVec3 Xb = Q.Rotate({1.0, 0.0, 0.0});
		const DVec3& W = St.AngularVelocity;
		const DVec3 I = S.Inertia;
		DriveCommand Out;

		const double GMag = Env.Gravity.Length();
		const bool bGravity = GMag > 0.05;
		const bool bOnGround = St.HasWeightOnLegs() || St.bHullContact;

		// Heading hold (yaw stick centred) and yaw-rate command.
		const double RCmd = C.Yaw * F.MaxYawRate;
		double YawTorque = I.Z * F.YawKd * (RCmd - W.Z);
		if (std::fabs(C.Yaw) > 0.05 || !St.bHeadingHold)
		{
			St.HeadingRef = Xb;
			St.bHeadingHold = std::fabs(C.Yaw) <= 0.05;
		}
		else
		{
			// Yaw error about body Z between the held heading and the nose, both in the disc plane.
			const DVec3 Ref = Q.Unrotate(St.HeadingRef);
			const double Err = std::atan2(Ref.Y, Ref.X); // + = held heading is to the right
			YawTorque += I.Z * F.HeadingKp * Err;
		}

		if (C.Assist == SaucerAssist::Vector)
		{
			return VectorFlyByWire(S, C, Env, AeroFrame, AeroTorqueBody, BuoyFrame, PseudoAccel, Dt, St);
		}
		if (C.Assist == SaucerAssist::Direct || !bGravity)
		{
			// Rate commands through the gyros; lift = throttle (Direct) or body-axis translation (vacuum).
			const DVec3 Pqr = AV::Flight::RatesFromOmega(W);
			const double PCmd = C.Roll * F.MaxRollPitchRate, QCmd = C.Pitch * F.MaxRollPitchRate;
			const DVec3 Moments{I.X * F.AttKd * (PCmd - Pqr.X), I.Y * F.AttKd * (QCmd - Pqr.Y), 0.0};
			Out.Torque = AV::Flight::TorqueFromMoments(Moments.X, Moments.Y, 0.0) + DVec3{0.0, 0.0, YawTorque};
			Out.Torque = ClampTorque(Out.Torque, D.MaxTorque);
			if (C.Assist == SaucerAssist::Direct)
			{
				Out.Lift = C.bDriveOn ? Clamp(C.Throttle, 0.0, 1.0) * D.MaxLift : 0.0;
			}
			else
			{
				// Vacuum assist: stick and collective translate along the body axes.
				Out.Lift = C.bDriveOn ? Clamp(C.Collective, 0.0, 1.0) * D.MaxLift : 0.0;
				Out.Lateral = DVec3{-C.Pitch, C.Roll, 0.0} * D.MaxLateral;
				if (C.Collective < 0.0)
				{
					Out.Lift = 0.0;
				}
			}
			St.VelocityIntegrator = {};
			St.bAltitudeHold = false;
			Out.ForceFrame = Q.Rotate(DVec3{Out.Lateral.X, Out.Lateral.Y, Out.Lift});
			return Out;
		}

		// --- Station / Drift: velocity command in the local horizon frame ---------------------------
		const DVec3 Up = Env.Gravity * (-1.0 / GMag);
		DVec3 Fwd = Xb - Up * Dot(Xb, Up);
		if (Fwd.LengthSquared() < 1e-8)
		{
			Fwd = Q.Rotate({0.0, 0.0, -1.0}) - Up * Dot(Q.Rotate({0.0, 0.0, -1.0}), Up);
		}
		Fwd = Fwd.Normalized();
		const DVec3 Right = Cross(Up, Fwd);
		// Drift rides the air: the mean wind sideways and the up- or downdraft vertically, with only a
		// soft pull back to the held altitude (fighting a 30 m/s storm updraft broadside costs 4+ g).
		const bool bDrift = C.Assist == SaucerAssist::Drift;
		const DVec3 Ref = bDrift ? Env.MeanWind + Up * Dot(Env.Wind, Up) : DVec3{};
		const DVec3 VRel = St.Velocity - Ref;
		const double Vz = Dot(VRel, Up);
		const DVec3 VH = VRel - Up * Vz;

		const DVec3 VCmdH = Fwd * (-C.Pitch * F.MaxSpeed) + Right * (C.Roll * F.MaxSpeed);
		double VzCmd = C.Collective * F.MaxClimb;
		const double R = St.Position.Length();
		if (std::fabs(C.Collective) < 0.05)
		{
			// Collective released: stop the climb or descent first, then hold the altitude where it
			// stopped (capturing at release would pull the craft back down after the overshoot).
			if (!St.bAltitudeHold && std::fabs(Vz) < 0.3)
			{
				St.AltitudeRef = R;
				St.bAltitudeHold = true;
			}
			VzCmd = St.bAltitudeHold ? Clamp(F.KAlt * (bDrift ? F.DriftAltitudeFactor : 1.0) * (St.AltitudeRef - R), -F.MaxClimb, F.MaxClimb) : 0.0;
		}
		else
		{
			St.bAltitudeHold = false;
		}
		// Radar-altitude flare: near the ground the descent rate is limited, so holding the
		// collective down lands the saucer gently instead of flying it into the ground.
		if (Env.GroundDistance < 1.0e8)
		{
			const double Floor = -FlareSinkLimit(F, Env.GroundDistance);
			VzCmd = VzCmd < Floor ? Floor : VzCmd;
		}

		// Settled on the legs with nothing asked: rest (no drive, integrators clear).
		if (bOnGround && C.Collective <= 0.05 && VCmdH.Length() < 0.5)
		{
			St.VelocityIntegrator = {};
			St.bAltitudeHold = false;
			const DVec3 Pqr = AV::Flight::RatesFromOmega(W);
			Out.Torque = ClampTorque(AV::Flight::TorqueFromMoments(-I.X * F.AttKd * Pqr.X * 0.2, -I.Y * F.AttKd * Pqr.Y * 0.2, 0.0)
				+ DVec3{0.0, 0.0, YawTorque * 0.2}, D.MaxTorque);
			return Out;
		}

		DVec3 AH = (VCmdH - VH) * F.Kv;
		double AZ = (VzCmd - Vz) * F.Kvz;
		DVec3 IntH = St.VelocityIntegrator - Up * Dot(St.VelocityIntegrator, Up);
		double IntZ = Dot(St.VelocityIntegrator, Up);
		AH += IntH;
		AZ += IntZ;
		const double AHLen = AH.Length();
		const bool bSatH = AHLen > F.MaxAccel;
		if (bSatH) { AH = AH * (F.MaxAccel / AHLen); }
		const bool bSatZ = std::fabs(AZ) > F.MaxVertAccel;
		AZ = Clamp(AZ, -F.MaxVertAccel, F.MaxVertAccel);

		// Required non-gravitational force: feed gravity, buoyancy, pseudo-forces and aero forward.
		const DVec3 ACmd = AH + Up * AZ;
		const DVec3 FReq = ACmd * Mass - Env.Gravity * Mass - PseudoAccel * Mass - BuoyFrame - AeroFrame;
		Out.ForceFrame = FReq;
		const DVec3 Fb = Q.Unrotate(FReq);
		Out.Lift = C.bDriveOn ? Clamp(Fb.Z, -D.ReverseFraction * D.MaxLift, D.MaxLift) : 0.0;
		DVec3 Lat{Fb.X, Fb.Y, 0.0};
		const double LatLen = Lat.Length();
		if (LatLen > D.MaxLateral) { Lat = Lat * (D.MaxLateral / LatLen); }
		Out.Lateral = C.bDriveOn ? Lat : DVec3{};

		// Integrators (anti-windup: hold while the command saturates).
		if (!bSatH)
		{
			IntH += (VCmdH - VH) * (F.Ki * Dt);
			const double L = IntH.Length();
			if (L > F.MaxAccel) { IntH = IntH * (F.MaxAccel / L); }
		}
		if (!bSatZ)
		{
			IntZ = Clamp(IntZ + (VzCmd - Vz) * F.Kiz * Dt, -F.MaxVertAccel, F.MaxVertAccel);
		}
		St.VelocityIntegrator = IntH + Up * IntZ;

		// Attitude: tilt the disc into the commanded horizontal acceleration (the lift drive helps).
		// In a fast airflow a tilted disc is a wing at incidence (at 100 m/s and 20 degrees it would
		// make more lift than the drive), so the tilt fades out with q̄ and the disc stays edge-on to
		// the air, leaving the translation thrusters to do the work.
		const double TiltFade = St.Air.Qbar > F.TiltFadeQbar ? F.TiltFadeQbar / St.Air.Qbar : 1.0;
		const double Tilt = Clamp(std::atan2(AH.Length(), GMag), 0.0, F.MaxTilt) * TiltFade;
		DVec3 ZDes = Up;
		if (AH.LengthSquared() > 1e-10)
		{
			ZDes = (Up * std::cos(Tilt) + AH.Normalized() * std::sin(Tilt)).Normalized();
		}
		const DVec3 ErrFrame = Cross(Zb, ZDes);         // rotate Zb toward ZDes about this axis
		const double SinErr = ErrFrame.Length();
		const double Ang = std::atan2(SinErr, Dot(Zb, ZDes));
		const DVec3 Axis = SinErr > 1e-12 ? Q.Unrotate(ErrFrame / SinErr) : DVec3{};
		const DVec3 Wxy{W.X, W.Y, 0.0};
		DVec3 Tq = DVec3{Axis.X * I.X, Axis.Y * I.Y, 0.0} * (F.AttKp * Ang) - DVec3{Wxy.X * I.X, Wxy.Y * I.Y, 0.0} * F.AttKd;
		Tq.Z = YawTorque;
		// Cancel the disc's own (unstable) pitching moment so the loop sees a neutral airframe.
		Tq -= DVec3{AeroTorqueBody.X, AeroTorqueBody.Y, 0.0};
		Out.Torque = ClampTorque(Tq, D.MaxTorque);
		return Out;
	}

	// --- The step --------------------------------------------------------------------------------------

	inline void Step(const SaucerSpec& S, const SaucerControls& C, const SaucerEnvironment& Env, const IGroundQuery* Ground,
		double Dt, SaucerState& St, SaucerDiagnostics* Diag = nullptr)
	{
		if (St.Phase == SaucerPhase::Parked || Dt <= 0.0)
		{
			St.Velocity = {};
			St.AngularVelocity = {};
			St.LiftSpool = 0.0;
			St.LateralSpool = {};
			St.FieldAccel = {};
			// The hull still soaks, recharges and feels the pressure while parked.
			St.Air.Density = Env.Density;
			St.Air.Pressure = Env.Pressure;
			St.Air.Temperature = Env.Temperature;
			StepHull(S, C, Env, Dt, St);
			St.Time += Dt;
			return;
		}
		// A destroyed hull is a wreck: no drive, no gyros, it falls (or sinks to where the deep air
		// floats it) and comes to rest on whatever it hits.
		const bool bWreck = St.Phase == SaucerPhase::Destroyed;

		const double Mass = S.EmptyMass;
		const DQuat& Q = St.Orientation;
		const DVec3 OmegaFrame = Q.Rotate(St.AngularVelocity);
		const bool bOnGround = St.HasWeightOnLegs();

		// 1. Legs (cannot retract with weight on them).
		const double LegTarget = (C.bLegsDown || bOnGround) ? 1.0 : 0.0;
		St.LegExtension = AV::Flight::MoveTowards(St.LegExtension, LegTarget, Dt / S.LegTransitTime);

		// 2. Air data.
		SaucerAir Air;
		Air.Density = Env.Density;
		Air.Pressure = Env.Pressure;
		Air.Temperature = Env.Temperature;
		const DVec3 VAirBody = Q.Unrotate(St.Velocity - Env.Wind);
		const double V = VAirBody.Length();
		Air.TrueAirspeed = V;
		Air.Qbar = 0.5 * Env.Density * V * V;
		Air.Mach = V / AV::Flight::SpeedOfSound(Env.Temperature > 1.0 ? Env.Temperature : 288.15);
		const double VH = std::sqrt(VAirBody.X * VAirBody.X + VAirBody.Y * VAirBody.Y);
		if (V > 0.5)
		{
			Air.Incidence = std::atan2(-VAirBody.Z, VH);
		}
		const double GMag = Env.Gravity.Length();

		// 3. Aerodynamics (axisymmetric: everything in the plane of the flow and body Z).
		DVec3 AeroBody;
		DVec3 TorqueBody;
		if (Air.Qbar > 1e-6 && V > 0.5)
		{
			const SaucerAeroSpec& A = S.Aero;
			const double Alpha = Air.Incidence;
			Air.CL = LiftCoefficient(S, Alpha);
			Air.CD = DragCoefficient(S, Alpha, Air.Mach);
			const double QS = Air.Qbar * S.RefArea();
			const DVec3 VHat = VAirBody / V;
			// Horizontal direction of motion through the air in the disc plane.
			const DVec3 H = VH > 1e-6 ? DVec3{VAirBody.X / VH, VAirBody.Y / VH, 0.0} : DVec3{1.0, 0.0, 0.0};
			// Lift ⟂ to the flow in the plane of H and Z, toward +Z for positive incidence.
			DVec3 LiftDir = DVec3{0.0, 0.0, VH} - H * VAirBody.Z;   // = (H x Z) x V direction, unnormalised
			LiftDir = LiftDir.LengthSquared() > 1e-12 ? LiftDir.Normalized() : DVec3{0.0, 0.0, 1.0};
			AeroBody = LiftDir * (QS * Air.CL) - VHat * (QS * Air.CD);
			// Pitching moment raises the leading edge (axis H x Z) for Cmα > 0 at positive incidence.
			const double Sigma = StallBlend(A, Alpha);
			const double Cm = A.CmAlpha * Alpha * (1.0 - 0.7 * Sigma);
			TorqueBody += Cross(H, DVec3{0.0, 0.0, 1.0}) * (QS * S.Diameter * Cm);
			// Rate damping, all axes (spin about Z only by skin friction).
			const double DampScale = QS * S.Diameter * (S.Diameter / (2.0 * V)) * A.DampingCoeff;
			TorqueBody -= DVec3{St.AngularVelocity.X, St.AngularVelocity.Y, 0.1 * St.AngularVelocity.Z} * DampScale;
			// The shield's field sheath parts the flow (last step's shield state: the hull runs after).
			if (St.Hull.bShieldActive)
			{
				AeroBody = AeroBody * S.Shield.AeroFactor;
				TorqueBody = TorqueBody * S.Shield.AeroFactor;
			}
		}
		const DVec3 AeroFrame = Q.Rotate(AeroBody);

		// 4. Buoyancy.
		Air.Buoyancy = BuoyancyForce(S, Env.Density, GMag);
		const DVec3 BuoyFrame = GMag > 0.0 ? Env.Gravity * (-Air.Buoyancy / GMag) : DVec3{};

		// 5. Pseudo-forces of the rotating frame.
		const DVec3 Spin = Env.FrameSpin;
		const DVec3 Pseudo = Cross(Spin, St.Velocity) * -2.0 - Cross(Spin, Cross(Spin, St.Position));

		// 6. Fly-by-wire and the drive (spool lag).
		const DriveCommand Cmd = bWreck ? DriveCommand{} : FlyByWire(S, C, Env, AeroFrame, TorqueBody, BuoyFrame, Pseudo, Dt, St);
		const double K = 1.0 - std::exp(-Dt / S.Drive.SpoolTime);
		const double LiftTarget = S.Drive.MaxLift > 0.0 ? Cmd.Lift / S.Drive.MaxLift : 0.0;
		St.LiftSpool += (LiftTarget - St.LiftSpool) * K;
		St.LateralSpool += (Cmd.Lateral - St.LateralSpool) * K;
		Air.Lift = St.LiftSpool * S.Drive.MaxLift;
		Air.Lateral = St.LateralSpool;
		const double KField = 1.0 - std::exp(-Dt / (S.Vector.FieldSpoolTime > 1e-3 ? S.Vector.FieldSpoolTime : 1e-3));
		St.FieldAccel = bWreck ? DVec3{} : St.FieldAccel + (Cmd.FieldAccel - St.FieldAccel) * KField;
		const DVec3 DriveBody{St.LateralSpool.X, St.LateralSpool.Y, Air.Lift};
		TorqueBody += Cmd.Torque;

		// 7. Contacts (legs are gear; shared solver).
		AV::Flight::ContactInputs CI;
		CI.Specs = S.Contacts;
		CI.NumContacts = S.NumContacts;
		CI.GearExtension = St.LegExtension;
		CI.Brake = 1.0;          // pads always grip
		CI.Steer = 0.0;
		CI.MaxSteerAngle = 0.0;
		CI.Mass = Mass;
		const AV::Flight::ContactResult Contact = AV::Flight::SolveContacts(CI, Ground, St.Position, St.Velocity, Q, OmegaFrame, Dt, St.Contacts, TorqueBody);
		TorqueBody = Contact.TorqueBody;
		St.LegsOnGround = Contact.Wheels;
		St.bHullContact = Contact.bHull;

		// 8. Integrate.
		const DVec3 NonGrav = AeroFrame + Q.Rotate(DriveBody) + BuoyFrame + Contact.ForceFrame;
		// The inertial field acts on every mass element alike: it moves the craft but loads nothing,
		// so it is not part of the specific force the crew and the structure feel.
		const DVec3 Accel = NonGrav / Mass + Env.Gravity + Pseudo + St.FieldAccel;
		Air.SpecificForceBody = Q.Unrotate(NonGrav / Mass);
		Air.LoadFactor = Air.SpecificForceBody.Length() / StandardGravity;

		const DVec3& I = S.Inertia;
		const DVec3& W = St.AngularVelocity;
		const DVec3 IW{I.X * W.X, I.Y * W.Y, I.Z * W.Z};
		const DVec3 Net = TorqueBody - Cross(W, IW);
		St.Velocity += Accel * Dt;
		St.Position += St.Velocity * Dt;
		St.AngularVelocity += DVec3{Net.X / I.X, Net.Y / I.Y, Net.Z / I.Z} * Dt;
		const double WMag = St.AngularVelocity.Length();
		if (WMag > 1e-12)
		{
			St.Orientation = (St.Orientation * DQuat::FromAxisAngle(St.AngularVelocity, WMag * Dt)).Normalized();
		}
		St.Air = Air;
		St.Time += Dt;

		// 9. Hull.
		StepHull(S, C, Env, Dt, St);
		if (Contact.bCrash && St.Hull.Failure == HullFailure::None)
		{
			St.Hull.Failure = HullFailure::Impact;
			St.Hull.Integrity = 0.0;
			St.Velocity = St.Velocity * 0.2; // the impact took most of it
			St.AngularVelocity = St.AngularVelocity * 0.2;
		}
		if (St.Hull.Failure != HullFailure::None)
		{
			St.Phase = SaucerPhase::Destroyed;
			St.LiftSpool = 0.0;
			St.LateralSpool = {};
			St.FieldAccel = {};
		}
		else
		{
			St.Phase = (St.LegsOnGround > 0 || St.bHullContact) ? SaucerPhase::Grounded : SaucerPhase::Airborne;
		}

		if (Diag)
		{
			Diag->AeroForceFrame = AeroFrame;
			Diag->DriveForceFrame = Q.Rotate(DriveBody);
			Diag->BuoyancyFrame = BuoyFrame;
			Diag->ContactForceFrame = Contact.ForceFrame;
			Diag->CommandForceFrame = Cmd.ForceFrame;
			Diag->TorqueBody = TorqueBody;
			Diag->MaxImpactSpeed = Contact.MaxImpactSpeed;
		}
	}

	/** At rest on its legs: safe to freeze (no pilot). */
	inline bool IsAtRest(const SaucerState& St, double SpeedTolerance = 0.08, double SpinTolerance = 0.02)
	{
		return St.LegsOnGround >= 3 && !St.bHullContact && St.Velocity.Length() < SpeedTolerance && St.AngularVelocity.Length() < SpinTolerance;
	}

	/** Spring-settled height of the centre above flat ground on the legs. */
	inline double RestingHeight(const SaucerSpec& S, double Gravity)
	{
		double Sum = 0.0;
		int N = 0;
		for (int I = 0; I < S.NumContacts; ++I)
		{
			if (S.Contacts[I].Kind == ContactKind::Gear) { ++N; }
		}
		for (int I = 0; I < S.NumContacts; ++I)
		{
			const ContactSpec& L = S.Contacts[I];
			if (L.Kind == ContactKind::Gear)
			{
				Sum += -L.Attach.Z + L.Length - (S.EmptyMass * Gravity / (N > 0 ? N : 1)) / L.Stiffness;
			}
		}
		return N > 0 ? Sum / N : 1.0;
	}

	/** Velocity of a point fixed to the hull (what someone stepping off inherits). */
	inline DVec3 PointVelocity(const SaucerState& St, const DVec3& BodyOffset)
	{
		return St.Velocity + Cross(St.Orientation.Rotate(St.AngularVelocity), St.Orientation.Rotate(BodyOffset));
	}

	/** Seconds until integrity reaches zero at the current wear (negative = not wearing). */
	inline double TimeToFailure(const SaucerSpec& S, const SaucerState& St)
	{
		const double Wear = WearRate(S.Hull, St.Hull);
		return Wear > 1e-9 ? St.Hull.Integrity / Wear : -1.0;
	}
} // namespace AV::Saucer
