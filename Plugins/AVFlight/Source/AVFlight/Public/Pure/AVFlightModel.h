// Copyright AetherVoxel. All rights reserved.
//
// AVFlightModel.h — engine-independent 6-DOF flight model, double precision, metres.
//
// Everything here is a pure function of (spec, controls, environment, ground, dt, state), so CI
// runs the full takeoff → circuit → landing cycle without Unreal (Tests/FlightMathTests) and the
// game runs bit-identical physics at the universal clock's fixed 120 Hz step.
//
// Frames and axes
//   * Position/Velocity are frame-local: metres in the active body's ROTATING frame, origin at
//     the body centre (AVCore rule 2). Engine axes == frame-local axes (rebasing is a pure
//     translation), so directions convert with no rotation, only a factor of 100.
//   * Body axes follow Unreal: X forward, Y right, Z up. Orientation rotates body -> frame.
//   * AngularVelocity is the body-axis vector in the same algebra as AV::DQuat and AV::Cross
//     (v = w x r). Aerodynamic moments are computed in flight-mechanics convention
//     (p roll right-wing-down +, q pitch nose-up +, r yaw nose-right +) and mapped with
//     RatesFromOmega / TorqueFromMoments, so the sign convention lives in exactly one place.
//
// Equations (per fixed step dt, semi-implicit Euler, quaternion exponential map):
//   a     = (F_aero + F_thrust + F_contacts) / m + g - 2 Ω x v - Ω x (Ω x r)
//   I ω'  = τ - ω x (I ω)
//   v    += a dt;  r += v dt;  ω += ω' dt;  q = q ⊗ exp(½ ω dt)
// Ω is the body's spin in frame-local axes. Its pseudo-forces are ~0.01 m/s² on a 500 km world
// with a 12 h day: negligible to a pilot, but kept so the same integrator stays correct up to orbit.
//
// Aerodynamics (q̄ = ½ ρ V², V = |v - wind|):
//   CL(α) = (1-σ) CLα (α - α0) + σ · 2 sin α |sin α| cos α + ΔCL_flaps,   σ = smooth stall blend
//   CD    = CD0 + k CL_lin² (1-σ) + σ · 2 sin² α + ΔCD_gear + ΔCD_flaps + wave drag(M)
//   Cm    = Cm0 + Cmα α + Cmq q̂ + Cmδe δe + ΔCm_flaps            (q̂ = q c / 2V)
//   Cl    = Clβ β + Clp p̂ + Clr r̂ + Clδa δa + Clδr δr            (p̂ = p b / 2V, r̂ = r b / 2V)
//   Cn    = Cnβ β + Cnr r̂ + Cnp p̂ + Cnδr δr + Cnδa δa
// Stall speed V_s = sqrt(2 m g / (ρ S CL_max)): density comes from the planet's environment, so
// thin-air worlds and high altitude raise it, and airless bodies give no lift at all.
//
// Propulsion: air-breathing thrust T = T0 · throttle · (ρ/ρ0)^n · (1 - V/V_max) with engine spool
// lag; zero in vacuum. RCS gives attitude torque wherever q̄ is too low for the surfaces.
//
// Contacts (landing gear and hull points): a ray segment per point against the ground (raycasts
// supplied by the caller), spring-damper normal force, tyre/skid friction clamped so it can never
// reverse a contact's velocity within one step (stable at 120 Hz with any mass).

#pragma once

#include "Pure/AVMath.h"

#include <cmath>
#include <cstdint>

namespace AV::Flight
{
	constexpr double StandardGravity = 9.80665;   // m/s², only for reporting g-load
	constexpr double DegToRad = Pi / 180.0;
	constexpr double RadToDeg = 180.0 / Pi;
	constexpr double SeaLevelDensityRef = 1.225;  // kg/m³, the reference for thrust lapse
	constexpr int MaxContacts = 16;

	inline double Clamp(double V, double Lo, double Hi) { return V < Lo ? Lo : (V > Hi ? Hi : V); }
	inline double Sign(double V) { return V > 0.0 ? 1.0 : (V < 0.0 ? -1.0 : 0.0); }
	inline double MoveTowards(double Current, double Target, double MaxDelta)
	{
		const double D = Target - Current;
		return std::fabs(D) <= MaxDelta ? Target : Current + Sign(D) * MaxDelta;
	}

	/** Normalised linear interpolation between unit quaternions (shortest arc). */
	inline DQuat Nlerp(const DQuat& A, const DQuat& B, double T)
	{
		const double Dot4 = A.W * B.W + A.X * B.X + A.Y * B.Y + A.Z * B.Z;
		const double S = Dot4 < 0.0 ? -1.0 : 1.0;
		return DQuat{A.W + (S * B.W - A.W) * T, A.X + (S * B.X - A.X) * T, A.Y + (S * B.Y - A.Y) * T, A.Z + (S * B.Z - A.Z) * T}.Normalized();
	}

	// --- Specification ----------------------------------------------------------------------------

	enum class ContactKind : uint8_t
	{
		Gear,   // wheel on a strut: active only with the gear down, rolling + braking friction
		Hull,   // skid point on the airframe: always active, high friction, stiff
	};

	/**
	 * One contact point. The ray starts at Attach (body axes, metres from the centre of mass) and
	 * runs Length metres along Dir. Ground found at distance t compresses the point by Length - t.
	 * For a gear leg Attach is the strut's top and Length = strut travel + wheel radius.
	 */
	struct ContactSpec
	{
		ContactKind Kind = ContactKind::Gear;
		DVec3 Attach;
		DVec3 Dir{0.0, 0.0, -1.0};
		double Length = 0.8;
		double WheelRadius = 0.25;         // visual only; part of Length
		double Stiffness = 40000.0;        // N/m
		double Damping = 5000.0;           // N·s/m, compressing
		double ReboundDampingScale = 2.5;  // extension damping = Damping x this (oleo struts meter rebound harder)
		double MaxCompression = 0.3;       // m; beyond this the strut bottoms out (much stiffer)
		double RollingFriction = 0.02;     // μ, gear only
		double BrakeFriction = 0.7;        // μ at full brake, gear only
		double LateralFriction = 0.9;      // μ sideways (tyre) or any direction (hull)
		double CrashSpeed = 6.0;           // m/s into the ground that breaks this point
		bool bSteerable = false;
		bool bBraked = false;
	};

	/** Aerodynamic data, standard light-aircraft stability derivatives (per radian). */
	struct AeroSpec
	{
		double CLalpha = 5.0;
		double Alpha0 = -3.0 * DegToRad;   // zero-lift angle of the body X axis (camber + incidence)
		double AlphaStall = 15.0 * DegToRad;
		double StallWarningMargin = 2.0 * DegToRad; // warning sounds this far below the stall angle
		double StallBlendWidth = 2.0 * DegToRad;
		double CD0 = 0.028;
		double OswaldEfficiency = 0.8;
		double CYbeta = -0.31;
		double Cm0 = 0.03, CmAlpha = -0.9, CmQ = -12.0, CmElevator = 1.1;
		double ClBeta = -0.09, ClP = -0.47, ClR = 0.096, ClAileron = 0.20, ClRudder = 0.01;
		double CnBeta = 0.065, CnR = -0.099, CnP = -0.03, CnRudder = 0.07, CnAileron = -0.005;
		double MaxElevator = 25.0 * DegToRad, MaxAileron = 20.0 * DegToRad, MaxRudder = 25.0 * DegToRad;
		double SurfaceRate = 4.0;          // normalised travel per second (full deflection in 0.25 s)
		/** Per flap stage 0, 1, 2. */
		double FlapCL[3] = {0.0, 0.30, 0.60};
		double FlapCD[3] = {0.0, 0.010, 0.035};
		double FlapCm[3] = {0.0, -0.02, -0.05};
		double FlapRate = 0.25;            // normalised travel per second
		double GearCD = 0.012;
		double CriticalMach = 0.72;        // wave drag above this (Lock's fourth-power law)
		double WaveDragMax = 1.0e9;        // cap on the wave-drag term (a drive-equipped airframe is built for it)
	};

	struct EngineSpec
	{
		double StaticThrust = 4500.0;      // N at sea level, zero airspeed
		double ThrustZeroSpeed = 125.0;    // m/s where propeller thrust has fallen to zero
		double DensityExponent = 0.8;      // T ∝ (ρ/ρ0)^n
		double SpoolTime = 1.2;            // s, first-order lag of actual vs commanded throttle
		double FuelBurnAtFull = 0.012;     // kg/s at full throttle, sea level
		DVec3 ThrustPoint{2.6, 0.0, 0.0};  // body, m (on the thrust line: no pitching moment)
	};

	/**
	 * Vacuum drive (WS6): a reaction drive that works with or without air, for the climb to orbit
	 * and orbital manoeuvres. Thrust along body +X through the thrust line, no fuel model (the
	 * game treats it as a field drive). MaxThrust 0 = none fitted.
	 */
	struct DriveSpec
	{
		double MaxThrust = 0.0;            // N
		double SpoolTime = 0.6;            // s, first-order lag
	};

	struct RcsSpec
	{
		DVec3 MaxTorque{1500.0, 1800.0, 1500.0}; // N·m about body X, Y, Z
		double ActiveBelowQbar = 150.0;    // Pa: fades in as surfaces lose authority
	};

	enum class AssistMode : uint8_t
	{
		Direct,     // stick = surfaces
		Stability,  // stick = surfaces + rate dampers + turn coordination
		Assist,     // fly-by-wire: stick commands rates, attitude hold, AoA and bank protection
	};

	struct FbwSpec
	{
		double QbarRef = 2200.0;           // Pa at which the gains below are tuned (~60 m/s, sea level)
		double QbarMin = 200.0;            // gain schedule stops growing below this
		double MaxRollRate = 90.0 * DegToRad;
		double MaxPitchRate = 20.0 * DegToRad;
		double MaxYawRate = 12.0 * DegToRad;
		double RollKp = 0.6, RollKi = 0.8;
		double PitchKp = 1.6, PitchKi = 2.5;
		double YawKp = 1.2;
		double DampRoll = 0.25, DampPitch = 0.6, DampYaw = 0.5;
		double BetaGain = 1.5;
		double AlphaLimitMargin = 3.5 * DegToRad;  // protection starts this far below stall
		double AlphaLimitGain = 4.0;
		double BankLimit = 60.0 * DegToRad;        // bank hold mode: with the stick centred, bank returns to this
		bool bAutoLevel = true;                    // stick centred in Assist: roll the wings level
		double AutoLevelGain = 0.6;                // 1/s: roll-rate command per radian of bank
		double AutoLevelMaxRate = 15.0 * DegToRad;
		double PitchUpLimit = 30.0 * DegToRad;     // attitude protection in Assist
		double PitchDownLimit = 25.0 * DegToRad;
		double DrivePitchUpLimit = 80.0 * DegToRad; // with the drive on, the law allows a steep climb
		double AttitudeGain = 1.0;                 // 1/s: pitch-rate cap per radian of margin
		// Rotation law (Assist, weight on wheels): a held pull raises the nose only until the wing
		// reaches its lift-off angle or the tail nears the ground, so the aircraft flies off at a
		// safe margin above stall instead of being dragged into the air near Vs.
		double RotationPitchLimit = 10.0 * DegToRad; // horizon pitch: tail-strike protection
		double RotationAlphaMargin = 1.0 * DegToRad; // lift off this far below the in-flight AoA limit
		double RotationGain = 3.0;                  // elevator per radian of remaining room (x schedule)
		double RotationDamp = 1.0;                  // elevator per rad/s of pitch rate (x schedule)
		// Ground heading hold (Assist, weight on wheels, pedals centred): nose-wheel steering and
		// rudder hold the heading the pedals were released at. Without it a crosswind weathervanes
		// the aircraft off its strip during a full-throttle roll (Kanpeki playtest, 5 m/s wind:
		// 18 deg off heading and into the trees before rotation).
		bool bGroundHeadingHold = true;
		double GroundHeadingKp = 8.0;               // pedal per radian of heading error
		double GroundHeadingKd = 3.0;               // pedal per rad/s of yaw rate
		double GroundHeadingKi = 3.0;               // pedal per radian-second (trims out a steady crosswind)
		double GroundHeadingMinSpeed = 1.0;         // m/s: below this the hold only tracks (no steering at a standstill)
		double GroundTrackLookahead = 2.0;          // s: the hold steers back onto the line it started on,
		                                            // aiming this many seconds of roll ahead (min 20 m)
	};

	struct AircraftSpec
	{
		double EmptyMass = 1100.0;         // kg, airframe + pilot
		double FuelCapacity = 150.0;       // kg
		DVec3 Inertia{1300.0, 1850.0, 2700.0}; // kg·m² about body X, Y, Z (principal axes)
		double WingArea = 16.2;            // m²
		double Span = 11.0;                // m
		double Chord = 1.5;                // m, mean aerodynamic chord
		double MaxSteerAngle = 30.0 * DegToRad; // nose-wheel steering at taxi speed
		// Nose-wheel steering is also capped so full pedal never turns faster than this (yaw rate
		// = V tan(steer) / wheelbase). Kanpeki: 2 s of full pedal at taxi swung the nose 105 deg.
		double MaxTaxiTurnRate = 25.0 * DegToRad;
		// Standing still on all wheels: below this speed and this thrust (fraction of weight) the
		// tyres hold it like static friction (no creep under wind). Taxi thrust breaks away.
		double StaticHoldSpeed = 0.05;  // m/s
		double StaticHoldThrust = 0.06; // x weight
		double GearTransitTime = 4.0;      // s, up <-> down
		AeroSpec Aero;
		EngineSpec Engine;
		DriveSpec Drive;
		RcsSpec Rcs;
		FbwSpec Fbw;
		ContactSpec Contacts[MaxContacts];
		int NumContacts = 0;

		double AspectRatio() const { return Span * Span / WingArea; }
		double InducedDragFactor() const { return 1.0 / (Pi * Aero.OswaldEfficiency * AspectRatio()); }
		double CLMax(int FlapStage) const
		{
			const int S = FlapStage < 0 ? 0 : (FlapStage > 2 ? 2 : FlapStage);
			return Aero.CLalpha * (Aero.AlphaStall - Aero.Alpha0) + Aero.FlapCL[S];
		}

		bool AddContact(const ContactSpec& C)
		{
			if (NumContacts >= MaxContacts)
			{
				return false;
			}
			Contacts[NumContacts++] = C;
			return true;
		}
	};

	/** Spring rate that compresses a leg by StaticCompression under Load newtons. */
	inline double SpringForStaticLoad(double Load, double StaticCompression) { return Load / StaticCompression; }

	/** Damping for ratio Zeta on a leg carrying SprungMass. */
	inline double DampingForRatio(double Stiffness, double SprungMass, double Zeta) { return 2.0 * Zeta * std::sqrt(Stiffness * SprungMass); }

	/**
	 * The default aircraft: a two-seat light sport plane (original placeholder design), tricycle
	 * gear, 11 m wing, ~28 m/s clean stall at sea level, ~80 m/s top speed.
	 * Geometry matches the placeholder airframe AAVAircraft builds (Plugins/AVFlight/README.md).
	 */
	inline AircraftSpec MakeLightSportSpec(double DesignGravity = 9.81)
	{
		AircraftSpec S;
		const double Mass = S.EmptyMass + S.FuelCapacity;
		const double Weight = Mass * DesignGravity;

		// Tricycle: mains 0.45 m behind the CG, nose wheel 2.0 m ahead -> 18 % of the weight on the nose.
		const double NoseX = 2.0, MainX = -0.45;
		const double NoseShare = -MainX / (NoseX - MainX);
		const double MainShare = (1.0 - NoseShare) * 0.5;
		const double StaticCompression = 0.12;

		ContactSpec Nose;
		Nose.Kind = ContactKind::Gear;
		Nose.Attach = {NoseX, 0.0, -0.5};
		Nose.Length = 0.83; // a touch longer than the mains: sits level, rotates cleanly
		Nose.WheelRadius = 0.2;
		Nose.Stiffness = SpringForStaticLoad(Weight * NoseShare, StaticCompression);
		Nose.Damping = DampingForRatio(Nose.Stiffness, Mass * NoseShare, 0.7);
		Nose.bSteerable = true;
		Nose.bBraked = false;
		S.AddContact(Nose);

		for (int SideIndex = 0; SideIndex < 2; ++SideIndex)
		{
			const double Side = SideIndex == 0 ? -1.0 : 1.0;
			ContactSpec Main;
			Main.Kind = ContactKind::Gear;
			Main.Attach = {MainX, 1.3 * Side, -0.5};
			Main.Length = 0.8;
			Main.WheelRadius = 0.25;
			Main.Stiffness = SpringForStaticLoad(Weight * MainShare, StaticCompression);
			Main.Damping = DampingForRatio(Main.Stiffness, Mass * MainShare, 0.7);
			Main.bBraked = true;
			S.AddContact(Main);
		}

		// Hull skid points: prop/nose, belly, tail, wingtips, canopy and fin top (for flips).
		auto Hull = [&S, Weight](DVec3 Point, DVec3 Outward, double Depth)
		{
			ContactSpec H;
			H.Kind = ContactKind::Hull;
			H.Dir = Outward.Normalized();
			H.Attach = Point - H.Dir * Depth;
			H.Length = Depth;
			H.WheelRadius = 0.0;
			H.Stiffness = SpringForStaticLoad(Weight, 0.05);
			H.Damping = DampingForRatio(H.Stiffness, Weight / 9.81 * 0.5, 0.9);
			H.MaxCompression = Depth;
			H.LateralFriction = 0.6;
			H.CrashSpeed = 7.0;
			S.AddContact(H);
		};
		Hull({2.55, 0.0, -0.62}, {0.3, 0.0, -1.0}, 0.4);   // spinner / prop arc bottom
		Hull({0.0, 0.0, -0.62}, {0.0, 0.0, -1.0}, 0.4);    // belly
		Hull({-4.6, 0.0, -0.1}, {-0.3, 0.0, -1.0}, 0.4);   // tail bumper
		Hull({-0.3, 5.5, -0.35}, {0.0, 0.3, -1.0}, 0.3);   // right wingtip
		Hull({-0.3, -5.5, -0.35}, {0.0, -0.3, -1.0}, 0.3); // left wingtip
		Hull({0.5, 0.0, 1.05}, {0.0, 0.0, 1.0}, 0.4);      // canopy top
		Hull({-4.6, 0.0, 1.7}, {0.0, 0.0, 1.0}, 0.4);      // fin top
		// WS6: the vacuum drive (about 2.6 g at full load) and an airframe that survives Mach.
		S.Drive.MaxThrust = 32000.0;
		S.Aero.WaveDragMax = 0.35;
		return S;
	}

	// --- Runtime inputs ---------------------------------------------------------------------------

	struct Controls
	{
		double Pitch = 0.0;     // -1..1, +1 = stick back (nose up)
		double Roll = 0.0;      // -1..1, +1 = roll right
		double Yaw = 0.0;       // -1..1, +1 = right pedal (nose right, steer right)
		double Throttle = 0.0;  // 0..1 commanded
		double Brake = 0.0;     // 0..1
		bool bParkingBrake = false;
		int FlapStage = 0;      // 0..2
		bool bGearDown = true;
		bool bEngineOn = true;
		bool bDrive = false;    // vacuum drive armed: throttle commands it too
		AssistMode Assist = AssistMode::Assist;
	};

	/** Environment at the aircraft, frame-local axes (from IAVEnvironmentQuery + the frame). */
	struct Environment
	{
		DVec3 Gravity;          // m/s²
		DVec3 Wind;             // m/s, air velocity relative to the surface
		double Density = 1.225; // kg/m³
		double Temperature = 288.15; // K
		DVec3 FrameSpin;        // rad/s, the body's spin in frame-local axes (pseudo-forces)
	};

	struct GroundHit
	{
		double Distance = 0.0;  // along the ray, metres
		DVec3 Normal{0.0, 0.0, 1.0};
	};

	/** Ground raycasts, frame-local metres. Unreal implements it with scene traces. */
	struct IGroundQuery
	{
		virtual ~IGroundQuery() = default;
		virtual bool Raycast(const DVec3& Start, const DVec3& UnitDir, double Length, GroundHit& Out) const = 0;
	};

	/** Analytic sphere of radius Radius (+ optional flat-topped plateau) — tests and fallbacks. */
	struct SphereGround final : IGroundQuery
	{
		double Radius = 500000.0;
		explicit SphereGround(double InRadius) : Radius(InRadius) {}

		bool Raycast(const DVec3& Start, const DVec3& D, double Length, GroundHit& Out) const override
		{
			// |S + tD|² = R²  ->  t² + 2(S·D)t + |S|² - R² = 0, first root in [0, Length].
			const double B = Dot(Start, D);
			const double C = Start.LengthSquared() - Radius * Radius;
			if (C <= 0.0)
			{
				Out.Distance = 0.0; // starts inside the ground: fully compressed
				Out.Normal = Start.Normalized();
				return true;
			}
			const double Disc = B * B - C;
			if (Disc < 0.0)
			{
				return false;
			}
			// C / (-B + sqrt) avoids cancellation at 500 km radius.
			const double Root = std::sqrt(Disc);
			const double T = (B < 0.0) ? C / (-B + Root) : -B - Root;
			if (T < 0.0 || T > Length)
			{
				return false;
			}
			Out.Distance = T;
			Out.Normal = (Start + D * T).Normalized();
			return true;
		}
	};

	// --- State ------------------------------------------------------------------------------------

	struct ContactState
	{
		bool bInContact = false;
		double Compression = 0.0;   // m
		double Force = 0.0;         // N, normal load
		double SteerAngle = 0.0;    // rad
		double GroundShift = 0.0;   // m: a sudden jump of the ground under a resting point, still being eased in (see GroundJump)
	};

	/** Derived each step for instruments, audio and tests. */
	struct AirData
	{
		double Density = 0.0;
		double TrueAirspeed = 0.0;  // m/s
		double Qbar = 0.0;          // Pa
		double Mach = 0.0;
		double Alpha = 0.0;         // rad
		double Beta = 0.0;          // rad
		double CL = 0.0;
		double CD = 0.0;
		double Thrust = 0.0;        // N
		DVec3 SpecificForceBody;    // m/s², non-gravitational acceleration in body axes (what you feel)
		double StallSpeed = 0.0;    // m/s at the current density, mass and flaps (1 g)
		bool bStalled = false;
		double RcsAuthority = 0.0;  // 0..1
	};

	enum class FlightPhase : uint8_t
	{
		Parked,     // frozen in place (no pilot, at rest on its gear)
		Grounded,   // weight on wheels
		Airborne,
		Crashed,
	};

	struct State
	{
		DVec3 Position;             // frame-local m
		DVec3 Velocity;             // frame-local m/s (relative to the rotating surface)
		DQuat Orientation;          // body -> frame
		DVec3 AngularVelocity;      // body axes, rad/s (DQuat algebra)
		double Fuel = 150.0;        // kg
		double EngineSpool = 0.0;   // 0..1 actual throttle
		double DriveSpool = 0.0;    // 0..1 actual vacuum-drive output
		double GearExtension = 1.0; // 0 = up, 1 = down and locked
		double FlapExtension = 0.0; // 0..1 (stage / 2)
		double Elevator = 0.0, Aileron = 0.0, Rudder = 0.0; // normalised actual deflections
		double PitchIntegrator = 0.0, RollIntegrator = 0.0;
		double GroundHeadingRef = 0.0;  // rad, heading the ground hold steers to
		DVec3 GroundTrackOrigin;        // frame-local m, a point on the line it holds
		double GroundHeadingIntegrator = 0.0;
		bool bGroundHeadingValid = false;
		ContactState Contacts[MaxContacts];
		int WheelsOnGround = 0;
		bool bHullContact = false;
		double AirborneTime = 0.0;  // s since the last wheel or hull contact (0 while touching)
		FlightPhase Phase = FlightPhase::Grounded;
		AirData Air;
		double Time = 0.0;          // s simulated

		double Mass(const AircraftSpec& S) const { return S.EmptyMass + (Fuel > 0.0 ? Fuel : 0.0); }
		bool HasWeightOnWheels() const { return WheelsOnGround > 0; }
	};

	// --- Axis conventions -----------------------------------------------------------------------

	/** Flight-convention body rates (p, q, r) from the algebra angular velocity. */
	inline DVec3 RatesFromOmega(const DVec3& W) { return {-W.X, -W.Y, W.Z}; }
	inline DVec3 OmegaFromRates(const DVec3& PQR) { return {-PQR.X, -PQR.Y, PQR.Z}; }
	/** Algebra torque from flight-convention moments (L roll-right +, M nose-up +, N nose-right +). */
	inline DVec3 TorqueFromMoments(double L, double M, double N) { return {-L, -M, N}; }

	// --- Atmosphere & aerodynamics --------------------------------------------------------------

	inline double SpeedOfSound(double TemperatureK) { return std::sqrt(1.4 * 287.05 * (TemperatureK > 1.0 ? TemperatureK : 1.0)); }

	/** Smooth 0..1 blend from attached to separated flow around the stall angle. */
	inline double StallBlend(const AeroSpec& A, double Alpha)
	{
		const double X = (std::fabs(Alpha) - A.AlphaStall) / A.StallBlendWidth;
		return 1.0 / (1.0 + std::exp(-4.0 * X));
	}

	inline double LiftCoefficient(const AircraftSpec& S, double Alpha, double FlapExtension)
	{
		const AeroSpec& A = S.Aero;
		const double Sigma = StallBlend(A, Alpha);
		const double Linear = A.CLalpha * (Alpha - A.Alpha0);
		const double SinA = std::sin(Alpha);
		const double Plate = 2.0 * SinA * std::fabs(SinA) * std::cos(Alpha);
		const double Flap = FlapExtension * A.FlapCL[2];
		return (1.0 - Sigma) * (Linear + Flap) + Sigma * Plate;
	}

	inline double DragCoefficient(const AircraftSpec& S, double Alpha, double FlapExtension, double GearExtension, double Mach)
	{
		const AeroSpec& A = S.Aero;
		const double Sigma = StallBlend(A, Alpha);
		const double Linear = A.CLalpha * (Alpha - A.Alpha0) + FlapExtension * A.FlapCL[2];
		const double SinA = std::sin(Alpha);
		const double WaveRaw = Mach > A.CriticalMach ? 20.0 * std::pow(Mach - A.CriticalMach, 4.0) : 0.0;
		const double Wave = WaveRaw < A.WaveDragMax ? WaveRaw : A.WaveDragMax;
		return A.CD0 + (1.0 - Sigma) * S.InducedDragFactor() * Linear * Linear + Sigma * 2.0 * SinA * SinA
			+ GearExtension * A.GearCD + FlapExtension * A.FlapCD[2] + Wave;
	}

	/** 1 g stall speed (m/s); infinite in vacuum. */
	inline double StallSpeed(const AircraftSpec& S, double Mass, double Gravity, double Density, int FlapStage)
	{
		if (Density <= 1e-9)
		{
			return 1e30;
		}
		return std::sqrt(2.0 * Mass * Gravity / (Density * S.WingArea * S.CLMax(FlapStage)));
	}

	inline double ThrustAvailable(const EngineSpec& E, double Density, double Tas, double Spool)
	{
		if (Density <= 0.0 || Spool <= 0.0)
		{
			return 0.0;
		}
		const double Lapse = std::pow(Density / SeaLevelDensityRef, E.DensityExponent);
		const double SpeedFactor = Clamp(1.0 - Tas / E.ThrustZeroSpeed, 0.0, 1.0);
		return E.StaticThrust * Spool * Lapse * SpeedFactor;
	}

	// --- Attitude relative to the local horizon --------------------------------------------------

	struct HorizonAttitude
	{
		double Pitch = 0.0;    // rad, nose above the horizon +
		double Roll = 0.0;     // rad, right wing down +
		double Heading = 0.0;  // rad, 0 = north (towards the spin axis +Z), clockwise seen from above
	};

	/**
	 * Up is away from the body centre; north is the frame's +Z (spin axis) projected on the local
	 * horizon. At the poles north is undefined; the frame's +X stands in so headings stay finite.
	 */
	inline HorizonAttitude ComputeHorizon(const DVec3& Position, const DQuat& Orientation)
	{
		HorizonAttitude H;
		const DVec3 Up = Position.Normalized();
		DVec3 North = DVec3{0.0, 0.0, 1.0} - Up * Up.Z;
		if (North.LengthSquared() < 1e-10)
		{
			North = DVec3{1.0, 0.0, 0.0} - Up * Up.X;
		}
		North = North.Normalized();
		const DVec3 East = Cross(Up, North); // body algebra: X forward, Y right, Z up => Y = Z x X
		const DVec3 F = Orientation.Rotate({1.0, 0.0, 0.0});
		const DVec3 R = Orientation.Rotate({0.0, 1.0, 0.0});
		const DVec3 U = Orientation.Rotate({0.0, 0.0, 1.0});
		const double SinPitch = Clamp(Dot(F, Up), -1.0, 1.0);
		H.Pitch = std::asin(SinPitch);
		// Near the vertical heading and roll are degenerate (gimbal lock) and atan2 of two tiny
		// numbers flips between opposite readings (Kanpeki: 181/359 nose-down after a wormhole
		// arrival). Fade to the yaw-absorbs-roll convention: heading from the canopy top (it points
		// along the heading when the nose is down, against it when up), roll 0.
		const double CosPitch = std::sqrt(std::fmax(0.0, 1.0 - SinPitch * SinPitch));
		const double W = Clamp((CosPitch - 0.02) / 0.08, 0.0, 1.0);
		H.Roll = W * std::atan2(-Dot(R, Up), Dot(U, Up));
		DVec3 Dir = (F - Up * SinPitch) * W;
		if (W < 1.0)
		{
			const DVec3 Top = (U - Up * Dot(U, Up)) * (SinPitch > 0.0 ? -1.0 : 1.0);
			const double TopLen = Top.Length();
			const double FLen = Dir.Length();
			Dir = (FLen > 1e-12 ? Dir * (W / FLen) : DVec3{}) + (TopLen > 1e-12 ? Top * ((1.0 - W) / TopLen) : DVec3{});
		}
		double Hd = std::atan2(Dot(Dir, East), Dot(Dir, North));
		if (Hd < 0.0)
		{
			Hd += TwoPi;
		}
		H.Heading = Hd;
		return H;
	}

	/** Orientation level with the local horizon at Position, nose towards the given heading direction. */
	inline DQuat LevelOrientation(const DVec3& Position, const DVec3& ForwardHint)
	{
		const DVec3 Up = Position.Normalized();
		DVec3 F = ForwardHint - Up * Dot(ForwardHint, Up);
		if (F.LengthSquared() < 1e-12)
		{
			F = DVec3{1.0, 0.0, 0.0} - Up * Up.X;
		}
		F = F.Normalized();
		const DVec3 R = Cross(Up, F);
		// Rotation matrix with columns F, R, Up (body X, Y, Z in frame axes) -> quaternion.
		const double M00 = F.X, M01 = R.X, M02 = Up.X;
		const double M10 = F.Y, M11 = R.Y, M12 = Up.Y;
		const double M20 = F.Z, M21 = R.Z, M22 = Up.Z;
		const double Tr = M00 + M11 + M22;
		DQuat Q;
		if (Tr > 0.0)
		{
			const double S = std::sqrt(Tr + 1.0) * 2.0;
			Q = {0.25 * S, (M21 - M12) / S, (M02 - M20) / S, (M10 - M01) / S};
		}
		else if (M00 > M11 && M00 > M22)
		{
			const double S = std::sqrt(1.0 + M00 - M11 - M22) * 2.0;
			Q = {(M21 - M12) / S, 0.25 * S, (M01 + M10) / S, (M02 + M20) / S};
		}
		else if (M11 > M22)
		{
			const double S = std::sqrt(1.0 + M11 - M00 - M22) * 2.0;
			Q = {(M02 - M20) / S, (M01 + M10) / S, 0.25 * S, (M12 + M21) / S};
		}
		else
		{
			const double S = std::sqrt(1.0 + M22 - M00 - M11) * 2.0;
			Q = {(M10 - M01) / S, (M02 + M20) / S, (M12 + M21) / S, 0.25 * S};
		}
		return Q.Normalized();
	}

	// --- Fly-by-wire -----------------------------------------------------------------------------

	struct SurfaceCommand
	{
		double Elevator = 0.0, Aileron = 0.0, Rudder = 0.0; // normalised -1..1
	};

	/**
	 * Turns stick input into surface commands. Gains are scheduled by q̄_ref / q̄ because surface
	 * authority grows with q̄; the roll channel adds a model-based feed-forward (the steady roll
	 * rate a deflection gives, from Clδa and Clp) so it tracks without waiting for the integrator.
	 * On the ground the Assist law falls back to direct stick and pre-loads its integrators for a
	 * bumpless hand-over at lift-off.
	 */
	inline SurfaceCommand FlyByWire(const AircraftSpec& S, const Controls& C, const AirData& Air, const DVec3& PQR,
		double BankAngle, double PitchAngle, double Gravity, bool bOnGround, double Dt, double& PitchI, double& RollI)
	{
		const FbwSpec& F = S.Fbw;
		const AeroSpec& A = S.Aero;
		SurfaceCommand Out;
		const double Sched = Clamp(F.QbarRef / (Air.Qbar > F.QbarMin ? Air.Qbar : F.QbarMin), 0.0, F.QbarRef / F.QbarMin);
		const double P = PQR.X, Q = PQR.Y, R = PQR.Z;

		switch (C.Assist)
		{
		case AssistMode::Direct:
			Out = {C.Pitch, C.Roll, C.Yaw};
			PitchI = 0.0;
			RollI = 0.0;
			break;

		case AssistMode::Stability:
			Out.Elevator = C.Pitch - F.DampPitch * Q * Sched;
			Out.Aileron = C.Roll - F.DampRoll * P * Sched;
			Out.Rudder = C.Yaw + (F.BetaGain * Air.Beta - F.DampYaw * R) * Sched;
			PitchI = 0.0;
			RollI = 0.0;
			break;

		case AssistMode::Assist:
		default:
		{
			if (bOnGround)
			{
				// Direct law, except that nose-up elevator is capped by the room left to the lift-off
				// angle of attack and to the tail-strike attitude (minus a pitch-rate damper), so
				// a held pull rotates to the lift-off attitude and waits there for flying speed.
				// The integrators track the output, so lift-off hands over without a bump.
				Out = {C.Pitch, C.Roll, C.Yaw};
				const double LiftoffAlpha = A.AlphaStall - F.AlphaLimitMargin - F.RotationAlphaMargin;
				const double AlphaRoom = Air.TrueAirspeed > 5.0 ? LiftoffAlpha - Air.Alpha : F.RotationPitchLimit;
				const double PitchRoom = F.RotationPitchLimit - PitchAngle;
				const double Room = AlphaRoom < PitchRoom ? AlphaRoom : PitchRoom;
				const double UpCap = (F.RotationGain * Room - F.RotationDamp * Q) * Sched;
				if (Out.Elevator > UpCap)
				{
					Out.Elevator = UpCap;
				}
				PitchI = Clamp(Out.Elevator, -1.0, 1.0);
				RollI = 0.0;
				break;
			}

			// Roll: rate command. Stick centred: wings level (AutoLevel) or bank hold with
			// protection beyond BankLimit.
			double PCmd = C.Roll * F.MaxRollRate;
			if (std::fabs(C.Roll) < 0.05)
			{
				if (F.bAutoLevel)
				{
					PCmd = Clamp(-F.AutoLevelGain * BankAngle, -F.AutoLevelMaxRate, F.AutoLevelMaxRate);
				}
				else if (std::fabs(BankAngle) > F.BankLimit)
				{
					PCmd = -Sign(BankAngle) * Clamp(std::fabs(BankAngle) - F.BankLimit, 0.0, 0.5) * 2.0;
				}
			}
			const double V = Air.TrueAirspeed > 15.0 ? Air.TrueAirspeed : 15.0;
			const double FeedForward = (A.ClAileron > 0.0 && A.MaxAileron > 0.0)
				? PCmd * (-A.ClP * S.Span / (2.0 * V)) / (A.ClAileron * A.MaxAileron) : 0.0;
			const double RollErr = PCmd - P;
			RollI = Clamp(RollI + F.RollKi * RollErr * Sched * Dt, -0.5, 0.5);
			Out.Aileron = FeedForward + F.RollKp * RollErr * Sched + RollI;

			// Pitch: rate command / flight-path hold, AoA protection. In a bank, a level coordinated
			// turn needs a steady body pitch rate q = g sinφ tanφ / V; adding it keeps the nose up
			// with the stick centred (what a C* law does), so a released bank is a level turn.
			const double TurnComp = std::fabs(BankAngle) < 70.0 * DegToRad
				? Gravity * std::sin(BankAngle) * std::tan(BankAngle) / V : 0.0;
			double QCmd = C.Pitch * F.MaxPitchRate + TurnComp;
			const double AlphaLimit = A.AlphaStall - F.AlphaLimitMargin;
			// Soft AoA limiter: the pitch-rate command is capped by a ramp that reaches zero at the
			// limit, so the nose eases onto it instead of bouncing off it.
			const double AlphaExcess = Air.Alpha - AlphaLimit;
			const double QCap = -F.AlphaLimitGain * AlphaExcess;
			if (QCmd > QCap)
			{
				QCmd = QCap;
			}
			// Attitude protection: the law will not hold the nose above PitchUpLimit (no tailslides
			// from a held pull) or below PitchDownLimit. Direct law is for aerobatics.
			const double CosBank = std::cos(BankAngle);
			if (CosBank > 0.3)
			{
				const double UpLimit = (C.bDrive && S.Drive.MaxThrust > 0.0) ? F.DrivePitchUpLimit : F.PitchUpLimit;
				const double UpCap = F.AttitudeGain * (UpLimit - PitchAngle) / CosBank;
				const double DownCap = F.AttitudeGain * (-F.PitchDownLimit - PitchAngle) / CosBank;
				QCmd = Clamp(QCmd, DownCap < UpCap ? DownCap : UpCap, UpCap);
			}
			const double PitchErr = QCmd - Q;
			// Anti-windup: while protecting AoA the integrator may only unwind (push).
			if (!(AlphaExcess > 0.0 && PitchErr > 0.0))
			{
				PitchI = Clamp(PitchI + F.PitchKi * PitchErr * Sched * Dt, -1.0, 1.0);
			}
			Out.Elevator = F.PitchKp * PitchErr * Sched + PitchI;

			// Yaw: pedal = yaw-rate command on top of automatic turn coordination (null sideslip).
			Out.Rudder = C.Yaw + (F.BetaGain * Air.Beta + F.YawKp * (C.Yaw * F.MaxYawRate - R) * 0.3) * Sched;
			break;
		}
		}

		Out.Elevator = Clamp(Out.Elevator, -1.0, 1.0);
		Out.Aileron = Clamp(Out.Aileron, -1.0, 1.0);
		Out.Rudder = Clamp(Out.Rudder, -1.0, 1.0);
		return Out;
	}

	/**
	 * Assist on the wheels with the pedals centred: extra pedal (rudder + nose-wheel steering, -1..1)
	 * that holds the heading the pedals were released at. Pedals in use, or airborne, re-captures
	 * the reference, so it never fights the pilot and hands over to the in-flight law cleanly.
	 */
	inline double GroundHeadingHold(const FbwSpec& F, const Controls& C, bool bOnGround, double Heading, double YawRate,
		double GroundSpeed, double Dt, State& St)
	{
		const bool bEligible = F.bGroundHeadingHold && C.Assist == AssistMode::Assist && bOnGround && std::fabs(C.Yaw) < 0.05;
		if (!bEligible || !St.bGroundHeadingValid)
		{
			St.GroundHeadingRef = Heading;
			St.GroundTrackOrigin = St.Position;
			St.GroundHeadingIntegrator = 0.0;
			St.bGroundHeadingValid = bEligible;
			return 0.0;
		}
		if (GroundSpeed <= F.GroundHeadingMinSpeed)
		{
			// Too slow to steer: keep the reference (the heading it stood at), do nothing yet.
			St.GroundHeadingIntegrator = 0.0;
			return 0.0;
		}
		// Cross-track: how far right of the captured line the aircraft is (same north/east as
		// ComputeHorizon), turned into a heading correction towards a point ahead on the line.
		const DVec3 Up = St.Position.Normalized();
		DVec3 North = DVec3{0.0, 0.0, 1.0} - Up * Up.Z;
		if (North.LengthSquared() < 1e-10) { North = DVec3{1.0, 0.0, 0.0} - Up * Up.X; }
		North = North.Normalized();
		const DVec3 East = Cross(Up, North);
		const DVec3 Right = East * std::cos(St.GroundHeadingRef) - North * std::sin(St.GroundHeadingRef);
		const double CrossTrack = Dot(St.Position - St.GroundTrackOrigin, Right);
		const double Lookahead = std::fmax(20.0, GroundSpeed * F.GroundTrackLookahead);
		double Err = Heading - St.GroundHeadingRef + std::atan(CrossTrack / Lookahead); // + = steer left
		while (Err > Pi) { Err -= TwoPi; }
		while (Err < -Pi) { Err += TwoPi; }
		St.GroundHeadingIntegrator = Clamp(St.GroundHeadingIntegrator - F.GroundHeadingKi * Err * Dt, -0.4, 0.4);
		return Clamp(-F.GroundHeadingKp * Err - F.GroundHeadingKd * YawRate + St.GroundHeadingIntegrator, -1.0, 1.0);
	}

	// --- Contacts ---------------------------------------------------------------------------------

	/** What SolveContacts needs besides the rigid-body state (shared by every AVFlight vehicle). */
	struct ContactInputs
	{
		const ContactSpec* Specs = nullptr;
		int NumContacts = 0;
		double GearExtension = 1.0;   // gear legs only touch at > 0.98 (down and locked)
		double Brake = 0.0;           // 0..1 on braked legs (parking brake already folded in)
		double Steer = 0.0;           // -1..1 pedal for steerable legs
		double MaxSteerAngle = 0.0;   // rad at taxi speed
		double MaxSteerTurnRate = 0.0; // rad/s cap on the yaw rate full steering gives (0 = none)
		double Mass = 1.0;            // kg
		/** > 0: a compression change of more than this in one step, beyond what the point's own
		 *  speed explains, is the ground itself jumping (streamed terrain swapping a coarser mesh
		 *  for a finer one under a parked vehicle), not an impact. It is eased in at GroundJumpRate
		 *  instead of kicking the vehicle with a spring force. 0 = off. */
		double GroundJump = 0.0;      // m per step
		double GroundJumpRate = 0.3;  // m/s
		/** Body-axis inverse inertia (1/kg m²). Non-zero: friction is also limited so it cannot reverse a
		 *  point's slip through the body's rotation within a step. A slender ship on wide-set feet has a
		 *  small roll inertia, and the plain linear limit let the feet's friction overshoot and spin it up
		 *  (explicit damping past its stability limit). Zero: the linear limit only (aircraft, saucer). */
		DVec3 InvInertia;
	};

	struct ContactResult
	{
		DVec3 ForceFrame;             // frame axes
		DVec3 TorqueBody;             // body axes (algebra): TorqueSeed + every contact's torque
		int Wheels = 0;               // gear legs touching
		bool bHull = false;           // any hull point touching
		double MaxImpactSpeed = 0.0;  // m/s, largest new-contact closing speed
		bool bCrash = false;          // a point arrived faster than its crash speed, or a strut bottomed hard
	};

	/**
	 * Every contact point against the ground for one step: ray per point, spring-damper normal
	 * force, tyre/skid friction clamped so it can never reverse a contact within the step.
	 * Ground may be null (no contacts). States holds one ContactState per spec, updated in place.
	 */
	inline ContactResult SolveContacts(const ContactInputs& In, const IGroundQuery* Ground, const DVec3& Position, const DVec3& Velocity,
		const DQuat& Q, const DVec3& OmegaFrame, double Dt, ContactState* States, const DVec3& TorqueSeed = DVec3{})
	{
		ContactResult Out;
		DVec3 ContactForce; // frame axes
		DVec3 TorqueBody = TorqueSeed; // contact torques accumulate onto the caller's sum, in order
		int Wheels = 0;
		bool bHull = false;
		double MaxImpact = 0.0;
		bool bCrash = false;
		const double Mass = In.Mass;
		if (Ground)
		{
			GroundHit Hits[MaxContacts];
			bool bHit[MaxContacts] = {};
			int InContact = 0;
			for (int I = 0; I < In.NumContacts; ++I)
			{
				const ContactSpec& CS = In.Specs[I];
				const bool bActive = CS.Kind == ContactKind::Hull || In.GearExtension > 0.98;
				if (bActive)
				{
					const DVec3 Start = Position + Q.Rotate(CS.Attach);
					const DVec3 Dir = Q.Rotate(CS.Dir);
					bHit[I] = Ground->Raycast(Start, Dir, CS.Length, Hits[I]);
					InContact += bHit[I] ? 1 : 0;
				}
			}
			const double MassShare = Mass / (InContact > 0 ? InContact : 1);
			const double GroundSpeed = Velocity.Length();
			// Steering authority: the taxi angle, fading with speed, and never more than gives
			// MaxSteerTurnRate (wheelbase = steered legs to the mean of the fixed legs).
			double SteerLimit = In.MaxSteerAngle * Clamp(1.0 - GroundSpeed / 30.0, 0.15, 1.0);
			if (In.MaxSteerTurnRate > 0.0 && GroundSpeed > 0.1)
			{
				double SteerX = 0.0, FixedX = 0.0;
				int NSteer = 0, NFixed = 0;
				for (int I = 0; I < In.NumContacts; ++I)
				{
					const ContactSpec& CS = In.Specs[I];
					if (CS.Kind != ContactKind::Gear) { continue; }
					if (CS.bSteerable) { SteerX += CS.Attach.X; ++NSteer; } else { FixedX += CS.Attach.X; ++NFixed; }
				}
				const double Wheelbase = (NSteer > 0 && NFixed > 0) ? std::fabs(SteerX / NSteer - FixedX / NFixed) : 0.0;
				if (Wheelbase > 0.1)
				{
					const double RateLimit = std::atan(In.MaxSteerTurnRate * Wheelbase / GroundSpeed);
					SteerLimit = RateLimit < SteerLimit ? RateLimit : SteerLimit;
				}
			}
			for (int I = 0; I < In.NumContacts; ++I)
			{
				const ContactSpec& CS = In.Specs[I];
				ContactState& CSt = States[I];
				const bool bWasInContact = CSt.bInContact;
				CSt.SteerAngle = CS.bSteerable ? In.Steer * SteerLimit : 0.0;
				if (!bHit[I])
				{
					CSt.bInContact = false;
					CSt.Compression = 0.0;
					CSt.Force = 0.0;
					CSt.GroundShift = 0.0;
					continue;
				}
				const DVec3 Start = Position + Q.Rotate(CS.Attach);
				const DVec3 Dir = Q.Rotate(CS.Dir);
				const GroundHit& H = Hits[I];
				const DVec3 N = H.Normal;
				const DVec3 Point = Start + Dir * H.Distance;
				const DVec3 Arm = Point - Position;
				const DVec3 VPoint = Velocity + Cross(OmegaFrame, Arm);
				const double Vn = Dot(VPoint, N); // < 0: closing on the ground
				double X = CS.Length - H.Distance;
				if (In.GroundJump > 0.0)
				{
					if (bWasInContact)
					{
						// The point's own motion explains about -Vn·Dt of compression change; more than
						// GroundJump beyond that within one step is the ground moving under it.
						const double Jump = (X - CSt.GroundShift - CSt.Compression) + Vn * Dt;
						if (std::fabs(Jump) > In.GroundJump)
						{
							CSt.GroundShift += Jump;
						}
					}
					else
					{
						CSt.GroundShift = 0.0;
					}
					const double Ease = In.GroundJumpRate * Dt;
					CSt.GroundShift = CSt.GroundShift > Ease ? CSt.GroundShift - Ease : (CSt.GroundShift < -Ease ? CSt.GroundShift + Ease : 0.0);
					X -= CSt.GroundShift;
				}

				if (!bWasInContact && -Vn > MaxImpact)
				{
					MaxImpact = -Vn;
				}
				if (!bWasInContact && -Vn > CS.CrashSpeed)
				{
					bCrash = true;
				}

				double Spring = CS.Stiffness * X;
				if (X > CS.MaxCompression)
				{
					Spring += CS.Stiffness * 20.0 * (X - CS.MaxCompression);
					if (CS.Kind == ContactKind::Gear && -Vn > CS.CrashSpeed * 0.75)
					{
						bCrash = true; // strut bottomed out hard: gear collapse
					}
				}
				// Vn > 0: the strut is extending. Oleo struts meter rebound harder than compression,
				// so a bump at speed does not throw the aircraft into the air.
				const double Damp = CS.Damping * (Vn > 0.0 ? CS.ReboundDampingScale : 1.0);
				double Normal = Spring - Damp * Vn;
				if (Normal < 0.0) { Normal = 0.0; }

				DVec3 F = N * Normal;
				const DVec3 Vt = VPoint - N * Vn;
				double MaxFriction = MassShare * Vt.Length() / Dt; // never reverse within a step
				if (In.InvInertia.X > 0.0 && Vt.LengthSquared() > 1e-12)
				{
					// Effective mass at the point along the slip, with every touching point pushing the
					// same way (conservative): 1/m_eff = 1/m_share + n (r x t)·I⁻¹(r x t).
					const DVec3 C = Cross(Q.Unrotate(Arm), Q.Unrotate(Vt.Normalized()));
					const double KAng = C.X * C.X * In.InvInertia.X + C.Y * C.Y * In.InvInertia.Y + C.Z * C.Z * In.InvInertia.Z;
					MaxFriction = Vt.Length() / (Dt * (1.0 / MassShare + InContact * KAng));
				}
				if (CS.Kind == ContactKind::Gear)
				{
					const DVec3 WheelFwdBody = DVec3{std::cos(CSt.SteerAngle), std::sin(CSt.SteerAngle), 0.0};
					DVec3 Fwd = Q.Rotate(WheelFwdBody);
					Fwd = (Fwd - N * Dot(Fwd, N)).Normalized();
					const DVec3 Lat = Cross(N, Fwd);
					const double VLong = Dot(Vt, Fwd);
					const double VLat = Dot(Vt, Lat);
					const double Brake = CS.bBraked ? Clamp(In.Brake, 0.0, 1.0) : 0.0;
					const double MuLong = CS.RollingFriction + CS.BrakeFriction * Brake;
					DVec3 Ft = Fwd * (-MuLong * Normal * Clamp(VLong / 0.3, -1.0, 1.0))
						+ Lat * (-CS.LateralFriction * Normal * Clamp(VLat / 0.5, -1.0, 1.0));
					const double FtLen = Ft.Length();
					if (FtLen > MaxFriction && FtLen > 0.0) { Ft = Ft * (MaxFriction / FtLen); }
					F += Ft;
					++Wheels;
				}
				else
				{
					const double VtLen = Vt.Length();
					if (VtLen > 1e-6)
					{
						const double Ft = CS.LateralFriction * Normal * Clamp(VtLen / 0.3, 0.0, 1.0);
						F += Vt * (-(Ft < MaxFriction ? Ft : MaxFriction) / VtLen);
					}
					bHull = true;
				}

				CSt.bInContact = true;
				CSt.Compression = X;
				CSt.Force = Normal;
				ContactForce += F;
				TorqueBody += Cross(Q.Unrotate(Arm), Q.Unrotate(F));
			}
		}
		Out.ForceFrame = ContactForce;
		Out.TorqueBody = TorqueBody;
		Out.Wheels = Wheels;
		Out.bHull = bHull;
		Out.MaxImpactSpeed = MaxImpact;
		Out.bCrash = bCrash;
		return Out;
	}

	// --- The step --------------------------------------------------------------------------------

	struct StepDiagnostics
	{
		DVec3 AeroForceBody, ThrustForceBody, ContactForceFrame;
		DVec3 TorqueBody;
		double MaxImpactSpeed = 0.0; // m/s, largest new-contact closing speed this step
	};

	/**
	 * A frozen airframe (parked or wrecked) is at rest on the ground: its air data must say so,
	 * or the speed tape, g meter and sound keep the last flying values forever.
	 */
	inline void ClearAirDataAtRest(State& St, const Environment& Env)
	{
		AirData& A = St.Air;
		A.Density = Env.Density;
		A.TrueAirspeed = 0.0;
		A.Qbar = 0.0;
		A.Mach = 0.0;
		A.Alpha = 0.0;
		A.Beta = 0.0;
		A.CL = 0.0;
		A.CD = 0.0;
		A.Thrust = 0.0;
		A.bStalled = false;
		A.SpecificForceBody = St.Orientation.Unrotate(Env.Gravity * -1.0); // the ground holds it up: 1 g
	}

	/**
	 * Advance State by Dt seconds. Ground may be null (no contacts: deep space or tests).
	 * A Parked aircraft stays frozen until UnPark(); a Crashed one stays where it came to rest.
	 */
	inline void Step(const AircraftSpec& S, const Controls& C, const Environment& Env, const IGroundQuery* Ground,
		double Dt, State& St, StepDiagnostics* Diag = nullptr)
	{
		if (St.Phase == FlightPhase::Parked || St.Phase == FlightPhase::Crashed || Dt <= 0.0)
		{
			St.Velocity = {};
			St.AngularVelocity = {};
			St.Time += Dt;
			if (Dt > 0.0)
			{
				ClearAirDataAtRest(St, Env);
			}
			return;
		}

		const double Mass = St.Mass(S);
		const DQuat& Q = St.Orientation;
		const DVec3 OmegaFrame = Q.Rotate(St.AngularVelocity);

		// 1. Actuators: gear (cannot retract with weight on wheels), flaps, engine spool.
		const bool bOnGround = St.HasWeightOnWheels();
		const double GearTarget = (C.bGearDown || bOnGround) ? 1.0 : 0.0;
		St.GearExtension = MoveTowards(St.GearExtension, GearTarget, Dt / S.GearTransitTime);
		const int Stage = C.FlapStage < 0 ? 0 : (C.FlapStage > 2 ? 2 : C.FlapStage);
		St.FlapExtension = MoveTowards(St.FlapExtension, Stage * 0.5, S.Aero.FlapRate * Dt);
		const bool bEngineRuns = C.bEngineOn && St.Fuel > 0.0 && Env.Density > 0.0;
		const double SpoolTarget = bEngineRuns ? Clamp(C.Throttle, 0.0, 1.0) : 0.0;
		St.EngineSpool += (SpoolTarget - St.EngineSpool) * (1.0 - std::exp(-Dt / S.Engine.SpoolTime));
		const double DriveTarget = (C.bDrive && S.Drive.MaxThrust > 0.0) ? Clamp(C.Throttle, 0.0, 1.0) : 0.0;
		St.DriveSpool += (DriveTarget - St.DriveSpool) * (1.0 - std::exp(-Dt / S.Drive.SpoolTime));
		if (St.DriveSpool < 1e-4 && DriveTarget <= 0.0) { St.DriveSpool = 0.0; }

		// 2. Air data in body axes.
		AirData Air;
		Air.Density = Env.Density;
		const DVec3 VAirBody = Q.Unrotate(St.Velocity - Env.Wind);
		const double V = VAirBody.Length();
		Air.TrueAirspeed = V;
		Air.Qbar = 0.5 * Env.Density * V * V;
		Air.Mach = V / SpeedOfSound(Env.Temperature);
		if (V > 0.5)
		{
			Air.Alpha = std::atan2(-VAirBody.Z, VAirBody.X);
			Air.Beta = std::asin(Clamp(VAirBody.Y / V, -1.0, 1.0));
		}
		const DVec3 PQR = RatesFromOmega(St.AngularVelocity);
		const double GravMag = Env.Gravity.Length();
		Air.StallSpeed = StallSpeed(S, Mass, GravMag > 0.0 ? GravMag : 9.81, Env.Density, Stage);

		// 3. Fly-by-wire and surface actuators.
		const HorizonAttitude Horizon = ComputeHorizon(St.Position, Q);
		SurfaceCommand Cmd = FlyByWire(S, C, Air, PQR, Horizon.Roll, Horizon.Pitch, GravMag, bOnGround, Dt, St.PitchIntegrator, St.RollIntegrator);
		const double GroundHold = GroundHeadingHold(S.Fbw, C, bOnGround, Horizon.Heading, PQR.Z, St.Velocity.Length(), Dt, St);
		Cmd.Rudder = Clamp(Cmd.Rudder + GroundHold, -1.0, 1.0);
		const double SurfStep = S.Aero.SurfaceRate * Dt;
		St.Elevator = MoveTowards(St.Elevator, Cmd.Elevator, SurfStep);
		St.Aileron = MoveTowards(St.Aileron, Cmd.Aileron, SurfStep);
		St.Rudder = MoveTowards(St.Rudder, Cmd.Rudder, SurfStep);

		DVec3 ForceBody;   // aero + thrust, body axes
		DVec3 TorqueBody;  // everything, body axes (algebra)

		// 4. Aerodynamics.
		if (Air.Qbar > 1e-6 && V > 0.5)
		{
			const AeroSpec& A = S.Aero;
			Air.CL = LiftCoefficient(S, Air.Alpha, St.FlapExtension);
			Air.CD = DragCoefficient(S, Air.Alpha, St.FlapExtension, St.GearExtension, Air.Mach);
			Air.bStalled = std::fabs(Air.Alpha) > A.AlphaStall;
			const double CY = A.CYbeta * Air.Beta;
			const double QS = Air.Qbar * S.WingArea;

			const DVec3 VHat = VAirBody / V;
			DVec3 LiftDir = DVec3{-VAirBody.Z, 0.0, VAirBody.X}; // ⟂ to the airflow in the symmetry plane
			LiftDir = LiftDir.LengthSquared() > 1e-12 ? LiftDir.Normalized() : DVec3{0.0, 0.0, 1.0};
			const DVec3 Aero = LiftDir * (QS * Air.CL) - VHat * (QS * Air.CD) + DVec3{0.0, QS * CY, 0.0};
			ForceBody += Aero;
			if (Diag) { Diag->AeroForceBody = Aero; }

			const double PHat = PQR.X * S.Span / (2.0 * V);
			const double QHat = PQR.Y * S.Chord / (2.0 * V);
			const double RHat = PQR.Z * S.Span / (2.0 * V);
			const double De = St.Elevator * A.MaxElevator;
			const double Da = St.Aileron * A.MaxAileron;
			const double Dr = St.Rudder * A.MaxRudder;
			// Separated flow kills most of the restoring moment and control power: the stall bites.
			const double Sigma = StallBlend(A, Air.Alpha);
			const double Authority = 1.0 - 0.6 * Sigma;
			const double FlapCm = St.FlapExtension * A.FlapCm[2];
			const double Cm = A.Cm0 + A.CmAlpha * Air.Alpha + A.CmQ * QHat + Authority * A.CmElevator * De + FlapCm;
			const double Cl = A.ClBeta * Air.Beta + A.ClP * PHat + A.ClR * RHat + Authority * (A.ClAileron * Da + A.ClRudder * Dr);
			const double Cn = A.CnBeta * Air.Beta + A.CnR * RHat + A.CnP * PHat + A.CnRudder * Dr + A.CnAileron * Da;
			TorqueBody += TorqueFromMoments(QS * S.Span * Cl, QS * S.Chord * Cm, QS * S.Span * Cn);
		}

		// 5. Thrust and fuel.
		Air.Thrust = ThrustAvailable(S.Engine, Env.Density, V, St.EngineSpool);
		if (Air.Thrust > 0.0)
		{
			const DVec3 T{Air.Thrust, 0.0, 0.0};
			ForceBody += T;
			TorqueBody += Cross(S.Engine.ThrustPoint, T);
			if (Diag) { Diag->ThrustForceBody = T; }
			St.Fuel -= S.Engine.FuelBurnAtFull * St.EngineSpool * Dt * std::pow(Env.Density / SeaLevelDensityRef, S.Engine.DensityExponent);
			if (St.Fuel < 0.0) { St.Fuel = 0.0; }
		}

		// 5b. Vacuum drive: same thrust line, independent of air.
		if (St.DriveSpool > 0.0 && S.Drive.MaxThrust > 0.0)
		{
			const DVec3 T{St.DriveSpool * S.Drive.MaxThrust, 0.0, 0.0};
			ForceBody += T;
			TorqueBody += Cross(S.Engine.ThrustPoint, T);
			Air.Thrust += T.X;
			if (Diag) { Diag->ThrustForceBody += T; }
		}

		// 6. RCS: attitude authority where the surfaces have none (vacuum, very thin air).
		Air.RcsAuthority = Clamp(1.0 - Air.Qbar / S.Rcs.ActiveBelowQbar, 0.0, 1.0);
		if (Air.RcsAuthority > 0.0 && !bOnGround)
		{
			// Assist/Stability: rate command; Direct: raw torque.
			DVec3 MomentCmd{C.Roll, C.Pitch, C.Yaw};
			if (C.Assist != AssistMode::Direct)
			{
				const DVec3 Target{C.Roll * S.Fbw.MaxRollRate * 0.5, C.Pitch * S.Fbw.MaxPitchRate, C.Yaw * S.Fbw.MaxYawRate};
				MomentCmd = {Clamp((Target.X - PQR.X) * 3.0, -1.0, 1.0), Clamp((Target.Y - PQR.Y) * 3.0, -1.0, 1.0), Clamp((Target.Z - PQR.Z) * 3.0, -1.0, 1.0)};
			}
			TorqueBody += TorqueFromMoments(MomentCmd.X * S.Rcs.MaxTorque.X, MomentCmd.Y * S.Rcs.MaxTorque.Y, MomentCmd.Z * S.Rcs.MaxTorque.Z) * Air.RcsAuthority;
		}

		// 7. Contacts.
		ContactInputs CI;
		CI.Specs = S.Contacts;
		CI.NumContacts = S.NumContacts;
		CI.GearExtension = St.GearExtension;
		CI.Brake = C.bParkingBrake ? 1.0 : C.Brake;
		CI.Steer = Clamp(C.Yaw + GroundHold, -1.0, 1.0);
		CI.MaxSteerAngle = S.MaxSteerAngle;
		CI.MaxSteerTurnRate = S.MaxTaxiTurnRate;
		CI.Mass = Mass;
		const ContactResult Contact = SolveContacts(CI, Ground, St.Position, St.Velocity, Q, OmegaFrame, Dt, St.Contacts, TorqueBody);
		const DVec3& ContactForce = Contact.ForceFrame; // frame axes
		TorqueBody = Contact.TorqueBody;
		const int Wheels = Contact.Wheels;
		const bool bHull = Contact.bHull;
		const double MaxImpact = Contact.MaxImpactSpeed;
		const bool bCrash = Contact.bCrash;
		St.WheelsOnGround = Wheels;
		St.bHullContact = bHull;
		St.AirborneTime = (Wheels > 0 || bHull) ? 0.0 : St.AirborneTime + Dt;

		// 8. Integrate.
		const DVec3 ForceFrame = Q.Rotate(ForceBody) + ContactForce;
		const DVec3 Spin = Env.FrameSpin;
		const DVec3 Pseudo = Cross(Spin, St.Velocity) * -2.0 - Cross(Spin, Cross(Spin, St.Position));
		const DVec3 Accel = ForceFrame / Mass + Env.Gravity + Pseudo;
		Air.SpecificForceBody = Q.Unrotate(ForceFrame / Mass);

		const DVec3& I = S.Inertia;
		const DVec3& W = St.AngularVelocity;
		const DVec3 IW{I.X * W.X, I.Y * W.Y, I.Z * W.Z};
		const DVec3 Net = TorqueBody - Cross(W, IW);
		const DVec3 AngAccel{Net.X / I.X, Net.Y / I.Y, Net.Z / I.Z};

		St.Velocity += Accel * Dt;
		St.AngularVelocity += AngAccel * Dt;
		// Static friction at rest. The tyre model above is a slip-velocity law, so under any steady
		// moment (a crosswind on the fin) a standing aircraft crept round at ~0.7 deg/s; Kanpeki:
		// 6 deg between placement and take-off, enough to put a tree on the run. Standing on all
		// its wheels, below the breakaway thrust and with the pedals centred, it sticks: no
		// sliding along the ground, no yaw. The struts keep working (vertical motion stays).
		if (Wheels >= 3 && !bHull && St.Velocity.Length() < S.StaticHoldSpeed && std::fabs(C.Yaw) < 0.05
			&& Air.Thrust < S.StaticHoldThrust * Mass * GravMag)
		{
			const DVec3 LocalUp = St.Position.Normalized();
			St.Velocity = LocalUp * Dot(St.Velocity, LocalUp);
			DVec3 BodySpin = St.Orientation.Rotate(St.AngularVelocity);
			BodySpin = BodySpin - LocalUp * Dot(BodySpin, LocalUp);
			St.AngularVelocity = St.Orientation.Unrotate(BodySpin);
		}
		St.Position += St.Velocity * Dt;
		const double WMag = St.AngularVelocity.Length();
		if (WMag > 1e-12)
		{
			St.Orientation = (St.Orientation * DQuat::FromAxisAngle(St.AngularVelocity, WMag * Dt)).Normalized();
		}

		St.Air = Air;
		St.Time += Dt;
		if (bCrash)
		{
			St.Phase = FlightPhase::Crashed;
			St.Velocity = {};
			St.AngularVelocity = {};
			St.EngineSpool = 0.0;
			St.DriveSpool = 0.0;
			ClearAirDataAtRest(St, Env); // the instruments must not freeze at the impact speed (Kanpeki: 87 km/h)
		}
		else
		{
			St.Phase = (Wheels > 0 || bHull) ? FlightPhase::Grounded : FlightPhase::Airborne;
		}

		if (Diag)
		{
			Diag->ContactForceFrame = ContactForce;
			Diag->TorqueBody = TorqueBody;
			Diag->MaxImpactSpeed = MaxImpact;
		}
	}

	/** At rest on its wheels: safe to freeze (no pilot) without drifting or sinking. */
	/**
	 * Stall warning, as an AoA vane drives it: airborne and within StallWarningMargin of the stall
	 * angle. Deliberately not speed-based: below 1.1 Vs at low load the wing is still far from
	 * stalling, and on the wheels the warning is inhibited (it would sound during every rotation).
	 */
	constexpr double StallWarningMinQbar = 20.0; // Pa (~5.7 m/s at sea level; well below any stall speed)

	inline bool StallWarning(const AircraftSpec& S, const State& St)
	{
		// The vane needs air on it: in vacuum (orbit, airless moons) "AoA" means nothing.
		return St.Phase == FlightPhase::Airborne && St.Air.TrueAirspeed > 5.0 && St.Air.Qbar > StallWarningMinQbar
			&& St.Air.Alpha > S.Aero.AlphaStall - S.Aero.StallWarningMargin;
	}

	inline bool IsAtRest(const State& St, double SpeedTolerance = 0.08, double SpinTolerance = 0.02)
	{
		return St.WheelsOnGround >= 3 && !St.bHullContact && St.Velocity.Length() < SpeedTolerance
			&& St.AngularVelocity.Length() < SpinTolerance;
	}

	/**
	 * Velocity (frame-local m/s) of a point fixed to the airframe, e.g. the cockpit exit: what a
	 * pilot stepping or ejecting out inherits. Body offset in metres from the centre of mass.
	 */
	inline DVec3 PointVelocity(const State& St, const DVec3& BodyOffset)
	{
		return St.Velocity + Cross(St.Orientation.Rotate(St.AngularVelocity), St.Orientation.Rotate(BodyOffset));
	}

	/** Spring-settled height of the centre of mass above flat ground when resting on the gear. */
	inline double RestingHeight(const AircraftSpec& S, double Gravity)
	{
		// Mean over gear legs of attach depth + length - static compression (equal shares are close enough).
		double Sum = 0.0;
		int N = 0;
		const double Weight = (S.EmptyMass + S.FuelCapacity) * Gravity;
		int Legs = 0;
		for (int I = 0; I < S.NumContacts; ++I)
		{
			Legs += S.Contacts[I].Kind == ContactKind::Gear ? 1 : 0;
		}
		for (int I = 0; I < S.NumContacts; ++I)
		{
			const ContactSpec& C = S.Contacts[I];
			if (C.Kind == ContactKind::Gear)
			{
				Sum += -C.Attach.Z + C.Length - (Weight / (Legs > 0 ? Legs : 1)) / C.Stiffness;
				++N;
			}
		}
		return N > 0 ? Sum / N : 1.0;
	}
} // namespace AV::Flight
