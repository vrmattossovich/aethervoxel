// Copyright AetherVoxel. All rights reserved.
//
// AVRocketModel.h — staged rockets and the orbital shuttle: propulsion, mass flow, slender-body
// aerodynamics, thrust-vector and aerodynamic attitude control, thermal protection, structural
// limits, guidance to orbit and back down to a powered landing. Engine-free, double precision,
// metres, the same frame and axis rules as AVFlightModel.h (frame-local rotating-body metres, the
// DQuat algebra for angular velocity, pseudo-forces) and the same contact solver for the legs.
//
// The vehicle ("Kestrel", MakeKestrelSpec)
//   A two-stage, 41 t launcher on a 500 km world. Body X runs up the stack (the nose), body Z is the
//   shuttle's dorsal side, -Z its tiled belly. Vehicle coordinates are metres along X from the
//   shuttle's base plane; the booster sits below it at negative x.
//     Stage 0  booster   25 m, 4 engines (720 kN vac, Isp 285/312 s), 20 t propellant, 4 base fins
//                        that are also its landing feet. Thrown away after burnout.
//     Stage 1  shuttle   16 m with an ogive nose and crew cabin, 3 engines (200 kN vac, Isp 300/340),
//                        10 t propellant, RCS, four entry flaps, belly heat tiles, four landing legs.
//                        Flies to orbit, re-enters belly first and lands on its legs.
//
// State: Position/Velocity are those of the vehicle's REFERENCE POINT (x = 0 on the axis: the
//   shuttle's base), not of the centre of mass, so nothing jumps when propellant burns or a stage
//   drops; the step works on the centre of mass internally:
//     r_cm = r + q·(x_cm, 0, 0),   v_cm = v + Ω_body × q·(x_cm, 0, 0)
//     a_cm = (F_thrust + F_aero + F_contacts)/m + g − 2Ω×v_cm − Ω×(Ω×r_cm)
//     I ω' = τ − ω × Iω     (I from stage shells and settled propellant columns, per step)
//
// Propulsion (per stage, all engines together):
//   ṁ = T_vac · τ / (Isp_vac g0)      (τ = actual throttle, first-order spool lag)
//   T  = τ · (T_vac − (T_vac − T_sl) · p/p0),   T_sl = T_vac · Isp_sl / Isp_vac
//   so a burn in vacuum gives exactly Δv = Isp g0 ln(m0/m1) (pure test). Engines cannot throttle
//   below MinThrottle: a command under it runs at the minimum (0 = shut down).
//
// Aerodynamics (slender body, Allen–Perkins), flow angle α_t between the axis and the airflow:
//   axial    F_x = −q̄ S C_A(M) cos α_t       (transonic drag rise, M 1.15 peak)
//   normal   F_n = q̄ [S C_Nα sin α_t cos α_t (at the nose) + C_dc A_p sin² α_t (planform centroid)]
//   fins     the booster's fins add normal force at the base: the stack is aerodynamically stable
//   flaps    each flap adds drag q̄ C_d A e sin² α_t at its hinge line; exposure e is the control
//   damping  τ = −ρ V C_dc r L³/6 · ω_⊥ (the crossflow resisting rotation)
//
// Attitude control (all axes, every phase): a target direction for the nose and a reference for
// the dorsal side become a rate command (∝ angle, limited by what the effectors can stop), then a
// torque; it is allocated to engine gimbals (T sin δ · arm; roll by differential gimbal on engine
// rings), then the flaps (least-squares over their torque Jacobian at the current flow), then the
// RCS for what is left.
//
// Thermal protection: four thermal nodes (nose cap, tiled belly, steel dorsal skin, engine base),
// each C dT/dt = q_in − εσ(T⁴ − T_bg⁴), with the Sutton–Graves flux q = k √(ρ/r_n) V³ shared by the
// faces that see the flow (∝ (n·u)^1.5, 4 % on the lee side). Entry from low orbit around a 500 km
// world (2 km/s) is mild (belly ~500 K); a hyperbolic return (5 km/s) heats whatever faces the flow
// to ~950 K: tiles shrug that off, bare steel goes past its limit and loses integrity — fly belly
// first.
//
// Structure: q̄·sin α_t (qα) above the configuration's limit, the load factor above 8 g and any
// node above its temperature limit wear integrity (0.08(s−1) + 0.5(s−1)² per second); qα beyond
// 1.6× the limit or integrity 0 is a breakup. Contacts beyond their crash speed are an impact.
//
// Guidance (RocketGuidance):
//   Hold        stick = rates, centred = attitude hold (SAS)
//   Prograde / Retrograde / Vertical   the nose on the velocity vector (surface-relative in the air,
//               orbital above it), against it, or straight up
//   Ascent      vertical rise, pitch program to a 70 km turn end with the flow angle kept small at
//               high q̄, max-Q and 4 g throttling, automatic staging, MECO when the apoapsis reaches
//               the target, coast, circularisation burn centred on the apoapsis
//   Land        deorbit burn to a periapsis in the upper air (or below the surface on airless
//               worlds), belly-first entry at 70° flow angle, flip and a "hover-slam" landing burn:
//               v_ref = −√(v_td² + 2 a h) along up, a_cmd = K (v_ref − v) − g, thrust along a_cmd
//               within a tilt limit, idle cut-off when even minimum thrust is too much, cut-off timed so the
//               spool-down tail ends at contact, and engines off once a leg touches.

#pragma once

#include "Pure/AVFlightModel.h"

#include <cmath>
#include <cstdint>

namespace AV::Rocket
{
	using AV::Flight::Clamp;
	using AV::Flight::ContactKind;
	using AV::Flight::ContactSpec;
	using AV::Flight::ContactState;
	using AV::Flight::GroundHit;
	using AV::Flight::IGroundQuery;
	using AV::Flight::MaxContacts;
	using AV::Flight::StandardGravity;
	using AV::Flight::DegToRad;
	using AV::Flight::RadToDeg;

	constexpr double G0 = 9.80665;                 // m/s², the Isp reference
	constexpr double SeaLevelPressureRef = 101325.0;
	constexpr double StefanBoltzmann = 5.670374e-8;
	constexpr double SuttonGravesK = 1.7415e-4;    // kg^0.5 / m (air)
	constexpr int MaxStages = 3;
	constexpr int MaxStageContacts = 14;
	constexpr int NumFlaps = 4;                    // fore left, fore right, aft left, aft right

	// --- Specification ----------------------------------------------------------------------------

	/** All the engines of one stage together. */
	struct EngineSpec
	{
		int Count = 1;
		double ThrustVac = 120000.0;     // N, every engine together at full throttle
		double IspVac = 340.0;           // s
		double IspSL = 300.0;            // s at SeaLevelPressureRef
		double MinThrottle = 0.4;
		double SpoolTime = 0.45;         // s, thrust lag (start-up and shutdown transients)
		double GimbalRange = 8.0 * DegToRad;
		double GimbalRate = 25.0 * DegToRad; // rad/s
		double GimbalX = 0.9;            // vehicle x of the gimbal point
		double RingRadius = 0.0;         // engines on a ring (roll by differential gimbal); 0 = one on the axis
		// Geometry (mesh, plume, contacts): the bell hangs from ThroatX down to ExitX.
		double ThroatX = 0.2;
		double ExitX = -1.0;
		double ExitRadius = 0.5;
		double ThroatRadius = 0.16;
		double ChamberRadius = 0.28;

		double ThrustSL() const { return ThrustVac * IspSL / IspVac; }
		double MassFlow() const { return IspVac > 0.0 ? ThrustVac / (IspVac * G0) : 0.0; }
		/** Thrust at ambient pressure P (Pa) and actual throttle (0..1). Never negative. */
		double Thrust(double Pressure, double Throttle) const
		{
			const double T = ThrustVac - (ThrustVac - ThrustSL()) * (Pressure / SeaLevelPressureRef);
			return Throttle * (T > 0.0 ? T : 0.0);
		}
		/** Effective exhaust velocity at ambient pressure P (m/s). */
		double ExhaustVelocity(double Pressure) const
		{
			const double M = MassFlow();
			return M > 0.0 ? Thrust(Pressure, 1.0) / M : 0.0;
		}
	};

	enum class StageRole : uint8_t
	{
		Booster,
		Ship,      // crewed: cabin, RCS, flaps, heat tiles, legs
	};

	struct StageSpec
	{
		StageRole Role = StageRole::Booster;
		const char* Name = "";
		double BaseX = 0.0, TopX = 10.0;   // vehicle x of the structure's ends (the bells hang below BaseX)
		double Radius = 1.5;
		double NoseLength = 0.0;           // ogive at the top (0 = flat interstage)
		double InterstageLength = 0.0;     // open skirt at the top that the stage above sits in
		double DryMass = 3000.0;           // kg, structure + engines (+ crew)
		double DryCgX = 0.0;
		double PropMass = 10000.0;         // kg loaded
		double TankBottomX = 0.0, TankTopX = 5.0; // the settled propellant column fills up from the bottom
		EngineSpec Engine;
		int NumFins = 0;                   // booster base fins (also its landing feet)
		double FinArea = 0.0;              // m² each
		double FinX = 0.0;                 // vehicle x of the fins' centre of pressure
		double FinSpan = 0.0;              // m beyond the radius
		double FinRootLength = 0.0;        // m along the axis
		ContactSpec Contacts[MaxStageContacts]; // Attach in VEHICLE coordinates (x along the axis)
		int NumContacts = 0;
		double SeparationDeltaV = 2.0;     // m/s between the halves at separation (springs)
		double IgnitionDelay = 1.0;        // s after the stage below drops before these engines may light
		double QAlphaLimit = 8000.0;       // Pa: q̄ sin α_t this configuration (this stage on top of the stack) takes

		double Length() const { return TopX - BaseX; }
	};

	struct RcsSpec
	{
		double PitchYawTorque = 30000.0; // N·m
		double RollTorque = 6000.0;      // N·m
		double Arm = 7.0;                // m, thruster lever arm (propellant use)
		double Isp = 230.0;
		double PropMass = 400.0;         // kg
		double PropX = 8.0;              // vehicle x of the tanks
	};

	/** Four entry flaps on the shuttle's sides (fore pair near the nose, aft pair at the base). */
	struct FlapSpec
	{
		double ForeX = 12.5, AftX = 2.2;  // vehicle x of the hinge lines' centres
		double ForeArea = 2.5, AftArea = 6.0; // m² each
		double ForeLength = 2.6, AftLength = 3.6; // m along the hinge (mesh)
		double Lateral = 2.2;             // m from the axis to the flap's centre of pressure
		double Cd = 1.28;
		double Rate = 1.2;                // exposure per second
		double MinExposure = 0.1;         // folded
	};

	struct ThermalSpec
	{
		double NoseRadius = 0.9;          // m, nose cap (Sutton–Graves)
		double NoseCapacity = 15000.0;    // J/(m² K)
		double BellyCapacity = 15000.0;
		double DorsalCapacity = 18000.0;
		double BaseCapacity = 25000.0;
		double TileEmissivity = 0.85;
		double SteelEmissivity = 0.5;
		double NoseLimit = 1650.0;        // K: tiles (nose cap, belly)
		double BellyLimit = 1650.0;
		double DorsalLimit = 900.0;       // K: bare stainless skin (304L has lost half its strength by ~870 K)
		double BaseLimit = 1200.0;
		double LeeFraction = 0.04;        // share of the flux the lee faces still get
		double PlumeBaseHeating = 12000.0; // W/m² on the base at full thrust (plume radiation)
	};

	struct AeroSpec
	{
		double CaSubsonic = 0.32;
		double CaPeak = 0.85;             // at M 1.15
		double CaSupersonic = 0.38;       // at M 3
		double CaHypersonic = 0.30;       // M 6+
		double CNalpha = 2.0;             // per rad, slender body (at the nose)
		double Cdc = 1.2;                 // crossflow drag of a cylinder
		double FinCNalpha = 3.0;          // per rad of fin area
		double MaxLoadG = 8.0;
	};

	struct FbwSpec
	{
		double MaxRate = 0.50;            // rad/s, pitch and yaw (the landing flip needs ~30°/s)
		double MaxRollRate = 0.40;
		double AngleGain = 1.0;           // 1/s: rate command per radian of attitude error
		double RateGain = 3.0;            // 1/s: torque = I · RateGain · rate error
		double StopFraction = 0.5;        // plan to stop rotations on this share of the effectors
	};

	struct GuidanceSpec
	{
		// Ascent
		double TurnStartSpeed = 45.0;     // m/s vertical before the pitch program starts
		double TurnEndAltitude = 70000.0; // m above the launch site where the program reaches its end
		double TurnExponent = 0.75;
		double TurnEndPitch = 84.0 * DegToRad; // from vertical at the end of the program
		double MaxQ = 28000.0;            // Pa: throttle back above
		double MaxAccelG = 4.0;
		double AlphaLimit = 10.0 * DegToRad;      // flow angle allowed at low q̄
		double AscentQAlpha = 600.0;      // Pa: q̄ sin α_t the pitch program may ask for
		double ApoapsisMargin = 1500.0;   // m over the target at MECO (the upper air still drags)
		double CircularizeTolerance = 1.0; // m/s left when the burn stops
		// Land
		double EntryAoA = 70.0 * DegToRad;
		double DeorbitPeriapsis = 30000.0;        // m above the surface (worlds with air)
		double AirlessDeorbitPeriapsis = -8000.0; // m: on an airless world aim into the ground and burn
		double ThrustMargin = 0.85;       // share of the available thrust the ignition plan uses
		double ProfileShare = 0.75;       // share of the net deceleration the descent profile asks for
		double MaxProfileAccel = 6.0;     // m/s², cap on the profile's deceleration (spool lag on light ships)
		double FlipSeconds = 6.0;         // s of fall the flip costs (worlds with air)
		double AirBurnMaxSpeed = 350.0;   // m/s: in the air the landing burn waits until entry has slowed the shuttle below this
		double IgnitionMargin = 60.0;     // m
		double TouchdownSpeed = 1.5;      // m/s
		double MaxTilt = 18.0 * DegToRad; // from vertical in the final descent
		double MaxTiltFast = 60.0 * DegToRad; // while still moving fast sideways
		double VelocityGain = 0.9;        // 1/s
		// Divert to a chosen touchdown point (a clearing) during the landing burn.
		double MaxDivertSpeed = 20.0;     // m/s
		double DivertSpeedPerMetre = 0.1; // 1/s: sideways speed allowed per metre of height above DivertEndHeight
		double DivertEndHeight = 10.0;    // m: from here down the reference is a vertical drop
		double MaxTiltHigh = 35.0 * DegToRad; // from vertical while still high in the burn (room to divert)
		double TiltHighHeight = 80.0;     // m
	};

	struct RocketSpec
	{
		StageSpec Stages[MaxStages];
		int NumStages = 0;
		RcsSpec Rcs;
		FlapSpec Flaps;
		ThermalSpec Thermal;
		AeroSpec Aero;
		FbwSpec Fbw;
		GuidanceSpec Guidance;
		double ClampReleaseTWR = 1.12;
		// Standing still on its legs (see Step): below this speed (m/s) and thrust (× weight), and
		// within this tilt of the local vertical, the feet hold like static friction.
		double StaticHoldSpeed = 0.08;
		double StaticHoldThrust = 0.06;
		double StaticHoldTilt = 12.0 * DegToRad;    // the pad clamps let go once thrust exceeds this × weight
		double CabinX = 12.6;             // vehicle x of the crew seats (exit, camera)

		int ShipIndex() const
		{
			for (int I = 0; I < NumStages; ++I)
			{
				if (Stages[I].Role == StageRole::Ship) { return I; }
			}
			return NumStages - 1;
		}
	};

	inline double SpringForLoad(double Load, double Compression) { return Load / Compression; }
	inline double DampingFor(double K, double Mass, double Zeta) { return 2.0 * Zeta * std::sqrt(K * Mass); }

	/** A leg/foot along Dir from Attach (vehicle coordinates). */
	inline ContactSpec MakeFoot(const DVec3& Attach, const DVec3& Dir, double Length, double K, double C, double MaxCompression, double Crash)
	{
		ContactSpec L;
		L.Kind = ContactKind::Gear;
		L.Attach = Attach;
		L.Dir = Dir.Normalized();
		L.Length = Length;
		L.WheelRadius = 0.0;
		L.Stiffness = K;
		L.Damping = C;
		L.ReboundDampingScale = 1.5;
		L.MaxCompression = MaxCompression;
		L.RollingFriction = 0.8;
		L.BrakeFriction = 0.9;
		L.LateralFriction = 0.8;
		L.CrashSpeed = Crash;
		L.bBraked = true;
		return L;
	}

	inline ContactSpec MakeHullPoint(const DVec3& Attach, const DVec3& Dir, double Crash)
	{
		ContactSpec H;
		H.Kind = ContactKind::Hull;
		H.Attach = Attach - Dir.Normalized() * 0.1;
		H.Dir = Dir.Normalized();
		H.Length = 0.1;
		H.Stiffness = 400000.0;
		H.Damping = 40000.0;
		H.MaxCompression = 0.08;
		H.LateralFriction = 0.7;
		H.CrashSpeed = Crash;
		return H;
	}

	/** The Kestrel: booster + crewed shuttle (see header). DesignGravity sizes the legs. */
	inline RocketSpec MakeKestrelSpec(double DesignGravity = 9.81)
	{
		RocketSpec S;
		S.NumStages = 2;
		const double Root2 = std::sqrt(0.5);

		// --- Stage 0: booster ---
		StageSpec& B = S.Stages[0];
		B.Role = StageRole::Booster;
		B.Name = "Booster";
		B.BaseX = -25.0;
		B.TopX = 0.0;
		B.Radius = 1.5;
		B.InterstageLength = 3.0;
		B.DryMass = 3200.0;
		B.DryCgX = -17.5;
		B.PropMass = 20000.0;
		B.TankBottomX = -22.5;
		B.TankTopX = -3.5;
		B.Engine.Count = 4;
		B.Engine.ThrustVac = 720000.0;
		B.Engine.IspVac = 312.0;
		B.Engine.IspSL = 285.0;
		B.Engine.MinThrottle = 0.55;
		B.Engine.SpoolTime = 0.6;
		B.Engine.GimbalRange = 6.0 * DegToRad;
		B.Engine.GimbalRate = 20.0 * DegToRad;
		B.Engine.GimbalX = -24.4;
		B.Engine.RingRadius = 0.78;
		B.Engine.ThroatX = -24.75;
		B.Engine.ExitX = -26.4;
		B.Engine.ExitRadius = 0.36;
		B.Engine.ThroatRadius = 0.12;
		B.Engine.ChamberRadius = 0.2;
		B.NumFins = 4;
		B.FinArea = 2.2;
		B.FinX = -23.6;
		B.FinSpan = 1.2;
		B.FinRootLength = 2.8;
		B.SeparationDeltaV = 2.0;
		B.QAlphaLimit = 8000.0;
		{
			// Four feet at the fin tips (fins at 0/90/180/270 deg around the axis, in body Y/Z).
			const double Liftoff = 40600.0;
			const double K = SpringForLoad(Liftoff * DesignGravity / 4.0, 0.06);
			const double C = DampingFor(K, Liftoff / 4.0, 0.7);
			const double R = B.Radius + B.FinSpan - 0.15;
			const DVec3 Dirs[4] = {{0, 1, 0}, {0, 0, 1}, {0, -1, 0}, {0, 0, -1}};
			int N = 0;
			for (const DVec3& D : Dirs)
			{
				B.Contacts[N++] = MakeFoot(DVec3{-24.6, 0.0, 0.0} + D * R, {-1.0, 0.0, 0.0}, 2.2, K, C, 0.3, 6.0);
			}
			B.Contacts[N++] = MakeHullPoint({B.Engine.ExitX, 0.0, 0.0}, {-1.0, 0.0, 0.0}, 4.0);
			const DVec3 Side[4] = {{0, Root2, Root2}, {0, -Root2, Root2}, {0, -Root2, -Root2}, {0, Root2, -Root2}};
			for (const DVec3& D : Side)
			{
				B.Contacts[N++] = MakeHullPoint(DVec3{-23.0, 0.0, 0.0} + D * B.Radius, D, 4.0);
				B.Contacts[N++] = MakeHullPoint(DVec3{-4.0, 0.0, 0.0} + D * B.Radius, D, 4.0);
			}
			B.NumContacts = N;
		}

		// --- Stage 1: the shuttle ---
		StageSpec& Sh = S.Stages[1];
		Sh.Role = StageRole::Ship;
		Sh.Name = "Shuttle";
		Sh.BaseX = 0.0;
		Sh.TopX = 16.0;
		Sh.Radius = 1.5;
		Sh.NoseLength = 5.0;
		Sh.DryMass = 7000.0;            // includes two crew and the cabin
		Sh.DryCgX = 8.0;                // cabin, header tanks and the fore flaps sit high: it must trim belly first
		Sh.PropMass = 10000.0;
		Sh.TankBottomX = 3.0;
		Sh.TankTopX = 11.0;
		Sh.Engine.Count = 3;
		Sh.Engine.ThrustVac = 200000.0;
		Sh.Engine.IspVac = 340.0;
		Sh.Engine.IspSL = 300.0;
		Sh.Engine.MinThrottle = 0.4;
		Sh.Engine.SpoolTime = 0.45;
		Sh.Engine.GimbalRange = 10.0 * DegToRad;
		Sh.Engine.GimbalRate = 30.0 * DegToRad;
		Sh.Engine.GimbalX = 0.9;
		Sh.Engine.RingRadius = 0.6;
		Sh.Engine.ThroatX = 0.35;
		Sh.Engine.ExitX = -1.0;
		Sh.Engine.ExitRadius = 0.34;
		Sh.Engine.ThroatRadius = 0.11;
		Sh.Engine.ChamberRadius = 0.19;
		Sh.SeparationDeltaV = 0.0;
		Sh.IgnitionDelay = 0.0;          // hot staging: the shuttle lights as the booster lets go
		Sh.QAlphaLimit = 40000.0;        // built to fly sideways through the air
		{
			// Stance. Coming down upright on a slope, the uphill pair touches first and the ship pivots on
			// it until the downhill pair lands; the swing it picks up carries on over the downhill edge if
			// the stance is narrow. The first legs (pads 2.15 m out, edge 1.5 m from the axis, 0.12 m sag)
			// fell over on 3.4 deg (Kanpeki round 7; Rocket/Legs tests). Splayed at 45 deg the pads stand
			// 4.1 m out (edge 2.9 m) on legs with half the sag: they hold 6 deg, and the site search
			// takes 4 deg at most. The drop below the hull, and so the standing height, is unchanged.
			const double Landing = 9400.0;
			const double K = SpringForLoad(Landing * DesignGravity / 4.0, 0.06);
			const double C = DampingFor(K, Landing / 4.0, 0.6);
			int N = 0;
			const DVec3 Diag[4] = {{0, Root2, Root2}, {0, -Root2, Root2}, {0, -Root2, -Root2}, {0, Root2, -Root2}};
			for (const DVec3& D : Diag)
			{
				const DVec3 Attach = DVec3{1.0, 0.0, 0.0} + D * (Sh.Radius + 0.05);
				const DVec3 Dir = DVec3{-1.0, 0.0, 0.0} + D;
				Sh.Contacts[N++] = MakeFoot(Attach, Dir, 2.522 / Root2, K, C, 0.45, 8.0);
			}
			Sh.Contacts[N++] = MakeHullPoint({Sh.Engine.ExitX, 0.0, 0.0}, {-1.0, 0.0, 0.0}, 3.0);
			Sh.Contacts[N++] = MakeHullPoint({Sh.TopX, 0.0, 0.0}, {1.0, 0.0, 0.0}, 3.0);
			const DVec3 Side[4] = {{0, 1, 0}, {0, 0, 1}, {0, -1, 0}, {0, 0, -1}};
			for (const DVec3& D : Side)
			{
				Sh.Contacts[N++] = MakeHullPoint(DVec3{1.5, 0.0, 0.0} + D * Sh.Radius, D, 4.0);
				Sh.Contacts[N++] = MakeHullPoint(DVec3{11.5, 0.0, 0.0} + D * Sh.Radius, D, 4.0);
			}
			Sh.NumContacts = N;
		}
		return S;
	}

	// --- Controls and environment -------------------------------------------------------------------

	enum class RocketGuidance : uint8_t
	{
		Off,        // stick = rates, nothing held
		Hold,       // stick = rates, centred = hold this attitude
		Prograde,
		Retrograde,
		Vertical,
		Ascent,     // automatic to orbit
		Land,       // automatic deorbit, entry and powered landing
	};

	inline const char* GuidanceName(RocketGuidance G)
	{
		switch (G)
		{
		case RocketGuidance::Off: return "MANUAL";
		case RocketGuidance::Prograde: return "PROGRADE";
		case RocketGuidance::Retrograde: return "RETROGRADE";
		case RocketGuidance::Vertical: return "VERTICAL";
		case RocketGuidance::Ascent: return "ASCENT";
		case RocketGuidance::Land: return "LAND";
		default: return "HOLD";
		}
	}

	struct RocketControls
	{
		double Pitch = 0.0;      // -1..1, +1 = nose toward +Z (dorsal)
		double Yaw = 0.0;        // -1..1, +1 = nose toward +Y (right)
		double Roll = 0.0;       // -1..1, +1 = roll right (about +X, flight convention)
		double Throttle = 0.0;   // 0..1 pilot throttle (Ascent/Land fly their own)
		bool bEngineOn = false;  // engines of the bottom stage armed: throttle > 0 runs them
		bool bRcs = true;
		bool bAutoStage = true;  // drop an empty stage by itself while the engines are commanded
		RocketGuidance Guidance = RocketGuidance::Hold;
		double TargetApoapsis = 160000.0; // m above the mean radius (Ascent)
		double LaunchHeading = -1.0;     // azimuth, clockwise from north (Ascent); negative = with the planet's spin
	};

	struct RocketEnvironment
	{
		DVec3 Gravity;               // m/s²
		DVec3 Wind;                  // m/s
		double Density = 0.0;        // kg/m³
		double Pressure = 0.0;       // Pa
		double Temperature = 0.0;    // K (0 = vacuum)
		DVec3 FrameSpin;             // rad/s, frame-local axes
		double BodyRadius = 500000.0;// m, mean radius (altitudes, orbits)
		double Mu = 0.0;             // m³/s²; 0 = from |g| r²
		bool bAtmosphere = true;     // the body has air (entry vs airless landing)
		double GroundDistance = 1.0e9; // m from the lowest foot down to the ground (radar); 1e9 = unknown
		bool bLandTarget = false;    // a touchdown point was chosen (a clear, level spot)
		DVec3 LandTarget;            // frame-local, on the ground
	};

	// --- State --------------------------------------------------------------------------------------

	enum class RocketPhase : uint8_t
	{
		Parked,     // frozen in place: nobody aboard, at rest
		Clamped,    // held on the pad by the launch clamps; engines may run
		Grounded,
		Flying,
		Destroyed,
	};

	enum class RocketFailure : uint8_t
	{
		None,
		Impact,       // hit the ground too hard
		Breakup,      // aerodynamic loads (qα) or integrity worn to zero by them
		Overheat,     // a thermal node far beyond its limit
		Overload,     // load factor
		TippedOver,
	};

	inline const char* FailureName(RocketFailure F)
	{
		switch (F)
		{
		case RocketFailure::Impact: return "IMPACT";
		case RocketFailure::Breakup: return "STRUCTURAL BREAKUP";
		case RocketFailure::Overheat: return "BURN-THROUGH";
		case RocketFailure::Overload: return "STRUCTURAL OVERLOAD";
		case RocketFailure::TippedOver: return "TIPPED OVER";
		default: return "";
		}
	}

	enum class GuidancePhase : uint8_t
	{
		Idle,
		// Ascent
		Liftoff, PitchProgram, CoastToApoapsis, Circularize, Orbit,
		// Land
		Deorbit, Coast, Entry, LandingBurn, Touchdown,
	};

	inline const char* GuidancePhaseName(GuidancePhase P)
	{
		switch (P)
		{
		case GuidancePhase::Liftoff: return "LIFTOFF";
		case GuidancePhase::PitchProgram: return "PITCH PROGRAM";
		case GuidancePhase::CoastToApoapsis: return "COAST TO APOAPSIS";
		case GuidancePhase::Circularize: return "CIRCULARIZE";
		case GuidancePhase::Orbit: return "ORBIT";
		case GuidancePhase::Deorbit: return "DEORBIT BURN";
		case GuidancePhase::Coast: return "COAST";
		case GuidancePhase::Entry: return "ENTRY";
		case GuidancePhase::LandingBurn: return "LANDING BURN";
		case GuidancePhase::Touchdown: return "TOUCHDOWN";
		default: return "";
		}
	}

	struct ThermalNode
	{
		double Temperature = 288.0;  // K
		double Peak = 288.0;
		double Flux = 0.0;           // W/m² in (before radiating)
	};

	struct OrbitInfo
	{
		bool bValid = false;
		bool bClosed = false;
		double Mu = 0.0;
		double Speed = 0.0;          // inertial m/s
		double RadialSpeed = 0.0;
		double SemiMajorAxis = 0.0;
		double Eccentricity = 0.0;
		double ApoapsisAltitude = -1.0;   // -1 when open
		double PeriapsisAltitude = 0.0;
		double Period = 0.0;
		double TimeToApoapsis = -1.0;
		double TimeToPeriapsis = -1.0;
	};

	/** Mass properties of what is still attached (vehicle coordinates). */
	struct MassProperties
	{
		double Mass = 0.0;
		double CmX = 0.0;
		DVec3 Inertia{1.0, 1.0, 1.0}; // body axes about the centre of mass
	};

	struct RocketAir
	{
		double Density = 0.0, Pressure = 0.0, Temperature = 0.0;
		double TrueAirspeed = 0.0, Mach = 0.0, Qbar = 0.0;
		double FlowAngle = 0.0;      // α_t, rad: 0 nose first, 90° broadside, 180° tail first
		double QAlpha = 0.0;         // q̄ sin α_t (Pa)
		double Thrust = 0.0;         // N
		double MassFlow = 0.0;       // kg/s
		double Mass = 0.0;
		double CmX = 0.0;
		double TWR = 0.0;            // at full throttle, against local gravity
		DVec3 SpecificForceBody;     // m/s², what the crew feels
		double LoadFactor = 0.0;     // g
		double HeatFlux = 0.0;       // W/m², stagnation (Sutton–Graves at the nose radius)
		double AltitudeMean = 0.0;   // m above the mean radius
		double DeltaV = 0.0;         // m/s left in every stage still attached (vacuum, nothing dropped early)
		double StageDeltaV = 0.0;    // m/s left in the burning stage
		double BurnTimeLeft = 0.0;   // s at full throttle
		OrbitInfo Orbit;
	};

	/** What a dropped stage starts with (handed to StepDebris and to the renderer). */
	struct DebrisState
	{
		int Stage = -1;
		DVec3 Position;              // centre of mass, frame-local
		DVec3 Velocity;
		DQuat Orientation;
		DVec3 AngularVelocity;
		double Propellant = 0.0;
		double CmX = 0.0;            // vehicle x of its centre of mass (the mesh is offset by it)
		double Mass = 0.0;
		DVec3 Inertia{1.0, 1.0, 1.0};
		ContactState Contacts[MaxContacts];
		int ContactsOnGround = 0;
		bool bLanded = false;        // at rest on the ground (or burying itself)
		bool bDestroyed = false;     // hit hard
		double MaxImpactSpeed = 0.0;
		double Time = 0.0;
	};

	struct GuidanceState
	{
		GuidancePhase Phase = GuidancePhase::Idle;
		RocketGuidance Mode = RocketGuidance::Hold; // the mode the phases belong to (resets on a change)
		double Timer = 0.0;
		DVec3 HoldForward{1.0, 0.0, 0.0}; // frame: attitude hold
		DVec3 HoldUp{0.0, 0.0, 1.0};
		bool bHoldValid = false;
		double LaunchRadius = 0.0;
		bool bEngineCut = false;     // landing burn: idle cut-off
		bool bDropStage = false;     // landing: drop the bottom stage at the start of the next step
	};

	struct RocketState
	{
		DVec3 Position;              // reference point (x = 0 on the axis), frame-local m
		DVec3 Velocity;              // reference point, m/s relative to the rotating frame
		DQuat Orientation;           // body -> frame
		DVec3 AngularVelocity;       // body axes, rad/s (DQuat algebra)
		int FirstStage = 0;          // bottom stage still attached
		double Propellant[MaxStages] = {};
		double RcsPropellant = 400.0;
		double ThrottleActual = 0.0; // 0..1 of ThrustVac, after spool
		bool bEngineRunning = false;
		int Ignitions = 0;
		double GimbalY = 0.0, GimbalZ = 0.0, GimbalRoll = 0.0; // lateral thrust fractions (sin δ)
		double FlapExposure[NumFlaps] = {0.1, 0.1, 0.1, 0.1};
		double SinceSeparation = 1.0e9; // s
		int Separations = 0;
		DebrisState LastDebris;      // the stage dropped by the latest separation
		double StageEmptySeconds = 0.0;
		ThermalNode Nose, Belly, Dorsal, Base;
		double NozzleTemperature = 288.0; // K, the burning stage's bells (heat-bluing)
		double Integrity = 1.0;
		RocketFailure Failure = RocketFailure::None;
		ContactState Contacts[MaxContacts];
		int LegsOnGround = 0;
		bool bHullContact = false;
		double ClampTimer = 0.0;
		RocketPhase Phase = RocketPhase::Clamped;
		GuidanceState Gd;
		RocketAir Air;
		double MaxQbar = 0.0, MaxLoadG = 0.0, MaxQAlpha = 0.0;
		double Time = 0.0;

		bool IsShipOnly(const RocketSpec& S) const { return FirstStage >= S.ShipIndex(); }
	};

	struct RocketDiagnostics
	{
		DVec3 ThrustFrame, AeroFrame, ContactFrame;
		DVec3 TorqueCommand;         // body, algebra
		DVec3 TorqueGimbal, TorqueFlaps, TorqueRcs, TorqueAero;
		double MaxImpactSpeed = 0.0;
		bool bAttitudeTarget = false;
		DVec3 TargetForward;
	};

	// --- Small helpers ------------------------------------------------------------------------------

	inline DVec3 SafeNormal(const DVec3& V, const DVec3& Fallback)
	{
		const double L = V.Length();
		return L > 1e-9 ? V / L : Fallback;
	}

	/** Rotation with body X, Y, Z along the given orthonormal frame axes. */
	inline DQuat BasisToQuat(const DVec3& F, const DVec3& R, const DVec3& U)
	{
		const double M00 = F.X, M01 = R.X, M02 = U.X;
		const double M10 = F.Y, M11 = R.Y, M12 = U.Y;
		const double M20 = F.Z, M21 = R.Z, M22 = U.Z;
		const double Tr = M00 + M11 + M22;
		// The branch taken always has a root of at least 1. The floor is for the ones not taken: MSVC folds them for
		// constant axes and stops with C4723 (divide by 0) in the game target.
		auto Root = [](double V) { return std::sqrt(V > 1e-9 ? V : 1e-9) * 2.0; };
		DQuat Q;
		if (Tr > 0.0)
		{
			const double S = Root(Tr + 1.0);
			Q = {0.25 * S, (M21 - M12) / S, (M02 - M20) / S, (M10 - M01) / S};
		}
		else if (M00 > M11 && M00 > M22)
		{
			const double S = Root(1.0 + M00 - M11 - M22);
			Q = {(M21 - M12) / S, 0.25 * S, (M01 + M10) / S, (M02 + M20) / S};
		}
		else if (M11 > M22)
		{
			const double S = Root(1.0 + M11 - M00 - M22);
			Q = {(M02 - M20) / S, (M01 + M10) / S, 0.25 * S, (M12 + M21) / S};
		}
		else
		{
			const double S = Root(1.0 + M22 - M00 - M11);
			Q = {(M10 - M01) / S, (M02 + M20) / S, (M12 + M21) / S, 0.25 * S};
		}
		return Q.Normalized();
	}

	/** Orientation with the nose along Forward and the dorsal side toward UpHint (projected). */
	inline DQuat LookOrientation(const DVec3& Forward, const DVec3& UpHint)
	{
		const DVec3 F = SafeNormal(Forward, {1.0, 0.0, 0.0});
		DVec3 U = UpHint - F * Dot(UpHint, F);
		if (U.LengthSquared() < 1e-10)
		{
			const DVec3 Any = std::fabs(F.Z) < 0.9 ? DVec3{0.0, 0.0, 1.0} : DVec3{1.0, 0.0, 0.0};
			U = Any - F * Dot(Any, F);
		}
		U = U.Normalized();
		const DVec3 R = Cross(U, F); // body Y = Z x X
		return BasisToQuat(F, R, U);
	}

	/** Upright on the pad at Position: nose up (radial), dorsal side toward DorsalHint. */
	inline DQuat UprightOrientation(const DVec3& Position, const DVec3& DorsalHint)
	{
		return LookOrientation(Position.Normalized(), DorsalHint);
	}

	inline double DamageRate(double Stress)
	{
		if (Stress <= 1.0)
		{
			return 0.0;
		}
		const double E = Stress - 1.0;
		return 0.08 * E + 0.5 * E * E;
	}

	inline double GravitationalParameter(const RocketEnvironment& Env, const DVec3& R)
	{
		return Env.Mu > 0.0 ? Env.Mu : Env.Gravity.Length() * R.LengthSquared();
	}

	/** Orbit of a point with inertial velocity Vi around a body of parameter Mu and mean radius Rb. */
	inline OrbitInfo ComputeOrbit(const DVec3& R, const DVec3& Vi, double Mu, double BodyRadius)
	{
		OrbitInfo O;
		const double Rm = R.Length();
		if (Mu <= 0.0 || Rm < 1.0)
		{
			return O;
		}
		O.bValid = true;
		O.Mu = Mu;
		O.Speed = Vi.Length();
		O.RadialSpeed = Dot(R, Vi) / Rm;
		const double Energy = 0.5 * O.Speed * O.Speed - Mu / Rm;
		const DVec3 H = Cross(R, Vi);
		const double H2 = H.LengthSquared();
		const double E2 = 1.0 + 2.0 * Energy * H2 / (Mu * Mu);
		O.Eccentricity = std::sqrt(E2 > 0.0 ? E2 : 0.0);
		if (Energy < 0.0 && O.Eccentricity >= 1.0)
		{
			// Bound but (nearly) radial: standing on a slow-spinning world, or a vertical hop. Rounding puts
			// e at 1, which would read as an escape; it is the degenerate ellipse through the centre.
			O.Eccentricity = 1.0 - 1e-12;
		}
		const double P = H2 / Mu; // semi-latus rectum
		O.PeriapsisAltitude = P / (1.0 + O.Eccentricity) - BodyRadius;
		if (Energy < 0.0 && O.Eccentricity < 1.0)
		{
			O.bClosed = true;
			O.SemiMajorAxis = -Mu / (2.0 * Energy);
			const double A = O.SemiMajorAxis;
			O.ApoapsisAltitude = A * (1.0 + O.Eccentricity) - BodyRadius;
			const double N = std::sqrt(Mu / (A * A * A));
			O.Period = TwoPi / N;
			if (O.Eccentricity > 1e-6)
			{
				// Eccentric anomaly from r and the radial speed: e cos E = 1 − r/a, e sin E = r·v/√(μa).
				const double EcosE = 1.0 - Rm / A;
				const double EsinE = Dot(R, Vi) / std::sqrt(Mu * A);
				double Ea = std::atan2(EsinE, EcosE);
				if (Ea < 0.0) { Ea += TwoPi; }
				const double M = Ea - EsinE;               // mean anomaly, 0..2π
				double ToApo = (Pi - M) / N;
				if (ToApo < 0.0) { ToApo += O.Period; }
				O.TimeToApoapsis = ToApo;
				O.TimeToPeriapsis = (TwoPi - M) / N;
			}
			else
			{
				O.TimeToApoapsis = 0.0;
				O.TimeToPeriapsis = 0.0;
			}
		}
		else
		{
			O.SemiMajorAxis = Energy != 0.0 ? -Mu / (2.0 * Energy) : 0.0;
		}
		return O;
	}

	inline double AxialCoefficient(const AeroSpec& A, double Mach)
	{
		const double M = Mach < 0.0 ? 0.0 : Mach;
		if (M < 0.8) { return A.CaSubsonic; }
		if (M < 1.15) { const double T = (M - 0.8) / 0.35; return A.CaSubsonic + (A.CaPeak - A.CaSubsonic) * T * T * (3.0 - 2.0 * T); }
		if (M < 3.0) { const double T = (M - 1.15) / 1.85; return A.CaPeak + (A.CaSupersonic - A.CaPeak) * T * (2.0 - T); }
		if (M < 6.0) { const double T = (M - 3.0) / 3.0; return A.CaSupersonic + (A.CaHypersonic - A.CaSupersonic) * T; }
		return A.CaHypersonic;
	}

	/** Stack extents along the axis (structure, bells included). */
	inline void StackExtents(const RocketSpec& S, int FirstStage, double& OutBottom, double& OutTop)
	{
		OutBottom = 1e9;
		OutTop = -1e9;
		for (int I = FirstStage; I < S.NumStages; ++I)
		{
			const StageSpec& St = S.Stages[I];
			OutBottom = std::fmin(OutBottom, std::fmin(St.BaseX, St.Engine.ExitX));
			OutTop = std::fmax(OutTop, St.TopX);
		}
	}

	/** Lowest point of the bottom stage's feet (vehicle x): what stands on the ground. */
	inline double FootX(const RocketSpec& S, int FirstStage)
	{
		const StageSpec& B = S.Stages[FirstStage < S.NumStages ? FirstStage : S.NumStages - 1];
		double X = B.BaseX;
		for (int I = 0; I < B.NumContacts; ++I)
		{
			const ContactSpec& C = B.Contacts[I];
			if (C.Kind == ContactKind::Gear)
			{
				X = std::fmin(X, (C.Attach + C.Dir * C.Length).X);
			}
		}
		return X;
	}

	/** Radius (m) about the long axis of everything a walker meets at the foot of the standing stack: feet, fins, bells. */
	inline double FootOutline(const RocketSpec& S, int FirstStage)
	{
		const StageSpec& B = S.Stages[FirstStage < S.NumStages ? FirstStage : S.NumStages - 1];
		double R = B.Radius;
		for (int I = 0; I < B.NumContacts; ++I)
		{
			const ContactSpec& C = B.Contacts[I];
			if (C.Kind == ContactKind::Gear)
			{
				const DVec3 Foot = C.Attach + C.Dir * C.Length;
				R = std::fmax(R, std::sqrt(Foot.Y * Foot.Y + Foot.Z * Foot.Z) + 0.3); // the pad round the contact point
			}
		}
		return R;
	}

	inline double ShellInertiaPerp(double M, double R, double L) { return M * (0.5 * R * R + L * L / 12.0); }
	inline double SolidInertiaPerp(double M, double R, double L) { return M * (0.25 * R * R + L * L / 12.0); }

	/** Mass, centre of mass and inertia of the stages from First up, with the given propellant loads. */
	inline MassProperties ComputeMass(const RocketSpec& S, int First, const double* Propellant, double RcsPropellant)
	{
		MassProperties M;
		double Sum = 0.0, Moment = 0.0;
		struct Part { double Mass, X, Ixx, IyyOwn; };
		Part Parts[MaxStages * 2 + 1];
		int N = 0;
		const int Ship = S.ShipIndex();
		for (int I = First; I < S.NumStages; ++I)
		{
			const StageSpec& St = S.Stages[I];
			const double L = St.Length();
			Parts[N++] = {St.DryMass, St.DryCgX, St.DryMass * St.Radius * St.Radius, ShellInertiaPerp(St.DryMass, St.Radius, L)};
			const double P = Propellant[I] > 0.0 ? Propellant[I] : 0.0;
			if (P > 0.0 && St.PropMass > 0.0)
			{
				const double Fill = Clamp(P / St.PropMass, 0.0, 1.0);
				const double Col = (St.TankTopX - St.TankBottomX) * Fill;
				Parts[N++] = {P, St.TankBottomX + 0.5 * Col, 0.5 * P * St.Radius * St.Radius, SolidInertiaPerp(P, St.Radius, Col)};
			}
		}
		if (First <= Ship && RcsPropellant > 0.0)
		{
			Parts[N++] = {RcsPropellant, S.Rcs.PropX, 0.0, 0.0};
		}
		for (int I = 0; I < N; ++I)
		{
			Sum += Parts[I].Mass;
			Moment += Parts[I].Mass * Parts[I].X;
		}
		M.Mass = Sum > 1.0 ? Sum : 1.0;
		M.CmX = Sum > 0.0 ? Moment / Sum : 0.0;
		double Ixx = 0.0, Iyy = 0.0;
		for (int I = 0; I < N; ++I)
		{
			const double D = Parts[I].X - M.CmX;
			Ixx += Parts[I].Ixx;
			Iyy += Parts[I].IyyOwn + Parts[I].Mass * D * D;
		}
		M.Inertia = {Ixx > 1.0 ? Ixx : 1.0, Iyy > 1.0 ? Iyy : 1.0, Iyy > 1.0 ? Iyy : 1.0};
		return M;
	}

	inline MassProperties ComputeMass(const RocketSpec& S, const RocketState& St)
	{
		return ComputeMass(S, St.FirstStage, St.Propellant, St.RcsPropellant);
	}

	/** Δv left (vacuum) in the burning stage and in everything still attached. */
	inline void DeltaVBudget(const RocketSpec& S, const RocketState& St, double Pressure, double& OutStage, double& OutTotal)
	{
		OutStage = 0.0;
		OutTotal = 0.0;
		double Prop[MaxStages];
		for (int I = 0; I < MaxStages; ++I) { Prop[I] = St.Propellant[I]; }
		for (int I = St.FirstStage; I < S.NumStages; ++I)
		{
			const MassProperties Full = ComputeMass(S, I, Prop, St.RcsPropellant);
			const double M1 = Full.Mass - (Prop[I] > 0.0 ? Prop[I] : 0.0);
			const double Ve = (I == St.FirstStage) ? S.Stages[I].Engine.ExhaustVelocity(Pressure) : S.Stages[I].Engine.IspVac * G0;
			const double Dv = (M1 > 0.0 && Full.Mass > M1) ? Ve * std::log(Full.Mass / M1) : 0.0;
			if (I == St.FirstStage) { OutStage = Dv; }
			OutTotal += Dv;
		}
	}

	/** A fresh vehicle on the pad: full tanks, cold, clamped. */
	inline void ResetVehicle(const RocketSpec& S, RocketState& St)
	{
		const DVec3 P = St.Position;
		const DQuat Q = St.Orientation;
		St = RocketState();
		St.Position = P;
		St.Orientation = Q;
		for (int I = 0; I < S.NumStages; ++I) { St.Propellant[I] = S.Stages[I].PropMass; }
		St.RcsPropellant = S.Rcs.PropMass;
		St.Phase = RocketPhase::Clamped;
	}

	// --- Aerodynamics and thermal ---------------------------------------------------------------------

	struct AeroResult
	{
		DVec3 Force;   // body
		DVec3 Torque;  // body, about the centre of mass (algebra)
		DVec3 FlapTorquePerExposure[NumFlaps];
		DVec3 FlapForcePerExposure[NumFlaps];
	};

	inline void FlapPositions(const RocketSpec& S, DVec3 Out[NumFlaps])
	{
		const FlapSpec& F = S.Flaps;
		Out[0] = {F.ForeX, -F.Lateral, 0.0}; // fore left
		Out[1] = {F.ForeX, F.Lateral, 0.0};  // fore right
		Out[2] = {F.AftX, -F.Lateral, 0.0};  // aft left
		Out[3] = {F.AftX, F.Lateral, 0.0};   // aft right
	}

	/**
	 * Body-axis aero force and torque about the centre of mass for the attached stack at body air
	 * velocity VAir (the vehicle's motion through the air), plus each flap's force and torque per
	 * unit exposure (flaps exist while the shuttle is attached; on the stack they are folded).
	 */
	inline AeroResult ComputeAero(const RocketSpec& S, int First, double CmX, const DVec3& VAir, const DVec3& Omega, double Density, double Mach,
		const double* FlapExposure, bool bFlaps)
	{
		AeroResult Out;
		const double V = VAir.Length();
		if (Density <= 0.0 || V < 0.5)
		{
			return Out;
		}
		const double Q = 0.5 * Density * V * V;
		const DVec3 U = VAir / V;               // direction of motion (body)
		const DVec3 Cross2{0.0, U.Y, U.Z};
		const double SinA = Cross2.Length();
		const double CosA = U.X;
		const DVec3 CrossDir = SinA > 1e-9 ? Cross2 * (-1.0 / SinA) : DVec3{}; // force opposite the crossflow
		double Bottom, Top;
		StackExtents(S, First, Bottom, Top);
		const StageSpec& Top0 = S.Stages[S.NumStages - 1];
		const double Radius = Top0.Radius;
		const double SRef = Pi * Radius * Radius;
		const double L = Top - Bottom;
		// Planform for the crossflow: the cylinders, and the ogive nose (2/3 of its box, centroid 0.4 up it).
		const double NoseLen = Top0.NoseLength;
		double StructBottom = 1e9;
		for (int I = First; I < S.NumStages; ++I) { StructBottom = std::fmin(StructBottom, S.Stages[I].BaseX); }
		const double CylLen = (Top - NoseLen) - StructBottom;
		const double CylArea = 2.0 * Radius * CylLen;
		const double CylX = StructBottom + 0.5 * CylLen;
		const double NoseArea = 2.0 * Radius * NoseLen * (2.0 / 3.0);
		const double NoseX = Top - NoseLen + 0.4 * NoseLen;

		// Axial.
		const double Ca = AxialCoefficient(S.Aero, Mach);
		Out.Force += DVec3{-Q * SRef * Ca * CosA, 0.0, 0.0};
		// Normal: potential part at the nose, crossflow at the planform centroid.
		const double NoseCp = Top - 0.45 * (Top0.NoseLength > 0.0 ? Top0.NoseLength : 2.0 * Radius);
		const double FPot = Q * SRef * S.Aero.CNalpha * SinA * std::fabs(CosA);
		const DVec3 FN1 = CrossDir * FPot;
		const DVec3 FN2 = CrossDir * (Q * S.Aero.Cdc * CylArea * SinA * SinA);
		const DVec3 FN3 = CrossDir * (Q * S.Aero.Cdc * NoseArea * SinA * SinA);
		Out.Force += FN1 + FN2 + FN3;
		Out.Torque += Cross(DVec3{NoseCp - CmX, 0.0, 0.0}, FN1);
		Out.Torque += Cross(DVec3{CylX - CmX, 0.0, 0.0}, FN2);
		Out.Torque += Cross(DVec3{NoseX - CmX, 0.0, 0.0}, FN3);
		// Booster fins (stability at the base).
		for (int I = First; I < S.NumStages; ++I)
		{
			const StageSpec& St = S.Stages[I];
			if (St.NumFins > 0 && St.FinArea > 0.0)
			{
				const double Area = St.FinArea * St.NumFins * 0.5; // about half of them face any crossflow
				const double FFin = Q * Area * (S.Aero.FinCNalpha * SinA * std::fabs(CosA) + 1.2 * SinA * SinA);
				const DVec3 F = CrossDir * FFin;
				Out.Force += F;
				Out.Torque += Cross(DVec3{St.FinX - CmX, 0.0, 0.0}, F);
			}
		}
		// Flaps: drag across the flow at their hinge lines, per unit exposure.
		if (bFlaps)
		{
			DVec3 Pos[NumFlaps];
			FlapPositions(S, Pos);
			for (int I = 0; I < NumFlaps; ++I)
			{
				const double Area = I < 2 ? S.Flaps.ForeArea : S.Flaps.AftArea;
				const DVec3 F = CrossDir * (Q * S.Flaps.Cd * Area * SinA * SinA);
				const DVec3 R{Pos[I].X - CmX, Pos[I].Y, Pos[I].Z};
				Out.FlapForcePerExposure[I] = F;
				Out.FlapTorquePerExposure[I] = Cross(R, F);
				const double E = FlapExposure ? FlapExposure[I] : 0.0;
				Out.Force += F * E;
				Out.Torque += Out.FlapTorquePerExposure[I] * E;
			}
		}
		// Rotational damping (pitch and yaw by the crossflow, roll by skin friction).
		const double Damp = Density * V * S.Aero.Cdc * Radius * L * L * L / 6.0;
		Out.Torque -= DVec3{0.02 * Omega.X * Damp * Radius * Radius / (L * L), Omega.Y * Damp, Omega.Z * Damp};
		return Out;
	}

	inline void StepNode(ThermalNode& N, double Flux, double Capacity, double Emissivity, double Background, double Dt)
	{
		N.Flux = Flux;
		const double T = N.Temperature;
		const double Rad = Emissivity * StefanBoltzmann * (T * T * T * T - Background * Background * Background * Background);
		N.Temperature += (Flux - Rad) * Dt / Capacity;
		if (N.Temperature < 3.0) { N.Temperature = 3.0; }
		if (N.Temperature > N.Peak) { N.Peak = N.Temperature; }
	}

	/** Thermal nodes for one step: Sutton–Graves on the faces that see the flow, radiative cooling. */
	inline void StepThermal(const RocketSpec& S, RocketState& St, const DVec3& UBody, double Density, double V, double AmbientT, double Dt)
	{
		const ThermalSpec& T = S.Thermal;
		const StageSpec& Top = S.Stages[S.NumStages - 1];
		const double Rho = Density > 0.0 ? Density : 0.0;
		const double NoseFlux = SuttonGravesK * std::sqrt(Rho / T.NoseRadius) * V * V * V;
		const double SideFlux = SuttonGravesK * std::sqrt(Rho / (0.8 * Top.Radius)) * V * V * V;
		St.Air.HeatFlux = NoseFlux;
		auto Face = [&T](const DVec3& N, const DVec3& U) { const double C = Dot(N, U); return C > 0.0 ? std::pow(C, 1.5) * (1.0 - T.LeeFraction) + T.LeeFraction : T.LeeFraction; };
		const DVec3 U = V > 0.5 ? UBody : DVec3{1.0, 0.0, 0.0};
		const double Bg = AmbientT > 150.0 ? AmbientT : 150.0; // sky and ground; deep space sees a warm planet nearby
		const double Plume = T.PlumeBaseHeating * St.Air.Thrust / (S.Stages[St.FirstStage].Engine.ThrustVac > 0.0 ? S.Stages[St.FirstStage].Engine.ThrustVac : 1.0);
		StepNode(St.Nose, NoseFlux * Face({1.0, 0.0, 0.0}, U), T.NoseCapacity, T.TileEmissivity, Bg, Dt);
		StepNode(St.Belly, SideFlux * Face({0.0, 0.0, -1.0}, U), T.BellyCapacity, T.TileEmissivity, Bg, Dt);
		StepNode(St.Dorsal, SideFlux * Face({0.0, 0.0, 1.0}, U), T.DorsalCapacity, T.SteelEmissivity, Bg, Dt);
		StepNode(St.Base, NoseFlux * 0.6 * Face({-1.0, 0.0, 0.0}, U) + Plume, T.BaseCapacity, T.SteelEmissivity, Bg, Dt);
		// Bells: heat with the burn (a regeneratively cooled throat, a radiatively cooled skirt).
		const double Burn = St.ThrottleActual;
		const double Eq = 300.0 + 1050.0 * Burn;
		const double K = Burn > St.NozzleTemperature / 1400.0 ? 0.5 : 0.04; // heats fast, cools slowly
		St.NozzleTemperature += (Eq - St.NozzleTemperature) * (1.0 - std::exp(-K * Dt));
	}

	// --- Attitude control -----------------------------------------------------------------------------

	struct AttitudeTarget
	{
		bool bValid = false;
		DVec3 Forward{1.0, 0.0, 0.0};  // frame: where the nose should point
		DVec3 Up{0.0, 0.0, 1.0};       // frame: dorsal reference (projected)
		bool bRoll = true;             // control roll to Up (else hold the roll rate at zero)
	};

	struct GuidanceOutput
	{
		AttitudeTarget Attitude;
		bool bRates = false;           // manual rate command in RateCommand (body algebra)
		DVec3 RateCommand;
		bool bThrottle = false;        // guidance owns the throttle
		double Throttle = 0.0;
		bool bEngineOn = false;
		bool bFlapsDeployed = false;
	};

	/** The torque the effectors could give now (body algebra magnitudes per axis). */
	struct ControlAuthority
	{
		DVec3 Gimbal, Rcs, Flaps;
		DVec3 Total() const { return Gimbal + Rcs + Flaps; }
	};

	/** Body angular-velocity command from an attitude target (rate limited by what can stop it). */
	inline DVec3 AttitudeRates(const RocketSpec& S, const RocketState& St, const AttitudeTarget& T, const DVec3& AlphaMax)
	{
		const DQuat& Q = St.Orientation;
		const DVec3 X = Q.Rotate({1.0, 0.0, 0.0});
		const DVec3 Z = Q.Rotate({0.0, 0.0, 1.0});
		const DVec3 D = SafeNormal(T.Forward, X);
		const DVec3 E = Cross(X, D);
		const double SinT = E.Length();
		const double Theta = std::atan2(SinT, Dot(X, D));
		DVec3 WFrame;
		if (Theta > 1e-6)
		{
			const DVec3 Axis = SinT > 1e-9 ? E / SinT : Q.Rotate({0.0, 1.0, 0.0}) * -1.0;
			const DVec3 AxisB = Q.Unrotate(Axis);
			const double Alpha = std::fabs(AxisB.Y) * AlphaMax.Y + std::fabs(AxisB.Z) * AlphaMax.Z;
			const double Stop = std::sqrt(2.0 * S.Fbw.StopFraction * (Alpha > 1e-6 ? Alpha : 1e-6) * Theta);
			const double W = std::fmin(std::fmin(S.Fbw.AngleGain * Theta, Stop), S.Fbw.MaxRate);
			WFrame = Axis * W;
		}
		DVec3 WBody = Q.Unrotate(WFrame);
		WBody.X = 0.0; // roll is handled on its own
		if (T.bRoll)
		{
			DVec3 Up = T.Up - X * Dot(T.Up, X);
			if (Up.LengthSquared() > 1e-8)
			{
				Up = Up.Normalized();
				const double Phi = std::atan2(Dot(Cross(Z, Up), X), Dot(Z, Up)); // about +X, algebra sense
				const double Stop = std::sqrt(2.0 * S.Fbw.StopFraction * (AlphaMax.X > 1e-6 ? AlphaMax.X : 1e-6) * std::fabs(Phi));
				const double W = std::fmin(std::fmin(S.Fbw.AngleGain * std::fabs(Phi), Stop), S.Fbw.MaxRollRate);
				WBody.X = Phi >= 0.0 ? W : -W;
			}
		}
		return WBody;
	}

	/** Solve the 3×3 system M x = b (Cramer; returns false when singular). */
	inline bool Solve3(const double M[3][3], const double B[3], double X[3])
	{
		const double Det = M[0][0] * (M[1][1] * M[2][2] - M[1][2] * M[2][1]) - M[0][1] * (M[1][0] * M[2][2] - M[1][2] * M[2][0])
			+ M[0][2] * (M[1][0] * M[2][1] - M[1][1] * M[2][0]);
		if (std::fabs(Det) < 1e-12)
		{
			return false;
		}
		for (int C = 0; C < 3; ++C)
		{
			double T[3][3];
			for (int I = 0; I < 3; ++I)
			{
				for (int J = 0; J < 3; ++J) { T[I][J] = (J == C) ? B[I] : M[I][J]; }
			}
			X[C] = (T[0][0] * (T[1][1] * T[2][2] - T[1][2] * T[2][1]) - T[0][1] * (T[1][0] * T[2][2] - T[1][2] * T[2][0])
				+ T[0][2] * (T[1][0] * T[2][1] - T[1][1] * T[2][0])) / Det;
		}
		return true;
	}

	inline double ComponentOf(const DVec3& V, int I) { return I == 0 ? V.X : (I == 1 ? V.Y : V.Z); }

	/** Flap exposures for a wanted flap torque: least squares around the mid exposure, clamped. */
	inline void AllocateFlaps(const RocketSpec& S, const AeroResult& Aero, const DVec3& Wanted, double Out[NumFlaps])
	{
		// Wanted is the torque the flaps should add relative to their mid (trim) exposure.
		const double Lo = S.Flaps.MinExposure, Hi = 1.0, Mid = 0.5 * (Lo + Hi);
		const DVec3 Need = Wanted;
		// Δe = Jᵀ (J Jᵀ + λI)⁻¹ Need
		double JJ[3][3] = {};
		double Scale = 0.0;
		for (int I = 0; I < NumFlaps; ++I) { Scale += Aero.FlapTorquePerExposure[I].LengthSquared(); }
		const double Lambda = 1e-3 * Scale + 1e-9;
		for (int R = 0; R < 3; ++R)
		{
			for (int C = 0; C < 3; ++C)
			{
				double Sum = R == C ? Lambda : 0.0;
				for (int I = 0; I < NumFlaps; ++I) { Sum += ComponentOf(Aero.FlapTorquePerExposure[I], R) * ComponentOf(Aero.FlapTorquePerExposure[I], C); }
				JJ[R][C] = Sum;
			}
		}
		const double B[3] = {Need.X, Need.Y, Need.Z};
		double L[3] = {0.0, 0.0, 0.0};
		const bool bOk = Solve3(JJ, B, L);
		for (int I = 0; I < NumFlaps; ++I)
		{
			const DVec3& J = Aero.FlapTorquePerExposure[I];
			const double D = bOk ? (J.X * L[0] + J.Y * L[1] + J.Z * L[2]) : 0.0;
			Out[I] = Clamp(Mid + D, Lo, Hi);
		}
	}

	// --- Guidance -------------------------------------------------------------------------------------

	struct GuidanceContext
	{
		DVec3 Rcm, Vsurf, Vinertial, Up, Gravity, Spin;
		double Mass = 1.0;
		double GMag = 9.81;
		double Mu = 0.0;
		double AltitudeMean = 0.0;
		double Agl = 1.0e9;            // m from the feet to the ground
		double ThrustAvailable = 0.0;  // N at full throttle, current pressure
		double MinThrust = 0.0;
		double Qbar = 0.0;
		bool bAtmosphere = true;
		double Density = 0.0;
		OrbitInfo Orbit;
		bool bLandTarget = false;
		DVec3 LandTarget;
	};

	inline DVec3 HeadingDirection(const DVec3& Up, double Azimuth)
	{
		DVec3 North = DVec3{0.0, 0.0, 1.0} - Up * Up.Z;
		if (North.LengthSquared() < 1e-10) { North = DVec3{1.0, 0.0, 0.0} - Up * Up.X; }
		North = North.Normalized();
		const DVec3 East = Cross(Up, North);
		return North * std::cos(Azimuth) + East * std::sin(Azimuth);
	}

	/** Azimuth of the surface's own motion (Ω × r): launching along it gains the planet's spin. */
	inline double SpinHeading(const DVec3& Up, const DVec3& Spin)
	{
		const DVec3 Along = Cross(Spin, Up);
		if (Along.LengthSquared() < 1e-24)
		{
			return 90.0 * DegToRad;
		}
		const DVec3 N = HeadingDirection(Up, 0.0), E = HeadingDirection(Up, 0.5 * Pi);
		double A = std::atan2(Dot(Along, E), Dot(Along, N));
		if (A < 0.0) { A += TwoPi; }
		return A;
	}

	/** Rotate Dir toward Ref so that the angle between them is at most MaxAngle. */
	inline DVec3 LimitAngle(const DVec3& Dir, const DVec3& Ref, double MaxAngle)
	{
		const double C = Clamp(Dot(Dir, Ref), -1.0, 1.0);
		const double A = std::acos(C);
		if (A <= MaxAngle || A < 1e-9)
		{
			return Dir;
		}
		const DVec3 Perp = SafeNormal(Dir - Ref * C, Ref);
		return SafeNormal(Ref * std::cos(MaxAngle) + Perp * std::sin(MaxAngle), Ref);
	}

	/** Horizontal circular-orbit velocity at the current radius, in the plane of motion. */
	inline DVec3 CircularVelocity(const GuidanceContext& G)
	{
		const double R = G.Rcm.Length();
		DVec3 H = G.Vinertial - G.Up * Dot(G.Vinertial, G.Up);
		H = SafeNormal(H, Cross(DVec3{0.0, 0.0, 1.0}, G.Up).Normalized());
		return H * std::sqrt(G.Mu / R);
	}

	inline void SetPhase(GuidanceState& Gd, GuidancePhase P)
	{
		if (Gd.Phase != P)
		{
			Gd.Phase = P;
			Gd.Timer = 0.0;
		}
	}

	inline void GuideAscent(const RocketSpec& S, const RocketControls& C, const GuidanceContext& G, RocketState& St, GuidanceOutput& Out)
	{
		const GuidanceSpec& P = S.Guidance;
		GuidanceState& Gd = St.Gd;
		const DVec3 Heading = HeadingDirection(G.Up, C.LaunchHeading >= 0.0 ? C.LaunchHeading : SpinHeading(G.Up, G.Spin));
		Out.bThrottle = true;
		Out.bEngineOn = true;
		Out.Attitude.bValid = true;
		Out.Attitude.Up = G.Up;
		const double Target = C.TargetApoapsis;
		if (Gd.Phase == GuidancePhase::Idle)
		{
			Gd.LaunchRadius = G.Rcm.Length();
			SetPhase(Gd, St.Phase == RocketPhase::Clamped || St.Phase == RocketPhase::Grounded ? GuidancePhase::Liftoff : GuidancePhase::PitchProgram);
			if (G.Orbit.bClosed && G.Orbit.PeriapsisAltitude > 0.0 && G.AltitudeMean > 0.7 * Target)
			{
				SetPhase(Gd, G.Orbit.ApoapsisAltitude >= Target - 3000.0 ? GuidancePhase::CoastToApoapsis : GuidancePhase::PitchProgram);
			}
		}
		const double H = G.Rcm.Length() - Gd.LaunchRadius;
		const double VUp = Dot(G.Vsurf, G.Up);
		// Max-Q and g-limit throttle.
		double Throttle = 1.0;
		if (G.Qbar > P.MaxQ * 0.8)
		{
			Throttle = Clamp(1.0 - (G.Qbar - P.MaxQ * 0.8) / (P.MaxQ * 0.4), 0.0, 1.0);
		}
		if (G.ThrustAvailable > 0.0)
		{
			Throttle = std::fmin(Throttle, P.MaxAccelG * G0 * G.Mass / G.ThrustAvailable);
		}
		const DVec3 UpRef = G.Up;
		switch (Gd.Phase)
		{
		case GuidancePhase::Liftoff:
		{
			Out.Attitude.Forward = G.Up;
			Out.Attitude.Up = Heading * -1.0;   // dorsal side away from the heading: the pitch-over is "nose down" toward it
			Out.Throttle = 1.0;
			if (VUp > P.TurnStartSpeed && H > 150.0)
			{
				SetPhase(Gd, GuidancePhase::PitchProgram);
			}
			break;
		}
		case GuidancePhase::PitchProgram:
		{
			const double Frac = Clamp(H / P.TurnEndAltitude, 0.0, 1.0);
			const double Pitch = P.TurnEndPitch * std::pow(Frac, P.TurnExponent); // from vertical
			DVec3 Dir = G.Up * std::cos(Pitch) + Heading * std::sin(Pitch);
			// Keep the flow angle small while the air is thick.
			const double V = G.Vsurf.Length();
			if (V > 30.0 && G.Qbar > 200.0)
			{
				const double Limit = std::fmin(P.AlphaLimit, std::asin(Clamp(P.AscentQAlpha / G.Qbar, 0.0, 1.0)));
				Dir = LimitAngle(Dir, G.Vsurf / V, Limit);
			}
			Out.Attitude.Forward = Dir;
			Out.Attitude.Up = UpRef;
			Out.Throttle = Throttle;
			if (G.Orbit.bValid && G.Orbit.ApoapsisAltitude >= Target + P.ApoapsisMargin)
			{
				SetPhase(Gd, GuidancePhase::CoastToApoapsis);
			}
			break;
		}
		case GuidancePhase::CoastToApoapsis:
		{
			Out.Throttle = 0.0;
			Out.Attitude.Forward = SafeNormal(G.Vinertial, G.Up);
			Out.Attitude.Up = UpRef;
			// Drag in the upper air can pull the apoapsis back down: top it up.
			if (G.Orbit.bValid && G.Orbit.ApoapsisAltitude < Target - 3000.0 && G.Orbit.RadialSpeed > 0.0)
			{
				SetPhase(Gd, GuidancePhase::PitchProgram);
				break;
			}
			// Start the circularisation burn so that it is centred on the apoapsis.
			const DVec3 Dv = CircularVelocity(G) - G.Vinertial;
			const double Ve = G.ThrustAvailable > 0.0 && St.Air.MassFlow >= 0.0 ? S.Stages[St.FirstStage].Engine.ExhaustVelocity(G.Density > 0.0 ? St.Air.Pressure : 0.0) : 3000.0;
			const double Mdot = S.Stages[St.FirstStage].Engine.MassFlow();
			const double Burn = (Mdot > 0.0 && Ve > 0.0) ? G.Mass / Mdot * (1.0 - std::exp(-Dv.Length() / Ve)) : 0.0;
			Out.Attitude.Forward = SafeNormal(Dv, G.Up);
			if (G.Orbit.bClosed && (G.Orbit.TimeToApoapsis <= 0.5 * Burn + 1.0 || G.Orbit.RadialSpeed < -2.0) && G.AltitudeMean > 0.5 * Target)
			{
				SetPhase(Gd, GuidancePhase::Circularize);
			}
			break;
		}
		case GuidancePhase::Circularize:
		{
			const DVec3 Dv = CircularVelocity(G) - G.Vinertial;
			const double Need = Dv.Length();
			Out.Attitude.Forward = SafeNormal(Dv, Out.Attitude.Forward);
			Out.Attitude.Up = UpRef;
			const double Align = Dot(St.Orientation.Rotate({1.0, 0.0, 0.0}), Out.Attitude.Forward);
			// Taper: the last second of thrust is the remaining Δv.
			const double Taper = G.ThrustAvailable > 0.0 ? Need * G.Mass / (G.ThrustAvailable * 1.5) : 1.0;
			Out.Throttle = Align > 0.97 ? Clamp(Taper, 0.0, 1.0) : 0.0;
			if (Need < P.CircularizeTolerance || (G.Orbit.bClosed && G.Orbit.PeriapsisAltitude > Target - 1500.0 && Need < 8.0))
			{
				SetPhase(Gd, GuidancePhase::Orbit);
			}
			break;
		}
		case GuidancePhase::Orbit:
		default:
			Out.Throttle = 0.0;
			Out.bEngineOn = false;
			Out.Attitude.Forward = SafeNormal(G.Vinertial, G.Up);
			Out.Attitude.Up = UpRef;
			break;
		}
		if (Out.Throttle > 0.0 && Out.Throttle < S.Stages[St.FirstStage].Engine.MinThrottle * 0.5)
		{
			Out.Throttle = 0.0; // too little to be worth a light: coast
		}
	}

	inline void GuideLanding(const RocketSpec& S, const GuidanceContext& G, RocketState& St, GuidanceOutput& Out)
	{
		const GuidanceSpec& P = S.Guidance;
		GuidanceState& Gd = St.Gd;
		const EngineSpec& E = S.Stages[St.FirstStage].Engine;
		Out.bThrottle = true;
		Out.bEngineOn = true;
		Out.Throttle = 0.0;
		Out.Attitude.bValid = true;
		Out.Attitude.Up = G.Up;
		// Only the shuttle lands: it has the legs, and the landing profile is flown for it. On an airless
		// world the booster can reach orbit without running dry (the Moon needs ~1.7 km/s), and a LAND
		// with it still attached was flown by the whole stack: twice the mass on the booster's engines,
		// no legs ("GEAR UP"), and it hit the ground (Kanpeki round 7). Drop it first, high above the ground.
		if (!St.IsShipOnly(S))
		{
			if (St.Phase == RocketPhase::Flying && G.Agl > 2000.0)
			{
				Gd.bDropStage = true;
			}
			Out.bEngineOn = false;
			return;
		}
		const double TargetPeri = G.bAtmosphere ? P.DeorbitPeriapsis : P.AirlessDeorbitPeriapsis;
		const double V = G.Vsurf.Length();
		const double AMax = G.ThrustAvailable / G.Mass;
		const double ANet = std::fmax(1.0, P.ThrustMargin * AMax - G.GMag);
		const bool bDescending = Dot(G.Vsurf, G.Up) < 0.0;
		// Touchdown is final while the ship stands on the ground; it re-arms only once it is flying
		// again (a hop, or a relaunch with Land still selected).
		const bool bAirborneAgain = Gd.Phase == GuidancePhase::Touchdown && St.LegsOnGround == 0 && G.Agl > 5.0;
		if (Gd.Phase == GuidancePhase::Idle || bAirborneAgain)
		{
			const bool bHigh = G.Orbit.bValid && G.Orbit.PeriapsisAltitude > TargetPeri + 2000.0;
			SetPhase(Gd, bHigh ? GuidancePhase::Deorbit : GuidancePhase::Coast);
			Gd.bEngineCut = false;
		}

		// Ignition plan for the landing burn: the stopping distance at the margin plus the flip. In the
		// air the drag does most of the braking (a belly-flopping shuttle falls at ~60 m/s), so only
		// the fall counts there, and only once entry has bled the orbital speed off.
		const double Sink = std::fmax(0.0, -Dot(G.Vsurf, G.Up));
		const double PlanSpeed = G.bAtmosphere ? Sink : V;
		const double StopDist = PlanSpeed * PlanSpeed / (2.0 * ANet);
		const double Lead = PlanSpeed * (G.bAtmosphere ? P.FlipSeconds : 1.0);
		const double Trigger = (G.bAtmosphere && V > P.AirBurnMaxSpeed) ? -1.0 : StopDist + Lead + P.IgnitionMargin;

		switch (Gd.Phase)
		{
		case GuidancePhase::Deorbit:
		{
			const DVec3 Retro = SafeNormal(G.Vinertial * -1.0, G.Up * -1.0);
			Out.Attitude.Forward = Retro;
			const double Align = Dot(St.Orientation.Rotate({1.0, 0.0, 0.0}), Retro);
			const double Left = G.Orbit.bValid ? G.Orbit.PeriapsisAltitude - TargetPeri : 0.0;
			Out.Throttle = Align > 0.98 ? Clamp(Left / 25000.0, E.MinThrottle, 1.0) : 0.0;
			if (!G.Orbit.bValid || Left <= 0.0)
			{
				SetPhase(Gd, GuidancePhase::Coast);
			}
			break;
		}
		case GuidancePhase::Coast:
		case GuidancePhase::Entry:
		{
			const bool bAir = G.bAtmosphere && G.Density > 2e-6 && V > 5.0;
			if (bAir)
			{
				SetPhase(Gd, GuidancePhase::Entry);
				// Belly into the flow at the entry flow angle: X = v̂ cos α + n sin α, Z = −v̂ sin α + n cos α.
				const DVec3 Vh = G.Vsurf / V;
				DVec3 N = G.Up - Vh * Dot(G.Up, Vh);
				if (N.LengthSquared() < 1e-4)
				{
					const DVec3 X = St.Orientation.Rotate({1.0, 0.0, 0.0});
					N = X - Vh * Dot(X, Vh);
				}
				N = SafeNormal(N, St.Orientation.Rotate({1.0, 0.0, 0.0}));
				const double A = P.EntryAoA;
				Out.Attitude.Forward = Vh * std::cos(A) + N * std::sin(A);
				Out.Attitude.Up = Vh * -std::sin(A) + N * std::cos(A);
				Out.bFlapsDeployed = true;
			}
			else
			{
				Out.Attitude.Forward = SafeNormal(G.Vsurf * -1.0, G.Up);
				Out.Attitude.Up = G.Up;
			}
			if (bDescending && G.Agl < 1.0e8 && G.Agl <= Trigger)
			{
				SetPhase(Gd, GuidancePhase::LandingBurn);
				Gd.bEngineCut = false;
			}
			break;
		}
		case GuidancePhase::LandingBurn:
		{
			const double Hgt = std::fmax(0.0, G.Agl - 0.3);
			const double ARef = Clamp(P.ProfileShare * (AMax - G.GMag), 0.5, P.MaxProfileAccel);
			const double VzRef = -std::sqrt(P.TouchdownSpeed * P.TouchdownSpeed + 2.0 * ARef * Hgt);
			DVec3 VRef = G.Up * VzRef;
			if (G.bLandTarget)
			{
				// Fly over the chosen spot: close the offset over ~60 % of the time left to the ground, with a
				// speed cap that shrinks with height, so the sideways motion is gone before the legs touch.
				const DVec3 Off = G.LandTarget - G.Rcm;
				const DVec3 OffH = Off - G.Up * Dot(Off, G.Up);
				const double TimeToGo = Hgt / std::fmax(1.0, -VzRef);
				const double Cap = std::fmin(P.MaxDivertSpeed, P.DivertSpeedPerMetre * std::fmax(0.0, Hgt - P.DivertEndHeight));
				DVec3 VH = OffH * (1.0 / std::fmax(2.0, 0.6 * TimeToGo));
				const double VHLen = VH.Length();
				if (VHLen > Cap) { VH = VH * (Cap / VHLen); }
				VRef = VRef + VH;
			}
			// Track the profile with its own deceleration fed forward: d(VzRef)/dt = ARef · Vz / VzRef.
			const double Vz = Dot(G.Vsurf, G.Up);
			const double Feed = Vz < 0.0 ? ARef * Vz / VzRef : 0.0;
			DVec3 ACmd = (VRef - G.Vsurf) * P.VelocityGain + G.Up * Feed - G.Gravity;
			const double Horiz = (G.Vsurf - G.Up * Dot(G.Vsurf, G.Up)).Length();
			const double Tilt = Horiz > 30.0 ? P.MaxTiltFast : (Hgt > P.TiltHighHeight ? P.MaxTiltHigh : P.MaxTilt);
			const DVec3 Dir = LimitAngle(SafeNormal(ACmd, G.Up), G.Up, Tilt);
			const double AAlong = Dot(ACmd, Dir);
			Out.Attitude.Forward = Dir;
			Out.Attitude.Up = St.Orientation.Rotate({0.0, 0.0, 1.0});
			Out.Attitude.bRoll = false;
			Out.bFlapsDeployed = G.bAtmosphere;
			const double Want = G.ThrustAvailable > 0.0 ? AAlong * G.Mass / G.ThrustAvailable : 0.0;
			const double Align = Dot(St.Orientation.Rotate({1.0, 0.0, 0.0}), Dir);
			// Spool-down lead: thrust decays over SpoolTime after the cut and keeps braking by about
			// (a_thrust − g)·SpoolTime/2. On a light ship on a small world that alone can stop the fall,
			// so near the ground the engines are cut early enough that the tail-off ends at contact.
			const double AThrust = G.Mass > 0.0 ? St.ThrottleActual * G.ThrustAvailable / G.Mass : 0.0;
			const double LagDv = std::fmax(0.0, AThrust - G.GMag) * E.SpoolTime * 0.5;
			if (G.Agl < 1.5 && Sink <= LagDv + 0.3)
			{
				Gd.bEngineCut = true;
			}
			// Idle cut-off: even the minimum thrust is more than the profile wants (relight when it is not).
			else if (Want < E.MinThrottle * 0.85 && Dot(G.Vsurf, G.Up) > VzRef + 0.5)
			{
				Gd.bEngineCut = true;
			}
			// Last metre and a half: once the minimum thrust is more than the profile wants, stay cut and
			// drop onto the legs (no relight that would hop the ship back up). A fall from 1.5 m adds
			// at most √(2·g·1.5) ≈ 5.4 m/s at 9.81 m/s², 2.2 m/s on the Moon, both inside the leg stroke.
			else if (Gd.bEngineCut && G.Agl < 1.5 && Dot(G.Vsurf, G.Up) > -3.0)
			{
			}
			else if (Want > E.MinThrottle * 1.05 || Dot(G.Vsurf, G.Up) < VzRef - 1.0)
			{
				Gd.bEngineCut = false;
			}
			if (Align < 0.9 && Hgt > 15.0)
			{
				Out.Throttle = E.MinThrottle; // flipping: enough thrust to steer with the gimbals
			}
			else
			{
				Out.Throttle = Gd.bEngineCut ? 0.0 : Clamp(Want, E.MinThrottle, 1.0);
			}
			// Contact cut-off: a leg on the ground shuts the engines down, so the thrust cannot bounce
			// the ship back up (the legs' dampers take the last metre per second).
			if (St.LegsOnGround >= 1 && Dot(G.Vsurf, G.Up) > -4.0)
			{
				Out.Throttle = 0.0;
				Gd.bEngineCut = true;
			}
			if (St.LegsOnGround >= 3 && V < 3.0)
			{
				SetPhase(Gd, GuidancePhase::Touchdown);
			}
			break;
		}
		case GuidancePhase::Touchdown:
		default:
			Out.Throttle = 0.0;
			Out.bEngineOn = false;
			Out.Attitude.bValid = false;
			break;
		}
	}

	inline GuidanceOutput RunGuidance(const RocketSpec& S, const RocketControls& C, const GuidanceContext& G, RocketState& St)
	{
		GuidanceOutput Out;
		GuidanceState& Gd = St.Gd;
		if (Gd.Mode != C.Guidance)
		{
			Gd.Mode = C.Guidance;
			Gd.Phase = GuidancePhase::Idle;
			Gd.Timer = 0.0;
			Gd.bHoldValid = false;
		}
		const DQuat& Q = St.Orientation;
		const bool bStick = std::fabs(C.Pitch) + std::fabs(C.Yaw) + std::fabs(C.Roll) > 0.02;
		auto Rates = [&S, &C]() { return AV::Flight::OmegaFromRates({C.Roll * S.Fbw.MaxRollRate, C.Pitch * S.Fbw.MaxRate, C.Yaw * S.Fbw.MaxRate}); };
		switch (C.Guidance)
		{
		case RocketGuidance::Off:
			Out.bRates = true;
			Out.RateCommand = Rates();
			break;
		case RocketGuidance::Hold:
			if (bStick || !Gd.bHoldValid)
			{
				Out.bRates = true;
				Out.RateCommand = Rates();
				Gd.HoldForward = Q.Rotate({1.0, 0.0, 0.0});
				Gd.HoldUp = Q.Rotate({0.0, 0.0, 1.0});
				Gd.bHoldValid = !bStick && St.AngularVelocity.Length() < 0.02;
			}
			else
			{
				Out.Attitude.bValid = true;
				Out.Attitude.Forward = Gd.HoldForward;
				Out.Attitude.Up = Gd.HoldUp;
			}
			break;
		case RocketGuidance::Prograde:
		case RocketGuidance::Retrograde:
		case RocketGuidance::Vertical:
		{
			const bool bAirFrame = G.Qbar > 100.0 || G.AltitudeMean < 30000.0;
			const DVec3 Vel = bAirFrame ? G.Vsurf : G.Vinertial;
			DVec3 F = G.Up;
			if (C.Guidance != RocketGuidance::Vertical && Vel.Length() > 1.0)
			{
				F = Vel.Normalized() * (C.Guidance == RocketGuidance::Retrograde ? -1.0 : 1.0);
			}
			Out.Attitude.bValid = true;
			Out.Attitude.Forward = F;
			// Roll is the pilot's: keep the dorsal side where it is (the roll stick turns it).
			if (std::fabs(C.Roll) > 0.02 || !Gd.bHoldValid)
			{
				Gd.HoldUp = Q.Rotate({0.0, 0.0, 1.0});
				Gd.bHoldValid = std::fabs(C.Roll) <= 0.02;
			}
			Out.Attitude.Up = Gd.HoldUp;
			if (std::fabs(C.Roll) > 0.02)
			{
				Out.Attitude.bRoll = false;
			}
			break;
		}
		case RocketGuidance::Ascent:
			GuideAscent(S, C, G, St, Out);
			break;
		case RocketGuidance::Land:
			GuideLanding(S, G, St, Out);
			break;
		}
		return Out;
	}

	// --- Stage separation -----------------------------------------------------------------------------

	/**
	 * Drop the bottom stage. Momentum is conserved: the springs push the halves apart by the
	 * stage's SeparationDeltaV, shared by mass. Fills St.LastDebris. False when only one stage is left.
	 */
	inline bool SeparateStage(const RocketSpec& S, RocketState& St)
	{
		if (St.FirstStage >= S.NumStages - 1)
		{
			return false;
		}
		const int I = St.FirstStage;
		const StageSpec& B = S.Stages[I];
		const MassProperties Before = ComputeMass(S, St);
		// The dropped stage alone.
		double Only[MaxStages] = {};
		Only[I] = St.Propellant[I];
		MassProperties Deb;
		{
			RocketSpec One = S;
			One.NumStages = I + 1;
			Deb = ComputeMass(One, I, Only, 0.0);
		}
		const DQuat& Q = St.Orientation;
		const DVec3 Axis = Q.Rotate({1.0, 0.0, 0.0});
		const DVec3 OmegaF = Q.Rotate(St.AngularVelocity);
		const DVec3 RcmOld = St.Position + Axis * Before.CmX;
		const DVec3 VcmOld = St.Velocity + Cross(OmegaF, Axis * Before.CmX);
		const double MTotal = Before.Mass;
		const double MDeb = Deb.Mass;
		const double MUp = MTotal - MDeb;

		DebrisState& D = St.LastDebris;
		D = DebrisState();
		D.Stage = I;
		D.CmX = Deb.CmX;
		D.Mass = MDeb;
		D.Inertia = Deb.Inertia;
		D.Propellant = St.Propellant[I];
		D.Position = St.Position + Axis * Deb.CmX;
		D.Velocity = St.Velocity + Cross(OmegaF, Axis * Deb.CmX) - Axis * (B.SeparationDeltaV * MUp / MTotal);
		D.Orientation = Q;
		D.AngularVelocity = St.AngularVelocity;

		St.Propellant[I] = 0.0;
		St.FirstStage = I + 1;
		// The upper part keeps the momentum the dropped stage did not take.
		const DVec3 VcmUp = (VcmOld * MTotal - D.Velocity * MDeb) / MUp;
		const MassProperties After = ComputeMass(S, St);
		St.Velocity = VcmUp - Cross(OmegaF, Axis * After.CmX);
		(void)RcmOld;
		St.ThrottleActual = 0.0;
		St.bEngineRunning = false;
		St.GimbalY = St.GimbalZ = St.GimbalRoll = 0.0;
		St.SinceSeparation = 0.0;
		St.StageEmptySeconds = 0.0;
		++St.Separations;
		for (ContactState& Cs : St.Contacts) { Cs = ContactState(); }
		St.LegsOnGround = 0;
		St.bHullContact = false;
		return true;
	}

	// --- The step -------------------------------------------------------------------------------------

	inline void BuildContacts(const RocketSpec& S, int First, double CmX, ContactSpec Out[MaxContacts], int& OutN)
	{
		const StageSpec& B = S.Stages[First];
		OutN = B.NumContacts < MaxContacts ? B.NumContacts : MaxContacts;
		for (int I = 0; I < OutN; ++I)
		{
			Out[I] = B.Contacts[I];
			Out[I].Attach = DVec3{B.Contacts[I].Attach.X - CmX, B.Contacts[I].Attach.Y, B.Contacts[I].Attach.Z};
		}
	}

	inline void Step(const RocketSpec& S, const RocketControls& C, const RocketEnvironment& Env, const IGroundQuery* Ground,
		double Dt, RocketState& St, RocketDiagnostics* Diag = nullptr)
	{
		if (Dt <= 0.0)
		{
			return;
		}
		if (St.Gd.bDropStage)
		{
			St.Gd.bDropStage = false;
			if (St.Phase == RocketPhase::Flying)
			{
				SeparateStage(S, St); // the game sees the separation after this step and spawns the debris
			}
		}
		const bool bWreck = St.Phase == RocketPhase::Destroyed;
		const bool bParked = St.Phase == RocketPhase::Parked;
		const MassProperties MP = ComputeMass(S, St);
		const double Mass = MP.Mass;
		const DQuat Q = St.Orientation;
		const DVec3 Axis = Q.Rotate({1.0, 0.0, 0.0});
		const DVec3 OmegaF = Q.Rotate(St.AngularVelocity);
		const DVec3 CmArm = Axis * MP.CmX;
		const DVec3 Rcm = St.Position + CmArm;
		const DVec3 Vcm = St.Velocity + Cross(OmegaF, CmArm);
		const int First = St.FirstStage;
		const StageSpec& Bottom = S.Stages[First];
		const EngineSpec& E = Bottom.Engine;
		const bool bShipOnly = St.IsShipOnly(S);
		const bool bShipAttached = S.ShipIndex() >= First;
		St.SinceSeparation += Dt;

		// 1. Air data.
		RocketAir Air;
		Air.Density = Env.Density;
		Air.Pressure = Env.Pressure;
		Air.Temperature = Env.Temperature;
		Air.Mass = Mass;
		Air.CmX = MP.CmX;
		const DVec3 VAirFrame = Vcm - Env.Wind;
		const DVec3 VAirBody = Q.Unrotate(VAirFrame);
		const double V = VAirBody.Length();
		Air.TrueAirspeed = V;
		Air.Qbar = 0.5 * Env.Density * V * V;
		Air.Mach = V / AV::Flight::SpeedOfSound(Env.Temperature > 1.0 ? Env.Temperature : 288.15);
		Air.FlowAngle = V > 0.5 ? std::acos(Clamp(VAirBody.X / V, -1.0, 1.0)) : 0.0;
		Air.QAlpha = Air.Qbar * std::sin(Air.FlowAngle);
		const double GMag = Env.Gravity.Length();
		const DVec3 Up = SafeNormal(Rcm, Axis);
		const double Mu = GravitationalParameter(Env, Rcm);
		const DVec3 Vi = Vcm + Cross(Env.FrameSpin, Rcm);
		Air.Orbit = ComputeOrbit(Rcm, Vi, Mu, Env.BodyRadius);
		Air.AltitudeMean = Rcm.Length() - Env.BodyRadius;
		Air.Thrust = 0.0;
		DeltaVBudget(S, St, Env.Pressure, Air.StageDeltaV, Air.DeltaV);
		const double ThrustFull = E.Thrust(Env.Pressure, 1.0);
		Air.TWR = (GMag > 1e-6 && Mass > 0.0) ? ThrustFull / (Mass * GMag) : 0.0;
		Air.BurnTimeLeft = E.MassFlow() > 0.0 ? St.Propellant[First] / E.MassFlow() : 0.0;

		// 2. Guidance.
		GuidanceContext G;
		G.Rcm = Rcm;
		G.Vsurf = Vcm;
		G.Vinertial = Vi;
		G.Up = Up;
		G.Gravity = Env.Gravity;
		G.Spin = Env.FrameSpin;
		G.Mass = Mass;
		G.GMag = GMag;
		G.Mu = Mu;
		G.AltitudeMean = Air.AltitudeMean;
		G.Agl = Env.GroundDistance;
		G.ThrustAvailable = St.Propellant[First] > 0.0 ? ThrustFull : 0.0;
		G.MinThrust = ThrustFull * E.MinThrottle;
		G.Qbar = Air.Qbar;
		G.bAtmosphere = Env.bAtmosphere;
		G.Density = Env.Density;
		G.Orbit = Air.Orbit;
		G.bLandTarget = Env.bLandTarget;
		G.LandTarget = Env.LandTarget;
		St.Air.Pressure = Env.Pressure; // guidance reads last pressure for burn planning
		GuidanceOutput Gd = (bWreck || bParked) ? GuidanceOutput{} : RunGuidance(S, C, G, St);
		St.Gd.Timer += Dt;

		// 3. Engines: arming, spool, propellant, automatic staging.
		const bool bArmed = Gd.bThrottle ? Gd.bEngineOn : C.bEngineOn;
		double Command = Gd.bThrottle ? Gd.Throttle : C.Throttle;
		Command = Clamp(Command, 0.0, 1.0);
		const bool bHasProp = St.Propellant[First] > 0.0;
		const bool bWantRun = !bWreck && !bParked && bArmed && Command > 1e-3 && bHasProp && St.SinceSeparation >= Bottom.IgnitionDelay;
		if (bWantRun && !St.bEngineRunning)
		{
			++St.Ignitions;
		}
		St.bEngineRunning = bWantRun;
		const double Effective = bWantRun ? std::fmax(Command, E.MinThrottle) : 0.0;
		St.ThrottleActual += (Effective - St.ThrottleActual) * (1.0 - std::exp(-Dt / (E.SpoolTime > 1e-3 ? E.SpoolTime : 1e-3)));
		if (!bHasProp)
		{
			St.ThrottleActual = 0.0;
		}
		const double Mdot = St.ThrottleActual * E.MassFlow();
		const double Burned = std::fmin(St.Propellant[First], Mdot * Dt);
		St.Propellant[First] -= Burned;
		Air.MassFlow = Mdot;
		Air.Thrust = E.Thrust(Env.Pressure, St.ThrottleActual);
		// Staging by itself: the bottom stage has run dry while the engines are commanded.
		if (C.bAutoStage && !bWreck && bArmed && Command > 1e-3 && St.Propellant[First] <= 0.0 && First < S.NumStages - 1 && St.Phase != RocketPhase::Clamped)
		{
			St.StageEmptySeconds += Dt;
		}
		else
		{
			St.StageEmptySeconds = 0.0;
		}

		// 4. Aerodynamics (with the flap Jacobian for allocation).
		double FlapCmd[NumFlaps];
		for (int I = 0; I < NumFlaps; ++I) { FlapCmd[I] = S.Flaps.MinExposure; }
		const AeroResult Aero = ComputeAero(S, First, MP.CmX, VAirBody, St.AngularVelocity, Env.Density, Air.Mach, St.FlapExposure, bShipOnly);

		// 5. Attitude control: rate command -> torque -> gimbal, flaps, RCS.
		const double Thrust = Air.Thrust;
		const double ArmLen = E.GimbalX - MP.CmX; // negative: engines below the centre of mass
		ControlAuthority Auth;
		const double SinG = std::sin(E.GimbalRange);
		Auth.Gimbal = {E.RingRadius > 0.0 ? Thrust * SinG * E.RingRadius * 0.5 : 0.0, Thrust * SinG * std::fabs(ArmLen), Thrust * SinG * std::fabs(ArmLen)};
		const bool bRcs = C.bRcs && bShipAttached && St.RcsPropellant > 0.0 && !bWreck;
		if (bRcs)
		{
			Auth.Rcs = {S.Rcs.RollTorque, S.Rcs.PitchYawTorque, S.Rcs.PitchYawTorque};
		}
		if (bShipOnly)
		{
			for (int I = 0; I < NumFlaps; ++I)
			{
				const DVec3& J = Aero.FlapTorquePerExposure[I];
				Auth.Flaps += DVec3{std::fabs(J.X), std::fabs(J.Y), std::fabs(J.Z)} * (0.5 * (1.0 - S.Flaps.MinExposure));
			}
		}
		const DVec3 Total = Auth.Total();
		const DVec3 AlphaMax{Total.X / MP.Inertia.X, Total.Y / MP.Inertia.Y, Total.Z / MP.Inertia.Z};
		DVec3 TorqueCmd;
		const bool bControl = !bWreck && !bParked && St.Phase != RocketPhase::Clamped && (Gd.bRates || Gd.Attitude.bValid)
			&& !(St.LegsOnGround > 0 && Thrust < Mass * GMag * 0.8);
		if (bControl)
		{
			const DVec3 WCmd = Gd.bRates ? Gd.RateCommand : AttitudeRates(S, St, Gd.Attitude, AlphaMax);
			const DVec3 Err = WCmd - St.AngularVelocity;
			TorqueCmd = DVec3{MP.Inertia.X * Err.X, MP.Inertia.Y * Err.Y, MP.Inertia.Z * Err.Z} * S.Fbw.RateGain;
			// Gyroscopic coupling fed forward.
			const DVec3 IW{MP.Inertia.X * St.AngularVelocity.X, MP.Inertia.Y * St.AngularVelocity.Y, MP.Inertia.Z * St.AngularVelocity.Z};
			TorqueCmd += Cross(St.AngularVelocity, IW);
			// The aerodynamic moment is a disturbance the loop sees; feed the known part forward. The
			// flaps' own deflection from mid is a control, not a disturbance: leave it out of the feed.
			DVec3 AeroBase = Aero.Torque;
			if (bShipOnly)
			{
				const double MidE = 0.5 * (1.0 + S.Flaps.MinExposure);
				for (int I = 0; I < NumFlaps; ++I) { AeroBase -= Aero.FlapTorquePerExposure[I] * (St.FlapExposure[I] - MidE); }
			}
			TorqueCmd -= AeroBase * 0.8;
		}
		// Gimbals.
		DVec3 TorqueGimbal;
		double WantY = 0.0, WantZ = 0.0, WantRoll = 0.0;
		if (Thrust > 1.0 && std::fabs(ArmLen) > 0.1)
		{
			// τ = r × F with r = (L, 0, 0), F = T (1, gy, gz): τy = −L T gz, τz = L T gy.
			WantZ = Clamp(-TorqueCmd.Y / (ArmLen * Thrust), -SinG, SinG);
			WantY = Clamp(TorqueCmd.Z / (ArmLen * Thrust), -SinG, SinG);
			if (E.RingRadius > 0.0)
			{
				WantRoll = Clamp(TorqueCmd.X / (0.5 * E.RingRadius * Thrust), -SinG, SinG);
			}
		}
		const double GStep = E.GimbalRate * Dt;
		St.GimbalY = AV::Flight::MoveTowards(St.GimbalY, WantY, GStep);
		St.GimbalZ = AV::Flight::MoveTowards(St.GimbalZ, WantZ, GStep);
		St.GimbalRoll = AV::Flight::MoveTowards(St.GimbalRoll, WantRoll, GStep);
		const DVec3 ThrustBody = DVec3{1.0, St.GimbalY, St.GimbalZ}.Normalized() * Thrust;
		TorqueGimbal = Cross(DVec3{ArmLen, 0.0, 0.0}, ThrustBody) + DVec3{0.5 * E.RingRadius * Thrust * St.GimbalRoll, 0.0, 0.0};
		DVec3 Remaining = TorqueCmd - TorqueGimbal;
		// Flaps (shuttle alone, in the air).
		const bool bFlaps = bShipOnly && Air.Qbar > 5.0 && !bWreck && bControl;
		if (bFlaps)
		{
			AllocateFlaps(S, Aero, Remaining, FlapCmd);
		}
		else if (bShipOnly && (Gd.bFlapsDeployed))
		{
			for (int I = 0; I < NumFlaps; ++I) { FlapCmd[I] = 0.5 * (1.0 + S.Flaps.MinExposure); }
		}
		DVec3 TorqueFlapsPredicted;
		for (int I = 0; I < NumFlaps; ++I)
		{
			const double Mid = 0.5 * (1.0 + S.Flaps.MinExposure);
			if (bFlaps) { TorqueFlapsPredicted += Aero.FlapTorquePerExposure[I] * (FlapCmd[I] - Mid); }
			St.FlapExposure[I] = AV::Flight::MoveTowards(St.FlapExposure[I], FlapCmd[I], S.Flaps.Rate * Dt);
		}
		Remaining -= TorqueFlapsPredicted;
		// RCS takes what is left.
		DVec3 TorqueRcs;
		if (bRcs && bControl)
		{
			TorqueRcs = {Clamp(Remaining.X, -Auth.Rcs.X, Auth.Rcs.X), Clamp(Remaining.Y, -Auth.Rcs.Y, Auth.Rcs.Y), Clamp(Remaining.Z, -Auth.Rcs.Z, Auth.Rcs.Z)};
			// Dead band: tiny corrections do not fire the thrusters.
			auto Deadband = [](double T, double Max) { return std::fabs(T) < 0.06 * Max ? 0.0 : T; };
			TorqueRcs = {Deadband(TorqueRcs.X, Auth.Rcs.X), Deadband(TorqueRcs.Y, Auth.Rcs.Y), Deadband(TorqueRcs.Z, Auth.Rcs.Z)};
			const double RcsThrust = (std::fabs(TorqueRcs.X) + std::fabs(TorqueRcs.Y) + std::fabs(TorqueRcs.Z)) / (S.Rcs.Arm > 0.1 ? S.Rcs.Arm : 0.1);
			St.RcsPropellant = std::fmax(0.0, St.RcsPropellant - RcsThrust / (S.Rcs.Isp * G0) * Dt);
		}

		// 6. Forces.
		const DVec3 AeroFrame = Q.Rotate(Aero.Force);
		const DVec3 ThrustFrame = Q.Rotate(ThrustBody);
		DVec3 TorqueBody = Aero.Torque + TorqueGimbal + TorqueRcs;
		ContactSpec Contacts[MaxContacts];
		int NumContacts = 0;
		BuildContacts(S, First, MP.CmX, Contacts, NumContacts);
		AV::Flight::ContactInputs CI;
		CI.Specs = Contacts;
		CI.NumContacts = NumContacts;
		CI.GearExtension = 1.0;
		CI.Brake = 1.0;
		CI.Mass = Mass;
		CI.GroundJump = 0.08; // streamed terrain refining under a parked ship eases in (AVFlightModel ContactInputs)
		CI.InvInertia = DVec3{1.0 / MP.Inertia.X, 1.0 / MP.Inertia.Y, 1.0 / MP.Inertia.Z};
		const bool bClamped = St.Phase == RocketPhase::Clamped;
		AV::Flight::ContactResult Contact;
		if (!bClamped && !bParked)
		{
			Contact = AV::Flight::SolveContacts(CI, Ground, Rcm, Vcm, Q, OmegaF, Dt, St.Contacts, TorqueBody);
			TorqueBody = Contact.TorqueBody;
		}
		St.LegsOnGround = Contact.Wheels;
		St.bHullContact = Contact.bHull;

		// 7. Integrate the centre of mass and the attitude.
		const DVec3 Spin = Env.FrameSpin;
		const DVec3 Pseudo = Cross(Spin, Vcm) * -2.0 - Cross(Spin, Cross(Spin, Rcm));
		const DVec3 NonGrav = AeroFrame + ThrustFrame + Contact.ForceFrame;
		Air.SpecificForceBody = Q.Unrotate(NonGrav / Mass);
		Air.LoadFactor = Air.SpecificForceBody.Length() / StandardGravity;
		if (bClamped || bParked)
		{
			// Held on the pad (or frozen): nothing moves; the clamps let go once thrust beats the weight.
			St.Velocity = {};
			St.AngularVelocity = {};
			Air.SpecificForceBody = Q.Unrotate(Env.Gravity * -1.0);
			Air.LoadFactor = GMag / StandardGravity;
			if (bClamped && Thrust > S.ClampReleaseTWR * Mass * GMag)
			{
				St.ClampTimer += Dt;
				if (St.ClampTimer > 0.25)
				{
					St.Phase = RocketPhase::Flying;
				}
			}
			else
			{
				St.ClampTimer = 0.0;
			}
		}
		else
		{
			const DVec3 Accel = NonGrav / Mass + Env.Gravity + Pseudo;
			const DVec3& I = MP.Inertia;
			const DVec3& W = St.AngularVelocity;
			const DVec3 IW{I.X * W.X, I.Y * W.Y, I.Z * W.Z};
			const DVec3 Net = TorqueBody - Cross(W, IW);
			DVec3 VcmNew = Vcm + Accel * Dt;
			St.AngularVelocity += DVec3{Net.X / I.X, Net.Y / I.Y, Net.Z / I.Z} * Dt;
			// Static friction at rest (as AVFlightModel's StaticHold). The feet's friction is a
			// slip-velocity law, so a tall ship standing on its legs never quite comes to rest: it
			// rocked at ~0.3 m/s for ever after a landing. Standing upright on three or more legs,
			// engines (nearly) off and slower than StaticHoldSpeed, the feet stick: no sliding and no
			// rocking. The leg springs keep working, and a ship tilted past StaticHoldTilt can still fall.
			{
				const DVec3 LocalUp = SafeNormal(Rcm, {0.0, 0.0, 1.0});
				const double Upright = Dot(St.Orientation.Rotate({1.0, 0.0, 0.0}), LocalUp);
				if (Contact.Wheels >= 3 && !Contact.bHull && Thrust < S.StaticHoldThrust * Mass * GMag
					&& VcmNew.Length() < S.StaticHoldSpeed && Upright > std::cos(S.StaticHoldTilt))
				{
					VcmNew = LocalUp * Dot(VcmNew, LocalUp);
					DVec3 FrameW = St.Orientation.Rotate(St.AngularVelocity);
					FrameW = LocalUp * Dot(FrameW, LocalUp);
					St.AngularVelocity = St.Orientation.Unrotate(FrameW);
				}
			}
			const DVec3 RcmNew = Rcm + VcmNew * Dt;
			const double WMag = St.AngularVelocity.Length();
			if (WMag > 1e-12)
			{
				St.Orientation = (St.Orientation * DQuat::FromAxisAngle(St.AngularVelocity, WMag * Dt)).Normalized();
			}
			// Back to the reference point with this step's centre of mass.
			const DVec3 ArmNew = St.Orientation.Rotate({MP.CmX, 0.0, 0.0});
			St.Position = RcmNew - ArmNew;
			St.Velocity = VcmNew - Cross(St.Orientation.Rotate(St.AngularVelocity), ArmNew);
		}

		// 8. Thermal and structure.
		const DVec3 UBody = V > 0.5 ? VAirBody / V : DVec3{1.0, 0.0, 0.0};
		Air.Thrust = Thrust;
		St.Air = Air;
		StepThermal(S, St, UBody, Env.Density, V, Env.Temperature > 0.0 ? Env.Temperature : 0.0, Dt);
		Air.HeatFlux = St.Air.HeatFlux;
		St.Air = Air;
		St.MaxQbar = std::fmax(St.MaxQbar, Air.Qbar);
		St.MaxQAlpha = std::fmax(St.MaxQAlpha, Air.QAlpha);
		if (!bClamped && !bParked && Contact.Wheels == 0 && !Contact.bHull)
		{
			St.MaxLoadG = std::fmax(St.MaxLoadG, Air.LoadFactor);
		}
		if (!bWreck)
		{
			const ThermalSpec& T = S.Thermal;
			const StageSpec& TopStage = S.Stages[S.NumStages - 1];
			const double QaLimit = (First == S.NumStages - 1) ? TopStage.QAlphaLimit : Bottom.QAlphaLimit;
			const double Sq = Air.QAlpha / QaLimit;
			const double Sn = (Contact.Wheels == 0 && !Contact.bHull) ? Air.LoadFactor / S.Aero.MaxLoadG : 0.0;
			auto Heat = [](const ThermalNode& N, double Limit) { return (N.Temperature - 300.0) / (Limit - 300.0); };
			const double Sh = std::fmax(std::fmax(Heat(St.Nose, T.NoseLimit), Heat(St.Belly, T.BellyLimit)), std::fmax(Heat(St.Dorsal, T.DorsalLimit), Heat(St.Base, T.BaseLimit)));
			St.Integrity -= (DamageRate(Sq) + DamageRate(Sn) + DamageRate(Sh)) * Dt;
			RocketFailure Fail = RocketFailure::None;
			if (Sq > 1.6) { Fail = RocketFailure::Breakup; }
			else if (Sn > 1.5) { Fail = RocketFailure::Overload; }
			else if (Sh > 1.4) { Fail = RocketFailure::Overheat; }
			else if (St.Integrity <= 0.0)
			{
				Fail = Sh >= Sq && Sh >= Sn ? RocketFailure::Overheat : (Sq >= Sn ? RocketFailure::Breakup : RocketFailure::Overload);
			}
			if (Contact.bCrash) { Fail = RocketFailure::Impact; }
			// Toppled: lying on its side with a hull point down.
			if (Fail == RocketFailure::None && Contact.bHull && Dot(St.Orientation.Rotate({1.0, 0.0, 0.0}), Up) < 0.6 && V < 20.0
				&& Air.Qbar < 2000.0 && Thrust < Mass * GMag * 0.5)
			{
				Fail = RocketFailure::TippedOver;
			}
			if (Fail != RocketFailure::None)
			{
				St.Failure = Fail;
				St.Integrity = 0.0;
				St.Phase = RocketPhase::Destroyed;
				St.bEngineRunning = false;
				St.ThrottleActual = 0.0;
				if (Fail == RocketFailure::Impact)
				{
					St.Velocity = St.Velocity * 0.2;
					St.AngularVelocity = St.AngularVelocity * 0.2;
				}
			}
		}
		if (St.Phase != RocketPhase::Destroyed && St.Phase != RocketPhase::Clamped && St.Phase != RocketPhase::Parked)
		{
			St.Phase = (St.LegsOnGround > 0 || St.bHullContact) ? RocketPhase::Grounded : RocketPhase::Flying;
		}
		// Automatic staging as soon as the bottom stage has run dry (hot staging).
		if (St.StageEmptySeconds > 0.15 && St.Phase != RocketPhase::Destroyed)
		{
			SeparateStage(S, St);
		}
		St.Time += Dt;

		if (Diag)
		{
			Diag->ThrustFrame = ThrustFrame;
			Diag->AeroFrame = AeroFrame;
			Diag->ContactFrame = Contact.ForceFrame;
			Diag->TorqueCommand = TorqueCmd;
			Diag->TorqueGimbal = TorqueGimbal;
			Diag->TorqueRcs = TorqueRcs;
			Diag->TorqueFlaps = TorqueFlapsPredicted;
			Diag->TorqueAero = Aero.Torque;
			Diag->MaxImpactSpeed = Contact.MaxImpactSpeed;
			Diag->bAttitudeTarget = Gd.Attitude.bValid;
			Diag->TargetForward = Gd.Attitude.Forward;
		}
	}

	/** At rest on its feet: safe to freeze (nobody aboard). */
	inline bool IsAtRest(const RocketState& St, double SpeedTolerance = 0.08, double SpinTolerance = 0.02)
	{
		return St.LegsOnGround >= 3 && St.Velocity.Length() < SpeedTolerance && St.AngularVelocity.Length() < SpinTolerance && !St.bEngineRunning;
	}

	/** Velocity of a point fixed to the vehicle (vehicle coordinates): what someone stepping off inherits. */
	inline DVec3 PointVelocity(const RocketState& St, const DVec3& VehiclePoint)
	{
		return St.Velocity + Cross(St.Orientation.Rotate(St.AngularVelocity), St.Orientation.Rotate(VehiclePoint));
	}

	/** Reference-point height above flat ground when standing on the bottom stage's feet (spawn). */
	inline double StandingHeight(const RocketSpec& S, int FirstStage, double Gravity)
	{
		const StageSpec& B = S.Stages[FirstStage];
		const MassProperties M = [&S, FirstStage]()
		{
			double P[MaxStages];
			for (int I = 0; I < MaxStages; ++I) { P[I] = I < S.NumStages ? S.Stages[I].PropMass : 0.0; }
			return ComputeMass(S, FirstStage, P, S.Rcs.PropMass);
		}();
		int N = 0;
		for (int I = 0; I < B.NumContacts; ++I) { N += B.Contacts[I].Kind == ContactKind::Gear ? 1 : 0; }
		double Sum = 0.0;
		for (int I = 0; I < B.NumContacts; ++I)
		{
			const ContactSpec& L = B.Contacts[I];
			if (L.Kind == ContactKind::Gear)
			{
				const double Squash = M.Mass * Gravity / (N > 0 ? N : 1) / L.Stiffness;
				Sum += -(L.Attach.X + L.Dir.X * (L.Length - Squash / (std::fabs(L.Dir.X) > 0.1 ? std::fabs(L.Dir.X) : 1.0)));
			}
		}
		return N > 0 ? Sum / N : -B.BaseX;
	}

	// --- Dropped stages ---------------------------------------------------------------------------------

	/** A spent stage: no control, aerodynamics of a finned cylinder, its feet and hull points as contacts. */
	inline void StepDebris(const RocketSpec& S, const RocketEnvironment& Env, const IGroundQuery* Ground, double Dt, DebrisState& D)
	{
		if (D.Stage < 0 || D.Stage >= S.NumStages || D.bDestroyed || Dt <= 0.0)
		{
			D.Time += Dt;
			return;
		}
		if (D.bLanded)
		{
			D.Velocity = {};
			D.AngularVelocity = {};
			D.Time += Dt;
			return;
		}
		RocketSpec One = S;
		One.NumStages = D.Stage + 1;
		const DQuat Q = D.Orientation;
		const DVec3 VAirBody = Q.Unrotate(D.Velocity - Env.Wind);
		const double V = VAirBody.Length();
		const double Mach = V / AV::Flight::SpeedOfSound(Env.Temperature > 1.0 ? Env.Temperature : 288.15);
		const AeroResult Aero = ComputeAero(One, D.Stage, D.CmX, VAirBody, D.AngularVelocity, Env.Density, Mach, nullptr, false);
		ContactSpec Contacts[MaxContacts];
		int N = 0;
		BuildContacts(One, D.Stage, D.CmX, Contacts, N);
		AV::Flight::ContactInputs CI;
		CI.Specs = Contacts;
		CI.NumContacts = N;
		CI.GearExtension = 1.0;
		CI.Brake = 1.0;
		CI.Mass = D.Mass;
		const DVec3 OmegaF = Q.Rotate(D.AngularVelocity);
		const AV::Flight::ContactResult Contact = AV::Flight::SolveContacts(CI, Ground, D.Position, D.Velocity, Q, OmegaF, Dt, D.Contacts, Aero.Torque);
		D.ContactsOnGround = Contact.Wheels + (Contact.bHull ? 1 : 0);
		D.MaxImpactSpeed = std::fmax(D.MaxImpactSpeed, Contact.MaxImpactSpeed);
		if (Contact.MaxImpactSpeed > 25.0)
		{
			D.bDestroyed = true; // a hard hit: it breaks up where it lands
			D.Velocity = {};
			D.AngularVelocity = {};
			D.Time += Dt;
			return;
		}
		const DVec3 Spin = Env.FrameSpin;
		const DVec3 Pseudo = Cross(Spin, D.Velocity) * -2.0 - Cross(Spin, Cross(Spin, D.Position));
		const DVec3 Accel = (Q.Rotate(Aero.Force) + Contact.ForceFrame) / D.Mass + Env.Gravity + Pseudo;
		const DVec3& I = D.Inertia;
		const DVec3& W = D.AngularVelocity;
		const DVec3 IW{I.X * W.X, I.Y * W.Y, I.Z * W.Z};
		const DVec3 Net = Contact.TorqueBody - Cross(W, IW);
		D.Velocity += Accel * Dt;
		D.Position += D.Velocity * Dt;
		D.AngularVelocity += DVec3{Net.X / I.X, Net.Y / I.Y, Net.Z / I.Z} * Dt;
		const double WMag = D.AngularVelocity.Length();
		if (WMag > 1e-12)
		{
			D.Orientation = (D.Orientation * DQuat::FromAxisAngle(D.AngularVelocity, WMag * Dt)).Normalized();
		}
		if (D.ContactsOnGround > 0 && D.Velocity.Length() < 0.1 && D.AngularVelocity.Length() < 0.02)
		{
			D.bLanded = true;
		}
		D.Time += Dt;
	}
} // namespace AV::Rocket
