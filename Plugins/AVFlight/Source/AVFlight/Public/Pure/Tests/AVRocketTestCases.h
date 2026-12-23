// Copyright AetherVoxel. All rights reserved.
//
// AVRocketTestCases.h — the Kestrel rocket and orbital shuttle (Pure/AVRocketModel.h).
//
// Run by the same two harnesses as the aircraft and saucer cases (Tests/FlightMathTests in CI, and
// the AetherVoxel.Flight.Math automation test). Missions fly on the WS0 home planet (R 500 km,
// g 9.81, 12 h day) and on its Moon (R 150 km, g 1.62, airless) at 120 Hz, the game's fixed step.
// A full ground -> orbit -> ground mission is ~190,000 steps and runs in well under a second.

#pragma once

#include "Pure/AVRocketModel.h"
#include "Pure/AVRocketPlanner.h"
#include "Pure/AVEnvironmentModel.h"
#include "Pure/Tests/AVCoreTestCases.h" // Reporter

#include <cmath>
#include <cstdio>
#include <string>

namespace AV::Tests::Rocket
{
	using namespace AV::Rocket;
	using AV::Flight::SphereGround;

	constexpr double Dt = 1.0 / 120.0;

	/** One body: environment model, frame spin and analytic ground. */
	struct RocketWorld
	{
		BodyEnvironmentModel Model;
		DVec3 Spin;
		SphereGround Ground{500000.0};
		bool bHasGround = true;

		static RocketWorld Home()
		{
			RocketWorld W;
			W.Spin = {0.0, 0.0, TwoPi / 43200.0};
			return W;
		}

		static RocketWorld Moon()
		{
			RocketWorld W;
			W.Model.Radius = 150000.0;
			W.Model.SurfaceGravity = 1.62;
			W.Model.SeaLevelDensity = 0.0;
			W.Model.SeaLevelPressure = 0.0;
			W.Spin = {0.0, 0.0, TwoPi / (6.0 * 86400.0)};
			W.Ground = SphereGround(W.Model.Radius);
			return W;
		}

		/** Deep space: no gravity, no air, no spin, no ground (engine and control checks). */
		static RocketWorld Void()
		{
			RocketWorld W;
			W.Model.SurfaceGravity = 0.0;
			W.Model.SeaLevelDensity = 0.0;
			W.Model.SeaLevelPressure = 0.0;
			W.bHasGround = false;
			return W;
		}

		RocketEnvironment At(const RocketSpec& S, const RocketState& St) const
		{
			RocketEnvironment E;
			const MassProperties MP = ComputeMass(S, St);
			const DVec3 P = St.Position + St.Orientation.Rotate({MP.CmX, 0.0, 0.0});
			const bool bAir = Model.SeaLevelDensity > 0.0;
			E.Gravity = Model.SurfaceGravity > 0.0 ? Model.Gravity(P) : DVec3{};
			E.Density = bAir ? Model.AirDensity(P) : 0.0;
			E.Pressure = bAir ? Model.Pressure(P) : 0.0;
			E.Temperature = bAir ? Model.Temperature(P) : 0.0;
			E.FrameSpin = Spin;
			E.BodyRadius = Model.Radius;
			E.Mu = Model.SurfaceGravity * Model.Radius * Model.Radius;
			E.bAtmosphere = bAir;
			if (bHasGround)
			{
				const DVec3 Foot = St.Position + St.Orientation.Rotate({FootX(S, St.FirstStage), 0.0, 0.0});
				E.GroundDistance = Foot.Length() - Model.Radius;
			}
			return E;
		}

		const IGroundQuery* GroundQuery() const { return bHasGround ? &Ground : nullptr; }
	};

	/** Standing on the ground at the given point (frame-local direction), full tanks, clamped. */
	inline RocketState OnPad(const RocketSpec& S, const RocketWorld& W, const DVec3& Direction, int FirstStage = 0)
	{
		RocketState St;
		const DVec3 Pad = Direction.Normalized() * W.Model.Radius;
		St.Orientation = UprightOrientation(Pad, std::fabs(Direction.Normalized().Z) > 0.9 ? DVec3{1.0, 0.0, 0.0} : DVec3{0.0, 0.0, 1.0});
		St.Position = Pad + Pad.Normalized() * StandingHeight(S, FirstStage, W.Model.SurfaceGravity);
		ResetVehicle(S, St);
		if (FirstStage > 0)
		{
			for (int I = 0; I < FirstStage; ++I) { St.Propellant[I] = 0.0; }
			St.FirstStage = FirstStage;
			St.Phase = RocketPhase::Grounded;
		}
		return St;
	}

	inline double TiltDeg(const RocketState& St)
	{
		const double C = Dot(St.Orientation.Rotate({1.0, 0.0, 0.0}), St.Position.Normalized());
		return std::acos(Clamp(C, -1.0, 1.0)) * RadToDeg;
	}

	/** By hand, guidance HOLD: armed at full throttle it leaves the pad; unarmed, or at half throttle, it stays clamped. */
	inline void ManualLiftOff(Reporter& R)
	{
		const RocketSpec S = MakeKestrelSpec();
		const RocketWorld W = RocketWorld::Home();
		struct Case { bool bArmed; double Throttle; bool bLeaves; };
		for (const Case& T : {Case{true, 1.0, true}, Case{false, 1.0, false}, Case{true, 0.5, false}})
		{
			RocketState St = OnPad(S, W, {0.0, 0.3, 1.0});
			RocketControls C;
			C.bEngineOn = T.bArmed;
			C.Throttle = T.Throttle;
			for (int I = 0; I < static_cast<int>(10.0 / Dt); ++I) { Step(S, C, W.At(S, St), W.GroundQuery(), Dt, St); }
			R.True("Rocket/Manual: engines run only when armed", St.bEngineRunning == T.bArmed);
			R.True("Rocket/Manual: leaves the pad only at full power", (St.Phase == RocketPhase::Flying && W.At(S, St).GroundDistance > 100.0 && TiltDeg(St) < 3.0) == T.bLeaves);
		}
	}

	/** Steps until Done(St) or the time runs out; true if Done was reached. */
	template <typename FDone>
	inline bool Fly(const RocketSpec& S, const RocketControls& C, const RocketWorld& W, RocketState& St, double Seconds, FDone&& Done)
	{
		const int Steps = static_cast<int>(Seconds / Dt);
		for (int I = 0; I < Steps; ++I)
		{
			const RocketEnvironment E = W.At(S, St);
			Step(S, C, E, W.GroundQuery(), Dt, St);
			if (Done(St))
			{
				return true;
			}
			if (St.Phase == RocketPhase::Destroyed)
			{
				return false;
			}
		}
		return false;
	}

	// --- Propulsion and mass ------------------------------------------------------------------------

	/** A vacuum burn of the shuttle gives exactly the rocket equation, and the budget predicts it. */
	inline void RocketEquation(Reporter& R)
	{
		const RocketSpec S = MakeKestrelSpec();
		const RocketWorld W = RocketWorld::Void();
		RocketState St;
		St.Orientation = DQuat();
		ResetVehicle(S, St);
		St.FirstStage = 1;
		St.Propellant[0] = 0.0;
		St.Phase = RocketPhase::Flying;
		double Budget = 0.0, Total = 0.0;
		DeltaVBudget(S, St, 0.0, Budget, Total);
		const double M0 = ComputeMass(S, St).Mass;
		const double M1 = M0 - S.Stages[1].PropMass;
		const double Expected = S.Stages[1].Engine.IspVac * G0 * std::log(M0 / M1);

		RocketControls C;
		C.Guidance = RocketGuidance::Off;
		C.bEngineOn = true;
		C.Throttle = 1.0;
		C.bRcs = false;
		C.bAutoStage = false;
		const DVec3 V0 = St.Velocity;
		Fly(S, C, W, St, 200.0, [](const RocketState& X) { return X.Propellant[1] <= 0.0 && X.ThrottleActual < 1e-3; });
		// The reference point and the CoM differ only by rotation (none here): compare reference speeds.
		const double Dv = (St.Velocity - V0).Length();
		R.Near("Rocket: vacuum burn matches Isp g0 ln(m0/m1)", std::fabs(Dv - Expected) / Expected, 0.01);
		R.Near("Rocket: DeltaVBudget predicts the burn", std::fabs(Budget - Expected) / Expected, 0.005);
		R.True("Rocket: tanks run dry and the engines stop", St.Propellant[1] <= 0.0 && !St.bEngineRunning);
	}

	/** Mass bookkeeping and the centre of mass moving as the tanks drain. */
	inline void MassAndCentreOfMass(Reporter& R)
	{
		const RocketSpec S = MakeKestrelSpec();
		RocketState St;
		ResetVehicle(S, St);
		const MassProperties Full = ComputeMass(S, St);
		double Sum = S.Rcs.PropMass;
		for (int I = 0; I < S.NumStages; ++I) { Sum += S.Stages[I].DryMass + S.Stages[I].PropMass; }
		R.Near("Rocket: lift-off mass is the sum of the parts", std::fabs(Full.Mass - Sum), 1e-6);
		St.Propellant[0] = 0.0;
		const MassProperties Burnt = ComputeMass(S, St);
		R.True("Rocket: booster burn-out moves the CoM up the stack", Burnt.CmX > Full.CmX + 2.0);
		St.FirstStage = 1;
		const MassProperties Ship = ComputeMass(S, St);
		R.True("Rocket: shuttle alone has its CoM inside its own length", Ship.CmX > 0.0 && Ship.CmX < S.Stages[1].TopX);
		R.True("Rocket: inertia positive and pitch >> roll", Ship.Inertia.X > 0.0 && Ship.Inertia.Y > 4.0 * Ship.Inertia.X);
	}

	/** The pad clamps hold until thrust beats 1.12 x weight for 0.25 s. */
	inline void PadClamps(Reporter& R)
	{
		const RocketSpec S = MakeKestrelSpec();
		const RocketWorld W = RocketWorld::Home();
		RocketState St = OnPad(S, W, {1.0, 0.0, 0.0});
		const DVec3 P0 = St.Position;
		RocketControls C;
		C.Guidance = RocketGuidance::Hold;
		C.bEngineOn = true;
		C.Throttle = 0.6; // ~0.99 x weight at sea level
		Fly(S, C, W, St, 3.0, [](const RocketState&) { return false; });
		R.True("Rocket: clamped at 60 % throttle", St.Phase == RocketPhase::Clamped && (St.Position - P0).Length() < 1e-9);
		R.True("Rocket: engines run on the pad", St.bEngineRunning && St.ThrottleActual > 0.55);
		C.Throttle = 1.0;
		const bool bFree = Fly(S, C, W, St, 3.0, [](const RocketState& X) { return X.Phase == RocketPhase::Flying; });
		R.True("Rocket: full throttle releases the clamps", bFree);
		Fly(S, C, W, St, 5.0, [](const RocketState&) { return false; });
		R.True("Rocket: climbs off the pad upright", St.Position.Length() - P0.Length() > 20.0 && TiltDeg(St) < 3.0);
	}

	/** Pitch up with the engine gimbals, then with the RCS alone: same sense as the stick. */
	inline void ControlSigns(Reporter& R)
	{
		const RocketSpec S = MakeKestrelSpec();
		const RocketWorld W = RocketWorld::Void();
		for (int Pass = 0; Pass < 2; ++Pass)
		{
			RocketState St;
			ResetVehicle(S, St);
			St.FirstStage = 1;
			St.Propellant[0] = 0.0;
			St.Phase = RocketPhase::Flying;
			const DVec3 Z0 = St.Orientation.Rotate({0.0, 0.0, 1.0});
			const DVec3 Y0 = St.Orientation.Rotate({0.0, 1.0, 0.0});
			RocketControls C;
			C.Guidance = RocketGuidance::Off;
			C.bEngineOn = Pass == 0;
			C.Throttle = Pass == 0 ? 0.5 : 0.0;
			C.bRcs = Pass == 1;
			C.Pitch = 1.0;
			C.Yaw = 0.0;
			Fly(S, C, W, St, 1.5, [](const RocketState&) { return false; });
			const DVec3 Nose = St.Orientation.Rotate({1.0, 0.0, 0.0});
			const double TowardDorsal = Dot(Nose, Z0);
			R.True(Pass == 0 ? "Rocket: gimbals pitch the nose toward the dorsal side" : "Rocket: RCS pitches the nose toward the dorsal side",
				TowardDorsal > 0.02 && std::fabs(Dot(Nose, Y0)) < 0.25 * TowardDorsal);
			C.Pitch = 0.0;
			C.Yaw = 1.0;
			RocketState St2;
			ResetVehicle(S, St2);
			St2.FirstStage = 1;
			St2.Propellant[0] = 0.0;
			St2.Phase = RocketPhase::Flying;
			Fly(S, C, W, St2, 1.5, [](const RocketState&) { return false; });
			R.True(Pass == 0 ? "Rocket: gimbals yaw the nose to the right" : "Rocket: RCS yaws the nose to the right",
				Dot(St2.Orientation.Rotate({1.0, 0.0, 0.0}), Y0) > 0.02);
		}
	}

	// --- Missions -----------------------------------------------------------------------------------

	struct MissionResult
	{
		bool bOrbit = false;
		double OrbitTime = 0.0;
		double ShipPropAtOrbit = 0.0;
		OrbitInfo Orbit;
		double MaxQ = 0.0, MaxG = 0.0;
		int Separations = 0;
		RocketFailure Failure = RocketFailure::None;
		RocketState State;
	};

	inline MissionResult AscentToOrbit(const RocketSpec& S, const RocketWorld& W, const DVec3& Site, int FirstStage, double Apoapsis)
	{
		MissionResult M;
		M.State = OnPad(S, W, Site, FirstStage);
		RocketControls C;
		C.Guidance = RocketGuidance::Ascent;
		C.bEngineOn = true;
		C.TargetApoapsis = Apoapsis;
		M.bOrbit = Fly(S, C, W, M.State, 900.0, [](const RocketState& X) { return X.Gd.Phase == GuidancePhase::Orbit; });
		M.OrbitTime = M.State.Time;
		M.ShipPropAtOrbit = M.State.Propellant[S.ShipIndex()];
		M.Orbit = M.State.Air.Orbit;
		M.MaxQ = M.State.MaxQbar;
		M.MaxG = M.State.MaxLoadG;
		M.Separations = M.State.Separations;
		M.Failure = M.State.Failure;
		return M;
	}

	/** Home planet: lift-off, staging, pitch program, circularisation at 160 km. */
	inline void HomeAscent(Reporter& R)
	{
		const RocketSpec S = MakeKestrelSpec();
		const RocketWorld W = RocketWorld::Home();
		const MissionResult M = AscentToOrbit(S, W, {1.0, 0.0, 0.0}, 0, 160000.0);
		R.True("Rocket/Home: reaches orbit in under 8 minutes", M.bOrbit && M.OrbitTime < 480.0);
		R.True("Rocket/Home: periapsis above the air (> 140 km)", M.Orbit.bValid && M.Orbit.PeriapsisAltitude > 140000.0);
		R.Near("Rocket/Home: apoapsis on target", std::fabs(M.Orbit.ApoapsisAltitude - 160000.0), 8000.0);
		R.True("Rocket/Home: one stage dropped", M.Separations == 1 && M.State.FirstStage == 1);
		R.True("Rocket/Home: max-Q under 32 kPa, under 4.5 g", M.MaxQ < 32000.0 && M.MaxG < 4.5);
		R.True("Rocket/Home: shuttle keeps > 1.5 t for the way down", M.ShipPropAtOrbit > 1500.0);
		R.True("Rocket/Home: intact", M.Failure == RocketFailure::None && M.State.Integrity > 0.95);
		// A high-latitude site, flying north: still orbits (plane follows the launch azimuth).
		const DVec3 Site{std::cos(50.0 * DegToRad), 0.0, std::sin(50.0 * DegToRad)};
		const MissionResult M2 = AscentToOrbit(S, W, Site, 0, 160000.0);
		R.True("Rocket/Home: orbit from 50 deg latitude too", M2.bOrbit && M2.Orbit.PeriapsisAltitude > 140000.0);
	}

	/** One full orbit with the engines off: the orbit holds (integration drift < 1 km). */
	inline void OrbitCoast(Reporter& R)
	{
		const RocketSpec S = MakeKestrelSpec();
		const RocketWorld W = RocketWorld::Home();
		MissionResult M = AscentToOrbit(S, W, {1.0, 0.0, 0.0}, 0, 160000.0);
		RocketState St = M.State;
		RocketControls C;
		C.Guidance = RocketGuidance::Prograde;
		C.bEngineOn = false;
		// Let the circularisation tail-off finish before taking the reference.
		Fly(S, C, W, St, 5.0, [](const RocketState&) { return false; });
		const OrbitInfo O0 = St.Air.Orbit;
		Fly(S, C, W, St, O0.Period, [](const RocketState&) { return false; });
		const OrbitInfo O1 = St.Air.Orbit;
		R.True("Rocket/Orbit: closed orbit with a period", O0.bClosed && O0.Period > 1500.0);
		{
			// At rest on a world that does not spin: bound, not an escape (the panel used to read ESCAPE).
			const double MuMoon = 1.62 * 1.7374e6 * 1.7374e6;
			const OrbitInfo Rest = ComputeOrbit(DVec3{1.7374e6 - 83.0, 0.0, 0.0}, DVec3{0.0, 0.0, 0.0}, MuMoon, 1.7374e6);
			R.True("Rocket/Orbit: at rest on an airless world is bound, not escape", Rest.bClosed && Rest.Eccentricity < 1.0 && Rest.ApoapsisAltitude > -100.0 && Rest.ApoapsisAltitude < 0.0);
			R.True("Rocket/Orbit: ...with periapsis below the ground", Rest.PeriapsisAltitude < -1.0e6);
		}
		R.Near("Rocket/Orbit: apoapsis holds over one orbit", std::fabs(O1.ApoapsisAltitude - O0.ApoapsisAltitude), 1000.0);
		R.Near("Rocket/Orbit: periapsis holds over one orbit", std::fabs(O1.PeriapsisAltitude - O0.PeriapsisAltitude), 1000.0);
		R.True("Rocket/Orbit: no failure in vacuum", St.Failure == RocketFailure::None);
	}

	/** Orbit -> deorbit -> belly-flop entry -> flip -> landing burn -> standing on the legs. */
	inline void HomeReturnAndLanding(Reporter& R)
	{
		const RocketSpec S = MakeKestrelSpec();
		const RocketWorld W = RocketWorld::Home();
		MissionResult M = AscentToOrbit(S, W, {1.0, 0.0, 0.0}, 0, 160000.0);
		RocketState St = M.State;
		RocketControls C;
		C.Guidance = RocketGuidance::Land;
		C.bEngineOn = true;
		double MaxEntryFlow = 0.0, MinEntryFlow = 180.0;
		double TouchSpeed = 0.0;
		bool bTouch = false;
		const int Steps = static_cast<int>(2400.0 / Dt);
		for (int I = 0; I < Steps && St.Phase != RocketPhase::Destroyed; ++I)
		{
			const RocketEnvironment E = W.At(S, St);
			Step(S, C, E, W.GroundQuery(), Dt, St);
			if (St.Gd.Phase == GuidancePhase::Entry && St.Air.Qbar > 500.0)
			{
				MaxEntryFlow = std::fmax(MaxEntryFlow, St.Air.FlowAngle * RadToDeg);
				MinEntryFlow = std::fmin(MinEntryFlow, St.Air.FlowAngle * RadToDeg);
			}
			if (!bTouch && St.LegsOnGround > 0)
			{
				bTouch = true;
				TouchSpeed = St.Velocity.Length();
			}
			if (St.Gd.Phase == GuidancePhase::Touchdown)
			{
				break;
			}
		}
		R.True("Rocket/Land: touched down", St.Gd.Phase == GuidancePhase::Touchdown && St.Failure == RocketFailure::None);
		R.True("Rocket/Land: belly first through the air (flow 60-85 deg)", MinEntryFlow > 60.0 && MaxEntryFlow < 85.0);
		R.True("Rocket/Land: legs touch slower than 3 m/s", bTouch && TouchSpeed < 3.0);
		R.True("Rocket/Land: upright within 5 deg", TiltDeg(St) < 5.0);
		R.True("Rocket/Land: tiles and steel within limits", St.Belly.Peak < S.Thermal.BellyLimit && St.Dorsal.Peak < S.Thermal.DorsalLimit);
		R.True("Rocket/Land: RCS propellant to spare (flaps fly the entry)", St.RcsPropellant > 100.0);
		Fly(S, C, W, St, 15.0, [](const RocketState&) { return false; });
		R.True("Rocket/Land: comes to rest on its legs (no rocking)", IsAtRest(St, 0.02, 0.002) && St.Phase != RocketPhase::Destroyed);
	}

	/** The Moon: shuttle alone, up to a 30 km orbit and back down without air. */
	inline void MoonAscentAndLanding(Reporter& R)
	{
		const RocketSpec S = MakeKestrelSpec();
		const RocketWorld W = RocketWorld::Moon();
		MissionResult M = AscentToOrbit(S, W, {0.0, 1.0, 0.0}, 1, 30000.0);
		R.True("Rocket/Moon: shuttle alone reaches a 30 km orbit", M.bOrbit && M.Orbit.PeriapsisAltitude > 20000.0);
		RocketState St = M.State;
		RocketControls C;
		C.Guidance = RocketGuidance::Land;
		C.bEngineOn = true;
		double TouchSpeed = 0.0;
		bool bTouch = false;
		const int Steps = static_cast<int>(3000.0 / Dt);
		for (int I = 0; I < Steps && St.Phase != RocketPhase::Destroyed && St.Gd.Phase != GuidancePhase::Touchdown; ++I)
		{
			const RocketEnvironment E = W.At(S, St);
			Step(S, C, E, W.GroundQuery(), Dt, St);
			if (!bTouch && St.LegsOnGround > 0)
			{
				bTouch = true;
				TouchSpeed = St.Velocity.Length();
			}
		}
		R.True("Rocket/Moon: landed intact", St.Gd.Phase == GuidancePhase::Touchdown && St.Failure == RocketFailure::None);
		R.True("Rocket/Moon: soft touchdown (< 2 m/s), upright", bTouch && TouchSpeed < 2.0 && TiltDeg(St) < 5.0);
		Fly(S, C, W, St, 10.0, [](const RocketState&) { return false; });
		R.True("Rocket/Moon: at rest, engines off", IsAtRest(St, 0.02, 0.002));
	}

	/** Landing on a chosen spot: once the landing burn starts, a clearing 60 m to the side of the predicted touchdown becomes the
	 *  target; the shuttle must touch down on it, softly and upright. Run at home (air) and on the Moon. */
	inline void LandOnTarget(Reporter& R, const RocketWorld& W, const char* Name, double OrbitAltitude, int FirstStage, double Offset = 60.0)
	{
		const RocketSpec S = MakeKestrelSpec();
		MissionResult M = AscentToOrbit(S, W, {0.0, 1.0, 0.0}, FirstStage, OrbitAltitude);
		RocketState St = M.State;
		RocketControls C;
		C.Guidance = RocketGuidance::Land;
		C.bEngineOn = true;
		bool bTarget = false, bTouch = false;
		DVec3 Target;
		double TouchSpeed = 0.0;
		const int Steps = static_cast<int>(3000.0 / Dt);
		for (int I = 0; I < Steps && St.Phase != RocketPhase::Destroyed && St.Gd.Phase != GuidancePhase::Touchdown; ++I)
		{
			RocketEnvironment E = W.At(S, St);
			const DVec3 UpNow = St.Position.Normalized();
			const double HorizNow = (St.Velocity - UpNow * Dot(St.Velocity, UpNow)).Length();
			// As the game does it: once the burn has the shuttle low and nearly stopped sideways.
			if (!bTarget && St.Gd.Phase == GuidancePhase::LandingBurn && E.GroundDistance < 1500.0 && HorizNow < 60.0)
			{
				bTarget = true;
				const DVec3 Up = St.Position.Normalized();
				DVec3 Side = Cross(Up, St.Velocity);
				Side = Side.LengthSquared() > 1e-6 ? Side.Normalized() : Cross(Up, DVec3{0.0, 0.0, 1.0}).Normalized();
				// Around the predicted touchdown (the game searches there too), 60 m to the side.
				const DVec3 Vh = St.Velocity - Up * Dot(St.Velocity, Up);
				const double Tgo = E.GroundDistance / std::fmax(5.0, -Dot(St.Velocity, Up));
				const DVec3 Predicted = St.Position + Vh * (0.5 * Tgo);
				Target = (Predicted.Normalized() * W.Model.Radius + Side * Offset).Normalized() * W.Model.Radius;
			}
			E.bLandTarget = bTarget;
			E.LandTarget = Target;
			Step(S, C, E, W.GroundQuery(), Dt, St);
			if (!bTouch && St.LegsOnGround > 0)
			{
				bTouch = true;
				TouchSpeed = St.Velocity.Length();
			}
		}
		const DVec3 Up = St.Position.Normalized();
		const DVec3 Off = Target - St.Position;
		const double Miss = (Off - Up * Dot(Off, Up)).Length();
		const std::string N = std::string("Rocket/") + Name + ": ";
		R.True((N + "divert target chosen during the landing burn").c_str(), bTarget);
		R.True((N + "lands intact on the target (within 6 m)").c_str(), St.Gd.Phase == GuidancePhase::Touchdown && St.Failure == RocketFailure::None && Miss < 6.0);
		R.True((N + "soft and upright after the divert (< 3 m/s, < 5 deg)").c_str(), bTouch && TouchSpeed < 3.0 && TiltDeg(St) < 5.0);
		std::printf("    %s miss %.1f m, touchdown %.2f m/s, tilt %.1f deg\n", Name, Miss, TouchSpeed, TiltDeg(St));
	}

	/** Deorbit planning: the coarse prediction matches the flight, and a delayed burn lands where
	 *  ShiftTouchdown says (what the game uses to put the touchdown on land). */
	inline void DeorbitPlanning(Reporter& R)
	{
		const RocketSpec S = MakeKestrelSpec();
		const RocketWorld W = RocketWorld::Home();
		const RocketState Orbit = AscentToOrbit(S, W, {0.0, 1.0, 0.0}, 0, 160000.0).State;
		const LandingPrediction P = PredictLanding(S, Orbit, W.Model, W.Spin);
		auto FlyLand = [&](RocketState St)
		{
			RocketControls C;
			C.Guidance = RocketGuidance::Land;
			C.bEngineOn = true;
			const int Steps = static_cast<int>(4000.0 / Dt);
			for (int I = 0; I < Steps && St.Phase != RocketPhase::Destroyed && St.Gd.Phase != GuidancePhase::Touchdown; ++I)
			{
				Step(S, C, W.At(S, St), W.GroundQuery(), Dt, St);
			}
			return St;
		};
		const RocketState Now = FlyLand(Orbit);
		const double NowMiss = (Now.Position - P.Touchdown).Length();
		R.True("Rocket/Plan: coarse prediction lands within 5 km of the flight", P.bLanded && NowMiss < 5000.0);

		// Coast 600 s, then land: compare with the shifted prediction.
		RocketState Later = Orbit;
		RocketControls Coast;
		Coast.Guidance = RocketGuidance::Prograde;
		const double Delay = 600.0;
		for (int I = 0; I < static_cast<int>(Delay / Dt); ++I)
		{
			Step(S, Coast, W.At(S, Later), W.GroundQuery(), Dt, Later);
		}
		const RocketState Landed = FlyLand(Later);
		const DVec3 Vi = Orbit.Velocity + Cross(W.Spin, Orbit.Position);
		const DVec3 Normal = Cross(Orbit.Position, Vi).Normalized();
		const double N = Vi.Length() / Orbit.Position.Length();
		const DVec3 Shifted = ShiftTouchdown(P, Normal, N, W.Spin, Delay);
		const double LaterMiss = (Landed.Position - Shifted).Length();
		R.True("Rocket/Plan: a burn 600 s later lands within 25 km of the shifted prediction",
			Landed.Gd.Phase == GuidancePhase::Touchdown && LaterMiss < 25000.0);
		std::printf("    plan: now miss %.1f km, 600 s later miss %.1f km (downrange %.0f km, %.0f s)\n", NowMiss / 1000.0, LaterMiss / 1000.0,
			std::acos(Dot(Orbit.Position.Normalized(), P.Touchdown.Normalized())) * W.Model.Radius / 1000.0, P.Seconds);
	}

	// --- Staging and debris -------------------------------------------------------------------------

	inline void SeparationAndDebris(Reporter& R)
	{
		const RocketSpec S = MakeKestrelSpec();
		const RocketWorld W = RocketWorld::Home();
		// Momentum: a spinning, moving stack splits; the parts carry the whole momentum.
		RocketState St;
		ResetVehicle(S, St);
		St.Phase = RocketPhase::Flying;
		St.Position = {W.Model.Radius + 40000.0, 0.0, 0.0};
		St.Orientation = UprightOrientation(St.Position, {0.0, 0.0, 1.0});
		St.Velocity = {300.0, 900.0, 0.0};
		St.AngularVelocity = {0.0, 0.03, -0.01};
		St.Propellant[0] = 1200.0;
		const MassProperties Before = ComputeMass(S, St);
		const DVec3 Axis = St.Orientation.Rotate({1.0, 0.0, 0.0});
		const DVec3 OmegaF = St.Orientation.Rotate(St.AngularVelocity);
		const DVec3 P0 = (St.Velocity + Cross(OmegaF, Axis * Before.CmX)) * Before.Mass;
		const bool bSep = SeparateStage(S, St);
		const MassProperties After = ComputeMass(S, St);
		const DVec3 VcmUp = St.Velocity + Cross(OmegaF, Axis * After.CmX);
		const DVec3 P1 = VcmUp * After.Mass + St.LastDebris.Velocity * St.LastDebris.Mass;
		R.True("Rocket: separation drops the booster", bSep && St.FirstStage == 1 && St.Separations == 1);
		R.Near("Rocket: separation conserves momentum", (P1 - P0).Length() / P0.Length(), 1e-9);
		R.Near("Rocket: masses add up", std::fabs(After.Mass + St.LastDebris.Mass - Before.Mass), 1e-6);
		R.True("Rocket: the springs push the parts apart", Dot(VcmUp - St.LastDebris.Velocity, Axis) > 1.0);
		R.True("Rocket: the shuttle cannot drop itself", !SeparateStage(S, St));

		// The booster from a real ascent falls back and comes to rest on the ground (or breaks).
		MissionResult M;
		M.State = OnPad(S, W, {1.0, 0.0, 0.0});
		RocketControls C;
		C.Guidance = RocketGuidance::Ascent;
		C.bEngineOn = true;
		Fly(S, C, W, M.State, 400.0, [](const RocketState& X) { return X.Separations > 0; });
		DebrisState D = M.State.LastDebris;
		R.True("Rocket: ascent stages once, debris recorded", M.State.Separations == 1 && D.Stage == 0);
		RocketEnvironment E;
		E.FrameSpin = W.Spin;
		E.BodyRadius = W.Model.Radius;
		E.bAtmosphere = true;
		const int Steps = static_cast<int>(900.0 / Dt);
		for (int I = 0; I < Steps && !D.bLanded && !D.bDestroyed; ++I)
		{
			E.Gravity = W.Model.Gravity(D.Position);
			E.Density = W.Model.AirDensity(D.Position);
			E.Pressure = W.Model.Pressure(D.Position);
			E.Temperature = W.Model.Temperature(D.Position);
			StepDebris(S, E, W.GroundQuery(), Dt, D);
		}
		R.True("Rocket: the spent booster comes down", D.bLanded || D.bDestroyed);
		R.True("Rocket: debris ends on the ground", std::fabs(D.Position.Length() - W.Model.Radius) < 30.0);
	}

	// --- Failures -----------------------------------------------------------------------------------

	/** Engines off from 40 m: an impact. Standing tilted 35 deg: it falls over. */
	inline void HardLandingAndTipOver(Reporter& R)
	{
		const RocketSpec S = MakeKestrelSpec();
		const RocketWorld W = RocketWorld::Home();
		RocketControls C;
		C.Guidance = RocketGuidance::Off;
		C.bEngineOn = false;
		{
			RocketState St = OnPad(S, W, {1.0, 0.0, 0.0}, 1);
			St.Position += St.Position.Normalized() * 40.0;
			St.Phase = RocketPhase::Flying;
			Fly(S, C, W, St, 10.0, [](const RocketState&) { return false; });
			R.True("Rocket: a 28 m/s drop is an impact", St.Phase == RocketPhase::Destroyed && St.Failure == RocketFailure::Impact);
		}
		{
			RocketState St = OnPad(S, W, {1.0, 0.0, 0.0}, 1);
			const DVec3 Up = St.Position.Normalized();
			const DQuat Tilt = DQuat::FromAxisAngle(DVec3{0.0, 0.0, 1.0}, 35.0 * DegToRad);
			const DVec3 Base = St.Position;
			St.Orientation = (Tilt * St.Orientation).Normalized();
			St.Position = Base + Up * 0.5;
			St.Phase = RocketPhase::Flying;
			Fly(S, C, W, St, 30.0, [](const RocketState&) { return false; });
			// A 16 m ship falling over hits the ground with its top at ~10 m/s: wrecked either way.
			R.True("Rocket: tilted 35 deg on its legs, it falls over and is wrecked", St.Phase == RocketPhase::Destroyed
				&& (St.Failure == RocketFailure::TippedOver || St.Failure == RocketFailure::Impact) && TiltDeg(St) > 60.0);
		}
	}

	/** The Moon with the whole stack: the booster reaches orbit without running dry, so LAND must drop it
	 *  before the deorbit burn and land the shuttle on its legs (Kanpeki round 7 flew the stack down and
	 *  hit the ground). The landing site arrives 0.7 s late, 40 m to the side, as the game's worker search can. */
	inline void MoonStackLanding(Reporter& R)
	{
		const RocketSpec S = MakeKestrelSpec();
		const RocketWorld W = RocketWorld::Moon();
		const MissionResult M = AscentToOrbit(S, W, {0.0, 1.0, 0.0}, 0, 30000.0);
		R.True("Rocket/MoonStack: the full stack reaches orbit with the booster still attached", M.bOrbit && M.State.FirstStage == 0);
		RocketState St = M.State;
		RocketControls C;
		C.Guidance = RocketGuidance::Land;
		C.bEngineOn = true;
		bool bPicked = false, bDroppedHigh = false;
		double PickTime = -1.0, Time = 0.0, TouchSpeed = 0.0;
		DVec3 Target;
		bool bTouch = false;
		const int Steps = static_cast<int>(3000.0 / Dt);
		for (int I = 0; I < Steps && St.Phase != RocketPhase::Destroyed && St.Gd.Phase != GuidancePhase::Touchdown; ++I)
		{
			RocketEnvironment E = W.At(S, St);
			const DVec3 Up = St.Position.Normalized();
			const DVec3 Vh = St.Velocity - Up * Dot(St.Velocity, Up);
			if (!bDroppedHigh && St.FirstStage == 1)
			{
				bDroppedHigh = E.GroundDistance > 10000.0;
			}
			if (!bPicked && St.Gd.Phase == GuidancePhase::LandingBurn && E.GroundDistance < 1500.0 && Vh.Length() < 60.0)
			{
				bPicked = true;
				PickTime = Time;
				const double Tgo = E.GroundDistance / std::fmax(5.0, -Dot(St.Velocity, Up));
				const DVec3 Predicted = St.Position + Vh * (0.5 * Tgo);
				const DVec3 Side = Cross(Up, DVec3{0.0, 0.0, 1.0}).Normalized();
				Target = (Predicted.Normalized() * W.Model.Radius + Side * 40.0).Normalized() * W.Model.Radius;
			}
			E.bLandTarget = bPicked && Time - PickTime > 0.7;
			E.LandTarget = Target;
			Step(S, C, E, W.GroundQuery(), Dt, St);
			Time += Dt;
			if (!bTouch && St.LegsOnGround > 0)
			{
				bTouch = true;
				TouchSpeed = St.Velocity.Length();
			}
		}
		const DVec3 Up = St.Position.Normalized();
		const DVec3 Off = Target - St.Position;
		const double Miss = (Off - Up * Dot(Off, Up)).Length();
		R.True("Rocket/MoonStack: LAND drops the booster in orbit first", bDroppedHigh && St.FirstStage == 1 && St.Separations >= 1);
		R.True("Rocket/MoonStack: the shuttle lands intact on its legs, softly and upright", St.Gd.Phase == GuidancePhase::Touchdown
			&& St.Failure == RocketFailure::None && bTouch && TouchSpeed < 3.0 && TiltDeg(St) < 5.0);
		R.True("Rocket/MoonStack: on the late site (within 6 m)", Miss < 6.0);
		std::printf("    moon stack: miss %.1f m, touchdown %.2f m/s, tilt %.1f deg\n", Miss, TouchSpeed, TiltDeg(St));
	}

	/** A tilted plane through Origin (normal N), with an optional step: points with Dot(p - Origin, StepDir) > 0
	 *  sit StepHeight higher (streamed terrain swapping a finer mesh in under half the pads). */
	struct SlopeGround final : AV::Flight::IGroundQuery
	{
		DVec3 Origin, N, StepDir;
		double StepHeight = 0.0;
		bool Raycast(const DVec3& Start, const DVec3& D, double Length, AV::Flight::GroundHit& Out) const override
		{
			const DVec3 Q = Origin + N * (Dot(Start - Origin, StepDir) > 0.0 ? StepHeight : 0.0);
			const double S0 = Dot(Start - Q, N);
			if (S0 <= 0.0)
			{
				Out.Distance = 0.0;
				Out.Normal = N;
				return true;
			}
			const double Dn = Dot(D, N);
			if (Dn >= 0.0)
			{
				return false;
			}
			const double T = -S0 / Dn;
			if (T > Length)
			{
				return false;
			}
			Out.Distance = T;
			Out.Normal = N;
			return true;
		}
	};

	/** Standing on slopes. A full landing comes down upright on ground tilted Slope deg (the uphill pads touch
	 *  first and the ship pivots onto the rest), then rests 60 s; with Step, half the pads' ground jumps by
	 *  that much 8 s after touchdown. The first legs fell over on 3.4 deg (Kanpeki round 7). */
	inline void LegsOnSlopes(Reporter& R)
	{
		const RocketSpec S = MakeKestrelSpec();
		const RocketWorld W = RocketWorld::Home();
		const MissionResult M = AscentToOrbit(S, W, {0.0, 1.0, 0.0}, 0, 160000.0);
		RocketControls C;
		C.Guidance = RocketGuidance::Land;
		C.bEngineOn = true;
		// Where it comes down on the bare sphere: the slopes are laid through that point.
		RocketState Probe = M.State;
		Fly(S, C, W, Probe, 3000.0, [](const RocketState& X) { return X.Gd.Phase == GuidancePhase::Touchdown; });
		const DVec3 Site = Probe.Position.Normalized() * W.Model.Radius;
		const DVec3 Up = Site.Normalized();
		const DVec3 Axis = Cross(Up, DVec3{0.0, 0.0, 1.0}).Normalized();

		struct FCase { double Slope; double Step; const char* Name; };
		const FCase Cases[] = {{0.0, 0.0, "flat"}, {3.4, 0.0, "3.4 deg (where round 7 fell)"}, {4.0, 0.0, "4 deg (the site limit)"},
			{6.0, 0.0, "6 deg"}, {3.4, 0.3, "3.4 deg, ground jumps 0.3 m under half the pads"}, {3.4, -0.3, "3.4 deg, ground drops 0.3 m under half the pads"}};
		for (const FCase& K : Cases)
		{
			SlopeGround G;
			G.Origin = Site;
			G.N = DQuat::FromAxisAngle(Axis, K.Slope * DegToRad).Rotate(Up);
			G.StepDir = Cross(Axis, Up).Normalized();
			RocketState St = M.State;
			double SinceTouch = -1.0;
			double MaxTilt = 0.0, TouchSpeed = 0.0;
			bool bStill = false;
			const int Steps = static_cast<int>(3100.0 / Dt);
			for (int I = 0; I < Steps && St.Phase != RocketPhase::Destroyed; ++I)
			{
				const RocketEnvironment E = W.At(S, St);
				const bool bNear = (St.Position - Site).Length() < 3000.0;
				Step(S, C, E, bNear ? static_cast<const AV::Flight::IGroundQuery*>(&G) : W.GroundQuery(), Dt, St);
				if (SinceTouch < 0.0 && St.Gd.Phase == GuidancePhase::Touchdown)
				{
					SinceTouch = 0.0;
					TouchSpeed = St.Velocity.Length();
				}
				else if (SinceTouch >= 0.0)
				{
					SinceTouch += Dt;
					MaxTilt = std::fmax(MaxTilt, TiltDeg(St));
					if (SinceTouch > 8.0)
					{
						G.StepHeight = K.Step;
					}
					if (SinceTouch > 62.0)
					{
						bStill = IsAtRest(St, 0.02, 0.002);
						break;
					}
				}
			}
			const std::string N = std::string("Rocket/Legs ") + K.Name + ": ";
			R.True((N + "stands for 60 s after touchdown").c_str(), SinceTouch > 62.0 && St.Phase != RocketPhase::Destroyed && St.Failure == RocketFailure::None);
			// The swing onto the downhill pads leans it a few degrees past the slope; it must stay well short
			// of the ~17 deg at which the centre of mass passes over the pads' edge.
			R.True((N + "never leans past 14 deg, and ends still").c_str(), MaxTilt < 14.0 && bStill);
			std::printf("    legs %s: touchdown %.2f m/s, max tilt %.1f deg, end tilt %.1f deg\n", K.Name, TouchSpeed, MaxTilt, TiltDeg(St));
		}
	}

	/** The full stack turned 25 deg off the flow at 9 km and Mach 1.3: a structural breakup. */
	inline void QAlphaBreakup(Reporter& R)
	{
		const RocketSpec S = MakeKestrelSpec();
		const RocketWorld W = RocketWorld::Home();
		RocketState St;
		ResetVehicle(S, St);
		St.Propellant[0] = 8000.0;
		St.Phase = RocketPhase::Flying;
		St.Position = {W.Model.Radius + 9000.0, 0.0, 0.0};
		const DVec3 Up = St.Position.Normalized();
		const DVec3 Flow = (Up * std::cos(20.0 * DegToRad) + DVec3{0.0, 1.0, 0.0} * std::sin(20.0 * DegToRad)).Normalized();
		St.Velocity = Flow * 400.0;
		const DVec3 Nose = (Up * std::cos(45.0 * DegToRad) + DVec3{0.0, 1.0, 0.0} * std::sin(45.0 * DegToRad)).Normalized();
		St.Orientation = LookOrientation(Nose, {0.0, 0.0, 1.0});
		RocketControls C;
		C.Guidance = RocketGuidance::Hold;
		C.bEngineOn = true;
		C.Throttle = 1.0;
		Fly(S, C, W, St, 6.0, [](const RocketState&) { return false; });
		R.True("Rocket: qα far past the limit breaks the stack up", St.Phase == RocketPhase::Destroyed && St.Failure == RocketFailure::Breakup);
	}

	/** A hyperbolic (5 km/s) return, 15 deg down from 70 km, attitude held: belly first the tiles
	 *  take ~950 K; dorsal first the bare steel goes past its limit and is damaged. */
	inline void FastEntryHeating(Reporter& R)
	{
		const RocketSpec S = MakeKestrelSpec();
		const RocketWorld W = RocketWorld::Home();
		double BellyIntegrity = 0.0;
		for (int Pass = 0; Pass < 2; ++Pass)
		{
			const bool bBelly = Pass == 0;
			RocketState St;
			ResetVehicle(S, St);
			St.FirstStage = 1;
			St.Propellant[0] = 0.0;
			St.Propellant[1] = 1500.0;
			St.Phase = RocketPhase::Flying;
			St.Position = {W.Model.Radius + 70000.0, 0.0, 0.0};
			const DVec3 Up = St.Position.Normalized();
			const DVec3 Along{0.0, 1.0, 0.0};
			const DVec3 Inertial = (Along * std::cos(15.0 * DegToRad) - Up * std::sin(15.0 * DegToRad)) * 5000.0;
			St.Velocity = Inertial - Cross(W.Spin, St.Position);
			// Flow angle 70 deg either way: belly (-Z) into the flow, or dorsal (+Z) into it.
			const DVec3 Vh = St.Velocity.Normalized();
			const DVec3 N = (Up - Vh * Dot(Up, Vh)).Normalized();
			const double A = 70.0 * DegToRad;
			const DVec3 Fwd = Vh * std::cos(A) + N * std::sin(A);
			const DVec3 Dorsal = Vh * -std::sin(A) + N * std::cos(A);
			St.Orientation = LookOrientation(Fwd, bBelly ? Dorsal : Dorsal * -1.0);
			RocketControls C;
			C.Guidance = RocketGuidance::Hold;
			C.bEngineOn = false;
			Fly(S, C, W, St, 240.0, [](const RocketState&) { return false; });
			if (bBelly)
			{
				// The ~9 g peak deceleration (limit 8 g) costs a little integrity; the heat costs none.
				BellyIntegrity = St.Integrity;
				R.True("Rocket/Heat: belly-first 5 km/s entry survives", St.Failure == RocketFailure::None && St.Integrity > 0.85);
				R.True("Rocket/Heat: the tiled belly takes the heat (> 900 K), the dorsal steel stays cool",
					St.Belly.Peak > 900.0 && St.Belly.Peak < S.Thermal.BellyLimit && St.Dorsal.Peak < 400.0);
			}
			else
			{
				R.True("Rocket/Heat: dorsal-first 5 km/s entry takes the steel past its limit",
					St.Dorsal.Peak > S.Thermal.DorsalLimit && St.Integrity < BellyIntegrity - 0.1);
			}
		}
	}

	/** Two identical runs are bit-identical (replays, network, tests). */
	inline void Deterministic(Reporter& R)
	{
		const RocketSpec S = MakeKestrelSpec();
		const RocketWorld W = RocketWorld::Home();
		RocketState A = OnPad(S, W, {1.0, 0.0, 0.0});
		RocketState B = A;
		RocketControls C;
		C.Guidance = RocketGuidance::Ascent;
		C.bEngineOn = true;
		Fly(S, C, W, A, 200.0, [](const RocketState&) { return false; });
		Fly(S, C, W, B, 200.0, [](const RocketState&) { return false; });
		R.True("Rocket: deterministic", A.Position.X == B.Position.X && A.Position.Y == B.Position.Y && A.Position.Z == B.Position.Z
			&& A.Orientation.W == B.Orientation.W && A.Propellant[1] == B.Propellant[1] && A.Separations == B.Separations);
	}

	inline void RunAll(Reporter& R)
	{
		RocketEquation(R);
		MassAndCentreOfMass(R);
		PadClamps(R);
		ControlSigns(R);
		HomeAscent(R);
		OrbitCoast(R);
		HomeReturnAndLanding(R);
		MoonAscentAndLanding(R);
		LandOnTarget(R, RocketWorld::Home(), "Divert", 160000.0, 0);
		LandOnTarget(R, RocketWorld::Moon(), "MoonDivert", 30000.0, 1);
		LandOnTarget(R, RocketWorld::Home(), "FarDivert", 160000.0, 0, 65.0); // a late, low burn still reaches 65 m
		DeorbitPlanning(R);
		SeparationAndDebris(R);
		HardLandingAndTipOver(R);
		ManualLiftOff(R);
		LegsOnSlopes(R);
		MoonStackLanding(R);
		QAlphaBreakup(R);
		FastEntryHeating(R);
		Deterministic(R);
	}
} // namespace AV::Tests::Rocket
