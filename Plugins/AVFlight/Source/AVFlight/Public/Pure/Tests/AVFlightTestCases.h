// Copyright AetherVoxel. All rights reserved.
//
// AVFlightTestCases.h — WS5 flight model test cases.
//
// Written once, run by two harnesses (same pattern as AVCore and AVPlayer):
//   * Plugins/AVFlight/Tests/FlightMathTests (plain C++, CI, no Unreal)
//   * AetherVoxel.Flight.Math automation test inside the editor
// Every scenario flies on the real WS0 home planet (500 km sphere, stub environment model),
// with a tiny autopilot standing in for the pilot.

#pragma once

#include "Pure/AVCheckPilot.h"
#include "Pure/AVFlightModel.h"
#include "Pure/AVFlightSpawnPlanner.h"
#include "Pure/AVEnvironmentModel.h"
#include "Pure/AVFrames.h"
#include "Pure/Tests/AVCoreTestCases.h" // AV::Tests::Reporter

#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

namespace AV::Tests::Flight
{
	using namespace AV::Flight;

	constexpr double Dt = 1.0 / 120.0;

	/** One body: environment model + its analytic ground. */
	struct World
	{
		BodyEnvironmentModel Model;
		SphereGround Ground{500000.0};
		DVec3 Spin; // frame-local, rad/s
		double EastWind = 0.0; // m/s of air moving east (a crosswind for the north-facing tests)

		World() = default;
		explicit World(const BodyEnvironmentModel& M) : Model(M), Ground(M.Radius) {}

		Environment At(const DVec3& P) const
		{
			Environment E;
			E.Gravity = Model.Gravity(P);
			E.Density = Model.AirDensity(P);
			E.Temperature = Model.Temperature(P);
			E.FrameSpin = Spin;
			if (EastWind != 0.0)
			{
				E.Wind = AV::Geo::BasisAt(P).East * EastWind;
			}
			return E;
		}
		double Agl(const DVec3& P) const { return P.Length() - Model.Radius; }
	};

	/** On the equator facing north (away from the pole singularities), resting on its gear. */
	inline State MakeOnGround(const AircraftSpec& S, const World& W)
	{
		State St;
		St.Fuel = S.FuelCapacity;
		const double H = RestingHeight(S, W.Model.SurfaceGravity);
		St.Position = {W.Model.Radius + H + 0.01, 0.0, 0.0};
		St.Orientation = LevelOrientation(St.Position, {0.0, 0.0, -1.0}); // north (AV::Geo: the -Z pole)
		St.Phase = FlightPhase::Grounded;
		return St;
	}

	inline State MakeInFlight(const AircraftSpec& S, const World& W, double Agl, double Speed)
	{
		State St = MakeOnGround(S, W);
		St.Position = {W.Model.Radius + Agl, 0.0, 0.0};
		St.Orientation = LevelOrientation(St.Position, {0.0, 0.0, -1.0}); // north (AV::Geo: the -Z pole)
		St.Velocity = St.Orientation.Rotate({Speed, 0.0, 0.0});
		St.GearExtension = 0.0;
		St.EngineSpool = 0.6;
		St.Phase = FlightPhase::Airborne;
		return St;
	}

	inline void Run(const AircraftSpec& S, const World& W, const Controls& C, State& St, double Seconds)
	{
		const int N = static_cast<int>(Seconds / Dt + 0.5);
		for (int I = 0; I < N; ++I)
		{
			Step(S, C, W.At(St.Position), &W.Ground, Dt, St);
		}
	}

	inline double VerticalSpeed(const State& St) { return Dot(St.Velocity, St.Position.Normalized()); }

	// --- Aerodynamics ---------------------------------------------------------------------------

	inline void LiftCurve(Reporter& R)
	{
		const AircraftSpec S = MakeLightSportSpec();
		R.Near("Lift: CL is zero at the zero-lift angle", std::fabs(LiftCoefficient(S, S.Aero.Alpha0, 0.0)), 1e-3);
		const double Slope = (LiftCoefficient(S, 4.0 * DegToRad, 0.0) - LiftCoefficient(S, 2.0 * DegToRad, 0.0)) / (2.0 * DegToRad);
		R.Near("Lift: attached-flow slope equals CLalpha", std::fabs(Slope - S.Aero.CLalpha), 0.05);
		double Peak = 0.0, PeakAlpha = 0.0;
		for (double A = 0.0; A < 40.0; A += 0.1)
		{
			const double CL = LiftCoefficient(S, A * DegToRad, 0.0);
			if (CL > Peak) { Peak = CL; PeakAlpha = A; }
		}
		R.True("Lift: CL peaks within 2 deg of the stall angle", std::fabs(PeakAlpha - S.Aero.AlphaStall * RadToDeg) < 2.0);
		R.True("Lift: CL drops past the stall (25 deg below 80 % of peak)", LiftCoefficient(S, 25.0 * DegToRad, 0.0) < 0.8 * Peak);
		R.True("Lift: flaps add lift", LiftCoefficient(S, 5.0 * DegToRad, 1.0) > LiftCoefficient(S, 5.0 * DegToRad, 0.0) + 0.5);
		R.True("Drag: gear and flaps add drag",
			DragCoefficient(S, 0.05, 1.0, 1.0, 0.1) > DragCoefficient(S, 0.05, 0.0, 0.0, 0.1) + 0.04);
		R.True("Drag: wave drag above the critical Mach",
			DragCoefficient(S, 0.0, 0.0, 0.0, 0.95) > DragCoefficient(S, 0.0, 0.0, 0.0, 0.5) + 0.0005);
	}

	inline void StallSpeedRisesWithAltitude(Reporter& R)
	{
		const AircraftSpec S = MakeLightSportSpec();
		const BodyEnvironmentModel M;
		const double Mass = S.EmptyMass + S.FuelCapacity;
		auto Vs = [&](double Alt) { const DVec3 P{0, 0, M.Radius + Alt}; return StallSpeed(S, Mass, M.Gravity(P).Length(), M.AirDensity(P), 0); };
		const double V0 = Vs(0.0), V5 = Vs(5000.0), V10 = Vs(10000.0);
		R.True("Stall: clean sea-level stall speed is light-aircraft-like (24..32 m/s)", V0 > 24.0 && V0 < 32.0);
		R.True("Stall: stall speed rises monotonically with altitude", V5 > V0 && V10 > V5);
		// V_s ∝ sqrt(1/ρ) and ρ = ρ0 e^{-h/H}; gravity falls slightly with altitude too (inverse square).
		const double Expected = std::sqrt(std::exp(10000.0 / M.ScaleHeight)) * M.Radius / (M.Radius + 10000.0);
		R.Near("Stall: Vs(10 km)/Vs(0) = sqrt(rho0/rho) * R/(R+h)", std::fabs(V10 / V0 - Expected), 1e-9);
		R.True("Stall: full flaps lower the stall speed", StallSpeed(S, Mass, 9.81, 1.225, 2) < V0 - 2.0);

		// The same aircraft really does stall faster at altitude: a slow level entry with stick
		// held back in Direct law stalls at a higher true airspeed at 8 km than at 1 km.
		World W;
		auto StallTas = [&](double Alt)
		{
			State St = MakeInFlight(S, W, Alt, Vs(Alt) * 1.4);
			Controls C; C.Assist = AssistMode::Direct; C.Throttle = 0.0; C.bGearDown = false;
			for (int I = 0; I < 120 * 40; ++I)
			{
				// Idle power, hold altitude with the stick: speed bleeds off until the wing lets go.
				C.Pitch = Clamp(-0.25 * VerticalSpeed(St) - 1.5 * RatesFromOmega(St.AngularVelocity).Y, -1.0, 1.0);
				Step(S, C, W.At(St.Position), &W.Ground, Dt, St);
				if (St.Air.bStalled) { return St.Air.TrueAirspeed; }
			}
			return 0.0;
		};
		const double Low = StallTas(1000.0), High = StallTas(8000.0);
		R.True("Stall: a slowing entry reaches the stall at 1 km", Low > 0.0);
		R.True("Stall: and at 8 km at a higher true airspeed", High > Low * 1.25);
	}

	inline void AirlessBodyHasNoLiftButRcsWorks(Reporter& R)
	{
		AircraftSpec S = MakeLightSportSpec();
		BodyEnvironmentModel Moon;
		Moon.Radius = 150000.0;
		Moon.SurfaceGravity = 1.62;
		Moon.SeaLevelDensity = 0.0;
		World W(Moon);
		State St = MakeInFlight(S, W, 2000.0, 60.0);
		Controls C; C.Throttle = 1.0; C.Roll = 1.0; C.Assist = AssistMode::Direct; C.bGearDown = false;
		StepDiagnostics D;
		Step(S, C, W.At(St.Position), &W.Ground, Dt, St, &D);
		R.Near("Airless: no aerodynamic force in vacuum", D.AeroForceBody.Length(), 1e-12);
		R.Near("Airless: no air-breathing thrust in vacuum", St.Air.Thrust, 1e-12);
		R.True("Airless: RCS has full authority", St.Air.RcsAuthority > 0.999);
		R.True("Airless: RCS rolls the ship right on right stick", RatesFromOmega(St.AngularVelocity).X > 0.0);
		R.True("Airless: stall speed is infinite", St.Air.StallSpeed > 1e20);
	}

	// --- Rigid body and frames ------------------------------------------------------------------

	/** No forces at all: the rotating-frame integration must reproduce an inertial straight line. */
	inline void RotatingFrameMatchesInertial(Reporter& R)
	{
		AircraftSpec S = MakeLightSportSpec();
		BodyEnvironmentModel Vacuum;
		Vacuum.SeaLevelDensity = 0.0;
		Vacuum.SurfaceGravity = 0.0;
		World W(Vacuum);
		BodySpin Spin;
		Spin.RotationPeriod = 43200.0; // 12 h day
		W.Spin = Spin.AngularVelocity(); // axial tilt identity: frame-local axes == parent at t = 0

		State St = MakeInFlight(S, W, 3000.0, 0.0);
		St.Velocity = {0.0, 80.0, 60.0}; // m/s relative to the rotating surface
		const double T = 600.0;

		// Truth: inertial frame where the body frame coincides at t = 0.
		const FrameState F0{{}, {}, Spin.OrientationAt(0.0), Spin.AngularVelocity()};
		const KinematicState Inertial0 = F0.ToParent({St.Position, St.Velocity});
		const DVec3 InertialT = Inertial0.Position + Inertial0.Velocity * T;
		const FrameState FT{{}, {}, Spin.OrientationAt(T), Spin.AngularVelocity()};
		const KinematicState Expected = FT.FromParent({InertialT, Inertial0.Velocity});

		Controls C; C.Assist = AssistMode::Direct; C.bEngineOn = false;
		const int N = static_cast<int>(T / Dt + 0.5);
		for (int I = 0; I < N; ++I)
		{
			Step(S, C, W.At(St.Position), nullptr, Dt, St);
		}
		const double Drift = (Expected.Position - St.Position).Length();
		const double Coriolis = 2.0 * W.Spin.Length() * 100.0 * T * T * 0.5; // scale of the effect
		R.True("Frames: Coriolis deflection over 10 min is large (> 4 km) so the check means something", Coriolis > 4000.0);
		R.Near("Frames: rotating-frame flight matches the inertial straight line (m)", Drift, 2.0);
		R.Near("Frames: and its velocity (m/s)", (Expected.Velocity - St.Velocity).Length(), 0.01);
	}

	inline void TorqueFreeRotation(Reporter& R)
	{
		AircraftSpec S = MakeLightSportSpec();
		BodyEnvironmentModel Vacuum;
		Vacuum.SeaLevelDensity = 0.0;
		Vacuum.SurfaceGravity = 0.0;
		World W(Vacuum);
		State St = MakeInFlight(S, W, 5000.0, 0.0);
		St.AngularVelocity = {0.4, 0.05, 0.02}; // near the intermediate... no: major/minor axes are stable
		auto Energy = [&S](const State& X)
		{
			const DVec3& Wv = X.AngularVelocity;
			return 0.5 * (S.Inertia.X * Wv.X * Wv.X + S.Inertia.Y * Wv.Y * Wv.Y + S.Inertia.Z * Wv.Z * Wv.Z);
		};
		auto Momentum = [&S](const State& X)
		{
			const DVec3& Wv = X.AngularVelocity;
			return X.Orientation.Rotate({S.Inertia.X * Wv.X, S.Inertia.Y * Wv.Y, S.Inertia.Z * Wv.Z});
		};
		const double E0 = Energy(St);
		const DVec3 L0 = Momentum(St);
		Controls C; C.Assist = AssistMode::Direct; C.bEngineOn = false;
		const int N = static_cast<int>(60.0 / Dt);
		for (int I = 0; I < N; ++I)
		{
			Step(S, C, W.At(St.Position), nullptr, Dt, St);
		}
		const DQuat& Q = St.Orientation;
		R.Near("Rigid body: quaternion stays unit length", std::fabs(std::sqrt(Q.W * Q.W + Q.X * Q.X + Q.Y * Q.Y + Q.Z * Q.Z) - 1.0), 1e-12);
		R.Near("Rigid body: torque-free spin keeps its energy (relative, 60 s)", std::fabs(Energy(St) - E0) / E0, 0.02);
		R.Near("Rigid body: and its angular momentum direction in frame axes (relative)", (Momentum(St) - L0).Length() / L0.Length(), 0.02);
	}

	inline void HorizonEverywhere(Reporter& R)
	{
		const double Rad = 500000.0;
		const DVec3 Places[] = {{0, 0, Rad}, {0, 0, -Rad}, {Rad, 0, 0}, {0, -Rad, 0}, {Rad * 0.6, Rad * 0.0, -Rad * 0.8}};
		double Worst = 0.0;
		for (const DVec3& P : Places)
		{
			const HorizonAttitude H = ComputeHorizon(P, LevelOrientation(P, {0.3, 0.7, 0.2}));
			Worst = std::fmax(Worst, std::fabs(H.Pitch) + std::fabs(H.Roll));
		}
		R.Near("Horizon: level orientation reads zero pitch and roll everywhere, poles included", Worst, 1e-12);

		const DVec3 Eq{Rad, 0.0, 0.0};
		// AV::Geo compass: north = the -Z pole, east = Cross(+Z, Up) = +longitude = the spin direction.
		R.Near("Horizon: facing the -Z pole reads heading 0 (north)", ComputeHorizon(Eq, LevelOrientation(Eq, {0, 0, -1})).Heading, 1e-12);
		const DVec3 EastDir = Cross(DVec3{0, 0, 1}, Eq.Normalized());
		const double East = ComputeHorizon(Eq, LevelOrientation(Eq, EastDir)).Heading;
		R.Near("Horizon: +longitude reads heading 90 (east)", std::fabs(East - 0.5 * Pi), 1e-12);
		const double South = ComputeHorizon(Eq, LevelOrientation(Eq, {0, 0, 1})).Heading;
		R.Near("Horizon: facing the +Z pole reads heading 180 (south)", std::fabs(South - Pi), 1e-12);
		// Turning right (yaw from body +X towards body +Y, Unreal's right) must increase the heading.
		const DQuat Yawed = LevelOrientation(Eq, {0, 0, -1}) * DQuat::FromAxisAngle({0, 0, 1}, 0.3);
		R.Near("Horizon: a right turn of 0.3 rad from north reads heading +0.3", std::fabs(ComputeHorizon(Eq, Yawed).Heading - 0.3), 1e-9);

		// Nose straight down (wormhole arrival), canopy top towards north: heading 0 and roll 0,
		// and a hair of jitter either side must not flip the heading by 180 degrees.
		const DQuat NorthLevel = LevelOrientation(Eq, {0, 0, -1});
		double WorstDown = 0.0;
		for (double Jit : {0.0, 1e-9, -1e-9, 1e-6, -1e-6})
		{
			const DQuat Down = NorthLevel * DQuat::FromAxisAngle({0, 1, 0}, 0.5 * Pi + Jit) * DQuat::FromAxisAngle({0, 0, 1}, Jit);
			const HorizonAttitude H = ComputeHorizon(Eq, Down);
			const double Hd = H.Heading > Pi ? H.Heading - TwoPi : H.Heading;
			WorstDown = std::fmax(WorstDown, std::fabs(Hd) + std::fabs(H.Roll));
			R.Near("Horizon: nose straight down reads pitch -90 (deg)", std::fabs(H.Pitch * RadToDeg + 90.0), 0.01);
		}
		R.Near("Horizon: nose down, top north reads heading 0 and roll 0 despite jitter (rad)", WorstDown, 1e-5);
		const DQuat Up45 = LevelOrientation(Eq, EastDir) * DQuat::FromAxisAngle({0, 1, 0}, -0.5 * Pi);
		R.Near("Horizon: nose straight up after facing east reads heading 90 (deg)", std::fabs(ComputeHorizon(Eq, Up45).Heading * RadToDeg - 90.0), 1e-6);
	}

	// --- Controls and fly-by-wire ---------------------------------------------------------------

	inline void ControlSigns(Reporter& R)
	{
		const AircraftSpec S = MakeLightSportSpec();
		World W;
		auto After = [&](double P, double Ro, double Y)
		{
			State St = MakeInFlight(S, W, 1500.0, 60.0);
			Controls C; C.Assist = AssistMode::Direct; C.Throttle = 0.6; C.bGearDown = false;
			C.Pitch = P; C.Roll = Ro; C.Yaw = Y;
			Run(S, W, C, St, 0.6);
			return ComputeHorizon(St.Position, St.Orientation);
		};
		const HorizonAttitude Base = After(0, 0, 0);
		R.True("Controls: stick back raises the nose", After(1, 0, 0).Pitch > Base.Pitch + 2.0 * DegToRad);
		R.True("Controls: stick right rolls right (right wing down)", After(0, 1, 0).Roll > Base.Roll + 5.0 * DegToRad);
		double Dh = After(0, 0, 1).Heading - Base.Heading;
		if (Dh > Pi) { Dh -= TwoPi; } else if (Dh < -Pi) { Dh += TwoPi; }
		R.True("Controls: right pedal yaws the nose right", Dh > 0.5 * DegToRad);
	}

	inline void AssistHoldsAttitudeAndProtectsAoA(Reporter& R)
	{
		AircraftSpec Hold = MakeLightSportSpec();
		Hold.Fbw.bAutoLevel = false;
		World W;
		State St = MakeInFlight(Hold, W, 1500.0, 60.0);
		Controls C; C.Assist = AssistMode::Assist; C.Throttle = 0.7; C.bGearDown = false;

		// Bank-hold variant: roll to ~30 deg, release, and the bank stays.
		C.Roll = 0.4;
		for (int I = 0; I < 120 * 3 && ComputeHorizon(St.Position, St.Orientation).Roll < 30.0 * DegToRad; ++I)
		{
			Step(Hold, C, W.At(St.Position), &W.Ground, Dt, St);
		}
		C.Roll = 0.0;
		Run(Hold, W, C, St, 1.0);
		const double Bank0 = ComputeHorizon(St.Position, St.Orientation).Roll;
		Run(Hold, W, C, St, 10.0);
		const double Bank1 = ComputeHorizon(St.Position, St.Orientation).Roll;
		R.True("FBW: rolled to a real bank (> 25 deg)", Bank0 > 25.0 * DegToRad);
		R.Near("FBW (bank hold): stick released holds the bank for 10 s (deg)", std::fabs(Bank1 - Bank0) * RadToDeg, 4.0);
		R.Near("FBW: and coordinates the turn (sideslip, deg)", std::fabs(St.Air.Beta) * RadToDeg, 2.0);

		// Default Assist: released stick rolls the wings level, and the turn stays coordinated.
		const AircraftSpec S = MakeLightSportSpec();
		State L = MakeInFlight(S, W, 1500.0, 60.0);
		Controls CL = C;
		CL.Roll = 0.5;
		for (int I = 0; I < 120 * 3 && ComputeHorizon(L.Position, L.Orientation).Roll < 35.0 * DegToRad; ++I)
		{
			Step(S, CL, W.At(L.Position), &W.Ground, Dt, L);
		}
		CL.Roll = 0.0;
		Run(S, W, CL, L, 8.0);
		R.Near("FBW (auto-level): released stick levels the wings within 8 s (deg)", std::fabs(ComputeHorizon(L.Position, L.Orientation).Roll) * RadToDeg, 3.0);
		R.Near("FBW (auto-level): and keeps altitude while doing it (m/s vertical)", std::fabs(VerticalSpeed(L)), 3.0);

		// A disturbance (asymmetric gust: 0.3 rad/s roll kick) with hands off settles back level.
		L.AngularVelocity = L.AngularVelocity + OmegaFromRates({-0.3, 0.0, 0.0});
		Run(S, W, CL, L, 8.0);
		R.Near("FBW (auto-level): recovers from a roll upset hands-off (deg)", std::fabs(ComputeHorizon(L.Position, L.Orientation).Roll) * RadToDeg, 3.0);

		// Full back stick for 20 s: the AoA limiter keeps the wing flying.
		State S2 = MakeInFlight(S, W, 1500.0, 45.0);
		Controls C2; C2.Assist = AssistMode::Assist; C2.Throttle = 0.3; C2.Pitch = 1.0; C2.bGearDown = false;
		double MaxAlpha = 0.0;
		bool bStalled = false;
		for (int I = 0; I < 120 * 20; ++I)
		{
			Step(S, C2, W.At(S2.Position), &W.Ground, Dt, S2);
			MaxAlpha = std::fmax(MaxAlpha, S2.Air.Alpha);
			bStalled = bStalled || S2.Air.bStalled;
		}
		R.True("FBW: full back stick never stalls in Assist", !bStalled && MaxAlpha < S.Aero.AlphaStall);

		// The same in Direct law does stall: protection is the FBW's, not a property of the airframe.
		State S3 = MakeInFlight(S, W, 1500.0, 45.0);
		Controls C3 = C2; C3.Assist = AssistMode::Direct;
		bool bStalled3 = false;
		for (int I = 0; I < 120 * 20 && !bStalled3; ++I)
		{
			Step(S, C3, W.At(S3.Position), &W.Ground, Dt, S3);
			bStalled3 = S3.Air.bStalled;
		}
		R.True("FBW: full back stick in Direct law stalls the wing", bStalled3);
	}

	// --- Ground handling, takeoff, landing ------------------------------------------------------

	inline void SettlesOnGear(Reporter& R)
	{
		const AircraftSpec S = MakeLightSportSpec();
		World W;
		State St = MakeOnGround(S, W);
		St.Position = St.Position + St.Position.Normalized() * 0.3; // dropped from 30 cm
		Controls C; C.Throttle = 0.0; C.bParkingBrake = true;
		Run(S, W, C, St, 6.0);
		R.True("Ground: settles on three wheels", St.WheelsOnGround == 3 && !St.bHullContact);
		R.True("Ground: comes to rest (safe to park)", IsAtRest(St));
		const HorizonAttitude H = ComputeHorizon(St.Position, St.Orientation);
		R.Near("Ground: sits nearly level (deg)", std::fabs(H.Pitch) * RadToDeg + std::fabs(H.Roll) * RadToDeg, 3.0);
		double MaxComp = 0.0;
		for (int I = 0; I < S.NumContacts; ++I) { MaxComp = std::fmax(MaxComp, St.Contacts[I].Compression); }
		R.True("Ground: struts compress within their travel", MaxComp > 0.03 && MaxComp < 0.3);

		// Parked state freezes exactly.
		St.Phase = FlightPhase::Parked;
		const DVec3 P0 = St.Position;
		Run(S, W, C, St, 30.0);
		R.Near("Ground: a parked aircraft does not move at all (m)", (St.Position - P0).Length(), 0.0);
	}

	struct TakeoffResult
	{
		double RollDistance = 0.0;
		double Time = 0.0;
		double AglAfter60 = 0.0;
		bool bCrashed = false;
		bool bHull = false;
	};

	/** Full throttle, rotate at 1.15 Vs, climb at +8 deg, gear up at 50 m. */
	inline TakeoffResult FlyTakeoff(const AircraftSpec& S, const World& W, double Seconds = 60.0)
	{
		TakeoffResult Out;
		State St = MakeOnGround(S, W);
		const DVec3 Start = St.Position;
		Controls C; C.Throttle = 1.0; C.FlapStage = 1; C.Assist = AssistMode::Assist;
		bool bLifted = false;
		const int N = static_cast<int>(Seconds / Dt);
		for (int I = 0; I < N; ++I)
		{
			const double Agl = W.Agl(St.Position);
			const HorizonAttitude H = ComputeHorizon(St.Position, St.Orientation);
			C.Pitch = 0.0;
			if (St.HasWeightOnWheels())
			{
				C.Pitch = St.Air.TrueAirspeed > St.Air.StallSpeed * 1.1 ? 0.6 : 0.0;
			}
			else
			{
				C.Pitch = Clamp((8.0 * DegToRad - H.Pitch) * 3.0, -1.0, 1.0);
				if (Agl > 50.0) { C.bGearDown = false; C.FlapStage = 0; }
			}
			Step(S, C, W.At(St.Position), &W.Ground, Dt, St);
			Out.bHull = Out.bHull || St.bHullContact;
			if (!bLifted && St.WheelsOnGround == 0 && Agl > 3.0)
			{
				bLifted = true;
				Out.RollDistance = (St.Position - Start).Length();
				Out.Time = St.Time;
			}
		}
		Out.AglAfter60 = W.Agl(St.Position);
		Out.bCrashed = St.Phase == FlightPhase::Crashed;
		return Out;
	}

	inline void TakeoffOnHomePlanet(Reporter& R)
	{
		const AircraftSpec S = MakeLightSportSpec();
		World W;
		const TakeoffResult T = FlyTakeoff(S, W);
		R.True("Takeoff: leaves the ground", T.RollDistance > 0.0);
		R.True("Takeoff: ground roll 120..450 m", T.RollDistance > 120.0 && T.RollDistance < 450.0);
		R.True("Takeoff: climbs above 150 m AGL within 60 s", T.AglAfter60 > 150.0);
		R.True("Takeoff: no tail strike or crash", !T.bHull && !T.bCrashed);

		// "Every planet is its own world": thin air (0.6 kg/m³) needs a much longer roll.
		BodyEnvironmentModel Thin;
		Thin.SeaLevelDensity = 0.6;
		Thin.SurfaceGravity = 8.0;
		const TakeoffResult TT = FlyTakeoff(S, World(Thin));
		R.True("Takeoff: thin-air world still flies", TT.RollDistance > 0.0 && !TT.bCrashed);
		R.True("Takeoff: but needs a longer ground roll than home", TT.RollDistance > T.RollDistance * 1.3);
	}

	/** AV.Flight.FlightTest's pilot flies the whole check on its own, also across, against and with the wind. */
	inline void CheckPilotFlies(Reporter& R)
	{
		const AircraftSpec S = MakeLightSportSpec();
		struct Case { double Wind; bool bAlong; };
		for (const Case& T : {Case{0.0, false}, Case{4.0, false}, Case{5.0, true}, Case{-5.0, true}})
		{
			World W;
			W.EastWind = T.Wind;
			State St = MakeOnGround(S, W);
			const DVec3 East = AV::Geo::BasisAt(St.Position).East;
			if (T.bAlong) { St.Orientation = LevelOrientation(St.Position, East); }
			const double Tail = Dot(East, St.Orientation.Rotate({1.0, 0.0, 0.0})) * T.Wind;
			Controls C;
			CheckPilot P;
			P.Begin(St);
			const double Rest = RestingHeight(S, 9.81);
			double RunOut = 0.0, LiftOff = 0.0;
			int Held = 0;
			for (int I = 0; I < static_cast<int>(200.0 / Dt) && P.Phase != CheckPhase::Done; ++I)
			{
				P.Update(St, W.Agl(St.Position), Rest, Dt, C);
				if (P.Phase == CheckPhase::Place)
				{
					P.Placement(St, St.Position, St.Velocity, St.Orientation, Tail);
					St.AngularVelocity = {};
					if (++Held > 200) { P.Placed(); } // the game holds it until the terrain has streamed in
				}
				Step(S, C, W.At(St.Position), &W.Ground, Dt, St);
				if (P.Phase == CheckPhase::Roll && St.HasWeightOnWheels()) { LiftOff = (St.Position - P.StartPosition).Length(); }
				RunOut = (St.Position - P.StartPosition).Length();
			}
			std::printf("  check pilot, wind %.0f m/s (tail %.0f): %.0f s, top %.0f m, bank right %.0f left %.0f deg, touchdown %.2f m/s, lifts off at %.0f m, stops at %.0f m\n",
				T.Wind, Tail, P.Total, P.TopHeight, P.MaxBankRight * RadToDeg, P.MaxBankLeft * RadToDeg, P.TouchdownSink, LiftOff, RunOut);
			R.True("CheckPilot: takes off, retracts, banks both ways and lands", P.Passed(St));
			R.True("CheckPilot: touches down softly and stops within the take-off run", P.TouchdownSink < 1.5 && RunOut < CheckPilot::StripLength(208.0, StallSpeed(S, S.EmptyMass + S.FuelCapacity, 9.81, 1.225, 1), Tail));
			R.True("CheckPilot: lifts off within the strip it asks for", LiftOff < CheckPilot::StripLength(208.0, StallSpeed(S, S.EmptyMass + S.FuelCapacity, 9.81, 1.225, 1), Tail) / 1.1);
			R.True("CheckPilot: stays low and level enough", P.TopHeight < 200.0 && P.MaxBankRight < 1.1 && P.MaxBankLeft < 1.1);
		}
	}

	/**
	 * Kanpeki playtest: a full-throttle Assist roll in a 5 m/s crosswind weathervaned 18 deg off the
	 * cleared strip into a tree. The ground heading hold keeps it on the line it started on, both
	 * ways round and in a strong 8 m/s wind; the pedals still steer.
	 */
	inline void CrosswindTakeoffHoldsLine(Reporter& R)
	{
		const AircraftSpec S = MakeLightSportSpec();
		for (const double Wind : {5.0, -5.0, 8.0})
		{
			World W;
			W.EastWind = Wind;
			State St = MakeOnGround(S, W);
			const DVec3 Start = St.Position;
			const DVec3 East0 = AV::Geo::BasisAt(Start).East;
			Controls C; C.Throttle = 1.0; C.FlapStage = 1; C.Assist = AssistMode::Assist;
			double MaxLateral = 0.0, MaxHeadingErr = 0.0;
			bool bLifted = false;
			for (int I = 0; I < static_cast<int>(40.0 / Dt) && !bLifted; ++I)
			{
				C.Pitch = St.Air.TrueAirspeed > St.Air.StallSpeed * 1.1 ? 0.6 : 0.0;
				Step(S, C, W.At(St.Position), &W.Ground, Dt, St);
				if (St.HasWeightOnWheels()) // once flying it crabs into the wind, as it should
				{
					const HorizonAttitude H = ComputeHorizon(St.Position, St.Orientation);
					const double HdgErr = std::fabs(H.Heading > Pi ? H.Heading - TwoPi : H.Heading);
					MaxHeadingErr = std::fmax(MaxHeadingErr, HdgErr);
					MaxLateral = std::fmax(MaxLateral, std::fabs(Dot(St.Position - Start, East0)));
				}
				bLifted = W.Agl(St.Position) > 15.0;
			}
			char Name[160];
			std::snprintf(Name, sizeof(Name), "Crosswind %+.0f m/s: lifts off without crashing", Wind);
			R.True(Name, bLifted && St.Phase != FlightPhase::Crashed);
			// Static hold until breakaway, then the heading/track hold: it stays on its line.
			const double LateralLimit = std::fabs(Wind) > 6.0 ? 2.0 : 1.0;
			std::snprintf(Name, sizeof(Name), "Crosswind %+.0f m/s: stays within %.1f m of the line on the wheels (max %.1f m)", Wind, LateralLimit, MaxLateral);
			R.True(Name, MaxLateral < LateralLimit);
			std::snprintf(Name, sizeof(Name), "Crosswind %+.0f m/s: heading within 4 deg on the wheels (max %.1f)", Wind, MaxHeadingErr / DegToRad);
			R.True(Name, MaxHeadingErr < 4.0 * DegToRad);
		}

		// Standing in the wind it must not creep round (Kanpeki: 6 deg before take-off, into a tree).
		{
			World Wc;
			Wc.EastWind = 5.0;
			State Sc = MakeOnGround(S, Wc);
			Controls Cc; Cc.Assist = AssistMode::Assist;
			Run(S, Wc, Cc, Sc, 60.0);
			const double Hc = ComputeHorizon(Sc.Position, Sc.Orientation).Heading;
			R.Near("Ground: a standing aircraft in a 5 m/s crosswind holds its heading for 60 s (deg)",
				std::fabs(Hc > Pi ? Hc - TwoPi : Hc) / DegToRad, 0.1);
		}

		// The pedals still steer: right pedal at taxi speed turns the nose right.
		World W;
		State St = MakeOnGround(S, W);
		Controls C; C.Throttle = 0.35; C.Assist = AssistMode::Assist;
		Run(S, W, C, St, 6.0);
		C.Yaw = 1.0;
		Run(S, W, C, St, 3.0);
		const double Turned = ComputeHorizon(St.Position, St.Orientation).Heading;
		R.True("Ground hold: right pedal still turns the nose right at taxi", Turned > 10.0 * DegToRad && Turned < Pi);
		// ...but not violently (Kanpeki: 105 deg in 2 s). 3 s of full pedal stays under 3 x 25 deg + margin.
		char TurnName[120];
		std::snprintf(TurnName, sizeof(TurnName), "Taxi: 3 s of full pedal turns at most ~25 deg/s (turned %.0f deg)", Turned / DegToRad);
		R.True(TurnName, Turned < 85.0 * DegToRad);
		// Released, it holds the new heading instead of swinging back.
		C.Yaw = 0.0;
		Run(S, W, C, St, 1.0);
		const double Held0 = ComputeHorizon(St.Position, St.Orientation).Heading;
		Run(S, W, C, St, 6.0);
		const double Held1 = ComputeHorizon(St.Position, St.Orientation).Heading;
		R.Near("Ground hold: released pedal holds the new heading", std::fabs(Held1 - Held0), 3.0 * DegToRad);
	}

	struct RotationResult
	{
		double LiftoffSpeed = 0.0;
		double StallSpeed = 0.0;   // 1 g, at lift-off flaps
		double MaxGroundAlpha = 0.0;
		double MaxPitch = 0.0;
		double AglAfter = 0.0;
		bool bWarned = false;
		bool bHull = false;
		bool bCrashed = false;
	};

	/**
	 * A player's take-off in Assist: full throttle, and either full back stick from brake release
	 * or a 1.5 s yank at 100 km/h then hands off (Kanpeki round 2: lift-off near Vs, stall warning).
	 */
	inline RotationResult FlyPlayerTakeoff(int FlapStage, bool bHoldFromStart, double Seconds = 40.0)
	{
		const AircraftSpec S = MakeLightSportSpec();
		World W;
		State St = MakeOnGround(S, W);
		Controls C; C.Throttle = 1.0; C.FlapStage = FlapStage; C.Assist = AssistMode::Assist;
		RotationResult Out;
		double PullAt = -1.0;
		const int N = static_cast<int>(Seconds / Dt);
		for (int I = 0; I < N; ++I)
		{
			if (bHoldFromStart)
			{
				C.Pitch = 1.0;
			}
			else
			{
				if (PullAt < 0.0 && St.Air.TrueAirspeed > 100.0 / 3.6) { PullAt = St.Time; }
				C.Pitch = (PullAt >= 0.0 && St.Time - PullAt < 1.5) ? 1.0 : 0.0;
			}
			Step(S, C, W.At(St.Position), &W.Ground, Dt, St);
			Out.bHull = Out.bHull || St.bHullContact;
			Out.bWarned = Out.bWarned || StallWarning(S, St);
			Out.MaxPitch = std::fmax(Out.MaxPitch, ComputeHorizon(St.Position, St.Orientation).Pitch);
			if (St.HasWeightOnWheels() && St.Air.TrueAirspeed > 5.0)
			{
				Out.MaxGroundAlpha = std::fmax(Out.MaxGroundAlpha, St.Air.Alpha);
			}
			if (Out.LiftoffSpeed == 0.0 && St.AirborneTime > 0.5)
			{
				Out.LiftoffSpeed = St.Air.TrueAirspeed;
				Out.StallSpeed = St.Air.StallSpeed;
			}
		}
		Out.AglAfter = W.Agl(St.Position);
		Out.bCrashed = St.Phase == FlightPhase::Crashed;
		return Out;
	}

	inline void RotationProtection(Reporter& R)
	{
		const AircraftSpec S = MakeLightSportSpec();
		const double LiftoffAlpha = S.Aero.AlphaStall - S.Fbw.AlphaLimitMargin - S.Fbw.RotationAlphaMargin;
		for (int Flaps = 0; Flaps < 2; ++Flaps)
		{
			const char* Tag = Flaps == 0 ? "clean" : "flaps 1";
			const RotationResult Hold = FlyPlayerTakeoff(Flaps, true);
			char Name[160];
			std::snprintf(Name, sizeof(Name), "Rotation (%s, stick held back): flies off above 1.1 Vs", Tag);
			R.True(Name, Hold.LiftoffSpeed > 1.1 * Hold.StallSpeed);
			std::snprintf(Name, sizeof(Name), "Rotation (%s, stick held back): no tail strike, no stall warning", Tag);
			R.True(Name, !Hold.bHull && !Hold.bWarned && !Hold.bCrashed);
			std::snprintf(Name, sizeof(Name), "Rotation (%s, stick held back): wing AoA on the wheels stays at the lift-off angle", Tag);
			R.True(Name, Hold.MaxGroundAlpha < LiftoffAlpha + 1.0 * DegToRad);
			std::snprintf(Name, sizeof(Name), "Rotation (%s, stick held back): climbs out above 100 m AGL", Tag);
			R.True(Name, Hold.AglAfter > 100.0);

			const RotationResult Yank = FlyPlayerTakeoff(Flaps, false);
			std::snprintf(Name, sizeof(Name), "Rotation (%s, 1.5 s yank at 100 km/h): no tail strike, no stall warning", Tag);
			R.True(Name, !Yank.bHull && !Yank.bWarned && !Yank.bCrashed);
			std::snprintf(Name, sizeof(Name), "Rotation (%s, 1.5 s yank at 100 km/h): pitch never past the tail-strike limit", Tag);
			R.True(Name, Yank.MaxPitch < S.Fbw.RotationPitchLimit + 2.0 * DegToRad);
		}

		// The warning is an AoA vane: silent on the wheels, sounds near the stall angle in the air.
		State St = MakeOnGround(S, World());
		St.Air.TrueAirspeed = 25.0;
		St.Air.Qbar = 0.5 * 1.225 * 25.0 * 25.0;
		St.Air.Alpha = S.Aero.AlphaStall;
		R.True("Stall warning: inhibited on the wheels", !StallWarning(S, St));
		St.Phase = FlightPhase::Airborne;
		R.True("Stall warning: sounds 1 deg below the stall angle in flight", [&] { St.Air.Alpha = S.Aero.AlphaStall - 1.0 * DegToRad; return StallWarning(S, St); }());
		R.True("Stall warning: silent at 1.05 Vs with a healthy AoA", [&] { St.Air.Alpha = 8.0 * DegToRad; St.Air.StallSpeed = 24.0; return !StallWarning(S, St); }());
		R.True("Stall warning: silent in vacuum whatever the AoA (orbit)", [&] {
			St.Air.Alpha = 35.0 * DegToRad; St.Air.TrueAirspeed = 2200.0; St.Air.Density = 0.0; St.Air.Qbar = 0.0; return !StallWarning(S, St); }());
	}

	/** Sinusoidal bumps on the sphere along the direction of travel (north from the equator). */
	struct BumpyGround final : IGroundQuery
	{
		double Radius = 500000.0, Amplitude = 0.25, Wavelength = 15.0;

		double Phase(const DVec3& U) const { return 2.0 * Pi * std::atan2(U.Z, U.X) * Radius / Wavelength; }

		bool Raycast(const DVec3& Start, const DVec3& D, double Length, GroundHit& Out) const override
		{
			const DVec3 U = Start.Normalized();
			const SphereGround Local(Radius + Amplitude * std::sin(Phase(U)));
			if (!Local.Raycast(Start, D, Length, Out))
			{
				return false;
			}
			const double Slope = Amplitude * 2.0 * Pi / Wavelength * std::cos(Phase(U));
			const DVec3 North{-U.Z, 0.0, U.X};
			Out.Normal = (U - North * Slope).Normalized();
			return true;
		}
	};

	/** Seconds off the wheels during a full-throttle roll to Vs over 0.25 m bumps. */
	inline double BounceTime(double ReboundScale)
	{
		AircraftSpec S = MakeLightSportSpec();
		for (int I = 0; I < S.NumContacts; ++I)
		{
			S.Contacts[I].ReboundDampingScale = ReboundScale;
		}
		World W;
		BumpyGround G;
		G.Radius = W.Model.Radius;
		State St = MakeOnGround(S, W);
		St.Position = St.Position + St.Position.Normalized() * G.Amplitude;
		Controls C; C.Throttle = 1.0; C.FlapStage = 1; C.Assist = AssistMode::Assist;
		double Off = 0.0;
		while ((St.Time < 1.0 || St.Air.TrueAirspeed < St.Air.StallSpeed) && St.Time < 60.0)
		{
			Step(S, C, W.At(St.Position), &G, Dt, St);
			Off += St.WheelsOnGround == 0 ? Dt : 0.0;
		}
		return St.Phase == FlightPhase::Crashed ? 1e9 : Off;
	}

	inline void RoughFieldRoll(Reporter& R)
	{
		const double Symmetric = BounceTime(1.0);
		const double Oleo = BounceTime(MakeLightSportSpec().Contacts[0].ReboundDampingScale);
		R.True("Rough field: the roll over 0.25 m bumps does not crash", Oleo < 1e8 && Symmetric < 1e8);
		R.True("Rough field: rebound damping cuts time bounced off the wheels by 15 %+", Oleo < 0.85 * Symmetric);
	}

	struct LandingResult
	{
		bool bTouchedDown = false;
		bool bStopped = false;
		bool bCrashed = false;
		bool bHull = false;
		double ImpactSpeed = 0.0;
		double RolloutDistance = 0.0;
	};

	/** Stabilised approach from 150 m at 1.3 Vso, flare at 12 m, brakes after touchdown. */
	inline LandingResult FlyLanding(const AircraftSpec& S, const World& W)
	{
		LandingResult Out;
		State St = MakeInFlight(S, W, 150.0, 35.0);
		St.GearExtension = 1.0;
		St.FlapExtension = 1.0;
		Controls C; C.Assist = AssistMode::Assist; C.FlapStage = 2; C.bGearDown = true; C.Throttle = 0.3;
		DVec3 TouchdownAt;
		const double Vref = 1.3 * StallSpeed(S, St.Mass(S), W.Model.SurfaceGravity, W.Model.SeaLevelDensity, 2);
		for (int I = 0; I < 120 * 180; ++I)
		{
			const double Agl = W.Agl(St.Position);
			const double Vs = VerticalSpeed(St);
			StepDiagnostics D;
			if (!Out.bTouchedDown)
			{
				const double VsTarget = Agl > 12.0 ? -3.0 : -0.4 - 0.05 * Agl;
				C.Pitch = Clamp(0.25 * (VsTarget - Vs), -1.0, 1.0);
				C.Throttle = Agl > 4.0 ? Clamp(0.35 + 0.08 * (Vref - St.Air.TrueAirspeed), 0.0, 1.0) : 0.0;
			}
			else
			{
				C.Pitch = 0.0;
				C.Throttle = 0.0;
				C.Brake = St.WheelsOnGround >= 3 ? 1.0 : 0.0;
			}
			Step(S, C, W.At(St.Position), &W.Ground, Dt, St, &D);
			Out.ImpactSpeed = std::fmax(Out.ImpactSpeed, D.MaxImpactSpeed);
			Out.bHull = Out.bHull || St.bHullContact;
			if (!Out.bTouchedDown && St.WheelsOnGround > 0)
			{
				Out.bTouchedDown = true;
				TouchdownAt = St.Position;
			}
			if (Out.bTouchedDown && St.Velocity.Length() < 0.2 && St.WheelsOnGround == 3)
			{
				Out.bStopped = true;
				Out.RolloutDistance = (St.Position - TouchdownAt).Length();
				break;
			}
			if (St.Phase == FlightPhase::Crashed)
			{
				break;
			}
		}
		Out.bCrashed = St.Phase == FlightPhase::Crashed;
		return Out;
	}

	inline void LandingOnHomePlanet(Reporter& R)
	{
		const AircraftSpec S = MakeLightSportSpec();
		World W;
		const LandingResult L = FlyLanding(S, W);
		R.True("Landing: touches down", L.bTouchedDown);
		R.True("Landing: no crash, no hull strike", !L.bCrashed && !L.bHull);
		R.True("Landing: firm but gentle (< 2.5 m/s at the wheels)", L.ImpactSpeed < 2.5);
		R.True("Landing: brakes to a stop", L.bStopped);
		R.True("Landing: rollout under 400 m", L.RolloutDistance > 0.0 && L.RolloutDistance < 400.0);
	}

	inline void HardImpactCrashes(Reporter& R)
	{
		const AircraftSpec S = MakeLightSportSpec();
		World W;
		State St = MakeInFlight(S, W, 3.0, 30.0);
		St.GearExtension = 1.0;
		St.Velocity = St.Velocity - St.Position.Normalized() * 14.0; // 14 m/s sink
		Controls C; C.Assist = AssistMode::Direct;
		Run(S, W, C, St, 2.0);
		R.True("Crash: a 14 m/s arrival breaks the aircraft", St.Phase == FlightPhase::Crashed);
		R.Near("Crash: and it stays put", St.Velocity.Length(), 0.0);
		// Kanpeki playtest: the wreck's speed tape stayed at 87 km/h, its g meter at 6.4.
		R.Near("Crash: the wreck's airspeed reads zero", St.Air.TrueAirspeed, 0.0);
		R.Near("Crash: and its g meter reads 1 g", std::fabs(St.Air.SpecificForceBody.Length() / W.Model.SurfaceGravity - 1.0), 0.05);

		// Belly landing with the gear up at a gentle sink is survivable: hull skids, no crash.
		State B = MakeInFlight(S, W, 0.9, 25.0);
		B.Velocity = B.Velocity - B.Position.Normalized() * 1.0;
		Controls CB; CB.Assist = AssistMode::Direct; CB.bGearDown = false; CB.Throttle = 0.0;
		Run(S, W, CB, B, 15.0);
		R.True("Crash: a gentle gear-up landing skids to a stop on the hull", B.Phase != FlightPhase::Crashed && B.bHullContact && B.Velocity.Length() < 1.0);
	}

	// --- Exit, determinism ----------------------------------------------------------------------

	inline void InheritedExitVelocity(Reporter& R)
	{
		const AircraftSpec S = MakeLightSportSpec();
		World W;
		State St = MakeInFlight(S, W, 1000.0, 60.0);
		St.AngularVelocity = {0.3, -0.2, 0.1};
		const DVec3 Offset{0.5, -1.0, 0.8};
		// Finite difference of the point's frame position over a tiny pure-kinematic step.
		const double H = 1e-6;
		const DVec3 P0 = St.Position + St.Orientation.Rotate(Offset);
		const DQuat Q1 = (St.Orientation * DQuat::FromAxisAngle(St.AngularVelocity, St.AngularVelocity.Length() * H)).Normalized();
		const DVec3 P1 = St.Position + St.Velocity * H + Q1.Rotate(Offset);
		const DVec3 Fd = (P1 - P0) / H;
		R.Near("Exit: inherited velocity = v + w x r (m/s)", (Fd - PointVelocity(St, Offset)).Length(), 1e-3);
	}

	inline void Deterministic(Reporter& R)
	{
		const AircraftSpec S = MakeLightSportSpec();
		World W;
		auto Fly = [&]()
		{
			State St = MakeOnGround(S, W);
			Controls C; C.Throttle = 1.0; C.FlapStage = 1;
			for (int I = 0; I < 120 * 30; ++I)
			{
				C.Pitch = St.Air.TrueAirspeed > 32.0 ? 0.5 : 0.0;
				C.Roll = (I / 240) % 2 ? 0.3 : -0.3;
				Step(S, C, W.At(St.Position), &W.Ground, Dt, St);
			}
			return St;
		};
		const State A = Fly(), B = Fly();
		R.True("Determinism: identical inputs give bit-identical state",
			std::memcmp(&A.Position, &B.Position, sizeof(DVec3)) == 0 && std::memcmp(&A.Orientation, &B.Orientation, sizeof(DQuat)) == 0);
	}

	inline void SphereGroundPrecision(Reporter& R)
	{
		SphereGround G(500000.0);
		GroundHit H;
		const DVec3 Start{0.0, 0.0, 500000.75};
		const bool bHit = G.Raycast(Start, {0.0, 0.0, -1.0}, 1.0, H);
		R.True("Ground ray: hits the 500 km sphere from 0.75 m up", bHit);
		R.Near("Ground ray: distance exact to 1e-9 m at 500 km radius", std::fabs(H.Distance - 0.75), 1e-9);
		R.True("Ground ray: misses when the ray is too short", !G.Raycast(Start, {0.0, 0.0, -1.0}, 0.5, H));
	}

	// --- Vacuum drive and the climb to orbit (WS6) ---------------------------------------------

	struct OrbitShape
	{
		double Apoapsis = 0.0, Periapsis = 0.0; // altitudes, m (apoapsis < 0 when unbound)
		double RadialSpeed = 0.0;
	};

	/** Two-body shape from a non-rotating frame state (tests keep W.Spin zero). */
	inline OrbitShape ShapeOf(const World& W, const State& St)
	{
		OrbitShape O;
		const double Mu = W.Model.SurfaceGravity * W.Model.Radius * W.Model.Radius;
		const double R = St.Position.Length();
		const double V2 = St.Velocity.LengthSquared();
		const double H = Cross(St.Position, St.Velocity).Length();
		const double Energy = 0.5 * V2 - Mu / R;
		const double E = std::sqrt(std::fmax(0.0, 1.0 + 2.0 * Energy * H * H / (Mu * Mu)));
		const double P = H * H / Mu;
		O.Periapsis = P / (1.0 + E) - W.Model.Radius;
		O.Apoapsis = E < 1.0 ? P / (1.0 - E) - W.Model.Radius : -1.0;
		O.RadialSpeed = Dot(St.Velocity, St.Position) / R;
		return O;
	}

	inline void VacuumDrive(Reporter& R)
	{
		const AircraftSpec S = MakeLightSportSpec();
		BodyEnvironmentModel Moon;
		Moon.Radius = 150000.0;
		Moon.SurfaceGravity = 1.62;
		Moon.SeaLevelDensity = 0.0;
		World W(Moon);
		State St = MakeInFlight(S, W, 5000.0, 100.0);
		Controls C; C.Throttle = 1.0; C.bGearDown = false; C.bDrive = true;
		Run(S, W, C, St, 3.0);
		R.True("Drive: full thrust in vacuum after spool-up", St.Air.Thrust > 0.95 * S.Drive.MaxThrust);
		const double V0 = St.Velocity.Length();
		Run(S, W, C, St, 1.0);
		const double Accel = St.Velocity.Length() - V0;
		R.True("Drive: accelerates the ship along the nose (~25 m/s2)", Accel > 22.0 && Accel < 27.0);
		C.bDrive = false;
		Run(S, W, C, St, 8.0);
		R.Near("Drive: off means no thrust in vacuum", St.Air.Thrust, 1.0);
		R.True("Drive: an airframe without one has none", MakeLightSportSpec().Drive.MaxThrust > 0.0 && AircraftSpec().Drive.MaxThrust == 0.0);
		R.True("Drive: wave drag is capped for the drive airframe",
			DragCoefficient(S, 0.0, 0.0, 0.0, 6.0) < S.Aero.CD0 + S.Aero.WaveDragMax + 0.01);
	}

	struct AscentResult
	{
		bool bOrbit = false;
		bool bCrashed = false;
		double Time = 0.0;
		double MaxPitchDeg = 0.0;
		OrbitShape Shape;
	};

	/**
	 * Runway to orbit on the drive: Assist law, pitch program to 75 deg, gravity turn to the
	 * horizontal by 100 km, coast to apoapsis, circularise. What a player does by hand.
	 */
	inline AscentResult FlyToOrbit(const AircraftSpec& S, const World& W, double TargetAltitude)
	{
		AscentResult Out;
		State St = MakeOnGround(S, W);
		Controls C; C.Assist = AssistMode::Assist; C.FlapStage = 1; C.bGearDown = true; C.Throttle = 1.0; C.bDrive = true;
		int Phase = 0; // 0 ascent, 1 coast, 2 circularise
		for (int I = 0; I < 120 * 1200; ++I)
		{
			const double Alt = W.Agl(St.Position);
			const HorizonAttitude Hz = ComputeHorizon(St.Position, St.Orientation);
			const OrbitShape O = ShapeOf(W, St);
			Out.MaxPitchDeg = std::fmax(Out.MaxPitchDeg, Hz.Pitch * RadToDeg);
			double PitchTarget = 0.0;
			if (Phase == 0)
			{
				if (Alt > 30.0) { C.bGearDown = false; C.FlapStage = 0; }
				const double Steep = 75.0 * DegToRad;
				PitchTarget = St.Air.TrueAirspeed < 60.0 ? 8.0 * DegToRad
					: (Alt < 15000.0 ? Steep : Steep + (10.0 * DegToRad - Steep) * Clamp((Alt - 15000.0) / 85000.0, 0.0, 1.0));
				if (O.Apoapsis > TargetAltitude) { Phase = 1; C.Throttle = 0.0; }
			}
			else if (Phase == 1)
			{
				C.Throttle = 0.0;
				if (O.RadialSpeed < 15.0 && Alt > 0.8 * TargetAltitude) { Phase = 2; }
			}
			else
			{
				// Hold the nose on the horizon and add speed until the periapsis clears the air.
				PitchTarget = Clamp(-O.RadialSpeed * 0.002, -0.2, 0.2);
				C.Throttle = O.Periapsis > TargetAltitude - 30000.0 ? 0.0 : 1.0;
				if (C.Throttle == 0.0 && St.DriveSpool < 0.01)
				{
					Out.bOrbit = true;
					Out.Shape = O;
					Out.Time = St.Time;
					break;
				}
			}
			C.Pitch = Clamp(2.0 * (PitchTarget - Hz.Pitch), -1.0, 1.0);
			C.Roll = 0.0;
			Step(S, C, W.At(St.Position), &W.Ground, Dt, St);
			if (St.Phase == FlightPhase::Crashed)
			{
				Out.bCrashed = true;
				break;
			}
		}
		return Out;
	}

	inline void ClimbToOrbitWithDrive(Reporter& R)
	{
		const AircraftSpec S = MakeLightSportSpec();
		World W;
		const AscentResult A = FlyToOrbit(S, W, 180000.0);
#ifdef AV_FLIGHT_TESTS_VERBOSE
		std::printf("  ascent: %.0f s to orbit, Pe %.0f km, Ap %.0f km, max pitch %.0f deg\n", A.Time, A.Shape.Periapsis / 1000.0,
			A.Shape.Apoapsis / 1000.0, A.MaxPitchDeg);
#endif
		R.True("Ascent: no crash on the way up", !A.bCrashed);
		R.True("Ascent: reaches a closed orbit within 20 min", A.bOrbit && A.Time < 1200.0);
		R.True("Ascent: periapsis above the atmosphere (139 km)", A.Shape.Periapsis > 140000.0);
		R.True("Ascent: apoapsis near the target (< 260 km)", A.Shape.Apoapsis > 0.0 && A.Shape.Apoapsis < 260000.0);
		R.True("Ascent: Assist lets the drive climb steeply (> 60 deg)", A.MaxPitchDeg > 60.0);
	}

	// --- Spawn planner -----------------------------------------------------------------------

	/** A forest: one tree per ~80 m² on a jittered 9 m grid, minus an optional clearing strip. */
	struct ForestScene
	{
		std::vector<Spawn::Obstacle> Trees;
		double StripX = 300.0, StripY = 250.0, StripHeading = 61.0 * DegToRad, StripLength = 450.0, StripHalfWidth = 20.0;

		bool InStrip(double X, double Y) const
		{
			const double Dx = std::sin(StripHeading), Dy = std::cos(StripHeading);
			const double Along = (X - StripX) * Dx + (Y - StripY) * Dy;
			const double Across = -(X - StripX) * Dy + (Y - StripY) * Dx;
			return std::fabs(Along) <= StripLength * 0.5 && std::fabs(Across) <= StripHalfWidth;
		}

		explicit ForestScene(bool bClearing, double HalfExtent = 1000.0)
		{
			uint64_t Seed = 0x9E3779B97F4A7C15ull;
			auto Next = [&Seed]
			{
				Seed = Seed * 6364136223846793005ull + 1442695040888963407ull;
				return static_cast<double>(Seed >> 11) * (1.0 / 9007199254740992.0);
			};
			for (double Y = -HalfExtent; Y <= HalfExtent; Y += 9.0)
			{
				for (double X = -HalfExtent; X <= HalfExtent; X += 9.0)
				{
					Spawn::Obstacle T;
					T.X = X + (Next() - 0.5) * 7.0;
					T.Y = Y + (Next() - 0.5) * 7.0;
					T.Radius = 1.5 + Next();
					if (!(bClearing && InStrip(T.X, T.Y)) && T.X * T.X + T.Y * T.Y > 9.0)
					{
						Trees.push_back(T);
					}
				}
			}
		}

		/** Exact (not rastered) check: no tree footprint within HalfWidth of the corridor segment. */
		bool CorridorClear(const Spawn::Site& S, double HalfWidth, double Behind, double Length) const
		{
			const double Dx = std::sin(S.Heading), Dy = std::cos(S.Heading);
			for (const Spawn::Obstacle& T : Trees)
			{
				double Along = (T.X - S.X) * Dx + (T.Y - S.Y) * Dy;
				Along = Along < -Behind ? -Behind : (Along > Length ? Length : Along);
				const double Px = S.X + Dx * Along - T.X, Py = S.Y + Dy * Along - T.Y;
				if (std::sqrt(Px * Px + Py * Py) - T.Radius < HalfWidth)
				{
					return false;
				}
			}
			return true;
		}
	};

	inline void SpawnPlanner(Reporter& R)
	{
		using namespace AV::Flight::Spawn;
		ClearanceMap One;
		One.Reset(50.0);
		One.AddObstacle({10.0, 0.0, 2.0});
		R.Near("Spawn map: clearance 8 m from a 2 m tree 10 m away (m)", std::fabs(One.Clearance(0.0, 0.0) - 8.0), One.GetCell());
		R.True("Spawn map: inside a tree the clearance is 0", One.Clearance(10.0, 0.5) == 0.0);
		R.True("Spawn map: outside the map counts as blocked", One.Clearance(80.0, 0.0) == 0.0);

		const PlannerSpec Spec;
		auto Flat = [](double, double, GroundPoint& G) { G.bValid = true; G.Height = 0.0; G.SlopeDegrees = 1.0; };

		ForestScene Forest(true);
		ClearanceMap Map;
		Map.Reset(Spec.MaxDistance + Spec.ClearRun + 20.0);
		for (const Obstacle& T : Forest.Trees) { Map.AddObstacle(T); }
		std::vector<Site> Sites;
		PlanStats Stats;
		Plan(Map, Spec, 0.0, Flat, Sites, &Stats);
		R.True("Spawn plan (forest with a clearing): finds a site", !Sites.empty());
		bool bAllClear = !Sites.empty(), bAllInStrip = !Sites.empty();
		for (const Site& S : Sites)
		{
			bAllClear = bAllClear && Forest.CorridorClear(S, Spec.HalfWidth, Spec.Behind, Spec.ClearRun);
			bAllInStrip = bAllInStrip && Forest.InStrip(S.X, S.Y);
		}
		R.True("Spawn plan (forest with a clearing): every corridor misses every tree by the half span + margin", bAllClear);
		R.True("Spawn plan (forest with a clearing): the sites are in the clearing", bAllInStrip);
		const double Off = Sites.empty() ? Pi : std::remainder(Sites[0].Heading - Forest.StripHeading, Pi);
		R.Near("Spawn plan (forest with a clearing): heading runs along the clearing (deg)", std::fabs(Off) * RadToDeg, 12.0);

		ForestScene Dense(false);
		ClearanceMap DenseMap;
		DenseMap.Reset(Spec.MaxDistance + Spec.ClearRun + 20.0);
		for (const Obstacle& T : Dense.Trees) { DenseMap.AddObstacle(T); }
		std::vector<Site> None;
		Plan(DenseMap, Spec, 0.0, Flat, None);
		R.True("Spawn plan (unbroken forest): no site rather than one among trees", None.empty());

		std::vector<Site> Wet;
		auto Lake = [&Forest](double X, double Y, GroundPoint& G) { G.bValid = true; G.bWater = Forest.InStrip(X, Y); };
		Plan(Map, Spec, 0.0, Lake, Wet);
		R.True("Spawn plan: a clearing that is a lake is no runway", Wet.empty());

		std::vector<Site> Hill;
		auto Slope = [](double X, double, GroundPoint& G) { G.bValid = true; G.Height = 0.2 * X; G.SlopeDegrees = 11.3; };
		Plan(Map, Spec, 0.0, Slope, Hill);
		R.True("Spawn plan: a 20 % hillside is no runway", Hill.empty());

		std::vector<Site> Open;
		ClearanceMap Empty;
		Empty.Reset(Spec.MaxDistance + Spec.ClearRun + 20.0);
		Plan(Empty, Spec, 0.0, Flat, Open);
		R.True("Spawn plan (open meadow): the first site is 25 m dead ahead, facing away",
			!Open.empty() && std::fabs(Open[0].Distance - Spec.MinDistance) < 1e-9 && std::fabs(Open[0].X) < 1e-9 && std::fabs(Open[0].Heading) < 1e-9);

		const AircraftSpec S = MakeLightSportSpec();
		const TakeoffEstimate Home = EstimateTakeoff(S, 9.81, 1.225, 288.15);
		R.True("Spawn take-off estimate (home): flies, roll 100..400 m", Home.bFlies && Home.GroundRoll > 100.0 && Home.GroundRoll < 400.0);
		R.True("Spawn take-off estimate (home): 15 m obstacle cleared within the default corridor", Home.Over15m > Home.GroundRoll && Home.Over15m < Spec.ClearRun && Home.GroundRoll < Spec.GroundRun);
		const TakeoffEstimate Thin = EstimateTakeoff(S, 8.0, 0.6, 288.15);
		R.True("Spawn take-off estimate (thin air): needs a longer field", Thin.bFlies && Thin.GroundRoll > 1.3 * Home.GroundRoll);
		const TakeoffEstimate Vacuum = EstimateTakeoff(S, 1.6, 0.0, 200.0);
		R.True("Spawn take-off estimate (airless moon): does not fly off a runway", !Vacuum.bFlies);

		// Wind. The old planner asked for the still-air run whatever the wind.
		bool bEnough = true, bMargin = true;
		for (double Wind : {2.0, 5.0, 8.0, 15.0, 30.0})
		{
			PlannerSpec W;
			SizeRuns(W, S, 9.81, 1.225, 288.15, 0.0, Wind);
			bMargin = bMargin && W.MaxTailwind > 0.0 && W.LongestRun() <= 1.5 * W.ClearRun + 1e-6;
			for (double Tail = 0.0; Tail <= W.MaxTailwind; Tail += 0.25 * W.MaxTailwind)
			{
				double Clear = 0.0, Run = 0.0;
				const TakeoffEstimate T = EstimateTakeoff(S, 9.81, 1.225, 288.15, Tail);
				bEnough = bEnough && W.RunsFor(Tail, Clear, Run) && T.bFlies && T.GroundRoll * 1.29 <= Run && T.Over15m * 1.09 <= Clear;
			}
		}
		R.True("Spawn wind: every tailwind it accepts gets its own roll + 29 % and 15 m distance + 9 %", bEnough);
		R.True("Spawn wind: no heading asks for more than 1.5 times the still-air run", bMargin);
		R.True("Spawn wind: a 5 m/s tailwind needs a longer roll", EstimateTakeoff(S, 9.81, 1.225, 288.15, 5.0).GroundRoll > 1.15 * Home.GroundRoll);

		PlannerSpec Calm;
		SizeRuns(Calm, S, 9.81, 1.225, 288.15);
		double Clear = 0.0, Run = 0.0;
		R.True("Spawn wind: calm air asks for the still-air run on every heading", Calm.Tailwind(0.0, 1.0) == 0.0 && Calm.RunsFor(0.0, Clear, Run)
			&& std::fabs(Clear - 1.1 * Home.Over15m) < 1e-6 && std::fabs(Run - 1.3 * Home.GroundRoll) < 1e-6 && Calm.LongestRun() == Clear);

		// A gale down the clearing: the plan turns round and takes off into it.
		PlannerSpec Gale;
		SizeRuns(Gale, S, 9.81, 1.225, 288.15, 25.0 * std::sin(Forest.StripHeading), 25.0 * std::cos(Forest.StripHeading), 3.0);
		ClearanceMap GaleMap;
		GaleMap.Reset(Gale.MaxDistance + Gale.LongestRun() + 20.0);
		for (const Obstacle& T : Forest.Trees) { GaleMap.AddObstacle(T); }
		std::vector<Site> Windy;
		Plan(GaleMap, Gale, Forest.StripHeading, Flat, Windy);
		bool bInto = !Windy.empty();
		for (const Site& W : Windy)
		{
			bInto = bInto && std::cos(W.Heading - Forest.StripHeading) < 0.0 && W.Tailwind == 0.0 && Forest.CorridorClear(W, Gale.HalfWidth, Gale.Behind, W.ClearRun);
		}
		R.True("Spawn wind: a gale along the only clearing is taken from the front", bInto);

		// A light tailwind on open ground: still ahead of the player, with the longer run checked.
		PlannerSpec Breeze;
		SizeRuns(Breeze, S, 9.81, 1.225, 288.15, 0.0, 3.0, 0.5);
		std::vector<Site> Meadow;
		Plan(Empty, Breeze, 0.0, Flat, Meadow);
		R.True("Spawn wind: a breeze from behind keeps the heading and lengthens the run", !Meadow.empty() && std::fabs(Meadow[0].Heading) < 1e-9
			&& std::fabs(Meadow[0].Tailwind - 3.5) < 1e-9 && Meadow[0].GroundRun > Calm.GroundRun && Meadow[0].ClearRun > Calm.ClearRun);
#ifdef AV_FLIGHT_TESTS_VERBOSE
		std::printf("  spawn runs: still %.0f/%.0f m; 5 m/s tail roll %.0f m; gale max tail %.1f m/s, %.0f/%.0f m\n", Calm.ClearRun, Calm.GroundRun,
			EstimateTakeoff(S, 9.81, 1.225, 288.15, 5.0).GroundRoll, Gale.MaxTailwind, Gale.TailClearRun, Gale.TailGroundRun);
#endif
	}

	inline void RunAll(Reporter& R)
	{
		LiftCurve(R);
		StallSpeedRisesWithAltitude(R);
		AirlessBodyHasNoLiftButRcsWorks(R);
		RotatingFrameMatchesInertial(R);
		TorqueFreeRotation(R);
		HorizonEverywhere(R);
		ControlSigns(R);
		AssistHoldsAttitudeAndProtectsAoA(R);
		SettlesOnGear(R);
		TakeoffOnHomePlanet(R);
		CrosswindTakeoffHoldsLine(R);
		CheckPilotFlies(R);
		RotationProtection(R);
		RoughFieldRoll(R);
		LandingOnHomePlanet(R);
		HardImpactCrashes(R);
		InheritedExitVelocity(R);
		Deterministic(R);
		SphereGroundPrecision(R);
		VacuumDrive(R);
		ClimbToOrbitWithDrive(R);
		SpawnPlanner(R);
	}
} // namespace AV::Tests::Flight
