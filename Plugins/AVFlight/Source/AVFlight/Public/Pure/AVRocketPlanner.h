// Copyright AetherVoxel. All rights reserved.
//
// AVRocketPlanner.h — where a landing from orbit comes down, and when to start it so that it comes
// down on land. Engine-free, double precision, header-only (tested in FlightMathTests).
//
// The Land guidance flies a fixed profile (deorbit burn, belly-first entry, flip, landing burn), so
// from a near-circular orbit the touchdown is a fixed arc downrange of the deorbit point. One fast
// simulation of the profile from the current state (PredictLanding, 1/30 s steps: ~1 km from the
// 120 Hz flight, ~60 ms for a 160 km orbit) gives that arc; delaying the burn by τ carries the
// whole trajectory around the orbit normal by n·τ while the planet turns under it by ω·τ
// (ShiftTouchdown). Scanning τ over an orbit or two finds a burn time whose touchdown is on land.

#pragma once

#include "Pure/AVRocketModel.h"
#include "Pure/AVEnvironmentModel.h"

namespace AV::Rocket
{
	/** The environment a body model gives at a vehicle state (what the game samples, without wind). */
	inline RocketEnvironment ModelEnvironment(const RocketSpec& S, const RocketState& St, const BodyEnvironmentModel& M, const DVec3& Spin)
	{
		RocketEnvironment E;
		const MassProperties MP = ComputeMass(S, St);
		const DVec3 P = St.Position + St.Orientation.Rotate({MP.CmX, 0.0, 0.0});
		const bool bAir = M.SeaLevelDensity > 0.0;
		E.Gravity = M.SurfaceGravity > 0.0 ? M.Gravity(P) : DVec3{};
		E.Density = bAir ? M.AirDensity(P) : 0.0;
		E.Pressure = bAir ? M.Pressure(P) : 0.0;
		E.Temperature = bAir ? M.Temperature(P) : 0.0;
		E.FrameSpin = Spin;
		E.BodyRadius = M.Radius;
		E.Mu = M.SurfaceGravity * M.Radius * M.Radius;
		E.bAtmosphere = bAir;
		const DVec3 Foot = St.Position + St.Orientation.Rotate({FootX(S, St.FirstStage), 0.0, 0.0});
		E.GroundDistance = std::fmax(0.0, Foot.Length() - M.Radius);
		return E;
	}

	struct LandingPrediction
	{
		bool bLanded = false;  // reached touchdown intact
		DVec3 Touchdown;       // frame-local, at touchdown time
		double Seconds = 0.0;  // from now to touchdown
	};

	/** Fly the Land profile from Start on a smooth sphere of the model's radius, at a coarse step. */
	inline LandingPrediction PredictLanding(const RocketSpec& S, const RocketState& Start, const BodyEnvironmentModel& M, const DVec3& Spin,
		double Dt = 1.0 / 30.0, double MaxSeconds = 4000.0)
	{
		LandingPrediction Out;
		RocketState St = Start;
		St.Gd = GuidanceState{};
		RocketControls C;
		C.Guidance = RocketGuidance::Land;
		C.bEngineOn = true;
		const AV::Flight::SphereGround Ground(M.Radius);
		const int Steps = static_cast<int>(MaxSeconds / Dt);
		for (int I = 0; I < Steps; ++I)
		{
			const RocketEnvironment E = ModelEnvironment(S, St, M, Spin);
			Step(S, C, E, &Ground, Dt, St);
			if (St.Phase == RocketPhase::Destroyed)
			{
				break;
			}
			if (St.Gd.Phase == GuidancePhase::Touchdown || St.LegsOnGround > 0)
			{
				Out.bLanded = true;
				break;
			}
		}
		Out.Touchdown = St.Position;
		Out.Seconds = St.Time - Start.Time;
		return Out;
	}

	/**
	 * Touchdown of the same profile started Delay seconds later, from a near-circular orbit with
	 * normal OrbitNormal (inertial = frame axes now) and mean motion MeanMotion (rad/s).
	 */
	inline DVec3 ShiftTouchdown(const LandingPrediction& P, const DVec3& OrbitNormal, double MeanMotion, const DVec3& Spin, double Delay)
	{
		const double W = Spin.Length();
		const DVec3 Axis = W > 1e-15 ? Spin * (1.0 / W) : DVec3{0.0, 0.0, 1.0};
		// Frame -> inertial at touchdown, carry along the orbit, inertial -> frame at the later touchdown.
		const DVec3 Inertial = DQuat::FromAxisAngle(Axis, W * P.Seconds).Rotate(P.Touchdown);
		const DVec3 Carried = DQuat::FromAxisAngle(OrbitNormal, MeanMotion * Delay).Rotate(Inertial);
		return DQuat::FromAxisAngle(Axis, -W * (P.Seconds + Delay)).Rotate(Carried);
	}
} // namespace AV::Rocket
