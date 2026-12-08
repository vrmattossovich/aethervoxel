// Copyright AetherVoxel. All rights reserved.
//
// AVTravel.h — the gameplay side of space travel: cruise drive, time warp policy, entry heating.
//
// Cruise drive (interplanetary in minutes, original design)
//   A field drive that ignores gravity while engaged. Its speed is capped by the clearance to the
//   nearest gravity well (every body and the star):
//
//     v <= min(MaxSpeed, WellGain * clearance),  clearance = distance - (radius + atmosphere/terrain)
//
//   so the ship slows exponentially as it approaches anything and can never reach a surface: at
//   120 Hz a step covers at most WellGain/120 of the remaining clearance. Departing, the same rule
//   lets it accelerate exponentially (clearance grows). Home -> DuneWorld (1-3e11 m) takes 3-7 min at
//   the defaults; with a target the heading bends around any well in the way (the star). Dropping out leaves the ship in a circular orbit of the dominant body, moving
//   along the horizontal part of its heading — a clean hand-back to physics and rails.
//
// Time warp
//   Levels 1, 2, 4 run real physics (the clock's 120 Hz substeps). Above 4x the focus vehicle goes
//   "on rails": its state is propagated analytically (Kepler), so any warp is exact. Rails need a
//   coasting vehicle above the body's safe radius (atmosphere top or highest terrain). The warp is
//   limited so that one frame never covers more than a quarter of the time to the next floor event
//   (atmosphere entry, impact): warp drops geometrically as the event approaches and returns to 1x
//   just before it. SOI changes only cap the warp loosely; the frame handoff happens on its own.
//
// Entry heating (Sutton-Graves stagnation-point convective flux)
//   q = k sqrt(rho / r_n) v^3,  k = 1.7415e-4 (SI, air),  r_n = nose radius
//   drives the plasma glow (0..1) and the radio blackout flag for AVAudio and AVRender. The glow
//   thresholds (8 -> 60 kW/m^2) suit these small worlds, whose orbital speeds are 2-5 km/s.

#pragma once

#include "Pure/AVTransfer.h"

namespace AV::Orbital
{
	// --- Cruise drive ------------------------------------------------------------------------------

	struct CruiseParams
	{
		double MaxSpeed = 1.0e9;        // m/s (a field drive: not bound by light speed)
		double WellGain = 0.5;          // 1/s: speed allowed per metre of clearance
		double SpoolTime = 3.0;         // s, first-order response to throttle changes
		double MinEngageClearance = 2000.0; // m above the safe radius of the current body
		double ArrivalClearance = 0.0;  // m; 0 = 0.6 x the target's radius (auto drop-out with a target)
	};

	struct CruiseState
	{
		bool bEngaged = false;
		double Speed = 0.0;             // m/s along the heading
		int Target = -2;                // body index to fly to and drop at; -2 = free flight
	};

	/** Clearance to the nearest gravity well and which one (body index, -1 = star). */
	inline double CruiseClearance(const StarSystem& Sys, int Current, const DVec3& ShipPos, double T, int* OutNearest = nullptr)
	{
		double Best = Infinity;
		int Who = -1;
		for (int I = -1; I < Sys.NumBodies(); ++I)
		{
			const DVec3 Rel = ShipPos + Sys.RelativeState(Current, I, T).Position; // ship relative to body I
			const double Safe = I < 0 ? Sys.StarRadius * 2.0 : Sys.Body(I).SafeRadius();
			const double C = Rel.Length() - Safe;
			if (C < Best)
			{
				Best = C;
				Who = I;
			}
		}
		if (OutNearest) { *OutNearest = Who; }
		return Best;
	}

	inline double CruiseSpeedLimit(const CruiseParams& P, double Clearance)
	{
		const double L = P.WellGain * (Clearance > 0.0 ? Clearance : 0.0);
		return L < P.MaxSpeed ? L : P.MaxSpeed;
	}

	inline bool CanEngageCruise(const StarSystem& Sys, const CruiseParams& P, int Current, const DVec3& ShipPos, double T)
	{
		return CruiseClearance(Sys, Current, ShipPos, T) > P.MinEngageClearance;
	}

	/** Direction from the ship to Target's centre (ship relative to Current), unit. */
	inline DVec3 DirectionToBody(const StarSystem& Sys, int Current, const DVec3& ShipPos, int Target, double T)
	{
		return (Sys.RelativeState(Target, Current, T).Position - ShipPos).Normalized();
	}

	/**
	 * Heading towards Target that bends around every other gravity well whose keep-out sphere
	 * (KeepOut x safe radius) the straight line would cross: aim past its rim on the side the ship
	 * is already on. Re-evaluated every step, this traces a smooth arc around the obstacle.
	 */
	inline DVec3 CruiseHeading(const StarSystem& Sys, int Current, const DVec3& ShipPos, int Target, double T, double KeepOut = 4.0)
	{
		const DVec3 ToTarget = Sys.RelativeState(Target, Current, T).Position - ShipPos;
		const double Dist = ToTarget.Length();
		const DVec3 Dir = ToTarget / Dist;
		DVec3 Aim = ToTarget;
		double Closest = Infinity;
		for (int I = -1; I < Sys.NumBodies(); ++I)
		{
			if (I == Target)
			{
				continue;
			}
			const DVec3 ToBody = Sys.RelativeState(I, Current, T).Position - ShipPos;
			const double Along = Dot(ToBody, Dir);
			if (Along <= 0.0 || Along >= Dist)
			{
				continue; // behind us or beyond the target
			}
			const double Rk = KeepOut * (I < 0 ? Sys.StarRadius * 2.0 : Sys.Body(I).SafeRadius());
			const DVec3 Perp = ToBody - Dir * Along; // body centre's offset from the line
			if (Perp.Length() >= Rk || Along >= Closest)
			{
				continue;
			}
			Closest = Along;
			DVec3 Side = -Perp; // pass on the side of the line away from the body centre
			if (Side.LengthSquared() < 1e-6 * Rk * Rk)
			{
				Side = Cross(Dir, std::fabs(Dir.Z) < 0.9 ? DVec3{0, 0, 1} : DVec3{1, 0, 0});
			}
			Aim = ToBody + Side.Normalized() * (Rk * 1.5);
		}
		return Aim.Normalized();
	}

	inline double ArrivalClearanceFor(const StarSystem& Sys, const CruiseParams& P, int Target)
	{
		return P.ArrivalClearance > 0.0 ? P.ArrivalClearance : 0.6 * Sys.RadiusOf(Target);
	}

	/**
	 * One cruise step. Ship is relative to Current (BCI). Heading is a unit BCI direction (the
	 * vehicle's nose, or DirectionToBody for a target). Returns true when the drive dropped out this
	 * step (arrived at the target); the ship then holds the drop-out orbit velocity.
	 */
	inline bool StepCruise(const StarSystem& Sys, const CruiseParams& P, CruiseState& C, int Current, KinematicState& Ship,
		const DVec3& Heading, double Throttle, double T, double Dt)
	{
		const double Clear = CruiseClearance(Sys, Current, Ship.Position, T);
		const double Limit = CruiseSpeedLimit(P, Clear);
		const double Target = ClampD(Throttle, 0.0, 1.0) * Limit;
		C.Speed += (Target - C.Speed) * (1.0 - std::exp(-Dt / P.SpoolTime));
		if (C.Speed > Limit) { C.Speed = Limit; }
		if (C.Speed < 0.0) { C.Speed = 0.0; }
		Ship.Velocity = Heading.Normalized() * C.Speed;
		Ship.Position += Ship.Velocity * Dt;

		if (C.Target >= -1)
		{
			const DVec3 ToTarget = Ship.Position + Sys.RelativeState(Current, C.Target, T + Dt).Position;
			const double Safe = C.Target < 0 ? Sys.StarRadius * 2.0 : Sys.Body(C.Target).SafeRadius();
			if (ToTarget.Length() - Safe < ArrivalClearanceFor(Sys, P, C.Target))
			{
				return true;
			}
		}
		return false;
	}

	/** Leave cruise: circular orbit around Current at the current radius, along the heading's horizontal part. */
	inline void DropOutOfCruise(const StarSystem& Sys, CruiseState& C, int Current, KinematicState& Ship, const DVec3& Heading)
	{
		C.bEngaged = false;
		C.Speed = 0.0;
		C.Target = -2;
		const DVec3 Up = Ship.Position.Normalized();
		DVec3 Along = Heading - Up * Dot(Heading, Up);
		if (Along.LengthSquared() < 1e-6)
		{
			Along = Cross(Up, std::fabs(Up.Z) < 0.9 ? DVec3{0, 0, 1} : DVec3{1, 0, 0});
		}
		Ship = CircularOrbitState(Sys.MuOf(Current), Ship.Position.Length(), Up, Along);
	}

	// --- Time warp policy ----------------------------------------------------------------------------

	constexpr double WarpLevels[] = {1.0, 2.0, 4.0, 10.0, 50.0, 100.0, 1000.0, 10000.0, 100000.0};
	constexpr int NumWarpLevels = 9;
	constexpr double MaxPhysicsWarp = 4.0;
	/** Seconds of sim time before a floor event (air, ground) handed back to 1x physics. */
	constexpr double FloorSettleTime = 30.0;

	inline int WarpLevelIndex(double Warp)
	{
		int Best = 0;
		for (int I = 0; I < NumWarpLevels; ++I)
		{
			if (WarpLevels[I] <= Warp + 1e-9) { Best = I; }
		}
		return Best;
	}

	/** Can the focus coast on rails here? Above the safe radius, not thrusting, not on the ground. */
	inline bool CanUseRails(const StarSystem& Sys, int Body, const KinematicState& Ship, bool bThrusting, bool bGrounded)
	{
		if (bThrusting || bGrounded)
		{
			return false;
		}
		const double Safe = Body < 0 ? Sys.StarRadius * 2.0 : Sys.Body(Body).SafeRadius();
		return Ship.Position.Length() > Safe;
	}

	struct WarpDecision
	{
		double Warp = 1.0;
		bool bRails = false;
		PatchEnd LimitedBy = PatchEnd::Horizon; // event that capped it
		double TimeToEvent = Infinity;
	};

	/**
	 * The warp to use for the next frame, given the player's request. FrameDt is the expected real
	 * frame time (use ~2x the last one). Ship relative to Body.
	 */
	inline WarpDecision DecideWarp(const StarSystem& Sys, int Body, const KinematicState& Ship, double T, double Requested,
		double FrameDt, bool bVehicleSupportsRails, bool bThrusting, bool bGrounded)
	{
		WarpDecision D;
		D.Warp = Requested < 1.0 ? (Requested < 0.0 ? 0.0 : Requested) : Requested;
		if (D.Warp <= MaxPhysicsWarp)
		{
			return D;
		}
		if (!bVehicleSupportsRails || !CanUseRails(Sys, Body, Ship, bThrusting, bGrounded))
		{
			D.Warp = MaxPhysicsWarp;
			return D;
		}
		D.bRails = true;
		const double Fd = FrameDt > 1.0 / 30.0 ? FrameDt : 1.0 / 30.0;
		PredictOptions O;
		O.MaxPatches = 1;
		O.Horizon = D.Warp * Fd * 4.0 + 1.0;
		const std::vector<ConicPatch> P = PredictTrajectory(Sys, Body, Ship, T, O);
		if (P.empty())
		{
			return D;
		}
		const ConicPatch& First = P.front();
		if (First.EndReason == PatchEnd::Horizon)
		{
			return D;
		}
		D.LimitedBy = First.EndReason;
		D.TimeToEvent = First.EndTime - T;
		const bool bSoi = First.EndReason == PatchEnd::SoiExit || First.EndReason == PatchEnd::SoiEntry;
		double Cap = D.TimeToEvent / (4.0 * Fd);
		if (bSoi)
		{
			Cap = Cap > 10.0 ? Cap : 10.0; // keep moving through the boundary; the handoff follows
		}
		else if (D.TimeToEvent < FloorSettleTime)
		{
			Cap = 1.0; // let physics fly the last half minute before the air or the ground
		}
		if (Cap < D.Warp)
		{
			D.Warp = Cap;
		}
		if (D.Warp <= MaxPhysicsWarp)
		{
			D.Warp = bSoi ? MaxPhysicsWarp : 1.0;
			D.bRails = false;
		}
		return D;
	}

	// --- Entry heating -------------------------------------------------------------------------------

	struct EntryReadout
	{
		double HeatFlux = 0.0;          // W/m^2 at the stagnation point
		double DynamicPressure = 0.0;   // Pa
		double Plasma = 0.0;            // 0..1 visual/audio intensity
		bool bBlackout = false;         // radio blackout (plasma sheath)
	};

	constexpr double SuttonGravesK = 1.7415e-4;

	inline EntryReadout ComputeEntry(double Density, double AirSpeed, double NoseRadius = 0.5,
		double GlowStart = 8.0e3, double GlowFull = 6.0e4, double BlackoutAt = 0.6)
	{
		EntryReadout E;
		if (Density <= 0.0 || AirSpeed <= 0.0)
		{
			return E;
		}
		E.HeatFlux = SuttonGravesK * std::sqrt(Density / NoseRadius) * AirSpeed * AirSpeed * AirSpeed;
		E.DynamicPressure = 0.5 * Density * AirSpeed * AirSpeed;
		const double X = ClampD((E.HeatFlux - GlowStart) / (GlowFull - GlowStart), 0.0, 1.0);
		E.Plasma = X * X * (3.0 - 2.0 * X);
		E.bBlackout = E.Plasma >= BlackoutAt;
		return E;
	}
} // namespace AV::Orbital
