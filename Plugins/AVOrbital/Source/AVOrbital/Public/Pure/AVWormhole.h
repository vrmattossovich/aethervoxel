// Copyright AetherVoxel. All rights reserved.
//
// AVWormhole.h — where the saucer's wormhole jump comes out.
//
// The jump itself is gameplay (an original design, no physical claim beyond "a short-lived bridge
// between two points of the system frame"): the saucer charges its field, opens a throat ahead of it
// and is moved, at once, to a point in front of the chosen body. What this header decides is WHERE,
// so that the arrival is always safe and always a view:
//
//   distance   r = R + h,  h = max(ArrivalRadii · R, safe altitude + clearance)
//              (safe altitude = atmosphere top or highest terrain, AVStarSystem::SafeRadius), and
//              r ≤ MaxSoiFraction · SOI so the arrival is well inside the body's own frame.
//              With ArrivalRadii 0.6 the body's disc spans 2 asin(1 / 1.6) ≈ 77° of the view.
//   direction  on the day side: from the body toward the star, turned SunwardAngle (35°) toward the
//              side the saucer came from. The body is lit, with its terminator in view on one limb.
//   state      AT REST in the body's rotating frame (frame velocity 0), so the saucer can hold
//              that point with its field drive (Vector mode, setpoint 0) and the view stays put.
//   attitude   nose (body X) at the body's centre, disc up (body Z) toward the body's north (spin
//              axis): the planet ahead, its equator level.
//
// Everything is frame-local in the target's rotating frame (the numbers AVFlight simulates in), and
// in the System frame for logging and tests.

#pragma once

#include "Pure/AVStarSystem.h"

#include <cmath>

namespace AV::Orbital
{
	struct JumpParams
	{
		double ArrivalRadii = 0.6;              // altitude in body radii
		double Clearance = 30000.0;             // m above the safe radius (atmosphere top / peaks)
		double SunwardAngle = 35.0 * Pi / 180.0; // rad from the sub-solar direction toward the approach
		double MaxSoiFraction = 0.5;
	};

	struct JumpArrival
	{
		bool bValid = false;
		int Body = -1;
		double Altitude = 0.0;        // m above the mean radius
		double JumpDistance = 0.0;    // m in the System frame
		DVec3 PositionSystem;         // m, star at the origin
		DVec3 PositionLocal;          // m, target's rotating frame
		DQuat OrientationLocal;       // body -> target frame
		DVec3 SunDirectionSystem;     // unit, from the body to the star
	};

	/** Rotation whose columns are the body axes X, Y, Z expressed in the frame (proper, orthonormal). */
	inline DQuat QuatFromAxes(const DVec3& X, const DVec3& Y, const DVec3& Z)
	{
		const double M00 = X.X, M10 = X.Y, M20 = X.Z;
		const double M01 = Y.X, M11 = Y.Y, M21 = Y.Z;
		const double M02 = Z.X, M12 = Z.Y, M22 = Z.Z;
		const double Tr = M00 + M11 + M22;
		// Floor for the branches not taken: MSVC folds them for constant axes and stops with C4723 (divide by 0).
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

	/** Any unit vector perpendicular to the unit vector N. */
	inline DVec3 AnyPerpendicular(const DVec3& N)
	{
		const DVec3 A = std::fabs(N.Z) < 0.9 ? DVec3{0.0, 0.0, 1.0} : DVec3{1.0, 0.0, 0.0};
		return Cross(N, A).Normalized();
	}

	/**
	 * Arrival point for a jump to Target at universal time T, from FromSystem (the saucer's position
	 * in the System frame). Invalid only for an unknown body or one whose SOI cannot hold a safe
	 * arrival (none in the default system).
	 */
	inline JumpArrival PlanJumpArrival(const StarSystem& Sys, int Target, const DVec3& FromSystem, double T, const JumpParams& P = {})
	{
		JumpArrival A;
		if (Target < 0 || Target >= Sys.NumBodies())
		{
			return A;
		}
		const BodyDef& B = Sys.Body(Target);
		const DVec3 Centre = Sys.StateInSystem(Target, T).Position;
		const DVec3 Sun = Centre.LengthSquared() > 0.0 ? (Centre * -1.0).Normalized() : DVec3{1.0, 0.0, 0.0};
		DVec3 Approach = FromSystem - Centre;
		Approach = Approach.LengthSquared() > 1.0 ? Approach.Normalized() : Sun;
		DVec3 Side = Approach - Sun * Dot(Approach, Sun);
		Side = Side.LengthSquared() > 1e-8 ? Side.Normalized() : AnyPerpendicular(Sun);
		const DVec3 Dir = (Sun * std::cos(P.SunwardAngle) + Side * std::sin(P.SunwardAngle)).Normalized();

		const double R = B.Env.Radius;
		double Radius = R + P.ArrivalRadii * R;
		const double Safe = B.SafeRadius() + P.Clearance;
		Radius = Radius > Safe ? Radius : Safe;
		const double Max = P.MaxSoiFraction * B.SoiRadius;
		if (Radius > Max)
		{
			if (Safe > Max)
			{
				return A;
			}
			Radius = Max;
		}

		const FrameState F = Sys.BodyFrame(Target, T);
		A.bValid = true;
		A.Body = Target;
		A.Altitude = Radius - R;
		A.PositionSystem = Centre + Dir * Radius;
		A.JumpDistance = (A.PositionSystem - FromSystem).Length();
		A.SunDirectionSystem = Sun;
		A.PositionLocal = F.Orientation.Unrotate(Dir * Radius);
		const DVec3 X = (A.PositionLocal * -1.0).Normalized();
		DVec3 North{0.0, 0.0, 1.0};
		if (std::fabs(Dot(North, X)) > 0.98)
		{
			North = {1.0, 0.0, 0.0};
		}
		const DVec3 Z = (North - X * Dot(North, X)).Normalized();
		const DVec3 Y = Cross(Z, X);
		A.OrientationLocal = QuatFromAxes(X, Y, Z);
		return A;
	}
} // namespace AV::Orbital
