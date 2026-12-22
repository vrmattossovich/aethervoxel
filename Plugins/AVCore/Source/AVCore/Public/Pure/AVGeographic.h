// Copyright AetherVoxel. All rights reserved.
//
// AVGeographic.h — the one compass convention for every body: north, east, latitude, longitude,
// heading and bearing, in pure double math.
//
// Why north is the -Z pole
// ------------------------
// Bodies spin about their frame's +Z with a positive rate (AV::BodySpin): a point on the surface
// moves along Cross(+Z, Up), the direction of increasing longitude atan2(Y, X). That is east by
// definition: the direction the ground turns towards, where the sun and stars rise.
//
// Unreal's axes are left-handed on screen (X forward, Y right, Z up; a yaw from +X towards +Y is
// a turn to the right). Seen from above the +Z pole, a positive spin therefore turns clockwise,
// and someone facing +Z has east on the LEFT. A compass with north = +Z must then read either
// east = +longitude and run backwards as you turn right, or east = your right and put sunrise
// in the west (what the HUD and AVFlight did until 2026-12: "mirrored east to west").
//
// Seen from above the -Z pole the same spin (and every prograde orbit about +Z) turns
// counter-clockwise, as Earth does seen from above its north pole. So -Z is north:
//
//   Up    = normalize(P)
//   North = the -Z axis projected onto the local horizon
//   East  = Cross(+Z, Up), normalised  = direction of rotation = +longitude
//   East  = Cross(Up, North)           = the right hand of someone facing north (Unreal axes)
//   Latitude  = asin(-Up.Z)            (+90 at the -Z pole)
//   Longitude = atan2(Up.Y, Up.X)      (increases eastwards)
//   Heading / bearing = atan2(Dir . East, Dir . North), clockwise on screen, 0 north, 90 east.
//
// Physics that works in raw frame axes (winds, gas-giant bands, Coriolis, spin) is unchanged:
// this header only names directions. At the exact poles east is undefined; frame +Y (the east
// of longitude 0) stands in so headings stay finite.

#pragma once

#include "AVMath.h"

#include <cmath>

namespace AV::Geo
{
	/** Local horizon basis at a frame-local position. North x East x Up are orthonormal. */
	struct LocalBasis
	{
		DVec3 Up{0.0, 0.0, 1.0};
		DVec3 North{1.0, 0.0, 0.0};
		DVec3 East{0.0, 1.0, 0.0};
	};

	inline LocalBasis BasisAt(const DVec3& FrameLocalPos)
	{
		LocalBasis B;
		const double L = FrameLocalPos.Length();
		B.Up = L > 0.0 ? FrameLocalPos / L : DVec3{0.0, 0.0, 1.0};
		DVec3 East = Cross(DVec3{0.0, 0.0, 1.0}, B.Up);
		if (East.LengthSquared() < 1e-20)
		{
			East = DVec3{0.0, 1.0, 0.0} - B.Up * B.Up.Y; // pole: the east of longitude 0
		}
		B.East = East.Normalized();
		B.North = Cross(B.East, B.Up); // = -Z projected on the horizon, so Up x North = East
		return B;
	}

	/** Latitude (radians, -pi/2..pi/2), positive towards the -Z (north) pole. */
	inline double LatitudeRad(const DVec3& FrameLocalPos)
	{
		const double L = FrameLocalPos.Length();
		if (L <= 0.0)
		{
			return 0.0;
		}
		const double S = -FrameLocalPos.Z / L;
		return std::asin(S < -1.0 ? -1.0 : (S > 1.0 ? 1.0 : S));
	}

	/** Longitude (radians, -pi..pi), increasing eastwards (with the spin). */
	inline double LongitudeRad(const DVec3& FrameLocalPos)
	{
		return std::atan2(FrameLocalPos.Y, FrameLocalPos.X);
	}

	/** Latitude of a direction given in a body's own axes where +Z is "up" (gas-giant look tables). */
	inline double LatitudeFromSpinAxisRad(double LatAboutPlusZ) { return -LatAboutPlusZ; }

	/** Compass heading (radians, [0, 2pi)) of Dir on the horizon at FrameLocalPos; 0 if Dir is vertical. */
	inline double HeadingRad(const DVec3& FrameLocalPos, const DVec3& Dir)
	{
		const LocalBasis B = BasisAt(FrameLocalPos);
		const double E = Dot(Dir, B.East);
		const double N = Dot(Dir, B.North);
		if (std::fabs(E) < 1e-15 && std::fabs(N) < 1e-15)
		{
			return 0.0;
		}
		double H = std::atan2(E, N);
		if (H < 0.0)
		{
			H += TwoPi;
		}
		return H >= TwoPi ? 0.0 : H;
	}

	inline double HeadingDeg(const DVec3& FrameLocalPos, const DVec3& Dir)
	{
		return HeadingRad(FrameLocalPos, Dir) * (180.0 / Pi);
	}

	/** Bearing (degrees, [0, 360)) from one frame-local point to another, along the local horizon. */
	inline double BearingDeg(const DVec3& From, const DVec3& To)
	{
		return HeadingDeg(From, To - From);
	}

	/** Unit horizon direction for a compass heading (radians) at FrameLocalPos. */
	inline DVec3 DirectionForHeading(const DVec3& FrameLocalPos, double HeadingRadians)
	{
		const LocalBasis B = BasisAt(FrameLocalPos);
		return B.North * std::cos(HeadingRadians) + B.East * std::sin(HeadingRadians);
	}
} // namespace AV::Geo
