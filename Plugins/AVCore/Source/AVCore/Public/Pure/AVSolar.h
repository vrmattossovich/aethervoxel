// Copyright AetherVoxel. All rights reserved.
//
// AVSolar.h — where the star and the other bodies are in a body's sky, in pure double math.
//
// Day and night are not animated: they fall out of the frames. A body frame rotates with the
// body (AV::BodySpin) and orbits the star at the System origin (AV::CircularOrbit now, Kepler
// rails with WS6). So for a point P on or above the body, in frame-local axes:
//
//   s_system = normalize(StarPosition - P_system)        star direction, System axes
//   s_local  = Frame.DirectionFromParent(s_system)       same direction in the body's axes
//
// and the universal clock alone moves the sun across the sky. Everything below is a function of
// (frame states, position), so AVRender (sun light, stars), AVAudio (dawn chorus) and AVUI (local
// clock) agree on what time it is anywhere.
//
// Conventions: the spin axis is the body frame's +Z (BodySpin rotates body +Z into parent axes).
// Local solar time is 12:00 when the star crosses the meridian, 0:00 at local midnight.

#pragma once

#include "AVFrames.h"
#include "AVMath.h"

#include <cmath>

namespace AV::Solar
{
	/** Star at the System origin (single-star systems; binaries would pass their own position). */
	inline DVec3 StarDirectionLocal(const FrameState& BodyFrame, const DVec3& FrameLocalPos, const DVec3& StarSystemPos = DVec3{})
	{
		const DVec3 PSystem = BodyFrame.ToParent({FrameLocalPos, DVec3{}}).Position;
		const DVec3 ToStar = (StarSystemPos - PSystem).Normalized();
		return BodyFrame.DirectionFromParent(ToStar).Normalized();
	}

	/** Direction from a point in body A's frame to body B's centre, in A's frame-local axes. */
	inline DVec3 BodyDirectionLocal(const FrameState& A, const DVec3& FrameLocalPos, const FrameState& B)
	{
		const DVec3 PSystem = A.ToParent({FrameLocalPos, DVec3{}}).Position;
		return A.DirectionFromParent((B.Origin - PSystem).Normalized()).Normalized();
	}

	/** Elevation of a direction above the local horizon at FrameLocalPos (radians, -pi/2..pi/2). */
	inline double Elevation(const DVec3& FrameLocalPos, const DVec3& Direction)
	{
		const DVec3 Up = FrameLocalPos.Normalized();
		const double S = Dot(Up, Direction.Normalized());
		return std::asin(S < -1.0 ? -1.0 : (S > 1.0 ? 1.0 : S));
	}

	/**
	 * Local solar time in hours [0, 24) at FrameLocalPos, from the hour angle of the star about the
	 * spin axis (+Z). Undefined at the exact poles (returns 12 when the star is up there, else 0).
	 */
	inline double LocalSolarHours(const DVec3& FrameLocalPos, const DVec3& StarDirLocal)
	{
		const DVec3 Axis{0.0, 0.0, 1.0};
		const DVec3 Up = FrameLocalPos.Normalized();
		const DVec3 East = Cross(Axis, Up);
		const double EastLen = East.Length();
		if (EastLen < 1e-9)
		{
			return Dot(Up, StarDirLocal) > 0.0 ? 12.0 : 0.0;
		}
		const DVec3 E = East / EastLen; // direction of rotation at Up
		// Project both onto the equatorial plane so latitude does not skew the hour angle.
		const DVec3 Meridian = (Up - Axis * Dot(Up, Axis)).Normalized();
		const DVec3 S = StarDirLocal - Axis * Dot(StarDirLocal, Axis);
		// Hour angle H: 0 at noon, positive in the afternoon (star moved west).
		const double H = std::atan2(-Dot(S, E), Dot(S, Meridian));
		double Hours = 12.0 + H * (24.0 / TwoPi);
		Hours = std::fmod(Hours, 24.0);
		return Hours < 0.0 ? Hours + 24.0 : Hours;
	}

	/**
	 * Length of the solar day (noon to noon) from a body frame: spin rate about the axis minus the
	 * orbital mean motion about the star (prograde). Returns 0 for a non-rotating, tidally locked
	 * or degenerate case (the sun never moves).
	 */
	inline double SolarDaySeconds(const FrameState& BodyFrame, const DVec3& StarSystemPos = DVec3{})
	{
		const DVec3 Axis = BodyFrame.DirectionToParent({0.0, 0.0, 1.0});
		const double Spin = Dot(BodyFrame.AngularVelocity, Axis);
		const DVec3 R = BodyFrame.Origin - StarSystemPos;
		const double R2 = R.LengthSquared();
		const double Orbit = R2 > 0.0 ? Dot(Cross(R, BodyFrame.Velocity), Axis) / R2 : 0.0;
		const double Rate = Spin - Orbit;
		return std::fabs(Rate) > 1e-12 ? TwoPi / std::fabs(Rate) : 0.0;
	}

	/** Seconds until local solar time reaches TargetHours (always >= 0, less than a solar day). */
	inline double SecondsUntilLocalTime(double CurrentHours, double TargetHours, double SolarDay)
	{
		if (SolarDay <= 0.0)
		{
			return 0.0;
		}
		double Delta = std::fmod(TargetHours - CurrentHours, 24.0);
		if (Delta < 0.0)
		{
			Delta += 24.0;
		}
		return Delta / 24.0 * SolarDay;
	}

	/**
	 * Illuminated fraction of a body seen from the observer (0 new, 1 full):
	 * k = (1 + cos(phase angle)) / 2, phase angle between body->star and body->observer.
	 */
	inline double IlluminatedFraction(const DVec3& BodyToStar, const DVec3& BodyToObserver)
	{
		const double C = Dot(BodyToStar.Normalized(), BodyToObserver.Normalized());
		return 0.5 * (1.0 + C);
	}

	/**
	 * Daylight factor for a directional sun light: 1 above +UpperDeg elevation, 0 below -LowerDeg,
	 * smooth in between (the disc sets and the light fades through civil twilight while the
	 * atmosphere keeps scattering). Elevation in radians.
	 */
	inline double DaylightFactor(double ElevationRad, double UpperDeg = 3.0, double LowerDeg = 4.0)
	{
		const double Deg = ElevationRad * (180.0 / Pi);
		double T = (Deg + LowerDeg) / (UpperDeg + LowerDeg);
		T = T < 0.0 ? 0.0 : (T > 1.0 ? 1.0 : T);
		return T * T * (3.0 - 2.0 * T);
	}
	/**
	 * How far a shadow's edge jumps on flat ground when the sun turns by StepRad, as a share of the edge's own blur.
	 * An edge cast from height h lies at x = h / tan(e); the sun's width smears it over e +- SourceAngle / 2. Both the jump
	 * and the blur grow with 1 / sin^2(e), so their ratio is StepRad / SourceAngle at any height of the sun: long evening
	 * shadows jump further, but are blurred by the same factor, and one step size serves all day.
	 */
	inline double ShadowJumpPerBlur(double ElevationRad, double StepRad, double SourceAngleRad)
	{
		const auto Edge = [](double E) { return std::cos(E) / std::sin(E); };
		return (Edge(ElevationRad) - Edge(ElevationRad + StepRad)) / (Edge(ElevationRad - 0.5 * SourceAngleRad) - Edge(ElevationRad + 0.5 * SourceAngleRad));
	}
} // namespace AV::Solar
