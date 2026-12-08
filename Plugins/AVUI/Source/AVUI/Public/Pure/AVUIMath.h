// Copyright AetherVoxel. All rights reserved.
//
// AVUIMath.h — engine-independent geometry behind every AVUI instrument.
//
// The Slate widgets only turn these numbers into lines and text, so everything that can be wrong
// about an instrument (which way a tape scrolls, where the horizon sits at 30 degrees of bank,
// which wheel sector the stick points at, how big an orbit is drawn) is tested here without
// Unreal, by Tools-style CMake runner and by the AetherVoxel.UI.Math automation test.
//
// Screen convention used throughout: X right, Y DOWN (Slate), angles in degrees unless named Rad.

#pragma once

#include "Pure/AVMath.h"

#include <cmath>
#include <vector>

namespace AV::UI
{
	constexpr double DegToRad = AV::Pi / 180.0;
	constexpr double RadToDeg = 180.0 / AV::Pi;

	inline double Clamp(double V, double Lo, double Hi) { return V < Lo ? Lo : (V > Hi ? Hi : V); }

	/** [0, 360). */
	inline double Wrap360(double Deg)
	{
		double W = std::fmod(Deg, 360.0);
		if (W < 0.0) { W += 360.0; }
		return W >= 360.0 ? 0.0 : W;
	}

	/** Signed shortest difference A - B in (-180, 180]. */
	inline double AngleDiff(double A, double B)
	{
		double D = Wrap360(A - B);
		return D > 180.0 ? D - 360.0 : D;
	}

	/** Frame-rate independent exponential approach (time constant Tau seconds). */
	inline double Approach(double Current, double Target, double Dt, double Tau)
	{
		if (Tau <= 0.0) { return Target; }
		return Target + (Current - Target) * std::exp(-Dt / Tau);
	}

	// --- Moving tapes (speed, altitude, heading) ------------------------------------------------

	struct TapeTick
	{
		double Value = 0.0;
		/** Offset from the tape's centre, in pixels; positive = towards larger screen Y (down). */
		double OffsetPx = 0.0;
		bool bMajor = false;
	};

	/**
	 * Ticks of a vertical tape centred on Center: larger values are drawn ABOVE the centre (as on
	 * every real speed and altitude tape). PxPerUnit > 0. Ticks are multiples of MinorStep; every
	 * MajorEvery-th is major. Values below MinValue (e.g. negative airspeed) are skipped.
	 */
	inline void VerticalTapeTicks(double Center, double HalfHeightPx, double PxPerUnit, double MinorStep, int MajorEvery,
		double MinValue, std::vector<TapeTick>& Out)
	{
		Out.clear();
		if (PxPerUnit <= 0.0 || MinorStep <= 0.0 || MajorEvery < 1) { return; }
		const double HalfRange = HalfHeightPx / PxPerUnit;
		const double First = std::ceil((Center - HalfRange) / MinorStep);
		const double Last = std::floor((Center + HalfRange) / MinorStep);
		for (double K = First; K <= Last; K += 1.0)
		{
			const double V = K * MinorStep;
			if (V < MinValue - 1e-9) { continue; }
			TapeTick T;
			T.Value = V;
			T.OffsetPx = -(V - Center) * PxPerUnit;
			const double M = std::fmod(std::fabs(K), static_cast<double>(MajorEvery));
			T.bMajor = M < 0.5 || M > static_cast<double>(MajorEvery) - 0.5;
			Out.push_back(T);
		}
	}

	/** Pixel offset of a value on a vertical tape (negative = above the centre). */
	inline double VerticalTapeOffset(double Value, double Center, double PxPerUnit) { return -(Value - Center) * PxPerUnit; }

	/**
	 * Ticks of a horizontal heading tape centred on HeadingDeg; wraps through north. Offsets are
	 * positive to the RIGHT (east of the current heading). Values are 0..355.
	 */
	inline void HeadingTapeTicks(double HeadingDeg, double HalfWidthPx, double PxPerDeg, double MinorStepDeg, int MajorEvery,
		std::vector<TapeTick>& Out)
	{
		Out.clear();
		if (PxPerDeg <= 0.0 || MinorStepDeg <= 0.0 || MajorEvery < 1) { return; }
		const double HalfRange = HalfWidthPx / PxPerDeg;
		const double First = std::ceil((HeadingDeg - HalfRange) / MinorStepDeg);
		const double Last = std::floor((HeadingDeg + HalfRange) / MinorStepDeg);
		for (double K = First; K <= Last; K += 1.0)
		{
			const double Raw = K * MinorStepDeg;
			TapeTick T;
			T.Value = Wrap360(Raw);
			T.OffsetPx = (Raw - HeadingDeg) * PxPerDeg;
			const double M = std::fmod(std::fabs(K), static_cast<double>(MajorEvery));
			T.bMajor = M < 0.5 || M > static_cast<double>(MajorEvery) - 0.5;
			Out.push_back(T);
		}
	}

	/** Cardinal label for a heading tick ("N", "E", ...) or nullptr. */
	inline const char* CardinalLabel(double HeadingDeg)
	{
		const double H = Wrap360(HeadingDeg + 0.5);
		const int I = static_cast<int>(H);
		switch (I)
		{
		case 0: return "N";
		case 45: return "NE";
		case 90: return "E";
		case 135: return "SE";
		case 180: return "S";
		case 225: return "SW";
		case 270: return "W";
		case 315: return "NW";
		default: return nullptr;
		}
	}

	// --- Attitude indicator ------------------------------------------------------------------

	struct Vec2
	{
		double X = 0.0;
		double Y = 0.0;
	};

	/**
	 * Screen position (relative to the ADI centre, Y down) of a point on the attitude sphere:
	 * AlongPx along the horizon (right positive) on the pitch line LinePitchDeg, for an aircraft at
	 * PitchDeg (nose up positive) and RollDeg (right wing down positive). Nose up moves the horizon
	 * down; right roll rotates the world counter-clockwise on the screen.
	 */
	inline Vec2 AttitudePoint(double AlongPx, double LinePitchDeg, double PitchDeg, double RollDeg, double PxPerDeg)
	{
		const double Up = (LinePitchDeg - PitchDeg) * PxPerDeg; // above the boresight, unrotated
		const double R = RollDeg * DegToRad;
		const double C = std::cos(R);
		const double S = std::sin(R);
		// Unrotated: (AlongPx, -Up) in Y-down screen space. A right bank turns the world
		// counter-clockwise as the pilot sees it: the right end of the horizon rises (Y decreases).
		const double X0 = AlongPx;
		const double Y0 = -Up;
		return {X0 * C + Y0 * S, -X0 * S + Y0 * C};
	}

	/** Pitch ladder lines worth drawing: multiples of StepDeg within +-HalfSpanDeg of PitchDeg, inside [-90, 90]. */
	inline void PitchLadderLines(double PitchDeg, double HalfSpanDeg, double StepDeg, std::vector<double>& Out)
	{
		Out.clear();
		if (StepDeg <= 0.0) { return; }
		const double Lo = std::ceil((PitchDeg - HalfSpanDeg) / StepDeg);
		const double Hi = std::floor((PitchDeg + HalfSpanDeg) / StepDeg);
		for (double K = Lo; K <= Hi; K += 1.0)
		{
			const double P = K * StepDeg;
			if (P != 0.0 && P >= -90.0 && P <= 90.0) { Out.push_back(P); }
		}
	}

	// --- Vertical speed indicator -----------------------------------------------------------------

	/**
	 * Needle deflection -1..1 for a vertical speed (m/s), logarithmic like a real VSI: fine near zero,
	 * still readable at FullScale. Odd, monotonic, saturates at FullScale.
	 */
	inline double VsiDeflection(double Vs, double FullScale, double Knee = 5.0)
	{
		if (FullScale <= 0.0 || Knee <= 0.0) { return 0.0; }
		const double A = std::fabs(Vs) > FullScale ? FullScale : std::fabs(Vs);
		const double D = std::log1p(A / Knee) / std::log1p(FullScale / Knee);
		return Vs < 0.0 ? -D : D;
	}

	// --- Heading from frame-local vectors (matches AVFlight's ComputeHorizon) ---------------------

	/**
	 * Heading in degrees [0, 360) of Forward at frame-local Position: north is the frame +Z projected
	 * on the horizon (frame +X at the poles), east = Up x North.
	 */
	inline double HeadingDeg(const DVec3& Position, const DVec3& Forward)
	{
		const DVec3 Up = Position.Normalized();
		DVec3 North = DVec3{0.0, 0.0, 1.0} - Up * Up.Z;
		if (North.LengthSquared() < 1e-10) { North = DVec3{1.0, 0.0, 0.0} - Up * Up.X; }
		North = North.Normalized();
		const DVec3 East = Cross(Up, North);
		const double E = Dot(Forward, East);
		const double N = Dot(Forward, North);
		if (std::fabs(E) < 1e-12 && std::fabs(N) < 1e-12) { return 0.0; }
		return Wrap360(std::atan2(E, N) * RadToDeg);
	}

	/** Pitch of Forward above the local horizon at Position, degrees. */
	inline double ElevationDeg(const DVec3& Position, const DVec3& Forward)
	{
		const DVec3 Up = Position.Normalized();
		const double L = Forward.Length();
		if (L < 1e-12) { return 0.0; }
		return std::asin(Clamp(Dot(Forward, Up) / L, -1.0, 1.0)) * RadToDeg;
	}

	// --- Orbit plot -----------------------------------------------------------------------------

	struct OrbitPlot
	{
		bool bValid = false;
		bool bClosed = false;
		double SemiMajor = 0.0;    // m
		double SemiMinor = 0.0;    // m
		double Eccentricity = 0.0;
		double FocusOffset = 0.0;  // m, ellipse centre -> body centre along the apsis line (towards periapsis)
		double PxPerMetre = 0.0;   // scale that fits the drawing into the box
	};

	/**
	 * Orbit shape from apsis altitudes over a body of BodyRadius. ApoapsisAlt < 0 = escape: the plot
	 * then shows the periapsis arc only and scales to a few body radii. Fits the larger of the orbit
	 * and the body into a box BoxW x BoxH pixels with Margin pixels to spare.
	 */
	inline OrbitPlot FitOrbit(double PeriapsisAlt, double ApoapsisAlt, double BodyRadius, double BoxW, double BoxH, double Margin)
	{
		OrbitPlot P;
		if (BodyRadius <= 0.0 || BoxW <= 2.0 * Margin || BoxH <= 2.0 * Margin) { return P; }
		const double Rp = BodyRadius + PeriapsisAlt;
		const double AvailW = BoxW - 2.0 * Margin;
		const double AvailH = BoxH - 2.0 * Margin;
		if (ApoapsisAlt < 0.0 || Rp <= 0.0)
		{
			P.bValid = Rp > 0.0;
			P.bClosed = false;
			const double Extent = (Rp > BodyRadius ? Rp : BodyRadius) * 3.0;
			P.PxPerMetre = (AvailW < AvailH ? AvailW : AvailH) / (2.0 * Extent);
			return P;
		}
		const double Ra = BodyRadius + ApoapsisAlt;
		const double Hi = Ra > Rp ? Ra : Rp;
		const double Lo = Ra > Rp ? Rp : Ra;
		P.bValid = true;
		P.bClosed = true;
		P.SemiMajor = 0.5 * (Hi + Lo);
		P.Eccentricity = (Hi - Lo) / (Hi + Lo);
		P.SemiMinor = P.SemiMajor * std::sqrt(1.0 - P.Eccentricity * P.Eccentricity);
		P.FocusOffset = P.SemiMajor * P.Eccentricity;
		// Apsis line horizontal: width spans 2a; the body (centred at the focus) may poke out further.
		const double Width = 2.0 * (P.SemiMajor > BodyRadius + P.FocusOffset ? P.SemiMajor : BodyRadius + P.FocusOffset);
		const double Height = 2.0 * (P.SemiMinor > BodyRadius ? P.SemiMinor : BodyRadius);
		const double Sx = AvailW / Width;
		const double Sy = AvailH / Height;
		P.PxPerMetre = Sx < Sy ? Sx : Sy;
		return P;
	}

	/** Point on the ellipse at true anomaly Nu (rad), relative to the BODY centre, apsis line along +X (periapsis at +X). */
	inline Vec2 OrbitPoint(const OrbitPlot& P, double Nu)
	{
		const double E = P.Eccentricity;
		const double Rp = P.SemiMajor * (1.0 - E);
		const double R = Rp * (1.0 + E) / (1.0 + E * std::cos(Nu));
		return {R * std::cos(Nu), -R * std::sin(Nu)};
	}

	/**
	 * True anomaly (rad, 0 = periapsis) of a vehicle at distance Radius from the body centre on the
	 * plotted ellipse: ascending (climbing) puts it on 0..pi, descending on pi..2pi. Clamped, so a
	 * radius just outside [rp, ra] from rounding sits on the nearest apsis.
	 */
	inline double TrueAnomalyAtRadius(const OrbitPlot& P, double Radius, bool bAscending)
	{
		if (!P.bClosed || P.Eccentricity < 1e-9 || Radius <= 0.0) { return 0.0; }
		const double E = P.Eccentricity;
		const double Semi = P.SemiMajor * (1.0 - E * E);
		const double C = Clamp((Semi / Radius - 1.0) / E, -1.0, 1.0);
		const double Nu = std::acos(C);
		return bAscending ? Nu : 2.0 * AV::Pi - Nu;
	}

	// --- Radio wheel ------------------------------------------------------------------------------

	/**
	 * Which of NumSectors pie sectors a pointer offset (X right, Y DOWN, any units) selects.
	 * Sector 0 is centred straight up; sectors run clockwise. -1 inside the dead zone.
	 */
	inline int WheelSector(double X, double Y, int NumSectors, double DeadZone)
	{
		if (NumSectors <= 0) { return -1; }
		const double R = std::sqrt(X * X + Y * Y);
		if (R <= DeadZone) { return -1; }
		const double Ang = Wrap360(std::atan2(X, -Y) * RadToDeg); // 0 = up, clockwise
		const double Span = 360.0 / static_cast<double>(NumSectors);
		int S = static_cast<int>(std::floor(Wrap360(Ang + 0.5 * Span) / Span));
		if (S >= NumSectors) { S = 0; }
		return S;
	}

	/** Centre angle (deg, 0 = up, clockwise) of a wheel sector. */
	inline double WheelSectorCenterDeg(int Sector, int NumSectors)
	{
		return NumSectors > 0 ? 360.0 * static_cast<double>(Sector) / static_cast<double>(NumSectors) : 0.0;
	}

	/** Virtual pointer for a wheel driven by relative mouse motion: clamps to Radius. */
	struct WheelPointer
	{
		double X = 0.0;
		double Y = 0.0;

		void Add(double Dx, double Dy, double Radius)
		{
			X += Dx;
			Y += Dy;
			const double R = std::sqrt(X * X + Y * Y);
			if (R > Radius && R > 0.0)
			{
				X *= Radius / R;
				Y *= Radius / R;
			}
		}

		void Reset() { X = Y = 0.0; }
	};

	/** Lit bars (0..Bars) for a 0..1 signal; any signal above zero lights one bar. */
	inline int SignalBars(double Signal01, int Bars)
	{
		if (Bars <= 0 || Signal01 <= 0.0) { return 0; }
		const int N = static_cast<int>(std::ceil(Clamp(Signal01, 0.0, 1.0) * static_cast<double>(Bars) - 1e-9));
		return N < 1 ? 1 : (N > Bars ? Bars : N);
	}

	/** 0..1 alpha of a toast shown at ShownAt (seconds), visible for Hold, fading over Fade. */
	inline double ToastAlpha(double Now, double ShownAt, double Hold, double Fade)
	{
		const double T = Now - ShownAt;
		if (T < 0.0) { return 0.0; }
		if (T <= Hold) { return 1.0; }
		if (Fade <= 0.0) { return 0.0; }
		return Clamp(1.0 - (T - Hold) / Fade, 0.0, 1.0);
	}
}
