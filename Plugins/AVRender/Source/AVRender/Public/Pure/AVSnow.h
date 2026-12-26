// Copyright AetherVoxel. All rights reserved.
//
// AVSnow.h — loose snow: how fast it builds up, when the wind lifts it, and how a drift layer follows
// the ground around the camera. Pure C++17, tested in CI (Plugins/AVRender/Tests). Design: Docs/Snow.md.
//
//   Build-up   the weather's snow cover (0..1) is a depth: FullCoverDepth at 1. The same metres per
//              second fill footprints (Pure/AVSurfaceTrails.h), so a print closes as the ground fills.
//   Drifting   above a threshold wind, grains leave the surface and stream over it in a layer whose
//              density falls off with height (UAVBlowingSnowSubsystem, M_AVBlowingSnow, terrain streaks).
//   Profile    the layer is drawn on rings around the camera. Up is away from the planet's centre and
//              the ground is never flat, so each ring follows a smooth curve through sampled heights.

#pragma once

#include <algorithm>
#include <cmath>

namespace AV::Render::Snow
{
	/** Weather snow cover 1 lies this deep on flat ground, metres. */
	constexpr double FullCoverDepth = 0.25;
	/** Seconds of the heaviest snowfall (intensity 1) from bare ground to full cover. */
	constexpr double FullCoverSeconds = 900.0;
	/** Metres of loose snow per second at intensity 1. */
	constexpr double FallRate = FullCoverDepth / FullCoverSeconds;

	inline double Sat(double X) { return X < 0.0 ? 0.0 : (X > 1.0 ? 1.0 : X); }

	/** 10 m wind that starts to move loose snow, m/s. Thin air needs a stronger wind; no air, never. */
	inline double DriftThreshold(double DensityRatio) { return DensityRatio > 1e-3 ? 5.0 / std::sqrt(DensityRatio) : 1e30; }

	/** How loose the surface is: cold snow drifts, snow near melting sticks. */
	inline double Looseness(double TemperatureC) { return Sat((0.5 - TemperatureC) / 3.5); }

	/**
	 * Drifting snow, 0 (none) .. 1 (a ground blizzard). Transport grows with the cube of the wind and
	 * needs snow to lift: a dusting runs out, 5 cm supplies a storm.
	 */
	inline double DriftAmount(double SnowDepthM, double WindMs, double DensityRatio, double TemperatureC)
	{
		const double Ut = DriftThreshold(DensityRatio);
		if (WindMs <= Ut || SnowDepthM <= 0.0)
		{
			return 0.0;
		}
		const double X = WindMs / Ut;
		return Sat((X * X * X - 1.0) / 18.0) * Sat(SnowDepthM / 0.05) * Looseness(TemperatureC);
	}

	/** Height at which the drift layer has thinned to 37 %, metres: ankle deep at first, over the head in a storm. */
	inline double DriftHeight(double Amount) { return 0.10 + 0.75 * Sat(Amount); }

	/** Grains stream at a good half of the 10 m wind (the wind is slower near the ground). */
	inline double DriftSpeed(double WindMs) { return 0.55 * (WindMs > 0.0 ? WindMs : 0.0); }

	/** Ground height around a ring, metres: a constant and two harmonics of the azimuth. */
	struct RingProfile
	{
		double A0 = 0.0, A1 = 0.0, B1 = 0.0, A2 = 0.0, B2 = 0.0;

		double At(double Azimuth) const
		{
			return A0 + A1 * std::cos(Azimuth) + B1 * std::sin(Azimuth) + A2 * std::cos(2.0 * Azimuth) + B2 * std::sin(2.0 * Azimuth);
		}

		/** Ease toward another profile, so a newly sampled bump never pops. */
		void Toward(const RingProfile& T, double K)
		{
			A0 += (T.A0 - A0) * K;
			A1 += (T.A1 - A1) * K;
			B1 += (T.B1 - B1) * K;
			A2 += (T.A2 - A2) * K;
			B2 += (T.B2 - B2) * K;
		}
	};

	constexpr int RingSamples = 8;

	/** Least-squares fit to heights at azimuths k x 45 degrees (a discrete Fourier sum, exact for a slope). */
	inline RingProfile FitRing(const double (&Height)[RingSamples])
	{
		RingProfile R;
		for (int K = 0; K < RingSamples; ++K)
		{
			const double A = 6.283185307179586 * K / RingSamples;
			R.A0 += Height[K] / RingSamples;
			R.A1 += Height[K] * std::cos(A) * 2.0 / RingSamples;
			R.B1 += Height[K] * std::sin(A) * 2.0 / RingSamples;
			R.A2 += Height[K] * std::cos(2.0 * A) * 2.0 / RingSamples;
			R.B2 += Height[K] * std::sin(2.0 * A) * 2.0 / RingSamples;
		}
		return R;
	}

	/** Shader noise repeats every this many metres, so the stream offset can wrap without a jump. */
	constexpr double StreamPeriod = 512.0;

	inline double WrapStream(double X)
	{
		const double R = X - StreamPeriod * std::floor(X / StreamPeriod);
		return R < StreamPeriod ? R : 0.0;
	}

	/**
	 * Furrow a leg drags between two prints of the same foot, metres: nothing in a dusting, then a
	 * growing share of the snow above the ankle.
	 */
	inline double LegFurrowDepth(double SnowDepthM) { return 0.6 * std::max(0.0, SnowDepthM - 0.10); }
} // namespace AV::Render::Snow
