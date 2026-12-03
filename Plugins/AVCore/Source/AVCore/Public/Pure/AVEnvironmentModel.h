// Copyright AetherVoxel. All rights reserved.
//
// AVEnvironmentModel.h — analytic environment for one body, in its frame-local coordinates.
//
// Gravity is a per-planet design value (surface g) falling off with inverse square, so a
// 500 km world can still have 1 g. Air density is exponential with a scale height. This is
// the reference model the IEnvironmentQuery stub uses; weather adds local perturbations later.

#pragma once

#include "AVMath.h"

namespace AV
{
	struct BodyEnvironmentModel
	{
		double Radius = 500000.0;          // m, mean surface radius
		double SurfaceGravity = 9.81;      // m/s^2
		double SeaLevelDensity = 1.225;    // kg/m^3; 0 for airless bodies
		double ScaleHeight = 8500.0;       // m
		double SeaLevelPressure = 101325.0;// Pa
		double SeaLevelTemperature = 288.15;// K
		double LapseRate = 0.0065;         // K/m, clamped at TropopauseTemperature
		double TropopauseTemperature = 216.65; // K

		double Altitude(const DVec3& FramePos) const { return FramePos.Length() - Radius; }

		/** Gravity acceleration vector (points toward the body centre). */
		DVec3 Gravity(const DVec3& FramePos) const
		{
			const double R2 = FramePos.LengthSquared();
			if (R2 <= 1e-6)
			{
				return {};
			}
			const double G = SurfaceGravity * (Radius * Radius) / R2;
			return FramePos.Normalized() * -G;
		}

		double AirDensity(const DVec3& FramePos) const
		{
			if (SeaLevelDensity <= 0.0)
			{
				return 0.0;
			}
			const double H = Altitude(FramePos);
			return SeaLevelDensity * std::exp(-(H > 0.0 ? H : 0.0) / ScaleHeight);
		}

		double Pressure(const DVec3& FramePos) const
		{
			return SeaLevelDensity > 0.0 ? SeaLevelPressure * (AirDensity(FramePos) / SeaLevelDensity) : 0.0;
		}

		double Temperature(const DVec3& FramePos) const
		{
			const double H = Altitude(FramePos);
			const double T = SeaLevelTemperature - LapseRate * (H > 0.0 ? H : 0.0);
			return T > TropopauseTemperature ? T : TropopauseTemperature;
		}
	};
} // namespace AV
