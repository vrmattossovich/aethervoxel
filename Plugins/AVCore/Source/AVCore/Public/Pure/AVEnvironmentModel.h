// Copyright AetherVoxel. All rights reserved.
//
// AVEnvironmentModel.h — analytic environment for one body, in its frame-local coordinates.
//
// Gravity is a per-planet design value (surface g) falling off with inverse square, so a
// 500 km world can still have 1 g. Air density is exponential with a scale height. This is
// the reference model the IEnvironmentQuery stub uses; weather adds local perturbations later.
//
// Deep atmospheres (gas giants, bDeepAtmosphere): there is no ground at the datum radius (the
// 1-bar-like cloud deck), so the air continues downward as a dry adiabat in hydrostatic balance:
//
//   T(d) = T0 + Γ d,          Γ = g0 / cp,  cp = γ R / (γ - 1),  R = P0 / (ρ0 T0)
//   P(d) = P0 (T / T0)^(γ/(γ-1))        ρ(d) = ρ0 (T / T0)^(1/(γ-1))
//
// d is the depth below the datum. This polytrope satisfies dP/dd = ρ g0 and P = ρ R T exactly
// (tested), so pressure, density and temperature rise together and without bound: on the
// CloudGiant (P0 160 kPa, T0 165 K, g 11) 20 bar is ~34 km down at 340 K, 200 bar ~94 km at 655 K.
// g0 is held constant through the layer (inverse-square gravity would add ~8 % at 100 km on a
// 2,400 km giant), which keeps the closed form and errs on the gentle side.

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
		/** Gas giant: no ground at Radius, the air continues below it as a dry adiabat (see above). */
		bool bDeepAtmosphere = false;
		double HeatCapacityRatio = 1.4;    // γ (1.4 for H2- or N2-dominated air)

		/** Specific gas constant R = P0 / (ρ0 T0), J/(kg K); 0 when airless. */
		double SpecificGasConstant() const
		{
			return (SeaLevelDensity > 0.0 && SeaLevelTemperature > 0.0) ? SeaLevelPressure / (SeaLevelDensity * SeaLevelTemperature) : 0.0;
		}

		/** Dry adiabatic lapse rate g0 / cp, K/m (the temperature gradient below a deep-atmosphere datum). */
		double AdiabaticLapseRate() const
		{
			const double Rs = SpecificGasConstant();
			const double Gamma = HeatCapacityRatio > 1.0001 ? HeatCapacityRatio : 1.0001;
			return Rs > 0.0 ? SurfaceGravity * (Gamma - 1.0) / (Gamma * Rs) : 0.0;
		}

		/** Metres below the datum radius (0 above it). */
		double Depth(const DVec3& FramePos) const
		{
			const double H = Altitude(FramePos);
			return H < 0.0 ? -H : 0.0;
		}

		/** T / T0 below a deep-atmosphere datum (1 elsewhere). */
		double DeepTemperatureRatio(const DVec3& FramePos) const
		{
			if (!bDeepAtmosphere || SeaLevelTemperature <= 0.0)
			{
				return 1.0;
			}
			return 1.0 + AdiabaticLapseRate() * Depth(FramePos) / SeaLevelTemperature;
		}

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
			if (H < 0.0 && bDeepAtmosphere)
			{
				const double Gamma = HeatCapacityRatio > 1.0001 ? HeatCapacityRatio : 1.0001;
				return SeaLevelDensity * std::pow(DeepTemperatureRatio(FramePos), 1.0 / (Gamma - 1.0));
			}
			return SeaLevelDensity * std::exp(-(H > 0.0 ? H : 0.0) / ScaleHeight);
		}

		double Pressure(const DVec3& FramePos) const
		{
			if (SeaLevelDensity <= 0.0)
			{
				return 0.0;
			}
			if (bDeepAtmosphere && Altitude(FramePos) < 0.0)
			{
				const double Gamma = HeatCapacityRatio > 1.0001 ? HeatCapacityRatio : 1.0001;
				return SeaLevelPressure * std::pow(DeepTemperatureRatio(FramePos), Gamma / (Gamma - 1.0));
			}
			return SeaLevelPressure * (AirDensity(FramePos) / SeaLevelDensity);
		}

		double Temperature(const DVec3& FramePos) const
		{
			const double H = Altitude(FramePos);
			if (H < 0.0 && bDeepAtmosphere)
			{
				return SeaLevelTemperature * DeepTemperatureRatio(FramePos);
			}
			// A datum colder than the tropopause (gas giants' cloud decks) stays isothermal aloft
			// instead of being "warmed" to the tropopause value.
			const double Floor = SeaLevelTemperature < TropopauseTemperature ? SeaLevelTemperature : TropopauseTemperature;
			const double T = SeaLevelTemperature - LapseRate * (H > 0.0 ? H : 0.0);
			return T > Floor ? T : Floor;
		}
	};
} // namespace AV
