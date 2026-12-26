// Copyright AetherVoxel. All rights reserved.
//
// AVPGEcology.h — the fields that decide what covers the ground: soil moisture, canopy, light, turf.
//
// They are evaluated once per ground node (PlanetGenerator::QuerySurface) and interpolated like the
// height, so the terrain material, the plants and anything that asks later read the same values:
// grass texture lies where grass grows because one number makes both.
//
//   soil    climate moisture, wet and dry pockets, wetter in hollows and up a lake's bank, drier on
//           slopes and on those that face the equator
//   open    0 under closed forest .. 1 in the middle of a glade
//   canopy  1 - exp(-crown area per ground area) of the biome's trees, opened by the glades
//   light   1 - canopy
//   cover   turf plants that really grow here / what it takes to hide the ground
//
// Every relation is a smooth ramp; nothing switches at a threshold. Two biomes are mixed by their
// blend weight. Pure C++17, + - * / and sqrt only (determinism contract of AVPGNoise.h).

#pragma once

#include "AVPGArchetype.h"
#include "AVPGNoise.h"

namespace AV::PlanetGen::Ecology
{
	/** Half width of the soft edge of a light or soil band. */
	constexpr double BandEdge = 0.14;

	/** 1 inside [Lo, Hi], falling to 0 over 2 * BandEdge round each limit. A limit at 0 or 1 is open. */
	inline double Band(double X, double Lo, double Hi)
	{
		const double Up = Lo <= 0.0 ? 1.0 : SmoothStep(Lo - BandEdge, Lo + BandEdge, X);
		const double Down = Hi >= 1.0 ? 1.0 : 1.0 - SmoothStep(Hi - BandEdge, Hi + BandEdge, X);
		return Up * Down;
	}

	/** Plants thin out over the steepest third of the slopes they stand on. */
	inline double SlopeFactor(double Slope, double MaxSlope)
	{
		return MaxSlope > 0.0 ? 1.0 - SmoothStep(0.65 * MaxSlope, MaxSlope, Slope) : 0.0;
	}

	/** Share of the canopy closed by crowns covering CrownPerGround of the ground: 1 - exp(-x), without libm. */
	inline double Canopy(double CrownPerGround)
	{
		const double X = CrownPerGround;
		return 1.0 - 1.0 / (1.0 + X * (1.0 + X * (0.5 + X * (1.0 / 6.0))));
	}

	/** 0..1: how open the canopy is. Where a voxel is wider than a glade, the average. */
	inline double Openness(const EcologyDef& E, uint64_t Seed, const DVec3& Q, double MinWave)
	{
		const double Seen = Saturate(E.Glades.Wavelength / (MinWave > 1e-6 ? MinWave : 1e-6) - 1.0);
		if (Seen <= 0.0)
		{
			return E.GladeShare;
		}
		const double N = EvalLayer(E.Glades, Seed, Q, MinWave).Value;
		const double Cut = (0.5 - E.GladeShare) * 0.7;
		return Lerp(E.GladeShare, SmoothStep(Cut - 0.16, Cut + 0.16, N), Seen);
	}

	/** Share of a biome's trees that stand at a point this open. */
	inline double TreeSurvival(const EcologyDef& E, double Open) { return Lerp(1.0, E.GladeTrees, Open); }

	/** Crown area per ground area of a biome's trees where nothing opens the canopy. */
	inline double CrownPerGround(const BiomeDef& B)
	{
		double Sum = 0.0;
		for (const VegetationEntry& V : B.Vegetation)
		{
			Sum += IsAquatic(V) ? 0.0 : V.DensityPer100m2 * CrownArea(V) / 100.0;
		}
		return Sum;
	}

	/** 0..1 of an entry's density that its niche allows. Trees follow the glades, the rest light and soil. */
	inline double Niche(const EcologyDef& E, const VegetationEntry& V, double Open, double Light, double Soil, double Slope)
	{
		const double S = SlopeFactor(Slope, V.MaxSlope) * Band(Soil, V.MinSoil, V.MaxSoil);
		return V.Kind == VegetationKind::Tree ? S * TreeSurvival(E, Open) : S * Band(Light, V.MinLight, V.MaxLight);
	}

	/** Turf of one biome at a point, 0..1. */
	inline double Turf(const EcologyDef& E, const BiomeDef& B, double Open, double Light, double Soil, double Slope, double Height, double TempC)
	{
		double Sum = 0.0;
		for (const VegetationEntry& V : B.Vegetation)
		{
			if (V.bTurf && Height >= V.MinAltitude && Height <= V.MaxAltitude && TempC >= V.MinTempC && TempC <= V.MaxTempC)
			{
				Sum += V.DensityPer100m2 * Niche(E, V, Open, Light, Soil, Slope);
			}
		}
		// Rises straight, then levels off: the last tufts stand among others.
		const double X = Sum / B.CoverDensity;
		return X >= 2.0 ? 1.0 : X - 0.25 * X * X;
	}
} // namespace AV::PlanetGen::Ecology
