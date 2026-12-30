// Copyright AetherVoxel. All rights reserved.
//
// AVPGCrags.h — what weather does to a mountain between 300 m and 20 m.
//
// A terrain map ends at its texels (some 380 m) and the ridges between them at 200 m. Below that a mountain was a smooth
// dome: relief at 50 m was a third of that at 400 m. Real slopes are cut at every scale, and the cuts have a direction:
//
//   gullies  run down the fall line, with sharp ribs between them. Each size follows the slope that the larger ones have
//            left, so small gullies run into large ones.
//   beds     hard layers of the rock stand out as bands of cliff over ledges, tilted and folded, here and not there
//
// Gully noise: every corner of a lattice cell carries waves whose crests run down the slope, with a phase of its own; the
// eight are blended and the blend's phase is taken. Where neighbours disagree a crest ends or splits, as ribs do.
//
// Pure C++17; + - * / and sqrt only (determinism contract of AVPGNoise.h).

#pragma once

#include "AVPGNoise.h"

#include <cmath>
#include <cstdint>

namespace AV::PlanetGen::Crags
{
	constexpr double Spacing = 270.0; // m from rib to rib of the largest gullies
	constexpr int32_t Sizes = 4;      // each less than half as wide as the one before
	constexpr double Shrink = 0.45;
	constexpr double Band = 58.0;     // m from cliff to cliff
	constexpr double Tilt = 230.0;    // m the beds rise and fall in their folds

	/** Highest and lowest the shapes here can reach over the ground that was there, m. */
	constexpr double Most(double Gullies, double Beds) { return 1.3 * Gullies * Spacing / (1.0 - Shrink) + Beds * Band; }

	/** Sine and cosine of a whole turn times T; within 1e-4. No branches: the quadrant is random, and it is asked for in eights. */
	inline void Turn(double T, double& OutSin, double& OutCos)
	{
		const double Q = FastFloor(2.0 * T + 0.5);
		const double X = (T - 0.5 * Q) * 6.28318530717958647692, Z = X * X; // within a quarter of a turn
		const double Sign = 1.0 - 2.0 * (Q - 2.0 * FastFloor(0.5 * Q));
		OutSin = Sign * X * (1.0 + Z * (-1.0 / 6.0 + Z * (1.0 / 120.0 + Z * (-1.0 / 5040.0 + Z / 362880.0))));
		OutCos = Sign * (1.0 + Z * (-0.5 + Z * (1.0 / 24.0 + Z * (-1.0 / 720.0 + Z / 40320.0))));
	}

	/** Waves of length Wave across Across (unit, level): 1 on the crests, -1 between them. */
	inline NoiseSample Waves(uint64_t Seed, const DVec3& Q, const DVec3& Across, double Wave)
	{
		const double Cell = 1.5 * Wave;
		int64_t X, Y, Z;
		const double F[3] = {Detail::FloorToInt(Q.X / Cell, X), Detail::FloorToInt(Q.Y / Cell, Y), Detail::FloorToInt(Q.Z / Cell, Z)};
		double B[3][2], D[3];
		for (int32_t A = 0; A < 3; ++A)
		{
			B[A][1] = F[A] * F[A] * (3.0 - 2.0 * F[A]);
			B[A][0] = 1.0 - B[A][1];
			D[A] = 6.0 * F[A] * (1.0 - F[A]) / Cell;
		}
		const double A0 = (F[0] * Across.X + F[1] * Across.Y + F[2] * Across.Z) * 1.5;
		double Sn[8], Cs[8];
		for (int32_t K = 0; K < 8; ++K)
		{
			const int32_t I = K & 1, J = (K >> 1) & 1, L = K >> 2;
			Turn(A0 - (I * Across.X + J * Across.Y + L * Across.Z) * 1.5 + HashToUnit(CornerHash(Seed, X + I, Y + J, Z + L)), Sn[K], Cs[K]);
		}
		double C = 0.0, S = 0.0;
		DVec3 GC{}, GS{};
		auto Blend = [&](const double* V, double& Value, DVec3& Gradient)
		{
			const double X0 = V[0] * B[0][0] + V[1] * B[0][1], X1 = V[2] * B[0][0] + V[3] * B[0][1];
			const double X2 = V[4] * B[0][0] + V[5] * B[0][1], X3 = V[6] * B[0][0] + V[7] * B[0][1];
			const double Y0 = X0 * B[1][0] + X1 * B[1][1], Y1 = X2 * B[1][0] + X3 * B[1][1];
			Value = Y0 * B[2][0] + Y1 * B[2][1];
			Gradient.X = D[0] * (((V[1] - V[0]) * B[1][0] + (V[3] - V[2]) * B[1][1]) * B[2][0] + ((V[5] - V[4]) * B[1][0] + (V[7] - V[6]) * B[1][1]) * B[2][1]);
			Gradient.Y = D[1] * ((X1 - X0) * B[2][0] + (X3 - X2) * B[2][1]);
			Gradient.Z = D[2] * (Y1 - Y0);
		};
		Blend(Cs, C, GC);
		Blend(Sn, S, GS);
		const double K = 6.28318530717958647692 / Wave;
		GC = GC - Across * (S * K);
		GS += Across * (C * K);
		// The blend's phase, without its strength; where the corners cancel the wave dies away instead of turning on the spot.
		constexpr double Weak = 0.06;
		const double L2 = C * C + S * S + Weak, Inv = 1.0 / std::sqrt(L2), Inv3 = Inv / L2;
		NoiseSample Out;
		Out.Value = C * Inv;
		Out.Gradient = GC * ((S * S + Weak) * Inv3) - GS * (C * S * Inv3);
		return Out;
	}

	/**
	 * Adds gullies and beds to the ground H with gradient G. Share: of the whole effect. Rugged: local relief of the map, m.
	 * Slope: gradient of the ground's large shapes, which is the same at every LOD: the fall line is taken from it.
	 */
	inline void Add(double Gullies, double Beds, double Share, double Rugged, uint64_t Seed, const DVec3& Dir, const DVec3& Q, double MinWave, const DVec3& Slope,
		double& H, DVec3& G)
	{
		if (Rugged <= 55.0 || H <= 15.0 || MinWave >= Spacing)
		{
			return;
		}
		// The gradients of these shares are neglected: they change over a kilometre.
		const double Wild = Share * SmoothStep(55.0, 240.0, Rugged) * SmoothStep(15.0, 90.0, H);
		DVec3 Fall = Slope - Dir * Dot(Slope, Dir);
		const double Steep = Fall.Length();
		if (Steep <= 0.08)
		{
			return; // valley floors, plateaus, and the crest itself
		}
		const double Cut = Wild * Gullies * SmoothStep(0.08, 0.75, Steep);
		double Wave = Spacing, Less = 1.0; // small gullies are shallower for their width
		for (int32_t I = 0; I < Sizes && Wave > MinWave; ++I, Wave *= Shrink, Less *= 0.8)
		{
			const double Len = Fall.Length();
			if (Len <= 0.04)
			{
				break;
			}
			const double Fade = Saturate(Wave / MinWave - 1.0) * SmoothStep(0.04, 0.2, Len);
			const NoiseSample N = Waves(SubSeed(Seed, 0x6A11ull + static_cast<uint64_t>(I)), Q, Cross(Dir, Fall) / Len, Wave);
			// Sharp ribs, rounded gullies: the wave folded so that its crest is a corner.
			constexpr double Round = 0.004;
			const double Root = std::sqrt(0.5 * (1.0 - N.Value) + Round);
			const double Deep = Cut * Wave * Fade * Less;
			H += Deep * (0.62 - Root);
			const DVec3 GN = N.Gradient * (0.25 / Root);
			G += GN * Deep;
			// The next size runs down the sides of this one. Its smooth wave, not the corner: that would tear the small gullies.
			Fall = Fall + N.Gradient * (0.45 * Deep);
			Fall = Fall - Dir * Dot(Fall, Dir);
		}
		const double Amount = Beds * Wild * SmoothStep(0.3, 0.8, Steep) * Saturate(0.5 * Band / MinWave - 1.0);
		if (Amount > 0.0)
		{
			const NoiseLayer Folds{NoiseKind::Fbm, 900.0, 3, 2.0, 0.5, 0.0, 0xBED5ull}, Shown{NoiseKind::Fbm, 330.0, 2, 2.2, 0.55, 0.0, 0x5E05ull};
			const NoiseSample Show = EvalLayer(Shown, Seed, Q, MinWave);
			double DShow = 0.0;
			const double Shows = SmoothStep(-0.05, 0.3, Show.Value, &DShow);
			if (Shows > 0.0)
			{
				const NoiseSample Fold = EvalLayer(Folds, Seed, Q, MinWave);
				// No two layers are equally hard: a few make cliffs, most a mere step. Even bands look like terraces dug by hand.
				const double X = (H + Tilt * Fold.Value) / Band, Bed = FastFloor(X), F = X - Bed;
				const uint64_t Draw = CornerHash(SubSeed(Seed, 0xBED6ull), static_cast<int64_t>(Bed), 0, 0);
				const double Hard = HashToUnit(Draw), Foot = 0.1 + 0.45 * HashToUnit(SubSeed(Draw, 1));
				double DStep = 0.0;
				const double Step = SmoothStep(Foot, Foot + 0.45, F, &DStep), Stand = Amount * Hard * Hard;
				H += Stand * Shows * Band * (Step - F);
				G = G + (G + Fold.Gradient * Tilt) * (Stand * Shows * (DStep - 1.0)) + Show.Gradient * (Stand * DShow * Band * (Step - F));
			}
		}
	}
} // namespace AV::PlanetGen::Crags
