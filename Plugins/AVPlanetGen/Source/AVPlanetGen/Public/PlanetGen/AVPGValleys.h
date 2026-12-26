// Copyright AetherVoxel. All rights reserved.
//
// AVPGValleys.h — alpine valleys: the shape of one site.
//
// Seen from above, U runs up the valley from the lake's centre and V across it:
//
//      peaks   peaks                height over the lake along U
//     \\  hanging  //                                     ____ headwall, peaks
//      \\ valley //                              _______/
//       |  steps |                        ____|   step 3
//       |  LAKE  |                  _____|  step 2
//       |        |         ~~lake~~|  step 1
//        \\ open //
//
//   floor    level by the lake, then rock steps with the stream falling over them, then a hanging valley
//   walls    rise with the distance to the floor, steep and banded, into ridged peaks
//   edge     beyond half the reach all of it fades into the land that was there
//
// Pure C++17; + - * / and sqrt only (determinism contract of AVPGNoise.h).

#pragma once

#include "AVPGNoise.h"

#include <cstdint>

namespace AV::PlanetGen
{
	/** A validated valley (see ValleyDef). Pure function of (seed, archetype, valley cell). */
	struct ValleySite
	{
		bool bValid = false;
		bool bFrozen = false;
		uint64_t Id = 0;
		DVec3 Centre;             // lake centre on the reference sphere, frame-local metres
		DVec3 Axis;               // unit tangent, up the valley
		DVec3 Side;               // unit tangent, across it
		double Level = 0.0;       // lake surface, m above the mean radius
		double LakeRadius = 0.0;
		double LakeDepth = 0.0;
		double Walls = 0.0;       // m from the floor to the shoulders of the peaks
		double HeadEnd = 0.0;     // U where the hanging valley meets the headwall
		static constexpr int32_t NumSteps = 3;
		double StepU[NumSteps] = {};    // foot of each fall
		double StepDrop[NumSteps] = {}; // m
		double StreamHalfWidth = 2.2;
		double WaterDepth = 0.3;
	};

	/** One point of a stream's surface. */
	struct StreamPoint
	{
		DVec3 Up;             // unit direction
		double Height = 0.0;  // water surface, m above the mean radius
		double HalfWidth = 0.0;
		bool bFalling = false; // from the point before to this one
	};

	namespace Valleys
	{
		constexpr double LakeBank = 0.15;    // bank width, lake radii
		constexpr double HighestWall = 1.35; // of ValleySite::Walls

		struct Shape
		{
			double Height = 0.0;
			DVec3 Gradient;
			double Weight = 0.0; // share of this shape against the land around
			DVec3 WeightGradient;
			double Peak = 0.0;   // 0 on the floor, 1 on the peaks
			double Calm = 0.0;   // levelled floor: little small relief
			double Stream = 0.0; // stream bed
			DVec3 StreamGradient;
			double Bed = 0.0;
			DVec3 BedGradient;
		};

		inline void PlaceFalls(ValleySite& S, double Total, uint64_t H)
		{
			const double A = 0.3 + 0.2 * HashToUnit(Mix64(H ^ 0xA1)), B = 0.25 + 0.15 * HashToUnit(Mix64(H ^ 0xA2));
			S.StepDrop[0] = Total * A;
			S.StepDrop[1] = Total * B;
			S.StepDrop[2] = Total * (1.0 - A - B);
			S.StepU[0] = S.LakeRadius * (1.0 + LakeBank) + 8.0;
			S.StepU[1] = S.StepU[0] + 30.0 + 45.0 * HashToUnit(Mix64(H ^ 0xA3));
			S.StepU[2] = S.StepU[1] + 45.0 + 70.0 * HashToUnit(Mix64(H ^ 0xA4));
			S.HeadEnd = S.StepU[2] + 650.0;
			S.StreamHalfWidth = 1.8 + 1.4 * HashToUnit(Mix64(H ^ 0xA5));
		}

		/** V of the stream at U. */
		inline double StreamOffset(const ValleySite& S, uint64_t Seed, double U)
		{
			const NoiseLayer Bends{NoiseKind::Fbm, 160.0, 2, 2.0, 0.5, 0.0, 0x57E4ull};
			return 22.0 * EvalLayer(Bends, Seed, S.Centre + S.Axis * U, 0.0).Value;
		}

		inline Shape Evaluate(const ValleySite& S, double Reach, uint64_t Seed, const DVec3& Q, double MinWave)
		{
			Shape Out;
			const DVec3 Off = Q - S.Centre;
			const double R = Off.Length();
			if (R >= Reach)
			{
				return Out;
			}
			// The foot of the walls wanders, more with the distance from the lake: spurs, bays, a bend in the valley.
			const NoiseLayer Bays{NoiseKind::Fbm, 1100.0, 4, 2.0, 0.5, 0.0, 0xBA15ull};
			const NoiseSample Bay = EvalLayer(Bays, Seed, Q, MinWave);
			// The outline is no circle either: noise only ever pulls it in.
			const double Pull = R * (0.35 + 0.45 * Bay.Value), Outer = R + (Pull > 0.0 ? Pull : 0.0);
			double DEdge = 0.0;
			Out.Weight = 1.0 - SmoothStep(0.5 * Reach, Reach, Outer, &DEdge);
			if (Out.Weight <= 0.0)
			{
				return Out;
			}
			Out.WeightGradient = R > 1.0 ? Off * (-DEdge * Outer / (R * R)) : DVec3{};
			if (Pull > 0.0)
			{
				Out.WeightGradient = Out.WeightGradient - Bay.Gradient * (DEdge * 0.45 * R);
			}
			const double U = Dot(Off, S.Axis), V = Dot(Off, S.Side);
			const double AbsV = V < 0.0 ? -V : V, SignV = V < 0.0 ? -1.0 : 1.0;

			// Half width of the floor: wide by the lake, a narrow hanging valley above the steps.
			double DNarrow = 0.0;
			const double Narrow = SmoothStep(0.4 * S.LakeRadius, S.StepU[2] + 260.0, U, &DNarrow);
			const double Wide = 1.55 * S.LakeRadius, Tight = 75.0;
			const double Half = Wide + (Tight - Wide) * Narrow, DHalf = (Tight - Wide) * DNarrow;
			double DStray = 0.0;
			const double Stray = 460.0 * SmoothStep(1.15 * S.LakeRadius, 1.15 * S.LakeRadius + 900.0, R, &DStray);
			const double Shift = Bay.Value * Stray;
			const DVec3 GShift = Bay.Gradient * Stray + (R > 1.0 ? Off * (Bay.Value * 460.0 * DStray / R) : DVec3{});

			// Distance from the floor, and how far up the wall that is.
			const double Dv = AbsV + Shift > Half ? AbsV + Shift - Half : 0.0, Du = U > S.HeadEnd ? U - S.HeadEnd : 0.0;
			const double D = std::sqrt(Dv * Dv + Du * Du);
			DVec3 GradD{};
			if (D > 1.0e-6)
			{
				GradD = (S.Side * SignV + GShift - S.Axis * DHalf) * (Dv / D) + S.Axis * (Du / D);
			}
			double DWall = 0.0;
			const double Run = 1.15 * S.Walls;
			const double Wall = SmoothStep(-0.12 * Run, Run, D, &DWall) - SmoothStep(-0.12 * Run, Run, 0.0);

			// Crests, spurs and gullies grow with the wall.
			const NoiseLayer Crests{NoiseKind::Ridged, 2100.0, 8, 2.0, 0.44, 0.0, 0xC4E57ull};
			const NoiseSample N = EvalLayer(Crests, Seed, Q, MinWave);
			const double Rough = 0.25 + 1.1 * N.Value;
			double Rise = S.Walls * Wall * Rough;
			DVec3 GRise = GradD * (S.Walls * DWall * Rough) + N.Gradient * (S.Walls * Wall * 1.1);
			if (D <= 1.0e-6)
			{
				Rise = 0.0;
				GRise = DVec3{};
			}

			// Bands of cliff and ledge, 45 m each: folded, stronger here and weaker there.
			constexpr double Band = 45.0;
			const NoiseLayer Folds{NoiseKind::Fbm, 520.0, 3, 2.0, 0.5, 0.0, 0xF01Dull};
			const NoiseSample Fold = EvalLayer(Folds, Seed, Q, MinWave);
			const double Banded = (0.25 + 0.5 * Fold.Value > 0.0 ? 0.25 + 0.5 * Fold.Value : 0.0) * Saturate(Band / MinWave - 1.0) * SmoothStep(20.0, 90.0, Rise);
			if (Banded > 0.0)
			{
				const double X = (Rise + 160.0 * Fold.Value) / Band, F = X - FastFloor(X);
				double DStep = 0.0;
				const double Step = SmoothStep(0.0, 1.0, F, &DStep);
				Rise += Banded * Band * (Step - F);
				GRise = GRise + (GRise + Fold.Gradient * 160.0) * (Banded * (DStep - 1.0));
			}

			// Floor along U. The lips of the steps wander a few metres so that no cliff is a ruler line.
			const NoiseLayer Lips{NoiseKind::Fbm, 70.0, 3, 2.0, 0.5, 0.0, 0x115ull};
			const NoiseSample Lip = EvalLayer(Lips, Seed, Q, MinWave);
			const double Along = U + 7.0 * Lip.Value;
			const DVec3 GAlong = S.Axis + Lip.Gradient * 7.0;
			// Sheer where the water falls, a steep slope towards the walls.
			const double Sheer = 4.0 > MinWave ? 4.0 : MinWave;
			const double Aside = AbsV > 45.0 ? AbsV - 45.0 : 0.0;
			const double StepRun = Sheer + 0.8 * Aside;
			double DRun = 0.0;
			double Floor = S.Level + 1.6, DFloor = 0.0;
			for (int32_t K = 0; K < ValleySite::NumSteps; ++K)
			{
				double Dk = 0.0;
				Floor += S.StepDrop[K] * SmoothStep(S.StepU[K], S.StepU[K] + StepRun, Along, &Dk);
				DFloor += S.StepDrop[K] * Dk;
				DRun -= S.StepDrop[K] * Dk * (Along - S.StepU[K]) / StepRun;
			}
			if (Along > S.StepU[0])
			{
				Floor += 0.06 * (Along - S.StepU[0]);
				DFloor += 0.06;
			}
			// The floor is a shallow trough.
			const double Dish = V / 140.0 * V / 140.0;
			const double Dished = Dish < 9.0 ? Dish : 9.0;
			const DVec3 GDish = Dish < 9.0 ? S.Side * (2.0 * V / (140.0 * 140.0)) : DVec3{};

			Out.Height = Floor + Dished + Rise;
			Out.Gradient = GAlong * DFloor + GDish + GRise + (Aside > 0.0 ? S.Side * (SignV * 0.8 * DRun) : DVec3{});
			Out.Peak = Saturate(Rise / S.Walls);
			Out.Calm = Out.Weight * (1.0 - SmoothStep(0.0, 120.0, D));

			// The stream, from the hanging valley to the lake.
			if (U > 0.0 && U < S.HeadEnd && AbsV < 60.0)
			{
				const double Sv = V - StreamOffset(S, Seed, U);
				const double AbsS = Sv < 0.0 ? -Sv : Sv;
				double DBank = 0.0;
				const double Wide2 = 0.5 * MinWave > S.StreamHalfWidth ? 0.5 * MinWave : S.StreamHalfWidth;
				const double In = 1.0 - SmoothStep(0.7 * Wide2, 2.2 * Wide2, AbsS, &DBank);
				const double Source = 1.0 - SmoothStep(S.HeadEnd - 90.0, S.HeadEnd - 20.0, U);
				if (In > 0.0 && MinWave < 8.0)
				{
					Out.Stream = In * Source;
					Out.StreamGradient = S.Side * (-(Sv < 0.0 ? -1.0 : 1.0) * DBank * Source);
					Out.Bed = Floor - 0.8;
					Out.BedGradient = GAlong * DFloor;
				}
			}
			return Out;
		}
	} // namespace Valleys
} // namespace AV::PlanetGen
