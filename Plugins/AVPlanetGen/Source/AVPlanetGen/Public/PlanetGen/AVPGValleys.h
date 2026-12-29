// Copyright AetherVoxel. All rights reserved.
//
// AVPGValleys.h — alpine valleys: the shape of one site.
//
// A valley is found, not built: PlanetGenerator looks for a hollow between high ground in the land that is there, and
// this shapes it the way ice does. Seen from above, U runs up the valley from the lake's centre and V across it:
//
//      peaks   peaks                height over the lake along U
//     \\  hanging  //                                     ____ headwall, peaks
//      \\ valley //                              _______/
//       |  steps |                        ____|   step 3
//       | meadow |                  _____|  step 2
//       |  LAKE  |         ~~lake~~|  step 1
//        \\ open //
//
//   floor    level by the lake, then rock steps with the stream falling over them, then a hanging valley. Down the
//            valley it follows the land.
//   walls    the land's own mountains, steeper and sharper than elsewhere: crests, gullies, broken bands of cliff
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
		double LakeRadius = 0.0;  // the shore wanders inside it
		double LakeDepth = 0.0;
		double Walls = 0.0;       // m the land rises on the lowest of its three sides, before it is sharpened
		double HeadEnd = 0.0;     // U where the floor ends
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
		constexpr double LakeBank = 0.15;      // bank width, lake radii
		constexpr double SmallestLake = 0.45;  // the shore comes this close to the centre, of LakeRadius
		constexpr double MostSharpening = 1500.0; // m that crests can stand above the land they grew from

		struct Shape
		{
			double Height = 0.0;
			DVec3 Gradient;
			double Weight = 0.0; // share of this shape against the land around
			DVec3 WeightGradient;
			double Peak = 0.0;   // 0 on the floor, 1 on high peaks
			double Calm = 0.0;   // levelled floor: little small relief
			double Meadow = 0.0; // open ground by the lake's lower shore and along the stream
			double Stream = 0.0; // stream bed
			DVec3 StreamGradient;
			double Bed = 0.0;
			DVec3 BedGradient;
		};

		/** A low step near the lake, a high fall behind it, a third up in the hanging valley. */
		inline void PlaceFalls(ValleySite& S, double Total, uint64_t H)
		{
			const double A = 0.1 + 0.1 * HashToUnit(Mix64(H ^ 0xA1)), B = 0.5 + 0.15 * HashToUnit(Mix64(H ^ 0xA2));
			S.StepDrop[0] = Total * A;
			S.StepDrop[1] = Total * B;
			S.StepDrop[2] = Total * (1.0 - A - B);
			S.StepU[0] = S.LakeRadius * (1.0 + LakeBank) + 20.0 + 40.0 * HashToUnit(Mix64(H ^ 0xA6));
			S.StepU[1] = S.StepU[0] + 60.0 + 70.0 * HashToUnit(Mix64(H ^ 0xA3));
			S.StepU[2] = S.StepU[1] + 90.0 + 130.0 * HashToUnit(Mix64(H ^ 0xA4));
			S.HeadEnd = S.StepU[2] + 450.0;
			S.StreamHalfWidth = 2.8 + 2.0 * HashToUnit(Mix64(H ^ 0xA5));
		}

		/** V of the stream at U. */
		inline double StreamOffset(const ValleySite& S, uint64_t Seed, double U)
		{
			const NoiseLayer Bends{NoiseKind::Fbm, 160.0, 2, 2.0, 0.5, 0.0, 0x57E4ull};
			return 22.0 * EvalLayer(Bends, Seed, S.Centre + S.Axis * U, 0.0).Value;
		}

		/** Distance of the shore in direction Off from the lake's centre, of LakeRadius: bays and points, longer up the valley than across. */
		inline double ShoreAt(const DVec3& Centre, const DVec3& Side, double LakeRadius, uint64_t Seed, const DVec3& Off, double Dist, DVec3& OutGradient)
		{
			if (Dist < 1.0)
			{
				OutGradient = DVec3{};
				return 0.8;
			}
			const DVec3 To = Off / Dist;
			const NoiseLayer Bays{NoiseKind::Fbm, 0.75 * LakeRadius, 5, 2.0, 0.55, 0.0, 0x5B0Eull};
			const NoiseSample N = EvalLayer(Bays, Seed, Centre + To * (0.75 * LakeRadius));
			const double Across = Dot(To, Side);
			const double F = 0.84 - 0.24 * Across * Across + 0.75 * N.Value;
			if (F <= SmallestLake || F >= 1.0)
			{
				OutGradient = DVec3{};
				return F >= 1.0 ? 1.0 : SmallestLake;
			}
			const DVec3 G = N.Gradient * (0.75 * 0.75 * LakeRadius) - Side * (0.48 * Across);
			OutGradient = (G - To * Dot(G, To)) / Dist;
			return F;
		}

		/** Bands of cliff and ledge on ground Rise metres up: tilted by Fold, of strength Amount. Adds to Rise and its gradient. */
		inline void Ledges(double Band, double Tilt, const NoiseSample& Fold, double Amount, const DVec3& AmountGradient, double& Rise, DVec3& G)
		{
			if (Amount <= 0.0)
			{
				return;
			}
			const double X = (Rise + Tilt * Fold.Value) / Band, F = X - FastFloor(X);
			double DStep = 0.0;
			const double Step = SmoothStep(0.15, 0.85, F, &DStep);
			Rise += Amount * Band * (Step - F);
			G = G + (G + Fold.Gradient * Tilt) * (Amount * (DStep - 1.0)) + AmountGradient * (Band * (Step - F));
		}

		/** Land: height and gradient of the ground at Q without the valley. */
		inline Shape Evaluate(const ValleySite& S, double Reach, double Sharpen, uint64_t Seed, const DVec3& Q, double MinWave, double Land, const DVec3& LandGradient)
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
			Out.Weight = 1.0 - SmoothStep(0.45 * Reach, Reach, Outer, &DEdge);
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

			// Half width of the floor: wide by the lake, a narrow hanging valley above the steps, round at its head.
			double DNarrow = 0.0;
			const double Narrow = SmoothStep(0.5 * S.LakeRadius, S.StepU[2] + 260.0, U, &DNarrow);
			const double Wide = 1.3 * S.LakeRadius, Tight = 60.0;
			const double Half = Wide + (Tight - Wide) * Narrow, DHalf = (Tight - Wide) * DNarrow;
			const double Ahead = U > S.HeadEnd ? U - S.HeadEnd : 0.0, Rho = std::sqrt(V * V + Ahead * Ahead);
			const DVec3 GRho = Rho > 1.0e-6 ? (S.Side * V + S.Axis * Ahead) / Rho : DVec3{};
			double DStray = 0.0, DFree = 0.0;
			const double Free = SmoothStep(45.0, 260.0, Rho, &DFree);
			const double Stray = 520.0 * SmoothStep(1.05 * S.LakeRadius, 1.05 * S.LakeRadius + 900.0, R, &DStray);
			const double Shift = Bay.Value * Stray * Free;
			const double D = Rho + Shift > Half ? Rho + Shift - Half : 0.0;
			DVec3 GradD{};
			if (D > 0.0)
			{
				GradD = GRho * (1.0 + Bay.Value * Stray * DFree) + Bay.Gradient * (Stray * Free) - S.Axis * DHalf;
				GradD += R > 1.0 ? Off * (Bay.Value * Free * 520.0 * DStray / R) : DVec3{};
			}
			double DFoot = 0.0, DUp = 0.0;
			const double Foot = SmoothStep(0.0, 330.0, D, &DFoot), Up = SmoothStep(0.0, 900.0, D, &DUp);

			// The land's own mountains, sharpened: crests and spurs grow with what stands there already.
			const double X = Land - S.Level;
			double Rise = X;
			DVec3 GRise = LandGradient;
			if (X > 0.0 && Up > 0.0)
			{
				const NoiseLayer Crests{NoiseKind::Ridged, 1900.0, 8, 2.0, 0.46, 0.0, 0xC4E57ull};
				const NoiseSample N = EvalLayer(Crests, Seed, Q, MinWave);
				constexpr double Soft = 1800.0; // high ground gains less for its height
				const double Xs = X * Soft / (X + Soft), DXs = Soft * Soft / ((X + Soft) * (X + Soft));
				const double Sharp = Sharpen * (1.0 + 2.2 * (N.Value - 0.42));
				Rise += Xs * Up * Sharp;
				GRise = GRise * (1.0 + DXs * Up * Sharp) + GradD * (Xs * DUp * Sharp) + N.Gradient * (Xs * Up * Sharpen * 2.2);
			}
			const NoiseLayer Folds{NoiseKind::Fbm, 640.0, 3, 2.0, 0.5, 0.0, 0xF01Dull};
			if (X > 0.0 && D > 0.0)
			{
				// Gullies run down the walls: noise that is drawn out along the way up.
				double DHigh = 0.0;
				const double High = SmoothStep(20.0, 260.0, X, &DHigh);
				constexpr double Drawn = 0.82;
				const NoiseLayer Gullies{NoiseKind::Ridged, 230.0, 4, 2.0, 0.5, 0.0, 0x6011ull};
				const NoiseSample N = EvalLayer(Gullies, Seed, Q - GRho * (Drawn * D), MinWave);
				const double Deep = 70.0 * High * Foot;
				// Around the head they fan out.
				const double Fan = Ahead > 0.0 ? 1.0 - Drawn * D / Rho : 1.0;
				const double Along = Dot(N.Gradient, GRho);
				const DVec3 GN = (N.Gradient - GRho * Along) * Fan + GRho * Along - GradD * (Drawn * Along);
				Rise -= Deep * (N.Value - 0.3);
				GRise = GRise - GN * Deep - (GradD * (DFoot * High) + LandGradient * (DHigh * Foot)) * (70.0 * (N.Value - 0.3));

				// Buttresses and loose blocks.
				const NoiseLayer Crags{NoiseKind::Billow, 95.0, 4, 2.0, 0.52, 0.0, 0xC4A6ull};
				const NoiseSample C = EvalLayer(Crags, Seed, Q, MinWave);
				const double Rocky = 40.0 * High * Foot;
				Rise += Rocky * (C.Value - 0.3);
				GRise += C.Gradient * Rocky + (GradD * (DFoot * High) + LandGradient * (DHigh * Foot)) * (40.0 * (C.Value - 0.3));

				// A thick bed of hard rock now and then: a cliff over a ledge, tilted and folded, that shows here and is buried
				// there. Thin and regular ones look like the steps of a quarry (Kanpeki, 2026-12-29).
				const NoiseSample Fold = EvalLayer(Folds, Seed, Q, MinWave);
				double DShows = 0.0, DOver = 0.0;
				const double Shows = SmoothStep(0.05, 0.35, Fold.Value - 0.6 * Bay.Value, &DShows), Over = SmoothStep(80.0, 260.0, Rise, &DOver);
				const DVec3 GAmount = (Fold.Gradient - Bay.Gradient * 0.6) * (DShows * Over * Foot) + GRise * (DOver * Shows * Foot) + GradD * (DFoot * Shows * Over);
				Ledges(210.0, 520.0, Fold, 0.4 * Shows * Over * Foot, GAmount * 0.4, Rise, GRise);
			}

			// Floor along U. The lips of the steps wander so that no cliff is a ruler line, but not where the water runs.
			const NoiseLayer Lips{NoiseKind::Fbm, 240.0, 5, 2.0, 0.55, 0.0, 0x115ull};
			const NoiseSample Lip = EvalLayer(Lips, Seed, Q, MinWave);
			double DBent = 0.0;
			const double Bent = 10.0 + 120.0 * SmoothStep(15.0, 200.0, AbsV, &DBent);
			const NoiseLayer Blocks{NoiseKind::Billow, 60.0, 4, 2.0, 0.55, 0.0, 0xB10Cull};
			const NoiseSample B = EvalLayer(Blocks, Seed, Q, MinWave);
			constexpr double Ribs = 13.0; // m that the face of a cliff stands forward and back
			const double Along = U + Bent * Lip.Value + Ribs * (B.Value - 0.3);
			const DVec3 GAlong = S.Axis + Lip.Gradient * Bent + B.Gradient * Ribs + S.Side * (SignV * 120.0 * DBent * Lip.Value);
			// Sheer where the water falls, broken slopes towards the walls.
			const double Sheer = 4.0 > MinWave ? 4.0 : MinWave;
			const double Aside = AbsV > 40.0 ? AbsV - 40.0 : 0.0;
			const double StepRun = Sheer + 0.7 * Aside;
			double DRun = 0.0;
			double Floor = 1.6, DFloor = 0.0;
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
			DVec3 GFloor = GAlong * DFloor + (Aside > 0.0 ? S.Side * (SignV * 0.7 * DRun) : DVec3{});
			// Blocks and notches along the lips, away from the water.
			if (Along > S.StepU[0] - 20.0 && U < S.HeadEnd && AbsV > 12.0)
			{
				double DIn = 0.0, DBeside = 0.0;
				const double In = SmoothStep(S.StepU[0] - 20.0, S.StepU[0] + 15.0, Along, &DIn), Gone = 1.0 - SmoothStep(S.StepU[2] + 60.0, S.HeadEnd, U);
				const double Beside = SmoothStep(12.0, 60.0, AbsV, &DBeside);
				Floor += 22.0 * In * Beside * Gone * (B.Value - 0.3);
				GFloor += (B.Gradient * (In * Beside) + (GAlong * (DIn * Beside) + S.Side * (SignV * DBeside * In)) * (B.Value - 0.3)) * (22.0 * Gone);
			}
			// A shallow trough.
			const double Edge = Half + 60.0, Bow = V / Edge;
			if (Bow * Bow < 1.0)
			{
				Floor += 6.0 * Bow * Bow;
				GFloor += (S.Side - S.Axis * (Bow * DHalf)) * (12.0 * Bow / Edge);
			}
			else
			{
				Floor += 6.0;
			}
			// Below the lake the valley goes down with the land.
			if (U < 0.0 && X < Floor)
			{
				double DOut = 0.0, DBack = 0.0;
				const double Far = SmoothStep(1.1 * S.LakeRadius, 2.6 * S.LakeRadius, R, &DOut), Back = SmoothStep(0.0, S.LakeRadius, -U, &DBack);
				const double Down = Far * Back;
				GFloor = GFloor * (1.0 - Down) + LandGradient * Down + (Off * (DOut * Back / (R > 1.0 ? R : 1.0)) - S.Axis * (DBack * Far)) * (X - Floor);
				Floor += (X - Floor) * Down;
			}

			Out.Height = S.Level + Floor + (Rise - Floor) * Foot;
			Out.Gradient = GFloor * (1.0 - Foot) + GRise * Foot + GradD * (DFoot * (Rise - Floor));
			Out.Peak = Up * SmoothStep(250.0, 900.0, Rise);
			Out.Calm = Out.Weight * (1.0 - Foot);
			// Meadows: from the lower shore outwards, in a wandering outline, and a lane up to the falls.
			const double Lower = SmoothStep(-0.35, 0.35, -U / S.LakeRadius + 0.8 * Bay.Value) * (1.0 - SmoothStep(1.5, 2.3, R / S.LakeRadius + 1.4 * Bay.Value));
			const double Lane = SmoothStep(0.0, S.LakeRadius, U) * (1.0 - SmoothStep(S.StepU[1], S.StepU[1] + 60.0, U)) * (1.0 - SmoothStep(35.0, 110.0, AbsV + 60.0 * Lip.Value));
			Out.Meadow = (Lower > Lane ? Lower : Lane) * Out.Weight;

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
					Out.Bed = S.Level + Floor - 0.8;
					Out.BedGradient = GFloor;
				}
			}
			return Out;
		}
	} // namespace Valleys
} // namespace AV::PlanetGen
