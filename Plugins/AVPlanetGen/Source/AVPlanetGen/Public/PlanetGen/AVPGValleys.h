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
		double PoolRadius[NumSteps] = {}; // the plunge pool each fall has dug

		/** Ground the face of a step takes from its foot to its lip: steep enough for the water to fall free. */
		double FaceRun(int32_t K) const { return 3.0 + 0.06 * StepDrop[K]; }
		double StreamHalfWidth = 2.2;
		double WaterDepth = 0.3;
	};

	/** One point of a stream's surface. */
	struct StreamPoint
	{
		DVec3 Up;             // unit direction
		DVec3 Across;         // unit, level, to the side
		double Height = 0.0;  // water surface, m above the mean radius
		double Depth = 0.0;   // m of water over the bed
		double Left = 0.0, Right = 0.0; // m to the banks, against and along Across
		double Behind = 0.0;   // m from this point back up to where the rock of the fall before it stands out of the water
		// How much farther downstream the banks are than the middle, seen from the sills: these run slanting and curved, and what is
		// a pool in the middle is still the crest at one side. m, at Left and at Right.
		double SkewLeft = 0.0, SkewRight = 0.0;
		bool bFalling = false; // from the point before to this one
	};

	namespace Valleys
	{
		constexpr double LakeBank = 0.15;      // bank width, lake radii
		constexpr double SmallestLake = 0.45;  // the shore comes this close to the centre, of LakeRadius
		constexpr double MostSharpening = 1500.0; // m that crests can stand above the land they grew from

		/** Raggedness of the stream's banks and sills, by reference-sphere point; and how far it moves a sill, m. */
		inline constexpr NoiseLayer Banks{NoiseKind::Fbm, 13.0, 3, 2.0, 0.55, 0.0, 0xBA2Cull};
		inline constexpr double SillBend = 4.5;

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
			double Wet = 0.0;    // rock face in the spray of a fall
			double Crag = 0.0;   // rise over run of the rock without its thin beds: their ledges are rock as well
			DVec3 StreamGradient;
			double Bed = 0.0;
			DVec3 BedGradient;
			double Dug = 0.0; // m the bed lies under the ground it was cut into
			DVec3 DugGradient;
		};

		/** A low step near the lake, a high fall behind it, a third up in the hanging valley. */
		inline void PlaceFalls(ValleySite& S, double Total, uint64_t H)
		{
			const double A = 0.1 + 0.1 * HashToUnit(Mix64(H ^ 0xA1)), B = 0.5 + 0.15 * HashToUnit(Mix64(H ^ 0xA2));
			S.StepDrop[0] = Total * A;
			S.StepDrop[1] = Total * B;
			S.StepDrop[2] = Total * (1.0 - A - B);
			S.StepU[0] = S.LakeRadius * (1.0 + LakeBank) + 20.0 + 40.0 * HashToUnit(Mix64(H ^ 0xA6));
			S.StepU[1] = S.StepU[0] + 60.0 + 45.0 * HashToUnit(Mix64(H ^ 0xA3));
			S.StepU[2] = S.StepU[1] + 80.0 + 75.0 * HashToUnit(Mix64(H ^ 0xA4));
			for (int32_t K = 0; K < ValleySite::NumSteps; ++K)
			{
				S.PoolRadius[K] = 6.0 + 0.06 * (S.StepDrop[K] < 120.0 ? S.StepDrop[K] : 120.0) + 2.0 * HashToUnit(Mix64(H ^ (0xB1ull + static_cast<uint64_t>(K))));
			}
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

		/** The lie of the thin layers in the rock. */
		inline NoiseSample Courses(uint64_t Seed, const DVec3& Q, double MinWave)
		{
			const NoiseLayer Layer{NoiseKind::Fbm, 38.0, 4, 2.0, 0.55, 0.0, 0xC0A5Eull};
			return EvalLayer(Layer, Seed, Q, MinWave);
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
			const double AbsV = V < 0.0 ? -V : V;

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
			// Buttresses stand out of the walls and clefts cut into them: where a wall is steep, moving its foot is all that shows.
			double Df = D;
			DVec3 GDf = GradD;
			const NoiseLayer Folds{NoiseKind::Fbm, 640.0, 3, 2.0, 0.5, 0.0, 0xF01Dull};
			NoiseSample Fold;
			if (D > 0.0)
			{
				Fold = EvalLayer(Folds, Seed, Q, MinWave);
				double DOut = 0.0;
				const double Out01 = SmoothStep(0.0, 170.0, D, &DOut);
				const NoiseLayer Spurs{NoiseKind::Ridged, 420.0, 6, 2.0, 0.52, 0.0, 0x5B12ull, true};
				const NoiseSample N = EvalLayer(Spurs, Seed, Q, MinWave);
				Df += 150.0 * Out01 * (N.Value - 0.4);
				GDf += N.Gradient * (150.0 * Out01) + GradD * (150.0 * DOut * (N.Value - 0.4));
				if (Df <= 0.0)
				{
					Df = 0.0;
					GDf = DVec3{};
				}
			}
			double DFoot = 0.0, DUp = 0.0;
			const double Foot = SmoothStep(0.0, 360.0, Df, &DFoot), Up = SmoothStep(0.0, 900.0, D, &DUp);
			const DVec3 GFoot = GDf * DFoot;

			// The land's own mountains, sharpened: crests and spurs grow with what stands there already.
			const double X = Land - S.Level;
			double Rise = X;
			DVec3 GRise = LandGradient;
			if (X > 0.0 && Up > 0.0)
			{
				const NoiseLayer Crests{NoiseKind::Ridged, 1900.0, 8, 2.0, 0.46, 0.0, 0xC4E57ull, true};
				const NoiseSample N = EvalLayer(Crests, Seed, Q, MinWave);
				constexpr double Soft = 1800.0; // high ground gains less for its height
				const double Xs = X * Soft / (X + Soft), DXs = Soft * Soft / ((X + Soft) * (X + Soft));
				const double Sharp = Sharpen * (1.0 + 2.2 * (N.Value - 0.42));
				Rise += Xs * Up * Sharp;
				GRise = GRise * (1.0 + DXs * Up * Sharp) + GradD * (Xs * DUp * Sharp) + N.Gradient * (Xs * Up * Sharpen * 2.2);
			}
			if (X > 0.0 && D > 0.0)
			{
				// Ravines and gullies run down the walls: noise drawn out along the way up. They wander, and there are stretches
				// without any: even flutes side by side look like a curtain (Kanpeki, 2026-12-29).
				double DHigh = 0.0;
				const double High = SmoothStep(20.0, 260.0, X, &DHigh);
				const DVec3 GStart = GFoot * High + LandGradient * (DHigh * Foot);
				const double Fan = Ahead > 0.0 ? 1.0 / Rho : 0.0;
				auto Cut = [&](const NoiseLayer& Layer, double Drawn, double Bend, double Deep, const DVec3& GDeep)
				{
					// Around the head of the valley they fan out.
					const NoiseSample N = EvalLayer(Layer, Seed, Q - GRho * (Drawn * D) + S.Axis * (Bend * Fold.Value), MinWave);
					const double Along = Dot(N.Gradient, GRho);
					const DVec3 GN = (N.Gradient - GRho * Along) * (1.0 - Drawn * D * Fan) + GRho * Along - GradD * (Drawn * Along) + Fold.Gradient * (Bend * Dot(N.Gradient, S.Axis));
					Rise -= Deep * (N.Value - 0.3);
					GRise = GRise - GN * Deep - GDeep * (N.Value - 0.3);
				};
				const NoiseLayer Ravines{NoiseKind::Ridged, 760.0, 4, 2.0, 0.5, 0.0, 0x4A71ull, true};
				Cut(Ravines, 0.5, 260.0, 150.0 * High * Foot, GStart * 150.0);
				double DGullied = 0.0;
				const double Gullied = 0.15 + 0.85 * SmoothStep(-0.25, 0.3, Bay.Value - 0.5 * Fold.Value, &DGullied);
				const NoiseLayer Gullies{NoiseKind::Ridged, 210.0, 4, 2.0, 0.5, 0.0, 0x6011ull, true};
				Cut(Gullies, 0.62, 150.0, 48.0 * High * Foot * Gullied, GStart * (48.0 * Gullied) + (Bay.Gradient - Fold.Gradient * 0.5) * (0.85 * DGullied * 48.0 * High * Foot));

				// Buttresses and loose blocks.
				const NoiseLayer Crags{NoiseKind::Billow, 120.0, 5, 2.0, 0.55, 0.0, 0xC4A6ull};
				const NoiseSample C = EvalLayer(Crags, Seed, Q, MinWave);
				const double Rocky = 62.0 * High * Foot;
				Rise += Rocky * (C.Value - 0.3);
				GRise += C.Gradient * Rocky + GStart * (62.0 * (C.Value - 0.3));
			}

			// Floor along U. Beside the water the ground climbs from lip to lip as one broken slope of cliffs and ledges; the
			// stream has cut its steps back into it, each with a pool at the foot of its fall.
			const double Sv = V - StreamOffset(S, Seed, U), AbsS = Sv < 0.0 ? -Sv : Sv, SignS = Sv < 0.0 ? -1.0 : 1.0;
			double Floor = 2.6;
			DVec3 GFloor{}, GThin{}; // GThin: what thin beds add to the gradient
			if (U > S.StepU[0] - 140.0)
			{
				const NoiseLayer Lips{NoiseKind::Fbm, 170.0, 5, 2.0, 0.55, 0.0, 0x115ull};
				const NoiseSample Lip = EvalLayer(Lips, Seed, Q, MinWave);
				const NoiseLayer Blocks{NoiseKind::Billow, 46.0, 5, 2.0, 0.58, 0.0, 0xB10Cull};
				const NoiseSample B = EvalLayer(Blocks, Seed, Q, MinWave);
				// The steps. Their faces stand forward and back, but not where the water runs.
				double DLoose = 0.0;
				const double Loose = SmoothStep(3.0, 26.0, AbsS, &DLoose);
				const NoiseLayer Stones{NoiseKind::Billow, 13.0, 4, 2.0, 0.55, 0.0, 0x570Eull};
				const NoiseSample St = EvalLayer(Stones, Seed, Q, MinWave);
				const double Bend = 60.0 * Lip.Value + 16.0 * (B.Value - 0.3) + 7.0 * (St.Value - 0.3);
				const double Along = U + Loose * Bend;
				const DVec3 GAlong = S.Axis + (Lip.Gradient * 60.0 + B.Gradient * 16.0 + St.Gradient * 7.0) * Loose + S.Side * (SignS * DLoose * Bend);
				double Steps = 2.6, DSteps = 0.0;
				for (int32_t K = 0; K < ValleySite::NumSteps; ++K)
				{
					const double Run = S.FaceRun(K) > MinWave ? S.FaceRun(K) : MinWave, Y = (Along - S.StepU[K]) / Run;
					if (Y >= 1.0)
					{
						Steps += S.StepDrop[K];
					}
					else if (Y > 0.0)
					{
						// Nearly straight, rounded at the foot and at the lip.
						double Dk = 0.0;
						const double Round = SmoothStep(0.0, 1.0, Y, &Dk);
						Steps += S.StepDrop[K] * (0.65 * Y + 0.35 * Round);
						DSteps += S.StepDrop[K] * (0.65 + 0.35 * Dk) / Run;
					}
				}
				if (Along > S.StepU[0])
				{
					Steps += 0.05 * (Along - S.StepU[0]);
					DSteps += 0.05;
				}
				// The slope beside them, from lip to lip.
				const double Climb = U + 90.0 * Lip.Value;
				const DVec3 GClimb = S.Axis + Lip.Gradient * 90.0;
				double Slope = 2.6, DSlope = 0.0, From = S.StepU[0] - 55.0;
				for (int32_t K = 0; K < ValleySite::NumSteps; ++K)
				{
					const double To = S.StepU[K] + S.FaceRun(K) - 4.0;
					if (Climb >= To)
					{
						Slope += S.StepDrop[K];
					}
					else if (Climb > From)
					{
						Slope += S.StepDrop[K] * (Climb - From) / (To - From);
						DSlope = S.StepDrop[K] / (To - From);
					}
					From = To;
				}
				if (Climb > S.StepU[0])
				{
					Slope += 0.05 * (Climb - S.StepU[0]);
					DSlope += 0.05;
				}
				DVec3 GSlope = GClimb * DSlope;
				double DIn = 0.0;
				const double In = SmoothStep(S.StepU[0] - 55.0, S.StepU[0] + 10.0, Climb, &DIn), Gone = 1.0 - SmoothStep(S.StepU[2] + 90.0, S.HeadEnd, U);
				// Buttresses of every size, and hard beds that dip and fade out. Blocks of one size between ledges at one spacing
				// made a honeycomb once the distance had rounded them off (Kanpeki, 2026-12-29).
				const NoiseLayer Ribs{NoiseKind::Ridged, 150.0, 6, 2.0, 0.56, 0.0, 0x21B5ull, true};
				const NoiseSample Rib = EvalLayer(Ribs, Seed, Q, MinWave);
				const NoiseLayer Tilts{NoiseKind::Fbm, 310.0, 5, 2.0, 0.55, 0.0, 0x711Full};
				const NoiseSample Tilt = EvalLayer(Tilts, Seed, Q, MinWave);
				const double Rough = 52.0 * In * Gone;
				Slope += Rough * (Rib.Value - 0.4);
				GSlope += Rib.Gradient * Rough + GClimb * (52.0 * Gone * DIn * (Rib.Value - 0.4));
				double DHard = 0.0;
				const double Hard = SmoothStep(-0.2, 0.25, Lip.Value - 0.7 * Tilt.Value, &DHard);
				Ledges(67.0, 190.0, Tilt, 0.6 * In * Gone * Hard, GClimb * (0.6 * Gone * DIn * Hard) + (Lip.Gradient - Tilt.Gradient * 0.7) * (0.6 * In * Gone * DHard), Slope, GSlope);

				// How far the stream's notch reaches to the sides: narrow at the foot of the slope, wider in the hanging valley.
				double DBeside = 0.0;
				const double Notch = 34.0 + 26.0 * (0.5 + Lip.Value > 0.0 ? 0.5 + Lip.Value : 0.0);
				const double Beside = SmoothStep(15.0, Notch, AbsS, &DBeside);
				const double DNotch = 0.5 + Lip.Value > 0.0 ? 26.0 : 0.0;
				Floor = Steps + (Slope - Steps) * Beside;
				GFloor = GAlong * (DSteps * (1.0 - Beside)) + GSlope * Beside + (S.Side * SignS - Lip.Gradient * (DNotch * (AbsS - 15.0) / (Notch - 15.0))) * (DBeside * (Slope - Steps));
				// Rock that never dries: beside the falls and behind them.
				// Its edge runs in streaks and tongues. On a face the height has to go into the noise: without it the edge was one
				// straight line from the lip to the foot (Kanpeki, 2026-12-29).
				const NoiseLayer Streaks{NoiseKind::Fbm, 24.0, 4, 2.0, 0.6, 0.0, 0x57EAull};
				const double Seep = EvalLayer(Streaks, Seed, Q + S.Axis * (0.4 * Floor), MinWave).Value;
				const double Drip = AbsS + 9.0 * Lip.Value + 20.0 * Seep;
				Out.Wet = (1.0 - SmoothStep(5.0, 21.0, Drip)) * In * Gone * SmoothStep(0.8, 2.0, GFloor.Length());
				if (MinWave < 6.0)
				{
					// Layers of rock a few metres thick: courses of blocks in the faces, not where the water runs.
					// They dip with the hard beds and only show where those do.
					const NoiseSample Bed = Courses(Seed, Q, MinWave);
					NoiseSample Lie;
					Lie.Value = Bed.Value + 6.0 * Tilt.Value;
					Lie.Gradient = Bed.Gradient + Tilt.Gradient * 6.0;
					const double Shows = Loose * In * Gone * Hard;
					const DVec3 Before = GFloor;
					Ledges(8.5, 11.0, Lie, 0.6 * Shows, ((S.Side * (SignS * DLoose * In) + GClimb * (DIn * Loose)) * Hard + (Lip.Gradient - Tilt.Gradient * 0.7) * (Loose * In * DHard)) * (0.6 * Gone), Floor, GFloor);
					GThin += (GFloor - Before) * (1.0 - Foot);
				}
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

			double Wall = (Rise - Floor) * Foot;
			DVec3 GWall = (GRise - GFloor) * Foot + GFoot * (Rise - Floor);
			if (Wall > 25.0)
			{
				// Beds of hard rock: a cliff over a ledge, tilted and folded, that shows here and is buried there. Thin and
				// regular ones look like the steps of a quarry (Kanpeki, 2026-12-29).
				double DShows = 0.0, DOver = 0.0;
				const double Shows = SmoothStep(-0.25, 0.25, Fold.Value - 0.6 * Bay.Value, &DShows), Over = SmoothStep(25.0, 160.0, Wall, &DOver);
				const DVec3 GAmount = (Fold.Gradient - Bay.Gradient * 0.6) * (DShows * Over) + GWall * (DOver * Shows);
				Ledges(130.0, 380.0, Fold, 0.55 * Shows * Over, GAmount * 0.55, Wall, GWall);
				if (MinWave < 6.0)
				{
					// Thin beds. They follow the folds of the rock, not the height: level ones drew contour lines of grass along the
					// slopes. And they only show where the rock is fresh (Kanpeki, 2026-12-29), a few dozen metres of each at a time, and
					// stay too steep for grass: unbroken green ledges one above the other were contour lines again.
					const NoiseSample Bed = Courses(Seed, Q, MinWave);
					NoiseSample Lie;
					Lie.Value = Bed.Value + 5.5 * Fold.Value;
					Lie.Gradient = Bed.Gradient + Fold.Gradient * 5.5;
					double DFresh = 0.0;
					const NoiseLayer Patches{NoiseKind::Fbm, 70.0, 3, 2.0, 0.5, 0.0, 0xF4E5ull};
					const NoiseSample Patch = EvalLayer(Patches, Seed, Q, MinWave);
					const double Fresh = SmoothStep(0.0, 0.35, Patch.Value, &DFresh);
					const DVec3 Before = GWall;
					Ledges(12.0, 26.0, Lie, 0.3 * Over * Fresh, GWall * (0.3 * DOver * Fresh) + Patch.Gradient * (0.3 * Over * DFresh), Wall, GWall);
					GThin += GWall - Before;
				}
			}
			Out.Height = S.Level + Floor + Wall;
			Out.Gradient = GFloor + GWall;
			Out.Crag = (Out.Gradient - GThin).Length();
			Out.Peak = Up * SmoothStep(250.0, 900.0, Rise);
			Out.Calm = Out.Weight * (1.0 - Foot);
			// Meadows: from the lower shore outwards, in a wandering outline, and a lane up to the falls.
			const double Lower = SmoothStep(-0.35, 0.35, -U / S.LakeRadius + 0.8 * Bay.Value) * (1.0 - SmoothStep(1.5, 2.3, R / S.LakeRadius + 1.4 * Bay.Value));
			const double Lane = SmoothStep(0.0, S.LakeRadius, U) * (1.0 - SmoothStep(S.StepU[1], S.StepU[1] + 60.0, U)) * (1.0 - SmoothStep(35.0, 110.0, AbsV + 60.0 * Bay.Value));
			Out.Meadow = (Lower > Lane ? Lower : Lane) * Out.Weight;

			// The stream, from the hanging valley to the lake, and the pools the falls have dug.
			if (U > 0.0 && U < S.HeadEnd && AbsS < 60.0 && MinWave < 17.0) // to LOD 4: plants are decided on LOD 3
			{
				const double Source = 1.0 - SmoothStep(S.HeadEnd - 90.0, S.HeadEnd - 20.0, U);
				const NoiseSample Bank = EvalLayer(Banks, Seed, Q, MinWave);
				const double Brook = 0.5 * MinWave > S.StreamHalfWidth ? 0.5 * MinWave : S.StreamHalfWidth;
				// T: 0 in the middle, 1 at the edge of the water, 2.4 where the bank ends. The deeper of bed and pool counts, and
				// the wider of their banks.
				constexpr double Brim = 1.05; // m the banks stand over the edge of the bed
				double Dug = 0.0;
				DVec3 GDug{};
				auto Dig = [&](double T, const DVec3& GT, double Deep, const DVec3& GDeep = DVec3{})
				{
					if (T >= 2.4)
					{
						return;
					}
					double DBank = 0.0;
					const double In = 1.0 - SmoothStep(1.0, 2.4, T, &DBank), Bowl = T < 1.0 ? Deep * (1.0 - T * T) : 0.0;
					if (In * Source > Out.Stream)
					{
						Out.Stream = In * Source;
						Out.StreamGradient = GT * (-DBank * Source);
					}
					if (Bowl > Dug)
					{
						Dug = Bowl;
						GDug = GT * (-2.0 * T * Deep) + GDeep * (1.0 - T * T);
					}
				};
				const double Ragged = 1.0 + 0.5 * Bank.Value;
				// A stream this steep is a chain of pools behind sills of stone. An even chute held 0.3 m of clear water all the
				// way and looked dry (Kanpeki, 2026-12-29).
				const NoiseLayer Sills{NoiseKind::Fbm, 45.0, 2, 2.0, 0.5, 0.0, 0x5111ull};
				const NoiseSample Sill = EvalLayer(Sills, Seed, S.Centre + S.Axis * U, 0.0);
				constexpr double Apart = 11.0; // m from sill to sill
				const double Xs = (U + 9.0 * Sill.Value + SillBend * Bank.Value) / Apart, // no sill runs straight across
					 Fs = Xs - FastFloor(Xs);
				const double Own = HashToUnit(Mix64(Seed ^ 0x9001ull ^ (static_cast<uint64_t>(static_cast<int64_t>(FastFloor(Xs))) * 0x9E3779B97F4A7C15ull)));
				// Downstream is towards smaller U: deepest where the water drops in, shallower towards the next sill.
				double DTail = 0.0, DHead = 0.0;
				const double Tail = SmoothStep(0.0, 0.72, Fs, &DTail), Head = 1.0 - SmoothStep(0.84, 1.0, Fs, &DHead);
				// The pool under a fall has a sill of its own: dug through, it would run dry.
				double Clear = 1.0, DClear = 0.0;
				for (int32_t K = 0; K < ValleySite::NumSteps; ++K)
				{
					const double Pool = S.PoolRadius[K], Du = U - (S.StepU[K] - 0.55 * Pool), Away = Du < 0.0 ? -Du : Du;
					if (Away < 1.5 * Pool + 10.0)
					{
						Clear = SmoothStep(1.5 * Pool, 1.5 * Pool + 10.0, Away, &DClear);
						DClear *= Du < 0.0 ? -1.0 : 1.0;
					}
				}
				// One in three has no pool: there the water runs down over stones, and the pool below it is met by more of a drop.
				// All alike they were a flight of stairs (Kanpeki, 2026-12-29).
				const double Most = MinWave >= 6.0 ? 0.0 : (Own < 0.34 ? 0.12 : 0.25 + 1.25 * Own);
				Dig(AbsS / Brook * Ragged, S.Side * (SignS / Brook * Ragged) + Bank.Gradient * (0.5 * AbsS / Brook), 0.25 + Most * Clear * Tail * Head,
					(S.Axis * (1.0 + 9.0 * Dot(Sill.Gradient, S.Axis)) + Bank.Gradient * SillBend) * (Most * Clear * (DTail * Head - Tail * DHead) / Apart) +
						S.Axis * (Most * DClear * Tail * Head));
				for (int32_t K = 0; K < ValleySite::NumSteps; ++K)
				{
					// Dug where the water lands, right up to the rock.
					const double Pool = S.PoolRadius[K], Du = U - (S.StepU[K] - 0.55 * Pool), Far = std::sqrt(Du * Du + Sv * Sv);
					if (U < S.StepU[K] + 0.25 && Far < 3.6 * Pool)
					{
						Dig(Far * Ragged / Pool, (Far > 1.0e-6 ? (S.Axis * Du + S.Side * Sv) * (Ragged / (Far * Pool)) : DVec3{}) + Bank.Gradient * (0.5 * Far / Pool),
							1.4 + 0.012 * S.StepDrop[K]);
					}
				}
				if (MinWave < 3.0 && AbsS < 2.0 * Brook)
				{
					// Stones in the bed. Over sills and between pools they stand out of the water, which breaks and froths round them.
					const NoiseLayer Stones{NoiseKind::Fbm, 3.6, 2, 2.0, 0.5, 0.0, 0x570Eull};
					const NoiseSample Stone = EvalLayer(Stones, Seed, Q, MinWave);
					double DOut = 0.0;
					const double Tb = AbsS / Brook, Fade = (1.0 - SmoothStep(1.0, 2.0, Tb, &DOut)) * Clear * Source;
					if (Stone.Value > 0.04 && Fade > 0.0)
					{
						constexpr double Tall = 2.6;
						Dug -= Tall * (Stone.Value - 0.04) * Fade;
						GDug = GDug - Stone.Gradient * (Tall * Fade) + S.Side * (Tall * (Stone.Value - 0.04) * DOut * Clear * Source * SignS / Brook);
					}
				}
				Out.Bed = S.Level + Floor - Brim - Dug;
				Out.BedGradient = GFloor - GDug;
				Out.Dug = Brim + Dug;
				Out.DugGradient = GDug;
			}
			return Out;
		}
	} // namespace Valleys
} // namespace AV::PlanetGen
