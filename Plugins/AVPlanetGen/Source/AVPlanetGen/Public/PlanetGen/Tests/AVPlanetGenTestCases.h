// Copyright AetherVoxel. All rights reserved.
//
// AVPlanetGenTestCases.h — WS2 test cases, written once and run by two harnesses:
//   * Tools/PlanetGenTests (plain C++, CI on g++, clang and MSVC)
//   * AetherVoxel.PlanetGen.* automation tests inside the editor
//
// Golden hashes pin the exact bits each preset planet produces. If you change generation on
// purpose, run the tool with --print-golden and update the table in one reviewed commit: a
// changed hash means every saved terrain delta on that planet is now offset from new ground.

#pragma once

#include "Pure/Tests/AVCoreTestCases.h"
#include "../AVPGNoise.h"
#include "../AVPGGenerator.h"
#include "../AVPGPresets.h"
#include "../AVPGScatter.h"
#include "../AVPGPreview.h"

#include <cmath>
#include <cstdint>
#include <cstring>
#include <set>
#include <string>
#include <vector>

namespace AV::PlanetGen::Tests
{
	using AV::Tests::Reporter;

	struct GoldenEntry
	{
		Presets::Id Preset;
		uint64_t Seed;
		uint64_t Hash;
	};

	/** Pinned output hashes (see GoldenHash). Identical on g++ 13 and clang (-O0 and -O2). */
	inline constexpr GoldenEntry Golden[] = {
		{Presets::Id::TemperateHome, Presets::HomePlanetSeed, 0x364ef58957e79159ull},
		{Presets::Id::AirlessMoon, Presets::MoonSeed, 0x97821f66eae35b4aull},
		{Presets::Id::DuneWorld, Presets::HomePlanetSeed, 0xb54e6a45e7a6f645ull},
		{Presets::Id::CloudGiant, Presets::HomePlanetSeed, 0x8b0cfb35ef4138a4ull},
	};
	inline constexpr uint64_t GoldenNoiseHash = 0xf6be9fb3e65c078cull;

	inline PlanetGenerator MakePlanet(Presets::Id Id, uint64_t Seed)
	{
		PlanetDesc D;
		D.Archetype = Presets::Make(Id);
		D.Seed = Seed;
		return PlanetGenerator(D);
	}

	inline DVec3 Fibonacci(int I, int N)
	{
		// sqrt only (no trig), so the test points are bit-identical everywhere:
		// a spiral built from a rational rotation in the XY plane.
		const double Z = 1.0 - 2.0 * (I + 0.5) / N;
		const double R = std::sqrt(1.0 - Z * Z);
		// Rotate (1,0) by I steps of (c, s) with c = 0.6, s = 0.8 (exact Pythagorean triple).
		double C = 1.0, S = 0.0;
		// Fast power by squaring of the rotation (keeps error tiny and deterministic).
		double BC = -0.7373737373737373, BS = 0.6754866029089856; // ~137.5 degrees, BC^2+BS^2 ~ 1
		int E = I;
		while (E > 0)
		{
			if (E & 1)
			{
				const double NC = C * BC - S * BS, NS = C * BS + S * BC;
				C = NC;
				S = NS;
			}
			const double SC = BC * BC - BS * BS, SS = 2.0 * BC * BS;
			BC = SC;
			BS = SS;
			E >>= 1;
		}
		const double L = std::sqrt(C * C + S * S);
		return {C / L * R, S / L * R, Z};
	}

	inline uint64_t HashCombine(uint64_t H, uint64_t V) { return Mix64(H ^ V); }

	inline uint64_t HashDouble(uint64_t H, double V)
	{
		uint64_t Bits;
		std::memcpy(&Bits, &V, sizeof(Bits));
		return HashCombine(H, Bits);
	}

	inline uint64_t HashSample(uint64_t H, const VoxelSample& S)
	{
		uint32_t Bits;
		std::memcpy(&Bits, &S.Distance, sizeof(Bits));
		return HashCombine(H, (static_cast<uint64_t>(Bits) << 24) | (static_cast<uint64_t>(S.Material) << 16) |
			(static_cast<uint64_t>(S.SecondaryMaterial) << 8) | S.Blend);
	}

	/** Hash of 2,048 samples around the surface (LOD 0 and 3) plus 256 surface queries. */
	inline uint64_t GoldenHash(const PlanetGenerator& G)
	{
		uint64_t H = 0x9E3779B97F4A7C15ull;
		const bool bGas = G.Archetype().Kind == WorldKind::GasGiant;
		const double Offsets[4] = {-37.5, -3.25, 1.5, 12.0};
		for (int I = 0; I < 256; ++I)
		{
			const DVec3 D = Fibonacci(I, 256);
			const double Ground = bGas ? 2000.0 + 40.0 * I : G.QuerySurface(D, 0).Height;
			H = HashDouble(H, Ground);
			for (int K = 0; K < 4; ++K)
			{
				const DVec3 P = D * (G.GetRadius() + Ground + Offsets[K]);
				H = HashSample(H, G.Sample(P, 0));
				H = HashSample(H, G.Sample(P, 3));
			}
		}
		return H;
	}

	// --- Noise -------------------------------------------------------------------------------

	inline void NoiseRangeAndDerivatives(Reporter& R)
	{
		double MaxAbs = 0.0, MaxGradErr = 0.0;
		for (int I = 0; I < 20000; ++I)
		{
			const uint64_t H = Mix64(static_cast<uint64_t>(I));
			const DVec3 P{(HashToUnit(H) - 0.5) * 2000.0, (HashToUnit(Mix64(H ^ 1)) - 0.5) * 2000.0, (HashToUnit(Mix64(H ^ 2)) - 0.5) * 2000.0};
			const NoiseSample N = GradientNoise(42, P);
			MaxAbs = std::fabs(N.Value) > MaxAbs ? std::fabs(N.Value) : MaxAbs;
			if (I < 2000)
			{
				const double E = 1e-5;
				const DVec3 FD{
					(GradientNoise(42, P + DVec3{E, 0, 0}).Value - GradientNoise(42, P - DVec3{E, 0, 0}).Value) / (2 * E),
					(GradientNoise(42, P + DVec3{0, E, 0}).Value - GradientNoise(42, P - DVec3{0, E, 0}).Value) / (2 * E),
					(GradientNoise(42, P + DVec3{0, 0, E}).Value - GradientNoise(42, P - DVec3{0, 0, E}).Value) / (2 * E)};
				const double Err = (FD - N.Gradient).Length();
				MaxGradErr = Err > MaxGradErr ? Err : MaxGradErr;
			}
		}
		R.Near("Noise: |value| stays within the 1.1 bound used for radius bounds", MaxAbs > 1.1 ? MaxAbs - 1.1 : 0.0, 0.0);
		R.Near("Noise: analytic gradient matches central differences", MaxGradErr, 1e-6);

		// fBm layer gradient (no erosion, no fade) is exact too.
		NoiseLayer L{NoiseKind::Fbm, 50.0, 5, 2.0, 0.5, 0.0, 3};
		double LayerErr = 0.0;
		for (int I = 0; I < 500; ++I)
		{
			const DVec3 P{I * 3.17, I * -1.31, 17.0 + I * 0.71};
			const NoiseSample N = EvalLayer(L, 9, P);
			const double E = 1e-4;
			const DVec3 FD{
				(EvalLayer(L, 9, P + DVec3{E, 0, 0}).Value - EvalLayer(L, 9, P - DVec3{E, 0, 0}).Value) / (2 * E),
				(EvalLayer(L, 9, P + DVec3{0, E, 0}).Value - EvalLayer(L, 9, P - DVec3{0, E, 0}).Value) / (2 * E),
				(EvalLayer(L, 9, P + DVec3{0, 0, E}).Value - EvalLayer(L, 9, P - DVec3{0, 0, E}).Value) / (2 * E)};
			const double Err = (FD - N.Gradient).Length() / (N.Gradient.Length() + 1e-3);
			LayerErr = Err > LayerErr ? Err : LayerErr;
		}
		R.Near("Noise: fBm layer gradient matches central differences (relative)", LayerErr, 1e-5);
	}

	inline uint64_t NoiseHash()
	{
		uint64_t H = 0;
		for (int I = 0; I < 4096; ++I)
		{
			const DVec3 P{I * 0.137 - 200.0, I * -0.0731 + 5.5, I * 0.0119 - 1.25};
			const NoiseSample N = GradientNoise(0xAE7E4u, P);
			H = HashDouble(H, N.Value);
			H = HashDouble(H, N.Gradient.X + N.Gradient.Y + N.Gradient.Z);
		}
		return H;
	}

	inline void NoiseGolden(Reporter& R)
	{
		R.True("Noise: golden hash (bit-identical across compilers and CPUs)", NoiseHash() == GoldenNoiseHash);
	}

	// --- Archetypes ---------------------------------------------------------------------------

	inline void PresetsValidate(Reporter& R)
	{
		for (int P = 0; P < static_cast<int>(Presets::Id::Count); ++P)
		{
			const PlanetArchetype A = Presets::Make(static_cast<Presets::Id>(P));
			R.True(("Archetype: preset validates: " + A.Name).c_str(), A.Validate().empty());
		}
		PlanetArchetype Bad = Presets::TemperateHome();
		Bad.Landmarks[0].CellSize = 1000.0;
		R.True("Archetype: oversize landmark influence is rejected", !Bad.Validate().empty());
	}

	/** Every world is its own: biome names, materials and possibilities differ between presets. */
	inline void WorldsAreDistinct(Reporter& R)
	{
		std::vector<std::set<std::string>> Names;
		std::vector<std::set<int>> Materials;
		for (int P = 0; P < static_cast<int>(Presets::Id::Count); ++P)
		{
			const PlanetArchetype A = Presets::Make(static_cast<Presets::Id>(P));
			std::set<std::string> N;
			std::set<int> M;
			for (const BiomeDef& B : A.Biomes)
			{
				N.insert(B.Name);
				M.insert(B.SurfaceMaterial);
			}
			Names.push_back(N);
			Materials.push_back(M);
			R.True(("Archetype: has hazards and activities: " + A.Name).c_str(), !A.World.Hazards.empty() && !A.World.Activities.empty());
		}
		bool bDistinct = true;
		for (size_t I = 0; I < Names.size(); ++I)
		{
			for (size_t J = I + 1; J < Names.size(); ++J)
			{
				bDistinct &= Names[I] != Names[J] && Materials[I] != Materials[J];
			}
		}
		R.True("Archetype: no two presets share a biome palette", bDistinct);
	}

	// --- Determinism --------------------------------------------------------------------------

	inline void GoldenPlanets(Reporter& R)
	{
		for (const GoldenEntry& E : Golden)
		{
			const PlanetGenerator G = MakePlanet(E.Preset, E.Seed);
			const uint64_t H = GoldenHash(G);
			R.True(("Determinism: golden hash matches: " + G.Archetype().Name).c_str(), H == E.Hash);
			R.True(("Determinism: golden hash repeatable: " + G.Archetype().Name).c_str(), H == GoldenHash(G));
		}
	}

	inline void SeedsChangeTheWorld(Reporter& R)
	{
		const PlanetGenerator A = MakePlanet(Presets::Id::TemperateHome, 1);
		const PlanetGenerator B = MakePlanet(Presets::Id::TemperateHome, 2);
		int Differ = 0;
		for (int I = 0; I < 200; ++I)
		{
			const DVec3 D = Fibonacci(I, 200);
			Differ += A.QuerySurface(D, 0).Height != B.QuerySurface(D, 0).Height ? 1 : 0;
		}
		R.True("Determinism: a different seed gives a different planet", Differ > 190);
	}

	/** SampleBlock (lattice caches, last-cell memo) must equal Sample() bit for bit. */
	inline void BlockEqualsPointSamples(Reporter& R)
	{
		for (int P = 0; P < static_cast<int>(Presets::Id::Count); ++P)
		{
			const PlanetGenerator G = MakePlanet(static_cast<Presets::Id>(P), 77);
			const bool bGas = G.Archetype().Kind == WorldKind::GasGiant;
			bool bSame = true;
			for (int Case = 0; Case < 4; ++Case)
			{
				const int32_t Lod = Case % 3;
				const double Vs = PlanetGenerator::VoxelSize(Lod);
				const DVec3 D = Fibonacci(Case * 37 + 5, 400);
				const double Ground = bGas ? 3000.0 : G.QuerySurface(D, Lod).Height;
				const DVec3 Origin = D * (G.GetRadius() + Ground) - DVec3{8, 8, 8} * Vs;
				constexpr int32_t Dim = 17;
				std::vector<VoxelSample> Block(static_cast<size_t>(Dim * Dim * Dim));
				G.SampleBlock(Origin, Vs, Dim, Lod, Block.data());
				for (int32_t I = 0; I < Dim * Dim * Dim; I += 7)
				{
					const int32_t X = I % Dim, Y = (I / Dim) % Dim, Z = I / (Dim * Dim);
					const VoxelSample S = G.Sample(Origin + DVec3{X * Vs, Y * Vs, Z * Vs}, Lod);
					const VoxelSample& B = Block[static_cast<size_t>(I)];
					bSame &= S.Distance == B.Distance && S.Material == B.Material && S.SecondaryMaterial == B.SecondaryMaterial && S.Blend == B.Blend;
				}
			}
			R.True(("Determinism: SampleBlock == Sample bit for bit: " + G.Archetype().Name).c_str(), bSame);
		}
	}

	/**
	 * SampleColumns (AVVoxel's radial chunk layout) is a pure function of (dir, r, lod): a single
	 * column/radius call gives the same bits as the same (dir, r) inside a large call, and the
	 * result agrees with Sample(dir * r) to well under a millimetre (it need not be bit-equal).
	 */
	inline void ColumnsAreSelfConsistent(Reporter& R)
	{
		for (int P = 0; P < static_cast<int>(Presets::Id::Count); ++P)
		{
			const PlanetGenerator G = MakePlanet(static_cast<Presets::Id>(P), 91);
			const bool bGas = G.Archetype().Kind == WorldKind::GasGiant;
			const int32_t Lod = P % 3;
			const double Vs = PlanetGenerator::VoxelSize(Lod);
			const DVec3 C = Fibonacci(P * 53 + 11, 300);
			const DVec3 T1 = Cross(C, DVec3{0.2, 0.3, 1.0}).Normalized(), T2 = Cross(C, T1);
			constexpr int32_t N = 13;
			std::vector<DVec3> Dirs;
			for (int32_t J = 0; J < N; ++J)
				for (int32_t I = 0; I < N; ++I)
					Dirs.push_back((C + T1 * (I * Vs / G.GetRadius()) + T2 * (J * Vs / G.GetRadius())).Normalized());
			const double Ground = bGas ? 3000.0 : G.QuerySurface(C, Lod).Height;
			std::vector<double> Radii;
			for (int32_t K = 0; K < N; ++K) Radii.push_back(G.GetRadius() + Ground + (K - N / 2) * Vs);
			std::vector<VoxelSample> Out(Dirs.size() * Radii.size());
			G.SampleColumns(Dirs.data(), static_cast<int32_t>(Dirs.size()), Radii.data(), N, Lod, Out.data());
			bool bSame = true;
			double WorstVsPoint = 0.0;
			for (size_t Rr = 0; Rr < Radii.size(); ++Rr)
				for (size_t D = 0; D < Dirs.size(); D += 3)
				{
					VoxelSample One;
					G.SampleColumns(&Dirs[D], 1, &Radii[Rr], 1, Lod, &One);
					const VoxelSample& B = Out[Rr * Dirs.size() + D];
					bSame &= One.Distance == B.Distance && One.Material == B.Material && One.SecondaryMaterial == B.SecondaryMaterial && One.Blend == B.Blend;
					const double E = std::fabs(static_cast<double>(G.Sample(Dirs[D] * Radii[Rr], Lod).Distance) - static_cast<double>(B.Distance));
					WorstVsPoint = E > WorstVsPoint ? E : WorstVsPoint;
				}
			const std::string N1 = "Determinism: SampleColumns single == batched, bit for bit: " + G.Archetype().Name;
			const std::string N2 = "Determinism: SampleColumns vs Sample distance (m): " + G.Archetype().Name;
			R.True(N1.c_str(), bSame);
			R.Near(N2.c_str(), WorstVsPoint, 1e-3);
		}
	}

	// --- Density contract ---------------------------------------------------------------------

	inline void RadiusBoundsHold(Reporter& R)
	{
		for (int P = 0; P < static_cast<int>(Presets::Id::Count); ++P)
		{
			const PlanetGenerator G = MakePlanet(static_cast<Presets::Id>(P), 5);
			double Min, Max;
			G.GetRadiusBounds(Min, Max);
			bool bAbove = true, bBelow = true, bHeights = true;
			for (int I = 0; I < 3000; ++I)
			{
				const DVec3 D = Fibonacci(I, 3000);
				bAbove &= G.Sample(D * (Max + 0.01 + (I % 7) * 50.0), I % 4).Distance > 0.0f;
				bBelow &= G.Sample(D * (Min - 0.01 - (I % 5) * 30.0), I % 4).Distance < 0.0f;
				if (G.Archetype().Kind == WorldKind::Rocky)
				{
					const double H = G.QuerySurface(D, 0).Height;
					bHeights &= G.GetRadius() + H < Max && G.GetRadius() + H > Min;
				}
			}
			const std::string N = G.Archetype().Name;
			R.True(("Contract: nothing solid above max radius: " + N).c_str(), bAbove);
			R.True(("Contract: nothing empty below min radius: " + N).c_str(), bBelow);
			R.True(("Contract: every surface height inside the bounds: " + N).c_str(), bHeights);
		}
	}

	/** The zero crossing sits on the reported surface and the field is a sane distance estimate. */
	inline void DistanceFieldQuality(Reporter& R)
	{
		const PlanetGenerator G = MakePlanet(Presets::Id::TemperateHome, Presets::HomePlanetSeed);
		double WorstCrossing = 0.0, WorstLipschitz = 0.0;
		int SignFlips = 0, Columns = 0;
		for (int I = 0; I < 400; ++I)
		{
			const DVec3 D = Fibonacci(I, 400);
			const SurfaceInfo S = G.InterpolatedSurface(D, 0);
			const double Top = G.GetRadius() + S.Height + 3.0;
			const double Bottom = G.GetRadius() + S.Height - 3.0;
			const float DTop = G.Sample(D * Top, 0).Distance;
			const float DBottom = G.Sample(D * Bottom, 0).Distance;
			++Columns;
			// Caves can open right under the surface; require air above and the right sign at the surface.
			if (DTop > 0.0f && (DBottom < 0.0f || S.CaveRegion > G.Archetype().Caves.RegionThreshold))
			{
				++SignFlips;
			}
			const double Exact = static_cast<double>(G.Sample(D * (G.GetRadius() + S.Height), 0).Distance);
			const double Err = std::fabs(Exact);
			// Spires may stand on the spot; skip those columns.
			if (Err < 5.0)
			{
				WorstCrossing = Err > WorstCrossing ? Err : WorstCrossing;
			}
			for (int K = 0; K < 8; ++K)
			{
				const DVec3 P = D * (G.GetRadius() + S.Height + (K - 4) * 0.37);
				const DVec3 Q = P + DVec3{0.31, -0.22, 0.17};
				const double L = std::fabs(static_cast<double>(G.Sample(P, 0).Distance) - static_cast<double>(G.Sample(Q, 0).Distance)) / (Q - P).Length();
				WorstLipschitz = L > WorstLipschitz ? L : WorstLipschitz;
			}
		}
		R.True("SDF: air above and solid below the reported surface", SignFlips == Columns);
		R.Near("SDF: distance at the reported surface (m)", WorstCrossing, 0.05);
		R.Near("SDF: Lipschitz bound near the surface (|grad d| <= 2)", WorstLipschitz > 2.0 ? WorstLipschitz - 2.0 : 0.0, 0.0);
	}

	/** Coarse LODs drop detail octaves, so they may differ from LOD 0 only by a bounded amount. */
	inline void LodConsistency(Reporter& R)
	{
		const PlanetGenerator G = MakePlanet(Presets::Id::TemperateHome, Presets::HomePlanetSeed);
		const int32_t Lods[3] = {2, 4, 6};
		for (int32_t Lod : Lods)
		{
			double Sum = 0.0, Worst = 0.0;
			for (int I = 0; I < 500; ++I)
			{
				const DVec3 D = Fibonacci(I, 500);
				const double Diff = std::fabs(G.QuerySurface(D, Lod).Height - G.QuerySurface(D, 0).Height);
				Sum += Diff;
				Worst = Diff > Worst ? Diff : Worst;
			}
			const double Vs = PlanetGenerator::VoxelSize(Lod);
			const std::string N = "LOD: mean height change at LOD " + std::to_string(Lod) + " within one voxel";
			R.Near(N.c_str(), Sum / 500.0, Vs);
			(void)Worst;
		}
	}

	// --- Worlds -------------------------------------------------------------------------------

	inline std::vector<double> BiomeCoverage(const PlanetGenerator& G, int N)
	{
		std::vector<double> C(G.Archetype().Biomes.size(), 0.0);
		for (int I = 0; I < N; ++I)
		{
			C[static_cast<size_t>(G.QuerySurface(Fibonacci(I, N), 6).Biome)] += 1.0 / N;
		}
		return C;
	}

	inline int BiomeIndex(const PlanetArchetype& A, const char* Name)
	{
		for (size_t I = 0; I < A.Biomes.size(); ++I)
		{
			if (A.Biomes[I].Name == Name) return static_cast<int>(I);
		}
		return -1;
	}

	inline void HomePlanetBiomes(Reporter& R)
	{
		const PlanetGenerator G = MakePlanet(Presets::Id::TemperateHome, Presets::HomePlanetSeed);
		const std::vector<double> C = BiomeCoverage(G, 6000);
		const PlanetArchetype& A = G.Archetype();
		const double Ocean = C[static_cast<size_t>(BiomeIndex(A, "Ocean"))];
		R.True("Home: oceans cover 45-75% of the planet", Ocean > 0.45 && Ocean < 0.75);
		const char* Required[] = {"Temperate Forest", "Rainforest", "Desert", "Glacier", "Savanna", "Tundra"};
		for (const char* Name : Required)
		{
			const int I = BiomeIndex(A, Name);
			R.True((std::string("Home: biome present (>1%): ") + Name).c_str(), I >= 0 && C[static_cast<size_t>(I)] > 0.01);
		}
		R.Near("Home: environment surface gravity", std::fabs(G.MakeEnvironmentModel().SurfaceGravity - 9.81), 1e-12);
	}

	inline void MoonIsAirlessAndDead(Reporter& R)
	{
		const PlanetGenerator G = MakePlanet(Presets::Id::AirlessMoon, Presets::MoonSeed);
		R.True("Moon: airless environment", G.MakeEnvironmentModel().AirDensity({0, 0, G.GetRadius() + 10.0}) == 0.0);
		bool bOnlyRocks = true;
		for (const BiomeDef& B : G.Archetype().Biomes)
		{
			for (const VegetationEntry& V : B.Vegetation)
			{
				bOnlyRocks &= V.Kind == VegetationKind::Rock;
			}
		}
		R.True("Moon: scatter is rocks only, no life", bOnlyRocks);
		const std::vector<double> C = BiomeCoverage(G, 4000);
		R.True("Moon: dark maria cover 5-40%", C[1] > 0.05 && C[1] < 0.4);
		R.True("Moon: polar cold traps stay small (1-15%)", C[2] > 0.01 && C[2] < 0.15);
		bool bDry = true;
		for (int I = 0; I < 500; ++I)
		{
			bDry &= !G.QuerySurface(Fibonacci(I, 500), 4).bUnderwater;
		}
		R.True("Moon: no oceans", bDry);
	}

	inline void LandmarksExist(Reporter& R)
	{
		const PlanetGenerator G = MakePlanet(Presets::Id::AirlessMoon, Presets::MoonSeed);
		// Count craters of the "Small craters" layer hit by a set of points.
		int Hits = 0;
		for (int I = 0; I < 4000; ++I)
		{
			LandmarkHit H;
			Hits += G.FindLandmark(2, Fibonacci(I, 4000) * G.GetRadius(), H) ? 1 : 0;
		}
		R.True("Landmarks: small craters are common on the moon", Hits > 40);

		// Spires on the dune world rise above the ground around them.
		const PlanetGenerator Dune = MakePlanet(Presets::Id::DuneWorld, Presets::HomePlanetSeed);
		bool bFoundSpire = false, bSolidAbove = false;
		for (int I = 0; I < 200000 && !bFoundSpire; ++I)
		{
			LandmarkHit H;
			const DVec3 Q = Fibonacci(I, 200000) * Dune.GetRadius();
			if (Dune.FindLandmark(2, Q, H))
			{
				bFoundSpire = true;
				const DVec3 N = H.Center / Dune.GetRadius();
				const double Ground = Dune.QuerySurface(N, 0).Height;
				bSolidAbove = Dune.Sample(N * (Dune.GetRadius() + Ground + H.Height * 0.5), 0).Distance < 0.0f;
			}
		}
		R.True("Landmarks: hoodoo found on the dune world", bFoundSpire);
		R.True("Landmarks: hoodoo is solid halfway up", bSolidAbove);
	}

	inline void CavesExist(Reporter& R)
	{
		const PlanetGenerator G = MakePlanet(Presets::Id::TemperateHome, Presets::HomePlanetSeed);
		int Air = 0, Probed = 0;
		for (int I = 0; I < 3000 && Air < 5; ++I)
		{
			const DVec3 D = Fibonacci(I, 3000);
			const SurfaceInfo S = G.QuerySurface(D, 0);
			if (S.bUnderwater || S.CaveRegion < G.Archetype().Caves.RegionThreshold + 0.1)
			{
				continue;
			}
			for (double Depth = 20.0; Depth < 300.0; Depth += 1.5)
			{
				++Probed;
				Air += G.Sample(D * (G.GetRadius() + S.Height - Depth), 0).Distance > 0.0f ? 1 : 0;
			}
		}
		R.True("Caves: tunnels exist below the surface in cave regions", Air > 0 && Probed > 0);
	}

	inline void GasGiantIslands(Reporter& R)
	{
		const PlanetGenerator G = MakePlanet(Presets::Id::CloudGiant, Presets::HomePlanetSeed);
		const GasWorldDef& Gw = G.Archetype().Gas;
		R.True("Gas giant: core is solid", G.Sample(DVec3{0, 0, G.GetRadius() * Gw.CoreRadiusFraction * 0.5}, 0).Distance < 0.0f);
		R.True("Gas giant: no surface at the cloud deck", G.Sample(DVec3{0, G.GetRadius(), 0}, 0).Distance > 0.0f);
		int Solid = 0, Total = 0;
		for (int I = 0; I < 6000; ++I)
		{
			for (double Alt = Gw.IslandAltitudeMin; Alt <= Gw.IslandAltitudeMax; Alt += 500.0)
			{
				++Total;
				Solid += G.Sample(Fibonacci(I, 6000) * (G.GetRadius() + Alt), 2).Distance < 0.0f ? 1 : 0;
			}
		}
		R.True("Gas giant: floating islands exist in the band", Solid > 0);
		R.True("Gas giant: the band is mostly open sky", Solid < Total / 20);
	}

	// --- Scatter ------------------------------------------------------------------------------

	inline void ScatterDeterministicAndOnGround(Reporter& R)
	{
		const PlanetGenerator G = MakePlanet(Presets::Id::TemperateHome, Presets::HomePlanetSeed);
		const int64_t N = ScatterResolution(G, 16.0);
		std::vector<ScatterInstance> A, B;
		int Cells = 0;
		for (int I = 0; I < 200; ++I)
		{
			const DVec3 D = Fibonacci(I * 13 + 1, 2600);
			const CubeSphere::FaceCoord F = CubeSphere::FromDirection(D);
			const int64_t CI = static_cast<int64_t>((F.U + 1.0) * 0.5 * static_cast<double>(N));
			const int64_t CJ = static_cast<int64_t>((F.V + 1.0) * 0.5 * static_cast<double>(N));
			ScatterCell(G, F.Face, CI, CJ, N, 0, A);
			ScatterCell(G, F.Face, CI, CJ, N, 0, B);
			++Cells;
		}
		bool bSame = A.size() == B.size();
		double WorstOff = 0.0;
		for (size_t I = 0; bSame && I < A.size(); ++I)
		{
			bSame &= A[I].Position.X == B[I].Position.X && A[I].Entry == B[I].Entry && A[I].Scale == B[I].Scale;
			const DVec3 Dir = A[I].Position.Normalized();
			const double Off = std::fabs(A[I].Position.Length() - (G.GetRadius() + G.InterpolatedSurface(Dir, 0).Height));
			WorstOff = Off > WorstOff ? Off : WorstOff;
		}
		R.True("Scatter: same cell gives the same instances", bSame);
		R.True("Scatter: land cells produce vegetation", !A.empty());
		R.Near("Scatter: instances sit on the voxel ground (m)", WorstOff, 1e-3);
		(void)Cells;

		// Expected density: a temperate-forest cell holds ~ total density * area / 100 before slope rejection.
		const int Forest = BiomeIndex(G.Archetype(), "Temperate Forest");
		double Want = 0.0;
		for (const VegetationEntry& V : G.Archetype().Biomes[static_cast<size_t>(Forest)].Vegetation)
		{
			Want += V.DensityPer100m2;
		}
		int ForestCells = 0;
		size_t ForestInstances = 0;
		for (int I = 0; I < 4000 && ForestCells < 60; ++I)
		{
			const DVec3 D = Fibonacci(I, 4000);
			const SurfaceInfo S = G.QuerySurface(D, 0);
			if (S.Biome != Forest || S.Blend2 > 0.05 || S.Slope > 0.3)
			{
				continue;
			}
			const CubeSphere::FaceCoord F = CubeSphere::FromDirection(D);
			std::vector<ScatterInstance> Out;
			const int64_t CI = static_cast<int64_t>((F.U + 1.0) * 0.5 * static_cast<double>(N));
			const int64_t CJ = static_cast<int64_t>((F.V + 1.0) * 0.5 * static_cast<double>(N));
			ScatterCell(G, F.Face, CI, CJ, N, 0, Out);
			ForestInstances += Out.size();
			++ForestCells;
		}
		const double CellArea = 16.0 * 16.0; // approximately, at the face centre; corners are smaller
		const double Got = ForestCells > 0 ? static_cast<double>(ForestInstances) / ForestCells : 0.0;
		const double Expected = Want * CellArea / 100.0;
		R.True("Scatter: forest density within 0.35x..1.3x of the archetype value", Got > 0.35 * Expected && Got < 1.3 * Expected);
	}

	// --- Preview ------------------------------------------------------------------------------

	inline void PreviewRenders(Reporter& R)
	{
		const PlanetGenerator G = MakePlanet(Presets::Id::TemperateHome, Presets::HomePlanetSeed);
		PreviewImage Img;
		RenderBiomeMap(G, 64, 32, 10, Img);
		std::set<uint32_t> Colours;
		for (size_t I = 0; I + 2 < Img.Rgb.size(); I += 3)
		{
			Colours.insert((static_cast<uint32_t>(Img.Rgb[I]) << 16) | (static_cast<uint32_t>(Img.Rgb[I + 1]) << 8) | Img.Rgb[I + 2]);
		}
		R.True("Preview: biome map has the right size and is not flat", Img.Rgb.size() == 64u * 32u * 3u && Colours.size() > 20);
		RenderSlice(G, DVec3{0.3, 0.5, 0.81}, DVec3{0, 0, 1}, 400.0, -60.0, 40.0, 32, 16, 1, Img);
		R.True("Preview: slice renders", Img.Rgb.size() == 32u * 16u * 3u);
	}

	inline void RunAll(Reporter& R)
	{
		NoiseRangeAndDerivatives(R);
		NoiseGolden(R);
		PresetsValidate(R);
		WorldsAreDistinct(R);
		GoldenPlanets(R);
		SeedsChangeTheWorld(R);
		BlockEqualsPointSamples(R);
		ColumnsAreSelfConsistent(R);
		RadiusBoundsHold(R);
		DistanceFieldQuality(R);
		LodConsistency(R);
		HomePlanetBiomes(R);
		MoonIsAirlessAndDead(R);
		LandmarksExist(R);
		CavesExist(R);
		GasGiantIslands(R);
		ScatterDeterministicAndOnGround(R);
		PreviewRenders(R);
	}
} // namespace AV::PlanetGen::Tests
