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
#include "../AVPGHazards.h"

#include <cmath>
#include <cstdint>
#include <cstring>
#include <algorithm>
#include <atomic>
#include <set>
#include <string>
#include <thread>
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

	/**
	 * Pinned output hashes (see GoldenHash). Identical on g++ 13, clang and MSVC, with and without
	 * AV_PG_NO_SIMD. Re-pinned 2026-12-05 for generation v2 of caves (tube distance interpolated
	 * per cave-lattice node instead of the raw fields; surfaces moved 5 mm on average, < 0.2 m
	 * worst case near the surface). The gas giant has no caves and kept its hash.
	 */
	inline constexpr GoldenEntry Golden[] = {
		// Re-pinned 2026-12-23: sand and silt blend on the sea floor (Ocean and Beach altitude fades). Heights
		// moved in 62 of 300,000 sampled places, by at most 0.35 m; elsewhere only the material changed.
		// Re-pinned 2026-12-24: tunnels keep their cover under beaches and the sea bed.
		// Home re-pinned 2026-12-26: turf and soft rock edges from the ecology (materials only, distances identical), then
		// alpine valleys and lasting snow (heights change inside a valley's reach only, materials also on high cold ground).
		// Home (with its trails and map) re-pinned 2026-12-31: dry grass in savanna, scrub, tundra and alps (materials only),
		// then the pools and hummocks of its marshes (heights change in the wetland only; on the map its hills are lower too).
		// Home and DuneWorld re-pinned 2026-12-25: tunnel mouths show soil and weathered rock (materials only).
		{Presets::Id::TemperateHome, Presets::HomePlanetSeed, 0x40f2c53efb59e490ull},
		// The moon, DuneWorld and the volcanic world re-pinned 2026-12-24: every biome altitude limit fades (SoftenBiomeBorders).
		{Presets::Id::AirlessMoon, Presets::MoonSeed, 0x88dbfa34904b26ccull},
		{Presets::Id::DuneWorld, Presets::HomePlanetSeed, 0x15e0cc59c25b4543ull},
		{Presets::Id::CloudGiant, Presets::HomePlanetSeed, 0x8b0cfb35ef4138a4ull},
		// Pinned 2026-12-09 when the volcanic world and the ice moon were added (volcano landmarks).
		{Presets::Id::VolcanicWorld, Presets::CinderSeed, 0xd91f019d31b0f57eull},
		{Presets::Id::FrozenMoon, Presets::RimeSeed, 0x8af5ecd92588a572ull},
	};
	inline constexpr uint64_t GoldenNoiseHash = 0xf6be9fb3e65c078cull;

	/**
	 * A preset without its animal trails: a cell of trails takes tens of milliseconds, too much for tests that
	 * look at thousands of places. The Trails tests cover them.
	 */
	inline PlanetGenerator MakePlanet(Presets::Id Id, uint64_t Seed)
	{
		PlanetDesc D;
		D.Archetype = Presets::Make(Id);
		D.Archetype.Trails.bEnabled = false;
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

	/**
	 * No hard line where two biomes meet: walking across a border, the share of the biome left behind must
	 * not jump. DuneWorld's sand met its salt pans with a 73 % jump and a 5 m step in the ground.
	 */
	inline void BiomeBordersAreSoft(Reporter& R)
	{
		for (const GoldenEntry& E : Golden)
		{
			const PlanetGenerator G = MakePlanet(E.Preset, E.Seed);
			if (G.Archetype().Kind != WorldKind::Rocky)
			{
				continue;
			}
			constexpr double Step = 50.0; // m
			const double InvR = 1.0 / G.Archetype().DefaultRadius;
			int Borders = 0, Hard = 0;
			for (int L = 0; L < 40; ++L)
			{
				const DVec3 D = Fibonacci(L, 40);
				const DVec3 T = DVec3{-D.Y, D.X, 0.0}.Normalized();
				const auto At = [&](double S) { return G.QuerySurface((D + T * (S * InvR)).Normalized(), 0); };
				SurfaceInfo Prev = At(0.0);
				for (double S = Step; S < 30000.0; S += Step)
				{
					const SurfaceInfo Here = At(S);
					if (Here.Biome != Prev.Biome)
					{
						double Lo = S - Step, Hi = S;
						for (int I = 0; I < 18; ++I)
						{
							const double Mid = 0.5 * (Lo + Hi);
							(At(Mid).Biome == Prev.Biome ? Lo : Hi) = Mid;
						}
						const SurfaceInfo A = At(Lo), B = At(Hi);
						const double Before = 1.0 - A.Blend2;
						const double After = B.Biome2 == A.Biome ? B.Blend2 : 0.0;
						++Borders;
						Hard += Before - After > 0.1 ? 1 : 0;
					}
					Prev = Here;
				}
			}
			R.True(("Biomes: borders found: " + G.Archetype().Name).c_str(), Borders > 0);
			R.True(("Biomes: no hard border: " + G.Archetype().Name).c_str(), Hard == 0);
		}
	}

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

	/**
	 * Coarse LODs evaluate macro fields at the ground node (DirectMacro). Keep that out of the
	 * LODs the golden hashes pin, and check it really is the exact macro value there.
	 */
	inline void DirectMacroOnlyWhenCoarse(Reporter& R)
	{
		bool bOk = true;
		for (int P = 0; P < static_cast<int>(Presets::Id::Count); ++P)
		{
			const PlanetGenerator G = MakePlanet(static_cast<Presets::Id>(P), 3);
			for (int32_t Lod = 0; Lod <= 3; ++Lod)
			{
				bOk &= !G.DirectMacro(Lod);
			}
			bOk &= G.DirectMacro(12);
		}
		R.True("Macro: direct evaluation only at coarse LODs (never at golden LODs 0..3)", bOk);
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
	 * What ColumnBounds and NoTunnel promise about chunks holds for every sample in them: AVVoxel leaves such chunks
	 * out, so a wrong promise would be a hole in the ground. Stacks from the deep to the air, at places of every kind.
	 */
	inline void ColumnBoundsHold(Reporter& R, const PlanetGenerator& G, const std::vector<DVec3>& Places, const char* What)
	{
		int Wrong = 0, Sure = 0, Rock = 0, Open = 0;
		constexpr int32_t N = 17;
		for (size_t P = 0; P < Places.size(); ++P)
		{
			const int32_t Lod = static_cast<int32_t>(P % 5);
			const double Vs = PlanetGenerator::VoxelSize(Lod), Size = (N - 1) * Vs;
			const DVec3 C = Places[P];
			const DVec3 T1 = Cross(C, DVec3{0.2, 0.3, 1.0}).Normalized(), T2 = Cross(C, T1);
			std::vector<DVec3> Dirs;
			for (int32_t J = 0; J < N; ++J)
				for (int32_t I = 0; I < N; ++I)
					Dirs.push_back((C + T1 * ((I - N / 2) * Vs / G.GetRadius()) + T2 * ((J - N / 2) * Vs / G.GetRadius())).Normalized());
			PlanetGenerator::ColumnRange B;
			if (!G.ColumnBounds(Dirs.data(), N * N, Lod, B))
			{
				Wrong += G.Archetype().Kind == WorldKind::GasGiant ? 0 : 1;
				continue;
			}
			const double Ground = G.GetRadius() + G.InterpolatedSurface(C, Lod).Height;
			std::vector<VoxelSample> Out(static_cast<size_t>(N) * N * N);
			for (int32_t K = -14; K <= 6; ++K)
			{
				double Radii[N];
				for (int32_t I = 0; I < N; ++I) Radii[I] = Ground + K * Size * 0.7 + I * Vs;
				const double Top = Radii[N - 1];
				const bool bAir = Radii[0] >= B.AirAbove, bSolid = Top <= B.SolidBelow;
				const bool bRock = !bAir && !bSolid && Top <= B.TunnelBelow && G.NoTunnel(Dirs.data(), N * N, Radii[0], Top, Lod);
				if (!bAir && !bSolid && !bRock)
				{
					++Open;
					continue;
				}
				++Sure;
				Rock += bRock ? 1 : 0;
				G.SampleColumns(Dirs.data(), N * N, Radii, N, Lod, Out.data());
				for (const VoxelSample& S : Out)
				{
					// AVVoxel rounds to 1/128 voxel before it looks at the sign.
					const bool bReadsSolid = static_cast<double>(S.Distance) < -Vs / 256.0;
					if (bReadsSolid == bAir)
					{
						++Wrong;
						break;
					}
				}
			}
		}
		char Buf[200];
		std::snprintf(Buf, sizeof(Buf), "Column bounds: %s: %d blocks promised (%d between tunnels), %d wrong, %d left open", What, Sure, Rock, Wrong, Open);
		R.True(Buf, Wrong == 0 && (Sure > Open || G.Archetype().Kind == WorldKind::GasGiant));
	}

	inline std::vector<RuinSite> FindSomeRuins(const PlanetGenerator& G, int Probes, double SearchRadius, size_t Want);

	inline void ColumnBoundsHoldEverywhere(Reporter& R)
	{
		for (int P = 0; P < static_cast<int>(Presets::Id::Count); ++P)
		{
			const PlanetGenerator G = MakePlanet(static_cast<Presets::Id>(P), Presets::HomePlanetSeed);
			std::vector<DVec3> Places;
			for (int I = 0; I < 120; ++I) Places.push_back(Fibonacci(I, 120));
			if (G.Archetype().Kind != WorldKind::GasGiant)
			{
				for (const RuinSite& S : FindSomeRuins(G, 300, 6000.0, 15)) Places.push_back(S.Up);
				for (int I = 0, Found = 0; I < 4000 && Found < 60; ++I)
				{
					const DVec3 D = Fibonacci(I, 4000);
					if (G.QuerySurface(D, 4).CaveRegion > G.Archetype().Caves.RegionThreshold + 0.1)
					{
						Places.push_back(D);
						++Found;
					}
				}
				for (size_t L = 0; L < G.Archetype().Landmarks.size(); ++L)
				{
					std::vector<LandmarkHit> Hits;
					if (G.Archetype().Landmarks[L].Kind == LandmarkKind::Spire)
					{
						G.EnumerateLandmarks(L, Hits);
					}
					for (size_t I = 0; I < Hits.size() && I < 15; ++I) Places.push_back(Hits[I].Center.Normalized());
				}
			}
			ColumnBoundsHold(R, G, Places, G.Archetype().Name.c_str());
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

	/** FastFloor must be std::floor bit for bit, signed zero included. */
	inline void FastFloorIsExact(Reporter& R)
	{
		const double Cases[] = {0.0, -0.0, 0.5, -0.5, 1.0, -1.0, 0.999999999999, -0.999999999999, 1e-300, -1e-300,
			123456.75, -123456.75, 3.9e15, -3.9e15, 4.0e15 + 0.5, -4.0e15 - 0.5, 1e300, -1e300, 4503599627370495.5};
		bool bOk = true;
		for (const double V : Cases)
		{
			const double A = FastFloor(V), B = std::floor(V);
			uint64_t BA = 0, BB = 0;
			std::memcpy(&BA, &A, 8);
			std::memcpy(&BB, &B, 8);
			bOk &= BA == BB;
		}
		uint64_t H = 0x1234567ull;
		for (int32_t I = 0; I < 200000; ++I)
		{
			H = Mix64(H + 1);
			const double V = (HashToUnit(H) - 0.5) * std::ldexp(1.0, static_cast<int>(H >> 58) - 20);
			const double A = FastFloor(V), B = std::floor(V);
			bOk &= std::memcmp(&A, &B, 8) == 0;
		}
		R.True("Noise: FastFloor == std::floor bit for bit (signed zero, huge values)", bOk);
	}

	/**
	 * Two lakes whose cells share a CornerHash must not stand in for each other in a thread's memo: chunks made on such a
	 * thread kept their dry ground, square pieces of it standing in the lake (Kanpeki, 2026-12-25).
	 */
	inline void LakesNeverSwapInMemos(Reporter& R)
	{
		const PlanetGenerator G = MakePlanet(Presets::Id::TemperateHome, Presets::HomePlanetSeed);
		std::vector<LakeSite> Lakes;
		G.LakesNear(DVec3{-482693.80, -15311.64, 130531.71}, 30000.0, Lakes);
		int32_t Twins = 0;
		bool bOk = true, bIds = true;
		for (const LakeSite& A : Lakes)
		{
			// The mirrored cells: two indices with their signs turned (cell -1 - i holds the mirrored place, -i shares the hash).
			const double Cell = G.Archetype().Lakes.CellSize;
			for (const DVec3& M : {DVec3{1, -1, -1}, DVec3{-1, 1, -1}, DVec3{-1, -1, 1}})
			{
				const DVec3 C{std::floor(A.Centre.X / Cell), std::floor(A.Centre.Y / Cell), std::floor(A.Centre.Z / Cell)};
				const DVec3 Mid{(C.X * M.X + 0.5) * Cell, (C.Y * M.Y + 0.5) * Cell, (C.Z * M.Z + 0.5) * Cell};
				std::vector<LakeSite> There;
				G.LakesNear(Mid, Cell, There);
				for (const LakeSite& B : There)
				{
					bIds &= B.Id != A.Id;
				}
				// Whatever that cell holds, a lake or none: ask along its sphere patch first, then at the lake.
				const ThreadContextLease Lease(G.CacheId());
				LakeSite Out;
				for (double U = -0.5; U <= 0.5; U += 0.05)
				{
					for (double V = -0.5; V <= 0.5; V += 0.05)
					{
						const DVec3 N = Mid.Normalized();
						const DVec3 T1 = Cross(N, DVec3{0.3, 0.9, 0.31}).Normalized(), T2 = Cross(N, T1);
						G.FindLakeSite((Mid + (T1 * U + T2 * V) * Cell).Normalized() * G.GetRadius(), Lease.Get(), Out);
					}
				}
				Twins += There.empty() ? 0 : 1;
				bOk &= G.FindLakeSite(A.Centre, Lease.Get(), Out) && Out.Centre.X == A.Centre.X && Out.Level == A.Level;
			}
		}
		R.True("Lakes: a cell's lake never answers for its mirrored cell", bOk && Lakes.size() > 3 && Twins > 0);
		R.True("Lakes: ids differ between mirrored cells", bIds);
	}

	/** GradientNoise2 lanes must equal two scalar GradientNoise calls bit for bit. */
	inline void NoisePairIsExact(Reporter& R)
	{
		bool bOk = true;
		uint64_t H = 0xABCDEFull;
		for (int32_t I = 0; I < 20000; ++I)
		{
			H = Mix64(H + 7);
			const DVec3 PA{(HashToUnit(H) - 0.5) * 1e4, (HashToUnit(Mix64(H ^ 1)) - 0.5) * 1e4, (HashToUnit(Mix64(H ^ 2)) - 0.5) * 50.0};
			const DVec3 PB{(HashToUnit(Mix64(H ^ 3)) - 0.5) * 3.0, (HashToUnit(Mix64(H ^ 4)) - 0.5) * 1e6, -0.0};
			NoiseSample A2, B2;
			GradientNoise2(H, PA, H ^ 0x55, PB, A2, B2);
			const NoiseSample A1 = GradientNoise(H, PA), B1 = GradientNoise(H ^ 0x55, PB);
			bOk &= std::memcmp(&A1.Value, &A2.Value, 8) == 0 && std::memcmp(&B1.Value, &B2.Value, 8) == 0;
			bOk &= std::memcmp(&A1.Gradient, &A2.Gradient, sizeof(DVec3)) == 0 && std::memcmp(&B1.Gradient, &B2.Gradient, sizeof(DVec3)) == 0;
		}
		R.True("Noise: paired SIMD evaluation == scalar, bit for bit", bOk);
	}

	/**
	 * The per-thread memos persist across calls and generators. Interleaving two planets, LODs
	 * and stacked chunks on one thread must give exactly what a fresh generator gives.
	 */
	inline void ThreadMemosNeverMixPlanets(Reporter& R)
	{
		auto Chunk = [](const PlanetGenerator& G, int32_t Lod, double Offset, std::vector<VoxelSample>& Out)
		{
			const double Vs = PlanetGenerator::VoxelSize(Lod);
			const DVec3 C = DVec3{0.31, 0.52, 0.79}.Normalized();
			const DVec3 T1 = Cross(C, DVec3{0, 0, 1}).Normalized(), T2 = Cross(C, T1);
			std::vector<DVec3> Dirs;
			for (int32_t J = 0; J < 9; ++J)
				for (int32_t I = 0; I < 9; ++I)
					Dirs.push_back((C + T1 * (I * Vs / G.GetRadius()) + T2 * (J * Vs / G.GetRadius())).Normalized());
			const double Ground = G.Archetype().Kind == WorldKind::GasGiant ? 3000.0 : G.QuerySurface(C, Lod).Height;
			std::vector<double> Radii;
			for (int32_t K = 0; K < 9; ++K) Radii.push_back(G.GetRadius() + Ground + Offset + (K - 4) * Vs);
			Out.resize(Dirs.size() * Radii.size());
			G.SampleColumns(Dirs.data(), static_cast<int32_t>(Dirs.size()), Radii.data(), 9, Lod, Out.data());
		};
		// Reference: each result computed right after a context change on a fresh generator.
		struct Job { Presets::Id Id; uint64_t Seed; int32_t Lod; double Offset; };
		const Job Jobs[] = {
			{Presets::Id::TemperateHome, 1, 0, 0.0}, {Presets::Id::TemperateHome, 2, 0, 0.0},
			{Presets::Id::AirlessMoon, 1, 0, -10.0}, {Presets::Id::TemperateHome, 1, 1, -4.0},
			{Presets::Id::TemperateHome, 1, 0, -40.0}, {Presets::Id::DuneWorld, 2, 2, 0.0}};
		std::vector<std::vector<VoxelSample>> Expected;
		for (const Job& J : Jobs)
		{
			std::vector<VoxelSample> Out;
			const PlanetGenerator Fresh = MakePlanet(J.Id, J.Seed);
			Chunk(Fresh, J.Lod, J.Offset, Out);
			Expected.push_back(Out);
		}
		// Now interleave long-lived generators (same seeds) in a different order, twice.
		const PlanetGenerator Home1 = MakePlanet(Presets::Id::TemperateHome, 1);
		const PlanetGenerator Home2 = MakePlanet(Presets::Id::TemperateHome, 2);
		const PlanetGenerator Moon = MakePlanet(Presets::Id::AirlessMoon, 1);
		const PlanetGenerator Dune = MakePlanet(Presets::Id::DuneWorld, 2);
		const PlanetGenerator* Gens[] = {&Home1, &Home2, &Moon, &Home1, &Home1, &Dune};
		bool bOk = true;
		for (int32_t Pass = 0; Pass < 2; ++Pass)
		{
			for (int32_t K = 5; K >= 0; --K)
			{
				std::vector<VoxelSample> Out;
				Chunk(*Gens[K], Jobs[K].Lod, Jobs[K].Offset, Out);
				for (size_t I = 0; I < Out.size(); ++I)
				{
					bOk &= Out[I].Distance == Expected[static_cast<size_t>(K)][I].Distance && Out[I].Material == Expected[static_cast<size_t>(K)][I].Material;
				}
			}
		}
		R.True("Determinism: per-thread memos never mix planets, seeds or LODs", bOk);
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
		const char* Required[] = {"Temperate Forest", "Rainforest", "Desert", "Glacier", "Savanna", "Tundra", "Boreal Forest", "Temperate Grassland", "Mediterranean Scrub"};
		for (const char* Name : Required)
		{
			const int I = BiomeIndex(A, Name);
			R.True((std::string("Home: biome present (>1%): ") + Name).c_str(), I >= 0 && C[static_cast<size_t>(I)] > 0.01);
		}
		const int Wet = BiomeIndex(A, "Wetland");
		R.True("Home: rare wetlands present (>0.3%)", Wet >= 0 && C[static_cast<size_t>(Wet)] > 0.003);
		R.Near("Home: environment surface gravity", std::fabs(G.MakeEnvironmentModel().SurfaceGravity - 9.81), 1e-12);
	}

	/** Shallow sea floor: sand must run into silt over metres, not change within a voxel (a stepped line on the reef). */
	inline void SeaFloorBlendsSoftly(Reporter& R)
	{
		const PlanetGenerator G = MakePlanet(Presets::Id::TemperateHome, Presets::HomePlanetSeed);
		const int Ocean = BiomeIndex(G.Archetype(), "Ocean"), Beach = BiomeIndex(G.Archetype(), "Beach");
		int Slopes = 0, Hard = 0;
		for (int I = 0; I < 20000; ++I)
		{
			const DVec3 D = Fibonacci(I, 20000);
			const SurfaceInfo S = G.QuerySurface(D, 0);
			const double Rise = S.Gradient.Length();
			if (S.Height > -4.0 || S.Height < -11.0 || Rise < 1e-4)
			{
				continue;
			}
			double Before = -1.0, Lowest = 1.0, Highest = 0.0, Jump = 0.0;
			for (int K = -200; K <= 200; ++K) // 200 m down the slope, a step per voxel
			{
				const SurfaceInfo At = G.QuerySurface((D + S.Gradient * (0.5 * K / (Rise * G.GetRadius()))).Normalized(), 0);
				if ((At.Biome != Ocean && At.Biome != Beach) || (At.Blend2 > 0.0 && At.Biome2 != Ocean && At.Biome2 != Beach))
				{
					Before = -1.0; // another biome's border
					continue;
				}
				const double Silt = At.Biome == Ocean ? 1.0 - At.Blend2 : At.Blend2;
				if (Before >= 0.0)
				{
					Jump = std::fmax(Jump, std::fabs(Silt - Before));
				}
				Before = Silt;
				Lowest = std::fmin(Lowest, Silt);
				Highest = std::fmax(Highest, Silt);
			}
			if (Highest - Lowest > 0.9)
			{
				++Slopes;
				Hard += Jump > 0.15 ? 1 : 0;
			}
		}
		R.True("Home: enough slopes from sand to silt to judge", Slopes > 20);
		R.True("Home: sand runs into silt softly on the sea floor", Hard == 0);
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

	/** Tunnels that broke through a beach left ragged holes with sea water in them. */
	inline void BeachesHaveNoHoles(Reporter& R)
	{
		const PlanetGenerator G = MakePlanet(Presets::Id::TemperateHome, Presets::HomePlanetSeed);
		DVec3 Up;
		if (!FindSpawnDirection(G, Up))
		{
			R.True("Caves: beach test found the spawn", false);
			return;
		}
		const double Rad = G.Archetype().DefaultRadius;
		const DVec3 East = DVec3{-Up.Y, Up.X, 0.0}.Normalized();
		const DVec3 North = DVec3{Up.Y * East.Z - Up.Z * East.Y, Up.Z * East.X - Up.X * East.Z, Up.X * East.Y - Up.Y * East.X};
		int Beach = 0, Holes = 0;
		for (int I = -300; I <= 300; ++I)
		{
			for (int J = -300; J <= 300; ++J)
			{
				const DVec3 D = (Up + East * (I * 16.0 / Rad) + North * (J * 16.0 / Rad)).Normalized();
				const double H = G.QuerySurface(D, 2).Height;
				if (H > -4.0 && H < 4.0)
				{
					++Beach;
					Holes += G.Sample(D * (Rad + H - 1.0), 1).Distance > 0.0f ? 1 : 0;
				}
			}
		}
		R.True("Caves: beaches found near the spawn", Beach > 1000);
		R.True("Caves: no tunnel breaks through a beach", Holes == 0);
	}

	/** An entrance shows the ground's own soil at its rim, not the clean pale strata from deep down. */
	inline void CaveMouthsWearSoil(Reporter& R)
	{
		const PlanetGenerator G = MakePlanet(Presets::Id::TemperateHome, Presets::HomePlanetSeed);
		const double Rad = G.Archetype().DefaultRadius;
		int Mouths = 0, Pale = 0, Weathered = 0;
		for (int I = 0; I < 400000; ++I)
		{
			const DVec3 D = Fibonacci(I, 400000);
			const SurfaceInfo S = G.QuerySurface(D, 0);
			if (S.Biome < 0 || S.Height < 25.0 || G.Sample(D * (Rad + S.Height - 0.5), 0).Distance <= 0.0f)
			{
				continue; // no hole here
			}
			++Mouths;
			const BiomeDef& B = G.Archetype().Biomes[static_cast<size_t>(S.Biome)];
			const VoxelSample Rim = G.Sample(D * (Rad + S.Height - 0.25), 0);
			Pale += Rim.Material == Mat::Limestone && B.SurfaceMaterial != Mat::Limestone && B.CliffMaterial != Mat::Limestone ? 1 : 0;
			const VoxelSample Wall = G.Sample(D * (Rad + S.Height - B.SoilDepth - 2.0), 0);
			Weathered += Wall.Material == B.CliffMaterial || (Wall.SecondaryMaterial == B.CliffMaterial && Wall.Blend > 60) ? 1 : 0;
		}
		R.True("Caves: entrances found", Mouths > 20);
		R.True("Caves: no pale strata at the rim of an entrance", Pale == 0);
		R.True("Caves: the rock just inside is weathered", Weathered > Mouths / 2);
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

	/** A chunk-like quad of four corner directions around D (counter-clockwise from outside). */
	inline void QuadAround(const DVec3& D, double HalfMetres, double Radius, DVec3 (&Out)[4])
	{
		const DVec3 Axis = (D.Z < 0.9 && D.Z > -0.9) ? DVec3{0, 0, 1} : DVec3{1, 0, 0};
		const DVec3 T1 = Cross(Axis, D).Normalized();
		const DVec3 T2 = Cross(D, T1);
		const double A = HalfMetres / Radius;
		Out[0] = (D + T1 * -A + T2 * -A).Normalized();
		Out[1] = (D + T1 * A + T2 * -A).Normalized();
		Out[2] = (D + T1 * A + T2 * A).Normalized();
		Out[3] = (D + T1 * -A + T2 * A).Normalized();
	}

	inline DVec3 Lerp3(const DVec3& A, const DVec3& B, double T) { return A * (1.0 - T) + B * T; }

	inline void ScatterDeterministicAndOnGround(Reporter& R)
	{
		const PlanetGenerator G = MakePlanet(Presets::Id::TemperateHome, Presets::HomePlanetSeed);
		const VegetationCatalog Cat(G.Archetype());
		std::vector<ScatterInstance> A, B;
		for (int I = 0; I < 60; ++I)
		{
			const DVec3 D = Fibonacci(I * 37 + 5, 2600);
			DVec3 Q[4];
			QuadAround(D, 16.0, G.GetRadius(), Q);
			ScatterQuad(G, Cat, Q, 0, A);
			ScatterQuad(G, Cat, Q, 0, B);
		}
		bool bSame = A.size() == B.size();
		bool bTypesOk = true;
		double WorstOff = 0.0;
		for (size_t I = 0; bSame && I < A.size(); ++I)
		{
			bSame &= A[I].Position.X == B[I].Position.X && A[I].Type == B[I].Type && A[I].Scale == B[I].Scale;
			bTypesOk &= A[I].Type >= 0 && A[I].Type < static_cast<int32_t>(Cat.Types.size());
			const DVec3 Dir = A[I].Position.Normalized();
			const double Off = std::fabs(A[I].Position.Length() - (G.GetRadius() + G.InterpolatedSurface(Dir, 0).Height));
			WorstOff = Off > WorstOff ? Off : WorstOff;
		}
		R.True("Scatter: same quad gives the same instances", bSame);
		R.True("Scatter: land quads produce vegetation", !A.empty());
		R.True("Scatter: type ids index the catalogue", bTypesOk);
		R.Near("Scatter: instances sit on the voxel ground (m)", WorstOff, 1e-3);

		// Density: flat, pure temperate-forest quads hold what the ecology promises at their centre.
		const int Forest = BiomeIndex(G.Archetype(), "Temperate Forest");
		double Want = 0.0;
		int Quads = 0;
		size_t Instances = 0;
		for (int I = 0; I < 20000 && Quads < 40; ++I)
		{
			const DVec3 D = Fibonacci(I, 20000);
			const SurfaceInfo S = G.QuerySurface(D, 0);
			if (S.Biome != Forest || S.Blend2 > 0.02 || S.Slope > 0.2 || S.LakeT < 2.0)
			{
				continue;
			}
			DVec3 Q[4];
			QuadAround(D, 16.0, G.GetRadius(), Q);
			std::vector<ScatterInstance> Out;
			ScatterQuad(G, Cat, Q, 0, Out);
			Instances += Out.size();
			++Quads;
			for (int Y = 0; Y < 4; ++Y)
			{
				for (int X = 0; X < 4; ++X)
				{
					const DVec3 P = Lerp3(Lerp3(Q[0], Q[1], (X + 0.5) / 4.0), Lerp3(Q[3], Q[2], (X + 0.5) / 4.0), (Y + 0.5) / 4.0).Normalized();
					const SurfaceInfo Sp = G.InterpolatedSurface(P, ScatterDecisionLod);
					for (const VegetationEntry& V : G.Archetype().Biomes[static_cast<size_t>(Forest)].Vegetation)
					{
						Want += V.DensityPer100m2 * PatchCoverAt(G, V, P) * Ecology::Niche(G.Archetype().Ecology, V, Sp.Open, Sp.Light, Sp.Soil, Sp.Slope) / 16.0;
					}
				}
			}
		}
		const double Got = Quads > 0 ? static_cast<double>(Instances) / Quads : 0.0;
		const double Expected = Quads > 0 ? Want / Quads * 32.0 * 32.0 / 100.0 : 0.0;
		R.True("Scatter: forest density within 0.9x..1.1x of the ecology's value", Quads > 10 && Got > 0.9 * Expected && Got < 1.1 * Expected);
	}

	/** Ground cover follows light, soil and slope smoothly, and the ground's material follows the plants. */
	inline void EcologyShapesTheGround(Reporter& R)
	{
		const PlanetGenerator G = MakePlanet(Presets::Id::TemperateHome, Presets::HomePlanetSeed);
		const PlanetArchetype& A = G.Archetype();
		const VegetationCatalog Cat(A);
		R.True("Ecology: on at home, off elsewhere", A.Ecology.bEnabled && !Presets::Make(Presets::Id::DuneWorld).Ecology.bEnabled);

		// Walks of 150 m in steps of a quarter metre, on land, far from water.
		double WorstTurf = 0.0, WorstSoil = 0.0;
		bool bRange = true;
		int Walks = 0;
		for (int I = 0; I < 3000 && Walks < 120; ++I)
		{
			const DVec3 D = Fibonacci(I, 3000);
			const SurfaceInfo S0 = G.QuerySurface(D, 0);
			if (S0.bUnderwater || S0.Height < 10.0 || S0.LakeT < 2.0)
			{
				continue;
			}
			++Walks;
			const DVec3 Side = Cross(std::fabs(D.Z) < 0.9 ? DVec3{0, 0, 1} : DVec3{1, 0, 0}, D).Normalized();
			SurfaceInfo Last = S0;
			for (int K = 0; K <= 600; ++K)
			{
				const SurfaceInfo S = G.InterpolatedSurface((D * G.GetRadius() + Side * (0.25 * K)).Normalized(), 0);
				bRange = bRange && S.Soil >= 0.0 && S.Soil <= 1.0 && S.Light >= 0.0 && S.Light <= 1.0 && S.Open >= 0.0 && S.Open <= 1.0 && S.Turf >= 0.0 && S.Turf <= 1.0;
				if (K > 0 && S.Biome == Last.Biome && S.Biome2 == Last.Biome2 && S.Slope < 0.45)
				{
					WorstTurf = std::fmax(WorstTurf, std::fabs(S.Turf - Last.Turf));
					WorstSoil = std::fmax(WorstSoil, std::fabs(S.Soil - Last.Soil));
				}
				Last = S;
			}
		}
		R.True("Ecology: fields stay in 0..1", bRange && Walks > 60);
		R.Near("Ecology: turf has no edges (worst change per 0.25 m)", WorstTurf, 0.1);
		R.Near("Ecology: soil has no edges (worst change per 0.25 m)", WorstSoil, 0.1);

		// Counts of plants against the light and the soil where they stand, over many forest quads.
		const int Forest = BiomeIndex(A, "Temperate Forest"), Wet = BiomeIndex(A, "Wetland");
		double Ground[2] = {}, Turf[2] = {}, Shade[2] = {}; // [0] dark, [1] bright; points, plants
		int Reeds = 0, DryReeds = 0, Quads = 0, OnCliff = 0;
		double Sx = 0, Sy = 0, Sxx = 0, Syy = 0, Sxy = 0;
		for (int I = 0; I < 12000 && Quads < 160; ++I)
		{
			const DVec3 D = Fibonacci((I * 5003) % 12000, 12000);
			const SurfaceInfo S = G.QuerySurface(D, 0);
			if ((S.Biome != Forest && S.Biome != Wet) || S.bUnderwater || S.Slope > 0.4 || S.LakeT < 2.0)
			{
				continue;
			}
			++Quads;
			DVec3 Q[4];
			QuadAround(D, 8.0, G.GetRadius(), Q);
			std::vector<ScatterInstance> Out;
			ScatterQuad(G, Cat, Q, 0, Out);
			double Here = 0.0;
			for (const ScatterInstance& P : Out)
			{
				const VegetationEntry& V = *Cat.Types[static_cast<size_t>(P.Type)].Entry;
				const SurfaceInfo At = G.InterpolatedSurface(P.Position.Normalized(), ScatterDecisionLod);
				Here += V.bTurf ? 1.0 : 0.0;
				OnCliff += At.Slope > V.MaxSlope ? 1 : 0;
				const bool bReed = V.Name == "Reeds";
				Reeds += bReed ? 1 : 0;
				DryReeds += bReed && At.Soil < 0.83 ? 1 : 0;
				if (S.Biome == Forest && (At.Light < 0.4 || At.Light > 0.8))
				{
					const int Bright = At.Light > 0.8 ? 1 : 0;
					Turf[Bright] += V.bTurf ? 1.0 : 0.0;
					Shade[Bright] += V.Name == "Fern" || V.Name == "Forest Mushroom" ? 1.0 : 0.0;
				}
			}
			double Mean = 0.0;
			for (int K = 0; K < 64; ++K)
			{
				const DVec3 P = Lerp3(Lerp3(Q[0], Q[1], ((K & 7) + 0.5) / 8.0), Lerp3(Q[3], Q[2], ((K & 7) + 0.5) / 8.0), ((K >> 3) + 0.5) / 8.0).Normalized();
				const SurfaceInfo At = G.InterpolatedSurface(P, ScatterDecisionLod);
				if (S.Biome == Forest && At.Light < 0.4) Ground[0] += 1.0;
				if (S.Biome == Forest && At.Light > 0.8) Ground[1] += 1.0;
				// Share of grass in what the mesh really shows.
				const VoxelSample V = G.Sample(P * (G.GetRadius() + G.InterpolatedSurface(P, 0).Height - 0.1), 0);
				const auto IsTurf = [](uint8_t M) { return M == Mat::Grass || M == Mat::DryGrass; };
				Mean += ((IsTurf(V.Material) ? 255.0 - V.Blend : 0.0) + (IsTurf(V.SecondaryMaterial) ? V.Blend : 0.0)) / (64.0 * 255.0);
			}
			Sx += Here; Sy += Mean; Sxx += Here * Here; Syy += Mean * Mean; Sxy += Here * Mean;
		}
		const double N = Quads;
		const double Agree = (Sxy / N - Sx / N * Sy / N) / std::sqrt((Sxx / N - Sx / N * Sx / N) * (Syy / N - Sy / N * Sy / N));
		R.True("Ecology: sampled dark and bright forest", Ground[0] > 200.0 && Ground[1] > 200.0);
		R.True("Ecology: turf is at least three times denser in light", Turf[1] / Ground[1] > 3.0 * Turf[0] / Ground[0]);
		R.True("Ecology: ferns and mushrooms keep to the shade", Shade[0] / Ground[0] > 5.0 * Shade[1] / Ground[1]);
		// They are rare, so look where the ground is soaked as well.
		for (int I = 0, Soaked = 0; I < 200000 && Soaked < 3; ++I)
		{
			const DVec3 D = Fibonacci(I, 200000);
			const SurfaceInfo S = G.InterpolatedSurface(D, ScatterDecisionLod);
			if (S.Biome != Wet || S.bUnderwater || S.Soil < 0.93)
			{
				continue;
			}
			++Soaked;
			DVec3 Q[4];
			QuadAround(D, 8.0, G.GetRadius(), Q);
			std::vector<ScatterInstance> Out;
			ScatterQuad(G, Cat, Q, 0, Out);
			for (const ScatterInstance& P : Out)
			{
				const bool bReed = P.Biome == Wet && Cat.Types[static_cast<size_t>(P.Type)].Entry->Name == "Reeds";
				Reeds += bReed ? 1 : 0;
				DryReeds += bReed && G.InterpolatedSurface(P.Position.Normalized(), ScatterDecisionLod).Soil < 0.83 ? 1 : 0;
			}
		}
		R.True("Ecology: reeds stand in soaked soil only", Reeds > 20 && DryReeds == 0);
		// Tall grass takes the turf's place: next to a tuft inside a stand there is little of it.
		double Tufts[2] = {}, Short[2] = {}; // [0] outside the stands, [1] inside; quads, turf plants
		const int Meadow = BiomeIndex(A, "Temperate Grassland");
		const VegetationEntry& Tall = A.Biomes[static_cast<size_t>(Meadow)].Vegetation[static_cast<size_t>(TallGrassEntry(A.Biomes[static_cast<size_t>(Meadow)].Vegetation))];
		for (int I = 0; I < 200000 && (Tufts[0] < 60.0 || Tufts[1] < 60.0); ++I)
		{
			const DVec3 D = Fibonacci(I, 200000);
			const SurfaceInfo S = G.InterpolatedSurface(D, ScatterDecisionLod);
			if (S.Biome != Meadow || S.Blend2 > 0.02 || S.bUnderwater || S.Slope > 0.2 || Ecology::Niche(A.Ecology, Tall, S.Open, S.Light, S.Soil, S.Slope) < 0.95)
			{
				continue;
			}
			const double In = PatchCoverAt(G, Tall, D);
			if (In > 0.0 && In < 1.0)
			{
				continue;
			}
			DVec3 Q[4];
			QuadAround(D, 1.0, G.GetRadius(), Q);
			std::vector<ScatterInstance> Out;
			ScatterQuad(G, Cat, Q, 0, Out);
			Tufts[In > 0.0 ? 1 : 0] += 1.0;
			for (const ScatterInstance& P : Out)
			{
				Short[In > 0.0 ? 1 : 0] += Cat.Types[static_cast<size_t>(P.Type)].Entry->bTurf ? 1.0 : 0.0;
			}
		}
		R.True("Ecology: tall grass stands in the turf's place", Tufts[0] >= 60.0 && Tufts[1] >= 60.0 && Short[1] / Tufts[1] < 0.35 * Short[0] / Tufts[0]);

		// From far off a wood is its crowns: turf shows in the glades only.
		double Far[2] = {}, Near[2] = {};
		int Spots = 0;
		for (int I = 0; I < 60000 && Spots < 400; ++I)
		{
			const DVec3 D = Fibonacci(I, 60000);
			const SurfaceInfo S = G.QuerySurface(D, 0);
			if (S.Biome < 0 || S.bUnderwater || S.Blend2 > 0.02 || S.Slope > 0.2 || A.Biomes[static_cast<size_t>(S.Biome)].SurfaceMaterial != Mat::ForestFloor || S.Turf < 0.3)
			{
				continue;
			}
			++Spots;
			for (int K = 0; K < 2; ++K)
			{
				const int32_t Lod = K == 0 ? 3 : 4;
				const SurfaceInfo At = G.QuerySurface(D, Lod);
				const VoxelSample V = G.Sample(D * (G.GetRadius() + At.Height), Lod);
				const double Floor = (V.Material == Mat::ForestFloor ? 1.0 - V.Blend / 255.0 : 0.0) + (V.SecondaryMaterial == Mat::ForestFloor ? V.Blend / 255.0 : 0.0);
				(K == 0 ? Near : Far)[S.Light > 0.8 ? 1 : 0] += Floor;
			}
		}
		R.True("Ecology: far away the crowns hide the turf under them", Spots >= 100 && Far[0] > 1.3 * Near[0]);
		R.True("Ecology: no plant past its slope limit", OnCliff == 0);
		R.Near("Ecology: grass on the ground is where grass stands (1 - correlation)", 1.0 - Agree, 0.2);
	}

	inline PlanetGenerator MakeTrailPlanet()
	{
		PlanetDesc D;
		D.Archetype = Presets::TemperateHome();
		D.Seed = Presets::HomePlanetSeed;
		return PlanetGenerator(D);
	}

	struct TrailCellId
	{
		int32_t Face = 0;
		int64_t I = 0, J = 0;
	};

	/** The first Count cells with a hub along a spiral over the land. */
	inline std::vector<TrailCellId> TrailHubs(const PlanetGenerator& G, size_t Count)
	{
		std::vector<TrailCellId> Out;
		const double Half = 0.5 * static_cast<double>(CubeSphere::Resolution(G.GetRadius(), G.Archetype().Trails.CellSize));
		for (int K = 0; K < 900 && Out.size() < Count; ++K)
		{
			const DVec3 D = Fibonacci((K * 367) % 900, 900);
			const SurfaceInfo S = G.QuerySurface(D, 4);
			if (S.bUnderwater || S.Height < 20.0 || G.Archetype().Biomes[static_cast<size_t>(S.Biome)].TrailTraffic <= 0.0)
			{
				continue;
			}
			const CubeSphere::FaceCoord F = CubeSphere::FromDirection(D);
			const TrailCellId C{F.Face, static_cast<int64_t>((F.U + 1.0) * Half), static_cast<int64_t>((F.V + 1.0) * Half)};
			if (G.GetTrailCell(C.Face, C.I, C.J)->Lines.size() > 1)
			{
				Out.push_back(C);
			}
		}
		return Out;
	}

	/** Hash of the trails of a few cells and of the ground and voxels along them. */
	inline uint64_t TrailHash(const PlanetGenerator& G)
	{
		uint64_t H = 0x9E3779B97F4A7C15ull;
		for (const TrailCellId& Id : TrailHubs(G, 4))
		{
			const std::shared_ptr<const Trails::Cell> C = G.GetTrailCell(Id.Face, Id.I, Id.J);
			for (const std::vector<Trails::Point>& Line : C->Lines)
			{
				for (size_t K = 0; K < Line.size(); K += 5)
				{
					H = HashDouble(HashDouble(HashDouble(H, Line[K].P.X), Line[K].P.Y), Line[K].P.Z);
				}
				const DVec3 D = (C->Anchor + Line[Line.size() / 2].P).Normalized();
				const SurfaceInfo S = G.QuerySurface(D, 0);
				H = HashDouble(HashDouble(H, S.Height), S.Trail);
				H = HashSample(H, G.Sample(D * (G.GetRadius() + S.Height - 0.1), 0));
			}
		}
		return H;
	}
	inline constexpr uint64_t GoldenTrailHash = 0x6ba121f79f04f195ull;

	/** Trails go where they should: gentle, dry, from place to place, the same whoever asks first. */
	inline void TrailsConnectPlaces(Reporter& R)
	{
		const PlanetGenerator G = MakeTrailPlanet();
		R.True("Trails: on at home, off elsewhere", G.Archetype().Trails.bEnabled && !Presets::Make(Presets::Id::DuneWorld).Trails.bEnabled);
		const std::vector<TrailCellId> Hubs = TrailHubs(G, 16);
		int Steps = 0, Steep = 0, Points = 0, Wet = 0, Lines = 0, Loose = 0;
		for (const TrailCellId& Id : Hubs)
		{
			const std::shared_ptr<const Trails::Cell> C = G.GetTrailCell(Id.Face, Id.I, Id.J);
			std::vector<DVec3> Ends = C->Feeding;
			Ends.insert(Ends.end(), C->Bedding.begin(), C->Bedding.end());
			for (int K = 0; K < 2; ++K)
			{
				const std::shared_ptr<const Trails::Cell> Next = G.GetTrailCell(Id.Face, Id.I + (K == 0 ? 1 : 0), Id.J + K);
				if (Next && Next->bHub)
				{
					Ends.push_back(Next->Hub);
				}
			}
			for (const std::vector<Trails::Point>& Line : C->Lines)
			{
				++Lines;
				double Far = 1.0e9;
				for (const DVec3& E : Ends)
				{
					Far = std::fmin(Far, (E * G.GetRadius() - C->Anchor - Line.front().P).Length());
				}
				Loose += Far > 0.5 || (C->Hub * G.GetRadius() - C->Anchor - Line.back().P).Length() > 0.5 ? 1 : 0;
				for (size_t K = 0; K + 4 < Line.size(); K += 4)
				{
					const SurfaceInfo A = G.QuerySurface((C->Anchor + Line[K].P).Normalized(), 4);
					const SurfaceInfo B = G.QuerySurface((C->Anchor + Line[K + 4].P).Normalized(), 4);
					++Steps;
					Steep += std::fabs(A.Height - B.Height) > 0.577 * (Line[K].P - Line[K + 4].P).Length() ? 1 : 0;
					++Points;
					Wet += A.bUnderwater ? 1 : 0;
				}
			}
		}
		R.True("Trails: enough hubs and lines to judge", Hubs.size() == 16 && Lines > 40 && Steps > 1500);
		R.True("Trails: every trail runs from a place to its hub", Loose == 0);
		R.True("Trails: no step over 30 degrees", Steep == 0);
		R.Near("Trails: share under water", static_cast<double>(Wet) / Points, 0.005);

		// Another planet object, asked in the opposite order by several threads at once.
		const PlanetGenerator Other = MakeTrailPlanet();
		std::vector<std::thread> Threads;
		std::atomic<int> Different{0};
		for (size_t T = 0; T < 4; ++T)
		{
			Threads.emplace_back([&, T]
			{
				for (size_t K = 6; K-- > 0;)
				{
					const TrailCellId& Id = Hubs[(K + T) % 6];
					const std::shared_ptr<const Trails::Cell> A = G.GetTrailCell(Id.Face, Id.I, Id.J), B = Other.GetTrailCell(Id.Face, Id.I, Id.J);
					bool bSame = A->Lines.size() == B->Lines.size();
					for (size_t L = 0; bSame && L < A->Lines.size(); ++L)
					{
						bSame = A->Lines[L].size() == B->Lines[L].size();
						for (size_t P = 0; bSame && P < A->Lines[L].size(); ++P)
						{
							const DVec3 X = A->Lines[L][P].P, Y = B->Lines[L][P].P;
							bSame = X.X == Y.X && X.Y == Y.Y && X.Z == Y.Z && !(A->Lines[L][P].Wear < B->Lines[L][P].Wear) && !(A->Lines[L][P].Wear > B->Lines[L][P].Wear);
						}
					}
					Different += bSame ? 0 : 1;
				}
			});
		}
		for (std::thread& T : Threads)
		{
			T.join();
		}
		R.True("Trails: the same from any thread in any order", Different == 0);

		R.True("Trails: golden hash", TrailHash(G) == GoldenTrailHash);
	}

	/** Trails are made only for ground that is meshed or planted near by, not for questions about the whole planet. */
	inline void TrailsAreMadeNearbyOnly(Reporter& R)
	{
		const PlanetGenerator G = MakeTrailPlanet();
		const VegetationCatalog Cat(G.Archetype());
		const PlanetGenerator Plain = MakePlanet(Presets::Id::TemperateHome, Presets::HomePlanetSeed);
		int Different = 0;
		std::vector<ScatterInstance> Trees;
		for (int K = 0; K < 1500; ++K)
		{
			const DVec3 D = Fibonacci(K, 1500);
			const SurfaceInfo S = G.InterpolatedSurface(D, 0, nullptr, PlanetGenerator::TrailUse::IfMade);
			const double Sea = G.GetRadius();
			VoxelSample V, P;
			G.SampleColumns(&D, 1, &Sea, 1, PlanetGenerator::FarFromHere, &V);
			Plain.SampleColumns(&D, 1, &Sea, 1, 0, &P);
			Different += V.Distance != P.Distance || S.Trail != 0.0 ? 1 : 0;
			if (K % 50 == 0)
			{
				DVec3 Q[4];
				QuadAround(D, 256.0, G.GetRadius(), Q);
				ScatterQuad(G, Cat, Q, TrailScatterLod + 1, Trees);
			}
			std::vector<RuinSite> Ruins;
			G.RuinsNear(D * Sea, 2000.0, Ruins);
		}
		char Buf[160];
		std::snprintf(Buf, sizeof(Buf), "Trails: 1500 places all over the planet, %d trail cells made, %d differ from ground without trails", static_cast<int>(G.NumTrailCellsMade()), Different);
		R.True(Buf, G.NumTrailCellsMade() == 0 && Different == 0 && !Trees.empty());

		// Where they are made, the cheap question gives the exact ground too.
		const std::vector<TrailCellId> Hubs = TrailHubs(G, 4);
		int Off = 0, Asked = 0;
		double Most = 0.0;
		for (const TrailCellId& Id : Hubs)
		{
			const std::shared_ptr<const Trails::Cell> C = G.GetTrailCell(Id.Face, Id.I, Id.J);
			for (const std::vector<Trails::Point>& Line : C->Lines)
			{
				const DVec3 D = (C->Anchor + Line[Line.size() / 2].P).Normalized();
				const SurfaceInfo Exact = G.InterpolatedSurface(D, 0);
				const SurfaceInfo Cheap = G.InterpolatedSurface(D, 0, nullptr, PlanetGenerator::TrailUse::IfMade);
				Off += Exact.Height != Cheap.Height || Exact.Trail != Cheap.Trail ? 1 : 0;
				Most = Cheap.Trail > Most ? Cheap.Trail : Most;
				++Asked;
			}
		}
		R.True("Trails: the cheap question sees the trails that are made", Asked > 4 && Off == 0 && Most > 0.3);
	}

	/** The ground on and beside a trail: trodden, bare, and nothing changed a few metres away. */
	inline void TrailsMarkTheGround(Reporter& R)
	{
		const PlanetGenerator G = MakeTrailPlanet();
		const PlanetGenerator Plain = MakePlanet(Presets::Id::TemperateHome, Presets::HomePlanetSeed);
		const VegetationCatalog Cat(G.Archetype());
		int Points = 0, Raised = 0, Weak = 0, Changed = 0, Wild = 0, OnTread = 0, Blocks = 0;
		double Turf = 0.0, PlainTurf = 0.0, Grass = 0.0, PlainGrass = 0.0, Step = 0.0;
		bool bBlock = true;
		std::vector<ScatterInstance> Plants;
		for (const TrailCellId& Id : TrailHubs(G, 6))
		{
			const std::shared_ptr<const Trails::Cell> C = G.GetTrailCell(Id.Face, Id.I, Id.J);
			for (const std::vector<Trails::Point>& Line : C->Lines)
			{
				for (size_t K = 14; K + 1 < Line.size(); K += 17)
				{
					const DVec3 P = C->Anchor + Line[K].P, D = P.Normalized();
					const SurfaceInfo S = G.QuerySurface(D, 0), S0 = Plain.QuerySurface(D, 0);
					if (S0.bUnderwater || G.TrailShapeAt(S0).Mark < 1.0)
					{
						continue;
					}
					++Points;
					Raised += S.Height >= S0.Height ? 1 : 0;
					Weak += S.Trail < 0.3 * static_cast<double>(Line[K].Wear) ? 1 : 0;
					Turf += S.Turf;
					PlainTurf += S0.Turf;
					const DVec3 Side = Cross(D, Line[K + 1].P - Line[K].P).Normalized();
					double Last = S.Trail;
					for (int M = 1; M <= 24; ++M)
					{
						const SurfaceInfo At = G.InterpolatedSurface((P + Side * (0.25 * M)).Normalized(), 0);
						Step = M > 1 ? std::fmax(Step, std::fabs(At.Trail - Last)) : Step;
						Last = At.Trail;
					}
					const DVec3 Away = (P + Side * 9.0).Normalized();
					Trails::Hit Near;
					if (!G.FindTrail(Away, nullptr, Near))
					{
						const SurfaceInfo A = G.QuerySurface(Away, 0), B = Plain.QuerySurface(Away, 0);
						Changed += A.Height == B.Height && A.Turf == B.Turf && A.Trail == 0.0 ? 0 : 1;
					}
					if (Points % 6 == 0)
					{
						DVec3 Q[4];
						QuadAround(D, 6.0, G.GetRadius(), Q);
						for (int Side2 = 0; Side2 < 2; ++Side2)
						{
							Plants.clear();
							ScatterQuad(Side2 == 0 ? G : Plain, Cat, Q, 0, Plants);
							for (const ScatterInstance& X : Plants)
							{
								Trails::Hit T;
								if (!G.FindTrail(X.Position.Normalized(), nullptr, T) || T.Distance > 0.2)
								{
									continue;
								}
								const VegetationEntry& V = *Cat.Types[static_cast<size_t>(X.Type)].Entry;
								const bool bSmall = IsSmallVegetation(V.Kind);
								(Side2 == 0 ? Grass : PlainGrass) += bSmall ? 1.0 : 0.0;
								Wild += Side2 == 0 && !bSmall ? 1 : 0;
								++OnTread;
							}
						}
					}
					if (Points % 25 == 0)
					{
						++Blocks;
						constexpr int32_t Dim = 17;
						std::vector<VoxelSample> Block(static_cast<size_t>(Dim * Dim * Dim));
						const double Vs = PlanetGenerator::VoxelSize(0);
						const DVec3 Origin = D * (G.GetRadius() + S.Height) - DVec3{8, 8, 8} * Vs;
						G.SampleBlock(Origin, Vs, Dim, 0, Block.data());
						for (int32_t I = 0; I < Dim * Dim * Dim; I += 5)
						{
							const VoxelSample X = G.Sample(Origin + DVec3{(I % Dim) * Vs, (I / Dim % Dim) * Vs, (I / (Dim * Dim)) * Vs}, 0);
							const VoxelSample& B = Block[static_cast<size_t>(I)];
							bBlock = bBlock && X.Distance == B.Distance && X.Material == B.Material && X.SecondaryMaterial == B.SecondaryMaterial && X.Blend == B.Blend;
						}
					}
				}
			}
		}
		R.True("Trails: enough points to judge", Points > 100 && Blocks > 2 && OnTread > 50);
		R.True("Trails: the tread lies below the ground around it", Raised == 0);
		R.True("Trails: the tread is trodden", Weak == 0);
		R.True("Trails: turf wears off", Turf < 0.75 * PlainTurf);
		R.True("Trails: grass thins on the tread", Grass < 0.6 * PlainGrass);
		R.True("Trails: no trees, shrubs or rocks on the tread", Wild == 0);
		R.True("Trails: the ground a few metres away is untouched", Changed == 0);
		// The border of a narrow tread is about half a metre wide: soft, but well readable.
		R.Near("Trails: no hard edges (worst change per 0.25 m)", Step, 0.65);
		R.True("Trails: SampleBlock == Sample bit for bit", bBlock);
	}

	/** Alpine valleys, which need the mountains of a real map: a lake that holds, a stream that only descends, real falls, high snowy walls, true gradients. */
	/** Smooth: the same planet without gullies, whose stored slope is only close (MapLandLooksNatural). */
	inline void ValleysAreAlpine(Reporter& R, const PlanetGenerator& G, const PlanetGenerator& Smooth)
	{
		std::vector<ValleySite> Sites;
		for (int I = 0; I < 400 && Sites.size() < 24; ++I)
		{
			G.VisitValleys(Fibonacci(I, 400) * G.GetRadius(), 20000.0, [&](const ValleySite& V) { Sites.push_back(V); return Sites.size() < 24; });
		}
		R.True("Valleys: common on the home planet, none elsewhere", Sites.size() == 24 && !Presets::Make(Presets::Id::DuneWorld).Valleys.bEnabled);
		int DryLake = 0, Leak = 0, Climbs = 0, FewFalls = 0, Calm = 0, Pools = 0, DryFeet = 0, Open = 0, Banks = 0, Hanging = 0, Low = 0, Snowy = 0, OtherLake = 0, Broken = 0;
		double WorstSlope = 0.0, WorstStep = 0.0;
		int Edges = 0;
		for (const ValleySite& V : Sites)
		{
			auto At = [&](double U, double W) { return (V.Centre + V.Axis * U + V.Side * W).Normalized(); };
			DryLake += G.QuerySurface(V.Centre / G.GetRadius(), 0).bUnderwater ? 0 : 1;
			std::vector<LakeSite> Lakes;
			G.LakesNear(V.Centre, 2.0 * V.LakeRadius, Lakes);
			OtherLake += Lakes.size() == 1 && Lakes[0].Id == V.Id ? 0 : 1;
			double Top = 0.0, Snow = 0.0;
			for (int K = 0; K < 32; ++K)
			{
				const DVec3 Ring = Fibonacci(K, 32);
				const double L = std::sqrt(Ring.X * Ring.X + Ring.Y * Ring.Y);
				const double C = Ring.X / L, S = Ring.Y / L;
				// Outwards over the shore, bays included: where the water ends the ground stands at its level or higher.
				bool bWet = true;
				for (double Out = 0.0; Out < V.LakeRadius * 1.2; Out += 2.0)
				{
					const SurfaceInfo P = G.QuerySurface(At(C * Out, S * Out), 0);
					Leak += bWet && !P.bUnderwater && P.Height < V.Level - 0.02 ? 1 : 0;
					bWet = P.bUnderwater;
				}
				for (double Far = 700.0; Far < 2400.0; Far += 100.0)
				{
					const SurfaceInfo P = G.QuerySurface(At(C * Far, S * Far), 2);
					Top = std::fmax(Top, P.Height - V.Level);
					Snow = std::fmax(Snow, P.Snow);
				}
			}
			Low += Top < 350.0 ? 1 : 0;
			Snowy += Snow > 0.5 ? 1 : 0;

			std::vector<StreamPoint> Stream;
			G.TraceStream(V, 0.5, Stream);
			double Fall = 0.0;
			for (size_t K = 1; K < Stream.size(); ++K)
			{
				Climbs += Stream[K].Height > Stream[K - 1].Height ? 1 : 0;
				Calm += Stream[K].bFalling ? 0 : 1;
				Pools += !Stream[K].bFalling && Stream[K].Depth > 0.5 ? 1 : 0;
				Fall += Stream[K].bFalling ? Stream[K - 1].Height - Stream[K].Height : 0.0;
				if (!Stream[K].bFalling)
				{
					const StreamPoint& P = Stream[K];
					for (const double X : {-P.Left - 0.3, P.Right + 0.3})
					{
						const double Over = P.Height - G.InterpolatedSurface((P.Up * (G.GetRadius() + P.Height) + P.Across * X).Normalized(), 0).Height;
						++Banks;
						Hanging += Over > 0.4 ? 1 : 0; // more than the edge of the water hangs down (AVRiverMesh.h)
					}
				}
				if (Stream[K - 1].bFalling && !Stream[K].bFalling)
				{
					// Its pool runs back to the rock and ends inside it.
					const StreamPoint& P = Stream[K];
					const DVec3 Back = P.Up * (G.GetRadius() + P.Height) + Cross(P.Up, P.Across) * P.Behind;
					Open += P.Behind <= 0.0 || G.InterpolatedSurface(Back.Normalized(), 0).Height < P.Height ? 1 : 0;
					double Deep = 0.0;
					for (size_t N = K; N < Stream.size() && N < K + 8; ++N) Deep = std::fmax(Deep, Stream[N].Depth);
					DryFeet += Deep < 0.7 ? 1 : 0;
				}
			}
			Broken += Stream.size() > 100 && Stream.back().Height <= V.Level + 0.01 ? 0 : 1;
			FewFalls += Fall < 0.8 * (V.StepDrop[0] + V.StepDrop[1] + V.StepDrop[2]) ? 1 : 0;

			// The stored gradient against differences of the height, on the walls and across the outline.
			for (int K = 0; K < 60; ++K)
			{
				const DVec3 P = Fibonacci(K, 60);
				const double U = P.X * 3300.0, W = P.Y * 3300.0;
				const DVec3 D = At(U, W);
				if (std::fabs(W) < 60.0 && U > 0.0)
				{
					continue; // steps and stream: sharper than the difference below
				}
				const SurfaceInfo S0 = Smooth.QuerySurface(D, 2);
				for (const DVec3& Dir : {V.Axis, V.Side})
				{
					const DVec3 T = (Dir - D * Dot(D, Dir)).Normalized();
					const double Up = Smooth.QuerySurface((D * G.GetRadius() + T * 0.05).Normalized(), 2).Height, Down = Smooth.QuerySurface((D * G.GetRadius() - T * 0.05).Normalized(), 2).Height;
					const double E = std::fabs((Up - Down) / 0.1 - Dot(S0.Gradient, T)) / (1.0 + S0.Slope);
					// Crests and gullies have sharp edges, where a slope has two values: compare elsewhere.
					const bool bEdge = std::fabs((Up - S0.Height) - (S0.Height - Down)) / 0.05 > 0.1 * (1.0 + S0.Slope);
					WorstSlope = std::fmax(WorstSlope, bEdge ? 0.0 : E);
					Edges += bEdge ? 1 : 0;
					WorstStep = std::fmax(WorstStep, std::fabs(Up - Down));
				}
			}
		}
		R.True("Valleys: the lake holds water", DryLake == 0 && Leak == 0);
		R.True("Valleys: one lake each", OtherLake == 0);
		R.True("Valleys: the stream only descends and ends in the lake", Climbs == 0 && Broken == 0);
		R.True("Valleys: most of the steps' height falls free", FewFalls == 0);
		R.True("Valleys: the stream stands in pools, at least a third of it over 0.5 m deep", 3 * Pools > Calm);
		R.True("Valleys: every fall lands in a pool", DryFeet == 0);
		R.True("Valleys: the pool under a fall ends in the rock behind it", Open == 0);
		R.True("Valleys: the stream lies in its banks, not over the meadow (97%)", Hanging * 100 < 3 * Banks);
		R.True("Valleys: walls rise 350 m or more over the lake", Low == 0);
		R.True("Valleys: snow on the peaks of most", Snowy >= 14);
		// 0.31 at one place comes from the map's own relief and is there without the valley too; valleys alone stay under 0.26.
		R.Near("Valleys: slope agrees with the heights", WorstSlope, 0.35);
		R.True("Valleys: sharp edges are the exception", Edges < 100);
		R.Near("Valleys: no jumps in the ground (m per 0.1 m)", WorstStep, 1.0);
	}

	inline void ScatterTilesWithoutDuplicates(Reporter& R)
	{
		const PlanetGenerator G = MakePlanet(Presets::Id::TemperateHome, Presets::HomePlanetSeed);
		const VegetationCatalog Cat(G.Archetype());
		// Find a vegetated spot, then compare one 64 m quad with its four 32 m children.
		DVec3 D{};
		for (int I = 0; I < 20000; ++I)
		{
			D = Fibonacci(I, 20000);
			const SurfaceInfo S = G.QuerySurface(D, 0);
			if (!S.bUnderwater && S.Biome == BiomeIndex(G.Archetype(), "Temperate Forest"))
			{
				break;
			}
		}
		DVec3 Big[4];
		QuadAround(D, 32.0, G.GetRadius(), Big);
		std::vector<ScatterInstance> Whole, Parts;
		ScatterQuad(G, Cat, Big, 0, Whole);
		const DVec3 Mid = (Big[0] + Big[1] + Big[2] + Big[3]).Normalized();
		DVec3 E[4];
		for (int K = 0; K < 4; ++K)
		{
			E[K] = (Big[K] + Big[(K + 1) & 3]).Normalized();
		}
		const DVec3 Kids[4][4] = {{Big[0], E[0], Mid, E[3]}, {E[0], Big[1], E[1], Mid}, {Mid, E[1], Big[2], E[2]}, {E[3], Mid, E[2], Big[3]}};
		for (const auto& Kid : Kids)
		{
			ScatterQuad(G, Cat, Kid, 0, Parts);
		}
		auto Key = [](const ScatterInstance& S) { return S.Position.X * 1e-3 + S.Position.Y * 7.0 + S.Position.Z * 13.0 + S.Type; };
		std::vector<double> KW, KP;
		for (const ScatterInstance& S : Whole) KW.push_back(Key(S));
		for (const ScatterInstance& S : Parts) KP.push_back(Key(S));
		std::sort(KW.begin(), KW.end());
		std::sort(KP.begin(), KP.end());
		R.True("Scatter: four child quads give exactly the parent's instances", !KW.empty() && KW == KP);
	}

	/** Reefs in warm shallows, kelp in cool ones, everything on the bed, under the surface, in shared patches. */
	inline void SeaFloorLife(Reporter& R)
	{
		const PlanetGenerator G = MakePlanet(Presets::Id::TemperateHome, Presets::HomePlanetSeed);
		const VegetationCatalog Cat(G.Archetype());
		int Warm = 0, Cool = 0, ReefSites = 0, KelpSites = 0;
		int Corals = 0, Kelps = 0, Grass = 0, Boulders = 0;
		double CoverSum = 0.0;
		bool bWet = true, bTemp = true, bUnder = true, bSound = true;
		for (int I = 0; I < 60000 && (Warm < 40 || Cool < 40); ++I)
		{
			const DVec3 D = Fibonacci(I * 7919 % 60000, 60000);
			const SurfaceInfo S = G.InterpolatedSurface(D, ScatterDecisionLod);
			if (!S.bUnderwater || S.LakeT < 1.5 || S.Height > -5.0 || S.Height < -17.0)
			{
				continue;
			}
			const bool bWarm = S.TemperatureC > 21.5, bCool = S.TemperatureC > 4.0 && S.TemperatureC < 16.5;
			if ((!bWarm && !bCool) || (bWarm ? Warm : Cool) >= 40)
			{
				continue;
			}
			(bWarm ? Warm : Cool) += 1;
			double Reef = 0.0, Kelp = 0.0;
			SeaCover(G, S, D, Reef, Kelp);
			bSound &= bWarm ? Kelp == 0.0 : Reef == 0.0;
			CoverSum += bWarm ? Reef : Kelp;
			ReefSites += Reef > 0.8 ? 1 : 0;
			KelpSites += Kelp > 0.8 ? 1 : 0;
			DVec3 Q[4];
			QuadAround(D, 25.0, G.GetRadius(), Q);
			std::vector<ScatterInstance> Out;
			ScatterQuad(G, Cat, Q, 0, Out);
			for (const ScatterInstance& X : Out)
			{
				const VegetationEntry& V = *Cat.Types[static_cast<size_t>(X.Type)].Entry;
				if (!IsAquatic(V))
				{
					continue;
				}
				const SurfaceInfo At = G.InterpolatedSurface(X.Position.Normalized(), ScatterDecisionLod);
				bWet &= At.bUnderwater;
				bTemp &= At.TemperatureC >= V.MinTempC && At.TemperatureC <= V.MaxTempC;
				bUnder &= At.Height + X.Scale * V.GrowHeight <= At.WaterLevel - 0.79;
				Corals += V.Kind == VegetationKind::Coral ? 1 : 0;
				Kelps += V.Kind == VegetationKind::Kelp ? 1 : 0;
				Grass += V.Kind == VegetationKind::Grass ? 1 : 0;
				Boulders += V.Kind == VegetationKind::Rock ? 1 : 0;
			}
		}
		const double Mean = CoverSum / static_cast<double>(Warm + Cool > 0 ? Warm + Cool : 1);
		R.True("Sea floor: warm and cool shallows exist", Warm > 10 && Cool > 10);
		R.True("Sea floor: corals only in warm water, kelp only in cool", bSound && bTemp);
		R.True("Sea floor: reefs and kelp forests exist", ReefSites > 2 && KelpSites > 2 && Corals > 500 && Kelps > 100);
		R.True("Sea floor: seagrass and boulders between them", Grass > 100 && Boulders > 20);
		R.True("Sea floor: patches leave about half the bed open", Mean > 0.25 && Mean < 0.75);
		R.True("Sea floor: sea plants never stand on dry land", bWet);
		R.True("Sea floor: no plant breaks the surface", bUnder);
	}

	/** The world's animals are plausible data: every water habitat has residents and the archetype validates. */
	inline void FaunaData(Reporter& R)
	{
		PlanetArchetype A = Presets::Make(Presets::Id::TemperateHome);
		R.True("Fauna: home world validates", A.Validate().empty() && A.Fauna.size() > 15);
		int Reef = 0, Kelp = 0, Lake = 0, Open = 0;
		for (const FaunaEntry& F : A.Fauna)
		{
			Reef += F.ReefAffinity > 0.5 ? 1 : 0;
			Kelp += F.KelpAffinity > 0.5 ? 1 : 0;
			Lake += F.bLake ? 1 : 0;
			Open += !F.bLake && F.ReefAffinity == 0.0 && F.KelpAffinity == 0.0 ? 1 : 0;
		}
		R.True("Fauna: reef, kelp, open water and lake all have residents", Reef > 3 && Kelp > 1 && Lake > 0 && Open > 3);
		R.True("Fauna: airless worlds have none", Presets::Make(Presets::Id::AirlessMoon).Fauna.empty());
		A.Fauna[0].GroupMax = 0;
		R.True("Fauna: a bad range is reported", !A.Validate().empty());
	}

	inline void ScatterStableAcrossLods(Reporter& R)
	{
		const PlanetGenerator G = MakePlanet(Presets::Id::TemperateHome, Presets::HomePlanetSeed);
		const VegetationCatalog Cat(G.Archetype());
		size_t Trees0 = 0, Matched = 0, Small2 = 0;
		double WorstOff = 0.0;
		for (int I = 0; I < 60; ++I)
		{
			const DVec3 D = Fibonacci(I * 71 + 3, 4400);
			DVec3 Q[4];
			QuadAround(D, 64.0, G.GetRadius(), Q);
			std::vector<ScatterInstance> L0, L2;
			ScatterQuad(G, Cat, Q, 0, L0);
			ScatterQuad(G, Cat, Q, 2, L2);
			for (const ScatterInstance& S : L2)
			{
				Small2 += IsSmallVegetation(Cat.Types[static_cast<size_t>(S.Type)].Entry->Kind) ? 1 : 0;
				const DVec3 Dir = S.Position.Normalized();
				const double Off = std::fabs(S.Position.Length() - (G.GetRadius() + G.InterpolatedSurface(Dir, 2).Height));
				WorstOff = Off > WorstOff ? Off : WorstOff;
			}
			for (const ScatterInstance& S : L0)
			{
				if (Cat.Types[static_cast<size_t>(S.Type)].Entry->Kind != VegetationKind::Tree)
				{
					continue;
				}
				++Trees0;
				const DVec3 Dir = S.Position.Normalized();
				for (const ScatterInstance& T : L2)
				{
					if (T.Type == S.Type && (T.Position.Normalized() - Dir).Length() < 1e-12)
					{
						++Matched;
						break;
					}
				}
			}
		}
		R.True("Scatter: every LOD 0 tree keeps its spot at LOD 2", Trees0 > 20 && Matched == Trees0);
		R.True("Scatter: grass is not scattered at LOD 2", Small2 == 0);
		R.Near("Scatter: LOD 2 instances sit on the LOD 2 ground (m)", WorstOff, 1e-3);
	}

	inline void LakesHoldWater(Reporter& R)
	{
		const PlanetGenerator G = MakePlanet(Presets::Id::TemperateHome, Presets::HomePlanetSeed);
		std::vector<LakeSite> Lakes;
		// Sample a band of the planet for lakes (a few big searches).
		for (int I = 0; I < 40 && Lakes.size() < 12; ++I)
		{
			G.LakesNear(Fibonacci(I * 97 + 1500, 4000) * G.GetRadius(), 15000.0, Lakes);
		}
		R.True("Lakes: the home planet has lakes", Lakes.size() >= 3);
		int Checked = 0;
		bool bLevelHolds = true, bShoreAtLevel = true, bWet = true, bBedMaterial = true;
		double WorstShore = 0.0;
		for (const LakeSite& L : Lakes)
		{
			const DVec3 C = L.Centre.Normalized();
			const SurfaceInfo Centre = G.InterpolatedSurface(C, 0);
			bWet &= Centre.bUnderwater && Centre.WaterLevel == L.Level && Centre.Height < L.Level - 0.5 * L.Depth;
			const DVec3 Axis = (C.Z < 0.9 && C.Z > -0.9) ? DVec3{0, 0, 1} : DVec3{1, 0, 0};
			const DVec3 T1 = Cross(Axis, C).Normalized();
			const DVec3 T2 = Cross(C, T1);
			for (int K = 0; K < 16; ++K)
			{
				const double A = K * 0.39269908169872414;
				const DVec3 Dir = T1 * std::cos(A) + T2 * std::sin(A);
				// Inside: ground below the water. At the shore: ground at the level.
				const SurfaceInfo In = G.QuerySurface((L.Centre + Dir * (0.7 * L.Radius)).Normalized(), 0);
				bLevelHolds &= In.Height < L.Level && In.bUnderwater;
				const SurfaceInfo Shore = G.QuerySurface((L.Centre + Dir * L.Radius).Normalized(), 0);
				const double Off = std::fabs(Shore.Height - L.Level);
				WorstShore = Off > WorstShore ? Off : WorstShore;
				const DVec3 BedDir = (L.Centre + Dir * (0.5 * L.Radius)).Normalized();
				const VoxelSample Bed = G.Sample(BedDir * (G.GetRadius() + G.InterpolatedSurface(BedDir, 0).Height - 0.2), 0);
				bBedMaterial &= Bed.Material == G.Archetype().Lakes.BedMaterial;
			}
			++Checked;
		}
		bShoreAtLevel = WorstShore < 0.25;
		R.True("Lakes: centres are under water with the lake's level", Checked > 0 && bWet);
		R.True("Lakes: ground inside the shore is below the water", bLevelHolds);
		R.True("Lakes: the shoreline sits at the water level (< 0.25 m)", bShoreAtLevel);
		R.True("Lakes: beds are lake-bed material", bBedMaterial);

		// Coarse LODs (orbit, the heightfield shell): a lake narrower than two voxels is not carved
		// (node-sized pits read as black holes from orbit) and is never below the sea. Where the
		// ground lattice catches it, the Water material is blended in by coverage, with no bed or
		// shore sand ring (at node spacing those would be kilometre-wide rings).
		int CoarseChecked = 0, WaterHits = 0, WaterBlended = 0;
		bool bFlat = true, bAboveSea = true, bWaterBlend = true, bNoShoreRing = true;
		const int32_t CoarseLod = 11; // 1 km voxels: every preset lake is sub-voxel here
		const double V = PlanetGenerator::VoxelSize(CoarseLod);
		for (const LakeSite& L : Lakes)
		{
			const DVec3 C = L.Centre.Normalized();
			const SurfaceInfo Node = G.QuerySurface(C, CoarseLod);
			bFlat &= std::fabs(Node.Height - (L.Level - 1.0)) < 1e-6;
			bAboveSea &= Node.Height > 0.0;
			const double Cover = (std::min)(1.0, Pi * L.Radius * L.Radius / (V * V));
			bWaterBlend &= std::fabs(Node.LakeCover - Cover) < 1e-9; // a node in the lake: the lake's share of a cell
			const DVec3 Axis = (C.Z < 0.9 && C.Z > -0.9) ? DVec3{0, 0, 1} : DVec3{1, 0, 0};
			const DVec3 T1 = Cross(Axis, C).Normalized();
			const DVec3 T2 = Cross(C, T1);
			for (int I = -6; I <= 6; ++I)
			{
				for (int J = -6; J <= 6; ++J)
				{
					const DVec3 Dir = (L.Centre + T1 * (I * 0.25 * V) + T2 * (J * 0.25 * V)).Normalized();
					const SurfaceInfo S = G.InterpolatedSurface(Dir, CoarseLod);
					if (S.Height < 5.0 || S.Slope > 0.3)
					{
						continue; // beaches and the sea floor have sand and silt of their own; cliffs keep rock
					}
					const VoxelSample Top = G.Sample(Dir * (G.GetRadius() + S.Height - 0.2), CoarseLod);
					// Shore sand or bed silt where the biome itself has neither can only come from a lake.
					const uint8_t Own = S.Biome >= 0 ? G.Archetype().Biomes[size_t(S.Biome)].SurfaceMaterial : Mat::None;
					const uint8_t Shore = G.Archetype().Lakes.ShoreMaterial, Bed = G.Archetype().Lakes.BedMaterial;
					bNoShoreRing &= Own == Shore || Own == Bed || (Top.Material != Shore && Top.Material != Bed);
					if (S.LakeCover > 0.01)
					{
						++WaterHits;
						const bool bBlended = (Top.SecondaryMaterial == Mat::Water || Top.SecondaryMaterial == Mat::Ice)
							&& std::abs(int(Top.Blend) - int(S.LakeCover * 255.0 + 0.5)) <= 1;
						WaterBlended += bBlended ? 1 : 0;
					}
				}
			}
			++CoarseChecked;
		}
		// Spires and caves keep their own material over a pond (a few cells).
		bWaterBlend &= WaterHits > 0 && WaterBlended >= WaterHits * 95 / 100;
		R.True("Lakes: sub-voxel lakes are flat just under their level at LOD 11", CoarseChecked > 0 && bFlat);
		R.True("Lakes: sub-voxel lake ground stays above the sea", bAboveSea);
		R.True("Lakes: sub-voxel lakes blend in Water (or Ice) by coverage", bWaterBlend);
		R.True("Lakes: sub-voxel lakes draw no bed or shore ring", bNoShoreRing);

		const PlanetGenerator Moon = MakePlanet(Presets::Id::AirlessMoon, Presets::MoonSeed);
		std::vector<LakeSite> None;
		Moon.LakesNear(DVec3{0, 0, 1} * Moon.GetRadius(), 60000.0, None);
		R.True("Lakes: the airless moon has none", None.empty());
	}

	inline void SpawnIsHospitable(Reporter& R)
	{
		const PlanetGenerator G = MakePlanet(Presets::Id::TemperateHome, Presets::HomePlanetSeed);
		DVec3 D;
		const bool bFound = FindSpawnDirection(G, D);
		const SurfaceInfo S = G.InterpolatedSurface(D, 0);
		R.True("Spawn: found on the home planet", bFound);
		R.True("Spawn: dry, gentle and mild", !S.bUnderwater && S.Slope < 0.35 && S.TemperatureC > 5.0 && S.TemperatureC < 30.0);
		const PlanetGenerator Gas = MakePlanet(Presets::Id::CloudGiant, Presets::HomePlanetSeed);
		DVec3 Unused;
		R.True("Spawn: none on a gas giant", !FindSpawnDirection(Gas, Unused));

		// But an island to arrive on, whatever side is lit; never the core (a visit ended there in the dark, 2026-12-26).
		const GasWorldDef& Gw = Gas.Archetype().Gas;
		int Found = 0, Standable = 0;
		double Farthest = 0.0;
		for (int I = 0; I < 12; ++I)
		{
			const DVec3 Near = Fibonacci(I, 12);
			DVec3 P;
			if (!FindIsland(Gas, Near, P))
			{
				continue;
			}
			++Found;
			const double Alt = P.Length() - Gas.GetRadius();
			const DVec3 Up = P.Normalized();
			Standable += Alt > Gw.IslandAltitudeMin && Gas.Sample(P + Up * 2.0, 0).Distance > 0.0f && Gas.Sample(P - Up * 3.0, 0).Distance < 0.0f ? 1 : 0;
			Farthest = std::fmax(Farthest, std::acos(std::fmin(1.0, Dot(Up, Near))));
		}
		R.True("Arrival: an island near every direction of the gas giant", Found == 12);
		R.True("Arrival: solid underfoot, open above, up in the cloud band", Standable == Found);
		R.True("Arrival: within 3 degrees of what was asked", Farthest < 0.0524);
		R.True("Arrival: no islands on the home planet", !FindIsland(G, D, Unused));
	}

	// --- Preview ------------------------------------------------------------------------------

	// --- Ruins and landmarks --------------------------------------------------------------------

	/** Valid ruin sites of a world near the Fibonacci probe points (sorted by hash, de-duplicated). */
	inline std::vector<RuinSite> FindSomeRuins(const PlanetGenerator& G, int Probes, double SearchRadius, size_t Want)
	{
		std::vector<RuinSite> Sites;
		std::set<uint64_t> Seen;
		for (int I = 0; I < Probes && Sites.size() < Want; ++I)
		{
			std::vector<RuinSite> Near;
			// Stride through the Fibonacci set so the first probes are spread over the globe.
			G.RuinsNear(Fibonacci(static_cast<int>((static_cast<int64_t>(I) * 7919) % Probes), Probes) * G.GetRadius(), SearchRadius, Near);
			for (const RuinSite& S : Near)
			{
				if (Seen.insert(S.Hash).second)
				{
					Sites.push_back(S);
				}
			}
		}
		return Sites;
	}

	/** A point inside a site's stone at LOD 0, searched on a grid 0.3 .. 6 m above the ground. */
	inline bool FindStone(const PlanetGenerator& G, const RuinSite& S, DVec3& Out)
	{
		const RuinBlueprint& Bp = RuinLibrary()[static_cast<size_t>(S.Blueprint)];
		const double Reach = Bp.FootprintRadius * S.Scale;
		for (double Up = 0.3 + S.Burial; Up < 6.0 + S.Burial; Up += 0.7)
		{
			for (double X = -Reach; X <= Reach; X += 0.4)
			{
				for (double Z = -Reach; Z <= Reach; Z += 0.4)
				{
					const DVec3 P = S.Up * (G.GetRadius() + S.Ground + Up) + S.East * X + S.North * Z;
					const VoxelSample V = G.Sample(P, 0);
					if (V.Distance < -0.05f && V.Material == G.Archetype().Ruins[static_cast<size_t>(S.Layer)].StoneMaterial)
					{
						Out = P;
						return true;
					}
				}
			}
		}
		return false;
	}

	inline void RuinLibraryIsSound(Reporter& R)
	{
		const std::vector<RuinBlueprint>& L = RuinLibrary();
		bool bBaked = !L.empty(), bParentsFirst = true, bUnique = true, bNames = true;
		std::set<std::string> Names;
		for (const RuinBlueprint& B : L)
		{
			bBaked &= B.FootprintRadius > 2.0 && B.Height > 2.0 && B.MinThickness > 0.1 && !B.Parts.empty() && B.Parts.size() <= 64;
			bUnique &= Names.insert(B.Name).second;
			for (size_t I = 0; I < B.Parts.size(); ++I)
			{
				const RuinPart& P = B.Parts[I];
				bParentsFirst &= P.ParentA < static_cast<int>(I) && P.ParentB < static_cast<int>(I);
				bBaked &= std::fabs(P.AX.Length() - 1.0) < 1e-12 && std::fabs(Dot(P.AX, P.AY)) < 1e-12 && std::fabs(Dot(P.AY, P.AZ)) < 1e-12;
			}
			const std::string N = FormatRuinName(B.NamePattern, 0x1234u + Names.size());
			bNames &= N.size() > 4 && N.find('%') == std::string::npos;
		}
		R.True("Ruins: library has unique, baked blueprints with orthonormal parts", bBaked && bUnique);
		R.True("Ruins: parents come before their children", bParentsFirst);
		R.True("Ruins: names are generated", bNames && RuinProperName(42) == RuinProperName(42) && RuinProperName(42) != RuinProperName(43));
		// Each primitive is a true (or conservative) distance: probe points around a box and an arch.
		const RuinPart& Arch = L[static_cast<size_t>(FindRuinBlueprint("ArchGate"))].Parts[2];
		const double Crown = RuinSdf::Part(Arch, DVec3{0.0, Arch.Size.X + 0.5 * Arch.Ring, 0.0}, 0.0);
		const double Under = RuinSdf::Part(Arch, DVec3{0.0, 1.0, 0.0}, 0.0);
		R.True("Ruins: arch is solid at the crown and open beneath", Crown < 0.0 && Under > 1.0);
		PlanetArchetype Bad = Presets::Make(Presets::Id::TemperateHome);
		Bad.Ruins[0].Blueprints.push_back("NoSuchRuin");
		Bad.Ruins[1].CellSize = 40.0;
		R.True("Ruins: validation flags unknown blueprints and cramped cells", Bad.Validate().size() >= 2);
	}

	inline void RuinsArePlaced(Reporter& R)
	{
		const PlanetGenerator Home = MakePlanet(Presets::Id::TemperateHome, Presets::HomePlanetSeed);
		const std::vector<RuinSite> Sites = FindSomeRuins(Home, 400, 6000.0, 24);
		R.True("Ruins: the home planet has ruin sites", Sites.size() >= 12);
		std::set<int32_t> Layers, Blueprints;
		bool bGround = true, bNamed = true;
		for (const RuinSite& S : Sites)
		{
			Layers.insert(S.Layer);
			Blueprints.insert(S.Blueprint);
			const SurfaceInfo Su = Home.QuerySurface(S.Up, 3);
			bGround &= !Su.bUnderwater && Su.Slope <= Home.Archetype().Ruins[static_cast<size_t>(S.Layer)].MaxSlope && Su.Height >= 3.0;
			bNamed &= !Home.RuinSiteName(S).empty();
		}
		R.True("Ruins: sites sit on dry, gentle land", bGround);
		R.True("Ruins: sites come from several layers and blueprints", Layers.size() >= 2 && Blueprints.size() >= 4);
		R.True("Ruins: sites have display names", bNamed);

		int Solid = 0;
		const size_t Check = Sites.size() < 10 ? Sites.size() : 10;
		for (size_t I = 0; I < Check; ++I)
		{
			DVec3 P;
			Solid += FindStone(Home, Sites[I], P) ? 1 : 0;
		}
		R.True("Ruins: sites stand above the ground as stone", Solid * 10 >= static_cast<int>(Check) * 8);

		const PlanetGenerator Dune = MakePlanet(Presets::Id::DuneWorld, Presets::HomePlanetSeed);
		const PlanetGenerator Moon = MakePlanet(Presets::Id::AirlessMoon, Presets::MoonSeed);
		const PlanetGenerator Gas = MakePlanet(Presets::Id::CloudGiant, Presets::HomePlanetSeed);
		const std::vector<RuinSite> DuneSites = FindSomeRuins(Dune, 200, 8000.0, 6);
		const std::vector<RuinSite> MoonSites = FindSomeRuins(Moon, 200, 20000.0, 4);
		R.True("Ruins: the dune world has buried temples and arches", !DuneSites.empty());
		R.True("Ruins: the airless moon has only shards and monoliths", !MoonSites.empty() &&
			std::all_of(MoonSites.begin(), MoonSites.end(), [](const RuinSite& S)
			{
				const RuinCategory C = RuinLibrary()[static_cast<size_t>(S.Blueprint)].Category;
				return C == RuinCategory::Monolith;
			}));
		bool bBuried = !DuneSites.empty();
		for (const RuinSite& S : DuneSites)
		{
			bBuried &= S.Burial > 0.0;
		}
		R.True("Ruins: desert ruins are partly buried", bBuried);
		R.True("Ruins: gas giants have none", Gas.NumRuinLayers() == 0);
	}

	inline void RuinsAreDeterministicAndLodStable(Reporter& R)
	{
		const PlanetGenerator A = MakePlanet(Presets::Id::TemperateHome, Presets::HomePlanetSeed);
		const PlanetGenerator B = MakePlanet(Presets::Id::TemperateHome, Presets::HomePlanetSeed);
		const std::vector<RuinSite> SA = FindSomeRuins(A, 200, 6000.0, 8);
		const std::vector<RuinSite> SB = FindSomeRuins(B, 200, 6000.0, 8);
		bool bSame = SA.size() == SB.size() && !SA.empty();
		for (size_t I = 0; bSame && I < SA.size(); ++I)
		{
			bSame = SA[I].Hash == SB[I].Hash && SA[I].Blueprint == SB[I].Blueprint && SA[I].Scale == SB[I].Scale && SA[I].Ground == SB[I].Ground;
		}
		R.True("Ruins: same seed, same sites (bit-identical)", bSame);

		// The same site exists at every LOD, with the same attributes.
		bool bStable = !SA.empty();
		for (const RuinSite& S : SA)
		{
			const DVec3 Q = S.Up * A.GetRadius();
			for (int32_t Lod = 0; Lod <= 8; ++Lod)
			{
				RuinSite T;
				bStable &= A.FindRuinSite(S.Layer, Q, Lod, nullptr, T) && T.Hash == S.Hash && T.Blueprint == S.Blueprint && T.Scale == S.Scale && T.Decay == S.Decay;
			}
		}
		R.True("Ruins: sites are the same at every LOD", bStable);

		const PlanetGenerator Other = MakePlanet(Presets::Id::TemperateHome, Presets::HomePlanetSeed + 1);
		const std::vector<RuinSite> SO = FindSomeRuins(Other, 200, 6000.0, 8);
		R.True("Ruins: another seed places other sites", !SO.empty() && (SO.size() != SA.size() || SO[0].Hash != SA[0].Hash));

		// Column and point paths around a ruin: batched columns bit-identical to single columns.
		bool bColumns = true;
		int Checked = 0;
		for (size_t I = 0; I < SA.size() && I < 4; ++I)
		{
			const RuinSite& S = SA[I];
			const int32_t N = 9;
			std::vector<DVec3> Dirs;
			for (int32_t K = 0; K < N; ++K)
			{
				const double X = (K % 3 - 1) * 3.1, Z = (K / 3 - 1) * 2.7;
				Dirs.push_back((S.Up * A.GetRadius() + S.East * X + S.North * Z).Normalized());
			}
			std::vector<double> Radii;
			for (int32_t K = 0; K < 12; ++K)
			{
				Radii.push_back(A.GetRadius() + S.Ground - 1.0 + K * 0.75);
			}
			for (const int32_t Lod : {0, 1})
			{
				std::vector<VoxelSample> Batch(Dirs.size() * Radii.size());
				A.SampleColumns(Dirs.data(), N, Radii.data(), static_cast<int32_t>(Radii.size()), Lod, Batch.data());
				for (int32_t D = 0; D < N; ++D)
				{
					for (size_t K = 0; K < Radii.size(); ++K)
					{
						VoxelSample One;
						A.SampleColumns(&Dirs[static_cast<size_t>(D)], 1, &Radii[K], 1, Lod, &One);
						const VoxelSample& V = Batch[K * static_cast<size_t>(N) + static_cast<size_t>(D)];
						bColumns &= std::memcmp(&One.Distance, &V.Distance, sizeof(float)) == 0 && One.Material == V.Material &&
							One.SecondaryMaterial == V.SecondaryMaterial && One.Blend == V.Blend;
						++Checked;
					}
				}
			}
		}
		R.True("Ruins: batched and single column samples are bit-identical over ruins", bColumns && Checked > 0);
	}

	inline void RuinDistanceIsSound(Reporter& R)
	{
		const PlanetGenerator G = MakePlanet(Presets::Id::TemperateHome, Presets::HomePlanetSeed);
		const std::vector<RuinSite> Sites = FindSomeRuins(G, 300, 6000.0, 6);
		double WorstLipschitz = 0.0;
		int Pairs = 0, StonesWithMoss = 0, Stones = 0;
		uint64_t H = 0x5EED;
		for (const RuinSite& S : Sites)
		{
			const RuinBlueprint& Bp = RuinLibrary()[static_cast<size_t>(S.Blueprint)];
			const double Reach = Bp.FootprintRadius * S.Scale;
			for (int K = 0; K < 1500; ++K)
			{
				H = Mix64(H + 1);
				const double X = (HashToUnit(H) - 0.5) * 2.0 * Reach;
				const double Z = (HashToUnit(Mix64(H ^ 1)) - 0.5) * 2.0 * Reach;
				const double Y = HashToUnit(Mix64(H ^ 2)) * (Bp.Height * S.Scale + 2.0) - 1.0;
				const DVec3 P = S.Up * (G.GetRadius() + S.Ground + Y) + S.East * X + S.North * Z;
				const DVec3 Step{(HashToUnit(Mix64(H ^ 3)) - 0.5) * 0.3, (HashToUnit(Mix64(H ^ 4)) - 0.5) * 0.3, (HashToUnit(Mix64(H ^ 5)) - 0.5) * 0.3};
				const VoxelSample A0 = G.Sample(P, 0), A1 = G.Sample(P + Step, 0);
				if (std::fabs(A0.Distance) > 2.0f)
				{
					continue; // far air: only continuity matters there (see ApplyRuins' fade)
				}
				const double Ratio = std::fabs(static_cast<double>(A0.Distance) - static_cast<double>(A1.Distance)) / Step.Length();
				WorstLipschitz = Ratio > WorstLipschitz ? Ratio : WorstLipschitz;
				++Pairs;
				if (A0.Distance < 0.0f && A0.Distance > -0.6f && A0.Material == G.Archetype().Ruins[static_cast<size_t>(S.Layer)].StoneMaterial)
				{
					++Stones;
					StonesWithMoss += A0.SecondaryMaterial == Mat::Moss && A0.Blend > 0 ? 1 : 0;
				}
			}
		}
		// Terrain slope correction and erosion relief allow a little above 1; meshing needs < ~2.
		R.Near("Ruins: distance field stays near-Lipschitz around ruins (|grad d|)", WorstLipschitz, 1.9);
		R.True("Ruins: probed enough stone", Pairs > 500 && Stones > 50);
		R.True("Ruins: home ruins carry moss in places", StonesWithMoss > 0 && StonesWithMoss < Stones);
	}

	inline void VegetationAvoidsRuins(Reporter& R)
	{
		const PlanetGenerator G = MakePlanet(Presets::Id::TemperateHome, Presets::HomePlanetSeed);
		const VegetationCatalog Cat(G.Archetype());
		const std::vector<RuinSite> Sites = FindSomeRuins(G, 300, 6000.0, 8);
		int Trees = 0;
		bool bClear = !Sites.empty();
		for (const RuinSite& S : Sites)
		{
			DVec3 Q[4];
			QuadAround(S.Up, RuinLibrary()[static_cast<size_t>(S.Blueprint)].FootprintRadius * S.Scale + 6.0, G.GetRadius(), Q);
			std::vector<ScatterInstance> Out;
			ScatterQuad(G, Cat, Q, 0, Out);
			for (const ScatterInstance& I : Out)
			{
				if (Cat.Types[static_cast<size_t>(I.Type)].Entry->Kind != VegetationKind::Tree)
				{
					continue;
				}
				++Trees;
				const DVec3 Dir = I.Position.Normalized();
				const SurfaceInfo Su = G.InterpolatedSurface(Dir, ScatterDecisionLod);
				bClear &= G.RuinClearance(Dir * (G.GetRadius() + Su.Height + 1.0)) >= 1.8;
			}
		}
		R.True("Ruins: no tree trunk grows inside ruin stone", bClear);
		(void)Trees;

		// Glades: no tree within GladeClear of the footprint, but the forest comes back beyond it.
		int InGlade = 0, Outside = 0, Glades = 0;
		for (const RuinSite& S : Sites)
		{
			const RuinLayer& L = G.Archetype().Ruins[static_cast<size_t>(S.Layer)];
			if (L.GladeClear <= 0.0)
			{
				continue;
			}
			++Glades;
			const double Foot = RuinLibrary()[static_cast<size_t>(S.Blueprint)].FootprintRadius * S.Scale;
			const DVec3 Centre = S.Up * G.GetRadius();
			DVec3 Q[4];
			QuadAround(S.Up, Foot + L.GladeClear + L.GladeThin + 25.0, G.GetRadius(), Q);
			std::vector<ScatterInstance> Out;
			ScatterQuad(G, Cat, Q, 0, Out);
			for (const ScatterInstance& I : Out)
			{
				if (Cat.Types[static_cast<size_t>(I.Type)].Entry->Kind != VegetationKind::Tree)
				{
					continue;
				}
				const double D = (I.Position.Normalized() * G.GetRadius() - Centre).Length();
				InGlade += D < Foot + L.GladeClear - 0.01 ? 1 : 0;
				Outside += D > Foot + L.GladeClear + L.GladeThin ? 1 : 0;
			}
		}
		R.True("Ruins: sites with a glade have no trees inside it", Glades > 0 && InGlade == 0);
		R.True("Ruins: trees grow again beyond the glade", Outside > 0);
	}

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

	// --- Climate and disasters (AVPGHazards.h) --------------------------------------------------

	/**
	 * Every world but home has its own climate class and hazards; eruption vents are the volcano
	 * cones the terrain really has; the new volcanic world and ice moon are lifeless.
	 */
	inline void HazardProfiles(Reporter& R)
	{
		std::set<std::string> Classes;
		for (int P = 0; P < static_cast<int>(Presets::Id::Count); ++P)
		{
			const Presets::Id Id = static_cast<Presets::Id>(P);
			const PlanetGenerator G = MakePlanet(Id, Presets::HomePlanetSeed);
			const Hazard::BodyProfile B = MakeHazardProfile(G);
			if (Id == Presets::Id::TemperateHome)
			{
				R.True("Hazards: the home planet stays calm (no profile)", B.Empty() && B.ClimateClass.empty());
				continue;
			}
			R.True(("Hazards: " + G.Archetype().Name + " has a climate class and hazards").c_str(), !B.ClimateClass.empty() && !B.Hazards.empty());
			Classes.insert(B.ClimateClass);
		}
		R.True("Hazards: every other world has a different climate class", Classes.size() == static_cast<size_t>(Presets::Id::Count) - 1);

		for (Presets::Id Id : {Presets::Id::VolcanicWorld, Presets::Id::FrozenMoon})
		{
			const PlanetGenerator G = MakePlanet(Id, Id == Presets::Id::VolcanicWorld ? Presets::CinderSeed : Presets::RimeSeed);
			const Hazard::BodyProfile B = MakeHazardProfile(G);
			const std::string Name = G.Archetype().Name;
			R.True(("Hazards: " + Name + " has dozens of vents").c_str(), B.Vents.size() >= 40);
			// Each vent sits on a cone: the summit rim stands well above the apron 1.5 radii out.
			int OnCone = 0;
			const size_t Check = B.Vents.size() < 24 ? B.Vents.size() : 24;
			for (size_t I = 0; I < Check; ++I)
			{
				const Hazard::Vent& V = B.Vents[I];
				DVec3 East, North;
				Hazard::LocalAxes(V.Dir, East, North);
				const double Rim = G.QuerySurface((V.Dir + East * (0.16 * V.ConeRadius / G.GetRadius())).Normalized(), 0).Height;
				const double Apron = G.QuerySurface((V.Dir + East * (1.5 * V.ConeRadius / G.GetRadius())).Normalized(), 0).Height;
				OnCone += Rim - Apron > 0.5 * V.ConeHeight ? 1 : 0;
			}
			R.True(("Hazards: " + Name + " vents sit on volcano cones").c_str(), OnCone >= static_cast<int>(Check) - 1);
			// The crater: the vent itself is lower than the rim.
			const Hazard::Vent& V0 = B.Vents[0];
			DVec3 E0, N0;
			Hazard::LocalAxes(V0.Dir, E0, N0);
			const double Floor = G.QuerySurface(V0.Dir, 0).Height;
			const double Rim0 = G.QuerySurface((V0.Dir + E0 * (0.14 * V0.ConeRadius / G.GetRadius())).Normalized(), 0).Height;
			R.True(("Hazards: " + Name + " cones have a summit crater").c_str(), Rim0 - Floor > 0.15 * V0.ConeHeight);
			// Lifeless: nothing but rocks and crystals grows.
			bool bLifeless = true;
			for (const BiomeDef& Bi : G.Archetype().Biomes)
			{
				for (const VegetationEntry& Ve : Bi.Vegetation)
				{
					bLifeless = bLifeless && (Ve.Kind == VegetationKind::Rock || Ve.Kind == VegetationKind::Crystal);
				}
			}
			R.True(("Hazards: " + Name + " is lifeless").c_str(), bLifeless && !G.Archetype().Lakes.bEnabled && !G.Archetype().Atmosphere.bBreathable);
			// Over two game days something erupts somewhere.
			std::vector<Hazard::Event> Ev;
			Hazard::CollectEvents(B, 0.0, 48.0 * 3600.0, Ev);
			int Eruptions = 0;
			for (const Hazard::Event& E : Ev)
			{
				Eruptions += E.Type == Hazard::Kind::Eruption ? 1 : 0;
			}
			R.True(("Hazards: " + Name + " erupts within two game days").c_str(), Eruptions > 5);
		}

		// Weather hazards follow the air: none on the Moon, haboobs on the dune world.
		const Hazard::BodyProfile Moon = MakeHazardProfile(MakePlanet(Presets::Id::AirlessMoon, Presets::MoonSeed));
		R.True("Hazards: the Moon is airless for the hazard model", !Moon.bHasAtmosphere && Moon.AirColumnMass == 0.0);
		const Hazard::BodyProfile Dune = MakeHazardProfile(MakePlanet(Presets::Id::DuneWorld, Presets::DuneWorldSeed));
		std::vector<Hazard::Event> DuneEv;
		Hazard::CollectEvents(Dune, 0.0, 24.0 * 3600.0, DuneEv);
		bool bHaboob = false, bBand = true;
		for (const Hazard::Event& E : DuneEv)
		{
			if (E.Type == Hazard::Kind::Haboob)
			{
				bHaboob = true;
				const double Lat = std::fabs(std::asin(E.Center.Z)) * 180.0 / Pi;
				bBand = bBand && Lat >= 5.0 - 1e-9 && Lat <= 50.0 + 1e-9;
			}
		}
		R.True("Hazards: haboobs roll across the dune world every day", bHaboob);
		R.True("Hazards: haboobs form in their latitude band", bBand);
		// Vent enumeration is deterministic.
		const PlanetGenerator Gv = MakePlanet(Presets::Id::VolcanicWorld, Presets::CinderSeed);
		const Hazard::BodyProfile A1 = MakeHazardProfile(Gv), A2 = MakeHazardProfile(Gv);
		bool bSame = A1.Vents.size() == A2.Vents.size();
		for (size_t I = 0; bSame && I < A1.Vents.size(); ++I)
		{
			bSame = A1.Vents[I].Dir.X == A2.Vents[I].Dir.X && A1.Vents[I].ConeHeight == A2.Vents[I].ConeHeight;
		}
		R.True("Hazards: vents are deterministic", bSame);
	}

	/** A small map: two continents, a deep sea, two lakes at different levels, one across the date line. */
	inline std::shared_ptr<const TerrainMap> MakeSmallMap(std::vector<int16_t>& OutCodes)
	{
		constexpr int32_t W = 512, H = 256;
		OutCodes.assign(static_cast<size_t>(W) * H, 0);
		uint64_t Rng = 12345;
		for (int32_t Y = 0; Y < H; ++Y)
		{
			for (int32_t X = 0; X < W; ++X)
			{
				Rng = Mix64(Rng + 1);
				const int32_t A = (X & 255) - 128, B = Y - 128;
				int32_t V = 6000 - (A * A + B * B) + static_cast<int32_t>(Rng % 400);
				if (Y == 0 || Y == H - 1) V = -9000;
				if (Y == 40 && X == 77) V = 32767;  // spikes: the coder's escape
				if (Y == 41 && X == 77) V = -32768;
				OutCodes[static_cast<size_t>(Y) * W + static_cast<size_t>(X)] = static_cast<int16_t>(V);
			}
		}
		std::vector<TerrainMap::LakeRun> Runs;
		const int16_t Levels[2] = {5000, 3000};
		for (int32_t Y = 118; Y < 126; ++Y)
		{
			for (int32_t X = 110; X < 124; ++X) OutCodes[static_cast<size_t>(Y) * W + static_cast<size_t>(X)] = 4800;
			for (int32_t X = 0; X < 6; ++X) OutCodes[static_cast<size_t>(Y) * W + static_cast<size_t>(X)] = OutCodes[static_cast<size_t>(Y) * W + static_cast<size_t>(W - 1 - X)] = 2900;
			Runs.push_back({static_cast<uint16_t>(Y), 0, 6, 1});
			Runs.push_back({static_cast<uint16_t>(Y), 110, 14, 0});
			Runs.push_back({static_cast<uint16_t>(Y), W - 6, 6, 1});
		}
		const std::vector<uint8_t> Moist(16 * 8, 150);
		TerrainMap::Header Hd{};
		std::memcpy(Hd.Magic, "AVTM", 4);
		Hd.Version = 1;
		Hd.Width = W;
		Hd.Height = H;
		Hd.Strips = 4;
		Hd.Lakes = 2;
		Hd.Runs = static_cast<uint32_t>(Runs.size());
		Hd.MoistureWidth = 16;
		Hd.MoistureHeight = 8;
		std::vector<uint8_t> Body, File;
		std::vector<uint32_t> Sizes;
		for (size_t S = 0; S < 4; ++S)
		{
			const size_t Before = Body.size();
			MapCodec::Encode(OutCodes.data() + S * 64 * W, W, 64, Body);
			Sizes.push_back(static_cast<uint32_t>(Body.size() - Before));
		}
		auto Add = [&File](const void* Data, size_t Size)
		{
			const uint8_t* Bytes = static_cast<const uint8_t*>(Data);
			File.insert(File.end(), Bytes, Bytes + Size);
		};
		Add(&Hd, sizeof(Hd));
		Add(Sizes.data(), 16);
		Add(Levels, 4);
		Add(Runs.data(), Runs.size() * sizeof(TerrainMap::LakeRun));
		Add(Moist.data(), Moist.size());
		Add(Body.data(), Body.size());
		return TerrainMap::Load(File.data(), File.size());
	}

	inline void TerrainMapReadsBack(Reporter& R)
	{
		std::vector<int16_t> Codes;
		const std::shared_ptr<const TerrainMap> M = MakeSmallMap(Codes);
		R.True("Map: opens", M != nullptr);
		if (!M)
		{
			return;
		}
		bool bSame = true;
		double Centre = 0.0, Slope = 0.0, Seam = 0.0, Pole = 0.0;
		for (int32_t Y = 0; Y < M->Height(); ++Y)
		{
			for (int32_t X = 0; X < M->Width(); ++X)
			{
				bSame &= M->Code(X, Y) == Codes[static_cast<size_t>(Y) * static_cast<size_t>(M->Width()) + static_cast<size_t>(X)];
				if ((X * 7 + Y) % 13 == 0)
				{
					const double E = M->HeightAt(TerrainMap::Locate(M->DirectionAt(X + 0.5, Y + 0.5))).Value - M->Code(X, Y) * TerrainMap::MetresPerCode;
					Centre = std::fmax(Centre, std::fabs(E));
				}
			}
		}
		R.True("Map: every height survives the coder", bSame);
		R.Near("Map: a texel's centre has the texel's height", Centre, 1.0e-5);
		for (int I = 1; I < 200; ++I)
		{
			const double Y = 20.0 + I * 1.07;
			const double A = M->HeightAt(TerrainMap::Locate(M->DirectionAt(1.0e-7, Y))).Value, B = M->HeightAt(TerrainMap::Locate(M->DirectionAt(512.0 - 1.0e-7, Y))).Value;
			Seam = std::fmax(Seam, std::fabs(A - B));
			// The gradient against a difference quotient.
			const DVec3 D = M->DirectionAt(100.0 + I * 1.31, Y), T = Cross(DVec3{0.3, 0.2, 0.9}, D).Normalized();
			const TerrainMap::Sample S = M->HeightAt(TerrainMap::Locate(D));
			const double H = 1.0e-6;
			const double Q = (M->HeightAt(TerrainMap::Locate((D + T * H).Normalized())).Value - M->HeightAt(TerrainMap::Locate((D - T * H).Normalized())).Value) / (2.0 * H);
			Slope = std::fmax(Slope, std::fabs(Q - Dot(S.Gradient, T)) / (1.0 + std::fabs(Q)));
			const double Lon = I * 0.0314;
			for (const double Z : {-1.0, 1.0})
			{
				const DVec3 P = DVec3{1.0e-6 * std::cos(Lon), 1.0e-6 * std::sin(Lon), Z}.Normalized();
				Pole = std::fmax(Pole, std::fabs(M->HeightAt(TerrainMap::Locate(P)).Value - M->HeightAt(TerrainMap::Locate(DVec3{0, 0, Z})).Value));
			}
		}
		R.Near("Map: no step at the date line", Seam, 0.05);
		R.Near("Map: no step at the poles", Pole, 0.05);
		R.Near("Map: gradients match differences", Slope, 2.0e-3);
		std::string Error;
		const uint8_t Pointer[80] = {'v', 'e', 'r', 's', 'i', 'o', 'n'};
		R.True("Map: refuses what isn't a map", !TerrainMap::Load(Pointer, sizeof(Pointer), &Error) && !Error.empty());
	}

	/** Water never stands against open air, and every sheet covers the water it is for. */
	inline void MapLakesHold(Reporter& R, const PlanetGenerator& G, const char* Name, size_t Stride)
	{
		const TerrainMap& M = *G.GetMap();
		int Shores = 0, Walls = 0, Jumps = 0, Uncovered = 0, Wet = 0, Overlaps = 0;
		for (size_t K = 0; K < M.LakeRuns().size(); K += Stride)
		{
			const TerrainMap::LakeRun Run = M.LakeRuns()[K];
			for (int End = 0; End < 2; ++End)
			{
				const double X0 = End ? Run.First + Run.Count : Run.First;
				SurfaceInfo Prev;
				for (int I = 0; I <= 60; ++I)
				{
					const SurfaceInfo S = G.QuerySurface(M.DirectionAt(X0 + (I - 30) / 15.0, Run.Row + 0.5 + 0.3 * std::sin(I * 0.2)), 3);
					if (I > 0)
					{
						const bool bA = S.bUnderwater && S.WaterLevel > 0.0, bB = Prev.bUnderwater && Prev.WaterLevel > 0.0;
						if (bA != bB)
						{
							++Shores;
							const double Level = bA ? S.WaterLevel : Prev.WaterLevel, Bank = bA ? Prev.Height : S.Height;
							Walls += Bank < Level - 1.0 ? 1 : 0;
						}
						Jumps += bA && bB && S.WaterLevel != Prev.WaterLevel ? 1 : 0;
					}
					Prev = S;
				}
			}
			if (K % (Stride * 16) == 0)
			{
				// Sheets around the run's middle against the ground on a grid of points.
				const double Cx = Run.First + 0.5 * Run.Count, Cy = Run.Row + 0.5;
				std::vector<PlanetGenerator::LakeSheet> Sheets;
				G.MapLakesNear(M.DirectionAt(Cx, Cy) * G.GetRadius(), 6000.0, (K / (Stride * 16)) % 2 ? 3000.0 : 0.0, Sheets);
				for (int I = 0; I < 64; ++I)
				{
					const DVec3 D = M.DirectionAt(Cx + (I % 8 - 3.5) * 0.7113 + 0.0171, Cy + (I / 8 - 3.5) * 0.6931);
					const SurfaceInfo S = G.QuerySurface(D, 0);
					if (!S.bUnderwater || S.WaterLevel <= 0.0)
					{
						continue;
					}
					++Wet;
					int Over = 0;
					for (const PlanetGenerator::LakeSheet& L : Sheets)
					{
						if (L.LakeId != S.LakeId) continue;
						const size_t Row = static_cast<size_t>(L.Steps) + 1;
						for (size_t J = 0; J + 1 < Row; ++J)
						{
							for (size_t C = 0; C + 1 < Row; ++C)
							{
								const size_t A = J * Row + C;
								auto Inside = [&](size_t P, size_t Q, size_t T)
								{
									return L.Wet[P] && L.Wet[Q] && L.Wet[T] && Dot(Cross(L.Points[P], L.Points[Q]), D) >= 0.0 && Dot(Cross(L.Points[Q], L.Points[T]), D) >= 0.0
										&& Dot(Cross(L.Points[T], L.Points[P]), D) >= 0.0;
								};
								Over += Inside(A, A + 1, A + Row + 1) || Inside(A, A + Row + 1, A + Row) ? 1 : 0;
							}
						}
					}
					Uncovered += Over == 0 ? 1 : 0;
					Overlaps += Over > 1 ? 1 : 0;
				}
			}
		}
		const std::string N = Name;
		R.True((N + ": lakes have shores and water").c_str(), Shores > 20 && Wet > 20);
		R.True((N + ": no lake stands above open ground").c_str(), Walls == 0);
		R.True((N + ": one level per water").c_str(), Jumps == 0);
		R.True((N + ": the sheets cover the water").c_str(), Uncovered == 0);
		R.True((N + ": the sheets do not overlap").c_str(), Overlaps == 0);
		if (Walls + Jumps + Uncovered + Overlaps > 0)
		{
			std::printf("      shores %d walls %d jumps %d wet %d uncovered %d overlaps %d\n", Shores, Walls, Jumps, Wet, Uncovered, Overlaps);
		}
	}

	inline PlanetGenerator MakeMapPlanet(const std::shared_ptr<const TerrainMap>& Map, bool bGullies = true)
	{
		PlanetDesc D;
		D.Archetype = Presets::Make(Presets::Id::TemperateHome);
		D.Seed = Presets::HomePlanetSeed;
		D.Map = Map;
		D.Archetype.Trails.bEnabled = false; // tested on their own: they would be made at every place asked about
		if (!bGullies)
		{
			D.Archetype.Terrain.Map.Gullies = 0.0;
		}
		return PlanetGenerator(D);
	}

	/** Borders, mountains and coasts of the home planet, as numbers: what they were before is in Docs/HomeMap.md. */
	inline void MapLandLooksNatural(Reporter& R, const PlanetGenerator& G, const TerrainMap& Map)
	{
		const std::vector<BiomeDef>& Biomes = G.Archetype().Biomes;
		auto Ask = [&](const DVec3& D, int32_t Lod) { return G.QuerySurface(D, Lod, nullptr, PlanetGenerator::TrailUse::None); };
		const double Radius = G.GetRadius();
		double Lo = 0.0, Hi = 0.0;
		G.GetRadiusBounds(Lo, Hi);
		constexpr int N = 24000;
		int Low = 0, Ponds = 0, Sand = 0, InlandSand = 0, Slopes = 0, WrongSlopes = 0, Alpine = 0;
		double Near = 0.0, Far = 0.0;
		bool bInside = true, bWeights = true;
		for (int I = 0; I < N; ++I)
		{
			const DVec3 D = Fibonacci(I, N);
			const SurfaceInfo S = Ask(D, 1);
			bInside &= Radius + S.Height > Lo && Radius + S.Height < Hi;
			bWeights &= S.Blend3 >= 0.0 && S.Blend2 >= S.Blend3 && S.Blend2 + 2.0 * S.Blend3 <= 1.0 + 1.0e-9 && (S.Blend3 == 0.0 || S.Biome3 >= 0);
			if (S.bUnderwater || Biomes[static_cast<size_t>(S.Biome)].Name != "Alpine")
			{
				continue;
			}
			++Alpine;
			const DVec3 X = Cross(D, DVec3{0.3, 0.5, 0.8}).Normalized();
			auto Beside = [&](double M) { return Ask((D * Radius + X * M).Normalized(), 1).Height; };
			const double Bend50 = Beside(50.0) + Beside(-50.0) - 2.0 * S.Height, Bend400 = Beside(400.0) + Beside(-400.0) - 2.0 * S.Height;
			Near += Bend50 * Bend50 / (50.0 * 50.0);
			Far += Bend400 * Bend400 / (400.0 * 400.0);
			++Slopes;
			WrongSlopes += std::fabs((Beside(0.05) - Beside(-0.05)) / 0.1 - Dot(S.Gradient, X)) / (1.0 + S.Slope) > 0.25 ? 1 : 0;
		}
		// Low coasts are rare: many places, but the ground is only asked for on them.
		constexpr int Coasts = 150000;
		for (int I = 0; I < Coasts; ++I)
		{
			const DVec3 D = Fibonacci(I, Coasts);
			const auto Place = TerrainMap::Locate(D);
			const double Drawn = Map.HeightAt(Place).Value;
			if (Drawn < -30.0 || Drawn > 30.0)
			{
				continue;
			}
			const SurfaceInfo S = Ask(D, 3);
			if (Drawn > 0.0 && Drawn < 5.0 && S.LakeId == 0)
			{
				++Low;
				Ponds += S.Height < 0.0 ? 1 : 0;
			}
			if (!S.bUnderwater && Biomes[static_cast<size_t>(S.Biome)].Name == "Beach")
			{
				++Sand;
				InlandSand += Map.SeaShare(Place) <= 0.0 ? 1 : 0;
			}
		}
		R.True("Home map: rock and gullies stay inside the planet's bounds", bInside);
		R.True("Home map: weights of the three biomes are in order", bWeights);
		R.True("Home map: no sea water on low plains (3%)", Low > 500 && Ponds * 100 <= 3 * Low);
		R.True("Home map: sand lies by the sea (8%)", Sand > 200 && InlandSand * 100 <= 8 * Sand);
		R.True("Home map: mountains are broken at 50 m, half as much as at 400 m or more", Alpine > 300 && std::sqrt(Near / Far) > 0.5);
		R.True("Home map: the stored slope is close on 93% of the mountains", WrongSlopes * 100 <= 7 * Slopes);

		// The fall line turns slowly, also over a crest: where it jumped, gullies broke into rows of equal ripples.
		double Turn = 0.0;
		for (int I = 0; I < 20000; ++I)
		{
			const DVec3 D = Fibonacci(I, 20000), Q = D * Radius, X = Cross(D, DVec3{0.3, 0.5, 0.8}).Normalized() * 4.0;
			const TerrainMapDef& Def = G.Archetype().Terrain.Map;
			Turn = std::fmax(Turn, (Crags::SpurSlope(Def.Ridges, Presets::HomePlanetSeed, Q + X) - Crags::SpurSlope(Def.Ridges, Presets::HomePlanetSeed, Q)).Length() * Def.RidgeMax);
		}
		R.True("Home map: the fall line turns slowly over crests", Turn < 0.1);

		// Walks across the land: nothing under the feet changes from one step to the next.
		constexpr double Step = 25.0;
		int Steps = 0, Jumps = 0;
		for (int I = 0; I < 160; ++I)
		{
			const DVec3 D = Fibonacci(I, 160), X = Cross(D, DVec3{0.3, 0.5, 0.8}).Normalized();
			SurfaceInfo Last;
			bool bLast = false;
			for (int K = 0; K < 200; ++K)
			{
				const SurfaceInfo S = Ask((D * Radius + X * (K * Step)).Normalized(), 3);
				const bool bCounts = !S.bUnderwater && S.Slope < 0.4;
				if (bCounts && bLast)
				{
					double Most = 0.0;
					bool bShore = false;
					for (int32_t B = 0; B < static_cast<int32_t>(Biomes.size()); ++B)
					{
						auto Weight = [B](const SurfaceInfo& P)
						{
							return (P.Biome == B ? 1.0 - P.Blend2 - P.Blend3 : 0.0) + (P.Biome2 == B ? P.Blend2 : 0.0) + (P.Biome3 == B ? P.Blend3 : 0.0);
						};
						const double A = Weight(S), C = Weight(Last);
						bShore |= Biomes[static_cast<size_t>(B)].Name == "Beach" && A + C > 0.0;
						Most = std::fmax(Most, std::fabs(A - C));
					}
					++Steps;
					Jumps += !bShore && Most > 0.1 ? 1 : 0;
				}
				Last = S;
				bLast = bCounts;
			}
		}
		R.True("Home map: biomes change slowly on foot (one step of 25 m in 1,000 by more than a tenth)", Steps > 2000 && Jumps * 1000 <= Steps);
		std::printf("      ponds %d/%d, inland sand %d/%d, relief %.2f, turn %.3f, slopes %d/%d, jumps %d/%d\n", Ponds, Low, InlandSand, Sand, std::sqrt(Near / Far), Turn, WrongSlopes, Slopes, Jumps, Steps);
	}

	/** The large shapes are worked out every 16 voxels: the ground may not bend more along those lines than between them. */
	inline void MapGroundHasNoCreases(Reporter& R)
	{
		std::vector<int16_t> Codes;
		const PlanetGenerator G = MakeMapPlanet(MakeSmallMap(Codes));
		constexpr int32_t Lod = 1;
		const int64_t N = CubeSphere::Resolution(G.GetRadius(), G.MacroSpacing(Lod));
		double OnLine = 0.0, Between = 0.0;
		int32_t Places = 0;
		for (int32_t K = 0; K < 600; ++K)
		{
			const int64_t I = N / 8 + (N * 3 / 4) * ((K * 7) % 600) / 600;
			const double V = CubeSphere::NodeCoord(N / 8 + (N * 3 / 4) * ((K * 131) % 600) / 600, N);
			const auto Bend = [&](double At)
			{
				// A metre to each side: only a crease bends the ground there.
				const auto Height = [&](double U) { return G.QuerySurface(CubeSphere::ToCube(K % 6, U, V).Normalized(), Lod).Height; };
				const double Step = 0.125 / static_cast<double>(N);
				return std::fabs(Height(At - Step) - 2.0 * Height(At) + Height(At + Step));
			};
			OnLine += Bend(CubeSphere::NodeCoord(I, N));
			Between += Bend(CubeSphere::NodeCoord(I, N) + 1.0 / static_cast<double>(N));
			++Places;
		}
		R.True("Home map: no creases along the lattice of the large shapes", OnLine < 1.2 * Between);
		std::printf("      bend on the lines %.4f m, between them %.4f m (%d places)\n", OnLine / Places, Between / Places, Places);
	}

	inline void MapShapesThePlanet(Reporter& R)
	{
		std::vector<int16_t> Codes;
		const PlanetGenerator G = MakeMapPlanet(MakeSmallMap(Codes));
		double Lo = 0.0, Hi = 0.0;
		G.GetRadiusBounds(Lo, Hi);
		bool bInside = true;
		for (int I = 0; I < 4000; ++I)
		{
			const SurfaceInfo S = G.QuerySurface(Fibonacci(I, 4000), 0);
			bInside &= G.GetRadius() + S.Height > Lo && G.GetRadius() + S.Height < Hi && S.Biome >= 0;
		}
		R.True("Map planet: the ground stays inside the bounds", bInside);
		MapLakesHold(R, G, "Map planet", 1);
	}

	/** A marsh: pools with a sheet of water on each and none beside them, ground without steps, and few trees in it. */
	inline void MarshHoldsWater(Reporter& R, const PlanetGenerator& G)
	{
		const double Radius = G.GetRadius();
		const double La = 31.8976 / 57.29577951308232, Lo = -91.1438 / 57.29577951308232;
		const DVec3 D{std::cos(La) * std::cos(Lo), std::cos(La) * std::sin(Lo), -std::sin(La)};
		const DVec3 X = Cross(DVec3{0, 0, 1}, D).Normalized(), Y = Cross(D, X);
		int32_t Wet = 0, Marsh = 0, Rough = 0;
		double Deepest = 0.0;
		constexpr int32_t N = 60;
		for (int32_t K = 0; K < N * N; ++K)
		{
			const DVec3 P = D * Radius + X * ((K % N - N / 2) * 11.3) + Y * ((K / N - N / 2) * 11.3);
			const SurfaceInfo S = G.QuerySurface(P.Normalized(), 1);
			Marsh += S.Marsh > 0.5 ? 1 : 0;
			Wet += S.bUnderwater ? 1 : 0;
			Deepest = S.bUnderwater && S.WaterLevel - S.Height > Deepest ? S.WaterLevel - S.Height : Deepest;
			const double Step = 0.05, Rise = (G.QuerySurface((P + X * Step).Normalized(), 1).Height - G.QuerySurface((P - X * Step).Normalized(), 1).Height) / (2.0 * Step);
			Rough += std::abs(Rise - Dot(S.Gradient, X)) > 0.05 ? 1 : 0;
		}
		R.True("Marsh: pools cover a fifth to a half of it", Marsh > N * N / 2 && Wet * 5 > Marsh && Wet * 2 < Marsh);
		R.True("Marsh: they are shallow enough to wade", Deepest > 0.4 && Deepest < 1.0);
		R.True("Marsh: its ground is smooth and its slope exact", Rough < N * N / 200);

		std::vector<PlanetGenerator::LakeSheet> Sheets;
		G.PoolsNear(D * Radius, 300.0, Sheets);
		int32_t Floating = 0, Missing = 0, Down = 0;
		for (size_t K = 0; K < Sheets.size(); ++K)
		{
			const PlanetGenerator::LakeSheet& S = Sheets[K];
			const int32_t Row = S.Steps + 1;
			Down += Dot(Cross(S.Points[1] - S.Points[0], S.Points[static_cast<size_t>(Row)] - S.Points[0]), S.Centre) > 0.0 ? 0 : 1;
			for (int32_t C = static_cast<int32_t>(K % 7); C < S.Steps * S.Steps; C += 7)
			{
				const size_t A = static_cast<size_t>(C / S.Steps * Row + C % S.Steps), B = A + static_cast<size_t>(Row);
				const SurfaceInfo At = G.QuerySurface((S.Points[A] + S.Points[A + 1] + S.Points[B] + S.Points[B + 1]).Normalized(), 0);
				const bool bOwn = At.bUnderwater && At.WaterLevel == S.Level;
				const bool bDrawn = S.Wet[A] && S.Wet[A + 1] && S.Wet[B] && S.Wet[B + 1];
				Floating += bDrawn && !bOwn && At.Height < S.Level - 0.02 ? 1 : 0;
				Missing += !bDrawn && bOwn ? 1 : 0;
			}
		}
		R.True("Marsh: its water comes as sheets that face up", Sheets.size() > 3 && Down == 0);
		R.True("Marsh: no sheet hangs over lower ground, no pool is without one", Floating == 0 && Missing == 0);

		const VegetationCatalog Catalog(G.Archetype());
		int32_t InWater = 0, Trees = 0, Cattails = 0, HighAndDry = 0;
		for (int32_t K = 0; K < 16; ++K)
		{
			const double A = (K % 4 - 2) * 32.0, B = (K / 4 - 2) * 32.0;
			DVec3 Q[4];
			QuadAround((D * Radius + X * A + Y * B).Normalized(), 32.0, Radius, Q);
			std::vector<ScatterInstance> All;
			ScatterQuad(G, Catalog, Q, 0, All);
			for (const ScatterInstance& I : All)
			{
				const VegetationEntry& V = *Catalog.Types[static_cast<size_t>(I.Type)].Entry;
				const bool bTree = V.Kind == VegetationKind::Tree, bCattail = V.Name == "Cattails";
				if (!bTree && !bCattail)
				{
					continue;
				}
				const SurfaceInfo S = G.QuerySurface(I.Position.Normalized(), 0);
				Trees += bTree ? 1 : 0;
				Cattails += bCattail ? 1 : 0;
				InWater += bTree && S.WaterLevel - S.Height > 0.1 ? 1 : 0;
				HighAndDry += bCattail && S.Height - S.WaterLevel > 0.25 ? 1 : 0;
			}
		}
		R.True("Marsh: trees stand on its hummocks, not in its pools", Trees > 10 && InWater == 0);
		R.True("Marsh: cattails keep to the water", Cattails > 200 && HighAndDry * 50 < Cattails);
	}

	/** The home planet's own map (Content/AVPlanets/Aster.avmap), for runners that can read the file. */
	inline constexpr uint64_t GoldenMapHash = 0xe340811e20e40249ull;
	/** The forest at the start leaves room for a take-off: 440 m of level grass, 50 m wide, without a tree, a rock or a log. */
	inline void StartMeadowTakesAnAircraft(Reporter& R, const PlanetGenerator& G, const DVec3& Start)
	{
		const TerrainMapDef& M = G.Archetype().Terrain.Map;
		const double Radius = G.GetRadius();
		const DVec3 North = (DVec3{0.0, 0.0, -1.0} - Start * -Start.Z).Normalized();
		const DVec3 East = DVec3{-Start.Y, Start.X, 0.0}.Normalized();
		const double Turn = M.MeadowAxis * 3.14159265358979323846 / 180.0, Sn = std::sin(Turn), Cs = std::cos(Turn);
		auto At = [&](double Along, double Across)
		{
			return (Start * Radius + East * (M.MeadowEast + Along * Sn + Across * Cs) + North * (M.MeadowNorth + Along * Cs - Across * Sn)).Normalized();
		};
		const VegetationCatalog Catalog(G.Archetype());
		auto Tall = [&](double A0, double A1, double C0, double C1)
		{
			DVec3 Q[4] = {At(A0, C0), At(A1, C0), At(A1, C1), At(A0, C1)};
			if (Dot(Cross(Q[0], Q[1]), Q[2]) < 0.0)
			{
				const DVec3 Swap = Q[1];
				Q[1] = Q[3];
				Q[3] = Swap;
			}
			std::vector<ScatterInstance> All;
			ScatterQuad(G, Catalog, Q, 2, All); // no grass at this LOD
			return All.size();
		};
		size_t OnRun = 0, Beside = 0;
		for (double A = -220.0; A < 219.0; A += 55.0)
		{
			OnRun += Tall(A, A + 55.0, -25.0, 25.0);
			Beside += Tall(A, A + 55.0, 110.0, 160.0);
		}
		double Low = 1e9, High = -1e9, Steep = 0.0, Turf = 1.0;
		for (double A = -220.0; A <= 220.0; A += 10.0)
		{
			for (double C = -20.0; C <= 20.0; C += 10.0)
			{
				const SurfaceInfo S = G.QuerySurface(At(A, C), 0);
				Low = std::fmin(Low, S.Height);
				High = std::fmax(High, S.Height);
				Steep = std::fmax(Steep, S.bUnderwater ? 9.0 : S.Slope);
				Turf = std::fmin(Turf, S.Turf);
			}
		}
		R.True("Home map: nothing stands on the take-off run by the start", OnRun == 0);
		R.True("Home map: the forest stands beside it", Beside > 50);
		R.True("Home map: the run is level grass", Steep < 0.17 && High - Low < 6.0 && Turf > 0.5);
		R.True("Home map: the start itself stays in the forest", G.StartMeadow(Start) == 0.0);
	}

	inline void HomeMap(Reporter& R, const std::shared_ptr<const TerrainMap>& Map)
	{
		// The calibration points that came with the map: column, row (from the north-west), sample code.
		constexpr int32_t Points[7][3] = {{4096, 2048, 32579}, {640, 730, 24742}, {8046, 806, 33270}, {100, 0, 36102}, {100, 4095, 19541}, {7432, 2828, 4795}, {382, 1035, 59467}};
		bool bExact = Map->Width() == 8192 && Map->Height() == 4096;
		for (const auto& P : Points)
		{
			bExact = bExact && Map->Code(P[0], P[1]) == P[2] - 32768;
			const double H = Map->HeightAt(TerrainMap::Locate(Map->DirectionAt(P[0] + 0.5, P[1] + 0.5))).Value;
			bExact = bExact && std::fabs(H - (P[2] - 32768) * 0.3125) < 1.0e-3;
		}
		R.True("Home map: the seven calibration points", bExact);
		// North is the -Z pole, 90 degrees east is +Y: the north pole of the map is land, 1,042 m high.
		R.Near("Home map: the north pole is at -Z", std::fabs(Map->HeightAt(TerrainMap::Locate({0.0, 0.0, -1.0})).Value - 1041.875), 1.0);

		const PlanetGenerator G = MakeMapPlanet(Map);
		const uint64_t Hash = GoldenHash(G);
		R.True("Home map: golden hash matches", Hash == GoldenMapHash);
		if (Hash != GoldenMapHash)
		{
			std::printf("      GoldenMapHash = 0x%016llxull\n", static_cast<unsigned long long>(Hash));
		}
		{
			std::vector<DVec3> Places;
			for (int I = 0; I < 150; ++I) Places.push_back(Fibonacci(I, 150));
			ColumnBoundsHold(R, G, Places, "the map's planet");
		}
		int Land = 0, Forest = 0;
		constexpr int N = 20000;
		for (int I = 0; I < N; ++I)
		{
			const SurfaceInfo S = G.QuerySurface(Fibonacci(I, N), 5);
			Land += S.bUnderwater ? 0 : 1;
			const std::string& B = G.Archetype().Biomes[static_cast<size_t>(S.Biome)].Name;
			Forest += !S.bUnderwater && (B == "Temperate Forest" || B == "Boreal Forest" || B == "Rainforest") ? 1 : 0;
		}
		R.True("Home map: about a third is land", Land > N * 30 / 100 && Land < N * 36 / 100);
		R.True("Home map: a sixth of the land or more is forest", Forest * 6 >= Land);
		DVec3 Start;
		const bool bStart = FindSpawnDirection(G, Start);
		const SurfaceInfo S = G.QuerySurface(Start, 0);
		R.True("Home map: the start is dry, gentle and in a forest", bStart && !S.bUnderwater && S.Slope < 0.3 && S.Height < 1500.0
			&& G.Archetype().Biomes[static_cast<size_t>(S.Biome)].Name == "Temperate Forest");
		// A new map or seed can put the chosen start under water or on a slope; the search then quietly takes over.
		const TerrainMapDef& Def = G.Archetype().Terrain.Map;
		R.True("Home map: it is the start chosen by hand", std::abs(std::asin(-Start.Z) * 57.29577951308232 - Def.StartLatitude) < 1e-6
			&& std::abs(std::atan2(Start.Y, Start.X) * 57.29577951308232 - Def.StartLongitude) < 1e-6);
		StartMeadowTakesAnAircraft(R, G, Start);
		MapLakesHold(R, G, "Home map", 97);
		MarshHoldsWater(R, G);
		ValleysAreAlpine(R, G, MakeMapPlanet(Map, false));
		MapLandLooksNatural(R, G, *Map);
	}

	inline void RunAll(Reporter& R)
	{
		NoiseRangeAndDerivatives(R);
		NoiseGolden(R);
		FastFloorIsExact(R);
		NoisePairIsExact(R);
		LakesNeverSwapInMemos(R);
		PresetsValidate(R);
		WorldsAreDistinct(R);
		GoldenPlanets(R);
		BiomeBordersAreSoft(R);
		DirectMacroOnlyWhenCoarse(R);
		SeedsChangeTheWorld(R);
		BlockEqualsPointSamples(R);
		ColumnsAreSelfConsistent(R);
		ColumnBoundsHoldEverywhere(R);
		ThreadMemosNeverMixPlanets(R);
		RadiusBoundsHold(R);
		DistanceFieldQuality(R);
		LodConsistency(R);
		HomePlanetBiomes(R);
		SeaFloorBlendsSoftly(R);
		MoonIsAirlessAndDead(R);
		LandmarksExist(R);
		CavesExist(R);
		BeachesHaveNoHoles(R);
		CaveMouthsWearSoil(R);
		GasGiantIslands(R);
		ScatterDeterministicAndOnGround(R);
		EcologyShapesTheGround(R);
		TrailsConnectPlaces(R);
		TrailsAreMadeNearbyOnly(R);
		TrailsMarkTheGround(R);
		ScatterTilesWithoutDuplicates(R);
		ScatterStableAcrossLods(R);
		SeaFloorLife(R);
		FaunaData(R);
		LakesHoldWater(R);
		SpawnIsHospitable(R);
		RuinLibraryIsSound(R);
		RuinsArePlaced(R);
		RuinsAreDeterministicAndLodStable(R);
		RuinDistanceIsSound(R);
		VegetationAvoidsRuins(R);
		PreviewRenders(R);
		HazardProfiles(R);
		TerrainMapReadsBack(R);
		MapShapesThePlanet(R);
		MapGroundHasNoCreases(R);
	}
} // namespace AV::PlanetGen::Tests
