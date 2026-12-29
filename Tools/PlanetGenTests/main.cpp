// Copyright AetherVoxel. All rights reserved.
//
// Standalone runner for the AVPlanetGen pure test cases (what CI runs, no Unreal needed):
//
//   cmake -S Tools/PlanetGenTests -B Build/PlanetGenTests -DCMAKE_BUILD_TYPE=Release
//   cmake --build Build/PlanetGenTests && ./Build/PlanetGenTests/av_planetgen_tests
//
// --print-golden prints the current golden hashes (only after an intentional generation change).
// --bench prints SampleBlock timings for a 33^3 surface chunk per preset, then the SampleColumns
// timings AVVoxel actually pays: a 35x35 direction x 35 radius LOD 0 chunk inside a cave region,
// "cold" (a new chunk position every call) and "stacked" (the next chunk down the same columns).

#include "PlanetGen/Tests/AVPlanetGenTestCases.h"

#include <chrono>
#include <cstdio>
#include <cstring>

namespace
{
	struct ConsoleReporter final : AV::Tests::Reporter
	{
		int Passed = 0;
		int Failed = 0;

		void Near(const char* Name, double Error, double Tolerance) override
		{
			const bool bOk = Error <= Tolerance;
			Record(bOk);
			std::printf("%s  %-74s err=%.3e tol=%.1e\n", bOk ? "PASS" : "FAIL", Name, Error, Tolerance);
		}

		void True(const char* Name, bool bCondition) override
		{
			Record(bCondition);
			std::printf("%s  %s\n", bCondition ? "PASS" : "FAIL", Name);
		}

		void Record(bool bOk) { bOk ? ++Passed : ++Failed; }
	};

	void PrintGolden()
	{
		using namespace AV::PlanetGen;
		std::printf("inline constexpr uint64_t GoldenNoiseHash = 0x%016llxull;\n", static_cast<unsigned long long>(Tests::NoiseHash()));
		for (const Tests::GoldenEntry& E : Tests::Golden)
		{
			const PlanetGenerator G = Tests::MakePlanet(E.Preset, E.Seed);
			std::printf("%-14s 0x%016llxull\n", G.Archetype().Name.c_str(), static_cast<unsigned long long>(Tests::GoldenHash(G)));
		}
		std::printf("inline constexpr uint64_t GoldenTrailHash = 0x%016llxull;\n", static_cast<unsigned long long>(Tests::TrailHash(Tests::MakeTrailPlanet())));
	}

	void BenchColumns()
	{
		using namespace AV;
		using namespace AV::PlanetGen;
		for (int P = 0; P < static_cast<int>(Presets::Id::Count); ++P)
		{
			const PlanetGenerator G = PlanetGen::Tests::MakePlanet(static_cast<Presets::Id>(P), Presets::HomePlanetSeed);
			if (G.Archetype().Kind == WorldKind::GasGiant)
			{
				continue;
			}
			const double R = G.GetRadius();
			const double Vs = PlanetGenerator::VoxelSize(0);
			// A dry direction deep inside a cave region (the worst case).
			DVec3 Centre{1, 0, 0};
			for (int I = 0; I < 4000; ++I)
			{
				const double U = -0.7 + 1.4 * ((I * 37) % 4000) / 4000.0, V = -0.7 + 1.4 * ((I * 91) % 4000) / 4000.0;
				const DVec3 D = DVec3{1, U, V}.Normalized();
				const SurfaceInfo S = G.QuerySurface(D, 4);
				if (!S.bUnderwater && S.CaveRegion > G.Archetype().Caves.RegionThreshold + 0.2)
				{
					Centre = D;
					break;
				}
			}
			const CubeSphere::FaceCoord F = CubeSphere::FromDirection(Centre);
			const double Step = Vs / R;
			std::vector<VoxelSample> Out(35 * 35 * 35);
			for (int Mode = 0; Mode < 2; ++Mode)
			{
				double Best = 1e9, Sum = 0.0;
				int Count = 0;
				for (int Rep = 0; Rep < 16; ++Rep)
				{
					const double Shift = Mode == 0 ? Rep * 32 * Step : 0.0;
					std::vector<DVec3> Dirs;
					for (int Y = 0; Y < 35; ++Y)
						for (int X = 0; X < 35; ++X)
							Dirs.push_back(CubeSphere::ToCube(F.Face, F.U + Shift + (X - 17) * Step, F.V + (Y - 17) * Step).Normalized());
					const double Ground = G.InterpolatedSurface(Dirs[17 * 35 + 17], 0).Height;
					const double Top = Mode == 0 ? Ground - 40.0 : Ground - 40.0 - Rep * 16.0;
					double Radii[35];
					for (int Z = 0; Z < 35; ++Z) Radii[Z] = R + Top + (Z - 17) * Vs;
					const auto T0 = std::chrono::steady_clock::now();
					G.SampleColumns(Dirs.data(), 35 * 35, Radii, 35, 0, Out.data());
					const double Ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - T0).count();
					if (Rep > 0)
					{
						Best = Ms < Best ? Ms : Best;
						Sum += Ms;
						++Count;
					}
				}
				std::printf("%-14s LOD 0  35^3 SampleColumns, cave region, %-7s  min %5.2f ms  mean %5.2f ms\n",
					G.Archetype().Name.c_str(), Mode == 0 ? "cold" : "stacked", Best, Sum / Count);
			}
		}
	}

	/** What a ruin costs AVVoxel: 35^3 LOD 0 and LOD 2 column chunks centred on ruin sites vs beside them. */
	void BenchRuins()
	{
		using namespace AV;
		using namespace AV::PlanetGen;
		for (const Presets::Id Id : {Presets::Id::TemperateHome, Presets::Id::DuneWorld})
		{
			const PlanetGenerator G = PlanetGen::Tests::MakePlanet(Id, Presets::HomePlanetSeed);
			const std::vector<RuinSite> Sites = PlanetGen::Tests::FindSomeRuins(G, 300, 6000.0, 12);
			for (const int32_t Lod : {0, 2})
			{
				const double Vs = PlanetGenerator::VoxelSize(Lod);
				std::vector<VoxelSample> Out(35 * 35 * 35);
				double OnSum = 0.0, OffSum = 0.0, OnMax = 0.0;
				int Count = 0;
				for (const RuinSite& S : Sites)
				{
					for (int Pass = 0; Pass < 2; ++Pass)
					{
						// Pass 0 on the site, pass 1 one chunk-width to the side (no ruin): same terrain kind.
						const DVec3 C = (S.Up * G.GetRadius() + S.East * (Pass == 0 ? 0.0 : 400.0)).Normalized();
						const DVec3 T1 = S.East, T2 = S.North;
						std::vector<DVec3> Dirs;
						for (int Y = 0; Y < 35; ++Y)
							for (int X = 0; X < 35; ++X)
								Dirs.push_back((C * G.GetRadius() + T1 * ((X - 17) * Vs) + T2 * ((Y - 17) * Vs)).Normalized());
						const double Ground = G.InterpolatedSurface(C, Lod).Height;
						double Radii[35];
						for (int Z = 0; Z < 35; ++Z) Radii[Z] = G.GetRadius() + Ground + (Z - 8) * Vs;
						G.SampleColumns(Dirs.data(), 35 * 35, Radii, 35, Lod, Out.data()); // warm the memos like a stacked chunk
						const auto T0 = std::chrono::steady_clock::now();
						G.SampleColumns(Dirs.data(), 35 * 35, Radii, 35, Lod, Out.data());
						const double Ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - T0).count();
						(Pass == 0 ? OnSum : OffSum) += Ms;
						OnMax = Pass == 0 && Ms > OnMax ? Ms : OnMax;
					}
					++Count;
				}
				if (Count > 0)
				{
					std::printf("%-14s LOD %d  35^3 SampleColumns over %2d ruin sites  mean %5.2f ms (max %5.2f)   beside them %5.2f ms\n",
						G.Archetype().Name.c_str(), Lod, Count, OnSum / Count, OnMax, OffSum / Count);
				}
			}
		}
	}

	void Bench()
	{
		using namespace AV;
		using namespace AV::PlanetGen;
		for (int P = 0; P < static_cast<int>(Presets::Id::Count); ++P)
		{
			const PlanetGenerator G = PlanetGen::Tests::MakePlanet(static_cast<Presets::Id>(P), Presets::HomePlanetSeed);
			for (int32_t Lod : {0, 2, 4})
			{
				const double Vs = PlanetGenerator::VoxelSize(Lod);
				const DVec3 D = DVec3{0.3, 0.5, 0.81}.Normalized();
				const double Ground = G.Archetype().Kind == WorldKind::GasGiant ? 7000.0 : G.QuerySurface(D, Lod).Height;
				const DVec3 Origin = D * (G.GetRadius() + Ground) - DVec3{16, 16, 16} * Vs;
				std::vector<VoxelSample> Out(33 * 33 * 33);
				const auto T0 = std::chrono::steady_clock::now();
				constexpr int Reps = 5;
				for (int R = 0; R < Reps; ++R)
				{
					G.SampleBlock(Origin, Vs, 33, Lod, Out.data());
				}
				const double Ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - T0).count() / Reps;
				std::printf("%-14s LOD %d  33^3 surface chunk  %6.2f ms  (%4.0f ns/sample)\n", G.Archetype().Name.c_str(), Lod, Ms, Ms * 1e6 / (33 * 33 * 33));
			}
		}
		BenchColumns();
		BenchRuins();
	}
} // namespace

int main(int Argc, char** Argv)
{
	if (Argc > 1 && std::strcmp(Argv[1], "--print-golden") == 0)
	{
		PrintGolden();
		return 0;
	}
	if (Argc > 1 && std::strcmp(Argv[1], "--bench") == 0)
	{
		Bench();
		return 0;
	}
	ConsoleReporter R;
	AV::PlanetGen::Tests::RunAll(R);
	std::vector<uint8_t> File;
	if (std::FILE* F = std::fopen(AV_HOME_MAP, "rb"))
	{
		uint8_t Buffer[65536];
		for (size_t N; (N = std::fread(Buffer, 1, sizeof(Buffer), F)) > 0;)
		{
			File.insert(File.end(), Buffer, Buffer + N);
		}
		std::fclose(F);
	}
	std::string Error = "cannot read " AV_HOME_MAP;
	const std::shared_ptr<const AV::PlanetGen::TerrainMap> Map = File.empty() ? nullptr : AV::PlanetGen::TerrainMap::Load(File.data(), File.size(), &Error);
	R.True(Map ? "Home map: opens" : ("Home map: " + Error).c_str(), Map != nullptr);
	if (Map)
	{
		AV::PlanetGen::Tests::HomeMap(R, Map);
	}
	std::printf("\n%d passed, %d failed\n", R.Passed, R.Failed);
	return R.Failed == 0 ? 0 : 1;
}
