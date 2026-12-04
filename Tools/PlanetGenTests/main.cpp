// Copyright AetherVoxel. All rights reserved.
//
// Standalone runner for the AVPlanetGen pure test cases (what CI runs, no Unreal needed):
//
//   cmake -S Tools/PlanetGenTests -B Build/PlanetGenTests -DCMAKE_BUILD_TYPE=Release
//   cmake --build Build/PlanetGenTests && ./Build/PlanetGenTests/av_planetgen_tests
//
// --print-golden prints the current golden hashes (only after an intentional generation change).
// --bench prints SampleBlock timings for a 33^3 surface chunk per preset.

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
	std::printf("\n%d passed, %d failed\n", R.Passed, R.Failed);
	return R.Failed == 0 ? 0 : 1;
}
