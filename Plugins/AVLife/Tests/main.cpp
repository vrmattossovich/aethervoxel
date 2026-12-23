// Copyright AetherVoxel. All rights reserved.
//
//   av_life_tests                    run the checks
//   av_life_tests --render <dir>     write animals.ppm and reef.ppm previews
//   av_life_tests --bench            cost of one simulation step at the animal limit

#include <algorithm>

#include "Pure/Tests/AVLifeTestCases.h"
#include "preview.h"

#include <chrono>
#include <cstdio>
#include <cstring>

int main(int Argc, char** Argv)
{
	if (Argc > 2 && std::strcmp(Argv[1], "--render") == 0)
	{
		Preview::RenderAll(Argv[2]);
		return 0;
	}
	if (Argc > 1 && std::strcmp(Argv[1], "--bench") == 0)
	{
		using namespace AV::Life;
		Sim M;
		M.Fauna = AV::LifeTests::TestFauna();
		for (FaunaEntry& F : M.Fauna)
		{
			F.GroupsPerHectare *= 4.0f;
		}
		M.Bed = AV::LifeTests::FlatSea(18.0f, 27.0f, 1.0f);
		const AV::DVec3 Up = AV::DVec3{0.3, 0.5, 0.2}.Normalized();
		const Anchor F = Anchor::At(Up, 500000.0);
		M.Populate({}, F, CellGrid(500000.0, 60.0), 42);
		const auto T0 = std::chrono::steady_clock::now();
		for (int I = 0; I < 600; ++I)
		{
			M.Step(1.0f / 60.0f, {});
		}
		const double Ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - T0).count() / 600.0;
		std::printf("%d animals in %zu groups: %.3f ms a step\n", M.NumAnimals(), M.Groups.size(), Ms);
		return 0;
	}
	AV::LifeTests::Reporter R;
	R.Log = [](const std::string& S) { std::printf("%s\n", S.c_str()); };
	AV::LifeTests::RunAll(R);
	std::printf("AVLife: %d passed, %d failed\n", R.Passed, R.Failed);
	return R.Failed == 0 ? 0 : 1;
}
