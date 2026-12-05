// Copyright AetherVoxel. All rights reserved.
//
// Standalone runner for the AVVoxel pure test cases (WS1). No Unreal required: this is what CI runs
// on every push, and what you can run locally in seconds:
//
//   cmake -S Plugins/AVVoxel/Tests -B Build/VoxelTests -DCMAKE_BUILD_TYPE=Release && cmake --build Build/VoxelTests
//   ./Build/VoxelTests/av_voxel_tests

#include "Pure/Tests/AVVoxelTestCases.h"

#include <cstdio>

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
			std::printf("%s  %-70s err=%.3e tol=%.1e\n", bOk ? "PASS" : "FAIL", Name, Error, Tolerance);
		}

		void True(const char* Name, bool bCondition) override
		{
			Record(bCondition);
			std::printf("%s  %s\n", bCondition ? "PASS" : "FAIL", Name);
		}

		void Record(bool bOk) { bOk ? ++Passed : ++Failed; }
	};
}

int main()
{
	ConsoleReporter R;
	AV::Voxel::Tests::RunAll(R);
	std::printf("\n%d passed, %d failed\n", R.Passed, R.Failed);
	return R.Failed == 0 ? 0 : 1;
}
