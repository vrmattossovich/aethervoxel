// Copyright AetherVoxel. All rights reserved.
//
// Standalone runner for the AVCore pure test cases. No Unreal required: this is what CI runs
// on every push, and what you can run locally in seconds:
//
//   cmake -S Tools/CoreMathTests -B Build/CoreMathTests && cmake --build Build/CoreMathTests
//   ./Build/CoreMathTests/av_core_math_tests

#include "Pure/Tests/AVCockpitPartsTestCases.h"
#include "Pure/Tests/AVCoreTestCases.h"
#include "Pure/Tests/AVWaterTestCases.h"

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
	AV::Tests::RunAll(R);
	AV::Tests::Water::RunAll(R);
	AV::Tests::CockpitParts::RunAll(R);
	std::printf("\n%d passed, %d failed\n", R.Passed, R.Failed);
	return R.Failed == 0 ? 0 : 1;
}
