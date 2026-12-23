// Copyright AetherVoxel. All rights reserved.
//
// Standalone runner for the AVFlight pure test cases (no Unreal). CI runs it on every push:
//
//   cmake -S Plugins/AVPlayer/Tests/FlightMathTests -B Build/FlightMathTests
//   cmake --build Build/FlightMathTests && ctest --test-dir Build/FlightMathTests --output-on-failure

#include "Pure/Tests/AVFlightTestCases.h"
#include "Pure/Tests/AVAircraftMeshTestCases.h"
#include "Pure/Tests/AVSaucerTestCases.h"
#include "Pure/Tests/AVSaucerHullMeshTestCases.h"
#include "Pure/Tests/AVSaucerDetailMeshTestCases.h"
#include "Pure/Tests/AVRocketTestCases.h"
#include "Pure/Tests/AVRocketMeshTestCases.h"
#include "Pure/Tests/AVRocketDetailMeshTestCases.h"
#include "Pure/Tests/AVWormholeFxTestCases.h"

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
	AV::Tests::Flight::RunAll(R);
	AV::Tests::AircraftMesh::RunAll(R);
	AV::Tests::Saucer::RunAll(R);
	AV::Tests::SaucerMesh::RunAll(R);
	AV::Tests::SaucerDetail::RunAll(R);
	AV::Tests::Rocket::RunAll(R);
	AV::Tests::RocketMesh::RunAll(R);
	AV::Tests::RocketDetail::RunAll(R);
	AV::Tests::WormholeFx::RunAll(R);
	std::printf("\n%d passed, %d failed\n", R.Passed, R.Failed);
	return R.Failed == 0 ? 0 : 1;
}
