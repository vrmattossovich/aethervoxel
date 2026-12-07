// Copyright AetherVoxel. All rights reserved.
//
// Editor/automation harness for AVOrbital.
//   AetherVoxel.Orbital.Math   the shared pure cases (same as Tests/OrbitalMathTests in CI): Kepler,
//                              Lambert, rails, frame handoffs, patched conics, cruise, warp policy,
//                              entry heating and a full ground -> Moon -> home mission
// Run: UnrealEditor-Cmd AetherVoxel.uproject -ExecCmds="Automation RunTests AetherVoxel.Orbital;Quit" -unattended -nullrhi
// In-game end-to-end check: AV.Flight.Spawn, AV.Flight.Board, AV.Orbital.Soak (logs PASS/FAIL).

#include "Misc/AutomationTest.h"
#include "Pure/Tests/AVOrbitalTestCases.h"

#if WITH_DEV_AUTOMATION_TESTS

namespace
{
	struct FOrbitalAutomationReporter final : AV::Tests::Reporter
	{
		explicit FOrbitalAutomationReporter(FAutomationTestBase& InTest) : Test(InTest) {}

		virtual void Near(const char* Name, double Error, double Tolerance) override
		{
			Test.TestTrue(FString::Printf(TEXT("%hs (err %.3e, tol %.1e)"), Name, Error, Tolerance), Error <= Tolerance);
		}

		virtual void True(const char* Name, bool bCondition) override
		{
			Test.TestTrue(FString(ANSI_TO_TCHAR(Name)), bCondition);
		}

		FAutomationTestBase& Test;
	};
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FAVOrbitalMathTest, "AetherVoxel.Orbital.Math",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::ClientContext | EAutomationTestFlags::ProductFilter)

bool FAVOrbitalMathTest::RunTest(const FString& Parameters)
{
	FOrbitalAutomationReporter Reporter(*this);
	AV::Tests::Orbital::RunAll(Reporter);
	return true;
}

#endif // WITH_DEV_AUTOMATION_TESTS
