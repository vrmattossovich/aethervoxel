// Copyright AetherVoxel. All rights reserved.
//
// Editor/automation harness for the WS1 pure test cases (Pure/Tests/AVVoxelTestCases.h).
// Run: UnrealEditor-Cmd AetherVoxel.uproject -ExecCmds="Automation RunTests AetherVoxel.Voxel;Quit" -unattended -nullrhi

#include "Misc/AutomationTest.h"
#include "Pure/Tests/AVVoxelTestCases.h"

#if WITH_DEV_AUTOMATION_TESTS

namespace AVVoxelTests
{
	struct FAutomationReporter final : AV::Tests::Reporter
	{
		explicit FAutomationReporter(FAutomationTestBase& InTest) : Test(InTest) {}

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

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FAVVoxelCoreTest, "AetherVoxel.Voxel.Core",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::ClientContext | EAutomationTestFlags::ProductFilter)

bool FAVVoxelCoreTest::RunTest(const FString& Parameters)
{
	AVVoxelTests::FAutomationReporter Reporter(*this);
	AV::Voxel::Tests::RunAll(Reporter);
	return true;
}

#endif // WITH_DEV_AUTOMATION_TESTS
