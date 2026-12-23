// Copyright AetherVoxel. All rights reserved.
//
//   AetherVoxel.Life.Pure   models and behaviour, the same cases as Plugins/AVLife/Tests in CI
// Run: UnrealEditor-Cmd AetherVoxel.uproject -ExecCmds="Automation RunTests AetherVoxel.Life;Quit" -unattended -nullrhi

#include "Misc/AutomationTest.h"
#include "Pure/Tests/AVLifeTestCases.h"

#if WITH_DEV_AUTOMATION_TESTS

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FAVLifePureTest, "AetherVoxel.Life.Pure",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::ClientContext | EAutomationTestFlags::ProductFilter)

bool FAVLifePureTest::RunTest(const FString& Parameters)
{
	AV::LifeTests::Reporter Reporter;
	Reporter.Log = [this](const std::string& Line) { AddError(UTF8_TO_TCHAR(Line.c_str())); };
	AV::LifeTests::RunAll(Reporter);
	AddInfo(FString::Printf(TEXT("%d passed, %d failed"), Reporter.Passed, Reporter.Failed));
	return Reporter.Failed == 0;
}

#endif // WITH_DEV_AUTOMATION_TESTS
