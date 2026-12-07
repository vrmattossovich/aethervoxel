// Copyright AetherVoxel. All rights reserved.
//
// Editor/automation harness for the shared AVAudio test cases (Pure/Tests/AVAudioTestCases.h).
// Run: UnrealEditor-Cmd AetherVoxel.uproject -ExecCmds="Automation RunTests AetherVoxel.Audio;Quit" -unattended -nullrhi

#include "Misc/AutomationTest.h"
#include "Pure/Tests/AVAudioTestCases.h"

#if WITH_DEV_AUTOMATION_TESTS

namespace AVAudioTestsPrivate
{
	struct FAutomationReporter final : AV::AudioTests::Reporter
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

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FAVAudioPureTest, "AetherVoxel.Audio.Pure",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::ClientContext | EAutomationTestFlags::ProductFilter)

bool FAVAudioPureTest::RunTest(const FString& Parameters)
{
	AVAudioTestsPrivate::FAutomationReporter Reporter(*this);
	AV::AudioTests::RunAll(Reporter);
	return true;
}

#endif
