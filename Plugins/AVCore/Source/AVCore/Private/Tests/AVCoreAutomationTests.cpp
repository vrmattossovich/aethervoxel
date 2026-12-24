// Copyright AetherVoxel. All rights reserved.
//
// Editor/automation harness for the shared M0 test cases (Pure/Tests/AVCoreTestCases.h).
// Run: Session Frontend > Automation > "AetherVoxel.Core", or
//   UnrealEditor-Cmd AetherVoxel.uproject -ExecCmds="Automation RunTests AetherVoxel.Core;Quit" -unattended -nullrhi

#include "Misc/AutomationTest.h"
#include "Pure/Tests/AVCockpitPartsTestCases.h"
#include "Pure/Tests/AVCoreTestCases.h"
#include "Pure/Tests/AVWaterTestCases.h"
#include "AVCoreConversions.h"

#if WITH_DEV_AUTOMATION_TESTS

namespace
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

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FAVCoreMathTest, "AetherVoxel.Core.PrecisionAndHandoff",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::ClientContext | EAutomationTestFlags::ProductFilter)

bool FAVCoreMathTest::RunTest(const FString& Parameters)
{
	FAutomationReporter Reporter(*this);
	AV::Tests::RunAll(Reporter);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FAVCoreWaterTest, "AetherVoxel.Core.Water",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::ClientContext | EAutomationTestFlags::ProductFilter)

bool FAVCoreWaterTest::RunTest(const FString& Parameters)
{
	FAutomationReporter Reporter(*this);
	AV::Tests::Water::RunAll(Reporter);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FAVCoreCockpitPartsTest, "AetherVoxel.Core.CockpitParts",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::ClientContext | EAutomationTestFlags::ProductFilter)

bool FAVCoreCockpitPartsTest::RunTest(const FString& Parameters)
{
	FAutomationReporter Reporter(*this);
	AV::Tests::CockpitParts::RunAll(Reporter);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FAVCoreConversionTest, "AetherVoxel.Core.UnitConversions",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::ClientContext | EAutomationTestFlags::ProductFilter)

bool FAVCoreConversionTest::RunTest(const FString& Parameters)
{
	const FVector UU(123456789.0, -5.0, 0.25);
	const AV::DVec3 M = AV::ToMetres(UU);
	TestEqual(TEXT("cm -> m"), M.X, 1234567.89, 1e-9);
	TestTrue(TEXT("m -> cm round trip"), AV::ToUU(M).Equals(UU, 1e-6));

	const FQuat Q = FQuat(FVector(0.3, 0.4, 0.5).GetSafeNormal(), 1.1);
	const FVector V(10.0, -2.0, 7.0);
	const AV::DVec3 Rotated = AV::ToDQuat(Q).Rotate(AV::ToDVec(V));
	TestTrue(TEXT("DQuat rotation matches FQuat"), AV::ToFVector(Rotated).Equals(Q.RotateVector(V), 1e-9));
	return true;
}

#endif // WITH_DEV_AUTOMATION_TESTS
