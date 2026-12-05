// Copyright AetherVoxel. All rights reserved.
//
// Editor/automation harness for AVPlayer.
//   AetherVoxel.Player.Math     the shared pure cases (same as Tests/PlayerMathTests in CI)
//   AetherVoxel.Player.Tuning   default tuning is self-consistent
//   AetherVoxel.Player.Basis    the pure basis agrees with FQuat/FVector after conversion
// Run: UnrealEditor-Cmd AetherVoxel.uproject -ExecCmds="Automation RunTests AetherVoxel.Player;Quit" -unattended -nullrhi

#include "Misc/AutomationTest.h"
#include "Pure/Tests/AVPlayerTestCases.h"
#include "AVPlayerTuning.h"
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

#define AV_PLAYER_TEST_FLAGS (EAutomationTestFlags::EditorContext | EAutomationTestFlags::ClientContext | EAutomationTestFlags::ProductFilter)

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FAVPlayerMathTest, "AetherVoxel.Player.Math", AV_PLAYER_TEST_FLAGS)

bool FAVPlayerMathTest::RunTest(const FString& Parameters)
{
	FAutomationReporter Reporter(*this);
	AV::Tests::Player::RunAll(Reporter);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FAVPlayerTuningTest, "AetherVoxel.Player.Tuning", AV_PLAYER_TEST_FLAGS)

bool FAVPlayerTuningTest::RunTest(const FString& Parameters)
{
	const UAVPlayerTuning* T = GetDefault<UAVPlayerTuning>();
	TestTrue(TEXT("Run faster than walk"), T->RunSpeed > T->WalkSpeed);
	TestTrue(TEXT("Zero-g hysteresis band is ordered"), T->ZeroGExitThreshold > T->ZeroGEnterThreshold);
	TestTrue(TEXT("Pitch limits are ordered and below 90"), T->MinPitch < T->MaxPitch && T->MaxPitch < 90.0f && T->MinPitch > -90.0f);
	TestTrue(TEXT("Acceleration curve has keys"), T->AccelerationBySpeed.GetRichCurveConst()->GetNumKeys() > 0);
	TestTrue(TEXT("Acceleration curve pushes off harder than it tops out"),
		UAVPlayerTuning::EvalCurve(T->AccelerationBySpeed, 0.0f, 1.0f) > UAVPlayerTuning::EvalCurve(T->AccelerationBySpeed, 1.0f, 1.0f));
	TestEqual(TEXT("EvalCurve falls back on empty curves"), UAVPlayerTuning::EvalCurve(FRuntimeFloatCurve(), 0.5f, 0.25f), 0.25f);

	// A 1 g jump at the default launch speed clears roughly a metre: v^2 / 2g.
	const double ApexM = FMath::Square(T->JumpVelocity * 0.01) / (2.0 * 9.81);
	TestTrue(TEXT("Default jump apex 0.8..1.5 m at 1 g"), ApexM > 0.8 && ApexM < 1.5);

	const AV::Player::SuitParams P = T->MakeSuitParams();
	TestEqual(TEXT("Suit pressure threshold converted to Pa"), P.MinBreathablePressurePa, static_cast<double>(T->MinBreathablePressureKPa) * 1000.0, 1e-6);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FAVPlayerBasisTest, "AetherVoxel.Player.Basis", AV_PLAYER_TEST_FLAGS)

bool FAVPlayerBasisTest::RunTest(const FString& Parameters)
{
	// Same basis expressed through FQuat must give the same axes as the pure layer.
	AV::Player::GravityBasis B;
	B.AddYaw(0.4);
	B.Transport(AV::DVec3{0.3, -0.5, 0.81}.Normalized());
	const FQuat Q = AV::ToFQuat(B.Orientation);
	TestTrue(TEXT("Forward matches FQuat::GetForwardVector"), Q.GetForwardVector().Equals(AV::ToFVector(B.Forward()), 1e-9));
	TestTrue(TEXT("Right matches FQuat::GetRightVector"), Q.GetRightVector().Equals(AV::ToFVector(B.Right()), 1e-9));
	TestTrue(TEXT("Up matches FQuat::GetUpVector"), Q.GetUpVector().Equals(AV::ToFVector(B.Up()), 1e-9));

	// Unreal's pitch convention: a +30 degree view pitch looks up.
	const FQuat View = AV::ToFQuat(AV::Player::GravityBasis{}.ViewOrientation(FMath::DegreesToRadians(30.0)));
	TestEqual(TEXT("View pitch matches FRotator pitch"), View.Rotator().Pitch, 30.0, 1e-6);
	return true;
}

#undef AV_PLAYER_TEST_FLAGS

#endif // WITH_DEV_AUTOMATION_TESTS
