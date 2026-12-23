// Copyright AetherVoxel. All rights reserved.
//
// Editor/automation harness for AVFlight.
//   AetherVoxel.Flight.Math   the shared pure cases (same as Tests/FlightMathTests in CI)
//   AetherVoxel.Flight.Spec   the default data asset round-trips to the built-in pure spec
//   AetherVoxel.Flight.Axes   pure body axes agree with FQuat after conversion (X fwd, Y right, Z up)
//   AetherVoxel.Flight.Saucer the gas-giant saucer's pure cases: flight, hull limits, layers, hull mesh
// Run: UnrealEditor-Cmd AetherVoxel.uproject -ExecCmds="Automation RunTests AetherVoxel.Flight;Quit" -unattended -nullrhi

#include "Misc/AutomationTest.h"
#include "Pure/Tests/AVFlightTestCases.h"
#include "Pure/Tests/AVAircraftMeshTestCases.h"
#include "Pure/Tests/AVSaucerTestCases.h"
#include "Pure/Tests/AVSaucerHullMeshTestCases.h"
#include "Pure/Tests/AVSaucerDetailMeshTestCases.h"
#include "Pure/Tests/AVRocketTestCases.h"
#include "Pure/Tests/AVRocketMeshTestCases.h"
#include "Pure/Tests/AVRocketDetailMeshTestCases.h"
#include "Pure/Tests/AVWormholeFxTestCases.h"
#include "AVAircraftSpec.h"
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

#define AV_FLIGHT_TEST_FLAGS (EAutomationTestFlags::EditorContext | EAutomationTestFlags::ClientContext | EAutomationTestFlags::ProductFilter)

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FAVFlightMathTest, "AetherVoxel.Flight.Math", AV_FLIGHT_TEST_FLAGS)

bool FAVFlightMathTest::RunTest(const FString& Parameters)
{
	FAutomationReporter Reporter(*this);
	AV::Tests::Flight::RunAll(Reporter);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FAVFlightAircraftMeshTest, "AetherVoxel.Flight.AircraftMesh", AV_FLIGHT_TEST_FLAGS)

bool FAVFlightAircraftMeshTest::RunTest(const FString& Parameters)
{
	FAutomationReporter Reporter(*this);
	AV::Tests::AircraftMesh::RunAll(Reporter);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FAVFlightSaucerTest, "AetherVoxel.Flight.Saucer", AV_FLIGHT_TEST_FLAGS)

bool FAVFlightSaucerTest::RunTest(const FString& Parameters)
{
	FAutomationReporter Reporter(*this);
	AV::Tests::Saucer::RunAll(Reporter);
	AV::Tests::SaucerMesh::RunAll(Reporter);
	AV::Tests::SaucerDetail::RunAll(Reporter);
	AV::Tests::Rocket::RunAll(Reporter);
	AV::Tests::RocketMesh::RunAll(Reporter);
	AV::Tests::RocketDetail::RunAll(Reporter);
	AV::Tests::WormholeFx::RunAll(Reporter);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FAVFlightSpecTest, "AetherVoxel.Flight.Spec", AV_FLIGHT_TEST_FLAGS)

bool FAVFlightSpecTest::RunTest(const FString& Parameters)
{
	const UAVAircraftSpec* Asset = GetDefault<UAVAircraftSpec>();
	const AV::Flight::AircraftSpec A = Asset->ToPure();
	const AV::Flight::AircraftSpec B = AV::Flight::MakeLightSportSpec();
	TestEqual(TEXT("Contact count"), A.NumContacts, B.NumContacts);
	TestTrue(TEXT("Mass"), FMath::IsNearlyEqual(A.EmptyMass, B.EmptyMass));
	TestTrue(TEXT("Stall angle"), FMath::IsNearlyEqual(A.Aero.AlphaStall, B.Aero.AlphaStall, 1e-9));
	TestTrue(TEXT("Static thrust"), FMath::IsNearlyEqual(A.Engine.StaticThrust, B.Engine.StaticThrust));
	for (int32 I = 0; I < FMath::Min(A.NumContacts, B.NumContacts); ++I)
	{
		TestTrue(FString::Printf(TEXT("Contact %d attach"), I), (A.Contacts[I].Attach - B.Contacts[I].Attach).Length() < 1e-9);
		TestTrue(FString::Printf(TEXT("Contact %d stiffness"), I), FMath::IsNearlyEqual(A.Contacts[I].Stiffness, B.Contacts[I].Stiffness, 1e-6));
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FAVFlightAxesTest, "AetherVoxel.Flight.Axes", AV_FLIGHT_TEST_FLAGS)

bool FAVFlightAxesTest::RunTest(const FString& Parameters)
{
	const AV::DVec3 P{120000.0, -300000.0, 380000.0};
	const AV::DQuat Q = AV::Flight::LevelOrientation(P, {0.2, 0.9, -0.1});
	const FQuat F = AV::ToFQuat(Q);
	const AV::DVec3 Fwd = Q.Rotate({1, 0, 0}), Right = Q.Rotate({0, 1, 0}), Up = Q.Rotate({0, 0, 1});
	TestTrue(TEXT("Forward = FQuat X"), (AV::ToDVec(F.GetAxisX()) - Fwd).Length() < 1e-9);
	TestTrue(TEXT("Right = FQuat Y"), (AV::ToDVec(F.GetAxisY()) - Right).Length() < 1e-9);
	TestTrue(TEXT("Up = FQuat Z = away from the planet centre"), (AV::ToDVec(F.GetAxisZ()) - P.Normalized()).Length() < 1e-9 && (Up - P.Normalized()).Length() < 1e-9);
	return true;
}

#endif
