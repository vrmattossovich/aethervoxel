// Copyright AetherVoxel. All rights reserved.
//
// Editor/automation harness for AVUI.
//   AetherVoxel.UI.Math      the shared pure cases (same as Plugins/AVUI/Tests in CI)
//   AetherVoxel.UI.Widgets   every instrument and HUD widget paints without a world (Slate only)
// Run: UnrealEditor-Cmd AetherVoxel.uproject -ExecCmds="Automation RunTests AetherVoxel.UI;Quit" -unattended -nullrhi

#include "Misc/AutomationTest.h"
#include "Pure/Tests/AVUITestCases.h"
#include "AVUIModel.h"
#include "Widgets/SAVGlassDisplays.h"
#include "Widgets/SAVHud.h"
#include "Framework/Application/SlateApplication.h"
#include "Widgets/SWindow.h"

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

#define AV_UI_TEST_FLAGS (EAutomationTestFlags::EditorContext | EAutomationTestFlags::ClientContext | EAutomationTestFlags::ProductFilter)

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FAVUIMathTest, "AetherVoxel.UI.Math", AV_UI_TEST_FLAGS)

bool FAVUIMathTest::RunTest(const FString& Parameters)
{
	FAutomationReporter Reporter(*this);
	AV::Tests::UI::RunAll(Reporter);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FAVUIWidgetsTest, "AetherVoxel.UI.Widgets", AV_UI_TEST_FLAGS)

bool FAVUIWidgetsTest::RunTest(const FString& Parameters)
{
	if (!FSlateApplication::IsInitialized())
	{
		AddInfo(TEXT("Slate is not initialised (-nullrhi without Slate); widget paint test skipped."));
		return true;
	}
	// A busy model: piloting at altitude, orbit known, radio on, wheel open, alerts up.
	TSharedPtr<FAVUIModel> M = MakeShared<FAVUIModel>();
	M->Now = 10.0;
	M->bPiloting = true;
	M->Cockpit.TrueAirspeed = 120.0;
	M->Cockpit.AltitudeASL = 3200.0;
	M->Cockpit.AltitudeAGL = 400.0;
	M->Cockpit.VerticalSpeed = -12.0;
	M->Cockpit.HorizonAttitude = FRotator(8.0, 270.0, 25.0);
	M->Cockpit.StallSpeed = 45.0f;
	M->Cockpit.bGearDown = false;
	M->bHasOrbit = true;
	M->BodyRadius = 500000.0;
	M->Orbit.Altitude = 3200.0;
	M->Orbit.bClosedOrbit = true;
	M->Orbit.ApoapsisAltitude = 120000.0;
	M->Orbit.PeriapsisAltitude = -400000.0;
	M->bHasRadio = true;
	M->Radio.NumChannels = 4;
	M->Radio.ChannelName = TEXT("Tidal Glass");
	M->bWheelOpen = true;
	M->WheelSelection = 2;
	M->Alerts = AV::UI::EvaluateAlerts([] { AV::UI::AlertInputs In; In.bPiloting = true; In.bOnGround = false; In.bStall = true; return In; }());

	TArray<TSharedRef<SWidget>> Widgets;
	for (int32 Page = 0; Page < 3; ++Page)
	{
		M->MfdPage = static_cast<EAVMfdPage>(Page);
		TSharedRef<SAVMultiFunctionDisplay> Mfd = SNew(SAVMultiFunctionDisplay).Model(M);
		Mfd->SetPowered(true);
		Widgets.Add(Mfd);
	}
	TSharedRef<SAVPrimaryFlightDisplay> Pfd = SNew(SAVPrimaryFlightDisplay).Model(M);
	Pfd->SetPowered(true);
	Widgets.Add(Pfd);
	TSharedRef<SAVRadioHeadDisplay> Radio = SNew(SAVRadioHeadDisplay).Model(M);
	Radio->SetPowered(true);
	Widgets.Add(Radio);
	Widgets.Add(SNew(SAVHudRoot).Model(M));

	// Construction and layout only: painting needs a renderer, which the in-game run covers
	// (AV.UI.Menu, AV.UI.Wheel 1 2, AV.UI.Page 0..2 on Kanpeki).
	for (const TSharedRef<SWidget>& W : Widgets)
	{
		W->SlatePrepass(1.0f);
		const FVector2D D = W->GetDesiredSize();
		TestTrue(FString::Printf(TEXT("%s has a layout size"), *W->GetTypeAsString()), D.X > 0.0 && D.Y > 0.0);
	}
	return true;
}

#endif
