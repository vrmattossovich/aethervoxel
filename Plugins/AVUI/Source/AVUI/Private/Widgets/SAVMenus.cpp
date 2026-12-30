// Copyright AetherVoxel. All rights reserved.

#include "Widgets/SAVMenus.h"
#include "AVUISubsystem.h"
#include "AVUIModel.h"
#include "GameFramework/GameUserSettings.h"
#include "Engine/Engine.h"
#include "Styling/CoreStyle.h"
#include "Styling/SlateTypes.h"
#include "Widgets/Images/SImage.h"
#include "Widgets/Input/SButton.h"
#include "Widgets/Layout/SBackgroundBlur.h"
#include "Widgets/Layout/SBorder.h"
#include "Widgets/Layout/SBox.h"
#include "Widgets/Layout/SScrollBox.h"
#include "Widgets/Layout/SSpacer.h"
#include "Widgets/SBoxPanel.h"
#include "Widgets/SOverlay.h"
#include "Widgets/Text/STextBlock.h"

#define LOCTEXT_NAMESPACE "AVUI"

namespace
{
	const FLinearColor TextColour(0.93f, 0.94f, 0.96f, 1.0f);
	const FLinearColor TextDim(0.62f, 0.66f, 0.72f, 1.0f);
	const FLinearColor Accent(0.25f, 0.85f, 0.95f, 1.0f);

	FSlateBrush MakeColourBrush(const FLinearColor& C)
	{
		FSlateBrush B = *FCoreStyle::Get().GetBrush("WhiteBrush");
		B.TintColor = FSlateColor(C);
		return B;
	}

	/** A full-screen blurred, darkened backdrop with content in a column on the left. */
	TSharedRef<SWidget> Backdrop(TSharedRef<SWidget> Column)
	{
		return SNew(SOverlay)
			+ SOverlay::Slot()
			[
				SNew(SBackgroundBlur).BlurStrength(10.0f)
			]
			+ SOverlay::Slot()
			[
				SNew(SImage).ColorAndOpacity(FLinearColor(0.0f, 0.005f, 0.012f, 0.55f)).Image(FCoreStyle::Get().GetBrush("WhiteBrush"))
			]
			+ SOverlay::Slot().HAlign(HAlign_Left).VAlign(VAlign_Fill)
			[
				SNew(SBox).WidthOverride(820.0f).Padding(FMargin(96.0f, 96.0f, 48.0f, 72.0f))
				[
					Column
				]
			];
	}

	TSharedRef<SButton> MenuButton(const FText& Label, TFunction<void()> OnClick, TSharedPtr<SWidget>* OutFirst = nullptr)
	{
		TSharedRef<SButton> B = SNew(SButton)
			.ButtonStyle(&AVMenuStyle::MenuButton())
			.ContentPadding(FMargin(18.0f, 10.0f))
			.OnClicked_Lambda([OnClick]() { OnClick(); return FReply::Handled(); })
			[
				SNew(STextBlock).Text(Label).Font(AVMenuStyle::Font("Regular", 24.0f)).ColorAndOpacity(TextColour)
			];
		if (OutFirst && !OutFirst->IsValid())
		{
			*OutFirst = B;
		}
		return B;
	}
}

const FButtonStyle& AVMenuStyle::MenuButton()
{
	static FButtonStyle Style = []()
	{
		FButtonStyle S;
		S.SetNormal(MakeColourBrush(FLinearColor(1.0f, 1.0f, 1.0f, 0.0f)));
		S.SetHovered(MakeColourBrush(FLinearColor(1.0f, 1.0f, 1.0f, 0.10f)));
		S.SetPressed(MakeColourBrush(FLinearColor(0.25f, 0.85f, 0.95f, 0.22f)));
		S.SetDisabled(MakeColourBrush(FLinearColor(1.0f, 1.0f, 1.0f, 0.0f)));
		S.SetNormalPadding(FMargin(0.0f));
		S.SetPressedPadding(FMargin(0.0f));
		return S;
	}();
	return Style;
}

const FButtonStyle& AVMenuStyle::ArrowButton()
{
	static FButtonStyle Style = []()
	{
		FButtonStyle S = MenuButton();
		S.SetNormal(MakeColourBrush(FLinearColor(1.0f, 1.0f, 1.0f, 0.05f)));
		return S;
	}();
	return Style;
}

FSlateFontInfo AVMenuStyle::Font(const char* Typeface, float Size)
{
	return FCoreStyle::GetDefaultFontStyle(Typeface, Size);
}

// --- Pause ------------------------------------------------------------------------------------------

void SAVPauseMenu::Construct(const FArguments& InArgs)
{
	Owner = InArgs._Owner;
	TWeakObjectPtr<UAVUISubsystem> Weak = Owner;
	FSlateFontInfo Title = AVMenuStyle::Font("Light", 46.0f);
	Title.LetterSpacing = 420;

	TSharedRef<SVerticalBox> Column = SNew(SVerticalBox)
		+ SVerticalBox::Slot().AutoHeight()
		[
			SNew(STextBlock).Text(LOCTEXT("Title", "AETHERVOXEL")).Font(Title).ColorAndOpacity(TextColour)
		]
		+ SVerticalBox::Slot().AutoHeight().Padding(0.0f, 6.0f, 0.0f, 0.0f)
		[
			SNew(STextBlock).Text(InArgs._Subtitle).Font(AVMenuStyle::Font("Regular", 18.0f)).ColorAndOpacity(TextDim)
		]
		+ SVerticalBox::Slot().AutoHeight().Padding(0.0f, 18.0f, 0.0f, 36.0f)
		[
			SNew(SBox).WidthOverride(64.0f).HeightOverride(2.0f).HAlign(HAlign_Left)
			[
				SNew(SImage).ColorAndOpacity(Accent).Image(FCoreStyle::Get().GetBrush("WhiteBrush"))
			]
		]
		+ SVerticalBox::Slot().AutoHeight()
		[
			MenuButton(LOCTEXT("Resume", "Resume"), [Weak]() { if (Weak.IsValid()) { Weak->ClosePauseMenu(); } }, &FirstButton)
		]
		+ SVerticalBox::Slot().AutoHeight()
		[
			MenuButton(LOCTEXT("Settings", "Settings"), [Weak]() { if (Weak.IsValid()) { Weak->ShowSettings(true); } })
		]
		+ SVerticalBox::Slot().AutoHeight()
		[
			MenuButton(LOCTEXT("Quit", "Quit to desktop"), [Weak]() { if (Weak.IsValid()) { Weak->QuitGame(); } })
		]
		+ SVerticalBox::Slot().FillHeight(1.0f)
		[
			SNew(SSpacer)
		]
		+ SVerticalBox::Slot().AutoHeight()
		[
			SNew(STextBlock)
			.Text(LOCTEXT("PauseHint", "Esc  resume      Tab  radio wheel      R  radio power      F  hold to leave a seat"))
			.Font(AVMenuStyle::Font("Regular", 13.0f)).ColorAndOpacity(TextDim)
		];
	ChildSlot[Backdrop(Column)];
}

// --- Settings ---------------------------------------------------------------------------------------

namespace
{
	struct FRow
	{
		FText Label;
		TFunction<FText()> Value;
		TFunction<void(int32)> Step;
	};

	UGameUserSettings* GUS() { return GEngine ? GEngine->GetGameUserSettings() : nullptr; }

	/** Applies an engine setting change; resolution and window mode only outside the editor (PIE shares the editor window). */
	void ApplyEngine(bool bResolution)
	{
		if (UGameUserSettings* S = GUS())
		{
			if (bResolution && !GIsEditor)
			{
				S->ApplyResolutionSettings(false);
			}
			S->ApplyNonResolutionSettings();
			S->SaveSettings();
		}
	}

	FText Percent(double V) { return FText::FromString(FString::Printf(TEXT("%d%%"), FMath::RoundToInt(V * 100.0))); }
	FText OnOff(bool B) { return B ? LOCTEXT("On", "On") : LOCTEXT("Off", "Off"); }

	TSharedRef<SWidget> RowWidget(const FRow& R, TSharedPtr<SWidget>* OutFirst)
	{
		const TFunction<void(int32)> Step = R.Step;
		const TFunction<FText()> Value = R.Value;
		TSharedRef<SButton> Left = SNew(SButton).ButtonStyle(&AVMenuStyle::ArrowButton()).ContentPadding(FMargin(14.0f, 4.0f))
			.OnClicked_Lambda([Step]() { Step(-1); return FReply::Handled(); })
			[SNew(STextBlock).Text(FText::FromString(TEXT("‹"))).Font(AVMenuStyle::Font("Regular", 22.0f)).ColorAndOpacity(TextColour)];
		TSharedRef<SButton> Right = SNew(SButton).ButtonStyle(&AVMenuStyle::ArrowButton()).ContentPadding(FMargin(14.0f, 4.0f))
			.OnClicked_Lambda([Step]() { Step(1); return FReply::Handled(); })
			[SNew(STextBlock).Text(FText::FromString(TEXT("›"))).Font(AVMenuStyle::Font("Regular", 22.0f)).ColorAndOpacity(TextColour)];
		if (OutFirst && !OutFirst->IsValid())
		{
			*OutFirst = Right;
		}
		return SNew(SHorizontalBox)
			+ SHorizontalBox::Slot().FillWidth(1.0f).VAlign(VAlign_Center).Padding(0.0f, 7.0f)
			[
				SNew(STextBlock).Text(R.Label).Font(AVMenuStyle::Font("Regular", 19.0f)).ColorAndOpacity(TextColour)
			]
			+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center)[Left]
			+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center)
			[
				SNew(SBox).WidthOverride(230.0f).HAlign(HAlign_Center)
				[
					SNew(STextBlock).Text_Lambda([Value]() { return Value(); }).Font(AVMenuStyle::Font("Bold", 18.0f)).ColorAndOpacity(Accent)
				]
			]
			+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center)[Right];
	}
}

void SAVSettingsMenu::Construct(const FArguments& InArgs)
{
	Owner = InArgs._Owner;
	TWeakObjectPtr<UAVUISubsystem> Weak = Owner;
	FSlateFontInfo Title = AVMenuStyle::Font("Light", 40.0f);
	Title.LetterSpacing = 300;

	auto TabButton = [this](const FText& Label, ETab T)
	{
		return SNew(SButton).ButtonStyle(&AVMenuStyle::MenuButton()).ContentPadding(FMargin(14.0f, 6.0f))
			.OnClicked_Lambda([this, T]() { SelectTab(T); return FReply::Handled(); })
			[
				SNew(STextBlock).Text(Label).Font(AVMenuStyle::Font("Bold", 18.0f))
				.ColorAndOpacity_Lambda([this, T]() { return FSlateColor(Tab == T ? Accent : TextDim); })
			];
	};

	TSharedRef<SVerticalBox> Column = SNew(SVerticalBox)
		+ SVerticalBox::Slot().AutoHeight()
		[
			SNew(STextBlock).Text(LOCTEXT("SettingsTitle", "SETTINGS")).Font(Title).ColorAndOpacity(TextColour)
		]
		+ SVerticalBox::Slot().AutoHeight().Padding(0.0f, 18.0f, 0.0f, 18.0f)
		[
			SNew(SHorizontalBox)
			+ SHorizontalBox::Slot().AutoWidth()[TabButton(LOCTEXT("TabDisplay", "DISPLAY"), ETab::Display)]
			+ SHorizontalBox::Slot().AutoWidth()[TabButton(LOCTEXT("TabAudio", "AUDIO"), ETab::Audio)]
			+ SHorizontalBox::Slot().AutoWidth()[TabButton(LOCTEXT("TabInterface", "INTERFACE"), ETab::Interface)]
		]
		+ SVerticalBox::Slot().FillHeight(1.0f)
		[
			SNew(SScrollBox) + SScrollBox::Slot()[SAssignNew(Rows, SVerticalBox)]
		]
		+ SVerticalBox::Slot().AutoHeight().Padding(0.0f, 24.0f, 0.0f, 0.0f)
		[
			SNew(SHorizontalBox)
			+ SHorizontalBox::Slot().AutoWidth()
			[
				MenuButton(LOCTEXT("Back", "Back"), [Weak]() { if (Weak.IsValid()) { Weak->ShowSettings(false); } })
			]
			+ SHorizontalBox::Slot().AutoWidth().Padding(24.0f, 0.0f, 0.0f, 0.0f)
			[
				MenuButton(LOCTEXT("Defaults", "Reset interface and audio"), [Weak]()
				{
					if (Weak.IsValid()) { Weak->EditSettings([](AV::UI::Settings& S) { S = AV::UI::Settings(); }); }
				})
			]
		];
	ChildSlot[Backdrop(Column)];
	BuildRows();
}

void SAVSettingsMenu::SelectTab(ETab InTab)
{
	Tab = InTab;
	BuildRows();
}

void SAVSettingsMenu::BuildRows()
{
	TWeakObjectPtr<UAVUISubsystem> Weak = Owner;
	auto Edit = [Weak](TFunction<void(AV::UI::Settings&)> F)
	{
		if (UAVUISubsystem* S = Weak.Get())
		{
			S->EditSettings([&F](AV::UI::Settings& X) { F(X); });
		}
	};
	auto Get = [Weak]() -> AV::UI::Settings
	{
		const UAVUISubsystem* S = Weak.Get();
		return S ? S->GetModel()->Settings : AV::UI::Settings();
	};

	TArray<FRow> List;
	if (Tab == ETab::Display)
	{
		List.Add({LOCTEXT("WindowMode", "Window mode"),
			[]() {
				const UGameUserSettings* S = GUS();
				switch (S ? S->GetFullscreenMode() : EWindowMode::Windowed)
				{
				case EWindowMode::Fullscreen: return LOCTEXT("Fullscreen", "Fullscreen");
				case EWindowMode::WindowedFullscreen: return LOCTEXT("Borderless", "Borderless");
				default: return LOCTEXT("Windowed", "Windowed");
				}
			},
			[](int32 D) {
				if (UGameUserSettings* S = GUS())
				{
					const int32 M = (static_cast<int32>(S->GetFullscreenMode()) + D + 3) % 3;
					S->SetFullscreenMode(static_cast<EWindowMode::Type>(M));
					ApplyEngine(true);
				}
			}});
		List.Add({LOCTEXT("Quality", "Graphics quality"),
			[]() {
				const int32 L = GUS() ? GUS()->GetOverallScalabilityLevel() : -1;
				static const FText Names[] = {LOCTEXT("Low", "Low"), LOCTEXT("Medium", "Medium"), LOCTEXT("High", "High"), LOCTEXT("Epic", "Epic"), LOCTEXT("Cinematic", "Cinematic")};
				return L >= 0 && L < 5 ? Names[L] : LOCTEXT("Custom", "Custom");
			},
			[](int32 D) {
				if (UGameUserSettings* S = GUS())
				{
					const int32 L = S->GetOverallScalabilityLevel();
					S->SetOverallScalabilityLevel(FMath::Clamp((L < 0 ? 3 : L) + D, 0, 4));
					ApplyEngine(false);
				}
			}});
		List.Add({LOCTEXT("Preset", "Preset"),
			[Weak]() { return Weak.IsValid() && Weak->IsGameplayPreset() ? LOCTEXT("PresetGameplay", "Gameplay (60 fps)") : LOCTEXT("PresetCinematic", "Cinematic (best look)"); },
			[Weak](int32) { if (Weak.IsValid()) { Weak->SetGameplayPreset(!Weak->IsGameplayPreset()); } }});
		List.Add({LOCTEXT("ResScale", "Resolution scale"),
			[]() {
				// Show the real screen percentage; the normalized value is 0 at the engine's minimum, not 0 %.
				float Norm = 1.0f, Value = 100.0f, Min = 0.0f, Max = 100.0f;
				if (UGameUserSettings* S = GUS()) { S->GetResolutionScaleInformationEx(Norm, Value, Min, Max); }
				// 0 means the engine picks the screen percentage itself (TSR default).
				return Value <= 0.0f ? LOCTEXT("ResAuto", "Auto") : FText::FromString(FString::Printf(TEXT("%d%%"), FMath::RoundToInt(Value)));
			},
			[](int32 D) {
				if (UGameUserSettings* S = GUS())
				{
					float Norm = 1.0f, Value = 100.0f, Min = 0.0f, Max = 100.0f;
					S->GetResolutionScaleInformationEx(Norm, Value, Min, Max);
					const float From = Value <= 0.0f ? 100.0f : Value;
					S->SetResolutionScaleValueEx(FMath::Clamp(From + 5.0f * D, FMath::Max(Min, 50.0f), FMath::Max(Max, 100.0f)));
					ApplyEngine(false);
				}
			}});
		List.Add({LOCTEXT("VSync", "V-Sync"),
			[]() { return OnOff(GUS() && GUS()->IsVSyncEnabled()); },
			[](int32) { if (UGameUserSettings* S = GUS()) { S->SetVSyncEnabled(!S->IsVSyncEnabled()); ApplyEngine(false); } }});
		List.Add({LOCTEXT("FrameLimit", "Frame rate limit"),
			[]() {
				const float L = GUS() ? GUS()->GetFrameRateLimit() : 0.0f;
				return L <= 0.0f ? LOCTEXT("Unlimited", "Unlimited") : FText::FromString(FString::Printf(TEXT("%d fps"), FMath::RoundToInt(L)));
			},
			[](int32 D) {
				if (UGameUserSettings* S = GUS())
				{
					S->SetFrameRateLimit(static_cast<float>(AV::UI::CycleChoice(S->GetFrameRateLimit(), {0.0, 30.0, 60.0, 90.0, 120.0, 144.0, 165.0, 240.0}, D)));
					ApplyEngine(false);
				}
			}});
		List.Add({LOCTEXT("Fov", "Field of view"),
			[Get]() { const double F = Get().FieldOfView; return F <= 0.0 ? LOCTEXT("CameraDefault", "Camera default") : FText::FromString(FString::Printf(TEXT("%d°"), FMath::RoundToInt(F))); },
			[Edit](int32 D) { Edit([D](AV::UI::Settings& S) { S.FieldOfView = S.FieldOfView <= 0.0 ? (D > 0 ? 60.0 : 120.0) : (S.FieldOfView + 5.0 * D > 120.0 || S.FieldOfView + 5.0 * D < 60.0 ? 0.0 : S.FieldOfView + 5.0 * D); }); }});
		List.Add({LOCTEXT("Brightness", "Cockpit display brightness"),
			[Get]() { return Percent(Get().DisplayBrightness); },
			[Edit](int32 D) { Edit([D](AV::UI::Settings& S) { S.DisplayBrightness = AV::UI::StepValue(S.DisplayBrightness, 0.25, D, 0.25, 3.0); }); }});
	}
	else if (Tab == ETab::Audio)
	{
		List.Add({LOCTEXT("Master", "Master volume"),
			[Get]() { return Percent(Get().MasterVolume); },
			[Edit](int32 D) { Edit([D](AV::UI::Settings& S) { S.MasterVolume = AV::UI::StepValue(S.MasterVolume, 0.05, D, 0.0, 1.0); }); }});
		List.Add({LOCTEXT("RadioVol", "Radio volume"),
			[Get]() { return Percent(Get().RadioVolume); },
			[Edit](int32 D) { Edit([D](AV::UI::Settings& S) { S.RadioVolume = AV::UI::StepValue(S.RadioVolume, 0.05, D, 0.0, 1.0); }); }});
		List.Add({LOCTEXT("RadioPower", "432 Hz radio"),
			[Weak]() { const UAVUISubsystem* S = Weak.Get(); return S && S->GetModel()->bHasRadio ? OnOff(S->GetModel()->Radio.bPower) : LOCTEXT("NoRadio", "Not available"); },
			[Weak](int32) { if (UAVUISubsystem* S = Weak.Get()) { S->RadioTogglePower(); } }});
		List.Add({LOCTEXT("RadioChannel", "Radio channel"),
			[Weak]() { const UAVUISubsystem* S = Weak.Get(); return S && S->GetModel()->bHasRadio ? FText::FromString(S->GetModel()->Radio.ChannelName) : LOCTEXT("NoRadio2", "Not available"); },
			[Weak](int32 D) { if (UAVUISubsystem* S = Weak.Get()) { S->RadioStep(D); } }});
	}
	else
	{
		List.Add({LOCTEXT("Units", "Units"),
			[Get]() { return FText::FromString(UTF8_TO_TCHAR(AV::UI::UnitsName(Get().UnitSystem))); },
			[Edit](int32 D) { Edit([D](AV::UI::Settings& S) { S.UnitSystem = static_cast<AV::UI::Units>((static_cast<int>(S.UnitSystem) + D + AV::UI::NumUnitSystems) % AV::UI::NumUnitSystems); }); }});
		List.Add({LOCTEXT("Hud", "HUD"),
			[Get]() { return OnOff(Get().bHud); },
			[Edit](int32) { Edit([](AV::UI::Settings& S) { S.bHud = !S.bHud; }); }});
		List.Add({LOCTEXT("HudScale", "HUD scale"),
			[Get]() { return Percent(Get().HudScale); },
			[Edit](int32 D) { Edit([D](AV::UI::Settings& S) { S.HudScale = AV::UI::StepValue(S.HudScale, 0.05, D, 0.75, 1.5); }); }});
		List.Add({LOCTEXT("Compass", "Compass"),
			[Get]() { return OnOff(Get().bCompass); },
			[Edit](int32) { Edit([](AV::UI::Settings& S) { S.bCompass = !S.bCompass; }); }});
		List.Add({LOCTEXT("Toast", "Radio notifications"),
			[Get]() { return OnOff(Get().bRadioToast); },
			[Edit](int32) { Edit([](AV::UI::Settings& S) { S.bRadioToast = !S.bRadioToast; }); }});
		List.Add({LOCTEXT("FlightHud", "Flight HUD in cockpit view"),
			[Get]() { return OnOff(Get().bFlightHudInCockpit); },
			[Edit](int32) { Edit([](AV::UI::Settings& S) { S.bFlightHudInCockpit = !S.bFlightHudInCockpit; }); }});
		List.Add({LOCTEXT("WheelHold", "Radio wheel opens after"),
			[Get]() { return FText::FromString(FString::Printf(TEXT("%.2f s"), Get().WheelHoldSeconds)); },
			[Edit](int32 D) { Edit([D](AV::UI::Settings& S) { S.WheelHoldSeconds = AV::UI::StepValue(S.WheelHoldSeconds, 0.05, D, 0.0, 0.5); }); }});
	}

	Rows->ClearChildren();
	FirstButton.Reset();
	for (const FRow& R : List)
	{
		Rows->AddSlot().AutoHeight()[RowWidget(R, &FirstButton)];
	}
}

#undef LOCTEXT_NAMESPACE
