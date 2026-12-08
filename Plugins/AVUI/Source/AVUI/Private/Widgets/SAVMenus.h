// Copyright AetherVoxel. All rights reserved.
//
// Pause and settings screens. Plain Slate, built in code: a blurred, darkened view of the world
// behind a quiet typographic column, navigable with mouse, keyboard and gamepad. Every setting
// applies immediately (so the player sees the change) and is saved when the screen closes.

#pragma once

#include "CoreMinimal.h"
#include "Widgets/SCompoundWidget.h"

class UAVUISubsystem;
class SVerticalBox;
struct FButtonStyle;
struct FSlateFontInfo;

class SAVPauseMenu final : public SCompoundWidget
{
public:
	SLATE_BEGIN_ARGS(SAVPauseMenu) {}
		SLATE_ARGUMENT(TWeakObjectPtr<UAVUISubsystem>, Owner)
		SLATE_ARGUMENT(FText, Subtitle)
	SLATE_END_ARGS()

	void Construct(const FArguments& InArgs);
	TSharedPtr<SWidget> GetDefaultFocus() const { return FirstButton; }

private:
	TWeakObjectPtr<UAVUISubsystem> Owner;
	TSharedPtr<SWidget> FirstButton;
};

class SAVSettingsMenu final : public SCompoundWidget
{
public:
	SLATE_BEGIN_ARGS(SAVSettingsMenu) {}
		SLATE_ARGUMENT(TWeakObjectPtr<UAVUISubsystem>, Owner)
	SLATE_END_ARGS()

	void Construct(const FArguments& InArgs);
	TSharedPtr<SWidget> GetDefaultFocus() const { return FirstButton; }

	enum class ETab : uint8 { Display, Audio, Interface };

private:
	void BuildRows();
	void SelectTab(ETab Tab);

	TWeakObjectPtr<UAVUISubsystem> Owner;
	TSharedPtr<SVerticalBox> Rows;
	TSharedPtr<SWidget> FirstButton;
	ETab Tab = ETab::Display;
};

/** Shared look for both screens. */
namespace AVMenuStyle
{
	const FButtonStyle& MenuButton();
	const FButtonStyle& ArrowButton();
	FSlateFontInfo Font(const char* Typeface, float Size);
}
