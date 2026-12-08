// Copyright AetherVoxel. All rights reserved.
//
// The screen-space layer, hosted on the game viewport by UAVUISubsystem:
//   SAVHudCanvas   helmet readouts on foot (compass, suit, O2), flight strip in chase view,
//                  crew alerts, interaction prompt, radio toast
//   SAVRadioWheel  hold Tab / D-pad down: pick a channel (or power) with the mouse or stick
//   SAVHudRoot     overlay of both plus the menu slot (pause and settings)
// Laid out on a 1080-unit-high virtual canvas, scaled by the HUD scale setting.

#pragma once

#include "CoreMinimal.h"
#include "Widgets/SCompoundWidget.h"
#include "Widgets/SLeafWidget.h"

struct FAVUIModel;
struct FAVUIPainter;
class SBox;

class SAVHudCanvas final : public SLeafWidget
{
public:
	SLATE_BEGIN_ARGS(SAVHudCanvas) {}
		SLATE_ARGUMENT(TSharedPtr<const FAVUIModel>, Model)
	SLATE_END_ARGS()

	void Construct(const FArguments& InArgs) { Model = InArgs._Model; }
	virtual FVector2D ComputeDesiredSize(float) const override { return FVector2D(1920.0, 1080.0); }
	virtual int32 OnPaint(const FPaintArgs& Args, const FGeometry& AllottedGeometry, const FSlateRect& MyCullingRect,
		FSlateWindowElementList& OutDrawElements, int32 LayerId, const FWidgetStyle& InWidgetStyle, bool bParentEnabled) const override;

private:
	void PaintCompass(const FAVUIPainter& P, const FAVUIModel& M, const FVector2D& V) const;
	void PaintSuit(const FAVUIPainter& P, const FAVUIModel& M, const FVector2D& V) const;
	void PaintFlightStrip(const FAVUIPainter& P, const FAVUIModel& M, const FVector2D& V) const;
	void PaintAlerts(const FAVUIPainter& P, const FAVUIModel& M, const FVector2D& V) const;
	void PaintPrompt(const FAVUIPainter& P, const FAVUIModel& M, const FVector2D& V) const;
	void PaintRadioToast(const FAVUIPainter& P, const FAVUIModel& M, const FVector2D& V) const;

	TSharedPtr<const FAVUIModel> Model;
};

class SAVRadioWheel final : public SLeafWidget
{
public:
	SLATE_BEGIN_ARGS(SAVRadioWheel) {}
		SLATE_ARGUMENT(TSharedPtr<const FAVUIModel>, Model)
	SLATE_END_ARGS()

	void Construct(const FArguments& InArgs) { Model = InArgs._Model; }
	virtual FVector2D ComputeDesiredSize(float) const override { return FVector2D(1920.0, 1080.0); }
	virtual int32 OnPaint(const FPaintArgs& Args, const FGeometry& AllottedGeometry, const FSlateRect& MyCullingRect,
		FSlateWindowElementList& OutDrawElements, int32 LayerId, const FWidgetStyle& InWidgetStyle, bool bParentEnabled) const override;

	/** Pixels of mouse travel from the centre to the rim (pointer radius). */
	static constexpr double PointerRadius = 220.0;

private:
	TSharedPtr<const FAVUIModel> Model;
};

class SAVHudRoot final : public SCompoundWidget
{
public:
	SLATE_BEGIN_ARGS(SAVHudRoot) {}
		SLATE_ARGUMENT(TSharedPtr<const FAVUIModel>, Model)
	SLATE_END_ARGS()

	void Construct(const FArguments& InArgs);

	/** Put a menu (or nothing) on top of the HUD. */
	void SetMenu(TSharedPtr<SWidget> Menu);
	TSharedPtr<SWidget> GetMenu() const { return Menu; }

private:
	TSharedPtr<const FAVUIModel> Model;
	TSharedPtr<SBox> MenuSlot;
	TSharedPtr<SWidget> Menu;
};

/** Virtual HUD canvas for a widget of the given local size and HUD scale. */
FVector2D AVHudVirtualSize(const FVector2D& LocalSize, double HudScale);
