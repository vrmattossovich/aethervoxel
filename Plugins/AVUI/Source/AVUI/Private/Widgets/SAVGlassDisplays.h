// Copyright AetherVoxel. All rights reserved.
//
// The three cockpit instruments, drawn in Slate on a fixed virtual canvas:
//   SAVPrimaryFlightDisplay  attitude sphere, speed and altitude tapes, VSI, heading tape, mode
//                            annunciators and crew alerts (1000 x 700)
//   SAVMultiFunctionDisplay  ORBIT (to-scale orbit plot), NAV (target, warp, cruise, autopilot)
//                            and SYS (engine, fuel, drive, gear, flaps, cabin) pages (1000 x 700)
//   SAVRadioHeadDisplay      the 432 Hz receiver: channel, tagline, signal, volume (1000 x 425)
// They read FAVUIModel only. Unpowered (cockpit empty) they show dark glass.

#pragma once

#include "CoreMinimal.h"
#include "Widgets/SLeafWidget.h"

#include <string>

struct FAVUIModel;
struct FAVUIPainter;

class SAVGlassDisplay : public SLeafWidget
{
public:
	SLATE_BEGIN_ARGS(SAVGlassDisplay) {}
		SLATE_ARGUMENT(TSharedPtr<const FAVUIModel>, Model)
	SLATE_END_ARGS()

	void Construct(const FArguments& InArgs);

	void SetPowered(bool bInPowered) { bPowered = bInPowered; }
	/** Real seconds the displays have been powered: drives the start-up self-test. */
	void SetPowerOnTime(double Seconds) { PoweredSince = Seconds; }
	bool IsPowered() const { return bPowered; }

	virtual FVector2D ComputeDesiredSize(float) const override { return GetVirtualSize(); }
	virtual int32 OnPaint(const FPaintArgs& Args, const FGeometry& AllottedGeometry, const FSlateRect& MyCullingRect,
		FSlateWindowElementList& OutDrawElements, int32 LayerId, const FWidgetStyle& InWidgetStyle, bool bParentEnabled) const override;

	virtual FVector2D GetVirtualSize() const { return FVector2D(1000.0, 700.0); }

protected:
	virtual void PaintContent(const FAVUIPainter& P, const FAVUIModel& M) const = 0;

	TSharedPtr<const FAVUIModel> Model;
	bool bPowered = false;
	double PoweredSince = 0.0;
};

class SAVPrimaryFlightDisplay final : public SAVGlassDisplay
{
protected:
	virtual void PaintContent(const FAVUIPainter& P, const FAVUIModel& M) const override;

private:
	void PaintAttitude(const FAVUIPainter& P, const FAVUIModel& M) const;
	void PaintSpeedTape(const FAVUIPainter& P, const FAVUIModel& M) const;
	void PaintAltitudeTape(const FAVUIPainter& P, const FAVUIModel& M) const;
	void PaintHeadingTape(const FAVUIPainter& P, const FAVUIModel& M) const;
	void PaintModes(const FAVUIPainter& P, const FAVUIModel& M) const;
};

class SAVMultiFunctionDisplay final : public SAVGlassDisplay
{
protected:
	virtual void PaintContent(const FAVUIPainter& P, const FAVUIModel& M) const override;

private:
	void PaintOrbit(const FAVUIPainter& P, const FAVUIModel& M) const;
	void PaintNav(const FAVUIPainter& P, const FAVUIModel& M) const;
	void PaintSystems(const FAVUIPainter& P, const FAVUIModel& M) const;
};

class SAVRadioHeadDisplay final : public SAVGlassDisplay
{
public:
	virtual FVector2D GetVirtualSize() const override { return FVector2D(1000.0, 425.0); }

protected:
	virtual void PaintContent(const FAVUIPainter& P, const FAVUIModel& M) const override;
};

/** Shared readout helpers (also used by the HUD flight strip). */
namespace AVUIDraw
{
	/** A labelled value row: grey label left, white value right-aligned at X + Width. */
	void Readout(const FAVUIPainter& P, const FVector2D& Pos, double Width, const FString& Label, const FString& Value,
		double Size, const FLinearColor& ValueColour);
	/** Horizontal bar gauge 0..1 with an outline. */
	void Bar(const FAVUIPainter& P, const FVector2D& Pos, const FVector2D& Size, double Fill01, const FLinearColor& Colour);
	/** Round dial with a needle, 0..1 over 240 degrees, optional amber/red start fractions. */
	void Dial(const FAVUIPainter& P, const FVector2D& Centre, double Radius, double Value01, const FString& Label, const FString& Value,
		double AmberFrom = 2.0, double RedFrom = 2.0);
	FString ToFString(const std::string& S);
}
