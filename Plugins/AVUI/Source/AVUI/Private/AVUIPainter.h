// Copyright AetherVoxel. All rights reserved.
//
// FAVUIPainter — the small drawing vocabulary every AVUI instrument is written in. Each widget
// lays itself out on a fixed virtual canvas (e.g. 1000 x 700 for the PFD) and the painter maps it
// uniformly into whatever the widget was given: a 1024 px render target in the cockpit, or the
// HUD at any resolution and DPI. Lines are anti-aliased, fills are vertex-coloured triangles (so
// the attitude sphere gets a real gradient), text is measured so it can be right-aligned on a
// tape. Nothing here knows about aircraft.

#pragma once

#include "CoreMinimal.h"
#include "Layout/Geometry.h"
#include "Rendering/DrawElements.h"
#include "Fonts/SlateFontInfo.h"

enum class EAVTextAlign : uint8
{
	Left,
	Center,
	Right,
};

enum class EAVFont : uint8
{
	Regular,
	Bold,
	Mono,
	Light,
};

struct FAVUIPainter
{
	FAVUIPainter(const FGeometry& InGeometry, FSlateWindowElementList& InOut, int32 InLayer, const FVector2D& VirtualSize);

	/** Virtual canvas -> widget local units. */
	FVector2f ToLocal(const FVector2D& V) const { return FVector2f(Origin + V * Scale); }
	float Px(double VirtualLength) const { return static_cast<float>(VirtualLength * Scale); }

	void Line(const FVector2D& A, const FVector2D& B, const FLinearColor& Colour, double Thickness = 2.0) const;
	void Polyline(const TArray<FVector2D>& Points, const FLinearColor& Colour, double Thickness = 2.0, bool bClosed = false) const;
	void Rect(const FVector2D& Pos, const FVector2D& Size, const FLinearColor& Colour) const;
	void RectOutline(const FVector2D& Pos, const FVector2D& Size, const FLinearColor& Colour, double Thickness = 2.0) const;
	/** Convex polygon, one colour per vertex (or one colour for all when Colours has one entry). */
	void Fill(const TArray<FVector2D>& Points, const TArray<FLinearColor>& Colours) const;
	void Circle(const FVector2D& Centre, double Radius, const FLinearColor& Colour, double Thickness = 2.0, int32 Segments = 48) const;
	void Disc(const FVector2D& Centre, double Radius, const FLinearColor& Colour, int32 Segments = 48) const;
	/** Arc from A0 to A1 degrees, 0 = up, clockwise (instrument convention). */
	void Arc(const FVector2D& Centre, double Radius, double A0Deg, double A1Deg, const FLinearColor& Colour, double Thickness = 2.0) const;
	/** Pie sector between radii, 0 = up, clockwise. */
	void Sector(const FVector2D& Centre, double R0, double R1, double A0Deg, double A1Deg, const FLinearColor& Colour) const;

	/** Text with its anchor at Pos (vertical centre of the line). Size is the virtual em height. */
	FVector2D Text(const FString& Text, const FVector2D& Pos, double Size, const FLinearColor& Colour,
		EAVTextAlign Align = EAVTextAlign::Left, EAVFont Font = EAVFont::Regular) const;
	/** Virtual size of a string. */
	FVector2D Measure(const FString& Text, double Size, EAVFont Font = EAVFont::Regular) const;

	void PushClip(const FVector2D& Pos, const FVector2D& Size) const;
	void PopClip() const;

	/** Next layer for content drawn above what was drawn so far. */
	int32 NextLayer() const { return ++Layer; }
	int32 GetLayer() const { return Layer; }

	/** Point on a circle, instrument convention (0 = up, clockwise), Y down. */
	static FVector2D Polar(const FVector2D& Centre, double Radius, double AngleDeg);

	float Alpha = 1.0f;

private:
	FSlateFontInfo MakeFont(double Size, EAVFont Font) const;
	FLinearColor A(const FLinearColor& C) const { return FLinearColor(C.R, C.G, C.B, C.A * Alpha); }

	const FGeometry& Geometry;
	FSlateWindowElementList& Out;
	mutable int32 Layer;
	FVector2D Origin;
	double Scale = 1.0;
};

/** The avionics palette: what real glass cockpits use (white symbology, cyan selected, magenta nav, green/amber/red states). */
namespace AVUIColours
{
	inline const FLinearColor White(0.92f, 0.93f, 0.95f, 1.0f);
	inline const FLinearColor Grey(0.45f, 0.48f, 0.52f, 1.0f);
	inline const FLinearColor DimGrey(0.16f, 0.17f, 0.19f, 1.0f);
	inline const FLinearColor Cyan(0.25f, 0.85f, 0.95f, 1.0f);
	inline const FLinearColor Magenta(0.95f, 0.3f, 0.9f, 1.0f);
	inline const FLinearColor Green(0.25f, 0.9f, 0.35f, 1.0f);
	inline const FLinearColor Amber(1.0f, 0.72f, 0.1f, 1.0f);
	inline const FLinearColor Red(1.0f, 0.18f, 0.12f, 1.0f);
	inline const FLinearColor Glass(0.012f, 0.014f, 0.018f, 1.0f);
	inline const FLinearColor SkyTop(0.05f, 0.22f, 0.62f, 1.0f);
	inline const FLinearColor SkyHorizon(0.28f, 0.55f, 0.92f, 1.0f);
	inline const FLinearColor GroundHorizon(0.48f, 0.32f, 0.16f, 1.0f);
	inline const FLinearColor GroundBottom(0.22f, 0.13f, 0.05f, 1.0f);
	inline const FLinearColor TapeBack(0.08f, 0.09f, 0.11f, 0.78f);
	inline const FLinearColor Black(0.0f, 0.0f, 0.0f, 1.0f);

	inline FLinearColor WithAlpha(const FLinearColor& C, float A) { return FLinearColor(C.R, C.G, C.B, C.A * A); }
}
