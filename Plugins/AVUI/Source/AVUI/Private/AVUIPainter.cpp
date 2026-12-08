// Copyright AetherVoxel. All rights reserved.

#include "AVUIPainter.h"
#include "Framework/Application/SlateApplication.h"
#include "Fonts/FontMeasure.h"
#include "Rendering/SlateRenderer.h"
#include "Styling/CoreStyle.h"

FAVUIPainter::FAVUIPainter(const FGeometry& InGeometry, FSlateWindowElementList& InOut, int32 InLayer, const FVector2D& VirtualSize)
	: Geometry(InGeometry)
	, Out(InOut)
	, Layer(InLayer)
{
	const FVector2D Local = FVector2D(InGeometry.GetLocalSize());
	const double Sx = VirtualSize.X > 0.0 ? Local.X / VirtualSize.X : 1.0;
	const double Sy = VirtualSize.Y > 0.0 ? Local.Y / VirtualSize.Y : 1.0;
	Scale = FMath::Max(1e-3, FMath::Min(Sx, Sy));
	Origin = (Local - VirtualSize * Scale) * 0.5;
}

FVector2D FAVUIPainter::Polar(const FVector2D& Centre, double Radius, double AngleDeg)
{
	const double R = FMath::DegreesToRadians(AngleDeg);
	return Centre + FVector2D(FMath::Sin(R), -FMath::Cos(R)) * Radius;
}

void FAVUIPainter::Line(const FVector2D& P0, const FVector2D& P1, const FLinearColor& Colour, double Thickness) const
{
	TArray<FVector2f> Pts{ToLocal(P0), ToLocal(P1)};
	FSlateDrawElement::MakeLines(Out, Layer, Geometry.ToPaintGeometry(), Pts, ESlateDrawEffect::None, A(Colour), true, Px(Thickness));
}

void FAVUIPainter::Polyline(const TArray<FVector2D>& Points, const FLinearColor& Colour, double Thickness, bool bClosed) const
{
	if (Points.Num() < 2)
	{
		return;
	}
	TArray<FVector2f> Pts;
	Pts.Reserve(Points.Num() + 1);
	for (const FVector2D& P : Points)
	{
		Pts.Add(ToLocal(P));
	}
	if (bClosed)
	{
		const FVector2f First = Pts[0]; // copy: UE 5.8 asserts when Add() is given an element of the same array
		Pts.Add(First);
	}
	FSlateDrawElement::MakeLines(Out, Layer, Geometry.ToPaintGeometry(), Pts, ESlateDrawEffect::None, A(Colour), true, Px(Thickness));
}

void FAVUIPainter::Rect(const FVector2D& Pos, const FVector2D& Size, const FLinearColor& Colour) const
{
	const FVector2f P = ToLocal(Pos);
	const FVector2f S = FVector2f(Size * Scale);
	FSlateDrawElement::MakeBox(Out, Layer, Geometry.ToPaintGeometry(S, FSlateLayoutTransform(P)), FCoreStyle::Get().GetBrush("WhiteBrush"),
		ESlateDrawEffect::None, A(Colour));
}

void FAVUIPainter::RectOutline(const FVector2D& Pos, const FVector2D& Size, const FLinearColor& Colour, double Thickness) const
{
	Polyline({Pos, Pos + FVector2D(Size.X, 0.0), Pos + Size, Pos + FVector2D(0.0, Size.Y)}, Colour, Thickness, true);
}

void FAVUIPainter::Fill(const TArray<FVector2D>& Points, const TArray<FLinearColor>& Colours) const
{
	if (Points.Num() < 3 || Colours.Num() == 0 || !FSlateApplication::IsInitialized())
	{
		return;
	}
	const FSlateBrush* Brush = FCoreStyle::Get().GetBrush("WhiteBrush");
	const FSlateResourceHandle Handle = FSlateApplication::Get().GetRenderer()->GetResourceHandle(*Brush);
	const FSlateRenderTransform& Transform = Geometry.GetAccumulatedRenderTransform();
	TArray<FSlateVertex> Verts;
	TArray<SlateIndex> Indices;
	Verts.Reserve(Points.Num());
	for (int32 I = 0; I < Points.Num(); ++I)
	{
		const FLinearColor C = A(Colours[FMath::Min(I, Colours.Num() - 1)]);
		Verts.Add(FSlateVertex::Make<ESlateVertexRounding::Disabled>(Transform, ToLocal(Points[I]), FVector2f(0.5f, 0.5f), C.ToFColor(true)));
	}
	for (int32 I = 1; I + 1 < Points.Num(); ++I)
	{
		Indices.Add(0);
		Indices.Add(static_cast<SlateIndex>(I));
		Indices.Add(static_cast<SlateIndex>(I + 1));
	}
	FSlateDrawElement::MakeCustomVerts(Out, Layer, Handle, Verts, Indices, nullptr, 0, 0);
}

void FAVUIPainter::Circle(const FVector2D& Centre, double Radius, const FLinearColor& Colour, double Thickness, int32 Segments) const
{
	TArray<FVector2D> P;
	P.Reserve(Segments + 1);
	for (int32 I = 0; I <= Segments; ++I)
	{
		P.Add(Polar(Centre, Radius, 360.0 * I / Segments));
	}
	Polyline(P, Colour, Thickness);
}

void FAVUIPainter::Disc(const FVector2D& Centre, double Radius, const FLinearColor& Colour, int32 Segments) const
{
	TArray<FVector2D> P;
	P.Reserve(Segments);
	for (int32 I = 0; I < Segments; ++I)
	{
		P.Add(Polar(Centre, Radius, 360.0 * I / Segments));
	}
	Fill(P, {Colour});
}

void FAVUIPainter::Arc(const FVector2D& Centre, double Radius, double A0Deg, double A1Deg, const FLinearColor& Colour, double Thickness) const
{
	const int32 N = FMath::Clamp(FMath::CeilToInt(FMath::Abs(A1Deg - A0Deg) / 4.0), 2, 128);
	TArray<FVector2D> P;
	P.Reserve(N + 1);
	for (int32 I = 0; I <= N; ++I)
	{
		P.Add(Polar(Centre, Radius, A0Deg + (A1Deg - A0Deg) * I / N));
	}
	Polyline(P, Colour, Thickness);
}

void FAVUIPainter::Sector(const FVector2D& Centre, double R0, double R1, double A0Deg, double A1Deg, const FLinearColor& Colour) const
{
	// Quads between the two arcs (each convex), so a sector of any span fills correctly.
	const int32 N = FMath::Clamp(FMath::CeilToInt(FMath::Abs(A1Deg - A0Deg) / 5.0), 1, 128);
	for (int32 I = 0; I < N; ++I)
	{
		const double Aa = A0Deg + (A1Deg - A0Deg) * I / N;
		const double Ab = A0Deg + (A1Deg - A0Deg) * (I + 1) / N;
		Fill({Polar(Centre, R0, Aa), Polar(Centre, R1, Aa), Polar(Centre, R1, Ab), Polar(Centre, R0, Ab)}, {Colour});
	}
}

FSlateFontInfo FAVUIPainter::MakeFont(double Size, EAVFont Font) const
{
	// Slate font sizes are points at 96 DPI: 1 pt = 4/3 local units. Size is the virtual em height.
	const float Points = FMath::Max(1.0f, static_cast<float>(Size * Scale * 0.75));
	switch (Font)
	{
	case EAVFont::Bold: return FCoreStyle::GetDefaultFontStyle("Bold", Points);
	case EAVFont::Mono: return FCoreStyle::GetDefaultFontStyle("Mono", Points);
	case EAVFont::Light: return FCoreStyle::GetDefaultFontStyle("Light", Points);
	default: return FCoreStyle::GetDefaultFontStyle("Regular", Points);
	}
}

FVector2D FAVUIPainter::Measure(const FString& InText, double Size, EAVFont Font) const
{
	if (!FSlateApplication::IsInitialized())
	{
		return FVector2D::ZeroVector;
	}
	const TSharedRef<FSlateFontMeasure> Measure = FSlateApplication::Get().GetRenderer()->GetFontMeasureService();
	return FVector2D(Measure->Measure(InText, MakeFont(Size, Font), 1.0f)) / Scale;
}

FVector2D FAVUIPainter::Text(const FString& InText, const FVector2D& Pos, double Size, const FLinearColor& Colour, EAVTextAlign Align, EAVFont Font) const
{
	if (InText.IsEmpty())
	{
		return FVector2D::ZeroVector;
	}
	const FVector2D M = Measure(InText, Size, Font);
	FVector2D P = Pos - FVector2D(0.0, M.Y * 0.5);
	if (Align == EAVTextAlign::Center) { P.X -= M.X * 0.5; }
	else if (Align == EAVTextAlign::Right) { P.X -= M.X; }
	FSlateDrawElement::MakeText(Out, Layer, Geometry.ToPaintGeometry(FVector2f(M * Scale), FSlateLayoutTransform(ToLocal(P))), InText,
		MakeFont(Size, Font), ESlateDrawEffect::None, A(Colour));
	return M;
}

void FAVUIPainter::PushClip(const FVector2D& Pos, const FVector2D& Size) const
{
	Out.PushClip(FSlateClippingZone(Geometry.ToPaintGeometry(FVector2f(Size * Scale), FSlateLayoutTransform(ToLocal(Pos)))));
}

void FAVUIPainter::PopClip() const
{
	Out.PopClip();
}
