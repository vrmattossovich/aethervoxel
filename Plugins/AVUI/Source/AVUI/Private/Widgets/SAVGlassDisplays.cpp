// Copyright AetherVoxel. All rights reserved.

#include "Widgets/SAVGlassDisplays.h"
#include "AVUIModel.h"
#include "AVUIPainter.h"
#include "Pure/AVUIFormat.h"
#include "Pure/AVUIMath.h"

using namespace AVUIColours;

namespace
{
	constexpr double SelfTestSeconds = 1.6;

	FLinearColor AlertColour(AV::UI::AlertLevel L)
	{
		switch (L)
		{
		case AV::UI::AlertLevel::Warning: return Red;
		case AV::UI::AlertLevel::Caution: return Amber;
		default: return White;
		}
	}

	/** Blink at ~2 Hz for new warnings (real crew alerting flashes the master warning). */
	bool BlinkOn(double Now) { return FMath::Fmod(Now, 0.6) < 0.38; }
}

FString AVUIDraw::ToFString(const std::string& S)
{
	return FString(UTF8_TO_TCHAR(S.c_str()));
}

void AVUIDraw::Readout(const FAVUIPainter& P, const FVector2D& Pos, double Width, const FString& Label, const FString& Value,
	double Size, const FLinearColor& ValueColour)
{
	P.Text(Label, Pos, Size * 0.82, Grey, EAVTextAlign::Left, EAVFont::Regular);
	P.Text(Value, Pos + FVector2D(Width, 0.0), Size, ValueColour, EAVTextAlign::Right, EAVFont::Mono);
}

void AVUIDraw::Bar(const FAVUIPainter& P, const FVector2D& Pos, const FVector2D& Size, double Fill01, const FLinearColor& Colour)
{
	P.Rect(Pos, Size, DimGrey);
	P.Rect(Pos, FVector2D(Size.X * FMath::Clamp(Fill01, 0.0, 1.0), Size.Y), Colour);
	P.RectOutline(Pos, Size, Grey, 1.5);
}

void AVUIDraw::Dial(const FAVUIPainter& P, const FVector2D& C, double R, double Value01, const FString& Label, const FString& Value,
	double AmberFrom, double RedFrom)
{
	const double A0 = -120.0, A1 = 120.0;
	P.Arc(C, R, A0, A1, Grey, 3.0);
	if (AmberFrom < 1.0) { P.Arc(C, R, A0 + (A1 - A0) * AmberFrom, A0 + (A1 - A0) * FMath::Min(RedFrom, 1.0), Amber, 5.0); }
	if (RedFrom < 1.0) { P.Arc(C, R, A0 + (A1 - A0) * RedFrom, A1, Red, 5.0); }
	for (int32 I = 0; I <= 10; ++I)
	{
		const double A = A0 + (A1 - A0) * I / 10.0;
		P.Line(FAVUIPainter::Polar(C, R, A), FAVUIPainter::Polar(C, R - (I % 5 == 0 ? 14.0 : 8.0), A), Grey, 2.0);
	}
	const double V = FMath::Clamp(Value01, 0.0, 1.0);
	const double A = A0 + (A1 - A0) * V;
	const FLinearColor NeedleColour = V >= RedFrom ? Red : (V >= AmberFrom ? Amber : White);
	P.Line(C, FAVUIPainter::Polar(C, R - 6.0, A), NeedleColour, 4.0);
	P.Disc(C, 6.0, NeedleColour, 16);
	P.Text(Value, C + FVector2D(0.0, R * 0.55), 26.0, NeedleColour, EAVTextAlign::Center, EAVFont::Mono);
	P.Text(Label, C + FVector2D(0.0, R * 0.95), 18.0, Grey, EAVTextAlign::Center);
}

// --- Base -------------------------------------------------------------------------------------------

void SAVGlassDisplay::Construct(const FArguments& InArgs)
{
	Model = InArgs._Model;
}

int32 SAVGlassDisplay::OnPaint(const FPaintArgs& Args, const FGeometry& AllottedGeometry, const FSlateRect& MyCullingRect,
	FSlateWindowElementList& OutDrawElements, int32 LayerId, const FWidgetStyle& InWidgetStyle, bool bParentEnabled) const
{
	const FVector2D V = GetVirtualSize();
	FAVUIPainter P(AllottedGeometry, OutDrawElements, LayerId, V);
	P.Rect(FVector2D::ZeroVector, V, Glass);
	if (!bPowered || !Model.IsValid())
	{
		return P.GetLayer();
	}
	const FAVUIModel& M = *Model;
	P.NextLayer();
	const double Age = M.Now - PoweredSince;
	if (Age < SelfTestSeconds)
	{
		// Power-up self test: the avionics boot, as real glass does, instead of popping in.
		P.Alpha = static_cast<float>(FMath::Clamp(Age / 0.3, 0.0, 1.0));
		P.Text(TEXT("AETHERVOXEL AVIONICS"), V * 0.5 - FVector2D(0.0, 30.0), 34.0, White, EAVTextAlign::Center, EAVFont::Bold);
		P.Text(TEXT("SELF TEST"), V * 0.5 + FVector2D(0.0, 22.0), 26.0, Cyan, EAVTextAlign::Center, EAVFont::Mono);
		AVUIDraw::Bar(P, FVector2D(V.X * 0.3, V.Y * 0.5 + 60.0), FVector2D(V.X * 0.4, 10.0), Age / SelfTestSeconds, Cyan);
		return P.GetLayer();
	}
	PaintContent(P, M);
	return P.GetLayer();
}

// --- PFD ----------------------------------------------------------------------------------------------

namespace Pfd
{
	const FVector2D AdiPos(180.0, 50.0);
	const FVector2D AdiSize(640.0, 520.0);
	const FVector2D AdiCentre = AdiPos + AdiSize * 0.5;
	constexpr double PxPerDeg = 10.0;
	const FVector2D SpeedPos(40.0, 80.0);
	const FVector2D SpeedSize(120.0, 460.0);
	const FVector2D AltPos(840.0, 80.0);
	const FVector2D AltSize(110.0, 460.0);
	const FVector2D VsiPos(955.0, 120.0);
	const FVector2D VsiSize(36.0, 380.0);
	const FVector2D HdgPos(180.0, 600.0);
	const FVector2D HdgSize(640.0, 70.0);
}

void SAVPrimaryFlightDisplay::PaintContent(const FAVUIPainter& P, const FAVUIModel& M) const
{
	PaintAttitude(P, M);
	P.NextLayer();
	PaintSpeedTape(P, M);
	PaintAltitudeTape(P, M);
	PaintHeadingTape(P, M);
	PaintModes(P, M);
}

void SAVPrimaryFlightDisplay::PaintAttitude(const FAVUIPainter& P, const FAVUIModel& M) const
{
	using namespace Pfd;
	const double Pitch = M.Cockpit.HorizonAttitude.Pitch;
	const double Roll = M.Cockpit.HorizonAttitude.Roll;
	auto At = [&](double Along, double LinePitch)
	{
		const AV::UI::Vec2 V = AV::UI::AttitudePoint(Along, LinePitch, Pitch, Roll, PxPerDeg);
		return AdiCentre + FVector2D(V.X, V.Y);
	};

	P.PushClip(AdiPos, AdiSize);
	// Sky and ground as two big gradient quads hinged on the horizon (wide enough for any bank).
	const double W = 900.0;
	P.Fill({At(-W, 0.0), At(W, 0.0), At(W, 95.0), At(-W, 95.0)}, {SkyHorizon, SkyHorizon, SkyTop, SkyTop});
	P.Fill({At(-W, -95.0), At(W, -95.0), At(W, 0.0), At(-W, 0.0)}, {GroundBottom, GroundBottom, GroundHorizon, GroundHorizon});
	P.Line(At(-W, 0.0), At(W, 0.0), White, 3.0);

	// Pitch ladder: 2.5 deg minor, 5 deg medium, 10 deg labelled.
	std::vector<double> Lines;
	AV::UI::PitchLadderLines(Pitch, 22.0, 2.5, Lines);
	for (double L : Lines)
	{
		const bool bTen = FMath::IsNearlyZero(FMath::Fmod(L, 10.0), 1e-6);
		const bool bFive = FMath::IsNearlyZero(FMath::Fmod(L, 5.0), 1e-6);
		const double Half = bTen ? 90.0 : (bFive ? 50.0 : 22.0);
		P.Line(At(-Half, L), At(Half, L), White, bTen ? 2.5 : 2.0);
		if (bTen)
		{
			const FString T = FString::Printf(TEXT("%d"), FMath::RoundToInt(FMath::Abs(L)));
			P.Text(T, At(-Half - 28.0, L), 22.0, White, EAVTextAlign::Center, EAVFont::Mono);
			P.Text(T, At(Half + 28.0, L), 22.0, White, EAVTextAlign::Center, EAVFont::Mono);
		}
	}
	P.PopClip();

	// Roll scale (fixed) and sky pointer (rotates with the world).
	const FVector2D C = AdiCentre;
	const double R = 220.0;
	P.Arc(C, R, -60.0, 60.0, White, 2.0);
	for (double A : {-60.0, -45.0, -30.0, -20.0, -10.0, 10.0, 20.0, 30.0, 45.0, 60.0})
	{
		const double Len = FMath::Abs(A) == 30.0 || FMath::Abs(A) == 60.0 ? 22.0 : 12.0;
		P.Line(FAVUIPainter::Polar(C, R, A), FAVUIPainter::Polar(C, R + Len, A), White, 2.0);
	}
	P.Fill({FAVUIPainter::Polar(C, R, 0.0), FAVUIPainter::Polar(C, R + 20.0, -4.0), FAVUIPainter::Polar(C, R + 20.0, 4.0)}, {White});
	const double Rp = -Roll;
	P.Fill({FAVUIPainter::Polar(C, R - 2.0, Rp), FAVUIPainter::Polar(C, R - 22.0, Rp - 4.0), FAVUIPainter::Polar(C, R - 22.0, Rp + 4.0)}, {Amber});

	// Aircraft reference: amber chevron wings and centre dot, fixed to the display.
	const FLinearColor Ref = Amber;
	P.Fill({C + FVector2D(-170.0, -5.0), C + FVector2D(-70.0, -5.0), C + FVector2D(-70.0, 16.0), C + FVector2D(-82.0, 16.0),
		C + FVector2D(-82.0, 6.0), C + FVector2D(-170.0, 6.0)}, {Ref});
	P.Fill({C + FVector2D(70.0, -5.0), C + FVector2D(170.0, -5.0), C + FVector2D(170.0, 6.0), C + FVector2D(82.0, 6.0),
		C + FVector2D(82.0, 16.0), C + FVector2D(70.0, 16.0)}, {Ref});
	P.Rect(C - FVector2D(6.0, 6.0), FVector2D(12.0, 12.0), Ref);
	P.RectOutline(C - FVector2D(6.0, 6.0), FVector2D(12.0, 12.0), Black, 1.5);

	// Crew alerts in the lower ADI: the most important one large, the rest on one line under it.
	if (!M.Alerts.empty() && M.Alerts.front().Level >= AV::UI::AlertLevel::Caution)
	{
		const AV::UI::Alert& Top = M.Alerts.front();
		const bool bShow = Top.Level != AV::UI::AlertLevel::Warning || BlinkOn(M.Now);
		if (bShow)
		{
			const FString T = AVUIDraw::ToFString(Top.Text);
			const FVector2D Sz = P.Measure(T, 40.0, EAVFont::Bold);
			const FVector2D Box(Sz.X + 30.0, 56.0);
			const FVector2D Pos(C.X - Box.X * 0.5, AdiPos.Y + AdiSize.Y - 140.0);
			P.Rect(Pos, Box, WithAlpha(Black, 0.75f));
			P.RectOutline(Pos, Box, AlertColour(Top.Level), 3.0);
			P.Text(T, Pos + Box * 0.5, 40.0, AlertColour(Top.Level), EAVTextAlign::Center, EAVFont::Bold);
		}
	}
	// AoA and G, lower left of the ADI.
	const FString Aoa = M.Cockpit.bAirData ? FString::Printf(TEXT("%.1f"), FMath::RadiansToDegrees(M.Cockpit.AngleOfAttack)) : FString(TEXT("--"));
	P.Rect(AdiPos + FVector2D(8.0, AdiSize.Y - 72.0), FVector2D(150.0, 64.0), WithAlpha(Black, 0.55f));
	AVUIDraw::Readout(P, AdiPos + FVector2D(18.0, AdiSize.Y - 56.0), 130.0, TEXT("AOA"), Aoa, 24.0, White);
	const FLinearColor GCol = M.Cockpit.LoadFactorG > 4.0f || M.Cockpit.LoadFactorG < -1.5f ? Amber : White;
	AVUIDraw::Readout(P, AdiPos + FVector2D(18.0, AdiSize.Y - 26.0), 130.0, TEXT("G"), FString::Printf(TEXT("%.1f"), M.Cockpit.LoadFactorG), 24.0, GCol);
}

void SAVPrimaryFlightDisplay::PaintSpeedTape(const FAVUIPainter& P, const FAVUIModel& M) const
{
	using namespace Pfd;
	const AV::UI::Units U = M.Settings.UnitSystem;
	const double Speed = AV::UI::Speed(M.Cockpit.TrueAirspeed, U).Value;
	const double PxPerUnit = U == AV::UI::Units::Metric ? 2.0 : 4.0; // km/h moves faster
	const double Minor = U == AV::UI::Units::Metric ? 10.0 : 5.0;
	const double Centre = SpeedPos.Y + SpeedSize.Y * 0.5;

	P.Rect(SpeedPos, SpeedSize, TapeBack);
	P.PushClip(SpeedPos, SpeedSize);
	// Stall band (red below Vs, amber to 1.2 Vs), as on real speed tapes.
	if (M.Cockpit.StallSpeed > 0.0f)
	{
		const double Vs = AV::UI::Speed(M.Cockpit.StallSpeed, U).Value;
		const double YVs = Centre + AV::UI::VerticalTapeOffset(Vs, Speed, PxPerUnit);
		const double Y12 = Centre + AV::UI::VerticalTapeOffset(Vs * 1.2, Speed, PxPerUnit);
		const double X = SpeedPos.X + SpeedSize.X - 12.0;
		P.Rect(FVector2D(X, YVs), FVector2D(10.0, SpeedPos.Y + SpeedSize.Y - YVs), Red);
		P.Rect(FVector2D(X, Y12), FVector2D(10.0, YVs - Y12), Amber);
	}
	std::vector<AV::UI::TapeTick> Ticks;
	AV::UI::VerticalTapeTicks(Speed, SpeedSize.Y * 0.5, PxPerUnit, Minor, 2, 0.0, Ticks);
	for (const AV::UI::TapeTick& T : Ticks)
	{
		const double Y = Centre + T.OffsetPx;
		const double X1 = SpeedPos.X + SpeedSize.X;
		P.Line(FVector2D(X1 - (T.bMajor ? 22.0 : 12.0), Y), FVector2D(X1, Y), White, 2.0);
		if (T.bMajor)
		{
			P.Text(FString::Printf(TEXT("%d"), FMath::RoundToInt(T.Value)), FVector2D(X1 - 28.0, Y), 24.0, White, EAVTextAlign::Right, EAVFont::Mono);
		}
	}
	P.PopClip();
	// Readout box, one layer up: Slate draws text after boxes within a layer, so tape numbers
	// on the same layer would show through it.
	P.NextLayer();
	const FVector2D Box(SpeedSize.X + 6.0, 50.0);
	const FVector2D BoxPos(SpeedPos.X - 4.0, Centre - Box.Y * 0.5);
	P.Rect(BoxPos, Box, Black);
	P.RectOutline(BoxPos, Box, White, 2.0);
	const bool bSlow = M.Cockpit.StallSpeed > 0.0f && M.Cockpit.TrueAirspeed < M.Cockpit.StallSpeed && !M.Cockpit.bOnGround;
	P.Text(FString::Printf(TEXT("%d"), FMath::RoundToInt(FMath::Max(0.0, Speed))), BoxPos + FVector2D(Box.X - 10.0, Box.Y * 0.5), 34.0,
		bSlow ? Red : White, EAVTextAlign::Right, EAVFont::Mono);
	// Labels.
	P.Text(FString::Printf(TEXT("TAS %hs"), AV::UI::Speed(0.0, U).Unit), SpeedPos + FVector2D(SpeedSize.X * 0.5, -18.0), 20.0, Cyan, EAVTextAlign::Center);
	const double Gs = AV::UI::Speed(M.Cockpit.GroundSpeed, U).Value;
	P.Text(FString::Printf(TEXT("GS %d"), FMath::RoundToInt(Gs)), SpeedPos + FVector2D(SpeedSize.X * 0.5, SpeedSize.Y + 18.0), 20.0, White, EAVTextAlign::Center, EAVFont::Mono);
	if (M.Cockpit.Mach >= 0.3f && M.Cockpit.bAirData)
	{
		P.Text(FString::Printf(TEXT("M %.2f"), M.Cockpit.Mach), SpeedPos + FVector2D(SpeedSize.X * 0.5, SpeedSize.Y + 44.0), 20.0, White, EAVTextAlign::Center, EAVFont::Mono);
	}
}

void SAVPrimaryFlightDisplay::PaintAltitudeTape(const FAVUIPainter& P, const FAVUIModel& M) const
{
	using namespace Pfd;
	const AV::UI::Units U = M.Settings.UnitSystem;
	const bool bMetric = U == AV::UI::Units::Metric;
	const double Alt = AV::UI::Altitude(M.Cockpit.AltitudeASL, U).Value;
	const double Agl = AV::UI::Altitude(M.Cockpit.AltitudeAGL, U).Value;
	// Scale with altitude so climbing to orbit still reads sensibly.
	const double Abs = FMath::Abs(Alt);
	const double Minor = bMetric ? (Abs < 5000.0 ? 20.0 : (Abs < 50000.0 ? 100.0 : 1000.0)) : (Abs < 15000.0 ? 100.0 : (Abs < 150000.0 ? 500.0 : 5000.0));
	const double PxPerUnit = 24.0 / Minor;
	const double Centre = AltPos.Y + AltSize.Y * 0.5;

	P.Rect(AltPos, AltSize, TapeBack);
	P.PushClip(AltPos, AltSize);
	// Ground: hatched brown below the terrain elevation under the aircraft.
	const double GroundAlt = Alt - Agl;
	const double YG = Centre + AV::UI::VerticalTapeOffset(GroundAlt, Alt, PxPerUnit);
	if (YG < AltPos.Y + AltSize.Y)
	{
		P.Rect(FVector2D(AltPos.X, YG), FVector2D(AltSize.X, AltPos.Y + AltSize.Y - YG), WithAlpha(GroundHorizon, 0.65f));
		for (double Y = YG; Y < AltPos.Y + AltSize.Y; Y += 14.0)
		{
			P.Line(FVector2D(AltPos.X, Y + 14.0), FVector2D(AltPos.X + 14.0, Y), WithAlpha(Amber, 0.5f), 1.5);
		}
	}
	std::vector<AV::UI::TapeTick> Ticks;
	AV::UI::VerticalTapeTicks(Alt, AltSize.Y * 0.5, PxPerUnit, Minor, 5, -1.0e12, Ticks);
	for (const AV::UI::TapeTick& T : Ticks)
	{
		const double Y = Centre + T.OffsetPx;
		P.Line(FVector2D(AltPos.X, Y), FVector2D(AltPos.X + (T.bMajor ? 22.0 : 12.0), Y), White, 2.0);
		if (T.bMajor)
		{
			P.Text(AVUIDraw::ToFString(AV::UI::Grouped(T.Value)), FVector2D(AltPos.X + 28.0, Y), 22.0, White, EAVTextAlign::Left, EAVFont::Mono);
		}
	}
	P.PopClip();
	P.NextLayer();
	const FVector2D Box(AltSize.X + 8.0, 50.0);
	const FVector2D BoxPos(AltPos.X - 4.0, Centre - Box.Y * 0.5);
	P.Rect(BoxPos, Box, Black);
	P.RectOutline(BoxPos, Box, White, 2.0);
	// Shrink to fit: "120,000" must not run together in the box.
	const FString AltText = AVUIDraw::ToFString(AV::UI::Grouped(Alt));
	double AltSizePx = 30.0;
	while (AltSizePx > 14.0 && P.Measure(AltText, AltSizePx, EAVFont::Mono).X > Box.X - 14.0)
	{
		AltSizePx *= 0.9;
	}
	P.Text(AltText, BoxPos + FVector2D(Box.X - 8.0, Box.Y * 0.5), AltSizePx, White, EAVTextAlign::Right, EAVFont::Mono);
	P.Text(bMetric ? TEXT("ALT m") : TEXT("ALT ft"), AltPos + FVector2D(AltSize.X * 0.5, -18.0), 20.0, Cyan, EAVTextAlign::Center);

	// Radio altimeter below 750 m: green, the number pilots actually land on.
	if (M.Cockpit.AltitudeAGL < 750.0)
	{
		P.Text(FString::Printf(TEXT("RA %s"), *AVUIDraw::ToFString(AV::UI::Grouped(Agl))), AltPos + FVector2D(AltSize.X * 0.5, AltSize.Y + 18.0), 22.0, Green, EAVTextAlign::Center, EAVFont::Mono);
	}

	// VSI: log scale, +-30 m/s full scale.
	P.Rect(VsiPos, VsiSize, TapeBack);
	const double VC = VsiPos.Y + VsiSize.Y * 0.5;
	for (double V : {-30.0, -10.0, -5.0, -2.0, 0.0, 2.0, 5.0, 10.0, 30.0})
	{
		const double Y = VC - AV::UI::VsiDeflection(V, 30.0) * VsiSize.Y * 0.5;
		P.Line(FVector2D(VsiPos.X, Y), FVector2D(VsiPos.X + (V == 0.0 || FMath::Abs(V) == 10.0 ? 14.0 : 8.0), Y), Grey, 2.0);
	}
	const double D = AV::UI::VsiDeflection(M.Cockpit.VerticalSpeed, 30.0);
	const double YN = VC - D * VsiSize.Y * 0.5;
	P.Line(FVector2D(VsiPos.X + VsiSize.X + 4.0, VC), FVector2D(VsiPos.X + 2.0, YN), White, 3.5);
	P.Text(AVUIDraw::ToFString(AV::UI::FormatVerticalSpeed(M.Cockpit.VerticalSpeed, U)), FVector2D(VsiPos.X + VsiSize.X, VsiPos.Y + VsiSize.Y + 22.0),
		18.0, White, EAVTextAlign::Right, EAVFont::Mono);
}

void SAVPrimaryFlightDisplay::PaintHeadingTape(const FAVUIPainter& P, const FAVUIModel& M) const
{
	using namespace Pfd;
	const double Hdg = M.Cockpit.HorizonAttitude.Yaw;
	const double HdgPxPerDeg = 6.0;
	P.Rect(HdgPos, HdgSize, TapeBack);
	P.PushClip(HdgPos, HdgSize);
	std::vector<AV::UI::TapeTick> Ticks;
	AV::UI::HeadingTapeTicks(Hdg, HdgSize.X * 0.5, HdgPxPerDeg, 5.0, 2, Ticks);
	const double Cx = HdgPos.X + HdgSize.X * 0.5;
	for (const AV::UI::TapeTick& T : Ticks)
	{
		const double X = Cx + T.OffsetPx;
		P.Line(FVector2D(X, HdgPos.Y), FVector2D(X, HdgPos.Y + (T.bMajor ? 18.0 : 10.0)), White, 2.0);
		if (T.bMajor)
		{
			const char* Card = AV::UI::CardinalLabel(T.Value);
			const FString L = Card ? FString(ANSI_TO_TCHAR(Card)) : FString::Printf(TEXT("%02d"), FMath::RoundToInt(T.Value / 10.0));
			P.Text(L, FVector2D(X, HdgPos.Y + 40.0), Card ? 24.0 : 20.0, Card ? White : Grey, EAVTextAlign::Center, Card ? EAVFont::Bold : EAVFont::Mono);
		}
	}
	P.PopClip();
	P.NextLayer();
	const FVector2D Box(84.0, 40.0);
	const FVector2D BoxPos(Cx - Box.X * 0.5, HdgPos.Y - Box.Y + 4.0);
	P.Rect(BoxPos, Box, Black);
	P.RectOutline(BoxPos, Box, White, 2.0);
	P.Text(AVUIDraw::ToFString(AV::UI::FormatHeading(Hdg)), BoxPos + Box * 0.5, 28.0, White, EAVTextAlign::Center, EAVFont::Mono);
}

void SAVPrimaryFlightDisplay::PaintModes(const FAVUIPainter& P, const FAVUIModel& M) const
{
	// Flight mode annunciator row above the ADI.
	const FAVCockpitState& C = M.Cockpit;
	struct FMode { FString Text; FLinearColor Colour; };
	TArray<FMode> Modes;
	Modes.Add({C.AssistMode.IsEmpty() ? FString(TEXT("--")) : C.AssistMode, C.AssistMode == TEXT("DIRECT") ? Amber : Green});
	Modes.Add({C.bEngineOn ? FString::Printf(TEXT("THR %d%%"), FMath::RoundToInt(C.Throttle01 * 100.0f)) : FString(TEXT("ENG OFF")), C.bEngineOn ? White : Amber});
	const bool bGearTransit = C.GearExtension01 > 0.01f && C.GearExtension01 < 0.99f;
	Modes.Add({bGearTransit ? FString(TEXT("GEAR ...")) : (C.bGearDown ? FString(TEXT("GEAR DN")) : FString(TEXT("GEAR UP"))),
		bGearTransit ? Amber : (C.bGearDown ? Green : White)});
	Modes.Add({FString::Printf(TEXT("FLAP %d"), C.FlapStage), C.FlapStage > 0 ? Cyan : White});
	if (C.bDriveArmed) { Modes.Add({FString::Printf(TEXT("DRIVE %d%%"), FMath::RoundToInt(C.DriveSpool01 * 100.0f)), Cyan}); }
	if (M.bHasOrbit && M.Orbit.Warp > 1.0) { Modes.Add({FString::Printf(TEXT("WARP %s"), *AVUIDraw::ToFString(AV::UI::FormatWarp(M.Orbit.Warp))), Magenta}); }
	if (M.bHasOrbit && M.Orbit.bCruise) { Modes.Add({TEXT("CRUISE"), Magenta}); }
	const double Slot = 640.0 / FMath::Max(4, Modes.Num());
	for (int32 I = 0; I < Modes.Num(); ++I)
	{
		const FVector2D Pos(180.0 + Slot * I, 4.0);
		P.Rect(Pos + FVector2D(2.0, 0.0), FVector2D(Slot - 4.0, 38.0), WithAlpha(Black, 0.9f));
		P.Text(Modes[I].Text, Pos + FVector2D(Slot * 0.5, 20.0), 22.0, Modes[I].Colour, EAVTextAlign::Center, EAVFont::Mono);
	}
	// Master warning / caution lamps in the top corners.
	if (M.bMasterWarning && BlinkOn(M.Now))
	{
		P.Rect(FVector2D(40.0, 6.0), FVector2D(120.0, 34.0), Red);
		P.Text(TEXT("WARNING"), FVector2D(100.0, 23.0), 22.0, Black, EAVTextAlign::Center, EAVFont::Bold);
	}
	else if (M.bMasterCaution)
	{
		P.Rect(FVector2D(40.0, 6.0), FVector2D(120.0, 34.0), Amber);
		P.Text(TEXT("CAUTION"), FVector2D(100.0, 23.0), 22.0, Black, EAVTextAlign::Center, EAVFont::Bold);
	}
	// Remaining alerts under the heading box, right side.
	int32 Row = 0;
	for (size_t I = 1; I < M.Alerts.size() && Row < 3; ++I, ++Row)
	{
		P.Text(AVUIDraw::ToFString(M.Alerts[I].Text), FVector2D(990.0, 600.0 + Row * 28.0), 20.0, AlertColour(M.Alerts[I].Level), EAVTextAlign::Right, EAVFont::Mono);
	}
	if (!M.Alerts.empty() && M.Alerts.front().Level == AV::UI::AlertLevel::Advisory)
	{
		P.Text(AVUIDraw::ToFString(M.Alerts.front().Text), FVector2D(990.0, 600.0 + Row * 28.0), 20.0, White, EAVTextAlign::Right, EAVFont::Mono);
	}
}

// --- MFD ----------------------------------------------------------------------------------------------

namespace Mfd
{
	/** Soft keys sit beside the glass on the pilot's right at a third, half and two-thirds height. */
	const double KeyY[3] = {700.0 / 6.0, 350.0, 700.0 * 5.0 / 6.0};
	const TCHAR* KeyLabel[3] = {TEXT("ORBIT"), TEXT("NAV"), TEXT("SYS")};
	const FVector2D Content(20.0, 60.0);
	const FVector2D ContentSize(840.0, 620.0);
}

void SAVMultiFunctionDisplay::PaintContent(const FAVUIPainter& P, const FAVUIModel& M) const
{
	using namespace Mfd;
	// Page title and soft-key legends.
	const int32 Page = static_cast<int32>(M.MfdPage);
	P.Text(FString(KeyLabel[Page]), FVector2D(30.0, 28.0), 30.0, Cyan, EAVTextAlign::Left, EAVFont::Bold);
	if (M.bHasOrbit)
	{
		P.Text(M.BodyName, FVector2D(860.0, 28.0), 26.0, White, EAVTextAlign::Right);
	}
	P.Line(FVector2D(20.0, 52.0), FVector2D(870.0, 52.0), DimGrey, 2.0);
	for (int32 I = 0; I < 3; ++I)
	{
		const bool bActive = I == Page;
		const bool bLit = M.LastKey == I && M.Now - M.LastKeyAt < 0.25;
		const FVector2D Pos(885.0, KeyY[I] - 26.0);
		P.Rect(Pos, FVector2D(110.0, 52.0), bActive ? WithAlpha(Cyan, 0.18f) : WithAlpha(DimGrey, 0.6f));
		P.RectOutline(Pos, FVector2D(110.0, 52.0), bActive || bLit ? Cyan : Grey, bLit ? 4.0 : 2.0);
		P.Text(FString(KeyLabel[I]), FVector2D(940.0, KeyY[I]), 24.0, bActive ? Cyan : White, EAVTextAlign::Center, EAVFont::Bold);
		P.Line(FVector2D(995.0, KeyY[I]), FVector2D(1000.0, KeyY[I]), Grey, 3.0);
	}
	switch (M.MfdPage)
	{
	case EAVMfdPage::Nav: PaintNav(P, M); break;
	case EAVMfdPage::Systems: PaintSystems(P, M); break;
	default: PaintOrbit(P, M); break;
	}
}

void SAVMultiFunctionDisplay::PaintOrbit(const FAVUIPainter& P, const FAVUIModel& M) const
{
	const AV::UI::Units U = M.Settings.UnitSystem;
	if (!M.bHasOrbit || M.BodyRadius <= 0.0)
	{
		P.Text(TEXT("NO ORBIT DATA"), FVector2D(440.0, 360.0), 30.0, Amber, EAVTextAlign::Center, EAVFont::Mono);
		return;
	}
	const FAVOrbitalState& O = M.Orbit;
	const FVector2D Box(20.0, 70.0), BoxSize(520.0, 600.0);
	const AV::UI::OrbitPlot Plot = AV::UI::FitOrbit(O.PeriapsisAltitude, O.bClosedOrbit ? O.ApoapsisAltitude : -1.0, M.BodyRadius, BoxSize.X, BoxSize.Y, 24.0);
	if (Plot.bValid)
	{
		// The ellipse is drawn with the apsis line horizontal, periapsis to the right of the body.
		const double S = Plot.PxPerMetre;
		const FVector2D Body = Box + BoxSize * 0.5 + FVector2D(Plot.bClosed ? Plot.FocusOffset * S : 0.0, 0.0);
		P.PushClip(Box, BoxSize);
		if (O.AtmosphereTopAltitude > 0.0)
		{
			P.Disc(Body, (M.BodyRadius + O.AtmosphereTopAltitude) * S, WithAlpha(SkyHorizon, 0.18f), 72);
		}
		P.Disc(Body, M.BodyRadius * S, FLinearColor(0.10f, 0.16f, 0.22f), 72);
		P.Circle(Body, M.BodyRadius * S, Grey, 1.5, 72);
		const double VehicleR = M.BodyRadius + O.Altitude;
		if (Plot.bClosed)
		{
			TArray<FVector2D> Pts;
			const int32 N = 160;
			for (int32 I = 0; I <= N; ++I)
			{
				const AV::UI::Vec2 Q = AV::UI::OrbitPoint(Plot, AV::TwoPi * I / N);
				Pts.Add(Body + FVector2D(Q.X, Q.Y) * S);
			}
			const bool bImpact = O.PeriapsisAltitude < 0.0;
			P.Polyline(Pts, bImpact ? Amber : Cyan, 3.0);
			const AV::UI::Vec2 Pe = AV::UI::OrbitPoint(Plot, 0.0);
			const AV::UI::Vec2 Ap = AV::UI::OrbitPoint(Plot, AV::Pi);
			P.Disc(Body + FVector2D(Pe.X, Pe.Y) * S, 7.0, White, 16);
			P.Text(TEXT("Pe"), Body + FVector2D(Pe.X, Pe.Y) * S + FVector2D(10.0, -18.0), 22.0, White);
			P.Disc(Body + FVector2D(Ap.X, Ap.Y) * S, 7.0, White, 16);
			P.Text(TEXT("Ap"), Body + FVector2D(Ap.X, Ap.Y) * S + FVector2D(-10.0, -18.0), 22.0, White, EAVTextAlign::Right);
			const double Nu = AV::UI::TrueAnomalyAtRadius(Plot, VehicleR, O.VerticalSpeed >= 0.0);
			const AV::UI::Vec2 Vp = AV::UI::OrbitPoint(Plot, Nu);
			const FVector2D VPos = Body + FVector2D(Vp.X, Vp.Y) * S;
			P.Fill({VPos + FVector2D(0.0, -12.0), VPos + FVector2D(10.0, 8.0), VPos + FVector2D(-10.0, 8.0)}, {Magenta});
		}
		else
		{
			// Open trajectory: periapsis and an outbound arrow; the shape itself goes off the plot.
			const FVector2D Pe = Body + FVector2D((M.BodyRadius + O.PeriapsisAltitude) * S, 0.0);
			P.Disc(Pe, 7.0, White, 16);
			P.Text(TEXT("Pe"), Pe + FVector2D(10.0, -18.0), 22.0, White);
			P.Text(TEXT("ESCAPE"), Box + FVector2D(BoxSize.X * 0.5, 40.0), 26.0, Magenta, EAVTextAlign::Center, EAVFont::Bold);
		}
		P.PopClip();
	}
	// Readouts.
	const double X = 560.0, W = 300.0, Sz = 25.0;
	double Y = 90.0;
	auto Row = [&](const TCHAR* L, const FString& V, const FLinearColor& Col = White) { AVUIDraw::Readout(P, FVector2D(X, Y), W, L, V, Sz, Col); Y += 38.0; };
	Row(TEXT("ALT"), AVUIDraw::ToFString(AV::UI::FormatDistance(O.Altitude, U)));
	Row(TEXT("ORB SPD"), AVUIDraw::ToFString(AV::UI::FormatQuantity(AV::UI::Speed(O.OrbitalSpeed, U))));
	Row(TEXT("V/S"), AVUIDraw::ToFString(AV::UI::FormatVerticalSpeed(O.VerticalSpeed, U)));
	Y += 10.0;
	Row(TEXT("AP"), O.bClosedOrbit ? AVUIDraw::ToFString(AV::UI::FormatDistance(O.ApoapsisAltitude, U)) : FString(TEXT("ESCAPE")), O.bClosedOrbit ? White : Magenta);
	// Below the surface the periapsis is a point inside the planet: say what it means instead.
	Row(TEXT("PE"), O.PeriapsisAltitude < 0.0 ? FString(TEXT("SUBORBITAL")) : AVUIDraw::ToFString(AV::UI::FormatDistance(O.PeriapsisAltitude, U)),
		O.PeriapsisAltitude < 0.0 ? Amber : White);
	Row(TEXT("T AP"), AVUIDraw::ToFString(AV::UI::FormatDuration(O.TimeToApoapsis)));
	Row(TEXT("T PE"), AVUIDraw::ToFString(AV::UI::FormatDuration(O.TimeToPeriapsis)));
	Row(TEXT("PERIOD"), O.bClosedOrbit ? AVUIDraw::ToFString(AV::UI::FormatDuration(O.Period)) : FString(TEXT("--")));
	Row(TEXT("ECC"), FString::Printf(TEXT("%.3f"), O.Eccentricity));
	Row(TEXT("INC"), FString::Printf(TEXT("%.1f°"), O.InclinationDeg));
	Y += 10.0;
	if (!O.NextEvent.IsEmpty())
	{
		const FString What = O.NextEventBody.IsNone() ? O.NextEvent : FString::Printf(TEXT("%s %s"), *O.NextEvent, *FName::NameToDisplayString(O.NextEventBody.ToString(), false));
		P.Text(What.ToUpper(), FVector2D(X, Y), 22.0, Magenta, EAVTextAlign::Left, EAVFont::Bold);
		P.Text(AVUIDraw::ToFString(AV::UI::FormatDuration(O.TimeToNextEvent)), FVector2D(X + W, Y), 25.0, Magenta, EAVTextAlign::Right, EAVFont::Mono);
		Y += 38.0;
	}
	if (O.HeatFlux > 1000.0)
	{
		Row(TEXT("HEAT"), FString::Printf(TEXT("%.0f kW/m²"), O.HeatFlux / 1000.0), O.HeatFlux > 20000.0 ? Amber : White);
	}
}

void SAVMultiFunctionDisplay::PaintNav(const FAVUIPainter& P, const FAVUIModel& M) const
{
	const AV::UI::Units U = M.Settings.UnitSystem;
	if (!M.bHasOrbit)
	{
		P.Text(TEXT("NAV UNAVAILABLE"), FVector2D(440.0, 360.0), 30.0, Amber, EAVTextAlign::Center, EAVFont::Mono);
		return;
	}
	const FAVOrbitalState& O = M.Orbit;
	const double X = 40.0, W = 800.0, Sz = 28.0;
	double Y = 100.0;
	auto Row = [&](const TCHAR* L, const FString& V, const FLinearColor& Col = White) { AVUIDraw::Readout(P, FVector2D(X, Y), W, L, V, Sz, Col); Y += 44.0; };
	Row(TEXT("TARGET"), O.NavTarget.IsNone() ? FString(TEXT("NONE  (N)")) : FName::NameToDisplayString(O.NavTarget.ToString(), false), O.NavTarget.IsNone() ? Grey : Magenta);
	if (!O.NavTarget.IsNone())
	{
		Row(TEXT("DIST"), AVUIDraw::ToFString(AV::UI::FormatDistance(O.NavTargetDistance, U)), Magenta);
	}
	Row(TEXT("AUTOPILOT"), O.AutopilotStatus.IsEmpty() ? FString(TEXT("OFF  (U)")) : O.AutopilotStatus.ToUpper(), O.AutopilotStatus.IsEmpty() ? Grey : Green);
	Row(TEXT("CRUISE"), O.bCruise ? AVUIDraw::ToFString(AV::UI::FormatQuantity(AV::UI::Speed(O.CruiseSpeed, U))) : (O.bCruiseAvailable ? FString(TEXT("READY  (J)")) : FString(TEXT("UNAVAILABLE"))),
		O.bCruise ? Magenta : (O.bCruiseAvailable ? White : Grey));
	Row(TEXT("SURF SPD"), AVUIDraw::ToFString(AV::UI::FormatQuantity(AV::UI::Speed(O.SurfaceSpeed, U))));
	Row(TEXT("ATMOSPHERE"), O.bInAtmosphere ? FString(TEXT("INSIDE")) : (O.AtmosphereTopAltitude > 0.0 ? FString::Printf(TEXT("TOP %s"), *AVUIDraw::ToFString(AV::UI::FormatDistance(O.AtmosphereTopAltitude, U))) : FString(TEXT("NONE"))));
	if (O.bRadioBlackout) { Row(TEXT("COMM"), TEXT("BLACKOUT"), Amber); }

	// Time-warp ladder: physics warps (1-4) white, rails (10+) magenta, the active one lit.
	Y += 20.0;
	P.Text(TEXT("TIME WARP  ( , . )"), FVector2D(X, Y), 22.0, Grey);
	Y += 36.0;
	static const double Levels[] = {1.0, 2.0, 4.0, 10.0, 100.0, 1000.0, 10000.0, 100000.0};
	const int32 NumLevels = static_cast<int32>(UE_ARRAY_COUNT(Levels));
	const double Cell = W / NumLevels;
	for (int32 I = 0; I < NumLevels; ++I)
	{
		const bool bActive = FMath::IsNearlyEqual(O.Warp, Levels[I], Levels[I] * 0.01);
		const bool bRequested = FMath::IsNearlyEqual(O.RequestedWarp, Levels[I], Levels[I] * 0.01);
		const FLinearColor Base = Levels[I] >= 10.0 ? Magenta : White;
		const FVector2D Pos(X + Cell * I + 3.0, Y);
		P.Rect(Pos, FVector2D(Cell - 6.0, 46.0), bActive ? WithAlpha(Base, 0.3f) : WithAlpha(DimGrey, 0.7f));
		P.RectOutline(Pos, FVector2D(Cell - 6.0, 46.0), bActive || bRequested ? Base : Grey, bRequested && !bActive ? 3.0 : 2.0);
		P.Text(AVUIDraw::ToFString(AV::UI::FormatWarp(Levels[I])), Pos + FVector2D((Cell - 6.0) * 0.5, 23.0), 20.0, bActive ? Base : Grey, EAVTextAlign::Center, EAVFont::Mono);
	}
	Y += 66.0;
	if (!O.WarpLimit.IsEmpty())
	{
		P.Text(FString::Printf(TEXT("LIMITED: %s"), *O.WarpLimit.ToUpper()), FVector2D(X, Y), 22.0, Amber, EAVTextAlign::Left, EAVFont::Mono);
	}
	else if (O.bOnRails)
	{
		P.Text(TEXT("ON RAILS"), FVector2D(X, Y), 22.0, Magenta, EAVTextAlign::Left, EAVFont::Mono);
	}
}

void SAVMultiFunctionDisplay::PaintSystems(const FAVUIPainter& P, const FAVUIModel& M) const
{
	const FAVCockpitState& C = M.Cockpit;
	AVUIDraw::Dial(P, FVector2D(150.0, 210.0), 100.0, C.EngineSpool01, TEXT("ENGINE N1"), FString::Printf(TEXT("%d%%"), FMath::RoundToInt(C.EngineSpool01 * 100.0f)), 0.92, 1.01);
	AVUIDraw::Dial(P, FVector2D(420.0, 210.0), 100.0, C.DriveSpool01, TEXT("VAC DRIVE"), C.bDriveArmed ? FString::Printf(TEXT("%d%%"), FMath::RoundToInt(C.DriveSpool01 * 100.0f)) : FString(TEXT("SAFE")));
	AVUIDraw::Dial(P, FVector2D(690.0, 210.0), 100.0, C.Heating01, TEXT("HULL TEMP"), FString::Printf(TEXT("%d%%"), FMath::RoundToInt(C.Heating01 * 100.0f)), 0.4, 0.6);

	const double X = 40.0, W = 380.0, Sz = 26.0;
	double Y = 380.0;
	const FLinearColor FuelCol = C.Fuel01 < 0.05f ? Red : (C.Fuel01 < 0.15f ? Amber : Green);
	P.Text(TEXT("FUEL"), FVector2D(X, Y), 22.0, Grey);
	AVUIDraw::Bar(P, FVector2D(X + 90.0, Y - 12.0), FVector2D(W - 170.0, 24.0), C.Fuel01, FuelCol);
	P.Text(FString::Printf(TEXT("%d%%"), FMath::RoundToInt(C.Fuel01 * 100.0f)), FVector2D(X + W, Y), Sz, FuelCol, EAVTextAlign::Right, EAVFont::Mono);
	Y += 44.0;
	P.Text(TEXT("THROTTLE"), FVector2D(X, Y), 22.0, Grey);
	AVUIDraw::Bar(P, FVector2D(X + 130.0, Y - 12.0), FVector2D(W - 210.0, 24.0), C.Throttle01, White);
	P.Text(FString::Printf(TEXT("%d%%"), FMath::RoundToInt(C.Throttle01 * 100.0f)), FVector2D(X + W, Y), Sz, White, EAVTextAlign::Right, EAVFont::Mono);
	Y += 44.0;
	P.Text(TEXT("RCS"), FVector2D(X, Y), 22.0, Grey);
	AVUIDraw::Bar(P, FVector2D(X + 90.0, Y - 12.0), FVector2D(W - 170.0, 24.0), C.RcsAuthority01, Cyan);
	P.Text(FString::Printf(TEXT("%d%%"), FMath::RoundToInt(C.RcsAuthority01 * 100.0f)), FVector2D(X + W, Y), Sz, Cyan, EAVTextAlign::Right, EAVFont::Mono);
	Y += 44.0;
	AVUIDraw::Readout(P, FVector2D(X, Y), W, TEXT("AIR DENSITY"), FString::Printf(TEXT("%.3f kg/m³"), C.AirDensity), Sz, White);
	Y += 40.0;
	AVUIDraw::Readout(P, FVector2D(X, Y), W, TEXT("MACH"), C.bAirData ? FString::Printf(TEXT("%.2f"), C.Mach) : FString(TEXT("--")), Sz, White);

	// Status lights: green = normal/set, amber = needs attention, grey = off.
	struct FLight { FString Label; FLinearColor Colour; };
	const bool bGearTransit = C.GearExtension01 > 0.01f && C.GearExtension01 < 0.99f;
	const FLight Lights[] = {
		{bGearTransit ? TEXT("GEAR TRANSIT") : (C.bGearDown ? TEXT("GEAR DOWN") : TEXT("GEAR UP")), bGearTransit ? Amber : (C.bGearDown ? Green : Grey)},
		{C.FlapStage == 0 ? TEXT("FLAPS UP") : (C.FlapStage == 1 ? TEXT("FLAPS 1") : TEXT("FLAPS 2")), C.FlapStage > 0 ? Cyan : Grey},
		{C.bEngineOn ? TEXT("ENGINE RUN") : TEXT("ENGINE OFF"), C.bEngineOn ? Green : Amber},
		{C.bParkingBrake ? TEXT("PARK BRAKE") : TEXT("BRAKE REL"), C.bParkingBrake ? Amber : Grey},
		{C.CabinSeal01 > 0.99f ? TEXT("CANOPY SEALED") : TEXT("CANOPY OPEN"), C.CabinSeal01 > 0.99f ? Green : Amber},
		{C.bLandingLight ? TEXT("LDG LIGHT ON") : TEXT("LDG LIGHT OFF"), C.bLandingLight ? Green : Grey},
		{C.bOnGround ? TEXT("WEIGHT ON WHEELS") : TEXT("AIRBORNE"), C.bOnGround ? White : Cyan},
		{FString::Printf(TEXT("FBW %s"), *C.AssistMode), C.AssistMode == TEXT("DIRECT") ? Amber : Green},
	};
	const int32 NumLights = static_cast<int32>(UE_ARRAY_COUNT(Lights));
	for (int32 I = 0; I < NumLights; ++I)
	{
		const FVector2D Pos(480.0, 360.0 + I * 40.0);
		P.Rect(Pos, FVector2D(370.0, 34.0), WithAlpha(DimGrey, 0.8f));
		P.Rect(Pos, FVector2D(8.0, 34.0), Lights[I].Colour);
		P.Text(Lights[I].Label, Pos + FVector2D(22.0, 17.0), 22.0, Lights[I].Colour == Grey ? Grey : White, EAVTextAlign::Left, EAVFont::Mono);
	}
}

// --- Radio head ---------------------------------------------------------------------------------------

void SAVRadioHeadDisplay::PaintContent(const FAVUIPainter& P, const FAVUIModel& M) const
{
	// Key legends along the bottom edge sit above the four keys below the glass; the knob legends
	// sit at the left (power) and right (tune) edges next to the knobs.
	static const double KeyX[4] = {170.0, 390.0, 610.0, 830.0};
	static const TCHAR* KeyText[4] = {TEXT("◀ CH"), TEXT("CH ▶"), TEXT("VOL −"), TEXT("VOL +")};
	for (int32 I = 0; I < 4; ++I)
	{
		const bool bLit = M.LastKey == 10 + I && M.Now - M.LastKeyAt < 0.25;
		P.Text(KeyText[I], FVector2D(KeyX[I], 395.0), 26.0, bLit ? Cyan : Grey, EAVTextAlign::Center, EAVFont::Bold);
	}
	P.Text(TEXT("PWR"), FVector2D(18.0, 212.0), 22.0, Grey, EAVTextAlign::Left, EAVFont::Bold);
	P.Text(TEXT("TUNE"), FVector2D(982.0, 212.0), 22.0, Grey, EAVTextAlign::Right, EAVFont::Bold);
	P.Line(FVector2D(20.0, 360.0), FVector2D(980.0, 360.0), DimGrey, 2.0);

	if (!M.bHasRadio)
	{
		P.Text(TEXT("NO RECEIVER"), FVector2D(500.0, 180.0), 40.0, Amber, EAVTextAlign::Center, EAVFont::Mono);
		return;
	}
	const FAVRadioState& R = M.Radio;
	if (!R.bPower)
	{
		P.Text(TEXT("RADIO OFF"), FVector2D(500.0, 160.0), 44.0, Grey, EAVTextAlign::Center, EAVFont::Mono);
		P.Text(TEXT("press PWR"), FVector2D(500.0, 230.0), 26.0, DimGrey, EAVTextAlign::Center);
		return;
	}
	// Channel number block, name, tagline.
	P.Rect(FVector2D(90.0, 30.0), FVector2D(150.0, 110.0), WithAlpha(Cyan, 0.14f));
	P.RectOutline(FVector2D(90.0, 30.0), FVector2D(150.0, 110.0), Cyan, 2.0);
	P.Text(TEXT("CH"), FVector2D(165.0, 52.0), 22.0, Cyan, EAVTextAlign::Center, EAVFont::Bold);
	P.Text(FString::Printf(TEXT("%d"), R.Channel + 1), FVector2D(165.0, 104.0), 60.0, White, EAVTextAlign::Center, EAVFont::Mono);
	P.Text(R.ChannelName.IsEmpty() ? M.ChannelLabel(R.Channel) : R.ChannelName, FVector2D(270.0, 66.0), 52.0, White, EAVTextAlign::Left, EAVFont::Bold);
	P.Text(R.Tagline, FVector2D(272.0, 124.0), 26.0, Grey, EAVTextAlign::Left);

	// Signal bars (top right) and the tuning reference.
	const int32 Bars = AV::UI::SignalBars(R.Signal01, 5);
	for (int32 I = 0; I < 5; ++I)
	{
		const double H = 14.0 + I * 11.0;
		const FVector2D Pos(800.0 + I * 22.0, 90.0 - H);
		P.Rect(Pos, FVector2D(15.0, H), I < Bars ? (Bars <= 1 ? Amber : Green) : DimGrey);
	}
	P.Text(R.Signal01 < 0.05f ? FString(TEXT("NO SIGNAL")) : FString(TEXT("SIGNAL")), FVector2D(855.0, 112.0), 20.0, R.Signal01 < 0.05f ? Amber : Grey, EAVTextAlign::Center, EAVFont::Mono);
	P.Text(FString::Printf(TEXT("A4 = %.0f Hz"), R.ReferencePitchHz), FVector2D(910.0, 190.0), 28.0, Cyan, EAVTextAlign::Right, EAVFont::Mono);

	// Volume bar with ticks.
	P.Text(TEXT("VOL"), FVector2D(90.0, 270.0), 24.0, Grey, EAVTextAlign::Left, EAVFont::Bold);
	const FVector2D BarPos(160.0, 256.0), BarSize(600.0, 28.0);
	AVUIDraw::Bar(P, BarPos, BarSize, R.Volume, White);
	for (int32 I = 1; I < 10; ++I)
	{
		const double X = BarPos.X + BarSize.X * I / 10.0;
		P.Line(FVector2D(X, BarPos.Y + BarSize.Y), FVector2D(X, BarPos.Y + BarSize.Y + 8.0), Grey, 1.5);
	}
	P.Text(FString::Printf(TEXT("%d"), FMath::RoundToInt(R.Volume * 100.0f)), FVector2D(910.0, 270.0), 30.0, White, EAVTextAlign::Right, EAVFont::Mono);
}
