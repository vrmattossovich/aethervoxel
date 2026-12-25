// Copyright AetherVoxel. All rights reserved.

#include "Widgets/SAVHud.h"
#include "Widgets/SAVGlassDisplays.h"
#include "AVUIModel.h"
#include "AVUIPainter.h"
#include "Pure/AVUIFormat.h"
#include "Widgets/Layout/SBox.h"
#include "Widgets/SOverlay.h"

using namespace AVUIColours;

namespace
{
	const FLinearColor HudWhite(0.95f, 0.97f, 1.0f, 0.92f);
	const FLinearColor HudDim(0.75f, 0.8f, 0.86f, 0.7f);
	const FLinearColor Panel(0.02f, 0.025f, 0.035f, 0.42f);
	const FLinearColor Shadow(0.0f, 0.0f, 0.0f, 0.55f);

	/** Text with a soft drop shadow: legible over a white cloud or black space alike. */
	FVector2D ShadowText(const FAVUIPainter& P, const FString& T, const FVector2D& Pos, double Size, const FLinearColor& C,
		EAVTextAlign Align = EAVTextAlign::Left, EAVFont Font = EAVFont::Regular)
	{
		P.Text(T, Pos + FVector2D(1.5, 2.0), Size, WithAlpha(Shadow, C.A), Align, Font);
		return P.Text(T, Pos, Size, C, Align, Font);
	}

	FLinearColor LevelColour(AV::UI::AlertLevel L)
	{
		return L == AV::UI::AlertLevel::Warning ? Red : (L == AV::UI::AlertLevel::Caution ? Amber : HudWhite);
	}

	/** What the HUD shows depends on where the player is. */
	bool ShowFlightStrip(const FAVUIModel& M) { return M.bPiloting && (M.bChaseView || M.Settings.bFlightHudInCockpit); }
	bool ShowHelmet(const FAVUIModel& M) { return !M.bPiloting; }
}

FVector2D AVHudVirtualSize(const FVector2D& LocalSize, double HudScale)
{
	const double H = 1080.0 / FMath::Max(0.5, HudScale);
	const double Aspect = LocalSize.Y > 1.0 ? LocalSize.X / LocalSize.Y : 16.0 / 9.0;
	return FVector2D(H * Aspect, H);
}

int32 SAVHudCanvas::OnPaint(const FPaintArgs& Args, const FGeometry& AllottedGeometry, const FSlateRect& MyCullingRect,
	FSlateWindowElementList& OutDrawElements, int32 LayerId, const FWidgetStyle& InWidgetStyle, bool bParentEnabled) const
{
	if (!Model.IsValid() || !Model->Settings.bHud || Model->bMenuOpen)
	{
		return LayerId;
	}
	const FAVUIModel& M = *Model;
	const FVector2D V = AVHudVirtualSize(FVector2D(AllottedGeometry.GetLocalSize()), M.Settings.HudScale);
	FAVUIPainter P(AllottedGeometry, OutDrawElements, LayerId, V);
	if (ShowHelmet(M) || ShowFlightStrip(M))
	{
		PaintCompass(P, M, V);
	}
	if (ShowHelmet(M) && M.bHasSuit)
	{
		PaintSuit(P, M, V);
	}
	if (ShowFlightStrip(M))
	{
		PaintFlightStrip(P, M, V);
	}
	if (ShowHelmet(M) || ShowFlightStrip(M))
	{
		PaintAlerts(P, M, V);
	}
	if (!M.bWheelOpen)
	{
		PaintPrompt(P, M, V);
	}
	PaintRadioToast(P, M, V);
	return P.GetLayer();
}

void SAVHudCanvas::PaintCompass(const FAVUIPainter& P, const FAVUIModel& M, const FVector2D& V) const
{
	if (!M.Settings.bCompass || !M.bHasHeading)
	{
		return;
	}
	const double Heading = M.bPiloting ? M.Cockpit.HorizonAttitude.Yaw : M.Heading;
	const double W = 560.0, Y = 46.0, Cx = V.X * 0.5, PxPerDeg = 4.0;
	P.PushClip(FVector2D(Cx - W * 0.5, Y - 30.0), FVector2D(W, 70.0));
	std::vector<AV::UI::TapeTick> Ticks;
	AV::UI::HeadingTapeTicks(Heading, W * 0.5, PxPerDeg, 5.0, 3, Ticks);
	for (const AV::UI::TapeTick& T : Ticks)
	{
		const double X = Cx + T.OffsetPx;
		// Fade towards the ends so the tape dissolves into the view instead of stopping hard.
		const float Fade = static_cast<float>(FMath::Clamp(1.0 - FMath::Abs(T.OffsetPx) / (W * 0.5), 0.0, 1.0));
		const FLinearColor C = WithAlpha(HudWhite, 0.25f + 0.75f * Fade);
		P.Line(FVector2D(X + 1.0, Y + 1.5), FVector2D(X + 1.0, Y + (T.bMajor ? 12.0 : 6.0) + 1.5), WithAlpha(Shadow, Fade), 2.0);
		P.Line(FVector2D(X, Y), FVector2D(X, Y + (T.bMajor ? 12.0 : 6.0)), C, 2.0);
		if (T.bMajor)
		{
			const char* Card = AV::UI::CardinalLabel(T.Value);
			const FString L = Card ? FString(ANSI_TO_TCHAR(Card)) : FString::Printf(TEXT("%d"), FMath::RoundToInt(T.Value));
			ShadowText(P, L, FVector2D(X, Y - 14.0), Card ? 22.0 : 16.0, Card && L == TEXT("N") ? WithAlpha(Amber, C.A) : C, EAVTextAlign::Center,
				Card ? EAVFont::Bold : EAVFont::Regular);
		}
	}
	P.PopClip();
	// Lubber line and readout.
	P.Fill({FVector2D(Cx, Y + 16.0), FVector2D(Cx - 7.0, Y + 28.0), FVector2D(Cx + 7.0, Y + 28.0)}, {HudWhite});
	ShadowText(P, AVUIDraw::ToFString(AV::UI::FormatHeading(Heading)), FVector2D(Cx, Y + 46.0), 22.0, HudWhite, EAVTextAlign::Center, EAVFont::Mono);
	if (M.bHasOrbit && !M.BodyName.IsEmpty() && !M.bPiloting)
	{
		const FString Where = FString::Printf(TEXT("%s  ·  %s"), *M.BodyName.ToUpper(),
			*AVUIDraw::ToFString(AV::UI::FormatDistance(M.Orbit.Altitude, M.Settings.UnitSystem)));
		ShadowText(P, Where, FVector2D(Cx, Y + 74.0), 15.0, HudDim, EAVTextAlign::Center);
	}
}

void SAVHudCanvas::PaintSuit(const FAVUIPainter& P, const FAVUIModel& M, const FVector2D& V) const
{
	const FAVSuitReadout& S = M.Suit;
	const AV::UI::Units U = M.Settings.UnitSystem;
	const FVector2D Origin(48.0, V.Y - 170.0);
	P.Rect(Origin - FVector2D(16.0, 16.0), FVector2D(390.0, 150.0), Panel);

	// O2 ring: arc length = reserve; amber/red as the reserve runs down in unbreathable air.
	const FVector2D C = Origin + FVector2D(56.0, 58.0);
	const FLinearColor O2Col = S.bO2Warning ? Red : (!S.bBreathable && S.O2SecondsRemaining < 300.0f ? Amber : Cyan);
	P.Arc(C, 50.0, 0.0, 360.0, WithAlpha(HudDim, 0.35f), 6.0);
	if (S.O2Fraction > 0.001f)
	{
		P.Arc(C, 50.0, 0.0, 360.0 * FMath::Clamp(S.O2Fraction, 0.0f, 1.0f), O2Col, 6.0);
	}
	ShadowText(P, TEXT("O₂"), C - FVector2D(0.0, 16.0), 16.0, HudDim, EAVTextAlign::Center);
	ShadowText(P, FString::Printf(TEXT("%d%%"), FMath::RoundToInt(S.O2Fraction * 100.0f)), C + FVector2D(0.0, 10.0), 24.0, O2Col, EAVTextAlign::Center, EAVFont::Mono);

	const double X = Origin.X + 130.0, W = 220.0;
	double Y = Origin.Y + 10.0;
	auto Row = [&](const TCHAR* L, const FString& Val, const FLinearColor& Col)
	{
		ShadowText(P, L, FVector2D(X, Y), 15.0, HudDim);
		ShadowText(P, Val, FVector2D(X + W, Y), 20.0, Col, EAVTextAlign::Right, EAVFont::Mono);
		Y += 28.0;
	};
	if (S.bSubmerged)
	{
		// Under water depth matters more than gravity: depth against the suit's rated limit.
		const AV::UI::Quantity D = AV::UI::Altitude(S.DepthM, U);
		const AV::UI::Quantity Lim = AV::UI::Altitude(S.MaxDepthM, U);
		Row(TEXT("DEPTH"), FString::Printf(TEXT("%s / %.0f"), *AVUIDraw::ToFString(AV::UI::FormatQuantity(D, 1)), Lim.Value),
			S.bDepthWarning ? Amber : HudWhite);
	}
	else
	{
		Row(TEXT("GRAVITY"), FString::Printf(TEXT("%.2f g"), S.GravityG), HudWhite);
	}
	Row(TEXT("PRESSURE"), AVUIDraw::ToFString(AV::UI::FormatQuantity(AV::UI::Pressure(S.PressureKPa, U), U == AV::UI::Units::Aviation ? 0 : 1)), HudWhite);
	Row(TEXT("TEMP"), AVUIDraw::ToFString(AV::UI::FormatQuantity(AV::UI::Temperature(S.TemperatureC, U), 0)), S.bTemperatureWarning ? Amber : HudWhite);
	const FString Air = S.bBreathable ? FString(TEXT("BREATHABLE")) : (S.bHelmetSealed
		? FString::Printf(TEXT("SEALED  %s"), *AVUIDraw::ToFString(AV::UI::FormatDuration(S.O2SecondsRemaining)))
		: FString(TEXT("NO AIR")));
	Row(TEXT("AIR"), Air, S.bBreathable ? Green : O2Col);
}

void SAVHudCanvas::PaintFlightStrip(const FAVUIPainter& P, const FAVUIModel& M, const FVector2D& V) const
{
	const FAVCockpitState& C = M.Cockpit;
	const AV::UI::Units U = M.Settings.UnitSystem;
	const FVector2D Size(820.0, 132.0);
	const FVector2D Pos(V.X * 0.5 - Size.X * 0.5, V.Y - Size.Y - 36.0);
	P.Rect(Pos, Size, Panel);

	const AV::UI::Quantity Spd = AV::UI::Speed(C.TrueAirspeed, U);
	const AV::UI::Quantity Alt = AV::UI::Altitude(C.AltitudeASL, U);
	const bool bSlow = C.StallSpeed > 0.0f && C.TrueAirspeed < C.StallSpeed * 1.1f && !C.bOnGround;
	ShadowText(P, TEXT("SPEED"), Pos + FVector2D(28.0, 26.0), 14.0, HudDim);
	ShadowText(P, AVUIDraw::ToFString(AV::UI::Grouped(Spd.Value)), Pos + FVector2D(28.0, 66.0), 44.0, bSlow ? Amber : HudWhite, EAVTextAlign::Left, EAVFont::Mono);
	// Airspeed is the big number; ground speed beside the unit, so a vehicle whose own console leads
	// with ground speed (the saucer in a gas giant's jets: 173 vs 30 km/h) never seems to disagree.
	const AV::UI::Quantity Gs = AV::UI::Speed(C.GroundSpeed, U);
	ShadowText(P, FString::Printf(TEXT("%hs  AIR   GS %s"), Spd.Unit, *AVUIDraw::ToFString(AV::UI::Grouped(Gs.Value))),
		Pos + FVector2D(30.0, 104.0), 14.0, HudDim, EAVTextAlign::Left, EAVFont::Mono);

	ShadowText(P, TEXT("ALTITUDE"), Pos + FVector2D(Size.X - 28.0, 26.0), 14.0, HudDim, EAVTextAlign::Right);
	ShadowText(P, AVUIDraw::ToFString(AV::UI::Grouped(Alt.Value)), Pos + FVector2D(Size.X - 28.0, 66.0), 44.0, HudWhite, EAVTextAlign::Right, EAVFont::Mono);
	ShadowText(P, FString::Printf(TEXT("%hs   %s"), Alt.Unit, *AVUIDraw::ToFString(AV::UI::FormatVerticalSpeed(C.VerticalSpeed, U))),
		Pos + FVector2D(Size.X - 28.0, 104.0), 14.0, HudDim, EAVTextAlign::Right, EAVFont::Mono);

	// Centre: heading, attitude numbers and a small horizon line.
	const FVector2D Mid = Pos + FVector2D(Size.X * 0.5, 0.0);
	const double Roll = C.HorizonAttitude.Roll;
	const double Pitch = C.HorizonAttitude.Pitch;
	const FVector2D HC = Mid + FVector2D(0.0, 62.0);
	const AV::UI::Vec2 L = AV::UI::AttitudePoint(-70.0, 0.0, FMath::Clamp(Pitch, -10.0, 10.0), Roll, 2.0);
	const AV::UI::Vec2 R = AV::UI::AttitudePoint(70.0, 0.0, FMath::Clamp(Pitch, -10.0, 10.0), Roll, 2.0);
	P.Line(HC + FVector2D(L.X, L.Y), HC + FVector2D(R.X, R.Y), WithAlpha(SkyHorizon, 0.9f), 3.0);
	P.Line(HC - FVector2D(26.0, 0.0), HC - FVector2D(8.0, 0.0), Amber, 3.0);
	P.Line(HC + FVector2D(8.0, 0.0), HC + FVector2D(26.0, 0.0), Amber, 3.0);
	ShadowText(P, FString::Printf(TEXT("HDG %s   PITCH %+.0f°   BANK %+.0f°"), *AVUIDraw::ToFString(AV::UI::FormatHeading(C.HorizonAttitude.Yaw)), Pitch, Roll),
		Mid + FVector2D(0.0, 24.0), 15.0, HudWhite, EAVTextAlign::Center, EAVFont::Mono);
	// Only what this vehicle has (no FLAP on a saucer).
	TArray<FString> Parts;
	Parts.Add(FString::Printf(TEXT("%s %d%%"), C.bHasEngine ? TEXT("THR") : TEXT("LIFT"), FMath::RoundToInt(C.Throttle01 * 100.0f)));
	if (C.bHasGear)
	{
		Parts.Add(C.bGearDown ? TEXT("GEAR DN") : TEXT("GEAR UP"));
	}
	if (C.MaxFlapStage > 0)
	{
		Parts.Add(FString::Printf(TEXT("FLAP %d"), C.FlapStage));
	}
	if (!C.AssistMode.IsEmpty())
	{
		Parts.Add(C.AssistMode);
	}
	const FString Config = FString::Join(Parts, TEXT("   "));
	ShadowText(P, Config, Mid + FVector2D(0.0, 102.0), 14.0, HudDim, EAVTextAlign::Center, EAVFont::Mono);
	if (M.bHasOrbit && !M.Orbit.bInAtmosphere)
	{
		const FString Orbit = M.Orbit.bClosedOrbit
			? FString::Printf(TEXT("AP %s   PE %s"), *AVUIDraw::ToFString(AV::UI::FormatDistance(M.Orbit.ApoapsisAltitude, U)), *AVUIDraw::ToFString(AV::UI::FormatDistance(M.Orbit.PeriapsisAltitude, U)))
			: FString::Printf(TEXT("ESCAPE   PE %s"), *AVUIDraw::ToFString(AV::UI::FormatDistance(M.Orbit.PeriapsisAltitude, U)));
		ShadowText(P, Orbit, Pos + FVector2D(Size.X * 0.5, -18.0), 16.0, Cyan, EAVTextAlign::Center, EAVFont::Mono);
	}
}

void SAVHudCanvas::PaintAlerts(const FAVUIPainter& P, const FAVUIModel& M, const FVector2D& V) const
{
	double Y = 150.0;
	int32 Shown = 0;
	for (const AV::UI::Alert& A : M.Alerts)
	{
		if (Shown >= 3)
		{
			break;
		}
		// Warnings pulse by flashing the plate behind the text red (0.22 s of every 0.6 s); the text
		// itself stays at full strength. Blinking the text off hid a warning for a third of the time
		// (Kanpeki round 7), and dimming it to 60% turned the red into a washed-out pink over a bright
		// sky, which a glance (and the self-test, 0.28% red on a 2026-12-25 playtest) could miss.
		const bool bWarning = A.Level == AV::UI::AlertLevel::Warning;
		const bool bFlash = bWarning && FMath::Fmod(M.Now, 0.6) >= 0.38;
		const FLinearColor C = LevelColour(A.Level);
		const FString T = AVUIDraw::ToFString(A.Text);
		const double Size = bWarning ? 30.0 : 20.0;
		if (bWarning)
		{
			const FVector2D Sz = P.Measure(T, Size, EAVFont::Bold);
			const FVector2D PlatePos(V.X * 0.5 - Sz.X * 0.5 - 16.0, Y - Sz.Y * 0.5 - 6.0);
			const FVector2D PlateSize(Sz.X + 32.0, Sz.Y + 12.0);
			P.Rect(PlatePos, PlateSize, WithAlpha(Black, 0.55f));
			if (bFlash)
			{
				P.Rect(PlatePos, PlateSize, WithAlpha(Red, 0.30f));
				P.RectOutline(PlatePos, PlateSize, Red, 2.0);
			}
		}
		ShadowText(P, T, FVector2D(V.X * 0.5, Y), Size, C, EAVTextAlign::Center, EAVFont::Bold);
		Y += Size + 16.0;
		++Shown;
	}
}

void SAVHudCanvas::PaintPrompt(const FAVUIPainter& P, const FAVUIModel& M, const FVector2D& V) const
{
	if (M.Prompt.IsEmpty())
	{
		return;
	}
	const FVector2D C(V.X * 0.5, V.Y * 0.5 + 64.0);
	const FString Key = M.PromptKey.IsEmpty() ? FString(TEXT("E")) : M.PromptKey.ToString();
	const FVector2D KeySz = P.Measure(Key, 18.0, EAVFont::Bold);
	const double KeyW = FMath::Max(34.0, KeySz.X + 16.0);
	const FString Text = M.Prompt.ToString();
	const FVector2D TextSz = P.Measure(Text, 20.0);
	const double Total = KeyW + 12.0 + TextSz.X;
	const FVector2D KeyPos(C.X - Total * 0.5, C.Y - 17.0);
	P.Rect(KeyPos, FVector2D(KeyW, 34.0), WithAlpha(Black, 0.4f));
	P.RectOutline(KeyPos, FVector2D(KeyW, 34.0), HudWhite, 2.0);
	P.Text(Key, KeyPos + FVector2D(KeyW * 0.5, 17.0), 18.0, HudWhite, EAVTextAlign::Center, EAVFont::Bold);
	ShadowText(P, Text, FVector2D(KeyPos.X + KeyW + 12.0, C.Y), 20.0, HudWhite);
	if (M.bPromptHold && M.PromptHold > 0.0f)
	{
		AVUIDraw::Bar(P, FVector2D(KeyPos.X, C.Y + 24.0), FVector2D(Total, 5.0), M.PromptHold, Cyan);
	}
	// Small centre dot: you are pointing at something usable.
	P.Disc(FVector2D(V.X * 0.5, V.Y * 0.5), 3.0, HudWhite, 12);
}

void SAVHudCanvas::PaintRadioToast(const FAVUIPainter& P, const FAVUIModel& M, const FVector2D& V) const
{
	if (!M.bHasRadio || !M.Settings.bRadioToast || M.bWheelOpen)
	{
		return;
	}
	const double A = AV::UI::ToastAlpha(M.Now, M.RadioChangedAt, 3.5, 0.9);
	if (A <= 0.0)
	{
		return;
	}
	const FAVRadioState& R = M.Radio;
	const FVector2D Size(400.0, 104.0);
	const FVector2D Pos(V.X - Size.X - 40.0, 40.0);
	const float Alpha = static_cast<float>(A);
	P.Rect(Pos, Size, WithAlpha(Panel, Alpha));
	P.Rect(Pos, FVector2D(4.0, Size.Y), WithAlpha(Cyan, Alpha));
	if (!R.bPower)
	{
		ShadowText(P, TEXT("RADIO OFF"), Pos + FVector2D(24.0, Size.Y * 0.5), 24.0, WithAlpha(HudDim, Alpha), EAVTextAlign::Left, EAVFont::Bold);
		return;
	}
	ShadowText(P, FString::Printf(TEXT("CH %d"), R.Channel + 1), Pos + FVector2D(24.0, 26.0), 15.0, WithAlpha(Cyan, Alpha), EAVTextAlign::Left, EAVFont::Mono);
	ShadowText(P, FString::Printf(TEXT("%.0f Hz"), R.ReferencePitchHz), Pos + FVector2D(Size.X - 20.0, 26.0), 15.0, WithAlpha(Cyan, Alpha), EAVTextAlign::Right, EAVFont::Mono);
	ShadowText(P, R.ChannelName, Pos + FVector2D(24.0, 54.0), 26.0, WithAlpha(HudWhite, Alpha), EAVTextAlign::Left, EAVFont::Bold);
	ShadowText(P, R.Tagline, Pos + FVector2D(24.0, 82.0), 14.0, WithAlpha(HudDim, Alpha));
	// Volume as a thin line along the bottom edge.
	P.Rect(Pos + FVector2D(4.0, Size.Y - 4.0), FVector2D((Size.X - 4.0) * R.Volume, 4.0), WithAlpha(HudWhite, 0.8f * Alpha));
}

// --- Radio wheel ------------------------------------------------------------------------------------

int32 SAVRadioWheel::OnPaint(const FPaintArgs& Args, const FGeometry& AllottedGeometry, const FSlateRect& MyCullingRect,
	FSlateWindowElementList& OutDrawElements, int32 LayerId, const FWidgetStyle& InWidgetStyle, bool bParentEnabled) const
{
	if (!Model.IsValid() || !Model->bWheelOpen || !Model->bHasRadio)
	{
		return LayerId;
	}
	const FAVUIModel& M = *Model;
	const FVector2D V = AVHudVirtualSize(FVector2D(AllottedGeometry.GetLocalSize()), M.Settings.HudScale);
	FAVUIPainter P(AllottedGeometry, OutDrawElements, LayerId, V);
	P.Alpha = static_cast<float>(FMath::Clamp((M.Now - M.WheelOpenedAt) / 0.12, 0.0, 1.0));
	const FVector2D C = V * 0.5;
	const int32 N = M.NumWheelSectors();
	if (N <= 0)
	{
		return LayerId;
	}
	const double R0 = 120.0, R1 = 300.0, Span = 360.0 / N, Gap = 1.2;
	P.Disc(C, R1 + 30.0, WithAlpha(Black, 0.35f), 96);
	for (int32 S = 0; S < N; ++S)
	{
		const double A = AV::UI::WheelSectorCenterDeg(S, N);
		const bool bSel = S == M.WheelSelection;
		const bool bCurrent = M.IsPowerSector(S) ? false : (M.Radio.bPower && S == M.Radio.Channel);
		const FLinearColor Fill = bSel ? WithAlpha(Cyan, 0.35f) : WithAlpha(FLinearColor(0.05f, 0.06f, 0.08f), 0.72f);
		P.Sector(C, R0, bSel ? R1 + 12.0 : R1, A - Span * 0.5 + Gap, A + Span * 0.5 - Gap, Fill);
		if (bCurrent)
		{
			P.Arc(C, R1 - 6.0, A - Span * 0.5 + Gap * 2.0, A + Span * 0.5 - Gap * 2.0, Cyan, 4.0);
		}
		const FVector2D LabelPos = FAVUIPainter::Polar(C, (R0 + R1) * 0.5, A);
		P.Line(FAVUIPainter::Polar(C, R0, A - Span * 0.5), FAVUIPainter::Polar(C, R1, A - Span * 0.5), WithAlpha(HudDim, 0.35f), 1.5);
		if (M.IsPowerSector(S))
		{
			P.Text(M.Radio.bPower ? TEXT("POWER OFF") : TEXT("POWER ON"), LabelPos, 18.0, bSel ? HudWhite : HudDim, EAVTextAlign::Center, EAVFont::Bold);
		}
		else
		{
			P.Text(FString::Printf(TEXT("CH %d"), S + 1), LabelPos - FVector2D(0.0, 16.0), 14.0, bSel ? Cyan : HudDim, EAVTextAlign::Center, EAVFont::Mono);
			P.Text(M.ChannelLabel(S), LabelPos + FVector2D(0.0, 8.0), 19.0, bSel ? HudWhite : HudDim, EAVTextAlign::Center, EAVFont::Bold);
		}
	}
	// Centre: what releasing will do.
	P.Disc(C, R0 - 8.0, WithAlpha(Black, 0.55f), 64);
	if (M.WheelSelection >= 0 && !M.IsPowerSector(M.WheelSelection))
	{
		const FString Tagline = M.ChannelTaglines.IsValidIndex(M.WheelSelection) ? M.ChannelTaglines[M.WheelSelection] : FString();
		P.Text(TEXT("TUNE"), C - FVector2D(0.0, 34.0), 14.0, Cyan, EAVTextAlign::Center, EAVFont::Bold);
		P.Text(M.ChannelLabel(M.WheelSelection), C - FVector2D(0.0, 6.0), 20.0, HudWhite, EAVTextAlign::Center, EAVFont::Bold);
		if (!Tagline.IsEmpty())
		{
			P.Text(Tagline.Len() > 26 ? Tagline.Left(25) + TEXT("…") : Tagline, C + FVector2D(0.0, 22.0), 11.0, HudDim, EAVTextAlign::Center);
		}
	}
	else
	{
		P.Text(M.Radio.bPower ? M.Radio.ChannelName : FString(TEXT("OFF")), C - FVector2D(0.0, 10.0), 20.0, HudWhite, EAVTextAlign::Center, EAVFont::Bold);
		P.Text(FString::Printf(TEXT("VOL %d"), FMath::RoundToInt(M.Radio.Volume * 100.0f)), C + FVector2D(0.0, 18.0), 14.0, HudDim, EAVTextAlign::Center, EAVFont::Mono);
	}
	// Pointer.
	const double Pr = FMath::Sqrt(M.WheelPointer.X * M.WheelPointer.X + M.WheelPointer.Y * M.WheelPointer.Y);
	if (Pr > 1.0)
	{
		const FVector2D Dir(M.WheelPointer.X / Pr, M.WheelPointer.Y / Pr);
		const double Reach = R0 - 16.0;
		P.Disc(C + Dir * Reach, 5.0, Cyan, 12);
	}
	P.Text(TEXT("release to tune   ·   wheel: volume   ·   Esc: cancel"), C + FVector2D(0.0, R1 + 56.0), 15.0, HudDim, EAVTextAlign::Center);
	return P.GetLayer();
}

// --- Root -------------------------------------------------------------------------------------------

void SAVHudRoot::Construct(const FArguments& InArgs)
{
	Model = InArgs._Model;
	SetVisibility(EVisibility::SelfHitTestInvisible);
	ChildSlot
	[
		SNew(SOverlay)
		+ SOverlay::Slot()
		[
			SNew(SAVHudCanvas).Model(Model).Visibility(EVisibility::HitTestInvisible)
		]
		+ SOverlay::Slot()
		[
			SNew(SAVRadioWheel).Model(Model).Visibility(EVisibility::HitTestInvisible)
		]
		+ SOverlay::Slot()
		[
			SAssignNew(MenuSlot, SBox).Visibility(EVisibility::SelfHitTestInvisible)
		]
	];
}

void SAVHudRoot::SetMenu(TSharedPtr<SWidget> InMenu)
{
	Menu = InMenu;
	MenuSlot->SetContent(InMenu.IsValid() ? InMenu.ToSharedRef() : SNullWidget::NullWidget);
}
