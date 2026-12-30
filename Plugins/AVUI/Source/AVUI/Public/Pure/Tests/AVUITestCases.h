// Copyright AetherVoxel. All rights reserved.
//
// AVUITestCases.h — WS8 instrument, formatting, alerting and settings tests.
//
// Written once, run by two harnesses (same pattern as the other plugins):
//   * Plugins/AVUI/Tests (plain C++, CI and Kanpeki, no Unreal)
//   * AetherVoxel.UI.Math automation test inside the editor

#pragma once

#include "Pure/AVUIMath.h"
#include "Pure/AVUIFormat.h"
#include "Pure/AVUIAlerts.h"
#include "Pure/AVUISettingsModel.h"
#include "Pure/Tests/AVCoreTestCases.h" // AV::Tests::Reporter

#include <cmath>
#include <string>
#include <vector>

namespace AV::Tests::UI
{
	using namespace AV::UI;

	inline bool HasAlert(const std::vector<Alert>& L, const char* Text)
	{
		for (const Alert& A : L) { if (A.Text == Text) { return true; } }
		return false;
	}

	inline void Angles(Reporter& R)
	{
		R.Near("Wrap360(-10) = 350", std::fabs(Wrap360(-10.0) - 350.0), 1e-12);
		R.Near("Wrap360(720) = 0", std::fabs(Wrap360(720.0)), 1e-12);
		R.Near("AngleDiff(10, 350) = +20", std::fabs(AngleDiff(10.0, 350.0) - 20.0), 1e-12);
		R.Near("AngleDiff(350, 10) = -20", std::fabs(AngleDiff(350.0, 10.0) + 20.0), 1e-12);
		R.Near("Approach: one time constant covers 63%", std::fabs(Approach(0.0, 1.0, 0.5, 0.5) - (1.0 - std::exp(-1.0))), 1e-12);
		double A = 0.0;
		for (int I = 0; I < 120; ++I) { A = Approach(A, 1.0, 1.0 / 120.0, 0.2); }
		double B = 0.0;
		for (int I = 0; I < 30; ++I) { B = Approach(B, 1.0, 1.0 / 30.0, 0.2); }
		R.Near("Approach is frame-rate independent (120 vs 30 fps)", std::fabs(A - B), 1e-9);
	}

	inline void Tapes(Reporter& R)
	{
		std::vector<TapeTick> T;
		VerticalTapeTicks(100.0, 100.0, 2.0, 10.0, 5, 0.0, T);
		// 100 +- 50 units -> 50..150 in steps of 10 = 11 ticks
		R.True("Vertical tape: 11 ticks over +-50 units", T.size() == 11);
		bool bOrder = true, bMajor = true;
		for (const TapeTick& K : T)
		{
			if (std::fabs(K.OffsetPx - (-(K.Value - 100.0) * 2.0)) > 1e-9) { bOrder = false; }
			const bool bShouldMajor = std::fmod(K.Value, 50.0) == 0.0;
			if (K.bMajor != bShouldMajor) { bMajor = false; }
		}
		R.True("Vertical tape: larger values above the centre", bOrder && T.front().Value == 50.0 && T.front().OffsetPx > 0.0);
		R.True("Vertical tape: every 5th tick is major", bMajor);
		VerticalTapeTicks(5.0, 100.0, 2.0, 10.0, 5, 0.0, T);
		R.True("Speed tape: no negative airspeed ticks", !T.empty() && T.front().Value >= 0.0);
		R.Near("Tape offset of centre is 0", std::fabs(VerticalTapeOffset(123.0, 123.0, 3.0)), 1e-12);

		HeadingTapeTicks(355.0, 50.0, 2.0, 5.0, 2, T);
		bool bWrapOk = true, bSawNorth = false;
		for (const TapeTick& K : T)
		{
			if (K.Value < 0.0 || K.Value >= 360.0) { bWrapOk = false; }
			if (K.Value == 0.0) { bSawNorth = true; if (std::fabs(K.OffsetPx - 10.0) > 1e-9) { bWrapOk = false; } }
		}
		R.True("Heading tape wraps through north (000 is 5 deg right of 355)", bWrapOk && bSawNorth);
		R.True("Cardinal labels", std::string(CardinalLabel(0.0)) == "N" && std::string(CardinalLabel(270.0)) == "W" && CardinalLabel(10.0) == nullptr);
	}

	inline void Attitude(Reporter& R)
	{
		const double Px = 8.0;
		Vec2 P = AttitudePoint(0.0, 0.0, 10.0, 0.0, Px);
		R.Near("Nose up 10: horizon 80 px below centre", std::fabs(P.Y - 80.0) + std::fabs(P.X), 1e-9);
		P = AttitudePoint(100.0, 0.0, 0.0, 30.0, Px);
		R.True("Right bank: right end of the horizon rises", P.Y < 0.0 && P.X > 0.0);
		R.Near("Right bank 30: rise = 100 sin 30", std::fabs(P.Y + 50.0), 1e-9);
		P = AttitudePoint(100.0, 0.0, 0.0, 90.0, Px);
		R.Near("Bank 90: horizon vertical", std::fabs(P.X) + std::fabs(P.Y + 100.0), 1e-9);
		P = AttitudePoint(0.0, 20.0, 0.0, 0.0, Px);
		R.Near("Pitch line +20 sits 160 px above centre in level flight", std::fabs(P.Y + 160.0), 1e-9);
		std::vector<double> L;
		PitchLadderLines(0.0, 25.0, 5.0, L);
		R.True("Pitch ladder: +-5..+-25 (no zero line) = 10 lines", L.size() == 10);
		PitchLadderLines(85.0, 20.0, 10.0, L);
		bool bInRange = true;
		for (double V : L) { if (V > 90.0) { bInRange = false; } }
		R.True("Pitch ladder stops at 90", bInRange && !L.empty());
	}

	inline void Vsi(Reporter& R)
	{
		R.Near("VSI: zero at zero", std::fabs(VsiDeflection(0.0, 30.0)), 1e-12);
		R.Near("VSI: odd", std::fabs(VsiDeflection(7.0, 30.0) + VsiDeflection(-7.0, 30.0)), 1e-12);
		R.Near("VSI: full scale = 1", std::fabs(VsiDeflection(30.0, 30.0) - 1.0), 1e-12);
		R.Near("VSI: saturates past full scale", std::fabs(VsiDeflection(300.0, 30.0) - 1.0), 1e-12);
		R.True("VSI: monotonic, expanded near zero",
			VsiDeflection(1.0, 30.0) < VsiDeflection(2.0, 30.0) && VsiDeflection(2.0, 30.0) > 2.0 * 2.0 / 30.0);
	}

	inline void Heading(Reporter& R)
	{
		// AV::Geo compass: up = +X, north = the -Z pole, east = +longitude = +Y here (the spin direction).
		const DVec3 Equator{500000.0, 0.0, 0.0};
		R.Near("Heading north (-Z) = 0", std::fabs(HeadingDeg(Equator, {0.0, 0.0, -1.0})), 1e-9);
		R.Near("Heading east (+longitude, +Y) = 90", std::fabs(HeadingDeg(Equator, {0.0, 1.0, 0.0}) - 90.0), 1e-9);
		R.Near("Heading south (+Z) = 180", std::fabs(HeadingDeg(Equator, {0.0, 0.0, 1.0}) - 180.0), 1e-9);
		R.Near("Heading west = 270", std::fabs(HeadingDeg(Equator, {0.0, -1.0, 0.0}) - 270.0), 1e-9);
		R.Near("Heading ignores the vertical part", std::fabs(HeadingDeg(Equator, {5.0, 1.0, -1.0}) - 45.0), 1e-9);
		// Regression (Kanpeki water tests, 2026-12): east must be +longitude, not Up x (+Z) (west).
		{
			const double Lat = 0.6, Lon = 2.0, Rad = 500000.0;
			const DVec3 P{Rad * std::cos(Lat) * std::cos(Lon), Rad * std::cos(Lat) * std::sin(Lon), -Rad * std::sin(Lat)};
			const DVec3 Toward = DVec3{-std::sin(Lon), std::cos(Lon), 0.0}; // d(position)/d(longitude)
			R.Near("Heading towards increasing longitude = 90 at 34 deg N", std::fabs(HeadingDeg(P, Toward) - 90.0), 1e-9);
			const DVec3 Up = P.Normalized();
			const DVec3 Fwd{0.0, 0.0, -1.0};
			const DVec3 F = (Fwd - Up * Dot(Fwd, Up)).Normalized();
			const DVec3 Right = Cross(Up, F); // Unreal: body Y = Z x X
			R.Near("Heading: the right hand is 90 deg clockwise of the nose", std::fabs(Wrap360(HeadingDeg(P, Right) - HeadingDeg(P, F)) - 90.0), 1e-9);
		}
		const DVec3 Pole{0.0, 0.0, 500000.0};
		const double H = HeadingDeg(Pole, {1.0, 0.0, 0.0});
		R.True("Heading at the pole stays finite", std::isfinite(H));
		R.Near("Elevation straight up = 90", std::fabs(ElevationDeg(Equator, {1.0, 0.0, 0.0}) - 90.0), 1e-9);
	}

	inline void Orbits(Reporter& R)
	{
		const double Rb = 500000.0;
		OrbitPlot P = FitOrbit(100000.0, 100000.0, Rb, 400.0, 300.0, 10.0);
		R.True("Circular orbit: valid, closed, e = 0", P.bValid && P.bClosed && P.Eccentricity < 1e-12);
		R.Near("Circular orbit: a = R + h", std::fabs(P.SemiMajor - 600000.0), 1e-6);
		R.Near("Circular orbit fits the shorter side", std::fabs(P.PxPerMetre * 2.0 * 600000.0 - 280.0), 1e-6);
		P = FitOrbit(50000.0, 950000.0, Rb, 400.0, 300.0, 10.0);
		R.Near("Ellipse: e = (ra - rp) / (ra + rp)", std::fabs(P.Eccentricity - (1450000.0 - 550000.0) / 2000000.0), 1e-12);
		const Vec2 Peri = OrbitPoint(P, 0.0);
		const Vec2 Apo = OrbitPoint(P, AV::Pi);
		R.Near("Ellipse: periapsis radius", std::fabs(Peri.X - 550000.0), 1e-6);
		R.Near("Ellipse: apoapsis radius", std::fabs(-Apo.X - 1450000.0), 1e-6);
		R.True("Ellipse fits the box", P.PxPerMetre * 2.0 * P.SemiMajor <= 380.0 + 1e-6 && P.PxPerMetre * 2.0 * P.SemiMinor <= 280.0 + 1e-6);
		const double NuUp = TrueAnomalyAtRadius(P, 1000000.0, true);
		const Vec2 Q = OrbitPoint(P, NuUp);
		R.Near("True anomaly from radius lands on that radius", std::fabs(std::sqrt(Q.X * Q.X + Q.Y * Q.Y) - 1000000.0), 1e-3);
		R.True("True anomaly: ascending in (0, pi), descending in (pi, 2pi)", NuUp > 0.0 && NuUp < AV::Pi
			&& TrueAnomalyAtRadius(P, 1000000.0, false) > AV::Pi);
		R.Near("True anomaly clamps past apoapsis", std::fabs(TrueAnomalyAtRadius(P, 1460000.0, true) - AV::Pi), 1e-9);
		P = FitOrbit(20000.0, -1.0, Rb, 400.0, 300.0, 10.0);
		R.True("Escape: valid, open", P.bValid && !P.bClosed && P.PxPerMetre > 0.0);
		P = FitOrbit(-600000.0, 100.0, Rb, 400.0, 300.0, 10.0);
		R.True("Degenerate orbit through the centre is still drawable or rejected cleanly", std::isfinite(P.PxPerMetre));
	}

	inline void Wheel(Reporter& R)
	{
		R.True("Wheel: up selects sector 0", WheelSector(0.0, -50.0, 5, 10.0) == 0);
		R.True("Wheel: dead zone selects nothing", WheelSector(2.0, 2.0, 5, 10.0) == -1);
		R.True("Wheel: right of 4 sectors = 1 (clockwise)", WheelSector(50.0, 0.0, 4, 10.0) == 1);
		R.True("Wheel: down of 4 = 2, left = 3", WheelSector(0.0, 50.0, 4, 10.0) == 2 && WheelSector(-50.0, 0.0, 4, 10.0) == 3);
		R.True("Wheel: just left of up stays in sector 0", WheelSector(-5.0, -50.0, 4, 10.0) == 0);
		bool bAll = true;
		for (int N = 1; N <= 8; ++N)
		{
			for (int S = 0; S < N; ++S)
			{
				const double A = WheelSectorCenterDeg(S, N) * DegToRad;
				if (WheelSector(std::sin(A) * 80.0, -std::cos(A) * 80.0, N, 10.0) != S) { bAll = false; }
			}
		}
		R.True("Wheel: every sector centre maps back to its sector (1..8 sectors)", bAll);
		WheelPointer W;
		W.Add(300.0, 400.0, 100.0);
		R.Near("Wheel pointer clamps to its radius", std::fabs(std::sqrt(W.X * W.X + W.Y * W.Y) - 100.0), 1e-9);
		R.True("Signal bars", SignalBars(0.0, 5) == 0 && SignalBars(0.01, 5) == 1 && SignalBars(1.0, 5) == 5 && SignalBars(0.5, 5) == 3);
		R.Near("Toast: full during hold", std::fabs(ToastAlpha(2.0, 0.0, 3.0, 1.0) - 1.0), 1e-12);
		R.Near("Toast: half way through the fade", std::fabs(ToastAlpha(3.5, 0.0, 3.0, 1.0) - 0.5), 1e-12);
		R.Near("Toast: gone after", std::fabs(ToastAlpha(9.0, 0.0, 3.0, 1.0)), 1e-12);
	}

	inline void Formatting(Reporter& R)
	{
		R.True("Grouped 1234567 -> 1,234,567", Grouped(1234567.0) == "1,234,567");
		R.True("Grouped -1234 -> -1,234", Grouped(-1234.0) == "-1,234");
		R.True("Grouped -0.3 -> 0", Grouped(-0.3) == "0");
		R.True("Grouped 999 -> 999", Grouped(999.0) == "999");
		R.Near("100 m/s = 194.38 kt", std::fabs(Speed(100.0, Units::Aviation).Value - 194.384), 1e-3);
		R.Near("100 m/s = 360 km/h", std::fabs(Speed(100.0, Units::Metric).Value - 360.0), 1e-9);
		R.Near("1000 m = 3280.84 ft", std::fabs(Altitude(1000.0, Units::Aviation).Value - 3280.8399), 1e-3);
		R.True("V/S metric", FormatVerticalSpeed(4.24, Units::Metric) == "+4.2 m/s" && FormatVerticalSpeed(-0.01, Units::Metric) == "+0.0 m/s");
		R.True("V/S aviation rounds to 10 ft/min", FormatVerticalSpeed(-5.08, Units::Aviation) == "-1,000 ft/min");
		R.True("Distance metric 850 m", FormatDistance(850.0, Units::Metric) == "850 m");
		R.True("Distance metric 12.4 km", FormatDistance(12400.0, Units::Metric) == "12.4 km");
		R.True("Distance metric 1,204 km", FormatDistance(1204000.0, Units::Metric) == "1,204 km");
		R.True("Distance metric 38.2 Mm", FormatDistance(38200000.0, Units::Metric) == "38.2 Mm");
		R.True("Distance aviation short -> ft", FormatDistance(100.0, Units::Aviation) == "328 ft");
		R.True("Distance aviation 1.0 NM", FormatDistance(1852.0, Units::Aviation) == "1.0 NM");
		R.True("Duration 42 s", FormatDuration(42.7) == "42 s");
		R.True("Duration 12:05", FormatDuration(725.0) == "12:05");
		R.True("Duration 3:12:05", FormatDuration(11525.0) == "3:12:05");
		R.True("Duration 2d 03:12", FormatDuration(2.0 * 86400.0 + 3.0 * 3600.0 + 12.0 * 60.0) == "2d 03:12");
		R.True("Duration negative -> --", FormatDuration(-1.0) == "--");
		R.True("Warp 1,000x and 0.5x", FormatWarp(1000.0) == "1,000x" && FormatWarp(0.5) == "0.5x" && FormatWarp(1.0) == "1x");
		R.True("Heading 359.6 -> 000, 5 -> 005", FormatHeading(359.6) == "000" && FormatHeading(5.0) == "005" && FormatHeading(-90.0) == "270");
		R.True("Clock half a day -> 12:00", FormatClock(43200.0, 86400.0) == "12:00" && FormatClock(-60.0, 86400.0) == "23:59");
		R.Near("Temperature 100 C = 212 F", std::fabs(Temperature(100.0, Units::Imperial).Value - 212.0), 1e-9);
		R.Near("Pressure 101.325 kPa = 1013.25 hPa", std::fabs(Pressure(101.325, Units::Aviation).Value - 1013.25), 1e-9);
	}

	inline void HazardAlerts(Reporter& R)
	{
		AlertInputs In;
		In.HazardName = "HABOOB";
		In.bHazardApproaching = true;
		In.HazardSeconds = 150.0;
		std::vector<Alert> L = EvaluateAlerts(In);
		R.True("Hazard alerts: approaching haboob is a caution with a countdown", HasAlert(L, "HABOOB IN 2 MIN") && L.front().Level == AlertLevel::Caution);
		In.bHazardApproaching = false;
		In.HazardSeverity = 0.3;
		L = EvaluateAlerts(In);
		R.True("Hazard alerts: mild event in progress is a caution", HasAlert(L, "HABOOB") && !AnyAtLeast(L, AlertLevel::Warning));
		In.HazardSeverity = 0.8;
		R.True("Hazard alerts: severe event in progress is a warning", AnyAtLeast(EvaluateAlerts(In), AlertLevel::Warning));
		In.HazardName.clear();
		In.RadiationMsvPerHour = 5.0;
		R.True("Hazard alerts: radiation caution outside", HasAlert(EvaluateAlerts(In), "RADIATION"));
		In.bShielded = true;
		R.True("Hazard alerts: a sealed cabin shields it", !HasAlert(EvaluateAlerts(In), "RADIATION"));
		In.bShielded = false;
		In.RadiationMsvPerHour = 50.0;
		R.True("Hazard alerts: storm-level radiation is a warning", AnyAtLeast(EvaluateAlerts(In), AlertLevel::Warning));
	}

	inline void Alerts(Reporter& R)
	{
		AlertInputs In;
		R.True("Alerts: nothing on foot in a calm world", EvaluateAlerts(In).empty());

		In.bPiloting = true;
		In.bOnGround = false;
		In.AglM = 120.0;
		In.VerticalSpeed = -4.0;
		In.bGearDown = false;
		std::vector<Alert> L = EvaluateAlerts(In);
		R.True("Alerts: GEAR when descending low with the gear up", HasAlert(L, "GEAR"));
		In.VerticalSpeed = 3.0;
		R.True("Alerts: no GEAR on a climb-out", !HasAlert(EvaluateAlerts(In), "GEAR"));
		In.VerticalSpeed = -4.0;
		In.bGearDown = true;
		R.True("Alerts: no GEAR with the gear down", !HasAlert(EvaluateAlerts(In), "GEAR"));

		In.AglM = 200.0;
		In.VerticalSpeed = -40.0;
		L = EvaluateAlerts(In);
		R.True("Alerts: PULL UP at 5 s to impact", HasAlert(L, "PULL UP") && L.front().Level == AlertLevel::Warning);
		In.VerticalSpeed = -10.0;
		R.True("Alerts: no PULL UP at 20 s to impact", !HasAlert(EvaluateAlerts(In), "PULL UP"));

		In.bStall = true;
		R.True("Alerts: STALL airborne", HasAlert(EvaluateAlerts(In), "STALL"));
		In.bAirData = false;
		R.True("Alerts: no STALL without air data (vacuum)", !HasAlert(EvaluateAlerts(In), "STALL"));
		In.bAirData = true;
		In.bOnGround = true;
		R.True("Alerts: no STALL on the ground", !HasAlert(EvaluateAlerts(In), "STALL"));
		In.bStall = false;

		In.Fuel01 = 0.1;
		R.True("Alerts: FUEL LOW caution at 10%", HasAlert(EvaluateAlerts(In), "FUEL LOW"));
		In.Fuel01 = 0.03;
		L = EvaluateAlerts(In);
		R.True("Alerts: FUEL warning (not caution) at 3%", HasAlert(L, "FUEL") && !HasAlert(L, "FUEL LOW"));
		In.Fuel01 = 1.0;

		In.bParkingBrake = true;
		L = EvaluateAlerts(In);
		R.True("Alerts: parking brake on the ground is advisory", HasAlert(L, "PARK BRAKE") && !AnyAtLeast(L, AlertLevel::Caution));
		In.bParkingBrake = false;

		In.bEngineOn = false;
		In.bCrashed = true;
		In.bStall = true;
		In.bOnGround = false;
		In.Fuel01 = 0.1;
		In.bParkingBrake = true;
		In.bDriveArmed = true;
		In.Warp = 10.0;
		In.bRadioBlackout = true;
		In.Heating01 = 0.9;
		L = EvaluateAlerts(In);
		R.True("Alerts: capped at MaxAlerts", static_cast<int>(L.size()) == AlertTuning().MaxAlerts);
		bool bSorted = true;
		for (size_t I = 1; I < L.size(); ++I) { if (static_cast<int>(L[I].Level) > static_cast<int>(L[I - 1].Level)) { bSorted = false; } }
		R.True("Alerts: warnings before cautions before advisories", bSorted && L.front().Text == "AIRFRAME DAMAGED");
		R.True("Alerts: crashed airframe does not also say ENGINE OFF", !HasAlert(L, "ENGINE OFF"));

		AlertInputs Suit;
		Suit.bSuit = true;
		Suit.bBreathable = false;
		Suit.bHelmetSealed = true;
		Suit.O2SecondsRemaining = 200.0;
		L = EvaluateAlerts(Suit);
		R.True("Alerts: O2 LOW caution under 5 min", HasAlert(L, "O2 LOW 3 MIN"));
		Suit.O2SecondsRemaining = 45.0;
		L = EvaluateAlerts(Suit);
		R.True("Alerts: O2 warning under 1 min", HasAlert(L, "O2 45 S") && L.front().Level == AlertLevel::Warning);
		Suit.bBreathable = true;
		Suit.O2SecondsRemaining = 10.0;
		R.True("Alerts: no O2 alert in breathable air", EvaluateAlerts(Suit).empty() || !AnyAtLeast(EvaluateAlerts(Suit), AlertLevel::Caution));
	}

	inline void SettingsRoundTrip(Reporter& R)
	{
		Settings S;
		S.UnitSystem = Units::Aviation;
		S.bHud = false;
		S.HudScale = 1.25;
		S.DisplayBrightness = 2.0;
		S.FieldOfView = 95.0;
		S.RadioVolume = 0.35;
		S.QualityPreset = 1;
		Settings Back;
		FromPairs(ToPairs(S), Back);
		R.True("Settings: round trip", Back.UnitSystem == Units::Aviation && !Back.bHud && Back.HudScale == 1.25 && Back.QualityPreset == 1
			&& Back.DisplayBrightness == 2.0 && Back.FieldOfView == 95.0 && std::fabs(Back.RadioVolume - 0.35) < 1e-9);

		Settings Bad;
		FromPairs({{"HudScale", "9"}, {"Units", "7"}, {"MasterVolume", "-2"}, {"FieldOfView", "10"}, {"Hud", "maybe"},
			{"RadioVolume", "0.5abc"}, {"Nonsense", "1"}, {"DisplayBrightness", "nan"}, {"QualityPreset", "1e20"}}, Bad);
		const Settings Def;
		R.True("Settings: out-of-range values clamp", Bad.HudScale == 1.5 && Bad.MasterVolume == 0.0);
		R.True("Settings: unknown preset means cinematic", Bad.QualityPreset == 0);
		R.True("Settings: bad enum falls back to metric", Bad.UnitSystem == Units::Metric);
		R.True("Settings: FOV under 30 means 'camera default'", Bad.FieldOfView == 0.0);
		R.True("Settings: malformed values keep the default", Bad.bHud == Def.bHud && Bad.RadioVolume == Def.RadioVolume
			&& Bad.DisplayBrightness == Def.DisplayBrightness);

		R.Near("CycleChoice wraps forward", std::fabs(CycleChoice(144.0, {0.0, 30.0, 60.0, 144.0}, 1)), 1e-12);
		R.Near("CycleChoice wraps back", std::fabs(CycleChoice(0.0, {0.0, 30.0, 60.0, 144.0}, -1) - 144.0), 1e-12);
		R.Near("CycleChoice unknown -> first", std::fabs(CycleChoice(77.0, {0.0, 30.0}, 1)), 1e-12);
		R.Near("StepValue snaps to the step", std::fabs(StepValue(0.2999999, 0.05, 1, 0.0, 1.0) - 0.35), 1e-12);
		R.Near("StepValue clamps", std::fabs(StepValue(0.98, 0.05, 1, 0.0, 1.0) - 1.0), 1e-12);
	}

	inline void RunAll(Reporter& R)
	{
		Angles(R);
		Tapes(R);
		Attitude(R);
		Vsi(R);
		Heading(R);
		Orbits(R);
		Wheel(R);
		Formatting(R);
		Alerts(R);
		HazardAlerts(R);
		SettingsRoundTrip(R);
	}
}
