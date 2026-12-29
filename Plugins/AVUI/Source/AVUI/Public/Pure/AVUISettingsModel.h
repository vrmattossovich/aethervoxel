// Copyright AetherVoxel. All rights reserved.
//
// AVUISettingsModel.h — AVUI's own player settings (HUD, units, displays, volumes, field of
// view) as a plain struct with validation and a key=value text form. Engine settings that
// UGameUserSettings already owns (window mode, resolution scale, quality, v-sync, frame limit)
// are not duplicated here; the settings screen edits those through the engine.
//
// Rules: every value is clamped on load and on edit, unknown keys are ignored, a malformed value
// keeps the default, so a hand-edited or old ini can never break the UI.

#pragma once

#include "Pure/AVUIFormat.h"
#include "Pure/AVUIMath.h"

#include <cmath>

#include <cstdlib>
#include <string>
#include <vector>

namespace AV::UI
{
	struct Settings
	{
		Units UnitSystem = Units::Metric;
		bool bHud = true;
		double HudScale = 1.0;            // 0.75 .. 1.5
		bool bCompass = true;
		bool bRadioToast = true;
		/** Draw the flight HUD strip even from the cockpit seat (the glass displays already show it). */
		bool bFlightHudInCockpit = false;
		double DisplayBrightness = 1.0;   // cockpit glass, 0.25 .. 3 (x the auto level)
		/** Degrees; 0 = keep each camera's own (pilot 85, walking 90). */
		double FieldOfView = 0.0;         // 0 or 60 .. 120
		/** AV.Quality.Preset: 0 = cinematic, 1 = gameplay (60 fps on foot). */
		int QualityPreset = 0;
		double MasterVolume = 1.0;        // 0 .. 1
		double RadioVolume = 0.8;         // 0 .. 1
		/** Seconds the radio wheel key must be held before the wheel opens (a tap steps the channel). */
		double WheelHoldSeconds = 0.18;   // 0 .. 0.5
	};

	inline void ClampSettings(Settings& S)
	{
		const int U = static_cast<int>(S.UnitSystem);
		if (U < 0 || U >= NumUnitSystems) { S.UnitSystem = Units::Metric; }
		S.HudScale = Clamp(S.HudScale, 0.75, 1.5);
		S.DisplayBrightness = Clamp(S.DisplayBrightness, 0.25, 3.0);
		S.FieldOfView = S.FieldOfView < 30.0 ? 0.0 : Clamp(S.FieldOfView, 60.0, 120.0);
		if (S.QualityPreset < 0 || S.QualityPreset > 1) { S.QualityPreset = 0; }
		S.MasterVolume = Clamp(S.MasterVolume, 0.0, 1.0);
		S.RadioVolume = Clamp(S.RadioVolume, 0.0, 1.0);
		S.WheelHoldSeconds = Clamp(S.WheelHoldSeconds, 0.0, 0.5);
	}

	struct SettingsPair
	{
		std::string Key;
		std::string Value;
	};

	inline std::string BoolText(bool B) { return B ? "true" : "false"; }

	inline std::string NumberText(double V)
	{
		char Buf[48];
		std::snprintf(Buf, sizeof(Buf), "%.4g", V);
		return Buf;
	}

	inline std::vector<SettingsPair> ToPairs(const Settings& S)
	{
		return {
			{"Units", std::to_string(static_cast<int>(S.UnitSystem))},
			{"Hud", BoolText(S.bHud)},
			{"HudScale", NumberText(S.HudScale)},
			{"Compass", BoolText(S.bCompass)},
			{"RadioToast", BoolText(S.bRadioToast)},
			{"FlightHudInCockpit", BoolText(S.bFlightHudInCockpit)},
			{"DisplayBrightness", NumberText(S.DisplayBrightness)},
			{"FieldOfView", NumberText(S.FieldOfView)},
			{"QualityPreset", std::to_string(S.QualityPreset)},
			{"MasterVolume", NumberText(S.MasterVolume)},
			{"RadioVolume", NumberText(S.RadioVolume)},
			{"WheelHoldSeconds", NumberText(S.WheelHoldSeconds)},
		};
	}

	inline bool ParseBool(const std::string& T, bool& Out)
	{
		if (T == "true" || T == "True" || T == "1") { Out = true; return true; }
		if (T == "false" || T == "False" || T == "0") { Out = false; return true; }
		return false;
	}

	inline bool ParseNumber(const std::string& T, double& Out)
	{
		if (T.empty()) { return false; }
		char* End = nullptr;
		const double V = std::strtod(T.c_str(), &End);
		if (End == T.c_str() || *End != '\0' || !std::isfinite(V)) { return false; }
		Out = V;
		return true;
	}

	/** Applies the pairs it understands over S (keeping S's value on any parse error), then clamps. */
	inline void FromPairs(const std::vector<SettingsPair>& Pairs, Settings& S)
	{
		for (const SettingsPair& P : Pairs)
		{
			double N = 0.0;
			bool B = false;
			if (P.Key == "Units") { if (ParseNumber(P.Value, N)) { S.UnitSystem = static_cast<Units>(static_cast<int>(N)); } }
			else if (P.Key == "Hud") { if (ParseBool(P.Value, B)) { S.bHud = B; } }
			else if (P.Key == "HudScale") { if (ParseNumber(P.Value, N)) { S.HudScale = N; } }
			else if (P.Key == "Compass") { if (ParseBool(P.Value, B)) { S.bCompass = B; } }
			else if (P.Key == "RadioToast") { if (ParseBool(P.Value, B)) { S.bRadioToast = B; } }
			else if (P.Key == "FlightHudInCockpit") { if (ParseBool(P.Value, B)) { S.bFlightHudInCockpit = B; } }
			else if (P.Key == "DisplayBrightness") { if (ParseNumber(P.Value, N)) { S.DisplayBrightness = N; } }
			else if (P.Key == "FieldOfView") { if (ParseNumber(P.Value, N)) { S.FieldOfView = N; } }
			else if (P.Key == "QualityPreset") { if (ParseNumber(P.Value, N)) { S.QualityPreset = N == 1.0 ? 1 : 0; } }
			else if (P.Key == "MasterVolume") { if (ParseNumber(P.Value, N)) { S.MasterVolume = N; } }
			else if (P.Key == "RadioVolume") { if (ParseNumber(P.Value, N)) { S.RadioVolume = N; } }
			else if (P.Key == "WheelHoldSeconds") { if (ParseNumber(P.Value, N)) { S.WheelHoldSeconds = N; } }
		}
		ClampSettings(S);
	}

	/** Step a value through a list of choices (wraps); returns the new value. Unknown -> first. */
	inline double CycleChoice(double Current, const std::vector<double>& Choices, int Direction)
	{
		if (Choices.empty()) { return Current; }
		const int N = static_cast<int>(Choices.size());
		int Index = -1;
		for (int I = 0; I < N; ++I)
		{
			if (std::fabs(Choices[static_cast<size_t>(I)] - Current) < 1e-6) { Index = I; break; }
		}
		if (Index < 0) { return Choices[0]; }
		Index = ((Index + Direction) % N + N) % N;
		return Choices[static_cast<size_t>(Index)];
	}

	/** Slider step clamped to [Lo, Hi], snapped to Step (avoids 0.30000000004). */
	inline double StepValue(double Current, double Step, int Direction, double Lo, double Hi)
	{
		if (Step <= 0.0) { return Clamp(Current, Lo, Hi); }
		const double K = std::round(Current / Step) + static_cast<double>(Direction);
		return Clamp(K * Step, Lo, Hi);
	}
}
