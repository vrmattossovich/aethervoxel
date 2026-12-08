// Copyright AetherVoxel. All rights reserved.
//
// AVUIFormat.h — unit systems and the exact strings every AVUI readout prints. Engine-independent
// (std::string), so the formatting is tested once and the HUD, the glass cockpit and the menus
// all agree on what "1,250 ft" or "T-04:12" looks like.

#pragma once

#include <cmath>
#include <cstdio>
#include <string>

namespace AV::UI
{
	enum class Units : int
	{
		Metric = 0,   // km/h, m, m/s, km, degC, kPa
		Aviation = 1, // kt, ft, ft/min, NM, degC, hPa
		Imperial = 2, // mph, ft, ft/min, mi, degF, psi
	};
	constexpr int NumUnitSystems = 3;

	inline const char* UnitsName(Units U)
	{
		switch (U)
		{
		case Units::Aviation: return "Aviation (kt, ft)";
		case Units::Imperial: return "Imperial (mph, ft)";
		default: return "Metric (km/h, m)";
		}
	}

	struct Quantity
	{
		double Value = 0.0;
		const char* Unit = "";
	};

	constexpr double MetresPerFoot = 0.3048;
	constexpr double MetresPerNauticalMile = 1852.0;
	constexpr double MetresPerMile = 1609.344;

	inline Quantity Speed(double Mps, Units U)
	{
		switch (U)
		{
		case Units::Aviation: return {Mps * 3600.0 / MetresPerNauticalMile, "kt"};
		case Units::Imperial: return {Mps * 3600.0 / MetresPerMile, "mph"};
		default: return {Mps * 3.6, "km/h"};
		}
	}

	inline Quantity Altitude(double Metres, Units U)
	{
		return U == Units::Metric ? Quantity{Metres, "m"} : Quantity{Metres / MetresPerFoot, "ft"};
	}

	inline Quantity VerticalSpeed(double Mps, Units U)
	{
		return U == Units::Metric ? Quantity{Mps, "m/s"} : Quantity{Mps * 60.0 / MetresPerFoot, "ft/min"};
	}

	inline Quantity Temperature(double C, Units U)
	{
		return U == Units::Imperial ? Quantity{C * 9.0 / 5.0 + 32.0, "\xC2\xB0" "F"} : Quantity{C, "\xC2\xB0" "C"};
	}

	inline Quantity Pressure(double KPa, Units U)
	{
		switch (U)
		{
		case Units::Aviation: return {KPa * 10.0, "hPa"};
		case Units::Imperial: return {KPa * 0.1450377377, "psi"};
		default: return {KPa, "kPa"};
		}
	}

	/** Thousands separators on an integer ("-12,345"). */
	inline std::string Grouped(double V)
	{
		const double R = std::round(V);
		const bool bNeg = R < 0.0;
		char Buf[64];
		std::snprintf(Buf, sizeof(Buf), "%.0f", std::fabs(R));
		const std::string Digits(Buf);
		std::string Out;
		const size_t N = Digits.size();
		for (size_t I = 0; I < N; ++I)
		{
			Out.push_back(Digits[I]);
			const size_t Left = N - I - 1;
			if (Left > 0 && Left % 3 == 0) { Out.push_back(','); }
		}
		return (bNeg && Out != "0") ? "-" + Out : Out;
	}

	inline std::string Printf1(const char* Fmt, double V)
	{
		char Buf[96];
		std::snprintf(Buf, sizeof(Buf), Fmt, V);
		return Buf;
	}

	/** "1,250 ft", "350 km/h". */
	inline std::string FormatQuantity(const Quantity& Q, int Decimals = 0)
	{
		if (Decimals <= 0) { return Grouped(Q.Value) + " " + Q.Unit; }
		char Fmt[16];
		std::snprintf(Fmt, sizeof(Fmt), "%%.%df %%s", Decimals > 3 ? 3 : Decimals);
		char Buf[96];
		std::snprintf(Buf, sizeof(Buf), Fmt, Q.Value, Q.Unit);
		return Buf;
	}

	/** Signed vertical speed with an explicit "+" ("+4.2 m/s", "-850 ft/min"). */
	inline std::string FormatVerticalSpeed(double Mps, Units U)
	{
		const Quantity Q = VerticalSpeed(Mps, U);
		if (U == Units::Metric)
		{
			const double V = std::fabs(Q.Value) < 0.05 ? 0.0 : Q.Value;
			return Printf1("%+.1f m/s", V);
		}
		const double Rounded = std::round(Q.Value / 10.0) * 10.0;
		return (Rounded > 0.0 ? "+" : "") + Grouped(Rounded) + " ft/min";
	}

	/**
	 * Distances from metres to interplanetary: "850 m", "12.4 km", "1,204 km", "38.2 Mm"
	 * (metric); "0.46 NM", "1,204 NM" (aviation); miles for imperial. Feet below 0.1 NM/mi.
	 */
	inline std::string FormatDistance(double Metres, Units U)
	{
		const double A = std::fabs(Metres);
		if (U == Units::Metric)
		{
			if (A < 1000.0) { return Grouped(Metres) + " m"; }
			if (A < 100000.0) { return Printf1("%.1f km", Metres / 1000.0); }
			if (A < 1.0e7) { return Grouped(Metres / 1000.0) + " km"; }
			return Printf1("%.1f Mm", Metres / 1.0e6);
		}
		const double Unit = U == Units::Aviation ? MetresPerNauticalMile : MetresPerMile;
		const char* Name = U == Units::Aviation ? " NM" : " mi";
		if (A < 0.1 * Unit) { return Grouped(Metres / MetresPerFoot) + " ft"; }
		if (A < 100.0 * Unit) { return Printf1("%.1f", Metres / Unit) + Name; }
		return Grouped(Metres / Unit) + Name;
	}

	/** Durations: "42 s", "12:05", "3:12:05", "2d 03:12". Negative -> "--". */
	inline std::string FormatDuration(double Seconds)
	{
		if (!(Seconds >= 0.0) || !std::isfinite(Seconds)) { return "--"; }
		const long long T = static_cast<long long>(std::floor(Seconds));
		char Buf[64];
		if (T < 60) { std::snprintf(Buf, sizeof(Buf), "%lld s", T); }
		else if (T < 3600) { std::snprintf(Buf, sizeof(Buf), "%lld:%02lld", T / 60, T % 60); }
		else if (T < 86400) { std::snprintf(Buf, sizeof(Buf), "%lld:%02lld:%02lld", T / 3600, (T / 60) % 60, T % 60); }
		else { std::snprintf(Buf, sizeof(Buf), "%lldd %02lld:%02lld", T / 86400, (T / 3600) % 24, (T / 60) % 60); }
		return Buf;
	}

	/** "1x", "4x", "1,000x", "0.5x". */
	inline std::string FormatWarp(double Warp)
	{
		if (Warp >= 1.0 && std::fabs(Warp - std::round(Warp)) < 1e-6) { return Grouped(Warp) + "x"; }
		return Printf1("%.2gx", Warp);
	}

	/** Heading as three digits, "000".."359" (360 never appears). */
	inline std::string FormatHeading(double Deg)
	{
		double H = std::fmod(std::round(Deg), 360.0);
		if (H < 0.0) { H += 360.0; }
		char Buf[8];
		std::snprintf(Buf, sizeof(Buf), "%03d", static_cast<int>(H));
		return Buf;
	}

	/** Local solar-style clock from universal time and a day length: "14:05". */
	inline std::string FormatClock(double UniversalSeconds, double DayLengthSeconds)
	{
		if (DayLengthSeconds <= 0.0) { return "--:--"; }
		double F = std::fmod(UniversalSeconds, DayLengthSeconds);
		if (F < 0.0) { F += DayLengthSeconds; }
		const int Minutes = static_cast<int>(std::floor(F / DayLengthSeconds * 1440.0)) % 1440;
		char Buf[16];
		std::snprintf(Buf, sizeof(Buf), "%02d:%02d", Minutes / 60, Minutes % 60);
		return Buf;
	}
}
