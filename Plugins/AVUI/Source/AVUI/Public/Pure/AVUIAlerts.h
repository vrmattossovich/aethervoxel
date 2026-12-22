// Copyright AetherVoxel. All rights reserved.
//
// AVUIAlerts.h — the crew alerting logic behind the PFD annunciator strip, the HUD warning line
// and the master caution. Pure: a plain snapshot in, a prioritised list out, so "does GEAR show
// on a go-around at 400 ft?" is a unit test, not a flight.
//
// Levels follow real crew alerting practice: Warning (red, act now), Caution (amber, act soon),
// Advisory (white/cyan, state you should know about). Within a level the order below is the
// priority; the list is cut at MaxAlerts so the most important always shows.

#pragma once

#include <string>
#include <vector>

namespace AV::UI
{
	enum class AlertLevel : int
	{
		Advisory = 0,
		Caution = 1,
		Warning = 2,
	};

	struct Alert
	{
		AlertLevel Level = AlertLevel::Advisory;
		std::string Text;
	};

	/** What the alerting logic needs; every field has a safe "nothing to report" default. */
	struct AlertInputs
	{
		// Vehicle (present only while piloting).
		bool bPiloting = false;
		bool bCrashed = false;
		bool bStall = false;
		bool bAirData = true;
		bool bOnGround = true;
		bool bEngineOn = true;
		bool bGearDown = true;
		bool bParkingBrake = false;
		bool bDriveArmed = false;
		double AglM = 0.0;
		double VerticalSpeed = 0.0;   // m/s, + up
		double Airspeed = 0.0;        // m/s
		double NeverExceed = 0.0;     // m/s, 0 = unknown
		double StallSpeed = 0.0;      // m/s, 0 = unknown
		double Fuel01 = 1.0;
		double Heating01 = 0.0;
		double CabinSeal01 = 1.0;
		double AirDensity = 1.2;
		double RcsAuthority01 = 0.0;

		// Orbit / travel.
		bool bRadioBlackout = false;
		double HeatFluxWm2 = 0.0;
		double Warp = 1.0;
		bool bOnRails = false;
		std::string WarpLimit;
		bool bCruise = false;
		std::string AutopilotStatus;

		// Suit (present only on foot or with the helmet sealed).
		bool bSuit = false;
		bool bO2Warning = false;
		double O2SecondsRemaining = 0.0;
		bool bBreathable = true;
		bool bHelmetSealed = false;
		bool bTemperatureWarning = false;
		double TemperatureC = 15.0;

		// Disasters at the camera (IAVHazardQuery): the lead event, and radiation.
		std::string HazardName;          // e.g. "HABOOB"; empty = none
		bool bHazardApproaching = false; // true: warning countdown, false: in progress here
		double HazardSeconds = 0.0;      // to onset while approaching
		double HazardSeverity = 0.0;     // 0..1
		double RadiationMsvPerHour = 0.0;
		bool bShielded = false;          // in a sealed cabin (attenuates radiation)
	};

	struct AlertTuning
	{
		double GearWarnAglM = 150.0;       // gear up below this while descending
		double GearWarnSinkMps = -1.0;
		double PullUpSeconds = 8.0;        // time to impact at the current sink rate
		double PullUpMaxAglM = 600.0;
		double PullUpMinSinkMps = -5.0;
		double FuelCaution01 = 0.15;
		double FuelWarning01 = 0.05;
		double OverspeedMargin = 1.0;      // x Vne
		double HeatCautionWm2 = 20000.0;
		double HeatWarning01 = 0.6;        // Heating01
		double O2CautionSeconds = 300.0;
		double O2WarningSeconds = 60.0;
		double CabinOpenMinDensity = 0.3;  // canopy-open caution only matters in thin air or vacuum
		double HazardWarningSeverity = 0.6; // an event in progress at or above this is a warning
		double RadiationCautionMsvH = 1.0;  // ~ a year of Earth background in 3 hours
		double RadiationWarningMsvH = 20.0;
		int MaxAlerts = 5;
	};

	inline void Add(std::vector<Alert>& Out, AlertLevel L, const std::string& T) { Out.push_back({L, T}); }

	inline std::string Seconds(double S)
	{
		const long long T = static_cast<long long>(S < 0.0 ? 0.0 : S);
		return T >= 60 ? std::to_string(T / 60) + " MIN" : std::to_string(T) + " S";
	}

	/** Prioritised alerts, highest level first; at most Tuning.MaxAlerts. */
	inline std::vector<Alert> EvaluateAlerts(const AlertInputs& In, const AlertTuning& Tn = AlertTuning())
	{
		std::vector<Alert> W, C, A;
		if (In.bPiloting)
		{
			const bool bAirborne = !In.bOnGround && !In.bCrashed;
			if (In.bCrashed) { Add(W, AlertLevel::Warning, "AIRFRAME DAMAGED"); }
			if (bAirborne && In.bStall && In.bAirData) { Add(W, AlertLevel::Warning, "STALL"); }
			if (bAirborne && In.AglM < Tn.PullUpMaxAglM && In.VerticalSpeed < Tn.PullUpMinSinkMps
				&& In.AglM / -In.VerticalSpeed < Tn.PullUpSeconds)
			{
				Add(W, AlertLevel::Warning, "PULL UP");
			}
			if (In.NeverExceed > 0.0 && In.Airspeed > In.NeverExceed * Tn.OverspeedMargin && In.bAirData) { Add(W, AlertLevel::Warning, "OVERSPEED"); }
			if (In.Heating01 >= Tn.HeatWarning01) { Add(W, AlertLevel::Warning, "HULL TEMP"); }
			if (In.Fuel01 <= Tn.FuelWarning01) { Add(W, AlertLevel::Warning, "FUEL"); }

			if (bAirborne && !In.bGearDown && In.AglM < Tn.GearWarnAglM && In.VerticalSpeed < Tn.GearWarnSinkMps && In.AirDensity > 1e-3)
			{
				Add(C, AlertLevel::Caution, "GEAR");
			}
			if (In.Fuel01 > Tn.FuelWarning01 && In.Fuel01 <= Tn.FuelCaution01) { Add(C, AlertLevel::Caution, "FUEL LOW"); }
			if (!In.bEngineOn && !In.bCrashed) { Add(C, AlertLevel::Caution, "ENGINE OFF"); }
			if (In.Heating01 < Tn.HeatWarning01 && In.HeatFluxWm2 > Tn.HeatCautionWm2) { Add(C, AlertLevel::Caution, "ENTRY HEAT"); }
			if (In.CabinSeal01 < 0.99 && In.AirDensity < Tn.CabinOpenMinDensity) { Add(C, AlertLevel::Caution, "CANOPY OPEN"); }
			if (In.bParkingBrake && !In.bOnGround) { Add(C, AlertLevel::Caution, "PARK BRAKE"); }

			if (In.bParkingBrake && In.bOnGround) { Add(A, AlertLevel::Advisory, "PARK BRAKE"); }
			if (In.bDriveArmed) { Add(A, AlertLevel::Advisory, "DRIVE ARMED"); }
			if (bAirborne && In.RcsAuthority01 > 0.5) { Add(A, AlertLevel::Advisory, "RCS"); }
		}
		if (In.bRadioBlackout) { Add(A, AlertLevel::Advisory, "COMM BLACKOUT"); }
		if (In.Warp > 1.0) { Add(A, AlertLevel::Advisory, std::string("WARP ") + (In.bOnRails ? "RAILS" : "PHYS")); }
		if (!In.WarpLimit.empty()) { Add(A, AlertLevel::Advisory, "WARP LIMIT: " + In.WarpLimit); }
		if (In.bCruise) { Add(A, AlertLevel::Advisory, "CRUISE"); }
		if (!In.AutopilotStatus.empty()) { Add(A, AlertLevel::Advisory, "AP " + In.AutopilotStatus); }

		if (!In.HazardName.empty())
		{
			if (In.bHazardApproaching)
			{
				Add(C, AlertLevel::Caution, In.HazardName + " IN " + Seconds(In.HazardSeconds));
			}
			else
			{
				Add(In.HazardSeverity >= Tn.HazardWarningSeverity ? W : C,
					In.HazardSeverity >= Tn.HazardWarningSeverity ? AlertLevel::Warning : AlertLevel::Caution, In.HazardName);
			}
		}
		{
			const double Dose = In.RadiationMsvPerHour * (In.bShielded ? 0.1 : 1.0);
			if (Dose >= Tn.RadiationWarningMsvH) { Add(W, AlertLevel::Warning, "RADIATION"); }
			else if (Dose >= Tn.RadiationCautionMsvH) { Add(C, AlertLevel::Caution, "RADIATION"); }
		}

		if (In.bSuit)
		{
			if (In.bO2Warning || (!In.bBreathable && In.O2SecondsRemaining <= Tn.O2WarningSeconds))
			{
				Add(W, AlertLevel::Warning, "O2 " + Seconds(In.O2SecondsRemaining));
			}
			else if (!In.bBreathable && In.O2SecondsRemaining <= Tn.O2CautionSeconds)
			{
				Add(C, AlertLevel::Caution, "O2 LOW " + Seconds(In.O2SecondsRemaining));
			}
			if (In.bTemperatureWarning) { Add(C, AlertLevel::Caution, In.TemperatureC < 0.0 ? "SUIT COLD" : "SUIT HOT"); }
			if (!In.bBreathable && In.bHelmetSealed) { Add(A, AlertLevel::Advisory, "SUIT SEALED"); }
		}

		std::vector<Alert> Out;
		for (auto* L : {&W, &C, &A})
		{
			for (const Alert& X : *L)
			{
				if (static_cast<int>(Out.size()) >= Tn.MaxAlerts) { return Out; }
				Out.push_back(X);
			}
		}
		return Out;
	}

	inline bool AnyAtLeast(const std::vector<Alert>& L, AlertLevel Level)
	{
		for (const Alert& A : L)
		{
			if (static_cast<int>(A.Level) >= static_cast<int>(Level)) { return true; }
		}
		return false;
	}
}
