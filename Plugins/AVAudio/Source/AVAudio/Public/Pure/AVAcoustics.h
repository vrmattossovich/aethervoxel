// Copyright AetherVoxel. All rights reserved.
//
// AVAcoustics.h — the physics of hearing on an alien world, as pure functions.
//
// One model, used by every AVAudio source (Unreal only spatialises; gain, filtering and pitch
// come from here so they are testable and follow each planet's real air):
//
//   Speed of sound      c = sqrt(gamma * P / rho)                         (ideal gas)
//   Doppler             f'/f = (c - v_l) / (c - v_s)    v along source->listener, clamped near Mach 1
//   Spreading loss      inverse distance (-6 dB per doubling) beyond a reference distance
//   Air absorption      high frequencies die first: a low-pass whose cutoff falls with distance;
//                       absorption per metre grows as pressure falls (classical absorption ~ 1/P)
//   Thin air            a source of given vibration radiates pressure ~ rho * c, so loudness
//                       relative to Earth is (rho c / rho0 c0)^k. Physically k = 1; we use k = 0.5,
//                       which reproduces the ~20 dB quieter soundscape Perseverance recorded on
//                       Mars (Maurice et al., Nature 2022) instead of the 39 dB pure theory gives.
//   Vacuum              nothing travels through outside air; the helmet radio and the cabin's own
//                       air (structure-borne engine rumble) are the only paths left.
//   Acoustic spaces     open air / cockpit (cabin seal 0..1 muffles the outside) / sealed helmet.
//
// SI units: metres, seconds, kg/m^3, Pa, K. Vectors are AV::DVec3 in metres and m/s.

#pragma once

#include "Pure/AVMath.h"

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace AV::Audio
{
	constexpr double EarthSeaLevelDensity = 1.225;
	constexpr double EarthSeaLevelPressure = 101325.0;
	constexpr double EarthSpeedOfSound = 340.29;
	/** Below this density (kg/m^3) outside air carries no audible sound. */
	constexpr double VacuumDensity = 1.0e-5;

	struct AirState
	{
		double Density = EarthSeaLevelDensity;
		double Pressure = EarthSeaLevelPressure;
		double TemperatureK = 288.15;
		double HeatCapacityRatio = 1.4;

		bool IsVacuum() const { return Density < VacuumDensity || Pressure <= 0.0; }
	};

	/** Ideal-gas speed of sound, m/s; 0 in vacuum. */
	inline double SpeedOfSound(const AirState& Air)
	{
		return Air.IsVacuum() ? 0.0 : std::sqrt(Air.HeatCapacityRatio * Air.Pressure / Air.Density);
	}

	/**
	 * Doppler frequency ratio heard by a listener. Positions in metres, velocities in m/s, both in
	 * the air mass's frame (subtract wind before calling for full accuracy). Returns 1 in vacuum or
	 * when source and listener coincide. Source speeds near or above Mach 1 towards the listener
	 * are clamped (MaxRatio) rather than diverging; the sonic boom is a separate event.
	 */
	inline double DopplerRatio(const DVec3& SourcePos, const DVec3& SourceVel, const DVec3& ListenerPos,
		const DVec3& ListenerVel, double SpeedOfSoundMs, double MaxRatio = 4.0)
	{
		if (SpeedOfSoundMs <= 0.0)
		{
			return 1.0;
		}
		const DVec3 Delta = ListenerPos - SourcePos;
		const double Dist = Delta.Length();
		if (Dist < 1.0e-3)
		{
			return 1.0;
		}
		const DVec3 N = Delta / Dist; // source -> listener
		const double Vs = Dot(SourceVel, N);   // + approaching the listener
		const double Vl = Dot(ListenerVel, N); // + receding from the source
		const double C = SpeedOfSoundMs;
		const double Num = std::max(C - Vl, 0.0);
		const double Den = std::max(C - Vs, C / MaxRatio);
		return std::clamp(Num / Den, 1.0 / MaxRatio, MaxRatio);
	}

	/** Inverse-distance gain, 1 inside RefDistance, never above 1. */
	inline double DistanceGain(double DistanceM, double RefDistanceM, double Rolloff = 1.0)
	{
		if (DistanceM <= RefDistanceM)
		{
			return 1.0;
		}
		return RefDistanceM / (RefDistanceM + Rolloff * (DistanceM - RefDistanceM));
	}

	/**
	 * Low-pass cutoff (Hz) that stands in for atmospheric absorption over DistanceM.
	 * Earth sea level: 20 kHz at the source, ~7 kHz at 1 km, ~850 Hz at 3 km (distant thunder is
	 * all rumble), floor 120 Hz.
	 * Thinner air absorbs high frequencies faster (scale length ~ pressure).
	 */
	inline double AirAbsorptionCutoffHz(double DistanceM, const AirState& Air)
	{
		if (Air.IsVacuum())
		{
			return 20000.0;
		}
		const double PressureRatio = std::clamp(Air.Pressure / EarthSeaLevelPressure, 0.002, 100.0);
		const double ScaleLength = 950.0 * PressureRatio;
		return std::clamp(20000.0 * std::exp(-std::max(DistanceM, 0.0) / ScaleLength), 120.0, 20000.0);
	}

	/** Loudness of sound carried by this air relative to Earth sea level (see header notes). */
	inline double ThinAirGain(const AirState& Air, double Exponent = 0.5)
	{
		if (Air.IsVacuum())
		{
			return 0.0;
		}
		const double Z = Air.Density * SpeedOfSound(Air);
		const double Z0 = EarthSeaLevelDensity * EarthSpeedOfSound;
		return std::clamp(std::pow(Z / Z0, Exponent), 0.0, 2.0);
	}

	// --- Acoustic spaces ------------------------------------------------------------------------

	enum class Space : uint8_t
	{
		Helmet,
		Cockpit,
		OpenAir,
		/** Head below the water surface (suit helmet sealed). */
		Underwater,
	};

	struct ListenerInput
	{
		Space Where = Space::OpenAir;
		/** 1 = sealed cabin, 0 = canopy open. Only meaningful in Cockpit. */
		double CabinSeal01 = 0.0;
		AirState Outside;
		bool bRadioBlackout = false;
		/** Re-entry heating 0..1 (plasma sheath grows static from 0.6, total blackout by 0.85). */
		double Heating01 = 0.0;
	};

	struct AcousticMix
	{
		/** Gain on everything heard through outside air (weather, thunder, other vehicles). */
		float ExternalGain = 1.0f;
		/** Low-pass on those sounds from the enclosure (cabin, visor), Hz. */
		float ExternalLowpassHz = 20000.0f;
		/** Gain of the listener's own cabin bed (engine through the airframe, cabin air). */
		float InteriorGain = 0.0f;
		/** Band of the speaker the radio plays through (suit speaker, cabin speaker, headset). */
		float RadioLowHz = 80.0f;
		float RadioHighHz = 14000.0f;
		/** 0..1 speaker drive (soft saturation) for the radio. */
		float RadioDrive = 0.1f;
		/** 0..1 extra static from the plasma sheath; 1 = the programme is gone. */
		float RadioBlackout = 0.0f;
		/** Speed of sound outside, m/s (0 in vacuum): Doppler and thunder delay. */
		float SpeedOfSound = 340.0f;
	};

	inline AcousticMix ComputeAcousticMix(const ListenerInput& In)
	{
		AcousticMix M;
		const double Air = ThinAirGain(In.Outside);
		M.SpeedOfSound = static_cast<float>(SpeedOfSound(In.Outside));
		switch (In.Where)
		{
		case Space::OpenAir:
			M.ExternalGain = static_cast<float>(Air);
			M.ExternalLowpassHz = 20000.0f;
			M.InteriorGain = 0.0f;
			M.RadioLowHz = 90.0f;
			M.RadioHighHz = 12000.0f;
			M.RadioDrive = 0.08f;
			break;
		case Space::Cockpit:
		{
			const double S = std::clamp(In.CabinSeal01, 0.0, 1.0);
			// A sealed canopy costs ~15 dB and most of the top end; open, you hear it all.
			M.ExternalGain = static_cast<float>(Air * (1.0 - 0.82 * S));
			M.ExternalLowpassHz = static_cast<float>(16000.0 * std::pow(650.0 / 16000.0, std::pow(S, 0.7)));
			M.InteriorGain = 1.0f;
			M.RadioLowHz = 110.0f;
			M.RadioHighHz = 9000.0f;
			M.RadioDrive = 0.18f;
			break;
		}
		case Space::Helmet:
			// Through the visor and suit: quiet, dull. In vacuum Air is 0 and only the radio is left.
			M.ExternalGain = static_cast<float>(Air * 0.35);
			M.ExternalLowpassHz = 1400.0f;
			M.InteriorGain = 0.0f;
			M.RadioLowHz = 300.0f;
			M.RadioHighHz = 4800.0f;
			M.RadioDrive = 0.3f;
			break;
		case Space::Underwater:
			// The air-water interface reflects almost all airborne sound (impedance ratio ~3600:1,
			// roughly -30 dB through a flat surface); what leaks in is a dull low thump. The suit
			// speaker still plays the radio, but bone conduction through the wet helmet narrows it.
			M.ExternalGain = static_cast<float>(Air * 0.08);
			M.ExternalLowpassHz = 450.0f;
			M.InteriorGain = 0.0f;
			M.RadioLowHz = 260.0f;
			M.RadioHighHz = 4200.0f;
			M.RadioDrive = 0.32f;
			// Sound in water: what Doppler and thunder delay use while the head is under.
			M.SpeedOfSound = 1482.0f;
			break;
		}
		const double Plasma = std::clamp((In.Heating01 - 0.6) / 0.25, 0.0, 1.0);
		M.RadioBlackout = In.bRadioBlackout ? 1.0f : static_cast<float>(Plasma);
		return M;
	}

	// --- Thunder ----------------------------------------------------------------------------------

	struct ThunderPlan
	{
		/** Seconds from the flash until the first sound arrives; negative = never (no air). */
		double DelaySeconds = -1.0;
		/** Rumble length, s: path-length spread along the channel grows with distance. */
		float DurationSeconds = 2.0f;
		float Gain = 0.0f;
		float LowpassHz = 20000.0f;
		/** 0..1 how much of the initial crack survives (only close strikes crack). */
		float Crack = 0.0f;
	};

	inline ThunderPlan PlanThunder(double DistanceM, double Energy01, bool bCloudToGround, const AirState& Air)
	{
		ThunderPlan P;
		const double C = SpeedOfSound(Air);
		if (C <= 0.0)
		{
			return P;
		}
		P.DelaySeconds = DistanceM / C;
		P.DurationSeconds = static_cast<float>(std::clamp(1.6 + DistanceM * 0.0011, 1.6, 12.0));
		// Thunder is loud (120 dB at 100 m): reference 300 m, inverse distance, audible to ~25 km.
		const double Spread = DistanceGain(DistanceM, 300.0);
		const double Strength = std::clamp(Energy01, 0.0, 1.0) * (bCloudToGround ? 1.0 : 0.6);
		P.Gain = static_cast<float>(std::clamp(Spread * Strength * ThinAirGain(Air), 0.0, 1.0));
		P.LowpassHz = static_cast<float>(std::min(AirAbsorptionCutoffHz(DistanceM, Air), 9000.0));
		P.Crack = static_cast<float>(bCloudToGround ? std::clamp(1.0 - DistanceM / 2500.0, 0.0, 1.0) : 0.0);
		return P;
	}

	/**
	 * Ground-borne rumble of a quake at the listener. Felt01 is the shaking felt here (0..1, from
	 * AV::Hazard::FeltShake, already faded out above the ground). The sound comes up through the
	 * floor or boots by contact, so it is not delayed by air and is heard on airless bodies too:
	 * the caller lets it past the outside-air gain. Low and long: the spectrum of strong-motion
	 * shaking audible to people sits under ~100 Hz.
	 */
	inline ThunderPlan PlanQuakeRumble(double Felt01, double DurationSeconds)
	{
		ThunderPlan P;
		const double F = std::clamp(Felt01, 0.0, 1.0);
		if (F < 0.02)
		{
			return P; // not felt: nothing to hear
		}
		P.DelaySeconds = 0.0;
		P.DurationSeconds = static_cast<float>(std::clamp(DurationSeconds, 3.0, 14.0));
		P.Gain = static_cast<float>(0.25 + 0.65 * F);
		P.LowpassHz = static_cast<float>(90.0 + 160.0 * F); // stronger shaking rattles things: brighter
		P.Crack = 0.0f;
		return P;
	}

	// --- Engine spool -----------------------------------------------------------------------------

	/**
	 * First-order turbine spool: RPM follows the throttle demand with separate up/down time
	 * constants; idles at Idle01 while running, winds down to 0 when stopped.
	 */
	struct EngineSpool
	{
		double Rpm01 = 0.0;
		double Idle01 = 0.28;
		double SpoolUpSeconds = 2.2;
		double SpoolDownSeconds = 3.5;

		static double Target(bool bRunning, double Throttle01, double Idle)
		{
			return bRunning ? Idle + (1.0 - Idle) * std::clamp(Throttle01, 0.0, 1.0) : 0.0;
		}

		void Step(bool bRunning, double Throttle01, double Dt)
		{
			const double T = Target(bRunning, Throttle01, Idle01);
			const double Tau = T > Rpm01 ? SpoolUpSeconds : SpoolDownSeconds;
			Rpm01 = T + (Rpm01 - T) * std::exp(-std::max(Dt, 0.0) / Tau);
		}
	};

	/** Airflow (wind rush) loudness 0..1 from dynamic pressure q = rho v^2 / 2, log-shaped. */
	inline double AirflowLoudness(double Density, double AirspeedMs)
	{
		const double Q = 0.5 * std::max(Density, 0.0) * AirspeedMs * AirspeedMs;
		if (Q <= 1.0)
		{
			return 0.0;
		}
		// 1 Pa -> 0, ~30 kPa (Mach 0.65 at sea level) -> 1.
		return std::clamp(std::log10(Q) / 4.5, 0.0, 1.0);
	}
} // namespace AV::Audio
