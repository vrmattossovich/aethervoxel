// How the underwater view changes with depth: how much of the lost light the visor and the eye make up
// for, and the light scattered toward the eye along a view ray. Engine-free; the in-scatter integral is
// the same formula as underwater_hlsl() in Tools/Editor/av_water_hlsl.py.
#pragma once

#include "Pure/AVWater.h"

#include <algorithm>
#include <cmath>

namespace AV::Render::Underwater
{
	/** Below this depth the view starts to darken; above it the reef keeps the look it was tuned for. */
	constexpr double DarkenFromM = 8.0;
	/** The deep sea stays readable: never darker than this many stops. */
	constexpr double MaxDarkenEv = 3.5;

	/** Diffuse attenuation of daylight going down, per metre. */
	inline DVec3 DaylightAttenuation(const DVec3& Absorption, const DVec3& Scattering)
	{
		return Absorption * 1.2 + Scattering * 0.3;
	}

	/**
	 * How much colour the visor can still restore at a depth, 1..0.25. It amplifies what is left of each
	 * colour, and in the deep there is nothing left to amplify: the water turns blue.
	 */
	inline double BalanceAtDepth(double DepthM)
	{
		const double T = std::clamp((DepthM - 12.0) / 28.0, 0.0, 1.0);
		return 1.0 - 0.75 * T * T * (3.0 - 2.0 * T);
	}

	/**
	 * Lakes are dim and brown, and stay so: the visor's full compensation, tuned for the reef, gave back the
	 * red and turned pond water lime green. LakeShare 0 = sea, 1 = lake.
	 */
	inline double LakeBalance(double LakeShare) { return 1.0 - 0.75 * std::clamp(LakeShare, 0.0, 1.0); }
	/** Automatic exposure lights a murky pond like open daylight; it should read darker than the air above (stops). */
	inline double LakeDarkenEv(double LakeShare) { return -0.9 * std::clamp(LakeShare, 0.0, 1.0); }

	struct Medium
	{
		DVec3 Absorption;
		DVec3 Scattering;
	};

	/** The water as the visor shows it. Balance 0 = the bare eye, 1 = full compensation. */
	inline Medium SeenThroughVisor(const AV::Water::Optics& O, double Balance)
	{
		const double B = std::clamp(Balance, 0.0, 1.0);
		return {DVec3{O.Absorption.X * (1.0 - 0.8 * B), O.Absorption.Y * (1.0 - 0.3 * B), O.Absorption.Z * (1.0 - 0.1 * B)},
			O.Scattering * (1.0 - 0.55 * B)};
	}

	/**
	 * Exposure bias (stops, <= 0) at a depth. Automatic exposure alone makes every depth equally bright,
	 * so 35 m looked like 8 m. An eye adapts too, but not all the way: Share of the light really lost
	 * since DarkenFromM stays lost.
	 */
	inline double DarkenEv(const AV::Water::Optics& O, double DepthM, double Share)
	{
		const double D = std::max(0.0, DepthM - DarkenFromM);
		const DVec3 Kd = DaylightAttenuation(O.Absorption, O.Scattering);
		// Clear-day light on the water, by luminance; the channels fade at their own rates.
		auto Luminance = [&Kd](double M)
		{
			return 0.2126 * std::exp(-Kd.X * M) + 0.7152 * std::exp(-Kd.Y * M) + 0.0722 * std::exp(-Kd.Z * M);
		};
		const double Lost = std::log2(Luminance(DarkenFromM) / std::max(Luminance(DarkenFromM + D), 1e-30));
		return -std::min(std::max(0.0, Share) * Lost, MaxDarkenEv);
	}

	/**
	 * Integral over a view ray of length LengthM of exp(-Kd * depth(s)) * exp(-Ext * s) ds, where the eye
	 * is DepthM down and the ray climbs ViewUp metres per metre. Multiply by the scattered source light.
	 * The water that matters is the near water: taking the light at the middle of a 400 m ray instead lit
	 * level views as if from half the depth, with a hard bright edge at the horizon.
	 */
	inline double InscatterPath(double Ext, double Kd, double DepthM, double ViewUp, double LengthM)
	{
		const double X = (Ext - Kd * ViewUp) * LengthM;
		const double Path = std::fabs(X) < 1e-3 ? LengthM : LengthM * (1.0 - std::exp(-X)) / X;
		return std::exp(-Kd * std::max(DepthM, 0.0)) * Path;
	}
} // namespace AV::Render::Underwater
