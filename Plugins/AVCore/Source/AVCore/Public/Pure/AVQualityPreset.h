// Copyright AetherVoxel. All rights reserved.
//
// Pure (engine-free) part of the quality presets: which settings the gameplay preset holds, and how
// one held setting behaves when something else changes it underneath. Private/Quality/AVQualityPreset.cpp
// applies it to console variables.
//
// Cinematic is the look as it is: nothing is held. Gameplay aims at 60 fps on foot in a forest at
// 1920x1080 (RTX 2080 Ti). Take an item in only with a measured saving and a picture pair.

#pragma once

namespace AV::Quality
{
	enum class Preset : int { Cinematic = 0, Gameplay = 1 };

	/** AtMost / AtLeast never make a machine that runs on lower settings do more work than it did. */
	enum class Rule { AtMost, AtLeast, Exactly };

	struct Item
	{
		const char* Name;  // console variable
		Rule How;
		double Value;
	};

	/** The order matters: a quality group (sg.) sets other variables, so it comes first and is put back last. */
	inline constexpr Item GameplayItems[] = {
		// Lumen's screen probes and reflections at High instead of Epic: 1.6 to 2.2 ms.
		{"sg.GlobalIlluminationQuality", Rule::AtMost, 2.0},
		// High leaves grass blades in the shade nearly black without this.
		{"r.Lumen.ScreenProbeGather.TwoSidedFoliageBackfaceDiffuse", Rule::Exactly, 1.0},
		// Upscaler history at the size of the screen instead of twice that: 1.0 ms.
		{"r.TSR.History.ScreenPercentage", Rule::AtMost, 100.0},
		// Sun shadows a little softer (-1.5 is the engine's Epic): 1.0 to 2.8 ms.
		{"r.Shadow.Virtual.ResolutionLodBiasDirectional", Rule::AtLeast, -0.5},
		{"r.Shadow.Virtual.ResolutionLodBiasDirectionalMoving", Rule::AtLeast, -0.5},
	};

	inline double Wanted(const Item& I, double Base)
	{
		switch (I.How)
		{
		case Rule::AtMost: return Base < I.Value ? Base : I.Value;
		case Rule::AtLeast: return Base > I.Value ? Base : I.Value;
		default: return I.Value;
		}
	}

	/** One setting while a preset holds it. Base is what it goes back to. */
	struct Held
	{
		bool bHeld = false;
		double Base = 0.0;
		double Applied = 0.0;

		static bool Same(double A, double B) { const double D = A - B; return D < 1e-4 && D > -1e-4; }

		/** Call with the current value; returns true and the value to write when it must change. A value that is not
		 *  ours came from the graphics menu, so it is the new base. */
		bool Hold(const Item& I, double Current, double& OutWrite)
		{
			if (!bHeld || !Same(Current, Applied))
			{
				bHeld = true;
				Base = Current;
				Applied = Wanted(I, Base);
			}
			OutWrite = Applied;
			return !Same(Current, Applied);
		}

		/** Lets go; returns true and the base when the value must be put back. */
		bool Release(double Current, double& OutWrite)
		{
			const bool bWrite = bHeld && Same(Current, Applied) && !Same(Current, Base);
			OutWrite = Base;
			bHeld = false;
			return bWrite;
		}
	};
}
