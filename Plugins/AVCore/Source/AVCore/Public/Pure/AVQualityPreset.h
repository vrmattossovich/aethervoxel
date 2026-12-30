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
		// Not here: r.TSR.History.ScreenPercentage 100 (1.0 ms). The project's owner chose the sharper history, so it needs their yes.
		// Sun shadows a little softer (-1.5 is the engine's Epic): 1.0 to 2.8 ms.
		{"r.Shadow.Virtual.ResolutionLodBiasDirectional", Rule::AtLeast, -0.5},
		{"r.Shadow.Virtual.ResolutionLodBiasDirectionalMoving", Rule::AtLeast, -0.5},
		// The shadows of plants stand still (the plants go on swaying): lets the 3D resolution stay 3 points higher, and 59 % of
		// the frames of a forest walk come in 16.7 ms instead of 46 %.
		{"AV.Vegetation.ShadowCache", Rule::Exactly, 1.0},
		// Half the cloud samples: 0.8 to 1.0 ms, a trace of grain at cloud edges. A third is visibly grainy.
		{"AV.Clouds.SampleScale", Rule::AtMost, 0.5},
		// Lumen's gather at half resolution: 0.2 ms.
		{"r.Lumen.ScreenProbeGather.IntegrateDownsampleFactor", Rule::AtLeast, 2.0},
		// Nanite triangles up to 1.5 pixels: 0.4 ms. At 2 the generated palms fall apart.
		{"r.Nanite.MaxPixelsPerEdge", Rule::AtLeast, 1.5},
		// The 3D resolution follows the load: the usual 73 % where the graphics card has time, down to 58 % where a
		// frame would miss 16.7 ms. The card may take 5 % less than that, because the frame is about 0.7 ms longer.
		// While this is on, the menu's resolution scale has no effect.
		{"r.DynamicRes.MinScreenPercentage", Rule::Exactly, 58.0},
		{"r.DynamicRes.MaxScreenPercentage", Rule::Exactly, 73.0},
		{"r.DynamicRes.FrameTimeBudget", Rule::Exactly, 16.7},
		{"r.DynamicRes.TargetedGPUHeadRoomPercentage", Rule::Exactly, 5.0},
		{"r.DynamicRes.OperationMode", Rule::Exactly, 2.0},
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
