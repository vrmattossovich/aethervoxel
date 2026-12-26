// Copyright AetherVoxel. All rights reserved.
//
// AVClock.h — the deterministic universal clock.
//
// One double "universal time" (seconds since the save's epoch) drives orbits, body spin,
// day/night, weather seeds and the radio broadcast timelines. Real frame time is scaled by
// the warp factor; simulation that needs a fixed rate (aircraft physics at 120 Hz) consumes
// whole substeps from an accumulator so results do not depend on frame rate.

#pragma once

#include <algorithm>
#include <cstdint>

namespace AV
{
	class UniversalClock
	{
	public:
		static constexpr double MaxRealDelta = 0.25; // clamp hitches so a stall never jumps orbits

		explicit UniversalClock(double StartTime = 0.0, double FixedStep = 1.0 / 120.0)
			: Time(StartTime), Step(FixedStep) {}

		/** Advance by a real-time delta. Returns the number of fixed substeps now due. */
		int32_t Advance(double RealDelta)
		{
			const double Clamped = std::clamp(RealDelta, 0.0, MaxRealDelta);
			const double Scaled = Paused ? 0.0 : Clamped * GetWarp();
			Time += Scaled;
			Accumulator += Scaled;
			int32_t Steps = 0;
			while (Accumulator >= Step && Steps < MaxStepsPerAdvance)
			{
				Accumulator -= Step;
				++Steps;
			}
			if (Steps == MaxStepsPerAdvance)
			{
				Accumulator = 0.0; // spiral-of-death guard: drop the backlog, keep time authoritative
			}
			TotalSteps += static_cast<uint64_t>(Steps);
			return Steps;
		}

		double GetTime() const { return Time; }
		double GetFixedStep() const { return Step; }
		double GetWarp() const { return Forced >= 0.0 ? Forced : Warp; }
		uint64_t GetTotalSteps() const { return TotalSteps; }
		/** Fraction of a substep left over, for interpolating rendered state. */
		double GetAlpha() const { return Accumulator / Step; }

		void SetWarp(double InWarp) { Warp = std::clamp(InWarp, 0.0, MaxWarp); }
		/**
		 * Hold the warp at a value whatever SetWarp asks for: flight sets the warp every frame, so a test or a
		 * console command would last one frame. Below 0 = let go; the last SetWarp counts again.
		 */
		void ForceWarp(double InWarp) { Forced = InWarp < 0.0 ? -1.0 : std::min(InWarp, MaxWarp); }
		void SetPaused(bool bInPaused) { Paused = bInPaused; }
		void SetTime(double InTime) { Time = InTime; Accumulator = 0.0; }

		static constexpr double MaxWarp = 100000.0;
		static constexpr int32_t MaxStepsPerAdvance = 64;

	private:
		double Time = 0.0;
		double Step = 1.0 / 120.0;
		double Accumulator = 0.0;
		double Warp = 1.0;
		double Forced = -1.0;
		bool Paused = false;
		uint64_t TotalSteps = 0;
	};
} // namespace AV
