// Copyright AetherVoxel. All rights reserved.
//
// AVStartHold.h - what the start curtain still waits for once the place behind it stands. Pure C++17, no
// engine types. Used by Services/AVStartHoldSubsystem.h.

#pragma once

#include <cstdint>

namespace AV::Start
{
	enum class Phase : uint8_t
	{
		Open,       // the player sees the world: no curtain, or it has risen
		Loading,    // behind the curtain, the ground and the plants are still coming
		PlaceStands // behind the curtain, and what is put on the ground now finds it finished
	};

	/** Work that costs whole frames and is better done behind the curtain. */
	enum class Work : uint8_t { Aircraft, Saucer, Rocket, Count };

	/** Seconds the picture stays black after the last work: its meshes reach the graphics card over the next frames. */
	constexpr double AfterSeconds = 0.5;

	class Holds
	{
	public:
		void Set(Work W, bool bPending, double Now)
		{
			const uint32_t Bit = 1u << uint32_t(W);
			if (!bPending && (Pending & Bit) != 0)
			{
				LastEnd = Now;
			}
			Pending = bPending ? Pending | Bit : Pending & ~Bit;
		}

		bool IsPending(Work W) const { return (Pending & (1u << uint32_t(W))) != 0; }

		/** Does the curtain stay down? Never longer than Limit seconds past ReadyAt, when all else was ready. */
		bool Waits(double Now, double ReadyAt, double Limit) const
		{
			return Now - ReadyAt < Limit && (Pending != 0 || Now - LastEnd < AfterSeconds);
		}

	private:
		uint32_t Pending = 0;
		double LastEnd = -1.0e9;
	};
} // namespace AV::Start
