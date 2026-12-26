// Copyright AetherVoxel. All rights reserved.
//
// AVStreamBudget.h - when a terrain target that is still meshing gives way to a newer one, and how
// much the newer one may ask for. Pure C++17, no engine types.
//
// A target is shown only when all of it is meshed. Replacing one that is not finished with one at
// least as large never ends: on a busy PC a walker got no new ground for 80 seconds, came to the end
// of the ground that carries them and sank in (Kanpeki, 2026-12-26). So
//   - a target stays while it is still about where the player is, and
//   - one that replaces an unfinished target asks for what this PC has just shown it can mesh.

#pragma once

#include <algorithm>
#include <cstdint>

namespace AV::Voxel::StreamBudget
{
	/** Metres the focus may move before an unfinished target counts as out of date (LOD 0 reaches about 190 m). */
	constexpr double StaleMetres = 48.0;
	/** ...or this many times the retarget time, wherever the focus is. */
	constexpr double PatienceFactor = 4.0;

	/** May a target adopted Age seconds ago, with the focus Moved metres from where it was then, be replaced unfinished? */
	inline bool MayReplace(double Age, double Moved, double RetargetSeconds)
	{
		return Age >= RetargetSeconds && (Moved >= StaleMetres || Age >= RetargetSeconds * PatienceFactor);
	}

	/**
	 * New chunks the replacement may ask for: what gets meshed in half the retarget time, at the pace of the
	 * unfinished target. Never more than before, never under a third of Base, so that it always goes on.
	 */
	inline int32_t AfterUnfinished(int32_t Current, int32_t Meshed, double Age, double RetargetSeconds, int32_t Base)
	{
		const double Pace = Age > 1e-3 ? double(Meshed) / Age : 0.0;
		const int32_t Affordable = int32_t(std::min(Pace * RetargetSeconds * 0.5, 1.0e6));
		const int32_t Least = std::max(1, Base / 3);
		return std::clamp(Affordable, Least, std::max(Current, Least));
	}

	/**
	 * New chunks the target after a finished one may ask for, where the last selection ran out of budget: twice as
	 * many, up to Burst. While the player moves (Speed, m/s) no more than this PC meshes in half the retarget time
	 * at the pace of the last target: near ground on time counts for more than far ground at once.
	 */
	inline int32_t AfterFinished(int32_t Current, int32_t Meshed, double Seconds, double Speed, double RetargetSeconds, int32_t Base, int32_t Burst)
	{
		const int32_t Twice = std::min(std::max(Current, std::max(1, Base / 2)) * 2, std::max(Burst, 1));
		// Few meshes say little about the pace.
		return Speed < 0.5 || Meshed < Base / 3 ? Twice : std::min(Twice, AfterUnfinished(Twice, Meshed, Seconds, RetargetSeconds, Base));
	}
} // namespace AV::Voxel::StreamBudget
