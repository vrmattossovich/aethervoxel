// Copyright AetherVoxel. All rights reserved.
//
// AVParking.h — where a craft may be parked relative to the player: never on the way straight ahead.
//
// Pure C++17, no Unreal types.

#pragma once

#include <cmath>

namespace AV::Parking
{
	/** Half the width (m) of the lane ahead of the player that stays free: the saucer's 7 m rim and as much again. */
	constexpr double LaneHalfWidth = 14.0;

	/** True if a craft R metres away, Angle radians off the player's forward direction, would stand in that lane. */
	inline bool InWalkingLane(double R, double Angle, double HalfWidth = LaneHalfWidth)
	{
		return std::cos(Angle) > 0.0 && R * std::fabs(std::sin(Angle)) < HalfWidth;
	}
}
