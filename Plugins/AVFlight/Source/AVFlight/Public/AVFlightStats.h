// Copyright AetherVoxel. All rights reserved.
//
// AVFlight cycle stats (stat AetherVoxel) and CSV timings (category AetherVoxel).

#pragma once

#include "Debug/AVStats.h"

DECLARE_CYCLE_STAT_EXTERN(TEXT("Flight: fixed step"), STAT_AV_FlightStep, STATGROUP_AetherVoxel, AVFLIGHT_API);
DECLARE_CYCLE_STAT_EXTERN(TEXT("Flight: ground queries"), STAT_AV_FlightGround, STATGROUP_AetherVoxel, AVFLIGHT_API);
DECLARE_CYCLE_STAT_EXTERN(TEXT("Flight: aircraft tick"), STAT_AV_FlightAircraftTick, STATGROUP_AetherVoxel, AVFLIGHT_API);
DECLARE_CYCLE_STAT_EXTERN(TEXT("Saucer: fixed step"), STAT_AV_SaucerStep, STATGROUP_AetherVoxel, AVFLIGHT_API);
DECLARE_CYCLE_STAT_EXTERN(TEXT("Saucer: tick"), STAT_AV_SaucerTick, STATGROUP_AetherVoxel, AVFLIGHT_API);
DECLARE_CYCLE_STAT_EXTERN(TEXT("Rocket: fixed step"), STAT_AV_RocketStep, STATGROUP_AetherVoxel, AVFLIGHT_API);
DECLARE_CYCLE_STAT_EXTERN(TEXT("Rocket: tick"), STAT_AV_RocketTick, STATGROUP_AetherVoxel, AVFLIGHT_API);
