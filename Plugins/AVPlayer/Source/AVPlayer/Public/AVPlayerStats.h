// Copyright AetherVoxel. All rights reserved.
//
// AVPlayer cycle stats (stat AetherVoxel) and CSV timings (category AetherVoxel).

#pragma once

#include "Debug/AVStats.h"

DECLARE_CYCLE_STAT_EXTERN(TEXT("Player: gravity + environment"), STAT_AV_PlayerGravity, STATGROUP_AetherVoxel, AVPLAYER_API);
DECLARE_CYCLE_STAT_EXTERN(TEXT("Player: character tick"), STAT_AV_PlayerTick, STATGROUP_AetherVoxel, AVPLAYER_API);
DECLARE_CYCLE_STAT_EXTERN(TEXT("Player: camera rig"), STAT_AV_PlayerCamera, STATGROUP_AetherVoxel, AVPLAYER_API);
DECLARE_CYCLE_STAT_EXTERN(TEXT("Player: interaction trace"), STAT_AV_PlayerInteraction, STATGROUP_AetherVoxel, AVPLAYER_API);
