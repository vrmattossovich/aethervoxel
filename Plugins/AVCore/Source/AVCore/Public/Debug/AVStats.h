// Copyright AetherVoxel. All rights reserved.
//
// AVStats.h — profiling hooks shared by every AetherVoxel plugin.
//
//   stat AetherVoxel          in-game cycle counters
//   csvprofile start/stop     CSV capture (category "AetherVoxel") for the nightly soak
//   Unreal Insights           TRACE_CPUPROFILER_EVENT_SCOPE markers come for free
//
// Usage in any plugin:  AV_SCOPE_CYCLE(STAT_AV_MyThing, AetherVoxel_MyThing);
// after declaring the stat with DECLARE_CYCLE_STAT(TEXT("My thing"), STAT_AV_MyThing, STATGROUP_AetherVoxel);

#pragma once

#include "CoreMinimal.h"
#include "Stats/Stats.h"
#include "ProfilingDebugging/CsvProfiler.h"

DECLARE_STATS_GROUP(TEXT("AetherVoxel"), STATGROUP_AetherVoxel, STATCAT_Advanced);

CSV_DECLARE_CATEGORY_MODULE_EXTERN(AVCORE_API, AetherVoxel);

#define AV_SCOPE_CYCLE(StatId, CsvName) \
	SCOPE_CYCLE_COUNTER(StatId); \
	CSV_SCOPED_TIMING_STAT(AetherVoxel, CsvName)
