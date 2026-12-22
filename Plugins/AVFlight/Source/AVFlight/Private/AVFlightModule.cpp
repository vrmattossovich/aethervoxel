// Copyright AetherVoxel. All rights reserved.

#include "AVFlightModule.h"
#include "AVFlightStats.h"
#include "Modules/ModuleManager.h"

DEFINE_LOG_CATEGORY(LogAVFlight);

DEFINE_STAT(STAT_AV_FlightStep);
DEFINE_STAT(STAT_AV_FlightGround);
DEFINE_STAT(STAT_AV_FlightAircraftTick);
DEFINE_STAT(STAT_AV_SaucerStep);
DEFINE_STAT(STAT_AV_SaucerTick);
DEFINE_STAT(STAT_AV_RocketStep);
DEFINE_STAT(STAT_AV_RocketTick);

IMPLEMENT_MODULE(FAVFlightModule, AVFlight)
