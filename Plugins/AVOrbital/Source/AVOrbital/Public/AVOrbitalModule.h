// Copyright AetherVoxel. All rights reserved.
//
// AVOrbital — WS6. The star system on Keplerian rails (frame sources for every body), patched-conic
// prediction, time warp on rails, the cruise drive, the planet <-> moon autopilot, entry heating
// and distant-body impostors. See Plugins/AVOrbital/README.md.
//
// Contracts: provides IAVFrameSource implementations to UAVFrameSubsystem, IAVOrbitalNavigation and
// FAVOrbitalStateEvent; consumes IAVOrbitalVehicle (AVFlight), IAVPlanetDescription (AVPlanetGen),
// UAVUniversalClockSubsystem and UAVFrameSubsystem.

#pragma once

#include "CoreMinimal.h"
#include "Modules/ModuleInterface.h"

AVORBITAL_API DECLARE_LOG_CATEGORY_EXTERN(LogAVOrbital, Log, All);

class FAVOrbitalModule final : public IModuleInterface
{
public:
	virtual void StartupModule() override {}
	virtual void ShutdownModule() override {}
};
