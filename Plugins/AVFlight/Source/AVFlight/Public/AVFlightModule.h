// Copyright AetherVoxel. All rights reserved.
//
// AVFlight — WS5. Flight: 6-DOF rigid body at 120 Hz in the planet's rotating frame, aerodynamic
// surfaces, propulsion that depends on the planet's air, fly-by-wire, landing gear, cockpit data
// bus, and the foot <-> seat transition. See Plugins/AVFlight/README.md.
//
// Contracts: consumes IAVEnvironmentQuery, IAVPlanetSurface, IAVSeatOccupant and
// UAVUniversalClockSubsystem::OnFixedStep; provides IAVCockpitBus, FAVCockpitStateEvent,
// IAVInteractable (boarding, cockpit controls) and, while piloted, IAVStreamingFocus and
// IAVListenerContextProvider.

#pragma once

#include "CoreMinimal.h"
#include "Modules/ModuleInterface.h"

AVFLIGHT_API DECLARE_LOG_CATEGORY_EXTERN(LogAVFlight, Log, All);

class FAVFlightModule final : public IModuleInterface
{
public:
	virtual void StartupModule() override {}
	virtual void ShutdownModule() override {}
};
