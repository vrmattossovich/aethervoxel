// Copyright AetherVoxel. All rights reserved.
//
// AVFlight — WS5. Flight: 6-DOF rigid body at 120 Hz, aerodynamic surfaces, propulsion, fly-by-wire, landing gear, cockpit data bus.
//
// Contracts: Consumes IAVEnvironmentQuery and UAVUniversalClockSubsystem::OnFixedStep; provides IAVCockpitBus, IAVStreamingFocus, IAVListenerContextProvider while seated.

#pragma once

#include "Modules/ModuleInterface.h"

class FAVFlightModule final : public IModuleInterface
{
public:
	virtual void StartupModule() override {}
	virtual void ShutdownModule() override {}
};
