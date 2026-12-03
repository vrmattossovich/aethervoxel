// Copyright AetherVoxel. All rights reserved.
//
// AVUI — WS8. UI and UX: HUD, suit readouts, radio wheel, menus, settings.
//
// Contracts: Consumes IAVCockpitBus / FAVCockpitStateEvent and the other contracts; never includes feature plugins.

#pragma once

#include "Modules/ModuleInterface.h"

class FAVUIModule final : public IModuleInterface
{
public:
	virtual void StartupModule() override {}
	virtual void ShutdownModule() override {}
};
