// Copyright AetherVoxel. All rights reserved.

#pragma once

#include "Modules/ModuleInterface.h"
#include "Logging/LogMacros.h"

AVCORE_API DECLARE_LOG_CATEGORY_EXTERN(LogAetherVoxel, Log, All);

class FAVCoreModule final : public IModuleInterface
{
public:
	virtual void StartupModule() override;
	virtual void ShutdownModule() override;
};
