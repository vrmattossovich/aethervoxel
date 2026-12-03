// Copyright AetherVoxel. All rights reserved.

#include "AVCoreModule.h"
#include "Modules/ModuleManager.h"

DEFINE_LOG_CATEGORY(LogAetherVoxel);

void FAVCoreModule::StartupModule()
{
	UE_LOG(LogAetherVoxel, Log, TEXT("AVCore started."));
}

void FAVCoreModule::ShutdownModule()
{
}

IMPLEMENT_MODULE(FAVCoreModule, AVCore)
