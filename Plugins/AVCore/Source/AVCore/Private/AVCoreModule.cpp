// Copyright AetherVoxel. All rights reserved.

#include "AVCoreModule.h"
#include "Modules/ModuleManager.h"
#include "Quality/AVQualityPreset.h"

DEFINE_LOG_CATEGORY(LogAetherVoxel);

void FAVCoreModule::StartupModule()
{
	AV::Quality::Startup();
	UE_LOG(LogAetherVoxel, Log, TEXT("AVCore started."));
}

void FAVCoreModule::ShutdownModule()
{
	AV::Quality::Shutdown();
}

IMPLEMENT_MODULE(FAVCoreModule, AVCore)
