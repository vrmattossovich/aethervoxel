// Copyright AetherVoxel. All rights reserved.
//
// IAVCockpitBus — the flight data bus. AVFlight implements it on each vehicle; instruments,
// HUD (AVUI) and engine/wind audio (AVAudio) subscribe. State is also published every physics
// substep on the event bus as FAVCockpitStateEvent for push-style consumers.

#pragma once

#include "CoreMinimal.h"
#include "UObject/Interface.h"
#include "AVCoreTypes.h"
#include "AVCockpitBus.generated.h"

UINTERFACE(MinimalAPI, meta = (CannotImplementInterfaceInBlueprint))
class UAVCockpitBus : public UInterface
{
	GENERATED_BODY()
};

class AVCORE_API IAVCockpitBus
{
	GENERATED_BODY()

public:
	virtual const FAVCockpitState& GetCockpitState() const = 0;
};
