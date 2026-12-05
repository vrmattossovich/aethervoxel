// Copyright AetherVoxel. All rights reserved.
//
// IAVStreamingFocus — anything that wants terrain streamed around it (player character,
// aircraft, cinematic cameras). Implemented by AVPlayer / AVFlight actors or components,
// registered in UAVServiceRegistry under the focus's name; AVVoxel polls all registered foci.

#pragma once

#include "CoreMinimal.h"
#include "UObject/Interface.h"
#include "AVCoreTypes.h"
#include "AVStreamingFocus.generated.h"

UINTERFACE(MinimalAPI, meta = (CannotImplementInterfaceInBlueprint))
class UAVStreamingFocus : public UInterface
{
	GENERATED_BODY()
};

class AVCORE_API IAVStreamingFocus
{
	GENERATED_BODY()

public:
	virtual FAVStreamingFocusInfo GetStreamingFocus() const = 0;
};
