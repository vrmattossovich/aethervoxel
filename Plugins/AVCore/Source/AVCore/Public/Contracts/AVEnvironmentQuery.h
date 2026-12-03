// Copyright AetherVoxel. All rights reserved.
//
// IAVEnvironmentQuery — gravity, air and weather at a point. Provided by AVCore's reference
// implementation (body models) and later enriched by AVRender's weather; consumed by AVPlayer,
// AVFlight, AVAudio and AVRender. One query service per world, registered in UAVServiceRegistry.

#pragma once

#include "CoreMinimal.h"
#include "UObject/Interface.h"
#include "AVCoreTypes.h"
#include "AVEnvironmentQuery.generated.h"

UINTERFACE(MinimalAPI, meta = (CannotImplementInterfaceInBlueprint))
class UAVEnvironmentQuery : public UInterface
{
	GENERATED_BODY()
};

class AVCORE_API IAVEnvironmentQuery
{
	GENERATED_BODY()

public:
	/** Game thread or physics thread. Must not allocate. */
	virtual FAVEnvironmentSample QueryEnvironment(const FVector& EnginePosition) const = 0;
};
