// Copyright AetherVoxel. All rights reserved.
//
// IAVListenerContextProvider — tells AVAudio which acoustic space the listener is in.
// The possessed pawn (character on foot, or the vehicle while seated) implements it and is
// registered in UAVServiceRegistry; AVAudio reads it every audio update.

#pragma once

#include "CoreMinimal.h"
#include "UObject/Interface.h"
#include "AVCoreTypes.h"
#include "AVListenerContextProvider.generated.h"

UINTERFACE(MinimalAPI, meta = (CannotImplementInterfaceInBlueprint))
class UAVListenerContextProvider : public UInterface
{
	GENERATED_BODY()
};

class AVCORE_API IAVListenerContextProvider
{
	GENERATED_BODY()

public:
	virtual FAVListenerContext GetListenerContext() const = 0;
};
