// Copyright AetherVoxel. All rights reserved.
//
// UAVStartHoldSubsystem - lets feature plugins do heavy start work behind the start curtain. AVRender's curtain
// writes the phase; AVFlight says which craft are still to be placed (Pure/AVStartHold.h). Without a
// curtain the phase stays Open and nothing changes.

#pragma once

#include "CoreMinimal.h"
#include "HAL/PlatformTime.h"
#include "Subsystems/WorldSubsystem.h"
#include "Pure/AVStartHold.h"
#include "AVStartHoldSubsystem.generated.h"

UCLASS()
class AVCORE_API UAVStartHoldSubsystem final : public UWorldSubsystem
{
	GENERATED_BODY()

public:
	AV::Start::Phase GetPhase() const { return Phase; }
	void SetPhase(AV::Start::Phase InPhase) { Phase = InPhase; }

	void SetPending(AV::Start::Work Work, bool bPending) { Holds.Set(Work, bPending, FPlatformTime::Seconds()); }
	const AV::Start::Holds& GetHolds() const { return Holds; }

private:
	AV::Start::Phase Phase = AV::Start::Phase::Open;
	AV::Start::Holds Holds;
};
