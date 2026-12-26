// Copyright AetherVoxel. All rights reserved.

#include "Time/AVUniversalClockSubsystem.h"
#include "Debug/AVStats.h"
#include "Engine/World.h"
#include "Engine/Engine.h"
#include "HAL/IConsoleManager.h"

DECLARE_CYCLE_STAT(TEXT("Clock tick"), STAT_AV_ClockTick, STATGROUP_AetherVoxel);

static FAutoConsoleCommandWithWorldAndArgs GAVClockWarpCmd(
	TEXT("AV.Clock.Warp"),
	TEXT("AV.Clock.Warp <factor> — hold the universal time warp (0..100000); 1 gives it back to the flight computer."),
	FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
	{
		if (UAVUniversalClockSubsystem* Clock = World ? World->GetSubsystem<UAVUniversalClockSubsystem>() : nullptr)
		{
			if (Args.Num() > 0)
			{
				const double Warp = FCString::Atod(*Args[0]);
				Clock->ForceWarp(Warp == 1.0 ? -1.0 : Warp);
			}
		}
	}));

void UAVUniversalClockSubsystem::Tick(float DeltaTime)
{
	AV_SCOPE_CYCLE(STAT_AV_ClockTick, ClockTick);

	const double Before = Clock.GetTime();
	LastSubsteps = Clock.Advance(DeltaTime);

	// Substeps are timestamped at their end so consumers integrate to a known time.
	const double Step = Clock.GetFixedStep();
	const double FirstStepEnd = Clock.GetTime() - Clock.GetAlpha() * Step - (LastSubsteps - 1) * Step;
	for (int32 I = 0; I < LastSubsteps; ++I)
	{
		OnFixedStep.Broadcast(FirstStepEnd + I * Step, Step);
	}
	OnClockAdvanced.Broadcast(Clock.GetTime(), Clock.GetTime() - Before);
}

TStatId UAVUniversalClockSubsystem::GetStatId() const
{
	RETURN_QUICK_DECLARE_CYCLE_STAT(UAVUniversalClockSubsystem, STATGROUP_Tickables);
}

bool UAVUniversalClockSubsystem::DoesSupportWorldType(const EWorldType::Type WorldType) const
{
	return WorldType == EWorldType::Game || WorldType == EWorldType::PIE;
}

UAVUniversalClockSubsystem* UAVUniversalClockSubsystem::Get(const UObject* WorldContext)
{
	const UWorld* World = GEngine ? GEngine->GetWorldFromContextObject(WorldContext, EGetWorldErrorMode::ReturnNull) : nullptr;
	return World ? World->GetSubsystem<UAVUniversalClockSubsystem>() : nullptr;
}
