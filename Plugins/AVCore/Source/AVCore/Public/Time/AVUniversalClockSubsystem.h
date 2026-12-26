// Copyright AetherVoxel. All rights reserved.
//
// UAVUniversalClockSubsystem — owns universal time for the world.
//
// Tick order inside one frame is explicit rather than left to subsystem order:
//   1. Clock advances (real dt * warp, clamped).
//   2. OnFixedStep fires N times at 120 Hz (aircraft physics, orbital integration).
//   3. OnClockAdvanced fires once (frames re-evaluate, SOI checks, rebasing).
// Systems that need universal time subscribe to these instead of ticking on their own.

#pragma once

#include "CoreMinimal.h"
#include "Subsystems/WorldSubsystem.h"
#include "Pure/AVClock.h"
#include "AVUniversalClockSubsystem.generated.h"

DECLARE_MULTICAST_DELEGATE_TwoParams(FAVOnFixedStep, double /*UniversalTime*/, double /*StepSeconds*/);
DECLARE_MULTICAST_DELEGATE_TwoParams(FAVOnClockAdvanced, double /*UniversalTime*/, double /*ScaledDelta*/);

UCLASS()
class AVCORE_API UAVUniversalClockSubsystem final : public UTickableWorldSubsystem
{
	GENERATED_BODY()

public:
	virtual void Tick(float DeltaTime) override;
	virtual TStatId GetStatId() const override;

	UFUNCTION(BlueprintPure, Category = "AetherVoxel|Time")
	double GetUniversalTime() const { return Clock.GetTime(); }

	UFUNCTION(BlueprintPure, Category = "AetherVoxel|Time")
	double GetWarp() const { return Clock.GetWarp(); }

	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Time")
	void SetWarp(double Warp) { Clock.SetWarp(Warp); }

	/** Hold the warp against SetWarp (consoles, tests); below 0 lets go. Anything 64 fixed steps a frame cannot follow falls behind. */
	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Time")
	void ForceWarp(double Warp) { Clock.ForceWarp(Warp); }

	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Time")
	void SetPaused(bool bPaused) { Clock.SetPaused(bPaused); }

	/** Restore from a save. */
	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Time")
	void SetUniversalTime(double Time) { Clock.SetTime(Time); }

	double GetFixedStep() const { return Clock.GetFixedStep(); }
	double GetInterpolationAlpha() const { return Clock.GetAlpha(); }
	int32 GetLastFrameSubsteps() const { return LastSubsteps; }

	FAVOnFixedStep OnFixedStep;
	FAVOnClockAdvanced OnClockAdvanced;

	static UAVUniversalClockSubsystem* Get(const UObject* WorldContext);

protected:
	virtual bool DoesSupportWorldType(const EWorldType::Type WorldType) const override;

private:
	AV::UniversalClock Clock;
	int32 LastSubsteps = 0;
};
