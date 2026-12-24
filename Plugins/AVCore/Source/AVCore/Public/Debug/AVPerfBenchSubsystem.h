// Copyright AetherVoxel. All rights reserved.
//
// UAVPerfBenchSubsystem — "where does the frame go?" A/B benchmark on the current view.
//
//   AV.Perf.Bench [frames] [profile]
//
// Runs a list of phases. Each phase applies a few console commands (turn one feature off, or switch
// one optimisation back to its old behaviour), waits for the frame to settle, then averages GPU,
// game-thread, render-thread, RHI-thread and frame times over [frames] frames (default 240). The
// previous value of every console variable it touches is restored after its phase. The table goes to
// the log (lines start "AV perf") and to Saved/AetherVoxel/Perf/bench-<time>.csv; with "profile" the
// run ends with one ProfileGPU dump to the log.
//
// AVCore knows nothing about the feature plugins: a phase is just console text, so a phase whose
// variable or command does not exist is reported as "skipped".
// Keep the camera still while it runs (about 4 s a phase at 240 frames).

#pragma once

#include "CoreMinimal.h"
#include "Subsystems/WorldSubsystem.h"
#include "AVPerfBenchSubsystem.generated.h"

UCLASS()
class AVCORE_API UAVPerfBenchSubsystem final : public UTickableWorldSubsystem
{
	GENERATED_BODY()

public:
	virtual void Tick(float DeltaTime) override;
	virtual TStatId GetStatId() const override;

	void Start(int32 FramesPerPhase, bool bProfileGpu);
	bool IsRunning() const { return Phase >= 0; }

protected:
	virtual bool DoesSupportWorldType(const EWorldType::Type WorldType) const override;

private:
	struct FPhase
	{
		FString Name;
		TArray<FString> Apply;   // console text, run when the phase starts
		TArray<FString> Revert;  // console text for commands that are not variables (variables restore themselves)
		TArray<TPair<FString, FString>> Saved; // variable -> previous value
		bool bSkipped = false;
		bool bNeedsRestart = false; // a read-only setting: it cannot be compared while running
		int32 Count = 0;
		double Gpu = 0.0, Game = 0.0, Render = 0.0, Rhi = 0.0, Frame = 0.0;
		TArray<float> GpuSamples;
	};

	void BuildPhases();
	void BeginPhase(FPhase& P);
	void EndPhase(FPhase& P);
	void Report();

	TArray<FPhase> Phases;
	int32 Phase = -1;
	int32 Frame = 0;
	int32 Frames = 240;
	bool bProfile = false;
};
