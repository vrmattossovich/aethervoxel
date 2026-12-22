// Copyright AetherVoxel. All rights reserved.
//
// UAVFrameSubsystem — the IFrameProvider contract: one active frame, explicit handoffs,
// floating-origin rebasing, and every coordinate conversion between tiers.
//
//   Engine (UU, cm)  --(+ RebaseOrigin, x0.01)-->  FrameLocal (m, rotating with the body)
//   FrameLocal       --(active FrameState)----->  System (m, star-centred)
//
// Per clock advance (UAVUniversalClockSubsystem::OnClockAdvanced):
//   1. Re-evaluate every registered frame at the new universal time.
//   2. SOI check on the focus anchor; hand off if it now belongs to another frame.
//   3. Rebase the engine origin if the focus is more than AV.Frames.RebaseThreshold from it.
//
// Terrain and other non-anchored actors belong to a specific body: they listen for
// FAVFrameHandoffEvent and rebuild/unload themselves. Rebasing, in contrast, moves the whole
// world (UWorld::SetNewWorldOrigin), so nothing needs to listen for it except caches that hold
// engine-space positions.

#pragma once

#include "CoreMinimal.h"
#include "Subsystems/WorldSubsystem.h"
#include "Pure/AVCoordinates.h"
#include "Pure/AVFrames.h"
#include "Frames/AVFrameSource.h"
#include "AVFrameSubsystem.generated.h"

class UAVFrameAnchorComponent;

namespace AV
{
	inline const FName SystemFrameId(TEXT("System"));
}

UCLASS()
class AVCORE_API UAVFrameSubsystem final : public UWorldSubsystem
{
	GENERATED_BODY()

public:
	virtual void Initialize(FSubsystemCollectionBase& Collection) override;
	virtual void Deinitialize() override;
	/** Turns off UE's KillZ / world-bounds checks: a floating-origin planet has no "below the world"
	 *  (a seated pilot more than 10.5 km "under" the engine origin between rebases was destroyed). */
	virtual void OnWorldBeginPlay(UWorld& InWorld) override;

	// --- Frame registry --------------------------------------------------------------------

	void RegisterFrame(FName FrameId, TSharedRef<const IAVFrameSource> Source);
	void UnregisterFrame(FName FrameId);
	bool HasFrame(FName FrameId) const { return Frames.Contains(FrameId); }

	/** Set the active frame at startup or load, without carrying anchors across. */
	void SetActiveFrameImmediate(FName FrameId, const AV::DVec3& InitialRebaseOrigin = {});

	/** Hand off to another frame now, carrying every anchored actor across. */
	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Frames")
	bool RequestHandoff(FName ToFrame);

	/**
	 * Is the focus inside FrameId's sphere of influence (with the entry hysteresis)? A handoff to
	 * a frame the focus is not inside is undone by the automatic SOI selection on the next update,
	 * so tools should check this first (AV.Frames.Handoff refuses otherwise).
	 */
	bool IsFocusInsideSoi(FName FrameId) const;

	/**
	 * Debug/tools: hand off to ToFrame (may be the active frame) with the focus actor moved to
	 * FrameLocalPosition at rest relative to that frame; other anchors are carried across
	 * unchanged. The engine origin is re-centred on the new position, so jumps of any distance
	 * stay jitter-free. Publishes FAVFrameHandoffEvent (FromFrame == ToFrame for a same-body jump).
	 */
	bool TeleportFocus(FName ToFrame, const AV::DVec3& FrameLocalPosition);

	UFUNCTION(BlueprintPure, Category = "AetherVoxel|Frames")
	FName GetActiveFrameId() const { return ActiveFrameId; }

	const AV::FrameState& GetActiveFrameState() const { return ActiveState; }
	bool GetFrameState(FName FrameId, AV::FrameState& Out) const;
	const AV::BodyEnvironmentModel* GetActiveEnvironmentModel() const;

	// --- Conversions -------------------------------------------------------------------------

	AV::DVec3 EngineToFrameLocal(const FVector& EngineUU) const;
	FVector FrameLocalToEngine(const AV::DVec3& FrameLocalM) const;

	AV::KinematicState EngineToSystem(const FVector& PosUU, const FVector& VelUU) const;
	void SystemToEngine(const AV::KinematicState& System, FVector& OutPosUU, FVector& OutVelUU) const;

	const AV::DVec3& GetRebaseOrigin() const { return Rebase.RebaseOrigin; }

	// --- Anchors -----------------------------------------------------------------------------

	void RegisterAnchor(UAVFrameAnchorComponent* Anchor);
	void UnregisterAnchor(UAVFrameAnchorComponent* Anchor);
	UAVFrameAnchorComponent* GetFocus() const;

	/** For tests and tools: run SOI + rebase logic for the current time. */
	void UpdateNow();

	static UAVFrameSubsystem* Get(const UObject* WorldContext);

protected:
	virtual bool DoesSupportWorldType(const EWorldType::Type WorldType) const override;

private:
	struct FFrameEntry
	{
		TSharedRef<const IAVFrameSource> Source;
		AV::FrameState State;
	};

	void OnClockAdvanced(double UniversalTime, double ScaledDelta);
	void EvaluateFrames(double UniversalTime);
	FName SelectFrameForFocus() const;
	bool HandoffInternal(FName ToFrame, const AV::DVec3* FocusPositionOverride);
	void MaybeRebase();
	void ShiftWorld(const AV::DVec3& ShiftM);

	TMap<FName, FFrameEntry> Frames;
	TArray<TWeakObjectPtr<UAVFrameAnchorComponent>> Anchors;

	FName ActiveFrameId = AV::SystemFrameId;
	AV::FrameState ActiveState;
	AV::RebaseState Rebase;
	double CurrentTime = 0.0;
	/** Real time of the last handoff: automatic SOI handoffs wait AV.Frames.HandoffCooldown after it. */
	double LastHandoffRealTime = -1e30;
	FDelegateHandle ClockHandle;
};
