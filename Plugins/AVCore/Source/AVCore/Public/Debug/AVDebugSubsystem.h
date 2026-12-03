// Copyright AetherVoxel. All rights reserved.
//
// UAVDebugSubsystem — on-screen M0 overlay (AV.Debug.Overlay 1): universal time and warp,
// active frame, rebase origin, focus position in every tier, altitude, environment, substeps.
// Other plugins add lines through AddOverlayLine() without depending on any UI plugin.

#pragma once

#include "CoreMinimal.h"
#include "Subsystems/WorldSubsystem.h"
#include "AVDebugSubsystem.generated.h"

DECLARE_MULTICAST_DELEGATE_OneParam(FAVCollectOverlayLines, TArray<FString>& /*Lines*/);

UCLASS()
class AVCORE_API UAVDebugSubsystem final : public UTickableWorldSubsystem
{
	GENERATED_BODY()

public:
	virtual void Tick(float DeltaTime) override;
	virtual TStatId GetStatId() const override;

	/** Plugins append their own lines (e.g. AVVoxel: chunk counts, queue depth, memory). */
	FAVCollectOverlayLines OnCollectOverlayLines;

protected:
	virtual bool DoesSupportWorldType(const EWorldType::Type WorldType) const override;

private:
	double SmoothedFrameMs = 16.6;
};
