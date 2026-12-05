// Copyright AetherVoxel. All rights reserved.
//
// AAVVoxelDebugPawn — free-flying pawn for the WS1 deliverable: fly around the 500 km planet
// and watch chunks stream. It is the frame focus (drives rebasing and SOI handoffs) and a
// registered IAVStreamingFocus with velocity look-ahead. Speed scales with altitude so the
// ground and orbit are both reachable (AV.Voxel.DebugPawnSpeedPerMetre, clamped).

#pragma once

#include "CoreMinimal.h"
#include "GameFramework/DefaultPawn.h"
#include "Contracts/AVStreamingFocus.h"
#include "AVVoxelDebugPawn.generated.h"

class UAVFrameAnchorComponent;

UCLASS()
class AVVOXEL_API AAVVoxelDebugPawn : public ADefaultPawn, public IAVStreamingFocus
{
	GENERATED_BODY()

public:
	AAVVoxelDebugPawn();

	virtual FAVStreamingFocusInfo GetStreamingFocus() const override;
	virtual void Tick(float DeltaSeconds) override;

	/** Metres per second at 1 m altitude; speed = altitude * this, clamped to [MinSpeed, MaxSpeed]. */
	UPROPERTY(EditAnywhere, Category = "AetherVoxel|Debug") float SpeedPerMetre = 1.0f;
	UPROPERTY(EditAnywhere, Category = "AetherVoxel|Debug") float MinSpeed = 10.0f;
	UPROPERTY(EditAnywhere, Category = "AetherVoxel|Debug") float MaxSpeed = 20000.0f;

protected:
	virtual void BeginPlay() override;
	virtual void EndPlay(const EEndPlayReason::Type Reason) override;

private:
	UPROPERTY(VisibleAnywhere, Category = "AetherVoxel|Debug") TObjectPtr<UAVFrameAnchorComponent> FrameAnchor;
};
