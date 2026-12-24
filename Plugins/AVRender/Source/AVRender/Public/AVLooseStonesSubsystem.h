// Copyright AetherVoxel. All rights reserved.
//
// UAVLooseStonesSubsystem — loose stones around a walking player (Pure/AVLooseStones.h).
//
// Drawn as Nanite instances of the rocks bound in the vegetation library, scaled down to pebbles and
// hand-sized stones. Only the cells within 9 m exist. Each finds its ground with a few line traces,
// limited per frame; kicked stones follow the ground until they lie still, and stay there until the
// player has left. No physics bodies: nothing here can push the player or a vehicle.

#pragma once

#include "CoreMinimal.h"
#include "Pure/AVLooseStones.h"
#include "Subsystems/WorldSubsystem.h"
#include "AVLooseStonesSubsystem.generated.h"

class UInstancedStaticMeshComponent;
class UStaticMesh;

UCLASS()
class AVRENDER_API UAVLooseStonesSubsystem final : public UTickableWorldSubsystem
{
	GENERATED_BODY()

public:
	virtual void Tick(float DeltaTime) override;
	virtual TStatId GetStatId() const override;

	int32 NumStones() const;

protected:
	virtual bool DoesSupportWorldType(const EWorldType::Type WorldType) const override;

private:
	struct FStone
	{
		AV::Render::Stones::Body Body; // frame-local metres
		FQuat Rotation = FQuat::Identity;
		float Size = 0.05f; // longest side, m
		int32 Mesh = 0;
	};
	struct FCell
	{
		AV::Render::Stones::Cell Id;
		TArray<FStone> Stones;
		double RetryAt = 0.0; // s: the terrain here has no collision yet, look again then
	};
	enum class EGround : uint8 { Missing, Other, Terrain };

	bool ResolveMeshes();
	void Clear();
	/** What lies under a point; the outputs are set for Terrain only. */
	EGround FindGround(const FVector& Engine, const FVector& Up, const AActor* Ignore, FVector& OutPoint, FVector& OutNormal) const;
	void Draw(const AV::DVec3& Centre);

	UPROPERTY(Transient) TObjectPtr<AActor> Owner;
	UPROPERTY(Transient) TArray<TObjectPtr<UStaticMesh>> Meshes;
	UPROPERTY(Transient) TArray<TObjectPtr<UInstancedStaticMeshComponent>> Components;
	TArray<FCell> Cells;
	FName Body;
	double Radius = 0.0; // of the body, m
	AV::DVec3 Anchor;    // frame-local origin of the instances
	bool bHasAnchor = false;
	bool bResolved = false;
	bool bDirty = false;
};
