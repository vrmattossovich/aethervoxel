// Copyright AetherVoxel. All rights reserved.
//
// UAVTerrainMeshComponent — one merged terrain batch (many chunks or shell patches, one
// palette) drawn as a single primitive by a dedicated scene proxy. Replaces
// ProceduralMeshComponent for terrain:
//
//   * Lean vertices, built on a worker: position (float3, cm, relative to the batch origin),
//     packed tangent frame, palette weights 0-3 in vertex colour, 4-7 in two half-float UVs.
//     32 bytes per vertex on the GPU and no fat CPU-side vertex struct.
//   * No game-thread copy: the proxy keeps a shared pointer to the immutable batch and fills
//     the GPU buffers in a render command.
//   * One draw per batch per pass instead of one per chunk (see Pure/AVTerrainClusters.h).
//   * Hardware ray tracing: one BLAS per batch, built once, dynamic TLAS instance (the same
//     route ProceduralMeshComponent uses), gated by the component's bVisibleInRayTracing.
//   * Collision: complex-as-simple triangle mesh, cooked asynchronously from the same batch.
//   * Bounds are symmetric around the component location, so the material's Object Position
//     (the bounds centre) is the batch origin that custom primitive data 8-10 describe.
//
// AVVoxel.Build.cs: AV_VOXEL_WITH_PROXY=0 compiles the scene proxy out (the component then draws
// nothing; set AV.Voxel.Renderer 0 for the clustered ProceduralMeshComponent fallback).

#pragma once

#include "CoreMinimal.h"
#include "Components/MeshComponent.h"
#include "Interfaces/Interface_CollisionDataProvider.h"
#include "Pure/AVMath.h"
#include "AVTerrainMeshComponent.generated.h"

class UBodySetup;
struct FAVTerrainGpu;

/** Immutable merged mesh shared by the component, its scene proxy and the collision cooker. */
struct AVVOXEL_API FAVTerrainBatch
{
	AV::DVec3 Origin;          // frame-local metres
	int32 Lod = 0;
	uint8 Palette[8] = {};
	int32 PaletteCount = 0;
	int32 NumChunks = 0;
	TArray<FVector3f> Positions; // cm, relative to Origin
	TArray<FVector3f> Normals;
	TArray<FColor> Colors;       // palette weights 0-3
	TArray<FVector2f> UV0;       // palette weights 4-5
	TArray<FVector2f> UV1;       // palette weights 6-7
	TArray<uint32> Indices;      // Unreal front-face order
	FVector3f HalfExtent = FVector3f::ZeroVector; // symmetric local bounds, cm
	bool bRayTracing = true;     // false: no BLAS is built (the near ground, which is replaced every metre)

	int64 GetAllocatedBytes() const
	{
		return Positions.GetAllocatedSize() + Normals.GetAllocatedSize() + Colors.GetAllocatedSize() + UV0.GetAllocatedSize() + UV1.GetAllocatedSize()
			+ Indices.GetAllocatedSize() + int64(sizeof(*this));
	}

	/** GPU bytes: position 12 + tangents 8 + 2 half2 UVs 8 + colour 4; 4-byte indices. */
	int64 GetGpuBytes() const { return int64(Positions.Num()) * 32 + int64(Indices.Num()) * 4; }
};

UCLASS(ClassGroup = AetherVoxel, NotBlueprintable, HideCategories = (Object, Activation, Cooking))
class AVVOXEL_API UAVTerrainMeshComponent final : public UMeshComponent, public IInterface_CollisionDataProvider
{
	GENERATED_BODY()

public:
	UAVTerrainMeshComponent(const FObjectInitializer& ObjectInitializer);

	/** Show a new batch (game thread). bCollision cooks a collision mesh asynchronously. */
	void SetBatch(TSharedPtr<const FAVTerrainBatch> InBatch, bool bCollision, bool bStaticDrawPath);

	/** Drop the batch, render state and collision (back to the pool). */
	void ClearBatch();

	const FAVTerrainBatch* GetBatch() const { return Batch.Get(); }

	/**
	 * Draw only these triangles (an index buffer over the batch's vertices); null draws all of them.
	 * The near ground (AVNearGround.h) replaces the others. Collision and ray tracing keep the whole
	 * batch. Forgotten when the batch changes. Not supported on the static draw path.
	 */
	void SetDrawnTriangles(TSharedPtr<const TArray<uint32>> Indices);

	/** True while a requested collision mesh is still cooking. */
	bool IsCollisionPending() const { return bWantsCollision && bCollisionPending; }

	// UPrimitiveComponent
	virtual FPrimitiveSceneProxy* CreateSceneProxy() override;
	virtual UBodySetup* GetBodySetup() override;
	virtual int32 GetNumMaterials() const override { return 1; }
	virtual FMatrix GetRenderMatrix() const override;
	virtual FBoxSphereBounds CalcBounds(const FTransform& LocalToWorld) const override;
	virtual void OnUnregister() override;
	virtual void BeginDestroy() override;

	// IInterface_CollisionDataProvider
	virtual bool GetPhysicsTriMeshData(struct FTriMeshCollisionData* CollisionData, bool InUseAllTriData) override;
	virtual bool ContainsPhysicsTriMeshData(bool InUseAllTriData) const override;
	virtual bool WantsNegXTriMesh() override { return false; }

private:
	/** AV.Voxel.PrebuildGpu: start building the GPU buffers of a hidden component's batch on the render thread. */
	void PrebuildGpu();
	/** Hand an unused prebuilt to the render thread for release. Game thread. */
	void ReleasePrebuilt();
	void UpdateCollision();
	void FinishPhysicsAsyncCook(bool bSuccess, UBodySetup* FinishedBodySetup);
	UBodySetup* CreateBodySetupHelper();

	TSharedPtr<const FAVTerrainBatch> Batch;
	TSharedPtr<const TArray<uint32>> DrawnTriangles;
	bool bNudged = false; // GetRenderMatrix
	bool bWantsCollision = false;
	bool bCollisionPending = false;
	bool bStaticPath = false;
	FAVTerrainGpu* PrebuiltGpu = nullptr;          // owned until a proxy adopts it; released on the render thread
	const FAVTerrainBatch* PrebuiltFor = nullptr;  // the batch it was built from

	UPROPERTY(Transient)
	TObjectPtr<UBodySetup> BodySetup;

	UPROPERTY(Transient)
	TArray<TObjectPtr<UBodySetup>> AsyncBodySetupQueue;
};
