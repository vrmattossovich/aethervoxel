// Copyright AetherVoxel. All rights reserved.
//
// FAVNearGround — the ground within about 8 m of the player as real, centimetre-fine geometry.
//
// A worker refines the finest terrain batches around the camera (Pure/AVGroundTessellation.h). The
// result is drawn with M_AVTerrainNear, whose vertex shader sinks the surface into footprints, ruts
// and scour, raises their berms and lets stones stand out of the ground (Docs/NearGround.md). In the
// frame a patch appears, the coarse batches stop drawing the triangles it replaces. A terrain commit
// waits a few frames for the patch of its new batches, so the two always change together.
//
// Not Nanite, on purpose: Nanite meshes are built in the editor, and this one is made while playing.
//
// Collision and ray tracing keep the coarse terrain. Nothing here can stall: without the material, on
// the ProceduralMesh or static draw path, or while a job runs, the terrain simply stays as it was.

#pragma once

#include "CoreMinimal.h"
#include "Pure/AVMath.h"
#include "Render/AVRestingPool.h"
#include "Tasks/Task.h"

class AActor;
class FAVTerrainLayer;
class UAVTerrainMeshComponent;
class UMaterialInterface;
class UPrimitiveComponent;
struct FAVTerrainBatch;

class FAVNearGround
{
public:
	~FAVNearGround();

	/**
	 * Game thread, after the layer's own tick. Feet = the point on the ground to refine around and
	 * Velocity its speed (frame-local metres). bWanted false takes the patches down.
	 */
	void Tick(FAVTerrainLayer& Layer, AActor* Owner, const AV::DVec3& Feet, const AV::DVec3& Velocity, bool bWanted,
		TFunctionRef<FVector(const AV::DVec3&)> ToEngine);

	/** Take everything down (before the layer releases its components). */
	void Reset();

	void AddReferencedObjects(FReferenceCollector& Collector);

	int32 NumTriangles() const { return Triangles; }
	int32 NumPatches() const { return Shown.Num(); }
	double LastJobMs() const { return JobMs; }

private:
	/** A displayed batch and the component that draws it. */
	struct FSource
	{
		TWeakObjectPtr<UAVTerrainMeshComponent> Component;
		TSharedPtr<const FAVTerrainBatch> Batch;

		bool IsDisplayed() const;
	};

	struct FRefined
	{
		FSource Source;
		TSharedPtr<const FAVTerrainBatch> Batch; // null: nothing of this source is near
		TSharedPtr<const TArray<uint32>> Rest;   // what the source still draws
	};

	struct FJobResult
	{
		TArray<FRefined> Parts;
		double Ms = 0.0;
	};

	struct FPatch
	{
		TObjectPtr<UAVTerrainMeshComponent> Component;
		FRefined Part;
	};

	UMaterialInterface* GetMaterial();
	UAVTerrainMeshComponent* Acquire(AActor* Owner);
	void Release(TArray<FPatch>& Patches, bool bRestoreSources);
	void Stage(FJobResult&& Result, AActor* Owner, TFunctionRef<FVector(const AV::DVec3&)> ToEngine);
	void Show();
	/** Patches that are replaced stay with their replacements for AV.Voxel.SwapOverlapFrames, like the terrain does. */
	void Leave(TArray<FPatch>&& Patches);
	/** The end of that: hide them, and take the triangles the new patches draw out of the ground under those. */
	void FinishLeaving();

	struct FCut
	{
		FSource Source;
		TSharedPtr<const TArray<uint32>> Rest; // null: the source draws everything again
	};

	TArray<FPatch> Shown;
	TArray<FPatch> Staged; // built and uploaded, shown on the next tick
	AV::DVec3 StagedCentre;
	TArray<FPatch> Leaving;
	TArray<FCut> Cuts;
	uint64 LeavingUntil = 0; // frame
	TAVRestingPool<UAVTerrainMeshComponent> Pool;
	TObjectPtr<UMaterialInterface> Material = nullptr;
	double NextMaterialTry = 0.0;

	UE::Tasks::TTask<TSharedPtr<FJobResult>> Job;
	bool bJob = false;
	bool bJobNext = false;    // refines the set the layer is about to show
	bool bStagedNext = false; // Staged belongs to that set: shown in the frame it swaps in
	AV::DVec3 JobCentre;
	AV::DVec3 ShownCentre;
	bool bStale = true; // the patches no longer match the terrain on screen

	int32 Triangles = 0;
	double JobMs = 0.0;
};
