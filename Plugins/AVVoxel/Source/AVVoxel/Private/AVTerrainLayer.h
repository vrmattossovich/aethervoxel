// Copyright AetherVoxel. All rights reserved.
//
// FAVTerrainLayer — turns a complete set of chunk (or shell patch) meshes into visible merged
// batches, with the same "whole set swaps in one frame" guarantee the voxel director had with
// one component per chunk.
//
// Commit pipeline (one commit at a time):
//   1. BeginCommit(target): a worker task groups the target's meshes into clusters
//      (Pure/AVTerrainClusters.h) and diffs them against what is displayed. A cluster whose
//      (chunk, mesh version) signature matches the displayed one is kept as is; every other
//      cluster is merged into one batch per palette group by a few threads (MergeTasks).
//      The game thread only hands the target over.
//   2. Uploading: batches go into hidden pooled components, time-sliced on the game thread.
//      With the custom proxy that is a pointer hand-off; the render thread creates the buffers
//      and the BLAS. Handing over is so cheap that a time budget alone let hundreds of batches
//      through in one frame, and the render thread froze on them: UploadBytesPerFrame bounds it.
//   3. Collision: batches at or below CollisionMaxLod wait (bounded) for their async cook, so
//      the ground under the player never disappears for a frame.
//   4. Swap: in one frame, show the staged batches; the replaced ones stay visible for
//      AV.Voxel.SwapOverlapFrames more frames and are then hidden. Over the next frames the new
//      ones become solid, nearest first, then the replaced ones stop being solid. Those are cleared
//      and pooled a few per frame afterwards, and their memory is freed on a worker.
//
// Meshes are captured as shared pointers at BeginCommit, so an edit during a commit can't tear
// it: the commit finishes with what it started with and the next one picks up the edit.
//
// Configure may run while batches are displayed (AV.Voxel.Restream with new settings): the
// displayed batches stay, with their collision, until the next swap replaces them. Components
// of a renderer type that is no longer selected are destroyed when released, not pooled.

#pragma once

#include "CoreMinimal.h"
#include "Async/Future.h"
#include "AVTerrainCommitItem.h"
#include "Pure/AVMath.h"
#include "Render/AVRestingPool.h"
#include "Tasks/Task.h"
#include "UObject/ObjectPtr.h"
#include "UObject/UObjectGlobals.h"
#include "UObject/WeakObjectPtrTemplates.h"

#include <atomic>
#include <vector>

class AActor;
class UMaterialInterface;
class UPrimitiveComponent;
class UProceduralMeshComponent;
class UAVTerrainMeshComponent;
struct FAVTerrainBatch;
struct FAVVoxelBodyContext;

/** One finished chunk or shell patch mesh in Unreal layout, relative to its origin. */
struct FAVTerrainMesh
{
	TSharedPtr<FAVVoxelBodyContext> Context;
	uint64 Key = 0;
	uint64 RingHash = 0;
	int32 Lod = 0;
	bool bShell = false;
	AV::DVec3 Origin;             // frame-local metres
	double InfluenceRadius = 0.0; // bounding radius incl. the mesher's read margin
	TArray<FVector3f> Vertices;   // cm, relative to Origin
	TArray<FVector3f> Normals;
	TArray<FColor> Colors;        // palette weights 0-3
	TArray<FVector2f> UV0;        // palette weights 4-5
	TArray<FVector2f> UV1;        // palette weights 6-7
	TArray<uint32> Triangles;     // Unreal front-face order
	uint8 Palette[8] = {};
	int32 PaletteCount = 0;
	double MeshMs = 0.0;
	int32 SeamPolygons = 0;
	int32 MissingCells = 0;

	int64 Bytes() const
	{
		return Vertices.GetAllocatedSize() + Normals.GetAllocatedSize() + Colors.GetAllocatedSize() + UV0.GetAllocatedSize() + UV1.GetAllocatedSize()
			+ Triangles.GetAllocatedSize() + int64(sizeof(*this));
	}
};

namespace AVTerrain
{
	/** Terrain materials one primitive can show at once (custom primitive data 0-7). */
	constexpr int32 PaletteSize = 8;
	/** Texture coordinates wrap at this period (m): every terrain texture tile size divides it. */
	constexpr double TextureWrapMetres = 1024.0;

	/**
	 * Pure mesher output -> Unreal layout: positions relative to Origin in cm, per-chunk palette
	 * and per-vertex palette weights, winding flipped for Unreal's front faces when bFlip.
	 */
	void BuildMesh(const std::vector<AV::DVec3>& Positions, const std::vector<float>& Normals, const std::vector<uint8_t>& Materials,
		const std::vector<uint32_t>& Indices, const AV::DVec3& Origin, bool bFlip, FAVTerrainMesh& Out);

	/** Merge a cluster's meshes (sorted by key, non-empty) into one batch per palette group. */
	TArray<TSharedPtr<const FAVTerrainBatch>> MergeCluster(const TArray<TSharedPtr<const FAVTerrainMesh>>& Members, bool bFillGpu);
}

enum class EAVTerrainRenderer : uint8
{
	ProcMesh = 0, // clustered ProceduralMeshComponent (fallback)
	Proxy = 1,    // UAVTerrainMeshComponent + FAVTerrainSceneProxy
};

struct FAVTerrainLayerSettings
{
	int32 ClusterLevels = 1;
	int32 RootLod = 0;
	EAVTerrainRenderer Renderer = EAVTerrainRenderer::Proxy;
	bool bStaticDrawPath = false;
	int32 CollisionMaxLod = -1; // batches at or below get collision; -1 none
	int32 ShadowMaxLod = -1;    // batches above don't cast shadows; -1 all cast
	bool bRayTracing = true;
	double CollisionWaitSeconds = 0.75;
	int64 UploadBytesPerFrame = 8 << 20; // GPU data staged per frame; more if a commit would take over UploadMaxFrames
	int32 UploadMaxFrames = 30;
	int32 MergeTasks = 4;            // clusters merged at the same time; 0 = all of a commit at once
	double CollisionSwapSeconds = 0.002; // per frame, for handing collision over after a swap; 0 = all in the swap frame
};

/** Chunks that appeared (non-empty) and disappeared in a swap, for FAVTerrainChunksChangedEvent. */
struct FAVTerrainChunkDiff
{
	TArray<uint64> Added;
	TArray<uint64> Removed;
};

class FAVTerrainLayer
{
public:
	explicit FAVTerrainLayer(const TCHAR* InName) : Name(InName) {}
	~FAVTerrainLayer();

	/**
	 * Owner actor, material and settings. Aborts a commit in progress; what is displayed stays
	 * until the next swap (which then uses the new settings).
	 */
	void Configure(AActor* InOwner, UMaterialInterface* InMaterial, const FAVTerrainLayerSettings& InSettings);
	const FAVTerrainLayerSettings& GetSettings() const { return Settings; }

	/** AV.Voxel.UploadMBPerFrame; applies from the next commit. */
	void SetUploadBytesPerFrame(int64 Bytes) { Settings.UploadBytesPerFrame = Bytes; }

	/** AV.Voxel.MergeTasks and AV.Voxel.CollisionSwapMs; apply from the next commit and the next swap. */
	void SetPacing(int32 MergeTasks, double CollisionSwapSeconds)
	{
		Settings.MergeTasks = MergeTasks;
		Settings.CollisionSwapSeconds = CollisionSwapSeconds;
	}

	/**
	 * AV.Voxel.RayTracingRange: coarse batches farther than this (metres) from every one of these frame-local
	 * points get no ray tracing geometry. Applies to batches staged from now on.
	 */
	void SetRayTracingRange(TArray<AV::DVec3> Around, double Metres)
	{
		TraceAround = MoveTemp(Around);
		TraceRange = Metres;
	}

	bool IsIdle() const { return Phase == EPhase::Idle; }
	bool HasDisplayed() const { return !DisplayedChunks->IsEmpty(); }

	/** True if Target differs from what is displayed (set or any mesh version). */
	bool NeedsCommit(const TArray<FAVTerrainCommitItem>& Target) const;
	/** One item of that check, for callers that spread it over frames. */
	bool Shows(uint64 Key, uint64 Version) const
	{
		const FChunkState* D = DisplayedChunks->Find(Key);
		return D && D->Version == Version;
	}

	void BeginCommit(TArray<FAVTerrainCommitItem>&& Target);

	/**
	 * Advance the commit. ToEngine maps frame-local metres to engine space. Returns true in the
	 * frame the new set became visible, with the chunk diff.
	 */
	bool Tick(double Deadline, TFunctionRef<FVector(const AV::DVec3&)> ToEngine, FAVTerrainChunkDiff& OutDiff);

	/** Show or hide everything displayed (and what later swaps in). */
	void SetVisible(bool bInVisible);
	bool IsVisible() const { return bVisible; }

	/** Every batch on screen with the component that draws it. */
	void ForEachDisplayed(TFunctionRef<void(UPrimitiveComponent*, const TSharedPtr<const FAVTerrainBatch>&)> Visit) const;

	/**
	 * The near ground (AVNearGround.h) replaces triangles of the batches on screen, so it needs its fine version of
	 * the next set in the very frame that set appears. While bWaits, a commit that is ready to swap waits for
	 * SetNearReady, at most NearWaitSeconds.
	 */
	void SetNearWaits(bool bWaits) { bNearWaits = bWaits; }
	void SetNearReady() { bNearReady = true; }
	/** Everything of the next set is uploaded and hidden: ForEachNext is complete. */
	bool IsNextStaged() const { return Phase == EPhase::WaitingCollision; }
	bool IsNearReady() const { return bNearReady; }
	/** Every batch that will be on screen after the swap. Only while IsNextStaged. */
	void ForEachNext(TFunctionRef<void(UPrimitiveComponent*, const TSharedPtr<const FAVTerrainBatch>&)> Visit) const;

	/** Drop every component and the commit in progress. OutRemoved lists the non-empty chunks. */
	void ReleaseAll(TArray<uint64>* OutRemoved = nullptr);

	void AddReferencedObjects(FReferenceCollector& Collector);

	// Stats
	int32 NumBatches() const { return DisplayedBatchCount; }
	int32 NumChunks() const { return DisplayedChunks->Num(); }
	int64 VisibleTriangles() const { return DisplayedTriangles; }
	int64 VisibleGpuBytes() const { return DisplayedGpuBytes; }
	int32 LastMergedClusters() const { return StatMergedClusters; }
	int32 LastKeptClusters() const { return StatKeptClusters; }
	int32 Commits() const { return StatCommits; }
	int32 CollisionTimeouts() const { return StatCollisionTimeouts; }
	/** Replaced clusters the last swap found still waiting to be cleared; components at rest. */
	int32 LeftRetired() const { return StatLeftRetired; }
	int32 RestingComponents() const { return Pool.Num(); }
	int64 LastStagedBytes() const { return StatStagedBytes; }
	int32 LastStagedFrames() const { return StatStagedFrames; }
	const TCHAR* PhaseName() const;

private:
	enum class EPhase : uint8
	{
		Idle,
		Planning,
		Merging,
		Uploading,
		WaitingCollision,
	};

	struct FCluster
	{
		uint64 Signature = 0;
		TArray<TObjectPtr<UPrimitiveComponent>> Components;
		TArray<TSharedPtr<const FAVTerrainBatch>> Batches;
	};

	/**
	 * The merges of one commit, taken one after the other by a few tasks. One task per cluster put hundreds of them,
	 * and up to 380 MB of new arrays, on every worker at once, and the render thread, which needs the same workers,
	 * stood still for 45 to 65 ms at the start of a commit (Kanpeki, walking).
	 *
	 * They run on their own few threads (FMergeThreads), always the same ones: memory freed by another thread stays
	 * with the thread that allocated it, for its next allocations. Four tasks on any of thirty workers left a quarter
	 * of a commit with each of them, sooner or later.
	 */
	struct FMerges
	{
		TArray<TArray<TSharedPtr<const FAVTerrainMesh>>> Members; // per staged cluster; emptied once merged
		TArray<TArray<TSharedPtr<const FAVTerrainBatch>>> Results;
		TArray<TFuture<void>> Tasks;
		std::atomic<int32> Next{0};
		std::atomic<bool> bCancel{false};
		bool bFillGpu = false;

		void Run();
		bool IsDone() const;
		void Cancel();
	};

	struct FMergeThreads;
	static TSharedPtr<FMergeThreads> GetMergeThreads(int32 Threads);

	struct FStaged
	{
		uint64 Id = 0;
		uint64 Signature = 0;
		FCluster Cluster;
		int32 NextUpload = 0;
	};

	struct FChunkState
	{
		uint64 Version = 0;
		bool bNonEmpty = false;
	};
	using FChunkMap = TMap<uint64, FChunkState>;

	/** What the planning task works out for a commit (off the game thread). */
	struct FPlan
	{
		TArray<FStaged> Staged;
		TSharedPtr<FMerges> Merges; // tasks already launched; same order as Staged
		TSet<uint64> TargetClusters;
		TSharedPtr<const FChunkMap> TargetChunks;
		FAVTerrainChunkDiff Diff;
		int32 Kept = 0;
		int32 Merged = 0;
	};

	static TSharedPtr<FPlan> MakePlan(TArray<FAVTerrainCommitItem>&& Target, const TMap<uint64, uint64>& DisplayedSignatures,
		const TSharedPtr<const FChunkMap>& Shown, int32 ClusterLevels, int32 RootLod, bool bFillGpu, int32 MergeTasks, FMergeThreads* Threads);

	UPrimitiveComponent* Acquire();
	void Release(UPrimitiveComponent* C);
	/** Hide what the last swap replaced (it stays a few frames, AV.Voxel.SwapOverlapFrames). */
	void HideLeaving();
	/** Clear and pool what the last swap hid: at least so many, more while there is time. */
	void DrainRetired(double Deadline, int32 AtLeast);
	bool IsTraced(const FAVTerrainBatch& B) const;
	TArray<AV::DVec3> TraceAround;
	double TraceRange = 0.0; // 0: everything
	void Upload(UPrimitiveComponent* C, const TSharedPtr<const FAVTerrainBatch>& Batch, TFunctionRef<FVector(const AV::DVec3&)> ToEngine);
	bool IsCollisionPending(UPrimitiveComponent* C) const;
	bool WantsCollision(int32 Lod) const { return Settings.CollisionMaxLod >= 0 && Lod <= Settings.CollisionMaxLod; }
	void Swap(FAVTerrainChunkDiff& OutDiff);
	/** Metres from the nearest streaming focus to the batch's box; 0 without a focus. */
	double DistanceToFocus(const FAVTerrainBatch& B) const;
	/** Collision of the last swap: new ground on, then replaced ground off, nearest first, as much as fits in the time
	    set. bAll: whatever is left. NowWithin: new ground nearer than this (m) whatever it takes. */
	void HandOverCollision(bool bAll, double NowWithin = 0.0);
	void AbortCommit();

	const TCHAR* Name;
	FAVTerrainLayerSettings Settings;
	TWeakObjectPtr<AActor> Owner;
	TObjectPtr<UMaterialInterface> Material = nullptr;
	bool bVisible = true;

	EPhase Phase = EPhase::Idle;
	UE::Tasks::TTask<TSharedPtr<FPlan>> PlanTask;
	bool bHasPlanTask = false;
	TArray<FStaged> Staged;
	TSharedPtr<FMerges> Merges;
	TSharedPtr<FMergeThreads> MergeThreads;
	TSet<uint64> TargetClusters;
	TSharedPtr<const FChunkMap> TargetChunks;
	FAVTerrainChunkDiff PendingDiff;
	double CollisionDeadline = 0.0;
	static constexpr double NearWaitSeconds = 0.3;
	bool bNearWaits = false;
	bool bNearReady = false;
	double NearDeadline = 0.0;

	TMap<uint64, FCluster> Displayed;
	TSharedPtr<const FChunkMap> DisplayedChunks = MakeShared<FChunkMap>();
	TAVRestingPool<UPrimitiveComponent> Pool;
	TArray<FCluster> Leaving; // replaced, still visible until LeavingUntil
	uint64 LeavingUntil = 0;  // frame
	uint64 HideAllAt = 0;     // frame in which SetVisible(false) takes effect; 0 = not waiting
	TArray<FCluster> Retired; // hidden after a swap, still to be cleared
	int32 DrainPerFrame = 0;  // clears them within about 40 frames
	static constexpr int32 MaxRetired = 2048; // clusters; a swap that finds more waiting clears the rest itself

	/** Components whose collision changes hands; Displayed, Leaving or Retired keeps them alive. */
	struct FHandOver
	{
		double Distance = 0.0;
		UPrimitiveComponent* Component = nullptr;
	};
	TArray<FHandOver> CollisionOn;  // new ground, nearest last
	TArray<FHandOver> CollisionOff; // replaced ground, nearest last; waits until CollisionOn is empty

	int32 DisplayedBatchCount = 0;
	int64 DisplayedTriangles = 0;
	int64 DisplayedGpuBytes = 0;
	int32 StatMergedClusters = 0;
	int32 StatKeptClusters = 0;
	int32 StatCommits = 0;
	int32 StatCollisionTimeouts = 0;
	int32 StatLeftRetired = 0;
	int64 StatStagedBytes = 0;
	int32 StatStagedFrames = 0;
	int64 UploadBudget = 0; // bytes per frame for this commit
};
