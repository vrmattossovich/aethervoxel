// Copyright AetherVoxel. All rights reserved.
//
// UAVVoxelWorldSubsystem — the WS1 streaming director. Streams the active body's terrain
// around every IAVStreamingFocus (or the player camera when none is registered).
//
// Two representations, one visible at a time:
//   * Voxel terrain (near the ground): the cube-sphere octree of 32^3 Surface Nets chunks.
//   * Heightfield shell (above AV.Voxel.ShellAltitude x radius): a quadtree of 2D patches,
//     prepared in the background on the way up and shown until the voxel terrain is ready on
//     the way down (Pure/AVHeightShell.h).
//
// Per frame, game thread (budget AV.Voxel.GameThreadBudgetMs; target 1.5 ms in total):
//   1. Follow the active frame. On a handoff (or a new density provider) drop the old body.
//   2. Gather foci (with the camera's view cone for frustum priority) and pick the mode.
//   3. Drain finished mesh jobs into the mesh caches.
//   4. Every AV.Voxel.SelectInterval s, launch background selections (octree and/or shell
//      quadtree): screen-space error, hysteresis, a new-chunk budget, 2:1 balance.
//   5. Launch mesh jobs for target leaves whose mesh is missing, highest error first.
//   6. When every target leaf is meshed, a terrain layer (AVTerrainLayer.h) merges changed
//      clusters on workers, uploads them into hidden pooled components (time-sliced), waits for
//      near-ground collision, then swaps the whole set in one frame. The visible terrain is
//      always one complete, watertight leaf set: no holes while streaming.
//
// Rendering: merged batches drawn by UAVTerrainMeshComponent's scene proxy (one draw per
// cluster and palette group instead of one per chunk); AV.Voxel.Renderer 0 falls back to
// clustered ProceduralMeshComponents.
//
// Coordinates: meshes are generated in frame-local metres and placed at
// FrameLocalToEngine(batch origin). Origin rebasing moves them with the world.
//
// Edits are an op log per body (AV::Voxel::EditStore), saved to
// Saved/AetherVoxel/Deltas/<Body>.avdelta. Chunks with many ops keep a baked grid (a cache,
// bit-identical to replaying the log) so re-meshing doesn't replay every op.

#pragma once

#include "CoreMinimal.h"
#include "AVTerrainCommitItem.h"
#include "Subsystems/WorldSubsystem.h"
#include "Containers/Queue.h"
#include "Async/Future.h"
#include "Events/AVEventBus.h"
#include "Pure/AVVoxelLattice.h"
#include "Pure/AVVoxelEdits.h"
#include "Pure/AVVoxelOctree.h"
#include <unordered_set>
#include "AVVoxelWorldSubsystem.generated.h"

class UMaterialInterface;
class FAVNearGround;
class FAVTerrainLayer;
class IAVDensitySource;
struct FAVVoxelBodyContext;
struct FAVTerrainMesh;
struct FAVVoxelSelectionResult;
struct FAVShellSelectionResult;

UENUM(BlueprintType)
enum class EAVVoxelEditMode : uint8
{
	Dig,
	Build,
	Paint,
};

UCLASS()
class AVVOXEL_API UAVVoxelWorldSubsystem final : public UTickableWorldSubsystem
{
	GENERATED_BODY()

public:
	virtual void Initialize(FSubsystemCollectionBase& Collection) override;
	virtual void Deinitialize() override;
	virtual void OnWorldBeginPlay(UWorld& InWorld) override;
	virtual void Tick(float DeltaTime) override;
	virtual TStatId GetStatId() const override;
	static void AddReferencedObjects(UObject* InThis, FReferenceCollector& Collector);

	static UAVVoxelWorldSubsystem* Get(const UObject* WorldContext);

	// --- Edits (game thread) -------------------------------------------------------------------

	/** Apply a sphere edit at an engine-space position (cm). Radius in metres. */
	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Voxel")
	bool EditSphere(FVector EnginePosition, float RadiusMetres, EAVVoxelEditMode EditMode, uint8 Material = 1, float SmoothMetres = 0.25f);

	/** Apply an oriented box edit. Half extents in metres. */
	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Voxel")
	bool EditBox(FVector EnginePosition, FRotator Rotation, FVector HalfExtentsMetres, EAVVoxelEditMode EditMode, uint8 Material = 1, float SmoothMetres = 0.0f);

	/** Apply a raw op (frame-local metres) to the active body. Server/replication entry point. */
	bool ApplyEditOp(const AV::Voxel::EditOp& Op);

	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Voxel")
	bool SaveEdits();

	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Voxel")
	bool LoadEdits();

	/**
	 * Re-mesh every chunk with the current settings (keeps edits). The terrain on screen, and its
	 * collision, stays until the re-meshed set swaps in, so nothing under the player disappears.
	 */
	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Voxel")
	void Restream();

	// --- Introspection -------------------------------------------------------------------------

	FName GetActiveBody() const { return ActiveBody; }
	int32 GetVisibleChunkCount() const;
	int32 GetJobsInFlight() const;
	int32 GetPendingMeshCount() const { return PendingMeshes; }
	/** True while the heightfield shell, not the voxel terrain, is what is drawn. */
	bool IsShellVisible() const { return Mode == ETerrainMode::Shell; }
	/**
	 * True once the voxel terrain on screen is the converged leaf set for the current view:
	 * nothing pending, nothing uploading, and the last selection did not run out of budget.
	 * (The overlay's "idle" used to say only that the upload layer was free.)
	 */
	bool IsStreamingSettled() const { return bSettled; }
	const AV::Voxel::CubeSphereLattice* GetLattice() const;

protected:
	virtual bool DoesSupportWorldType(const EWorldType::Type WorldType) const override;

private:
	struct FCachedMesh
	{
		uint64 RingHash = 0;
		uint64 Version = 0;
		uint64 LastUsedFrame = 0;
		uint64 TargetEpoch = 0; // the target that uses it (voxel meshes)
		int64 Bytes = 0;
		TSharedPtr<const FAVTerrainMesh> Mesh;
	};

	struct FTargetLeaf
	{
		uint64 Key = 0;
		AV::Voxel::LodRing Ring;
		uint64 RingHash = 0;
		uint64 Version = 0; // of Mesh
		TSharedPtr<const FAVTerrainMesh> Mesh; // null until ScheduleJobs finds it in the cache
	};

	enum class ETerrainMode : uint8
	{
		Voxel,
		Shell,
	};

	void FollowActiveFrame();
	TSharedPtr<FAVVoxelBodyContext> MakeBodyContext(FName Body, IAVDensitySource* Density) const;
	void RestreamInPlace();
	void ResetBody();
	void ConfigureLayers(bool bResetVisibility = true);
	void UpdateMode();
	void DrainResults(double Deadline);
	void MaybeStartSelection(double Now);
	void AdoptSelection();
	void ScheduleJobs();
	void MaybeBeginVoxelCommit();
	void MaybeStartShellSelection(double Now);
	void AdoptShellSelection();
	void ScheduleShellJobs();
	void MaybeBeginShellCommit();
	void TickLayers(double Deadline);
	void TickNearGround();
	void DropVoxelDisplay();
	void ClearTarget();
	void PublishChunkEvent(const TArray<uint64>& Added, const TArray<uint64>& Removed, bool bReset);
	void EvictCaches();
	void InvalidateRegion(const AV::DVec3& Centre, double Radius);
	void GatherFoci(std::vector<AV::Voxel::StreamingFocus>& Out, double& OutViewScale);
	void CollectOverlay(TArray<FString>& Lines) const;
	int32 MaxJobs() const;
	int32 CurrentNewChunkBudget() const;
	void StartSettleEpoch(double Now, const TCHAR* Why);
	void TrackFocusJumps(float DeltaTime, double Now);
	void UpdateSettled(double Now);
	double ShellAltitude() const;

	UMaterialInterface* GetTerrainMaterial();
	AV::Voxel::EditStore& EditsFor(FName Body);
	FString DeltaPath(FName Body) const;

	// Active body
	FName ActiveBody;
	UPROPERTY() TObjectPtr<UObject> DensityObject;
	/** Density providers kept alive until the jobs that use them finish. */
	UPROPERTY() TArray<TObjectPtr<UObject>> RetiredDensityObjects;
	TSharedPtr<FAVVoxelBodyContext> Context;
	TArray<TSharedPtr<FAVVoxelBodyContext>> RetiredContexts;

	// Edits per body, kept across handoffs.
	TMap<FName, TSharedPtr<AV::Voxel::EditStore>> EditStores;

	// Foci this frame
	std::vector<AV::Voxel::StreamingFocus> Foci;
	double ViewScale = 640.0;
	double FocusAltitude = 0.0;
	ETerrainMode Mode = ETerrainMode::Voxel;
	bool bVoxelActive = true;
	bool bShellActive = false;

	// Voxel leaf sets. Trees are immutable once built and shared with the selection worker.
	TSharedPtr<const AV::Voxel::VoxelOctree> Committed;
	TArray<FTargetLeaf> Target;
	TSharedPtr<const AV::Voxel::VoxelOctree> TargetTree;
	TSharedPtr<const AV::Voxel::VoxelOctree> CommittingTree;
	TFuture<TSharedPtr<FAVVoxelSelectionResult>> SelectionFuture;
	bool bSelectionInFlight = false;
	int32 SelectionCommitStamp = 0; // CommitsDone when the in-flight selection started
	double LastSelectionTime = -1e9;
	bool bSelectSoon = true;
	float PixelErrorScale = 1.0f; // GPU budget governor

	// Settling: adaptive new-chunk budget and the honest "settled" state.
	int32 NewChunkBudget = 0;        // current budget (AV.Voxel.MaxNewChunks .. MaxNewChunksBurst)
	int32 PeakNewChunkBudget = 0;
	int32 LastSelectionNewNodes = 0;
	int32 WaitingMerges = 0;         // of the adopted selection, see SelectionSettings::MergeReserve
	bool bAdoptedLimited = false;    // the adopted selection ran out of budget
	bool bTargetShown = false;       // the adopted target is what is displayed
	bool bSettled = false;
	bool bSettleLogged = false;
	double SettleEpochStart = -1.0;  // FPlatformTime seconds of the last arrival / teleport / restream
	FString SettleEpochReason;
	int32 SettleEpochCommits = 0;
	AV::DVec3 LastFocusPosition;
	bool bHasLastFocus = false;
	double FocusSpeed = 0.0;         // m/s, first focus
	bool bForceSelect = false;       // select now even if the target is still meshing (teleport)
	// Per-step timing for the commit log (FPlatformTime seconds / ms).
	double SelectionStartTime = 0.0;
	double StepAdoptTime = 0.0;
	AV::DVec3 StepFocus;             // where the player was then
	int32 StepMeshes = 0;            // chunks meshed since
	bool bReplacesUnfinished = false; // the selection in flight or adopted last
	int32 TargetsReplaced = 0;       // unfinished, since the start
	double StepMeshedTime = -1.0;
	double StepCommitTime = 0.0;
	double StepSelectMs = 0.0;
	double StepSelectWorkerMs = 0.0;
	FString CommittedLodHistogram;   // " lod:count ..." of Committed
	FString TargetLodHistogram;      // the same of TargetTree (made by the selection worker)
	FString CommittingLodHistogram;

	// Voxel meshes
	TMap<uint64, FCachedMesh> MeshCache;
	TMap<uint64, uint64> JobsInFlight; // key -> ring hash
	TSharedPtr<TQueue<TSharedPtr<FAVTerrainMesh>, EQueueMode::Mpsc>, ESPMode::ThreadSafe> Results;
	TSet<uint64> StaleJobs; // in-flight jobs started before an edit touched them
	int64 MeshCacheBytes = 0;
	uint64 NextVersion = 1;
	int32 PendingMeshes = 0;

	// Per-frame work runs only when its inputs changed (target, meshes, layer state).
	bool bVoxelScheduleDirty = true;
	bool bVoxelFullScan = true;       // next schedule starts walking the whole target
	int32 ScanNext = INDEX_NONE;     // that walk's next leaf, a slice per frame; INDEX_NONE when none runs
	TArray<int32> PendingLeaves;     // Target indices still waiting for a mesh
	bool bVoxelJobLimitHit = false;
	bool bVoxelCommitDirty = true;
	// The commit check walks the target too (30k leaves, 18 ms in one go): a slice per frame.
	TArray<FAVTerrainCommitItem> CommitItems;
	int32 CommitNext = 0;
	bool bCommitDiffers = false;
	uint64 LeavesRevision = 1;       // changes with the target and with any leaf's mesh
	uint64 TargetEpoch = 1;          // changes with the target only
	uint64 CommitRevision = 0;       // LeavesRevision the items (then the running commit) were made from
	bool bShellScheduleDirty = true;
	bool bShellJobLimitHit = false;
	bool bShellCommitDirty = true;

	// Heightfield shell
	TMap<uint64, FCachedMesh> ShellCache;
	TSet<uint64> ShellJobs;
	TArray<uint64> ShellTarget; // highest error first
	std::unordered_set<uint64_t> ShellInterior;
	TFuture<TSharedPtr<FAVShellSelectionResult>> ShellSelectionFuture;
	bool bShellSelectionInFlight = false;
	double LastShellSelectionTime = -1e9;
	int64 ShellCacheBytes = 0;
	int32 ShellPending = 0;

	// Display
	TSharedPtr<FAVTerrainLayer> VoxelLayer;
	TSharedPtr<FAVTerrainLayer> ShellLayer;
	/** Fine, displaced ground around the player (Docs/NearGround.md). */
	TSharedPtr<FAVNearGround> NearGround;
	UPROPERTY() TObjectPtr<AActor> BodyActor;
	UPROPERTY() TObjectPtr<UMaterialInterface> TerrainMaterial;

	// Stats
	uint64 FrameCounter = 0;
	double SmoothedGameThreadMs = 0.0;
	double PeakGameThreadMs = 0.0;
	int32 CommitsDone = 0;
	int32 ModeSwitches = 0;
	uint64 VoxelDropAt = 0; // frame in which the voxel display goes, the shell having taken over; 0 = not waiting
	FDelegateHandle OverlayHandle;
	FAVEventHandle HandoffHandle;
	FAVEventHandle ServiceHandle;
	bool bResetRequested = false;
	bool bRestreamRequested = false;
	/** Swap hitch measurement: worst frame time over the frames after a swap. */
	int32 SwapHitchFrames = 0;
	double SwapHitchMaxMs = 0.0;
	double StageHitchMaxMs = 0.0; // worst frame of the running commit before its swap
	double SwapStageMs = 0.0;     // the same of the commit being logged
	double SwapHitchGameMs = 0.0, SwapHitchRenderMs = 0.0, SwapHitchGpuMs = 0.0; // worst of each over those frames
	double SwapShowMs = 0.0, SwapPublishMs = 0.0;                              // game thread, the swap frame itself
	int32 SwapHitchCommit = 0;
	int32 SwapHitchAdded = 0;
	int32 SwapHitchRemoved = 0;
	/** AV.Voxel.ChurnSeconds stress test state. */
	double ChurnLast = 0.0;
	int32 ChurnDone = 0;

	// Game-thread time per Tick section (smoothed ms), for the overlay.
	enum ESection : uint8 { SecFrame, SecFoci, SecDrain, SecSelect, SecSchedule, SecCommit, SecLayers, SecEvict, SecCount };
	double SectionMs[SecCount] = {};
	FVector LastCameraEngine = FVector::ZeroVector;
	double LastCameraTime = -1.0;
};
