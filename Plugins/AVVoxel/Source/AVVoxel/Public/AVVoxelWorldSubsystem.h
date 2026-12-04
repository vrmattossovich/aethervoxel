// Copyright AetherVoxel. All rights reserved.
//
// UAVVoxelWorldSubsystem — the WS1 streaming director. Streams the active body's terrain
// around every IAVStreamingFocus (or the player camera when none is registered).
//
// Per frame, game thread (budget AV.Voxel.GameThreadBudgetMs, default 1.5 ms):
//   1. Follow the active frame. On a handoff (or a new density provider) drop the old body.
//   2. Drain finished mesh jobs into the mesh cache.
//   3. Every AV.Voxel.SelectInterval s, launch one background selection: screen-space-error
//      LOD with hysteresis and a new-chunk budget, 2:1 balance, neighbour rings.
//   4. Launch mesh jobs (background tasks) for target leaves whose (chunk, ring) mesh is
//      missing, nearest first, at most AV.Voxel.MaxJobs in flight.
//   5. When every target leaf is meshed, upload changed chunks into hidden pooled components
//      (time-sliced), then swap the whole target in one frame. The visible terrain is always
//      one complete, watertight leaf set: no holes while streaming.
//
// Coordinates: chunks are generated in frame-local metres and placed at
// FrameLocalToEngine(chunk centre). Origin rebasing moves them with the world.
//
// Edits are an op log per body (AV::Voxel::EditStore), saved to
// Saved/AetherVoxel/Deltas/<Body>.avdelta.

#pragma once

#include "CoreMinimal.h"
#include "Subsystems/WorldSubsystem.h"
#include "Containers/Queue.h"
#include "Async/Future.h"
#include "Events/AVEventBus.h"
#include "Pure/AVVoxelLattice.h"
#include "Pure/AVVoxelEdits.h"
#include "Pure/AVVoxelOctree.h"
#include "AVVoxelWorldSubsystem.generated.h"

class UProceduralMeshComponent;
class UMaterialInterface;
struct FAVVoxelBodyContext;
struct FAVVoxelMeshResult;
struct FAVVoxelSelectionResult;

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

	static UAVVoxelWorldSubsystem* Get(const UObject* WorldContext);

	// --- Edits (game thread) -------------------------------------------------------------------

	/** Apply a sphere edit at an engine-space position (cm). Radius in metres. */
	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Voxel")
	bool EditSphere(FVector EnginePosition, float RadiusMetres, EAVVoxelEditMode Mode, uint8 Material = 1, float SmoothMetres = 0.25f);

	/** Apply an oriented box edit. Half extents in metres. */
	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Voxel")
	bool EditBox(FVector EnginePosition, FRotator Rotation, FVector HalfExtentsMetres, EAVVoxelEditMode Mode, uint8 Material = 1, float SmoothMetres = 0.0f);

	/** Apply a raw op (frame-local metres) to the active body. Server/replication entry point. */
	bool ApplyEditOp(const AV::Voxel::EditOp& Op);

	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Voxel")
	bool SaveEdits();

	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Voxel")
	bool LoadEdits();

	/** Drop every chunk and restream (keeps edits). */
	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Voxel")
	void Restream();

	// --- Introspection -------------------------------------------------------------------------

	FName GetActiveBody() const { return ActiveBody; }
	int32 GetVisibleChunkCount() const { return Displayed.Num(); }
	int32 GetJobsInFlight() const;
	int32 GetPendingMeshCount() const { return PendingMeshes; }
	const AV::Voxel::CubeSphereLattice* GetLattice() const;

protected:
	virtual bool DoesSupportWorldType(const EWorldType::Type WorldType) const override;

private:
	struct FCachedMesh
	{
		uint64 RingHash = 0;
		uint64 Version = 0;
		uint64 LastUsedFrame = 0;
		int64 Bytes = 0;
		TSharedPtr<const FAVVoxelMeshResult> Mesh;
	};

	struct FDisplayedChunk
	{
		TObjectPtr<UProceduralMeshComponent> Component = nullptr;
		uint64 Version = 0;
	};

	struct FTargetLeaf
	{
		uint64 Key = 0;
		AV::Voxel::LodRing Ring;
		uint64 RingHash = 0;
	};

	enum class ECommitPhase : uint8
	{
		Idle,
		Uploading,
	};

	void FollowActiveFrame();
	void ResetBody();
	void DrainResults(double Deadline);
	void MaybeStartSelection(double Now);
	void AdoptSelection();
	void ScheduleJobs();
	void Commit(double Deadline);
	void EvictCaches();
	void InvalidateRegion(const AV::DVec3& Centre, double Radius);
	void GatherFoci(std::vector<AV::Voxel::StreamingFocus>& Out, double& OutViewScale);
	void CollectOverlay(TArray<FString>& Lines) const;

	UProceduralMeshComponent* AcquireComponent();
	void ReleaseComponent(UProceduralMeshComponent* Component);
	void UploadChunk(UProceduralMeshComponent* Component, const FAVVoxelMeshResult& Mesh);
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

	// Leaf sets
	TUniquePtr<AV::Voxel::VoxelOctree> Committed;
	TArray<FTargetLeaf> Target;
	TUniquePtr<AV::Voxel::VoxelOctree> TargetTree;
	TFuture<TSharedPtr<FAVVoxelSelectionResult>> SelectionFuture;
	bool bSelectionInFlight = false;
	double LastSelectionTime = -1e9;
	bool bSelectSoon = true;
	float PixelErrorScale = 1.0f; // GPU budget governor

	// Meshes
	TMap<uint64, FCachedMesh> MeshCache;
	TMap<uint64, uint64> JobsInFlight; // key -> ring hash
	TSharedPtr<TQueue<TSharedPtr<FAVVoxelMeshResult>, EQueueMode::Mpsc>, ESPMode::ThreadSafe> Results;
	TSet<uint64> StaleJobs; // in-flight jobs started before an edit touched them
	int64 MeshCacheBytes = 0;
	uint64 NextVersion = 1;
	int32 PendingMeshes = 0;

	// Display
	ECommitPhase Phase = ECommitPhase::Idle;
	TArray<uint64> UploadQueue;
	TMap<uint64, FDisplayedChunk> Staged;
	TMap<uint64, FDisplayedChunk> Displayed;
	UPROPERTY() TObjectPtr<AActor> BodyActor;
	UPROPERTY() TArray<TObjectPtr<UProceduralMeshComponent>> Pool;
	UPROPERTY() TObjectPtr<UMaterialInterface> TerrainMaterial;

	// Stats
	uint64 FrameCounter = 0;
	double SmoothedGameThreadMs = 0.0;
	int64 VisibleTriangles = 0;
	int64 VisibleGpuBytes = 0;
	int32 CommitsDone = 0;
	FDelegateHandle OverlayHandle;
	FAVEventHandle HandoffHandle;
	FAVEventHandle ServiceHandle;
	bool bResetRequested = false;
	FVector LastCameraEngine = FVector::ZeroVector;
	double LastCameraTime = -1.0;
};
