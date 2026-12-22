// Copyright AetherVoxel. All rights reserved.
//
// UAVVegetationSubsystem — biome vegetation streamed with the voxel terrain.
//
// Flow
//   AVVoxel publishes FAVTerrainChunksChangedEvent when a leaf set becomes visible. For every added
//   chunk whose LOD is fine enough for at least one vegetation type, a worker asks the body's
//   IAVPlanetSurface::ScatterVegetation for the instances inside the chunk's corner quad, keeps the
//   ones whose radius falls inside the chunk's radial span (chunks stack radially), and queues the
//   result. The game thread adopts results under a per-frame instance budget into pooled
//   hierarchical instanced static mesh components: one per (chunk, mesh variant).
//
// No popping
//   A refinement arrives as "children added + parent removed" in one event. The parent's
//   vegetation stays until every child of that event has its own (or a short timeout passes), so
//   forests never blink out while the finer chunks scatter.
//
// Determinism
//   Scatter is a pure function of the body and the chunk, so instances are dropped freely and
//   regenerate identically. Decisions are taken on a fixed coarse surface in AVPlanetGen, so a tree
//   seen from a LOD-3 chunk stands at the same spot when the LOD-0 chunk replaces it.
//
// Floating origin: components hang off one actor; UWorld::SetNewWorldOrigin moves them with the
// rest of the world, and instance offsets are relative to a per-chunk anchor (cm precision).

#pragma once

#include "CoreMinimal.h"
#include "Subsystems/WorldSubsystem.h"
#include "Containers/Queue.h"
#include "Events/AVEventBus.h"
#include "Events/AVCoreEvents.h"
#include "Contracts/AVPlanetSurface.h"
#include "AVVegetationLibrary.h"
#include <atomic>
#include "AVVegetationSubsystem.generated.h"

class UInstancedStaticMeshComponent;
class UHierarchicalInstancedStaticMeshComponent;
class UStaticMesh;
class UMaterialInterface;

/** Scatter output of one chunk, produced on a worker. */
struct FAVVegetationJobResult
{
	uint64 Key = 0;
	uint32 Epoch = 0;
	int32 Lod = 0;
	FVector3d Anchor = FVector3d::ZeroVector; // frame-local metres
	TArray<FAVScatterInstance> Instances;
	double Milliseconds = 0.0;
};

/** Shared with workers: cancellation and the in-flight count (outlives the subsystem's resets). */
struct FAVVegetationJobContext
{
	std::atomic<int32> InFlight{0};
	std::atomic<uint32> Epoch{0};
	TQueue<TSharedPtr<FAVVegetationJobResult>, EQueueMode::Mpsc> Results;
};

UCLASS()
class AVRENDER_API UAVVegetationSubsystem final : public UTickableWorldSubsystem
{
	GENERATED_BODY()

public:
	virtual void Initialize(FSubsystemCollectionBase& Collection) override;
	virtual void Deinitialize() override;
	virtual void OnWorldBeginPlay(UWorld& InWorld) override;
	virtual void Tick(float DeltaTime) override;
	virtual TStatId GetStatId() const override;

	int32 GetInstanceCount() const { return TotalInstances; }
	int32 GetChunkCount() const { return Chunks.Num(); }
	int32 GetComponentCount() const;
	/** AV.Vegetation.SwayCheck: frame-to-frame change near/mid/far for no sway and each shadow cache mode. */
	void StartSwayCheck();
	/** AV.Vegetation.Report: per mesh slot, instances, components, Nanite, shadows and cull, largest first. */
	void Report() const;

protected:
	virtual bool DoesSupportWorldType(const EWorldType::Type WorldType) const override;

private:
	/** How one vegetation type is drawn (resolved once per body). */
	struct FTypeVisual
	{
		TArray<TObjectPtr<UStaticMesh>> Meshes;
		TObjectPtr<UMaterialInterface> OverrideMaterial = nullptr; // placeholders only
		FVector3f PlaceholderSize = FVector3f::OneVector;          // metres; (1,1,1) for real meshes
		float PivotLift = 0.0f;                                    // metres along Up (placeholders)
		float ScaleMultiplier = 1.0f;
		float CullDistance = 0.0f;                                 // metres
		float SinkDepth = 0.1f;
		bool bCastShadow = true;
		bool bCollision = false;
		int32 FirstSlot = 0;                                       // index of Meshes[0] in the slot table
	};

	/** Vegetation of one displayed chunk: its transforms, kept so its cluster can be rebuilt. */
	struct FChunkVegetation
	{
		int32 Lod = 0;
		uint64 Cluster = 0;
		int32 Instances = 0;
		FVector3d Dir = FVector3d::ZeroVector;    // unit direction of the chunk centre (cluster cell)
		double ChunkAngle = 0.0;                  // chunk width on the unit cube face
		FVector3d AnchorM = FVector3d::ZeroVector; // frame-local metres
		/** By component key (slot * 2 + collides); translations in frame-local centimetres. */
		TMap<int32, TArray<FTransform>> Transforms;
	};

	/**
	 * Neighbouring chunks of one LOD share one instanced component per mesh: N x N chunks, where N
	 * is AV.Vegetation.ClusterChunks (4) and, only if AV.Vegetation.ClusterGrowLod >= 0, doubles per
	 * LOD past it (see ClusterSide; off by default, it hitched in flight). The render thread pays per component (relevance, shadow and Lumen setup in
	 * InitViews), so a dense multi-mesh forest wants few, large components; GPU instance culling
	 * (ISM) and Nanite cluster culling keep per-instance culling exact inside them.
	 */
	struct FCluster
	{
		TSet<uint64> Chunks;
		TMap<int32, TObjectPtr<UInstancedStaticMeshComponent>> Components;
		FVector3d AnchorM = FVector3d::ZeroVector; // frame-local metres
		int32 Instances = 0;
	};

	/** Chunks removed by one event, kept until that event's added chunks have vegetation. */
	struct FDeferredRemoval
	{
		TArray<uint64> Keys;
		TSet<uint64> WaitingFor;
		double Deadline = 0.0;
	};

	void OnChunksChanged(const FAVTerrainChunksChangedEvent& E);
	void ResetBody();
	void ResolveVisuals();
	/** Writes the bound pack's wind/snow collections from the local weather (no-op without one). */
	void UpdatePackParameters();
	void LaunchJobs();
	void AdoptResults();
	void ProcessDeferredRemovals(bool bForceAll);
	void ReleaseChunk(uint64 Key);
	void BuildChunk(const FAVVegetationJobResult& R);
	void RebuildDirtyClusters(int32 InstanceBudget);
	void RebuildCluster(uint64 ClusterKey, FCluster& Cluster);
	uint64 ClusterKeyFor(int32 Lod, const FVector3d& Dir, double ChunkAngle) const;
	int32 ClusterSide(int32 Lod) const;
	/** Re-groups every displayed chunk after a cluster/instancer setting changed (no re-scatter). */
	void Recluster();
	bool WantsIsm(const UStaticMesh* Mesh) const;
	UInstancedStaticMeshComponent* AcquireComponent(const FTypeVisual& Visual, UStaticMesh* Mesh, bool bCollide, int32 ClusterLod);
	/** Shadow, cull, sway, shadow-cache and ray-tracing settings from the live cvars. */
	void ApplyRenderSettings(UInstancedStaticMeshComponent* C, const FTypeVisual& Visual, int32 ClusterLod) const;
	uint32 RenderSettingsHash() const;
	/** Engine default or rigid shadow-cache invalidation for one component (AV.Vegetation.ShadowCache). */
	void ApplyShadowCache(UInstancedStaticMeshComponent* C) const;
	/** Re-tests the sway ring as the camera moves (throttled). */
	void UpdateShadowRing();
	void TickSwayCheck();
	void ReapplyRenderSettings();
	void ReleaseComponent(UInstancedStaticMeshComponent* C);
	void CancelJobs();
	void CollectOverlay(TArray<FString>& Lines) const;

	FName ActiveBody;   // body whose surface is bound
	FName WantedBody;   // body the Wanted chunks belong to (from AVVoxel events)
	UPROPERTY() TObjectPtr<UObject> SurfaceObject;
	const IAVPlanetSurface* Surface = nullptr;
	UPROPERTY() TObjectPtr<AActor> VegetationActor;
	UPROPERTY() TArray<TObjectPtr<UInstancedStaticMeshComponent>> PoolIsm;   // plain ISM (GPU instance culling)
	UPROPERTY() TArray<TObjectPtr<UInstancedStaticMeshComponent>> PoolHism;  // HISM (CPU cluster tree)
	// Cluster/instancer settings the current clusters were built with (a change re-clusters).
	int32 AppliedClusterChunks = 4;
	int32 AppliedClusterGrowLod = -1;
	int32 AppliedClusterChunksLod0 = -1;
	int32 AppliedInstancer = 0;
	uint32 AppliedRenderHash = 0;
	int32 AppliedTreeFullDensityLod = -1;
	int32 AppliedShadowCacheMode = -1;
	FVector RingCamera = FVector::ZeroVector;
	bool bHaveRingCamera = false;
	double NextRingSeconds = 0.0;

	// AV.Vegetation.SwayCheck
	struct FSwayStep
	{
		FString Name;
		TArray<TPair<FString, FString>> CVars;
		TArray<TPair<FString, FString>> Saved;
	};
	TArray<FSwayStep> SwaySteps;
	TArray<TPair<FString, FString>> SwayGlobals;
	TArray<FVector3d> SwayResults;
	TArray<FColor> SwayFrameA;
	TArray<FColor> SwayCapture;
	FIntPoint SwayCaptureSize = FIntPoint::ZeroValue;
	uint64 SwayCaptureFrame = 0;
	uint64 SwayFrameNumberA = 0;
	double SwayCaptureSeconds = 0.0;
	double SwayCaptureSecondsA = 0.0;
	bool bSwayCapturePending = false;
	FDelegateHandle SwayCaptureHandle;
	/** Asks the engine for one screenshot (UI hidden); OnScreenshotCaptured fills SwayCapture. */
	bool RequestSwayCapture();
	FIntPoint SwaySize = FIntPoint::ZeroValue;
	int32 SwayStep = -1;
	int32 SwayPhase = 0;
	double SwayNext = 0.0;
	UPROPERTY() TArray<TObjectPtr<UMaterialInterface>> PlaceholderMaterials;
	UPROPERTY() TObjectPtr<UMaterialParameterCollection> PackWind;
	UPROPERTY() TObjectPtr<UMaterialParameterCollection> PackSnow;
	FAVPackParameters PackParams;
	UPROPERTY() TArray<TObjectPtr<UStaticMesh>> LoadedMeshes; // keeps every bound mesh alive while the body is active

	TArray<FTypeVisual> Visuals;      // by FAVScatterInstance::Type
	int32 NumSlots = 0;               // sum of Meshes over all types
	int32 MaxScatterLod = -1;         // coarsest LOD any type scatters at

	TMap<uint64, FChunkVegetation> Chunks;
	TMap<uint64, FCluster> Clusters;
	TSet<uint64> DirtyClusters;
	TArray<TPair<UStaticMesh*, int32>> SlotMeshes; // slot -> (mesh, type)
	TMap<uint64, FAVTerrainChunkInfo> Wanted;   // displayed chunks that should have vegetation
	TArray<uint64> PendingLaunch;               // wanted, not yet launched (finest LOD first)
	TSet<uint64> Launched;                      // job in flight
	TArray<FDeferredRemoval> Deferred;
	TArray<TSharedPtr<FAVVegetationJobResult>> ReadyToBuild;

	TSharedPtr<FAVVegetationJobContext, ESPMode::ThreadSafe> Jobs;

	int32 TotalInstances = 0;
	double LastJobMs = 0.0;
	double LastAdoptMs = 0.0;
	bool bResetRequested = true;

	FDelegateHandle OverlayHandle;
	FAVEventHandle ChunksHandle;
	FAVEventHandle HandoffHandle;
	FAVEventHandle ServiceHandle;
};
