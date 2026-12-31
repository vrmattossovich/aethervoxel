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
#include "UObject/ObjectKey.h"
#include <atomic>
#include "AVVegetationSubsystem.generated.h"

class UInstancedStaticMeshComponent;
class UHierarchicalInstancedStaticMeshComponent;
class UStaticMesh;
class UMaterialInterface;
struct FStreamableHandle;

/** What a worker needs to place the plants of a body: never changes once made. */
struct FAVPlantTable
{
	struct FSeat
	{
		FQuat Turn = FQuat::Identity; // lays a scan that stands on end down
		double Lift = 0.0;            // metres at scale 1, lowest point to the ground
	};
	struct FType
	{
		int32 Meshes = 0;
		int32 Bands = 1;
		TArray<int32> Slots; // [mesh * Bands + band]
		TArray<FSeat> Seats; // per mesh; empty = as authored
		TArray<float> MeshSizes;
		float LargestMesh = 0.0f, SizeMin = 0.0f, SizeMax = 0.0f;
		float MinScale = 1.0f, MaxScale = 1.0f, ScaleMultiplier = 1.0f;
		float PivotLift = 0.0f, SinkDepth = 0.0f;
		FVector Size = FVector::OneVector; // of a placeholder
		int32 FullDensityLod = 0;
		bool bCollision = false;
		bool bGroundCover = false;

		float ScaleOf(int32 Variant, float ArchetypeScale) const;
	};
	TArray<FType> Types; // by FAVScatterInstance::Type
	float GrassDensity = 1.0f;
	float TuftWidth = 1.0f;
};

/** Plants of one chunk, produced on a worker. */
struct FAVVegetationJobResult
{
	uint64 Key = 0;
	uint32 Epoch = 0;
	int32 Lod = 0;
	FVector3d Anchor = FVector3d::ZeroVector; // frame-local metres
	TMap<int32, TArray<FTransform>> Transforms; // by mesh slot; translations in frame-local centimetres
	TMap<int32, FVector3f> Sizes;               // by type: number planted, smallest and largest, metres
	int32 Num = 0;
	bool bCollides = false;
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
	/** AV.Vegetation.Report: per mesh slot, instances, components, Nanite, shadows and cull, largest first. */
	void Report() const;
	/** Logs what the plants round the camera are waiting for (AV.Vegetation.Queue). */
	void ReportQueue() const;

	/**
	 * The fine ground round the player is there and everything that grows on it out to chunk LOD MaxLod (1: about 350 m,
	 * 2: about 700 m) is on screen. Looks at every chunk: not for each frame. OutMissing: what it still waits for.
	 */
	bool IsPlaceReady(int32 MaxLod, FString* OutMissing = nullptr) const;
	/** While the picture is black nobody sees a long frame: plants are built faster. */
	void SetHurry(bool bInHurry) { bHurry = bInHurry; }
	/** AV.Vegetation.Sizes: per species, its real-world range, each mesh's own size and the sizes planted now. */
	void ReportSizes() const;
	/** Puts the player before the nearest plant of this species (AV.Vegetation.Goto). */
	void GotoPlant(const FString& Name);
	/** AV.Vegetation.LineUp: one full-grown plant of every species in a row before the camera, next to a 1.8 m post.
	 *  With a name only that species, and the log says how the wind meets it and where to stand to see it lean from the side. */
	void LineUp(const FString& Only = FString());
	/** AV.Vegetation.Solid: walks the player's capsule at the nearest trees and rocks of every mesh and says what stopped it, and where. */
	void CheckSolid();
	/** AV.Vegetation.KeepCheck: collects garbage now and says whether every mesh and material the plants use is still there. */
	void CheckKept() const;

protected:
	virtual bool DoesSupportWorldType(const EWorldType::Type WorldType) const override;

private:
	/** How one vegetation type is drawn (resolved once per body). */
	struct FTypeVisual
	{
		TArray<TObjectPtr<UStaticMesh>> Meshes;
		TObjectPtr<UMaterialInterface> OverrideMaterial = nullptr; // placeholders, and bindings that name a material
		FVector3f PlaceholderSize = FVector3f::OneVector;          // metres; (1,1,1) for real meshes
		float PivotLift = 0.0f;                                    // metres along Up (placeholders)
		float ScaleMultiplier = 1.0f;
		// Real-world size (Pure/AVPlantSizes.h), metres; SizeMax 0 = not listed, ScaleMultiplier applies.
		float SizeMin = 0.0f;
		float SizeMax = 0.0f;
		bool bRock = false;                                        // measured by its longest side
		TArray<float> MeshSizes;                                   // per mesh, metres
		float LargestMesh = 0.0f;
		int32 Planted = 0;                                         // since the body was resolved
		float PlantedMin = 0.0f, PlantedMax = 0.0f;                // metres
		float CullDistance = 0.0f;                                 // metres
		float SinkDepth = 0.1f;
		bool bCastShadow = true;
		bool bCollision = false;
		bool bGenerated = false;                                   // baked by av_setup_plants.py
		bool bTree = false;                                        // drawn farther from the air (AV.Vegetation.AirReach)
		bool bSea = false;                                         // grows under water (AV.Vegetation.SeaPlants)
		bool bGroundCover = false;                                 // grass and flowers on land
		int32 Bands = 1;                                           // draw distances the plants are spread over
		TArray<int32> Slots;                                       // [mesh * Bands + band], index in the slot table
		TArray<FAVPlantTable::FSeat> Seats;                        // per mesh, for scans of dead wood
	};

	/** One mesh as drawn: what a component holds. */
	struct FMeshSlot
	{
		UStaticMesh* Mesh = nullptr;
		int32 Type = -1;    // first type that uses it
		float Reach = 1.0f; // share of the type's draw distance (AV::Vegetation::BandReach)
		int32 Range = INDEX_NONE; // its draw distance in DrawRanges; none: ground cover, or always made
	};

	/** Vegetation of one displayed chunk: its transforms, kept so its cluster can be rebuilt. */
	struct FChunkVegetation
	{
		int32 Lod = 0;
		uint64 Cluster = 0;
		uint64 Column = 0;                         // the ground it stands on (FAVTerrainChunkInfo)
		int32 Instances = 0;
		FVector3d Dir = FVector3d::ZeroVector;    // unit direction of the chunk centre (cluster cell)
		double ChunkAngle = 0.0;                  // chunk width on the unit cube face
		FVector3d AnchorM = FVector3d::ZeroVector; // frame-local metres
		uint64 Serial = 0;                         // differs between any two builds
		bool bCollides = false;                    // holds something solid
		/** By component key (mesh slot); translations in frame-local centimetres. */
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
		TMap<int32, uint64> Contents;              // what each component holds (see RebuildCluster)
		FVector3d AnchorM = FVector3d::ZeroVector; // frame-local metres
		int32 Instances = 0;
		FVector3d MiddleM = FVector3d::ZeroVector; // of its chunks, frame-local metres
		double RadiusM = 0.0;
		double SpreadM = 0.0;     // added to RadiusM where plants stand high above their chunk's anchor
		bool bCoverAsked = false; // near enough for its grass (AV::Vegetation::WantsCover)
		uint64 Asked = 0;         // near enough for the plants of these draw distances (bits of DrawRanges)
		double ChangedFirst = 0.0; // a chunk came or went, since the last rebuild (AV.Vegetation.SettleMs)
		double ChangedLast = 0.0;
	};

	/** The solid plants and rocks of one chunk near the player: hidden components, bodies only. */
	struct FChunkColliders
	{
		uint64 Serial = 0; // of the chunk
		bool bComplete = false;
		TSet<int32> Slots; // done
		int32 FillingSlot = INDEX_NONE; // the one being filled, from this instance on
		int32 FillingNext = 0;
		UInstancedStaticMeshComponent* Filling = nullptr; // also in Components
		TArray<TObjectPtr<UInstancedStaticMeshComponent>> Components;
	};

	void OnChunksChanged(const FAVTerrainChunksChangedEvent& E);
	void ResetBody();
	/** Loads the active body's plants in the background; ResolveVisuals runs once they are in memory. */
	void BeginMeshLoad();
	/** False while they load. */
	bool FinishMeshLoad();
	void CancelMeshLoad();
	const UAVVegetationLibrary* LoadLocalLibrary() const;
	void ResolveVisuals();
	/** Writes the bound pack's wind/snow collections from the local weather (no-op without one). */
	void UpdatePackParameters();
	void LaunchJobs();
	void AdoptResults();
	void ProcessDeferredRemovals(bool bForceAll);
	void ReleaseChunk(uint64 Key);
	void BuildChunk(FAVVegetationJobResult& R);
	/** Whether the camera is near enough for this cluster's grass and flowers. */
	bool WantsCover(const FCluster& Cluster) const;
	/** Which of DrawRanges reach this cluster, as bits. */
	uint64 WantsRanges(const FCluster& Cluster) const;
	/** Middle and radius of a cluster from its chunks. */
	void MeasureCluster(FCluster& Cluster) const;
	void MarkChanged(uint64 Key, FCluster& Cluster);
	void RebuildDirtyClusters(int32 InstanceBudget, double Deadline);
	/** False when Deadline came first: call again (what is done stays done). */
	bool RebuildCluster(uint64 ClusterKey, FCluster& Cluster, double Deadline);
	static void AppendRelative(TConstArrayView<FTransform> In, const FVector3d& AnchorCm, TArray<FTransform>& Out);
	/** What stands in for one mesh slot in the physics scene. */
	struct FSolidShape
	{
		TObjectPtr<UStaticMesh> Mesh; // the plant itself, or a cylinder for a trunk that has no shape of its own
		bool bStandIn = false;
		FVector Centre = FVector::ZeroVector; // of the stand-in, in the plant's own centimetres
		FVector Scale = FVector::OneVector;
	};
	/** Finds (once per slot) what makes this plant solid. Many pack trees have no collision shape at all. */
	const FSolidShape& SolidShapeFor(int32 Slot);
	/** Physics bodies for the trees and rocks near the player, apart from what draws them. */
	void UpdateColliders();
	UInstancedStaticMeshComponent* AcquireCollider(UStaticMesh* Mesh);
	void ReleaseColliders(uint64 Key);
	uint64 ClusterKeyFor(int32 Lod, const FVector3d& Dir, double ChunkAngle) const;
	int32 ClusterSide(int32 Lod) const;
	/** Re-groups every displayed chunk after a cluster/instancer setting changed (no re-scatter). */
	void Recluster();
	bool WantsIsm(const UStaticMesh* Mesh) const;
	UInstancedStaticMeshComponent* AcquireComponent(const FMeshSlot& Slot, int32 ClusterLod);
	/** Shadow, cull, sway, shadow-cache and ray-tracing settings from the live cvars. */
	void ApplyRenderSettings(UInstancedStaticMeshComponent* C, const FMeshSlot& Slot, int32 ClusterLod) const;
	uint32 RenderSettingsHash() const;
	/** Engine default or rigid shadow-cache invalidation for one component (AV.Vegetation.ShadowCache). */
	void ApplyShadowCache(UInstancedStaticMeshComponent* C, const FTypeVisual& V) const;
	/** Generated shadow casters: see AV.Vegetation.GeneratedStillShadows. */
	static bool HasStillShadows(const FTypeVisual& V);
	/** Draw distance of a type in engine units, with AV.Vegetation.CullScale applied. */
	float CullDistanceUU(const FMeshSlot& Slot) const;
	/** Returns true when the distance changed. */
	bool ApplyCullDistance(UInstancedStaticMeshComponent* C, const FMeshSlot& Slot) const;
	/** Hides a component that is wholly past its draw distance, or switched off. */
	void ApplyVisibility(UInstancedStaticMeshComponent* C, const FMeshSlot& Slot) const;
	/** Scale of one plant from the archetype's own scale value (which only orders it small to large). */
	float PlantScale(const FTypeVisual& Visual, int32 Type, int32 Variant, float ArchetypeScale) const;
	/** The slot for a mesh of this type: an existing one that would draw the same, or a new one. */
	int32 FindOrAddSlot(UStaticMesh* Mesh, int32 Type, float Reach);
	/** Re-tests the sway ring and the draw distances as the camera moves (throttled). */
	void UpdateCameraRings();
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
	UPROPERTY() TArray<TObjectPtr<UInstancedStaticMeshComponent>> PoolColliders;
	struct FReleased
	{
		uint64 Frame = 0;
		double Seconds = 0.0; // AV::ComponentRestClock
	};
	TMap<TObjectKey<UInstancedStaticMeshComponent>, FReleased> ReleasedAt; // when a pooled component left the screen
	// Cluster/instancer settings the current clusters were built with (a change re-clusters).
	int32 AppliedClusterChunks = 4;
	int32 AppliedClusterGrowLod = -1;
	int32 AppliedClusterChunksLod0 = -1;
	int32 AppliedInstancer = 0;
	uint32 AppliedRenderHash = 0;
	int32 AppliedTreeFullDensityLod = -1;
	int32 AppliedGrassBands = 4;
	float AppliedGrassDensity = 1.0f;
	float AppliedTuftWidth = 1.0f;
	int32 AppliedShadowCacheMode = -1;
	FVector RingCamera = FVector::ZeroVector;
	bool bHaveRingCamera = false;
	double AirReach = 1.0;      // AV.Vegetation.AirReach at the camera's height
	bool bReachPending = false; // some components still have the old distance
	double NextRingSeconds = 0.0;
	FVector3d CoverEyeM = FVector3d::ZeroVector; // camera, frame-local metres
	double CoverEyeSeconds = 0.0;
	double CoverMarginM = 20.0;
	double CoverReachM = 0.0; // farthest any ground cover is drawn
	/** The different draw distances of everything but ground cover, at most 64. */
	struct FDrawRange { float CullM = 0.0f; bool bTree = false; };
	TArray<FDrawRange> DrawRanges;

	UPROPERTY() TObjectPtr<AActor> LineUpActor;
	UPROPERTY() TArray<TObjectPtr<UMaterialInterface>> PlaceholderMaterials;
	UPROPERTY() TObjectPtr<UMaterialParameterCollection> PackWind;
	UPROPERTY() TObjectPtr<UMaterialParameterCollection> PackSnow;
	FAVPackParameters PackParams;
	UPROPERTY() TArray<TObjectPtr<UStaticMesh>> LoadedMeshes; // keeps every bound mesh alive while the body is active
	UPROPERTY() TArray<TObjectPtr<UStaticMesh>> LastBodyMeshes; // and those of the body before it
	UPROPERTY() TArray<TObjectPtr<UMaterialInterface>> LoadedMaterials; // the materials bindings name: Visuals alone does not keep them
	TSharedPtr<FStreamableHandle> MeshLoad;
	double MeshLoadStart = 0.0;
	int32 MeshLoadCount = 0;

	TArray<FTypeVisual> Visuals;      // by FAVScatterInstance::Type
	TSharedPtr<const FAVPlantTable, ESPMode::ThreadSafe> PlantTable; // the same for workers
	bool bHurry = false; // behind the start curtain
	int32 MaxScatterLod = -1;         // coarsest LOD any type scatters at

	TMap<uint64, FChunkVegetation> Chunks;
	TMap<uint64, FCluster> Clusters;
	uint64 NextChunkSerial = 0;
	TMap<uint64, FChunkColliders> Colliders;
	TArray<uint64> ColliderQueue; // nearest last
	FVector3d ColliderEye = FVector3d::ZeroVector;
	FVector3d LastEye = FVector3d::ZeroVector; // frame-local metres, for the speed the player moves at
	FVector3d EyeVelocity = FVector3d::ZeroVector;
	double LastEyeTime = 0.0;
	TMap<int32, FSolidShape> SolidShapes; // by mesh slot; the meshes are kept alive by LoadedMeshes and TrunkShape
	UPROPERTY() TObjectPtr<UStaticMesh> TrunkShape;
	bool bCollidersDirty = true;
	bool bColliderDrops = false;
	TSet<uint64> DirtyClusters;
	TArray<FMeshSlot> SlotMeshes;
	TMap<uint64, FAVTerrainChunkInfo> Wanted;   // displayed chunks that should have vegetation
	TArray<uint64> PendingLaunch;               // wanted, not yet launched (finest LOD last, once sorted)
	bool bPendingLaunchSorted = false;
	TSet<uint64> Launched;                      // job in flight
	/** Chunks that left the terrain and keep their plants until those of every chunk on the same ground are on screen; when to give up. */
	TMap<uint64, double> Deferred;
	TSet<uint64> Awaited;                       // wanted, plants not on screen yet
	bool bHandoverChanged = false;              // Awaited or Deferred changed since the last look
	double LastHandoverTime = 0.0;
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
