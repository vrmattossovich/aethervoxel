// Copyright AetherVoxel. All rights reserved.

#include "AVVoxelWorldSubsystem.h"
#include "Misc/App.h"

#include "AVNearGround.h"
#include "AVTerrainLayer.h"
#include "AVTerrainMeshComponent.h"
#include "Pure/AVHeightShell.h"
#include "Pure/AVChunkColumn.h"
#include "Pure/AVStreamBudget.h"
#include "Pure/AVSurfaceNets.h"
#include "Pure/AVVoxelField.h"
#include "AVCoreConversions.h"
#include "AVCoreModule.h"
#include "Contracts/AVDensitySource.h"
#include "Contracts/AVPlanetSurface.h"
#include "Contracts/AVStreamingFocus.h"
#include "Debug/AVDebugSubsystem.h"
#include "Debug/AVStats.h"
#include "Events/AVCoreEvents.h"
#include "Events/AVEventBus.h"
#include "Frames/AVFrameSubsystem.h"
#include "Services/AVServiceRegistry.h"

#include "Algo/Reverse.h"
#include "Async/Async.h"
#include "Async/TaskGraphInterfaces.h"
#include "Camera/PlayerCameraManager.h"
#include "Components/SceneComponent.h"
#include "Engine/Engine.h"
#include "Engine/GameViewportClient.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "GameFramework/PlayerController.h"
#include "HAL/IConsoleManager.h"
#include "HAL/PlatformTime.h"
#include "Materials/MaterialInterface.h"
#include "RHI.h"
#include "RenderCore.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Misc/ScopeExit.h"
#include "Misc/ScopeLock.h"
#include "Tasks/Task.h"

#include <atomic>
#include <unordered_set>
#include <vector>

DECLARE_CYCLE_STAT(TEXT("Voxel game thread"), STAT_AV_VoxelGameThread, STATGROUP_AetherVoxel);
DECLARE_CYCLE_STAT(TEXT("Voxel upload"), STAT_AV_VoxelUpload, STATGROUP_AetherVoxel);
DECLARE_CYCLE_STAT(TEXT("Voxel drain results"), STAT_AV_VoxelDrain, STATGROUP_AetherVoxel);
DECLARE_CYCLE_STAT(TEXT("Voxel selection start"), STAT_AV_VoxelSelectStart, STATGROUP_AetherVoxel);
DECLARE_CYCLE_STAT(TEXT("Voxel schedule jobs"), STAT_AV_VoxelSchedule, STATGROUP_AetherVoxel);
DECLARE_CYCLE_STAT(TEXT("Voxel commit check"), STAT_AV_VoxelCommitCheck, STATGROUP_AetherVoxel);
DECLARE_CYCLE_STAT(TEXT("Voxel cache eviction"), STAT_AV_VoxelEvict, STATGROUP_AetherVoxel);
DECLARE_CYCLE_STAT(TEXT("Voxel mesh job (worker)"), STAT_AV_VoxelMeshJob, STATGROUP_AetherVoxel);
DECLARE_CYCLE_STAT(TEXT("Voxel selection (worker)"), STAT_AV_VoxelSelect, STATGROUP_AetherVoxel);
DECLARE_CYCLE_STAT(TEXT("Shell patch job (worker)"), STAT_AV_ShellJob, STATGROUP_AetherVoxel);
DECLARE_DWORD_COUNTER_STAT(TEXT("Terrain batches (draws per pass)"), STAT_AV_TerrainBatches, STATGROUP_AetherVoxel);
DECLARE_DWORD_COUNTER_STAT(TEXT("Voxel visible chunks"), STAT_AV_VoxelVisible, STATGROUP_AetherVoxel);
DECLARE_DWORD_COUNTER_STAT(TEXT("Voxel jobs in flight"), STAT_AV_VoxelJobs, STATGROUP_AetherVoxel);
DECLARE_DWORD_COUNTER_STAT(TEXT("Voxel pending meshes"), STAT_AV_VoxelPending, STATGROUP_AetherVoxel);

// --- Console variables ------------------------------------------------------------------------

static TAutoConsoleVariable<bool> CVarVoxelEnable(TEXT("AV.Voxel.Enable"), true, TEXT("Stream voxel terrain for the active body."));
static TAutoConsoleVariable<float> CVarPixelError(TEXT("AV.Voxel.PixelError"), 4.0f, TEXT("Target projected voxel size in pixels (lower = more detail, more chunks)."));
static TAutoConsoleVariable<float> CVarHysteresis(TEXT("AV.Voxel.Hysteresis"), 0.25f, TEXT("Split at PixelError*(1+h), merge at PixelError*(1-h)."));
static TAutoConsoleVariable<int32> CVarMaxNewChunks(TEXT("AV.Voxel.MaxNewChunks"), 48, TEXT("New chunks one selection may ask for (bounds the time to each commit; 2:1 balance adds more). 48 shows ground ~5 s after spawn on a 16-core PC; 384 took ~25 s."));
static TAutoConsoleVariable<int32> CVarMaxNewChunksBurst(TEXT("AV.Voxel.MaxNewChunksBurst"), 1536,
	TEXT("Settling burst: while the focus is slow (AV.Voxel.BurstMaxSpeed) and the last selection ran out of budget, each commit doubles the new-chunk budget, from ")
	TEXT("AV.Voxel.MaxNewChunks up to this. The first commit after spawn or a teleport stays small (ground in ~5 s); the far field then converges in a few commits ")
	TEXT("instead of ~100 (the beach took 20+ s to drop its coarse shore). 0 = no burst."));
static TAutoConsoleVariable<float> CVarBurstMaxSpeed(TEXT("AV.Voxel.BurstMaxSpeed"), 100.0f,
	TEXT("Focus speed (m/s) above which the budget stays at AV.Voxel.MaxNewChunks (fast flight keeps small, quick commits)."));
static TAutoConsoleVariable<float> CVarJumpMetres(TEXT("AV.Voxel.JumpMetres"), 150.0f,
	TEXT("A focus moving this much further in one frame than its velocity explains is a teleport: the budget restarts small and the settle timer restarts."));
static TAutoConsoleVariable<float> CVarShoreBandVoxels(TEXT("AV.Voxel.ShoreBandVoxels"), 1.0f,
	TEXT("Shore clamp: vertices within this many voxels (of their cell's LOD) of sea level are checked against the LOD 0 field and kept on the true side of the ")
	TEXT("sea surface, so coarse chunks never lift a dry beach over the shallows. 0 = off. Applies to chunks meshed afterwards (AV.Voxel.Restream)."));
static TAutoConsoleVariable<float> CVarShoreMinOffset(TEXT("AV.Voxel.ShoreMinOffset"), 0.3f, TEXT("Shore clamp: metres a clamped vertex clears the sea surface by."));
static TAutoConsoleVariable<float> CVarShorePriority(TEXT("AV.Voxel.ShorePriority"), 2.0f,
	TEXT("Selection order: nodes on the sea-level band refine (and spend the budget) as if their error were this many times larger. Order only: the ")
	TEXT("settled leaf set is unchanged. 1 = off."));
static TAutoConsoleVariable<float> CVarRetargetSeconds(TEXT("AV.Voxel.RetargetSeconds"), 3.0f,
	TEXT("A target still meshing after this long may be replaced by a fresh selection (otherwise the next selection waits until the target is committing)."));
static TAutoConsoleVariable<bool> CVarLogCommits(TEXT("AV.Voxel.LogCommits"), true,
	TEXT("Log one line per commit until the terrain settles after an arrival, teleport or restream: where each step's time goes."));
static TAutoConsoleVariable<float> CVarChurnSeconds(TEXT("AV.Voxel.ChurnSeconds"), 0.0f,
	TEXT("Stress test: request a full restream every N seconds (0 = off), so whole terrain sets swap and thousands of ")
	TEXT("proxies are dropped mid-stream. Runs AV.Voxel.ChurnCycles times; each start logs 'AVVoxel churn: cycle k/n'."));
static TAutoConsoleVariable<int32> CVarChurnCycles(TEXT("AV.Voxel.ChurnCycles"), 40, TEXT("Restreams the AV.Voxel.ChurnSeconds stress test runs."));
static TAutoConsoleVariable<int32> CVarMaxJobs(TEXT("AV.Voxel.MaxJobs"), 0, TEXT("Mesh jobs in flight; 0 = 2 x worker threads on arrival and in fast flight, AV.Voxel.CalmJobs otherwise."));
static TAutoConsoleVariable<int32> CVarCalmJobs(TEXT("AV.Voxel.CalmJobs"), 0,
	TEXT("Mesh jobs in flight on foot, more than 20 s after an arrival or jump and below 30 m/s; 0 = half the worker threads. ")
	TEXT("More of them slow the render thread: 60 against 16 cost a walk 1 ms a frame and 10 hitches a minute (Kanpeki)."));
static TAutoConsoleVariable<bool> CVarSkipEmpty(TEXT("AV.Voxel.SkipEmpty"), true,
	TEXT("Mesh jobs first look up where the ground of their column lies and leave out chunks wholly in rock or in the air (9 in 10 on the home planet). The terrain is the same."));
static TAutoConsoleVariable<float> CVarSelectInterval(TEXT("AV.Voxel.SelectInterval"), 0.1f, TEXT("Seconds between LOD selections."));
static TAutoConsoleVariable<float> CVarGameThreadBudget(TEXT("AV.Voxel.GameThreadBudgetMs"), 1.0f, TEXT("Time-sliced upload budget per frame (ms); selection, swap and bookkeeping add ~0.3-0.5 ms on top, so 1.0 keeps the total near the 1.5 ms target."));
static TAutoConsoleVariable<float> CVarUploadMBPerFrame(TEXT("AV.Voxel.UploadMBPerFrame"), 8.0f,
	TEXT("GPU data of new terrain handed to the render thread per frame (MB), at least one batch; a commit never takes more than 30 frames. ")
	TEXT("Without a limit one commit arrived in one or two frames and froze the render thread for 40-85 ms."));
static TAutoConsoleVariable<int32> CVarMergeTasks(TEXT("AV.Voxel.MergeTasks"), 4,
	TEXT("Terrain clusters a commit merges at the same time, on as many threads of their own (made at the first commit). 0 = all at once on the shared workers (old)."));
static TAutoConsoleVariable<float> CVarCollisionSwapMs(TEXT("AV.Voxel.CollisionSwapMs"), 2.0f,
	TEXT("Milliseconds per frame for making new terrain solid after it appears, nearest first; the replaced terrain stays solid until all of it is. 0 = all in one frame (old)."));
static TAutoConsoleVariable<int32> CVarCollisionMaxLod(TEXT("AV.Voxel.CollisionMaxLod"), 1, TEXT("Chunks at this LOD or finer get collision (async cooked; the swap waits up to AV.Voxel.CollisionWaitMs for it)."));
static TAutoConsoleVariable<int32> CVarMeshCacheMB(TEXT("AV.Voxel.MeshCacheMB"), 1024, TEXT("CPU mesh cache cap (MB)."));
static TAutoConsoleVariable<int32> CVarSampleCacheMB(TEXT("AV.Voxel.SampleCacheMB"), 256, TEXT("Compressed sample grid cache cap (MB)."));
static TAutoConsoleVariable<int32> CVarGpuBudgetMB(TEXT("AV.Voxel.GpuBudgetMB"), 1536, TEXT("GPU mesh budget (MB); above it the pixel error is raised."));
static TAutoConsoleVariable<bool> CVarFlipWinding(TEXT("AV.Voxel.FlipWinding"), true, TEXT("Reverse triangle order for Unreal's front-face convention."));
static TAutoConsoleVariable<bool> CVarFreeze(TEXT("AV.Voxel.Freeze"), false, TEXT("Freeze LOD selection and commits: the terrain on screen stays exactly as it is (inspect the current leaf set; A/B tests at a fixed terrain)."));
static TAutoConsoleVariable<bool> CVarRayTracing(TEXT("AV.Voxel.RayTracing"), true,
	TEXT("Displayed terrain chunks are visible to hardware ray tracing (Lumen HWRT). Staged and pooled chunks never are."));
static TAutoConsoleVariable<float> CVarRayTracingRange(TEXT("AV.Voxel.RayTracingRange"), 1500.0f,
	TEXT("Terrain of LOD 4 and coarser that is farther away than this (m) gets no ray tracing geometry when it is built. Lumen's rays end long before it, ")
	TEXT("yet it is more than a third of all chunks, and the memory it takes drives nearer geometry out. 0 = all terrain has it."));
static TAutoConsoleVariable<FString> CVarMaterial(TEXT("AV.Voxel.Material"), TEXT("/Game/AVRender/Materials/M_AVTerrain.M_AVTerrain"),
	TEXT("Terrain material (falls back to WorldGridMaterial when missing). Per-chunk material palette: custom primitive data 0-7 = terrain material ids, ")
	TEXT("8-10 = chunk origin frame-local metres mod AV::Voxel::TextureWrapMetres, 11 = LOD. Vertex weights of palette slots 0-3 in vertex colour RGBA, 4-5 in UV0, 6-7 in UV1."));

static TAutoConsoleVariable<int32> CVarRenderer(TEXT("AV.Voxel.Renderer"), 1,
	TEXT("Terrain renderer: 1 = merged batches through AVTerrainMeshComponent's scene proxy, 0 = clustered ProceduralMeshComponents (fallback). Applies on restream."));
static TAutoConsoleVariable<int32> CVarClusterLevels(TEXT("AV.Voxel.ClusterLevels"), 1,
	TEXT("Chunks merged into one draw: same-LOD chunks under one ancestor this many levels up (1 = up to 2x2x2, 2 = 4x4x4). 0 = one draw per chunk. Applies on restream. Kanpeki spawn GPU: 1 = 12.2 ms, 2 = 18.7 ms, 3 = 20.2 ms (bigger batches cost shadow depth and Lumen time)."));
static TAutoConsoleVariable<bool> CVarStaticDrawPath(TEXT("AV.Voxel.StaticDrawPath"), false,
	TEXT("Terrain proxy uses static relevance (cached mesh draw commands) instead of dynamic. Applies to batches uploaded afterwards."));
static TAutoConsoleVariable<int32> CVarShadowMaxLod(TEXT("AV.Voxel.ShadowMaxLod"), -1, TEXT("Terrain batches coarser than this LOD cast no shadows; -1 = all cast."));
static TAutoConsoleVariable<float> CVarCollisionWaitMs(TEXT("AV.Voxel.CollisionWaitMs"), 750.0f,
	TEXT("Longest a swap waits for near-ground collision to finish cooking (ms)."));
static TAutoConsoleVariable<float> CVarOffscreenDetail(TEXT("AV.Voxel.OffscreenDetail"), 0.5f,
	TEXT("Frustum priority: screen-space error of chunks outside the camera's view cone is scaled by this (1 = no frustum priority)."));
static TAutoConsoleVariable<float> CVarViewConeMargin(TEXT("AV.Voxel.ViewConeMarginDeg"), 20.0f, TEXT("Degrees added to the frustum's half diagonal for the view cone."));
static TAutoConsoleVariable<int32> CVarBakeOps(TEXT("AV.Voxel.BakeOps"), 16,
	TEXT("A chunk whose mesh job would replay this many edit ops (beyond its last bake) bakes them into a cached grid. 0 = never bake."));
static TAutoConsoleVariable<int32> CVarBakeCacheMB(TEXT("AV.Voxel.BakeCacheMB"), 64, TEXT("Baked edit grid cache cap (MB)."));
static TAutoConsoleVariable<bool> CVarShell(TEXT("AV.Voxel.Shell"), true, TEXT("Draw the heightfield shell instead of voxel terrain at high altitude."));
static TAutoConsoleVariable<float> CVarShellAltitude(TEXT("AV.Voxel.ShellAltitude"), 0.08f,
	TEXT("Altitude, as a fraction of the mean radius, above which the heightfield shell replaces voxel terrain (500 km planet: 40 km)."));
static TAutoConsoleVariable<float> CVarShellMinAltitudeKm(TEXT("AV.Voxel.ShellMinAltitudeKm"), 8.0f, TEXT("Lower bound of the shell altitude (km)."));
static TAutoConsoleVariable<int32> CVarShellMinLod(TEXT("AV.Voxel.ShellMinLod"), 6, TEXT("Finest shell patch LOD (6 = 32 m cells on a 0.5 m lattice)."));
static TAutoConsoleVariable<int32> CVarShellMaxPatches(TEXT("AV.Voxel.ShellMaxPatches"), 1500, TEXT("Most shell patches one selection may choose."));
static TAutoConsoleVariable<int32> CVarShellRadialSteps(TEXT("AV.Voxel.ShellRadialSteps"), 40, TEXT("Radial samples per shell column before the Newton refinement."));
static TAutoConsoleVariable<int32> CVarShellCacheMB(TEXT("AV.Voxel.ShellCacheMB"), 384, TEXT("CPU shell patch cache cap (MB)."));

// --- Worker-side types --------------------------------------------------------------------------

/** IAVDensitySource -> pure DensityFunction. The UObject is kept alive by the subsystem. */
struct FAVVoxelDensityAdapter final : AV::Voxel::DensityFunction
{
	const IAVDensitySource* Source = nullptr;

	virtual AV::VoxelSample Sample(const AV::DVec3& P, int32_t Lod) const override
	{
		const FAVVoxelSample S = Source->Sample(P.X, P.Y, P.Z, Lod);
		AV::VoxelSample Out;
		Out.Distance = S.Distance;
		Out.Material = S.Material;
		Out.SecondaryMaterial = S.SecondaryMaterial;
		Out.Blend = S.Blend;
		return Out;
	}

#if defined(AV_DENSITY_SAMPLE_COLUMNS)
	// Batched column sampling (IAVDensitySource::SampleColumns, agreed with WS2).
	virtual void SampleColumns(const AV::DVec3* Dirs, int32_t NumDirs, const double* Radii, int32_t NumRadii, int32_t Lod, AV::VoxelSample* Out) const override
	{
		TArray<FVector3d, TInlineAllocator<1>> D;
		D.SetNumUninitialized(NumDirs);
		for (int32_t I = 0; I < NumDirs; ++I)
		{
			D[I] = FVector3d(Dirs[I].X, Dirs[I].Y, Dirs[I].Z);
		}
		TArray<FAVVoxelSample> S;
		S.SetNumUninitialized(NumDirs * NumRadii);
		Source->SampleColumns(D, TArrayView<const double>(Radii, NumRadii), Lod, S);
		for (int32_t I = 0; I < S.Num(); ++I)
		{
			Out[I] = {S[I].Distance, S[I].Material, S[I].SecondaryMaterial, S[I].Blend};
		}
	}

	static TArray<FVector3d> ToUnreal(const AV::DVec3* Dirs, int32_t NumDirs)
	{
		TArray<FVector3d> D;
		D.SetNumUninitialized(NumDirs);
		for (int32_t I = 0; I < NumDirs; ++I)
		{
			D[I] = FVector3d(Dirs[I].X, Dirs[I].Y, Dirs[I].Z);
		}
		return D;
	}

	virtual ColumnRange ColumnBounds(const AV::DVec3* Dirs, int32_t NumDirs, int32_t Lod) const override
	{
		const TArray<FVector3d> D = ToUnreal(Dirs, NumDirs);
		ColumnRange R;
		return Source->ColumnBounds(D, Lod, R.SolidBelow, R.TunnelBelow, R.AirAbove) ? R : ColumnRange();
	}

	virtual bool NoTunnel(const AV::DVec3* Dirs, int32_t NumDirs, double R0, double R1, int32_t Lod) const override
	{
		const TArray<FVector3d> D = ToUnreal(Dirs, NumDirs);
		return Source->NoTunnel(D, R0, R1, Lod);
	}
#endif
};

/** Everything a worker needs for one body. Immutable after creation except the caches. */
struct FAVVoxelBodyContext
{
	FName Body;
	AV::Voxel::CubeSphereLattice Lattice;
	FAVVoxelDensityAdapter Density;
	AV::Voxel::ColumnBoundsCache Bounds; // where the ground of each chunk column lies
	double ShellMin = 0.0; // generator radius bounds, for the heightfield shell
	double ShellMax = 0.0;
	double SeaRadius = 0.0; // ocean surface radius (m); 0 = no ocean
	std::atomic<int32> InFlight{0};
	std::atomic<int64> ShoreMoved{0}; // vertices the shore clamp moved (diagnostics)
	std::atomic<bool> bCancelled{false};

	// Compressed base sample grids (pre-edit), keyed by chunk.
	struct FGrid
	{
		TArray<uint8> Bytes;
		uint64 Stamp = 0;
		uint64 Seq = 0; // bakes: highest edit Seq inside
	};
	FCriticalSection GridLock;
	TMap<uint64, FGrid> Grids;
	int64 GridBytes = 0;
	uint64 GridStamp = 0;

	// Baked edit grids (Pure/AVSurfaceNets.h, MeshRequest::BakedGrid). A cache: dropped whenever
	// the op log changes other than by appending.
	FCriticalSection BakeLock;
	TMap<uint64, FGrid> Bakes;
	int64 BakeBytes = 0;
	uint64 BakeStamp = 0;
	uint64 BakeEpoch = 0;

	static void EvictOldestQuarter(TMap<uint64, FGrid>& Map, int64& Bytes)
	{
		TArray<TPair<uint64, uint64>> ByAge;
		for (const auto& It : Map)
		{
			ByAge.Emplace(It.Value.Stamp, It.Key);
		}
		ByAge.Sort([](const TPair<uint64, uint64>& A, const TPair<uint64, uint64>& B) { return A.Key < B.Key; });
		for (int32 I = 0; I < FMath::Max(1, ByAge.Num() / 4); ++I)
		{
			Bytes -= Map[ByAge[I].Value].Bytes.Num();
			Map.Remove(ByAge[I].Value);
		}
	}

	bool GetGrid(uint64 Key, std::vector<AV::Voxel::QSample>& Out)
	{
		std::vector<uint8> Bytes;
		{
			FScopeLock Lock(&GridLock);
			FGrid* G = Grids.Find(Key);
			if (!G)
			{
				return false;
			}
			G->Stamp = ++GridStamp;
			Bytes.assign(G->Bytes.GetData(), G->Bytes.GetData() + G->Bytes.Num());
		}
		return AV::Voxel::GridCodec::Decode(Bytes, size_t(AV::Voxel::SurfaceNetsMesher::GridCount), Out);
	}

	void PutGrid(uint64 Key, const std::vector<AV::Voxel::QSample>& Grid, int64 CapBytes)
	{
		std::vector<uint8_t> Encoded;
		AV::Voxel::GridCodec::Encode(Grid, Encoded);
		FScopeLock Lock(&GridLock);
		FGrid& G = Grids.FindOrAdd(Key);
		GridBytes += int64(Encoded.size()) - G.Bytes.Num();
		G.Bytes = TArray<uint8>(Encoded.data(), int32(Encoded.size()));
		G.Stamp = ++GridStamp;
		if (GridBytes > CapBytes)
		{
			EvictOldestQuarter(Grids, GridBytes);
		}
	}

	uint64 GetBakeEpoch()
	{
		FScopeLock Lock(&BakeLock);
		return BakeEpoch;
	}

	bool GetBake(uint64 Key, uint64 Epoch, std::vector<AV::Voxel::FieldValue>& Out, uint64& OutSeq)
	{
		std::vector<uint8_t> Bytes;
		{
			FScopeLock Lock(&BakeLock);
			FGrid* G = Epoch == BakeEpoch ? Bakes.Find(Key) : nullptr;
			if (!G)
			{
				return false;
			}
			G->Stamp = ++BakeStamp;
			OutSeq = G->Seq;
			Bytes.assign(G->Bytes.GetData(), G->Bytes.GetData() + G->Bytes.Num());
		}
		return AV::Voxel::BakedCodec::Decode(Bytes, size_t(AV::Voxel::SurfaceNetsMesher::GridCount), Out);
	}

	void PutBake(uint64 Key, uint64 Epoch, const std::vector<AV::Voxel::FieldValue>& Grid, uint64 Seq, int64 CapBytes)
	{
		std::vector<uint8_t> Encoded;
		AV::Voxel::BakedCodec::Encode(Grid, Encoded);
		FScopeLock Lock(&BakeLock);
		if (Epoch != BakeEpoch)
		{
			return; // the op log was rewritten while this job ran
		}
		FGrid& G = Bakes.FindOrAdd(Key);
		if (G.Seq > Seq)
		{
			return; // a newer bake landed first
		}
		BakeBytes += int64(Encoded.size()) - G.Bytes.Num();
		G.Bytes = TArray<uint8>(Encoded.data(), int32(Encoded.size()));
		G.Seq = Seq;
		G.Stamp = ++BakeStamp;
		if (BakeBytes > CapBytes)
		{
			EvictOldestQuarter(Bakes, BakeBytes);
		}
	}

	void ClearBakes()
	{
		FScopeLock Lock(&BakeLock);
		Bakes.Empty();
		BakeBytes = 0;
		++BakeEpoch;
	}
};

struct FAVVoxelSelectionResult
{
	TSharedPtr<FAVVoxelBodyContext> Context;
	TSharedPtr<AV::Voxel::VoxelOctree> Tree;
	std::vector<std::pair<uint64_t, AV::Voxel::LodRing>> Leaves; // highest error (nearest) first
	FString LodHistogram; // " lod:count ..."
	AV::Voxel::SelectionStats Stats;
	double Ms = 0.0;
};

struct FAVShellSelectionResult
{
	TSharedPtr<FAVVoxelBodyContext> Context;
	std::vector<uint64_t> Leaves; // highest error first
	std::unordered_set<uint64_t> Interior;
	double Ms = 0.0;
};

using FAVTerrainResultQueue = TQueue<TSharedPtr<FAVTerrainMesh>, EQueueMode::Mpsc>;

namespace AVVoxelPrivate
{
	AV::Voxel::SurfaceNetsMesher& ThreadMesher()
	{
		thread_local AV::Voxel::SurfaceNetsMesher Mesher;
		return Mesher;
	}

	AV::Voxel::HeightShellBuilder& ThreadShellBuilder()
	{
		thread_local AV::Voxel::HeightShellBuilder Builder;
		return Builder;
	}

	double InfluenceRadius(const AV::Voxel::CubeSphereLattice& L, const AV::Voxel::ChunkKey& K, AV::DVec3& OutCentre)
	{
		double R;
		L.Bounds(K, OutCentre, R);
		return R + 3.0 * L.VoxelSize(K.Lod);
	}

	/** What other plugins need to know about a displayed chunk (corners, radial span). */
	FAVTerrainChunkInfo MakeChunkInfo(const AV::Voxel::CubeSphereLattice& L, uint64 Key)
	{
		const AV::Voxel::ChunkKey K = AV::Voxel::ChunkKey::Unpack(Key);
		const double A0 = double(K.MinA()), B0 = double(K.MinB()), S = double(K.SizeLod0());
		const double C0 = double(K.MinC());
		FAVTerrainChunkInfo I;
		I.Key = Key;
		I.Lod = K.Lod;
		I.Column = AV::ChunkColumn::Pack(K.Face, K.Lod, uint32(K.X), uint32(K.Y));
		// Counter-clockwise seen from outside (face axes satisfy U x V = N).
		const double A[4] = {A0, A0 + S, A0 + S, A0};
		const double B[4] = {B0, B0, B0 + S, B0 + S};
		for (int32 C = 0; C < 4; ++C)
		{
			const AV::DVec3 D = L.Direction(K.Face, A[C], B[C]);
			I.Corners[C] = FVector3d(D.X, D.Y, D.Z);
		}
		I.MinRadius = L.Radius(C0);
		I.MaxRadius = L.Radius(C0 + S);
		return I;
	}

	struct FMeshJobParams
	{
		bool bFlipWinding = true;
		int64 GridCapBytes = 0;
		int32 BakeOps = 0;
		int64 BakeCapBytes = 0;
		double ShoreBandVoxels = 0.0;
		double ShoreMinOffset = 0.3;
		bool bSkipEmpty = true;
	};

	void RunMeshJob(TSharedPtr<FAVVoxelBodyContext> Ctx, uint64 Key, AV::Voxel::LodRing Ring, uint64 RingHash, std::vector<AV::Voxel::EditOp> Ops,
		FMeshJobParams Params, TSharedPtr<FAVTerrainResultQueue, ESPMode::ThreadSafe> Queue)
	{
		ON_SCOPE_EXIT { Ctx->InFlight.fetch_sub(1); };
		if (Ctx->bCancelled.load())
		{
			return;
		}
		SCOPE_CYCLE_COUNTER(STAT_AV_VoxelMeshJob);
		const double T0 = FPlatformTime::Seconds();

		AV::Voxel::MeshRequest Req;
		Req.Lattice = &Ctx->Lattice;
		Req.Key = AV::Voxel::ChunkKey::Unpack(Key);
		Req.Ring = Ring;
		Req.Density = &Ctx->Density;
		Req.Ops = &Ops;
		Req.SeaRadius = Ctx->SeaRadius;
		Req.ShoreBandVoxels = Params.ShoreBandVoxels;
		Req.ShoreMinOffset = Params.ShoreMinOffset;
		std::vector<AV::Voxel::QSample> Cached, Fresh;
		const bool bCached = Ctx->GetGrid(Key, Cached);
		Req.CachedGrid = bCached ? &Cached : nullptr;
		Req.OutGrid = bCached ? nullptr : &Fresh;
		Req.Bounds = Params.bSkipEmpty ? &Ctx->Bounds : nullptr;

		// Edit baking: reuse a bake, and make a new one once enough ops pile up beyond it.
		std::vector<AV::Voxel::FieldValue> Baked, NewBake;
		uint64 BakedSeq = 0, NewSeq = 0;
		uint64 Epoch = 0;
		if (Params.BakeOps > 0 && Ops.size() >= size_t(Params.BakeOps))
		{
			Epoch = Ctx->GetBakeEpoch();
			size_t Newer = Ops.size();
			if (Ctx->GetBake(Key, Epoch, Baked, BakedSeq))
			{
				Req.BakedGrid = &Baked;
				Req.BakedSeq = BakedSeq;
				Newer = size_t(std::count_if(Ops.begin(), Ops.end(), [BakedSeq](const AV::Voxel::EditOp& Op) { return Op.Seq > BakedSeq; }));
			}
			if (Newer >= size_t(Params.BakeOps))
			{
				Req.OutBakedGrid = &NewBake;
				Req.OutBakedSeq = &NewSeq;
			}
		}

		AV::Voxel::ChunkMesh Mesh;
		ThreadMesher().Mesh(Req, Mesh);
		if (const int32 Moved = ThreadMesher().LastShoreMoved())
		{
			Ctx->ShoreMoved.fetch_add(Moved, std::memory_order_relaxed);
		}
		if (!Fresh.empty())
		{
			Ctx->PutGrid(Key, Fresh, Params.GridCapBytes);
		}
		if (Req.OutBakedGrid)
		{
			Ctx->PutBake(Key, Epoch, NewBake, NewSeq, Params.BakeCapBytes);
		}

		TSharedPtr<FAVTerrainMesh> R = MakeShared<FAVTerrainMesh>();
		R->Context = Ctx;
		R->Key = Key;
		R->RingHash = RingHash;
		R->Lod = Req.Key.Lod;
		AV::DVec3 Centre;
		R->InfluenceRadius = InfluenceRadius(Ctx->Lattice, Req.Key, Centre);
		AVTerrain::BuildMesh(Mesh.Positions, Mesh.Normals, Mesh.Materials, Mesh.Indices, Mesh.Origin, Params.bFlipWinding, *R);
		R->SeamPolygons = Mesh.SeamPolygons;
		R->MissingCells = Mesh.MissingCells;
		R->MeshMs = (FPlatformTime::Seconds() - T0) * 1000.0;
		Queue->Enqueue(R);
	}

	void RunShellJob(TSharedPtr<FAVVoxelBodyContext> Ctx, uint64 Key, AV::Voxel::ShellSettings Settings, bool bFlipWinding,
		TSharedPtr<FAVTerrainResultQueue, ESPMode::ThreadSafe> Queue)
	{
		ON_SCOPE_EXIT { Ctx->InFlight.fetch_sub(1); };
		if (Ctx->bCancelled.load())
		{
			return;
		}
		SCOPE_CYCLE_COUNTER(STAT_AV_ShellJob);
		const double T0 = FPlatformTime::Seconds();
		AV::Voxel::ShellPatchMesh Patch;
		ThreadShellBuilder().Build(Ctx->Lattice, Ctx->Density, Settings, AV::Voxel::ChunkKey::Unpack(Key), Patch);
		TSharedPtr<FAVTerrainMesh> R = MakeShared<FAVTerrainMesh>();
		R->Context = Ctx;
		R->Key = Key;
		R->Lod = AV::Voxel::ChunkKey::Unpack(Key).Lod;
		R->bShell = true;
		AVTerrain::BuildMesh(Patch.Positions, Patch.Normals, Patch.Materials, Patch.Indices, Patch.Origin, bFlipWinding, *R);
		R->MeshMs = (FPlatformTime::Seconds() - T0) * 1000.0;
		Queue->Enqueue(R);
	}
} // namespace AVVoxelPrivate

// --- Subsystem ------------------------------------------------------------------------------------

UAVVoxelWorldSubsystem* UAVVoxelWorldSubsystem::Get(const UObject* WorldContext)
{
	const UWorld* World = WorldContext ? WorldContext->GetWorld() : nullptr;
	return World ? World->GetSubsystem<UAVVoxelWorldSubsystem>() : nullptr;
}

bool UAVVoxelWorldSubsystem::DoesSupportWorldType(const EWorldType::Type WorldType) const
{
	return WorldType == EWorldType::Game || WorldType == EWorldType::PIE;
}

void UAVVoxelWorldSubsystem::AddReferencedObjects(UObject* InThis, FReferenceCollector& Collector)
{
	UAVVoxelWorldSubsystem* This = CastChecked<UAVVoxelWorldSubsystem>(InThis);
	if (This->VoxelLayer)
	{
		This->VoxelLayer->AddReferencedObjects(Collector);
	}
	if (This->ShellLayer)
	{
		This->ShellLayer->AddReferencedObjects(Collector);
	}
	if (This->NearGround)
	{
		This->NearGround->AddReferencedObjects(Collector);
	}
	Super::AddReferencedObjects(InThis, Collector);
}

void UAVVoxelWorldSubsystem::Initialize(FSubsystemCollectionBase& Collection)
{
	Super::Initialize(Collection);
	Collection.InitializeDependency<UAVFrameSubsystem>();
	Collection.InitializeDependency<UAVServiceRegistry>();
	Collection.InitializeDependency<UAVEventBus>();
	Collection.InitializeDependency<UAVDebugSubsystem>();
	Results = MakeShared<FAVTerrainResultQueue, ESPMode::ThreadSafe>();
	VoxelLayer = MakeShared<FAVTerrainLayer>(TEXT("voxel"));
	ShellLayer = MakeShared<FAVTerrainLayer>(TEXT("shell"));
	ShellLayer->SetVisible(false);
	NearGround = MakeShared<FAVNearGround>();
}

void UAVVoxelWorldSubsystem::OnWorldBeginPlay(UWorld& InWorld)
{
	Super::OnWorldBeginPlay(InWorld);
	if (UAVEventBus* Bus = UAVEventBus::Get(this))
	{
		HandoffHandle = Bus->Subscribe<FAVFrameHandoffEvent>([this](const FAVFrameHandoffEvent&) { bResetRequested = true; });
		ServiceHandle = Bus->Subscribe<FAVServiceChangedEvent>([this](const FAVServiceChangedEvent& E)
		{
			if (E.Interface == UAVDensitySource::StaticClass() && E.Key == ActiveBody)
			{
				bResetRequested = true; // a different generator took over this body
			}
		});
	}
	if (UAVDebugSubsystem* Debug = InWorld.GetSubsystem<UAVDebugSubsystem>())
	{
		OverlayHandle = Debug->OnCollectOverlayLines.AddUObject(this, &UAVVoxelWorldSubsystem::CollectOverlay);
	}
}

void UAVVoxelWorldSubsystem::Deinitialize()
{
	if (UAVEventBus* Bus = UAVEventBus::Get(this))
	{
		Bus->Unsubscribe(HandoffHandle);
		Bus->Unsubscribe(ServiceHandle);
	}
	if (UAVDebugSubsystem* Debug = GetWorld() ? GetWorld()->GetSubsystem<UAVDebugSubsystem>() : nullptr)
	{
		Debug->OnCollectOverlayLines.Remove(OverlayHandle);
	}
	ResetBody();
	// Workers hold raw pointers into retired contexts' density providers: wait for them.
	for (const TSharedPtr<FAVVoxelBodyContext>& C : RetiredContexts)
	{
		while (C->InFlight.load() > 0)
		{
			FPlatformProcess::Sleep(0.001f);
		}
	}
	if (bSelectionInFlight)
	{
		SelectionFuture.Wait();
	}
	if (bShellSelectionInFlight)
	{
		ShellSelectionFuture.Wait();
	}
	RetiredContexts.Empty();
	RetiredDensityObjects.Empty();
	NearGround.Reset();
	VoxelLayer.Reset();
	ShellLayer.Reset();
	Super::Deinitialize();
}

TStatId UAVVoxelWorldSubsystem::GetStatId() const
{
	RETURN_QUICK_DECLARE_CYCLE_STAT(UAVVoxelWorldSubsystem, STATGROUP_Tickables);
}

int32 UAVVoxelWorldSubsystem::GetJobsInFlight() const
{
	return Context.IsValid() ? Context->InFlight.load() : 0;
}

int32 UAVVoxelWorldSubsystem::GetVisibleChunkCount() const
{
	return VoxelLayer ? VoxelLayer->NumChunks() : 0;
}

const AV::Voxel::CubeSphereLattice* UAVVoxelWorldSubsystem::GetLattice() const
{
	return Context.IsValid() ? &Context->Lattice : nullptr;
}

int32 UAVVoxelWorldSubsystem::MaxJobs() const
{
	if (CVarMaxJobs.GetValueOnGameThread() > 0)
	{
		return CVarMaxJobs.GetValueOnGameThread();
	}
	const int32 Workers = FTaskGraphInterface::Get().GetNumWorkerThreads();
	// "movement" only times the catch-up of somebody who set off again; it is no arrival.
	const bool bArriving = SettleEpochStart < 0.0 || (SettleEpochReason != TEXT("movement") && FPlatformTime::Seconds() - SettleEpochStart < 20.0);
	if (bArriving || FocusSpeed > 30.0)
	{
		return FMath::Max(2, Workers * 2);
	}
	return CVarCalmJobs.GetValueOnGameThread() > 0 ? CVarCalmJobs.GetValueOnGameThread() : FMath::Max(2, Workers / 2);
}

double UAVVoxelWorldSubsystem::ShellAltitude() const
{
	const double R = Context.IsValid() ? Context->Lattice.MeanRadius : 0.0;
	return FMath::Max(double(CVarShellAltitude.GetValueOnGameThread()) * R, double(CVarShellMinAltitudeKm.GetValueOnGameThread()) * 1000.0);
}

namespace AVVoxelPrivate
{
	/** Target leaves the schedule walk and the commit check handle per frame (about 1 ms and 0.5 ms). */
	constexpr int32 ScanSlice = 2048;
	constexpr int32 CommitSlice = 4096;

	/** Smoothed wall time of one Tick section, for the overlay's game-thread breakdown. */
	struct FSectionTimer
	{
		double& Out;
		double T0;
		explicit FSectionTimer(double& InOut) : Out(InOut), T0(FPlatformTime::Seconds()) {}
		~FSectionTimer() { Out = FMath::Lerp(Out, (FPlatformTime::Seconds() - T0) * 1000.0, 0.05); }
	};
}

void UAVVoxelWorldSubsystem::Tick(float DeltaTime)
{
	AV_SCOPE_CYCLE(STAT_AV_VoxelGameThread, VoxelGameThread);
	using AVVoxelPrivate::FSectionTimer;
	const double Start = FPlatformTime::Seconds();
	const double Deadline = Start + CVarGameThreadBudget.GetValueOnGameThread() * 0.001;
	++FrameCounter;
	if (FrameCounter % 60 == 0)
	{
		uint32 NotDrawn = 0, NotTraced = 0;
		UAVTerrainMeshComponent::TakeFlicker(NotDrawn, NotTraced);
		if (NotDrawn + NotTraced > 0)
		{
			UE_LOG(LogAetherVoxel, Warning, TEXT("AVVoxel: flicker risk in the last 60 frames: terrain shown before its buffers %u times, left out of ray tracing (evicted) %u times."), NotDrawn, NotTraced);
		}
	}

	// The frame that shows a swap is paid for over the next frames (the render thread runs one
	// frame behind): log the worst of them, so a swap hitch is measured, not sampled.
	if (VoxelLayer.IsValid() && !VoxelLayer->IsIdle())
	{
		StageHitchMaxMs = FMath::Max(StageHitchMaxMs, FApp::GetDeltaTime() * 1000.0); // staging has its own cost
	}
	if (SwapHitchFrames > 0)
	{
		SwapHitchMaxMs = FMath::Max(SwapHitchMaxMs, FApp::GetDeltaTime() * 1000.0);
		SwapHitchGameMs = FMath::Max(SwapHitchGameMs, double(FPlatformTime::ToMilliseconds(GGameThreadTime)));
		SwapHitchRenderMs = FMath::Max(SwapHitchRenderMs, double(FPlatformTime::ToMilliseconds(GRenderThreadTime)));
		SwapHitchGpuMs = FMath::Max(SwapHitchGpuMs, double(FPlatformTime::ToMilliseconds64(RHIGetGPUFrameCycles(0))));
		if (--SwapHitchFrames == 0 && CVarLogCommits.GetValueOnGameThread())
		{
			const IConsoleVariable* Prebuild = IConsoleManager::Get().FindConsoleVariable(TEXT("AV.Voxel.PrebuildGpu"));
			UE_LOG(LogAetherVoxel, Log, TEXT("AVVoxel: commit %d swap: worst frame %.1f ms over the next 4 (game %.1f, render %.1f, GPU %.1f; showing it took %.1f, telling the others %.1f; +%d -%d chunks, prebuilt GPU %s); worst while staging %.1f ms (%.0f MB in %d frames); %d merges wait, %d old clusters were left, %d components rest."),
				SwapHitchCommit, SwapHitchMaxMs, SwapHitchGameMs, SwapHitchRenderMs, SwapHitchGpuMs, SwapShowMs, SwapPublishMs, SwapHitchAdded, SwapHitchRemoved, Prebuild && Prebuild->GetBool() ? TEXT("on") : TEXT("off"),
				SwapStageMs, double(VoxelLayer->LastStagedBytes()) / 1048576.0, VoxelLayer->LastStagedFrames(), WaitingMerges, VoxelLayer->LeftRetired(), VoxelLayer->RestingComponents());
		}
	}

	// Free retired contexts once their jobs have drained.
	for (int32 I = RetiredContexts.Num() - 1; I >= 0; --I)
	{
		if (RetiredContexts[I]->InFlight.load() == 0)
		{
			RetiredContexts.RemoveAt(I);
		}
	}
	if (RetiredContexts.IsEmpty())
	{
		RetiredDensityObjects.Empty();
	}

	if (!CVarVoxelEnable.GetValueOnGameThread())
	{
		if (Context.IsValid())
		{
			ResetBody();
		}
		return;
	}

	{
		FSectionTimer T(SectionMs[SecFrame]);
		FollowActiveFrame();
	}
	if (!Context.IsValid())
	{
		return;
	}

	if (const float Churn = CVarChurnSeconds.GetValueOnGameThread(); Churn > 0.0f && ChurnDone < CVarChurnCycles.GetValueOnGameThread())
	{
		if (ChurnLast <= 0.0 || Start - ChurnLast >= Churn)
		{
			ChurnLast = Start;
			++ChurnDone;
			UE_LOG(LogAetherVoxel, Log, TEXT("AVVoxel churn: cycle %d/%d (restream every %.1f s, %d layer swaps so far)."),
				ChurnDone, CVarChurnCycles.GetValueOnGameThread(), Churn, CommitsDone);
			Restream();
		}
	}

	{
		FSectionTimer T(SectionMs[SecFoci]);
		GatherFoci(Foci, ViewScale);
		UpdateMode();
		TrackFocusJumps(DeltaTime, Start);
	}
	{
		AV_SCOPE_CYCLE(STAT_AV_VoxelDrain, VoxelDrain);
		FSectionTimer T(SectionMs[SecDrain]);
		DrainResults(Deadline);
	}
	{
		AV_SCOPE_CYCLE(STAT_AV_VoxelSelectStart, VoxelSelectStart);
		FSectionTimer T(SectionMs[SecSelect]);
		if (bVoxelActive)
		{
			if (VoxelLayer->IsIdle())
			{
				AdoptSelection();
			}
			MaybeStartSelection(Start);
		}
		if (bShellActive)
		{
			if (ShellLayer->IsIdle())
			{
				AdoptShellSelection();
			}
			MaybeStartShellSelection(Start);
		}
	}
	{
		AV_SCOPE_CYCLE(STAT_AV_VoxelSchedule, VoxelSchedule);
		FSectionTimer T(SectionMs[SecSchedule]);
		if (bVoxelActive)
		{
			ScheduleJobs();
		}
		if (bShellActive)
		{
			ScheduleShellJobs();
		}
	}
	{
		AV_SCOPE_CYCLE(STAT_AV_VoxelCommitCheck, VoxelCommitCheck);
		FSectionTimer T(SectionMs[SecCommit]);
		if (bVoxelActive)
		{
			MaybeBeginVoxelCommit();
		}
		if (bShellActive)
		{
			MaybeBeginShellCommit();
		}
	}
	{
		FSectionTimer T(SectionMs[SecLayers]);
		TickLayers(Deadline);
		TickNearGround();
	}
	{
		AV_SCOPE_CYCLE(STAT_AV_VoxelEvict, VoxelEvict);
		FSectionTimer T(SectionMs[SecEvict]);
		EvictCaches();
	}
	UpdateSettled(Start);

	SET_DWORD_STAT(STAT_AV_VoxelVisible, VoxelLayer->NumChunks());
	SET_DWORD_STAT(STAT_AV_VoxelJobs, GetJobsInFlight());
	SET_DWORD_STAT(STAT_AV_VoxelPending, PendingMeshes);
	SET_DWORD_STAT(STAT_AV_TerrainBatches, (VoxelLayer->IsVisible() ? VoxelLayer->NumBatches() : 0) + (ShellLayer->IsVisible() ? ShellLayer->NumBatches() : 0));
	const double Ms = (FPlatformTime::Seconds() - Start) * 1000.0;
	SmoothedGameThreadMs = FMath::Lerp(SmoothedGameThreadMs, Ms, 0.05);
	PeakGameThreadMs = FMath::Max(PeakGameThreadMs * 0.995, Ms);
}

// --- Body lifecycle -------------------------------------------------------------------------------

void UAVVoxelWorldSubsystem::FollowActiveFrame()
{
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	if (!Frames || !Registry)
	{
		return;
	}
	const FName Body = Frames->GetActiveFrameId();
	UObject* Provider = Registry->GetRaw(UAVDensitySource::StaticClass(), Body);
	if (!bResetRequested && Body == ActiveBody && Provider == DensityObject && (Context.IsValid() || !Provider))
	{
		if (bRestreamRequested)
		{
			bRestreamRequested = false;
			if (Context.IsValid())
			{
				RestreamInPlace(); // same body: keep the ground until the re-meshed set is ready
			}
		}
		return;
	}
	bResetRequested = false;
	bRestreamRequested = false;
	ResetBody();
	ActiveBody = Body;
	SettleEpochStart = -1.0; // the next tick with a focus starts it ("arrival")
	bHasLastFocus = false;
	IAVDensitySource* Density = Cast<IAVDensitySource>(Provider);
	if (!Density)
	{
		return; // deep space or a ship frame: no terrain
	}
	DensityObject = Provider;
	Context = MakeBodyContext(Body, Density);
	Committed = MakeShared<AV::Voxel::VoxelOctree>(&Context->Lattice);
	EditsFor(Body).SetLattice(&Context->Lattice);

	if (!BodyActor)
	{
		FActorSpawnParameters Params;
		Params.ObjectFlags |= RF_Transient;
		BodyActor = GetWorld()->SpawnActor<AActor>(AActor::StaticClass(), FTransform::Identity, Params);
		USceneComponent* Root = NewObject<USceneComponent>(BodyActor, TEXT("VoxelRoot"));
		Root->SetMobility(EComponentMobility::Movable);
		BodyActor->SetRootComponent(Root);
		Root->RegisterComponent();
#if WITH_EDITOR
		BodyActor->SetActorLabel(TEXT("AV_VoxelTerrain"));
#endif
	}
	ConfigureLayers();
	const AV::Voxel::CubeSphereLattice& L = Context->Lattice;
	UE_LOG(LogAetherVoxel, Log, TEXT("AVVoxel: streaming %s, r=%.1f km, voxel %.4f m, %d x %d roots/face at LOD %d, %s renderer, cluster levels %d, shell above %.1f km"),
		*Body.ToString(), L.MeanRadius / 1000.0, L.Unit, L.RootsPerFace, L.RootsPerFace, L.RootLod,
		VoxelLayer->GetSettings().Renderer == EAVTerrainRenderer::Proxy ? TEXT("proxy") : TEXT("ProcMesh"), VoxelLayer->GetSettings().ClusterLevels,
		ShellAltitude() / 1000.0);
}

TSharedPtr<FAVVoxelBodyContext> UAVVoxelWorldSubsystem::MakeBodyContext(FName Body, IAVDensitySource* Density) const
{
	TSharedPtr<FAVVoxelBodyContext> C = MakeShared<FAVVoxelBodyContext>();
	C->Body = Body;
	C->Lattice = AV::Voxel::CubeSphereLattice(Density->GetMeanRadius());
	C->Density.Source = Density;
	Density->GetRadiusBounds(C->ShellMin, C->ShellMax);
	// The ocean, when the provider also describes the surface (AVPlanetGen does).
	if (const IAVPlanetSurface* Surface = Cast<IAVPlanetSurface>(DensityObject.Get()))
	{
		double Sea = 0.0;
		if (Surface->GetSeaLevelRadius(Sea) && Sea > 0.0)
		{
			C->SeaRadius = Sea;
		}
	}
	return C;
}

void UAVVoxelWorldSubsystem::RestreamInPlace()
{
	// A restream used to go through ResetBody, which released every batch at once: the ground
	// collision vanished while the first chunks re-meshed and the player fell through the world.
	// Now the displayed batches (and their collision) stay; only the caches and the context are
	// replaced. The previous leaf set seeds the first selection at no budget cost, so the first
	// commit is the same detail re-meshed with the current settings, and it swaps in as a whole
	// once its collision has cooked, like any other commit.
	IAVDensitySource* Density = Cast<IAVDensitySource>(DensityObject);
	if (!Density || !Context.IsValid())
	{
		return;
	}
	Context->bCancelled = true; // running jobs finish against the old context and are dropped
	RetiredContexts.Add(Context);
	RetiredDensityObjects.Add(DensityObject);
	Context = MakeBodyContext(ActiveBody, Density);
	EditsFor(ActiveBody).SetLattice(&Context->Lattice);
	if (Committed)
	{
		TSharedPtr<AV::Voxel::VoxelOctree> Rebound = MakeShared<AV::Voxel::VoxelOctree>(*Committed);
		Rebound->SetLattice(&Context->Lattice);
		Committed = Rebound;
	}
	else
	{
		Committed = MakeShared<AV::Voxel::VoxelOctree>(&Context->Lattice);
	}

	// New settings apply to the next swap; a commit in progress is dropped (Configure aborts it).
	ConfigureLayers(false);

	MeshCache.Empty();
	MeshCacheBytes = 0;
	JobsInFlight.Empty();
	StaleJobs.Empty();
	ClearTarget();
	TargetTree.Reset();
	CommittingTree.Reset();
	PendingMeshes = 0;
	bSelectSoon = true;
	ShellCache.Empty();
	ShellCacheBytes = 0;
	ShellJobs.Empty();
	ShellTarget.Empty();
	ShellPending = 0; // ShellInterior stays: it only seeds hysteresis
	bVoxelScheduleDirty = bVoxelCommitDirty = bShellScheduleDirty = bShellCommitDirty = bVoxelFullScan = true;
	PendingLeaves.Reset();
	bVoxelJobLimitHit = bShellJobLimitHit = false;
	StartSettleEpoch(FPlatformTime::Seconds(), TEXT("restream"));
	bAdoptedLimited = false;
	WaitingMerges = 0;
	bTargetShown = false;
	UE_LOG(LogAetherVoxel, Log, TEXT("AVVoxel: restreaming %s in place (%d chunks stay visible until the re-meshed set is ready)"),
		*ActiveBody.ToString(), VoxelLayer->NumChunks());
}

void UAVVoxelWorldSubsystem::ConfigureLayers(bool bResetVisibility)
{
	FAVTerrainLayerSettings S;
	S.ClusterLevels = FMath::Max(0, CVarClusterLevels.GetValueOnGameThread());
	S.RootLod = Context->Lattice.RootLod;
#if AV_VOXEL_WITH_PROXY
	S.Renderer = CVarRenderer.GetValueOnGameThread() != 0 ? EAVTerrainRenderer::Proxy : EAVTerrainRenderer::ProcMesh;
#else
	S.Renderer = EAVTerrainRenderer::ProcMesh;
#endif
	S.bStaticDrawPath = CVarStaticDrawPath.GetValueOnGameThread();
	S.CollisionMaxLod = CVarCollisionMaxLod.GetValueOnGameThread();
	S.ShadowMaxLod = CVarShadowMaxLod.GetValueOnGameThread();
	S.bRayTracing = CVarRayTracing.GetValueOnGameThread();
	S.CollisionWaitSeconds = FMath::Max(0.0f, CVarCollisionWaitMs.GetValueOnGameThread()) * 0.001;
	VoxelLayer->Configure(BodyActor, GetTerrainMaterial(), S);

	// The shell is only drawn high above the ground: no collision.
	S.CollisionMaxLod = -1;
	ShellLayer->Configure(BodyActor, GetTerrainMaterial(), S);
	if (bResetVisibility)
	{
		ShellLayer->SetVisible(false);
		VoxelLayer->SetVisible(true);
	}
}

void UAVVoxelWorldSubsystem::PublishChunkEvent(const TArray<uint64>& Added, const TArray<uint64>& Removed, bool bReset)
{
	if (Added.IsEmpty() && Removed.IsEmpty() && !bReset)
	{
		return;
	}
	UAVEventBus* Bus = UAVEventBus::Get(this);
	if (!Bus)
	{
		return;
	}
	FAVTerrainChunksChangedEvent E;
	E.BodyId = ActiveBody;
	E.bReset = bReset;
	E.Removed = Removed;
	if (Context.IsValid())
	{
		E.Added.Reserve(Added.Num());
		for (const uint64 Key : Added)
		{
			E.Added.Add(AVVoxelPrivate::MakeChunkInfo(Context->Lattice, Key));
		}
	}
	Bus->Publish(E);
}

void UAVVoxelWorldSubsystem::ResetBody()
{
	if (Context.IsValid())
	{
		Context->bCancelled = true;
		RetiredContexts.Add(Context);
		if (DensityObject)
		{
			RetiredDensityObjects.Add(DensityObject);
		}
		// The edit store must not keep pointing at the retiring context's lattice.
		if (TSharedPtr<AV::Voxel::EditStore>* Store = EditStores.Find(ActiveBody))
		{
			(*Store)->SetLattice(nullptr);
		}
	}
	const bool bHadChunks = VoxelLayer && VoxelLayer->HasDisplayed();
	VoxelDropAt = 0;
	if (NearGround)
	{
		NearGround->Reset();
	}
	if (VoxelLayer)
	{
		VoxelLayer->ReleaseAll();
	}
	if (ShellLayer)
	{
		ShellLayer->ReleaseAll();
		ShellLayer->SetVisible(false);
	}
	if (VoxelLayer)
	{
		VoxelLayer->SetVisible(true);
	}
	if (bHadChunks)
	{
		PublishChunkEvent({}, {}, true);
	}
	Context.Reset();
	DensityObject = nullptr;
	MeshCache.Empty();
	MeshCacheBytes = 0;
	JobsInFlight.Empty();
	StaleJobs.Empty();
	ClearTarget();
	TargetTree.Reset();
	CommittingTree.Reset();
	Committed.Reset();
	bSelectSoon = true;
	ShellCache.Empty();
	ShellCacheBytes = 0;
	ShellJobs.Empty();
	ShellTarget.Empty();
	ShellInterior.clear();
	ShellPending = 0;
	bVoxelScheduleDirty = bVoxelCommitDirty = bShellScheduleDirty = bShellCommitDirty = bVoxelFullScan = true;
	PendingLeaves.Reset();
	bVoxelJobLimitHit = bShellJobLimitHit = false;
	Mode = ETerrainMode::Voxel;
	bVoxelActive = true;
	bShellActive = false;
	TSharedPtr<FAVTerrainMesh> Drop;
	while (Results.IsValid() && Results->Dequeue(Drop))
	{
	}
}

void UAVVoxelWorldSubsystem::Restream()
{
	bRestreamRequested = true;
}

// --- Foci and mode ----------------------------------------------------------------------------------

void UAVVoxelWorldSubsystem::GatherFoci(std::vector<AV::Voxel::StreamingFocus>& Out, double& OutViewScale)
{
	Out.clear();
	OutViewScale = 640.0;
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	if (!Frames || !Registry)
	{
		return;
	}
	TArray<IAVStreamingFocus*> Registered;
	Registry->GetAll<IAVStreamingFocus>(Registered);
	for (const IAVStreamingFocus* F : Registered)
	{
		const FAVStreamingFocusInfo S = F->GetStreamingFocus();
		AV::Voxel::StreamingFocus V;
		V.Position = Frames->EngineToFrameLocal(S.EnginePosition);
		V.Velocity = AV::ToMetres(S.Velocity); // rebasing is a translation: engine axes == frame axes
		V.LookAhead = S.LookAheadSeconds;
		V.Priority = S.Priority;
		Out.push_back(V);
	}

	const APlayerController* PC = GetWorld()->GetFirstPlayerController();
	const APlayerCameraManager* Camera = PC ? PC->PlayerCameraManager.Get() : nullptr;
	if (!Camera)
	{
		return;
	}
	FVector2D ViewportSize(1920.0, 1080.0);
	if (GEngine && GEngine->GameViewport)
	{
		GEngine->GameViewport->GetViewportSize(ViewportSize);
	}
	ViewportSize.X = FMath::Max(ViewportSize.X, 64.0);
	ViewportSize.Y = FMath::Max(ViewportSize.Y, 64.0);
	// Pixels per radian: width / (2 tan(hfov / 2)).
	const double HalfFov = FMath::DegreesToRadians(FMath::Clamp(double(Camera->GetFOVAngle()), 5.0, 170.0)) * 0.5;
	const double TanH = FMath::Tan(HalfFov);
	OutViewScale = ViewportSize.X / (2.0 * TanH);
	const FVector CamPos = Camera->GetCameraLocation();
	if (Out.empty())
	{
		// No registered focus (e.g. a default pawn): stream around the camera.
		const double Now = GetWorld()->GetTimeSeconds();
		AV::Voxel::StreamingFocus V;
		V.Position = Frames->EngineToFrameLocal(CamPos);
		if (LastCameraTime >= 0.0 && Now > LastCameraTime)
		{
			V.Velocity = AV::ToMetres((CamPos - LastCameraEngine) / (Now - LastCameraTime));
		}
		V.LookAhead = 1.0;
		LastCameraEngine = CamPos;
		LastCameraTime = Now;
		Out.push_back(V);
	}

	// Frustum priority: foci at the camera get its view cone (half the frustum diagonal plus a margin).
	const double Offscreen = FMath::Clamp(double(CVarOffscreenDetail.GetValueOnGameThread()), 0.05, 1.0);
	if (Offscreen < 1.0)
	{
		const double TanV = TanH * ViewportSize.Y / ViewportSize.X;
		const double HalfDiag = FMath::Atan(FMath::Sqrt(TanH * TanH + TanV * TanV));
		const double Half = FMath::Min(HalfDiag + FMath::DegreesToRadians(double(CVarViewConeMargin.GetValueOnGameThread())), UE_DOUBLE_PI * 0.95);
		const FVector Dir = Camera->GetCameraRotation().Vector(); // engine axes == frame-local axes
		const AV::DVec3 CamLocal = Frames->EngineToFrameLocal(CamPos);
		for (AV::Voxel::StreamingFocus& V : Out)
		{
			if ((V.Position - CamLocal).Length() < 200.0)
			{
				V.ViewDir = {Dir.X, Dir.Y, Dir.Z};
				V.ViewHalfAngle = Half;
				V.OffscreenScale = Offscreen;
				V.Position = CamLocal; // the cone's apex is the eye
			}
		}
	}
}

int32 UAVVoxelWorldSubsystem::CurrentNewChunkBudget() const
{
	const int32 Base = FMath::Max(1, CVarMaxNewChunks.GetValueOnGameThread());
	if (FocusSpeed >= CVarBurstMaxSpeed.GetValueOnGameThread() || CVarMaxNewChunksBurst.GetValueOnGameThread() <= Base)
	{
		return Base;
	}
	return FMath::Clamp(NewChunkBudget, FMath::Max(1, Base / 3), CVarMaxNewChunksBurst.GetValueOnGameThread());
}

void UAVVoxelWorldSubsystem::StartSettleEpoch(double Now, const TCHAR* Why)
{
	SettleEpochStart = Now;
	SettleEpochReason = Why;
	SettleEpochCommits = CommitsDone;
	bSettleLogged = false;
	bSettled = false;
	NewChunkBudget = FMath::Max(1, CVarMaxNewChunks.GetValueOnGameThread());
	PeakNewChunkBudget = NewChunkBudget;
}

void UAVVoxelWorldSubsystem::TrackFocusJumps(float DeltaTime, double Now)
{
	if (Foci.empty())
	{
		bHasLastFocus = false;
		FocusSpeed = 0.0;
		return;
	}
	const AV::Voxel::StreamingFocus& F = Foci[0];
	const double PrevSpeed = FocusSpeed;
	FocusSpeed = F.Velocity.Length();
	if (SettleEpochStart < 0.0)
	{
		StartSettleEpoch(Now, TEXT("arrival"));
	}
	if (bHasLastFocus)
	{
		const double Moved = (F.Position - LastFocusPosition).Length();
		// A focus that derives its velocity from its own displacement reports the teleport itself
		// as speed in that frame (round 3 missed the 322 m beach move): judge by the slower of
		// this frame's and last frame's speed.
		const double Explained = FMath::Min(FocusSpeed, PrevSpeed) * FMath::Max(double(DeltaTime), 0.0) * 2.0;
		if (Moved - Explained > CVarJumpMetres.GetValueOnGameThread())
		{
			UE_LOG(LogAetherVoxel, Log, TEXT("AVVoxel: focus jumped %.0f m in one frame (teleport): new-chunk budget back to %d, settle timer restarted"),
				Moved, CVarMaxNewChunks.GetValueOnGameThread());
			StartSettleEpoch(Now, TEXT("teleport"));
			bSelectSoon = true;
			bForceSelect = true;
		}
	}
	LastFocusPosition = F.Position;
	bHasLastFocus = true;
}

void UAVVoxelWorldSubsystem::UpdateSettled(double Now)
{
	// "Idle" used to mean only that the upload layer had nothing to do. Between two
	// budget-limited commits that was true for a moment every time, while the far field still
	// had ~1,000 chunks to go. Settled = the last selection asked for nothing it couldn't
	// afford, its leaves are all meshed, and that leaf set is what is on screen.
	const bool bNow = bVoxelActive && Mode == ETerrainMode::Voxel && TargetTree && !Target.IsEmpty() && VoxelLayer->IsIdle() && PendingMeshes == 0 &&
		!bAdoptedLimited && bTargetShown;
	if (bSettled && !bNow && bSettleLogged)
	{
		// Settled, then the view moved enough to need new chunks: time the catch-up too (only
		// slow ones are logged, so walking doesn't fill the log).
		StartSettleEpoch(Now, TEXT("movement"));
	}
	bSettled = bNow;
	const bool bQuiet = SettleEpochReason == TEXT("movement") && Now - SettleEpochStart < 3.0;
	if (bNow && !bSettleLogged && SettleEpochStart >= 0.0)
	{
		bSettleLogged = true;
		if (bQuiet)
		{
			return;
		}
		UE_LOG(LogAetherVoxel, Log, TEXT("AVVoxel: settled %.1f s after %s (%d commits, %d chunks, peak budget %d, shore clamp %lld verts so far) LODs:%s"),
			Now - SettleEpochStart, *SettleEpochReason, CommitsDone - SettleEpochCommits, VoxelLayer->NumChunks(), PeakNewChunkBudget,
			Context->ShoreMoved.load(), *CommittedLodHistogram);
	}
}

void UAVVoxelWorldSubsystem::UpdateMode()
{
	FocusAltitude = 1e30;
	for (const AV::Voxel::StreamingFocus& F : Foci)
	{
		FocusAltitude = FMath::Min(FocusAltitude, F.Position.Length() - Context->Lattice.MeanRadius);
	}
	const bool bShellEnabled = CVarShell.GetValueOnGameThread() && !Foci.empty();
	const double H = ShellAltitude();

	if (!bShellEnabled)
	{
		if (Mode == ETerrainMode::Shell)
		{
			Mode = ETerrainMode::Voxel; // voxels restream; the shell hides at their first swap
		}
		VoxelDropAt = 0;
		bVoxelActive = true;
		bShellActive = false;
		if (ShellLayer->HasDisplayed() && VoxelLayer->HasDisplayed())
		{
			ShellLayer->ReleaseAll();
			ShellLayer->SetVisible(false);
		}
		return;
	}

	if (Mode == ETerrainMode::Voxel && FocusAltitude > H * 1.15 && ShellLayer->HasDisplayed() && ShellLayer->IsIdle())
	{
		// Up: the shell is ready, show it and drop the voxel terrain.
		Mode = ETerrainMode::Shell;
		++ModeSwitches;
		ShellLayer->SetVisible(true);
		VoxelDropAt = GFrameCounter + UAVTerrainMeshComponent::GetOverlapFrames(); // like every swap, see there
	}
	if (VoxelDropAt != 0 && GFrameCounter >= VoxelDropAt)
	{
		VoxelDropAt = 0;
		DropVoxelDisplay();
	}

	bVoxelActive = Mode == ETerrainMode::Voxel || FocusAltitude < H;
	bShellActive = Mode == ETerrainMode::Shell || FocusAltitude > H * 0.6;
	if (!bShellActive && ShellLayer->HasDisplayed() && FocusAltitude < H * 0.4)
	{
		ShellLayer->ReleaseAll(); // far below: give the GPU memory back
	}
}

void UAVVoxelWorldSubsystem::ClearTarget()
{
	// The leaves hold references to their meshes: let a worker drop them.
	if (!Target.IsEmpty())
	{
		UE::Tasks::Launch(UE_SOURCE_LOCATION, [Old = MoveTemp(Target)]() mutable { Old.Empty(); }, UE::Tasks::ETaskPriority::BackgroundNormal);
	}
	Target.Reset();
	ScanNext = INDEX_NONE;
	CommitItems.Reset();
	CommitNext = 0;
	++LeavesRevision;
	++TargetEpoch;
}

void UAVVoxelWorldSubsystem::DropVoxelDisplay()
{
	TArray<uint64> Removed;
	VoxelLayer->ReleaseAll(&Removed);
	PublishChunkEvent({}, Removed, true);
	Committed = MakeShared<AV::Voxel::VoxelOctree>(&Context->Lattice);
	ClearTarget();
	TargetTree.Reset();
	CommittingTree.Reset();
	PendingMeshes = 0;
	PendingLeaves.Reset();
	bSelectSoon = true;
	bVoxelScheduleDirty = bVoxelCommitDirty = bVoxelFullScan = true;
}

// --- Voxel selection --------------------------------------------------------------------------------

void UAVVoxelWorldSubsystem::MaybeStartSelection(double Now)
{
	if (bSelectionInFlight || CVarFreeze.GetValueOnGameThread() || Foci.empty())
	{
		return;
	}
	if (!bSelectSoon && Now - LastSelectionTime < CVarSelectInterval.GetValueOnGameThread())
	{
		return;
	}
	// One target at a time: while the adopted target is still meshing, a new selection would
	// replace it before it is shown. Every replacement re-rings its neighbours and moves the goal
	// again; while settling, 13k leaves stayed pending and nothing swapped for 59 s (Kanpeki,
	// PR 29 round 3). Select again once the target is committing (against the committing tree)
	// or shown, after a teleport, or when the player has left a target behind that takes longer than
	// AV.Voxel.RetargetSeconds. The one after that asks for less (AVStreamBudget.h).
	const bool bUnfinished = !Target.IsEmpty() && !bTargetShown && !CommittingTree.IsValid();
	if (bUnfinished && !bForceSelect)
	{
		const double Age = Now - StepAdoptTime, Retarget = CVarRetargetSeconds.GetValueOnGameThread();
		if (!AV::Voxel::StreamBudget::MayReplace(Age, (Foci[0].Position - StepFocus).Length(), Retarget))
		{
			return;
		}
		NewChunkBudget = AV::Voxel::StreamBudget::AfterUnfinished(CurrentNewChunkBudget(), StepMeshes, Age, Retarget, FMath::Max(1, CVarMaxNewChunks.GetValueOnGameThread()));
		++TargetsReplaced;
	}
	bReplacesUnfinished = bUnfinished && !bForceSelect;
	bForceSelect = false;
	LastSelectionTime = Now;
	bSelectSoon = false;

	// GPU budget governor: coarsen when the visible meshes exceed the budget.
	const int64 GpuBudget = int64(CVarGpuBudgetMB.GetValueOnGameThread()) << 20;
	const int64 GpuBytes = VoxelLayer->VisibleGpuBytes();
	if (GpuBytes > GpuBudget)
	{
		PixelErrorScale = FMath::Min(PixelErrorScale * 1.1f, 8.0f);
	}
	else if (GpuBytes < GpuBudget * 8 / 10)
	{
		PixelErrorScale = FMath::Max(PixelErrorScale / 1.05f, 1.0f);
	}

	AV::Voxel::SelectionSettings Settings;
	Settings.ShellMin = Context->ShellMin;
	Settings.ShellMax = Context->ShellMax;
	double EMin, EMax;
	if (EditsFor(ActiveBody).GetRadialBounds(EMin, EMax))
	{
		Settings.ShellMin = FMath::Min(Settings.ShellMin, EMin);
		Settings.ShellMax = FMath::Max(Settings.ShellMax, EMax);
	}
	Settings.PixelError = CVarPixelError.GetValueOnGameThread() * PixelErrorScale;
	Settings.Hysteresis = CVarHysteresis.GetValueOnGameThread();
	Settings.ViewScale = ViewScale;
	Settings.MaxNewNodes = CurrentNewChunkBudget();
	// Merges that found the budget spent last time get up to an eighth of it. Without that a player who kept walking kept
	// all the fine terrain behind them: 128,000 chunks and still 200 more per commit after 10 minutes (Kanpeki).
	Settings.MergeReserve = FMath::Min(WaitingMerges, Settings.MaxNewNodes / 8);
	Settings.SeaRadius = Context->SeaRadius;
	Settings.ShorePriority = FMath::Max(1.0f, CVarShorePriority.GetValueOnGameThread());

	// What the worker needs: the committed tree (immutable, shared: no copy) and the keys of the
	// meshed chunks (a flat copy; the worker sorts it, which keeps the hashing off this thread).
	// During a commit, select against the tree being committed (its meshes are all in the
	// cache): the result is valid the moment it swaps in, so the next step can start then instead
	// of after another selection (Kanpeki: 0.5-1 s per commit was spent re-selecting).
	const bool bAgainstCommitting = CommittingTree.IsValid();
	TSharedPtr<const AV::Voxel::VoxelOctree> Previous = bAgainstCommitting ? CommittingTree : Committed;
	std::vector<uint64_t> Available;
	Available.reserve(size_t(MeshCache.Num()));
	for (const auto& It : MeshCache)
	{
		Available.push_back(It.Key);
	}
	TSharedPtr<FAVVoxelBodyContext> Ctx = Context;
	bSelectionInFlight = true;
	SelectionCommitStamp = bAgainstCommitting ? CommitsDone + 1 : CommitsDone;
	SelectionStartTime = Now;
	SelectionFuture = Async(EAsyncExecution::ThreadPool, [Ctx, Previous, Available = MoveTemp(Available), F = Foci, Settings]() mutable -> TSharedPtr<FAVVoxelSelectionResult>
	{
		SCOPE_CYCLE_COUNTER(STAT_AV_VoxelSelect);
		const double T0 = FPlatformTime::Seconds();
		std::sort(Available.begin(), Available.end());
		TSharedPtr<FAVVoxelSelectionResult> R = MakeShared<FAVVoxelSelectionResult>();
		R->Context = Ctx;
		R->Tree = MakeShared<AV::Voxel::VoxelOctree>(&Ctx->Lattice);
		R->Stats = R->Tree->Select(*Previous, F, Settings,
			[&Available](const AV::Voxel::ChunkKey& K) { return std::binary_search(Available.begin(), Available.end(), K.Pack()); });
		std::vector<std::pair<double, uint64_t>> Order;
		Order.reserve(R->Tree->NumLeaves());
		for (uint64_t P : R->Tree->LeafSet())
		{
			Order.emplace_back(-R->Tree->Error(AV::Voxel::ChunkKey::Unpack(P), F, Settings.ViewScale), P);
		}
		std::sort(Order.begin(), Order.end());
		R->Leaves.reserve(Order.size());
		for (const auto& O : Order)
		{
			R->Leaves.emplace_back(O.second, R->Tree->BuildRing(AV::Voxel::ChunkKey::Unpack(O.second)));
		}
		int32 PerLod[64] = {};
		for (const auto& L : R->Leaves)
		{
			++PerLod[FMath::Clamp(int32(AV::Voxel::ChunkKey::Unpack(L.first).Lod), 0, 63)];
		}
		for (int32 L = 0; L < 64; ++L)
		{
			if (PerLod[L] > 0)
			{
				R->LodHistogram += FString::Printf(TEXT(" %d:%d"), L, PerLod[L]);
			}
		}
		R->Ms = (FPlatformTime::Seconds() - T0) * 1000.0;
		return R;
	});
}

void UAVVoxelWorldSubsystem::AdoptSelection()
{
	if (!bSelectionInFlight || !SelectionFuture.IsReady())
	{
		return;
	}
	bSelectionInFlight = false;
	TSharedPtr<FAVVoxelSelectionResult> R = SelectionFuture.Get();
	if (!R.IsValid() || R->Context != Context)
	{
		return; // body changed while it ran
	}
	if (SelectionCommitStamp != CommitsDone)
	{
		// Started before the last swap: its hysteresis and "already meshed" set predate the
		// leaves that just went on screen, so it would only ask for them again (one wasted
		// commit round per step while settling). Run a fresh one now.
		bSelectSoon = true;
		return;
	}
	TargetTree = MoveTemp(R->Tree);
	const int32 LastMeshes = StepMeshes; // of the target before this one, in LastSeconds
	const double LastSeconds = FMath::Max(0.0, (StepMeshedTime >= 0.0 ? StepMeshedTime : FPlatformTime::Seconds()) - StepAdoptTime);
	StepFocus = Foci.empty() ? LastFocusPosition : Foci[0].Position;
	StepMeshes = 0;
	bVoxelScheduleDirty = bVoxelCommitDirty = bVoxelFullScan = true;
	bTargetShown = false;
	StepAdoptTime = FPlatformTime::Seconds();
	StepSelectMs = (StepAdoptTime - SelectionStartTime) * 1000.0;
	StepSelectWorkerMs = R->Ms;
	StepMeshedTime = -1.0;
	bAdoptedLimited = R->Stats.bBudgetLimited;
	LastSelectionNewNodes = R->Stats.NewNodes;
	WaitingMerges = R->Stats.WaitingMerges;
	// Settling burst: a selection that ran out of budget on top of a complete display means
	// the far field is still converging: double the budget per commit, up to the burst cap. Not
	// after a target that was too much to finish, and at most what this PC can mesh in time while
	// the player moves (AVStreamBudget.h).
	const int32 Base = FMath::Max(1, CVarMaxNewChunks.GetValueOnGameThread());
	const int32 Burst = CVarMaxNewChunksBurst.GetValueOnGameThread();
	if (bReplacesUnfinished)
	{
		// keeps the budget it was given
	}
	else if (bAdoptedLimited && VoxelLayer->HasDisplayed() && Burst > Base && FocusSpeed < CVarBurstMaxSpeed.GetValueOnGameThread())
	{
		NewChunkBudget = AV::Voxel::StreamBudget::AfterFinished(CurrentNewChunkBudget(), LastMeshes, LastSeconds, FocusSpeed,
			CVarRetargetSeconds.GetValueOnGameThread(), Base, Burst);
		PeakNewChunkBudget = FMath::Max(PeakNewChunkBudget, NewChunkBudget);
	}
	else if (!bAdoptedLimited)
	{
		NewChunkBudget = Base;
	}
	TargetLodHistogram = MoveTemp(R->LodHistogram);
	ClearTarget();
	Target.Reserve(int32(R->Leaves.size()));
	for (const auto& L : R->Leaves)
	{
		FTargetLeaf& T = Target.AddDefaulted_GetRef();
		T.Key = L.first;
		T.Ring = L.second;
		T.RingHash = L.second.Hash();
	}
}

// --- Voxel meshing ----------------------------------------------------------------------------------

void UAVVoxelWorldSubsystem::ScheduleJobs()
{
	const int32 JobLimit = MaxJobs();
	// Walking the whole target (~2.6k leaves, a map lookup each) every frame was a steady cost
	// near the ground. Re-walk only when the target or the meshes changed, or when a job slot
	// freed up while leaves were still waiting for one.
	if (!bVoxelScheduleDirty && ScanNext == INDEX_NONE && !(bVoxelJobLimitHit && Context->InFlight.load() < JobLimit))
	{
		return;
	}
	bVoxelScheduleDirty = false;
	bVoxelJobLimitHit = false;
	const int32 PendingBefore = PendingMeshes;
	AVVoxelPrivate::FMeshJobParams Params;
	Params.bFlipWinding = CVarFlipWinding.GetValueOnGameThread();
	Params.GridCapBytes = int64(CVarSampleCacheMB.GetValueOnGameThread()) << 20;
	Params.BakeOps = FMath::Max(0, CVarBakeOps.GetValueOnGameThread());
	Params.BakeCapBytes = int64(CVarBakeCacheMB.GetValueOnGameThread()) << 20;
	Params.ShoreBandVoxels = FMath::Max(0.0f, CVarShoreBandVoxels.GetValueOnGameThread());
	Params.ShoreMinOffset = FMath::Max(0.0f, CVarShoreMinOffset.GetValueOnGameThread());
	Params.bSkipEmpty = CVarSkipEmpty.GetValueOnGameThread();
	AV::Voxel::EditStore& Edits = EditsFor(ActiveBody);
	std::vector<AV::Voxel::EditOp> Ops;

	// Returns true while the leaf still needs a mesh; launches its job if a slot is free.
	auto Visit = [&](FTargetLeaf& Leaf) -> bool
	{
		if (FCachedMesh* Cached = MeshCache.Find(Leaf.Key); Cached && Cached->RingHash == Leaf.RingHash)
		{
			Cached->TargetEpoch = TargetEpoch;
			Cached->LastUsedFrame = FrameCounter;
			if (Leaf.Version != Cached->Version)
			{
				Leaf.Version = Cached->Version;
				Leaf.Mesh = Cached->Mesh;
				++LeavesRevision;
			}
			return false;
		}
		if (const uint64* Running = JobsInFlight.Find(Leaf.Key); Running && (*Running == Leaf.RingHash || StaleJobs.Contains(Leaf.Key)))
		{
			return true;
		}
		if (Context->InFlight.load() >= JobLimit)
		{
			bVoxelJobLimitHit = true;
			return true;
		}
		Edits.Gather(AV::Voxel::ChunkKey::Unpack(Leaf.Key), Ops);
		JobsInFlight.Add(Leaf.Key, Leaf.RingHash);
		Context->InFlight.fetch_add(1);
		UE::Tasks::Launch(UE_SOURCE_LOCATION,
			[Ctx = Context, Key = Leaf.Key, Ring = Leaf.Ring, Hash = Leaf.RingHash, Ops, Params, Queue = Results]() mutable
			{
				AVVoxelPrivate::RunMeshJob(MoveTemp(Ctx), Key, Ring, Hash, MoveTemp(Ops), Params, MoveTemp(Queue));
			},
			UE::Tasks::ETaskPriority::BackgroundNormal);
		return true;
	};

	if (bVoxelFullScan)
	{
		// New target, or cache entries were dropped: walk every leaf once and remember the
		// unmeshed ones (in target order, highest error first).
		// In flight the target has 30k leaves and the walk took 14-23 ms, so it is sliced. The
		// first slice holds the leaves with the highest error: their jobs start at once.
		bVoxelFullScan = false;
		PendingLeaves.Reset();
		ScanNext = 0;
	}
	if (ScanNext != INDEX_NONE)
	{
		const int32 SliceEnd = FMath::Min(ScanNext + AVVoxelPrivate::ScanSlice, Target.Num());
		for (; ScanNext < SliceEnd; ++ScanNext)
		{
			if (Visit(Target[ScanNext]))
			{
				PendingLeaves.Add(ScanNext);
			}
		}
		if (ScanNext >= Target.Num())
		{
			ScanNext = INDEX_NONE;
			bVoxelScheduleDirty = true; // meshes that arrived during the walk
		}
	}
	else
	{
		// Finished meshes and freed job slots only touch the leaves still waiting: near the
		// ground that is tens of leaves, not the ~7k of the whole target. The list is in launch
		// order, so once a leaf finds no free slot every later one is still unlaunched and
		// unmeshed: stop there. While settling, 11k leaves could be waiting, and walking all of
		// them every frame a slot freed cost 6.9 ms of game thread (Kanpeki, PR 29 round 2).
		int32 Out = 0;
		int32 N = 0;
		for (; N < PendingLeaves.Num(); ++N)
		{
			const int32 I = PendingLeaves[N];
			if (!Target.IsValidIndex(I))
			{
				continue;
			}
			if (Visit(Target[I]))
			{
				PendingLeaves[Out++] = I;
				if (bVoxelJobLimitHit)
				{
					++N;
					break;
				}
			}
		}
		for (; N < PendingLeaves.Num(); ++N)
		{
			PendingLeaves[Out++] = PendingLeaves[N];
		}
		PendingLeaves.SetNum(Out, EAllowShrinking::No);
	}
	// Leaves the walk has not reached yet count as waiting: nothing may be committed or called settled.
	PendingMeshes = PendingLeaves.Num() + (ScanNext != INDEX_NONE ? Target.Num() - ScanNext : 0);
	if (PendingMeshes == 0 && StepMeshedTime < 0.0)
	{
		StepMeshedTime = FPlatformTime::Seconds();
	}
	if (PendingMeshes != PendingBefore)
	{
		bVoxelCommitDirty = true;
	}
}

void UAVVoxelWorldSubsystem::DrainResults(double Deadline)
{
	TSharedPtr<FAVTerrainMesh> R;
	int32 Drained = 0;
	while ((Drained < 8 || FPlatformTime::Seconds() < Deadline) && Results->Dequeue(R))
	{
		++Drained;
		if (R->Context != Context)
		{
			continue;
		}
		if (R->bShell)
		{
			bShellScheduleDirty = bShellCommitDirty = true;
			ShellJobs.Remove(R->Key);
			FCachedMesh& C = ShellCache.FindOrAdd(R->Key);
			ShellCacheBytes -= C.Bytes;
			C.Version = NextVersion++;
			C.LastUsedFrame = FrameCounter;
			C.Bytes = R->Bytes();
			C.Mesh = R;
			ShellCacheBytes += C.Bytes;
			continue;
		}
		bVoxelScheduleDirty = bVoxelCommitDirty = true;
		if (const uint64* Running = JobsInFlight.Find(R->Key); Running && *Running == R->RingHash)
		{
			JobsInFlight.Remove(R->Key);
		}
		if (StaleJobs.Remove(R->Key) > 0)
		{
			JobsInFlight.Remove(R->Key);
			continue; // started before an edit touched this chunk: re-mesh
		}
		if (R->MissingCells > 0)
		{
			UE_LOG(LogAetherVoxel, Warning, TEXT("AVVoxel: chunk %llx dropped %d seam polygons (unbalanced neighbour ring?)"), R->Key, R->MissingCells);
		}
		++StepMeshes;
		FCachedMesh& C = MeshCache.FindOrAdd(R->Key);
		MeshCacheBytes -= C.Bytes;
		C.RingHash = R->RingHash;
		C.Version = NextVersion++;
		C.LastUsedFrame = FrameCounter;
		C.Bytes = R->Bytes();
		C.Mesh = R;
		MeshCacheBytes += C.Bytes;
	}
}

void UAVVoxelWorldSubsystem::MaybeBeginVoxelCommit()
{
	// Building the item list and diffing it against the display costs a few thousand lookups:
	// only when something it depends on changed since the last check.
	if (!bVoxelCommitDirty || !VoxelLayer->IsIdle() || CVarFreeze.GetValueOnGameThread())
	{
		return; // (frozen: the display stays exactly as it is, no pending target swaps in)
	}
	if (Target.IsEmpty() || PendingMeshes > 0 || !TargetTree)
	{
		bVoxelCommitDirty = false;
		return;
	}
	if (CommitNext == 0 || CommitRevision != LeavesRevision)
	{
		CommitItems.Reset(Target.Num());
		CommitNext = 0;
		CommitRevision = LeavesRevision;
		bCommitDiffers = Target.Num() != VoxelLayer->NumChunks();
	}
	const int32 SliceEnd = FMath::Min(CommitNext + AVVoxelPrivate::CommitSlice, Target.Num());
	for (; CommitNext < SliceEnd; ++CommitNext)
	{
		const FTargetLeaf& Leaf = Target[CommitNext];
		CommitItems.Add(FAVTerrainCommitItem{Leaf.Key, Leaf.Version, Leaf.Mesh});
		bCommitDiffers = bCommitDiffers || !VoxelLayer->Shows(Leaf.Key, Leaf.Version);
	}
	if (CommitNext < Target.Num())
	{
		return; // still dirty: the next slice comes next frame
	}
	CommitNext = 0;
	bVoxelCommitDirty = false;
	if (!bCommitDiffers)
	{
		CommitItems.Reset();
		bTargetShown = true;
		return;
	}
	CommittingTree = TargetTree;
	CommittingLodHistogram = TargetLodHistogram;
	StepCommitTime = FPlatformTime::Seconds();
	StageHitchMaxMs = 0.0;
	VoxelLayer->BeginCommit(MoveTemp(CommitItems));
	CommitItems.Reset();
	if (bSelectionInFlight && SelectionCommitStamp == CommitsDone)
	{
		// Started against the old display: it would be dropped after the swap anyway. Let it
		// finish unseen and start one against the committing tree now.
		SelectionFuture = {};
		bSelectionInFlight = false;
		bSelectSoon = true;
	}
}

// --- Heightfield shell ------------------------------------------------------------------------------

void UAVVoxelWorldSubsystem::MaybeStartShellSelection(double Now)
{
	if (bShellSelectionInFlight || CVarFreeze.GetValueOnGameThread() || Foci.empty())
	{
		return;
	}
	if (Now - LastShellSelectionTime < CVarSelectInterval.GetValueOnGameThread() * 2.0)
	{
		return;
	}
	LastShellSelectionTime = Now;
	AV::Voxel::ShellSelectSettings S;
	S.PixelError = CVarPixelError.GetValueOnGameThread() * PixelErrorScale;
	S.Hysteresis = CVarHysteresis.GetValueOnGameThread();
	S.ViewScale = ViewScale;
	S.MinLod = FMath::Clamp(CVarShellMinLod.GetValueOnGameThread(), 0, Context->Lattice.RootLod);
	S.MaxPatches = FMath::Max(CVarShellMaxPatches.GetValueOnGameThread(), 6 * Context->Lattice.RootsPerFace * Context->Lattice.RootsPerFace);
	S.ShellMin = Context->ShellMin;
	S.ShellMax = Context->ShellMax;
	TSharedPtr<FAVVoxelBodyContext> Ctx = Context;
	bShellSelectionInFlight = true;
	ShellSelectionFuture = Async(EAsyncExecution::ThreadPool, [Ctx, Prev = ShellInterior, F = Foci, S]() -> TSharedPtr<FAVShellSelectionResult>
	{
		const double T0 = FPlatformTime::Seconds();
		TSharedPtr<FAVShellSelectionResult> R = MakeShared<FAVShellSelectionResult>();
		R->Context = Ctx;
		AV::Voxel::ShellQuadtree(&Ctx->Lattice).Select(Prev, F, S, R->Leaves, R->Interior);
		R->Ms = (FPlatformTime::Seconds() - T0) * 1000.0;
		return R;
	});
}

void UAVVoxelWorldSubsystem::AdoptShellSelection()
{
	if (!bShellSelectionInFlight || !ShellSelectionFuture.IsReady())
	{
		return;
	}
	bShellSelectionInFlight = false;
	TSharedPtr<FAVShellSelectionResult> R = ShellSelectionFuture.Get();
	if (!R.IsValid() || R->Context != Context)
	{
		return;
	}
	bShellScheduleDirty = bShellCommitDirty = true;
	ShellTarget.Reset(int32(R->Leaves.size()));
	for (const uint64_t K : R->Leaves)
	{
		ShellTarget.Add(K);
	}
	ShellInterior = MoveTemp(R->Interior);
}

void UAVVoxelWorldSubsystem::ScheduleShellJobs()
{
	const int32 JobLimit = MaxJobs();
	AV::Voxel::ShellSettings S;
	S.ShellMin = Context->ShellMin;
	S.ShellMax = Context->ShellMax;
	S.RadialSteps = FMath::Clamp(CVarShellRadialSteps.GetValueOnGameThread(), 4, 256);
	const bool bFlip = CVarFlipWinding.GetValueOnGameThread();
	if (!bShellScheduleDirty && !(bShellJobLimitHit && Context->InFlight.load() < JobLimit))
	{
		return;
	}
	bShellScheduleDirty = false;
	bShellJobLimitHit = false;
	const int32 PendingBefore = ShellPending;
	ShellPending = 0;
	for (const uint64 Key : ShellTarget)
	{
		if (FCachedMesh* C = ShellCache.Find(Key))
		{
			C->LastUsedFrame = FrameCounter;
			continue;
		}
		++ShellPending;
		if (ShellJobs.Contains(Key))
		{
			continue;
		}
		if (Context->InFlight.load() >= JobLimit)
		{
			bShellJobLimitHit = true;
			continue;
		}
		ShellJobs.Add(Key);
		Context->InFlight.fetch_add(1);
		UE::Tasks::Launch(UE_SOURCE_LOCATION,
			[Ctx = Context, Key, S, bFlip, Queue = Results]() mutable { AVVoxelPrivate::RunShellJob(MoveTemp(Ctx), Key, S, bFlip, MoveTemp(Queue)); },
			UE::Tasks::ETaskPriority::BackgroundLow);
	}
	if (ShellPending != PendingBefore)
	{
		bShellCommitDirty = true;
	}
}

void UAVVoxelWorldSubsystem::MaybeBeginShellCommit()
{
	if (!bShellCommitDirty || !ShellLayer->IsIdle())
	{
		return;
	}
	bShellCommitDirty = false;
	if (ShellTarget.IsEmpty() || ShellPending > 0)
	{
		return;
	}
	TArray<FAVTerrainCommitItem> Items;
	Items.Reserve(ShellTarget.Num());
	for (const uint64 Key : ShellTarget)
	{
		const FCachedMesh& C = ShellCache[Key];
		Items.Add(FAVTerrainCommitItem{Key, C.Version, C.Mesh});
	}
	if (ShellLayer->NeedsCommit(Items))
	{
		ShellLayer->BeginCommit(MoveTemp(Items));
	}
}

// --- Display ----------------------------------------------------------------------------------------

void UAVVoxelWorldSubsystem::TickLayers(double Deadline)
{
	AV_SCOPE_CYCLE(STAT_AV_VoxelUpload, VoxelUpload);
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	auto ToEngine = [Frames](const AV::DVec3& P) { return Frames ? Frames->FrameLocalToEngine(P) : AV::ToUU(P); };

	const int64 UploadBytes = int64(FMath::Max(0.25f, CVarUploadMBPerFrame.GetValueOnGameThread()) * 1048576.0f);
	VoxelLayer->SetUploadBytesPerFrame(UploadBytes);
	ShellLayer->SetUploadBytesPerFrame(UploadBytes);
	const int32 MergeTasks = CVarMergeTasks.GetValueOnGameThread();
	const double CollisionSwapSeconds = FMath::Max(0.0f, CVarCollisionSwapMs.GetValueOnGameThread()) * 0.001;
	VoxelLayer->SetPacing(MergeTasks, CollisionSwapSeconds);
	ShellLayer->SetPacing(MergeTasks, CollisionSwapSeconds);

	const double TraceRange = FMath::Max(0.0f, CVarRayTracingRange.GetValueOnGameThread());
	TArray<AV::DVec3> TraceAround;
	for (const AV::Voxel::StreamingFocus& F : Foci)
	{
		TraceAround.Add(F.Position);
	}
	ShellLayer->SetRayTracingRange(TraceAround, TraceRange);
	VoxelLayer->SetRayTracingRange(MoveTemp(TraceAround), TraceRange);

	FAVTerrainChunkDiff Diff;
	const double ShowStart = FPlatformTime::Seconds();
	if (VoxelDropAt == 0 && VoxelLayer->Tick(Deadline, ToEngine, Diff))
	{
		SwapShowMs = (FPlatformTime::Seconds() - ShowStart) * 1000.0;
		if (CommittingTree)
		{
			// Selections are adopted only while the layer is idle, so the tree that just swapped
			// in is still the target.
			bTargetShown = CommittingTree == TargetTree;
			// The old tree (tens of thousands of hash nodes) dies on a worker.
			UE::Tasks::Launch(UE_SOURCE_LOCATION, [Old = MoveTemp(Committed)]() mutable { Old.Reset(); }, UE::Tasks::ETaskPriority::BackgroundNormal);
			Committed = MoveTemp(CommittingTree);
			CommittingTree.Reset();
			CommittedLodHistogram = MoveTemp(CommittingLodHistogram);
		}
		bSelectSoon = true;
		if (LeavesRevision != CommitRevision)
		{
			bVoxelCommitDirty = true; // the target moved on while this commit ran
		}
		++CommitsDone;
		if (!bSettleLogged && CVarLogCommits.GetValueOnGameThread() &&
			(SettleEpochReason != TEXT("movement") || FPlatformTime::Seconds() - SettleEpochStart > 3.0))
		{
			// Where a settling step's time goes (Kanpeki: 28 commits took 73.6 s at spawn).
			const double SwapTime = FPlatformTime::Seconds();
			const double Meshed = StepMeshedTime >= 0.0 ? StepMeshedTime : StepCommitTime;
			UE_LOG(LogAetherVoxel, Log,
				TEXT("AVVoxel: commit %d: %d chunks (+%d -%d), budget %d, asked %d%s | select %.0f ms (worker %.0f) | meshing %.0f ms (%d jobs max) | layer %.0f ms (%d merged / %d kept clusters, %d collision timeouts)"),
				CommitsDone, VoxelLayer->NumChunks(), Diff.Added.Num(), Diff.Removed.Num(), CurrentNewChunkBudget(), LastSelectionNewNodes,
				bAdoptedLimited ? TEXT(" limited") : TEXT(""), StepSelectMs, StepSelectWorkerMs, (Meshed - StepAdoptTime) * 1000.0, MaxJobs(),
				(SwapTime - StepCommitTime) * 1000.0, VoxelLayer->LastMergedClusters(), VoxelLayer->LastKeptClusters(), VoxelLayer->CollisionTimeouts());
			SwapHitchFrames = 4;
			SwapHitchMaxMs = SwapHitchGameMs = SwapHitchRenderMs = SwapHitchGpuMs = 0.0;
			SwapHitchCommit = CommitsDone;
			SwapStageMs = StageHitchMaxMs;
			SwapHitchAdded = Diff.Added.Num();
			SwapHitchRemoved = Diff.Removed.Num();
		}
		const double PublishStart = FPlatformTime::Seconds();
		PublishChunkEvent(Diff.Added, Diff.Removed, false);
		SwapPublishMs = (FPlatformTime::Seconds() - PublishStart) * 1000.0;
		if (Mode == ETerrainMode::Shell)
		{
			// Down: the voxel terrain is complete, hide the shell in the same frame.
			Mode = ETerrainMode::Voxel;
			++ModeSwitches;
			ShellLayer->SetVisible(false);
		}
	}
	if (ShellLayer->Tick(Deadline, ToEngine, Diff))
	{
		// Shell patches are not terrain chunks for other systems (no vegetation up there).
		bShellCommitDirty = true;
	}
}

void UAVVoxelWorldSubsystem::TickNearGround()
{
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const APlayerController* PC = GetWorld()->GetFirstPlayerController();
	const APlayerCameraManager* Camera = PC ? PC->PlayerCameraManager.Get() : nullptr;
	const bool bWanted = Frames && Camera && Mode == ETerrainMode::Voxel && !CVarFreeze.GetValueOnGameThread();
	const AV::DVec3 Eye = bWanted ? Frames->EngineToFrameLocal(Camera->GetCameraLocation()) : AV::DVec3{};
	constexpr double EyeHeight = 1.6; // m: the fine ground is centred on the ground, not on the eye
	NearGround->Tick(*VoxelLayer, BodyActor, Eye - Eye.Normalized() * EyeHeight, Foci.empty() ? AV::DVec3{} : Foci[0].Velocity, bWanted,
		[Frames](const AV::DVec3& P) { return Frames ? Frames->FrameLocalToEngine(P) : AV::ToUU(P); });
}

void UAVVoxelWorldSubsystem::EvictCaches()
{
	auto Evict = [this](TMap<uint64, FCachedMesh>& Cache, int64& Bytes, int64 Cap, uint64 KeepEpoch, TFunctionRef<void()> TouchTarget) -> bool
	{
		if (Bytes <= Cap)
		{
			return false;
		}
		// Scheduling no longer walks the target every frame, so mark it as used here.
		TouchTarget();
		TArray<TPair<uint64, uint64>> ByAge;
		ByAge.Reserve(Cache.Num());
		for (const auto& It : Cache)
		{
			if (It.Value.LastUsedFrame != FrameCounter && (KeepEpoch == 0 || It.Value.TargetEpoch != KeepEpoch))
			{
				ByAge.Emplace(It.Value.LastUsedFrame, It.Key);
			}
		}
		ByAge.Sort([](const TPair<uint64, uint64>& A, const TPair<uint64, uint64>& B) { return A.Key < B.Key; });
		TArray<TSharedPtr<const FAVTerrainMesh>> Garbage; // freed on a worker: thousands of meshes took 28 ms here
		for (const TPair<uint64, uint64>& E : ByAge)
		{
			if (Bytes <= Cap * 8 / 10) // well under the cap, so this sort is rare
			{
				break;
			}
			FCachedMesh Old;
			if (Cache.RemoveAndCopyValue(E.Value, Old))
			{
				Bytes -= Old.Bytes;
				Garbage.Add(MoveTemp(Old.Mesh));
			}
		}
		UE::Tasks::Launch(UE_SOURCE_LOCATION, [Garbage = MoveTemp(Garbage)]() mutable { Garbage.Empty(); }, UE::Tasks::ETaskPriority::BackgroundNormal);
		return true;
	};
	// Displayed meshes stay alive through the batches that share them; evicting the cache entry
	// only means a re-mesh if the chunk is needed again after it leaves the target.
	// The schedule walk marks what the target uses, so wait until it has seen every leaf. Those
	// meshes stay, and nothing has to be rescheduled.
	if (!bVoxelFullScan && ScanNext == INDEX_NONE)
	{
		Evict(MeshCache, MeshCacheBytes, int64(CVarMeshCacheMB.GetValueOnGameThread()) << 20, TargetEpoch, []() {});
	}
	if (Evict(ShellCache, ShellCacheBytes, int64(CVarShellCacheMB.GetValueOnGameThread()) << 20, 0, [this]()
		{
			for (const uint64 Key : ShellTarget)
			{
				if (FCachedMesh* C = ShellCache.Find(Key))
				{
					C->LastUsedFrame = FrameCounter;
				}
			}
		}))
	{
		bShellScheduleDirty = bShellCommitDirty = true;
	}
}

UMaterialInterface* UAVVoxelWorldSubsystem::GetTerrainMaterial()
{
	if (!TerrainMaterial)
	{
		const FString Path = CVarMaterial.GetValueOnGameThread();
		TerrainMaterial = LoadObject<UMaterialInterface>(nullptr, *Path, nullptr, LOAD_NoWarn | LOAD_Quiet);
		if (!TerrainMaterial)
		{
			UE_LOG(LogAetherVoxel, Warning, TEXT("AV.Voxel.Material '%s' not found (run Tools/Editor/av_setup_environment.py); using WorldGridMaterial."), *Path);
			TerrainMaterial = LoadObject<UMaterialInterface>(nullptr, TEXT("/Engine/EngineMaterials/WorldGridMaterial.WorldGridMaterial"));
		}
	}
	return TerrainMaterial;
}

// --- Edits ---------------------------------------------------------------------------------------

AV::Voxel::EditStore& UAVVoxelWorldSubsystem::EditsFor(FName Body)
{
	TSharedPtr<AV::Voxel::EditStore>& Store = EditStores.FindOrAdd(Body);
	if (!Store.IsValid())
	{
		Store = MakeShared<AV::Voxel::EditStore>(Context.IsValid() && Context->Body == Body ? &Context->Lattice : nullptr);
		TArray<uint8> Bytes;
		if (FFileHelper::LoadFileToArray(Bytes, *DeltaPath(Body), FILEREAD_Silent))
		{
			const std::vector<uint8_t> In(Bytes.GetData(), Bytes.GetData() + Bytes.Num());
			if (!Store->Deserialize(In))
			{
				UE_LOG(LogAetherVoxel, Warning, TEXT("AVVoxel: ignoring unreadable delta file %s"), *DeltaPath(Body));
			}
		}
	}
	return *Store;
}

FString UAVVoxelWorldSubsystem::DeltaPath(FName Body) const
{
	return FPaths::Combine(FPaths::ProjectSavedDir(), TEXT("AetherVoxel"), TEXT("Deltas"), Body.ToString() + TEXT(".avdelta"));
}

bool UAVVoxelWorldSubsystem::ApplyEditOp(const AV::Voxel::EditOp& Op)
{
	if (!Context.IsValid())
	{
		return false;
	}
	AV::Voxel::EditStore& Store = EditsFor(ActiveBody);
	const AV::Voxel::EditOp& Stored = Store.Add(Op);
	if (Stored.Seq != Store.Ops().back().Seq)
	{
		Context->ClearBakes(); // inserted before newer ops (replication): bakes no longer prefix the log
	}
	InvalidateRegion(Stored.Centre, Stored.RegionRadius(Context->Lattice.Unit));
	bSelectSoon = true;
	return true;
}

static AV::Voxel::EditMode ToEditMode(EAVVoxelEditMode Mode)
{
	switch (Mode)
	{
	case EAVVoxelEditMode::Build: return AV::Voxel::EditMode::Add;
	case EAVVoxelEditMode::Paint: return AV::Voxel::EditMode::Paint;
	default: return AV::Voxel::EditMode::Subtract;
	}
}

bool UAVVoxelWorldSubsystem::EditSphere(FVector EnginePosition, float RadiusMetres, EAVVoxelEditMode EditMode, uint8 Material, float SmoothMetres)
{
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	if (!Frames || RadiusMetres <= 0.0f)
	{
		return false;
	}
	AV::Voxel::EditOp Op;
	Op.Shape = AV::Voxel::EditShape::Sphere;
	Op.Mode = ToEditMode(EditMode);
	Op.Material = Material;
	Op.Smooth = FMath::Max(SmoothMetres, 0.0f);
	Op.Centre = Frames->EngineToFrameLocal(EnginePosition);
	Op.Extent = {FMath::Min(double(RadiusMetres), 200.0), 0.0, 0.0};
	return ApplyEditOp(Op);
}

bool UAVVoxelWorldSubsystem::EditBox(FVector EnginePosition, FRotator Rotation, FVector HalfExtentsMetres, EAVVoxelEditMode EditMode, uint8 Material, float SmoothMetres)
{
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	if (!Frames)
	{
		return false;
	}
	AV::Voxel::EditOp Op;
	Op.Shape = AV::Voxel::EditShape::Box;
	Op.Mode = ToEditMode(EditMode);
	Op.Material = Material;
	Op.Smooth = FMath::Max(SmoothMetres, 0.0f);
	Op.Centre = Frames->EngineToFrameLocal(EnginePosition);
	Op.Rotation = AV::ToDQuat(Rotation.Quaternion()); // engine axes == frame-local axes
	Op.Extent = {FMath::Clamp(HalfExtentsMetres.X, 0.1, 150.0), FMath::Clamp(HalfExtentsMetres.Y, 0.1, 150.0), FMath::Clamp(HalfExtentsMetres.Z, 0.1, 150.0)};
	return ApplyEditOp(Op);
}

void UAVVoxelWorldSubsystem::InvalidateRegion(const AV::DVec3& Centre, double Radius)
{
	bVoxelScheduleDirty = bVoxelCommitDirty = bVoxelFullScan = true;
	for (auto It = MeshCache.CreateIterator(); It; ++It)
	{
		const FAVTerrainMesh* M = It.Value().Mesh.Get();
		if (M && (M->Origin - Centre).Length() <= M->InfluenceRadius + Radius)
		{
			MeshCacheBytes -= It.Value().Bytes;
			It.RemoveCurrent();
		}
	}
	for (const auto& It : JobsInFlight)
	{
		AV::DVec3 C;
		const double R = AVVoxelPrivate::InfluenceRadius(Context->Lattice, AV::Voxel::ChunkKey::Unpack(It.Key), C);
		if ((C - Centre).Length() <= R + Radius)
		{
			StaleJobs.Add(It.Key);
		}
	}
}

bool UAVVoxelWorldSubsystem::SaveEdits()
{
	if (ActiveBody.IsNone())
	{
		return false;
	}
	std::vector<uint8_t> Bytes;
	EditsFor(ActiveBody).Serialize(Bytes);
	const TArray<uint8> Out(Bytes.data(), int32(Bytes.size()));
	const bool bOk = FFileHelper::SaveArrayToFile(Out, *DeltaPath(ActiveBody));
	UE_LOG(LogAetherVoxel, Log, TEXT("AVVoxel: %s %d edits to %s"), bOk ? TEXT("saved") : TEXT("FAILED to save"), int32(EditsFor(ActiveBody).Ops().size()), *DeltaPath(ActiveBody));
	return bOk;
}

bool UAVVoxelWorldSubsystem::LoadEdits()
{
	TArray<uint8> Bytes;
	if (ActiveBody.IsNone() || !FFileHelper::LoadFileToArray(Bytes, *DeltaPath(ActiveBody)))
	{
		return false;
	}
	const std::vector<uint8_t> In(Bytes.GetData(), Bytes.GetData() + Bytes.Num());
	if (!EditsFor(ActiveBody).Deserialize(In))
	{
		return false;
	}
	if (Context.IsValid())
	{
		Context->ClearBakes();
	}
	MeshCache.Empty(); // every chunk may differ; sample grids (base terrain) stay valid
	MeshCacheBytes = 0;
	bVoxelScheduleDirty = bVoxelCommitDirty = bVoxelFullScan = true;
	for (const auto& It : JobsInFlight)
	{
		StaleJobs.Add(It.Key);
	}
	bSelectSoon = true;
	return true;
}

// --- Overlay -------------------------------------------------------------------------------------

void UAVVoxelWorldSubsystem::CollectOverlay(TArray<FString>& Lines) const
{
	if (!Context.IsValid())
	{
		Lines.Add(TEXT("voxel: no terrain in this frame"));
		return;
	}
	const FAVTerrainLayer& V = *VoxelLayer;
	const FAVTerrainLayer& S = *ShellLayer;
	Lines.Add(FString::Printf(TEXT("terrain %s: %s at %.1f km (shell above %.1f km), %d switches, GT %.2f ms (peak %.2f), px err x%.2f"),
		*ActiveBody.ToString(), Mode == ETerrainMode::Shell ? TEXT("SHELL") : TEXT("VOXEL"), FocusAltitude / 1000.0, ShellAltitude() / 1000.0, ModeSwitches,
		SmoothedGameThreadMs, PeakGameThreadMs, PixelErrorScale));
	if (NearGround && NearGround->NumPatches() > 0)
	{
		Lines.Add(FString::Printf(TEXT("near ground: %d patches, %.0fk triangles, last build %.1f ms on a worker"), NearGround->NumPatches(),
			NearGround->NumTriangles() / 1000.0, NearGround->LastJobMs()));
	}
	const FString State = bSettled ? FString(TEXT("settled"))
		: FString::Printf(TEXT("converging %.0f s (budget %d, last asked %d%s)"), SettleEpochStart >= 0.0 ? FPlatformTime::Seconds() - SettleEpochStart : 0.0,
			CurrentNewChunkBudget(), LastSelectionNewNodes, bAdoptedLimited ? TEXT(", limited") : TEXT(""));
	Lines.Add(FString::Printf(TEXT("voxel: %d chunks in %d batches (%s), %d target, %d pending, %d jobs, commits %d (%d merged / %d kept clusters), %d targets given up, layer %s, %s, %d collision timeouts"),
		V.NumChunks(), V.NumBatches(), V.GetSettings().Renderer == EAVTerrainRenderer::Proxy ? TEXT("proxy") : TEXT("ProcMesh"), Target.Num(), PendingMeshes,
		Context->InFlight.load(), CommitsDone, V.LastMergedClusters(), V.LastKeptClusters(), TargetsReplaced, V.PhaseName(), *State, V.CollisionTimeouts()));
	if (Context->SeaRadius > 0.0)
	{
		Lines.Add(FString::Printf(TEXT("voxel shore: sea r %.1f m, clamp band %.2f vox, %lld verts moved, priority x%.1f"), Context->SeaRadius,
			CVarShoreBandVoxels.GetValueOnGameThread(), Context->ShoreMoved.load(), CVarShorePriority.GetValueOnGameThread()));
	}
	Lines.Add(FString::Printf(TEXT("voxel: %.2f M tris, GPU ~%.0f MB, mesh cache %.0f MB, grids %.0f MB, bakes %d (%.1f MB)"),
		V.VisibleTriangles() / 1.0e6, V.VisibleGpuBytes() / 1048576.0, MeshCacheBytes / 1048576.0, Context->GridBytes / 1048576.0, Context->Bakes.Num(),
		Context->BakeBytes / 1048576.0));
	if (S.HasDisplayed() || !ShellTarget.IsEmpty())
	{
		Lines.Add(FString::Printf(TEXT("shell: %d patches in %d batches%s, %d target, %d pending, %.2f M tris, cache %.0f MB, %s"),
			S.NumChunks(), S.NumBatches(), S.IsVisible() ? TEXT(" (visible)") : TEXT(""), ShellTarget.Num(), ShellPending, S.VisibleTriangles() / 1.0e6,
			ShellCacheBytes / 1048576.0, S.PhaseName()));
	}
	Lines.Add(FString::Printf(TEXT("voxel GT ms: frame %.2f, foci %.2f, drain %.2f, select %.2f, schedule %.2f, commit check %.2f, layers %.2f, evict %.2f"),
		SectionMs[SecFrame], SectionMs[SecFoci], SectionMs[SecDrain], SectionMs[SecSelect], SectionMs[SecSchedule], SectionMs[SecCommit], SectionMs[SecLayers],
		SectionMs[SecEvict]));
	Lines.Add(TEXT("voxel LODs:") + CommittedLodHistogram); // rebuilt per swap, not per frame (30k leaves)
}

// --- Console commands ------------------------------------------------------------------------------

static bool TraceFromCamera(UWorld* World, FVector& OutHit)
{
	const APlayerController* PC = World ? World->GetFirstPlayerController() : nullptr;
	if (!PC || !PC->PlayerCameraManager)
	{
		return false;
	}
	const FVector From = PC->PlayerCameraManager->GetCameraLocation();
	const FVector To = From + PC->PlayerCameraManager->GetCameraRotation().Vector() * 1.0e7; // 100 km
	FHitResult Hit;
	if (World->LineTraceSingleByChannel(Hit, From, To, ECC_Visibility))
	{
		OutHit = Hit.ImpactPoint;
		return true;
	}
	return false;
}

static void EditAtCrosshair(const TArray<FString>& Args, UWorld* World, EAVVoxelEditMode Mode)
{
	UAVVoxelWorldSubsystem* Voxel = UAVVoxelWorldSubsystem::Get(World);
	FVector Hit;
	if (Voxel && TraceFromCamera(World, Hit))
	{
		const float Radius = Args.Num() > 0 ? FCString::Atof(*Args[0]) : 3.0f;
		const uint8 Material = Args.Num() > 1 ? uint8(FCString::Atoi(*Args[1])) : 1;
		Voxel->EditSphere(Hit, Radius, Mode, Material, 0.25f);
	}
}

static FAutoConsoleCommandWithWorldAndArgs CmdDig(TEXT("AV.Voxel.Dig"), TEXT("Dig a sphere where the camera looks: AV.Voxel.Dig [radius m]"),
	FConsoleCommandWithWorldAndArgsDelegate::CreateStatic([](const TArray<FString>& Args, UWorld* World) { EditAtCrosshair(Args, World, EAVVoxelEditMode::Dig); }));
static FAutoConsoleCommandWithWorldAndArgs CmdBuild(TEXT("AV.Voxel.Build"), TEXT("Add a sphere where the camera looks: AV.Voxel.Build [radius m] [material]"),
	FConsoleCommandWithWorldAndArgsDelegate::CreateStatic([](const TArray<FString>& Args, UWorld* World) { EditAtCrosshair(Args, World, EAVVoxelEditMode::Build); }));
static FAutoConsoleCommandWithWorldAndArgs CmdPaint(TEXT("AV.Voxel.Paint"), TEXT("Paint material where the camera looks: AV.Voxel.Paint [radius m] [material]"),
	FConsoleCommandWithWorldAndArgsDelegate::CreateStatic([](const TArray<FString>& Args, UWorld* World) { EditAtCrosshair(Args, World, EAVVoxelEditMode::Paint); }));
static FAutoConsoleCommandWithWorldAndArgs CmdSave(TEXT("AV.Voxel.Save"), TEXT("Save the active body's edit log."),
	FConsoleCommandWithWorldAndArgsDelegate::CreateStatic([](const TArray<FString>&, UWorld* World) { if (auto* V = UAVVoxelWorldSubsystem::Get(World)) { V->SaveEdits(); } }));
static FAutoConsoleCommandWithWorldAndArgs CmdLoad(TEXT("AV.Voxel.Load"), TEXT("Reload the active body's edit log from disk."),
	FConsoleCommandWithWorldAndArgsDelegate::CreateStatic([](const TArray<FString>&, UWorld* World) { if (auto* V = UAVVoxelWorldSubsystem::Get(World)) { V->LoadEdits(); } }));
static FAutoConsoleCommandWithWorldAndArgs CmdRestream(TEXT("AV.Voxel.Restream"), TEXT("Re-mesh every chunk with the current settings; the terrain on screen (and its collision) stays until the new set swaps in."),
	FConsoleCommandWithWorldAndArgsDelegate::CreateStatic([](const TArray<FString>&, UWorld* World) { if (auto* V = UAVVoxelWorldSubsystem::Get(World)) { V->Restream(); } }));
