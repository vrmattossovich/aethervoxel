// Copyright AetherVoxel. All rights reserved.

#include "AVVoxelWorldSubsystem.h"

#include "Pure/AVSurfaceNets.h"
#include "Pure/AVVoxelField.h"
#include "AVCoreConversions.h"
#include "AVCoreModule.h"
#include "Contracts/AVDensitySource.h"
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
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Misc/ScopeExit.h"
#include "Misc/ScopeLock.h"
#include "ProceduralMeshComponent.h"
#include "Tasks/Task.h"

#include <atomic>
#include <unordered_set>
#include <vector>

DECLARE_CYCLE_STAT(TEXT("Voxel game thread"), STAT_AV_VoxelGameThread, STATGROUP_AetherVoxel);
DECLARE_CYCLE_STAT(TEXT("Voxel upload"), STAT_AV_VoxelUpload, STATGROUP_AetherVoxel);
DECLARE_CYCLE_STAT(TEXT("Voxel mesh job (worker)"), STAT_AV_VoxelMeshJob, STATGROUP_AetherVoxel);
DECLARE_CYCLE_STAT(TEXT("Voxel selection (worker)"), STAT_AV_VoxelSelect, STATGROUP_AetherVoxel);
DECLARE_DWORD_COUNTER_STAT(TEXT("Voxel visible chunks"), STAT_AV_VoxelVisible, STATGROUP_AetherVoxel);
DECLARE_DWORD_COUNTER_STAT(TEXT("Voxel jobs in flight"), STAT_AV_VoxelJobs, STATGROUP_AetherVoxel);
DECLARE_DWORD_COUNTER_STAT(TEXT("Voxel pending meshes"), STAT_AV_VoxelPending, STATGROUP_AetherVoxel);

// --- Console variables ------------------------------------------------------------------------

static TAutoConsoleVariable<bool> CVarVoxelEnable(TEXT("AV.Voxel.Enable"), true, TEXT("Stream voxel terrain for the active body."));
static TAutoConsoleVariable<float> CVarPixelError(TEXT("AV.Voxel.PixelError"), 4.0f, TEXT("Target projected voxel size in pixels (lower = more detail, more chunks)."));
static TAutoConsoleVariable<float> CVarHysteresis(TEXT("AV.Voxel.Hysteresis"), 0.25f, TEXT("Split at PixelError*(1+h), merge at PixelError*(1-h)."));
static TAutoConsoleVariable<int32> CVarMaxNewChunks(TEXT("AV.Voxel.MaxNewChunks"), 48, TEXT("New chunks one selection may ask for (bounds the time to each commit; 2:1 balance adds more). 48 shows ground ~5 s after spawn on a 16-core PC; 384 took ~25 s."));
static TAutoConsoleVariable<int32> CVarMaxJobs(TEXT("AV.Voxel.MaxJobs"), 0, TEXT("Mesh jobs in flight; 0 = 2 x worker threads."));
static TAutoConsoleVariable<float> CVarSelectInterval(TEXT("AV.Voxel.SelectInterval"), 0.1f, TEXT("Seconds between LOD selections."));
static TAutoConsoleVariable<float> CVarGameThreadBudget(TEXT("AV.Voxel.GameThreadBudgetMs"), 1.0f, TEXT("Time-sliced upload budget per frame (ms); selection, swap and bookkeeping add ~0.3-0.5 ms on top, so 1.0 keeps the total near the 1.5 ms target."));
static TAutoConsoleVariable<int32> CVarCollisionMaxLod(TEXT("AV.Voxel.CollisionMaxLod"), 1, TEXT("Chunks at this LOD or finer get collision (async cooked)."));
static TAutoConsoleVariable<int32> CVarMeshCacheMB(TEXT("AV.Voxel.MeshCacheMB"), 1024, TEXT("CPU mesh cache cap (MB)."));
static TAutoConsoleVariable<int32> CVarSampleCacheMB(TEXT("AV.Voxel.SampleCacheMB"), 256, TEXT("Compressed sample grid cache cap (MB)."));
static TAutoConsoleVariable<int32> CVarGpuBudgetMB(TEXT("AV.Voxel.GpuBudgetMB"), 1536, TEXT("GPU mesh budget (MB); above it the pixel error is raised."));
static TAutoConsoleVariable<bool> CVarFlipWinding(TEXT("AV.Voxel.FlipWinding"), true, TEXT("Reverse triangle order for Unreal's front-face convention."));
static TAutoConsoleVariable<bool> CVarFreeze(TEXT("AV.Voxel.Freeze"), false, TEXT("Freeze LOD selection (inspect the current leaf set)."));
static TAutoConsoleVariable<bool> CVarRayTracing(TEXT("AV.Voxel.RayTracing"), true,
	TEXT("Displayed terrain chunks are visible to hardware ray tracing (Lumen HWRT). Staged and pooled chunks never are."));
static TAutoConsoleVariable<FString> CVarMaterial(TEXT("AV.Voxel.Material"), TEXT("/Game/AVRender/Materials/M_AVTerrain.M_AVTerrain"),
	TEXT("Terrain material (falls back to WorldGridMaterial when missing). Per-chunk material palette: custom primitive data 0-7 = terrain material ids, ")
	TEXT("8-10 = chunk origin frame-local metres mod AV::Voxel::TextureWrapMetres, 11 = LOD. Vertex weights of palette slots 0-3 in vertex colour RGBA, 4-5 in UV0, 6-7 in UV1."));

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
#endif
};

/** Everything a worker needs for one body. Immutable after creation except the grid cache. */
struct FAVVoxelBodyContext
{
	FName Body;
	AV::Voxel::CubeSphereLattice Lattice;
	FAVVoxelDensityAdapter Density;
	std::atomic<int32> InFlight{0};
	std::atomic<bool> bCancelled{false};

	struct FGrid
	{
		TArray<uint8> Bytes;
		uint64 Stamp = 0;
	};
	FCriticalSection GridLock;
	TMap<uint64, FGrid> Grids;
	int64 GridBytes = 0;
	uint64 GridStamp = 0;

	bool GetGrid(uint64 Key, std::vector<AV::Voxel::QSample>& Out)
	{
		std::vector<uint8_t> Bytes;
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
			// Evict the oldest quarter in one pass.
			TArray<TPair<uint64, uint64>> ByAge;
			for (const auto& It : Grids)
			{
				ByAge.Emplace(It.Value.Stamp, It.Key);
			}
			ByAge.Sort([](const TPair<uint64, uint64>& A, const TPair<uint64, uint64>& B) { return A.Key < B.Key; });
			for (int32 I = 0; I < ByAge.Num() / 4; ++I)
			{
				GridBytes -= Grids[ByAge[I].Value].Bytes.Num();
				Grids.Remove(ByAge[I].Value);
			}
		}
	}
};

namespace AVVoxelPrivate
{
	/** Terrain materials one chunk can show at once (custom primitive data 0-7). */
	constexpr int32 PaletteSize = 8;
	/** Texture coordinates wrap at this period (m): every terrain texture tile size divides it. */
	constexpr double TextureWrapMetres = 1024.0;
}

/** A finished chunk mesh in Unreal layout, relative to the chunk centre. */
struct FAVVoxelMeshResult
{
	TSharedPtr<FAVVoxelBodyContext> Context;
	uint64 Key = 0;
	uint64 RingHash = 0;
	int32 Lod = 0;
	AV::DVec3 Origin;      // frame-local metres
	double InfluenceRadius = 0.0; // bounding radius incl. the mesher's 2-cell read margin
	TArray<FVector> Vertices; // cm, relative to Origin
	TArray<FVector> Normals;
	TArray<FColor> Colors;    // palette weights 0-3
	TArray<FVector2D> UV0;    // palette weights 4-5
	TArray<FVector2D> UV1;    // palette weights 6-7
	TArray<int32> Triangles;
	uint8 Palette[AVVoxelPrivate::PaletteSize] = {};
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

struct FAVVoxelSelectionResult
{
	TSharedPtr<FAVVoxelBodyContext> Context;
	TUniquePtr<AV::Voxel::VoxelOctree> Tree;
	std::vector<std::pair<uint64_t, AV::Voxel::LodRing>> Leaves; // highest error (nearest) first
	AV::Voxel::SelectionStats Stats;
	double Ms = 0.0;
};

using FAVVoxelResultQueue = TQueue<TSharedPtr<FAVVoxelMeshResult>, EQueueMode::Mpsc>;

namespace AVVoxelPrivate
{
	AV::Voxel::SurfaceNetsMesher& ThreadMesher()
	{
		thread_local AV::Voxel::SurfaceNetsMesher Mesher;
		return Mesher;
	}

	double InfluenceRadius(const AV::Voxel::CubeSphereLattice& L, const AV::Voxel::ChunkKey& K, AV::DVec3& OutCentre)
	{
		double R;
		L.Bounds(K, OutCentre, R);
		return R + 3.0 * L.VoxelSize(K.Lod);
	}

	/**
	 * Per-vertex material ids -> a per-chunk palette (up to 8 ids, by total weight) and per-vertex
	 * slot weights. Weights interpolate correctly across triangles, unlike ids (interpolating id 3
	 * and id 9 would show id 6 in between). A vertex whose id missed the palette (rare: more than
	 * 8 materials in one chunk) gives its weight to the chunk's dominant material.
	 */
	void BuildMaterialWeights(const std::vector<uint8_t>& Materials, int32 NumVerts, FAVVoxelMeshResult& R)
	{
		float Total[256] = {};
		for (int32 I = 0; I < NumVerts; ++I)
		{
			const uint8 M = Materials[size_t(3 * I)], S = Materials[size_t(3 * I + 1)];
			const float B = Materials[size_t(3 * I + 2)] / 255.0f;
			Total[M] += (M != 0) ? 1.0f - B : 0.0f;
			Total[S] += (S != 0) ? B : 0.0f;
		}
		int32 Slot[256];
		for (int32& V : Slot) V = INDEX_NONE;
		R.PaletteCount = 0;
		for (int32 K = 0; K < PaletteSize; ++K)
		{
			int32 BestId = 0;
			for (int32 Id = 1; Id < 256; ++Id)
			{
				if (Slot[Id] == INDEX_NONE && Total[Id] > Total[BestId])
				{
					BestId = Id;
				}
			}
			if (BestId == 0 || Total[BestId] <= 0.0f)
			{
				break;
			}
			Slot[BestId] = K;
			R.Palette[K] = uint8(BestId);
			++R.PaletteCount;
		}
		if (R.PaletteCount == 0)
		{
			R.Palette[0] = 2; // nothing but air ids: show rock rather than nothing
			R.PaletteCount = 1;
		}

		R.Colors.SetNumUninitialized(NumVerts);
		R.UV0.SetNumUninitialized(NumVerts);
		R.UV1.SetNumUninitialized(NumVerts);
		for (int32 I = 0; I < NumVerts; ++I)
		{
			float W[PaletteSize] = {};
			const uint8 M = Materials[size_t(3 * I)], S = Materials[size_t(3 * I + 1)];
			const float B = (S != 0) ? Materials[size_t(3 * I + 2)] / 255.0f : 0.0f;
			auto Add = [&](uint8 Id, float Weight)
			{
				const int32 K = (Id != 0 && Slot[Id] != INDEX_NONE) ? Slot[Id] : 0;
				W[K] += Weight;
			};
			Add(M, 1.0f - B);
			if (B > 0.0f)
			{
				Add(S, B);
			}
			auto Q = [](float V) { return uint8(FMath::Clamp(FMath::RoundToInt(V * 255.0f), 0, 255)); };
			R.Colors[I] = FColor(Q(W[0]), Q(W[1]), Q(W[2]), Q(W[3]));
			R.UV0[I] = FVector2D(W[4], W[5]);
			R.UV1[I] = FVector2D(W[6], W[7]);
		}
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

	void RunMeshJob(TSharedPtr<FAVVoxelBodyContext> Ctx, uint64 Key, AV::Voxel::LodRing Ring, uint64 RingHash, std::vector<AV::Voxel::EditOp> Ops,
		bool bFlipWinding, int64 GridCapBytes, TSharedPtr<FAVVoxelResultQueue, ESPMode::ThreadSafe> Queue)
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
		std::vector<AV::Voxel::QSample> Cached, Fresh;
		const bool bCached = Ctx->GetGrid(Key, Cached);
		Req.CachedGrid = bCached ? &Cached : nullptr;
		Req.OutGrid = bCached ? nullptr : &Fresh;

		AV::Voxel::ChunkMesh Mesh;
		ThreadMesher().Mesh(Req, Mesh);
		if (!bCached)
		{
			Ctx->PutGrid(Key, Fresh, GridCapBytes);
		}

		TSharedPtr<FAVVoxelMeshResult> R = MakeShared<FAVVoxelMeshResult>();
		R->Context = Ctx;
		R->Key = Key;
		R->RingHash = RingHash;
		R->Lod = Req.Key.Lod;
		AV::DVec3 Centre;
		R->InfluenceRadius = InfluenceRadius(Ctx->Lattice, Req.Key, Centre);
		R->Origin = Mesh.Origin;
		const int32 NumVerts = int32(Mesh.Positions.size());
		R->Vertices.SetNumUninitialized(NumVerts);
		R->Normals.SetNumUninitialized(NumVerts);
		for (int32 I = 0; I < NumVerts; ++I)
		{
			const AV::DVec3 Local = Mesh.Positions[size_t(I)] - Mesh.Origin;
			R->Vertices[I] = AV::ToUU(Local);
			R->Normals[I] = FVector(Mesh.Normals[size_t(3 * I)], Mesh.Normals[size_t(3 * I + 1)], Mesh.Normals[size_t(3 * I + 2)]);
		}
		BuildMaterialWeights(Mesh.Materials, NumVerts, *R);
		const int32 NumIdx = int32(Mesh.Indices.size());
		R->Triangles.SetNumUninitialized(NumIdx);
		for (int32 I = 0; I + 2 < NumIdx; I += 3)
		{
			// The mesher winds counter-clockwise seen from outside (right-handed algebra);
			// Unreal's front faces use the opposite algebraic order.
			R->Triangles[I] = int32(Mesh.Indices[size_t(I)]);
			R->Triangles[I + 1] = int32(Mesh.Indices[size_t(bFlipWinding ? I + 2 : I + 1)]);
			R->Triangles[I + 2] = int32(Mesh.Indices[size_t(bFlipWinding ? I + 1 : I + 2)]);
		}
		R->SeamPolygons = Mesh.SeamPolygons;
		R->MissingCells = Mesh.MissingCells;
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

void UAVVoxelWorldSubsystem::Initialize(FSubsystemCollectionBase& Collection)
{
	Super::Initialize(Collection);
	Collection.InitializeDependency<UAVFrameSubsystem>();
	Collection.InitializeDependency<UAVServiceRegistry>();
	Collection.InitializeDependency<UAVEventBus>();
	Collection.InitializeDependency<UAVDebugSubsystem>();
	Results = MakeShared<FAVVoxelResultQueue, ESPMode::ThreadSafe>();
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
	RetiredContexts.Empty();
	RetiredDensityObjects.Empty();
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

const AV::Voxel::CubeSphereLattice* UAVVoxelWorldSubsystem::GetLattice() const
{
	return Context.IsValid() ? &Context->Lattice : nullptr;
}

void UAVVoxelWorldSubsystem::Tick(float DeltaTime)
{
	AV_SCOPE_CYCLE(STAT_AV_VoxelGameThread, VoxelGameThread);
	const double Start = FPlatformTime::Seconds();
	const double Deadline = Start + CVarGameThreadBudget.GetValueOnGameThread() * 0.001;
	++FrameCounter;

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

	FollowActiveFrame();
	if (!Context.IsValid())
	{
		return;
	}

	DrainResults(Deadline);
	if (Phase == ECommitPhase::Idle)
	{
		AdoptSelection();
	}
	MaybeStartSelection(Start);
	ScheduleJobs();
	Commit(Deadline);
	EvictCaches();

	SET_DWORD_STAT(STAT_AV_VoxelVisible, Displayed.Num());
	SET_DWORD_STAT(STAT_AV_VoxelJobs, GetJobsInFlight());
	SET_DWORD_STAT(STAT_AV_VoxelPending, PendingMeshes);
	SmoothedGameThreadMs = FMath::Lerp(SmoothedGameThreadMs, (FPlatformTime::Seconds() - Start) * 1000.0, 0.05);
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
		return;
	}
	bResetRequested = false;
	ResetBody();
	ActiveBody = Body;
	IAVDensitySource* Density = Cast<IAVDensitySource>(Provider);
	if (!Density)
	{
		return; // deep space or a ship frame: no terrain
	}
	DensityObject = Provider;
	Context = MakeShared<FAVVoxelBodyContext>();
	Context->Body = Body;
	Context->Lattice = AV::Voxel::CubeSphereLattice(Density->GetMeanRadius());
	Context->Density.Source = Density;
	Committed = MakeUnique<AV::Voxel::VoxelOctree>(&Context->Lattice);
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
	const AV::Voxel::CubeSphereLattice& L = Context->Lattice;
	UE_LOG(LogAetherVoxel, Log, TEXT("AVVoxel: streaming %s, r=%.1f km, voxel %.4f m, %d x %d roots/face at LOD %d"),
		*Body.ToString(), L.MeanRadius / 1000.0, L.Unit, L.RootsPerFace, L.RootsPerFace, L.RootLod);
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
	Context.Reset();
	DensityObject = nullptr;
	for (auto& It : Displayed)
	{
		ReleaseComponent(It.Value.Component);
	}
	for (auto& It : Staged)
	{
		ReleaseComponent(It.Value.Component);
	}
	const bool bHadChunks = !Displayed.IsEmpty();
	Displayed.Empty();
	Staged.Empty();
	UploadQueue.Empty();
	Phase = ECommitPhase::Idle;
	if (bHadChunks)
	{
		if (UAVEventBus* Bus = UAVEventBus::Get(this))
		{
			FAVTerrainChunksChangedEvent E;
			E.BodyId = ActiveBody;
			E.bReset = true;
			Bus->Publish(E);
		}
	}
	MeshCache.Empty();
	MeshCacheBytes = 0;
	JobsInFlight.Empty();
	StaleJobs.Empty();
	Target.Empty();
	TargetTree.Reset();
	Committed.Reset();
	bSelectSoon = true;
	TSharedPtr<FAVVoxelMeshResult> Drop;
	while (Results.IsValid() && Results->Dequeue(Drop))
	{
	}
	VisibleTriangles = 0;
	VisibleGpuBytes = 0;
}

void UAVVoxelWorldSubsystem::Restream()
{
	bResetRequested = true;
}

// --- Selection ------------------------------------------------------------------------------------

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
	TArray<IAVStreamingFocus*> Foci;
	Registry->GetAll<IAVStreamingFocus>(Foci);
	for (const IAVStreamingFocus* F : Foci)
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
	if (Camera)
	{
		FVector2D ViewportSize(1920.0, 1080.0);
		if (GEngine && GEngine->GameViewport)
		{
			GEngine->GameViewport->GetViewportSize(ViewportSize);
		}
		// Pixels per radian: width / (2 tan(hfov / 2)).
		const double HalfFov = FMath::DegreesToRadians(FMath::Clamp(double(Camera->GetFOVAngle()), 5.0, 170.0)) * 0.5;
		OutViewScale = FMath::Max(ViewportSize.X, 64.0) / (2.0 * FMath::Tan(HalfFov));
		if (Out.empty())
		{
			// No registered focus (e.g. a default pawn): stream around the camera.
			const FVector Pos = Camera->GetCameraLocation();
			const double Now = GetWorld()->GetTimeSeconds();
			AV::Voxel::StreamingFocus V;
			V.Position = Frames->EngineToFrameLocal(Pos);
			if (LastCameraTime >= 0.0 && Now > LastCameraTime)
			{
				V.Velocity = AV::ToMetres((Pos - LastCameraEngine) / (Now - LastCameraTime));
			}
			V.LookAhead = 1.0;
			LastCameraEngine = Pos;
			LastCameraTime = Now;
			Out.push_back(V);
		}
	}
}

void UAVVoxelWorldSubsystem::MaybeStartSelection(double Now)
{
	if (bSelectionInFlight || CVarFreeze.GetValueOnGameThread())
	{
		return;
	}
	if (!bSelectSoon && Now - LastSelectionTime < CVarSelectInterval.GetValueOnGameThread())
	{
		return;
	}
	std::vector<AV::Voxel::StreamingFocus> Foci;
	double ViewScale = 640.0;
	GatherFoci(Foci, ViewScale);
	if (Foci.empty())
	{
		return;
	}
	LastSelectionTime = Now;
	bSelectSoon = false;

	// GPU budget governor: coarsen when the visible meshes exceed the budget.
	const int64 GpuBudget = int64(CVarGpuBudgetMB.GetValueOnGameThread()) << 20;
	if (VisibleGpuBytes > GpuBudget)
	{
		PixelErrorScale = FMath::Min(PixelErrorScale * 1.1f, 8.0f);
	}
	else if (VisibleGpuBytes < GpuBudget * 8 / 10)
	{
		PixelErrorScale = FMath::Max(PixelErrorScale / 1.05f, 1.0f);
	}

	const IAVDensitySource* Density = Context->Density.Source;
	AV::Voxel::SelectionSettings Settings;
	Density->GetRadiusBounds(Settings.ShellMin, Settings.ShellMax);
	double EMin, EMax;
	if (EditsFor(ActiveBody).GetRadialBounds(EMin, EMax))
	{
		Settings.ShellMin = FMath::Min(Settings.ShellMin, EMin);
		Settings.ShellMax = FMath::Max(Settings.ShellMax, EMax);
	}
	Settings.PixelError = CVarPixelError.GetValueOnGameThread() * PixelErrorScale;
	Settings.Hysteresis = CVarHysteresis.GetValueOnGameThread();
	Settings.ViewScale = ViewScale;
	Settings.MaxNewNodes = CVarMaxNewChunks.GetValueOnGameThread();

	// Snapshot what the worker needs: the committed tree and which chunks are already meshed.
	auto Previous = MakeShared<AV::Voxel::VoxelOctree>(*Committed);
	auto Available = MakeShared<std::unordered_set<uint64_t>>();
	Available->reserve(size_t(MeshCache.Num()));
	for (const auto& It : MeshCache)
	{
		Available->insert(It.Key);
	}
	TSharedPtr<FAVVoxelBodyContext> Ctx = Context;
	bSelectionInFlight = true;
	SelectionFuture = Async(EAsyncExecution::ThreadPool, [Ctx, Previous, Available, Foci, Settings]() -> TSharedPtr<FAVVoxelSelectionResult>
	{
		SCOPE_CYCLE_COUNTER(STAT_AV_VoxelSelect);
		const double T0 = FPlatformTime::Seconds();
		TSharedPtr<FAVVoxelSelectionResult> R = MakeShared<FAVVoxelSelectionResult>();
		R->Context = Ctx;
		R->Tree = MakeUnique<AV::Voxel::VoxelOctree>(&Ctx->Lattice);
		R->Stats = R->Tree->Select(*Previous, Foci, Settings, [&Available](const AV::Voxel::ChunkKey& K) { return Available->count(K.Pack()) != 0; });
		std::vector<std::pair<double, uint64_t>> Order;
		Order.reserve(R->Tree->NumLeaves());
		for (uint64_t P : R->Tree->LeafSet())
		{
			Order.emplace_back(-R->Tree->Error(AV::Voxel::ChunkKey::Unpack(P), Foci, Settings.ViewScale), P);
		}
		std::sort(Order.begin(), Order.end());
		R->Leaves.reserve(Order.size());
		for (const auto& O : Order)
		{
			R->Leaves.emplace_back(O.second, R->Tree->BuildRing(AV::Voxel::ChunkKey::Unpack(O.second)));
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
	TargetTree = MoveTemp(R->Tree);
	Target.Reset(int32(R->Leaves.size()));
	for (const auto& L : R->Leaves)
	{
		FTargetLeaf& T = Target.AddDefaulted_GetRef();
		T.Key = L.first;
		T.Ring = L.second;
		T.RingHash = L.second.Hash();
	}
}

// --- Meshing -------------------------------------------------------------------------------------

void UAVVoxelWorldSubsystem::ScheduleJobs()
{
	const int32 MaxJobs = CVarMaxJobs.GetValueOnGameThread() > 0 ? CVarMaxJobs.GetValueOnGameThread() : FMath::Max(2, FTaskGraphInterface::Get().GetNumWorkerThreads() * 2);
	const bool bFlip = CVarFlipWinding.GetValueOnGameThread();
	const int64 GridCap = int64(CVarSampleCacheMB.GetValueOnGameThread()) << 20;
	AV::Voxel::EditStore& Edits = EditsFor(ActiveBody);
	PendingMeshes = 0;
	std::vector<AV::Voxel::EditOp> Ops;
	for (const FTargetLeaf& Leaf : Target)
	{
		if (FCachedMesh* Cached = MeshCache.Find(Leaf.Key))
		{
			Cached->LastUsedFrame = FrameCounter;
			if (Cached->RingHash == Leaf.RingHash)
			{
				continue;
			}
		}
		++PendingMeshes;
		if (const uint64* Running = JobsInFlight.Find(Leaf.Key); Running && (*Running == Leaf.RingHash || StaleJobs.Contains(Leaf.Key)))
		{
			continue;
		}
		if (Context->InFlight.load() >= MaxJobs)
		{
			continue;
		}
		Edits.Gather(AV::Voxel::ChunkKey::Unpack(Leaf.Key), Ops);
		JobsInFlight.Add(Leaf.Key, Leaf.RingHash);
		Context->InFlight.fetch_add(1);
		UE::Tasks::Launch(UE_SOURCE_LOCATION,
			[Ctx = Context, Key = Leaf.Key, Ring = Leaf.Ring, Hash = Leaf.RingHash, Ops, bFlip, GridCap, Queue = Results]() mutable
			{
				AVVoxelPrivate::RunMeshJob(MoveTemp(Ctx), Key, Ring, Hash, MoveTemp(Ops), bFlip, GridCap, MoveTemp(Queue));
			},
			UE::Tasks::ETaskPriority::BackgroundNormal);
	}
}

void UAVVoxelWorldSubsystem::DrainResults(double Deadline)
{
	TSharedPtr<FAVVoxelMeshResult> R;
	int32 Drained = 0;
	while ((Drained < 8 || FPlatformTime::Seconds() < Deadline) && Results->Dequeue(R))
	{
		++Drained;
		if (R->Context != Context)
		{
			continue;
		}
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

void UAVVoxelWorldSubsystem::EvictCaches()
{
	const int64 Cap = int64(CVarMeshCacheMB.GetValueOnGameThread()) << 20;
	if (MeshCacheBytes <= Cap)
	{
		return;
	}
	TArray<TPair<uint64, uint64>> ByAge;
	for (const auto& It : MeshCache)
	{
		if (It.Value.LastUsedFrame != FrameCounter && !Displayed.Contains(It.Key) && !Staged.Contains(It.Key))
		{
			ByAge.Emplace(It.Value.LastUsedFrame, It.Key);
		}
	}
	ByAge.Sort([](const TPair<uint64, uint64>& A, const TPair<uint64, uint64>& B) { return A.Key < B.Key; });
	for (const TPair<uint64, uint64>& E : ByAge)
	{
		if (MeshCacheBytes <= Cap * 9 / 10)
		{
			break;
		}
		MeshCacheBytes -= MeshCache[E.Value].Bytes;
		MeshCache.Remove(E.Value);
	}
}

// --- Commit ----------------------------------------------------------------------------------------

void UAVVoxelWorldSubsystem::Commit(double Deadline)
{
	AV_SCOPE_CYCLE(STAT_AV_VoxelUpload, VoxelUpload);
	if (Phase == ECommitPhase::Idle)
	{
		if (Target.IsEmpty() || PendingMeshes > 0 || !TargetTree)
		{
			return;
		}
		// Anything to change? New or re-meshed chunks, or displayed chunks that left the set.
		UploadQueue.Reset();
		for (const FTargetLeaf& Leaf : Target)
		{
			const FDisplayedChunk* D = Displayed.Find(Leaf.Key);
			if (!D || D->Version != MeshCache[Leaf.Key].Version)
			{
				UploadQueue.Add(Leaf.Key);
			}
		}
		if (UploadQueue.IsEmpty() && Displayed.Num() == Target.Num())
		{
			return;
		}
		Algo::Reverse(UploadQueue); // pop from the back = nearest first
		Phase = ECommitPhase::Uploading;
	}

	// Upload into hidden components, time-sliced (at least one per frame so it always advances).
	int32 Uploaded = 0;
	while (!UploadQueue.IsEmpty() && (Uploaded == 0 || FPlatformTime::Seconds() < Deadline))
	{
		const uint64 Key = UploadQueue.Pop(EAllowShrinking::No);
		const FCachedMesh* C = MeshCache.Find(Key);
		if (!C || !C->Mesh.IsValid())
		{
			// Invalidated by an edit while uploading: abandon this commit and start over.
			for (auto& It : Staged)
			{
				ReleaseComponent(It.Value.Component);
			}
			Staged.Empty();
			UploadQueue.Empty();
			Phase = ECommitPhase::Idle;
			return;
		}
		FDisplayedChunk& S = Staged.Add(Key);
		S.Version = C->Version;
		if (!C->Mesh->Triangles.IsEmpty())
		{
			S.Component = AcquireComponent();
			UploadChunk(S.Component, *C->Mesh);
		}
		++Uploaded;
	}
	if (!UploadQueue.IsEmpty())
	{
		return;
	}

	// Swap the whole target in this frame.
	TSet<uint64> InTarget;
	InTarget.Reserve(Target.Num());
	for (const FTargetLeaf& Leaf : Target)
	{
		InTarget.Add(Leaf.Key);
	}
	FAVTerrainChunksChangedEvent Changed;
	Changed.BodyId = ActiveBody;
	for (auto It = Displayed.CreateIterator(); It; ++It)
	{
		if (!InTarget.Contains(It.Key()) || Staged.Contains(It.Key()))
		{
			if (It.Value().Component)
			{
				Changed.Removed.Add(It.Key());
			}
			ReleaseComponent(It.Value().Component);
			It.RemoveCurrent();
		}
	}
	for (auto& It : Staged)
	{
		if (It.Value.Component)
		{
			// Only a visibility flag here: anything that dirties render state (ray tracing
			// visibility) would rebuild the procedural mesh proxy, which copies every vertex on the
			// game thread a second time. Collision only where a collision mesh was cooked.
			It.Value.Component->SetVisibility(true);
			if (AV::Voxel::ChunkKey::Unpack(It.Key).Lod <= CVarCollisionMaxLod.GetValueOnGameThread())
			{
				It.Value.Component->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics);
			}
			if (Context.IsValid())
			{
				Changed.Added.Add(AVVoxelPrivate::MakeChunkInfo(Context->Lattice, It.Key));
			}
		}
		Displayed.Add(It.Key, It.Value);
	}
	if (!Changed.Added.IsEmpty() || !Changed.Removed.IsEmpty())
	{
		if (UAVEventBus* Bus = UAVEventBus::Get(this))
		{
			Bus->Publish(Changed);
		}
	}
	Staged.Empty();
	*Committed = *TargetTree;
	Phase = ECommitPhase::Idle;
	bSelectSoon = true;
	++CommitsDone;

	VisibleTriangles = 0;
	VisibleGpuBytes = 0;
	for (const auto& It : Displayed)
	{
		if (const FCachedMesh* C = MeshCache.Find(It.Key); C && C->Mesh.IsValid())
		{
			VisibleTriangles += C->Mesh->Triangles.Num() / 3;
			// Static mesh vertex buffers: position 12 + tangent basis 8 + colour 4 + uv 8; 4-byte indices.
			VisibleGpuBytes += int64(C->Mesh->Vertices.Num()) * 32 + int64(C->Mesh->Triangles.Num()) * 4;
		}
	}
}

UProceduralMeshComponent* UAVVoxelWorldSubsystem::AcquireComponent()
{
	UProceduralMeshComponent* C = nullptr;
	while (!C && !Pool.IsEmpty())
	{
		C = Pool.Pop(EAllowShrinking::No);
	}
	if (!C)
	{
		C = NewObject<UProceduralMeshComponent>(BodyActor);
		C->bUseAsyncCooking = true;
		C->SetMobility(EComponentMobility::Movable);
		C->SetupAttachment(BodyActor->GetRootComponent());
		C->SetCastShadow(true);
		C->SetVisibleInRayTracing(false);
		C->RegisterComponent();
	}
	C->SetVisibility(false); // hidden primitives are not in the ray tracing scene either
	return C;
}

void UAVVoxelWorldSubsystem::ReleaseComponent(UProceduralMeshComponent* Component)
{
	if (!Component)
	{
		return;
	}
	Component->SetVisibility(false);
	Component->SetVisibleInRayTracing(false);
	Component->ClearAllMeshSections();
	Pool.Add(Component);
}

void UAVVoxelWorldSubsystem::UploadChunk(UProceduralMeshComponent* Component, const FAVVoxelMeshResult& Mesh)
{
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	Component->SetWorldLocation(Frames ? Frames->FrameLocalToEngine(Mesh.Origin) : AV::ToUU(Mesh.Origin));
	const bool bCollision = Mesh.Lod <= CVarCollisionMaxLod.GetValueOnGameThread();
	static const TArray<FVector2D> NoUVs;
	static const TArray<FProcMeshTangent> NoTangents;
	// Set in the same frame as the section, so one proxy build covers both (staged chunks are
	// hidden, and hidden primitives are not in the ray tracing scene).
	Component->SetVisibleInRayTracing(CVarRayTracing.GetValueOnGameThread());
	// The terrain material builds its own tangent frame (triplanar), so no tangents are sent.
	Component->CreateMeshSection(0, Mesh.Vertices, Mesh.Triangles, Mesh.Normals, Mesh.UV0, Mesh.UV1, NoUVs, NoUVs, Mesh.Colors, NoTangents, bCollision);
	Component->SetMaterial(0, GetTerrainMaterial());

	// Palette and texture-space origin for AVRender's terrain material (see AV.Voxel.Material).
	for (int32 K = 0; K < AVVoxelPrivate::PaletteSize; ++K)
	{
		Component->SetCustomPrimitiveDataFloat(K, K < Mesh.PaletteCount ? float(Mesh.Palette[K]) : float(Mesh.Palette[0]));
	}
	auto Wrap = [](double V) { const double P = AVVoxelPrivate::TextureWrapMetres; const double M = FMath::Fmod(V, P); return float(M < 0.0 ? M + P : M); };
	Component->SetCustomPrimitiveDataFloat(8, Wrap(Mesh.Origin.X));
	Component->SetCustomPrimitiveDataFloat(9, Wrap(Mesh.Origin.Y));
	Component->SetCustomPrimitiveDataFloat(10, Wrap(Mesh.Origin.Z));
	Component->SetCustomPrimitiveDataFloat(11, float(Mesh.Lod));
	// Staged (hidden) chunks must not collide until they are swapped in with the whole leaf set.
	Component->SetCollisionEnabled(ECollisionEnabled::NoCollision);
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
	const AV::Voxel::EditOp& Stored = EditsFor(ActiveBody).Add(Op);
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

bool UAVVoxelWorldSubsystem::EditSphere(FVector EnginePosition, float RadiusMetres, EAVVoxelEditMode Mode, uint8 Material, float SmoothMetres)
{
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	if (!Frames || RadiusMetres <= 0.0f)
	{
		return false;
	}
	AV::Voxel::EditOp Op;
	Op.Shape = AV::Voxel::EditShape::Sphere;
	Op.Mode = ToEditMode(Mode);
	Op.Material = Material;
	Op.Smooth = FMath::Max(SmoothMetres, 0.0f);
	Op.Centre = Frames->EngineToFrameLocal(EnginePosition);
	Op.Extent = {FMath::Min(double(RadiusMetres), 200.0), 0.0, 0.0};
	return ApplyEditOp(Op);
}

bool UAVVoxelWorldSubsystem::EditBox(FVector EnginePosition, FRotator Rotation, FVector HalfExtentsMetres, EAVVoxelEditMode Mode, uint8 Material, float SmoothMetres)
{
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	if (!Frames)
	{
		return false;
	}
	AV::Voxel::EditOp Op;
	Op.Shape = AV::Voxel::EditShape::Box;
	Op.Mode = ToEditMode(Mode);
	Op.Material = Material;
	Op.Smooth = FMath::Max(SmoothMetres, 0.0f);
	Op.Centre = Frames->EngineToFrameLocal(EnginePosition);
	Op.Rotation = AV::ToDQuat(Rotation.Quaternion()); // engine axes == frame-local axes
	Op.Extent = {FMath::Clamp(HalfExtentsMetres.X, 0.1, 150.0), FMath::Clamp(HalfExtentsMetres.Y, 0.1, 150.0), FMath::Clamp(HalfExtentsMetres.Z, 0.1, 150.0)};
	return ApplyEditOp(Op);
}

void UAVVoxelWorldSubsystem::InvalidateRegion(const AV::DVec3& Centre, double Radius)
{
	for (auto It = MeshCache.CreateIterator(); It; ++It)
	{
		const FAVVoxelMeshResult* M = It.Value().Mesh.Get();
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
	MeshCache.Empty(); // every chunk may differ; sample grids (base terrain) stay valid
	MeshCacheBytes = 0;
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
	Lines.Add(FString::Printf(TEXT("voxel %s: %d visible chunks, %d target, %d pending, %d jobs, commits %d%s"),
		*ActiveBody.ToString(), Displayed.Num(), Target.Num(), PendingMeshes, Context->InFlight.load(), CommitsDone,
		Phase == ECommitPhase::Uploading ? TEXT(" (uploading)") : TEXT("")));
	Lines.Add(FString::Printf(TEXT("voxel: %.2f M tris, GPU ~%.0f MB, mesh cache %.0f MB, grids %.0f MB, GT %.2f ms, px err x%.2f"),
		VisibleTriangles / 1.0e6, VisibleGpuBytes / 1048576.0, MeshCacheBytes / 1048576.0, Context->GridBytes / 1048576.0, SmoothedGameThreadMs, PixelErrorScale));
	TMap<int32, int32> PerLod;
	if (Committed)
	{
		for (uint64 P : Committed->LeafSet())
		{
			++PerLod.FindOrAdd(AV::Voxel::ChunkKey::Unpack(P).Lod);
		}
	}
	FString Hist = TEXT("voxel LODs:");
	for (int32 L = 0; L <= Context->Lattice.RootLod; ++L)
	{
		if (const int32* N = PerLod.Find(L))
		{
			Hist += FString::Printf(TEXT(" %d:%d"), L, *N);
		}
	}
	Lines.Add(Hist);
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
static FAutoConsoleCommandWithWorldAndArgs CmdRestream(TEXT("AV.Voxel.Restream"), TEXT("Drop all chunks and stream again."),
	FConsoleCommandWithWorldAndArgsDelegate::CreateStatic([](const TArray<FString>&, UWorld* World) { if (auto* V = UAVVoxelWorldSubsystem::Get(World)) { V->Restream(); } }));
