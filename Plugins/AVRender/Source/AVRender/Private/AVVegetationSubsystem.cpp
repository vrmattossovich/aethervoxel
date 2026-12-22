// Copyright AetherVoxel. All rights reserved.

#include "AVVegetationSubsystem.h"
#include "AVRenderSettings.h"
#include "AVWeatherSubsystem.h"
#include "AVVegetationLibrary.h"

#include "AVCoreConversions.h"
#include "AVCoreModule.h"
#include "Debug/AVDebugSubsystem.h"
#include "Debug/AVStats.h"
#include "Frames/AVFrameSubsystem.h"
#include "Services/AVServiceRegistry.h"

#include "Components/HierarchicalInstancedStaticMeshComponent.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Camera/PlayerCameraManager.h"
#include "Engine/CollisionProfile.h"
#include "Engine/Engine.h"
#include "Engine/GameViewportClient.h"
#include "GameFramework/PlayerController.h"
#include "UnrealClient.h"
#include "HighResScreenshot.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "HAL/IConsoleManager.h"
#include "HAL/PlatformProcess.h"
#include "HAL/PlatformTime.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Materials/MaterialParameterCollection.h"
#include "Materials/MaterialParameterCollectionInstance.h"
#include "Misc/PackageName.h"
#include "Misc/Paths.h"
#include "Tasks/Task.h"

DECLARE_CYCLE_STAT(TEXT("Vegetation adopt"), STAT_AV_VegetationAdopt, STATGROUP_AetherVoxel);
DECLARE_CYCLE_STAT(TEXT("Vegetation scatter job"), STAT_AV_VegetationJob, STATGROUP_AetherVoxel);
DECLARE_DWORD_COUNTER_STAT(TEXT("Vegetation instances"), STAT_AV_VegetationInstances, STATGROUP_AetherVoxel);

static TAutoConsoleVariable<bool> CVarVegEnable(TEXT("AV.Vegetation.Enable"), true, TEXT("Scatter biome vegetation on terrain chunks."));
static TAutoConsoleVariable<bool> CVarVegLocalLibrary(TEXT("AV.Vegetation.UseLocalLibrary"), true,
	TEXT("Use the machine-local third-party vegetation library when it exists (read when a body's vegetation is resolved)."));
static TAutoConsoleVariable<int32> CVarVegMaxJobs(TEXT("AV.Vegetation.MaxJobs"), 8, TEXT("Scatter jobs in flight at once."));
static TAutoConsoleVariable<int32> CVarVegFrameBudget(TEXT("AV.Vegetation.InstancesPerFrame"), 40000,
	TEXT("Instances added to components per frame (at least one chunk is always adopted)."));
static TAutoConsoleVariable<float> CVarWindDistance(TEXT("AV.Vegetation.WindDistance"), 60.0f,
	TEXT("Vegetation sways in the weather wind within this distance (m); 0 = never (WPO off)."));
static TAutoConsoleVariable<float> CVarVegDensity(TEXT("AV.Vegetation.CullScale"), 1.0f,
	TEXT("Multiplies every cull distance (lower on weak GPUs)."));
static TAutoConsoleVariable<int32> CVarVegCollisionLod(TEXT("AV.Vegetation.CollisionMaxLod"), 1,
	TEXT("Coarsest chunk LOD whose trees and rocks get collision."));
static TAutoConsoleVariable<float> CVarVegThinning(TEXT("AV.Vegetation.Thinning"), 0.35f,
	TEXT("Fraction of instances kept per LOD step past each kind's full-density LOD (1 = no thinning). ")
	TEXT("Distant chunks are coarse, so they keep fewer, slightly larger trees (0.35: same look as 0.5 on the ground, 2 km view 58 -> 80 fps on Kanpeki)."));
static TAutoConsoleVariable<int32> CVarVegShadowLod(TEXT("AV.Vegetation.ShadowMaxLod"), 4,
	TEXT("Coarsest chunk LOD whose vegetation casts shadows (distant forests are shaded by the terrain's AO and the sky)."));
static TAutoConsoleVariable<int32> CVarVegRayTracing(TEXT("AV.Vegetation.RayTracing"), 2,
	TEXT("Which vegetation enters the ray-tracing scene (Lumen GI and reflections): 0 none, 1 shadow casters out to ")
	TEXT("AV.Vegetation.ShadowMaxLod, 2 every shadow caster (default). 1 halves the ray tracing instances in a dense ")
	TEXT("forest but, measured on the test PC, did not change the frame time: the render thread is bound by InitViews."));
static TAutoConsoleVariable<int32> CVarVegClusterChunks(TEXT("AV.Vegetation.ClusterChunks"), 4,
	TEXT("Chunks per side of one vegetation cluster (one instanced component per mesh per cluster). Larger = fewer components ")
	TEXT("(the render thread's InitViews pays per component) but each streaming change rebuilds more instances."));
static TAutoConsoleVariable<int32> CVarVegClusterChunksLod0(TEXT("AV.Vegetation.ClusterChunksLod0"), -1,
	TEXT("Chunks per side of a cluster at chunk LOD 0 only (the ring round the camera). -1 = AV.Vegetation.ClusterChunks. Smaller\n")
	TEXT("clusters let the shadow sway ring (AV.Vegetation.ShadowCache 2) freeze more of the near forest, for more components."));
static TAutoConsoleVariable<int32> CVarVegClusterGrowLod(TEXT("AV.Vegetation.ClusterGrowLod"), -1,
	TEXT("Past this chunk LOD the cluster side doubles per LOD, up to 8x. -1 = never (default). On Kanpeki with a dense pack, 2 cut ")
	TEXT("components 2404 -> 1766 but saved only ~0.5 ms and its bigger cluster rebuilds raised flight p95 22.8 -> 30.3 ms."));
static TAutoConsoleVariable<int32> CVarVegInstancer(TEXT("AV.Vegetation.Instancer"), 2,
	TEXT("Instanced component type: 0 HISM for every mesh (CPU cluster tree, the old behaviour), 1 ISM for every mesh, ")
	TEXT("2 ISM for Nanite meshes and HISM for the rest (default). Nanite does its own per-cluster culling and LOD on the GPU, ")
	TEXT("so a HISM tree only adds render-thread work there; non-Nanite meshes keep HISM for per-instance LOD."));
// GPU levers for dense foliage (all applied live to every displayed component, so one run can price each).
static TAutoConsoleVariable<int32> CVarVegShadowCache(TEXT("AV.Vegetation.ShadowCache"), 2,
	TEXT("How swaying (WPO) foliage treats cached virtual shadow map pages. A component with a WPO material re-renders its\n")
	TEXT("cached pages every frame under the engine default, whether or not it is near enough to sway.\n")
	TEXT("0 engine default everywhere. 1 rigid everywhere: shadows stop swaying (-3.0 ms GPU on Kanpeki, dense local forest).\n")
	TEXT("2 (default) ring: components within AV.Vegetation.ShadowSwayDistance of the camera keep swaying shadows, the rest are rigid."));
static TAutoConsoleVariable<float> CVarVegShadowSwayDistance(TEXT("AV.Vegetation.ShadowSwayDistance"), 25.0f,
	TEXT("With AV.Vegetation.ShadowCache 2: components whose bounds come within this distance (m) of the camera keep swaying shadows."));
static TAutoConsoleVariable<int32> CVarVegTreeFullDensityLod(TEXT("AV.Vegetation.TreeFullDensityLod"), 3,
	TEXT("Finest chunk LOD at which trees thin nothing; past it each LOD keeps AV.Vegetation.Thinning of them. Changing it re-scatters."));
static TAutoConsoleVariable<float> CVarVegHoldSeconds(TEXT("AV.Vegetation.HoldSeconds"), 1.5f,
	TEXT("Longest time a replaced chunk keeps its vegetation while the new chunks scatter."));

namespace
{
	FAutoConsoleCommandWithWorld GVegSwayCmd(TEXT("AV.Vegetation.SwayCheck"),
		TEXT("Strong-wind shadow sway check at the current (still, sunlit) view: frame-to-frame image change near, mid and far for\n")
		TEXT("no sway, ShadowCache 0, 1 and 2. Hide the HUD first. Results in the log (\"AV sway\")."),
		FConsoleCommandWithWorldDelegate::CreateLambda([](UWorld* World)
		{
			if (UAVVegetationSubsystem* V = World ? World->GetSubsystem<UAVVegetationSubsystem>() : nullptr)
			{
				V->StartSwayCheck();
			}
		}));

	/** Sets a console variable and returns its previous value ("" when it does not exist). */
	FString SetCVarSaved(const TCHAR* Name, const FString& Value)
	{
		if (IConsoleVariable* V = IConsoleManager::Get().FindConsoleVariable(Name))
		{
			const FString Old = V->GetString();
			V->Set(*Value, ECVF_SetByConsole);
			return Old;
		}
		return FString();
	}

	FAutoConsoleCommandWithWorld GVegReportCmd(TEXT("AV.Vegetation.Report"),
		TEXT("Log every vegetation mesh slot: instances, components, Nanite, shadow and cull, largest first."),
		FConsoleCommandWithWorldDelegate::CreateLambda([](UWorld* World)
		{
			if (const UAVVegetationSubsystem* V = World ? World->GetSubsystem<UAVVegetationSubsystem>() : nullptr)
			{
				V->Report();
			}
		}));

	/** Per-kind defaults: placeholder size (m), cull distance (m), collision. */
	struct FKindDefaults
	{
		const TCHAR* Shape;
		FVector3f Size;
		float Cull;
		bool bCollision;
		FLinearColor Colour;
	};

	const FKindDefaults& KindDefaults(EAVVegetationKind K)
	{
		static const FKindDefaults Table[] = {
			/* Tree    */ {TEXT("/Engine/BasicShapes/Cone.Cone"), {3.5f, 3.5f, 11.0f}, 5000.0f, true, FLinearColor(0.05f, 0.22f, 0.06f)},
			/* Shrub   */ {TEXT("/Engine/BasicShapes/Sphere.Sphere"), {1.6f, 1.6f, 1.2f}, 300.0f, false, FLinearColor(0.10f, 0.28f, 0.08f)},
			/* Grass   */ {TEXT("/Engine/BasicShapes/Cone.Cone"), {0.25f, 0.25f, 0.6f}, 90.0f, false, FLinearColor(0.20f, 0.42f, 0.10f)},
			/* Flower  */ {TEXT("/Engine/BasicShapes/Sphere.Sphere"), {0.25f, 0.25f, 0.35f}, 90.0f, false, FLinearColor(0.75f, 0.55f, 0.15f)},
			/* Fungus  */ {TEXT("/Engine/BasicShapes/Sphere.Sphere"), {0.5f, 0.5f, 0.35f}, 150.0f, false, FLinearColor(0.55f, 0.35f, 0.25f)},
			/* Cactus  */ {TEXT("/Engine/BasicShapes/Cylinder.Cylinder"), {0.6f, 0.6f, 3.2f}, 800.0f, true, FLinearColor(0.18f, 0.38f, 0.16f)},
			/* Rock    */ {TEXT("/Engine/BasicShapes/Sphere.Sphere"), {1.8f, 1.5f, 1.0f}, 1200.0f, true, FLinearColor(0.32f, 0.30f, 0.28f)},
			/* Crystal */ {TEXT("/Engine/BasicShapes/Cone.Cone"), {0.6f, 0.6f, 2.0f}, 800.0f, true, FLinearColor(0.40f, 0.60f, 0.85f)},
			/* Coral   */ {TEXT("/Engine/BasicShapes/Sphere.Sphere"), {1.0f, 1.0f, 0.8f}, 200.0f, false, FLinearColor(0.85f, 0.35f, 0.30f)},
			/* Kelp    */ {TEXT("/Engine/BasicShapes/Cylinder.Cylinder"), {0.25f, 0.25f, 4.0f}, 200.0f, false, FLinearColor(0.12f, 0.25f, 0.08f)},
		};
		const int32 I = FMath::Clamp(int32(K), 0, int32(UE_ARRAY_COUNT(Table)) - 1);
		return Table[I];
	}

	/** Finest LOD that thins nothing: past it each step keeps AV.Vegetation.Thinning of the rest. */
	int32 FullDensityLod(EAVVegetationKind K)
	{
		switch (K)
		{
		case EAVVegetationKind::Tree: return FMath::Max(0, CVarVegTreeFullDensityLod.GetValueOnGameThread());
		case EAVVegetationKind::Rock:
		case EAVVegetationKind::Cactus:
		case EAVVegetationKind::Crystal: return 2;
		case EAVVegetationKind::Grass:
		case EAVVegetationKind::Flower: return 0;
		default: return 1;
		}
	}

	/** Nanite copy of an engine shape made by av_setup_environment.py, else the engine shape. */
	UStaticMesh* LoadPlaceholderShape(const TCHAR* EnginePath)
	{
		FString Path(EnginePath), Package, Name;
		if (!Path.Split(TEXT("."), &Package, &Name, ESearchCase::CaseSensitive, ESearchDir::FromEnd))
		{
			Name = FPaths::GetBaseFilename(Path);
		}
		const FString Game = FString::Printf(TEXT("/Game/AVRender/Vegetation/SM_AVPlaceholder_%s.SM_AVPlaceholder_%s"), *Name, *Name);
		if (UStaticMesh* M = LoadObject<UStaticMesh>(nullptr, *Game, nullptr, LOAD_NoWarn | LOAD_Quiet))
		{
			return M;
		}
		return LoadObject<UStaticMesh>(nullptr, EnginePath);
	}

	uint32 HashPosition(const FVector3d& P)
	{
		// Millimetre-quantised position: deterministic variant choice per instance.
		const int64 X = FMath::RoundToInt64(P.X * 1000.0), Y = FMath::RoundToInt64(P.Y * 1000.0), Z = FMath::RoundToInt64(P.Z * 1000.0);
		uint64 H = uint64(X) * 0x9E3779B97F4A7C15ull ^ uint64(Y) * 0xC2B2AE3D27D4EB4Full ^ uint64(Z) * 0x165667B19E3779F9ull;
		H ^= H >> 31;
		H *= 0xBF58476D1CE4E5B9ull;
		H ^= H >> 29;
		return uint32(H);
	}

	FVector3d ChunkAnchor(const FAVTerrainChunkInfo& C)
	{
		FVector3d D = C.Corners[0] + C.Corners[1] + C.Corners[2] + C.Corners[3];
		D.Normalize();
		return D * C.MinRadius;
	}

	void RunScatterJob(TSharedPtr<FAVVegetationJobContext, ESPMode::ThreadSafe> Ctx, const IAVPlanetSurface* Surface, FAVTerrainChunkInfo Chunk, uint32 Epoch)
	{
		ON_SCOPE_EXIT { Ctx->InFlight.fetch_sub(1); };
		if (Ctx->Epoch.load() != Epoch)
		{
			return;
		}
		SCOPE_CYCLE_COUNTER(STAT_AV_VegetationJob);
		const double T0 = FPlatformTime::Seconds();
		TSharedPtr<FAVVegetationJobResult> R = MakeShared<FAVVegetationJobResult>();
		R->Key = Chunk.Key;
		R->Epoch = Epoch;
		R->Lod = Chunk.Lod;
		R->Anchor = ChunkAnchor(Chunk);
		TArray<FAVScatterInstance> All;
		Surface->ScatterVegetation(Chunk.Corners, Chunk.Lod, All);
		// Chunks stack radially over one corner quad: keep what stands inside this chunk's span.
		const double R0 = Chunk.MinRadius * Chunk.MinRadius, R1 = Chunk.MaxRadius * Chunk.MaxRadius;
		R->Instances.Reserve(All.Num());
		for (const FAVScatterInstance& I : All)
		{
			const double Rsq = I.Position.SquaredLength();
			if (Rsq >= R0 && Rsq < R1)
			{
				R->Instances.Add(I);
			}
		}
		R->Milliseconds = (FPlatformTime::Seconds() - T0) * 1000.0;
		Ctx->Results.Enqueue(MoveTemp(R));
	}
} // namespace

bool UAVVegetationSubsystem::DoesSupportWorldType(const EWorldType::Type WorldType) const
{
	return WorldType == EWorldType::Game || WorldType == EWorldType::PIE;
}

TStatId UAVVegetationSubsystem::GetStatId() const
{
	RETURN_QUICK_DECLARE_CYCLE_STAT(UAVVegetationSubsystem, STATGROUP_Tickables);
}

void UAVVegetationSubsystem::Initialize(FSubsystemCollectionBase& Collection)
{
	Super::Initialize(Collection);
	Collection.InitializeDependency<UAVFrameSubsystem>();
	Collection.InitializeDependency<UAVServiceRegistry>();
	Collection.InitializeDependency<UAVEventBus>();
	Collection.InitializeDependency<UAVDebugSubsystem>();
	Jobs = MakeShared<FAVVegetationJobContext, ESPMode::ThreadSafe>();
}

void UAVVegetationSubsystem::OnWorldBeginPlay(UWorld& InWorld)
{
	Super::OnWorldBeginPlay(InWorld);
	if (UAVEventBus* Bus = UAVEventBus::Get(this))
	{
		ChunksHandle = Bus->Subscribe<FAVTerrainChunksChangedEvent>([this](const FAVTerrainChunksChangedEvent& E) { OnChunksChanged(E); });
		HandoffHandle = Bus->Subscribe<FAVFrameHandoffEvent>([this](const FAVFrameHandoffEvent&) { bResetRequested = true; });
		ServiceHandle = Bus->Subscribe<FAVServiceChangedEvent>([this](const FAVServiceChangedEvent& E)
		{
			if (E.Interface == UAVPlanetSurface::StaticClass())
			{
				bResetRequested = true;
			}
		});
	}
	if (UAVDebugSubsystem* Debug = InWorld.GetSubsystem<UAVDebugSubsystem>())
	{
		OverlayHandle = Debug->OnCollectOverlayLines.AddUObject(this, &UAVVegetationSubsystem::CollectOverlay);
	}
	FActorSpawnParameters Params;
	Params.Name = TEXT("AV_Vegetation");
	Params.ObjectFlags |= RF_Transient;
	VegetationActor = InWorld.SpawnActor<AActor>(AActor::StaticClass(), FTransform::Identity, Params);
	if (VegetationActor)
	{
		USceneComponent* Root = NewObject<USceneComponent>(VegetationActor, TEXT("Root"));
		VegetationActor->SetRootComponent(Root);
		Root->RegisterComponent();
	}
}

void UAVVegetationSubsystem::Deinitialize()
{
	CancelJobs();
	if (UAVEventBus* Bus = UAVEventBus::Get(this))
	{
		Bus->Unsubscribe(ChunksHandle);
		Bus->Unsubscribe(HandoffHandle);
		Bus->Unsubscribe(ServiceHandle);
	}
	if (UAVDebugSubsystem* Debug = GetWorld() ? GetWorld()->GetSubsystem<UAVDebugSubsystem>() : nullptr)
	{
		Debug->OnCollectOverlayLines.Remove(OverlayHandle);
	}
	Super::Deinitialize();
}

void UAVVegetationSubsystem::CancelJobs()
{
	if (!Jobs.IsValid())
	{
		return;
	}
	// Jobs read the surface through a raw pointer: wait for the running ones before it may go.
	// Queued jobs see the new epoch and return at once, so this is at most one scatter per worker.
	Jobs->Epoch.fetch_add(1);
	while (Jobs->InFlight.load() > 0)
	{
		FPlatformProcess::YieldThread();
	}
	TSharedPtr<FAVVegetationJobResult> Drop;
	while (Jobs->Results.Dequeue(Drop))
	{
	}
	Launched.Reset();
	ReadyToBuild.Reset();
}

void UAVVegetationSubsystem::OnChunksChanged(const FAVTerrainChunksChangedEvent& E)
{
	if (E.bReset || E.BodyId != WantedBody)
	{
		// New body or full restream: everything displayed so far is gone.
		Wanted.Reset();
		PendingLaunch.Reset();
		WantedBody = E.BodyId;
		bResetRequested = true;
		if (E.bReset)
		{
			return;
		}
	}

	TSet<uint64> Removed;
	Removed.Append(E.Removed);
	TSet<uint64> Kept;
	for (const FAVTerrainChunkInfo& C : E.Added)
	{
		if (Removed.Contains(C.Key))
		{
			Kept.Add(C.Key); // re-meshed in place (an edit): same chunk, same vegetation
		}
	}

	FDeferredRemoval Group;
	for (const FAVTerrainChunkInfo& C : E.Added)
	{
		if (Kept.Contains(C.Key))
		{
			continue;
		}
		Wanted.Add(C.Key, C);
		if (!Chunks.Contains(C.Key) && !Launched.Contains(C.Key))
		{
			PendingLaunch.Add(C.Key); // duplicates are skipped at launch (Launched/Chunks checks)
		}
		if (MaxScatterLod >= 0 && C.Lod <= MaxScatterLod && !Chunks.Contains(C.Key))
		{
			Group.WaitingFor.Add(C.Key);
		}
	}
	for (uint64 Key : E.Removed)
	{
		if (Kept.Contains(Key))
		{
			continue;
		}
		Wanted.Remove(Key);
		PendingLaunch.RemoveSwap(Key, EAllowShrinking::No);
		for (FDeferredRemoval& D : Deferred)
		{
			D.WaitingFor.Remove(Key); // a chunk that is itself gone can no longer be waited for
		}
		if (Chunks.Contains(Key))
		{
			Group.Keys.Add(Key);
		}
	}
	if (!Group.Keys.IsEmpty())
	{
		if (Group.WaitingFor.IsEmpty())
		{
			for (uint64 Key : Group.Keys)
			{
				ReleaseChunk(Key);
			}
		}
		else
		{
			Group.Deadline = FPlatformTime::Seconds() + CVarVegHoldSeconds.GetValueOnGameThread();
			Deferred.Add(MoveTemp(Group));
		}
	}
}

void UAVVegetationSubsystem::ResetBody()
{
	bResetRequested = false;
	CancelJobs();
	ProcessDeferredRemovals(true);
	TArray<uint64> Keys;
	Chunks.GetKeys(Keys);
	for (uint64 Key : Keys)
	{
		ReleaseChunk(Key);
	}
	Chunks.Reset();
	for (TPair<uint64, FCluster>& C : Clusters)
	{
		for (TPair<int32, TObjectPtr<UInstancedStaticMeshComponent>>& P : C.Value.Components)
		{
			ReleaseComponent(P.Value);
		}
	}
	Clusters.Reset();
	DirtyClusters.Reset();
	Deferred.Reset();
	SlotMeshes.Reset();
	LoadedMeshes.Reset();
	PackWind = nullptr;
	PackSnow = nullptr;
	Visuals.Reset();
	NumSlots = 0;
	MaxScatterLod = -1;
	Surface = nullptr;
	SurfaceObject = nullptr;

	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	ActiveBody = Frames ? Frames->GetActiveFrameId() : NAME_None;
	UObject* Obj = Registry ? Registry->GetRaw(UAVPlanetSurface::StaticClass(), ActiveBody) : nullptr;
	const IAVPlanetSurface* S = Cast<IAVPlanetSurface>(Obj);
	if (S && S->HasSolidSurface())
	{
		SurfaceObject = Obj;
		Surface = S;
		ResolveVisuals();
	}

	// Everything still displayed scatters again (finest first).
	PendingLaunch.Reset();
	if (WantedBody == ActiveBody)
	{
		Wanted.GetKeys(PendingLaunch);
	}
}

namespace
{
	/** A binding whose meshes all load; a local binding with missing meshes falls through. */
	bool BindingLoads(const FAVVegetationBinding* B)
	{
		if (!B)
		{
			return false;
		}
		for (const TSoftObjectPtr<UStaticMesh>& M : B->Meshes)
		{
			if (!M.IsNull() && FPackageName::DoesPackageExist(M.ToSoftObjectPath().GetLongPackageName()))
			{
				return true;
			}
		}
		return false;
	}

	/** Local library by name, then shared by name, then local by kind, then shared by kind. */
	const FAVVegetationBinding* FindBinding(const UAVVegetationLibrary* Local, const UAVVegetationLibrary* Shared, FName TypeName, EAVVegetationKind Kind)
	{
		const FAVVegetationBinding* L = Local ? Local->Find(TypeName, Kind) : nullptr;
		const FAVVegetationBinding* S = Shared ? Shared->Find(TypeName, Kind) : nullptr;
		const bool bLocalOk = BindingLoads(L);
		const bool bSharedOk = BindingLoads(S);
		if (bLocalOk && !L->TypeName.IsNone())
		{
			return L;
		}
		if (bSharedOk && !S->TypeName.IsNone())
		{
			return S;
		}
		// Nothing loads: the shared binding (as before the local library) still sets the placeholder's
		// cull, shadow and collision.
		return bLocalOk ? L : S;
	}
}

void UAVVegetationSubsystem::ResolveVisuals()
{
	const TConstArrayView<FAVVegetationType> Types = Surface->GetVegetationTypes();
	const UAVRenderSettings* Settings = GetDefault<UAVRenderSettings>();
	const UAVVegetationLibrary* Library = Settings->VegetationLibrary.LoadSynchronous();
	if (!Library)
	{
		UE_LOG(LogAetherVoxel, Warning, TEXT("AVRender: vegetation library '%s' missing (run Tools/Editor/av_bind_vegetation.py)%s."),
			*Settings->VegetationLibrary.ToString(), Settings->bUsePlaceholderMeshes ? TEXT("; using placeholder shapes") : TEXT(""));
	}
	// Machine-local third-party bindings (never in the repo): only touched when the package exists,
	// so public builds log nothing and behave exactly as before.
	const UAVVegetationLibrary* LocalLibrary = nullptr;
	if (CVarVegLocalLibrary.GetValueOnGameThread() && !Settings->LocalVegetationLibrary.IsNull() && FPackageName::DoesPackageExist(Settings->LocalVegetationLibrary.ToSoftObjectPath().GetLongPackageName()))
	{
		LocalLibrary = Settings->LocalVegetationLibrary.LoadSynchronous();
		if (LocalLibrary)
		{
			UE_LOG(LogAetherVoxel, Log, TEXT("AVRender: local vegetation library '%s' in use."), *Settings->LocalVegetationLibrary.ToString());
		}
	}
	// Pack wind/snow bridge: the local library's if it names a collection, else the shared one's.
	PackWind = nullptr;
	PackSnow = nullptr;
	PackParams = FAVPackParameters();
	for (const UAVVegetationLibrary* L : {LocalLibrary, Library})
	{
		if (L && (!L->PackParameters.WindCollection.IsNull() || !L->PackParameters.SnowCollection.IsNull()))
		{
			PackParams = L->PackParameters;
			PackWind = PackParams.WindCollection.LoadSynchronous();
			PackSnow = PackParams.SnowCollection.LoadSynchronous();
			break;
		}
	}
	// Tinted stand-in (av_setup_environment.py flags it for instanced meshes); the engine's basic
	// shape material works in the editor but is not flagged for instancing in cooked builds.
	UMaterialInterface* BasicShape = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/AVRender/Materials/M_AVVegetationPlaceholder.M_AVVegetationPlaceholder"), nullptr, LOAD_NoWarn | LOAD_Quiet);
	if (!BasicShape)
	{
		BasicShape = LoadObject<UMaterialInterface>(nullptr, TEXT("/Engine/BasicShapes/BasicShapeMaterial.BasicShapeMaterial"));
	}

	Visuals.SetNum(Types.Num());
	NumSlots = 0;
	MaxScatterLod = -1;
	int32 Placeholders = 0;
	TArray<FString> PlaceholderNames;
	for (int32 T = 0; T < Types.Num(); ++T)
	{
		const FAVVegetationType& Type = Types[T];
		const FKindDefaults& Def = KindDefaults(Type.Kind);
		FTypeVisual& V = Visuals[T];
		V.CullDistance = Def.Cull;
		V.bCollision = Def.bCollision;
		// Ground cover casts no shadow by default: thousands of tiny casters cost VSM pages for
		// contact detail that screen-space shadows already give.
		V.bCastShadow = Type.Kind != EAVVegetationKind::Grass && Type.Kind != EAVVegetationKind::Flower && Type.Kind != EAVVegetationKind::Fungus;

		if (UStaticMesh* Own = Type.Mesh.LoadSynchronous())
		{
			V.Meshes.Add(Own);
		}
		else if (const FAVVegetationBinding* B = FindBinding(LocalLibrary, Library, Type.Name, Type.Kind))
		{
			for (const TSoftObjectPtr<UStaticMesh>& M : B->Meshes)
			{
				if (UStaticMesh* Loaded = M.LoadSynchronous())
				{
					V.Meshes.Add(Loaded);
				}
			}
			V.ScaleMultiplier = B->ScaleMultiplier;
			V.CullDistance = B->CullDistance > 0.0f ? B->CullDistance : Def.Cull;
			V.bCastShadow = B->bCastShadow;
			V.bCollision = B->bCollision;
			V.SinkDepth = B->SinkDepth;
		}
		if (V.Meshes.IsEmpty() && Settings->bUsePlaceholderMeshes)
		{
			if (UStaticMesh* Shape = LoadPlaceholderShape(Def.Shape))
			{
				V.Meshes.Add(Shape);
				V.PlaceholderSize = Def.Size;
				V.PivotLift = 0.5f * Def.Size.Z; // engine basic shapes pivot at their centre
				V.SinkDepth = 0.05f * Def.Size.Z;
				if (BasicShape && VegetationActor)
				{
					UMaterialInstanceDynamic* MID = UMaterialInstanceDynamic::Create(BasicShape, VegetationActor);
					MID->SetVectorParameterValue(TEXT("Color"), Def.Colour);
					PlaceholderMaterials.Add(MID);
					V.OverrideMaterial = MID;
				}
				++Placeholders;
				PlaceholderNames.Add(Type.Name.ToString());
			}
		}
		V.FirstSlot = NumSlots;
		NumSlots += V.Meshes.Num();
		for (UStaticMesh* M : V.Meshes)
		{
			SlotMeshes.Emplace(M, T);
			LoadedMeshes.Add(M);
		}
		if (!V.Meshes.IsEmpty())
		{
			MaxScatterLod = FMath::Max(MaxScatterLod, Type.MaxLod);
		}
	}
	int32 NaniteSlots = 0;
	for (const TPair<UStaticMesh*, int32>& Slot : SlotMeshes)
	{
		NaniteSlots += (Slot.Key && Slot.Key->HasValidNaniteData()) ? 1 : 0;
	}
	UE_LOG(LogAetherVoxel, Log, TEXT("AVRender: body %s has %d vegetation types (%d placeholders) in %d mesh slots (%d Nanite), scattered up to LOD %d."),
		*ActiveBody.ToString(), Types.Num(), Placeholders, SlotMeshes.Num(), NaniteSlots, MaxScatterLod);
	if (Placeholders > 0)
	{
		UE_LOG(LogAetherVoxel, Verbose, TEXT("AVRender: placeholder shapes for: %s"), *FString::Join(PlaceholderNames, TEXT(", ")));
	}
}

void UAVVegetationSubsystem::UpdatePackParameters()
{
	if (!PackWind && !PackSnow)
	{
		return;
	}
	UWorld* World = GetWorld();
	if (!World)
	{
		return;
	}
	const UAVWeatherSubsystem* Weather = World->GetSubsystem<UAVWeatherSubsystem>();
	const FAVLocalWeather* L = Weather ? &Weather->GetLocal() : nullptr;
	if (PackWind)
	{
		if (UMaterialParameterCollectionInstance* I = World->GetParameterCollectionInstance(PackWind))
		{
			const FVector WindMs = L ? L->WindEngine / AV::MetresToUU : FVector::ZeroVector;
			const float Speed = float(WindMs.Size());
			const float Gust = L ? float(FMath::Clamp(0.15 + L->Cell.Storm * 0.7 + L->Cell.Dust * 0.5, 0.0, 1.0)) : 0.0f;
			if (!PackParams.DirectionParam.IsNone() && WindMs.SizeSquared2D() > 1.0e-4)
			{
				const float Heading = float(FMath::Atan2(WindMs.Y, WindMs.X) / UE_TWO_PI);
				I->SetScalarParameterValue(PackParams.DirectionParam, FMath::Frac(PackParams.DirectionOffset + PackParams.DirectionScale * Heading));
			}
			if (!PackParams.StrengthParam.IsNone())
			{
				I->SetScalarParameterValue(PackParams.StrengthParam, FMath::Clamp(PackParams.StrengthPerMs * Speed * (1.0f + Gust), PackParams.StrengthMin, PackParams.StrengthMax));
			}
			if (!PackParams.SpeedParam.IsNone())
			{
				I->SetScalarParameterValue(PackParams.SpeedParam, PackParams.SpeedBase + PackParams.SpeedPerMs * Speed);
			}
		}
	}
	if (PackSnow && !PackParams.SnowParam.IsNone())
	{
		if (UMaterialParameterCollectionInstance* I = World->GetParameterCollectionInstance(PackSnow))
		{
			const float Cover = L ? L->SnowCover : 0.0f;
			I->SetScalarParameterValue(PackParams.SnowParam, FMath::Clamp(PackParams.SnowBias + PackParams.SnowScale * Cover, 0.0f, 1.0f));
		}
	}
}

void UAVVegetationSubsystem::Tick(float DeltaTime)
{
	Super::Tick(DeltaTime);
	UpdatePackParameters();
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	if (!Frames)
	{
		return;
	}
	if (!CVarVegEnable.GetValueOnGameThread())
	{
		if (!Chunks.IsEmpty() || !Deferred.IsEmpty() || !Clusters.IsEmpty())
		{
			ResetBody();            // drop everything once
			bResetRequested = true; // re-enabling restreams from Wanted
		}
		return;
	}
	if (bResetRequested || Frames->GetActiveFrameId() != ActiveBody)
	{
		ResetBody();
	}
	if (!Surface)
	{
		return;
	}
	if (FMath::Clamp(CVarVegClusterChunks.GetValueOnGameThread(), 1, 64) != AppliedClusterChunks
		|| CVarVegClusterChunksLod0.GetValueOnGameThread() != AppliedClusterChunksLod0
		|| CVarVegClusterGrowLod.GetValueOnGameThread() != AppliedClusterGrowLod
		|| FMath::Clamp(CVarVegInstancer.GetValueOnGameThread(), 0, 2) != AppliedInstancer)
	{
		Recluster();
	}
	if (const uint32 H = RenderSettingsHash(); H != AppliedRenderHash)
	{
		AppliedRenderHash = H;
		ReapplyRenderSettings();
	}
	if (CVarVegTreeFullDensityLod.GetValueOnGameThread() != AppliedTreeFullDensityLod)
	{
		const bool bFirst = AppliedTreeFullDensityLod < 0;
		AppliedTreeFullDensityLod = CVarVegTreeFullDensityLod.GetValueOnGameThread();
		if (!bFirst)
		{
			UE_LOG(LogAetherVoxel, Log, TEXT("AVRender: trees thin past LOD %d now; re-scattering vegetation."), AppliedTreeFullDensityLod);
			bResetRequested = true;
			return;
		}
	}
	UpdateShadowRing();
	TickSwayCheck();
	AdoptResults();
	ProcessDeferredRemovals(false);
	LaunchJobs();
	SET_DWORD_STAT(STAT_AV_VegetationInstances, TotalInstances);
}

void UAVVegetationSubsystem::LaunchJobs()
{
	if (PendingLaunch.IsEmpty() || MaxScatterLod < 0)
	{
		return;
	}
	const int32 MaxJobs = FMath::Max(1, CVarVegMaxJobs.GetValueOnGameThread());
	if (Jobs->InFlight.load() >= MaxJobs)
	{
		return;
	}
	// Finest chunks first: they are the ones next to the camera.
	PendingLaunch.Sort([this](uint64 A, uint64 B)
	{
		const FAVTerrainChunkInfo* CA = Wanted.Find(A);
		const FAVTerrainChunkInfo* CB = Wanted.Find(B);
		return (CA ? CA->Lod : MAX_int32) > (CB ? CB->Lod : MAX_int32); // pop from the back
	});
	const uint32 Epoch = Jobs->Epoch.load();
	while (!PendingLaunch.IsEmpty() && Jobs->InFlight.load() < MaxJobs)
	{
		const uint64 Key = PendingLaunch.Pop(EAllowShrinking::No);
		const FAVTerrainChunkInfo* C = Wanted.Find(Key);
		if (!C || Chunks.Contains(Key) || Launched.Contains(Key))
		{
			continue;
		}
		if (C->Lod > MaxScatterLod)
		{
			continue; // too coarse for any vegetation
		}
		Launched.Add(Key);
		Jobs->InFlight.fetch_add(1);
		UE::Tasks::Launch(UE_SOURCE_LOCATION, [Ctx = Jobs, S = Surface, Chunk = *C, Epoch]()
		{
			RunScatterJob(Ctx, S, Chunk, Epoch);
		}, UE::Tasks::ETaskPriority::BackgroundNormal);
	}
}

void UAVVegetationSubsystem::AdoptResults()
{
	AV_SCOPE_CYCLE(STAT_AV_VegetationAdopt, VegetationAdopt);
	const double T0 = FPlatformTime::Seconds();
	const uint32 Epoch = Jobs->Epoch.load();
	TSharedPtr<FAVVegetationJobResult> R;
	while (Jobs->Results.Dequeue(R))
	{
		if (R->Epoch != Epoch)
		{
			continue;
		}
		Launched.Remove(R->Key);
		LastJobMs = R->Milliseconds;
		if (!Wanted.Contains(R->Key) || Chunks.Contains(R->Key))
		{
			continue; // the chunk went away while it scattered
		}
		ReadyToBuild.Add(R);
	}

	// Build under a per-frame instance budget, finest chunks first.
	ReadyToBuild.Sort([](const TSharedPtr<FAVVegetationJobResult>& A, const TSharedPtr<FAVVegetationJobResult>& B) { return A->Lod < B->Lod; });
	const int32 Budget = FMath::Max(1, CVarVegFrameBudget.GetValueOnGameThread());
	int32 Spent = 0;
	int32 Built = 0;
	for (; Built < ReadyToBuild.Num(); ++Built)
	{
		const FAVVegetationJobResult& Job = *ReadyToBuild[Built];
		if (Built > 0 && Spent + Job.Instances.Num() > Budget)
		{
			break;
		}
		if (Wanted.Contains(Job.Key) && !Chunks.Contains(Job.Key))
		{
			BuildChunk(Job);
			Spent += Job.Instances.Num();
		}
	}
	ReadyToBuild.RemoveAt(0, Built, EAllowShrinking::No);
	RebuildDirtyClusters(Budget);
	if (Built > 0)
	{
		LastAdoptMs = (FPlatformTime::Seconds() - T0) * 1000.0;
	}
}

int32 UAVVegetationSubsystem::ClusterSide(int32 Lod) const
{
	if (Lod == 0 && AppliedClusterChunksLod0 > 0)
	{
		return FMath::Clamp(AppliedClusterChunksLod0, 1, 64);
	}
	const int32 Base = FMath::Clamp(AppliedClusterChunks, 1, 64);
	const int32 Grow = AppliedClusterGrowLod < 0 ? 0 : FMath::Clamp(Lod - AppliedClusterGrowLod, 0, 3);
	return Base << Grow;
}

uint64 UAVVegetationSubsystem::ClusterKeyFor(int32 Lod, const FVector3d& Dir, double ChunkAngle) const
{
	// Cube-face cell of the chunk centre, ClusterSide(Lod) chunk widths wide, per LOD.
	const FVector3d D = Dir.GetSafeNormal();
	const FVector3d A = D.GetAbs();
	int32 Face;
	double U, V;
	if (A.X >= A.Y && A.X >= A.Z) { Face = D.X > 0 ? 0 : 1; U = D.Y / A.X; V = D.Z / A.X; }
	else if (A.Y >= A.Z)          { Face = D.Y > 0 ? 2 : 3; U = D.X / A.Y; V = D.Z / A.Y; }
	else                          { Face = D.Z > 0 ? 4 : 5; U = D.X / A.Z; V = D.Y / A.Z; }
	const double Cell = double(ClusterSide(Lod)) * FMath::Max(ChunkAngle, 1e-7);
	const uint64 I = uint64(FMath::Clamp(FMath::FloorToInt64((U + 1.0) / Cell), int64(0), int64(0xFFFFFF)));
	const uint64 J = uint64(FMath::Clamp(FMath::FloorToInt64((V + 1.0) / Cell), int64(0), int64(0xFFFFFF)));
	return (uint64(Lod & 0xFF) << 56) | (uint64(Face) << 48) | (I << 24) | J;
}

void UAVVegetationSubsystem::Recluster()
{
	const int32 NewInstancer = FMath::Clamp(CVarVegInstancer.GetValueOnGameThread(), 0, 2);
	const bool bInstancerChanged = NewInstancer != AppliedInstancer;
	AppliedClusterChunks = FMath::Clamp(CVarVegClusterChunks.GetValueOnGameThread(), 1, 64);
	AppliedClusterGrowLod = CVarVegClusterGrowLod.GetValueOnGameThread();
	AppliedClusterChunksLod0 = CVarVegClusterChunksLod0.GetValueOnGameThread();
	AppliedInstancer = NewInstancer;
	for (TPair<uint64, FCluster>& C : Clusters)
	{
		for (TPair<int32, TObjectPtr<UInstancedStaticMeshComponent>>& P : C.Value.Components)
		{
			ReleaseComponent(P.Value);
		}
	}
	Clusters.Reset();
	DirtyClusters.Reset();
	if (bInstancerChanged)
	{
		// Pooled components keep their class; free the ones the new mode will not ask for.
		for (TArray<TObjectPtr<UInstancedStaticMeshComponent>>* P : {&PoolIsm, &PoolHism})
		{
			if ((P == &PoolIsm && AppliedInstancer == 0) || (P == &PoolHism && AppliedInstancer == 1))
			{
				for (UInstancedStaticMeshComponent* C : *P)
				{
					if (C)
					{
						C->DestroyComponent();
					}
				}
				P->Reset();
			}
		}
	}
	for (TPair<uint64, FChunkVegetation>& It : Chunks)
	{
		FChunkVegetation& Chunk = It.Value;
		Chunk.Cluster = ClusterKeyFor(Chunk.Lod, Chunk.Dir, Chunk.ChunkAngle);
		FCluster& Cluster = Clusters.FindOrAdd(Chunk.Cluster);
		if (Cluster.Chunks.IsEmpty())
		{
			Cluster.AnchorM = Chunk.AnchorM;
		}
		Cluster.Chunks.Add(It.Key);
		DirtyClusters.Add(Chunk.Cluster);
	}
	UE_LOG(LogAetherVoxel, Log, TEXT("AVRender: vegetation re-clustered (%d chunks per side, grow past LOD %d, instancer %d): %d clusters."),
		AppliedClusterChunks, AppliedClusterGrowLod, AppliedInstancer, Clusters.Num());
}

void UAVVegetationSubsystem::BuildChunk(const FAVVegetationJobResult& R)
{
	const FAVTerrainChunkInfo* Info = Wanted.Find(R.Key);
	if (!Info)
	{
		return;
	}
	FChunkVegetation& Chunk = Chunks.Add(R.Key);
	Chunk.Lod = R.Lod;
	Chunk.Dir = (Info->Corners[0] + Info->Corners[1] + Info->Corners[2] + Info->Corners[3]).GetSafeNormal();
	Chunk.ChunkAngle = (Info->Corners[1] - Info->Corners[0]).Length();
	Chunk.AnchorM = R.Anchor;
	Chunk.Cluster = ClusterKeyFor(Chunk.Lod, Chunk.Dir, Chunk.ChunkAngle);
	const bool bCollisionLod = R.Lod <= CVarVegCollisionLod.GetValueOnGameThread();
	const float Thinning = FMath::Clamp(CVarVegThinning.GetValueOnGameThread(), 0.01f, 1.0f);
	const TConstArrayView<FAVVegetationType> Types = Surface ? Surface->GetVegetationTypes() : TConstArrayView<FAVVegetationType>();

	for (const FAVScatterInstance& I : R.Instances)
	{
		if (!Visuals.IsValidIndex(I.Type))
		{
			continue;
		}
		const FTypeVisual& V = Visuals[I.Type];
		if (V.Meshes.IsEmpty())
		{
			continue;
		}
		const uint32 Hash = HashPosition(I.Position);
		// Distance thinning: a deterministic per-instance draw, so the same trees survive every time.
		const int32 Steps = Types.IsValidIndex(I.Type) ? FMath::Max(0, R.Lod - FullDensityLod(Types[I.Type].Kind)) : 0;
		const float Keep = Steps > 0 ? FMath::Pow(Thinning, float(Steps)) : 1.0f;
		if (Keep < 1.0f && float(Hash >> 8) * (1.0f / 16777216.0f) >= Keep)
		{
			continue;
		}
		const int32 Variant = V.Meshes.Num() > 1 ? int32((Hash * 2654435761u) % uint32(V.Meshes.Num())) : 0;
		const FVector Up(I.Up.X, I.Up.Y, I.Up.Z);
		const FQuat Tilt = FQuat::FindBetweenNormals(FVector::UpVector, Up);
		const FQuat Yaw(FVector::UpVector, double(I.Yaw01) * UE_DOUBLE_TWO_PI);
		// Survivors grow a little so thinned distant forests keep their canopy cover.
		const double S = double(I.Scale) * V.ScaleMultiplier * FMath::Min(1.0 + 0.1 * Steps, 1.3);
		const FVector Scale = FVector(V.PlaceholderSize.X, V.PlaceholderSize.Y, V.PlaceholderSize.Z) * S;
		// Sink so trunks and rocks never float on slopes; lift placeholders off their centre pivot.
		const double Lift = (double(V.PivotLift) - double(V.SinkDepth)) * S;
		const FVector3d PosCm = (I.Position + FVector3d(Up) * Lift) * AV::MetresToUU;
		const int32 Key = (V.FirstSlot + Variant) * 2 + ((V.bCollision && bCollisionLod) ? 1 : 0);
		Chunk.Transforms.FindOrAdd(Key).Emplace(Tilt * Yaw, PosCm, Scale);
		++Chunk.Instances;
	}
	TotalInstances += Chunk.Instances;

	FCluster& Cluster = Clusters.FindOrAdd(Chunk.Cluster);
	if (Cluster.Chunks.IsEmpty())
	{
		Cluster.AnchorM = R.Anchor;
	}
	Cluster.Chunks.Add(R.Key);
	DirtyClusters.Add(Chunk.Cluster);

	for (FDeferredRemoval& D : Deferred)
	{
		D.WaitingFor.Remove(R.Key);
	}
}

void UAVVegetationSubsystem::RebuildDirtyClusters(int32 InstanceBudget)
{
	int32 Spent = 0;
	for (auto It = DirtyClusters.CreateIterator(); It; ++It)
	{
		const uint64 Key = *It;
		FCluster* Cluster = Clusters.Find(Key);
		if (Cluster)
		{
			int32 Cost = 0;
			for (uint64 C : Cluster->Chunks)
			{
				if (const FChunkVegetation* V = Chunks.Find(C))
				{
					Cost += V->Instances;
				}
			}
			if (Spent > 0 && Spent + Cost > InstanceBudget)
			{
				continue;
			}
			Spent += Cost;
			RebuildCluster(Key, *Cluster);
			if (Cluster->Chunks.IsEmpty())
			{
				Clusters.Remove(Key);
			}
		}
		It.RemoveCurrent();
	}
}

void UAVVegetationSubsystem::RebuildCluster(uint64 ClusterKey, FCluster& Cluster)
{
	// Gather every chunk's transforms by component key, relative to the cluster anchor.
	const FVector3d AnchorCm = Cluster.AnchorM * AV::MetresToUU;
	TMap<int32, TArray<FTransform>> ByKey;
	int32 Instances = 0;
	for (uint64 C : Cluster.Chunks)
	{
		const FChunkVegetation* V = Chunks.Find(C);
		if (!V)
		{
			continue;
		}
		for (const TPair<int32, TArray<FTransform>>& P : V->Transforms)
		{
			TArray<FTransform>& Out = ByKey.FindOrAdd(P.Key);
			Out.Reserve(Out.Num() + P.Value.Num());
			for (const FTransform& T : P.Value)
			{
				FTransform L = T;
				L.SetTranslation(T.GetTranslation() - AnchorCm);
				Out.Add(L);
			}
			Instances += P.Value.Num();
		}
	}

	// Components whose key vanished go back to the pool.
	for (auto It = Cluster.Components.CreateIterator(); It; ++It)
	{
		if (!ByKey.Contains(It.Key()))
		{
			ReleaseComponent(It.Value());
			It.RemoveCurrent();
		}
	}

	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const FVector AnchorUU = Frames ? Frames->FrameLocalToEngine(AV::DVec3{Cluster.AnchorM.X, Cluster.AnchorM.Y, Cluster.AnchorM.Z}) : FVector(AnchorCm);
	for (TPair<int32, TArray<FTransform>>& P : ByKey)
	{
		const int32 Slot = P.Key / 2;
		if (!SlotMeshes.IsValidIndex(Slot) || !Visuals.IsValidIndex(SlotMeshes[Slot].Value))
		{
			continue;
		}
		TObjectPtr<UInstancedStaticMeshComponent>* Existing = Cluster.Components.Find(P.Key);
		UInstancedStaticMeshComponent* C = Existing ? Existing->Get() : nullptr;
		if (C)
		{
			C->ClearInstances();
		}
		else
		{
			const int32 ClusterLod = int32(ClusterKey >> 56);
			C = AcquireComponent(Visuals[SlotMeshes[Slot].Value], SlotMeshes[Slot].Key, (P.Key & 1) != 0, ClusterLod);
			if (!C)
			{
				continue;
			}
			Cluster.Components.Add(P.Key, C);
		}
		C->SetWorldLocation(AnchorUU);
		C->AddInstances(P.Value, /*bShouldReturnIndices*/ false, /*bWorldSpace*/ false, /*bUpdateNavigation*/ false);
		C->SetVisibility(true);
	}
	Cluster.Instances = Instances;
}

void UAVVegetationSubsystem::StartSwayCheck()
{
	if (SwayStep >= 0)
	{
		return;
	}
	SwaySteps.Reset();
	SwaySteps.Add({TEXT("no sway (WindDistance 0)"), {{TEXT("AV.Vegetation.WindDistance"), TEXT("0")}}});
	SwaySteps.Add({TEXT("ShadowCache 0 (engine default)"), {{TEXT("AV.Vegetation.ShadowCache"), TEXT("0")}}});
	SwaySteps.Add({TEXT("ShadowCache 1 (rigid)"), {{TEXT("AV.Vegetation.ShadowCache"), TEXT("1")}}});
	SwaySteps.Add({TEXT("ShadowCache 2 (ring)"), {{TEXT("AV.Vegetation.ShadowCache"), TEXT("2")}}});
	SwayGlobals.Reset();
	SwayGlobals.Emplace(TEXT("AV.Weather.ForceStorm"), SetCVarSaved(TEXT("AV.Weather.ForceStorm"), TEXT("1")));
	SwayGlobals.Emplace(TEXT("AV.Weather.Wind"), SetCVarSaved(TEXT("AV.Weather.Wind"), TEXT("2")));
	SwayStep = 0;
	SwayPhase = 0;
	SwayResults.Reset();
	if (GEngine && GEngine->GameViewport && !SwayCaptureHandle.IsValid())
	{
		TWeakObjectPtr<UAVVegetationSubsystem> Weak(this);
		SwayCaptureHandle = GEngine->GameViewport->OnScreenshotCaptured().AddLambda([Weak](int32 W, int32 Hh, const TArray<FColor>& Colors)
		{
			if (UAVVegetationSubsystem* Self = Weak.Get(); Self && Self->bSwayCapturePending)
			{
				Self->bSwayCapturePending = false;
				Self->SwayCapture = Colors;
				Self->SwayCaptureSize = FIntPoint(W, Hh);
				Self->SwayCaptureFrame = GFrameCounter;
				Self->SwayCaptureSecondsA = Self->SwayCaptureSeconds;
				Self->SwayCaptureSeconds = FPlatformTime::Seconds();
			}
		});
	}
	if (!SwayCaptureHandle.IsValid())
	{
		UE_LOG(LogAetherVoxel, Error, TEXT("AV sway FAILED: no game viewport to capture."));
		SwayStep = -1;
		return;
	}
	UE_LOG(LogAetherVoxel, Display, TEXT("AV sway: check started (storm forced, wind x2), %d steps of ~5 s. Keep the camera still."), SwaySteps.Num());
}

bool UAVVegetationSubsystem::RequestSwayCapture()
{
	if (bSwayCapturePending || FScreenshotRequest::IsScreenshotRequested())
	{
		return false;
	}
	SwayCapture.Reset();
	SwayCaptureFrame = 0;
	bSwayCapturePending = true;
	// bShowUI false: HUD and widgets are left out. With OnScreenshotCaptured bound, nothing is written to disk.
	FScreenshotRequest::RequestScreenshot(false);
	return true;
}

void UAVVegetationSubsystem::TickSwayCheck()
{
	if (SwayStep < 0)
	{
		return;
	}
	const double Now = FPlatformTime::Seconds();
	FSwayStep& Step = SwaySteps[SwayStep];
	switch (SwayPhase)
	{
	case 0: // apply, then let wind, sway and the shadow cache settle
		Step.Saved.Reset();
		for (const TPair<FString, FString>& C : Step.CVars)
		{
			Step.Saved.Emplace(C.Key, SetCVarSaved(*C.Key, C.Value));
		}
		SwayNext = Now + 4.0;
		SwayPhase = 1;
		return;
	case 1: // first capture, through the engine's screenshot path (the frame after it renders, UI hidden)
		if (Now < SwayNext || !RequestSwayCapture())
		{
			return;
		}
		SwayPhase = 2;
		return;
	case 2:
		if (SwayCaptureFrame == 0)
		{
			return;
		}
		SwayFrameA = MoveTemp(SwayCapture);
		SwaySize = SwayCaptureSize;
		SwayFrameNumberA = SwayCaptureFrame;
		SwayNext = Now + 0.25;
		SwayPhase = 3;
		return;
	case 3:
		if (Now < SwayNext || !RequestSwayCapture())
		{
			return;
		}
		SwayPhase = 4;
		return;
	case 4:
	{
		if (SwayCaptureFrame == 0)
		{
			return;
		}
		const TArray<FColor> B = MoveTemp(SwayCapture);
		const FIntPoint Size = SwayCaptureSize;
		const uint64 FrameB = SwayCaptureFrame;
		bool bSame = FrameB == SwayFrameNumberA || Size != SwaySize;
		if (!bSame)
		{
			bSame = FMemory::Memcmp(B.GetData(), SwayFrameA.GetData(), B.Num() * sizeof(FColor)) == 0;
		}
		if (bSame)
		{
			UE_LOG(LogAetherVoxel, Error, TEXT("AV sway FAILED %s: the two captures are identical (frames %llu and %llu, %dx%d vs %dx%d). Capture is broken; ignore this run."),
				*Step.Name, SwayFrameNumberA, FrameB, SwaySize.X, SwaySize.Y, Size.X, Size.Y);
		}
		// Mean absolute luminance change per screen band (rows from the top), central 80% of columns.
		static const float Bands[4] = {0.25f, 0.45f, 0.70f, 1.0f}; // far | mid | near
		FVector3d Mean = FVector3d::ZeroVector;
		if (Size == SwaySize)
		{
			for (int32 Band = 0; Band < 3; ++Band)
			{
				const int32 Y0 = int32(Bands[Band] * Size.Y), Y1 = int32(Bands[Band + 1] * Size.Y);
				const int32 X0 = Size.X / 10, X1 = Size.X - Size.X / 10;
				double Sum = 0.0;
				int64 N = 0;
				for (int32 Y = Y0; Y < Y1; Y += 2)
				{
					for (int32 X = X0; X < X1; X += 2)
					{
						const FColor& Pa = SwayFrameA[Y * Size.X + X];
						const FColor& Pb = B[Y * Size.X + X];
						const double La = 0.2126 * Pa.R + 0.7152 * Pa.G + 0.0722 * Pa.B;
						const double Lb = 0.2126 * Pb.R + 0.7152 * Pb.G + 0.0722 * Pb.B;
						Sum += FMath::Abs(La - Lb);
						++N;
					}
				}
				Mean[Band] = N ? Sum / double(N) : 0.0;
			}
		}
		SwayResults.Add(Mean);
		UE_LOG(LogAetherVoxel, Display, TEXT("AV sway  %-32s change per pixel (0-255): far %.3f  mid %.3f  near %.3f   (frames %llu -> %llu, %.2f s)"),
			*Step.Name, Mean.X, Mean.Y, Mean.Z, SwayFrameNumberA, FrameB, SwayCaptureSeconds - SwayCaptureSecondsA);
		for (int32 I = Step.Saved.Num() - 1; I >= 0; --I)
		{
			SetCVarSaved(*Step.Saved[I].Key, Step.Saved[I].Value);
		}
		SwayPhase = 0;
		if (++SwayStep < SwaySteps.Num())
		{
			return;
		}
		for (const TPair<FString, FString>& G : SwayGlobals)
		{
			SetCVarSaved(*G.Key, G.Value);
		}
		SwayStep = -1;
		if (SwayCaptureHandle.IsValid() && GEngine && GEngine->GameViewport)
		{
			GEngine->GameViewport->OnScreenshotCaptured().Remove(SwayCaptureHandle);
		}
		SwayCaptureHandle.Reset();
		if (SwayResults.Num() == 4 && SwayResults[1].GetMax() < 0.05)
		{
			UE_LOG(LogAetherVoxel, Error, TEXT("AV sway FAILED: ShadowCache 0 in a storm shows no motion (max band %.3f). Look at moving foliage in sunlight, camera still, and run again."), SwayResults[1].GetMax());
		}
		else if (SwayResults.Num() == 4)
		{
			// Shadow share of the change = default - rigid; how much of it the ring keeps per band.
			const FVector3d Shadow = SwayResults[1] - SwayResults[2];
			const FVector3d Ring = SwayResults[3] - SwayResults[2];
			auto Pct = [](double Keep, double Of) { return Of > 1e-3 ? 100.0 * Keep / Of : 0.0; };
			UE_LOG(LogAetherVoxel, Display, TEXT("AV sway  shadow sway (default - rigid): far %.3f  mid %.3f  near %.3f; ring keeps far %.0f%%  mid %.0f%%  near %.0f%%"),
				Shadow.X, Shadow.Y, Shadow.Z, Pct(Ring.X, Shadow.X), Pct(Ring.Y, Shadow.Y), Pct(Ring.Z, Shadow.Z));
		}
		return;
	}
	default:
		SwayStep = -1;
	}
}

void UAVVegetationSubsystem::Report() const
{
	struct FRow { int32 Slot = 0; int32 Instances = 0; int32 Components = 0; int32 AutoComponents = 0; int32 AutoInstances = 0; };
	TArray<FRow> Rows;
	Rows.SetNum(SlotMeshes.Num());
	for (int32 I = 0; I < Rows.Num(); ++I)
	{
		Rows[I].Slot = I;
	}
	for (const TPair<uint64, FChunkVegetation>& C : Chunks)
	{
		for (const TPair<int32, TArray<FTransform>>& P : C.Value.Transforms)
		{
			if (Rows.IsValidIndex(P.Key / 2))
			{
				Rows[P.Key / 2].Instances += P.Value.Num();
			}
		}
	}
	for (const TPair<uint64, FCluster>& C : Clusters)
	{
		for (const TPair<int32, TObjectPtr<UInstancedStaticMeshComponent>>& P : C.Value.Components)
		{
			if (Rows.IsValidIndex(P.Key / 2))
			{
				Rows[P.Key / 2].Components += 1;
				if (P.Value && P.Value->ShadowCacheInvalidationBehavior != EShadowCacheInvalidationBehavior::Rigid)
				{
					Rows[P.Key / 2].AutoComponents += 1;
					Rows[P.Key / 2].AutoInstances += P.Value->GetInstanceCount();
				}
			}
		}
	}
	// Per chunk LOD: components, how many keep swaying shadows (Auto), their instances, mean bounds width and farthest Auto.
	{
		struct FLodRow { int32 Comps = 0, Auto = 0, Instances = 0, AutoInstances = 0; double SumWidthM = 0.0, FarAutoM = 0.0; };
		TMap<int32, FLodRow> ByLod;
		for (const TPair<uint64, FCluster>& C : Clusters)
		{
			const int32 Lod = int32(C.Key >> 56);
			FLodRow& L = ByLod.FindOrAdd(Lod);
			for (const TPair<int32, TObjectPtr<UInstancedStaticMeshComponent>>& P : C.Value.Components)
			{
				if (!P.Value)
				{
					continue;
				}
				const int32 N = P.Value->GetInstanceCount();
				const FBox B = P.Value->Bounds.GetBox();
				L.Comps += 1;
				L.Instances += N;
				L.SumWidthM += FMath::Max(B.GetSize().X, B.GetSize().Y) / AV::MetresToUU;
				if (P.Value->ShadowCacheInvalidationBehavior != EShadowCacheInvalidationBehavior::Rigid)
				{
					L.Auto += 1;
					L.AutoInstances += N;
					if (bHaveRingCamera)
					{
						L.FarAutoM = FMath::Max(L.FarAutoM, FMath::Sqrt(B.ComputeSquaredDistanceToPoint(RingCamera)) / AV::MetresToUU);
					}
				}
			}
		}
		ByLod.KeySort([](int32 A, int32 B) { return A < B; });
		UE_LOG(LogAetherVoxel, Display, TEXT("AV veg ring: ShadowCache %d, ShadowSwayDistance %.0f m, ClusterChunks %d, ClusterChunksLod0 %d"),
			CVarVegShadowCache.GetValueOnGameThread(), CVarVegShadowSwayDistance.GetValueOnGameThread(), AppliedClusterChunks, AppliedClusterChunksLod0);
		for (const TPair<int32, FLodRow>& L : ByLod)
		{
			UE_LOG(LogAetherVoxel, Display, TEXT("AV veg ring  LOD %d: %5d comps (%4d Auto), %7d instances (%6d Auto, %4.1f%%), mean comp width %5.0f m, farthest Auto box %4.0f m"),
				L.Key, L.Value.Comps, L.Value.Auto, L.Value.Instances, L.Value.AutoInstances,
				L.Value.Instances ? 100.0 * L.Value.AutoInstances / L.Value.Instances : 0.0,
				L.Value.Comps ? L.Value.SumWidthM / L.Value.Comps : 0.0, L.Value.FarAutoM);
		}
	}
	Rows.Sort([](const FRow& A, const FRow& B) { return A.Instances > B.Instances; });
	const TConstArrayView<FAVVegetationType> Types = Surface ? Surface->GetVegetationTypes() : TConstArrayView<FAVVegetationType>();
	UE_LOG(LogAetherVoxel, Display, TEXT("AV veg report: %d slots, %d instances, %d components"), Rows.Num(), TotalInstances, GetComponentCount());
	UE_LOG(LogAetherVoxel, Display, TEXT("AV veg  %-22s %-40s %-7s %6s %9s %6s %6s %8s"), TEXT("type"), TEXT("mesh"), TEXT("kind"), TEXT("nanite"), TEXT("instances"), TEXT("comps"), TEXT("shadow"), TEXT("cull m"));
	UE_LOG(LogAetherVoxel, Display, TEXT("AV veg  (each row ends with: Auto comps / Auto instances = components that keep swaying shadows)"));
	for (const FRow& R : Rows)
	{
		const UStaticMesh* M = SlotMeshes[R.Slot].Key;
		const int32 T = SlotMeshes[R.Slot].Value;
		const FTypeVisual* V = Visuals.IsValidIndex(T) ? &Visuals[T] : nullptr;
		const FString TypeName = Types.IsValidIndex(T) ? Types[T].Name.ToString() : FString::FromInt(T);
		const FString Kind = Types.IsValidIndex(T) ? StaticEnum<EAVVegetationKind>()->GetNameStringByValue(int64(Types[T].Kind)) : TEXT("?");
		UE_LOG(LogAetherVoxel, Display, TEXT("AV veg  %-22s %-40s %-7s %6s %9d %6d %6s %8.0f  auto %d / %d"), *TypeName, M ? *M->GetName() : TEXT("(none)"), *Kind,
			M && M->HasValidNaniteData() ? TEXT("yes") : TEXT("NO"), R.Instances, R.Components, V && V->bCastShadow ? TEXT("yes") : TEXT("no"), V ? V->CullDistance : 0.0f, R.AutoComponents, R.AutoInstances);
	}
}

int32 UAVVegetationSubsystem::GetComponentCount() const
{
	int32 N = 0;
	for (const TPair<uint64, FCluster>& C : Clusters)
	{
		N += C.Value.Components.Num();
	}
	return N;
}

void UAVVegetationSubsystem::ApplyRenderSettings(UInstancedStaticMeshComponent* C, const FTypeVisual& V, int32 ClusterLod) const
{
	const bool bShadowLod = ClusterLod <= CVarVegShadowLod.GetValueOnGameThread();
	const float Cull = V.CullDistance * CVarVegDensity.GetValueOnGameThread() * float(AV::MetresToUU);
	if (C->InstanceStartCullDistance != int32(Cull * 0.8f) || C->InstanceEndCullDistance != int32(Cull))
	{
		C->SetCullDistances(int32(Cull * 0.8f), int32(Cull));
	}
	C->SetCastShadow(V.bCastShadow && bShadowLod);
	// Foliage sway (weather wind) only near the camera.
	C->SetWorldPositionOffsetDisableDistance(int32(CVarWindDistance.GetValueOnGameThread() * float(AV::MetresToUU)));
	ApplyShadowCache(C);
	// Trees and rocks feed Lumen; ground cover stays out of the BVH, and so do distant chunks unless asked.
	const int32 RayTracing = CVarVegRayTracing.GetValueOnGameThread();
	C->SetVisibleInRayTracing(V.bCastShadow && (RayTracing >= 2 || (RayTracing == 1 && bShadowLod)));
}

void UAVVegetationSubsystem::ApplyShadowCache(UInstancedStaticMeshComponent* C) const
{
	const int32 Mode = CVarVegShadowCache.GetValueOnGameThread();
	bool bRigid = Mode == 1;
	if (Mode == 2 && bHaveRingCamera)
	{
		// Ring with 10 m of hysteresis, so a component on the edge does not flip back and forth.
		const double R = double(FMath::Max(0.0f, CVarVegShadowSwayDistance.GetValueOnGameThread())) * AV::MetresToUU;
		const double D = FMath::Sqrt(C->Bounds.GetBox().ComputeSquaredDistanceToPoint(RingCamera));
		const bool bWasRigid = C->ShadowCacheInvalidationBehavior == EShadowCacheInvalidationBehavior::Rigid;
		bRigid = bWasRigid ? D > R : D > R + 10.0 * AV::MetresToUU;
	}
	const EShadowCacheInvalidationBehavior Cache = bRigid ? EShadowCacheInvalidationBehavior::Rigid : EShadowCacheInvalidationBehavior::Auto;
	if (C->ShadowCacheInvalidationBehavior != Cache)
	{
		C->ShadowCacheInvalidationBehavior = Cache;
		C->MarkRenderStateDirty();
	}
}

void UAVVegetationSubsystem::UpdateShadowRing()
{
	const int32 Mode = CVarVegShadowCache.GetValueOnGameThread();
	const APlayerController* PC = GetWorld() ? GetWorld()->GetFirstPlayerController() : nullptr;
	if (!PC || !PC->PlayerCameraManager)
	{
		return;
	}
	const FVector Cam = PC->PlayerCameraManager->GetCameraLocation();
	const double Now = FPlatformTime::Seconds();
	// Re-test after 2 m of movement, a mode change, or every half second (components rebuild under us).
	if (Mode == AppliedShadowCacheMode && bHaveRingCamera && FVector::DistSquared(Cam, RingCamera) < FMath::Square(200.0) && Now < NextRingSeconds)
	{
		return;
	}
	AppliedShadowCacheMode = Mode;
	RingCamera = Cam;
	bHaveRingCamera = true;
	NextRingSeconds = Now + 0.5;
	for (TPair<uint64, FCluster>& It : Clusters)
	{
		for (TPair<int32, TObjectPtr<UInstancedStaticMeshComponent>>& P : It.Value.Components)
		{
			if (P.Value)
			{
				ApplyShadowCache(P.Value);
			}
		}
	}
}

uint32 UAVVegetationSubsystem::RenderSettingsHash() const
{
	uint32 H = GetTypeHash(CVarVegShadowLod.GetValueOnGameThread());
	H = HashCombine(H, GetTypeHash(CVarVegDensity.GetValueOnGameThread()));
	H = HashCombine(H, GetTypeHash(CVarWindDistance.GetValueOnGameThread()));
	H = HashCombine(H, GetTypeHash(CVarVegRayTracing.GetValueOnGameThread()));
	return H;
}

void UAVVegetationSubsystem::ReapplyRenderSettings()
{
	int32 N = 0;
	for (TPair<uint64, FCluster>& It : Clusters)
	{
		const int32 ClusterLod = int32(It.Key >> 56);
		for (TPair<int32, TObjectPtr<UInstancedStaticMeshComponent>>& P : It.Value.Components)
		{
			const int32 Slot = P.Key / 2;
			if (P.Value && SlotMeshes.IsValidIndex(Slot) && Visuals.IsValidIndex(SlotMeshes[Slot].Value))
			{
				ApplyRenderSettings(P.Value, Visuals[SlotMeshes[Slot].Value], ClusterLod);
				++N;
			}
		}
	}
	UE_LOG(LogAetherVoxel, Log, TEXT("AVRender: vegetation render settings re-applied to %d components."), N);
}

bool UAVVegetationSubsystem::WantsIsm(const UStaticMesh* Mesh) const
{
	switch (AppliedInstancer)
	{
	case 0: return false;
	case 1: return true;
	default: return Mesh && Mesh->HasValidNaniteData();
	}
}

UInstancedStaticMeshComponent* UAVVegetationSubsystem::AcquireComponent(const FTypeVisual& V, UStaticMesh* Mesh, bool bCollide, int32 ClusterLod)
{
	const bool bIsm = WantsIsm(Mesh);
	TArray<TObjectPtr<UInstancedStaticMeshComponent>>& Pool = bIsm ? PoolIsm : PoolHism;
	UInstancedStaticMeshComponent* C = nullptr;
	if (!Pool.IsEmpty())
	{
		C = Pool.Pop(EAllowShrinking::No);
	}
	else if (VegetationActor)
	{
		UClass* Class = bIsm ? UInstancedStaticMeshComponent::StaticClass() : UHierarchicalInstancedStaticMeshComponent::StaticClass();
		C = NewObject<UInstancedStaticMeshComponent>(VegetationActor, Class, MakeUniqueObjectName(VegetationActor, Class, TEXT("Veg")));
		C->SetMobility(EComponentMobility::Movable);
		C->SetupAttachment(VegetationActor->GetRootComponent());
		C->bAffectDistanceFieldLighting = false; // thousands of instanced components: keep Lumen's scene light
		C->SetCanEverAffectNavigation(false);
		C->RegisterComponent();
	}
	if (!C)
	{
		return nullptr;
	}
	C->SetStaticMesh(Mesh);
	C->EmptyOverrideMaterials();
	if (V.OverrideMaterial)
	{
		C->SetMaterial(0, V.OverrideMaterial);
	}
	ApplyRenderSettings(C, V, ClusterLod);
	C->SetCollisionEnabled(bCollide ? ECollisionEnabled::QueryAndPhysics : ECollisionEnabled::NoCollision);
	if (bCollide)
	{
		C->SetCollisionProfileName(UCollisionProfile::BlockAll_ProfileName);
	}
	return C;
}

void UAVVegetationSubsystem::ReleaseComponent(UInstancedStaticMeshComponent* C)
{
	if (!C)
	{
		return;
	}
	C->ClearInstances();
	C->SetVisibility(false);
	C->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	(C->IsA<UHierarchicalInstancedStaticMeshComponent>() ? PoolHism : PoolIsm).Add(C);
}

void UAVVegetationSubsystem::ReleaseChunk(uint64 Key)
{
	FChunkVegetation Chunk;
	if (!Chunks.RemoveAndCopyValue(Key, Chunk))
	{
		return;
	}
	TotalInstances -= Chunk.Instances;
	if (FCluster* Cluster = Clusters.Find(Chunk.Cluster))
	{
		Cluster->Chunks.Remove(Key);
		DirtyClusters.Add(Chunk.Cluster);
	}
}

void UAVVegetationSubsystem::ProcessDeferredRemovals(bool bForceAll)
{
	const double Now = FPlatformTime::Seconds();
	for (int32 I = Deferred.Num() - 1; I >= 0; --I)
	{
		FDeferredRemoval& D = Deferred[I];
		if (bForceAll || D.WaitingFor.IsEmpty() || Now >= D.Deadline)
		{
			for (uint64 Key : D.Keys)
			{
				if (!Wanted.Contains(Key)) // shown again since: keep it
				{
					ReleaseChunk(Key);
				}
			}
			Deferred.RemoveAtSwap(I, EAllowShrinking::No);
		}
	}
}

void UAVVegetationSubsystem::CollectOverlay(TArray<FString>& Lines) const
{
	if (!Surface)
	{
		return;
	}
	int32 Ism = 0, Hism = 0;
	for (const TPair<uint64, FCluster>& C : Clusters)
	{
		for (const TPair<int32, TObjectPtr<UInstancedStaticMeshComponent>>& P : C.Value.Components)
		{
			(P.Value && P.Value->IsA<UHierarchicalInstancedStaticMeshComponent>() ? Hism : Ism) += 1;
		}
	}
	Lines.Add(FString::Printf(TEXT("veg       %d instances in %d chunks / %d clusters / %d components (%d ISM, %d HISM)  jobs %d  queued %d  dirty %d  held %d  last job %.2f ms  adopt %.2f ms  pool %d"),
		TotalInstances, Chunks.Num(), Clusters.Num(), Ism + Hism, Ism, Hism, Jobs.IsValid() ? Jobs->InFlight.load() : 0,
		PendingLaunch.Num() + ReadyToBuild.Num(), DirtyClusters.Num(), Deferred.Num(), LastJobMs, LastAdoptMs, PoolIsm.Num() + PoolHism.Num()));
}
