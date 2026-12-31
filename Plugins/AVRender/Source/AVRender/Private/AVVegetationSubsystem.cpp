// Copyright AetherVoxel. All rights reserved.

#include "AVVegetationSubsystem.h"
#include "AVPlantBaker.h"
#include "AVRenderSettings.h"
#include "AVWeatherSubsystem.h"
#include "AVVegetationLibrary.h"

#include "AVCoreConversions.h"
#include "AVCoreModule.h"
#include "Contracts/AVVegetationMeshes.h"
#include "Debug/AVDebugSubsystem.h"
#include "Debug/AVStats.h"
#include "Frames/AVFrameSubsystem.h"
#include "Pure/AVChunkColumn.h"
#include "Pure/AVHash.h"
#include "Pure/AVPlantSizes.h"
#include "Pure/AVTrunk.h"
#include "Pure/AVVegetationRange.h"
#include "Render/AVRestingPool.h"
#include "Services/AVServiceRegistry.h"

#include "Components/HierarchicalInstancedStaticMeshComponent.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Camera/PlayerCameraManager.h"
#include "Engine/AssetManager.h"
#include "Engine/CollisionProfile.h"
#include "Engine/StreamableManager.h"
#include "GameFramework/PlayerController.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "GameFramework/Pawn.h"
#include "HAL/IConsoleManager.h"
#include "HAL/PlatformProcess.h"
#include "HAL/PlatformTime.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Materials/MaterialParameterCollection.h"
#include "Materials/MaterialParameterCollectionInstance.h"
#include "Misc/PackageName.h"
#include "Misc/Paths.h"
#include "PhysicsEngine/BodySetup.h"
#include "StaticMeshResources.h"
#include "Tasks/Task.h"
#include "UObject/UnrealType.h"

DECLARE_CYCLE_STAT(TEXT("Vegetation adopt"), STAT_AV_VegetationAdopt, STATGROUP_AetherVoxel);
DECLARE_CYCLE_STAT(TEXT("Vegetation collision"), STAT_AV_VegetationCollision, STATGROUP_AetherVoxel);
DECLARE_CYCLE_STAT(TEXT("Vegetation scatter job"), STAT_AV_VegetationJob, STATGROUP_AetherVoxel);
DECLARE_DWORD_COUNTER_STAT(TEXT("Vegetation instances"), STAT_AV_VegetationInstances, STATGROUP_AetherVoxel);

static TAutoConsoleVariable<bool> CVarVegEnable(TEXT("AV.Vegetation.Enable"), true, TEXT("Scatter biome vegetation on terrain chunks."));
static TAutoConsoleVariable<bool> CVarVegLocalLibrary(TEXT("AV.Vegetation.UseLocalLibrary"), true,
	TEXT("Use the machine-local third-party vegetation library when it exists (read when a body's vegetation is resolved)."));
static TAutoConsoleVariable<bool> CVarVegSeaLifePlaceholders(TEXT("AV.Vegetation.SeaLifePlaceholders"), false,
	TEXT("Draw engine-shape stand-ins (spheres, cylinders) for coral and kelp that have no bound mesh. Off until the sea-life work:\n")
	TEXT("under water a 2 m sphere right below the diver filled the view (Kanpeki, PR 28). Takes effect on the next body change."));
static TAutoConsoleVariable<bool> CVarVegHideOutOfRange(TEXT("AV.Vegetation.HideOutOfRange"), true,
	TEXT("Hide plant components that are wholly past their draw distance. They draw nothing either way, but the render thread ")
	TEXT("still pays for each one in view, shadow and ray-tracing setup. 0 = keep them all (for comparison)."));
static TAutoConsoleVariable<bool> CVarVegMakeInRange(TEXT("AV.Vegetation.MakeInRange"), true,
	TEXT("Make instances only of plants that are near enough to be drawn; the others follow when the camera comes near. ")
	TEXT("0 = make all of every chunk at once (for comparison)."));
static TAutoConsoleVariable<bool> CVarVegSeaPlants(TEXT("AV.Vegetation.SeaPlants"), true,
	TEXT("Draw what grows under water (corals, kelp, seagrass, sea boulders). Live, so one run can price the reef on its own."));
static TAutoConsoleVariable<int32> CVarVegMaxJobs(TEXT("AV.Vegetation.MaxJobs"), 8,
	TEXT("Scatter jobs in flight at once, when a new place has to fill. While walking half of them do: all eight at once took the processor\n")
	TEXT("from the threads that make the frame, and the long frames of a walk fell together with them (Kanpeki)."));
static TAutoConsoleVariable<float> CVarVegSettleMs(TEXT("AV.Vegetation.SettleMs"), 150.0f,
	TEXT("A cluster is rebuilt once no chunk of it has come or gone for this long (ms), after four times as long at the latest. One change of the\n")
	TEXT("terrain brings a cluster's chunks one by one, and each rebuilt all the others. The plants they replace stay until then. 0 = at once."));
static TAutoConsoleVariable<float> CVarVegFrameMs(TEXT("AV.Vegetation.FrameMs"), 2.0f,
	TEXT("Game-thread time per frame for building plants of new terrain (ms), at least one chunk and one cluster; up to 4x this while a lot is waiting. ")
	TEXT("0 = only AV.Vegetation.InstancesPerFrame limits it (10-17 ms spikes in flight)."));
static TAutoConsoleVariable<int32> CVarVegFrameBudget(TEXT("AV.Vegetation.InstancesPerFrame"), 40000,
	TEXT("Instances added to components per frame (at least one chunk is always adopted)."));
static TAutoConsoleVariable<float> CVarWindDistance(TEXT("AV.Vegetation.WindDistance"), 60.0f,
	TEXT("Vegetation sways in the weather wind within this distance (m); 0 = nowhere, below 0 = everywhere."));
static TAutoConsoleVariable<float> CVarGrassWindDistance(TEXT("AV.Vegetation.GrassWindDistance"), 40.0f,
	TEXT("The same for grass and flowers, where AV.Vegetation.WindDistance reaches farther. A tuft that sways is drawn the slow way, and from 40 m\n")
	TEXT("on its blades move less than two pixels. Below 0 = AV.Vegetation.WindDistance."));
static TAutoConsoleVariable<bool> CVarVegGeneratedStillShadows(TEXT("AV.Vegetation.GeneratedStillShadows"), true,
	TEXT("Generated trees and shrubs keep cached shadows that do not sway; which of them sway is set by GeneratedSwayLod, not by distance. An instance that\n")
	TEXT("starts or stops swaying redraws the shadow pages it touches: at spawn without local packs the shadows took 67 ms,\n")
	TEXT("26 ms with still shadows alone, and 3 ms with both."));
static TAutoConsoleVariable<int32> CVarVegGeneratedSwayLod(TEXT("AV.Vegetation.GeneratedSwayLod"), 2,
	TEXT("Coarsest chunk LOD whose generated trees and shrubs sway (with GeneratedStillShadows; 99 = all). Nanite draws a mesh\n")
	TEXT("that moves its vertices with a slower rasteriser and looser bounds, and most trees stand far beyond where sway shows."));
static TAutoConsoleVariable<float> CVarVegMaskDistance(TEXT("AV.Vegetation.MaskDistance"), 0.0f,
	TEXT("Past this distance (m) Nanite plants skip their leaf masks and draw the whole leaf card: far cheaper, slightly fuller\n")
	TEXT("crowns. 0 = masks everywhere. Needs the engine's NanitePixelProgrammableDistance on mesh components."));
static TAutoConsoleVariable<float> CVarVegDensity(TEXT("AV.Vegetation.CullScale"), 1.0f,
	TEXT("Multiplies every cull distance (lower on weak GPUs)."));
static TAutoConsoleVariable<float> CVarVegAirReach(TEXT("AV.Vegetation.AirReach"), 3.0f,
	TEXT("Trees are drawn up to this many times farther when the camera is high above the ground (twice at 250 m, three times\n")
	TEXT("from 460 m; never past 5 km), so a forest seen from the air has no edge. 1 = the same distance everywhere."));
static TAutoConsoleVariable<int32> CVarVegCollisionLod(TEXT("AV.Vegetation.CollisionMaxLod"), 1,
	TEXT("Coarsest chunk LOD whose trees and rocks get collision."));
static TAutoConsoleVariable<float> CVarVegCollisionDistance(TEXT("AV.Vegetation.CollisionDistance"), 120.0f,
	TEXT("Trees and rocks are solid within this distance (m) of the camera. Their bodies are made a few per frame, nearest first: ")
	TEXT("a whole cluster at once took 11-27 ms plus as much again in the physics step while walking."));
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
	TEXT("clusters let the shadow sway ring (AV.Vegetation.ShadowCache 2) freeze more of the near forest, for more components.\n")
	TEXT("Kanpeki: 2 / 1 cut the swaying share of LOD 0 instances 37% -> 23% / 12% (2370 -> 3011 / 4363 components) for <= 0.4 ms."));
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
	TEXT("0 engine default everywhere. 1 rigid everywhere: shadows stop swaying. 2 (default) ring: components within\n")
	TEXT("AV.Vegetation.ShadowSwayDistance of the camera keep swaying shadows, the rest are rigid. Kanpeki, dense local forest\n")
	TEXT("with Nanite trees, GPU ms at spawn: 0 = 17.8, 2 = 17.3, 1 = 15.7-16.4. The ring cannot reach 1: even with only 12%\n")
	TEXT("of the LOD 0 instances left swaying, the near shadow pages they touch still re-render every frame."));
static TAutoConsoleVariable<float> CVarVegShadowSwayDistance(TEXT("AV.Vegetation.ShadowSwayDistance"), 25.0f,
	TEXT("With AV.Vegetation.ShadowCache 2: components whose bounds come within this distance (m) of the camera keep swaying shadows. 0 = none."));
static TAutoConsoleVariable<float> CVarVegShadowSwayTreeDistance(TEXT("AV.Vegetation.ShadowSwayTreeDistance"), -1.0f,
	TEXT("The same distance for trees alone, whose shadows cover far more pages than those of grass and ferns. 0 = tree shadows\n")
	TEXT("stand still, below 0 = AV.Vegetation.ShadowSwayDistance."));
static TAutoConsoleVariable<int32> CVarVegTreeFullDensityLod(TEXT("AV.Vegetation.TreeFullDensityLod"), 3,
	TEXT("Finest chunk LOD at which trees thin nothing; past it each LOD keeps AV.Vegetation.Thinning of them. Changing it re-scatters."));
static TAutoConsoleVariable<float> CVarVegGrassDensity(TEXT("AV.Vegetation.GrassDensity"), 1.0f,
	TEXT("Share of the grass and flowers that is planted (0..1). Changing it re-scatters."));
static TAutoConsoleVariable<float> CVarVegTuftWidth(TEXT("AV.Vegetation.TuftWidth"), 1.0f,
	TEXT("Width of the tufts of grass and flowers, times the scan's. Wider closes the turf with fewer of them, but the cost follows the\n")
	TEXT("ground they cover: 1.15 took 0.5 ms more than 1 (Kanpeki). Changing it re-scatters."));
static TAutoConsoleVariable<int32> CVarVegGrassBands(TEXT("AV.Vegetation.GrassBands"), 4,
	TEXT("Grass thins out toward its draw distance in this many steps, tufts picked at random. 1 = all of it ends at one ring. Changing it re-scatters."));
static TAutoConsoleVariable<bool> CVarVegGenerated(TEXT("AV.Vegetation.Generated"), true,
	TEXT("Draw the baked generated plants and rocks (av_setup_plants.py) for species with no scan bound. 0 = placeholder shapes."));
static TAutoConsoleVariable<float> CVarVegHoldSeconds(TEXT("AV.Vegetation.HoldSeconds"), 30.0f,
	TEXT("A replaced chunk keeps its vegetation until that of the new chunks on the same ground is on screen, but no longer than this (s).\n")
	TEXT("At 2.5 the ground near a walker could lose its plants before the new ones came."));

namespace
{
	FAutoConsoleCommandWithWorld GVegReportCmd(TEXT("AV.Vegetation.Report"),
		TEXT("Log every vegetation mesh slot: instances, components, Nanite, shadow and cull, largest first."),
		FConsoleCommandWithWorldDelegate::CreateLambda([](UWorld* World)
		{
			if (const UAVVegetationSubsystem* V = World ? World->GetSubsystem<UAVVegetationSubsystem>() : nullptr)
			{
				V->Report();
			}
		}));

	FAutoConsoleCommandWithWorld GVegQueueCmd(TEXT("AV.Vegetation.Queue"),
		TEXT("Log what the plants round the camera are waiting for, and how many chunks within 100 m stand bare."),
		FConsoleCommandWithWorldDelegate::CreateLambda([](UWorld* World)
		{
			if (const UAVVegetationSubsystem* V = World ? World->GetSubsystem<UAVVegetationSubsystem>() : nullptr)
			{
				V->ReportQueue();
			}
		}));

	FAutoConsoleCommandWithWorld GVegSizesCmd(TEXT("AV.Vegetation.Sizes"),
		TEXT("Log every species: its real-world size range, its meshes' own sizes, and the smallest and largest planted here."),
		FConsoleCommandWithWorldDelegate::CreateLambda([](UWorld* World)
		{
			if (const UAVVegetationSubsystem* V = World ? World->GetSubsystem<UAVVegetationSubsystem>() : nullptr)
			{
				V->ReportSizes();
			}
		}));

	FAutoConsoleCommandWithWorldAndArgs GVegLineUpCmd(TEXT("AV.Vegetation.LineUp"),
		TEXT("Stand one full-grown plant of every species in a row before the camera, next to a 1.8 m post. Again = remove.\n")
		TEXT("AV.Vegetation.LineUp <species>: that one alone, for looking at its colour or at the wind; the log gives the wind there."),
		FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
		{
			if (UAVVegetationSubsystem* V = World ? World->GetSubsystem<UAVVegetationSubsystem>() : nullptr)
			{
				V->LineUp(FString::Join(Args, TEXT(" ")));
			}
		}));

	FAutoConsoleCommandWithWorldAndArgs GVegGotoCmd(TEXT("AV.Vegetation.Goto"),
		TEXT("AV.Vegetation.Goto <species>: stand 3 m from the nearest plant of that name that is there now, with it straight ahead. For example: AV.Vegetation.Goto Fallen Log"),
		FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
		{
			if (UAVVegetationSubsystem* V = World ? World->GetSubsystem<UAVVegetationSubsystem>() : nullptr)
			{
				V->GotoPlant(FString::Join(Args, TEXT(" ")));
			}
		}));

	FAutoConsoleCommandWithWorld GVegSolidCmd(TEXT("AV.Vegetation.Solid"),
		TEXT("Sweep the player's capsule from 8 sides at the nearest trees and rocks of every mesh within 60 m: what stopped it, how far from the trunk, PASS/FAIL."),
		FConsoleCommandWithWorldDelegate::CreateLambda([](UWorld* World)
		{
			if (UAVVegetationSubsystem* V = World ? World->GetSubsystem<UAVVegetationSubsystem>() : nullptr)
			{
				V->CheckSolid();
			}
		}));

	FAutoConsoleCommandWithWorld GVegKeepCmd(TEXT("AV.Vegetation.KeepCheck"),
		TEXT("Collect garbage now, then look whether every mesh and material the plants use is still in memory, PASS/FAIL. One long frame."),
		FConsoleCommandWithWorldDelegate::CreateLambda([](UWorld* World)
		{
			if (const UAVVegetationSubsystem* V = World ? World->GetSubsystem<UAVVegetationSubsystem>() : nullptr)
			{
				V->CheckKept();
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

	/**
	 * Generated species (Pure/AVPlantMesh.h) baked by Tools/Editor/av_setup_plants.py: every form of
	 * the archetype's plant name. Empty when the script has not run on this machine.
	 */
	TArray<FString> GeneratedPlantPaths(FName TypeName)
	{
		TArray<FString> Out;
		for (int32 Form = 0;; ++Form)
		{
			const FString Name = UAVPlantBaker::GetPlantAssetName(TypeName.ToString(), Form);
			const FString Package = TEXT("/Game/AVRender/Vegetation/Generated/") + Name;
			if (!FPackageName::DoesPackageExist(Package))
			{
				return Out;
			}
			Out.Add(Package + TEXT(".") + Name);
		}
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

	/** One scattered point as an instance of a mesh slot. */
	void PlacePlant(const FAVPlantTable& Table, float Thinning, int32 Lod, const FAVScatterInstance& I, FAVVegetationJobResult& Out)
	{
		if (!Table.Types.IsValidIndex(I.Type) || Table.Types[I.Type].Meshes == 0)
		{
			return;
		}
		const FAVPlantTable::FType& V = Table.Types[I.Type];
		const uint32 Hash = HashPosition(I.Position);
		// Distance thinning: a deterministic per-instance draw, so the same trees survive every time.
		const int32 Steps = FMath::Max(0, Lod - V.FullDensityLod);
		const float Keep = (Steps > 0 ? FMath::Pow(Thinning, float(Steps)) : 1.0f) * (V.bGroundCover ? Table.GrassDensity : 1.0f);
		if (Keep < 1.0f && float(Hash >> 8) * (1.0f / 16777216.0f) >= Keep)
		{
			return;
		}
		const int32 Variant = V.Meshes > 1 ? int32((Hash * 2654435761u) % uint32(V.Meshes)) : 0;
		const FVector Up(I.Up.X, I.Up.Y, I.Up.Z);
		const FQuat Tilt = FQuat::FindBetweenNormals(FVector::UpVector, Up);
		const FQuat Yaw(FVector::UpVector, double(I.Yaw01) * UE_DOUBLE_TWO_PI);
		const float Natural = V.ScaleOf(Variant, I.Scale);
		if (V.MeshSizes.IsValidIndex(Variant))
		{
			const float Size = Natural * V.MeshSizes[Variant];
			FVector3f& Planted = Out.Sizes.FindOrAdd(I.Type, FVector3f(0.0f, Size, Size));
			Planted = FVector3f(Planted.X + 1.0f, FMath::Min(Planted.Y, Size), FMath::Max(Planted.Z, Size));
		}
		// Survivors grow a little so thinned distant forests keep their canopy cover.
		const double S = double(Natural) * FMath::Min(1.0 + 0.1 * Steps, 1.3);
		const double Wide = V.bGroundCover ? double(Table.TuftWidth) : 1.0;
		const FVector Scale = FVector(V.Size.X * Wide, V.Size.Y * Wide, V.Size.Z) * S;
		// Sink so trunks and rocks never float on slopes; lift placeholders off their centre pivot.
		double Lift = (double(V.PivotLift) - double(V.SinkDepth)) * S;
		FQuat Turn = Tilt * Yaw;
		if (V.Seats.IsValidIndex(Variant))
		{
			Lift += V.Seats[Variant].Lift * S;
			Turn = Turn * V.Seats[Variant].Turn;
		}
		const FVector3d PosCm = (I.Position + FVector3d(Up) * Lift) * AV::MetresToUU;
		Out.bCollides |= V.bCollision;
		const int32 Band = V.Bands > 1 ? int32((Hash * 1597334677u) >> 16) % V.Bands : 0;
		Out.Transforms.FindOrAdd(V.Slots[Variant * V.Bands + Band]).Emplace(Turn, PosCm, Scale);
		++Out.Num;
	}

	void RunScatterJob(TSharedPtr<FAVVegetationJobContext, ESPMode::ThreadSafe> Ctx, const IAVPlanetSurface* Surface,
		TSharedPtr<const FAVPlantTable, ESPMode::ThreadSafe> Table, float Thinning, FAVTerrainChunkInfo Chunk, uint32 Epoch)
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
		for (const FAVScatterInstance& I : All)
		{
			const double Rsq = I.Position.SquaredLength();
			if (Rsq >= R0 && Rsq < R1)
			{
				PlacePlant(*Table, Thinning, Chunk.Lod, I, *R);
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
			if (E.Interface == UAVPlanetSurface::StaticClass() || E.Interface == UAVVegetationMeshProvider::StaticClass())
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
	CancelMeshLoad();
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
		Awaited.Reset();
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

	for (const FAVTerrainChunkInfo& C : E.Added)
	{
		if (Kept.Contains(C.Key))
		{
			continue;
		}
		Wanted.Add(C.Key, C);
		Deferred.Remove(C.Key); // shown again before its plants went
		// (Chunks too coarse for plants stay out once that limit is known; ResetBody starts over from Wanted.)
		if ((MaxScatterLod < 0 || C.Lod <= MaxScatterLod) && !Chunks.Contains(C.Key) && !Launched.Contains(C.Key))
		{
			PendingLaunch.Add(C.Key); // duplicates are skipped at launch (Launched/Chunks checks)
			bPendingLaunchSorted = false;
		}
		if (!Chunks.Contains(C.Key))
		{
			Awaited.Add(C.Key); // (one too coarse for plants is dropped in ProcessDeferredRemovals)
		}
	}
	const double GiveUp = FPlatformTime::Seconds() + CVarVegHoldSeconds.GetValueOnGameThread();
	for (uint64 Key : E.Removed)
	{
		if (Kept.Contains(Key))
		{
			continue;
		}
		Wanted.Remove(Key); // its PendingLaunch entry is skipped at launch: searching the list for each of 1,000 keys was slow
		Awaited.Remove(Key); // whatever stands on its ground now is waited for in its place
		if (Chunks.Contains(Key))
		{
			Deferred.Add(Key, GiveUp);
		}
	}
	bHandoverChanged = true;
}

void UAVVegetationSubsystem::ResetBody()
{
	bResetRequested = false;
	CancelJobs();
	CancelMeshLoad();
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
	Colliders.GetKeys(Keys);
	for (uint64 Key : Keys)
	{
		ReleaseColliders(Key);
	}
	ColliderQueue.Reset();
	bCollidersDirty = true;
	Deferred.Reset();
	Awaited.Reset();
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const FName NewBody = Frames ? Frames->GetActiveFrameId() : NAME_None;
	SlotMeshes.Reset();
	SolidShapes.Reset();
	if (NewBody != ActiveBody && !LoadedMeshes.IsEmpty())
	{
		LastBodyMeshes = MoveTemp(LoadedMeshes); // a jump back finds them in memory
	}
	LoadedMeshes.Reset();
	LoadedMaterials.Reset();
	PackWind = nullptr;
	PackSnow = nullptr;
	Visuals.Reset();
	PlantTable.Reset();
	MaxScatterLod = -1;
	Surface = nullptr;
	SurfaceObject = nullptr;

	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	ActiveBody = NewBody;
	UObject* Obj = Registry ? Registry->GetRaw(UAVPlanetSurface::StaticClass(), ActiveBody) : nullptr;
	const IAVPlanetSurface* S = Cast<IAVPlanetSurface>(Obj);
	if (S && S->HasSolidSurface())
	{
		SurfaceObject = Obj;
		Surface = S;
		BeginMeshLoad();
	}

	// Everything still displayed scatters again (finest first).
	PendingLaunch.Reset();
	if (WantedBody == ActiveBody)
	{
		Wanted.GetKeys(PendingLaunch);
		bPendingLaunchSorted = false;
		Awaited.Append(PendingLaunch);
	}
}

namespace
{
	/** A binding that decides: one of its meshes is there, or it leaves the species out. A local binding with missing meshes falls through. */
	bool BindingLoads(const FAVVegetationBinding* B)
	{
		if (!B)
		{
			return false;
		}
		if (B->LeavesOut())
		{
			return true;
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

const UAVVegetationLibrary* UAVVegetationSubsystem::LoadLocalLibrary() const
{
	// Machine-local third-party bindings (never in the repo): only touched when the package exists,
	// so public builds log nothing and behave exactly as before.
	return CVarVegLocalLibrary.GetValueOnGameThread() ? GetDefault<UAVRenderSettings>()->FindLocalVegetationLibrary().LoadSynchronous() : nullptr;
}

void UAVVegetationSubsystem::BeginMeshLoad()
{
	// The libraries only name meshes, so they are small. The meshes and their materials are not: loaded on the
	// spot they froze the game for a third of a second when a jump brought a new world up.
	const UAVVegetationLibrary* Library = GetDefault<UAVRenderSettings>()->VegetationLibrary.LoadSynchronous();
	const UAVVegetationLibrary* LocalLibrary = LoadLocalLibrary();
	TArray<FSoftObjectPath> Missing;
	const auto Want = [&Missing](const FSoftObjectPath& Path)
	{
		if (!Path.IsNull() && !Path.ResolveObject() && FPackageName::DoesPackageExist(Path.GetLongPackageName()))
		{
			Missing.AddUnique(Path);
		}
	};
	for (const FAVVegetationType& Type : Surface->GetVegetationTypes())
	{
		Want(Type.Mesh.ToSoftObjectPath());
		const FAVVegetationBinding* B = FindBinding(LocalLibrary, Library, Type.Name, Type.Kind);
		if (BindingLoads(B))
		{
			for (const TSoftObjectPtr<UStaticMesh>& M : B->Meshes)
			{
				Want(M.ToSoftObjectPath());
			}
			Want(B->Material.ToSoftObjectPath());
		}
		else if (CVarVegGenerated.GetValueOnGameThread())
		{
			for (const FString& Path : GeneratedPlantPaths(Type.Name))
			{
				Want(FSoftObjectPath(Path));
			}
		}
	}
	MeshLoadStart = FPlatformTime::Seconds();
	MeshLoadCount = Missing.Num();
	if (!Missing.IsEmpty())
	{
		MeshLoad = UAssetManager::GetStreamableManager().RequestAsyncLoad(MoveTemp(Missing));
	}
	if (!MeshLoad.IsValid())
	{
		ResolveVisuals(); // everything is in memory already
	}
}

bool UAVVegetationSubsystem::FinishMeshLoad()
{
	if (!MeshLoad.IsValid())
	{
		return true;
	}
	if (MeshLoad->IsLoadingInProgress())
	{
		return false;
	}
	const TSharedPtr<FStreamableHandle> Done = MoveTemp(MeshLoad); // keeps the assets until LoadedMeshes does
	MeshLoad.Reset();
	ResolveVisuals();
	return true;
}

void UAVVegetationSubsystem::CancelMeshLoad()
{
	if (MeshLoad.IsValid())
	{
		MeshLoad->CancelHandle();
		MeshLoad.Reset();
	}
}

void UAVVegetationSubsystem::ResolveVisuals()
{
	const double ResolveStart = FPlatformTime::Seconds();
	const TConstArrayView<FAVVegetationType> Types = Surface->GetVegetationTypes();
	const UAVRenderSettings* Settings = GetDefault<UAVRenderSettings>();
	const UAVVegetationLibrary* Library = Settings->VegetationLibrary.LoadSynchronous();
	const UAVVegetationLibrary* LocalLibrary = LoadLocalLibrary();
	if (!Library && !LocalLibrary)
	{
		UE_LOG(LogAetherVoxel, Warning, TEXT("AVRender: vegetation library '%s' missing (run Tools/Editor/av_bind_vegetation.py)%s."),
			*Settings->VegetationLibrary.ToString(), Settings->bUsePlaceholderMeshes ? TEXT("; using placeholder shapes") : TEXT(""));
	}
	if (LocalLibrary)
	{
		UE_LOG(LogAetherVoxel, Log, TEXT("AVRender: local vegetation library '%s' in use."), *LocalLibrary->GetPathName());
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
	TMap<EAVVegetationKind, UMaterialInstanceDynamic*> KindMaterials; // one per kind, so equal placeholders share slots
	MaxScatterLod = -1;
	int32 Placeholders = 0;
	int32 GeneratedPlants = 0;
	TArray<FString> PlaceholderNames;
	TArray<FString> LeftOutNames;
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	IAVVegetationMeshProvider* Provider = Registry ? Registry->Get<IAVVegetationMeshProvider>() : nullptr;
	for (int32 T = 0; T < Types.Num(); ++T)
	{
		const FAVVegetationType& Type = Types[T];
		const FKindDefaults& Def = KindDefaults(Type.Kind);
		FTypeVisual& V = Visuals[T];
		V.CullDistance = Def.Cull;
		V.bTree = Type.Kind == EAVVegetationKind::Tree;
		V.bCollision = Def.bCollision;
		V.bSea = Type.bAquatic || Type.Kind == EAVVegetationKind::Coral || Type.Kind == EAVVegetationKind::Kelp;
		// Ground cover casts no shadow by default: thousands of tiny casters cost VSM pages for
		// contact detail that screen-space shadows already give.
		V.bCastShadow = Type.Kind != EAVVegetationKind::Grass && Type.Kind != EAVVegetationKind::Flower && Type.Kind != EAVVegetationKind::Fungus;

		const FAVVegetationBinding* B = FindBinding(LocalLibrary, Library, Type.Name, Type.Kind);
		// A binding for exactly this name beats a generated mesh; one for the whole kind does not
		// (seagrass must not turn into the meadow grass bound to Grass).
		const bool bNamedBinding = B && !B->TypeName.IsNone() && BindingLoads(B);
		FAVVegetationMeshSet Generated;
		const bool bLeftOut = B && B->LeavesOut();
		if (bLeftOut)
		{
			LeftOutNames.Add(Type.Name.ToString()); // no meshes: the scatter makes nothing of it
		}
		else if (UStaticMesh* Own = Type.Mesh.LoadSynchronous())
		{
			V.Meshes.Add(Own);
		}
		else if (!bNamedBinding && Provider && Provider->GetVegetationMeshes(Type, Generated) && !Generated.Meshes.IsEmpty())
		{
			for (UStaticMesh* M : Generated.Meshes)
			{
				V.Meshes.Add(M);
			}
			V.CullDistance = Generated.CullDistanceM;
			V.SinkDepth = Generated.SinkDepthM;
			V.bCastShadow = Generated.bCastShadow;
			V.bCollision = false;
		}
		else if (B)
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
			if (!V.Meshes.IsEmpty() && !B->Material.IsNull())
			{
				V.OverrideMaterial = B->Material.LoadSynchronous();
				LoadedMaterials.AddUnique(V.OverrideMaterial);
			}
		}
		// No scan bound: the generated species of that name. Bound scans keep first place.
		if (V.Meshes.IsEmpty() && !bLeftOut && CVarVegGenerated.GetValueOnGameThread())
		{
			for (const FString& Path : GeneratedPlantPaths(Type.Name))
			{
				if (UStaticMesh* M = LoadObject<UStaticMesh>(nullptr, *Path, nullptr, LOAD_NoWarn | LOAD_Quiet))
				{
					V.Meshes.Add(M);
				}
			}
			if (!V.Meshes.IsEmpty())
			{
				// A binding that did not load was tuned for its own mesh: these are true size and rooted at 0.
				V.ScaleMultiplier = 1.0f;
				V.SinkDepth = 0.0f;
				V.bGenerated = true;
				++GeneratedPlants;
			}
		}
		const bool bSeaLife = Type.Kind == EAVVegetationKind::Coral || Type.Kind == EAVVegetationKind::Kelp || (Type.bAquatic && Type.Kind == EAVVegetationKind::Grass);
		if (V.Meshes.IsEmpty() && !bLeftOut && Settings->bUsePlaceholderMeshes && (!bSeaLife || CVarVegSeaLifePlaceholders.GetValueOnGameThread()))
		{
			if (UStaticMesh* Shape = LoadPlaceholderShape(Def.Shape))
			{
				V.Meshes.Add(Shape);
				V.PlaceholderSize = Def.Size;
				V.PivotLift = 0.5f * Def.Size.Z; // engine basic shapes pivot at their centre
				V.SinkDepth = 0.05f * Def.Size.Z;
				if (BasicShape && VegetationActor)
				{
					UMaterialInstanceDynamic*& MID = KindMaterials.FindOrAdd(Type.Kind);
					if (!MID)
					{
						MID = UMaterialInstanceDynamic::Create(BasicShape, VegetationActor);
						MID->SetVectorParameterValue(TEXT("Color"), Def.Colour);
						PlaceholderMaterials.Add(MID);
					}
					V.OverrideMaterial = MID;
				}
				++Placeholders;
				PlaceholderNames.Add(Type.Name.ToString());
			}
		}
		// Real-world size: measure what will be drawn (as placed, above its pivot) once.
		if (const AV::Render::PlantSizes::Range* Size = AV::Render::PlantSizes::Find(TCHAR_TO_UTF8(*Type.Name.ToString())))
		{
			V.SizeMin = Size->Min;
			V.SizeMax = Size->Max;
			V.bRock = Size->Rock;
			const FTCHARToUTF8 PureName(*Type.Name.ToString());
			const bool bRests = !V.bGenerated && V.PivotLift <= 0.0f && AV::Render::PlantSizes::RestsOnGround(PureName.Get());
			for (const UStaticMesh* M : V.Meshes)
			{
				const FBox Box = M->GetBoundingBox();
				if (bRests)
				{
					FAVPlantTable::FSeat& Seat = V.Seats.AddDefaulted_GetRef();
					const FVector Extent = Box.GetSize();
					const bool bOnEnd = AV::Render::PlantSizes::LiesDown(PureName.Get()) && Extent.Z > FMath::Max(Extent.X, Extent.Y);
					Seat.Turn = bOnEnd ? FQuat(FVector::YAxisVector, UE_DOUBLE_HALF_PI) : FQuat::Identity; // +Z to +X, +X to -Z
					Seat.Lift = (bOnEnd ? Box.Max.X : -Box.Min.Z) * 0.01;
					V.MeshSizes.Add(float((V.bRock ? Extent.GetMax() : Extent.Z) * 0.01));
					V.LargestMesh = FMath::Max(V.LargestMesh, V.MeshSizes.Last());
					UE_LOG(LogAetherVoxel, Log, TEXT("AVRender: %s for %s: %.0f x %.0f x %.0f cm, %s, lifted %.0f cm to rest on the ground."), *M->GetName(), *Type.Name.ToString(),
						Extent.X, Extent.Y, Extent.Z, bOnEnd ? TEXT("laid down") : TEXT("as authored"), Seat.Lift * 100.0);
					continue;
				}
				const FVector Side = Box.GetSize() * FVector(V.PlaceholderSize) * 0.01;
				// Packs keep a little root or stem below the pivot; a centred shape is lifted onto the ground.
				const double Above = V.PivotLift > 0.0f ? Side.Z : FMath::Max(Box.Max.Z * 0.01, Side.Z * 0.5);
				const float Metres = float(V.bRock ? Side.GetMax() : Above);
				V.MeshSizes.Add(Metres);
				V.LargestMesh = FMath::Max(V.LargestMesh, Metres);
			}
		}
		// Grass and flowers end one tuft at a time, not in a ring round the player.
		const bool bGroundCover = (Type.Kind == EAVVegetationKind::Grass || Type.Kind == EAVVegetationKind::Flower) && !V.bSea;
		V.bGroundCover = bGroundCover;
		V.Bands = bGroundCover ? FMath::Clamp(AppliedGrassBands, 1, 8) : 1;
		V.Slots.Reset();
		for (UStaticMesh* M : V.Meshes)
		{
			for (int32 Band = 0; Band < V.Bands; ++Band)
			{
				V.Slots.Add(FindOrAddSlot(M, T, float(AV::Vegetation::BandReach(Band, V.Bands))));
			}
			LoadedMeshes.Add(M);
		}
		if (!V.Meshes.IsEmpty())
		{
			MaxScatterLod = FMath::Max(MaxScatterLod, Type.MaxLod);
		}
	}
	const TSharedRef<FAVPlantTable, ESPMode::ThreadSafe> Table = MakeShared<FAVPlantTable, ESPMode::ThreadSafe>();
	Table->GrassDensity = FMath::Clamp(AppliedGrassDensity, 0.0f, 1.0f);
	Table->TuftWidth = FMath::Clamp(AppliedTuftWidth, 0.5f, 2.0f);
	Table->Types.SetNum(Types.Num());
	CoverReachM = 0.0;
	for (int32 T = 0; T < Types.Num(); ++T)
	{
		const FTypeVisual& V = Visuals[T];
		FAVPlantTable::FType& W = Table->Types[T];
		W.Meshes = V.Meshes.Num();
		W.Bands = V.Bands;
		W.Slots = V.Slots;
		W.Seats = V.Seats;
		W.MeshSizes = V.MeshSizes;
		W.LargestMesh = V.LargestMesh;
		W.SizeMin = V.SizeMin;
		W.SizeMax = V.SizeMax;
		W.MinScale = Types[T].MinScale;
		W.MaxScale = Types[T].MaxScale;
		W.ScaleMultiplier = V.ScaleMultiplier;
		W.PivotLift = V.PivotLift;
		W.SinkDepth = V.SinkDepth;
		W.Size = FVector(V.PlaceholderSize);
		W.FullDensityLod = FullDensityLod(Types[T].Kind);
		W.bCollision = V.bCollision;
		W.bGroundCover = V.bGroundCover;
		CoverReachM = V.bGroundCover ? FMath::Max(CoverReachM, double(V.CullDistance)) : CoverReachM;
	}
	PlantTable = Table;
	DrawRanges.Reset();
	for (FMeshSlot& Slot : SlotMeshes)
	{
		const FTypeVisual& V = Visuals[Slot.Type];
		const float CullM = V.CullDistance * Slot.Reach;
		Slot.Range = INDEX_NONE;
		if (V.bGroundCover || CullM <= 0.0f) // no draw distance: always made
		{
			continue;
		}
		Slot.Range = DrawRanges.IndexOfByPredicate([&](const FDrawRange& D) { return D.CullM == CullM && D.bTree == V.bTree; });
		if (Slot.Range == INDEX_NONE && DrawRanges.Num() < 64)
		{
			Slot.Range = DrawRanges.Add(FDrawRange{CullM, V.bTree});
		}
	}
	int32 NaniteSlots = 0;
	for (const FMeshSlot& Slot : SlotMeshes)
	{
		NaniteSlots += (Slot.Mesh && Slot.Mesh->HasValidNaniteData()) ? 1 : 0;
	}
	UE_LOG(LogAetherVoxel, Log, TEXT("AVRender: body %s has %d vegetation types (%d generated, %d placeholders) in %d mesh slots (%d Nanite), scattered up to LOD %d."),
		*ActiveBody.ToString(), Types.Num(), GeneratedPlants, Placeholders, SlotMeshes.Num(), NaniteSlots, MaxScatterLod);
	UE_LOG(LogAetherVoxel, Log, TEXT("AVRender: %d plant assets loaded in the background in %.0f ms, set up in %.1f ms on the game thread."),
		MeshLoadCount, (ResolveStart - MeshLoadStart) * 1000.0, (FPlatformTime::Seconds() - ResolveStart) * 1000.0);
	if (!LeftOutNames.IsEmpty())
	{
		UE_LOG(LogAetherVoxel, Log, TEXT("AVRender: left out by the library: %s"), *FString::Join(LeftOutNames, TEXT(", ")));
	}
	if (Placeholders > 0)
	{
		UE_LOG(LogAetherVoxel, Verbose, TEXT("AVRender: placeholder shapes for: %s"), *FString::Join(PlaceholderNames, TEXT(", ")));
	}
}

float UAVVegetationSubsystem::PlantScale(const FTypeVisual& V, int32 Type, int32 Variant, float ArchetypeScale) const
{
	return PlantTable.IsValid() && PlantTable->Types.IsValidIndex(Type) ? PlantTable->Types[Type].ScaleOf(Variant, ArchetypeScale) : ArchetypeScale * V.ScaleMultiplier;
}

float FAVPlantTable::FType::ScaleOf(int32 Variant, float ArchetypeScale) const
{
	if (SizeMax <= 0.0f || !MeshSizes.IsValidIndex(Variant))
	{
		return ArchetypeScale * ScaleMultiplier;
	}
	const float Span = MaxScale - MinScale;
	const float Vary = Span > 1.0e-4f ? (ArchetypeScale - MinScale) / Span : 0.5f;
	return AV::Render::PlantSizes::ScaleFor(SizeMin, SizeMax, Vary, MeshSizes[Variant], LargestMesh);
}

int32 UAVVegetationSubsystem::FindOrAddSlot(UStaticMesh* Mesh, int32 Type, float Reach)
{
	// The same plant often grows in several biomes (every reef coral is listed for the ocean and for
	// the beach), and each entry is a type of its own. Sharing the slot halves their components.
	const FTypeVisual& V = Visuals[Type];
	for (int32 S = 0; S < SlotMeshes.Num(); ++S)
	{
		const FTypeVisual& O = Visuals[SlotMeshes[S].Type];
		if (SlotMeshes[S].Mesh == Mesh && SlotMeshes[S].Reach == Reach && O.OverrideMaterial == V.OverrideMaterial && O.CullDistance == V.CullDistance && O.bTree == V.bTree
			&& O.bCastShadow == V.bCastShadow && O.bCollision == V.bCollision && O.bSea == V.bSea)
		{
			return S;
		}
	}
	return SlotMeshes.Add(FMeshSlot{Mesh, Type, Reach});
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
	if (!Surface || !FinishMeshLoad())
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
	if (CVarVegGrassBands.GetValueOnGameThread() != AppliedGrassBands || CVarVegGrassDensity.GetValueOnGameThread() != AppliedGrassDensity
		|| CVarVegTuftWidth.GetValueOnGameThread() != AppliedTuftWidth)
	{
		AppliedGrassBands = CVarVegGrassBands.GetValueOnGameThread();
		AppliedGrassDensity = CVarVegGrassDensity.GetValueOnGameThread();
		AppliedTuftWidth = CVarVegTuftWidth.GetValueOnGameThread();
		UE_LOG(LogAetherVoxel, Log, TEXT("AVRender: grass density %.2f, width %.2f, in %d distance bands; re-scattering vegetation."), AppliedGrassDensity, AppliedTuftWidth, AppliedGrassBands);
		bResetRequested = true;
		return;
	}
	UpdateCameraRings();
	AdoptResults();
	ProcessDeferredRemovals(false);
	UpdateColliders();
	LaunchJobs();
	SET_DWORD_STAT(STAT_AV_VegetationInstances, TotalInstances);
}

void UAVVegetationSubsystem::LaunchJobs()
{
	if (PendingLaunch.IsEmpty() || MaxScatterLod < 0 || !PlantTable.IsValid())
	{
		return;
	}
	const int32 AllJobs = FMath::Max(1, CVarVegMaxJobs.GetValueOnGameThread());
	const int32 MaxJobs = bHurry ? AllJobs : FMath::Clamp(PendingLaunch.Num() / 100, (AllJobs + 1) / 2, AllJobs);
	if (Jobs->InFlight.load() >= MaxJobs)
	{
		return;
	}
	// Finest chunks first: they are the ones next to the camera.
	if (!bPendingLaunchSorted)
	{
		bPendingLaunchSorted = true;
		PendingLaunch.Sort([this](uint64 A, uint64 B)
		{
			const FAVTerrainChunkInfo* CA = Wanted.Find(A);
			const FAVTerrainChunkInfo* CB = Wanted.Find(B);
			return (CA ? CA->Lod : MAX_int32) > (CB ? CB->Lod : MAX_int32); // pop from the back
		});
	}
	const uint32 Epoch = Jobs->Epoch.load();
	const float Thinning = FMath::Clamp(CVarVegThinning.GetValueOnGameThread(), 0.01f, 1.0f);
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
		UE::Tasks::Launch(UE_SOURCE_LOCATION, [Ctx = Jobs, S = Surface, Table = PlantTable, Thinning, Chunk = *C, Epoch]()
		{
			RunScatterJob(Ctx, S, Table, Thinning, Chunk, Epoch);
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
	// And under a time budget: 40,000 instances can take 17 ms. It grows with the backlog, so an
	// arrival in a new place still fills in quickly.
	const float FrameMs = CVarVegFrameMs.GetValueOnGameThread();
	const double Boost = bHurry ? 10.0 : FMath::Clamp(double(ReadyToBuild.Num() + DirtyClusters.Num()) / 100.0, 1.0, 4.0);
	const double BuildDeadline = FrameMs > 0.0f ? T0 + FrameMs * Boost * 0.0005 : 1e30;
	const double Deadline = FrameMs > 0.0f ? T0 + FrameMs * Boost * 0.001 : 1e30;
	int32 Spent = 0;
	int32 Built = 0;
	for (; Built < ReadyToBuild.Num(); ++Built)
	{
		FAVVegetationJobResult& Job = *ReadyToBuild[Built];
		if (Built > 0 && (Spent + Job.Num > Budget || FPlatformTime::Seconds() >= BuildDeadline))
		{
			break;
		}
		if (Wanted.Contains(Job.Key) && !Chunks.Contains(Job.Key))
		{
			BuildChunk(Job);
			Spent += Job.Num;
		}
	}
	ReadyToBuild.RemoveAt(0, Built, EAllowShrinking::No);
	RebuildDirtyClusters(Budget, Deadline);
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

void UAVVegetationSubsystem::BuildChunk(FAVVegetationJobResult& R)
{
	const FAVTerrainChunkInfo* Info = Wanted.Find(R.Key);
	if (!Info)
	{
		return;
	}
	FChunkVegetation& Chunk = Chunks.Add(R.Key);
	Chunk.Lod = R.Lod;
	Chunk.Column = Info->Column;
	Chunk.Serial = ++NextChunkSerial;
	Chunk.Dir = (Info->Corners[0] + Info->Corners[1] + Info->Corners[2] + Info->Corners[3]).GetSafeNormal();
	Chunk.ChunkAngle = (Info->Corners[1] - Info->Corners[0]).Length();
	Chunk.AnchorM = R.Anchor;
	Chunk.Cluster = ClusterKeyFor(Chunk.Lod, Chunk.Dir, Chunk.ChunkAngle);
	Chunk.Transforms = MoveTemp(R.Transforms); // placed on the worker
	Chunk.Instances = R.Num;
	Chunk.bCollides = R.bCollides;
	for (const TPair<int32, FVector3f>& P : R.Sizes)
	{
		if (Visuals.IsValidIndex(P.Key))
		{
			FTypeVisual& V = Visuals[P.Key];
			V.PlantedMin = V.Planted > 0 ? FMath::Min(V.PlantedMin, P.Value.Y) : P.Value.Y;
			V.PlantedMax = FMath::Max(V.PlantedMax, P.Value.Z);
			V.Planted += int32(P.Value.X);
		}
	}
	TotalInstances += Chunk.Instances;
	bCollidersDirty |= Chunk.bCollides;

	FCluster& Cluster = Clusters.FindOrAdd(Chunk.Cluster);
	if (Cluster.Chunks.IsEmpty())
	{
		Cluster.AnchorM = R.Anchor;
	}
	Cluster.Chunks.Add(R.Key);
	MarkChanged(Chunk.Cluster, Cluster);
}

void UAVVegetationSubsystem::MarkChanged(uint64 Key, FCluster& Cluster)
{
	bool bKnown = false;
	DirtyClusters.Add(Key, &bKnown);
	Cluster.ChangedLast = FPlatformTime::Seconds();
	if (!bKnown)
	{
		Cluster.ChangedFirst = Cluster.ChangedLast;
	}
}

void UAVVegetationSubsystem::RebuildDirtyClusters(int32 InstanceBudget, double Deadline)
{
	int32 Spent = 0;
	const double Now = FPlatformTime::Seconds();
	const double Settle = FMath::Max(0.0, double(CVarVegSettleMs.GetValueOnGameThread())) * 0.001;
	// Nearest first: a gap there shows most, and in the set's own order one could wait behind the whole backlog.
	TArray<TPair<double, uint64>> Order;
	Order.Reserve(DirtyClusters.Num());
	for (const uint64 Key : DirtyClusters)
	{
		const FCluster* Cluster = Clusters.Find(Key);
		Order.Emplace(Cluster && bHaveRingCamera ? (Cluster->AnchorM - CoverEyeM).SquaredLength() : 0.0, Key);
	}
	Order.Sort([](const TPair<double, uint64>& A, const TPair<double, uint64>& B) { return A.Key < B.Key; });
	for (const TPair<double, uint64>& Next : Order)
	{
		const uint64 Key = Next.Value;
		FCluster* Cluster = Clusters.Find(Key);
		if (Cluster)
		{
			if (Now - Cluster->ChangedLast < Settle && Now - Cluster->ChangedFirst < 4.0 * Settle)
			{
				continue; // more of its chunks are on their way
			}
			int32 Cost = 0;
			for (uint64 C : Cluster->Chunks)
			{
				if (const FChunkVegetation* V = Chunks.Find(C))
				{
					Cost += V->Instances;
				}
			}
			if (Spent > 0 && FPlatformTime::Seconds() >= Deadline)
			{
				break;
			}
			if (Spent > 0 && Spent + Cost > InstanceBudget)
			{
				continue;
			}
			Spent += FMath::Max(Cost, 1);
			if (!RebuildCluster(Key, *Cluster, Deadline))
			{
				break; // stays dirty and goes on next frame
			}
			// Only now are these plants on screen. The chunks they replace wait for this, not for
			// BuildChunk: with rebuilds spread over frames, trees would be gone for a few of them.
			for (uint64 C : Cluster->Chunks)
			{
				bHandoverChanged |= Awaited.Remove(C) > 0;
			}
			if (Cluster->Chunks.IsEmpty())
			{
				Clusters.Remove(Key);
			}
		}
		DirtyClusters.Remove(Key);
	}
}

void UAVVegetationSubsystem::MeasureCluster(FCluster& Cluster) const
{
	FBox3d Box(ForceInit);
	double Half = 0.0;
	for (uint64 Key : Cluster.Chunks)
	{
		if (const FChunkVegetation* V = Chunks.Find(Key))
		{
			Box += V->AnchorM;
			Half = FMath::Max(Half, V->ChunkAngle * V->AnchorM.Length() * 0.75); // half the diagonal
		}
	}
	Cluster.MiddleM = Box.IsValid ? Box.GetCenter() : Cluster.AnchorM;
	Cluster.RadiusM = (Box.IsValid ? Box.GetExtent().Length() : 0.0) + Half;
	Cluster.SpreadM = AV::Vegetation::PlantSpread(Half / 0.75) - Half;
}

uint64 UAVVegetationSubsystem::WantsRanges(const FCluster& Cluster) const
{
	if (!bHaveRingCamera || !CVarVegMakeInRange.GetValueOnGameThread())
	{
		return ~uint64(0);
	}
	const double Nearest = FMath::Max((Cluster.MiddleM - CoverEyeM).Length() - Cluster.RadiusM - Cluster.SpreadM, 0.0);
	const double Density = CVarVegDensity.GetValueOnGameThread();
	const double TreeReach = AV::Vegetation::MadeReach(AirReach, CVarVegAirReach.GetValueOnGameThread());
	uint64 Out = 0;
	for (int32 I = 0; I < DrawRanges.Num(); ++I)
	{
		const FDrawRange& D = DrawRanges[I];
		const double ReachM = (D.bTree ? AV::Vegetation::TreeCull(D.CullM, TreeReach) : double(D.CullM)) * Density;
		const uint64 Bit = uint64(1) << I;
		Out |= AV::Vegetation::WantsCover((Cluster.Asked & Bit) != 0, Nearest, ReachM, CoverMarginM) ? Bit : 0;
	}
	return Out;
}

bool UAVVegetationSubsystem::WantsCover(const FCluster& Cluster) const
{
	if (!bHaveRingCamera)
	{
		return true;
	}
	const double Nearest = FMath::Max((Cluster.MiddleM - CoverEyeM).Length() - Cluster.RadiusM, 0.0);
	return AV::Vegetation::WantsCover(Cluster.bCoverAsked, Nearest, CoverReachM * CVarVegDensity.GetValueOnGameThread(), CoverMarginM);
}

bool UAVVegetationSubsystem::RebuildCluster(uint64 ClusterKey, FCluster& Cluster, double Deadline)
{
	// What each component should hold: a sum over its chunks, so their order does not matter.
	TMap<int32, uint64> Signatures;
	int32 Instances = 0;
	MeasureCluster(Cluster);
	Cluster.bCoverAsked = WantsCover(Cluster);
	Cluster.Asked = WantsRanges(Cluster);
	for (uint64 C : Cluster.Chunks)
	{
		if (const FChunkVegetation* V = Chunks.Find(C))
		{
			for (const TPair<int32, TArray<FTransform>>& P : V->Transforms)
			{
				if (!Cluster.bCoverAsked && SlotMeshes.IsValidIndex(P.Key) && Visuals.IsValidIndex(SlotMeshes[P.Key].Type) && Visuals[SlotMeshes[P.Key].Type].bGroundCover)
				{
					continue; // too far off to be drawn: made when the camera comes near (UpdateCameraRings)
				}
				if (const int32 Range = SlotMeshes.IsValidIndex(P.Key) ? SlotMeshes[P.Key].Range : INDEX_NONE; Range != INDEX_NONE && (Cluster.Asked & (uint64(1) << Range)) == 0)
				{
					continue; // the same for logs, rocks, bushes and trees
				}
				Signatures.FindOrAdd(P.Key) += AV::Mix64(V->Serial);
				Instances += P.Value.Num();
			}
		}
	}

	const FVector3d AnchorCm = Cluster.AnchorM * AV::MetresToUU;
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const FVector AnchorUU = Frames ? Frames->FrameLocalToEngine(AV::DVec3{Cluster.AnchorM.X, Cluster.AnchorM.Y, Cluster.AnchorM.Z}) : FVector(AnchorCm);
	int32 Filled = 0;
	for (const TPair<int32, uint64>& P : Signatures)
	{
		const int32 Slot = P.Key;
		if (!SlotMeshes.IsValidIndex(Slot) || !Visuals.IsValidIndex(SlotMeshes[Slot].Type))
		{
			continue;
		}
		TObjectPtr<UInstancedStaticMeshComponent>* Existing = Cluster.Components.Find(P.Key);
		UInstancedStaticMeshComponent* C = Existing ? Existing->Get() : nullptr;
		if (const uint64* Shown = Cluster.Contents.Find(P.Key); C && Shown && *Shown == P.Value)
		{
			continue; // most of a cluster: one new chunk brings only some of its species
		}
		if (Filled > 0 && FPlatformTime::Seconds() >= Deadline)
		{
			return false; // the finished components are skipped next time
		}
		++Filled;
		TArray<FTransform> Transforms;
		for (uint64 Key : Cluster.Chunks)
		{
			const FChunkVegetation* V = Chunks.Find(Key);
			if (const TArray<FTransform>* T = V ? V->Transforms.Find(P.Key) : nullptr)
			{
				AppendRelative(*T, AnchorCm, Transforms);
			}
		}
		if (C)
		{
			C->ClearInstances();
		}
		else
		{
			C = AcquireComponent(SlotMeshes[Slot], int32(ClusterKey >> 56));
			if (!C)
			{
				continue;
			}
			Cluster.Components.Add(P.Key, C);
		}
		Cluster.Contents.Add(P.Key, P.Value);
		C->SetWorldLocation(AnchorUU);
		C->AddInstances(Transforms, /*bShouldReturnIndices*/ false, /*bWorldSpace*/ false, /*bUpdateNavigation*/ false);
		C->SetVisibility(true);
		C->UpdateBounds();
		ApplyVisibility(C, SlotMeshes[Slot]);
	}

	// Components whose key vanished go back to the pool.
	for (auto It = Cluster.Components.CreateIterator(); It; ++It)
	{
		if (!Signatures.Contains(It.Key()))
		{
			ReleaseComponent(It.Value());
			Cluster.Contents.Remove(It.Key());
			It.RemoveCurrent();
		}
	}
	Cluster.Instances = Instances;
	return true;
}

void UAVVegetationSubsystem::AppendRelative(TConstArrayView<FTransform> In, const FVector3d& AnchorCm, TArray<FTransform>& Out)
{
	Out.Reserve(Out.Num() + In.Num());
	for (const FTransform& T : In)
	{
		FTransform& L = Out.Add_GetRef(T);
		L.SetTranslation(T.GetTranslation() - AnchorCm);
	}
}

// --- Collision ----------------------------------------------------------------------------------------

UInstancedStaticMeshComponent* UAVVegetationSubsystem::AcquireCollider(UStaticMesh* Mesh)
{
	UInstancedStaticMeshComponent* C = nullptr;
	if (!PoolColliders.IsEmpty())
	{
		C = PoolColliders.Pop(EAllowShrinking::No);
	}
	else if (VegetationActor)
	{
		C = NewObject<UInstancedStaticMeshComponent>(VegetationActor, MakeUniqueObjectName(VegetationActor, UInstancedStaticMeshComponent::StaticClass(), TEXT("VegCollider")));
		C->SetMobility(EComponentMobility::Movable);
		C->SetupAttachment(VegetationActor->GetRootComponent());
		C->SetVisibility(false); // never drawn: the cluster components do that
		C->SetHiddenInGame(true);
		C->SetCastShadow(false);
		C->SetVisibleInRayTracing(false);
		C->bAffectDistanceFieldLighting = false;
		C->SetCanEverAffectNavigation(false);
		C->SetCollisionEnabled(ECollisionEnabled::NoCollision);
		C->RegisterComponent();
	}
	if (C)
	{
		C->SetStaticMesh(Mesh);
		C->SetCollisionProfileName(UCollisionProfile::BlockAll_ProfileName);
		C->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics);
	}
	return C;
}

const UAVVegetationSubsystem::FSolidShape& UAVVegetationSubsystem::SolidShapeFor(int32 Slot)
{
	if (const FSolidShape* Known = SolidShapes.Find(Slot))
	{
		return *Known;
	}
	FSolidShape& Out = SolidShapes.Add(Slot);
	UStaticMesh* Mesh = SlotMeshes[Slot].Mesh;
	const FTypeVisual& V = Visuals[SlotMeshes[Slot].Type];
	Out.Mesh = Mesh;
	UBodySetup* Body = Mesh ? Mesh->GetBodySetup() : nullptr;
	const int32 Simple = Body ? Body->AggGeom.GetElementCount() : 0;
	const bool bComplex = Body && Body->GetCollisionTraceFlag() == CTF_UseComplexAsSimple;
	const FBox Box = Mesh ? Mesh->GetBoundingBox() : FBox(ForceInit);
	const float Height = float(Box.Max.Z);
	if (!Mesh || V.bGenerated || V.PivotLift > 0.0f || Height <= 0.0f)
	{
		return Out; // ours, with shapes of their own
	}
	if (V.bTree)
	{
		// The vertices near the ground. They are in memory when the game runs from the editor's files.
		std::vector<AV::Render::Trunk::Point> Band;
		const FStaticMeshRenderData* Render = Mesh->GetRenderData();
		if ((!FPlatformProperties::RequiresCookedData() || Mesh->bAllowCPUAccess) && Render && Render->LODResources.Num() > 0)
		{
			const FPositionVertexBuffer& Points = Render->LODResources[0].VertexBuffers.PositionVertexBuffer;
			const uint32 Num = Points.GetVertexData() ? Points.GetNumVertices() : 0;
			for (uint32 I = 0; I < Num; ++I)
			{
				const FVector3f& P = Points.VertexPosition(I);
				if (P.Z > AV::Render::Trunk::BandLow * Height && P.Z < AV::Render::Trunk::BandHigh * Height)
				{
					Band.push_back({P.X, P.Y, P.Z});
				}
			}
		}
		const AV::Render::Trunk::Shape Trunk = AV::Render::Trunk::Measure(Band, Height);
		// A shape of its own is kept unless it is a box around the crown, which would stop a walker metres away.
		const FVector Own = Simple > 0 ? Body->AggGeom.CalcAABB(FTransform::Identity).GetExtent() : FVector::ZeroVector;
		const bool bAroundCrown = FMath::Max(Own.X, Own.Y) > 6.0 * Trunk.Radius;
		if (!bComplex && (Simple == 0 || bAroundCrown))
		{
			if (!TrunkShape)
			{
				TrunkShape = LoadObject<UStaticMesh>(nullptr, TEXT("/Engine/BasicShapes/Cylinder.Cylinder")); // 1 m across, 1 m high
			}
			if (TrunkShape)
			{
				const double Bottom = -100.0, Top = 0.6 * Height;
				Out.Mesh = TrunkShape;
				Out.bStandIn = true;
				Out.Centre = FVector(Trunk.X, Trunk.Y, 0.5 * (Bottom + Top));
				Out.Scale = FVector(Trunk.Radius / 50.0, Trunk.Radius / 50.0, (Top - Bottom) / 100.0);
			}
		}
		UE_LOG(LogAetherVoxel, Log, TEXT("AVRender: %s is solid by %s (%d shapes of its own, trunk radius %.0f cm %s, %.1f m high)."), *Mesh->GetName(),
			Out.bStandIn ? TEXT("a cylinder at its trunk") : TEXT("its own shapes"), Simple, Trunk.Radius, Trunk.bMeasured ? TEXT("measured") : TEXT("from the height"), Height * 0.01f);
	}
	else if (Body && Simple == 0 && !bComplex)
	{
		// A rock or cactus without shapes: its triangles. They are cooked with the mesh either way, only sweeps
		// ignore them. For this run only; the asset is not saved.
		Body->CollisionTraceFlag = CTF_UseComplexAsSimple;
		UE_LOG(LogAetherVoxel, Log, TEXT("AVRender: %s has no collision shapes: solid by its triangles."), *Mesh->GetName());
	}
	return Out;
}

void UAVVegetationSubsystem::ReleaseColliders(uint64 Key)
{
	FChunkColliders Set;
	if (!Colliders.RemoveAndCopyValue(Key, Set))
	{
		return;
	}
	for (UInstancedStaticMeshComponent* C : Set.Components)
	{
		if (C)
		{
			C->ClearInstances();
			C->SetCollisionEnabled(ECollisionEnabled::NoCollision);
			PoolColliders.Add(C);
		}
	}
}

void UAVVegetationSubsystem::UpdateColliders()
{
	AV_SCOPE_CYCLE(STAT_AV_VegetationCollision, VegetationCollision);
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const APlayerController* PC = GetWorld() ? GetWorld()->GetFirstPlayerController() : nullptr;
	if (!Frames || !PC || !PC->PlayerCameraManager)
	{
		return;
	}
	const AV::DVec3 P = Frames->EngineToFrameLocal(PC->PlayerCameraManager->GetCameraLocation());
	const FVector3d Eye(P.X, P.Y, P.Z);
	const double Radius = FMath::Clamp(double(CVarVegCollisionDistance.GetValueOnGameThread()), 10.0, 1000.0);
	const int32 MaxLod = CVarVegCollisionLod.GetValueOnGameThread();
	// Look ahead by the speed the player moves at, so neither a sprint nor a take-off run outpaces the bodies.
	const double Now = GetWorld()->GetTimeSeconds();
	if (const double Dt = Now - LastEyeTime; Dt > 0.0)
	{
		const FVector3d Moved = (Eye - LastEye) / Dt;
		EyeVelocity = Moved.SizeSquared() < FMath::Square(400.0) ? FMath::Lerp(EyeVelocity, Moved, FMath::Min(1.0, Dt * 5.0)) : FVector3d::ZeroVector; // faster: a jump, or high flight
		LastEye = Eye;
		LastEyeTime = Now;
	}
	const FVector3d Ahead = Eye + (EyeVelocity * 1.5).GetClampedToMaxSize(Radius);
	const auto Distance = [&](const FVector3d& At) // to the way the player goes in the next moments
	{
		return FMath::PointDistToSegment(At, Eye, Ahead);
	};
	const auto InReach = [&](const FChunkVegetation& V, double Reach)
	{
		return V.Lod <= MaxLod && Distance(V.AnchorM) < Reach;
	};
	if (bCollidersDirty || FVector3d::DistSquared(Eye, ColliderEye) > FMath::Square(4.0))
	{
		bCollidersDirty = false;
		ColliderEye = Eye;
		TArray<TPair<double, uint64>> Near;
		for (const TPair<uint64, FChunkVegetation>& It : Chunks)
		{
			if (It.Value.bCollides && InReach(It.Value, Radius))
			{
				const FChunkColliders* Have = Colliders.Find(It.Key);
				if (!Have || Have->Serial != It.Value.Serial || !Have->bComplete)
				{
					Near.Emplace(-Distance(It.Value.AnchorM), It.Key);
				}
			}
		}
		Near.Sort([](const TPair<double, uint64>& A, const TPair<double, uint64>& B) { return A.Key < B.Key; });
		ColliderQueue.Reset(Near.Num());
		for (const TPair<double, uint64>& N : Near)
		{
			ColliderQueue.Add(N.Value); // nearest last: popped first
		}
		bColliderDrops = true;
	}

	const double FillStart = FPlatformTime::Seconds();
	int32 Filled = 0;
	while (!ColliderQueue.IsEmpty())
	{
		const uint64 Key = ColliderQueue.Last();
		const FChunkVegetation* V = Chunks.Find(Key);
		if (!V)
		{
			ColliderQueue.Pop(EAllowShrinking::No);
			continue;
		}
		if (const FChunkColliders* Have = Colliders.Find(Key); Have && Have->Serial != V->Serial)
		{
			ReleaseColliders(Key);
			++Filled; // takes its time too
		}
		FChunkColliders& Set = Colliders.FindOrAdd(Key);
		Set.Serial = V->Serial;
		const FVector3d AnchorCm = V->AnchorM * AV::MetresToUU;
		// What the player can reach within seconds must not wait for the budget.
		const double Deadline = FillStart + (Distance(V->AnchorM) < 40.0 ? 0.003 : 0.0005);
		for (const TPair<int32, TArray<FTransform>>& T : V->Transforms)
		{
			if (Set.Slots.Contains(T.Key) || !SlotMeshes.IsValidIndex(T.Key) || !Visuals.IsValidIndex(SlotMeshes[T.Key].Type) || !Visuals[SlotMeshes[T.Key].Type].bCollision)
			{
				continue;
			}
			// A body takes 0.1 to 0.3 ms to make, and a stand of trees is a hundred of them: a slot at a time came to 25 ms
			// in one frame (Kanpeki). So a few bodies at a time, and the rest of the slot next frame.
			constexpr int32 Batch = 4;
			const FSolidShape Solid = SolidShapeFor(T.Key);
			if (Set.FillingSlot != T.Key)
			{
				Set.FillingSlot = T.Key;
				Set.FillingNext = 0;
				Set.Filling = nullptr;
			}
			while (Set.FillingNext < T.Value.Num())
			{
				if (Filled > 0 && FPlatformTime::Seconds() >= Deadline)
				{
					return; // goes on here next frame
				}
				++Filled;
				if (!Set.Filling)
				{
					Set.Filling = AcquireCollider(Solid.Mesh);
					if (!Set.Filling)
					{
						break;
					}
					Set.Filling->SetWorldLocation(Frames->FrameLocalToEngine(AV::DVec3{V->AnchorM.X, V->AnchorM.Y, V->AnchorM.Z}));
					Set.Components.Add(Set.Filling);
				}
				const int32 Num = FMath::Min(Batch, T.Value.Num() - Set.FillingNext);
				TArray<FTransform> Local;
				AppendRelative(MakeArrayView(T.Value).Slice(Set.FillingNext, Num), AnchorCm, Local);
				if (Solid.bStandIn)
				{
					const FTransform StandIn(FQuat::Identity, Solid.Centre, Solid.Scale);
					for (FTransform& L : Local)
					{
						L = StandIn * L;
					}
				}
				Set.Filling->AddInstances(Local, /*bShouldReturnIndices*/ false, /*bWorldSpace*/ false, /*bUpdateNavigation*/ false);
				Set.FillingNext += Num;
			}
			Set.Slots.Add(T.Key);
			Set.FillingSlot = INDEX_NONE;
			Set.Filling = nullptr;
		}
		Set.bComplete = true;
		ColliderQueue.Pop(EAllowShrinking::No);
	}

	// Only once everything near is solid: a chunk that changed its detail is never without both.
	if (bColliderDrops && Filled == 0)
	{
		TArray<uint64> Drop;
		for (const TPair<uint64, FChunkColliders>& It : Colliders)
		{
			const FChunkVegetation* V = Chunks.Find(It.Key);
			if (!V || !InReach(*V, Radius * 1.25))
			{
				Drop.Add(It.Key);
				if (Drop.Num() >= 4)
				{
					break;
				}
			}
		}
		for (uint64 Key : Drop)
		{
			ReleaseColliders(Key);
		}
		bColliderDrops = Drop.Num() >= 4;
	}
}

void UAVVegetationSubsystem::ReportSizes() const
{
	const TConstArrayView<FAVVegetationType> Types = Surface ? Surface->GetVegetationTypes() : TConstArrayView<FAVVegetationType>();
	int32 Outside = 0, Listed = 0;
	TSet<FName> Seen;
	for (int32 T = 0; T < Types.Num() && T < Visuals.Num(); ++T)
	{
		const FTypeVisual& V = Visuals[T];
		if (V.Meshes.IsEmpty())
		{
			continue;
		}
		FString Meshes;
		for (int32 M = 0; M < V.Meshes.Num(); ++M)
		{
			Meshes += FString::Printf(TEXT("%s%s %.0f cm"), M > 0 ? TEXT(", ") : TEXT(""), *GetNameSafe(V.Meshes[M]), V.MeshSizes.IsValidIndex(M) ? V.MeshSizes[M] * 100.0f : 0.0f);
		}
		if (V.SizeMax <= 0.0f)
		{
			if (!Seen.Contains(Types[T].Name))
			{
				UE_LOG(LogAetherVoxel, Log, TEXT("AVPlantSizes: %-20s no size listed, scale %.2f-%.2f x %.2f | %s"), *Types[T].Name.ToString(), Types[T].MinScale, Types[T].MaxScale, V.ScaleMultiplier, *Meshes);
			}
			Seen.Add(Types[T].Name);
			continue;
		}
		++Listed;
		// A smaller variant may stand at half the range's low end (ScaleFor).
		const bool bOk = V.Planted == 0 || (V.PlantedMin >= V.SizeMin * 0.499f && V.PlantedMax <= V.SizeMax * 1.001f);
		Outside += bOk ? 0 : 1;
		UE_LOG(LogAetherVoxel, Log, TEXT("AVPlantSizes: %-20s real %.2f-%.2f m (%s) | planted %d: %.2f-%.2f m %s | meshes as authored: %s"), *Types[T].Name.ToString(), V.SizeMin, V.SizeMax,
			V.bRock ? TEXT("longest side") : TEXT("height"), V.Planted, V.PlantedMin, V.PlantedMax, bOk ? TEXT("ok") : TEXT("OUTSIDE"), *Meshes);
	}
	UE_LOG(LogAetherVoxel, Log, TEXT("AVPlantSizes: %s, %d species entries with a listed size, %d outside their range."), Outside == 0 ? TEXT("PASS") : TEXT("FAIL"), Listed, Outside);
}

void UAVVegetationSubsystem::CheckSolid()
{
	UWorld* World = GetWorld();
	const APlayerController* PC = World ? World->GetFirstPlayerController() : nullptr;
	const APawn* Player = PC ? PC->GetPawn() : nullptr;
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	if (!Player || !Frames)
	{
		return;
	}
	float Radius = 0.0f, HalfHeight = 0.0f;
	Player->GetSimpleCollisionCylinder(Radius, HalfHeight);
	const FCollisionShape Capsule = FCollisionShape::MakeCapsule(Radius, HalfHeight);
	const AV::DVec3 Here = Frames->EngineToFrameLocal(Player->GetActorLocation());
	const FVector3d Me = FVector3d(Here.X, Here.Y, Here.Z) * AV::MetresToUU;

	// The nearest three of every mesh that should be solid.
	struct FPlant
	{
		double Distance = 0.0;
		uint64 Chunk = 0;
		FTransform At; // frame-local centimetres
	};
	TMap<int32, TArray<FPlant>> Near;
	for (const TPair<uint64, FChunkVegetation>& It : Chunks)
	{
		if (!It.Value.bCollides || FVector3d::Distance(It.Value.AnchorM * AV::MetresToUU, Me) > 200.0 * AV::MetresToUU)
		{
			continue;
		}
		for (const TPair<int32, TArray<FTransform>>& T : It.Value.Transforms)
		{
			if (!SlotMeshes.IsValidIndex(T.Key) || !Visuals.IsValidIndex(SlotMeshes[T.Key].Type) || !Visuals[SlotMeshes[T.Key].Type].bCollision)
			{
				continue;
			}
			TArray<FPlant>& Best = Near.FindOrAdd(T.Key);
			for (const FTransform& At : T.Value)
			{
				const double D = FVector3d::Distance(At.GetLocation(), Me);
				if (D < 60.0 * AV::MetresToUU && (Best.Num() < 3 || D < Best.Last().Distance))
				{
					Best.Add({D, It.Key, At});
					Best.Sort([](const FPlant& A, const FPlant& B) { return A.Distance < B.Distance; });
					Best.SetNum(FMath::Min(Best.Num(), 3));
				}
			}
		}
	}

	int32 Checked = 0, Failed = 0;
	for (const TPair<int32, TArray<FPlant>>& Slot : Near)
	{
		const FSolidShape Solid = SolidShapeFor(Slot.Key);
		const FTypeVisual& Visual = Visuals[SlotMeshes[Slot.Key].Type];
		const UStaticMesh* Mesh = SlotMeshes[Slot.Key].Mesh;
		if (!Mesh || !Solid.Mesh)
		{
			continue;
		}
		for (const FPlant& P : Slot.Value)
		{
			const FVector3d BaseM = P.At.GetLocation() * AV::UUToMetres;
			const FVector Base = Frames->FrameLocalToEngine(AV::DVec3{BaseM.X, BaseM.Y, BaseM.Z});
			const FVector Up = FVector(P.At.GetLocation()).GetSafeNormal(); // out from the planet's centre
			const FVector E1 = FVector::VectorPlaneProject(FMath::Abs(Up.Z) < 0.9 ? FVector::UpVector : FVector::ForwardVector, Up).GetSafeNormal();
			const FVector E2 = FVector::CrossProduct(Up, E1);
			const FQuat Upright = FQuat::FindBetweenNormals(FVector::UpVector, Up);
			const FBox Box = Mesh->GetBoundingBox().TransformBy(FTransform(P.At.GetRotation(), FVector::ZeroVector, P.At.GetScale3D()));
			const double Wide = Visual.bTree ? 0.0 : Box.GetExtent().Size();
			const FVector Target = Base + Up * (HalfHeight + 15.0); // a step above the ground it stands on
			const double From = Wide + 3.0 * AV::MetresToUU;
			// Where this plant's own instance sits, to tell it from its neighbours in the same component.
			const FVector Body = Base + (Solid.bStandIn ? P.At.TransformVector(Solid.Centre) : FVector::ZeroVector);

			const FChunkColliders* Set = Colliders.Find(P.Chunk);
			int32 Stopped = 0, Through = 0, Blocked = 0;
			double Nearest = 1.0e9, Farthest = 0.0;
			FString By;
			for (int32 K = 0; K < 8; ++K)
			{
				const double A = UE_DOUBLE_TWO_PI * K / 8.0;
				const FVector Start = Target + (E1 * FMath::Cos(A) + E2 * FMath::Sin(A)) * From;
				FCollisionQueryParams Params(SCENE_QUERY_STAT(AVVegetationSolid), false, Player);
				bool bDone = false;
				for (int32 Try = 0; Try < 16 && !bDone; ++Try) // the ground and other meshes are looked past
				{
					FHitResult Hit;
					if (!World->SweepSingleByChannel(Hit, Start, Target, Upright, ECC_Pawn, Capsule, Params))
					{
						++Through;
						bDone = true;
						break;
					}
					UInstancedStaticMeshComponent* C = Cast<UInstancedStaticMeshComponent>(Hit.GetComponent());
					FTransform Instance;
					if (C && Set && Set->Components.Contains(C) && C->GetStaticMesh() == Solid.Mesh && C->GetInstanceTransform(Hit.Item, Instance, /*bWorldSpace*/ true))
					{
						if (FVector::DistSquared(Instance.GetLocation(), Body) < FMath::Square(10.0))
						{
							const double D = FVector::VectorPlaneProject(Hit.Location - Base, Up).Size();
							Nearest = FMath::Min(Nearest, D);
							Farthest = FMath::Max(Farthest, D);
							By = C->GetStaticMesh()->GetName();
							++Stopped;
						}
						else
						{
							++Blocked; // a neighbour of the same kind stands in between
						}
						bDone = true;
					}
					else if (Hit.GetComponent())
					{
						Params.AddIgnoredComponent(Hit.GetComponent());
					}
					else
					{
						break;
					}
				}
			}
			// A walker steps over what is lower than a step or two, and its sides are never met.
			const double Top = FVector::DotProduct(Up, P.At.TransformVector(Mesh->GetBoundingBox().GetCenter())) + Box.GetExtent().GetAbsMax();
			const bool bLow = !Visual.bTree && Top < 60.0;
			const bool bOk = bLow || (Through == 0 && Stopped > 0);
			++Checked;
			Failed += bOk ? 0 : 1;
			UE_LOG(LogAetherVoxel, Log, TEXT("AV.Vegetation.Solid: %s %s %s, %.0f m away, scale %.2f: stopped from %d of 8 sides (%d behind a neighbour, %d got through) by %s, %.2f to %.2f m from its middle%s%s."),
				bOk ? TEXT("PASS") : TEXT("FAIL"), Visual.bTree ? TEXT("tree") : TEXT("rock"), *Mesh->GetName(), P.Distance * AV::UUToMetres, P.At.GetScale3D().X, Stopped, Blocked, Through,
				By.IsEmpty() ? TEXT("nothing") : (Solid.bStandIn ? TEXT("a trunk cylinder") : *By), Stopped ? Nearest * AV::UUToMetres : 0.0, Farthest * AV::UUToMetres,
				bLow ? TEXT(", low enough to step over") : TEXT(""), Set && Set->bComplete ? TEXT("") : TEXT(", its bodies are NOT THERE YET"));
		}
	}
	UE_LOG(LogAetherVoxel, Log, TEXT("AV.Vegetation.Solid: %s, %d plants and rocks of %d meshes checked, %d not solid."), Checked > 0 && Failed == 0 ? TEXT("PASS") : TEXT("FAIL"), Checked, Near.Num(), Failed);
}

void UAVVegetationSubsystem::CheckKept() const
{
	// Visuals is no UPROPERTY, so whatever it points at must be held elsewhere (LoadedMeshes, LoadedMaterials,
	// PlaceholderMaterials). Weak pointers and names only: after the collection its own pointers may be dead.
	struct FUsed
	{
		TWeakObjectPtr<const UObject> Asset;
		FString Name;
	};
	TArray<FUsed> Used;
	const auto Add = [&Used](const UObject* Asset)
	{
		if (Asset)
		{
			Used.Add({Asset, Asset->GetPathName()});
		}
	};
	for (const FTypeVisual& V : Visuals)
	{
		for (const TObjectPtr<UStaticMesh>& M : V.Meshes)
		{
			Add(M);
		}
		Add(V.OverrideMaterial);
	}
	CollectGarbage(GARBAGE_COLLECTION_KEEPFLAGS);
	int32 Lost = 0;
	for (const FUsed& U : Used)
	{
		if (!U.Asset.IsValid())
		{
			++Lost;
			UE_LOG(LogAetherVoxel, Error, TEXT("AV.Vegetation.KeepCheck: %s is gone; the next plant that uses it crashes the game."), *U.Name);
		}
	}
	UE_LOG(LogAetherVoxel, Log, TEXT("AV.Vegetation.KeepCheck: %s, %d meshes and materials in use, %d lost."), Lost == 0 && !Used.IsEmpty() ? TEXT("PASS") : TEXT("FAIL"), Used.Num(), Lost);
}

void UAVVegetationSubsystem::GotoPlant(const FString& Name)
{
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const APlayerController* PC = GetWorld() ? GetWorld()->GetFirstPlayerController() : nullptr;
	APawn* Pawn = PC ? PC->GetPawn() : nullptr;
	if (!Frames || !Pawn || !PC->PlayerCameraManager || !Surface)
	{
		return;
	}
	const TConstArrayView<FAVVegetationType> Types = Surface->GetVegetationTypes();
	const AV::DVec3 E = Frames->EngineToFrameLocal(PC->PlayerCameraManager->GetCameraLocation());
	const FVector3d Eye = FVector3d(E.X, E.Y, E.Z) * AV::MetresToUU;
	double Best = TNumericLimits<double>::Max();
	FVector3d Found = FVector3d::ZeroVector;
	const UStaticMesh* FoundMesh = nullptr;
	FVector FoundScale = FVector::OneVector;
	for (const TPair<uint64, FChunkVegetation>& Chunk : Chunks)
	{
		for (const TPair<int32, TArray<FTransform>>& T : Chunk.Value.Transforms)
		{
			const int32 Type = SlotMeshes.IsValidIndex(T.Key) ? SlotMeshes[T.Key].Type : INDEX_NONE;
			if (!Types.IsValidIndex(Type) || !Types[Type].Name.ToString().Equals(Name, ESearchCase::IgnoreCase))
			{
				continue;
			}
			for (const FTransform& I : T.Value)
			{
				if (const double D = FVector3d::DistSquared(I.GetTranslation(), Eye); D < Best)
				{
					Best = D;
					Found = I.GetTranslation();
					FoundMesh = SlotMeshes[T.Key].Mesh;
					FoundScale = I.GetScale3D();
				}
			}
		}
	}
	if (Best == TNumericLimits<double>::Max())
	{
		UE_LOG(LogAetherVoxel, Warning, TEXT("AV.Vegetation.Goto: no '%s' is planted around here now."), *Name);
		return;
	}
	const FVector At = Frames->FrameLocalToEngine(AV::DVec3{Found.X, Found.Y, Found.Z} * AV::UUToMetres);
	const FVector Up(Found.GetSafeNormal());
	const FVector Ahead = FVector::VectorPlaneProject(PC->PlayerCameraManager->GetCameraRotation().Vector(), Up).GetSafeNormal();
	const FVector From = At - Ahead * 300.0;
	FHitResult Hit;
	const FCollisionQueryParams Query(SCENE_QUERY_STAT(AVGotoPlant), true, Pawn);
	const bool bGround = GetWorld()->LineTraceSingleByChannel(Hit, From + Up * 500.0, From - Up * 500.0, ECC_WorldStatic, Query);
	Pawn->SetActorLocation((bGround ? Hit.ImpactPoint : From) + Up * 100.0, false, nullptr, ETeleportType::TeleportPhysics);
	const FVector Size = FoundMesh ? FoundMesh->GetBoundingBox().GetSize() * FoundScale : FVector::ZeroVector;
	UE_LOG(LogAetherVoxel, Display, TEXT("AV.Vegetation.Goto: %s, it was %.0f m away: %s, %.2f x %.2f x %.2f m as authored."), *Name, FMath::Sqrt(Best) * AV::UUToMetres,
		*GetNameSafe(FoundMesh), Size.X * 0.01, Size.Y * 0.01, Size.Z * 0.01);
}

void UAVVegetationSubsystem::LineUp(const FString& Only)
{
	if (IsValid(LineUpActor))
	{
		LineUpActor->Destroy();
		LineUpActor = nullptr;
		if (VegetationActor)
		{
			VegetationActor->SetActorHiddenInGame(false);
		}
		UE_LOG(LogAetherVoxel, Log, TEXT("AVPlantSizes: line-up removed"));
		return;
	}
	UWorld* World = GetWorld();
	const APlayerController* PC = World ? World->GetFirstPlayerController() : nullptr;
	const APlayerCameraManager* Camera = PC ? PC->PlayerCameraManager.Get() : nullptr;
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	if (!Camera || !Frames || !Surface)
	{
		return;
	}
	struct FPlant
	{
		int32 Type = 0;
		int32 Variant = 0;
		float Scale = 1.0f;
		float Size = 0.0f;
		float Width = 0.0f;
	};
	const TConstArrayView<FAVVegetationType> Types = Surface->GetVegetationTypes();
	TArray<FPlant> Row;
	TSet<FName> Seen;
	for (int32 T = 0; T < Types.Num() && T < Visuals.Num(); ++T)
	{
		const FTypeVisual& V = Visuals[T];
		if (V.SizeMax <= 0.0f || V.MeshSizes.IsEmpty() || V.bSea || Seen.Contains(Types[T].Name) || (!Only.IsEmpty() && !Types[T].Name.ToString().Equals(Only, ESearchCase::IgnoreCase)))
		{
			continue;
		}
		Seen.Add(Types[T].Name);
		FPlant P;
		P.Type = T;
		for (int32 M = 1; M < V.MeshSizes.Num(); ++M)
		{
			P.Variant = V.MeshSizes[M] > V.MeshSizes[P.Variant] ? M : P.Variant;
		}
		P.Scale = PlantScale(V, T, P.Variant, Types[T].MaxScale);
		P.Size = P.Scale * V.MeshSizes[P.Variant];
		const FVector Side = V.Meshes[P.Variant]->GetBoundingBox().GetSize() * FVector(V.PlaceholderSize) * 0.01 * P.Scale;
		P.Width = float(FMath::Max(Side.X, Side.Y));
		Row.Add(P);
	}
	if (Row.IsEmpty())
	{
		UE_LOG(LogAetherVoxel, Warning, TEXT("AVPlantSizes: line-up: no such plants are resolved yet; run it again once the terrain is in."));
		return;
	}
	Row.Sort([](const FPlant& A, const FPlant& B) { return A.Size < B.Size; });

	const FVector Eye = Camera->GetCameraLocation();
	const AV::DVec3 EyeLocal = Frames->EngineToFrameLocal(Eye);
	const AV::DVec3 UpLocal = EyeLocal.Normalized();
	const FVector Up(UpLocal.X, UpLocal.Y, UpLocal.Z); // engine axes == frame-local axes
	FVector Forward = Camera->GetCameraRotation().Vector();
	Forward = (Forward - Up * (Forward | Up)).GetSafeNormal();
	const FVector Right = FVector::CrossProduct(Up, Forward);
	const FQuat Stand = FRotationMatrix::MakeFromZX(Up, Forward).ToQuat();

	FActorSpawnParameters Params;
	Params.ObjectFlags |= RF_Transient;
	LineUpActor = World->SpawnActor<AActor>(AActor::StaticClass(), FTransform(Eye), Params);
	if (!LineUpActor)
	{
		return;
	}
	USceneComponent* Root = NewObject<USceneComponent>(LineUpActor, TEXT("Root"));
	LineUpActor->SetRootComponent(Root);
	if (VegetationActor)
	{
		VegetationActor->SetActorHiddenInGame(true); // reeds and trunks would stand in front of the row
	}
	Root->SetWorldLocation(Eye);
	Root->RegisterComponent();
	auto Place = [&](UStaticMesh* Mesh, UMaterialInterface* Material, double Along, double Ahead, const FVector& Scale, double LiftM)
	{
		FVector At = Eye + Right * (Along * 100.0) + Forward * (Ahead * 100.0);
		FHitResult Hit;
		FCollisionQueryParams Query(SCENE_QUERY_STAT(AVPlantLineUp), true, PC->GetPawn());
		Query.AddIgnoredActor(VegetationActor);
		if (World->LineTraceSingleByChannel(Hit, At + Up * 5000.0, At - Up * 5000.0, ECC_WorldStatic, Query))
		{
			At = Hit.ImpactPoint;
		}
		else
		{
			At -= Up * 170.0;
		}
		UStaticMeshComponent* C = NewObject<UStaticMeshComponent>(LineUpActor);
		C->SetMobility(EComponentMobility::Movable);
		C->SetStaticMesh(Mesh);
		if (Material)
		{
			C->SetMaterial(0, Material);
		}
		C->SetCollisionEnabled(ECollisionEnabled::NoCollision);
		C->SetupAttachment(Root);
		C->RegisterComponent();
		C->SetWorldTransform(FTransform(Stand, At + Up * (LiftM * 100.0), Scale));
	};
	// Three rows, each centred on the view: ankle to knee high, up to head height, and the trees.
	struct FRow { float UpTo; double Ahead; };
	const FRow Rows[] = {{0.8f, 5.0}, {4.0f, 14.0}, {1000.0f, 45.0}};
	const auto HalfWidth = [](const FPlant& P) { return FMath::Clamp(double(P.Width) * 0.5, 0.15, 6.0); };
	constexpr double Gap = 0.6; // m, with the post in it
	UStaticMesh* Post = LoadObject<UStaticMesh>(nullptr, TEXT("/Engine/BasicShapes/Cylinder.Cylinder"));
	int32 First = 0;
	for (const FRow& R : Rows)
	{
		int32 End = First;
		double Total = 0.0;
		for (; End < Row.Num() && Row[End].Size <= R.UpTo; ++End)
		{
			Total += 2.0 * HalfWidth(Row[End]) + Gap;
		}
		double Along = -0.5 * Total;
		for (int32 I = First; I < End; ++I)
		{
			const FPlant& P = Row[I];
			const FTypeVisual& V = Visuals[P.Type];
			const double Half = HalfWidth(P);
			Along += Half;
			Place(V.Meshes[P.Variant], V.OverrideMaterial, Along, R.Ahead, FVector(V.PlaceholderSize) * P.Scale, double(V.PivotLift) * P.Scale);
			UE_LOG(LogAetherVoxel, Log, TEXT("AVPlantSizes: line-up %-20s %.2f m, %.1f m right, %.0f m ahead"), *Types[P.Type].Name.ToString(), P.Size, Along, R.Ahead);
			Along += Half + 0.5 * Gap;
			if (Post)
			{
				Place(Post, nullptr, Along, R.Ahead, FVector(0.08, 0.08, 1.8), 0.9);
			}
			Along += 0.5 * Gap;
		}
		First = End;
	}
	if (!Only.IsEmpty())
	{
		const UAVWeatherSubsystem* Weather = World->GetSubsystem<UAVWeatherSubsystem>();
		const FVector Wind = Weather ? Weather->GetLocal().WindEngine : FVector::ZeroVector;
		const FVector Along = FVector::VectorPlaneProject(Wind, Up).GetSafeNormal();
		// Turn by this much before the command and the wind blows across the picture, left to right.
		const double Turn = Along.IsNearlyZero() ? 0.0 : FMath::RadiansToDegrees(FMath::Atan2(-(Along | Forward), Along | Right));
		UE_LOG(LogAetherVoxel, Log, TEXT("AVPlantSizes: %s alone: up %.4f %.4f %.4f; wind %.1f m/s along %.4f %.4f %.4f, %.2f degrees from straight up (90 = along the ground); it blows %.0f %% to the right and %.0f %% away from the camera; for a side view: AV.Player.Look 0 %.0f"),
			*Only, Up.X, Up.Y, Up.Z, Wind.Size() / AV::MetresToUU, Along.X, Along.Y, Along.Z,
			Wind.IsNearlyZero() ? 90.0 : FMath::RadiansToDegrees(FMath::Acos(FMath::Clamp(Wind.GetSafeNormal() | Up, -1.0, 1.0))),
			100.0 * (Along | Right), 100.0 * (Along | Forward), Turn);
	}
	UE_LOG(LogAetherVoxel, Log, TEXT("AVPlantSizes: line-up of %d species, posts are 1.8 m; the other plants are hidden until the command is run again"), Row.Num());
}

bool UAVVegetationSubsystem::IsPlaceReady(int32 MaxLod, FString* OutMissing) const
{
	const bool bPlants = CVarVegEnable.GetValueOnGameThread();
	if (bPlants && MaxScatterLod < 0)
	{
		if (OutMissing)
		{
			*OutMissing = TEXT("the plants' meshes");
		}
		return false;
	}
	bool bFine = false;
	int32 Bare = 0;
	int32 Unbuilt = 0;
	for (const TPair<uint64, FAVTerrainChunkInfo>& C : Wanted)
	{
		bFine |= C.Value.Lod == 0;
		Bare += bPlants && C.Value.Lod <= FMath::Min(MaxLod, MaxScatterLod) && !Chunks.Contains(C.Key) ? 1 : 0;
	}
	for (const uint64 Key : DirtyClusters)
	{
		Unbuilt += int32(Key >> 56) <= MaxLod ? 1 : 0;
	}
	if (OutMissing)
	{
		*OutMissing = FString::Printf(TEXT("%s, plants of %d chunks to scatter and %d clusters to build"), bFine ? TEXT("ground stands") : TEXT("no fine ground"), Bare, Unbuilt);
	}
	return bFine && Bare == 0 && Unbuilt == 0;
}

void UAVVegetationSubsystem::Report() const
{
	struct FRow { int32 Slot = 0; int32 Instances = 0; int32 Components = 0; int32 Hidden = 0; int32 AutoComponents = 0; int32 AutoInstances = 0; };
	TArray<FRow> Rows;
	int32 Hidden = 0;
	int32 Made = 0;
	Rows.SetNum(SlotMeshes.Num());
	for (int32 I = 0; I < Rows.Num(); ++I)
	{
		Rows[I].Slot = I;
	}
	for (const TPair<uint64, FChunkVegetation>& C : Chunks)
	{
		for (const TPair<int32, TArray<FTransform>>& P : C.Value.Transforms)
		{
			if (Rows.IsValidIndex(P.Key))
			{
				Rows[P.Key].Instances += P.Value.Num();
			}
		}
	}
	for (const TPair<uint64, FCluster>& C : Clusters)
	{
		for (const TPair<int32, TObjectPtr<UInstancedStaticMeshComponent>>& P : C.Value.Components)
		{
			if (Rows.IsValidIndex(P.Key))
			{
				Rows[P.Key].Components += 1;
				const int32 Off = P.Value && P.Value->bHiddenInGame ? 1 : 0;
				Rows[P.Key].Hidden += Off;
				Hidden += Off;
				Made += P.Value ? P.Value->GetInstanceCount() : 0;
				if (P.Value && P.Value->ShadowCacheInvalidationBehavior != EShadowCacheInvalidationBehavior::Rigid)
				{
					Rows[P.Key].AutoComponents += 1;
					Rows[P.Key].AutoInstances += P.Value->GetInstanceCount();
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
	UE_LOG(LogAetherVoxel, Display, TEXT("AV veg report: %d slots, %d instances (%d made, the others are out of range), %d components, %d of them hidden (out of range or switched off)"), Rows.Num(), TotalInstances, Made, GetComponentCount(), Hidden);
	UE_LOG(LogAetherVoxel, Display, TEXT("AV veg  %-22s %-40s %-7s %6s %9s %6s %6s %6s %8s"), TEXT("type"), TEXT("mesh"), TEXT("kind"), TEXT("nanite"), TEXT("instances"), TEXT("comps"), TEXT("hidden"), TEXT("shadow"), TEXT("cull m"));
	UE_LOG(LogAetherVoxel, Display, TEXT("AV veg  (each row ends with: Auto comps / Auto instances = components that keep swaying shadows)"));
	for (const FRow& R : Rows)
	{
		const UStaticMesh* M = SlotMeshes[R.Slot].Mesh;
		const int32 T = SlotMeshes[R.Slot].Type;
		const FTypeVisual* V = Visuals.IsValidIndex(T) ? &Visuals[T] : nullptr;
		const FString TypeName = Types.IsValidIndex(T) ? Types[T].Name.ToString() : FString::FromInt(T);
		const FString Kind = Types.IsValidIndex(T) ? StaticEnum<EAVVegetationKind>()->GetNameStringByValue(int64(Types[T].Kind)) : TEXT("?");
		UE_LOG(LogAetherVoxel, Display, TEXT("AV veg  %-22s %-40s %-7s %6s %9d %6d %6d %6s %8.0f  auto %d / %d"), *TypeName, M ? *M->GetName() : TEXT("(none)"), *Kind,
			M && M->HasValidNaniteData() ? TEXT("yes") : TEXT("NO"), R.Instances, R.Components, R.Hidden, V && V->bCastShadow ? TEXT("yes") : TEXT("no"), V ? V->CullDistance * SlotMeshes[R.Slot].Reach : 0.0f, R.AutoComponents, R.AutoInstances);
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

bool UAVVegetationSubsystem::ApplyCullDistance(UInstancedStaticMeshComponent* C, const FMeshSlot& Slot) const
{
	const float Cull = CullDistanceUU(Slot);
	if (C->InstanceStartCullDistance == int32(Cull * 0.8f) && C->InstanceEndCullDistance == int32(Cull))
	{
		return false;
	}
	C->SetCullDistances(int32(Cull * 0.8f), int32(Cull));
	return true;
}

void UAVVegetationSubsystem::ApplyRenderSettings(UInstancedStaticMeshComponent* C, const FMeshSlot& Slot, int32 ClusterLod) const
{
	const FTypeVisual& V = Visuals[Slot.Type];
	const bool bShadowLod = ClusterLod <= CVarVegShadowLod.GetValueOnGameThread();
	ApplyCullDistance(C, Slot);
	C->SetCastShadow(V.bCastShadow && bShadowLod);
	// Foliage sway (weather wind) only near the camera.
	// (The engine reads 0 as "never stop swaying", so nowhere is a distance of one centimetre.)
	float WindM = CVarWindDistance.GetValueOnGameThread();
	if (const float GrassM = CVarGrassWindDistance.GetValueOnGameThread(); V.bGroundCover && GrassM >= 0.0f)
	{
		WindM = WindM < 0.0f ? GrassM : FMath::Min(WindM, GrassM);
	}
	const bool bEverywhere = WindM < 0.0f || (WindM > 0.0f && HasStillShadows(V));
	// Per component, not by distance: a component never crosses the limit, so nothing starts or stops and shadow pages stay.
	C->SetEvaluateWorldPositionOffset(!HasStillShadows(V) || ClusterLod <= CVarVegGeneratedSwayLod.GetValueOnGameThread());
	C->SetWorldPositionOffsetDisableDistance(bEverywhere ? 0 : FMath::Max(1, int32(WindM * float(AV::MetresToUU))));
	// By name: the engine gives C++ no setter on every component type, and the property may be renamed.
	static const FFloatProperty* MaskProperty = CastField<FFloatProperty>(UStaticMeshComponent::StaticClass()->FindPropertyByName(TEXT("NanitePixelProgrammableDistance")));
	const float MaskUU = FMath::Max(0.0f, CVarVegMaskDistance.GetValueOnGameThread()) * float(AV::MetresToUU);
	if (MaskProperty && MaskProperty->GetPropertyValue_InContainer(C) != MaskUU)
	{
		MaskProperty->SetPropertyValue_InContainer(C, MaskUU);
		C->MarkRenderStateDirty();
	}
	else if (!MaskProperty && MaskUU > 0.0f)
	{
		static bool bSaid = false;
		UE_CLOG(!bSaid, LogAetherVoxel, Warning, TEXT("AV.Vegetation.MaskDistance: this engine has no NanitePixelProgrammableDistance; nothing changes."));
		bSaid = true;
	}
	ApplyShadowCache(C, V);
	// Trees and rocks feed Lumen; ground cover stays out of the BVH, and so do distant chunks unless asked.
	const int32 RayTracing = CVarVegRayTracing.GetValueOnGameThread();
	C->SetVisibleInRayTracing(V.bCastShadow && (RayTracing >= 2 || (RayTracing == 1 && bShadowLod)));
}

float UAVVegetationSubsystem::CullDistanceUU(const FMeshSlot& Slot) const
{
	const FTypeVisual& V = Visuals[Slot.Type];
	return (V.bTree ? float(AV::Vegetation::TreeCull(V.CullDistance, AirReach)) : V.CullDistance * Slot.Reach) * CVarVegDensity.GetValueOnGameThread() * float(AV::MetresToUU);
}

void UAVVegetationSubsystem::ApplyVisibility(UInstancedStaticMeshComponent* C, const FMeshSlot& Slot) const
{
	bool bDraw = !Visuals[Slot.Type].bSea || CVarVegSeaPlants.GetValueOnGameThread();
	// Bounds of an empty component say nothing: leave it shown.
	if (bDraw && bHaveRingCamera && C->Bounds.SphereRadius > 1.0 && CVarVegHideOutOfRange.GetValueOnGameThread())
	{
		const double NearestM = FMath::Sqrt(C->Bounds.GetBox().ComputeSquaredDistanceToPoint(RingCamera)) / AV::MetresToUU;
		bDraw = AV::Vegetation::WantsDraw(!C->bHiddenInGame, NearestM, double(CullDistanceUU(Slot)) / AV::MetresToUU);
	}
	C->SetHiddenInGame(!bDraw); // does nothing when it already is
}

bool UAVVegetationSubsystem::HasStillShadows(const FTypeVisual& V)
{
	return V.bGenerated && V.bCastShadow && CVarVegGeneratedStillShadows.GetValueOnGameThread();
}

void UAVVegetationSubsystem::ApplyShadowCache(UInstancedStaticMeshComponent* C, const FTypeVisual& V) const
{
	const int32 Mode = CVarVegShadowCache.GetValueOnGameThread();
	bool bRigid = Mode == 1 || (Mode == 2 && HasStillShadows(V));
	if (Mode == 2 && !bRigid && bHaveRingCamera)
	{
		// A margin beyond the ring, so a component on its edge does not flip back and forth: 10 m, less for a small ring
		// (with 10 m a ring of 8 m let go of nothing nearer than 18 m, and shrinking it saved next to nothing).
		const float TreeM = CVarVegShadowSwayTreeDistance.GetValueOnGameThread();
		const float SwayM = V.bTree && TreeM >= 0.0f ? TreeM : CVarVegShadowSwayDistance.GetValueOnGameThread();
		const double R = double(FMath::Max(0.0f, SwayM)) * AV::MetresToUU;
		const double D = FMath::Sqrt(C->Bounds.GetBox().ComputeSquaredDistanceToPoint(RingCamera));
		const bool bWasRigid = C->ShadowCacheInvalidationBehavior == EShadowCacheInvalidationBehavior::Rigid;
		// Zero means none: the camera often stands inside a component's bounds, at distance zero.
		const double Margin = FMath::Min(10.0 * AV::MetresToUU, 0.4 * R);
		bRigid = R <= 0.0 || (bWasRigid ? D > R : D > R + Margin);
	}
	const EShadowCacheInvalidationBehavior Cache = bRigid ? EShadowCacheInvalidationBehavior::Rigid : EShadowCacheInvalidationBehavior::Auto;
	if (C->ShadowCacheInvalidationBehavior != Cache)
	{
		C->ShadowCacheInvalidationBehavior = Cache;
		C->MarkRenderStateDirty();
	}
}

void UAVVegetationSubsystem::UpdateCameraRings()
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
	if (!bReachPending && Mode == AppliedShadowCacheMode && bHaveRingCamera && FVector::DistSquared(Cam, RingCamera) < FMath::Square(200.0) && Now < NextRingSeconds)
	{
		return;
	}
	AppliedShadowCacheMode = Mode;
	RingCamera = Cam;
	bHaveRingCamera = true;
	NextRingSeconds = Now + 0.5;
	if (const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this); Frames && Surface)
	{
		const AV::DVec3 P = Frames->EngineToFrameLocal(Cam);
		const double R = P.Length();
		// Grass ahead is made early enough for the speed the camera moves at. A jump is no speed.
		const FVector3d Eye(P.X, P.Y, P.Z);
		const double Moved = (Eye - CoverEyeM).Length(), Took = Now - CoverEyeSeconds;
		CoverMarginM = AV::Vegetation::CoverMargin(Took > 1.0e-3 && Moved < 500.0 ? Moved / Took : 0.0);
		CoverEyeM = Eye;
		CoverEyeSeconds = Now;
		// The coarse surface will do: the reach moves in steps of 50 m.
		const double Height = R > 1.0 ? R - Surface->GetMeanRadius() - Surface->QuerySurface(FVector3d(P.X / R, P.Y / R, P.Z / R), 6).Height : 0.0;
		const double Reach = AV::Vegetation::AirReach(AirReach, Height, CVarVegAirReach.GetValueOnGameThread());
		if (Reach != AirReach)
		{
			AirReach = Reach;
			bReachPending = true;
		}
	}
	int32 ReachBudget = 200; // components that take a new distance per frame
	for (TPair<uint64, FCluster>& It : Clusters)
	{
		if (It.Value.RadiusM > 0.0 && (WantsCover(It.Value) != It.Value.bCoverAsked || WantsRanges(It.Value) != It.Value.Asked))
		{
			DirtyClusters.Add(It.Key); // its grass comes or goes, or its rocks or trees
		}
		for (TPair<int32, TObjectPtr<UInstancedStaticMeshComponent>>& P : It.Value.Components)
		{
			if (P.Value)
			{
				const int32 Slot = P.Key;
				if (SlotMeshes.IsValidIndex(Slot) && Visuals.IsValidIndex(SlotMeshes[Slot].Type))
				{
					const FTypeVisual& V = Visuals[SlotMeshes[Slot].Type];
					if (bReachPending && V.bTree && ReachBudget > 0 && ApplyCullDistance(P.Value, SlotMeshes[Slot]))
					{
						--ReachBudget;
					}
					ApplyShadowCache(P.Value, V);
					ApplyVisibility(P.Value, SlotMeshes[Slot]);
				}
			}
		}
	}
	bReachPending = ReachBudget <= 0;
}

uint32 UAVVegetationSubsystem::RenderSettingsHash() const
{
	uint32 H = GetTypeHash(CVarVegShadowLod.GetValueOnGameThread());
	H = HashCombine(H, GetTypeHash(CVarVegDensity.GetValueOnGameThread()));
	H = HashCombine(H, GetTypeHash(CVarWindDistance.GetValueOnGameThread()));
	H = HashCombine(H, GetTypeHash(CVarGrassWindDistance.GetValueOnGameThread()));
	H = HashCombine(H, GetTypeHash(CVarVegGeneratedStillShadows.GetValueOnGameThread()));
	H = HashCombine(H, GetTypeHash(CVarVegGeneratedSwayLod.GetValueOnGameThread()));
	H = HashCombine(H, GetTypeHash(CVarVegMaskDistance.GetValueOnGameThread()));
	H = HashCombine(H, GetTypeHash(CVarVegRayTracing.GetValueOnGameThread()));
	H = HashCombine(H, GetTypeHash(CVarVegSeaPlants.GetValueOnGameThread()));
	H = HashCombine(H, GetTypeHash(CVarVegHideOutOfRange.GetValueOnGameThread()));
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
			const int32 Slot = P.Key;
			if (P.Value && SlotMeshes.IsValidIndex(Slot) && Visuals.IsValidIndex(SlotMeshes[Slot].Type))
			{
				ApplyRenderSettings(P.Value, SlotMeshes[Slot], ClusterLod);
				ApplyVisibility(P.Value, SlotMeshes[Slot]);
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

UInstancedStaticMeshComponent* UAVVegetationSubsystem::AcquireComponent(const FMeshSlot& Slot, int32 ClusterLod)
{
	const FTypeVisual& V = Visuals[Slot.Type];
	UStaticMesh* Mesh = Slot.Mesh;
	const bool bIsm = WantsIsm(Mesh);
	TArray<TObjectPtr<UInstancedStaticMeshComponent>>& Pool = bIsm ? PoolIsm : PoolHism;
	UInstancedStaticMeshComponent* C = nullptr;
	// The renderer remembers where a component last stood for a while after it was hidden, and draws it with motion
	// vectors from there when it is shown again: a patch of trees smeared across the view for a frame. Oldest first,
	// and none that was on screen a moment ago.
	// It also remembers for 8 s whether the component was hidden behind something, and then leaves it out of its first
	// frame (Render/AVRestingPool.h). Nanite meshes are culled on the GPU and don't have that memory.
	constexpr uint64 RestFrames = 120;
	const FReleased* Released = Pool.IsEmpty() ? nullptr : ReleasedAt.Find(Pool[0].Get());
	const bool bNanite = Mesh && Mesh->HasValidNaniteData();
	if (!Pool.IsEmpty() && (!Released || (GFrameCounter > Released->Frame + RestFrames &&
		(bNanite || AV::ComponentRestClock(this) - Released->Seconds >= AV::ComponentRestSeconds()))))
	{
		C = Pool[0];
		Pool.RemoveAt(0, 1, EAllowShrinking::No);
		ReleasedAt.Remove(C);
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
		for (int32 M = 0; M < FMath::Max(1, C->GetNumMaterials()); ++M)
		{
			C->SetMaterial(M, V.OverrideMaterial);
		}
	}
	ApplyRenderSettings(C, Slot, ClusterLod);
	C->SetCollisionEnabled(ECollisionEnabled::NoCollision); // UpdateColliders makes the near ones solid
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
	ReleasedAt.Add(C, FReleased{GFrameCounter, AV::ComponentRestClock(this)});
}

void UAVVegetationSubsystem::ReleaseChunk(uint64 Key)
{
	FChunkVegetation Chunk;
	if (!Chunks.RemoveAndCopyValue(Key, Chunk))
	{
		return;
	}
	TotalInstances -= Chunk.Instances;
	bCollidersDirty |= Chunk.bCollides;
	if (FCluster* Cluster = Clusters.Find(Chunk.Cluster))
	{
		Cluster->Chunks.Remove(Key);
		MarkChanged(Chunk.Cluster, *Cluster);
	}
}

void UAVVegetationSubsystem::ProcessDeferredRemovals(bool bForceAll)
{
	if (Deferred.IsEmpty())
	{
		return;
	}
	const double Now = FPlatformTime::Seconds();
	if (!bForceAll && Now - LastHandoverTime < (bHandoverChanged ? 0.1 : 1.0))
	{
		return;
	}
	LastHandoverTime = Now;
	bHandoverChanged = false;

	// A cluster gives up its replaced chunks together: each time one goes, the others are uploaded again.
	TSet<uint64> Held;
	int32 GivenUp = 0;
	if (!bForceAll)
	{
		AV::ChunkColumn::Set Missing(uint32(FMath::Max(MaxScatterLod, 0)));
		for (auto It = Awaited.CreateIterator(); It; ++It)
		{
			const FAVTerrainChunkInfo* C = Wanted.Find(*It);
			if (!C || C->Lod > MaxScatterLod)
			{
				It.RemoveCurrent(); // no plants will come
				continue;
			}
			Missing.Add(C->Column);
		}
		for (const TPair<uint64, double>& D : Deferred)
		{
			const FChunkVegetation* V = Chunks.Find(D.Key);
			if (V && Missing.Overlaps(V->Column))
			{
				if (Now < D.Value)
				{
					Held.Add(V->Cluster);
				}
				else
				{
					++GivenUp;
				}
			}
		}
	}
	for (auto It = Deferred.CreateIterator(); It; ++It)
	{
		const FChunkVegetation* V = Chunks.Find(It.Key());
		if (V && Now < It.Value() && Held.Contains(V->Cluster))
		{
			continue;
		}
		ReleaseChunk(It.Key());
		It.RemoveCurrent();
	}
	if (GivenUp > 0)
	{
		UE_LOG(LogAetherVoxel, Log, TEXT("AVRender: %d chunks lost their plants after AV.Vegetation.HoldSeconds, before the new ones came (%d still awaited)."), GivenUp, Awaited.Num());
	}
}

void UAVVegetationSubsystem::ReportQueue() const
{
	if (!Surface || MaxScatterLod < 0)
	{
		UE_LOG(LogAetherVoxel, Log, TEXT("AVVegQueue: no plants yet"));
		return;
	}
	AV::ChunkColumn::Set Covered{uint32(MaxScatterLod)}; // ground that still has the plants of a replaced chunk
	for (const TPair<uint64, double>& D : Deferred)
	{
		if (const FChunkVegetation* V = Chunks.Find(D.Key))
		{
			Covered.Add(V->Column);
		}
	}
	int32 Near = 0, NearWaiting = 0, NearBare = 0;
	for (const TPair<uint64, FAVTerrainChunkInfo>& W : Wanted)
	{
		const FAVTerrainChunkInfo& C = W.Value;
		if (C.Lod > MaxScatterLod)
		{
			continue;
		}
		const FVector3d Middle = (C.Corners[0] + C.Corners[1] + C.Corners[2] + C.Corners[3]).GetSafeNormal() * (0.5 * (C.MinRadius + C.MaxRadius));
		if ((Middle - CoverEyeM).Length() - 0.75 * (C.MaxRadius - C.MinRadius) > 100.0)
		{
			continue;
		}
		++Near;
		if (Awaited.Contains(W.Key))
		{
			++NearWaiting;
			NearBare += Covered.Overlaps(C.Column) ? 0 : 1;
		}
	}
	UE_LOG(LogAetherVoxel, Log, TEXT("AVVegQueue: within 100 m %d chunks, %d wait for new plants, %d of them bare | all: %d awaited, %d to launch, %d jobs, %d to build, %d clusters dirty, %d chunks held | last job %.1f ms, adopt %.2f ms, %d instances"),
		Near, NearWaiting, NearBare, Awaited.Num(), PendingLaunch.Num(), Jobs.IsValid() ? Jobs->InFlight.load() : 0, ReadyToBuild.Num(), DirtyClusters.Num(), Deferred.Num(),
		LastJobMs, LastAdoptMs, TotalInstances);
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
