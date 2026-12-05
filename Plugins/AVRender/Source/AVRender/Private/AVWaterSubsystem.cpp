// Copyright AetherVoxel. All rights reserved.

#include "AVWaterSubsystem.h"
#include "AVRenderSettings.h"
#include "Pure/AVWaterMesh.h"

#include "AVCoreConversions.h"
#include "AVCoreModule.h"
#include "Debug/AVDebugSubsystem.h"
#include "Debug/AVStats.h"
#include "Events/AVCoreEvents.h"
#include "Frames/AVFrameSubsystem.h"
#include "Services/AVServiceRegistry.h"

#include "Camera/PlayerCameraManager.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "GameFramework/PlayerController.h"
#include "HAL/IConsoleManager.h"
#include "HAL/PlatformTime.h"
#include "Materials/MaterialInterface.h"
#include "ProceduralMeshComponent.h"

DECLARE_CYCLE_STAT(TEXT("Water update"), STAT_AV_WaterUpdate, STATGROUP_AetherVoxel);

static TAutoConsoleVariable<bool> CVarWaterEnable(TEXT("AV.Water.Enable"), true, TEXT("Draw the active body's ocean and lakes."));
static TAutoConsoleVariable<bool> CVarWaterLakes(TEXT("AV.Water.Lakes"), true, TEXT("Draw lakes."));
static TAutoConsoleVariable<float> CVarLakeRadius(TEXT("AV.Water.LakeSearchKm"), 12.0f, TEXT("Lake search radius on the ground (km); grows with altitude."));

/** One cap in Unreal layout (cm, relative to its origin). */
struct FAVCapUpload
{
	AV::DVec3 Origin;
	TArray<FVector> Vertices;
	TArray<FVector> Normals;
	TArray<int32> Triangles;
	TArray<FVector2D> UV0;
};

namespace
{
	void ToUpload(const AV::Render::SphereCapMesh& M, FAVCapUpload& Out)
	{
		Out.Origin = M.Origin;
		const int32 N = M.NumVertices();
		Out.Vertices.SetNumUninitialized(N);
		Out.Normals.SetNumUninitialized(N);
		Out.UV0.SetNumUninitialized(N);
		for (int32 I = 0; I < N; ++I)
		{
			const float* P = &M.Positions[size_t(3 * I)];
			const float* Nn = &M.Normals[size_t(3 * I)];
			Out.Vertices[I] = FVector(P[0], P[1], P[2]) * AV::MetresToUU;
			Out.Normals[I] = FVector(Nn[0], Nn[1], Nn[2]);
			Out.UV0[I] = FVector2D(P[0], P[1]); // metres; the water material uses world position anyway
		}
		// The pure layer winds counter-clockwise seen from above (right-handed); Unreal's front
		// faces use the opposite algebraic order (same flip as AVVoxel).
		Out.Triangles.SetNumUninitialized(int32(M.Indices.size()));
		for (int32 I = 0; I + 2 < Out.Triangles.Num(); I += 3)
		{
			Out.Triangles[I] = int32(M.Indices[size_t(I)]);
			Out.Triangles[I + 1] = int32(M.Indices[size_t(I + 2)]);
			Out.Triangles[I + 2] = int32(M.Indices[size_t(I + 1)]);
		}
	}

	float WrapMetres(double V)
	{
		constexpr double P = 1024.0; // same period as the terrain material (AVVoxel)
		const double M = FMath::Fmod(V, P);
		return float(M < 0.0 ? M + P : M);
	}
} // namespace

bool UAVWaterSubsystem::DoesSupportWorldType(const EWorldType::Type WorldType) const
{
	return WorldType == EWorldType::Game || WorldType == EWorldType::PIE;
}

TStatId UAVWaterSubsystem::GetStatId() const
{
	RETURN_QUICK_DECLARE_CYCLE_STAT(UAVWaterSubsystem, STATGROUP_Tickables);
}

void UAVWaterSubsystem::Initialize(FSubsystemCollectionBase& Collection)
{
	Super::Initialize(Collection);
	Collection.InitializeDependency<UAVFrameSubsystem>();
	Collection.InitializeDependency<UAVServiceRegistry>();
	Collection.InitializeDependency<UAVEventBus>();
	Collection.InitializeDependency<UAVDebugSubsystem>();
}

void UAVWaterSubsystem::OnWorldBeginPlay(UWorld& InWorld)
{
	Super::OnWorldBeginPlay(InWorld);
	if (UAVEventBus* Bus = UAVEventBus::Get(this))
	{
		HandoffHandle = Bus->Subscribe<FAVFrameHandoffEvent>([this](const FAVFrameHandoffEvent&) { bResetRequested = true; });
		RebaseHandle = Bus->Subscribe<FAVOriginRebasedEvent>([this](const FAVOriginRebasedEvent&) { bOceanBuilt = false; });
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
		OverlayHandle = Debug->OnCollectOverlayLines.AddUObject(this, &UAVWaterSubsystem::CollectOverlay);
	}
	FActorSpawnParameters Params;
	Params.Name = TEXT("AV_Water");
	Params.ObjectFlags |= RF_Transient;
	WaterActor = InWorld.SpawnActor<AActor>(AActor::StaticClass(), FTransform::Identity, Params);
	if (WaterActor)
	{
		USceneComponent* Root = NewObject<USceneComponent>(WaterActor, TEXT("Root"));
		WaterActor->SetRootComponent(Root);
		Root->RegisterComponent();
	}
}

void UAVWaterSubsystem::Deinitialize()
{
	if (bLakeQueryInFlight)
	{
		LakeQuery.Wait();
		bLakeQueryInFlight = false;
	}
	if (UAVEventBus* Bus = UAVEventBus::Get(this))
	{
		Bus->Unsubscribe(HandoffHandle);
		Bus->Unsubscribe(RebaseHandle);
		Bus->Unsubscribe(ServiceHandle);
	}
	if (UAVDebugSubsystem* Debug = GetWorld() ? GetWorld()->GetSubsystem<UAVDebugSubsystem>() : nullptr)
	{
		Debug->OnCollectOverlayLines.Remove(OverlayHandle);
	}
	Super::Deinitialize();
}

bool UAVWaterSubsystem::CameraFrameLocal(AV::DVec3& Out) const
{
	const UWorld* World = GetWorld();
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	APlayerController* PC = World ? World->GetFirstPlayerController() : nullptr;
	if (!Frames || !PC || !PC->PlayerCameraManager)
	{
		return false;
	}
	Out = Frames->EngineToFrameLocal(PC->PlayerCameraManager->GetCameraLocation());
	return true;
}

UMaterialInterface* UAVWaterSubsystem::LoadMaterial(const TSoftObjectPtr<UMaterialInterface>& Path, const TCHAR* What)
{
	UMaterialInterface* M = Path.LoadSynchronous();
	if (!M)
	{
		UE_LOG(LogAetherVoxel, Warning, TEXT("AVRender: %s material '%s' missing (run Tools/Editor/av_setup_environment.py); using WorldGridMaterial."),
			What, *Path.ToString());
		M = LoadObject<UMaterialInterface>(nullptr, TEXT("/Engine/EngineMaterials/WorldGridMaterial.WorldGridMaterial"));
	}
	return M;
}

void UAVWaterSubsystem::ResetBody()
{
	bResetRequested = false;
	if (bLakeQueryInFlight)
	{
		LakeQuery.Wait();
		bLakeQueryInFlight = false;
	}
	for (auto& It : Lakes)
	{
		if (It.Value.Component)
		{
			It.Value.Component->ClearAllMeshSections();
			It.Value.Component->SetVisibility(false);
			LakePool.Add(It.Value.Component);
		}
	}
	Lakes.Reset();
	if (Ocean)
	{
		Ocean->ClearAllMeshSections();
		Ocean->SetVisibility(false);
	}
	bOceanBuilt = false;
	bLakesQueried = false;
	Surface = nullptr;
	SurfaceObject = nullptr;
	bHasOcean = false;

	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	ActiveBody = Frames ? Frames->GetActiveFrameId() : NAME_None;
	UObject* Obj = Registry ? Registry->GetRaw(UAVPlanetSurface::StaticClass(), ActiveBody) : nullptr;
	const IAVPlanetSurface* S = Cast<IAVPlanetSurface>(Obj);
	if (!S || !S->HasSolidSurface())
	{
		return;
	}
	SurfaceObject = Obj;
	Surface = S;
	bHasOcean = Surface->GetSeaLevelRadius(SeaRadius);
	const UAVRenderSettings* Settings = GetDefault<UAVRenderSettings>();
	if (!WaterMaterial)
	{
		WaterMaterial = LoadMaterial(Settings->WaterMaterial, TEXT("Water"));
	}
	if (!IceMaterial)
	{
		IceMaterial = LoadMaterial(Settings->IceMaterial, TEXT("Ice"));
	}
}

UProceduralMeshComponent* UAVWaterSubsystem::NewWaterComponent(const TCHAR* Name)
{
	if (!WaterActor)
	{
		return nullptr;
	}
	UProceduralMeshComponent* C = NewObject<UProceduralMeshComponent>(WaterActor, MakeUniqueObjectName(WaterActor, UProceduralMeshComponent::StaticClass(), Name));
	C->SetMobility(EComponentMobility::Movable);
	C->SetupAttachment(WaterActor->GetRootComponent());
	C->SetCollisionEnabled(ECollisionEnabled::NoCollision); // swimming reads IAVPlanetSurface, not collision
	C->SetCastShadow(false);
	// Water rebuilds often and Single Layer Water needs no ray-traced geometry; keeping it out of
	// the ray tracing scene avoids rebuilding BLASes every time the ocean grid follows the camera.
	C->SetVisibleInRayTracing(false);
	C->RegisterComponent();
	return C;
}

void UAVWaterSubsystem::UploadCap(UProceduralMeshComponent* C, const FAVCapUpload& Mesh, UMaterialInterface* Material)
{
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	C->SetWorldLocation(Frames ? Frames->FrameLocalToEngine(Mesh.Origin) : AV::ToUU(Mesh.Origin));
	static const TArray<FColor> NoColors;
	static const TArray<FProcMeshTangent> NoTangents;
	C->CreateMeshSection(0, Mesh.Vertices, Mesh.Triangles, Mesh.Normals, Mesh.UV0, NoColors, NoTangents, false);
	C->SetMaterial(0, Material);
	// Same texture-space convention as the terrain: 8-10 = origin frame-local metres mod 1024.
	C->SetCustomPrimitiveDataFloat(8, WrapMetres(Mesh.Origin.X));
	C->SetCustomPrimitiveDataFloat(9, WrapMetres(Mesh.Origin.Y));
	C->SetCustomPrimitiveDataFloat(10, WrapMetres(Mesh.Origin.Z));
	C->SetVisibility(true);
}

void UAVWaterSubsystem::Tick(float DeltaTime)
{
	Super::Tick(DeltaTime);
	AV_SCOPE_CYCLE(STAT_AV_WaterUpdate, WaterUpdate);
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	if (!Frames || !CVarWaterEnable.GetValueOnGameThread())
	{
		if (Ocean)
		{
			Ocean->SetVisibility(false);
		}
		return;
	}
	if (bResetRequested || Frames->GetActiveFrameId() != ActiveBody)
	{
		ResetBody();
	}
	AV::DVec3 Cam;
	if (!Surface || !CameraFrameLocal(Cam))
	{
		return;
	}
	if (bHasOcean)
	{
		UpdateOcean(Cam);
	}
	UpdateLakes(Cam);
}

void UAVWaterSubsystem::UpdateOcean(const AV::DVec3& Cam)
{
	const AV::Render::SphereCapParams P = AV::Render::OceanParams(Cam, SeaRadius);
	if (bOceanBuilt)
	{
		// Rebuild when the camera slid a few inner spacings or the altitude changed by 30%.
		const double Moved = (P.Centre * SeaRadius - OceanBuiltAt).Length();
		const double Ratio = P.InnerSpacing / FMath::Max(OceanBuiltSpacing, 1e-6);
		if (Moved < 4.0 * OceanBuiltSpacing && Ratio > 0.77 && Ratio < 1.3)
		{
			return;
		}
	}
	const double T0 = FPlatformTime::Seconds();
	AV::Render::SphereCapMesh Mesh;
	AV::Render::BuildSphereCap(P, Mesh);
	FAVCapUpload Up;
	ToUpload(Mesh, Up);
	if (!Ocean)
	{
		Ocean = NewWaterComponent(TEXT("Ocean"));
	}
	if (Ocean)
	{
		UploadCap(Ocean, Up, WaterMaterial);
	}
	OceanBuiltAt = P.Centre * SeaRadius;
	OceanBuiltSpacing = P.InnerSpacing;
	OceanOrigin = Mesh.Origin;
	bOceanBuilt = true;
	LastOceanBuildMs = (FPlatformTime::Seconds() - T0) * 1000.0;
}

void UAVWaterSubsystem::UpdateLakes(const AV::DVec3& Cam)
{
	if (!CVarWaterLakes.GetValueOnGameThread())
	{
		return;
	}
	const double Alt = FMath::Max(0.0, Cam.Length() - Surface->GetMeanRadius());
	const double Radius = FMath::Clamp(CVarLakeRadius.GetValueOnGameThread() * 1000.0 + Alt * 8.0, 2000.0, 120000.0);

	// Adopt a finished query: keep lakes we already have, build new ones, drop the rest.
	if (bLakeQueryInFlight && LakeQuery.IsCompleted())
	{
		bLakeQueryInFlight = false;
		const TArray<FAVWaterBody>& Found = LakeQuery.GetResult();
		TSet<uint64> Keep;
		for (const FAVWaterBody& W : Found)
		{
			Keep.Add(W.Id);
			if (Lakes.Contains(W.Id))
			{
				continue;
			}
			AV::Render::SphereCapParams P;
			P.Centre = AV::DVec3{W.CentreDirection.X, W.CentreDirection.Y, W.CentreDirection.Z};
			P.Radius = W.SurfaceRadius;
			P.Extent = W.ShoreRadius * 1.12; // a little past the shore: the bank hides the rest
			P.InnerSpacing = FMath::Max(1.0, W.ShoreRadius / 24.0);
			P.Rings = 24;
			P.Segments = 48;
			AV::Render::SphereCapMesh Mesh;
			AV::Render::BuildSphereCap(P, Mesh);
			FAVCapUpload Up;
			ToUpload(Mesh, Up);
			UProceduralMeshComponent* C = LakePool.IsEmpty() ? NewWaterComponent(TEXT("Lake")) : LakePool.Pop(EAllowShrinking::No).Get();
			if (C)
			{
				UploadCap(C, Up, W.bFrozen ? IceMaterial : WaterMaterial);
				Lakes.Add(W.Id, FLakeEntry{W, C});
			}
		}
		for (auto It = Lakes.CreateIterator(); It; ++It)
		{
			if (!Keep.Contains(It.Key()))
			{
				if (It.Value().Component)
				{
					It.Value().Component->ClearAllMeshSections();
					It.Value().Component->SetVisibility(false);
					LakePool.Add(It.Value().Component);
				}
				It.RemoveCurrent();
			}
		}
	}

	// Re-query when the camera moved a quarter of the radius or the radius changed a lot.
	const bool bStale = !bLakesQueried || (Cam - LakesQueriedAt).Length() > 0.25 * LakesQueryRadius
		|| Radius > 1.5 * LakesQueryRadius || Radius < 0.5 * LakesQueryRadius;
	if (bStale && !bLakeQueryInFlight)
	{
		const IAVPlanetSurface* S = Surface;
		const FVector3d At(Cam.X, Cam.Y, Cam.Z);
		LakeQuery = UE::Tasks::Launch(UE_SOURCE_LOCATION, [S, At, Radius]()
		{
			TArray<FAVWaterBody> Out;
			S->GetLakes(At, Radius, Out);
			return Out;
		});
		bLakeQueryInFlight = true;
		bLakesQueried = true;
		LakesQueriedAt = Cam;
		LakesQueryRadius = Radius;
	}

	// Lakes are rebuilt only when found; on a rebase they need their positions re-applied.
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	if (Frames)
	{
		for (auto& It : Lakes)
		{
			if (It.Value.Component)
			{
				const FVector3d& D = It.Value.Body.CentreDirection;
				const AV::DVec3 Origin = AV::DVec3{D.X, D.Y, D.Z}.Normalized() * It.Value.Body.SurfaceRadius;
				It.Value.Component->SetWorldLocation(Frames->FrameLocalToEngine(Origin));
			}
		}
		if (Ocean && bOceanBuilt)
		{
			Ocean->SetWorldLocation(Frames->FrameLocalToEngine(OceanOrigin));
		}
	}
}

void UAVWaterSubsystem::CollectOverlay(TArray<FString>& Lines) const
{
	if (!Surface)
	{
		return;
	}
	Lines.Add(FString::Printf(TEXT("water     ocean %s  lakes %d (search %.0f km)  ocean build %.2f ms"),
		bHasOcean ? TEXT("yes") : TEXT("no"), Lakes.Num(), LakesQueryRadius / 1000.0, LastOceanBuildMs));
}
