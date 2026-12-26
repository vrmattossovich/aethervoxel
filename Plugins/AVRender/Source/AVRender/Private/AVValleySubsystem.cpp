// Copyright AetherVoxel. All rights reserved.

#include "AVValleySubsystem.h"
#include "AVRenderSettings.h"
#include "AVSkySubsystem.h"
#include "AVWeatherSubsystem.h"

#include "AVCoreConversions.h"
#include "AVCoreModule.h"
#include "Debug/AVDebugSubsystem.h"
#include "Frames/AVFrameSubsystem.h"
#include "Services/AVServiceRegistry.h"

#include "Camera/PlayerCameraManager.h"
#include "Components/LocalFogVolumeComponent.h"
#include "Engine/World.h"
#include "GameFramework/PlayerController.h"
#include "HAL/IConsoleManager.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Materials/MaterialInterface.h"
#include "ProceduralMeshComponent.h"

namespace FW = AV::Render::Falls;

static TAutoConsoleVariable<bool> CVarValleyFalls(TEXT("AV.Valley.Falls"), true,
	TEXT("Streams and waterfalls of alpine valleys."));
static TAutoConsoleVariable<float> CVarValleyMist(TEXT("AV.Valley.Mist"), 1.0f,
	TEXT("Strength of the mist over valley lakes (0 = none)."));
static TAutoConsoleVariable<float> CVarValleyForceMist(TEXT("AV.Valley.ForceMist"), -1.0f,
	TEXT("Debug: valley mist 0..1 whatever the hour and the weather (-1 = from them)."));
static TAutoConsoleVariable<float> CVarValleySpray(TEXT("AV.Valley.Spray"), 1.0f,
	TEXT("Strength of the spray where falls land (0 = none)."));

namespace
{
	constexpr double SeenFrom = 9000.0;   // m: further off a fall is a pixel wide
	constexpr double AskAgainAfter = 800.0; // m
	constexpr double MistSeconds = 0.25;

	AV::DVec3 ToPure(const FVector3d& V) { return {V.X, V.Y, V.Z}; }
}

bool UAVValleySubsystem::DoesSupportWorldType(const EWorldType::Type WorldType) const
{
	return WorldType == EWorldType::Game || WorldType == EWorldType::PIE;
}

TStatId UAVValleySubsystem::GetStatId() const
{
	RETURN_QUICK_DECLARE_CYCLE_STAT(UAVValleySubsystem, STATGROUP_Tickables);
}

void UAVValleySubsystem::Initialize(FSubsystemCollectionBase& Collection)
{
	Super::Initialize(Collection);
	Collection.InitializeDependency<UAVFrameSubsystem>();
	Collection.InitializeDependency<UAVDebugSubsystem>();
	Collection.InitializeDependency<UAVWeatherSubsystem>();
	Collection.InitializeDependency<UAVSkySubsystem>();
}

void UAVValleySubsystem::OnWorldBeginPlay(UWorld& InWorld)
{
	Super::OnWorldBeginPlay(InWorld);
	if (UAVDebugSubsystem* Debug = InWorld.GetSubsystem<UAVDebugSubsystem>())
	{
		OverlayHandle = Debug->OnCollectOverlayLines.AddUObject(this, &UAVValleySubsystem::CollectOverlay);
	}
}

void UAVValleySubsystem::Deinitialize()
{
	WaitForQuery();
	if (UWorld* World = GetWorld())
	{
		if (UAVDebugSubsystem* Debug = World->GetSubsystem<UAVDebugSubsystem>())
		{
			Debug->OnCollectOverlayLines.Remove(OverlayHandle);
		}
	}
	Super::Deinitialize();
}

void UAVValleySubsystem::WaitForQuery()
{
	if (bQueryInFlight)
	{
		Query.Wait(); // it reads the planet surface
		bQueryInFlight = false;
	}
}

TArray<UAVValleySubsystem::FBuilt> UAVValleySubsystem::Build(const IAVPlanetSurface* Surface, const FVector3d& At, const TArray<uint64>& Known)
{
	TArray<FAVValley> Found;
	Surface->GetValleys(At, SeenFrom, Found);
	TArray<FBuilt> Out;
	for (FAVValley& V : Found)
	{
		FBuilt& B = Out.AddDefaulted_GetRef();
		B.Valley = MoveTemp(V);
		if (Known.Contains(B.Valley.Id))
		{
			continue; // shown already: only its id is needed
		}
		const FVector3d Lake = B.Valley.Centre * B.Valley.LakeSurface;
		std::vector<FW::Point> Points;
		Points.reserve(size_t(B.Valley.Stream.Num()));
		for (const FAVValley::FStreamPoint& P : B.Valley.Stream)
		{
			Points.push_back({ToPure(P.Position - Lake), P.bFalling});
		}
		B.Mesh = FW::Build(FW::Trace(Points, ToPure(B.Valley.Centre), B.Valley.StreamHalfWidth, B.Feet));
	}
	return Out;
}

ULocalFogVolumeComponent* UAVValleySubsystem::MakeFog(const AV::DVec3& Up)
{
	ULocalFogVolumeComponent* Fog = NewObject<ULocalFogVolumeComponent>(Actor);
	Fog->SetMobility(EComponentMobility::Movable);
	Fog->SetupAttachment(Actor->GetRootComponent());
	Fog->SetWorldRotation(FRotationMatrix::MakeFromZ(AV::ToFVector(Up)).ToQuat());
	Fog->SetFogAlbedo(FLinearColor(0.96f, 0.97f, 1.0f));
	Fog->SetFogPhaseG(0.35f);
	Fog->SetVisibility(false);
	Fog->RegisterComponent();
	return Fog;
}

void UAVValleySubsystem::Show(const FBuilt& Built)
{
	if (!Actor)
	{
		FActorSpawnParameters SP;
		SP.Name = TEXT("AV_Valleys");
		SP.ObjectFlags |= RF_Transient;
		Actor = GetWorld()->SpawnActor<AActor>(AActor::StaticClass(), FTransform::Identity, SP);
		if (!Actor)
		{
			return;
		}
		USceneComponent* Root = NewObject<USceneComponent>(Actor, TEXT("Root"));
		Actor->SetRootComponent(Root);
		Root->RegisterComponent();
	}
	if (!Material && !bMaterialMissing)
	{
		if (UMaterialInterface* M = GetDefault<UAVRenderSettings>()->WaterfallMaterial.LoadSynchronous())
		{
			Material = UMaterialInstanceDynamic::Create(M, this);
		}
		else
		{
			bMaterialMissing = true;
			UE_LOG(LogAetherVoxel, Warning, TEXT("AVRender: no waterfall material (%s), so falls are not drawn. Run Tools/Editor/av_setup_sky.py."),
				*GetDefault<UAVRenderSettings>()->WaterfallMaterial.ToString());
		}
	}
	FShown& S = Valleys.AddDefaulted_GetRef();
	S.Id = Built.Valley.Id;
	S.Lake = ToPure(Built.Valley.Centre * Built.Valley.LakeSurface);
	S.LakeRadius = Built.Valley.LakeRadius;
	S.Feet = Built.Feet;
	const AV::DVec3 Up = ToPure(Built.Valley.Centre);

	if (const int32 Num = int32(Built.Mesh.Positions.size()); Material && Num > 0)
	{
		TArray<FVector> V, N;
		TArray<FVector2D> UV0, UV1;
		TArray<int32> T(Built.Mesh.Triangles.data(), int32(Built.Mesh.Triangles.size()));
		V.Reserve(Num);
		N.Reserve(Num);
		UV0.Reserve(Num);
		UV1.Reserve(Num);
		for (int32 I = 0; I < Num; ++I)
		{
			V.Add(AV::ToUU(Built.Mesh.Positions[I]));
			N.Add(AV::ToFVector(Built.Mesh.Normals[I]));
			UV0.Add(FVector2D(Built.Mesh.Across[I], Built.Mesh.Time[I]));
			UV1.Add(FVector2D(Built.Mesh.Fall[I], Built.Mesh.Foam[I]));
		}
		UProceduralMeshComponent* Mesh = NewObject<UProceduralMeshComponent>(Actor);
		Mesh->SetMobility(EComponentMobility::Movable);
		Mesh->SetupAttachment(Actor->GetRootComponent());
		Mesh->SetCollisionEnabled(ECollisionEnabled::NoCollision);
		Mesh->SetCanEverAffectNavigation(false);
		Mesh->SetCastShadow(false);
		Mesh->bVisibleInRayTracing = false;
		Mesh->bAffectDistanceFieldLighting = false;
		Mesh->CreateMeshSection_LinearColor(0, V, T, N, UV0, UV1, {}, {}, {}, {}, false);
		Mesh->SetMaterial(0, Material);
		Mesh->RegisterComponent();
		S.Water = Mesh;
	}
	S.Mist = MakeFog(Up);
	for (const FW::Foot& F : S.Feet)
	{
		S.Spray.Add(MakeFog(Up));
	}
	UE_LOG(LogAetherVoxel, Log, TEXT("AVRender: valley %016llx shown, lake %.0f m across, %d falls, %d triangles."),
		S.Id, S.LakeRadius * 2.0, int32(S.Feet.size()), int32(Built.Mesh.Triangles.size() / 3));
}

void UAVValleySubsystem::Remove(FShown& Shown)
{
	if (Shown.Water.IsValid())
	{
		Shown.Water->DestroyComponent();
	}
	if (Shown.Mist.IsValid())
	{
		Shown.Mist->DestroyComponent();
	}
	for (const TWeakObjectPtr<ULocalFogVolumeComponent>& Fog : Shown.Spray)
	{
		if (Fog.IsValid())
		{
			Fog->DestroyComponent();
		}
	}
}

void UAVValleySubsystem::Clear()
{
	for (FShown& S : Valleys)
	{
		Remove(S);
	}
	Valleys.Reset();
	bAsked = false;
}

void UAVValleySubsystem::UpdateMist(const AV::DVec3& Camera)
{
	const UAVSkySubsystem* Sky = GetWorld()->GetSubsystem<UAVSkySubsystem>();
	const UAVWeatherSubsystem* Weather = GetWorld()->GetSubsystem<UAVWeatherSubsystem>();
	if (!Sky || !Weather)
	{
		return;
	}
	const FAVLocalWeather& L = Weather->GetLocal();
	const double Damp = FMath::Clamp(0.45 + 0.6 * L.Wetness + 0.5 * L.Rain, 0.0, 1.0);
	const double Forced = CVarValleyForceMist.GetValueOnGameThread();
	const double Target = Forced >= 0.0 ? FMath::Min(Forced, 1.0)
		: FW::ValleyMist(Sky->GetSunElevationDeg(), Sky->GetLocalSolarHours() < 12.0f, Damp, L.WindEngine.Size() * AV::UUToMetres);
	// Wind gusts must not make it flicker.
	Mist = Forced >= 0.0 || Mist < 0.0 ? Target : Mist + (Target - Mist) * (1.0 - FMath::Exp(-MistSeconds / 20.0));

	const float MistScale = FMath::Max(CVarValleyMist.GetValueOnGameThread(), 0.0f);
	const float SprayScale = FMath::Max(CVarValleySpray.GetValueOnGameThread(), 0.0f);
	for (FShown& S : Valleys)
	{
		if (ULocalFogVolumeComponent* Fog = S.Mist.Get())
		{
			// A flat layer over the lake and its meadows; the sphere only rounds off its edge.
			// Extinctions are per radius of the sphere.
			const float Density = float(Mist) * MistScale;
			Fog->SetVisibility(Density > 0.02f);
			Fog->SetRadialFogExtinction(0.12f * Density);
			Fog->SetHeightFogExtinction(1.6f * Density);
			Fog->SetHeightFogFalloff(2000.0f);
		}
		for (int32 I = 0; I < S.Spray.Num(); ++I)
		{
			if (ULocalFogVolumeComponent* Fog = S.Spray[I].Get())
			{
				const bool bNear = (S.Lake + S.Feet[size_t(I)].P - Camera).Length() < 3000.0;
				Fog->SetVisibility(bNear && SprayScale > 0.0f);
				Fog->SetRadialFogExtinction(1.1f * SprayScale);
				Fog->SetHeightFogExtinction(0.0f);
			}
		}
	}
}

void UAVValleySubsystem::Tick(float DeltaTime)
{
	Super::Tick(DeltaTime);
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	const APlayerController* PC = GetWorld()->GetFirstPlayerController();
	if (!Frames || !Registry || !PC || !PC->PlayerCameraManager)
	{
		return;
	}
	const FName Active = Frames->GetActiveFrameId();
	const IAVPlanetSurface* Surface = Registry->Get<IAVPlanetSurface>(Active);
	if (Active != Body)
	{
		WaitForQuery();
		Clear();
		Body = Active;
	}
	if (!Surface || !Surface->HasSolidSurface() || !CVarValleyFalls.GetValueOnGameThread())
	{
		WaitForQuery();
		Clear();
		return;
	}
	const AV::DVec3 Camera = Frames->EngineToFrameLocal(PC->PlayerCameraManager->GetCameraLocation());

	if (bQueryInFlight && Query.IsCompleted())
	{
		bQueryInFlight = false;
		TArray<FBuilt> Found = MoveTemp(Query.GetResult());
		for (int32 I = Valleys.Num() - 1; I >= 0; --I)
		{
			if (!Found.ContainsByPredicate([&](const FBuilt& B) { return B.Valley.Id == Valleys[I].Id; }))
			{
				Remove(Valleys[I]);
				Valleys.RemoveAtSwap(I);
			}
		}
		for (const FBuilt& B : Found)
		{
			if (!Valleys.ContainsByPredicate([&](const FShown& S) { return S.Id == B.Valley.Id; }))
			{
				Show(B);
			}
		}
		NextMist = 0.0;
	}
	// From orbit no valley is within reach, so the question costs next to nothing there.
	if (!bQueryInFlight && (!bAsked || (Camera - AskedAt).Length() > AskAgainAfter))
	{
		TArray<uint64> Known;
		for (const FShown& S : Valleys)
		{
			Known.Add(S.Id);
		}
		const FVector3d At(Camera.X, Camera.Y, Camera.Z);
		Query = UE::Tasks::Launch(UE_SOURCE_LOCATION, [Surface, At, Known = MoveTemp(Known)]() { return Build(Surface, At, Known); }, UE::Tasks::ETaskPriority::BackgroundNormal);
		bQueryInFlight = bAsked = true;
		AskedAt = Camera;
	}
	if (Valleys.IsEmpty())
	{
		Mist = -1.0; // start at the right strength next time
		return;
	}

	if (const double Now = GetWorld()->GetTimeSeconds(); Now >= NextMist)
	{
		NextMist = Now + MistSeconds;
		UpdateMist(Camera);
	}
	if (const UAVWeatherSubsystem* Weather = GetWorld()->GetSubsystem<UAVWeatherSubsystem>(); Weather && Material)
	{
		Material->SetScalarParameterValue(TEXT("Shade"), Weather->GetParticleShade());
	}
	// The world origin moves with the player.
	for (FShown& S : Valleys)
	{
		const FVector Lake = Frames->FrameLocalToEngine(S.Lake);
		if (UProceduralMeshComponent* Water = S.Water.Get(); Water && !Water->GetComponentLocation().Equals(Lake, 0.05))
		{
			Water->SetWorldLocation(Lake);
		}
		auto Place = [](ULocalFogVolumeComponent* Fog, const FVector& At, double RadiusM)
		{
			if (Fog && !Fog->GetComponentLocation().Equals(At, 0.5))
			{
				Fog->SetWorldLocation(At);
				Fog->SetWorldScale3D(FVector(RadiusM * AV::MetresToUU / ULocalFogVolumeComponent::GetBaseVolumeSize()));
			}
		};
		Place(S.Mist.Get(), Lake, S.LakeRadius * 2.4);
		for (int32 I = 0; I < S.Spray.Num(); ++I)
		{
			const FW::Foot& F = S.Feet[size_t(I)];
			Place(S.Spray[I].Get(), Frames->FrameLocalToEngine(S.Lake + F.P), 6.0 + 0.45 * FMath::Min(F.Drop, 60.0));
		}
	}
}

void UAVValleySubsystem::CollectOverlay(TArray<FString>& Lines) const
{
	if (!Valleys.IsEmpty())
	{
		Lines.Add(FString::Printf(TEXT("valleys   %d near  mist %.2f"), Valleys.Num(), FMath::Max(Mist, 0.0)));
	}
}
