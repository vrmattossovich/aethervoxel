// Copyright AetherVoxel. All rights reserved.

#include "AVValleySubsystem.h"
#include "AVRenderSettings.h"
#include "AVRunningWater.h"
#include "AVSkySubsystem.h"
#include "AVWaterSubsystem.h"
#include "AVWeatherSubsystem.h"
#include "Pure/AVFallDrops.h"

#include "AVCoreConversions.h"
#include "AVCoreModule.h"
#include "Debug/AVDebugSubsystem.h"
#include "Frames/AVFrameSubsystem.h"
#include "Services/AVServiceRegistry.h"

#include "Camera/PlayerCameraManager.h"
#include "Components/DirectionalLightComponent.h"
#include "Components/PointLightComponent.h"
#include "Engine/Texture2D.h"
#include "Engine/World.h"
#include "GameFramework/PlayerController.h"
#include "HAL/IConsoleManager.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Materials/MaterialInterface.h"
#include "ProceduralMeshComponent.h"

namespace FW = AV::Render::Falls;
namespace RV = AV::Render::River;
namespace VP = AV::Render::Vapour;

static TAutoConsoleVariable<bool> CVarValleyFalls(TEXT("AV.Valley.Falls"), true,
	TEXT("Streams and waterfalls of alpine valleys."));
static TAutoConsoleVariable<float> CVarValleyMist(TEXT("AV.Valley.Mist"), 1.0f,
	TEXT("Strength of the mist over valley lakes (0 = none)."));
static TAutoConsoleVariable<float> CVarValleyForceMist(TEXT("AV.Valley.ForceMist"), -1.0f,
	TEXT("Debug: valley mist 0..1 whatever the hour and the weather (-1 = from them)."));
static TAutoConsoleVariable<float> CVarValleySpray(TEXT("AV.Valley.Spray"), 1.0f,
	TEXT("Strength of the spray where falls land (0 = none)."));
static TAutoConsoleVariable<int32> CVarFallLayers(TEXT("AV.Valley.FallLayers"), FW::MaxLayers,
	TEXT("Sheets of water in each fall, 1 to 3: fewer are cheaper up close (valleys shown from then on)."));
static TAutoConsoleVariable<float> CVarMistDensity(TEXT("AV.Valley.MistDensity"), 0.012f,
	TEXT("Extinction of valley mist per metre where it is thickest."));
static TAutoConsoleVariable<float> CVarMistHeight(TEXT("AV.Valley.MistHeight"), 1.0f,
	TEXT("How high valley mist stands, 1 = as made."));
static TAutoConsoleVariable<float> CVarSprayDensity(TEXT("AV.Valley.SprayDensity"), 0.5f,
	TEXT("How thick the spray of falls is: about the extinction on a way as long as it is high."));
static TAutoConsoleVariable<float> CVarSprayLight(TEXT("AV.Valley.SprayLight"), 0.55f,
	TEXT("Share of the sky's light that reaches falls and their spray in their gorge, 0 to 1."));
static TAutoConsoleVariable<float> CVarFallNear(TEXT("AV.Valley.FallNear"), 25.0f,
	TEXT("Metres within which falls are clumps of torn water instead of sheets, up to 200 (0 = always sheets)."));
static TAutoConsoleVariable<float> CVarDropCount(TEXT("AV.Valley.DropCount"), 1.0f,
	TEXT("Share of the clumps that are drawn, 0 to 1."));
static TAutoConsoleVariable<float> CVarDropSize(TEXT("AV.Valley.DropSize"), 1.0f,
	TEXT("Size of the clumps, 1 = as made."));
static TAutoConsoleVariable<float> CVarDropWear(TEXT("AV.Valley.DropWear"), 0.8f,
	TEXT("How torn the clumps are, 1 = as made: less is a closed fall, more an airy one."));
static TAutoConsoleVariable<float> CVarDropBright(TEXT("AV.Valley.DropBright"), 1.0f,
	TEXT("Brightness of the clumps, 1 = as made."));
static TAutoConsoleVariable<float> CVarSplashHigh(TEXT("AV.Valley.SplashHigh"), 1.0f,
	TEXT("How high water splashes where a fall lands, 1 = as made (about 1.7 m for a fall of 100 m)."));
static TAutoConsoleVariable<float> CVarFoamGlow(TEXT("AV.Valley.FoamGlow"), 4.0f,
	TEXT("Light the white water of a fall's pool throws on the rock around it, 1 = as reckoned (0 = none)."));
namespace
{
	constexpr double SeenFrom = 9000.0;   // m: further off a fall is a pixel wide
	constexpr double AskAgainAfter = 800.0; // m
	constexpr double MistSeconds = 0.25;
	constexpr double SprayFrom = 5000.0; // m: spray shows from here on
	constexpr double SunTurn = 0.9997;    // cosine: a horizon holds while the sun's azimuth stays within 1.4 degrees

	/** A small texture filled once or now and then, never streamed. */
	UTexture2D* MakeMap(int32 Size, EPixelFormat Format, TextureAddress Address, const TCHAR* Name)
	{
		UTexture2D* T = UTexture2D::CreateTransient(Size, Size, Format, MakeUniqueObjectName(GetTransientPackage(), UTexture2D::StaticClass(), Name));
		if (T)
		{
			T->SRGB = false;
			T->Filter = TF_Bilinear;
			T->AddressX = T->AddressY = Address;
			T->CompressionSettings = Format == PF_G8 ? TC_Grayscale : TC_VectorDisplacementmap;
			T->NeverStream = true;
			T->UpdateResource();
		}
		return T;
	}

	void FillMap(UTexture2D* T, const TArray<uint8>& Bytes, int32 Size, int32 PerTexel)
	{
		if (!T || !T->GetResource())
		{
			return;
		}
		// The render thread copies later: it gets bytes of its own, freed when it is done.
		uint8* Copy = new uint8[Bytes.Num()];
		FMemory::Memcpy(Copy, Bytes.GetData(), Bytes.Num());
		T->UpdateTextureRegions(0, 1, new FUpdateTextureRegion2D(0, 0, 0, 0, Size, Size), uint32(Size * PerTexel), uint32(PerTexel), Copy,
			[](uint8* Data, const FUpdateTextureRegion2D* Regions)
			{
				delete[] Data;
				delete Regions;
			});
	}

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
	if (bHorizonInFlight)
	{
		HorizonQuery.Wait();
		bHorizonInFlight = false;
	}
}

TArray<UAVValleySubsystem::FBuilt> UAVValleySubsystem::Build(const IAVPlanetSurface* Surface, const FVector3d& At, const TArray<uint64>& Known, int32 Layers)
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
		std::vector<RV::StreamPoint> Points;
		Points.reserve(size_t(B.Valley.Stream.Num()));
		for (const FAVValley::FStreamPoint& P : B.Valley.Stream)
		{
			Points.push_back({ToPure(P.Position - Lake), ToPure(FVector3d(P.Across)), P.Left, P.Right, P.Depth, P.bFalling, P.Behind, P.SkewLeft, P.SkewRight});
		}
		RV::BuildStream(Points, ToPure(B.Valley.Centre), B.Valley.StreamHalfWidth, Layers, B.Water);
	}
	return Out;
}

UAVValleySubsystem::FHorizon UAVValleySubsystem::FindHorizon(const IAVPlanetSurface* Surface, uint64 Id, const AV::DVec3& Lake, const AV::DVec3& Axis,
	double LakeRadius, const std::vector<FW::Foot>& Feet, const AV::DVec3& Sun)
{
	FHorizon Out;
	Out.Id = Id;
	const AV::DVec3 Up = Lake.Normalized(), Side = AV::Cross(Up, Axis);
	Out.Way = (Sun - Up * AV::Dot(Sun, Up)).Normalized();
	const double Mean = Surface->GetMeanRadius();
	auto Tan = [&](const AV::DVec3& At)
	{
		return float(VP::Horizon(At, Out.Way, Mean, [&](const AV::DVec3& P)
		{
			// Coarser with the distance.
			const double Far = (P - At).Length();
			return Surface->QuerySurface(FVector3d(P.X, P.Y, P.Z), Far < 60.0 ? 1 : Far < 500.0 ? 3 : 5).Height;
		}));
	};
	constexpr int32 N = VP::ShadeCells;
	const double Cell = 2.0 * VP::BoxRadii * LakeRadius / N, Water = Lake.Length();
	for (int32 J = 0; J < N; ++J)
	{
		for (int32 I = 0; I < N; ++I)
		{
			const AV::DVec3 Dir = (Lake + Axis * ((I + 0.5 - 0.5 * N) * Cell) + Side * ((J + 0.5 - 0.5 * N) * Cell)).Normalized();
			const double Ground = Mean + Surface->QuerySurface(FVector3d(Dir.X, Dir.Y, Dir.Z), 3).Height;
			Out.Lake.Add(Tan(Dir * FMath::Max(Ground + 3.0, Water + 6.0)));
		}
	}
	for (const FW::Foot& F : Feet)
	{
		const AV::DVec3 Low = Lake + F.P + F.Forward * 4.0 + Up * 3.0;
		Out.Feet.Add(FVector3f(Tan(Low), Tan(Low + Up * (0.8 * VP::SprayReach(F.Drop, F.HalfWidth).Z)), Tan(Low + Up * (0.9 * F.Drop))));
	}
	return Out;
}

UMaterialInterface* UAVValleySubsystem::LoadVapour(const TSoftObjectPtr<UMaterialInterface>& From)
{
	UMaterialInterface* M = From.LoadSynchronous();
	if (!M)
	{
		UE_LOG(LogAetherVoxel, Warning, TEXT("AVRender: no %s, so it is not drawn. Run Tools/Editor/av_setup_sky.py."), *From.ToString());
	}
	return M;
}

UAVValleySubsystem::FVapour UAVValleySubsystem::MakeVapour(UMaterialInterface* From, const AV::DVec3& At, const AV::DVec3& Lo, const AV::DVec3& Hi, const AV::DVec3& AxisX, const AV::DVec3& Up)
{
	FVapour Out;
	Out.At = At;
	if (!From)
	{
		return Out;
	}
	const AV::DVec3 AxisY = AV::Cross(Up, AxisX);
	const VP::Box Shape = VP::InsideOf(Lo, Hi);
	TArray<FVector> V, N;
	TArray<FVector2D> UV0, UV1;
	for (const AV::DVec3& C : Shape.Corners)
	{
		V.Add(AV::ToUU(AxisX * C.X + AxisY * C.Y + Up * C.Z));
		N.Add(AV::ToFVector(Up));
		UV0.Add(FVector2D(C.X, C.Y));
		UV1.Add(FVector2D(C.Z, 0.0));
	}
	UProceduralMeshComponent* Box = NewObject<UProceduralMeshComponent>(Actor);
	Box->SetMobility(EComponentMobility::Movable);
	Box->SetupAttachment(Actor->GetRootComponent());
	Box->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	Box->SetCanEverAffectNavigation(false);
	Box->SetCastShadow(false);
	Box->bVisibleInRayTracing = false;
	Box->bAffectDistanceFieldLighting = false;
	Box->SetTranslucentSortPriority(2); // over the falling water it hides, under rain and snow
	Box->CreateMeshSection_LinearColor(0, V, TArray<int32>(Shape.Triangles.data(), int32(Shape.Triangles.size())), N, UV0, UV1, {}, {}, {}, {}, false);
	UMaterialInstanceDynamic* M = UMaterialInstanceDynamic::Create(From, Box);
	M->SetTextureParameterValue(TEXT("NoiseTex"), Noise);
	M->SetVectorParameterValue(TEXT("AxisX"), FLinearColor(AV::ToFVector(AxisX)));
	M->SetVectorParameterValue(TEXT("AxisY"), FLinearColor(AV::ToFVector(AxisY)));
	M->SetVectorParameterValue(TEXT("AxisZ"), FLinearColor(AV::ToFVector(Up)));
	Box->SetMaterial(0, M);
	Box->SetVisibility(false); // until its light is known
	Box->RegisterComponent();
	Out.Box = Box;
	Out.Material = M;
	return Out;
}

UTexture2D* UAVValleySubsystem::GetNoise()
{
	if (!Noise)
	{
		Noise = MakeMap(VP::NoiseCells, PF_B8G8R8A8, TA_Wrap, TEXT("AV_VapourNoise"));
		const std::vector<uint8_t> Two = VP::NoiseBytes();
		TArray<uint8> Four;
		Four.Reserve(int32(Two.size() * 2));
		for (size_t I = 0; I < Two.size(); I += 2)
		{
			Four.Append({uint8(0), Two[I + 1], Two[I], uint8(255)});
		}
		FillMap(Noise, Four, VP::NoiseCells, 4);
	}
	return Noise;
}

UPointLightComponent* UAVValleySubsystem::MakeGlow(const FW::Foot& Foot)
{
	// Single Layer Water is in no scene that Lumen gathers light from, so the brightest thing in a gorge lit nothing and the
	// shaded rock beside it was black (Kanpeki, 2026-12-29). A light below the surface stands for the froth: it reaches walls
	// and overhangs, and nothing that faces up, the water least of all.
	UPointLightComponent* L = NewObject<UPointLightComponent>(Actor);
	L->SetMobility(EComponentMobility::Movable);
	L->SetupAttachment(Actor->GetRootComponent());
	L->bUseInverseSquaredFalloff = false; // a pool is as wide as it is far from its walls
	L->LightFalloffExponent = 2.0f;
	L->SetAttenuationRadius(float((14.0 + 2.2 * Foot.HalfWidth) * AV::MetresToUU));
	L->SetCastShadows(false);
	L->SpecularScale = 0.0f;
	L->VolumetricScatteringIntensity = 0.0f;
	L->bAffectTranslucentLighting = false; // spray and falling water reckon their own light
	L->MaxDrawDistance = float(250.0 * AV::MetresToUU);
	L->MaxDistanceFadeRange = float(80.0 * AV::MetresToUU);
	L->SetIntensity(0.0f);
	L->SetVisibility(false); // until its light is known
	L->RegisterComponent();
	return L;
}

UAVValleySubsystem::FVapour UAVValleySubsystem::MakeDrops(UMaterialInterface* From, const FW::Foot& Foot, const AV::DVec3& Up)
{
	FVapour Out;
	Out.At = Foot.Base;
	const FW::DropCards Cards = From ? FW::BuildDrops(Foot, Up) : FW::DropCards();
	if (Cards.Triangles.empty())
	{
		return Out;
	}
	const int32 Num = int32(Cards.Positions.size());
	TArray<FVector> V, N;
	TArray<FVector2D> UV[4];
	V.Reserve(Num);
	N.Init(AV::ToFVector(Up), Num);
	for (TArray<FVector2D>& One : UV)
	{
		One.Reserve(Num);
	}
	for (size_t I = 0; I < Cards.Positions.size(); ++I)
	{
		V.Add(AV::ToUU(Cards.Positions[I]));
		UV[0].Add(FVector2D(Cards.CornerX[I], Cards.CornerY[I]));
		UV[1].Add(FVector2D(Cards.Phase[I], Cards.Across[I]));
		UV[2].Add(FVector2D(Cards.Kind[I], Cards.Seed[I]));
		UV[3].Add(FVector2D(Cards.Size[I], Cards.Order[I]));
	}
	UProceduralMeshComponent* Mesh = NewObject<UProceduralMeshComponent>(Actor);
	Mesh->SetMobility(EComponentMobility::Movable); // so the engine writes how far each clump has moved
	Mesh->SetupAttachment(Actor->GetRootComponent());
	Mesh->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	Mesh->SetCanEverAffectNavigation(false);
	Mesh->SetCastShadow(false);
	Mesh->bVisibleInRayTracing = false;
	Mesh->bAffectDistanceFieldLighting = false;
	Mesh->SetTranslucentSortPriority(1); // behind its spray
	Mesh->CreateMeshSection_LinearColor(0, V, TArray<int32>(Cards.Triangles.data(), int32(Cards.Triangles.size())), N, UV[0], UV[1], UV[2], UV[3], {}, {}, false);
	UMaterialInstanceDynamic* M = UMaterialInstanceDynamic::Create(From, Mesh);
	M->SetVectorParameterValue(TEXT("AxisX"), FLinearColor(AV::ToFVector(Foot.Forward)));
	M->SetVectorParameterValue(TEXT("AxisY"), FLinearColor(AV::ToFVector(AV::Cross(Up, Foot.Forward))));
	M->SetVectorParameterValue(TEXT("AxisZ"), FLinearColor(AV::ToFVector(Up)));
	M->SetVectorParameterValue(TEXT("Reach"), FLinearColor(float(Foot.Reach[0]), float(Foot.Reach[1]), float(Foot.Reach[2]), float(Foot.Reach[3])));
	Mesh->SetMaterial(0, M);
	Mesh->SetVisibility(false); // until its light is known
	Mesh->RegisterComponent();
	Out.Box = Mesh;
	Out.Material = M;
	return Out;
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
	S.Feet = Built.Water.Feet;
	const AV::DVec3 Up = ToPure(Built.Valley.Centre);

	UAVWaterSubsystem* WaterSystem = GetWorld()->GetSubsystem<UAVWaterSubsystem>();
	UMaterialInterface* River = WaterSystem ? WaterSystem->GetRiverMaterial() : nullptr;
	if (UMaterialInstanceDynamic* M = Cast<UMaterialInstanceDynamic>(River))
	{
		M->SetTextureParameterValue(TEXT("NoiseTex"), GetNoise());
	}
	S.Water = MakeRunningWater(Actor, Built.Water, S.Lake, River, Material);
	if (!bVapourTried)
	{
		bVapourTried = true;
		MistMaterial = LoadVapour(GetDefault<UAVRenderSettings>()->ValleyMistMaterial);
		SprayMaterial = LoadVapour(GetDefault<UAVRenderSettings>()->FallSprayMaterial);
		DropsMaterial = LoadVapour(GetDefault<UAVRenderSettings>()->FallDropsMaterial);
	}
	GetNoise();
	S.Up = Up;
	S.Axis = ToPure(Built.Valley.Axis);
	const double Half = VP::BoxRadii * S.LakeRadius;
	S.Mist = MakeVapour(MistMaterial, {}, {-Half, -Half, -2.0}, {Half, Half, VP::MistTop}, S.Axis, Up);
	if (UMaterialInstanceDynamic* M = S.Mist.Material.Get())
	{
		UTexture2D* Map = MakeMap(VP::ShadeCells, PF_G8, TA_Clamp, TEXT("AV_ValleyShade"));
		M->SetTextureParameterValue(TEXT("ShadeTex"), Map);
		M->SetVectorParameterValue(TEXT("Size"), FLinearColor(float(S.LakeRadius), float(VP::MistTop), 1.0f, 0.0f));
		S.ShadeMap = Map;
	}
	for (const FW::Foot& F : S.Feet)
	{
		const AV::DVec3 R = VP::SprayReach(F.Drop, F.HalfWidth);
		FVapour& Spray = S.Spray.Add_GetRef(MakeVapour(F.Drop >= 2.0 ? SprayMaterial.Get() : nullptr, F.P, {-0.45 * R.X, -R.Y, -1.0}, R, F.Forward, Up));
		if (UMaterialInstanceDynamic* M = Spray.Material.Get())
		{
			M->SetVectorParameterValue(TEXT("Size"), FLinearColor(float(R.X), float(R.Y), float(R.Z), float(F.HalfWidth)));
		}
		S.Falling.Add(MakeDrops(DropsMaterial, F, Up));
		S.Glow.Add(MakeGlow(F));
	}
	UE_LOG(LogAetherVoxel, Log, TEXT("AVRender: valley %016llx shown, lake %.0f m across, %d falls, %d triangles."),
		S.Id, S.LakeRadius * 2.0, int32(S.Feet.size()), int32((Built.Water.Flat.Triangles.size() + Built.Water.Falling.Triangles.size()) / 3));
}

void UAVValleySubsystem::Remove(FShown& Shown)
{
	if (Shown.Water.IsValid())
	{
		Shown.Water->DestroyComponent();
	}
	if (UProceduralMeshComponent* Box = Shown.Mist.Box.Get())
	{
		Box->DestroyComponent();
	}
	for (const TWeakObjectPtr<UPointLightComponent>& Glow : Shown.Glow)
	{
		if (UPointLightComponent* L = Glow.Get())
		{
			L->DestroyComponent();
		}
	}
	for (const TArray<FVapour>* Boxes : {&Shown.Spray, &Shown.Falling})
	{
		for (const FVapour& V : *Boxes)
		{
			if (UProceduralMeshComponent* Box = V.Box.Get())
			{
				Box->DestroyComponent();
			}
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

void UAVValleySubsystem::UpdateVapour(const IAVPlanetSurface* Surface, const AV::DVec3& Camera)
{
	const UAVSkySubsystem* Sky = GetWorld()->GetSubsystem<UAVSkySubsystem>();
	const UAVWeatherSubsystem* Weather = GetWorld()->GetSubsystem<UAVWeatherSubsystem>();
	const UDirectionalLightComponent* Light = Sky ? Sky->GetSunLight() : nullptr;
	if (!Sky || !Weather || !Light)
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
	// The light on it, in the units of the scene: the sun after its way through the air, and the sky (as UAVWaterSubsystem
	// lights froth). Whether the sun reaches it at all is the horizon's business.
	const AV::DVec3 Sun = ToPure(-Light->GetDirection());
	const FLinearColor SunE = Light->GetLightColor() * Light->Intensity * (Light->IsVisible() ? 1.0f : 0.0f);
	const FLinearColor SkyL = FLinearColor(0.55f, 0.75f, 1.0f) * ((0.27f * FMath::Max(SunE.GetLuminance(), 1.0f) + 0.9f) * FMath::Max(Sky->GetDaylight(), 0.002f) / PI);
	const float InGorge = FMath::Clamp(CVarSprayLight.GetValueOnGameThread(), 0.0f, 1.0f);
	const double MistDensity = FMath::Max(CVarMistDensity.GetValueOnGameThread(), 0.0f), SprayDensity = FMath::Max(CVarSprayDensity.GetValueOnGameThread(), 0.0f);
	const float MistLift = FMath::Clamp(CVarMistHeight.GetValueOnGameThread(), 0.1f, 4.0f);
	// Without its material the sheets stay all the way.
	const double FallNear = DropsMaterial ? FMath::Clamp(double(CVarFallNear.GetValueOnGameThread()), 0.0, 200.0) : 0.0;
	if (Material)
	{
		Material->SetScalarParameterValue(TEXT("NearEnd"), float(FallNear * AV::MetresToUU));
	}
	const double Density = Weather->HasAtmosphere() ? Weather->GetAtmosphereInfo().SeaLevelDensity / 1.225 : 0.0;
	if (bHorizonInFlight && HorizonQuery.IsCompleted())
	{
		bHorizonInFlight = false;
		FHorizon Found = MoveTemp(HorizonQuery.GetResult());
		if (FShown* S = Valleys.FindByPredicate([&](const FShown& V) { return V.Id == Found.Id; }))
		{
			S->Horizon = MoveTemp(Found);
		}
	}
	for (FShown& S : Valleys)
	{
		const double Sine = AV::Dot(Sun, S.Up), Flat = FMath::Sqrt(FMath::Max(1.0 - Sine * Sine, 1.0e-6));
		const AV::DVec3 Way = (Sun - S.Up * Sine) / Flat;
		const bool bKnown = !S.Horizon.Lake.IsEmpty();
		if (!bHorizonInFlight && (!bKnown || (Sine > -0.05 && Flat > 0.1 && AV::Dot(Way, S.Horizon.Way) < SunTurn)))
		{
			HorizonQuery = UE::Tasks::Launch(UE_SOURCE_LOCATION, [Surface, Id = S.Id, Lake = S.Lake, Axis = S.Axis, R = S.LakeRadius, Feet = S.Feet, Sun]()
			{
				return FindHorizon(Surface, Id, Lake, Axis, R, Feet, Sun);
			}, UE::Tasks::ETaskPriority::BackgroundNormal);
			bHorizonInFlight = true;
		}
		const AV::DVec3 Left = VP::SunThroughAir(Sine, Density);
		const FLinearColor SunL = SunE * FLinearColor(float(Left.X), float(Left.Y), float(Left.Z)) * Weather->GetParticleShade();
		const double SunTan = Sine / Flat;
		auto LightUp = [&](const FVapour& V, float Amount, float OpenSky, bool bShow)
		{
			UProceduralMeshComponent* Box = V.Box.Get();
			UMaterialInstanceDynamic* M = V.Material.Get();
			if (!Box || !M)
			{
				return;
			}
			Box->SetVisibility(bShow && bKnown);
			M->SetScalarParameterValue(TEXT("Amount"), Amount);
			M->SetVectorParameterValue(TEXT("SunLight"), SunL);
			M->SetVectorParameterValue(TEXT("SkyLight"), SkyL * OpenSky);
			M->SetVectorParameterValue(TEXT("SunWay"), FLinearColor(AV::ToFVector(Sun)));
		};
		LightUp(S.Mist, float(Mist * MistDensity) * MistScale, 1.0f, Mist * MistScale > 0.02);
		if (UMaterialInstanceDynamic* M = S.Mist.Material.Get())
		{
			M->SetVectorParameterValue(TEXT("Size"), FLinearColor(float(S.LakeRadius), float(VP::MistTop), MistLift, 0.0f));
		}
		if (bKnown && S.Mist.Material.IsValid())
		{
			TArray<uint8> Shade;
			for (const float T : S.Horizon.Lake)
			{
				Shade.Add(uint8(255.0 * VP::SunOver(SunTan, T) + 0.5));
			}
			if (Shade != S.Shade)
			{
				FillMap(S.ShadeMap.Get(), Shade, VP::ShadeCells, 1);
				S.Shade = MoveTemp(Shade);
			}
		}
		for (int32 I = 0; I < S.Spray.Num(); ++I)
		{
			const FVapour& Spray = S.Spray[I];
			const double High = VP::SprayReach(S.Feet[size_t(I)].Drop, 0.0).Z;
			LightUp(Spray, float(SprayDensity / High) * SprayScale, InGorge, SprayScale > 0.0f && (S.Lake + Spray.At - Camera).Length() < SprayFrom);
			const FW::Foot& F = S.Feet[size_t(I)];
			// How far the camera is from the line the water falls along.
			const AV::DVec3 To = Camera - S.Lake - F.P;
			const double Up = FMath::Clamp(AV::Dot(To, S.Up), 0.0, F.Drop);
			const bool bClose = FallNear > 0.0 && (To - S.Up * Up).Length() < FallNear + 2.0 * F.HalfWidth + 10.0;
			const FVapour& Water = S.Falling[I];
			LightUp(Water, 1.0f, FMath::Min(InGorge * 1.6f, 1.0f), bClose); // it stands clear of the rock: as bright as the foam it falls on
			if (UMaterialInstanceDynamic* M = Water.Material.Get(); M && bClose)
			{
				M->SetVectorParameterValue(TEXT("Size"), FLinearColor(float(F.Drop), float(F.LipHalfWidth), float(F.HalfWidth), float(FallNear)));
				M->SetScalarParameterValue(TEXT("DropCount"), FMath::Clamp(CVarDropCount.GetValueOnGameThread(), 0.0f, 1.0f));
				M->SetScalarParameterValue(TEXT("DropSize"), FMath::Clamp(CVarDropSize.GetValueOnGameThread(), 0.1f, 4.0f));
				M->SetScalarParameterValue(TEXT("DropWear"), FMath::Clamp(CVarDropWear.GetValueOnGameThread(), 0.0f, 3.0f));
				M->SetScalarParameterValue(TEXT("DropBright"), FMath::Clamp(CVarDropBright.GetValueOnGameThread(), 0.0f, 4.0f));
				M->SetScalarParameterValue(TEXT("SplashHigh"), FMath::Clamp(CVarSplashHigh.GetValueOnGameThread(), 0.05f, 4.0f));
			}
			if (S.Horizon.Feet.IsValidIndex(I))
			{
				const FVector3f T = S.Horizon.Feet[I];
				const float AtPool = float(VP::SunOver(SunTan, T.X));
				if (UPointLightComponent* Glow = S.Glow[I].Get())
				{
					// What falls on the froth, half of it thrown back, and the pool fills nearly half of what a wall at its edge sees.
					const FLinearColor On = SunL * float(AtPool * FMath::Max(Sine, 0.0)) + SkyL * (PI * InGorge);
					const FLinearColor Back = On * (0.5f * 0.45f * FMath::Clamp(CVarFoamGlow.GetValueOnGameThread(), 0.0f, 10.0f));
					const float Most = FMath::Max3(Back.R, Back.G, Back.B);
					Glow->SetVisibility(Most > 1.0e-4f);
					if (Most > 1.0e-4f)
					{
						Glow->SetLightColor(FLinearColor(Back.R / Most, Back.G / Most, Back.B / Most), false);
						Glow->SetIntensity(Most);
					}
				}
				if (UMaterialInstanceDynamic* M = Spray.Material.Get())
				{
					M->SetVectorParameterValue(TEXT("Shade"), FLinearColor(AtPool, float(VP::SunOver(SunTan, T.Y)), 0.0f, 0.0f));
				}
				if (UMaterialInstanceDynamic* M = Water.Material.Get())
				{
					M->SetVectorParameterValue(TEXT("Shade"), FLinearColor(AtPool, float(VP::SunOver(SunTan, T.Z)), 0.0f, 0.0f));
				}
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
		Query = UE::Tasks::Launch(UE_SOURCE_LOCATION, [Surface, At, Known = MoveTemp(Known), Layers = CVarFallLayers.GetValueOnGameThread()]() { return Build(Surface, At, Known, Layers); }, UE::Tasks::ETaskPriority::BackgroundNormal);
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
		UpdateVapour(Surface, Camera);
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
		auto Place = [&](const FVapour& V)
		{
			UProceduralMeshComponent* Box = V.Box.Get();
			if (const FVector At = Frames->FrameLocalToEngine(S.Lake + V.At); Box && !Box->GetComponentLocation().Equals(At, 0.05))
			{
				Box->SetWorldLocation(At);
			}
		};
		Place(S.Mist);
		for (const FVapour& Spray : S.Spray)
		{
			Place(Spray);
		}
		for (const FVapour& Water : S.Falling)
		{
			Place(Water);
		}
		for (int32 I = 0; I < S.Glow.Num(); ++I)
		{
			UPointLightComponent* L = S.Glow[I].Get();
			const FVector At = Frames->FrameLocalToEngine(S.Lake + S.Feet[size_t(I)].P - S.Up * 2.0);
			if (L && !L->GetComponentLocation().Equals(At, 0.05))
			{
				L->SetWorldLocation(At);
			}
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
