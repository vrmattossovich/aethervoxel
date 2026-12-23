// Copyright AetherVoxel. All rights reserved.

#include "AVSeaLifeSubsystem.h"
#include "AVLifeMeshBuilder.h"
#include "AVLifeModule.h"

#include "AVCoreConversions.h"
#include "Contracts/AVWaterQuery.h"
#include "Debug/AVDebugSubsystem.h"
#include "Debug/AVStats.h"
#include "Frames/AVFrameSubsystem.h"
#include "Services/AVServiceRegistry.h"

#include "Async/ParallelFor.h"
#include "Camera/PlayerCameraManager.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "GameFramework/Pawn.h"
#include "GameFramework/PlayerController.h"
#include "HAL/IConsoleManager.h"
#include "HAL/PlatformTime.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Misc/PackageName.h"

DECLARE_CYCLE_STAT(TEXT("Sea life"), STAT_AV_SeaLife, STATGROUP_AetherVoxel);
DECLARE_CYCLE_STAT(TEXT("Sea life bed job"), STAT_AV_SeaLifeBed, STATGROUP_AetherVoxel);
DECLARE_DWORD_COUNTER_STAT(TEXT("Sea animals"), STAT_AV_SeaAnimals, STATGROUP_AetherVoxel);

static TAutoConsoleVariable<bool> CVarSeaEnable(TEXT("AV.Sea.Enable"), true,
	TEXT("Fish, sharks, rays, turtles and jellyfish near the camera. 0 removes them (the reef plants stay)."));
static TAutoConsoleVariable<int32> CVarSeaMaxFish(TEXT("AV.Sea.MaxFish"), 1400,
	TEXT("Most animals simulated at once. Big animals come first, then the nearest groups."));
static TAutoConsoleVariable<float> CVarSeaDensity(TEXT("AV.Sea.Density"), 1.0f,
	TEXT("Scales the number of groups of every species."));
static TAutoConsoleVariable<float> CVarSeaLodScale(TEXT("AV.Sea.LodScale"), 1.0f,
	TEXT("Scales the distances at which animals switch to simpler meshes and disappear."));

namespace
{
	constexpr int32 BedNodes = 65;      // 256 m across
	constexpr float BedCell = 4.0f;
	constexpr double BedMoveM = 24.0;   // new samples after moving this far
	constexpr double ActiveHeightM = 45.0; // no life drawn from higher above the water than this
	constexpr double CellSizeM = 60.0;
	constexpr int32 DataFloats = 11;    // see av_setup_sealife.py

	FVector ToLocalUU(const AV::Life::Vec3& P, double Radius)
	{
		// The simulation's Z is height above the curved sea; the component is flat.
		const double Drop = (double(P.X) * P.X + double(P.Y) * P.Y) / (2.0 * Radius);
		return FVector(P.X * 100.0, P.Y * 100.0, (double(P.Z) - Drop) * 100.0);
	}

	FString Squeeze(const FString& S) { return S.Replace(TEXT(" "), TEXT("")).ToLower(); }

	int32 FindSpeciesLoose(const FString& Name)
	{
		const std::vector<AV::Life::Species>& Lib = AV::Life::SpeciesLibrary();
		for (int32 I = 0; I < int32(Lib.size()); ++I)
		{
			if (Squeeze(UTF8_TO_TCHAR(Lib[size_t(I)].Name)) == Squeeze(Name))
			{
				return I;
			}
		}
		return INDEX_NONE;
	}

	/** Distance (m) past which an animal of this length is not drawn. */
	float CullDistanceFor(float LengthM) { return FMath::Clamp(LengthM * 260.0f, 28.0f, 130.0f); }
}

bool UAVSeaLifeSubsystem::DoesSupportWorldType(const EWorldType::Type WorldType) const
{
	return WorldType == EWorldType::Game || WorldType == EWorldType::PIE;
}

TStatId UAVSeaLifeSubsystem::GetStatId() const
{
	RETURN_QUICK_DECLARE_CYCLE_STAT(UAVSeaLifeSubsystem, STATGROUP_Tickables);
}

void UAVSeaLifeSubsystem::Initialize(FSubsystemCollectionBase& Collection)
{
	Super::Initialize(Collection);
	Collection.InitializeDependency<UAVFrameSubsystem>();
	Collection.InitializeDependency<UAVServiceRegistry>();
	Collection.InitializeDependency<UAVEventBus>();
	Collection.InitializeDependency<UAVDebugSubsystem>();
}

void UAVSeaLifeSubsystem::OnWorldBeginPlay(UWorld& InWorld)
{
	Super::OnWorldBeginPlay(InWorld);
	if (UAVEventBus* Bus = UAVEventBus::Get(this))
	{
		HandoffHandle = Bus->Subscribe<FAVFrameHandoffEvent>([this](const FAVFrameHandoffEvent&) { bResetRequested = true; });
		ServiceHandle = Bus->Subscribe<FAVServiceChangedEvent>([this](const FAVServiceChangedEvent& E)
		{
			if (E.Interface == UAVPlanetSurface::StaticClass())
			{
				WaitForBed(); // the job reads the surface through a raw pointer
				bResetRequested = true;
			}
		});
	}
	if (UAVDebugSubsystem* Debug = InWorld.GetSubsystem<UAVDebugSubsystem>())
	{
		OverlayHandle = Debug->OnCollectOverlayLines.AddUObject(this, &UAVSeaLifeSubsystem::CollectOverlay);
	}
	if (UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this))
	{
		Registry->Register<IAVVegetationMeshProvider>(this);
	}
	FActorSpawnParameters Params;
	Params.Name = TEXT("AV_SeaLife");
	Params.ObjectFlags |= RF_Transient;
	Host = InWorld.SpawnActor<AActor>(AActor::StaticClass(), FTransform::Identity, Params);
	if (Host)
	{
		USceneComponent* Root = NewObject<USceneComponent>(Host, TEXT("Root"));
		Root->SetMobility(EComponentMobility::Movable);
		Host->SetRootComponent(Root);
		Root->RegisterComponent();
	}
}

void UAVSeaLifeSubsystem::Deinitialize()
{
	WaitForBed();
	if (UAVEventBus* Bus = UAVEventBus::Get(this))
	{
		Bus->Unsubscribe(HandoffHandle);
		Bus->Unsubscribe(ServiceHandle);
	}
	if (UAVDebugSubsystem* Debug = GetWorld() ? GetWorld()->GetSubsystem<UAVDebugSubsystem>() : nullptr)
	{
		Debug->OnCollectOverlayLines.Remove(OverlayHandle);
	}
	if (UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this))
	{
		Registry->Unregister<IAVVegetationMeshProvider>(this);
	}
	Super::Deinitialize();
}

void UAVSeaLifeSubsystem::WaitForBed()
{
	if (BedTask.IsValid())
	{
		BedTask.Wait();
		BedTask = {};
	}
}

void UAVSeaLifeSubsystem::ResetBody()
{
	bResetRequested = false;
	WaitForBed();
	Sim.Clear();
	Sim.Fauna.clear();
	Sim.Bed = AV::Life::BedField{};
	LastTransforms.Reset();
	MeshQueue.Reset();
	HideAll();
	bHaveBed = false;
	bActive = false;
	Surface = nullptr;
	SurfaceObject = nullptr;

	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	ActiveBody = Frames ? Frames->GetActiveFrameId() : NAME_None;
	UObject* Obj = Registry ? Registry->GetRaw(UAVPlanetSurface::StaticClass(), ActiveBody) : nullptr;
	const IAVPlanetSurface* S = Cast<IAVPlanetSurface>(Obj);
	if (!S || !S->HasSolidSurface() || S->GetSeaLife().IsEmpty())
	{
		return;
	}
	Surface = S;
	SurfaceObject = Obj;
	// The body id is the seed: the same reef has the same residents in every session.
	LifeSeed = AV::Mix64(uint64(FCrc::StrCrc32(*ActiveBody.ToString())) ^ 0x5EA11FEull);
	Cells = AV::Life::CellGrid(S->GetMeanRadius(), CellSizeM);
	int32 Unknown = 0;
	for (const FAVSeaLifeEntry& E : S->GetSeaLife())
	{
		AV::Life::FaunaEntry F;
		F.Species = FindSpeciesLoose(E.Species.ToString());
		if (F.Species == INDEX_NONE)
		{
			++Unknown;
			UE_LOG(LogAVLife, Warning, TEXT("%s: no species '%s' in the library."), *ActiveBody.ToString(), *E.Species.ToString());
			continue;
		}
		F.GroupsPerHectare = E.GroupsPerHectare;
		F.GroupMin = FMath::Max(E.GroupMin, 1);
		F.GroupMax = FMath::Max(E.GroupMax, F.GroupMin);
		F.MinTempC = E.MinTempC;
		F.MaxTempC = E.MaxTempC;
		F.MinDepth = E.MinDepth;
		F.MaxDepth = E.MaxDepth;
		F.Reef = E.ReefAffinity;
		F.Kelp = E.KelpAffinity;
		F.bLake = E.bLake;
		Sim.Fauna.push_back(F);
		MeshQueue.AddUnique(F.Species);
	}
	UE_LOG(LogAVLife, Log, TEXT("%s: %d kinds of sea and lake animals (%d unknown)."), *ActiveBody.ToString(), int32(Sim.Fauna.size()), Unknown);
}

bool UAVSeaLifeSubsystem::CameraFrameLocal(AV::DVec3& OutPosition, FVector& OutForward) const
{
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const APlayerController* PC = GetWorld() ? GetWorld()->GetFirstPlayerController() : nullptr;
	if (!Frames || !PC || !PC->PlayerCameraManager)
	{
		return false;
	}
	OutPosition = Frames->EngineToFrameLocal(PC->PlayerCameraManager->GetCameraLocation());
	OutForward = PC->PlayerCameraManager->GetCameraRotation().Vector();
	return OutPosition.LengthSquared() > 1.0;
}

void UAVSeaLifeSubsystem::UpdateBed(const AV::DVec3& Camera)
{
	if (BedTask.IsValid() && BedTask.IsCompleted())
	{
		const TSharedPtr<FAVSeaBedSample> R = BedTask.GetResult();
		BedTask = {};
		if (R.IsValid())
		{
			// The animals keep their places on the planet; only their coordinates change. Last frame's
			// transforms stay in the old component space on purpose: the renderer pairs them with the
			// component's previous matrix.
			if (bHaveBed)
			{
				Sim.Shift(Frame, R->Frame);
			}
			Frame = R->Frame;
			Sim.Bed = MoveTemp(R->Field);
			WetNodes = R->WetNodes;
			LastBedMs = R->Milliseconds;
			bHaveBed = true;
			PopulateTimer = 0.0;
		}
	}
	const double Height = Camera.Length() - Frame.Radius;
	const bool bMoved = !bHaveBed || (Camera - BedCentre).Length() > BedMoveM;
	if (BedTask.IsValid() || !bMoved)
	{
		return;
	}

	// Which water are we near? The column under the camera decides, else the ocean, else the last one.
	const AV::DVec3 Up = Camera.Normalized();
	const FAVSurfacePoint Here = Surface->QuerySurface(FVector3d(Up.X, Up.Y, Up.Z), 2);
	double Sea = 0.0;
	double Datum = Surface->GetMeanRadius();
	if (Here.bUnderwater)
	{
		Datum += Here.WaterSurfaceHeight;
	}
	else if (bHaveBed && WetNodes > 0 && FMath::Abs(Height) < ActiveHeightM)
	{
		Datum = Frame.Radius; // on the bank of a lake we know
	}
	else if (!Surface->GetSeaLevelRadius(Sea))
	{
		return;
	}
	if (Camera.Length() - Datum > ActiveHeightM)
	{
		return;
	}
	BedCentre = Camera;
	const AV::Life::Anchor NewFrame = AV::Life::Anchor::At(Up, Datum);
	BedTask = UE::Tasks::Launch(UE_SOURCE_LOCATION, [S = Surface, NewFrame]() -> TSharedPtr<FAVSeaBedSample>
	{
		SCOPE_CYCLE_COUNTER(STAT_AV_SeaLifeBed);
		const double T0 = FPlatformTime::Seconds();
		TSharedPtr<FAVSeaBedSample> R = MakeShared<FAVSeaBedSample>();
		R->Frame = NewFrame;
		AV::Life::BedField& B = R->Field;
		B.N = BedNodes;
		B.Cell = BedCell;
		B.X0 = B.Y0 = -0.5f * BedCell * float(BedNodes - 1);
		B.Nodes.resize(size_t(BedNodes) * size_t(BedNodes));
		const double Base = NewFrame.Radius - S->GetMeanRadius();
		for (int32 J = 0; J < BedNodes; ++J)
		{
			for (int32 I = 0; I < BedNodes; ++I)
			{
				const AV::DVec3 D = NewFrame.ToPlanet({B.X0 + BedCell * float(I), B.Y0 + BedCell * float(J), 0.0f}).Normalized();
				const FAVSurfacePoint P = S->QuerySurface(FVector3d(D.X, D.Y, D.Z), 2);
				AV::Life::BedField::Node& N = B.Nodes[size_t(J * BedNodes + I)];
				N.Bed = float(P.Height - Base);
				N.bWet = P.bUnderwater;
				N.bLake = P.bUnderwater && P.WaterKind == EAVWaterKind::Lake;
				N.Water = P.bUnderwater ? float(P.WaterSurfaceHeight - Base) : 0.0f;
				N.TempC = float(P.TemperatureC);
				N.Reef = P.ReefCover;
				N.Kelp = P.KelpCover;
				R->WetNodes += N.bWet ? 1 : 0;
			}
		}
		R->Milliseconds = (FPlatformTime::Seconds() - T0) * 1000.0;
		return R;
	});
}

AV::Life::Diver UAVSeaLifeSubsystem::FindDiver() const
{
	AV::Life::Diver D;
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	const APlayerController* PC = GetWorld()->GetFirstPlayerController();
	const APawn* Pawn = PC ? PC->GetPawn() : nullptr;
	const IAVWaterQuery* Water = Registry ? Registry->Get<IAVWaterQuery>() : nullptr;
	if (!Frames || !Pawn || !Water)
	{
		return D;
	}
	const FAVWaterSample W = Water->QueryWater(Pawn->GetActorLocation());
	if (!W.bHasWater || W.MeanDepth < -0.4)
	{
		return D;
	}
	D.bPresent = true;
	D.P = Frame.ToLocal(Frames->EngineToFrameLocal(Pawn->GetActorLocation()));
	const AV::DVec3 V = AV::ToDVec(Pawn->GetVelocity()) * AV::UUToMetres;
	D.V = {float(AV::Dot(V, Frame.East)), float(AV::Dot(V, Frame.North)), float(AV::Dot(V, Frame.Up))};
	return D;
}

void UAVSeaLifeSubsystem::Tick(float DeltaTime)
{
	Super::Tick(DeltaTime);
	AV_SCOPE_CYCLE(STAT_AV_SeaLife, SeaLife);
	if (bResetRequested || (Surface && !SurfaceObject.IsValid()))
	{
		ResetBody();
	}
	AV::DVec3 Camera;
	FVector Forward;
	if (!Surface || !Host || !CVarSeaEnable.GetValueOnGameThread() || !CameraFrameLocal(Camera, Forward))
	{
		if (bActive)
		{
			ClearAnimals();
			HideAll();
			bActive = false;
		}
		return;
	}

	// Meshes are built one species a frame, so entering a world never stalls on all of them.
	if (!MeshQueue.IsEmpty())
	{
		EnsureVisual(MeshQueue.Pop(EAllowShrinking::No));
	}

	UpdateBed(Camera);
	const bool bNear = bHaveBed && WetNodes > 0 && Camera.Length() - Frame.Radius < ActiveHeightM * 1.2 && (Camera - BedCentre).Length() < 160.0;
	if (!bNear)
	{
		if (bActive)
		{
			ClearAnimals();
			HideAll();
			bActive = false;
		}
		return;
	}
	bActive = true;

	const double T0 = FPlatformTime::Seconds();
	const AV::Life::Vec3 Focus = Frame.ToLocal(Camera);
	PopulateTimer -= DeltaTime;
	if (PopulateTimer <= 0.0)
	{
		PopulateTimer = 0.35;
		Sim.Config.MaxAnimals = FMath::Clamp(CVarSeaMaxFish.GetValueOnGameThread(), 0, 6000);
		Sim.Config.Density = FMath::Clamp(CVarSeaDensity.GetValueOnGameThread(), 0.0f, 5.0f);
		Sim.Populate(Focus, Frame, Cells, LifeSeed);
	}
	Sim.Step(DeltaTime, FindDiver());
	const double T1 = FPlatformTime::Seconds();
	Render(Focus);
	LastSimMs = FMath::Lerp(LastSimMs, (T1 - T0) * 1000.0, 0.05);
	LastRenderMs = FMath::Lerp(LastRenderMs, (FPlatformTime::Seconds() - T1) * 1000.0, 0.05);
	SET_DWORD_STAT(STAT_AV_SeaAnimals, Sim.NumAnimals());
}

void UAVSeaLifeSubsystem::Render(const AV::Life::Vec3& Camera)
{
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	// Component space = simulation space in cm.
	const FMatrix Axes(AV::ToFVector(Frame.East), AV::ToFVector(Frame.North), AV::ToFVector(Frame.Up), FVector::ZeroVector);
	const FQuat HostRotation(Axes);
	Host->SetActorLocationAndRotation(Frames->FrameLocalToEngine(Frame.Up * Frame.Radius), HostRotation);

	for (TPair<int32, FAVSeaSpeciesVisual>& P : Visuals)
	{
		for (int32 L = 0; L < FAVSeaSpeciesVisual::NumLods; ++L)
		{
			P.Value.Current[L].Reset();
			P.Value.Previous[L].Reset();
			P.Value.Data[L].Reset();
			P.Value.Drawn[L] = 0;
		}
	}

	const std::vector<AV::Life::Species>& Lib = AV::Life::SpeciesLibrary();
	const float LodScale = FMath::Clamp(CVarSeaLodScale.GetValueOnGameThread(), 0.1f, 5.0f);
	TMap<uint64, TArray<FTransform>> NewTransforms;
	NewTransforms.Reserve(int32(Sim.Groups.size()));
	for (const AV::Life::Group& G : Sim.Groups)
	{
		if (!EnsureVisual(G.Species))
		{
			continue;
		}
		FAVSeaSpeciesVisual& Visual = Visuals[G.Species];
		const AV::Life::Species& S = Lib[size_t(G.Species)];
		const float Cull = CullDistanceFor(S.Length) * LodScale;
		const float Grow = G.Fade * G.Fade * (3.0f - 2.0f * G.Fade);
		const TArray<FTransform>* Last = LastTransforms.Find(G.Id);
		TArray<FTransform>& Kept = NewTransforms.Add(G.Id);
		Kept.Reserve(int32(G.Members.size()));
		for (int32 I = 0; I < int32(G.Members.size()); ++I)
		{
			const AV::Life::Animal& A = G.Members[size_t(I)];
			const float Distance = (A.P - Camera).Length();

			// Body axes in the simulation frame: forward, up (banked), and side = up x forward.
			FVector F, U;
			if (S.HabitKind == AV::Life::Habit::Drifter)
			{
				const float Az = A.Tint * UE_TWO_PI;
				F = FVector(FMath::Cos(Az), FMath::Sin(Az), 0.25f * A.Roll);
				U = FVector(0.12f * FMath::Sin(Az * 3.0f), A.Roll, 1.0f).GetSafeNormal();
			}
			else
			{
				F = FVector(A.V.X, A.V.Y, A.V.Z);
				U = FVector::UpVector;
			}
			F = F.GetSafeNormal(UE_SMALL_NUMBER, FVector::ForwardVector);
			FVector Side = FVector::CrossProduct(U, F).GetSafeNormal(UE_SMALL_NUMBER, FVector::RightVector);
			U = FVector::CrossProduct(F, Side);
			if (S.HabitKind != AV::Life::Habit::Drifter && FMath::Abs(A.Roll) > 1e-3f)
			{
				const FQuat Bank(F, A.Roll);
				Side = Bank.RotateVector(Side);
				U = Bank.RotateVector(U);
			}
			const float Size = A.Size * FMath::Max(Grow, 0.01f);
			const FTransform T(FQuat(FMatrix(F, Side, U, FVector::ZeroVector)), ToLocalUU(A.P, Frame.Radius), FVector(Size));
			Kept.Add(T);
			if (Distance > Cull + S.Length)
			{
				continue;
			}
			const int32 Lod = Distance < FMath::Max(2.5f, 12.0f * A.Size) * LodScale ? 0 : (Distance < FMath::Max(11.0f, 40.0f * A.Size) * LodScale ? 1 : 2);
			Visual.Current[Lod].Add(T);
			++Visual.Drawn[Lod];
			if (Last && Last->IsValidIndex(I) && S.HabitKind != AV::Life::Habit::Drifter)
			{
				// Self-check for the report: does the nose point where the body really went?
				const FVector Went = T.GetTranslation() - (*Last)[I].GetTranslation();
				if (Went.SizeSquared() > 0.01)
				{
					Visual.FacingDot = FMath::Lerp(Visual.FacingDot, float(FVector::DotProduct(Went.GetSafeNormal(), T.GetUnitAxis(EAxis::X))), 0.01f);
				}
			}
			Visual.Previous[Lod].Add(Last && Last->IsValidIndex(I) ? (*Last)[I] : T);
			const FVector WorldSide = HostRotation.RotateVector(Side), WorldUp = HostRotation.RotateVector(U);
			Visual.Data[Lod].Append({A.Phase, A.Amp, A.Bend, A.Tint, float(WorldSide.X), float(WorldSide.Y), float(WorldSide.Z), float(WorldUp.X), float(WorldUp.Y), float(WorldUp.Z), Size});
		}
	}
	LastTransforms = MoveTemp(NewTransforms);

	for (TPair<int32, FAVSeaSpeciesVisual>& P : Visuals)
	{
		for (int32 L = 0; L < FAVSeaSpeciesVisual::NumLods; ++L)
		{
			FlushLod(P.Value, L);
		}
	}
}

void UAVSeaLifeSubsystem::FlushLod(FAVSeaSpeciesVisual& Visual, int32 Lod)
{
	UInstancedStaticMeshComponent* C = Visual.Components.IsValidIndex(Lod) ? Visual.Components[Lod].Get() : nullptr;
	if (!C)
	{
		return;
	}
	TArray<FTransform>& Cur = Visual.Current[Lod];
	TArray<FTransform>& Prev = Visual.Previous[Lod];
	TArray<float>& Data = Visual.Data[Lod];
	const int32 Used = Cur.Num();
	if (Used == 0)
	{
		if (C->IsVisible())
		{
			C->SetVisibility(false);
		}
		return;
	}
	// Instances are added in blocks; the spare ones hide inside the first animal, too small to see.
	const int32 Wanted = FMath::DivideAndRoundUp(Used, 32) * 32;
	int32& Capacity = Visual.Capacity[Lod];
	const bool bRebuild = Used > Capacity || Wanted * 4 < Capacity;
	if (bRebuild)
	{
		Capacity = Wanted;
	}
	FTransform Hidden = Cur[0];
	Hidden.SetScale3D(FVector(1.0e-4));
	const TArray<float> FirstData(Data.GetData(), DataFloats);
	while (Cur.Num() < Capacity)
	{
		Cur.Add(Hidden);
		Prev.Add(Hidden);
		Data.Append(FirstData);
		Data[Data.Num() - 1] = 1.0e-4f; // size: no swimming offset either
	}
	if (bRebuild)
	{
		C->ClearInstances();
		C->AddInstances(Cur, /*bShouldReturnIndices*/ false, /*bWorldSpace*/ false, /*bUpdateNavigation*/ false);
		// Must come after the instances exist: it sizes the previous-transform array to match them.
		C->SetHasPerInstancePrevTransforms(true);
	}
	C->BatchUpdateInstancesTransforms(0, Cur, Prev, /*bWorldSpace*/ false, /*bMarkRenderStateDirty*/ false, /*bTeleport*/ true);
	for (int32 I = 0; I < Capacity; ++I)
	{
		C->SetCustomData(I, TArrayView<const float>(Data.GetData() + I * DataFloats, DataFloats), /*bMarkRenderStateDirty*/ false);
	}
	C->MarkRenderInstancesDirty();
	if (!C->IsVisible())
	{
		C->SetVisibility(true);
	}
}

void UAVSeaLifeSubsystem::HideAll()
{
	for (TPair<int32, FAVSeaSpeciesVisual>& P : Visuals)
	{
		for (UInstancedStaticMeshComponent* C : P.Value.Components)
		{
			if (C)
			{
				C->SetVisibility(false);
			}
		}
	}
	SET_DWORD_STAT(STAT_AV_SeaAnimals, 0);
}

UMaterialInterface* UAVSeaLifeSubsystem::LoadSeaMaterial(const TCHAR* Name)
{
	const FString Package = FString::Printf(TEXT("/Game/AVLife/Materials/%s"), Name);
	UMaterialInterface* M = FPackageName::DoesPackageExist(Package) ? LoadObject<UMaterialInterface>(nullptr, *FString::Printf(TEXT("%s.%s"), *Package, Name)) : nullptr;
	if (!M)
	{
		if (!bMaterialsMissing)
		{
			UE_LOG(LogAVLife, Warning, TEXT("%s is missing: sea life draws in plain grey and does not swim. Run Tools/Editor/av_setup_sealife.py in the editor."), *Package);
		}
		bMaterialsMissing = true;
		M = LoadObject<UMaterialInterface>(nullptr, TEXT("/Engine/BasicShapes/BasicShapeMaterial.BasicShapeMaterial"));
	}
	KeepMaterials.AddUnique(M);
	return M;
}

bool UAVSeaLifeSubsystem::EnsureVisual(int32 Species)
{
	if (const FAVSeaSpeciesVisual* Have = Visuals.Find(Species))
	{
		return !Have->Components.IsEmpty();
	}
	const std::vector<AV::Life::Species>& Lib = AV::Life::SpeciesLibrary();
	if (!Host || Species < 0 || Species >= int32(Lib.size()))
	{
		return false;
	}
	const double T0 = FPlatformTime::Seconds();
	const AV::Life::Species& S = Lib[size_t(Species)];
	const FString Name = FString(UTF8_TO_TCHAR(S.Name)).Replace(TEXT(" "), TEXT(""));
	FAVSeaSpeciesVisual& V = Visuals.Add(Species);
	V.Material = UMaterialInstanceDynamic::Create(LoadSeaMaterial(TEXT("M_AVFish")), this);
	V.Material->SetScalarParameterValue(TEXT("Motion"), float(uint8(S.MotionKind)));
	V.Material->SetScalarParameterValue(TEXT("BeatAmp"), S.BeatAmp);
	V.Material->SetScalarParameterValue(TEXT("Shine"), S.Shine);
	V.Material->SetScalarParameterValue(TEXT("Gills"), S.Gills);
	V.Material->SetScalarParameterValue(TEXT("Scales"), S.BodyKind == AV::Life::Body::Fish && S.Gills <= 0.0f ? 1.0f : 0.0f);
	V.Material->SetScalarParameterValue(TEXT("Glass"), S.BodyKind == AV::Life::Body::Jelly ? 1.0f : 0.0f);
	const bool bBig = S.Length > 0.9f;
	for (int32 L = 0; L < FAVSeaSpeciesVisual::NumLods; ++L)
	{
		UStaticMesh* Mesh = AV::Life::BuildStaticMesh(this, FString::Printf(TEXT("SM_Sea_%s_%d"), *Name, L), {AV::Life::BuildSpecies(S, L)}, {}, V.Material, 0.0f);
		V.Meshes.Add(Mesh);
		UInstancedStaticMeshComponent* C = NewObject<UInstancedStaticMeshComponent>(Host, NAME_None, RF_Transient);
		C->SetMobility(EComponentMobility::Movable);
		C->SetStaticMesh(Mesh);
		C->SetNumCustomDataFloats(DataFloats);
		C->SetCollisionEnabled(ECollisionEnabled::NoCollision);
		C->SetGenerateOverlapEvents(false);
		C->SetCanEverAffectNavigation(false);
		// Only big animals throw a shadow worth its cost: every caster redraws its shadow pages each frame.
		C->SetCastShadow(bBig && L < 2);
		C->bAffectDistanceFieldLighting = false;
		C->bAffectDynamicIndirectLighting = false;
		C->SetVisibleInRayTracing(false);
		C->SetBoundsScale(1.6f); // tails and wings swing outside the still pose
		C->SetVisibility(false);
		C->SetupAttachment(Host->GetRootComponent());
		C->RegisterComponent();
		V.Components.Add(C);
	}
	MeshBuildMs += (FPlatformTime::Seconds() - T0) * 1000.0;
	return true;
}

bool UAVSeaLifeSubsystem::GetVegetationMeshes(const FAVVegetationType& Type, FAVVegetationMeshSet& Out)
{
	const std::vector<AV::Life::ReefType>& Lib = AV::Life::ReefLibrary();
	const int32 Index = AV::Life::FindReefType(TCHAR_TO_UTF8(*Type.Name.ToString()));
	if (Index < 0)
	{
		return false;
	}
	const AV::Life::ReefType& R = Lib[size_t(Index)];
	const bool bKelp = Type.Kind == EAVVegetationKind::Kelp;
	if (!ReefMeshIndex.Contains(Index))
	{
		const double T0 = FPlatformTime::Seconds();
		const FString Name = FString(UTF8_TO_TCHAR(R.Name)).Replace(TEXT(" "), TEXT(""));
		UMaterialInstanceDynamic* M = UMaterialInstanceDynamic::Create(LoadSeaMaterial(R.bLeaf ? TEXT("M_AVSeaLeaf") : (R.Sway > 0.0f ? TEXT("M_AVReef") : TEXT("M_AVReefStill"))), this);
		M->SetScalarParameterValue(TEXT("Sway"), R.Sway);
		KeepMaterials.Add(M);
		TArray<int32>& Mine = ReefMeshIndex.Add(Index);
		// Growing is pure code: every form and level at once on the worker threads.
		const bool bPile = R.Build == &AV::Life::BuildHead || R.Build == &AV::Life::BuildGarden;
		std::vector<AV::Life::Mesh> Grown(R.Forms.size() * 3);
		ParallelFor(int32(Grown.size()), [&Grown, &R](int32 I)
		{
			Grown[size_t(I)] = R.Build(uint64(I / 3) * 7 + 3, I % 3, R.Forms[size_t(I / 3)]);
		});
		// Every colour form in its own shape; a scattered plant picks one.
		for (size_t F = 0; F < R.Forms.size(); ++F)
		{
			std::vector<AV::Life::Mesh> Lods(Grown.begin() + ptrdiff_t(F) * 3, Grown.begin() + ptrdiff_t(F) * 3 + 3);
			const TArray<float> Switch = bKelp ? TArray<float>{0.0f, 9.0f, 28.0f} : (bPile ? TArray<float>{0.0f, 7.0f, 20.0f} : TArray<float>{0.0f, 6.0f, 20.0f});
			if (UStaticMesh* Mesh = AV::Life::BuildStaticMesh(this, FString::Printf(TEXT("SM_Reef_%s_%d"), *Name, int32(F)), Lods, Switch, M, R.Sway * 1.5f))
			{
				Mine.Add(ReefMeshes.Add(Mesh));
			}
		}
		const double Ms = (FPlatformTime::Seconds() - T0) * 1000.0;
		MeshBuildMs += Ms;
		UE_LOG(LogAVLife, Log, TEXT("grew %s: %d forms in %.0f ms"), *Name, Mine.Num(), Ms);
	}
	for (int32 I : ReefMeshIndex[Index])
	{
		Out.Meshes.Add(ReefMeshes[I]);
	}
	Out.CullDistanceM = R.CullDistance;
	Out.SinkDepthM = 0.05f;
	Out.bCastShadow = R.bShadow;
	return !Out.Meshes.IsEmpty();
}

bool UAVSeaLifeSubsystem::SpawnInView(const FString& SpeciesName, double DistanceM, int32 Count)
{
	const int32 Species = FindSpeciesLoose(SpeciesName);
	AV::DVec3 Camera;
	FVector Forward;
	if (Species == INDEX_NONE)
	{
		TArray<FString> Names;
		for (const AV::Life::Species& S : AV::Life::SpeciesLibrary())
		{
			Names.Add(FString(UTF8_TO_TCHAR(S.Name)).Replace(TEXT(" "), TEXT("")));
		}
		UE_LOG(LogAVLife, Warning, TEXT("AV.Sea.Spawn: no species '%s'. Known: %s"), *SpeciesName, *FString::Join(Names, TEXT(", ")));
		return false;
	}
	if (!bActive || !CameraFrameLocal(Camera, Forward))
	{
		UE_LOG(LogAVLife, Warning, TEXT("AV.Sea.Spawn: not near open water (try AV.Player.GotoWater or AV.Player.GotoReef)."));
		return false;
	}
	const AV::Life::Vec3 At = Frame.ToLocal(Camera + AV::ToDVec(Forward) * DistanceM);
	const uint64 Id = AV::Mix64(0xF15Eull + NextPinned++) | 1ull;
	AV::Life::Group* G = Sim.Spawn(Species, FMath::Clamp(Count, 1, 400), At, Id, 1.0f, /*bPinned*/ true, /*bKeepZ*/ true);
	if (!G)
	{
		return false;
	}
	G->Interest = 0.0f; // sharks come to look at once
	UE_LOG(LogAVLife, Log, TEXT("AV.Sea.Spawn: %d x %hs, %.0f m ahead."), int32(G->Members.size()), AV::Life::SpeciesLibrary()[size_t(Species)].Name, DistanceM);
	return true;
}

void UAVSeaLifeSubsystem::ClearAnimals()
{
	Sim.Clear();
	LastTransforms.Reset();
}

void UAVSeaLifeSubsystem::CollectOverlay(TArray<FString>& Lines) const
{
	if (bActive)
	{
		Lines.Add(FString::Printf(TEXT("sea life  %d animals in %d groups  sim %.2f ms  draw %.2f ms  bed %.0f ms (worker)"),
			Sim.NumAnimals(), int32(Sim.Groups.size()), LastSimMs, LastRenderMs, LastBedMs));
	}
}

void UAVSeaLifeSubsystem::Report() const
{
	UE_LOG(LogAVLife, Log, TEXT("AVSea: body %s, %s, %d animals in %d groups, %d of %d bed nodes under water, materials %s"), *ActiveBody.ToString(),
		bActive ? TEXT("active") : TEXT("idle (no open water near)"), Sim.NumAnimals(), int32(Sim.Groups.size()), WetNodes, BedNodes * BedNodes, bMaterialsMissing ? TEXT("MISSING") : TEXT("ok"));
	UE_LOG(LogAVLife, Log, TEXT("AVSea: sim %.2f ms, draw %.2f ms (game thread), bed job %.0f ms (worker), meshes built in %.0f ms"), LastSimMs, LastRenderMs, LastBedMs, MeshBuildMs);
	AV::Life::Vec3 Eye;
	if (Sim.Bed.Valid())
	{
		AV::DVec3 Camera;
		FVector Forward;
		if (CameraFrameLocal(Camera, Forward))
		{
			const AV::Life::Vec3 C = Frame.ToLocal(Camera);
			Eye = C;
			const AV::Life::BedField::Node N = Sim.Bed.Sample(C.X, C.Y);
			UE_LOG(LogAVLife, Log, TEXT("AVSea: here depth %.1f m of %.1f m, %.1f C, reef %.2f, kelp %.2f"), N.Water - C.Z, N.Water - N.Bed, N.TempC, N.Reef, N.Kelp);
		}
	}
	const std::vector<AV::Life::Species>& Lib = AV::Life::SpeciesLibrary();
	for (int32 I = 0; I < int32(Lib.size()); ++I)
	{
		int32 Groups = 0, Animals = 0;
		float Nearest = 1.0e6f;
		for (const AV::Life::Group& G : Sim.Groups)
		{
			Groups += G.Species == I ? 1 : 0;
			Animals += G.Species == I ? int32(G.Members.size()) : 0;
			for (size_t K = 0; G.Species == I && K < G.Members.size(); ++K)
			{
				Nearest = FMath::Min(Nearest, (G.Members[K].P - Eye).Length());
			}
		}
		if (Groups > 0)
		{
			const FAVSeaSpeciesVisual* V = Visuals.Find(I);
			UE_LOG(LogAVLife, Log, TEXT("AVSea:   %-16hs %4d in %2d groups, drawn %d / %d / %d (near / mid / far detail), nearest %.1f m, faces its travel %.2f"), Lib[size_t(I)].Name, Animals, Groups,
				V ? V->Drawn[0] : 0, V ? V->Drawn[1] : 0, V ? V->Drawn[2] : 0, Nearest, V ? V->FacingDot : 0.0f);
		}
	}
}

static FAutoConsoleCommandWithWorldAndArgs GAVSeaReportCmd(TEXT("AV.Sea.Report"),
	TEXT("Log the animals around the camera and what they cost."),
	FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>&, UWorld* World)
	{
		if (const UAVSeaLifeSubsystem* Sea = World ? World->GetSubsystem<UAVSeaLifeSubsystem>() : nullptr)
		{
			Sea->Report();
		}
	}));

static FAutoConsoleCommandWithWorldAndArgs GAVSeaSpawnCmd(TEXT("AV.Sea.Spawn"),
	TEXT("AV.Sea.Spawn <Species> [DistanceM=8] [Count=1] - put a group in front of the camera, e.g. AV.Sea.Spawn ReefShark 15 2."),
	FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
	{
		if (UAVSeaLifeSubsystem* Sea = World ? World->GetSubsystem<UAVSeaLifeSubsystem>() : nullptr)
		{
			Sea->SpawnInView(Args.Num() > 0 ? Args[0] : FString(), Args.Num() > 1 ? FCString::Atod(*Args[1]) : 8.0, Args.Num() > 2 ? FCString::Atoi(*Args[2]) : 1);
		}
	}));

static FAutoConsoleCommandWithWorldAndArgs GAVSeaClearCmd(TEXT("AV.Sea.Clear"),
	TEXT("Remove every sea animal; the ones that live here come back at once."),
	FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>&, UWorld* World)
	{
		if (UAVSeaLifeSubsystem* Sea = World ? World->GetSubsystem<UAVSeaLifeSubsystem>() : nullptr)
		{
			Sea->ClearAnimals();
		}
	}));
