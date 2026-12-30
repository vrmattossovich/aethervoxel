// Copyright AetherVoxel. All rights reserved.

#include "AVLooseStonesSubsystem.h"

#include "AVCoreConversions.h"
#include "AVCoreModule.h"
#include "AVPlantBaker.h"
#include "AVRenderSettings.h"
#include "AVVegetationLibrary.h"
#include "Contracts/AVPlanetSurface.h"
#include "Contracts/AVSurfaceTrails.h"
#include "Frames/AVFrameSubsystem.h"
#include "Services/AVServiceRegistry.h"

#include "Components/InstancedStaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "GameFramework/Character.h"
#include "GameFramework/CharacterMovementComponent.h"
#include "GameFramework/PlayerController.h"
#include "HAL/IConsoleManager.h"
#include "Misc/PackageName.h"

static TAutoConsoleVariable<bool> CVarStones(TEXT("AV.Ground.LooseStones"), true,
	TEXT("Loose stones around a walking player, which roll away when kicked."));

namespace Stones = AV::Render::Stones;

namespace AVLooseStonesPrivate
{
	constexpr double MakeRadius = 9.0;  // m
	constexpr double KeepRadius = 11.0; // m
	constexpr int32 CellsPerTick = 12;  // one trace and one material query each, and a trace per stone
	constexpr double MaxSpeed = 15.0;   // m/s: running, not flying past
	constexpr float SnowHides = 0.04f;  // m
}

bool UAVLooseStonesSubsystem::DoesSupportWorldType(const EWorldType::Type WorldType) const
{
	return WorldType == EWorldType::Game || WorldType == EWorldType::PIE;
}

TStatId UAVLooseStonesSubsystem::GetStatId() const
{
	RETURN_QUICK_DECLARE_CYCLE_STAT(UAVLooseStonesSubsystem, STATGROUP_Tickables);
}

int32 UAVLooseStonesSubsystem::NumStones() const
{
	int32 N = 0;
	for (const FCell& C : Cells)
	{
		N += C.Stones.Num();
	}
	return N;
}

bool UAVLooseStonesSubsystem::ResolveMeshes()
{
	if (bResolved)
	{
		return !Meshes.IsEmpty();
	}
	bResolved = true;
	// Bound scans first (this machine's packs, then the project's): real pebbles, else boulders drawn
	// small. Then the generated boulders.
	const UAVRenderSettings* Settings = GetDefault<UAVRenderSettings>();
	const TArray<FName> Pebbles = {TEXT("Loose Stones")};
	const TArray<FName> Boulders = {TEXT("Ejecta Boulder"), TEXT("Sea Boulder"), TEXT("Basalt Boulder")};
	for (const TSoftObjectPtr<UAVVegetationLibrary>& Soft : {Settings->FindLocalVegetationLibrary(), Settings->VegetationLibrary})
	{
		const UAVVegetationLibrary* Library = Soft.IsNull() || !FPackageName::DoesPackageExist(Soft.GetLongPackageName()) ? nullptr : Soft.LoadSynchronous();
		for (const TArray<FName>& Names : {Pebbles, Boulders})
		{
			for (int32 I = 0; Library && Meshes.IsEmpty() && I < Names.Num(); ++I)
			{
				for (const FAVVegetationBinding& B : Library->Bindings)
				{
					for (int32 K = 0; B.TypeName == Names[I] && K < B.Meshes.Num() && Meshes.Num() < 8; ++K)
					{
						if (UStaticMesh* Mesh = B.Meshes[K].LoadSynchronous(); Mesh && Mesh->HasValidNaniteData())
						{
							Meshes.AddUnique(Mesh);
						}
					}
				}
			}
		}
		if (!Meshes.IsEmpty())
		{
			break;
		}
	}
	for (int32 Form = 0; Meshes.Num() == Form && Form < 4; ++Form)
	{
		const FString Name = UAVPlantBaker::GetPlantAssetName(Boulders[0].ToString(), Form);
		const FString Package = TEXT("/Game/AVRender/Vegetation/Generated/") + Name;
		if (UStaticMesh* Mesh = FPackageName::DoesPackageExist(Package) ? LoadObject<UStaticMesh>(nullptr, *(Package + TEXT(".") + Name)) : nullptr)
		{
			Meshes.AddUnique(Mesh);
		}
		else
		{
			break;
		}
	}
	if (Meshes.IsEmpty())
	{
		UE_LOG(LogAetherVoxel, Log, TEXT("AVRender: no rock mesh is bound or generated, so there are no loose stones."));
		return false;
	}
	FActorSpawnParameters Params;
	Params.ObjectFlags |= RF_Transient;
	Owner = GetWorld()->SpawnActor<AActor>(AActor::StaticClass(), FTransform::Identity, Params);
	if (!Owner)
	{
		Meshes.Reset();
		return false;
	}
	USceneComponent* Root = NewObject<USceneComponent>(Owner, TEXT("Root"));
	Owner->SetRootComponent(Root);
	Root->RegisterComponent();
	for (UStaticMesh* Mesh : Meshes)
	{
		UInstancedStaticMeshComponent* C = NewObject<UInstancedStaticMeshComponent>(Owner);
		C->SetMobility(EComponentMobility::Movable);
		C->SetupAttachment(Root);
		C->SetStaticMesh(Mesh);
		C->SetCollisionEnabled(ECollisionEnabled::NoCollision);
		C->SetGenerateOverlapEvents(false);
		C->SetCanEverAffectNavigation(false);
		C->SetVisibleInRayTracing(false); // centimetres wide: nothing a reflection or a bounce would show
		C->RegisterComponent();
		Components.Add(C);
	}
	return true;
}

void UAVLooseStonesSubsystem::Clear()
{
	if (Cells.IsEmpty())
	{
		return;
	}
	Cells.Reset();
	for (UInstancedStaticMeshComponent* C : Components)
	{
		if (IsValid(C))
		{
			C->ClearInstances();
		}
	}
}

UAVLooseStonesSubsystem::EGround UAVLooseStonesSubsystem::FindGround(const FVector& Engine, const FVector& Up, const AActor* Ignore, FVector& OutPoint, FVector& OutNormal) const
{
	FCollisionQueryParams Params(SCENE_QUERY_STAT(AVLooseStones), true, Ignore);
	FHitResult Hit;
	if (!GetWorld()->LineTraceSingleByChannel(Hit, Engine + Up * 150.0, Engine - Up * 300.0, ECC_WorldStatic, Params))
	{
		return EGround::Missing;
	}
	// Decks, ruins' props and boulders carry no loose stones.
	const UPrimitiveComponent* C = Hit.GetComponent();
	if (!C || C->IsA<UStaticMeshComponent>() || Cast<APawn>(C->GetOwner()) || (Hit.ImpactNormal | Up) < 0.6)
	{
		return EGround::Other;
	}
	OutPoint = Hit.ImpactPoint;
	OutNormal = Hit.ImpactNormal;
	return EGround::Terrain;
}

void UAVLooseStonesSubsystem::Tick(float DeltaTime)
{
	using namespace AVLooseStonesPrivate;
	Super::Tick(DeltaTime);
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	const IAVPlanetSurface* Surface = Registry ? Registry->Get<IAVPlanetSurface>() : nullptr;
	const IAVSurfaceTrails* Trails = Registry ? Registry->Get<IAVSurfaceTrails>() : nullptr;
	const APlayerController* PC = GetWorld()->GetFirstPlayerController();
	const ACharacter* Walker = PC ? Cast<ACharacter>(PC->GetPawn()) : nullptr;
	const FVector Velocity = Walker ? Walker->GetVelocity() * 0.01 : FVector::ZeroVector; // m/s
	if (!CVarStones.GetValueOnGameThread() || !Frames || !Surface || !Trails || !Walker || !Surface->HasSolidSurface() || Velocity.Size() > MaxSpeed || !ResolveMeshes())
	{
		Clear();
		return;
	}
	if (Body != Surface->GetBodyId())
	{
		Clear();
		Body = Surface->GetBodyId();
		Radius = Surface->GetMeanRadius();
		bHasAnchor = false;
	}
	const AV::DVec3 Centre = Frames->EngineToFrameLocal(Walker->GetActorLocation());
	if (Centre.Length() < 1.0)
	{
		return;
	}
	const AV::DVec3 Up = Centre.Normalized();
	const FVector UpUU = AV::ToFVector(Up);
	const uint32 Seed = GetTypeHash(Body.ToString());

	// Cells the player has left, and those whose terrain may have arrived.
	const double Now = FPlatformTime::Seconds();
	for (int32 I = Cells.Num() - 1; I >= 0; --I)
	{
		const AV::DVec3 P = Stones::Direction(Cells[I].Id, 0.5, 0.5, Radius) * Centre.Length();
		if ((P - Centre).Length() > KeepRadius || (Cells[I].RetryAt > 0.0 && Now >= Cells[I].RetryAt))
		{
			bDirty |= !Cells[I].Stones.IsEmpty();
			Cells.RemoveAtSwap(I);
		}
	}

	// New cells, nearest first. Walking off the edge of a cube face only means fewer stones there for a step.
	const Stones::Cell Here = Stones::CellAt(Centre, Radius);
	const int32 Reach = FMath::CeilToInt32(MakeRadius * 1.8); // gnomonic cells shrink towards the corners
	int32 Budget = CellsPerTick;
	for (int32 Ring = 0; Ring <= Reach && Budget > 0; ++Ring)
	{
		for (int32 V = -Ring; V <= Ring && Budget > 0; ++V)
		{
			for (int32 U = -Ring; U <= Ring && Budget > 0; U += (FMath::Abs(V) == Ring || Ring == 0) ? 1 : 2 * Ring)
			{
				const Stones::Cell Id{Here.Face, Here.U + U, Here.V + V};
				const AV::DVec3 Middle = Stones::Direction(Id, 0.5, 0.5, Radius) * Centre.Length();
				if ((Middle - Centre).Length() > MakeRadius || Cells.ContainsByPredicate([&Id](const FCell& C) { return C.Id == Id; }))
				{
					continue;
				}
				--Budget;
				FCell New;
				New.Id = Id;
				FVector Point, Normal;
				const EGround Found = FindGround(Frames->FrameLocalToEngine(Middle), UpUU, Walker, Point, Normal);
				New.RetryAt = Found == EGround::Missing ? Now + 1.0 : 0.0;
				if (Found == EGround::Terrain)
				{
					const FAVGroundSoftness Ground = Trails->QueryGround(Point);
					const int32 Count = Ground.SnowDepthM > SnowHides ? 0 : Stones::Count(Id, Seed, Ground.Material);
					for (int32 K = 0; K < Count; ++K)
					{
						const AV::DVec3 At = Stones::Direction(Id, Stones::Chance(Id, Seed, K, 3), Stones::Chance(Id, Seed, K, 4), Radius) * Centre.Length();
						if (FindGround(Frames->FrameLocalToEngine(At), UpUU, Walker, Point, Normal) != EGround::Terrain)
						{
							continue;
						}
						FStone S;
						S.Size = float(Stones::Size(Id, Seed, K));
						S.Mesh = FMath::Min(int32(Stones::Chance(Id, Seed, K, 5) * Meshes.Num()), Meshes.Num() - 1);
						S.Body.Radius = 0.5 * S.Size;
						S.Body.P = Frames->EngineToFrameLocal(Point) + AV::ToDVec(Normal) * (0.6 * S.Body.Radius);
						S.Rotation = FQuat(Normal, Stones::Chance(Id, Seed, K, 6) * UE_DOUBLE_TWO_PI) * FQuat::FindBetweenNormals(FVector::UpVector, Normal);
						New.Stones.Add(S);
					}
				}
				bDirty |= !New.Stones.IsEmpty();
				Cells.Add(MoveTemp(New));
			}
		}
	}

	// Kicks and rolling stones.
	const bool bWalks = Walker->GetCharacterMovement() && Walker->GetCharacterMovement()->IsMovingOnGround();
	const AV::DVec3 Feet = Centre - Up * (Walker->GetSimpleCollisionHalfHeight() * 0.01);
	const AV::DVec3 Gravity = Up * -FMath::Max(0.2, FMath::Abs(Walker->GetCharacterMovement() ? double(Walker->GetCharacterMovement()->GetGravityZ()) * 0.01 : 9.81));
	for (FCell& C : Cells)
	{
		for (FStone& S : C.Stones)
		{
			if (bWalks)
			{
				Stones::Kick(S.Body, Feet, AV::ToDVec(Velocity), Up);
			}
			if (!S.Body.bMoving)
			{
				continue;
			}
			FVector Point, Normal;
			if (FindGround(Frames->FrameLocalToEngine(S.Body.P), UpUU, Walker, Point, Normal) != EGround::Terrain)
			{
				S.Body.bMoving = false; // against a wall or a boulder: it stays there
				continue;
			}
			Stones::Step(S.Body, Frames->EngineToFrameLocal(Point), AV::ToDVec(Normal), Gravity, DeltaTime);
			const FVector Spin = AV::ToFVector(S.Body.Spin);
			if (const double Rate = Spin.Size(); Rate > 0.01)
			{
				S.Rotation = (FQuat(Spin / Rate, FMath::Min(Rate, 40.0) * DeltaTime) * S.Rotation).GetNormalized();
			}
			bDirty = true;
		}
	}
	Draw(Centre);
}

void UAVLooseStonesSubsystem::Draw(const AV::DVec3& Centre)
{
	if (!bHasAnchor || (Anchor - Centre).Length() > 200.0)
	{
		Anchor = Centre;
		bHasAnchor = true;
		bDirty = true;
	}
	// The world origin moves with the player.
	const FVector Origin = UAVFrameSubsystem::Get(this)->FrameLocalToEngine(Anchor);
	for (UInstancedStaticMeshComponent* C : Components)
	{
		if (!C->GetComponentLocation().Equals(Origin, 0.05))
		{
			C->SetWorldLocation(Origin);
		}
	}
	if (!bDirty)
	{
		return;
	}
	bDirty = false;
	TArray<TArray<FTransform>> Placed;
	Placed.SetNum(Meshes.Num());
	for (const FCell& C : Cells)
	{
		for (const FStone& S : C.Stones)
		{
			const FBox Box = Meshes[S.Mesh]->GetBoundingBox();
			const double Scale = S.Size * 100.0 / FMath::Max(1.0, Box.GetSize().GetMax());
			// Packs put a rock's pivot at its foot or its middle: turn it about the middle.
			const FVector At = AV::ToFVector(S.Body.P - Anchor) * 100.0 - S.Rotation.RotateVector(Box.GetCenter() * Scale);
			Placed[S.Mesh].Emplace(S.Rotation, At, FVector(Scale));
		}
	}
	for (int32 I = 0; I < Components.Num(); ++I)
	{
		UInstancedStaticMeshComponent* C = Components[I];
		if (C->GetInstanceCount() == Placed[I].Num())
		{
			if (!Placed[I].IsEmpty())
			{
				C->BatchUpdateInstancesTransforms(0, Placed[I], false, true, true);
			}
			continue;
		}
		C->ClearInstances();
		C->AddInstances(Placed[I], false, false, false);
	}
}
