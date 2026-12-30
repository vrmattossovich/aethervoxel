// Copyright AetherVoxel. All rights reserved.

#include "AVNaniteTwins.h"
#include "AVFlightModule.h"

#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "GameFramework/Actor.h"
#include "HAL/IConsoleManager.h"
#include "Materials/MaterialInterface.h"
#include "Misc/Crc.h"
#include "Misc/PackageName.h"
#include "ProceduralMeshComponent.h"

#if WITH_EDITOR
#include "AssetRegistry/AssetRegistryModule.h"
#include "MeshDescription.h"
#include "StaticMeshAttributes.h"
#include "UObject/Package.h"
#include "UObject/UnrealType.h"
#endif

static TAutoConsoleVariable<bool> CVarNaniteVehicles(TEXT("AV.Flight.Nanite"), true,
	TEXT("Draw vehicle parts that av_setup_nanite_vehicles.py has baked with Nanite. Read when a vehicle appears."));

namespace AVNaniteTwinsPrivate
{
	const TCHAR* const Folder = TEXT("/Game/AVFlight/Vehicles/Nanite");
	constexpr int32 SectionsPerTick = 4; // checksum and load: spread over the first frames

	/** Checksum of everything a baked mesh holds. */
	uint32 Checksum(const FProcMeshSection& S)
	{
		TArray<float> Data;
		Data.Reserve(S.ProcVertexBuffer.Num() * 16);
		for (const FProcMeshVertex& V : S.ProcVertexBuffer)
		{
			Data.Append({float(V.Position.X), float(V.Position.Y), float(V.Position.Z), float(V.Normal.X), float(V.Normal.Y), float(V.Normal.Z),
				float(V.Tangent.TangentX.X), float(V.Tangent.TangentX.Y), float(V.Tangent.TangentX.Z), V.Tangent.bFlipTangentY ? -1.0f : 1.0f,
				float(V.Color.DWColor() & 0xffffu), float(V.Color.DWColor() >> 16), float(V.UV0.X), float(V.UV0.Y), float(V.UV1.X), float(V.UV1.Y)});
		}
		const uint32 Crc = FCrc::MemCrc32(Data.GetData(), Data.Num() * sizeof(float));
		return FCrc::MemCrc32(S.ProcIndexBuffer.GetData(), S.ProcIndexBuffer.Num() * sizeof(uint32), Crc);
	}

	/** The triangle count in the name makes an accidental match all but impossible. */
	FString AssetName(const FProcMeshSection& S)
	{
		return FString::Printf(TEXT("SM_AVPart_%08X_%d"), Checksum(S), S.ProcIndexBuffer.Num() / 3);
	}

	bool AllowsNanite(const UMaterialInterface& Material)
	{
		const EBlendMode Blend = Material.GetBlendMode();
		return (Blend == BLEND_Opaque || Blend == BLEND_Masked) && Material.CheckMaterialUsage_Concurrent(MATUSAGE_Nanite);
	}

	bool IsFilled(const FProcMeshSection* S)
	{
		return S && S->ProcVertexBuffer.Num() > 0 && S->ProcIndexBuffer.Num() >= 3;
	}
}

UAVNaniteTwins::UAVNaniteTwins()
{
	PrimaryComponentTick.bCanEverTick = true;
	PrimaryComponentTick.TickGroup = TG_PostUpdateWork; // after the vehicle has posed and shown its parts
}

bool UAVNaniteTwins::IsSettled() const
{
	return bReported || !CVarNaniteVehicles.GetValueOnGameThread();
}

void UAVNaniteTwins::FindBaked(TArray<FSoftObjectPath>& Out)
{
	if (!CVarNaniteVehicles.GetValueOnGameThread())
	{
		return;
	}
	// Loose files only. In a packed game the list stays empty, and parts load when a vehicle asks for them.
	TArray<FString> Files;
	FPackageName::FindPackagesInDirectory(Files, FPackageName::LongPackageNameToFilename(AVNaniteTwinsPrivate::Folder));
	for (const FString& File : Files)
	{
		FString Package;
		if (FPackageName::TryConvertFilenameToLongPackageName(File, Package))
		{
			Out.Add(FSoftObjectPath(Package + TEXT(".") + FPackageName::GetShortName(Package)));
		}
	}
}

bool UAVNaniteTwins::Replace(UProceduralMeshComponent& Source, int32 Section)
{
	using namespace AVNaniteTwinsPrivate;
	UMaterialInterface* Material = Source.GetMaterial(Section);
	if (!Material || !AllowsNanite(*Material))
	{
		return false;
	}
	const FString Name = AssetName(*Source.GetProcMeshSection(Section));
	const FString Package = FString(Folder) / Name;
	UStaticMesh* Baked = FPackageName::DoesPackageExist(Package) ? LoadObject<UStaticMesh>(nullptr, *(Package + TEXT(".") + Name)) : nullptr;
	if (!Baked || !Baked->HasValidNaniteData())
	{
		return false;
	}
	UStaticMeshComponent* C = NewObject<UStaticMeshComponent>(GetOwner());
	C->SetMobility(EComponentMobility::Movable);
	C->SetupAttachment(&Source);
	C->SetStaticMesh(Baked);
	C->SetMaterial(0, Material);
	C->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	C->SetGenerateOverlapEvents(false);
	C->SetCanEverAffectNavigation(false);
	C->bVisibleInRayTracing = Source.bVisibleInRayTracing;
	C->SetCastShadow(Source.CastShadow);
	const bool bSectionVisible = Source.IsMeshSectionVisible(Section);
	C->SetVisibility(Source.IsVisible() && bSectionVisible);
	C->RegisterComponent();

	// The section keeps its index and its visibility flag, which the vehicle goes on switching.
	Source.ClearMeshSection(Section);
	Source.SetMeshSectionVisible(Section, bSectionVisible);

	FAVNaniteTwin& T = Twins.AddDefaulted_GetRef();
	T.Source = &Source;
	T.Mesh = C;
	T.Section = Section;
	return true;
}

void UAVNaniteTwins::TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction)
{
	using namespace AVNaniteTwinsPrivate;
	Super::TickComponent(DeltaTime, TickType, ThisTickFunction);
	const UWorld* World = GetWorld();
	if (!World || !World->IsGameWorld())
	{
		return;
	}

	for (int32 I = Twins.Num() - 1; I >= 0; --I)
	{
		const FAVNaniteTwin& T = Twins[I];
		const bool bSource = IsValid(T.Source) && T.Section < T.Source->GetNumSections();
		// A section that is filled again was rebuilt with another shape.
		if (!bSource || !IsValid(T.Mesh) || IsFilled(T.Source->GetProcMeshSection(T.Section)))
		{
			if (IsValid(T.Mesh))
			{
				T.Mesh->DestroyComponent();
			}
			Twins.RemoveAtSwap(I);
			continue;
		}
		const bool bVisible = T.Source->IsVisible() && T.Source->IsMeshSectionVisible(T.Section);
		if (T.Mesh->GetVisibleFlag() != bVisible)
		{
			T.Mesh->SetVisibility(bVisible);
		}
		if (T.Mesh->bHiddenInGame != T.Source->bHiddenInGame)
		{
			T.Mesh->SetHiddenInGame(T.Source->bHiddenInGame);
		}
		if (T.Mesh->CastShadow != T.Source->CastShadow)
		{
			T.Mesh->SetCastShadow(T.Source->CastShadow);
		}
		if (UMaterialInterface* M = T.Source->GetMaterial(T.Section); M && M != T.Mesh->GetMaterial(0))
		{
			T.Mesh->SetMaterial(0, M);
		}
	}

	if (!CVarNaniteVehicles.GetValueOnGameThread())
	{
		return;
	}
	int32 Budget = SectionsPerTick;
	TInlineComponentArray<UProceduralMeshComponent*> Sources(GetOwner());
	for (UProceduralMeshComponent* Source : Sources)
	{
		for (int32 I = 0; I < Source->GetNumSections(); ++I)
		{
			const FProcMeshSection* S = Source->GetProcMeshSection(I);
			if (!IsFilled(S) || !Source->GetMaterial(I))
			{
				continue; // empty, already replaced, or its material is still to come
			}
			const TPair<TWeakObjectPtr<UProceduralMeshComponent>, int32> Key(Source, I);
			const int32 Vertices = S->ProcVertexBuffer.Num();
			if (const int32* Known = Plain.Find(Key); Known && *Known == Vertices)
			{
				continue;
			}
			if (Budget-- <= 0)
			{
				return;
			}
			if (!Replace(*Source, I))
			{
				Plain.Add(Key, Vertices);
			}
		}
	}
	if (!bReported)
	{
		bReported = true;
		UE_LOG(LogAVFlight, Log, TEXT("%s: %d parts drawn with Nanite, %d without (translucent, or not baked: Tools/Editor/av_setup_nanite_vehicles.py)."),
			*GetNameSafe(GetOwner()), Twins.Num(), Plain.Num());
	}
}

#if WITH_EDITOR
namespace AVNaniteTwinsPrivate
{
	/** Sets a whole-number or flag setting by name: Nanite's settings move between engine versions. */
	void SetNaniteSetting(UStaticMesh& Mesh, const TCHAR* Name, int64 Value)
	{
		const FStructProperty* Struct = FindFProperty<FStructProperty>(UStaticMesh::StaticClass(), TEXT("NaniteSettings"));
		FProperty* P = Struct ? Struct->Struct->FindPropertyByName(Name) : nullptr;
		void* At = P ? P->ContainerPtrToValuePtr<void>(Struct->ContainerPtrToValuePtr<void>(&Mesh)) : nullptr;
		if (const FBoolProperty* B = CastField<FBoolProperty>(P))
		{
			B->SetPropertyValue(At, Value != 0);
		}
		else if (const FNumericProperty* N = CastField<FNumericProperty>(P); N && N->IsInteger())
		{
			N->SetIntPropertyValue(At, Value);
		}
		else
		{
			UE_LOG(LogAVFlight, Warning, TEXT("AVFlight: this engine's Nanite settings have no %s."), Name);
		}
	}

	UStaticMesh* Bake(const FProcMeshSection& S)
	{
		const FString Name = AssetName(S);
		UPackage* Package = CreatePackage(*(FString(Folder) / Name));
		if (!Package)
		{
			return nullptr;
		}
		UStaticMesh* Mesh = NewObject<UStaticMesh>(Package, *Name, RF_Public | RF_Standalone);
		Mesh->SetNumSourceModels(1);
		FMeshDescription* D = Mesh->CreateMeshDescription(0);
		if (!D)
		{
			return nullptr;
		}
		FStaticMeshAttributes A(*D);
		A.Register();
		A.GetVertexInstanceUVs().SetNumChannels(2);
		const int32 NumV = S.ProcVertexBuffer.Num();
		const int32 NumT = S.ProcIndexBuffer.Num() / 3;
		D->ReserveNewVertices(NumV);
		D->ReserveNewVertexInstances(NumV);
		D->ReserveNewTriangles(NumT);
		D->ReserveNewEdges(NumT * 3 / 2 + NumV);
		TVertexAttributesRef<FVector3f> Positions = A.GetVertexPositions();
		TVertexInstanceAttributesRef<FVector3f> Normals = A.GetVertexInstanceNormals();
		TVertexInstanceAttributesRef<FVector3f> Tangents = A.GetVertexInstanceTangents();
		TVertexInstanceAttributesRef<float> Signs = A.GetVertexInstanceBinormalSigns();
		TVertexInstanceAttributesRef<FVector4f> Colours = A.GetVertexInstanceColors();
		TVertexInstanceAttributesRef<FVector2f> UVs = A.GetVertexInstanceUVs();
		const FName Slot(TEXT("Part"));
		const FPolygonGroupID Group = D->CreatePolygonGroup();
		A.GetPolygonGroupMaterialSlotNames()[Group] = Slot;
		TArray<FVertexInstanceID> Corners;
		Corners.Reserve(NumV);
		for (const FProcMeshVertex& V : S.ProcVertexBuffer)
		{
			const FVertexID Id = D->CreateVertex();
			Positions[Id] = FVector3f(V.Position);
			const FVertexInstanceID C = D->CreateVertexInstance(Id);
			Corners.Add(C);
			Normals[C] = FVector3f(V.Normal);
			Tangents[C] = FVector3f(V.Tangent.TangentX);
			Signs[C] = V.Tangent.bFlipTangentY ? -1.0f : 1.0f;
			Colours[C] = FVector4f(FLinearColor(V.Color)); // the builder encodes it back to the same bytes
			UVs.Set(C, 0, FVector2f(V.UV0));
			UVs.Set(C, 1, FVector2f(V.UV1));
		}
		for (int32 T = 0; T < NumT; ++T)
		{
			const uint32 I0 = S.ProcIndexBuffer[3 * T], I1 = S.ProcIndexBuffer[3 * T + 1], I2 = S.ProcIndexBuffer[3 * T + 2];
			if (I0 != I1 && I1 != I2 && I0 != I2)
			{
				D->CreateTriangle(Group, {Corners[I0], Corners[I1], Corners[I2]});
			}
		}
		Mesh->SetStaticMaterials({FStaticMaterial(nullptr, Slot, Slot)}); // the vehicle brings its material
		Mesh->CommitMeshDescription(0);

		FMeshBuildSettings& Build = Mesh->GetSourceModel(0).BuildSettings;
		Build.bRecomputeNormals = false;
		Build.bRecomputeTangents = false;
		Build.bGenerateLightmapUVs = false;
		Build.bUseFullPrecisionUVs = true; // the patterns are laid out in metres along the hull
		Build.bUseHighPrecisionTangentBasis = true;
		Build.bRemoveDegenerates = true;
		Build.DistanceFieldResolutionScale = 0.0f;
		SetNaniteSetting(*Mesh, TEXT("bEnabled"), 1);
		SetNaniteSetting(*Mesh, TEXT("bExplicitTangents"), 1); // rivets and seams are lit in tangent space
		SetNaniteSetting(*Mesh, TEXT("PositionPrecision"), 5); // 1/32 cm: seams are millimetres deep on a 50 m rocket
		SetNaniteSetting(*Mesh, TEXT("NormalPrecision"), 12);  // polished metal shows every step
		Mesh->Build(true);
		Package->MarkPackageDirty();
		FAssetRegistryModule::AssetCreated(Mesh);
		UE_LOG(LogAVFlight, Log, TEXT("AVFlight: baked %s, Nanite %s."), *Name, Mesh->HasValidNaniteData() ? TEXT("yes") : TEXT("NO"));
		return Mesh;
	}
}
#endif

TArray<UStaticMesh*> UAVNaniteTwinBaker::BakeActor(AActor* Actor)
{
	TArray<UStaticMesh*> New;
#if WITH_EDITOR
	using namespace AVNaniteTwinsPrivate;
	if (!Actor)
	{
		return New;
	}
	TInlineComponentArray<UProceduralMeshComponent*> Sources(Actor);
	for (UProceduralMeshComponent* Source : Sources)
	{
		for (int32 I = 0; I < Source->GetNumSections(); ++I)
		{
			const FProcMeshSection* S = Source->GetProcMeshSection(I);
			if (!IsFilled(S))
			{
				continue;
			}
			const FString Name = AssetName(*S);
			const FString Package = FString(Folder) / Name;
			// Engines and legs repeat: the second one finds the first one's mesh.
			if (FPackageName::DoesPackageExist(Package) || FindObject<UStaticMesh>(nullptr, *(Package + TEXT(".") + Name)))
			{
				continue;
			}
			if (UStaticMesh* Mesh = Bake(*S))
			{
				New.Add(Mesh);
			}
		}
	}
#else
	UE_LOG(LogAVFlight, Warning, TEXT("AVFlight: vehicle parts can only be baked in the editor."));
#endif
	return New;
}
