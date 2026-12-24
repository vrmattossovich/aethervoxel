// Copyright AetherVoxel. All rights reserved.

#include "Render/AVCockpitPartLibrary.h"
#include "AVCoreModule.h"
#include "Pure/AVCockpitParts.h"

#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Materials/MaterialInterface.h"
#include "Misc/PackageName.h"

#if WITH_EDITOR
#include "AssetRegistry/AssetRegistryModule.h"
#include "MeshDescription.h"
#include "PhysicsEngine/BodySetup.h"
#include "StaticMeshAttributes.h"
#include "UObject/Package.h"
#include "UObject/UnrealType.h"
#endif

namespace AVCockpitPartLibraryPrivate
{
	const TCHAR* const Folder = TEXT("/Game/AVCore/Cockpit");

	FString AssetName(const AV::CockpitParts::PartSpec& S)
	{
		return FString(TEXT("SM_AVCockpit_")) + ANSI_TO_TCHAR(S.Name);
	}

	/** An asset of the folder, or null when av_setup_cockpit.py has not run on this machine. */
	template <typename T>
	T* LoadBaked(const FString& Name)
	{
		const FString Package = FString(Folder) / Name;
		return FPackageName::DoesPackageExist(Package) ? LoadObject<T>(nullptr, *(Package + TEXT(".") + Name)) : nullptr;
	}

#if WITH_EDITOR
	UStaticMesh* Bake(const AV::CockpitParts::PartSpec& Spec)
	{
		const AV::CockpitParts::Mesh In = AV::CockpitParts::Build(Spec);
		const FString Name = AssetName(Spec);
		UPackage* Package = CreatePackage(*(FString(Folder) / Name));
		if (!Package)
		{
			return nullptr;
		}
		Package->FullyLoad();
		UStaticMesh* Mesh = FindObject<UStaticMesh>(Package, *Name);
		const bool bNew = Mesh == nullptr;
		if (bNew)
		{
			Mesh = NewObject<UStaticMesh>(Package, *Name, RF_Public | RF_Standalone);
		}
		Mesh->Modify();
		Mesh->SetNumSourceModels(1);
		FMeshDescription* D = Mesh->CreateMeshDescription(0);
		if (!D)
		{
			return nullptr;
		}
		FStaticMeshAttributes A(*D);
		A.Register();
		TVertexAttributesRef<FVector3f> Positions = A.GetVertexPositions();
		TVertexInstanceAttributesRef<FVector3f> Normals = A.GetVertexInstanceNormals();
		TVertexInstanceAttributesRef<FVector3f> Tangents = A.GetVertexInstanceTangents();
		TVertexInstanceAttributesRef<float> Signs = A.GetVertexInstanceBinormalSigns();
		TVertexInstanceAttributesRef<FVector4f> Colours = A.GetVertexInstanceColors();
		const FName Slot(TEXT("Part"));
		const FPolygonGroupID Group = D->CreatePolygonGroup();
		A.GetPolygonGroupMaterialSlotNames()[Group] = Slot;
		TArray<FVertexInstanceID> Corners;
		Corners.Reserve(int32(In.V.size()));
		for (const AV::CockpitParts::Vertex& V : In.V)
		{
			const FVertexID Id = D->CreateVertex();
			Positions[Id] = FVector3f(FVector(V.P.X, V.P.Y, V.P.Z));
			const FVertexInstanceID C = D->CreateVertexInstance(Id);
			Corners.Add(C);
			const FVector3f N(FVector(V.N.X, V.N.Y, V.N.Z));
			const FVector3f Axis = FMath::Abs(N.X) < 0.9f ? FVector3f(1.0f, 0.0f, 0.0f) : FVector3f(0.0f, 0.0f, 1.0f);
			Normals[C] = N;
			Tangents[C] = (Axis - N * FVector3f::DotProduct(Axis, N)).GetSafeNormal();
			Signs[C] = 1.0f;
			// Red = painted pointer, green = worn edge. The builder encodes it back to the same bytes.
			Colours[C] = FVector4f(FLinearColor(FColor(uint8(FMath::RoundToInt32(V.Mark * 255.0)), uint8(FMath::RoundToInt32(V.Edge * 255.0)), 0, 255)));
		}
		for (size_t I = 0; I + 2 < In.I.size(); I += 3)
		{
			// The pure mesh winds counter-clockwise seen from outside; Unreal's front face is the other way round.
			D->CreateTriangle(Group, {Corners[In.I[I]], Corners[In.I[I + 2]], Corners[In.I[I + 1]]});
		}
		Mesh->SetStaticMaterials({FStaticMaterial(LoadBaked<UMaterialInterface>(TEXT("M_AVCockpitPart")), Slot, Slot)});
		Mesh->CommitMeshDescription(0);

		FMeshBuildSettings& Build = Mesh->GetSourceModel(0).BuildSettings;
		Build.bRecomputeNormals = false; // stored for the part's scale (AVCockpitParts.h)
		Build.bRecomputeTangents = false;
		Build.bGenerateLightmapUVs = false;
		Build.bUseHighPrecisionTangentBasis = true;
		Build.bRemoveDegenerates = true;
		Build.DistanceFieldResolutionScale = 0.0f;
		// By name: Nanite's settings move between engine versions.
		const FStructProperty* Struct = FindFProperty<FStructProperty>(UStaticMesh::StaticClass(), TEXT("NaniteSettings"));
		const FBoolProperty* Enabled = Struct ? CastField<FBoolProperty>(Struct->Struct->FindPropertyByName(TEXT("bEnabled"))) : nullptr;
		if (Enabled)
		{
			Enabled->SetPropertyValue(Enabled->ContainerPtrToValuePtr<void>(Struct->ContainerPtrToValuePtr<void>(Mesh)), true);
		}

		// Keys are aimed at: the same block the plain cube has.
		Mesh->CreateBodySetup();
		if (UBodySetup* Body = Mesh->GetBodySetup())
		{
			Body->RemoveSimpleCollision();
			Body->CollisionTraceFlag = CTF_UseSimpleAsComplex;
			Body->AggGeom.BoxElems.Add(FKBoxElem(100.0f));
			Body->InvalidatePhysicsData();
			Body->CreatePhysicsMeshes();
		}
		Mesh->Build(true);
		Package->MarkPackageDirty();
		if (bNew)
		{
			FAssetRegistryModule::AssetCreated(Mesh);
		}
		UE_LOG(LogAetherVoxel, Log, TEXT("AVCore: baked %s: %d triangles, Nanite %s."), *Name, int32(In.I.size() / 3), Mesh->HasValidNaniteData() ? TEXT("yes") : TEXT("NO"));
		return Mesh;
	}
#endif
}

UMaterialInstanceDynamic* UAVCockpitPartLibrary::Dress(UStaticMeshComponent& Component, const FVector& SizeCm, bool bKnob, const FLinearColor& Colour)
{
	using namespace AVCockpitPartLibraryPrivate;
	const int32 Part = AV::CockpitParts::Match({SizeCm.X, SizeCm.Y, SizeCm.Z}, bKnob);
	UStaticMesh* Mesh = Part >= 0 ? LoadBaked<UStaticMesh>(AssetName(AV::CockpitParts::Library()[size_t(Part)])) : nullptr;
	UMaterialInterface* Material = Mesh ? LoadBaked<UMaterialInterface>(TEXT("M_AVCockpitPart")) : nullptr;
	if (Mesh && Material)
	{
		Component.SetStaticMesh(Mesh);
	}
	else
	{
		Material = LoadObject<UMaterialInterface>(nullptr, TEXT("/Engine/BasicShapes/BasicShapeMaterial.BasicShapeMaterial"));
	}
	UMaterialInstanceDynamic* MID = Material ? Component.CreateDynamicMaterialInstance(0, Material) : nullptr;
	if (MID)
	{
		MID->SetVectorParameterValue(TEXT("Color"), Colour);
	}
	return MID;
}

TArray<UStaticMesh*> UAVCockpitPartLibrary::BakeAll()
{
	TArray<UStaticMesh*> Out;
#if WITH_EDITOR
	for (const AV::CockpitParts::PartSpec& S : AV::CockpitParts::Library())
	{
		if (UStaticMesh* Mesh = AVCockpitPartLibraryPrivate::Bake(S))
		{
			Out.Add(Mesh);
		}
	}
#else
	UE_LOG(LogAetherVoxel, Warning, TEXT("AVCore: cockpit parts can only be baked in the editor."));
#endif
	return Out;
}
