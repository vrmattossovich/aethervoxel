// Copyright AetherVoxel. All rights reserved.

#include "AVPlantBaker.h"
#include "AVCoreModule.h"
#include "Pure/AVPlantMesh.h"

#include "Engine/StaticMesh.h"
#include "Materials/MaterialInterface.h"

#if WITH_EDITOR
#include "AssetRegistry/AssetRegistryModule.h"
#include "HAL/IConsoleManager.h"
#include "MeshDescription.h"
#include "PhysicsEngine/BodySetup.h"
#include "StaticMeshAttributes.h"
#include "UObject/Package.h"
#include "UObject/UnrealType.h"
#endif

namespace Plants = AV::Render::Plants;

namespace
{
	int32 FindPlant(const FString& Species)
	{
		return Plants::FindSpecies(TCHAR_TO_ANSI(*Species));
	}

#if WITH_EDITOR
	TAutoConsoleVariable<bool> CVarBakeVoxelize(TEXT("AV.Plants.BakeVoxelize"), false,
		TEXT("Bake leafy plants over 4 m so that Nanite draws them as voxels once their leaves are smaller than a pixel.\n")
		TEXT("Set by av_setup_plants.py --voxelize; needs r.Nanite.Foliage."));
	const FName SolidSlot(TEXT("Solid"));
	const FName LeafSlot(TEXT("Leaf"));

	FVector3f ToCm(const Plants::Vec& P)
	{
		return FVector3f(P.X, P.Y, P.Z) * 100.0f;
	}

	/** Adds one part as a polygon group of its own. Returns false when the part is empty. */
	bool AddPart(const Plants::Part& In, FName Slot, float HeightM, FMeshDescription& Out)
	{
		if (In.I.empty())
		{
			return false;
		}
		FStaticMeshAttributes A(Out);
		const int32 NumV = int32(In.V.size()), NumT = int32(In.I.size() / 3);
		Out.ReserveNewVertices(NumV);
		Out.ReserveNewVertexInstances(NumV);
		Out.ReserveNewTriangles(NumT);
		Out.ReserveNewEdges(NumT * 3 / 2 + NumV);

		TVertexAttributesRef<FVector3f> Positions = A.GetVertexPositions();
		TVertexInstanceAttributesRef<FVector3f> Normals = A.GetVertexInstanceNormals();
		TVertexInstanceAttributesRef<FVector3f> Tangents = A.GetVertexInstanceTangents();
		TVertexInstanceAttributesRef<float> Signs = A.GetVertexInstanceBinormalSigns();
		TVertexInstanceAttributesRef<FVector4f> Colours = A.GetVertexInstanceColors();
		TVertexInstanceAttributesRef<FVector2f> UVs = A.GetVertexInstanceUVs();

		const FPolygonGroupID Group = Out.CreatePolygonGroup();
		A.GetPolygonGroupMaterialSlotNames()[Group] = Slot;

		// The mesh builder decodes MeshDescription colours to FColor through an sRGB curve; undo it, so
		// the byte the shader reads is the value meant here.
		const auto Encode = [](float Tint) { return FMath::Sqrt(FMath::Clamp(0.5f * Tint, 0.0f, 1.0f)); };
		const auto Byte = [](float V) { return uint8(FMath::RoundToInt32(255.0f * V)); };

		TArray<FVertexInstanceID> Corners;
		Corners.Reserve(NumV);
		for (const Plants::Vertex& V : In.V)
		{
			const FVertexID Id = Out.CreateVertex();
			Positions[Id] = ToCm(V.P);
			const FVertexInstanceID C = Out.CreateVertexInstance(Id);
			Corners.Add(C);
			const FVector3f N(V.N.X, V.N.Y, V.N.Z);
			const FVector3f Axis = FMath::Abs(N.X) < 0.9f ? FVector3f(1.0f, 0.0f, 0.0f) : FVector3f(0.0f, 0.0f, 1.0f);
			Normals[C] = N;
			Tangents[C] = (Axis - N * FVector3f::DotProduct(Axis, N)).GetSafeNormal();
			Signs[C] = 1.0f;
			const FColor Stored(Byte(Encode(V.C.R)), Byte(Encode(V.C.G)), Byte(Encode(V.C.B)), Byte(FMath::Clamp(V.Ao, 0.0f, 1.0f)));
			Colours[C] = FVector4f(FLinearColor(Stored));
			UVs.Set(C, 0, FVector2f(V.U, V.V));
			UVs.Set(C, 1, FVector2f(Plants::PackSway(V.Flex, HeightM), V.Surface));
			UVs.Set(C, 2, FVector2f(V.P.X, V.P.Y));
			UVs.Set(C, 3, FVector2f(V.P.Z, V.Wrap));
		}
		for (int32 T = 0; T < NumT; ++T)
		{
			// The pure meshes wind counter-clockwise seen from outside; Unreal's front face is the other way round.
			const size_t I = size_t(T) * 3;
			const uint32 I0 = In.I[I], I1 = In.I[I + 1], I2 = In.I[I + 2];
			if (I0 != I1 && I1 != I2 && I0 != I2)
			{
				Out.CreateTriangle(Group, {Corners[I0], Corners[I2], Corners[I1]});
			}
		}
		return true;
	}

	/** Sets Struct.Name by reflection: Nanite's settings are renamed and moved between engine versions. */
	void SetSetting(const FStructProperty* Struct, void* Data, const TCHAR* Name, double Value)
	{
		if (FProperty* P = Struct->Struct->FindPropertyByName(Name))
		{
			void* At = P->ContainerPtrToValuePtr<void>(Data);
			if (const FBoolProperty* B = CastField<FBoolProperty>(P))
			{
				B->SetPropertyValue(At, Value != 0.0);
				return;
			}
			if (const FNumericProperty* N = CastField<FNumericProperty>(P))
			{
				if (N->IsFloatingPoint())
				{
					N->SetFloatingPointPropertyValue(At, Value);
				}
				else
				{
					N->SetIntPropertyValue(At, int64(Value));
				}
				return;
			}
		}
		UE_LOG(LogAetherVoxel, Verbose, TEXT("AVRender: this engine's Nanite settings have no %s."), Name);
	}
	void SetSetting(const FStructProperty* Struct, void* Data, const TCHAR* Name, const TCHAR* EnumValue)
	{
		const FEnumProperty* E = CastField<FEnumProperty>(Struct->Struct->FindPropertyByName(Name));
		const int64 Value = E ? E->GetEnum()->GetValueByNameString(EnumValue) : INDEX_NONE;
		if (Value == INDEX_NONE)
		{
			UE_LOG(LogAetherVoxel, Verbose, TEXT("AVRender: this engine's Nanite settings have no %s = %s."), Name, EnumValue);
			return;
		}
		E->GetUnderlyingProperty()->SetIntPropertyValue(E->ContainerPtrToValuePtr<void>(Data), Value);
	}

	void SetNanite(UStaticMesh& Mesh, int32 Triangles, bool bLeafy, bool bVoxelize)
	{
		const FStructProperty* P = FindFProperty<FStructProperty>(UStaticMesh::StaticClass(), TEXT("NaniteSettings"));
		if (!P)
		{
			UE_LOG(LogAetherVoxel, Warning, TEXT("AVRender: UStaticMesh has no NaniteSettings here; %s is baked without Nanite."), *Mesh.GetName());
			return;
		}
		void* Data = P->ContainerPtrToValuePtr<void>(&Mesh);
		SetSetting(P, Data, TEXT("bEnabled"), 1.0);
		if (bLeafy)
		{
			// Leaves are loose pieces: plain simplification would drop them one by one and thin the
			// crown with distance; this grows the ones that stay.
			SetSetting(P, Data, TEXT("ShapePreservation"), TEXT("PreserveArea"));
			SetSetting(P, Data, TEXT("bPreserveArea"), 1.0); // the same setting before 5.7
			if (bVoxelize)
			{
				SetSetting(P, Data, TEXT("ShapePreservation"), TEXT("Voxelize"));
			}
		}
		// The fallback is what hardware ray tracing sees (Lumen, reflections): a few thousand triangles are plenty.
		SetSetting(P, Data, TEXT("FallbackTarget"), TEXT("PercentTriangles"));
		SetSetting(P, Data, TEXT("FallbackPercentTriangles"), double(FMath::Clamp(5000.0f / float(FMath::Max(Triangles, 1)), 0.005f, 1.0f)));
	}

	/** Stone and crystal: solids that no UV wraps, and no leaves. */
	bool IsStone(const Plants::Mesh& In)
	{
		return In.Leaf.I.empty() && !In.Solid.V.empty() && In.Solid.V[0].Wrap != 1.0f;
	}

	/** Trees and cacti: capsules up the clear stem. Stones and crystals: one convex hull. */
	void SetCollision(UStaticMesh& Mesh, const Plants::Mesh& In)
	{
		Mesh.CreateBodySetup();
		UBodySetup* Body = Mesh.GetBodySetup();
		if (!Body)
		{
			return;
		}
		Body->Modify();
		Body->RemoveSimpleCollision();
		Body->CollisionTraceFlag = CTF_UseSimpleAsComplex;
		if (IsStone(In))
		{
			FKConvexElem Hull;
			for (const Plants::Vec& P : Plants::HullPoints(In.Solid))
			{
				Hull.VertexData.Add(FVector(ToCm(P)));
			}
			Hull.UpdateElemBox();
			Body->AggGeom.ConvexElems.Add(Hull);
		}
		else
		{
			const std::vector<Plants::Ring>& Line = In.Trunk;
			for (size_t K = 0; K + 1 < Line.size(); ++K)
			{
				const FVector A(ToCm(Line[K].P)), B(ToCm(Line[K + 1].P));
				FKSphylElem Capsule;
				Capsule.Center = 0.5 * (A + B);
				Capsule.Rotation = FRotationMatrix::MakeFromZ(B - A).Rotator();
				Capsule.Radius = 50.0f * (Line[K].R + Line[K + 1].R);
				Capsule.Length = float((B - A).Size());
				Body->AggGeom.SphylElems.Add(Capsule);
			}
		}
		Body->InvalidatePhysicsData();
		Body->CreatePhysicsMeshes();
	}
#endif
}

int32 UAVPlantBaker::GetPlantVersion()
{
	return Plants::Version;
}

TArray<float> UAVPlantBaker::GetSurfaceTileMetres()
{
	TArray<float> Out;
	for (int32 Id = 0; Id < AV::Render::Ground::NumSurfaces; ++Id)
	{
		Out.Add(AV::Render::Ground::TileMetres(Id));
	}
	return Out;
}

TArray<FString> UAVPlantBaker::GetPlantNames()
{
	TArray<FString> Out;
	for (const Plants::Species& S : Plants::Library())
	{
		Out.Add(ANSI_TO_TCHAR(S.Name));
	}
	return Out;
}

int32 UAVPlantBaker::GetPlantForms(const FString& Species)
{
	const int32 Index = FindPlant(Species);
	return Index < 0 ? 0 : Plants::Library()[size_t(Index)].Forms;
}

FString UAVPlantBaker::GetPlantAssetName(const FString& Species, int32 Form)
{
	FString Name;
	for (const TCHAR C : Species)
	{
		if (FChar::IsAlnum(C))
		{
			Name.AppendChar(C);
		}
	}
	return FString::Printf(TEXT("SM_AVPlant_%s_%02d"), *Name, Form);
}

UStaticMesh* UAVPlantBaker::BakePlant(const FString& Folder, const FString& Species, int32 Form, UMaterialInterface* Wood, UMaterialInterface* Leaf, UMaterialInterface* Stone)
{
#if WITH_EDITOR
	const int32 Index = FindPlant(Species);
	if (Index < 0 || Form < 0 || Form >= Plants::Library()[size_t(Index)].Forms)
	{
		UE_LOG(LogAetherVoxel, Error, TEXT("AVRender: no generated plant '%s' form %d."), *Species, Form);
		return nullptr;
	}
	const double Start = FPlatformTime::Seconds();
	const Plants::Mesh Grown = Plants::Grow(Index, Form);
	float HeightM = 0.05f;
	for (const Plants::Part* P : {&Grown.Solid, &Grown.Leaf})
	{
		for (const Plants::Vertex& V : P->V)
		{
			HeightM = FMath::Max(HeightM, V.P.Z);
		}
	}

	const FString Name = GetPlantAssetName(Species, Form);
	UPackage* Package = CreatePackage(*(Folder / Name));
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

	FMeshDescription* Description = Mesh->CreateMeshDescription(0);
	if (!Description)
	{
		return nullptr;
	}
	FStaticMeshAttributes Attributes(*Description);
	Attributes.Register();
	Attributes.GetVertexInstanceUVs().SetNumChannels(4);
	TArray<FStaticMaterial> Materials;
	if (AddPart(Grown.Solid, SolidSlot, HeightM, *Description))
	{
		Materials.Add(FStaticMaterial(IsStone(Grown) ? Stone : Wood, SolidSlot, SolidSlot));
	}
	const bool bLeafy = AddPart(Grown.Leaf, LeafSlot, HeightM, *Description);
	if (bLeafy)
	{
		Materials.Add(FStaticMaterial(Leaf, LeafSlot, LeafSlot));
	}
	Mesh->SetStaticMaterials(Materials);
	Mesh->CommitMeshDescription(0);

	FMeshBuildSettings& Build = Mesh->GetSourceModel(0).BuildSettings;
	Build.bRecomputeNormals = false; // crowns are shaded as volumes, not leaf by leaf
	Build.bRecomputeTangents = false;
	Build.bGenerateLightmapUVs = false;
	Build.bUseFullPrecisionUVs = true; // bark runs metres up a trunk
	Build.bRemoveDegenerates = true;
	if (bLeafy)
	{
		Build.DistanceFieldResolutionScale = 0.0f; // loose leaves make no useful distance field, and it is slow to build
	}
	const int32 Triangles = int32(Grown.Triangles());
	SetNanite(*Mesh, Triangles, bLeafy, HeightM > 4.0f && CVarBakeVoxelize.GetValueOnGameThread());
	SetCollision(*Mesh, Grown);
	Mesh->Build(true); // not PostEditChange as well: that builds a second time
	Package->MarkPackageDirty();
	if (bNew)
	{
		FAssetRegistryModule::AssetCreated(Mesh);
	}
	UE_LOG(LogAetherVoxel, Log, TEXT("AVRender: baked %s: %d triangles, %.1f m high, Nanite %s, in %.1f s."),
		*Name, Triangles, HeightM, Mesh->HasValidNaniteData() ? TEXT("yes") : TEXT("NO"), FPlatformTime::Seconds() - Start);
	return Mesh;
#else
	UE_LOG(LogAetherVoxel, Warning, TEXT("AVRender: plants can only be baked in the editor."));
	return nullptr;
#endif
}
