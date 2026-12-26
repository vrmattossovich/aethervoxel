// Copyright AetherVoxel. All rights reserved.

#include "AVLifeMeshBuilder.h"
#include "AVLifeModule.h"

#include "Engine/StaticMesh.h"
#include "Materials/MaterialInterface.h"
#include "MeshDescription.h"
#include "StaticMeshAttributes.h"
#include "StaticMeshResources.h"

namespace AV::Life
{
	namespace
	{
		const FName SlotName(TEXT("Sea"));

		void FillDescription(const Mesh& In, FMeshDescription& Out)
		{
			FStaticMeshAttributes A(Out);
			A.Register();
			const int32 NumV = int32(In.Vertices.size()), NumT = int32(In.Indices.size() / 3);
			Out.ReserveNewVertices(NumV);
			Out.ReserveNewVertexInstances(NumV);
			Out.ReserveNewTriangles(NumT);
			Out.ReserveNewEdges(NumT * 3 / 2 + NumV);
			Out.ReserveNewPolygonGroups(1);

			TVertexAttributesRef<FVector3f> Positions = A.GetVertexPositions();
			TVertexInstanceAttributesRef<FVector3f> Normals = A.GetVertexInstanceNormals();
			TVertexInstanceAttributesRef<FVector3f> Tangents = A.GetVertexInstanceTangents();
			TVertexInstanceAttributesRef<float> Signs = A.GetVertexInstanceBinormalSigns();
			TVertexInstanceAttributesRef<FVector2f> UVs = A.GetVertexInstanceUVs();
			UVs.SetNumChannels(5);

			const FPolygonGroupID Group = Out.CreatePolygonGroup();
			A.GetPolygonGroupMaterialSlotNames()[Group] = SlotName;

			TArray<FVertexInstanceID> Corners;
			Corners.Reserve(NumV);
			for (const Vertex& V : In.Vertices)
			{
				const FVertexID Id = Out.CreateVertex();
				Positions[Id] = FVector3f(V.P.X, V.P.Y, V.P.Z) * 100.0f; // m to cm
				const FVertexInstanceID C = Out.CreateVertexInstance(Id);
				Corners.Add(C);
				const FVector3f N(V.N.X, V.N.Y, V.N.Z);
				const FVector3f Axis = FMath::Abs(N.X) < 0.9f ? FVector3f(1.0f, 0.0f, 0.0f) : FVector3f(0.0f, 0.0f, 1.0f);
				Normals[C] = N;
				Tangents[C] = (Axis - N * FVector3f::DotProduct(Axis, N)).GetSafeNormal();
				Signs[C] = 1.0f;
				UVs.Set(C, 0, FVector2f(V.U, V.V));
				UVs.Set(C, 1, FVector2f(V.P.X, V.P.Y));
				UVs.Set(C, 2, FVector2f(V.P.Z, V.Flex));
				UVs.Set(C, 3, FVector2f(V.Colour.X, V.Colour.Y));
				UVs.Set(C, 4, FVector2f(V.Colour.Z, V.Alpha));
			}
			for (int32 T = 0; T < NumT; ++T)
			{
				// The pure meshes wind counter-clockwise (right-handed normal outward); Unreal's front
				// face is the other way round.
				const size_t I = size_t(T) * 3;
				const uint32 I0 = In.Indices[I], I1 = In.Indices[I + 1], I2 = In.Indices[I + 2];
				if (I0 != I1 && I1 != I2 && I0 != I2)
				{
					Out.CreateTriangle(Group, {Corners[I0], Corners[I2], Corners[I1]});
				}
			}
		}
	}

	UStaticMesh* BuildStaticMesh(UObject* Outer, const FString& Name, const std::vector<Mesh>& Lods, const TArray<float>& SwitchM, UMaterialInterface* Material, float SwayM)
	{
		check(IsInGameThread());
		if (Lods.empty())
		{
			return nullptr;
		}
		UStaticMesh* Out = NewObject<UStaticMesh>(Outer, MakeUniqueObjectName(Outer, UStaticMesh::StaticClass(), FName(*Name)), RF_Transient);
		FStaticMaterial& Slot = Out->GetStaticMaterials().Add_GetRef(FStaticMaterial(Material, SlotName));
#if WITH_EDITORONLY_DATA
		Slot.ImportedMaterialSlotName = SlotName; // the game target has neither this member nor the constructor for it
#else
		(void)Slot;
#endif
		Out->bSupportRayTracing = false; // moving vertices would need a BLAS update per animal
		if (SwayM > 0.0f)
		{
			Out->SetPositiveBoundsExtension(FVector(SwayM * 100.0f));
			Out->SetNegativeBoundsExtension(FVector(SwayM * 100.0f));
		}

		TArray<FMeshDescription> Descriptions;
		Descriptions.SetNum(int32(Lods.size()));
		TArray<const FMeshDescription*> Pointers;
		for (int32 L = 0; L < Descriptions.Num(); ++L)
		{
			FillDescription(Lods[size_t(L)], Descriptions[L]);
			Pointers.Add(&Descriptions[L]);
		}
		UStaticMesh::FBuildMeshDescriptionsParams Params;
		Params.bBuildSimpleCollision = false;
		Params.bFastBuild = true;             // the only path available outside the editor
		Params.bCommitMeshDescription = false;
		Params.bMarkPackageDirty = false;
		Params.bAllowCpuAccess = false;
		if (!Out->BuildFromMeshDescriptions(Pointers, Params))
		{
			UE_LOG(LogAVLife, Error, TEXT("could not build mesh %s"), *Name);
			return nullptr;
		}
		if (SwayM > 0.0f)
		{
			Out->CalculateExtendedBounds();
		}
		// The fast build spaces its levels by a fixed rule; set them by viewing distance instead.
		// Screen size of a sphere of radius R at distance D with a 90 degree, 16:9 view: 1.78 R / D.
		if (FStaticMeshRenderData* Data = Out->GetRenderData())
		{
			const float R = float(Out->GetBounds().SphereRadius) * 0.01f;
			for (int32 L = 1; L < Descriptions.Num() && L < MAX_STATIC_MESH_LODS; ++L)
			{
				Data->ScreenSize[L].Default = SwitchM.IsValidIndex(L) ? 1.78f * R / FMath::Max(SwitchM[L], 0.1f) : FMath::Pow(0.4f, float(L));
			}
		}
		return Out;
	}
}
