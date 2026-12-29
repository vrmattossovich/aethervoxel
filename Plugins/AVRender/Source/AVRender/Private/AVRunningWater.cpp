// Copyright AetherVoxel. All rights reserved.

#include "AVRunningWater.h"

#include "AVCoreConversions.h"
#include "Frames/AVFrameSubsystem.h"

#include "GameFramework/Actor.h"
#include "Materials/MaterialInterface.h"
#include "ProceduralMeshComponent.h"

UProceduralMeshComponent* MakeRunningWater(AActor* Owner, const AV::Render::River::Water& Water, const AV::DVec3& Centre,
	UMaterialInterface* RiverMaterial, UMaterialInterface* FallMaterial)
{
	const AV::Render::River::Surface& Flat = Water.Flat;
	const AV::Render::Falls::Mesh& Falling = Water.Falling;
	const bool bFlat = RiverMaterial && !Flat.Triangles.empty(), bFalls = FallMaterial && !Falling.Triangles.empty();
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(Owner);
	if (!Frames || (!bFlat && !bFalls))
	{
		return nullptr;
	}
	UProceduralMeshComponent* Mesh = NewObject<UProceduralMeshComponent>(Owner);
	Mesh->SetMobility(EComponentMobility::Movable);
	Mesh->SetupAttachment(Owner->GetRootComponent());
	Mesh->SetCollisionEnabled(ECollisionEnabled::NoCollision); // swimming reads IAVWaterQuery
	Mesh->SetCanEverAffectNavigation(false);
	Mesh->SetCastShadow(false);
	Mesh->bVisibleInRayTracing = false;
	Mesh->bAffectDistanceFieldLighting = false;
	TArray<FVector> V, N;
	TArray<FVector2D> UV0, UV1, UV2;
	TArray<FProcMeshTangent> Tangents;
	if (bFlat)
	{
		for (size_t I = 0; I < Flat.Positions.size(); ++I)
		{
			V.Add(AV::ToUU(Flat.Positions[I]));
			N.Add(AV::ToFVector(Flat.Normals[I]));
			Tangents.Add(FProcMeshTangent(AV::ToFVector(Flat.Flow[I]), false));
			UV0.Add(FVector2D(Flat.Speed[I], Flat.Foam[I]));
			UV1.Add(FVector2D(Flat.Edge[I], Flat.Depth[I]));
		}
		const TArray<int32> T(Flat.Triangles.data(), int32(Flat.Triangles.size()));
		Mesh->CreateMeshSection_LinearColor(0, V, T, N, UV0, UV1, {}, {}, {}, Tangents, false);
		Mesh->SetMaterial(0, RiverMaterial);
	}
	if (bFalls)
	{
		V.Reset();
		N.Reset();
		UV0.Reset();
		UV1.Reset();
		for (size_t I = 0; I < Falling.Positions.size(); ++I)
		{
			V.Add(AV::ToUU(Falling.Positions[I]));
			N.Add(AV::ToFVector(Falling.Normals[I]));
			UV0.Add(FVector2D(Falling.Across[I], Falling.Time[I]));
			UV1.Add(FVector2D(Falling.Fallen[I], Falling.Drop[I]));
			UV2.Add(FVector2D(Falling.Phase[I], Falling.HalfWidth[I]));
		}
		const TArray<int32> T(Falling.Triangles.data(), int32(Falling.Triangles.size()));
		Mesh->CreateMeshSection_LinearColor(1, V, T, N, UV0, UV1, UV2, {}, {}, {}, false);
		Mesh->SetMaterial(1, FallMaterial);
	}
	Mesh->SetWorldLocation(Frames->FrameLocalToEngine(Centre));
	Mesh->RegisterComponent();
	// The river material knows the pixel from the middle of the component's bounds (see UAVWaterSubsystem::UploadCap):
	// frame-local metres mod 1024.
	Mesh->UpdateBounds();
	const AV::DVec3 Middle = Frames->EngineToFrameLocal(Mesh->Bounds.Origin);
	auto Wrapped = [](double X) { return static_cast<float>(X - 1024.0 * FMath::FloorToDouble(X / 1024.0)); };
	Mesh->SetCustomPrimitiveDataFloat(8, Wrapped(Middle.X));
	Mesh->SetCustomPrimitiveDataFloat(9, Wrapped(Middle.Y));
	Mesh->SetCustomPrimitiveDataFloat(10, Wrapped(Middle.Z));
	return Mesh;
}
