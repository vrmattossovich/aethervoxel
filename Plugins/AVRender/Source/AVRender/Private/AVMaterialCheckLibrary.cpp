// Copyright AetherVoxel. All rights reserved.

#include "AVMaterialCheckLibrary.h"
#include "AVCoreModule.h"

#include "Engine/StaticMesh.h"
#include "Engine/Texture2D.h"
#include "HAL/IConsoleManager.h"
#include "MaterialShared.h"
#include "Materials/Material.h"
#include "Materials/MaterialInterface.h"
#include "RHI.h"
#include "UObject/UObjectIterator.h"

#if WITH_EDITOR
#include "AssetRegistry/AssetRegistryModule.h"
#include "ImageCore.h"
#include "MeshDescription.h"
#include "StaticMeshAttributes.h"
#endif

namespace AV::Render::MaterialCheck
{
	/** The engine is moving this lookup from feature levels to shader platforms: use whichever it has. */
	template <typename TMaterial>
	FMaterialResource* ResourceOf(TMaterial* Material)
	{
		if constexpr (requires { Material->GetMaterialResource(GMaxRHIShaderPlatform); })
		{
			return Material->GetMaterialResource(GMaxRHIShaderPlatform);
		}
		else
		{
			return Material->GetMaterialResource(GMaxRHIFeatureLevel);
		}
	}

	static FAutoConsoleCommand GCheckCmd(TEXT("AV.Materials.Check"),
		TEXT("AV.Materials.Check [part of a name=M_AV]: compile every material with that name and log which fail, and why. Waits for the shaders."),
		FConsoleCommandWithArgsDelegate::CreateLambda([](const TArray<FString>& Args)
		{
			const FString Part = Args.Num() > 0 ? Args[0] : FString(TEXT("M_AV"));
			TArray<UMaterial*> Found;
#if WITH_EDITOR
			TArray<FAssetData> Assets;
			FModuleManager::LoadModuleChecked<FAssetRegistryModule>(TEXT("AssetRegistry")).Get().GetAssetsByClass(UMaterial::StaticClass()->GetClassPathName(), Assets);
			for (const FAssetData& A : Assets)
			{
				if (A.AssetName.ToString().Contains(Part))
				{
					if (UMaterial* M = Cast<UMaterial>(A.GetAsset())) { Found.AddUnique(M); }
				}
			}
#endif
			for (TObjectIterator<UMaterial> It; It; ++It)
			{
				if (!It->IsTemplate() && It->GetName().Contains(Part)) { Found.AddUnique(*It); }
			}
			int32 Failed = 0;
			for (UMaterial* M : Found)
			{
				const FString State = UAVMaterialCheckLibrary::DescribeMaterial(M);
				const bool bOk = State == TEXT("ok");
				Failed += bOk ? 0 : 1;
				UE_LOG(LogAetherVoxel, Log, TEXT("AV.Materials.Check: %s %s: %s"), bOk ? TEXT("PASS") : TEXT("FAIL"), *M->GetPathName(), *State);
			}
			UE_LOG(LogAetherVoxel, Log, TEXT("AV.Materials.Check: %d materials named *%s*, %d not usable."), Found.Num(), *Part, Failed);
		}));
}

EAVMaterialState UAVMaterialCheckLibrary::CheckMaterial(UMaterialInterface* Material, TArray<FString>& OutErrors)
{
	OutErrors.Reset();
	UMaterial* Base = Material ? Material->GetMaterial() : nullptr;
	FMaterialResource* Resource = Base ? AV::Render::MaterialCheck::ResourceOf(Base) : nullptr;
	if (!Resource)
	{
		return EAVMaterialState::Unknown;
	}
#if WITH_EDITOR
	Resource->FinishCompilation();
	OutErrors = Resource->GetCompileErrors();
	if (!OutErrors.IsEmpty())
	{
		return EAVMaterialState::Failed;
	}
#endif
	return Resource->GetGameThreadShaderMap() ? EAVMaterialState::Compiled : EAVMaterialState::Unknown;
}

FString UAVMaterialCheckLibrary::DescribeMaterial(UMaterialInterface* Material)
{
	TArray<FString> Errors;
	switch (CheckMaterial(Material, Errors))
	{
	case EAVMaterialState::Compiled: return TEXT("ok");
	case EAVMaterialState::Failed: return TEXT("failed: ") + FString::Join(Errors, TEXT(" | "));
	default: return TEXT("unknown");
	}
}

FLinearColor UAVMaterialCheckLibrary::MeanColourOnMesh(UStaticMesh* Mesh, UTexture2D* Texture)
{
	const FLinearColor Unread(0.0f, 0.0f, 0.0f, 0.0f);
#if WITH_EDITOR
	const FMeshDescription* Shape = Mesh ? Mesh->GetMeshDescription(0) : nullptr;
	FImage Source, Picture;
	if (!Shape || !Texture || !Texture->Source.IsValid() || !Texture->Source.GetMipImage(Source, 0) || Source.SizeX <= 0 || Source.SizeY <= 0)
	{
		return Unread;
	}
	constexpr int32 M = 1024;
	Source.ResizeTo(Picture, M, M, ERawImageFormat::RGBA32F, EGammaSpace::Linear);
	const TArrayView64<FLinearColor> Texels = Picture.AsRGBA32F();
	const FStaticMeshConstAttributes A(*Shape);
	const TVertexAttributesConstRef<FVector3f> Positions = A.GetVertexPositions();
	const TVertexInstanceAttributesConstRef<FVector2f> UVs = A.GetVertexInstanceUVs();
	if (!UVs.IsValid() || UVs.GetNumChannels() < 1 || Texels.Num() < int64(M) * M)
	{
		return Unread;
	}
	const auto At = [&Texels](const FVector2f& UV)
	{
		const int32 X = FMath::Clamp(int32(FMath::Frac(UV.X) * float(M)), 0, M - 1), Y = FMath::Clamp(int32(FMath::Frac(UV.Y) * float(M)), 0, M - 1);
		return Texels[int64(Y) * M + X];
	};
	FVector3d Sum = FVector3d::ZeroVector;
	double Total = 0.0;
	for (const FTriangleID T : Shape->Triangles().GetElementIDs())
	{
		const TArrayView<const FVertexInstanceID> C = Shape->GetTriangleVertexInstances(T);
		const FVector3f P0 = Positions[Shape->GetVertexInstanceVertex(C[0])], P1 = Positions[Shape->GetVertexInstanceVertex(C[1])], P2 = Positions[Shape->GetVertexInstanceVertex(C[2])];
		const double Area = 0.5 * double(FVector3f::CrossProduct(P1 - P0, P2 - P0).Size());
		const FVector2f U0 = UVs.Get(C[0], 0), U1 = UVs.Get(C[1], 0), U2 = UVs.Get(C[2], 0);
		// Inside the triangle, not at its corners: those lie on the edge of the leaf's picture.
		const FLinearColor Mean = (At((U0 + U1 + U2) / 3.0f) + At(U0 * 0.6f + U1 * 0.2f + U2 * 0.2f) + At(U0 * 0.2f + U1 * 0.6f + U2 * 0.2f) + At(U0 * 0.2f + U1 * 0.2f + U2 * 0.6f)) * 0.25f;
		Sum += FVector3d(Mean.R, Mean.G, Mean.B) * Area;
		Total += Area;
	}
	return Total > 0.0 ? FLinearColor(float(Sum.X / Total), float(Sum.Y / Total), float(Sum.Z / Total), 1.0f) : Unread;
#else
	return Unread;
#endif
}
