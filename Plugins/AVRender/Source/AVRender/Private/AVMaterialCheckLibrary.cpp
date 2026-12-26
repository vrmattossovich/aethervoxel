// Copyright AetherVoxel. All rights reserved.

#include "AVMaterialCheckLibrary.h"
#include "AVCoreModule.h"

#include "HAL/IConsoleManager.h"
#include "MaterialShared.h"
#include "Materials/Material.h"
#include "Materials/MaterialInterface.h"
#include "RHI.h"
#include "UObject/UObjectIterator.h"

#if WITH_EDITOR
#include "AssetRegistry/AssetRegistryModule.h"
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
