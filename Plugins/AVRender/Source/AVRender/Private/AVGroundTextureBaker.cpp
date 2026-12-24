// Copyright AetherVoxel. All rights reserved.

#include "AVGroundTextureBaker.h"
#include "AVCoreModule.h"
#include "Pure/AVGroundTextures.h"

#include "Async/ParallelFor.h"
#include "Engine/Texture2DArray.h"
#include "UObject/Package.h"

#if WITH_EDITOR
#include "AssetRegistry/AssetRegistryModule.h"
#endif

namespace
{
	constexpr int32 FirstId = 1;
	constexpr int32 NumSlices = AV::Render::Ground::NumSurfaces - FirstId; // terrain ids 1-29 (29 Water is flat), then the plants' bark

#if WITH_EDITOR
	UTexture2DArray* MakeArray(const FString& Folder, const TCHAR* Name, int32 Size, const TArray64<uint8>& Bgra, bool bSrgb)
	{
		UPackage* Package = CreatePackage(*(Folder / Name));
		if (!Package)
		{
			return nullptr;
		}
		Package->FullyLoad();
		UTexture2DArray* Array = FindObject<UTexture2DArray>(Package, Name);
		const bool bNew = Array == nullptr;
		if (bNew)
		{
			Array = NewObject<UTexture2DArray>(Package, Name, RF_Public | RF_Standalone);
		}
		Array->PreEditChange(nullptr);
		Array->Source.Init(Size, Size, NumSlices, 1, TSF_BGRA8, Bgra.GetData());
		Array->SRGB = bSrgb;
		Array->CompressionSettings = TC_BC7;
		Array->CompressionNoAlpha = false;
		Array->LODGroup = TEXTUREGROUP_World;
		Array->MipGenSettings = TMGS_SimpleAverage;
		Array->AddressX = TA_Wrap;
		Array->AddressY = TA_Wrap;
		Array->PostEditChange();
		Package->MarkPackageDirty();
		if (bNew)
		{
			FAssetRegistryModule::AssetCreated(Array);
		}
		return Array;
	}
#endif
}

int32 UAVGroundTextureBaker::GetGroundTextureVersion()
{
	return AV::Render::Ground::Version;
}

TArray<float> UAVGroundTextureBaker::BakeGroundTextures(const FString& Folder, int32 Size)
{
	TArray<float> Info;
#if WITH_EDITOR
	namespace Ground = AV::Render::Ground;
	Size = FMath::Clamp(int32(FMath::RoundUpToPowerOfTwo(uint32(FMath::Max(Size, 256)))), 256, 4096);
	const int64 SliceBytes = int64(Size) * Size * 4;
	TArray64<uint8> Colour, Normal;
	Colour.SetNumUninitialized(SliceBytes * NumSlices);
	Normal.SetNumUninitialized(SliceBytes * NumSlices);
	Info.SetNumZeroed(Ground::NumSurfaces * 4);
	const double Start = FPlatformTime::Seconds();
	// One layer per worker: a layer is built serially, so the result never depends on thread timing.
	ParallelFor(NumSlices, [&](int32 Slice)
	{
		const int32 Id = FirstId + Slice;
		const Ground::Layer L = Ground::Bake(Id, Size);
		const auto CopySwizzled = [SliceBytes](uint8* Dst, const std::vector<uint8_t>& Src)
		{
			for (int64 I = 0; I < SliceBytes; I += 4)
			{
				Dst[I] = Src[size_t(I) + 2];
				Dst[I + 1] = Src[size_t(I) + 1];
				Dst[I + 2] = Src[size_t(I)];
				Dst[I + 3] = Src[size_t(I) + 3];
			}
		};
		CopySwizzled(Colour.GetData() + SliceBytes * Slice, L.ColourHeight);
		CopySwizzled(Normal.GetData() + SliceBytes * Slice, L.NormalRoughAo);
		Info[Id * 4] = L.DepthM;
		Info[Id * 4 + 1] = L.Mean.R;
		Info[Id * 4 + 2] = L.Mean.G;
		Info[Id * 4 + 3] = L.Mean.B;
	}, EParallelForFlags::Unbalanced);
	const double Built = FPlatformTime::Seconds();
	if (!MakeArray(Folder, TEXT("TA_AVGround_ColourHeight"), Size, Colour, true) || !MakeArray(Folder, TEXT("TA_AVGround_NormalRoughAo"), Size, Normal, false))
	{
		UE_LOG(LogAetherVoxel, Error, TEXT("AVRender: could not create the ground texture arrays in %s."), *Folder);
		return {};
	}
	UE_LOG(LogAetherVoxel, Log, TEXT("AVRender: ground textures built, %d layers at %d px, in %.1f s (compression runs after)."), NumSlices, Size, Built - Start);
#else
	UE_LOG(LogAetherVoxel, Warning, TEXT("AVRender: ground textures can only be baked in the editor."));
#endif
	return Info;
}
