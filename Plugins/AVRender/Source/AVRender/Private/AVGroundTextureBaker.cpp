// Copyright AetherVoxel. All rights reserved.

#include "AVGroundTextureBaker.h"
#include "AVCoreModule.h"
#include "Pure/AVGroundScan.h"
#include "Pure/AVGroundTextures.h"

#include "Async/ParallelFor.h"
#include "Engine/Texture2D.h"
#include "Engine/Texture2DArray.h"
#include "UObject/Package.h"

#if WITH_EDITOR
#include "AssetRegistry/AssetRegistryModule.h"
#include "ImageCore.h"
#endif

namespace
{
	constexpr int32 FirstId = 1;
	constexpr int32 NumSlices = AV::Render::Ground::NumSurfaces - FirstId; // terrain ids 1-30 (29 Water is flat), then the plants' bark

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

	/** A texture's imported picture, resized to M x M linear floats. False when it has no source data. */
	/** bData: numbers, not colour. Packs import packed masks as sRGB by mistake, so the texture's flag is ignored. */
	bool ReadPicture(UTexture2D* Texture, int32 M, FImage& Out, bool bData)
	{
		FImage Picture;
		if (!Texture || !Texture->Source.IsValid() || !Texture->Source.GetMipImage(Picture, 0) || Picture.SizeX <= 0 || Picture.SizeY <= 0)
		{
			UE_LOG(LogAetherVoxel, Warning, TEXT("AVRender: ground scan texture %s cannot be read."), Texture ? *Texture->GetPathName() : TEXT("(none)"));
			return false;
		}
		if (bData)
		{
			Picture.GammaSpace = EGammaSpace::Linear;
		}
		// A 4 x 2 m scan repeats along its short side: fill the square with it, do not stretch it.
		const int32 Long = FMath::Max(Picture.SizeX, Picture.SizeY), Short = FMath::Min(Picture.SizeX, Picture.SizeY);
		if (Long > Short && Long % Short == 0)
		{
			FImage Square;
			Square.Init(Long, Long, Picture.Format, Picture.GammaSpace);
			const int64 Pixel = Picture.GetBytesPerPixel(), SourceRow = Picture.SizeX * Pixel;
			for (int64 Y = 0; Y < Long; ++Y)
			{
				const uint8* From = Picture.RawData.GetData() + (Y % Picture.SizeY) * SourceRow;
				uint8* To = Square.RawData.GetData() + Y * Long * Pixel;
				for (int64 X = 0; X < Long; X += Picture.SizeX)
				{
					FMemory::Memcpy(To + X * Pixel, From, SourceRow);
				}
			}
			Picture = MoveTemp(Square);
		}
		Picture.ResizeTo(Out, M, M, ERawImageFormat::RGBA32F, EGammaSpace::Linear);
		return Out.SizeX == M && Out.SizeY == M;
	}

	bool ReadChannel(UTexture2D* Texture, int32 Channel, int32 M, std::vector<float>& Out)
	{
		FImage Picture;
		if (!ReadPicture(Texture, M, Picture, true))
		{
			return false;
		}
		const TArrayView64<FLinearColor> Texels = Picture.AsRGBA32F();
		Out.resize(size_t(M) * size_t(M));
		for (size_t I = 0; I < Out.size(); ++I)
		{
			Out[I] = Texels[int64(I)].Component(FMath::Clamp(Channel, 0, 3));
		}
		return true;
	}

	/** Reads a scan's textures (game thread) at the size at which it repeats inside a Size-texel layer. */
	bool ReadScan(const FAVGroundScan& In, int32 Size, AV::Render::Ground::Scan& Out)
	{
		const float Tile = In.TileM > 0.0f ? In.TileM : AV::Render::Ground::TileMetres(In.Surface);
		const int32 Repeats = 1 << FMath::Clamp(FMath::RoundToInt32(FMath::Log2(Tile / FMath::Max(In.SizeM, 0.01f))), 0, 3);
		Out.M = Size / Repeats;
		Out.SizeM = Tile / float(Repeats);
		FImage Colour, Normal;
		if (!ReadPicture(In.Colour, Out.M, Colour, false) || !ReadPicture(In.Normal, Out.M, Normal, true) || !ReadChannel(In.Roughness, In.RoughnessChannel, Out.M, Out.Rough))
		{
			return false;
		}
		if (In.Occlusion && !ReadChannel(In.Occlusion, In.OcclusionChannel, Out.M, Out.Ao))
		{
			Out.Ao.clear();
		}
		if (In.Height && !ReadChannel(In.Height, In.HeightChannel, Out.M, Out.Height))
		{
			Out.Height.clear();
		}
		const TArrayView64<FLinearColor> C = Colour.AsRGBA32F(), N = Normal.AsRGBA32F();
		const size_t Count = size_t(Out.M) * size_t(Out.M);
		Out.Colour.resize(Count);
		Out.Nx.resize(Count);
		Out.Ny.resize(Count);
		for (size_t I = 0; I < Count; ++I)
		{
			const FLinearColor& Albedo = C[int64(I)];
			const FLinearColor& Dir = N[int64(I)];
			Out.Colour[I] = {Albedo.R, Albedo.G, Albedo.B};
			Out.Nx[I] = Dir.R * 2.0f - 1.0f;
			Out.Ny[I] = (Dir.G * 2.0f - 1.0f) * (In.OpenGlNormal ? -1.0f : 1.0f);
		}
		if (const char* Fault = AV::Render::Ground::WhyNotGround(Out))
		{
			UE_LOG(LogAetherVoxel, Warning, TEXT("AVRender: %s can't cover ground (surface %d): %hs. The generated surface is used; take it out of ground.json."), *GetNameSafe(In.Colour), In.Surface, Fault);
			return false;
		}
		if (const int32 Mended = AV::Render::Ground::MendEdges(Out))
		{
			UE_LOG(LogAetherVoxel, Log, TEXT("AVRender: the edges of %s did not meet (%s): mended."), *GetNameSafe(In.Normal), Mended == 3 ? TEXT("both ways") : (Mended == 1 ? TEXT("across") : TEXT("down")));
		}
		if (In.Tone.R + In.Tone.G + In.Tone.B > 0.0f)
		{
			AV::Render::Ground::SetTone(Out, {In.Tone.R, In.Tone.G, In.Tone.B});
		}
		for (AV::Render::Ground::Rgb& Px : Out.Colour)
		{
			Px = {Px.R * In.Tint.R, Px.G * In.Tint.G, Px.B * In.Tint.B};
		}
		return true;
	}
#endif
}

int32 UAVGroundTextureBaker::GetGroundTextureVersion()
{
	return AV::Render::Ground::Version;
}

TArray<float> UAVGroundTextureBaker::BakeGroundTextures(const FString& Folder, int32 Size, const TArray<FAVGroundScan>& Scans)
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
	// Texture sources are read here, one after the other; the workers only see plain arrays.
	TArray<Ground::Scan> Scanned;
	Scanned.SetNum(Ground::NumSurfaces);
	int32 NumScanned = 0;
	for (const FAVGroundScan& Scan : Scans)
	{
		if (Scan.Surface < FirstId || Scan.Surface >= Ground::NumSurfaces)
		{
			UE_LOG(LogAetherVoxel, Warning, TEXT("AVRender: ground scan for unknown surface %d ignored."), Scan.Surface);
			continue;
		}
		Ground::Scan Read;
		if (ReadScan(Scan, Size, Read))
		{
			NumScanned += Scanned[Scan.Surface].M == 0 ? 1 : 0;
			Scanned[Scan.Surface] = MoveTemp(Read);
		}
	}
	// One layer per worker: a layer is built serially, so the result never depends on thread timing.
	ParallelFor(NumSlices, [&](int32 Slice)
	{
		const int32 Id = FirstId + Slice;
		Ground::Layer L;
		if (Scanned[Id].M > 0)
		{
			L = Ground::FromScan(Scanned[Id], Size);
			Scanned[Id] = Ground::Scan(); // hundreds of MB at full size: free each one once used
		}
		if (L.N != Size)
		{
			L = Ground::Bake(Id, Size);
		}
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
	UE_LOG(LogAetherVoxel, Log, TEXT("AVRender: ground textures built, %d layers (%d from scans) at %d px, in %.1f s (compression runs after)."), NumSlices, NumScanned, Size, Built - Start);
#else
	UE_LOG(LogAetherVoxel, Warning, TEXT("AVRender: ground textures can only be baked in the editor."));
#endif
	return Info;
}
