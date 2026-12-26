// Copyright AetherVoxel. All rights reserved.

#include "AVPlanetPreviewLibrary.h"
#include "AVTerrainMapLoader.h"
#include "AVPlanetArchetype.h"
#include "PlanetGen/AVPGPreview.h"
#include "Engine/Texture2D.h"
#include "TextureResource.h"

namespace
{
	UTexture2D* ToTexture(const AV::PlanetGen::PreviewImage& Img)
	{
		UTexture2D* Texture = UTexture2D::CreateTransient(Img.Width, Img.Height, PF_B8G8R8A8);
		if (!Texture)
		{
			return nullptr;
		}
		Texture->SRGB = true;
		Texture->Filter = TF_Nearest;
		FTexture2DMipMap& Mip = Texture->GetPlatformData()->Mips[0];
		uint8* Dst = static_cast<uint8*>(Mip.BulkData.Lock(LOCK_READ_WRITE));
		const int32 Count = Img.Width * Img.Height;
		for (int32 I = 0; I < Count; ++I)
		{
			Dst[I * 4 + 0] = Img.Rgb[I * 3 + 2];
			Dst[I * 4 + 1] = Img.Rgb[I * 3 + 1];
			Dst[I * 4 + 2] = Img.Rgb[I * 3 + 0];
			Dst[I * 4 + 3] = 255;
		}
		Mip.BulkData.Unlock();
		Texture->UpdateResource();
		return Texture;
	}

	bool MakeGenerator(const UAVPlanetArchetype* Archetype, int64 Seed, TUniquePtr<AV::PlanetGen::PlanetGenerator>& Out)
	{
		if (!Archetype)
		{
			return false;
		}
		AV::PlanetGen::PlanetDesc Desc;
		Archetype->ToPure(Desc.Archetype);
		Desc.Seed = static_cast<uint64>(Seed);
		if (!Desc.Archetype.Validate().empty())
		{
			return false;
		}
		Desc.Map = AV::PlanetGen::LoadTerrainMap(Desc.Archetype);
		Out = MakeUnique<AV::PlanetGen::PlanetGenerator>(Desc);
		return true;
	}
}

UTexture2D* UAVPlanetPreviewLibrary::RenderPlanetMap(const UAVPlanetArchetype* Archetype, int64 Seed, EAVPlanetPreviewMap Map, int32 Width, int32 Lod)
{
	TUniquePtr<AV::PlanetGen::PlanetGenerator> Gen;
	if (!MakeGenerator(Archetype, Seed, Gen))
	{
		return nullptr;
	}
	Width = FMath::Clamp(Width, 16, 4096);
	AV::PlanetGen::PreviewImage Img;
	if (Map == EAVPlanetPreviewMap::Height)
	{
		AV::PlanetGen::RenderHeightMap(*Gen, Width, Width / 2, FMath::Max(Lod, 0), Img);
	}
	else
	{
		AV::PlanetGen::RenderBiomeMap(*Gen, Width, Width / 2, FMath::Max(Lod, 0), Img);
	}
	return ToTexture(Img);
}

UTexture2D* UAVPlanetPreviewLibrary::RenderPlanetSlice(const UAVPlanetArchetype* Archetype, int64 Seed, FVector Direction,
	double WidthMeters, double BottomMeters, double TopMeters, int32 Width, int32 Lod)
{
	TUniquePtr<AV::PlanetGen::PlanetGenerator> Gen;
	if (!MakeGenerator(Archetype, Seed, Gen) || Direction.IsNearlyZero())
	{
		return nullptr;
	}
	Width = FMath::Clamp(Width, 16, 4096);
	const AV::DVec3 Centre{Direction.X, Direction.Y, Direction.Z};
	// Slice along the local east-west line (falls back to an arbitrary tangent at the poles).
	AV::DVec3 Along = AV::Cross(AV::DVec3{0, 0, 1}, Centre);
	if (Along.LengthSquared() < 1e-12)
	{
		Along = AV::DVec3{1, 0, 0};
	}
	AV::PlanetGen::PreviewImage Img;
	AV::PlanetGen::RenderSlice(*Gen, Centre, Along, WidthMeters, BottomMeters, TopMeters, Width, FMath::Max(Width / 4, 4), FMath::Max(Lod, 0), Img);
	return ToTexture(Img);
}
