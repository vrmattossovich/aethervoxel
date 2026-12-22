// Copyright AetherVoxel. All rights reserved.
//
// av_planetgen_preview — render preview maps of the built-in archetypes without Unreal.
//
//   av_planetgen_preview <out_dir> [width] [preset ...]
//
// Writes <preset>_height.ppm, <preset>_biomes.ppm and <preset>_slice.ppm (binary PPM, opens in
// most image viewers; convert with any tool). Presets: TemperateHome AirlessMoon DuneWorld CloudGiant VolcanicWorld FrozenMoon.

#include "PlanetGen/AVPGPreview.h"
#include "PlanetGen/AVPGPresets.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

using namespace AV;
using namespace AV::PlanetGen;

namespace
{
	bool WritePpm(const std::string& Path, const PreviewImage& Img)
	{
		FILE* F = std::fopen(Path.c_str(), "wb");
		if (!F)
		{
			std::fprintf(stderr, "cannot write %s\n", Path.c_str());
			return false;
		}
		std::fprintf(F, "P6\n%d %d\n255\n", Img.Width, Img.Height);
		std::fwrite(Img.Rgb.data(), 1, Img.Rgb.size(), F);
		std::fclose(F);
		std::printf("wrote %s\n", Path.c_str());
		return true;
	}

	uint64_t SeedFor(Presets::Id Id)
	{
		switch (Id)
		{
		case Presets::Id::AirlessMoon: return Presets::MoonSeed;
		case Presets::Id::VolcanicWorld: return Presets::CinderSeed;
		case Presets::Id::FrozenMoon: return Presets::RimeSeed;
		default: return Presets::HomePlanetSeed;
		}
	}

	/** Find a spot worth slicing: the steepest land point on a coarse scan (mountains, cliffs, caves). */
	DVec3 InterestingSpot(const PlanetGenerator& G)
	{
		DVec3 Best{0, 0, 1};
		double BestScore = -1e300;
		const int N = 4000;
		const double Golden = Pi * (3.0 - std::sqrt(5.0));
		for (int I = 0; I < N; ++I)
		{
			const double Z = 1.0 - 2.0 * (I + 0.5) / N, R = std::sqrt(1.0 - Z * Z), Th = Golden * I;
			const DVec3 D{std::cos(Th) * R, std::sin(Th) * R, Z};
			const SurfaceInfo S = G.QuerySurface(D, 2);
			const double Score = S.bUnderwater ? -1.0 : S.CaveRegion * 1000.0 + S.Slope * 200.0;
			if (Score > BestScore)
			{
				BestScore = Score;
				Best = D;
			}
		}
		return Best;
	}
} // namespace

int main(int Argc, char** Argv)
{
	if (Argc < 2)
	{
		std::fprintf(stderr, "usage: %s <out_dir> [width] [preset ...]\n", Argv[0]);
		return 2;
	}
	const std::string OutDir = Argv[1];
	const int W = Argc > 2 ? std::atoi(Argv[2]) : 1024;
	const char* Names[] = {"TemperateHome", "AirlessMoon", "DuneWorld", "CloudGiant", "VolcanicWorld", "FrozenMoon"};
	static_assert(sizeof(Names) / sizeof(Names[0]) == static_cast<size_t>(Presets::Id::Count), "one name per preset");

	for (int P = 0; P < static_cast<int>(Presets::Id::Count); ++P)
	{
		bool bSelected = Argc <= 3;
		for (int A = 3; A < Argc; ++A)
		{
			bSelected |= std::strcmp(Argv[A], Names[P]) == 0;
		}
		if (!bSelected)
		{
			continue;
		}
		const Presets::Id Id = static_cast<Presets::Id>(P);
		PlanetDesc Desc;
		Desc.Archetype = Presets::Make(Id);
		Desc.Seed = SeedFor(Id);
		const PlanetGenerator G(Desc);
		const std::string Base = OutDir + "/" + Names[P];
		const int32_t MapLod = 10; // 512 m voxels: band-limits detail the map cannot show anyway

		PreviewImage Img;
		double Lo = 0.0, Hi = 0.0;
		RenderHeightMap(G, W, W / 2, MapLod, Img, &Lo, &Hi);
		WritePpm(Base + "_height.ppm", Img);
		std::printf("  height range %.0f .. %.0f m\n", Lo, Hi);
		RenderBiomeMap(G, W, W / 2, MapLod, Img);
		WritePpm(Base + "_biomes.ppm", Img);

		if (Desc.Archetype.Kind == WorldKind::Rocky)
		{
			const DVec3 Spot = InterestingSpot(G);
			RenderSlice(G, Spot, DVec3{0, 0, 1}.LengthSquared() > 0 ? Cross(Spot, DVec3{0.3, 0.1, 1.0}) : DVec3{1, 0, 0},
				1600.0, -220.0, 180.0, W, W / 4, 1, Img);
		}
		else
		{
			// Gas giant: find a floating island and slice through it.
			const GasWorldDef& Gw = Desc.Archetype.Gas;
			DVec3 Spot{0, 0, 1};
			double SpotAlt = 0.5 * (Gw.IslandAltitudeMin + Gw.IslandAltitudeMax);
			bool bFound = false;
			const double Golden = Pi * (3.0 - std::sqrt(5.0));
			for (int I = 0; I < 20000 && !bFound; ++I)
			{
				const double Z = 1.0 - 2.0 * (I + 0.5) / 20000.0, R = std::sqrt(1.0 - Z * Z), Th = Golden * I;
				const DVec3 D{std::cos(Th) * R, std::sin(Th) * R, Z};
				for (double Alt = Gw.IslandAltitudeMin; Alt <= Gw.IslandAltitudeMax; Alt += 250.0)
				{
					if (G.Sample(D * (G.GetRadius() + Alt), 4).Distance < 0.0f)
					{
						Spot = D;
						SpotAlt = Alt;
						bFound = true;
						break;
					}
				}
			}
			RenderSlice(G, Spot, Cross(Spot, DVec3{0.3, 0.1, 1.0}), 6000.0, SpotAlt - 2200.0, SpotAlt + 800.0, W, W / 4, 2, Img);
		}
		WritePpm(Base + "_slice.ppm", Img);
	}
	return 0;
}
