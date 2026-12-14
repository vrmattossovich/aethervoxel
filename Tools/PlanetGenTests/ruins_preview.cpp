// Copyright AetherVoxel. All rights reserved.
//
// av_planetgen_ruins — sphere-traced views of ruin sites, straight from the density field that
// AVVoxel meshes (SampleColumns at LOD 0), without Unreal.
//
//   av_planetgen_ruins <out_dir> [width] [sites per world] [preset ...]
//
// For each preset, finds ruin sites near Fibonacci probe points and writes one binary PPM per
// site: <preset>_<n>_<blueprint>.ppm. Shading is deliberately simple (material-table colours,
// a low sun with soft shadows, ambient occlusion, distance haze): it checks shape, placement,
// weathering, burial and cover materials, not the game's PBR look.

#include "PlanetGen/AVPGPresets.h"
#include "PlanetGen/AVPGPointsOfInterest.h"
#include "PlanetGen/Tests/AVPlanetGenTestCases.h"

#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

using namespace AV;
using namespace AV::PlanetGen;

namespace
{
	struct Rgb
	{
		double R = 0.0, G = 0.0, B = 0.0;
	};

	double SrgbToLinear(uint8_t C)
	{
		const double V = C / 255.0;
		return V <= 0.04045 ? V / 12.92 : std::pow((V + 0.055) / 1.055, 2.4);
	}

	uint8_t LinearToSrgb8(double V)
	{
		V = V < 0.0 ? 0.0 : (V > 1.0 ? 1.0 : V);
		const double S = V <= 0.0031308 ? V * 12.92 : 1.055 * std::pow(V, 1.0 / 2.4) - 0.055;
		return static_cast<uint8_t>(S * 255.0 + 0.5);
	}

	Rgb MaterialColour(uint8_t Id)
	{
		const TerrainMaterialInfo& M = MaterialInfo(Id);
		return {SrgbToLinear(M.R), SrgbToLinear(M.G), SrgbToLinear(M.B)};
	}

	/** One density read through the column path (the exact field AVVoxel meshes). */
	VoxelSample Field(const PlanetGenerator& G, const DVec3& P)
	{
		const double R = P.Length();
		const DVec3 Dir = P / R;
		VoxelSample S;
		G.SampleColumns(&Dir, 1, &R, 1, 0, &S);
		return S;
	}

	DVec3 Normal(const PlanetGenerator& G, const DVec3& P)
	{
		constexpr double H = 0.04;
		const double DX = Field(G, P + DVec3{H, 0, 0}).Distance - Field(G, P - DVec3{H, 0, 0}).Distance;
		const double DY = Field(G, P + DVec3{0, H, 0}).Distance - Field(G, P - DVec3{0, H, 0}).Distance;
		const double DZ = Field(G, P + DVec3{0, 0, H}).Distance - Field(G, P - DVec3{0, 0, H}).Distance;
		return DVec3{DX, DY, DZ}.Normalized();
	}

	bool March(const PlanetGenerator& G, const DVec3& O, const DVec3& D, double TMax, double& OutT)
	{
		double T = 0.05;
		for (int I = 0; I < 400 && T < TMax; ++I)
		{
			const double Dist = Field(G, O + D * T).Distance;
			if (Dist < 0.003 * T + 0.004)
			{
				OutT = T;
				return true;
			}
			T += Dist > 0.02 ? Dist * 0.85 : 0.02;
		}
		return false;
	}

	double SoftShadow(const PlanetGenerator& G, const DVec3& P, const DVec3& L)
	{
		double Shade = 1.0, T = 0.08;
		for (int I = 0; I < 64 && T < 70.0; ++I)
		{
			const double Dist = Field(G, P + L * T).Distance;
			if (Dist < 0.002)
			{
				return 0.0;
			}
			Shade = std::fmin(Shade, 10.0 * Dist / T);
			T += Dist > 0.05 ? Dist : 0.05;
		}
		return Shade;
	}

	double Occlusion(const PlanetGenerator& G, const DVec3& P, const DVec3& N)
	{
		double Occ = 0.0, W = 1.0;
		for (int I = 1; I <= 5; ++I)
		{
			const double H = 0.12 * I * I;
			Occ += (H - Field(G, P + N * H).Distance) * W;
			W *= 0.6;
		}
		const double A = 1.0 - 0.9 * Occ;
		return A < 0.0 ? 0.0 : (A > 1.0 ? 1.0 : A);
	}

	/** Mortar joints for dressed-stone materials (a hint of masonry; the game uses scanned textures). */
	double Joints(const DVec3& P, const DVec3& N, uint8_t Mat)
	{
		if (Mat != AV::Mat::Masonry && Mat != AV::Mat::SandstoneBlock)
		{
			return 1.0;
		}
		const double AX = std::fabs(N.X), AY = std::fabs(N.Y), AZ = std::fabs(N.Z);
		double U, V;
		if (AX >= AY && AX >= AZ) { U = P.Y; V = P.Z; }
		else if (AY >= AZ) { U = P.X; V = P.Z; }
		else { U = P.X; V = P.Y; }
		const double Row = std::floor(V / 0.55);
		const double Fu = U / 1.1 + 0.5 * Row;
		const double Du = std::fabs(Fu - std::floor(Fu) - 0.5);
		const double Dv = std::fabs(V / 0.55 - Row - 0.5);
		return (Du > 0.47 || Dv > 0.45) ? 0.55 : 1.0;
	}

	void RenderSite(const PlanetGenerator& G, const RuinSite& S, int Width, int Height, std::vector<uint8_t>& Out)
	{
		const RuinBlueprint& Bp = RuinLibrary()[static_cast<size_t>(S.Blueprint)];
		const double Rr = G.GetRadius();
		const double Reach = Bp.FootprintRadius * S.Scale;
		const double Tall = Bp.Height * S.Scale - S.Burial;
		const DVec3 Ground = S.Up * (Rr + S.Ground);
		// A three-quarter view from the south-west, eye a little above head height.
		const double Dist = std::fmax(Reach * 2.1, Tall * 1.25) + 6.0;
		DVec3 Eye = Ground - S.North * (Dist * 0.8) - S.East * (Dist * 0.6);
		const DVec3 EyeDir = Eye.Normalized();
		const double EyeGround = G.QuerySurface(EyeDir, 0).Height;
		Eye = EyeDir * (Rr + EyeGround + 1.8 + Tall * 0.25);
		const DVec3 Target = Ground + S.Up * (Tall * 0.35);
		const DVec3 Fwd = (Target - Eye).Normalized();
		const DVec3 Right = Cross(Fwd, S.Up).Normalized();
		const DVec3 CamUp = Cross(Right, Fwd);
		const double Fov = 0.75; // tan(half horizontal fov) ~ 74 degrees
		const DVec3 Sun = (S.Up * 0.38 + S.East * 0.82 - S.North * 0.28).Normalized(); // low, golden
		const bool bAirless = G.Archetype().Atmosphere.SeaLevelDensity <= 0.0;
		const Rgb SunCol = bAirless ? Rgb{3.2, 3.1, 3.0} : Rgb{3.0, 2.3, 1.55};
		const Rgb SkyTop = bAirless ? Rgb{0.0, 0.0, 0.0} : Rgb{0.18, 0.32, 0.62};
		const Rgb SkyHorizon = bAirless ? Rgb{0.01, 0.01, 0.012} : Rgb{0.85, 0.62, 0.42};
		Out.assign(static_cast<size_t>(Width) * static_cast<size_t>(Height) * 3u, 0);
		std::atomic<int> NextRow{0};
		auto Worker = [&]()
		{
			for (int Y = NextRow++; Y < Height; Y = NextRow++)
			{
				for (int X = 0; X < Width; ++X)
				{
					const double U = (2.0 * (X + 0.5) / Width - 1.0) * Fov;
					const double V = (1.0 - 2.0 * (Y + 0.5) / Height) * Fov * Height / Width;
					const DVec3 D = (Fwd + Right * U + CamUp * V).Normalized();
					const double Elev = Dot(D, S.Up);
					const double Hz = std::fmax(0.0, std::fmin(1.0, Elev * 3.0));
					Rgb Sky{SkyHorizon.R + (SkyTop.R - SkyHorizon.R) * Hz, SkyHorizon.G + (SkyTop.G - SkyHorizon.G) * Hz, SkyHorizon.B + (SkyTop.B - SkyHorizon.B) * Hz};
					Rgb C = Sky;
					double T = 0.0;
					if (March(G, Eye, D, 260.0, T))
					{
						const DVec3 P = Eye + D * T;
						const VoxelSample Sm = Field(G, P - D * 0.01);
						const VoxelSample Inside = Sm.Material != 0 ? Sm : Field(G, P + D * 0.05);
						const DVec3 N = Normal(G, P);
						Rgb Albedo = MaterialColour(Inside.Material);
						if (Inside.SecondaryMaterial != 0 && Inside.Blend > 0)
						{
							const Rgb B2 = MaterialColour(Inside.SecondaryMaterial);
							const double W = Inside.Blend / 255.0;
							Albedo = {Albedo.R + (B2.R - Albedo.R) * W, Albedo.G + (B2.G - Albedo.G) * W, Albedo.B + (B2.B - Albedo.B) * W};
						}
						// Small value noise so flat colours read as surfaces.
						const uint64_t Hh = Mix64(static_cast<uint64_t>(static_cast<int64_t>(std::floor(P.X * 6.0))) * 73856093ull ^
							static_cast<uint64_t>(static_cast<int64_t>(std::floor(P.Y * 6.0))) * 19349663ull ^ static_cast<uint64_t>(static_cast<int64_t>(std::floor(P.Z * 6.0))) * 83492791ull);
						const double Jit = (0.88 + 0.24 * HashToUnit(Hh)) * Joints(P, N, Inside.Material);
						const double NdL = std::fmax(0.0, Dot(N, Sun));
						const double Sh = NdL > 0.0 ? SoftShadow(G, P + N * 0.02, Sun) : 0.0;
						const double Ao = Occlusion(G, P, N);
						const double SkyW = 0.5 + 0.5 * Dot(N, S.Up);
						const Rgb Amb = bAirless ? Rgb{0.015, 0.015, 0.017} : Rgb{0.20 * SkyW + 0.06, 0.25 * SkyW + 0.05, 0.36 * SkyW + 0.04};
						C.R = Albedo.R * Jit * (SunCol.R * NdL * Sh + Amb.R * Ao);
						C.G = Albedo.G * Jit * (SunCol.G * NdL * Sh + Amb.G * Ao);
						C.B = Albedo.B * Jit * (SunCol.B * NdL * Sh + Amb.B * Ao);
						if (!bAirless)
						{
							const double Fog = 1.0 - std::exp(-T * 0.0035);
							C = {C.R + (SkyHorizon.R * 0.8 - C.R) * Fog, C.G + (SkyHorizon.G * 0.8 - C.G) * Fog, C.B + (SkyHorizon.B * 0.8 - C.B) * Fog};
						}
					}
					// Filmic-ish curve.
					auto Tone = [](double Xv) { return Xv * (2.51 * Xv + 0.03) / (Xv * (2.43 * Xv + 0.59) + 0.14); };
					uint8_t* Px = &Out[(static_cast<size_t>(Y) * static_cast<size_t>(Width) + static_cast<size_t>(X)) * 3u];
					Px[0] = LinearToSrgb8(Tone(C.R * 0.8));
					Px[1] = LinearToSrgb8(Tone(C.G * 0.8));
					Px[2] = LinearToSrgb8(Tone(C.B * 0.8));
				}
			}
		};
		std::vector<std::thread> Threads;
		const unsigned N = std::thread::hardware_concurrency() > 0 ? std::thread::hardware_concurrency() : 4;
		for (unsigned I = 0; I < N; ++I)
		{
			Threads.emplace_back(Worker);
		}
		for (std::thread& Th : Threads)
		{
			Th.join();
		}
	}

	bool WritePpm(const std::string& Path, int W, int H, const std::vector<uint8_t>& Rgb8)
	{
		FILE* F = std::fopen(Path.c_str(), "wb");
		if (!F)
		{
			std::fprintf(stderr, "cannot write %s\n", Path.c_str());
			return false;
		}
		std::fprintf(F, "P6\n%d %d\n255\n", W, H);
		std::fwrite(Rgb8.data(), 1, Rgb8.size(), F);
		std::fclose(F);
		return true;
	}
} // namespace

int main(int Argc, char** Argv)
{
	if (Argc < 2)
	{
		std::fprintf(stderr, "usage: av_planetgen_ruins <out_dir> [width] [sites per world] [preset ...]\n");
		return 1;
	}
	const std::string OutDir = Argv[1];
	const int Width = Argc > 2 ? std::atoi(Argv[2]) : 640;
	const int PerWorld = Argc > 3 ? std::atoi(Argv[3]) : 4;
	std::vector<Presets::Id> Ids;
	for (int I = 4; I < Argc; ++I)
	{
		for (int P = 0; P < static_cast<int>(Presets::Id::Count); ++P)
		{
			if (Presets::Make(static_cast<Presets::Id>(P)).Name == Argv[I])
			{
				Ids.push_back(static_cast<Presets::Id>(P));
			}
		}
	}
	if (Ids.empty())
	{
		Ids = {Presets::Id::TemperateHome, Presets::Id::DuneWorld, Presets::Id::AirlessMoon};
	}
	for (const Presets::Id Id : Ids)
	{
		const PlanetGenerator G = PlanetGen::Tests::MakePlanet(Id, Id == Presets::Id::AirlessMoon ? Presets::MoonSeed : Presets::HomePlanetSeed);
		// One site per blueprint first (variety), then repeats.
		const std::vector<RuinSite> All = PlanetGen::Tests::FindSomeRuins(G, 600, Id == Presets::Id::AirlessMoon ? 25000.0 : 8000.0, 60);
		std::vector<RuinSite> Pick;
		std::vector<int32_t> Used;
		for (const RuinSite& S : All)
		{
			bool bSeen = false;
			for (const int32_t B : Used) bSeen = bSeen || B == S.Blueprint;
			if (!bSeen && static_cast<int>(Pick.size()) < PerWorld)
			{
				Pick.push_back(S);
				Used.push_back(S.Blueprint);
			}
		}
		for (size_t I = 0; I < Pick.size(); ++I)
		{
			const RuinSite& S = Pick[I];
			const int Height = Width * 10 / 16;
			std::vector<uint8_t> Img;
			RenderSite(G, S, Width, Height, Img);
			const std::string Path = OutDir + "/" + G.Archetype().Name + "_" + std::to_string(I) + "_" + RuinLibrary()[static_cast<size_t>(S.Blueprint)].Name + ".ppm";
			if (WritePpm(Path, Width, Height, Img))
			{
				std::printf("wrote %s  (%s, scale %.2f, decay %.2f, buried %.1f m)\n", Path.c_str(), G.RuinSiteName(S).c_str(), S.Scale, S.Decay, S.Burial);
			}
		}
	}
	return 0;
}
