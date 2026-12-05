// Copyright AetherVoxel. All rights reserved.
//
// AVPGPreview.h — preview rasters for designing archetypes without streaming a planet:
//
//   RenderHeightMap   equirectangular height (grayscale, min..max of the map)
//   RenderBiomeMap    equirectangular biome colours with hillshade and ocean depth
//                     (gas giants: zonal cloud bands from Gas.BandColors)
//   RenderSlice       vertical cross-section through the volume along a great circle: air, water,
//                     every material, caves and spires exactly as the voxel sampler sees them
//
// Pure C++ (8-bit RGB buffers). The editor wraps them into UTexture2D (UAVPlanetPreviewLibrary),
// and Tools/PlanetGenTests/preview.cpp writes them to image files. Previews may use libm trig
// (they are never part of the determinism contract).

#pragma once

#include "AVPGGenerator.h"
#include "AVPGMaterials.h"

#include <cmath>
#include <vector>

namespace AV::PlanetGen
{
	struct PreviewImage
	{
		int32_t Width = 0;
		int32_t Height = 0;
		std::vector<uint8_t> Rgb; // row-major, top row first, 3 bytes per pixel

		void Resize(int32_t W, int32_t H)
		{
			Width = W;
			Height = H;
			Rgb.assign(static_cast<size_t>(W) * static_cast<size_t>(H) * 3u, 0);
		}

		void Set(int32_t X, int32_t Y, double R, double G, double B)
		{
			auto Q = [](double V) { return static_cast<uint8_t>(V <= 0.0 ? 0.0 : (V >= 255.0 ? 255.0 : V + 0.5)); };
			const size_t I = (static_cast<size_t>(Y) * static_cast<size_t>(Width) + static_cast<size_t>(X)) * 3u;
			Rgb[I] = Q(R);
			Rgb[I + 1] = Q(G);
			Rgb[I + 2] = Q(B);
		}
	};

	namespace PreviewDetail
	{
		inline DVec3 EquirectDirection(int32_t X, int32_t Y, int32_t W, int32_t H)
		{
			const double Lon = (static_cast<double>(X) + 0.5) / W * TwoPi - Pi;
			const double Lat = Pi * 0.5 - (static_cast<double>(Y) + 0.5) / H * Pi;
			return {std::cos(Lat) * std::cos(Lon), std::cos(Lat) * std::sin(Lon), std::sin(Lat)};
		}

		/** Lambert shade of a heightfield with the light from the north-west, exaggerated. */
		inline double Hillshade(const DVec3& Dir, const DVec3& Gradient, double Exaggeration)
		{
			const DVec3 East = Cross(DVec3{0, 0, 1}, Dir).Normalized();
			const DVec3 North = Cross(Dir, East);
			const DVec3 N = (Dir - Gradient * Exaggeration).Normalized();
			const DVec3 L = (Dir * 1.0 + North * 0.7 - East * 0.7).Normalized();
			const double D = Dot(N, L);
			return 0.35 + 0.65 * (D > 0.0 ? D : 0.0);
		}
	} // namespace PreviewDetail

	/** Grayscale height. Returns the [min, max] used for normalisation through the out params. */
	inline void RenderHeightMap(const PlanetGenerator& G, int32_t W, int32_t H, int32_t Lod, PreviewImage& Out, double* OutMin = nullptr, double* OutMax = nullptr)
	{
		Out.Resize(W, H);
		std::vector<double> Heights(static_cast<size_t>(W) * static_cast<size_t>(H), 0.0);
		double Lo = 1e300, Hi = -1e300;
		const bool bGas = G.Archetype().Kind == WorldKind::GasGiant;
		for (int32_t Y = 0; Y < H; ++Y)
		{
			for (int32_t X = 0; X < W; ++X)
			{
				const double Hgt = bGas ? 0.0 : G.QuerySurface(PreviewDetail::EquirectDirection(X, Y, W, H), Lod).Height;
				Heights[static_cast<size_t>(Y) * static_cast<size_t>(W) + static_cast<size_t>(X)] = Hgt;
				Lo = Hgt < Lo ? Hgt : Lo;
				Hi = Hgt > Hi ? Hgt : Hi;
			}
		}
		const double Span = Hi - Lo > 1e-9 ? Hi - Lo : 1.0;
		for (int32_t Y = 0; Y < H; ++Y)
		{
			for (int32_t X = 0; X < W; ++X)
			{
				const double V = (Heights[static_cast<size_t>(Y) * static_cast<size_t>(W) + static_cast<size_t>(X)] - Lo) / Span * 255.0;
				Out.Set(X, Y, V, V, V);
			}
		}
		if (OutMin) *OutMin = Lo;
		if (OutMax) *OutMax = Hi;
	}

	inline void RenderBiomeMap(const PlanetGenerator& G, int32_t W, int32_t H, int32_t Lod, PreviewImage& Out)
	{
		Out.Resize(W, H);
		const PlanetArchetype& A = G.Archetype();
		if (A.Kind == WorldKind::GasGiant)
		{
			const std::vector<Rgb8>& Bands = A.Gas.BandColors;
			NoiseLayer Turb{NoiseKind::Fbm, G.GetRadius() * 0.25, 5, 2.0, 0.55, 0.0, 777};
			for (int32_t Y = 0; Y < H; ++Y)
			{
				for (int32_t X = 0; X < W; ++X)
				{
					const DVec3 D = PreviewDetail::EquirectDirection(X, Y, W, H);
					const double Warp = EvalLayer(Turb, G.GetSeed(), D * G.GetRadius()).Value;
					double T = (D.Z * 0.5 + 0.5) * 7.0 * static_cast<double>(Bands.empty() ? 1 : Bands.size()) / 6.0 + Warp * 0.6;
					T = T - std::floor(T / static_cast<double>(Bands.size())) * static_cast<double>(Bands.size());
					const size_t I0 = static_cast<size_t>(T) % Bands.size(), I1 = (I0 + 1) % Bands.size();
					const double F = SmoothStep(0.6, 1.0, T - std::floor(T));
					Out.Set(X, Y, Lerp(Bands[I0].R, Bands[I1].R, F), Lerp(Bands[I0].G, Bands[I1].G, F), Lerp(Bands[I0].B, Bands[I1].B, F));
				}
			}
			return;
		}
		for (int32_t Y = 0; Y < H; ++Y)
		{
			for (int32_t X = 0; X < W; ++X)
			{
				const DVec3 D = PreviewDetail::EquirectDirection(X, Y, W, H);
				const SurfaceInfo S = G.QuerySurface(D, Lod);
				const BiomeDef& B1 = A.Biomes[static_cast<size_t>(S.Biome)];
				const BiomeDef& B2 = A.Biomes[static_cast<size_t>(S.Biome2 >= 0 ? S.Biome2 : S.Biome)];
				double R = Lerp(B1.PreviewColor.R, B2.PreviewColor.R, S.Blend2);
				double Gc = Lerp(B1.PreviewColor.G, B2.PreviewColor.G, S.Blend2);
				double Bc = Lerp(B1.PreviewColor.B, B2.PreviewColor.B, S.Blend2);
				if (S.bUnderwater && S.LakeT < 1.0)
				{
					// Lakes: lighter, greener fresh water; ice when frozen.
					R = S.bLakeFrozen ? 200 : 40;
					Gc = S.bLakeFrozen ? 225 : 120;
					Bc = S.bLakeFrozen ? 240 : 150;
				}
				else if (S.bUnderwater)
				{
					const double Depth = Saturate((S.WaterLevel - S.Height) / 3000.0);
					R = Lerp(60, 8, Depth);
					Gc = Lerp(130, 30, Depth);
					Bc = Lerp(190, 80, Depth);
				}
				else
				{
					const double Shade = PreviewDetail::Hillshade(D, S.Gradient, 40.0);
					R *= Shade;
					Gc *= Shade;
					Bc *= Shade;
				}
				Out.Set(X, Y, R, Gc, Bc);
			}
		}
	}

	/**
	 * Vertical slice centred on direction Centre, Width metres along the great circle towards
	 * Along (any vector not parallel to Centre), from Bottom to Top metres relative to the local
	 * ground height at Centre.
	 */
	inline void RenderSlice(const PlanetGenerator& G, const DVec3& Centre, const DVec3& Along, double Width, double Bottom, double Top,
		int32_t W, int32_t H, int32_t Lod, PreviewImage& Out)
	{
		Out.Resize(W, H);
		const PlanetArchetype& A = G.Archetype();
		const DVec3 C = Centre.Normalized();
		const DVec3 T = (Along - C * Dot(Along, C)).Normalized();
		const double R = G.GetRadius();
		const double Ground = A.Kind == WorldKind::Rocky ? G.QuerySurface(C, Lod).Height : 0.0;
		const Rgb8 Sky = A.Atmosphere.SkyTint;
		for (int32_t X = 0; X < W; ++X)
		{
			const double Angle = ((static_cast<double>(X) + 0.5) / W - 0.5) * Width / R;
			const DVec3 Dir = C * std::cos(Angle) + T * std::sin(Angle);
			const double SurfaceH = A.Kind == WorldKind::Rocky ? G.InterpolatedSurface(Dir, Lod).Height : 0.0;
			for (int32_t Y = 0; Y < H; ++Y)
			{
				const double Alt = Ground + Top - (static_cast<double>(Y) + 0.5) / H * (Top - Bottom);
				const VoxelSample S = G.Sample(Dir * (R + Alt), Lod);
				if (S.Distance >= 0.0f)
				{
					if (A.Kind == WorldKind::Rocky && Alt < SurfaceH)
					{
						Out.Set(X, Y, 24, 18, 16); // cave / overhang void
					}
					else if (A.Terrain.bHasOcean && A.Kind == WorldKind::Rocky && Alt < 0.0)
					{
						Out.Set(X, Y, 40, 90, 160);
					}
					else
					{
						const double F = Saturate((Alt - Bottom) / (Top - Bottom + 1e-9));
						Out.Set(X, Y, Lerp(Sky.R, Sky.R * 0.6, F), Lerp(Sky.G, Sky.G * 0.6, F), Lerp(Sky.B, Sky.B * 0.8, F));
					}
					continue;
				}
				const TerrainMaterialInfo& M = MaterialInfo(S.Material);
				const TerrainMaterialInfo& M2 = MaterialInfo(S.SecondaryMaterial);
				const double Bl = S.SecondaryMaterial ? S.Blend / 255.0 : 0.0;
				const double Shade = 1.0 - 0.35 * Saturate(-static_cast<double>(S.Distance) / 60.0);
				Out.Set(X, Y, Lerp(M.R, M2.R, Bl) * Shade, Lerp(M.G, M2.G, Bl) * Shade, Lerp(M.B, M2.B, Bl) * Shade);
			}
		}
	}
} // namespace AV::PlanetGen
