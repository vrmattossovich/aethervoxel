// Copyright AetherVoxel. All rights reserved.
//
// AVPGScatter.h — deterministic vegetation / clutter placement from a planet's biome data.
//
// The planet surface is tiled by cube-sphere cells (same gnomonic faces as the heightfield
// lattice). Each cell owns K jittered candidates, a pure function of (seed, face, i, j, k), so any
// cell can be generated alone, in any order, on any thread, and neighbours never duplicate.
// A candidate takes the biome under it (or the neighbouring biome, with the blend weight), picks
// one of that biome's vegetation entries by density, and survives with probability
//   biome density * cell area / (100 m^2 * K),
// which keeps the expected density exact even though gnomonic cells vary in area. Slope, altitude
// and underwater limits come from the entry. Instances sit on InterpolatedSurface(), i.e. on the
// same ground the voxel mesher builds.
//
// The renderer (AVRender) maps (Biome, Entry) to a mesh through the archetype asset.

#pragma once

#include "AVPGGenerator.h"

#include <vector>

namespace AV::PlanetGen
{
	struct ScatterInstance
	{
		DVec3 Position; // frame-local metres
		DVec3 Up;       // unit; surface normal or radial up
		double Scale = 1.0;
		double Yaw01 = 0.0; // rotation about Up as a fraction of a turn
		int32_t Biome = -1;
		int32_t Entry = -1;
	};

	/** Cells per cube-face edge for a target cell size (metres at the face centre). */
	inline int64_t ScatterResolution(const PlanetGenerator& G, double CellSize)
	{
		return CubeSphere::Resolution(G.GetRadius(), CellSize);
	}

	/** Highest total vegetation density of any biome, per 100 m^2. */
	inline double MaxBiomeDensity(const PlanetArchetype& A)
	{
		double Max = 0.0;
		for (const BiomeDef& B : A.Biomes)
		{
			double Sum = 0.0;
			for (const VegetationEntry& V : B.Vegetation)
			{
				Sum += V.DensityPer100m2;
			}
			Max = Sum > Max ? Sum : Max;
		}
		return Max;
	}

	/** Append the instances of cell (Face, I, J) of an N x N face grid. Rocky worlds only. */
	inline void ScatterCell(const PlanetGenerator& G, int32_t Face, int64_t I, int64_t J, int64_t N, int32_t Lod,
		std::vector<ScatterInstance>& Out, SampleContext* Ctx = nullptr)
	{
		const PlanetArchetype& A = G.Archetype();
		if (A.Kind != WorldKind::Rocky || I < 0 || J < 0 || I >= N || J >= N)
		{
			return;
		}
		const double MaxDensity = MaxBiomeDensity(A);
		if (MaxDensity <= 0.0)
		{
			return;
		}

		const double R = G.GetRadius();
		const double U0 = CubeSphere::NodeCoord(I, N), U1 = CubeSphere::NodeCoord(I + 1, N);
		const double V0 = CubeSphere::NodeCoord(J, N), V1 = CubeSphere::NodeCoord(J + 1, N);
		const DVec3 P00 = CubeSphere::ToCube(Face, U0, V0).Normalized();
		const DVec3 P10 = CubeSphere::ToCube(Face, U1, V0).Normalized();
		const DVec3 P01 = CubeSphere::ToCube(Face, U0, V1).Normalized();
		const DVec3 P11 = CubeSphere::ToCube(Face, U1, V1).Normalized();
		// Area of the spherical quad (two triangles, chord approximation; error ~ (cell/R)^2).
		const double Area = 0.5 * R * R * (Cross(P10 - P00, P01 - P00).Length() + Cross(P10 - P11, P01 - P11).Length());

		double Expected = MaxDensity * Area / 100.0;
		int32_t K = static_cast<int32_t>(Expected) + 1;
		K = K > 64 ? 64 : K;

		const uint64_t CellSeed = SubSeed(G.GetSeed(), 0x5CA77E2ull);
		const int64_t Row = static_cast<int64_t>(Face) * (N + 1) + I;
		for (int32_t C = 0; C < K; ++C)
		{
			const uint64_t H = CornerHash(CellSeed, Row, J, C);
			const double JU = HashToUnit(Mix64(H ^ 0x1)), JV = HashToUnit(Mix64(H ^ 0x2));
			const DVec3 Dir = CubeSphere::ToCube(Face, Lerp(U0, U1, JU), Lerp(V0, V1, JV)).Normalized();
			const SurfaceInfo S = G.InterpolatedSurface(Dir, Lod, Ctx);
			if (S.Biome < 0)
			{
				continue;
			}
			const bool bUseSecond = S.Biome2 >= 0 && HashToUnit(Mix64(H ^ 0x3)) < S.Blend2;
			const int32_t BiomeIndex = bUseSecond ? S.Biome2 : S.Biome;
			const BiomeDef& B = A.Biomes[static_cast<size_t>(BiomeIndex)];
			double Total = 0.0;
			for (const VegetationEntry& V : B.Vegetation)
			{
				Total += V.DensityPer100m2;
			}
			if (Total <= 0.0)
			{
				continue;
			}
			if (HashToUnit(Mix64(H ^ 0x4)) >= Total * Area / (100.0 * K))
			{
				continue;
			}
			// Pick an entry proportionally to density.
			double Pick = HashToUnit(Mix64(H ^ 0x5)) * Total;
			int32_t EntryIndex = static_cast<int32_t>(B.Vegetation.size()) - 1;
			for (size_t E = 0; E < B.Vegetation.size(); ++E)
			{
				Pick -= B.Vegetation[E].DensityPer100m2;
				if (Pick < 0.0)
				{
					EntryIndex = static_cast<int32_t>(E);
					break;
				}
			}
			const VegetationEntry& V = B.Vegetation[static_cast<size_t>(EntryIndex)];
			if (S.Slope > V.MaxSlope || S.Height < V.MinAltitude || S.Height > V.MaxAltitude)
			{
				continue;
			}
			if (S.bUnderwater && V.MaxAltitude > 0.0)
			{
				continue; // land plant below sea level
			}

			ScatterInstance Inst;
			Inst.Position = Dir * (R + S.Height);
			Inst.Up = V.bAlignToNormal ? (Dir - S.Gradient).Normalized() : Dir;
			Inst.Scale = Lerp(V.MinScale, V.MaxScale, HashToUnit(Mix64(H ^ 0x6)));
			Inst.Yaw01 = HashToUnit(Mix64(H ^ 0x7));
			Inst.Biome = BiomeIndex;
			Inst.Entry = EntryIndex;
			Out.push_back(Inst);
		}
	}
} // namespace AV::PlanetGen
