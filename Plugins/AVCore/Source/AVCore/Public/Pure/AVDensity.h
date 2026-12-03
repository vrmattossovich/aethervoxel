// Copyright AetherVoxel. All rights reserved.
//
// AVDensity.h — the voxel sample contract in pure form.
//
// Sample(planetSeed, frameLocalPos, lod) -> { signed distance, material }.
//   * Distance < 0 is solid, > 0 is air, in metres (an approximate SDF is fine; the mesher
//     only needs the sign and a reasonable gradient near the surface).
//   * The function must be pure: no hidden state, safe on any thread.
// AVPlanetGen implements the real generator; this file holds the WS0 sphere stub that every
// other workstream develops against.

#pragma once

#include "AVMath.h"
#include "AVHash.h"

namespace AV
{
	struct VoxelSample
	{
		float Distance = 1.0f;
		uint8_t Material = 0;
		uint8_t SecondaryMaterial = 0;
		uint8_t Blend = 0; // 0..255 weight of SecondaryMaterial
	};

	/** Reference test planet: a sphere with optional seeded bumps so determinism is testable. */
	struct SphereDensityModel
	{
		double Radius = 500000.0;
		double BumpAmplitude = 0.0; // metres; 0 = perfect sphere
		double BumpCellSize = 64.0; // metres
		uint8_t SurfaceMaterial = 1;
		uint8_t RockMaterial = 2;

		VoxelSample Sample(uint64_t Seed, const DVec3& P, int32_t /*Lod*/) const
		{
			double Surface = Radius;
			if (BumpAmplitude > 0.0)
			{
				const int64_t IX = static_cast<int64_t>(std::floor(P.X / BumpCellSize));
				const int64_t IY = static_cast<int64_t>(std::floor(P.Y / BumpCellSize));
				const int64_t IZ = static_cast<int64_t>(std::floor(P.Z / BumpCellSize));
				Surface += (HashToUnit(HashLattice(Seed, IX, IY, IZ)) - 0.5) * 2.0 * BumpAmplitude;
			}
			VoxelSample S;
			const double D = P.Length() - Surface;
			S.Distance = static_cast<float>(D);
			S.Material = D > -4.0 ? SurfaceMaterial : RockMaterial;
			return S;
		}
	};
} // namespace AV
