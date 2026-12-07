// Copyright AetherVoxel. All rights reserved.
//
// AVTerrainClusters.h — which chunk meshes are drawn together.
//
// Why
//   Kanpeki's PR 4 profile showed ~1,150 terrain chunks, each its own primitive, drawn once in
//   the base pass and again in every shadow cascade: the draw count, not the triangle count,
//   was the cost. Chunks of the same LOD that sit close together are therefore merged into one
//   vertex/index buffer and drawn as one primitive ("batch").
//
// Clusters
//   A chunk's cluster is its ancestor ClusterLevels levels up (clamped at the root), kept
//   separate per chunk LOD. With ClusterLevels = 2 a cluster spans up to 4 x 4 x 4 chunks; on a
//   thin shell that is typically 16-32 chunks. Clusters are a pure function of the chunk key,
//   so a cluster only has to be rebuilt when one of its own chunks changes.
//
//   The id packs the ancestor's (face, x, y, z) with the *chunk* LOD in the LOD field. The
//   ancestor LOD is min(chunk LOD + levels, root LOD), so the id is unique.
//
// Palettes
//   The terrain material reads a per-primitive palette of up to 8 terrain material ids
//   (custom primitive data 0-7) and per-vertex weights of those slots. A batch must therefore
//   use one palette: GroupPalettes() packs a cluster's chunks into as few groups as possible
//   whose palette union fits in 8 slots (first fit, largest palettes first, deterministic).
//   Almost every cluster fits in one group (nearby chunks share a biome); the rest split.

#pragma once

#include "Pure/AVVoxelLattice.h"
#include "Pure/AVHash.h"

#include <algorithm>
#include <cstdint>
#include <utility>
#include <vector>

namespace AV::Voxel
{
	constexpr int32_t TerrainPaletteSize = 8;

	/** Cluster id of a chunk (see file comment). Levels <= 0 gives every chunk its own cluster. */
	inline uint64_t ClusterOf(uint64_t ChunkPacked, int32_t Levels, int32_t RootLod)
	{
		const ChunkKey K = ChunkKey::Unpack(ChunkPacked);
		const int32_t Up = (std::max)(0, (std::min)(Levels, RootLod - int32_t(K.Lod)));
		ChunkKey A = K;
		for (int32_t I = 0; I < Up; ++I)
		{
			A = A.Parent();
		}
		A.Lod = K.Lod;
		return A.Pack();
	}

	/** The ancestor node a cluster id stands for (its true key, ancestor LOD in the LOD field). */
	inline ChunkKey ClusterNode(uint64_t ClusterId, int32_t Levels, int32_t RootLod)
	{
		ChunkKey A = ChunkKey::Unpack(ClusterId);
		A.Lod = uint8_t((std::min)(int32_t(A.Lod) + (std::max)(Levels, 0), RootLod));
		return A;
	}

	/** LOD of the chunks in a cluster. */
	inline int32_t ClusterLod(uint64_t ClusterId) { return int32_t(ChunkKey::Unpack(ClusterId).Lod); }

	/** Up to 8 terrain material ids, most important first. */
	struct TerrainPalette
	{
		uint8_t Ids[TerrainPaletteSize] = {};
		int32_t Count = 0;

		int32_t Find(uint8_t Id) const
		{
			for (int32_t I = 0; I < Count; ++I)
			{
				if (Ids[I] == Id)
				{
					return I;
				}
			}
			return -1;
		}

		/** Number of slots the union with O would need. */
		int32_t UnionCount(const TerrainPalette& O) const
		{
			int32_t N = Count;
			for (int32_t I = 0; I < O.Count; ++I)
			{
				N += Find(O.Ids[I]) < 0 ? 1 : 0;
			}
			return N;
		}

		void Merge(const TerrainPalette& O)
		{
			for (int32_t I = 0; I < O.Count && Count < TerrainPaletteSize; ++I)
			{
				if (Find(O.Ids[I]) < 0)
				{
					Ids[Count++] = O.Ids[I];
				}
			}
		}

		/** Slot of each of Member's slots in this (merged) palette; 0 if missing. */
		void Remap(const TerrainPalette& Member, int32_t Out[TerrainPaletteSize]) const
		{
			for (int32_t I = 0; I < TerrainPaletteSize; ++I)
			{
				const int32_t S = I < Member.Count ? Find(Member.Ids[I]) : -1;
				Out[I] = S < 0 ? 0 : S;
			}
		}
	};

	struct PaletteGroup
	{
		TerrainPalette Palette;
		std::vector<int32_t> Members; // indices into the input, ascending
	};

	/**
	 * Pack palettes into groups whose union fits in TerrainPaletteSize slots. First-fit
	 * decreasing by palette size, ties by input index: deterministic for a given input order.
	 */
	inline void GroupPalettes(const std::vector<TerrainPalette>& In, std::vector<PaletteGroup>& Out)
	{
		Out.clear();
		std::vector<int32_t> Order(In.size());
		for (size_t I = 0; I < In.size(); ++I)
		{
			Order[I] = int32_t(I);
		}
		std::stable_sort(Order.begin(), Order.end(), [&In](int32_t A, int32_t B) { return In[size_t(A)].Count > In[size_t(B)].Count; });
		for (const int32_t I : Order)
		{
			const TerrainPalette& P = In[size_t(I)];
			PaletteGroup* Fit = nullptr;
			for (PaletteGroup& G : Out)
			{
				if (G.Palette.UnionCount(P) <= TerrainPaletteSize)
				{
					Fit = &G;
					break;
				}
			}
			if (!Fit)
			{
				Out.emplace_back();
				Fit = &Out.back();
			}
			Fit->Palette.Merge(P);
			Fit->Members.push_back(I);
		}
		for (PaletteGroup& G : Out)
		{
			std::sort(G.Members.begin(), G.Members.end());
			if (G.Palette.Count == 0)
			{
				G.Palette.Ids[0] = 2; // nothing but air ids: rock
				G.Palette.Count = 1;
			}
		}
	}

	/** Order-independent signature of a cluster's content: (chunk key, mesh version) pairs. */
	inline uint64_t ClusterSignature(std::vector<std::pair<uint64_t, uint64_t>> KeyVersions)
	{
		std::sort(KeyVersions.begin(), KeyVersions.end());
		uint64_t H = 0xC1057E4ull ^ uint64_t(KeyVersions.size());
		for (const auto& KV : KeyVersions)
		{
			H = Mix64(H ^ KV.first);
			H = Mix64(H ^ KV.second);
		}
		return H;
	}
} // namespace AV::Voxel
