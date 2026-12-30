// Copyright AetherVoxel. All rights reserved.
//
// AVChunkColumn.h - which terrain chunks stand on the same ground. Pure C++17, no engine types.
//
// Every cube face is a quadtree: cell (X, Y) at LOD L covers cells (2X..2X+1, 2Y..2Y+1) at LOD L-1. Two
// cells share ground exactly when one lies in the other. Whoever swaps something chunk by chunk (plants)
// uses this to keep the old until the new that stands on the same ground is there.

#pragma once

#include <cstdint>
#include <unordered_set>

namespace AV::ChunkColumn
{
	/** Face 0..5, LOD 0..31, cell 0..2^28-1. */
	constexpr uint64_t Pack(uint32_t Face, uint32_t Lod, uint32_t X, uint32_t Y)
	{
		return (uint64_t(Face & 7u) << 61) | (uint64_t(Lod & 31u) << 56) | (uint64_t(X & 0xFFFFFFFu) << 28) | uint64_t(Y & 0xFFFFFFFu);
	}

	constexpr uint32_t Lod(uint64_t Column) { return uint32_t(Column >> 56) & 31u; }

	/** The cell one LOD coarser that this one lies in. */
	constexpr uint64_t Parent(uint64_t Column)
	{
		return Pack(uint32_t(Column >> 61), Lod(Column) + 1u, (uint32_t(Column >> 28) & 0xFFFFFFFu) >> 1, (uint32_t(Column) & 0xFFFFFFFu) >> 1);
	}

	/** A set of cells of LOD 0..MaxLod that can say whether any of them shares ground with a given one. */
	class Set
	{
	public:
		explicit Set(uint32_t InMaxLod) : MaxLod(InMaxLod < 31u ? InMaxLod : 31u) {}

		void Add(uint64_t Column)
		{
			Own.insert(Column);
			// Stops where a cell under the same parent has been here before.
			while (Holding.insert(Column).second && Lod(Column) < MaxLod)
			{
				Column = Parent(Column);
			}
		}

		bool Overlaps(uint64_t Column) const
		{
			if (Holding.count(Column) != 0)
			{
				return true; // the cell itself, or a finer one inside it
			}
			while (Lod(Column) < MaxLod)
			{
				Column = Parent(Column);
				if (Own.count(Column) != 0)
				{
					return true; // a coarser one round it
				}
			}
			return false;
		}

	private:
		uint32_t MaxLod;
		std::unordered_set<uint64_t> Own;
		std::unordered_set<uint64_t> Holding; // Own and every cell above them
	};
} // namespace AV::ChunkColumn
