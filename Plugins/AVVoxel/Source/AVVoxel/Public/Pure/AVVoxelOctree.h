// Copyright AetherVoxel. All rights reserved.
//
// AVVoxelOctree.h — which chunks exist: LOD selection, 2:1 balance and neighbour rings.
//
// The streamed terrain is the leaf set of six face octrees (each face tiled by
// RootsPerFace^2 root nodes, plus radial roots as the shell needs). A node exists only if its
// radial range intersects the surface shell [MinRadius, MaxRadius] (generator bounds widened
// by edits); nodes outside are "culled" and never meshed.
//
// Selection (screen-space error with hysteresis and a per-update budget)
//   error(node) = voxel size at the node's outer radius * ViewScale / distance(focus, node)
//   ViewScale   = viewport height / (2 tan(fov / 2))   (pixels per radian)
//   distance    = from the focus' look-ahead capsule (position .. position + v * T) to the
//                 node's bounding sphere.
//   A node splits when error > PixelError * (1 + Hysteresis); an already split node stays
//   split until error < PixelError * (1 - Hysteresis). Nodes are refined in descending error
//   order; splits and merges that need a chunk which is not meshed yet draw from
//   MaxNewNodes, so every target leaf set is reachable in bounded time and the committed
//   terrain converges over successive updates without ever showing a hole. A focus that keeps
//   moving can want more splits than the budget pays for in every update. Merges have the smaller
//   errors, so their turn never came and the fine terrain behind the focus stayed for good:
//   MergeReserve keeps a part of the budget for them.
//
// Balance
//   After selection the leaf set is made 2:1 balanced across faces, edges and corners
//   (every leaf touching a leaf at LOD l has LOD l-1, l or l+1), across cube faces too. The
//   mesher's seam rule depends on it.
//
// Rings
//   A chunk's mesh depends on the LOD of the leaves around it. LodRing records them at
//   half-chunk granularity (a finer neighbour covers a quarter face of a chunk) for the
//   4 x 4 x 4 block of regions around the chunk: 56 border regions plus the chunk itself.

#pragma once

#include "Pure/AVVoxelLattice.h"
#include "Pure/AVHash.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <functional>
#include <queue>
#include <unordered_set>
#include <vector>

namespace AV::Voxel
{
	constexpr int8_t RingAbsent = -1; // no lattice there: diagonally past a cube corner
	constexpr int8_t RingCulled = -2; // no leaf there: outside the surface shell

	/** LOD of the leaves around a chunk, in regions of 16 of the chunk's cells. */
	struct LodRing
	{
		int8_t Lod[64] = {};

		static int32_t Index(int32_t RX, int32_t RY, int32_t RZ) { return (RX + 1) + 4 * (RY + 1) + 16 * (RZ + 1); }
		int8_t Get(int32_t RX, int32_t RY, int32_t RZ) const { return Lod[Index(RX, RY, RZ)]; }

		bool operator==(const LodRing& O) const { return std::memcmp(Lod, O.Lod, sizeof(Lod)) == 0; }
		bool operator!=(const LodRing& O) const { return !(*this == O); }

		uint64_t Hash() const
		{
			uint64_t H = 0x5A17ull;
			for (int32_t I = 0; I < 64; I += 8)
			{
				uint64_t W = 0;
				for (int32_t J = 0; J < 8; ++J)
				{
					W |= uint64_t(uint8_t(Lod[I + J])) << (8 * J);
				}
				H = Mix64(H ^ W);
			}
			return H;
		}

		bool HasCoarserNeighbour(int32_t OwnLod) const
		{
			for (int8_t L : Lod)
			{
				if (L > OwnLod)
				{
					return true;
				}
			}
			return false;
		}
	};

	struct StreamingFocus
	{
		DVec3 Position;       // frame-local metres
		DVec3 Velocity;       // frame-local m/s
		double LookAhead = 0.5; // seconds
		double Priority = 1.0;

		// Frustum priority (optional). Nodes whose bounding sphere lies entirely outside the
		// view cone (half angle ViewHalfAngle around ViewDir, from Position) count with
		// error * OffscreenScale: they refine later and less. OffscreenScale >= 1 or a zero
		// ViewDir turns it off.
		DVec3 ViewDir;                // unit, frame-local
		double ViewHalfAngle = 0.0;   // radians: half the frustum diagonal plus a margin
		double OffscreenScale = 1.0;

		bool HasView() const { return OffscreenScale < 1.0 && ViewHalfAngle > 0.0 && ViewDir.LengthSquared() > 0.5; }

		/** True if a sphere (frame-local centre, radius) touches the view cone. */
		bool InView(const DVec3& Centre, double Radius) const
		{
			const DVec3 D = Centre - Position;
			const double Dist = D.Length();
			if (Dist <= Radius)
			{
				return true;
			}
			const double CosA = std::clamp(AV::Dot(D, ViewDir) / Dist, -1.0, 1.0);
			return std::acos(CosA) - std::asin((std::min)(Radius / Dist, 1.0)) <= ViewHalfAngle;
		}
	};

	/**
	 * Screen-space error of a bounding sphere with a given voxel size, max over foci: the
	 * selection metric shared by the voxel octree and the heightfield shell's quadtree.
	 */
	inline double FocusError(const DVec3& Centre, double Radius, double Voxel, const std::vector<StreamingFocus>& Foci, double ViewScale)
	{
		double Best = 0.0;
		for (const StreamingFocus& F : Foci)
		{
			const DVec3 End = F.Position + F.Velocity * F.LookAhead;
			const DVec3 AB = End - F.Position;
			const double L2 = AB.LengthSquared();
			const double T = L2 > 0.0 ? std::clamp(AV::Dot(Centre - F.Position, AB) / L2, 0.0, 1.0) : 0.0;
			const double D = (std::max)((F.Position + AB * T - Centre).Length() - Radius, 1e-3);
			double W = F.Priority;
			if (F.HasView() && !F.InView(Centre, Radius))
			{
				W *= F.OffscreenScale;
			}
			Best = (std::max)(Best, W * Voxel * ViewScale / D);
		}
		return Best;
	}

	struct SelectionSettings
	{
		double PixelError = 4.0;
		double Hysteresis = 0.25;
		double ViewScale = 540.0; // 1080 px, 90 degree vertical fov
		int32_t MaxNewNodes = 384;
		int32_t MergeReserve = 0; // part of MaxNewNodes that only merges may use (SelectionStats::WaitingMerges)
		double ShellMin = 0.0; // metres from body centre
		double ShellMax = 0.0;

		// Shore priority: nodes whose radial range contains SeaRadius (the coastline band) are
		// refined, and spend the budget, before other nodes with up to ShorePriority x their
		// error. Only the order changes, never what splits: the converged leaf set is the same,
		// it just gets there coast first. SeaRadius <= 0 or ShorePriority <= 1 turns it off.
		double SeaRadius = 0.0;
		double ShorePriority = 1.0;
	};

	struct SelectionStats
	{
		int32_t Leaves = 0;
		int32_t NewNodes = 0;
		int32_t ForcedSplits = 0;
		int32_t WaitingMerges = 0; // nodes that should merge but found the budget spent
		bool bBudgetLimited = false;
	};

	class VoxelOctree
	{
	public:
		explicit VoxelOctree(const CubeSphereLattice* InLattice = nullptr) : Lattice(InLattice) {}

		const CubeSphereLattice* GetLattice() const { return Lattice; }
		/** Point at another lattice of the same shape (a restream builds a new body context). */
		void SetLattice(const CubeSphereLattice* InLattice) { Lattice = InLattice; }
		const std::unordered_set<uint64_t>& LeafSet() const { return Leaves; }
		size_t NumLeaves() const { return Leaves.size(); }
		bool IsLeaf(const ChunkKey& K) const { return Leaves.count(K.Pack()) != 0; }
		bool IsInterior(const ChunkKey& K) const { return Interior.count(K.Pack()) != 0; }

		void SetShell(double InMin, double InMax)
		{
			ShellMin = InMin;
			ShellMax = InMax;
		}

		void Reset()
		{
			Leaves.clear();
			Interior.clear();
		}

		/** True when a node's radial range (padded by two of its voxels) meets the shell. */
		bool IntersectsShell(const ChunkKey& K) const
		{
			double R0, R1;
			Lattice->RadialRange(K, R0, R1);
			const double Pad = 2.0 * Lattice->VoxelSize(K.Lod);
			return R1 >= ShellMin - Pad && R0 <= ShellMax + Pad && R1 > 0.0;
		}

		/** All root nodes that meet the shell. */
		void Roots(std::vector<ChunkKey>& Out) const
		{
			Out.clear();
			const int64_t RC = Lattice->RootCells;
			const int64_t Z0 = FloorDiv(int64_t(std::floor(Lattice->RadialCoord(ShellMin))) - 2 * Lattice->ChunkSize(0), RC);
			const int64_t Z1 = FloorDiv(int64_t(std::ceil(Lattice->RadialCoord(ShellMax))) + 2 * Lattice->ChunkSize(0), RC);
			for (int32_t F = 0; F < 6; ++F)
			{
				for (int32_t X = 0; X < Lattice->RootsPerFace; ++X)
				{
					for (int32_t Y = 0; Y < Lattice->RootsPerFace; ++Y)
					{
						for (int64_t Z = Z0; Z <= Z1; ++Z)
						{
							const ChunkKey K{uint8_t(F), uint8_t(Lattice->RootLod), X, Y, int32_t(Z)};
							if (IntersectsShell(K))
							{
								Out.push_back(K);
							}
						}
					}
				}
			}
		}

		/** LOD of the leaf containing a LOD 0 cell (true coordinates), or -1 if none. */
		int32_t FindLeafLod(const LatticePoint& P) const
		{
			for (int32_t L = 0; L <= Lattice->RootLod; ++L)
			{
				if (Leaves.count(Lattice->ChunkAt(P.Face, P.A, P.B, P.C, L).Pack()))
				{
					return L;
				}
			}
			return -1;
		}

		/**
		 * FindLeafLod, trying Hint - 1, Hint and Hint + 1 first. Leaves never overlap, so the
		 * answer is the same whatever order the LODs are tried in; next to a leaf of LOD Hint in
		 * a (nearly) balanced set it is almost always one of the three, which cuts the hash
		 * lookups of Balance and BuildRing from up to RootLod + 1 to about two (Kanpeki: the
		 * selection worker took 500-900 ms per commit with ~30k leaves).
		 */
		int32_t FindLeafLodNear(const LatticePoint& P, int32_t Hint) const
		{
			const int32_t Lo = (std::max)(Hint - 1, 0), Hi = (std::min)(Hint + 1, int32_t(Lattice->RootLod));
			for (int32_t L = Lo; L <= Hi; ++L)
			{
				if (Leaves.count(Lattice->ChunkAt(P.Face, P.A, P.B, P.C, L).Pack()))
				{
					return L;
				}
			}
			for (int32_t L = 0; L <= Lattice->RootLod; ++L)
			{
				if ((L < Lo || L > Hi) && Leaves.count(Lattice->ChunkAt(P.Face, P.A, P.B, P.C, L).Pack()))
				{
					return L;
				}
			}
			return -1;
		}

		/** Neighbour LODs around a leaf, folded across cube faces. */
		LodRing BuildRing(const ChunkKey& K) const
		{
			LodRing Ring;
			const int64_t S = K.Step();
			for (int32_t RZ = -1; RZ <= 2; ++RZ)
			{
				for (int32_t RY = -1; RY <= 2; ++RY)
				{
					for (int32_t RX = -1; RX <= 2; ++RX)
					{
						int8_t& Out = Ring.Lod[LodRing::Index(RX, RY, RZ)];
						if (RX >= 0 && RX <= 1 && RY >= 0 && RY <= 1 && RZ >= 0 && RZ <= 1)
						{
							Out = int8_t(K.Lod);
							continue;
						}
						LatticePoint P;
						if (!Lattice->Resolve(K.Face, K.MinA() + (16 * RX + 8) * S, K.MinB() + (16 * RY + 8) * S, K.MinC() + (16 * RZ + 8) * S, P))
						{
							Out = RingAbsent;
							continue;
						}
						const int32_t L = FindLeafLodNear(P, int32_t(K.Lod));
						Out = L < 0 ? RingCulled : int8_t(L);
					}
				}
			}
			return Ring;
		}

		/** Replace the leaf set (tests, loading). Rebuilds interior nodes. */
		void SetLeaves(const std::vector<ChunkKey>& InLeaves)
		{
			Leaves.clear();
			for (const ChunkKey& K : InLeaves)
			{
				Leaves.insert(K.Pack());
			}
			RebuildInterior();
		}

		/** Split leaves until the set is 2:1 balanced. Returns the number of forced splits. */
		int32_t Balance()
		{
			int32_t Splits = 0;
			std::vector<uint64_t> Work(Leaves.begin(), Leaves.end());
			std::sort(Work.begin(), Work.end()); // determinism
			while (!Work.empty())
			{
				const uint64_t Packed = Work.back();
				Work.pop_back();
				if (!Leaves.count(Packed))
				{
					continue;
				}
				const ChunkKey K = ChunkKey::Unpack(Packed);
				const int64_t S = K.Step();
				for (int32_t RZ = -1; RZ <= 2; ++RZ)
				{
					for (int32_t RY = -1; RY <= 2; ++RY)
					{
						for (int32_t RX = -1; RX <= 2; ++RX)
						{
							if (RX >= 0 && RX <= 1 && RY >= 0 && RY <= 1 && RZ >= 0 && RZ <= 1)
							{
								continue;
							}
							LatticePoint P;
							if (!Lattice->Resolve(K.Face, K.MinA() + (16 * RX + 8) * S, K.MinB() + (16 * RY + 8) * S, K.MinC() + (16 * RZ + 8) * S, P))
							{
								continue;
							}
							const int32_t L = FindLeafLodNear(P, int32_t(K.Lod));
							if (L > int32_t(K.Lod) + 1)
							{
								const ChunkKey Big = Lattice->ChunkAt(P.Face, P.A, P.B, P.C, L);
								Leaves.erase(Big.Pack());
								for (int32_t O = 0; O < 8; ++O)
								{
									const ChunkKey C = Big.Child(O);
									if (IntersectsShell(C))
									{
										Leaves.insert(C.Pack());
										Work.push_back(C.Pack());
									}
								}
								++Splits;
								Work.push_back(Packed); // re-check K against the new leaves
								RZ = RY = RX = 3;       // restart this leaf
							}
						}
					}
				}
			}
			RebuildInterior();
			return Splits;
		}

		/** True if no leaf touches a leaf more than one LOD away. */
		bool IsBalanced() const
		{
			for (uint64_t Packed : Leaves)
			{
				const ChunkKey K = ChunkKey::Unpack(Packed);
				const LodRing R = BuildRing(K);
				for (int8_t L : R.Lod)
				{
					if (L >= 0 && (L > K.Lod + 1 || L < K.Lod - 1))
					{
						return false;
					}
				}
			}
			return true;
		}

		/** Screen-space error of a node for a set of foci (max over foci). */
		double Error(const ChunkKey& K, const std::vector<StreamingFocus>& Foci, double ViewScale) const
		{
			DVec3 C;
			double R;
			Lattice->Bounds(K, C, R);
			double R0, R1;
			Lattice->RadialRange(K, R0, R1);
			const double Voxel = Lattice->VoxelSize(K.Lod) * (std::max)(R1, 1.0) / Lattice->MeanRadius;
			return FocusError(C, R, Voxel, Foci, ViewScale);
		}

		/**
		 * Choose a new leaf set. Previous supplies hysteresis; IsAvailable says whether a node
		 * can be shown without new meshing work (already meshed). Deterministic.
		 */
		SelectionStats Select(const VoxelOctree& Previous, const std::vector<StreamingFocus>& Foci, const SelectionSettings& Settings,
			const std::function<bool(const ChunkKey&)>& IsAvailable)
		{
			SetShell(Settings.ShellMin, Settings.ShellMax);
			Reset();
			SelectionStats Stats;
			int32_t ForMerges = std::clamp(Settings.MergeReserve, 0, Settings.MaxNewNodes);
			int32_t Budget = Settings.MaxNewNodes - ForMerges;

			struct Item
			{
				double Order; // queue key: Error, times ShorePriority on the coastline band
				double Error;
				uint64_t Packed;
				bool operator<(const Item& O) const { return Order < O.Order || (Order == O.Order && Packed > O.Packed); }
			};
			const bool bShore = Settings.SeaRadius > 0.0 && Settings.ShorePriority > 1.0;
			auto MakeItem = [&](const ChunkKey& K) -> Item
			{
				const double E = Error(K, Foci, Settings.ViewScale);
				double O = E;
				if (bShore)
				{
					double R0, R1;
					Lattice->RadialRange(K, R0, R1);
					if (R0 <= Settings.SeaRadius && Settings.SeaRadius <= R1)
					{
						O = E * Settings.ShorePriority;
					}
				}
				return {O, E, K.Pack()};
			};
			std::priority_queue<Item> Queue;
			std::vector<ChunkKey> RootKeys;
			Roots(RootKeys);
			for (const ChunkKey& K : RootKeys)
			{
				Queue.push(MakeItem(K));
			}

			const double SplitAt = Settings.PixelError * (1.0 + Settings.Hysteresis);
			const double StayAt = Settings.PixelError * (1.0 - Settings.Hysteresis);
			while (!Queue.empty())
			{
				const Item It = Queue.top();
				Queue.pop();
				const ChunkKey K = ChunkKey::Unpack(It.Packed);
				const bool bWasSplit = Previous.IsInterior(K);
				const bool bWant = K.Lod > 0 && It.Error > (bWasSplit ? StayAt : SplitAt);

				ChunkKey Children[8];
				int32_t NumChildren = 0;
				if (K.Lod > 0)
				{
					for (int32_t O = 0; O < 8; ++O)
					{
						const ChunkKey C = K.Child(O);
						if (IntersectsShell(C))
						{
							Children[NumChildren++] = C;
						}
					}
				}

				bool bSplit = false;
				if (bWant)
				{
					int32_t Cost = 0;
					for (int32_t I = 0; I < NumChildren; ++I)
					{
						Cost += (IsAvailable(Children[I]) || Previous.IsLeaf(Children[I]) || Previous.IsInterior(Children[I])) ? 0 : 1;
					}
					if (Cost <= Budget)
					{
						Budget -= Cost;
						Stats.NewNodes += Cost;
						bSplit = true;
					}
					else
					{
						Stats.bBudgetLimited = true;
					}
				}
				else if (bWasSplit && !(IsAvailable(K) || Previous.IsLeaf(K)))
				{
					// Merging needs this node meshed: keep it split while the budget is spent.
					if (ForMerges > 0 || Budget > 0)
					{
						--(ForMerges > 0 ? ForMerges : Budget);
						++Stats.NewNodes;
					}
					else
					{
						bSplit = true;
						++Stats.WaitingMerges;
						Stats.bBudgetLimited = true;
					}
				}

				if (bSplit && NumChildren > 0)
				{
					for (int32_t I = 0; I < NumChildren; ++I)
					{
						Queue.push(MakeItem(Children[I]));
					}
				}
				else if (!bSplit)
				{
					Leaves.insert(K.Pack());
				}
			}
			Stats.ForcedSplits = Balance();
			Stats.Leaves = int32_t(Leaves.size());
			return Stats;
		}

		static double SegmentDistance(const DVec3& A, const DVec3& B, const DVec3& P)
		{
			const DVec3 AB = B - A;
			const double L2 = AB.LengthSquared();
			const double T = L2 > 0.0 ? std::clamp(AV::Dot(P - A, AB) / L2, 0.0, 1.0) : 0.0;
			return (A + AB * T - P).Length();
		}

	private:
		void RebuildInterior()
		{
			Interior.clear();
			for (uint64_t Packed : Leaves)
			{
				ChunkKey K = ChunkKey::Unpack(Packed);
				while (K.Lod < Lattice->RootLod)
				{
					K = K.Parent();
					if (!Interior.insert(K.Pack()).second)
					{
						break;
					}
				}
			}
		}

		const CubeSphereLattice* Lattice = nullptr;
		std::unordered_set<uint64_t> Leaves;
		std::unordered_set<uint64_t> Interior;
		double ShellMin = 0.0;
		double ShellMax = 0.0;
	};
} // namespace AV::Voxel
