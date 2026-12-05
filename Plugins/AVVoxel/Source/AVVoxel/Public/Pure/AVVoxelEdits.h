// Copyright AetherVoxel. All rights reserved.
//
// AVVoxelEdits.h — terrain edits as a deterministic operation log (delta persistence).
//
// Design
//   An edit is a small CSG brush (sphere or oriented box; subtract, add or paint) with a
//   global sequence number. Edits are never baked into generated data: every lattice value is
//   Field(P, L) = ops applied in sequence order to Raw(P, L). Consequences:
//     * Persistence is only the op log (96 bytes per op), keyed by (body, face, octree path).
//     * Every LOD sees an edit (a crater is visible from orbit) without resampling LOD 0.
//     * The result is a pure function of (seed, ops), so a server can replicate the log and
//       every client reconstructs identical terrain (decision 6: server-friendly).
//   Ops smaller than half a voxel of a lattice LOD are skipped at that LOD.
//
// Indexing
//   Each op is registered in every bucket node (an octree node at BucketLod, 256 m at the
//   default LOD 4) its region of influence overlaps, folded across cube faces. Interior nodes
//   above BucketLod keep op counts so coarse chunks find their ops by descending only into
//   non-empty subtrees.

#pragma once

#include "Pure/AVVoxelLattice.h"
#include "Pure/AVVoxelField.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace AV::Voxel
{
	enum class EditShape : uint8_t
	{
		Sphere = 0,
		Box = 1,
	};

	enum class EditMode : uint8_t
	{
		Subtract = 0, // dig
		Add = 1,      // build, sets material
		Paint = 2,    // change material inside the brush, keep shape
	};

	struct EditOp
	{
		uint64_t Seq = 0;
		EditShape Shape = EditShape::Sphere;
		EditMode Mode = EditMode::Subtract;
		uint8_t Material = 0;
		float Smooth = 0.0f; // metres of smooth blending (polynomial smooth min)
		DVec3 Centre;        // frame-local metres
		DQuat Rotation;      // box orientation in the frame
		DVec3 Extent{1.0, 1.0, 1.0}; // sphere: X = radius; box: half extents

		double BoundingRadius() const
		{
			return Shape == EditShape::Sphere ? Extent.X : Extent.Length();
		}

		/** Points further than this from Centre are never modified by the op. */
		double RegionRadius(double LatticeUnit) const
		{
			return (BoundingRadius() + double(Smooth)) * 1.5 + 2.0 * LatticeUnit;
		}

		double Sdf(const DVec3& P) const
		{
			if (Shape == EditShape::Sphere)
			{
				return (P - Centre).Length() - Extent.X;
			}
			const DVec3 L = Rotation.Unrotate(P - Centre);
			const DVec3 Q{std::fabs(L.X) - Extent.X, std::fabs(L.Y) - Extent.Y, std::fabs(L.Z) - Extent.Z};
			const DVec3 Outside{(std::max)(Q.X, 0.0), (std::max)(Q.Y, 0.0), (std::max)(Q.Z, 0.0)};
			return Outside.Length() + (std::min)((std::max)(Q.X, (std::max)(Q.Y, Q.Z)), 0.0);
		}
	};

	/** Polynomial smooth minimum (Quilez); K = 0 is the hard minimum. */
	inline double SmoothMin(double A, double B, double K)
	{
		if (K <= 0.0)
		{
			return (std::min)(A, B);
		}
		const double H = (std::max)(K - std::fabs(A - B), 0.0) / K;
		return (std::min)(A, B) - H * H * K * 0.25;
	}

	/** Apply one op to a lattice value. VoxelSize is the lattice LOD's voxel size. */
	inline void ApplyEdit(const EditOp& Op, const DVec3& P, double LatticeUnit, double VoxelSize, FieldValue& V)
	{
		if (Op.BoundingRadius() < 0.5 * VoxelSize)
		{
			return;
		}
		const double R = Op.RegionRadius(LatticeUnit);
		if ((P - Op.Centre).LengthSquared() > R * R)
		{
			return;
		}
		const double S = Op.Sdf(P);
		const double D = double(V.Distance);
		switch (Op.Mode)
		{
		case EditMode::Subtract:
			V.Distance = float(-SmoothMin(-D, S, double(Op.Smooth)));
			break;
		case EditMode::Add:
			if (S < D)
			{
				V.Material = Op.Material;
				V.Secondary = Op.Material;
				V.Blend = 0;
			}
			V.Distance = float(SmoothMin(D, S, double(Op.Smooth)));
			break;
		case EditMode::Paint:
			if (S < 0.0)
			{
				V.Material = Op.Material;
				V.Secondary = Op.Material;
				V.Blend = 0;
			}
			break;
		}
	}

	/** Octree path of a node: root node index plus one octant digit per level below the root. */
	struct OctreePath
	{
		uint8_t Face = 0;
		int32_t RootX = 0, RootY = 0, RootZ = 0;
		uint8_t Depth = 0;  // levels below the root
		uint64_t Digits = 0; // 3 bits per level, first level in the highest used bits

		static OctreePath FromKey(const ChunkKey& K, int32_t RootLod)
		{
			OctreePath P;
			P.Face = K.Face;
			P.Depth = uint8_t(RootLod - K.Lod);
			P.RootX = int32_t(FloorDiv(K.X, int64_t(1) << P.Depth));
			P.RootY = int32_t(FloorDiv(K.Y, int64_t(1) << P.Depth));
			P.RootZ = int32_t(FloorDiv(K.Z, int64_t(1) << P.Depth));
			for (int32_t L = P.Depth - 1; L >= 0; --L)
			{
				const uint64_t Oct = uint64_t((K.X >> L) & 1) | uint64_t((K.Y >> L) & 1) << 1 | uint64_t((K.Z >> L) & 1) << 2;
				P.Digits = (P.Digits << 3) | Oct;
			}
			return P;
		}

		ChunkKey ToKey(int32_t RootLod) const
		{
			ChunkKey K{Face, uint8_t(RootLod), RootX, RootY, RootZ};
			for (int32_t L = Depth - 1; L >= 0; --L)
			{
				K = K.Child(int32_t((Digits >> (3 * L)) & 7));
			}
			return K;
		}
	};

	class EditStore
	{
	public:
		static constexpr uint32_t FileMagic = 0x4C445641; // "AVDL"
		static constexpr uint32_t FileVersion = 1;

		explicit EditStore(const CubeSphereLattice* InLattice = nullptr, int32_t InBucketLod = 4)
			: Lattice(InLattice), BucketLod(InBucketLod)
		{
		}

		void SetLattice(const CubeSphereLattice* InLattice)
		{
			Lattice = InLattice;
			Reindex();
		}

		int32_t GetBucketLod() const { return BucketLod; }
		const std::vector<EditOp>& Ops() const { return AllOps; }
		uint64_t Epoch() const { return EditEpoch; }

		/** Radial extent touched by any op, for widening the streamed shell. */
		bool GetRadialBounds(double& OutMin, double& OutMax) const
		{
			if (AllOps.empty())
			{
				return false;
			}
			OutMin = MinRadius;
			OutMax = MaxRadius;
			return true;
		}

		/** Append an op. Seq 0 assigns the next sequence number. Returns the stored op. */
		const EditOp& Add(EditOp Op)
		{
			if (Op.Seq == 0)
			{
				Op.Seq = NextSeq;
			}
			NextSeq = (std::max)(NextSeq, Op.Seq + 1);
			// Keep AllOps sorted by Seq (appends are the common case).
			auto It = std::upper_bound(AllOps.begin(), AllOps.end(), Op, [](const EditOp& A, const EditOp& B) { return A.Seq < B.Seq; });
			const bool bAppend = It == AllOps.end();
			It = AllOps.insert(It, Op);
			if (bAppend)
			{
				Index(uint32_t(AllOps.size() - 1));
			}
			else
			{
				Reindex();
			}
			++EditEpoch;
			return *It;
		}

		void Clear()
		{
			AllOps.clear();
			Buckets.clear();
			NodeCounts.clear();
			NextSeq = 1;
			++EditEpoch;
		}

		/**
		 * Ops that can affect any lattice value a chunk's mesher reads (the chunk plus a margin
		 * of two of its own cells, across faces), sorted by Seq.
		 */
		void Gather(const ChunkKey& K, std::vector<EditOp>& Out) const
		{
			Out.clear();
			if (AllOps.empty() || !Lattice)
			{
				return;
			}
			std::unordered_set<uint32_t> Seen;
			const int32_t Level = (std::max)(int32_t(K.Lod), BucketLod);
			const int64_t S = Lattice->ChunkSize(Level);
			const int64_t Margin = 2 * K.Step();
			const int64_t A0 = K.MinA() - Margin, A1 = K.MinA() + K.SizeLod0() + Margin;
			const int64_t B0 = K.MinB() - Margin, B1 = K.MinB() + K.SizeLod0() + Margin;
			const int64_t C0 = K.MinC() - Margin, C1 = K.MinC() + K.SizeLod0() + Margin;
			for (int64_t NX = FloorDiv(A0, S); NX <= FloorDiv(A1, S); ++NX)
			{
				for (int64_t NY = FloorDiv(B0, S); NY <= FloorDiv(B1, S); ++NY)
				{
					for (int64_t NZ = FloorDiv(C0, S); NZ <= FloorDiv(C1, S); ++NZ)
					{
						LatticePoint P;
						if (!Lattice->Resolve(K.Face, NX * S + S / 2, NY * S + S / 2, NZ * S + S / 2, P))
						{
							continue;
						}
						Collect(Lattice->ChunkAt(P.Face, P.A, P.B, P.C, Level), Seen);
					}
				}
			}
			Out.reserve(Seen.size());
			for (uint32_t I : Seen)
			{
				Out.push_back(AllOps[I]);
			}
			std::sort(Out.begin(), Out.end(), [](const EditOp& A, const EditOp& B) { return A.Seq < B.Seq; });
		}

		/** Bucket keys an op is registered in (tests and invalidation). */
		void BucketsOf(const EditOp& Op, std::vector<ChunkKey>& Out) const
		{
			Out.clear();
			if (!Lattice)
			{
				return;
			}
			int32_t Face;
			double A, B, C;
			Lattice->ToLattice(Op.Centre, Face, A, B, C);
			// Local cell size from the chart's Jacobian; 1.25x covers the cube map's distortion
			// across the op's extent.
			const double R = Op.RegionRadius(Lattice->Unit);
			const DVec3 W0 = Lattice->World(Face, A, B, C);
			const double LA = (Lattice->World(Face, A + 1.0, B, C) - W0).Length();
			const double LB = (Lattice->World(Face, A, B + 1.0, C) - W0).Length();
			const double LC = (Lattice->World(Face, A, B, C + 1.0) - W0).Length();
			const double EA = R / LA * 1.25 + 1.0, EB = R / LB * 1.25 + 1.0, EC = R / LC * 1.25 + 1.0;
			const int64_t S = Lattice->ChunkSize(BucketLod);
			std::unordered_set<uint64_t> Keys;
			for (int64_t BX = FloorDiv(int64_t(std::floor(A - EA)), S); BX <= FloorDiv(int64_t(std::floor(A + EA)), S); ++BX)
			{
				for (int64_t BY = FloorDiv(int64_t(std::floor(B - EB)), S); BY <= FloorDiv(int64_t(std::floor(B + EB)), S); ++BY)
				{
					for (int64_t BZ = FloorDiv(int64_t(std::floor(C - EC)), S); BZ <= FloorDiv(int64_t(std::floor(C + EC)), S); ++BZ)
					{
						LatticePoint P;
						if (Lattice->Resolve(Face, BX * S + S / 2, BY * S + S / 2, BZ * S + S / 2, P))
						{
							const ChunkKey K = Lattice->ChunkAt(P.Face, P.A, P.B, P.C, BucketLod);
							if (Keys.insert(K.Pack()).second)
							{
								Out.push_back(K);
							}
						}
					}
				}
			}
		}

		// --- Persistence ---------------------------------------------------------------------

		/**
		 * Serialise the log grouped by home bucket (the bucket containing each op's centre),
		 * each group keyed by (face, octree path). Little-endian, platform independent.
		 */
		void Serialize(std::vector<uint8_t>& Out) const
		{
			Out.clear();
			Put32(Out, FileMagic);
			Put32(Out, FileVersion);
			Put64(Out, NextSeq);
			std::unordered_map<uint64_t, std::vector<uint32_t>> Groups;
			std::vector<uint64_t> Order;
			for (uint32_t I = 0; I < AllOps.size(); ++I)
			{
				const uint64_t Home = Lattice ? Lattice->ChunkAtWorld(AllOps[I].Centre, BucketLod).Pack() : 0;
				auto& G = Groups[Home];
				if (G.empty())
				{
					Order.push_back(Home);
				}
				G.push_back(I);
			}
			std::sort(Order.begin(), Order.end());
			Put32(Out, uint32_t(Order.size()));
			for (uint64_t Home : Order)
			{
				const OctreePath P = OctreePath::FromKey(ChunkKey::Unpack(Home), Lattice ? Lattice->RootLod : BucketLod);
				Out.push_back(P.Face);
				Put32(Out, uint32_t(P.RootX));
				Put32(Out, uint32_t(P.RootY));
				Put32(Out, uint32_t(P.RootZ));
				Out.push_back(P.Depth);
				Put64(Out, P.Digits);
				const auto& G = Groups[Home];
				Put32(Out, uint32_t(G.size()));
				for (uint32_t I : G)
				{
					PutOp(Out, AllOps[I]);
				}
			}
		}

		/** Replace the log with a serialised one. Returns false (and keeps nothing) on bad data. */
		bool Deserialize(const std::vector<uint8_t>& In)
		{
			const uint8_t* P = In.data();
			const uint8_t* End = P + In.size();
			uint32_t Magic = 0, Version = 0, GroupCount = 0;
			uint64_t Next = 0;
			if (!Get32(P, End, Magic) || Magic != FileMagic || !Get32(P, End, Version) || Version != FileVersion ||
				!Get64(P, End, Next) || !Get32(P, End, GroupCount))
			{
				return false;
			}
			std::vector<EditOp> Loaded;
			for (uint32_t G = 0; G < GroupCount; ++G)
			{
				if (End - P < 1 + 12 + 1 + 8)
				{
					return false;
				}
				P += 1 + 12 + 1 + 8; // group key: informative (ops carry their own position)
				uint32_t Count = 0;
				if (!Get32(P, End, Count))
				{
					return false;
				}
				for (uint32_t I = 0; I < Count; ++I)
				{
					EditOp Op;
					if (!GetOp(P, End, Op))
					{
						return false;
					}
					Loaded.push_back(Op);
				}
			}
			std::sort(Loaded.begin(), Loaded.end(), [](const EditOp& A, const EditOp& B) { return A.Seq < B.Seq; });
			AllOps = std::move(Loaded);
			NextSeq = (std::max)(Next, AllOps.empty() ? uint64_t(1) : AllOps.back().Seq + 1);
			Reindex();
			++EditEpoch;
			return true;
		}

	private:
		void Reindex()
		{
			Buckets.clear();
			NodeCounts.clear();
			MinRadius = 1e300;
			MaxRadius = -1e300;
			for (uint32_t I = 0; I < AllOps.size(); ++I)
			{
				Index(I);
			}
		}

		void Index(uint32_t I)
		{
			const EditOp& Op = AllOps[I];
			const double R = Lattice ? Op.RegionRadius(Lattice->Unit) : Op.BoundingRadius();
			const double CR = Op.Centre.Length();
			MinRadius = (std::min)(MinRadius, CR - R);
			MaxRadius = (std::max)(MaxRadius, CR + R);
			if (!Lattice)
			{
				return;
			}
			std::vector<ChunkKey> Keys;
			BucketsOf(Op, Keys);
			for (const ChunkKey& K : Keys)
			{
				Buckets[K.Pack()].push_back(I);
				ChunkKey N = K;
				while (N.Lod < Lattice->RootLod)
				{
					N = N.Parent();
					++NodeCounts[N.Pack()];
				}
			}
		}

		void Collect(const ChunkKey& Node, std::unordered_set<uint32_t>& Seen) const
		{
			if (Node.Lod == BucketLod)
			{
				const auto It = Buckets.find(Node.Pack());
				if (It != Buckets.end())
				{
					Seen.insert(It->second.begin(), It->second.end());
				}
				return;
			}
			if (NodeCounts.find(Node.Pack()) == NodeCounts.end())
			{
				return;
			}
			for (int32_t O = 0; O < 8; ++O)
			{
				Collect(Node.Child(O), Seen);
			}
		}

		static void Put32(std::vector<uint8_t>& O, uint32_t V)
		{
			for (int32_t I = 0; I < 4; ++I) { O.push_back(uint8_t(V >> (8 * I))); }
		}
		static void Put64(std::vector<uint8_t>& O, uint64_t V)
		{
			for (int32_t I = 0; I < 8; ++I) { O.push_back(uint8_t(V >> (8 * I))); }
		}
		static void PutF64(std::vector<uint8_t>& O, double D)
		{
			uint64_t V;
			std::memcpy(&V, &D, 8);
			Put64(O, V);
		}
		static bool Get32(const uint8_t*& P, const uint8_t* End, uint32_t& V)
		{
			if (End - P < 4) { return false; }
			V = 0;
			for (int32_t I = 0; I < 4; ++I) { V |= uint32_t(P[I]) << (8 * I); }
			P += 4;
			return true;
		}
		static bool Get64(const uint8_t*& P, const uint8_t* End, uint64_t& V)
		{
			if (End - P < 8) { return false; }
			V = 0;
			for (int32_t I = 0; I < 8; ++I) { V |= uint64_t(P[I]) << (8 * I); }
			P += 8;
			return true;
		}
		static bool GetF64(const uint8_t*& P, const uint8_t* End, double& D)
		{
			uint64_t V;
			if (!Get64(P, End, V)) { return false; }
			std::memcpy(&D, &V, 8);
			return true;
		}

		static void PutOp(std::vector<uint8_t>& O, const EditOp& Op)
		{
			Put64(O, Op.Seq);
			O.push_back(uint8_t(Op.Shape));
			O.push_back(uint8_t(Op.Mode));
			O.push_back(Op.Material);
			O.push_back(0);
			uint32_t S;
			std::memcpy(&S, &Op.Smooth, 4);
			Put32(O, S);
			PutF64(O, Op.Centre.X); PutF64(O, Op.Centre.Y); PutF64(O, Op.Centre.Z);
			PutF64(O, Op.Rotation.W); PutF64(O, Op.Rotation.X); PutF64(O, Op.Rotation.Y); PutF64(O, Op.Rotation.Z);
			PutF64(O, Op.Extent.X); PutF64(O, Op.Extent.Y); PutF64(O, Op.Extent.Z);
		}

		static bool GetOp(const uint8_t*& P, const uint8_t* End, EditOp& Op)
		{
			if (!Get64(P, End, Op.Seq) || End - P < 4) { return false; }
			if (P[0] > uint8_t(EditShape::Box) || P[1] > uint8_t(EditMode::Paint)) { return false; }
			Op.Shape = EditShape(P[0]);
			Op.Mode = EditMode(P[1]);
			Op.Material = P[2];
			P += 4;
			uint32_t S;
			if (!Get32(P, End, S)) { return false; }
			std::memcpy(&Op.Smooth, &S, 4);
			return GetF64(P, End, Op.Centre.X) && GetF64(P, End, Op.Centre.Y) && GetF64(P, End, Op.Centre.Z) &&
				GetF64(P, End, Op.Rotation.W) && GetF64(P, End, Op.Rotation.X) && GetF64(P, End, Op.Rotation.Y) && GetF64(P, End, Op.Rotation.Z) &&
				GetF64(P, End, Op.Extent.X) && GetF64(P, End, Op.Extent.Y) && GetF64(P, End, Op.Extent.Z);
		}

		const CubeSphereLattice* Lattice = nullptr;
		int32_t BucketLod = 4;
		std::vector<EditOp> AllOps;
		std::unordered_map<uint64_t, std::vector<uint32_t>> Buckets;
		std::unordered_map<uint64_t, uint32_t> NodeCounts;
		uint64_t NextSeq = 1;
		uint64_t EditEpoch = 0;
		double MinRadius = 1e300;
		double MaxRadius = -1e300;
	};
} // namespace AV::Voxel
