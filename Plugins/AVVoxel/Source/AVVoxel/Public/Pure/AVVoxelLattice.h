// Copyright AetherVoxel. All rights reserved.
//
// AVVoxelLattice.h — the cube-sphere voxel lattice that every AVVoxel system indexes into.
//
// Geometry
//   The planet shell is covered by six cube faces. Each face carries a 3D integer lattice
//   (a, b, c): a and b run across the face, c runs radially outward. A lattice point maps to
//   frame-local metres as
//
//       World(face, a, b, c) = normalize(N + tan(thetaA) U + tan(thetaB) V) * r(c)
//       theta(x)  = (x - T/2) * (pi/2) / T          equal-angle cube map, |theta| <= pi/4
//       r(c)      = MeanRadius + (c - RadialZero) * Unit,   RadialZero = 2 RootCells / 3
//
//   where (N, U, V) are the face's signed world axes (U x V = N, so every face chart is
//   right-handed) and T is the number of LOD 0 cells along a face edge.
//
// Resolution
//   Unit is the LOD 0 voxel size measured as arc length at the mean radius, chosen as the
//   largest value <= TargetVoxelSize (0.5 m) for which a face edge is a whole number of root
//   nodes: T = RootsPerFace * 32 * 2^RootLod. A 500 km planet gets RootsPerFace = 3,
//   RootLod = 14, Unit = 0.49934 m, root nodes 262 km wide. Radial spacing equals tangential
//   spacing at the mean radius, so voxels are cubes where the terrain is.
//
// Chunks
//   A chunk at LOD l covers 32^3 cells of size 2^l LOD 0 cells. ChunkKey (face, lod, x, y, z)
//   indexes chunks at their own LOD. Face edges are always chunk boundaries at every LOD.
//
// Cross-face gluing
//   Lattice coordinates just past a face edge ("extended" coordinates of face f) are folded
//   onto the neighbouring face g by a lattice isometry (FaceFold). The fold is exact on
//   integers, so a point on a shared face edge has bit-identical World() from either face.
//   Past two edges at once (diagonally across a cube corner) there is no lattice: three
//   cells, not four, meet along a cube-corner edge.

#pragma once

#include "Pure/AVMath.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>

namespace AV::Voxel
{
	/** Cells per chunk edge. Every chunk has 32^3 cells and 33^3 lattice points. */
	constexpr int32_t ChunkCells = 32;
	constexpr int32_t MaxLod = 20;

	/** Floor division for possibly negative integers. */
	constexpr int64_t FloorDiv(int64_t A, int64_t B)
	{
		const int64_t Q = A / B;
		return (A % B != 0 && ((A < 0) != (B < 0))) ? Q - 1 : Q;
	}

	struct SignedAxis
	{
		int8_t Axis; // 0 = X, 1 = Y, 2 = Z
		int8_t Sign; // +1 or -1
	};

	struct FaceAxes
	{
		SignedAxis N, U, V;
	};

	/** Faces: 0 +X, 1 -X, 2 +Y, 3 -Y, 4 +Z, 5 -Z. U x V = N for every face. */
	constexpr FaceAxes Faces[6] = {
		{{0, +1}, {1, +1}, {2, +1}},
		{{0, -1}, {1, -1}, {2, +1}},
		{{1, +1}, {2, +1}, {0, +1}},
		{{1, -1}, {2, -1}, {0, +1}},
		{{2, +1}, {0, +1}, {1, +1}},
		{{2, -1}, {0, -1}, {1, +1}},
	};

	constexpr int32_t FaceFromAxis(SignedAxis A) { return A.Axis * 2 + (A.Sign > 0 ? 0 : 1); }

	inline double Comp(const DVec3& P, int32_t Axis) { return Axis == 0 ? P.X : (Axis == 1 ? P.Y : P.Z); }
	inline void SetComp(DVec3& P, int32_t Axis, double Value)
	{
		if (Axis == 0) { P.X = Value; }
		else if (Axis == 1) { P.Y = Value; }
		else { P.Z = Value; }
	}
	inline double Dot(const DVec3& P, SignedAxis A) { return A.Sign * Comp(P, A.Axis); }

	/** Identifies one chunk (or octree node) at its own LOD. */
	struct ChunkKey
	{
		uint8_t Face = 0;
		uint8_t Lod = 0;
		int32_t X = 0, Y = 0, Z = 0;

		/** 64-bit packing; numeric order is the canonical chunk order used for edge ownership. */
		uint64_t Pack() const
		{
			return (uint64_t(Face) << 61) | (uint64_t(Lod) << 56) | ((uint64_t(uint32_t(X)) & 0x3FFFFull) << 38) |
				((uint64_t(uint32_t(Y)) & 0x3FFFFull) << 20) | (uint64_t(uint32_t(Z + (1 << 19))) & 0xFFFFFull);
		}

		static ChunkKey Unpack(uint64_t P)
		{
			ChunkKey K;
			K.Face = uint8_t(P >> 61);
			K.Lod = uint8_t((P >> 56) & 0x1F);
			K.X = int32_t((P >> 38) & 0x3FFFF);
			K.Y = int32_t((P >> 20) & 0x3FFFF);
			K.Z = int32_t(P & 0xFFFFF) - (1 << 19);
			return K;
		}

		bool operator==(const ChunkKey& O) const { return Face == O.Face && Lod == O.Lod && X == O.X && Y == O.Y && Z == O.Z; }
		bool operator!=(const ChunkKey& O) const { return !(*this == O); }

		ChunkKey Parent() const
		{
			return {Face, uint8_t(Lod + 1), int32_t(FloorDiv(X, 2)), int32_t(FloorDiv(Y, 2)), int32_t(FloorDiv(Z, 2))};
		}

		ChunkKey Child(int32_t Octant) const
		{
			return {Face, uint8_t(Lod - 1), X * 2 + (Octant & 1), Y * 2 + ((Octant >> 1) & 1), Z * 2 + ((Octant >> 2) & 1)};
		}

		/** LOD 0 lattice coordinate of the chunk's minimum corner. */
		int64_t MinA() const { return int64_t(X) * ChunkCells << Lod; }
		int64_t MinB() const { return int64_t(Y) * ChunkCells << Lod; }
		int64_t MinC() const { return int64_t(Z) * ChunkCells << Lod; }
		int64_t Step() const { return int64_t(1) << Lod; }
		int64_t SizeLod0() const { return int64_t(ChunkCells) << Lod; }
	};

	/** Integer lattice point in LOD 0 units on a specific face. */
	struct LatticePoint
	{
		int32_t Face = 0;
		int64_t A = 0, B = 0, C = 0;
	};

	/**
	 * Affine map from a face's extended (a, b) coordinates to the true coordinates of the face
	 * they land on: (a', b') = M (a, b) + T. M is a signed permutation, so it maps integer
	 * lattice points, cells and LOD grids onto each other exactly.
	 */
	struct FaceFold
	{
		int32_t TargetFace = -1; // -1: no lattice there (diagonally past a cube corner)
		int64_t M00 = 1, M01 = 0, M10 = 0, M11 = 1;
		int64_t T0 = 0, T1 = 0;

		bool IsValid() const { return TargetFace >= 0; }
		bool IsIdentity() const { return M00 == 1 && M11 == 1 && M01 == 0 && M10 == 0 && T0 == 0 && T1 == 0; }

		void Apply(int64_t A, int64_t B, int64_t& OutA, int64_t& OutB) const
		{
			OutA = M00 * A + M01 * B + T0;
			OutB = M10 * A + M11 * B + T1;
		}

		void ApplyD(double A, double B, double& OutA, double& OutB) const
		{
			OutA = double(M00) * A + double(M01) * B + double(T0);
			OutB = double(M10) * A + double(M11) * B + double(T1);
		}

		/** Inverse map (true -> extended). M is orthogonal with entries in {-1,0,1}: M^-1 = M^T. */
		void Invert(int64_t A, int64_t B, int64_t& OutA, int64_t& OutB) const
		{
			const int64_t DA = A - T0, DB = B - T1;
			OutA = M00 * DA + M10 * DB;
			OutB = M01 * DA + M11 * DB;
		}
	};

	class CubeSphereLattice
	{
	public:
		CubeSphereLattice() = default;

		/**
		 * Build the lattice for a planet. TargetVoxelSize is an upper bound on LOD 0 voxel size
		 * at the mean radius; MaxRootsPerFace bounds how many root nodes tile a face edge.
		 */
		explicit CubeSphereLattice(double InMeanRadius, double TargetVoxelSize = 0.5, int32_t MaxRootsPerFace = 8)
		{
			MeanRadius = InMeanRadius;
			const double FaceArc = 0.5 * Pi * MeanRadius;
			const double NeededCells = std::ceil(FaceArc / TargetVoxelSize);
			int64_t BestT = 0;
			for (int32_t N = 1; N <= MaxRootsPerFace; ++N)
			{
				int32_t D = 0;
				while (D < 18 && double(int64_t(N) * ChunkCells << D) < NeededCells)
				{
					++D;
				}
				const int64_t Cand = int64_t(N) * ChunkCells << D;
				if (BestT == 0 || Cand < BestT)
				{
					BestT = Cand;
					RootsPerFace = N;
					RootLod = D;
				}
			}
			FaceCells = BestT;
			HalfCells = FaceCells / 2;
			RootCells = int64_t(ChunkCells) << RootLod;
			Unit = FaceArc / double(FaceCells);
			AngleScale = 0.5 * Pi / double(FaceCells);
		}

		double MeanRadius = 0.0;
		double Unit = 0.0;      // LOD 0 voxel size at the mean radius, metres
		double AngleScale = 0.0; // radians per LOD 0 cell across a face
		int64_t FaceCells = 0;   // T
		int64_t HalfCells = 0;   // T / 2
		int64_t RootCells = 0;   // LOD 0 cells per root node edge
		int32_t RootLod = 0;     // D
		int32_t RootsPerFace = 0;

		/** LOD 0 cells per chunk edge at Lod. */
		int64_t ChunkSize(int32_t Lod) const { return int64_t(ChunkCells) << Lod; }
		/** Chunks per face edge at Lod. */
		int64_t ChunksPerFace(int32_t Lod) const { return FaceCells / ChunkSize(Lod); }
		/** Nominal voxel edge at Lod, metres at the mean radius. */
		double VoxelSize(int32_t Lod) const { return Unit * double(int64_t(1) << Lod); }

		/**
		 * Radial lattice coordinate of the mean radius. 2/3 of a root is 0.101010... in binary,
		 * so at every LOD the mean surface sits a third of the way into a chunk instead of on a
		 * chunk boundary, and a thin shell needs one radial layer of chunks, not two.
		 */
		int64_t RadialZero() const { return (2 * RootCells) / 3; }
		double Radius(double C) const { return MeanRadius + (C - double(RadialZero())) * Unit; }
		double RadialCoord(double R) const { return (R - MeanRadius) / Unit + double(RadialZero()); }

		/** Cube coordinate in [-1, 1] for a face coordinate; exact and odd-symmetric on the lattice. */
		double CubeCoord(double A) const
		{
			const double D = A - double(HalfCells);
			if (D == double(HalfCells)) { return 1.0; }
			if (D == -double(HalfCells)) { return -1.0; }
			const double T = std::tan(std::fabs(D) * AngleScale);
			return D < 0.0 ? -T : T;
		}

		DVec3 Direction(int32_t Face, double A, double B) const { return DirectionCube(Face, CubeCoord(A), CubeCoord(B)); }

		/** Direction() from precomputed CubeCoord(A), CubeCoord(B): the same bits, no tan. */
		DVec3 DirectionCube(int32_t Face, double CU, double CV) const
		{
			const FaceAxes& F = Faces[Face];
			DVec3 P;
			SetComp(P, F.N.Axis, double(F.N.Sign));
			SetComp(P, F.U.Axis, F.U.Sign * CU);
			SetComp(P, F.V.Axis, F.V.Sign * CV);
			const double L = std::sqrt(P.X * P.X + P.Y * P.Y + P.Z * P.Z);
			// "+ 0.0" turns -0.0 into +0.0 so equal points are equal bit for bit.
			return {P.X / L + 0.0, P.Y / L + 0.0, P.Z / L + 0.0};
		}

		/** Frame-local metres of a lattice position given in a face's true coordinates. */
		DVec3 World(int32_t Face, double A, double B, double C) const
		{
			const DVec3 D = Direction(Face, A, B);
			const double R = Radius(C);
			return {D.X * R, D.Y * R, D.Z * R};
		}

		DVec3 World(const LatticePoint& P) const { return World(P.Face, double(P.A), double(P.B), double(P.C)); }

		/** Inverse of World(): the face whose pyramid contains P and P's coordinates on it. */
		void ToLattice(const DVec3& P, int32_t& OutFace, double& OutA, double& OutB, double& OutC) const
		{
			const double AX = std::fabs(P.X), AY = std::fabs(P.Y), AZ = std::fabs(P.Z);
			SignedAxis N;
			if (AX >= AY && AX >= AZ) { N = {0, int8_t(P.X >= 0 ? 1 : -1)}; }
			else if (AY >= AZ) { N = {1, int8_t(P.Y >= 0 ? 1 : -1)}; }
			else { N = {2, int8_t(P.Z >= 0 ? 1 : -1)}; }
			OutFace = FaceFromAxis(N);
			const FaceAxes& F = Faces[OutFace];
			const double PN = Dot(P, F.N);
			OutA = std::atan(Dot(P, F.U) / PN) / AngleScale + double(HalfCells);
			OutB = std::atan(Dot(P, F.V) / PN) / AngleScale + double(HalfCells);
			OutC = RadialCoord(P.Length());
		}

		/**
		 * Fold for the region of face `Face`'s extended coordinates that (A, B) lies in. Points
		 * inside the face (edges included) get the identity; points past one edge get the
		 * isometry onto the neighbouring face; points past two edges get an invalid fold.
		 * The fold is constant over each region, so it can be computed once per region.
		 */
		FaceFold FoldFor(int32_t Face, double A, double B) const
		{
			const double TT = double(FaceCells);
			const bool bUOut = A < 0.0 || A > TT;
			const bool bVOut = B < 0.0 || B > TT;
			FaceFold Fold;
			if (bUOut && bVOut)
			{
				Fold.TargetFace = -1;
				return Fold;
			}
			if (!bUOut && !bVOut)
			{
				Fold.TargetFace = Face;
				return Fold;
			}
			// Fit the affine map from three integer probe points inside the same region.
			const int64_t PA = bUOut ? (A < 0.0 ? -1 : FaceCells + 1) : HalfCells;
			const int64_t PB = bVOut ? (B < 0.0 ? -1 : FaceCells + 1) : HalfCells;
			const int64_t DA = bUOut ? (A < 0.0 ? -1 : 1) : 1; // step that stays inside the region
			const int64_t DB = bVOut ? (B < 0.0 ? -1 : 1) : 1;
			int32_t G0, G1, G2;
			int64_t A0, B0, A1, B1, A2, B2;
			FoldPointInt(Face, PA, PB, G0, A0, B0);
			FoldPointInt(Face, PA + DA, PB, G1, A1, B1);
			FoldPointInt(Face, PA, PB + DB, G2, A2, B2);
			Fold.TargetFace = G0;
			Fold.M00 = (A1 - A0) / DA;
			Fold.M10 = (B1 - B0) / DA;
			Fold.M01 = (A2 - A0) / DB;
			Fold.M11 = (B2 - B0) / DB;
			Fold.T0 = A0 - Fold.M00 * PA - Fold.M01 * PB;
			Fold.T1 = B0 - Fold.M10 * PA - Fold.M11 * PB;
			(void)G1;
			(void)G2;
			return Fold;
		}

		/** Fold an extended integer point; returns false diagonally past a cube corner. */
		bool Resolve(int32_t Face, int64_t A, int64_t B, int64_t C, LatticePoint& Out) const
		{
			const FaceFold F = FoldFor(Face, double(A), double(B));
			if (!F.IsValid())
			{
				return false;
			}
			Out.Face = F.TargetFace;
			F.Apply(A, B, Out.A, Out.B);
			Out.C = C;
			return true;
		}

		/** Chunk containing a LOD 0 lattice cell (true coordinates) at Lod. */
		ChunkKey ChunkAt(int32_t Face, int64_t A, int64_t B, int64_t C, int32_t Lod) const
		{
			const int64_t S = ChunkSize(Lod);
			return {uint8_t(Face), uint8_t(Lod), int32_t(FloorDiv(A, S)), int32_t(FloorDiv(B, S)), int32_t(FloorDiv(C, S))};
		}

		/** Radial range in metres of a chunk. */
		void RadialRange(const ChunkKey& K, double& OutMin, double& OutMax) const
		{
			OutMin = Radius(double(K.MinC()));
			OutMax = Radius(double(K.MinC() + K.SizeLod0()));
		}

		/** Conservative bounding sphere of a chunk in frame-local metres. */
		void Bounds(const ChunkKey& K, DVec3& OutCentre, double& OutRadius) const
		{
			const double A0 = double(K.MinA()), B0 = double(K.MinB()), C0 = double(K.MinC());
			const double S = double(K.SizeLod0());
			OutCentre = World(K.Face, A0 + 0.5 * S, B0 + 0.5 * S, C0 + 0.5 * S);
			// The 50 probes share 5 + 5 tangent-plane coordinates: 10 tan() instead of 100 (the
			// selection worker evaluates this for every node it visits). Same bits as World().
			double CA[5], CB[5];
			for (int32_t I = 0; I <= 4; ++I)
			{
				CA[I] = CubeCoord(A0 + 0.25 * S * I);
				CB[I] = CubeCoord(B0 + 0.25 * S * I);
			}
			const double Rad[2] = {Radius(C0), Radius(C0 + S)};
			double R2 = 0.0;
			for (int32_t I = 0; I <= 4; ++I)
			{
				for (int32_t J = 0; J <= 4; ++J)
				{
					const DVec3 D = DirectionCube(K.Face, CA[I], CB[J]);
					for (int32_t L = 0; L <= 1; ++L)
					{
						const DVec3 P{D.X * Rad[L], D.Y * Rad[L], D.Z * Rad[L]};
						R2 = (std::max)(R2, (P - OutCentre).LengthSquared());
					}
				}
			}
			// Sagitta of the arc between probe points (quarter chunk) plus a small slack.
			const double Arc = 0.25 * S * AngleScale;
			const double Rmax = Radius(C0 + S);
			OutRadius = std::sqrt(R2) + Rmax * (1.0 - std::cos(0.5 * Arc)) + 1e-3 * S * Unit;
		}

		/** Chunk containing a frame-local position at Lod. */
		ChunkKey ChunkAtWorld(const DVec3& P, int32_t Lod) const
		{
			int32_t Face;
			double A, B, C;
			ToLattice(P, Face, A, B, C);
			const int64_t Max = FaceCells - 1;
			const int64_t IA = std::clamp<int64_t>(int64_t(std::floor(A)), 0, Max);
			const int64_t IB = std::clamp<int64_t>(int64_t(std::floor(B)), 0, Max);
			return ChunkAt(Face, IA, IB, int64_t(std::floor(C)), Lod);
		}

	private:
		/**
		 * Fold one integer point that lies past exactly one edge, using the cube-surface rule:
		 * with H = T/2 the cube point is Q = H N + (a - H) U + (b - H) V. A point an excess e past
		 * the U edge lands on the face whose normal is +-U, at depth e from the shared edge, so
		 * its U component becomes +-H and its N component becomes H - e.
		 */
		void FoldPointInt(int32_t Face, int64_t A, int64_t B, int32_t& OutFace, int64_t& OutA, int64_t& OutB) const
		{
			const FaceAxes& F = Faces[Face];
			const int64_t H = HalfCells;
			int64_t Q[3] = {0, 0, 0};
			Q[F.N.Axis] += F.N.Sign * H;
			Q[F.U.Axis] += F.U.Sign * (A - H);
			Q[F.V.Axis] += F.V.Sign * (B - H);
			SignedAxis G;
			if (A < 0 || A > FaceCells)
			{
				const bool bNeg = A < 0;
				const int64_t Excess = bNeg ? -A : A - FaceCells;
				G = {F.U.Axis, int8_t(bNeg ? -F.U.Sign : F.U.Sign)};
				Q[G.Axis] = G.Sign * H;
				Q[F.N.Axis] = F.N.Sign * (H - Excess);
			}
			else
			{
				const bool bNeg = B < 0;
				const int64_t Excess = bNeg ? -B : B - FaceCells;
				G = {F.V.Axis, int8_t(bNeg ? -F.V.Sign : F.V.Sign)};
				Q[G.Axis] = G.Sign * H;
				Q[F.N.Axis] = F.N.Sign * (H - Excess);
			}
			OutFace = FaceFromAxis(G);
			const FaceAxes& GA = Faces[OutFace];
			OutA = GA.U.Sign * Q[GA.U.Axis] + H;
			OutB = GA.V.Sign * Q[GA.V.Axis] + H;
		}
	};
} // namespace AV::Voxel
