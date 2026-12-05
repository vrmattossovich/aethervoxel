// Copyright AetherVoxel. All rights reserved.
//
// AVVoxelTestCases.h — WS1 acceptance tests for the engine-independent voxel core.
//
// Run by two harnesses, like the AVCore cases:
//   * Plugins/AVVoxel/Tests (plain C++, CI on g++, clang and MSVC)
//   * AetherVoxel.Voxel.* automation tests in the editor (Private/Tests)
//
// The central property is watertightness: every chunk mesh is generated independently, yet
// their union over a whole planet (uniform LOD, mixed LOD, across cube faces and corners,
// with edits) must be a closed surface with consistent orientation. Checked by welding all
// vertices by exact position and requiring every directed edge to have exactly one twin.

#pragma once

#include "Pure/Tests/AVCoreTestCases.h"
#include "Pure/AVVoxelLattice.h"
#include "Pure/AVVoxelField.h"
#include "Pure/AVVoxelEdits.h"
#include "Pure/AVVoxelOctree.h"
#include "Pure/AVSurfaceNets.h"

#include <chrono>
#include <cstdio>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <map>
#include <unordered_map>
#include <vector>

namespace AV::Voxel::Tests
{
	using AV::Tests::Reporter;

	inline bool BitEqual(const DVec3& A, const DVec3& B) { return std::memcmp(&A, &B, sizeof(DVec3)) == 0; }

	struct WeldReport
	{
		size_t Triangles = 0;
		size_t Vertices = 0;
		size_t Degenerate = 0;
		size_t UnmatchedEdges = 0; // directed edges without exactly one reverse twin
		size_t InwardTriangles = 0; // facing the planet centre (sphere tests only)
		int64_t Euler = 0;
		int32_t MissingCells = 0;
		int32_t SeamPolygons = 0;
	};

	/** Weld meshes by exact frame-local position and check closure and orientation. */
	inline WeldReport Weld(const std::vector<ChunkMesh>& Meshes)
	{
		struct PosKey
		{
			uint64_t X, Y, Z;
			bool operator<(const PosKey& O) const { return X != O.X ? X < O.X : (Y != O.Y ? Y < O.Y : Z < O.Z); }
		};
		auto Bits = [](double D) { uint64_t V; std::memcpy(&V, &D, 8); return V; };
		std::map<PosKey, uint32_t> Ids;
		std::unordered_map<uint64_t, int32_t> Directed;
		WeldReport R;
		std::vector<uint32_t> Map;
		for (const ChunkMesh& M : Meshes)
		{
			R.MissingCells += M.MissingCells;
			R.SeamPolygons += M.SeamPolygons;
			Map.resize(M.Positions.size());
			for (size_t I = 0; I < M.Positions.size(); ++I)
			{
				const DVec3& P = M.Positions[I];
				const PosKey K{Bits(P.X), Bits(P.Y), Bits(P.Z)};
				auto It = Ids.find(K);
				if (It == Ids.end())
				{
					It = Ids.emplace(K, uint32_t(Ids.size())).first;
				}
				Map[I] = It->second;
			}
			for (size_t T = 0; T + 2 < M.Indices.size(); T += 3)
			{
				const uint32_t A = Map[M.Indices[T]], B = Map[M.Indices[T + 1]], C = Map[M.Indices[T + 2]];
				++R.Triangles;
				if (A == B || B == C || C == A)
				{
					++R.Degenerate;
					continue;
				}
				++Directed[uint64_t(A) << 32 | B];
				++Directed[uint64_t(B) << 32 | C];
				++Directed[uint64_t(C) << 32 | A];
				const DVec3& PA = M.Positions[M.Indices[T]];
				const DVec3 N = Cross(M.Positions[M.Indices[T + 1]] - PA, M.Positions[M.Indices[T + 2]] - PA);
				if (AV::Dot(N, PA) < 0.0)
				{
					++R.InwardTriangles;
				}
			}
		}
		size_t UndirectedEdges = 0;
		for (const auto& E : Directed)
		{
			const uint64_t Rev = (E.first << 32) | (E.first >> 32);
			const auto It = Directed.find(Rev);
			const int32_t Twin = It == Directed.end() ? 0 : It->second;
			if (Twin != E.second)
			{
				R.UnmatchedEdges += size_t(E.second);
			}
			if (E.first < Rev || It == Directed.end())
			{
				UndirectedEdges += size_t(E.second);
			}
		}
		R.Vertices = Ids.size();
		R.Euler = int64_t(R.Vertices) - int64_t(UndirectedEdges) + int64_t(R.Triangles - R.Degenerate);
		return R;
	}

	inline void MeshAll(const CubeSphereLattice& L, const VoxelOctree& Tree, const DensityFunction& Density, const EditStore* Edits, std::vector<ChunkMesh>& Out)
	{
		SurfaceNetsMesher Mesher;
		std::vector<uint64_t> Keys(Tree.LeafSet().begin(), Tree.LeafSet().end());
		std::sort(Keys.begin(), Keys.end());
		Out.clear();
		Out.reserve(Keys.size());
		std::vector<EditOp> Ops;
		for (uint64_t Packed : Keys)
		{
			MeshRequest Req;
			Req.Lattice = &L;
			Req.Key = ChunkKey::Unpack(Packed);
			Req.Ring = Tree.BuildRing(Req.Key);
			Req.Density = &Density;
			if (Edits)
			{
				Edits->Gather(Req.Key, Ops);
				Req.Ops = &Ops;
			}
			Out.emplace_back();
			Mesher.Mesh(Req, Out.back());
		}
	}

	inline void ReportClosed(Reporter& R, const char* Name, const WeldReport& W, bool bCheckOrientation)
	{
		char Buf[256];
		std::snprintf(Buf, sizeof(Buf), "%s: mesh is non-empty (%zu tris, %zu verts)", Name, W.Triangles, W.Vertices);
		R.True(Buf, W.Triangles > 100);
		std::snprintf(Buf, sizeof(Buf), "%s: closed, every directed edge has one twin", Name);
		R.Near(Buf, double(W.UnmatchedEdges), 0.0);
		std::snprintf(Buf, sizeof(Buf), "%s: no seam polygon misses a cell vertex", Name);
		R.Near(Buf, double(W.MissingCells), 0.0);
		std::snprintf(Buf, sizeof(Buf), "%s: no degenerate triangles after welding", Name);
		R.Near(Buf, double(W.Degenerate), 0.0);
		if (bCheckOrientation)
		{
			std::snprintf(Buf, sizeof(Buf), "%s: all triangles face outward", Name);
			R.Near(Buf, double(W.InwardTriangles), 0.0);
			std::snprintf(Buf, sizeof(Buf), "%s: Euler characteristic of a sphere (V - E + F = 2)", Name);
			R.Near(Buf, std::fabs(double(W.Euler - 2)), 0.0);
		}
	}

	// --- Lattice ---------------------------------------------------------------------------------

	inline void LatticeResolution(Reporter& R)
	{
		const CubeSphereLattice L(500000.0);
		R.True("Lattice: 500 km planet tiles each face with 3 x 3 roots at LOD 14", L.RootsPerFace == 3 && L.RootLod == 14);
		R.True("Lattice: LOD 0 voxel is <= 0.5 m and > 0.49 m", L.Unit <= 0.5 && L.Unit > 0.49);
		R.True("Lattice: face edge = RootsPerFace * 32 * 2^RootLod", L.FaceCells == int64_t(L.RootsPerFace) * ChunkCells << L.RootLod);
		const DVec3 P = L.World(4, double(L.HalfCells), double(L.HalfCells), double(L.RadialZero()));
		R.Near("Lattice: face centre at mean radius sits on the +Z pole", std::fabs(P.Z - 500000.0) + std::fabs(P.X) + std::fabs(P.Y), 1e-6);
		const DVec3 Q = L.World(4, double(L.HalfCells + 1), double(L.HalfCells), double(L.RadialZero()));
		R.Near("Lattice: tangential cell at the face centre equals Unit", std::fabs((Q - P).Length() - L.Unit), 1e-6);
		const DVec3 Up = L.World(4, double(L.HalfCells), double(L.HalfCells), double(L.RadialZero() + 1));
		R.Near("Lattice: radial cell equals Unit", std::fabs((Up - P).Length() - L.Unit), 1e-9);
	}

	inline void ChunkKeys(Reporter& R)
	{
		bool bOk = true;
		const ChunkKey Keys[] = {{0, 0, 0, 0, 0}, {5, 14, 2, 1, -3}, {3, 0, 196607, 131072, 32767}, {2, 7, 12, 99, -40000}};
		for (const ChunkKey& K : Keys)
		{
			bOk &= ChunkKey::Unpack(K.Pack()) == K;
			for (int32_t O = 0; O < 8 && K.Lod > 0; ++O)
			{
				bOk &= K.Child(O).Parent() == K;
			}
		}
		R.True("ChunkKey: pack/unpack and parent/child round trip", bOk);
		const CubeSphereLattice L(500000.0);
		bool bPath = true;
		for (const ChunkKey& K : {ChunkKey{1, 4, 4000, 9000, 1500}, ChunkKey{4, 14, 2, 0, 0}, ChunkKey{2, 0, 65535, 3, 8191}})
		{
			bPath &= OctreePath::FromKey(K, L.RootLod).ToKey(L.RootLod) == K;
		}
		R.True("ChunkKey: octree path (persistence key) round trip", bPath);
	}

	inline void FaceGluing(Reporter& R)
	{
		const CubeSphereLattice L(500000.0);
		const int64_t T = L.FaceCells;
		bool bEdgeExact = true, bInvolution = true, bAdjacent = true, bTargets = true;
		for (int32_t F = 0; F < 6; ++F)
		{
			const int64_t Probes[4][2] = {{T + 1, T / 3}, {-1, T / 3}, {T / 5, T + 1}, {T / 5, -1}};
			for (const auto& Pr : Probes)
			{
				const FaceFold Fold = L.FoldFor(F, double(Pr[0]), double(Pr[1]));
				bTargets &= Fold.IsValid() && Fold.TargetFace != F;
				for (int64_t Along : {int64_t(0), T / 7, T / 2, T - 1, T})
				{
					// A point on the shared edge, seen from both faces.
					int64_t A = Pr[0] > T ? T : (Pr[0] < 0 ? 0 : Along);
					int64_t B = Pr[1] > T ? T : (Pr[1] < 0 ? 0 : Along);
					int64_t GA, GB;
					Fold.Apply(A, B, GA, GB);
					const double C = double(L.RadialZero() + 17);
					bEdgeExact &= BitEqual(L.World(F, double(A), double(B), C), L.World(Fold.TargetFace, double(GA), double(GB), C));
					// One cell past the edge lands one cell inside the neighbour.
					const int64_t PA = Pr[0] > T ? T + 1 : (Pr[0] < 0 ? -1 : A);
					const int64_t PB = Pr[1] > T ? T + 1 : (Pr[1] < 0 ? -1 : B);
					int64_t QA, QB;
					Fold.Apply(PA, PB, QA, QB);
					const double Step = (L.World(F, double(A), double(B), C) - L.World(Fold.TargetFace, double(QA), double(QB), C)).Length();
					bAdjacent &= Step > 0.4 * L.Unit && Step < 1.6 * L.Unit;
					// Folding back from the neighbour returns to the original face.
					const FaceFold Back = L.FoldFor(Fold.TargetFace, double(2 * GA - QA), double(2 * GB - QB));
					int64_t RA, RB;
					Back.Apply(2 * GA - QA, 2 * GB - QB, RA, RB);
					bInvolution &= Back.TargetFace == F && RA == 2 * A - PA && RB == 2 * B - PB;
				}
			}
			bTargets &= !L.FoldFor(F, -1.0, -1.0).IsValid() && !L.FoldFor(F, double(T + 1), -1.0).IsValid();
		}
		R.True("Faces: each edge folds onto another face; past a corner there is no lattice", bTargets);
		R.True("Faces: shared edge points are bit-identical from both faces", bEdgeExact);
		R.True("Faces: one cell past an edge is one cell from it on the neighbour", bAdjacent);
		R.True("Faces: folding there and back is the identity", bInvolution);

		bool bInverse = true;
		for (const DVec3& Dir : {DVec3{1, 0.2, -0.3}, DVec3{-0.4, 1, 0.9}, DVec3{0.57, 0.57, 0.58}, DVec3{-1, -0.99, 0.2}, DVec3{0.1, -0.3, -1}})
		{
			const DVec3 P = Dir.Normalized() * 500123.25;
			int32_t F;
			double A, B, C;
			L.ToLattice(P, F, A, B, C);
			bInverse &= (L.World(F, A, B, C) - P).Length() < 1e-6;
		}
		R.True("Faces: ToLattice inverts World to < 1 um", bInverse);
	}

	inline void Codec(Reporter& R)
	{
		std::vector<QSample> G(SurfaceNetsMesher::GridCount);
		for (size_t I = 0; I < G.size(); ++I)
		{
			G[I].Q = int16_t(I < G.size() / 2 ? -QuantMax : (I % 97 == 0 ? int(I % 300) - 150 : QuantMax));
			G[I].Material = uint8_t(I < G.size() / 2 ? 2 : 1);
		}
		std::vector<uint8_t> Bytes;
		GridCodec::Encode(G, Bytes);
		std::vector<QSample> Back;
		const bool bOk = GridCodec::Decode(Bytes, G.size(), Back) && Back == G;
		R.True("Codec: RLE grid round trip is exact", bOk);
		R.True("Codec: a half-solid grid compresses > 20x", Bytes.size() * 20 < G.size() * 5);
		std::vector<QSample> Uniform(SurfaceNetsMesher::GridCount);
		GridCodec::Encode(Uniform, Bytes);
		R.True("Codec: a uniform grid is a single 8-byte run", Bytes.size() <= 8);
	}

	// --- Octree --------------------------------------------------------------------------------

	inline void Selection(Reporter& R)
	{
		const CubeSphereLattice L(500000.0);
		SelectionSettings S;
		S.ShellMin = 500000.0 - 2.0;
		S.ShellMax = 500000.0 + 2.0;
		S.MaxNewNodes = 1 << 30;
		StreamingFocus F;
		F.Position = DVec3{0.3, 0.2, 1.0}.Normalized() * 500002.0;
		VoxelOctree Empty(&L), A(&L), B(&L);
		auto Never = [](const ChunkKey&) { return false; };
		const SelectionStats SA = A.Select(Empty, {F}, S, Never);
		B.Select(Empty, {F}, S, Never);
		R.True("Octree: selection is deterministic", A.LeafSet() == B.LeafSet());
		R.True("Octree: selected leaf set is 2:1 balanced", A.IsBalanced());
		const ChunkKey Under = L.ChunkAtWorld(F.Position, 0);
		R.True("Octree: the chunk under the focus is at LOD 0", A.IsLeaf(Under) || A.IsLeaf(L.ChunkAtWorld(F.Position * (1.0 - 1e-5), 0)));
		char Buf[160];
		std::snprintf(Buf, sizeof(Buf), "Octree: 500 km planet, focus 2 m up -> %d leaves (< 6000)", SA.Leaves);
		R.True(Buf, SA.Leaves > 100 && SA.Leaves < 6000);

		// Budget: a limited update never asks for more than its budget of new chunks.
		SelectionSettings Limited = S;
		Limited.MaxNewNodes = 64;
		VoxelOctree C(&L);
		const SelectionStats SC = C.Select(Empty, {F}, Limited, Never);
		R.True("Octree: a budget-limited update stays within budget and is balanced", SC.bBudgetLimited && SC.NewNodes <= 64 && C.IsBalanced());

		// Hysteresis: re-selecting from the result with an unchanged focus is stable.
		VoxelOctree D(&L);
		auto All = [](const ChunkKey&) { return true; };
		D.Select(A, {F}, S, All);
		R.True("Octree: unchanged focus reselects the same leaves (hysteresis)", D.LeafSet() == A.LeafSet());

		// Converges: repeated budget-limited updates reach the unlimited target.
		VoxelOctree Prev(&L), Cur(&L);
		Prev.Select(Empty, {F}, Limited, Never);
		for (int32_t I = 0; I < 200; ++I)
		{
			Cur.Select(Prev, {F}, Limited, [&](const ChunkKey& K) { return Prev.IsLeaf(K); });
			if (Cur.LeafSet() == Prev.LeafSet())
			{
				break;
			}
			std::swap(Cur, Prev);
		}
		R.True("Octree: budget-limited updates converge to the full selection", Prev.LeafSet() == A.LeafSet() || Cur.LeafSet() == A.LeafSet());
	}

	// --- Watertightness ---------------------------------------------------------------------------

	inline SphereDensityFunction SmallSphere(double Radius, double Bumps)
	{
		SphereDensityFunction D;
		D.Model.Radius = Radius;
		D.Model.BumpAmplitude = Bumps;
		D.Model.BumpCellSize = 3.0;
		D.Seed = 0xC0FFEEull;
		return D;
	}

	inline void UniformLodClosed(Reporter& R)
	{
		const CubeSphereLattice L(60.0, 1.0, 1);
		const SphereDensityFunction D = SmallSphere(60.0, 0.0);
		for (int32_t Lod : {0, 2})
		{
			VoxelOctree Tree(&L);
			Tree.SetShell(59.0, 61.0);
			std::vector<ChunkKey> Leaves;
			const int64_t N = L.ChunksPerFace(Lod);
			const int64_t Z0 = FloorDiv(int64_t(L.RadialCoord(40.0)), L.ChunkSize(Lod)), Z1 = FloorDiv(int64_t(L.RadialCoord(80.0)), L.ChunkSize(Lod));
			for (int32_t F = 0; F < 6; ++F)
				for (int64_t X = 0; X < N; ++X)
					for (int64_t Y = 0; Y < N; ++Y)
						for (int64_t Z = Z0; Z <= Z1; ++Z)
						{
							const ChunkKey K{uint8_t(F), uint8_t(Lod), int32_t(X), int32_t(Y), int32_t(Z)};
							if (Tree.IntersectsShell(K))
							{
								Leaves.push_back(K);
							}
						}
			Tree.SetLeaves(Leaves);
			std::vector<ChunkMesh> Meshes;
			MeshAll(L, Tree, D, nullptr, Meshes);
			ReportClosed(R, Lod == 0 ? "Uniform LOD 0 sphere" : "Uniform LOD 2 sphere", Weld(Meshes), true);
		}
	}

	inline void MixedLodClosed(Reporter& R, double Bumps, const char* Name)
	{
		const CubeSphereLattice L(120.0, 1.0, 1);
		const SphereDensityFunction D = SmallSphere(120.0, Bumps);
		SelectionSettings S;
		S.ShellMin = 120.0 - Bumps;
		S.ShellMax = 120.0 + Bumps;
		S.PixelError = 4.0;
		S.ViewScale = 40.0;
		S.MaxNewNodes = 1 << 30;
		// Foci on a cube corner, a face edge and a face centre: seams across faces and LODs.
		std::vector<StreamingFocus> Foci(3);
		Foci[0].Position = DVec3{1, 1, 1}.Normalized() * 121.0;
		Foci[1].Position = DVec3{1, -1, 0.1}.Normalized() * 121.0;
		Foci[2].Position = DVec3{-0.1, 0.05, -1}.Normalized() * 121.0;
		VoxelOctree Empty(&L), Tree(&L);
		Tree.Select(Empty, Foci, S, [](const ChunkKey&) { return false; });
		int32_t MinLod = 99, MaxLodSeen = -1;
		for (uint64_t P : Tree.LeafSet())
		{
			MinLod = (std::min)(MinLod, int32_t(ChunkKey::Unpack(P).Lod));
			MaxLodSeen = (std::max)(MaxLodSeen, int32_t(ChunkKey::Unpack(P).Lod));
		}
		char Buf[200];
		std::snprintf(Buf, sizeof(Buf), "%s: leaf set spans LOD %d..%d and is balanced", Name, MinLod, MaxLodSeen);
		R.True(Buf, MinLod == 0 && MaxLodSeen >= 2 && Tree.IsBalanced());
		std::vector<ChunkMesh> Meshes;
		MeshAll(L, Tree, D, nullptr, Meshes);
		const WeldReport W = Weld(Meshes);
		std::snprintf(Buf, sizeof(Buf), "%s: seam polygons generated (%d)", Name, W.SeamPolygons);
		R.True(Buf, W.SeamPolygons > 0);
		ReportClosed(R, Name, W, Bumps == 0.0);
	}

	inline void EditsClosedAndPersistent(Reporter& R)
	{
		const CubeSphereLattice L(120.0, 1.0, 1);
		const SphereDensityFunction D = SmallSphere(120.0, 0.0);
		EditStore Edits(&L, 1);
		EditOp Dig;
		Dig.Mode = EditMode::Subtract;
		Dig.Centre = DVec3{1, 1, 1}.Normalized() * 120.0; // a cube corner: folds across 3 faces
		Dig.Extent = {6.0, 0, 0};
		Edits.Add(Dig);
		EditOp Build;
		Build.Mode = EditMode::Add;
		Build.Shape = EditShape::Box;
		Build.Material = 7;
		Build.Smooth = 0.5f;
		Build.Centre = DVec3{0, 0.3, 1}.Normalized() * 121.0;
		Build.Rotation = DQuat::FromAxisAngle({0.2, 1, 0.1}, 0.6);
		Build.Extent = {3.0, 2.0, 4.0};
		Edits.Add(Build);
		EditOp Tiny = Dig; // below half a voxel at coarse LODs: skipped there
		Tiny.Centre = DVec3{-1, 0.2, 0.1}.Normalized() * 120.0;
		Tiny.Extent = {0.4, 0, 0};
		Edits.Add(Tiny);

		double Rmin = 0.0, Rmax = 0.0;
		Edits.GetRadialBounds(Rmin, Rmax);
		SelectionSettings S;
		S.ShellMin = (std::min)(119.0, Rmin);
		S.ShellMax = (std::max)(121.0, Rmax);
		S.PixelError = 4.0;
		S.ViewScale = 40.0;
		S.MaxNewNodes = 1 << 30;
		std::vector<StreamingFocus> Foci(2);
		Foci[0].Position = Dig.Centre * 1.02;
		Foci[1].Position = Build.Centre * 1.05;
		VoxelOctree Empty(&L), Tree(&L);
		Tree.Select(Empty, Foci, S, [](const ChunkKey&) { return false; });
		std::vector<ChunkMesh> Meshes;
		MeshAll(L, Tree, D, &Edits, Meshes);
		const WeldReport W = Weld(Meshes);
		ReportClosed(R, "Edits (corner dig, smooth box, tiny dig)", W, false);

		bool bHole = false, bBuilt = false;
		for (const ChunkMesh& M : Meshes)
		{
			for (const DVec3& P : M.Positions)
			{
				bHole |= (P - Dig.Centre).Length() < 6.3 && P.Length() < 117.0;
				bBuilt |= P.Length() > 122.5;
			}
		}
		R.True("Edits: the dig opens a crater below the surface at the cube corner", bHole);
		R.True("Edits: the added box rises above the surface", bBuilt);

		std::vector<uint8_t> Bytes, Again;
		Edits.Serialize(Bytes);
		EditStore Loaded(&L, 1);
		const bool bLoaded = Loaded.Deserialize(Bytes);
		Loaded.Serialize(Again);
		R.True("Edits: op log save -> load -> save is byte-identical", bLoaded && Bytes == Again);
		std::vector<ChunkMesh> Reloaded;
		MeshAll(L, Tree, D, &Loaded, Reloaded);
		bool bSame = Reloaded.size() == Meshes.size();
		for (size_t I = 0; bSame && I < Meshes.size(); ++I)
		{
			bSame &= Reloaded[I].Positions.size() == Meshes[I].Positions.size() && Reloaded[I].Indices == Meshes[I].Indices;
			for (size_t J = 0; bSame && J < Meshes[I].Positions.size(); ++J)
			{
				bSame &= BitEqual(Reloaded[I].Positions[J], Meshes[I].Positions[J]);
			}
		}
		R.True("Edits: terrain rebuilt from the loaded log is bit-identical", bSame);
		std::vector<uint8_t> Corrupt = Bytes;
		Corrupt[0] ^= 0xFF;
		EditStore Bad(&L, 1);
		R.True("Edits: a corrupt file is rejected", !Bad.Deserialize(Corrupt) && Bad.Ops().empty());
		Corrupt = Bytes;
		Corrupt.resize(Corrupt.size() - 5);
		R.True("Edits: a truncated file is rejected", !Bad.Deserialize(Corrupt));
	}

	/**
	 * Randomised seam stress: rough terrain, random foci (cube corners included by chance),
	 * random digs and builds. Each seed is a different leaf set and edit log.
	 */
	inline void RandomisedClosed(Reporter& R)
	{
		const CubeSphereLattice L(90.0, 1.0, 1);
		SphereDensityFunction D = SmallSphere(90.0, 1.2);
		D.Model.BumpCellSize = 2.0;
		size_t Unmatched = 0, Degenerate = 0;
		int32_t Missing = 0, Seams = 0;
		for (uint64_t Seed = 1; Seed <= 6; ++Seed)
		{
			uint64_t H = Mix64(Seed * 7919);
			auto Rand = [&H]() { H = Mix64(H); return HashToUnit(H) * 2.0 - 1.0; };
			EditStore Edits(&L, 1);
			for (int32_t I = 0; I < 6; ++I)
			{
				EditOp Op;
				Op.Mode = I % 3 == 0 ? EditMode::Add : EditMode::Subtract;
				Op.Shape = I % 2 ? EditShape::Box : EditShape::Sphere;
				Op.Centre = DVec3{Rand(), Rand(), Rand()}.Normalized() * (90.0 + Rand() * 2.0);
				Op.Rotation = DQuat::FromAxisAngle({Rand(), Rand(), 1.0}, Rand() * 3.0);
				Op.Extent = {2.0 + 3.0 * std::fabs(Rand()), 1.0 + 2.0 * std::fabs(Rand()), 1.5 + 2.0 * std::fabs(Rand())};
				Op.Smooth = float(std::fabs(Rand()));
				Op.Material = uint8_t(3 + I);
				Edits.Add(Op);
			}
			double Rmin = 0.0, Rmax = 0.0;
			Edits.GetRadialBounds(Rmin, Rmax);
			SelectionSettings S;
			S.ShellMin = (std::min)(88.8, Rmin);
			S.ShellMax = (std::max)(91.2, Rmax);
			S.PixelError = 3.0 + Rand();
			S.ViewScale = 30.0;
			S.MaxNewNodes = 1 << 30;
			std::vector<StreamingFocus> Foci(2);
			for (StreamingFocus& F : Foci)
			{
				F.Position = DVec3{Rand(), Rand(), Rand()}.Normalized() * 91.0;
			}
			VoxelOctree Empty(&L), Tree(&L);
			Tree.Select(Empty, Foci, S, [](const ChunkKey&) { return false; });
			std::vector<ChunkMesh> Meshes;
			MeshAll(L, Tree, D, &Edits, Meshes);
			const WeldReport W = Weld(Meshes);
			Unmatched += W.UnmatchedEdges;
			Degenerate += W.Degenerate;
			Missing += W.MissingCells;
			Seams += W.SeamPolygons;
		}
		char Buf[200];
		std::snprintf(Buf, sizeof(Buf), "Randomised (6 seeds, rough terrain, edits): closed, %d seam polygons", Seams);
		R.Near(Buf, double(Unmatched), 0.0);
		R.Near("Randomised: no missing cells, no degenerate triangles", double(Missing) + double(Degenerate), 0.0);
	}

	// --- Determinism, cache, budget ---------------------------------------------------------------

	inline void DeterminismAndCache(Reporter& R)
	{
		const CubeSphereLattice L(500000.0);
		SphereDensityFunction D;
		D.Model.Radius = 500000.0;
		D.Model.BumpAmplitude = 2.0;
		D.Seed = 0xAE7E4ull;
		const DVec3 Pole{0.0, 0.0, 500000.0};
		const ChunkKey K = L.ChunkAtWorld(Pole, 0);
		VoxelOctree Tree(&L);
		std::vector<ChunkKey> Leaves;
		for (int32_t DX = -1; DX <= 1; ++DX)
			for (int32_t DY = -1; DY <= 1; ++DY)
				for (int32_t DZ = -1; DZ <= 1; ++DZ)
					Leaves.push_back({K.Face, 0, K.X + DX, K.Y + DY, K.Z + DZ});
		Tree.SetLeaves(Leaves);

		SurfaceNetsMesher Mesher;
		MeshRequest Req;
		Req.Lattice = &L;
		Req.Key = K;
		Req.Ring = Tree.BuildRing(K);
		Req.Density = &D;
		std::vector<QSample> Grid;
		Req.OutGrid = &Grid;
		ChunkMesh A, B;
		Mesher.Mesh(Req, A);
		std::vector<uint8_t> Bytes;
		GridCodec::Encode(Grid, Bytes);
		std::vector<QSample> Decoded;
		GridCodec::Decode(Bytes, Grid.size(), Decoded);
		Req.OutGrid = nullptr;
		Req.CachedGrid = &Decoded;
		Mesher.Mesh(Req, B);
		bool bSame = A.Indices == B.Indices && A.Positions.size() == B.Positions.size() && !A.Indices.empty();
		for (size_t I = 0; bSame && I < A.Positions.size(); ++I)
		{
			bSame &= BitEqual(A.Positions[I], B.Positions[I]);
		}
		R.True("Mesher: cached (compressed) grid reproduces the mesh bit for bit", bSame && B.bGridFromCache);

		// Timing: LOD 0 chunk at the pole of the 500 km planet (budget: < 2 ms gen + mesh).
		constexpr int32_t Runs = 20;
		Req.CachedGrid = nullptr;
		const auto T0 = std::chrono::steady_clock::now();
		for (int32_t I = 0; I < Runs; ++I)
		{
			Mesher.Mesh(Req, B);
		}
		const double Ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - T0).count() / Runs;
		char Buf[200];
		std::snprintf(Buf, sizeof(Buf), "Mesher: LOD 0 chunk, stub density, sample + mesh %.2f ms, %zu tris, %d samples (< 6 ms on shared CI runners; 2 ms target)",
			Ms, B.Indices.size() / 3, B.RawSamples);
		R.True(Buf, Ms < 6.0);
	}

	inline void RunAll(Reporter& R)
	{
		LatticeResolution(R);
		ChunkKeys(R);
		FaceGluing(R);
		Codec(R);
		Selection(R);
		UniformLodClosed(R);
		MixedLodClosed(R, 0.0, "Mixed LOD smooth sphere");
		MixedLodClosed(R, 1.5, "Mixed LOD stepped terrain");
		EditsClosedAndPersistent(R);
		RandomisedClosed(R);
		DeterminismAndCache(R);
	}
} // namespace AV::Voxel::Tests
