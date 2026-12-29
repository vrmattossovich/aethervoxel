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
#include "Pure/AVStreamBudget.h"
#include "Pure/AVSurfaceNets.h"
#include "Pure/AVGroundTessellation.h"
#include "Pure/AVTerrainClusters.h"
#include "Pure/AVHeightShell.h"

#include <chrono>
#include <cstdio>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <map>
#include <set>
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

	inline void MeshAll(const CubeSphereLattice& L, const VoxelOctree& Tree, const DensityFunction& Density, const EditStore* Edits, std::vector<ChunkMesh>& Out,
		double SeaRadius = 0.0, double ShoreBandVoxels = 0.0, int32_t* OutShoreMoved = nullptr)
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
			Req.SeaRadius = SeaRadius;
			Req.ShoreBandVoxels = ShoreBandVoxels;
			if (Edits)
			{
				Edits->Gather(Req.Key, Ops);
				Req.Ops = &Ops;
			}
			Out.emplace_back();
			Mesher.Mesh(Req, Out.back());
			if (OutShoreMoved)
			{
				*OutShoreMoved += Mesher.LastShoreMoved();
			}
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

	/** A focus that keeps moving on a tight budget must not leave its fine terrain behind for good. */
	inline void WalkMerges(Reporter& R)
	{
		const CubeSphereLattice L(500000.0);
		SelectionSettings S;
		S.ShellMin = 500000.0 - 300.0;
		S.ShellMax = 500000.0 + 300.0;
		const DVec3 Up = DVec3{0.3, 0.2, 1.0}.Normalized();
		const DVec3 Along = DVec3{1.0, 0.0, -0.3}.Normalized();
		auto Never = [](const ChunkKey&) { return false; };
		auto Walk = [&](bool bReserve, bool& bWithinBudget, size_t& Start)
		{
			VoxelOctree Prev(&L), Cur(&L);
			StreamingFocus F;
			int32_t Waiting = 0;
			bWithinBudget = true;
			for (int32_t I = 0; I < 60; ++I)
			{
				F.Position = Up * 500002.0 + Along * (27.0 * I);
				S.MaxNewNodes = I == 0 ? 1 << 30 : 160;
				S.MergeReserve = bReserve ? (std::min)(Waiting, S.MaxNewNodes / 8) : 0;
				const SelectionStats Stats = Cur.Select(Prev, {F}, S, Never);
				Waiting = Stats.WaitingMerges;
				bWithinBudget = bWithinBudget && Stats.NewNodes <= S.MaxNewNodes;
				std::swap(Prev, Cur);
				Start = I == 0 ? Prev.NumLeaves() : Start;
			}
			return Prev.NumLeaves();
		};
		bool bOldBudget = false, bBudget = false;
		size_t Start = 0;
		const size_t Without = Walk(false, bOldBudget, Start);
		const size_t With = Walk(true, bBudget, Start);
		char Buf[200];
		std::snprintf(Buf, sizeof(Buf), "Octree: a 1.6 km walk on a tight budget keeps its size (%zu leaves -> %zu; %zu without a merge reserve)", Start, With, Without);
		R.True(Buf, With < Start + Start / 4 && With < Without);
		R.True("Octree: the merge reserve stays within the budget", bBudget && bOldBudget);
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

	/**
	 * A walk on a PC that meshes slower than the walk asks for. The ground on screen has to come along: before
	 * AVStreamBudget.h every target was replaced by a larger one before it was finished, and none was ever shown.
	 */
	inline void WalkOnSlowPc(Reporter& R)
	{
		const CubeSphereLattice L(500000.0);
		const DVec3 Up = DVec3{0.3, 0.2, 1.0}.Normalized();
		const DVec3 Along = DVec3{1.0, 0.0, -0.3}.Normalized();
		constexpr double Speed = 6.7, Retarget = 3.0, Dt = 0.25;
		constexpr int32_t Base = 48, Burst = 1536;
		struct Outcome
		{
			int32_t Shown = 0;
			double LongestWait = 0.0;
			double WorstError = 0.0; // pixels, of a leaf on screen: at the end of the fine ground it shoots up
		};
		auto Walk = [&](bool bOld, double MeshesPerSecond)
		{
			SelectionSettings S;
			S.ShellMin = 500000.0 - 60.0;
			S.ShellMax = 500000.0 + 60.0;
			StreamingFocus F;
			F.Position = Up * 500002.0;
			VoxelOctree Shown(&L), Target(&L);
			std::set<uint64_t> Meshed;
			S.MaxNewNodes = 1 << 30;
			Shown.Select(VoxelOctree(&L), {F}, S, [](const ChunkKey&) { return false; });
			for (uint64_t K : Shown.LeafSet())
			{
				Meshed.insert(K);
			}
			std::vector<uint64_t> Todo;
			bool bTarget = false;
			int32_t Budget = Base, Done = 0;
			double Adopted = 0.0, LastShown = 0.0, Paid = 0.0, Took = 0.0;
			DVec3 AdoptedAt = F.Position;
			Outcome O;
			for (double T = 0.0; T < 60.0; T += Dt)
			{
				F.Position = Up * 500002.0 + Along * (Speed * T);
				const double Age = T - Adopted;
				const bool bReplace = bTarget && (bOld ? Age >= Retarget : StreamBudget::MayReplace(Age, (F.Position - AdoptedAt).Length(), Retarget));
				if (!bTarget || bReplace)
				{
					if (bReplace && !bOld)
					{
						Budget = StreamBudget::AfterUnfinished(Budget, Done, Age, Retarget, Base);
					}
					S.MaxNewNodes = Budget;
					const SelectionStats Stats = Target.Select(Shown, {F}, S, [&Meshed](const ChunkKey& K) { return Meshed.count(K.Pack()) > 0; });
					if (Stats.bBudgetLimited && (bOld || !bReplace))
					{
						Budget = bOld ? (std::min)(Budget * 2, Burst) : StreamBudget::AfterFinished(Budget, Done, Took, Speed, Retarget, Base, Burst);
					}
					else if (!Stats.bBudgetLimited)
					{
						Budget = Base;
					}
					Todo.clear();
					for (uint64_t K : Target.LeafSet())
					{
						if (Meshed.count(K) == 0)
						{
							Todo.push_back(K);
						}
					}
					bTarget = true;
					Adopted = T;
					AdoptedAt = F.Position;
					Done = 0;
				}
				for (Paid += MeshesPerSecond * Dt; Paid >= 1.0 && !Todo.empty(); Paid -= 1.0)
				{
					Meshed.insert(Todo.back());
					Todo.pop_back();
					++Done;
				}
				if (Todo.empty())
				{
					Paid = 0.0;
					std::swap(Shown, Target);
					bTarget = false;
					++O.Shown;
					LastShown = T;
					Took = T - Adopted + Dt;
				}
				O.LongestWait = (std::max)(O.LongestWait, T - LastShown);
				if (std::fmod(T, 5.0) < Dt)
				{
					for (uint64_t K : Shown.LeafSet())
					{
						O.WorstError = (std::max)(O.WorstError, Shown.Error(ChunkKey::Unpack(K), {F}, S.ViewScale));
					}
				}
			}
			return O;
		};
		{
			constexpr double Pace = 40.0;
			const Outcome Old = Walk(true, Pace), New = Walk(false, Pace);
			char Buf[260];
			std::snprintf(Buf, sizeof(Buf), "Streaming: at %.0f chunks/s new ground at least every %.1f s (%d times, worst %.0f px; before: %.1f s, %d times, %.0f px)", Pace,
				New.LongestWait, New.Shown, New.WorstError, Old.LongestWait, Old.Shown, Old.WorstError);
			R.True(Buf, New.LongestWait < 6.0 && New.Shown > 2 * Old.Shown && New.WorstError * 2.0 < Old.WorstError);
		}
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

	// --- Streaming and rendering follow-up (clusters, frustum priority, edit baking, shell) -------

	inline void Clusters(Reporter& R)
	{
		const CubeSphereLattice L(500000.0);
		const ChunkKey K{2, 0, 1000, 2001, 3002};
		const uint64_t C = ClusterOf(K.Pack(), 2, L.RootLod);
		bool bSiblings = true;
		for (int32_t DX = 0; DX < 4; ++DX)
			for (int32_t DY = 0; DY < 4; ++DY)
				bSiblings &= ClusterOf(ChunkKey{2, 0, 1000 - (1000 % 4) + DX, 2001 - (2001 % 4) + DY, 3002}.Pack(), 2, L.RootLod) == C;
		R.True("Clusters: the 4 x 4 chunks under one grand-parent share a cluster", bSiblings);
		R.True("Clusters: the next block over is another cluster", ClusterOf(ChunkKey{2, 0, 1004, 2001, 3002}.Pack(), 2, L.RootLod) != C);
		R.True("Clusters: a coarser chunk in the same area is another cluster", ClusterOf(K.Parent().Pack(), 2, L.RootLod) != C);
		const ChunkKey N = ClusterNode(C, 2, L.RootLod);
		R.True("Clusters: the cluster node is the chunk's grand-parent", N == K.Parent().Parent() && ClusterLod(C) == 0);
		const ChunkKey Root{0, uint8_t(L.RootLod), 1, 1, 0};
		R.True("Clusters: levels clamp at the root", ClusterNode(ClusterOf(Root.Pack(), 2, L.RootLod), 2, L.RootLod) == Root);
		R.True("Clusters: 0 levels is one chunk per cluster", ClusterOf(K.Pack(), 0, L.RootLod) == K.Pack());

		// Palettes: 12 chunks over 11 distinct ids.
		std::vector<TerrainPalette> In;
		const uint8_t Sets[12][4] = {{1, 2, 3, 0}, {2, 3, 0, 0}, {4, 5, 6, 7}, {1, 8, 0, 0}, {9, 10, 11, 0}, {2, 0, 0, 0},
			{1, 2, 3, 4}, {5, 6, 0, 0}, {11, 1, 0, 0}, {3, 0, 0, 0}, {7, 8, 9, 10}, {6, 0, 0, 0}};
		for (const auto& S : Sets)
		{
			TerrainPalette P;
			for (uint8_t Id : S)
				if (Id) P.Ids[P.Count++] = Id;
			In.push_back(P);
		}
		std::vector<PaletteGroup> G, G2;
		GroupPalettes(In, G);
		GroupPalettes(In, G2);
		std::vector<int32_t> Seen(In.size(), 0);
		bool bFits = true, bRemap = true;
		for (const PaletteGroup& Gr : G)
		{
			bFits &= Gr.Palette.Count <= TerrainPaletteSize;
			for (int32_t M : Gr.Members)
			{
				++Seen[size_t(M)];
				int32_t Map[TerrainPaletteSize];
				Gr.Palette.Remap(In[size_t(M)], Map);
				for (int32_t I = 0; I < In[size_t(M)].Count; ++I)
					bRemap &= Gr.Palette.Ids[Map[I]] == In[size_t(M)].Ids[I];
			}
		}
		bool bOnce = true;
		for (int32_t V : Seen) bOnce &= V == 1;
		bool bSame = G.size() == G2.size();
		for (size_t I = 0; bSame && I < G.size(); ++I) bSame &= G[I].Members == G2[I].Members;
		R.True("Palettes: every group fits in 8 slots", bFits);
		R.True("Palettes: every chunk is in exactly one group", bOnce);
		R.True("Palettes: remapped slots name the same material ids", bRemap);
		R.True("Palettes: grouping is deterministic, 11 ids need 2 groups", bSame && G.size() == 2);

		std::vector<std::pair<uint64_t, uint64_t>> A = {{1, 10}, {2, 20}, {3, 30}}, B = {{3, 30}, {1, 10}, {2, 20}}, D = {{1, 10}, {2, 21}, {3, 30}};
		R.True("Clusters: signature ignores order and sees a new mesh version", ClusterSignature(A) == ClusterSignature(B) && ClusterSignature(A) != ClusterSignature(D));
	}

	inline void FrustumPriority(Reporter& R)
	{
		const CubeSphereLattice L(500000.0);
		SelectionSettings S;
		S.ShellMin = 500000.0 - 2.0;
		S.ShellMax = 500000.0 + 2.0;
		S.MaxNewNodes = 1 << 30;
		StreamingFocus F;
		const DVec3 Up = DVec3{0.3, 0.2, 1.0}.Normalized();
		F.Position = Up * 500002.0;
		StreamingFocus V = F;
		// Look along the surface, 90 degree cone, everything else at a quarter of the detail.
		V.ViewDir = DVec3{Up.Y, -Up.X, 0.0}.Normalized();
		V.ViewHalfAngle = 0.25 * Pi + 0.1;
		V.OffscreenScale = 0.5;
		VoxelOctree Empty(&L), Omni(&L), Cone(&L);
		auto Never = [](const ChunkKey&) { return false; };
		const SelectionStats SO = Omni.Select(Empty, {F}, S, Never);
		const SelectionStats SC = Cone.Select(Empty, {V}, S, Never);
		const ChunkKey Under = L.ChunkAtWorld(F.Position * (1.0 - 1e-5), 0);
		char Buf[200];
		std::snprintf(Buf, sizeof(Buf), "Frustum: off-screen detail x0.5 cuts the leaf set (%d -> %d leaves)", SO.Leaves, SC.Leaves);
		R.True(Buf, SC.Leaves < SO.Leaves * 0.8);
		R.True("Frustum: the chunk under the focus stays at LOD 0", Cone.IsLeaf(Under) || Cone.IsLeaf(L.ChunkAtWorld(F.Position, 0)));
		R.True("Frustum: the cone-limited leaf set is still 2:1 balanced", Cone.IsBalanced());
		DVec3 C;
		double Rad;
		const ChunkKey Ahead = L.ChunkAtWorld((F.Position + V.ViewDir * 2000.0).Normalized() * 500000.0, 3);
		L.Bounds(Ahead, C, Rad);
		R.True("Frustum: error in view is unchanged", FocusError(C, Rad, 1.0, {F}, 540.0) == FocusError(C, Rad, 1.0, {V}, 540.0));
		const ChunkKey Behind = L.ChunkAtWorld((F.Position - V.ViewDir * 2000.0).Normalized() * 500000.0, 3);
		L.Bounds(Behind, C, Rad);
		R.Near("Frustum: error behind the camera is scaled", std::fabs(FocusError(C, Rad, 1.0, {V}, 540.0) / FocusError(C, Rad, 1.0, {F}, 540.0) - 0.5), 1e-12);
	}

	inline void EditBaking(Reporter& R)
	{
		const CubeSphereLattice L(120.0, 1.0, 1);
		const SphereDensityFunction D = SmallSphere(120.0, 0.5);
		EditStore Edits(&L, 1);
		const DVec3 Site = DVec3{0.1, 0.2, 1.0}.Normalized() * 120.0;
		for (int32_t I = 0; I < 24; ++I)
		{
			EditOp Op;
			Op.Mode = (I % 3 == 2) ? EditMode::Add : EditMode::Subtract;
			Op.Shape = (I % 4 == 3) ? EditShape::Box : EditShape::Sphere;
			Op.Material = uint8_t(3 + I % 5);
			Op.Smooth = (I % 2) ? 0.4f : 0.0f;
			Op.Centre = Site + DVec3{std::sin(I * 1.7) * 3.0, std::cos(I * 1.3) * 3.0, std::sin(I * 0.7) * 1.5};
			Op.Rotation = DQuat::FromAxisAngle({0.3, 1, 0.2}, 0.1 * I);
			Op.Extent = {1.5 + 0.1 * I, 1.0, 1.2};
			Edits.Add(Op);
		}
		SelectionSettings S;
		double Rmin = 0.0, Rmax = 0.0;
		Edits.GetRadialBounds(Rmin, Rmax);
		S.ShellMin = (std::min)(119.0, Rmin);
		S.ShellMax = (std::max)(121.0, Rmax);
		S.ViewScale = 40.0;
		S.MaxNewNodes = 1 << 30;
		StreamingFocus F;
		F.Position = Site * 1.03;
		VoxelOctree Empty(&L), Tree(&L);
		Tree.Select(Empty, {F}, S, [](const ChunkKey&) { return false; });

		std::vector<ChunkMesh> Plain;
		MeshAll(L, Tree, D, &Edits, Plain);

		// Re-mesh every other chunk from a bake of its first ops (through the codec), applying
		// only the rest on top.
		SurfaceNetsMesher Mesher;
		std::vector<uint64_t> Keys(Tree.LeafSet().begin(), Tree.LeafSet().end());
		std::sort(Keys.begin(), Keys.end());
		std::vector<ChunkMesh> Mixed(Keys.size());
		int32_t Baked = 0;
		bool bSeqOk = true;
		for (size_t I = 0; I < Keys.size(); ++I)
		{
			MeshRequest Req;
			Req.Lattice = &L;
			Req.Key = ChunkKey::Unpack(Keys[I]);
			Req.Ring = Tree.BuildRing(Req.Key);
			Req.Density = &D;
			std::vector<EditOp> Ops;
			Edits.Gather(Req.Key, Ops);
			Req.Ops = &Ops;
			std::vector<FieldValue> Bake, Decoded;
			if (I % 2 == 0 && Ops.size() >= 4)
			{
				std::vector<EditOp> First(Ops.begin(), Ops.begin() + std::ptrdiff_t(Ops.size() / 2));
				MeshRequest BakeReq = Req;
				BakeReq.Ops = &First;
				uint64_t Seq = 0;
				BakeReq.OutBakedGrid = &Bake;
				BakeReq.OutBakedSeq = &Seq;
				ChunkMesh Scratch;
				Mesher.Mesh(BakeReq, Scratch);
				bSeqOk &= Seq == First.back().Seq;
				std::vector<uint8_t> Bytes;
				BakedCodec::Encode(Bake, Bytes);
				bSeqOk &= BakedCodec::Decode(Bytes, Bake.size(), Decoded);
				Req.BakedGrid = &Decoded;
				Req.BakedSeq = Seq;
				++Baked;
			}
			Mesher.Mesh(Req, Mixed[I]);
		}
		bool bSame = Plain.size() == Mixed.size();
		for (size_t I = 0; bSame && I < Plain.size(); ++I)
		{
			bSame &= Plain[I].Indices == Mixed[I].Indices && Plain[I].Positions.size() == Mixed[I].Positions.size() && Plain[I].Materials == Mixed[I].Materials;
			for (size_t J = 0; bSame && J < Plain[I].Positions.size(); ++J)
			{
				bSame &= BitEqual(Plain[I].Positions[J], Mixed[I].Positions[J]);
			}
		}
		char Buf[200];
		std::snprintf(Buf, sizeof(Buf), "Baking: %d baked chunks (half their ops baked, codec round trip) mesh bit-identically", Baked);
		R.True(Buf, bSame && Baked > 0 && bSeqOk);
		ReportClosed(R, "Baking: baked + unbaked neighbours", Weld(Mixed), false);
	}

	inline void HeightShell(Reporter& R)
	{
		// Whole small planet at one patch LOD: closed, outward, on the surface.
		const CubeSphereLattice L(200.0, 1.0, 1);
		SphereDensityFunction D = SmallSphere(200.0, 0.0);
		ShellSettings S;
		S.ShellMin = 190.0;
		S.ShellMax = 210.0;
		HeightShellBuilder B;
		const int32_t Lod = (std::max)(L.RootLod - 1, 0);
		std::vector<ChunkMesh> Surf;
		double MaxErr = 0.0;
		bool bOrigin = true;
		const int64_t PerFace = L.FaceCells / L.ChunkSize(Lod);
		for (int32_t F = 0; F < 6; ++F)
		{
			for (int32_t X = 0; X < PerFace; ++X)
			{
				for (int32_t Y = 0; Y < PerFace; ++Y)
				{
					ShellPatchMesh P;
					B.Build(L, D, S, HeightShellBuilder::PatchKey(F, Lod, X, Y), P);
					ChunkMesh M;
					M.Positions.assign(P.Positions.begin(), P.Positions.begin() + P.SurfaceVertices);
					// Surface triangles only (the skirts are deliberately open).
					M.Indices.assign(P.Indices.begin(), P.Indices.begin() + std::ptrdiff_t(HeightShellBuilder::Cells * HeightShellBuilder::Cells * 6));
					for (const DVec3& Q : M.Positions)
					{
						MaxErr = (std::max)(MaxErr, std::fabs(Q.Length() - 200.0));
					}
					bOrigin &= std::fabs(P.Origin.Length() - 200.0) < 1e-6 && P.Positions.size() == size_t(33 * 33 + 4 * 33);
					Surf.push_back(std::move(M));
				}
			}
		}
		R.Near("Shell: vertices lie on the sphere (linear bracket + Newton step)", MaxErr, 1e-3);
		R.True("Shell: patch origin and vertex count", bOrigin);
		ReportClosed(R, "Shell: uniform patches over the whole planet", Weld(Surf), true);

		// Skirts face away from their patch, below the surface.
		ShellPatchMesh P;
		B.Build(L, D, S, HeightShellBuilder::PatchKey(4, Lod, 0, 0), P);
		bool bSkirtOk = true;
		const size_t SurfTris = size_t(HeightShellBuilder::Cells * HeightShellBuilder::Cells * 2);
		for (size_t T = SurfTris; T < P.Indices.size() / 3; ++T)
		{
			const DVec3& A = P.Positions[P.Indices[3 * T]];
			const DVec3 N = HeightShellBuilder::Cross(P.Positions[P.Indices[3 * T + 1]] - A, P.Positions[P.Indices[3 * T + 2]] - A);
			const DVec3 Mid = (A + P.Positions[P.Indices[3 * T + 1]] + P.Positions[P.Indices[3 * T + 2]]) / 3.0;
			const DVec3 Rad = Mid.Normalized();
			const DVec3 Away = (Mid - P.Origin) - Rad * AV::Dot(Mid - P.Origin, Rad);
			bSkirtOk &= AV::Dot(N, Away) > 0.0;
		}
		R.True("Shell: every skirt triangle faces away from its patch", bSkirtOk && P.Indices.size() / 3 == SurfTris + 4 * 32 * 2);

		char ShellBuf[200];
		// Quadtree on the 500 km planet: fine under the focus, bounded, deterministic, hysteresis.
		const CubeSphereLattice Big(500000.0);
		ShellSelectSettings Q;
		Q.ShellMin = 495000.0;
		Q.ShellMax = 505000.0;
		Q.MinLod = 6;
		ShellQuadtree Tree(&Big);
		StreamingFocus F;
		F.Position = DVec3{0.3, -0.2, 1.0}.Normalized() * 560000.0; // 60 km up
		std::vector<uint64_t> Leaves, Leaves2, Leaves3;
		std::unordered_set<uint64_t> Interior, Interior2, Interior3, None;
		Tree.Select(None, {F}, Q, Leaves, Interior);
		Tree.Select(None, {F}, Q, Leaves2, Interior2);
		Tree.Select(Interior, {F}, Q, Leaves3, Interior3);
		const ChunkKey First = ChunkKey::Unpack(Leaves.front());
		int32_t NadirLod = -1;
		for (int32_t Lv = 0; Lv <= Big.RootLod && NadirLod < 0; ++Lv)
		{
			ChunkKey C = Big.ChunkAtWorld(F.Position, Lv);
			C.Z = 0;
			if (std::find(Leaves.begin(), Leaves.end(), C.Pack()) != Leaves.end())
			{
				NadirLod = Lv;
			}
		}
		std::snprintf(ShellBuf, 200, "Shell: 60 km up -> %zu patches, LOD %d under the focus (bounded by %d)", Leaves.size(), NadirLod, Q.MaxPatches);
		R.True(ShellBuf, Leaves.size() > 50 && Leaves.size() <= size_t(Q.MaxPatches) && NadirLod >= Q.MinLod && NadirLod <= 9);
		R.True("Shell: quadtree selection is deterministic and stable under hysteresis", Leaves == Leaves2 && Leaves == Leaves3);

		// Timing: one patch of the 500 km planet (budget comparable to a voxel chunk).
		SphereDensityFunction BigD;
		BigD.Model.Radius = 500000.0;
		BigD.Model.BumpAmplitude = 30.0;
		BigD.Model.BumpCellSize = 400.0;
		ShellSettings BS;
		BS.ShellMin = 499900.0;
		BS.ShellMax = 500100.0;
		const auto T0 = std::chrono::steady_clock::now();
		ShellPatchMesh BP;
		for (int32_t I = 0; I < 10; ++I)
		{
			B.Build(Big, BigD, BS, First, BP);
		}
		const double Ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - T0).count() / 10.0;
		std::snprintf(ShellBuf, 200, "Shell: one patch, stub density, %.2f ms, %d samples (< 6 ms on shared CI runners)", Ms, BP.RawSamples);
		R.True(ShellBuf, Ms < 6.0);
	}


	// --- Shore: coarse chunks keep the coastline where LOD 0 has it (Kanpeki PR 28 round 13) -----

	/**
	 * A small ocean planet with one beach: a flat bed 0.6 m under the sea, then land rising as
	 * s^2 / 6 (s = metres inland), capped 8 m up; deep water (6 m) on the far side. Like the
	 * planet generator, coarse LODs see a smoother field (here the height blurred over one
	 * voxel), and the concave profile is where both that and Surface Nets' vertex averaging
	 * lift a coarse vertex above the true ground.
	 */
	struct BeachDensity final : DensityFunction
	{
		double Sea = 60.0;
		double Unit = 1.0;
		double Height(double S) const // S: metres inland along +X
		{
			if (S < -20.0)
			{
				return -6.0;
			}
			if (S < 0.0)
			{
				return S < -10.0 ? -0.6 + (S + 10.0) * 0.54 : -0.6; // shelf, then down to the deep
			}
			return (std::min)(-0.6 + S * S / 6.0, 8.0);
		}
		VoxelSample Sample(const DVec3& P, int32_t Lod) const override
		{
			const double R = P.Length();
			const double S = P.X / R * Sea;
			const double W = Lod > 0 ? Unit * double(int64_t(1) << Lod) : 0.0;
			const double H = Lod > 0 ? (Height(S - W) + 2.0 * Height(S) + Height(S + W)) * 0.25 : Height(S);
			VoxelSample Out;
			Out.Distance = float(R - (Sea + H));
			Out.Material = 1;
			return Out;
		}
	};

	/** A bank that lies almost exactly at sea level, a few centimetres up and down over 5 m. */
	struct FlatBankDensity final : DensityFunction
	{
		double Sea = 60.0;
		double Height(const DVec3& Dir) const { return 0.04 * std::sin(Dir.X * 71.0) * std::sin(Dir.Y * 67.0 + 1.0) * std::sin(Dir.Z * 73.0 + 2.0); }
		VoxelSample Sample(const DVec3& P, int32_t) const override
		{
			const double R = P.Length();
			VoxelSample Out;
			Out.Distance = float(R - (Sea + Height(P / R)));
			Out.Material = 1;
			return Out;
		}
	};

	/** The beach, counting what it is asked for. */
	struct WatchedBeach final : DensityFunction
	{
		BeachDensity Beach;
		mutable int64_t Near = 0, Far = 0; // samples of the near LODs, samples at FarFinest
		VoxelSample Sample(const DVec3& P, int32_t Lod) const override
		{
			Near += Lod >= 0 && Lod <= NearLods ? 1 : 0;
			Far += Lod == FarFinest ? 1 : 0;
			return Beach.Sample(P, Lod);
		}
	};

	/**
	 * A far chunk's shoreline never asks for the exact ground: with animal trails that meant making every trail
	 * along the coasts of the planet before the first terrain could show.
	 */
	inline void FarShoreIsCheap(Reporter& R)
	{
		WatchedBeach D;
		D.Beach.Sea = 240.0;
		const CubeSphereLattice L(D.Beach.Sea, 1.0, 1);
		constexpr int32_t Lod = DensityFunction::NearLods + 1;
		VoxelOctree Tree(&L);
		Tree.SetShell(D.Beach.Sea - 7.0, D.Beach.Sea + 9.0);
		std::vector<ChunkKey> Leaves;
		const int64_t N = L.ChunksPerFace(Lod);
		const int64_t Z0 = FloorDiv(int64_t(L.RadialCoord(200.0)), L.ChunkSize(Lod)), Z1 = FloorDiv(int64_t(L.RadialCoord(280.0)), L.ChunkSize(Lod));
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
		int32_t Moved = 0;
		MeshAll(L, Tree, D, nullptr, Meshes, D.Beach.Sea, 1.0, &Moved);
		char Buf[200];
		std::snprintf(Buf, sizeof(Buf), "Shore: LOD %d asks for no exact ground (%lld samples; %lld cheap ones, %d vertices moved)", Lod,
			static_cast<long long>(D.Near), static_cast<long long>(D.Far), Moved);
		R.True(Buf, D.Near == 0 && D.Far > 0 && Moved > 0);
	}

	/** Hills with a round tunnel through the planet, which can say where its ground lies. */
	struct HillsWithTunnel final : DensityFunction
	{
		static constexpr double Mean = 240.0, Waves = 6.0, TunnelRadius = 5.0, TunnelDepth = 60.0;
		mutable int64_t Samples = 0;
		static double Height(const DVec3& U, int32_t Lod) { return Mean + Waves * std::sin(9.0 * U.X + 0.3 * Lod) * std::sin(8.0 * U.Y) * std::cos(7.0 * U.Z); }
		VoxelSample Sample(const DVec3& P, int32_t Lod) const override
		{
			++Samples;
			const double R = P.Length(), Ground = R - Height(P / R, Lod);
			const double Tunnel = std::sqrt(P.Y * P.Y + P.Z * P.Z) - TunnelRadius;
			VoxelSample Out;
			Out.Distance = float(Ground > -TunnelDepth ? (std::max)(Ground, -Tunnel) : Ground);
			Out.Material = 1;
			return Out;
		}
		ColumnRange ColumnBounds(const DVec3* Dirs, int32_t NumDirs, int32_t Lod) const override
		{
			double Lo = 1.0e300, Hi = 0.0;
			for (int32_t I = 0; I < NumDirs; ++I)
			{
				const double H = Height(Dirs[I], Lod);
				Lo = (std::min)(Lo, H);
				Hi = (std::max)(Hi, H);
			}
			return {Lo - TunnelDepth - 1.0, Lo - 1.0, Hi + 0.001};
		}
		bool NoTunnel(const DVec3* Dirs, int32_t NumDirs, double R0, double R1, int32_t) const override
		{
			for (int32_t I = 0; I < NumDirs; ++I)
			{
				const double S = std::sqrt(Dirs[I].Y * Dirs[I].Y + Dirs[I].Z * Dirs[I].Z);
				if ((std::min)(R0, R1) * S < TunnelRadius + 1.0)
				{
					return false;
				}
			}
			return true;
		}
	};

	/** Leaving out chunks without a surface saves nearly all their samples and never changes a mesh, whatever LODs lie around them. */
	inline void EmptyChunksAreFree(Reporter& R)
	{
		HillsWithTunnel D;
		const CubeSphereLattice L(HillsWithTunnel::Mean, 1.0, 1);
		VoxelOctree Tree(&L), None(&L);
		SelectionSettings S;
		S.ShellMin = HillsWithTunnel::Mean - 110.0;
		S.ShellMax = HillsWithTunnel::Mean + 110.0;
		S.ViewScale = 100.0;
		S.MaxNewNodes = 1 << 30;
		StreamingFocus F;
		ColumnBoundsCache Cache;
		SurfaceNetsMesher Mesher;
		int64_t Full = 0, Quick = 0;
		int32_t Chunks = 0, Empty = 0, Different = 0;
		// The second place is seen with the memory of the first: other neighbours, the same answers.
		for (const DVec3& At : {DVec3{250.0, 3.0, 2.0}, DVec3{247.0, 45.0, 20.0}})
		{
			F.Position = At;
			Tree.Select(None, {F}, S, [](const ChunkKey&) { return true; });
			std::vector<uint64_t> Leaves(Tree.LeafSet().begin(), Tree.LeafSet().end());
			std::sort(Leaves.begin(), Leaves.end());
			for (const uint64_t Leaf : Leaves)
			{
				MeshRequest Req;
				Req.Lattice = &L;
				Req.Key = ChunkKey::Unpack(Leaf);
				Req.Ring = Tree.BuildRing(Req.Key);
				Req.Density = &D;
				ChunkMesh A, B;
				D.Samples = 0;
				Mesher.Mesh(Req, A);
				Full += D.Samples;
				D.Samples = 0;
				Req.Bounds = &Cache;
				Mesher.Mesh(Req, B);
				Quick += D.Samples;
				bool bSame = A.Indices == B.Indices && A.Materials == B.Materials && A.Normals == B.Normals && A.Positions.size() == B.Positions.size() && BitEqual(A.Origin, B.Origin);
				for (size_t I = 0; bSame && I < A.Positions.size(); ++I)
				{
					bSame = BitEqual(A.Positions[I], B.Positions[I]);
				}
				Different += bSame ? 0 : 1;
				Empty += A.Indices.empty() ? 1 : 0;
				++Chunks;
			}
		}
		char Buf[200];
		std::snprintf(Buf, sizeof(Buf), "Empty chunks: skipping them changes no mesh (%d of %d differ, %d empty)", Different, Chunks, Empty);
		R.True(Buf, Different == 0 && Empty > Chunks / 4 && Empty < Chunks);
		std::snprintf(Buf, sizeof(Buf), "Empty chunks: %lld samples instead of %lld", static_cast<long long>(Quick), static_cast<long long>(Full));
		R.True(Buf, double(Quick) < double(Full) * (1.0 - 0.8 * double(Empty) / double(Chunks)));
	}

	/** Vertices within Band of the sea on the wrong side of it compared with LOD 0's field. */
	inline int32_t WrongSideOfSea(const std::vector<ChunkMesh>& Meshes, const DensityFunction& D, double Sea, double Band)
	{
		int32_t Wrong = 0;
		for (const ChunkMesh& M : Meshes)
		{
			for (const DVec3& P : M.Positions)
			{
				const double R = P.Length();
				if (std::fabs(R - Sea) > Band)
				{
					continue;
				}
				const double AtSea = double(D.Sample(P / R * Sea, 0).Distance);
				if ((R > Sea && AtSea > 0.0) || (R < Sea && AtSea < 0.0))
				{
					++Wrong;
				}
			}
		}
		return Wrong;
	}

	inline void ShoreClamp(Reporter& R)
	{
		const CubeSphereLattice L(60.0, 1.0, 1);
		BeachDensity D;
		D.Sea = 60.0;
		char Buf[220];

		// Uniform LOD 2 (4 m voxels): the far field the beach was seen through.
		VoxelOctree Tree(&L);
		Tree.SetShell(D.Sea - 7.0, D.Sea + 9.0);
		std::vector<ChunkKey> Leaves;
		const int32_t Lod = 2;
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
		const double Band = L.VoxelSize(Lod);
		std::vector<ChunkMesh> Plain, Clamped;
		MeshAll(L, Tree, D, nullptr, Plain);
		int32_t Moved = 0;
		MeshAll(L, Tree, D, nullptr, Clamped, D.Sea, 1.0, &Moved);
		const int32_t WrongPlain = WrongSideOfSea(Plain, D, D.Sea, Band);
		const int32_t WrongClamped = WrongSideOfSea(Clamped, D, D.Sea, Band);
		std::snprintf(Buf, sizeof(Buf), "Shore: unclamped LOD 2 beach has vertices on the wrong side of the sea (%d) - the test sees the bug", WrongPlain);
		R.True(Buf, WrongPlain > 0);
		std::snprintf(Buf, sizeof(Buf), "Shore: clamped LOD 2 beach has none (%d wrong, %d vertices moved)", WrongClamped, Moved);
		R.True(Buf, WrongClamped == 0 && Moved >= WrongPlain);
		ReportClosed(R, "Shore: clamped uniform LOD 2 planet", Weld(Clamped), true);

		// A bank at sea level stays flat: the clamp must not pull single vertices out of it.
		{
			FlatBankDensity Flat;
			VoxelOctree FineTree(&L);
			FineTree.SetShell(Flat.Sea - 1.0, Flat.Sea + 1.0);
			std::vector<ChunkKey> Fine;
			const int64_t M = L.ChunksPerFace(0);
			const int64_t C0 = FloorDiv(int64_t(L.RadialCoord(58.0)), L.ChunkSize(0)), C1 = FloorDiv(int64_t(L.RadialCoord(62.0)), L.ChunkSize(0));
			for (int32_t F = 0; F < 6; ++F)
				for (int64_t X = 0; X < M; ++X)
					for (int64_t Y = 0; Y < M; ++Y)
						for (int64_t Z = C0; Z <= C1; ++Z)
						{
							const ChunkKey K{uint8_t(F), 0, int32_t(X), int32_t(Y), int32_t(Z)};
							if (FineTree.IntersectsShell(K))
							{
								Fine.push_back(K);
							}
						}
			FineTree.SetLeaves(Fine);
			std::vector<ChunkMesh> Bank;
			int32_t BankMoved = 0;
			MeshAll(L, FineTree, Flat, nullptr, Bank, Flat.Sea, 1.0, &BankMoved);
			double Off = 0.0;
			for (const ChunkMesh& C : Bank)
			{
				for (const DVec3& P : C.Positions)
				{
					Off = (std::max)(Off, std::fabs(P.Length() - Flat.Sea - Flat.Height(P.Normalized())));
				}
			}
			std::snprintf(Buf, sizeof(Buf), "Shore: a bank at sea level has no pyramids (%d vertices moved, at most %.3f m off)", BankMoved, Off);
			R.True(Buf, !Bank.empty() && BankMoved > 0 && Off < 0.1 * L.VoxelSize(0));
		}

		// Only vertices near the sea move, and never by more than the band.
		double MaxMove = 0.0;
		bool bSameCount = Plain.size() == Clamped.size();
		for (size_t I = 0; bSameCount && I < Plain.size(); ++I)
		{
			bSameCount = Plain[I].Positions.size() == Clamped[I].Positions.size();
			for (size_t V = 0; bSameCount && V < Plain[I].Positions.size(); ++V)
			{
				const double Move = (Plain[I].Positions[V] - Clamped[I].Positions[V]).Length();
				if (Move > 0.0)
				{
					MaxMove = (std::max)(MaxMove, Move);
					if (std::fabs(Plain[I].Positions[V].Length() - D.Sea) > Band)
					{
						bSameCount = false;
					}
				}
			}
		}
		std::snprintf(Buf, sizeof(Buf), "Shore: same topology, only band vertices move, at most one voxel (max %.2f m)", MaxMove);
		R.True(Buf, bSameCount && MaxMove <= Band * 1.0000001);

		// Mixed LOD around the waterline with an edit in the clamp band: still watertight.
		SelectionSettings S;
		S.ShellMin = D.Sea - 7.0;
		S.ShellMax = D.Sea + 9.0;
		S.PixelError = 4.0;
		S.ViewScale = 25.0;
		S.MaxNewNodes = 1 << 30;
		std::vector<StreamingFocus> Foci(1);
		Foci[0].Position = DVec3{0.03, 0.3, 1.0}.Normalized() * (D.Sea + 1.5); // about 2 m inland
		VoxelOctree Empty(&L), Mixed(&L);
		Mixed.Select(Empty, Foci, S, [](const ChunkKey&) { return false; });
		EditStore Edits(&L, 1);
		EditOp Op; // a pit dug at the waterline, inside the clamp band
		Op.Mode = EditMode::Subtract;
		Op.Centre = DVec3{0.05, 0.32, 1.0}.Normalized() * (D.Sea + 0.3);
		Op.Extent = {2.5, 0, 0};
		Edits.Add(Op);
		std::vector<ChunkMesh> MixedMeshes;
		int32_t MixedMoved = 0;
		MeshAll(L, Mixed, D, nullptr, MixedMeshes, D.Sea, 1.0, &MixedMoved);
		ReportClosed(R, "Shore: clamped mixed LOD beach", Weld(MixedMeshes), true);
		std::vector<ChunkMesh> EditedMeshes;
		MeshAll(L, Mixed, D, &Edits, EditedMeshes, D.Sea, 1.0);
		int32_t MinLod = 99, MaxLodSeen = -1;
		for (uint64_t P : Mixed.LeafSet())
		{
			MinLod = (std::min)(MinLod, int32_t(ChunkKey::Unpack(P).Lod));
			MaxLodSeen = (std::max)(MaxLodSeen, int32_t(ChunkKey::Unpack(P).Lod));
		}
		std::snprintf(Buf, sizeof(Buf), "Shore: mixed LOD %d..%d around the beach, %d vertices clamped", MinLod, MaxLodSeen, MixedMoved);
		R.True(Buf, MinLod == 0 && MaxLodSeen >= 2 && MixedMoved > 0);
		// (A pit's walls may face the centre, so no orientation check here, as for other edits.)
		ReportClosed(R, "Shore: clamped mixed LOD beach with a pit at the waterline", Weld(EditedMeshes), false);
	}

	inline void ShorePriority(Reporter& R)
	{
		const CubeSphereLattice L(500000.0);
		const double Sea = 500000.0 - 3.0;
		SelectionSettings S;
		S.ShellMin = 500000.0 - 300.0; // a rugged shell: most nodes are nowhere near the sea
		S.ShellMax = 500000.0 + 300.0;
		S.MaxNewNodes = 1 << 30;
		StreamingFocus F;
		F.Position = DVec3{0.3, 0.2, 1.0}.Normalized() * 500002.0;
		auto Never = [](const ChunkKey&) { return false; };
		auto OnSea = [&](const VoxelOctree& T)
		{
			int32_t N = 0;
			for (uint64_t P : T.LeafSet())
			{
				double R0, R1;
				L.RadialRange(ChunkKey::Unpack(P), R0, R1);
				N += (R0 <= Sea && Sea <= R1) ? 1 : 0;
			}
			return N;
		};
		VoxelOctree Empty(&L), Off(&L), On(&L);
		Off.Select(Empty, {F}, S, Never);
		S.SeaRadius = Sea;
		S.ShorePriority = 4.0;
		On.Select(Empty, {F}, S, Never);
		R.True("Shore priority: with an unlimited budget the settled leaf set is unchanged", Off.LeafSet() == On.LeafSet());

		// A tight budget: the coastline band takes a larger share of the first commit.
		S.MaxNewNodes = 800;
		VoxelOctree TightOn(&L), TightOff(&L);
		TightOn.Select(Empty, {F}, S, Never);
		S.ShorePriority = 1.0;
		TightOff.Select(Empty, {F}, S, Never);
		char Buf[200];
		const int32_t A = OnSea(TightOff), B = OnSea(TightOn);
		std::snprintf(Buf, sizeof(Buf), "Shore priority: budget-limited selection refines more of the sea-level band (%d -> %d of %zu / %zu leaves)", A, B,
			TightOff.NumLeaves(), TightOn.NumLeaves());
		R.True(Buf, B > A);
		R.True("Shore priority: the budget-limited set is still 2:1 balanced", TightOn.IsBalanced());
	}

	/** Fine ground near the player: no cracks, the rim unchanged, edges short enough, nothing lost. */
	inline void GroundTessellation(Reporter& R)
	{
		// A 40 m bumpy sheet of 0.5 m cells.
		const int32_t N = 81;
		std::vector<Tess::Vertex> V;
		std::vector<uint32_t> I;
		auto Height = [](float X, float Y) { return 40.0f * std::sin(X * 0.01f) * std::cos(Y * 0.013f); };
		for (int32_t Y = 0; Y < N; ++Y)
		{
			for (int32_t X = 0; X < N; ++X)
			{
				Tess::Vertex P;
				P.P[0] = float(X - N / 2) * 50.0f;
				P.P[1] = float(Y - N / 2) * 50.0f;
				P.P[2] = Height(P.P[0], P.P[1]);
				const float Dx = (Height(P.P[0] + 1.0f, P.P[1]) - Height(P.P[0] - 1.0f, P.P[1])) * 0.5f;
				const float Dy = (Height(P.P[0], P.P[1] + 1.0f) - Height(P.P[0], P.P[1] - 1.0f)) * 0.5f;
				const float L = std::sqrt(Dx * Dx + Dy * Dy + 1.0f);
				P.N[0] = -Dx / L;
				P.N[1] = -Dy / L;
				P.N[2] = 1.0f / L;
				P.W[0] = float(X) / float(N - 1);
				P.W[1] = 1.0f - P.W[0];
				V.push_back(P);
				if (X + 1 < N && Y + 1 < N)
				{
					const uint32_t A = uint32_t(Y * N + X), B = A + 1, C = A + uint32_t(N), D = C + 1;
					for (const uint32_t K : {A, B, D, A, D, C})
					{
						I.push_back(K);
					}
				}
			}
		}
		auto Get = [&V](uint32_t K) { return V[K]; };
		auto PlanArea = [](const std::vector<Tess::Vertex>& Vs, const std::vector<uint32_t>& Is, bool& bAllUp)
		{
			double Sum = 0.0;
			for (size_t T = 0; T < Is.size(); T += 3)
			{
				const float* A = Vs[Is[T]].P;
				const float* B = Vs[Is[T + 1]].P;
				const float* C = Vs[Is[T + 2]].P;
				const double Z = double(B[0] - A[0]) * double(C[1] - A[1]) - double(B[1] - A[1]) * double(C[0] - A[0]);
				bAllUp = bAllUp && Z > 0.0;
				Sum += Z * 0.5;
			}
			return Sum;
		};

		for (const float Smooth : {0.0f, 0.5f})
		{
			Tess::Params P;
			P.Centre[0] = 37.0f;
			P.Centre[1] = -61.0f;
			P.Centre[2] = Height(P.Centre[0], P.Centre[1]);
			P.Smooth = Smooth;
			const Tess::Result T = Tess::Refine(P, V.size(), I.data(), I.size(), Get);

			// Each edge belongs to two triangles, except the rim, which must be coarse edges as they were.
			std::map<std::pair<uint32_t, uint32_t>, int32_t> Uses;
			for (size_t K = 0; K < T.Indices.size(); ++K)
			{
				const uint32_t A = T.Indices[K], B = T.Indices[K % 3 == 2 ? K - 2 : K + 1];
				++Uses[{std::min(A, B), std::max(A, B)}];
			}
			bool bManifold = true, bShort = true, bRimWhole = true;
			for (const auto& E : Uses)
			{
				const Tess::Vertex &A = T.Vertices[E.first.first], &B = T.Vertices[E.first.second];
				bShort = bShort && !Tess::WantsSplit(P, A.P, B.P);
				if (E.second == 1)
				{
					const double L = std::hypot(double(A.P[0] - B.P[0]), double(A.P[1] - B.P[1]));
					bRimWhole = bRimWhole && L > 49.0 && Tess::DistanceTo(P, A.P) >= P.CutRadius && Tess::DistanceTo(P, B.P) >= P.CutRadius;
				}
				else
				{
					bManifold = bManifold && E.second == 2;
				}
			}
			bool bUp = true;
			std::vector<Tess::Vertex> Flat = T.Vertices;
			const double Fine = PlanArea(Flat, T.Indices, bUp);
			const double Rest = PlanArea(V, T.Kept, bUp);
			const double All = PlanArea(V, I, bUp);
			char Buf[200];
			std::snprintf(Buf, sizeof(Buf), "Ground tessellation (smooth %.1f): %zu triangles, no cracks", double(Smooth), T.Indices.size() / 3);
			R.True(Buf, bManifold && !T.Truncated);
			R.True("Ground tessellation: every edge meets the target length", bShort);
			R.True("Ground tessellation: the rim is the coarse mesh's own edges", bRimWhole);
			R.True("Ground tessellation: every triangle still faces up", bUp);
			R.Near("Ground tessellation: patch and rest cover the same ground", std::abs(Fine + Rest - All) / All, 1e-4);
			R.True("Ground tessellation: 60-300 thousand triangles", T.Indices.size() / 3 > 60000 && T.Indices.size() / 3 < 300000);
			if (Smooth > 0.0f)
			{
				double Worst = 0.0;
				for (const Tess::Vertex& Q : T.Vertices)
				{
					if (Tess::DistanceTo(P, Q.P) < 400.0f)
					{
						Worst = std::max(Worst, std::abs(double(Q.P[2] - Height(Q.P[0], Q.P[1]))));
					}
				}
				R.Near("Ground tessellation: smoothing stays within 3 cm of the true surface", Worst, 3.0);
			}
		}

		// Following the player keeps the points that both patches have in place.
		Tess::Params A, B;
		B.Centre[0] = 100.0f;
		const Tess::Result Ta = Tess::Refine(A, V.size(), I.data(), I.size(), Get), Tb = Tess::Refine(B, V.size(), I.data(), I.size(), Get);
		std::set<std::pair<float, float>> Pa;
		for (const Tess::Vertex& Q : Ta.Vertices)
		{
			Pa.insert({Q.P[0], Q.P[1]});
		}
		size_t Shared = 0, Inner = 0;
		for (const Tess::Vertex& Q : Tb.Vertices)
		{
			if (Tess::DistanceTo(B, Q.P) < 150.0f)
			{
				++Inner;
				Shared += Pa.count({Q.P[0], Q.P[1]});
			}
		}
		R.True("Ground tessellation: points stay put when the patch moves a metre", Inner > 0 && Shared * 10 > Inner * 5);

		Tess::Params Capped;
		Capped.MaxTriangles = 5000;
		const Tess::Result Tc = Tess::Refine(Capped, V.size(), I.data(), I.size(), Get);
		R.True("Ground tessellation: the triangle cap holds", Tc.Truncated && Tc.Indices.size() / 3 <= 5000);
		Tess::Params Away;
		Away.Centre[2] = 5000.0f;
		R.True("Ground tessellation: nothing near, nothing refined", Tess::Refine(Away, V.size(), I.data(), I.size(), Get).Empty());
	}

	inline void RunAll(Reporter& R)
	{
		LatticeResolution(R);
		ChunkKeys(R);
		FaceGluing(R);
		Codec(R);
		Selection(R);
		WalkMerges(R);
		WalkOnSlowPc(R);
		UniformLodClosed(R);
		MixedLodClosed(R, 0.0, "Mixed LOD smooth sphere");
		MixedLodClosed(R, 1.5, "Mixed LOD stepped terrain");
		EditsClosedAndPersistent(R);
		RandomisedClosed(R);
		DeterminismAndCache(R);
		Clusters(R);
		FrustumPriority(R);
		EditBaking(R);
		HeightShell(R);
		ShoreClamp(R);
		FarShoreIsCheap(R);
		ShorePriority(R);
		EmptyChunksAreFree(R);
		GroundTessellation(R);
	}
} // namespace AV::Voxel::Tests
