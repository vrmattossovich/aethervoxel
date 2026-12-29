// Copyright AetherVoxel. All rights reserved.
//
// AVSurfaceNets.h — crack-free Surface Nets meshing of one chunk on the cube-sphere lattice.
//
// Surface Nets places one vertex in every cell whose corners change sign (the average of
// the zero crossings on its edges) and emits, for every lattice edge that changes sign, the
// polygon joining the vertices of the cells around that edge.
//
// Seams. Instead of Transvoxel's Marching Cubes transition tables (which do not apply to a
// dual method), seams use the adaptive dual-contouring rule (Ju et al. 2002, "minimal
// edges") on the 2:1-balanced leaf set:
//   1. Polygons are generated only around minimal edges: edges of the finest leaves that
//      touch them. An edge on a LOD boundary belongs to the finer side.
//   2. Around such an edge the polygon joins whatever cells meet there: four same-LOD cells,
//      or two fine and one or two coarse cells (a triangle or a quad), or three cells along
//      a cube-corner edge.
//   3. Field matching: a lattice point touched by a coarser leaf takes its value from the
//      coarser lattice (exact midpoint interpolation). A fine edge on a coarse face then
//      changes sign only where the coarse face does, so every coarse cell a seam polygon
//      references really has a vertex.
//   4. Each boundary edge is emitted by exactly one chunk: the one with the smallest key
//      among the same-LOD chunks around it.
//   5. Every vertex and value is computed from a face's true integer coordinates in a
//      canonical order, so two chunks that both need a cell's vertex get the same bits.
// The union of all chunk meshes is therefore a closed, consistently oriented surface: no
// cracks, no skirts, no T-junction gaps. Tools/VoxelTests checks this on whole planets.
//
// Thread safety: one Mesher per worker thread (it owns scratch buffers). Inputs are read-only.

#pragma once

#include "Pure/AVVoxelLattice.h"
#include "Pure/AVVoxelField.h"
#include "Pure/AVVoxelEdits.h"
#include "Pure/AVVoxelOctree.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <memory>
#include <mutex>
#include <unordered_map>
#include <vector>

namespace AV::Voxel
{
	struct ChunkMesh
	{
		ChunkKey Key;
		LodRing Ring;
		DVec3 Origin;                  // frame-local metres; centre of the chunk
		std::vector<DVec3> Positions;  // frame-local metres (exact, for welding and conversion)
		std::vector<float> Normals;    // 3 floats per vertex, frame-local axes, unit length
		std::vector<uint8_t> Materials; // 3 bytes per vertex: material, secondary, blend
		std::vector<uint32_t> Indices; // counter-clockwise seen from outside (right-handed)

		// Diagnostics
		int32_t RawSamples = 0;   // density evaluations this job
		int32_t SeamPolygons = 0; // polygons that join cells of another chunk
		int32_t MissingCells = 0; // polygons dropped because a cell had no vertex (should be 0)
		bool bGridFromCache = false;

		void Clear()
		{
			Positions.clear();
			Normals.clear();
			Materials.clear();
			Indices.clear();
			RawSamples = SeamPolygons = MissingCells = 0;
			bGridFromCache = false;
		}

		size_t MemoryBytes() const
		{
			return Positions.capacity() * sizeof(DVec3) + Normals.capacity() * sizeof(float) + Materials.capacity() + Indices.capacity() * sizeof(uint32_t);
		}
	};

	/**
	 * Remembers where the ground of a chunk column lies (DensityFunction::ColumnBounds), so chunks wholly in rock or
	 * wholly in the air are known to be empty without sampling 35^3 values. On a planet with 20 km between sea bed and
	 * peaks that is nine chunks in ten: a stack of about ten chunks over one patch of ground, all sharing one entry.
	 * Belongs to one density; thread-safe. A column is worked out once, by the first thread that asks.
	 */
	class ColumnBoundsCache
	{
	public:
		/** 1 = the density is air on the chunk's whole closed lattice, read at SampleLod (its own LOD or the next); -1 = solid; 0 = not known; or what Learn was told. */
		int32_t Sign(const CubeSphereLattice& Lattice, const DensityFunction& Density, const ChunkKey& Key, int32_t SampleLod)
		{
			const double Bottom = Lattice.Radius(double(Key.MinC())), Top = Lattice.Radius(double(Key.MinC() + Key.SizeLod0()));
			// The coarser column covers more ground than this chunk: careful, never wrong.
			const std::shared_ptr<Column> C = FindColumn(Lattice, Density, SampleLod > Key.Lod ? Key.Parent() : Key);
			if (Bottom >= C->Range.AirAbove)
			{
				return 1;
			}
			if (Top <= C->Range.SolidBelow)
			{
				return -1;
			}
			{
				const std::lock_guard<std::mutex> Lock(Mutex);
				const std::unordered_map<uint64_t, int8_t>& Map = Known[SampleLod > Key.Lod ? 1 : 0];
				const auto It = Map.find(Key.Pack());
				if (It != Map.end())
				{
					return It->second;
				}
			}
			if (Top > C->Range.TunnelBelow)
			{
				return 0;
			}
			// In the depths that tunnels reach.
			std::vector<DVec3> Dirs;
			Directions(Lattice, Key, Dirs);
			const int32_t Value = Density.NoTunnel(Dirs.data(), int32_t(Dirs.size()), Bottom, Top, SampleLod) ? -1 : 0;
			Learn(Key, SampleLod, Value);
			return Value;
		}

		/** Keep an answer. It holds for good, and a chunk is meshed again whenever a neighbour changes its LOD. */
		void Learn(const ChunkKey& Key, int32_t SampleLod, int32_t Value)
		{
			const std::lock_guard<std::mutex> Lock(Mutex);
			std::unordered_map<uint64_t, int8_t>& Map = Known[SampleLod > Key.Lod ? 1 : 0];
			if (Map.size() >= MaxKnown)
			{
				Map.clear();
			}
			Map[Key.Pack()] = int8_t(Value);
		}

	private:
		struct Column
		{
			std::once_flag Once;
			DensityFunction::ColumnRange Range;
		};

		static void Directions(const CubeSphereLattice& Lattice, const ChunkKey& Key, std::vector<DVec3>& Out)
		{
			Out.reserve(size_t(ChunkCells + 1) * (ChunkCells + 1));
			for (int64_t Y = 0; Y <= ChunkCells; ++Y)
			{
				for (int64_t X = 0; X <= ChunkCells; ++X)
				{
					Out.push_back(Lattice.Direction(Key.Face, double(Key.MinA() + X * Key.Step()), double(Key.MinB() + Y * Key.Step())));
				}
			}
		}

		std::shared_ptr<Column> FindColumn(const CubeSphereLattice& Lattice, const DensityFunction& Density, ChunkKey Key)
		{
			Key.Z = 0;
			std::shared_ptr<Column> C;
			{
				const std::lock_guard<std::mutex> Lock(Mutex);
				if (Columns.size() >= MaxColumns)
				{
					Columns.clear(); // threads that still use a column keep it alive
				}
				std::shared_ptr<Column>& Slot = Columns[Key.Pack()];
				if (!Slot)
				{
					Slot = std::make_shared<Column>();
				}
				C = Slot;
			}
			std::call_once(C->Once, [&]()
			{
				std::vector<DVec3> Dirs;
				Directions(Lattice, Key, Dirs);
				C->Range = Density.ColumnBounds(Dirs.data(), int32_t(Dirs.size()), Key.Lod);
			});
			return C;
		}

		static constexpr size_t MaxColumns = 100000; // about 12 MB
		static constexpr size_t MaxKnown = 200000;   // per map, about 8 MB
		std::mutex Mutex;
		std::unordered_map<uint64_t, std::shared_ptr<Column>> Columns;
		std::unordered_map<uint64_t, int8_t> Known[2]; // Sign where the ground's height doesn't tell, read at the chunk's own LOD and at the next
	};

	struct MeshRequest
	{
		const CubeSphereLattice* Lattice = nullptr;
		ChunkKey Key;
		LodRing Ring;
		const DensityFunction* Density = nullptr;
		const std::vector<EditOp>* Ops = nullptr; // sorted by Seq, from EditStore::Gather
		const std::vector<QSample>* CachedGrid = nullptr; // optional: grid from a previous job
		std::vector<QSample>* OutGrid = nullptr;          // optional: receives the grid to cache; left empty when none was needed
		ColumnBoundsCache* Bounds = nullptr;              // optional: skips the sampling of chunks without a surface; same result

		// Edit baking (a cache, never a change of the terrain's definition). A baked grid holds
		// this chunk's own-LOD in-face lattice values with every op of Seq <= BakedSeq already
		// applied, so a job applies only the newer ops to them. ApplyEdit works on the float
		// FieldValue in Seq order, so stopping after op S, storing the float and continuing
		// later gives the same bits as applying every op at once: baked and unbaked chunks
		// still share bit-identical seam vertices.
		const std::vector<FieldValue>* BakedGrid = nullptr; // GridCount values, or null
		uint64_t BakedSeq = 0;
		std::vector<FieldValue>* OutBakedGrid = nullptr; // optional: receives a new bake (all Ops applied)
		uint64_t* OutBakedSeq = nullptr;                 // ... and the highest Seq it contains

		// Shore clamp (off when ShoreBandVoxels <= 0 or there is no ocean). A coarse vertex
		// averages its cell's crossings, so over a gently sloping beach (a concave profile: flat
		// bed, then rising land) it sits up to a voxel above the true ground. At 8-64 m voxels
		// that lifts a dry sand strip over the shallows and hides the sea until finer chunks
		// stream in. A vertex within ShoreBandVoxels of its cell's voxel size of SeaRadius is
		// checked against the LOD 0 field at sea level straight below or above it:
		//   above the sea, but the field at sea level is air  -> the real bed is under water:
		//       moved to SeaRadius - max(distance, ShoreMinOffset);
		//   below the sea, but the field at sea level is solid -> the real ground is dry:
		//       moved to SeaRadius + max(-distance, ShoreMinOffset).
		// Never more than the band. A pure function of the cell (its true coordinates, LOD and
		// the field), so the chunks that share a seam cell still compute the same bits. Cells
		// that an edit op can reach, and steep faces (|n . up| < ShoreMinUp), are left alone.
		double SeaRadius = 0.0;       // metres from the body centre; <= 0 = no ocean
		double ShoreBandVoxels = 0.0; // band half-width in voxels of the cell's LOD
		double ShoreMinOffset = 0.3;  // metres: clamped ground clears the sea surface by at least this, but by no more
		                              // than ShoreMinOffsetVoxels of its cell: on a flat bank single LOD 0 vertices
		                              // a few mm on the wrong side stood 0.3 m up as little pyramids
		double ShoreMinUp = 0.5;      // cos of the steepest slope the clamp touches (60 degrees)
	};

	class SurfaceNetsMesher
	{
	public:
		/** In-face grid: lattice points [-1, 33]^3 of the chunk at its own LOD. */
		static constexpr int32_t GridDim = ChunkCells + 3;
		static constexpr int32_t GridCount = GridDim * GridDim * GridDim;

		/** Largest forced clearance of a clamped vertex, in voxels of its cell: a 1 in 16 slope. */
		static constexpr double ShoreMinOffsetVoxels = 0.06;

		bool Mesh(const MeshRequest& Req, ChunkMesh& Out)
		{
			Out.Clear();
			Out.Key = Req.Key;
			Out.Ring = Req.Ring;
			Setup(Req);
			const ChunkKey& K = Req.Key;
			Out.Origin = L->World(K.Face, double(K.MinA() + K.SizeLod0() / 2), double(K.MinB() + K.SizeLod0() / 2), double(K.MinC() + K.SizeLod0() / 2));

			if (Req.Bounds && !bHasOps && !Baked && HasNoSurface(*Req.Bounds))
			{
				return true;
			}

			FillGrid(Req, Out);
			if (Req.Bounds)
			{
				Req.Bounds->Learn(Key, Lod, GridSign());
			}
			if (Req.OutBakedGrid)
			{
				Bake(*Req.OutBakedGrid, Req.OutBakedSeq);
			}

			// Empty-chunk early out: no sign change anywhere on the chunk's closed lattice.
			bool bAnySolid = false, bAnyAir = false;
			Solid.resize(size_t(ChunkCells + 1) * (ChunkCells + 1) * (ChunkCells + 1));
			size_t SI = 0;
			for (int32_t Z = 0; Z <= ChunkCells; ++Z)
			{
				for (int32_t Y = 0; Y <= ChunkCells; ++Y)
				{
					for (int32_t X = 0; X <= ChunkCells; ++X)
					{
						const bool bSolid = V(X, Y, Z).Distance < 0.0f;
						Solid[SI++] = bSolid ? 1 : 0;
						(bSolid ? bAnySolid : bAnyAir) = true;
					}
				}
			}
			if (!(bAnySolid && bAnyAir))
			{
				Out.RawSamples = RawSamples;
				return true;
			}

			EmitEdges(Out);
			Out.RawSamples = RawSamples;
			return true;
		}

	private:
		struct Memo
		{
			FieldValue Value;
			uint32_t Gen = 0; // valid when equal to the mesher's current generation
		};

		struct RawKey
		{
			int64_t A, B, C;
			int32_t Face, Lod;
			bool operator==(const RawKey& O) const { return A == O.A && B == O.B && C == O.C && Face == O.Face && Lod == O.Lod; }
		};
		struct RawKeyHash
		{
			size_t operator()(const RawKey& K) const
			{
				return size_t(Mix64(uint64_t(K.A) ^ Mix64(uint64_t(K.B) ^ Mix64(uint64_t(K.C) ^ (uint64_t(K.Face) << 8 | uint64_t(K.Lod))))));
			}
		};

		/**
		 * True when every value the empty-chunk test below would read has the same sign. Those are this chunk's own closed
		 * lattice and, beside a coarser leaf, points of the next coarser lattice within the same footprint and radii.
		 */
		bool HasNoSurface(ColumnBoundsCache& Bounds)
		{
			const int32_t Own = Bounds.Sign(*L, *Density, Key, Lod);
			if (Own == 0 || Own == Mixed)
			{
				return false;
			}
			if (!bCoarserAround)
			{
				return true;
			}
			for (const int8_t N : Ring.Lod)
			{
				if (N > Lod + 1)
				{
					return false; // not 2:1 balanced: let the full path deal with it
				}
			}
			int32_t Coarse = Bounds.Sign(*L, *Density, Key, Lod + 1);
			if (Coarse == 0)
			{
				Coarse = CoarseSign();
				Bounds.Learn(Key, Lod + 1, Coarse);
			}
			return Coarse == Own;
		}

		/** Combines signs into 1 (all air), -1 (all solid) or, once both appear, Mixed. */
		static constexpr int32_t Mixed = 2;
		static int32_t Join(int32_t Sign, bool bSolid)
		{
			const int32_t S = bSolid ? -1 : 1;
			return Sign == 0 || Sign == S ? S : Mixed;
		}

		/** Sign of the points of the next coarser lattice on this chunk's closed block (17^3 samples). */
		int32_t CoarseSign()
		{
			constexpr int32_t N = ChunkCells / 2 + 1;
			ColumnDirs.clear();
			double Radii[N];
			for (int32_t Y = 0; Y < N; ++Y)
			{
				for (int32_t X = 0; X < N; ++X)
				{
					ColumnDirs.push_back(L->Direction(Key.Face, double(ExtA(2 * X)), double(ExtB(2 * Y))));
				}
				Radii[Y] = L->Radius(double(ExtC(2 * Y)));
			}
			ColumnOut.resize(size_t(N) * N * N);
			Density->SampleColumns(ColumnDirs.data(), N * N, Radii, N, Lod + 1, ColumnOut.data());
			RawSamples += N * N * N;
			const double Voxel = L->VoxelSize(Lod + 1);
			int32_t Sign = 0;
			for (size_t I = 0; I < ColumnOut.size() && Sign != Mixed; ++I)
			{
				Sign = Join(Sign, Quantize(ColumnOut[I], Voxel).Q < 0);
			}
			return Sign;
		}

		/** Sign of the grid on this chunk's closed block, without edits. */
		int32_t GridSign() const
		{
			int32_t Sign = 0;
			for (int32_t Z = 0; Z <= ChunkCells; ++Z)
			{
				for (int32_t Y = 0; Y <= ChunkCells; ++Y)
				{
					for (int32_t X = 0; X <= ChunkCells; ++X)
					{
						Sign = Join(Sign, Grid[size_t(GridIndex(X, Y, Z))].Q < 0);
						if (Sign == Mixed)
						{
							return Sign;
						}
					}
				}
			}
			return Sign;
		}

		// Memo of V over K-local lattice points [-2, 34]^3.
		static constexpr int32_t MemoLo = -2;
		static constexpr int32_t MemoDim = ChunkCells + 5;

		void Setup(const MeshRequest& Req)
		{
			L = Req.Lattice;
			Key = Req.Key;
			Ring = Req.Ring;
			Density = Req.Density;
			Ops = Req.Ops;
			Lod = Key.Lod;
			Step = Key.Step();
			VoxelSizeOwn = L->VoxelSize(Lod);
			RawSamples = 0;
			ShoreMoved = 0;
			SeaRadius = Req.SeaRadius;
			ShoreBandVoxels = Req.ShoreBandVoxels;
			ShoreMinOffset = Req.ShoreMinOffset;
			ShoreMinUp = Req.ShoreMinUp;
			bShoreClamp = SeaRadius > 0.0 && ShoreBandVoxels > 0.0 && Density != nullptr;
			// Generation counters instead of clearing ~0.7 MB of scratch per job.
			if (++Gen == 0)
			{
				MemoGrid.assign(MemoGrid.size(), Memo{});
				OwnVertexGen.assign(OwnVertexGen.size(), 0u);
				Gen = 1;
			}
			MemoGrid.resize(size_t(MemoDim) * MemoDim * MemoDim);
			OwnVertexGen.resize(size_t(ChunkCells) * ChunkCells * ChunkCells);
			OwnCellVertex.resize(size_t(ChunkCells) * ChunkCells * ChunkCells);
			bCoarserAround = Ring.HasCoarserNeighbour(Lod);
			bHasOps = Ops && !Ops->empty();
			Baked = (Req.BakedGrid && Req.BakedGrid->size() == size_t(GridCount)) ? Req.BakedGrid : nullptr;
			OwnOpsBegin = 0;
			if (Baked && bHasOps)
			{
				while (OwnOpsBegin < Ops->size() && (*Ops)[OwnOpsBegin].Seq <= Req.BakedSeq)
				{
					++OwnOpsBegin;
				}
			}
			RawCache.clear();
			ForeignCellVertex.clear();
			for (int32_t I = 0; I < 9; ++I)
			{
				FoldCache[I].TargetFace = -2; // not computed
			}
			// Fold from K's extended chart to each face it can reach (own face + 4 neighbours).
			for (int32_t I = 0; I < 6; ++I)
			{
				FaceToK[I] = FaceFold{};
				FaceToK[I].TargetFace = -1;
			}
			const double H = double(L->HalfCells), T = double(L->FaceCells);
			const double Probes[5][2] = {{H, H}, {-1.0, H}, {T + 1.0, H}, {H, -1.0}, {H, T + 1.0}};
			for (const auto& P : Probes)
			{
				const FaceFold F = L->FoldFor(Key.Face, P[0], P[1]);
				FaceToK[F.TargetFace] = F;
			}
		}

		// --- Coordinates -----------------------------------------------------------------------

		int64_t ExtA(int64_t X) const { return Key.MinA() + X * Step; }
		int64_t ExtB(int64_t Y) const { return Key.MinB() + Y * Step; }
		int64_t ExtC(int64_t Z) const { return Key.MinC() + Z * Step; }

		/** Fold of the face region (-1, 0, +1 per tangential axis) a K-local point lies in. */
		const FaceFold& FoldOf(double ExtAVal, double ExtBVal)
		{
			const double T = double(L->FaceCells);
			const int32_t IU = ExtAVal < 0.0 ? 0 : (ExtAVal > T ? 2 : 1);
			const int32_t IV = ExtBVal < 0.0 ? 0 : (ExtBVal > T ? 2 : 1);
			FaceFold& F = FoldCache[IU + 3 * IV];
			if (F.TargetFace == -2)
			{
				F = L->FoldFor(Key.Face, ExtAVal, ExtBVal);
			}
			return F;
		}

		bool InFace(int64_t A, int64_t B) const { return A >= 0 && A <= L->FaceCells && B >= 0 && B <= L->FaceCells; }

		// --- Field -----------------------------------------------------------------------------

		static int32_t GridIndex(int32_t X, int32_t Y, int32_t Z) { return (X + 1) + GridDim * ((Y + 1) + GridDim * (Z + 1)); }

		void FillGrid(const MeshRequest& Req, ChunkMesh& Out)
		{
			if (Req.CachedGrid && Req.CachedGrid->size() == size_t(GridCount))
			{
				Grid = *Req.CachedGrid;
				Out.bGridFromCache = true;
			}
			else
			{
				Grid.assign(size_t(GridCount), QSample{});
				const double Voxel = L->VoxelSize(Lod);
				// One column call: in-face directions x the chunk's 35 radii.
				ColumnDirs.clear();
				ColumnIndex.clear();
				for (int32_t Y = -1; Y <= ChunkCells + 1; ++Y)
				{
					for (int32_t X = -1; X <= ChunkCells + 1; ++X)
					{
						const int64_t A = ExtA(X), B = ExtB(Y);
						if (InFace(A, B))
						{
							ColumnDirs.push_back(L->Direction(Key.Face, double(A), double(B)));
							ColumnIndex.push_back(GridIndex(X, Y, -1));
						}
					}
				}
				double Radii[GridDim];
				for (int32_t Z = -1; Z <= ChunkCells + 1; ++Z)
				{
					Radii[Z + 1] = L->Radius(double(ExtC(Z)));
				}
				const int32_t NumDirs = int32_t(ColumnDirs.size());
				ColumnOut.resize(size_t(NumDirs) * GridDim);
				Density->SampleColumns(ColumnDirs.data(), NumDirs, Radii, GridDim, Lod, ColumnOut.data());
				RawSamples += NumDirs * GridDim;
				for (int32_t Z = 0; Z < GridDim; ++Z)
				{
					for (int32_t D = 0; D < NumDirs; ++D)
					{
						Grid[size_t(ColumnIndex[size_t(D)] + Z * GridDim * GridDim)] = Quantize(ColumnOut[size_t(Z * NumDirs + D)], Voxel);
					}
				}
			}
			if (Req.OutGrid)
			{
				*Req.OutGrid = Grid;
			}
		}

		/** Field value at a true lattice point on lattice LOD Lv (edits applied). */
		FieldValue Field(int32_t Face, int64_t A, int64_t B, int64_t C, int32_t Lv, bool bFromGrid, int32_t GX, int32_t GY, int32_t GZ)
		{
			const double Voxel = L->VoxelSize(Lv);
			QSample Q;
			if (bFromGrid)
			{
				return OwnValue(GX, GY, GZ, Face, A, B, C);
			}
			else
			{
				const RawKey RK{A, B, C, Face, Lv};
				auto It = RawCache.find(RK);
				if (It == RawCache.end())
				{
					const DVec3 Dir = L->Direction(Face, double(A), double(B));
					const double Rad = L->Radius(double(C));
					VoxelSample S;
					Density->SampleColumns(&Dir, 1, &Rad, 1, Lv, &S);
					Q = Quantize(S, Voxel);
					++RawSamples;
					RawCache.emplace(RK, Q);
				}
				else
				{
					Q = It->second;
				}
			}
			FieldValue V = Dequantize(Q, Voxel);
			if (Ops && !Ops->empty())
			{
				const DVec3 P = L->World(Face, double(A), double(B), double(C));
				for (const EditOp& Op : *Ops)
				{
					ApplyEdit(Op, P, L->Unit, Voxel, V);
				}
			}
			return V;
		}

		/**
		 * Value of an in-face lattice point of this chunk's own grid (own LOD), edits applied:
		 * the baked value plus the ops newer than the bake, or the base value plus every op.
		 */
		FieldValue OwnValue(int32_t GX, int32_t GY, int32_t GZ, int32_t Face, int64_t A, int64_t B, int64_t C) const
		{
			const size_t I = size_t(GridIndex(GX, GY, GZ));
			FieldValue V = Baked ? (*Baked)[I] : Dequantize(Grid[I], VoxelSizeOwn);
			const size_t Begin = Baked ? OwnOpsBegin : 0;
			if (bHasOps && Begin < Ops->size())
			{
				const DVec3 P = L->World(Face, double(A), double(B), double(C));
				for (size_t K = Begin; K < Ops->size(); ++K)
				{
					ApplyEdit((*Ops)[K], P, L->Unit, VoxelSizeOwn, V);
				}
			}
			return V;
		}

		/** Every in-face own-grid value with all ops applied (out-of-face entries are unused). */
		void Bake(std::vector<FieldValue>& Out, uint64_t* OutSeq) const
		{
			Out.assign(size_t(GridCount), FieldValue{});
			for (int32_t Z = -1; Z <= ChunkCells + 1; ++Z)
			{
				for (int32_t Y = -1; Y <= ChunkCells + 1; ++Y)
				{
					for (int32_t X = -1; X <= ChunkCells + 1; ++X)
					{
						const int64_t A = ExtA(X), B = ExtB(Y);
						if (InFace(A, B))
						{
							Out[size_t(GridIndex(X, Y, Z))] = OwnValue(X, Y, Z, Key.Face, A, B, ExtC(Z));
						}
					}
				}
			}
			if (OutSeq)
			{
				*OutSeq = (Ops && !Ops->empty()) ? Ops->back().Seq : 0;
			}
		}

		/** Ring LOD of the region containing K-local cell (CX, CY, CZ). */
		int32_t RegionLod(int64_t CX, int64_t CY, int64_t CZ) const
		{
			return Ring.Get(int32_t(FloorDiv(CX, 16)), int32_t(FloorDiv(CY, 16)), int32_t(FloorDiv(CZ, 16)));
		}

		/**
		 * Map a cell given in some face's true coordinates (LOD 0 units, minimum corner) to this
		 * chunk's K-local cell coordinates, through the fold that reaches that face from K.
		 * Near K only K's own face and its four edge neighbours occur.
		 */
		bool TrueCellToLocal(int32_t Face, int64_t A, int64_t B, int64_t C, int64_t& OutX, int64_t& OutY, int64_t& OutZ) const
		{
			const FaceFold& F = FaceToK[Face];
			if (!F.IsValid())
			{
				return false;
			}
			// Invert the cell centre, doubled to stay integral: 2e = M^T (2t - 2T).
			const int64_t DA = 2 * A + Step - 2 * F.T0, DB = 2 * B + Step - 2 * F.T1;
			const int64_t EA2 = F.M00 * DA + F.M10 * DB;
			const int64_t EB2 = F.M01 * DA + F.M11 * DB;
			OutX = FloorDiv(FloorDiv(EA2, 2) - Key.MinA(), Step);
			OutY = FloorDiv(FloorDiv(EB2, 2) - Key.MinB(), Step);
			OutZ = FloorDiv(C - Key.MinC(), Step);
			return true;
		}

		/**
		 * Lattice LOD that defines the value at a lattice point: the coarsest leaf touching it.
		 * Evaluated in every face chart that contains the point, so it does not depend on which
		 * chunk asks (an extended chart is wrong next to a cube corner: cells of the third face
		 * appear there as the nonexistent diagonal quadrant).
		 */
		int32_t LodAround(int32_t Face, int64_t A, int64_t B, int64_t C) const
		{
			const int64_t T = L->FaceCells;
			int32_t Charts[3] = {Face, -1, -1};
			int64_t As[3] = {A, 0, 0}, Bs[3] = {B, 0, 0};
			int32_t NumFaces = 1;
			auto AddNeighbour = [&](int64_t OA, int64_t OB)
			{
				const FaceFold F = L->FoldFor(Face, double(OA), double(OB));
				if (F.IsValid())
				{
					Charts[NumFaces] = F.TargetFace;
					F.Apply(A, B, As[NumFaces], Bs[NumFaces]);
					++NumFaces;
				}
			};
			if (A == 0) { AddNeighbour(-1, (std::min)((std::max)(B, int64_t(1)), T - 1)); }
			if (A == T) { AddNeighbour(T + 1, (std::min)((std::max)(B, int64_t(1)), T - 1)); }
			if (B == 0) { AddNeighbour((std::min)((std::max)(A, int64_t(1)), T - 1), -1); }
			if (B == T) { AddNeighbour((std::min)((std::max)(A, int64_t(1)), T - 1), T + 1); }

			int32_t Best = -1;
			for (int32_t I = 0; I < NumFaces; ++I)
			{
				for (int32_t O = 0; O < 8; ++O)
				{
					const int64_t CA = As[I] - ((O & 1) ? 0 : Step);
					const int64_t CB = Bs[I] - (((O >> 1) & 1) ? 0 : Step);
					const int64_t CC = C - (((O >> 2) & 1) ? 0 : Step);
					if (CA < 0 || CA >= T || CB < 0 || CB >= T)
					{
						continue; // not a cell of this face; another chart covers it
					}
					int64_t X, Y, Z;
					if (TrueCellToLocal(Charts[I], CA, CB, CC, X, Y, Z))
					{
						Best = (std::max)(Best, RegionLod(X, Y, Z));
					}
				}
			}
			return Best < Lod ? Lod : Best;
		}

		/** Field value at a true lattice point on lattice LOD Lv, using the grid when possible. */
		FieldValue FieldTrue(int32_t Face, int64_t A, int64_t B, int64_t C, int32_t Lv)
		{
			if (Lv == Lod && Face == Key.Face)
			{
				const int64_t X = (A - Key.MinA()) / Step, Y = (B - Key.MinB()) / Step, Z = (C - Key.MinC()) / Step;
				if (X >= -1 && X <= ChunkCells + 1 && Y >= -1 && Y <= ChunkCells + 1 && Z >= -1 && Z <= ChunkCells + 1)
				{
					return Field(Face, A, B, C, Lv, true, int32_t(X), int32_t(Y), int32_t(Z));
				}
			}
			return Field(Face, A, B, C, Lv, false, 0, 0, 0);
		}

		/** Matched field value at a true lattice point (on this chunk's LOD lattice). */
		FieldValue VTrue(int32_t Face, int64_t A, int64_t B, int64_t C, bool bInterior)
		{
			const int32_t Ls = bInterior ? Lod : LodAround(Face, A, B, C);
			if (Ls <= Lod)
			{
				return FieldTrue(Face, A, B, C, Lod);
			}
			// Coarser lattice (Lod + 1 under 2:1 balance). Odd coordinates lie strictly between
			// two coarse points of the same face chart; average them in a chart-independent order.
			const int64_t S2 = Step * 2;
			const bool OA = FloorDiv(A, Step) % 2 != 0, OB = FloorDiv(B, Step) % 2 != 0, OC = FloorDiv(C, Step) % 2 != 0;
			struct Corner
			{
				int64_t A, B, C;
				DVec3 W;
			};
			Corner Cs[8];
			int32_t N = 0;
			for (int32_t DC = OC ? -1 : 0; DC <= (OC ? 1 : 0); DC += 2)
			{
				for (int32_t DB = OB ? -1 : 0; DB <= (OB ? 1 : 0); DB += 2)
				{
					for (int32_t DA = OA ? -1 : 0; DA <= (OA ? 1 : 0); DA += 2)
					{
						Corner& Co = Cs[N++];
						Co.A = A + DA * Step;
						Co.B = B + DB * Step;
						Co.C = C + DC * Step;
						Co.W = L->World(Face, double(Co.A), double(Co.B), double(Co.C));
					}
				}
			}
			(void)S2;
			auto Less = [](const Corner& X, const Corner& Y)
			{
				return X.W.X != Y.W.X ? X.W.X < Y.W.X : (X.W.Y != Y.W.Y ? X.W.Y < Y.W.Y : X.W.Z < Y.W.Z);
			};
			for (int32_t I = 1; I < N; ++I) // insertion sort, N <= 8
			{
				for (int32_t J = I; J > 0 && Less(Cs[J], Cs[J - 1]); --J)
				{
					std::swap(Cs[J], Cs[J - 1]);
				}
			}
			FieldValue Vals[8];
			for (int32_t I = 0; I < N; ++I)
			{
				Vals[I] = FieldTrue(Face, Cs[I].A, Cs[I].B, Cs[I].C, Ls);
			}
			FieldValue Result = Vals[0];
			for (int32_t I = 1; I < N; ++I)
			{
				if (Vals[I].Distance < Result.Distance)
				{
					Result = Vals[I];
				}
			}
			Result.Distance = PairwiseMean(Vals, N);
			return Result;
		}

		/** Matched field value at a K-local lattice point (memoised). */
		const FieldValue& V(int32_t X, int32_t Y, int32_t Z)
		{
			Memo& M = MemoGrid[size_t((X - MemoLo) + MemoDim * ((Y - MemoLo) + MemoDim * (Z - MemoLo)))];
			if (M.Gen != Gen)
			{
				const int64_t EA = ExtA(X), EB = ExtB(Y);
				if (InFace(EA, EB) && X >= -1 && X <= ChunkCells + 1 && Y >= -1 && Y <= ChunkCells + 1 && Z >= -1 && Z <= ChunkCells + 1 &&
					(!bCoarserAround || (X > 0 && X < ChunkCells && Y > 0 && Y < ChunkCells && Z > 0 && Z < ChunkCells)))
				{
					// Fast path: the value comes from this chunk's own grid at its own LOD.
					M.Value = OwnValue(X, Y, Z, Key.Face, EA, EB, ExtC(Z));
				}
				else
				{
					const FaceFold& F = FoldOf(double(EA), double(EB));
					int64_t TA, TB;
					F.Apply(EA, EB, TA, TB);
					M.Value = VTrue(F.TargetFace, TA, TB, ExtC(Z), !bCoarserAround);
				}
				M.Gen = Gen;
			}
			return M.Value;
		}

		static float PairwiseMean(const FieldValue* Vals, int32_t N)
		{
			if (N == 1) { return Vals[0].Distance; }
			if (N == 2) { return (Vals[0].Distance + Vals[1].Distance) * 0.5f; }
			if (N == 4) { return ((Vals[0].Distance + Vals[1].Distance) + (Vals[2].Distance + Vals[3].Distance)) * 0.25f; }
			return (((Vals[0].Distance + Vals[1].Distance) + (Vals[2].Distance + Vals[3].Distance)) +
				((Vals[4].Distance + Vals[5].Distance) + (Vals[6].Distance + Vals[7].Distance))) * 0.125f;
		}

		// --- Cell vertices ---------------------------------------------------------------------

		/**
		 * Vertex of a cell given in K-local coordinates at lattice LOD Lv (Lod or Lod + 1).
		 * Returns the output vertex index, or -1 if the cell has no vertex or does not exist.
		 */
		int32_t CellVertex(int32_t Lv, int32_t CX, int32_t CY, int32_t CZ, ChunkMesh& Out)
		{
			int32_t* Slot = nullptr;
			uint64_t ForeignKey = 0;
			if (Lv == Lod && CX >= 0 && CX < ChunkCells && CY >= 0 && CY < ChunkCells && CZ >= 0 && CZ < ChunkCells)
			{
				const size_t I = size_t(CX + ChunkCells * (CY + ChunkCells * CZ));
				Slot = &OwnCellVertex[I];
				if (OwnVertexGen[I] == Gen)
				{
					return *Slot;
				}
				OwnVertexGen[I] = Gen;
			}
			else
			{
				ForeignKey = (uint64_t(uint32_t(Lv - Lod)) << 60) | (uint64_t(uint32_t(CX + 64) & 0xFFFFF) << 40) |
					(uint64_t(uint32_t(CY + 64) & 0xFFFFF) << 20) | uint64_t(uint32_t(CZ + 64) & 0xFFFFF);
				auto It = ForeignCellVertex.find(ForeignKey);
				if (It != ForeignCellVertex.end())
				{
					return It->second;
				}
			}
			const int32_t Index = ComputeCellVertex(Lv, CX, CY, CZ, Out);
			if (Slot)
			{
				*Slot = Index;
			}
			else
			{
				ForeignCellVertex.emplace(ForeignKey, Index);
			}
			return Index;
		}

		int32_t ComputeCellVertex(int32_t Lv, int32_t CX, int32_t CY, int32_t CZ, ChunkMesh& Out)
		{
			const int32_t M = 1 << (Lv - Lod); // cell size in K-local units
			const int64_t S = int64_t(M) * Step; // cell size in LOD 0 units
			// K-local corners and their true coordinates.
			const int32_t X0 = CX * M, Y0 = CY * M, Z0 = CZ * M;
			const double MidA = double(ExtA(X0)) + 0.5 * double(S);
			const double MidB = double(ExtB(Y0)) + 0.5 * double(S);
			const FaceFold& F = FoldOf(MidA, MidB);
			if (!F.IsValid())
			{
				return -1;
			}
			int64_t BaseA = INT64_MAX, BaseB = INT64_MAX;
			for (int32_t O = 0; O < 4; ++O)
			{
				int64_t TA, TB;
				F.Apply(ExtA(X0 + (O & 1) * M), ExtB(Y0 + ((O >> 1) & 1) * M), TA, TB);
				BaseA = (std::min)(BaseA, TA);
				BaseB = (std::min)(BaseB, TB);
			}
			const int64_t BaseC = ExtC(Z0);

			// Corner values in canonical (true) order: index = tx + 2 ty + 4 tz.
			float D[8];
			FieldValue Vals[8];
			for (int32_t T = 0; T < 8; ++T)
			{
				const int64_t TA = BaseA + (T & 1) * S, TB = BaseB + ((T >> 1) & 1) * S;
				int64_t EA, EB;
				F.Invert(TA, TB, EA, EB);
				const int32_t LX = int32_t((EA - Key.MinA()) / Step);
				const int32_t LY = int32_t((EB - Key.MinB()) / Step);
				const int32_t LZ = Z0 + ((T >> 2) & 1) * M;
				Vals[T] = V(LX, LY, LZ);
				D[T] = Vals[T].Distance;
			}

			// Surface Nets vertex: mean of the zero crossings on the 12 cell edges.
			static constexpr int32_t Edges[12][2] = {
				{0, 1}, {2, 3}, {4, 5}, {6, 7}, // along a
				{0, 2}, {1, 3}, {4, 6}, {5, 7}, // along b
				{0, 4}, {1, 5}, {2, 6}, {3, 7}, // along c
			};
			double SX = 0.0, SY = 0.0, SZ = 0.0;
			int32_t Crossings = 0;
			for (const auto& E : Edges)
			{
				const float D0 = D[E[0]], D1 = D[E[1]];
				if ((D0 < 0.0f) == (D1 < 0.0f))
				{
					continue;
				}
				// Clamped off the corners: the vertex then lies strictly inside the cell, so two
				// cells never share a vertex position (a value of exactly 0 would otherwise put
				// the crossing on a corner shared by up to eight cells).
				const double T = std::clamp(double(D0) / (double(D0) - double(D1)), 1.0 / 1024.0, 1.0 - 1.0 / 1024.0);
				const double P0[3] = {double(E[0] & 1), double((E[0] >> 1) & 1), double((E[0] >> 2) & 1)};
				const double P1[3] = {double(E[1] & 1), double((E[1] >> 1) & 1), double((E[1] >> 2) & 1)};
				SX += P0[0] + (P1[0] - P0[0]) * T;
				SY += P0[1] + (P1[1] - P0[1]) * T;
				SZ += P0[2] + (P1[2] - P0[2]) * T;
				++Crossings;
			}
			if (Crossings == 0)
			{
				return -1;
			}
			const double U = SX / Crossings, W = SY / Crossings, Hh = SZ / Crossings; // in [0, 1]
			const double Sd = double(S);
			const double PA = double(BaseA) + U * Sd, PB = double(BaseB) + W * Sd, PC = double(BaseC) + Hh * Sd;

			// Gradient of the trilinear interpolant (per cell unit), then to world via J^-T.
			const double GX = (1 - W) * (1 - Hh) * (D[1] - D[0]) + W * (1 - Hh) * (D[3] - D[2]) + (1 - W) * Hh * (D[5] - D[4]) + W * Hh * (D[7] - D[6]);
			const double GY = (1 - U) * (1 - Hh) * (D[2] - D[0]) + U * (1 - Hh) * (D[3] - D[1]) + (1 - U) * Hh * (D[6] - D[4]) + U * Hh * (D[7] - D[5]);
			const double GZ = (1 - U) * (1 - W) * (D[4] - D[0]) + U * (1 - W) * (D[5] - D[1]) + (1 - U) * W * (D[6] - D[2]) + U * W * (D[7] - D[3]);
			const int32_t Face = F.TargetFace;
			const double H = 0.25 * Sd;
			const DVec3 JA = (L->World(Face, PA + H, PB, PC) - L->World(Face, PA - H, PB, PC)) / (2.0 * H) * Sd;
			const DVec3 JB = (L->World(Face, PA, PB + H, PC) - L->World(Face, PA, PB - H, PC)) / (2.0 * H) * Sd;
			const DVec3 JC = (L->World(Face, PA, PB, PC + H) - L->World(Face, PA, PB, PC - H)) / (2.0 * H) * Sd;
			// J^-T g = (g_a (JB x JC) + g_b (JC x JA) + g_c (JA x JB)) / det(J)
			DVec3 N = Cross(JB, JC) * GX + Cross(JC, JA) * GY + Cross(JA, JB) * GZ;
			const double Det = AV::Dot(JA, Cross(JB, JC));
			N = (Det < 0.0 ? -N : N).Normalized();
			if (N.LengthSquared() == 0.0)
			{
				N = L->World(Face, PA, PB, PC).Normalized();
			}

			// Material: the solid corner nearest the surface (ties: first in canonical order).
			// The deepest corner would sit up to a voxel below ground, under the topsoil, so far
			// LODs (8 m voxels) showed strata instead of grass. Falls back to the most solid one.
			int32_t Best = -1;
			for (int32_t T = 0; T < 8; ++T)
			{
				if (D[T] < 0.0 && (Best < 0 || D[T] > D[Best]))
				{
					Best = T;
				}
			}
			if (Best < 0)
			{
				Best = 0;
				for (int32_t T = 1; T < 8; ++T)
				{
					if (D[T] < D[Best])
					{
						Best = T;
					}
				}
			}

			DVec3 Pos = L->World(Face, PA, PB, PC);
			if (bShoreClamp)
			{
				ShoreClamp(Pos, N, Lv, Face, BaseA, BaseB, BaseC, S);
			}

			const int32_t Index = int32_t(Out.Positions.size());
			Out.Positions.push_back(Pos);
			Out.Normals.push_back(float(N.X));
			Out.Normals.push_back(float(N.Y));
			Out.Normals.push_back(float(N.Z));
			Out.Materials.push_back(Vals[Best].Material);
			Out.Materials.push_back(Vals[Best].Secondary);
			Out.Materials.push_back(Vals[Best].Blend);
			return Index;
		}

		/** MeshRequest's shore clamp for one cell vertex (see there). Counts into ShoreMoved. */
		void ShoreClamp(DVec3& Pos, const DVec3& N, int32_t Lv, int32_t Face, int64_t BaseA, int64_t BaseB, int64_t BaseC, int64_t S)
		{
			const double R = Pos.Length();
			if (R <= 0.0)
			{
				return;
			}
			const double Band = ShoreBandVoxels * L->VoxelSize(Lv);
			const double Off = R - SeaRadius;
			if (Off == 0.0 || std::fabs(Off) > Band)
			{
				return;
			}
			const DVec3 Up = Pos / R;
			if (AV::Dot(N, Up) < ShoreMinUp)
			{
				return; // cliffs and overhangs: a radial move would bend the face
			}
			if (bHasOps)
			{
				// Player edits rule here: skip any cell an op can reach. The ops that reach a
				// corner are in every gathered list that reads that corner, so the chunks sharing
				// this cell agree.
				const double Unit = L->Unit;
				for (int32_t T = 0; T < 8; ++T)
				{
					const DVec3 C = L->World(Face, double(BaseA + (T & 1) * S), double(BaseB + ((T >> 1) & 1) * S), double(BaseC + ((T >> 2) & 1) * S));
					for (const EditOp& Op : *Ops)
					{
						if ((C - Op.Centre).Length() < Op.RegionRadius(Unit))
						{
							return;
						}
					}
				}
			}
			// The LOD 0 field, sampled the way LOD 0 chunks sample it. Far off without its smallest features:
			// a coarse chunk's shoreline runs through more places than there is time to work those out for.
			VoxelSample Sea;
			Density->SampleColumns(&Up, 1, &SeaRadius, 1, Lv > DensityFunction::NearLods ? DensityFunction::FarFinest : 0, &Sea);
			const double D = double(Sea.Distance);
			const double MinOffset = (std::min)(ShoreMinOffset, ShoreMinOffsetVoxels * L->VoxelSize(Lv));
			double NewR = R;
			if (Off > 0.0 && D > 0.0)
			{
				NewR = SeaRadius - (std::max)(D, MinOffset);
			}
			else if (Off < 0.0 && D < 0.0)
			{
				NewR = SeaRadius + (std::max)(-D, MinOffset);
			}
			else
			{
				return;
			}
			NewR = std::clamp(NewR, R - Band, R + Band);
			Pos = Up * NewR;
			++ShoreMoved;
		}

	public:
		/** Vertices the shore clamp moved in the last Mesh() call (diagnostics). */
		int32_t LastShoreMoved() const { return ShoreMoved; }

	private:
		// --- Polygons --------------------------------------------------------------------------

		void EmitEdges(ChunkMesh& Out)
		{
			const uint64_t Self = Key.Pack();
			for (int32_t K = 0; K < 3; ++K)
			{
				const int32_t K1 = (K + 1) % 3, K2 = (K + 2) % 3;
				int32_t P[3];
				for (P[K2] = 0; P[K2] <= ChunkCells; ++P[K2])
				{
					for (P[K1] = 0; P[K1] <= ChunkCells; ++P[K1])
					{
						constexpr int32_t D = ChunkCells + 1;
						const int32_t Stride = K == 0 ? 1 : (K == 1 ? D : D * D);
						P[K] = 0;
						int32_t Index = P[0] + D * (P[1] + D * P[2]);
						for (; P[K] < ChunkCells; ++P[K], Index += Stride)
						{
							const uint8_t S0 = Solid[size_t(Index)];
							if (S0 == Solid[size_t(Index + Stride)])
							{
								continue;
							}
							EmitEdge(P, K, K1, K2, S0 != 0, Self, Out);
						}
					}
				}
			}
		}

		void EmitEdge(const int32_t* P, int32_t K, int32_t K1, int32_t K2, bool bLowSolid, uint64_t Self, ChunkMesh& Out)
		{
			static constexpr int32_t Quad[4][2] = {{-1, -1}, {0, -1}, {0, 0}, {-1, 0}}; // CCW about +K
			int32_t Cells[4][3];
			bool bInterior = true;
			for (int32_t I = 0; I < 4; ++I)
			{
				Cells[I][K] = P[K];
				Cells[I][K1] = P[K1] + Quad[I][0];
				Cells[I][K2] = P[K2] + Quad[I][1];
				for (int32_t A = 0; A < 3; ++A)
				{
					bInterior &= Cells[I][A] >= 0 && Cells[I][A] < ChunkCells;
				}
			}

			int32_t Verts[4];
			bool bSeam = false;
			if (bInterior)
			{
				for (int32_t I = 0; I < 4; ++I)
				{
					Verts[I] = CellVertex(Lod, Cells[I][0], Cells[I][1], Cells[I][2], Out);
				}
			}
			else
			{
				int32_t Lods[4];
				uint64_t Owner = UINT64_MAX;
				for (int32_t I = 0; I < 4; ++I)
				{
					Lods[I] = RegionLod(Cells[I][0], Cells[I][1], Cells[I][2]);
					if (Lods[I] >= 0 && Lods[I] < Lod)
					{
						return; // a finer leaf subdivides this edge: it emits the polygon
					}
					if (Lods[I] == Lod)
					{
						Owner = (std::min)(Owner, ChunkOfCell(Cells[I]));
					}
				}
				if (Owner != Self)
				{
					return;
				}
				for (int32_t I = 0; I < 4; ++I)
				{
					if (Lods[I] == Lod)
					{
						Verts[I] = CellVertex(Lod, Cells[I][0], Cells[I][1], Cells[I][2], Out);
					}
					else if (Lods[I] == Lod + 1)
					{
						Verts[I] = CellVertex(Lod + 1, int32_t(FloorDiv(Cells[I][0], 2)), int32_t(FloorDiv(Cells[I][1], 2)), int32_t(FloorDiv(Cells[I][2], 2)), Out);
						bSeam = true;
					}
					else
					{
						Verts[I] = Lods[I] == RingAbsent ? -3 : -1; // -3: no cell exists (cube corner)
					}
				}
				bSeam = true;
			}

			// Collapse to the distinct cells around the edge (2:1 seams give triangles).
			int32_t Poly[4];
			int32_t N = 0;
			for (int32_t I = 0; I < 4; ++I)
			{
				if (Verts[I] == -3)
				{
					continue;
				}
				if (Verts[I] < 0)
				{
					++Out.MissingCells;
					return;
				}
				if (N > 0 && Poly[N - 1] == Verts[I])
				{
					continue;
				}
				Poly[N++] = Verts[I];
			}
			if (N > 1 && Poly[0] == Poly[N - 1])
			{
				--N;
			}
			if (N < 3)
			{
				return;
			}
			if (bSeam)
			{
				++Out.SeamPolygons;
			}
			// Low endpoint solid: surface faces +K, the CCW order already faces +K.
			auto Tri = [&](int32_t A, int32_t B, int32_t C)
			{
				Out.Indices.push_back(uint32_t(A));
				if (bLowSolid)
				{
					Out.Indices.push_back(uint32_t(B));
					Out.Indices.push_back(uint32_t(C));
				}
				else
				{
					Out.Indices.push_back(uint32_t(C));
					Out.Indices.push_back(uint32_t(B));
				}
			};
			if (N == 3)
			{
				Tri(Poly[0], Poly[1], Poly[2]);
				return;
			}
			// Split the quad along its shorter diagonal.
			const double D02 = (Out.Positions[size_t(Poly[0])] - Out.Positions[size_t(Poly[2])]).LengthSquared();
			const double D13 = (Out.Positions[size_t(Poly[1])] - Out.Positions[size_t(Poly[3])]).LengthSquared();
			if (D02 <= D13)
			{
				Tri(Poly[0], Poly[1], Poly[2]);
				Tri(Poly[0], Poly[2], Poly[3]);
			}
			else
			{
				Tri(Poly[1], Poly[2], Poly[3]);
				Tri(Poly[1], Poly[3], Poly[0]);
			}
		}

		/** Packed key of the same-LOD chunk that contains a K-local cell (folded across faces). */
		uint64_t ChunkOfCell(const int32_t* C)
		{
			const double CA = double(ExtA(C[0])) + 0.5 * double(Step);
			const double CB = double(ExtB(C[1])) + 0.5 * double(Step);
			const FaceFold& F = FoldOf(CA, CB);
			double FA, FB;
			F.ApplyD(CA, CB, FA, FB);
			const int64_t S = L->ChunkSize(Lod);
			const ChunkKey CK{uint8_t(F.TargetFace), uint8_t(Lod), int32_t(FloorDiv(int64_t(std::floor(FA)), S)), int32_t(FloorDiv(int64_t(std::floor(FB)), S)),
				int32_t(FloorDiv(ExtC(C[2]), S))};
			return CK.Pack();
		}

		const CubeSphereLattice* L = nullptr;
		ChunkKey Key;
		LodRing Ring;
		const DensityFunction* Density = nullptr;
		const std::vector<EditOp>* Ops = nullptr;
		int32_t Lod = 0;
		int64_t Step = 1;
		int32_t RawSamples = 0;

		std::vector<QSample> Grid;
		std::vector<DVec3> ColumnDirs;
		std::vector<int32_t> ColumnIndex;
		std::vector<VoxelSample> ColumnOut;
		std::vector<Memo> MemoGrid;
		std::unordered_map<RawKey, QSample, RawKeyHash> RawCache;
		std::vector<int32_t> OwnCellVertex;
		std::vector<uint32_t> OwnVertexGen;
		std::vector<uint8_t> Solid; // sign of V over the closed chunk lattice [0, 32]^3
		uint32_t Gen = 0;
		bool bCoarserAround = false;
		bool bHasOps = false;
		const std::vector<FieldValue>* Baked = nullptr;
		size_t OwnOpsBegin = 0;
		double VoxelSizeOwn = 1.0;
		bool bShoreClamp = false;
		double SeaRadius = 0.0;
		double ShoreBandVoxels = 0.0;
		double ShoreMinOffset = 0.3;
		double ShoreMinUp = 0.5;
		int32_t ShoreMoved = 0;
		std::unordered_map<uint64_t, int32_t> ForeignCellVertex;
		FaceFold FoldCache[9];
		FaceFold FaceToK[6];
	};
} // namespace AV::Voxel
