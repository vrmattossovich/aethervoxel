// Copyright AetherVoxel. All rights reserved.
//
// AVHeightShell.h — the planet as a heightfield, for views from high altitude and orbit.
//
// Why
//   Voxel chunks are 3D: the streamed shell needs radial layers wherever mountains are tall,
//   and at orbital speeds (up to 20 km/s) the octree cannot refine fast enough. Above the
//   handoff altitude the terrain is drawn as a heightfield shell instead: a quadtree of 2D
//   patches over the six cube faces, with no caves or overhangs (invisible from there).
//
// Patches
//   A patch reuses the voxel ChunkKey with Z = 0: (face, lod, x, y) covers exactly the face
//   area of the voxel chunk column (face, lod, x, y, *) with 32 x 32 cells of the voxel size at
//   that LOD. The patch quadtree is the octree's tangential part, so the roots are the same
//   RootsPerFace^2 nodes per face and every grid point has integer lattice coordinates: two
//   patches that share an edge get bit-identical directions (the lattice guarantees it across
//   cube faces too) and therefore bit-identical vertices.
//
// Surface
//   Each grid direction is sampled through DensityFunction::SampleColumns at RadialSteps radii
//   from ShellMax down to ShellMin; the outermost air -> solid crossing is interpolated
//   linearly and refined with one more single-sample call (one Newton step on the SDF,
//   clamped to the bracket). The material is that of the first solid sample: the top layer.
//
// Cracks between patches of different LODs are hidden with skirts: a strip hanging from each
// patch edge, SkirtVoxels voxels deep, facing outward from the patch.

#pragma once

#include "Pure/AVVoxelLattice.h"
#include "Pure/AVVoxelField.h"
#include "Pure/AVVoxelOctree.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <queue>
#include <unordered_set>
#include <vector>

namespace AV::Voxel
{
	struct ShellSettings
	{
		double ShellMin = 0.0; // metres from the body centre
		double ShellMax = 0.0;
		int32_t RadialSteps = 40;
		double SkirtVoxels = 6.0;
		double MinSkirtMetres = 10.0;
	};

	/** One heightfield patch, in the same layout as ChunkMesh. */
	struct ShellPatchMesh
	{
		ChunkKey Key;
		DVec3 Origin;                   // frame-local metres; patch centre at its mean surface radius
		std::vector<DVec3> Positions;   // frame-local metres
		std::vector<float> Normals;     // 3 per vertex
		std::vector<uint8_t> Materials; // 3 per vertex: material, secondary, blend
		std::vector<uint32_t> Indices;  // counter-clockwise seen from outside
		int32_t RawSamples = 0;
		int32_t SurfaceVertices = 0;    // the first 33 x 33 vertices are the surface grid
		double MinRadius = 0.0;
		double MaxRadius = 0.0;
	};

	class HeightShellBuilder
	{
	public:
		static constexpr int32_t Cells = ChunkCells;  // 32 cells per patch edge
		static constexpr int32_t Dim = Cells + 1;     // 33 surface points per edge
		static constexpr int32_t MarginDim = Cells + 3; // with a one-point margin for normals

		/** Patch key: a ChunkKey with Z = 0. */
		static ChunkKey PatchKey(int32_t Face, int32_t Lod, int32_t X, int32_t Y) { return {uint8_t(Face), uint8_t(Lod), X, Y, 0}; }

		void Build(const CubeSphereLattice& L, const DensityFunction& Density, const ShellSettings& S, const ChunkKey& K, ShellPatchMesh& Out)
		{
			Out = ShellPatchMesh{};
			Out.Key = K;
			const int64_t Step = K.Step();
			const int32_t Lod = K.Lod;
			const int32_t Steps = (std::max)(S.RadialSteps, 2);

			// Directions over the margin grid [-1, 33]^2, folded across face edges.
			Dirs.assign(size_t(MarginDim) * MarginDim, DVec3{});
			Valid.assign(size_t(MarginDim) * MarginDim, 0);
			Batch.clear();
			BatchIndex.clear();
			for (int32_t J = -1; J <= Cells + 1; ++J)
			{
				for (int32_t I = -1; I <= Cells + 1; ++I)
				{
					LatticePoint P;
					if (!L.Resolve(K.Face, K.MinA() + I * Step, K.MinB() + J * Step, 0, P))
					{
						continue; // diagonally past a cube corner
					}
					const size_t M = MIdx(I, J);
					Dirs[M] = L.Direction(P.Face, double(P.A), double(P.B));
					Valid[M] = 1;
					Batch.push_back(Dirs[M]);
					BatchIndex.push_back(int32_t(M));
				}
			}

			// Coarse radial scan, one batched column call.
			Radii.resize(size_t(Steps));
			for (int32_t R = 0; R < Steps; ++R)
			{
				Radii[size_t(R)] = S.ShellMax - (S.ShellMax - S.ShellMin) * double(R) / double(Steps - 1);
			}
			const int32_t NumDirs = int32_t(Batch.size());
			Samples.resize(size_t(NumDirs) * size_t(Steps));
			Density.SampleColumns(Batch.data(), NumDirs, Radii.data(), Steps, Lod, Samples.data());
			Out.RawSamples += NumDirs * Steps;

			Surface.assign(size_t(MarginDim) * MarginDim, 0.0);
			Mat.assign(size_t(MarginDim) * MarginDim * 3, 0);
			for (int32_t D = 0; D < NumDirs; ++D)
			{
				int32_t Hit = -1;
				for (int32_t R = 0; R < Steps; ++R)
				{
					if (Samples[size_t(R) * size_t(NumDirs) + size_t(D)].Distance <= 0.0f)
					{
						Hit = R;
						break;
					}
				}
				double Rad;
				const VoxelSample* Solid = nullptr;
				if (Hit < 0)
				{
					Rad = S.ShellMin; // all air in range: a hole to the bottom of the shell
				}
				else if (Hit == 0)
				{
					Rad = S.ShellMax;
					Solid = &Samples[size_t(D)];
				}
				else
				{
					const double D0 = Samples[size_t(Hit - 1) * size_t(NumDirs) + size_t(D)].Distance; // > 0
					const double D1 = Samples[size_t(Hit) * size_t(NumDirs) + size_t(D)].Distance;     // <= 0
					const double R0 = Radii[size_t(Hit - 1)], R1 = Radii[size_t(Hit)];
					const double T = D0 / (std::max)(D0 - D1, 1e-9);
					Rad = R0 + (R1 - R0) * T;
					// One Newton step on the SDF along the column, kept inside the bracket.
					VoxelSample Fine;
					Density.SampleColumns(&Batch[size_t(D)], 1, &Rad, 1, Lod, &Fine);
					++Out.RawSamples;
					Rad = std::clamp(Rad - double(Fine.Distance), R1, R0);
					Solid = &Samples[size_t(Hit) * size_t(NumDirs) + size_t(D)];
				}
				const size_t M = size_t(BatchIndex[size_t(D)]);
				Surface[M] = Rad;
				if (Solid)
				{
					Mat[3 * M] = Solid->Material;
					Mat[3 * M + 1] = Solid->SecondaryMaterial;
					Mat[3 * M + 2] = Solid->Blend;
				}
			}

			// Surface grid.
			const int64_t Half = int64_t(Cells / 2) * Step;
			Out.Origin = L.Direction(K.Face, double(K.MinA() + Half), double(K.MinB() + Half)) * L.MeanRadius;
			Out.MinRadius = 1e300;
			Out.MaxRadius = -1e300;
			Out.Positions.reserve(size_t(Dim) * Dim + 4 * size_t(Dim) * 2);
			for (int32_t J = 0; J <= Cells; ++J)
			{
				for (int32_t I = 0; I <= Cells; ++I)
				{
					const size_t M = MIdx(I, J);
					Out.Positions.push_back(Pos(M));
					Out.MinRadius = (std::min)(Out.MinRadius, Surface[M]);
					Out.MaxRadius = (std::max)(Out.MaxRadius, Surface[M]);
					// Central differences over the margin grid; one-sided where a cube corner
					// leaves no neighbour.
					const size_t XM = Valid[MIdx(I - 1, J)] ? MIdx(I - 1, J) : M;
					const size_t XP = Valid[MIdx(I + 1, J)] ? MIdx(I + 1, J) : M;
					const size_t YM = Valid[MIdx(I, J - 1)] ? MIdx(I, J - 1) : M;
					const size_t YP = Valid[MIdx(I, J + 1)] ? MIdx(I, J + 1) : M;
					DVec3 N = Cross(Pos(XP) - Pos(XM), Pos(YP) - Pos(YM));
					const double NL = N.Length();
					N = NL > 0.0 ? N / NL : Dirs[M];
					if (AV::Dot(N, Dirs[M]) < 0.0)
					{
						N = -N;
					}
					Out.Normals.push_back(float(N.X));
					Out.Normals.push_back(float(N.Y));
					Out.Normals.push_back(float(N.Z));
					Out.Materials.push_back(Mat[3 * M]);
					Out.Materials.push_back(Mat[3 * M + 1]);
					Out.Materials.push_back(Mat[3 * M + 2]);
				}
			}
			Out.SurfaceVertices = int32_t(Out.Positions.size());
			for (int32_t J = 0; J < Cells; ++J)
			{
				for (int32_t I = 0; I < Cells; ++I)
				{
					// (I, J) -> (I+1, J) -> (I+1, J+1) -> (I, J+1) is counter-clockwise from outside (U x V = N).
					const uint32_t V00 = uint32_t(J * Dim + I), V10 = V00 + 1, V01 = V00 + uint32_t(Dim), V11 = V01 + 1;
					Out.Indices.insert(Out.Indices.end(), {V00, V10, V11, V00, V11, V01});
				}
			}

			// Skirts.
			const double Depth = (std::max)(S.SkirtVoxels * L.VoxelSize(Lod), S.MinSkirtMetres);
			const DVec3 Centre = Out.Origin;
			auto Skirt = [&](int32_t I0, int32_t J0, int32_t DI, int32_t DJ)
			{
				const uint32_t Base = uint32_t(Out.Positions.size());
				for (int32_t T = 0; T <= Cells; ++T)
				{
					const int32_t I = I0 + DI * T, J = J0 + DJ * T;
					const uint32_t Top = uint32_t(J * Dim + I);
					const DVec3 P = Out.Positions[Top];
					const double R = P.Length();
					Out.Positions.push_back(P * ((R - Depth) / R));
					Out.Normals.insert(Out.Normals.end(), {Out.Normals[3 * Top], Out.Normals[3 * Top + 1], Out.Normals[3 * Top + 2]});
					Out.Materials.insert(Out.Materials.end(), {Out.Materials[3 * Top], Out.Materials[3 * Top + 1], Out.Materials[3 * Top + 2]});
				}
				for (int32_t T = 0; T < Cells; ++T)
				{
					const uint32_t T0 = uint32_t((J0 + DJ * T) * Dim + I0 + DI * T);
					const uint32_t T1 = uint32_t((J0 + DJ * (T + 1)) * Dim + I0 + DI * (T + 1));
					const uint32_t S0 = Base + uint32_t(T), S1 = S0 + 1;
					// Face away from the patch: decide from the geometry, the same rule on every edge.
					const DVec3 A = Out.Positions[T0], B = Out.Positions[S0], C = Out.Positions[S1];
					const DVec3 Mid = (A + C) * 0.5;
					const DVec3 Radial = Mid / Mid.Length();
					const DVec3 Away = (Mid - Centre) - Radial * AV::Dot(Mid - Centre, Radial);
					if (AV::Dot(Cross(B - A, C - A), Away) >= 0.0)
					{
						Out.Indices.insert(Out.Indices.end(), {T0, S0, S1, T0, S1, T1});
					}
					else
					{
						Out.Indices.insert(Out.Indices.end(), {T0, S1, S0, T0, T1, S1});
					}
				}
			};
			Skirt(0, 0, 1, 0);         // J = 0
			Skirt(0, Cells, 1, 0);     // J = 32
			Skirt(0, 0, 0, 1);         // I = 0
			Skirt(Cells, 0, 0, 1);     // I = 32
		}

		static DVec3 Cross(const DVec3& A, const DVec3& B) { return {A.Y * B.Z - A.Z * B.Y, A.Z * B.X - A.X * B.Z, A.X * B.Y - A.Y * B.X}; }

	private:
		static size_t MIdx(int32_t I, int32_t J) { return size_t(I + 1) + size_t(MarginDim) * size_t(J + 1); }
		DVec3 Pos(size_t M) const { return Dirs[M] * Surface[M]; }

		std::vector<DVec3> Dirs;
		std::vector<uint8_t> Valid;
		std::vector<DVec3> Batch;
		std::vector<int32_t> BatchIndex;
		std::vector<double> Radii;
		std::vector<VoxelSample> Samples;
		std::vector<double> Surface;
		std::vector<uint8_t> Mat;
	};

	struct ShellSelectSettings
	{
		double PixelError = 4.0;
		double Hysteresis = 0.25;
		double ViewScale = 540.0;
		int32_t MinLod = 6;      // finest patch LOD
		int32_t MaxPatches = 1500;
		double ShellMin = 0.0;
		double ShellMax = 0.0;
	};

	/**
	 * Quadtree selection of shell patches: split while the screen-space error of the patch's
	 * voxel size exceeds PixelError (with hysteresis from PreviousInterior), highest error first,
	 * until MaxPatches. Output sorted by descending error (nearest first). Deterministic.
	 */
	class ShellQuadtree
	{
	public:
		explicit ShellQuadtree(const CubeSphereLattice* InLattice = nullptr) : L(InLattice) {}

		/** Conservative bounding sphere of a patch over the radial range [R0, R1]. */
		void Bounds(const ChunkKey& K, double R0, double R1, DVec3& OutCentre, double& OutRadius) const
		{
			const double A0 = double(K.MinA()), B0 = double(K.MinB()), S = double(K.SizeLod0());
			OutCentre = L->Direction(K.Face, A0 + 0.5 * S, B0 + 0.5 * S) * (0.5 * (R0 + R1));
			double R2 = 0.0;
			for (int32_t I = 0; I <= 4; ++I)
			{
				for (int32_t J = 0; J <= 4; ++J)
				{
					const DVec3 D = L->Direction(K.Face, A0 + 0.25 * S * I, B0 + 0.25 * S * J);
					R2 = (std::max)(R2, (D * R0 - OutCentre).LengthSquared());
					R2 = (std::max)(R2, (D * R1 - OutCentre).LengthSquared());
				}
			}
			const double Arc = 0.25 * S * L->AngleScale;
			OutRadius = std::sqrt(R2) + R1 * (1.0 - std::cos(0.5 * Arc)) + 1.0;
		}

		double Error(const ChunkKey& K, const std::vector<StreamingFocus>& Foci, const ShellSelectSettings& S) const
		{
			DVec3 C;
			double R;
			Bounds(K, S.ShellMin, S.ShellMax, C, R);
			return FocusError(C, R, L->VoxelSize(K.Lod) * S.ShellMax / L->MeanRadius, Foci, S.ViewScale);
		}

		void Select(const std::unordered_set<uint64_t>& PreviousInterior, const std::vector<StreamingFocus>& Foci, const ShellSelectSettings& S,
			std::vector<uint64_t>& OutLeaves, std::unordered_set<uint64_t>& OutInterior) const
		{
			OutLeaves.clear();
			OutInterior.clear();
			struct Item
			{
				double Error;
				uint64_t Packed;
				bool operator<(const Item& O) const { return Error < O.Error || (Error == O.Error && Packed > O.Packed); }
			};
			std::priority_queue<Item> Queue;
			for (int32_t F = 0; F < 6; ++F)
			{
				for (int32_t X = 0; X < L->RootsPerFace; ++X)
				{
					for (int32_t Y = 0; Y < L->RootsPerFace; ++Y)
					{
						const ChunkKey K = HeightShellBuilder::PatchKey(F, L->RootLod, X, Y);
						Queue.push({Error(K, Foci, S), K.Pack()});
					}
				}
			}
			const double SplitAt = S.PixelError * (1.0 + S.Hysteresis);
			const double StayAt = S.PixelError * (1.0 - S.Hysteresis);
			std::vector<std::pair<double, uint64_t>> Leaves;
			size_t Count = Queue.size();
			while (!Queue.empty())
			{
				const Item It = Queue.top();
				Queue.pop();
				const ChunkKey K = ChunkKey::Unpack(It.Packed);
				const bool bWasSplit = PreviousInterior.count(It.Packed) != 0;
				const bool bSplit = int32_t(K.Lod) > S.MinLod && It.Error > (bWasSplit ? StayAt : SplitAt) && Count + 3 <= size_t(S.MaxPatches);
				if (bSplit)
				{
					OutInterior.insert(It.Packed);
					Count += 3;
					for (int32_t O = 0; O < 4; ++O)
					{
						const ChunkKey C = HeightShellBuilder::PatchKey(K.Face, K.Lod - 1, K.X * 2 + (O & 1), K.Y * 2 + (O >> 1));
						Queue.push({Error(C, Foci, S), C.Pack()});
					}
				}
				else
				{
					Leaves.emplace_back(-It.Error, It.Packed);
				}
			}
			std::sort(Leaves.begin(), Leaves.end());
			OutLeaves.reserve(Leaves.size());
			for (const auto& Lf : Leaves)
			{
				OutLeaves.push_back(Lf.second);
			}
		}

	private:
		const CubeSphereLattice* L = nullptr;
	};
} // namespace AV::Voxel
