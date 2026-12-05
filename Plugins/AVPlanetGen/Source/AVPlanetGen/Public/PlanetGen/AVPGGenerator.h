// Copyright AetherVoxel. All rights reserved.
//
// AVPGGenerator.h — the deterministic planet: (archetype, seed, frame-local position, lod) ->
// { signed distance, material, secondary material, blend }.
//
// Pipeline for a rocky world (all positions frame-local metres, body centre at the origin)
//
//   Q   = dir(P) * R                         point on the reference sphere; noise is sampled here
//         so every feature has a real size in metres and the heightfield is radial
//   Qw  = Q + warp(Q)                         bends coastlines and ranges
//   c   = continents(Qw) + bias               continentalness, c > 0 is land
//   h0  = base(c) + mask(c) * ridged(Qw) + hills(Q)
//   T,M = climate(latitude, h0, c)            temperature (C) and moisture (0..1)
//   b   = argmin over biomes of niche score   two best biomes + blend weight
//   h   = h0 + blend(relief_b) + detail + craters + mesas
//   d   = (|P| - R - h) / sqrt(1 + |grad_t h|^2)        heightfield -> approximate SDF
//   d   = smin(d, spires) ; smax(d, -caves)
//   mat = surface / subsurface / cliff (by slope) / strata (by warped depth)
//
// The gradient of h is carried analytically through every layer (noise derivatives, product rule
// for masks, chain rule for stamps). It gives the SDF slope correction, cliff materials and
// vegetation slope limits without extra samples.
//
// Contract with IAVDensitySource
//   * Pure and thread-safe: the generator is immutable after construction.
//   * Conservative radius bounds: nothing solid above MaxRadius, nothing empty below MinRadius.
//   * Far from the surface the distance is a lower bound of the true distance, so the mesher and
//     any sphere tracing can skip empty space safely.

#pragma once

#include "AVPGArchetype.h"
#include "AVPGNoise.h"
#include "AVPGMaterials.h"
#include "Pure/AVDensity.h"
#include "Pure/AVEnvironmentModel.h"

#include <cmath>
#include <cstdint>
#include <vector>

namespace AV::PlanetGen
{
	/** Everything known about the ground in one direction from the centre. */
	struct SurfaceInfo
	{
		double Height = 0.0;          // m above mean radius (sea level)
		DVec3 Gradient;               // tangential d(height)/d(surface metre)
		double Slope = 0.0;           // |Gradient|, rise over run
		double Continentalness = 0.0;
		double TemperatureC = 0.0;
		double Moisture = 0.0;
		int32_t Biome = -1;
		int32_t Biome2 = -1;
		double Blend2 = 0.0;          // weight of Biome2, 0..0.5
		bool bUnderwater = false;
		double StrataOffset = 0.0;    // m added to depth before the strata lookup (folds, outcrops)
		double CaveRegion = -1.0;     // cave-system mask; caves exist where > CaveDef::RegionThreshold
	};

	/**
	 * Cube-sphere heightfield lattice.
	 *
	 * The ground is defined on a global lattice per LOD: each cube face carries an (N+1)^2 grid of
	 * nodes (gnomonic projection, node spacing ~ one voxel at the face centre, finer toward the
	 * corners), QuerySurface() runs once per node, and a sample bilinearly interpolates its four
	 * nodes. That makes the terrain a 2D function evaluated ~N^2 times instead of N^3 for a chunk,
	 * while Sample() and SampleBlock() still return bit-identical values (both read the same nodes).
	 * Nodes on a face edge produce identical cube points on both faces, so there are no seams.
	 */
	namespace CubeSphere
	{
		struct FaceCoord
		{
			int32_t Face = 0; // 2 * axis + (negative ? 1 : 0)
			double U = 0.0, V = 0.0; // [-1, 1]
		};

		inline FaceCoord FromDirection(const DVec3& D)
		{
			const double AX = D.X < 0.0 ? -D.X : D.X;
			const double AY = D.Y < 0.0 ? -D.Y : D.Y;
			const double AZ = D.Z < 0.0 ? -D.Z : D.Z;
			FaceCoord F;
			if (AX >= AY && AX >= AZ)
			{
				F.Face = D.X < 0.0 ? 1 : 0;
				F.U = D.Y / AX;
				F.V = D.Z / AX;
			}
			else if (AY >= AZ)
			{
				F.Face = D.Y < 0.0 ? 3 : 2;
				F.U = D.Z / AY;
				F.V = D.X / AY;
			}
			else
			{
				F.Face = D.Z < 0.0 ? 5 : 4;
				F.U = D.X / AZ;
				F.V = D.Y / AZ;
			}
			return F;
		}

		/** Point on the unit cube for a face coordinate (normalise for the direction). */
		inline DVec3 ToCube(int32_t Face, double U, double V)
		{
			const double S = (Face & 1) ? -1.0 : 1.0;
			switch (Face >> 1)
			{
			case 0: return {S, U, V};
			case 1: return {V, S, U};
			default: return {U, V, S};
			}
		}

		/** Lattice resolution (cells per face edge) for a body radius and voxel size; always even. */
		inline int64_t Resolution(double Radius, double VoxelSize)
		{
			int64_t N = static_cast<int64_t>(std::ceil(2.0 * Radius / VoxelSize));
			N += N & 1;
			return N < 2 ? 2 : N;
		}

		/** Exact node coordinate: (2i - N) / N, so i = 0 and i = N give exactly -1 and +1. */
		inline double NodeCoord(int64_t I, int64_t N)
		{
			return static_cast<double>(2 * I - N) / static_cast<double>(N);
		}
	} // namespace CubeSphere

	/** Low-frequency fields, evaluated on a coarser lattice than the ground (see MacroSpacing). */
	struct MacroInfo
	{
		double Continentalness = 0.0; // c, bias included
		double BaseHeight = 0.0;      // continents + mountains + hills, m
		DVec3 BaseGrad;               // d(BaseHeight)/dQ
		double TempNoise = 0.0;
		double MoistNoise = 0.0;
		double CaveRegion = -1.0;
		double StrataOffset = 0.0;
	};

	/** The two tunnel fields at a cave-lattice node. */
	struct CaveNode
	{
		double A = 0.0, B = 0.0;
		DVec3 GA, GB;
	};

	/**
	 * Memo of lattice nodes for one block (single thread). Open addressing; when a probe run is full
	 * it simply stops caching, which only costs speed, never changes a value.
	 */
	template <typename TValue>
	class NodeCache
	{
	public:
		explicit NodeCache(uint32_t Log2Capacity)
			: Mask((1u << Log2Capacity) - 1u), Keys(static_cast<size_t>(Mask) + 1u, EmptyKey), Values(static_cast<size_t>(Mask) + 1u)
		{
		}

		const TValue* Find(uint64_t Key) const
		{
			for (uint32_t Probe = 0, I = Slot(Key); Probe < 16; ++Probe, I = (I + 1) & Mask)
			{
				if (Keys[I] == Key) return &Values[I];
				if (Keys[I] == EmptyKey) return nullptr;
			}
			return nullptr;
		}

		/** Existing entry (bFound = true), a freshly claimed slot to fill (bFound = false), or nullptr when full. */
		TValue* FindOrClaim(uint64_t Key, bool& bFound)
		{
			for (uint32_t Probe = 0, I = Slot(Key); Probe < 16; ++Probe, I = (I + 1) & Mask)
			{
				if (Keys[I] == Key)
				{
					bFound = true;
					return &Values[I];
				}
				if (Keys[I] == EmptyKey)
				{
					Keys[I] = Key;
					++Count;
					bFound = false;
					return &Values[I];
				}
			}
			bFound = false;
			return nullptr;
		}

		uint32_t Num() const { return Count; }

	private:
		static constexpr uint64_t EmptyKey = ~0ull;
		uint32_t Slot(uint64_t Key) const { return static_cast<uint32_t>(Mix64(Key)) & Mask; }
		uint32_t Mask;
		std::vector<uint64_t> Keys;
		std::vector<TValue> Values;
		uint32_t Count = 0;
	};

	/** Caches shared by every sample of one SampleBlock call. Pass nullptr for one-off queries. */
	struct SampleContext
	{
		NodeCache<SurfaceInfo> Surface{13};
		NodeCache<MacroInfo> Macro{9};
		NodeCache<CaveNode> Caves{12};

		// Consecutive samples usually fall in the same lattice cell: remember the last one.
		uint64_t LastSurfaceKey = ~0ull;
		const SurfaceInfo* LastSurface[4] = {};
		uint64_t LastCaveKey = ~0ull;
		const CaveNode* LastCave[8] = {};
	};

	struct LandmarkHit
	{
		DVec3 Center;   // on the reference sphere
		double Radius = 0.0;
		double Height = 0.0;
		uint64_t Hash = 0;
	};

	class PlanetGenerator
	{
	public:
		explicit PlanetGenerator(const PlanetDesc& Desc)
			: Arch(Desc.Archetype)
			, Seed(Desc.Seed)
			, Radius(Desc.RadiusOverride > 0.0 ? Desc.RadiusOverride : Desc.Archetype.DefaultRadius)
		{
			ComputeBounds();
		}

		const PlanetArchetype& Archetype() const { return Arch; }
		uint64_t GetSeed() const { return Seed; }
		double GetRadius() const { return Radius; }

		/** Conservative bounds of solid matter, metres from the centre. */
		void GetRadiusBounds(double& OutMin, double& OutMax) const
		{
			OutMin = MinRadius;
			OutMax = MaxRadius;
		}

		/** Voxel edge length at an LOD: 0.5 m at LOD 0, doubling per level. */
		static double VoxelSize(int32_t Lod)
		{
			double S = 0.5;
			for (int32_t I = 0; I < Lod && I < 48; ++I)
			{
				S *= 2.0;
			}
			return S;
		}

		/** The analytic environment the body's frame source should use (gravity, air). */
		BodyEnvironmentModel MakeEnvironmentModel() const
		{
			BodyEnvironmentModel E;
			E.Radius = Radius;
			E.SurfaceGravity = Arch.SurfaceGravity;
			E.SeaLevelDensity = Arch.Atmosphere.SeaLevelDensity;
			E.ScaleHeight = Arch.Atmosphere.ScaleHeight;
			E.SeaLevelPressure = Arch.Atmosphere.SeaLevelPressure;
			E.SeaLevelTemperature = Arch.Atmosphere.SeaLevelTemperatureK;
			return E;
		}

		// --- Surface ------------------------------------------------------------------------

		/**
		 * Heightfield, climate and biome in direction Dir (unit vector). Rocky worlds only.
		 * Large-scale relief and climate noise come from the macro lattice (bilinear); everything
		 * with detail near the voxel scale (biome relief, detail, stamps) is evaluated here exactly.
		 */
		SurfaceInfo QuerySurface(const DVec3& Dir, int32_t Lod, SampleContext* Ctx = nullptr) const
		{
			const TerrainShape& T = Arch.Terrain;
			const double MinWave = 2.0 * VoxelSize(Lod);
			const DVec3 Q = Dir * Radius;
			const MacroInfo Mc = MacroAt(Dir, Lod, Ctx);

			SurfaceInfo S;
			DVec3 G{}; // 3D gradient of height w.r.t. Q

			// Large-scale relief (continents, ranges, hills) comes from the macro lattice.
			const double Cv = Mc.Continentalness;
			S.Continentalness = Cv;
			double H = Mc.BaseHeight;
			G += Mc.BaseGrad;

			// Climate and biome from the pre-detail height (so detail does not speckle biomes).
			Climate(Dir, Mc, H, Cv, S);
			PickBiome(H, S);

			// Biome relief, blended across the border.
			if (S.Biome >= 0)
			{
				AddRelief(Arch.Biomes[static_cast<size_t>(S.Biome)], 1.0 - S.Blend2, Q, MinWave, H, G);
				if (S.Biome2 >= 0 && S.Blend2 > 0.0)
				{
					AddRelief(Arch.Biomes[static_cast<size_t>(S.Biome2)], S.Blend2, Q, MinWave, H, G);
				}
			}

			if (T.DetailHeight > 0.0)
			{
				const NoiseSample D = EvalLayer(T.Detail, Seed, Q, MinWave);
				H += D.Value * T.DetailHeight;
				G += D.Gradient * T.DetailHeight;
			}

			// Height stamps: craters and mesas.
			for (size_t I = 0; I < Arch.Landmarks.size(); ++I)
			{
				const LandmarkLayer& L = Arch.Landmarks[I];
				if (L.Kind == LandmarkKind::Spire)
				{
					continue;
				}
				LandmarkHit Hit;
				if (!FindLandmark(I, Q, Hit))
				{
					continue;
				}
				const DVec3 Off = Q - Hit.Center;
				const double Dist = Off.Length();
				const double Tn = Dist / Hit.Radius;
				double Dh = 0.0, DhDt = 0.0;
				StampProfile(L, Hit, Tn, Dh, DhDt);
				H += Dh;
				if (Dist > 1e-9)
				{
					G += Off * (DhDt / (Hit.Radius * Dist));
				}
			}

			// 2D fields that the volume pass reads per sample.
			S.StrataOffset = Mc.StrataOffset;
			S.CaveRegion = Mc.CaveRegion;

			S.Height = H;
			S.Gradient = G - Dir * Dot(G, Dir);
			S.Slope = S.Gradient.Length();
			S.bUnderwater = T.bHasOcean && H < 0.0;
			return S;
		}

		// --- Volume -------------------------------------------------------------------------

		/**
		 * The ground under direction Dir as the volume sees it: bilinear over the LOD's lattice
		 * nodes (see CubeSphere). Continuous everywhere, exact at nodes. Vegetation and gameplay
		 * probes should use this, so they sit on the same surface the mesher builds.
		 */
		SurfaceInfo InterpolatedSurface(const DVec3& Dir, int32_t Lod, SampleContext* Ctx = nullptr) const
		{
			const int64_t N = CubeSphere::Resolution(Radius, VoxelSize(Lod));
			const LatticeCell Cell = Locate(Dir, N);
			const SurfaceInfo* Nodes[4];
			SurfaceInfo Local[4];
			if (Ctx && Ctx->LastSurfaceKey == Cell.Keys[0])
			{
				for (int32_t K = 0; K < 4; ++K) Nodes[K] = Ctx->LastSurface[K];
			}
			else
			{
				bool bCacheable = Ctx != nullptr;
				for (int32_t K = 0; K < 4; ++K)
				{
					bool bFound = false;
					SurfaceInfo* Slot = Ctx ? Ctx->Surface.FindOrClaim(Cell.Keys[K], bFound) : nullptr;
					if (!Slot)
					{
						Slot = &Local[K];
						bCacheable = false;
					}
					if (!bFound)
					{
						*Slot = QuerySurface(Cell.NodeDirection(K, N), Lod, Ctx);
					}
					Nodes[K] = Slot;
				}
				if (bCacheable)
				{
					Ctx->LastSurfaceKey = Cell.Keys[0];
					for (int32_t K = 0; K < 4; ++K) Ctx->LastSurface[K] = Nodes[K];
				}
			}

			SurfaceInfo S;
			S.CaveRegion = 0.0;
			int32_t Dominant = 0;
			for (int32_t K = 0; K < 4; ++K)
			{
				const SurfaceInfo& Nd = *Nodes[K];
				const double W = Cell.W[K];
				S.Height += Nd.Height * W;
				S.Gradient += Nd.Gradient * W;
				S.Continentalness += Nd.Continentalness * W;
				S.TemperatureC += Nd.TemperatureC * W;
				S.Moisture += Nd.Moisture * W;
				S.StrataOffset += Nd.StrataOffset * W;
				S.CaveRegion += Nd.CaveRegion * W;
				Dominant = W > Cell.W[Dominant] ? K : Dominant;
			}
			S.Gradient = S.Gradient - Dir * Dot(S.Gradient, Dir);
			S.Slope = S.Gradient.Length();
			S.Biome = Nodes[Dominant]->Biome;
			S.Biome2 = Nodes[Dominant]->Biome2;
			S.Blend2 = Nodes[Dominant]->Blend2;
			S.bUnderwater = Arch.Terrain.bHasOcean && S.Height < 0.0;
			return S;
		}

		/** Macro-lattice spacing at an LOD: 16 voxels, capped so every macro field is sampled 8x per wavelength. */
		double MacroSpacing(int32_t Lod) const
		{
			const double S = 16.0 * VoxelSize(Lod);
			return S < MacroLimit ? S : MacroLimit;
		}

		/** Cave-lattice spacing at an LOD: 4 voxels, capped at 1/8 of the shortest tunnel wavelength. */
		double CaveSpacing(int32_t Lod) const
		{
			const double S = 4.0 * VoxelSize(Lod);
			return S < CaveLimit ? S : CaveLimit;
		}

		VoxelSample Sample(const DVec3& P, int32_t Lod) const
		{
			return Arch.Kind == WorldKind::GasGiant ? SampleGasGiant(P, Lod) : SampleRocky(P, Lod, nullptr);
		}

		/** Out[x + y*Dim + z*Dim*Dim] = Sample(Origin + (x,y,z) * Spacing), sharing lattice nodes. */
		void SampleBlock(const DVec3& Origin, double Spacing, int32_t Dim, int32_t Lod, VoxelSample* Out) const
		{
			SampleContext Ctx;
			size_t Index = 0;
			for (int32_t Z = 0; Z < Dim; ++Z)
			{
				for (int32_t Y = 0; Y < Dim; ++Y)
				{
					for (int32_t X = 0; X < Dim; ++X)
					{
						const DVec3 P{Origin.X + X * Spacing, Origin.Y + Y * Spacing, Origin.Z + Z * Spacing};
						Out[Index++] = Arch.Kind == WorldKind::GasGiant ? SampleGasGiant(P, Lod) : SampleRocky(P, Lod, &Ctx);
					}
				}
			}
		}

		/** Find the landmark of layer LayerIndex whose cell contains Q, if any. */
		bool FindLandmark(size_t LayerIndex, const DVec3& Q, LandmarkHit& Out) const
		{
			const LandmarkLayer& L = Arch.Landmarks[LayerIndex];
			const double Cell = L.CellSize;
			const double Infl = L.InfluenceRadius();
			const double CX = std::floor(Q.X / Cell), CY = std::floor(Q.Y / Cell), CZ = std::floor(Q.Z / Cell);
			const uint64_t H = CornerHash(SubSeed(Seed, 0x1A4D3A2Cull + LayerIndex),
				static_cast<int64_t>(CX), static_cast<int64_t>(CY), static_cast<int64_t>(CZ));
			if (HashToUnit(H) >= L.Probability)
			{
				return false;
			}
			const double Span = Cell - 2.0 * Infl;
			const DVec3 Min{CX * Cell, CY * Cell, CZ * Cell};
			const DVec3 C3{
				Min.X + Infl + Span * HashToUnit(Mix64(H ^ 0x11)),
				Min.Y + Infl + Span * HashToUnit(Mix64(H ^ 0x22)),
				Min.Z + Infl + Span * HashToUnit(Mix64(H ^ 0x33))};
			const DVec3 Cs = C3.Normalized() * Radius;
			// Accept only if the projected centre keeps the whole influence inside this cell.
			if (Cs.X < Min.X + Infl || Cs.X > Min.X + Cell - Infl ||
				Cs.Y < Min.Y + Infl || Cs.Y > Min.Y + Cell - Infl ||
				Cs.Z < Min.Z + Infl || Cs.Z > Min.Z + Cell - Infl)
			{
				return false;
			}
			if ((Q - Cs).LengthSquared() > Infl * Infl)
			{
				return false;
			}
			Out.Center = Cs;
			Out.Radius = Lerp(L.RadiusMin, L.RadiusMax, HashToUnit(Mix64(H ^ 0x44)));
			Out.Height = Lerp(L.HeightMin, L.HeightMax, HashToUnit(Mix64(H ^ 0x55)));
			Out.Hash = H;
			return true;
		}

		/**
		 * Radial columns (AVVoxel's chunk layout): Out[R * NumDirs + D] = f(Dirs[D], Radii[R], Lod).
		 *
		 * Contract (agreed with WS1): a pure function of (dir, r, lod). A one-element call gives the
		 * same bits as that (dir, r) inside any larger call. It is NOT required to equal Sample(P):
		 * the column path uses the given unit direction and radius directly instead of re-deriving
		 * them from P, which lets the ground be evaluated once per column. AVVoxel routes every
		 * density read through this path so seams agree.
		 */
		void SampleColumns(const DVec3* Dirs, int32_t NumDirs, const double* Radii, int32_t NumRadii, int32_t Lod, VoxelSample* Out) const
		{
			SampleContext Ctx;
			for (int32_t D = 0; D < NumDirs; ++D)
			{
				ColumnGround Column;
				for (int32_t R = 0; R < NumRadii; ++R)
				{
					const DVec3 P = Dirs[D] * Radii[R];
					Out[static_cast<size_t>(R) * static_cast<size_t>(NumDirs) + static_cast<size_t>(D)] =
						Arch.Kind == WorldKind::GasGiant ? SampleGasGiant(P, Lod) : SampleRockyAt(P, Dirs[D], Radii[R], Lod, &Ctx, &Column);
				}
			}
		}

	private:
		PlanetArchetype Arch;
		uint64_t Seed;
		double Radius;
		double MinHeight = 0.0, MaxHeight = 0.0;
		double MinRadius = 0.0, MaxRadius = 0.0;
		double MaxSoilDepth = 0.0;
		double DeepSkip = 0.0; // below MinHeight - DeepSkip only bedrock exists
		double MacroLimit = 1.0e9;
		double CaveLimit = 1.0e9;

		// --- Lattices ----------------------------------------------------------------------

		struct LatticeCell
		{
			int32_t Face = 0;
			int64_t I0 = 0, J0 = 0;
			double W[4] = {0, 0, 0, 0};
			uint64_t Keys[4] = {0, 0, 0, 0};

			DVec3 NodeDirection(int32_t K, int64_t N) const
			{
				return CubeSphere::ToCube(Face, CubeSphere::NodeCoord(I0 + (K & 1), N), CubeSphere::NodeCoord(J0 + (K >> 1), N)).Normalized();
			}
		};

		static LatticeCell Locate(const DVec3& Dir, int64_t N)
		{
			const CubeSphere::FaceCoord F = CubeSphere::FromDirection(Dir);
			const double Half = 0.5 * static_cast<double>(N);
			const double GU = (F.U + 1.0) * Half, GV = (F.V + 1.0) * Half;
			int64_t I0 = static_cast<int64_t>(std::floor(GU)), J0 = static_cast<int64_t>(std::floor(GV));
			I0 = I0 < 0 ? 0 : (I0 > N - 1 ? N - 1 : I0);
			J0 = J0 < 0 ? 0 : (J0 > N - 1 ? N - 1 : J0);
			const double TU = Saturate(GU - static_cast<double>(I0));
			const double TV = Saturate(GV - static_cast<double>(J0));
			LatticeCell C;
			C.Face = F.Face;
			C.I0 = I0;
			C.J0 = J0;
			C.W[0] = (1.0 - TU) * (1.0 - TV);
			C.W[1] = TU * (1.0 - TV);
			C.W[2] = (1.0 - TU) * TV;
			C.W[3] = TU * TV;
			const uint64_t Stride = static_cast<uint64_t>(N + 1);
			for (int32_t K = 0; K < 4; ++K)
			{
				const uint64_t I = static_cast<uint64_t>(I0 + (K & 1)), J = static_cast<uint64_t>(J0 + (K >> 1));
				C.Keys[K] = (static_cast<uint64_t>(F.Face) * Stride + I) * Stride + J;
			}
			return C;
		}

		MacroInfo EvalMacroNode(const DVec3& Dir, int32_t Lod) const
		{
			const TerrainShape& T = Arch.Terrain;
			const ClimateModel& Cm = Arch.Climate;
			const double MinWave = 2.0 * VoxelSize(Lod);
			const DVec3 Q = Dir * Radius;
			MacroInfo M;
			DVec3 Warp;
			if (T.WarpAmplitude > 0.0)
			{
				NoiseLayer W = T.Warp;
				const double WX = EvalLayer(W, Seed, Q).Value;
				W.Salt += 1000;
				const double WY = EvalLayer(W, Seed, Q).Value;
				W.Salt += 1000;
				const double WZ = EvalLayer(W, Seed, Q).Value;
				Warp = DVec3{WX, WY, WZ} * T.WarpAmplitude;
			}
			// Domain warp (its own gradient is neglected: it is low frequency).
			const DVec3 Qw = Q + Warp;
			const NoiseSample C = EvalLayer(T.Continents, Seed, Qw, MinWave);
			const double Cv = C.Value + T.SeaLevelBias;
			M.Continentalness = Cv;
			const double BaseScale = Cv >= 0.0 ? T.LandHeight : T.OceanDepth;
			double H = Cv * BaseScale;
			DVec3 G = C.Gradient * BaseScale;

			// Mountains, masked to continental interiors (product rule through the mask).
			if (T.MountainHeight > 0.0)
			{
				double DMask = 0.0;
				const double Mask = SmoothStep(T.MountainMaskStart, T.MountainMaskEnd, Cv, &DMask);
				if (Mask > 0.0)
				{
					const NoiseSample Mt = EvalLayer(T.Mountains, Seed, Qw, MinWave);
					H += Mt.Value * T.MountainHeight * Mask;
					G += Mt.Gradient * (T.MountainHeight * Mask) + C.Gradient * (Mt.Value * T.MountainHeight * DMask);
				}
			}
			if (T.HillHeight > 0.0)
			{
				const NoiseSample Hl = EvalLayer(T.Hills, Seed, Q, MinWave);
				H += Hl.Value * T.HillHeight;
				G += Hl.Gradient * T.HillHeight;
			}
			M.BaseHeight = H;
			M.BaseGrad = G;
			M.TempNoise = Cm.TemperatureNoiseC > 0.0 ? EvalLayer(Cm.TemperatureNoise, Seed, Q).Value : 0.0;
			M.MoistNoise = Cm.MoistureNoiseAmount > 0.0 ? EvalLayer(Cm.MoistureNoise, Seed, Q).Value : 0.0;
			M.CaveRegion = Arch.Caves.bEnabled ? EvalLayer(Arch.Caves.RegionMask, Seed, Q).Value : -1.0;
			M.StrataOffset = Arch.Strata.WarpAmplitude > 0.0 ? EvalLayer(Arch.Strata.Warp, Seed, Q, MinWave).Value * Arch.Strata.WarpAmplitude : 0.0;
			return M;
		}

		MacroInfo MacroAt(const DVec3& Dir, int32_t Lod, SampleContext* Ctx) const
		{
			const int64_t N = CubeSphere::Resolution(Radius, MacroSpacing(Lod));
			const LatticeCell Cell = Locate(Dir, N);
			MacroInfo Out;
			Out.CaveRegion = 0.0;
			for (int32_t K = 0; K < 4; ++K)
			{
				MacroInfo Local;
				bool bFound = false;
				MacroInfo* Hit = Ctx ? Ctx->Macro.FindOrClaim(Cell.Keys[K], bFound) : nullptr;
				if (!Hit)
				{
					Hit = &Local;
				}
				if (!bFound)
				{
					*Hit = EvalMacroNode(Cell.NodeDirection(K, N), Lod);
				}
				const double W = Cell.W[K];
				Out.Continentalness += Hit->Continentalness * W;
				Out.BaseHeight += Hit->BaseHeight * W;
				Out.BaseGrad += Hit->BaseGrad * W;
				Out.TempNoise += Hit->TempNoise * W;
				Out.MoistNoise += Hit->MoistNoise * W;
				Out.CaveRegion += Hit->CaveRegion * W;
				Out.StrataOffset += Hit->StrataOffset * W;
			}
			return Out;
		}

		/** Tunnel fields, trilinear over a global frame-local lattice (CaveSpacing). */
		CaveNode CaveAt(const DVec3& P, int32_t Lod, SampleContext* Ctx) const
		{
			const double Sp = CaveSpacing(Lod);
			const double MinWave = 2.0 * VoxelSize(Lod);
			const double GX = P.X / Sp, GY = P.Y / Sp, GZ = P.Z / Sp;
			const double FX = std::floor(GX), FY = std::floor(GY), FZ = std::floor(GZ);
			const double TX = GX - FX, TY = GY - FY, TZ = GZ - FZ;
			const int64_t IX = static_cast<int64_t>(FX), IY = static_cast<int64_t>(FY), IZ = static_cast<int64_t>(FZ);
			constexpr int64_t Range = int64_t(1) << 20;
			const bool bKeyable = IX > -Range && IX < Range - 1 && IY > -Range && IY < Range - 1 && IZ > -Range && IZ < Range - 1;
			NoiseLayer LB = Arch.Caves.Tunnels;
			LB.Salt += 7;

			const CaveNode* Nodes[8];
			CaveNode Local[8];
			const uint64_t CellKey = bKeyable
				? (static_cast<uint64_t>(IX + Range) << 42) | (static_cast<uint64_t>(IY + Range) << 21) | static_cast<uint64_t>(IZ + Range)
				: ~0ull;
			if (Ctx && bKeyable && Ctx->LastCaveKey == CellKey)
			{
				for (int32_t K = 0; K < 8; ++K) Nodes[K] = Ctx->LastCave[K];
			}
			else
			{
				bool bCacheable = Ctx != nullptr && bKeyable;
				for (int32_t K = 0; K < 8; ++K)
				{
					const int64_t X = IX + (K & 1), Y = IY + ((K >> 1) & 1), Z = IZ + (K >> 2);
					bool bFound = false;
					CaveNode* Slot = nullptr;
					if (Ctx && bKeyable)
					{
						const uint64_t Key = (static_cast<uint64_t>(X + Range) << 42) | (static_cast<uint64_t>(Y + Range) << 21) | static_cast<uint64_t>(Z + Range);
						Slot = Ctx->Caves.FindOrClaim(Key, bFound);
					}
					if (!Slot)
					{
						Slot = &Local[K];
						bCacheable = false;
					}
					if (!bFound)
					{
						const DVec3 NodeP{static_cast<double>(X) * Sp, static_cast<double>(Y) * Sp, static_cast<double>(Z) * Sp};
						const NoiseSample A = EvalLayer(Arch.Caves.Tunnels, Seed, NodeP, MinWave);
						const NoiseSample B = EvalLayer(LB, Seed, NodeP, MinWave);
						Slot->A = A.Value;
						Slot->B = B.Value;
						Slot->GA = A.Gradient;
						Slot->GB = B.Gradient;
					}
					Nodes[K] = Slot;
				}
				if (bCacheable)
				{
					Ctx->LastCaveKey = CellKey;
					for (int32_t K = 0; K < 8; ++K) Ctx->LastCave[K] = Nodes[K];
				}
			}

			CaveNode Out;
			for (int32_t K = 0; K < 8; ++K)
			{
				const double W = ((K & 1) ? TX : 1.0 - TX) * (((K >> 1) & 1) ? TY : 1.0 - TY) * ((K >> 2) ? TZ : 1.0 - TZ);
				Out.A += Nodes[K]->A * W;
				Out.B += Nodes[K]->B * W;
				Out.GA += Nodes[K]->GA * W;
				Out.GB += Nodes[K]->GB * W;
			}
			return Out;
		}

		// --- Bounds -------------------------------------------------------------------------

		void ComputeBounds()
		{
			constexpr double NoisePeak = 1.1; // gradient noise stays inside +-1.1 (tested)
			const TerrainShape& T = Arch.Terrain;

			auto Limit = [this](const NoiseLayer& L) { const double W = L.ShortestWavelength() / 8.0; MacroLimit = W < MacroLimit ? W : MacroLimit; };
			Limit(T.Continents);
			if (T.MountainHeight > 0.0) Limit(T.Mountains);
			if (T.HillHeight > 0.0) Limit(T.Hills);
			if (T.WarpAmplitude > 0.0) Limit(T.Warp);
			if (Arch.Climate.TemperatureNoiseC > 0.0) Limit(Arch.Climate.TemperatureNoise);
			if (Arch.Climate.MoistureNoiseAmount > 0.0) Limit(Arch.Climate.MoistureNoise);
			if (Arch.Caves.bEnabled) Limit(Arch.Caves.RegionMask);
			if (Arch.Strata.WarpAmplitude > 0.0) Limit(Arch.Strata.Warp);
			MacroLimit = MacroLimit > 0.25 ? MacroLimit : 0.25;
			CaveLimit = Arch.Caves.Tunnels.ShortestWavelength() / 8.0;
			CaveLimit = CaveLimit > 0.25 ? CaveLimit : 0.25;

			if (Arch.Kind == WorldKind::GasGiant)
			{
				const GasWorldDef& Gw = Arch.Gas;
				MinRadius = Radius * Gw.CoreRadiusFraction;
				MaxRadius = Radius + Gw.IslandAltitudeMax + Gw.IslandRadiusMax + Gw.IslandNoiseAmount + 1.0;
				MinHeight = MinRadius - Radius;
				MaxHeight = MaxRadius - Radius;
				return;
			}

			// Base height is monotonic in c, so its extremes sit at the extremes of c.
			auto Base = [&T](double Cv) { return Cv * (Cv >= 0.0 ? T.LandHeight : T.OceanDepth); };
			double Hi = Base(T.SeaLevelBias + NoisePeak);
			double Lo = Base(T.SeaLevelBias - NoisePeak);
			Hi += T.MountainHeight;
			Hi += NoisePeak * T.HillHeight;
			Lo -= NoisePeak * T.HillHeight;
			double ReliefHi = 0.0;
			for (const BiomeDef& B : Arch.Biomes)
			{
				ReliefHi = ReliefHi > B.ReliefHeight ? ReliefHi : B.ReliefHeight;
				MaxSoilDepth = MaxSoilDepth > B.SoilDepth ? MaxSoilDepth : B.SoilDepth;
			}
			Hi += NoisePeak * ReliefHi;
			Lo -= NoisePeak * ReliefHi;
			Hi += NoisePeak * T.DetailHeight;
			Lo -= NoisePeak * T.DetailHeight;
			for (const LandmarkLayer& L : Arch.Landmarks)
			{
				switch (L.Kind)
				{
				case LandmarkKind::Crater:
					Lo -= L.RadiusMax * L.DepthRatio;
					Hi += L.RadiusMax * L.DepthRatio * L.RimRatio;
					break;
				case LandmarkKind::Mesa:
					Hi += L.HeightMax;
					break;
				case LandmarkKind::Spire:
					Hi += L.HeightMax + L.RadiusMax;
					break;
				}
			}
			MinHeight = Lo - 1.0;
			MaxHeight = Hi + 1.0;
			double StrataTotal = Arch.Strata.WarpAmplitude * NoisePeak;
			for (const Stratum& L : Arch.Strata.Layers)
			{
				StrataTotal += L.Thickness;
			}
			const double CaveSpan = Arch.Caves.bEnabled ? Arch.Caves.MaxDepth : 0.0;
			DeepSkip = (CaveSpan > StrataTotal ? CaveSpan : StrataTotal) + MaxSoilDepth + 2.0;
			const double CaveDepth = Arch.Caves.bEnabled ? Arch.Caves.MaxDepth + 2.0 : 0.0;
			MinRadius = Radius + MinHeight - CaveDepth;
			MaxRadius = Radius + MaxHeight;
		}

		// --- Climate and biomes -------------------------------------------------------------

		void Climate(const DVec3& Dir, const MacroInfo& Mc, double H, double Cv, SurfaceInfo& S) const
		{
			const ClimateModel& Cm = Arch.Climate;
			const double Lat = Dir.Z < 0.0 ? -Dir.Z : Dir.Z; // sin(latitude), spin axis = +Z
			const double F = Lerp(Lat, Lat * Lat, Cm.LatitudeCurve);
			double Temp = Lerp(Cm.EquatorTempC, Cm.PoleTempC, F);
			Temp += Mc.TempNoise * Cm.TemperatureNoiseC;
			Temp -= Cm.LapseRatePerKm * 0.001 * (H > 0.0 ? H : 0.0);

			double Moist = Cm.MoistureBase;
			Moist += Mc.MoistNoise * Cm.MoistureNoiseAmount;
			Moist -= Cm.ContinentalDrying * Saturate(Cv * Cm.InlandScale);
			S.TemperatureC = Temp;
			S.Moisture = Saturate(Moist);
		}

		void PickBiome(double H, SurfaceInfo& S) const
		{
			double Best = 1e300, Second = 1e300;
			int32_t IBest = -1, ISecond = -1;
			const double Soft = Arch.BiomeAltitudeSoftness;
			for (size_t I = 0; I < Arch.Biomes.size(); ++I)
			{
				const BiomeDef& B = Arch.Biomes[I];
				const double DT = (S.TemperatureC - B.TempCenterC) / B.TempRangeC;
				const double DM = (S.Moisture - B.MoistureCenter) / B.MoistureRange;
				double Out = 0.0;
				if (H < B.MinAltitude)
				{
					Out = (B.MinAltitude - H) / Soft;
				}
				else if (H > B.MaxAltitude)
				{
					Out = (H - B.MaxAltitude) / Soft;
				}
				const double Score = DT * DT + DM * DM + Out * Out + (Out > 0.0 ? 1.0 : 0.0);
				if (Score < Best)
				{
					Second = Best;
					ISecond = IBest;
					Best = Score;
					IBest = static_cast<int32_t>(I);
				}
				else if (Score < Second)
				{
					Second = Score;
					ISecond = static_cast<int32_t>(I);
				}
			}
			S.Biome = IBest;
			S.Biome2 = ISecond;
			S.Blend2 = ISecond >= 0 ? 0.5 * Saturate(1.0 - (Second - Best) / Arch.BiomeBlendWidth) : 0.0;
		}

		void AddRelief(const BiomeDef& B, double Weight, const DVec3& Q, double MinWave, double& H, DVec3& G) const
		{
			if (B.ReliefHeight <= 0.0 || Weight <= 0.0)
			{
				return;
			}
			const NoiseSample R = EvalLayer(B.Relief, Seed, Q, MinWave);
			H += R.Value * B.ReliefHeight * Weight;
			G += R.Gradient * (B.ReliefHeight * Weight);
		}

		static void StampProfile(const LandmarkLayer& L, const LandmarkHit& Hit, double Tn, double& OutH, double& OutDhDt)
		{
			OutH = 0.0;
			OutDhDt = 0.0;
			switch (L.Kind)
			{
			case LandmarkKind::Crater:
			{
				const double Depth = Hit.Radius * L.DepthRatio;
				const double Rim = Depth * L.RimRatio;
				constexpr double RimWidth = 0.6;
				if (Tn < 1.0)
				{
					OutH = Rim - Depth * (1.0 - Tn * Tn);
					OutDhDt = 2.0 * Depth * Tn;
				}
				else if (Tn < 1.0 + RimWidth)
				{
					const double U = 1.0 - (Tn - 1.0) / RimWidth;
					OutH = Rim * U * U;
					OutDhDt = -2.0 * Rim * U / RimWidth;
				}
				break;
			}
			case LandmarkKind::Mesa:
			{
				constexpr double Edge = 0.12;
				double D = 0.0;
				const double S = SmoothStep(1.0 - Edge, 1.0 + Edge, Tn, &D);
				OutH = Hit.Height * (1.0 - S);
				OutDhDt = -Hit.Height * D;
				break;
			}
			case LandmarkKind::Spire:
				break;
			}
		}

		// --- Rocky volume -------------------------------------------------------------------

		VoxelSample SampleRocky(const DVec3& P, int32_t Lod, SampleContext* Ctx) const
		{
			const double R = P.Length();
			return SampleRockyAt(P, R > 0.0 ? P / R : DVec3{0, 0, 1}, R, Lod, Ctx, nullptr);
		}

		/** One column's ground, computed on first use and shared by every radius of that column. */
		struct ColumnGround
		{
			bool bValid = false;
			SurfaceInfo Surface;
		};

		/** The volume at P = Dir * R, with Dir and R given (column path) or derived from P (point path). */
		VoxelSample SampleRockyAt(const DVec3& P, const DVec3& Dir, double R, int32_t Lod, SampleContext* Ctx, ColumnGround* Column) const
		{
			VoxelSample Out;
			const double D0 = R - Radius;

			// Far above everything: air, distance is a safe lower bound.
			if (D0 > MaxHeight)
			{
				Out.Distance = static_cast<float>(D0 - MaxHeight);
				return Out;
			}
			// Far below soil and caves: strata only.
			if (R < 1.0 || D0 < MinHeight - DeepSkip)
			{
				// Below caves, soil and every stratum: bedrock. Distance is a lower bound.
				Out.Distance = static_cast<float>(R - (Radius + MinHeight));
				Out.Material = Arch.Strata.BedrockMaterial;
				return Out;
			}

			SurfaceInfo Local;
			if (Column && !Column->bValid)
			{
				Column->Surface = InterpolatedSurface(Dir, Lod, Ctx);
				Column->bValid = true;
			}
			if (!Column)
			{
				Local = InterpolatedSurface(Dir, Lod, Ctx);
			}
			const SurfaceInfo& S = Column ? Column->Surface : Local;
			const double Depth = (Radius + S.Height) - R; // > 0 below ground
			double D = -Depth / std::sqrt(1.0 + S.Slope * S.Slope);
			bool bSpire = false;

			// Spires: true 3D pillars unioned with the ground.
			for (size_t I = 0; I < Arch.Landmarks.size(); ++I)
			{
				const LandmarkLayer& L = Arch.Landmarks[I];
				if (L.Kind != LandmarkKind::Spire)
				{
					continue;
				}
				LandmarkHit Hit;
				if (!FindLandmark(I, Dir * Radius, Hit))
				{
					continue;
				}
				const double Sd = SpireDistance(Hit, P, Lod);
				const double Blended = SmoothMin(D, Sd, Hit.Radius * 0.6);
				if (Sd < D)
				{
					bSpire = true;
				}
				D = Blended;
			}

			// Caves carve the solid.
			bool bCave = false;
			const CaveDef& Cv = Arch.Caves;
			if (Cv.bEnabled && Lod <= Cv.MaxLod && Depth > Cv.MinDepth && Depth < Cv.MaxDepth)
			{
				const double Mask = S.CaveRegion;
				if (Mask > Cv.RegionThreshold)
				{
					const double Fade = SmoothStep(Cv.RegionThreshold, Cv.RegionThreshold + 0.15, Mask)
						* SmoothStep(Cv.MinDepth, Cv.MinDepth + 12.0, Depth)
						* (1.0 - SmoothStep(Cv.MaxDepth - 60.0, Cv.MaxDepth, Depth));
					if (Fade > 0.0)
					{
						const CaveNode Cn = CaveAt(P, Lod, Ctx);
						const double Tube = std::sqrt(Cn.A * Cn.A + Cn.B * Cn.B);
						const DVec3 GTube = Tube > 1e-12 ? (Cn.GA * Cn.A + Cn.GB * Cn.B) / Tube : Cn.GA;
						const double GLen = GTube.Length();
						const double MetresPerUnit = 1.0 / (GLen > 1e-6 ? GLen : 1e-6);
						const double CaveD = (Tube - Cv.Radius * Fade) * MetresPerUnit; // < 0 inside the tunnel
						const double Carved = SmoothMax(D, -CaveD, 1.0);
						if (-CaveD > D)
						{
							bCave = true;
						}
						D = Carved;
					}
				}
			}

			Out.Distance = static_cast<float>(D);
			AssignMaterial(S, Depth, bSpire, bCave, Lod, Out);
			return Out;
		}

		double SpireDistance(const LandmarkHit& Hit, const DVec3& P, int32_t Lod) const
		{
			const DVec3 N = Hit.Center / Radius;
			const double Ground = QuerySurface(N, Lod).Height;
			const double Rb = Hit.Radius;
			const double Rt = Rb * 0.35;
			const DVec3 A = N * (Radius + Ground - Rb);
			// Lean: a hashed tangent direction, up to 12% of the height.
			const DVec3 Pick{HashToUnit(Mix64(Hit.Hash ^ 0x66)) - 0.5, HashToUnit(Mix64(Hit.Hash ^ 0x77)) - 0.5, HashToUnit(Mix64(Hit.Hash ^ 0x88)) - 0.5};
			DVec3 Tan = Pick - N * Dot(Pick, N);
			const double TanLen = Tan.Length();
			Tan = TanLen > 1e-9 ? Tan / TanLen : DVec3{};
			const double Lean = Hit.Height * 0.12 * HashToUnit(Mix64(Hit.Hash ^ 0x99));
			const DVec3 B = N * (Radius + Ground + Hit.Height) + Tan * Lean;
			const DVec3 PA = P - A, BA = B - A;
			const double Hp = Saturate(Dot(PA, BA) / Dot(BA, BA));
			return (PA - BA * Hp).Length() - Lerp(Rb, Rt, Hp);
		}

		uint8_t StrataMaterial(double Depth) const
		{
			double Acc = 0.0;
			for (const Stratum& L : Arch.Strata.Layers)
			{
				Acc += L.Thickness;
				if (Depth < Acc)
				{
					return L.Material;
				}
			}
			return Arch.Strata.BedrockMaterial;
		}

		void AssignMaterial(const SurfaceInfo& S, double Depth, bool bSpire, bool bCave, int32_t Lod, VoxelSample& Out) const
		{
			if (S.Biome < 0)
			{
				Out.Material = StrataMaterial(Depth + S.StrataOffset);
				return;
			}
			const BiomeDef& B1 = Arch.Biomes[static_cast<size_t>(S.Biome)];
			const BiomeDef& B2 = Arch.Biomes[static_cast<size_t>(S.Biome2 >= 0 ? S.Biome2 : S.Biome)];
			// Air just above the ground keeps the surface material so mesh vertices pick it up.
			const double AirBand = 2.0 * VoxelSize(Lod);
			if (Depth < -AirBand && !bSpire)
			{
				Out.Material = Mat::None;
				return;
			}
			if (bSpire)
			{
				Out.Material = B1.CliffMaterial;
				return;
			}
			if (bCave || Depth >= B1.SoilDepth)
			{
				Out.Material = StrataMaterial((Depth > 0.0 ? Depth : 0.0) + S.StrataOffset);
				return;
			}
			const bool bCliff = S.Slope > B1.CliffSlope;
			if (Depth < B1.TopsoilDepth)
			{
				Out.Material = bCliff ? B1.CliffMaterial : B1.SurfaceMaterial;
				const uint8_t Second = S.Slope > B2.CliffSlope ? B2.CliffMaterial : B2.SurfaceMaterial;
				if (Second != Out.Material && S.Blend2 > 0.0)
				{
					Out.SecondaryMaterial = Second;
					Out.Blend = static_cast<uint8_t>(S.Blend2 * 255.0 + 0.5);
				}
				return;
			}
			Out.Material = bCliff ? B1.CliffMaterial : B1.SubsurfaceMaterial;
		}

		// --- Gas giant volume ---------------------------------------------------------------

		VoxelSample SampleGasGiant(const DVec3& P, int32_t Lod) const
		{
			const GasWorldDef& Gw = Arch.Gas;
			VoxelSample Out;
			const double R = P.Length();
			const double CoreR = Radius * Gw.CoreRadiusFraction;
			double D = R - CoreR;
			Out.Material = D < 2.0 ? Gw.CoreMaterial : Mat::None;
			if (R > MaxRadius)
			{
				Out.Distance = static_cast<float>(R - MaxRadius);
				return Out;
			}

			const double Cell = Gw.IslandCellSize;
			const double Extent = Gw.IslandRadiusMax + Gw.IslandNoiseAmount; // farthest an island reaches
			const double Infl = Extent * 1.2;                                  // keep a gap to the cell border
			const double CX = std::floor(P.X / Cell), CY = std::floor(P.Y / Cell), CZ = std::floor(P.Z / Cell);
			const DVec3 Min{CX * Cell, CY * Cell, CZ * Cell};

			// Lower bound to anything outside this cell: islands stay (Infl - Extent) inside their cell.
			const double BX = std::fmin(P.X - Min.X, Min.X + Cell - P.X);
			const double BY = std::fmin(P.Y - Min.Y, Min.Y + Cell - P.Y);
			const double BZ = std::fmin(P.Z - Min.Z, Min.Z + Cell - P.Z);
			double Island = std::fmin(BX, std::fmin(BY, BZ)) + (Infl - Extent);

			const uint64_t H = CornerHash(SubSeed(Seed, 0x15A4Dull),
				static_cast<int64_t>(CX), static_cast<int64_t>(CY), static_cast<int64_t>(CZ));
			bool bIslandTop = false;
			if (HashToUnit(H) < Gw.IslandProbability)
			{
				const double Span = Cell - 2.0 * Infl;
				const DVec3 C{
					Min.X + Infl + Span * HashToUnit(Mix64(H ^ 0x11)),
					Min.Y + Infl + Span * HashToUnit(Mix64(H ^ 0x22)),
					Min.Z + Infl + Span * HashToUnit(Mix64(H ^ 0x33))};
				const double Alt = C.Length() - Radius;
				if (Alt >= Gw.IslandAltitudeMin && Alt <= Gw.IslandAltitudeMax)
				{
					const double Ri = Lerp(Gw.IslandRadiusMin, Gw.IslandRadiusMax, HashToUnit(Mix64(H ^ 0x44)));
					const DVec3 N = C.Normalized();
					const DVec3 Off = P - C;
					const double Y = Dot(Off, N);               // up
					const double X = (Off - N * Y).Length();    // horizontal
					const double Top = Ri * Gw.IslandTopThickness;
					const double Bottom = Ri * Gw.IslandDepthRatio;
					// Tapered underside (ellipsoid), flat top: max(ellipsoid, y - top).
					const double Ry = Y > 0.0 ? Top * 2.0 : Bottom;
					const double Ex = X / Ri, Ey = Y / Ry;
					const double Ell = (std::sqrt(Ex * Ex + Ey * Ey) - 1.0) * (Ri < Ry ? Ri : Ry);
					double Shape = std::fmax(Ell, Y - Top);
					const NoiseSample Nz = EvalLayer(Gw.IslandNoise, Seed, P, 2.0 * VoxelSize(Lod));
					Shape += Nz.Value * Gw.IslandNoiseAmount;
					Shape /= std::sqrt(1.0 + Nz.Gradient.LengthSquared() * Gw.IslandNoiseAmount * Gw.IslandNoiseAmount);
					Island = std::fmin(Island, Shape);
					bIslandTop = Y > Top - 3.0;
				}
			}

			if (Island < D)
			{
				D = Island;
				Out.Material = Island < 2.0 * VoxelSize(Lod) ? (bIslandTop && !Arch.Biomes.empty() ? IslandBiomeMaterial(P) : Gw.IslandRockMaterial) : Mat::None;
			}
			Out.Distance = static_cast<float>(D);
			return Out;
		}

		uint8_t IslandBiomeMaterial(const DVec3& P) const
		{
			SurfaceInfo S;
			const double R = P.Length();
			const DVec3 Dir = P / R;
			const double Alt = R - Radius;
			Climate(Dir, EvalMacroNode(Dir, 0), Alt, 0.0, S);
			PickBiome(Alt, S);
			return S.Biome >= 0 ? Arch.Biomes[static_cast<size_t>(S.Biome)].SurfaceMaterial : Arch.Gas.IslandRockMaterial;
		}
	};
} // namespace AV::PlanetGen
