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
//   d   = smin(d, spires) ; smax(d, -caves) ; smin(d, ruins)   (ruins: AVPGRuins.h blueprints)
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
#include "AVPGCrags.h"
#include "AVPGEcology.h"
#include "AVPGNoise.h"
#include "AVPGTrails.h"
#include "AVPGValleys.h"
#include "AVPGMaterials.h"
#include "Pure/AVDensity.h"
#include "Pure/AVEnvironmentModel.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <memory>
#include <mutex>
#include <unordered_map>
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
		int32_t Biome3 = -1;          // only on worlds with a terrain map
		double Blend3 = 0.0;          // weight of Biome3, 0..1/3; the first biome has what is left
		bool bUnderwater = false;
		double StrataOffset = 0.0;    // m added to depth before the strata lookup (folds, outcrops)
		double CaveRegion = -1.0;     // cave-system mask; caves exist where > CaveDef::RegionThreshold
		/** Water surface height above the mean radius covering this point (NoWater if none). */
		double WaterLevel = -1.0e30;
		/** Distance to the nearest lake centre in lake radii (capped at 4; 4 = no lake). */
		double LakeT = 4.0;
		double Marsh = 0.0; // share of a marsh's pools and hummocks in the ground (LakeT follows their water's edge)
		uint64_t LakeId = 0;
		bool bLakeFrozen = false;
		/**
		 * Share of this point's ground cell covered by a lake too small for the LOD (0..1). Such a
		 * lake is not carved: its bed would alias into node-sized pits, dark spots from orbit and
		 * holes down to the ocean cap. It is drawn as flat ground at the water level with the Water
		 * material blended in by coverage instead.
		 */
		double LakeCover = 0.0;

		// Ecology (AVPGEcology.h), 0..1. Left at these values on worlds without one.
		double Soil = 0.5;       // soil moisture
		double Open = 1.0;       // glade: 0 closed forest, 1 open
		double Light = 1.0;      // light that reaches the ground
		double Turf = 0.0;       // ground hidden by turf
		double Footing = 1.0;    // how steep a slope is for roots and soil, of its slope: broken ground, not one smooth line
		double Trail = 0.0;      // animal trail: share of the ground trodden bare
		double Stream = 0.0;     // bed of a valley's stream
		double Spray = 0.0;      // rock kept wet by a valley's falls
		double Valley = 0.0;     // share of a valley's shape in the ground
		double Crag = 0.0;       // slope of a valley's rock without its thin beds
		double Snow = 0.0;       // ground under lasting snow
		double Meadow = 0.0;     // kept open by a valley's lake: hardly a tree, no reeds
	};

	constexpr double NoWater = -1.0e30;

	/** One basin of a marsh: PlanetGenerator::PoolAt. */
	struct PoolCell
	{
		bool bValid = false;
		double U = 0.0, V = 0.0; // its middle, in cells of the grid
		double Level = 0.0;      // water surface, m above the mean radius
	};

	/** A validated lake (see LakeDef). Pure function of (seed, archetype, lake cell). */
	struct LakeSite
	{
		bool bValid = false;
		uint64_t Id = 0;
		DVec3 Centre;          // on the reference sphere, frame-local metres
		double Radius = 0.0;   // shoreline radius, m
		double Level = 0.0;    // water surface, m above the mean radius
		double Depth = 0.0;    // centre depth below the level, m
		bool bFrozen = false;
		double Bank = 0.6;     // width of the bank outside the shore, fraction of the radius
		bool bBays = false;    // the shore wanders inside Radius (Valleys::ShoreAt)
		DVec3 Side;            // unit tangent across the longer way of such a lake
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
		DVec3 Fall;                   // gradient of the land's large shapes, without a crease anywhere (with a terrain map)
		double TempNoise = 0.0;
		double MoistNoise = 0.0;
		double CaveRegion = -1.0;
		double StrataOffset = 0.0;
		double Rugged = 0.0;          // local relief of the terrain map, m (0 without one)
		double DryLand = 0.0;         // m above the sea that land of the map keeps, whatever relief is added
		double Inland = 0.0;          // 0 beside the open sea .. 1 beyond its sand
		double Stray = 0.0;           // TerrainMapDef::Borders
	};

	/** The two tunnel fields at a cave-lattice node. */
	struct CaveNode
	{
		double A = 0.0, B = 0.0;
		DVec3 GA, GB;
	};

	/**
	 * What the volume needs from the tunnel fields at a cave-lattice node, packed for one 2-wide
	 * SIMD lane pair: V[0] = tube value sqrt(A^2 + B^2) (noise units, 0 on a tunnel axis),
	 * V[1] = metres per tube unit, 1 / |grad tube|. Samples interpolate these two values
	 * trilinearly (generation v2; v1 interpolated A, B and both gradients, then took the square
	 * roots per sample, which was four times the arithmetic for a visually identical tunnel).
	 */
	struct alignas(16) CavePacked
	{
		double V[2];
	};

	/**
	 * Dense, lazily filled block of the cave lattice covering one SampleColumns call's bounding box.
	 * Replaces eight hash probes per cell change with direct indexing. Node values are a pure
	 * function of the node index, so a node read here has the same bits as one from the hash cache.
	 */
	struct CaveGrid
	{
		static constexpr int64_t MaxNodes = 28 * 28 * 28; // ~1.4 MB of nodes per thread at most
		bool bActive = false;
		int32_t Lod = -1;
		int64_t X0 = 0, Y0 = 0, Z0 = 0;
		int64_t NX = 0, NY = 0, NZ = 0;
		std::vector<CavePacked> Nodes;
		std::vector<uint32_t> Stamps;     // == Epoch when the node is filled
		std::vector<uint32_t> CellStamps; // == Epoch when all eight corners of the cell are filled
		int64_t CornerOffset[8] = {};
		int64_t LastBase = -1;                  // consecutive samples usually share a cell
		double ExactInvSpacing = 0.0;           // 1 / spacing when that is exact (power of two), else 0
		const CavePacked* LastCorners[8] = {};
		uint32_t Epoch = 1;

		/** Start a block (all nodes empty) in O(1); false when the box is too large (hash path then). */
		bool Begin(int32_t InLod, int64_t InX0, int64_t InY0, int64_t InZ0, int64_t InX1, int64_t InY1, int64_t InZ1)
		{
			bActive = false;
			NX = InX1 - InX0 + 1;
			NY = InY1 - InY0 + 1;
			NZ = InZ1 - InZ0 + 1;
			if (NX <= 0 || NY <= 0 || NZ <= 0 || NX > MaxNodes || NY > MaxNodes || NZ > MaxNodes || NX * NY * NZ > MaxNodes)
			{
				return false;
			}
			const size_t Count = static_cast<size_t>(NX * NY * NZ);
			if (Nodes.size() < Count)
			{
				Nodes.resize(Count);
				Stamps.resize(Count, 0);
				CellStamps.resize(Count, 0);
			}
			if (++Epoch == 0)
			{
				for (uint32_t& S : Stamps) S = 0;
				for (uint32_t& S : CellStamps) S = 0;
				Epoch = 1;
			}
			for (int32_t K = 0; K < 8; ++K)
			{
				CornerOffset[K] = (K & 1) + NX * (((K >> 1) & 1) + NY * (K >> 2));
			}
			LastBase = -1;
			Lod = InLod;
			X0 = InX0;
			Y0 = InY0;
			Z0 = InZ0;
			bActive = true;
			return true;
		}

		void End() { bActive = false; }

		/** Index of the cell's (0,0,0) node when all eight corners are inside the block, else -1. */
		int64_t CellIndex(int64_t IX, int64_t IY, int64_t IZ) const
		{
			const int64_t X = IX - X0, Y = IY - Y0, Z = IZ - Z0;
			if (X < 0 || Y < 0 || Z < 0 || X + 1 >= NX || Y + 1 >= NY || Z + 1 >= NZ)
			{
				return -1;
			}
			return X + NX * (Y + NY * Z);
		}
	};

	/**
	 * Memo of lattice nodes (single thread). Open addressing, 16-slot probe runs.
	 *
	 * Every slot carries the epoch it was written in. Reset() starts a new epoch in O(1) (the
	 * caches total ~2 MB; clearing them per call used to cost ~90 us, which dominated the
	 * one-sample SampleColumns calls AVVoxel makes for LOD seams).
	 *
	 * Transient caches (bPersistent = false) treat every older slot as empty: one call's memo.
	 *
	 * Persistent caches keep older slots as valid hits across calls on the same thread. That is
	 * safe because every value is a pure function of (generator, key): slots are tagged with the
	 * owning generator's id, and keys already carry the LOD salt. Slots written in the current
	 * epoch are pinned, so a pointer handed out during a call stays valid until the next Reset();
	 * older slots are recycled when a probe run has no empty slot. A full run of pinned slots
	 * returns nullptr (the caller computes into a local), which costs speed, never a value.
	 */
	template <typename TValue>
	class NodeCache
	{
	public:
		explicit NodeCache(uint32_t Log2Capacity, bool bInPersistent = false)
			: Mask((1u << Log2Capacity) - 1u)
			, bPersistent(bInPersistent)
			, Keys(static_cast<size_t>(Mask) + 1u, 0)
			, Stamps(static_cast<size_t>(Mask) + 1u, 0)
			, Owners(static_cast<size_t>(Mask) + 1u, 0)
			, Values(static_cast<size_t>(Mask) + 1u)
		{
		}

		/** Existing entry (bFound = true), a freshly claimed slot to fill (bFound = false), or nullptr when full. */
		TValue* FindOrClaim(uint64_t Key, bool& bFound)
		{
			bFound = false;
			uint32_t Free = ~0u;
			for (uint32_t Probe = 0, I = Slot(Key); Probe < 16; ++Probe, I = (I + 1) & Mask)
			{
				const uint32_t St = Stamps[I];
				const bool bLive = bPersistent ? St != 0 : St == Epoch;
				if (!bLive)
				{
					// Entries are never removed, only recycled in place, so an empty slot ends the run.
					Free = Free == ~0u ? I : Free;
					break;
				}
				if (Keys[I] == Key && Owners[I] == Owner)
				{
					Stamps[I] = Epoch; // pin for this call
					bFound = true;
					return &Values[I];
				}
				if (St != Epoch && Free == ~0u)
				{
					Free = I; // stale (persistent): recyclable if the key is not further along
				}
			}
			if (Free == ~0u)
			{
				return nullptr;
			}
			Stamps[Free] = Epoch;
			Keys[Free] = Key;
			Owners[Free] = Owner;
			++Count;
			return &Values[Free];
		}

		/** Start a new call for generator InOwner: forgets everything (transient) or unpins it (persistent). */
		void Reset(uint32_t InOwner = 0)
		{
			Count = 0;
			Owner = InOwner;
			if (++Epoch == 0)
			{
				// Wrapped after 4 billion resets: clear for real once.
				for (uint32_t& S : Stamps) S = 0;
				Epoch = 1;
			}
		}

		/** Slots claimed since the last Reset(). */
		uint32_t Num() const { return Count; }

	private:
		uint32_t Slot(uint64_t Key) const { return static_cast<uint32_t>(Mix64(Key)) & Mask; }
		uint32_t Mask;
		bool bPersistent;
		uint32_t Epoch = 1;
		uint32_t Owner = 0;
		std::vector<uint64_t> Keys;
		std::vector<uint32_t> Stamps;
		std::vector<uint32_t> Owners;
		std::vector<TValue> Values;
		uint32_t Count = 0;
	};

	/**
	 * A validated ruin site (see RuinLayer): a pure function of (seed, archetype, layer, lattice
	 * cell) except BaseRadius, which follows the ground at the LOD it was evaluated for.
	 */
	struct RuinSite
	{
		bool bValid = false;
		int32_t Layer = -1;
		int32_t Blueprint = -1;  // index into RuinLibrary()
		uint64_t Hash = 0;       // stable id
		DVec3 Up;                // unit, radial at the centre
		DVec3 East;              // blueprint +X
		DVec3 North;             // blueprint +Z
		double Ground = 0.0;     // ground height at the centre, m above the mean radius
		double BaseRadius = 0.0; // radius of the blueprint origin (ground minus burial)
		double Scale = 1.0;
		double Decay = 0.0;
		double Burial = 0.0;     // m sunk
		double Found = 0.0;      // foundation depth in blueprint metres
		double Cover = 0.0;      // 0..1 cover strength
		double Erosion = 0.0;    // m
	};

	/** Decay state of every part of one ruin site (see PlanetGenerator::PartState), computed once per call. */
	struct RuinPartStates
	{
		static constexpr int32_t MaxParts = 64;
		uint64_t Key = 0;      // site hash; 0 = empty
		uint64_t Present = 0;  // bit per part
		uint64_t Cut = 0;      // bit per part
		// Plain arrays (no member initialisers): a stack instance costs nothing until filled.
		double CutY[MaxParts];
		double CutN[MaxParts][3];
	};

	/** Caches shared by every sample of one SampleBlock / SampleColumns call. Pass nullptr for one-off queries. */
	struct SampleContext
	{
		// Surface, macro and lake values are pure in (generator, salted key): they persist across
		// calls on a thread, so vertically stacked chunks and neighbours reuse the same columns.
		// Cave keys carry no LOD, so that memo is per call.
		NodeCache<SurfaceInfo> Surface{13, true};
		NodeCache<MacroInfo> Macro{11, true};
		NodeCache<CavePacked> Caves{12};
		NodeCache<LakeSite> Lakes{7, true};
		NodeCache<PoolCell> Pools{8, true};
		NodeCache<ValleySite> Valleys{6, true};
		NodeCache<RuinSite> Ruins{7, true};
		RuinPartStates RuinStates[4];
		uint32_t RuinStatesNext = 0;
		CaveGrid CaveBlock;

		/** The four trail cells that can reach the lattice cell looked at last; kept across calls. */
		struct
		{
			uint32_t Owner = ~0u;
			int32_t Face = -1;
			int64_t I = -1, J = -1;
			std::shared_ptr<const Trails::Cell> Cells[4];
		} Trail;

		// Consecutive samples usually fall in the same lattice cell: remember the last one.
		uint64_t LastSurfaceKey = ~0ull;
		const SurfaceInfo* LastSurface[4] = {};
		uint64_t LastCaveKey = ~0ull;
		const CavePacked* LastCave[8] = {};
		uint64_t LastMacroKey = ~0ull;
		const MacroInfo* LastMacro[4] = {};
		double LastMacroHeights[16] = {}; // see PlanetGenerator::MacroHeights

		/** Start a call for the generator with cache id Owner (see PlanetGenerator::CacheId). */
		void Reset(uint32_t Owner = 0)
		{
			Surface.Reset(Owner);
			Macro.Reset(Owner);
			Caves.Reset(Owner);
			Lakes.Reset(Owner);
			Pools.Reset(Owner);
			Valleys.Reset(Owner);
			Ruins.Reset(Owner);
			for (RuinPartStates& St : RuinStates)
			{
				St.Key = 0; // part states depend on the generator: never carry them across calls
			}
			RuinStatesNext = 0;
			CaveBlock.End();
			LastSurfaceKey = ~0ull;
			LastCaveKey = ~0ull;
			LastMacroKey = ~0ull;
		}
	};

	/**
	 * A SampleContext borrowed from the calling thread for the duration of one call, reset on entry.
	 * Re-entrant: a nested lease on the same thread gets a private context instead.
	 */
	class ThreadContextLease
	{
	public:
		/** Owner: the calling generator's CacheId(), so persistent memos never mix two planets. */
		explicit ThreadContextLease(uint32_t Owner)
		{
			Slot& S = ThreadSlot();
			if (!S.bBusy)
			{
				if (!S.Ctx)
				{
					S.Ctx.reset(new SampleContext());
				}
				S.bBusy = true;
				bLeased = true;
				Ctx = S.Ctx.get();
				Ctx->Reset(Owner);
			}
			else
			{
				Owned.reset(new SampleContext());
				Ctx = Owned.get();
				Ctx->Reset(Owner);
			}
		}
		~ThreadContextLease()
		{
			if (bLeased)
			{
				ThreadSlot().bBusy = false;
			}
		}
		ThreadContextLease(const ThreadContextLease&) = delete;
		ThreadContextLease& operator=(const ThreadContextLease&) = delete;

		SampleContext* Get() const { return Ctx; }

	private:
		struct Slot
		{
			std::unique_ptr<SampleContext> Ctx;
			bool bBusy = false;
		};
		static Slot& ThreadSlot()
		{
			static thread_local Slot S;
			return S;
		}
		SampleContext* Ctx = nullptr;
		std::unique_ptr<SampleContext> Owned;
		bool bLeased = false;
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
			, Map(Desc.Archetype.Kind == WorldKind::Rocky && !Desc.Archetype.Terrain.Map.File.empty() ? Desc.Map : nullptr)
		{
			if (Map)
			{
				Arch.Climate.LatitudeCurve = Arch.Terrain.Map.LatitudeCurve;
				Arch.Climate.EquatorTempC = Arch.Terrain.Map.EquatorTempC;
				for (LandmarkLayer& L : Arch.Landmarks)
				{
					// Basins kilometres wide would redraw the map; mesas and spires only stand on it.
					L.Probability = L.Kind == LandmarkKind::Crater ? 0.0 : L.Probability;
				}
			}
			for (const LandmarkLayer& L : Arch.Landmarks)
			{
				NumSpireLayers += L.Kind == LandmarkKind::Spire ? 1 : 0;
			}
			if (Arch.Kind == WorldKind::Rocky)
			{
				const size_t NumRuin = Arch.Ruins.size() < static_cast<size_t>(MaxRuinLayers) ? Arch.Ruins.size() : static_cast<size_t>(MaxRuinLayers);
				for (size_t I = 0; I < NumRuin; ++I)
				{
					const RuinLayer& L = Arch.Ruins[I];
					RuinLayerRt Rt;
					for (const std::string& N : L.Blueprints)
					{
						const int32_t B = FindRuinBlueprint(N);
						if (B >= 0)
						{
							Rt.Blueprints.push_back(B);
						}
					}
					for (const std::string& N : L.Biomes)
					{
						for (size_t B = 0; B < Arch.Biomes.size(); ++B)
						{
							if (Arch.Biomes[B].Name == N)
							{
								Rt.Biomes.push_back(static_cast<int32_t>(B));
							}
						}
					}
					Rt.bAnyBiome = L.Biomes.empty();
					Rt.Influence = L.InfluenceRadius();
					Rt.MaxHeight = L.MaxHeight();
					RuinRt.push_back(Rt);
				}
			}
			for (const BiomeDef& B : Arch.Biomes)
			{
				BiomeCrowns.push_back(Ecology::CrownPerGround(B));
			}
			PlaceStartMeadow();
			ComputeBounds();
			FreezeMapLakes();
		}

		/** 0..1: how far a point lies in the meadow by the start (TerrainMapDef::MeadowEast); 1 = nothing taller than grass. */
		double StartMeadow(const DVec3& Dir) const
		{
			const TerrainMapDef& M = Arch.Terrain.Map;
			const DVec3 Off = (Dir - MeadowCentre) * Radius;
			if (!bStartMeadow || Off.LengthSquared() >= M.MeadowHalfLength * M.MeadowHalfLength)
			{
				return 0.0;
			}
			const double P = Dot(Off, MeadowAlong) / M.MeadowHalfLength, W = Dot(Off, MeadowAcross) / M.MeadowHalfWidth;
			const double T = P * P + W * W;
			if (T >= 1.0)
			{
				return 0.0;
			}
			// An oval with a crooked edge.
			const NoiseLayer Edge{NoiseKind::Fbm, 90.0, 3, 2.0, 0.5, 0.0, 0x3EAD0ull};
			const double S = std::sqrt(T), N = EvalLayer(Edge, Seed, Dir * Radius, 0.0).Value;
			return 1.0 - SmoothStep(0.78, 1.0, S + S * (1.0 - S) * N);
		}

		/**
		 * Tag for per-thread memos. Unique per constructed generator (copies share it, and are
		 * identical), never 0, so lattice values memoised for one planet are never read for another.
		 */
		uint32_t CacheId() const { return Id; }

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
			E.HeatCapacityRatio = Arch.Atmosphere.Composition.rfind("CO2", 0) == 0 ? 1.3 : 1.4; // as IAVPlanetDescription
			E.bDeepAtmosphere = Arch.Kind == WorldKind::GasGiant && Arch.Atmosphere.SeaLevelDensity > 0.0;
			return E;
		}

		// --- Surface ------------------------------------------------------------------------

		/**
		 * A trail cell takes some 40 ms to make, four are needed for a place. So only ground that is meshed or
		 * planted near the player may have them made; questions about places anywhere on the planet may not.
		 */
		enum class TrailUse : uint8_t
		{
			Make,   // made when missing: the exact ground
			IfMade, // as they are now: exact where the player is, without trails far away. Never with a SampleContext
			None,
		};
		/** As a Lod: the LOD 0 field without trails, for a single look at far ground (the mesher's shorelines). */
		static constexpr int32_t FarFromHere = -1;

		/**
		 * Heightfield, climate and biome in direction Dir (unit vector). Rocky worlds only.
		 * Large-scale relief and climate noise come from the macro lattice (see MacroAt); everything
		 * with detail near the voxel scale (biome relief, detail, stamps) is evaluated here exactly.
		 * Lod FarFromHere is LOD 0 without animal trails.
		 */
		SurfaceInfo QuerySurface(const DVec3& Dir, int32_t Lod, SampleContext* Ctx = nullptr, TrailUse Use = TrailUse::Make) const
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

			// A valley reshapes the relief before the climate reads it: forest on its floor, snow on its peaks.
			ValleySite Valley;
			Valleys::Shape Vs;
			const bool bValley = Lod <= ValleyMaxLod && FindValley(Q, Ctx, Valley);
			if (bValley)
			{
				Vs = Valleys::Evaluate(Valley, Arch.Valleys.Reach, Arch.Valleys.Sharpen, Seed, Q, MinWave, H, Mc.BaseGrad);
				const double Diff = Vs.Height - H;
				G = G * (1.0 - Vs.Weight) + Vs.Gradient * Vs.Weight + Vs.WeightGradient * Diff;
				H += Diff * Vs.Weight;
			}

			// Climate and biome from the pre-detail height (so detail does not speckle biomes).
			Climate(Dir, Mc, H, Cv, S);
			S.TemperatureC -= Arch.Valleys.PeakChill * Vs.Peak * Vs.Weight;
			PickBiome(H, S, Mc.Stray, Mc.Inland);

			// Biome relief, blended across the border.
			if (S.Biome >= 0)
			{
				AddRelief(Arch.Biomes[static_cast<size_t>(S.Biome)], 1.0 - S.Blend2 - S.Blend3, Q, MinWave, H, G);
				if (S.Biome2 >= 0 && S.Blend2 > 0.0)
				{
					AddRelief(Arch.Biomes[static_cast<size_t>(S.Biome2)], S.Blend2, Q, MinWave, H, G);
				}
				if (S.Biome3 >= 0 && S.Blend3 > 0.0)
				{
					AddRelief(Arch.Biomes[static_cast<size_t>(S.Biome3)], S.Blend3, Q, MinWave, H, G);
				}
			}

			if (T.DetailHeight > 0.0)
			{
				const NoiseSample D = EvalLayer(T.Detail, Seed, Q, MinWave);
				const double Crags = Map ? (Mc.Rugged * 0.008 < CragsMax ? Mc.Rugged * 0.008 : CragsMax) : 0.0; // steep land is broken land
				const double Amount = T.DetailHeight * (1.0 + Crags) * (1.0 - 0.7 * Vs.Calm); // valley floors were levelled by ice
				H += D.Value * Amount;
				G += D.Gradient * Amount;
			}
			if (Map && Vs.Weight < 1.0)
			{
				// Gullies and ribs. Valleys have their own.
				Crags::Add(T.Map.Gullies, 1.0 - Vs.Weight, Mc.Rugged, Seed, Dir, Q, MinWave, Mc.Fall, H, G);
			}
			if (Mc.DryLand > 0.0)
			{
				KeepDry(Mc.DryLand, H, G);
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
			S.WaterLevel = T.bHasOcean ? 0.0 : NoWater;

			if (Vs.Stream > 0.0)
			{
				double Bed = Vs.Bed;
				DVec3 GBed = Vs.BedGradient;
				// Cut into the ground that is there: where relief leaves that lower than the valley's floor, a bed at the height of
				// the floor lay on a dam, and its water stood over the meadow beside it.
				if (const double Low = Bed + Vs.Dug - H; Low > 0.0)
				{
					Bed -= Low < 2.5 ? Low : 2.5;
					GBed = Low < 2.5 ? G - Vs.DugGradient : GBed;
				}
				const double Diff = Bed - H;
				G = G * (1.0 - Vs.Stream) + GBed * Vs.Stream + Vs.StreamGradient * Diff;
				H += Diff * Vs.Stream;
				S.Stream = Vs.Stream;
			}
			S.Meadow = Vs.Meadow;
			S.Spray = Vs.Wet * Vs.Weight;
			S.Valley = Vs.Weight;
			S.Crag = Vs.Crag * Vs.Weight;

			// Lakes last: they flatten everything above into a bed and bank around a fixed level.
			LakeSite Lake;
			if (FindLakeSite(Q, Ctx, Lake))
			{
				ApplyLake(Lake, Q, Lod, H, G, S);
			}
			else if (Lod <= PoolMaxLod)
			{
				ApplyPools(Dir, Q, Lod, Ctx, H, G, S);
			}
			if (Map)
			{
				ApplyMapLake(Dir, Lod, H, G, S);
			}

			S.Height = H;
			S.Gradient = G - Dir * Dot(G, Dir);
			S.Slope = S.Gradient.Length();
			S.bUnderwater = H < S.WaterLevel;
			if (Arch.Trails.bEnabled && Use != TrailUse::None && Lod >= 0 && Lod <= TrailMaxLod && S.Biome >= 0 && !S.bUnderwater)
			{
				ApplyTrail(Dir, Lod, Ctx, Use, S);
			}
			if (Arch.Ecology.bEnabled && S.Biome >= 0)
			{
				ApplyEcology(Dir, Q, MinWave, S);
			}
			return S;
		}

		// --- Volume -------------------------------------------------------------------------

		/**
		 * The ground under direction Dir as the volume sees it: bilinear over the LOD's lattice
		 * nodes (see CubeSphere). Continuous everywhere, exact at nodes. Vegetation and gameplay
		 * probes should use this, so they sit on the same surface the mesher builds.
		 */
		SurfaceInfo InterpolatedSurface(const DVec3& Dir, int32_t Lod, SampleContext* Ctx = nullptr, TrailUse Use = TrailUse::Make) const
		{
			if (Use != TrailUse::Make)
			{
				Ctx = nullptr; // its memos hold the exact ground
			}
			const int64_t N = CubeSphere::Resolution(Radius, VoxelSize(Lod));
			const LatticeCell Cell = Locate(Dir, N, LodSalt(Lod));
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
						*Slot = QuerySurface(Cell.NodeDirection(K, N), Lod, Ctx, Use);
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
			S.LakeT = 0.0;
			S.Marsh = 0.0;
			S.Soil = S.Open = S.Light = S.Footing = 0.0;
			int32_t Dominant = 0;
			int32_t Wettest = 0;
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
				S.LakeT += Nd.LakeT * W;
				S.Marsh += Nd.Marsh * W;
				S.LakeCover += Nd.LakeCover * W;
				S.Soil += Nd.Soil * W;
				S.Open += Nd.Open * W;
				S.Light += Nd.Light * W;
				S.Footing += Nd.Footing * W;
				S.Turf += Nd.Turf * W;
				S.Trail += Nd.Trail * W;
				S.Stream += Nd.Stream * W;
				S.Spray += Nd.Spray * W;
				S.Valley += Nd.Valley * W;
				S.Crag += Nd.Crag * W;
				S.Snow += Nd.Snow * W;
				S.Meadow += Nd.Meadow * W;
				Dominant = W > Cell.W[Dominant] ? K : Dominant;
				Wettest = Nd.WaterLevel > Nodes[Wettest]->WaterLevel ? K : Wettest;
			}
			// Water is flat: take the highest surface among the four nodes, not a blend.
			S.WaterLevel = Nodes[Wettest]->WaterLevel;
			S.LakeId = Nodes[Wettest]->LakeId;
			S.bLakeFrozen = Nodes[Wettest]->bLakeFrozen;
			S.Gradient = S.Gradient - Dir * Dot(S.Gradient, Dir);
			S.Slope = S.Gradient.Length();
			S.Biome = Nodes[Dominant]->Biome;
			S.Biome2 = Nodes[Dominant]->Biome2;
			S.Blend2 = Nodes[Dominant]->Blend2;
			S.Biome3 = Nodes[Dominant]->Biome3;
			S.Blend3 = Nodes[Dominant]->Blend3;
			S.bUnderwater = S.Height < S.WaterLevel;
			return S;
		}

		/** Macro-lattice spacing at an LOD: 16 voxels, capped so every macro field is sampled 8x per wavelength. */
		double MacroSpacing(int32_t Lod) const
		{
			const double S = 16.0 * VoxelSize(Lod);
			return S < MacroLimit ? S : MacroLimit;
		}

		/** True when MacroAt evaluates the macro fields at the ground node instead of a coarser lattice. */
		bool DirectMacro(int32_t Lod) const { return MacroSpacing(Lod) < 2.0 * VoxelSize(Lod); }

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
			const ThreadContextLease Lease(CacheId());
			SampleContext& Ctx = *Lease.Get();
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
			const double CX = FastFloor(Q.X / Cell), CY = FastFloor(Q.Y / Cell), CZ = FastFloor(Q.Z / Cell);
			if (!LandmarkInCell(LayerIndex, static_cast<int64_t>(CX), static_cast<int64_t>(CY), static_cast<int64_t>(CZ), Out))
			{
				return false;
			}
			return (Q - Out.Center).LengthSquared() <= Infl * Infl;
		}

		/** The landmark of layer LayerIndex placed in lattice cell (IX, IY, IZ), if any. */
		bool LandmarkInCell(size_t LayerIndex, int64_t IX, int64_t IY, int64_t IZ, LandmarkHit& Out) const
		{
			const LandmarkLayer& L = Arch.Landmarks[LayerIndex];
			const double Cell = L.CellSize;
			const double Infl = L.InfluenceRadius();
			const double CX = static_cast<double>(IX), CY = static_cast<double>(IY), CZ = static_cast<double>(IZ);
			const uint64_t H = CornerHash(SubSeed(Seed, 0x1A4D3A2Cull + LayerIndex), IX, IY, IZ);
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
			Out.Center = Cs;
			Out.Radius = Lerp(L.RadiusMin, L.RadiusMax, HashToUnit(Mix64(H ^ 0x44)));
			Out.Height = Lerp(L.HeightMin, L.HeightMax, HashToUnit(Mix64(H ^ 0x55)));
			Out.Hash = H;
			return true;
		}

		/**
		 * Every landmark of one layer on the whole body (e.g. the volcano layer, whose sites are the
		 * eruption vents of AVCore's hazard model). Visits every lattice cell the reference sphere
		 * passes through: ~ (2R / CellSize)^3 hashes, so call it once per body. Order is deterministic.
		 */
		void EnumerateLandmarks(size_t LayerIndex, std::vector<LandmarkHit>& Out) const
		{
			if (LayerIndex >= Arch.Landmarks.size())
			{
				return;
			}
			const double Cell = Arch.Landmarks[LayerIndex].CellSize;
			const int64_t N = static_cast<int64_t>(std::ceil(Radius / Cell)) + 1;
			const double HalfDiag = 0.8660254037844386 * Cell;
			for (int64_t Z = -N; Z < N; ++Z)
			{
				for (int64_t Y = -N; Y < N; ++Y)
				{
					for (int64_t X = -N; X < N; ++X)
					{
						const DVec3 Mid{(static_cast<double>(X) + 0.5) * Cell, (static_cast<double>(Y) + 0.5) * Cell, (static_cast<double>(Z) + 0.5) * Cell};
						if (std::fabs(Mid.Length() - Radius) > HalfDiag)
						{
							continue;
						}
						LandmarkHit Hit;
						if (LandmarkInCell(LayerIndex, X, Y, Z, Hit))
						{
							Out.push_back(Hit);
						}
					}
				}
			}
		}

		// --- Lakes --------------------------------------------------------------------------

		/** The lake whose influence (shore + bank) covers reference-sphere point Q, if any. */
		bool FindLakeSite(const DVec3& Q, SampleContext* Ctx, LakeSite& Out) const
		{
			const LakeDef& L = Arch.Lakes;
			if (!L.bEnabled || Arch.Kind != WorldKind::Rocky)
			{
				return false;
			}
			ValleySite Valley;
			if (FindValley(Q, Ctx, Valley))
			{
				// A valley has one lake of its own; EvaluateLakeSite keeps the others out.
				Out = LakeOf(Valley);
				const double Edge = Valley.LakeRadius * (1.0 + Out.Bank);
				return (Q - Valley.Centre).LengthSquared() <= Edge * Edge;
			}
			const double Cell = L.CellSize;
			const int64_t CX = static_cast<int64_t>(FastFloor(Q.X / Cell));
			const int64_t CY = static_cast<int64_t>(FastFloor(Q.Y / Cell));
			const int64_t CZ = static_cast<int64_t>(FastFloor(Q.Z / Cell));
			DVec3 Centre;
			uint64_t H = 0;
			if (!LakeCandidate(CX, CY, CZ, Centre, H) || (Q - Centre).LengthSquared() > L.InfluenceRadius() * L.InfluenceRadius())
			{
				return false;
			}
			const LakeSite* Site = nullptr;
			LakeSite Local;
			bool bFound = false;
			const uint64_t Name = CellKey(H, CX, CY, CZ);
			LakeSite* Slot = Ctx ? Ctx->Lakes.FindOrClaim(Name, bFound) : nullptr;
			if (Slot)
			{
				if (!bFound)
				{
					*Slot = EvaluateLakeSite(H, Name, Centre);
				}
				Site = Slot;
			}
			else
			{
				Local = EvaluateLakeSite(H, Name, Centre);
				Site = &Local;
			}
			if (!Site->bValid)
			{
				return false;
			}
			Out = *Site;
			return true;
		}

		/** Every valid lake whose shoreline comes within SearchRadius of the point above/below P. */
		void LakesNear(const DVec3& P, double SearchRadius, std::vector<LakeSite>& Out) const
		{
			const LakeDef& L = Arch.Lakes;
			if (!L.bEnabled || Arch.Kind != WorldKind::Rocky || P.LengthSquared() < 1.0)
			{
				return;
			}
			const DVec3 Q = P.Normalized() * Radius;
			VisitValleys(Q, SearchRadius + Arch.Valleys.LakeRadiusMax, [&](const ValleySite& V)
			{
				if ((V.Centre - Q).Length() <= SearchRadius + V.LakeRadius)
				{
					Out.push_back(LakeOf(V));
				}
				return true;
			});
			const double Reach = SearchRadius + L.InfluenceRadius();
			const double Cell = L.CellSize;
			const int64_t X0 = static_cast<int64_t>(std::floor((Q.X - Reach) / Cell)), X1 = static_cast<int64_t>(std::floor((Q.X + Reach) / Cell));
			const int64_t Y0 = static_cast<int64_t>(std::floor((Q.Y - Reach) / Cell)), Y1 = static_cast<int64_t>(std::floor((Q.Y + Reach) / Cell));
			const int64_t Z0 = static_cast<int64_t>(std::floor((Q.Z - Reach) / Cell)), Z1 = static_cast<int64_t>(std::floor((Q.Z + Reach) / Cell));
			for (int64_t Z = Z0; Z <= Z1; ++Z)
			{
				for (int64_t Y = Y0; Y <= Y1; ++Y)
				{
					for (int64_t X = X0; X <= X1; ++X)
					{
						DVec3 Centre;
						uint64_t H = 0;
						if (!LakeCandidate(X, Y, Z, Centre, H))
						{
							continue;
						}
						const double Dist = (Centre - Q).Length();
						if (Dist > SearchRadius + L.RadiusMax)
						{
							continue;
						}
						const LakeSite Site = EvaluateLakeSite(H, CellKey(H, X, Y, Z), Centre);
						if (Site.bValid && Dist <= SearchRadius + Site.Radius)
						{
							Out.push_back(Site);
						}
					}
				}
			}
		}

		// --- Alpine valleys -----------------------------------------------------------------

		/** The valley whose influence covers reference-sphere point Q, if any. */
		bool FindValley(const DVec3& Q, SampleContext* Ctx, ValleySite& Out) const
		{
			const ValleyDef& V = Arch.Valleys;
			if (!V.bEnabled)
			{
				return false;
			}
			const int64_t CX = static_cast<int64_t>(FastFloor(Q.X / V.CellSize));
			const int64_t CY = static_cast<int64_t>(FastFloor(Q.Y / V.CellSize));
			const int64_t CZ = static_cast<int64_t>(FastFloor(Q.Z / V.CellSize));
			const uint64_t Name = CellKey(SubSeed(Seed, 0xA1B17Eull), CX, CY, CZ);
			bool bFound = false;
			ValleySite* Slot = Ctx ? Ctx->Valleys.FindOrClaim(Name, bFound) : nullptr;
			if (bFound)
			{
				Out = *Slot;
			}
			else
			{
				Out = ValleyInCell(CX, CY, CZ, Name);
				if (Slot)
				{
					*Slot = Out;
				}
			}
			return Out.bValid && (Q - Out.Centre).LengthSquared() <= V.Reach * V.Reach;
		}

		/** Calls Visit(site) for valleys whose centre lies within SearchRadius of reference-sphere point Q, until it returns false. */
		template <typename F>
		void VisitValleys(const DVec3& Q, double SearchRadius, F&& Visit) const
		{
			const ValleyDef& V = Arch.Valleys;
			if (!V.bEnabled || Arch.Kind != WorldKind::Rocky)
			{
				return;
			}
			auto Low = [&](double X) { return static_cast<int64_t>(std::floor((X - SearchRadius) / V.CellSize)); };
			auto High = [&](double X) { return static_cast<int64_t>(std::floor((X + SearchRadius) / V.CellSize)); };
			for (int64_t Z = Low(Q.Z); Z <= High(Q.Z); ++Z)
			{
				for (int64_t Y = Low(Q.Y); Y <= High(Q.Y); ++Y)
				{
					for (int64_t X = Low(Q.X); X <= High(Q.X); ++X)
					{
						if (!CellMeetsSurface(X, Y, Z, V.CellSize))
						{
							continue;
						}
						const ValleySite Site = ValleyInCell(X, Y, Z, CellKey(SubSeed(Seed, 0xA1B17Eull), X, Y, Z));
						if (Site.bValid && (Site.Centre - Q).LengthSquared() <= SearchRadius * SearchRadius && !Visit(Site))
						{
							return;
						}
					}
				}
			}
		}

		/**
		 * The stream of a valley from its source to the lake, a point about every Step metres, on the finished ground.
		 * Water stands in every hollow as high as the way out of it, and reaches as far to the sides as the ground lets it.
		 */
		void TraceStream(const ValleySite& V, double Step, std::vector<StreamPoint>& Out) const
		{
			const ThreadContextLease Lease(CacheId());
			auto Ground = [&](const DVec3& Q) { return InterpolatedSurface(Q.Normalized(), 0, Lease.Get()).Height; };
			// A pool dug below the lake's level is no part of the lake: its water has to come from here (it lay dry, Kanpeki, 2026-12-29).
			auto InLake = [&](const DVec3& Q) { return InterpolatedSurface(Q.Normalized(), 0, Lease.Get()).bUnderwater; };
			std::vector<DVec3> Middle;
			std::vector<double> Bed;
			for (double U = V.HeadEnd - 60.0; U > 0.0; U -= Step)
			{
				const DVec3 Q = V.Centre + V.Axis * U + V.Side * Valleys::StreamOffset(V, Seed, U);
				StreamPoint P;
				P.Up = Q.Normalized();
				P.Height = Ground(Q);
				Bed.push_back(P.Height);
				// The water finds its way round a stone in the middle: the lowest place across counts, for now.
				const DVec3 Aside = Cross(P.Up, V.Axis) * (0.4 * V.StreamHalfWidth);
				for (const double X : {-2.0, -1.0, 1.0, 2.0})
				{
					const double H = Ground(Q + Aside * X);
					P.Height = H < P.Height ? H : P.Height;
				}
				Middle.push_back(Q);
				Out.push_back(P);
				if (P.Height + V.WaterDepth <= V.Level && InLake(Q))
				{
					break;
				}
			}
			const size_t Num = Out.size();
			double Below = V.Level; // the water downstream
			for (size_t K = Num; K-- > 0;)
			{
				const double Low = Out[K].Height + V.WaterDepth;
				Out[K].Height = Low > Below ? Low : Below;
				Out[K].Depth = Out[K].Height > Bed[K] ? Out[K].Height - Bed[K] : 0.0;
				Below = Out[K].Height;
			}
			for (size_t K = 1; K < Num; ++K)
			{
				// Steeper than 50 degrees, and not just one step of the bed: water falls free from a cliff, over a sill it stays on the stone.
				size_t Foot = K;
				while (Foot < Num && Out[Foot - 1].Height - Out[Foot].Height > 1.2 * Step) ++Foot;
				if (Foot > K && Out[K - 1].Height - Out[Foot - 1].Height > 2.5)
				{
					for (size_t J = K; J < Foot; ++J) Out[J].bFalling = true;
				}
				K = Foot > K ? Foot - 1 : K;
			}
			for (size_t K = 0; K < Num; ++K)
			{
				StreamPoint& P = Out[K];
				const DVec3 Way = Middle[K + 1 < Num ? K + 1 : K] - Middle[K > 0 ? K - 1 : 0];
				P.Across = Cross(P.Up, Way).Normalized();
				if (P.bFalling)
				{
					P.Left = P.Right = V.StreamHalfWidth;
					continue;
				}
				auto Reach = [&](const DVec3& To)
				{
					double Last = P.Depth > 0.05 ? P.Depth : 0.05, Crest = 1.0e9, CrestAt = 0.0;
					const double Most = P.Depth > V.WaterDepth + 0.1 ? MostStreamReach : 2.0 * V.StreamHalfWidth;
					for (double X = 1.0; X <= Most; X += 1.0)
					{
						const double Depth = P.Height - Ground(Middle[K] + To * X);
						if (Depth > P.Depth + 1.0)
						{
							return CrestAt > 0.0 ? CrestAt : X - 1.0; // over the edge of a cliff, beside its lip
						}
						if (X >= 0.8 * V.StreamHalfWidth && Depth < Crest)
						{
							Crest = Depth;
							CrestAt = X;
						}
						if (Depth <= 0.0 && X >= 0.8 * V.StreamHalfWidth) // nearer to the middle it is a stone in the stream
						{
							return X - 1.0 + (Last > 0.0 ? Last / (Last - Depth) : 0.0);
						}
						Last = Depth;
					}
					return CrestAt > 0.0 ? CrestAt : Most; // no bank as high as the water: to the crest of the one there is
				};
				P.Left = Reach(P.Across * -1.0);
				P.Right = Reach(P.Across);
				auto Bend = [&](const DVec3& At) { return Valleys::SillBend * EvalLayer(Valleys::Banks, Seed, At, 0.0).Value; };
				const double Mid = Bend(Middle[K]);
				P.SkewLeft = std::fmax(-3.0, std::fmin(3.0, Mid - Bend(Middle[K] - P.Across * P.Left)));
				P.SkewRight = std::fmax(-3.0, std::fmin(3.0, Mid - Bend(Middle[K] + P.Across * P.Right)));
				if (K > 0 && Out[K - 1].bFalling)
				{
					// The pool under a fall ends at its rock, wherever that stands: ended a step from the wall, its edge was seen from beside
					// the fall as a sheet cut off straight (Kanpeki, 2026-12-29).
					const DVec3 Back = Cross(P.Up, P.Across).Normalized();
					for (double X = 0.5; X <= 8.0; X += 0.5)
					{
						bool bOut = true;
						for (int32_t I = 0; I <= 8 && bOut; ++I)
						{
							bOut = Ground(Middle[K] + Back * X + P.Across * (I / 8.0 * (P.Left + P.Right) - P.Left)) > P.Height + 0.3;
						}
						P.Behind = X;
						if (bOut) break;
					}
				}
			}
		}

		/** The widest a valley's stream or pool gets to one side, m. */
		static constexpr double MostStreamReach = 22.0;

		// --- Ruins and points of interest ---------------------------------------------------

		static constexpr int32_t MaxRuinLayers = 8;
		/** Inside a ruin's influence, air distances are capped at this many voxels (meshers clamp at 8). */
		static constexpr double RuinBandVoxels = 8.25;

		/** Number of active ruin layers (rocky worlds; capped at MaxRuinLayers). */
		int32_t NumRuinLayers() const { return static_cast<int32_t>(RuinRt.size()); }

		/**
		 * The ruin site of layer LayerIndex whose influence covers reference-sphere point Q, with its
		 * base on the LOD's ground. False when the cell has no site, the site failed its ground
		 * checks, or Q is outside its influence.
		 */
		bool FindRuinSite(int32_t LayerIndex, const DVec3& Q, int32_t Lod, SampleContext* Ctx, RuinSite& Out) const
		{
			const RuinLayerRt& Rt = RuinRt[static_cast<size_t>(LayerIndex)];
			const double Cell = Arch.Ruins[static_cast<size_t>(LayerIndex)].CellSize;
			const int64_t CX = static_cast<int64_t>(FastFloor(Q.X / Cell));
			const int64_t CY = static_cast<int64_t>(FastFloor(Q.Y / Cell));
			const int64_t CZ = static_cast<int64_t>(FastFloor(Q.Z / Cell));
			DVec3 Centre;
			uint64_t H = 0;
			if (!RuinCandidate(LayerIndex, CX, CY, CZ, Centre, H))
			{
				return false;
			}
			if ((Q - Centre).LengthSquared() > Rt.Influence * Rt.Influence)
			{
				return false;
			}
			if (Ctx)
			{
				bool bFound = false;
				if (RuinSite* Slot = Ctx->Ruins.FindOrClaim(CellKey(H, CX, CY, CZ) ^ LodSalt(Lod), bFound))
				{
					if (!bFound)
					{
						*Slot = EvaluateRuinSite(LayerIndex, H, Centre, Lod);
					}
					Out = *Slot;
					return Out.bValid;
				}
			}
			Out = EvaluateRuinSite(LayerIndex, H, Centre, Lod);
			return Out.bValid;
		}

		/** Every valid ruin site (bases on the LOD 0 ground) within SearchRadius metres of P. */
		void RuinsNear(const DVec3& P, double SearchRadius, std::vector<RuinSite>& Out) const
		{
			if (RuinRt.empty() || P.LengthSquared() < 1.0)
			{
				return;
			}
			const DVec3 Q = P.Normalized() * Radius;
			for (int32_t L = 0; L < NumRuinLayers(); ++L)
			{
				const double Cell = Arch.Ruins[static_cast<size_t>(L)].CellSize;
				const double Reach = SearchRadius + RuinRt[static_cast<size_t>(L)].Influence;
				const int64_t X0 = static_cast<int64_t>(std::floor((Q.X - Reach) / Cell)), X1 = static_cast<int64_t>(std::floor((Q.X + Reach) / Cell));
				const int64_t Y0 = static_cast<int64_t>(std::floor((Q.Y - Reach) / Cell)), Y1 = static_cast<int64_t>(std::floor((Q.Y + Reach) / Cell));
				const int64_t Z0 = static_cast<int64_t>(std::floor((Q.Z - Reach) / Cell)), Z1 = static_cast<int64_t>(std::floor((Q.Z + Reach) / Cell));
				for (int64_t Z = Z0; Z <= Z1; ++Z)
				{
					for (int64_t Y = Y0; Y <= Y1; ++Y)
					{
						for (int64_t X = X0; X <= X1; ++X)
						{
							DVec3 Centre;
							uint64_t H = 0;
							if (!RuinCandidate(L, X, Y, Z, Centre, H) || (Centre - Q).Length() > SearchRadius)
							{
								continue;
							}
							const RuinSite Site = EvaluateRuinSite(L, H, Centre, 0);
							if (Site.bValid)
							{
								Out.push_back(Site);
							}
						}
					}
				}
			}
		}

		/** Display name of a site, e.g. "Temple of Velmaris". */
		std::string RuinSiteName(const RuinSite& Site) const
		{
			if (Site.Blueprint < 0)
			{
				return std::string();
			}
			return FormatRuinName(RuinLibrary()[static_cast<size_t>(Site.Blueprint)].NamePattern, Site.Hash);
		}

		/** Ground point at the centre of a site, frame-local metres. */
		DVec3 RuinSiteGroundPoint(const RuinSite& Site) const { return Site.Up * (Radius + Site.Ground); }

		/**
		 * Distance from P to the nearest ruin stone (no erosion relief, LOD 0 geometry, bases on the
		 * LOD-3 ground). Large when no ruin is near. Vegetation uses it to keep trunks out of walls,
		 * so it never depends on the viewing LOD.
		 */
		double RuinClearance(const DVec3& P, SampleContext* Ctx = nullptr) const
		{
			double Best = 1e9;
			const double R = P.Length();
			if (RuinRt.empty() || R < 1.0)
			{
				return Best;
			}
			const DVec3 Q = P / R * Radius;
			for (int32_t L = 0; L < NumRuinLayers(); ++L)
			{
				RuinSite Site;
				if (FindRuinSite(L, Q, 3, Ctx, Site))
				{
					RuinPartStates Local;
					const double D = RuinSiteDistance(Site, P, 0, Best, PartStatesFor(Site, Ctx, Local));
					Best = D < Best ? D : Best;
				}
			}
			return Best;
		}

		/**
		 * Tree survival near ruins, 0..1: 0 inside a site's glade (GladeClear metres beyond its
		 * footprint), rising linearly to 1 over GladeThin. Dir is a unit direction. The glade may
		 * cross the site's lattice cell, so neighbouring cells are checked; sites are decided on
		 * the LOD-3 ground (shared with FindRuinSite's per-call memo).
		 */
		double RuinGladeSurvival(const DVec3& Dir, SampleContext* Ctx = nullptr) const
		{
			double Best = 1.0;
			const DVec3 Q = Dir * Radius;
			for (int32_t L = 0; L < NumRuinLayers(); ++L)
			{
				const RuinLayer& Layer = Arch.Ruins[static_cast<size_t>(L)];
				const double Glade = Layer.GladeClear + Layer.GladeThin;
				if (Layer.GladeClear <= 0.0 || Glade <= 0.0)
				{
					continue;
				}
				const double Cell = Layer.CellSize;
				const double Reach = RuinRt[static_cast<size_t>(L)].Influence + Glade;
				const int64_t X0 = static_cast<int64_t>(FastFloor((Q.X - Reach) / Cell)), X1 = static_cast<int64_t>(FastFloor((Q.X + Reach) / Cell));
				const int64_t Y0 = static_cast<int64_t>(FastFloor((Q.Y - Reach) / Cell)), Y1 = static_cast<int64_t>(FastFloor((Q.Y + Reach) / Cell));
				const int64_t Z0 = static_cast<int64_t>(FastFloor((Q.Z - Reach) / Cell)), Z1 = static_cast<int64_t>(FastFloor((Q.Z + Reach) / Cell));
				for (int64_t X = X0; X <= X1; ++X)
				{
					for (int64_t Y = Y0; Y <= Y1; ++Y)
					{
						for (int64_t Z = Z0; Z <= Z1; ++Z)
						{
							DVec3 Centre;
							uint64_t H = 0;
							if (!RuinCandidate(L, X, Y, Z, Centre, H) || (Q - Centre).LengthSquared() > Reach * Reach)
							{
								continue;
							}
							RuinSite Site;
							bool bFound = false;
							RuinSite* Slot = Ctx ? Ctx->Ruins.FindOrClaim(CellKey(H, X, Y, Z) ^ LodSalt(3), bFound) : nullptr;
							if (Slot && bFound)
							{
								Site = *Slot;
							}
							else
							{
								Site = EvaluateRuinSite(L, H, Centre, 3);
								if (Slot)
								{
									*Slot = Site;
								}
							}
							if (!Site.bValid)
							{
								continue;
							}
							const double Foot = RuinLibrary()[static_cast<size_t>(Site.Blueprint)].FootprintRadius * Site.Scale;
							const double D = (Q - Centre).Length() - Foot - Layer.GladeClear;
							const double T = Layer.GladeThin > 0.0 ? D / Layer.GladeThin : (D > 0.0 ? 1.0 : 0.0);
							const double Clamped = T < 0.0 ? 0.0 : (T > 1.0 ? 1.0 : T);
							Best = Clamped < Best ? Clamped : Best;
						}
					}
				}
			}
			return Best;
		}

		/** A natural landmark (crater, mesa, spire) for maps: layer and hit. */
		struct LandmarkPoi
		{
			int32_t Layer = -1;
			LandmarkHit Hit;
		};

		/** Natural landmarks of layers with cells of at least MinCellSize metres within SearchRadius of P. */
		void LandmarksNear(const DVec3& P, double SearchRadius, double MinCellSize, std::vector<LandmarkPoi>& Out) const
		{
			if (Arch.Kind != WorldKind::Rocky || P.LengthSquared() < 1.0)
			{
				return;
			}
			const DVec3 Q = P.Normalized() * Radius;
			for (size_t I = 0; I < Arch.Landmarks.size(); ++I)
			{
				const LandmarkLayer& L = Arch.Landmarks[I];
				if (L.CellSize < MinCellSize)
				{
					continue;
				}
				const double Cell = L.CellSize;
				const double Reach = SearchRadius + L.InfluenceRadius();
				const int64_t X0 = static_cast<int64_t>(std::floor((Q.X - Reach) / Cell)), X1 = static_cast<int64_t>(std::floor((Q.X + Reach) / Cell));
				const int64_t Y0 = static_cast<int64_t>(std::floor((Q.Y - Reach) / Cell)), Y1 = static_cast<int64_t>(std::floor((Q.Y + Reach) / Cell));
				const int64_t Z0 = static_cast<int64_t>(std::floor((Q.Z - Reach) / Cell)), Z1 = static_cast<int64_t>(std::floor((Q.Z + Reach) / Cell));
				for (int64_t Z = Z0; Z <= Z1; ++Z)
				{
					for (int64_t Y = Y0; Y <= Y1; ++Y)
					{
						for (int64_t X = X0; X <= X1; ++X)
						{
							LandmarkHit Hit;
							if (!LandmarkInCell(I, X, Y, Z, Hit) || (Hit.Center - Q).Length() > SearchRadius)
							{
								continue;
							}
							Out.push_back({static_cast<int32_t>(I), Hit});
						}
					}
				}
			}
		}

		/**
		 * Radial columns (AVVoxel's chunk layout): Out[R * NumDirs + D] = f(Dirs[D], Radii[R], Lod).
		 *
		 * Contract (agreed with WS1): a pure function of (dir, r, lod). A one-element call gives the
		 * same bits as that (dir, r) inside any larger call. It is NOT required to equal Sample(P):
		 * the column path uses the given unit direction and radius directly instead of re-deriving
		 * them from P, which lets the ground be evaluated once per column. AVVoxel routes every
		 * density read through this path so seams agree. Lod FarFromHere: LOD 0 without animal trails.
		 */
		void SampleColumns(const DVec3* Dirs, int32_t NumDirs, const double* Radii, int32_t NumRadii, int32_t Lod, VoxelSample* Out) const
		{
			const ThreadContextLease Lease(CacheId());
			SampleContext& Ctx = *Lease.Get();
			BeginCaveBlock(Dirs, NumDirs, Radii, NumRadii, Lod, Ctx);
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

		/** Radii between which the surface of a set of columns lies (ColumnBounds). */
		struct ColumnRange
		{
			double SolidBelow = -1.0e300;  // solid at or below, tunnels or not
			double TunnelBelow = -1.0e300; // solid at or below where NoTunnel says so
			double AirAbove = 1.0e300;     // air at or above
		};

		/**
		 * Where the columns Dirs cross the surface at Lod: SampleColumns gives solid at every radius <= SolidBelow and
		 * air at every radius >= AirAbove, for each of these directions. Between SolidBelow and TunnelBelow only a
		 * tunnel can open the rock. Costs one ground evaluation per column; false when the world has no such ground.
		 *
		 * AVVoxel leaves chunks out on the strength of this, so whoever adds terrain must keep it true:
		 *  - A layer that changes the ground's height (in QuerySurface or below it) is covered here by itself, because the
		 *    ground is evaluated exactly. It must still widen Lo and Hi in ComputeBounds: outside those the planet is
		 *    plain air or bedrock and gets no chunks at all.
		 *  - A 3D shape in SampleRockyColumn that adds solid above the ground (like a spire) must raise Air here and Hi
		 *    there. One that takes solid away (like a tunnel) must lower Solid and Tunnel here down to its deepest point,
		 *    or be looked for in NoTunnel, and must lie above Lo - Caves.MaxDepth.
		 * The test ColumnBoundsHoldEverywhere checks it: give it places where the new feature stands.
		 */
		bool ColumnBounds(const DVec3* Dirs, int32_t NumDirs, int32_t Lod, ColumnRange& Out) const
		{
			if (Arch.Kind == WorldKind::GasGiant || NumDirs <= 0)
			{
				return false;
			}
			const ThreadContextLease Lease(CacheId());
			SampleContext& Ctx = *Lease.Get();
			const double Sure = VoxelSize(Lod) / 64.0; // solid still reads as solid after rounding to 1/128 voxel
			Out = ColumnRange{1.0e300, 1.0e300, -1.0e300};
			for (int32_t I = 0; I < NumDirs; ++I)
			{
				ColumnGround C;
				PrepareColumn(Dirs[I], Lod, &Ctx, C);
				const double Ground = Radius + C.Surface.Height;
				// Ruins and spires only add solid, tunnels only take it away, down to MaxDepth.
				const double Tunnel = Ground - 0.001 - (Sure + TunnelBlend) * C.SlopeNorm;
				const double Solid = C.CaveRegionFade > 0.0 ? Tunnel - Arch.Caves.MaxDepth : Ground - 0.001 - Sure * C.SlopeNorm;
				double Air = Ground + 0.001;
				for (int32_t K = 0; K < C.Spires.Num; ++K)
				{
					const LandmarkHit& Hit = C.Spires.Hits[K];
					const double Top = Radius + C.Spires.Ground[K] + Hit.Height + 2.0 * Hit.Radius + 2.0;
					Air = Air > Top ? Air : Top;
				}
				for (int32_t K = 0; K < C.Ruins.Num; ++K)
				{
					const RuinSite& Site = C.Ruins.Sites[K];
					const double Blend = Arch.Ruins[static_cast<size_t>(Site.Layer)].BlendRadius * Site.Scale;
					const double Top = Site.BaseRadius + RuinLibrary()[static_cast<size_t>(Site.Blueprint)].Height * Site.Scale + 2.0 * Blend + 3.0 * Site.Erosion + 2.0;
					Air = Air > Top ? Air : Top;
				}
				Out.SolidBelow = Out.SolidBelow < Solid ? Out.SolidBelow : Solid;
				Out.TunnelBelow = Out.TunnelBelow < Tunnel ? Out.TunnelBelow : Tunnel;
				Out.AirAbove = Out.AirAbove > Air ? Out.AirAbove : Air;
			}
			return true;
		}

		/**
		 * True when no tunnel comes near the block of columns Dirs between radii R0 and R1: rock below TunnelBelow is
		 * solid there. Looks at every tunnel node the block's samples blend, so it can only be too careful, never wrong.
		 */
		bool NoTunnel(const DVec3* Dirs, int32_t NumDirs, double R0, double R1, int32_t Lod) const
		{
			const CaveDef& Cv = Arch.Caves;
			if (!Cv.bEnabled || Lod > Cv.MaxLod)
			{
				return true;
			}
			double Lo[3] = {1e300, 1e300, 1e300}, Hi[3] = {-1e300, -1e300, -1e300};
			for (int32_t D = 0; D < NumDirs; ++D)
			{
				for (const double R : {R0, R1})
				{
					const DVec3 P = Dirs[D] * R;
					const double C[3] = {P.X, P.Y, P.Z};
					for (int32_t A = 0; A < 3; ++A)
					{
						Lo[A] = C[A] < Lo[A] ? C[A] : Lo[A];
						Hi[A] = C[A] > Hi[A] ? C[A] : Hi[A];
					}
				}
			}
			const double Sp = CaveSpacing(Lod), MinWave = 2.0 * VoxelSize(Lod);
			int64_t I0[3], I1[3];
			for (int32_t A = 0; A < 3; ++A)
			{
				I0[A] = static_cast<int64_t>(std::floor(Lo[A] / Sp));
				I1[A] = static_cast<int64_t>(std::floor(Hi[A] / Sp)) + 1;
				if (I1[A] - I0[A] > 64)
				{
					return false;
				}
			}
			// A sample's tunnel distance is (tube - Radius * fade) * scale with tube and scale blended from its cell's
			// nodes, so it is at least the product of the smallest ones.
			const double Need = TunnelBlend + VoxelSize(Lod) / 64.0;
			double Tube = 1.0e300, Scale = 1.0e300;
			// Coarse steps first: next to a tunnel that finds it after a few nodes.
			constexpr int64_t Stride = 4;
			for (int64_t Pass = 0; Pass < Stride * Stride * Stride; ++Pass)
			{
				for (int64_t Z = I0[2] + Pass / (Stride * Stride); Z <= I1[2]; Z += Stride)
				{
					for (int64_t Y = I0[1] + (Pass / Stride) % Stride; Y <= I1[1]; Y += Stride)
					{
						for (int64_t X = I0[0] + Pass % Stride; X <= I1[0]; X += Stride)
						{
							const CavePacked N = PackCave(EvalCaveNode(X, Y, Z, Sp, MinWave));
							Tube = Tube < N.V[0] ? Tube : N.V[0];
							Scale = Scale < N.V[1] ? Scale : N.V[1];
							if (!((Tube - Cv.Radius) * Scale > Need))
							{
								return false;
							}
						}
					}
				}
			}
			return true;
		}

	private:
		PlanetArchetype Arch;
		uint64_t Seed;
		double Radius;
		std::shared_ptr<const TerrainMap> Map; // null without a terrain map
		std::vector<uint8_t> MapLakeIce;       // per lake of the map: frozen over
		/** What was found in the valley cells looked at so far; at most some 25,000 small entries for a whole planet. */
		struct ValleySites
		{
			std::mutex Mutex;
			std::unordered_map<uint64_t, ValleySite> Sites;
		};
		std::shared_ptr<ValleySites> ValleyMemory = std::make_shared<ValleySites>();
		double MinHeight = 0.0, MaxHeight = 0.0;
		double MinRadius = 0.0, MaxRadius = 0.0;
		double MaxSoilDepth = 0.0;
		double DeepSkip = 0.0; // below MinHeight - DeepSkip only bedrock exists
		double MacroLimit = 1.0e9;
		double CaveLimit = 1.0e9;
		static constexpr double TunnelBlend = 0.26; // m: SmoothMax(ground, tunnel, 1.0) reaches 0.25 above the larger of the two
		static constexpr double CaveMouthDepth = 10.0; // m below the soil over which a tunnel's rock is weathered
		int32_t NumSpireLayers = 0;

		/** Per ruin layer, resolved once at construction. */
		struct RuinLayerRt
		{
			std::vector<int32_t> Blueprints; // library indices
			std::vector<int32_t> Biomes;     // archetype biome indices
			bool bAnyBiome = true;
			double Influence = 0.0;
			double MaxHeight = 0.0;
		};
		std::vector<RuinLayerRt> RuinRt;
		std::shared_ptr<Trails::Cache> TrailCells = std::make_shared<Trails::Cache>();
		void PlaceStartMeadow()
		{
			const TerrainMapDef& M = Arch.Terrain.Map;
			bStartMeadow = Map && M.MeadowHalfLength > 0.0 && M.MeadowHalfWidth > 0.0 && (M.StartLatitude != 0.0 || M.StartLongitude != 0.0);
			if (!bStartMeadow)
			{
				return;
			}
			constexpr double Rad = 3.14159265358979323846 / 180.0;
			const double Lat = M.StartLatitude * Rad, Lon = M.StartLongitude * Rad, Axis = M.MeadowAxis * Rad;
			const DVec3 Start{std::cos(Lat) * std::cos(Lon), std::cos(Lat) * std::sin(Lon), -std::sin(Lat)};
			const DVec3 East{-std::sin(Lon), std::cos(Lon), 0.0};
			const DVec3 North{-std::sin(Lat) * std::cos(Lon), -std::sin(Lat) * std::sin(Lon), -std::cos(Lat)}; // north = -Z
			MeadowCentre = (Start * Radius + East * M.MeadowEast + North * M.MeadowNorth).Normalized();
			MeadowAlong = East * std::sin(Axis) + North * std::cos(Axis);
			MeadowAcross = East * std::cos(Axis) - North * std::sin(Axis);
		}

		bool bStartMeadow = false;
		DVec3 MeadowCentre, MeadowAlong, MeadowAcross;
		std::vector<double> BiomeCrowns; // crown area per ground area of each biome's trees (Ecology::CrownPerGround)
		uint32_t Id = NextCacheId();

		static uint32_t NextCacheId()
		{
			static std::atomic<uint32_t> Counter{0};
			uint32_t V = Counter.fetch_add(1, std::memory_order_relaxed) + 1;
			return V == 0 ? Counter.fetch_add(1, std::memory_order_relaxed) + 1 : V;
		}

		// --- Lattices ----------------------------------------------------------------------

		struct LatticeCell
		{
			int32_t Face = 0;
			int64_t I0 = 0, J0 = 0;
			double TU = 0.0, TV = 0.0; // 0..1 across the cell
			double W[4] = {0, 0, 0, 0};
			uint64_t Keys[4] = {0, 0, 0, 0};

			DVec3 NodeDirection(int32_t K, int64_t N) const
			{
				return CubeSphere::ToCube(Face, CubeSphere::NodeCoord(I0 + (K & 1), N), CubeSphere::NodeCoord(J0 + (K >> 1), N)).Normalized();
			}
		};

		/**
		 * Cache-key salt per LOD: one SampleContext may serve two LODs (scatter decides at a fixed
		 * LOD and places at the chunk's), and node indices of different lattices must not collide.
		 * Node keys stay below 6 (N+1)^2 < 2^48 for any N this generator uses.
		 */
		static uint64_t LodSalt(int32_t Lod) { return static_cast<uint64_t>(Lod + 1) << 56; }

		static uint64_t NodeKey(int32_t Face, int64_t I, int64_t J, int64_t N, uint64_t Salt)
		{
			const uint64_t Stride = static_cast<uint64_t>(N + 1);
			return ((static_cast<uint64_t>(Face) * Stride + static_cast<uint64_t>(I)) * Stride + static_cast<uint64_t>(J)) ^ Salt;
		}

		static LatticeCell Locate(const DVec3& Dir, int64_t N, uint64_t Salt)
		{
			const CubeSphere::FaceCoord F = CubeSphere::FromDirection(Dir);
			const double Half = 0.5 * static_cast<double>(N);
			const double GU = (F.U + 1.0) * Half, GV = (F.V + 1.0) * Half;
			int64_t I0 = static_cast<int64_t>(FastFloor(GU)), J0 = static_cast<int64_t>(FastFloor(GV));
			I0 = I0 < 0 ? 0 : (I0 > N - 1 ? N - 1 : I0);
			J0 = J0 < 0 ? 0 : (J0 > N - 1 ? N - 1 : J0);
			const double TU = Saturate(GU - static_cast<double>(I0));
			const double TV = Saturate(GV - static_cast<double>(J0));
			LatticeCell C;
			C.Face = F.Face;
			C.I0 = I0;
			C.J0 = J0;
			C.TU = TU;
			C.TV = TV;
			C.W[0] = (1.0 - TU) * (1.0 - TV);
			C.W[1] = TU * (1.0 - TV);
			C.W[2] = (1.0 - TU) * TV;
			C.W[3] = TU * TV;
			for (int32_t K = 0; K < 4; ++K)
			{
				C.Keys[K] = NodeKey(F.Face, I0 + (K & 1), J0 + (K >> 1), N, Salt);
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
			if (Map)
			{
				EvalMapNode(Q, MinWave, M);
				return M;
			}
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

		/** Ground under Floor sinks no deeper than halfway to the sea: a plain keeps its dips, as wet meadow. */
		static void KeepDry(double Floor, double& H, DVec3& G)
		{
			const double D = Floor - H;
			if (D <= 0.0)
			{
				return;
			}
			// At most Deep under the floor. Towards the map's waterline (Floor 0) that grows without end, so the bed has no step there.
			const double Deep = 0.5 * Floor + (Floor < 1.0 ? 0.4 * (1.0 - Floor) * (1.0 - Floor) / Floor : 0.0);
			const double T = 1.0 / (Deep + D); // starts with the ground's own slope, so no crease shows
			H = Floor - Deep * D * T;
			G = G * (Deep * Deep * T * T);
		}

		/** The macro fields of a world with a terrain map: the map, bent and roughened between its texels. */
		void EvalMapNode(const DVec3& Q, double MinWave, MacroInfo& M) const
		{
			const TerrainMapDef& D = Arch.Terrain.Map;
			const ClimateModel& Cm = Arch.Climate;
			DVec3 At = Q;
			double Bend = 0.0;
			if (D.WarpAmplitude > 0.0)
			{
				NoiseLayer W = D.Warp;
				const double WX = EvalLayer(W, Seed, Q, MinWave).Value;
				W.Salt += 1000;
				const double WY = EvalLayer(W, Seed, Q, MinWave).Value;
				W.Salt += 1000;
				const double WZ = EvalLayer(W, Seed, Q, MinWave).Value;
				At += DVec3{WX, WY, WZ} * D.WarpAmplitude;
				Bend = WX;
			}
			const TerrainMap::Place P = TerrainMap::Locate(At.Normalized());
			const TerrainMap::Sample S = Map->HeightAt(P, 0.5 * MinWave / Radius);
			double H = S.Value * D.HeightScale;
			DVec3 G = S.Gradient * (D.HeightScale / Radius);
			M.Fall = G;
			M.Continentalness = H >= 0.0 ? H / 2000.0 : H / 5000.0;
			M.Rugged = Map->Ruggedness(P) * D.HeightScale;

			// Coasts keep the map's outline: added relief is low where the land meets the sea. (The gradients
			// of the amplitudes are neglected: they change over kilometres.)
			const double Shore = 0.2 + 0.8 * SmoothStep(0.0, 80.0, H < 0.0 ? -H : H);
			double Moist = Map->Moisture(P) + EvalLayer(Cm.MoistureNoise, Seed, Q).Value * D.MoistureNoise;
			// Water gathers on low, level land that isn't dry: the marshes of the middle latitudes (25 to 50 degrees).
			// Elsewhere it would turn savanna into rainforest, which the map doesn't show.
			const double SinLat = (Q.Z < 0.0 ? -Q.Z : Q.Z) / Radius;
			const double Basin = SmoothStep(0.38, 0.46, SinLat) * (1.0 - SmoothStep(0.7, 0.78, SinLat))
				* (1.0 - SmoothStep(0.4 * D.MarshHeight, D.MarshHeight, H)) * (1.0 - SmoothStep(0.4 * D.MarshRelief, D.MarshRelief, M.Rugged));
			if (Moist < D.MarshMoisture)
			{
				Moist += (D.MarshMoisture - Moist) * Basin * SmoothStep(0.16, 0.26, Moist);
			}
			// Water stands only where the land is flat: a marsh has filled its hollows with peat and silt.
			const double Hilly = 1.0 - D.MarshLevelling * Basin * SmoothStep(0.5, 0.68, Moist);
			const double Ridge = (D.RidgeShare * M.Rugged < D.RidgeMax ? D.RidgeShare * M.Rugged : D.RidgeMax) * Shore * Hilly;
			if (Ridge > 0.0)
			{
				const NoiseSample R = EvalLayer(D.Ridges, Seed, Q, MinWave);
				H += (R.Value - 0.4) * Ridge; // about as much below the map's surface as above it
				G += R.Gradient * Ridge;
				M.Fall += Crags::SpurSlope(D.Ridges, Seed, Q) * Ridge;
			}
			if (D.HillHeight > 0.0)
			{
				const NoiseSample Hl = EvalLayer(D.Hills, Seed, Q, MinWave);
				H += Hl.Value * D.HillHeight * Shore * Hilly;
				G += Hl.Gradient * (D.HillHeight * Shore * Hilly);
			}
			// Land of the map stays land: hills and dips together put a fifth of the lowest plains under water, as ponds of the sea.
			const double Land = S.Value * D.HeightScale;
			// The curve through the texels can also dip under the sea where no texel does (Share 0): that is land too.
			const double Coast = SmoothStep(0.0, 0.03, Map->SeaShare(P)); // 0 where no sea is near
			M.DryLand = Land > 0.0 ? 2.4 * Land / (Land + 1.2) : 0.0;
			M.DryLand = M.DryLand > 1.0 - Coast ? M.DryLand : 1.0 - Coast;
			if (M.DryLand > 0.0)
			{
				KeepDry(M.DryLand, H, G);
			}
			// Sand lies beside the open sea, as wide as the slope and the wind make it. By height alone every low plain was a beach.
			// The way to the sea: the map's height over its slope; true near a coast.
			const double Steep = S.Gradient.Length() * (D.HeightScale / Radius);
			const double ToSea = Land <= 0.0 ? 0.0 : Land / (Steep > 1.0e-4 ? Steep : 1.0e-4);
			const double Sand = D.SandWidth * (1.0 + 0.8 * Bend);
			M.Inland = 1.0 - (1.0 - SmoothStep(Sand, Sand + 160.0, ToSea)) * Coast;
			M.Stray = EvalLayer(D.Borders, Seed, Q, MinWave).Value;
			M.BaseHeight = H;
			M.BaseGrad = G;
			M.TempNoise = Cm.TemperatureNoiseC > 0.0 ? EvalLayer(Cm.TemperatureNoise, Seed, Q).Value : 0.0;
			M.MoistNoise = Moist; // see Climate()
			M.CaveRegion = Arch.Caves.bEnabled ? EvalLayer(Arch.Caves.RegionMask, Seed, Q).Value : -1.0;
			M.StrataOffset = Arch.Strata.WarpAmplitude > 0.0 ? EvalLayer(Arch.Strata.Warp, Seed, Q, MinWave).Value * Arch.Strata.WarpAmplitude : 0.0;
		}

		/** Weights of four nodes in a row for a curve through the middle two (Catmull-Rom): its slope never jumps. */
		static void CurveWeights(double T, double (&W)[4])
		{
			W[0] = 0.5 * T * (T * (2.0 - T) - 1.0);
			W[1] = 1.0 + 0.5 * T * T * (3.0 * T - 5.0);
			W[2] = 0.5 * T * (1.0 + T * (4.0 - 3.0 * T));
			W[3] = 0.5 * T * T * (T - 1.0);
		}

		/** The macro fields at a node of the macro lattice, from the memo or worked out into it (into Local when it is full). */
		const MacroInfo& MacroNode(uint64_t Key, int32_t Face, int64_t I, int64_t J, int64_t N, int32_t Lod, SampleContext* Ctx, MacroInfo& Local) const
		{
			bool bFound = false;
			MacroInfo* Hit = Ctx ? Ctx->Macro.FindOrClaim(Key, bFound) : nullptr;
			if (!Hit)
			{
				Hit = &Local;
			}
			if (!bFound)
			{
				*Hit = EvalMacroNode(CubeSphere::ToCube(Face, CubeSphere::NodeCoord(I, N), CubeSphere::NodeCoord(J, N)).Normalized(), Lod);
			}
			return *Hit;
		}

		/**
		 * BaseHeight at the 4 x 4 nodes around a cell. Beyond the edge of a cube face there is no node: the ground runs on
		 * straight there, so both faces give the same height along the edge they share.
		 */
		void MacroHeights(const LatticeCell& Cell, int64_t N, int32_t Lod, const MacroInfo* const (&Node)[4], SampleContext* Ctx, double* H) const
		{
			const bool bU[4] = {Cell.I0 > 0, true, true, Cell.I0 + 2 <= N};
			const bool bV[4] = {Cell.J0 > 0, true, true, Cell.J0 + 2 <= N};
			for (int32_t J = 0; J < 4; ++J)
			{
				for (int32_t I = 0; I < 4; ++I)
				{
					if (!bU[I] || !bV[J])
					{
						continue;
					}
					if ((I == 1 || I == 2) && (J == 1 || J == 2))
					{
						H[4 * J + I] = Node[(I - 1) + 2 * (J - 1)]->BaseHeight;
						continue;
					}
					const int64_t NI = Cell.I0 + I - 1, NJ = Cell.J0 + J - 1;
					MacroInfo Local;
					H[4 * J + I] = MacroNode(NodeKey(Cell.Face, NI, NJ, N, LodSalt(Lod)), Cell.Face, NI, NJ, N, Lod, Ctx, Local).BaseHeight;
				}
			}
			for (int32_t J = 0; J < 4; ++J)
			{
				if (bV[J])
				{
					if (!bU[0]) H[4 * J] = 2.0 * H[4 * J + 1] - H[4 * J + 2];
					if (!bU[3]) H[4 * J + 3] = 2.0 * H[4 * J + 2] - H[4 * J + 1];
				}
			}
			for (int32_t I = 0; I < 4; ++I)
			{
				if (!bV[0]) H[I] = 2.0 * H[4 + I] - H[8 + I];
				if (!bV[3]) H[12 + I] = 2.0 * H[8 + I] - H[4 + I];
			}
		}

		MacroInfo MacroAt(const DVec3& Dir, int32_t Lod, SampleContext* Ctx) const
		{
			// Coarse LODs: once the macro lattice would be finer than two ground nodes, bilinear
			// interpolation costs four macro evaluations per ground node and buys nothing (the
			// ground lattice is already coarser than the macro features it would resolve).
			// Evaluate the fields exactly at the ground node instead. With the presets this starts
			// at 16 m voxels (LOD 5): above every LOD the golden hashes pin (0 and 3).
			if (DirectMacro(Lod))
			{
				return EvalMacroNode(Dir, Lod);
			}
			const int64_t N = CubeSphere::Resolution(Radius, MacroSpacing(Lod));
			const LatticeCell Cell = Locate(Dir, N, LodSalt(Lod));
			MacroInfo Local[4];
			const MacroInfo* Node[4];
			double LocalHeights[16];
			double* Heights = Ctx ? Ctx->LastMacroHeights : LocalHeights;
			if (Ctx && Ctx->LastMacroKey == Cell.Keys[0])
			{
				for (int32_t K = 0; K < 4; ++K)
				{
					Node[K] = Ctx->LastMacro[K];
				}
			}
			else
			{
				bool bKept = Ctx != nullptr;
				for (int32_t K = 0; K < 4; ++K)
				{
					Node[K] = &MacroNode(Cell.Keys[K], Cell.Face, Cell.I0 + (K & 1), Cell.J0 + (K >> 1), N, Lod, Ctx, Local[K]);
					bKept = bKept && Node[K] != &Local[K];
				}
				MacroHeights(Cell, N, Lod, Node, Ctx, Heights);
				if (Ctx)
				{
					// A full memo hands out no slot to remember: the next sample asks again.
					Ctx->LastMacroKey = bKept ? Cell.Keys[0] : ~0ull;
					for (int32_t K = 0; K < 4; ++K)
					{
						Ctx->LastMacro[K] = Node[K];
					}
				}
			}
			MacroInfo Out;
			Out.CaveRegion = 0.0;
			// The height runs through the nodes as a curve. Straight from node to node it had a crease along every line of the
			// lattice, and a low sun drew them all: a grid of 8 m squares over bare slopes (Kanpeki, tundra and glacier, 2026-12-31).
			double CU[4], CV[4];
			CurveWeights(Cell.TU, CU);
			CurveWeights(Cell.TV, CV);
			for (int32_t J = 0; J < 4; ++J)
			{
				const double* Row = Heights + 4 * J;
				Out.BaseHeight += CV[J] * (CU[0] * Row[0] + CU[1] * Row[1] + CU[2] * Row[2] + CU[3] * Row[3]);
			}
			for (int32_t K = 0; K < 4; ++K)
			{
				const MacroInfo* Hit = Node[K];
				const double W = Cell.W[K];
				Out.Continentalness += Hit->Continentalness * W;
				Out.BaseGrad += Hit->BaseGrad * W;
				Out.Fall += Hit->Fall * W;
				Out.TempNoise += Hit->TempNoise * W;
				Out.MoistNoise += Hit->MoistNoise * W;
				Out.CaveRegion += Hit->CaveRegion * W;
				Out.StrataOffset += Hit->StrataOffset * W;
				Out.Rugged += Hit->Rugged * W;
				Out.DryLand += Hit->DryLand * W;
				Out.Inland += Hit->Inland * W;
				Out.Stray += Hit->Stray * W;
			}
			return Out;
		}

		/** The two tunnel fields at cave-lattice node (X, Y, Z). Pure function of the node index. */
		CaveNode EvalCaveNode(int64_t X, int64_t Y, int64_t Z, double Sp, double MinWave) const
		{
			NoiseLayer LB = Arch.Caves.Tunnels;
			LB.Salt += 7;
			const DVec3 NodeP{static_cast<double>(X) * Sp, static_cast<double>(Y) * Sp, static_cast<double>(Z) * Sp};
			const NoiseSample A = EvalLayer(Arch.Caves.Tunnels, Seed, NodeP, MinWave);
			const NoiseSample B = EvalLayer(LB, Seed, NodeP, MinWave);
			CaveNode N;
			N.A = A.Value;
			N.B = B.Value;
			N.GA = A.Gradient;
			N.GB = B.Gradient;
			return N;
		}

		static CavePacked PackCave(const CaveNode& N)
		{
			const double Tube = std::sqrt(N.A * N.A + N.B * N.B);
			const DVec3 GTube = Tube > 1e-12 ? (N.GA * N.A + N.GB * N.B) / Tube : N.GA;
			const double GLen = GTube.Length();
			return CavePacked{{Tube, 1.0 / (GLen > 1e-6 ? GLen : 1e-6)}};
		}

		/**
		 * Trilinear blend of eight packed nodes: W[k] = (wx * wy) * wz, accumulated corner 0..7 from
		 * +0.0 with separate multiply and add. The SIMD and scalar branches give the same bits.
		 */
		static CavePacked TrilinearPacked(const CavePacked* const (&Nodes)[8], double TX, double TY, double TZ)
		{
			alignas(16) double Acc[2];
#if AV_PG_SIMD_SSE2
			const __m128d VX = _mm_set_pd(TX, 1.0 - TX);
			const __m128d XY0 = _mm_mul_pd(VX, _mm_set1_pd(1.0 - TY));
			const __m128d XY1 = _mm_mul_pd(VX, _mm_set1_pd(TY));
			const __m128d Z0 = _mm_set1_pd(1.0 - TZ), Z1 = _mm_set1_pd(TZ);
			const __m128d WP[4] = {_mm_mul_pd(XY0, Z0), _mm_mul_pd(XY1, Z0), _mm_mul_pd(XY0, Z1), _mm_mul_pd(XY1, Z1)};
			__m128d A = _mm_setzero_pd();
			for (int32_t P = 0; P < 4; ++P)
			{
				A = _mm_add_pd(A, _mm_mul_pd(_mm_load_pd(Nodes[2 * P]->V), _mm_unpacklo_pd(WP[P], WP[P])));
				A = _mm_add_pd(A, _mm_mul_pd(_mm_load_pd(Nodes[2 * P + 1]->V), _mm_unpackhi_pd(WP[P], WP[P])));
			}
			_mm_store_pd(Acc, A);
#elif AV_PG_SIMD_NEON
			const double WX[2] = {1.0 - TX, TX}, WY[2] = {1.0 - TY, TY}, WZ[2] = {1.0 - TZ, TZ};
			float64x2_t A = vdupq_n_f64(0.0);
			for (int32_t K = 0; K < 8; ++K)
			{
				const double W = WX[K & 1] * WY[(K >> 1) & 1] * WZ[K >> 2];
				// vmulq + vaddq (never vfmaq / vmlaq): two roundings, like the scalar code.
				A = vaddq_f64(A, vmulq_f64(vld1q_f64(Nodes[K]->V), vdupq_n_f64(W)));
			}
			vst1q_f64(Acc, A);
#else
			const double WX[2] = {1.0 - TX, TX}, WY[2] = {1.0 - TY, TY}, WZ[2] = {1.0 - TZ, TZ};
			Acc[0] = 0.0;
			Acc[1] = 0.0;
			for (int32_t K = 0; K < 8; ++K)
			{
				const double W = WX[K & 1] * WY[(K >> 1) & 1] * WZ[K >> 2];
				Acc[0] += Nodes[K]->V[0] * W;
				Acc[1] += Nodes[K]->V[1] * W;
			}
#endif
			return CavePacked{{Acc[0], Acc[1]}};
		}

		/** Point the dense cave block at the bounding box of a column call (no-op when caves cannot appear). */
		void BeginCaveBlock(const DVec3* Dirs, int32_t NumDirs, const double* Radii, int32_t NumRadii, int32_t Lod, SampleContext& Ctx) const
		{
			const CaveDef& Cv = Arch.Caves;
			if (!Cv.bEnabled || Lod > Cv.MaxLod || Arch.Kind != WorldKind::Rocky || NumDirs <= 0 || NumRadii <= 0)
			{
				return;
			}
			// Only radii inside the cave band can reach CaveAt.
			const double RLo = Radius + MinHeight - Cv.MaxDepth - 1.0;
			const double RHi = Radius + MaxHeight;
			double R0 = 1e300, R1 = -1e300;
			for (int32_t R = 0; R < NumRadii; ++R)
			{
				const double Rv = Radii[R];
				if (Rv < RLo || Rv > RHi) continue;
				R0 = Rv < R0 ? Rv : R0;
				R1 = Rv > R1 ? Rv : R1;
			}
			if (R0 > R1)
			{
				return;
			}
			// P = Dir * r is monotonic in r per component (correctly rounded products), so the box
			// of the end radii holds every sample. Cells outside it fall back to the hash path anyway.
			double Lo[3] = {1e300, 1e300, 1e300}, Hi[3] = {-1e300, -1e300, -1e300};
			for (int32_t D = 0; D < NumDirs; ++D)
			{
				for (const double Rv : {R0, R1})
				{
					const DVec3 P = Dirs[D] * Rv;
					const double C[3] = {P.X, P.Y, P.Z};
					for (int32_t A = 0; A < 3; ++A)
					{
						Lo[A] = C[A] < Lo[A] ? C[A] : Lo[A];
						Hi[A] = C[A] > Hi[A] ? C[A] : Hi[A];
					}
				}
			}
			const double Sp = CaveSpacing(Lod);
			int64_t I0[3], I1[3];
			for (int32_t A = 0; A < 3; ++A)
			{
				const double L = std::floor(Lo[A] / Sp), H = std::floor(Hi[A] / Sp);
				if (!(L > -9.0e15 && H < 9.0e15))
				{
					return;
				}
				I0[A] = static_cast<int64_t>(L);
				I1[A] = static_cast<int64_t>(H) + 1;
			}
			if (Ctx.CaveBlock.Begin(Lod, I0[0], I0[1], I0[2], I1[0], I1[1], I1[2]))
			{
				int Exp = 0;
				Ctx.CaveBlock.ExactInvSpacing = std::frexp(Sp, &Exp) == 0.5 ? 1.0 / Sp : 0.0;
			}
		}

		/** Tunnel fields, trilinear over a global frame-local lattice (CaveSpacing). */
		CavePacked CaveAt(const DVec3& P, int32_t Lod, SampleContext* Ctx) const
		{
			const double Sp = CaveSpacing(Lod);
			const double MinWave = 2.0 * VoxelSize(Lod);
			// Spacing is usually a power of two (4 voxels), and then x / Sp == x * (1 / Sp) exactly.
			const double InvSp = (Ctx && Ctx->CaveBlock.bActive && Ctx->CaveBlock.Lod == Lod) ? Ctx->CaveBlock.ExactInvSpacing : 0.0;
			const double GX = InvSp > 0.0 ? P.X * InvSp : P.X / Sp;
			const double GY = InvSp > 0.0 ? P.Y * InvSp : P.Y / Sp;
			const double GZ = InvSp > 0.0 ? P.Z * InvSp : P.Z / Sp;
			const double FX = FastFloor(GX), FY = FastFloor(GY), FZ = FastFloor(GZ);
			const double TX = GX - FX, TY = GY - FY, TZ = GZ - FZ;
			const int64_t IX = static_cast<int64_t>(FX), IY = static_cast<int64_t>(FY), IZ = static_cast<int64_t>(FZ);

			// Dense block (SampleColumns): direct indexing, packed SIMD trilinear.
			if (Ctx && Ctx->CaveBlock.bActive && Ctx->CaveBlock.Lod == Lod)
			{
				CaveGrid& Gd = Ctx->CaveBlock;
				const int64_t Base = Gd.CellIndex(IX, IY, IZ);
				if (Base >= 0)
				{
					if (Base != Gd.LastBase)
					{
						if (Gd.CellStamps[static_cast<size_t>(Base)] != Gd.Epoch)
						{
							for (int32_t K = 0; K < 8; ++K)
							{
								const size_t Idx = static_cast<size_t>(Base + Gd.CornerOffset[K]);
								if (Gd.Stamps[Idx] != Gd.Epoch)
								{
									Gd.Nodes[Idx] = PackCave(EvalCaveNode(IX + (K & 1), IY + ((K >> 1) & 1), IZ + (K >> 2), Sp, MinWave));
									Gd.Stamps[Idx] = Gd.Epoch;
								}
							}
							Gd.CellStamps[static_cast<size_t>(Base)] = Gd.Epoch;
						}
						for (int32_t K = 0; K < 8; ++K)
						{
							Gd.LastCorners[K] = &Gd.Nodes[static_cast<size_t>(Base + Gd.CornerOffset[K])];
						}
						Gd.LastBase = Base;
					}
					return TrilinearPacked(Gd.LastCorners, TX, TY, TZ);
				}
			}

			constexpr int64_t Range = int64_t(1) << 20;
			const bool bKeyable = IX > -Range && IX < Range - 1 && IY > -Range && IY < Range - 1 && IZ > -Range && IZ < Range - 1;
			const CavePacked* Nodes[8];
			CavePacked Local[8];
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
					CavePacked* Slot = nullptr;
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
						*Slot = PackCave(EvalCaveNode(X, Y, Z, Sp, MinWave));
					}
					Nodes[K] = Slot;
				}
				if (bCacheable)
				{
					Ctx->LastCaveKey = CellKey;
					for (int32_t K = 0; K < 8; ++K) Ctx->LastCave[K] = Nodes[K];
				}
			}

			return TrilinearPacked(Nodes, TX, TY, TZ);
		}

		// --- Lakes (private) ------------------------------------------------------------------

		/** LOD at which lake levels are evaluated, so every LOD agrees on the water surface. */
		static constexpr int32_t LakeLevelLod = 4;

		/** The lake cell's jittered centre on the reference sphere, if the cell holds a candidate. */
		bool LakeCandidate(int64_t CX, int64_t CY, int64_t CZ, DVec3& OutCentre, uint64_t& OutHash) const
		{
			const LakeDef& L = Arch.Lakes;
			const double Cell = L.CellSize;
			const double Infl = L.InfluenceRadius();
			const uint64_t H = CornerHash(SubSeed(Seed, 0x1A4E5ull), CX, CY, CZ);
			if (HashToUnit(H) >= L.Probability)
			{
				return false;
			}
			const double Span = Cell - 2.0 * Infl;
			const DVec3 Min{static_cast<double>(CX) * Cell, static_cast<double>(CY) * Cell, static_cast<double>(CZ) * Cell};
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
			OutCentre = Cs;
			OutHash = H;
			return true;
		}

		/** Site checks (dry land, gentle, wet climate) and the water level. */
		LakeSite EvaluateLakeSite(uint64_t H, uint64_t Name, const DVec3& Centre) const
		{
			const LakeDef& L = Arch.Lakes;
			LakeSite S;
			S.Id = Name; // not H, which another cell may share
			S.Centre = Centre;
			S.Radius = Lerp(L.RadiusMin, L.RadiusMax, HashToUnit(Mix64(H ^ 0x44)));
			const DVec3 Dir = Centre / Radius;
			const MacroInfo M0 = EvalMacroNode(Dir, LakeLevelLod);
			const double Hc = M0.BaseHeight;
			if (MapLakeNear(Dir))
			{
				return S;
			}
			if (Hc < L.MinAltitude || Hc > L.MaxAltitude)
			{
				return S;
			}
			const DVec3 Gt = M0.BaseGrad - Dir * Dot(M0.BaseGrad, Dir);
			if (Gt.LengthSquared() > L.MaxSlope * L.MaxSlope)
			{
				return S;
			}
			SurfaceInfo Cl;
			Climate(Dir, M0, Hc, M0.Continentalness, Cl);
			if (Cl.Moisture < L.MinMoisture)
			{
				return S;
			}
			// Six shoreline points (hexagon, exact constants: no libm on the generation path).
			const DVec3 Axis = (Dir.Z < 0.9 && Dir.Z > -0.9) ? DVec3{0, 0, 1} : DVec3{1, 0, 0};
			const DVec3 T1 = Cross(Axis, Dir).Normalized();
			const DVec3 T2 = Cross(Dir, T1);
			constexpr double C6[6] = {1.0, 0.5, -0.5, -1.0, -0.5, 0.5};
			constexpr double S6[6] = {0.0, 0.8660254037844386, 0.8660254037844386, 0.0, -0.8660254037844386, -0.8660254037844386};
			double Lowest = Hc;
			for (int32_t K = 0; K < 6; ++K)
			{
				const DVec3 P = (Centre + (T1 * C6[K] + T2 * S6[K]) * S.Radius).Normalized();
				const double Hk = EvalMacroNode(P, LakeLevelLod).BaseHeight;
				if (MapLakeNear(P))
				{
					return S;
				}
				if (Hk < 0.5 * L.MinAltitude)
				{
					return S; // the shore would breach toward the sea
				}
				Lowest = Hk < Lowest ? Hk : Lowest;
			}
			// Valleys bring their own lake and reshape the land around it.
			bool bValley = false;
			VisitValleys(Centre, Arch.Valleys.Reach + L.InfluenceRadius(), [&](const ValleySite&) { bValley = true; return false; });
			if (bValley)
			{
				return S;
			}
			S.Bank = L.BankWidth;
			S.Level = Lowest - 0.5;
			const double D = S.Radius * L.DepthRatio;
			S.Depth = D < L.MaxDepth ? D : L.MaxDepth;
			S.bFrozen = Cl.TemperatureC < L.FreezeBelowC;
			S.bValid = true;
			return S;
		}

		/**
		 * Bed, shore and bank (t = distance / radius):
		 *   B(t) = Level - Depth (1 - t^2)              t < 1   (paraboloid bed, shore exactly at t = 1)
		 *   B(t) = Level + BankHeight s(t)              t >= 1  (s = smoothstep over the bank zone)
		 *   W(t) = 1 for t <= 1, 1 - s(t) beyond        H' = H + W (B - H)
		 * Continuous everywhere, equal to H outside the bank zone, gradient by the product rule.
		 */
		/** Coarse LODs: a lake narrower than two voxels is drawn flat with the Water material (SurfaceInfo::LakeCover). */
		static bool LakeBelowVoxel(const LakeSite& Lake, int32_t Lod) { return Lake.Radius < 2.0 * VoxelSize(Lod); }

		void ApplyLake(const LakeSite& Lake, const DVec3& Q, int32_t Lod, double& H, DVec3& G, SurfaceInfo& S) const
		{
			const LakeDef& L = Arch.Lakes;
			const DVec3 Off = Q - Lake.Centre;
			const double Dist = Off.Length();
			DVec3 GradF{};
			const double F = Lake.bBays ? Valleys::ShoreAt(Lake.Centre, Lake.Side, Lake.Radius, Seed, Off, Dist, GradF) : 1.0;
			const double Tn = Dist / (Lake.Radius * F);
			double B = 0.0, DBdt = 0.0, W = 1.0, DWdt = 0.0;
			const bool bSubVoxel = LakeBelowVoxel(Lake, Lod);
			if (Tn < 1.0 && bSubVoxel)
			{
				// Just under the water level: a lake cap drawn nearby still covers it, and the bed
				// never dips below the sea for the ocean cap to show through.
				B = Lake.Level - 1.0;
				const double V = VoxelSize(Lod);
				const double Cover = Pi * Lake.Radius * Lake.Radius / (V * V);
				S.LakeCover = Cover < 1.0 ? Cover : 1.0;
			}
			else if (Tn < 1.0)
			{
				B = Lake.Level - Lake.Depth * (1.0 - Tn * Tn);
				DBdt = 2.0 * Lake.Depth * Tn;
			}
			else
			{
				double Ds = 0.0;
				const double Sm = SmoothStep(1.0, 1.0 + Lake.Bank, Tn, &Ds);
				B = Lake.Level + L.BankHeight * Sm;
				DBdt = L.BankHeight * Ds;
				W = 1.0 - Sm;
				DWdt = -Ds;
			}
			if (W <= 0.0)
			{
				return;
			}
			const DVec3 GradT = Dist > 1e-9 ? Off * (1.0 / (Dist * Lake.Radius * F)) - GradF * (Tn / F) : DVec3{};
			const double Diff = B - H;
			G = G * (1.0 - W) + GradT * (W * DBdt + Diff * DWdt);
			H = H + W * Diff;
			// A sub-voxel lake gets no bed or shore band: at node spacing they would draw sand
			// rings kilometres wide around every pond.
			S.LakeT = bSubVoxel ? S.LakeT : (Tn < 4.0 ? Tn : 4.0);
			S.LakeId = Lake.Id;
			S.bLakeFrozen = Lake.bFrozen;
			if (Tn < 1.0 && Lake.Level > S.WaterLevel)
			{
				S.WaterLevel = Lake.Level;
			}
		}

		// --- Pools of a marsh ---------------------------------------------------------------

		/**
		 * A marsh on nearly level land: low hummocks and pools between them in one sheet of still water. Where the
		 * land falls, the water goes down in steps of PoolLift with a low dam at each, as in a fen on a gentle slope.
		 * The water's level belongs to the Voronoi cells of one jittered point per cell of a grid on the cube faces,
		 * seen through a warp; neighbours at the same level are one basin and show no border.
		 */
		static constexpr double PoolSize = 150.0;      // m, a cell of the grid at the middle of a cube face
		static constexpr double PoolLift = 0.8;        // m between two levels
		static constexpr double PoolFall = 3.5;        // m the land may drop over that length
		static constexpr double PoolDepth = 0.95;      // m
		static constexpr int32_t PoolMaxLod = 6;       // 32 m voxels
		static constexpr int32_t PoolFlatLod = 4;      // 8 m voxels: pools and hummocks as one even ground with water in its colour
		static constexpr double PoolStep = 0.2;        // cells: half as wide on each side is the change of level between two basins
		static constexpr double PoolRim = 0.34;        // cells: the dam begins here

		int64_t PoolGrid() const { return CubeSphere::Resolution(Radius, PoolSize); }

		double PoolShare(const SurfaceInfo& S) const
		{
			const auto Of = [&](int32_t Biome) { return Biome >= 0 && Arch.Biomes[static_cast<size_t>(Biome)].Pools > 0.0 ? 1.0 : 0.0; };
			return Of(S.Biome) * (1.0 - S.Blend2 - S.Blend3) + Of(S.Biome2) * S.Blend2 + Of(S.Biome3) * S.Blend3;
		}

		PoolCell PoolAt(int32_t Face, int64_t I, int64_t J, int64_t N, SampleContext* Ctx) const
		{
			const uint64_t H = CornerHash(SubSeed(Seed, 0x900135ull), I, J, Face);
			bool bFound = false;
			PoolCell* Slot = Ctx ? Ctx->Pools.FindOrClaim(CellKey(H, I, J, Face), bFound) : nullptr;
			if (bFound)
			{
				return *Slot;
			}
			PoolCell C;
			C.U = static_cast<double>(I) + 0.25 + 0.5 * HashToUnit(Mix64(H ^ 0x11));
			C.V = static_cast<double>(J) + 0.25 + 0.5 * HashToUnit(Mix64(H ^ 0x22));
			const double Half = 0.5 * static_cast<double>(N);
			const DVec3 Dir = CubeSphere::ToCube(Face, C.U / Half - 1.0, C.V / Half - 1.0).Normalized();
			// None along the edges of the cube faces, where the grid of the next face would have to join.
			if (I >= 2 && J >= 2 && I + 2 < N && J + 2 < N && !MapLakeNear(Dir))
			{
				SurfaceInfo Cl;
				const MacroInfo M0 = EvalMacroNode(Dir, LakeLevelLod);
				Climate(Dir, M0, M0.BaseHeight, M0.Continentalness, Cl);
				PickBiome(M0.BaseHeight, Cl, M0.Stray, M0.Inland);
				const DVec3 Slope = M0.BaseGrad - Dir * Dot(M0.BaseGrad, Dir);
				LakeSite Lake;
				ValleySite Valley;
				C.Level = FastFloor(M0.BaseHeight / PoolLift) * PoolLift + 0.2;
				C.bValid = Cl.Biome >= 0 && PoolShare(Cl) > 0.4 && HashToUnit(H) < Arch.Biomes[static_cast<size_t>(Cl.Biome)].Pools &&
					Slope.Length() * PoolSize < PoolFall && C.Level > 0.5 && !FindLakeSite(Dir * Radius, nullptr, Lake) && !FindValley(Dir * Radius, nullptr, Valley);
			}
			if (Slot)
			{
				*Slot = C;
			}
			return C;
		}

		/** Where a point lies among the basins. */
		struct PoolPlace
		{
			double Level = 0.0;   // m, between the levels of the basins that meet here
			double Share = 0.0;   // of basins that hold water
			double Gap = 9.0;     // cells further to the nearest point with another level than to the nearest of all: 0 on the border
			bool bOwn = false;    // the nearest point is a basin's
			double Own = 0.0;     // m, its level
			DVec3 LevelGradient, ShareGradient, GapGradient;
		};

		void PlaceAmongPools(const DVec3& Dir, const DVec3& Q, SampleContext* Ctx, PoolPlace& Out) const
		{
			const int64_t N = PoolGrid();
			const double Half = 0.5 * static_cast<double>(N);
			const CubeSphere::FaceCoord F = CubeSphere::FromDirection(Dir);
			const NoiseLayer Bend{NoiseKind::Fbm, 85.0, 2, 2.0, 0.5, 0.0, 0xBE4Dull}, Bend2{NoiseKind::Fbm, 85.0, 2, 2.0, 0.5, 0.0, 0xBE4Eull};
			const NoiseSample WU = EvalLayer(Bend, Seed, Q), WV = EvalLayer(Bend2, Seed, Q);
			constexpr double Warp = 0.3;
			const double U = (F.U + 1.0) * Half + Warp * WU.Value, V = (F.V + 1.0) * Half + Warp * WV.Value;
			// d(U, V) / dQ: U = Dir.A / Dir.Normal
			const DVec3 Normal = CubeSphere::ToCube(F.Face, 0.0, 0.0), A = CubeSphere::ToCube(F.Face, 1.0, 0.0) - Normal, B = CubeSphere::ToCube(F.Face, 0.0, 1.0) - Normal;
			const double PerM = Half / (Dot(Dir, Normal) * Radius);
			const DVec3 GU = (A - Normal * F.U) * PerM + WU.Gradient * Warp, GV = (B - Normal * F.V) * PerM + WV.Gradient * Warp;
			const int64_t CI = static_cast<int64_t>(FastFloor(U)), CJ = static_cast<int64_t>(FastFloor(V));
			PoolCell Cells[9];
			double D[9];
			DVec3 G[9];
			int32_t Best = 0;
			for (int32_t K = 0; K < 9; ++K)
			{
				Cells[K] = PoolAt(F.Face, CI + K % 3 - 1, CJ + K / 3 - 1, N, Ctx);
				const double DU = U - Cells[K].U, DV = V - Cells[K].V;
				D[K] = std::sqrt(DU * DU + DV * DV);
				G[K] = D[K] > 1.0e-9 ? (GU * DU + GV * DV) * (1.0 / D[K]) : DVec3{};
				Best = D[K] < D[Best] ? K : Best;
			}
			Out.bOwn = Cells[Best].bValid;
			Out.Own = Cells[Best].Level;
			for (int32_t K = 0; K < 9; ++K)
			{
				if ((Cells[K].bValid != Cells[Best].bValid || Cells[K].Level != Cells[Best].Level) && D[K] - D[Best] < Out.Gap)
				{
					Out.Gap = D[K] - D[Best];
					Out.GapGradient = G[K] - G[Best];
				}
			}
			double Sum = 0.0, Wet = 0.0, Level = 0.0;
			DVec3 GSum{}, GWet{}, GLevel{};
			for (int32_t K = 0; K < 9; ++K)
			{
				const double X = 1.0 - (D[K] - D[Best]) / PoolStep;
				if (X <= 0.0)
				{
					continue;
				}
				const DVec3 GW = (G[K] - G[Best]) * (-2.0 * X / PoolStep);
				Sum += X * X;
				GSum += GW;
				if (Cells[K].bValid)
				{
					Wet += X * X;
					GWet += GW;
					Level += X * X * Cells[K].Level;
					GLevel += GW * Cells[K].Level;
				}
			}
			Out.Share = Wet / Sum;
			Out.ShareGradient = (GWet - GSum * Out.Share) * (1.0 / Sum);
			if (Wet > 0.0)
			{
				Out.Level = Level / Wet;
				Out.LevelGradient = (GLevel - GWet * Out.Level) * (1.0 / Wet);
			}
		}

		void ApplyPools(const DVec3& Dir, const DVec3& Q, int32_t Lod, SampleContext* Ctx, double& H, DVec3& G, SurfaceInfo& S) const
		{
			// Nothing beyond the wetland (its share changes over 100 m and more).
			const double Land = SmoothStep(0.25, 0.5, PoolShare(S));
			if (Land <= 0.0 || !Arch.Lakes.bEnabled)
			{
				return;
			}
			PoolPlace P;
			PlaceAmongPools(Dir, Q, Ctx, P);
			const double W = P.Share * Land;
			if (W <= 0.0)
			{
				return;
			}
			constexpr double RimHeight = 0.35;
			double Rise = 0.15, DRise = 0.0, Broad = 0.12;
			DVec3 GN{}, GBroad{};
			if (Lod < PoolFlatLod)
			{
				const NoiseLayer Hummocks{NoiseKind::Fbm, 120.0, 6, 2.0, 0.62, 0.0, 0x4A35ull};
				const NoiseSample N = EvalLayer(Hummocks, Seed, Q, 2.0 * VoxelSize(Lod));
				// Flat beds and flat tops: x / (1 + |x|), with a deeper water side than a dry one.
				const double X = 3.0 * N.Value + 0.05;
				const double Size = X < 0.0 ? PoolDepth : 0.5, K = 1.0 / (1.0 + (X < 0.0 ? -X : X) / Size);
				Rise = X * K;
				DRise = 3.0 * K * K;
				GN = N.Gradient;
				// The dams are as uneven as the hummocks.
				Broad = 0.12 + 0.5 * N.Value;
				GBroad = Broad > 0.0 ? GN * 0.5 : DVec3{};
				Broad = Broad > 0.0 ? Broad : 0.0;
			}
			double DRim = 0.0;
			const double Inside = SmoothStep(PoolStep, PoolRim, P.Gap - Broad, &DRim);
			const double Bed = P.Level + RimHeight + (Rise - RimHeight) * Inside;
			const DVec3 GBed = P.LevelGradient + GN * (DRise * Inside) + (P.GapGradient - GBroad) * (DRim * (Rise - RimHeight));
			const double Diff = Bed - H;
			G = G * (1.0 - W) + GBed * W + P.ShareGradient * (Land * Diff);
			H += W * Diff;
			S.Marsh = W;
			if (Lod >= PoolFlatLod)
			{
				S.LakeCover = 0.4 * W * Inside;
				return;
			}
			// Reeds stand from 0.35 m of water to 0.3 m above it (LakeDef::ShoreVegetation*).
			const double Over = H - P.Level;
			const double At = Over < 0.0 ? 1.0 + Over / 8.75 : 1.0 + Over / 1.2;
			S.LakeT = At + (4.0 - At) * (1.0 - W);
			S.LakeT = S.LakeT < 4.0 ? S.LakeT : 4.0;
			if (P.bOwn && P.Gap > PoolStep && W > 0.5 && P.Own > S.WaterLevel)
			{
				S.WaterLevel = P.Own;
				S.LakeId = PoolWaterId;
			}
		}

		// --- Lakes of a terrain map (private) -----------------------------------------------

		/** Fine relief on the most rugged ground of a map, as a multiple of DetailHeight on top of it. */
		static constexpr double CragsMax = 1.6;

		bool MapLakeNear(const DVec3& Dir) const { return Map && Map->LakeInBlock(TerrainMap::Locate(Dir)); }

		/** Ice or open water, decided once per lake from the climate at its surface. */
		void FreezeMapLakes()
		{
			if (!Map)
			{
				return;
			}
			MapLakeIce.assign(static_cast<size_t>(Map->NumLakes()), 0);
			std::vector<uint8_t> Known(MapLakeIce.size(), 0);
			for (const TerrainMap::LakeRun& R : Map->LakeRuns())
			{
				if (!Known[R.Lake])
				{
					Known[R.Lake] = 1;
					const DVec3 Dir = Map->DirectionAt(R.First + 0.5 * R.Count, R.Row + 0.5);
					const MacroInfo M = EvalMacroNode(Dir, LakeLevelLod);
					SurfaceInfo S;
					Climate(Dir, M, Map->LakeLevel(R.Lake) * Arch.Terrain.Map.HeightScale, 0.0, S);
					MapLakeIce[R.Lake] = S.TemperatureC < Arch.Lakes.FreezeBelowC ? 1 : 0;
				}
			}
		}

		/**
		 * Water, bed and rim of the map's lakes, after all relief. The rim is a lowest height that follows the
		 * smoothed mask m of the lake's texels: RimHeight above the water between RimEnd and ShoreLine, about
		 * 160 m, falling away quickly to both sides and without bound where the mask ends. So no added noise can
		 * open a gap in a shore, a lake never reaches past the crest, and the edge of its drawn sheet lies buried.
		 */
		void ApplyMapLake(const DVec3& Dir, int32_t Lod, double& H, DVec3& G, SurfaceInfo& S) const
		{
			TerrainMap::LakeNear Near[4];
			const int32_t Num = Map->LakesAt(TerrainMap::Locate(Dir), Near);
			constexpr double RimHeight = 2.0, Line = TerrainMap::ShoreLine, RimEnd = TerrainMap::RimEnd;
			int32_t Own = -1;
			for (int32_t K = 0; K < Num; ++K)
			{
				const double M = Near[K].Weight;
				if (M < 0.02 * RimEnd)
				{
					continue;
				}
				const double Level = Map->LakeLevel(Near[K].Lake) * Arch.Terrain.Map.HeightScale;
				const double X = M > Line ? (M - Line) / Line : (M < RimEnd ? RimEnd / M - 1.0 : 0.0);
				const double Rim = Level + RimHeight - X * X * (12.0 + 30.0 * X * X);
				if (H < Rim)
				{
					const double DXdM = M > Line ? 1.0 / Line : (M < RimEnd ? -RimEnd / (M * M) : 0.0);
					H = Rim;
					G = Near[K].Gradient * (-X * (24.0 + 120.0 * X * X) * DXdM / Radius);
				}
				if (M > Line && (Own < 0 || M > Near[Own].Weight))
				{
					Own = K;
				}
			}
			if (Own < 0 && Num == 0)
			{
				return;
			}
			// How far above the water, for shore plants, wet soil and sand: 1 at the waterline, 2 ten metres higher.
			const int32_t Of = Own >= 0 ? Own : 0;
			const double Level = Map->LakeLevel(Near[Of].Lake) * Arch.Terrain.Map.HeightScale;
			const double M = Near[Of].Weight;
			double T = H >= Level ? 1.0 + (H - Level) * 0.1 : (Own >= 0 ? 1.0 - (Level - H) / 60.0 : 1.0 + (Level - H) * 0.1);
			T += M < 0.15 ? (0.15 - M) * 25.0 : 0.0;
			T = T < 0.05 ? 0.05 : T;
			if (T < S.LakeT)
			{
				S.LakeT = T;
				S.LakeId = MapLakeId(Near[Of].Lake);
				S.bLakeFrozen = MapLakeIce[static_cast<size_t>(Near[Of].Lake)] != 0;
			}
			if (Own >= 0 && H < Level)
			{
				S.WaterLevel = Level;
				if (Lod >= Arch.Terrain.Map.FlatLakesFromLod)
				{
					H = Level - 1.0;
					G = DVec3{};
					S.LakeCover = 1.0;
				}
			}
		}

	public:
		static uint64_t MapLakeId(int32_t Lake) { return 0xA57E000000000000ull | static_cast<uint64_t>(Lake); }

		/**
		 * A piece of the water of one of the map's lakes: a grid over a rectangle of texels. Sheets of a lake
		 * share their edges and never overlap.
		 */
		struct LakeSheet
		{
			uint64_t Id = 0;
			uint64_t LakeId = 0;
			DVec3 Centre;               // unit direction of a point on the lake's own water, near the middle
			double Level = 0.0;         // m above the mean radius
			double HalfWidth = 0.0;     // m, north-south
			bool bFrozen = false;
			int32_t Steps = 0;          // (Steps + 1)^2 points, row by row from the north-west
			std::vector<DVec3> Points;  // unit directions
			std::vector<uint8_t> Wet;   // per point: water, or ground of the rim that hides the sheet
		};

		const TerrainMap* GetMap() const { return Map.get(); }

		/**
		 * The map's lakes within SearchRadius of P. Sheets are BlockSize texels a side with a point every
		 * quarter texel, and a quarter of that size with a point every eighth within FineRadius.
		 */
		void MapLakesNear(const DVec3& P, double SearchRadius, double FineRadius, std::vector<LakeSheet>& Out) const
		{
			if (!Map || Map->NumLakes() == 0)
			{
				return;
			}
			const DVec3 Dir = P.Normalized();
			const double Texel = Map->TexelAngle() * Radius; // m, north-south
			constexpr int32_t Side = TerrainMap::BlockSize;
			const double Row0 = (TerrainMap::Locate(Dir).Down * 0.31830988618379067154 + 0.5) * Map->Height();
			const int32_t Rows = Map->BlocksY(), Columns = Map->BlocksX();
			const double RowReach = SearchRadius / Texel;
			const int32_t J0 = Row0 > RowReach ? static_cast<int32_t>((Row0 - RowReach) / Side) : 0;
			int32_t J1 = static_cast<int32_t>((Row0 + RowReach) / Side);
			J1 = J1 < Rows ? J1 : Rows - 1;
			const std::vector<TerrainMap::LakeBlock>& Blocks = Map->LakeBlocks();
			auto Within = [&](double X, double Y, double Wide, double High, double Reach)
			{
				const DVec3 Mid = Map->DirectionAt(X + 0.5 * Wide, Y + 0.5 * High);
				const double Half = (Map->DirectionAt(X, Y) - Mid).Length(), Half2 = (Map->DirectionAt(X, Y + High) - Mid).Length();
				return ((Mid - Dir).Length() - (Half > Half2 ? Half : Half2)) * Radius < Reach;
			};
			std::vector<uint32_t> Seen; // sheet column and lake
			for (int32_t J = J0; J <= J1; ++J)
			{
				// Towards the poles texels get narrow: wider sheets there, in powers of two.
				const double Cos = Map->CosLatitude((J + 0.5) * Side);
				int32_t Wide = Side;
				while (Wide * 2 <= Map->Width() / 8 && Cos * Wide < 0.6 * Side) Wide *= 2;
				const uint32_t First = static_cast<uint32_t>(J) * static_cast<uint32_t>(Columns);
				size_t Lo = 0, Hi = Blocks.size();
				while (Lo < Hi)
				{
					const size_t Mid = (Lo + Hi) / 2;
					if (Blocks[Mid].Block < First) Lo = Mid + 1;
					else Hi = Mid;
				}
				Seen.clear();
				for (; Lo < Blocks.size() && Blocks[Lo].Block < First + static_cast<uint32_t>(Columns); ++Lo)
				{
					const int32_t Col = static_cast<int32_t>(Blocks[Lo].Block - First) * Side / Wide;
					const int32_t Lake = Blocks[Lo].Lake;
					const uint32_t Key = (static_cast<uint32_t>(Col) << 16) | static_cast<uint32_t>(Lake);
					bool bKnown = false;
					for (const uint32_t K : Seen) bKnown |= K == Key;
					if (bKnown || !Within(Col * Wide, J * Side, Wide, Side, SearchRadius))
					{
						continue;
					}
					Seen.push_back(Key);
					const uint64_t SheetId = MapLakeId(Lake) ^ (static_cast<uint64_t>(J * Columns + Col) << 16);
					if (!Within(Col * Wide, J * Side, Wide, Side, FineRadius))
					{
						AddLakeSheet(Lake, SheetId, Col * Wide, J * Side, Wide, Side, 4 * Side, Out);
						continue;
					}
					for (int32_t K = 0; K < 16; ++K)
					{
						AddLakeSheet(Lake, SheetId ^ (static_cast<uint64_t>(K + 1) << 40), Col * Wide + (K & 3) * (Wide / 4), J * Side + (K >> 2) * (Side / 4), Wide / 4, Side / 4, 2 * Side, Out);
					}
				}
			}
		}

		static constexpr uint64_t PoolWaterId = 0x9001000000000000ull;

		/** The water of the marsh basins (see PoolAt) within SearchRadius of P: a sheet per 2 x 2 cells of their grid and level. Some 80 ms for 900 m of marsh: call from a worker. */
		void PoolsNear(const DVec3& P, double SearchRadius, std::vector<LakeSheet>& Out) const
		{
			bool bAny = false;
			for (const BiomeDef& B : Arch.Biomes)
			{
				bAny |= B.Pools > 0.0;
			}
			if (!bAny || !Arch.Lakes.bEnabled || Arch.Kind != WorldKind::Rocky || P.LengthSquared() < 1.0)
			{
				return;
			}
			const DVec3 Up = P.Normalized();
			const int64_t N = PoolGrid();
			const std::unique_ptr<SampleContext> Ctx = std::make_unique<SampleContext>(); // neighbours are asked for again and again
			const double Half = 0.5 * static_cast<double>(N);
			for (int32_t Face = 0; Face < 6; ++Face)
			{
				const double Depth = Dot(Up, CubeSphere::ToCube(Face, 0.0, 0.0));
				if (Depth < 0.5)
				{
					continue;
				}
				const DVec3 On = Up / Depth, Normal = CubeSphere::ToCube(Face, 0.0, 0.0);
				const double U = (Dot(On, CubeSphere::ToCube(Face, 1.0, 0.0) - Normal) + 1.0) * Half, V = (Dot(On, CubeSphere::ToCube(Face, 0.0, 1.0) - Normal) + 1.0) * Half;
				const double Reach = SearchRadius / (Depth * Depth * Radius) * Half + 1.0; // cells get narrower towards the corners
				const int64_t I0 = static_cast<int64_t>(U - Reach), I1 = static_cast<int64_t>(U + Reach), J0 = static_cast<int64_t>(V - Reach), J1 = static_cast<int64_t>(V + Reach);
				for (int64_t J = J0 > 1 ? J0 & ~int64_t{1} : 0; J <= J1 && J + 1 < N; J += 2)
				{
					for (int64_t I = I0 > 1 ? I0 & ~int64_t{1} : 0; I <= I1 && I + 1 < N; I += 2)
					{
						const DVec3 Mid = CubeSphere::ToCube(Face, CubeSphere::NodeCoord(I + 1, N), CubeSphere::NodeCoord(J + 1, N)).Normalized();
						if ((Mid - Up).Length() * Radius <= SearchRadius )
						{
							AddPoolSheets(Face, I, J, N, *Ctx, Out);
						}
					}
				}
			}
		}

	private:
		void AddPoolSheets(int32_t Face, int64_t I, int64_t J, int64_t N, SampleContext& Ctx, std::vector<LakeSheet>& Out) const
		{
			constexpr int32_t Steps = 64;
			const double Half = 0.5 * static_cast<double>(N);
			Ctx.Reset(Id);
			// The warp reaches less than one cell far.
			double Levels[36];
			int32_t NumLevels = 0;
			for (int32_t K = 0; K < 36; ++K)
			{
				const int64_t CI = I + K % 6 - 2, CJ = J + K / 6 - 2;
				const PoolCell C = PoolAt(Face, CI, CJ, N, &Ctx);
				bool bKnown = !C.bValid;
				for (int32_t L = 0; L < NumLevels; ++L) bKnown |= Levels[L] == C.Level;
				if (!bKnown) Levels[NumLevels++] = C.Level;
			}
			if (NumLevels == 0)
			{
				return;
			}
			constexpr size_t Num = static_cast<size_t>(Steps + 1) * (Steps + 1);
			std::vector<DVec3> Points(Num);
			std::vector<double> At(Num, NoWater);
			for (int32_t Y = 0; Y <= Steps; ++Y)
			{
				for (int32_t X = 0; X <= Steps; ++X)
				{
					// Seen from outside, the grid of an opposite face runs the other way round. Exact in binary: neighbours share their edge.
					const double U = static_cast<double>(I) + 2.0 * static_cast<double>(Face & 1 ? Steps - X : X) / Steps, V = static_cast<double>(J) + 2.0 * static_cast<double>(Y) / Steps;
					const size_t K = static_cast<size_t>(Y * (Steps + 1) + X);
					Points[K] = CubeSphere::ToCube(Face, U / Half - 1.0, V / Half - 1.0).Normalized();
					PoolPlace P;
					PlaceAmongPools(Points[K], Points[K] * Radius, &Ctx, P);
					if (P.bOwn && P.Gap > 0.9 * PoolStep)
					{
						At[K] = P.Own;
					}
				}
			}
			for (int32_t L = 0; L < NumLevels; ++L)
			{
				LakeSheet S;
				bool bAny = false;
				for (const double A : At)
				{
					S.Wet.push_back(A == Levels[L] ? 1 : 0);
					bAny |= A == Levels[L];
				}
				if (!bAny)
				{
					continue;
				}
				S.Level = Levels[L];
				S.LakeId = PoolWaterId;
				S.Id = PoolWaterId ^ (static_cast<uint64_t>(Face) << 44) ^ (static_cast<uint64_t>(I) << 22) ^ static_cast<uint64_t>(J) ^
					(static_cast<uint64_t>(FastFloor(S.Level / PoolLift)) << 52);
				S.Steps = Steps;
				S.Points = Points;
				S.Centre = Points[Num / 2];
				S.HalfWidth = PoolSize;
				Out.push_back(std::move(S));
			}
		}

		void AddLakeSheet(int32_t Lake, uint64_t SheetId, int32_t X, int32_t Y, int32_t Wide, int32_t High, int32_t Steps, std::vector<LakeSheet>& Out) const
		{
			LakeSheet S;
			S.Steps = Steps;
			const size_t Num = static_cast<size_t>(Steps + 1) * static_cast<size_t>(Steps + 1);
			S.Points.reserve(Num);
			S.Wet.reserve(Num);
			double Best = 1.0e9;
			for (int32_t J = 0; J <= Steps; ++J)
			{
				for (int32_t I = 0; I <= Steps; ++I)
				{
					// Exact in binary (Steps is a power of two), so neighbours get the same points on their edge.
					const DVec3 D = Map->DirectionAt(X + static_cast<double>(I * Wide) / Steps, Y + static_cast<double>(J * High) / Steps);
					const double M = Map->LakeWeight(TerrainMap::Locate(D), Lake);
					S.Points.push_back(D);
					S.Wet.push_back(M >= TerrainMap::RimEnd ? 1 : 0);
					const double Off = (I * 2 - Steps) * (I * 2 - Steps) + (J * 2 - Steps) * (J * 2 - Steps);
					// Surely water: near the middle of a sheet if possible.
					const double Score = Off / (2.0 * Steps * Steps) + (M > 0.5 ? 0.0 : 4.0 * (0.5 - M));
					if (Score < Best)
					{
						Best = Score;
						S.Centre = D;
					}
				}
			}
			bool bAny = false;
			for (const uint8_t W : S.Wet) bAny |= W != 0;
			if (!bAny)
			{
				return;
			}
			S.Id = SheetId;
			S.LakeId = MapLakeId(Lake);
			S.Level = Map->LakeLevel(Lake) * Arch.Terrain.Map.HeightScale;
			S.HalfWidth = 0.5 * High * Map->TexelAngle() * Radius;
			S.bFrozen = MapLakeIce[static_cast<size_t>(Lake)] != 0;
			Out.push_back(std::move(S));
		}

		// --- Alpine valleys (private) -------------------------------------------------------

		static LakeSite LakeOf(const ValleySite& V)
		{
			LakeSite L;
			L.bValid = true;
			L.Id = V.Id;
			L.Centre = V.Centre;
			L.Radius = V.LakeRadius;
			L.Level = V.Level;
			L.Depth = V.LakeDepth;
			L.bFrozen = V.bFrozen;
			L.Bank = Valleys::LakeBank;
			L.bBays = true;
			L.Side = V.Side;
			return L;
		}

		/** Coarsest LOD that shows valleys (128 m voxels): beyond it their mountains are the map's. */
		static constexpr int32_t ValleyMaxLod = 8;

		bool CellMeetsSurface(int64_t CX, int64_t CY, int64_t CZ, double Cell) const
		{
			const DVec3 Mid{(static_cast<double>(CX) + 0.5) * Cell, (static_cast<double>(CY) + 0.5) * Cell, (static_cast<double>(CZ) + 0.5) * Cell};
			const double Away = Mid.Length() - Radius;
			return (Away < 0.0 ? -Away : Away) <= 0.8661 * Cell;
		}

		/** The valley of a lattice cell, from the memory all threads share: finding one costs about a millisecond. */
		ValleySite ValleyInCell(int64_t CX, int64_t CY, int64_t CZ, uint64_t Name) const
		{
			{
				const std::lock_guard<std::mutex> Lock(ValleyMemory->Mutex);
				const auto Known = ValleyMemory->Sites.find(Name);
				if (Known != ValleyMemory->Sites.end())
				{
					return Known->second;
				}
			}
			const ValleySite Site = SearchValley(CX, CY, CZ, Name);
			const std::lock_guard<std::mutex> Lock(ValleyMemory->Mutex);
			ValleyMemory->Sites.emplace(Name, Site);
			return Site;
		}

		/**
		 * Looks for the best place for a valley in a cell: a hollow with high ground at its head and on both sides, open
		 * at the foot. The land decides where valleys are, so they lie in its mountains and nowhere else.
		 */
		ValleySite SearchValley(int64_t CX, int64_t CY, int64_t CZ, uint64_t Name) const
		{
			const ValleyDef& V = Arch.Valleys;
			ValleySite Best;
			Best.Id = Name;
			const uint64_t H0 = CornerHash(SubSeed(Seed, 0xA1B17Eull), CX, CY, CZ);
			if (HashToUnit(H0) >= V.Probability || !CellMeetsSurface(CX, CY, CZ, V.CellSize))
			{
				return Best;
			}
			const DVec3 Min{static_cast<double>(CX) * V.CellSize, static_cast<double>(CY) * V.CellSize, static_cast<double>(CZ) * V.CellSize};
			const double Far = V.CellSize - V.Reach, Around = 0.44 * V.Reach;
			double BestScore = V.WallsMin;
			constexpr double Diagonal = 0.7071067811865476;
			constexpr double C8[8] = {1.0, Diagonal, 0.0, -Diagonal, -1.0, -Diagonal, 0.0, Diagonal};
			for (int32_t Try = 0; Try < V.Tries; ++Try)
			{
				const uint64_t H = Mix64(H0 + static_cast<uint64_t>(Try) * 0x9E3779B97F4A7C15ull);
				const double Span = Far - V.Reach;
				const DVec3 C{
					Min.X + V.Reach + Span * HashToUnit(Mix64(H ^ 0x11)),
					Min.Y + V.Reach + Span * HashToUnit(Mix64(H ^ 0x22)),
					Min.Z + V.Reach + Span * HashToUnit(Mix64(H ^ 0x33))};
				const DVec3 Dir = C.Normalized(), Centre = Dir * Radius, In = Centre - Min;
				if (In.X < V.Reach || In.X > Far || In.Y < V.Reach || In.Y > Far || In.Z < V.Reach || In.Z > Far)
				{
					continue;
				}
				if (Map && Map->Ruggedness(TerrainMap::Locate(Dir)) * Arch.Terrain.Map.HeightScale < V.MinRugged)
				{
					continue;
				}
				const MacroInfo M = EvalMacroNode(Dir, LakeLevelLod);
				if (M.BaseHeight < V.MinAltitude || M.BaseHeight > V.MaxAltitude)
				{
					continue;
				}
				const DVec3 T1 = Cross(Dir.Z < 0.9 && Dir.Z > -0.9 ? DVec3{0, 0, 1} : DVec3{1, 0, 0}, Dir).Normalized(), T2 = Cross(Dir, T1);
				double Hill[8];
				for (int32_t K = 0; K < 8; ++K)
				{
					Hill[K] = EvalMacroNode((Centre + (T1 * C8[K] + T2 * C8[(K + 6) % 8]) * Around).Normalized(), LakeLevelLod).BaseHeight - M.BaseHeight;
				}
				int32_t Head = -1;
				double Score = BestScore, Walls = 0.0;
				for (int32_t K = 0; K < 8; ++K)
				{
					double Lowest = Hill[K];
					for (const int32_t Turn : {1, 2, 6, 7})
					{
						// The slopes beside the mouth may be lower than the head.
						const double Side = Hill[(K + Turn) % 8] * (Turn == 2 || Turn == 6 ? 1.15 : 1.0);
						Lowest = Side < Lowest ? Side : Lowest;
					}
					const double Mouth = Hill[(K + 4) % 8] > 40.0 ? Hill[(K + 4) % 8] - 40.0 : 0.0;
					if (Lowest - 0.7 * Mouth > Score)
					{
						Score = Lowest - 0.7 * Mouth;
						Walls = Lowest;
						Head = K;
					}
				}
				ValleySite S;
				S.Id = Name;
				S.Centre = Centre;
				if (Head >= 0)
				{
					S.Axis = T1 * C8[Head] + T2 * C8[(Head + 6) % 8];
					S.Side = Cross(Dir, S.Axis);
					S.Walls = Walls;
					if (SettleValley(H, M, S))
					{
						BestScore = Score;
						Best = S;
					}
				}
			}
			return Best;
		}

		/** Climate, sea, lakes and landmarks around a place for a valley, and the valley's measures. */
		bool SettleValley(uint64_t H, const MacroInfo& M, ValleySite& S) const
		{
			const ValleyDef& V = Arch.Valleys;
			const DVec3 Dir = S.Centre / Radius;
			SurfaceInfo Cl;
			Climate(Dir, M, M.BaseHeight, M.Continentalness, Cl);
			if (Cl.Moisture < V.MinMoisture || Cl.TemperatureC < V.MinTempC || Cl.TemperatureC > V.MaxTempC)
			{
				return false;
			}
			double Lowest = M.BaseHeight, Sum = 0.0;
			constexpr double C6[6] = {1.0, 0.5, -0.5, -1.0, -0.5, 0.5};
			constexpr double S6[6] = {0.0, 0.8660254037844386, 0.8660254037844386, 0.0, -0.8660254037844386, -0.8660254037844386};
			for (int32_t K = 0; K < 6; ++K)
			{
				const DVec3 To = S.Axis * C6[K] + S.Side * S6[K], P = S.Centre + To * (0.5 * V.Reach);
				if (MapLakeNear(P.Normalized()) || EvalMacroNode(P.Normalized(), LakeLevelLod).BaseHeight < 20.0)
				{
					return false;
				}
				const double Near = EvalMacroNode((S.Centre + To * V.LakeRadiusMax).Normalized(), LakeLevelLod).BaseHeight;
				Lowest = Near < Lowest ? Near : Lowest;
				Sum += Near / 6.0;
				for (size_t I = 0; I < Arch.Landmarks.size(); ++I)
				{
					LandmarkHit Hit;
					if (Arch.Landmarks[I].Kind != LandmarkKind::Spire && (FindLandmark(I, P, Hit) || (K == 0 && FindLandmark(I, S.Centre, Hit))))
					{
						return false;
					}
				}
			}
			// The ice left a low dam at the mouth.
			S.Level = 0.75 * Lowest + 0.25 * Sum;
			S.LakeRadius = Lerp(V.LakeRadiusMin, V.LakeRadiusMax, HashToUnit(Mix64(H ^ 0x44)));
			S.LakeDepth = V.LakeDepth;
			S.bFrozen = Cl.TemperatureC < Arch.Lakes.FreezeBelowC;
			// The falls come down as far as the land does.
			const double Above = EvalMacroNode((S.Centre + S.Axis * (S.LakeRadius + 650.0)).Normalized(), LakeLevelLod).BaseHeight - S.Level;
			const double Total = 0.85 * Above;
			if (Total < V.FallsMin)
			{
				return false;
			}
			Valleys::PlaceFalls(S, Total < V.FallsMax ? Total : V.FallsMax, H);
			S.bValid = true;
			return true;
		}

		// --- Bounds -------------------------------------------------------------------------

		void ComputeBounds()
		{
			constexpr double NoisePeak = 1.1; // gradient noise stays inside +-1.1 (tested)
			const TerrainShape& T = Arch.Terrain;

			auto Limit = [this](const NoiseLayer& L) { const double W = L.ShortestWavelength() / 8.0; MacroLimit = W < MacroLimit ? W : MacroLimit; };
			if (Map)
			{
				Limit(T.Map.Warp);
				Limit(T.Map.Ridges);
				Limit(T.Map.Borders);
				Limit(T.Map.Hills);
			}
			else
			{
				Limit(T.Continents);
				if (T.MountainHeight > 0.0) Limit(T.Mountains);
				if (T.HillHeight > 0.0) Limit(T.Hills);
				if (T.WarpAmplitude > 0.0) Limit(T.Warp);
			}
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
			if (Map)
			{
				const double Added = T.Map.RidgeMax + NoisePeak * T.Map.HillHeight + 250.0; // and the overshoot between texels
				Hi = Map->MaxHeight() * T.Map.HeightScale + Added;
				Lo = Map->MinHeight() * T.Map.HeightScale - Added;
			}
			double ReliefHi = 0.0;
			for (const BiomeDef& B : Arch.Biomes)
			{
				ReliefHi = ReliefHi > B.ReliefHeight ? ReliefHi : B.ReliefHeight;
				MaxSoilDepth = MaxSoilDepth > B.SoilDepth ? MaxSoilDepth : B.SoilDepth;
			}
			Hi += NoisePeak * ReliefHi;
			Lo -= NoisePeak * ReliefHi;
			const double DetailMax = T.DetailHeight * (Map ? 1.0 + CragsMax : 1.0);
			Hi += NoisePeak * DetailMax;
			Lo -= NoisePeak * DetailMax;
			if (Map)
			{
				const double Most = Crags::Most(T.Map.Gullies);
				Hi += Most;
				Lo -= Most;
			}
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
				case LandmarkKind::Volcano:
					Hi += L.HeightMax;
					break;
				}
			}
			if (Arch.Valleys.bEnabled)
			{
				const ValleyDef& V = Arch.Valleys;
				// Crests stand on land that Hi covers already; it can be the planet's highest.
				Hi += Valleys::MostSharpening;
				(void)V;
				const double Bed = -V.LakeDepth - 10.0;
				Lo = Bed < Lo ? Bed : Lo;
			}
			double RuinTop = 0.0;
			for (const RuinLayerRt& Rt : RuinRt)
			{
				RuinTop = Rt.MaxHeight > RuinTop ? Rt.MaxHeight : RuinTop;
			}
			Hi += RuinTop;
			double RuinDeep = 0.0;
			for (size_t I = 0; I < RuinRt.size(); ++I)
			{
				const RuinLayer& L = Arch.Ruins[I];
				const double Deep = L.MaxSlope * RuinRt[I].Influence + 2.0 + L.BurialMax * RuinRt[I].MaxHeight;
				RuinDeep = Deep > RuinDeep ? Deep : RuinDeep;
			}
			Lo -= RuinDeep;
			if (Arch.Lakes.bEnabled)
			{
				// Beds sit at most MaxDepth below a level that is above 0.5 * MinAltitude - 0.5;
				// banks rise BankHeight above a level that is below the highest base ground.
				const double Bed = 0.5 * Arch.Lakes.MinAltitude - 0.5 - Arch.Lakes.MaxDepth;
				Lo = Bed < Lo ? Bed : Lo;
				Hi += Arch.Lakes.BankHeight;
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
			double F = Lerp(Lat, Lat * Lat, Cm.LatitudeCurve);
			F = F > 0.0 ? F : 0.0;
			double Temp = Lerp(Cm.EquatorTempC, Cm.PoleTempC, F);
			Temp += Mc.TempNoise * Cm.TemperatureNoiseC;
			Temp -= Cm.LapseRatePerKm * 0.001 * (H > 0.0 ? H : 0.0);

			double Moist = Mc.MoistNoise; // a terrain map brings the whole of it
			if (!Map)
			{
				Moist = Cm.MoistureBase;
				Moist += Mc.MoistNoise * Cm.MoistureNoiseAmount;
				Moist -= Cm.ContinentalDrying * Saturate(Cv * Cm.InlandScale);
			}
			S.TemperatureC = Temp;
			S.Moisture = Saturate(Moist);
		}

	public:
		// --- Animal trails (AVPGTrails.h) -----------------------------------------------------

		/** Coarsest LOD whose ground shows trails (2 m voxels), and the one animals see the land at. */
		static constexpr int32_t TrailMaxLod = 2;
		static constexpr int32_t TrailSenseLod = 4;

		/** Biome-blended trail values at a point. */
		struct TrailShape
		{
			double Width = 0.0, Depth = 0.0, Traffic = 0.0, Mark = 0.0, Braid = 0.0;
		};
		TrailShape TrailShapeAt(const SurfaceInfo& S) const
		{
			TrailShape T;
			if (S.Biome < 0)
			{
				return T;
			}
			const BiomeDef& A = Arch.Biomes[static_cast<size_t>(S.Biome)];
			const BiomeDef& B = Arch.Biomes[static_cast<size_t>(S.Biome2 >= 0 ? S.Biome2 : S.Biome)];
			const BiomeDef& C = Arch.Biomes[static_cast<size_t>(S.Biome3 >= 0 ? S.Biome3 : S.Biome)];
			auto Mix = [&](double Va, double Vb, double Vc) { return Lerp(Va, Vb, S.Blend2) + (Vc - Va) * S.Blend3; };
			T.Width = Mix(A.TrailWidth, B.TrailWidth, C.TrailWidth);
			T.Depth = Mix(A.TrailDepth, B.TrailDepth, C.TrailDepth);
			// Light traffic already marks the ground; none (ice, salt, beach) leaves no trace.
			T.Traffic = Mix(A.TrailTraffic, B.TrailTraffic, C.TrailTraffic);
			T.Mark = T.Traffic < 0.3 ? T.Traffic / 0.3 : 1.0;
			T.Braid = Mix(A.TrailBraid, B.TrailBraid, C.TrailBraid);
			return T;
		}

		/** The nearest trail within Trails::Reach of a direction; false when there is none. */
		bool FindTrail(const DVec3& Dir, SampleContext* Ctx, Trails::Hit& Out, bool bMake = true) const
		{
			Out = Trails::Hit{};
			if (!Arch.Trails.bEnabled || Arch.Kind != WorldKind::Rocky)
			{
				return false;
			}
			const int64_t N = CubeSphere::Resolution(Radius, Arch.Trails.CellSize);
			const CubeSphere::FaceCoord F = CubeSphere::FromDirection(Dir);
			const double U = (F.U + 1.0) * 0.5 * static_cast<double>(N), V = (F.V + 1.0) * 0.5 * static_cast<double>(N);
			int64_t I = static_cast<int64_t>(std::floor(U)), J = static_cast<int64_t>(std::floor(V));
			I = I >= N ? N - 1 : I;
			J = J >= N ? N - 1 : J;
			std::shared_ptr<const Trails::Cell> Local[4];
			std::shared_ptr<const Trails::Cell>* Cells = Local;
			bool bHave = false;
			if (Ctx)
			{
				bHave = Ctx->Trail.Owner == Id && Ctx->Trail.Face == F.Face && Ctx->Trail.I == I && Ctx->Trail.J == J;
				Cells = Ctx->Trail.Cells;
			}
			if (!bHave)
			{
				for (int32_t K = 0; K < 4; ++K)
				{
					Cells[K] = GetTrailCell(F.Face, I - (K & 1), J - (K >> 1), bMake);
				}
				if (Ctx)
				{
					Ctx->Trail.Owner = Id;
					Ctx->Trail.Face = F.Face;
					Ctx->Trail.I = I;
					Ctx->Trail.J = J;
				}
			}
			for (int32_t K = 0; K < 4; ++K)
			{
				if (Cells[K])
				{
					constexpr double PerCell = 0.5 * Trails::Cell::Buckets;
					const int32_t BU = static_cast<int32_t>((U - static_cast<double>(I - (K & 1))) * PerCell);
					const int32_t BV = static_cast<int32_t>((V - static_cast<double>(J - (K >> 1))) * PerCell);
					constexpr int32_t Last = Trails::Cell::Buckets - 1;
					Trails::Nearest(*Cells[K], Dir * Radius, BU > Last ? Last : BU, BV > Last ? Last : BV, Out);
				}
			}
			return Out.Distance < Trails::Reach;
		}

		/** The trails owned by a cell; null outside the face. Made on first use, or null then without bMake. */
		std::shared_ptr<const Trails::Cell> GetTrailCell(int32_t Face, int64_t I, int64_t J, bool bMake = true) const
		{
			const int64_t N = CubeSphere::Resolution(Radius, Arch.Trails.CellSize);
			if (I < 0 || J < 0 || I >= N || J >= N)
			{
				return nullptr;
			}
			const uint64_t Key = static_cast<uint64_t>(Face) + 6ull * (static_cast<uint64_t>(I) + static_cast<uint64_t>(N) * static_cast<uint64_t>(J));
			if (!bMake)
			{
				return TrailCells->Find(Key);
			}
			return TrailCells->Get(Key, [&](Trails::Cell& C) { BuildTrailCell(Face, I, J, C); });
		}

		/** Trail cells made since the start. */
		uint64_t NumTrailCellsMade() const { return TrailCells->NumMade(); }

		/** Calls Visit(cell) for every trail cell with a hub that can come within SearchRadius metres of a direction. */
		template <typename F>
		void VisitTrailCells(const DVec3& Dir, double SearchRadius, F&& Visit) const
		{
			if (!Arch.Trails.bEnabled || Arch.Kind != WorldKind::Rocky)
			{
				return;
			}
			const int64_t N = CubeSphere::Resolution(Radius, Arch.Trails.CellSize);
			const CubeSphere::FaceCoord C = CubeSphere::FromDirection(Dir);
			const int64_t I = static_cast<int64_t>((C.U + 1.0) * 0.5 * static_cast<double>(N));
			const int64_t J = static_cast<int64_t>((C.V + 1.0) * 0.5 * static_cast<double>(N));
			// A cell shrinks to about a third at a cube corner.
			const int64_t Span = static_cast<int64_t>(SearchRadius * 3.2 / Arch.Trails.CellSize) + 1;
			for (int64_t Y = J - Span; Y <= J + Span; ++Y)
			{
				for (int64_t X = I - Span; X <= I + Span; ++X)
				{
					// Trails cover the cell and the next one each way, all of it within two diagonals of the anchor.
					if (X < 0 || Y < 0 || X >= N || Y >= N ||
						(TrailNode(C.Face, X, Y, TrailGrid, TrailGrid) - Dir).Length() * Radius > SearchRadius + 3.0 * Arch.Trails.CellSize)
					{
						continue;
					}
					const std::shared_ptr<const Trails::Cell> Cell = GetTrailCell(C.Face, X, Y);
					if (Cell && Cell->bHub)
					{
						Visit(*Cell);
					}
				}
			}
		}

		/** Share of a kind's density that stands beside a trail: nothing tall on the tread. */
		double TrailSurvival(const VegetationEntry& V, const SurfaceInfo& S, const DVec3& Dir, SampleContext* Ctx) const
		{
			Trails::Hit T;
			if (!FindTrail(Dir, Ctx, T))
			{
				return 1.0;
			}
			const TrailShape Shape = TrailShapeAt(S);
			const double Half = 0.5 * Shape.Width;
			const double Clear = V.Kind == VegetationKind::Tree ? 1.6 : (IsSmallVegetation(V.Kind) && !V.bTallGrass ? 0.0 : 0.5);
			return 1.0 - (Clear > 0.0 ? 1.0 : T.Wear) * Shape.Mark * (1.0 - SmoothStep(Half * 0.7 + Clear, Half * 2.0 + Clear, T.Distance));
		}

	private:
		void ApplyTrail(const DVec3& Dir, int32_t Lod, SampleContext* Ctx, TrailUse Use, SurfaceInfo& S) const
		{
			Trails::Hit T;
			if (!FindTrail(Dir, Ctx, T, Use == TrailUse::Make))
			{
				return;
			}
			const TrailShape Shape = TrailShapeAt(S);
			const double Half = 0.5 * Shape.Width;
			// Narrower than the voxels, the tread is spread over one and weakened in proportion.
			const double Seen = Half > 0.6 * VoxelSize(Lod) ? Half : 0.6 * VoxelSize(Lod);
			const double Share = T.Wear * Shape.Mark * Half / Seen;
			double Slope = 0.0;
			const double Bowl = 1.0 - SmoothStep(0.0, 1.5 * Seen, T.Distance, &Slope);
			S.Height -= Share * Shape.Depth * Bowl;
			S.Gradient = S.Gradient + T.Away * (Share * Shape.Depth * Slope);
			S.Gradient = S.Gradient - Dir * Dot(S.Gradient, Dir);
			// Worn bare here, half grown over a few steps on, wider and narrower: an even band looks painted.
			const NoiseLayer Patches{NoiseKind::Fbm, 7.0, 2, 2.0, 0.5, 0.0, 305};
			const double Patch = Saturate(0.75 + 1.1 * EvalLayer(Patches, Seed, Dir * Radius, VoxelSize(Lod)).Value);
			const double Wide = Seen * (0.7 + 0.5 * Patch);
			S.Trail = Share * (0.35 + 0.65 * Patch) * (1.0 - SmoothStep(0.4 * Wide, 1.8 * Wide, T.Distance));
		}

		Trails::Ground SenseGround(const DVec3& Dir, SampleContext* Ctx) const
		{
			const SurfaceInfo S = QuerySurface(Dir, TrailSenseLod, Ctx);
			const TrailShape Shape = TrailShapeAt(S);
			Trails::Ground G;
			G.Height = S.Height;
			G.Slope = S.Slope;
			G.Soil = S.Soil;
			G.Light = S.Light;
			G.Open = S.Open;
			G.Turf = S.Turf;
			G.LakeT = S.LakeT;
			G.Braid = Shape.Braid;
			G.Traffic = Shape.Traffic;
			G.bWater = S.bUnderwater || S.LakeT < 1.0;
			return G;
		}

		/** Grid points per cell side: 12 m apart at 480 m cells. */
		static constexpr int32_t TrailGrid = 40;

		/** Where animals gather in a cell, as a grid point in its middle part; false when nowhere. */
		bool FindHub(int32_t Face, int64_t I, int64_t J, SampleContext* Ctx, int32_t& OutX, int32_t& OutY, double& OutWear) const
		{
			const int64_t N = CubeSphere::Resolution(Radius, Arch.Trails.CellSize);
			if (I < 0 || J < 0 || I >= N || J >= N)
			{
				return false;
			}
			const uint64_t H = CornerHash(SubSeed(Seed, 0x7124A11ull), static_cast<int64_t>(Face) * (N + 1) + I, J, 0);
			double Best = -1.0e300;
			for (uint64_t K = 0; K < 14; ++K)
			{
				const int32_t X = 6 + static_cast<int32_t>(HashToUnit(Mix64(H ^ (2 * K + 1))) * 28.0);
				const int32_t Y = 6 + static_cast<int32_t>(HashToUnit(Mix64(H ^ (2 * K + 2))) * 28.0);
				const Trails::Ground G = SenseGround(TrailNode(Face, I, J, X, Y), Ctx);
				if (Trails::GroundCost(G) < 0.0 || G.Height < 1.5 || G.Slope > 0.6)
				{
					continue;
				}
				const double Score = 1.5 * G.Open + G.Turf - 4.0 * G.Slope + (G.LakeT < 1.6 ? 4.0 : 0.0) + G.Soil;
				if (Score > Best && G.Traffic > 0.0)
				{
					Best = Score;
					OutX = X;
					OutY = Y;
					OutWear = G.Traffic;
				}
			}
			// Busy biomes use every hub, poor ones some.
			return Best > -1.0e200 && HashToUnit(Mix64(H ^ 0x77)) < 0.35 + 0.65 * OutWear;
		}

		DVec3 TrailNode(int32_t Face, int64_t I, int64_t J, int32_t X, int32_t Y) const
		{
			const int64_t N = CubeSphere::Resolution(Radius, Arch.Trails.CellSize) * TrailGrid;
			return CubeSphere::ToCube(Face, CubeSphere::NodeCoord(I * TrailGrid + X, N), CubeSphere::NodeCoord(J * TrailGrid + Y, N)).Normalized();
		}

		void BuildTrailCell(int32_t Face, int64_t I, int64_t J, Trails::Cell& Out) const
		{
			// A context of its own: the calling thread's is in the middle of a query.
			const std::unique_ptr<SampleContext> Own(new SampleContext());
			SampleContext* Ctx = Own.get();
			Ctx->Reset(Id);
			int32_t HX = 0, HY = 0;
			double HubWear = 0.0;
			if (!FindHub(Face, I, J, Ctx, HX, HY, HubWear))
			{
				return;
			}
			Out.bHub = true;
			Out.Hub = TrailNode(Face, I, J, HX, HY);
			Out.Anchor = TrailNode(Face, I, J, TrailGrid, TrailGrid) * Radius;

			Trails::Field F;
			F.N = 2 * TrailGrid + 1;
			const size_t Total = static_cast<size_t>(F.N) * static_cast<size_t>(F.N);
			F.G.resize(Total);
			F.P.resize(Total);
			F.Cost.resize(Total);
			F.Wear.assign(Total, 0.0);
			const NoiseLayer Thickets{NoiseKind::Fbm, 110.0, 2, 2.0, 0.5, 0.0, 303};
			const int64_t Cells = CubeSphere::Resolution(Radius, Arch.Trails.CellSize);
			for (int32_t Y = 0; Y < F.N; ++Y)
			{
				for (int32_t X = 0; X < F.N; ++X)
				{
					const size_t K = static_cast<size_t>(F.At(X, Y));
					if (I * TrailGrid + X > Cells * TrailGrid || J * TrailGrid + Y > Cells * TrailGrid)
					{
						F.Cost[K] = -1.0; // past the edge of the cube face
						continue;
					}
					const DVec3 D = TrailNode(Face, I, J, X, Y);
					F.G[K] = SenseGround(D, Ctx);
					F.P[K] = D * Radius - Out.Anchor;
					F.Cost[K] = Trails::GroundCost(F.G[K]);
					if (F.Cost[K] > 0.0)
					{
						// Thickets, fallen wood, stony patches: what makes a straight line across even ground rare.
						const double Rough = EvalLayer(Thickets, Seed, D * Radius, 0.0).Value + 0.35;
						F.Cost[K] += Rough > 0.0 ? 3.0 * Rough : 0.0;
					}
				}
			}

			// Destinations: the next hubs, then feeding and bedding places of this cell.
			struct Route { int32_t To; double Wear; std::vector<int32_t> Path; };
			std::vector<Route> Routes;
			for (int32_t K = 0; K < 2; ++K)
			{
				int32_t X = 0, Y = 0;
				double W = 0.0;
				if (FindHub(Face, I + (K == 0 ? 1 : 0), J + (K == 1 ? 1 : 0), Ctx, X, Y, W))
				{
					const double Mean = 0.5 * (W + HubWear);
					Routes.push_back({F.At(X + (K == 0 ? TrailGrid : 0), Y + (K == 1 ? TrailGrid : 0)), 0.55 + 0.45 * Mean, {}});
				}
			}
			const uint64_t H = CornerHash(SubSeed(Seed, 0xF00Dull), static_cast<int64_t>(Face) * (Cells + 1) + I, J, 0);
			const int32_t Start = F.At(HX, HY);
			for (uint64_t Kind = 0; Kind < 3; ++Kind) // two pastures, one bed
			{
				double Best = 0.35;
				int32_t To = -1;
				for (uint64_t K = 0; K < 10; ++K)
				{
					const int32_t X = 4 + static_cast<int32_t>(HashToUnit(Mix64(H ^ (64 * Kind + 2 * K + 1))) * 32.0);
					const int32_t Y = 4 + static_cast<int32_t>(HashToUnit(Mix64(H ^ (64 * Kind + 2 * K + 2))) * 32.0);
					const int32_t P = F.At(X, Y);
					const Trails::Ground& G = F.G[static_cast<size_t>(P)];
					const double Far = Trails::Dist(F.P[static_cast<size_t>(P)], F.P[static_cast<size_t>(Start)]);
					const double Score = Kind < 2 ? G.Turf * G.Open - G.Slope : (1.0 - G.Light) - G.Slope;
					if (F.Cost[static_cast<size_t>(P)] > 0.0 && Far > 60.0 && Score > Best)
					{
						Best = Score;
						To = P;
					}
				}
				if (To >= 0)
				{
					(Kind < 2 ? Out.Feeding : Out.Bedding).push_back((F.P[static_cast<size_t>(To)] + Out.Anchor).Normalized());
					Routes.push_back({To, 0.35 + 0.3 * HubWear, {}});
				}
			}

			// Two rounds: the second walks on what the first has worn, and side-by-side routes become one.
			for (int32_t Round = 0; Round < 2; ++Round)
			{
				std::vector<double> Before;
				Before.swap(F.Wear);
				F.Wear.assign(Total, 0.0);
				for (size_t K = 0; K < Total && Round > 0; ++K)
				{
					F.Wear[K] = 0.5 * Before[K];
				}
				for (Route& R : Routes)
				{
					R.Path = F.Walk(Start, R.To);
					F.Tread(R.Path, 0.6 * R.Wear);
				}
			}

			const DVec3 Up = Out.Anchor.Normalized();
			auto BraidAt = [&](const DVec3& P)
			{
				// The nearest grid point will do: a braid's width need not be exact.
				const CubeSphere::FaceCoord C = CubeSphere::FromDirection((P + Out.Anchor).Normalized());
				const double Side = static_cast<double>(Cells) * TrailGrid * 0.5;
				int64_t X = static_cast<int64_t>((C.U + 1.0) * Side + 0.5) - I * TrailGrid, Y = static_cast<int64_t>((C.V + 1.0) * Side + 0.5) - J * TrailGrid;
				X = X < 0 ? 0 : (X >= F.N ? F.N - 1 : X);
				Y = Y < 0 ? 0 : (Y >= F.N ? F.N - 1 : Y);
				return F.G[static_cast<size_t>(F.At(static_cast<int32_t>(X), static_cast<int32_t>(Y)))].Braid;
			};
			for (size_t K = 0; K < Routes.size(); ++K)
			{
				if (Routes[K].Path.size() < 3)
				{
					continue;
				}
				std::vector<Trails::Point> Line = Trails::Smooth(F, Routes[K].Path, Routes[K].Wear, 3.0);
				Trails::Meander(Line, Up, Out.Anchor, Seed, 0x3E4Dull, 22.0, [](const DVec3&) { return 0.9; });
				// Even, open ground gives them no reason to turn, but no animal walks a ruled line.
				Trails::Meander(Line, Up, Out.Anchor, Seed, 0x3E4Full, 45.0, [](const DVec3&) { return 2.5; });
				Trails::Meander(Line, Up, Out.Anchor, Seed, 0x3E4Eull, 95.0, [](const DVec3&) { return 5.0; });
				double Braid = 0.0;
				for (const Trails::Point& P : Line)
				{
					Braid += BraidAt(P.P) / static_cast<double>(Line.size());
				}
				if (Braid > 0.4)
				{
					std::vector<Trails::Point> Strand = Line;
					for (Trails::Point& P : Strand)
					{
						P.Wear *= 0.7f;
					}
					Trails::Meander(Strand, Up, Out.Anchor, Seed, 0xB4A1Dull, 45.0, BraidAt);
					Out.Lines.push_back(std::move(Strand));
				}
				if (Routes[K].Wear < 0.7)
				{
					// A pasture trail fades out where the animals scatter. Paths run from the far end to the hub.
					for (size_t P = 0; P < Line.size() && P < 12; ++P)
					{
						Line[P].Wear *= static_cast<float>(P) / 12.0f;
					}
				}
				Out.Lines.push_back(std::move(Line));
			}
			IndexTrailCell(Face, I, J, Out);
		}

		/** Sorts a cell's segments into buckets, each segment into all it comes within Reach of. */
		void IndexTrailCell(int32_t, int64_t I, int64_t J, Trails::Cell& C) const
		{
			static constexpr int32_t B = Trails::Cell::Buckets;
			const double Half = 0.5 * static_cast<double>(CubeSphere::Resolution(Radius, Arch.Trails.CellSize));
			std::vector<std::vector<Trails::Cell::Segment>> Sorted(static_cast<size_t>(B * B));
			auto Bucket = [&](const DVec3& P, double& OutU, double& OutV)
			{
				const CubeSphere::FaceCoord F = CubeSphere::FromDirection((P + C.Anchor).Normalized());
				OutU = ((F.U + 1.0) * Half - static_cast<double>(I)) * 0.5 * B;
				OutV = ((F.V + 1.0) * Half - static_cast<double>(J)) * 0.5 * B;
			};
			// Reach in buckets. A cell shrinks to about a third of its size at a cube corner.
			const double Pad = Trails::Reach * 3.2 / (2.0 * Arch.Trails.CellSize) * B;
			for (uint32_t L = 0; L < C.Lines.size(); ++L)
			{
				for (uint32_t K = 0; K + 1 < C.Lines[L].size(); ++K)
				{
					double U0, V0, U1, V1;
					Bucket(C.Lines[L][K].P, U0, V0);
					Bucket(C.Lines[L][K + 1].P, U1, V1);
					auto Clamp = [](double X) { return X < 0.0 ? 0 : (X >= B ? B - 1 : static_cast<int32_t>(X)); };
					const int32_t X0 = Clamp((U0 < U1 ? U0 : U1) - Pad), X1 = Clamp((U0 > U1 ? U0 : U1) + Pad);
					const int32_t Y0 = Clamp((V0 < V1 ? V0 : V1) - Pad), Y1 = Clamp((V0 > V1 ? V0 : V1) + Pad);
					for (int32_t Y = Y0; Y <= Y1; ++Y)
					{
						for (int32_t X = X0; X <= X1; ++X)
						{
							Sorted[static_cast<size_t>(X + B * Y)].push_back({L, K});
						}
					}
				}
			}
			C.Starts.push_back(0);
			for (const std::vector<Trails::Cell::Segment>& S : Sorted)
			{
				C.Segments.insert(C.Segments.end(), S.begin(), S.end());
				C.Starts.push_back(static_cast<uint32_t>(C.Segments.size()));
			}
		}

		/** Soil, glades, light and turf at a finished ground point (AVPGEcology.h). */
		void ApplyEcology(const DVec3& Dir, const DVec3& Q, double MinWave, SurfaceInfo& S) const
		{
			const EcologyDef& E = Arch.Ecology;
			double Soil = S.Moisture + E.SoilVariation * EvalLayer(E.Soil, Seed, Q, MinWave).Value;
			const LakeDef& Lk = Arch.Lakes;
			if (Lk.bEnabled && S.LakeT < 1.0 + Lk.BankWidth)
			{
				Soil += E.ShoreWetness * (1.0 - SmoothStep(1.0, 1.0 + Lk.BankWidth, S.LakeT));
			}
			// Downhill toward the equator = in the sun. Dir.Z is sin(latitude).
			const double Steep = S.Slope < 1.0 ? S.Slope : 1.0;
			const double Facing = S.Slope > 1e-9 ? (S.Gradient.Z * Dir.Z) / S.Slope : 0.0; // -1..1
			Soil -= Steep * (E.SlopeDrying + E.SunDrying * (Facing > -1.0 ? (Facing < 1.0 ? Facing : 1.0) : -1.0));
			S.Soil = Saturate(Soil);

			const double Rise = S.Slope > S.Crag ? S.Slope : S.Crag; // a ledge a few metres wide is no meadow
			if (Rise > 0.3)
			{
				// Where a hillside is smooth, the slope alone drew a smooth oval of bare rock in the forest (Kanpeki, 2026-12-29).
				// From 200 m down, all octaves nearly equal: hills on coarse ground keep it, and no long wave draws ovals of its own.
				// It only ever holds more soil than the slope alone would: made steeper by half, meadows of 30 degrees came out as
				// pale bare patches.
				const NoiseLayer Outcrops{NoiseKind::Fbm, 200.0, 5, 2.0, 0.9, 0.0, 0xF007ull};
				const double F = 0.82 + 2.6 * EvalLayer(Outcrops, Seed, Q, MinWave).Value;
				S.Footing = F < 0.5 ? 0.5 : (F > 1.0 ? 1.0 : F);
			}
			if (const double Field = StartMeadow(Dir); Field > S.Meadow)
			{
				S.Meadow = Field;
			}
			S.Open = Ecology::Openness(E, Seed, Q, MinWave);
			S.Open += (1.0 - S.Open) * S.Meadow;
			double Crowns = 0.0;
			const int32_t Ids[3] = {S.Biome, S.Biome2 >= 0 ? S.Biome2 : S.Biome, S.Biome3 >= 0 ? S.Biome3 : S.Biome};
			const double Weights[3] = {1.0 - S.Blend2 - S.Blend3, S.Blend2, S.Blend3};
			for (int32_t K = 0; K < 3; ++K)
			{
				Crowns += Weights[K] * BiomeCrowns[static_cast<size_t>(Ids[K])];
			}
			S.Light = 1.0 - Ecology::Canopy(Crowns * Ecology::TreeSurvival(E, S.Open));
			S.Turf = 0.0;
			for (int32_t K = 0; K < 3 && !S.bUnderwater; ++K)
			{
				const BiomeDef& B = Arch.Biomes[static_cast<size_t>(Ids[K])];
				if (Weights[K] > 0.0 && B.CoverMaterial != Mat::None)
				{
					S.Turf += Weights[K] * Ecology::Turf(E, B, S.Open, S.Light, S.Soil, Rise * S.Footing, S.Height, S.TemperatureC);
				}
			}
			if (S.Height > E.SnowAltitude && S.TemperatureC < E.SnowFromC)
			{
				// Patchy at its lower edge, off the steepest rock, not on water.
				const double Cold = (E.SnowFromC - S.TemperatureC) / (E.SnowFromC - E.SnowFullC) + 0.35 * (S.Soil - 0.5);
				S.Snow = SmoothStep(0.0, 1.0, Cold) * (1.0 - SmoothStep(0.9, 1.6, S.Slope)) * SmoothStep(E.SnowAltitude, E.SnowAltitude + 200.0, S.Height);
			}
			S.Turf *= (1.0 - S.Trail) * (1.0 - S.Stream) * (1.0 - S.Spray) * (1.0 - S.Snow);
		}

		/** Biomes of a world with a terrain map: the three that fit best, each weighing nothing at the moment it drops out. */
		void PickMapBiomes(double H, SurfaceInfo& S, double Stray, double Inland) const
		{
			const TerrainMapDef& D = Arch.Terrain.Map;
			double Warm = S.TemperatureC, Wet = S.Moisture;
			Warm += D.BorderTempC * Stray;
			Wet += D.BorderMoisture * Stray;
			const double Soft = Arch.BiomeAltitudeSoftness, Limits = D.BiomeBlendWidth / Arch.BiomeBlendWidth; // coasts stay as narrow as they are
			double Score[4] = {1e300, 1e300, 1e300, 1e300};
			int32_t Ids[4] = {-1, -1, -1, -1};
			for (size_t I = 0; I < Arch.Biomes.size(); ++I)
			{
				const BiomeDef& B = Arch.Biomes[I];
				const double DT = (Warm - B.TempCenterC) / B.TempRangeC;
				const double DM = (Wet - B.MoistureCenter) / B.MoistureRange;
				double Past = 0.0, Fade = 0.0, Limit = 0.0;
				if (H < B.MinAltitude)
				{
					Past = B.MinAltitude - H;
					Fade = B.MinAltitudeFade;
					Limit = B.MinAltitude;
				}
				else if (H > B.MaxAltitude)
				{
					Past = H - B.MaxAltitude;
					Fade = B.MaxAltitudeFade;
					Limit = B.MaxAltitude;
				}
				if (Limit > 100.0)
				{
					Past /= D.HighFadeScale;
				}
				else if (Limit >= 0.0 && H < Limit)
				{
					Past *= 1.0 - Inland; // plants keep off the shore, not off low plains behind it
				}
				const double Out = Past / Soft;
				const double Outside = Past >= Fade ? (Past > 0.0 ? 1.0 : 0.0) : Past / Fade;
				double Sc = DT * DT + DM * DM + (Out * Out + Outside) * Limits;
				Sc += B.MaxAltitude < 10.0 ? 2.2 * Inland : 0.0; // the sea's floor and its sand stay by the sea
				int32_t At = 4;
				while (At > 0 && Sc < Score[At - 1]) --At;
				for (int32_t K = 3; K > At; --K)
				{
					Score[K] = Score[K - 1];
					Ids[K] = Ids[K - 1];
				}
				if (At < 4)
				{
					Score[At] = Sc;
					Ids[At] = static_cast<int32_t>(I);
				}
			}
			auto Weight = [&](int32_t K) { return Ids[K] >= 0 ? Saturate(1.0 - (Score[K] - Score[0]) / D.BiomeBlendWidth) : 0.0; };
			const double Fourth = Weight(3), W0 = 1.0 + 1.0e-6 - Fourth, W1 = Weight(1) - Fourth, W2 = Weight(2) - Fourth, Sum = W0 + W1 + W2;
			S.Biome = Ids[0];
			S.Biome2 = Ids[1];
			S.Biome3 = Ids[2];
			S.Blend2 = Ids[1] >= 0 ? W1 / Sum : 0.0;
			S.Blend3 = Ids[2] >= 0 ? W2 / Sum : 0.0;
		}

		void PickBiome(double H, SurfaceInfo& S, double Stray, double Inland) const
		{
			if (Map && Arch.Terrain.Map.BiomeBlendWidth > 0.0)
			{
				PickMapBiomes(H, S, Stray, Inland);
				return;
			}
			double Best = 1e300, Second = 1e300;
			int32_t IBest = -1, ISecond = -1;
			const double Soft = Arch.BiomeAltitudeSoftness;
			for (size_t I = 0; I < Arch.Biomes.size(); ++I)
			{
				const BiomeDef& B = Arch.Biomes[I];
				const double DT = (S.TemperatureC - B.TempCenterC) / B.TempRangeC;
				const double DM = (S.Moisture - B.MoistureCenter) / B.MoistureRange;
				double Past = 0.0, Fade = 0.0; // metres outside the altitude band
				if (H < B.MinAltitude)
				{
					Past = B.MinAltitude - H;
					Fade = B.MinAltitudeFade;
				}
				else if (H > B.MaxAltitude)
				{
					Past = H - B.MaxAltitude;
					Fade = B.MaxAltitudeFade;
				}
				const double Out = Past / Soft;
				const double Outside = Past >= Fade ? (Past > 0.0 ? 1.0 : 0.0) : Past / Fade;
				const double Score = DT * DT + DM * DM + Out * Out + Outside;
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
			case LandmarkKind::Volcano:
			{
				// Concave cone (steep near the summit, long gentle apron) with a summit crater. The
				// crater floor sits 30% of the height down, so the rim reads from far away.
				constexpr double Tc = 0.14;   // crater radius / base radius
				constexpr double Shape = 1.7; // apron concavity
				const double H = Hit.Height;
				if (Tn >= 1.0)
				{
					break;
				}
				if (Tn >= Tc)
				{
					const double U = (1.0 - Tn) / (1.0 - Tc);
					OutH = H * std::pow(U, Shape);
					OutDhDt = -H * Shape * std::pow(U, Shape - 1.0) / (1.0 - Tc);
				}
				else
				{
					const double Dc = 0.3 * H;
					const double V = Tn / Tc;
					OutH = H - Dc * (1.0 - V * V);
					OutDhDt = 2.0 * Dc * V / Tc;
				}
				break;
			}
			}
		}

		// --- Rocky volume -------------------------------------------------------------------

		VoxelSample SampleRocky(const DVec3& P, int32_t Lod, SampleContext* Ctx) const
		{
			const double R = P.Length();
			return SampleRockyAt(P, R > 0.0 ? P / R : DVec3{0, 0, 1}, R, Lod, Ctx, nullptr);
		}

		/** Spire landmarks whose influence covers one direction, with the ground under each (per column). */
		static constexpr int32_t MaxSpireLayers = 8;
		struct SpireSet
		{
			int32_t Num = 0;
			LandmarkHit Hits[MaxSpireLayers];
			double Ground[MaxSpireLayers] = {};
		};

		/** Ruins found for one column (one per layer at most). */
		struct RuinSet
		{
			int32_t Num = 0;
			RuinSite Sites[MaxRuinLayers];
			/** Parts whose bounds come within reach of this column at any radius (bit per part). */
			uint64_t PartMask[MaxRuinLayers];
		};

		/** One column's ground, computed on first use and shared by every radius of that column. */
		struct ColumnGround
		{
			bool bValid = false;
			SurfaceInfo Surface;
			double SlopeNorm = 1.0; // sqrt(1 + slope^2), the heightfield -> SDF correction
			double CaveRegionFade = 0.0; // smoothstep of the cave-region mask; 0 = no caves in this column
			double CaveMinDepth = 0.0; // CaveDef::MinDepth, deeper under low shores and the sea bed
			SpireSet Spires;
			RuinSet Ruins;
			bool bTopsoil = false; // Topsoil is worked out: it is the same at every depth, and several samples of a column ask for it
			VoxelSample Topsoil;   // materials only
		};

		/** Everything about a direction that does not depend on the radius. Bit-identical for both paths. */
		void PrepareColumn(const DVec3& Dir, int32_t Lod, SampleContext* Ctx, ColumnGround& Out) const
		{
			Out.Surface = InterpolatedSurface(Dir, Lod, Ctx);
			Out.SlopeNorm = std::sqrt(1.0 + Out.Surface.Slope * Out.Surface.Slope);
			const CaveDef& Cv = Arch.Caves;
			Out.CaveRegionFade = (Cv.bEnabled && Lod <= Cv.MaxLod && Out.Surface.CaveRegion > Cv.RegionThreshold)
				? SmoothStep(Cv.RegionThreshold, Cv.RegionThreshold + 0.15, Out.Surface.CaveRegion)
				: 0.0;
			// Sand holds no roof: under beaches and the sea bed tunnels keep 12 m or more of cover. Those that
			// broke the surface there left ragged holes with sea water in them. Higher up they open as entrances.
			Out.CaveMinDepth = Cv.MinDepth;
			if (Arch.Terrain.bHasOcean && Cv.MinDepth < 12.0)
			{
				Out.CaveMinDepth += (12.0 - Cv.MinDepth) * (1.0 - SmoothStep(5.0, 25.0, Out.Surface.Height));
			}
			Out.Spires.Num = 0;
			if (NumSpireLayers > 0)
			{
				for (size_t I = 0; I < Arch.Landmarks.size(); ++I)
				{
					if (Arch.Landmarks[I].Kind != LandmarkKind::Spire)
					{
						continue;
					}
					LandmarkHit Hit;
					if (!FindLandmark(I, Dir * Radius, Hit))
					{
						continue;
					}
					const int32_t K = Out.Spires.Num++;
					Out.Spires.Hits[K] = Hit;
					Out.Spires.Ground[K] = QuerySurface(Hit.Center / Radius, Lod, nullptr, TrailUse::None).Height;
				}
			}
			Out.Ruins.Num = 0;
			for (int32_t L = 0; L < NumRuinLayers(); ++L)
			{
				RuinSite& Site = Out.Ruins.Sites[Out.Ruins.Num];
				if (FindRuinSite(L, Dir * Radius, Lod, Ctx, Site))
				{
					Out.Ruins.PartMask[Out.Ruins.Num] = ColumnPartMask(Site, Dir, Lod);
					++Out.Ruins.Num;
				}
			}
			Out.bTopsoil = false;
			Out.bValid = true;
		}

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

			if (!Column)
			{
				// Point path: build this direction's column on the spot (kept out of line so the
				// column path does not construct a ColumnGround per sample).
				ColumnGround Local;
				PrepareColumn(Dir, Lod, Ctx, Local);
				return SampleRockyColumn(P, R, Lod, Ctx, Local);
			}
			if (!Column->bValid)
			{
				PrepareColumn(Dir, Lod, Ctx, *Column);
			}
			return SampleRockyColumn(P, R, Lod, Ctx, *Column);
		}

		/** The volume at P = Dir * R inside the radius bounds, given its prepared column. A new shape here also belongs in ColumnBounds. */
		VoxelSample SampleRockyColumn(const DVec3& P, double R, int32_t Lod, SampleContext* Ctx, ColumnGround& Col) const
		{
			VoxelSample Out;
			ColumnGround* Column = &Col;
			const SurfaceInfo& S = Column->Surface;
			const double Depth = (Radius + S.Height) - R; // > 0 below ground
			double D = -Depth / Column->SlopeNorm;
			bool bSpire = false;

			// Spires: true 3D pillars unioned with the ground.
			for (int32_t K = 0; K < Column->Spires.Num; ++K)
			{
				const LandmarkHit& Hit = Column->Spires.Hits[K];
				const double Sd = SpireDistance(Hit, Column->Spires.Ground[K], P);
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
			if (Column->CaveRegionFade > 0.0 && Depth > Column->CaveMinDepth && Depth < Cv.MaxDepth)
			{
				{
					// Region fade is per column. Inside the depth band both depth smoothsteps are
					// exactly 1 and 0, so skipping them leaves Fade bit-identical.
					const double Fade = (Depth >= Column->CaveMinDepth + 12.0 && Depth <= Cv.MaxDepth - 60.0)
						? Column->CaveRegionFade * 1.0 * (1.0 - 0.0)
						: Column->CaveRegionFade
							* SmoothStep(Column->CaveMinDepth, Column->CaveMinDepth + 12.0, Depth)
							* (1.0 - SmoothStep(Cv.MaxDepth - 60.0, Cv.MaxDepth, Depth));
					if (Fade > 0.0)
					{
						const CavePacked Cn = CaveAt(P, Lod, Ctx); // {tube, metres per unit}
						const double CaveD = (Cn.V[0] - Cv.Radius * Fade) * Cn.V[1]; // < 0 inside the tunnel
						const double Carved = SmoothMax(D, -CaveD, 1.0);
						if (-CaveD > D)
						{
							bCave = true;
						}
						D = Carved;
					}
				}
			}

			// Ruins and constructed landmarks: blueprints smooth-unioned into the ground.
			int32_t RuinWinner = -1;
			double RuinAbove = 0.0, RuinNoise = 0.0;
			if (Column->Ruins.Num > 0)
			{
				RuinWinner = ApplyRuins(Column->Ruins, P, Lod, Ctx, D, RuinAbove, RuinNoise);
			}

			Out.Distance = static_cast<float>(D);
			AssignMaterial(*Column, Depth, bSpire, bCave, Lod, Out);
			if (RuinWinner >= 0 && D < 2.0 * VoxelSize(Lod))
			{
				AssignRuinMaterial(Column->Ruins.Sites[RuinWinner], RuinAbove, RuinNoise, Out);
			}
			return Out;
		}

		// --- Ruins --------------------------------------------------------------------------

		/** The candidate centre of ruin layer L in a lattice cell (before ground checks). */
		bool RuinCandidate(int32_t L, int64_t CX, int64_t CY, int64_t CZ, DVec3& OutCentre, uint64_t& OutHash) const
		{
			const RuinLayer& Layer = Arch.Ruins[static_cast<size_t>(L)];
			const RuinLayerRt& Rt = RuinRt[static_cast<size_t>(L)];
			if (Rt.Blueprints.empty())
			{
				return false;
			}
			const double Cell = Layer.CellSize;
			const double Infl = Rt.Influence;
			const uint64_t H = CornerHash(SubSeed(Seed, 0x7B1A5000ull + static_cast<uint64_t>(L)), CX, CY, CZ);
			if (HashToUnit(H) >= Layer.Probability)
			{
				return false;
			}
			const double Span = Cell - 2.0 * Infl;
			const DVec3 Min{static_cast<double>(CX) * Cell, static_cast<double>(CY) * Cell, static_cast<double>(CZ) * Cell};
			const DVec3 C3{
				Min.X + Infl + Span * HashToUnit(Mix64(H ^ 0x11)),
				Min.Y + Infl + Span * HashToUnit(Mix64(H ^ 0x22)),
				Min.Z + Infl + Span * HashToUnit(Mix64(H ^ 0x33))};
			const DVec3 Cs = C3.Normalized() * Radius;
			if (Cs.X < Min.X + Infl || Cs.X > Min.X + Cell - Infl ||
				Cs.Y < Min.Y + Infl || Cs.Y > Min.Y + Cell - Infl ||
				Cs.Z < Min.Z + Infl || Cs.Z > Min.Z + Cell - Infl)
			{
				return false;
			}
			OutCentre = Cs;
			OutHash = H;
			return true;
		}

		/** Ground checks, hashed attributes and the LOD's base for one candidate. */
		RuinSite EvaluateRuinSite(int32_t L, uint64_t H, const DVec3& Centre, int32_t Lod) const
		{
			RuinSite Site;
			const RuinLayer& Layer = Arch.Ruins[static_cast<size_t>(L)];
			const RuinLayerRt& Rt = RuinRt[static_cast<size_t>(L)];
			const DVec3 Up = Centre / Radius;
			// Decide on the LOD-3 surface so a site never depends on the viewing LOD.
			const SurfaceInfo S = QuerySurface(Up, 3);
			if (S.bUnderwater || S.Biome < 0 || S.Slope > Layer.MaxSlope || S.LakeT < 1.5 ||
				S.Height < Layer.MinAltitude || S.Height > Layer.MaxAltitude)
			{
				return Site;
			}
			if (!Rt.bAnyBiome)
			{
				bool bOk = false;
				for (const int32_t B : Rt.Biomes)
				{
					bOk = bOk || B == S.Biome;
				}
				if (!bOk)
				{
					return Site;
				}
			}
			const size_t Pick = static_cast<size_t>(Mix64(H ^ 0xB1) % static_cast<uint64_t>(Rt.Blueprints.size()));
			const RuinBlueprint& Bp = RuinLibrary()[static_cast<size_t>(Rt.Blueprints[Pick])];
			Site.Layer = L;
			Site.Blueprint = Rt.Blueprints[Pick];
			Site.Hash = H;
			Site.Up = Up;
			// Yaw: a hashed direction projected onto the tangent plane (no trigonometry).
			DVec3 Pk{HashToUnit(Mix64(H ^ 0xB2)) - 0.5, HashToUnit(Mix64(H ^ 0xB3)) - 0.5, HashToUnit(Mix64(H ^ 0xB4)) - 0.5};
			DVec3 E = Pk - Up * Dot(Pk, Up);
			if (E.LengthSquared() < 1e-6)
			{
				E = Cross(Up, DVec3{0.0, 0.0, 1.0});
				if (E.LengthSquared() < 1e-6)
				{
					E = DVec3{1.0, 0.0, 0.0};
				}
			}
			Site.East = E.Normalized();
			Site.North = Cross(Site.East, Up);
			Site.Scale = Lerp(Layer.ScaleMin, Layer.ScaleMax, HashToUnit(Mix64(H ^ 0xB5)));
			Site.Decay = Lerp(Layer.DecayMin, Layer.DecayMax, HashToUnit(Mix64(H ^ 0xB6)));
			Site.Burial = Lerp(Layer.BurialMin, Layer.BurialMax, HashToUnit(Mix64(H ^ 0xB7))) * Bp.Height * Site.Scale;
			Site.Found = (S.Slope * Bp.FootprintRadius * Site.Scale + 1.5) / Site.Scale;
			Site.Erosion = Layer.ErosionAmount * (0.5 + Site.Decay);
			if (Layer.CoverMaterial != Mat::None)
			{
				Site.Cover = Layer.CoverAmount * (Layer.bCoverFollowsMoisture ? Saturate(S.Moisture * 1.4) : 1.0);
			}
			Site.Ground = Lod == 3 ? S.Height : QuerySurface(Up, Lod, nullptr, TrailUse::None).Height;
			Site.BaseRadius = Radius + Site.Ground - Site.Burial;
			Site.bValid = true;
			return Site;
		}

		struct RuinPartState
		{
			bool bPresent = true;
			bool bCut = false;
			double CutY = 0.0;
			DVec3 CutN;
		};

		/** Decay of one part of a site: present, and where it snapped (parents before children). */
		static RuinPartState PartState(const RuinSite& Site, const RuinBlueprint& Bp, int32_t I, int32_t Depth = 0)
		{
			RuinPartState St;
			const RuinPart& P = Bp.Parts[static_cast<size_t>(I)];
			const uint64_t H = Mix64(Site.Hash ^ (0x9E3779B97F4A7C15ull * static_cast<uint64_t>(I + 1)));
			if (P.Is(RuinFlag::Optional) && HashToUnit(H) < Site.Decay * 0.7)
			{
				St.bPresent = false;
				return St;
			}
			if (Depth < 4)
			{
				for (const int16_t Parent : {P.ParentA, P.ParentB})
				{
					if (Parent >= 0 && Parent < I)
					{
						const RuinPartState Ps = PartState(Site, Bp, Parent, Depth + 1);
						if (!Ps.bPresent || Ps.bCut)
						{
							St.bPresent = false;
							return St;
						}
					}
				}
			}
			const bool bCrumbling = P.Is(RuinFlag::Crumbling);
			if ((P.Is(RuinFlag::Breakable) || bCrumbling) && (bCrumbling || HashToUnit(Mix64(H ^ 0x1)) < Site.Decay * 0.9))
			{
				// Lose 5% .. 85% of the height (scaled by decay) along a tilted, jagged plane.
				const double Lost = (bCrumbling ? 0.12 : 0.05) + 0.8 * Site.Decay * HashToUnit(Mix64(H ^ 0x2));
				St.bCut = true;
				St.CutY = P.HalfHeight * (1.0 - 2.0 * Lost);
				St.CutN = DVec3{(HashToUnit(Mix64(H ^ 0x3)) - 0.5) * 0.5, 1.0, (HashToUnit(Mix64(H ^ 0x4)) - 0.5) * 0.5}.Normalized();
			}
			return St;
		}

		/**
		 * Signed distance from P to the site's stones in metres, without erosion relief, as
		 * min(Cap, true distance): parts that cannot come closer than Cap are skipped, so callers
		 * pass the largest distance that can still change their result.
		 */
		/** Largest raw-distance cap ApplyRuins ever passes for a site at an LOD (see the band clamp there). */
		double RuinMaxCap(const RuinSite& Site, int32_t Lod) const
		{
			const double Kb = Arch.Ruins[static_cast<size_t>(Site.Layer)].BlendRadius * Site.Scale;
			return RuinBandVoxels * VoxelSize(Lod) + 1.25 * Kb + 2.2 * Site.Erosion;
		}

		/**
		 * Parts of Site that can matter anywhere on the radial line Dir (all of them when the line
		 * does not pass through the site). Over a footprint of tens of metres the line is vertical
		 * in blueprint space to well under a millimetre, so a horizontal test with a margin is exact.
		 */
		uint64_t ColumnPartMask(const RuinSite& Site, const DVec3& Dir, int32_t Lod) const
		{
			const RuinBlueprint& Bp = RuinLibrary()[static_cast<size_t>(Site.Blueprint)];
			const double Inv = 1.0 / Site.Scale;
			const DVec3 Rel = Dir * Site.BaseRadius - Site.Up * Site.BaseRadius;
			const double BX = Dot(Rel, Site.East) * Inv, BZ = Dot(Rel, Site.North) * Inv;
			const double Reach = RuinMaxCap(Site, Lod) * Inv + 0.05;
			uint64_t Mask = 0;
			const int32_t N = static_cast<int32_t>(Bp.Parts.size()) < RuinPartStates::MaxParts ? static_cast<int32_t>(Bp.Parts.size()) : RuinPartStates::MaxParts;
			for (int32_t I = 0; I < N; ++I)
			{
				const RuinPart& Pt = Bp.Parts[static_cast<size_t>(I)];
				const double R = Pt.BoundR + (Pt.Is(RuinFlag::Grounded) ? Site.Found : 0.0) + Reach;
				const double DX = BX - Pt.Centre.X, DZ = BZ - Pt.Centre.Z;
				if (DX * DX + DZ * DZ < R * R)
				{
					Mask |= 1ull << static_cast<uint32_t>(I);
				}
			}
			return Mask;
		}

		/** Index of the lowest set bit (Mask != 0). Portable, branch-light. */
		static int32_t LowestBit(uint64_t Mask)
		{
			int32_t I = 0;
			if ((Mask & 0xFFFFFFFFull) == 0) { Mask >>= 32; I += 32; }
			if ((Mask & 0xFFFFull) == 0) { Mask >>= 16; I += 16; }
			if ((Mask & 0xFFull) == 0) { Mask >>= 8; I += 8; }
			if ((Mask & 0xFull) == 0) { Mask >>= 4; I += 4; }
			if ((Mask & 0x3ull) == 0) { Mask >>= 2; I += 2; }
			if ((Mask & 0x1ull) == 0) { I += 1; }
			return I;
		}

		/** Fill States with every part's decay state of Site. */
		static void BuildPartStates(const RuinSite& Site, RuinPartStates& States)
		{
			const RuinBlueprint& Bp = RuinLibrary()[static_cast<size_t>(Site.Blueprint)];
			States.Key = Site.Hash;
			States.Present = 0;
			States.Cut = 0;
			const int32_t N = static_cast<int32_t>(Bp.Parts.size()) < RuinPartStates::MaxParts ? static_cast<int32_t>(Bp.Parts.size()) : RuinPartStates::MaxParts;
			for (int32_t I = 0; I < N; ++I)
			{
				const RuinPartState St = PartState(Site, Bp, I);
				const uint64_t Bit = 1ull << static_cast<uint32_t>(I);
				States.Present |= St.bPresent ? Bit : 0ull;
				States.Cut |= St.bCut ? Bit : 0ull;
				States.CutY[I] = St.CutY;
				States.CutN[I][0] = St.CutN.X;
				States.CutN[I][1] = St.CutN.Y;
				States.CutN[I][2] = St.CutN.Z;
			}
		}

		/** The call's part states of Site (built on first use), or a fresh build into Local without a context. */
		static const RuinPartStates& PartStatesFor(const RuinSite& Site, SampleContext* Ctx, RuinPartStates& Local)
		{
			if (Ctx)
			{
				for (RuinPartStates& St : Ctx->RuinStates)
				{
					if (St.Key == Site.Hash)
					{
						return St;
					}
				}
				RuinPartStates& Slot = Ctx->RuinStates[Ctx->RuinStatesNext++ & 3u];
				BuildPartStates(Site, Slot);
				return Slot;
			}
			BuildPartStates(Site, Local);
			return Local;
		}

		/** Blueprint-space position of P for a site. */
		static DVec3 ToBlueprint(const RuinSite& Site, const DVec3& P)
		{
			const double Inv = 1.0 / Site.Scale;
			const DVec3 Rel = P - Site.Up * Site.BaseRadius;
			return {Dot(Rel, Site.East) * Inv, Dot(Rel, Site.Up) * Inv, Dot(Rel, Site.North) * Inv};
		}

		double RuinSiteDistance(const RuinSite& Site, const DVec3& P, int32_t Lod, double Cap, const RuinPartStates& States, uint64_t Mask = ~0ull) const
		{
			return RuinBlueprintDistance(Site, ToBlueprint(Site, P), Lod, Cap, States, Mask);
		}

		double RuinBlueprintDistance(const RuinSite& Site, const DVec3& B, int32_t Lod, double Cap, const RuinPartStates& States, uint64_t Mask) const
		{
			const RuinBlueprint& Bp = RuinLibrary()[static_cast<size_t>(Site.Blueprint)];
			const double Inv = 1.0 / Site.Scale;
			const double CapB = Cap * Inv;
			// Whole-blueprint bound: a cylinder from -Found to Height around the footprint.
			{
				const double Rh = std::sqrt(B.X * B.X + B.Z * B.Z) - Bp.FootprintRadius;
				const double Hy = B.Y > Bp.Height ? B.Y - Bp.Height : (B.Y < -Site.Found - 1.0 ? -Site.Found - 1.0 - B.Y : 0.0);
				const double Lb = std::sqrt((Rh > 0.0 ? Rh * Rh : 0.0) + Hy * Hy);
				if (Lb >= CapB)
				{
					return Cap;
				}
			}
			const double MinPart = 0.6 * VoxelSize(Lod) * Inv; // parts thinner than this vanish at this LOD
			double D = CapB;
			const uint64_t Live = Mask & States.Present;
			uint64_t Subtracts = 0;
			for (uint64_t M = Live; M != 0; M &= M - 1)
			{
				const int32_t I = LowestBit(M);
				const RuinPart& Pt = Bp.Parts[static_cast<size_t>(I)];
				const uint64_t Bit = 1ull << static_cast<uint32_t>(I);
				if (Pt.Is(RuinFlag::Subtract))
				{
					Subtracts |= Bit;
					continue;
				}
				if (Pt.Thickness < MinPart)
				{
					continue;
				}
				const double F = Pt.Is(RuinFlag::Grounded) ? Site.Found : 0.0;
				// Bounding sphere: skip unless |B - C| < D + BoundR + F (squared, no root).
				const double Reach = D + Pt.BoundR + F;
				if (Reach <= 0.0 || (B - Pt.Centre).LengthSquared() >= Reach * Reach)
				{
					continue;
				}
				const DVec3 Q = RuinSdf::ToPart(Pt, B);
				double Dp = RuinSdf::Part(Pt, Q, F);
				if ((States.Cut & Bit) != 0)
				{
					const double* N = States.CutN[I];
					double Plane = Q.X * N[0] + (Q.Y - States.CutY[I]) * N[1] + Q.Z * N[2];
					// Jagged break: noise on the cut plane near it (blueprint metres), faded out over
					// 1.2 m so the field stays continuous.
					constexpr double In = RuinBreakAmplitude * 1.2, Out = In + 1.2;
					const double AbsPlane = Plane < 0.0 ? -Plane : Plane;
					if (AbsPlane < Out)
					{
						const double W = 1.0 - SmoothStep(In, Out, AbsPlane);
						Plane += RuinBreakAmplitude * W * EvalLayer(RuinBreakNoise(), Site.Hash + static_cast<uint64_t>(I), B, MinPart * 2.0).Value;
					}
					Plane *= 0.45; // keeps the noisy plane a conservative distance (|grad| <= ~1.6)
					Dp = Dp > Plane ? Dp : Plane;
				}
				D = Dp < D ? Dp : D;
			}
			if (D >= CapB)
			{
				return Cap;
			}
			for (uint64_t M = Subtracts; M != 0; M &= M - 1)
			{
				const RuinPart& Pt = Bp.Parts[static_cast<size_t>(LowestBit(M))];
				if (Pt.Thickness < MinPart)
				{
					continue;
				}
				// Subtracting S changes D only where S < -D, i.e. |B - C| < BoundR - D.
				const double Reach = Pt.BoundR - D;
				if (Reach <= 0.0 || (B - Pt.Centre).LengthSquared() >= Reach * Reach)
				{
					continue;
				}
				const double Sd = RuinSdf::Part(Pt, RuinSdf::ToPart(Pt, B), 0.0);
				D = -Sd > D ? -Sd : D;
			}
			return D * Site.Scale;
		}

		/** Jagged relief of snapped tops, blueprint metres. */
		static constexpr double RuinBreakAmplitude = 0.45;
		static const NoiseLayer& RuinBreakNoise()
		{
			static const NoiseLayer L{NoiseKind::Fbm, 1.7, 2, 2.0, 0.5, 0.0, 0x7B1A5F}; // NOLINT
			return L;
		}

		/** Erosion relief noise of ruin stone (one layer for every world; amplitude per site). */
		static const NoiseLayer& RuinErosionNoise()
		{
			static const NoiseLayer L{NoiseKind::Fbm, 2.4, 3, 2.0, 0.5, 0.0, 0x7B1A5E}; // NOLINT
			return L;
		}

		/**
		 * Smooth-union the column's ruins into distance D at P. Returns the index into Set of the
		 * site whose stone is nearest when it is nearer than the ground (else -1); OutHeightAbove is
		 * the sample's height above that site's ground and OutNoise its erosion noise (0 if unused).
		 */
		int32_t ApplyRuins(const RuinSet& Set, const DVec3& P, int32_t Lod, SampleContext* Ctx, double& D, double& OutHeightAbove, double& OutNoise) const
		{
			int32_t Winner = -1;
			const double Vox = VoxelSize(Lod);
			for (int32_t K = 0; K < Set.Num; ++K)
			{
				const RuinSite& Site = Set.Sites[K];
				const RuinLayer& Layer = Arch.Ruins[static_cast<size_t>(Site.Layer)];
				const RuinBlueprint& Bp = RuinLibrary()[static_cast<size_t>(Site.Blueprint)];
				if (Bp.Height * Site.Scale < 1.5 * Vox)
				{
					continue; // the whole site is below this LOD's resolution
				}
				const double Kb = Layer.BlendRadius * Site.Scale;
				const double Amp = Site.Erosion;
				// Fade out towards the edge of the layer's influence so the field stays continuous
				// where the column stops finding this site: past the footprint (plus blend and
				// relief) the ruin distance is pushed up, reaching infinity at the influence edge.
				// Only air above the ground beyond the stones is affected; the surface never is.
				const DVec3 B = ToBlueprint(Site, P);
				const double Horiz = std::sqrt(B.X * B.X + B.Z * B.Z) * Site.Scale;
				const double Foot = Bp.FootprintRadius * Site.Scale + Kb + 2.0 * Amp;
				const double Infl = RuinRt[static_cast<size_t>(Site.Layer)].Influence;
				double Fade = 0.0;
				if (Horiz > Foot)
				{
					const double U = (Horiz - Foot) / (Infl - Foot);
					if (U >= 1.0)
					{
						continue;
					}
					Fade = 10.0 * U / (1.0 - U);
				}
				// Distances past ClampVoxels voxels are clamped by every mesher (AVVoxel keeps +-8), so
				// inside a site's influence the air distance is capped at Clamp (+ the fade, which keeps
				// the cap continuous at the influence edge). Signs stay exact everywhere; the stones
				// only need evaluating within that band, which bounds the cost of a chunk of air.
				// SmoothMin dips at most Kb / 4 below the smaller input, so with both inputs past this
				// clamp the result is past RuinBandVoxels voxels too. RuinMaxCap = Clamp + Kb + 1.1 Amp - Fade.
				const double Clamp = RuinBandVoxels * Vox + 0.25 * Kb + 1.1 * Amp + Fade;
				if (D > Clamp)
				{
					D = Clamp;
				}
				const double Cap = D + Kb + 1.1 * Amp - Fade;
				if (Cap <= 0.0)
				{
					continue; // past the footprint there is no stone, so Dr > 0 >= Cap
				}
				RuinPartStates Local;
				double Dr = RuinBlueprintDistance(Site, B, Lod, Cap, PartStatesFor(Site, Ctx, Local), Set.PartMask[K]);
				if (Dr >= Cap)
				{
					continue; // cannot change D
				}
				double Noise = 0.0;
				if (Amp > 0.0)
				{
					const double Band = 1.1 * Amp + Vox;
					const double AbsD = Dr < 0.0 ? -Dr : Dr;
					if (AbsD < Band + Vox)
					{
						Noise = EvalLayer(RuinErosionNoise(), Site.Hash, P, 2.0 * Vox).Value;
						const double W = 1.0 - SmoothStep(Band, Band + Vox, AbsD);
						Dr += Amp * Noise * W;
					}
				}
				Dr += Fade;
				if (Dr < D)
				{
					Winner = K;
					OutHeightAbove = Dot(P, Site.Up) - (Radius + Site.Ground);
					OutNoise = Noise;
				}
				D = SmoothMin(D, Dr, Kb);
			}
			return Winner;
		}

		/** Stone and cover material of a ruin sample. */
		void AssignRuinMaterial(const RuinSite& Site, double HeightAbove, double Noise, VoxelSample& Out) const
		{
			const RuinLayer& Layer = Arch.Ruins[static_cast<size_t>(Site.Layer)];
			Out.Material = Layer.StoneMaterial;
			Out.SecondaryMaterial = 0;
			Out.Blend = 0;
			if (Site.Cover <= 0.0 || Layer.CoverMaterial == Mat::None)
			{
				return;
			}
			// Creeps up from the ground, collects in patches where the erosion noise is high.
			const double Base = 1.0 - SmoothStep(0.0, Layer.CoverHeight, HeightAbove);
			const double W = Saturate((Base * 1.3 + Noise * 0.9 - 0.25) * Site.Cover);
			if (W > 0.02)
			{
				Out.SecondaryMaterial = Layer.CoverMaterial;
				Out.Blend = static_cast<uint8_t>(W * 255.0 + 0.5);
			}
		}

		double SpireDistance(const LandmarkHit& Hit, double Ground, const DVec3& P) const
		{
			const DVec3 N = Hit.Center / Radius;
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

		/**
		 * Topsoil of a world with an ecology: rock by slope, turf by the plants that grow there and bare
		 * ground between, for each biome. A sample holds two materials, so the two heaviest stay.
		 *
		 * From CanopyLod on (voxels of 8 m, about 900 m away) the ground is what is seen from above: turf under trees
		 * is hidden by their crowns, so the forest's own ground takes its place there, which the terrain material draws
		 * as canopy. With it a quarter of every wood kept the colour of a meadow past the last drawn tree.
		 */
		static constexpr int32_t CanopyLod = 4;
		void AssignEcologyGround(const SurfaceInfo& S, const BiomeDef& B1, const BiomeDef& B2, int32_t Lod, VoxelSample& Out) const
		{
			uint8_t Ids[16] = {};
			double Weights[16] = {};
			int32_t Num = 0;
			auto Add = [&](uint8_t Material, double W)
			{
				for (int32_t K = 0; K < Num; ++K)
				{
					if (Ids[K] == Material)
					{
						Weights[K] += W;
						return;
					}
				}
				Ids[Num] = Material;
				Weights[Num++] = W;
			};
			if (S.Stream > 0.02)
			{
				Add(Arch.Valleys.StreamMaterial, 1.5 * S.Stream);
				Add(Arch.Valleys.WetRockMaterial, 3.2 * SmoothStep(0.72, 0.98, S.Stream)); // under water and at its edge
			}
			if (S.Spray > 0.02)
			{
				Add(Arch.Valleys.WetRockMaterial, 6.0 * S.Spray);
			}
			if (S.Snow > 0.02)
			{
				Add(Arch.Ecology.SnowMaterial, 1.5 * S.Snow);
			}
			// Where only one of the two biomes has turf, S.Turf already carries that biome's weight.
			const bool bT1 = B1.CoverMaterial != Mat::None, bT2 = B2.CoverMaterial != Mat::None;
			const BiomeDef& B3 = Arch.Biomes[static_cast<size_t>(S.Biome3 >= 0 ? S.Biome3 : S.Biome)];
			const double WithTurf = (bT1 ? 1.0 - S.Blend2 - S.Blend3 : 0.0) + (bT2 ? S.Blend2 : 0.0) + (B3.CoverMaterial != Mat::None ? S.Blend3 : 0.0);
			const double Turf = WithTurf > 1e-6 ? Saturate(S.Turf / WithTurf) * (Lod >= CanopyLod ? Saturate(S.Light) : 1.0) : 0.0;
			const BiomeDef* Biomes[3] = {&B1, &B2, &B3};
			const double Shares[3] = {1.0 - S.Blend2 - S.Blend3, S.Blend2, S.Blend3};
			for (int32_t K = 0; K < (S.Blend3 > 0.0 ? 3 : 2); ++K)
			{
				const BiomeDef& B = *Biomes[K];
				const double W = Shares[K];
				// Scree and tufts between turf and bare rock: a quick change drew pale patches on every hill (Kanpeki, 2026-12-29).
				const double Rock = SmoothStep(0.8 * B.CliffSlope, 1.45 * B.CliffSlope, (S.Slope > S.Crag ? S.Slope : S.Crag) * S.Footing);
				const double Green = B.CoverMaterial != Mat::None ? Turf * (1.0 - Rock) : 0.0;
				Add(B.CliffMaterial, W * Rock);
				const double Bare = 1.0 - Rock - Green;
				const double Tread = S.Trail < Bare ? S.Trail : Bare;
				Add(B.SurfaceMaterial, W * (Bare - Tread));
				Add(S.Soil > Arch.Trails.MudSoil ? Arch.Trails.MudMaterial : B.TrailMaterial, W * Tread);
				Add(B.CoverMaterial, W * Green);
			}
			int32_t First = 0, Second = -1;
			for (int32_t K = 1; K < Num; ++K)
			{
				if (Weights[K] > Weights[First])
				{
					Second = First;
					First = K;
				}
				else if (Second < 0 || Weights[K] > Weights[Second])
				{
					Second = K;
				}
			}
			Out.Material = Ids[First];
			if (Second >= 0 && Weights[Second] > 0.0)
			{
				Out.SecondaryMaterial = Ids[Second];
				Out.Blend = static_cast<uint8_t>(Weights[Second] / (Weights[First] + Weights[Second]) * 255.0 + 0.5);
			}
		}

		void AssignMaterial(ColumnGround& Column, double Depth, bool bSpire, bool bCave, int32_t Lod, VoxelSample& Out) const
		{
			const SurfaceInfo& S = Column.Surface;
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
			// Soil bands grow with the voxel size: a mesh vertex takes the material of a sample up to
			// a voxel below the surface, so at 8 m voxels a 0.75 m topsoil would vanish and distant
			// land would show strata. With the band, every LOD shows the same surface materials.
			const double LodBand = 1.5 * VoxelSize(Lod);
			const double Topsoil = B1.TopsoilDepth + LodBand;
			const double Soil = B1.SoilDepth + LodBand;
			if (S.Valley > 0.0 && Depth > 0.0)
			{
				// Depth straight down is not depth under the surface of a wall. Half a voxel into one it already counted as deep,
				// so its rock changed from one row of vertices to the next.
				Depth /= std::sqrt(1.0 + S.Valley * S.Slope * S.Slope);
			}
			if (Depth >= Soil)
			{
				Out.Material = StrataMaterial(Depth + S.StrataOffset);
				// Daylight and rain reach the first metres of a tunnel: weathered rock there, clean strata
				// below. An entrance cuts through the ground's own soil above that, like any other hole;
				// with strata right up to the rim, every one was a pale patch in the forest floor.
				const double Weathered = 1.0 - (Depth - Soil) / CaveMouthDepth;
				if (bCave && Weathered > 0.0 && B1.CliffMaterial != Out.Material)
				{
					Out.SecondaryMaterial = B1.CliffMaterial;
					Out.Blend = static_cast<uint8_t>(Weathered * 255.0 + 0.5);
				}
				return;
			}
			const bool bCliff = S.Slope > B1.CliffSlope;
			const LakeDef& Lk = Arch.Lakes;
			if (Lk.bEnabled && S.LakeCover > 0.0 && Depth < Topsoil)
			{
				// A lake below the voxel size: the ground's own surface with water blended in by the
				// share of the cell the lake covers, so a 120 m pond is a faint tint on a 1 km cell.
				Out.Material = bCliff ? B1.CliffMaterial : (S.Marsh > 0.5 && S.Turf > 0.5 && B1.CoverMaterial != Mat::None ? B1.CoverMaterial : B1.SurfaceMaterial);
				Out.SecondaryMaterial = S.bLakeFrozen ? Mat::Ice : Mat::Water;
				const double C = S.LakeCover < 1.0 ? S.LakeCover : 1.0;
				Out.Blend = static_cast<uint8_t>(C * 255.0 + 0.5);
				return;
			}
			if (Lk.bEnabled && S.LakeT < 1.0 + Lk.ShoreBand && !bCliff && S.Marsh < 0.05) // a marsh is mud and turf to the water's edge
			{
				// Lake bed (silt) and a sandy shore ring; below the topsoil the biome subsurface.
				Out.Material = Depth >= Topsoil ? B1.SubsurfaceMaterial : (S.LakeT > 1.0 - Lk.ShoreBand ? Lk.ShoreMaterial : Lk.BedMaterial);
				// The sand thins out toward the deep: ended at once, it drew a ring in every clear lake seen from the air.
				const double Sandy = SmoothStep(1.0 - 4.5 * Lk.ShoreBand, 1.0 - Lk.ShoreBand, S.LakeT);
				if (Out.Material == Lk.BedMaterial && Depth < Topsoil && Lk.ShoreMaterial != Lk.BedMaterial && Sandy > 0.0)
				{
					Out.SecondaryMaterial = Lk.ShoreMaterial;
					Out.Blend = static_cast<uint8_t>(Sandy * 255.0 + 0.5);
				}
				return;
			}
			if (Depth < Topsoil && Arch.Ecology.bEnabled)
			{
				if (!Column.bTopsoil)
				{
					Column.Topsoil = VoxelSample{};
					AssignEcologyGround(S, B1, B2, Lod, Column.Topsoil);
					Column.bTopsoil = true;
				}
				Out.Material = Column.Topsoil.Material;
				Out.SecondaryMaterial = Column.Topsoil.SecondaryMaterial;
				Out.Blend = Column.Topsoil.Blend;
				return;
			}
			if (Depth < Topsoil)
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
			PickBiome(Alt, S, 0.0, 0.0);
			return S.Biome >= 0 ? Arch.Biomes[static_cast<size_t>(S.Biome)].SurfaceMaterial : Arch.Gas.IslandRockMaterial;
		}
	};
} // namespace AV::PlanetGen
