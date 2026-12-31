// Copyright AetherVoxel. All rights reserved.
//
// AVPGScatter.h — deterministic vegetation / clutter placement from a planet's biome data.
//
// The planet surface is tiled by cube-sphere cells (same gnomonic faces as the heightfield
// lattice). Each cell owns K jittered candidates, a pure function of (seed, pass, face, i, j, k),
// so any cell can be generated alone, in any order, on any thread, and neighbours never duplicate.
//
// Two passes with their own cell grids keep dense ground cover exact without starving trees:
//   small: grass and flowers, 4 m cells     large: everything else, 12 m cells
// A candidate takes the biome under it (or the neighbouring biome, with the blend weight), picks
// one of that biome's entries in the pass by density, and survives with probability
//   pass density of the biome * cell area / (100 m^2 * K),
// which keeps the expected density exact even though gnomonic cells vary in area. Around lakes a
// shore band first offers the lake's shore vegetation (reeds, willows) the same way.
//
// On worlds with an ecology (AVPGEcology.h) each entry then keeps the share of its density that the
// light, the soil and the slope at its own spot allow, so plants thin out instead of stopping.
//
// Survival never depends on the LOD: a coarser chunk only filters by each entry's MaxLod, and
// places the survivors on InterpolatedSurface(dir, lod), the same ground the voxel mesher builds
// at that LOD. So a tree keeps its spot as chunks refine and never floats over a coarse mesh.
//
// Vegetation types are flattened into one catalogue (biome entries in order, then lake shore
// entries); a type id is the index the renderer maps to a mesh.

#pragma once

#include "AVPGGenerator.h"

#include <string>
#include <vector>

namespace AV::PlanetGen
{
	struct ScatterInstance
	{
		DVec3 Position; // frame-local metres
		DVec3 Up;       // unit; surface normal or radial up
		double Scale = 1.0;
		double Yaw01 = 0.0; // rotation about Up as a fraction of a turn
		int32_t Biome = -1; // -1 for lake-shore entries
		int32_t Entry = -1; // index in the biome's (or the shore's) vegetation list
		int32_t Type = -1;  // index into VegetationCatalog::Types
	};

	/** Every scatterable type of a world, flattened. Biome entries first, then lake shore entries. */
	struct VegetationCatalog
	{
		struct Type
		{
			const VegetationEntry* Entry = nullptr;
			int32_t Biome = -1;      // -1 = lake shore
			int32_t EntryIndex = -1;
			std::string BiomeName;
		};

		std::vector<Type> Types;
		std::vector<int32_t> BiomeOffset; // first type id of each biome
		int32_t ShoreOffset = 0;

		explicit VegetationCatalog(const PlanetArchetype& A)
		{
			for (size_t B = 0; B < A.Biomes.size(); ++B)
			{
				BiomeOffset.push_back(static_cast<int32_t>(Types.size()));
				for (size_t E = 0; E < A.Biomes[B].Vegetation.size(); ++E)
				{
					Types.push_back({&A.Biomes[B].Vegetation[E], static_cast<int32_t>(B), static_cast<int32_t>(E), A.Biomes[B].Name});
				}
			}
			ShoreOffset = static_cast<int32_t>(Types.size());
			if (A.Lakes.bEnabled)
			{
				for (size_t E = 0; E < A.Lakes.ShoreVegetation.size(); ++E)
				{
					Types.push_back({&A.Lakes.ShoreVegetation[E], -1, static_cast<int32_t>(E), "Lake shore"});
				}
			}
		}
	};

	/** One scatter pass: which kinds, on which cell grid. */
	struct ScatterPass
	{
		bool bSmall = false;
		double CellSize = 12.0;
		int64_t N = 0;            // cells per face edge
		double MaxDensity = 0.0;  // highest pass density of any biome plus the shore set, per 100 m^2
		double ShoreTotal = 0.0;  // pass density of the lake shore set
		int32_t MaxLod = -1;      // coarsest LOD any entry of the pass reaches
		std::vector<double> BiomeTotals; // pass density of each biome
		std::vector<int32_t> BiomeBoulder; // entry of each biome's boulders, -1: none
		std::vector<int32_t> BiomeTallGrass; // entry of each biome's tall grass, -1: none
	};

	/** LOD of the surface that decides biome, slope and water for a candidate (4 m voxels). */
	constexpr int32_t ScatterDecisionLod = 3;
	/**
	 * Trails clear their plants up to this LOD (about 1.4 km away). The one rule that depends on the LOD: trails have to
	 * be made first (some 40 ms per 480 m cell), and trees are drawn for many kilometres. The few that stand on a
	 * trail beyond that vanish as it comes closer.
	 */
	constexpr int32_t TrailScatterLod = 3;

	constexpr double SmallScatterCell = 4.0;
	constexpr double LargeScatterCell = 12.0;

	/** Stones along mountain streams, per 100 m^2: hand to knee high, and boulders. */
	constexpr double SmallStones = 34.0, LargeStones = 1.6;

	inline int32_t BoulderEntry(const std::vector<VegetationEntry>& List)
	{
		for (size_t E = 0; E < List.size(); ++E)
		{
			if (List[E].Kind == VegetationKind::Rock && List[E].Name.find("Boulder") != std::string::npos)
			{
				return static_cast<int32_t>(E);
			}
		}
		return -1;
	}

	inline int32_t TallGrassEntry(const std::vector<VegetationEntry>& List)
	{
		for (size_t E = 0; E < List.size(); ++E)
		{
			if (List[E].bTallGrass)
			{
				return static_cast<int32_t>(E);
			}
		}
		return -1;
	}

	/** Share of the turf that tall grass crowds out where its patch is full. The rest fills the gaps between its tufts. */
	constexpr double TallGrassCrowds = 0.92;

	inline bool InPass(const VegetationEntry& V, bool bSmall) { return IsSmallVegetation(V.Kind) == bSmall; }

	inline double PassDensity(const std::vector<VegetationEntry>& List, bool bSmall)
	{
		double Sum = 0.0;
		for (const VegetationEntry& V : List)
		{
			Sum += InPass(V, bSmall) ? V.DensityPer100m2 : 0.0;
		}
		return Sum;
	}

	inline ScatterPass MakeScatterPass(const PlanetGenerator& G, bool bSmall)
	{
		const PlanetArchetype& A = G.Archetype();
		ScatterPass P;
		P.bSmall = bSmall;
		P.CellSize = bSmall ? SmallScatterCell : LargeScatterCell;
		P.N = CubeSphere::Resolution(G.GetRadius(), P.CellSize);
		auto Visit = [&P, bSmall](const std::vector<VegetationEntry>& List)
		{
			for (const VegetationEntry& V : List)
			{
				if (InPass(V, bSmall) && V.DensityPer100m2 > 0.0)
				{
					const int32_t L = EffectiveMaxLod(V);
					P.MaxLod = L > P.MaxLod ? L : P.MaxLod;
				}
			}
		};
		for (const BiomeDef& B : A.Biomes)
		{
			const double D = PassDensity(B.Vegetation, bSmall);
			P.MaxDensity = D > P.MaxDensity ? D : P.MaxDensity;
			P.BiomeTotals.push_back(D);
			P.BiomeBoulder.push_back(BoulderEntry(B.Vegetation));
			P.BiomeTallGrass.push_back(TallGrassEntry(B.Vegetation));
			Visit(B.Vegetation);
		}
		if (A.Lakes.bEnabled)
		{
			P.ShoreTotal = PassDensity(A.Lakes.ShoreVegetation, bSmall);
			Visit(A.Lakes.ShoreVegetation);
		}
		P.MaxDensity += P.ShoreTotal;
		return P;
	}

	/** Metres of open space a kind needs from ruin stone, measured 1 m above its ground. */
	inline double RuinClearanceFor(VegetationKind K)
	{
		switch (K)
		{
		case VegetationKind::Tree: return 1.8;
		case VegetationKind::Grass:
		case VegetationKind::Flower: return 0.1;
		default: return 0.6;
		}
	}

	/**
	 * 0..1: how far a point lies inside the patches of an entry (1 for entries without patches).
	 * Fractal noise cut at a level, with a soft edge so reefs thin out instead of ending at a line.
	 */
	inline double PatchCoverAt(const PlanetGenerator& G, const VegetationEntry& V, const DVec3& Dir)
	{
		if (V.PatchSize <= 0.0)
		{
			return 1.0;
		}
		const NoiseLayer L{NoiseKind::Fbm, V.PatchSize * 2.0, 3, 2.0, 0.5, 0.0, 9000u + static_cast<uint64_t>(static_cast<uint32_t>(V.PatchSalt))};
		const double N = EvalLayer(L, G.GetSeed(), Dir * G.GetRadius(), 0.0).Value;
		const double Cut = (0.5 - V.PatchCover) * 0.9;
		return SmoothStep(Cut - 0.07, Cut + 0.07, N);
	}

	/**
	 * Coral reef and kelp forest cover (0..1) of the bed at a point: the share of the biome's coral
	 * (or kelp) density that really grows here. Weighted, so water where only a few hardy sponges
	 * survive does not count as a reef.
	 */
	inline void SeaCover(const PlanetGenerator& G, const SurfaceInfo& S, const DVec3& Dir, double& OutReef, double& OutKelp)
	{
		OutReef = OutKelp = 0.0;
		if (S.Biome < 0 || !S.bUnderwater || S.bLakeFrozen)
		{
			return;
		}
		double All[2] = {0.0, 0.0}, Here[2] = {0.0, 0.0};
		const VegetationEntry* Last = nullptr; // neighbours in the list usually share their patches
		double LastCover = 0.0;
		for (const VegetationEntry& V : G.Archetype().Biomes[static_cast<size_t>(S.Biome)].Vegetation)
		{
			if ((V.Kind != VegetationKind::Coral && V.Kind != VegetationKind::Kelp) || V.DensityPer100m2 <= 0.0)
			{
				continue;
			}
			const int K = V.Kind == VegetationKind::Coral ? 0 : 1;
			All[K] += V.DensityPer100m2;
			if (S.Height < V.MinAltitude || S.Height > V.MaxAltitude || S.TemperatureC < V.MinTempC || S.TemperatureC > V.MaxTempC)
			{
				continue;
			}
			if (!Last || Last->PatchSize != V.PatchSize || Last->PatchCover != V.PatchCover || Last->PatchSalt != V.PatchSalt)
			{
				LastCover = PatchCoverAt(G, V, Dir);
				Last = &V;
			}
			Here[K] += V.DensityPer100m2 * LastCover;
		}
		OutReef = All[0] > 0.0 ? Here[0] / All[0] : 0.0;
		OutKelp = All[1] > 0.0 ? Here[1] / All[1] : 0.0;
	}

	/** Pick an entry of the pass from List proportionally to density (U in [0, 1)). -1 if none. */
	inline int32_t PickEntry(const std::vector<VegetationEntry>& List, bool bSmall, double Total, double U)
	{
		double Pick = U * Total;
		int32_t Last = -1;
		for (size_t E = 0; E < List.size(); ++E)
		{
			if (!InPass(List[E], bSmall) || List[E].DensityPer100m2 <= 0.0)
			{
				continue;
			}
			Last = static_cast<int32_t>(E);
			Pick -= List[E].DensityPer100m2;
			if (Pick < 0.0)
			{
				return Last;
			}
		}
		return Last;
	}

	/**
	 * Can candidate H grow at Lod in any biome, or on a lake shore? Its draws are known before the ground is, and the
	 * ground is what costs: most candidates of a coarse chunk are grass, or lose their draw in every biome.
	 */
	inline bool CouldGrow(const PlanetArchetype& A, const ScatterPass& Pass, uint64_t H, double SurvivalScale, int32_t Lod)
	{
		if (Pass.ShoreTotal > 0.0 && HashToUnit(Mix64(H ^ 0x8)) < Pass.ShoreTotal * SurvivalScale)
		{
			return true; // rare: not worth a closer look
		}
		const double Draw = HashToUnit(Mix64(H ^ 0x4)), Pick = HashToUnit(Mix64(H ^ 0x5));
		for (size_t B = 0; B < A.Biomes.size(); ++B)
		{
			const double Total = Pass.BiomeTotals[B];
			if (Total <= 0.0 || Draw >= Total * SurvivalScale)
			{
				continue;
			}
			const int32_t E = PickEntry(A.Biomes[B].Vegetation, Pass.bSmall, Total, Pick);
			if (E >= 0 && EffectiveMaxLod(A.Biomes[B].Vegetation[static_cast<size_t>(E)]) >= Lod)
			{
				return true;
			}
		}
		return false;
	}

	/**
	 * Append the surviving instances of cell (Face, I, J) of one pass. Rocky worlds only.
	 * QuadEdges (optional): four plane normals; a candidate is kept only if Dot(normal, dir) >= 0
	 * for all four (the inside of a counter-clockwise spherical quad).
	 */
	inline void ScatterCell(const PlanetGenerator& G, const VegetationCatalog& Catalog, const ScatterPass& Pass,
		int32_t Face, int64_t I, int64_t J, int32_t Lod, std::vector<ScatterInstance>& Out,
		SampleContext* Ctx = nullptr, const DVec3* QuadEdges = nullptr)
	{
		const PlanetArchetype& A = G.Archetype();
		const int64_t N = Pass.N;
		if (A.Kind != WorldKind::Rocky || Pass.MaxDensity <= 0.0 || Lod > Pass.MaxLod || I < 0 || J < 0 || I >= N || J >= N)
		{
			return;
		}

		const double R = G.GetRadius();
		const double U0 = CubeSphere::NodeCoord(I, N), U1 = CubeSphere::NodeCoord(I + 1, N);
		const double V0 = CubeSphere::NodeCoord(J, N), V1 = CubeSphere::NodeCoord(J + 1, N);
		const DVec3 P00 = CubeSphere::ToCube(Face, U0, V0).Normalized();
		const DVec3 P10 = CubeSphere::ToCube(Face, U1, V0).Normalized();
		const DVec3 P01 = CubeSphere::ToCube(Face, U0, V1).Normalized();
		const DVec3 P11 = CubeSphere::ToCube(Face, U1, V1).Normalized();
		// Area of the spherical quad (two triangles, chord approximation; error ~ (cell/R)^2).
		const double Area = 0.5 * R * R * (Cross(P10 - P00, P01 - P00).Length() + Cross(P10 - P11, P01 - P11).Length());

		const double Expected = Pass.MaxDensity * Area / 100.0;
		int32_t K = static_cast<int32_t>(Expected) + 1;
		K = K > 64 ? 64 : K;
		const double SurvivalScale = Area / (100.0 * K);

		const uint64_t CellSeed = SubSeed(G.GetSeed(), Pass.bSmall ? 0x5CA77E3ull : 0x5CA77E2ull);
		const int64_t Row = static_cast<int64_t>(Face) * (N + 1) + I;
		const LakeDef& Lakes = A.Lakes;
		for (int32_t C = 0; C < K; ++C)
		{
			const uint64_t H = CornerHash(CellSeed, Row, J, C);
			if (!CouldGrow(A, Pass, H, SurvivalScale, Lod))
			{
				continue;
			}
			const double JU = HashToUnit(Mix64(H ^ 0x1)), JV = HashToUnit(Mix64(H ^ 0x2));
			const DVec3 Dir = CubeSphere::ToCube(Face, Lerp(U0, U1, JU), Lerp(V0, V1, JV)).Normalized();
			if (QuadEdges && (Dot(QuadEdges[0], Dir) < 0.0 || Dot(QuadEdges[1], Dir) < 0.0 || Dot(QuadEdges[2], Dir) < 0.0 || Dot(QuadEdges[3], Dir) < 0.0))
			{
				continue;
			}
			// Decide on a fixed-LOD surface so every LOD keeps the same instances.
			const SurfaceInfo S = G.InterpolatedSurface(Dir, ScatterDecisionLod, Ctx);
			if (S.Biome < 0)
			{
				continue;
			}

			const VegetationEntry* V = nullptr;
			int32_t BiomeIndex = -1, EntryIndex = -1, TypeId = -1;
			bool bShore = false, bStone = false;

			// Lake shore band first: reeds in the shallows, willows on the bank.
			if (Pass.ShoreTotal > 0.0 && S.LakeT > 1.0 - Lakes.ShoreVegetationInner && S.LakeT < 1.0 + Lakes.ShoreVegetationOuter)
			{
				if (HashToUnit(Mix64(H ^ 0x8)) < Pass.ShoreTotal * SurvivalScale)
				{
					EntryIndex = PickEntry(Lakes.ShoreVegetation, Pass.bSmall, Pass.ShoreTotal, HashToUnit(Mix64(H ^ 0x9)));
					if (EntryIndex >= 0)
					{
						V = &Lakes.ShoreVegetation[static_cast<size_t>(EntryIndex)];
						TypeId = Catalog.ShoreOffset + EntryIndex;
						bShore = true;
					}
				}
			}

			if (!V)
			{
				const double Lot = HashToUnit(Mix64(H ^ 0x3));
				BiomeIndex = S.Biome2 >= 0 && Lot < S.Blend2 ? S.Biome2 : (S.Biome3 >= 0 && Lot < S.Blend2 + S.Blend3 ? S.Biome3 : S.Biome);
				const BiomeDef& B = A.Biomes[static_cast<size_t>(BiomeIndex)];
				const double Total = Pass.BiomeTotals[static_cast<size_t>(BiomeIndex)];
				if (Total <= 0.0 || HashToUnit(Mix64(H ^ 0x4)) >= Total * SurvivalScale)
				{
					continue;
				}
				EntryIndex = PickEntry(B.Vegetation, Pass.bSmall, Total, HashToUnit(Mix64(H ^ 0x5)));
				if (EntryIndex < 0)
				{
					continue;
				}
				V = &B.Vegetation[static_cast<size_t>(EntryIndex)];
				// Stones line a mountain stream and its pools, and lie in them: what would grow there makes room for them.
				if (S.Stream > 0.12)
				{
					const double Stones = Pass.bSmall ? SmallStones : LargeStones; // per 100 m2
					const int32_t Boulder = Pass.BiomeBoulder[static_cast<size_t>(BiomeIndex)];
					if (Boulder < 0 || HashToUnit(Mix64(H ^ 0xE)) * Total >= Stones)
					{
						continue;
					}
					EntryIndex = Boulder;
					V = &B.Vegetation[static_cast<size_t>(EntryIndex)];
					bStone = true;
				}
				TypeId = Catalog.BiomeOffset[static_cast<size_t>(BiomeIndex)] + EntryIndex;
			}

			// LOD filter after selection, so survival is identical at every LOD.
			if (EffectiveMaxLod(*V) < Lod)
			{
				continue;
			}
			if (A.Ecology.bEnabled && !bShore && !bStone)
			{
				// Density follows light, soil and slope without a threshold (AVPGEcology.h).
				const double Beside = (Lod <= TrailScatterLod ? G.TrailSurvival(*V, S, Dir, Ctx) : 1.0) * (1.0 - S.Stream) * (1.0 - S.Snow) *
					(V->Kind == VegetationKind::Tree ? 1.0 - 0.75 * S.Meadow : 1.0);
				if (HashToUnit(Mix64(H ^ 0xC)) >= Ecology::Niche(A.Ecology, *V, S.Open, S.Light, S.Soil, S.Slope * S.Footing) * Beside)
				{
					continue;
				}
				// Two layers of grass on one spot cost twice and show once.
				if (const int32_t Tall = V->bTurf ? Pass.BiomeTallGrass[static_cast<size_t>(BiomeIndex)] : -1; Tall >= 0)
				{
					const VegetationEntry& T = A.Biomes[static_cast<size_t>(BiomeIndex)].Vegetation[static_cast<size_t>(Tall)];
					const double Lot = HashToUnit(Mix64(H ^ 0x10));
					const double Stand = TallGrassCrowds * Ecology::Niche(A.Ecology, T, S.Open, S.Light, S.Soil, S.Slope * S.Footing) * (1.0 - G.StartMeadow(Dir));
					if (Lot < Stand && Lot < Stand * PatchCoverAt(G, T, Dir))
					{
						continue;
					}
				}
			}
			// Reeds line a lake in stands, and leave the meadows at a valley's lake alone.
			if (bShore && HashToUnit(Mix64(H ^ 0xD)) < S.Meadow)
			{
				continue;
			}
			// A marsh is shore all over: a tree here and there, not a wood.
			if (bShore && V->Kind == VegetationKind::Tree && HashToUnit(Mix64(H ^ 0x11)) < 0.8 * S.Marsh)
			{
				continue;
			}
			// Neither trees nor rocks nor logs nor tall grass on the meadow by the start: an aircraft takes off there.
			if ((!Pass.bSmall || V->bTallGrass) && HashToUnit(Mix64(H ^ 0xF)) < G.StartMeadow(Dir))
			{
				continue;
			}
			if (S.Slope * S.Footing > V->MaxSlope || S.Height < V->MinAltitude || S.Height > V->MaxAltitude || S.TemperatureC < V->MinTempC || S.TemperatureC > V->MaxTempC)
			{
				continue;
			}
			if (bShore && V->Kind == VegetationKind::Flower && S.Height > S.WaterLevel + 0.15)
			{
				continue; // cattails keep to the water's edge
			}
			const bool bAquatic = IsAquatic(*V);
			double Scale = Lerp(V->MinScale, V->MaxScale, HashToUnit(Mix64(H ^ 0x6)));
			if (bStone)
			{
				// Many small ones, few big ones.
				const double Big = HashToUnit(Mix64(H ^ 0x6));
				Scale = V->MinScale * (Pass.bSmall ? 0.16 + 0.5 * Big * Big * Big : 0.6 + 0.8 * Big * Big);
			}
			if (S.bUnderwater)
			{
				const double WaterDepth = S.WaterLevel - S.Height;
				// Reeds stand in the shallows, trees and shrubs with their feet wet at most.
				const bool bWades = bShore && WaterDepth < (V->Kind == VegetationKind::Tree || V->Kind == VegetationKind::Shrub ? 0.04 : 0.6);
				if (!bAquatic && !bWades)
				{
					continue; // land plant under water
				}
				if (bAquatic && S.bLakeFrozen)
				{
					continue;
				}
				if (bAquatic && V->GrowHeight > 0.0)
				{
					// Keep the tip under the surface; where that would stunt it, it does not grow.
					const double Limit = (WaterDepth - 0.8) / V->GrowHeight;
					if (Limit < 0.5 * V->MinScale)
					{
						continue;
					}
					Scale = Scale > Limit ? Limit : Scale;
				}
			}
			else if (bAquatic)
			{
				continue; // sea plant on dry land
			}

			if (V->PatchSize > 0.0 && HashToUnit(Mix64(H ^ 0xB)) >= PatchCoverAt(G, *V, Dir))
			{
				continue;
			}

			// Keep trunks and boulders out of ruin walls (grass may grow right up to the stones).
			// Decided on the LOD-3 ground with LOD-0 stones, so it never depends on the chunk's LOD.
			if (G.NumRuinLayers() > 0)
			{
				// Forest opens into a glade around each site, so ruins read from a distance.
				if (V->Kind == VegetationKind::Tree && HashToUnit(Mix64(H ^ 0xA)) >= G.RuinGladeSurvival(Dir, Ctx))
				{
					continue;
				}
				const double Need = RuinClearanceFor(V->Kind) * (V->MaxScale > 1.0 ? V->MaxScale : 1.0);
				if (G.RuinClearance(Dir * (R + S.Height + 1.0), Ctx) < Need)
				{
					continue;
				}
			}

			// Place on the ground the chunk's mesh is built from.
			const SurfaceInfo Ground = Lod == ScatterDecisionLod ? S : G.InterpolatedSurface(Dir, Lod, Ctx);
			ScatterInstance Inst;
			Inst.Position = Dir * (R + Ground.Height);
			Inst.Up = V->bAlignToNormal ? (Dir - Ground.Gradient).Normalized() : Dir;
			Inst.Scale = Scale;
			Inst.Yaw01 = HashToUnit(Mix64(H ^ 0x7));
			Inst.Biome = BiomeIndex;
			Inst.Entry = EntryIndex;
			Inst.Type = TypeId;
			Out.push_back(Inst);
		}
	}

	/** Face coordinate of a direction on a given cube face (false if it points away from it). */
	inline bool OnFace(int32_t Face, const DVec3& D, double& OutU, double& OutV)
	{
		const double S = (Face & 1) ? -1.0 : 1.0;
		switch (Face >> 1)
		{
		case 0:
			if (D.X * S <= 0.0) return false;
			OutU = D.Y / (D.X * S);
			OutV = D.Z / (D.X * S);
			return true;
		case 1:
			if (D.Y * S <= 0.0) return false;
			OutU = D.Z / (D.Y * S);
			OutV = D.X / (D.Y * S);
			return true;
		default:
			if (D.Z * S <= 0.0) return false;
			OutU = D.X / (D.Z * S);
			OutV = D.Y / (D.Z * S);
			return true;
		}
	}

	/**
	 * Vegetation inside the spherical quad spanned by four unit directions (counter-clockwise seen
	 * from outside, inside one cube face, e.g. one voxel chunk), on the ground at Lod.
	 */
	inline void ScatterQuad(const PlanetGenerator& G, const VegetationCatalog& Catalog, const DVec3 (&Corners)[4], int32_t Lod,
		std::vector<ScatterInstance>& Out)
	{
		if (G.Archetype().Kind != WorldKind::Rocky)
		{
			return;
		}
		DVec3 Edges[4];
		for (int32_t K = 0; K < 4; ++K)
		{
			Edges[K] = Cross(Corners[K], Corners[(K + 1) & 3]);
		}
		const DVec3 Mid = (Corners[0] + Corners[1] + Corners[2] + Corners[3]).Normalized();
		const int32_t Face = CubeSphere::FromDirection(Mid).Face;
		double UMin = 1e30, UMax = -1e30, VMin = 1e30, VMax = -1e30;
		for (const DVec3& C : Corners)
		{
			double U = 0.0, V = 0.0;
			if (!OnFace(Face, C, U, V))
			{
				return; // a quad spanning more than a face: not a chunk
			}
			UMin = U < UMin ? U : UMin;
			UMax = U > UMax ? U : UMax;
			VMin = V < VMin ? V : VMin;
			VMax = V > VMax ? V : VMax;
		}

		const ThreadContextLease Lease(G.CacheId());
		for (const bool bSmall : {false, true})
		{
			const ScatterPass Pass = MakeScatterPass(G, bSmall);
			if (Pass.MaxDensity <= 0.0 || Lod > Pass.MaxLod)
			{
				continue;
			}
			const double Half = 0.5 * static_cast<double>(Pass.N);
			auto Clamp = [&Pass](int64_t X) { return X < 0 ? int64_t(0) : (X >= Pass.N ? Pass.N - 1 : X); };
			const int64_t I0 = Clamp(static_cast<int64_t>(std::floor((UMin + 1.0) * Half)));
			const int64_t I1 = Clamp(static_cast<int64_t>(std::floor((UMax + 1.0) * Half)));
			const int64_t J0 = Clamp(static_cast<int64_t>(std::floor((VMin + 1.0) * Half)));
			const int64_t J1 = Clamp(static_cast<int64_t>(std::floor((VMax + 1.0) * Half)));
			// The sample caches never evict (they stop caching when full), so a coarse chunk walked
			// row by row would overflow them and pay full price for every sample (a 1 km chunk took
			// 4 s). Walk 16x16-cell tiles and start each tile with fresh caches (an O(1) reset).
			constexpr int64_t Tile = 16;
			for (int64_t TJ = J0; TJ <= J1; TJ += Tile)
			{
				for (int64_t TI = I0; TI <= I1; TI += Tile)
				{
					Lease.Get()->Reset(G.CacheId());
					const int64_t JEnd = TJ + Tile - 1 < J1 ? TJ + Tile - 1 : J1;
					const int64_t IEnd = TI + Tile - 1 < I1 ? TI + Tile - 1 : I1;
					for (int64_t J = TJ; J <= JEnd; ++J)
					{
						for (int64_t I = TI; I <= IEnd; ++I)
						{
							ScatterCell(G, Catalog, Pass, Face, I, J, Lod, Out, Lease.Get(), Edges);
						}
					}
				}
			}
		}
	}

	/**
	 * A good place to start on foot: dry land, gentle slope, mild climate, among vegetation, with
	 * a bonus near lakes and coasts. Scans a fixed Fibonacci set, so it is deterministic per world.
	 * Returns false for worlds without ground.
	 */
	inline bool FindSpawnDirection(const PlanetGenerator& G, DVec3& OutDir, int32_t Candidates = 6000)
	{
		const PlanetArchetype& A = G.Archetype();
		if (A.Kind != WorldKind::Rocky || A.Biomes.empty())
		{
			return false;
		}
		const TerrainMapDef& MapDef = A.Terrain.Map;
		if (G.GetMap() && (MapDef.StartLatitude != 0.0 || MapDef.StartLongitude != 0.0))
		{
			constexpr double Rad = 3.14159265358979323846 / 180.0;
			const double Lat = MapDef.StartLatitude * Rad, Lon = MapDef.StartLongitude * Rad;
			const DVec3 D{std::cos(Lat) * std::cos(Lon), std::cos(Lat) * std::sin(Lon), -std::sin(Lat)};
			const SurfaceInfo S = G.QuerySurface(D, 0);
			if (!S.bUnderwater && S.Slope < 0.35)
			{
				OutDir = D;
				return true;
			}
		}
		constexpr double GoldenAngle = 2.399963229728653; // pi (3 - sqrt 5)
		double Best = -1e300;
		bool bFound = false;
		for (int32_t I = 0; I < Candidates; ++I)
		{
			const double Z = 1.0 - (2.0 * I + 1.0) / Candidates;
			const double Rr = std::sqrt(1.0 - Z * Z);
			const double Phi = GoldenAngle * I;
			const DVec3 D{Rr * std::cos(Phi), Rr * std::sin(Phi), Z};
			const SurfaceInfo S = G.QuerySurface(D, 4);
			if (S.bUnderwater || S.Height < 2.0 || S.Biome < 0 || S.Slope > 0.25)
			{
				continue;
			}
			if (G.NumRuinLayers() > 0 && G.RuinClearance(D * (G.GetRadius() + S.Height + 1.0)) < 3.0)
			{
				continue; // never start inside a wall
			}
			double Life = 0.0;
			for (const VegetationEntry& V : A.Biomes[static_cast<size_t>(S.Biome)].Vegetation)
			{
				Life += V.Kind == VegetationKind::Tree ? 4.0 * V.DensityPer100m2 : 0.02 * V.DensityPer100m2;
			}
			const double Mild = (S.TemperatureC - 17.0) / 8.0;
			double Score = (Life > 12.0 ? 12.0 : Life) - Mild * Mild * 4.0 - S.Slope * 20.0 - S.Height * 0.002;
			if (S.LakeT < 2.5)
			{
				Score += 6.0; // near a lake
			}
			else if (S.Continentalness < 0.05)
			{
				Score += 2.0; // near a coast
			}
			if (Score > Best)
			{
				Best = Score;
				OutDir = D;
				bFound = true;
			}
		}
		return bFound;
	}

	/**
	 * A place to stand on a gas giant: the flat top of a floating island near a direction, the highest of the
	 * first few found (the higher in the clouds, the more light). OutGround is on the surface, frame-local metres.
	 * False on worlds with ground, and where there is no island within the search (about 2 degrees).
	 */
	inline bool FindIsland(const PlanetGenerator& G, const DVec3& Near, DVec3& OutGround)
	{
		const PlanetArchetype& A = G.Archetype();
		if (A.Kind != WorldKind::GasGiant)
		{
			return false;
		}
		const GasWorldDef& Gw = A.Gas;
		const double Top = G.GetRadius() + Gw.IslandAltitudeMax + Gw.IslandRadiusMax + Gw.IslandNoiseAmount;
		const double Bottom = G.GetRadius() + Gw.IslandAltitudeMin;
		// Down along D to the first solid ground; the sampled distance is a lower bound, so it can stride.
		auto Drop = [&](const DVec3& D, double& OutR)
		{
			for (double R = Top; R > Bottom;)
			{
				const double Distance = G.Sample(D * R, 0).Distance;
				if (Distance < 0.05)
				{
					OutR = R;
					return true;
				}
				R -= 0.8 * Distance + 0.02;
			}
			return false;
		};
		const DVec3 Axis = Near.Normalized();
		const DVec3 East = Cross(std::fabs(Axis.Z) < 0.9 ? DVec3{0, 0, 1} : DVec3{1, 0, 0}, Axis).Normalized();
		const DVec3 North = Cross(Axis, East);
		constexpr double GoldenAngle = 2.399963229728653;
		constexpr int32_t Tries = 1500, Enough = 6;
		constexpr double Beside = 40.0, Uneven = 12.0; // m
		const double Spacing = 1.2 * Gw.IslandRadiusMin / G.GetRadius() * 2.0;
		double BestR = 0.0;
		int32_t Found = 0;
		for (int32_t I = 0; I < Tries && Found < Enough; ++I)
		{
			const double Angle = Spacing * std::sqrt(static_cast<double>(I));
			const DVec3 Side = East * std::cos(GoldenAngle * I) + North * std::sin(GoldenAngle * I);
			const DVec3 D = (Axis + Side * Angle).Normalized();
			double R = 0.0;
			if (!Drop(D, R))
			{
				continue;
			}
			bool bFlat = true;
			for (int32_t K = 0; K < 4 && bFlat; ++K)
			{
				const DVec3 Step = (K < 2 ? East : North) * ((K % 2 ? -Beside : Beside) / R);
				double Rk = 0.0;
				bFlat = Drop((D + Step).Normalized(), Rk) && std::fabs(Rk - R) < Uneven;
			}
			if (!bFlat)
			{
				continue; // on its rim
			}
			++Found;
			if (R > BestR)
			{
				BestR = R;
				OutGround = D * R;
			}
		}
		return Found > 0;
	}
} // namespace AV::PlanetGen
