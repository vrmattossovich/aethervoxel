// Copyright AetherVoxel. All rights reserved.
//
// AVPGPointsOfInterest.h — ruin sites and large natural landmarks as map / HUD points of interest.
// Pure C++ (tested by Tools/PlanetGenTests); UAVPlanetDensitySource converts the result to
// AVCore's FAVPointOfInterest for IAVPointsOfInterest.

#pragma once

#include "AVPGGenerator.h"

#include <algorithm>
#include <string>
#include <vector>

namespace AV::PlanetGen
{
	/** Same order as AVCore's EAVPointOfInterestKind (converted by static_cast). */
	enum class PoiKind : uint8_t
	{
		Ruin,
		Monolith,
		StoneCircle,
		Tower,
		Temple,
		Arch,
		Crater,
		Mesa,
		Spire,
		Volcano,
		Valley,
	};

	struct PointOfInterest
	{
		uint64_t Id = 0;
		std::string Name;
		PoiKind Kind = PoiKind::Ruin;
		std::string Layer;
		DVec3 Location; // ground at the centre, frame-local metres
		DVec3 Up;
		double Radius = 0.0;
		double Height = 0.0;
		bool bNatural = false;
		double Distance = 0.0; // straight-line metres from the query point
	};

	/** Natural landmark layers smaller than this cell size are clutter, not places (micro craters, hoodoos). */
	constexpr double PoiMinLandmarkCell = 4000.0;

	inline PoiKind PoiKindOf(RuinCategory C)
	{
		switch (C)
		{
		case RuinCategory::Ruin: return PoiKind::Ruin;
		case RuinCategory::Monolith: return PoiKind::Monolith;
		case RuinCategory::StoneCircle: return PoiKind::StoneCircle;
		case RuinCategory::Tower: return PoiKind::Tower;
		case RuinCategory::Temple: return PoiKind::Temple;
		case RuinCategory::Arch: return PoiKind::Arch;
		}
		return PoiKind::Ruin;
	}

	/** Points of interest within SearchRadius metres of P, nearest first. Appends to Out. */
	inline void PointsOfInterestNear(const PlanetGenerator& G, const DVec3& P, double SearchRadius, bool bIncludeNatural, std::vector<PointOfInterest>& Out)
	{
		const size_t First = Out.size();
		const PlanetArchetype& A = G.Archetype();
		const double R = G.GetRadius();

		std::vector<RuinSite> Sites;
		G.RuinsNear(P, SearchRadius, Sites);
		for (const RuinSite& S : Sites)
		{
			const RuinBlueprint& Bp = RuinLibrary()[static_cast<size_t>(S.Blueprint)];
			PointOfInterest Poi;
			Poi.Id = S.Hash;
			Poi.Name = G.RuinSiteName(S);
			Poi.Kind = PoiKindOf(Bp.Category);
			Poi.Layer = A.Ruins[static_cast<size_t>(S.Layer)].Name;
			Poi.Location = G.RuinSiteGroundPoint(S);
			Poi.Up = S.Up;
			Poi.Radius = Bp.FootprintRadius * S.Scale;
			Poi.Height = Bp.Height * S.Scale - S.Burial;
			Poi.Distance = (Poi.Location - P).Length();
			Out.push_back(Poi);
		}

		if (bIncludeNatural)
		{
			std::vector<PlanetGenerator::LandmarkPoi> Marks;
			G.LandmarksNear(P, SearchRadius, PoiMinLandmarkCell, Marks);
			for (const PlanetGenerator::LandmarkPoi& M : Marks)
			{
				const LandmarkLayer& L = A.Landmarks[static_cast<size_t>(M.Layer)];
				const DVec3 Up = M.Hit.Center / R;
				PointOfInterest Poi;
				Poi.Id = M.Hit.Hash;
				Poi.bNatural = true;
				Poi.Layer = L.Name;
				Poi.Up = Up;
				Poi.Radius = M.Hit.Radius;
				switch (L.Kind)
				{
				case LandmarkKind::Crater:
					Poi.Kind = PoiKind::Crater;
					Poi.Name = FormatRuinName("% Crater", M.Hit.Hash);
					Poi.Height = -M.Hit.Radius * L.DepthRatio;
					break;
				case LandmarkKind::Mesa:
					Poi.Kind = PoiKind::Mesa;
					Poi.Name = FormatRuinName("% Mesa", M.Hit.Hash);
					Poi.Height = M.Hit.Height;
					break;
				case LandmarkKind::Spire:
					Poi.Kind = PoiKind::Spire;
					Poi.Name = FormatRuinName("% Spire", M.Hit.Hash);
					Poi.Height = M.Hit.Height;
					break;
				case LandmarkKind::Volcano:
					Poi.Kind = PoiKind::Volcano;
					Poi.Name = FormatRuinName(L.Name == "Cryovolcanoes" ? "Mount % (cryovolcano)" : "Mount %", M.Hit.Hash);
					Poi.Height = M.Hit.Height;
					break;
				}
				Poi.Location = Up * (R + G.QuerySurface(Up, 4).Height);
				Poi.Distance = (Poi.Location - P).Length();
				Out.push_back(Poi);
			}
		}

		if (bIncludeNatural && P.LengthSquared() > 1.0)
		{
			G.VisitValleys(P.Normalized() * R, SearchRadius, [&](const ValleySite& V)
			{
				PointOfInterest Poi;
				Poi.Id = V.Id;
				Poi.bNatural = true;
				Poi.Kind = PoiKind::Valley;
				Poi.Layer = "Alpine valleys";
				Poi.Name = FormatRuinName("% Valley", V.Id);
				Poi.Up = V.Centre / R;
				Poi.Radius = V.LakeRadius;
				Poi.Height = V.Walls;
				Poi.Location = Poi.Up * (R + V.Level);
				Poi.Distance = (Poi.Location - P).Length();
				Out.push_back(Poi);
				return true;
			});
		}

		std::sort(Out.begin() + static_cast<std::ptrdiff_t>(First), Out.end(), [](const PointOfInterest& X, const PointOfInterest& Y)
		{
			return X.Distance != Y.Distance ? X.Distance < Y.Distance : X.Id < Y.Id;
		});
	}
} // namespace AV::PlanetGen
