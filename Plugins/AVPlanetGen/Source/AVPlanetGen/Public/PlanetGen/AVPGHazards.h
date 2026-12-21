// Copyright AetherVoxel. All rights reserved.
//
// AVPGHazards.h — turns an archetype's HazardProfile and a built planet into AVCore's
// AV::Hazard::BodyProfile: climate cycle, hazard list, air column, and the eruption vents, which
// are exactly the sites of the archetype's volcano landmark layer (so every eruption comes out of
// a cone the terrain really has). Pure C++, tested in Tools/PlanetGenTests.

#pragma once

#include "AVPGGenerator.h"
#include "Pure/AVHazards.h"

#include <vector>

namespace AV::PlanetGen
{
	inline Hazard::BodyProfile MakeHazardProfile(const PlanetGenerator& G)
	{
		const PlanetArchetype& A = G.Archetype();
		Hazard::BodyProfile B;
		B.Seed = Mix64(G.GetSeed() ^ 0x4A2A2Dull);
		B.Radius = G.GetRadius();
		B.bHasAtmosphere = A.Atmosphere.SeaLevelDensity > 0.0;
		B.AirColumnMass = B.bHasAtmosphere && A.SurfaceGravity > 0.0 ? A.Atmosphere.SeaLevelPressure / A.SurfaceGravity : 0.0;
		if (A.Kind == WorldKind::GasGiant)
		{
			B.AirColumnMass = 1.0e6; // nothing gets through a gas giant's envelope
		}
		B.ClimateClass = A.HazardProfile.ClimateClass;
		B.Cycle = A.HazardProfile.Cycle;
		B.Hazards = A.HazardProfile.Hazards;
		const int32_t Layer = A.HazardProfile.VentLandmarkLayer;
		if (Layer >= 0 && static_cast<size_t>(Layer) < A.Landmarks.size() && A.Landmarks[static_cast<size_t>(Layer)].Kind == LandmarkKind::Volcano)
		{
			std::vector<LandmarkHit> Hits;
			G.EnumerateLandmarks(static_cast<size_t>(Layer), Hits);
			B.Vents.reserve(Hits.size());
			for (const LandmarkHit& H : Hits)
			{
				Hazard::Vent V;
				V.Dir = H.Center.Normalized();
				V.ConeRadius = H.Radius;
				V.ConeHeight = H.Height;
				B.Vents.push_back(V);
			}
		}
		return B;
	}
} // namespace AV::PlanetGen
