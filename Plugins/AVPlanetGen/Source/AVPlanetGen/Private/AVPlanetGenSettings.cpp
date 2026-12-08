// Copyright AetherVoxel. All rights reserved.

#include "AVPlanetGenSettings.h"
#include "PlanetGen/AVPGPresets.h"

UAVPlanetGenSettings::UAVPlanetGenSettings()
{
	// Defaults match the WS0 test system (AVCore Stubs): same body ids, seeds and radii.
	FAVPlanetBinding Home;
	Home.BodyId = TEXT("HomePlanet");
	Home.FallbackPreset = EAVPlanetPreset::TemperateHome;
	Home.Seed = static_cast<int64>(AV::PlanetGen::Presets::HomePlanetSeed);
	Home.RadiusOverride = 500000.0;
	Planets.Add(Home);

	FAVPlanetBinding Moon;
	Moon.BodyId = TEXT("Moon");
	Moon.FallbackPreset = EAVPlanetPreset::AirlessMoon;
	Moon.Seed = static_cast<int64>(AV::PlanetGen::Presets::MoonSeed);
	Moon.RadiusOverride = 150000.0;
	Planets.Add(Moon);

	// The outer worlds of the AVOrbital star system (reached by cruise drive).
	FAVPlanetBinding Dune;
	Dune.BodyId = TEXT("DuneWorld");
	Dune.FallbackPreset = EAVPlanetPreset::DuneWorld;
	Dune.Seed = static_cast<int64>(AV::PlanetGen::Presets::DuneWorldSeed);
	Dune.RadiusOverride = 620000.0;
	Planets.Add(Dune);

	FAVPlanetBinding Giant;
	Giant.BodyId = TEXT("CloudGiant");
	Giant.FallbackPreset = EAVPlanetPreset::CloudGiant;
	Giant.Seed = static_cast<int64>(AV::PlanetGen::Presets::CloudGiantSeed);
	Giant.RadiusOverride = 2400000.0;
	Planets.Add(Giant);
}
