// Copyright AetherVoxel. All rights reserved.
//
// AVSeaSpecies.h — the species library: how each animal and reef plant looks, how big it is and how
// it behaves. Where and how many live on a world is planet data (FAVSeaLifeEntry and the biome
// vegetation lists), matched to this library by name.

#pragma once

#include "Pure/AVAnimalMesh.h"
#include "Pure/AVReefMesh.h"

#include <string>

namespace AV::Life
{
	enum class Body : uint8_t { Fish, Manta, Turtle, Jelly };

	/** How the material moves the mesh. */
	enum class Motion : uint8_t { Undulate = 0, Wings = 1, Flippers = 2, Pulse = 3 };

	/** How a group behaves. */
	enum class Habit : uint8_t
	{
		School,   // tight, aligned, travelling (sardine, tuna)
		Mill,     // slow turning ring (barracuda, jacks)
		Shoal,    // loose cloud hovering over its reef (anthias, sergeants)
		Loner,    // one to a few, browsing from spot to spot
		Shark,    // patrols, investigates divers, dashes into schools
		Glider,   // big and calm: manta, turtle, whale shark
		Drifter,  // jellyfish
	};

	struct Species
	{
		const char* Name = "";
		Body BodyKind = Body::Fish;
		Motion MotionKind = Motion::Undulate;
		Habit HabitKind = Habit::School;
		FishShape Shape;
		float Length = 0.2f;      // m, adult body length (span for rays, bell for jellies)
		float LengthVar = 0.15f;  // +- fraction
		float Cruise = 0.5f;      // m/s
		float Burst = 2.5f;       // m/s, fleeing or hunting
		float Turn = 4.0f;        // rad/s at cruise
		float Spacing = 1.6f;     // distance to neighbours, body lengths
		float BeatPerLength = 1.6f; // tail beats per body length swum
		float BeatAmp = 0.09f;    // tail half-amplitude, body lengths
		float Roam = 15.0f;       // m, how far the group wanders from home
		float MinAbove = 0.6f;    // m kept above the bed
		float MaxAbove = 4.0f;    // m above the bed it likes to stay under (big = open water)
		bool bPredator = false;
		float Shine = 0.0f;       // silver flank
		float Gills = 0.0f;       // shark gill slits
	};

	namespace Detail
	{
		inline FishShape Oval(float Deep, float Wide) // deep, flat-sided reef fish
		{
			FishShape F;
			F.Outline = {{0.0f, 0.018f, 0.024f, 0.012f}, {0.035f, 0.06f * Deep, 0.062f * Deep, 0.034f * Wide}, {0.1f, 0.115f * Deep, 0.105f * Deep, 0.053f * Wide}, {0.2f, 0.17f * Deep, 0.15f * Deep, 0.067f * Wide}, {0.4f, 0.22f * Deep, 0.2f * Deep, 0.072f * Wide},
				{0.65f, 0.185f * Deep, 0.17f * Deep, 0.052f * Wide}, {0.86f, 0.075f * Deep, 0.07f * Deep, 0.024f * Wide}, {1.0f, 0.045f, 0.045f, 0.012f}};
			F.TailKind = Tail::Fan;
			F.DorsalA = 0.24f; F.DorsalB = 0.9f; F.DorsalH = 0.06f; F.DorsalPeak = 0.3f;
			F.AnalA = 0.52f; F.AnalB = 0.9f; F.AnalH = 0.055f;
			F.PectoralLen = 0.17f; F.PectoralChord = 0.075f; F.PectoralS = 0.29f; F.PectoralDrop = 0.1f;
			F.EyeS = 0.12f; F.EyeH = 0.35f; F.EyeR = 0.024f;
			F.TailHeight = 0.26f;
			return F;
		}
		inline FishShape Torpedo(float Deep, float Wide) // open-water swimmer
		{
			FishShape F;
			F.Outline = {{0.0f, 0.012f, 0.016f, 0.01f}, {0.05f, 0.046f * Deep, 0.053f * Deep, 0.036f * Wide}, {0.2f, 0.085f * Deep, 0.095f * Deep, 0.062f * Wide}, {0.42f, 0.105f * Deep, 0.115f * Deep, 0.072f * Wide},
				{0.68f, 0.075f * Deep, 0.08f * Deep, 0.05f * Wide}, {0.9f, 0.028f, 0.028f, 0.017f}, {1.0f, 0.02f, 0.02f, 0.011f}};
			F.DorsalA = 0.42f; F.DorsalB = 0.6f; F.DorsalH = 0.07f;
			F.AnalA = 0.68f; F.AnalB = 0.84f; F.AnalH = 0.04f;
			F.PectoralLen = 0.11f; F.PelvicLen = 0.05f;
			return F;
		}
		inline FishShape SharkBody(float Bulk)
		{
			FishShape F;
			F.Outline = {{0.0f, 0.008f, 0.01f, 0.014f}, {0.03f, 0.022f * Bulk, 0.018f * Bulk, 0.034f * Bulk}, {0.1f, 0.047f * Bulk, 0.04f * Bulk, 0.058f * Bulk}, {0.24f, 0.075f * Bulk, 0.069f * Bulk, 0.076f * Bulk},
				{0.42f, 0.09f * Bulk, 0.08f * Bulk, 0.08f * Bulk}, {0.62f, 0.066f * Bulk, 0.058f * Bulk, 0.056f * Bulk}, {0.82f, 0.034f, 0.03f, 0.026f}, {0.95f, 0.02f, 0.018f, 0.016f}, {1.0f, 0.02f, 0.018f, 0.012f}};
			F.BodyShare = 0.84f;
			F.bShark = true;
			F.TailKind = Tail::Shark;
			F.TailHeight = 0.27f; F.UpperLobe = 1.35f; F.TailFork = 0.62f;
			F.DorsalA = 0.4f; F.DorsalB = 0.52f; F.DorsalH = 0.11f;
			F.AnalH = 0.03f;
			F.PectoralS = 0.29f; F.PectoralLen = 0.19f; F.PectoralChord = 0.095f; F.PectoralDrop = 0.6f; F.PectoralSweep = 0.75f;
			F.PelvicLen = 0.065f;
			F.EyeS = 0.075f; F.EyeH = 0.28f; F.EyeR = 0.0075f;
			F.Back = {0.115f, 0.125f, 0.13f}; F.Belly = {0.72f, 0.73f, 0.72f}; F.Fin = {0.05f, 0.055f, 0.06f};
			F.ShadeAt = -0.12f; F.ShadeSoft = 0.22f;
			return F;
		}
	}

	inline const std::vector<Species>& SpeciesLibrary()
	{
		static const std::vector<Species> List = []
		{
			using namespace Detail;
			std::vector<Species> L;
			auto Add = [&L](const char* Name, Habit H, const FishShape& Shape, float Len, float Cruise, float Burst) -> Species&
			{
				Species S;
				S.Name = Name;
				S.HabitKind = H;
				S.Shape = Shape;
				S.Length = Len;
				S.Cruise = Cruise;
				S.Burst = Burst;
				L.push_back(S);
				return L.back();
			};

			// --- Warm reefs ---
			{
				FishShape F = Oval(0.92f, 1.0f);
				F.Paint = Pattern::Bars; F.Back = {0.72f, 0.62f, 0.12f}; F.Belly = {0.62f, 0.70f, 0.72f}; F.Accent = {0.015f, 0.018f, 0.025f}; F.Fin = {0.30f, 0.32f, 0.30f};
				F.ShadeAt = 0.45f; F.TailKind = Tail::Forked; F.TailFork = 0.6f;
				Species& S = Add("Sergeant Major", Habit::Shoal, F, 0.16f, 0.35f, 2.2f);
				S.Roam = 9.0f; S.MaxAbove = 4.0f; S.Spacing = 2.4f;
			}
			{
				FishShape F = Oval(0.95f, 0.85f);
				F.Paint = Pattern::Tang; F.Back = F.Belly = {0.02f, 0.12f, 0.62f}; F.Accent = {0.008f, 0.01f, 0.025f}; F.Fin = {0.80f, 0.62f, 0.03f};
				Species& S = Add("Blue Tang", Habit::Shoal, F, 0.24f, 0.45f, 2.6f);
				S.Roam = 14.0f; S.MaxAbove = 2.5f; S.Spacing = 2.2f;
			}
			{
				FishShape F = Oval(1.12f, 0.75f);
				F.Outline[0] = {0.0f, 0.012f, 0.03f, 0.01f}; F.Outline[1] = {0.07f, 0.03f, 0.05f, 0.024f}; F.Outline[2] = {0.13f, 0.1f, 0.11f, 0.04f};
				F.Back = {0.88f, 0.70f, 0.02f}; F.Belly = {0.90f, 0.76f, 0.05f}; F.Fin = {0.88f, 0.70f, 0.02f}; F.EyeS = 0.16f; F.EyeH = 0.5f;
				Species& S = Add("Yellow Tang", Habit::Shoal, F, 0.18f, 0.4f, 2.4f);
				S.Roam = 12.0f; S.MaxAbove = 2.0f; S.Spacing = 2.6f;
			}
			{
				FishShape F = Oval(1.2f, 0.7f);
				F.Outline[0] = {0.0f, 0.008f, 0.02f, 0.008f}; F.Outline[1] = {0.07f, 0.024f, 0.034f, 0.02f}; F.Outline[2] = {0.12f, 0.085f, 0.085f, 0.036f};
				F.Paint = Pattern::Butterfly; F.Back = {0.86f, 0.62f, 0.03f}; F.Accent = {0.01f, 0.01f, 0.012f}; F.Fin = {0.86f, 0.64f, 0.05f}; F.EyeS = 0.115f; F.EyeH = 0.2f; F.EyeR = 0.02f;
				Species& S = Add("Butterflyfish", Habit::Loner, F, 0.17f, 0.3f, 2.0f);
				S.Roam = 10.0f; S.MaxAbove = 1.2f; S.MinAbove = 0.3f; S.Spacing = 2.0f;
			}
			{
				FishShape F = Oval(0.72f, 1.35f);
				F.Paint = Pattern::Bands; F.Back = {0.86f, 0.22f, 0.015f}; F.Belly = {0.86f, 0.27f, 0.03f}; F.Fin = {0.84f, 0.24f, 0.02f}; F.Accent = {0.01f, 0.01f, 0.01f};
				Species& S = Add("Clownfish", Habit::Loner, F, 0.1f, 0.18f, 1.0f);
				S.Roam = 1.2f; S.MinAbove = 0.2f; S.MaxAbove = 0.7f; S.Spacing = 2.0f;
			}
			{
				FishShape F = Oval(0.8f, 1.1f);
				F.Paint = Pattern::Rainbow; F.Back = {0.03f, 0.36f, 0.38f}; F.Belly = {0.16f, 0.45f, 0.36f}; F.Accent = {0.55f, 0.18f, 0.30f}; F.Fin = {0.06f, 0.30f, 0.50f}; F.EyeR = 0.016f;
				Species& S = Add("Parrotfish", Habit::Loner, F, 0.45f, 0.5f, 3.0f);
				S.Roam = 22.0f; S.MaxAbove = 1.5f; S.MinAbove = 0.4f;
			}
			{
				FishShape F = Torpedo(1.15f, 1.0f);
				F.Back = {0.85f, 0.26f, 0.06f}; F.Belly = {0.88f, 0.45f, 0.26f}; F.Fin = {0.75f, 0.22f, 0.32f}; F.DorsalA = 0.28f; F.DorsalB = 0.8f; F.DorsalH = 0.07f; F.TailHeight = 0.24f; F.EyeR = 0.026f; F.EyeS = 0.1f;
				Species& S = Add("Anthias", Habit::Shoal, F, 0.09f, 0.3f, 1.8f);
				S.Roam = 4.0f; S.MaxAbove = 2.2f; S.MinAbove = 0.5f; S.Spacing = 2.6f;
			}
			{
				FishShape F = Oval(1.25f, 0.65f);
				F.Outline[0] = {0.0f, 0.008f, 0.02f, 0.008f}; F.Outline[1] = {0.075f, 0.026f, 0.034f, 0.02f}; F.Outline[2] = {0.13f, 0.095f, 0.08f, 0.036f};
				F.Paint = Pattern::Bars; F.Back = {0.82f, 0.80f, 0.62f}; F.Belly = {0.84f, 0.83f, 0.74f}; F.Accent = {0.012f, 0.012f, 0.015f}; F.Fin = {0.04f, 0.04f, 0.045f}; F.Filament = 0.55f;
				Species& S = Add("Moorish Idol", Habit::Loner, F, 0.2f, 0.35f, 2.0f);
				S.Roam = 14.0f; S.MaxAbove = 1.5f; S.Spacing = 1.8f;
			}

			// --- Open water ---
			{
				FishShape F = Torpedo(0.95f, 0.8f);
				F.Back = {0.03f, 0.10f, 0.16f}; F.Belly = {0.66f, 0.70f, 0.72f}; F.Fin = {0.22f, 0.26f, 0.28f}; F.ShadeAt = 0.4f; F.ShadeSoft = 0.18f; F.EyeR = 0.022f;
				Species& S = Add("Sardine", Habit::School, F, 0.18f, 0.9f, 3.2f);
				S.Shine = 0.85f; S.Roam = 28.0f; S.MaxAbove = 40.0f; S.MinAbove = 1.5f; S.Spacing = 1.5f;
			}
			{
				FishShape F = Torpedo(0.5f, 0.75f);
				F.Outline[0] = {0.0f, 0.006f, 0.012f, 0.006f}; F.Outline[1] = {0.1f, 0.026f, 0.03f, 0.022f};
				F.Paint = Pattern::Bars; F.Back = {0.12f, 0.16f, 0.17f}; F.Belly = {0.66f, 0.69f, 0.70f}; F.Accent = {0.09f, 0.12f, 0.13f}; F.Fin = {0.05f, 0.06f, 0.07f}; F.ShadeAt = 0.45f; F.TailHeight = 0.2f; F.EyeS = 0.17f; F.EyeR = 0.013f;
				F.DorsalA = 0.66f; F.DorsalB = 0.78f; F.DorsalH = 0.05f;
				Species& S = Add("Barracuda", Habit::Mill, F, 0.95f, 0.6f, 6.0f);
				S.Shine = 0.8f; S.Roam = 18.0f; S.MaxAbove = 14.0f; S.MinAbove = 2.5f; S.Spacing = 0.95f; S.Turn = 2.0f;
			}
			{
				FishShape F = Torpedo(1.3f, 0.95f);
				F.Back = {0.07f, 0.12f, 0.14f}; F.Belly = {0.68f, 0.71f, 0.72f}; F.Fin = {0.08f, 0.09f, 0.10f}; F.ShadeAt = 0.35f; F.TailHeight = 0.32f; F.TailFork = 0.8f;
				Species& S = Add("Jack", Habit::Mill, F, 0.6f, 0.8f, 5.0f);
				S.Shine = 0.8f; S.Roam = 20.0f; S.MaxAbove = 12.0f; S.MinAbove = 1.5f; S.Spacing = 1.2f; S.Turn = 2.6f;
			}
			{
				FishShape F = Torpedo(1.12f, 1.35f);
				F.Back = {0.015f, 0.035f, 0.09f}; F.Belly = {0.62f, 0.65f, 0.67f}; F.Fin = {0.70f, 0.55f, 0.06f}; F.ShadeAt = 0.2f; F.TailHeight = 0.34f; F.TailFork = 0.88f; F.DorsalH = 0.09f; F.PectoralLen = 0.17f; F.PectoralSweep = 1.1f; F.EyeR = 0.014f;
				Species& S = Add("Yellowfin Tuna", Habit::School, F, 1.5f, 2.2f, 9.0f);
				S.Shine = 0.6f; S.Roam = 45.0f; S.MaxAbove = 60.0f; S.MinAbove = 3.0f; S.Spacing = 1.6f; S.Turn = 1.3f; S.BeatPerLength = 1.2f; S.BeatAmp = 0.07f;
			}

			// --- Kelp and cold water ---
			{
				FishShape F = Oval(0.85f, 1.15f);
				F.Back = {0.82f, 0.18f, 0.01f}; F.Belly = {0.84f, 0.24f, 0.02f}; F.Fin = {0.80f, 0.20f, 0.02f}; F.EyeR = 0.02f;
				Species& S = Add("Garibaldi", Habit::Loner, F, 0.28f, 0.35f, 2.2f);
				S.Roam = 8.0f; S.MaxAbove = 3.0f; S.Spacing = 3.0f;
			}
			{
				FishShape F = Torpedo(1.25f, 1.25f);
				F.Paint = Pattern::Mottled; F.Back = {0.16f, 0.13f, 0.06f}; F.Belly = {0.50f, 0.47f, 0.34f}; F.Accent = {0.42f, 0.38f, 0.24f}; F.Fin = {0.24f, 0.19f, 0.09f}; F.DorsalA = 0.3f; F.DorsalB = 0.8f; F.DorsalH = 0.08f; F.TailKind = Tail::Fan; F.TailHeight = 0.2f;
				Species& S = Add("Kelp Bass", Habit::Loner, F, 0.42f, 0.4f, 3.2f);
				S.Roam = 14.0f; S.MaxAbove = 7.0f; S.Spacing = 2.4f;
			}
			{
				FishShape F = Torpedo(1.05f, 0.85f);
				F.Back = {0.05f, 0.12f, 0.13f}; F.Belly = {0.64f, 0.67f, 0.66f}; F.Fin = {0.25f, 0.28f, 0.27f}; F.ShadeAt = 0.3f; F.ShadeSoft = 0.2f; F.EyeR = 0.02f;
				Species& S = Add("Herring", Habit::School, F, 0.26f, 1.0f, 3.4f);
				S.Shine = 0.8f; S.Roam = 30.0f; S.MaxAbove = 40.0f; S.MinAbove = 1.5f; S.Spacing = 1.4f;
			}

			// --- Lakes ---
			{
				FishShape F = Torpedo(1.4f, 1.15f);
				F.Paint = Pattern::Bars; F.Back = {0.13f, 0.17f, 0.05f}; F.Belly = {0.62f, 0.60f, 0.38f}; F.Accent = {0.04f, 0.06f, 0.025f}; F.Fin = {0.62f, 0.16f, 0.03f}; F.ShadeAt = 0.1f; F.DorsalA = 0.3f; F.DorsalB = 0.72f; F.DorsalH = 0.1f; F.TailHeight = 0.2f;
				Species& S = Add("Perch", Habit::Shoal, F, 0.25f, 0.35f, 2.4f);
				S.Roam = 10.0f; S.MaxAbove = 2.5f; S.Spacing = 2.0f;
			}

			// --- Sharks and giants ---
			{
				FishShape F = SharkBody(1.0f);
				Species& S = Add("Reef Shark", Habit::Shark, F, 1.7f, 1.0f, 7.0f);
				S.Turn = 1.2f; S.Roam = 45.0f; S.MinAbove = 0.9f; S.MaxAbove = 5.0f; S.bPredator = true; S.Gills = 1.0f; S.BeatPerLength = 0.9f; S.BeatAmp = 0.1f; S.Spacing = 3.0f;
			}
			{
				FishShape F = SharkBody(0.95f);
				F.Hammer = 0.135f; F.DorsalH = 0.165f; F.Back = {0.17f, 0.155f, 0.125f}; F.UpperLobe = 1.6f; F.EyeR = 0.008f; F.PectoralLen = 0.14f;
				Species& S = Add("Hammerhead", Habit::Shark, F, 3.2f, 1.2f, 8.0f);
				S.Turn = 0.9f; S.Roam = 60.0f; S.MinAbove = 1.5f; S.MaxAbove = 12.0f; S.bPredator = true; S.Gills = 1.0f; S.BeatPerLength = 0.85f; S.BeatAmp = 0.1f; S.Spacing = 1.8f;
			}
			{
				FishShape F = SharkBody(1.35f);
				F.Back = {0.105f, 0.115f, 0.125f}; F.UpperLobe = 1.08f; F.TailHeight = 0.29f; F.ShadeAt = -0.08f; F.ShadeSoft = 0.1f; F.PectoralLen = 0.2f; F.EyeR = 0.0085f;
				Species& S = Add("Great White", Habit::Shark, F, 4.4f, 1.3f, 9.0f);
				S.Turn = 0.7f; S.Roam = 70.0f; S.MinAbove = 2.0f; S.MaxAbove = 14.0f; S.bPredator = true; S.Gills = 1.0f; S.BeatPerLength = 0.8f; S.BeatAmp = 0.085f; S.Spacing = 3.0f;
			}
			{
				FishShape F = SharkBody(1.08f);
				F.Outline[0] = {0.0f, 0.03f, 0.022f, 0.082f}; F.Outline[1] = {0.03f, 0.043f, 0.036f, 0.098f}; F.Outline[2] = {0.1f, 0.064f, 0.056f, 0.108f};
				F.Square = 0.85f; F.Paint = Pattern::Spots; F.Back = {0.05f, 0.075f, 0.09f}; F.Accent = {0.62f, 0.66f, 0.66f}; F.ShadeAt = -0.35f; F.EyeS = 0.05f; F.EyeH = 0.0f; F.EyeR = 0.005f; F.DorsalA = 0.48f; F.DorsalB = 0.6f; F.DorsalH = 0.085f;
				Species& S = Add("Whale Shark", Habit::Glider, F, 8.5f, 1.1f, 2.5f);
				S.Turn = 0.28f; S.Roam = 80.0f; S.MinAbove = 5.0f; S.MaxAbove = 60.0f; S.Gills = 1.0f; S.BeatPerLength = 0.7f; S.BeatAmp = 0.08f;
			}
			{
				Species& S = Add("Manta Ray", Habit::Glider, FishShape{}, 4.2f, 1.4f, 4.0f);
				S.BodyKind = Body::Manta; S.MotionKind = Motion::Wings; S.Turn = 0.6f; S.Roam = 60.0f; S.MinAbove = 2.5f; S.MaxAbove = 14.0f; S.BeatPerLength = 0.75f; S.BeatAmp = 0.2f; S.Spacing = 1.6f;
			}
			{
				Species& S = Add("Green Turtle", Habit::Glider, FishShape{}, 1.15f, 0.55f, 2.2f);
				S.BodyKind = Body::Turtle; S.MotionKind = Motion::Flippers; S.Turn = 0.8f; S.Roam = 35.0f; S.MinAbove = 0.8f; S.MaxAbove = 6.0f; S.BeatPerLength = 0.75f; S.BeatAmp = 0.22f; S.Spacing = 3.0f;
			}
			{
				Species& S = Add("Moon Jelly", Habit::Drifter, FishShape{}, 0.32f, 0.08f, 0.2f);
				S.BodyKind = Body::Jelly; S.MotionKind = Motion::Pulse; S.LengthVar = 0.4f; S.Turn = 0.4f; S.Roam = 12.0f; S.MinAbove = 2.0f; S.MaxAbove = 30.0f; S.Spacing = 5.0f;
			}
			return L;
		}();
		return List;
	}

	inline int32_t FindSpecies(const std::string& Name)
	{
		const std::vector<Species>& L = SpeciesLibrary();
		for (size_t I = 0; I < L.size(); ++I)
		{
			if (Name == L[I].Name)
			{
				return static_cast<int32_t>(I);
			}
		}
		return -1;
	}

	inline Mesh BuildSpecies(const Species& S, int32_t Lod)
	{
		switch (S.BodyKind)
		{
		case Body::Manta: return BuildManta(Lod);
		case Body::Turtle: return BuildTurtle(Lod);
		case Body::Jelly: return BuildJelly(Lod);
		case Body::Fish: break;
		}
		return BuildFish(S.Shape, Lod);
	}

	// --- Reef and kelp --------------------------------------------------------------------------

	/** One rooted type: its generator and the colour forms its variants cycle through. */
	struct ReefType
	{
		const char* Name = "";
		Mesh (*Build)(uint64_t Seed, int32_t Lod, const ReefColours& C) = nullptr;
		std::vector<ReefColours> Forms;
		float Sway = 0.0f;       // m the tips move in the surge
		bool bLeaf = false;      // two-sided, light shines through
		float CullDistance = 90.0f;
		bool bShadow = true;
	};

	inline const std::vector<ReefType>& ReefLibrary()
	{
		static const std::vector<ReefType> List = {
			{"Reef Head", &BuildHead, {{{0.42f, 0.27f, 0.11f}, {0.80f, 0.74f, 0.55f}}, {{0.16f, 0.16f, 0.46f}, {0.60f, 0.62f, 0.88f}}, {{0.36f, 0.42f, 0.14f}, {0.78f, 0.82f, 0.50f}}, {{0.50f, 0.22f, 0.26f}, {0.88f, 0.66f, 0.66f}}}, 0.05f, false, 130.0f, true},
			{"Coral Garden", &BuildGarden, {{{0.36f, 0.42f, 0.14f}, {0.78f, 0.82f, 0.50f}}, {{0.42f, 0.27f, 0.11f}, {0.80f, 0.74f, 0.55f}}, {{0.20f, 0.18f, 0.48f}, {0.62f, 0.62f, 0.90f}}, {{0.50f, 0.22f, 0.26f}, {0.88f, 0.66f, 0.66f}}}, 0.04f, false, 70.0f, true},
			{"Staghorn Coral", &BuildStaghorn, {{{0.42f, 0.27f, 0.11f}, {0.80f, 0.74f, 0.55f}}, {{0.16f, 0.16f, 0.46f}, {0.60f, 0.62f, 0.88f}}, {{0.36f, 0.42f, 0.14f}, {0.78f, 0.82f, 0.50f}}}, 0.0f, false, 80.0f, true},
			{"Table Coral", &BuildTable, {{{0.36f, 0.25f, 0.13f}, {0.72f, 0.64f, 0.46f}}, {{0.24f, 0.33f, 0.21f}, {0.62f, 0.72f, 0.50f}}, {{0.38f, 0.22f, 0.30f}, {0.78f, 0.60f, 0.72f}}}, 0.0f, false, 110.0f, true},
			{"Brain Coral", &BuildBrain, {{{0.30f, 0.24f, 0.08f}, {0.52f, 0.47f, 0.20f}}, {{0.13f, 0.27f, 0.13f}, {0.50f, 0.42f, 0.24f}}, {{0.30f, 0.20f, 0.14f}, {0.56f, 0.44f, 0.34f}}}, 0.0f, false, 90.0f, true},
			{"Plate Coral", &BuildPlates, {{{0.52f, 0.24f, 0.07f}, {0.84f, 0.62f, 0.34f}}, {{0.30f, 0.14f, 0.34f}, {0.70f, 0.52f, 0.76f}}, {{0.20f, 0.34f, 0.24f}, {0.56f, 0.72f, 0.54f}}}, 0.0f, false, 90.0f, true},
			{"Sea Fan", &BuildFan, {{{0.34f, 0.05f, 0.30f}, {0.58f, 0.18f, 0.54f}}, {{0.62f, 0.18f, 0.03f}, {0.84f, 0.38f, 0.10f}}, {{0.55f, 0.04f, 0.04f}, {0.78f, 0.16f, 0.12f}}}, 0.10f, false, 70.0f, true},
			{"Tube Sponge", &BuildSponge, {{{0.70f, 0.50f, 0.05f}, {0.88f, 0.72f, 0.20f}}, {{0.36f, 0.18f, 0.46f}, {0.58f, 0.36f, 0.68f}}, {{0.08f, 0.32f, 0.46f}, {0.24f, 0.56f, 0.68f}}}, 0.02f, false, 70.0f, true},
			{"Anemone", &BuildAnemone, {{{0.34f, 0.30f, 0.14f}, {0.62f, 0.42f, 0.70f}}, {{0.16f, 0.36f, 0.20f}, {0.62f, 0.80f, 0.52f}}, {{0.56f, 0.32f, 0.24f}, {0.88f, 0.70f, 0.62f}}}, 0.07f, false, 45.0f, false},
			{"Giant Kelp", &BuildKelp, {{{0.17f, 0.13f, 0.025f}, {0.42f, 0.34f, 0.07f}}, {{0.13f, 0.12f, 0.025f}, {0.34f, 0.32f, 0.08f}}, {{0.20f, 0.12f, 0.02f}, {0.46f, 0.32f, 0.06f}}}, 1.3f, true, 160.0f, true},
			{"Seagrass", &BuildSeagrass, {{{0.07f, 0.17f, 0.03f}, {0.20f, 0.38f, 0.08f}}, {{0.09f, 0.18f, 0.03f}, {0.26f, 0.38f, 0.09f}}}, 0.16f, true, 60.0f, false},
		};
		return List;
	}

	inline int32_t FindReefType(const std::string& Name)
	{
		const std::vector<ReefType>& L = ReefLibrary();
		for (size_t I = 0; I < L.size(); ++I)
		{
			if (Name == L[I].Name)
			{
				return static_cast<int32_t>(I);
			}
		}
		return -1;
	}
} // namespace AV::Life
