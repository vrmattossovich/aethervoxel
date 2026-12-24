// Copyright AetherVoxel. All rights reserved.
//
// AVTrunk.h — how thick a tree's trunk is, measured from its mesh.
//
// Scanned and pack trees often come without a collision shape, so a player runs through them. AVRender
// then stands an upright cylinder in the trunk's place. Its radius comes from the vertices a little
// above the ground, which may also hold low branches, ferns and roots. Pure C++17, no Unreal types.

#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace AV::Render::Trunk
{
	struct Point
	{
		float X, Y, Z;
	};

	struct Shape
	{
		float X = 0.0f, Y = 0.0f; // of the trunk's axis at the bottom
		float Radius = 0.0f;
		bool bMeasured = false;   // false: from the tree's height alone
	};

	/** The slice of the trunk that is measured, as fractions of the height: about 0.6 to 1.8 m on a 20 m tree. */
	constexpr float BandLow = 0.03f, BandHigh = 0.09f;

	/** A forest tree's trunk is about a fortieth of its height across. */
	inline float RadiusFromHeight(float Height)
	{
		return 0.012f * std::max(Height, 0.0f);
	}

	/** Band: the mesh's vertices between BandLow and BandHigh; the mesh stands on Z = 0. Any unit. */
	inline Shape Measure(const std::vector<Point>& Band, float Height)
	{
		Shape Out;
		const float Guess = RadiusFromHeight(Height);
		Out.Radius = Guess;
		if (Band.size() < 12 || Guess <= 0.0f)
		{
			return Out;
		}
		// The axis: the middle of what is near the pivot, where trees are rooted.
		std::vector<float> Xs, Ys, Away;
		for (const Point& P : Band)
		{
			if (std::hypot(P.X, P.Y) < 6.0f * Guess)
			{
				Xs.push_back(P.X);
				Ys.push_back(P.Y);
			}
		}
		if (Xs.size() < 12)
		{
			return Out;
		}
		auto Middle = [](std::vector<float>& V)
		{
			std::nth_element(V.begin(), V.begin() + static_cast<std::ptrdiff_t>(V.size() / 2), V.end());
			return V[V.size() / 2];
		};
		const float Cx = Middle(Xs), Cy = Middle(Ys);
		for (const Point& P : Band)
		{
			const float D = std::hypot(P.X - Cx, P.Y - Cy);
			if (D < 3.0f * Guess)
			{
				Away.push_back(D);
			}
		}
		if (Away.size() < 12)
		{
			return Out;
		}
		// Bark is all at about one distance; leaves around it are farther out, so take a low rank.
		const std::ptrdiff_t Rank = static_cast<std::ptrdiff_t>(Away.size()) * 3 / 10;
		std::nth_element(Away.begin(), Away.begin() + Rank, Away.end());
		Out.X = Cx;
		Out.Y = Cy;
		Out.Radius = std::clamp(Away[static_cast<std::size_t>(Rank)], 0.5f * Guess, 3.0f * Guess);
		Out.bMeasured = true;
		return Out;
	}
}
