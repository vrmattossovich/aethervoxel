// Copyright AetherVoxel. All rights reserved.
//
// AVVapour.h — what the mist and spray of a valley need besides their shader (Tools/Editor/av_vapour_hlsl.py):
// the sun that reaches them over the mountains, its colour after its way through the air, noise, and a box to draw.
//
// Shadow: thin air is lit from far away, so what counts is the angle at which the land stands against the sky in the
// sun's direction. That is asked once for a place and holds while the sun's azimuth does; the sun's height is compared
// with it as often as one likes.
//
// Metres, radians where not said otherwise. Pure C++17, no Unreal types.

#pragma once

#include "Pure/AVMath.h"

#include <cmath>
#include <cstdint>
#include <vector>

namespace AV::Render::Vapour
{
	constexpr int ShadeCells = 12;     // across the mist's box
	constexpr double BoxRadii = 1.5;   // half the box's side, in lake radii
	constexpr double MistTop = 30.0;   // m
	constexpr int NoiseCells = 256;

	/**
	 * Tangent of the angle at which land stands over At in the level direction Way. HeightAt(P) = m of the ground above the
	 * mean radius under the frame-local point P. The planet's curvature is in it.
	 */
	template <typename F>
	double Horizon(const DVec3& At, const DVec3& Way, double MeanRadius, F&& HeightAt)
	{
		const DVec3 Up = At.Normalized();
		double Highest = -0.02, Far = 6.0;
		while (Far < 9000.0)
		{
			const DVec3 P = At + Way * Far;
			const DVec3 Ground = P.Normalized() * (MeanRadius + HeightAt(P));
			const double Tan = Dot(Ground - At, Up) / Far;
			Highest = Tan > Highest ? Tan : Highest;
			Far *= 1.28;
		}
		return Highest;
	}

	/** Share of the sun's disc and its glow that stands clear of a horizon: soft, for steps in the horizon are coarse. */
	inline double SunOver(double SunTan, double HorizonTan)
	{
		double X = (SunTan - HorizonTan + 0.012) / 0.05;
		X = X < 0.0 ? 0.0 : (X > 1.0 ? 1.0 : X);
		return X * X * (3.0 - 2.0 * X);
	}

	/** Sunlight left after the air, per colour. SinElevation of the sun; Density: of the air against the Earth's. */
	inline DVec3 SunThroughAir(double SinElevation, double Density)
	{
		const double Deg = std::asin(SinElevation < -1.0 ? -1.0 : (SinElevation > 1.0 ? 1.0 : SinElevation)) * 57.29577951308232;
		if (Deg < -1.0)
		{
			return {0.0, 0.0, 0.0};
		}
		const double E = Deg > 0.0 ? Deg : 0.0;
		// Air masses (Kasten and Young, 1989).
		const double Mass = Density / (std::sin(E / 57.29577951308232) + 0.50572 * std::pow(E + 6.07995, -1.6364));
		const double Set = Deg < 0.0 ? 1.0 + Deg : 1.0;
		return {Set * std::exp(-0.065 * Mass), Set * std::exp(-0.125 * Mass), Set * std::exp(-0.265 * Mass)};
	}

	/** Noise for one tap in three dimensions: two bytes per cell, the second is the first moved by (37, 17). */
	inline std::vector<uint8_t> NoiseBytes()
	{
		constexpr int N = NoiseCells;
		std::vector<uint8_t> One(size_t(N) * N), Out(size_t(N) * N * 2);
		uint32_t H = 0x9E3779B9u;
		for (uint8_t& B : One)
		{
			H ^= H << 13;
			H ^= H >> 17;
			H ^= H << 5;
			B = static_cast<uint8_t>(H >> 24);
		}
		for (int Y = 0; Y < N; ++Y)
		{
			for (int X = 0; X < N; ++X)
			{
				const size_t I = size_t(Y) * N + size_t(X);
				Out[2 * I] = One[I];
				Out[2 * I + 1] = One[size_t((Y + 17) % N) * N + size_t((X + 37) % N)];
			}
		}
		return Out;
	}

	/** Reach of the spray of a fall: away from the rock, to each side, up. */
	inline DVec3 SprayReach(double Drop, double HalfWidth)
	{
		const double D = Drop < 120.0 ? Drop : 120.0;
		return {HalfWidth + 5.0 + 0.32 * D, HalfWidth + 4.0 + 0.24 * D, 4.0 + 0.40 * D};
	}

	struct Box
	{
		std::vector<DVec3> Corners;     // local metres
		std::vector<int32_t> Triangles; // seen from inside (Unreal: clockwise is the front), so it also shows around the camera
	};

	inline Box InsideOf(const DVec3& Lo, const DVec3& Hi)
	{
		Box B;
		for (int I = 0; I < 8; ++I)
		{
			B.Corners.push_back({I & 1 ? Hi.X : Lo.X, I & 2 ? Hi.Y : Lo.Y, I & 4 ? Hi.Z : Lo.Z});
		}
		const int32_t Sides[6][4] = {{0, 2, 6, 4}, {1, 5, 7, 3}, {0, 4, 5, 1}, {2, 3, 7, 6}, {0, 1, 3, 2}, {4, 6, 7, 5}};
		for (const auto& S : Sides)
		{
			for (const int K : {0, 2, 1, 0, 3, 2}) B.Triangles.push_back(S[K]);
		}
		// Whatever the order above, face inwards.
		const DVec3 Middle = (Lo + Hi) * 0.5;
		for (size_t T = 0; T < B.Triangles.size(); T += 3)
		{
			const DVec3 A = B.Corners[size_t(B.Triangles[T])];
			const DVec3 Front = Cross(B.Corners[size_t(B.Triangles[T + 2])] - A, B.Corners[size_t(B.Triangles[T + 1])] - A);
			if (Dot(Front, Middle - A) < 0.0)
			{
				const int32_t Swap = B.Triangles[T + 1];
				B.Triangles[T + 1] = B.Triangles[T + 2];
				B.Triangles[T + 2] = Swap;
			}
		}
		return B;
	}
} // namespace AV::Render::Vapour
