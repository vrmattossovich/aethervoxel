// Copyright AetherVoxel. All rights reserved.
//
// AVInlandWater.h — which water at sea level is open sea and which is a pond, in pure C++ (no Unreal).
//
// The ocean is one sphere at sea level, drawn wherever the ground lies lower. Hollows and caves on
// a continent dip under it too: ponds with no way to the sea. Only the shape of the coast tells them
// apart, so this maps the water around a point on a grid, floods the connected bodies and calls the
// large ones open sea. The result is a small picture of "how inland" the water is (0 sea, 1 pond,
// a large lake in between: the bigger, the clearer)
// that the water material and the underwater view both read.

#pragma once

#include "Pure/AVMath.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace AV::Water
{
	struct InlandParams
	{
		DVec3 Centre{0, 0, 1};     // unit direction of the map's middle
		double Radius = 1.0;       // sea level, metres from the body's centre
		double HalfExtent = 24000; // metres from the middle to an edge, in the tangent plane
		int32_t N = 192;           // cells per side
		double OpenAreaM2 = 30.0e6;// connected water from this size on is open sea
		double PondAreaM2 = 1.0e6; // up to this size a pond is as brown as they get
		double LakeAreaM2 = 5.0e6; // from this size on a lake has LargeLakeShare
		double LargeLakeShare = 0.35; // less humus for its volume: clear green-blue
		double CoastM = 500.0;     // sea water reaches this far past the open sea's last cell, then fades over as much again
	};

	/** Row-major N x N, cell centres; X along AxisX, Y along AxisY (both unit, tangent at the middle). */
	struct InlandMap
	{
		DVec3 Up{0, 0, 1}, AxisX{1, 0, 0}, AxisY{0, 1, 0};
		double Radius = 1.0, HalfExtent = 0.0;
		int32_t N = 0;
		std::vector<uint8_t> Inland; // 0 = open sea, 255 = pond, large lakes in between

		bool IsValid() const { return N > 1 && Inland.size() == static_cast<size_t>(N) * static_cast<size_t>(N); }

		size_t CellIndex(int32_t I, int32_t J) const { return static_cast<size_t>(J) * static_cast<size_t>(N) + static_cast<size_t>(I); }

		/** Unit direction of a cell's centre: the point of the sphere straight below it on the plane. */
		DVec3 Direction(int32_t I, int32_t J) const
		{
			const double Cell = 2.0 * HalfExtent / N;
			const double X = (I + 0.5) * Cell - HalfExtent, Y = (J + 0.5) * Cell - HalfExtent;
			const double Z = std::sqrt(std::max(Radius * Radius - X * X - Y * Y, 0.0));
			return (AxisX * X + AxisY * Y + Up * Z).Normalized();
		}

		/** 0..1 at a frame-local point, bilinear as the texture is read; 0 off the map. */
		double Sample(const DVec3& P) const
		{
			if (!IsValid() || Dot(P, Up) <= 0.0)
			{
				return 0.0;
			}
			const double U = Dot(P, AxisX) / (2.0 * HalfExtent) + 0.5, V = Dot(P, AxisY) / (2.0 * HalfExtent) + 0.5;
			if (!(U >= 0.0 && U <= 1.0 && V >= 0.0 && V <= 1.0))
			{
				return 0.0;
			}
			const double X = std::clamp(U * N - 0.5, 0.0, N - 1.0), Y = std::clamp(V * N - 0.5, 0.0, N - 1.0);
			const int32_t I = std::min(static_cast<int32_t>(X), N - 2), J = std::min(static_cast<int32_t>(Y), N - 2);
			const double Fx = X - I, Fy = Y - J;
			auto At = [&](int32_t A, int32_t B) { return Inland[CellIndex(A, B)] / 255.0; };
			const double Value = (At(I, J) * (1 - Fx) + At(I + 1, J) * Fx) * (1 - Fy) + (At(I, J + 1) * (1 - Fx) + At(I + 1, J + 1) * Fx) * Fy;
			return Value * EdgeFade(U, V);
		}

		/** The outer twentieth fades to sea, so the map's edge draws no line. The material does the same. */
		static double EdgeFade(double U, double V)
		{
			return std::clamp(std::min(std::min(U, 1.0 - U), std::min(V, 1.0 - V)) * 20.0, 0.0, 1.0);
		}
	};

	/** How much of the pond's brown a body of inland water this large holds (1 = all of it). */
	inline double InlandShare(const InlandParams& P, double AreaM2)
	{
		const double T = std::clamp(std::log(std::max(AreaM2, 1.0) / P.PondAreaM2) / std::log(P.LakeAreaM2 / P.PondAreaM2), 0.0, 1.0);
		return 1.0 + (P.LargeLakeShare - 1.0) * T * T * (3.0 - 2.0 * T);
	}

	/** SeaAt(unit direction) -> bool: the ground there lies under sea level (lakes at their own level don't count). */
	template <typename SeaFn>
	InlandMap BuildInlandMap(const InlandParams& P, SeaFn&& SeaAt)
	{
		InlandMap M;
		M.Up = P.Centre.Normalized();
		M.AxisX = Cross(std::fabs(M.Up.Z) < 0.9 ? DVec3{0, 0, 1} : DVec3{1, 0, 0}, M.Up).Normalized();
		M.AxisY = Cross(M.Up, M.AxisX);
		M.Radius = P.Radius;
		M.HalfExtent = std::min(P.HalfExtent, 0.5 * P.Radius);
		M.N = std::max(P.N, 2);
		const int32_t N = M.N;
		const size_t Cells = static_cast<size_t>(N) * static_cast<size_t>(N);
		const double Cell = 2.0 * M.HalfExtent / N;

		std::vector<uint8_t> Sea(Cells, 0);
		for (int32_t J = 0; J < N; ++J)
		{
			for (int32_t I = 0; I < N; ++I)
			{
				Sea[M.CellIndex(I, J)] = SeaAt(M.Direction(I, J)) ? 1 : 0;
			}
		}

		// Distance to the nearest open-sea cell (metres, 0 in it), from flooded bodies large enough.
		std::vector<float> Dist(Cells, 1.0e9f);
		std::vector<uint8_t> Seen(Cells, 0);
		std::vector<float> Share(Cells, 1.0f); // of a cell's own body of water
		std::vector<int32_t> Body;
		for (size_t K = 0; K < Cells; ++K)
		{
			if (!Sea[K] || Seen[K])
			{
				continue;
			}
			Body.assign(1, static_cast<int32_t>(K));
			Seen[K] = 1;
			for (size_t H = 0; H < Body.size(); ++H)
			{
				const int32_t X = Body[H] % N, Y = Body[H] / N;
				const int32_t Next[4][2] = {{X - 1, Y}, {X + 1, Y}, {X, Y - 1}, {X, Y + 1}};
				for (const auto& C : Next)
				{
					if (C[0] < 0 || C[1] < 0 || C[0] >= N || C[1] >= N)
					{
						continue;
					}
					const int32_t L = C[1] * N + C[0];
					if (Sea[static_cast<size_t>(L)] && !Seen[static_cast<size_t>(L)])
					{
						Seen[static_cast<size_t>(L)] = 1;
						Body.push_back(L);
					}
				}
			}
			const double Area = static_cast<double>(Body.size()) * Cell * Cell;
			const bool bOpen = Area >= P.OpenAreaM2;
			const float BodyShare = static_cast<float>(InlandShare(P, Area));
			for (const int32_t L : Body)
			{
				(bOpen ? Dist : Share)[static_cast<size_t>(L)] = bOpen ? 0.0f : BodyShare;
			}
		}

		// Two-pass chamfer distance: at most a few per cent off, which a soft edge hides.
		const float D1 = static_cast<float>(Cell), D2 = static_cast<float>(Cell * 1.41421356);
		auto Relax = [&](int32_t I, int32_t J, int32_t Di, int32_t Dj, float Add)
		{
			const int32_t A = I + Di, B = J + Dj;
			if (A >= 0 && B >= 0 && A < N && B < N)
			{
				float& Here = Dist[M.CellIndex(I, J)];
				Here = std::min(Here, Dist[M.CellIndex(A, B)] + Add);
			}
		};
		for (int32_t J = 0; J < N; ++J)
		{
			for (int32_t I = 0; I < N; ++I)
			{
				Relax(I, J, -1, 0, D1); Relax(I, J, 0, -1, D1); Relax(I, J, -1, -1, D2); Relax(I, J, 1, -1, D2);
			}
		}
		for (int32_t J = N - 1; J >= 0; --J)
		{
			for (int32_t I = N - 1; I >= 0; --I)
			{
				Relax(I, J, 1, 0, D1); Relax(I, J, 0, 1, D1); Relax(I, J, 1, 1, D2); Relax(I, J, -1, 1, D2);
			}
		}

		// A lake's banks lie in cells whose middle is dry: they take the clearest water beside them.
		std::vector<float> Bank = Share;
		for (int32_t J = 0; J < N; ++J)
		{
			for (int32_t I = 0; I < N; ++I)
			{
				const size_t K = M.CellIndex(I, J);
				for (int32_t B = std::max(J - 1, 0); !Sea[K] && B <= std::min(J + 1, N - 1); ++B)
				{
					for (int32_t A = std::max(I - 1, 0); A <= std::min(I + 1, N - 1); ++A)
					{
						Bank[K] = std::min(Bank[K], Share[M.CellIndex(A, B)]);
					}
				}
			}
		}

		const double Coast = std::max(P.CoastM, 1.5 * Cell); // never thinner than the grid can show
		M.Inland.resize(Cells);
		for (size_t K = 0; K < Cells; ++K)
		{
			const double T = std::clamp((Dist[K] - Coast) / Coast, 0.0, 1.0);
			M.Inland[K] = static_cast<uint8_t>(std::lround(255.0 * static_cast<double>(Bank[K]) * T * T * (3.0 - 2.0 * T)));
		}
		return M;
	}

	/** Half the map's width for a camera this high above the sea: past the horizon, up to 120 km. */
	inline double InlandHalfExtent(double Radius, double AltitudeM)
	{
		const double H = std::max(AltitudeM, 0.0);
		return std::clamp(1.2 * std::sqrt(2.0 * Radius * H + H * H), 24000.0, 120000.0);
	}
} // namespace AV::Water
