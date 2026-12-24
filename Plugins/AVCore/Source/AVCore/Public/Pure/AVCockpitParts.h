// Copyright AetherVoxel. All rights reserved.
//
// AVCockpitParts.h — engine-free geometry of the small cockpit parts: lever tips, display frames,
// soft keys and radio knobs.
//
// The parts replace Unreal's 1 m cube and cylinder, which the cockpits scale to size. So each mesh
// is modelled at its true size, with true edge radii, and then stretched to the same 1 m block:
// the component's non-uniform scale brings the true shape back, and code that places a part does
// not have to know which of the two it holds.
//
// The mathematics. A box with edge radius R is the set of points at distance R from an inner box
// with half size H - R: p = q + R n, with q the nearest inner point and n = (s - q) / |s - q| for a
// point s on the sharp box. Positions are divided by the size S. A renderer transforms normals by
// the inverse transpose of the scale, n' = n / S, so the stored normal is n * S.
//
// Triangles wind counter-clockwise seen from outside (cross(B - A, C - A) points out).

#pragma once

#include "Pure/AVMath.h"

#include <cmath>
#include <cstdint>
#include <vector>

namespace AV::CockpitParts
{
	struct Vertex
	{
		DVec3 P;           // cm, inside the 100 cm block
		DVec3 N;           // unit, for a component scaled to the part's size
		double Mark = 0.0; // 1 on a knob's painted pointer
		double Edge = 0.0; // 0 on faces, 1 on worn edges
	};

	struct Mesh
	{
		std::vector<Vertex> V;
		std::vector<uint32_t> I;
	};

	struct PartSpec
	{
		const char* Name;
		DVec3 SizeCm;
		double RadiusCm; // edge radius
		bool bKnob;      // a knob turns about Z
	};

	/** Every part that is baked. A part of another size takes the one of nearly its shape (Match). */
	inline const std::vector<PartSpec>& Library()
	{
		static const std::vector<PartSpec> Parts = {
			{"LeverAircraft", {2.4, 1.5, 1.7}, 0.42, false},
			{"LeverShip", {2.6, 2.0, 1.8}, 0.50, false},
			{"FrameFlight", {1.0, 34.8, 25.3}, 0.32, false},
			{"FrameMulti", {1.0, 37.6, 25.3}, 0.32, false},
			{"FrameRadio", {1.0, 28.8, 13.3}, 0.32, false},
			{"Key", {0.8, 2.0, 1.3}, 0.16, false},
			{"Knob", {2.4, 2.4, 1.6}, 0.20, true},
		};
		return Parts;
	}

	/** The library part closest in size, or -1 when every one would be stretched by over a quarter. */
	inline int Match(const DVec3& SizeCm, bool bKnob)
	{
		int Best = -1;
		double BestOff = std::log(1.25);
		const std::vector<PartSpec>& L = Library();
		for (size_t K = 0; K < L.size(); ++K)
		{
			const DVec3& S = L[K].SizeCm;
			if (L[K].bKnob != bKnob || SizeCm.X <= 0.0 || SizeCm.Y <= 0.0 || SizeCm.Z <= 0.0)
			{
				continue;
			}
			const double Off = std::fmax(std::fabs(std::log(SizeCm.X / S.X)),
				std::fmax(std::fabs(std::log(SizeCm.Y / S.Y)), std::fabs(std::log(SizeCm.Z / S.Z))));
			if (Off < BestOff)
			{
				BestOff = Off;
				Best = static_cast<int>(K);
			}
		}
		return Best;
	}

	namespace Detail
	{
		constexpr double Pi = 3.14159265358979323846;

		inline double Clamp(double V, double A, double B) { return V < A ? A : (V > B ? B : V); }
		inline double Get(const DVec3& V, int A) { return A == 0 ? V.X : (A == 1 ? V.Y : V.Z); }
		inline void Set(DVec3& V, int A, double X) { (A == 0 ? V.X : (A == 1 ? V.Y : V.Z)) = X; }

		/** Adds a triangle facing its corners' normals; slivers are left out. */
		inline void Tri(Mesh& M, uint32_t A, uint32_t B, uint32_t C)
		{
			const DVec3 G = Cross(M.V[B].P - M.V[A].P, M.V[C].P - M.V[A].P);
			if (G.Length() < 1e-9)
			{
				return;
			}
			const bool bOut = Dot(G, M.V[A].N + M.V[B].N + M.V[C].N) > 0.0;
			M.I.push_back(A);
			M.I.push_back(bOut ? B : C);
			M.I.push_back(bOut ? C : B);
		}

		inline void Grid(Mesh& M, size_t First, size_t Nu, size_t Nv)
		{
			for (size_t U = 0; U + 1 < Nu; ++U)
			{
				for (size_t V = 0; V + 1 < Nv; ++V)
				{
					const uint32_t A = static_cast<uint32_t>(First + U * Nv + V), B = static_cast<uint32_t>(A + Nv);
					Tri(M, A, B, B + 1);
					Tri(M, A, B + 1, A + 1);
				}
			}
		}

		/** Coordinates along one side: both rounded ends in equal angles, one span between them. */
		inline std::vector<double> Side(double H, double R, int Arc)
		{
			std::vector<double> Out;
			for (int K = 0; K <= Arc; ++K)
			{
				Out.push_back(-(H - R) - R * std::tan(0.25 * Pi * (1.0 - static_cast<double>(K) / Arc)));
			}
			for (int K = 0; K <= Arc; ++K)
			{
				Out.push_back(H - R + R * std::tan(0.25 * Pi * static_cast<double>(K) / Arc));
			}
			return Out;
		}

		/** A rounded box at its true size. */
		inline void Box(Mesh& M, const DVec3& Centre, const DVec3& Size, double Radius, int Arc, double Mark)
		{
			const DVec3 H = Size * 0.5;
			const double R = std::fmin(Radius, 0.98 * std::fmin(H.X, std::fmin(H.Y, H.Z)));
			for (int Face = 0; Face < 6; ++Face)
			{
				const int A = Face / 2, B = (A + 1) % 3, C = (A + 2) % 3;
				const std::vector<double> Us = Side(Get(H, B), R, Arc), Vs = Side(Get(H, C), R, Arc);
				const size_t First = M.V.size();
				for (const double U : Us)
				{
					for (const double W : Vs)
					{
						DVec3 S, Q;
						Set(S, A, Face % 2 ? Get(H, A) : -Get(H, A));
						Set(S, B, U);
						Set(S, C, W);
						for (int K = 0; K < 3; ++K)
						{
							Set(Q, K, Clamp(Get(S, K), -(Get(H, K) - R), Get(H, K) - R));
						}
						const DVec3 N = (S - Q).Normalized();
						const double Flat = std::fmax(std::fabs(N.X), std::fmax(std::fabs(N.Y), std::fabs(N.Z)));
						M.V.push_back({Centre + Q + N * R, N, Mark, Clamp((1.0 - Flat) / 0.29, 0.0, 1.0)});
					}
				}
				Grid(M, First, Us.size(), Vs.size());
			}
		}

		/** A fluted knob about Z at its true size, with a painted pointer (toward +X) on its -Z face. */
		inline void Knob(Mesh& M, const DVec3& Size, double Radius)
		{
			constexpr int Flutes = 20, Around = Flutes * 8, Arc = 5;
			const double Rim = 0.5 * Size.X, H = 0.5 * Size.Z;
			// Outline from the centre of the face at -Z to the centre of the one at +Z: r, z.
			std::vector<DVec3> Line = {{0.0, -H, 0.0}, {0.5 * Rim, -H, 0.0}};
			for (int End = 0; End < 2; ++End)
			{
				for (int K = 0; K <= Arc; ++K)
				{
					const double T = 0.5 * Pi * static_cast<double>(K) / Arc;
					const double S = End == 0 ? std::sin(T) : std::cos(T), C = End == 0 ? std::cos(T) : std::sin(T);
					Line.push_back({Rim - Radius + Radius * S, (End == 0 ? -1.0 : 1.0) * (H - Radius + Radius * C), 0.0});
				}
			}
			Line.push_back({0.5 * Rim, H, 0.0});
			Line.push_back({0.0, H, 0.0});
			const auto Point = [&](size_t L, double Angle)
			{
				const double R = Line[L].X;
				const double T = Clamp((R - (Rim - Radius)) / Radius, 0.0, 1.0);
				const double Depth = 0.09 * T * T * (3.0 - 2.0 * T); // cm; the faces stay round
				const double Cut = R - Depth * (0.5 - 0.5 * std::cos(Flutes * Angle));
				return DVec3{Cut * std::cos(Angle), Cut * std::sin(Angle), Line[L].Y};
			};
			const size_t First = M.V.size();
			for (size_t L = 0; L < Line.size(); ++L)
			{
				for (int K = 0; K <= Around; ++K)
				{
					const double Angle = 2.0 * Pi * static_cast<double>(K % Around) / Around, E = 1e-4;
					const DVec3 P = Point(L, Angle);
					DVec3 N{0.0, 0.0, P.Z < 0.0 ? -1.0 : 1.0};
					const bool bFace = L < 3 || L + 3 >= Line.size();
					if (!bFace)
					{
						const size_t Before = L == 7 || L == 8 ? 7 : L - 1, After = L == 7 || L == 8 ? 8 : L + 1; // the straight side
						N = Cross(Point(L, Angle + E) - Point(L, Angle - E), Point(After, Angle) - Point(Before, Angle)).Normalized();
					}
					const double Flat = std::fmax(std::fabs(N.Z), std::sqrt(N.X * N.X + N.Y * N.Y));
					M.V.push_back({P, N, 0.0, Clamp((1.0 - Flat) / 0.29, 0.0, 1.0)});
				}
			}
			Grid(M, First, Line.size(), static_cast<size_t>(Around) + 1);
			Box(M, {0.6 * Rim, 0.0, -H}, {0.55 * Rim, 0.14, 0.06}, 0.03, 2, 1.0);
		}
	}

	/** The part, stretched to the 1 m block (see the top of this file). */
	inline Mesh Build(const PartSpec& S)
	{
		Mesh M;
		if (S.bKnob)
		{
			Detail::Knob(M, S.SizeCm, S.RadiusCm);
		}
		else
		{
			Detail::Box(M, DVec3{}, S.SizeCm, S.RadiusCm, 5, 0.0);
		}
		for (Vertex& V : M.V)
		{
			V.P = {V.P.X * 100.0 / S.SizeCm.X, V.P.Y * 100.0 / S.SizeCm.Y, V.P.Z * 100.0 / S.SizeCm.Z};
			V.N = DVec3{V.N.X * S.SizeCm.X, V.N.Y * S.SizeCm.Y, V.N.Z * S.SizeCm.Z}.Normalized();
		}
		return M;
	}
}
