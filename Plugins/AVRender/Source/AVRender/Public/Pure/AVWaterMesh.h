// Copyright AetherVoxel. All rights reserved.
//
// AVWaterMesh.h — water surfaces on a sphere, in pure double math (no Unreal), tested in CI.
//
// A water body is a cap of a sphere: the ocean is the sphere at sea level seen from one point,
// a lake is a small cap at its own level. Both are drawn as a polar grid centred on a direction:
// a centre vertex, then rings whose arc radius grows geometrically from InnerSpacing to Extent,
// so triangles are ~InnerSpacing wide under the eye and grow toward the horizon. Every vertex is
// exactly on the sphere (no flat-plane sag), and positions are relative to the cap centre, so
// float precision is spent where the camera is. The ocean grid follows the camera; lakes are
// built once per lake.

#pragma once

#include "Pure/AVMath.h"

#include <cmath>
#include <cstdint>
#include <vector>

namespace AV::Render
{
	struct SphereCapMesh
	{
		DVec3 Origin;                   // frame-local metres of the cap centre (on the sphere)
		std::vector<float> Positions;   // xyz, metres relative to Origin
		std::vector<float> Normals;     // xyz, unit, outward
		std::vector<uint32_t> Indices;  // counter-clockwise seen from outside (above the water)

		int32_t NumVertices() const { return static_cast<int32_t>(Positions.size() / 3); }
	};

	struct SphereCapParams
	{
		DVec3 Centre{0, 0, 1};   // unit direction of the cap centre
		double Radius = 1.0;     // sphere radius, metres
		double InnerSpacing = 2; // arc radius of the first ring, metres
		double Extent = 1000.0;  // arc radius of the last ring, metres
		int32_t Rings = 64;
		int32_t Segments = 96;
		/** Raise each ring by half of what the flat facets around it sag below the sphere. */
		bool bLift = false;
	};

	/** How far the middle of a facet at ring I lies below the sphere: chord sag along both of its sides. */
	inline double RingSag(const SphereCapParams& P, int32_t I);

	/** Arc radius of ring I (1..Rings): geometric from InnerSpacing to Extent. */
	inline double RingArc(const SphereCapParams& P, int32_t I)
	{
		if (P.Rings <= 1 || P.Extent <= P.InnerSpacing)
		{
			return P.Extent * static_cast<double>(I) / static_cast<double>(P.Rings > 0 ? P.Rings : 1);
		}
		const double Q = std::pow(P.Extent / P.InnerSpacing, 1.0 / static_cast<double>(P.Rings - 1));
		return P.InnerSpacing * std::pow(Q, static_cast<double>(I - 1));
	}

	inline double RingSag(const SphereCapParams& P, int32_t I)
	{
		const double Arc = RingArc(P, I), Out = I < P.Rings ? RingArc(P, I + 1) - Arc : Arc - RingArc(P, I - 1);
		const double Side = TwoPi / static_cast<double>(P.Segments) * P.Radius * std::sin(std::fmin(Arc / P.Radius, 1.5707963267948966));
		return (Out * Out + Side * Side) / (8.0 * P.Radius);
	}

	/** Orthonormal tangent basis (T1, T2) with T1 x T2 = N. */
	inline void TangentBasis(const DVec3& N, DVec3& T1, DVec3& T2)
	{
		const DVec3 Axis = (N.Z < 0.9 && N.Z > -0.9) ? DVec3{0, 0, 1} : DVec3{1, 0, 0};
		T1 = Cross(Axis, N).Normalized();
		T2 = Cross(N, T1);
	}

	inline void BuildSphereCap(const SphereCapParams& P, SphereCapMesh& Out)
	{
		const DVec3 C = P.Centre.Normalized();
		DVec3 T1, T2;
		TangentBasis(C, T1, T2);
		Out.Origin = C * P.Radius;
		Out.Positions.clear();
		Out.Normals.clear();
		Out.Indices.clear();
		const int32_t Segs = P.Segments < 3 ? 3 : P.Segments;
		const int32_t Rings = P.Rings < 1 ? 1 : P.Rings;
		Out.Positions.reserve(static_cast<size_t>(1 + Rings * Segs) * 3);
		Out.Normals.reserve(Out.Positions.capacity());

		auto Emit = [&](const DVec3& N, double Lift)
		{
			const DVec3 Pos = N * (P.Radius + Lift) - Out.Origin;
			Out.Positions.push_back(static_cast<float>(Pos.X));
			Out.Positions.push_back(static_cast<float>(Pos.Y));
			Out.Positions.push_back(static_cast<float>(Pos.Z));
			Out.Normals.push_back(static_cast<float>(N.X));
			Out.Normals.push_back(static_cast<float>(N.Y));
			Out.Normals.push_back(static_cast<float>(N.Z));
		};

		Emit(C, 0.0);
		for (int32_t R = 1; R <= Rings; ++R)
		{
			double Angle = RingArc(P, R) / P.Radius;
			Angle = Angle < 3.0 ? Angle : 3.0; // never wrap past the antipode
			const double CA = std::cos(Angle), SA = std::sin(Angle);
			const double Lift = P.bLift ? 0.5 * RingSag(P, R) : 0.0;
			for (int32_t S = 0; S < Segs; ++S)
			{
				const double Th = TwoPi * static_cast<double>(S) / static_cast<double>(Segs);
				Emit(C * CA + (T1 * std::cos(Th) + T2 * std::sin(Th)) * SA, Lift);
			}
		}

		// Centre fan, then quads between rings. Counter-clockwise about C (T1 x T2 = C).
		for (int32_t S = 0; S < Segs; ++S)
		{
			const uint32_t A = 1u + static_cast<uint32_t>(S);
			const uint32_t B = 1u + static_cast<uint32_t>((S + 1) % Segs);
			Out.Indices.insert(Out.Indices.end(), {0u, A, B});
		}
		for (int32_t R = 1; R < Rings; ++R)
		{
			const uint32_t Base0 = 1u + static_cast<uint32_t>((R - 1) * Segs);
			const uint32_t Base1 = 1u + static_cast<uint32_t>(R * Segs);
			for (int32_t S = 0; S < Segs; ++S)
			{
				const uint32_t S1 = static_cast<uint32_t>((S + 1) % Segs);
				const uint32_t I00 = Base0 + static_cast<uint32_t>(S), I01 = Base0 + S1;
				const uint32_t I10 = Base1 + static_cast<uint32_t>(S), I11 = Base1 + S1;
				Out.Indices.insert(Out.Indices.end(), {I00, I10, I11, I00, I11, I01});
			}
		}
	}

	/**
	 * A sheet of water given as a grid of (Steps + 1)^2 points, rows and columns such that column direction x
	 * row direction points out of the sphere. Offsets: xyz per point, metres from Centre * Radius. Triangles
	 * with a point where Wet is 0 are left out.
	 */
	inline void BuildWaterSheet(const DVec3& Centre, double Radius, int32_t Steps, const float* Offsets, const uint8_t* Wet, SphereCapMesh& Out)
	{
		const size_t Num = static_cast<size_t>(Steps + 1) * static_cast<size_t>(Steps + 1);
		Out.Origin = Centre * Radius;
		Out.Positions.assign(Offsets, Offsets + 3 * Num);
		Out.Normals.resize(3 * Num);
		Out.Indices.clear();
		for (size_t I = 0; I < Num; ++I)
		{
			const DVec3 N = (Out.Origin + DVec3{Offsets[3 * I], Offsets[3 * I + 1], Offsets[3 * I + 2]}).Normalized();
			Out.Normals[3 * I] = static_cast<float>(N.X);
			Out.Normals[3 * I + 1] = static_cast<float>(N.Y);
			Out.Normals[3 * I + 2] = static_cast<float>(N.Z);
		}
		const uint32_t Row = static_cast<uint32_t>(Steps + 1);
		for (uint32_t J = 0; J + 1 < Row; ++J)
		{
			for (uint32_t I = 0; I + 1 < Row; ++I)
			{
				const uint32_t A = J * Row + I, B = A + 1, C = A + Row + 1, D = A + Row;
				if (Wet[A] && Wet[B] && Wet[C]) Out.Indices.insert(Out.Indices.end(), {A, B, C});
				if (Wet[A] && Wet[C] && Wet[D]) Out.Indices.insert(Out.Indices.end(), {A, C, D});
			}
		}
	}

	/** Distance to the horizon from altitude H above a sphere of radius R. */
	/**
	 * Drop every triangle that touches a vertex with Keep[v] == 0 (vertices stay, so indices and
	 * the upload layout are unchanged). Used to clip a lake's disc where it would spill over lower
	 * ground outside its basin, such as a beach of the sea next to a lake above sea level.
	 * Returns the number of triangles removed.
	 */
	inline size_t DropTriangles(SphereCapMesh& M, const std::vector<uint8_t>& Keep)
	{
		size_t Out = 0, Removed = 0;
		for (size_t T = 0; T + 2 < M.Indices.size(); T += 3)
		{
			const uint32_t A = M.Indices[T], B = M.Indices[T + 1], C = M.Indices[T + 2];
			const bool bKeep = A < Keep.size() && B < Keep.size() && C < Keep.size() && Keep[A] && Keep[B] && Keep[C];
			if (bKeep)
			{
				M.Indices[Out] = A;
				M.Indices[Out + 1] = B;
				M.Indices[Out + 2] = C;
				Out += 3;
			}
			else
			{
				++Removed;
			}
		}
		M.Indices.resize(Out);
		return Removed;
	}

	inline double HorizonDistance(double R, double H)
	{
		H = H > 0.0 ? H : 0.0;
		return std::sqrt(2.0 * R * H + H * H);
	}

	/** Ocean grid parameters for a camera at frame-local position Cam over a sea of radius R. */
	inline SphereCapParams OceanParams(const DVec3& Cam, double R)
	{
		SphereCapParams P;
		const double Len = Cam.Length();
		P.Centre = Len > 1.0 ? Cam / Len : DVec3{0, 0, 1};
		P.Radius = R;
		const double Alt = Len - R;
		const double AbsAlt = Alt < 0.0 ? -Alt : Alt;
		P.InnerSpacing = AbsAlt * 0.05 < 1.0 ? 1.0 : (AbsAlt * 0.05 > 20000.0 ? 20000.0 : AbsAlt * 0.05);
		const double Horizon = HorizonDistance(R, Alt);
		double Extent = 1.5 * Horizon + 4000.0;
		const double Quarter = 1.5707963267948966 * R; // a hemisphere at most
		P.Extent = Extent < Quarter ? Extent : Quarter;
		// From higher up the same rings are farther apart, and their flat facets cut metres below the true sea: at every
		// rebuild shallow beds and low shores came up through it or went under. A finer grid, and half the sag taken back.
		// No finer than needed: triangles a few pixels wide shade their edge pixels twice.
		P.Rings = AbsAlt > 4000.0 ? 160 : (AbsAlt > 400.0 ? 128 : 96);
		P.Segments = AbsAlt > 4000.0 ? 256 : (AbsAlt > 400.0 ? 192 : 128);
		P.bLift = true;
		return P;
	}
	/**
	 * Whether the ocean grid must be rebuilt: the camera has moved Moved metres along the sea since it was built around
	 * BuiltSpacing, and would now get Spacing. The fine grid from high up lasts twice as far.
	 */
	inline bool OceanStale(double Moved, double BuiltSpacing, const SphereCapParams& Now, int32_t BuiltRings)
	{
		const double Ratio = Now.InnerSpacing / (BuiltSpacing > 1e-6 ? BuiltSpacing : 1e-6);
		const double Far = BuiltRings > 96 ? 20.0 : 10.0;
		return Moved >= Far * BuiltSpacing || Ratio <= 0.77 || Ratio >= 1.3;
	}
} // namespace AV::Render
