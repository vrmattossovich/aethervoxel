// Copyright AetherVoxel. All rights reserved.
//
// AVSaucerHullMesh.h — the saucer's hard-surface geometry, generated as smooth high-density
// surfaces of revolution (engine-free, so tests can check it and any renderer can use it).
//
// Why generated instead of imported: the hull IS the flight model's geometry (diameter, belly,
// dome, leg mounts all match MakeGasGiantSaucerSpec), it is smooth at any distance (192 segments
// around, curvature-adaptive profile sampling, filleted creases: no faceting, no voxels), and it
// ships without a binary asset. A Blueprint subclass of AAVSaucer can still swap in an authored
// static mesh; the sections below then serve as its collision and material reference.
//
// Profile (metres, r = radius from the spin axis, z = height above the centre of mass):
//   Collar + upper hull   r 2.55 → 6.85, z 1.25 → 0.15  (convex shoulder; panels, vents)
//   Rim                   r 6.85..7.00, rounded lip (radius 0.15): navigation light band
//   Lower hull            r 6.85 → 3.75, z −0.15 → −1.45  (heat-shield tiles)
//   Drive ring            r 3.75 → 3.00, recessed 0.15 m groove (emissive field emitters)
//   Belly                 r 3.00 → 0,    z −1.50 → −1.70
//   Canopy                elliptical dome r 2.50, z 1.20 → 2.75 (glass)
//   Cabin floor           r < 2.45 at z 0.95 (inside the dome)
//
// Vertex data per section: position, smooth normal (from the analytic profile tangent),
// tangent (circumferential), UV0 = (θ / 2π, profile arc length in m) for panel seams in the
// material, UV1 = (r, z) metres, colour R = edge wear mask (lips and fillets), G = cavity
// occlusion, B = section id / 8.

#pragma once

#include "Pure/AVMath.h"

#include <cmath>
#include <cstdint>
#include <vector>

namespace AV::Saucer::HullMesh
{
	struct ProfilePoint
	{
		double R = 0.0, Z = 0.0;
		float Edge = 0.0f;   // edge-wear mask at this ring
		float Cavity = 1.0f; // 1 = open, < 1 occluded
	};

	struct Vertex
	{
		float Px, Py, Pz;
		float Nx, Ny, Nz;
		float Tx, Ty, Tz;
		float U0, V0, U1, V1;
		float R, G, B, A;
	};

	struct Section
	{
		const char* Name = "";
		int Id = 0;
		std::vector<Vertex> Vertices;
		std::vector<int32_t> Triangles;
	};

	enum SectionId : int
	{
		UpperHull = 0,
		Rim = 1,
		LowerHull = 2,
		DriveRing = 3,
		Belly = 4,
		Canopy = 5,
		CabinFloor = 6,
		Count = 7
	};

	/** Points of a smooth curve z(r) between R0 and R1 with spacing <= Step (denser where it bends). */
	template <typename Fn>
	inline void SampleCurve(std::vector<ProfilePoint>& Out, double R0, double R1, double Step, Fn&& Z, float Edge = 0.0f, float Cavity = 1.0f)
	{
		const double Len = std::fabs(R1 - R0);
		const int N = Len / Step < 4.0 ? 4 : static_cast<int>(std::ceil(Len / Step));
		for (int I = 0; I <= N; ++I)
		{
			// Cosine spacing: denser at both ends, where curves meet fillets.
			const double T = 0.5 - 0.5 * std::cos(Pi * static_cast<double>(I) / N);
			const double R = R0 + (R1 - R0) * T;
			Out.push_back({R, Z(R), Edge, Cavity});
		}
	}

	/** Circular arc (fillet) around (Cr, Cz) of radius Rad from angle A0 to A1 (radians). */
	inline void SampleArc(std::vector<ProfilePoint>& Out, double Cr, double Cz, double Rad, double A0, double A1, int N, float Edge, float Cavity = 1.0f)
	{
		for (int I = 0; I <= N; ++I)
		{
			const double A = A0 + (A1 - A0) * static_cast<double>(I) / N;
			Out.push_back({Cr + Rad * std::cos(A), Cz + Rad * std::sin(A), Edge, Cavity});
		}
	}

	/** Drop consecutive duplicates (curve joints). */
	inline void Weld(std::vector<ProfilePoint>& P)
	{
		std::vector<ProfilePoint> Out;
		for (const ProfilePoint& Q : P)
		{
			if (Out.empty() || std::fabs(Out.back().R - Q.R) + std::fabs(Out.back().Z - Q.Z) > 1e-6)
			{
				Out.push_back(Q);
			}
		}
		P.swap(Out);
	}

	/**
	 * Revolve a profile about Z from angle A0 to A1 with Segments steps. Normals come from the
	 * profile tangent, rotated 90° counter-clockwise in (r, z): traverse the profile so that the
	 * outside is on the left (top surface: outward from the axis; lower surface: inward).
	 * bFrontIsRightHanded: triangle (a, b, c) faces along (b - a) x (c - a).
	 */
	inline Section Revolve(const char* Name, int Id, std::vector<ProfilePoint> Prof, int Segments, double A0, double A1, bool bFrontIsRightHanded)
	{
		Weld(Prof);
		Section S;
		S.Name = Name;
		S.Id = Id;
		const size_t Np = Prof.size();
		if (Np < 2 || Segments < 1)
		{
			return S;
		}
		// Profile normals (central differences) and arc length.
		std::vector<double> Nr(Np), Nz(Np), Arc(Np, 0.0);
		for (size_t I = 0; I < Np; ++I)
		{
			const ProfilePoint& Pa = Prof[I > 0 ? I - 1 : 0];
			const ProfilePoint& Pb = Prof[I + 1 < Np ? I + 1 : Np - 1];
			const double Dr = Pb.R - Pa.R, Dz = Pb.Z - Pa.Z;
			const double L = std::sqrt(Dr * Dr + Dz * Dz);
			Nr[I] = L > 0.0 ? -Dz / L : 0.0;
			Nz[I] = L > 0.0 ? Dr / L : 1.0;
			if (I > 0)
			{
				const double Er = Prof[I].R - Prof[I - 1].R, Ez = Prof[I].Z - Prof[I - 1].Z;
				Arc[I] = Arc[I - 1] + std::sqrt(Er * Er + Ez * Ez);
			}
		}
		const bool bFull = std::fabs((A1 - A0) - TwoPi) < 1e-9;
		S.Vertices.reserve(static_cast<size_t>(Segments + 1) * Np);
		for (int J = 0; J <= Segments; ++J)
		{
			const double A = A0 + (A1 - A0) * static_cast<double>(J) / Segments;
			const double C = std::cos(A), Sn = std::sin(A);
			for (size_t I = 0; I < Np; ++I)
			{
				const ProfilePoint& P = Prof[I];
				Vertex V;
				V.Px = static_cast<float>(P.R * C);
				V.Py = static_cast<float>(P.R * Sn);
				V.Pz = static_cast<float>(P.Z);
				V.Nx = static_cast<float>(Nr[I] * C);
				V.Ny = static_cast<float>(Nr[I] * Sn);
				V.Nz = static_cast<float>(Nz[I]);
				V.Tx = static_cast<float>(-Sn);
				V.Ty = static_cast<float>(C);
				V.Tz = 0.0f;
				V.U0 = static_cast<float>((A - A0) / TwoPi);
				V.V0 = static_cast<float>(Arc[I]);
				V.U1 = static_cast<float>(P.R);
				V.V1 = static_cast<float>(P.Z);
				V.R = P.Edge;
				V.G = P.Cavity;
				V.B = static_cast<float>(Id) / 8.0f;
				V.A = 1.0f;
				S.Vertices.push_back(V);
			}
		}
		(void)bFull; // the seam column is duplicated on purpose: UV0.x runs 0..1 without wrapping
		S.Triangles.reserve(static_cast<size_t>(Segments) * (Np - 1) * 6);
		const int32_t Ni = static_cast<int32_t>(Np);
		for (int32_t J = 0; J < Segments; ++J)
		{
			for (int32_t I = 0; I + 1 < Ni; ++I)
			{
				const int32_t A = J * Ni + I, B = J * Ni + I + 1, Cc = (J + 1) * Ni + I, D = (J + 1) * Ni + I + 1;
				// (B - A) runs along the profile tangent t, (Cc - A) along the circumferential e_theta,
				// and t x e_theta is the outward normal (outside on the profile's left): so (A, B, Cc)
				// has (B - A) x (Cc - A) = +n. The pure tests check this per triangle.
				if (bFrontIsRightHanded)
				{
					S.Triangles.insert(S.Triangles.end(), {A, B, Cc, B, D, Cc});
				}
				else
				{
					S.Triangles.insert(S.Triangles.end(), {A, Cc, B, B, Cc, D});
				}
			}
		}
		return S;
	}

	// --- The saucer -----------------------------------------------------------------------------------

	struct Dimensions
	{
		double RimRadius = 7.0;
		double LipRadius = 0.15;
		double CollarRadius = 2.55, CollarZ = 1.25;
		double ShoulderZ = 0.15;        // top surface height at the rim lip
		double DriveOuter = 3.75, DriveInner = 3.0, DriveDepth = 0.15, DriveFillet = 0.05;
		double LowerZ = -1.45;          // lower hull at the drive ring
		double BellyZ = -1.70;
		double CanopyRadius = 2.5, CanopyBaseZ = 1.2, CanopyTopZ = 2.75;
		double FloorRadius = 2.45, FloorZ = 0.95;
	};

	inline std::vector<ProfilePoint> UpperProfile(const Dimensions& D, double Step)
	{
		std::vector<ProfilePoint> P;
		const double R0 = D.CollarRadius, R1 = D.RimRadius - D.LipRadius;
		// Collar fillet up into the dome seat, then the convex shoulder down to the rim.
		SampleArc(P, R0, D.CollarZ - 0.08, 0.08, Pi, 0.5 * Pi, 12, 0.6f, 0.55f);
		SampleCurve(P, R0, R1, Step, [&](double R)
		{
			// (1 - T)^1.6 (1 + 1.6 T): level at the collar (continuous with the fillet) and at the
			// rim lip, convex shoulder between.
			const double T = (R - R0) / (R1 - R0);
			return D.ShoulderZ + (D.CollarZ - D.ShoulderZ) * std::pow(1.0 - T, 1.6) * (1.0 + 1.6 * T);
		});
		return P;
	}

	inline std::vector<ProfilePoint> RimProfile(const Dimensions& D)
	{
		std::vector<ProfilePoint> P;
		const double Cr = D.RimRadius - D.LipRadius;
		// From the top tangent, around the lip, to the bottom: outside on the left going outward/down.
		SampleArc(P, Cr, 0.0, D.LipRadius, 0.5 * Pi, -0.5 * Pi, 18, 1.0f);
		return P;
	}

	inline std::vector<ProfilePoint> LowerProfile(const Dimensions& D, double Step)
	{
		std::vector<ProfilePoint> P;
		const double R0 = D.RimRadius - D.LipRadius, R1 = D.DriveOuter + D.DriveFillet;
		SampleCurve(P, R0, R1, Step, [&](double R)
		{
			// Leaves the lip horizontally (T^1.5 has zero slope at T = 0), steepening inboard.
			const double T = (R0 - R) / (R0 - R1);
			return -D.LipRadius + (D.LowerZ + D.LipRadius) * std::pow(T, 1.5);
		});
		return P;
	}

	inline std::vector<ProfilePoint> DriveProfile(const Dimensions& D)
	{
		std::vector<ProfilePoint> P;
		const double F = D.DriveFillet, Z0 = D.LowerZ, Zr = D.LowerZ + D.DriveDepth;
		// Convex lip (fillet centre inside the hull), up the outer wall, concave fillet into the
		// roof (the emitters), across, concave fillet down the inner wall, convex lip out.
		SampleArc(P, D.DriveOuter + F, Z0 + F, F, -0.5 * Pi, -Pi, 8, 0.9f, 0.7f);
		SampleArc(P, D.DriveOuter - F, Zr - F, F, 0.0, 0.5 * Pi, 8, 0.0f, 0.4f);
		SampleCurve(P, D.DriveOuter - F, D.DriveInner + F, 0.05, [&](double) { return Zr; }, 0.0f, 0.45f);
		SampleArc(P, D.DriveInner + F, Zr - F, F, 0.5 * Pi, Pi, 8, 0.0f, 0.4f);
		SampleArc(P, D.DriveInner - F, Z0 + F, F, 0.0, -0.5 * Pi, 8, 0.9f, 0.7f);
		return P;
	}

	inline std::vector<ProfilePoint> BellyProfile(const Dimensions& D, double Step)
	{
		std::vector<ProfilePoint> P;
		const double R0 = D.DriveInner - D.DriveFillet;
		// Smoothstep from the drive lip (horizontal) to the belly centre (horizontal).
		SampleCurve(P, R0, 0.0, Step, [&](double R)
		{
			const double T = R / R0;
			return D.BellyZ + (D.LowerZ - D.BellyZ) * T * T * (3.0 - 2.0 * T);
		});
		return P;
	}

	inline std::vector<ProfilePoint> CanopyProfile(const Dimensions& D, int N)
	{
		std::vector<ProfilePoint> P;
		// From the apex outward and down to the base: outside on the left.
		for (int I = 0; I <= N; ++I)
		{
			const double T = 0.5 * Pi * (1.0 - static_cast<double>(I) / N);
			P.push_back({D.CanopyRadius * std::cos(T), D.CanopyBaseZ + (D.CanopyTopZ - D.CanopyBaseZ) * std::sin(T), 0.0f, 1.0f});
		}
		P.front().R = 0.0;
		return P;
	}

	inline std::vector<ProfilePoint> FloorProfile(const Dimensions& D)
	{
		std::vector<ProfilePoint> P;
		// Flat, normal up: traverse inward->outward with the outside (up) on the left.
		P.push_back({0.0, D.FloorZ, 0.0f, 0.8f});
		P.push_back({D.FloorRadius * 0.5, D.FloorZ, 0.0f, 0.8f});
		P.push_back({D.FloorRadius, D.FloorZ, 0.3f, 0.6f});
		return P;
	}

	/** Every section of the hull. Segments = steps around (192 keeps the rim silhouette smooth at 2 m). */
	inline std::vector<Section> BuildHull(int Segments = 192, bool bFrontIsRightHanded = true, const Dimensions& D = Dimensions())
	{
		const double Step = 0.12;
		std::vector<Section> Out;
		Out.push_back(Revolve("UpperHull", UpperHull, UpperProfile(D, Step), Segments, 0.0, TwoPi, bFrontIsRightHanded));
		Out.push_back(Revolve("Rim", Rim, RimProfile(D), Segments, 0.0, TwoPi, bFrontIsRightHanded));
		Out.push_back(Revolve("LowerHull", LowerHull, LowerProfile(D, Step), Segments, 0.0, TwoPi, bFrontIsRightHanded));
		Out.push_back(Revolve("DriveRing", DriveRing, DriveProfile(D), Segments, 0.0, TwoPi, bFrontIsRightHanded));
		Out.push_back(Revolve("Belly", Belly, BellyProfile(D, Step), Segments, 0.0, TwoPi, bFrontIsRightHanded));
		Out.push_back(Revolve("Canopy", Canopy, CanopyProfile(D, 40), Segments, 0.0, TwoPi, bFrontIsRightHanded));
		Out.push_back(Revolve("CabinFloor", CabinFloor, FloorProfile(D), Segments / 2, 0.0, TwoPi, bFrontIsRightHanded));
		return Out;
	}

	/** Convex collision hull: the lens outline (rim, belly, dome apex) at 32 directions. */
	inline std::vector<DVec3> CollisionPoints(const Dimensions& D = Dimensions())
	{
		std::vector<DVec3> P;
		const int N = 32;
		for (int J = 0; J < N; ++J)
		{
			const double A = TwoPi * J / N, C = std::cos(A), S = std::sin(A);
			P.push_back({D.RimRadius * C, D.RimRadius * S, 0.0});
			P.push_back({(D.RimRadius - 0.6) * C, (D.RimRadius - 0.6) * S, D.ShoulderZ + 0.25});
			P.push_back({(D.RimRadius - 0.6) * C, (D.RimRadius - 0.6) * S, -0.4});
			P.push_back({D.CollarRadius * C, D.CollarRadius * S, D.CollarZ});
			P.push_back({D.DriveOuter * C, D.DriveOuter * S, D.LowerZ});
			P.push_back({D.CanopyRadius * 0.7 * C, D.CanopyRadius * 0.7 * S, D.CanopyBaseZ + 0.7 * (D.CanopyTopZ - D.CanopyBaseZ)});
		}
		P.push_back({0.0, 0.0, D.BellyZ});
		P.push_back({0.0, 0.0, D.CanopyTopZ});
		return P;
	}

	/** A rounded box (superellipsoid), half extents Hx, Hy, Hz, exponent E (2 = ellipsoid, 8 = boxy). */
	inline Section RoundedBox(const char* Name, int Id, double Hx, double Hy, double Hz, double E, int N, bool bFrontIsRightHanded)
	{
		Section S;
		S.Name = Name;
		S.Id = Id;
		auto SPow = [](double V, double P) { return (V < 0.0 ? -1.0 : 1.0) * std::pow(std::fabs(V), P); };
		const double Ex = 2.0 / E;
		for (int J = 0; J <= N; ++J)
		{
			const double V = -0.5 * Pi + Pi * J / N; // latitude
			for (int I = 0; I <= 2 * N; ++I)
			{
				const double U = -Pi + TwoPi * I / (2 * N);
				const double Cv = std::cos(V), Sv = std::sin(V), Cu = std::cos(U), Su = std::sin(U);
				const double X = Hx * SPow(Cv, Ex) * SPow(Cu, Ex);
				const double Y = Hy * SPow(Cv, Ex) * SPow(Su, Ex);
				const double Z = Hz * SPow(Sv, Ex);
				// Normal of the implicit |x/a|^E + |y/b|^E + |z/c|^E = 1.
				const double Gx = SPow(X / Hx, E - 1.0) / Hx, Gy = SPow(Y / Hy, E - 1.0) / Hy, Gz = SPow(Z / Hz, E - 1.0) / Hz;
				const double Gl = std::sqrt(Gx * Gx + Gy * Gy + Gz * Gz);
				Vertex Vx;
				Vx.Px = static_cast<float>(X); Vx.Py = static_cast<float>(Y); Vx.Pz = static_cast<float>(Z);
				Vx.Nx = static_cast<float>(Gl > 0.0 ? Gx / Gl : 0.0);
				Vx.Ny = static_cast<float>(Gl > 0.0 ? Gy / Gl : 0.0);
				Vx.Nz = static_cast<float>(Gl > 0.0 ? Gz / Gl : 1.0);
				Vx.Tx = static_cast<float>(-Su); Vx.Ty = static_cast<float>(Cu); Vx.Tz = 0.0f;
				Vx.U0 = static_cast<float>(static_cast<double>(I) / (2 * N));
				Vx.V0 = static_cast<float>(static_cast<double>(J) / N);
				Vx.U1 = static_cast<float>(X); Vx.V1 = static_cast<float>(Z);
				const double Corner = std::fabs(Cv * Cu) * std::fabs(Cv * Su) + std::fabs(Sv) * std::fabs(Cv);
				Vx.R = static_cast<float>(Corner > 0.35 ? 0.8 : 0.0);
				Vx.G = 1.0f; Vx.B = static_cast<float>(Id) / 8.0f; Vx.A = 1.0f;
				S.Vertices.push_back(Vx);
			}
		}
		const int Row = 2 * N + 1;
		for (int J = 0; J < N; ++J)
		{
			for (int I = 0; I < 2 * N; ++I)
			{
				const int32_t A = J * Row + I, B = J * Row + I + 1, C = (J + 1) * Row + I, D = (J + 1) * Row + I + 1;
				// U increases counter-clockwise about +Z, V upward: (A, B, C) is counter-clockwise from outside.
				if (bFrontIsRightHanded)
				{
					S.Triangles.insert(S.Triangles.end(), {A, B, C, B, D, C});
				}
				else
				{
					S.Triangles.insert(S.Triangles.end(), {A, C, B, B, C, D});
				}
			}
		}
		return S;
	}

	/** A capped cylinder along -Z from the origin (landing-leg sleeves, rods, pads), smooth sides. */
	inline Section Cylinder(const char* Name, int Id, double Radius, double Length, double Fillet, int Segments, bool bFrontIsRightHanded)
	{
		std::vector<ProfilePoint> P;
		const double F = Fillet < Radius * 0.5 ? Fillet : Radius * 0.5;
		// Bottom cap centre -> fillet -> side -> fillet -> top cap centre; outside on the left
		// means traversing the cap outward (normal down) then up the side.
		P.push_back({0.0, -Length, 0.0f, 1.0f});
		SampleArc(P, Radius - F, -Length + F, F, -0.5 * Pi, 0.0, 5, 0.8f);
		SampleArc(P, Radius - F, -F, F, 0.0, 0.5 * Pi, 5, 0.8f);
		P.push_back({0.0, 0.0, 0.0f, 1.0f});
		// Built bottom-up; walked top-down so the outside is on the profile's left (top cap
		// outward with normal up, side downward with normal outward, bottom cap inward, normal down).
		std::vector<ProfilePoint> Rev(P.rbegin(), P.rend());
		return Revolve(Name, Id, Rev, Segments, 0.0, TwoPi, bFrontIsRightHanded);
	}

	/**
	 * A torus about Z (the wormhole's mouth): a tube of radius Minor around a circle of radius Major.
	 * The tube profile is walked with the outside on its left (down the outer wall, up the inner).
	 */
	inline Section Torus(const char* Name, int Id, double Major, double Minor, int Segments, int Sides, bool bFrontIsRightHanded)
	{
		std::vector<ProfilePoint> P;
		SampleArc(P, Major, 0.0, Minor, 0.5 * Pi, -1.5 * Pi, Sides, 0.0f);
		return Revolve(Name, Id, P, Segments, 0.0, TwoPi, bFrontIsRightHanded);
	}

	/** A thin closed lens about Z, radius Radius, thickness 2·Half (the wormhole's throat). */
	inline Section Lens(const char* Name, int Id, double Radius, double Half, int Segments, bool bFrontIsRightHanded)
	{
		std::vector<ProfilePoint> P;
		const int N = 12;
		for (int I = 0; I <= N; ++I) // top face, axis -> rim
		{
			const double T = static_cast<double>(I) / N;
			P.push_back({Radius * T, Half * (1.0 - T * T), 0.0f, 1.0f});
		}
		for (int I = N - 1; I >= 0; --I) // bottom face, rim -> axis
		{
			const double T = static_cast<double>(I) / N;
			P.push_back({Radius * T, -Half * (1.0 - T * T), 0.0f, 1.0f});
		}
		return Revolve(Name, Id, P, Segments, 0.0, TwoPi, bFrontIsRightHanded);
	}

	/**
	 * The wormhole tunnel: a long spindle about Z (later laid along the nose) of half length Half,
	 * full radius Radius over most of its length, pinching to a point at both ends so the streaks
	 * converge on a vanishing point ahead and nothing outside shows through. Walked bottom to top,
	 * so the normals face inward (the saucer flies inside it). UV0 = (angle / 2pi, metres along),
	 * UV1 = (radius, z) in metres, so the material knows where along the tube it is.
	 */
	inline Section Tunnel(const char* Name, int Id, double Radius, double Half, int Segments, int Rings, bool bFrontIsRightHanded)
	{
		std::vector<ProfilePoint> P;
		const int N = Rings < 4 ? 4 : Rings;
		for (int I = 0; I <= N; ++I)
		{
			const double T = static_cast<double>(I) / N;          // 0 bottom .. 1 top
			const double Z = -Half + 2.0 * Half * T;
			const double S = std::sin(Pi * T);
			const double Pinch = std::pow(S > 0.0 ? S : 0.0, 0.3);  // flat over the middle, closes at the ends
			P.push_back({Radius * Pinch, Z, 0.0f, 1.0f});
		}
		return Revolve(Name, Id, P, Segments, 0.0, TwoPi, bFrontIsRightHanded);
	}
} // namespace AV::Saucer::HullMesh
