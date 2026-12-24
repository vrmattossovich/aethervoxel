// Copyright AetherVoxel. All rights reserved.
//
// AVSaucerHullMeshTestCases.h — the generated saucer hull: closed outline, outward normals,
// winding that agrees with the normals, smooth shading, and agreement with the flight model's
// geometry (rim radius, belly, dome apex, collision hull).

#pragma once

#include "Pure/AVSaucerHullMesh.h"
#include "Pure/AVSaucerModel.h"
#include "Pure/AVParking.h"
#include "Pure/Tests/AVCoreTestCases.h" // Reporter

#include <cmath>
#include <vector>

namespace AV::Tests::SaucerMesh
{
	using namespace AV::Saucer::HullMesh;

	inline DVec3 Pos(const Vertex& V) { return {V.Px, V.Py, V.Pz}; }
	inline DVec3 Nrm(const Vertex& V) { return {V.Nx, V.Ny, V.Nz}; }

	/** Fraction of non-degenerate triangles whose (b - a) x (c - a) agrees with the vertex normals. */
	inline double WindingAgreement(const Section& S, int& Degenerate)
	{
		int Good = 0, Total = 0;
		Degenerate = 0;
		for (size_t T = 0; T + 2 < S.Triangles.size(); T += 3)
		{
			const Vertex& A = S.Vertices[static_cast<size_t>(S.Triangles[T])];
			const Vertex& B = S.Vertices[static_cast<size_t>(S.Triangles[T + 1])];
			const Vertex& C = S.Vertices[static_cast<size_t>(S.Triangles[T + 2])];
			const DVec3 G = Cross(Pos(B) - Pos(A), Pos(C) - Pos(A));
			if (G.Length() < 1e-12)
			{
				++Degenerate; // pole triangles of a revolved apex collapse to lines
				continue;
			}
			++Total;
			Good += Dot(G, Nrm(A) + Nrm(B) + Nrm(C)) > 0.0 ? 1 : 0;
		}
		return Total > 0 ? static_cast<double>(Good) / Total : 0.0;
	}

	inline void HullSections(Reporter& R)
	{
		const std::vector<Section> Hull = BuildHull(192, true);
		R.True("SaucerMesh: seven sections", Hull.size() == static_cast<size_t>(Count));

		double WorstWinding = 1.0, WorstUnit = 0.0, MaxR = 0.0, MinZ = 1e9, MaxZ = -1e9;
		bool bIndicesOk = true;
		size_t Verts = 0;
		for (const Section& S : Hull)
		{
			int Degenerate = 0;
			const double W = WindingAgreement(S, Degenerate);
			WorstWinding = W < WorstWinding ? W : WorstWinding;
			for (const int32_t I : S.Triangles)
			{
				bIndicesOk = bIndicesOk && I >= 0 && static_cast<size_t>(I) < S.Vertices.size();
			}
			for (const Vertex& V : S.Vertices)
			{
				const double L = Nrm(V).Length();
				WorstUnit = std::fabs(L - 1.0) > WorstUnit ? std::fabs(L - 1.0) : WorstUnit;
				if (S.Id != CabinFloor)
				{
					const double Rr = std::sqrt(V.Px * V.Px + V.Py * V.Py);
					MaxR = Rr > MaxR ? Rr : MaxR;
					MinZ = V.Pz < MinZ ? V.Pz : MinZ;
					MaxZ = V.Pz > MaxZ ? V.Pz : MaxZ;
				}
			}
			Verts += S.Vertices.size();
		}
		R.True("SaucerMesh: indices in range", bIndicesOk);
		R.Near("SaucerMesh: every triangle winds with its normals (right-handed)", 1.0 - WorstWinding, 0.0);
		R.Near("SaucerMesh: unit normals", WorstUnit, 1e-5);
		R.True("SaucerMesh: dense but bounded (smooth at 2 m, < 120k vertices)", Verts > 20000 && Verts < 120000);

		// Left-handed winding is the exact mirror.
		const std::vector<Section> Lh = BuildHull(64, false);
		int Deg = 0;
		R.Near("SaucerMesh: left-handed build winds the other way", WindingAgreement(Lh[UpperHull], Deg), 0.0);

		// Geometry matches the flight model (gear, hull contact points, diameter).
		const AV::Saucer::SaucerSpec Spec = AV::Saucer::MakeGasGiantSaucerSpec();
		const Dimensions D;
		R.Near("SaucerMesh: rim radius = flight-model diameter / 2 (m)", std::fabs(MaxR - 0.5 * Spec.Diameter), 1e-4);
		R.Near("SaucerMesh: belly at the hull contact point (m)", std::fabs(MinZ - D.BellyZ), 1e-4);
		R.Near("SaucerMesh: dome apex (m)", std::fabs(MaxZ - D.CanopyTopZ), 1e-4);
		double LowestHullPoint = 1e9, HighestHullPoint = -1e9;
		for (int I = 0; I < Spec.NumContacts; ++I)
		{
			const AV::Flight::ContactSpec& C = Spec.Contacts[I];
			if (C.Kind == AV::Flight::ContactKind::Hull)
			{
				const double Z = (C.Attach + C.Dir * C.Length).Z;
				LowestHullPoint = Z < LowestHullPoint ? Z : LowestHullPoint;
				HighestHullPoint = Z > HighestHullPoint ? Z : HighestHullPoint;
			}
		}
		R.Near("SaucerMesh: flight-model belly contact on the mesh (m)", std::fabs(LowestHullPoint - D.BellyZ), 0.01);
		R.Near("SaucerMesh: flight-model dome contact on the mesh (m)", std::fabs(HighestHullPoint - D.CanopyTopZ), 0.01);
	}

	/** Neighbouring sections share their boundary rings, so the outer skin is closed. */
	inline void ClosedOutline(Reporter& R)
	{
		const Dimensions D;
		const double Step = 0.12;
		const std::vector<std::vector<ProfilePoint>> Chain = {UpperProfile(D, Step), RimProfile(D), LowerProfile(D, Step), DriveProfile(D), BellyProfile(D, Step)};
		double WorstGap = 0.0;
		for (size_t I = 0; I + 1 < Chain.size(); ++I)
		{
			const ProfilePoint& E = Chain[I].back();
			const ProfilePoint& S = Chain[I + 1].front();
			const double Gap = std::hypot(E.R - S.R, E.Z - S.Z);
			WorstGap = Gap > WorstGap ? Gap : WorstGap;
		}
		R.Near("SaucerMesh: outer skin closed at every section joint (m)", WorstGap, 1e-9);
		R.Near("SaucerMesh: belly closes on the axis (m)", std::fabs(Chain.back().back().R), 1e-12);
		R.Near("SaucerMesh: canopy closes on the axis (m)", std::fabs(CanopyProfile(D, 40).front().R), 1e-12);

		// The dome sits in the collar seat: its base inside the collar ring, below the collar top.
		const std::vector<ProfilePoint> Can = CanopyProfile(D, 40);
		const ProfilePoint& Base = Can.back();
		R.True("SaucerMesh: dome base seated in the collar", Base.R <= D.CollarRadius && Base.R >= D.CollarRadius - 0.1 && Base.Z <= D.CollarZ);
	}

	/** Shading is smooth: adjacent rings along a profile turn by small angles (no faceting). */
	inline void SmoothShading(Reporter& R)
	{
		const std::vector<Section> Hull = BuildHull(192, true);
		double WorstAround = 0.0, WorstAlong = 0.0;
		for (const Section& S : Hull)
		{
			if (S.Id == DriveRing)
			{
				continue; // the emitter groove has deliberate 5 cm fillets
			}
			// Around: one segment of 192 turns the normal by <= 360/192 deg.
			const size_t Np = S.Vertices.size() / (S.Id == CabinFloor ? 97u : 193u);
			for (size_t I = 0; I + 1 < S.Vertices.size(); ++I)
			{
				const Vertex& A = S.Vertices[I];
				const Vertex& B = S.Vertices[I + 1];
				const bool bSameRing = Np > 0 && (I + 1) % Np != 0;
				const double Cs = AV::Dot(Nrm(A), Nrm(B));
				const double Angle = std::acos(Cs > 1.0 ? 1.0 : (Cs < -1.0 ? -1.0 : Cs)) * (180.0 / Pi);
				if (bSameRing)
				{
					WorstAlong = Angle > WorstAlong ? Angle : WorstAlong;
				}
				if (I + Np < S.Vertices.size())
				{
					const double D2 = AV::Dot(Nrm(A), Nrm(S.Vertices[I + Np]));
					const double A2 = std::acos(D2 > 1.0 ? 1.0 : (D2 < -1.0 ? -1.0 : D2)) * (180.0 / Pi);
					WorstAround = A2 > WorstAround ? A2 : WorstAround;
				}
			}
		}
		R.True("SaucerMesh: normals turn <= 1.9 deg per segment around", WorstAround <= 1.9);
		R.True("SaucerMesh: normals turn <= 12 deg per step along the profile", WorstAlong <= 12.0);
	}

	/** Outward-facing skin: the outer sections' normals point away from the hull's centre. */
	inline void OutwardNormals(Reporter& R)
	{
		const std::vector<Section> Hull = BuildHull(96, true);
		bool bOut = true;
		for (const Section& S : Hull)
		{
			if (S.Id == DriveRing || S.Id == CabinFloor)
			{
				continue;
			}
			for (const Vertex& V : S.Vertices)
			{
				if (S.Id == UpperHull && std::hypot(V.Px, V.Py) < Dimensions().CollarRadius - 1e-6)
				{
					continue; // the collar fillet wall faces the dome seat, by design
				}
				// Measured from a point on the axis near the section (dome from its base, hull from 0).
				const DVec3 C{0.0, 0.0, S.Id == Canopy ? Dimensions().CanopyBaseZ : 0.0};
				bOut = bOut && Dot(Nrm(V), Pos(V) - C) > -1e-6;
			}
		}
		R.True("SaucerMesh: hull and dome normals point outward", bOut);
		const Section& Floor = Hull[CabinFloor];
		R.True("SaucerMesh: cabin floor faces up", Floor.Vertices.front().Nz > 0.99f && Floor.Vertices.back().Nz > 0.99f);
		const Section& Drive = Hull[DriveRing];
		double MinNz = 1.0;
		for (const Vertex& V : Drive.Vertices)
		{
			MinNz = V.Nz < MinNz ? V.Nz : MinNz;
		}
		R.True("SaucerMesh: emitter groove roof faces down", MinNz < -0.99);
	}

	/** Small parts: legs and the console box wind with their normals too. */
	inline void Parts(Reporter& R)
	{
		int Deg = 0;
		const Section Leg = Cylinder("Leg", 7, 0.12, 1.35, 0.03, 32, true);
		R.Near("SaucerMesh: leg cylinder winding", 1.0 - WindingAgreement(Leg, Deg), 0.0);
		bool bOut = true;
		for (const Vertex& V : Leg.Vertices)
		{
			const DVec3 C{0.0, 0.0, -0.675};
			bOut = bOut && Dot(Nrm(V), Pos(V) - C) > -1e-6;
		}
		R.True("SaucerMesh: leg cylinder normals outward", bOut);
		const Section Box = RoundedBox("Console", 7, 0.5, 0.3, 0.2, 6.0, 12, true);
		R.Near("SaucerMesh: rounded box winding", 1.0 - WindingAgreement(Box, Deg), 0.0);
		const std::vector<DVec3> Cp = CollisionPoints();
		double MaxR = 0.0;
		for (const DVec3& P : Cp)
		{
			MaxR = std::hypot(P.X, P.Y) > MaxR ? std::hypot(P.X, P.Y) : MaxR;
		}
		R.Near("SaucerMesh: collision hull spans the rim (m)", std::fabs(MaxR - Dimensions().RimRadius), 1e-9);

		// Wormhole mouth and throat.
		const Section Ring = Torus("Mouth", 8, 18.0, 0.9, 96, 16, true);
		R.Near("SaucerMesh: wormhole torus winding", 1.0 - WindingAgreement(Ring, Deg), 0.0);
		bool bRingOut = true;
		for (const Vertex& V : Ring.Vertices)
		{
			const double Rxy = std::hypot(V.Px, V.Py);
			const DVec3 Tube{V.Px / (Rxy > 0.0 ? Rxy : 1.0) * 18.0, V.Py / (Rxy > 0.0 ? Rxy : 1.0) * 18.0, 0.0};
			bRingOut = bRingOut && Dot(Nrm(V), Pos(V) - Tube) > 0.0;
		}
		R.True("SaucerMesh: wormhole torus normals point out of the tube", bRingOut);
		const Section Throat = Lens("Throat", 9, 17.5, 0.2, 96, true);
		R.Near("SaucerMesh: wormhole throat winding", 1.0 - WindingAgreement(Throat, Deg), 0.0);
		bool bThroatOut = true;
		for (const Vertex& V : Throat.Vertices)
		{
			bThroatOut = bThroatOut && (std::fabs(V.Pz) < 1e-9 || V.Nz * V.Pz > 0.0);
		}
		R.True("SaucerMesh: wormhole throat faces both ways", bThroatOut);
	}

	/** The disc's 7 m rim never reaches over the way straight ahead of the player. */
	inline void ParkedBeside(Reporter& R)
	{
		using AV::Parking::InWalkingLane;
		bool bClear = true;
		int Free = 0;
		for (double D = 20.0; D <= 90.0; D += 10.0)
		{
			for (int K = 0; K < 360; ++K)
			{
				const double A = K * TwoPi / 360.0;
				if (!InWalkingLane(D, A))
				{
					++Free;
					bClear = bClear && (std::cos(A) <= 0.0 || D * std::fabs(std::sin(A)) - Dimensions().RimRadius >= 6.9);
				}
			}
		}
		R.True("Parking: the way ahead stays clear by the saucer's rim and more", bClear);
		R.True("Parking: most places around the player are still allowed", Free > 8 * 360 * 6 / 10);
		R.True("Parking: straight ahead is in the way, behind is not", InWalkingLane(20.0, 0.0) && !InWalkingLane(20.0, Pi));
	}

	inline void RunAll(Reporter& R)
	{
		HullSections(R);
		ClosedOutline(R);
		SmoothShading(R);
		OutwardNormals(R);
		Parts(R);
		ParkedBeside(R);
	}
} // namespace AV::Tests::SaucerMesh
