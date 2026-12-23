// Copyright AetherVoxel. All rights reserved.
//
// AVAircraftMeshTestCases.h — the generated aircraft: sound geometry in every section (winding,
// normals, indices, finishes) and agreement with the flight model and the cockpit (span, propeller
// clearance, wheels where the contact solver has them, folded gear inside the skin, hinge lines,
// a clear view from the pilot's head to the displays).

#pragma once

#include "Pure/AVAircraftMesh.h"
#include "Pure/Tests/AVCoreTestCases.h" // Reporter

#include <cmath>
#include <vector>

namespace AV::Tests::AircraftMesh
{
	using namespace AV::Flight;
	using namespace AV::Flight::Mesh;

	inline DVec3 At(const Vertex& V) { return {V.Px, V.Py, V.Pz}; }

	struct Extent
	{
		DVec3 Min{1e9, 1e9, 1e9}, Max{-1e9, -1e9, -1e9};

		explicit Extent(const Section& S)
		{
			for (const Vertex& V : S.Vertices)
			{
				Min = {std::fmin(Min.X, V.Px), std::fmin(Min.Y, V.Py), std::fmin(Min.Z, V.Pz)};
				Max = {std::fmax(Max.X, V.Px), std::fmax(Max.Y, V.Py), std::fmax(Max.Z, V.Pz)};
			}
		}
	};

	/** Triangles (not slivers) whose winding opposes their vertex normals. */
	inline int WrongWinding(const Section& S, double Sign)
	{
		int Bad = 0;
		for (size_t T = 0; T + 2 < S.Triangles.size(); T += 3)
		{
			const Vertex& A = S.Vertices[static_cast<size_t>(S.Triangles[T])];
			const Vertex& B = S.Vertices[static_cast<size_t>(S.Triangles[T + 1])];
			const Vertex& C = S.Vertices[static_cast<size_t>(S.Triangles[T + 2])];
			const DVec3 G = Cross(At(B) - At(A), At(C) - At(A)) * Sign;
			const DVec3 N{static_cast<double>(A.Nx) + B.Nx + C.Nx, static_cast<double>(A.Ny) + B.Ny + C.Ny, static_cast<double>(A.Nz) + B.Nz + C.Nz};
			if (G.Length() > 1e-8 && Dot(G, N) < -1e-3 * G.Length()) { ++Bad; }
		}
		return Bad;
	}

	inline std::vector<const Section*> AllSections(const AircraftMeshSet& M)
	{
		std::vector<const Section*> All = {&M.Airframe, &M.Details, &M.Cockpit, &M.CanopyFrame, &M.CanopyGlass, &M.Spinner, &M.Blades,
			&M.PropDisc, &M.WellsOpen, &M.WellsClosed};
		for (const Section& S : M.Surfaces) { All.push_back(&S); }
		for (const GearMesh& G : M.Gear)
		{
			All.push_back(&G.Upper);
			All.push_back(&G.Lower);
			All.push_back(&G.Wheel);
		}
		return All;
	}

	inline void Geometry(Reporter& R)
	{
		const AircraftSpec Spec = MakeLightSportSpec();
		const AircraftMeshSet M = BuildAircraftMeshes(Spec, true);
		int Bad = 0;
		double WorstNormal = 0.0;
		bool bIndices = true, bFinite = true, bFinishes = true;
		size_t Triangles = 0;
		for (const Section* S : AllSections(M))
		{
			Bad += WrongWinding(*S, 1.0);
			Triangles += S->Triangles.size() / 3;
			bIndices = bIndices && !S->Triangles.empty() && S->Triangles.size() % 3 == 0;
			for (const int32_t I : S->Triangles) { bIndices = bIndices && I >= 0 && static_cast<size_t>(I) < S->Vertices.size(); }
			for (const Vertex& V : S->Vertices)
			{
				const DVec3 N{V.Nx, V.Ny, V.Nz};
				WorstNormal = std::fmax(WorstNormal, std::fabs(N.Length() - 1.0));
				bFinite = bFinite && std::isfinite(V.Px + V.Py + V.Pz + V.Nx + V.Ny + V.Nz + V.Tx + V.Ty + V.Tz + V.U0 + V.V0 + V.U1 + V.V1);
				const double F = static_cast<double>(V.B) * 32.0;
				bFinishes = bFinishes && std::fabs(F - std::round(F)) < 1e-3 && F > -0.5 && F < static_cast<double>(Finish::Count) - 0.5;
			}
		}
		R.True("AircraftMesh: every section has triangles, indices in range", bIndices);
		R.True("AircraftMesh: every position, normal, tangent and coordinate is finite", bFinite);
		R.True("AircraftMesh: every vertex names a finish", bFinishes);
		R.Near("AircraftMesh: every triangle winds with its normals (right-handed)", Bad, 0.0);
		R.Near("AircraftMesh: unit normals", WorstNormal, 1e-4);
		R.True("AircraftMesh: dense but bounded (150k to 400k triangles)", Triangles > 150000 && Triangles < 400000);

		const AircraftMeshSet L = BuildAircraftMeshes(Spec, false);
		int BadLeft = 0;
		for (const Section* S : AllSections(L)) { BadLeft += WrongWinding(*S, -1.0); }
		R.Near("AircraftMesh: Unreal's build is the exact mirror winding", BadLeft, 0.0);

		// The fallback without the vehicle material: one section per finish, nothing lost.
		std::vector<Finish> Names;
		size_t Split = 0;
		bool bPure = true;
		const std::vector<Section> Parts = AV::HardSurface::SplitByFinish(M.Cockpit, Names);
		for (size_t I = 0; I < Parts.size(); ++I)
		{
			Split += Parts[I].Triangles.size();
			for (const Vertex& V : Parts[I].Vertices)
			{
				bPure = bPure && static_cast<int>(V.B * 32.0f + 0.5f) == static_cast<int>(Names[I]);
			}
		}
		R.True("AircraftMesh: splitting by finish keeps every triangle, one finish each", bPure && Split == M.Cockpit.Triangles.size() && Names.size() == Parts.size());
	}

	inline void MatchesTheFlightModel(Reporter& R)
	{
		const AircraftSpec S = MakeLightSportSpec();
		const AircraftMeshSet M = BuildAircraftMeshes(S, true);
		const Extent Air(M.Airframe), Prop(M.Blades);
		R.Near("AircraftMesh: wing span is the aero model's", std::fabs((Air.Max.Y - Air.Min.Y) - S.Span), 0.15);
		R.Near("AircraftMesh: propeller radius", std::fabs(std::fmax(Prop.Max.Z, -Prop.Min.Z) - PropRadius), 0.03);

		// Gear: the tyre's lowest point touches where the solver's contact does, at rest and compressed.
		double Worst = 0.0, GroundZ = 0.0;
		bool bFolded = true;
		size_t Leg = 0;
		for (int I = 0; I < S.NumContacts; ++I)
		{
			const ContactSpec& C = S.Contacts[I];
			if (C.Kind != ContactKind::Gear || Leg >= M.Gear.size()) { continue; }
			const Extent Tyre(M.Gear[Leg].Wheel);
			for (const double Comp : {0.0, 0.08})
			{
				const DVec3 Foot = PoseGear(C, 1.0, Comp).Wheel + DVec3{0.0, 0.0, Tyre.Min.Z};
				Worst = std::fmax(Worst, (Foot - (C.Attach + C.Dir * (C.Length - Comp))).Length());
			}
			GroundZ = std::fmin(GroundZ, C.Attach.Z - C.Length);
			// Folded: the whole wheel is above the belly or the wing's lower skin, within the outline.
			const GearPose Up = PoseGear(C, 0.0, 0.0);
			for (const Vertex& V : M.Gear[Leg].Wheel.Vertices)
			{
				const DVec3 P = Up.Wheel + Up.Leg.Rotate(At(V));
				bFolded = bFolded && P.Z > -0.75 && P.Z < SillZ;
			}
			++Leg;
		}
		R.True("AircraftMesh: one leg per gear contact", Leg == M.Gear.size() && Leg == 3);
		R.Near("AircraftMesh: tyres touch the ground where the contact solver does", Worst, 0.01);
		R.True("AircraftMesh: folded wheels stay between the belly and the sill", bFolded);
		R.True("AircraftMesh: propeller clears the ground by more than 15 cm", Prop.Min.Z - GroundZ > 0.15);

		// Control surfaces: hinge just behind the rounded leading edge, the panel behind it.
		bool bBehind = true;
		for (int I = 0; I < NumSurfaces; ++I)
		{
			const Extent E(M.Surfaces[I]);
			bBehind = bBehind && E.Max.X < 0.08 && E.Min.X < -0.2 && E.Min.X > -0.6;
			DVec3 Pivot;
			DQuat Rest;
			SurfaceHinge(I, Pivot, Rest);
			bBehind = bBehind && std::fabs(Rest.W * Rest.W + Rest.X * Rest.X + Rest.Y * Rest.Y + Rest.Z * Rest.Z - 1.0) < 1e-9;
		}
		R.True("AircraftMesh: control surfaces trail their hinge lines", bBehind);
	}

	/** Does segment A-B cross a triangle of S (outside its first and last centimetre)? */
	inline bool Blocked(const Section& S, const DVec3& A, const DVec3& B)
	{
		const DVec3 D = B - A;
		const double End = 1.0 - 0.01 / D.Length();
		for (size_t T = 0; T + 2 < S.Triangles.size(); T += 3)
		{
			const DVec3 P0 = At(S.Vertices[static_cast<size_t>(S.Triangles[T])]);
			const DVec3 E1 = At(S.Vertices[static_cast<size_t>(S.Triangles[T + 1])]) - P0;
			const DVec3 E2 = At(S.Vertices[static_cast<size_t>(S.Triangles[T + 2])]) - P0;
			const DVec3 H = Cross(D, E2);
			const double Det = Dot(E1, H);
			if (std::fabs(Det) < 1e-14) { continue; }
			const DVec3 Q = A - P0;
			const double U = Dot(Q, H) / Det;
			const DVec3 K = Cross(Q, E1);
			const double V = Dot(D, K) / Det, Time = Dot(E2, K) / Det;
			if (U >= 0.0 && V >= 0.0 && U + V <= 1.0 && Time > 0.01 && Time < End) { return true; }
		}
		return false;
	}

	inline void PilotView(Reporter& R)
	{
		const AircraftMeshSet M = BuildAircraftMeshes(MakeLightSportSpec(), true);
		const DVec3 Eye{0.45, 0.0, 0.82}; // AAVAircraft's Head
		bool bDisplays = true;
		for (const double Y : {-0.40, -0.20, 0.0, 0.20, 0.40})
		{
			for (const double Z : {0.48, 0.58, 0.66})
			{
				bDisplays = bDisplays && !Blocked(M.Cockpit, Eye, {1.185, Y, Z});
			}
		}
		R.True("AircraftMesh: nothing between the pilot's eye and the displays", bDisplays);
		bool bLevers = true;
		for (const double Y : {-0.38, -0.30, -0.18, -0.08, 0.18, 0.28, 0.38}) { bLevers = bLevers && !Blocked(M.Cockpit, Eye, {1.175, Y, 0.415}); }
		R.True("AircraftMesh: every panel lever can be seen and aimed at", bLevers);
		const DVec3 Ahead{30.0, 0.0, 0.82 - 29.55 * std::tan(4.0 * Pi / 180.0)};
		R.True("AircraftMesh: the pilot sees over the nose, 4 degrees down", !Blocked(M.Cockpit, Eye, Ahead) && !Blocked(M.Airframe, Eye, Ahead));
	}

	inline void RunAll(Reporter& R)
	{
		Geometry(R);
		MatchesTheFlightModel(R);
		PilotView(R);
	}
} // namespace AV::Tests::AircraftMesh
