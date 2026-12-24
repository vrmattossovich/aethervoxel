// Copyright AetherVoxel. All rights reserved.
//
// AVRocketMeshTestCases.h — the generated Kestrel meshes: winding agrees with the normals in every
// section, unit normals, and the geometry matches the flight model (stage radii and lengths, bell
// exit radius, leg feet where the contact solver puts them, flap hinge lines, tile mask on the belly).

#pragma once

#include "Pure/AVRocketDetailMesh.h"
#include "Pure/AVRocketMesh.h"
#include "Pure/Tests/AVCoreTestCases.h" // Reporter

#include <cmath>
#include <vector>

namespace AV::Tests::RocketMesh
{
	using namespace AV::Rocket;
	using namespace AV::Rocket::Mesh;

	/** Fraction of non-degenerate triangles whose (b - a) x (c - a) agrees with the vertex normals. */
	inline double Winding(const Section& S)
	{
		int Good = 0, Total = 0;
		for (size_t T = 0; T + 2 < S.Triangles.size(); T += 3)
		{
			const Vertex& A = S.Vertices[static_cast<size_t>(S.Triangles[T])];
			const Vertex& B = S.Vertices[static_cast<size_t>(S.Triangles[T + 1])];
			const Vertex& C = S.Vertices[static_cast<size_t>(S.Triangles[T + 2])];
			const DVec3 G = Cross(PosOf(B) - PosOf(A), PosOf(C) - PosOf(A));
			if (G.Length() < 1e-10)
			{
				continue; // revolved apexes collapse to lines
			}
			++Total;
			Good += Dot(G, NrmOf(A) + NrmOf(B) + NrmOf(C)) > 0.0 ? 1 : 0;
		}
		return Total > 0 ? static_cast<double>(Good) / Total : 0.0;
	}

	inline bool IndicesOk(const Section& S)
	{
		for (const int32_t I : S.Triangles)
		{
			if (I < 0 || static_cast<size_t>(I) >= S.Vertices.size()) { return false; }
		}
		return !S.Triangles.empty() && S.Triangles.size() % 3 == 0;
	}

	inline double WorstNormal(const Section& S)
	{
		double W = 0.0;
		for (const Vertex& V : S.Vertices) { W = std::fmax(W, std::fabs(NrmOf(V).Length() - 1.0)); }
		return W;
	}

	inline void Bounds(const Section& S, double& MinX, double& MaxX, double& MaxR)
	{
		MinX = 1e9; MaxX = -1e9; MaxR = 0.0;
		for (const Vertex& V : S.Vertices)
		{
			MinX = std::fmin(MinX, V.Px);
			MaxX = std::fmax(MaxX, V.Px);
			MaxR = std::fmax(MaxR, std::sqrt(V.Py * V.Py + V.Pz * V.Pz));
		}
	}

	inline void Sections(Reporter& R)
	{
		const RocketSpec S = MakeKestrelSpec();
		const RocketMeshSet M = BuildRocketMeshes(S, 128, true);
		const Section* All[] = {&M.ShipHull, &M.ShipGlass, &M.ShipLegs, &M.ShipCabin, &M.BoosterHull, &M.BoosterFins, &M.BoosterFeet,
			&M.ShipEngine, &M.BoosterEngine, &M.Plume, &M.Flaps[0], &M.Flaps[1], &M.Flaps[2], &M.Flaps[3]};
		double WorstWinding = 1.0, WorstUnit = 0.0;
		bool bIdx = true;
		size_t Verts = 0;
		for (const Section* Sec : All)
		{
			WorstWinding = std::fmin(WorstWinding, Winding(*Sec));
			WorstUnit = std::fmax(WorstUnit, WorstNormal(*Sec));
			bIdx = bIdx && IndicesOk(*Sec);
			Verts += Sec->Vertices.size();
		}
		R.True("RocketMesh: every section has triangles, indices in range", bIdx);
		R.Near("RocketMesh: every triangle winds with its normals (right-handed)", 1.0 - WorstWinding, 0.0);
		R.Near("RocketMesh: unit normals", WorstUnit, 1e-4);
		R.True("RocketMesh: dense but bounded (< 200k vertices)", Verts > 20000 && Verts < 200000);

		// The UE winding (left-handed front faces) is the exact mirror.
		const RocketMeshSet L = BuildRocketMeshes(S, 32, false);
		R.Near("RocketMesh: left-handed build winds the other way", Winding(L.ShipHull), 0.0);
	}

	inline void MatchesTheFlightModel(Reporter& R)
	{
		const RocketSpec S = MakeKestrelSpec();
		const RocketMeshSet M = BuildRocketMeshes(S, 128, true);
		const StageSpec& Sh = S.Stages[1];
		const StageSpec& B = S.Stages[0];
		double MinX = 0.0, MaxX = 0.0, MaxR = 0.0;
		Bounds(M.ShipHull, MinX, MaxX, MaxR);
		R.Near("RocketMesh: shuttle runs from its base to its nose", std::fabs(MinX - Sh.BaseX) + std::fabs(MaxX - Sh.TopX), 1e-3);
		R.Near("RocketMesh: shuttle radius", std::fabs(MaxR - Sh.Radius), 1e-3);
		Bounds(M.BoosterHull, MinX, MaxX, MaxR);
		R.Near("RocketMesh: booster runs from its base to the interstage lip", std::fabs(MinX - B.BaseX) + std::fabs(MaxX - B.TopX), 1e-3);
		R.Near("RocketMesh: booster radius", std::fabs(MaxR - B.Radius), 1e-3);
		Bounds(M.ShipEngine, MinX, MaxX, MaxR);
		R.Near("RocketMesh: shuttle bell exit plane and radius", std::fabs(MinX - (Sh.Engine.ExitX - Sh.Engine.GimbalX)) + std::fabs(MaxR - Sh.Engine.ExitRadius), 0.01);
		R.True("RocketMesh: three shuttle engines, four booster engines", M.ShipEngineMounts.size() == 3 && M.BoosterEngineMounts.size() == 4);
		bool bInside = true;
		for (const DVec3& P : M.ShipEngineMounts)
		{
			bInside = bInside && std::sqrt(P.Y * P.Y + P.Z * P.Z) + Sh.Engine.ExitRadius < Sh.Radius;
		}
		R.True("RocketMesh: the bells fit inside the shuttle's base", bInside);
		// Legs: the lowest leg vertex is where the contact solver's feet are.
		Bounds(M.ShipLegs, MinX, MaxX, MaxR);
		R.Near("RocketMesh: shuttle feet at the contact feet", std::fabs(MinX - FootX(S, 1)), 0.08);
		Bounds(M.BoosterFeet, MinX, MaxX, MaxR);
		R.Near("RocketMesh: booster feet at the contact feet", std::fabs(MinX - FootX(S, 0)), 0.1);
		// What a walker meets around the feet lies inside the outline their stop distance comes from, and close to it.
		{
			const DetailMesh::RocketDetailSet D = DetailMesh::BuildRocketDetails(S);
			for (int First = 0; First < 2; ++First)
			{
				double Seen = 0.0;
				const auto Add = [&](const Section& Part, const DVec3& At)
				{
					for (const Vertex& V : Part.Vertices)
					{
						const double Above = V.Px + At.X - FootX(S, First);
						if (Above > -0.3 && Above < 2.4) { Seen = std::fmax(Seen, std::hypot(V.Py + At.Y, V.Pz + At.Z)); }
					}
				};
				const DVec3 Here{0.0, 0.0, 0.0};
				if (First == 0) { Add(M.BoosterHull, Here); Add(M.BoosterFins, Here); Add(M.BoosterFeet, Here); Add(D.Booster, Here); }
				else { Add(M.ShipHull, Here); Add(M.ShipLegs, Here); Add(D.Ship, Here); Add(D.ShipLegs, Here); }
				for (const DVec3& P : First == 0 ? M.BoosterEngineMounts : M.ShipEngineMounts) { Add(First == 0 ? M.BoosterEngine : M.ShipEngine, P); }
				const double Outline = FootOutline(S, First);
				R.True(First == 0 ? "RocketMesh: booster fits its foot outline" : "RocketMesh: shuttle fits its foot outline", Seen <= Outline && Seen > Outline - 0.2);
			}
		}
		// Tiles: on the belly, not on the dorsal side.
		double BellyA = 0.0, DorsalA = 0.0;
		int Nb = 0, Nd = 0;
		for (const Vertex& V : M.ShipHull.Vertices)
		{
			if (V.Px > 2.0 && V.Px < 9.0)
			{
				if (V.Pz < -1.2f) { BellyA += V.A; ++Nb; }
				if (V.Pz > 1.2f) { DorsalA += V.A; ++Nd; }
			}
		}
		R.True("RocketMesh: tiles on the belly, steel on the back", Nb > 0 && Nd > 0 && BellyA / Nb > 0.99 && DorsalA / Nd < 0.01);
		// Flaps: area from the mesh's planform, hinge on the hull, fold rotates toward the dorsal side.
		for (int I = 0; I < NumFlaps; ++I)
		{
			double Chord = 0.0, Span = 0.0;
			FlapSize(S.Flaps, I, Chord, Span);
			const double Area = I < 2 ? S.Flaps.ForeArea : S.Flaps.AftArea;
			R.Near("RocketMesh: flap planform matches the aero area", std::fabs(Chord * Span - Area) / Area, 1e-9);
		}
		DVec3 Pivot;
		DQuat Q;
		FlapPlacement(S, 3, 1.0, Pivot, Q);
		const DVec3 Out = Q.Rotate({0.0, 1.0, 0.0});
		R.True("RocketMesh: deployed aft right flap sticks straight out to +Y", Out.Y > 0.999 && std::fabs(Pivot.Y - Sh.Radius) < 1e-6);
		FlapPlacement(S, 0, S.Flaps.MinExposure, Pivot, Q);
		const DVec3 Folded = Q.Rotate({0.0, 1.0, 0.0});
		R.True("RocketMesh: folded left flap lies up toward the dorsal side", Folded.Z > 0.9 && Folded.Y < 0.0 && Pivot.Y < 0.0);
		// Windows sit on the dorsal side at the cabin.
		Bounds(M.ShipGlass, MinX, MaxX, MaxR);
		double MinZ = 1e9;
		for (const Vertex& V : M.ShipGlass.Vertices) { MinZ = std::fmin(MinZ, V.Pz); }
		R.True("RocketMesh: cabin windows at the cabin, on the dorsal side", std::fabs(0.5 * (MinX + MaxX) - S.CabinX) < 0.3 && MinZ > 0.0);
	}

	/** Does the ray from O along unit D hit any triangle of S (Möller–Trumbore, both sides)? */
	inline bool RayHits(const Section& S, const DVec3& O, const DVec3& D, double MaxT)
	{
		for (size_t T = 0; T + 2 < S.Triangles.size(); T += 3)
		{
			const DVec3 A = PosOf(S.Vertices[static_cast<size_t>(S.Triangles[T])]);
			const DVec3 E1 = PosOf(S.Vertices[static_cast<size_t>(S.Triangles[T + 1])]) - A;
			const DVec3 E2 = PosOf(S.Vertices[static_cast<size_t>(S.Triangles[T + 2])]) - A;
			const DVec3 P = Cross(D, E2);
			const double Det = Dot(E1, P);
			if (std::fabs(Det) < 1e-12) { continue; }
			const DVec3 Tv = O - A;
			const double U = Dot(Tv, P) / Det;
			if (U < 0.0 || U > 1.0) { continue; }
			const DVec3 Qv = Cross(Tv, E1);
			const double V = Dot(D, Qv) / Det;
			if (V < 0.0 || U + V > 1.0) { continue; }
			const double Hit = Dot(E2, Qv) / Det;
			if (Hit > 1e-6 && Hit < MaxT) { return true; }
		}
		return false;
	}

	/** From the pilot's head the lining faces inward, closes the cabin and is open at every window. */
	inline void CabinView(Reporter& R)
	{
		const RocketSpec S = MakeKestrelSpec();
		const Section Cab = CabinShell(S, true);
		const DVec3 Head{S.CabinX, 0.0, 0.3};
		int Facing = 0, Total = 0;
		for (size_t T = 0; T + 2 < Cab.Triangles.size(); T += 3)
		{
			const Vertex& A = Cab.Vertices[static_cast<size_t>(Cab.Triangles[T])];
			Facing += Dot(NrmOf(A), Head - PosOf(A)) > 0.0 ? 1 : 0;
			++Total;
		}
		R.True("RocketMesh: cabin lining faces the pilot", Total > 1000 && Facing == Total);
		const StageSpec& Sh = S.Stages[S.ShipIndex()];
		const double Rr = ShipRadiusAt(Sh, S.CabinX);
		bool bOpen = true;
		for (int I = 0; I < NumCabinWindows; ++I)
		{
			const double Th = CabinWindowAngle(I);
			const DVec3 W{S.CabinX, Rr * std::cos(Th), Rr * std::sin(Th)};
			bOpen = bOpen && !RayHits(Cab, Head, (W - Head).Normalized(), 3.0);
		}
		R.True("RocketMesh: every window is open from the seat", bOpen);
		const DVec3 Closed[] = {{0.0, 0.0, -1.0}, {0.0, 1.0, 0.0}, {0.0, -1.0, 0.0}, {1.0, 0.0, 0.0}, {-1.0, 0.0, 0.0}};
		bool bWalls = true;
		for (int I = 0; I < 5; ++I) { bWalls = bWalls && RayHits(Cab, Head, Closed[I], 5.0); }
		R.True("RocketMesh: floor, ceiling and walls close the cabin elsewhere", bWalls);
	}

	inline void RunAll(Reporter& R)
	{
		Sections(R);
		MatchesTheFlightModel(R);
		CabinView(R);
	}
} // namespace AV::Tests::RocketMesh
