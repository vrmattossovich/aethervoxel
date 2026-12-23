// Copyright AetherVoxel. All rights reserved.
//
// AVRocketDetailMeshTestCases.h — the rocket's generated detail: sound geometry, parts that sit on
// the hull and inside the cabin, feet where the contact solver has them, and a clear crew view.

#pragma once

#include "Pure/AVRocketDetailMesh.h"
#include "Pure/Tests/AVAircraftMeshTestCases.h" // At, Extent, WrongWinding, Blocked

#include <cmath>

namespace AV::Tests::RocketDetail
{
	using namespace AV::Rocket::DetailMesh;
	using AircraftMesh::At;
	using AircraftMesh::Blocked;
	using AircraftMesh::Extent;
	using AircraftMesh::WrongWinding;

	/** Greatest distance from the vehicle's axis among the vertices between two stations. */
	inline double WidestBetween(const Section& S, double X0, double X1)
	{
		double Widest = 0.0;
		for (const HS::Vertex& V : S.Vertices)
		{
			if (V.Px >= X0 && V.Px <= X1) { Widest = std::fmax(Widest, std::sqrt(static_cast<double>(V.Py) * V.Py + static_cast<double>(V.Pz) * V.Pz)); }
		}
		return Widest;
	}

	inline void RunAll(Reporter& R)
	{
		namespace RM = AV::Rocket::Mesh;
		const AV::Rocket::RocketSpec S = AV::Rocket::MakeKestrelSpec();
		const AV::Rocket::StageSpec& Sh = S.Stages[S.ShipIndex()];
		const RocketDetailSet M = BuildRocketDetails(S, true), L = BuildRocketDetails(S, false);
		const Section* Right[] = {&M.Ship, &M.ShipLegs, &M.Booster, &M.Cabin, &M.ShipBell, &M.BoosterBell};
		const Section* Left[] = {&L.Ship, &L.ShipLegs, &L.Booster, &L.Cabin, &L.ShipBell, &L.BoosterBell};
		int Bad = 0;
		size_t Triangles = 0;
		bool bSound = true;
		double WorstNormal = 0.0;
		for (int I = 0; I < 6; ++I)
		{
			Bad += WrongWinding(*Right[I], 1.0) + WrongWinding(*Left[I], -1.0);
			Triangles += Right[I]->Triangles.size() / 3;
			bSound = bSound && !Right[I]->Triangles.empty();
			for (const int32_t T : Right[I]->Triangles) { bSound = bSound && T >= 0 && static_cast<size_t>(T) < Right[I]->Vertices.size(); }
			for (const HS::Vertex& V : Right[I]->Vertices)
			{
				bSound = bSound && std::isfinite(V.Px + V.Py + V.Pz + V.Tx + V.Ty + V.Tz + V.U0 + V.V0 + V.U1 + V.V1);
				WorstNormal = std::fmax(WorstNormal, std::fabs(HS::NrmOf(V).Length() - 1.0));
			}
		}
		R.Near("RocketDetail: every triangle winds with its normals, both ways", Bad, 0.0);
		R.True("RocketDetail: finite vertices, indices in range", bSound);
		R.Near("RocketDetail: unit normals", WorstNormal, 1e-4);
		R.True("RocketDetail: bounded (< 400k triangles)", Triangles < 400000);

		// A shallow layer on the hull, and feet above where the contact solver has the ground.
		R.True("RocketDetail: the shuttle's detail stays within 35 cm of its hull", WidestBetween(M.Ship, 0.5, Sh.TopX) < Sh.Radius + 0.35);
		R.True("RocketDetail: the shuttle's detail stays between base and nose", Extent(M.Ship).Max.X < Sh.TopX && Extent(M.Ship).Min.X > Sh.BaseX - 1.0);
		const double ShipFoot = Extent(M.ShipLegs).Min.X - AV::Rocket::FootX(S, S.ShipIndex()), BoosterFoot = Extent(M.Booster).Min.X - AV::Rocket::FootX(S, 0);
		R.True("RocketDetail: foot parts sit on the pads, never below the contact plane", ShipFoot >= 0.0 && ShipFoot < 0.10 && BoosterFoot >= 0.0 && BoosterFoot < 0.10);

		// Cabin: inside the hull, between its bulkheads.
		double Out = 0.0;
		for (const HS::Vertex& V : M.Cabin.Vertices)
		{
			Out = std::fmax(Out, std::sqrt(static_cast<double>(V.Py) * V.Py + static_cast<double>(V.Pz) * V.Pz) - (RM::ShipRadiusAt(Sh, V.Px) - 0.02));
		}
		R.Near("RocketDetail: the cabin stays inside the hull", Out, 0.0);
		const Extent Room(M.Cabin);
		R.True("RocketDetail: the cabin stays between its bulkheads", Room.Min.X > S.CabinX - RM::CabinBelow - 0.05 && Room.Max.X < S.CabinX + RM::CabinAbove + 0.05);

		// AAVRocket's Head sees the displays (1.2 cm proud of the panel), every lever and out of every window.
		const DVec3 Eye{S.CabinX, 0.0, 0.25};
		const PanelFrame F = MakePanelFrame(S);
		bool bDisplays = true, bLevers = true, bWindows = true;
		for (const double Y : {-0.42, -0.21, 0.0, 0.21, 0.42}) { for (const double U : {-0.10, 0.03, 0.16}) { bDisplays = bDisplays && !Blocked(M.Cabin, Eye, F.Centre + F.Face * 0.012 + F.Left * Y + F.Up * U); } }
		for (const double Y : LeverY) { bLevers = bLevers && !Blocked(M.Cabin, Eye, F.Centre + F.Face * 0.015 + F.Left * Y + F.Up * LeverZ); }
		for (int I = 0; I < RM::NumCabinWindows; ++I)
		{
			const double Th = RM::CabinWindowAngle(I);
			const DVec3 Far = DVec3{S.CabinX + 0.1, 0.0, 0.0} + DVec3{0.0, std::cos(Th), std::sin(Th)} * 1.6;
			bWindows = bWindows && !Blocked(M.Cabin, Eye, Far) && !Blocked(M.Ship, Eye, Far);
		}
		R.True("RocketDetail: nothing between the pilot's eye and the displays", bDisplays);
		R.True("RocketDetail: every lever can be seen and aimed at", bLevers);
		R.True("RocketDetail: clear view through every window", bWindows);
	}
} // namespace AV::Tests::RocketDetail
