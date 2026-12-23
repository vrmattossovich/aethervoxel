// Copyright AetherVoxel. All rights reserved.
//
// AVSaucerDetailMeshTestCases.h — the saucer's generated detail: sound geometry, parts that sit on
// the hull and inside the dome, feet where the contact solver has them, and a clear pilot's view.

#pragma once

#include "Pure/AVSaucerDetailMesh.h"
#include "Pure/Tests/AVAircraftMeshTestCases.h" // At, Extent, WrongWinding, Blocked

#include <cmath>

namespace AV::Tests::SaucerDetail
{
	using namespace AV::Saucer::DetailMesh;
	using AircraftMesh::At;
	using AircraftMesh::Blocked;
	using AircraftMesh::Extent;
	using AircraftMesh::WrongWinding;

	inline void RunAll(Reporter& R)
	{
		const AV::Saucer::SaucerSpec S = AV::Saucer::MakeGasGiantSaucerSpec();
		const SaucerDetailSet M = BuildSaucerDetails(S, true), L = BuildSaucerDetails(S, false);
		const Section* Right[] = {&M.Exterior, &M.Cabin, &M.BaysOpen, &M.BaysClosed, &M.Leg};
		const Section* Left[] = {&L.Exterior, &L.Cabin, &L.BaysOpen, &L.BaysClosed, &L.Leg};
		int Bad = 0;
		size_t Triangles = 0;
		bool bSound = true;
		double WorstNormal = 0.0;
		for (int I = 0; I < 5; ++I)
		{
			Bad += WrongWinding(*Right[I], 1.0) + WrongWinding(*Left[I], -1.0);
			Triangles += Right[I]->Triangles.size() / 3;
			bSound = bSound && !Right[I]->Triangles.empty();
			for (const int32_t T : Right[I]->Triangles) { bSound = bSound && T >= 0 && static_cast<size_t>(T) < Right[I]->Vertices.size(); }
			for (const HM::Vertex& V : Right[I]->Vertices)
			{
				bSound = bSound && std::isfinite(V.Px + V.Py + V.Pz + V.Tx + V.Ty + V.Tz + V.U0 + V.V0 + V.U1 + V.V1);
				WorstNormal = std::fmax(WorstNormal, std::fabs(HS::NrmOf(V).Length() - 1.0));
			}
		}
		R.Near("SaucerDetail: every triangle winds with its normals, both ways", Bad, 0.0);
		R.True("SaucerDetail: finite vertices, indices in range", bSound);
		R.Near("SaucerDetail: unit normals", WorstNormal, 1e-4);
		R.True("SaucerDetail: bounded (< 450k triangles)", Triangles < 450000);

		// Exterior: a shallow layer on the hull; nothing far below the skin or standing tall.
		const HM::Dimensions D;
		const Extent Ext(M.Exterior), Leg(M.Leg);
		R.True("SaucerDetail: exterior stays within 6 cm of the rim and above the feet",
			Ext.Max.X < D.RimRadius + 0.06 && Ext.Max.Y < D.RimRadius + 0.06 && Ext.Min.Z > D.BellyZ - 0.09 && Ext.Max.Z < D.CanopyTopZ);
		// Cabin: inside the dome above its base, inside the collar below it.
		double Out = 0.0;
		for (const HM::Vertex& V : M.Cabin.Vertices)
		{
			const double Rho = std::sqrt(static_cast<double>(V.Px) * V.Px + static_cast<double>(V.Py) * V.Py);
			const double H = (V.Pz - D.CanopyBaseZ) / (D.CanopyTopZ - D.CanopyBaseZ);
			const double Limit = H <= 0.0 ? D.CanopyRadius : D.CanopyRadius * std::sqrt(std::fmax(0.0, 1.0 - H * H));
			Out = std::fmax(Out, Rho - Limit);
		}
		R.Near("SaucerDetail: the cabin fits under the dome", Out, 0.0);
		for (int I = 0; I < S.NumContacts; ++I)
		{
			if (S.Contacts[I].Kind == AV::Flight::ContactKind::Gear)
			{
				R.Near("SaucerDetail: the sole is at the contact length", std::fabs(Leg.Min.Z + S.Contacts[I].Length), 1e-3);
				break;
			}
		}
		R.True("SaucerDetail: the foot passes through its bay", Leg.Max.X < BayRadius && Leg.Min.X > -BayRadius && Leg.Max.Y < BayRadius);

		// The shut doors, their split and beads face down, out of the hull: a patch facing in would be invisible.
		int Inward = 0;
		DVec3 Bay;
		for (int I = 0; I < S.NumContacts; ++I) { if (S.Contacts[I].Kind == AV::Flight::ContactKind::Gear) { Bay = S.Contacts[I].Attach; break; } }
		for (const HM::Vertex& V : M.BaysClosed.Vertices)
		{
			const double Rho = std::sqrt((V.Px - Bay.X) * (V.Px - Bay.X) + (V.Py - Bay.Y) * (V.Py - Bay.Y));
			const int F = static_cast<int>(std::lround(V.B * 32.0f));
			Inward += Rho < 0.30 && (F == static_cast<int>(HS::Finish::BareMetal) || F == static_cast<int>(HS::Finish::Placard) || F == static_cast<int>(HS::Finish::Accent) || F == static_cast<int>(HS::Finish::Cavity)) && V.Nz > 0.0f ? 1 : 0;
		}
		R.Near("SaucerDetail: the shut leg doors face out of the hull", Inward, 0.0);

		// AAVSaucer's Head sees the text columns, every lever, and out over the console.
		const DVec3 Eye{-0.35, 0.0, 1.95};
		bool bClear = true;
		for (const double Y : {-0.62, -0.40, -0.18, 0.0, 0.18, 0.40, 0.62}) { for (const double Z : {1.40, 1.50, 1.59}) { bClear = bClear && !Blocked(M.Cabin, Eye, {0.615, Y, Z}); } }
		R.True("SaucerDetail: nothing between the pilot's eye and the instruments", bClear);
		bool bLevers = true;
		for (const double Y : {-0.40, -0.20, 0.0, 0.20, 0.40}) { bLevers = bLevers && !Blocked(M.Cabin, Eye, {0.60, Y, LeverZ}); }
		R.True("SaucerDetail: every lever can be seen and aimed at", bLevers);
		R.True("SaucerDetail: clear view ahead, 10 degrees down", !Blocked(M.Cabin, Eye, Eye + DVec3{20.0, 0.0, -20.0 * std::tan(10.0 * Pi / 180.0)}));
	}
} // namespace AV::Tests::SaucerDetail
