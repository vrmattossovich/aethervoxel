// Copyright AetherVoxel. All rights reserved.
//
// Tests of the baked cockpit parts (Pure/AVCockpitParts.h).

#pragma once

#include "Pure/AVCockpitParts.h"
#include "Pure/Tests/AVCoreTestCases.h"

#include <cmath>

namespace AV::Tests::CockpitParts
{
	using namespace AV::CockpitParts;

	inline void RunAll(Reporter& R)
	{
		for (const PartSpec& S : Library())
		{
			const Mesh M = Build(S);
			DVec3 Lo{1e9, 1e9, 1e9}, Hi{-1e9, -1e9, -1e9};
			double WorstUnit = 0.0, WorstFacing = 1.0, Volume = 0.0;
			bool bFinite = !M.I.empty();
			for (const Vertex& V : M.V)
			{
				bFinite = bFinite && std::isfinite(V.P.X + V.P.Y + V.P.Z + V.N.X + V.N.Y + V.N.Z);
				WorstUnit = std::fmax(WorstUnit, std::fabs(V.N.Length() - 1.0));
				if (V.Mark < 0.5) // the pointer stands proud of the knob
				{
					Lo = {std::fmin(Lo.X, V.P.X), std::fmin(Lo.Y, V.P.Y), std::fmin(Lo.Z, V.P.Z)};
					Hi = {std::fmax(Hi.X, V.P.X), std::fmax(Hi.Y, V.P.Y), std::fmax(Hi.Z, V.P.Z)};
				}
			}
			const auto True = [&S](const DVec3& P) { return DVec3{P.X * S.SizeCm.X, P.Y * S.SizeCm.Y, P.Z * S.SizeCm.Z} * 0.01; };
			for (size_t I = 0; I + 2 < M.I.size(); I += 3)
			{
				const Vertex &A = M.V[M.I[I]], &B = M.V[M.I[I + 1]], &C = M.V[M.I[I + 2]];
				const DVec3 G = Cross(True(B.P) - True(A.P), True(C.P) - True(A.P)).Normalized();
				for (const Vertex* V : {&A, &B, &C})
				{
					// What the renderer makes of the stored normal under the part's scale.
					const DVec3 N = DVec3{V->N.X / S.SizeCm.X, V->N.Y / S.SizeCm.Y, V->N.Z / S.SizeCm.Z}.Normalized();
					WorstFacing = std::fmin(WorstFacing, Dot(G, N));
				}
				Volume += Dot(True(A.P), Cross(True(B.P), True(C.P))) / 6.0;
			}
			R.True("Cockpit part is finite and not empty", bFinite);
			R.Near("Cockpit part has unit normals", WorstUnit, 1e-9);
			R.True("Cockpit part's triangles face their normals", WorstFacing > 0.7);
			R.Near("Cockpit part fills the 1 m block it replaces", (Lo + DVec3{50, 50, 50}).Length() + (Hi - DVec3{50, 50, 50}).Length(), 1e-6);
			const double Block = S.SizeCm.X * S.SizeCm.Y * S.SizeCm.Z;
			R.True("Cockpit part is closed and winds outwards", Volume > (S.bKnob ? 0.68 : 0.8) * Block && Volume < Block);
			R.True("Cockpit part stays under 6,000 triangles", M.I.size() / 3 < 6000);
			R.True("A part of the library's size finds itself", Match(S.SizeCm, S.bKnob) == static_cast<int>(&S - Library().data()));
		}
		R.True("A frame of nearly the same size borrows the nearest one", Match({1.0, 36.0, 24.0}, false) >= 0);
		R.True("A part of another shape keeps the plain mesh", Match({10.0, 10.0, 10.0}, false) < 0);
	}
}
