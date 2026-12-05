// Copyright AetherVoxel. All rights reserved.
//
// Tests for AVRender's pure layer (water surfaces). Built by CI without Unreal.

#include "Pure/AVWaterMesh.h"

#include <cmath>
#include <cstdio>
#include <functional>
#include <string>
#include <vector>

namespace
{
	int GFailures = 0;
	int GChecks = 0;

	void Check(bool bOk, const std::string& What)
	{
		++GChecks;
		if (!bOk)
		{
			++GFailures;
			std::printf("  FAIL: %s\n", What.c_str());
		}
	}

	using AV::DVec3;
	using namespace AV::Render;

	DVec3 Vertex(const SphereCapMesh& M, size_t I)
	{
		return DVec3{M.Positions[3 * I], M.Positions[3 * I + 1], M.Positions[3 * I + 2]} + M.Origin;
	}

	void CapIsOnSphereAndWoundOutward(const SphereCapParams& P, const char* Name)
	{
		SphereCapMesh M;
		BuildSphereCap(P, M);
		const size_t NV = static_cast<size_t>(M.NumVertices());
		Check(NV == static_cast<size_t>(1 + P.Rings * P.Segments), std::string(Name) + ": vertex count");
		double WorstRadial = 0.0;
		for (size_t I = 0; I < NV; ++I)
		{
			const double Err = std::fabs(Vertex(M, I).Length() - P.Radius);
			WorstRadial = Err > WorstRadial ? Err : WorstRadial;
			const DVec3 N{M.Normals[3 * I], M.Normals[3 * I + 1], M.Normals[3 * I + 2]};
			if (std::fabs(N.Length() - 1.0) > 1e-5)
			{
				Check(false, std::string(Name) + ": unit normals");
				break;
			}
		}
		// Float positions relative to the cap centre: error scales with the cap size, not the radius.
		const double Tol = 1e-6 * (P.Extent > 1.0 ? P.Extent : 1.0) + 1e-4;
		Check(WorstRadial < Tol, std::string(Name) + ": vertices on the sphere (worst " + std::to_string(WorstRadial) + " m)");

		bool bIndicesOk = M.Indices.size() % 3 == 0;
		int Inward = 0;
		for (size_t T = 0; bIndicesOk && T < M.Indices.size(); T += 3)
		{
			const uint32_t A = M.Indices[T], B = M.Indices[T + 1], C = M.Indices[T + 2];
			if (A >= NV || B >= NV || C >= NV)
			{
				bIndicesOk = false;
				break;
			}
			const DVec3 Pa = Vertex(M, A), Pb = Vertex(M, B), Pc = Vertex(M, C);
			const DVec3 Face = AV::Cross(Pb - Pa, Pc - Pa);
			if (AV::Dot(Face, (Pa + Pb + Pc)) <= 0.0)
			{
				++Inward;
			}
		}
		Check(bIndicesOk, std::string(Name) + ": indices in range");
		Check(Inward == 0, std::string(Name) + ": every triangle counter-clockwise seen from outside (" + std::to_string(Inward) + " inward)");

		// The last ring reaches the requested extent (angle capped below the antipode).
		const double LastArc = RingArc(P, P.Rings);
		Check(std::fabs(LastArc - P.Extent) < 1e-6 * P.Extent, std::string(Name) + ": last ring at Extent");
		bool bMonotonic = true;
		for (int32_t R = 2; R <= P.Rings; ++R)
		{
			bMonotonic = bMonotonic && RingArc(P, R) > RingArc(P, R - 1);
		}
		Check(bMonotonic, std::string(Name) + ": ring arcs grow");
		Check(std::fabs(RingArc(P, 1) - P.InnerSpacing) < 1e-9 * P.InnerSpacing + 1e-12, std::string(Name) + ": first ring at InnerSpacing");
	}

	void OceanCoversHorizon()
	{
		const double R = 500000.0;
		const double Alts[] = {1.8, 50.0, 2000.0, 40000.0, 400000.0};
		for (double Alt : Alts)
		{
			const DVec3 Cam = DVec3{0.3, -0.5, 0.81}.Normalized() * (R + Alt);
			const SphereCapParams P = OceanParams(Cam, R);
			Check(std::fabs(P.Centre.Length() - 1.0) < 1e-12, "ocean: centre is a unit direction");
			Check(AV::Dot(P.Centre, Cam.Normalized()) > 1.0 - 1e-12, "ocean: cap under the camera");
			const double Horizon = HorizonDistance(R, Alt);
			const double Quarter = 1.5707963267948966 * R;
			Check(P.Extent >= (Horizon < Quarter ? Horizon : Quarter) - 1e-6, "ocean: reaches the horizon at alt " + std::to_string(Alt));
			Check(P.InnerSpacing >= 1.0 && P.InnerSpacing <= 20000.0, "ocean: inner spacing clamped");
			// Sag between the two outermost rings stays under 2 m near the ground (no shore gaps).
			if (Alt < 100.0)
			{
				const double Gap = RingArc(P, P.Rings) - RingArc(P, P.Rings - 1);
				Check(Gap * Gap / (8.0 * R) < 2.0, "ocean: chord sag small near the ground");
			}
			CapIsOnSphereAndWoundOutward(P, ("ocean alt " + std::to_string(static_cast<int>(Alt))).c_str());
		}
		// Submerged camera (swimming): still a valid cap.
		const SphereCapParams Under = OceanParams(DVec3{0, 0, R - 3.0}, R);
		Check(Under.InnerSpacing >= 1.0 && Under.Extent > 1000.0, "ocean: valid from under water");
	}

	void LakeCap()
	{
		SphereCapParams P;
		P.Centre = DVec3{-0.2, 0.9, 0.3};
		P.Radius = 500123.5;
		P.Extent = 650.0 * 1.12;
		P.InnerSpacing = 650.0 / 24.0;
		P.Rings = 24;
		P.Segments = 48;
		CapIsOnSphereAndWoundOutward(P, "lake");
	}

	void PolarCentre()
	{
		// Tangent basis must not degenerate at the poles.
		for (double Z : {1.0, -1.0})
		{
			DVec3 T1, T2;
			TangentBasis(DVec3{0, 0, Z}, T1, T2);
			Check(std::fabs(T1.Length() - 1.0) < 1e-12 && std::fabs(T2.Length() - 1.0) < 1e-12, "basis: unit at pole");
			Check(AV::Dot(AV::Cross(T1, T2), DVec3{0, 0, Z}) > 1.0 - 1e-12, "basis: T1 x T2 = N at pole");
		}
		SphereCapParams P;
		P.Centre = DVec3{0, 0, -1};
		P.Radius = 150000.0;
		P.Extent = 5000.0;
		P.Rings = 16;
		P.Segments = 24;
		CapIsOnSphereAndWoundOutward(P, "south pole cap");
	}
} // namespace

int main()
{
	const std::pair<const char*, std::function<void()>> Tests[] = {
		{"OceanCoversHorizon", OceanCoversHorizon},
		{"LakeCap", LakeCap},
		{"PolarCentre", PolarCentre},
	};
	for (const auto& T : Tests)
	{
		const int Before = GFailures;
		T.second();
		std::printf("%s %s\n", GFailures == Before ? "PASS" : "FAIL", T.first);
	}
	std::printf("%d checks, %d failures\n", GChecks, GFailures);
	return GFailures == 0 ? 0 : 1;
}
