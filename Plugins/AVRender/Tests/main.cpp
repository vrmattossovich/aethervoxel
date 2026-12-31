// Copyright AetherVoxel. All rights reserved.
//
// Tests for AVRender's pure layer (water surfaces, weather model). Built by CI without Unreal.

#include "Pure/AVFallDrops.h"
#include "Pure/AVFallingWater.h"
#include "Pure/AVGroundScan.h"
#include "Pure/AVInlandWater.h"
#include "Pure/AVGroundTextures.h"
#include "Pure/AVPlantMesh.h"
#include "Pure/AVLooseStones.h"
#include "Pure/AVPlantSizes.h"
#include "Pure/AVRiverMesh.h"
#include "Pure/AVVapour.h"
#include "Pure/AVTrunk.h"
#include "Pure/AVWaterMesh.h"
#include "Pure/AVWeatherModel.h"
#include "Pure/AVSnow.h"
#include "Pure/AVSurfaceTrails.h"
#include "Pure/AVUnderwaterLook.h"
#include "Pure/AVVegetationRange.h"

#include <chrono>
#include <cmath>
#include <cstring>
#include <cstdio>
#include <functional>
#include <string>
#include <tuple>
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

	/** Generated plants and rocks: repeatable, whole, true to size, rooted, and with something to walk into. */
	void GeneratedPlants()
	{
		namespace Plants = AV::Render::Plants;
		const std::vector<Plants::Species>& List = Plants::Library();
		Check(Plants::FindSpecies("Spruce") >= 0 && Plants::FindSpecies("No Such Plant") < 0, "plants are found by name");
		for (size_t K = 0; K < List.size(); ++K)
		{
			const std::string Name = List[K].Name;
			Check(Plants::FindSpecies(List[K].Name) == int(K), Name + ": name is unique");
			const Plants::Mesh M = Plants::Grow(int(K), 0);
			Check(M.Triangles() > 200 && M.Triangles() < 350000, Name + ": triangle count " + std::to_string(M.Triangles()));
			bool bFinite = true, bUnit = true, bRange = true, bIndex = true, bStill = true;
			float Low = 1e9f, High = -1e9f;
			for (const Plants::Part* P : {&M.Solid, &M.Leaf})
			{
				for (const Plants::Vertex& V : P->V)
				{
					bFinite = bFinite && std::isfinite(V.P.X + V.P.Y + V.P.Z + V.U + V.V);
					bUnit = bUnit && std::fabs(Plants::Length(V.N) - 1.0f) < 0.01f;
					bRange = bRange && V.C.R >= 0.0f && V.C.R <= 2.0f && V.C.G >= 0.0f && V.C.G <= 2.0f && V.C.B >= 0.0f && V.C.B <= 2.0f && V.Ao >= 0.0f && V.Ao <= 1.001f && V.Flex >= 0.0f && V.Flex <= 1.001f;
					Low = std::min(Low, V.P.Z);
					High = std::max(High, V.P.Z);
				}
				for (const uint32_t I : P->I) { bIndex = bIndex && I < P->V.size(); }
			}
			for (const Plants::Vertex& V : M.Solid.V) { bStill = bStill && V.Surface >= 0.0f && V.Surface < float(AV::Render::Ground::NumSurfaces); }
			Check(bFinite && bIndex, Name + ": finite and well indexed");
			Check(bUnit, Name + ": unit normals");
			Check(bRange, Name + ": colour, shade and flex in range");
			Check(bStill, Name + ": surfaces exist");
			Check(Low < 0.03f && Low > -1.0f && High > 0.05f && High < 40.0f, Name + ": stands on the ground");
			if (List[K].Forms > 1)
			{
				const Plants::Mesh Again = Plants::Grow(int(K), 0), Other = Plants::Grow(int(K), 1);
				Check(Again.Solid.V.size() == M.Solid.V.size() && Again.Leaf.V.size() == M.Leaf.V.size() && (M.Leaf.V.empty() ? Again.Solid.V.back().P.X == M.Solid.V.back().P.X : Again.Leaf.V.back().P.X == M.Leaf.V.back().P.X), Name + ": grows the same twice");
				const Plants::Part& A = M.Leaf.V.empty() ? M.Solid : M.Leaf;
				const Plants::Part& B = M.Leaf.V.empty() ? Other.Solid : Other.Leaf;
				Check(A.V.size() != B.V.size() || Plants::Length(A.V.back().P - B.V.back().P) > 1e-4f || Plants::Length(A.V[A.V.size() / 2].P - B.V[B.V.size() / 2].P) > 1e-4f, Name + ": forms differ");
			}
		}
		for (const char* Name : {"Broadleaf Tree", "Lone Oak", "Canopy Giant", "Birch", "Willow", "Olive Tree", "Acacia", "Swamp Cypress", "Conifer", "Spruce", "Palm", "Beach Palm", "Date Palm", "Balloon Tree", "Saguaro"})
		{
			const std::vector<Plants::Ring> Line = Plants::Grow(Plants::FindSpecies(Name), 0).Trunk;
			bool bThin = Line.size() >= 2;
			for (const Plants::Ring& R : Line) { bThin = bThin && R.R > 0.03f && R.R < 1.6f; }
			Check(bThin, std::string(Name) + ": a trunk to walk into (" + std::to_string(Line.size()) + " rings, " + std::to_string(Line.empty() ? 0.0f : Line[0].R) + " m)");
		}
		for (const float H : {0.05f, 0.5f, 2.88f, 14.0f, 45.0f})
		{
			for (const float F : {0.0f, 0.4f, 1.0f})
			{
				const float P = Plants::PackSway(F, H), Off = Plants::SwayHeight(P) / H;
				Check(std::fabs(Plants::SwayFlex(P) - F) < 0.01f && Off > 0.95f && Off < 1.05f && P < 256.0f, "sway: flex and height survive packing");
				// What Nanite's 14-bit mantissa and simplification may do to it.
				Check(Plants::SwayHeight(P + 0.05f) == Plants::SwayHeight(P) && Plants::SwayHeight(P - 0.05f) == Plants::SwayHeight(P), "sway: small errors keep the height");
			}
		}
		for (const char* Name : {"Mossy Boulder", "Wind-carved Boulder", "Crystal Cluster"})
		{
			Check(Plants::HullPoints(Plants::Grow(Plants::FindSpecies(Name), 0).Solid).size() >= 8, std::string(Name) + ": hull points");
		}
	}

	/** Generated ground textures: repeatable, seamless, level on average, and with real relief. */
	void GroundTextures()
	{
		namespace Ground = AV::Render::Ground;
		constexpr int N = 256;
		for (int Id = 1; Id < Ground::NumSurfaces; ++Id)
		{
			if (Id == 29) { continue; } // water: flat
			const std::string Name = "ground " + std::to_string(Id);
			const Ground::Layer L = Ground::Bake(Id, N);
			Check(std::fmod(1024.0f, Ground::TileMetres(Id)) == 0.0f, Name + ": tile divides the texture-space wrap");
			Check(L.DepthM > 0.001f && L.DepthM < 1.5f, Name + ": relief depth");
			const float Bright = 0.2126f * L.Mean.R + 0.7152f * L.Mean.G + 0.0722f * L.Mean.B;
			Check(Bright > 0.015f && Bright < 0.9f, Name + ": plausible albedo");
			double Nx = 0.0, Ny = 0.0, Inner = 0.0, Seam = 0.0;
			for (int Y = 0; Y < N; ++Y)
			{
				const auto Height = [&](int X) { return double(L.ColourHeight[size_t(Y * N + X) * 4 + 3]); };
				Seam += std::fabs(Height(0) - Height(N - 1));
				Inner += std::fabs(Height(N / 2) - Height(N / 2 - 1)) + std::fabs(Height(N / 4) - Height(N / 4 - 1)) + std::fabs(Height(N / 8) - Height(N / 8 - 1));
				for (int X = 0; X < N; ++X)
				{
					Nx += double(L.NormalRoughAo[size_t(Y * N + X) * 4]) - 127.5;
					Ny += double(L.NormalRoughAo[size_t(Y * N + X) * 4 + 1]) - 127.5;
				}
			}
			Check(std::fabs(Nx) / double(N * N) < 4.0 && std::fabs(Ny) / double(N * N) < 4.0, Name + ": level on average");
			Check(Seam < Inner / 3.0 * 2.5 + double(N) * 2.0, Name + ": no seam at the tile edge");
		}
		const Ground::Layer A = Ground::Bake(9, N), B = Ground::Bake(9, N);
		Check(A.ColourHeight == B.ColourHeight && A.NormalRoughAo == B.NormalRoughAo, "ground: repeatable");
	}

	/** A scan becomes a layer: relief recovered from its normal map, tiled, level, same byte layout. */
	/** Loose stones: the same place has the same stones, a kick sends them off, and they come to rest. */
	void LooseStones()
	{
		namespace St = AV::Render::Stones;
		using AV::DVec3;
		const double R = 60000.0;
		bool bInside = true, bSizes = true;
		double Total = 0.0;
		for (int I = 0; I < 4000; ++I)
		{
			const double A = 0.0137 * I, H = -0.95 + 1.9 * I / 3999.0, W = std::sqrt(1.0 - H * H);
			const DVec3 D{W * std::cos(A), W * std::sin(A), H};
			const St::Cell C = St::CellAt(D * R, R);
			const double Fu = 0.5, Fv = 0.5;
			bInside = bInside && St::CellAt(St::Direction(C, Fu, Fv, R) * (R + 40.0), R) == C && ((St::Direction(C, Fu, Fv, R) - D) * R).Length() < 1.0;
			const int N = St::Count(C, 7, AV::Mat::Gravel);
			Total += N;
			for (int K = 0; K < N; ++K)
			{
				const double S = St::Size(C, 7, K);
				bSizes = bSizes && S >= 0.025 && S <= 0.14;
			}
		}
		Check(bInside, "a cell contains the point it was looked up for, all over the planet");
		Check(bSizes, "stones are pebbles to hand-sized");
		Check(std::abs(Total / 4000.0 - St::Density(AV::Mat::Gravel)) < 0.05, "gravel has its density on average");
		Check(St::Density(AV::Mat::Snow) == 0.0 && St::Density(AV::Mat::Water) == 0.0, "no stones on snow and water");

		const DVec3 Up{0.0, 0.0, 1.0}, G{0.0, 0.0, -9.81};
		auto Roll = [&](double Radius, double Speed, double Dt, bool& bRested)
		{
			St::Body B;
			B.Radius = Radius;
			B.P = {0.12, 0.0, 0.6 * Radius};
			Check(!St::Kick(B, {}, {}, Up) && !St::Kick(B, {}, {-Speed, 0.0, 0.0}, Up), "standing beside a stone or walking away leaves it");
			Check(St::Kick(B, {}, {Speed, 0.0, 0.0}, Up), "a boot moving into a stone kicks it");
			for (double T = 0.0; T < 20.0 && B.bMoving; T += Dt)
			{
				St::Step(B, {}, Up, G, Dt);
			}
			bRested = !B.bMoving && std::abs(B.P.Z - 0.6 * Radius) < 0.004;
			return B.P.X - 0.12;
		};
		bool bA = false, bB = false, bC = false, bD = false;
		const double Pebble = Roll(0.015, 1.8, 1.0 / 60.0, bA), Stone = Roll(0.07, 1.8, 1.0 / 60.0, bB), Slow = Roll(0.015, 1.8, 1.0 / 20.0, bC), Fast = Roll(0.015, 6.0, 1.0 / 60.0, bD);
		Check(bA && bB && bC && bD, "kicked stones come to rest on the ground");
		Check(Pebble > 0.4 && Pebble < 4.0, "a walking boot sends a pebble a step or two");
		Check(Stone > 0.02 && Stone < 0.7 * Pebble, "a heavy stone moves less");
		Check(Fast > Pebble && Fast < 25.0, "running kicks farther, within reason");
		Check(std::abs(Slow - Pebble) < 0.6 * Pebble, "the frame rate changes little");
		St::Body Odd;
		Odd.bMoving = true;
		Odd.V = {50.0, 0.0, -400.0};
		St::Step(Odd, {}, Up, G, 10.0);
		Check(Odd.P.Z >= 0.0 && Odd.P.Length() < 10.0, "a hitch or a hard hit does not throw a stone through the ground");
	}

	void PlantHeights()
	{
		namespace Sz = AV::Render::PlantSizes;
		bool bRanges = true, bCovered = true;
		for (const auto& S : AV::Render::Plants::Library())
		{
			const Sz::Range* R = Sz::Find(S.Name);
			// Landmarks of volcanic worlds keep their designed size.
			const bool bLandmark = std::strcmp(S.Name, "Lava Spatter Cone") == 0 || std::strcmp(S.Name, "Fumarole Chimney") == 0;
			bCovered = bCovered && (R != nullptr || bLandmark);
			bRanges = bRanges && (!R || (R->Min > 0.0f && R->Max > R->Min && R->Max <= 45.0f));
		}
		Check(bCovered, "every generated plant and rock has a real-world size");
		Check(bRanges, "size ranges are sane");
		// A mesh in the wrong unit, or authored far too big, still ends up at the species' size.
		for (const float Mesh : {0.01f, 0.9f, 80.0f})
		{
			Check(std::abs(Sz::ScaleFor(0.4f, 1.1f, 0.0f, Mesh, Mesh) * Mesh - 0.4f) < 1e-4f, "smallest plant is at the low end");
			Check(std::abs(Sz::ScaleFor(0.4f, 1.1f, 1.0f, Mesh, Mesh) * Mesh - 1.1f) < 1e-4f, "largest plant is at the high end");
		}
		Check(std::abs(Sz::ScaleFor(10.0f, 20.0f, 1.0f, 6.0f, 12.0f) * 6.0f - 10.0f) < 1e-3f, "a sapling mesh keeps its proportion to the full-grown one");
		Check(std::abs(Sz::ScaleFor(10.0f, 20.0f, 1.0f, 0.5f, 12.0f) * 0.5f - 5.0f) < 1e-3f, "a tiny variant is grown to half the low end");
		Check(Sz::ScaleFor(1.0f, 2.0f, 0.5f, 0.0f, 0.0f) == 1.0f, "an empty mesh does not divide by zero");
		Check(Sz::Find("Giant Kelp") == nullptr && Sz::Find(nullptr) == nullptr, "sea life is left alone");
	}

	void TrunkRadius()
	{
		namespace Tr = AV::Render::Trunk;
		std::vector<Tr::Point> Bark, Leafy;
		const float H = 2000.0f; // cm
		for (int I = 0; I < 200; ++I)
		{
			const float A = 0.31f * float(I), R = 35.0f + 1.5f * std::sin(7.0f * A);
			Bark.push_back({12.0f + R * std::cos(A), -5.0f + R * std::sin(A), 100.0f});
		}
		const Tr::Shape S = Tr::Measure(Bark, H);
		Check(S.bMeasured && std::abs(S.Radius - 35.0f) < 3.0f && std::abs(S.X - 12.0f) < 5.0f && std::abs(S.Y + 5.0f) < 5.0f, "a bare trunk is measured where it stands");
		Leafy = Bark;
		for (int I = 0; I < 300; ++I)
		{
			const float A = 1.7f * float(I), R = 60.0f + 0.8f * float(I);
			Leafy.push_back({12.0f + R * std::cos(A), -5.0f + R * std::sin(A), 120.0f});
		}
		Check(std::abs(Tr::Measure(Leafy, H).Radius - 35.0f) < 4.0f, "low branches do not widen the trunk");
		Check(!Tr::Measure({}, H).bMeasured && Tr::Measure({}, H).Radius == Tr::RadiusFromHeight(H), "no vertices: a trunk from the height");
		std::vector<Tr::Point> Wide;
		for (int I = 0; I < 400; ++I) { Wide.push_back({130.0f * std::cos(0.7f * float(I)), 130.0f * std::sin(0.7f * float(I)), 90.0f}); }
		Check(Tr::Measure(Wide, H).Radius <= 3.0f * Tr::RadiusFromHeight(H), "a ring of leaves alone never makes a wall");
	}

	void GroundScan()
	{
		namespace Ground = AV::Render::Ground;
		constexpr int M = 128;
		const float Size = 2.0f, K = 2.0f * 3.14159265f / Size;
		Ground::Scan S;
		S.M = M;
		S.SizeM = Size;
		std::vector<float> Want(size_t(M * M));
		for (int Y = 0; Y < M; ++Y)
		{
			for (int X = 0; X < M; ++X)
			{
				const float U = (float(X) + 0.5f) / M * Size, V = (float(Y) + 0.5f) / M * Size;
				Want[size_t(Y * M + X)] = 0.03f * std::sin(3.0f * K * U + 0.4f) + 0.02f * std::cos(2.0f * K * V + K * U);
				const float Du = 0.09f * K * std::cos(3.0f * K * U + 0.4f) - 0.02f * K * std::sin(2.0f * K * V + K * U) + 0.05f; // 0.05: a leaning scan
				const float Dv = -0.04f * K * std::sin(2.0f * K * V + K * U);
				const float L = 1.0f / std::sqrt(1.0f + Du * Du + Dv * Dv);
				S.Nx.push_back(-Du * L);
				S.Ny.push_back(-Dv * L);
				S.Colour.push_back({0.2f, 0.1f, X < M / 2 ? 0.0f : 0.1f});
				S.Rough.push_back(0.7f);
			}
		}
		const Ground::Layer L = Ground::FromScan(S, 2 * M);
		Check(L.N == 2 * M && L.ColourHeight.size() == size_t(16 * M * M), "scan: layer size");
		if (L.N != 2 * M) { return; }
		const auto Range = std::minmax_element(Want.begin(), Want.end());
		const float Depth = *Range.second - *Range.first;
		Check(std::fabs(L.DepthM - Depth) < 0.05f * Depth, "scan: relief depth from the normals (" + std::to_string(L.DepthM) + " of " + std::to_string(Depth) + " m)");
		float Worst = 0.0f;
		bool bTiles = true;
		for (int Y = 0; Y < M; ++Y)
		{
			for (int X = 0; X < M; ++X)
			{
				const size_t I = size_t(Y * 2 * M + X) * 4, J = size_t((Y + M) * 2 * M + X + M) * 4;
				const float H = float(L.ColourHeight[I + 3]) / 255.0f * Depth + *Range.first;
				Worst = std::fmax(Worst, std::fabs(H - Want[size_t(Y * M + X)]));
				bTiles = bTiles && L.ColourHeight[I + 3] == L.ColourHeight[J + 3] && L.NormalRoughAo[I] == L.NormalRoughAo[J];
			}
		}
		Check(Worst < 0.05f * Depth, "scan: heights match the surface the normals came from");
		Check(bTiles, "scan: repeats inside the layer");
		Check(std::fabs(L.Mean.B - 0.05f) < 1e-4f && L.NormalRoughAo[2] == 179 && L.NormalRoughAo[3] == 255, "scan: mean colour, roughness, open occlusion");
		S.Height.assign(size_t(M * M), 0.0f);
		for (size_t I = 0; I < S.Height.size(); ++I) { S.Height[I] = 0.5f + 4.0f * Want[I]; }
		Check(std::fabs(Ground::FromScan(S, M).DepthM - Depth) < 0.05f * Depth, "scan: a height map takes its depth from the normals");
		S.Rough.pop_back();
		Check(Ground::FromScan(S, M).N == 0, "scan: incomplete input is refused");
		// Relief that breaks off at the edge is mended there and only there.
		S.Rough.push_back(0.7f);
		S.Height.clear();
		Check(Ground::MendEdges(S) == 0, "scan: edges that meet stay as they are");
		Ground::Scan Torn = S;
		for (int I = 0; I < M * M; ++I) { Torn.Nx[size_t(I)] += 0.3f * float(I % M) / float(M); }
		const Ground::Scan Before = Torn;
		Check(Ground::MendEdges(Torn) == 1, "scan: a torn edge is found, on its axis");
		float Jump = 0.0f;
		for (int Y = 0; Y < M; ++Y) { Jump = std::fmax(Jump, std::fabs(Torn.Nx[size_t(Y * M)] - Torn.Nx[size_t(Y * M + M - 1)])); }
		Check(Jump < 0.08f && Torn.Nx[size_t(M / 2)] == Before.Nx[size_t(M / 2)] && Ground::MendEdges(Torn) == 0, "scan: a mended edge meets, the middle is untouched");
		// Textures unwrapped for one model are no ground.
		Ground::Scan T;
		T.M = 64;
		for (int I = 0; I < 64 * 64; ++I)
		{
			const float X = float(I % 64) * 6.2831853f / 64.0f, Y = float(I / 64) * 6.2831853f / 64.0f;
			const float G = 0.2f + 0.05f * std::sin(3.0f * X + std::cos(2.0f * Y)) + 0.04f * std::cos(5.0f * Y);
			T.Colour.push_back({G, 0.9f * G, 0.7f * G});
		}
		Check(Ground::WhyNotGround(T) == nullptr, "scan: a tile that repeats is ground");
		Ground::Scan Cut = T, Holes = T;
		for (int I = 0; I < 64 * 64; ++I)
		{
			if (I % 64 >= 32) { Cut.Colour[size_t(I)] = Cut.Colour[size_t(I)] * (1.0f + 0.04f * float(I % 64 - 32)); }
			if (I / 64 > 20 && I / 64 < 26) { Holes.Colour[size_t(I)] = {0.0f, 0.0f, 0.0f}; }
		}
		Check(Ground::WhyNotGround(Cut) != nullptr, "scan: edges that do not meet are found");
		Check(Ground::WhyNotGround(Holes) != nullptr, "scan: black gaps are found");
		Ground::SetTone(T, {0.10f, 0.12f, 0.14f});
		double Mean = 0.0;
		for (const Ground::Rgb& C : T.Colour) { Mean += double(C.B) / (64.0 * 64.0); }
		Check(std::fabs(Mean - 0.14) < 1.0e-4, "scan: takes the tone it is given");
	}

	/** A lake's square sheet: on the sphere, facing out, without the triangles that touch a dry point. */
	void SheetFacesOutward()
	{
		constexpr int32_t Steps = 4;
		constexpr double R = 500100.0;
		const DVec3 Centre = DVec3{0.5, 0.6, -0.4}.Normalized();
		const DVec3 East = DVec3{-Centre.Y, Centre.X, 0.0}.Normalized(), South = AV::Cross(Centre, East);
		std::vector<float> Offsets;
		std::vector<uint8_t> Wet;
		for (int32_t J = 0; J <= Steps; ++J)
		{
			for (int32_t I = 0; I <= Steps; ++I)
			{
				const DVec3 P = (Centre * R + East * ((I - 2) * 95.0) + South * ((J - 2) * 95.0)).Normalized() * R - Centre * R;
				Offsets.insert(Offsets.end(), {static_cast<float>(P.X), static_cast<float>(P.Y), static_cast<float>(P.Z)});
				Wet.push_back(I == 0 && J == 0 ? 0 : 1);
			}
		}
		SphereCapMesh M;
		AV::Render::BuildWaterSheet(Centre, R, Steps, Offsets.data(), Wet.data(), M);
		Check(M.Indices.size() == 3 * (2 * Steps * Steps - 2), "sheet: only the dry corner's two triangles are left out");
		int Inward = 0;
		double Worst = 0.0;
		for (size_t T = 0; T + 2 < M.Indices.size(); T += 3)
		{
			const DVec3 A = Vertex(M, M.Indices[T]), B = Vertex(M, M.Indices[T + 1]), C = Vertex(M, M.Indices[T + 2]);
			Inward += AV::Dot(AV::Cross(B - A, C - A), A) <= 0.0 ? 1 : 0;
			Worst = std::max(Worst, std::fabs(A.Length() - R));
		}
		Check(Inward == 0, "sheet: triangles face away from the planet, as the caps do");
		Check(Worst < 0.01, "sheet: points on the lake's level");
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
			const double Lift = P.bLift && I > 0 ? 0.5 * AV::Render::RingSag(P, static_cast<int32_t>(I - 1) / P.Segments + 1) : 0.0;
			const double Err = std::fabs(Vertex(M, I).Length() - P.Radius - Lift);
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
		// Seen from 1 km up, no facet out to 15 km lies 20 cm off the true sea (a shallow bed would show through); from 10 km
		// up, none within 40 km lies half a metre off. A facet's middle is Sag below its lifted corners.
		for (const auto& [Alt, Reach, Off] : {std::tuple{1000.0, 15000.0, 0.2}, std::tuple{4000.0, 25000.0, 0.5}, std::tuple{10000.0, 40000.0, 0.5}})
		{
			const SphereCapParams P = OceanParams(DVec3{0, 0, R + Alt}, R);
			double Worst = 0.0;
			for (int32_t I = 1; I <= P.Rings && RingArc(P, I) < Reach; ++I)
			{
				Worst = std::fmax(Worst, 0.5 * AV::Render::RingSag(P, I));
			}
			Check(Worst < Off, "ocean: facets near the true sea from " + std::to_string(Alt) + " m (worst " + std::to_string(Worst) + " m)");
		}
		const SphereCapParams Low = OceanParams(DVec3{0, 0, R + 60.0}, R), High = OceanParams(DVec3{0, 0, R + 1000.0}, R);
		Check(!AV::Render::OceanStale(29.0, 3.0, Low, Low.Rings) && AV::Render::OceanStale(31.0, 3.0, Low, Low.Rings), "ocean: low grid lasts ten spacings");
		Check(!AV::Render::OceanStale(900.0, 50.0, High, High.Rings) && AV::Render::OceanStale(1001.0, 50.0, High, High.Rings), "ocean: high grid lasts twenty spacings");
		Check(AV::Render::OceanStale(0.0, 30.0, High, High.Rings), "ocean: rebuilt after a climb");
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

	// --- Weather ---------------------------------------------------------------------------------

	namespace W = AV::Render::Weather;

	DVec3 RandomDir(uint64_t& S)
	{
		for (;;)
		{
			S = AV::Mix64(S);
			const double X = AV::HashToUnit(S) * 2.0 - 1.0;
			S = AV::Mix64(S);
			const double Y = AV::HashToUnit(S) * 2.0 - 1.0;
			S = AV::Mix64(S);
			const double Z = AV::HashToUnit(S) * 2.0 - 1.0;
			const DVec3 D{X, Y, Z};
			const double L = D.Length();
			if (L > 0.1 && L < 1.0)
			{
				return D / L;
			}
		}
	}

	void AtlasMapping()
	{
		W::Atlas A;
		A.FaceSize = 32;
		Check(A.Width() == 102 && A.Height() == 68, "atlas: size with gutters");
		// Every interior texel's direction maps back to the centre of the same texel.
		double Worst = 0.0;
		for (int Y = 0; Y < A.Height(); ++Y)
		{
			for (int X = 0; X < A.Width(); ++X)
			{
				const int LX = X % A.Stride(), LY = Y % A.Stride();
				if (LX == 0 || LY == 0 || LX == A.Stride() - 1 || LY == A.Stride() - 1)
				{
					continue;
				}
				double TX = 0.0, TY = 0.0;
				A.DirectionToTexel(A.TexelDirection(X, Y), TX, TY);
				Worst = std::fmax(Worst, std::fmax(std::fabs(TX - (X + 0.5)), std::fabs(TY - (Y + 0.5))));
			}
		}
		Check(Worst < 1e-9, "atlas: texel -> direction -> texel round trip (worst " + std::to_string(Worst) + ")");

		// Gutter texels point just past the face edge: their direction lands on the neighbouring face
		// within one texel of its border, so bilinear filtering across faces is continuous.
		bool bGutterOk = true;
		for (int Y = 0; Y < A.Height() && bGutterOk; ++Y)
		{
			for (int X = 0; X < A.Width(); ++X)
			{
				const int LX = X % A.Stride(), LY = Y % A.Stride();
				const bool bGutter = LX == 0 || LY == 0 || LX == A.Stride() - 1 || LY == A.Stride() - 1;
				const bool bCorner = (LX == 0 || LX == A.Stride() - 1) && (LY == 0 || LY == A.Stride() - 1);
				if (!bGutter || bCorner)
				{
					continue;
				}
				int OwnFace = 0, F = 0;
				const DVec3 D = A.TexelDirection(X, Y, &OwnFace);
				double Wc = 0.0, Vc = 0.0;
				W::DirectionToFace(D, F, Wc, Vc);
				const double Edge = 1.0 - 2.0 / A.FaceSize;
				if (F == OwnFace || (std::fabs(Wc) < Edge && std::fabs(Vc) < Edge))
				{
					bGutterOk = false;
					break;
				}
			}
		}
		Check(bGutterOk, "atlas: gutters continue onto the neighbouring faces");

		// Equal-angle warp keeps texel areas within 1.5x across a face.
		const DVec3 C0 = W::FaceToDirection(0, 0.0, 0.0), C1 = W::FaceToDirection(0, 2.0 / 32, 0.0);
		const DVec3 E0 = W::FaceToDirection(0, 1.0 - 2.0 / 32, 0.0), E1 = W::FaceToDirection(0, 1.0, 0.0);
		const double Ratio = std::acos(AV::Dot(C0, C1)) / std::acos(AV::Dot(E0, E1));
		Check(Ratio > 0.67 && Ratio < 1.5, "atlas: equal-angle texel size ratio " + std::to_string(Ratio));
	}

	W::WorldParams TemperateParams()
	{
		W::WorldParams P;
		P.Seed = 0xAE7E4;
		P.Radius = 500000.0;
		P.Coverage = 0.55;
		P.Precipitation = 1.0;
		P.Storminess = 0.45;
		P.WindSpeed = 14.0;
		return P;
	}

	W::Climate ClimateOf(const DVec3& D)
	{
		W::Climate C;
		const double Lat = W::Latitude(D);
		C.TemperatureC = 30.0 * std::cos(Lat) * std::cos(Lat) - 12.0;
		C.Moisture = 0.35 + 0.3 * std::sin(D.X * 3.0 + D.Y * 2.0);
		C.bWater = std::sin(D.X * 5.0 + D.Z * 4.0) > 0.4;
		return C;
	}

	void WeatherDeterminismAndRange()
	{
		const W::WorldParams P = TemperateParams();
		uint64_t S = 7;
		bool bSame = true, bRange = true;
		double CoverSum = 0.0, RainArea = 0.0, StormArea = 0.0;
		const int N = 4000;
		for (int I = 0; I < N; ++I)
		{
			const DVec3 D = RandomDir(S);
			const W::Climate C = ClimateOf(D);
			const W::Cell A = W::Evaluate(P, D, C, 123456.0);
			const W::Cell B = W::Evaluate(P, D, C, 123456.0);
			bSame = bSame && A.Coverage == B.Coverage && A.Precipitation == B.Precipitation && A.WindEast == B.WindEast;
			for (double V : {A.Coverage, A.Convection, A.Precipitation, A.Dust, A.Storm})
			{
				bRange = bRange && V >= 0.0 && V <= 1.0;
			}
			CoverSum += A.Coverage;
			RainArea += A.Precipitation > 0.1 ? 1.0 : 0.0;
			StormArea += A.Storm > 0.3 ? 1.0 : 0.0;
		}
		Check(bSame, "weather: deterministic");
		Check(bRange, "weather: every channel in [0, 1]");
		const double Mean = CoverSum / N;
		Check(Mean > 0.3 && Mean < 0.65, "weather: mean cover near the archetype's (" + std::to_string(Mean) + ")");
		std::printf("  mean cover %.3f, rain area %.3f, storm area %.3f\n", Mean, RainArea / N, StormArea / N);
		Check(RainArea / N > 0.02 && RainArea / N < 0.2, "weather: it rains somewhere, mostly not (" + std::to_string(RainArea / N) + ")");
		Check(StormArea / N > 0.002 && StormArea / N < 0.2, "weather: storms are rare cells (" + std::to_string(StormArea / N) + ")");

		W::WorldParams Seeded = P;
		Seeded.Seed ^= 1;
		const DVec3 D{0.3, 0.5, 0.81};
		Check(W::Evaluate(Seeded, D.Normalized(), ClimateOf(D.Normalized()), 1000.0).Coverage !=
			W::Evaluate(P, D.Normalized(), ClimateOf(D.Normalized()), 1000.0).Coverage, "weather: seed matters");
	}

	void WeatherIsContinuousInTime()
	{
		const W::WorldParams P = TemperateParams();
		uint64_t S = 99;
		double Worst = 0.0;
		// One-minute steps, straddling an epoch boundary at 6 h.
		for (int I = 0; I < 400; ++I)
		{
			const DVec3 D = RandomDir(S);
			const W::Climate C = ClimateOf(D);
			for (double T : {6.0 * 3600.0 - 60.0, 6.0 * 3600.0, 9.0 * 3600.0, 100.0 * 86400.0})
			{
				const double A = W::Evaluate(P, D, C, T).Coverage;
				const double B = W::Evaluate(P, D, C, T + 60.0).Coverage;
				Worst = std::fmax(Worst, std::fabs(A - B));
			}
		}
		Check(Worst < 0.08, "weather: cover changes slowly minute to minute (worst " + std::to_string(Worst) + ")");

		// The field after a day differs from now (weather moves).
		S = 5;
		double Diff = 0.0;
		for (int I = 0; I < 400; ++I)
		{
			const DVec3 D = RandomDir(S);
			const W::Climate C = ClimateOf(D);
			Diff += std::fabs(W::Evaluate(P, D, C, 0.0).Coverage - W::Evaluate(P, D, C, 86400.0).Coverage);
		}
		Check(Diff / 400.0 > 0.05, "weather: the field evolves over a day");
	}

	void WeatherWorldPersonality()
	{
		W::WorldParams Dry = TemperateParams();
		Dry.Precipitation = 0.0;
		Dry.DustStorms = 0.0;
		W::WorldParams Airless = TemperateParams();
		Airless.bHasAtmosphere = false;
		W::WorldParams Dune = TemperateParams();
		Dune.Coverage = 0.1;
		Dune.Precipitation = 0.05;
		Dune.DustStorms = 0.7;
		Dune.WindSpeed = 22.0;
		uint64_t S = 3;
		bool bNoRain = true, bNoDust = true, bAirless = true;
		double DustArea = 0.0;
		for (int I = 0; I < 3000; ++I)
		{
			const DVec3 D = RandomDir(S);
			W::Climate C = ClimateOf(D);
			const W::Cell A = W::Evaluate(Dry, D, C, 5000.0);
			bNoRain = bNoRain && A.Precipitation == 0.0;
			bNoDust = bNoDust && A.Dust == 0.0;
			const W::Cell M = W::Evaluate(Airless, D, C, 5000.0);
			bAirless = bAirless && M.Coverage == 0.0 && M.WindEast == 0.0;
			C.Moisture = 0.08;
			C.bWater = false;
			C.TemperatureC = 30.0;
			DustArea += W::Evaluate(Dune, D, C, 5000.0).Dust > 0.3 ? 1.0 : 0.0;
		}
		Check(bNoRain, "weather: Precipitation 0 never rains");
		Check(bNoDust, "weather: DustStorms 0 never raises dust");
		Check(bAirless, "weather: airless bodies have no weather");
		Check(DustArea / 3000.0 > 0.02, "weather: a dusty desert world has dust storms (" + std::to_string(DustArea / 3000.0) + ")");

		W::Climate Cold;
		Cold.TemperatureC = -8.0;
		Check(W::Evaluate(TemperateParams(), DVec3{0, 0, 1}, Cold, 0.0).bSnow, "weather: snow below freezing");
	}

	void WindBandsAndIntegrators()
	{
		Check(W::ZonalWind(0.0, 10.0) < 0.0, "wind: easterly trades at the equator");
		Check(W::ZonalWind(45.0 * AV::Pi / 180.0, 10.0) > 0.0, "wind: westerlies at 45 deg");
		Check(std::fabs(W::ZonalWind(AV::Pi / 2.0, 10.0)) < 1e-9, "wind: calm at the pole");
		Check(std::isfinite(W::ZonalDriftRate(AV::Pi / 2.0, 10.0, 5e5)), "wind: drift finite at the pole");

		double Wet = 0.0;
		for (int I = 0; I < 600; ++I)
		{
			Wet = W::StepWetness(Wet, 1.0, 15.0, 1.0);
		}
		Check(Wet > 0.99, "wetness: ten minutes of heavy rain soaks the ground");
		const double Soaked = Wet;
		for (int I = 0; I < 600; ++I)
		{
			Wet = W::StepWetness(Wet, 0.0, 20.0, 1.0);
		}
		Check(Wet < Soaked && Wet > 0.0, "wetness: dries slowly after rain");
		for (int I = 0; I < 3600; ++I)
		{
			Wet = W::StepWetness(Wet, 0.0, 30.0, 1.0);
		}
		Check(Wet == 0.0, "wetness: dry after an hour of heat");

		double Snow = 0.0;
		for (int I = 0; I < 900; ++I)
		{
			Snow = W::StepSnow(Snow, 1.0, -5.0, 1.0);
		}
		Check(Snow > 0.99, "snow: covers in fifteen minutes of heavy snow");
		Check(W::StepSnow(Snow, 0.0, -5.0, 1000.0) == Snow, "snow: does not melt below freezing");
		Check(W::StepSnow(Snow, 0.0, 10.0, 600.0) < Snow, "snow: melts above freezing");

		Check(std::fabs(W::WrapPeriodic(-1.0, 51200.0) - 51199.0) < 1e-9, "wrap: negative offsets wrap up");
		W::Cell Clear;
		W::Cell Storm;
		Storm.Precipitation = 1.0;
		Check(W::Visibility(Clear) > 100000.0 && W::Visibility(Storm) < 10000.0, "visibility: clear vs heavy rain");
		Check(W::LightningRate(0.2) == 0.0 && W::LightningRate(1.0) > 0.3, "lightning: only in real storms");
	}

	DVec3 LatDir(double LatDeg, double LonDeg)
	{
		const double La = LatDeg * 3.14159265358979 / 180.0, Lo = LonDeg * 3.14159265358979 / 180.0;
		return {std::cos(La) * std::cos(Lo), std::cos(La) * std::sin(Lo), std::sin(La)};
	}

	void WindProfileAloft()
	{
		const W::WorldParams P = TemperateParams();
		W::Cell C;
		C.WindEast = 4.0;
		C.WindNorth = -2.0;
		const DVec3 D = LatDir(30.0, 10.0);
		const DVec3 At10 = W::MeanWind(P, D, C, false, 10.0);
		const DVec3 East = AV::Cross(DVec3{0, 0, 1}, D).Normalized();
		const DVec3 North = AV::Cross(D, East);
		const DVec3 Want = East * 4.0 + North * -2.0;
		Check((At10 - Want).LengthSquared() < 1e-18, "wind: 10 m equals the cell's surface wind");
		bool bMono = true, bTangent = true;
		double Prev = 0.0;
		for (double Z = 2.0; Z <= W::BoundaryLayerTop(P); Z *= 1.5)
		{
			const DVec3 V = W::MeanWind(P, D, C, false, Z);
			const double S = std::sqrt(V.LengthSquared());
			bMono = bMono && S >= Prev;
			bTangent = bTangent && std::fabs(AV::Dot(V, D)) < 1e-9;
			Prev = S;
		}
		Check(bMono, "wind: grows with height in the boundary layer");
		Check(bTangent, "wind: mean wind is horizontal");
		const double SeaRatio = std::sqrt(W::MeanWind(P, D, C, true, 2.0).LengthSquared() / W::MeanWind(P, D, C, false, 2.0).LengthSquared());
		Check(SeaRatio > 1.1, "wind: smoother sea surface keeps more wind near the water");
		// 30 degrees is in the westerlies: the jet at the tropopause blows east, well above the surface.
		const DVec3 Jet = W::MeanWind(P, D, C, false, P.CloudTop);
		Check(AV::Dot(Jet, East) > 20.0, "wind: westerly jet near the tropopause");
		const DVec3 High = W::MeanWind(P, D, C, false, P.CloudTop + 5.0 * P.ScaleHeight);
		Check(High.LengthSquared() < 0.05 * Jet.LengthSquared(), "wind: decays above the tropopause");
		// Continuous across the boundary-layer top and the tropopause.
		for (double H : {W::BoundaryLayerTop(P), P.CloudTop})
		{
			const DVec3 A = W::MeanWind(P, D, C, false, H - 0.01), B = W::MeanWind(P, D, C, false, H + 0.01);
			Check((A - B).LengthSquared() < 1e-3, "wind: continuous at layer boundaries");
		}
		// The equator gets easterlies aloft; a pole has a finite, defined wind.
		Check(AV::Dot(W::MeanWind(P, LatDir(0.0, 0.0), W::Cell(), false, P.CloudTop), DVec3{0, 1, 0}) < -5.0, "wind: equatorial easterlies aloft");
		const DVec3 Pole = W::MeanWind(P, DVec3{0, 0, 1}, C, false, 500.0);
		Check(std::isfinite(Pole.X) && std::isfinite(Pole.Y) && std::isfinite(Pole.Z), "wind: defined at the pole");
		W::WorldParams Airless = P;
		Airless.bHasAtmosphere = false;
		Check(W::WindAt(Airless, D * P.Radius, C, false, 100.0, 1.0, 50.0).Total().LengthSquared() == 0.0, "wind: none without an atmosphere");
	}

	void WindGustsAndStorms()
	{
		const W::WorldParams P = TemperateParams();
		W::Cell Calm;
		Calm.WindEast = 6.0;
		W::Cell Storm = Calm;
		Storm.Storm = 0.9;
		const DVec3 D = LatDir(20.0, 40.0);
		const DVec3 Base = D * (P.Radius + 200.0);
		const DVec3 East = AV::Cross(DVec3{0, 0, 1}, D).Normalized();
		auto Stats = [&](const W::Cell& C, double Gust, double& Std, double& MaxJump)
		{
			double Sum = 0.0, Sum2 = 0.0;
			MaxJump = 0.0;
			int N = 0;
			for (int I = 0; I < 2000; ++I)
			{
				const DVec3 Pos = Base + East * (double(I) * 37.0);
				const double T = 1.0e6 + double(I) * 3.1;
				const DVec3 G = W::WindAt(P, Pos, C, false, 200.0, Gust, T).Turbulence;
				const DVec3 G2 = W::WindAt(P, Pos, C, false, 200.0, Gust, T + 1.0 / 120.0).Turbulence;
				MaxJump = std::fmax(MaxJump, std::sqrt((G2 - G).LengthSquared()));
				const double X = AV::Dot(G, East);
				Sum += X;
				Sum2 += X * X;
				++N;
			}
			Std = std::sqrt(Sum2 / N - (Sum / N) * (Sum / N));
		};
		double CalmStd = 0.0, CalmJump = 0.0, StormStd = 0.0, StormJump = 0.0;
		Stats(Calm, 0.15, CalmStd, CalmJump);
		Stats(Storm, 0.8, StormStd, StormJump);
		const double Mean = std::sqrt(W::MeanWind(P, D, Calm, false, 200.0).LengthSquared());
		const double Sigma = (0.10 + 0.25 * 0.15) * Mean;
		std::printf("  gust std calm %.2f (sigma %.2f), storm %.2f m/s; max 1/120 s step %.3f / %.3f\n", CalmStd, Sigma, StormStd, CalmJump, StormJump);
		Check(CalmStd > 0.7 * Sigma && CalmStd < 1.4 * Sigma, "gusts: calm intensity near the design sigma");
		Check(StormStd > 2.0 * CalmStd, "gusts: storms are much gustier");
		Check(CalmJump < 0.1 && StormJump < 0.5, "gusts: continuous at the 120 Hz flight step");
		// Determinism (bitwise).
		const W::WindSample A = W::WindAt(P, Base, Storm, false, 200.0, 0.8, 12345.6);
		const W::WindSample B = W::WindAt(P, Base, Storm, false, 200.0, 0.8, 12345.6);
		Check(A.Total().X == B.Total().X && A.Total().Y == B.Total().Y && A.Total().Z == B.Total().Z, "gusts: deterministic");
		// Storm convection: both updrafts (in cloud) and downdrafts (below the base), bounded; calm air
		// has only weak vertical gusts, and none at the ground.
		double Up = 0.0, Down = 0.0, CalmVert = 0.0, GroundVert = 0.0;
		for (int I = 0; I < 3000; ++I)
		{
			const DVec3 Dir = LatDir(20.0 + double(I % 60) * 0.02, 40.0 + double(I / 60) * 0.02);
			const double InCloud = AV::Dot(W::WindAt(P, Dir * P.Radius, Storm, false, 4000.0, 0.8, 500.0).Turbulence, Dir);
			const double BelowBase = AV::Dot(W::WindAt(P, Dir * P.Radius, Storm, false, 800.0, 0.8, 500.0).Turbulence, Dir);
			Up = std::fmax(Up, InCloud);
			Down = std::fmin(Down, BelowBase);
			CalmVert = std::fmax(CalmVert, std::fabs(AV::Dot(W::WindAt(P, Dir * P.Radius, Calm, false, 800.0, 0.15, 500.0).Turbulence, Dir)));
			GroundVert = std::fmax(GroundVert, std::fabs(AV::Dot(W::WindAt(P, Dir * P.Radius, Storm, false, 0.0, 0.8, 500.0).Turbulence, Dir)));
		}
		std::printf("  storm updraft max %.1f, downdraft min %.1f, calm vertical %.2f, ground %.2f m/s\n", Up, Down, CalmVert, GroundVert);
		Check(Up > 5.0 && Up < 25.0, "storms: updraft cores in the cloud");
		Check(Down < -3.0 && Down > -20.0, "storms: downdrafts below the base");
		Check(CalmVert < 3.5, "gusts: calm air has weak vertical gusts (max of 3000)");
		Check(GroundVert < 1e-9, "gusts: no vertical wind at the ground");
	}

	void ForceZone()
	{
		W::WorldParams P = TemperateParams();
		const DVec3 D = LatDir(-35.0, 120.0);
		W::Climate C;
		const W::Cell Natural = W::Evaluate(P, D, C, 7.0e5);
		P.Force.Dir = D;
		P.Force.RadiusM = 20000.0;
		P.Force.Storm = 1.0;
		const W::Cell Forced = W::Evaluate(P, D, C, 7.0e5);
		Check(Forced.Storm == 1.0 && Forced.Coverage >= 0.99 && Forced.Precipitation >= 0.85, "force: storm brings full cover and rain (Kanpeki: cover stayed 0.20)");
		// Rain-shaft gate in M_AVClouds: smoothstep(0.08, 0.35, rain) * smoothstep(0.55, 0.75, cover).
		Check(Forced.Precipitation > 0.35 && Forced.Coverage > 0.75, "force: storm passes the rain-shaft gate");
		const DVec3 Far = (D + AV::Cross(DVec3{0, 0, 1}, D).Normalized() * (30000.0 / P.Radius)).Normalized();
		const W::Cell Outside = W::Evaluate(P, Far, C, 7.0e5);
		P.Force = W::WorldParams::ForceZone();
		const W::Cell OutsideNatural = W::Evaluate(P, Far, C, 7.0e5);
		Check(Outside.Coverage == OutsideNatural.Coverage && Outside.Storm == OutsideNatural.Storm, "force: no effect beyond the radius");
		Check(W::Evaluate(P, D, C, 7.0e5).Coverage == Natural.Coverage, "force: inactive zone changes nothing");
		P.Force.Dir = D;
		P.Force.Rain = 0.6;
		const W::Cell Rain = W::Evaluate(P, D, C, 7.0e5);
		Check(std::fabs(Rain.Precipitation - 0.6) < 1e-12 && Rain.Coverage >= 0.86, "force: rain sets rain and thick cover");
		double Wet = 1.0, Snow = 1.0;
		W::EstimateGround(W::Cell(), Wet, Snow);
		Check(Wet == 0.0 && Snow == 0.0, "ground: a dry place after a jump is dry (Kanpeki: wet 0.97 27 km from the storm)");
		W::EstimateGround(Rain, Wet, Snow);
		Check(Wet > 0.9 && Snow == 0.0, "ground: raining place is wet");
	}

	void AtlasFillSmoke()
	{
		W::Atlas A;
		A.FaceSize = 16;
		const W::WorldParams P = TemperateParams();
		std::vector<uint8_t> Px(size_t(A.Width()) * size_t(A.Height()) * 4u, 0);
		std::vector<W::Climate> Cl(size_t(A.Width()) * size_t(A.Height()));
		for (int Y = 0; Y < A.Height(); ++Y)
		{
			for (int X = 0; X < A.Width(); ++X)
			{
				Cl[size_t(Y) * size_t(A.Width()) + size_t(X)] = ClimateOf(A.TexelDirection(X, Y));
			}
		}
		W::FillAtlasRows(A, P, 3600.0, [&](int I) { return Cl[size_t(I)]; }, 0, A.Height(), Px.data());
		int Min = 255, Max = 0;
		for (size_t I = 0; I < Px.size(); I += 4)
		{
			Min = Px[I] < Min ? Px[I] : Min;
			Max = Px[I] > Max ? Px[I] : Max;
		}
		Check(Max - Min > 100, "atlas fill: cover varies across the planet");
	}

	/** One raining texel is found from inside the search radius, on any face, and not from outside. */
	void RainShaftSearch()
	{
		W::Atlas A;
		A.FaceSize = 32;
		const double Texel = AV::Pi / 2.0 / A.FaceSize;
		std::vector<uint8_t> Px(size_t(A.Width()) * size_t(A.Height()) * 4u, 0);
		int Found = 0, False = 0;
		for (int F = 0; F < 6; ++F)
		{
			const int X = (F % 3) * A.Stride() + 9, Y = (F / 3) * A.Stride() + 20;
			uint8_t* P = Px.data() + (size_t(Y) * size_t(A.Width()) + size_t(X)) * 4u;
			const DVec3 Rain = A.TexelDirection(X, Y);
			const DVec3 Side = Cross(Rain, DVec3{0.3, 0.5, 0.8}).Normalized();
			const auto At = [&](double Angle) { return Rain * std::cos(Angle) + Side * std::sin(Angle); };
			P[2] = 200;
			False += W::AnyShaftsNear(A, Px.data(), Rain, 5.0 * Texel) ? 1 : 0; // rain without cloud cover draws none
			P[0] = 220;
			Found += W::AnyShaftsNear(A, Px.data(), Rain, 0.0) ? 1 : 0;
			Found += W::AnyShaftsNear(A, Px.data(), At(4.0 * Texel), 8.0 * Texel) ? 1 : 0;
			False += W::AnyShaftsNear(A, Px.data(), At(12.0 * Texel), 8.0 * Texel) ? 1 : 0;
			P[0] = P[2] = 0;
		}
		Check(Found == 12, "rain search: finds a raining cell in reach (" + std::to_string(Found) + "/12)");
		Check(False == 0, "rain search: ignores dry, clear and distant cells");
	}

	/** Climate eras and disasters fold into the weather (AVCore Pure/AVHazards.h). */
	void HazardOverlay()
	{
		W::WorldParams P = TemperateParams();
		const DVec3 Vent = DVec3{1, 0.2, 0.3}.Normalized();
		W::Climate C;
		C.Moisture = 0.3;
		C.TemperatureC = 20.0;
		// No events, no era: exactly the old model.
		const W::Cell Plain = W::Evaluate(P, Vent, C, 5000.0);
		const W::Cell Nat = W::EvaluateNatural(P, Vent, C, 5000.0);
		Check(Plain.Coverage == Nat.Coverage && Plain.Dust == Nat.Dust && Plain.WindEast == Nat.WindEast, "hazards: no events leave the weather unchanged");

		AV::Hazard::Event E;
		E.Type = AV::Hazard::Kind::Eruption;
		E.Center = Vent;
		DVec3 East, North;
		AV::Hazard::LocalAxes(Vent, East, North);
		E.Heading = North;
		E.Start = 1000.0;
		E.Duration = 7200.0;
		E.Radius = 60000.0;
		E.Severity = 0.9;
		P.Hazards.push_back(E);
		const W::Cell Col = W::Evaluate(P, Vent, C, 4000.0);
		Check(Col.Ash > 0.7 && Col.Dust >= Col.Ash && Col.Convection > 0.8 && Col.Coverage > 0.8 && Col.Storm > 0.3,
			"hazards: an eruption column over the vent (ash, towering cloud, lightning)");
		Check(W::Evaluate(P, Vent, C, 500.0).Ash == 0.0, "hazards: nothing before the eruption");
		Check(W::Evaluate(P, DVec3{-1, 0, 0}, C, 4000.0).Ash == 0.0, "hazards: nothing on the far side of the world");
		W::Atlas A;
		A.FaceSize = 128;
		std::vector<uint8_t> Rgba(size_t(A.Width()) * size_t(A.Height()) * 4u);
		W::FillAtlasRows(A, P, 4000.0, [&](int) { return C; }, 0, A.Height(), Rgba.data());
		double X = 0.0, Y = 0.0;
		A.DirectionToTexel(Vent, X, Y);
		const size_t I = (size_t(Y) * size_t(A.Width()) + size_t(X)) * 4u;
		Check(Rgba[I + 3] > 150 && Rgba[I] > 200, "hazards: the clouds see the eruption (atlas dust and cover)");

		// An ice storm snows at any temperature and raises the wind.
		W::WorldParams Q = TemperateParams();
		AV::Hazard::Event S;
		S.Type = AV::Hazard::Kind::IceStorm;
		S.Center = Vent;
		S.Heading = North;
		S.Start = 0.0;
		S.Duration = 3600.0;
		S.Radius = 40000.0;
		S.Severity = 1.0;
		Q.Hazards.push_back(S);
		const W::Cell Calm = W::EvaluateNatural(Q, Vent, C, 1800.0);
		const W::Cell Bliz = W::Evaluate(Q, Vent, C, 1800.0);
		Check(Bliz.bSnow && Bliz.Precipitation > 0.7 && Bliz.Icing > 0.7, "hazards: ice storm snows and glazes");
		Check(std::hypot(Bliz.WindEast, Bliz.WindNorth) > 2.0 * std::hypot(Calm.WindEast, Calm.WindNorth), "hazards: ice storm gales");

		// A cold era turns rain to snow.
		W::WorldParams Cold = TemperateParams();
		W::Climate Mild;
		Mild.TemperatureC = 4.0;
		Mild.Moisture = 0.6;
		Check(!W::Evaluate(Cold, Vent, Mild, 0.0).bSnow, "era: +4 C is above freezing");
		Cold.TemperatureOffsetC = -8.0;
		Check(W::Evaluate(Cold, Vent, Mild, 0.0).bSnow, "era: a cold era brings snow");

		// A warm valley under cold peaks gets rain, and a cold peak over a warm plain gets snow.
		const W::WorldParams Alps = TemperateParams();
		W::Climate Peak = Mild;
		Peak.TemperatureC = -9.0;
		const W::Cell Coarse = W::Evaluate(Alps, Vent, Peak, 0.0), Valley = W::EvaluateAbove(Alps, Vent, Peak, 0.0, 11.0);
		Check(Coarse.bSnow && !Valley.bSnow, "weather: rain in a warm valley whose climate cell is cold");
		Check(Valley.Precipitation == Coarse.Precipitation && Valley.Coverage == Coarse.Coverage && Valley.WindEast == Coarse.WindEast, "weather: the ground's temperature changes nothing else");
		Check(W::EvaluateAbove(Alps, Vent, Mild, 0.0, -3.0).bSnow, "weather: snow on a cold peak whose climate cell is mild");
		Check(W::EvaluateAbove(Q, Vent, C, 1800.0, 11.0).bSnow, "hazards: a blizzard snows whatever the ground was");
	}
} // namespace

namespace
{
	void PrecipitationStopsAboveTheClouds()
	{
		using namespace AV::Render::Weather;
		Check(PrecipitationAltitudeFade(0.0, 9500.0) == 1.0, "full precipitation at the ground");
		Check(PrecipitationAltitudeFade(9500.0, 9500.0) == 1.0, "full precipitation at the cloud tops");
		Check(PrecipitationAltitudeFade(12500.0, 9500.0) == 0.0, "none 3 km above the cloud tops");
		Check(PrecipitationAltitudeFade(1440000.0, 20000.0) == 0.0, "none from orbit (the CloudGiant dark-dot bug)");
		double Prev = 1.0;
		bool bMonotonic = true;
		for (int I = 0; I <= 100; ++I)
		{
			const double F = PrecipitationAltitudeFade(9000.0 + 40.0 * I, 9500.0);
			bMonotonic = bMonotonic && F <= Prev + 1e-12 && F >= 0.0 && F <= 1.0;
			Prev = F;
		}
		Check(bMonotonic, "fade is monotonic and within 0..1");
	}
	void DropTrianglesClipsOnlyFlaggedVertices()
	{
		SphereCapParams P;
		P.Centre = DVec3{0, 0, 1};
		P.Radius = 500000.0;
		P.Extent = 300.0;
		P.InnerSpacing = 10.0;
		P.Rings = 8;
		P.Segments = 16;
		SphereCapMesh M;
		BuildSphereCap(P, M);
		const size_t Tris = M.Indices.size() / 3;
		std::vector<uint8_t> Keep(static_cast<size_t>(M.NumVertices()), 1);
		Check(DropTriangles(M, Keep) == 0 && M.Indices.size() / 3 == Tris, "trim: all kept keeps every triangle");
		// Reject the outer ring's first vertex: exactly the triangles using it go.
		const uint32_t V = 1u + static_cast<uint32_t>((P.Rings - 1) * P.Segments);
		size_t Using = 0;
		for (size_t T = 0; T < M.Indices.size(); T += 3)
		{
			Using += (M.Indices[T] == V || M.Indices[T + 1] == V || M.Indices[T + 2] == V) ? 1 : 0;
		}
		Keep[V] = 0;
		const size_t Removed = DropTriangles(M, Keep);
		bool bNone = true;
		for (uint32_t I : M.Indices)
		{
			bNone &= I != V;
		}
		Check(Removed == Using && Using > 0, "trim: removes exactly the triangles touching a rejected vertex");
		Check(bNone && M.Indices.size() % 3 == 0, "trim: no index to a rejected vertex remains");
	}

}

namespace
{
	namespace TR = AV::Render::Trails;

	TR::Field MakeField(int Size = 256)
	{
		TR::FieldConfig C;
		C.Size = Size;
		return TR::Field(C);
	}

	// A point on a 500 km planet, its up, and tangent axes there.
	const DVec3 GUp = DVec3{0.3, -0.5, 0.81}.Normalized();
	const DVec3 GGround = GUp * 500000.0;

	TR::Stamp Foot(const DVec3& At, const DVec3& Fwd, bool bLeft, const TR::Clocks& C, uint8_t Mat = AV::Mat::Snow, double SnowCover = 0.0)
	{
		TR::ContactParams P;
		P.Kind = TR::Shape::Foot;
		P.A = At;
		P.Forward = Fwd;
		P.bLeft = bLeft;
		P.HalfWidth = 0.05;
		P.AreaM2 = 0.03;
		P.LoadN = 80.0 * 9.81;
		TR::Stamp S;
		TR::MakeStamp(P, TR::GroundResponse(Mat, SnowCover), C, S);
		return S;
	}

	TR::Stamp Wheel(const DVec3& A, const DVec3& B, const TR::Clocks& C, uint8_t Mat = AV::Mat::Snow)
	{
		TR::ContactParams P;
		P.Kind = TR::Shape::Capsule;
		P.A = A;
		P.B = B;
		P.Forward = (B - A).Normalized();
		P.HalfWidth = 0.1;
		P.AreaM2 = 0.2 * 0.15;
		P.LoadN = 4000.0;
		TR::Stamp S;
		TR::MakeStamp(P, TR::GroundResponse(Mat, 0.0), C, S);
		return S;
	}

	void TrailMaterialTable()
	{
		const TR::MaterialResponse Snow = TR::ResponseOf(AV::Mat::Snow), Sand = TR::ResponseOf(AV::Mat::Sand);
		const TR::MaterialResponse Rock = TR::ResponseOf(AV::Mat::Rock), Grass = TR::ResponseOf(AV::Mat::Grass);
		Check(Snow.SnowDepth > Sand.GranularDepth && Sand.GranularDepth > Grass.GranularDepth, "snow deeper than sand deeper than turf");
		Check(Rock.SnowDepth == 0.0 && Rock.GranularDepth == 0.0 && Rock.Grass == 0.0, "rock does not deform");
		Check(TR::ResponseOf(AV::Mat::Regolith).GranularDepth > 0.02, "moon regolith takes boot prints");
		Check(Grass.Grass == 1.0, "grass is trampled");
		const TR::MaterialResponse Fresh = TR::GroundResponse(AV::Mat::Rock, 1.0);
		Check(std::fabs(Fresh.SnowDepth - TR::FreshSnowDepthAtFullCover) < 1e-12, "fresh snow covers rock");
		Check(TR::GroundResponse(AV::Mat::Grass, 1.0).Grass == 0.0, "grass under 25 cm of snow is buried");
		Check(TR::GroundResponse(AV::Mat::Snow, 0.2).SnowDepth == Snow.SnowDepth, "light fresh snow does not thin a snowfield");
		for (int I = 0; I < AV::DefaultMaterialCount; ++I)
		{
			const TR::MaterialResponse R = TR::ResponseOf(static_cast<uint8_t>(I));
			if (R.SnowDepth < 0.0 || R.SnowDepth > 0.5 || R.GranularDepth < 0.0 || R.GranularDepth > 0.2 || R.Grass < 0.0 || R.Grass > 1.0)
			{
				Check(false, std::string("material response in range: ") + AV::MaterialInfo(static_cast<uint8_t>(I)).Name);
			}
		}
	}

	void LakeWaterLook()
	{
		const AV::DVec3 Sea = AV::Water::Optics().Albedo(), Lake = AV::Water::LakeOptics().Albedo();
		Check(Lake.Y > 1.5 * Lake.Z && Lake.X > 0.75 * Lake.Y && Lake.X < Lake.Y, "lake water glows olive-brown, not blue or green");
		Check(Lake.Y < 0.6 * Sea.Y && Lake.Z < 0.2 * Sea.Z, "lake water is much darker than the sea's");
		Check(AV::Water::LakeOptics().Transmittance(4.0).Y > 0.5, "a lake bed 4 m down still shows");
		const AV::DVec3 Top = AV::Water::LakeSurfaceOptics().Transmittance(5.0), TopGlow = AV::Water::LakeSurfaceOptics().Albedo();
		Check(Top.X > 0.6 * Top.Y && Top.Z > 0.75 * Top.Y, "lake shallows seen from above are neither lime nor yellow");
		Check(TopGlow.Y < 0.6 * Sea.Y && TopGlow.Y > 0.05 && TopGlow.X > 0.4 * TopGlow.Y, "a deep lake seen from above is dark, but not a black hole");
		const AV::DVec3 Pool = AV::Water::MarshSurfaceOptics().Transmittance(1.0), Rim = AV::Water::MarshSurfaceOptics().Transmittance(0.1);
		Check(Pool.X < 0.1 && Pool.Y < 0.1 && Rim.Y > 0.6, "half a metre of marsh water hides the mud, its rim doesn't"); // down and back up
		// Over pale sand in the shallows and through the visor the water must not turn green: red stays near green.
		const AV::DVec3 T = AV::Water::LakeOptics().Transmittance(2.0);
		Check(T.X > 0.8 * T.Y && T.Z < T.X, "lake shallows are brownish, not bright green");
		namespace UW = AV::Render::Underwater;
		const auto Seen = UW::SeenThroughVisor(AV::Water::LakeOptics(), 0.8 * UW::LakeBalance(1.0));
		const double Red = Seen.Scattering.X / Seen.Absorption.X, Green = Seen.Scattering.Y / Seen.Absorption.Y, Blue = Seen.Scattering.Z / Seen.Absorption.Z;
		Check(Red > 0.8 * Green && Red < 1.2 * Green && Blue < 0.6 * Red, "under water a lake is olive, neither lime nor orange");
		// What a swimmer sees of a grey bed: daylight down 3.8 m, then 2.4 m to the eye (it was lime green, red / green 0.58).
		const AV::DVec3 Kd = UW::DaylightAttenuation(Seen.Absorption, Seen.Scattering);
		const auto Bed = [&](double A, double S, double K) { return std::exp(-K * 3.8 - (A + S) * 2.4); };
		const double BedRed = Bed(Seen.Absorption.X, Seen.Scattering.X, Kd.X), BedGreen = Bed(Seen.Absorption.Y, Seen.Scattering.Y, Kd.Y);
		Check(BedRed > 0.85 * BedGreen && BedRed < 1.2 * BedGreen, "a pond's bed from above looks brown, not green");
		Check(AV::Water::RippleCausticShare(1.0) == 1.0 && AV::Water::RippleCausticShare(12.0) == 0.0, "no ripple caustics on a deep bed");
		Check(UW::LakeBalance(0.0) == 1.0 && UW::LakeDarkenEv(0.0) == 0.0, "the sea keeps its look");
	}

	void InlandWaterMap()
	{
		// A coast along X = 0 (sea to the west), a pond 1 km across 8 km inland, a lake 3 km across, and an islet off the coast.
		AV::Water::InlandParams P;
		P.Centre = DVec3{0.2, 0.3, 0.9}.Normalized();
		P.Radius = 500000.0;
		AV::Water::InlandMap Axes;
		Axes = AV::Water::BuildInlandMap(P, [](const DVec3&) { return false; });
		auto At = [&](double X, double Y) { return (Axes.Up * P.Radius + Axes.AxisX * X + Axes.AxisY * Y).Normalized() * P.Radius; };
		const auto M = AV::Water::BuildInlandMap(P, [&](const DVec3& D)
		{
			const double X = AV::Dot(D, Axes.AxisX) * P.Radius, Y = AV::Dot(D, Axes.AxisY) * P.Radius;
			const bool bIslet = std::hypot(X + 6000.0, Y) < 700.0, bPond = std::hypot(X - 8000.0, Y) < 500.0;
			return (X < 0.0 && !bIslet) || bPond || std::hypot(X - 12000.0, Y + 8000.0) < 1500.0;
		});
		Check(M.IsValid() && Axes.IsValid(), "inland map is built");
		Check(M.Sample(At(-10000.0, 3000.0)) == 0.0, "the open sea is sea");
		Check(M.Sample(At(-100.0, 0.0)) == 0.0, "the shallows of the coast are sea");
		Check(M.Sample(At(-6000.0, 900.0)) == 0.0, "the water round an islet is sea");
		Check(M.Sample(At(8000.0, 0.0)) > 0.99 && M.Sample(At(8480.0, 0.0)) > 0.99, "a pond is lake water from bank to bank");
		Check(std::fabs(M.Sample(At(12000.0, -8000.0)) - P.LargeLakeShare) < 0.01 && std::fabs(M.Sample(At(13480.0, -8000.0)) - P.LargeLakeShare) < 0.01,
			"a large lake is clearer than a pond, up to its bank");
		Check(M.Sample(At(5000.0, 5000.0)) > 0.99, "water in a cave far from the coast is lake water");
		Check(M.Sample(At(23900.0, 0.0)) < 0.2 && M.Sample(At(40000.0, 0.0)) == 0.0, "the map fades out at its edge");
		Check(M.Sample(At(8000.0, 0.0) * -1.0) == 0.0, "the far side of the body reads as sea");
		double Step = 0.0;
		for (double X = 0.0; X < 6000.0; X += 20.0)
		{
			Step = std::max(Step, std::fabs(M.Sample(At(X + 20.0, 0.0)) - M.Sample(At(X, 0.0))));
		}
		Check(Step < 0.08, "sea turns into lake water softly");
		// A pond and a sea both smaller than the open-sea limit are ponds, wherever they lie.
		P.OpenAreaM2 = 1.0e12;
		const auto None = AV::Water::BuildInlandMap(P, [&](const DVec3& D) { return AV::Dot(D, Axes.AxisX) < 0.0; });
		Check(std::fabs(None.Sample(At(-3000.0, 0.0)) - P.LargeLakeShare) < 0.01, "below the area limit nothing is open sea");
		Check(AV::Water::InlandHalfExtent(500000.0, 0.0) == 24000.0 && AV::Water::InlandHalfExtent(500000.0, 1.0e6) == 120000.0, "the map grows with altitude, within bounds");
	}

	void UnderwaterDepthLook()
	{
		namespace UW = AV::Render::Underwater;
		const AV::Water::Optics O;
		// The closed form against a fine sum, looking up, level and down, for every channel's numbers.
		bool bExact = true;
		for (double Ext : {0.03, 0.08, 0.35})
		{
			for (double Kd : {0.04, 0.1, 0.42})
			{
				for (double Up : {-0.9, -0.2, 0.0, 0.2, 0.75, 1.0})
				{
					const double Depth = 30.0, L = Up > 0.0 ? std::min(200.0, Depth / Up) : 200.0;
					double Sum = 0.0;
					const int N = 20000;
					for (int I = 0; I < N; ++I)
					{
						const double S = (I + 0.5) / N * L;
						Sum += std::exp(-Kd * (Depth - Up * S)) * std::exp(-Ext * S) * L / N;
					}
					const double P = UW::InscatterPath(Ext, Kd, Depth, Up, L);
					bExact = bExact && std::fabs(P - Sum) < 1e-3 * Sum;
				}
			}
		}
		Check(bExact, "in-scatter along a ray matches a brute-force sum");
		Check(std::fabs(UW::InscatterPath(0.05, 0.05, 0.0, 1.0, 10.0) - 10.0) < 1e-6, "no loss along the ray: its full length");

		// The horizon is not an edge: just above and just below it look alike at 35 m.
		const UW::Medium Deep = UW::SeenThroughVisor(O, UW::BalanceAtDepth(35.0));
		const AV::DVec3 DeepExt = Deep.Absorption + Deep.Scattering, DeepKd = UW::DaylightAttenuation(Deep.Absorption, Deep.Scattering);
		const double Above = UW::InscatterPath(DeepExt.Y, DeepKd.Y, 35.0, 0.05, 400.0), Below = UW::InscatterPath(DeepExt.Y, DeepKd.Y, 35.0, -0.05, 400.0);
		Check(Above > Below && Above < 1.25 * Below, "no hard edge at the horizon");

		// What the eye sees of level water: exposure adapts to it, less the bias, so its brightness is 2^bias.
		bool bDarker = true, bBluer = true;
		double LastEv = 1.0, LastBlue = 0.0;
		for (double D : {8.0, 15.0, 20.0, 27.6, 35.0, 60.0})
		{
			const double Ev = UW::DarkenEv(O, D, 0.4);
			const UW::Medium M = UW::SeenThroughVisor(O, UW::BalanceAtDepth(D));
			const AV::DVec3 Ext = M.Absorption + M.Scattering, Kd = UW::DaylightAttenuation(M.Absorption, M.Scattering);
			const double Green = M.Scattering.Y * UW::InscatterPath(Ext.Y, Kd.Y, D, 0.0, 400.0);
			const double Blue = M.Scattering.Z * UW::InscatterPath(Ext.Z, Kd.Z, D, 0.0, 400.0) / Green;
			bDarker = bDarker && Ev < LastEv;
			bBluer = bBluer && Blue > LastBlue;
			LastEv = Ev;
			LastBlue = Blue;
		}
		Check(bDarker, "deeper is always darker");
		Check(bBluer, "deeper is always bluer");
		Check(UW::DarkenEv(O, 5.0, 0.4) == 0.0 && UW::DarkenEv(O, -2.0, 0.4) == 0.0, "the shallow reef and the surface keep their exposure");
		Check(UW::BalanceAtDepth(8.0) == 1.0, "the shallow reef keeps its colours");
		Check(UW::DarkenEv(O, 35.0, 0.4) < -0.8 && UW::DarkenEv(O, 5000.0, 0.4) == -UW::MaxDarkenEv, "35 m is clearly darker, the abyss still readable");
		Check(UW::DarkenEv(O, 35.0, 0.0) == 0.0, "share 0 is the old exposure");
	}

	void VegetationRange()
	{
		namespace VG = AV::Vegetation;
		Check(VG::WantsDraw(true, 1e9, 0.0) && VG::WantsDraw(false, 1e9, 0.0), "no draw distance: always drawn");
		bool bSafe = true, bStable = true;
		for (double Cull : {24.0, 50.0, 90.0, 5000.0})
		{
			// Swim or fly away and back in 1 m steps: never hidden within the draw distance, one change each way.
			bool bDrawn = true;
			int Changes = 0;
			for (int Step = 0; Step <= 400; ++Step)
			{
				const double D = Cull - 100.0 + (Step <= 200 ? Step : 400 - Step);
				const bool bNext = VG::WantsDraw(bDrawn, D, Cull);
				Changes += bNext != bDrawn ? 1 : 0;
				bDrawn = bNext;
				bSafe = bSafe && (bDrawn || D > Cull);
			}
			bStable = bStable && Changes == 2 && bDrawn;
			// Hovering at any one distance settles at once.
			for (double D = Cull - 5.0; D < Cull + 25.0; D += 0.5)
			{
				const bool A = VG::WantsDraw(true, D, Cull), B = VG::WantsDraw(A, D, Cull);
				bStable = bStable && A == B;
			}
		}
		Check(VG::AirReach(1.0, 2.0, 3.0) == 1.0 && VG::AirReach(3.0, 0.0, 3.0) == 1.0, "on foot trees keep their own distance");
		Check(VG::AirReach(1.0, 250.0, 3.0) == 2.0 && VG::AirReach(1.0, 5000.0, 3.0) == 3.0, "from the air trees reach farther, up to the limit");
		Check(VG::AirReach(2.5, 900.0, 1.0) == 1.0, "a limit of 1 turns it off");
		int Changes = 0, Flips = 0;
		double Reach = 1.0;
		for (int Step = 0; Step <= 1200; ++Step)
		{
			const double H = Step <= 600 ? Step : 1200 - Step;
			const double Next = VG::AirReach(Reach, H, 3.0);
			Changes += Next != Reach ? 1 : 0;
			double Bumpy = Next;
			for (int K = 0; K < 20; ++K)
			{
				const double Again = VG::AirReach(Bumpy, H + (K % 2 ? 10.0 : -10.0), 3.0);
				Flips += K >= 4 && Again != Bumpy ? 1 : 0;
				Bumpy = Again;
			}
			Reach = Next;
		}
		Check(Reach == 1.0 && Changes >= 8 && Changes <= 18, "climbing and landing change the reach in a few steps");
		Check(Flips == 0, "a bumpy level flight never flips the reach");
		Check(VG::BandReach(0, 1) == 1.0 && VG::BandReach(0, 4) == 0.5 && VG::BandReach(3, 4) == 1.0 && VG::BandReach(1, 4) < VG::BandReach(2, 4), "grass thins out over the outer half of its reach");
		// Made before it can be seen, at any speed on foot or in low flight; kept while someone walks to and fro at the edge.
		Check(VG::MadeReach(1.0, 3.0) == 1.0 && VG::MadeReach(1.0, 1.0) == 1.0, "on the ground no tree is made ahead of its draw distance");
		Check(VG::MadeReach(1.25, 3.0) == 1.75 && VG::MadeReach(3.0, 3.0) == 3.0 && VG::MadeReach(2.75, 3.0) == 3.0, "in the air trees are made two steps of the climb ahead, never past the limit");
		Check(VG::PlantSpread(32.0) * VG::PlantSpread(32.0) >= 1.5 * 32.0 * 32.0, "no plant of a chunk stands outside the spread");
		{
			// A rock drawn to 1,200 m that is walked towards is made before it is shown, and not given up on the way back at once.
			bool bMade = false, bGap = false;
			for (double D = 2000.0; D > 0.0; D -= 1.0)
			{
				bMade = VG::WantsCover(bMade, D, 1200.0, VG::CoverMargin(0.0));
				bGap |= VG::WantsDraw(false, D, 1200.0) && !bMade;
			}
			Check(!bGap && VG::WantsCover(true, 1230.0, 1200.0, 20.0) && !VG::WantsCover(true, 1261.0, 1200.0, 20.0), "plants are made before they are due and kept a little past it");
		}
		Check(VG::CoverMargin(0.0) == 20.0 && VG::CoverMargin(6.7) > 33.0 && VG::CoverMargin(300.0) == 150.0, "grass is made two seconds ahead of the walker");
		Check(VG::WantsCover(false, 100.0, 90.0, 20.0) && !VG::WantsCover(false, 115.0, 90.0, 20.0) && VG::WantsCover(true, 115.0, 90.0, 20.0) && !VG::WantsCover(true, 160.0, 90.0, 20.0), "grass comes near its reach and goes well past it");
		namespace PS = AV::Render::PlantSizes;
		Check(PS::LiesDown("Fallen Log") && !PS::LiesDown("Tree Stump") && PS::RestsOnGround("Tree Stump") && !PS::RestsOnGround("Broadleaf Tree") && !PS::LiesDown(nullptr), "logs lie down, stumps stand");
		Check(VG::TreeCull(1500.0, 3.0) == 4500.0 && VG::TreeCull(5000.0, 3.0) == 5000.0 && VG::TreeCull(6000.0, 2.0) == 6000.0 && VG::TreeCull(0.0, 2.0) == 0.0,
			"the reach never shortens a draw distance nor passes the limit");
		Check(bSafe, "a component with an instance in range is always drawn");
		Check(bStable, "leaving and returning flips once each way, hovering never flips");
	}

	void TrailSinkFractions()
	{
		const double Boot = TR::Pressure(80.0 * 9.81, 0.03);
		const double Tyre = TR::Pressure(4000.0, 0.03);
		Check(Boot > 20000.0 && Boot < 30000.0, "boot pressure ~26 kPa");
		Check(TR::SnowSinkFraction(Boot) > 0.8, "a boot sinks most of the way through fresh snow");
		Check(TR::SnowSinkFraction(Tyre) > 0.99, "a tyre sinks to the base");
		Check(TR::GranularSinkFraction(Boot) > 0.5 && TR::GranularSinkFraction(Boot) < 0.8, "a boot sinks ~2/3 into loose sand");
		Check(TR::GranularSinkFraction(Tyre) == 1.0, "a loaded tyre ruts the full loose layer");
		Check(TR::Pressure(100.0, 0.0) == 0.0, "zero area is no pressure (no divide by zero)");
		double Prev = 0.0;
		bool bMono = true;
		for (int I = 0; I <= 100; ++I)
		{
			const double F = TR::SnowSinkFraction(I * 3000.0);
			bMono = bMono && F >= Prev && F <= 1.0;
			Prev = F;
		}
		Check(bMono, "snow sink grows with pressure and stays <= 1");
	}

	void TrailClocksAirlessNeverFill()
	{
		TR::Clocks C;
		TR::ClockInputs In;
		In.DensityRatio = 0.0;
		In.WindSpeed = 50.0; // stray value: no air, no transport
		In.TemperatureC = -150.0;
		for (int I = 0; I < 1000; ++I)
		{
			TR::AdvanceClocks(C, In, 1000.0);
		}
		Check(C.Snow == 0.0 && C.Sand == 0.0, "airless: neither clock moves");
		Check(std::fabs(C.Time - 1.0e6) < 1e-6, "time still advances");
		TR::Field F = MakeField();
		F.Follow(GGround, GUp);
		TR::Clocks C0;
		F.Add(Foot(GGround, F.GetPlane().AxisX, true, C0, AV::Mat::Regolith));
		Check(F.Query(GGround, C).SandDepth > 0.015, "a moon boot print is still there after 11 days");
	}

	void TrailBlizzardFillsTracks()
	{
		TR::Clocks Calm, Storm;
		TR::ClockInputs CalmIn, StormIn;
		CalmIn.TemperatureC = -8.0;
		StormIn.TemperatureC = -8.0;
		StormIn.Snowfall = 1.0;
		StormIn.WindSpeed = 15.0;
		StormIn.LooseSnow = 1.0;
		for (int I = 0; I < 3600; ++I)
		{
			TR::AdvanceClocks(Calm, CalmIn, 1.0);
			TR::AdvanceClocks(Storm, StormIn, 1.0);
		}
		Check(Calm.Snow == 0.0, "calm, cold, dry: tracks keep");
		Check(Storm.Snow > 0.25, "a blizzard fills a 25 cm track within an hour (" + std::to_string(Storm.Snow) + " m)");
		TR::Clocks Snowing;
		TR::ClockInputs SnowIn;
		SnowIn.Snowfall = 1.0;
		SnowIn.TemperatureC = -3.0;
		TR::AdvanceClocks(Snowing, SnowIn, 3600.0);
		double Cover = 0.0, Prints = 0.0;
		TR::Clocks Both;
		for (int I = 0; I < 600; ++I)
		{
			Cover = W::StepSnow(Cover, 0.8, -3.0, 1.0);
			TR::ClockInputs In = SnowIn;
			In.Snowfall = 0.8;
			TR::AdvanceClocks(Both, In, 1.0);
			Prints = Both.Snow;
		}
		Check(std::fabs(Cover * TR::FreshSnowDepthAtFullCover - Prints) < 1e-6, "prints fill as fast as the ground around them");
		Check(Snowing.Snow > TR::FreshSnowDepthAtFullCover, "an hour of heavy snow buries any footprint");
		TR::ClockInputs Field = CalmIn;
		Field.WindSpeed = 14.0;
		Field.LooseSnow = 1.0;
		Check(TR::SnowFillRate(Field) > 0.0, "wind drifts a snowfield into its tracks without a snowfall");
		Field.TemperatureC = 0.5;
		Check(std::fabs(TR::SnowFillRate(Field) - 0.5 * TR::MeltRate) < 1e-12, "wet snow does not drift");
		TR::Clocks Warp;
		TR::AdvanceClocks(Warp, SnowIn, 100.0, 1.0);
		Check(std::fabs(Warp.Snow - 100.0 * TR::SnowfallRate) < 1e-12 && Warp.Time == 1.0, "time warp speeds the snow up, not the grass");
		TR::Clocks Thaw;
		TR::ClockInputs ThawIn;
		ThawIn.TemperatureC = 4.0;
		TR::AdvanceClocks(Thaw, ThawIn, 3600.0);
		Check(Thaw.Snow > 0.02, "a thaw softens tracks");
	}

	void TrailSaltationThreshold()
	{
		TR::ClockInputs In;
		In.WindSpeed = 5.0;
		Check(TR::SandFillRate(In) == 0.0, "5 m/s does not move sand");
		In.WindSpeed = 15.0;
		const double T = 0.05 / TR::SandFillRate(In);
		Check(T < 1800.0 && T > 60.0, "a 15 m/s wind fills a 5 cm print in minutes (" + std::to_string(T) + " s)");
		In.DensityRatio = 0.01; // Mars-like thin air
		In.WindSpeed = 30.0;
		Check(TR::SandFillRate(In) == 0.0, "thin air needs a far stronger wind");
		In.WindSpeed = 80.0;
		Check(TR::SandFillRate(In) > 0.0, "a thin-air gale still moves sand");
		In.DensityRatio = 1.0;
		In.WindSpeed = 0.0;
		In.Rain = 1.0;
		Check(TR::SandFillRate(In) > 0.0, "rain slumps prints in sand");
	}

	void TrailPackRoundTrip()
	{
		bool bOk = true;
		for (int I = -40; I <= 40; ++I)
		{
			const double H = I * 37.3 + 0.013;
			const double Hd = std::fmod(I * 0.77 + 10.0, TR::TwoPi) - TR::Pi;
			const float P = TR::PackHeightHeading(H, Hd);
			double H2 = 0, Hd2 = 0;
			TR::UnpackHeightHeading(P, H2, Hd2);
			double DA = std::fabs(Hd2 - Hd);
			DA = std::fmod(DA, TR::TwoPi);
			DA = DA > TR::Pi ? TR::TwoPi - DA : DA;
			bOk = bOk && std::fabs(H2 - H) <= 0.5 * TR::HeightStep + 1e-9 && DA <= TR::Pi / 256.0 + 1e-9;
			bOk = bOk && static_cast<double>(P) == std::floor(static_cast<double>(P)) && P > 0.0f && P < 16777216.0f;
		}
		Check(bOk, "packed height (2.5 cm) and heading (0.7 deg) round-trip, exact integers in float");
		double H = 0, Hd = 0;
		TR::UnpackHeightHeading(0.0f, H, Hd);
		Check(std::fabs(H + 32768.0 * TR::HeightStep) < 1e-9, "empty texel decodes far below anything");
	}

	void TrailFootprintShape()
	{
		TR::Field F = MakeField(512);
		F.Follow(GGround, GUp);
		const TR::Plane& P = F.GetPlane();
		const TR::Clocks C;
		F.Add(Foot(GGround, P.AxisX, true, C));
		const TR::Cascade& K = F.GetCascade(0);
		const double T = K.GetTexel();
		int Inside = 0;
		double MinU = 1e9, MaxU = -1e9, MinV = 1e9, MaxV = -1e9, MaxDepth = 0.0;
		for (int J = -20; J < 20; ++J)
		{
			for (int I = -20; I < 20; ++I)
			{
				const TR::Decoded D = TR::Decode(K.At(I, J), C, 0.0);
				MaxDepth = std::max(MaxDepth, D.SnowDepth);
				if (D.SnowDepth > 0.5 * 0.30 * 0.85)
				{
					++Inside;
					MinU = std::min(MinU, (I + 0.5) * T);
					MaxU = std::max(MaxU, (I + 0.5) * T);
					MinV = std::min(MinV, (J + 0.5) * T);
					MaxV = std::max(MaxV, (J + 0.5) * T);
				}
			}
		}
		const double Area = Inside * T * T;
		Check(Area > 0.018 && Area < 0.04, "sole area ~0.025 m2 (" + std::to_string(Area) + ")");
		Check(MaxU - MinU > 0.24 && MaxU - MinU < 0.34, "sole ~29 cm long along the heading");
		Check(MaxV - MinV > 0.07 && MaxV - MinV < 0.13, "sole ~11 cm wide");
		Check(MaxDepth > 0.24 && MaxDepth <= 0.30, "boot sinks ~26 cm into 30 cm of snow");
		// Toe is wider than the heel.
		auto Width = [&](double U)
		{
			int N = 0;
			const int I = static_cast<int>(std::floor(U / T));
			for (int J = -20; J < 20; ++J)
			{
				N += TR::Decode(K.At(I, J), C, 0.0).SnowDepth > 0.1 ? 1 : 0;
			}
			return N;
		};
		int Front = 0, Back = 0;
		for (int J = -20; J < 20; ++J)
		{
			for (int I = -20; I < 20; ++I)
			{
				const bool bIn = TR::Decode(K.At(I, J), C, 0.0).SnowDepth > 0.1;
				Front += bIn && I >= 0 ? 1 : 0;
				Back += bIn && I < 0 ? 1 : 0;
			}
		}
		Check(Front > Back && Width(0.075) >= Width(-0.088), "toe at +heading is broader than the heel");
		// Left and right are mirror images.
		TR::Field F2 = MakeField(512);
		F2.Follow(GGround, GUp);
		F2.Add(Foot(GGround, P.AxisX, false, C));
		bool bMirror = true;
		for (int J = -10; J < 10 && bMirror; ++J)
		{
			for (int I = -20; I < 20; ++I)
			{
				const double L = TR::Decode(K.At(I, J), C, 0.0).SnowDepth;
				const double R = TR::Decode(F2.GetCascade(0).At(I, -1 - J), C, 0.0).SnowDepth;
				if (std::fabs(L - R) > 0.02) { bMirror = false; break; }
			}
		}
		Check(bMirror, "right sole mirrors the left");
	}

	void TrailWheelTrack()
	{
		TR::Field F = MakeField(512);
		F.Follow(GGround, GUp);
		const TR::Plane& P = F.GetPlane();
		const TR::Clocks C;
		F.Add(Wheel(GGround - P.AxisX * 2.0, GGround + P.AxisX * 2.0, C, AV::Mat::Sand));
		// 2.5 cm cascade: 4 m x 0.2 m.
		const TR::Cascade& K = F.GetCascade(0);
		int N = 0;
		double MaxD = 0.0;
		for (int J = -20; J < 20; ++J)
		{
			for (int I = -100; I < 100; ++I)
			{
				const double D = TR::Decode(K.At(I, J), C, 0.0).SandDepth;
				N += D > 0.035 ? 1 : 0;
				MaxD = std::max(MaxD, D);
			}
		}
		const double Area = N * K.GetTexel() * K.GetTexel();
		// Half its depth or more over the middle ~11 cm: the sides of a rut in dry sand lie at the angle of repose.
		Check(Area > 0.35 && Area < 0.6, "4 m x 20 cm track, sloping sides (" + std::to_string(Area) + " m2)");
		Check(MaxD > 0.06 && MaxD <= 0.07 + 1e-6, "tyre ruts nearly the full 7 cm of loose sand (" + std::to_string(MaxD) + ")");
		const TR::Decoded Mid = F.Query(GGround, C);
		Check(Mid.bValid && std::fabs(std::cos(Mid.Heading)) > 0.99, "track heading follows the wheel");
		Check(Mid.Flatten == 0.0, "no grass on sand");
		// The coarsest cascade sees the rut too.
		const TR::Cascade& K2 = F.GetCascade(2);
		Check(TR::Decode(K2.At(0, 0), C, 0.0).SandDepth > 0.01 && TR::Decode(K2.At(0, -1), C, 0.0).SandDepth > 0.01, "50 cm cascade shows the rut (area-preserving)");
	}

	void TrailScrollEqualsRebuild()
	{
		TR::FieldConfig Cfg;
		Cfg.Size = 128;
		TR::Field A(Cfg);
		A.Follow(GGround, GUp);
		const TR::Plane P0 = A.GetPlane();
		std::vector<TR::Stamp> All;
		std::vector<DVec3> Path;
		TR::Clocks C;
		DVec3 Cam = GGround;
		uint32_t Seed = 12345u;
		auto Rnd = [&Seed]() { Seed = Seed * 1664525u + 1013904223u; return (Seed >> 8) * (1.0 / 16777216.0); };
		for (int Step = 0; Step < 600; ++Step)
		{
			const double Ang = Rnd() * TR::TwoPi;
			const DVec3 Dir = P0.AxisX * std::cos(Ang) + P0.AxisY * std::sin(Ang);
			Cam = Cam + Dir * (0.6 + 2.0 * Rnd()); // under a finest window (3.2 m) per step: scrolls, not jumps
			C.Time += 0.5;
			C.Snow += 0.0001;
			TR::Stamp S = (Step % 3 == 0) ? Wheel(Cam, Cam + Dir * 1.5, C) : Foot(Cam, Dir, (Step & 1) != 0, C, AV::Mat::Grass, 0.5);
			All.push_back(S);
			A.Add(S);
			A.Follow(Cam, GUp);
			Path.push_back(Cam);
		}
		Check(A.GetReanchorCount() == 1, "random walk stays on one anchor");
		TR::Field B(Cfg);
		for (const TR::Stamp& S : All) { B.Add(S); }
		B.Follow(GGround, GUp);
		B.FinishRebuild();
		// The same path (a jump of a whole window would re-anchor onto another plane).
		for (const DVec3& Q : Path) { B.Follow(Q, GUp); }
		B.FinishRebuild();
		bool bSame = true;
		int Covered = 0;
		for (int K = 0; K < A.NumCascades(); ++K)
		{
			const TR::Cascade& KA = A.GetCascade(K);
			const TR::Cascade& KB = B.GetCascade(K);
			if (KA.GetCentreI() != KB.GetCentreI() || KA.GetCentreJ() != KB.GetCentreJ())
			{
				// Scroll hysteresis can leave the windows a step apart: compare the overlap.
			}
			for (int J = KA.LoJ(); J < KA.LoJ() + KA.GetSize(); ++J)
			{
				for (int I = KA.LoI(); I < KA.LoI() + KA.GetSize(); ++I)
				{
					if (!KB.InWindow(I, J)) { continue; }
					const TR::Texel& TA = KA.At(I, J);
					const TR::Texel& TB = KB.At(I, J);
					Covered += TA.A != 0.0f ? 1 : 0;
					if (!(TA == TB)) { bSame = false; }
				}
			}
		}
		Check(Covered > 100, "the walk left texels in the windows");
		Check(bSame, "scrolling incrementally gives exactly the texels of a rebuild");
	}

	void SnowDrift()
	{
		namespace SN = AV::Render::Snow;
		Check(SN::DriftAmount(0.3, 4.0, 1.0, -8.0) == 0.0, "a light breeze lifts nothing");
		Check(SN::DriftAmount(0.3, 8.0, 1.0, -8.0) > 0.05 && SN::DriftAmount(0.3, 8.0, 1.0, -8.0) < 0.5, "8 m/s: snakes of snow over the ground");
		Check(SN::DriftAmount(0.3, 16.0, 1.0, -8.0) == 1.0, "16 m/s: a ground blizzard");
		Check(SN::DriftAmount(0.0, 20.0, 1.0, -8.0) == 0.0 && SN::DriftAmount(0.3, 20.0, 1.0, 2.0) == 0.0, "no snow or wet snow: no drift");
		Check(SN::DriftAmount(0.3, 50.0, 0.0, -80.0) == 0.0, "no air: no drift");
		double Prev = 0.0;
		bool bMono = true;
		for (double U = 0.0; U < 30.0; U += 0.25)
		{
			const double A = SN::DriftAmount(0.2, U, 1.0, -5.0);
			bMono = bMono && A >= Prev && A <= 1.0;
			Prev = A;
		}
		Check(bMono, "drift grows with the wind and stays within 0..1");
		double Stream = 0.0;
		for (int I = 0; I < 100000; ++I)
		{
			Stream = SN::WrapStream(Stream - 0.37);
			if (!(Stream >= 0.0 && Stream < SN::StreamPeriod)) { Check(false, "stream offset stays inside its period"); break; }
		}
	}

	void SnowRingFollowsGround()
	{
		namespace SN = AV::Render::Snow;
		// A 20 degree slope around the camera, any direction: the ring lies on it exactly.
		double H[SN::RingSamples], Worst = 0.0;
		for (int K = 0; K < SN::RingSamples; ++K)
		{
			const double A = 6.283185307179586 * K / SN::RingSamples;
			H[K] = -1.7 + 18.0 * 0.364 * std::cos(A - 0.7);
		}
		const SN::RingProfile R = SN::FitRing(H);
		for (double A = 0.0; A < 6.28; A += 0.05)
		{
			Worst = std::max(Worst, std::fabs(R.At(A) - (-1.7 + 18.0 * 0.364 * std::cos(A - 0.7))));
		}
		Check(Worst < 1e-9, "a drift ring lies on a slope");
		// On a ball: the ground falls away evenly, so only the constant changes.
		for (double& X : H) { X = -40.0 * 40.0 / (2.0 * 3.0e5); }
		const SN::RingProfile B = SN::FitRing(H);
		Check(std::fabs(B.At(1.0) - H[0]) < 1e-12 && std::fabs(B.A1) + std::fabs(B.B1) + std::fabs(B.A2) + std::fabs(B.B2) < 1e-12, "a drift ring follows the planet's curve");
		SN::RingProfile E;
		for (int I = 0; I < 200; ++I) { E.Toward(R, 0.1); }
		Check(std::fabs(E.At(0.3) - R.At(0.3)) < 1e-6, "eased profile arrives");
	}

	void SnowLegFurrow()
	{
		TR::Clocks C;
		TR::Stamp S;
		const DVec3 T = DVec3{0, 0, 1};
		const DVec3 Next = GGround + AV::Cross(GUp, T).Normalized() * 1.4;
		Check(!TR::MakeLegFurrow(GGround, Next, TR::GroundResponse(AV::Mat::Rock, 0.3), C, S), "a dusting: prints only");
		Check(!TR::MakeLegFurrow(GGround, Next, TR::GroundResponse(AV::Mat::Sand, 0.0), C, S), "sand: prints only");
		Check(TR::MakeLegFurrow(GGround, Next, TR::GroundResponse(AV::Mat::Snow, 0.0), C, S) && S.SnowDepth > 0.08 && S.SnowDepth < 0.2, "a snowfield: legs plough a furrow, shallower than the print");
		TR::Field F = MakeField();
		F.Follow(GGround, GUp);
		F.Add(S);
		Check(F.Query((GGround + Next) * 0.5, C).SnowDepth > 0.08, "the furrow joins two prints of a foot");
		// Its wall is never steeper than two texels can show, whatever its angle to them.
		const TR::PlaneStamp G = TR::ToPlane(S, F.GetPlane());
		double Steepest = 0.0;
		for (int I = 0; I < 400; ++I)
		{
			const double A = I * 0.0157, Du = 0.0125 * std::cos(A), Dv = 0.0125 * std::sin(A);
			const double U = 0.5 * (G.Au + G.Bu) + (I % 20 - 10) * 0.013, V = 0.5 * (G.Av + G.Bv) + (I / 20 - 10) * 0.013;
			Steepest = std::max(Steepest, std::fabs(TR::Coverage(S, G, U + Du, V + Dv, 0.025) - TR::Coverage(S, G, U - Du, V - Dv, 0.025)));
		}
		Check(Steepest > 0.3 && Steepest < 0.85, "furrow walls span more than one texel");
		TR::ClockInputs In;
		In.Snowfall = 1.0;
		In.TemperatureC = -5.0;
		TR::AdvanceClocks(C, In, 900.0);
		Check(F.Query((GGround + Next) * 0.5, C).SnowDepth == 0.0, "and fills in again");
		Check(C.Sand > 0.2, "what the boot pressed into the soil under the snow fills with it");
	}

	void SnowForcedWeather()
	{
		W::WorldParams P = TemperateParams();
		const DVec3 D = LatDir(-35.0, 120.0);
		W::Climate C;
		P.Force.Dir = D;
		P.Force.Rain = 0.8;
		Check(!W::Evaluate(P, D, C, 7.0e5).bSnow, "force: rain at 15 C");
		P.Force.TemperatureC = -8.0;
		P.Force.WindMs = 12.0;
		const W::Cell Snow = W::Evaluate(P, D, C, 7.0e5);
		Check(Snow.bSnow && std::fabs(std::hypot(Snow.WindEast, Snow.WindNorth) - 12.0) < 1e-9, "force: cold and wind turn it into driving snow");
		Check(std::fabs(W::ForcedTemperature(P, D, 15.0) + 8.0) < 1e-9 && W::ForcedTemperature(P, D * -1.0, 15.0) == 15.0, "force: only inside the zone");
	}

	void TrailRefillAndPrune()
	{
		TR::Field F = MakeField();
		F.Follow(GGround, GUp);
		TR::Clocks C;
		F.Add(Foot(GGround, F.GetPlane().AxisX, true, C));
		const double D0 = F.Query(GGround, C).SnowDepth;
		TR::ClockInputs Snow;
		Snow.Snowfall = 1.0;
		Snow.TemperatureC = -5.0;
		TR::AdvanceClocks(C, Snow, 300.0);
		const double D1 = F.Query(GGround, C).SnowDepth;
		Check(std::fabs((D0 - D1) - 300.0 * TR::SnowfallRate) < 1e-4, "print refills by exactly the snow that fell");
		Check(F.Prune(C) == 0, "a part-filled print is kept");
		TR::AdvanceClocks(C, Snow, 4.0 * 3600.0 * 3.0);
		Check(F.Query(GGround, C).SnowDepth == 0.0, "a long snowfall buries it");
		Check(F.Prune(C) == 1 && F.GetStamps().empty(), "a buried print leaves the log");
	}

	void TrailHeightTolerance()
	{
		TR::Field F = MakeField();
		F.Follow(GGround, GUp);
		const TR::Clocks C;
		F.Add(Foot(GGround, F.GetPlane().AxisX, true, C));
		Check(F.Query(GGround, C).SnowDepth > 0.1, "print on the surface");
		Check(!F.Query(GGround - GUp * 20.0, C).bValid, "not on a cave floor 20 m below");
		Check(F.Query(GGround + GUp * 0.5, C).bValid, "still matches 50 cm off (slopes, filtering)");
	}

	void TrailReanchorKeepsLog()
	{
		TR::Field F = MakeField();
		F.Follow(GGround, GUp);
		const TR::Clocks C;
		const TR::Plane P0 = F.GetPlane();
		F.Add(Foot(GGround, P0.AxisX, true, C));
		// Walk 1.5 km away along the surface, leave a print, come back.
		const DVec3 FarDir = (GGround + P0.AxisX * 1500.0).Normalized();
		const DVec3 Far = FarDir * 500000.0;
		F.Follow(Far, FarDir);
		Check(F.GetReanchorCount() == 2, "1.5 km away re-anchors");
		Check(!F.Query(GGround, C).bValid, "the first print is outside every window now");
		F.Add(Foot(Far, F.GetPlane().AxisY, false, C));
		Check(F.Query(Far, C).SnowDepth > 0.1, "a print at the far site");
		F.Follow(GGround, GUp);
		Check(F.GetReanchorCount() == 3, "walking back re-anchors again");
		Check(F.Query(GGround, C).SnowDepth > 0.1, "the first print is still there (log persistence)");
	}

	void TrailDirtyRects()
	{
		TR::Field F = MakeField(256);
		F.Follow(GGround, GUp);
		for (int K = 0; K < F.NumCascades(); ++K) { F.GetCascade(K).TakeDirty(); }
		const TR::Clocks C;
		// A print right on the storage seam of the 2.5 cm cascade (plane index 0 = storage column 0).
		F.Add(Foot(GGround, F.GetPlane().AxisY, true, C));
		std::vector<TR::Rect> D = F.GetCascade(0).TakeDirty();
		int Pixels = 0;
		bool bInside = true;
		for (const TR::Rect& R : D)
		{
			Pixels += R.Width() * R.Height();
			bInside = bInside && R.X0 >= 0 && R.Y0 >= 0 && R.X1 <= 256 && R.Y1 <= 256 && !R.Empty();
		}
		Check(D.size() >= 2 && D.size() <= 4, "a stamp across the seam splits into wrapped rectangles");
		Check(bInside && Pixels > 20 && Pixels < 1000, "dirty area is the stamp's, not the grid's");
		Check(F.GetCascade(0).TakeDirty().empty(), "taking dirty clears it");
		F.Follow(GGround + F.GetPlane().AxisX * 2.0, GUp); // 80 texels: past the 32-texel step
		std::vector<TR::Rect> S = F.GetCascade(0).TakeDirty();
		int Strip = 0;
		for (const TR::Rect& R : S) { Strip += R.Width() * R.Height(); }
		Check(Strip == 80 * 256, "scrolling uploads only the entering strip (" + std::to_string(Strip) + ")");
	}

	void TrailOutwash()
	{
		const double Weight = 15500.0 * 9.81;
		const double Vi = TR::InducedVelocity(Weight, TR::Pi * 8.0 * 8.0, 1.225);
		Check(std::fabs(Vi - 17.6) < 0.2, "saucer-sized disc: v_i ~17.6 m/s (" + std::to_string(Vi) + ")");
		Check(TR::InducedVelocity(Weight, 10.0, 0.0) == 0.0, "no air, no downwash");
		Check(TR::OutwashSpeed(Vi, 8.0, 2.0, 0.0) == 0.0, "still air under the hub");
		const double AtEdge = TR::OutwashSpeed(Vi, 8.0, 2.0, 8.0);
		Check(AtEdge > Vi, "outwash peaks near the disc edge");
		Check(TR::OutwashSpeed(Vi, 8.0, 2.0, 30.0) < 0.5 * AtEdge, "decays past the edge");
		Check(TR::OutwashSpeed(Vi, 8.0, 40.0, 8.0) < 0.05 * AtEdge, "out of ground effect at 2.5 diameters");
		double Prev = 1e9;
		bool bMono = true;
		for (int I = 0; I <= 50; ++I)
		{
			const double V = TR::OutwashSpeed(Vi, 8.0, I * 1.0, 10.0);
			bMono = bMono && V <= Prev + 1e-12;
			Prev = V;
		}
		Check(bMono, "outwash weakens as the disc climbs");
	}

	void TrailScour()
	{
		const TR::Clocks C;
		TR::Stamp S;
		Check(TR::MakeScour(GGround, 10.0, 30.0, TR::ResponseOf(AV::Mat::Snow), C, S) && S.SnowDepth > 0.05, "30 m/s outwash scours snow");
		Check(!TR::MakeScour(GGround, 10.0, 6.0, TR::ResponseOf(AV::Mat::Snow), C, S), "6 m/s does not");
		Check(!TR::MakeScour(GGround, 10.0, 40.0, TR::ResponseOf(AV::Mat::Rock), C, S), "bare rock is not scoured");
		Check(TR::MakeScour(GGround, 10.0, 30.0, TR::ResponseOf(AV::Mat::Sand), C, S) && S.SandDepth > 0.0, "sand is scoured");
		TR::Field F = MakeField();
		F.Follow(GGround, GUp);
		TR::MakeScour(GGround, 6.0, 30.0, TR::ResponseOf(AV::Mat::Snow), C, S);
		F.Add(S);
		const DVec3 X = F.GetPlane().AxisX;
		const double Centre = F.Query(GGround, C).SnowDepth;
		const double Off = F.Query(GGround + X * 4.0, C).SnowDepth;
		Check(Centre > Off && Off > 0.6 * Centre, "scour is a flat-bottomed dish, a little deeper in the middle");
		Check(F.Query(GGround + X * 6.6, C).SnowRim > 0.01, "blown snow settles in a ring past the edge");
		Check(F.Query(GGround + X * 9.5, C).SnowRim == 0.0 && F.Query(GGround + X * 9.5, C).SnowDepth == 0.0, "and the ground beyond is untouched");

		// Depth grows with exposure; Deepen updates the dish in place (one stamp per wash).
		TR::Stamp S1, S10, S60;
		TR::MakeScour(GGround, 6.0, 30.0, TR::ResponseOf(AV::Mat::Snow), C, S1, 1.0);
		TR::MakeScour(GGround, 6.0, 30.0, TR::ResponseOf(AV::Mat::Snow), C, S10, 10.0);
		TR::MakeScour(GGround, 6.0, 30.0, TR::ResponseOf(AV::Mat::Snow), C, S60, 60.0);
		Check(S1.SnowDepth < S10.SnowDepth && S10.SnowDepth < S60.SnowDepth && S60.SnowDepth > 0.2, "the dish deepens over a minute of hover");
		TR::Field G = MakeField();
		G.Follow(GGround, GUp);
		G.Add(S1);
		const uint64_t Id = G.GetLastSerial();
		const double D1 = G.Query(GGround, C).SnowDepth;
		Check(G.Deepen(Id, S60.SnowDepth, S60.SandDepth) && G.GetStamps().size() == 1, "deepened in place, still one stamp");
		Check(G.PendingRebuild() == 1, "the redraw is queued, not drawn at once");
		G.FinishRebuild();
		Check(G.Query(GGround, C).SnowDepth > 2.0 * D1, "the texels follow");
		TR::Field H = MakeField();
		H.Follow(GGround, GUp);
		S60.Serial = 0;
		H.Add(S60);
		bool bSame = true;
		for (int K = 0; K < 3; ++K)
		{
			for (int J = -60; J < 60; ++J) for (int I = -60; I < 60; ++I) bSame = bSame && G.GetCascade(K).At(I, J) == H.GetCascade(K).At(I, J);
		}
		Check(bSame, "a deepened dish equals one stamped at full depth");
	}

	void TrailJumpIsAmortised()
	{
		// Teleport-sized jumps (a frame's stale camera, AV.Player.GotoDirection) take the budgeted
		// path: no frame evaluates more than the budget plus one stamp.
		TR::Field F = MakeField(1024);
		F.Follow(GGround, GUp);
		const DVec3 X = F.GetPlane().AxisX, Y = F.GetPlane().AxisY;
		const TR::Clocks C;
		for (int I = 0; I < 400; ++I) { F.Add(Foot(GGround + X * (0.6 * I), X, (I & 1) != 0, C)); }
		TR::Stamp Sc;
		TR::MakeScour(GGround + Y * 15.0, 11.0, 25.0, TR::ResponseOf(AV::Mat::Snow), C, Sc);
		F.Add(Sc);
		for (const DVec3& To : {GGround + Y * 700.0, GGround, GGround + X * 30.0})
		{
			const DVec3 U = To.Normalized();
			long long Worst = 0;
			int Frames = 0;
			do
			{
				F.Follow(U * GGround.Length(), U);
				Worst = std::max(Worst, F.GetLastScrollTexels() + F.GetLastRebuildTexels());
				++Frames;
			} while (F.PendingRebuild() > 0 && Frames < 10000);
			Check(Worst <= F.GetConfig().RebuildBudget + 4096, "a jump never evaluates much more than the budget in one frame, even a 25 m scour (" + std::to_string(Worst) + " texels)");
		}
		Check(F.GetReanchorCount() >= 4, "each jump re-anchored (" + std::to_string(F.GetReanchorCount()) + ")");
	}

	void TrailCoarseCascadeSkipsFeet()
	{
		TR::Field F = MakeField();
		F.Follow(GGround, GUp);
		const TR::Clocks C;
		F.Add(Foot(GGround, F.GetPlane().AxisX, true, C));
		const TR::Cascade& K2 = F.GetCascade(2);
		bool bEmpty = true;
		for (int J = -4; J < 4; ++J)
		{
			for (int I = -4; I < 4; ++I)
			{
				bEmpty = bEmpty && K2.At(I, J).A == 0.0f;
			}
		}
		Check(bEmpty, "footprints stay out of the 50 cm cascade");
		const TR::Cascade& K1 = F.GetCascade(1);
		double Max = 0.0;
		for (int J = -4; J < 4; ++J)
		{
			for (int I = -4; I < 4; ++I)
			{
				Max = std::max(Max, TR::Decode(K1.At(I, J), C, 0.0).SnowDepth);
			}
		}
		Check(Max > 0.05, "the 12.5 cm cascade keeps a dimple for distant trails");
	}

	void TrailStampCap()
	{
		TR::FieldConfig Cfg;
		Cfg.Size = 64;
		Cfg.MaxStamps = 160;
		TR::Field F(Cfg);
		TR::Clocks C;
		for (int I = 0; I < 1000; ++I)
		{
			C.Time = I;
			F.Add(Foot(GGround, DVec3{1, 0, 0}, true, C));
		}
		Check(F.GetStamps().size() <= 160, "log is capped");
		Check(F.GetStamps().back().Time == 999.0, "newest stamps are kept");
	}

	void TrailGrassFlatten()
	{
		TR::Field F = MakeField();
		F.Follow(GGround, GUp);
		TR::Clocks C;
		C.Time = 100.0;
		F.Add(Wheel(GGround - F.GetPlane().AxisX, GGround + F.GetPlane().AxisX, C, AV::Mat::Grass));
		TR::Clocks Later = C;
		Later.Time = 100.0 + 60.0;
		Check(F.Query(GGround, Later).Flatten == 1.0, "a wheel keeps grass flat for a minute");
		Later.Time = 100.0 + 120.0 - 0.5 * TR::GrassRecoverSeconds;
		const double Half = F.Query(GGround, Later).Flatten;
		Check(Half > 0.5 && Half < 0.9, "then it springs back");
		Later.Time = 100.0 + 120.0 + 1.0;
		Check(F.Query(GGround, Later).Flatten == 0.0, "and stands again");
		TR::Clocks C2;
		const TR::Stamp FootGrass = Foot(GGround, DVec3{1, 0, 0}, true, C2, AV::Mat::Grass);
		Check(FootGrass.GrassHold == TR::FootGrassHold && FootGrass.SandDepth < 0.03, "a step bends grass briefly and lightly marks turf");
	}
	void TrailAmortisedRebuild()
	{
		// A long session: 10 km of walking and 3 km of taxiing near the anchor's area.
		TR::Field F = MakeField(1024);
		F.Follow(GGround, GUp);
		const TR::Plane P0 = F.GetPlane();
		TR::Clocks C;
		for (int I = 0; I < 14000; ++I)
		{
			const double A = I * 0.013;
			const DVec3 At = GGround + (P0.AxisX * std::cos(A) + P0.AxisY * std::sin(A)) * (30.0 + 0.01 * I);
			F.Add(Foot(At, P0.AxisY, (I & 1) != 0, C, AV::Mat::Snow));
		}
		for (int I = 0; I < 7500; ++I)
		{
			const DVec3 At = GGround + P0.AxisX * (-200.0 + I * 0.4) + P0.AxisY * (I % 3 - 1) * 1.8;
			F.Add(Wheel(At, At + P0.AxisX * 0.4, C, AV::Mat::Snow));
		}
		// Walk away 1.2 km and back: re-anchors twice; each rebuild is spread over frames.
		const DVec3 FarDir = (GGround + P0.AxisX * 1200.0).Normalized();
		F.Follow(FarDir * 500000.0, FarDir);
		F.FinishRebuild();
		int Frames = 0;
		double Worst = 0.0;
		do
		{
			const auto T0 = std::chrono::steady_clock::now();
			F.Follow(GGround, GUp);
			const double Ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - T0).count();
			Worst = std::max(Worst, Ms);
			++Frames;
		} while (F.PendingRebuild() > 0 && Frames < 1000);
		Check(F.PendingRebuild() == 0 && F.GetReanchorCount() == 3, "the rebuild finishes");
		Check(Frames >= 2, "a 21,500-stamp rebuild is spread over frames (" + std::to_string(Frames) + ")");
		std::printf("  21.5k stamps: rebuild over %d frames, worst frame %.2f ms\n", Frames, Worst);
		Check(F.Query(GGround + P0.AxisX * 30.0, C).SnowDepth > 0.1, "nearest stamps are back");
		// Same texels as an all-at-once rebuild.
		TR::Field G = MakeField(1024);
		for (const TR::Stamp& S : F.GetStamps()) { G.Add(S); }
		G.Follow(GGround, GUp);
		G.FinishRebuild();
		bool bSame = true;
		for (int K = 0; K < 3 && bSame; ++K)
		{
			const auto& A = F.GetCascade(K).Storage();
			const auto& B = G.GetCascade(K).Storage();
			bSame = A.size() == B.size() && std::memcmp(A.data(), B.data(), A.size() * sizeof(TR::Texel)) == 0;
		}
		Check(bSame, "amortised, nearest-first rebuild gives exactly the texels of a one-shot rebuild");
	}

	void TrailResetClearsOnlyOccupiedTiles()
	{
		TR::Field F = MakeField(1024);
		F.Follow(GGround, GUp);
		for (int K = 0; K < 3; ++K) { F.GetCascade(K).TakeDirty(); }
		const TR::Clocks C;
		F.Add(Foot(GGround, F.GetPlane().AxisX, true, C));
		for (int K = 0; K < 3; ++K) { F.GetCascade(K).TakeDirty(); }
		Check(F.GetCascade(0).OccupiedTiles() >= 1 && F.GetCascade(0).OccupiedTiles() <= 4, "one print occupies a tile or few");
		F.GetCascade(0).Reset(0, 0);
		std::vector<TR::Rect> D = F.GetCascade(0).TakeDirty();
		int Area = 0;
		for (const TR::Rect& R : D) { Area += R.Width() * R.Height(); }
		Check(Area > 0 && Area <= 4 * 32 * 32, "a reset uploads only the occupied tiles (" + std::to_string(Area) + " texels, not 1M)");
		Check(F.GetCascade(0).OccupiedTiles() == 0, "and frees them");
		bool bEmpty = true;
		for (const TR::Texel& T : F.GetCascade(0).Storage()) { bEmpty = bEmpty && T.A == 0.0f; }
		Check(bEmpty, "the cleared cascade is empty");
	}
	void TrailSandWallsSlump()
	{
		// Steepest slope between neighbouring texels of a boot print, and its deepest point.
		const auto Measure = [](uint8_t Material, double& OutSlope, double& OutDepth)
		{
			const TR::Clocks C;
			TR::Field F = MakeField(512);
			F.Follow(GGround, GUp);
			TR::ContactParams P;
			P.A = P.B = GGround;
			P.Forward = F.GetPlane().AxisX;
			TR::Stamp S;
			Check(TR::MakeStamp(P, TR::GroundResponse(Material, 0.0), C, S), "leaves a print");
			F.Add(S);
			const TR::Cascade& K = F.GetCascade(0);
			OutSlope = OutDepth = 0.0;
			for (int J = -16; J < 16; ++J)
			{
				for (int I = -16; I < 16; ++I)
				{
					const double D = TR::Decode(K.At(I, J), C, 0.0).SandDepth;
					const double Dx = TR::Decode(K.At(I + 1, J), C, 0.0).SandDepth - D, Dy = TR::Decode(K.At(I, J + 1), C, 0.0).SandDepth - D;
					OutSlope = std::max(OutSlope, std::sqrt(Dx * Dx + Dy * Dy) / K.GetTexel());
					OutDepth = std::max(OutDepth, D);
				}
			}
		};
		double Slope = 0.0, Depth = 0.0;
		Measure(AV::Mat::RedSand, Slope, Depth);
		Check(Slope < 1.25 * TR::ReposeSlope, "sand print walls lie near the angle of repose (slope " + std::to_string(Slope) + ")");
		Check(Depth > 0.02, "and the print is still cm deep (" + std::to_string(Depth) + ")");
		Measure(AV::Mat::Mud, Slope, Depth);
		Check(Slope > 1.2, "mud keeps a wall (slope " + std::to_string(Slope) + ")");
		Check(!TR::GroundResponse(AV::Mat::Snow, 0.0).bSlumps && !TR::GroundResponse(AV::Mat::Regolith, 0.0).bSlumps, "snow and regolith hold their shape");
	}
	void TrailRimsAroundPrints()
	{
		const TR::Clocks C;
		// Sand: a berm ~35 % of the print depth just outside the sole, nothing far away.
		TR::Field F = MakeField(512);
		F.Follow(GGround, GUp);
		const DVec3 X = F.GetPlane().AxisX;
		const TR::Stamp S = Foot(GGround, X, true, C, AV::Mat::Sand);
		F.Add(S);
		const TR::Cascade& K = F.GetCascade(0);
		double MaxDepth = 0.0, MaxRim = 0.0;
		int RimTexels = 0, Both = 0;
		for (int J = -24; J < 24; ++J)
		{
			for (int I = -24; I < 24; ++I)
			{
				const TR::Decoded D = TR::Decode(K.At(I, J), C, 0.0);
				MaxDepth = std::max(MaxDepth, D.SandDepth);
				MaxRim = std::max(MaxRim, D.SandRim);
				RimTexels += D.SandRim > 0.002 ? 1 : 0;
				Both += (D.SandRim > 0.0 && D.SandDepth > 0.0) ? 1 : 0;
			}
		}
		Check(MaxDepth > 0.03, "sand print is a few cm deep (" + std::to_string(MaxDepth) + ")");
		Check(MaxRim > 0.25 * TR::SandRimFraction * MaxDepth && MaxRim <= TR::SandRimFraction * S.SandDepth + 1e-6,
			"berm peaks near 35 % of the depth (" + std::to_string(MaxRim) + " m)");
		Check(RimTexels > 40, "berm rings the sole (" + std::to_string(RimTexels) + " texels)");
		Check(Both == 0, "a texel is print or berm, never both");
		// Directly beside the arch (along the plane Y axis) the ground is raised, further out it is flat.
		const double T = K.GetTexel();
		const int Out1 = static_cast<int>(std::floor((0.055 + 0.5 * S.RimWidth() * 0.4) / T));
		const int Far = static_cast<int>(std::floor((0.06 + S.RimWidth() + 0.05) / T));
		Check(TR::Decode(K.At(0, Out1), C, 0.0).SandRim > 0.0 || TR::Decode(K.At(0, -Out1), C, 0.0).SandRim > 0.0, "raised just beside the sole");
		Check(TR::Decode(K.At(0, Far), C, 0.0).SandRim == 0.0 && TR::Decode(K.At(0, -Far), C, 0.0).SandRim == 0.0, "flat beyond the berm");

		// Snow berms are lower (compaction): fraction 0.12.
		TR::Field Fs = MakeField(512);
		Fs.Follow(GGround, GUp);
		const TR::Stamp Ss = Foot(GGround, X, true, C);
		Fs.Add(Ss);
		double SnowRim = 0.0;
		for (int J = -24; J < 24; ++J) for (int I = -24; I < 24; ++I) SnowRim = std::max(SnowRim, TR::Decode(Fs.GetCascade(0).At(I, J), C, 0.0).SnowRim);
		Check(SnowRim > 0.005 && SnowRim <= TR::SnowRimFraction * Ss.SnowDepth + 1e-6, "snow berm ~12 % of the depth (" + std::to_string(SnowRim) + ")");

		// A second print on the first one's berm: the print wins, in either order (rebuild-safe).
		const DVec3 Y = F.GetPlane().AxisY;
		const TR::Stamp S2 = Foot(GGround + Y * 0.13, X, false, C, AV::Mat::Sand);
		TR::Field A = MakeField(512), B = MakeField(512);
		A.Follow(GGround, GUp);
		B.Follow(GGround, GUp);
		A.Add(S); A.Add(S2);
		B.Add(S2); B.Add(S);
		bool bSame = true;
		for (int J = -40; J < 40; ++J) for (int I = -40; I < 40; ++I) bSame = bSame && A.GetCascade(0).At(I, J) == B.GetCascade(0).At(I, J);
		Check(bSame, "overlapping prints and berms give the same texels in any order");

		// Berms fade as the clock buries them.
		TR::Clocks Later = C;
		Later.Sand = MaxRim * 0.5;
		double RimLater = 0.0;
		for (int J = -24; J < 24; ++J) for (int I = -24; I < 24; ++I) RimLater = std::max(RimLater, TR::Decode(K.At(I, J), Later, 0.0).SandRim);
		Check(RimLater < MaxRim * 0.6, "drifting sand levels the berm");

		// Scour dishes and coarse cascades get no berm.
		TR::Stamp Sc;
		TR::MakeScour(GGround, 4.0, 40.0, TR::GroundResponse(AV::Mat::Sand, 0.0), C, Sc);
		Check(Sc.RimWidth() >= 0.3, "scour leaves a broad deposit ring, not a narrow berm");
		double CoarseRim = 0.0;
		for (int J = -6; J < 6; ++J) for (int I = -6; I < 6; ++I) CoarseRim = std::max(CoarseRim, TR::Decode(F.GetCascade(1).At(I, J), C, 0.0).SandRim);
		Check(CoarseRim == 0.0, "a 12.5 cm cascade does not alias a 8 cm foot berm");
	}

	/** Falls stand off the rock, water only runs down and never backwards in time, mist follows the morning. */
	void FallingWater()
	{
		// A mountain stream with two cliffs of 30 m and 50 m, each over four metres of run, and pools below them.
		const DVec3 Up{0, 0, 1};
		std::vector<River::StreamPoint> In;
		double X = 0.0, Z = 100.0;
		for (int K = 0; K < 200; ++K)
		{
			const double Dz = (K >= 60 && K < 64) ? 7.5 : (K >= 120 && K < 124) ? 12.5 : 0.05;
			const bool bPool = (K >= 64 && K < 76) || (K >= 124 && K < 138);
			X += 1.0;
			Z -= bPool ? 0.0 : Dz;
			River::StreamPoint P;
			P.P = DVec3{X, 3.0 * std::sin(X * 0.05), Z};
			P.Across = DVec3{0, 1, 0};
			P.Left = P.Right = bPool ? 7.0 : 2.0;
			P.Depth = bPool ? 1.6 : 0.4;
			P.bFalling = Dz > 1.2;
			In.push_back(P);
		}
		River::Water W;
		River::BuildStream(In, Up, 2.0, 3, W);
		Check(W.Feet.size() == 2 && std::fabs(W.Feet[0].Drop - 30.0) < 0.2 && std::fabs(W.Feet[1].Drop - 50.0) < 0.2, "falls: both found with their height");
		for (const Falls::Foot& F : W.Feet)
		{
			const DVec3 Lands = F.Base + F.Forward * F.Reach[3];
			Check((Lands - F.P).Length() < 0.6 && F.Reach[0] > 0.2 && F.Reach[0] < F.Reach[1] && F.Reach[1] < F.Reach[2] && F.Reach[2] < F.Reach[3], "falls: the body of water starts under the lip and ends where the sheets do");
		}
		const Falls::Mesh& M = W.Falling;
		const size_t N = M.Positions.size();
		Check(N > 0 && M.Normals.size() == N && M.Across.size() == N && M.Time.size() == N && M.Fallen.size() == N && M.Drop.size() == N && M.Phase.size() == N && M.HalfWidth.size() == N, "falls: every vertex is complete");
		bool bIndex = true, bUnit = true, bTime = true, bClear = true, bWhole = true, bPhase = true;
		for (const int32_t I : M.Triangles) { bIndex = bIndex && I >= 0 && size_t(I) < N; }
		for (size_t V = 0; V < N; ++V)
		{
			bUnit = bUnit && std::fabs(M.Normals[V].Length() - 1.0) < 1.0e-6;
			// Half floats, which vertices are packed into, blur times far from 0.
			bTime = bTime && M.Time[V] >= 0.0f && M.Time[V] < 8.0f;
			bPhase = bPhase && M.Phase[V] == std::floor(M.Phase[V]) && M.Phase[V] < 1024.0f;
			for (const River::StreamPoint& P : In)
			{
				// Rock at the same height must lie behind the sheet.
				bClear = bClear && !(M.Fallen[V] >= 1.0f && P.bFalling && std::fabs(P.P.Z - M.Positions[V].Z) < 0.5 && P.P.X > M.Positions[V].X);
			}
		}
		for (size_t T = 0; T + 2 < M.Triangles.size(); T += 3)
		{
			const size_t A = size_t(M.Triangles[T]), B = size_t(M.Triangles[T + 1]);
			bWhole = bWhole && M.Phase[A] == M.Phase[B] && (M.Positions[A] - M.Positions[B]).Length() < 6.0;
		}
		Check(bIndex && bUnit, "falls: well indexed, unit normals");
		Check(bTime, "falls: time starts at 0 at each lip");
		Check(bPhase, "falls: a sheet's own number is whole and stays exact");
		Check(bClear, "falls: the sheets stand clear of the rock");
		Check(bWhole, "falls: no gaps, no triangle between two sheets");
		const River::Surface& F = W.Flat;
		bool bFlat = true, bIn = true, bBoil = false;
		for (size_t V = 0; V < F.Positions.size(); ++V)
		{
			bFlat = bFlat && F.Normals[V].Z > 0.9;
			bIn = bIn && F.Foam[V] >= 0.0f && F.Foam[V] <= 1.0f && F.Depth[V] >= 0.0f;
			bBoil = bBoil || F.Foam[V] > 0.95f;
		}
		Check(!F.Positions.empty() && bFlat && bIn, "stream: lies flat between the falls");
		Check(bBoil, "stream: the pools boil under the falls");
		// Row by row: where the speed jumps, the pattern it carries is drawn out into stripes (Kanpeki, 2026-12-29).
		bool bGentle = true, bHangs = true;
		constexpr size_t Across = 9; // seven columns and one that hangs into the ground on either side
		for (size_t V = 0; V + Across < F.Positions.size(); ++V)
		{
			const double Gap = (F.Positions[V] - F.Positions[V + Across]).Length();
			bGentle = bGentle && (Gap > 1.6 || V % Across != Across / 2 || std::fabs(F.Speed[V] - F.Speed[V + Across]) <= River::MostShear * Gap + 0.02);
			bHangs = bHangs && (V % Across != 0 || F.Positions[V].Z < F.Positions[V + 1].Z - 0.3);
		}
		Check(F.Positions.size() % Across == 0 && bGentle, "stream: its speed changes gently on the way");
		Check(bHangs, "stream: its edge hangs down into the ground");
		size_t Seen = 0;
		for (size_t T = 0; T + 2 < F.Triangles.size(); T += 3)
		{
			const DVec3 A = F.Positions[size_t(F.Triangles[T])], B = F.Positions[size_t(F.Triangles[T + 1])], C = F.Positions[size_t(F.Triangles[T + 2])];
			Seen += Dot(Cross(C - A, B - A), Up) >= 0.0;
		}
		Check(Seen * 3 == F.Triangles.size(), "stream: every triangle shows its front to the sky (clockwise, Unreal culls the rest)");
		River::Water One;
		River::BuildStream(In, Up, 2.0, 1, One);
		Check(One.Falling.Positions.size() < N, "falls: fewer layers, fewer vertices");

		// Close by: cards of torn water.
		for (const Falls::Foot& Fo : W.Feet)
		{
			const Falls::DropCards D = Falls::BuildDrops(Fo, DVec3{0, 0, 1});
			const size_t Dn = D.Positions.size();
			Check(D.Cards() > 500 && D.Cards() <= Falls::MostDrops, "drops: enough cards, not too many");
			Check(D.CornerX.size() == Dn && D.CornerY.size() == Dn && D.Phase.size() == Dn && D.Across.size() == Dn && D.Kind.size() == Dn && D.Seed.size() == Dn && D.Size.size() == Dn && D.Order.size() == Dn && D.Triangles.size() == Dn / 4 * 6, "drops: every corner is complete");
			bool bIndices = true, bRange = true, bCard = true;
			for (const int32_t I : D.Triangles) bIndices = bIndices && I >= 0 && static_cast<size_t>(I) < Dn;
			int Kinds[3] = {};
			for (size_t I = 8; I < Dn; ++I)
			{
				bRange = bRange && D.Phase[I] >= 0.0f && D.Phase[I] <= 1.0f && std::fabs(D.Across[I]) <= 1.06f && D.Size[I] > 0.2f && D.Size[I] <= 1.0f && D.Order[I] >= 0.0f && D.Order[I] <= 1.0f && D.Seed[I] < 2048.0f && D.Seed[I] == std::floor(D.Seed[I]);
				const size_t A = I / 4 * 4;
				bCard = bCard && D.Seed[I] == D.Seed[A] && D.Phase[I] == D.Phase[A] && D.Kind[I] == D.Kind[A] && D.Size[I] == D.Size[A] && D.Positions[I].Length() == 0.0;
				++Kinds[static_cast<int>(D.Kind[I])];
			}
			Check(bIndices && bRange, "drops: well indexed, all numbers in range");
			Check(bCard, "drops: the corners of a card move as one");
			Check(Kinds[0] > 0 && Kinds[1] > 0 && Kinds[2] > 0, "drops: falling, splashing and loose ones");
			Check(D.Size[0] == 0.0f && D.Size[4] == 0.0f && D.Positions[4].Z - D.Positions[0].Z > Fo.Drop && Dot(D.Positions[4] - D.Positions[0], Fo.Forward) > Fo.Reach[3], "drops: two cards that are never drawn span the fall");
		}
		{
			Falls::Foot Huge = W.Feet[1], Tiny = W.Feet[1];
			Huge.Drop = 300.0;
			Huge.HalfWidth = 40.0;
			Tiny.Drop = 0.3;
			Check(Falls::BuildDrops(Huge, DVec3{0, 0, 1}).Cards() <= Falls::MostDrops, "drops: a huge fall stays within the limit");
			Check(Falls::BuildDrops(Tiny, DVec3{0, 0, 1}).Cards() == 0, "drops: none for a step in the stream");
		}
		Check(Falls::ValleyMist(2.0, true, 0.8, 1.0) > 4.0 * Falls::ValleyMist(50.0, true, 0.8, 1.0), "mist: thick at dawn, thin at noon");
		Check(Falls::ValleyMist(40.0, true, 1.0, 0.0) == 0.0, "mist: gone by late morning, also in damp air");
		Check(std::fabs(Falls::FallTime(1.0) - 0.45) < 0.02 && std::fabs((100.0 - 80.0) / (Falls::FallTime(100.0) - Falls::FallTime(80.0)) - 22.0) < 0.6, "falls: free at first, 22 m/s in the end");
		Check(Falls::ValleyMist(2.0, true, 0.8, 12.0) < 0.01, "mist: wind clears it");
	}
}

namespace
{
	/** Mist and spray: shadow of the mountains, colour of the low sun, the noise's second channel, a box seen from inside. */
	void VapourLight()
	{
		namespace VP = AV::Render::Vapour;
		constexpr double R = 500000.0;
		const DVec3 At{0, 0, R + 100.0}, Way{1, 0, 0};
		const double Flat = VP::Horizon(At, Way, R, [](const DVec3&) { return 100.0; });
		const double Wall = VP::Horizon(At, Way, R, [](const DVec3& P) { return P.X > 900.0 ? 1100.0 : 100.0; });
		Check(Flat <= 0.0 && Flat > -0.03, "horizon: level ground does not rise");
		Check(Wall > 0.75 && Wall < 1.15, "horizon: a wall 1 km high and 1 km off stands at about 45 degrees");
		Check(VP::SunOver(0.3, Wall) == 0.0 && VP::SunOver(1.5, Wall) == 1.0, "horizon: the sun behind a wall gives no light, over it all of it");
		const DVec3 High = VP::SunThroughAir(1.0, 1.0), Low = VP::SunThroughAir(0.035, 1.0), Down = VP::SunThroughAir(-0.05, 1.0);
		Check(High.X > 0.9 && High.Z > 0.7, "sun: nearly white overhead");
		Check(Low.X < 0.6 && Low.X > 4.0 * Low.Z && Low.X > Low.Y && Low.Y > Low.Z, "sun: weak and red over the horizon");
		Check(Down.X == 0.0, "sun: none after sunset");
		const std::vector<uint8_t> N = VP::NoiseBytes();
		bool bMoved = N.size() == 256u * 256u * 2u;
		double Mean = 0.0;
		for (int Y = 0; Y < 256; ++Y)
		{
			for (int X = 0; X < 256; ++X)
			{
				bMoved = bMoved && N[size_t(Y * 256 + X) * 2 + 1] == N[size_t(((Y + 17) % 256) * 256 + (X + 37) % 256) * 2];
				Mean += N[size_t(Y * 256 + X) * 2] / 65536.0;
			}
		}
		Check(bMoved && std::fabs(Mean - 127.5) < 3.0, "noise: green is red moved by (37, 17), evenly spread");
		const VP::Box B = VP::InsideOf({-3, -2, -1}, {5, 4, 9});
		bool bInside = B.Triangles.size() == 36;
		double Area = 0.0;
		for (size_t T = 0; T < B.Triangles.size(); T += 3)
		{
			const DVec3 A = B.Corners[size_t(B.Triangles[T])], Front = Cross(B.Corners[size_t(B.Triangles[T + 2])] - A, B.Corners[size_t(B.Triangles[T + 1])] - A);
			bInside = bInside && Dot(Front, DVec3{1, 1, 4} - A) > 0.0;
			Area += 0.5 * Front.Length();
		}
		Check(bInside && std::fabs(Area - 2.0 * (8 * 6 + 8 * 10 + 6 * 10)) < 1.0e-6, "box: closed, its front faces inwards");
	}
}

int main()
{
	const std::pair<const char*, std::function<void()>> Tests[] = {
		{"OceanCoversHorizon", OceanCoversHorizon},
		{"LakeCap", LakeCap},
		{"SheetFacesOutward", SheetFacesOutward},
		{"DropTrianglesClipsOnlyFlaggedVertices", DropTrianglesClipsOnlyFlaggedVertices},
		{"PolarCentre", PolarCentre},
		{"AtlasMapping", AtlasMapping},
		{"WeatherDeterminismAndRange", WeatherDeterminismAndRange},
		{"WeatherIsContinuousInTime", WeatherIsContinuousInTime},
		{"WeatherWorldPersonality", WeatherWorldPersonality},
		{"WindBandsAndIntegrators", WindBandsAndIntegrators},
		{"WindProfileAloft", WindProfileAloft},
		{"WindGustsAndStorms", WindGustsAndStorms},
		{"ForceZone", ForceZone},
		{"GroundTextures", GroundTextures},
		{"GeneratedPlants", GeneratedPlants},
		{"AtlasFillSmoke", AtlasFillSmoke},
		{"PlantHeights", PlantHeights},
		{"TrunkRadius", TrunkRadius},
		{"LooseStones", LooseStones},
		{"GroundScan", GroundScan},
		{"RainShaftSearch", RainShaftSearch},
		{"FallingWater", FallingWater},
		{"VapourLight", VapourLight},
		{"HazardOverlay", HazardOverlay},
		{"PrecipitationStopsAboveTheClouds", PrecipitationStopsAboveTheClouds},
		{"TrailMaterialTable", TrailMaterialTable},
		{"TrailSinkFractions", TrailSinkFractions},
		{"VegetationRange", VegetationRange},
		{"LakeWaterLook", LakeWaterLook},
		{"InlandWaterMap", InlandWaterMap},
		{"UnderwaterDepthLook", UnderwaterDepthLook},
		{"TrailClocksAirlessNeverFill", TrailClocksAirlessNeverFill},
		{"TrailBlizzardFillsTracks", TrailBlizzardFillsTracks},
		{"TrailSaltationThreshold", TrailSaltationThreshold},
		{"TrailPackRoundTrip", TrailPackRoundTrip},
		{"TrailFootprintShape", TrailFootprintShape},
		{"TrailWheelTrack", TrailWheelTrack},
		{"TrailScrollEqualsRebuild", TrailScrollEqualsRebuild},
		{"TrailRefillAndPrune", TrailRefillAndPrune},
		{"SnowDrift", SnowDrift},
		{"SnowRingFollowsGround", SnowRingFollowsGround},
		{"SnowLegFurrow", SnowLegFurrow},
		{"SnowForcedWeather", SnowForcedWeather},
		{"TrailHeightTolerance", TrailHeightTolerance},
		{"TrailReanchorKeepsLog", TrailReanchorKeepsLog},
		{"TrailDirtyRects", TrailDirtyRects},
		{"TrailOutwash", TrailOutwash},
		{"TrailScour", TrailScour},
		{"TrailCoarseCascadeSkipsFeet", TrailCoarseCascadeSkipsFeet},
		{"TrailStampCap", TrailStampCap},
		{"TrailGrassFlatten", TrailGrassFlatten},
		{"TrailAmortisedRebuild", TrailAmortisedRebuild},
		{"TrailResetClearsOnlyOccupiedTiles", TrailResetClearsOnlyOccupiedTiles},
		{"TrailRimsAroundPrints", TrailRimsAroundPrints},
		{"TrailSandWallsSlump", TrailSandWallsSlump},
		{"TrailJumpIsAmortised", TrailJumpIsAmortised},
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
