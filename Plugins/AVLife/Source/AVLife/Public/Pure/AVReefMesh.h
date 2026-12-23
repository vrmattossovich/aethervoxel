// Copyright AetherVoxel. All rights reserved.
//
// AVReefMesh.h — corals, sponges, anemones, kelp and seagrass, grown procedurally.
//
// Real size in metres, standing on z = 0 with a little buried below it. Each Seed grows a different
// colony; Lod 0..2 keeps the silhouette with fewer sides and branches.

#pragma once

#include "Pure/AVSeaMesh.h"

namespace AV::Life
{
	/** A colony's living colours: the skin, and the growing tips (usually paler). */
	struct ReefColours
	{
		Vec3 Skin, Tip;
	};

	/** Staghorn thicket: branches fork and reach up, pale growing tips. About 1.1 m tall. */
	inline Mesh BuildStaghorn(uint64_t Seed, int32_t Lod, const ReefColours& C)
	{
		Mesh M;
		Rng R(Seed);
		const int32_t Trunks = Lod == 2 ? 11 : 15, MaxDepth = Lod == 0 ? 4 : (Lod == 1 ? 3 : 2);
		// A dead, encrusted base the thicket grows out of.
		AddEllipsoid(M, {0.0f, 0.0f, -0.07f}, {0.3f, 0.28f, 0.11f}, Lod == 0 ? 10 : 5, Lod == 0 ? 20 : 8, C.Skin * 0.45f, 0.0f);
		struct Branch { Vec3 P, D; float Rad, Len; int32_t Depth; };
		std::vector<Branch> Stack;
		for (int32_t I = 0; I < Trunks; ++I)
		{
			const float Th = 2.0f * PiF * (static_cast<float>(I) + 0.6f * R.Unit()) / static_cast<float>(Trunks);
			const float Out = std::sqrt(R.Range(0.02f, 1.0f));
			const Vec3 D = Vec3{std::cos(Th) * Out * 1.5f, std::sin(Th) * Out * 1.5f, 1.0f}.Normalized();
			Stack.push_back({{std::cos(Th) * 0.2f * Out, std::sin(Th) * 0.2f * Out, 0.0f}, D, R.Range(0.021f, 0.029f), R.Range(0.22f, 0.32f) * (Lod == 2 ? 1.7f : (Lod == 1 ? 1.25f : 1.0f)), 0});
		}
		while (!Stack.empty())
		{
			Branch B = Stack.back();
			Stack.pop_back();
			const int32_t Seg = Lod == 0 ? (B.Depth < 2 ? 4 : 2) : (Lod == 1 && B.Depth == 0 ? 3 : 2);
			const int32_t Sides = Lod == 0 ? (B.Depth < 2 ? 7 : 5) : (Lod == 1 ? 4 : 3);
			std::vector<TubePoint> P;
			Vec3 Pos = B.P, Dir = B.D;
			const bool bLast = B.Depth + 1 >= MaxDepth;
			const float R1 = B.Rad * (bLast ? 0.45f : 0.72f);
			for (int32_t I = 0; I <= Seg; ++I)
			{
				const float T = static_cast<float>(I) / static_cast<float>(Seg);
				const float Tip = bLast ? Smooth(0.45f, 1.0f, T) : 0.0f;
				P.push_back({Pos, Lerp(B.Rad, R1, T), Lerp(C.Skin * (0.75f + 0.25f * Saturate(Pos.Z * 2.0f)), C.Tip, Tip), 0.0f});
				// Branches curve up toward the light.
				Dir = (Dir + Vec3{R.Signed() * 0.16f, R.Signed() * 0.16f, 0.14f}).Normalized();
				Pos += Dir * (B.Len / static_cast<float>(Seg));
			}
			AddTube(M, P, Sides, 0.0f, bLast);
			if (!bLast)
			{
				const int32_t Kids = B.Depth == 0 ? 3 : (R.Unit() < 0.3f ? 3 : 2);
				const Vec3 End = P.back().P;
				const float Turn = R.Unit() * 2.0f * PiF;
				const Vec3 Sx = Cross(Dir, std::fabs(Dir.Z) < 0.9f ? Vec3{0.0f, 0.0f, 1.0f} : Vec3{1.0f, 0.0f, 0.0f}).Normalized(), Sy = Cross(Dir, Sx);
				for (int32_t K = 0; K < Kids; ++K)
				{
					const float A = Turn + 2.0f * PiF * static_cast<float>(K) / static_cast<float>(Kids);
					const Vec3 D = (Dir + (Sx * std::cos(A) + Sy * std::sin(A)) * R.Range(0.45f, 0.8f)).Normalized();
					Stack.push_back({End - D * (R1 * 0.4f), D, R1 * 0.95f, B.Len * R.Range(0.6f, 0.85f), B.Depth + 1});
				}
			}
		}
		M.Clean();
		return M;
	}

	/** Table Acropora: a stalk under a wide flat plate bristling with branchlets. About 2 m across. */
	inline Mesh BuildTable(uint64_t Seed, int32_t Lod, const ReefColours& C)
	{
		Mesh M;
		Rng R(Seed);
		const uint32_t Ns = static_cast<uint32_t>(Seed & 0xFFFF);
		const float Rad = R.Range(0.8f, 1.15f), H = R.Range(0.32f, 0.5f);
		const int32_t Rings = Lod == 0 ? 14 : (Lod == 1 ? 7 : 4), Sides = Lod == 0 ? 56 : (Lod == 1 ? 24 : 12);
		const Vec3 TiltDir{R.Signed() * 0.12f, R.Signed() * 0.12f, 1.0f};
		AddTube(M, {{{0.0f, 0.0f, -0.12f}, 0.17f, C.Skin * 0.5f, 0.0f}, {{0.02f, 0.0f, H * 0.35f}, 0.1f, C.Skin * 0.55f, 0.0f}, {{0.0f, 0.02f, H * 0.6f}, 0.14f, C.Skin * 0.6f, 0.0f}, {{0.0f, 0.0f, H - 0.09f}, 0.38f, C.Skin * 0.6f, 0.0f}},
			Lod == 0 ? 14 : 7, 0.0f, false);
		auto Edge = [&](float Th) { return Rad * (1.0f + 0.16f * ValueNoise({std::cos(Th) * 1.6f, std::sin(Th) * 1.6f, 0.0f}, Ns) + 0.06f * ValueNoise({std::cos(Th) * 7.0f, std::sin(Th) * 7.0f, 1.0f}, Ns)); };
		auto Top = [&](float X, float Y) { return H + 0.09f * (X * X + Y * Y) / (Rad * Rad) - (TiltDir.X * X + TiltDir.Y * Y) + 0.03f * ValueNoise({X * 3.0f, Y * 3.0f, 2.0f}, Ns); };
		const size_t FirstV = M.Vertices.size(), FirstI = M.Indices.size();
		for (const bool bTop : {true, false})
		{
			for (int32_t I = 0; I <= Rings; ++I)
			{
				const float T = static_cast<float>(I) / static_cast<float>(Rings);
				for (int32_t K = 0; K < Sides; ++K)
				{
					const float Th = 2.0f * PiF * static_cast<float>(K) / static_cast<float>(Sides);
					const float Rr = Edge(Th) * T;
					Vertex V;
					V.P = {Rr * std::cos(Th), Rr * std::sin(Th), 0.0f};
					V.P.Z = Top(V.P.X, V.P.Y) - (bTop ? 0.0f : 0.05f * (1.0f - T * T));
					V.Colour = bTop ? Lerp(C.Skin * 0.8f, C.Tip, Smooth(0.86f, 1.0f, T)) : C.Skin * 0.45f;
					V.U = V.P.X;
					V.V = V.P.Y;
					M.Add(V);
				}
			}
		}
		const uint32_t B0 = static_cast<uint32_t>(FirstV), N = static_cast<uint32_t>(Sides), B1 = B0 + static_cast<uint32_t>(Rings + 1) * N;
		for (uint32_t I = 0; I < static_cast<uint32_t>(Rings); ++I)
		{
			for (uint32_t K = 0; K < N; ++K)
			{
				const uint32_t K1 = (K + 1) % N;
				M.Quad(B0 + I * N + K, B0 + (I + 1) * N + K, B0 + (I + 1) * N + K1, B0 + I * N + K1);
				M.Quad(B1 + I * N + K, B1 + I * N + K1, B1 + (I + 1) * N + K1, B1 + (I + 1) * N + K);
			}
		}
		M.SmoothNormals(FirstV, FirstI);
		// Branchlets: short upright fingers over the plate, denser toward the rim.
		const int32_t Fingers = Lod == 0 ? 620 : (Lod == 1 ? 150 : 0);
		for (int32_t I = 0; I < Fingers; ++I)
		{
			const float Th = R.Unit() * 2.0f * PiF, T = std::sqrt(R.Range(0.02f, 0.97f));
			const float Rr = Edge(Th) * T, X = Rr * std::cos(Th), Y = Rr * std::sin(Th), Z = Top(X, Y);
			const float L = R.Range(0.035f, 0.075f) * (Lod == 1 ? 1.3f : 1.0f), W = R.Range(0.009f, 0.014f) * (Lod == 1 ? 1.7f : 1.0f);
			const Vec3 D = Vec3{std::cos(Th) * 0.5f * T + R.Signed() * 0.25f, std::sin(Th) * 0.5f * T + R.Signed() * 0.25f, 1.0f}.Normalized();
			AddTube(M, {{{X, Y, Z - 0.01f}, W, C.Skin * 0.9f, 0.0f}, {Vec3{X, Y, Z} + D * L, W * 0.7f, C.Tip, 0.0f}}, Lod == 0 ? 4 : 3);
		}
		M.Clean();
		return M;
	}

	/** Brain coral: a boulder dome; the material carves the meandering grooves (UV = unwrapped dome). */
	inline Mesh BuildBrain(uint64_t Seed, int32_t Lod, const ReefColours& C)
	{
		Mesh M;
		Rng R(Seed);
		const uint32_t Ns = static_cast<uint32_t>(Seed & 0xFFFF);
		const float Rad = R.Range(0.42f, 0.62f), Sq = R.Range(0.72f, 0.95f);
		const int32_t Rings = Lod == 0 ? 72 : (Lod == 1 ? 16 : 7), Sides = Lod == 0 ? 144 : (Lod == 1 ? 32 : 14);
		for (int32_t I = 0; I <= Rings; ++I)
		{
			const float Ph = 0.62f * PiF * static_cast<float>(I) / static_cast<float>(Rings);
			for (int32_t K = 0; K < Sides; ++K)
			{
				const float Th = 2.0f * PiF * static_cast<float>(K) / static_cast<float>(Sides);
				const Vec3 D{std::sin(Ph) * std::cos(Th), std::sin(Ph) * std::sin(Th), std::cos(Ph)};
				// Lumps, then the maze: stripes bent into a labyrinth by low-frequency noise.
				float Rr = Rad * (1.0f + 0.14f * ValueNoise(D * 1.7f, Ns) + 0.05f * ValueNoise(D * 4.2f, Ns + 1u));
				const float Warp = ValueNoise(D * 2.6f, Ns + 2u) * 1.5f + ValueNoise(D * 5.5f, Ns + 3u) * 0.55f;
				const float Maze = 0.5f + 0.5f * std::sin(26.0f * (0.35f * D.X + 0.25f * D.Y + 0.2f * D.Z + 0.34f * Warp));
				const float Groove = 1.0f - Smooth(0.12f, 0.5f, Maze);
				Rr -= (Lod == 0 ? 0.017f : 0.0f) * Groove;
				Vertex V;
				V.P = {D.X * Rr, D.Y * Rr, D.Z * Rr * Sq + 0.06f};
				V.Colour = Lerp(C.Tip, C.Skin * 0.55f, Groove) * (0.7f + 0.3f * Saturate(D.Z + 0.5f));
				V.U = V.P.X;
				V.V = V.P.Y;
				M.Add(V);
			}
		}
		const uint32_t N = static_cast<uint32_t>(Sides);
		for (uint32_t I = 0; I < static_cast<uint32_t>(Rings); ++I)
		{
			for (uint32_t K = 0; K < N; ++K)
			{
				const uint32_t K1 = (K + 1) % N;
				M.Quad(I * N + K, (I + 1) * N + K, (I + 1) * N + K1, I * N + K1);
			}
		}
		M.SmoothNormals(0, 0);
		M.Clean();
		return M;
	}

	/** Sea fan: one flat, finely forked net standing across the current. About 1.2 m tall; sways. */
	inline Mesh BuildFan(uint64_t Seed, int32_t Lod, const ReefColours& C)
	{
		Mesh M;
		Rng R(Seed);
		struct Twig { Vec3 P; float A, Rad, Len; int32_t Depth; };
		std::vector<Twig> Stack;
		const int32_t MaxDepth = Lod == 0 ? 7 : (Lod == 1 ? 5 : 4);
		const float Bend = R.Signed() * 0.18f;
		for (int32_t I = 0; I < 3; ++I)
		{
			Stack.push_back({{0.0f, 0.0f, 0.02f}, (static_cast<float>(I) - 1.0f) * 0.55f + R.Signed() * 0.12f, 0.02f, 0.3f, 1});
		}
		AddTube(M, {{{0.0f, 0.0f, -0.12f}, 0.05f, C.Skin * 0.5f, 0.0f}, {{0.0f, 0.0f, 0.05f}, 0.028f, C.Skin * 0.7f, 0.0f}}, Lod == 0 ? 8 : 4);
		while (!Stack.empty())
		{
			const Twig T = Stack.back();
			Stack.pop_back();
			const int32_t Seg = Lod == 0 && T.Depth < 6 ? 2 : 1;
			std::vector<TubePoint> P;
			Vec3 Pos = T.P;
			float A = T.A;
			const float R1 = T.Rad * 0.7f;
			for (int32_t I = 0; I <= Seg; ++I)
			{
				const float U = static_cast<float>(I) / static_cast<float>(Seg);
				// The whole net cups slightly out of its plane.
				const float X = Bend * (Pos.Y * Pos.Y + Pos.Z * Pos.Z * 0.4f);
				P.push_back({{X, Pos.Y, Pos.Z}, Lerp(T.Rad, R1, U), Lerp(C.Skin, C.Tip, Smooth(2.0f, 6.0f, static_cast<float>(T.Depth) + U)), Saturate(Pos.Z / 1.2f)});
				A += R.Signed() * 0.1f;
				Pos += Vec3{0.0f, std::sin(A), std::cos(A)} * (T.Len / static_cast<float>(Seg));
			}
			AddTube(M, P, Lod == 0 && T.Depth < 4 ? 5 : 3, 0.0f, T.Depth >= MaxDepth, {1.0f, 0.0f, 0.0f}, 0.75f);
			if (T.Depth < MaxDepth)
			{
				const Vec3 E{0.0f, P.back().P.Y, P.back().P.Z};
				const int32_t Kids = T.Depth < 3 ? 3 : 2 + (R.Unit() < 0.35f ? 1 : 0);
				for (int32_t K = 0; K < Kids; ++K)
				{
					const float Spread = (static_cast<float>(K) - 0.5f * static_cast<float>(Kids - 1)) * R.Range(0.38f, 0.55f);
					Stack.push_back({E, Clamp(A * 0.92f + Spread, -1.75f, 1.75f), R1, T.Len * R.Range(0.66f, 0.84f), T.Depth + 1});
				}
			}
		}
		M.Clean();
		return M;
	}

	/** Tube sponges: a cluster of open chimneys. */
	inline Mesh BuildSponge(uint64_t Seed, int32_t Lod, const ReefColours& C)
	{
		Mesh M;
		Rng R(Seed);
		const uint32_t Ns = static_cast<uint32_t>(Seed & 0xFFFF);
		const int32_t Tubes = R.Int(6, 9), Sides = Lod == 0 ? 18 : (Lod == 1 ? 9 : 5), Seg = Lod == 0 ? 12 : (Lod == 1 ? 5 : 2);
		for (int32_t I = 0; I < Tubes; ++I)
		{
			const float Th = 2.0f * PiF * (static_cast<float>(I) + 0.5f * R.Unit()) / static_cast<float>(Tubes);
			const float Out = I == 0 ? 0.0f : R.Range(0.08f, 0.2f), H = R.Range(0.35f, 0.95f) * (I == 0 ? 1.15f : 1.0f), Rad = R.Range(0.055f, 0.085f);
			const Vec3 Lean{std::cos(Th) * R.Range(0.05f, 0.35f), std::sin(Th) * R.Range(0.05f, 0.35f), 1.0f};
			std::vector<TubePoint> P;
			for (int32_t K = 0; K <= Seg; ++K)
			{
				const float T = static_cast<float>(K) / static_cast<float>(Seg);
				const float Lump = 1.0f + 0.16f * ValueNoise({static_cast<float>(I) * 3.1f, T * 5.0f, 0.5f}, Ns);
				P.push_back({Vec3{std::cos(Th) * Out, std::sin(Th) * Out, -0.06f} + Lean * (H * T), Rad * (0.6f + 0.5f * Smooth(0.0f, 0.4f, T)) * Lump, Lerp(C.Skin * 0.75f, C.Skin, T), 0.12f * T * T});
			}
			// Over the lip and down the inside, darkening.
			const TubePoint Lip = P.back();
			const Vec3 D = Lean.Normalized();
			P.push_back({Lip.P + D * 0.012f, Lip.R * 0.93f, C.Tip, Lip.Flex});
			P.push_back({Lip.P, Lip.R * 0.8f, C.Tip * 0.8f, Lip.Flex});
			P.push_back({Lip.P - D * (H * 0.18f), Lip.R * 0.68f, C.Skin * 0.25f, Lip.Flex});
			P.push_back({Lip.P - D * (H * 0.4f), 0.004f, C.Skin * 0.04f, Lip.Flex});
			// AddTube frames follow the path direction, which turns back at the lip: build it straight.
			const size_t FirstV = M.Vertices.size(), FirstI = M.Indices.size();
			const Vec3 A = Cross(D, {0.0f, 1.0f, 0.0f}).Normalized({1.0f, 0.0f, 0.0f}), B = Cross(D, A);
			for (const TubePoint& Q : P)
			{
				for (int32_t S = 0; S < Sides; ++S)
				{
					const float Ph = 2.0f * PiF * static_cast<float>(S) / static_cast<float>(Sides);
					Vertex V;
					V.P = Q.P + (A * std::cos(Ph) + B * std::sin(Ph)) * (Q.R * (1.0f + 0.05f * std::cos(Ph * 5.0f)));
					V.Colour = Q.Colour;
					V.Flex = Q.Flex;
					V.U = static_cast<float>(S) / static_cast<float>(Sides);
					V.V = Dot(Q.P, D);
					M.Add(V);
				}
			}
			const uint32_t Base = static_cast<uint32_t>(FirstV), N = static_cast<uint32_t>(Sides);
			for (uint32_t K = 0; K + 1 < static_cast<uint32_t>(P.size()); ++K)
			{
				for (uint32_t S = 0; S < N; ++S)
				{
					const uint32_t S1 = (S + 1) % N;
					M.Quad(Base + K * N + S, Base + K * N + S1, Base + (K + 1) * N + S1, Base + (K + 1) * N + S);
				}
			}
			M.SmoothNormals(FirstV, FirstI);
		}
		M.Clean();
		return M;
	}

	/** Plate coral: overlapping scalloped shelves climbing around a mound. About 1.3 m across. */
	inline Mesh BuildPlates(uint64_t Seed, int32_t Lod, const ReefColours& C)
	{
		Mesh M;
		Rng R(Seed);
		const uint32_t Ns = static_cast<uint32_t>(Seed & 0xFFFF);
		const int32_t Plates = Lod == 2 ? 10 : 17, Seg = Lod == 0 ? 26 : (Lod == 1 ? 12 : 6), Rings = Lod == 0 ? 8 : (Lod == 1 ? 4 : 2);
		for (int32_t I = 0; I < Plates; ++I)
		{
			const float T = static_cast<float>(I) / static_cast<float>(Plates - 1);
			const float Yaw = 2.4f * static_cast<float>(I) + R.Signed() * 0.3f, Z = Lerp(0.02f, 0.5f, T), Rad = Lerp(0.8f, 0.36f, std::sqrt(T)) * R.Range(0.85f, 1.15f), Arc = R.Range(1.9f, 2.7f);
			const size_t FirstV = M.Vertices.size(), FirstI = M.Indices.size();
			for (const bool bTop : {true, false})
			{
				for (int32_t K = 0; K <= Rings; ++K)
				{
					const float U = static_cast<float>(K) / static_cast<float>(Rings);
					for (int32_t S = 0; S <= Seg; ++S)
					{
						const float W = static_cast<float>(S) / static_cast<float>(Seg);
						const float Th = Yaw + (W - 0.5f) * Arc;
						const float Edge = Rad * std::pow(std::sin(PiF * Clamp(W, 0.02f, 0.98f)), 0.4f) * (1.0f + 0.1f * ValueNoise({Th * 4.0f, static_cast<float>(I), 0.0f}, Ns));
						const float Rr = Lerp(0.03f, Edge, U);
						Vertex V;
						V.P = {Rr * std::cos(Th), Rr * std::sin(Th), Z + 0.2f * U * U * Rad + 0.03f * U * std::sin(Th * 9.0f + static_cast<float>(I)) - (bTop ? 0.0f : 0.022f * (1.0f - 0.8f * U))};
						V.Colour = bTop ? Lerp(C.Skin, C.Tip, Smooth(0.82f, 1.0f, U)) : C.Skin * 0.45f;
						V.U = V.P.X;
						V.V = V.P.Y;
						M.Add(V);
					}
				}
			}
			const uint32_t W = static_cast<uint32_t>(Seg + 1), B0 = static_cast<uint32_t>(FirstV), B1 = B0 + static_cast<uint32_t>(Rings + 1) * W;
			for (uint32_t K = 0; K < static_cast<uint32_t>(Rings); ++K)
			{
				for (uint32_t S = 0; S < static_cast<uint32_t>(Seg); ++S)
				{
					M.Quad(B0 + K * W + S, B0 + (K + 1) * W + S, B0 + (K + 1) * W + S + 1, B0 + K * W + S + 1);
					M.Quad(B1 + K * W + S, B1 + K * W + S + 1, B1 + (K + 1) * W + S + 1, B1 + (K + 1) * W + S);
				}
			}
			M.SmoothNormals(FirstV, FirstI);
		}
		AddEllipsoid(M, {0.0f, 0.0f, 0.12f}, {0.24f, 0.24f, 0.36f}, Lod == 0 ? 10 : 5, Lod == 0 ? 18 : 8, C.Skin * 0.4f, 0.0f);
		M.Clean();
		return M;
	}

	/** Sea anemone: a short column crowned with waving tentacles. About 0.5 m across. */
	inline Mesh BuildAnemone(uint64_t Seed, int32_t Lod, const ReefColours& C)
	{
		Mesh M;
		Rng R(Seed);
		AddTube(M, {{{0.0f, 0.0f, -0.05f}, 0.12f, C.Skin * 0.5f, 0.0f}, {{0.0f, 0.0f, 0.06f}, 0.1f, C.Skin * 0.6f, 0.0f}, {{0.0f, 0.0f, 0.11f}, 0.15f, C.Skin * 0.7f, 0.0f}, {{0.0f, 0.0f, 0.13f}, 0.004f, C.Tip * 0.8f, 0.0f}}, Lod == 0 ? 16 : 7, 0.0f, false);
		const int32_t N = Lod == 0 ? 190 : (Lod == 1 ? 80 : 30), Seg = Lod == 0 ? 5 : 2;
		for (int32_t I = 0; I < N; ++I)
		{
			const float T = std::sqrt((static_cast<float>(I) + 0.5f) / static_cast<float>(N)), Th = 2.39996f * static_cast<float>(I);
			const Vec3 Out{std::cos(Th), std::sin(Th), 0.0f};
			Vec3 Pos = Out * (0.15f * T) + Vec3{0.0f, 0.0f, 0.12f};
			Vec3 Dir = (Out * (0.25f + 1.1f * T) + Vec3{R.Signed() * 0.3f, R.Signed() * 0.3f, 1.0f}).Normalized();
			const float L = R.Range(0.13f, 0.21f), W = (Lod == 2 ? 0.014f : 0.0085f);
			std::vector<TubePoint> P;
			for (int32_t K = 0; K <= Seg; ++K)
			{
				const float U = static_cast<float>(K) / static_cast<float>(Seg);
				P.push_back({Pos, W * (1.0f - 0.35f * U + 0.3f * Smooth(0.75f, 1.0f, U)), Lerp(C.Skin, C.Tip, Smooth(0.6f, 1.0f, U)), 0.2f + 0.8f * U});
				Dir = (Dir + Vec3{R.Signed() * 0.15f, R.Signed() * 0.15f, -0.08f}).Normalized();
				Pos += Dir * (L / static_cast<float>(Seg));
			}
			AddTube(M, P, Lod == 0 ? 6 : 3);
		}
		M.Clean();
		return M;
	}

	/** Height of the giant kelp mesh at scale 1, metres (scatter fits it to the water depth). */
	constexpr float KelpHeight = 10.0f;

	/** Giant kelp: a holdfast, several stipes and long ruffled blades on gas floats. */
	inline Mesh BuildKelp(uint64_t Seed, int32_t Lod, const ReefColours& C)
	{
		Mesh M;
		Rng R(Seed);
		const int32_t Stipes = Lod == 2 ? 4 : 6;
		const int32_t Seg = Lod == 0 ? 26 : (Lod == 1 ? 12 : 6);
		for (int32_t I = 0; I < 10 && Lod < 2; ++I) // holdfast roots
		{
			const float Th = R.Unit() * 2.0f * PiF, L = R.Range(0.18f, 0.35f);
			AddTube(M, {{{0.0f, 0.0f, 0.16f}, 0.03f, C.Skin * 0.45f, 0.0f}, {{std::cos(Th) * L * 0.6f, std::sin(Th) * L * 0.6f, 0.07f}, 0.022f, C.Skin * 0.4f, 0.0f}, {{std::cos(Th) * L, std::sin(Th) * L, -0.08f}, 0.012f, C.Skin * 0.35f, 0.0f}}, Lod == 0 ? 6 : 3);
		}
		for (int32_t I = 0; I < Stipes; ++I)
		{
			const float Th0 = 2.0f * PiF * (static_cast<float>(I) + R.Unit()) / static_cast<float>(Stipes);
			const float H = KelpHeight * (I == 0 ? 0.97f : R.Range(0.62f, 0.95f)), Spread = R.Range(0.25f, 0.7f), Twist = R.Range(0.4f, 1.1f);
			auto Path = [&](float T)
			{
				const float Th = Th0 + Twist * T * 2.0f;
				const float Rr = 0.05f + Spread * std::sqrt(T) + 0.08f * std::sin(T * 11.0f + Th0);
				return Vec3{Rr * std::cos(Th), Rr * std::sin(Th), (Lod == 2 ? -0.04f : 0.08f) + H * T};
			};
			std::vector<TubePoint> P;
			for (int32_t K = 0; K <= Seg; ++K)
			{
				const float T = static_cast<float>(K) / static_cast<float>(Seg);
				P.push_back({Path(T), Lerp(0.02f, 0.008f, T), C.Skin * 0.7f, Saturate(Path(T).Z / KelpHeight)});
			}
			AddTube(M, P, Lod == 0 ? 6 : 3);
			// Blades alternate up the stipe, each hanging from a float; closer together near the top.
			const int32_t Blades = Lod == 0 ? 34 : (Lod == 1 ? 24 : 14);
			for (int32_t B = 0; B < Blades; ++B)
			{
				const float T = 0.08f + 0.92f * std::pow((static_cast<float>(B) + 0.5f) / static_cast<float>(Blades), 0.8f);
				const Vec3 Root = Path(T);
				const float Az = 2.4f * static_cast<float>(B) + R.Signed() * 0.5f;
				const Vec3 Out{std::cos(Az), std::sin(Az), 0.0f};
				const float L = R.Range(0.7f, 1.25f) * (T > 0.95f ? 0.8f : 1.0f), W = R.Range(0.15f, 0.24f) * (Lod == 2 ? 1.6f : (Lod == 1 ? 1.25f : 1.0f));
				const float Flex = Root.Z / KelpHeight;
				if (Lod == 0)
				{
					AddEllipsoid(M, Root + Out * 0.045f + Vec3{0.0f, 0.0f, 0.015f}, {0.019f, 0.019f, 0.034f}, 5, 6, C.Tip, 0.5f, Flex);
				}
				const int32_t Bs = Lod == 0 ? 7 : (Lod == 1 ? 4 : 2);
				std::vector<TubePoint> Bl;
				Vec3 Pos = Root + Out * 0.05f + Vec3{0.0f, 0.0f, 0.03f};
				Vec3 Dir = (Out + Vec3{0.0f, 0.0f, R.Range(0.35f, 0.8f)}).Normalized();
				for (int32_t K = 0; K <= Bs; ++K)
				{
					const float U = static_cast<float>(K) / static_cast<float>(Bs);
					const float Shape = std::pow(std::sin(PiF * Clamp(0.06f + 0.92f * U, 0.0f, 1.0f)), 0.6f);
					// Extra flex along the blade lets it flutter on top of the whole plant's sway.
					Bl.push_back({Pos, W * Shape, Lerp(C.Skin, C.Tip, 0.35f + 0.65f * U), Flex + 0.12f * U});
					Dir = (Dir + Vec3{R.Signed() * 0.08f, R.Signed() * 0.08f, -0.16f}).Normalized();
					Pos += Dir * (L / static_cast<float>(Bs));
				}
				AddRibbon(M, Bl, Cross({0.0f, 0.0f, 1.0f}, Out), Lod == 0 ? 0.16f : 0.0f, static_cast<float>(B));
			}
		}
		M.Clean();
		return M;
	}

	/** Seagrass: a patch of strap leaves, 1.4 m across and up to 0.8 m tall. */
	inline Mesh BuildSeagrass(uint64_t Seed, int32_t Lod, const ReefColours& C)
	{
		Mesh M;
		Rng R(Seed);
		const int32_t N = Lod == 0 ? 170 : (Lod == 1 ? 80 : 34), Seg = Lod == 0 ? 5 : (Lod == 1 ? 3 : 1);
		for (int32_t I = 0; I < N; ++I)
		{
			const float Th = R.Unit() * 2.0f * PiF, Rr = 0.7f * std::sqrt(R.Unit());
			const float H = R.Range(0.35f, 0.8f) * (1.0f - 0.35f * Rr), W = R.Range(0.011f, 0.017f) * (Lod == 2 ? 3.0f : (Lod == 1 ? 1.7f : 1.0f));
			Vec3 Pos{Rr * std::cos(Th), Rr * std::sin(Th), -0.03f};
			Vec3 Dir = Vec3{R.Signed() * 0.25f, R.Signed() * 0.25f, 1.0f}.Normalized();
			const float Az = R.Unit() * 2.0f * PiF;
			const Vec3 Droop{std::cos(Az + 1.57f) * 0.12f, std::sin(Az + 1.57f) * 0.12f, -0.05f};
			std::vector<TubePoint> P;
			for (int32_t K = 0; K <= Seg; ++K)
			{
				const float U = static_cast<float>(K) / static_cast<float>(Seg);
				P.push_back({Pos, W * (1.0f - 0.6f * U * U), Lerp(C.Skin * 0.6f, C.Tip, U), U * H / 0.8f});
				Dir = (Dir + Droop * (5.0f / static_cast<float>(Seg))).Normalized();
				Pos += Dir * (H / static_cast<float>(Seg));
			}
			AddRibbon(M, P, {std::cos(Az), std::sin(Az), 0.0f});
		}
		M.Clean();
		return M;
	}

	/** Copy Part into M: scaled, turned about its own up axis, stood on At along Up. Flex goes with it. */
	inline void Append(Mesh& M, const Mesh& Part, const Vec3& At, const Vec3& Up, float Yaw, float Scale, float Tone = 1.0f)
	{
		const Vec3 Z = Up.Normalized();
		const Vec3 X0 = Cross(std::fabs(Z.Y) < 0.9f ? Vec3{0.0f, 1.0f, 0.0f} : Vec3{1.0f, 0.0f, 0.0f}, Z).Normalized(), Y0 = Cross(Z, X0);
		const Vec3 X = X0 * std::cos(Yaw) + Y0 * std::sin(Yaw), Y = Cross(Z, X);
		const uint32_t Base = static_cast<uint32_t>(M.Vertices.size());
		for (Vertex V : Part.Vertices)
		{
			V.P = At + (X * V.P.X + Y * V.P.Y + Z * V.P.Z) * Scale;
			V.N = X * V.N.X + Y * V.N.Y + Z * V.N.Z;
			V.Colour = V.Colour * Tone;
			M.Vertices.push_back(V);
		}
		for (const uint32_t I : Part.Indices)
		{
			M.Indices.push_back(Base + I);
		}
	}

	/** Shape of a mixed colony: a mound of old reef rock and how much grows on it. */
	struct ReefPile
	{
		float Radius = 1.8f, Height = 1.3f; // m
		int32_t Colonies = 20;
		float MinScale = 0.55f, MaxScale = 1.0f;
		float Steep = 1.0f; // 1 a pillar with sheer flanks, 0 a gentle swelling of the bed
	};

	/**
	 * A piece of real reef: limestone built by dead coral, crusted with algae, and living colonies of
	 * every kind crowded over it. One instance carries a whole community, so a dense reef needs few
	 * of them. Colonies use the next coarser level of their own models;
	 * the far level turns them into tufts of colour.
	 */
	inline Mesh BuildPile(uint64_t Seed, int32_t Lod, const ReefColours& C, const ReefPile& Pile)
	{
		// Skin and tip of the other colonies; C colours the staghorn, which dominates.
		static const ReefColours Palette[] = {
			{{0.36f, 0.25f, 0.13f}, {0.74f, 0.66f, 0.46f}}, {{0.55f, 0.24f, 0.07f}, {0.88f, 0.62f, 0.32f}}, {{0.30f, 0.13f, 0.36f}, {0.70f, 0.50f, 0.80f}},
			{{0.16f, 0.34f, 0.16f}, {0.52f, 0.74f, 0.44f}}, {{0.58f, 0.14f, 0.20f}, {0.88f, 0.46f, 0.50f}}, {{0.34f, 0.28f, 0.08f}, {0.66f, 0.58f, 0.24f}},
			{{0.70f, 0.48f, 0.05f}, {0.90f, 0.74f, 0.22f}}, {{0.08f, 0.28f, 0.44f}, {0.30f, 0.58f, 0.72f}}};
		constexpr int32_t NumPalette = 8;
		Mesh M;
		Rng R(Seed * 977 + 13);
		const uint32_t Ns = static_cast<uint32_t>(Seed & 0xFFFF) + 71u;
		const float Stretch = R.Range(0.72f, 1.0f);
		// Distance from the axis and height of the mound in direction Th at T (0 top .. 1 foot).
		auto Rock = [&](float Th, float T)
		{
			const float Ph = 0.5f * PiF * T;
			const Vec3 D{std::sin(Ph) * std::cos(Th), std::sin(Ph) * std::sin(Th), std::cos(Ph)};
			const float Lump = 1.0f + 0.30f * ValueNoise(D * 2.1f, Ns) + 0.13f * ValueNoise(D * 5.3f, Ns + 1u) + (Lod < 2 ? 0.05f * ValueNoise(D * 12.0f, Ns + 2u) : 0.0f);
			// Steep, slightly undercut flanks: reef heads are pillars more than domes.
			const float Rr = Pile.Radius * std::pow(std::sin(Ph), Lerp(1.0f, 0.75f, Pile.Steep)) * Lump * (1.0f - 0.10f * Smooth(0.75f, 1.0f, T));
			const float Z = Pile.Height * std::pow(std::fmax(std::cos(Ph), 0.0f), Lerp(1.3f, 0.7f, Pile.Steep)) * (0.75f + 0.25f * Lump) - Lerp(0.1f, 0.22f, Pile.Steep) * Smooth(0.85f, 1.0f, T);
			return Vec3{Rr * std::cos(Th), Rr * std::sin(Th) * Stretch, Z};
		};
		const int32_t Rings = Lod == 0 ? 34 : (Lod == 1 ? 15 : 7), Sides = Lod == 0 ? 72 : (Lod == 1 ? 32 : 14);
		for (int32_t I = 0; I <= Rings; ++I)
		{
			for (int32_t K = 0; K < Sides; ++K)
			{
				Vertex V;
				V.P = Rock(2.0f * PiF * static_cast<float>(K) / static_cast<float>(Sides), static_cast<float>(I) / static_cast<float>(Rings));
				// Coralline pink, turf olive and bare grey in patches.
				const float A = Smooth(-0.15f, 0.3f, ValueNoise(V.P * 2.6f, Ns + 3u)), B = Smooth(0.0f, 0.4f, ValueNoise(V.P * 4.1f, Ns + 4u));
				V.Colour = Lerp(Lerp({0.23f, 0.21f, 0.17f}, {0.40f, 0.19f, 0.24f}, A), {0.17f, 0.19f, 0.07f}, 0.7f * B);
				V.U = V.P.X;
				V.V = V.P.Y;
				M.Add(V);
			}
		}
		const uint32_t N = static_cast<uint32_t>(Sides);
		for (uint32_t I = 0; I < static_cast<uint32_t>(Rings); ++I)
		{
			for (uint32_t K = 0; K < N; ++K)
			{
				const uint32_t K1 = (K + 1) % N;
				M.Quad(I * N + K, (I + 1) * N + K, (I + 1) * N + K1, I * N + K1);
			}
		}
		M.SmoothNormals(0, 0);
		const int32_t Sub = Lod == 0 ? 1 : 2;
		for (int32_t I = 0; I < Pile.Colonies; ++I)
		{
			// Every random number is drawn at every level, so the colonies stay put as detail changes.
			const float U = (static_cast<float>(I) + 0.5f) / static_cast<float>(Pile.Colonies);
			const float T = 0.06f + 0.88f * std::pow(U, Lerp(0.5f, 0.62f, Pile.Steep)), Th = 2.39996f * static_cast<float>(I) + 0.35f * R.Signed();
			const float Pick = R.Unit(), Yaw = R.Unit() * 2.0f * PiF, Size = R.Range(Pile.MinScale, Pile.MaxScale), Tone = R.Range(0.85f, 1.12f);
			const ReefColours& Tint = Palette[R.Int(0, NumPalette - 1)];
			const uint64_t Shape = R.Next() % 1000;
			const Vec3 P = Rock(Th, T), Pu = Rock(Th, std::fmax(T - 0.06f, 0.0f)), Pd = Rock(Th, std::fmin(T + 0.06f, 1.0f)), Ps = Rock(Th + 0.08f, T), Pt = Rock(Th - 0.08f, T);
			Vec3 Nr = Cross(Pd - Pu, Ps - Pt).Normalized();
			Nr = Nr.Z < 0.0f ? -Nr : Nr;
			// Colonies grow from the rock toward the light.
			const Vec3 Up = (Nr * 0.7f + Vec3{0.0f, 0.0f, 0.8f}).Normalized();
			const Vec3 At = P - Up * (0.11f * Size);
			const bool bTop = T < 0.55f;
			if (Lod == 2)
			{
				// Past some 20 m of water a colony is a tuft of colour: a few triangles each.
				const bool bStag = Pick < (bTop ? 0.36f : 0.16f);
				const ReefColours& Far = bStag ? C : Tint;
				const float H = bStag ? 0.42f : 0.24f;
				AddEllipsoid(M, At + Up * (H * Size), {0.46f * Size, 0.46f * Size, (H + 0.06f) * Size}, 5, 7, Lerp(Far.Skin, Far.Tip, 0.35f) * (0.8f * Tone), 0.0f);
				continue;
			}
			if (Pick < (bTop ? 0.36f : 0.16f))
			{
				Append(M, BuildStaghorn(Shape, Sub, C), At, Up, Yaw, Size, Tone);
			}
			else if (Pick < (bTop ? 0.54f : 0.22f))
			{
				Append(M, BuildTable(Shape, Sub, Tint), At, {0.12f * Nr.X, 0.12f * Nr.Y, 1.0f}, Yaw, Size * 0.62f, Tone);
			}
			else if (Pick < (bTop ? 0.68f : 0.50f))
			{
				Append(M, BuildPlates(Shape, Sub, Tint), At, Up, Yaw, Size * 0.7f, Tone);
			}
			else if (Pick < (bTop ? 0.84f : 0.68f))
			{
				Append(M, BuildBrain(Shape, Sub, Tint), At - Up * 0.08f, Up, Yaw, Size * 0.72f, Tone);
			}
			else if (Pick < (bTop ? 0.90f : 0.80f))
			{
				Append(M, BuildFan(Shape, Sub, Tint), At, Up, Yaw, Size * 0.75f, Tone);
			}
			else if (Pick < 0.92f)
			{
				Append(M, BuildSponge(Shape, Sub, Tint), At, Up, Yaw, Size * 0.6f, Tone);
			}
			else
			{
				Append(M, BuildAnemone(Shape, Sub, Tint), At, Up, Yaw, Size, Tone);
			}
		}
		M.Clean();
		return M;
	}

	/** Reef head: a pillar of reef about 3.5 m across and 2 m tall, overgrown on all sides. */
	inline Mesh BuildHead(uint64_t Seed, int32_t Lod, const ReefColours& C) { return BuildPile(Seed, Lod, C, {1.45f, 1.3f, 30, 0.5f, 0.95f, 1.0f}); }

	/** Coral garden: a low crowded carpet of young colonies, about 2.5 m across and knee high. */
	inline Mesh BuildGarden(uint64_t Seed, int32_t Lod, const ReefColours& C) { return BuildPile(Seed, Lod, C, {1.15f, 0.22f, 28, 0.32f, 0.66f, 0.0f}); }
} // namespace AV::Life
