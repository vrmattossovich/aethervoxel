// Copyright AetherVoxel. All rights reserved.
//
// AVPlantMesh.h — generated trees, shrubs, grasses, flowers, fungi, cacti, boulders and crystals.
//
// Plain C++17, no Unreal types. The editor bakes every species into Nanite meshes
// (UAVPlantBaker); Plugins/AVRender/Tests checks them and renders previews. A scanned or bought
// asset bound in a vegetation library always wins; these replace the cones and spheres that stood in
// for species without one. Leaves are real geometry: Nanite has no use for alpha cards.
//
// Conventions: metres, +Z up, the ground at Z = 0, sizes real at scale 1. Triangles wind
// counter-clockwise seen from outside. Two parts per mesh: Solid (bark, stone: drawn with the baked
// surface Surface, wrapped by UV or projected) and Leaf (two-sided, light shines through).
// Everything depends only on (species, variant).

#pragma once

#include "Pure/AVGroundTextures.h"

#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

namespace AV::Render::Plants
{
	using Ground::Lerp;
	using Ground::Pi;
	using Ground::Random;
	using Ground::Rgb;
	using Ground::Saturate;
	using Ground::Srgb;

	struct Vec
	{
		float X = 0, Y = 0, Z = 0;
		Vec operator+(const Vec& O) const { return {X + O.X, Y + O.Y, Z + O.Z}; }
		Vec operator-(const Vec& O) const { return {X - O.X, Y - O.Y, Z - O.Z}; }
		Vec operator*(float S) const { return {X * S, Y * S, Z * S}; }
	};
	inline float Dot(const Vec& A, const Vec& B) { return A.X * B.X + A.Y * B.Y + A.Z * B.Z; }
	inline Vec Cross(const Vec& A, const Vec& B) { return {A.Y * B.Z - A.Z * B.Y, A.Z * B.X - A.X * B.Z, A.X * B.Y - A.Y * B.X}; }
	inline float Length(const Vec& A) { return std::sqrt(Dot(A, A)); }
	inline Vec Unit(const Vec& A, const Vec& Fallback = {0, 0, 1})
	{
		const float L = Length(A);
		return L > 1e-9f ? A * (1.0f / L) : Fallback;
	}
	/** Any unit vector across A. */
	inline Vec Across(const Vec& A) { return Unit(Cross(A, std::fabs(A.Z) < 0.9f ? Vec{0, 0, 1} : Vec{1, 0, 0}), {1, 0, 0}); }
	/** V turned about unit axis K. */
	inline Vec Turn(const Vec& V, const Vec& K, float A)
	{
		return V * std::cos(A) + Cross(K, V) * std::sin(A) + K * (Dot(K, V) * (1.0f - std::cos(A)));
	}

	struct Vertex
	{
		Vec P, N;
		Rgb C{1, 1, 1};     // leaves: albedo; solids: tint over the surface (1 = as baked)
		float Ao = 1.0f;    // light lost inside a crown
		float U = 0, V = 0; // solids: metres round and along; leaves: across (0..1) and along (0..1)
		float Flex = 0.0f;  // 0 rigid .. 1 flutters
		float Surface = 0;  // solids: material id of the baked surface; leaves: glow
		float Wrap = 0;     // solids: 1 = use UV (bark), 0 = project in object space (stone), 2 = clear crystal (C is the colour);
	                    // leaves: 1 = skin (cap, bladder, cactus) rather than a leaf blade
	};

	/**
	 * Flex and the plant's height in one number, for the wind shader. Nanite keeps four UV sets: with the
	 * height in a fifth, the shader read the vertex's own height there and every part of a stalk swayed to
	 * its own beat, which crumpled seed heads. Height in steps of an eighth of an octave from 4 cm.
	 */
	inline float PackSway(float Flex, float HeightM)
	{
		const float Step = std::floor(8.0f * std::log2(std::max(HeightM, 0.04f) / 0.04f) + 0.5f);
		return 2.0f * Step + 0.5f + Saturate(Flex);
	}
	inline float SwayHeight(float Packed) { return 0.04f * std::exp2(std::floor(Packed * 0.5f) / 8.0f); }
	inline float SwayFlex(float Packed) { return Saturate(Packed - 2.0f * std::floor(Packed * 0.5f) - 0.5f); }

	struct Part
	{
		std::vector<Vertex> V;
		std::vector<uint32_t> I;
		uint32_t Add(const Vertex& X)
		{
			V.push_back(X);
			return uint32_t(V.size() - 1);
		}
		void Tri(uint32_t A, uint32_t B, uint32_t C) { I.insert(I.end(), {A, B, C}); }
		void Quad(uint32_t A, uint32_t B, uint32_t C, uint32_t D)
		{
			Tri(A, B, C);
			Tri(A, C, D);
		}
		void Smooth(size_t FirstV, size_t FirstI)
		{
			for (size_t K = FirstV; K < V.size(); ++K) { V[K].N = {}; }
			for (size_t K = FirstI; K + 2 < I.size(); K += 3)
			{
				const Vec N = Cross(V[I[K + 1]].P - V[I[K]].P, V[I[K + 2]].P - V[I[K]].P);
				for (size_t J = 0; J < 3; ++J) { V[I[K + J]].N = V[I[K + J]].N + N; }
			}
			for (size_t K = FirstV; K < V.size(); ++K) { V[K].N = Unit(V[K].N); }
		}
		/** Give every triangle from First on its own corners and a flat normal (crystal faces). */
		void Facet(size_t FirstI)
		{
			for (size_t K = FirstI; K + 2 < I.size(); K += 3)
			{
				const Vec N = Unit(Cross(V[I[K + 1]].P - V[I[K]].P, V[I[K + 2]].P - V[I[K]].P));
				for (size_t J = 0; J < 3; ++J)
				{
					Vertex X = V[I[K + J]];
					X.N = N;
					I[K + J] = Add(X);
				}
			}
		}
		/** Drops triangles without area and vertices nothing uses. */
		void Clean()
		{
			std::vector<uint32_t> Kept, Map(V.size(), 0xffffffffu);
			std::vector<Vertex> Used;
			for (size_t K = 0; K + 2 < I.size(); K += 3)
			{
				const Vec N = Cross(V[I[K + 1]].P - V[I[K]].P, V[I[K + 2]].P - V[I[K]].P);
				if (Dot(N, N) < 1e-20f) { continue; }
				for (size_t J = 0; J < 3; ++J)
				{
					uint32_t& M = Map[I[K + J]];
					if (M == 0xffffffffu)
					{
						M = uint32_t(Used.size());
						Used.push_back(V[I[K + J]]);
					}
					Kept.push_back(M);
				}
			}
			I.swap(Kept);
			V.swap(Used);
		}
	};

	/** A cross-section on a limb's centre line. */
	struct Ring
	{
		Vec P;
		float R = 0;
		float Flex = 0;
	};

	struct Mesh
	{
		Part Solid, Leaf;
		std::vector<Ring> Trunk; // centre line of the main stem, about a metre apart: collision
		size_t Triangles() const { return (Solid.I.size() + Leaf.I.size()) / 3; }
	};

	// Surfaces baked after the terrain's own (Pure/AVGroundTextures.h).
	constexpr float BarkRidged = float(Ground::BarkRidged), BarkSmooth = float(Ground::BarkSmooth), BarkPlates = float(Ground::BarkPlates), BarkBirch = float(Ground::BarkBirch);

	// ------------------------------------------------------------------------------------------
	// Building blocks
	// ------------------------------------------------------------------------------------------

	/** Round limb along a path. Lobes swells the first rings into root flare. */
	inline void Limb(Part& M, const std::vector<Ring>& Path, int Sides, float Surface, const Rgb& Tint, float Ao = 1.0f, float Flare = 0.0f, float FlarePhase = 0.0f)
	{
		if (Path.size() < 2) { return; }
		const size_t FV = M.V.size(), FI = M.I.size();
		Vec T = Unit(Path[1].P - Path[0].P);
		Vec A = Across(T);
		float Along = 0.0f;
		// Whole turns of the 1 m bark tile, so there is no seam.
		const float Turns = std::max(1.0f, std::floor(2.0f * Pi * Path[0].R + 0.5f));
		for (size_t K = 0; K < Path.size(); ++K)
		{
			const Vec D = Unit((K + 1 < Path.size() ? Path[K + 1].P : Path[K].P) - (K > 0 ? Path[K - 1].P : Path[K].P), T);
			T = D;
			A = Unit(A - T * Dot(A, T), Across(T));
			const Vec B = Cross(T, A);
			Along += K > 0 ? Length(Path[K].P - Path[K - 1].P) : 0.0f;
			for (int S = 0; S <= Sides; ++S)
			{
				const float Th = 2.0f * Pi * float(S % Sides) / float(Sides);
				const float Swell = 1.0f + Flare * std::exp(-Along / (2.2f * Path[0].R)) * (0.7f + 0.6f * std::sin(5.0f * Th + FlarePhase));
				const Vec N = A * std::cos(Th) + B * std::sin(Th);
				Vertex X;
				X.P = Path[K].P + N * (Path[K].R * Swell);
				X.N = N;
				X.C = Tint;
				X.Ao = Ao;
				X.U = Turns * float(S) / float(Sides);
				X.V = Along;
				X.Flex = Path[K].Flex;
				X.Surface = Surface;
				X.Wrap = 1.0f;
				M.Add(X);
			}
		}
		const uint32_t O = uint32_t(FV), W = uint32_t(Sides + 1);
		for (uint32_t K = 0; K + 1 < uint32_t(Path.size()); ++K)
		{
			for (uint32_t S = 0; S < uint32_t(Sides); ++S) { M.Quad(O + K * W + S, O + K * W + S + 1, O + (K + 1) * W + S + 1, O + (K + 1) * W + S); }
		}
		if (Flare > 0.0f) { M.Smooth(FV, FI); }
	}

	/** One leaf: two halves folded along the midrib, curling down toward the tip. Broad ones (seen close by) get a rounded outline. */
	inline void Leaf(Part& M, const Vec& P, const Vec& Dir, const Vec& Normal, float Len, float Wide, const Rgb& C, float Ao, const Vec& Out, float Flex = 1.0f, float Curl = 0.25f, bool bRound = false)
	{
		const Vec T = Unit(Dir), S = Unit(Cross(Normal, T), Across(T)), N = Cross(T, S);
		const Vec Shade = Unit(N * 0.65f + Out * 0.55f, N);
		const auto Put = [&](float Q, float W, float Z)
		{
			Vertex X;
			X.P = P + T * (Len * Q) + S * (Wide * 0.5f * W) + N * (Z * Len);
			X.N = Unit(Shade + S * (W * 0.35f) + T * (Q * 0.15f), N);
			X.C = C;
			X.Ao = Ao;
			X.U = 0.5f + 0.5f * W;
			X.V = Q;
			X.Flex = Flex;
			return M.Add(X);
		};
		if (bRound)
		{
			const uint32_t Root = Put(0.0f, 0.0f, 0.0f), Rib = Put(0.5f, 0.0f, -0.12f * Curl), End = Put(1.0f, 0.0f, -Curl);
			for (int J = 0; J < 2; ++J)
			{
				const float W = J == 0 ? 1.0f : -1.0f;
				const uint32_t E0 = Put(0.16f, 0.62f * W, 0.03f), E1 = Put(0.44f, W, 0.05f - 0.10f * Curl), E2 = Put(0.76f, 0.62f * W, 0.02f - 0.45f * Curl);
				const uint32_t Edge[5] = {Root, E0, E1, E2, End};
				for (int K = 0; K < 4; ++K)
				{
					if (J == 0) { M.Tri(Edge[K], Edge[K + 1], Rib); }
					else { M.Tri(Edge[K + 1], Edge[K], Rib); }
				}
			}
			return;
		}
		const uint32_t A = Put(0.0f, 0.0f, 0.0f), L = Put(0.42f, -1.0f, 0.06f), R = Put(0.42f, 1.0f, 0.06f), Mid = Put(0.5f, 0.0f, -0.05f * Curl), Tip = Put(1.0f, 0.0f, -Curl);
		M.Tri(A, R, Mid);
		M.Tri(R, Tip, Mid);
		M.Tri(A, Mid, L);
		M.Tri(Mid, Tip, L);
	}

	/**
	 * Leaf of a crown, one of tens of thousands: the same outline from half the triangles. Broad: a six-sided
	 * outline. Narrow: two halves folded along the midrib. A forest of finer leaves fills Nanite's streaming
	 * pool, and then everything near the camera is drawn from its coarsest clusters.
	 */
	inline void CrownLeaf(Part& M, const Vec& P, const Vec& Dir, const Vec& Normal, float Len, float Wide, const Rgb& C, float Ao, const Vec& Out, bool bRound)
	{
		const Vec T = Unit(Dir), S = Unit(Cross(Normal, T), Across(T)), N = Cross(T, S);
		const Vec Shade = Unit(N * 0.65f + Out * 0.55f, N);
		const auto Put = [&](float Q, float W, float Z)
		{
			Vertex X;
			X.P = P + T * (Len * Q) + S * (Wide * 0.5f * W) + N * (Z * Len);
			X.N = Unit(Shade + S * (W * 0.35f) + T * (Q * 0.15f), N);
			X.C = C;
			X.Ao = Ao;
			X.U = 0.5f + 0.5f * W;
			X.V = Q;
			X.Flex = 1.0f;
			return M.Add(X);
		};
		const uint32_t Root = Put(0.0f, 0.0f, 0.0f), Tip = Put(1.0f, 0.0f, -0.22f);
		if (bRound)
		{
			const uint32_t R0 = Put(0.3f, 0.95f, 0.04f), R1 = Put(0.7f, 0.74f, -0.05f), L0 = Put(0.3f, -0.95f, 0.04f), L1 = Put(0.7f, -0.74f, -0.05f);
			M.Tri(Root, R0, L0);
			M.Quad(R0, R1, L1, L0);
			M.Tri(R1, Tip, L1);
			return;
		}
		const uint32_t R = Put(0.45f, 1.0f, 0.03f), L = Put(0.45f, -1.0f, 0.03f);
		M.Tri(Root, R, Tip);
		M.Tri(Root, Tip, L);
	}

	/** Curved blade: grass, palm leaflets, reeds. Path points carry the half width in R. */
	inline void Blade(Part& M, const std::vector<Ring>& Path, const Vec& Side, const Rgb& Root, const Rgb& Tip, float AoRoot, float Fold = 0.25f)
	{
		const uint32_t O = uint32_t(M.V.size());
		const size_t Num = Path.size();
		for (size_t K = 0; K < Num; ++K)
		{
			const Vec T = Unit((K + 1 < Num ? Path[K + 1].P : Path[K].P) - (K > 0 ? Path[K - 1].P : Path[K].P));
			const Vec S = Unit(Side - T * Dot(Side, T), Across(T)), N = Cross(S, T);
			const float Q = float(K) / float(Num - 1);
			for (int W = -1; W <= 1; ++W)
			{
				Vertex X;
				X.P = Path[K].P + S * (float(W) * Path[K].R) + N * (std::fabs(float(W)) * Path[K].R * Fold);
				// Ground cover is lit like the ground it covers: normals lean up.
				X.N = Unit(N * 0.5f + S * (float(W) * 0.3f) + Vec{0, 0, 0.8f});
				X.C = Lerp(Root, Tip, Q);
				X.Ao = Lerp(AoRoot, 1.0f, std::min(1.0f, Q * 1.6f));
				X.U = 0.5f + 0.5f * float(W);
				X.V = Q;
				X.Flex = Path[K].Flex;
				M.Add(X);
			}
		}
		for (uint32_t K = 0; K + 1 < uint32_t(Num); ++K)
		{
			for (uint32_t W = 0; W < 2; ++W) { M.Quad(O + K * 3 + W, O + K * 3 + W + 1, O + K * 3 + 4 + W, O + K * 3 + 3 + W); }
		}
	}

	/** Surface of revolution about Z through Base: profile points are (radius, height). */
	inline void Revolve(Part& M, const Vec& Base, const Vec& Up, const std::vector<Ring>& Profile, int Sides, const Rgb& Low, const Rgb& High, float Surface, bool bLeaf, float Glow = 0.0f, float Wobble = 0.0f, uint32_t Seed = 1)
	{
		const size_t FV = M.V.size(), FI = M.I.size();
		const Vec A = Across(Up), B = Cross(Up, A);
		for (size_t K = 0; K < Profile.size(); ++K)
		{
			const float Q = float(K) / float(Profile.size() - 1);
			for (int S = 0; S < Sides; ++S)
			{
				const float Th = 2.0f * Pi * float(S) / float(Sides);
				const float R = Profile[K].R * (1.0f + Wobble * Ground::Noise(3.0f + std::cos(Th) * 1.3f + Q * 2.0f, 3.0f + std::sin(Th) * 1.3f, 32, Seed));
				Vertex X;
				X.P = Base + A * (R * std::cos(Th)) + B * (R * std::sin(Th)) + Up * Profile[K].P.Z;
				X.C = Lerp(Low, High, Q);
				X.U = bLeaf ? float(S) / float(Sides) : 0.0f; // a projected solid keeps V for the second surface
				X.V = bLeaf ? Q : 0.0f;
				X.Surface = bLeaf ? Glow : Surface;
				X.Wrap = bLeaf ? 1.0f : 0.0f;
				X.Flex = Profile[K].Flex;
				M.Add(X);
			}
		}
		const uint32_t O = uint32_t(FV), N = uint32_t(Sides);
		for (uint32_t K = 0; K + 1 < uint32_t(Profile.size()); ++K)
		{
			for (uint32_t S = 0; S < N; ++S) { M.Quad(O + K * N + S, O + K * N + (S + 1) % N, O + (K + 1) * N + (S + 1) % N, O + (K + 1) * N + S); }
		}
		M.Smooth(FV, FI);
	}

	// ------------------------------------------------------------------------------------------
	// Stone
	// ------------------------------------------------------------------------------------------

	/** Value-like noise in space, about -1..1. */
	inline float Noise3(const Vec& P, uint32_t Seed)
	{
		const float Z = P.Z + 100.0f, FZ = std::floor(Z), T = Z - FZ, U = T * T * (3.0f - 2.0f * T);
		const uint32_t S = Seed + uint32_t(int(FZ)) * 7919u;
		return Lerp(Ground::Noise(P.X + 40.0f, P.Y + 40.0f, 128, S), Ground::Noise(P.X + 40.0f, P.Y + 40.0f, 128, S + 7919u), U);
	}
	inline float Fbm3(Vec P, int Octaves, uint32_t Seed, float Gain = 0.5f)
	{
		float Sum = 0, Amp = 1, Total = 0;
		for (int O = 0; O < Octaves; ++O)
		{
			Sum += Amp * Noise3(P, Seed + uint32_t(O) * 101u);
			Total += Amp;
			Amp *= Gain;
			P = {P.X * 2.03f + 1.7f, P.Y * 2.03f + 9.2f, P.Z * 2.03f + 4.1f};
		}
		return Sum / Total;
	}

	/** Gives everything from FirstV on real relief: Fold(P, N) returns metres out along the normal and tints the colour. */
	template <typename F>
	inline void Emboss(Part& M, size_t FirstV, size_t FirstI, F&& Fold)
	{
		for (size_t K = FirstV; K < M.V.size(); ++K)
		{
			Vertex& X = M.V[K];
			X.P = X.P + X.N * Fold(X.P, X.N, X.C);
		}
		M.Smooth(FirstV, FirstI);
	}

	/** Sphere of even triangles: an octahedron split Level times. */
	inline void Sphere(Part& M, int Cuts)
	{
		const Vec Tip[6] = {{1, 0, 0}, {0, 1, 0}, {-1, 0, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}};
		const int Face[8][3] = {{0, 1, 4}, {1, 2, 4}, {2, 3, 4}, {3, 0, 4}, {1, 0, 5}, {2, 1, 5}, {3, 2, 5}, {0, 3, 5}};
		for (const auto& F : Face)
		{
			const uint32_t O = uint32_t(M.V.size());
			for (int A = 0; A <= Cuts; ++A)
			{
				for (int B = 0; B <= A; ++B)
				{
					const float P = float(A) / float(Cuts), Q = A > 0 ? float(B) / float(A) : 0.0f;
					Vertex X;
					X.P = Unit(Tip[F[0]] * (1.0f - P) + (Tip[F[1]] * (1.0f - Q) + Tip[F[2]] * Q) * P);
					X.N = X.P;
					M.Add(X);
				}
			}
			const auto At = [O](int A, int B) { return O + uint32_t(A * (A + 1) / 2 + B); };
			for (int A = 0; A < Cuts; ++A)
			{
				for (int B = 0; B <= A; ++B)
				{
					M.Tri(At(A, B), At(A + 1, B), At(A + 1, B + 1));
					if (B < A) { M.Tri(At(A, B), At(A + 1, B + 1), At(A, B + 1)); }
				}
			}
		}
	}

	struct RockShape
	{
		float Surface = 2;       // baked surface
		Vec Half{0.95f, 0.75f, 0.6f};
		int Planes = 16;         // breaks
		float Sharp = 0.75f;     // 0 river-worn .. 1 freshly broken
		float Rough = 0.05f;     // small relief, share of the size
		float Beds = 0.0f;       // level ledges, share of the size
		float Undercut = 0.0f;   // wind-carved waist
		float Moss = 0.0f;       // growth on top
		float MossSurface = 21;
		Rgb Tint{1, 1, 1};
		int Cuts = 72;
	};

	inline void Boulder(Mesh& Out, const RockShape& S, uint32_t Seed)
	{
		Part& M = Out.Solid;
		const size_t FV = M.V.size();
		Sphere(M, S.Cuts);
		Random R(Seed);
		std::vector<Vec> Pn;
		std::vector<float> Pd;
		for (int K = 0; K < S.Planes; ++K)
		{
			const float Z = R.Range(-0.8f, 1.0f), A = R.Next() * 2.0f * Pi, C = std::sqrt(std::max(0.0f, 1.0f - Z * Z));
			Pn.push_back({C * std::cos(A), C * std::sin(A), Z});
			Pd.push_back(R.Range(0.58f, 0.92f));
		}
		const auto Shape = [&](const Vec& D)
		{
			// Distance along D to the nearest breaking plane, rounded where planes meet.
			float Rad = 1.0f;
			for (size_t K = 0; K < Pn.size(); ++K)
			{
				const float C = Dot(D, Pn[K]);
				if (C > 0.05f)
				{
					const float X = Pd[K] / C, Soft = 0.05f + 0.25f * (1.0f - S.Sharp);
					const float H = Saturate(0.5f + 0.5f * (Rad - X) / Soft);
					Rad = Lerp(Rad, X, H) - Soft * H * (1.0f - H);
				}
			}
			Rad = Lerp(1.0f + 0.16f * Fbm3(D * 1.3f, 3, Seed + 5u), Rad, 0.25f + 0.75f * S.Sharp);
			Vec P{D.X * S.Half.X * Rad, D.Y * S.Half.Y * Rad, D.Z * S.Half.Z * Rad};
			const float Up = P.Z / S.Half.Z;
			if (S.Undercut > 0.0f)
			{
				const float Waist = std::exp(-(Up + 0.25f) * (Up + 0.25f) * 7.0f);
				const float K = 1.0f - S.Undercut * Waist * (0.8f + 0.4f * Fbm3(D * 2.0f, 2, Seed + 8u));
				P.X *= K;
				P.Y *= K;
			}
			if (S.Beds > 0.0f)
			{
				// Uneven layers: thick and thin, dying out and coming back round the stone.
				const float L = Up * 4.2f + 1.5f * Fbm3({0.0f, 0.0f, Up * 2.6f}, 3, Seed + 9u) + 0.7f * Fbm3(P * 0.8f, 3, Seed + 10u);
				const float F = L - std::floor(L), Here = Ground::Smooth(-0.35f, 0.3f, Fbm3(P * 1.6f, 3, Seed + 11u));
				const float Ledge = 1.0f + S.Beds * Here * (Ground::Smooth(0.0f, 0.12f, F) * (1.0f - Ground::Smooth(0.55f, 1.0f, F)) - 0.5f) * (0.4f + 1.1f * Ground::Hash01(uint32_t(int(std::floor(L)) + 50), 1u, Seed));
				P.X *= Ledge;
				P.Y *= Ledge;
			}
			const float Chips = Fbm3(P * 3.1f, 5, Seed + 6u, 0.55f);
			return P + Unit(P) * (S.Rough * (1.4f * Chips - 0.7f * std::fabs(Fbm3(P * 1.7f, 3, Seed + 7u))));
		};
		for (size_t K = FV; K < M.V.size(); ++K)
		{
			const Vec D = M.V[K].P, A = Across(D), B = Cross(D, A);
			const float E = 0.012f;
			const Vec P = Shape(D);
			// Normals from the shape itself: shared across the seams between the sphere's faces.
			M.V[K].N = Unit(Cross(Shape(Unit(D + A * E)) - Shape(Unit(D - A * E)), Shape(Unit(D + B * E)) - Shape(Unit(D - B * E))), D);
			M.V[K].P = P;
		}
		for (size_t K = FV; K < M.V.size(); ++K)
		{
			Vertex& X = M.V[K];
			// The lowest third sits in the ground.
			X.P.Z += 0.55f * S.Half.Z;
			X.Surface = S.Surface;
			X.C = S.Tint * (0.92f + 0.12f * Fbm3(X.P * 1.5f, 3, Seed + 12u));
			X.Ao = Lerp(0.45f, 1.0f, Ground::Smooth(-0.15f, 0.45f, X.P.Z / S.Half.Z));
			// How much of the second surface (moss, snow) grows here; the shader blends it by height.
			X.V = S.Moss > 0.0f ? Saturate((X.N.Z - 0.95f + S.Moss) * 2.2f + 0.6f * Fbm3(X.P * 2.4f, 4, Seed + 14u)) : 0.0f;
			X.U = S.MossSurface;
		}
	}

	/** Upright cluster of prisms with bevelled tips. */
	inline void Crystals(Mesh& Out, int Count, float Tall, float Thick, int Sides, float Lean, const Rgb& Tint, uint32_t Seed)
	{
		Random R(Seed);
		for (int K = 0; K < Count; ++K)
		{
			const float Q = K == 0 ? 0.0f : 0.25f + 0.75f * R.Next();
			const float A = R.Next() * 2.0f * Pi, L = Tall * (1.0f - 0.65f * Q) * R.Range(0.8f, 1.1f), W = Thick * (1.0f - 0.45f * Q) * R.Range(0.7f, 1.15f);
			const Vec Base{std::cos(A) * Q * Tall * 0.28f, std::sin(A) * Q * Tall * 0.28f, -0.12f * Tall};
			const Vec Up = Unit({std::cos(A) * Lean * Q, std::sin(A) * Lean * Q, 1.0f}), X = Across(Up), Y = Cross(Up, X);
			const size_t FI = Out.Solid.I.size();
			const uint32_t O = uint32_t(Out.Solid.V.size());
			const Rgb C = Tint * R.Range(0.85f, 1.15f);
			float Uneven[8];
			for (float& U : Uneven) { U = R.Range(0.75f, 1.15f); }
			const float TX = R.Range(-0.4f, 0.4f), TY = R.Range(-0.4f, 0.4f);
			for (int J = 0; J < 3; ++J)
			{
				for (int S = 0; S < Sides; ++S)
				{
					const float Th = 2.0f * Pi * float(S) / float(Sides), RR = W * Uneven[S] * (J == 0 ? 0.85f : (J == 1 ? 1.0f : 0.06f));
					const float H = J == 0 ? 0.0f : (J == 1 ? L - 1.3f * W * (1.0f + 0.5f * std::sin(Th + TX * 6.0f)) : L);
					Vertex V;
					V.P = Base + X * (RR * std::cos(Th) + (J == 2 ? TX * W : 0.0f)) + Y * (RR * std::sin(Th) + (J == 2 ? TY * W : 0.0f)) + Up * H;
					V.C = C;
					V.Wrap = 2.0f;
					V.Ao = J == 0 ? 0.35f : 1.0f;
					Out.Solid.Add(V);
				}
			}
			const uint32_t N = uint32_t(Sides);
			for (uint32_t J = 0; J < 2; ++J)
			{
				for (uint32_t S = 0; S < N; ++S) { Out.Solid.Quad(O + J * N + S, O + J * N + (S + 1) % N, O + (J + 1) * N + (S + 1) % N, O + (J + 1) * N + S); }
			}
			for (uint32_t S = 1; S + 1 < N; ++S) { Out.Solid.Tri(O + 2 * N, O + 2 * N + S, O + 2 * N + S + 1); }
			Out.Solid.Facet(FI);
		}
		Out.Solid.Clean();
	}

	// ------------------------------------------------------------------------------------------
	// Trees and shrubs
	// ------------------------------------------------------------------------------------------

	/** Remembers the stem a body bumps into: rings about a metre apart, down to a wrist's thickness. */
	inline void SetTrunk(Mesh& M, const std::vector<Ring>& Path)
	{
		M.Trunk.clear();
		for (const Ring& X : Path)
		{
			if (X.R >= 0.035f && (M.Trunk.empty() || Length(X.P - M.Trunk.back().P) > 0.9f)) { M.Trunk.push_back(X); }
		}
	}

	struct TreeShape
	{
		float Height = 11.0f, Trunk = 0.24f;     // m
		float CrownFrom = 0.3f;                   // share of the height without limbs
		float Spread = 0.42f;                     // limb length, share of the height
		float Rise = 0.9f;                        // limb angle from the trunk, radians
		float Flat = 0.0f;                        // 1: umbrella crown
		int Limbs = 17, Boughs = 10, Twigs = 10, Leaves = 30;
		float LeafLen = 0.15f, LeafWide = 0.095f; // m
		float Droop = 0.0f;                       // hanging twigs (willow)
		float Wander = 0.22f;
		float Bark = 0;
		Rgb BarkTint{1, 1, 1};
		Rgb LeafA, LeafB;
		float Flare = 0.35f;
		int Stems = 1;                            // shrubs grow several from the ground
	};

	struct TreeGrower
	{
		Mesh& M;
		const TreeShape& S;
		Random R;
		Vec Heart;          // middle of the crown
		float Reach = 1.0f; // its size, for the light lost inside

		TreeGrower(Mesh& InM, const TreeShape& InS, uint32_t Seed) : M(InM), S(InS), R(Seed) {}

		float Light(const Vec& P) const { return 0.35f + 0.65f * Ground::Smooth(0.25f, 0.95f, Length(P - Heart) / Reach); }

		std::vector<Ring> Path(Vec P, Vec D, float Len, float R0, float R1, int Steps, float Wander, float Lift, float Flex0, float Flex1)
		{
			std::vector<Ring> Out;
			for (int K = 0; K <= Steps; ++K)
			{
				const float Q = float(K) / float(Steps);
				Out.push_back({P, Lerp(R0, R1, Q), Lerp(Flex0, Flex1, Q)});
				D = Unit(D + Vec{R.Range(-1, 1), R.Range(-1, 1), R.Range(-1, 1)} * Wander + Vec{0, 0, Lift});
				P = P + D * (Len / float(Steps));
			}
			return Out;
		}

		void Twig(const Vec& P, const Vec& D, float Len)
		{
			const std::vector<Ring> Line = Path(P, D, Len, 0.006f * (0.5f + Len), 0.002f, S.Stems > 1 || S.Droop > 0.5f ? 4 : 2, 0.16f, -0.05f - 0.5f * S.Droop, 0.4f, 1.0f);
			Limb(M.Solid, Line, 3, S.Bark, S.BarkTint * 0.8f, Light(P));
			const float Side0 = R.Next() * 2.0f * Pi;
			for (int K = 0; K < S.Leaves; ++K)
			{
				const float Q = (float(K) + 0.6f) / float(S.Leaves), At = Q * float(Line.size() - 1);
				const size_t I = std::min(size_t(At), Line.size() - 2);
				const Vec Q0 = Line[I].P, Q1 = Line[I + 1].P, T = Unit(Q1 - Q0);
				const Vec Pos = Q0 + (Q1 - Q0) * (At - float(I));
				const Vec Sid = Turn(Across(T), T, Side0 + float(K) * 2.4f);
				const Vec Dir = Unit(T * 0.75f + Sid + Vec{0, 0, -0.25f - 0.6f * S.Droop});
				const Vec Out = Unit(Pos - Heart);
				const Vec Face = Unit(Vec{0, 0, 1.0f} + Out * 0.5f + Vec{R.Range(-1, 1), R.Range(-1, 1), R.Range(-1, 1)} * 0.55f);
				const float Size = R.Range(0.7f, 1.2f);
				const Rgb C = Lerp(S.LeafA, S.LeafB, R.Next()) * R.Range(0.85f, 1.15f);
				const bool bRound = S.LeafLen > 0.045f && S.LeafWide > 0.4f * S.LeafLen;
				if (S.Stems == 1) { CrownLeaf(M.Leaf, Pos, Dir, Face, S.LeafLen * Size, S.LeafWide * Size, C, Light(Pos), Out, bRound); }
				else { Leaf(M.Leaf, Pos, Dir, Face, S.LeafLen * Size, S.LeafWide * Size, C, Light(Pos), Out, 1.0f, 0.25f, bRound); } // shrubs are seen from close by
			}
		}

		void Grow()
		{
			Heart = {0, 0, S.Height * (S.CrownFrom + 0.45f * (1.0f - S.CrownFrom))};
			Reach = std::max(S.Spread * S.Height, 0.5f * S.Height * (1.0f - S.CrownFrom));
			for (int Stem = 0; Stem < S.Stems; ++Stem)
			{
				const float A = 2.0f * Pi * (float(Stem) + R.Next() * 0.6f) / float(S.Stems);
				const float Lean = S.Stems > 1 ? R.Range(0.25f, 0.8f) : 0.0f;
				const Vec D0 = Unit({std::cos(A) * Lean, std::sin(A) * Lean, 1.0f});
				const float H = S.Height * (S.Stems > 1 ? R.Range(0.65f, 1.0f) : 1.0f) * (1.0f - 0.25f * S.Flat);
				const std::vector<Ring> Trunk = Path({0.3f * D0.X * S.Trunk, 0.3f * D0.Y * S.Trunk, -0.35f * std::min(1.0f, S.Trunk * 4.0f)}, D0, H, S.Trunk, S.Trunk * 0.12f, 18, 0.05f + 0.12f * S.Flat, 0.08f, 0.0f, 0.25f);
				Limb(M.Solid, Trunk, S.Stems > 1 ? 7 : 18, S.Bark, S.BarkTint, 0.9f, S.Flare, R.Next() * 6.0f);
				if (S.Stems == 1) { SetTrunk(M, Trunk); }
				const int Limbs = std::max(2, S.Limbs / S.Stems);
				for (int K = 0; K < Limbs; ++K)
				{
					const float Q = Lerp(S.CrownFrom, 0.98f, std::pow((float(K) + 0.5f) / float(Limbs), 0.9f - 0.45f * S.Flat));
					const float At = Q * float(Trunk.size() - 1);
					const size_t I = std::min(size_t(At), Trunk.size() - 2);
					const Vec P = Trunk[I].P + (Trunk[I + 1].P - Trunk[I].P) * (At - float(I)), T = Unit(Trunk[I + 1].P - Trunk[I].P);
					// Crown outline: widest a third of the way up, or a flat top.
					const float C = (Q - S.CrownFrom) / std::max(0.05f, 1.0f - S.CrownFrom);
					const float Wide = Lerp(std::pow(std::max(0.05f, std::sin(Pi * (0.18f + 0.72f * C))), 0.7f), 0.75f + 0.3f * C, S.Flat);
					const float Len = S.Spread * S.Height * Wide * R.Range(0.8f, 1.15f);
					const Vec Sid = Turn(Across(T), T, float(K) * 2.39996f + R.Range(-0.3f, 0.3f));
					const float Ang = S.Rise * Lerp(1.15f, 0.65f, C) * Lerp(1.0f, 1.2f, S.Flat);
					const Vec D = Unit(T * std::cos(Ang) + Sid * std::sin(Ang));
					const float Rad = std::max(0.012f, Trunk[I].R * 0.52f);
					const std::vector<Ring> Arm = Path(P, D, Len, Rad, Rad * 0.18f, 9, S.Wander * 0.7f, 0.07f * (1.0f - S.Flat) - 0.03f * S.Droop, 0.05f, 0.4f);
					Limb(M.Solid, Arm, S.Stems > 1 ? 5 : 9, S.Bark, S.BarkTint, 0.7f);
					for (int J = 0; J < S.Boughs; ++J)
					{
						const float QB = Lerp(0.22f, 1.0f, (float(J) + 0.5f) / float(S.Boughs)), AtB = QB * float(Arm.size() - 1);
						const size_t IB = std::min(size_t(AtB), Arm.size() - 2);
						const Vec PB = Arm[IB].P + (Arm[IB + 1].P - Arm[IB].P) * (AtB - float(IB)), TB = Unit(Arm[IB + 1].P - Arm[IB].P);
						const Vec SB = Turn(Across(TB), TB, float(J) * 2.39996f + R.Range(-0.4f, 0.4f));
						const Vec DB = Unit(TB * 0.75f + SB * 0.8f + Vec{0, 0, 0.22f * (1.0f - S.Droop)});
						const float LB = Len * Lerp(0.5f, 0.26f, QB) * R.Range(0.75f, 1.2f);
						const std::vector<Ring> Sub = Path(PB, DB, LB, std::max(0.006f, Arm[IB].R * 0.5f), 0.004f, 5, S.Wander, 0.03f - 0.12f * S.Droop, 0.2f, 0.55f);
						Limb(M.Solid, Sub, 4, S.Bark, S.BarkTint * 0.9f, Light(PB));
						for (int L = 0; L < S.Twigs; ++L)
						{
							const float QT = Lerp(0.15f, 1.0f, (float(L) + 0.5f) / float(S.Twigs)), AtT = QT * float(Sub.size() - 1);
							const size_t IT = std::min(size_t(AtT), Sub.size() - 2);
							const Vec PT = Sub[IT].P + (Sub[IT + 1].P - Sub[IT].P) * (AtT - float(IT)), TT = Unit(Sub[IT + 1].P - Sub[IT].P);
							const Vec ST = Turn(Across(TT), TT, float(L) * 2.39996f + R.Range(-0.5f, 0.5f));
							Twig(PT, Unit(TT * 0.7f + ST), std::max(LB * 0.42f, S.LeafLen * 3.0f) * (1.0f + 2.2f * S.Droop) * R.Range(0.7f, 1.2f));
						}
					}
				}
			}
		}
	};

	inline void Tree(Mesh& M, const TreeShape& S, uint32_t Seed) { TreeGrower(M, S, Seed).Grow(); }

	/** Presses everything above Z into a flat crown. */
	inline void Umbrella(Mesh& M, float Z, float Keep)
	{
		for (Part* P : {&M.Solid, &M.Leaf})
		{
			for (Vertex& V : P->V) { V.P.Z = V.P.Z > Z ? Z + (V.P.Z - Z) * Keep : V.P.Z; }
		}
		for (Ring& X : M.Trunk) { X.P.Z = X.P.Z > Z ? Z + (X.P.Z - Z) * Keep : X.P.Z; }
	}

	/** Whorls of drooping branches, twigs in flat sprays, needles as thin blades. */
	inline void Conifer(Mesh& M, float Height, float Wide, float Droop, float NeedleLen, const Rgb& A, const Rgb& B, uint32_t Seed)
	{
		Random R(Seed);
		const float Trunk = Height * 0.018f;
		std::vector<Ring> Line;
		Vec P{0, 0, -0.3f};
		for (int K = 0; K <= 24; ++K)
		{
			const float Q = float(K) / 24.0f;
			Line.push_back({P, std::max(0.012f, Trunk * (1.0f - Q * 0.96f)), 0.15f * Q});
			P = P + Vec{R.Range(-0.02f, 0.02f), R.Range(-0.02f, 0.02f), 1.0f} * ((Height + 0.3f) / 24.0f);
		}
		SetTrunk(M, Line);
		Limb(M.Solid, Line, 14, BarkPlates, {1, 1, 1}, 0.75f, 0.3f, R.Next() * 6.0f);
		const int Whorls = int(Height * 3.4f);
		for (int W = 0; W < Whorls; ++W)
		{
			const float Q = Lerp(0.07f, 0.985f, (float(W) + R.Next() * 0.6f) / float(Whorls));
			const Vec C = Line[size_t(Q * 24.0f)].P;
			const float Z = Q * Height, Reach = Wide * std::pow(1.0f - Q, 0.8f) * Ground::Smooth(0.0f, 0.16f, Q + 0.06f) + 0.10f;
			const int Arms = 5 + int(R.Next() * 2.0f);
			const float Spin = R.Next() * 6.0f;
			for (int K = 0; K < Arms; ++K)
			{
				const float Az = Spin + 2.0f * Pi * (float(K) + R.Range(-0.2f, 0.2f)) / float(Arms), Len = Reach * R.Range(0.72f, 1.1f);
				// No two sprays lie in one plane: level ones line up from the side into flat shelves.
				const float Bank = R.Range(-0.4f, 0.4f);
				const Vec Out{std::cos(Az), std::sin(Az), 0}, Side = Vec{-Out.Y, Out.X, 0} * std::cos(Bank) + Vec{0, 0, std::sin(Bank)};
				// Branches rise at the top, sag below, and turn up again at the tip.
				const float ArmZ = Z + R.Range(-0.2f, 0.2f) * (1.0f - Q);
				const float Lift = std::max(Lerp(-0.45f * Droop - 0.12f, 0.75f, Q * Q) + R.Range(-0.24f, 0.20f),
					(0.4f - ArmZ) / Len - 0.28f * Droop); // tips stay off the ground
				std::vector<Ring> Arm;
				const int Steps = 8;
				for (int J = 0; J <= Steps; ++J)
				{
					const float T = float(J) / float(Steps);
					Arm.push_back({Vec{C.X, C.Y, ArmZ} + Out * (Len * T) + Vec{0, 0, Len * (Lift * T + 0.28f * Droop * T * T)}, std::max(0.003f, 0.012f * Len * (1.0f - 0.85f * T)), 0.1f + 0.5f * T});
				}
				Limb(M.Solid, Arm, 4, BarkPlates, Rgb{0.7f, 0.65f, 0.6f}, 0.5f);
				const auto Needles = [&](const Vec& S0, const Vec& S1, float Ao0, float Ao1, float Flex)
				{
					const Vec T = Unit(S1 - S0), U = Unit(Vec{0, 0, 1} - T * T.Z, Across(T)), S = Cross(T, U);
					const float L = Length(S1 - S0);
					const int N = std::max(3, int(L / 0.02f));
					for (int J = 0; J < N; ++J)
					{
						const float T1 = (float(J) + R.Next()) / float(N);
						const Vec At = S0 + (S1 - S0) * T1;
						const float Roll = float(J % 4) * 0.5f * Pi + R.Range(-0.5f, 0.5f) + 0.5f;
						const Vec Around = Unit(S * std::cos(Roll) + U * (0.75f * std::sin(Roll) + 0.15f));
						const Vec D = Unit(T * 0.8f + Around);
						const float NL = NeedleLen * R.Range(0.8f, 1.15f), HW = 1.4f * (0.0048f + 0.0010f * NL / 0.02f);
						const Vec Wd = Unit(Cross(D, Unit(Around + Vec{0, 0, 0.7f})), S) * HW;
						const Vec Nn = Unit(Around * 0.6f + Out * 0.35f + Vec{0, 0, 0.55f});
						const Rgb Col = Lerp(A, B, Saturate(0.65f * T1 + 0.5f * R.Next()));
						const float Ao = Lerp(Ao0, Ao1, T1);
						Vertex X;
						X.N = Nn;
						X.C = Col;
						X.Ao = Ao;
						X.Flex = Flex;
						X.P = At - Wd;
						const uint32_t I0 = M.Leaf.Add(X);
						X.P = At + Wd;
						X.U = 1.0f;
						const uint32_t I1 = M.Leaf.Add(X);
						X.P = At + D * NL;
						X.U = 0.5f;
						X.V = 1.0f;
						const uint32_t I2 = M.Leaf.Add(X);
						M.Leaf.Tri(I0, I1, I2);
					}
				};
				const int Twigs = std::max(3, int(Len / 0.062f));
				for (int J = 0; J < Twigs; ++J)
				{
					const float T = Lerp(0.12f, 1.0f, (float(J) + 0.5f) / float(Twigs)), At = T * float(Steps);
					const size_t I = std::min(size_t(At), size_t(Steps - 1));
					const Vec Pt = Arm[I].P + (Arm[I + 1].P - Arm[I].P) * (At - float(I)), Tn = Unit(Arm[I + 1].P - Arm[I].P);
					for (int Sg = -1; Sg <= 1; Sg += 2)
					{
						const float TL = (0.09f + 0.46f * Len * std::sin(Pi * std::min(1.0f, 0.2f + 0.8f * T))) * R.Range(0.7f, 1.1f) * std::min(1.0f, 0.4f + 0.5f / std::max(Len, 0.3f));
						const Vec End = Pt + Unit(Tn * 0.9f + Side * float(Sg) + Vec{0, 0, -0.28f * Droop + R.Range(-0.7f, 0.12f)}) * TL;
						const float Ao = Lerp(0.35f, 0.95f, T);
						Needles(Pt, End, Ao, std::min(1.0f, Ao + 0.2f), 0.6f + 0.4f * T);
					}
				}
				Needles(Arm[2].P, Arm[size_t(Steps)].P, 0.5f, 1.0f, 0.6f);
			}
		}
	}

	/** One feather-shaped frond: palms, ferns. */
	inline void Frond(Mesh& M, Vec P, Vec D, float Len, float Sag, float LeafletLen, float LeafletWide, int Pairs, const Rgb& Stem, const Rgb& A, const Rgb& B, float V, float Surface, Random& R)
	{
		std::vector<Ring> Rib;
		const int Steps = 14;
		const Vec Side = Unit(Cross(D, Vec{0, 0, 1}), {1, 0, 0});
		for (int K = 0; K <= Steps; ++K)
		{
			const float Q = float(K) / float(Steps);
			Rib.push_back({P, Len * 0.008f * (1.0f - 0.85f * Q), 0.15f + 0.6f * Q});
			D = Unit(D + Vec{0, 0, -Sag * (0.4f + 1.2f * Q) / float(Steps)});
			P = P + D * (Len / float(Steps));
		}
		Limb(M.Solid, Rib, 4, Surface, Stem, 0.9f);
		for (int K = 0; K < Pairs; ++K)
		{
			const float Q = Lerp(0.12f, 0.995f, (float(K) + 0.5f) / float(Pairs)), At = Q * float(Steps);
			const size_t I = std::min(size_t(At), size_t(Steps - 1));
			const Vec Pt = Rib[I].P + (Rib[I + 1].P - Rib[I].P) * (At - float(I)), T = Unit(Rib[I + 1].P - Rib[I].P), N = Cross(Side, T);
			const float L = LeafletLen * std::pow(std::sin(Pi * (0.12f + 0.86f * Q)), 0.6f) * R.Range(0.9f, 1.1f);
			for (int Sg = -1; Sg <= 1; Sg += 2)
			{
				Vec Dl = Unit(T * (0.45f + 0.6f * Q) + Side * float(Sg) + N * V);
				std::vector<Ring> Path;
				Vec Pl = Pt;
				for (int J = 0; J <= 3; ++J)
				{
					const float W = float(J) / 3.0f;
					Path.push_back({Pl, LeafletWide * 0.5f * (J == 0 ? 0.5f : (J == 3 ? 0.04f : 1.0f - 0.35f * W)), 0.5f + 0.5f * W});
					Pl = Pl + Dl * (L / 3.0f);
					Dl = Unit(Dl + Vec{0, 0, -0.22f - 0.1f * Sag});
				}
				const Rgb C = Lerp(A, B, R.Next());
				Blade(M.Leaf, Path, T, C * 0.8f, C, 0.75f, 0.2f);
			}
		}
	}

	inline void Palm(Mesh& M, float Height, float Radius, float Bend, int Fronds, float FrondLen, const Rgb& A, const Rgb& B, uint32_t Seed)
	{
		Random R(Seed);
		std::vector<Ring> Trunk;
		Vec P{0, 0, -0.3f}, D = Unit({Bend, 0.3f * Bend, 1.0f});
		const int Steps = 90;
		for (int K = 0; K <= Steps; ++K)
		{
			const float Q = float(K) / float(Steps);
			// Rings of old leaf scars.
			const float Scar = K % 3 == 0 ? 1.07f : (K % 3 == 1 ? 1.0f : 0.95f);
			Trunk.push_back({P, Radius * (1.0f + 0.5f * std::exp(-Q * 14.0f)) * (1.0f - 0.25f * Q) * Scar, 0.25f * Q});
			D = Unit(D + Vec{0, 0, 0.9f * Bend / float(Steps)});
			P = P + D * ((Height + 0.3f) / float(Steps));
		}
		SetTrunk(M, Trunk);
		Limb(M.Solid, Trunk, 16, BarkSmooth, Rgb{0.85f, 0.75f, 0.62f});
		Revolve(M.Solid, P - D * 0.35f, D, {{{0, 0, 0}, Radius * 0.7f, 0}, {{0, 0, 0.2f}, Radius * 1.25f, 0}, {{0, 0, 0.6f}, Radius * 0.75f, 0}, {{0, 0, 0.8f}, 0.01f, 0}}, 12, Rgb{0.7f, 0.55f, 0.35f}, Rgb{0.6f, 0.7f, 0.35f}, BarkRidged, false);
		for (int K = 0; K < Fronds; ++K)
		{
			const float Q = float(K) / float(Fronds), Az = float(K) * 2.39996f, El = Lerp(1.25f, -0.35f, std::pow(Q, 0.8f)) + R.Range(-0.1f, 0.1f);
			const Vec Dir{std::cos(Az) * std::cos(El), std::sin(Az) * std::cos(El), std::sin(El)};
			const bool bOld = Q > 0.9f;
			Frond(M, P + D * (0.2f * (1.0f - Q)), Dir, FrondLen * R.Range(0.85f, 1.1f), 1.5f + 0.4f * R.Next(), FrondLen * 0.21f, 0.045f, 58,
				Rgb{0.7f, 0.75f, 0.4f}, bOld ? Srgb(140, 116, 66) : A, bOld ? Srgb(120, 98, 56) : B, 0.35f, BarkSmooth, R);
		}
	}

	inline void Fern(Mesh& M, float Len, int Fronds, const Rgb& A, const Rgb& B, uint32_t Seed)
	{
		Random R(Seed);
		for (int K = 0; K < Fronds; ++K)
		{
			const float Az = float(K) * 2.39996f, El = R.Range(0.65f, 1.25f), L = Len * R.Range(0.7f, 1.1f);
			const Vec D{std::cos(Az) * std::cos(El), std::sin(Az) * std::cos(El), std::sin(El)};
			Frond(M, {0.03f * std::cos(Az), 0.03f * std::sin(Az), 0.0f}, D, L, 2.0f, L * 0.24f, L * 0.040f, 34, Rgb{0.45f, 0.5f, 0.25f}, A, B, 0.1f, BarkSmooth, R);
		}
	}

	// ------------------------------------------------------------------------------------------
	// Ground cover
	// ------------------------------------------------------------------------------------------

	struct GrassShape
	{
		int Blades = 90;
		float Radius = 0.32f;           // of the tuft, m
		float MinLen = 0.25f, MaxLen = 0.6f;
		float Width = 0.007f;
		float Bend = 1.1f;
		Rgb Root, TipA, TipB;
		int Heads = 0;                  // seed heads on stalks
		Rgb HeadColour;
		float HeadLen = 0.09f, HeadR = 0.006f;
		int Steps = 5;
	};

	inline void Grass(Mesh& M, const GrassShape& S, uint32_t Seed)
	{
		Random R(Seed);
		for (int K = 0; K < S.Blades + S.Heads; ++K)
		{
			const bool bHead = K >= S.Blades;
			const float A = R.Next() * 2.0f * Pi, Q = std::sqrt(R.Next()), F = A + R.Range(-0.9f, 0.9f);
			Vec P{std::cos(A) * Q * S.Radius, std::sin(A) * Q * S.Radius, -0.02f};
			const float Lean = bHead ? 0.12f : 0.12f + 0.45f * Q * R.Next();
			Vec D = Unit({std::cos(F) * Lean, std::sin(F) * Lean, 1.0f});
			const float Len = Lerp(S.MinLen, S.MaxLen, bHead ? 1.0f : R.Next()) * (bHead ? R.Range(1.05f, 1.3f) : 1.0f - 0.25f * Q), Wd = 0.5f * S.Width * (bHead ? 0.35f : R.Range(0.7f, 1.2f));
			const float Bend = S.Bend * (bHead ? 0.25f : R.Range(0.3f, 1.0f));
			std::vector<Ring> Path;
			for (int J = 0; J <= S.Steps; ++J)
			{
				const float T = float(J) / float(S.Steps);
				Path.push_back({P, Wd * (bHead ? 1.0f : std::max(0.03f, 1.0f - T * T * T)), T});
				D = Unit(D + Vec{std::cos(F), std::sin(F), -0.35f} * (Bend * (0.3f + T) / float(S.Steps)));
				P = P + D * (Len / float(S.Steps));
			}
			const Rgb Tip = Lerp(S.TipA, S.TipB, R.Next()) * R.Range(0.85f, 1.15f);
			Blade(M.Leaf, Path, {-std::sin(F), std::cos(F), 0.0f}, S.Root, Tip, 0.4f);
			if (bHead)
			{
				// A loose spike of small husks, thickest a third of the way up.
				const float L = S.HeadLen * R.Range(0.7f, 1.25f), HR = S.HeadR * 0.8f;
				const int Husks = 26;
				const Vec E = Across(D);
				for (int J = 0; J < Husks; ++J)
				{
					const float T = float(J) / float(Husks), Fat = 0.45f + 1.1f * std::pow(1.0f - T, 0.7f) * std::min(1.0f, 0.4f + 3.0f * T);
					const Vec Side = Turn(E, D, 2.4f * float(J) + R.Range(-0.3f, 0.3f));
					Leaf(M.Leaf, Path.back().P + D * (L * T), Unit(D + Side * R.Range(0.35f, 0.7f)), Side, HR * 2.6f * Fat, HR * 0.95f * Fat, S.HeadColour * R.Range(0.75f, 1.15f), 0.8f, Side, 1.0f, -0.1f);
				}
			}
		}
	}

	/** Tall herbs: a clump of leafy stems, large leaves at the root, seed heads on top. Lengths in m. */
	struct HerbShape
	{
		int Stems = 12;
		float Radius = 0.3f, MinTall = 0.8f, MaxTall = 1.3f, Thick = 0.004f, Lean = 0.2f;
		int Pairs = 7;                  // of opposite leaves on a stem, each pair turned by a quarter
		float LeafLen = 0.11f, LeafWide = 0.055f;
		int RootLeaves = 0;
		float RootLen = 0.4f, RootWide = 0.26f;
		int Heads = 0;                  // burrs or dry seed heads per stem
		float HeadR = 0.014f;
		Rgb Stem, LeafA, LeafB, Head;
	};

	inline void Herb(Mesh& M, const HerbShape& S, uint32_t Seed)
	{
		Random R(Seed);
		for (int K = 0; K < S.Stems; ++K)
		{
			const float A = 2.4f * float(K) + R.Range(-0.4f, 0.4f), Q = std::sqrt((float(K) + 0.3f) / float(S.Stems)), F = A + R.Range(-0.8f, 0.8f);
			const float Tall = R.Range(S.MinTall, S.MaxTall) * (1.0f - 0.2f * Q);
			const Rgb Tone = S.Stem * R.Range(0.85f, 1.15f);
			Vec P{std::cos(A) * Q * S.Radius, std::sin(A) * Q * S.Radius, -0.03f};
			Vec D = Unit({std::cos(F) * S.Lean * Q, std::sin(F) * S.Lean * Q, 1.0f});
			std::vector<Ring> Path;
			constexpr int Steps = 8;
			for (int J = 0; J <= Steps; ++J)
			{
				const float T = float(J) / float(Steps);
				Path.push_back({P, S.Thick * (1.0f - 0.65f * T), T});
				D = Unit(D + Vec{std::cos(F) * 0.05f + R.Range(-0.04f, 0.04f), std::sin(F) * 0.05f + R.Range(-0.04f, 0.04f), 0.0f});
				P = P + D * (Tall / float(Steps));
			}
			Blade(M.Leaf, Path, {-std::sin(F), std::cos(F), 0.0f}, Tone * 0.75f, Tone, 0.4f, 0.8f);
			const auto At = [&](float T) { const float X = T * float(Steps); const int I = std::min(int(X), Steps - 1); return Path[size_t(I)].P + (Path[size_t(I) + 1].P - Path[size_t(I)].P) * (X - float(I)); };
			for (int J = 0; J < S.Pairs; ++J)
			{
				const float T = 0.22f + 0.76f * (float(J) + 0.5f) / float(S.Pairs), Big = (T < 0.45f ? 0.75f + 0.55f * T : 1.45f - T) * R.Range(0.85f, 1.15f), Turned = F + 1.571f * float(J);
				for (int W = 0; W < 2; ++W)
				{
					const float Az = Turned + 3.1416f * float(W) + R.Range(-0.2f, 0.2f);
					const Vec Out{std::cos(Az), std::sin(Az), 0.0f};
					Leaf(M.Leaf, At(T), Unit(Out + Vec{0, 0, 0.35f}), {0, 0, 1}, S.LeafLen * Big, S.LeafWide * Big, Lerp(S.LeafA, S.LeafB, R.Next()) * (0.8f + 0.25f * T), 0.45f + 0.55f * T, Out, T, 0.35f, true);
				}
			}
			for (int J = 0; J < S.Heads; ++J)
			{
				const float T = 1.0f - 0.32f * float(J) / float(S.Heads), Az = 2.4f * float(J) + F;
				const Vec Side = Unit({std::cos(Az), std::sin(Az), 0.9f}), C = At(T) + Side * (J == 0 ? 0.0f : S.HeadR * 3.5f);
				Blade(M.Leaf, {{At(T), 0.0012f, T}, {C, 0.0010f, T}}, Across(Side), Tone * 0.8f, Tone, 0.9f);
				for (int H = 0; H < 14; ++H)
				{
					const float Z = 1.0f - 1.7f * float(H) / 13.0f, Xy = std::sqrt(std::max(0.0f, 1.0f - Z * Z));
					const Vec N{std::cos(2.4f * float(H)) * Xy, std::sin(2.4f * float(H)) * Xy, Z};
					Leaf(M.Leaf, C, N, Across(N), S.HeadR * R.Range(1.0f, 1.5f), S.HeadR * 0.6f, S.Head * R.Range(0.75f, 1.2f), 0.8f, N, T, 0.1f);
				}
			}
		}
		for (int K = 0; K < S.RootLeaves; ++K)
		{
			const float Az = 2.4f * float(K) + R.Range(-0.3f, 0.3f), El = R.Range(0.35f, 1.0f), Len = S.RootLen * R.Range(0.6f, 1.0f);
			const Vec Out{std::cos(Az), std::sin(Az), 0.0f}, D = Unit(Out + Vec{0, 0, El}), P = Out * 0.03f, Foot = P + D * (0.55f * Len);
			Blade(M.Leaf, {{P + Vec{0, 0, -0.03f}, 0.006f, 0.0f}, {Foot, 0.004f, 0.35f}}, {-Out.Y, Out.X, 0.0f}, S.Stem * 0.7f, S.Stem, 0.4f, 0.6f);
			Leaf(M.Leaf, Foot, Unit(D + Vec{0, 0, -0.35f}), {0, 0, 1}, Len, S.RootWide * Len / S.RootLen, Lerp(S.LeafA, S.LeafB, R.Next()), 0.6f + 0.3f * R.Next(), {0, 0, 1}, 0.6f, 0.3f, true);
		}
	}

	/** Fallen leaves in a loose drift, thickest in the middle, with a few twigs. */
	inline void Litter(Mesh& M, float Radius, int Leaves, const Rgb& A, const Rgb& B, const Rgb& C, uint32_t Seed)
	{
		Random R(Seed);
		for (int K = 0; K < Leaves; ++K)
		{
			const float Az = R.Next() * 2.0f * Pi, Q = std::pow(R.Next(), 0.7f), Edge = 0.75f + 0.25f * std::sin(3.0f * Az + float(Seed % 7u)), Turned = R.Next() * 2.0f * Pi;
			const Vec P{std::cos(Az) * Q * Radius * Edge, std::sin(Az) * Q * Radius * Edge, 0.004f + 0.05f * (1.0f - Q) * R.Next()};
			const Vec D = Unit({std::cos(Turned), std::sin(Turned), R.Range(-0.1f, 0.25f)}), N = Unit({R.Range(-0.35f, 0.35f), R.Range(-0.35f, 0.35f), 1.0f});
			// Drawn one by one: compilers order the arguments of a call differently, and then each grew another drift.
			const float L = R.Range(0.05f, 0.1f), Mix = R.Next(), Green = 0.35f * R.Next(), Tone = R.Range(0.7f, 1.2f), Shade = 0.6f + 0.4f * R.Next(), Curl = R.Range(-0.2f, 0.4f);
			Leaf(M.Leaf, P, D, N, L, L * 0.62f, Lerp(Lerp(A, B, Mix), C, Green) * Tone, Shade, {0, 0, 1}, 0.0f, Curl, true);
		}
		for (int K = 0; K < 5; ++K)
		{
			const float Az = R.Next() * 2.0f * Pi, Turned = R.Next() * 2.0f * Pi, L = R.Range(0.1f, 0.25f), Q = 0.7f * Radius * R.Next();
			const Vec P{std::cos(Az) * Q, std::sin(Az) * Q, 0.02f}, D{std::cos(Turned) * L, std::sin(Turned) * L, 0.0f};
			Limb(M.Solid, {{P - D, 0.004f, 0}, {P + Vec{0, 0, 0.012f}, 0.0035f, 0}, {P + D, 0.0015f, 0}}, 5, BarkRidged, Rgb{0.72f, 0.62f, 0.52f});
		}
	}

	/** Low cushion of leaves: moss, alpine plants, saltbush. */
	inline void Cushion(Mesh& M, float Radius, float Tall, int Leaves, float LeafLen, const Rgb& A, const Rgb& B, int Flowers, const Rgb& Petal, uint32_t Seed)
	{
		Random R(Seed);
		const auto At = [&](float Az, float Z, Vec& P, Vec& N)
		{
			const float C = std::sqrt(std::max(0.0f, 1.0f - Z * Z));
			const float Lump = 1.0f + 0.16f * Ground::Noise(3.0f + 1.6f * std::cos(Az) * C, 3.0f + 1.6f * std::sin(Az) * C, 32, Seed) + 0.07f * Ground::Noise(9.0f + 4.0f * std::cos(Az) * C, 9.0f + 4.0f * std::sin(Az) * C, 32, Seed + 1u);
			N = Unit({std::cos(Az) * C, std::sin(Az) * C, Z * Radius / Tall});
			P = {std::cos(Az) * C * Radius * Lump, std::sin(Az) * C * Radius * Lump, Z * Tall * Lump};
		};
		// A dark core just under the leaves closes the gaps between them.
		{
			const int Rows = 12, Sides = 40;
			const size_t FV = M.Leaf.V.size(), FI = M.Leaf.I.size();
			for (int K = 0; K <= Rows; ++K)
			{
				for (int J = 0; J < Sides; ++J)
				{
					Vertex X;
					At(2.0f * Pi * float(J) / float(Sides), std::min(0.9999f, std::sin(0.5f * Pi * float(K) / float(Rows))), X.P, X.N);
					X.P = X.P - X.N * (0.45f * LeafLen);
					X.P.Z -= K == 0 ? 0.03f : 0.0f;
					X.C = Lerp(A * 0.35f, A * 0.6f, float(K) / float(Rows));
					X.Ao = 0.6f;
					X.Wrap = 1.0f;
					M.Leaf.Add(X);
				}
			}
			const uint32_t O = uint32_t(FV), W = uint32_t(Sides);
			for (uint32_t K = 0; K < uint32_t(Rows); ++K)
			{
				for (uint32_t J = 0; J < W; ++J) { M.Leaf.Quad(O + K * W + J, O + K * W + (J + 1) % W, O + (K + 1) * W + (J + 1) % W, O + (K + 1) * W + J); }
			}
			M.Leaf.Smooth(FV, FI);
		}
		const auto Spot = [&](Vec& P, Vec& N) { const float Az = R.Next() * 2.0f * Pi; At(Az, std::pow(R.Next(), 0.8f), P, N); };
		Vec P, N;
		for (int K = 0; K < Leaves; ++K)
		{
			Spot(P, N);
			const Vec Side = Turn(Across(N), N, R.Next() * 2.0f * Pi);
			Leaf(M.Leaf, P - N * (0.5f * LeafLen), Unit(N * 0.7f + Side), Unit(N - Side * 0.4f), LeafLen * R.Range(0.7f, 1.3f), LeafLen * 0.42f, Lerp(A, B, R.Next()), 0.55f + 0.45f * R.Next(), N, 0.3f);
		}
		for (int K = 0; K < Flowers; ++K)
		{
			Spot(P, N);
			const Vec X = Across(N);
			for (int J = 0; J < 5; ++J) { Leaf(M.Leaf, P + N * (0.2f * LeafLen), Turn(X, N, 2.0f * Pi * float(J) / 5.0f), N, LeafLen * 0.6f, LeafLen * 0.45f, Petal * R.Range(0.85f, 1.1f), 1.0f, N, 0.3f, -0.15f); }
		}
	}

	/** Stem, leaves and a head of petals round an eye. */
	inline void Bloom(Mesh& M, Vec P, float Tall, int Petals, float PetalLen, float PetalWide, const Rgb& Petal, const Rgb& Eye, const Rgb& Green, Random& R)
	{
		std::vector<Ring> Stem;
		const float Az = R.Next() * 2.0f * Pi;
		Vec D = Unit({std::cos(Az) * 0.2f, std::sin(Az) * 0.2f, 1.0f});
		for (int K = 0; K <= 6; ++K)
		{
			const float Q = float(K) / 6.0f;
			Stem.push_back({P, 0.0018f, Q});
			if (K > 0 && K < 5)
			{
				const float LA = float(K) * 2.4f + Az;
				Leaf(M.Leaf, P, {std::cos(LA), std::sin(LA), 0.9f}, {0, 0, 1}, Tall * 0.22f, Tall * 0.05f, Green, 0.6f + 0.1f * float(K), {0, 0, 1}, Q);
			}
			D = Unit(D + Vec{R.Range(-0.12f, 0.12f), R.Range(-0.12f, 0.12f), 0.05f});
			if (K < 6) { P = P + D * (Tall / 6.0f); }
		}
		Blade(M.Leaf, Stem, Across(D), Green * 0.8f, Green, 0.5f);
		const Vec X = Across(D);
		for (int Layer = 0; Layer < 2; ++Layer)
		{
			for (int K = 0; K < Petals; ++K)
			{
				const Vec Dir = Unit(Turn(X, D, 2.0f * Pi * (float(K) + 0.5f * float(Layer)) / float(Petals)) + D * (0.25f + 0.35f * float(Layer)));
				Leaf(M.Leaf, P, Dir, D, PetalLen * (1.0f - 0.18f * float(Layer)), PetalWide, Petal * (Layer == 0 ? 0.88f : 1.0f), 1.0f, D, 1.0f, 0.12f);
			}
		}
		Revolve(M.Leaf, P, D, {{{0, 0, 0}, PetalLen * 0.24f, 1}, {{0, 0, PetalLen * 0.14f}, PetalLen * 0.18f, 1}, {{0, 0, PetalLen * 0.19f}, 0.0005f, 1}}, 8, Eye * 0.7f, Eye, 0, true);
	}

	// ------------------------------------------------------------------------------------------
	// Fungi and cacti
	// ------------------------------------------------------------------------------------------

	inline void Mushroom(Mesh& M, const Vec& P, float Tall, float Cap, const Rgb& Stem, const Rgb& Rim, const Rgb& Top, float Glow, uint32_t Seed, float Warts = 1.0f)
	{
		Random R(Seed);
		const Vec Up = Unit({R.Range(-0.12f, 0.12f), R.Range(-0.12f, 0.12f), 1.0f});
		const float S = Tall * 0.09f;
		size_t FV = M.Leaf.V.size(), FI = M.Leaf.I.size();
		std::vector<Ring> Stalk;
		for (int K = 0; K <= 60; ++K)
		{
			// Swollen foot, slim middle, and the torn ring the opening cap left behind.
			const float T = float(K) / 60.0f, Skirt = std::exp(-std::pow((T - 0.74f) / 0.018f, 2.0f));
			Stalk.push_back({{0, 0, Tall * (T - 0.03f * Skirt)}, S * (0.95f + 0.95f * std::exp(-T * 9.0f) + 0.3f * Ground::Smooth(0.88f, 1.0f, T) + 0.75f * Skirt), 0});
		}
		Revolve(M.Leaf, P - Up * 0.05f, Up, Stalk, 72, Stem * 0.7f, Stem, 0, true, 0.15f * Glow, 0.12f, Seed);
		Emboss(M.Leaf, FV, FI, [&](const Vec& X, const Vec&, Rgb& C)
		{
			const Vec L = (X - P) * (1.0f / S);
			const float Fibre = Fbm3({L.X * 5.0f, L.Y * 5.0f, L.Z * 0.35f}, 3, Seed + 5u), Scale = Ground::Smooth(0.1f, 0.4f, Fbm3({L.X * 2.0f, L.Y * 2.0f, L.Z * 2.4f}, 3, Seed + 6u)) * (1.0f - Ground::Smooth(4.0f, 8.0f, L.Z));
			C = C * (0.9f + 0.3f * Fibre) * (1.0f - 0.35f * Scale);
			return S * (0.05f * Fibre + 0.06f * Scale);
		});
		const Vec Q = P + Up * (Tall - 0.05f), A = Across(Up), B = Cross(Up, A);
		// Gills: thin plates from stem to rim.
		const int Gills = 72;
		for (int K = 0; K < Gills; ++K)
		{
			const float Th = 2.0f * Pi * float(K) / float(Gills);
			const Vec D = A * std::cos(Th) + B * std::sin(Th);
			std::vector<Ring> Path = {{Q + D * (S * 1.1f) - Up * (0.02f * Cap), 0.03f * Cap, 0}, {Q + D * (Cap * 0.6f) + Up * (0.02f * Cap), 0.045f * Cap, 0}, {Q + D * (Cap * 0.94f) - Up * (0.10f * Cap), 0.012f * Cap, 0}};
			const size_t First = M.Leaf.V.size();
			Blade(M.Leaf, Path, Up, Stem * 0.8f, Stem, 0.5f, 0.0f);
			for (size_t I = First; I < M.Leaf.V.size(); ++I) { M.Leaf.V[I].Surface = Glow; }
		}
		std::vector<Ring> Dome;
		for (int K = 0; K <= 70; ++K)
		{
			const float T = float(K) / 70.0f, Th = 0.5f * Pi * T;
			Dome.push_back({{0, 0, Cap * (0.62f * std::sin(Th) - 0.14f * (1.0f - T))}, std::max(0.001f, Cap * std::cos(Th)), 0});
		}
		FV = M.Leaf.V.size();
		FI = M.Leaf.I.size();
		Revolve(M.Leaf, Q, Up, Dome, 176, Rim, Top, 0, true, 0.35f * Glow, 0.10f, Seed + 3u);
		Emboss(M.Leaf, FV, FI, [&](const Vec& X, const Vec& N, Rgb& C)
		{
			// Streaks run down from the crown, the margin is furrowed and split, and scraps of the
			// veil the cap grew out of stay on top as pale warts.
			const Vec L = (X - Q) * (1.0f / Cap);
			const float LX = Dot(L, A), LY = Dot(L, B), Rd = std::sqrt(LX * LX + LY * LY), Az = std::atan2(LY, LX);
			const float Streak = Fbm3({9.0f * std::cos(Az), 9.0f * std::sin(Az), Rd * 1.5f}, 4, Seed + 7u), Edge = Ground::Smooth(0.72f, 1.0f, Rd);
			const float Lump = Fbm3(L * 2.2f, 4, Seed + 8u), Up01 = Saturate(Dot(N, Up));
			const float Wart = Warts * Ground::Smooth(0.18f, 0.34f, Fbm3(L * 9.0f, 2, Seed + 9u)) * Ground::Smooth(0.1f, 0.5f, Up01);
			C = Lerp(C * (0.88f + 0.45f * Streak + 0.25f * Lump) * (1.0f - 0.25f * Edge), Stem * 0.95f, 0.8f * Wart);
			return Cap * (0.035f * Lump + 0.012f * Streak - 0.03f * Edge * std::fabs(std::sin(23.0f * Az + 3.0f * Streak)) + 0.022f * Wart);
		});
	}

	inline void CactusColumn(Mesh& M, const std::vector<Ring>& Path, int Ribs, const Rgb& Tint, Random& R)
	{
		Part& S = M.Leaf;
		const size_t FV = S.V.size(), FI = S.I.size();
		const int Sides = Ribs * 6;
		Vec T = Unit(Path[1].P - Path[0].P), A = Across(T);
		for (size_t K = 0; K < Path.size(); ++K)
		{
			T = Unit((K + 1 < Path.size() ? Path[K + 1].P : Path[K].P) - (K > 0 ? Path[K - 1].P : Path[K].P), T);
			A = Unit(A - T * Dot(A, T), Across(T));
			const Vec B = Cross(T, A);
			for (int J = 0; J < Sides; ++J)
			{
				const float Th = 2.0f * Pi * float(J) / float(Sides), Rib = std::fabs(std::sin(0.5f * float(Ribs) * Th));
				Vertex X;
				X.P = Path[K].P + (A * std::cos(Th) + B * std::sin(Th)) * (Path[K].R * (0.80f + 0.20f * std::pow(1.0f - Rib, 0.6f)));
				X.C = Tint * Lerp(1.15f, 0.7f, Rib);
				X.Ao = Lerp(1.0f, 0.55f, Rib);
				X.U = float(J) / float(Sides);
				X.V = float(K) / float(Path.size());
				X.Wrap = 1.0f;
				S.Add(X);
				// Spines on the ribs.
				if (J % 6 == 0 && K > 0 && K + 1 < Path.size())
				{
					const Vec N = A * std::cos(Th) + B * std::sin(Th), P = Path[K].P + N * (Path[K].R * 0.99f);
					for (int Q = 0; Q < 5; ++Q)
					{
						const Vec D = Unit(N + B * R.Range(-0.8f, 0.8f) + T * R.Range(-0.8f, 0.8f) + A * R.Range(-0.5f, 0.5f)), W = Across(D) * 0.0012f;
						Vertex Y;
						Y.N = N;
						Y.C = Srgb(206, 192, 160);
						Y.P = P - W;
						const uint32_t I0 = M.Solid.Add(Y);
						Y.P = P + W;
						const uint32_t I1 = M.Solid.Add(Y);
						Y.P = P + D * R.Range(0.025f, 0.05f);
						const uint32_t I2 = M.Solid.Add(Y);
						M.Solid.Tri(I0, I1, I2);
						M.Solid.Tri(I0, I2, I1);
					}
				}
			}
		}
		const uint32_t O = uint32_t(FV), N = uint32_t(Sides);
		for (uint32_t K = 0; K + 1 < uint32_t(Path.size()); ++K)
		{
			for (uint32_t J = 0; J < N; ++J) { S.Quad(O + K * N + J, O + K * N + (J + 1) % N, O + (K + 1) * N + (J + 1) % N, O + (K + 1) * N + J); }
		}
		S.Smooth(FV, FI);
	}

	inline void Saguaro(Mesh& M, float Height, int Arms, const Rgb& Tint, uint32_t Seed)
	{
		Random R(Seed);
		const auto Column = [&](Vec P, Vec D, float Len, float Rad, float TurnUp)
		{
			std::vector<Ring> Path;
			const int Steps = std::max(10, int(Len / 0.06f));
			for (int K = 0; K <= Steps; ++K)
			{
				const float Q = float(K) / float(Steps), End = (1.0f - Q) * Len / Rad;
				Path.push_back({P, std::max(0.004f, Rad * (End < 1.0f ? std::sqrt(std::max(0.0f, 1.0f - (1.0f - End) * (1.0f - End))) : 1.0f) * (0.9f + 0.1f * std::sin(Pi * Q))), 0});
				D = Unit(D + Vec{0, 0, TurnUp * std::exp(-Q * 5.0f) * 9.0f / float(Steps)});
				P = P + D * (Len / float(Steps));
			}
			if (M.Trunk.empty()) { SetTrunk(M, Path); }
			CactusColumn(M, Path, 14, Tint, R);
		};
		const float Rad = Height * 0.05f;
		Column({0, 0, -0.15f}, {0, 0, 1}, Height + 0.15f, Rad, 0.0f);
		for (int K = 0; K < Arms; ++K)
		{
			const float A = 2.4f * float(K) + R.Range(-0.4f, 0.4f), Z = Height * R.Range(0.35f, 0.6f);
			Column({std::cos(A) * Rad * 0.6f, std::sin(A) * Rad * 0.6f, Z}, Unit({std::cos(A), std::sin(A), 0.05f}), Height * R.Range(0.3f, 0.5f), Rad * 0.68f, 0.75f);
		}
	}

	/**
	 * Dead wood lying on the ground: a trunk along X with its broken ends, stubs of limbs and moss on top.
	 * Rot 0 = freshly fallen, 1 = sunk in and bare.
	 */
	inline void DeadLog(Mesh& M, float Length, float Radius, float Surface, float Rot, int Stubs, uint32_t Seed)
	{
		Random R(Seed);
		const float Lie = Radius * (0.72f - 0.3f * Rot);
		std::vector<Ring> Path;
		const int Rings = 40;
		const float Bend = R.Range(-0.03f, 0.03f) * Length;
		for (int K = 0; K <= Rings; ++K)
		{
			const float Q = float(K) / float(Rings), X = (Q - 0.5f) * Length;
			Path.push_back({{X, Bend * std::sin(Pi * Q), Lie - 0.12f * Radius * Q}, Radius * Lerp(1.0f, 0.62f, Q), 0});
		}
		const Rgb Bark = Lerp(Rgb{0.86f, 0.8f, 0.74f}, Rgb{0.62f, 0.52f, 0.42f}, Rot);
		size_t FV = M.Solid.V.size(), FI = M.Solid.I.size();
		Limb(M.Solid, Path, 40, Surface, Bark);
		// Splintered faces close both ends: rings that step in and out toward the heart.
		for (int End = 0; End < 2; ++End)
		{
			const Ring& Tip = End ? Path.back() : Path.front();
			const float Out = End ? 1.0f : -1.0f;
			std::vector<Ring> Face;
			for (int K = 0; K <= 8; ++K)
			{
				const float Q = float(K) / 8.0f;
				Face.push_back({Tip.P + Vec{Out * Radius * (K == 0 ? 0.0f : R.Range(-0.05f, 0.22f) - 0.5f * Rot * Q), 0, 0}, std::max(0.004f, Tip.R * (1.0f - Q)), 0});
			}
			Limb(M.Solid, Face, 40, Surface, Rgb{1.05f, 0.86f, 0.62f} * (1.0f - 0.45f * Rot), 0.8f);
		}
		for (size_t K = FV; K < M.Solid.V.size(); ++K)
		{
			Vertex& X = M.Solid.V[K];
			const float N = Fbm3(X.P * (1.6f / Radius) * 0.4f, 4, Seed + 3u), Fine = Fbm3({X.P.X * 3.0f, X.P.Y * 22.0f, X.P.Z * 22.0f}, 3, Seed + 4u);
			X.P = X.P + X.N * (Radius * (0.12f * N + 0.05f * Fine));
			const float Moss = Ground::Smooth(0.1f, 0.75f, X.N.Z + 0.7f * N) * (0.45f + 0.4f * Rot);
			X.C = Lerp(X.C * (0.85f + 0.4f * Fine), Rgb{0.42f, 0.6f, 0.2f}, Moss);
			X.Ao = std::min(X.Ao, 0.45f + 0.55f * Saturate(X.P.Z / Radius));
		}
		M.Solid.Smooth(FV, FI);
		for (int K = 0; K < Stubs; ++K)
		{
			const float Q = R.Range(0.2f, 0.95f), Az = R.Range(0.15f, 2.9f), L = Radius * R.Range(1.2f, 4.0f), Thick = Radius * R.Range(0.1f, 0.2f);
			const Vec From{(Q - 0.5f) * Length, 0, Lie}, D = Unit({R.Range(0.2f, 0.7f), std::cos(Az), std::sin(Az)});
			Limb(M.Solid, {{From, Thick, 0}, {From + D * (Radius + 0.45f * L), Thick * 0.8f, 0}, {From + D * (Radius + L) + Vec{0, 0, -0.1f * L}, Thick * 0.3f, 0}}, 10, Surface, Bark, 0.9f);
		}
		// Bracket fungi in the shade of its side.
		for (int K = 0; K < int(5.0f * Rot); ++K)
		{
			const float X = R.Range(-0.4f, 0.4f) * Length, Side = R.Next() < 0.5f ? -1.0f : 1.0f;
			Revolve(M.Leaf, {X, Side * Radius * 0.92f, Lie + Radius * R.Range(-0.1f, 0.4f)}, Unit({0, Side * 0.15f, 1}), {{{0, 0, 0.0f}, 0.02f, 0}, {{0, 0, 0.012f}, 0.055f, 0}, {{0, 0, 0.02f}, 0.05f, 0}, {{0, 0, 0.03f}, 0.004f, 0}}, 20, Srgb(214, 190, 150), Srgb(150, 104, 66), 0, true, 0, 0.12f, Seed + uint32_t(K));
		}
	}

	// ------------------------------------------------------------------------------------------
	// Species (names from the planet archetypes; AVPGPresets.h)
	// ------------------------------------------------------------------------------------------

	/** Raise when any species changes: the setup script bakes the meshes again when it differs. */
	constexpr int Version = 6;

	struct Species
	{
		const char* Name;
		int Forms;
		void (*Build)(Mesh&, uint32_t Seed, int Form);
	};

	inline const std::vector<Species>& Library()
	{
		static const std::vector<Species> List = {
			// Trees
			{"Broadleaf Tree", 3, [](Mesh& M, uint32_t S, int F) { TreeShape T; T.Height = 11.0f + float(F); T.Bark = BarkRidged; T.LeafA = Srgb(58, 82, 32); T.LeafB = Srgb(84, 108, 42); Tree(M, T, S); }},
			{"Lone Oak", 2, [](Mesh& M, uint32_t S, int) { TreeShape T; T.Height = 11.5f; T.Trunk = 0.42f; T.CrownFrom = 0.22f; T.Spread = 0.56f; T.Rise = 1.05f; T.Limbs = 19; T.Boughs = 12; T.Twigs = 11; T.Wander = 0.34f; T.Bark = BarkRidged; T.LeafA = Srgb(54, 74, 30); T.LeafB = Srgb(78, 98, 40); T.Flare = 0.5f; Tree(M, T, S); }},
			{"Canopy Giant", 2, [](Mesh& M, uint32_t S, int) { TreeShape T; T.Height = 24.0f; T.Trunk = 0.6f; T.CrownFrom = 0.58f; T.Spread = 0.30f; T.Rise = 1.0f; T.Limbs = 20; T.Boughs = 12; T.Twigs = 10; T.LeafLen = 0.3f; T.LeafWide = 0.16f; T.Bark = BarkSmooth; T.LeafA = Srgb(40, 72, 30); T.LeafB = Srgb(66, 100, 40); T.Flare = 1.1f; Tree(M, T, S); }},
			{"Birch", 3, [](Mesh& M, uint32_t S, int) { TreeShape T; T.Height = 11.0f; T.Trunk = 0.13f; T.CrownFrom = 0.32f; T.Spread = 0.24f; T.Rise = 0.75f; T.Limbs = 24; T.Boughs = 9; T.Twigs = 9; T.Leaves = 28; T.LeafLen = 0.095f; T.LeafWide = 0.072f; T.Droop = 0.3f; T.Bark = BarkBirch; T.LeafA = Srgb(92, 116, 46); T.LeafB = Srgb(120, 138, 58); T.Flare = 0.2f; Tree(M, T, S); }},
			{"Willow", 2, [](Mesh& M, uint32_t S, int) { TreeShape T; T.Height = 9.0f; T.Trunk = 0.32f; T.CrownFrom = 0.28f; T.Spread = 0.46f; T.Rise = 0.8f; T.Limbs = 16; T.Boughs = 11; T.Twigs = 8; T.Leaves = 54; T.LeafLen = 0.17f; T.LeafWide = 0.032f; T.Droop = 0.9f; T.Bark = BarkRidged; T.LeafA = Srgb(104, 124, 58); T.LeafB = Srgb(130, 146, 74); Tree(M, T, S); }},
			{"Olive Tree", 2, [](Mesh& M, uint32_t S, int) { TreeShape T; T.Height = 5.5f; T.Trunk = 0.24f; T.CrownFrom = 0.25f; T.Spread = 0.48f; T.Limbs = 16; T.Boughs = 11; T.Twigs = 10; T.LeafLen = 0.095f; T.LeafWide = 0.03f; T.Leaves = 36; T.Wander = 0.4f; T.Bark = BarkRidged; T.LeafA = Srgb(98, 108, 72); T.LeafB = Srgb(134, 142, 108); T.Flare = 0.7f; Tree(M, T, S); }},
			{"Acacia", 2, [](Mesh& M, uint32_t S, int) { TreeShape T; T.Height = 8.0f; T.Trunk = 0.22f; T.CrownFrom = 0.42f; T.Spread = 0.62f; T.Rise = 0.95f; T.Flat = 1.0f; T.Limbs = 16; T.Boughs = 12; T.Twigs = 11; T.Leaves = 34; T.LeafLen = 0.12f; T.LeafWide = 0.045f; T.Bark = BarkRidged; T.LeafA = Srgb(78, 96, 42); T.LeafB = Srgb(106, 118, 56); Tree(M, T, S); Umbrella(M, 0.55f * T.Height, 0.38f); }},
			{"Swamp Cypress", 2, [](Mesh& M, uint32_t S, int) { TreeShape T; T.Height = 14.0f; T.Trunk = 0.42f; T.CrownFrom = 0.35f; T.Spread = 0.24f; T.Rise = 1.2f; T.Limbs = 30; T.Boughs = 10; T.Twigs = 8; T.Leaves = 44; T.LeafLen = 0.11f; T.LeafWide = 0.026f; T.Droop = 0.35f; T.Bark = BarkRidged; T.BarkTint = Rgb{1.1f, 1.0f, 0.9f}; T.LeafA = Srgb(78, 104, 48); T.LeafB = Srgb(108, 128, 60); T.Flare = 1.7f; Tree(M, T, S); }},
			{"Conifer", 3, [](Mesh& M, uint32_t S, int F) { Conifer(M, 13.0f + float(F) * 1.5f, 2.9f, 0.35f, 0.060f, Srgb(42, 62, 34), Srgb(74, 96, 48), S); }},
			{"Spruce", 3, [](Mesh& M, uint32_t S, int F) { Conifer(M, 14.0f + float(F) * 1.5f, 2.6f, 0.9f, 0.046f, Srgb(32, 52, 34), Srgb(58, 84, 50), S); }},
			{"Palm", 2, [](Mesh& M, uint32_t S, int F) { Palm(M, 9.0f + 1.5f * float(F), 0.15f, 0.22f, 26, 3.4f, Srgb(74, 102, 40), Srgb(98, 124, 50), S); }},
			{"Beach Palm", 2, [](Mesh& M, uint32_t S, int F) { Palm(M, 8.0f + 1.5f * float(F), 0.14f, 0.5f, 24, 3.4f, Srgb(86, 110, 44), Srgb(110, 130, 56), S); }},
			{"Date Palm", 2, [](Mesh& M, uint32_t S, int F) { Palm(M, 8.5f + float(F), 0.2f, 0.06f, 40, 3.2f, Srgb(84, 104, 62), Srgb(110, 124, 80), S); }},
			{"Balloon Tree", 2, [](Mesh& M, uint32_t S, int)
			{
				// Gas-filled bladders lift bare limbs on a floating island.
				Random R(S);
				TreeShape T; T.Height = 8.0f; T.Trunk = 0.16f; T.CrownFrom = 0.4f; T.Spread = 0.3f; T.Limbs = 9; T.Boughs = 4; T.Twigs = 3; T.Leaves = 14; T.LeafLen = 0.1f; T.LeafWide = 0.04f; T.Bark = BarkSmooth; T.BarkTint = Rgb{0.9f, 1.05f, 1.05f}; T.LeafA = Srgb(70, 128, 104); T.LeafB = Srgb(112, 168, 128);
				Tree(M, T, S);
				for (int K = 0; K < 11; ++K)
				{
					const float A = 2.4f * float(K), Q = std::sqrt(float(K) / 11.0f), Rad = R.Range(0.45f, 0.95f);
					const Vec P{std::cos(A) * 2.2f * Q, std::sin(A) * 2.2f * Q, 6.6f + 2.2f * (1.0f - Q) + R.Range(-0.5f, 0.5f)};
					std::vector<Ring> Bag;
					for (int J = 0; J <= 48; ++J)
					{
						const float Th = Pi * float(J) / 48.0f;
						Bag.push_back({{0, 0, Rad * (1.0f - 1.15f * std::cos(Th))}, std::max(0.004f, Rad * std::sin(Th) * (0.8f + 0.2f * float(J) / 48.0f)), 0.6f});
					}
					const size_t FV = M.Leaf.V.size(), FI = M.Leaf.I.size();
					Revolve(M.Leaf, P, {0, 0, 1}, Bag, 96, Srgb(150, 104, 66), Srgb(206, 160, 112), 0, true, 0.03f, 0.06f, S + uint32_t(K));
					// Taut skin between ribs that meet at both ends, veined and blotched.
					Emboss(M.Leaf, FV, FI, [&](const Vec& X, const Vec& N, Rgb& C)
					{
						const Vec L = (X - P - Vec{0, 0, Rad}) * (1.0f / Rad);
						const float Az = std::atan2(L.Y, L.X), Rib = std::pow(std::fabs(std::cos(4.5f * Az)), 12.0f) * std::sqrt(Saturate(1.0f - N.Z * N.Z));
						const float Vein = 1.0f - Ground::Smooth(0.0f, 0.07f, std::fabs(Fbm3(L * 3.2f, 3, S + 40u))), Blot = Fbm3(L * 2.0f, 4, S + 41u);
						C = Lerp(C * (0.95f + 0.5f * Blot), Srgb(132, 66, 52), 0.55f * Vein + 0.3f * Rib);
						return Rad * (-0.045f * Rib + 0.008f * Vein + 0.02f * Blot);
					});
					Limb(M.Solid, {{{P.X * 0.35f, P.Y * 0.35f, P.Z - 1.6f}, 0.012f, 0.2f}, {P + Vec{0, 0, 0.0f}, 0.016f, 0.6f}}, 6, BarkSmooth, Rgb{0.8f, 0.6f, 0.5f});
				}
			}},
			// Shrubs
			{"Hedge Shrub", 2, [](Mesh& M, uint32_t S, int) { TreeShape T; T.Height = 1.5f; T.Trunk = 0.022f; T.CrownFrom = 0.08f; T.Spread = 0.42f; T.Stems = 6; T.Limbs = 36; T.Boughs = 5; T.Twigs = 4; T.Leaves = 14; T.LeafLen = 0.05f; T.LeafWide = 0.03f; T.Bark = BarkSmooth; T.LeafA = Srgb(58, 82, 34); T.LeafB = Srgb(84, 108, 46); T.Flare = 0; Tree(M, T, S); }},
			{"Maquis Shrub", 2, [](Mesh& M, uint32_t S, int) { TreeShape T; T.Height = 1.4f; T.Trunk = 0.02f; T.CrownFrom = 0.08f; T.Spread = 0.45f; T.Stems = 7; T.Limbs = 35; T.Boughs = 5; T.Twigs = 4; T.Leaves = 16; T.LeafLen = 0.036f; T.LeafWide = 0.014f; T.Bark = BarkSmooth; T.LeafA = Srgb(80, 92, 52); T.LeafB = Srgb(112, 120, 76); T.Flare = 0; Tree(M, T, S); }},
			{"Marsh Shrub", 2, [](Mesh& M, uint32_t S, int) { TreeShape T; T.Height = 1.6f; T.Trunk = 0.018f; T.CrownFrom = 0.15f; T.Spread = 0.3f; T.Stems = 8; T.Limbs = 40; T.Boughs = 4; T.Twigs = 4; T.Leaves = 14; T.LeafLen = 0.055f; T.LeafWide = 0.02f; T.Bark = BarkSmooth; T.LeafA = Srgb(76, 98, 44); T.LeafB = Srgb(104, 122, 58); T.Flare = 0; Tree(M, T, S); }},
			{"Blueberry Shrub", 2, [](Mesh& M, uint32_t S, int) { TreeShape T; T.Height = 0.5f; T.Trunk = 0.006f; T.CrownFrom = 0.1f; T.Spread = 0.5f; T.Stems = 9; T.Limbs = 36; T.Boughs = 4; T.Twigs = 3; T.Leaves = 9; T.LeafLen = 0.024f; T.LeafWide = 0.014f; T.Bark = BarkSmooth; T.LeafA = Srgb(74, 98, 46); T.LeafB = Srgb(132, 74, 50); T.Flare = 0; Tree(M, T, S); }},
			{"Dwarf Birch", 2, [](Mesh& M, uint32_t S, int) { TreeShape T; T.Height = 0.8f; T.Trunk = 0.01f; T.CrownFrom = 0.1f; T.Spread = 0.5f; T.Stems = 8; T.Limbs = 32; T.Boughs = 5; T.Twigs = 3; T.Leaves = 9; T.LeafLen = 0.024f; T.LeafWide = 0.022f; T.Bark = BarkSmooth; T.LeafA = Srgb(118, 110, 46); T.LeafB = Srgb(156, 88, 40); T.Flare = 0; Tree(M, T, S); }},
			{"Dry Shrub", 2, [](Mesh& M, uint32_t S, int) { TreeShape T; T.Height = 1.0f; T.Trunk = 0.014f; T.CrownFrom = 0.06f; T.Spread = 0.55f; T.Stems = 8; T.Limbs = 40; T.Boughs = 6; T.Twigs = 5; T.Leaves = 3; T.LeafLen = 0.022f; T.LeafWide = 0.008f; T.Wander = 0.4f; T.Bark = BarkSmooth; T.LeafA = Srgb(142, 126, 84); T.LeafB = Srgb(166, 150, 104); T.Flare = 0; Tree(M, T, S); }},
			{"Thorn Bush", 2, [](Mesh& M, uint32_t S, int) { TreeShape T; T.Height = 1.5f; T.Trunk = 0.02f; T.CrownFrom = 0.06f; T.Spread = 0.5f; T.Stems = 7; T.Limbs = 42; T.Boughs = 6; T.Twigs = 5; T.Leaves = 7; T.LeafLen = 0.02f; T.LeafWide = 0.009f; T.Wander = 0.5f; T.Bark = BarkSmooth; T.LeafA = Srgb(96, 104, 58); T.LeafB = Srgb(128, 128, 76); T.Flare = 0; Tree(M, T, S); }},
			{"Saltbush", 2, [](Mesh& M, uint32_t S, int) { TreeShape T; T.Height = 0.8f; T.Trunk = 0.012f; T.CrownFrom = 0.06f; T.Spread = 0.6f; T.Stems = 9; T.Limbs = 45; T.Boughs = 5; T.Twigs = 4; T.Leaves = 12; T.LeafLen = 0.024f; T.LeafWide = 0.012f; T.Bark = BarkSmooth; T.LeafA = Srgb(134, 140, 112); T.LeafB = Srgb(164, 166, 142); T.Flare = 0; Tree(M, T, S); }},
			{"Alpine Cushion", 2, [](Mesh& M, uint32_t S, int F) { Cushion(M, 0.42f, 0.2f, 6400, 0.018f, Srgb(68, 88, 44), Srgb(98, 116, 60), 90, F == 0 ? Srgb(214, 120, 160) : Srgb(236, 232, 224), S); }},
			{"Fern", 2, [](Mesh& M, uint32_t S, int) { Fern(M, 0.85f, 15, Srgb(70, 102, 38), Srgb(98, 128, 52), S); }},
			{"Giant Fern", 2, [](Mesh& M, uint32_t S, int) { Fern(M, 1.9f, 18, Srgb(52, 88, 34), Srgb(82, 116, 46), S); }},
			{"Nettle", 3, [](Mesh& M, uint32_t S, int F) { HerbShape H; H.Stems = 16 - 3 * F; H.Radius = 0.36f; H.Stem = Srgb(74, 78, 44); H.LeafA = Srgb(44, 72, 30); H.LeafB = Srgb(68, 98, 38); Herb(M, H, S); }},
			{"Burdock", 2, [](Mesh& M, uint32_t S, int F) { HerbShape H; H.Stems = F == 0 ? 3 : 1; H.Radius = 0.12f; H.MinTall = 0.9f; H.MaxTall = 1.5f; H.Thick = 0.011f; H.Lean = 0.35f; H.Pairs = 6; H.LeafLen = 0.17f; H.LeafWide = 0.11f; H.RootLeaves = 9; H.Heads = 6; H.HeadR = 0.016f; H.Stem = Srgb(98, 84, 58); H.LeafA = Srgb(66, 92, 44); H.LeafB = Srgb(92, 116, 58); H.Head = Srgb(122, 84, 96); Herb(M, H, S); }},
			{"Dry Stalks", 3, [](Mesh& M, uint32_t S, int F) { HerbShape H; H.Stems = 6 + 2 * F; H.Radius = 0.22f; H.MinTall = 0.8f; H.MaxTall = 1.5f; H.Thick = 0.005f; H.Lean = 0.4f; H.Pairs = 3; H.LeafLen = 0.07f; H.LeafWide = 0.02f; H.Heads = 7; H.HeadR = 0.013f; H.Stem = Srgb(146, 122, 84); H.LeafA = Srgb(132, 108, 70); H.LeafB = Srgb(160, 138, 96); H.Head = Srgb(104, 78, 52); Herb(M, H, S); }},
			{"Leaf Litter", 3, [](Mesh& M, uint32_t S, int F) { Litter(M, 0.75f + 0.1f * float(F), 420, Srgb(118, 84, 50), Srgb(150, 114, 66), Srgb(92, 88, 46), S); }},
			// Grasses
			{"Meadow Grass", 3, [](Mesh& M, uint32_t S, int) { Grass(M, {190, 0.48f, 0.2f, 0.5f, 0.0075f, 1.1f, Srgb(62, 72, 34), Srgb(108, 124, 56), Srgb(136, 144, 72), 8, Srgb(168, 152, 100), 0.07f, 0.005f, 5}, S); }},
			{"Tall Grass", 3, [](Mesh& M, uint32_t S, int) { Grass(M, {170, 0.45f, 0.5f, 1.15f, 0.0085f, 0.9f, Srgb(86, 84, 44), Srgb(150, 142, 80), Srgb(178, 160, 98), 16, Srgb(192, 170, 116), 0.14f, 0.008f, 6}, S); }},
			{"Wild Grass", 3, [](Mesh& M, uint32_t S, int F) { Grass(M, {260 - 50 * F, 0.62f, 0.6f, 1.25f, 0.009f, 1.2f, Srgb(66, 78, 38), Srgb(94, 118, 54), Srgb(128, 142, 74), 14, Srgb(166, 150, 104), 0.13f, 0.007f, 6}, S); }},
			{"Forest Grass", 2, [](Mesh& M, uint32_t S, int) { Grass(M, {130, 0.42f, 0.15f, 0.4f, 0.0075f, 1.4f, Srgb(50, 66, 30), Srgb(88, 112, 46), Srgb(112, 132, 60), 0, Rgb{}, 0, 0, 5}, S); }},
			{"Dry Grass", 3, [](Mesh& M, uint32_t S, int) { Grass(M, {130, 0.34f, 0.2f, 0.55f, 0.006f, 1.0f, Srgb(118, 100, 62), Srgb(176, 154, 102), Srgb(196, 174, 122), 8, Srgb(204, 184, 134), 0.08f, 0.005f, 5}, S); }},
			{"Bunch Grass", 2, [](Mesh& M, uint32_t S, int) { Grass(M, {130, 0.14f, 0.3f, 0.6f, 0.0045f, 1.2f, Srgb(104, 94, 56), Srgb(158, 144, 92), Srgb(180, 164, 110), 10, Srgb(196, 178, 128), 0.1f, 0.006f, 5}, S); }},
			{"Tussock Grass", 2, [](Mesh& M, uint32_t S, int) { Grass(M, {170, 0.2f, 0.25f, 0.55f, 0.004f, 1.5f, Srgb(92, 82, 48), Srgb(140, 126, 74), Srgb(166, 148, 92), 6, Srgb(176, 154, 104), 0.06f, 0.005f, 5}, S); }},
			{"Dune Grass", 2, [](Mesh& M, uint32_t S, int) { Grass(M, {120, 0.24f, 0.4f, 0.95f, 0.007f, 1.2f, Srgb(120, 116, 70), Srgb(150, 154, 102), Srgb(176, 172, 122), 8, Srgb(206, 190, 144), 0.16f, 0.009f, 6}, S); }},
			{"Floating Grass", 2, [](Mesh& M, uint32_t S, int) { Grass(M, {100, 0.34f, 0.2f, 0.55f, 0.007f, 1.2f, Srgb(44, 84, 66), Srgb(98, 160, 116), Srgb(136, 190, 140), 10, Srgb(196, 206, 176), 0.06f, 0.008f, 5}, S); }},
			{"Reeds", 2, [](Mesh& M, uint32_t S, int) { Grass(M, {60, 0.34f, 1.1f, 2.1f, 0.016f, 0.5f, Srgb(108, 104, 60), Srgb(126, 138, 72), Srgb(156, 152, 88), 10, Srgb(140, 112, 84), 0.24f, 0.02f, 7}, S); }},
			{"Cattails", 2, [](Mesh& M, uint32_t S, int) { Grass(M, {50, 0.3f, 1.0f, 1.8f, 0.014f, 0.5f, Srgb(92, 100, 54), Srgb(112, 132, 68), Srgb(138, 148, 82), 7, Srgb(92, 58, 34), 0.18f, 0.016f, 7}, S); }},
			{"Jungle Undergrowth", 3, [](Mesh& M, uint32_t S, int F)
			{
				if (F == 0) { Fern(M, 0.6f, 11, Srgb(48, 86, 34), Srgb(76, 112, 44), S); return; }
				Random R(S);
				for (int K = 0; K < 16; ++K)
				{
					const float A = 2.4f * float(K), El = R.Range(0.5f, 1.2f), L = R.Range(0.3f, 0.6f);
					const Vec D{std::cos(A) * std::cos(El), std::sin(A) * std::cos(El), std::sin(El)}, P = D * (L * 0.6f);
					Limb(M.Solid, {{{0, 0, -0.02f}, 0.005f, 0}, {P, 0.003f, 0.5f}}, 4, BarkSmooth, Rgb{0.5f, 0.65f, 0.3f});
					Leaf(M.Leaf, P, Unit(D + Vec{0, 0, -0.5f}), {0, 0, 1}, L, L * (F == 1 ? 0.55f : 0.32f), Lerp(Srgb(40, 78, 32), Srgb(72, 112, 44), R.Next()), 0.85f, {0, 0, 1}, 0.8f, 0.3f);
				}
			}},
			{"Moss Carpet", 2, [](Mesh& M, uint32_t S, int) { Cushion(M, 0.4f, 0.09f, 7000, 0.014f, Srgb(54, 72, 26), Srgb(104, 122, 48), 0, Rgb{}, S); }},
			// Flowers
			{"Wildflowers", 4, [](Mesh& M, uint32_t S, int F)
			{
				const Rgb Petal[4] = {Srgb(222, 214, 200), Srgb(206, 160, 44), Srgb(112, 84, 170), Srgb(188, 52, 44)};
				Grass(M, {36, 0.22f, 0.12f, 0.3f, 0.005f, 1.2f, Srgb(56, 70, 32), Srgb(96, 116, 50), Srgb(120, 136, 64), 0, Rgb{}, 0, 0, 5}, S);
				Random R(S + 1u);
				for (int K = 0; K < 11; ++K)
				{
					const float A = 2.4f * float(K), Q = 0.24f * std::sqrt(float(K) / 11.0f);
					Bloom(M, {std::cos(A) * Q, std::sin(A) * Q, 0}, R.Range(0.22f, 0.42f), F == 3 ? 5 : 11, 0.022f, F == 3 ? 0.024f : 0.008f, Petal[F], F == 3 ? Srgb(40, 32, 30) : Srgb(190, 138, 36), Srgb(80, 102, 44), R);
				}
			}},
			{"Orchid Vine", 2, [](Mesh& M, uint32_t S, int F)
			{
				Random R(S);
				for (int K = 0; K < 7; ++K)
				{
					const float A = 2.4f * float(K);
					const Vec P{0.18f * std::cos(A), 0.18f * std::sin(A), 0};
					for (int J = 0; J < 4; ++J) { Leaf(M.Leaf, P, {std::cos(A + float(J) * 1.6f), std::sin(A + float(J) * 1.6f), 0.7f}, {0, 0, 1}, 0.22f, 0.06f, Srgb(56, 92, 40), 0.7f, {0, 0, 1}, 0.5f, 0.35f); }
					Bloom(M, P, R.Range(0.3f, 0.55f), 5, 0.045f, 0.034f, F == 0 ? Srgb(196, 96, 160) : Srgb(226, 206, 214), Srgb(204, 156, 60), Srgb(76, 104, 48), R);
				}
			}},
			// Fungi
			{"Giant Fungus", 2, [](Mesh& M, uint32_t S, int) { Mushroom(M, {0, 0, 0}, 2.6f, 1.3f, Srgb(204, 190, 164), Srgb(176, 120, 84), Srgb(128, 70, 48), 0.0f, S); Mushroom(M, {1.0f, 0.4f, 0}, 1.2f, 0.55f, Srgb(204, 190, 164), Srgb(180, 126, 90), Srgb(136, 78, 54), 0.0f, S + 9u); }},
			{"Glowcap", 2, [](Mesh& M, uint32_t S, int) { Random R(S); for (int K = 0; K < 6; ++K) { const float A = 2.4f * float(K), Q = 0.34f * std::sqrt(float(K) / 6.0f), T = R.Range(0.25f, 0.7f); Mushroom(M, {std::cos(A) * Q, std::sin(A) * Q, 0}, T, T * 0.32f, Srgb(150, 190, 180), Srgb(80, 190, 170), Srgb(46, 116, 124), 1.0f, S + uint32_t(K)); } }},
			{"Spore Puff", 2, [](Mesh& M, uint32_t S, int)
			{
				Random R(S);
				for (int K = 0; K < 5; ++K)
				{
					const float A = 2.4f * float(K), Q = 0.3f * std::sqrt(float(K) / 5.0f), Rad = R.Range(0.09f, 0.2f);
					std::vector<Ring> Bag;
					for (int J = 0; J <= 56; ++J) { const float Th = Pi * float(J) / 56.0f; Bag.push_back({{0, 0, Rad * (0.75f - std::cos(Th))}, std::max(0.002f, Rad * std::sin(Th)), 0}); }
					Bag.push_back({{0, 0, Rad * 1.6f}, Rad * 0.12f, 0});
					const Vec P{std::cos(A) * Q, std::sin(A) * Q, 0};
					const size_t FV = M.Leaf.V.size(), FI = M.Leaf.I.size();
					Revolve(M.Leaf, P, {0, 0, 1}, Bag, 120, Srgb(128, 100, 68), Srgb(196, 178, 140), 0, true, 0.0f, 0.12f, S + uint32_t(K));
					// Warty skin that cracks into plates as it dries, darkest round the vent.
					Emboss(M.Leaf, FV, FI, [&](const Vec& X, const Vec& N, Rgb& C)
					{
						const Vec L = (X - P) * (1.0f / Rad);
						const float Lump = Fbm3(L * 1.8f, 4, S + 50u), Wart = Ground::Smooth(0.0f, 0.4f, Fbm3(L * 11.0f, 2, S + 51u)), Crack = 1.0f - Ground::Smooth(0.0f, 0.09f, std::fabs(Fbm3(L * 4.0f, 3, S + 52u)));
						C = C * (0.85f + 0.4f * Lump + 0.25f * Wart) * (1.0f - 0.5f * Crack) * (1.0f - 0.7f * Ground::Smooth(0.94f, 1.0f, N.Z));
						return Rad * (0.09f * Lump + 0.035f * Wart - 0.03f * Crack);
					});
				}
			}},
			{"Forest Mushroom", 3, [](Mesh& M, uint32_t S, int F)
			{
				// Fly agaric, penny bun and honey fungus: a loose group on the moss.
				const Rgb Top[3] = {Srgb(176, 34, 20), Srgb(122, 76, 42), Srgb(188, 138, 66)}, Rim[3] = {Srgb(200, 78, 40), Srgb(150, 104, 62), Srgb(206, 168, 102)};
				const Rgb Stem = Srgb(224, 212, 188);
				Random R(S);
				const int Num = F == 2 ? 7 : 4;
				for (int K = 0; K < Num; ++K)
				{
					const float A = 2.4f * float(K) + R.Next(), Q = (F == 2 ? 0.07f : 0.13f) * std::sqrt(float(K)), T = (F == 2 ? 0.09f : 0.14f) * R.Range(0.6f, 1.0f);
					Mushroom(M, {std::cos(A) * Q, std::sin(A) * Q, 0.035f}, T, T * (F == 1 ? 0.5f : 0.42f), Stem, Rim[F], Top[F], 0.0f, S + uint32_t(K) * 17u, F == 0 ? 1.0f : 0.0f);
				}
			}},
			// Dead wood
			{"Fallen Log", 3, [](Mesh& M, uint32_t S, int F) { DeadLog(M, 5.4f - 0.7f * float(F), 0.24f + 0.03f * float(F), BarkRidged, 0.15f + 0.4f * float(F), 6 - 2 * F, S); }},
			{"Fallen Branch", 3, [](Mesh& M, uint32_t S, int F)
			{
				Random R(S);
				const float L = 1.7f - 0.25f * float(F);
				std::vector<Ring> Spine;
				for (int K = 0; K <= 12; ++K) { const float Q = float(K) / 12.0f; Spine.push_back({{(Q - 0.5f) * L, 0.09f * L * std::sin(4.0f * Q + float(F)), 0.024f + 0.03f * std::sin(5.0f * Q)}, 0.026f * (1.0f - 0.75f * Q), 0}); }
				Limb(M.Solid, Spine, 12, BarkRidged, Rgb{0.8f, 0.72f, 0.62f});
				for (int K = 0; K < 9; ++K)
				{
					const Ring& B = Spine[size_t(2 + K)];
					const float Side = K % 2 ? 1.0f : -1.0f, T = L * R.Range(0.12f, 0.32f);
					const Vec D = Unit({0.8f, Side * R.Range(0.6f, 1.1f), R.Range(-0.05f, 0.35f)});
					const Vec Mid = B.P + D * (0.5f * T), Tip = Mid + Unit(D + Vec{0.3f, 0, -0.35f}) * (0.5f * T);
					Limb(M.Solid, {{B.P, B.R * 0.6f, 0}, {Mid, B.R * 0.42f, 0}, {{Tip.X, Tip.Y, std::max(0.008f, Tip.Z)}, 0.002f, 0}}, 7, BarkRidged, Rgb{0.76f, 0.68f, 0.58f});
				}
			}},
			{"Tree Stump", 3, [](Mesh& M, uint32_t S, int F)
			{
				Random R(S);
				const float H = 0.55f + 0.12f * float(F), W = 0.24f + 0.03f * float(F);
				std::vector<Ring> P;
				for (int K = 0; K <= 24; ++K) { const float Q = float(K) / 24.0f; P.push_back({{0, 0, -0.12f + (H + 0.12f) * Q}, W * (1.0f - 0.12f * Q), 0}); }
				const size_t FV = M.Solid.V.size(), FI = M.Solid.I.size();
				Limb(M.Solid, P, 64, BarkRidged, Rgb{0.78f, 0.7f, 0.62f}, 1.0f, 0.8f, R.Range(0.0f, 6.0f));
				// The top: weathered wood, torn where the trunk gave way.
				std::vector<Ring> Cut;
				for (int K = 0; K <= 10; ++K) { const float Q = float(K) / 10.0f; Cut.push_back({{0, 0, H + (K == 0 ? 0.0f : R.Range(-0.03f, 0.05f) * (1.0f + float(F)) - 0.05f * float(F) * Q)}, std::max(0.004f, W * 0.88f * (1.0f - Q)), 0}); }
				Limb(M.Solid, Cut, 64, BarkSmooth, Rgb{0.98f, 0.8f, 0.58f}, 0.9f);
				for (size_t K = FV; K < M.Solid.V.size(); ++K)
				{
					Vertex& X = M.Solid.V[K];
					const float N = Fbm3({X.P.X * 5.0f, X.P.Y * 5.0f, X.P.Z * 2.0f}, 4, S + 3u), Fine = Fbm3({X.P.X * 30.0f, X.P.Y * 30.0f, X.P.Z * 4.0f}, 3, S + 4u);
					X.P = X.P + X.N * (W * (0.13f * N + 0.05f * Fine));
					X.C = Lerp(X.C * (0.85f + 0.4f * Fine), Rgb{0.42f, 0.6f, 0.2f}, Ground::Smooth(0.0f, 0.5f, N + 0.25f + 0.5f * X.N.Z) * 0.6f);
					X.Ao = std::min(X.Ao, 0.5f + 0.5f * Saturate(X.P.Z / 0.25f));
				}
				M.Solid.Smooth(FV, FI);
			}},
			// Cacti
			{"Saguaro", 3, [](Mesh& M, uint32_t S, int F) { Saguaro(M, 4.5f + 0.6f * float(F), F + 1, Srgb(92, 112, 70), S); }},
			// Stone. Surfaces are terrain material ids, so a boulder matches the ground it broke from.
			{"Mossy Boulder", 4, [](Mesh& M, uint32_t S, int) { RockShape R; R.Surface = 2; R.Sharp = 0.6f; R.Moss = 0.75f; Boulder(M, R, S); }},
			{"Sea Boulder", 3, [](Mesh& M, uint32_t S, int) { RockShape R; R.Surface = 2; R.Sharp = 0.45f; R.Rough = 0.08f; R.Moss = 0.45f; R.Tint = Rgb{0.8f, 0.86f, 0.8f}; Boulder(M, R, S); }},
			{"Lichen Boulder", 4, [](Mesh& M, uint32_t S, int) { RockShape R; R.Surface = 22; R.Sharp = 0.65f; Boulder(M, R, S); }},
			{"Limestone Boulder", 4, [](Mesh& M, uint32_t S, int) { RockShape R; R.Surface = 13; R.Sharp = 0.7f; R.Beds = 0.10f; Boulder(M, R, S); }},
			{"Desert Boulder", 4, [](Mesh& M, uint32_t S, int) { RockShape R; R.Surface = 12; R.Sharp = 0.55f; R.Beds = 0.09f; Boulder(M, R, S); }},
			{"Wind-carved Boulder", 3, [](Mesh& M, uint32_t S, int) { RockShape R; R.Surface = 12; R.Half = {0.95f, 0.8f, 1.05f}; R.Sharp = 0.35f; R.Beds = 0.13f; R.Undercut = 0.42f; Boulder(M, R, S); }},
			{"Basalt Boulder", 4, [](Mesh& M, uint32_t S, int) { RockShape R; R.Surface = 7; R.Sharp = 0.9f; Boulder(M, R, S); }},
			{"Lava Boulder", 4, [](Mesh& M, uint32_t S, int) { RockShape R; R.Surface = 7; R.Sharp = 0.8f; R.Rough = 0.11f; Boulder(M, R, S); }},
			{"Volcanic Bomb", 3, [](Mesh& M, uint32_t S, int) { RockShape R; R.Surface = 7; R.Half = {1.05f, 0.55f, 0.5f}; R.Sharp = 0.2f; R.Rough = 0.08f; R.Tint = Rgb{1.05f, 0.95f, 0.9f}; Boulder(M, R, S); }},
			{"Pumice Block", 3, [](Mesh& M, uint32_t S, int) { RockShape R; R.Surface = 25; R.Sharp = 0.5f; R.Rough = 0.08f; Boulder(M, R, S); }},
			{"Ejecta Boulder", 4, [](Mesh& M, uint32_t S, int) { RockShape R; R.Surface = 22; R.Sharp = 0.95f; R.Planes = 20; R.Moss = 0.35f; R.MossSurface = 8; R.Tint = Rgb{0.8f, 0.82f, 0.84f}; Boulder(M, R, S); }},
			{"Ice Boulder", 3, [](Mesh& M, uint32_t S, int) { RockShape R; R.Surface = 6; R.Sharp = 0.9f; R.Rough = 0.03f; R.Moss = 0.7f; R.MossSurface = 5; Boulder(M, R, S); }},
			{"Lava Spatter Cone", 2, [](Mesh& M, uint32_t S, int)
			{
				Random R(S);
				Revolve(M.Solid, {0, 0, -0.2f}, {0, 0, 1}, {{{0, 0, 0}, 1.7f, 0}, {{0, 0, 0.5f}, 1.2f, 0}, {{0, 0, 1.2f}, 0.75f, 0}, {{0, 0, 1.7f}, 0.52f, 0}, {{0, 0, 1.75f}, 0.38f, 0}, {{0, 0, 1.2f}, 0.24f, 0}, {{0, 0, 0.6f}, 0.02f, 0}}, 72, {1, 1, 1}, Rgb{1.1f, 0.8f, 0.7f}, 7, false, 0, 0.3f, S);
				for (int K = 0; K < 46; ++K)
				{
					const float Q = R.Next(), A = R.Next() * 2.0f * Pi, Rad = Lerp(1.38f, 0.42f, std::pow(Q, 0.7f));
					Mesh B;
					RockShape Bl; Bl.Surface = 7; Bl.Half = {R.Range(0.2f, 0.36f), R.Range(0.2f, 0.36f), R.Range(0.17f, 0.3f)}; Bl.Sharp = 0.1f; Bl.Rough = 0.07f; Bl.Cuts = 18;
					Boulder(B, Bl, S + uint32_t(K) * 13u);
					const uint32_t O = uint32_t(M.Solid.V.size());
					for (Vertex V : B.Solid.V) { V.P = V.P + Vec{std::cos(A) * Rad, std::sin(A) * Rad, 1.5f * Q - 0.24f}; V.Ao = 0.9f; M.Solid.Add(V); }
					for (uint32_t I : B.Solid.I) { M.Solid.I.push_back(O + I); }
				}
			}},
			{"Fumarole Chimney", 3, [](Mesh& M, uint32_t S, int)
			{
				Random R(S);
				for (int K = 0; K < 3; ++K)
				{
					const float H = K == 0 ? 2.2f : R.Range(0.8f, 1.5f), W = 0.32f * std::sqrt(H / 2.2f), A = 2.1f * float(K);
					std::vector<Ring> P;
					for (int J = 0; J <= 40; ++J)
					{
						const float Q = float(J) / 40.0f;
						P.push_back({{0, 0, H * Q}, W * (1.7f - 1.1f * std::pow(Q, 0.6f)) * (1.0f + 0.16f * std::sin(Q * 31.0f) * R.Range(0.5f, 1.0f)), 0});
					}
					P.push_back({{0, 0, H * 0.97f}, W * 0.35f, 0});
					P.push_back({{0, 0, H * 0.7f}, 0.02f, 0});
					Revolve(M.Solid, {K == 0 ? 0.0f : std::cos(A) * 0.6f, K == 0 ? 0.0f : std::sin(A) * 0.6f, -0.2f}, Unit({R.Range(-0.1f, 0.1f), R.Range(-0.1f, 0.1f), 1}), P, 36, Rgb{0.95f, 0.9f, 0.7f}, Rgb{1.0f, 0.92f, 0.5f}, 25, false, 0, 0.35f, S + uint32_t(K));
				}
			}},
			// Crystals
			{"Crystal Cluster", 3, [](Mesh& M, uint32_t S, int) { Crystals(M, 16, 1.7f, 0.17f, 6, 0.9f, Srgb(142, 104, 196), S); }},
			{"Sulphur Crystal", 3, [](Mesh& M, uint32_t S, int) { Crystals(M, 26, 0.6f, 0.09f, 4, 1.4f, Srgb(206, 176, 44), S); }},
			{"Ice Shard", 3, [](Mesh& M, uint32_t S, int) { Crystals(M, 12, 1.9f, 0.2f, 5, 0.8f, Srgb(172, 206, 224), S); }},
			{"Penitente Spike", 3, [](Mesh& M, uint32_t S, int)
			{
				Random R(S);
				for (int K = 0; K < 5; ++K)
				{
					RockShape B; B.Surface = 5; B.Half = {R.Range(0.28f, 0.45f), 0.11f, R.Range(0.7f, 1.4f)}; B.Sharp = 0.2f; B.Rough = 0.05f; B.Cuts = 32;
					Mesh Bl;
					Boulder(Bl, B, S + uint32_t(K) * 7u);
					const uint32_t O = uint32_t(M.Solid.V.size());
					const Vec At{R.Range(-0.3f, 0.3f), 0.26f * (float(K) - 2.0f), 0};
					for (Vertex V : Bl.Solid.V)
					{
						const float T = 1.0f - 0.8f * Saturate(V.P.Z / (1.5f * B.Half.Z)); // blades taper to a point
						V.P = Vec{V.P.X * T + 0.25f * V.P.Z, V.P.Y * T, V.P.Z} + At;
						M.Solid.Add(V);
					}
					for (uint32_t I : Bl.Solid.I) { M.Solid.I.push_back(O + I); }
				}
			}},
		};
		return List;
	}

	inline int FindSpecies(const char* Name)
	{
		const std::vector<Species>& L = Library();
		for (size_t K = 0; K < L.size(); ++K)
		{
			if (std::strcmp(L[K].Name, Name) == 0) { return int(K); }
		}
		return -1;
	}

	inline Mesh Grow(int Index, int Form)
	{
		Mesh M;
		const Species& S = Library()[size_t(Index)];
		uint32_t Seed = 2166136261u;
		for (const char* C = S.Name; *C; ++C) { Seed = (Seed ^ uint32_t(*C)) * 16777619u; }
		S.Build(M, (Seed & 0xffffffu) + uint32_t(Form) * 1009u, Form);
		M.Solid.Clean();
		M.Leaf.Clean();
		return M;
	}

	// ------------------------------------------------------------------------------------------
	// Collision
	// ------------------------------------------------------------------------------------------

	/** Points of a hull round a stone or crystal: the farthest vertex along each of Num directions. */
	inline std::vector<Vec> HullPoints(const Part& Stone, int Num = 40)
	{
		std::vector<Vec> Out;
		for (int K = 0; K < Num && !Stone.V.empty(); ++K)
		{
			const float Z = 1.0f - 2.0f * (float(K) + 0.5f) / float(Num), C = std::sqrt(1.0f - Z * Z), A = 2.399963f * float(K);
			const Vec D{C * std::cos(A), C * std::sin(A), Z};
			Vec Best = Stone.V[0].P;
			for (const Vertex& V : Stone.V)
			{
				if (Dot(V.P, D) > Dot(Best, D)) { Best = V.P; }
			}
			bool bNew = true;
			for (const Vec& P : Out) { bNew = bNew && Length(P - Best) > 1e-4f; }
			if (bNew) { Out.push_back(Best); }
		}
		return Out;
	}
}
