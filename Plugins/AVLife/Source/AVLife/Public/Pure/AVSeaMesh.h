// Copyright AetherVoxel. All rights reserved.
//
// AVSeaMesh.h — the mesh container and shape primitives sea-life models are built from.
//
// Plain C++17, no Unreal types: the same generators run in the game (converted to UStaticMesh once,
// at first use) and in Plugins/AVLife/Tests, which checks them and renders previews.
//
// Conventions
//   * Metres. +X is forward (the head), +Y is left/right, +Z is up. Triangles are counter-clockwise
//     seen from outside, in a right-handed frame (the Unreal side flips the winding).
//   * Animals have body length 1 and are scaled per instance. Corals and plants are real size and
//     stand on z = 0.
//   * Colour is linear albedo. Alpha says what the surface is: 0 skin/coral, 0.5 fin membrane or
//     leaf (light shines through), 1 eye (glossy).
//   * Flex is 0 where the shape is rigid or rooted and grows to 1 where it bends the most: fins and
//     tentacles, coral tips, kelp blades. The material turns it into motion.

#pragma once

#include "Pure/AVHash.h"
#include "Pure/AVMath.h"

#include <cmath>
#include <cstdint>
#include <vector>

namespace AV::Life
{
	struct Vec3
	{
		float X = 0.0f, Y = 0.0f, Z = 0.0f;
		constexpr Vec3() = default;
		constexpr Vec3(float InX, float InY, float InZ) : X(InX), Y(InY), Z(InZ) {}
		constexpr Vec3 operator+(const Vec3& O) const { return {X + O.X, Y + O.Y, Z + O.Z}; }
		constexpr Vec3 operator-(const Vec3& O) const { return {X - O.X, Y - O.Y, Z - O.Z}; }
		constexpr Vec3 operator*(float S) const { return {X * S, Y * S, Z * S}; }
		constexpr Vec3 operator-() const { return {-X, -Y, -Z}; }
		Vec3& operator+=(const Vec3& O) { X += O.X; Y += O.Y; Z += O.Z; return *this; }
		float Length() const { return std::sqrt(X * X + Y * Y + Z * Z); }
		constexpr float LengthSquared() const { return X * X + Y * Y + Z * Z; }
		Vec3 Normalized(const Vec3& Fallback = {0.0f, 0.0f, 1.0f}) const
		{
			const float L = Length();
			return L > 1e-9f ? Vec3{X / L, Y / L, Z / L} : Fallback;
		}
	};
	constexpr float Dot(const Vec3& A, const Vec3& B) { return A.X * B.X + A.Y * B.Y + A.Z * B.Z; }
	constexpr Vec3 Cross(const Vec3& A, const Vec3& B) { return {A.Y * B.Z - A.Z * B.Y, A.Z * B.X - A.X * B.Z, A.X * B.Y - A.Y * B.X}; }
	constexpr float Lerp(float A, float B, float T) { return A + (B - A) * T; }
	constexpr Vec3 Lerp(const Vec3& A, const Vec3& B, float T) { return A + (B - A) * T; }
	constexpr float Clamp(float V, float Lo, float Hi) { return V < Lo ? Lo : (V > Hi ? Hi : V); }
	constexpr float Saturate(float V) { return Clamp(V, 0.0f, 1.0f); }
	constexpr float Smooth(float E0, float E1, float V)
	{
		const float T = Saturate((V - E0) / (E1 - E0));
		return T * T * (3.0f - 2.0f * T);
	}
	constexpr float PiF = 3.14159265f;

	/** Small deterministic generator (SplitMix64), one stream per mesh or animal. */
	struct Rng
	{
		uint64_t State = 1;
		explicit constexpr Rng(uint64_t Seed = 1) : State(Seed) {}
		uint64_t Next()
		{
			State += 0x9E3779B97F4A7C15ull;
			return Mix64(State);
		}
		float Unit() { return static_cast<float>(Next() >> 40) * (1.0f / 16777216.0f); }
		float Range(float A, float B) { return A + (B - A) * Unit(); }
		float Signed() { return Unit() * 2.0f - 1.0f; }
		int32_t Int(int32_t A, int32_t B) { return A + static_cast<int32_t>(Next() % static_cast<uint64_t>(B - A + 1)); }
	};

	/** Smooth value noise in [-1, 1], for shape relief and skin patterns. */
	inline float ValueNoise(const Vec3& P, uint32_t Seed)
	{
		const float Fx = std::floor(P.X), Fy = std::floor(P.Y), Fz = std::floor(P.Z);
		const float Tx = P.X - Fx, Ty = P.Y - Fy, Tz = P.Z - Fz;
		const float Ux = Tx * Tx * (3.0f - 2.0f * Tx), Uy = Ty * Ty * (3.0f - 2.0f * Ty), Uz = Tz * Tz * (3.0f - 2.0f * Tz);
		const int64_t X = static_cast<int64_t>(Fx), Y = static_cast<int64_t>(Fy), Z = static_cast<int64_t>(Fz);
		float V[2][2][2];
		for (int64_t K = 0; K < 2; ++K)
			for (int64_t J = 0; J < 2; ++J)
				for (int64_t I = 0; I < 2; ++I)
				{
					uint64_t H = Seed;
					H ^= static_cast<uint64_t>(X + I) * 0x9E3779B185EBCA87ull;
					H ^= static_cast<uint64_t>(Y + J) * 0xC2B2AE3D27D4EB4Full;
					H ^= static_cast<uint64_t>(Z + K) * 0x165667B19E3779F9ull;
					V[K][J][I] = static_cast<float>(Mix64(H) >> 40) * (2.0f / 16777216.0f) - 1.0f;
				}
		auto Plane = [&](int K) { return Lerp(Lerp(V[K][0][0], V[K][0][1], Ux), Lerp(V[K][1][0], V[K][1][1], Ux), Uy); };
		return Lerp(Plane(0), Plane(1), Uz);
	}

	struct Vertex
	{
		Vec3 P;
		Vec3 N{0.0f, 0.0f, 1.0f};
		Vec3 Colour{0.5f, 0.5f, 0.5f};
		float Alpha = 0.0f; // surface kind, see above
		float U = 0.0f, V = 0.0f;
		float Flex = 0.0f;
	};

	struct Mesh
	{
		std::vector<Vertex> Vertices;
		std::vector<uint32_t> Indices;

		size_t Triangles() const { return Indices.size() / 3; }
		uint32_t Add(const Vertex& V)
		{
			Vertices.push_back(V);
			return static_cast<uint32_t>(Vertices.size() - 1);
		}
		void Tri(uint32_t A, uint32_t B, uint32_t C)
		{
			Indices.push_back(A);
			Indices.push_back(B);
			Indices.push_back(C);
		}
		/** Counter-clockwise quad A-B-C-D. */
		void Quad(uint32_t A, uint32_t B, uint32_t C, uint32_t D)
		{
			Tri(A, B, C);
			Tri(A, C, D);
		}
		/** Area-weighted normals of the vertices from First on (shared vertices are smoothed). */
		void SmoothNormals(size_t FirstVertex, size_t FirstIndex)
		{
			for (size_t I = FirstVertex; I < Vertices.size(); ++I)
			{
				Vertices[I].N = {};
			}
			for (size_t I = FirstIndex; I + 2 < Indices.size(); I += 3)
			{
				Vertex& A = Vertices[Indices[I]];
				Vertex& B = Vertices[Indices[I + 1]];
				Vertex& C = Vertices[Indices[I + 2]];
				const Vec3 N = Cross(B.P - A.P, C.P - A.P);
				A.N += N;
				B.N += N;
				C.N += N;
			}
			for (size_t I = FirstVertex; I < Vertices.size(); ++I)
			{
				Vertices[I].N = Vertices[I].N.Normalized();
			}
		}
		/** Drop triangles with no area (poles, collapsed tips) and vertices nothing uses any more. */
		void Clean()
		{
			std::vector<uint32_t> Kept;
			Kept.reserve(Indices.size());
			for (size_t I = 0; I + 2 < Indices.size(); I += 3)
			{
				const Vec3& A = Vertices[Indices[I]].P;
				const Vec3 N = Cross(Vertices[Indices[I + 1]].P - A, Vertices[Indices[I + 2]].P - A);
				if (N.LengthSquared() > 1e-18f)
				{
					Kept.insert(Kept.end(), {Indices[I], Indices[I + 1], Indices[I + 2]});
				}
			}
			std::vector<uint32_t> Remap(Vertices.size(), 0xFFFFFFFFu);
			std::vector<Vertex> Used;
			Used.reserve(Vertices.size());
			for (uint32_t& I : Kept)
			{
				if (Remap[I] == 0xFFFFFFFFu)
				{
					Remap[I] = static_cast<uint32_t>(Used.size());
					Used.push_back(Vertices[I]);
				}
				I = Remap[I];
			}
			Indices.swap(Kept);
			Vertices.swap(Used);
		}
		void Bounds(Vec3& Lo, Vec3& Hi) const
		{
			Lo = {1e9f, 1e9f, 1e9f};
			Hi = {-1e9f, -1e9f, -1e9f};
			for (const Vertex& V : Vertices)
			{
				Lo = {std::fmin(Lo.X, V.P.X), std::fmin(Lo.Y, V.P.Y), std::fmin(Lo.Z, V.P.Z)};
				Hi = {std::fmax(Hi.X, V.P.X), std::fmax(Hi.Y, V.P.Y), std::fmax(Hi.Z, V.P.Z)};
			}
		}
	};

	/** One cross-section of a tube. */
	struct TubePoint
	{
		Vec3 P;
		float R = 0.1f;
		Vec3 Colour{0.5f, 0.5f, 0.5f};
		float Flex = 0.0f;
	};

	/**
	 * Tube along a polyline with a parallel-transported frame (no twisting), closed at the end by a
	 * rounded cap. Flatten < 1 squashes it across Side (fans, blades).
	 */
	inline void AddTube(Mesh& M, const std::vector<TubePoint>& Path, int32_t Sides, float Alpha = 0.0f, bool bCap = true,
		const Vec3& FlatNormal = {}, float Flatten = 1.0f)
	{
		if (Path.size() < 2 || Sides < 3)
		{
			return;
		}
		const size_t FirstV = M.Vertices.size(), FirstI = M.Indices.size();
		Vec3 T = (Path[1].P - Path[0].P).Normalized();
		Vec3 A = FlatNormal.LengthSquared() > 0.0f ? FlatNormal : (std::fabs(T.Z) < 0.9f ? Vec3{0.0f, 0.0f, 1.0f} : Vec3{1.0f, 0.0f, 0.0f});
		float Along = 0.0f;
		std::vector<TubePoint> Pts = Path;
		if (bCap)
		{
			// Two shrinking rings make a rounded tip instead of a flat or needle end.
			const TubePoint E = Path.back();
			const Vec3 D = (E.P - Path[Path.size() - 2].P).Normalized();
			TubePoint C1 = E, C2 = E;
			C1.P = E.P + D * (E.R * 0.7f);
			C1.R = E.R * 0.7f;
			C2.P = E.P + D * E.R;
			C2.R = E.R * 0.02f;
			Pts.push_back(C1);
			Pts.push_back(C2);
		}
		for (size_t I = 0; I < Pts.size(); ++I)
		{
			const Vec3 Dir = (I + 1 < Pts.size() ? Pts[I + 1].P - (I > 0 ? Pts[I - 1].P : Pts[I].P) : Pts[I].P - Pts[I - 1].P).Normalized(T);
			T = Dir;
			A = (A - T * Dot(A, T)).Normalized({1.0f, 0.0f, 0.0f});
			const Vec3 B = Cross(T, A);
			if (I > 0)
			{
				Along += (Pts[I].P - Pts[I - 1].P).Length();
			}
			for (int32_t S = 0; S < Sides; ++S)
			{
				const float Th = 2.0f * PiF * static_cast<float>(S) / static_cast<float>(Sides);
				Vertex V;
				V.P = Pts[I].P + (A * (std::cos(Th) * Flatten) + B * std::sin(Th)) * Pts[I].R;
				V.Colour = Pts[I].Colour;
				V.Alpha = Alpha;
				V.U = static_cast<float>(S) / static_cast<float>(Sides);
				V.V = Along;
				V.Flex = Pts[I].Flex;
				M.Add(V);
			}
		}
		const uint32_t Base = static_cast<uint32_t>(FirstV), N = static_cast<uint32_t>(Sides);
		for (uint32_t I = 0; I + 1 < static_cast<uint32_t>(Pts.size()); ++I)
		{
			for (uint32_t S = 0; S < N; ++S)
			{
				const uint32_t S1 = (S + 1) % N;
				M.Quad(Base + I * N + S, Base + I * N + S1, Base + (I + 1) * N + S1, Base + (I + 1) * N + S);
			}
		}
		M.SmoothNormals(FirstV, FirstI);
	}

	/** Ellipsoid (eyes, floats, shells). Axes are half-extents along X, Y, Z. */
	inline void AddEllipsoid(Mesh& M, const Vec3& C, const Vec3& Half, int32_t Rings, int32_t Sides, const Vec3& Colour, float Alpha, float Flex = 0.0f)
	{
		const size_t FirstV = M.Vertices.size(), FirstI = M.Indices.size();
		for (int32_t R = 0; R <= Rings; ++R)
		{
			const float Ph = PiF * static_cast<float>(R) / static_cast<float>(Rings);
			for (int32_t S = 0; S < Sides; ++S)
			{
				const float Th = 2.0f * PiF * static_cast<float>(S) / static_cast<float>(Sides);
				Vertex V;
				V.P = C + Vec3{Half.X * std::sin(Ph) * std::cos(Th), Half.Y * std::sin(Ph) * std::sin(Th), Half.Z * std::cos(Ph)};
				V.Colour = Colour;
				V.Alpha = Alpha;
				V.Flex = Flex;
				V.U = static_cast<float>(S) / static_cast<float>(Sides);
				V.V = static_cast<float>(R) / static_cast<float>(Rings);
				M.Add(V);
			}
		}
		const uint32_t Base = static_cast<uint32_t>(FirstV), N = static_cast<uint32_t>(Sides);
		for (uint32_t R = 0; R < static_cast<uint32_t>(Rings); ++R)
		{
			for (uint32_t S = 0; S < N; ++S)
			{
				const uint32_t S1 = (S + 1) % N;
				M.Quad(Base + R * N + S, Base + (R + 1) * N + S, Base + (R + 1) * N + S1, Base + R * N + S1);
			}
		}
		M.SmoothNormals(FirstV, FirstI);
	}

	/**
	 * Thin solid fin or flipper: root chord RootLead -> RootTrail, tip chord TipLead -> TipTrail.
	 * The leading edge bows forward by LeadBow, the trailing edge is cut in by TrailCut (both as a
	 * fraction of the span), the section is a rounded wedge RootThick thick at the root.
	 */
	struct FoilDef
	{
		Vec3 RootLead, RootTrail, TipLead, TipTrail;
		Vec3 Normal{0.0f, 1.0f, 0.0f}; // across the thin direction
		float RootThick = 0.02f;
		float LeadBow = 0.0f;
		float TrailCut = 0.0f;
		Vec3 RootColour, TipColour;
		float FlexRoot = 0.0f, FlexTip = 1.0f;
		float Alpha = 0.5f;
		float TipRound = 0.25f; // share of the span over which the tip rounds off
	};

	inline void AddFoil(Mesh& M, const FoilDef& F, int32_t Span, int32_t Chord)
	{
		const size_t FirstV = M.Vertices.size(), FirstI = M.Indices.size();
		const Vec3 RootMid = (F.RootLead + F.RootTrail) * 0.5f, TipMid = (F.TipLead + F.TipTrail) * 0.5f;
		const float SpanLen = (TipMid - RootMid).Length();
		const Vec3 ChordDir = (F.RootLead - F.RootTrail).Normalized({1.0f, 0.0f, 0.0f});
		const Vec3 N = F.Normal.Normalized();
		for (int32_t I = 0; I <= Span; ++I)
		{
			const float S = static_cast<float>(I) / static_cast<float>(Span);
			const float Bow = 4.0f * S * (1.0f - S);
			Vec3 Lead = Lerp(F.RootLead, F.TipLead, S) + ChordDir * (F.LeadBow * SpanLen * Bow);
			Vec3 Trail = Lerp(F.RootTrail, F.TipTrail, S) + ChordDir * (F.TrailCut * SpanLen * Bow);
			// Rounded tip: the chord closes toward its middle over the last part of the span.
			const float Rt = F.TipRound > 0.0f ? Saturate((S - (1.0f - F.TipRound)) / F.TipRound) : 0.0f;
			const float Close = 1.0f - std::sqrt(std::fmax(0.0f, 1.0f - Rt * Rt)) * 0.97f - (Rt > 0.0f ? 0.0f : 0.03f);
			const Vec3 Mid = Lerp(Trail, Lead, 0.55f);
			Lead = Lerp(Lead, Mid, Clamp(Close, 0.0f, 0.97f));
			Trail = Lerp(Trail, Mid, Clamp(Close, 0.0f, 0.97f));
			const float Thick = F.RootThick * (1.0f - 0.85f * S);
			// Loop around the section: over the top from lead to trail, back underneath.
			for (int32_t K = 0; K < 2 * Chord; ++K)
			{
				const float C = K <= Chord ? static_cast<float>(K) / static_cast<float>(Chord) : 2.0f - static_cast<float>(K) / static_cast<float>(Chord);
				const float Side = K <= Chord ? 1.0f : -1.0f;
				const float Sec = 2.6f * std::sqrt(C) * (1.0f - C); // blunt lead, sharp trail
				Vertex V;
				V.P = Lerp(Lead, Trail, C) + N * (Side * Thick * 0.5f * Sec);
				V.Colour = Lerp(F.RootColour, F.TipColour, S);
				V.Alpha = F.Alpha;
				V.U = C;
				V.V = S;
				V.Flex = Lerp(F.FlexRoot, F.FlexTip, S * S);
				M.Add(V);
			}
		}
		const uint32_t Base = static_cast<uint32_t>(FirstV), Loop = static_cast<uint32_t>(2 * Chord);
		// Winding depends on the handedness of (chord, span, normal): keep the faces outward.
		const bool bFlip = Dot(Cross(ChordDir, (TipMid - RootMid).Normalized()), N) > 0.0f;
		for (uint32_t I = 0; I < static_cast<uint32_t>(Span); ++I)
		{
			for (uint32_t K = 0; K < Loop; ++K)
			{
				const uint32_t K1 = (K + 1) % Loop;
				const uint32_t A = Base + I * Loop + K, B = Base + I * Loop + K1, C = Base + (I + 1) * Loop + K1, D = Base + (I + 1) * Loop + K;
				if (bFlip)
				{
					M.Quad(A, D, C, B);
				}
				else
				{
					M.Quad(A, B, C, D);
				}
			}
		}
		M.SmoothNormals(FirstV, FirstI);
	}

	/** Two-sided leaf ribbon: one strip of quads (the material is two-sided). Widths are full widths. */
	inline void AddRibbon(Mesh& M, const std::vector<TubePoint>& Path, const Vec3& SideHint, float Ruffle = 0.0f, float RufflePhase = 0.0f)
	{
		if (Path.size() < 2)
		{
			return;
		}
		const uint32_t Base = static_cast<uint32_t>(M.Vertices.size());
		float Along = 0.0f;
		for (size_t I = 0; I < Path.size(); ++I)
		{
			const Vec3 T = ((I + 1 < Path.size() ? Path[I + 1].P : Path[I].P) - (I > 0 ? Path[I - 1].P : Path[I].P)).Normalized();
			const Vec3 Side = (SideHint - T * Dot(SideHint, T)).Normalized({1.0f, 0.0f, 0.0f});
			const Vec3 N = Cross(T, Side);
			Along += I > 0 ? (Path[I].P - Path[I - 1].P).Length() : 0.0f;
			for (int32_t K = 0; K < 3; ++K)
			{
				const float W = static_cast<float>(K - 1);
				const float Wave = Ruffle * Path[I].R * std::sin(RufflePhase + static_cast<float>(I) * 2.1f + W * 1.6f) * std::fabs(W);
				Vertex V;
				V.P = Path[I].P + Side * (W * 0.5f * Path[I].R) + N * Wave;
				V.N = (N + Side * (W * 0.25f)).Normalized();
				V.Colour = Path[I].Colour * (K == 1 ? 0.8f : 1.0f); // darker midrib
				V.Alpha = 0.5f;
				V.U = 0.5f + 0.5f * W;
				V.V = Along;
				V.Flex = Path[I].Flex;
				M.Add(V);
			}
		}
		for (uint32_t I = 0; I + 1 < static_cast<uint32_t>(Path.size()); ++I)
		{
			for (uint32_t K = 0; K < 2; ++K)
			{
				M.Quad(Base + I * 3 + K, Base + (I + 1) * 3 + K, Base + (I + 1) * 3 + K + 1, Base + I * 3 + K + 1);
			}
		}
	}
} // namespace AV::Life
