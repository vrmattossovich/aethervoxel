// Copyright AetherVoxel. All rights reserved.
//
// preview.h — a small software renderer for looking at the generated models without Unreal.
// Writes binary PPM. Sun plus sky light, 3x3 supersampling. Development tool only.

#pragma once

#include "Pure/AVSeaSpecies.h"

#include <algorithm>
#include <cstdio>
#include <fstream>
#include <string>

namespace Preview
{
	using namespace AV::Life;

	struct Image
	{
		int W, H;
		std::vector<Vec3> C;
		std::vector<float> D;
		Image(int InW, int InH) : W(InW), H(InH), C(static_cast<size_t>(InW) * static_cast<size_t>(InH)), D(C.size(), -1e9f)
		{
			for (int Y = 0; Y < H; ++Y)
				for (int X = 0; X < W; ++X)
					C[static_cast<size_t>(Y * W + X)] = Lerp({0.10f, 0.30f, 0.40f}, {0.02f, 0.09f, 0.16f}, static_cast<float>(Y) / static_cast<float>(H));
		}
	};

	/** Orthographic view: yaw about Z, then pitch down. The model's centre lands at (Cx, Cy) pixels. */
	inline void Draw(Image& Im, const Mesh& M, float Yaw, float Pitch, float Cx, float Cy, float Scale, const Vec3& Centre)
	{
		const float Sy = std::sin(Yaw), Cc = std::cos(Yaw), Sp = std::sin(Pitch), Cp = std::cos(Pitch);
		auto View = [&](const Vec3& P) { const float X = P.X * Cc - P.Y * Sy, Y = P.X * Sy + P.Y * Cc; return Vec3{X, Y * Cp - P.Z * Sp, Y * Sp + P.Z * Cp}; };
		const Vec3 Sun = Vec3{0.35f, -0.45f, 0.85f}.Normalized();
		for (size_t I = 0; I + 2 < M.Indices.size(); I += 3)
		{
			const Vertex* V[3] = {&M.Vertices[M.Indices[I]], &M.Vertices[M.Indices[I + 1]], &M.Vertices[M.Indices[I + 2]]};
			Vec3 P[3];
			for (int K = 0; K < 3; ++K)
			{
				const Vec3 Q = View(V[K]->P - Centre);
				P[K] = {Cx + Q.X * Scale, Cy - Q.Z * Scale, -Q.Y};
			}
			const float Area = (P[1].X - P[0].X) * (P[2].Y - P[0].Y) - (P[2].X - P[0].X) * (P[1].Y - P[0].Y);
			if (std::fabs(Area) < 1e-9f) continue;
			const bool bBack = Area > 0.0f; // image Y is down
			if (bBack && V[0]->Alpha != 0.5f) continue;
			const int X0 = std::max(0, static_cast<int>(std::floor(std::min({P[0].X, P[1].X, P[2].X})))), X1 = std::min(Im.W - 1, static_cast<int>(std::ceil(std::max({P[0].X, P[1].X, P[2].X}))));
			const int Y0 = std::max(0, static_cast<int>(std::floor(std::min({P[0].Y, P[1].Y, P[2].Y})))), Y1 = std::min(Im.H - 1, static_cast<int>(std::ceil(std::max({P[0].Y, P[1].Y, P[2].Y}))));
			for (int Y = Y0; Y <= Y1; ++Y)
				for (int X = X0; X <= X1; ++X)
				{
					const float Px = static_cast<float>(X) + 0.5f, Py = static_cast<float>(Y) + 0.5f;
					const float B1 = ((Px - P[0].X) * (P[2].Y - P[0].Y) - (P[2].X - P[0].X) * (Py - P[0].Y)) / Area;
					const float B2 = ((P[1].X - P[0].X) * (Py - P[0].Y) - (Px - P[0].X) * (P[1].Y - P[0].Y)) / Area;
					const float B0 = 1.0f - B1 - B2;
					if (B0 < 0.0f || B1 < 0.0f || B2 < 0.0f) continue;
					const float Z = B0 * P[0].Z + B1 * P[1].Z + B2 * P[2].Z;
					const size_t Ix = static_cast<size_t>(Y * Im.W + X);
					if (Z <= Im.D[Ix]) continue;
					Im.D[Ix] = Z;
					Vec3 N = (V[0]->N * B0 + V[1]->N * B1 + V[2]->N * B2).Normalized();
					if (bBack) N = -N;
					const Vec3 Col = V[0]->Colour * B0 + V[1]->Colour * B1 + V[2]->Colour * B2;
					const float Nl = std::max(0.0f, Dot(N, Sun)), Sky = 0.5f + 0.5f * N.Z;
					const Vec3 L = Vec3{1.5f, 1.45f, 1.3f} * Nl + Lerp(Vec3{0.12f, 0.14f, 0.14f}, Vec3{0.45f, 0.6f, 0.7f}, Sky);
					Vec3 Out{Col.X * L.X, Col.Y * L.Y, Col.Z * L.Z};
					// A little gloss toward the viewer.
					const Vec3 Eye{std::sin(Yaw) * Cp * -1.0f, -Cc * Cp, Sp};
					const float Sh = std::pow(std::max(0.0f, Dot(N, (Eye + Sun).Normalized())), 40.0f) * (V[0]->Alpha > 0.9f ? 1.2f : 0.12f);
					Out += Vec3{Sh, Sh, Sh};
					Im.C[Ix] = Out;
				}
		}
	}

	inline void Save(const Image& Im, int Ss, const std::string& Path)
	{
		std::ofstream F(Path, std::ios::binary);
		if (!F) return;
		const int W = Im.W / Ss, H = Im.H / Ss;
		F << "P6\n" << W << ' ' << H << "\n255\n";
		std::vector<unsigned char> Row(static_cast<size_t>(W) * 3);
		for (int Y = 0; Y < H; ++Y)
		{
			for (int X = 0; X < W; ++X)
			{
				Vec3 S;
				for (int J = 0; J < Ss; ++J)
					for (int I = 0; I < Ss; ++I)
						S += Im.C[static_cast<size_t>((Y * Ss + J) * Im.W + X * Ss + I)];
				S = S * (1.0f / static_cast<float>(Ss * Ss));
				const float C[3] = {S.X, S.Y, S.Z};
				for (int K = 0; K < 3; ++K)
					Row[static_cast<size_t>(X * 3 + K)] = static_cast<unsigned char>(255.0f * std::pow(Saturate(C[K]), 1.0f / 2.2f) + 0.5f);
			}
			F.write(reinterpret_cast<const char*>(Row.data()), static_cast<std::streamsize>(Row.size()));
		}
	}

	inline void RenderAll(const std::string& Dir)
	{
		constexpr int Ss = 3;
		{
			const std::vector<Species>& L = SpeciesLibrary();
			const int Cols = 4, Rows = (static_cast<int>(L.size()) + Cols - 1) / Cols, Cw = 420 * Ss, Ch = 270 * Ss;
			Image Im(Cols * Cw, Rows * Ch);
			for (size_t I = 0; I < L.size(); ++I)
			{
				const Mesh M = BuildSpecies(L[I], 0);
				const int X = static_cast<int>(I) % Cols, Y = static_cast<int>(I) / Cols;
				const bool bTop = L[I].BodyKind == Body::Manta || L[I].BodyKind == Body::Turtle;
				Vec3 Lo, Hi;
				M.Bounds(Lo, Hi);
				Draw(Im, M, bTop ? 0.7f : 0.45f, bTop ? 0.8f : 0.15f, (static_cast<float>(X) + 0.5f) * static_cast<float>(Cw), (static_cast<float>(Y) + 0.5f) * static_cast<float>(Ch),
					static_cast<float>(L[I].BodyKind == Body::Jelly ? 190 * Ss : 360 * Ss), (Lo + Hi) * 0.5f);
				std::printf("%-16s tris %6zu %6zu %6zu\n", L[I].Name, M.Triangles(), BuildSpecies(L[I], 1).Triangles(), BuildSpecies(L[I], 2).Triangles());
			}
			Save(Im, Ss, Dir + "/animals.ppm");
		}
		{
			const std::vector<ReefType>& L = ReefLibrary();
			const int Cw = 520 * Ss, Ch = 420 * Ss;
			Image Im(3 * Cw, static_cast<int>((L.size() + 2) / 3) * Ch);
			for (size_t I = 0; I < L.size(); ++I)
			{
				const Mesh M = L[I].Build(1000 + I, 0, L[I].Forms[0]);
				Vec3 Lo, Hi;
				M.Bounds(Lo, Hi);
				const float Size = std::max({Hi.X - Lo.X, Hi.Y - Lo.Y, (Hi.Z - Lo.Z) * 1.15f});
				Draw(Im, M, L[I].Build == &BuildFan ? 1.3f : 0.5f, 0.3f, (static_cast<float>(I % 3) + 0.5f) * static_cast<float>(Cw), (static_cast<float>(I / 3) + 0.5f) * static_cast<float>(Ch),
					static_cast<float>(Ch) * 0.86f / Size, (Lo + Hi) * 0.5f);
				std::printf("%-16s tris %6zu %6zu %6zu  size %.2f x %.2f x %.2f m\n", L[I].Name, M.Triangles(), L[I].Build(1000 + I, 1, L[I].Forms[0]).Triangles(), L[I].Build(1000 + I, 2, L[I].Forms[0]).Triangles(),
					static_cast<double>(Hi.X - Lo.X), static_cast<double>(Hi.Y - Lo.Y), static_cast<double>(Hi.Z - Lo.Z));
			}
			Save(Im, Ss, Dir + "/reef.ppm");
		}
	}
} // namespace Preview
