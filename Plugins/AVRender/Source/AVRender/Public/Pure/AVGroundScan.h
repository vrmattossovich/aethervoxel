// Copyright AetherVoxel. All rights reserved.
//
// AVGroundScan.h — a scanned ground surface (colour, normal, roughness, occlusion, maybe height)
// turned into the same finished layer as a generated one (Pure/AVGroundTextures.h).
//
// Plain C++17, no Unreal types. The scans are licensed and stay on the machine that owns them:
// UAVGroundTextureBaker reads the pack's textures and hands them over as plain arrays.
//
// Terrain blending and parallax need relief in metres. Many packs have no height map, or one with
// no scale, but the normal map holds the true slopes: a slope map of known size is integrated into
// heights in the frequency domain (Frankot-Chellappa), which also keeps the tile seamless. A height
// map that is supplied keeps its shape and takes its depth from the integrated one.

#pragma once

#include "Pure/AVGroundTextures.h"

#include <complex>

namespace AV::Render::Ground
{
	/** One scanned tile, M x M texels (M a power of two), row by row from the top. */
	struct Scan
	{
		int M = 0;
		float SizeM = 2.0f;           // metres across the tile
		std::vector<Rgb> Colour;      // linear albedo
		std::vector<float> Nx, Ny;    // tangent-space normal, -1..1, +y down the image (DirectX convention)
		std::vector<float> Rough;
		std::vector<float> Ao;        // empty = none
		std::vector<float> Height;    // 0..1, empty = integrate the normals
	};

	inline bool IsPowerOfTwo(int N) { return N > 0 && (N & (N - 1)) == 0; }

	/** In-place radix-2 FFT of Count values Stride apart; Sign -1 forward, +1 inverse (unscaled). */
	inline void Fft(std::complex<float>* Data, int Count, int Stride, int Sign, std::vector<std::complex<float>>& Line)
	{
		Line.resize(size_t(Count));
		for (int I = 0, J = 0; I < Count; ++I)
		{
			Line[size_t(J)] = Data[ptrdiff_t(I) * Stride];
			int Bit = Count >> 1;
			for (; J & Bit; Bit >>= 1) { J ^= Bit; }
			J |= Bit;
		}
		for (int Len = 2; Len <= Count; Len <<= 1)
		{
			const double Step = double(Sign) * 2.0 * 3.14159265358979323846 / Len;
			const std::complex<double> W(std::cos(Step), std::sin(Step));
			std::complex<double> T(1.0, 0.0);
			for (int K = 0; K < Len / 2; ++K, T *= W)
			{
				const std::complex<float> Tf(float(T.real()), float(T.imag()));
				for (int I = K; I < Count; I += Len)
				{
					std::complex<float>& A = Line[size_t(I)];
					std::complex<float>& B = Line[size_t(I + Len / 2)];
					const std::complex<float> Odd(B.real() * Tf.real() - B.imag() * Tf.imag(), B.real() * Tf.imag() + B.imag() * Tf.real());
					B = A - Odd;
					A += Odd;
				}
			}
		}
		for (int I = 0; I < Count; ++I) { Data[ptrdiff_t(I) * Stride] = Line[size_t(I)]; }
	}

	/** Heights in metres (mean 0) whose slopes best match dH/du, dH/dv on a wrapping M x M tile. */
	inline std::vector<float> IntegrateSlopes(const std::vector<float>& Du, const std::vector<float>& Dv, int M, float SizeM)
	{
		// Both real slope maps go through one complex transform: P + iQ.
		std::vector<std::complex<float>> F(Du.size()), H(Du.size()), Line;
		for (size_t I = 0; I < F.size(); ++I) { F[I] = {Du[I], Dv[I]}; }
		const auto Transform = [M, &Line](std::vector<std::complex<float>>& G, int Sign)
		{
			for (int Y = 0; Y < M; ++Y) { Fft(&G[size_t(Y) * size_t(M)], M, 1, Sign, Line); }
			for (int X = 0; X < M; ++X) { Fft(&G[size_t(X)], M, M, Sign, Line); }
		};
		Transform(F, -1);
		const float K0 = 2.0f * 3.14159265f / SizeM;
		for (int Y = 0; Y < M; ++Y)
		{
			for (int X = 0; X < M; ++X)
			{
				const size_t I = size_t(Y) * size_t(M) + size_t(X);
				const size_t J = size_t((M - Y) % M) * size_t(M) + size_t((M - X) % M);
				const std::complex<float> A = F[I], B = std::conj(F[J]);
				const std::complex<float> P = (A + B) * 0.5f, Q = (A - B) * std::complex<float>(0.0f, -0.5f);
				const float Kx = K0 * float(X <= M / 2 ? X : X - M), Ky = K0 * float(Y <= M / 2 ? Y : Y - M);
				const float K2 = Kx * Kx + Ky * Ky;
				// The Nyquist row and column have no sign, so no slope can be told there.
				H[I] = K2 > 0.0f && X != M / 2 && Y != M / 2 ? (P * Kx + Q * Ky) * std::complex<float>(0.0f, -1.0f / K2) : std::complex<float>(0.0f, 0.0f);
			}
		}
		Transform(H, +1);
		std::vector<float> Out(H.size());
		const float Scale = 1.0f / (float(M) * float(M));
		for (size_t I = 0; I < Out.size(); ++I) { Out[I] = H[I].real() * Scale; }
		return Out;
	}

	/**
	 * Why a picture can't cover ground, or null. Packs also hold textures unwrapped for one model: islands of rock with
	 * smeared or black gaps between them. Repeated over a mountain they are streaks and holes (Kanpeki, 2026-12-29).
	 */
	inline const char* WhyNotGround(const Scan& S)
	{
		const size_t M = size_t(S.M);
		if (M < 4 || S.Colour.size() != M * M)
		{
			return "it has no colour";
		}
		size_t Black = 0;
		double Step = 0.0, Seam = 0.0;
		const auto Apart = [&S](size_t A, size_t B)
		{
			const Rgb &P = S.Colour[A], &Q = S.Colour[B];
			return double(std::fabs(P.R - Q.R) + std::fabs(P.G - Q.G) + std::fabs(P.B - Q.B));
		};
		for (size_t Y = 0; Y < M; ++Y)
		{
			for (size_t X = 0; X < M; ++X)
			{
				const size_t I = Y * M + X;
				Black += std::max({S.Colour[I].R, S.Colour[I].G, S.Colour[I].B}) < 0.0015f ? 1 : 0;
				(X + 1 < M ? Step : Seam) += Apart(I, Y * M + (X + 1) % M);
				(Y + 1 < M ? Step : Seam) += Apart(I, (Y + 1) % M * M + X);
			}
		}
		if (double(Black) > 0.02 * double(M * M))
		{
			return "it has black gaps, as textures made for one model do";
		}
		// Across its edges a tile must change no more than from one texel to the next inside it.
		Step /= 2.0 * double(M) * double(M - 1);
		Seam /= 2.0 * double(M);
		return Seam > 2.0 * Step + 0.002 ? "its edges do not meet" : nullptr;
	}

	/**
	 * Makes the edges of a scan meet where its relief jumps there. White snow passes WhyNotGround whatever its normals do, and
	 * against a low sun every edge was a thin bright line, a grid over the glacier (Kanpeki, 2026-12-31). Toward such an edge
	 * the scan turns into itself moved by half a tile, which runs on across it. Returns the axes mended: 1 = across, 2 = down.
	 */
	inline int MendEdges(Scan& S)
	{
		const int M = S.M;
		const size_t Count = size_t(M) * size_t(M);
		if (M < 32 || S.Nx.size() != Count || S.Ny.size() != Count)
		{
			return 0;
		}
		int Mended = 0;
		for (int Axis = 0; Axis < 2; ++Axis)
		{
			const auto At = [M, Axis](int Along, int Beside) { return Axis == 0 ? size_t(Beside) * size_t(M) + size_t(Along) : size_t(Along) * size_t(M) + size_t(Beside); };
			// Mean change of the normal from one line of texels to the next. A damaged border can be a few texels wide.
			double All = 0.0, Edge = 0.0;
			for (int K = 0; K < M; ++K)
			{
				double Change = 0.0;
				for (int B = 0; B < M; ++B)
				{
					const size_t I = At(K, B), J = At((K + 1) % M, B);
					Change += double(std::fabs(S.Nx[I] - S.Nx[J]) + std::fabs(S.Ny[I] - S.Ny[J]));
				}
				All += Change;
				Edge = K < 3 || K >= M - 4 ? std::max(Edge, Change) : Edge;
			}
			if (Edge * double(M) <= 1.4 * All + 1e-6)
			{
				continue;
			}
			Mended |= 1 << Axis;
			const int Clear = std::max(M / 128, 4), Band = M / 8;
			const auto Mix = [&](auto& V)
			{
				if (V.size() != Count)
				{
					return;
				}
				const auto From = V;
				for (int K = 0; K < M; ++K)
				{
					const int Off = std::min(K, M - 1 - K);
					if (Off >= Band)
					{
						continue;
					}
					const float X = float(std::max(Off - Clear, 0)) / float(Band - Clear), W = 1.0f - X * X * (3.0f - 2.0f * X);
					for (int B = 0; B < M; ++B)
					{
						V[At(K, B)] = From[At(K, B)] * (1.0f - W) + From[At((K + M / 2) % M, B)] * W;
					}
				}
			};
			Mix(S.Colour);
			Mix(S.Nx);
			Mix(S.Ny);
			Mix(S.Rough);
			Mix(S.Ao);
			Mix(S.Height);
		}
		return Mended;
	}

	/** Gives the colours another mean, to bring a scan to the tone of the rock it stands for; keeps their contrast. */
	inline void SetTone(Scan& S, const Rgb& Tone)
	{
		double Sum[3] = {0.0, 0.0, 0.0};
		for (const Rgb& C : S.Colour) { Sum[0] += double(C.R); Sum[1] += double(C.G); Sum[2] += double(C.B); }
		const auto Factor = [&S](double Total, float Wanted) { return Total > 0.0 ? float(double(Wanted) * double(S.Colour.size()) / Total) : 1.0f; };
		const float R = Factor(Sum[0], Tone.R), G = Factor(Sum[1], Tone.G), B = Factor(Sum[2], Tone.B);
		for (Rgb& C : S.Colour) { C = {C.R * R, C.G * G, C.B * B}; }
	}

	/** A finished N x N layer from a scan, repeated N / M times each way. Empty (N 0) on bad input. */
	inline Layer FromScan(const Scan& S, int N)
	{
		Layer Out;
		const size_t Count = size_t(S.M) * size_t(S.M);
		if (!IsPowerOfTwo(S.M) || !IsPowerOfTwo(N) || S.M < 4 || S.M > N || !(S.SizeM > 0.0f) || S.Colour.size() != Count || S.Nx.size() != Count
			|| S.Ny.size() != Count || S.Rough.size() != Count || (!S.Ao.empty() && S.Ao.size() != Count) || (!S.Height.empty() && S.Height.size() != Count))
		{
			return Out;
		}
		// A leaning scan (non-zero mean slope) would tilt every tile the same way: take it out.
		std::vector<float> Du(Count), Dv(Count);
		double MeanU = 0.0, MeanV = 0.0;
		for (size_t I = 0; I < Count; ++I)
		{
			const float Nz = std::sqrt(std::max(1.0f - S.Nx[I] * S.Nx[I] - S.Ny[I] * S.Ny[I], 0.01f));
			Du[I] = -S.Nx[I] / Nz;
			Dv[I] = -S.Ny[I] / Nz;
			MeanU += double(Du[I]);
			MeanV += double(Dv[I]);
		}
		for (size_t I = 0; I < Count; ++I)
		{
			Du[I] -= float(MeanU / double(Count));
			Dv[I] -= float(MeanV / double(Count));
		}
		std::vector<float> H = IntegrateSlopes(Du, Dv, S.M, S.SizeM);
		if (!S.Height.empty())
		{
			const auto Deviation = [](const std::vector<float>& V)
			{
				double Sum = 0.0, Sq = 0.0;
				for (const float X : V) { Sum += double(X); Sq += double(X) * double(X); }
				const double Mean = Sum / double(V.size());
				return float(std::sqrt(std::max(Sq / double(V.size()) - Mean * Mean, 0.0)));
			};
			const float Given = Deviation(S.Height);
			if (Given > 1e-4f) // a flat height map says nothing: keep the integrated one
			{
				const float Scale = Deviation(H) / Given;
				for (size_t I = 0; I < Count; ++I) { H[I] = S.Height[I] * Scale; }
			}
		}
		std::vector<float> Sorted(H);
		std::sort(Sorted.begin(), Sorted.end());
		const size_t Clip = Sorted.size() / 2000;
		const float Lo = Sorted[Clip], Hi = Sorted[Sorted.size() - 1 - Clip];

		Out.N = N;
		Out.DepthM = Hi - Lo;
		Out.ColourHeight.resize(size_t(N) * size_t(N) * 4);
		Out.NormalRoughAo.resize(size_t(N) * size_t(N) * 4);
		const float Inv = Out.DepthM > 1e-6f ? 1.0f / Out.DepthM : 0.0f;
		double Sum[3] = {0, 0, 0};
		for (int Y = 0; Y < N; ++Y)
		{
			for (int X = 0; X < N; ++X)
			{
				const size_t I = size_t(Y % S.M) * size_t(S.M) + size_t(X % S.M);
				const size_t O = (size_t(Y) * size_t(N) + size_t(X)) * 4;
				const Rgb& C = S.Colour[I];
				const float L = 1.0f / std::sqrt(1.0f + Du[I] * Du[I] + Dv[I] * Dv[I]);
				uint8_t* A = &Out.ColourHeight[O];
				uint8_t* B = &Out.NormalRoughAo[O];
				A[0] = ToByte(ToSrgb(Saturate(C.R)));
				A[1] = ToByte(ToSrgb(Saturate(C.G)));
				A[2] = ToByte(ToSrgb(Saturate(C.B)));
				A[3] = Inv > 0.0f ? ToByte((H[I] - Lo) * Inv) : uint8_t(128);
				B[0] = ToByte(0.5f - 0.5f * Du[I] * L);
				B[1] = ToByte(0.5f - 0.5f * Dv[I] * L);
				B[2] = ToByte(std::max(S.Rough[I], 0.04f));
				B[3] = ToByte(S.Ao.empty() ? 1.0f : S.Ao[I]);
				if (X < S.M && Y < S.M)
				{
					Sum[0] += double(C.R);
					Sum[1] += double(C.G);
					Sum[2] += double(C.B);
				}
			}
		}
		Out.Mean = {float(Sum[0] / double(Count)), float(Sum[1] / double(Count)), float(Sum[2] / double(Count))};
		return Out;
	}
}
