// Copyright AetherVoxel. All rights reserved.
//
// AVGroundTextures.h — generated ground surfaces: sand, soil, gravel, rock, leaf litter, snow...
//
// Plain C++17, no Unreal types. The editor bakes these into the terrain texture arrays
// (UAVGroundTextureBaker); Plugins/AVRender/Tests checks them and renders previews.
//
// Every surface is built as real relief, in metres, on a square tile that wraps: stones, blades,
// leaves, needles and twigs are laid into a depth buffer one by one, rock is broken along facets and
// cracks. Colour and roughness are written with whatever lies on top, so all channels agree. Normals
// and occlusion are then measured from the relief. Nothing here is scanned or third-party.
//
// Conventions: texel (X, Y) covers u = (X + 0.5) / N, v = (Y + 0.5) / N of the tile. Colours are
// linear albedo. A normal is (-dH/du, -dH/dv, 1) normalised, so it needs no handedness flip.
// Results depend only on (material id, N): a bake is repeatable.

#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace AV::Render::Ground
{
	struct Rgb
	{
		float R = 0, G = 0, B = 0;
		Rgb operator*(float S) const { return {R * S, G * S, B * S}; }
		Rgb operator*(const Rgb& O) const { return {R * O.R, G * O.G, B * O.B}; }
		Rgb operator+(const Rgb& O) const { return {R + O.R, G + O.G, B + O.B}; }
	};

	inline float Saturate(float X) { return X < 0.0f ? 0.0f : (X > 1.0f ? 1.0f : X); }
	inline float Lerp(float A, float B, float T) { return A + (B - A) * T; }
	inline Rgb Lerp(const Rgb& A, const Rgb& B, float T) { return A * (1.0f - T) + B * T; }
	inline float Smooth(float A, float B, float X)
	{
		const float T = Saturate((X - A) / (B - A));
		return T * T * (3.0f - 2.0f * T);
	}
	inline float ToLinear(float C) { return C <= 0.04045f ? C / 12.92f : std::pow((C + 0.055f) / 1.055f, 2.4f); }
	inline float ToSrgb(float C) { return C <= 0.0031308f ? C * 12.92f : 1.055f * std::pow(C, 1.0f / 2.4f) - 0.055f; }
	/** Albedo from an 8-bit sRGB colour. */
	inline Rgb Srgb(int R, int G, int B)
	{
		return {ToLinear(float(R) / 255.0f), ToLinear(float(G) / 255.0f), ToLinear(float(B) / 255.0f)};
	}

	constexpr float Pi = 3.14159265f;

	inline uint32_t Hash(uint32_t X, uint32_t Y, uint32_t Seed)
	{
		uint32_t H = X * 1597334677u ^ Y * 3812015801u ^ (Seed + 1u) * 2798796415u;
		H = (H ^ (H >> 16)) * 0x7feb352du;
		H = (H ^ (H >> 15)) * 0x846ca68bu;
		return H ^ (H >> 16);
	}
	inline float Hash01(uint32_t X, uint32_t Y, uint32_t Seed) { return float(Hash(X, Y, Seed) & 0xffffffu) / 16777216.0f; }

	/** Small repeatable random stream. */
	struct Random
	{
		uint32_t Seed;
		uint32_t I = 0;
		explicit Random(uint32_t InSeed) : Seed(InSeed) {}
		float Next() { return Hash01(I++, 77u, Seed); }
		float Range(float A, float B) { return A + (B - A) * Next(); }
	};

	inline int WrapI(int X, int N)
	{
		const int M = X % N;
		return M < 0 ? M + N : M;
	}

	/** Gradient noise, about -1..1, periodic in P cells. X and Y in cells. */
	inline float Noise(float X, float Y, int P, uint32_t Seed, int PY0 = 0)
	{
		const int PY = PY0 > 0 ? PY0 : P;
		const float FX = std::floor(X), FY = std::floor(Y);
		const float A = X - FX, B = Y - FY;
		const int X0 = WrapI(int(FX), P), Y0 = WrapI(int(FY), PY);
		const int X1 = X0 + 1 == P ? 0 : X0 + 1, Y1 = Y0 + 1 == PY ? 0 : Y0 + 1;
		const auto Corner = [Seed](int CX, int CY, float DX, float DY)
		{
			// 16 directions from a table: no trigonometry per texel.
			static const float GX[16] = {1.0f, 0.924f, 0.707f, 0.383f, 0.0f, -0.383f, -0.707f, -0.924f, -1.0f, -0.924f, -0.707f, -0.383f, 0.0f, 0.383f, 0.707f, 0.924f};
			const uint32_t H = Hash(uint32_t(CX), uint32_t(CY), Seed) >> 28;
			return GX[H] * DX + GX[(H + 12u) & 15u] * DY;
		};
		const float U = A * A * A * (A * (A * 6.0f - 15.0f) + 10.0f);
		const float V = B * B * B * (B * (B * 6.0f - 15.0f) + 10.0f);
		return 1.5f * Lerp(Lerp(Corner(X0, Y0, A, B), Corner(X1, Y0, A - 1.0f, B), U),
			Lerp(Corner(X0, Y1, A, B - 1.0f), Corner(X1, Y1, A - 1.0f, B - 1.0f), U), V);
	}

	/** Fractal noise over the unit tile, P cells across at the coarsest octave, about -1..1. */
	inline float Fbm(float U, float V, int P, int Octaves, uint32_t Seed, float Gain = 0.5f)
	{
		float Sum = 0.0f, Amp = 1.0f, Total = 0.0f;
		for (int O = 0; O < Octaves; ++O)
		{
			Sum += Amp * Noise(U * float(P), V * float(P), P, Seed + uint32_t(O) * 131u);
			Total += Amp;
			Amp *= Gain;
			P *= 2;
		}
		return Sum / Total;
	}

	struct CellHit
	{
		float Edge = 0;   // distance to the nearest cell border, in cells
		float F1 = 0;     // distance to the cell's own point, in cells
		float DX = 0, DY = 0; // from that point, in cells
		uint32_t Id = 0;
	};

	/** Voronoi cells, periodic in P (and in PY along Y when that differs). */
	inline CellHit Cells(float X, float Y, int P, uint32_t Seed, int PY0 = 0)
	{
		const int PeriodY = PY0 > 0 ? PY0 : P;
		const int IX = int(std::floor(X)), IY = int(std::floor(Y));
		CellHit Best;
		float BestD = 1e9f;
		int BX = 0, BY = 0;
		float PX[25], PY[25];
		for (int J = -2; J <= 2; ++J)
		{
			for (int I = -2; I <= 2; ++I)
			{
				const uint32_t CX = uint32_t(WrapI(IX + I, P)), CY = uint32_t(WrapI(IY + J, PeriodY));
				const float DX = X - (float(IX + I) + 0.1f + 0.8f * Hash01(CX, CY, Seed));
				const float DY = Y - (float(IY + J) + 0.1f + 0.8f * Hash01(CX, CY, Seed + 9u));
				const int K = (J + 2) * 5 + I + 2;
				PX[K] = DX;
				PY[K] = DY;
				const float D = DX * DX + DY * DY;
				if (D < BestD)
				{
					BestD = D;
					Best.DX = DX;
					Best.DY = DY;
					Best.Id = Hash(CX, CY, Seed + 23u);
					BX = I;
					BY = J;
				}
			}
		}
		Best.F1 = std::sqrt(BestD);
		Best.Edge = 1e9f;
		const int KB = (BY + 2) * 5 + BX + 2;
		for (int K = 0; K < 25; ++K)
		{
			if (K == KB) { continue; }
			// Distance to the bisector between the two points.
			const float NX = Best.DX - PX[K], NY = Best.DY - PY[K];
			const float L = std::sqrt(NX * NX + NY * NY);
			const float MX = 0.5f * (Best.DX + PX[K]), MY = 0.5f * (Best.DY + PY[K]);
			Best.Edge = std::min(Best.Edge, std::fabs(MX * NX + MY * NY) / std::max(L, 1e-6f));
		}
		return Best;
	}

	/** The relief being built. H in metres. */
	struct Canvas
	{
		int N = 0;
		float TileM = 4.0f;
		std::vector<float> H;
		std::vector<Rgb> C;
		std::vector<float> R;

		Canvas(int InN, float InTile) : N(InN), TileM(InTile), H(size_t(InN) * size_t(InN)), C(H.size()), R(H.size(), 0.9f) {}

		float Texel() const { return TileM / float(N); }
		size_t At(int X, int Y) const { return size_t(WrapI(Y, N)) * size_t(N) + size_t(WrapI(X, N)); }

		/** Fn(u, v, index) for every texel. */
		template <class F> void Each(F&& Fn)
		{
			for (int Y = 0; Y < N; ++Y)
			{
				for (int X = 0; X < N; ++X)
				{
					Fn((float(X) + 0.5f) / float(N), (float(Y) + 0.5f) / float(N), size_t(Y) * size_t(N) + size_t(X));
				}
			}
		}

		/** Fn(dx, dy, index) for every texel within Radius (all metres) of a point; wraps. */
		template <class F> void Around(float XM, float YM, float Radius, F&& Fn)
		{
			const float T = Texel();
			const int X0 = int(std::floor((XM - Radius) / T)), X1 = int(std::ceil((XM + Radius) / T));
			const int Y0 = int(std::floor((YM - Radius) / T)), Y1 = int(std::ceil((YM + Radius) / T));
			for (int Y = Y0; Y <= Y1; ++Y)
			{
				for (int X = X0; X <= X1; ++X)
				{
					Fn((float(X) + 0.5f) * T - XM, (float(Y) + 0.5f) * T - YM, At(X, Y));
				}
			}
		}

		float HeightAt(float XM, float YM) const { return H[At(int(std::floor(XM / Texel())), int(std::floor(YM / Texel())))]; }

		/** Lay something on top: it shows only where it is higher than what is there. */
		void Put(size_t I, float Height, const Rgb& Colour, float Rough)
		{
			if (Height > H[I])
			{
				H[I] = Height;
				C[I] = Colour;
				R[I] = Rough;
			}
		}
	};

	/** Three box passes: close to a Gaussian, wraps, cost independent of the radius. */
	inline std::vector<float> Blur(const std::vector<float>& In, int N, int Radius)
	{
		std::vector<float> A = In, B(In.size());
		const float W = 1.0f / float(2 * Radius + 1);
		for (int Pass = 0; Pass < 3; ++Pass)
		{
			for (int Axis = 0; Axis < 2; ++Axis)
			{
				const size_t Step = Axis == 0 ? 1 : size_t(N), Line = Axis == 0 ? size_t(N) : 1;
				for (int L = 0; L < N; ++L)
				{
					const size_t O = size_t(L) * Line;
					double Sum = 0.0;
					for (int K = -Radius; K <= Radius; ++K) { Sum += double(A[O + size_t(WrapI(K, N)) * Step]); }
					for (int K = 0; K < N; ++K)
					{
						B[O + size_t(K) * Step] = float(Sum) * W;
						Sum += double(A[O + size_t(WrapI(K + Radius + 1, N)) * Step]) - double(A[O + size_t(WrapI(K - Radius, N)) * Step]);
					}
				}
				A.swap(B);
			}
		}
		return A;
	}

	// ------------------------------------------------------------------------------------------
	// Things that lie on the ground
	// ------------------------------------------------------------------------------------------

	struct StoneSet
	{
		int Count = 1000;
		float MinR = 0.005f, MaxR = 0.03f; // metres; small ones are far more common
		float Round = 0.5f;                // 0 broken chips, 1 river pebbles
		float Sink = 0.4f;                 // share of the stone below ground
		Rgb A, B;                          // colours of individual stones lie between these
		float Rough = 0.8f;
		uint32_t Seed = 1;
	};

	inline void LayStones(Canvas& G, const StoneSet& S)
	{
		Random Rnd(S.Seed);
		for (int I = 0; I < S.Count; ++I)
		{
			const float X = Rnd.Next() * G.TileM, Y = Rnd.Next() * G.TileM;
			const float Q = Rnd.Next();
			const float Rad = S.MinR * std::pow(S.MaxR / S.MinR, Q * Q * Q);
			const float Angle = Rnd.Next() * Pi, Aspect = Rnd.Range(0.62f, 1.0f);
			const float CA = std::cos(Angle), SA = std::sin(Angle);
			const float Tall = Rnd.Range(0.45f, 0.8f) * Rad;
			// A chip is cut by planes: each has a direction, a distance and a slope.
			float PX[9], PY[9], PD[9], PS[9];
			for (int K = 0; K < 9; ++K)
			{
				const float A = (float(K) + Rnd.Range(-0.35f, 0.35f)) / 9.0f * 2.0f * Pi;
				PX[K] = std::cos(A);
				PY[K] = std::sin(A);
				PD[K] = Rnd.Range(0.72f, 1.0f);
				PS[K] = Rnd.Range(0.8f, 3.0f);
			}
			const float TX = Rnd.Range(-0.3f, 0.3f), TY = Rnd.Range(-0.3f, 0.3f);
			const Rgb Base = Lerp(S.A, S.B, Rnd.Next()) * Rnd.Range(0.8f, 1.2f);
			const float Ground = G.HeightAt(X, Y) - S.Sink * Tall;
			const uint32_t Speck = S.Seed * 31u + uint32_t(I);
			G.Around(X, Y, Rad, [&](float DX, float DY, size_t T)
			{
				const float LX = (DX * CA + DY * SA) / Rad, LY = (DY * CA - DX * SA) / (Rad * Aspect);
				const float D2 = LX * LX + LY * LY;
				if (D2 >= 1.0f) { return; }
				float Chip = 1.0f + TX * LX + TY * LY;
				for (int K = 0; K < 9; ++K) { Chip = std::min(Chip, (PD[K] - LX * PX[K] - LY * PY[K]) * PS[K]); }
				const float Dome = std::pow(1.0f - D2 * D2, 0.6f);
				const float P = Lerp(Chip, Dome, S.Round);
				if (P <= 0.0f) { return; }
				const float Grain = Hash01(uint32_t(T), Speck, 5u);
				const float Mottle = 0.5f + 0.5f * Noise(LX * 3.0f + 8.0f, LY * 3.0f + 8.0f, 64, Speck);
				G.Put(T, Ground + Tall * P, Base * (0.8f + 0.25f * Mottle + 0.15f * Grain), S.Rough + 0.1f * (Grain - 0.5f));
			});
		}
	}

	struct BladeSet
	{
		int Count = 10000;
		float MinLen = 0.04f, MaxLen = 0.1f;
		float Width = 0.0035f;
		float Lift = 0.02f;   // how high the middle of a blade arches
		float Curve = 0.6f;
		Rgb Root, TipA, TipB;
		float Rough = 0.6f;
		uint32_t Seed = 1;
		float Clump = 0.0f;   // 0 even, 1 in tufts
	};

	/** Grass blades, needles and stems: tapered strips with a fold along the middle. */
	inline void LayBlades(Canvas& G, const BladeSet& S)
	{
		Random Rnd(S.Seed);
		const float T = G.Texel();
		float TuftX = 0.0f, TuftY = 0.0f;
		for (int I = 0; I < S.Count; ++I)
		{
			if (I % 24 == 0)
			{
				TuftX = Rnd.Next() * G.TileM;
				TuftY = Rnd.Next() * G.TileM;
			}
			float X = Rnd.Next() * G.TileM, Y = Rnd.Next() * G.TileM;
			const float SpreadX = Rnd.Range(-1.0f, 1.0f), SpreadY = Rnd.Range(-1.0f, 1.0f);
			float A = Rnd.Next() * 2.0f * Pi;
			if (S.Clump > 0.0f && Rnd.Next() < S.Clump)
			{
				X = TuftX + 0.35f * S.MaxLen * SpreadX;
				Y = TuftY + 0.35f * S.MaxLen * SpreadY;
				A = std::atan2(SpreadY, SpreadX) + Rnd.Range(-0.5f, 0.5f);
			}
			const float Len = Rnd.Range(S.MinLen, S.MaxLen);
			const float Turn = Rnd.Range(-1.0f, 1.0f) * S.Curve / Len;
			const float Lift = S.Lift * Rnd.Range(0.4f, 1.0f);
			const float Width = S.Width * Rnd.Range(0.7f, 1.2f);
			const Rgb Tip = Lerp(S.TipA, S.TipB, Rnd.Next()) * Rnd.Range(0.8f, 1.2f);
			const float Ground = G.HeightAt(X, Y);
			const int Steps = std::max(2, int(Len / (0.7f * T)));
			for (int K = 0; K <= Steps; ++K)
			{
				const float Q = float(K) / float(Steps);
				const float CA = std::cos(A), SA = std::sin(A);
				const float Half = std::max(0.5f * Width * std::min(1.0f, 3.0f * (1.0f - Q)), 0.35f * T);
				const float Z = Ground + Lift * 4.0f * Q * (1.0f - 0.8f * Q) * 0.6f;
				const int Across = std::max(1, int(std::ceil(Half / (0.6f * T))));
				for (int J = -Across; J <= Across; ++J)
				{
					const float W = float(J) / float(Across);
					const float PX = X - SA * W * Half, PY = Y + CA * W * Half;
					const float Fold = 0.35f * Half * std::fabs(W);
					G.Put(G.At(int(std::floor(PX / T)), int(std::floor(PY / T))), Z + Fold,
						Lerp(S.Root, Tip, Smooth(0.0f, 0.55f, Q)) * (0.85f + 0.2f * std::fabs(W)), S.Rough);
				}
				X += CA * Len / float(Steps);
				Y += SA * Len / float(Steps);
				A += Turn * Len / float(Steps);
			}
		}
	}

	struct LeafSet
	{
		int Count = 1500;
		float MinLen = 0.03f, MaxLen = 0.08f;
		Rgb A, B, D;          // three colours: fresh, dry, rotten
		float Curl = 0.25f;
		uint32_t Seed = 1;
	};

	inline void LayLeaves(Canvas& G, const LeafSet& S)
	{
		Random Rnd(S.Seed);
		for (int I = 0; I < S.Count; ++I)
		{
			const float X = Rnd.Next() * G.TileM, Y = Rnd.Next() * G.TileM;
			const float Len = Rnd.Range(S.MinLen, S.MaxLen), Half = 0.5f * Len;
			const float Wide = Rnd.Range(0.45f, 0.8f);
			const float A = Rnd.Next() * 2.0f * Pi, CA = std::cos(A), SA = std::sin(A);
			const float Curl = S.Curl * Rnd.Range(-0.4f, 1.0f), TX = Rnd.Range(-0.12f, 0.12f), TY = Rnd.Range(-0.2f, 0.2f);
			const int Lobes = Rnd.Next() < 0.45f ? 4 : 0;
			const float Mix = Rnd.Next();
			const Rgb Base = (Mix < 0.5f ? Lerp(S.A, S.B, Mix * 2.0f) : Lerp(S.B, S.D, Mix * 2.0f - 1.0f)) * Rnd.Range(0.75f, 1.25f);
			const float Ground = G.HeightAt(X, Y) + 0.002f;
			const uint32_t Spot = S.Seed * 17u + uint32_t(I);
			G.Around(X, Y, Half, [&](float DX, float DY, size_t T)
			{
				const float LX = (DX * CA + DY * SA) / Half, LY = (DY * CA - DX * SA) / Half;
				if (LX <= -1.0f || LX >= 1.0f) { return; }
				const float Q = 0.5f * (LX + 1.0f);
				float Edge = Wide * std::pow(std::sin(Pi * std::pow(Q, 0.75f)), 0.8f);
				if (Lobes > 0) { Edge *= 0.72f + 0.28f * std::fabs(std::sin(Q * Pi * float(Lobes))); }
				const float E = std::fabs(LY) / std::max(Edge, 1e-3f);
				const bool bStem = LX < -0.75f && std::fabs(LY) < 0.035f;
				if (E >= 1.0f && !bStem) { return; }
				const float Rib = std::exp(-std::fabs(LY) * 40.0f);
				const float VeinPhase = (Q * 8.0f - std::fabs(LY) * 3.0f);
				const float Vein = std::exp(-std::fabs(VeinPhase - std::floor(VeinPhase) - 0.5f) * 14.0f) * (1.0f - Rib);
				const float Z = Ground + Half * (Curl * (LY * LY + 0.25f * LX * LX) + TX * LX + TY * LY) + 0.0006f * (Rib + 0.5f * Vein);
				const float Blotch = 0.5f + 0.5f * Noise(LX * 4.0f + 8.0f, LY * 4.0f + 8.0f, 64, Spot);
				const Rgb Col = Base * (0.72f + 0.4f * Blotch) * (1.0f + 0.35f * Rib + 0.15f * Vein) * (1.0f - 0.25f * Smooth(0.75f, 1.0f, E));
				G.Put(T, Z, Col, 0.62f + 0.2f * Blotch);
			});
		}
	}

	/** Twigs: bent round sticks with bark. */
	inline void LayTwigs(Canvas& G, int Count, float MinLen, float MaxLen, float Radius, const Rgb& A, const Rgb& B, uint32_t Seed)
	{
		Random Rnd(Seed);
		const float T = G.Texel();
		for (int I = 0; I < Count; ++I)
		{
			float X = Rnd.Next() * G.TileM, Y = Rnd.Next() * G.TileM, Dir = Rnd.Next() * 2.0f * Pi;
			const float Len = Rnd.Range(MinLen, MaxLen), Rad = Radius * Rnd.Range(0.5f, 1.3f);
			const Rgb Base = Lerp(A, B, Rnd.Next());
			const float Ground = G.HeightAt(X, Y);
			const int Steps = std::max(2, int(Len / (0.6f * T)));
			const int Kink = std::max(4, Steps / 5);
			for (int K = 0; K < Steps; ++K)
			{
				if (K % Kink == 0) { Dir += Rnd.Range(-0.35f, 0.35f); }
				const float Q = float(K) / float(Steps), R = std::max(Rad * (1.0f - 0.6f * Q), 0.5f * T);
				const float CA = std::cos(Dir), SA = std::sin(Dir);
				const int Across = std::max(1, int(std::ceil(R / (0.6f * T))));
				for (int J = -Across; J <= Across; ++J)
				{
					const float W = float(J) / float(Across);
					const float Bark = Hash01(uint32_t(K / 3), uint32_t(J + 64), Seed + uint32_t(I));
					G.Put(G.At(int(std::floor((X - SA * W * R) / T)), int(std::floor((Y + CA * W * R) / T))),
						Ground + R * (0.6f + std::sqrt(std::max(0.0f, 1.0f - W * W))) - 0.15f * R * Bark, Base * (0.7f + 0.5f * Bark), 0.85f);
				}
				X += CA * Len / float(Steps);
				Y += SA * Len / float(Steps);
			}
		}
	}

	// ------------------------------------------------------------------------------------------
	// Base surfaces
	// ------------------------------------------------------------------------------------------

	struct RockLook
	{
		Rgb Fresh, Stain, Dark;
		float Relief = 0.10f;   // metres, large shapes
		float Facet = 0.05f;    // metres, broken faces
		int Blocks = 5;         // big faces across the tile
		float Crack = 0.02f;    // metres deep
		float Grain = 0.0012f;  // metres
		float Speckle = 0.25f;  // mineral grains in the colour
		float Pits = 0.0f;      // metres, gas bubbles
		float Smoothness = 0.0f;
		float Lichen = 0.0f;
		Rgb LichenColour;
		float Rough = 0.8f;
	};

	/** Weathered rock: broken slabs overlapping at three sizes, worn by erosion, with fractures that
	 *  wander (level lines of noise, not cells), gas bubbles, mineral grain, stains and lichen. */
	inline void Rock(Canvas& G, const RockLook& L, uint32_t Seed)
	{
		// Slabs: tilted plates cut by random planes. Only their relief is kept.
		G.Each([&](float U, float V, size_t I) { G.H[I] = L.Relief * Fbm(U, V, 3, 5, Seed + 3u, 0.45f); });
		const float Solid = 1.0f - L.Smoothness;
		Random Rnd(Seed + 11u);
		float Size = G.TileM / float(L.Blocks), Step = L.Facet * Solid;
		for (int O = 0; O < 3; ++O)
		{
			const int Count = int(2.6f * G.TileM * G.TileM / (Size * Size));
			for (int K = 0; K < Count && Step > 1e-5f; ++K)
			{
				const float X = Rnd.Next() * G.TileM, Y = Rnd.Next() * G.TileM, Rad = Size * Rnd.Range(0.45f, 1.1f);
				float PX[7], PY[7], PD[7];
				for (int J = 0; J < 7; ++J)
				{
					const float A = (float(J) + Rnd.Range(-0.4f, 0.4f)) / 7.0f * 2.0f * Pi;
					PX[J] = std::cos(A);
					PY[J] = std::sin(A);
					PD[J] = Rnd.Range(0.45f, 0.9f);
				}
				const float TX = Rnd.Range(-0.7f, 0.7f) * Step / Rad, TY = Rnd.Range(-0.7f, 0.7f) * Step / Rad;
				const float Top = Step * Rnd.Range(0.25f, 0.9f), Bevel = Rnd.Range(1.5f, 6.0f);
				const uint32_t Wob = Seed + 500u + uint32_t(K);
				G.Around(X, Y, Rad, [&](float DX, float DY, size_t T)
				{
					const float LX = DX / Rad, LY = DY / Rad;
					if (LX * LX + LY * LY >= 1.0f) { return; }
					float In = 1.0f;
					for (int J = 0; J < 7; ++J) { In = std::min(In, PD[J] - LX * PX[J] - LY * PY[J]); }
					In += 0.07f * Noise(LX * 5.0f + 8.0f, LY * 5.0f + 8.0f, 64, Wob);
					if (In <= 0.0f) { return; }
					// Lies on the slope of the rock below it: raises, never digs.
					G.H[T] += std::max(0.0f, std::min(Top, In * Bevel * Step) + TX * DX + TY * DY) * 0.75f;
				});
			}
			Size *= 0.36f;
			Step *= 0.40f;
		}
		const std::vector<float> Broad = Blur(G.H, G.N, std::max(1, int(0.12f / G.Texel())));
		G.Each([&](float U, float V, size_t I)
		{
			const float WU = U + 0.03f * Fbm(U, V, 4, 4, Seed + 1u), WV = V + 0.03f * Fbm(U, V, 4, 4, Seed + 2u);
			const float Rugged = Fbm(U, V, 40, 5, Seed + 5u, 0.62f);
			const float Coarse = Fbm(WU, WV, 11, 4, Seed + 12u, 0.55f);
			const float Speck = Hash01(uint32_t(I), 3u, Seed);
			float H = G.H[I] + L.Grain * (7.0f * Coarse + 4.0f * Rugged + 0.7f * (Speck - 0.5f));
			// Fractures follow level lines of warped noise and fade in and out along their length.
			float CrackK = 0.0f;
			for (int O = 0; O < 2 && L.Crack > 0.0f; ++O)
			{
				const int P = O == 0 ? 3 : 8;
				const float Line = std::fabs(Fbm(WU, WV, P, 5, Seed + 60u + uint32_t(O), 0.5f));
				const float Open = Smooth(0.05f, 0.5f, Noise(U * float(P + 2), V * float(P + 2), P + 2, Seed + 64u + uint32_t(O)));
				CrackK = std::max(CrackK, Open * (1.0f - Smooth(0.0f, O == 0 ? 0.007f : 0.009f, Line)) * (O == 0 ? 1.0f : 0.45f));
			}
			float Pit = 0.0f;
			if (L.Pits > 0.0f)
			{
				const float Zone = Smooth(-0.35f, 0.35f, Fbm(U, V, 5, 4, Seed + 79u));
				for (int O = 0; O < 3; ++O)
				{
					const int PP = 110 << O;
					const CellHit C = Cells(U * float(PP) + 0.35f * Rugged, V * float(PP), PP, Seed + 80u + uint32_t(O));
					const float Q = float(C.Id & 255u) / 255.0f, Hole = 0.42f * Q * Q * Zone;
					if (Hole > 0.06f) { Pit = std::max(Pit, (1.0f - Smooth(0.55f * Hole, Hole, C.F1)) / float(1 << O)); }
				}
				H -= L.Pits * Pit;
			}
			H -= L.Crack * CrackK;
			// Edges are worn pale, hollows hold dirt.
			const float Edge = std::max(-1.0f, std::min(1.0f, (G.H[I] - Broad[I]) / std::max(0.35f * L.Facet, 0.002f)));
			const float Stain = Smooth(-0.3f, 0.45f, Fbm(WU, WV, 5, 7, Seed + 6u, 0.62f) - 0.18f * Edge);
			Rgb C = Lerp(L.Fresh, L.Stain, Stain) * (1.0f + 0.14f * Edge + 0.22f * Rugged + 0.10f * Coarse);
			if (L.Speckle > 0.0f)
			{
				// Mineral grains with ragged outlines, two sizes.
				const CellHit M1 = Cells(U * 620.0f + 0.5f * Rugged, V * 620.0f, 620, Seed + 90u);
				const CellHit M2 = Cells(U * 1300.0f, V * 1300.0f, 1300, Seed + 91u);
				const float A = float(M1.Id & 1023u) / 1023.0f, B = float(M2.Id & 1023u) / 1023.0f;
				C = C * (1.0f + L.Speckle * ((A < 0.14f ? -1.1f : (A > 0.86f ? 0.9f : 0.0f)) + (B < 0.2f ? -0.7f : (B > 0.8f ? 0.6f : 0.0f))));
			}
			C = Lerp(C, L.Dark, Saturate(CrackK * 0.85f + Pit * 0.5f));
			float R = L.Rough + 0.08f * Rugged - 0.04f * Edge;
			if (L.Lichen > 0.0f)
			{
				// Rosettes: round-edged spots inside larger colonies, never on worn edges.
				const float Colony = Fbm(U, V, 7, 4, Seed + 7u, 0.55f);
				const CellHit Spot = Cells(U * 60.0f + 0.5f * Rugged, V * 60.0f + 0.4f * Coarse, 60, Seed + 8u);
				const float Big = 0.25f + 0.45f * float(Spot.Id & 255u) / 255.0f;
				const float K = (1.0f - Smooth(0.8f * Big, Big, Spot.F1)) * Smooth(0.35f - 0.7f * L.Lichen, 0.6f - 0.7f * L.Lichen, Colony) * (1.0f - CrackK);
				C = Lerp(C, L.LichenColour * (0.7f + 0.45f * Speck + 0.3f * Smooth(0.5f, 1.0f, Spot.F1 / Big)), 0.7f * K);
				H += 0.0008f * K * (0.5f + Speck);
				R = Lerp(R, 0.95f, K);
			}
			G.H[I] = H;
			G.C[I] = C;
			G.R[I] = Saturate(R);
		});
	}

	struct SoilLook
	{
		Rgb A, B;
		float Relief = 0.03f;  // metres, hollows and rises
		float Clods = 0.006f;  // metres, crumbs
		int CrumbCells = 90;
		float Rough = 0.92f;
	};

	/** Loose ground: soft relief broken into crumbs of three sizes. */
	inline void Soil(Canvas& G, const SoilLook& L, uint32_t Seed)
	{
		G.Each([&](float U, float V, size_t I)
		{
			const float Big = Fbm(U, V, 4, 5, Seed + 1u);
			const float Fine = Fbm(U, V, 40, 5, Seed + 2u, 0.62f);
			const float WU = U + 0.004f * Noise(U * 50.0f, V * 50.0f, 50, Seed + 3u), WV = V + 0.004f * Noise(U * 50.0f, V * 50.0f, 50, Seed + 4u);
			float Crumb = 0.0f, Amp = 1.0f, Total = 0.0f;
			int P = L.CrumbCells;
			for (int O = 0; O < 3; ++O)
			{
				const CellHit C = Cells(WU * float(P), WV * float(P), P, Seed + 10u + uint32_t(O));
				const float Size = float(C.Id & 255u) / 255.0f;
				Crumb += Amp * Size * std::sqrt(std::max(0.0f, 1.0f - C.F1 * C.F1 * 2.2f));
				Total += Amp;
				Amp *= 0.55f;
				P *= 2;
			}
			Crumb /= Total;
			const float Grain = Hash01(uint32_t(I), 9u, Seed);
			G.H[I] = L.Relief * Big + L.Clods * (Crumb + 0.7f * Fine) + 0.0006f * Grain;
			const float Mix = Saturate(0.5f + 0.7f * Fbm(U, V, 7, 6, Seed + 5u, 0.6f));
			G.C[I] = Lerp(L.A, L.B, Mix) * (0.78f + 0.3f * Crumb + 0.18f * Fine + 0.16f * Grain);
			G.R[I] = Saturate(L.Rough + 0.05f * Fine);
		});
	}

	/** Wind ripples with forks, over low drifts, in grains of slightly different colours. */
	inline void Sand(Canvas& G, const Rgb& A, const Rgb& B, const Rgb& Mineral, float RippleM, int Ripples, uint32_t Seed)
	{
		G.Each([&](float U, float V, size_t I)
		{
			const float Drift = Fbm(U, V, 3, 4, Seed + 1u);
			const float Bend = 0.055f * Fbm(U, V, 3, 3, Seed + 2u) + 0.008f * Noise(U * 14.0f, V * 14.0f, 14, Seed + 3u);
			const float Phase = (U + Bend) * float(Ripples) + V * 3.0f;
			const float F = Phase - std::floor(Phase);
			// Gentle windward side, steeper lee side.
			const float Wave = F < 0.68f ? Smooth(0.0f, 0.68f, F) : 1.0f - Smooth(0.68f, 1.0f, F);
			const float Strength = 0.25f + 0.75f * Smooth(-0.35f, 0.35f, Fbm(U, V, 4, 3, Seed + 4u));
			const float G1 = Hash01(uint32_t(I), 1u, Seed), G2 = Hash01(uint32_t(I), 2u, Seed);
			const float Clump = Fbm(U, V, 160, 3, Seed + 5u, 0.7f);
			G.H[I] = 0.018f * Drift + RippleM * Wave * Strength + 0.0007f * Clump + 0.0007f * G1;
			Rgb C = Lerp(A, B, Saturate(0.45f + 0.35f * Drift + 0.2f * Clump + 0.25f * (Wave - 0.5f) * Strength));
			C = C * (0.86f + 0.28f * G1);
			C = Lerp(C, Mineral, G2 > 0.955f ? 0.65f : 0.0f);
			// Heavier dark grains gather in the troughs.
			C = Lerp(C, Mineral, 0.16f * (1.0f - Wave) * Strength * Smooth(0.0f, 0.5f, Clump + 0.3f));
			G.C[I] = C;
			G.R[I] = 0.86f + 0.1f * (G2 - 0.5f);
		});
	}

	inline void Snow(Canvas& G, float Grit, uint32_t Seed)
	{
		G.Each([&](float U, float V, size_t I)
		{
			const float Drift = Fbm(U, V, 2, 4, Seed + 1u, 0.4f);
			const float Crust = Fbm(U + 0.02f * Drift, V, 14, 5, Seed + 2u, 0.5f);
			const float Ridge = 1.0f - std::fabs(Fbm(U, V + 0.03f * Drift, 5, 4, Seed + 3u));
			const float Fine = Fbm(U, V, 200, 3, Seed + 4u, 0.7f);
			const float G1 = Hash01(uint32_t(I), 1u, Seed), G2 = Hash01(uint32_t(I), 2u, Seed);
			G.H[I] = 0.07f * Drift + 0.022f * Ridge * Ridge * Ridge + 0.007f * Crust + 0.0016f * Fine + 0.0012f * G1;
			G.C[I] = Rgb{0.80f, 0.83f, 0.87f} * (0.95f + 0.05f * Crust + 0.05f * (G1 - 0.5f)) * (1.0f - Grit * Smooth(0.2f, 0.7f, Fine));
			G.R[I] = G2 > 0.985f ? 0.12f : 0.62f + 0.12f * Fine; // facing crystals glint
		});
	}

	inline void IceSheet(Canvas& G, uint32_t Seed)
	{
		G.Each([&](float U, float V, size_t I)
		{
			const float WU = U + 0.025f * Fbm(U, V, 5, 4, Seed + 1u), WV = V + 0.025f * Fbm(U, V, 5, 4, Seed + 2u);
			const CellHit A = Cells(WU * 4.0f, WV * 4.0f, 4, Seed + 3u), B = Cells(WU * 13.0f, WV * 13.0f, 13, Seed + 4u);
			const float Crack = std::max(1.0f - Smooth(0.0f, 0.010f, A.Edge), 0.6f * (1.0f - Smooth(0.0f, 0.02f, B.Edge)) * Smooth(0.0f, 0.4f, Noise(U * 5.0f, V * 5.0f, 5, Seed + 5u)));
			const float Halo = std::exp(-A.Edge * 16.0f);
			const float Cloud = Smooth(-0.3f, 0.6f, Fbm(U, V, 4, 7, Seed + 6u, 0.6f));
			const CellHit Bub = Cells(U * 90.0f, V * 90.0f, 90, Seed + 7u);
			const float Bubble = (1.0f - Smooth(0.10f, 0.16f, Bub.F1)) * (float(Bub.Id & 255u) > 170.0f ? 1.0f : 0.0f) * Cloud;
			const float Frost = Smooth(0.15f, 0.55f, Fbm(U, V, 9, 6, Seed + 8u, 0.65f));
			G.H[I] = 0.02f * Fbm(U, V, 3, 3, Seed + 9u) + 0.0025f * Fbm(U, V, 24, 4, Seed + 10u) - 0.012f * Crack + 0.0012f * Frost * Hash01(uint32_t(I), 1u, Seed);
			Rgb C = Lerp(Srgb(104, 158, 186), Srgb(188, 214, 226), Cloud);
			C = Lerp(C, Srgb(226, 236, 240), Saturate(0.55f * Halo + 0.8f * Crack + 0.7f * Bubble + 0.6f * Frost));
			G.C[I] = C;
			G.R[I] = Saturate(0.08f + 0.12f * Cloud + 0.4f * Frost + 0.45f * Crack);
		});
	}

	/** Ground split into plates (clay, permafrost) or grown into ridges (salt, with a negative depth). */
	inline void Plates(Canvas& G, int Across, float Depth, float Width, float CurlM, const Rgb& Gap, uint32_t Seed)
	{
		G.Each([&](float U, float V, size_t I)
		{
			const float WU = U + 0.014f * Fbm(U, V, 10, 4, Seed + 1u), WV = V + 0.014f * Fbm(U, V, 10, 4, Seed + 2u);
			const CellHit A = Cells(WU * float(Across), WV * float(Across), Across, Seed + 3u);
			const CellHit B = Cells(WU * float(Across * 3), WV * float(Across * 3), Across * 3, Seed + 4u);
			const float Some = float(A.Id & 255u) > 120.0f ? 1.0f : 0.0f;
			const float K = std::max(1.0f - Smooth(0.35f * Width, Width, A.Edge), 0.55f * Some * (1.0f - Smooth(0.5f * Width, 1.6f * Width, B.Edge)));
			G.H[I] += CurlM * std::exp(-A.Edge * 9.0f) * (1.0f - K) - Depth * K + 0.25f * CurlM * (float((A.Id >> 8) & 255u) / 255.0f - 0.5f);
			G.C[I] = Lerp(G.C[I] * (0.88f + 0.24f * float((A.Id >> 16) & 255u) / 255.0f), Gap, 0.85f * K);
		});
	}

	/** Moss: uneven cushions of tiny upright shoots. */
	inline void Moss(Canvas& G, const Rgb& Deep, const Rgb& Lit, float Cover, uint32_t Seed)
	{
		G.Each([&](float U, float V, size_t I)
		{
			const float Patch = Fbm(U, V, 6, 7, Seed + 1u, 0.62f);
			const float K = Smooth(0.35f - Cover, 0.6f - Cover, Patch);
			if (K <= 0.0f) { return; }
			const float Lump = Fbm(U, V, 13, 5, Seed + 2u, 0.55f), Small = Fbm(U, V, 70, 3, Seed + 3u, 0.6f);
			const float WU = U + 0.0012f * Small;
			const CellHit Shoot = Cells(WU * 340.0f, V * 340.0f, 340, Seed + 4u);
			const CellHit Low = Cells(WU * 560.0f, V * 560.0f, 560, Seed + 5u);
			// Six-pointed shoots, brightest at the tips; shorter ones between them.
			const float Turn = float(Shoot.Id & 63u) * 0.1f, Tall = 0.45f + 0.55f * float((Shoot.Id >> 8) & 255u) / 255.0f;
			const float Star = 0.6f + 0.4f * std::cos(6.0f * std::atan2(Shoot.DY, Shoot.DX) + Turn);
			const float Tip = std::max(Tall * Saturate(1.0f - Shoot.F1 * (2.1f - Star)), 0.5f * Saturate(1.0f - 1.6f * Low.F1));
			const float Z = G.H[I] + K * (0.030f * Lump + 0.008f * Small + 0.006f * Tip + 0.012f);
			const float Dry = Smooth(0.1f, 0.6f, Fbm(U, V, 9, 5, Seed + 6u, 0.6f));
			Rgb C = Lerp(Deep, Lit, Saturate(0.12f + 0.75f * Tip + 0.35f * Lump + 0.15f * Small));
			C = Lerp(C, Rgb{C.R * 1.35f + 0.012f, C.G * 0.95f, C.B * 0.9f}, 0.7f * Dry);
			G.H[I] = Z;
			G.C[I] = Lerp(G.C[I], C, Smooth(0.1f, 0.5f, K));
			G.R[I] = Lerp(G.R[I], 0.9f, K);
		});
	}

	/** Bowl-shaped pits with a raised rim: micrometeorite marks in lunar dust. */
	inline void Craterlets(Canvas& G, int Count, float MinR, float MaxR, uint32_t Seed)
	{
		Random Rnd(Seed);
		for (int I = 0; I < Count; ++I)
		{
			const float X = Rnd.Next() * G.TileM, Y = Rnd.Next() * G.TileM, Q = Rnd.Next();
			const float R = MinR * std::pow(MaxR / MinR, Q * Q * Q), D = R * Rnd.Range(0.1f, 0.3f);
			G.Around(X, Y, 1.7f * R, [&](float DX, float DY, size_t T)
			{
				const float S = std::sqrt(DX * DX + DY * DY) / R;
				if (S >= 1.7f) { return; }
				G.H[T] += S < 1.0f ? D * (1.25f * S * S - 1.0f) : 0.25f * D * (1.0f - Smooth(1.0f, 1.7f, S));
			});
		}
	}

	enum class BarkKind { Ridged, Smooth, Plates, Birch };

	/** Tree bark on a 1 m tile: furrows and plates stretched along the trunk. */
	inline void Bark(Canvas& G, BarkKind Kind, const Rgb& Ridge, const Rgb& Furrow, const Rgb& Growth, uint32_t Seed)
	{
		G.Each([&](float U, float V, size_t I)
		{
			const float Fine = Fbm(U, V, 24, 5, Seed + 1u, 0.62f), Grain = Hash01(uint32_t(I), 1u, Seed);
			// Stretched noise: many cells round, few along.
			const float Warp = 0.045f * Fbm(U, V, 5, 4, Seed + 2u);
			float H = 0.0f, K = 0.0f, R = 0.9f;
			Rgb C;
			if (Kind == BarkKind::Ridged)
			{
				// Furrows follow the zero lines of noise stretched along the trunk, so ridges run, fork and join.
				const float X = (U + Warp) * 11.0f;
				const float N = 0.62f * Noise(X, V * 2.0f, 11, Seed + 3u, 2) + 0.40f * Noise(X * 2.0f, V * 5.0f, 22, Seed + 4u, 5) + 0.16f * Noise(X * 4.0f, V * 14.0f, 44, Seed + 5u, 14);
				const float Level = std::fabs(N) + 0.02f * Fine;
				const float Crack = Smooth(0.0f, 0.05f, std::fabs(Noise(X + 0.5f, V * 9.0f, 11, Seed + 6u, 9)));
				K = Smooth(0.015f, 0.26f, Level) * (0.82f + 0.18f * Crack);
				H = 0.017f * K + 0.0045f * Fine;
				C = Lerp(Furrow, Ridge * (0.85f + 0.5f * std::min(0.6f, Level)), Smooth(0.05f, 0.75f, K)) * (0.88f + 0.3f * Fine + 0.15f * Grain);
			}
			else if (Kind == BarkKind::Plates)
			{
				const int Round = 9, Along = 7;
				const CellHit A = Cells((U + Warp) * float(Round), V * float(Along) + 1.4f * Warp * float(Round), Round, Seed + 3u, Along);
				const float Edge = Smooth(0.0f, 0.16f, A.Edge + 0.05f * Fine);
				const float Split = Smooth(0.0f, 0.12f, std::fabs(Fbm(U + Warp, V, 18, 3, Seed + 4u)));
				K = Edge * (0.65f + 0.35f * Split);
				H = 0.016f * K + 0.0045f * Fine + 0.003f * float(A.Id & 255u) / 255.0f;
				C = Lerp(Furrow, Ridge * (0.8f + 0.35f * float((A.Id >> 8) & 255u) / 255.0f), Smooth(0.1f, 0.8f, K)) * (0.88f + 0.3f * Fine + 0.15f * Grain);
			}
			else
			{
				const float Lines = Fbm(U, V, 60, 3, Seed + 5u);
				H = 0.003f * Fbm(U, V, 6, 5, Seed + 6u) + 0.0010f * Fine + 0.0006f * Lines;
				C = Lerp(Furrow, Ridge, Saturate(0.65f + 0.7f * Fbm(U, V, 5, 6, Seed + 7u, 0.6f))) * (0.92f + 0.16f * Fine + 0.08f * Grain);
				R = 0.75f;
				// Short level slits (lenticels); on birch they are long, black and curl the bark.
				const int P = Kind == BarkKind::Birch ? 9 : 16;
				const CellHit A = Cells(U * float(P) + 0.3f * Fine, V * float(P * 3), P, Seed + 8u, P * 3);
				const float Q = float(A.Id & 255u) / 255.0f;
				const float Slit = (1.0f - Smooth(0.05f, 0.16f, std::fabs(A.DY))) * (1.0f - Smooth(0.25f + 0.3f * Q, 0.35f + 0.35f * Q, std::fabs(A.DX))) * (Q > 0.45f ? 1.0f : 0.0f);
				H -= (Kind == BarkKind::Birch ? 0.0022f : 0.0010f) * Slit;
				C = Lerp(C, Kind == BarkKind::Birch ? Srgb(44, 38, 34) : Furrow * 0.6f, 0.85f * Slit);
				if (Kind == BarkKind::Birch)
				{
					const float Scar = Smooth(0.32f, 0.5f, Fbm(U, V, 3, 6, Seed + 9u, 0.62f));
					H += 0.005f * Scar * (0.5f + Fine);
					C = Lerp(C, Srgb(56, 48, 42) * (0.8f + 0.5f * Fine), Scar);
				}
			}
			const float Moss = 0.55f * Smooth(0.2f, 0.55f, Fbm(U, V, 4, 6, Seed + 10u, 0.62f));
			G.H[I] = H + 0.0004f * Grain;
			G.C[I] = Lerp(C, Growth * (0.7f + 0.5f * Grain), Moss);
			G.R[I] = R;
		});
	}

	// ------------------------------------------------------------------------------------------
	// The materials (ids from AVCore's AVTerrainMaterials.h; they never change)
	// ------------------------------------------------------------------------------------------

	constexpr int NumMaterials = 31;

	// Plant surfaces, baked behind the terrain's (AVPlantMesh.h). u runs round the trunk, v along it.
	constexpr int BarkRidged = 31, BarkSmooth = 32, BarkPlates = 33, BarkBirch = 34;
	constexpr int NumSurfaces = 35;

	/** Raise when any surface changes: setup scripts bake again when it differs. */
	constexpr int Version = 3;

	/** Tile size, metres. Each divides 1024 (the texture-space wrap) and matches av_terrain_layers.json. */
	inline float TileMetres(int Id)
	{
		static const float T[NumMaterials] = {4, 4, 8, 4, 4, 8, 16, 8, 4, 2, 4, 4, 8, 8, 4, 4, 4, 4, 8, 8, 4, 4, 8, 4, 4, 4, 4, 8, 4, 4, 4};
		return Id >= NumMaterials ? 1.0f : T[Id < 0 ? 0 : Id];
	}

	inline void BuildRelief(int Id, Canvas& G)
	{
		const uint32_t S = 1000u * uint32_t(Id >= BarkRidged ? Id - 1 : Id) + 7u; // bark keeps the seeds it had before id 30
		// Counts below are per square metre times the tile's area.
		const float Area = G.TileM * G.TileM;
		const auto Per = [Area](float Density) { return int(Density * Area); };
		switch (Id)
		{
		case 1: // Grass: turf seen between the instanced tufts
			Soil(G, {Srgb(74, 60, 42), Srgb(92, 76, 54), 0.035f, 0.006f, 100, 0.95f}, S);
			LayStones(G, {Per(30), 0.004f, 0.02f, 0.5f, 0.5f, Srgb(120, 112, 100), Srgb(94, 86, 74), 0.85f, S + 1u});
			LayBlades(G, {Per(1400), 0.05f, 0.13f, 0.0032f, 0.012f, 0.9f, Srgb(104, 92, 58), Srgb(150, 134, 86), Srgb(120, 104, 64), 0.8f, S + 2u, 0.0f});
			LayBlades(G, {Per(5200), 0.04f, 0.10f, 0.0036f, 0.030f, 0.8f, Srgb(42, 50, 25), Srgb(88, 102, 52), Srgb(74, 90, 42), 0.55f, S + 3u, 0.7f});
			LayBlades(G, {Per(2600), 0.05f, 0.12f, 0.0040f, 0.045f, 0.8f, Srgb(48, 58, 28), Srgb(108, 120, 64), Srgb(84, 102, 48), 0.5f, S + 4u, 0.85f});
			break;
		case 2: // Rock
			Rock(G, {Srgb(132, 127, 119), Srgb(98, 92, 82), Srgb(38, 35, 31), 0.12f, 0.09f, 5, 0.035f, 0.0014f, 0.14f, 0.0f, 0.0f, 0.42f, Srgb(150, 152, 126), 0.8f}, S);
			break;
		case 3: // Dirt
			Soil(G, {Srgb(98, 76, 54), Srgb(126, 100, 72), 0.035f, 0.008f, 80, 0.94f}, S);
			LayStones(G, {Per(420), 0.003f, 0.028f, 0.45f, 0.45f, Srgb(136, 122, 104), Srgb(98, 84, 68), 0.85f, S + 1u});
			LayTwigs(G, Per(5), 0.03f, 0.14f, 0.0022f, Srgb(92, 74, 54), Srgb(124, 106, 82), S + 2u);
			LayBlades(G, {Per(45), 0.02f, 0.07f, 0.0025f, 0.006f, 0.7f, Srgb(130, 114, 78), Srgb(160, 142, 100), Srgb(126, 108, 70), 0.8f, S + 3u, 0.0f});
			break;
		case 4: // Sand
			Sand(G, Srgb(170, 150, 114), Srgb(190, 170, 134), Srgb(92, 74, 54), 0.0075f, 38, S);
			LayStones(G, {Per(16), 0.002f, 0.012f, 0.85f, 0.4f, Srgb(204, 194, 174), Srgb(124, 108, 92), 0.6f, S + 1u});
			break;
		case 5: Snow(G, 0.0f, S); break;
		case 6: IceSheet(G, S); break;
		case 7: // Basalt
			Rock(G, {Srgb(74, 73, 75), Srgb(58, 55, 54), Srgb(20, 19, 19), 0.10f, 0.10f, 6, 0.04f, 0.0014f, 0.12f, 0.009f, 0.0f, 0.12f, Srgb(120, 116, 96), 0.78f}, S);
			break;
		case 8: // Regolith
			Soil(G, {Srgb(134, 131, 126), Srgb(152, 149, 143), 0.04f, 0.0035f, 130, 0.97f}, S);
			Craterlets(G, Per(26), 0.008f, 0.16f, S + 1u);
			LayStones(G, {Per(260), 0.002f, 0.035f, 0.12f, 0.45f, Srgb(166, 163, 156), Srgb(112, 109, 104), 0.93f, S + 2u});
			break;
		case 9: // Gravel
			Soil(G, {Srgb(92, 84, 72), Srgb(112, 102, 88), 0.012f, 0.004f, 70, 0.93f}, S);
			LayStones(G, {Per(5200), 0.004f, 0.016f, 0.55f, 0.25f, Srgb(146, 138, 126), Srgb(92, 86, 80), 0.82f, S + 1u});
			LayStones(G, {Per(1100), 0.010f, 0.042f, 0.55f, 0.25f, Srgb(158, 150, 136), Srgb(104, 98, 94), 0.78f, S + 2u});
			break;
		case 10: // Mud
			Soil(G, {Srgb(76, 60, 44), Srgb(94, 76, 56), 0.05f, 0.005f, 45, 0.55f}, S);
			LayStones(G, {Per(24), 0.004f, 0.024f, 0.7f, 0.6f, Srgb(112, 98, 82), Srgb(80, 68, 56), 0.5f, S + 1u});
			LayTwigs(G, Per(3), 0.03f, 0.16f, 0.0025f, Srgb(62, 50, 38), Srgb(84, 68, 50), S + 2u);
			break;
		case 11: // Forest floor
			Soil(G, {Srgb(54, 42, 30), Srgb(76, 60, 42), 0.05f, 0.009f, 70, 0.95f}, S);
			Moss(G, Srgb(34, 44, 18), Srgb(94, 112, 42), 0.10f, S + 1u);
			LayTwigs(G, Per(9), 0.05f, 0.30f, 0.0035f, Srgb(72, 58, 44), Srgb(108, 92, 74), S + 2u);
			LayBlades(G, {Per(2600), 0.03f, 0.08f, 0.0016f, 0.004f, 0.15f, Srgb(108, 74, 42), Srgb(142, 98, 56), Srgb(96, 66, 40), 0.75f, S + 3u, 0.0f});
			LayLeaves(G, {Per(170), 0.03f, 0.085f, Srgb(136, 98, 50), Srgb(118, 76, 42), Srgb(70, 50, 34), 0.3f, S + 4u});
			LayTwigs(G, Per(4), 0.05f, 0.22f, 0.0028f, Srgb(88, 72, 54), Srgb(124, 108, 88), S + 5u);
			LayBlades(G, {Per(700), 0.03f, 0.08f, 0.0016f, 0.005f, 0.15f, Srgb(120, 84, 48), Srgb(160, 112, 62), Srgb(110, 78, 46), 0.75f, S + 6u, 0.0f});
			break;
		case 12: // Sandstone
			Rock(G, {Srgb(180, 142, 102), Srgb(156, 108, 74), Srgb(84, 56, 38), 0.12f, 0.05f, 4, 0.022f, 0.0022f, 0.12f, 0.0f, 0.35f, 0.0f, Rgb{}, 0.88f}, S);
			break;
		case 13: // Limestone
			Rock(G, {Srgb(180, 174, 160), Srgb(150, 142, 126), Srgb(78, 72, 62), 0.12f, 0.06f, 5, 0.035f, 0.0016f, 0.07f, 0.005f, 0.2f, 0.25f, Srgb(120, 118, 104), 0.82f}, S);
			break;
		case 14: // Clay
			Soil(G, {Srgb(158, 104, 76), Srgb(178, 124, 92), 0.02f, 0.0018f, 160, 0.9f}, S);
			Plates(G, 17, 0.028f, 0.05f, 0.007f, Srgb(72, 44, 32), S + 1u);
			LayStones(G, {Per(26), 0.003f, 0.014f, 0.4f, 0.3f, Srgb(176, 136, 108), Srgb(126, 88, 66), 0.88f, S + 2u});
			break;
		case 15: // Ash
			Soil(G, {Srgb(74, 72, 73), Srgb(94, 91, 90), 0.05f, 0.0024f, 170, 0.97f}, S);
			LayStones(G, {Per(300), 0.002f, 0.024f, 0.3f, 0.45f, Srgb(58, 54, 54), Srgb(116, 108, 104), 0.92f, S + 1u});
			break;
		case 16: // Silt
			Sand(G, Srgb(116, 110, 90), Srgb(134, 128, 106), Srgb(74, 70, 56), 0.0055f, 30, S);
			LayStones(G, {Per(36), 0.002f, 0.014f, 0.8f, 0.5f, Srgb(156, 150, 134), Srgb(92, 88, 76), 0.65f, S + 1u});
			break;
		case 17: // Dark regolith
			Soil(G, {Srgb(78, 77, 78), Srgb(94, 92, 92), 0.04f, 0.0035f, 130, 0.97f}, S);
			Craterlets(G, Per(22), 0.008f, 0.14f, S + 1u);
			LayStones(G, {Per(320), 0.002f, 0.04f, 0.1f, 0.45f, Srgb(104, 101, 100), Srgb(60, 58, 60), 0.92f, S + 2u});
			break;
		case 18: // Crystal
			Rock(G, {Srgb(150, 112, 206), Srgb(104, 70, 166), Srgb(48, 28, 84), 0.08f, 0.22f, 9, 0.0f, 0.0002f, 0.03f, 0.0f, 0.0f, 0.0f, Rgb{}, 0.16f}, S);
			break;
		case 19: // Salt
			Soil(G, {Srgb(222, 217, 208), Srgb(236, 232, 226), 0.015f, 0.0022f, 260, 0.8f}, S);
			Plates(G, 9, -0.028f, 0.05f, 0.004f, Srgb(242, 240, 236), S + 1u);
			break;
		case 20: // Red sand
			Sand(G, Srgb(158, 88, 54), Srgb(180, 108, 68), Srgb(84, 44, 32), 0.0095f, 32, S);
			LayStones(G, {Per(10), 0.002f, 0.014f, 0.5f, 0.4f, Srgb(170, 112, 80), Srgb(108, 66, 48), 0.85f, S + 1u});
			break;
		case 21: // Moss
			Soil(G, {Srgb(62, 50, 34), Srgb(80, 66, 46), 0.06f, 0.008f, 70, 0.95f}, S);
			LayStones(G, {Per(12), 0.01f, 0.07f, 0.5f, 0.35f, Srgb(126, 120, 108), Srgb(90, 84, 74), 0.85f, S + 1u});
			Moss(G, Srgb(30, 44, 16), Srgb(102, 126, 44), 0.75f, S + 2u);
			LayBlades(G, {Per(120), 0.02f, 0.07f, 0.0015f, 0.008f, 0.3f, Srgb(110, 82, 46), Srgb(150, 112, 62), Srgb(100, 74, 42), 0.75f, S + 3u, 0.0f});
			break;
		case 22: // Granite
			Rock(G, {Srgb(164, 154, 148), Srgb(134, 122, 114), Srgb(56, 50, 46), 0.13f, 0.05f, 4, 0.028f, 0.0016f, 0.38f, 0.0f, 0.35f, 0.34f, Srgb(104, 108, 92), 0.76f}, S);
			break;
		case 23: // Permafrost
			Soil(G, {Srgb(112, 106, 94), Srgb(136, 132, 122), 0.045f, 0.006f, 80, 0.9f}, S);
			Moss(G, Srgb(54, 52, 30), Srgb(122, 114, 66), 0.02f, S + 1u);
			LayStones(G, {Per(240), 0.004f, 0.045f, 0.3f, 0.45f, Srgb(150, 148, 142), Srgb(104, 100, 94), 0.85f, S + 2u});
			Plates(G, 5, 0.03f, 0.03f, 0.008f, Srgb(150, 158, 164), S + 3u);
			break;
		case 24: // Sky loam
			Soil(G, {Srgb(66, 82, 66), Srgb(84, 104, 82), 0.05f, 0.008f, 70, 0.93f}, S);
			Moss(G, Srgb(34, 74, 52), Srgb(112, 174, 122), 0.55f, S + 1u);
			LayStones(G, {Per(30), 0.004f, 0.03f, 0.7f, 0.4f, Srgb(170, 190, 180), Srgb(110, 134, 122), 0.7f, S + 2u});
			break;
		case 25: // Pumice
			Rock(G, {Srgb(186, 179, 168), Srgb(158, 148, 136), Srgb(92, 84, 76), 0.09f, 0.03f, 6, 0.012f, 0.0024f, 0.10f, 0.016f, 0.3f, 0.0f, Rgb{}, 0.95f}, S);
			break;
		case 26: // Masonry: the face of the blocks (the shader draws courses and joints)
			Rock(G, {Srgb(172, 163, 148), Srgb(138, 128, 112), Srgb(70, 62, 52), 0.012f, 0.007f, 6, 0.006f, 0.0014f, 0.10f, 0.003f, 0.3f, 0.36f, Srgb(118, 120, 94), 0.86f}, S);
			break;
		case 27: // Dark monolith
			Rock(G, {Srgb(44, 43, 49), Srgb(36, 35, 40), Srgb(18, 17, 20), 0.006f, 0.001f, 4, 0.0f, 0.00015f, 0.16f, 0.0f, 0.6f, 0.0f, Rgb{}, 0.30f}, S);
			break;
		case 28: // Sandstone blocks
			Rock(G, {Srgb(184, 146, 106), Srgb(158, 116, 80), Srgb(96, 66, 44), 0.014f, 0.006f, 5, 0.005f, 0.0022f, 0.11f, 0.003f, 0.4f, 0.0f, Rgb{}, 0.9f}, S);
			break;
		case 30: // Dry grass: straw and a little olive over bare earth
			Soil(G, {Srgb(96, 76, 52), Srgb(120, 98, 68), 0.035f, 0.006f, 90, 0.95f}, S);
			LayStones(G, {Per(90), 0.004f, 0.022f, 0.5f, 0.5f, Srgb(134, 122, 104), Srgb(100, 88, 72), 0.85f, S + 1u});
			LayBlades(G, {Per(3400), 0.05f, 0.14f, 0.0030f, 0.014f, 0.9f, Srgb(110, 94, 58), Srgb(168, 146, 92), Srgb(128, 108, 66), 0.8f, S + 2u, 0.1f});
			LayBlades(G, {Per(1500), 0.04f, 0.10f, 0.0034f, 0.026f, 0.8f, Srgb(70, 70, 36), Srgb(122, 116, 64), Srgb(98, 96, 52), 0.6f, S + 3u, 0.6f});
			LayBlades(G, {Per(1700), 0.05f, 0.13f, 0.0036f, 0.040f, 0.8f, Srgb(122, 104, 64), Srgb(182, 160, 106), Srgb(140, 120, 74), 0.7f, S + 4u, 0.6f});
			break;
		case BarkRidged: Bark(G, BarkKind::Ridged, Srgb(114, 100, 84), Srgb(66, 56, 46), Srgb(98, 104, 74), S); break;
		case BarkSmooth: Bark(G, BarkKind::Smooth, Srgb(138, 128, 114), Srgb(102, 92, 80), Srgb(110, 118, 88), S); break;
		case BarkPlates: Bark(G, BarkKind::Plates, Srgb(122, 94, 74), Srgb(52, 38, 30), Srgb(108, 110, 86), S); break;
		case BarkBirch: Bark(G, BarkKind::Birch, Srgb(206, 200, 190), Srgb(172, 160, 146), Srgb(168, 168, 146), S); break;
		default: // None, Water: flat
			G.Each([&](float, float, size_t I) { G.C[I] = Id == 29 ? Srgb(24, 48, 66) : Rgb{}; G.R[I] = Id == 29 ? 0.06f : 0.9f; });
			break;
		}
	}

	/** One finished layer, ready for 8-bit textures (N x N x 4 bytes each). */
	struct Layer
	{
		int N = 0;
		float DepthM = 0.0f;            // metres between height 0 and 1
		Rgb Mean;                       // average albedo, linear
		std::vector<uint8_t> ColourHeight;   // sRGB colour, height (linear) in alpha
		std::vector<uint8_t> NormalRoughAo;  // normal x, y (0.5 = flat), roughness, occlusion; all linear
	};

	inline uint8_t ToByte(float X) { return uint8_t(Saturate(X) * 255.0f + 0.5f); }

	inline Layer Bake(int Id, int N)
	{
		Canvas G(N, TileMetres(Id));
		BuildRelief(Id, G);
		// A hint of smoothing: depth-buffer edges are otherwise one texel wide and shimmer.
		{
			std::vector<float> S = G.H;
			for (int Y = 0; Y < N; ++Y)
			{
				for (int X = 0; X < N; ++X)
				{
					S[G.At(X, Y)] = 0.5f * G.H[G.At(X, Y)] + 0.125f * (G.H[G.At(X - 1, Y)] + G.H[G.At(X + 1, Y)] + G.H[G.At(X, Y - 1)] + G.H[G.At(X, Y + 1)]);
				}
			}
			G.H.swap(S);
		}
		// Occlusion: how far a point lies below its surroundings, at four sizes.
		std::vector<float> Ao(G.H.size(), 1.0f), Cavity(G.H.size(), 0.0f);
		const float Texel = G.Texel();
		for (float RadiusM : {0.004f, 0.012f, 0.04f, 0.13f})
		{
			const int Radius = std::max(1, int(RadiusM / Texel + 0.5f));
			const std::vector<float> B = Blur(G.H, N, Radius);
			for (size_t I = 0; I < Ao.size(); ++I)
			{
				const float D = (B[I] - G.H[I]) / (float(Radius) * Texel);
				Ao[I] /= 1.0f + 1.6f * std::max(D, 0.0f);
				Cavity[I] += 0.25f * D;
			}
		}
		// Height range: clip the extreme 0.05 % so that one tall stone doesn't flatten the rest.
		std::vector<float> Sorted;
		Sorted.reserve(G.H.size() / 7 + 1);
		for (size_t I = 0; I < G.H.size(); I += 7) { Sorted.push_back(G.H[I]); }
		std::sort(Sorted.begin(), Sorted.end());
		const size_t Clip = Sorted.size() / 2000;
		const float Lo = Sorted[Clip], Hi = Sorted[Sorted.size() - 1 - Clip];

		Layer Out;
		Out.N = N;
		Out.DepthM = Hi - Lo;
		Out.ColourHeight.resize(G.H.size() * 4);
		Out.NormalRoughAo.resize(G.H.size() * 4);
		double Sum[3] = {0, 0, 0};
		const float Inv = Out.DepthM > 1e-6f ? 1.0f / Out.DepthM : 0.0f;
		for (int Y = 0; Y < N; ++Y)
		{
			for (int X = 0; X < N; ++X)
			{
				const size_t I = G.At(X, Y);
				const Rgb C = G.C[I] * std::min(1.15f, std::max(0.45f, 1.0f - 0.9f * Cavity[I]));
				Sum[0] += double(C.R);
				Sum[1] += double(C.G);
				Sum[2] += double(C.B);
				const float DX = (G.H[G.At(X + 1, Y)] - G.H[G.At(X - 1, Y)]) / (2.0f * Texel);
				const float DY = (G.H[G.At(X, Y + 1)] - G.H[G.At(X, Y - 1)]) / (2.0f * Texel);
				const float L = 1.0f / std::sqrt(1.0f + DX * DX + DY * DY);
				uint8_t* A = &Out.ColourHeight[I * 4];
				uint8_t* B = &Out.NormalRoughAo[I * 4];
				A[0] = ToByte(ToSrgb(Saturate(C.R)));
				A[1] = ToByte(ToSrgb(Saturate(C.G)));
				A[2] = ToByte(ToSrgb(Saturate(C.B)));
				A[3] = Inv > 0.0f ? ToByte((G.H[I] - Lo) * Inv) : uint8_t(128);
				B[0] = ToByte(0.5f - 0.5f * DX * L);
				B[1] = ToByte(0.5f - 0.5f * DY * L);
				B[2] = ToByte(std::max(G.R[I], 0.04f));
				B[3] = ToByte(Ao[I]);
			}
		}
		const double Count = double(G.H.size());
		Out.Mean = {float(Sum[0] / Count), float(Sum[1] / Count), float(Sum[2] / Count)};
		return Out;
	}
}
