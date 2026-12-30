// Copyright AetherVoxel. All rights reserved.
//
// AVPGTerrainMap.h — a whole planet's large-scale terrain as measured data instead of noise.
//
//   Heights    equirectangular, 16 bits, sea level = code 0, MetresPerCode apart; north up, east to
//              the right, longitude 0 in the middle. Bed elevation: land, sea floor and lake floors.
//   Lakes      every inland water of three texels or more, each with one level, as runs of texels per row.
//   Moisture   a coarse 0..1 field, so forests and deserts lie where the map's author put them.
//
// Axes. The map counts longitude counter-clockwise seen from above its north pole, like Earth, in a
// right-handed frame with north = +Z. Unreal's frame is left-handed and the game's north is the -Z
// pole (Pure/AVGeographic.h), so a map place (lat, lon) lies at (cos lat cos lon, cos lat sin lon,
// -sin lat). On the ground and from space the continents then look as they do on the map, not mirrored.
//
// Sampling. Heights are Catmull-Rom interpolated: exact at texel centres, with a continuous slope.
// Coarse LODs read a box-filtered mip whose texels are not much finer than the voxels. A lake covers the
// ground below its level where the smoothed mask of its texels is above ShoreLine; a rim just outside keeps
// the generator's added detail from breaching it.
//
// File (.avmap, made by Tools/PlanetMap): the heights are coded without loss (LOCO-I prediction, adaptive
// Rice codes), in strips that decode independently. Everything here is integer or plain IEEE arithmetic
// without libm trigonometry, so all platforms make the same planet.

#pragma once

#include "Pure/AVMath.h"

#include <cmath>
#include <cstdint>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

namespace AV::PlanetGen
{
	namespace MapMath
	{
		/** atan on [0, 1] (Cephes): rational, so the same bits on every platform. */
		inline double AtanUnit(double X)
		{
			constexpr double TanPi8 = 0.41421356237309503;
			const bool bHigh = X > TanPi8;
			const double T = bHigh ? (X - 1.0) / (X + 1.0) : X;
			const double Z = T * T;
			const double Num = (((-8.750608600031904122785e-1 * Z - 1.615753718733365076637e1) * Z - 7.500855792314704667340e1) * Z
				- 1.228866684490136173410e2) * Z - 6.485021904942025371773e1;
			const double Den = ((((Z + 2.485846490142306297962e1) * Z + 1.650270098316988542046e2) * Z + 4.328810604912902668951e2) * Z
				+ 4.853903996359136964868e2) * Z + 1.945506571482613964425e2;
			const double A = T + T * Z * (Num / Den);
			return bHigh ? 0.78539816339744830962 + A : A;
		}

		/** atan2 in (-pi, pi]; 0 at the origin. */
		inline double Atan2(double Y, double X)
		{
			const double AX = X < 0.0 ? -X : X, AY = Y < 0.0 ? -Y : Y;
			if (AX == 0.0 && AY == 0.0)
			{
				return 0.0;
			}
			double A = AY <= AX ? AtanUnit(AY / AX) : 1.57079632679489661923 - AtanUnit(AX / AY);
			A = X < 0.0 ? 3.14159265358979323846 - A : A;
			return Y < 0.0 ? -A : A;
		}
	} // namespace MapMath

	/** Lossless coder of one strip of 16-bit rows. */
	namespace MapCodec
	{
		constexpr int32_t Contexts = 24;
		constexpr int32_t Escape = 24; // a unary part this long is followed by the plain 16 bits

		struct Model
		{
			uint32_t A[Contexts], N[Contexts];
			Model()
			{
				for (int32_t I = 0; I < Contexts; ++I)
				{
					A[I] = 64;
					N[I] = 1;
				}
			}
			int32_t K(int32_t C) const
			{
				int32_t Bits = 0;
				while ((N[C] << Bits) < A[C] && Bits < 15) ++Bits;
				return Bits;
			}
			void Update(int32_t C, uint32_t M)
			{
				A[C] += M;
				if (++N[C] >= 64)
				{
					A[C] >>= 1;
					N[C] >>= 1;
				}
			}
		};

		inline int32_t Abs(int32_t V) { return V < 0 ? -V : V; }

		/** Prediction from the texels to the west, north, north-west and north-east, and the activity there. */
		inline int32_t Predict(int32_t W, int32_t N, int32_t NW, int32_t NE, int32_t& OutContext)
		{
			const int32_t Act = Abs(NE - N) + Abs(N - NW) + Abs(NW - W);
			int32_t C = 0;
			for (int32_t V = Act; V > 0 && C < Contexts - 1; V = (V * 3) >> 2) ++C;
			OutContext = C;
			const int32_t Lo = W < N ? W : N, Hi = W < N ? N : W;
			return NW >= Hi ? Lo : (NW <= Lo ? Hi : W + N - NW);
		}

		inline void Neighbours(const int16_t* Row, const int16_t* Above, int32_t X, int32_t Width, int32_t& W, int32_t& N, int32_t& NW, int32_t& NE)
		{
			N = Above ? Above[X] : (X > 0 ? Row[X - 1] : 0);
			W = X > 0 ? Row[X - 1] : N;
			NW = Above && X > 0 ? Above[X - 1] : N;
			NE = Above && X + 1 < Width ? Above[X + 1] : N;
		}

		inline void Encode(const int16_t* Data, int32_t Width, int32_t Rows, std::vector<uint8_t>& Out)
		{
			Model M;
			uint64_t Acc = 0;
			int32_t Bits = 0;
			auto Put = [&](uint32_t V, int32_t Count)
			{
				Acc = (Acc << Count) | V;
				Bits += Count;
				while (Bits >= 8)
				{
					Bits -= 8;
					Out.push_back(static_cast<uint8_t>(Acc >> Bits));
				}
			};
			for (int32_t Y = 0; Y < Rows; ++Y)
			{
				const int16_t* Row = Data + static_cast<size_t>(Y) * static_cast<size_t>(Width);
				const int16_t* Above = Y > 0 ? Row - Width : nullptr;
				for (int32_t X = 0; X < Width; ++X)
				{
					int32_t W, N, NW, NE, C;
					Neighbours(Row, Above, X, Width, W, N, NW, NE);
					const int32_t P = Predict(W, N, NW, NE, C);
					const int32_t E = static_cast<int16_t>(static_cast<uint16_t>(Row[X] - P));
					const uint32_t U = E >= 0 ? static_cast<uint32_t>(E) * 2u : static_cast<uint32_t>(-E) * 2u - 1u;
					const int32_t K = M.K(C);
					const uint32_t Q = U >> K;
					if (Q < static_cast<uint32_t>(Escape))
					{
						Put((1u << (Q + 1)) - 2u, static_cast<int32_t>(Q) + 1); // Q ones, a zero
						Put(U & ((1u << K) - 1u), K);
					}
					else
					{
						Put((1u << Escape) - 1u, Escape);
						Put(static_cast<uint16_t>(Row[X]), 16);
					}
					M.Update(C, U);
				}
			}
			Put(0, 7);
		}

		inline bool Decode(const uint8_t* In, size_t Size, int32_t Width, int32_t Rows, int16_t* Data)
		{
			Model M;
			uint64_t Acc = 0;
			int32_t Bits = 0;
			size_t At = 0;
			auto Need = [&](int32_t Count)
			{
				while (Bits < Count)
				{
					Acc = (Acc << 8) | (At < Size ? In[At] : 0u);
					++At;
					Bits += 8;
				}
			};
			auto Get = [&](int32_t Count) -> uint32_t
			{
				Need(Count);
				Bits -= Count;
				return static_cast<uint32_t>((Acc >> Bits) & ((1ull << Count) - 1ull));
			};
			for (int32_t Y = 0; Y < Rows; ++Y)
			{
				int16_t* Row = Data + static_cast<size_t>(Y) * static_cast<size_t>(Width);
				const int16_t* Above = Y > 0 ? Row - Width : nullptr;
				for (int32_t X = 0; X < Width; ++X)
				{
					int32_t W, N, NW, NE, C;
					Neighbours(Row, Above, X, Width, W, N, NW, NE);
					const int32_t P = Predict(W, N, NW, NE, C);
					const int32_t K = M.K(C);
					uint32_t Q = 0;
					while (Q < static_cast<uint32_t>(Escape) && Get(1)) ++Q;
					uint32_t U;
					if (Q < static_cast<uint32_t>(Escape))
					{
						U = (Q << K) | (K > 0 ? Get(K) : 0u);
						const int32_t E = (U & 1u) ? -static_cast<int32_t>((U + 1u) >> 1) : static_cast<int32_t>(U >> 1);
						Row[X] = static_cast<int16_t>(static_cast<uint16_t>(P + E));
					}
					else
					{
						Row[X] = static_cast<int16_t>(static_cast<uint16_t>(Get(16)));
						const int32_t E = static_cast<int16_t>(static_cast<uint16_t>(Row[X] - P));
						U = E >= 0 ? static_cast<uint32_t>(E) * 2u : static_cast<uint32_t>(-E) * 2u - 1u;
					}
					M.Update(C, U);
				}
				if (At > Size + 8)
				{
					return false; // ran out of data
				}
			}
			return true;
		}
	} // namespace MapCodec

	class TerrainMap
	{
	public:
		static constexpr double MetresPerCode = 0.3125;
		/** Smoothed lake mask at the crest of a lake's rim; a lake lies where the mask is higher and the ground lower. */
		static constexpr double ShoreLine = 0.2;
		/** Where that rim ends. */
		static constexpr double RimEnd = 0.03;
		/** Lakes are indexed, and drawn, in squares of this many texels. */
		static constexpr int32_t BlockSize = 16;

		struct Header
		{
			char Magic[4];        // "AVTM"
			uint32_t Version;     // 1
			uint32_t Width, Height;
			uint32_t Strips;      // equal bands of rows
			uint32_t Lakes, Runs;
			uint32_t MoistureWidth, MoistureHeight;
			uint32_t Reserved[7];
		};
		struct LakeRun
		{
			uint16_t Row, First, Count; // texels First .. First + Count - 1 of Row
			uint16_t Lake;
		};

		struct Place
		{
			double Lon = 0.0, Down = 0.0; // radians; Down = -latitude, so it grows with the row
			double CosLat = 1.0;
			DVec3 East, South;            // unit tangents of growing Lon and Down
		};
		struct Sample
		{
			double Value = 0.0;
			DVec3 Gradient; // per radian on the unit sphere; divide by the planet's radius
		};
		/** A lake near a point. Weight: the smoothed mask of its texels, 0..1. */
		struct LakeNear
		{
			int32_t Lake = -1;
			double Weight = 0.0;
			DVec3 Gradient; // of Weight, as Sample::Gradient
		};

		int32_t Width() const { return W; }
		int32_t Height() const { return H; }
		int32_t NumLakes() const { return static_cast<int32_t>(LakeLevels.size()); }
		int16_t Code(int32_t X, int32_t Y) const { return Mips[0].Data[Index(Mips[0], X, Y)]; }
		/** Level of a lake, m on the map's own scale. */
		double LakeLevel(int32_t Lake) const { return LakeLevels[static_cast<size_t>(Lake)] * MetresPerCode; }
		double MinHeight() const { return MinCode * MetresPerCode; }
		double MaxHeight() const { return MaxCode * MetresPerCode; }

		/** Reads the file's header; false when it isn't a map. The strips are then decoded with DecodeStrip, in any order or at once. */
		bool Open(const uint8_t* Data, size_t Size, std::string* OutError = nullptr)
		{
			auto Fail = [&](const char* Why)
			{
				if (OutError) *OutError = Why;
				return false;
			};
			Header Hd;
			if (Size < sizeof(Header))
			{
				return Fail("too short");
			}
			std::memcpy(&Hd, Data, sizeof(Header));
			if (std::memcmp(Hd.Magic, "AVTM", 4) != 0 || Hd.Version != 1)
			{
				return Fail("not a terrain map of version 1 (a Git LFS pointer?)");
			}
			if (Hd.Width < 64 || Hd.Width > 32768 || Hd.Height * 2 != Hd.Width || Hd.Strips == 0 || Hd.Height % Hd.Strips != 0 || (Hd.Width & (Hd.Width - 1)) != 0
				|| Hd.Lakes >= 65535 || Hd.MoistureWidth < 4 || Hd.MoistureHeight < 4 || Hd.MoistureWidth > Hd.Width || Hd.MoistureHeight > Hd.Height)
			{
				return Fail("invalid header");
			}
			const size_t Fixed = sizeof(Header) + Hd.Strips * 4ull + Hd.Lakes * 2ull + Hd.Runs * 8ull + static_cast<size_t>(Hd.MoistureWidth) * Hd.MoistureHeight;
			if (Size < Fixed)
			{
				return Fail("truncated");
			}
			W = static_cast<int32_t>(Hd.Width);
			H = static_cast<int32_t>(Hd.Height);
			const uint8_t* At = Data + sizeof(Header);
			std::vector<uint32_t> Sizes(Hd.Strips);
			std::memcpy(Sizes.data(), At, Hd.Strips * 4ull);
			At += Hd.Strips * 4ull;
			LakeLevels.resize(Hd.Lakes);
			if (Hd.Lakes > 0) std::memcpy(LakeLevels.data(), At, Hd.Lakes * 2ull);
			At += Hd.Lakes * 2ull;
			Runs.resize(Hd.Runs);
			if (Hd.Runs > 0) std::memcpy(Runs.data(), At, Hd.Runs * 8ull);
			At += Hd.Runs * 8ull;
			MoistW = static_cast<int32_t>(Hd.MoistureWidth);
			MoistH = static_cast<int32_t>(Hd.MoistureHeight);
			Moist.assign(At, At + static_cast<size_t>(MoistW) * static_cast<size_t>(MoistH));
			At += static_cast<size_t>(MoistW) * static_cast<size_t>(MoistH);
			size_t Total = Fixed;
			Strips.clear();
			for (uint32_t S : Sizes)
			{
				Strips.push_back({At, S});
				At += S;
				Total += S;
			}
			if (Total > Size)
			{
				return Fail("truncated");
			}
			for (size_t I = 0; I < Runs.size(); ++I)
			{
				const LakeRun& R = Runs[I];
				if (R.Row >= H || R.First + R.Count > W || R.Lake >= Hd.Lakes || (I > 0 && (R.Row < Runs[I - 1].Row || (R.Row == Runs[I - 1].Row && R.First < Runs[I - 1].First))))
				{
					return Fail("invalid lake run");
				}
			}
			Mips.assign(1, Mip{W, H, std::vector<int16_t>(static_cast<size_t>(W) * static_cast<size_t>(H))});
			return true;
		}

		int32_t NumStrips() const { return static_cast<int32_t>(Strips.size()); }

		/** Thread-safe for different strips. The file's bytes must still be there. */
		bool DecodeStrip(int32_t I)
		{
			const int32_t Rows = H / NumStrips();
			return MapCodec::Decode(Strips[static_cast<size_t>(I)].Data, Strips[static_cast<size_t>(I)].Size, W, Rows,
				Mips[0].Data.data() + static_cast<size_t>(I) * static_cast<size_t>(Rows) * static_cast<size_t>(W));
		}

		/** After the last strip: mips, ruggedness and the lake index. The file's bytes are no longer needed. */
		void Finish()
		{
			Strips.clear();
			MinCode = 32767;
			MaxCode = -32768;
			for (const int16_t C : Mips[0].Data)
			{
				MinCode = C < MinCode ? C : MinCode;
				MaxCode = C > MaxCode ? C : MaxCode;
			}
			while (Mips.back().W > 64)
			{
				const Mip& A = Mips.back();
				Mip B{A.W / 2, A.H / 2, std::vector<int16_t>(static_cast<size_t>(A.W / 2) * static_cast<size_t>(A.H / 2))};
				for (int32_t Y = 0; Y < B.H; ++Y)
				{
					const int16_t* R0 = &A.Data[static_cast<size_t>(2 * Y) * static_cast<size_t>(A.W)];
					const int16_t* R1 = R0 + A.W;
					int16_t* O = &B.Data[static_cast<size_t>(Y) * static_cast<size_t>(B.W)];
					for (int32_t X = 0; X < B.W; ++X)
					{
						const int32_t Sum = R0[2 * X] + R0[2 * X + 1] + R1[2 * X] + R1[2 * X + 1];
						O[X] = static_cast<int16_t>(Sum >= 0 ? (Sum + 2) / 4 : (Sum - 2) / 4);
					}
				}
				Mips.push_back(std::move(B));
			}
			// Ruggedness: standard deviation of the heights in squares of RugStep texels.
			Rug.W = W / RugStep;
			Rug.H = H / RugStep;
			Rug.Data.resize(static_cast<size_t>(Rug.W) * static_cast<size_t>(Rug.H));
			for (int32_t Y = 0; Y < Rug.H; ++Y)
			{
				for (int32_t X = 0; X < Rug.W; ++X)
				{
					int64_t Sum = 0, Squares = 0;
					for (int32_t J = 0; J < RugStep; ++J)
					{
						const int16_t* R = &Mips[0].Data[static_cast<size_t>(Y * RugStep + J) * static_cast<size_t>(W) + static_cast<size_t>(X * RugStep)];
						for (int32_t I = 0; I < RugStep; ++I)
						{
							Sum += R[I];
							Squares += static_cast<int64_t>(R[I]) * R[I];
						}
					}
					const int64_t N = RugStep * RugStep;
					const double Var = static_cast<double>(Squares * N - Sum * Sum) / static_cast<double>(N * N);
					Rug.Data[static_cast<size_t>(Y) * static_cast<size_t>(Rug.W) + static_cast<size_t>(X)] = static_cast<int16_t>(std::sqrt(Var > 0.0 ? Var : 0.0));
				}
			}
			for (size_t I = 1; I < Mips.size(); ++I)
			{
				LevelPoles(Mips[I]);
			}
			LevelPoles(Rug);
			Mip Wet{MoistW, MoistH, std::vector<int16_t>(Moist.begin(), Moist.end())};
			LevelPoles(Wet);
			for (size_t I = 0; I < Moist.size(); ++I)
			{
				Moist[I] = static_cast<uint8_t>(Wet.Data[I]);
			}
			IndexLakes();
		}

		/** Open, decode and finish on this thread. */
		static std::shared_ptr<const TerrainMap> Load(const uint8_t* Data, size_t Size, std::string* OutError = nullptr)
		{
			std::shared_ptr<TerrainMap> M = std::make_shared<TerrainMap>();
			if (!M->Open(Data, Size, OutError))
			{
				return nullptr;
			}
			for (int32_t I = 0; I < M->NumStrips(); ++I)
			{
				if (!M->DecodeStrip(I))
				{
					if (OutError) *OutError = "damaged strip";
					return nullptr;
				}
			}
			M->Finish();
			return M;
		}

		/** Where a unit direction lies on the map. */
		static Place Locate(const DVec3& Dir)
		{
			Place P;
			const double Rho = std::sqrt(Dir.X * Dir.X + Dir.Y * Dir.Y);
			P.Lon = MapMath::Atan2(Dir.Y, Dir.X);
			P.Down = MapMath::Atan2(Dir.Z, Rho);
			P.CosLat = Rho > 1.0e-7 ? Rho : 1.0e-7;
			const double Cx = Rho > 1.0e-7 ? Dir.X / Rho : 1.0, Cy = Rho > 1.0e-7 ? Dir.Y / Rho : 0.0;
			P.East = {-Cy, Cx, 0.0};
			P.South = {-Dir.Z * Cx, -Dir.Z * Cy, Rho};
			return P;
		}

		/** A place in texel units, (0, 0) the map's north-west corner, as a unit direction; the same bits on every platform. */
		DVec3 DirectionAt(double X, double Y) const
		{
			const double Lon = (X / W - 0.5) * 6.28318530717958647692, Down = (Y / H - 0.5) * 3.14159265358979323846;
			double Sx, Cx, Sy, Cy;
			SinCos(Lon, Sx, Cx);
			SinCos(Down, Sy, Cy);
			return DVec3{Cy * Cx, Cy * Sx, Sy}.Normalized();
		}

		double CosLatitude(double Y) const
		{
			double S, C;
			SinCos((Y / H - 0.5) * 3.14159265358979323846, S, C);
			return C;
		}

		/** Smoothed mask of one lake, 0..1. */
		double LakeWeight(const Place& P, int32_t Lake) const
		{
			LakeNear Near[4];
			const int32_t Num = LakesAt(P, Near);
			for (int32_t K = 0; K < Num; ++K)
			{
				if (Near[K].Lake == Lake) return Near[K].Weight;
			}
			return 0.0;
		}

		const std::vector<LakeRun>& LakeRuns() const { return Runs; }

		/** Texel height in radians along a meridian; the width is the same at the equator. */
		double TexelAngle() const { return 3.14159265358979323846 / H; }

		/** Height in metres on the map's own scale. Spacing: distance of the caller's samples in radians (0 = finest). */
		Sample HeightAt(const Place& P, double Spacing = 0.0) const
		{
			size_t Level = 0;
			for (double T = TexelAngle(); T * 1.5 < Spacing && Level + 1 < Mips.size(); T *= 2.0) ++Level;
			return Filter<true>(Mips[Level], P, MetresPerCode);
		}

		/** Standard deviation of the heights within about three kilometres on a 500 km world, m on the map's scale. Smooth. */
		double Ruggedness(const Place& P) const { return Filter<false>(Rug, P, MetresPerCode).Value; }

		/** 0 where no texel of the sea lies within about 600 m (on a 500 km world), 1 out on it. Smooth. */
		double SeaShare(const Place& P) const
		{
			const Mip& G = Mips[0];
			const double FX = (P.Lon * InvTwoPi + 0.5) * W - 0.5, FY = (P.Down * InvPi + 0.5) * H - 0.5;
			const int32_t X0 = Floor(FX), Y0 = Floor(FY);
			double WX[4], WY[4], DX[4], DY[4];
			BSpline(FX - X0, WX, DX);
			BSpline(FY - Y0, WY, DY);
			double Sum = 0.0;
			for (int32_t J = 0; J < 4; ++J)
			{
				for (int32_t I = 0; I < 4; ++I)
				{
					Sum += G.Data[Index(G, X0 + I - 1, Y0 + J - 1)] < 0 ? WX[I] * WY[J] : 0.0;
				}
			}
			return Sum;
		}

		double Moisture(const Place& P) const
		{
			const ByteGrid G{MoistW, MoistH, Moist.data()};
			return Filter<false>(G, P, 1.0 / 255.0).Value;
		}

		/** The lakes whose smoothed mask reaches a point, at most four. */
		int32_t LakesAt(const Place& P, LakeNear (&Out)[4]) const
		{
			const double FX = (P.Lon * InvTwoPi + 0.5) * W - 0.5, FY = (P.Down * InvPi + 0.5) * H - 0.5;
			const int32_t X0 = Floor(FX), Y0 = Floor(FY);
			if (Blocks.empty() || !BlockHasLake[BlockIndex(X0, Y0)])
			{
				return 0;
			}
			double WX[4], WY[4], DX[4], DY[4];
			BSpline(FX - X0, WX, DX);
			BSpline(FY - Y0, WY, DY);
			const double PerX = W * InvTwoPi / P.CosLat, PerY = H * InvPi;
			int32_t Num = 0;
			for (int32_t J = 0; J < 4; ++J)
			{
				const int32_t Y = Y0 + J - 1;
				if (Y < 0 || Y >= H)
				{
					continue; // no lake lies on a pole
				}
				for (int32_t I = 0; I < 4; ++I)
				{
					const int32_t L = LakeAtTexel((X0 + I - 1) & (W - 1), Y);
					if (L < 0)
					{
						continue;
					}
					int32_t K = 0;
					while (K < Num && Out[K].Lake != L) ++K;
					if (K == Num)
					{
						if (Num == 4)
						{
							continue;
						}
						Out[Num++] = LakeNear{L, 0.0, DVec3{}};
					}
					Out[K].Weight += WX[I] * WY[J];
					Out[K].Gradient += P.East * (DX[I] * WY[J] * PerX) + P.South * (WX[I] * DY[J] * PerY);
				}
			}
			return Num;
		}

		/** The lake owning a texel, or -1. */
		int32_t LakeAtTexel(int32_t X, int32_t Y) const
		{
			uint32_t Lo = RowStart[static_cast<size_t>(Y)], Hi = RowStart[static_cast<size_t>(Y) + 1];
			while (Lo < Hi)
			{
				const uint32_t Mid = (Lo + Hi) / 2;
				const LakeRun& R = Runs[Mid];
				if (X < R.First)
				{
					Hi = Mid;
				}
				else if (X >= R.First + R.Count)
				{
					Lo = Mid + 1;
				}
				else
				{
					return R.Lake;
				}
			}
			return -1;
		}

		/** True when a lake may lie within two texels of any texel of the block that holds this place. */
		bool LakeInBlock(const Place& P) const
		{
			return !Blocks.empty() && BlockHasLake[BlockIndex(Floor((P.Lon * InvTwoPi + 0.5) * W - 0.5), Floor((P.Down * InvPi + 0.5) * H - 0.5))] != 0;
		}

		/** A square of BlockSize texels and one lake that reaches into it. Sorted by block. */
		struct LakeBlock
		{
			uint32_t Block; // row * BlocksX + column
			int32_t Lake;
		};
		const std::vector<LakeBlock>& LakeBlocks() const { return Blocks; }
		int32_t BlocksX() const { return W / BlockSize; }
		int32_t BlocksY() const { return H / BlockSize; }

	private:
		struct Mip
		{
			int32_t W = 0, H = 0;
			std::vector<int16_t> Data;
		};
		struct ByteGrid
		{
			int32_t W, H;
			const uint8_t* Data;
		};
		struct Strip
		{
			const uint8_t* Data;
			size_t Size;
		};
		static constexpr int32_t RugStep = 8;
		static constexpr double InvPi = 0.31830988618379067154;
		static constexpr double InvTwoPi = 0.15915494309189533577;

		int32_t W = 0, H = 0, MoistW = 0, MoistH = 0;
		int32_t MinCode = 0, MaxCode = 0;
		std::vector<Mip> Mips;
		Mip Rug;
		std::vector<uint8_t> Moist;
		std::vector<int16_t> LakeLevels;
		std::vector<LakeRun> Runs;
		std::vector<uint32_t> RowStart;
		std::vector<LakeBlock> Blocks;
		std::vector<uint8_t> BlockHasLake;
		std::vector<Strip> Strips;

		/** Taylor series after folding to [-pi/4, pi/4]; |A| up to about 2 pi. */
		static void SinCos(double A, double& OutSin, double& OutCos)
		{
			const int32_t Q = Floor(A * 0.63661977236758134308 + 0.5);
			const double X = A - Q * 1.57079632679489661923, Z = X * X;
			const double S = X * (1.0 + Z * (-1.0 / 6.0 + Z * (1.0 / 120.0 + Z * (-1.0 / 5040.0 + Z * (1.0 / 362880.0 - Z / 39916800.0)))));
			const double C = 1.0 + Z * (-0.5 + Z * (1.0 / 24.0 + Z * (-1.0 / 720.0 + Z * (1.0 / 40320.0 - Z / 3628800.0))));
			switch (Q & 3)
			{
			case 0: OutSin = S; OutCos = C; break;
			case 1: OutSin = C; OutCos = -S; break;
			case 2: OutSin = -S; OutCos = -C; break;
			default: OutSin = -C; OutCos = S; break;
			}
		}

		/** The first and last row become their averages, as the map's own are: a pole is one place. */
		static void LevelPoles(Mip& M)
		{
			for (int32_t End = 0; End < 2; ++End)
			{
				int16_t* Row = M.Data.data() + (End ? static_cast<size_t>(M.H - 1) * static_cast<size_t>(M.W) : 0);
				int64_t Sum = 0;
				for (int32_t X = 0; X < M.W; ++X) Sum += Row[X];
				for (int32_t X = 0; X < M.W; ++X) Row[X] = static_cast<int16_t>(Sum / M.W);
			}
		}

		static int32_t Floor(double V)
		{
			const int32_t I = static_cast<int32_t>(V);
			return V < static_cast<double>(I) ? I - 1 : I;
		}

		/** Longitude wraps; past a pole the map continues on the opposite meridian. All widths are powers of two. */
		template <typename TGrid>
		static size_t Index(const TGrid& G, int32_t X, int32_t Y)
		{
			if (Y < 0)
			{
				Y = -1 - Y;
				X += G.W / 2;
			}
			else if (Y >= G.H)
			{
				Y = 2 * G.H - 1 - Y;
				X += G.W / 2;
			}
			return static_cast<size_t>(Y) * static_cast<size_t>(G.W) + static_cast<size_t>(X & (G.W - 1));
		}

		static void CatmullRom(double T, double (&V)[4], double (&D)[4])
		{
			const double T2 = T * T, T3 = T2 * T;
			V[0] = -0.5 * T3 + T2 - 0.5 * T;
			V[1] = 1.5 * T3 - 2.5 * T2 + 1.0;
			V[2] = -1.5 * T3 + 2.0 * T2 + 0.5 * T;
			V[3] = 0.5 * T3 - 0.5 * T2;
			D[0] = -1.5 * T2 + 2.0 * T - 0.5;
			D[1] = 4.5 * T2 - 5.0 * T;
			D[2] = -4.5 * T2 + 4.0 * T + 0.5;
			D[3] = 1.5 * T2 - T;
		}

		static void BSpline(double T, double (&V)[4], double (&D)[4])
		{
			constexpr double Sixth = 1.0 / 6.0;
			const double S = 1.0 - T, T2 = T * T, S2 = S * S;
			V[0] = Sixth * S2 * S;
			V[1] = Sixth * (3.0 * T2 * T - 6.0 * T2 + 4.0);
			V[2] = Sixth * (3.0 * S2 * S - 6.0 * S2 + 4.0);
			V[3] = Sixth * T2 * T;
			D[0] = -0.5 * S2;
			D[1] = 1.5 * T2 - 2.0 * T;
			D[2] = -1.5 * S2 + 2.0 * S;
			D[3] = 0.5 * T2;
		}

		/** bExact: Catmull-Rom, through the texels. Otherwise a B-spline, smoother and without overshoot. */
		template <bool bExact, typename TGrid>
		static Sample Filter(const TGrid& G, const Place& P, double Scale)
		{
			const double FX = (P.Lon * InvTwoPi + 0.5) * G.W - 0.5, FY = (P.Down * InvPi + 0.5) * G.H - 0.5;
			const int32_t X0 = Floor(FX), Y0 = Floor(FY);
			double WX[4], WY[4], DX[4], DY[4];
			if constexpr (bExact)
			{
				CatmullRom(FX - X0, WX, DX);
				CatmullRom(FY - Y0, WY, DY);
			}
			else
			{
				BSpline(FX - X0, WX, DX);
				BSpline(FY - Y0, WY, DY);
			}
			if (Y0 < 0 || Y0 >= G.H - 1)
			{
				// Round a pole, inside the circle of the last row's centres: that row has one value (LevelPoles),
				// so blending it with its own far side leaves a single value at the pole.
				const double T = FY - Y0;
				WY[0] = WY[3] = DY[0] = DY[3] = 0.0;
				WY[1] = 1.0 - T;
				WY[2] = T;
				DY[1] = -1.0;
				DY[2] = 1.0;
			}
			double V = 0.0, Gx = 0.0, Gy = 0.0;
			for (int32_t J = 0; J < 4; ++J)
			{
				double Row = 0.0, RowD = 0.0;
				for (int32_t I = 0; I < 4; ++I)
				{
					const double C = G.Data[Index(G, X0 + I - 1, Y0 + J - 1)];
					Row += C * WX[I];
					RowD += C * DX[I];
				}
				V += Row * WY[J];
				Gx += RowD * WY[J];
				Gy += Row * DY[J];
			}
			Sample S;
			S.Value = V * Scale;
			S.Gradient = P.East * (Gx * Scale * G.W * InvTwoPi / P.CosLat) + P.South * (Gy * Scale * G.H * InvPi);
			return S;
		}

		size_t BlockIndex(int32_t X, int32_t Y) const
		{
			Y = Y < 0 ? 0 : (Y >= H ? H - 1 : Y);
			return static_cast<size_t>(Y / BlockSize) * static_cast<size_t>(BlocksX()) + static_cast<size_t>((X & (W - 1)) / BlockSize);
		}

		void IndexLakes()
		{
			RowStart.assign(static_cast<size_t>(H) + 1, 0);
			for (const LakeRun& R : Runs)
			{
				++RowStart[static_cast<size_t>(R.Row) + 1];
			}
			for (size_t Y = 0; Y < static_cast<size_t>(H); ++Y)
			{
				RowStart[Y + 1] += RowStart[Y];
			}
			BlockHasLake.assign(static_cast<size_t>(BlocksX()) * static_cast<size_t>(BlocksY()), 0);
			std::vector<std::vector<int32_t>> Of(BlockHasLake.size());
			constexpr int32_t Margin = 2; // the smoothed mask reaches this far
			for (const LakeRun& R : Runs)
			{
				const int32_t Y0 = R.Row > Margin ? R.Row - Margin : 0, Y1 = R.Row + Margin < H ? R.Row + Margin : H - 1;
				for (int32_t By = Y0 / BlockSize; By <= Y1 / BlockSize; ++By)
				{
					for (int32_t X = R.First - Margin;; X += BlockSize)
					{
						const int32_t Last = R.First + R.Count - 1 + Margin;
						const int32_t At = X < Last ? X : Last;
						std::vector<int32_t>& L = Of[BlockIndex(At, By * BlockSize)];
						bool bKnown = false;
						for (const int32_t K : L) bKnown |= K == R.Lake;
						if (!bKnown) L.push_back(R.Lake);
						if (X >= Last) break;
					}
				}
			}
			Blocks.clear();
			for (size_t I = 0; I < Of.size(); ++I)
			{
				BlockHasLake[I] = Of[I].empty() ? 0 : 1;
				for (const int32_t L : Of[I])
				{
					Blocks.push_back({static_cast<uint32_t>(I), L});
				}
			}
		}
	};
} // namespace AV::PlanetGen
