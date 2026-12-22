// Copyright AetherVoxel. All rights reserved.
//
// AVShotMetrics.h — image checks for scripted self-tests (pure C++, no Unreal).
//
// A self-test that only reads simulation state passes while the screen shows nothing (Kanpeki,
// PR 30 round 2: "44 meteors" logged and one faint dash visible; an eruption column that was a
// blown-out orange cone). These measure the captured frame itself:
//   BlownFraction     share of clipped pixels (any channel >= 250): blow-outs
//   MeanLuma / Rms    brightness and RMS contrast of a region: a dust wall or ash veil lowers both
//   Streaks           thin bright lines on a dark sky, as connected components (stars drop out)
//   DarkSpeckFraction small dark blobs on a brighter field: precipitation drawn dark against the sky
//   OrangeFraction    lava-lit pixels
//   PaintFraction     pixels of the flat magenta debug paint (AV.Hazards.DebugPaint): where a volume is
//   Split             mean luma of two pixel sets in a region: inside vs outside a paint mask (is
//                     the effect visible where it is drawn?) or a box vs the ring around it
// Pixels are 8-bit BGRA in rows (FColor's memory order on little-endian platforms). Regions are
// fractions of the frame, so the HUD bands can be left out whatever the resolution.

#pragma once

#include <algorithm>
#include <cstdlib>
#include <cmath>
#include <cstdint>
#include <vector>

namespace AV::Shot
{
	struct Image
	{
		const uint8_t* Bgra = nullptr;
		int W = 0, H = 0;

		bool Valid() const { return Bgra && W > 0 && H > 0; }
		const uint8_t* At(int X, int Y) const { return Bgra + (static_cast<size_t>(Y) * static_cast<size_t>(W) + static_cast<size_t>(X)) * 4; }
		/** Rec. 709 luma of the gamma-encoded values, 0..255 (good enough for relative checks). */
		double Luma(int X, int Y) const
		{
			const uint8_t* P = At(X, Y);
			return 0.0722 * P[0] + 0.7152 * P[1] + 0.2126 * P[2];
		}
	};

	/** A region as fractions of the frame: [X0, X1) x [Y0, Y1), Y down. */
	struct Region
	{
		double X0 = 0.0, Y0 = 0.0, X1 = 1.0, Y1 = 1.0;
	};

	struct PixelBox
	{
		int X0, Y0, X1, Y1;
		bool Empty() const { return X1 <= X0 || Y1 <= Y0; }
		long long Count() const { return Empty() ? 0 : static_cast<long long>(X1 - X0) * (Y1 - Y0); }
	};

	inline PixelBox Box(const Image& I, const Region& R)
	{
		auto Cl = [](double V, int N) { return std::max(0, std::min(N, static_cast<int>(std::lround(V * N)))); };
		return {Cl(R.X0, I.W), Cl(R.Y0, I.H), Cl(R.X1, I.W), Cl(R.Y1, I.H)};
	}

	/** Share of pixels with any channel at or above Threshold. */
	inline double BlownFraction(const Image& I, const Region& R, int Threshold = 250)
	{
		const PixelBox B = Box(I, R);
		if (!I.Valid() || B.Empty())
		{
			return 0.0;
		}
		long long N = 0;
		for (int Y = B.Y0; Y < B.Y1; ++Y)
		{
			for (int X = B.X0; X < B.X1; ++X)
			{
				const uint8_t* P = I.At(X, Y);
				N += (P[0] >= Threshold || P[1] >= Threshold || P[2] >= Threshold) ? 1 : 0;
			}
		}
		return static_cast<double>(N) / static_cast<double>(B.Count());
	}

	struct LumaStats
	{
		double Mean = 0.0, Rms = 0.0, Median = 0.0;
		/** RMS contrast: standard deviation over the mean (0 for a flat field). */
		double Contrast() const { return Mean > 1e-6 ? Rms / Mean : 0.0; }
	};

	inline LumaStats Stats(const Image& I, const Region& R)
	{
		LumaStats S;
		const PixelBox B = Box(I, R);
		if (!I.Valid() || B.Empty())
		{
			return S;
		}
		long long Hist[256] = {};
		double Sum = 0.0, Sum2 = 0.0;
		for (int Y = B.Y0; Y < B.Y1; ++Y)
		{
			for (int X = B.X0; X < B.X1; ++X)
			{
				const double L = I.Luma(X, Y);
				Sum += L;
				Sum2 += L * L;
				++Hist[std::min(255, static_cast<int>(L))];
			}
		}
		const double N = static_cast<double>(B.Count());
		S.Mean = Sum / N;
		S.Rms = std::sqrt(std::max(0.0, Sum2 / N - S.Mean * S.Mean));
		long long Acc = 0;
		for (int K = 0; K < 256; ++K)
		{
			Acc += Hist[K];
			if (2 * Acc >= B.Count())
			{
				S.Median = K;
				break;
			}
		}
		return S;
	}

	struct StreakResult
	{
		int Count = 0;      // bright components at least MinLength long and elongated
		int Longest = 0;    // extent in pixels of the longest such component
	};

	/**
	 * Meteor streaks: connected (8-neighbour) groups of pixels at least Above over the region's
	 * median whose extent is MinLength px or more and that are elongated: the long axis of the
	 * pixel distribution (second moments) at least 3x the short one. Stars, even clustered and
	 * bloomed, stay a few pixels across and round. (Counting bright 2x2 blocks scored thousands on
	 * a star field with no meteor in it, Kanpeki round 3; a pixel-count thinness test then dropped
	 * a real streak whose bloomed head was wide, round 4.)
	 */
	inline StreakResult Streaks(const Image& I, const Region& R, double Above = 24.0, int MinLength = 18, bool bElongated = true)
	{
		StreakResult Out;
		const PixelBox B = Box(I, R);
		if (!I.Valid() || B.Empty())
		{
			return Out;
		}
		const int W = B.X1 - B.X0, H = B.Y1 - B.Y0;
		const double Thr = Stats(I, R).Median + Above;
		std::vector<uint8_t> M(static_cast<size_t>(W) * static_cast<size_t>(H), 0);
		auto Idx = [W](int X, int Y) { return static_cast<size_t>(Y) * static_cast<size_t>(W) + static_cast<size_t>(X); };
		for (int Y = 0; Y < H; ++Y)
		{
			for (int X = 0; X < W; ++X)
			{
				M[Idx(X, Y)] = I.Luma(B.X0 + X, B.Y0 + Y) >= Thr ? 1 : 0;
			}
		}
		std::vector<int> Stack;
		for (int Y0 = 0; Y0 < H; ++Y0)
		{
			for (int X0 = 0; X0 < W; ++X0)
			{
				if (M[Idx(X0, Y0)] != 1)
				{
					continue;
				}
				int MinX = X0, MaxX = X0, MinY = Y0, MaxY = Y0;
				long long N = 0;
				double Sx = 0.0, Sy = 0.0, Sxx = 0.0, Syy = 0.0, Sxy = 0.0;
				M[Idx(X0, Y0)] = 2;
				Stack.assign(1, Y0 * W + X0);
				while (!Stack.empty())
				{
					const int K = Stack.back();
					Stack.pop_back();
					const int Cx = K % W, Cy = K / W;
					++N;
					Sx += Cx; Sy += Cy;
					Sxx += static_cast<double>(Cx) * Cx; Syy += static_cast<double>(Cy) * Cy; Sxy += static_cast<double>(Cx) * Cy;
					MinX = std::min(MinX, Cx); MaxX = std::max(MaxX, Cx);
					MinY = std::min(MinY, Cy); MaxY = std::max(MaxY, Cy);
					for (int Dy = -1; Dy <= 1; ++Dy)
					{
						for (int Dx = -1; Dx <= 1; ++Dx)
						{
							const int Nx = Cx + Dx, Ny = Cy + Dy;
							if (Nx < 0 || Ny < 0 || Nx >= W || Ny >= H)
							{
								continue;
							}
							uint8_t& V = M[Idx(Nx, Ny)];
							if (V == 1)
							{
								V = 2;
								Stack.push_back(Ny * W + Nx);
							}
						}
					}
				}
				const int Extent = std::max(MaxX - MinX, MaxY - MinY) + 1;
				if (Extent < MinLength)
				{
					continue;
				}
				// Covariance eigenvalues; a line of length L has variance L^2 / 12 along it and the
				// square of its half-width across it.
				const double Nd = static_cast<double>(N);
				const double Mx = Sx / Nd, My = Sy / Nd;
				const double Cxx = Sxx / Nd - Mx * Mx, Cyy = Syy / Nd - My * My, Cxy = Sxy / Nd - Mx * My;
				const double Tr = 0.5 * (Cxx + Cyy), Dd = std::sqrt(std::max(0.0, 0.25 * (Cxx - Cyy) * (Cxx - Cyy) + Cxy * Cxy));
				const double L1 = Tr + Dd, L2 = std::max(Tr - Dd, 1.0 / 12.0); // a 1 px wide line has 1/12 across
				if (!bElongated || L1 >= 9.0 * L2)
				{
					++Out.Count;
					Out.Longest = std::max(Out.Longest, Extent);
				}
			}
		}
		return Out;
	}

	/**
	 * Share of pixels darker than Ratio x the mean of the (2 Radius + 1)^2 box around them, where
	 * that box is bright enough to judge (mean >= MinMean). Snowflakes drawn black on a grey sky
	 * score percent-level; real flakes (lighter than or close to the sky) score near zero.
	 */
	inline double DarkSpeckFraction(const Image& I, const Region& R, int Radius = 4, double Ratio = 0.6, double MinMean = 40.0)
	{
		const PixelBox B = Box(I, R);
		if (!I.Valid() || B.Empty())
		{
			return 0.0;
		}
		const int W = B.X1 - B.X0, H = B.Y1 - B.Y0;
		std::vector<double> Sat(static_cast<size_t>(W + 1) * static_cast<size_t>(H + 1), 0.0);
		auto S = [&](int X, int Y) -> double& { return Sat[static_cast<size_t>(Y) * static_cast<size_t>(W + 1) + static_cast<size_t>(X)]; };
		for (int Y = 0; Y < H; ++Y)
		{
			double Row = 0.0;
			for (int X = 0; X < W; ++X)
			{
				Row += I.Luma(B.X0 + X, B.Y0 + Y);
				S(X + 1, Y + 1) = S(X + 1, Y) + Row;
			}
		}
		long long N = 0, Judged = 0;
		for (int Y = 0; Y < H; ++Y)
		{
			for (int X = 0; X < W; ++X)
			{
				const int Xa = std::max(0, X - Radius), Xb = std::min(W, X + Radius + 1);
				const int Ya = std::max(0, Y - Radius), Yb = std::min(H, Y + Radius + 1);
				const double Mean = (S(Xb, Yb) - S(Xa, Yb) - S(Xb, Ya) + S(Xa, Ya)) / static_cast<double>((Xb - Xa) * (Yb - Ya));
				if (Mean < MinMean)
				{
					continue;
				}
				++Judged;
				N += I.Luma(B.X0 + X, B.Y0 + Y) < Ratio * Mean ? 1 : 0;
			}
		}
		return Judged > 0 ? static_cast<double>(N) / static_cast<double>(B.Count()) : 0.0;
	}

	/** Share of lava-lit pixels: red well above green, green above blue, not dark. */
	inline double OrangeFraction(const Image& I, const Region& R)
	{
		const PixelBox B = Box(I, R);
		if (!I.Valid() || B.Empty())
		{
			return 0.0;
		}
		long long N = 0;
		for (int Y = B.Y0; Y < B.Y1; ++Y)
		{
			for (int X = B.X0; X < B.X1; ++X)
			{
				const uint8_t* P = I.At(X, Y);
				const int Bc = P[0], G = P[1], Rc = P[2];
				N += (Rc >= 60 && Rc >= G * 3 / 2 && G >= Bc && Rc - Bc >= 40) ? 1 : 0;
			}
		}
		return static_cast<double>(N) / static_cast<double>(B.Count());
	}

	/** The flat magenta of AV.Hazards.DebugPaint (tonemapped): red and blue high, green well below both. */
	inline bool IsPaint(const uint8_t* P)
	{
		// Magenta hue at any brightness the tonemapper leaves it: red and blue close together and
		// clearly above green. A fixed "green < 55% of red and blue" missed the paint wherever it
		// went pale (1.3% of a filled column, 0% of a visible storm ring: Kanpeki round 6).
		const int Bc = P[0], G = P[1], Rc = P[2];
		const int Mn = std::min(Rc, Bc), Mx = std::max(Rc, Bc);
		return Mx >= 110 && Mn - G >= 30 && (Mn - G) * 5 >= Mx && std::abs(Rc - Bc) * 3 <= Mx;
	}

	/** Share of a region's pixels that are debug paint. */
	inline double PaintFraction(const Image& I, const Region& R)
	{
		const PixelBox B = Box(I, R);
		if (!I.Valid() || B.Empty())
		{
			return 0.0;
		}
		long long N = 0;
		for (int Y = B.Y0; Y < B.Y1; ++Y)
		{
			for (int X = B.X0; X < B.X1; ++X)
			{
				N += IsPaint(I.At(X, Y)) ? 1 : 0;
			}
		}
		return static_cast<double>(N) / static_cast<double>(B.Count());
	}

	struct SplitResult
	{
		double MeanIn = 0.0, MeanOut = 0.0;
		long long NIn = 0, NOut = 0;
		/** |in - out| relative to the outside (floored at 8 so a black sky does not blow it up). */
		double Difference() const { return (NIn > 0 && NOut > 0) ? std::fabs(MeanIn - MeanOut) / std::max(8.0, MeanOut) : 0.0; }
	};

	/**
	 * Inside vs outside a paint mask, over Region of I: Mask is a debug-paint frame of the same view
	 * and size; I's pixels where the mask is painted are "in", the rest of the region "out".
	 */
	inline SplitResult SplitByPaint(const Image& I, const Image& Mask, const Region& R)
	{
		SplitResult Out;
		const PixelBox B = Box(I, R);
		if (!I.Valid() || !Mask.Valid() || Mask.W != I.W || Mask.H != I.H || B.Empty())
		{
			return Out;
		}
		double SIn = 0.0, SOut = 0.0;
		for (int Y = B.Y0; Y < B.Y1; ++Y)
		{
			for (int X = B.X0; X < B.X1; ++X)
			{
				const double L = I.Luma(X, Y);
				if (IsPaint(Mask.At(X, Y))) { SIn += L; ++Out.NIn; } else { SOut += L; ++Out.NOut; }
			}
		}
		Out.MeanIn = Out.NIn > 0 ? SIn / static_cast<double>(Out.NIn) : 0.0;
		Out.MeanOut = Out.NOut > 0 ? SOut / static_cast<double>(Out.NOut) : 0.0;
		return Out;
	}

	/** A box vs the ring around it out to Outer (both regions of the frame; Outer contains Inner). */
	inline SplitResult SplitBoxRing(const Image& I, const Region& Inner, const Region& Outer)
	{
		SplitResult Out;
		const PixelBox In = Box(I, Inner), Ob = Box(I, Outer);
		if (!I.Valid() || Ob.Empty())
		{
			return Out;
		}
		double SIn = 0.0, SOut = 0.0;
		for (int Y = Ob.Y0; Y < Ob.Y1; ++Y)
		{
			for (int X = Ob.X0; X < Ob.X1; ++X)
			{
				const double L = I.Luma(X, Y);
				const bool bIn = X >= In.X0 && X < In.X1 && Y >= In.Y0 && Y < In.Y1;
				if (bIn) { SIn += L; ++Out.NIn; } else { SOut += L; ++Out.NOut; }
			}
		}
		Out.MeanIn = Out.NIn > 0 ? SIn / static_cast<double>(Out.NIn) : 0.0;
		Out.MeanOut = Out.NOut > 0 ? SOut / static_cast<double>(Out.NOut) : 0.0;
		return Out;
	}

	/**
	 * Mean absolute luma step across a paint mask's edge: for each painted pixel whose neighbour
	 * Gap px away (left, right, up, down) is unpainted, |I(inside) - I(outside)|. A silhouette shows
	 * as a step at its edge even where the region around it is as bright on average (a column
	 * against cumulus, 95 vs 96 mean luma, Kanpeki round 7). Returns the mean step and the count.
	 */
	inline double EdgeStep(const Image& I, const Image& Mask, const Region& R, int Gap, long long* OutCount = nullptr)
	{
		const PixelBox B = Box(I, R);
		if (OutCount) { *OutCount = 0; }
		if (!I.Valid() || !Mask.Valid() || Mask.W != I.W || Mask.H != I.H || B.Empty() || Gap < 1)
		{
			return 0.0;
		}
		double S = 0.0;
		long long N = 0;
		static const int Dx[4] = {1, -1, 0, 0}, Dy[4] = {0, 0, 1, -1};
		for (int Y = B.Y0; Y < B.Y1; ++Y)
		{
			for (int X = B.X0; X < B.X1; ++X)
			{
				if (!IsPaint(Mask.At(X, Y)))
				{
					continue;
				}
				for (int K = 0; K < 4; ++K)
				{
					const int Ox = X + Dx[K] * Gap, Oy = Y + Dy[K] * Gap;
					if (Ox < 0 || Oy < 0 || Ox >= I.W || Oy >= I.H || IsPaint(Mask.At(Ox, Oy)))
					{
						continue;
					}
					// The step from just inside the edge to just outside it.
					S += std::fabs(I.Luma(X, Y) - I.Luma(Ox, Oy));
					++N;
				}
			}
		}
		if (OutCount) { *OutCount = N; }
		return N > 0 ? S / static_cast<double>(N) : 0.0;
	}

	/** Share of a region's pixels in the HUD's warning red (banner text): red well above green and blue. */
	inline double WarningRedFraction(const Image& I, const Region& R)
	{
		const PixelBox B = Box(I, R);
		if (!I.Valid() || B.Empty())
		{
			return 0.0;
		}
		long long N = 0;
		for (int Y = B.Y0; Y < B.Y1; ++Y)
		{
			for (int X = B.X0; X < B.X1; ++X)
			{
				const uint8_t* P = I.At(X, Y);
				N += (P[2] >= 100 && P[2] >= 2 * P[1] && P[2] >= 2 * P[0]) ? 1 : 0;
			}
		}
		return static_cast<double>(N) / static_cast<double>(B.Count());
	}
} // namespace AV::Shot
