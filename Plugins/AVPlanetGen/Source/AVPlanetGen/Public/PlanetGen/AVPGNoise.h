// Copyright AetherVoxel. All rights reserved.
//
// AVPGNoise.h — deterministic gradient noise with analytic derivatives, and the layered
// noise built from it (fBm, ridged, billow, derivative "erosion", LOD band-limiting).
//
// Determinism
//   Everything here uses only +, -, *, / and floor on doubles (all correctly rounded in IEEE 754)
//   and integer hashing, so the same input gives the same bits on every compiler and CPU that
//   does not contract a*b+c into FMA. CI builds with -ffp-contract=off / MSVC /fp:precise, and
//   AVPlanetGen.Build.cs asks UBT for precise FP semantics. No libm transcendental is called on
//   the sampling path.
//
// Gradient noise
//   Classic lattice gradient noise with quintic interpolation u(f) = 6f^5 - 15f^4 + 10f^3 (C2, so
//   the analytic gradient is continuous). Value and gradient follow Quilez, "Gradient noise
//   derivatives" (2017): with corner values v_i = g_i . (f - c_i),
//     n = va + ux(vb-va) + uy(vc-va) + uz(ve-va) + ux uy(va-vb-vc+vd) + ...
//   and dn/dp from the product rule. Output is roughly in [-1, 1].
//
// Band-limiting for LOD
//   A voxel of size s cannot represent wavelengths below ~2s. Octaves shorter than
//   Layer.MinWavelength(lod) are skipped and the last one is faded, so coarse LODs are both
//   cheaper and alias-free. Faded octaves change the surface by at most their amplitude, which
//   the tests bound.

#pragma once

#include "Pure/AVMath.h"
#include "Pure/AVHash.h"

#include <cmath>
#include <cstdint>

namespace AV::PlanetGen
{
	/** One hash per lattice corner (HashLattice costs four). Platform independent. */
	inline uint64_t CornerHash(uint64_t Seed, int64_t X, int64_t Y, int64_t Z)
	{
		uint64_t H = Seed;
		H ^= static_cast<uint64_t>(X) * 0x9E3779B185EBCA87ull;
		H ^= static_cast<uint64_t>(Y) * 0xC2B2AE3D27D4EB4Full;
		H ^= static_cast<uint64_t>(Z) * 0x165667B19E3779F9ull;
		return Mix64(H);
	}

	/** Derive an independent stream seed from a planet seed and a salt. */
	constexpr uint64_t SubSeed(uint64_t Seed, uint64_t Salt)
	{
		return Mix64(Seed ^ Mix64(Salt * 0xD6E8FEB86659FD93ull));
	}

	struct NoiseSample
	{
		double Value = 0.0;
		DVec3 Gradient; // d Value / d position, in the noise's own units
	};

	namespace Detail
	{
		// 12 cube-edge gradients plus 4 repeats so a 4-bit index is unbiased-enough (Perlin 2002).
		constexpr double GradTable[16][3] = {
			{1, 1, 0}, {-1, 1, 0}, {1, -1, 0}, {-1, -1, 0},
			{1, 0, 1}, {-1, 0, 1}, {1, 0, -1}, {-1, 0, -1},
			{0, 1, 1}, {0, -1, 1}, {0, 1, -1}, {0, -1, -1},
			{1, 1, 0}, {-1, 1, 0}, {0, -1, 1}, {0, -1, -1}};

		inline DVec3 Grad(uint64_t Seed, int64_t X, int64_t Y, int64_t Z)
		{
			const double* G = GradTable[CornerHash(Seed, X, Y, Z) >> 60];
			return {G[0], G[1], G[2]};
		}

		inline double FloorToInt(double V, int64_t& OutI)
		{
			const double F = std::floor(V);
			OutI = static_cast<int64_t>(F);
			return V - F;
		}
	} // namespace Detail

	/** Gradient noise at P (lattice units) with analytic gradient. */
	inline NoiseSample GradientNoise(uint64_t Seed, const DVec3& P)
	{
		using namespace Detail;
		int64_t IX, IY, IZ;
		const double FX = FloorToInt(P.X, IX);
		const double FY = FloorToInt(P.Y, IY);
		const double FZ = FloorToInt(P.Z, IZ);

		const double UX = FX * FX * FX * (FX * (FX * 6.0 - 15.0) + 10.0);
		const double UY = FY * FY * FY * (FY * (FY * 6.0 - 15.0) + 10.0);
		const double UZ = FZ * FZ * FZ * (FZ * (FZ * 6.0 - 15.0) + 10.0);
		const double DUX = 30.0 * FX * FX * (FX * (FX - 2.0) + 1.0);
		const double DUY = 30.0 * FY * FY * (FY * (FY - 2.0) + 1.0);
		const double DUZ = 30.0 * FZ * FZ * (FZ * (FZ - 2.0) + 1.0);

		const DVec3 GA = Grad(Seed, IX, IY, IZ);
		const DVec3 GB = Grad(Seed, IX + 1, IY, IZ);
		const DVec3 GC = Grad(Seed, IX, IY + 1, IZ);
		const DVec3 GD = Grad(Seed, IX + 1, IY + 1, IZ);
		const DVec3 GE = Grad(Seed, IX, IY, IZ + 1);
		const DVec3 GF = Grad(Seed, IX + 1, IY, IZ + 1);
		const DVec3 GG = Grad(Seed, IX, IY + 1, IZ + 1);
		const DVec3 GH = Grad(Seed, IX + 1, IY + 1, IZ + 1);

		const DVec3 F{FX, FY, FZ};
		const double VA = Dot(GA, F);
		const double VB = Dot(GB, F - DVec3{1, 0, 0});
		const double VC = Dot(GC, F - DVec3{0, 1, 0});
		const double VD = Dot(GD, F - DVec3{1, 1, 0});
		const double VE = Dot(GE, F - DVec3{0, 0, 1});
		const double VF = Dot(GF, F - DVec3{1, 0, 1});
		const double VG = Dot(GG, F - DVec3{0, 1, 1});
		const double VH = Dot(GH, F - DVec3{1, 1, 1});

		const double K0 = VA - VB - VC + VD; // xy
		const double K1 = VA - VC - VE + VG; // yz
		const double K2 = VA - VB - VE + VF; // zx
		const double K3 = -VA + VB + VC - VD + VE - VF - VG + VH;

		NoiseSample S;
		S.Value = VA + UX * (VB - VA) + UY * (VC - VA) + UZ * (VE - VA)
			+ UX * UY * K0 + UY * UZ * K1 + UZ * UX * K2 + UX * UY * UZ * K3;

		const DVec3 GK0 = GA - GB - GC + GD;
		const DVec3 GK1 = GA - GC - GE + GG;
		const DVec3 GK2 = GA - GB - GE + GF;
		const DVec3 GK3 = (GB - GA) + (GC - GD) + (GE - GF) + (GH - GG);
		const DVec3 GradPart = GA + (GB - GA) * UX + (GC - GA) * UY + (GE - GA) * UZ
			+ GK0 * (UX * UY) + GK1 * (UY * UZ) + GK2 * (UZ * UX) + GK3 * (UX * UY * UZ);
		const DVec3 DerivPart{
			DUX * ((VB - VA) + UY * K0 + UZ * K2 + UY * UZ * K3),
			DUY * ((VC - VA) + UZ * K1 + UX * K0 + UZ * UX * K3),
			DUZ * ((VE - VA) + UX * K2 + UY * K1 + UX * UY * K3)};
		S.Gradient = GradPart + DerivPart;
		return S;
	}

	enum class NoiseKind : uint8_t
	{
		Fbm,    // sum of signed octaves, ~[-1, 1]
		Ridged, // (1 - |n|)^2 per octave, weighted by the previous octave: sharp crests, [0, 1]
		Billow, // |n| per octave: rounded hills / dunes, [0, 1]
	};

	/** A band of octaves. Wavelengths are metres, so features are designed at real scale. */
	struct NoiseLayer
	{
		NoiseKind Kind = NoiseKind::Fbm;
		double Wavelength = 1000.0; // m, of the first octave
		int32_t Octaves = 4;
		double Lacunarity = 2.0;
		double Gain = 0.5;
		/** Derivative damping (Quilez): later octaves are scaled by 1/(1 + Erosion*|grad|^2), so
		 *  slopes stay smooth and detail collects in valleys and flats. 0 disables. */
		double Erosion = 0.0;
		uint64_t Salt = 0;

		/** Wavelength of the shortest octave. */
		double ShortestWavelength() const
		{
			double W = Wavelength;
			for (int32_t I = 1; I < Octaves; ++I)
			{
				W /= Lacunarity;
			}
			return W;
		}

		/** Sum of octave amplitudes (for normalisation and conservative bounds). */
		double AmplitudeSum() const
		{
			double A = 1.0, Sum = 0.0;
			for (int32_t I = 0; I < Octaves; ++I)
			{
				Sum += A;
				A *= Gain;
			}
			return Sum;
		}
	};

	/**
	 * Evaluate a layer at P (metres). Octaves with wavelength below MinWavelength are skipped and
	 * the octave crossing it is faded linearly over one octave. Result is normalised so the full
	 * layer spans ~[-1, 1] (Fbm) or [0, 1] (Ridged, Billow); Gradient is per metre.
	 */
	inline NoiseSample EvalLayer(const NoiseLayer& L, uint64_t Seed, const DVec3& P, double MinWavelength = 0.0)
	{
		NoiseSample Out;
		const uint64_t LayerSeed = SubSeed(Seed, L.Salt);
		double Freq = 1.0 / L.Wavelength;
		double Wave = L.Wavelength;
		double Amp = 1.0;
		double Weight = 1.0; // ridged: previous octave's crest weight
		DVec3 Accum{};       // erosion: accumulated gradient (unnormalised)
		const double Norm = 1.0 / L.AmplitudeSum();

		for (int32_t I = 0; I < L.Octaves; ++I)
		{
			double Fade = 1.0;
			if (Wave < 2.0 * MinWavelength)
			{
				if (Wave < MinWavelength)
				{
					break;
				}
				Fade = Wave / MinWavelength - 1.0; // 1 at 2x min, 0 at 1x min
			}

			// Offset each octave so lattice points never line up across octaves.
			const uint64_t OctSeed = SubSeed(LayerSeed, static_cast<uint64_t>(I) + 1);
			const DVec3 Shift{static_cast<double>(I) * 17.31, static_cast<double>(I) * -9.77, static_cast<double>(I) * 4.13};
			NoiseSample N = GradientNoise(OctSeed, P * Freq + Shift);
			N.Gradient = N.Gradient * Freq; // per metre

			double V = N.Value;
			DVec3 G = N.Gradient;
			switch (L.Kind)
			{
			case NoiseKind::Fbm:
				break;
			case NoiseKind::Billow:
			{
				const double Sign = V < 0.0 ? -1.0 : 1.0;
				V = V * Sign;
				G = G * Sign;
				break;
			}
			case NoiseKind::Ridged:
			{
				const double Sign = V < 0.0 ? -1.0 : 1.0;
				const double R = 1.0 - V * Sign;           // 1 - |n|
				const DVec3 GR = G * -Sign;
				const double R2 = R * R;
				const DVec3 GR2 = GR * (2.0 * R);
				// Weight by the previous octave so crests carry detail and valleys stay smooth.
				V = R2 * Weight;
				G = GR2 * Weight;
				Weight = R2 < 1.0 ? (R2 > 0.0 ? R2 : 0.0) : 1.0;
				break;
			}
			}

			double OctAmp = Amp * Fade;
			if (L.Erosion > 0.0 && I > 0)
			{
				const double Damp = 1.0 / (1.0 + L.Erosion * Accum.LengthSquared() * L.Wavelength * L.Wavelength);
				OctAmp *= Damp; // gradient of Damp itself is ignored: a slope heuristic, not physics
			}
			Out.Value += V * OctAmp;
			Out.Gradient += G * OctAmp;
			Accum += G * Amp;

			Freq *= L.Lacunarity;
			Wave /= L.Lacunarity;
			Amp *= L.Gain;
		}
		Out.Value *= Norm;
		Out.Gradient = Out.Gradient * Norm;
		return Out;
	}

	// --- Small polynomial helpers (no transcendentals) -----------------------------------------

	constexpr double Saturate(double X) { return X < 0.0 ? 0.0 : (X > 1.0 ? 1.0 : X); }
	constexpr double Lerp(double A, double B, double T) { return A + (B - A) * T; }

	/** Smoothstep with its derivative w.r.t. X. */
	inline double SmoothStep(double E0, double E1, double X, double* OutDeriv = nullptr)
	{
		const double Span = E1 - E0;
		const double T = Saturate((X - E0) / Span);
		if (OutDeriv)
		{
			*OutDeriv = (T > 0.0 && T < 1.0) ? 6.0 * T * (1.0 - T) / Span : 0.0;
		}
		return T * T * (3.0 - 2.0 * T);
	}

	/** Polynomial smooth minimum (Quilez); K is the blend width in metres. */
	inline double SmoothMin(double A, double B, double K)
	{
		if (K <= 0.0)
		{
			return A < B ? A : B;
		}
		const double D = A > B ? A - B : B - A;
		const double H = (K - D > 0.0 ? K - D : 0.0) / K;
		return (A < B ? A : B) - H * H * K * 0.25;
	}

	inline double SmoothMax(double A, double B, double K) { return -SmoothMin(-A, -B, K); }
} // namespace AV::PlanetGen
