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

// 2-wide double SIMD (noise pairs in AVPGNoise.h, cave trilinear in AVPGGenerator.h). SSE2 is baseline on every x86-64 target and NEON on
// every AArch64 target; mul and add stay separate instructions (no FMA), so results are the same
// bits as the scalar fallback. Define AV_PG_NO_SIMD to force the scalar path (tests compare both).
#if !defined(AV_PG_NO_SIMD) && (defined(__SSE2__) || defined(_M_X64) || defined(_M_AMD64))
	#include <emmintrin.h>
	#define AV_PG_SIMD_SSE2 1
	#define AV_PG_SIMD_NEON 0
#elif !defined(AV_PG_NO_SIMD) && (defined(__aarch64__) || defined(_M_ARM64))
	#include <arm_neon.h>
	#define AV_PG_SIMD_SSE2 0
	#define AV_PG_SIMD_NEON 1
#else
	#define AV_PG_SIMD_SSE2 0
	#define AV_PG_SIMD_NEON 0
#endif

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

	/**
	 * Name of a lattice cell whose CornerHash is H. CornerHash alone is not one: turning the sign of two indices leaves it
	 * the same for many cells (the products' signs cancel in the XOR), and every planet's shape is built on it, so it stays.
	 * Anything remembered per cell must use this instead.
	 */
	inline uint64_t CellKey(uint64_t H, int64_t X, int64_t Y, int64_t Z)
	{
		return Mix64(Mix64(Mix64(H + static_cast<uint64_t>(X)) + static_cast<uint64_t>(Y)) + static_cast<uint64_t>(Z));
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

	/**
	 * floor() without a libm call, same bits as std::floor. For |V| < 2^52 the truncating
	 * conversion is exact and one correction step gives the floor's magnitude. A floor always has
	 * the sign of its argument (floor(-0.5) = -1, floor(0.5) = +0, floor(-0.0) = -0.0), so
	 * copysign restores the one case truncation gets wrong, -0.0. Huge, inf and NaN go to std::floor.
	 */
	inline double FastFloor(double V)
	{
		if (V > -4.0e15 && V < 4.0e15)
		{
			const double T = static_cast<double>(static_cast<int64_t>(V));
			return std::copysign(T > V ? T - 1.0 : T, V);
		}
		return std::floor(V);
	}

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
			const double F = FastFloor(V);
			OutI = static_cast<int64_t>(F);
			return V - F;
		}

		/**
		 * Per-thread memo of the eight corner gradient indices of the last lattice cell each octave
		 * stream visited (direct-mapped by stream seed). Neighbouring planet samples usually fall in
		 * the same noise cell (a 300 m octave spans hundreds of voxels), so this skips eight hashes.
		 * It only decides which table row is read, never a value, so it cannot change any result.
		 */
		struct CornerMemo
		{
			struct Entry
			{
				uint64_t Seed = 0;
				int64_t X = 0, Y = 0, Z = 0;
				bool bValid = false;
				uint8_t Index[8] = {};
			};
			static constexpr uint32_t Slots = 256;
			Entry Entries[Slots];

			static CornerMemo& Get()
			{
				static thread_local CornerMemo Memo;
				return Memo;
			}

			const uint8_t* Lookup(uint64_t Seed, int64_t X, int64_t Y, int64_t Z)
			{
				Entry& E = Entries[static_cast<uint32_t>(Seed >> 20) & (Slots - 1)];
				if (!E.bValid || E.Seed != Seed || E.X != X || E.Y != Y || E.Z != Z)
				{
					for (int32_t K = 0; K < 8; ++K)
					{
						E.Index[K] = static_cast<uint8_t>(CornerHash(Seed, X + (K & 1), Y + ((K >> 1) & 1), Z + (K >> 2)) >> 60);
					}
					E.Seed = Seed;
					E.X = X;
					E.Y = Y;
					E.Z = Z;
					E.bValid = true;
				}
				return E.Index;
			}
		};

		inline DVec3 GradAt(uint8_t Index)
		{
			const double* G = GradTable[Index];
			return {G[0], G[1], G[2]};
		}
	} // namespace Detail

	namespace Detail
	{
		/**
		 * Two doubles evaluated side by side. With SSE2 / NEON each operator is one 2-lane
		 * instruction; otherwise it is two scalar operations. Either way each lane performs exactly
		 * the scalar operation (IEEE add / sub / mul, no FMA), so a lane's result has the same bits
		 * as the scalar code. Only +, -, *, unary - are provided, which is all NoiseCore needs.
		 */
		struct Pair
		{
#if AV_PG_SIMD_SSE2
			__m128d V;
			Pair(double S) : V(_mm_set1_pd(S)) {}
			Pair(double A, double B) : V(_mm_set_pd(B, A)) {}
			explicit Pair(__m128d In) : V(In) {}
			friend Pair operator+(Pair A, Pair B) { return Pair(_mm_add_pd(A.V, B.V)); }
			friend Pair operator-(Pair A, Pair B) { return Pair(_mm_sub_pd(A.V, B.V)); }
			friend Pair operator*(Pair A, Pair B) { return Pair(_mm_mul_pd(A.V, B.V)); }
			Pair operator-() const { return Pair(_mm_xor_pd(V, _mm_set1_pd(-0.0))); } // exact negation
			double Lane0() const { return _mm_cvtsd_f64(V); }
			double Lane1() const { return _mm_cvtsd_f64(_mm_unpackhi_pd(V, V)); }
#elif AV_PG_SIMD_NEON
			float64x2_t V;
			Pair(double S) : V(vdupq_n_f64(S)) {}
			Pair(double A, double B) { const double T[2] = {A, B}; V = vld1q_f64(T); }
			explicit Pair(float64x2_t In) : V(In) {}
			friend Pair operator+(Pair A, Pair B) { return Pair(vaddq_f64(A.V, B.V)); }
			friend Pair operator-(Pair A, Pair B) { return Pair(vsubq_f64(A.V, B.V)); }
			friend Pair operator*(Pair A, Pair B) { return Pair(vmulq_f64(A.V, B.V)); }
			Pair operator-() const { return Pair(vnegq_f64(V)); }
			double Lane0() const { return vgetq_lane_f64(V, 0); }
			double Lane1() const { return vgetq_lane_f64(V, 1); }
#else
			double A0, A1;
			Pair(double S) : A0(S), A1(S) {}
			Pair(double A, double B) : A0(A), A1(B) {}
			friend Pair operator+(Pair A, Pair B) { return Pair(A.A0 + B.A0, A.A1 + B.A1); }
			friend Pair operator-(Pair A, Pair B) { return Pair(A.A0 - B.A0, A.A1 - B.A1); }
			friend Pair operator*(Pair A, Pair B) { return Pair(A.A0 * B.A0, A.A1 * B.A1); }
			Pair operator-() const { return Pair(-A0, -A1); }
			double Lane0() const { return A0; }
			double Lane1() const { return A1; }
#endif
		};

		template <typename T>
		struct V3
		{
			T X, Y, Z;
			V3 operator+(const V3& O) const { return {X + O.X, Y + O.Y, Z + O.Z}; }
			V3 operator-(const V3& O) const { return {X - O.X, Y - O.Y, Z - O.Z}; }
			V3 operator*(const T& S) const { return {X * S, Y * S, Z * S}; }
		};

		template <typename T>
		inline T Dot3(const V3<T>& A, const V3<T>& B) { return A.X * B.X + A.Y * B.Y + A.Z * B.Z; }

		/**
		 * The arithmetic of gradient noise, written once for doubles and for Pair, so the scalar and
		 * the 2-lane paths are the same expression trees (same operations, same order).
		 * F = position inside the cell, G = the eight corner gradients (a, b, c, d, e, f, g, h).
		 */
		template <typename T>
		inline void NoiseCore(const T& FX, const T& FY, const T& FZ, const V3<T> (&G)[8], T& OutValue, V3<T>& OutGrad)
		{
			const T UX = FX * FX * FX * (FX * (FX * T(6.0) - T(15.0)) + T(10.0));
			const T UY = FY * FY * FY * (FY * (FY * T(6.0) - T(15.0)) + T(10.0));
			const T UZ = FZ * FZ * FZ * (FZ * (FZ * T(6.0) - T(15.0)) + T(10.0));
			const T DUX = T(30.0) * FX * FX * (FX * (FX - T(2.0)) + T(1.0));
			const T DUY = T(30.0) * FY * FY * (FY * (FY - T(2.0)) + T(1.0));
			const T DUZ = T(30.0) * FZ * FZ * (FZ * (FZ - T(2.0)) + T(1.0));

			const V3<T>& GA = G[0];
			const V3<T>& GB = G[1];
			const V3<T>& GC = G[2];
			const V3<T>& GD = G[3];
			const V3<T>& GE = G[4];
			const V3<T>& GF = G[5];
			const V3<T>& GG = G[6];
			const V3<T>& GH = G[7];

			const T One(1.0), Zero(0.0);
			const V3<T> F{FX, FY, FZ};
			const T VA = Dot3(GA, F);
			const T VB = Dot3(GB, F - V3<T>{One, Zero, Zero});
			const T VC = Dot3(GC, F - V3<T>{Zero, One, Zero});
			const T VD = Dot3(GD, F - V3<T>{One, One, Zero});
			const T VE = Dot3(GE, F - V3<T>{Zero, Zero, One});
			const T VF = Dot3(GF, F - V3<T>{One, Zero, One});
			const T VG = Dot3(GG, F - V3<T>{Zero, One, One});
			const T VH = Dot3(GH, F - V3<T>{One, One, One});

			const T K0 = VA - VB - VC + VD; // xy
			const T K1 = VA - VC - VE + VG; // yz
			const T K2 = VA - VB - VE + VF; // zx
			const T K3 = -VA + VB + VC - VD + VE - VF - VG + VH;

			OutValue = VA + UX * (VB - VA) + UY * (VC - VA) + UZ * (VE - VA)
				+ UX * UY * K0 + UY * UZ * K1 + UZ * UX * K2 + UX * UY * UZ * K3;

			const V3<T> GK0 = GA - GB - GC + GD;
			const V3<T> GK1 = GA - GC - GE + GG;
			const V3<T> GK2 = GA - GB - GE + GF;
			const V3<T> GK3 = (GB - GA) + (GC - GD) + (GE - GF) + (GH - GG);
			const V3<T> GradPart = GA + (GB - GA) * UX + (GC - GA) * UY + (GE - GA) * UZ
				+ GK0 * (UX * UY) + GK1 * (UY * UZ) + GK2 * (UZ * UX) + GK3 * (UX * UY * UZ);
			const V3<T> DerivPart{
				DUX * ((VB - VA) + UY * K0 + UZ * K2 + UY * UZ * K3),
				DUY * ((VC - VA) + UZ * K1 + UX * K0 + UZ * UX * K3),
				DUZ * ((VE - VA) + UX * K2 + UY * K1 + UX * UY * K3)};
			OutGrad = GradPart + DerivPart;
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
		const uint8_t* Gi = CornerMemo::Get().Lookup(Seed, IX, IY, IZ);
		V3<double> G[8];
		for (int32_t K = 0; K < 8; ++K)
		{
			const double* T = GradTable[Gi[K]];
			G[K] = {T[0], T[1], T[2]};
		}
		NoiseSample S;
		V3<double> Grad;
		NoiseCore<double>(FX, FY, FZ, G, S.Value, Grad);
		S.Gradient = {Grad.X, Grad.Y, Grad.Z};
		return S;
	}

	/** Two independent gradient-noise evaluations at once; each equals GradientNoise() bit for bit. */
	inline void GradientNoise2(uint64_t SeedA, const DVec3& PA, uint64_t SeedB, const DVec3& PB, NoiseSample& OutA, NoiseSample& OutB)
	{
		using namespace Detail;
		int64_t AX, AY, AZ, BX, BY, BZ;
		const double FAX = FloorToInt(PA.X, AX), FAY = FloorToInt(PA.Y, AY), FAZ = FloorToInt(PA.Z, AZ);
		const double FBX = FloorToInt(PB.X, BX), FBY = FloorToInt(PB.Y, BY), FBZ = FloorToInt(PB.Z, BZ);
		CornerMemo& Memo = CornerMemo::Get();
		uint8_t Ia[8], Ib[8];
		{
			const uint8_t* G0 = Memo.Lookup(SeedA, AX, AY, AZ);
			for (int32_t K = 0; K < 8; ++K) Ia[K] = G0[K];
			const uint8_t* G1 = Memo.Lookup(SeedB, BX, BY, BZ); // may evict SeedA's entry: copied above
			for (int32_t K = 0; K < 8; ++K) Ib[K] = G1[K];
		}
		V3<Pair> G[8] = {
			{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0},
			{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}};
		for (int32_t K = 0; K < 8; ++K)
		{
			const double* A = GradTable[Ia[K]];
			const double* B = GradTable[Ib[K]];
			G[K] = {Pair(A[0], B[0]), Pair(A[1], B[1]), Pair(A[2], B[2])};
		}
		Pair Value(0.0);
		V3<Pair> Grad{0.0, 0.0, 0.0};
		NoiseCore<Pair>(Pair(FAX, FBX), Pair(FAY, FBY), Pair(FAZ, FBZ), G, Value, Grad);
		OutA.Value = Value.Lane0();
		OutB.Value = Value.Lane1();
		OutA.Gradient = {Grad.X.Lane0(), Grad.Y.Lane0(), Grad.Z.Lane0()};
		OutB.Gradient = {Grad.X.Lane1(), Grad.Y.Lane1(), Grad.Z.Lane1()};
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
		/** Ridged: the slope of the crest weight counts too. Without it the gradient is off by up to a fifth where octaves
		 *  meet, which shows as wrong light on steep rock. Off for the older layers, whose golden hashes hold it. */
		bool bTrueGradient = false;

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
		const double Norm = 1.0 / L.AmplitudeSum();

		// Pass 1: which octaves run, and the raw noise of each, two octaves per SIMD call. The
		// octaves are independent of each other; only the combination below is sequential.
		constexpr int32_t MaxBatched = 32; // the asset clamps Octaves to 16
		NoiseSample Raw[MaxBatched];
		double Fades[MaxBatched];
		double Freqs[MaxBatched];
		int32_t Count = 0;
		{
			double Freq = 1.0 / L.Wavelength;
			double Wave = L.Wavelength;
			uint64_t PendingSeed = 0;
			DVec3 PendingP;
			for (int32_t I = 0; I < L.Octaves && I < MaxBatched; ++I)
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
				const DVec3 OctP = P * Freq + Shift;
				Fades[Count] = Fade;
				Freqs[Count] = Freq;
				if (Count & 1)
				{
					GradientNoise2(PendingSeed, PendingP, OctSeed, OctP, Raw[Count - 1], Raw[Count]);
				}
				else
				{
					PendingSeed = OctSeed;
					PendingP = OctP;
				}
				++Count;
				Freq *= L.Lacunarity;
				Wave /= L.Lacunarity;
			}
			if (Count & 1)
			{
				Raw[Count - 1] = GradientNoise(PendingSeed, PendingP);
			}
		}

		// Pass 2: combine in octave order, exactly as a one-octave-at-a-time loop would.
		double Amp = 1.0;
		double Weight = 1.0; // ridged: previous octave's crest weight
		DVec3 WeightGradient{};
		DVec3 Accum{};       // erosion: accumulated gradient (unnormalised)
		for (int32_t I = 0; I < Count; ++I)
		{
			NoiseSample N = Raw[I];
			N.Gradient = N.Gradient * Freqs[I]; // per metre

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
				if (L.bTrueGradient)
				{
					G += WeightGradient * R2;
					WeightGradient = R2 < 1.0 ? GR2 : DVec3{};
				}
				Weight = R2 < 1.0 ? (R2 > 0.0 ? R2 : 0.0) : 1.0;
				break;
			}
			}

			double OctAmp = Amp * Fades[I];
			if (L.Erosion > 0.0 && I > 0)
			{
				const double Damp = 1.0 / (1.0 + L.Erosion * Accum.LengthSquared() * L.Wavelength * L.Wavelength);
				OctAmp *= Damp; // gradient of Damp itself is ignored: a slope heuristic, not physics
			}
			Out.Value += V * OctAmp;
			Out.Gradient += G * OctAmp;
			Accum += G * Amp;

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
