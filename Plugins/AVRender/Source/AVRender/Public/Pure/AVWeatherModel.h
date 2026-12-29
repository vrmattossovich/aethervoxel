// Copyright AetherVoxel. All rights reserved.
//
// AVWeatherModel.h — planetary weather as a pure function, in double math (no Unreal), tested in CI.
//
// Weather(direction, universal time) for one body is evaluated on the CPU into a cube-sphere
// atlas texture (6 faces, 1-texel gutters) that the volumetric cloud material samples, and point-
// sampled at the camera for rain, wind, wetness and lightning. Because it is a function of
// (seed, archetype, climate, time) and not a simulation, every client that agrees on the
// universal clock sees the same clouds, time warp just works, and there is no state to save.
//
// Model (per body; every number comes from archetype data, never from biome names):
//   * Climate: moisture and temperature from IAVPlanetSurface::QuerySurface, cached per texel.
//   * Zonal circulation: wind U(lat) = W (0.2 - 0.8 cos 6 lat) cos lat gives easterly trades at
//     the equator, westerlies at mid latitudes and polar easterlies, and the angular drift
//     U / (R cos lat) = W (0.2 - 0.8 cos 6 lat) / R has no polar singularity.
//   * Synoptic field: fBm on the unit sphere scaled to the body (systems ~R/4 across), advected
//     by rotating the sample point upstream about the spin axis (+Z). Differential rotation
//     shears a field without bound, so the field lives in epochs: epoch k is born at k*T and
//     blended in over [k*T, (k+1)*T] while epoch k-1 fades out. Every epoch is at most 2T old.
//   * Cover = archetype coverage scaled by moisture, plus an ITCZ band, minus subtropical
//     highs, plus synoptic noise; storms are convective cells where it is warm and moist.
//   * Rain where cover is thick; snow when the ground is below +1 C; dust where it is dry.
//   * Climate eras and disasters (AVCore Pure/AVHazards.h): the era shifts temperature and
//     moisture and scales storms and dust (set on WorldParams by the hazard subsystem); live
//     events overlay ash, dust walls, blizzards, eruption columns and superstorms on top of the
//     natural field, so the clouds, camera effects and wind all see the same disaster.
//
// Atlas layout (shared with the cloud material's HLSL, keep the two in step):
//   face f in 0..5 = +X, -X, +Y, -Y, +Z, -Z at column f % 3, row f / 3; each face is FaceSize
//   texels plus a 1-texel gutter on every side (Stride = FaceSize + 2). Face coordinates use an
//   equal-angle warp w = atan(u) * 4 / pi, so texels are within 1.4x of the same size. Gutter
//   texels hold the field evaluated just past the face edge, so bilinear filtering is continuous
//   across faces.

#pragma once

#include "Pure/AVHash.h"
#include "Pure/AVHazards.h"
#include "Pure/AVMath.h"
#include "Pure/AVSnow.h"

#include <cmath>
#include <cstdint>
#include <vector>

namespace AV::Render::Weather
{
	// --- Cube-sphere atlas ----------------------------------------------------------------------

	struct FaceAxes
	{
		DVec3 N, A, B; // normal, u axis, v axis (A x B = N)
	};

	inline const FaceAxes& Face(int F)
	{
		static const FaceAxes Faces[6] = {
			{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}},
			{{-1, 0, 0}, {0, -1, 0}, {0, 0, 1}},
			{{0, 1, 0}, {-1, 0, 0}, {0, 0, 1}},
			{{0, -1, 0}, {1, 0, 0}, {0, 0, 1}},
			{{0, 0, 1}, {0, 1, 0}, {-1, 0, 0}},
			{{0, 0, -1}, {0, 1, 0}, {1, 0, 0}},
		};
		return Faces[F];
	}

	inline double WarpToFace(double U) { return std::atan(U) * (4.0 / Pi); }
	inline double FaceToWarp(double W) { return std::tan(W * (Pi / 4.0)); }

	/** Face index and warped face coordinates in [-1, 1]. */
	inline void DirectionToFace(const DVec3& D, int& OutFace, double& OutW, double& OutV)
	{
		const double AX = std::fabs(D.X), AY = std::fabs(D.Y), AZ = std::fabs(D.Z);
		if (AX >= AY && AX >= AZ)
		{
			OutFace = D.X >= 0.0 ? 0 : 1;
		}
		else if (AY >= AZ)
		{
			OutFace = D.Y >= 0.0 ? 2 : 3;
		}
		else
		{
			OutFace = D.Z >= 0.0 ? 4 : 5;
		}
		const FaceAxes& F = Face(OutFace);
		const double Inv = 1.0 / Dot(D, F.N);
		OutW = WarpToFace(Dot(D, F.A) * Inv);
		OutV = WarpToFace(Dot(D, F.B) * Inv);
	}

	/** Unit direction for warped face coordinates (values past +-1 continue onto the gutter). */
	inline DVec3 FaceToDirection(int F, double W, double V)
	{
		const FaceAxes& X = Face(F);
		return (X.N + X.A * FaceToWarp(W) + X.B * FaceToWarp(V)).Normalized();
	}

	struct Atlas
	{
		int FaceSize = 128;

		int Stride() const { return FaceSize + 2; }
		int Width() const { return 3 * Stride(); }
		int Height() const { return 2 * Stride(); }

		/** Direction at the centre of atlas texel (X, Y), gutters included. */
		DVec3 TexelDirection(int X, int Y, int* OutFace = nullptr) const
		{
			const int S = Stride();
			const int F = (X / S) + 3 * (Y / S);
			const double I = double(X % S) - 1.0 + 0.5; // -0.5 .. FaceSize + 0.5
			const double J = double(Y % S) - 1.0 + 0.5;
			if (OutFace)
			{
				*OutFace = F;
			}
			return FaceToDirection(F, I / FaceSize * 2.0 - 1.0, J / FaceSize * 2.0 - 1.0);
		}

		/** Continuous texel coordinates (texel centres at +0.5) of a direction, for bilinear lookup. */
		void DirectionToTexel(const DVec3& D, double& OutX, double& OutY) const
		{
			int F = 0;
			double W = 0.0, V = 0.0;
			DirectionToFace(D, F, W, V);
			const int S = Stride();
			OutX = double((F % 3) * S) + 1.0 + (W + 1.0) * 0.5 * FaceSize;
			OutY = double((F / 3) * S) + 1.0 + (V + 1.0) * 0.5 * FaceSize;
		}
	};

	/**
	 * True when a cell raining hard enough to draw rain shafts lies within AngleRad of Dir, from the
	 * RGBA8 atlas (R cover, B precipitation; thresholds as in M_AVClouds). Rings of nearest-texel
	 * lookups about one texel apart: ~800 lookups for 100 km on a 500 km planet.
	 */
	inline bool AnyShaftsNear(const Atlas& A, const uint8_t* Rgba, const DVec3& Dir, double AngleRad)
	{
		const DVec3 N = Dir.Normalized();
		const DVec3 Ref = std::fabs(N.Z) < 0.9 ? DVec3{0, 0, 1} : DVec3{1, 0, 0};
		const DVec3 T = Cross(Ref, N).Normalized();
		const DVec3 B = Cross(N, T);
		const double Texel = Pi / 2.0 / A.FaceSize;
		const double Wanted = std::ceil(AngleRad / Texel);
		const int Rings = Wanted < 1.0 ? 1 : (Wanted > 32.0 ? 32 : int(Wanted));
		for (int R = 0; R <= Rings; ++R)
		{
			const double Angle = AngleRad * R / Rings;
			const int Count = R == 0 ? 1 : 6 * R + 2;
			for (int I = 0; I < Count; ++I)
			{
				const double Phi = 2.0 * Pi * I / Count;
				const DVec3 D = N * std::cos(Angle) + (T * std::cos(Phi) + B * std::sin(Phi)) * std::sin(Angle);
				double X = 0.0, Y = 0.0;
				A.DirectionToTexel(D, X, Y);
				const uint8_t* P = Rgba + (size_t(Y) * size_t(A.Width()) + size_t(X)) * 4;
				if (P[2] > 0.08 * 255.0 && P[0] > 0.55 * 255.0)
				{
					return true;
				}
			}
		}
		return false;
	}

	// --- Noise ----------------------------------------------------------------------------------

	inline double Smooth(double T) { return T * T * T * (T * (T * 6.0 - 15.0) + 10.0); }

	/** Value noise on the integer lattice, quintic interpolation, range [0, 1). */
	inline double ValueNoise(uint64_t Seed, const DVec3& P)
	{
		const double FX = std::floor(P.X), FY = std::floor(P.Y), FZ = std::floor(P.Z);
		const int64_t IX = int64_t(FX), IY = int64_t(FY), IZ = int64_t(FZ);
		const double TX = Smooth(P.X - FX), TY = Smooth(P.Y - FY), TZ = Smooth(P.Z - FZ);
		auto H = [&](int64_t DX, int64_t DY, int64_t DZ) { return HashToUnit(HashLattice(Seed, IX + DX, IY + DY, IZ + DZ)); };
		auto L = [](double A, double B, double T) { return A + (B - A) * T; };
		const double X00 = L(H(0, 0, 0), H(1, 0, 0), TX), X10 = L(H(0, 1, 0), H(1, 1, 0), TX);
		const double X01 = L(H(0, 0, 1), H(1, 0, 1), TX), X11 = L(H(0, 1, 1), H(1, 1, 1), TX);
		return L(L(X00, X10, TY), L(X01, X11, TY), TZ);
	}

	/** fBm normalised to [0, 1] (mean ~0.5). */
	inline double Fbm(uint64_t Seed, const DVec3& P, int Octaves)
	{
		double Sum = 0.0, Amp = 1.0, Norm = 0.0, F = 1.0;
		for (int O = 0; O < Octaves; ++O)
		{
			Sum += Amp * ValueNoise(Seed + uint64_t(O) * 0x9E37ull, P * F);
			Norm += Amp;
			Amp *= 0.5;
			F *= 2.03;
		}
		return Sum / Norm;
	}

	inline double Saturate(double X) { return X < 0.0 ? 0.0 : (X > 1.0 ? 1.0 : X); }
	inline double SmoothStep(double A, double B, double X)
	{
		const double T = Saturate((X - A) / (B - A));
		return T * T * (3.0 - 2.0 * T);
	}

	// --- Model ----------------------------------------------------------------------------------

	/** One body's weather personality (from FAVAtmosphereInfo) and size. */
	struct WorldParams
	{
		uint64_t Seed = 0;
		double Radius = 500000.0;      // m
		double Coverage = 0.5;         // archetype mean cloud cover
		double Precipitation = 1.0;    // archetype scale, 0 = never
		double Storminess = 0.35;
		double DustStorms = 0.0;
		double WindSpeed = 12.0;       // m/s
		double EpochSeconds = 6.0 * 3600.0;
		double CloudBase = 1500.0;     // m, also sets the boundary-layer depth
		double CloudTop = 9500.0;      // m, taken as the tropopause (jet level)
		double ScaleHeight = 8500.0;   // m, wind decays above the tropopause
		bool bHasAtmosphere = true;

		/** Climate era (AV::Hazard::ClimateAt): added to every texel's climate. */
		double TemperatureOffsetC = 0.0;
		double MoistureOffset = 0.0;
		/** Live disaster events on this body (warning or active around the atlas time). */
		std::vector<Hazard::Event> Hazards;

		/**
		 * Debug override (AV.Weather.Force*): a disc of forced weather around Dir, so the atlas (the
		 * clouds and rain shafts), the camera effects and the wind all agree. Values < 0 are off.
		 */
		struct ForceZone
		{
			DVec3 Dir{0, 0, 1};
			double RadiusM = 20000.0;
			double Rain = -1.0, Storm = -1.0, Dust = -1.0;
			double WindMs = -1.0;       // surface wind speed; the direction stays the weather's
			double TemperatureC = 1e3;  // ground temperature (snow below 1 C); 1000 = off
			bool HasTemperature() const { return TemperatureC < 999.0; }
			bool Active() const { return Rain >= 0.0 || Storm >= 0.0 || Dust >= 0.0 || WindMs >= 0.0 || HasTemperature(); }
		} Force;
	};

	/** Static climate under one direction (cached per texel from IAVPlanetSurface). */
	struct Climate
	{
		double Moisture = 0.5;      // 0..1
		double TemperatureC = 15.0; // at the ground
		bool bWater = false;        // ocean or lake surface
	};

	/** The weather in one place at one time. Wind in m/s along local east / north. */
	struct Cell
	{
		double Coverage = 0.0;
		double Convection = 0.0;
		double Precipitation = 0.0;
		double Dust = 0.0;
		double Storm = 0.0;
		double WindEast = 0.0;
		double WindNorth = 0.0;
		bool bSnow = false;
		double Ash = 0.0;   // part of Dust that is volcanic ash (0..1, camera effects tint it grey)
		double Icing = 0.0; // freezing glaze rate 0..1 (ice storms)
	};

	/** Zonal wind at latitude (radians), m/s, positive toward the east (with the spin). */
	inline double ZonalWind(double Lat, double W)
	{
		return W * (0.2 - 0.8 * std::cos(6.0 * Lat)) * std::cos(Lat);
	}

	/** Angular drift rate about the spin axis at latitude, rad/s (the cos lat cancels). */
	inline double ZonalDriftRate(double Lat, double W, double Radius)
	{
		return W * (0.2 - 0.8 * std::cos(6.0 * Lat)) / Radius;
	}

	/** Rotate a unit direction about +Z by Angle radians. */
	inline DVec3 RotateZ(const DVec3& D, double Angle)
	{
		const double C = std::cos(Angle), S = std::sin(Angle);
		return {D.X * C - D.Y * S, D.X * S + D.Y * C, D.Z};
	}

	inline double Latitude(const DVec3& D)
	{
		const double Z = D.Z < -1.0 ? -1.0 : (D.Z > 1.0 ? 1.0 : D.Z);
		return std::asin(Z);
	}

	/** Weather systems scale with the body: about R/4 across, clamped to Earth-like sizes. */
	inline double SynopticScale(double Radius)
	{
		const double L = Radius * 0.25;
		return L < 60000.0 ? 60000.0 : (L > 1500000.0 ? 1500000.0 : L);
	}

	struct EpochFields
	{
		double Synoptic = 0.5; // large-scale cover anomaly
		double Storm = 0.5;    // convective cell seed
		double Dust = 0.5;     // dust-storm seed
	};

	/** The fields of one epoch at a given advection age. */
	inline EpochFields EvaluateEpoch(const WorldParams& P, const DVec3& Dir, int64_t Epoch, double Age)
	{
		const double Lat = Latitude(Dir);
		const DVec3 Up = RotateZ(Dir, -ZonalDriftRate(Lat, P.WindSpeed, P.Radius) * Age);
		const double K = P.Radius / SynopticScale(P.Radius);
		const uint64_t S = Mix64(P.Seed ^ (0xC10D5ull + uint64_t(Epoch) * 0x2545F4914F6CDD1Dull));
		// Domain warp gives fronts a comma/spiral look instead of round blobs.
		const DVec3 Q = Up * K;
		const DVec3 Warp{Fbm(S + 11, Q * 0.7, 2) - 0.5, Fbm(S + 23, Q * 0.7, 2) - 0.5, Fbm(S + 37, Q * 0.7, 2) - 0.5};
		const DVec3 QW = Q + Warp * 1.6;
		EpochFields F;
		F.Synoptic = Fbm(S + 101, QW, 4);
		F.Storm = Fbm(S + 211, QW * 3.0, 3);
		F.Dust = Fbm(S + 307, QW * 1.5, 3);
		return F;
	}

	/** Blend weights and ages of the two live epochs at time T. */
	inline void EpochsAt(double T, double EpochSeconds, int64_t& OutK, double& OutAgeNew, double& OutAgeOld, double& OutWNew)
	{
		const double E = T / EpochSeconds;
		const double KF = std::floor(E);
		OutK = int64_t(KF);
		const double A = E - KF;
		OutAgeNew = A * EpochSeconds;
		OutAgeOld = (A + 1.0) * EpochSeconds;
		OutWNew = Smooth(A);
	}

	inline Cell EvaluateNatural(const WorldParams& P, const DVec3& Dir, const Climate& C, double T)
	{
		Cell Out;
		if (!P.bHasAtmosphere)
		{
			return Out;
		}
		int64_t K = 0;
		double AgeNew = 0.0, AgeOld = 0.0, WNew = 0.0;
		EpochsAt(T, P.EpochSeconds, K, AgeNew, AgeOld, WNew);
		const EpochFields A = EvaluateEpoch(P, Dir, K - 1, AgeOld);
		const EpochFields B = EvaluateEpoch(P, Dir, K, AgeNew);
		auto Mix = [WNew](double X, double Y) { return X + (Y - X) * WNew; };
		// Sum of two independent fields shrinks the variance at the mid-blend; restore it.
		const double VarFix = 1.0 / std::sqrt((1.0 - WNew) * (1.0 - WNew) + WNew * WNew);
		const double Syn = 0.5 + (Mix(A.Synoptic, B.Synoptic) - 0.5) * VarFix;
		const double StormSeed = 0.5 + (Mix(A.Storm, B.Storm) - 0.5) * VarFix;
		const double DustSeed = 0.5 + (Mix(A.Dust, B.Dust) - 0.5) * VarFix;

		const double Lat = Latitude(Dir);
		const double LatDeg = Lat * (180.0 / Pi);
		const double Moist = Saturate(C.bWater ? std::fmax(C.Moisture, 0.8) : C.Moisture);
		// Hadley cells: rising, cloudy ITCZ at the equator; dry sinking air near +-25 deg.
		const double Itcz = 0.18 * std::exp(-(LatDeg * LatDeg) / (2.0 * 7.0 * 7.0));
		const double Sub = -0.14 * std::exp(-((std::fabs(LatDeg) - 25.0) * (std::fabs(LatDeg) - 25.0)) / (2.0 * 8.0 * 8.0));
		// Fair weather is the common case: the archetype's coverage is the mean over moist land,
		// and only the upper tail of the synoptic field reaches overcast (Kanpeki: the first
		// tuning rained at the spawn by default).
		const double Base = P.Coverage * (0.3 + 0.9 * Moist) + Itcz + Sub;
		double Cover = Base + (Syn - 0.5) * 1.5;

		// Convective storms: warm, moist air, seeded by a finer field.
		const double Warm = SmoothStep(5.0, 24.0, C.TemperatureC);
		const double StormThreshold = 0.78 - 0.18 * Saturate(P.Storminess);
		const double Storm = P.Storminess <= 0.0 ? 0.0 : SmoothStep(StormThreshold, StormThreshold + 0.1, StormSeed) * Warm * SmoothStep(0.25, 0.6, Moist);
		Cover += Storm * 0.6;
		Out.Coverage = Saturate(Cover);
		Out.Storm = Saturate(Storm);
		Out.Convection = Saturate(0.15 + 0.25 * Warm * Moist + 0.85 * Storm - 0.25 * SmoothStep(0.85, 1.0, Out.Coverage) * (1.0 - Storm));

		// Precipitation from thick cover and storms, scaled by the archetype (0 = never).
		const double Rain = SmoothStep(0.82, 1.0, Out.Coverage) * (0.35 + 0.65 * Moist) * 0.6 + Storm * 0.9;
		Out.Precipitation = Saturate(Rain * P.Precipitation);
		Out.bSnow = C.TemperatureC < 1.0;

		// Dust storms where it is dry and warm enough not to be frozen ground.
		const double Dry = 1.0 - SmoothStep(0.15, 0.4, Moist);
		const double DustThreshold = 0.8 - 0.25 * Saturate(P.DustStorms);
		Out.Dust = P.DustStorms <= 0.0 || C.bWater ? 0.0 : Saturate(SmoothStep(DustThreshold, DustThreshold + 0.12, DustSeed) * Dry * (C.TemperatureC > -5.0 ? 1.0 : 0.0));

		// Wind: zonal band plus a storm-driven gust term along the field gradient is overkill on
		// the CPU; storms simply strengthen the band and dust storms push it harder.
		const double Gust = 1.0 + 1.5 * Out.Storm + 1.2 * Out.Dust;
		Out.WindEast = ZonalWind(Lat, P.WindSpeed) * 0.45 * Gust; // surface wind ~ 45% of cloud level
		Out.WindNorth = (Syn - 0.5) * P.WindSpeed * 0.6 * Gust;
		return Out;
	}

	/** Share of the debug force zone here, 0..1 (smooth edge over the outer 40% of the radius). */
	inline double ForceWeight(const WorldParams& P, const DVec3& Dir)
	{
		const WorldParams::ForceZone& F = P.Force;
		if (!F.Active())
		{
			return 0.0;
		}
		const double CosA = Dot(Dir, F.Dir);
		const double Dist = std::acos(CosA > 1.0 ? 1.0 : (CosA < -1.0 ? -1.0 : CosA)) * P.Radius;
		return 1.0 - SmoothStep(0.6 * F.RadiusM, F.RadiusM, Dist);
	}

	/** Ground temperature with the debug zone's, C. */
	inline double ForcedTemperature(const WorldParams& P, const DVec3& Dir, double TemperatureC)
	{
		return P.Force.HasTemperature() ? TemperatureC + (P.Force.TemperatureC - TemperatureC) * ForceWeight(P, Dir) : TemperatureC;
	}

	/** Blend a cell toward the debug force zone. */
	inline void ApplyForce(const WorldParams& P, const DVec3& Dir, Cell& Out)
	{
		const WorldParams::ForceZone& F = P.Force;
		const double Wt = ForceWeight(P, Dir);
		if (Wt <= 0.0)
		{
			return;
		}
		auto Toward = [Wt](double X, double Target) { return X + (Target - X) * Wt; };
		if (F.Storm >= 0.0)
		{
			const double S = Saturate(F.Storm);
			Out.Storm = Toward(Out.Storm, S);
			Out.Convection = Toward(Out.Convection, std::fmax(Out.Convection, S));
			Out.Coverage = Toward(Out.Coverage, std::fmax(Out.Coverage, 0.7 + 0.3 * S));
			Out.Precipitation = Toward(Out.Precipitation, std::fmax(Out.Precipitation, 0.85 * S));
		}
		if (F.Rain >= 0.0)
		{
			const double R = Saturate(F.Rain);
			Out.Precipitation = Toward(Out.Precipitation, R);
			Out.Coverage = Toward(Out.Coverage, std::fmax(Out.Coverage, R > 0.0 ? 0.65 + 0.35 * R : 0.0));
		}
		if (F.Dust >= 0.0)
		{
			Out.Dust = Toward(Out.Dust, Saturate(F.Dust));
		}
		if (F.HasTemperature() && Wt > 0.5)
		{
			Out.bSnow = F.TemperatureC < 1.0;
		}
		if (F.WindMs >= 0.0)
		{
			const double Speed = std::sqrt(Out.WindEast * Out.WindEast + Out.WindNorth * Out.WindNorth);
			const double East = Speed > 0.01 ? Out.WindEast / Speed : 1.0, North = Speed > 0.01 ? Out.WindNorth / Speed : 0.0;
			Out.WindEast = Toward(Out.WindEast, East * F.WindMs);
			Out.WindNorth = Toward(Out.WindNorth, North * F.WindMs);
		}
	}

	/** Fold live disaster events into a cell (max-combine; winds scale). */
	inline void ApplyHazards(const WorldParams& P, const DVec3& Dir, double T, Cell& Out)
	{
		if (!P.bHasAtmosphere || P.Hazards.empty())
		{
			return;
		}
		double WindScale = 1.0;
		for (const Hazard::Event& E : P.Hazards)
		{
			if (Hazard::PlacementOf(E.Type) == Hazard::Placement::Global || E.Type == Hazard::Kind::Quake || !E.Active(T))
			{
				continue;
			}
			// Cheap reject before the full footprint: well outside the largest reach.
			const double Reach = E.Radius * 1.3 + 30000.0 + E.MoveSpeed * (T - E.Start);
			if (Dot(Dir, E.Center) < std::cos(std::fmin(Pi, Reach / P.Radius)))
			{
				continue;
			}
			const Hazard::Contribution C = Hazard::Contribute(P.Radius, E, Dir, T);
			if (C.Intensity <= 0.0 && C.Cover <= 0.0)
			{
				continue;
			}
			Out.Ash = std::fmax(Out.Ash, C.Ash);
			Out.Dust = std::fmax(Out.Dust, std::fmax(C.Dust, C.Ash));
			if (C.Snow > 0.0)
			{
				Out.Precipitation = std::fmax(Out.Precipitation, C.Snow);
				Out.bSnow = Out.bSnow || C.Snow > 0.05;
			}
			Out.Icing = std::fmax(Out.Icing, C.Icing);
			Out.Storm = std::fmax(Out.Storm, C.Storm);
			Out.Convection = std::fmax(Out.Convection, std::fmax(std::fmax(C.Storm, C.Plume), C.Convection));
			Out.Coverage = std::fmax(Out.Coverage, C.Cover);
			if (C.Storm > 0.3)
			{
				Out.Precipitation = std::fmax(Out.Precipitation, 0.7 * C.Storm * Saturate(P.Precipitation * 2.0));
			}
			WindScale = std::fmax(WindScale, C.WindScale);
		}
		Out.WindEast *= WindScale;
		Out.WindNorth *= WindScale;
	}

	/** The weather in one place at one time (natural field, climate era, disasters, debug force zone). */
	inline Cell Evaluate(const WorldParams& P, const DVec3& Dir, const Climate& C, double T)
	{
		Climate Era = C;
		Era.TemperatureC += P.TemperatureOffsetC;
		Era.Moisture = Saturate(Era.Moisture + P.MoistureOffset);
		Cell Out = EvaluateNatural(P, Dir, Era, T);
		ApplyHazards(P, Dir, T, Out);
		ApplyForce(P, Dir, Out);
		return Out;
	}

	/**
	 * The same where the ground's own temperature is known: it decides between rain and snow. The climate map
	 * is far too coarse for mountains; its cell is as cold as a peak, and it snowed in the 11 C valley below.
	 */
	inline Cell EvaluateAbove(const WorldParams& P, const DVec3& Dir, const Climate& C, double T, double GroundC)
	{
		Climate Era = C;
		Era.TemperatureC += P.TemperatureOffsetC;
		Era.Moisture = Saturate(Era.Moisture + P.MoistureOffset);
		Cell Out = EvaluateNatural(P, Dir, Era, T);
		Out.bSnow = GroundC + P.TemperatureOffsetC < 1.0;
		ApplyHazards(P, Dir, T, Out);
		ApplyForce(P, Dir, Out);
		return Out;
	}

	/** Pack a cell into RGBA8 for the atlas: R cover, G convection, B precipitation, A dust. */
	inline void Pack(const Cell& C, uint8_t Out[4])
	{
		auto Q = [](double X) { return uint8_t(Saturate(X) * 255.0 + 0.5); };
		Out[0] = Q(C.Coverage);
		Out[1] = Q(C.Convection);
		Out[2] = Q(C.Precipitation);
		Out[3] = Q(C.Dust);
	}

	// --- Point effects --------------------------------------------------------------------------

	/** Expected lightning strikes per second within ~15 km of a point. */
	inline double LightningRate(double Storm) { return Storm <= 0.3 ? 0.0 : 0.6 * (Storm - 0.3) / 0.7; }

	/** Horizontal visibility in metres from precipitation, dust and low cloud. */
	inline double Visibility(const Cell& C)
	{
		const double Ext = 1.0 / 60000.0 + C.Precipitation * (C.bSnow ? 1.0 / 900.0 : 1.0 / 3000.0) + C.Dust * C.Dust * (1.0 / 250.0);
		return 3.0 / Ext; // Koschmieder: V = 3.0 / extinction
	}

	/**
	 * How much of the precipitation and dust at the camera to draw at an altitude (m above the
	 * datum): all of it up to the cloud tops, none FadeDepth above them. Snow and rain fall out of
	 * the decks; above them there is nothing to fall (the saucer at 1,440 km over CloudGiant drew its
	 * ammonia snow as dark dots across the planet).
	 */
	inline double PrecipitationAltitudeFade(double Altitude, double CloudTop, double FadeDepth = 3000.0)
	{
		return 1.0 - SmoothStep(CloudTop, CloudTop + (FadeDepth > 1.0 ? FadeDepth : 1.0), Altitude);
	}

	/** Wrap a growing offset (wind drift for the cloud material) into a period of the noise tiles. */
	inline double WrapPeriodic(double X, double Period)
	{
		const double M = std::fmod(X, Period);
		return M < 0.0 ? M + Period : M;
	}

	// --- Wind at a point (flight, player, audio) -------------------------------------------------
	//
	// The cell's wind is the 10 m surface wind. Above it:
	//   * boundary layer (to Hbl = clamp(0.4 * CloudBase, 150, 1000) m): log law
	//     u(z) = u10 * ln(z / z0) / ln(10 / z0), z0 = 0.03 m on land, 0.0002 m on water;
	//   * free troposphere (Hbl .. CloudTop): a thermal-wind jet grows linearly toward the
	//     tropopause, 2x the zonal circulation (westerlies at mid latitudes, easterlies at the equator);
	//   * above the tropopause the jet decays with e-fold 0.6 * ScaleHeight.
	// Gusts are frozen value-noise turbulence in the planet frame (150 m and 50 m scales) that
	// drifts slowly in time, so a parked aircraft feels gusts and a fast one flies through them.
	// Intensity is (0.10 + 0.25 gustiness) of the local mean wind, more in the boundary layer.
	// Storm cells add updraft cores inside the cloud and downdrafts below the base, on a 3 km pattern.

	struct WindSample
	{
		DVec3 Mean;       // frame-local m/s, tangent to the surface
		DVec3 Turbulence; // frame-local m/s (gusts, updrafts and downdrafts)
		DVec3 Total() const { return Mean + Turbulence; }
	};

	inline double BoundaryLayerTop(const WorldParams& P)
	{
		const double H = 0.4 * P.CloudBase;
		return H < 150.0 ? 150.0 : (H > 1000.0 ? 1000.0 : H);
	}

	/** Log-law factor relative to the 10 m wind (1 at 10 m). */
	inline double LogProfile(double HeightM, bool bWater)
	{
		const double Z0 = bWater ? 0.0002 : 0.03;
		const double Z = HeightM < 1.0 ? 1.0 : HeightM;
		return std::log(Z / Z0) / std::log(10.0 / Z0);
	}

	/** Mean wind at altitude (m above the mean radius), frame-local m/s. */
	inline DVec3 MeanWind(const WorldParams& P, const DVec3& Dir, const Cell& C, bool bWater, double AltitudeM)
	{
		if (!P.bHasAtmosphere)
		{
			return {};
		}
		const DVec3 Up = Dir.Normalized();
		DVec3 East = Cross(DVec3{0, 0, 1}, Up);
		if (East.LengthSquared() < 1e-12)
		{
			East = DVec3{1, 0, 0}; // pole: any tangent
		}
		East = East.Normalized();
		const DVec3 North = Cross(Up, East);
		const DVec3 Surface = East * C.WindEast + North * C.WindNorth;
		const double Hbl = BoundaryLayerTop(P);
		const double Top = P.CloudTop > Hbl + 1000.0 ? P.CloudTop : Hbl + 1000.0;
		if (AltitudeM <= Hbl)
		{
			return Surface * LogProfile(AltitudeM, bWater);
		}
		const double Lat = std::asin(Up.Z < -1.0 ? -1.0 : (Up.Z > 1.0 ? 1.0 : Up.Z));
		const double Jet = 2.0 * ZonalWind(Lat, P.WindSpeed);
		const double Rise = AltitudeM < Top ? (AltitudeM - Hbl) / (Top - Hbl) : std::exp(-(AltitudeM - Top) / (0.6 * P.ScaleHeight));
		const double Low = AltitudeM < Top ? 1.0 : Rise; // the boundary-layer wind decays aloft too
		return Surface * (LogProfile(Hbl, bWater) * Low) + East * (Jet * Rise);
	}

	/** Centred value noise, unit-ish standard deviation. */
	inline double SignedNoise(uint64_t Seed, const DVec3& P) { return (ValueNoise(Seed, P) - 0.5) * 5.8; } // 3D quintic value noise has std ~0.17

	/**
	 * Mean wind plus turbulence at a frame-local position (metres) and universal time T. Continuous
	 * in position and time; a pure function of its inputs.
	 */
	inline WindSample WindAt(const WorldParams& P, const DVec3& PosM, const Cell& C, bool bWater, double AltitudeM, double Gustiness, double T)
	{
		WindSample Out;
		if (!P.bHasAtmosphere || PosM.LengthSquared() < 1.0)
		{
			return Out;
		}
		const DVec3 Up = PosM.Normalized();
		Out.Mean = MeanWind(P, Up, C, bWater, AltitudeM);
		const double Hbl = BoundaryLayerTop(P);
		const double Speed = std::sqrt(Out.Mean.LengthSquared());
		const double InBl = AltitudeM <= Hbl ? 1.0 : 0.3 + 0.7 * std::exp(-(AltitudeM - Hbl) / Hbl);
		const double Sigma = (0.10 + 0.25 * Gustiness) * InBl * (Speed > 2.0 ? Speed : 2.0) + C.Storm * 2.5;
		// Slow drift through a fourth "dimension" keeps gusts alive for a parked aircraft.
		const double Drift = WrapPeriodic(T * 0.35, 4096.0);
		const uint64_t S = P.Seed ^ 0x6057ull;
		DVec3 G;
		for (int Axis = 0; Axis < 3; ++Axis)
		{
			const uint64_t SA = S + uint64_t(Axis) * 0x1F1Full;
			const DVec3 Q1 = PosM / 150.0 + DVec3{Drift, 0.37 * Drift, 0.0};
			const DVec3 Q2 = PosM / 50.0 + DVec3{0.0, 1.9 * Drift, 1.3 * Drift};
			const double N = 0.85 * SignedNoise(SA, Q1) + 0.5 * SignedNoise(SA + 7, Q2);
			(Axis == 0 ? G.X : (Axis == 1 ? G.Y : G.Z)) = N * Sigma;
		}
		// Vertical gusts are weaker, and vanish at the ground.
		const double Vg = Dot(G, Up);
		const double GroundDamp = AltitudeM <= 0.0 ? 0.0 : (AltitudeM >= 60.0 ? 1.0 : AltitudeM / 60.0);
		G = G - Up * (Vg * (1.0 - 0.5 * GroundDamp));
		// Storm convection: updraft cores in the cloud, rain-cooled downdrafts below the base.
		double W = 0.0;
		if (C.Storm > 0.0)
		{
			const double Cn = ValueNoise(S + 101, PosM / 3000.0 + DVec3{0.0, 0.0, WrapPeriodic(T / 900.0, 4096.0)});
			const double Core = SmoothStep(0.55, 0.8, Cn);
			const double Shaft = 1.0 - SmoothStep(0.2, 0.45, Cn);
			const double Base = P.CloudBase > 300.0 ? P.CloudBase : 300.0;
			const double Top = P.CloudTop > Base + 1000.0 ? P.CloudTop : Base + 1000.0;
			const double InCloud = AltitudeM <= 0.3 * Base || AltitudeM >= Top ? 0.0 : std::sin(3.14159265358979 * (AltitudeM - 0.3 * Base) / (Top - 0.3 * Base));
			const double Below = AltitudeM >= Top ? 0.0 : (AltitudeM <= 0.0 ? 0.0 : (AltitudeM < 300.0 ? AltitudeM / 300.0 : 1.0));
			W = C.Storm * (12.0 * Core * InCloud - 8.0 * Shaft * Below);
		}
		Out.Turbulence = G + Up * W;
		return Out;
	}

	/**
	 * Ground wetness, 0..1: rain wets at up to ~1/(4 min) at full intensity; it dries over ~20
	 * minutes at 20 C, slower in the cold and faster in heat (game time, so warp speeds it up).
	 */
	inline double StepWetness(double W, double Rain, double TemperatureC, double Dt)
	{
		const double Wet = Rain > 0.0 ? Rain / 240.0 : 0.0;
		const double Dry = (1.0 / 1200.0) * std::fmax(0.15, 1.0 + (TemperatureC - 20.0) * 0.05);
		return Saturate(W + (Wet - (Rain > 0.05 ? 0.0 : Dry)) * Dt);
	}

	/**
	 * Ground state for a place we have no history for (the camera jumped there): wet if it is raining
	 * now, snow-covered if it is snowing now, otherwise dry. The integrators take over from here.
	 */
	inline void EstimateGround(const Cell& C, double& OutWetness, double& OutSnow)
	{
		const double P = C.Precipitation < 0.05 ? 0.0 : C.Precipitation;
		OutWetness = C.bSnow ? 0.0 : Saturate(P * 3.0);
		OutSnow = C.bSnow ? Saturate(P * 2.0) : 0.0;
	}

	/** Metres the camera may move before ground wetness integrated at the old spot no longer applies. */
	constexpr double GroundStateRadius = 3000.0;

	/** Snow cover, 0..1 (a depth, Pure/AVSnow.h): full in ~15 minutes of heavy snow; melts above 0 C in ~30 minutes at 10 C. */
	inline double StepSnow(double S, double Snowfall, double TemperatureC, double Dt)
	{
		const double Accum = Snowfall / Snow::FullCoverSeconds;
		const double Melt = TemperatureC > 0.0 ? TemperatureC / 18000.0 : 0.0;
		return Saturate(S + (Accum - Melt) * Dt);
	}

	/**
	 * Fill an atlas (RGBA8, row-major Width x Height) for time T. ClimateAt gives the cached climate
	 * of each texel; it is called with the texel index. Rows [Row0, Row1) only, so the caller can
	 * split the work across threads.
	 */
	template <typename ClimateFn>
	void FillAtlasRows(const Atlas& A, const WorldParams& P, double T, ClimateFn&& ClimateAt, int Row0, int Row1, uint8_t* Rgba)
	{
		const int W = A.Width();
		for (int Y = Row0; Y < Row1; ++Y)
		{
			for (int X = 0; X < W; ++X)
			{
				const DVec3 D = A.TexelDirection(X, Y);
				const Cell C = Evaluate(P, D, ClimateAt(Y * W + X), T);
				Pack(C, Rgba + 4u * (size_t(Y) * size_t(W) + size_t(X)));
			}
		}
	}
} // namespace AV::Render::Weather
