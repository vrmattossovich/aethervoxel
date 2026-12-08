// Copyright AetherVoxel. All rights reserved.
//
// AVGasGiantAtmosphere.h — the layers, winds and turbulence of a gas giant, by depth.
//
// The thermodynamic state (pressure, temperature, density at any depth) is BodyEnvironmentModel's
// deep polytrope; this header adds what a pilot flies through: named cloud layers, the zonal jet
// streams, shear and convective turbulence, storm updrafts and lightning. Consumers:
//   * AVRender's weather subsystem uses WindAt as the gas giant's IAVEnvironmentQuery wind (instead
//     of the rocky-world boundary-layer profile), so every vehicle and the audio feel the same air.
//   * AVFlight's saucer reads Evaluate for its instruments (layer, visibility, lightning).
//
// Layers (by pressure, so they follow the polytrope; CloudGiant depths in brackets):
//   UpperHaze        above the cloud tops (alt > CloudTop)              thin, cold, smooth
//   AmmoniaDeck      cloud tops down to 2 bar  (20 km up .. 2.6 km down)  NH3 ice, the visible bands
//   Hydrosulfide     2 .. 5 bar     (2.6 .. 12 km)    NH4SH haze, brown, jets strengthen
//   WaterClouds      5 .. 20 bar    (12 .. 34 km)     H2O clouds: convective towers, lightning
//   DeepAtmosphere   20 .. 200 bar  (34 .. 94 km)     dark, hot, dense; calmer, crushing
//   Abyss            > 200 bar      (> 94 km)         supercritical; no hull survives
//
// Winds. Zonal (east-west) jets alternate with latitude, like the belts and zones of real giants:
//   U(lat) = J (cos lat) [0.6 cos(N lat) + 0.4 cos^8 lat]
// (N = JetBands; a prograde equatorial super-rotation plus N/2 alternating jets per hemisphere).
// With depth the jets strengthen through the cloud layers (the thermal wind of the condensation
// layers, as the Galileo probe measured: ~1.5x by the water clouds) and then hold; above the
// cloud tops they decay with e-fold 1.5 scale heights. All of it is a smooth function of
// position, so a vehicle crossing a band edge feels shear rather than a step.
//
// Turbulence: frozen value-noise gusts in the planet frame (two octaves, 400 m and 200 m) that
// drift slowly through time. Their strength σ is a smooth function of ln(P) through the layer
// anchors, plus shear turbulence proportional to |dU/dlat| at band edges. The water-cloud layer
// adds convective cells (6 km pattern) with updraft cores up to StormUpdraft and downdrafts
// around them; the lightning rate follows convective activity. Continuous in space and time.

#pragma once

#include "AVMath.h"
#include "AVHash.h"
#include "AVEnvironmentModel.h"

#include <cmath>
#include <cstdint>

namespace AV::GasGiant
{
	enum class Layer : uint8_t
	{
		UpperHaze,
		AmmoniaDeck,
		Hydrosulfide,
		WaterClouds,
		DeepAtmosphere,
		Abyss,
		Count
	};

	inline const char* LayerName(Layer L)
	{
		switch (L)
		{
		case Layer::UpperHaze: return "Upper haze";
		case Layer::AmmoniaDeck: return "Ammonia decks";
		case Layer::Hydrosulfide: return "Hydrosulfide haze";
		case Layer::WaterClouds: return "Water clouds";
		case Layer::DeepAtmosphere: return "Deep atmosphere";
		case Layer::Abyss: return "Abyss";
		default: return "";
		}
	}

	/** Per-body character (defaults: the CloudGiant). Pressures in Pa. */
	struct Params
	{
		double JetSpeed = 120.0;            // m/s, peak zonal wind at the datum
		int JetBands = 6;                   // N in cos(N lat): alternating belts and zones
		double DeepJetGain = 0.5;           // jets are (1 + gain) x stronger at and below the water clouds
		double CloudTop = 20000.0;          // m above the datum: top of the ammonia decks
		double HydrosulfideTop = 2.0e5;     // Pa
		double WaterCloudTop = 5.0e5;
		double DeepTop = 2.0e6;
		double AbyssTop = 2.0e7;
		double StormUpdraft = 35.0;         // m/s, strongest convective core in the water clouds
		double Convection = 0.8;            // 0..1, how much of the water layer is convecting (Storminess)
		uint64_t Seed = 0xC10D6ull;
	};

	struct Sample
	{
		Layer LayerId = Layer::UpperHaze;
		double Altitude = 0.0;              // m above the datum (negative below)
		double Pressure = 0.0;              // Pa
		double Temperature = 0.0;           // K
		double Density = 0.0;               // kg/m^3
		DVec3 MeanWind;                     // frame-local m/s (zonal, eastward +)
		DVec3 Turbulence;                   // frame-local m/s (gusts + convection)
		double GustSigma = 0.0;             // m/s, standard deviation of the gust field here
		double Updraft = 0.0;               // m/s, convective vertical wind (+ up)
		double LightningRate = 0.0;         // strikes per second within ~15 km
		double Visibility = 0.0;            // m, horizontal
		DVec3 Wind() const { return MeanWind + Turbulence; }
	};

	// --- Small helpers ---------------------------------------------------------------------------

	inline double Smooth01(double X) { return X <= 0.0 ? 0.0 : (X >= 1.0 ? 1.0 : X * X * (3.0 - 2.0 * X)); }

	/** Quintic value noise in [0, 1), C2-continuous, deterministic (AVHash lattice). */
	inline double ValueNoise(uint64_t Seed, const DVec3& P)
	{
		const double FX = std::floor(P.X), FY = std::floor(P.Y), FZ = std::floor(P.Z);
		const int64_t IX = static_cast<int64_t>(FX), IY = static_cast<int64_t>(FY), IZ = static_cast<int64_t>(FZ);
		auto Fade = [](double T) { return T * T * T * (T * (T * 6.0 - 15.0) + 10.0); };
		const double U = Fade(P.X - FX), V = Fade(P.Y - FY), W = Fade(P.Z - FZ);
		double C[8];
		for (int I = 0; I < 8; ++I)
		{
			C[I] = HashToUnit(HashLattice(Seed, IX + (I & 1), IY + ((I >> 1) & 1), IZ + ((I >> 2) & 1)));
		}
		auto L = [](double A, double B, double T) { return A + (B - A) * T; };
		const double X00 = L(C[0], C[1], U), X10 = L(C[2], C[3], U), X01 = L(C[4], C[5], U), X11 = L(C[6], C[7], U);
		return L(L(X00, X10, V), L(X01, X11, V), W);
	}

	/** Centred value noise with a standard deviation of about 1. */
	inline double SignedNoise(uint64_t Seed, const DVec3& P) { return (ValueNoise(Seed, P) - 0.5) * 5.8; }

	inline double Wrap(double X, double Period)
	{
		const double M = std::fmod(X, Period);
		return M < 0.0 ? M + Period : M;
	}

	/** Local east and north at frame-local position P (spin axis +Z). */
	inline void LocalAxes(const DVec3& P, DVec3& Up, DVec3& East, DVec3& North)
	{
		Up = P.Normalized();
		East = Cross(DVec3{0.0, 0.0, 1.0}, Up);
		if (East.LengthSquared() < 1e-12)
		{
			East = DVec3{1.0, 0.0, 0.0};
		}
		East = East.Normalized();
		North = Cross(Up, East);
	}

	// --- Layers ----------------------------------------------------------------------------------

	inline Layer LayerAt(const Params& G, double Altitude, double Pressure)
	{
		if (Altitude > G.CloudTop) { return Layer::UpperHaze; }
		if (Pressure < G.HydrosulfideTop) { return Layer::AmmoniaDeck; }
		if (Pressure < G.WaterCloudTop) { return Layer::Hydrosulfide; }
		if (Pressure < G.DeepTop) { return Layer::WaterClouds; }
		if (Pressure < G.AbyssTop) { return Layer::DeepAtmosphere; }
		return Layer::Abyss;
	}

	/** Depth (m below the datum) where the deep polytrope reaches Pressure; 0 if at or above the datum. */
	inline double DepthOfPressure(const BodyEnvironmentModel& E, double Pressure)
	{
		if (Pressure <= E.SeaLevelPressure || E.SeaLevelPressure <= 0.0)
		{
			return 0.0;
		}
		const double Gamma = E.HeatCapacityRatio > 1.0001 ? E.HeatCapacityRatio : 1.0001;
		const double TRatio = std::pow(Pressure / E.SeaLevelPressure, (Gamma - 1.0) / Gamma);
		const double Lapse = E.AdiabaticLapseRate();
		return Lapse > 0.0 ? (TRatio - 1.0) * E.SeaLevelTemperature / Lapse : 0.0;
	}

	// --- Winds -----------------------------------------------------------------------------------

	/** Zonal profile shape at latitude Lat (radians), in units of the jet speed; and its derivative. */
	inline double ZonalShape(const Params& G, double Lat, double* OutDerivative = nullptr)
	{
		const double C = std::cos(Lat), S = std::sin(Lat);
		const double N = static_cast<double>(G.JetBands);
		const double C2 = C * C, C4 = C2 * C2, C7 = C4 * C2 * C, C8 = C4 * C4;
		const double Band = 0.6 * std::cos(N * Lat) + 0.4 * C8;
		if (OutDerivative)
		{
			const double DBand = -0.6 * N * std::sin(N * Lat) - 3.2 * C7 * S;
			*OutDerivative = -S * Band + C * DBand;
		}
		return C * Band;
	}

	/** Jet strength multiplier with altitude (negative = below the datum). */
	inline double JetDepthFactor(const Params& G, const BodyEnvironmentModel& E, double Altitude)
	{
		if (Altitude >= 0.0)
		{
			return std::exp(-Altitude / (1.5 * (E.ScaleHeight > 1.0 ? E.ScaleHeight : 1.0)));
		}
		const double WaterDepth = DepthOfPressure(E, G.WaterCloudTop);
		const double D = -Altitude;
		return 1.0 + G.DeepJetGain * Smooth01(WaterDepth > 1.0 ? D / WaterDepth : 1.0);
	}

	/** Gust standard deviation anchors per layer: base (m/s) and fraction of the local jet. */
	inline double GustSigma(const Params& G, double Altitude, double Pressure, double JetHere, double Shear)
	{
		// Anchors at the layer mid-points in ln(P); smooth in between.
		struct Anchor { double LnP; double Base; double Frac; };
		const double P0 = G.HydrosulfideTop * 0.5;
		const Anchor A[5] = {
			{std::log(P0), 1.0, 0.03},                                           // ammonia decks
			{std::log(std::sqrt(G.HydrosulfideTop * G.WaterCloudTop)), 1.5, 0.04}, // hydrosulfide
			{std::log(std::sqrt(G.WaterCloudTop * G.DeepTop)), 3.0, 0.06},        // water clouds
			{std::log(std::sqrt(G.DeepTop * G.AbyssTop)), 1.0, 0.02},             // deep
			{std::log(G.AbyssTop * 4.0), 0.5, 0.01}};                             // abyss
		const double LnP = std::log(Pressure > 1.0 ? Pressure : 1.0);
		double Base = A[0].Base, Frac = A[0].Frac;
		if (LnP >= A[4].LnP)
		{
			Base = A[4].Base;
			Frac = A[4].Frac;
		}
		else
		{
			for (int I = 0; I < 4; ++I)
			{
				if (LnP >= A[I].LnP && LnP < A[I + 1].LnP)
				{
					const double T = Smooth01((LnP - A[I].LnP) / (A[I + 1].LnP - A[I].LnP));
					Base = A[I].Base + (A[I + 1].Base - A[I].Base) * T;
					Frac = A[I].Frac + (A[I + 1].Frac - A[I].Frac) * T;
					break;
				}
			}
		}
		double Sigma = Base + Frac * std::fabs(JetHere) + 0.04 * Shear;
		if (Altitude > G.CloudTop)
		{
			Sigma *= std::exp(-(Altitude - G.CloudTop) / 5000.0); // smooth above the decks
		}
		return Sigma;
	}

	/**
	 * Everything at a frame-local position P (metres) and universal time T: layer, air state,
	 * mean wind, turbulence, convection, lightning, visibility. A pure function of its inputs.
	 */
	inline Sample Evaluate(const Params& G, const BodyEnvironmentModel& E, const DVec3& P, double T)
	{
		Sample S;
		if (P.LengthSquared() < 1.0)
		{
			return S;
		}
		S.Altitude = E.Altitude(P);
		S.Pressure = E.Pressure(P);
		S.Temperature = E.Temperature(P);
		S.Density = E.AirDensity(P);
		S.LayerId = LayerAt(G, S.Altitude, S.Pressure);

		DVec3 Up, East, North;
		LocalAxes(P, Up, East, North);
		const double Lat = std::asin(Up.Z < -1.0 ? -1.0 : (Up.Z > 1.0 ? 1.0 : Up.Z));
		double DShape = 0.0;
		const double Depth = JetDepthFactor(G, E, S.Altitude);
		const double Jet = G.JetSpeed * ZonalShape(G, Lat, &DShape) * Depth;
		S.MeanWind = East * Jet;
		const double Shear = std::fabs(G.JetSpeed * DShape * Depth) / static_cast<double>(G.JetBands > 0 ? G.JetBands : 1);

		// Gusts: two octaves of frozen noise drifting through time (keeps a hovering craft busy).
		S.GustSigma = GustSigma(G, S.Altitude, S.Pressure, Jet, Shear);
		const double Drift = Wrap(T * 0.25, 4096.0);
		DVec3 Gust;
		for (int Axis = 0; Axis < 3; ++Axis)
		{
			const uint64_t SA = Mix64(G.Seed ^ 0x6A57ull) + uint64_t(Axis) * 0x1F1Full;
			const DVec3 Q1 = P / 400.0 + DVec3{Drift, 0.41 * Drift, 0.0};
			const DVec3 Q2 = P / 200.0 + DVec3{0.0, 1.7 * Drift, 1.1 * Drift};
			const double N = 0.85 * SignedNoise(SA, Q1) + 0.4 * SignedNoise(SA + 7, Q2);
			(Axis == 0 ? Gust.X : (Axis == 1 ? Gust.Y : Gust.Z)) = N * S.GustSigma;
		}
		// Stratified air: vertical gusts are weaker than horizontal ones.
		const double Vg = Dot(Gust, Up);
		Gust = Gust - Up * (0.4 * Vg);

		// Convection in the water clouds (fading in from the hydrosulfide layer, out into the deep).
		const double LnP = std::log(S.Pressure > 1.0 ? S.Pressure : 1.0);
		const double InWater = Smooth01((LnP - std::log(G.WaterCloudTop * 0.6)) / std::log(2.0))
			* (1.0 - Smooth01((LnP - std::log(G.DeepTop)) / std::log(2.5)));
		if (InWater > 0.0 && G.Convection > 0.0)
		{
			const double Cn = ValueNoise(Mix64(G.Seed ^ 0xC0Full), P / 6000.0 + DVec3{0.0, 0.0, Wrap(T / 1200.0, 4096.0)});
			const double Core = Smooth01((Cn - 0.6) / 0.2);
			const double Sink = 1.0 - Smooth01((Cn - 0.2) / 0.25);
			S.Updraft = InWater * G.Convection * (G.StormUpdraft * Core - 0.35 * G.StormUpdraft * Sink);
			S.LightningRate = InWater * G.Convection * 0.8 * Core;
		}
		S.Turbulence = Gust + Up * S.Updraft;

		// Visibility: haze and cloud extinction grow with density; the cloud layers are thickest.
		const double Cloud = (S.LayerId == Layer::AmmoniaDeck || S.LayerId == Layer::WaterClouds) ? 1.0 : (S.LayerId == Layer::Hydrosulfide ? 0.6 : 0.2);
		const double Ext = 1.0 / 80000.0 + (S.Density > 0.0 ? S.Density : 0.0) * (1.0 / 40000.0) + Cloud * (1.0 / 4000.0);
		S.Visibility = 3.0 / Ext;
		return S;
	}

	/** Mean wind + turbulence only (IAVEnvironmentQuery wind for a gas giant), frame-local m/s. */
	inline DVec3 WindAt(const Params& G, const BodyEnvironmentModel& E, const DVec3& P, double T)
	{
		return Evaluate(G, E, P, T).Wind();
	}
} // namespace AV::GasGiant
