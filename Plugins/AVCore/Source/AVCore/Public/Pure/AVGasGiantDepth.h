// Copyright AetherVoxel. All rights reserved.
//
// AVGasGiantDepth.h — what the inside of a gas giant looks like below its cloud tops.
//
// From orbit and down through the ammonia decks the giant is drawn by the analytic impostor
// (AVGasGiantLook.h) and the volumetric cloud layer, which spans the datum to the cloud tops. Below
// the datum nothing else is in the scene: the sky model ends at its ground there, so a saucer at
// 4 bar saw a black starfield under the cloud base (full playtest, PR 50). In reality it is inside
// an optically thick haze lit only by sunlight that has diffused down through the decks above it.
//
// This header gives, for a camera at some altitude, everything a renderer needs to draw that medium:
//
//   Extinction(h)  local haze extinction, 1/m. The same three terms as GasGiant::Evaluate's
//                  visibility (clear-air floor, density-proportional haze, cloud mass), but with
//                  the cloud term smooth in ln P across the layer boundaries, so the haze never
//                  jumps as the saucer crosses one.
//   TauAbove       optical depth from the camera up through the decks to space.
//   Direct         fraction of the sun's beam that reaches the camera: exp(-tau / mu0).
//   Diffuse        fraction of the top-of-atmosphere illuminance arriving as diffuse light, per
//                  channel. Two-stream diffusion through a scattering slab,
//                      T = mu0' / (1 + 3/4 (1 - g) tau) * exp(-sum k tau),
//                  k = sqrt(3 (1 - w)(1 - g w)) the diffusion absorption coefficient of each
//                  layer's haze (w = single-scattering albedo). The hydrosulfide haze absorbs blue,
//                  so the light turns brown with depth; the deep layers absorb strongly and it
//                  fades to a dim red murk.
//   Luminance      luminance of the haze in every direction, per unit sun illuminance: the
//                  diffuse field Diffuse / pi tinted by the local haze colour.
//   Blend          1 everywhere inside the decks and below them, easing to 0 over the top 3 km
//                  of the deck. Seen from inside, the volumetric clouds are a dark, grainy, self-
//                  shadowed march (Kanpeki, 5 km up in the deck), so near the camera the deck is
//                  this haze instead: the cloud material fades its density out within ~12 km of the
//                  camera by the same blend, and the deck's structure shows only farther away.
//                  Its base also thins into the haze below, so there is no cloud wall to cross.
//   PrecipitationAtDepth  how much falls here: ammonia snow in the decks, thin through the
//                  hydrosulfide haze, water rain (or snow where it is still below 273 K) in the
//                  water clouds, and nothing below their base, where it has evaporated.
//
// All of it is a pure function of (Params, BodyEnvironmentModel, altitude, sun cosine).

#pragma once

#include "AVMath.h"
#include "AVEnvironmentModel.h"
#include "AVGasGiantAtmosphere.h"
#include "AVGasGiantLook.h"

#include <cmath>

namespace AV::GasGiant
{
	/** Optical character of one layer's haze: single-scattering co-albedo (1 - w) and colour. */
	struct HazeOptics
	{
		Rgb CoAlbedo;
		Rgb Tint;
		double Cloud = 0.0;                 // cloud mass, the Evaluate visibility term (0.2 .. 1)
	};

	inline HazeOptics LayerHaze(Layer L)
	{
		switch (L)
		{
		case Layer::UpperHaze:    return {Rgb{0.002, 0.003, 0.006}, Rgb{0.96, 0.94, 0.90}, 0.2};
		case Layer::AmmoniaDeck:  return {Rgb{0.002, 0.003, 0.006}, Rgb{0.95, 0.92, 0.86}, 1.0};
		case Layer::Hydrosulfide: return {Rgb{0.004, 0.010, 0.025}, Rgb{0.92, 0.78, 0.62}, 0.6};
		case Layer::WaterClouds:  return {Rgb{0.002, 0.003, 0.004}, Rgb{0.90, 0.88, 0.85}, 1.0};
		case Layer::DeepAtmosphere: return {Rgb{0.03, 0.06, 0.12}, Rgb{0.80, 0.56, 0.40}, 0.2};
		default:                  return {Rgb{0.08, 0.16, 0.30}, Rgb{0.70, 0.40, 0.25}, 0.2};
		}
	}

	/**
	 * Haze optics at a pressure, blended smoothly in ln P across each layer boundary (over a
	 * factor of 1.5 in pressure either side), so colour and cloud mass have no steps.
	 */
	inline HazeOptics HazeAt(const Params& G, double Altitude, double Pressure)
	{
		if (Altitude > G.CloudTop)
		{
			// Above the decks: thin upper haze, fading into the deck over the top 2 km.
			const HazeOptics Up = LayerHaze(Layer::UpperHaze), Deck = LayerHaze(Layer::AmmoniaDeck);
			// The haze thins with height above the tops (e-fold 5 km), so the column above them stays thin.
			const double T = Smooth01((Altitude - G.CloudTop) / 2000.0);
			const double Thin = std::exp(-(Altitude - G.CloudTop) / 5000.0);
			return {Deck.CoAlbedo + (Up.CoAlbedo - Deck.CoAlbedo) * T, Deck.Tint + (Up.Tint - Deck.Tint) * T,
				(Deck.Cloud + (Up.Cloud - Deck.Cloud) * T) * Thin};
		}
		const double LnP = std::log(Pressure > 1.0 ? Pressure : 1.0);
		const double Tops[4] = {G.HydrosulfideTop, G.WaterCloudTop, G.DeepTop, G.AbyssTop};
		const Layer Below[4] = {Layer::Hydrosulfide, Layer::WaterClouds, Layer::DeepAtmosphere, Layer::Abyss};
		HazeOptics H = LayerHaze(Layer::AmmoniaDeck);
		const double Half = std::log(1.5);
		for (int I = 0; I < 4; ++I)
		{
			const double T = Smooth01((LnP - (std::log(Tops[I]) - Half)) / (2.0 * Half));
			if (T <= 0.0)
			{
				break;
			}
			const HazeOptics N = LayerHaze(Below[I]);
			H = {H.CoAlbedo + (N.CoAlbedo - H.CoAlbedo) * T, H.Tint + (N.Tint - H.Tint) * T, H.Cloud + (N.Cloud - H.Cloud) * T};
		}
		return H;
	}

	/** Local haze extinction (1/m) at an altitude; the Evaluate visibility terms, smooth across layers. */
	inline double HazeExtinction(const Params& G, const BodyEnvironmentModel& E, double Altitude)
	{
		const DVec3 P{0.0, 0.0, E.Radius + Altitude};
		const double Rho = E.AirDensity(P);
		const HazeOptics H = HazeAt(G, Altitude, E.Pressure(P));
		return 1.0 / 80000.0 + (Rho > 0.0 ? Rho : 0.0) * (1.0 / 40000.0) + H.Cloud * (1.0 / 4000.0);
	}

	struct DepthLook
	{
		double Blend = 0.0;                 // 1 inside and below the decks, 0 above their tops
		double Extinction = 0.0;            // 1/m at the camera
		double Visibility = 0.0;            // m, 3 / Extinction (Koschmieder, as the saucer's VIS)
		double TauAbove = 0.0;              // optical depth to space, vertical
		Rgb Direct;                         // sun beam transmittance to the camera
		Rgb Diffuse;                        // diffuse illuminance / top-of-atmosphere sun illuminance
		Rgb Luminance;                      // haze luminance / sun illuminance (cd/m2 per lux)
		Rgb Tint;                           // local haze colour
	};

	/** Asymmetry of the haze phase function (forward-scattering cloud particles). */
	inline constexpr double HazeG = 0.55;

	/**
	 * The medium at a camera Altitude (m above the datum) with the sun at cosine Mu0 from the local
	 * zenith. Integrates the haze from the camera to 40 km above the cloud tops in 160 steps (about
	 * 10 microseconds: every frame is fine).
	 */
	inline DepthLook EvaluateDepth(const Params& G, const BodyEnvironmentModel& E, double Altitude, double Mu0)
	{
		DepthLook D;
		D.Blend = Smooth01((G.CloudTop - Altitude) / 3000.0);
		D.Extinction = HazeExtinction(G, E, Altitude);
		D.Visibility = 3.0 / D.Extinction;
		const DVec3 Here{0.0, 0.0, E.Radius + Altitude};
		D.Tint = HazeAt(G, Altitude, E.Pressure(Here)).Tint;

		// Optical depth and diffusion absorption above the camera (midpoint rule).
		const double Top = G.CloudTop + 40000.0;
		Rgb AbsTau;
		if (Altitude < Top)
		{
			const int Steps = 160;
			const double Dz = (Top - Altitude) / Steps;
			for (int I = 0; I < Steps; ++I)
			{
				const double Z = Altitude + (I + 0.5) * Dz;
				const double Dt = HazeExtinction(G, E, Z) * Dz;
				const DVec3 P{0.0, 0.0, E.Radius + Z};
				const HazeOptics H = HazeAt(G, Z, E.Pressure(P));
				auto K = [](double A)
				{
					const double W = 1.0 - A;
					return std::sqrt(3.0 * A * (1.0 - HazeG * W));
				};
				D.TauAbove += Dt;
				AbsTau = AbsTau + Rgb{K(H.CoAlbedo.R), K(H.CoAlbedo.G), K(H.CoAlbedo.B)} * Dt;
			}
		}
		// The deck carries a little light past the terminator: a soft sun cosine.
		const double Mu = Mu0 > -0.05 ? (Mu0 + 0.05) / 1.05 : 0.0;
		const double MuBeam = Mu0 > 0.02 ? Mu0 : 0.02;
		const double Beam = Mu0 > 0.0 ? std::exp(-D.TauAbove / MuBeam) : 0.0;
		// Haze reddens the beam a little (blue scatters out of it first).
		D.Direct = Rgb{Beam, Beam * std::exp(-0.05 * D.TauAbove / MuBeam), Beam * std::exp(-0.15 * D.TauAbove / MuBeam)};
		const double Slab = Mu / (1.0 + 0.75 * (1.0 - HazeG) * D.TauAbove);
		D.Diffuse = Rgb{Slab * std::exp(-AbsTau.R), Slab * std::exp(-AbsTau.G), Slab * std::exp(-AbsTau.B)};
		D.Luminance = (D.Diffuse * D.Tint) * (1.0 / Pi);
		return D;
	}
	/**
	 * Fraction of the weather's precipitation that falls at a depth below the datum (1 at and above
	 * it, where the deck's own snow falls): 0.35 through the hydrosulfide haze, 1 again in the water
	 * clouds, and none below their base (by twice the DeepTop pressure the rain has evaporated).
	 */
	inline double PrecipitationAtDepth(const Params& G, const BodyEnvironmentModel& E, double Altitude)
	{
		if (Altitude >= 0.0)
		{
			return 1.0;
		}
		const double LnP = std::log(std::fmax(E.Pressure(DVec3{0.0, 0.0, E.Radius + Altitude}), 1.0));
		const double L15 = std::log(1.5);
		double F = 1.0 + (0.35 - 1.0) * Smooth01((LnP - std::log(G.HydrosulfideTop)) / L15);
		F = F + (1.0 - F) * Smooth01((LnP - std::log(G.WaterCloudTop / 1.2)) / L15);
		return F * (1.0 - Smooth01((LnP - std::log(G.DeepTop)) / std::log(2.0)));
	}

	/** Water below 273 K falls as snow; ammonia in the decks always does. */
	inline bool PrecipitationIsSnow(const Params& G, const BodyEnvironmentModel& E, double Altitude)
	{
		const DVec3 P{0.0, 0.0, E.Radius + Altitude};
		return E.Pressure(P) < G.WaterCloudTop / 1.2 || E.Temperature(P) < 273.0;
	}
} // namespace AV::GasGiant
