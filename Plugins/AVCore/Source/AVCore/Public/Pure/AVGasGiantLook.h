// Copyright AetherVoxel. All rights reserved.
//
// AVGasGiantLook.h — what a gas giant looks like from orbit: its cloud-top albedo map (belts,
// zones, storms, polar vortices) and the optics of the haze above it (limb darkening, the limb
// glow, the thin atmospheric rim seen against space).
//
// It is the visual twin of AVGasGiantAtmosphere.h and reads the same Params, so what a pilot sees
// from orbit is the weather the saucer flies through:
//   * Belts and zones come from the jets. A zone (bright, high ammonia ice) is where the shear
//     between neighbouring jets is anticyclonic, a belt (dark, deeper NH4SH/chromophore-stained
//     cloud) where it is cyclonic: zone-ness = sign(lat) dU/dlat. So the bands sit exactly
//     between the jets the saucer rides, and a world with more JetBands has more, narrower bands.
//   * Band edges are turbulent in proportion to the shear there (Kelvin-Helmholtz rolls, wavy
//     filaments); the band interiors are smooth, long streaks (anisotropic noise, stretched ~6x
//     along the flow). Two levels of domain warping give the folded, fluid filaments of real
//     giants instead of the blobby look of plain noise.
//   * Vortices (all seeded per body): one great anticyclonic oval in a southern zone edge with a
//     pale "hollow" around it, white ovals at mid latitudes, dark "barges" (cyclones) in the belts,
//     a ring of polar cyclones around each pole, and many small eddies. Each one swirls the band
//     field around it (the surrounding streaks wrap into its collar), so storms are part of the
//     flow, not decals.
//   * Near-equatorial "hot spots" (cloud-free holes with bright plumes trailing them) and the
//     mottled, darker, bluish-grey polar caps above ~60 degrees.
//   * Colours: the archetype's band palette (AVPlanetGen Gas.BandColors), sorted by brightness
//     into zone and belt colours, desaturated toward the muted true-colour look of real giants,
//     and scaled to a physical cloud-top albedo (zones ~0.6-0.75, belts ~0.3-0.45).
//
// Optics (per unit sun irradiance E; mirrored line for line by the HLSL in
// Tools/Editor/av_setup_orbital.py, so the tests below pin the shader's behaviour):
//   Disc:  L/E = A mu0^k mu^(k-1) / pi * T  +  w P(theta) / (4 pi) * mu0 / (mu0 + mu) * (1 - T)
//          T = exp(-tau (1/mu + 1/mu0))                      (two-way transmission of the haze)
//          Minnaert law (k < 1 for a hazy, forward-scattering deck): the limb darkens on the day
//          side. The haze is bluer (tau larger in blue): at low phase its extinction dims and
//          slightly reddens the limb, as true-colour images of real giants show; at high phase its
//          forward-scattered light makes the limb and the crescent glow bright and bluish.
//          Henyey-Greenstein phase P with asymmetry g.
//   Rim:   seen against space, a ray with impact parameter b > R crosses the haze above the deck
//          along a chord of optical depth tau_t = tau exp(-(b - R)/H) sqrt(2 pi R / H)
//          (Chapman grazing approximation); L/E = w P / (4 pi) (1 - exp(-tau_t)) S, where S is
//          the sunlit fraction at the tangent point (soft over the twilight depression angle).
//          At b = R it is of the same order as the disc's limb glow (tested within 3x), so the
//          edge reads as one atmosphere. Tau is larger in blue, which tints the rim.
//
// Hand-off. From orbit the giant is one analytic sphere (UAVOrbitalSubsystem's impostor); below
// AV.Orbital.GasImpostorAltitude the volumetric cloud deck takes over, tinted from the same map
// (AVRender's M_AVClouds). HandoffOpacity cross-fades the two over an altitude band.
//
// Everything here is a pure function of (Params, palette, direction): the same map on every
// machine and in every consumer, with no Unreal dependency.

#pragma once

#include "AVMath.h"
#include "AVHash.h"
#include "AVGasGiantAtmosphere.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace AV::GasGiant
{
	/**
	 * Height of the visible cloud deck above the datum, m: the orbital impostor's shell sits here,
	 * above the highest floating islands (CloudGiant preset: 2-12 km), so none pokes through it.
	 */
	constexpr double ImpostorDeckHeight = 14000.0;

	/** Linear RGB. */
	struct Rgb
	{
		double R = 0.0, G = 0.0, B = 0.0;
		constexpr Rgb() = default;
		constexpr Rgb(double InR, double InG, double InB) : R(InR), G(InG), B(InB) {}
		constexpr Rgb operator+(const Rgb& O) const { return {R + O.R, G + O.G, B + O.B}; }
		constexpr Rgb operator-(const Rgb& O) const { return {R - O.R, G - O.G, B - O.B}; }
		constexpr Rgb operator*(double S) const { return {R * S, G * S, B * S}; }
		constexpr Rgb operator*(const Rgb& O) const { return {R * O.R, G * O.G, B * O.B}; }
		constexpr double Luminance() const { return 0.2126 * R + 0.7152 * G + 0.0722 * B; }
		constexpr double Max() const { return R > G ? (R > B ? R : B) : (G > B ? G : B); }
	};

	inline Rgb Lerp(const Rgb& A, const Rgb& B, double T) { return A + (B - A) * T; }
	inline double Clamp01(double X) { return X < 0.0 ? 0.0 : (X > 1.0 ? 1.0 : X); }
	inline double SmoothStep(double E0, double E1, double X) { return Smooth01((X - E0) / (E1 - E0)); }

	/** sRGB 8-bit to linear and back (IEC 61966-2-1). */
	inline double SrgbToLinear(double C)
	{
		return C <= 0.04045 ? C / 12.92 : std::pow((C + 0.055) / 1.055, 2.4);
	}
	inline uint8_t LinearToSrgb8(double L)
	{
		const double C = L <= 0.0031308 ? L * 12.92 : 1.055 * std::pow(Clamp01(L), 1.0 / 2.4) - 0.055;
		return static_cast<uint8_t>(std::lround(Clamp01(C) * 255.0));
	}
	inline Rgb FromSrgb8(uint8_t R, uint8_t G, uint8_t B)
	{
		return {SrgbToLinear(R / 255.0), SrgbToLinear(G / 255.0), SrgbToLinear(B / 255.0)};
	}

	enum class VortexKind : uint8_t
	{
		GreatOval,     // the big anticyclone: red-orange, quiescent core, fast collar, pale hollow
		WhiteOval,     // mid-latitude anticyclone, bright ammonia ice
		Barge,         // belt cyclone, dark red-brown
		PolarCyclone,  // ring around the pole, bluish-grey with bright spiral arms
		Eddy           // small swirl, no colour of its own
	};

	struct Vortex
	{
		VortexKind Kind = VortexKind::Eddy;
		double Lat = 0.0, Lon = 0.0;   // radians, planet-fixed (spin axis +Z, lon from +X toward +Y)
		double HalfLon = 0.05;         // half-widths along the flow and across it, radians of arc
		double HalfLat = 0.03;
		double Swirl = 1.0;            // radians the flow turns at the collar (sign = spin sense)
		DVec3 Centre, East, North;     // unit centre and its tangent axes (filled by MakeLook)
	};

	/** Haze optics above the cloud deck (see the header comment). */
	struct Optics
	{
		Rgb Tau{0.022, 0.032, 0.05};    // vertical optical depth above the deck, R G B
		Rgb Omega{0.97, 0.955, 0.93};  // single-scattering albedo (giant hazes absorb a little blue)
		double G = 0.55;               // Henyey-Greenstein asymmetry (forward-scattering haze)
		double MinnaertK = 0.86;       // limb darkening exponent of the deck
		double HazeScaleHeight = 27000.0; // m
		double DeckRadius = 2414000.0;    // m, radius of the visible deck (datum + impostor shell)
	};

	struct Look
	{
		Params Atm;
		uint64_t Seed = 0;
		Rgb Zone[3];                   // brightest palette entries (zones), desaturated, albedo-scaled
		Rgb Belt[3];                   // darkest entries (belts)
		Rgb Polar;                     // polar cap tone
		Rgb GreatOval;                 // the big storm's red-orange
		Rgb HotSpot;                   // cloud-free hole colour (deep blue-grey)
		double BandWarp[3] = {0.0, 0.0, 0.0};  // slow latitude warp: band widths vary per band
		double BandPhase[3] = {0.0, 0.0, 0.0};
		double HotSpotLat = 0.12;      // radians (sign = hemisphere)
		int HotSpotCount = 11;
		std::vector<Vortex> Vortices;
		Optics Haze;
	};

	// --- Noise ----------------------------------------------------------------------------------

	/** Fractal sum of value noise in [-1, 1] (roughly), Octaves >= 1. */
	inline double Fbm(uint64_t Seed, DVec3 P, int Octaves, double Gain = 0.5, double Lacunarity = 2.03)
	{
		double Sum = 0.0, Amp = 1.0, Norm = 0.0;
		for (int I = 0; I < Octaves; ++I)
		{
			Sum += Amp * (ValueNoise(Seed + static_cast<uint64_t>(I) * 0x9E37ull, P) * 2.0 - 1.0);
			Norm += Amp;
			Amp *= Gain;
			P = P * Lacunarity + DVec3{17.13, -9.71, 5.37};
		}
		return Sum / Norm;
	}

	/**
	 * Noise point for flow-aligned streaks: a cylinder around the spin axis, so it wraps in longitude
	 * with no seam. Arc length along the flow is scaled by 1/Stretch relative to across it.
	 */
	inline DVec3 StreakPoint(double Lat, double Lon, double CellsPerRadian, double Stretch)
	{
		const double Kx = CellsPerRadian / Stretch;
		const double C = std::cos(Lat);
		return {std::cos(Lon) * C * Kx, std::sin(Lon) * C * Kx, Lat * CellsPerRadian};
	}

	inline double WrapPi(double A)
	{
		const double W = Wrap(A + Pi, TwoPi);
		return W - Pi;
	}

	// --- Construction ---------------------------------------------------------------------------

	/** Default palette (the CloudGiant archetype's Gas.BandColors), sRGB 8-bit. */
	inline std::vector<Rgb> DefaultPalette()
	{
		return {FromSrgb8(236, 226, 200), FromSrgb8(200, 160, 110), FromSrgb8(176, 96, 60),
			FromSrgb8(240, 236, 226), FromSrgb8(150, 110, 80), FromSrgb8(214, 196, 160)};
	}

	/** Pull a colour toward its own luminance (S = 1 keeps it, 0 = grey). */
	inline Rgb Saturate(const Rgb& C, double S)
	{
		const double L = C.Luminance();
		return Lerp(Rgb{L, L, L}, C, S);
	}

	/** Rescale so the luminance is Target (keeps chroma ratios). */
	inline Rgb WithLuminance(const Rgb& C, double Target)
	{
		const double L = C.Luminance();
		return L > 1e-6 ? C * (Target / L) : Rgb{Target, Target, Target};
	}

	/**
	 * The look of a body from its atmosphere parameters, its band palette (linear RGB, any count;
	 * empty = DefaultPalette) and its haze scale height and deck radius (m).
	 */
	inline Look MakeLook(const Params& Atm, std::vector<Rgb> Palette, double ScaleHeight, double DeckRadius)
	{
		Look L;
		L.Atm = Atm;
		L.Seed = Mix64(Atm.Seed ^ 0x6A5C0105ull);
		uint64_t H = L.Seed;
		auto Next = [&H]() { H = Mix64(H + 0x9E3779B97F4A7C15ull); return HashToUnit(H); };
		auto Range = [&Next](double A, double B) { return A + (B - A) * Next(); };

		if (Palette.size() < 2)
		{
			Palette = DefaultPalette();
		}
		std::sort(Palette.begin(), Palette.end(), [](const Rgb& A, const Rgb& B) { return A.Luminance() > B.Luminance(); });
		const size_t N = Palette.size();
		// Zones from the bright half, belts from the dark half; muted (true-colour giants are far
		// less saturated than their enhanced press images) and scaled to physical albedos.
		for (int I = 0; I < 3; ++I)
		{
			const size_t Zi = std::min(static_cast<size_t>(I) % ((N + 1) / 2), N - 1);
			const size_t Bi = N - 1 - std::min(static_cast<size_t>(I) % (N / 2), N - 1);
			L.Zone[I] = WithLuminance(Saturate(Palette[Zi], 0.4), 0.66 + 0.05 * (I == 0 ? 1.0 : Next()));
			// Real belts are brown-ochre, never pink: pull the hue toward a chromophore brown.
			const Rgb Brown = Lerp(Saturate(Palette[Bi], 0.8), Rgb{1.3, 0.92, 0.6} * Palette[Bi].Luminance(), 0.45);
			L.Belt[I] = WithLuminance(Brown, 0.17 + 0.08 * Next());
		}
		const Rgb Mean = Lerp(L.Zone[0], L.Belt[0], 0.5);
		L.Polar = WithLuminance(Saturate(Mean, 0.35) * Rgb{0.92, 0.97, 1.08}, 0.34);
		// The great oval: the reddest palette entry pushed toward chromophore orange-red.
		Rgb Reddest = Palette[0];
		for (const Rgb& C : Palette)
		{
			if (C.R / (C.B + 1e-3) > Reddest.R / (Reddest.B + 1e-3))
			{
				Reddest = C;
			}
		}
		L.GreatOval = WithLuminance(Saturate(Reddest * Rgb{1.0, 0.82, 0.70}, 0.85), 0.28);
		L.HotSpot = WithLuminance(Saturate(Mean, 0.2) * Rgb{0.85, 0.93, 1.1}, 0.16);

		for (int I = 0; I < 3; ++I)
		{
			L.BandWarp[I] = Range(0.008, 0.025) / (1.0 + I);
			L.BandPhase[I] = Range(0.0, TwoPi);
		}
		L.HotSpotLat = (Next() < 0.5 ? 1.0 : -1.0) * Range(0.10, 0.14);
		L.HotSpotCount = 9 + static_cast<int>(Next() * 5.0);

		// Storm activity scales with convection; band count sets where they live.
		const double Activity = 0.4 + 0.6 * Clamp01(Atm.Convection);
		const double BandStep = Pi / std::max(2, Atm.JetBands); // latitude between jets of the same sense
		auto Add = [&L](VortexKind K, double Lat, double Lon, double HL, double HB, double Sw)
		{
			Vortex V;
			V.Kind = K;
			V.Lat = Lat;
			V.Lon = Lon;
			V.HalfLon = HL;
			V.HalfLat = HB;
			V.Swirl = Sw;
			V.Centre = {std::cos(Lat) * std::cos(Lon), std::cos(Lat) * std::sin(Lon), std::sin(Lat)};
			V.East = {-std::sin(Lon), std::cos(Lon), 0.0};
			V.North = Cross(V.Centre, V.East);
			L.Vortices.push_back(V);
		};
		// Anticyclones turn clockwise in the north (negative), counter-clockwise in the south.
		auto Anti = [](double Lat) { return Lat >= 0.0 ? -1.0 : 1.0; };

		// The great oval sits on the equatorward edge of a southern zone (like Jupiter's at 22 S).
		{
			const double Lat = -(BandStep * Range(0.62, 0.78));
			Add(VortexKind::GreatOval, Lat, Range(-Pi, Pi), Range(0.10, 0.13), Range(0.055, 0.07), Anti(Lat) * Range(2.2, 2.8));
		}
		// White ovals at mid latitudes.
		const int Ovals = 3 + static_cast<int>(Activity * 5.0);
		for (int I = 0; I < Ovals; ++I)
		{
			const double Lat = (Next() < 0.6 ? -1.0 : 1.0) * Range(0.48, 0.78);
			const double S = Range(0.018, 0.045);
			Add(VortexKind::WhiteOval, Lat, Range(-Pi, Pi), S * Range(1.2, 1.6), S, Anti(Lat) * Range(1.8, 2.6));
		}
		// Dark barges (cyclones) in the belts.
		const int Barges = 2 + static_cast<int>(Activity * 3.0);
		for (int I = 0; I < Barges; ++I)
		{
			const double Lat = (Next() < 0.5 ? -1.0 : 1.0) * Range(0.24, 0.32);
			const double S = Range(0.012, 0.022);
			Add(VortexKind::Barge, Lat, Range(-Pi, Pi), S * Range(1.8, 2.4), S, -Anti(Lat) * Range(1.5, 2.2));
		}
		// Polar cyclones: one at each pole and a ring around it.
		for (int Pole = 0; Pole < 2; ++Pole)
		{
			const double Sign = Pole == 0 ? 1.0 : -1.0;
			const int Ring = 5 + static_cast<int>(Next() * 4.0);
			const double RingLat = Range(1.36, 1.42);
			const double Phase = Range(0.0, TwoPi);
			Add(VortexKind::PolarCyclone, Sign * 1.5707, 0.0, 0.045, 0.045, -Anti(Sign) * 3.0);
			for (int I = 0; I < Ring; ++I)
			{
				const double S = Range(0.03, 0.042);
				Add(VortexKind::PolarCyclone, Sign * (RingLat + Range(-0.015, 0.015)), Phase + TwoPi * I / Ring + Range(-0.1, 0.1),
					S, S, -Anti(Sign) * Range(2.5, 3.5));
			}
		}
		// Small eddies everywhere (more where the shear is strong; placement is uniform in area).
		const int Eddies = 40 + static_cast<int>(Activity * 80.0);
		for (int I = 0; I < Eddies; ++I)
		{
			const double Lat = std::asin(Range(-0.93, 0.93));
			const double S = Range(0.006, 0.016);
			Add(VortexKind::Eddy, Lat, Range(-Pi, Pi), S * Range(1.0, 1.8), S, (Next() < 0.5 ? -1.0 : 1.0) * Range(1.5, 3.5));
		}

		L.Haze.HazeScaleHeight = ScaleHeight > 1.0 ? ScaleHeight : 1.0;
		L.Haze.DeckRadius = DeckRadius;
		return L;
	}

	// --- The albedo map -------------------------------------------------------------------------

	/** Zone-ness in [-1, 1] at latitude Lat: +1 zone (anticyclonic shear), -1 belt. */
	inline double ZoneIndex(const Params& Atm, double Lat)
	{
		double DU = 0.0;
		ZonalShape(Atm, Lat, &DU);
		const double N = static_cast<double>(std::max(1, Atm.JetBands));
		const double S = Lat >= 0.0 ? 1.0 : -1.0;
		// Normalised by the strongest band-edge shear (~0.6 N); a soft clip keeps band edges crisp but
		// not stepped. The equator itself (no shear) reads as a pale zone, as on real giants.
		const double Z = std::tanh(3.0 * S * DU / (0.6 * N)) + 0.55 * std::exp(-Lat * Lat * N * N * 0.6);
		return std::max(-1.0, std::min(1.0, Z));
	}

	struct AlbedoSample
	{
		Rgb Albedo;
		double Height = 0.5;           // relative cloud-top height 0..1 (zones and storms high)
	};

	/** Cloud-top albedo in direction Dir (unit, planet-fixed, spin axis +Z). */
	inline AlbedoSample AlbedoAt(const Look& L, const DVec3& Dir)
	{
		const double Lat0 = std::asin(std::max(-1.0, std::min(1.0, Dir.Z)));

		// 1. Vortices swirl the flow around them; remember what we are inside of. Worked in each
		// vortex's tangent plane (3D), so there is no seam at the date line and the poles are regular.
		DVec3 P = Dir;
		double StormMask = 0.0, StormR = 9.0;
		const Vortex* Storm = nullptr;
		double Hollow = 0.0;
		for (const Vortex& V : L.Vortices)
		{
			const double D = Dot(P, V.Centre);
			if (D <= 0.5)
			{
				continue; // more than 60 deg away: far outside every vortex
			}
			const double Dx = Dot(P, V.East) / V.HalfLon;
			const double Dy = Dot(P, V.North) / V.HalfLat;
			const double R2 = Dx * Dx + Dy * Dy;
			if (R2 > 16.0)
			{
				continue;
			}
			// Angular displacement peaks in the collar (r ~ 0.9) and fades outside; the core turns
			// as a near-solid body, so its inner structure stays legible.
			const double R = std::sqrt(R2);
			const double Theta = V.Swirl * (0.45 * std::exp(-R2) + 0.85 * std::exp(-(R - 0.9) * (R - 0.9) * 3.5));
			const double C = std::cos(Theta), S = std::sin(Theta);
			const double NDx = C * Dx - S * Dy, NDy = S * Dx + C * Dy;
			P = (V.Centre * D + V.East * (NDx * V.HalfLon) + V.North * (NDy * V.HalfLat)).Normalized();
			if (V.Kind != VortexKind::Eddy && R < StormR)
			{
				StormR = R;
				Storm = &V;
				StormMask = 1.0 - SmoothStep(0.7, 1.1, R);
			}
			if (V.Kind == VortexKind::GreatOval)
			{
				Hollow = std::max(Hollow, std::exp(-(R - 1.3) * (R - 1.3) * 9.0));
			}
		}
		const double Lat = std::asin(std::max(-1.0, std::min(1.0, P.Z)));
		const double Lon = std::atan2(P.Y, P.X);

		// 2. Turbulent band field: two levels of domain warping, strongest where the shear is.
		double DU = 0.0;
		ZonalShape(L.Atm, Lat, &DU);
		const double N = static_cast<double>(std::max(1, L.Atm.JetBands));
		const double Shear = Clamp01(std::fabs(DU) / (0.6 * N));
		const uint64_t S0 = L.Seed;
		const DVec3 Q1 = StreakPoint(Lat, Lon, 16.0, 3.0);
		const double W1 = Fbm(S0 + 1, Q1, 5, 0.55);
		const double W2 = Fbm(S0 + 2, Q1 * 1.7 + DVec3{3.1, 1.7, 0.0}, 5, 0.55);
		const DVec3 Q2 = StreakPoint(Lat + 0.03 * W1, Lon + 0.12 * W2, 48.0, 4.0);
		const double T1 = Fbm(S0 + 3, Q2, 6, 0.6);
		// Folded, rolled band edges where the shear is strong; smooth, gently waving interiors.
		const double Edge = 0.008 + 0.04 * Shear;
		double LatB = Lat + Edge * (W1 * 0.8 + T1 * 1.1);
		for (int I = 0; I < 3; ++I)
		{
			LatB += L.BandWarp[I] * std::sin((3.0 + 2.0 * I) * LatB + L.BandPhase[I] + 0.35 * std::sin(Lon + L.BandPhase[I]));
		}
		const double Z = ZoneIndex(L.Atm, LatB);
		// Per-band character: which palette entry and how much contrast.
		const double BandCoord = LatB * N / Pi;
		const int64_t Band = static_cast<int64_t>(std::floor(BandCoord + 0.5));
		const double Hb = HashToUnit(HashLattice(S0, Band, 7, 3));
		const double Hc = HashToUnit(HashLattice(S0, Band, 11, 5));
		const int Pick = static_cast<int>(Hb * 2.999);
		const double Contrast = 0.95 + 0.4 * Hc;
		// Sub-belts: real giants show thinner bands inside each belt and zone (filamentary belts,
		// zone sub-zones), which is what reads as banding from a few planet radii away where a
		// whole jet band is wider than the view.
		const double Hs = HashToUnit(HashLattice(S0, Band, 13, 9));
		const double Sub = std::tanh(2.5 * std::sin(2.6 * N * LatB + TwoPi * Hs + 0.6 * W1));
		const double ZoneT = Clamp01(0.5 + 0.5 * Z * Contrast + (0.12 + 0.12 * Hs) * Sub);
		Rgb C = Lerp(L.Belt[Pick], L.Zone[(Pick + 1) % 3], ZoneT);
		// Belts are convectively chaotic: darker and lighter cells, rifts; zones are smoother.
		const double Mottle = Fbm(S0 + 8, StreakPoint(LatB, Lon + 0.04 * W1, 90.0, 2.2), 5, 0.6);
		C = C * (1.0 + (0.16 * (1.0 - ZoneT) + 0.04) * Mottle);

		// 3. Fine streaks and filaments along the flow; the brightest wisps at turbulent edges.
		const DVec3 Q3 = StreakPoint(LatB, Lon + 0.02 * T1, 180.0, 12.0);
		const double Fine = Fbm(S0 + 4, Q3, 4, 0.6);
		const double Wisp = SmoothStep(0.25, 0.7, Fbm(S0 + 5, Q3 * 0.5 + DVec3{0.0, 0.0, 4.0 * T1}, 3)) * (0.3 + 0.7 * Shear);
		C = C * (1.0 + 0.06 * Fine + 0.06 * T1);
		C = Lerp(C, L.Zone[0] * 1.04, 0.3 * Wisp * (1.0 - 0.5 * ZoneT));
		double Height = 0.5 + 0.4 * Z + 0.1 * Fine;

		// 4. Hot spots: cloud holes on the equatorward edge of a belt, bright plumes trailing west.
		{
			const double Dl = (Lat0 - L.HotSpotLat) / 0.018;
			const double Band2 = std::exp(-Dl * Dl);
			if (Band2 > 1e-3)
			{
				const double Cells = static_cast<double>(L.HotSpotCount);
				const double Ph = Lon * Cells + 0.6 * W2;
				const double Hole = std::pow(Clamp01(0.5 + 0.5 * std::cos(Ph)), 8.0) * Band2;
				const double Plume = std::pow(Clamp01(0.5 + 0.5 * std::cos(Ph - 1.2)), 6.0)
					* std::exp(-((Lat0 - L.HotSpotLat * 0.6) / 0.03) * ((Lat0 - L.HotSpotLat * 0.6) / 0.03));
				C = Lerp(C, L.Zone[0] * 1.08, 0.5 * Plume * SmoothStep(-0.2, 0.6, T1));
				C = Lerp(C, L.HotSpot, 0.8 * Hole * SmoothStep(-0.4, 0.4, W1 + 0.3));
				Height -= 0.4 * Hole;
			}
		}

		// 5. Polar caps: the bands break up into mottled, bluish-grey turbulence.
		const double Polar = SmoothStep(0.95, 1.25, std::fabs(Lat0) + 0.05 * W1);
		if (Polar > 0.0)
		{
			const double M = Fbm(S0 + 6, Dir * 30.0 + DVec3{W1, W2, 0.0} * 0.6, 5, 0.55);
			const Rgb Cap = L.Polar * (1.0 + 0.22 * M);
			C = Lerp(C, Cap, Polar);
			Height += (0.45 + 0.2 * M - Height) * Polar;
		}

		// 6. Storm colours. Inside the swirled frame the noise carries the spiral structure.
		if (Storm && StormMask > 0.0)
		{
			const double Inner = Fbm(S0 + 7, StreakPoint(Lat, Lon, 140.0, 1.5), 4);
			// Spiral lanes: concentric rings in the swirled frame, broken up by the noise.
			const double Lanes = std::sin(StormR * 13.0 + 4.0 * Inner + 2.0 * T1);
			Rgb Sc;
			double Amount = StormMask * Clamp01(1.0 + 0.6 * Inner - 0.3 * StormR);
			switch (Storm->Kind)
			{
			case VortexKind::GreatOval:
				// Paler, quiet centre; deeper red toward the collar; filaments of the collar.
				Sc = Lerp(L.GreatOval, L.GreatOval * Rgb{1.15, 1.2, 1.28}, std::exp(-StormR * StormR * 3.0))
					* (1.0 + 0.22 * Inner + 0.16 * Lanes * SmoothStep(0.25, 0.8, StormR)) * (1.0 - 0.18 * SmoothStep(0.6, 0.95, StormR));
				Amount *= 0.9;
				Height += 0.4 * StormMask;
				break;
			case VortexKind::WhiteOval:
				Sc = L.Zone[0] * (1.06 + 0.06 * Inner + 0.05 * Lanes) * (1.0 - 0.25 * std::exp(-(StormR - 0.95) * (StormR - 0.95) * 40.0));
				Height += 0.3 * StormMask;
				break;
			case VortexKind::Barge:
				Sc = Lerp(L.Belt[0], L.GreatOval, 0.4) * (0.72 + 0.12 * Inner + 0.06 * Lanes);
				Height -= 0.2 * StormMask;
				break;
			case VortexKind::PolarCyclone:
			default:
				Sc = Lerp(L.Polar * 0.9, L.Zone[0] * 0.85, Clamp01(0.3 + 0.35 * Lanes + 0.3 * Inner));
				Amount *= 0.7;
				break;
			}
			C = Lerp(C, Sc, Amount);
		}
		// The pale hollow around the great oval: the bands are pushed aside into a bright ring.
		// Broken up by the same turbulence, so it reads as cloud pushed aside rather than a drawn ring.
		C = Lerp(C, L.Zone[0], 0.5 * Hollow * (1.0 - StormMask) * SmoothStep(-0.5, 0.4, W1 + 0.6 * T1));

		AlbedoSample Out;
		Out.Albedo = {Clamp01(C.R), Clamp01(C.G), Clamp01(C.B)};
		Out.Height = Clamp01(Height);
		return Out;
	}

	/**
	 * Equirectangular map texel (X, Y) of a Width x Height map: X = longitude from -pi at the left
	 * edge, Y = latitude from +90 deg at the top. Texel centres, so the map wraps and never samples a
	 * pole exactly.
	 */
	inline DVec3 MapTexelDirection(int X, int Y, int Width, int Height)
	{
		const double Lon = -Pi + TwoPi * (X + 0.5) / Width;
		const double Lat = Pi * 0.5 - Pi * (Y + 0.5) / Height;
		const double C = std::cos(Lat);
		return {C * std::cos(Lon), C * std::sin(Lon), std::sin(Lat)};
	}

	/** Bake rows [Y0, Y1) of the map as RGBA8 (sRGB colour, linear height in A). Thread-safe. */
	inline void BakeRows(const Look& L, int Width, int Height, int Y0, int Y1, uint8_t* Rgba)
	{
		for (int Y = Y0; Y < Y1; ++Y)
		{
			uint8_t* Row = Rgba + static_cast<size_t>(Y) * static_cast<size_t>(Width) * 4u;
			for (int X = 0; X < Width; ++X)
			{
				const AlbedoSample S = AlbedoAt(L, MapTexelDirection(X, Y, Width, Height));
				uint8_t* Px = Row + static_cast<size_t>(X) * 4u;
				Px[0] = LinearToSrgb8(S.Albedo.R);
				Px[1] = LinearToSrgb8(S.Albedo.G);
				Px[2] = LinearToSrgb8(S.Albedo.B);
				Px[3] = static_cast<uint8_t>(std::lround(S.Height * 255.0));
			}
		}
	}

	/**
	 * Next mip level of an RGBA8 map (sRGB colour averaged in linear light, height in A averaged as
	 * is). Dst is max(1, W/2) x max(1, H/2). Columns wrap (longitude), rows clamp (poles).
	 */
	inline void DownsampleRgba8(const uint8_t* Src, int W, int H, uint8_t* Dst)
	{
		static const std::vector<double> ToLinear = []()
		{
			std::vector<double> T(256);
			for (int I = 0; I < 256; ++I)
			{
				T[static_cast<size_t>(I)] = SrgbToLinear(I / 255.0);
			}
			return T;
		}();
		const int DW = std::max(1, W / 2), DH = std::max(1, H / 2);
		for (int Y = 0; Y < DH; ++Y)
		{
			const int Y0 = std::min(2 * Y, H - 1), Y1 = std::min(2 * Y + 1, H - 1);
			for (int X = 0; X < DW; ++X)
			{
				const int X0 = (2 * X) % W, X1 = (2 * X + 1) % W;
				const uint8_t* P[4] = {Src + (static_cast<size_t>(Y0) * static_cast<size_t>(W) + static_cast<size_t>(X0)) * 4u,
					Src + (static_cast<size_t>(Y0) * static_cast<size_t>(W) + static_cast<size_t>(X1)) * 4u,
					Src + (static_cast<size_t>(Y1) * static_cast<size_t>(W) + static_cast<size_t>(X0)) * 4u,
					Src + (static_cast<size_t>(Y1) * static_cast<size_t>(W) + static_cast<size_t>(X1)) * 4u};
				uint8_t* D = Dst + (static_cast<size_t>(Y) * static_cast<size_t>(DW) + static_cast<size_t>(X)) * 4u;
				for (int C = 0; C < 3; ++C)
				{
					double Sum = 0.0;
					for (const uint8_t* Q : P)
					{
						Sum += ToLinear[Q[C]];
					}
					D[C] = LinearToSrgb8(Sum * 0.25);
				}
				D[3] = static_cast<uint8_t>((P[0][3] + P[1][3] + P[2][3] + P[3][3] + 2) / 4);
			}
		}
	}

	// --- Optics ---------------------------------------------------------------------------------

	/** Henyey-Greenstein phase function (normalised over the sphere: integral = 1). */
	inline double PhaseHG(double CosTheta, double G)
	{
		const double D = 1.0 + G * G - 2.0 * G * CosTheta;
		return (1.0 - G * G) / (4.0 * Pi * D * std::sqrt(D));
	}

	/**
	 * Radiance of the disc per unit sun irradiance (1/sr). Mu0 = cos(sun zenith), Mu = cos(view
	 * zenith) at the deck, CosScatter = cos(scattering angle) = -dot(toSun, toViewer).
	 */
	inline Rgb DiscRadiance(const Optics& O, const Rgb& Albedo, double Mu0, double Mu, double CosScatter)
	{
		if (Mu0 <= 0.0 || Mu <= 0.0)
		{
			return {};
		}
		const double M0 = std::max(Mu0, 1e-3), M = std::max(Mu, 1e-3);
		const double K = O.MinnaertK;
		const double Deck = std::pow(M0, K) * std::pow(M, K - 1.0) / Pi;
		const double Geo = M0 / (M0 + M) * PhaseHG(CosScatter, O.G);
		const double Air = 1.0 / M + 1.0 / M0;
		auto Channel = [&](double A, double Tau, double W)
		{
			const double T = std::exp(-Tau * Air);
			return A * Deck * T + W * Geo * (1.0 - T);
		};
		return {Channel(Albedo.R, O.Tau.R, O.Omega.R), Channel(Albedo.G, O.Tau.G, O.Omega.G), Channel(Albedo.B, O.Tau.B, O.Omega.B)};
	}

	/** Grazing optical depth of the haze along a ray with impact parameter B (m) from the centre. */
	inline double RimOpticalDepth(const Optics& O, double TauVertical, double B)
	{
		const double H = O.HazeScaleHeight;
		const double Rd = O.DeckRadius;
		return TauVertical * std::exp(-(B - Rd) / H) * std::sqrt(TwoPi * Rd / H);
	}

	/**
	 * Radiance of the rim against space per unit sun irradiance. B = impact parameter (m, >= deck
	 * radius), SunAtTangent = dot(tangent-point normal, toSun).
	 */
	inline Rgb RimRadiance(const Optics& O, double B, double SunAtTangent, double CosScatter)
	{
		if (B < O.DeckRadius)
		{
			return {};
		}
		// Twilight: the tangent point still sees the sun until it is depressed by the grazing angle.
		const double Dip = std::sqrt(2.0 * O.HazeScaleHeight * 4.0 / O.DeckRadius);
		const double Lit = SmoothStep(-Dip, Dip, SunAtTangent);
		const double P = PhaseHG(CosScatter, O.G);
		auto Channel = [&](double Tau, double W) { return W * P * (1.0 - std::exp(-RimOpticalDepth(O, Tau, B))) * Lit; };
		return {Channel(O.Tau.R, O.Omega.R), Channel(O.Tau.G, O.Omega.G), Channel(O.Tau.B, O.Omega.B)};
	}

	/** Height above the deck where the rim fades out (tau_t < 1e-3 in blue), m. */
	inline double RimTopHeight(const Optics& O)
	{
		const double T0 = RimOpticalDepth(O, std::max(O.Tau.R, std::max(O.Tau.G, O.Tau.B)), O.DeckRadius);
		return T0 > 1e-3 ? O.HazeScaleHeight * std::log(T0 / 1e-3) : 0.0;
	}

	/**
	 * Opacity of the orbital impostor at an altitude above the datum: 0 below HideBelow, 1 above
	 * HideBelow + FadeBand, smooth in between (the volumetric deck shows through as it fades).
	 */
	inline double HandoffOpacity(double Altitude, double HideBelow, double FadeBand)
	{
		if (FadeBand <= 0.0)
		{
			return Altitude > HideBelow ? 1.0 : 0.0;
		}
		return Smooth01((Altitude - HideBelow) / FadeBand);
	}
} // namespace AV::GasGiant
