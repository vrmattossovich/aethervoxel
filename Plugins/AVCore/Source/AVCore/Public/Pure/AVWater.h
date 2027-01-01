// Copyright AetherVoxel. All rights reserved.
//
// AVWater.h — the physics of water, in pure double math (no Unreal), tested in CI.
//
// One model shared by every module that touches water, so what you see, feel and hear agree:
//
//   Waves       Six periodic sine waves on the planet's 1024 m texture space with deep-water
//               dispersion w = sqrt(g k). AVRender's water material displaces and shades with the
//               SAME constants (Tools/Editor/av_setup_environment.py reads them from this file),
//               so a swimmer bobs on exactly the crest that is drawn. Sea state ("chop") scales
//               the amplitudes with the local wind; lakes are fetch-limited.
//   Optics      Beer-Lambert absorption and scattering per colour channel (the Single Layer Water
//               coefficients), daylight falling off with depth, Snell's window, Fresnel.
//   Pressure    p = p_surface + rho g d.
//   Diver       A body of incompressible tissue plus compressible gas (lungs and suit) that
//               follows Boyle's law: positively buoyant at the surface (the head floats just
//               clear), neutral around 12 m, negative deeper (the "free fall" of a deep dive).
//               Quadratic drag, added mass, thrust that reaches a set cruise speed.
//   Swim mode   When a character starts and stops swimming (hysteresis on wading depth).
//   Ripples     Damped, dispersive gravity ripples (w^2 = g k, each wavelength at its own speed)
//               on a camera-centred grid that scrolls in whole cells: every splash, stroke and
//               hull disturbs it, a splash spreads a train of rings, wakes trail anything moving,
//               foam follows energy and steepness.
//   Spray       Ballistic droplets with drag from splashes; droplets that fall back re-disturb
//               the ripple field.
//
// Conventions: SI units (metres, seconds, kg, Pa). Positions are frame-local metres of the active
// body (double). "Up" is the outward normal of the water sphere.

#pragma once

#include "Pure/AVMath.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <utility>
#include <vector>

namespace AV::Water
{
	// --- Constants ----------------------------------------------------------------------------

	/** Gravity used by the wave dispersion. Fixed (not per planet) so the shader can match it. */
	constexpr double WaveGravity = 9.81;
	/** Texture-space period (metres) shared with the terrain and water materials. */
	constexpr double TexturePeriod = 1024.0;
	constexpr double TwoPi = 6.283185307179586;

	constexpr double OceanDensity = 1025.0;   // kg/m^3, sea water
	constexpr double FreshDensity = 1000.0;   // kg/m^3, lakes
	constexpr double RefractiveIndex = 1.333; // water / air

	// --- Waves --------------------------------------------------------------------------------

	constexpr int NumWaves = 6;

	// AV_WAVES_BEGIN (parsed by Tools/Editor/av_setup_environment.py: keep the layout)
	/** Wave vectors in whole cycles per 1024 m along X, Y, Z: periodic in texture space. */
	constexpr int WaveCycles[NumWaves][3] = {
		{37, 11, 5}, {-23, 41, 9}, {61, -17, 29}, {5, 97, -44}, {-130, 31, 72}, {157, -201, 88}};
	/** Amplitudes at chop 1 (metres). Sum 0.795 m: a moderate sea at ~10 m/s wind. */
	constexpr double WaveAmplitude[NumWaves] = {0.30, 0.22, 0.14, 0.07, 0.045, 0.02};
	// AV_WAVES_END

	/** Lakes have little fetch: waves are this fraction of the open ocean's at the same wind. */
	constexpr double LakeChopScale = 0.25;

	inline DVec3 WaveVector(int I)
	{
		const double S = TwoPi / TexturePeriod;
		return DVec3{WaveCycles[I][0] * S, WaveCycles[I][1] * S, WaveCycles[I][2] * S};
	}

	inline double WaveNumber(int I) { return WaveVector(I).Length(); }

	inline double WaveAngularFrequency(int I) { return std::sqrt(WaveGravity * WaveNumber(I)); }

	/** Frame-local metres wrapped into [0, 1024) per axis (the phase is unchanged by the wrap). */
	inline DVec3 WrapTextureSpace(const DVec3& P)
	{
		auto W = [](double V)
		{
			const double M = std::fmod(V, TexturePeriod);
			return M < 0.0 ? M + TexturePeriod : M;
		};
		return DVec3{W(P.X), W(P.Y), W(P.Z)};
	}

	/**
	 * Sea state ("chop", the amplitude scale) from the wind speed at the surface (m/s).
	 * Calm water keeps a low swell (0.25); ~10 m/s gives the reference sea (1); it builds with
	 * the square of the wind (wave energy ~ U^4, height ~ U^2) and saturates at 2.2 for gales.
	 * Lakes scale by LakeChopScale; frozen water has none.
	 */
	inline double ChopFromWind(double WindMs, bool bLake = false, bool bFrozen = false)
	{
		if (bFrozen)
		{
			return 0.0;
		}
		const double U = std::max(WindMs, 0.0) / 10.0;
		const double C = std::clamp(0.25 + 0.75 * U * U, 0.25, 2.2);
		return bLake ? C * LakeChopScale : C;
	}

	/** The wind (m/s) that raises this open sea: ChopFromWind the other way round. */
	inline double WindFromChop(double Chop) { return 10.0 * std::sqrt(std::max(Chop - 0.25, 0.0) / 0.75); }

	/**
	 * Distance fade of each wave (as in the material: waves smaller than a few pixels fade).
	 * Physics near the player passes DistanceM = 0 (no fade).
	 */
	inline double WaveFade(int I, double DistanceM)
	{
		return std::exp(-std::max(DistanceM, 0.0) * WaveNumber(I) / 250.0);
	}

	struct WaveSample
	{
		/** Surface displacement along Up, metres (positive = crest). */
		double Height = 0.0;
		/** Gradient of the height field in 3D (project onto the tangent plane to tilt Up). */
		DVec3 Gradient;
		/** d(Height)/dt, m/s: how fast the surface rises here. */
		double VerticalSpeed = 0.0;
		/** d2(Height)/dt2, m/s^2: the water's vertical acceleration here (drives a floating body). */
		double VerticalAccel = 0.0;

		/** Surface normal for a mean-surface normal Up (unit). */
		DVec3 Normal(const DVec3& Up) const
		{
			const DVec3 G = Gradient - Up * Dot(Gradient, Up);
			return (Up - G).Normalized();
		}
	};

	/**
	 * Waves at a point on (or near) the mean surface. P is frame-local metres (wrapped inside),
	 * T seconds of world time (the material's Time), Chop the sea state.
	 *   h = sum a_i sin(K_i . P - w_i t),  grad h = sum a_i cos(...) K_i,  dh/dt = -sum a_i w_i cos(...)
	 */
	inline WaveSample SampleWaves(const DVec3& P, double T, double Chop, double DistanceM = 0.0)
	{
		WaveSample S;
		if (Chop <= 0.0)
		{
			return S;
		}
		const DVec3 Pm = WrapTextureSpace(P);
		for (int I = 0; I < NumWaves; ++I)
		{
			const DVec3 K = WaveVector(I);
			const double W = WaveAngularFrequency(I);
			const double A = WaveAmplitude[I] * Chop * WaveFade(I, DistanceM);
			const double Phase = Dot(K, Pm) - W * T;
			const double Sn = std::sin(Phase);
			const double Cs = std::cos(Phase);
			S.Height += A * Sn;
			S.Gradient += K * (A * Cs);
			S.VerticalSpeed -= A * W * Cs;
			S.VerticalAccel -= A * W * W * Sn;
		}
		return S;
	}

	/** Largest possible crest height at a chop (sum of amplitudes). */
	inline double MaxWaveHeight(double Chop)
	{
		double Sum = 0.0;
		for (int I = 0; I < NumWaves; ++I)
		{
			Sum += WaveAmplitude[I];
		}
		return Sum * std::max(Chop, 0.0);
	}

	// --- Pressure -----------------------------------------------------------------------------

	/** Absolute pressure (Pa) at DepthM below the surface (0 above it). */
	inline double PressureAtDepth(double SurfacePressurePa, double Density, double GravityMs2, double DepthM)
	{
		return SurfacePressurePa + Density * GravityMs2 * std::max(DepthM, 0.0);
	}

	// --- Optics -------------------------------------------------------------------------------

	/** Per-channel coefficients, 1/m (R, G, B). Defaults = M_AVWater's Single Layer Water. */
	struct Optics
	{
		DVec3 Absorption{0.35, 0.065, 0.035};
		DVec3 Scattering{0.004, 0.016, 0.022};

		DVec3 Extinction() const { return Absorption + Scattering; }

		/** Fraction of light surviving a path of DistanceM through the water, per channel. */
		DVec3 Transmittance(double DistanceM) const
		{
			const DVec3 E = Extinction();
			const double D = std::max(DistanceM, 0.0);
			return DVec3{std::exp(-E.X * D), std::exp(-E.Y * D), std::exp(-E.Z * D)};
		}

		/**
		 * Downwelling daylight left at DepthM, per channel. Diffuse light travels ~1.2x the
		 * vertical path on average (Kd ~ 1.2 a + 0.3 b for clear water).
		 */
		DVec3 DaylightAtDepth(double DepthM) const
		{
			const double D = std::max(DepthM, 0.0);
			const DVec3 Kd = Absorption * 1.2 + Scattering * 0.3;
			return DVec3{std::exp(-Kd.X * D), std::exp(-Kd.Y * D), std::exp(-Kd.Z * D)};
		}

		/** Single-scattering albedo per channel (how much of the extinction comes back as glow). */
		DVec3 Albedo() const
		{
			const DVec3 E = Extinction();
			return DVec3{Scattering.X / E.X, Scattering.Y / E.Y, Scattering.Z / E.Z};
		}
	};

	/**
	 * Lake water: what plants leave in it (humus) swallows blue most, green least, so a lake is a dark
	 * olive-brown where the clear sea is blue. With the sea's numbers, lakes in a forest were bright cyan
	 * from the air. Red goes as far as green: with a third less red than green, light that crossed 4 m down
	 * to a sandy bed and back turned lime green, and every bank had a green edge.
	 */
	inline Optics LakeOptics()
	{
		Optics O;
		O.Absorption = DVec3{0.185, 0.165, 0.38};
		O.Scattering = DVec3{0.0045, 0.005, 0.003};
		return O;
	}

	/**
	 * The same lake seen from above, for the surface material. The view under water has its own balance for LakeOptics; through
	 * the surface those numbers turned every shallow yellow-green and left the middle a black hole. Less blue is lost, and
	 * fine mud and algae send a little light back: shallows show their sand, the middle is a dark blue-green.
	 */
	inline Optics LakeSurfaceOptics()
	{
		Optics O;
		O.Absorption = DVec3{0.23, 0.145, 0.185};
		O.Scattering = DVec3{0.008, 0.013, 0.0135};
		return O;
	}

	/**
	 * A marsh's pools seen from above. Peat and rotting leaves stain them like strong tea: with a lake's water the mud under
	 * half a metre showed as if the pool were dry. Here its rim shows the bed, and from 0.3 m down the pool is dark and
	 * gives back the sky.
	 */
	inline Optics MarshSurfaceOptics()
	{
		Optics O;
		O.Absorption = DVec3{2.6, 3.0, 4.6};
		O.Scattering = DVec3{0.05, 0.05, 0.03};
		return O;
	}

	/**
	 * How much of the ripple caustics' bands (the thin-lens estimate on the bed) to draw at a bed depth: all of it in the
	 * shallows, none from 5 m down. Further down many waves' focus overlaps and evens out; drawn anyway, one wake ring
	 * over a 12 m bed was a white sheet two metres wide.
	 */
	inline double RippleCausticShare(double BedDepthM) { return std::clamp((5.0 - BedDepthM) / 2.5, 0.0, 1.0); }

	/** Half-angle of Snell's window (radians): the whole sky squeezed into a ~97 degree cone. */
	inline double SnellWindowHalfAngle(double N = RefractiveIndex) { return std::asin(1.0 / N); }

	/** Unpolarised Fresnel reflectance (Schlick) at the angle whose cosine is CosTheta. */
	inline double FresnelSchlick(double CosTheta, double N = RefractiveIndex)
	{
		const double R0 = ((N - 1.0) / (N + 1.0)) * ((N - 1.0) / (N + 1.0));
		const double C = std::clamp(1.0 - std::fabs(CosTheta), 0.0, 1.0);
		return R0 + (1.0 - R0) * C * C * C * C * C;
	}

	/**
	 * Refract unit direction I through a surface with unit normal N (pointing against I) from a
	 * medium of index N1 into N2. Returns false on total internal reflection.
	 */
	inline bool Refract(const DVec3& I, const DVec3& N, double N1, double N2, DVec3& Out)
	{
		const double Eta = N1 / N2;
		const double CosI = -Dot(N, I);
		const double K = 1.0 - Eta * Eta * (1.0 - CosI * CosI);
		if (K < 0.0)
		{
			return false;
		}
		Out = (I * Eta + N * (Eta * CosI - std::sqrt(K))).Normalized();
		return true;
	}

	// --- Immersion ----------------------------------------------------------------------------

	/**
	 * Volume (m^3) of an upright capsule (radius R, total height 2*HalfHeight including the caps)
	 * that lies below a plane SubmergedHeight metres above its bottom.
	 */
	inline double CapsuleVolumeBelow(double Radius, double HalfHeight, double SubmergedHeight)
	{
		const double R = std::max(Radius, 0.0);
		const double H = std::max(HalfHeight, R);
		const double L = 2.0 * (H - R); // cylinder length
		const double S = std::clamp(SubmergedHeight, 0.0, 2.0 * H);
		if (S <= R)
		{
			return Pi * S * S * (3.0 * R - S) / 3.0;
		}
		const double Hemi = 2.0 * Pi * R * R * R / 3.0;
		if (S <= R + L)
		{
			return Hemi + Pi * R * R * (S - R);
		}
		const double U = S - R - L;
		return Hemi + Pi * R * R * L + Pi * (R * R * U - U * U * U / 3.0);
	}

	inline double CapsuleVolume(double Radius, double HalfHeight)
	{
		return CapsuleVolumeBelow(Radius, HalfHeight, 2.0 * std::max(HalfHeight, Radius));
	}

	// --- Diver --------------------------------------------------------------------------------

	/**
	 * A suited diver. Buoyancy uses a horizontal body "slab" of BodyThickness centred
	 * BodyBelowEye under the eye: a swimmer floats face-forward, so the eye — not the capsule —
	 * decides how high you ride. Defaults: 95 kg, 10 L of gas at the surface, neutral at 12 m in
	 * sea water, eye ~9 cm above calm water when floating at rest.
	 */
	struct DiverParams
	{
		double Mass = 95.0;                 // kg, body + suit
		double GasVolumeSurface = 0.010;    // m^3 of compressible gas at 1 atm (lungs + suit)
		double TissueVolume = 0.08812;      // m^3, incompressible (body + suit hard parts)
		double BodyThickness = 0.30;        // m, the floating slab
		double BodyBelowEye = 0.36;         // m, slab centre below the eye (head and neck ride out: eye ~20 cm up)
		double DragArea = 0.25;             // Cd * A, m^2
		double LinearDamping = 0.6;         // 1/s, keeps slow drift from wandering
		double AddedMassCoefficient = 0.5;  // water carried along (x displaced mass)
		double CruiseSpeed = 1.6;           // m/s at full input
		double SprintSpeed = 3.2;           // m/s with the suit's hydro-jets
		double SurfaceAssistDepth = 4.0;    // m: idle within this depth, the swimmer kicks up (treading water)
		double SurfaceAssistSpeed = 0.8;    // m/s rise speed of that kick
		double ReferencePressure = 101325.0; // Pa at which GasVolumeSurface is measured
	};

	/**
	 * The same diver re-trimmed (tissue volume) to be neutral at NeutralDepthM in water of the
	 * given density: Vt = m / rho - Vg0 p0 / (p0 + rho g d). The designer's buoyancy knob.
	 */
	inline DiverParams WithNeutralDepth(DiverParams P, double NeutralDepthM, double Density = OceanDensity,
		double GravityMs2 = 9.81, double SurfacePressurePa = 101325.0)
	{
		const double Pn = SurfacePressurePa + Density * GravityMs2 * std::max(NeutralDepthM, 0.0);
		P.TissueVolume = std::max(P.Mass / Density - P.GasVolumeSurface * P.ReferencePressure / Pn, 0.0);
		return P;
	}

	/** Gas volume (m^3) at an absolute pressure (Boyle: p V = const). */
	inline double GasVolumeAt(const DiverParams& P, double AbsolutePressurePa)
	{
		return P.GasVolumeSurface * P.ReferencePressure / std::max(AbsolutePressurePa, 1.0);
	}

	/** Displaced volume of the fully submerged diver at an absolute pressure. */
	inline double DisplacedVolume(const DiverParams& P, double AbsolutePressurePa)
	{
		return P.TissueVolume + GasVolumeAt(P, AbsolutePressurePa);
	}

	/**
	 * Depth (m) at which the fully submerged diver is neutral, or a negative value if the diver
	 * sinks even at the surface / floats at any depth. Independent of gravity.
	 */
	inline double NeutralDepth(const DiverParams& P, double Density, double SurfacePressurePa, double GravityMs2)
	{
		// rho (Vt + Vg0 p0 / p) = m  =>  p = rho Vg0 p0 / (m - rho Vt)
		const double Den = P.Mass - Density * P.TissueVolume;
		if (Den <= 0.0)
		{
			return -1.0; // tissue alone floats: never neutral
		}
		const double Pn = Density * P.GasVolumeSurface * P.ReferencePressure / Den;
		if (Pn <= SurfacePressurePa)
		{
			return -1.0; // sinks from the surface down
		}
		return (Pn - SurfacePressurePa) / (Density * std::max(GravityMs2, 1e-6));
	}

	/** Fraction (0..1) of the body slab under water when the eye is EyeDepthM below the surface. */
	inline double BodySubmergedFraction(const DiverParams& P, double EyeDepthM)
	{
		// Slab spans [Eye - BodyBelowEye - T/2, Eye - BodyBelowEye + T/2]; surface is at Eye + EyeDepth.
		const double T = std::max(P.BodyThickness, 1e-3);
		const double SurfaceAboveSlabBottom = EyeDepthM + P.BodyBelowEye + 0.5 * T;
		return std::clamp(SurfaceAboveSlabBottom / T, 0.0, 1.0);
	}

	/** Eye height above the calm surface (m) at which a resting diver floats; NaN-free. */
	inline double FloatingEyeHeight(const DiverParams& P, double Density, double SurfacePressurePa)
	{
		const double Fraction = std::clamp(P.Mass / (Density * DisplacedVolume(P, SurfacePressurePa)), 0.0, 1.0);
		// Fraction = (EyeDepth + BelowEye + T/2) / T  =>  EyeDepth = Fraction T - BelowEye - T/2
		return -(Fraction * P.BodyThickness - P.BodyBelowEye - 0.5 * P.BodyThickness);
	}

	struct SwimEnvironment
	{
		DVec3 Gravity{0.0, 0.0, -9.81};   // m/s^2 (frame axes)
		DVec3 Up{0.0, 0.0, 1.0};          // unit, water surface normal (mean)
		double EyeDepth = 1.0;            // m below the (wavy) surface; negative = eye above water
		double SurfaceVerticalSpeed = 0.0; // m/s, waves lifting the water here
		double SurfaceVerticalAccel = 0.0; // m/s^2, the water's vertical acceleration (Froude-Krylov)
		/** When in the step the wave values (and EyeDepth) were sampled, s from its start. A game
		 *  samples after the world clock has advanced, i.e. at the END of the step (= Dt). */
		double SampleTime = 0.0;
		double Density = OceanDensity;
		double SurfacePressure = 101325.0; // Pa (the air above)
	};

	struct SwimInput
	{
		DVec3 Wish;           // desired direction scaled 0..1 (view forward/right + up/down)
		bool bSprint = false;
	};

	/** What the pure step reports besides the new velocity (for HUD, audio, tests). */
	struct SwimForces
	{
		double SubmergedFraction = 0.0;
		double BuoyancyAccel = 0.0; // m/s^2 along Up (net of nothing; gravity separate)
		double NetVerticalAccel = 0.0;
		double AbsolutePressure = 0.0;
		/** Where the sub-steps actually took the body over Dt (m): move by this, not by the final
		 *  velocity x Dt, which over a long frame is far off (the velocity swings with the swell). */
		DVec3 Displacement;
	};

	/**
	 * Advance the swimmer's velocity (m/s) by Dt under gravity, buoyancy, drag, added mass and
	 * thrust. Sub-steps at <= 1/120 s; the quadratic drag is applied implicitly so a 20 m/s
	 * entry stays stable at any frame rate. The eye depth is treated as constant over the call
	 * (the caller moves the body and re-samples next frame), except that it is advanced inside
	 * the sub-steps (body velocity and surface motion) so a fast entry sees its immersion change.
	 */
	inline DVec3 StepSwim(const DiverParams& P, const SwimEnvironment& Env, const SwimInput& In, DVec3 V, double Dt, SwimForces* OutForces = nullptr)
	{
		if (Dt <= 0.0)
		{
			return V;
		}
		const int Steps = std::max(1, static_cast<int>(std::ceil(Dt / (1.0 / 120.0))));
		const double H = Dt / Steps;
		const double G = Env.Gravity.Length();
		const DVec3 Up = Env.Up;
		// Eye depth at the step's start: the surface was SampleTime later (second order).
		const double Ts = std::clamp(Env.SampleTime, 0.0, Dt);
		double EyeDepth = Env.EyeDepth - Env.SurfaceVerticalSpeed * Ts + 0.5 * Env.SurfaceVerticalAccel * Ts * Ts;
		SwimForces F;
		DVec3 Moved;
		for (int S = 0; S < Steps; ++S)
		{
			// The water's vertical speed through the step, from its speed and acceleration at the
			// start (second-order). Held constant, a long frame (a 0.35 s hitch: a screenshot, a
			// load) integrated the body against a frozen swell and left it up to half a metre under
			// the waves (Kanpeki PR 44 round 3: under in 31 % of frames with a hitch every second).
			const double SurfV = Env.SurfaceVerticalSpeed + Env.SurfaceVerticalAccel * ((S + 0.5) * H - Ts);
			const double Fraction = BodySubmergedFraction(P, EyeDepth);
			const double BodyDepth = std::max(EyeDepth + P.BodyBelowEye, 0.0);
			const double Pabs = PressureAtDepth(Env.SurfacePressure, Env.Density, G, BodyDepth);
			const double Vdisp = Fraction * DisplacedVolume(P, Pabs);
			const double MassEff = P.Mass + P.AddedMassCoefficient * Env.Density * Vdisp;

			// Forces (N). Buoyancy opposes gravity.
			DVec3 Force = Env.Gravity * P.Mass;
			const DVec3 Buoy = Env.Gravity * (-Env.Density * Vdisp);
			Force += Buoy;
			// The water around a floating body accelerates with the waves: its pressure field
			// (Froude-Krylov) and the water carried along (added mass) push the body with it,
			// (1 + Ca) rho V a. Without this a floater lagged the swell, riding 0.4 m out on the
			// way down and 0.75 m under on the way up in a moderate sea (chop 1): Kanpeki PR 44,
			// a floating swimmer under water between crests.
			Force += Up * ((1.0 + P.AddedMassCoefficient) * Env.Density * Vdisp * Env.SurfaceVerticalAccel);

			// Thrust: reaches the cruise (sprint) speed against quadratic drag at full input,
			// scaled by how much of the body is in the water (no swimming through the air).
			// Upward thrust fades as the eye clears the surface, so you cannot climb out.
			const double Vmax = In.bSprint ? P.SprintSpeed : P.CruiseSpeed;
			const double WishLen = std::min(In.Wish.Length(), 1.0);
			if (WishLen > 1e-6 && Fraction > 0.0)
			{
				DVec3 Dir = In.Wish.Normalized();
				const double UpPart = Dot(Dir, Up);
				if (UpPart > 0.0)
				{
					const double Clear = std::clamp(-EyeDepth / 0.15, 0.0, 1.0);
					Dir = Dir - Up * (UpPart * Clear);
				}
				// Balances both drag terms at Vmax, so full input cruises at exactly Vmax.
				const double Thrust = (0.5 * Env.Density * P.DragArea * Vmax * Vmax + P.LinearDamping * MassEff * Vmax) * WishLen * Fraction;
				Force += Dir * Thrust;
			}

			// Idle near the surface a swimmer kicks up and treads water instead of hanging under:
			// an upward push toward SurfaceAssistSpeed, fading with depth and over the last 0.4 m,
			// where buoyancy settles the float line. Deeper, buoyancy alone decides (dive physics), and a
			// plunge is left to drag and buoyancy until it has slowed (the kick comes after).
			if (WishLen < 0.1 && EyeDepth > 0.0 && EyeDepth < P.SurfaceAssistDepth && Fraction > 0.0 && Dot(V, Up) > -0.5)
			{
				const double Fade = (1.0 - EyeDepth / P.SurfaceAssistDepth) * std::clamp(EyeDepth / 0.4, 0.0, 1.0);
				const double Lack = std::max(P.SurfaceAssistSpeed - Dot(V, Up), 0.0);
				Force += Up * (MassEff * Lack * 3.0 * Fade);
			}

			// Explicit part.
			V += Force * (H / MassEff);

			// Implicit drag relative to the moving water (waves carry you up and down).
			const DVec3 Water = Up * (SurfV * Fraction);
			DVec3 Rel = V - Water;
			const double Kq = 0.5 * Env.Density * P.DragArea * Fraction / MassEff; // 1/m
			const double Speed = Rel.Length();
			const double Kl = P.LinearDamping * Fraction;
			Rel = Rel / (1.0 + (Kq * Speed + Kl) * H);
			V = Rel + Water;

			EyeDepth += (SurfV - Dot(V, Up)) * H;
			Moved += V * H;

			F.SubmergedFraction = Fraction;
			F.BuoyancyAccel = Env.Density * Vdisp * G / P.Mass;
			F.NetVerticalAccel = Dot(Force, Up) / MassEff;
			F.AbsolutePressure = Pabs;
		}
		F.Displacement = Moved;
		if (OutForces)
		{
			*OutForces = F;
		}
		return V;
	}

	// --- Wading -------------------------------------------------------------------------------

	/**
	 * Top ground speed through water WadeDepth metres deep over the soles, as a fraction of the
	 * dry-land speed. Each stride shoves the submerged legs (and at depth the hips) through water:
	 * drag grows with speed squared times the submerged frontal area, so for the same effort the
	 * speed falls steeply with depth. 1 / (1 + 3.5 d^1.5): ankle-deep (0.2 m) 0.76, knee-deep
	 * (0.5 m) 0.41, thigh (0.7 m) 0.31, waist (1.0 m) 0.22 - a 4.2 m/s walk becomes ~1.7 m/s at
	 * the knee and ~0.9 m/s at the waist, a 7.2 m/s run ~2.9 and ~1.6 m/s, close to measured
	 * wading speeds. Kanpeki, PR 34: with no wading drag the player walked 4.2 m/s in 1.1 m of water.
	 */
	inline double WadeSpeedFactor(double WadeDepth)
	{
		if (!(WadeDepth > 0.0))
		{
			return 1.0;
		}
		const double D = WadeDepth < 1.5 ? WadeDepth : 1.5;
		return 1.0 / (1.0 + 3.5 * D * std::sqrt(D));
	}

	// --- Swim mode ----------------------------------------------------------------------------

	struct SwimModeParams
	{
		/** Start swimming when the surface is this far above the capsule bottom (m): chest deep. */
		double EnterWadeDepth = 1.25;
		/** Stop swimming (and stand) once the surface is below this above the capsule bottom. */
		double ExitWadeDepth = 1.05;
	};

	/**
	 * Swim or not, from how deep the water stands over the capsule bottom (WadeDepth, m; the
	 * surface height minus the bottom height, negative = feet above water) and whether a walkable
	 * floor is under the feet. Hysteresis between enter and exit stops flicker in surf.
	 */
	inline bool ShouldSwim(bool bSwimming, double WadeDepth, bool bFloorUnderFeet, const SwimModeParams& P = {})
	{
		if (bSwimming)
		{
			if (WadeDepth < 0.0)
			{
				return false; // left the water entirely (breached, or water drained away)
			}
			return !(bFloorUnderFeet && WadeDepth < P.ExitWadeDepth);
		}
		return WadeDepth >= P.EnterWadeDepth;
	}

	/**
	 * Vertical launch speed (m/s) that lifts the body LedgeHeight metres (from the water onto a
	 * bank) with a little margin, under gravity G. 0 when the ledge is out of reach.
	 */
	inline double LedgeClimbSpeed(double LedgeHeight, double GravityMs2, double MaxLedge = 1.1, double Margin = 0.25)
	{
		if (LedgeHeight > MaxLedge || LedgeHeight < -0.5)
		{
			return 0.0;
		}
		const double Hh = std::max(LedgeHeight, 0.0) + Margin;
		return std::sqrt(2.0 * std::max(GravityMs2, 0.0) * Hh);
	}

	// --- Ripples ------------------------------------------------------------------------------

	/**
	 * Foam a body cutting the surface adds per second at a point under it (0..1 units of foam),
	 * from its speed across the water. It is laid under a narrow strip (AVRender: 0.45 of the push
	 * radius, with the rate scaled up to keep foam per metre of track), so a cell sees it for only
	 * ~2 strip radii / speed. The rate rises with the square of speed above a slow walk: churning
	 * grows with the energy put into the water, and a walk must leave clearly less than a sprint.
	 * In this field a wading walk (1.5 m/s) peaks ~0.13 and a wading sprint (2.6 m/s) ~0.5; in game,
	 * where the player's bounds are wider, Kanpeki measured roughly twice that. Foam decays at
	 * RippleField::FoamDecay, so a sprint's trail lingers a few seconds.
	 * History, Kanpeki PR 28/34: 0.25 per frame under the whole actor's width drove the water's
	 * opacity into an unlit sheet; then 1.2/s from 1.5 m/s left a sprint ~0.08 (0.25 m cells blur a
	 * 0.14 m strip), below the froth threshold; then a linear 8/s ramp left a walk (0.74) almost as
	 * white as a sprint (0.98).
	 */
	inline double WakeFoamPerSecond(double SpeedMs)
	{
		double T = (SpeedMs - 0.8) / 2.2;
		T = T < 0.0 ? 0.0 : (T > 1.0 ? 1.0 : T);
		return 9.0 * T * T;
	}

	/** Wake froth strip radius as a fraction of the push radius (AVRender, AV.Water.WakeFoamWidth). */
	constexpr double WakeFoamWidthDefault = 0.45;

	/**
	 * Interactive ripples: a damped 2D wave equation on an N x N grid of Cell-metre cells in a
	 * tangent plane (X, Y metres from an anchor). The grid follows the camera by scrolling in
	 * whole cells, so ripples stay put in the world. A sponge band absorbs waves at the edges.
	 *
	 *   h_new = h + (h - h_old)(1 - damping dt) + (c dt / dx)^2 lap(h)      stable for c dt/dx < 1/sqrt 2
	 *
	 * Foam is a separate field fed by disturbances and by steep slopes, decaying exponentially.
	 * Heights are metres; the material uses height, gradient and foam.
	 */
	class RippleField
	{
	public:
		int N = 192;
		double Cell = 0.25;          // m
		double WaveSpeed = 1.4;      // m/s (gravity-capillary ripples of ~1 m)
		double Damping = 0.35;       // 1/s
		double FoamDecay = 0.25;     // 1/s
		double FoamFromSlope = 0.55; // slope above which crests whiten (breaking, ~1/7 steepness);
		                             // 0.35 whitened a wading wake's ordinary rings (Kanpeki, PR 28)
		int Sponge = 12;             // cells
		double MaxHeight = 1.5;      // m; ripples never exceed this
		uint64_t NonFiniteCells = 0;       // cells reset because they went NaN/Inf (diagnostics)
		uint64_t RejectedDisturbances = 0; // disturbances refused for non-finite input
		double StepSeconds = 1.0 / 60.0;
		/**
		 * Propagation model. 1 (default) = dispersive gravity ripples: each wavelength runs at its
		 * own speed, w^2 = g k (iWave-style, Tessendorf 2004), so one splash or a stopping wader
		 * spreads a TRAIN of rings, long ones ahead and short, steep ones behind. 0 = the old wave
		 * equation (every wavelength at WaveSpeed): one smooth ring, too gentle to see at a push
		 * that keeps the reflections clean (Kanpeki, PR 34: no rings at push 1-1.6, blotches at 3).
		 * Takes effect at the next Init.
		 */
		int Model = 1;
		double Gravity = 9.81;   // m/s^2
		double KernelRadiusM = 0.75; // the vertical-derivative kernel reaches this far (m), at most 8 cells

		void Init(int InN, double InCell)
		{
			N = std::max(InN, 8);
			Cell = std::max(InCell, 1e-3);
			const size_t Count = static_cast<size_t>(N) * static_cast<size_t>(N);
			H.assign(Count, 0.0f);
			Prev.assign(Count, 0.0f);
			Foam.assign(Count, 0.0f);
			OriginX = OriginY = 0;
			Accumulator = 0.0;
			if (Model == 1)
			{
				BuildKernel();
			}
			else
			{
				Taps.clear();
			}
		}

		/** Frequency response of the dispersive kernel at wavenumber (Kx, Ky) in 1/m; ~|k| below Nyquist. */
		double KernelResponse(double Kx, double Ky) const
		{
			double G = 0.0;
			for (const FTap& T : Taps)
			{
				G += T.W * std::cos((Kx * T.Dx + Ky * T.Dy) * Cell);
			}
			return G / Cell;
		}

		/** Smallest kernel response over the grid's wavenumbers (must be >= 0 for stability). */
		double MinKernelResponse() const
		{
			double Best = 1e30;
			for (int A = 0; A <= 32; ++A)
			{
				for (int B = 0; B <= 32; ++B)
				{
					Best = std::min(Best, KernelResponse(Pi / Cell * A / 32.0, Pi / Cell * B / 32.0));
				}
			}
			return Best;
		}

		/** Angular frequency (rad/s) the dispersive model gives a wavelength (m); for tests. */
		double ModelOmega(double WavelengthM) const
		{
			const double K = 2.0 * 3.14159265358979323846 / WavelengthM;
			return Model == 1 ? std::sqrt(std::max(0.0, Gravity * KernelResponse(K, 0.0))) : WaveSpeed * K;
		}

		bool IsInitialised() const { return !H.empty(); }

		/** World cell index of grid cell (0, 0). */
		int64_t GetOriginX() const { return OriginX; }
		int64_t GetOriginY() const { return OriginY; }

		/** Tangent-plane metres of the grid's centre. */
		double CentreX() const { return (static_cast<double>(OriginX) + 0.5 * N) * Cell; }
		double CentreY() const { return (static_cast<double>(OriginY) + 0.5 * N) * Cell; }

		/**
		 * Scroll so (X, Y) lies at the centre, in whole cells. Cells that scroll in start flat.
		 * Returns the shift applied (cells).
		 */
		void Recentre(double X, double Y)
		{
			const int64_t Ox = static_cast<int64_t>(std::floor(X / Cell)) - N / 2;
			const int64_t Oy = static_cast<int64_t>(std::floor(Y / Cell)) - N / 2;
			const int64_t Dx = Ox - OriginX;
			const int64_t Dy = Oy - OriginY;
			if (Dx == 0 && Dy == 0)
			{
				return;
			}
			if (std::llabs(Dx) >= N || std::llabs(Dy) >= N)
			{
				std::fill(H.begin(), H.end(), 0.0f);
				std::fill(Prev.begin(), Prev.end(), 0.0f);
				std::fill(Foam.begin(), Foam.end(), 0.0f);
			}
			else
			{
				Shift(H, Dx, Dy);
				Shift(Prev, Dx, Dy);
				Shift(Foam, Dx, Dy);
			}
			OriginX = Ox;
			OriginY = Oy;
		}

		/**
		 * Push the surface down (Displacement > 0) under a Gaussian of the given radius at (X, Y)
		 * metres, adding foam. A body moving through the surface calls this every frame.
		 * FoamRadius (> 0) lays the foam under a narrower Gaussian than the push: a wake's froth is
		 * the churned strip right behind the body, its rings spread far wider (Kanpeki, PR 28: foam
		 * under the full push radius read as a broad milky wash). <= 0 uses Radius.
		 */
		void AddDisturbance(double X, double Y, double Radius, double Displacement, double FoamAmount = 0.0, double FoamRadius = 0.0)
		{
			if (!IsInitialised() || !std::isfinite(X) || !std::isfinite(Y) || !std::isfinite(Radius)
				|| !std::isfinite(Displacement) || !std::isfinite(FoamAmount) || !std::isfinite(FoamRadius))
			{
				++RejectedDisturbances; // a NaN here would spread over the whole field in seconds
				return;
			}
			const double R = std::max(Radius, 0.5 * Cell);
			const double Rf = FoamRadius > 0.0 ? std::max(std::min(FoamRadius, R), 0.5 * Cell) : R;
			const double InvRf2 = (Cell * Cell) / (Rf * Rf);
			const double Cx = X / Cell - static_cast<double>(OriginX);
			const double Cy = Y / Cell - static_cast<double>(OriginY);
			const double Rc = R / Cell;
			const int Span = static_cast<int>(std::ceil(Rc * 2.5));
			// Cells whose centres lie within Span of the centre, symmetric about it.
			const int I0 = std::max(0, static_cast<int>(std::ceil(Cx - Span - 0.5)));
			const int I1 = std::min(N - 1, static_cast<int>(std::floor(Cx + Span - 0.5)));
			const int J0 = std::max(0, static_cast<int>(std::ceil(Cy - Span - 0.5)));
			const int J1 = std::min(N - 1, static_cast<int>(std::floor(Cy + Span - 0.5)));
			for (int J = J0; J <= J1; ++J)
			{
				for (int I = I0; I <= I1; ++I)
				{
					const double Dx = (I + 0.5) - Cx;
					const double Dy = (J + 0.5) - Cy;
					const double D2 = Dx * Dx + Dy * Dy;
					const double W = std::exp(-D2 / (Rc * Rc));
					const size_t K = Index(I, J);
					// Displace both time levels: an impulse with zero initial velocity (no shock).
					H[K] -= static_cast<float>(Displacement * W);
					Prev[K] -= static_cast<float>(Displacement * W);
					if (FoamAmount > 0.0)
					{
						const double Wf = std::exp(-D2 * InvRf2);
						Foam[K] = static_cast<float>(std::min(1.0, Foam[K] + FoamAmount * Wf));
					}
				}
			}
		}

		/** Advance by Dt in fixed steps (keeps the scheme stable and frame-rate independent). */
		int Step(double Dt)
		{
			if (!IsInitialised())
			{
				return 0;
			}
			Accumulator += std::max(Dt, 0.0);
			int Steps = 0;
			while (Accumulator >= StepSeconds && Steps < 4)
			{
				StepOnce(StepSeconds);
				Accumulator -= StepSeconds;
				++Steps;
			}
			if (Steps == 4)
			{
				Accumulator = 0.0; // a hitch: drop the backlog rather than spiral
			}
			return Steps;
		}

		void StepOnce(double Dt)
		{
			const double C2 = (WaveSpeed * Dt / Cell) * (WaveSpeed * Dt / Cell);
			const double Keep = std::max(0.0, 1.0 - Damping * Dt);
			const double FoamKeep = std::exp(-FoamDecay * Dt);
			const bool bDispersive = Model == 1 && !Taps.empty();
			// Only the cells that can change this step: the box around every moving cell, grown by
			// the stencil's reach. Calm water (nobody in it) costs a scan and nothing else.
			int I0 = N, I1 = -1, J0 = N, J1 = -1;
			for (int J = 0; J < N; ++J)
			{
				const float* Hr = H.data() + Index(0, J);
				const float* Pr = Prev.data() + Index(0, J);
				for (int I = 0; I < N; ++I)
				{
					if (Hr[I] != 0.0f || Pr[I] != 0.0f)
					{
						I0 = std::min(I0, I);
						I1 = std::max(I1, I);
						J0 = std::min(J0, J);
						J1 = std::max(J1, J);
					}
				}
			}
			Next.assign(H.size(), 0.0f);
			if (I1 >= 0)
			{
				const int Reach = (bDispersive ? Pad : 1) + 1;
				I0 = std::max(0, I0 - Reach);
				J0 = std::max(0, J0 - Reach);
				I1 = std::min(N - 1, I1 + Reach);
				J1 = std::min(N - 1, J1 + Reach);
				if (bDispersive)
				{
					Convolve(I0, I1, J0, J1); // Acc = kernel * H (the vertical-derivative operator, ~|k| h)
				}
				const float AccScale = static_cast<float>(Gravity * Dt * Dt / Cell);
				for (int J = J0; J <= J1; ++J)
				{
					for (int I = I0; I <= I1; ++I)
					{
						const size_t K = Index(I, J);
						double V;
						if (bDispersive)
						{
							V = H[K] + (H[K] - Prev[K]) * Keep - AccScale * Acc[K];
						}
						else
						{
							const float L = (I > 0 ? H[K - 1] : 0.0f) + (I < N - 1 ? H[K + 1] : 0.0f)
								+ (J > 0 ? H[K - static_cast<size_t>(N)] : 0.0f) + (J < N - 1 ? H[K + static_cast<size_t>(N)] : 0.0f) - 4.0f * H[K];
							V = H[K] + (H[K] - Prev[K]) * Keep + C2 * L;
						}
						V *= SpongeFactor(I, J);
						// Belt and braces: a non-finite cell would poison its neighbours, the ripple
						// texture and, through the water's normals, the renderer's temporal history.
						if (!std::isfinite(V))
						{
							V = 0.0;
							++NonFiniteCells;
						}
						Next[K] = static_cast<float>(std::clamp(V, -MaxHeight, MaxHeight));
					}
				}
				// A cell under 0.2 microns at both time levels is at rest (invisible: a slope of 1e-6
				// even at 0.5 m wavelength): zero both, so the field never crawls through denormal
				// floats (very slow) and calm water goes idle. Zeroing only the new level would leave
				// a velocity behind and pump energy back in.
				for (int J = J0; J <= J1; ++J)
				{
					for (int I = I0; I <= I1; ++I)
					{
						const size_t K = Index(I, J);
						if (std::fabs(Next[K]) < 2e-7f && std::fabs(H[K]) < 2e-7f)
						{
							Next[K] = 0.0f;
							H[K] = 0.0f; // becomes Prev below
						}
					}
				}
			}
			Prev.swap(H);
			H.swap(Next);
			// Foam: decay, plus whitening where the ripples are steep. The outer ring has no
			// central difference, but still decays (it never did, so foam scrolled into it stayed).
			for (int I = 0; I < N; ++I)
			{
				for (int J : {0, N - 1})
				{
					Foam[Index(I, J)] = static_cast<float>(Foam[Index(I, J)] * FoamKeep);
					Foam[Index(J, I)] = static_cast<float>(Foam[Index(J, I)] * FoamKeep);
				}
			}
			const double InvTwoCell = 0.5 / Cell;
			for (int J = 1; J < N - 1; ++J)
			{
				for (int I = 1; I < N - 1; ++I)
				{
					const size_t K = Index(I, J);
					const double Gx = (H[K + 1] - H[K - 1]) * InvTwoCell;
					const double Gy = (H[K + static_cast<size_t>(N)] - H[K - static_cast<size_t>(N)]) * InvTwoCell;
					const double Slope = std::sqrt(Gx * Gx + Gy * Gy);
					double F = Foam[K] * FoamKeep;
					if (Slope > FoamFromSlope)
					{
						F += (Slope - FoamFromSlope) * 2.0 * Dt;
					}
					Foam[K] = F < 1e-4 ? 0.0f : static_cast<float>(std::min(F, 1.0));
				}
			}
		}

		float HeightAtCell(int I, int J) const
		{
			return (I < 0 || J < 0 || I >= N || J >= N) ? 0.0f : H[Index(I, J)];
		}

		float FoamAtCell(int I, int J) const
		{
			return (I < 0 || J < 0 || I >= N || J >= N) ? 0.0f : Foam[Index(I, J)];
		}

		/** Central-difference gradient (dh/dx, dh/dy) at a cell. */
		void GradientAtCell(int I, int J, float& Gx, float& Gy) const
		{
			const float S = static_cast<float>(0.5 / Cell);
			Gx = (HeightAtCell(I + 1, J) - HeightAtCell(I - 1, J)) * S;
			Gy = (HeightAtCell(I, J + 1) - HeightAtCell(I, J - 1)) * S;
		}

		/** Bilinear height at tangent-plane metres (0 outside the grid). */
		double HeightAt(double X, double Y) const
		{
			if (!IsInitialised())
			{
				return 0.0;
			}
			const double Fx = X / Cell - static_cast<double>(OriginX) - 0.5;
			const double Fy = Y / Cell - static_cast<double>(OriginY) - 0.5;
			const int I = static_cast<int>(std::floor(Fx));
			const int J = static_cast<int>(std::floor(Fy));
			const double Tx = Fx - I, Ty = Fy - J;
			const double A = HeightAtCell(I, J), B = HeightAtCell(I + 1, J);
			const double C = HeightAtCell(I, J + 1), D = HeightAtCell(I + 1, J + 1);
			return (A * (1 - Tx) + B * Tx) * (1 - Ty) + (C * (1 - Tx) + D * Tx) * Ty;
		}

		/** Discrete wave energy (kinetic + potential, arbitrary units) for tests and debugging. */
		double Energy() const
		{
			double E = 0.0;
			const double C2 = (WaveSpeed * StepSeconds / Cell) * (WaveSpeed * StepSeconds / Cell);
			for (int J = 0; J < N; ++J)
			{
				for (int I = 0; I < N; ++I)
				{
					const size_t K = Index(I, J);
					const double Vt = H[K] - Prev[K];
					E += Vt * Vt;
					if (I + 1 < N)
					{
						const double D = H[K + 1] - H[K];
						E += C2 * D * D;
					}
					if (J + 1 < N)
					{
						const double D = H[K + static_cast<size_t>(N)] - H[K];
						E += C2 * D * D;
					}
				}
			}
			return E;
		}

		/** Steepest ripple slope in the field (dimensionless), for diagnostics. */
		double MaxSlope() const
		{
			double Best = 0.0;
			for (int J = 0; J < N && IsInitialised(); ++J)
			{
				for (int I = 0; I < N; ++I)
				{
					float Gx = 0.0f, Gy = 0.0f;
					GradientAtCell(I, J, Gx, Gy);
					Best = std::max(Best, std::sqrt(double(Gx) * Gx + double(Gy) * Gy));
				}
			}
			return Best;
		}

		/** Largest |curvature| (Laplacian of height, 1/m) in the field: what the ripple caustics see. */
		double MaxCurvature() const
		{
			double Best = 0.0;
			const double InvC2 = 1.0 / (Cell * Cell);
			for (int J = 1; J + 1 < N && IsInitialised(); ++J)
			{
				for (int I = 1; I + 1 < N; ++I)
				{
					const double L = (HeightAtCell(I + 1, J) + HeightAtCell(I - 1, J) + HeightAtCell(I, J + 1) + HeightAtCell(I, J - 1) - 4.0 * HeightAtCell(I, J)) * InvC2;
					Best = std::max(Best, std::fabs(L));
				}
			}
			return Best;
		}

		/** Fraction of the field's cells with foam above Threshold, for diagnostics. */
		double FoamCoverage(float Threshold) const
		{
			if (Foam.empty())
			{
				return 0.0;
			}
			size_t Count = 0;
			for (float F : Foam)
			{
				Count += F > Threshold ? 1u : 0u;
			}
			return static_cast<double>(Count) / static_cast<double>(Foam.size());
		}

		const std::vector<float>& Heights() const { return H; }
		const std::vector<float>& FoamValues() const { return Foam; }

	private:
		struct FTap
		{
			int Dx, Dy;
			double W;
		};

		size_t Index(int I, int J) const { return static_cast<size_t>(J) * static_cast<size_t>(N) + static_cast<size_t>(I); }

		/**
		 * The dispersive model's kernel: weights on the cells within KernelRadius whose discrete
		 * Fourier response best fits |k| (in cell units) over the grid's wavenumbers, least squares,
		 * with the centre weight set so flat water feels no force (response 0 at k = 0). Symmetric
		 * under the grid's 8 reflections, so rings stay round.
		 */
		void BuildKernel()
		{
			const int P = std::max(1, std::min(static_cast<int>(std::lround(KernelRadiusM / Cell)), 8));
			struct FGroup
			{
				std::vector<std::pair<int, int>> Images;
			};
			std::vector<FGroup> Groups;
			for (int A = 1; A <= P; ++A)
			{
				for (int B = 0; B <= A; ++B)
				{
					if (A * A + B * B > (P + 0.5) * (P + 0.5))
					{
						continue;
					}
					FGroup G;
					const int Sx[2] = {1, -1};
					for (int Sa : Sx)
					{
						for (int Sb : Sx)
						{
							const std::pair<int, int> Cand[2] = {{Sa * A, Sb * B}, {Sb * B, Sa * A}};
							for (const std::pair<int, int>& C : Cand)
							{
								if (std::find(G.Images.begin(), G.Images.end(), C) == G.Images.end())
								{
									G.Images.push_back(C);
								}
							}
						}
					}
					Groups.push_back(G);
				}
			}
			const size_t U = Groups.size();
			std::vector<double> AtA(U * U, 0.0), AtT(U, 0.0), Row(U, 0.0);
			const int S = 40;
			for (int A = 0; A <= S; ++A)
			{
				for (int B = 0; B <= A; ++B)
				{
					const double Kx = Pi * A / S, Ky = Pi * B / S;
					const double Kn = std::sqrt(Kx * Kx + Ky * Ky);
					// Weight the ripples that show (wavelengths of 3-16 cells) above grid-scale noise.
					const double Wt = (B == 0 || B == A ? 0.5 : 1.0) * (Kn < 2.2 ? 1.0 : 0.3);
					for (size_t G = 0; G < U; ++G)
					{
						double C = 0.0;
						for (const std::pair<int, int>& Im : Groups[G].Images)
						{
							C += std::cos(Kx * Im.first + Ky * Im.second);
						}
						Row[G] = C - static_cast<double>(Groups[G].Images.size());
					}
					for (size_t G = 0; G < U; ++G)
					{
						AtT[G] += Wt * Row[G] * Kn;
						for (size_t Q = 0; Q < U; ++Q)
						{
							AtA[G * U + Q] += Wt * Row[G] * Row[Q];
						}
					}
				}
			}
			for (size_t G = 0; G < U; ++G)
			{
				AtA[G * U + G] += 1e-9; // keeps the solve well-posed
			}
			// Gaussian elimination with partial pivoting (U <= ~40).
			for (size_t C = 0; C < U; ++C)
			{
				size_t Pv = C;
				for (size_t Rw = C + 1; Rw < U; ++Rw)
				{
					if (std::fabs(AtA[Rw * U + C]) > std::fabs(AtA[Pv * U + C]))
					{
						Pv = Rw;
					}
				}
				if (Pv != C)
				{
					for (size_t Q = 0; Q < U; ++Q)
					{
						std::swap(AtA[C * U + Q], AtA[Pv * U + Q]);
					}
					std::swap(AtT[C], AtT[Pv]);
				}
				const double D = AtA[C * U + C];
				for (size_t Rw = C + 1; Rw < U; ++Rw)
				{
					const double Fm = AtA[Rw * U + C] / D;
					for (size_t Q = C; Q < U; ++Q)
					{
						AtA[Rw * U + Q] -= Fm * AtA[C * U + Q];
					}
					AtT[Rw] -= Fm * AtT[C];
				}
			}
			std::vector<double> Wg(U, 0.0);
			for (size_t C = U; C-- > 0;)
			{
				double Sum = AtT[C];
				for (size_t Q = C + 1; Q < U; ++Q)
				{
					Sum -= AtA[C * U + Q] * Wg[Q];
				}
				Wg[C] = Sum / AtA[C * U + C];
			}
			Taps.clear();
			double Centre = 0.0;
			for (size_t G = 0; G < U; ++G)
			{
				for (const std::pair<int, int>& Im : Groups[G].Images)
				{
					Taps.push_back({Im.first, Im.second, Wg[G]});
				}
				Centre -= Wg[G] * static_cast<double>(Groups[G].Images.size());
			}
			Taps.push_back({0, 0, Centre});
			Pad = P;
		}

		/** Acc = kernel * H over cells [I0, I1] x [J0, J1], zero outside the grid. Row-wise multiply-adds. */
		void Convolve(int I0, int I1, int J0, int J1)
		{
			const int Np = N + 2 * Pad;
			Padded.assign(static_cast<size_t>(Np) * static_cast<size_t>(Np), 0.0f);
			for (int J = std::max(0, J0 - Pad); J <= std::min(N - 1, J1 + Pad); ++J)
			{
				std::copy(H.begin() + static_cast<std::ptrdiff_t>(Index(0, J)), H.begin() + static_cast<std::ptrdiff_t>(Index(0, J) + static_cast<size_t>(N)),
					Padded.begin() + static_cast<std::ptrdiff_t>(static_cast<size_t>(J + Pad) * static_cast<size_t>(Np) + static_cast<size_t>(Pad)));
			}
			Acc.assign(H.size(), 0.0f);
			// Row by row, so the output row stays in L1 while every tap adds into it.
			const int Count = I1 - I0 + 1;
			for (int J = J0; J <= J1; ++J)
			{
				float* __restrict Dst = Acc.data() + Index(I0, J);
				for (const FTap& T : Taps)
				{
					const float Wf = static_cast<float>(T.W);
					const float* __restrict Src = Padded.data() + static_cast<size_t>(J + Pad + T.Dy) * static_cast<size_t>(Np) + static_cast<size_t>(Pad + T.Dx + I0);
					for (int I = 0; I < Count; ++I)
					{
						Dst[I] += Wf * Src[I];
					}
				}
			}
		}

		double SpongeFactor(int I, int J) const
		{
			const int D = std::min(std::min(I, J), std::min(N - 1 - I, N - 1 - J));
			if (D >= Sponge)
			{
				return 1.0;
			}
			const double T = 1.0 - static_cast<double>(D) / static_cast<double>(Sponge);
			return 1.0 - 0.12 * T * T;
		}

		void Shift(std::vector<float>& F, int64_t Dx, int64_t Dy)
		{
			Next.assign(F.size(), 0.0f);
			for (int J = 0; J < N; ++J)
			{
				const int64_t Sj = J + Dy;
				if (Sj < 0 || Sj >= N)
				{
					continue;
				}
				for (int I = 0; I < N; ++I)
				{
					const int64_t Si = I + Dx;
					if (Si < 0 || Si >= N)
					{
						continue;
					}
					Next[Index(I, J)] = F[Index(static_cast<int>(Si), static_cast<int>(Sj))];
				}
			}
			F.swap(Next);
		}

		std::vector<float> H, Prev, Foam, Next, Acc, Padded;
		std::vector<FTap> Taps;
		int Pad = 0;
		int64_t OriginX = 0, OriginY = 0;
		double Accumulator = 0.0;
	};

	// --- Splashes and spray ---------------------------------------------------------------------

	/** How big a splash a body makes crossing the surface. */
	struct SplashPlan
	{
		double Energy01 = 0.0;       // 0..1 loudness / size class
		int Droplets = 0;            // spray particles to spawn
		double JetSpeed = 0.0;       // m/s, fastest droplet launch speed
		double CrownRadius = 0.0;    // m, ring the droplets leave from
		double RippleDepth = 0.0;    // m, initial ripple displacement
		double RippleRadius = 0.0;   // m
	};

	/**
	 * Splash from a body of rough size SizeM (diameter across the surface) hitting the water at
	 * ImpactSpeed (m/s, along -Up). Energy grows with size^3 v^2 (kinetic energy), log-shaped to
	 * 0..1 so a hand slap and a crashing aircraft both fit. Jet speed ~ impact speed (a Worthington
	 * jet rises to ~v^2/2g), capped.
	 */
	inline SplashPlan PlanSplash(double ImpactSpeed, double SizeM, int MaxDroplets = 400)
	{
		SplashPlan P;
		const double V = std::max(ImpactSpeed, 0.0);
		const double S = std::clamp(SizeM, 0.05, 40.0);
		if (V < 0.4)
		{
			return P;
		}
		const double Ke = S * S * S * V * V; // ~ joules / (rho)
		P.Energy01 = std::clamp((std::log10(Ke) + 1.5) / 5.5, 0.0, 1.0);
		P.Droplets = std::min(MaxDroplets, static_cast<int>(std::round(12.0 + 380.0 * P.Energy01 * P.Energy01)));
		P.JetSpeed = std::min(0.6 * V + 1.0, 30.0);
		P.CrownRadius = 0.45 * S;
		P.RippleDepth = std::min(0.05 + 0.02 * V * std::sqrt(S), 1.5);
		P.RippleRadius = std::max(0.6 * S, 0.3);
		return P;
	}

	/** Deterministic random numbers for spray (SplitMix64). */
	struct SprayRandom
	{
		uint64_t State = 0x9E3779B97F4A7C15ull;
		uint64_t Next()
		{
			uint64_t Z = (State += 0x9E3779B97F4A7C15ull);
			Z = (Z ^ (Z >> 30)) * 0xBF58476D1CE4E5B9ull;
			Z = (Z ^ (Z >> 27)) * 0x94D049BB133111EBull;
			return Z ^ (Z >> 31);
		}
		double Unit() { return static_cast<double>(Next() >> 11) * (1.0 / 9007199254740992.0); }
	};

	struct Droplet
	{
		DVec3 Position; // frame-local metres
		DVec3 Velocity; // m/s
		double Radius = 0.003;
		double Age = 0.0;
		double Life = 2.0;
	};

	/** Where a droplet fell back into the water (for secondary ripples). */
	struct DropletImpact
	{
		DVec3 Position;
		double Speed = 0.0;
		double Radius = 0.0;
	};

	/**
	 * A pool of spray droplets: ballistic flight with quadratic air drag, removed when they fall
	 * back through the surface (reported as impacts) or age out. Fixed capacity, no allocation
	 * after Reserve.
	 */
	class SprayPool
	{
	public:
		size_t Capacity = 600;
		double AirDensity = 1.225;

		void Reserve(size_t InCapacity)
		{
			Capacity = InCapacity;
			Drops.reserve(Capacity);
		}

		/**
		 * Spawn a splash crown at Centre (on the surface) for a plan. Droplets leave a ring of
		 * CrownRadius at 45-80 degrees from the surface, plus a central jet for big splashes.
		 */
		int Spawn(const DVec3& Centre, const DVec3& Up, const SplashPlan& Plan, const DVec3& Carry = {})
		{
			if (Plan.Droplets <= 0)
			{
				return 0;
			}
			DVec3 T1 = Cross(std::fabs(Up.Z) < 0.9 ? DVec3{0, 0, 1} : DVec3{1, 0, 0}, Up).Normalized();
			const DVec3 T2 = Cross(Up, T1);
			int Made = 0;
			for (int I = 0; I < Plan.Droplets && Drops.size() < Capacity; ++I)
			{
				const double A = Rng.Unit() * TwoPi;
				const DVec3 Radial = T1 * std::cos(A) + T2 * std::sin(A);
				const bool bJet = Plan.Energy01 > 0.35 && Rng.Unit() < 0.25;
				const double Elev = bJet ? (1.35 + 0.2 * Rng.Unit()) : (0.75 + 0.6 * Rng.Unit()); // radians
				const double Speed = Plan.JetSpeed * (bJet ? (0.7 + 0.3 * Rng.Unit()) : (0.25 + 0.6 * Rng.Unit()));
				Droplet D;
				const double R0 = bJet ? Plan.CrownRadius * 0.2 * Rng.Unit() : Plan.CrownRadius * (0.8 + 0.3 * Rng.Unit());
				D.Position = Centre + Radial * R0 + Up * 0.02;
				D.Velocity = (Radial * std::cos(Elev) + Up * std::sin(Elev)) * Speed + Carry * 0.3;
				D.Radius = 0.0015 + 0.006 * Rng.Unit() * Rng.Unit();
				D.Life = 1.5 + 2.0 * Rng.Unit();
				Drops.push_back(D);
				++Made;
			}
			return Made;
		}

		/**
		 * Advance all droplets. SurfaceHeightAbove(P) returns how far P is above the water
		 * surface (m); a droplet that goes below it is removed and reported in Impacts.
		 */
		template <typename TSurfaceFn>
		void Step(double Dt, const DVec3& Gravity, TSurfaceFn&& SurfaceHeightAbove, std::vector<DropletImpact>& Impacts)
		{
			if (Dt <= 0.0)
			{
				return;
			}
			size_t W = 0;
			for (size_t I = 0; I < Drops.size(); ++I)
			{
				Droplet D = Drops[I];
				D.Age += Dt;
				// Drag: F = 1/2 rho Cd A v^2, m = rho_w 4/3 pi r^3, Cd ~ 0.47 (sphere).
				const double Mass = OceanDensity * 4.18879 * D.Radius * D.Radius * D.Radius;
				const double K = 0.5 * AirDensity * 0.47 * 3.14159265 * D.Radius * D.Radius / Mass;
				D.Velocity += Gravity * Dt;
				D.Velocity = D.Velocity / (1.0 + K * D.Velocity.Length() * Dt);
				D.Position += D.Velocity * Dt;
				const double Above = SurfaceHeightAbove(D.Position);
				if (Above < 0.0 && D.Age > 0.05)
				{
					Impacts.push_back(DropletImpact{D.Position, D.Velocity.Length(), D.Radius});
					continue;
				}
				if (D.Age >= D.Life)
				{
					continue;
				}
				Drops[W++] = D;
			}
			Drops.resize(W);
		}

		const std::vector<Droplet>& Droplets() const { return Drops; }
		size_t Num() const { return Drops.size(); }
		void Clear() { Drops.clear(); }
		void Seed(uint64_t S) { Rng.State = S; }

	private:
		std::vector<Droplet> Drops;
		SprayRandom Rng;
	};

	/**
	 * Which side of the surface the camera lens sits on, near the waterline.
	 *
	 * The surface is one-sided and the near clip plane is 10 cm, so the lens keeps out of a band
	 * (Band, 15 cm) each side of the wavy surface. Choosing the nearer side every frame made a
	 * floating swimmer's view flip above and below the water with every wave that passed the head
	 * (the head floats at the waterline). The side now has hysteresis. The lens goes under when
	 * the head is clearly under (DiveDepth), going down fast (a dive: deeper than StartDepth and
	 * sinking faster than DiveSpeed, which waves past a floating head never reach), or on average
	 * under (SettleDepth, averaged over SettleSeconds, so waves cancel out). It comes back up as
	 * soon as the head is above SurfaceDepth. While the lens keeps its side it rides Band clear of
	 * the surface, following the waves.
	 */
	struct MeniscusParams
	{
		double Band = 0.15;           // m: the lens keeps this far from the surface
		double DiveDepth = 0.35;      // m: head this deep = under at once
		double StartDepth = 0.08;     // m: with DiveSpeed, a dive
		double DiveSpeed = 0.4;       // m/s: head sinking this fast below StartDepth = under
		double SettleDepth = 0.10;    // m: mean head depth that takes the lens under
		double SettleSeconds = 1.5;   // s: time constant of that mean
		double SurfaceDepth = -0.02;  // m: head above this (negative = out of the water) = back up
	};

	struct MeniscusState
	{
		bool bUnder = false;
		bool bInit = false;
		double MeanDepth = 0.0;
		double PrevDepth = 0.0;
		double SinkSpeed = 0.0;       // m/s, lightly smoothed
	};

	/**
	 * Lens offset along the water's up (m, + = up) for a head HeadDepth below the surface (m,
	 * negative = above). bHysteresis false = the old nearest-side rule.
	 */
	inline double MeniscusLensShift(MeniscusState& S, double HeadDepth, double Dt, const MeniscusParams& P = MeniscusParams(), bool bHysteresis = true)
	{
		Dt = std::max(Dt, 1e-4);
		if (!S.bInit || !bHysteresis)
		{
			// First sample: a head at the waterline starts above (floating), unless clearly under.
			S.bUnder = bHysteresis ? HeadDepth > P.StartDepth : HeadDepth >= 0.0;
			S.MeanDepth = HeadDepth;
			S.PrevDepth = HeadDepth;
			S.SinkSpeed = 0.0;
			S.bInit = true;
		}
		else
		{
			const double Speed = (HeadDepth - S.PrevDepth) / Dt;
			S.PrevDepth = HeadDepth;
			S.SinkSpeed += (std::clamp(Speed, -5.0, 5.0) - S.SinkSpeed) * (1.0 - std::exp(-Dt / 0.08));
			S.MeanDepth += (HeadDepth - S.MeanDepth) * (1.0 - std::exp(-Dt / P.SettleSeconds));
			if (S.bUnder)
			{
				if (HeadDepth < P.SurfaceDepth)
				{
					S.bUnder = false;
					S.MeanDepth = std::min(S.MeanDepth, 0.0);
				}
			}
			else if (HeadDepth > P.DiveDepth || (HeadDepth > P.StartDepth && S.SinkSpeed > P.DiveSpeed) || S.MeanDepth > P.SettleDepth)
			{
				S.bUnder = true;
			}
		}
		// Lens depth = head depth - shift: under = at least Band deep, above = at least Band up.
		if (S.bUnder)
		{
			return HeadDepth < P.Band ? -(P.Band - HeadDepth) : 0.0;
		}
		return HeadDepth > -P.Band ? (P.Band + HeadDepth) : 0.0;
	}

} // namespace AV::Water
