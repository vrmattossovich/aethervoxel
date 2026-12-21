// Copyright AetherVoxel. All rights reserved.
//
// AVWormholeFx.h — the wormhole jump's animation as a pure timeline (no Unreal).
//
// The jump is shot like a film sequence in three acts. Every visual and camera channel is a
// function of (act, seconds into it), so the Unreal side only applies numbers and the whole look is
// tested here: continuity across acts, a full white-out exactly when the teleport happens, and a
// clean return to rest.
//
//   1. Charge (JumpChargeSeconds, 4 s by default)
//        0-12 %   ignition: a flickering point of light 45 m ahead of the nose
//        12-75 %  the mouth irises open with a slight overshoot; the accretion ring spins up,
//                 the throat starts to bend the starfield around it; a low rumble builds and the
//                 view first narrows a little (anticipation)
//        75-100 % the throat shows the destination's colour; the view begins to stretch, colour
//                 fringing creeps in at the frame edge
//   2. Transit (1.6 s)
//        0-40 %   the saucer lunges: the mouth rushes at the camera and its rim sweeps past;
//                 the field of view kicks out to +34°, the shake peaks
//        22-45 %  the tunnel closes around the saucer: streaks rush past, converging on a bright
//                 vanishing point ahead
//        28-85 %  white-out, peaking at 50 %: the teleport happens under the flash, so streaming
//                 pop and the frame hand-off are never seen
//   3. Exit (2.2 s)
//        the saucer bursts out of a second mouth that sweeps past and collapses behind it; the
//        tunnel thins away, the view springs back to its rest field of view with one soft
//        overshoot, and every channel settles to zero.
//
// Cancelling during the charge collapses whatever is open back to rest over CollapseSeconds.

#pragma once

#include <cmath>

namespace AV::Saucer::WormholeFx
{
	enum class Act : unsigned char
	{
		Idle,
		Charge,
		Transit,
		Exit,
		Collapse, // cancelled charge: blend from the captured frame to rest
	};

	/** Every channel the Unreal side drives. Zero is "nothing showing". */
	struct Frame
	{
		double MouthOpen = 0.0;    // mouth scale, 0..~1.25 (overshoot while opening, swells as it rushes in)
		double MouthAlong = 0.0;   // metres along the nose (+ ahead, - behind)
		double SwirlRate = 0.0;    // accretion-ring and throat spiral speed, turns per second
		double Glow = 0.0;         // ring emissive, 0..1
		double Lensing = 0.0;      // throat refraction strength, 0..1
		double ThroatDepth = 0.0;  // how much of the destination shows in the throat, 0..1
		double Light = 0.0;        // the wormhole's point light, 0..1.5
		double FovAdd = 0.0;       // degrees added to the camera's field of view
		double Shake = 0.0;        // camera shake amplitude, 0..1
		double Fringe = 0.0;       // chromatic aberration, 0..1
		double Vignette = 0.0;     // added vignette, 0..1
		double Flash = 0.0;        // white-out veil, 0..1
		double Tunnel = 0.0;       // tunnel opacity, 0..1
		double TunnelSpeed = 0.0;  // metres per second the tunnel streaks rush past
	};

	struct Timing
	{
		double Charge = 4.0;
		double Transit = 1.6;
		double TeleportAt = 0.5;   // fraction of Transit: the jump happens here, under the flash peak
		double Exit = 2.2;
		double Collapse = 0.6;
		double Distance = 45.0;    // metres: where the mouth opens ahead of the nose
	};

	// --- Easing -------------------------------------------------------------------------------

	inline double Clamp01(double X) { return X < 0.0 ? 0.0 : (X > 1.0 ? 1.0 : X); }
	inline double Smooth(double E0, double E1, double X)
	{
		const double T = Clamp01((X - E0) / (E1 - E0));
		return T * T * (3.0 - 2.0 * T);
	}
	inline double EaseInCubic(double T) { T = Clamp01(T); return T * T * T; }
	inline double EaseOutCubic(double T) { T = 1.0 - Clamp01(T); return 1.0 - T * T * T; }
	/** Ease-out with a soft overshoot (peaks ~1.045 near T = 0.65, ends at exactly 1). */
	inline double EaseOutBack(double T)
	{
		T = Clamp01(T);
		const double C1 = 1.1, C3 = C1 + 1.0;
		const double U = T - 1.0;
		return 1.0 + C3 * U * U * U + C1 * U * U;
	}
	/** 0 at A, 1 at the middle, 0 at B (a smooth bump). */
	inline double Bump(double A, double B, double X)
	{
		if (X <= A || X >= B)
		{
			return 0.0;
		}
		const double T = (X - A) / (B - A);
		const double S = std::sin(3.14159265358979323846 * T);
		return S * S;
	}
	inline double Lerp(double A, double B, double T) { return A + (B - A) * T; }

	// Values where the acts meet: the camera channels are continuous across every boundary.
	namespace Seam
	{
		constexpr double ChargeFov = 6.0, ChargeShake = 0.5, ChargeFringe = 0.6, ChargeVignette = 0.25, ChargeFlash = 0.1;
		constexpr double ChargeSwirl = 1.6, ChargeTunnelSpeed = 200.0;
		constexpr double TransitFov = 20.0, TransitShake = 0.6, TransitFringe = 0.7, TransitVignette = 0.5, TransitSwirl = 3.0;
		constexpr double TransitTunnelSpeed = 900.0;
	}

	// --- Acts ---------------------------------------------------------------------------------

	inline Frame EvaluateCharge(double Seconds, const Timing& Tm)
	{
		const double T = Clamp01(Seconds / (Tm.Charge > 0.1 ? Tm.Charge : 0.1));
		Frame F;
		// Ignition: a spark ring, then the iris opens with a soft overshoot.
		const double Spark = 0.05 * Smooth(0.0, 0.12, T);
		F.MouthOpen = T < 0.12 ? Spark : Lerp(0.05, 1.0, EaseOutBack((T - 0.12) / 0.63));
		F.MouthAlong = Tm.Distance;
		F.SwirlRate = Lerp(0.1, Seam::ChargeSwirl, T * T);
		F.Glow = 0.85 * Smooth(0.05, 0.8, T) + 0.15 * T * T * T * T;
		F.Lensing = Smooth(0.2, 0.9, T);
		F.ThroatDepth = Smooth(0.5, 1.0, T);
		// The light flickers as it ignites, then steadies.
		const double Flicker = T < 0.15 ? 0.5 + 0.5 * std::sin(T * 260.0) : 1.0;
		F.Light = Smooth(0.0, 0.3, T) * Flicker * (0.6 + 0.4 * T);
		const double Pull = Smooth(0.75, 1.0, T);
		F.FovAdd = -3.0 * Bump(0.1, 0.7, T) + Seam::ChargeFov * Pull * Pull;
		const double Late = Smooth(0.7, 1.0, T);
		F.Shake = 0.15 * Smooth(0.1, 0.6, T) + (Seam::ChargeShake - 0.15) * Late * Late;
		F.Fringe = Seam::ChargeFringe * Smooth(0.6, 1.0, T);
		F.Vignette = Seam::ChargeVignette * Smooth(0.3, 1.0, T);
		F.Flash = Seam::ChargeFlash * Smooth(0.9, 1.0, T);
		F.TunnelSpeed = Seam::ChargeTunnelSpeed * T;
		return F;
	}

	inline Frame EvaluateTransit(double Seconds, const Timing& Tm)
	{
		const double U = Clamp01(Seconds / (Tm.Transit > 0.1 ? Tm.Transit : 0.1));
		const double Peak = Tm.TeleportAt;
		Frame F;
		// The mouth rushes at the camera; its rim passes round the saucer at 40 %.
		const double Rush = EaseInCubic(U / 0.4);
		F.MouthAlong = Tm.Distance * (1.0 - Rush) - 6.0 * Smooth(0.35, 0.45, U);
		F.MouthOpen = 1.0 + 0.25 * Rush;
		F.MouthOpen *= 1.0 - Smooth(0.36, 0.5, U);
		F.Lensing = 1.0 - Smooth(0.2, 0.42, U);
		F.ThroatDepth = 1.0 - Smooth(0.28, 0.48, U);
		F.Glow = 1.0 - Smooth(0.38, 0.56, U);
		F.SwirlRate = Lerp(Seam::ChargeSwirl, Seam::TransitSwirl, Smooth(0.0, 0.5, U));
		F.Light = Lerp(1.0, 1.5, Smooth(0.0, 0.4, U)) * (1.0 - Smooth(0.4, 0.75, U));
		// Camera: FOV kick, shake and fringing peak under the flash, then ease toward the exit values.
		const double Kick = Smooth(0.0, 0.45, U);
		const double Ease = Smooth(0.5, 1.0, U);
		F.FovAdd = Lerp(Lerp(Seam::ChargeFov, 34.0, Kick), Seam::TransitFov, Ease);
		F.Shake = Lerp(Lerp(Seam::ChargeShake, 1.0, Smooth(0.0, Peak, U)), Seam::TransitShake, Ease);
		F.Fringe = Lerp(Lerp(Seam::ChargeFringe, 1.0, Smooth(0.0, Peak, U)), Seam::TransitFringe, Ease);
		F.Vignette = Lerp(Seam::ChargeVignette, Seam::TransitVignette, Smooth(0.0, 0.45, U));
		// White-out: full at the teleport, gone by 80 %.
		if (U < Peak)
		{
			F.Flash = Seam::ChargeFlash + (1.0 - Seam::ChargeFlash) * Smooth(Peak - 0.22, Peak, U);
		}
		else
		{
			F.Flash = 1.0 - Smooth(Peak, 0.85, U);
		}
		F.Tunnel = Smooth(0.22, 0.45, U);
		F.TunnelSpeed = Lerp(Seam::ChargeTunnelSpeed, 1500.0, Smooth(0.0, Peak, U));
		F.TunnelSpeed = Lerp(F.TunnelSpeed, Seam::TransitTunnelSpeed, Ease);
		return F;
	}

	inline Frame EvaluateExit(double Seconds, const Timing& Tm)
	{
		const double W = Clamp01(Seconds / (Tm.Exit > 0.1 ? Tm.Exit : 0.1));
		Frame F;
		// Out of a second mouth: it opens round the saucer, sweeps behind and collapses.
		F.MouthAlong = Lerp(4.0, -Tm.Distance, EaseOutCubic(W / 0.6));
		F.MouthOpen = Smooth(0.0, 0.15, W) * (1.0 - Smooth(0.2, 0.8, W)) * 1.1;
		F.Glow = Smooth(0.0, 0.15, W) * (1.0 - Smooth(0.15, 0.75, W));
		F.Lensing = 0.6 * Smooth(0.0, 0.15, W) * (1.0 - Smooth(0.15, 0.6, W));
		F.Light = 0.6 * Bump(0.0, 0.4, W);
		F.SwirlRate = Lerp(Seam::TransitSwirl, 0.5, Smooth(0.0, 1.0, W));
		// Camera springs back to rest: one soft overshoot below the rest FOV, then settles at zero.
		F.FovAdd = Seam::TransitFov * std::exp(-5.0 * W) * std::cos(2.5 * 3.14159265358979323846 * W) * (1.0 - W);
		F.Shake = Seam::TransitShake * (1.0 - W) * (1.0 - W);
		F.Fringe = Seam::TransitFringe * (1.0 - Smooth(0.0, 0.6, W));
		F.Vignette = Seam::TransitVignette * (1.0 - Smooth(0.0, 0.8, W));
		F.Tunnel = 1.0 - Smooth(0.0, 0.35, W);
		F.TunnelSpeed = Seam::TransitTunnelSpeed * (1.0 - Smooth(0.0, 0.35, W));
		return F;
	}

	/** Component-wise blend: A at W = 0, B at W = 1. */
	inline Frame Blend(const Frame& A, const Frame& B, double W)
	{
		Frame F;
		F.MouthOpen = Lerp(A.MouthOpen, B.MouthOpen, W);
		F.MouthAlong = Lerp(A.MouthAlong, B.MouthAlong, W);
		F.SwirlRate = Lerp(A.SwirlRate, B.SwirlRate, W);
		F.Glow = Lerp(A.Glow, B.Glow, W);
		F.Lensing = Lerp(A.Lensing, B.Lensing, W);
		F.ThroatDepth = Lerp(A.ThroatDepth, B.ThroatDepth, W);
		F.Light = Lerp(A.Light, B.Light, W);
		F.FovAdd = Lerp(A.FovAdd, B.FovAdd, W);
		F.Shake = Lerp(A.Shake, B.Shake, W);
		F.Fringe = Lerp(A.Fringe, B.Fringe, W);
		F.Vignette = Lerp(A.Vignette, B.Vignette, W);
		F.Flash = Lerp(A.Flash, B.Flash, W);
		F.Tunnel = Lerp(A.Tunnel, B.Tunnel, W);
		F.TunnelSpeed = Lerp(A.TunnelSpeed, B.TunnelSpeed, W);
		return F;
	}

	/** A cancelled charge: whatever was showing (From) collapses to rest; the mouth stays where it was. */
	inline Frame EvaluateCollapse(double Seconds, const Frame& From, const Timing& Tm)
	{
		Frame Rest;
		Rest.MouthAlong = From.MouthAlong;
		const double W = EaseInCubic(Seconds / (Tm.Collapse > 0.05 ? Tm.Collapse : 0.05));
		Frame F = Blend(From, Rest, W);
		F.Light += 0.4 * From.Light * Bump(0.0, 0.5, Seconds / (Tm.Collapse > 0.05 ? Tm.Collapse : 0.05)); // last gasp
		return F;
	}

	inline double ActLength(Act A, const Timing& Tm)
	{
		switch (A)
		{
		case Act::Charge: return Tm.Charge;
		case Act::Transit: return Tm.Transit;
		case Act::Exit: return Tm.Exit;
		case Act::Collapse: return Tm.Collapse;
		default: return 0.0;
		}
	}

	inline Frame Evaluate(Act A, double Seconds, const Timing& Tm, const Frame& CollapseFrom = Frame())
	{
		switch (A)
		{
		case Act::Charge: return EvaluateCharge(Seconds, Tm);
		case Act::Transit: return EvaluateTransit(Seconds, Tm);
		case Act::Exit: return EvaluateExit(Seconds, Tm);
		case Act::Collapse: return EvaluateCollapse(Seconds, CollapseFrom, Tm);
		default: return Frame();
		}
	}

	/** Seconds into Transit at which the jump itself happens (under the flash peak). */
	inline double TeleportSeconds(const Timing& Tm) { return Tm.TeleportAt * Tm.Transit; }

	// --- Camera shake -------------------------------------------------------------------------

	struct ShakeAngles
	{
		double Pitch = 0.0, Yaw = 0.0, Roll = 0.0; // degrees
	};

	/**
	 * Deterministic, smooth hand-held shake: three incommensurate sines per axis (no repeats you can
	 * see), a low rumble plus a faster buzz that grows with amplitude. |angle| <= MaxDeg·Amplitude.
	 */
	inline ShakeAngles Shake(double TimeSeconds, double Amplitude, double MaxDeg = 1.4)
	{
		const double A = Clamp01(Amplitude) * MaxDeg;
		const double Buzz = Clamp01(Amplitude);
		auto Axis = [TimeSeconds, Buzz](double F0, double F1, double F2, double P)
		{
			// Weights sum to 1 so the bound holds.
			const double Low = 0.55 * std::sin(TimeSeconds * F0 + P) + 0.25 * std::sin(TimeSeconds * F1 + 1.7 * P);
			const double High = 0.2 * std::sin(TimeSeconds * F2 + 2.3 * P);
			return (Low + High * Buzz) / (0.8 + 0.2 * Buzz);
		};
		ShakeAngles S;
		S.Pitch = A * Axis(7.3, 13.1, 41.7, 0.3);
		S.Yaw = A * Axis(6.1, 11.9, 37.3, 1.9);
		S.Roll = 0.6 * A * Axis(5.3, 9.7, 29.9, 4.1);
		return S;
	}
} // namespace AV::Saucer::WormholeFx
