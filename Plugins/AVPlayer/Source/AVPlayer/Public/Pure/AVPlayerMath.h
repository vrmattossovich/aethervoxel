// Copyright AetherVoxel. All rights reserved.
//
// AVPlayerMath.h — engine-independent math behind the on-foot player (WS4).
//
// Plain C++17 on top of AVCore's Pure layer, so it compiles and is tested without Unreal
// (Plugins/AVPlayer/Tests/PlayerMathTests) and inside the editor (AetherVoxel.Player.*).
//
// Contents
//   GravityBasis       Parallel-transported body frame: "up" follows gravity, heading never snaps.
//   CriticalSpring     Exact critically damped spring (frame-rate independent).
//   DampedSpring       Under/over-damped spring with fixed sub-steps (landing dip, bob, sway).
//   JumpAssist         Coyote time + jump buffer as one small timer machine.
//   SelectMoveState    Movement state priorities with a zero-g hysteresis band.
//   Suit               Oxygen reserve and readouts from an environment sample.
//
// Conventions: Unreal axes (X forward, Y right, Z up) for the body-local basis, SI units,
// radians. Quaternions as in AVMath.h (Hamilton, active rotation).

#pragma once

#include "Pure/AVMath.h"

#include <cmath>
#include <cstdint>
#include <limits>

namespace AV::Player
{
	constexpr double StandardGravity = 9.80665; // m/s^2, 1 g for readouts
	constexpr double Infinity = std::numeric_limits<double>::infinity();

	inline double Clamp(double V, double Lo, double Hi) { return V < Lo ? Lo : (V > Hi ? Hi : V); }

	// --- Rotations ---------------------------------------------------------------------------

	/**
	 * Shortest-arc rotation taking unit vector A onto unit vector B.
	 * q = normalize(1 + A.B, A x B). Antiparallel inputs pick any axis perpendicular to A, which
	 * is the only case without a unique answer (standing exactly upside down after a teleport).
	 */
	inline DQuat MinimalRotation(const DVec3& A, const DVec3& B)
	{
		// (1 + d, A x B) is well conditioned everywhere except near d = -1, so identical and
		// nearly identical inputs need no special case (an early "return identity" would drop
		// the sub-1e-8 rotations that a 60 Hz walk on a 500 km world consists of).
		const double D = Dot(A, B);
		if (D <= -1.0 + 1e-12)
		{
			DVec3 Axis = Cross(A, DVec3{1.0, 0.0, 0.0});
			if (Axis.LengthSquared() < 1e-12)
			{
				Axis = Cross(A, DVec3{0.0, 1.0, 0.0});
			}
			return DQuat::FromAxisAngle(Axis, Pi);
		}
		const DVec3 C = Cross(A, B);
		return DQuat{1.0 + D, C.X, C.Y, C.Z}.Normalized();
	}

	/** Angle in radians between two unit vectors, robust near 0 and pi. */
	inline double AngleBetween(const DVec3& A, const DVec3& B)
	{
		return std::atan2(Cross(A, B).Length(), Dot(A, B));
	}

	/**
	 * Rotate unit vector From toward unit vector To by at most MaxAngle radians, along the
	 * great circle. Used for camera "up" smoothing when gravity changes abruptly.
	 */
	inline DVec3 RotateTowards(const DVec3& From, const DVec3& To, double MaxAngle)
	{
		const double Angle = AngleBetween(From, To);
		if (Angle <= MaxAngle || Angle < 1e-12)
		{
			return To;
		}
		DVec3 Axis = Cross(From, To);
		if (Axis.LengthSquared() < 1e-24)
		{
			Axis = Cross(From, std::fabs(From.X) < 0.9 ? DVec3{1.0, 0.0, 0.0} : DVec3{0.0, 1.0, 0.0});
		}
		return DQuat::FromAxisAngle(Axis, MaxAngle).Rotate(From).Normalized();
	}

	/**
	 * The body frame of a character standing on a curved world.
	 *
	 * Orientation maps body-local axes (X forward, Y right, Z up) to engine axes. When gravity
	 * changes direction, the frame is parallel-transported: rotated by the minimal rotation that
	 * carries the old up onto the new one. That rotation has no component about "up", so the
	 * player's heading is preserved exactly — walking a great circle never twists the view, and
	 * there is no pole singularity (unlike a frame built from a fixed world reference axis).
	 * Yaw is folded into the orientation, so only pitch is stored separately.
	 */
	struct GravityBasis
	{
		DQuat Orientation = DQuat::Identity();

		DVec3 Forward() const { return Orientation.Rotate(DVec3{1.0, 0.0, 0.0}); }
		DVec3 Right() const { return Orientation.Rotate(DVec3{0.0, 1.0, 0.0}); }
		DVec3 Up() const { return Orientation.Rotate(DVec3{0.0, 0.0, 1.0}); }

		/** Carry the frame so Up() == NewUp (unit). Heading changes only as much as it must. */
		void Transport(const DVec3& NewUp)
		{
			Orientation = (MinimalRotation(Up(), NewUp) * Orientation).Normalized();
		}

		/** Turn about the local up axis. Positive = turn right (Unreal yaw convention). */
		void AddYaw(double Radians)
		{
			Orientation = (Orientation * DQuat::FromAxisAngle(DVec3{0.0, 0.0, 1.0}, Radians)).Normalized();
		}

		/** View orientation for a pitch (positive = look up) on top of the body frame. */
		DQuat ViewOrientation(double PitchRadians) const
		{
			return Orientation * DQuat::FromAxisAngle(DVec3{0.0, 1.0, 0.0}, -PitchRadians);
		}

		/** Re-seed from an arbitrary orientation (after a teleport or handoff), then align up. */
		static GravityBasis FromOrientation(const DQuat& Q, const DVec3& Up)
		{
			GravityBasis B;
			B.Orientation = Q.Normalized();
			B.Transport(Up);
			return B;
		}
	};

	// --- Springs -----------------------------------------------------------------------------

	/**
	 * Critically damped spring, solved exactly:
	 *   y = x - target;  x(t) = target + (y0 + (v0 + w y0) t) e^{-wt};  v(t) = (v0 - w (v0 + w y0) t) e^{-wt}
	 * Any frame rate gives the same trajectory. Omega (rad/s) sets the response; settle time is
	 * roughly 4.6 / Omega to 1%.
	 */
	template <typename T>
	struct CriticalSpring
	{
		T Value{};
		T Velocity{};

		void Step(const T& Target, double Omega, double Dt)
		{
			const T Y = Value - Target;
			const double E = std::exp(-Omega * Dt);
			const T Tmp = (Velocity + Y * Omega) * Dt;
			Value = Target + (Y + Tmp) * E;
			Velocity = (Velocity - Tmp * Omega) * E;
		}
	};

	/**
	 * Damped harmonic spring x'' = -w^2 (x - target) - 2 z w x', integrated semi-implicitly at a
	 * fixed internal step (<= MaxSubstep), so it stays stable and near frame-rate independent
	 * for any z. z < 1 gives the small overshoot that makes a landing dip feel physical.
	 */
	template <typename T>
	struct DampedSpring
	{
		T Value{};
		T Velocity{};
		static constexpr double MaxSubstep = 1.0 / 240.0;

		void Step(const T& Target, double Omega, double Zeta, double Dt)
		{
			if (Dt <= 0.0)
			{
				return;
			}
			const int Steps = static_cast<int>(std::ceil(Dt / MaxSubstep));
			const double H = Dt / static_cast<double>(Steps);
			for (int I = 0; I < Steps; ++I)
			{
				const T Accel = (Target - Value) * (Omega * Omega) - Velocity * (2.0 * Zeta * Omega);
				Velocity = Velocity + Accel * H;
				Value = Value + Velocity * H;
			}
		}

		void AddImpulse(const T& DeltaVelocity) { Velocity = Velocity + DeltaVelocity; }
	};

	// --- Jump assist ------------------------------------------------------------------------

	/**
	 * Coyote time (jump shortly after walking off a ledge) and jump buffering (press shortly
	 * before landing) in one machine. The character calls Tick() every frame with its grounded
	 * state, PressJump() on input, and asks ShouldJump(); when it fires the jump it calls
	 * ConsumeJump() so neither window can grant a second jump.
	 */
	struct JumpAssist
	{
		double CoyoteTime = 0.12;
		double BufferTime = 0.15;

		double SinceGrounded = Infinity;
		double SincePressed = Infinity;
		bool bJumpedSinceGrounded = false;

		void Tick(double Dt, bool bGrounded)
		{
			SincePressed += Dt;
			if (bGrounded)
			{
				SinceGrounded = 0.0;
				bJumpedSinceGrounded = false;
			}
			else
			{
				SinceGrounded += Dt;
			}
		}

		void PressJump() { SincePressed = 0.0; }

		bool CanCoyoteJump() const { return !bJumpedSinceGrounded && SinceGrounded <= CoyoteTime; }
		bool HasBufferedJump() const { return SincePressed <= BufferTime; }

		/** Grounded: any buffered press fires. Airborne: only inside the coyote window. */
		bool ShouldJump(bool bGrounded) const
		{
			return HasBufferedJump() && (bGrounded || CanCoyoteJump());
		}

		void ConsumeJump()
		{
			bJumpedSinceGrounded = true;
			SincePressed = Infinity;
			SinceGrounded = Infinity;
		}
	};

	// --- Movement state ----------------------------------------------------------------------

	enum class MoveState : uint8_t
	{
		Grounded,
		Airborne,
		Swimming,
		ZeroG,
		Seated,
		Ladder,
	};

	struct MoveStateInputs
	{
		bool bSeated = false;
		bool bOnLadder = false;
		bool bInWater = false;
		bool bGrounded = false;
		double GravityMagnitude = StandardGravity; // m/s^2
	};

	struct ZeroGThresholds
	{
		double Enter = 0.05; // m/s^2: below this, airborne players switch to suit thrusters
		double Exit = 0.15;  // m/s^2: above this, gravity takes over again
	};

	/**
	 * Priority: Seated > Ladder > Swimming > ZeroG > Grounded > Airborne. ZeroG uses a hysteresis
	 * band so a player hovering at the threshold altitude does not flicker between modes, and
	 * is never entered while standing on the ground (a microgravity asteroid still has a floor).
	 */
	inline MoveState SelectMoveState(MoveState Current, const MoveStateInputs& In, const ZeroGThresholds& Z = {})
	{
		if (In.bSeated)
		{
			return MoveState::Seated;
		}
		if (In.bOnLadder)
		{
			return MoveState::Ladder;
		}
		if (In.bInWater)
		{
			return MoveState::Swimming;
		}
		const bool bWasZeroG = Current == MoveState::ZeroG;
		if (bWasZeroG ? In.GravityMagnitude < Z.Exit : (!In.bGrounded && In.GravityMagnitude < Z.Enter))
		{
			return MoveState::ZeroG;
		}
		return In.bGrounded ? MoveState::Grounded : MoveState::Airborne;
	}

	// --- Suit -------------------------------------------------------------------------------

	struct SuitParams
	{
		double O2CapacitySeconds = 1800.0;     // full reserve, in seconds at resting consumption
		double MinBreathablePressurePa = 50000.0;
		double RefillRate = 60.0;              // reserve-seconds gained per second in breathable air
		double ComfortMinK = 253.15;           // -20 C
		double ComfortMaxK = 318.15;           // +45 C
		double O2WarningFraction = 0.2;
		double MaxDepthM = 300.0;              // rated depth of the suit under water
		double DepthWarningFraction = 0.8;     // warn past this fraction of the rating
	};

	/** The helmet's relation to open water (from IAVWaterQuery at the eye). */
	struct SuitWater
	{
		bool bSubmerged = false;
		double DepthM = 0.0;        // helmet depth below the surface
		double Density = 1025.0;    // kg/m^3
	};

	struct SuitReadoutValues
	{
		double GravityG = 0.0;
		double PressureKPa = 0.0;
		double TemperatureC = 0.0;
		double O2Fraction = 1.0;
		double O2SecondsRemaining = 0.0;
		bool bBreathable = true;
		bool bHelmetSealed = false;
		bool bO2Warning = false;
		bool bTemperatureWarning = false;
		bool bSubmerged = false;
		double DepthM = 0.0;
		double MaxDepthM = 0.0;
		bool bDepthWarning = false;
	};

	struct SuitState
	{
		double O2Seconds = 1800.0;

		/**
		 * Advance the reserve by Dt and produce readouts. Exertion scales consumption (1 = rest,
		 * ~1.6 sprinting). The helmet seals itself whenever the outside air is not breathable, and
		 * under water, where the reserve drains and the pressure readout includes the water column
		 * (p = p_air + rho g d).
		 */
		SuitReadoutValues Step(const SuitParams& P, double GravityMs2, double PressurePa, double TemperatureK, double Dt, double Exertion,
			const SuitWater& Water = SuitWater())
		{
			SuitReadoutValues R;
			const bool bUnder = Water.bSubmerged;
			const double Depth = bUnder ? (Water.DepthM > 0.0 ? Water.DepthM : 0.0) : 0.0;
			const double Ambient = PressurePa + (bUnder ? Water.Density * GravityMs2 * Depth : 0.0);
			R.bBreathable = !bUnder && PressurePa >= P.MinBreathablePressurePa;
			R.bHelmetSealed = !R.bBreathable;
			R.bSubmerged = bUnder;
			R.DepthM = Depth;
			R.MaxDepthM = P.MaxDepthM;
			R.bDepthWarning = bUnder && Depth > P.MaxDepthM * P.DepthWarningFraction;
			const double Burn = Exertion > 0.0 ? Exertion : 0.0;
			if (R.bBreathable)
			{
				O2Seconds += P.RefillRate * Dt;
			}
			else
			{
				O2Seconds -= Burn * Dt;
			}
			O2Seconds = Clamp(O2Seconds, 0.0, P.O2CapacitySeconds);

			R.GravityG = GravityMs2 / StandardGravity;
			R.PressureKPa = Ambient / 1000.0;
			R.TemperatureC = TemperatureK - 273.15;
			R.O2Fraction = P.O2CapacitySeconds > 0.0 ? O2Seconds / P.O2CapacitySeconds : 0.0;
			// Seconds left if sealed from now on at the current exertion (finite, HUD-friendly).
			R.O2SecondsRemaining = O2Seconds / (Burn > 1e-6 ? Burn : 1.0);
			R.bO2Warning = !R.bBreathable && R.O2Fraction <= P.O2WarningFraction;
			R.bTemperatureWarning = TemperatureK < P.ComfortMinK || TemperatureK > P.ComfortMaxK;
			return R;
		}
	};

	// --- Soft ground --------------------------------------------------------------------------

	/** What loose ground does to a walker: how far the boots go in, and how much of the speed is left. */
	struct GroundFeel
	{
		double SinkM = 0.0;       // the body stands this much lower than the untouched surface
		double SpeedFactor = 1.0; // of the walking or running speed
	};

	/**
	 * SnowM, GranularM: loose layer depth (m). TraceM: depth already trodden right here (m), which is
	 * firmer. PressureKPa: boot pressure. Sinking follows the footprint model (AVSurfaceTrails.h):
	 * snow compacts under little pressure, sand and mud need more.
	 *   Speed: hip-deep steps cost most in snow; dry sand gives way under the push-off; mud holds the
	 *   boot. Trodden ground gives half of the loss back.
	 */
	inline GroundFeel WalkOn(double SnowM, double GranularM, double TraceM, bool bMud, double PressureKPa)
	{
		GroundFeel F;
		const double Snow = Clamp(SnowM, 0.0, 0.6), Loose = Clamp(GranularM, 0.0, 0.3), P = Clamp(PressureKPa, 0.0, 1000.0);
		const double SnowSink = Snow * (0.35 + 0.65 * (1.0 - std::exp(-P / 15.0)));
		const double LooseSink = Loose * Clamp(P / 40.0, 0.25, 1.0);
		F.SinkM = Clamp(0.9 * (SnowSink > LooseSink ? SnowSink : LooseSink), 0.0, 0.35);
		const double SnowLoss = Clamp(Snow * 1.4, 0.0, 0.45);
		const double LooseLoss = Clamp(Loose * (bMud ? 3.5 : 2.2), 0.0, 0.4);
		double Loss = SnowLoss > LooseLoss ? SnowLoss : LooseLoss;
		if (F.SinkM > 1.0e-3)
		{
			Loss *= 1.0 - 0.5 * Clamp(TraceM / F.SinkM, 0.0, 1.0);
		}
		F.SpeedFactor = 1.0 - Loss;
		return F;
	}

	// --- Ladder -----------------------------------------------------------------------------

	/** Parameter t of the closest point on segment [A, B] to P, unclamped (t<0 below, t>1 above). */
	inline double SegmentParameter(const DVec3& A, const DVec3& B, const DVec3& P)
	{
		const DVec3 AB = B - A;
		const double L2 = AB.LengthSquared();
		return L2 > 0.0 ? Dot(P - A, AB) / L2 : 0.0;
	}
} // namespace AV::Player
