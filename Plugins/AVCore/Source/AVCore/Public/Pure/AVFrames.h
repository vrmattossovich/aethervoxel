// Copyright AetherVoxel. All rights reserved.
//
// AVFrames.h — reference frames and frame handoff.
//
// A FrameState describes a child frame relative to its parent (the System frame for bodies,
// a body or ship for sub-frames), with all quantities expressed in PARENT axes:
//
//   Origin          position of the child origin            [m]
//   Velocity        velocity of the child origin            [m/s]
//   Orientation     rotation child axes -> parent axes      (unit quaternion)
//   AngularVelocity spin of the child axes                  [rad/s], parent axes
//
// Kinematics (r = Orientation applied to the local position):
//
//   P_parent = Origin + r
//   V_parent = Velocity + R(v_local) + w x r
//
// and the exact inverse. The "w x r" term is what makes a point resting on a spinning planet
// move at w*R in the System frame, and what produces Coriolis/centrifugal effects when a ship
// crosses from one frame to another.

#pragma once

#include "AVMath.h"

namespace AV
{
	struct KinematicState
	{
		DVec3 Position;
		DVec3 Velocity;
	};

	struct FrameState
	{
		DVec3 Origin;
		DVec3 Velocity;
		DQuat Orientation;
		DVec3 AngularVelocity;

		KinematicState ToParent(const KinematicState& Local) const
		{
			const DVec3 R = Orientation.Rotate(Local.Position);
			return {Origin + R, Velocity + Orientation.Rotate(Local.Velocity) + Cross(AngularVelocity, R)};
		}

		KinematicState FromParent(const KinematicState& Parent) const
		{
			const DVec3 R = Parent.Position - Origin;
			const DVec3 RelVel = Parent.Velocity - Velocity - Cross(AngularVelocity, R);
			return {Orientation.Unrotate(R), Orientation.Unrotate(RelVel)};
		}

		/** Orientation-only conversions, for directions (gravity, thrust, normals). */
		DVec3 DirectionToParent(const DVec3& D) const { return Orientation.Rotate(D); }
		DVec3 DirectionFromParent(const DVec3& D) const { return Orientation.Unrotate(D); }
	};

	/**
	 * Re-express a state from frame A to frame B, both children of the same parent
	 * (e.g. planet -> moon, both relative to the System frame). This is the core of an SOI
	 * handoff; the caller applies it to every simulated body in one tick.
	 */
	inline KinematicState TransferState(const KinematicState& InA, const FrameState& A, const FrameState& B)
	{
		return B.FromParent(A.ToParent(InA));
	}

	/** Spin description of a celestial body. */
	struct BodySpin
	{
		double RotationPeriod = 86400.0; // sidereal, seconds; <= 0 means non-rotating
		double PhaseAtEpoch = 0.0;        // radians at t = 0
		DQuat AxialTilt;                  // rotates body +Z (spin axis) into parent axes

		DQuat OrientationAt(double T) const
		{
			if (RotationPeriod <= 0.0)
			{
				return AxialTilt;
			}
			const double Angle = PhaseAtEpoch + TwoPi * std::fmod(T / RotationPeriod, 1.0);
			return AxialTilt * DQuat::FromAxisAngle({0, 0, 1}, Angle);
		}

		DVec3 AngularVelocity() const
		{
			if (RotationPeriod <= 0.0)
			{
				return {};
			}
			return AxialTilt.Rotate({0, 0, TwoPi / RotationPeriod});
		}
	};

	/** Build the rotating body frame from an origin trajectory sample and a spin model. */
	inline FrameState MakeBodyFrame(const KinematicState& OriginInParent, const BodySpin& Spin, double T)
	{
		return {OriginInParent.Position, OriginInParent.Velocity, Spin.OrientationAt(T), Spin.AngularVelocity()};
	}

	/** Circular orbit in the parent's XY plane. Stand-in for Keplerian rails until WS6 lands. */
	struct CircularOrbit
	{
		DVec3 Centre;
		double Radius = 0.0;
		double Period = 1.0;
		double PhaseAtEpoch = 0.0;

		KinematicState At(double T) const
		{
			const double N = TwoPi / Period;
			const double A = PhaseAtEpoch + N * T;
			const double C = std::cos(A), S = std::sin(A);
			return {Centre + DVec3{Radius * C, Radius * S, 0.0}, {-Radius * N * S, Radius * N * C, 0.0}};
		}
	};

	constexpr double GravitationalConstant = 6.67430e-11; // m^3 kg^-1 s^-2

	/** Mass implied by a designed surface gravity: M = g R^2 / G. */
	constexpr double MassFromSurfaceGravity(double SurfaceGravity, double Radius)
	{
		return SurfaceGravity * Radius * Radius / GravitationalConstant;
	}

	/** Period of a circular orbit of radius A around mass M: 2 pi sqrt(A^3 / (G M)). */
	inline double CircularOrbitPeriod(double A, double ParentMass)
	{
		return TwoPi * std::sqrt(A * A * A / (GravitationalConstant * ParentMass));
	}

	/** Laplace sphere-of-influence radius: a * (m / M)^(2/5). */
	inline double SphereOfInfluenceRadius(double SemiMajorAxis, double BodyMass, double ParentMass)
	{
		return SemiMajorAxis * std::pow(BodyMass / ParentMass, 0.4);
	}
	// --- Vehicles that stay on their own body ---------------------------------------------------------

	/** What a frame handoff does with one anchor (see BodyResidency). */
	enum class BodyMove : uint8_t
	{
		Travel,   // re-expressed in the new frame: the focus, what it carries, and anything not bound to a body
		Leave,    // stays behind on its body: hidden, frozen, its body-local pose kept
		Return,   // was away, and the new frame is its body: put back where it stood
		StayAway, // was away, and the new frame is yet another body: nothing changes
	};

	/**
	 * A parked vehicle belongs to the body it stands on. When the player leaves for another body
	 * without it, re-expressing it in the new frame would put it somewhere in space (it then falls or
	 * drifts away), so it stays behind until the player comes back. The vehicle the player rides
	 * (the focus) always travels and takes the new body as its own.
	 * Id is any comparable body id (FName in the game).
	 */
	template <typename Id>
	inline BodyMove BodyResidency(bool bStaysOnBody, bool bCarriesPlayer, bool bAway, const Id& Body, const Id& From, const Id& To)
	{
		if (bCarriesPlayer || !bStaysOnBody)
		{
			return BodyMove::Travel;
		}
		if (bAway)
		{
			return Body == To ? BodyMove::Return : BodyMove::StayAway;
		}
		return (Body == From && To != From) ? BodyMove::Leave : BodyMove::Travel;
	}
} // namespace AV
