// Copyright AetherVoxel. All rights reserved.
//
// AVMath.h — engine-independent double-precision vector/quaternion math.
//
// Everything under Public/Pure/ is plain C++17 with no Unreal includes so it can be
// compiled and tested outside the engine (see Tools/CoreMathTests). Unreal-facing code
// converts to/from FVector/FQuat at the boundary (AVCoreConversions.h).
//
// Conventions
//   * Units are SI: metres, seconds, radians, kilograms.
//   * Right-handed, Z-up for body frames (spin axis = +Z before axial tilt is applied).
//   * Quaternions are unit, Hamilton convention, and rotate vectors actively: v' = q v q*.

#pragma once

#include <cmath>
#include <cstdint>

namespace AV
{
	constexpr double Pi = 3.14159265358979323846;
	constexpr double TwoPi = 2.0 * Pi;

	struct DVec3
	{
		double X = 0.0, Y = 0.0, Z = 0.0;

		constexpr DVec3() = default;
		constexpr DVec3(double InX, double InY, double InZ) : X(InX), Y(InY), Z(InZ) {}

		constexpr DVec3 operator+(const DVec3& O) const { return {X + O.X, Y + O.Y, Z + O.Z}; }
		constexpr DVec3 operator-(const DVec3& O) const { return {X - O.X, Y - O.Y, Z - O.Z}; }
		constexpr DVec3 operator-() const { return {-X, -Y, -Z}; }
		constexpr DVec3 operator*(double S) const { return {X * S, Y * S, Z * S}; }
		constexpr DVec3 operator/(double S) const { return {X / S, Y / S, Z / S}; }
		DVec3& operator+=(const DVec3& O) { X += O.X; Y += O.Y; Z += O.Z; return *this; }
		DVec3& operator-=(const DVec3& O) { X -= O.X; Y -= O.Y; Z -= O.Z; return *this; }

		double Length() const { return std::sqrt(X * X + Y * Y + Z * Z); }
		constexpr double LengthSquared() const { return X * X + Y * Y + Z * Z; }
		DVec3 Normalized() const
		{
			const double L = Length();
			return L > 0.0 ? *this / L : DVec3{};
		}
	};

	constexpr DVec3 operator*(double S, const DVec3& V) { return V * S; }
	constexpr double Dot(const DVec3& A, const DVec3& B) { return A.X * B.X + A.Y * B.Y + A.Z * B.Z; }
	constexpr DVec3 Cross(const DVec3& A, const DVec3& B)
	{
		return {A.Y * B.Z - A.Z * B.Y, A.Z * B.X - A.X * B.Z, A.X * B.Y - A.Y * B.X};
	}

	struct DQuat
	{
		double W = 1.0, X = 0.0, Y = 0.0, Z = 0.0;

		constexpr DQuat() = default;
		constexpr DQuat(double InW, double InX, double InY, double InZ) : W(InW), X(InX), Y(InY), Z(InZ) {}

		static constexpr DQuat Identity() { return {}; }

		/** Rotation of Angle radians about a (not necessarily unit) axis. */
		static DQuat FromAxisAngle(const DVec3& Axis, double Angle)
		{
			const DVec3 N = Axis.Normalized();
			const double H = 0.5 * Angle;
			const double S = std::sin(H);
			return {std::cos(H), N.X * S, N.Y * S, N.Z * S};
		}

		constexpr DQuat Conjugate() const { return {W, -X, -Y, -Z}; }

		/** Hamilton product: (this * O) applies O first, then this. */
		constexpr DQuat operator*(const DQuat& O) const
		{
			return {
				W * O.W - X * O.X - Y * O.Y - Z * O.Z,
				W * O.X + X * O.W + Y * O.Z - Z * O.Y,
				W * O.Y - X * O.Z + Y * O.W + Z * O.X,
				W * O.Z + X * O.Y - Y * O.X + Z * O.W};
		}

		DQuat Normalized() const
		{
			const double L = std::sqrt(W * W + X * X + Y * Y + Z * Z);
			return L > 0.0 ? DQuat{W / L, X / L, Y / L, Z / L} : DQuat{};
		}

		/** Rotate a vector: v' = v + 2w(q x v) + 2 q x (q x v), with q the vector part. */
		constexpr DVec3 Rotate(const DVec3& V) const
		{
			const DVec3 Q{X, Y, Z};
			const DVec3 T = Cross(Q, V) * 2.0;
			return V + T * W + Cross(Q, T);
		}

		constexpr DVec3 Unrotate(const DVec3& V) const { return Conjugate().Rotate(V); }
	};
} // namespace AV
