// Copyright AetherVoxel. All rights reserved.
//
// AVCoreConversions.h — the one place where Unreal types meet the pure double layer.
//
// Unreal world units are centimetres; the pure layer is metres. Every conversion between
// FVector/FQuat and AV::DVec3/AV::DQuat goes through these helpers so the factor of 100 can
// never be applied twice or forgotten.

#pragma once

#include "CoreMinimal.h"
#include "Pure/AVMath.h"
#include "Pure/AVFrames.h"

namespace AV
{
	constexpr double MetresToUU = 100.0;
	constexpr double UUToMetres = 0.01;

	FORCEINLINE DVec3 ToMetres(const FVector& UU) { return {UU.X * UUToMetres, UU.Y * UUToMetres, UU.Z * UUToMetres}; }
	FORCEINLINE FVector ToUU(const DVec3& M) { return FVector(M.X * MetresToUU, M.Y * MetresToUU, M.Z * MetresToUU); }

	/** Directions and unit-free vectors (no scaling). */
	FORCEINLINE DVec3 ToDVec(const FVector& V) { return {V.X, V.Y, V.Z}; }
	FORCEINLINE FVector ToFVector(const DVec3& V) { return FVector(V.X, V.Y, V.Z); }

	FORCEINLINE DQuat ToDQuat(const FQuat& Q) { return {Q.W, Q.X, Q.Y, Q.Z}; }
	FORCEINLINE FQuat ToFQuat(const DQuat& Q) { return FQuat(Q.X, Q.Y, Q.Z, Q.W); }

	FORCEINLINE KinematicState ToKinematicMetres(const FVector& PosUU, const FVector& VelUU)
	{
		return {ToMetres(PosUU), ToMetres(VelUU)};
	}
} // namespace AV
