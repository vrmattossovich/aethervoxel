// Copyright AetherVoxel. All rights reserved.
//
// AVCoordinates.h — the coordinate tiers.
//
//   Tier        Type                                   Origin                     Notes
//   ---------   ------------------------------------   ------------------------   -------------------------------
//   Universe    UniversePos: int64 sector + double     galactic / system root     unbounded, exact across sectors
//   System      DVec3 (double, m)                      star (system barycentre)   +-10 AU at ~0.3 mm resolution
//   Frame-local DVec3 (double, m)                      active body/ship centre    rotating with the body
//   Engine      DVec3 (double, m)                      Frame-local minus rebase   what UE world space holds
//   Render      float, camera-relative                 camera                     Unreal does this tier for us
//
// Precision of a double is |x| * 2^-52 (about 2.2e-16 relative). At 5e5 m (planet radius)
// that is ~1e-10 m; at 1.5e12 m (10 AU) ~3e-4 m. Physics and rendering therefore never run
// in System or Universe coordinates directly: they run in a body frame near its origin.

#pragma once

#include "AVMath.h"

namespace AV
{
	/** Edge length of one universe sector: 2^40 m (~1.1e12 m, ~7.35 AU). A power of two keeps
	 *  sector <-> offset arithmetic exact for offsets that are representable doubles. */
	constexpr double UniverseSectorSize = 1099511627776.0; // 2^40
	constexpr double UniverseSectorHalf = UniverseSectorSize * 0.5;

	/**
	 * Unbounded position: integer sector index plus a double offset inside the sector.
	 * Invariant after Normalize(): every offset component lies in [-Half, +Half).
	 */
	struct UniversePos
	{
		int64_t SX = 0, SY = 0, SZ = 0;
		DVec3 Offset;

		static UniversePos FromMetres(const DVec3& Metres)
		{
			UniversePos P;
			P.Offset = Metres;
			P.Normalize();
			return P;
		}

		void Normalize()
		{
			NormalizeAxis(SX, Offset.X);
			NormalizeAxis(SY, Offset.Y);
			NormalizeAxis(SZ, Offset.Z);
		}

		UniversePos& operator+=(const DVec3& Delta)
		{
			Offset += Delta;
			Normalize();
			return *this;
		}

		/** Exact-as-possible difference (this - Other) in metres. Sector deltas are combined
		 *  first so two nearby points far from the root lose no precision. */
		DVec3 Minus(const UniversePos& Other) const
		{
			return {
				static_cast<double>(SX - Other.SX) * UniverseSectorSize + (Offset.X - Other.Offset.X),
				static_cast<double>(SY - Other.SY) * UniverseSectorSize + (Offset.Y - Other.Offset.Y),
				static_cast<double>(SZ - Other.SZ) * UniverseSectorSize + (Offset.Z - Other.Offset.Z)};
		}

	private:
		static void NormalizeAxis(int64_t& Sector, double& Off)
		{
			if (Off >= -UniverseSectorHalf && Off < UniverseSectorHalf)
			{
				return;
			}
			const double Shift = std::floor((Off + UniverseSectorHalf) / UniverseSectorSize);
			Sector += static_cast<int64_t>(Shift);
			Off -= Shift * UniverseSectorSize;
		}
	};

	/** Camera-relative render position: subtract in double, then narrow to float. */
	struct FVec3f { float X, Y, Z; };
	inline FVec3f ToRenderRelative(const DVec3& WorldPos, const DVec3& CameraPos)
	{
		const DVec3 D = WorldPos - CameraPos;
		return {static_cast<float>(D.X), static_cast<float>(D.Y), static_cast<float>(D.Z)};
	}

	/**
	 * Floating-origin rebasing inside the active frame.
	 *
	 *   FrameLocal = RebaseOrigin + EnginePos
	 *
	 * When the focus (player/vehicle) is further than Threshold from the engine origin, the
	 * origin jumps by a shift snapped to Snap metres. Snap is a power of two so that the shift
	 * and the resulting engine coordinates stay exactly representable for typical magnitudes.
	 */
	struct RebaseState
	{
		DVec3 RebaseOrigin; // frame-local position of the engine origin

		DVec3 EngineToFrame(const DVec3& EnginePos) const { return RebaseOrigin + EnginePos; }
		DVec3 FrameToEngine(const DVec3& FramePos) const { return FramePos - RebaseOrigin; }
	};

	/** Returns the shift (in engine space) to apply, or zero when no rebase is needed.
	 *  Callers move every engine-space actor by -Shift and add Shift to RebaseOrigin. */
	inline DVec3 ComputeRebaseShift(const DVec3& FocusEnginePos, double Threshold, double Snap)
	{
		if (FocusEnginePos.LengthSquared() <= Threshold * Threshold)
		{
			return {};
		}
		auto SnapAxis = [Snap](double V) { return std::round(V / Snap) * Snap; };
		return {SnapAxis(FocusEnginePos.X), SnapAxis(FocusEnginePos.Y), SnapAxis(FocusEnginePos.Z)};
	}

	inline void ApplyRebase(RebaseState& State, const DVec3& Shift)
	{
		State.RebaseOrigin += Shift;
	}
} // namespace AV
