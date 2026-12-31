// Copyright AetherVoxel. All rights reserved.
//
// AVSurfaceTrails.h — deformable snow, sand and trampled grass as a pure model (no Unreal), tested in CI.
//
// What it does
//   Feet, wheels, landing pads, skids and downwash leave imprints ("stamps") on the ground. Each
//   stamp is kept in a log in the body's frame (frame-local metres), so a trail is still there when
//   you walk back to it, and rasterised into a few camera-following grids ("cascades") that the
//   terrain and grass materials sample. Nothing is ever baked into the voxel terrain: the visible
//   depression is a material effect (normal, parallax, colour) driven by the grid.
//
// Refill without per-texel updates
//   Snow refills from snowfall, drifting and melt; sand from wind-blown saltation. Both are global
//   monotonic "fill clocks" (metres of fill since the session began, at the camera):
//       SnowClock += (snowfall + drift + melt) dt,   SandClock += (saltation + rain) dt.
//   A texel stores clock-at-stamp + depth, so the depth still visible is simply
//       max(0, Texel.R - SnowClock) + max(0, Texel.G - SandClock),
//   evaluated in the shader. A trail made in a blizzard fills in by itself; one on an airless moon
//   (no wind, no snow: both clocks stand still) stays forever, like the Apollo boot prints. The log
//   uses the same rule to forget stamps that are fully refilled.
//
// Texel layout (RGBA32F, one per cascade; the materials mirror this, keep them in step)
//   R  snow fill clock at stamp + snow depth (m)        visible snow depth  = max(0, R - SnowClock)
//   G  sand fill clock at stamp + granular depth (m)    visible sand depth  = max(0, G - SandClock)
//   B  time at stamp + grass hold (s)                    flatten = sqrt(saturate((B - Time) / GrassRecover)):
//      flat until Hold - GrassRecover after the stamp, standing again at Hold
//   A  packed integer, exact in float: (q + 32768) * 256 + heading byte, where q is the stamp's
//      height above the anchor plane in 5 cm steps (+-1638 m). The shader only applies a texel when
//      its own height is within HeightTolerance of the stamp's, so a trail on the surface never
//      shows on a cave floor 20 m below. 0 = empty texel (decodes to -1638 m: never matches).
//   Because A is packed, the textures are point-sampled; the materials filter R and G by hand.
//
// Geometry
//   The cascades are toroidal grids over a tangent plane (the "anchor"), centred under the camera.
//   Moving the camera scrolls a window over the plane in steps of Size/8 texels: only the strip that
//   enters is cleared and re-rasterised from the log, and only dirty rectangles are uploaded. When
//   the camera is more than ReanchorDistance from the anchor (curvature) or changes body, the plane
//   moves and every cascade is rebuilt from the log.
//
// Determinism: rasterisation is a pure function of (log, anchor, window); rebuilding gives exactly
// the texels incremental updates gave (tested), so scrolling never leaves seams.

#pragma once

#include "Pure/AVMath.h"
#include "Pure/AVSnow.h"
#include "Pure/AVTerrainMaterials.h"

#include <algorithm>
#include <climits>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

namespace AV::Render::Trails
{
	constexpr double Pi = 3.14159265358979323846;
	constexpr double TwoPi = 2.0 * Pi;

	inline double Sat(double X) { return X < 0.0 ? 0.0 : (X > 1.0 ? 1.0 : X); }
	inline double ClampD(double X, double Lo, double Hi) { return X < Lo ? Lo : (X > Hi ? Hi : X); }
	inline double SmoothStep(double E0, double E1, double X)
	{
		const double T = Sat((X - E0) / (E1 - E0));
		return T * T * (3.0 - 2.0 * T);
	}

	// --- How each terrain material deforms --------------------------------------------------------

	/**
	 * Per terrain material: how deep an imprint can get in the snow-like and the granular channel,
	 * and how much grass grows on it (0..1, scales the trampling). Tools/check_trail_table.py checks
	 * that Tools/Editor/av_trails.py (the shader table) lists the same numbers.
	 */
	struct MaterialResponse
	{
		double SnowDepth = 0.0;      // m, refills with the snow clock
		double GranularDepth = 0.0;  // m, refills with the sand clock (sand, ash, regolith, soils)
		double Grass = 0.0;          // 0..1
		bool bSlumps = false;        // dry and loose: print walls slide to the angle of repose (GroundResponse)
	};

	/** Dry grains do not hold a wall. Mud, soils, silt and airless regolith do. */
	inline bool SlumpsWhenPressed(uint8_t MaterialId)
	{
		namespace M = AV::Mat;
		return MaterialId == M::Sand || MaterialId == M::RedSand || MaterialId == M::Ash || MaterialId == M::Gravel;
	}

	inline MaterialResponse ResponseOf(uint8_t MaterialId)
	{
		namespace M = AV::Mat;
		switch (MaterialId)
		{
		case M::Snow: return {0.30, 0.0, 0.0};
		case M::Permafrost: return {0.03, 0.01, 0.0};
		case M::Sand: return {0.0, 0.07, 0.0};
		case M::RedSand: return {0.0, 0.07, 0.0};
		case M::Ash: return {0.0, 0.09, 0.0};
		case M::Silt: return {0.0, 0.05, 0.0};
		case M::Regolith: return {0.0, 0.035, 0.0};
		case M::DarkRegolith: return {0.0, 0.035, 0.0};
		case M::Pumice: return {0.0, 0.03, 0.0};
		case M::Mud: return {0.0, 0.10, 0.0};
		case M::Clay: return {0.0, 0.025, 0.0};
		case M::Dirt: return {0.0, 0.03, 0.1};
		case M::Gravel: return {0.0, 0.015, 0.0};
		case M::ForestFloor: return {0.0, 0.04, 0.3};
		case M::Grass: return {0.0, 0.03, 1.0};
		case M::DryGrass: return {0.0, 0.03, 1.0};
		case M::Moss: return {0.0, 0.035, 0.5};
		case M::SkyLoam: return {0.0, 0.03, 0.8};
		case M::Salt: return {0.0, 0.006, 0.0};
		default: return {};
		}
	}

	/** Fresh snow (weather snow cover 0..1) lies this deep on flat ground at full cover, metres. */
	constexpr double FreshSnowDepthAtFullCover = Snow::FullCoverDepth;

	/** The ground under a contact: its material plus the weather's fresh snow. */
	inline MaterialResponse GroundResponse(uint8_t MaterialId, double SnowCover01)
	{
		MaterialResponse R = ResponseOf(MaterialId);
		R.bSlumps = SlumpsWhenPressed(MaterialId);
		const double Fresh = Sat(SnowCover01) * FreshSnowDepthAtFullCover;
		if (Fresh > R.SnowDepth)
		{
			R.SnowDepth = Fresh;
		}
		if (Fresh > 0.05)
		{
			R.Grass *= Sat(1.0 - Fresh / 0.15); // grass under snow is buried, not trampled
		}
		return R;
	}

	/** Contact pressure, Pa. */
	inline double Pressure(double LoadN, double AreaM2) { return AreaM2 > 1e-6 ? (LoadN > 0.0 ? LoadN : 0.0) / AreaM2 : 0.0; }

	/**
	 * Fraction of the deformable depth a contact sinks through. Fresh snow compacts readily (a boot
	 * at ~25 kPa sinks almost to the base, a tyre at 200 kPa all the way); granular ground needs
	 * more pressure (a boot sinks ~2/3 of a dune's loose layer).
	 */
	inline double SnowSinkFraction(double PressurePa) { return Sat(0.35 + 0.65 * (1.0 - std::exp(-PressurePa / 15000.0))); }
	inline double GranularSinkFraction(double PressurePa) { return ClampD(PressurePa / 40000.0, 0.25, 1.0); }

	// --- Fill clocks --------------------------------------------------------------------------------

	struct Clocks
	{
		double Snow = 0.0; // m of fill
		double Sand = 0.0; // m of fill
		double Time = 0.0; // s since the field began
	};

	struct ClockInputs
	{
		double Snowfall = 0.0;      // 0..1 snow intensity (weather precipitation when it snows)
		double Rain = 0.0;          // 0..1 rain intensity
		double WindSpeed = 0.0;     // m/s at the surface
		double DensityRatio = 1.0;  // air density / 1.225 (0 on airless bodies)
		double TemperatureC = -5.0; // ground temperature
		double LooseSnow = 0.0;     // 0..1 of FreshSnowDepthAtFullCover lying here, fresh or a snowfield (drifting needs it)
	};

	/** Prints fill at the rate at which the ground around them does (Pure/AVSnow.h), m/s at intensity 1. */
	constexpr double SnowfallRate = Snow::FallRate;
	/** Bagnold-style transport: fill rate = K (u - u_t)^3, capped. */
	constexpr double DriftK = 1.5e-7;
	constexpr double MaxDriftRate = 1.0e-3;      // m/s
	constexpr double MeltRate = 2.0e-6;          // m/s per degree above 0 C (tracks soften as snow melts)
	constexpr double RainOnSandRate = 3.0e-6;    // m/s at intensity 1 (rain slumps loose prints)

	/** Wind speed at which loose snow / sand starts to move; thin air needs much stronger wind. */
	inline double SnowDriftThreshold(double DensityRatio) { return Snow::DriftThreshold(DensityRatio); }
	inline double SaltationThreshold(double DensityRatio) { return DensityRatio > 1e-3 ? 5.5 / std::sqrt(DensityRatio) : 1e30; }

	inline double SnowFillRate(const ClockInputs& In)
	{
		double R = Sat(In.Snowfall) * SnowfallRate;
		const double Ut = SnowDriftThreshold(In.DensityRatio);
		if (In.WindSpeed > Ut && In.LooseSnow > 0.05)
		{
			const double X = In.WindSpeed - Ut;
			R += std::min(MaxDriftRate, DriftK * X * X * X) * Sat(In.LooseSnow * 1.5) * Snow::Looseness(In.TemperatureC);
		}
		if (In.TemperatureC > 0.0)
		{
			R += MeltRate * In.TemperatureC;
		}
		return R;
	}

	inline double SandFillRate(const ClockInputs& In)
	{
		// Snow settles in a print whatever it was pressed into: without this the 2.4 cm a boot had pushed into the
		// turf under the snow never filled again (Kanpeki, 89960c9).
		double R = Sat(In.Rain) * RainOnSandRate + Sat(In.Snowfall) * SnowfallRate;
		const double Ut = SaltationThreshold(In.DensityRatio);
		if (In.WindSpeed > Ut)
		{
			const double X = In.WindSpeed - Ut;
			R += std::min(MaxDriftRate, DriftK * X * X * X * std::min(1.0, In.DensityRatio));
		}
		return R;
	}

	/** Weather fills prints in game time (time warp speeds it up); grass springs back in real time. */
	inline void AdvanceClocks(Clocks& C, const ClockInputs& In, double GameDt, double RealDt)
	{
		if (GameDt > 0.0)
		{
			C.Snow += SnowFillRate(In) * GameDt;
			C.Sand += SandFillRate(In) * GameDt;
		}
		if (RealDt > 0.0)
		{
			C.Time += RealDt;
		}
	}
	inline void AdvanceClocks(Clocks& C, const ClockInputs& In, double Dt) { AdvanceClocks(C, In, Dt, Dt); }

	/** Grass flattened with hold H recovers over this long once H has run out (shader constant). */
	constexpr double GrassRecoverSeconds = 45.0;

	inline double GrassFlatten(double TexelB, double Time)
	{
		return std::sqrt(Sat((TexelB - Time) / GrassRecoverSeconds));
	}

	// --- Downwash -------------------------------------------------------------------------------------

	/** Momentum-theory induced velocity of a hovering disc, m/s: v = sqrt(T / (2 rho A)). */
	inline double InducedVelocity(double ThrustN, double DiscAreaM2, double Density)
	{
		if (ThrustN <= 0.0 || DiscAreaM2 <= 0.0 || Density <= 1e-6)
		{
			return 0.0;
		}
		return std::sqrt(ThrustN / (2.0 * Density * DiscAreaM2));
	}

	/**
	 * Radial outwash speed along the ground at distance R from the point under a disc of radius
	 * R0 hovering H above it (m/s). The jet reaches the ground at ~2 v_i (fully contracted wake),
	 * spreads as a wall jet decaying ~ 1/r past the disc edge, and fades out above ~2 diameters
	 * (out of ground effect). The materials use the same profile (MPC TrailWash*).
	 */
	inline double OutwashSpeed(double InducedV, double R0, double H, double R)
	{
		if (InducedV <= 0.0 || R0 <= 0.0)
		{
			return 0.0;
		}
		const double HeightFade = std::exp(-std::pow((H > 0.0 ? H : 0.0) / (2.0 * R0), 2.0) * 1.5);
		const double Inner = Sat(R / R0);                          // still air right under the hub
		const double Outer = R > R0 ? std::pow(R0 / R, 1.1) : 1.0; // wall jet decay
		return 2.0 * InducedV * HeightFade * Inner * Outer;
	}

	/** Snow and sand scour (blown away to a shallow dish) above these outwash speeds, m/s. */
	constexpr double SnowScourSpeed = 8.0;
	constexpr double SandScourSpeed = 11.0;

	// --- Plane and packing ---------------------------------------------------------------------------

	struct Plane
	{
		DVec3 Origin;            // frame-local m
		DVec3 AxisX{1, 0, 0};
		DVec3 AxisY{0, 1, 0};
		DVec3 Up{0, 0, 1};

		static Plane Make(const DVec3& Origin_, const DVec3& Up_)
		{
			Plane P;
			P.Origin = Origin_;
			P.Up = Up_.Normalized();
			// Least-aligned world axis as the reference: well conditioned everywhere on the sphere.
			const double Ax = std::fabs(P.Up.X), Ay = std::fabs(P.Up.Y), Az = std::fabs(P.Up.Z);
			const DVec3 Ref = (Ax <= Ay && Ax <= Az) ? DVec3{1, 0, 0} : (Ay <= Az ? DVec3{0, 1, 0} : DVec3{0, 0, 1});
			P.AxisX = Cross(Ref, P.Up).Normalized();
			P.AxisY = Cross(P.Up, P.AxisX);
			return P;
		}

		void Project(const DVec3& P, double& U, double& V, double& H) const
		{
			const DVec3 D = P - Origin;
			U = Dot(D, AxisX);
			V = Dot(D, AxisY);
			H = Dot(D, Up);
		}

		/** Heading (rad, 0 = +AxisX, counter-clockwise seen from above) of a direction. */
		double HeadingOf(const DVec3& Dir) const { return std::atan2(Dot(Dir, AxisY), Dot(Dir, AxisX)); }
	};

	constexpr double HeightStep = 0.05;      // m per packed height unit
	constexpr double HeightTolerance = 1.2;  // m, stamp height vs pixel height
	constexpr double MaxPackedHeight = 32767.0 * HeightStep;

	inline float PackHeightHeading(double HeightM, double HeadingRad)
	{
		const double Q = ClampD(std::floor(HeightM / HeightStep + 0.5), -32767.0, 32767.0) + 32768.0;
		double Turn = HeadingRad / TwoPi;
		Turn -= std::floor(Turn);
		const int HB = static_cast<int>(std::floor(Turn * 256.0 + 0.5)) & 255;
		return static_cast<float>(Q * 256.0 + HB);
	}

	inline void UnpackHeightHeading(float Packed, double& HeightM, double& HeadingRad)
	{
		const double A = static_cast<double>(Packed);
		const double Q = std::floor(A / 256.0);
		const double HB = A - Q * 256.0;
		HeightM = (Q - 32768.0) * HeightStep;
		HeadingRad = HB / 256.0 * TwoPi;
	}

	// --- Stamps ----------------------------------------------------------------------------------------

	enum class Shape : uint8_t
	{
		Foot,     // boot sole: A = centre, Heading = toe direction, HalfWidth = half sole width
		Capsule,  // wheel or skid line from A to B, HalfWidth = half track width
		Disc,     // pad, body or scour dish at A, HalfWidth = radius
	};

	/**
	 * Walls of deep prints in snow run over 5 cm, two texels of the finest cascade. At the 2 cm of a crisp edge a
	 * furrow slanting across the texels came out in even steps, like a rope laid along the trail (Kanpeki, PR 58).
	 */
	constexpr double DeepSnowWall = 0.025;
	/** How far the edge of a furrow wanders in and out, m, over a third of a metre and more: shorter waves read as beads. */
	constexpr double RaggedM = 0.012;

	struct Stamp
	{
		Shape Kind = Shape::Disc;
		bool bLeft = false;      // feet: mirror the sole
		DVec3 A, B;              // frame-local m
		double HalfWidth = 0.1;  // m
		double Heading = 0.0;    // rad in the anchor plane at creation (feet, grass lay); re-derived from A->B for capsules
		DVec3 Forward{1, 0, 0};  // frame-local direction (feet, grass lay); planes re-derive heading from it
		double SnowClock = 0.0, SnowDepth = 0.0;
		double SandClock = 0.0, SandDepth = 0.0;
		double Time = 0.0, GrassHold = 0.0;
		double Bowl = 0.0;       // 0 = flat-bottomed imprint, 1 = smooth dish
		bool bSlumps = false;    // sand walls slide to the angle of repose (Coverage)
		double Wall = 0.0;       // half width of the soft edge, m (0 = crisp): deep snow, see DeepSnowWall
		bool bRagged = false;    // the edge crumbles a little, no two metres alike (leg furrows)
		bool bScour = false;     // blown out by outwash (MakeScour): deposit ring, not a pushed berm
		uint64_t Serial = 0;     // set by Field::Add; Field::Deepen finds a stamp by it

		/**
		 * Rim: loose snow and sand pushed out of the print pile up in a berm around it. Width grows
		 * with depth and contact width; scour dishes (blown away, Bowl 1) leave none.
		 */
		double RimWidth() const
		{
			if (bScour)
			{
				// Blown snow and sand settle where the wall jet slows: a broad ring at the dish edge.
				return ClampD(0.2 * HalfWidth, 0.3, 2.5);
			}
			const double D = SnowDepth > SandDepth ? SnowDepth : SandDepth;
			return ClampD(0.25 * D + 0.5 * HalfWidth, 0.04, 0.3);
		}

		bool Expired(const Clocks& C) const
		{
			return SnowClock + SnowDepth <= C.Snow && SandClock + SandDepth <= C.Sand && Time + GrassHold <= C.Time;
		}

		/** Bounding radius about the midpoint, m (shape plus soft edge). */
		double Reach() const
		{
			const double Edge = 0.03 + Wall + (bRagged ? RaggedM : 0.0) + RimWidth();
			switch (Kind)
			{
			case Shape::Foot: return HalfWidth * 3.4 + Edge;
			case Shape::Capsule: return (B - A).Length() * 0.5 + HalfWidth + Edge;
			default: return HalfWidth + Edge;
			}
		}
		DVec3 Mid() const { return Kind == Shape::Capsule ? (A + B) * 0.5 : A; }
	};

	inline double Ellipse(double X, double Y, double Rx, double Ry)
	{
		// Signed distance approximation (exact on the axes, good enough for 2-5 cm texels).
		const double K = std::sqrt((X * X) / (Rx * Rx) + (Y * Y) / (Ry * Ry));
		return (K - 1.0) * std::min(Rx, Ry);
	}

	inline double SmoothMin(double A, double B, double K)
	{
		const double H = Sat(0.5 + 0.5 * (B - A) / K);
		return B + (A - B) * H - K * H * (1.0 - H);
	}

	/** Boot sole SDF in its own frame (X toward the toe, Y to the left), metres; HalfWidth 0.05 = EU 43. */
	inline double SoleDistance(double X, double Y, double HalfWidth, bool bLeft)
	{
		const double S = HalfWidth / 0.05;
		const double Mx = X / S, My = (bLeft ? -Y : Y) / S; // mirror right onto left
		const double Toe = Ellipse(Mx - 0.075, My + 0.008, 0.068, 0.05);
		const double Heel = Ellipse(Mx + 0.088, My - 0.004, 0.05, 0.041);
		const double Arch = Ellipse(Mx + 0.005, My - 0.012, 0.07, 0.03);
		return SmoothMin(SmoothMin(Toe, Heel, 0.02), Arch, 0.02) * S;
	}

	/**
	 * Rim height as a fraction of the print depth. Fresh snow compacts (most of the volume goes into
	 * density, ~100 -> 350 kg/m3), so its berm is low; sand barely compacts and is shoved aside.
	 */
	constexpr double SnowRimFraction = 0.12;
	constexpr double SandRimFraction = 0.35;
	/** Deposit ring of a scour dish, as a fraction of the dish depth (most of it blows further). */
	constexpr double ScourSnowRimFraction = 0.3;
	constexpr double ScourSandRimFraction = 0.4;

	/** Tangent of the steepest slope loose dry grains keep, ~34 degrees. */
	constexpr double ReposeSlope = 0.67;

	/** Berm profile across the rim, x = 0 at the print edge .. 1 at the outer toe; peak 1 at x = 1/3. */
	inline double RimProfile(double X)
	{
		if (X <= 0.0 || X >= 1.0)
		{
			return 0.0;
		}
		return 6.75 * X * (1.0 - X) * (1.0 - X);
	}

	/**
	 * Coverage 0..1 and depth profile of a stamp at plane point (U, V), given the stamp's plane
	 * geometry. Soft edge = max(1 cm, half a texel), so coarse cascades still see thin stamps.
	 */
	struct PlaneStamp
	{
		double Au = 0, Av = 0, Bu = 0, Bv = 0, H = 0;
		double Cs = 1, Sn = 0; // heading cos/sin
		double Heading = 0;
	};

	inline PlaneStamp ToPlane(const Stamp& S, const Plane& P)
	{
		PlaneStamp O;
		double Hb = 0.0;
		P.Project(S.A, O.Au, O.Av, O.H);
		if (S.Kind == Shape::Capsule)
		{
			P.Project(S.B, O.Bu, O.Bv, Hb);
			O.H = 0.5 * (O.H + Hb);
			const double Du = O.Bu - O.Au, Dv = O.Bv - O.Av;
			O.Heading = (Du * Du + Dv * Dv > 1e-8) ? std::atan2(Dv, Du) : P.HeadingOf(S.Forward);
		}
		else
		{
			O.Bu = O.Au;
			O.Bv = O.Av;
			O.Heading = P.HeadingOf(S.Forward);
		}
		O.Cs = std::cos(O.Heading);
		O.Sn = std::sin(O.Heading);
		return O;
	}

	/**
	 * Coverage (0..1) of the stamp at (U, V). Depth = coverage x stamp depth. OutRim (optional):
	 * 0..1 berm weight just outside the shape (0 when the cascade is too coarse to show it).
	 */
	inline double Coverage(const Stamp& S, const PlaneStamp& G, double U, double V, double Texel, double* OutRim = nullptr)
	{
		const double Edge = std::max(S.Wall > 0.01 ? S.Wall : 0.01, 0.25 * Texel);
		// Coarse cascades: widen thin wheels and small discs to half a texel and make them
		// shallower in proportion, so a 20 cm rut still reads (as a shallow 50 cm one) from afar.
		const double HalfW = std::max(S.HalfWidth, 0.5 * Texel);
		const double Thin = S.HalfWidth / HalfW;
		double D = 0.0;
		double Bowl = 1.0;
		switch (S.Kind)
		{
		case Shape::Foot:
		{
			const double X = (U - G.Au) * G.Cs + (V - G.Av) * G.Sn;
			const double Y = -(U - G.Au) * G.Sn + (V - G.Av) * G.Cs;
			D = SoleDistance(X, Y, S.HalfWidth, S.bLeft);
			// Heel strike and toe push-off press deeper than the arch.
			Bowl = 0.85 + 0.15 * SmoothStep(0.0, 0.08, std::fabs(X));
			break;
		}
		case Shape::Capsule:
		{
			const double Du = G.Bu - G.Au, Dv = G.Bv - G.Av;
			const double L2 = Du * Du + Dv * Dv;
			const double T = L2 > 1e-12 ? Sat(((U - G.Au) * Du + (V - G.Av) * Dv) / L2) : 0.0;
			const double Pu = G.Au + Du * T - U, Pv = G.Av + Dv * T - V;
			const double R = std::sqrt(Pu * Pu + Pv * Pv);
			D = R - HalfW;
			if (S.bRagged && D < Edge + S.RimWidth() + RaggedM)
			{
				D += RaggedM * (0.7 * std::sin(9.0 * U + 1.9 * std::sin(5.3 * V)) + 0.3 * std::sin(19.0 * V + 2.3 * std::sin(7.1 * U)));
			}
			// Tyre profile: flat tread, rounded shoulders.
			Bowl = (1.0 - 0.25 * SmoothStep(0.6, 1.0, R / std::max(HalfW, 1e-3))) * Thin;
			break;
		}
		case Shape::Disc:
		{
			const double Pu = U - G.Au, Pv = V - G.Av;
			const double R = std::sqrt(Pu * Pu + Pv * Pv);
			D = R - HalfW;
			Bowl = (1.0 - S.Bowl * (R / std::max(HalfW, 1e-3)) * (R / std::max(HalfW, 1e-3))) * Thin * Thin;
			break;
		}
		}
		double Inside = SmoothStep(Edge, -Edge, D);
		if (S.bSlumps && !S.bScour && S.SandDepth > 1e-4)
		{
			// Dry sand stands no steeper than ~34 degrees. With 1 cm wide walls a boot print was a slot 66
			// degrees steep whose walls shaded each other: a near-black hole at midday (Kanpeki, PR 48).
			// The depth grows inward at the slope of repose instead, rounded where it meets the floor.
			Inside = Sat(SmoothMin((Edge - D) * ReposeSlope / S.SandDepth, 1.0, 0.25));
		}
		if (OutRim)
		{
			// A berm narrower than 1.5 texels would only alias: coarse cascades skip it.
			const double RimW = S.RimWidth();
			*OutRim = (RimW >= 1.5 * Texel && Thin >= 0.999) ? RimProfile((D - 0.5 * Edge) / RimW) : 0.0;
		}
		return Inside * Sat(Bowl);
	}

	// --- Cascades -------------------------------------------------------------------------------------

	struct Texel
	{
		float R = 0.0f, G = 0.0f, B = 0.0f, A = 0.0f;
		bool operator==(const Texel& O) const { return R == O.R && G == O.G && B == O.B && A == O.A; }
	};
	static_assert(sizeof(Texel) == 16, "RGBA32F texel");

	/** Storage-space rectangle [X0, X1) x [Y0, Y1) to upload. */
	struct Rect
	{
		int X0 = 0, Y0 = 0, X1 = 0, Y1 = 0;
		int Width() const { return X1 - X0; }
		int Height() const { return Y1 - Y0; }
		bool Empty() const { return X1 <= X0 || Y1 <= Y0; }
	};

	inline int FloorDiv(long long A, int B)
	{
		long long Q = A / B;
		if ((A % B) != 0 && ((A < 0) != (B < 0)))
		{
			--Q;
		}
		return static_cast<int>(Q);
	}
	inline int Wrap(int I, int N)
	{
		const int M = I % N;
		return M < 0 ? M + N : M;
	}

	class Cascade
	{
	public:
		Cascade() = default;
		Cascade(int InSize, double InTexel, double InMinHalfWidth = 0.0) { Init(InSize, InTexel, InMinHalfWidth); }

		void Init(int InSize, double InTexel, double InMinHalfWidth = 0.0)
		{
			Size = InSize;
			TexelM = InTexel;
			MinHalfWidth = InMinHalfWidth;
			Data.assign(static_cast<size_t>(Size) * static_cast<size_t>(Size), Texel{});
			Occupied.assign(static_cast<size_t>(TileCount()) * static_cast<size_t>(TileCount()), uint8_t(0));
			CentreI = CentreJ = 0;
			Dirty.clear();
			bFullDirty = true;
		}

		int GetSize() const { return Size; }
		double GetTexel() const { return TexelM; }
		int GetCentreI() const { return CentreI; }
		int GetCentreJ() const { return CentreJ; }
		/** Window centre in plane metres (what the materials compare against). */
		double CentreU() const { return CentreI * TexelM; }
		double CentreV() const { return CentreJ * TexelM; }
		/** Plane index range of the window: [Lo, Lo + Size). */
		int LoI() const { return CentreI - Size / 2; }
		int LoJ() const { return CentreJ - Size / 2; }
		bool Accepts(const Stamp& S) const { return S.HalfWidth >= MinHalfWidth; }

		const Texel& At(int PlaneI, int PlaneJ) const { return Data[Index(PlaneI, PlaneJ)]; }
		bool InWindow(int PlaneI, int PlaneJ) const
		{
			return PlaneI >= LoI() && PlaneI < LoI() + Size && PlaneJ >= LoJ() && PlaneJ < LoJ() + Size;
		}
		const std::vector<Texel>& Storage() const { return Data; }

		/** Clear everything and centre the window on plane index (I, J). Caller re-rasterises. */
		void Reset(int I, int J)
		{
			// Only tiles that ever held a stamp: cost and upload follow the content, not the grid.
			const int Tiles = TileCount();
			for (int TY = 0; TY < Tiles; ++TY)
			{
				for (int TX = 0; TX < Tiles; ++TX)
				{
					uint8_t& Occ = Occupied[static_cast<size_t>(TY) * static_cast<size_t>(Tiles) + static_cast<size_t>(TX)];
					if (!Occ)
					{
						continue;
					}
					Occ = 0;
					const Rect R{TX * TileSize, TY * TileSize, std::min(Size, (TX + 1) * TileSize), std::min(Size, (TY + 1) * TileSize)};
					for (int Y = R.Y0; Y < R.Y1; ++Y)
					{
						Texel* Row = &Data[static_cast<size_t>(Y) * static_cast<size_t>(Size)];
						std::fill(Row + R.X0, Row + R.X1, Texel{});
					}
					if (!bFullDirty)
					{
						Dirty.push_back(R);
					}
				}
			}
			CentreI = I;
			CentreJ = J;
		}

		/** Tiles (TileSize^2 texels) holding any stamp. */
		int OccupiedTiles() const
		{
			int N = 0;
			for (uint8_t O : Occupied) { N += O ? 1 : 0; }
			return N;
		}

		/**
		 * Move the window centre to (I, J). Returns the plane-index rectangles that entered the
		 * window (cleared; the caller rasterises the log into them). A jump of a whole window or
		 * more is a Reset (one rectangle: the window).
		 */
		std::vector<Rect> Scroll(int I, int J)
		{
			std::vector<Rect> Entered;
			const int DI = I - CentreI, DJ = J - CentreJ;
			if (DI == 0 && DJ == 0)
			{
				return Entered;
			}
			if (std::abs(DI) >= Size || std::abs(DJ) >= Size)
			{
				Reset(I, J);
				Entered.push_back({LoI(), LoJ(), LoI() + Size, LoJ() + Size});
				return Entered;
			}
			const int OldLoI = LoI(), OldLoJ = LoJ();
			CentreI = I;
			CentreJ = J;
			const int NewLoI = LoI(), NewLoJ = LoJ();
			// Columns that entered (full height), then rows that entered (excluding those columns).
			Rect Cols{0, NewLoJ, 0, NewLoJ + Size};
			if (DI > 0) { Cols.X0 = OldLoI + Size; Cols.X1 = NewLoI + Size; }
			else if (DI < 0) { Cols.X0 = NewLoI; Cols.X1 = OldLoI; }
			Rect Rows{NewLoI, 0, NewLoI + Size, 0};
			if (DJ > 0) { Rows.Y0 = OldLoJ + Size; Rows.Y1 = NewLoJ + Size; }
			else if (DJ < 0) { Rows.Y0 = NewLoJ; Rows.Y1 = OldLoJ; }
			if (!Cols.Empty())
			{
				Entered.push_back(Cols);
				if (!Rows.Empty())
				{
					// Trim the columns' span out of the rows.
					if (DI > 0) { Rows.X1 = Cols.X0; } else { Rows.X0 = Cols.X1; }
				}
			}
			if (!Rows.Empty())
			{
				Entered.push_back(Rows);
			}
			for (const Rect& R : Entered)
			{
				ClearPlaneRect(R);
			}
			return Entered;
		}

		/** Rasterise one stamp, clipped to a plane-index rectangle (and the window). */
		/** Returns how many texels it evaluated (the amortised rebuild's budget unit). */
		/** Plane-index rectangle a stamp touches in this window, clipped (empty when none or not accepted). */
		Rect StampBounds(const Stamp& S, const PlaneStamp& G, const Rect& Clip) const
		{
			if (!Accepts(S))
			{
				return {};
			}
			const double Mu = 0.5 * (G.Au + G.Bu), Mv = 0.5 * (G.Av + G.Bv);
			const double Reach = S.Reach() + TexelM;
			Rect R;
			R.X0 = std::max({static_cast<int>(std::floor((Mu - Reach) / TexelM)), Clip.X0, LoI()});
			R.X1 = std::min({static_cast<int>(std::floor((Mu + Reach) / TexelM)) + 1, Clip.X1, LoI() + Size});
			R.Y0 = std::max({static_cast<int>(std::floor((Mv - Reach) / TexelM)), Clip.Y0, LoJ()});
			R.Y1 = std::min({static_cast<int>(std::floor((Mv + Reach) / TexelM)) + 1, Clip.Y1, LoJ() + Size});
			return R;
		}

		int Rasterise(const Stamp& S, const PlaneStamp& G, const Rect& Clip)
		{
			const Rect Bounds = StampBounds(S, G, Clip);
			if (Bounds.Empty())
			{
				return 0;
			}
			const int I0 = Bounds.X0, I1 = Bounds.X1, J0 = Bounds.Y0, J1 = Bounds.Y1;
			const float Packed = PackHeightHeading(G.H, G.Heading);
			bool bAny = false;
			for (int J = J0; J < J1; ++J)
			{
				for (int I = I0; I < I1; ++I)
				{
					const double U = (I + 0.5) * TexelM, V = (J + 0.5) * TexelM;
					double Rim = 0.0;
					const double W = Coverage(S, G, U, V, TexelM, &Rim);
					if (W <= 1e-3)
					{
						if (Rim > 1e-3)
						{
							// Berm only: stored negative (see Decode). Prints beat berms and the
							// larger berm wins, in any order, so rebuilds stay identical.
							Texel& T = Data[Index(I, J)];
							bool bRim = false;
							if (S.SnowDepth > 0.0 && T.R <= 0.0f)
							{
								T.R = std::min(T.R, -static_cast<float>(S.SnowClock + (S.bScour ? ScourSnowRimFraction : SnowRimFraction) * S.SnowDepth * Rim));
								bRim = true;
							}
							if (S.SandDepth > 0.0 && T.G <= 0.0f)
							{
								T.G = std::min(T.G, -static_cast<float>(S.SandClock + (S.bScour ? ScourSandRimFraction : SandRimFraction) * S.SandDepth * Rim));
								bRim = true;
							}
							if (bRim)
							{
								T.A = std::max(T.A, Packed);
								bAny = true;
							}
						}
						continue;
					}
					Texel& T = Data[Index(I, J)];
					if (S.SnowDepth > 0.0)
					{
						T.R = std::max(T.R, static_cast<float>(S.SnowClock + S.SnowDepth * W));
					}
					if (S.SandDepth > 0.0)
					{
						T.G = std::max(T.G, static_cast<float>(S.SandClock + S.SandDepth * W));
					}
					if (S.GrassHold > 0.0)
					{
						T.B = std::max(T.B, static_cast<float>(S.Time + S.GrassHold * W));
					}
					// Order-independent (max: the higher stamp wins, then the larger heading byte),
					// so rebuilding in any order - amortised, nearest first - gives identical texels.
					T.A = std::max(T.A, Packed);
					bAny = true;
				}
			}
			if (bAny)
			{
				MarkPlaneRectDirty({I0, J0, I1, J1});
				MarkPlaneRectOccupied({I0, J0, I1, J1});
			}
			return (I1 - I0) * (J1 - J0);
		}

		/** Storage rectangles changed since the last TakeDirty (merged to the whole grid when many). */
		std::vector<Rect> TakeDirty()
		{
			std::vector<Rect> Out;
			long long Area = 0;
			for (const Rect& R : Dirty) { Area += static_cast<long long>(R.Width()) * R.Height(); }
			if (bFullDirty || Dirty.size() > 1024 || Area * 2 > static_cast<long long>(Size) * Size)
			{
				Out.push_back({0, 0, Size, Size});
			}
			else
			{
				Out.swap(Dirty);
			}
			Dirty.clear();
			bFullDirty = false;
			return Out;
		}

		void MarkAllDirty()
		{
			bFullDirty = true;
			Dirty.clear();
		}

	private:
		size_t Index(int PlaneI, int PlaneJ) const
		{
			return static_cast<size_t>(Wrap(PlaneJ, Size)) * static_cast<size_t>(Size) + static_cast<size_t>(Wrap(PlaneI, Size));
		}

		/** Split a plane-index rectangle (at most Size wide) into storage rectangles. */
		template <typename Fn>
		void ForStorageRects(const Rect& R, Fn&& F) const
		{
			const int SX = Wrap(R.X0, Size), SY = Wrap(R.Y0, Size);
			const int W = std::min(R.Width(), Size), H = std::min(R.Height(), Size);
			const int W0 = std::min(W, Size - SX), H0 = std::min(H, Size - SY);
			F(Rect{SX, SY, SX + W0, SY + H0});
			if (W0 < W) { F(Rect{0, SY, W - W0, SY + H0}); }
			if (H0 < H) { F(Rect{SX, 0, SX + W0, H - H0}); }
			if (W0 < W && H0 < H) { F(Rect{0, 0, W - W0, H - H0}); }
		}

		void ClearPlaneRect(const Rect& R)
		{
			ForStorageRects(R, [this](const Rect& S)
			{
				for (int Y = S.Y0; Y < S.Y1; ++Y)
				{
					Texel* Row = &Data[static_cast<size_t>(Y) * static_cast<size_t>(Size)];
					std::fill(Row + S.X0, Row + S.X1, Texel{});
				}
			});
			MarkPlaneRectDirty(R);
		}

		static constexpr int TileSize = 32;
		int TileCount() const { return (Size + TileSize - 1) / TileSize; }

		void MarkPlaneRectOccupied(const Rect& R)
		{
			const int Tiles = TileCount();
			ForStorageRects(R, [this, Tiles](const Rect& S)
			{
				for (int TY = S.Y0 / TileSize; TY <= (S.Y1 - 1) / TileSize; ++TY)
				{
					for (int TX = S.X0 / TileSize; TX <= (S.X1 - 1) / TileSize; ++TX)
					{
						Occupied[static_cast<size_t>(TY) * static_cast<size_t>(Tiles) + static_cast<size_t>(TX)] = 1;
					}
				}
			});
		}

		void MarkPlaneRectDirty(const Rect& R)
		{
			if (bFullDirty)
			{
				return;
			}
			ForStorageRects(R, [this](const Rect& S)
			{
				if (!S.Empty())
				{
					Dirty.push_back(S);
				}
			});
		}

		int Size = 0;
		double TexelM = 0.05;
		double MinHalfWidth = 0.0;
		int CentreI = 0, CentreJ = 0;
		std::vector<Texel> Data;
		std::vector<Rect> Dirty;
		std::vector<uint8_t> Occupied; // per tile
		bool bFullDirty = true;
	};

	// --- What the materials compute (CPU mirror, for tests and gameplay queries) -----------------------

	struct Decoded
	{
		double SnowDepth = 0.0;  // m still visible (before the pixel's material factor)
		double SandDepth = 0.0;
		double SnowRim = 0.0;    // m of berm still standing above the surface (0 inside prints)
		double SandRim = 0.0;
		double Flatten = 0.0;    // grass 0..1
		double Heading = 0.0;    // rad in the plane
		bool bValid = false;     // height matched
	};

	inline Decoded Decode(const Texel& T, const Clocks& C, double PixelHeight)
	{
		Decoded D;
		if (T.A == 0.0f)
		{
			return D;
		}
		double H = 0.0;
		UnpackHeightHeading(T.A, H, D.Heading);
		if (std::fabs(H - PixelHeight) > HeightTolerance)
		{
			return D;
		}
		D.bValid = true;
		// Positive: print (clock at stamp + depth). Negative: berm, -(clock at stamp + height); both
		// fade as the fill clock overtakes them (snowfall buries a berm as it fills the print).
		const auto Signed = [](float V, double Clock) { return V >= 0.0f ? std::max(0.0, V - Clock) : -std::max(0.0, -V - Clock); };
		const double Sn = Signed(T.R, C.Snow), Sa = Signed(T.G, C.Sand);
		D.SnowDepth = std::max(0.0, Sn);
		D.SandDepth = std::max(0.0, Sa);
		D.SnowRim = std::max(0.0, -Sn);
		D.SandRim = std::max(0.0, -Sa);
		D.Flatten = GrassFlatten(static_cast<double>(T.B), C.Time);
		return D;
	}

	// --- The whole field: log + cascades --------------------------------------------------------------

	struct FieldConfig
	{
		int Size = 1024;
		double Texels[3] = {0.025, 0.125, 0.5};
		double MinHalfWidth[3] = {0.0, 0.0, 0.08}; // the coarsest cascade skips footprints
		int NumCascades = 3;
		double ReanchorDistance = 1000.0;          // m from the anchor (curvature, float precision)
		size_t MaxStamps = 60000;
		long long RebuildBudget = 50000;           // texels evaluated per Follow while a re-anchor rebuild is pending (~1.5 ms)
	};

	class Field
	{
	public:
		explicit Field(const FieldConfig& InConfig = FieldConfig()) : Config(InConfig)
		{
			Cascades.resize(static_cast<size_t>(Config.NumCascades));
			for (int K = 0; K < Config.NumCascades; ++K)
			{
				Cascades[static_cast<size_t>(K)].Init(Config.Size, Config.Texels[K], Config.MinHalfWidth[K]);
			}
		}

		const FieldConfig& GetConfig() const { return Config; }
		const Plane& GetPlane() const { return Anchor; }
		bool HasAnchor() const { return bAnchored; }
		int NumCascades() const { return static_cast<int>(Cascades.size()); }
		Cascade& GetCascade(int K) { return Cascades[static_cast<size_t>(K)]; }
		const Cascade& GetCascade(int K) const { return Cascades[static_cast<size_t>(K)]; }
		const std::vector<Stamp>& GetStamps() const { return Stamps; }
		int GetReanchorCount() const { return Reanchors; }

		/**
		 * Follow the camera (frame-local m, with the local up). Re-anchors past ReanchorDistance or
		 * when the plane height range would overflow; scrolls each cascade in steps of Size/8.
		 * Returns true when everything was rebuilt.
		 */
		bool Follow(const DVec3& Camera, const DVec3& Up)
		{
			bool bRebuilt = false;
			double U = 0, V = 0, H = 0;
			if (bAnchored)
			{
				Anchor.Project(Camera, U, V, H);
			}
			// A jump of a whole finest window or more (a teleport, a frame with a stale camera) would
			// re-rasterise whole windows from the log in one frame: re-anchor instead, which rebuilds
			// nearest first within the per-frame budget (Kanpeki round 3: a 207 ms return frame).
			bool bJump = false;
			if (bAnchored && !Cascades.empty())
			{
				const Cascade& C0 = Cascades[0];
				const double Window = C0.GetSize() * C0.GetTexel();
				bJump = std::fabs(U - C0.CentreU()) >= Window || std::fabs(V - C0.CentreV()) >= Window;
			}
			LastScrollTexels = 0;
			LastRebuildTexels = 0;
			if (!bAnchored || bJump || U * U + V * V > Config.ReanchorDistance * Config.ReanchorDistance || std::fabs(H) > 0.7 * MaxPackedHeight
				|| Dot(Up.Normalized(), Anchor.Up) < 0.99)
			{
				Anchor = Plane::Make(Camera, Up);
				bAnchored = true;
				++Reanchors;
				U = V = 0.0;
				for (Cascade& C : Cascades)
				{
					C.Reset(0, 0);
				}
				QueueRebuild(Camera);
				bRebuilt = true;
			}
			for (Cascade& C : Cascades)
			{
				const int I = static_cast<int>(std::floor(U / C.GetTexel() + 0.5));
				const int J = static_cast<int>(std::floor(V / C.GetTexel() + 0.5));
				const int Step = std::max(1, C.GetSize() / 8);
				if (std::abs(I - C.GetCentreI()) >= Step || std::abs(J - C.GetCentreJ()) >= Step)
				{
					const std::vector<Rect> Entered = C.Scroll(I, J);
					for (const Rect& R : Entered)
					{
						LastScrollTexels += RasteriseInto(C, R);
					}
				}
			}
			LastRebuildTexels = RebuildStep(Config.RebuildBudget);
			return bRebuilt;
		}

		/** Stamps still waiting to be rasterised after a re-anchor (drawn nearest first, a budget per Follow). */
		size_t PendingRebuild() const { return Pending.size() - PendingNext; }

		/** Finish any pending rebuild now (tests, teleports). */
		void FinishRebuild() { RebuildStep(-1); }

		/** Texels the last Follow evaluated: scrolled-in strips, and the amortised rebuild step. */
		long long GetLastScrollTexels() const { return LastScrollTexels; }
		long long GetLastRebuildTexels() const { return LastRebuildTexels; }

		/**
		 * Deepen a recent stamp in place (a scour dish that grows while the wash keeps blowing):
		 * depths only increase, so re-rasterising it over the old one with max-writes is exact. The
		 * redraw joins the rebuild queue (budgeted per Follow).
		 * Returns false when the stamp is gone (pruned or trimmed): add a new one then.
		 */
		bool Deepen(uint64_t Serial, double SnowDepth, double SandDepth)
		{
			for (size_t I = Stamps.size(); I-- > 0;)
			{
				Stamp& S = Stamps[I];
				if (S.Serial != Serial)
				{
					continue;
				}
				if (SnowDepth <= S.SnowDepth * 1.05 + 1e-4 && SandDepth <= S.SandDepth * 1.05 + 1e-4)
				{
					return true; // under 5 % deeper: not worth re-rasterising a 20 m dish yet
				}
				S.SnowDepth = std::max(S.SnowDepth, SnowDepth);
				S.SandDepth = std::max(S.SandDepth, SandDepth);
				if (bAnchored)
				{
					// Redrawn through the budgeted queue (a dish is ~1M texels): depths only grow, so
					// drawing it again over the old one with max-writes is exact whenever it lands.
					Pending.push_back(static_cast<uint32_t>(I));
				}
				return true;
			}
			return false;
		}

		uint64_t GetLastSerial() const { return NextSerial; }

		/** Add a stamp to the log and every cascade. */
		void Add(const Stamp& S)
		{
			if (Stamps.size() >= Config.MaxStamps)
			{
				// Oldest first: the log is in time order.
				const size_t Drop = std::min(std::max<size_t>(1, Config.MaxStamps / 16), Stamps.size());
				Stamps.erase(Stamps.begin(), Stamps.begin() + static_cast<std::ptrdiff_t>(Drop));
				ShiftPending(Drop);
			}
			Stamps.push_back(S);
			Stamps.back().Serial = ++NextSerial;
			if (!bAnchored)
			{
				return;
			}
			const PlaneStamp G = ToPlane(S, Anchor);
			for (Cascade& C : Cascades)
			{
				C.Rasterise(S, G, Everything());
			}
		}

		/** Forget fully refilled stamps (the texels already read as empty). Returns how many. */
		size_t Prune(const Clocks& C)
		{
			if (PendingRebuild() > 0)
			{
				return 0; // indices are in flight; prune next time
			}
			const size_t Before = Stamps.size();
			Stamps.erase(std::remove_if(Stamps.begin(), Stamps.end(), [&C](const Stamp& S) { return S.Expired(C); }), Stamps.end());
			return Before - Stamps.size();
		}

		void Clear()
		{
			Stamps.clear();
			Pending.clear();
			PendingNext = 0;
			for (Cascade& C : Cascades)
			{
				C.Reset(C.GetCentreI(), C.GetCentreJ());
			}
		}

		/** Decode the finest cascade covering a frame-local point (what the materials would show). */
		Decoded Query(const DVec3& P, const Clocks& C) const
		{
			if (!bAnchored)
			{
				return {};
			}
			double U = 0, V = 0, H = 0;
			Anchor.Project(P, U, V, H);
			for (const Cascade& K : Cascades)
			{
				const int I = static_cast<int>(std::floor(U / K.GetTexel()));
				const int J = static_cast<int>(std::floor(V / K.GetTexel()));
				if (K.InWindow(I, J))
				{
					const Decoded D = Decode(K.At(I, J), C, H);
					if (D.bValid)
					{
						return D;
					}
				}
			}
			return {};
		}

	private:
		static Rect Everything() { return {-(1 << 30), -(1 << 30), 1 << 30, 1 << 30}; }

		void QueueRebuild(const DVec3& Camera)
		{
			PendingCascade = 0;
			PendingRow = INT_MIN;
			Pending.resize(Stamps.size());
			std::vector<double> Dist(Stamps.size());
			for (size_t I = 0; I < Stamps.size(); ++I)
			{
				Pending[I] = static_cast<uint32_t>(I);
				Dist[I] = (Stamps[I].Mid() - Camera).LengthSquared();
			}
			std::stable_sort(Pending.begin(), Pending.end(), [&Dist](uint32_t A, uint32_t B) { return Dist[A] < Dist[B]; });
			PendingNext = 0;
		}

		/**
		 * Rasterise pending stamps until Budget texels were evaluated (< 0: all). Returns texels
		 * evaluated. A stamp bigger than the budget (a 25 m scour dish is ~1M texels in the finest
		 * cascade) is drawn in bands of rows across frames, resuming where it stopped: Kanpeki round 4
		 * still had a 790k-texel step on the return. Rows are independent, so this is exact.
		 */
		long long RebuildStep(long long Budget)
		{
			long long Spent = 0;
			while (PendingNext < Pending.size() && (Budget < 0 || Spent < Budget))
			{
				const uint32_t Index = Pending[PendingNext];
				if (Index == UINT32_MAX || Index >= Stamps.size())
				{
					++PendingNext;
					PendingCascade = 0;
					PendingRow = INT_MIN;
					continue;
				}
				const Stamp& S = Stamps[Index];
				const PlaneStamp G = ToPlane(S, Anchor);
				bool bStampDone = true;
				for (; PendingCascade < static_cast<int>(Cascades.size()); ++PendingCascade, PendingRow = INT_MIN)
				{
					Cascade& C = Cascades[static_cast<size_t>(PendingCascade)];
					const Rect B = C.StampBounds(S, G, Everything());
					Spent += 1;
					if (B.Empty())
					{
						continue;
					}
					const int From = std::max(PendingRow, B.Y0);
					const long long Left = Budget < 0 ? (1LL << 60) : std::max(1LL, Budget - Spent);
					const int Rows = static_cast<int>(std::max(1LL, std::min<long long>(B.Y1 - From, Left / std::max(1, B.Width()))));
					const int To = std::min(B.Y1, From + Rows);
					Spent += C.Rasterise(S, G, Rect{B.X0, From, B.X1, To});
					if (To < B.Y1)
					{
						PendingRow = To;
						bStampDone = false;
						break;
					}
				}
				if (!bStampDone)
				{
					break;
				}
				++PendingNext;
				PendingCascade = 0;
				PendingRow = INT_MIN;
			}
			if (PendingNext >= Pending.size())
			{
				Pending.clear();
				PendingNext = 0;
			}
			return Spent;
		}

		/** The log lost its Drop oldest entries: renumber the pending queue. */
		void ShiftPending(size_t Drop)
		{
			for (size_t I = PendingNext; I < Pending.size(); ++I)
			{
				Pending[I] = Pending[I] < Drop ? UINT32_MAX : static_cast<uint32_t>(Pending[I] - Drop);
			}
		}

		long long RasteriseInto(Cascade& C, const Rect& Clip)
		{
			long long Spent = 0;
			// Plane-metre bounds of the clip (intersected with the window) for a cheap reject.
			const double T = C.GetTexel();
			const double U0 = std::max(Clip.X0, C.LoI()) * T, U1 = std::min(Clip.X1, C.LoI() + C.GetSize()) * T;
			const double V0 = std::max(Clip.Y0, C.LoJ()) * T, V1 = std::min(Clip.Y1, C.LoJ() + C.GetSize()) * T;
			for (const Stamp& S : Stamps)
			{
				if (!C.Accepts(S))
				{
					continue;
				}
				double Mu = 0, Mv = 0, Mh = 0;
				Anchor.Project(S.Mid(), Mu, Mv, Mh);
				const double R = S.Reach() + T;
				if (Mu + R < U0 || Mu - R > U1 || Mv + R < V0 || Mv - R > V1)
				{
					continue;
				}
				Spent += C.Rasterise(S, ToPlane(S, Anchor), Clip);
			}
			return Spent;
		}

		FieldConfig Config;
		Plane Anchor;
		bool bAnchored = false;
		int Reanchors = 0;
		uint64_t NextSerial = 0;
		long long LastScrollTexels = 0, LastRebuildTexels = 0;
		int PendingCascade = 0;        // the stamp at PendingNext is done in cascades below this one
		int PendingRow = INT_MIN;      // and in PendingCascade up to this plane row
		std::vector<Cascade> Cascades;
		std::vector<Stamp> Stamps;
		std::vector<uint32_t> Pending;
		size_t PendingNext = 0;
	};

	// --- Building stamps from contacts ----------------------------------------------------------------

	/** What a contact did: shape, load, and the ground it hit. */
	struct ContactParams
	{
		Shape Kind = Shape::Foot;
		DVec3 A, B;              // frame-local m (B: end of a capsule)
		DVec3 Forward{1, 0, 0};
		bool bLeft = false;
		double HalfWidth = 0.05; // m
		double AreaM2 = 0.03;    // contact patch, for pressure
		double LoadN = 800.0;
		double GrassHoldScale = 1.0; // multiplies the default hold (vehicles flatten grass for longer)
	};

	/** Seconds grass stays flat under feet / wheels before recovering (at full grass growth). */
	constexpr double FootGrassHold = 8.0;
	constexpr double WheelGrassHold = 120.0;

	/** A stamp for a contact on the given ground at the given clocks; false when it would leave nothing. */
	inline bool MakeStamp(const ContactParams& P, const MaterialResponse& Ground, const Clocks& C, Stamp& Out)
	{
		const double Pa = Pressure(P.LoadN, P.AreaM2);
		Out = Stamp();
		Out.Kind = P.Kind;
		Out.A = P.A;
		Out.B = P.Kind == Shape::Capsule ? P.B : P.A;
		Out.Forward = P.Forward;
		Out.bLeft = P.bLeft;
		Out.HalfWidth = P.HalfWidth;
		Out.SnowClock = C.Snow;
		Out.SandClock = C.Sand;
		Out.Time = C.Time;
		Out.SnowDepth = Ground.SnowDepth * SnowSinkFraction(Pa);
		Out.SandDepth = Ground.GranularDepth * GranularSinkFraction(Pa);
		Out.bSlumps = Ground.bSlumps && Out.SnowDepth < Out.SandDepth;
		const double BaseHold = P.Kind == Shape::Foot ? FootGrassHold : WheelGrassHold;
		Out.GrassHold = Ground.Grass * BaseHold * P.GrassHoldScale;
		Out.Bowl = P.Kind == Shape::Disc ? 0.3 : 0.0;
		Out.Wall = Out.SnowDepth > 0.06 ? DeepSnowWall : 0.0;
		return Out.SnowDepth > 0.002 || Out.SandDepth > 0.002 || Out.GrassHold > 0.5;
	}

	/** Half width of the furrow a leg ploughs, m. */
	constexpr double LegHalfWidth = 0.085;

	/**
	 * In deep snow a leg does not clear the surface between steps: it ploughs a furrow from one print to
	 * the next one of the same foot. That joins the prints into a trail. False in shallow snow.
	 */
	inline bool MakeLegFurrow(const DVec3& From, const DVec3& To, const MaterialResponse& Ground, const Clocks& C, Stamp& Out)
	{
		Out = Stamp();
		Out.Kind = Shape::Capsule;
		Out.A = From;
		Out.B = To;
		const DVec3 D = To - From;
		if (D.LengthSquared() < 1e-6)
		{
			return false;
		}
		Out.Forward = D.Normalized();
		Out.HalfWidth = LegHalfWidth;
		Out.SnowClock = C.Snow;
		Out.SandClock = C.Sand;
		Out.Time = C.Time;
		Out.SnowDepth = Snow::LegFurrowDepth(Ground.SnowDepth);
		Out.Wall = DeepSnowWall;
		Out.bRagged = true;
		return Out.SnowDepth > 0.01;
	}

	/** Seconds of steady outwash for a scour to reach 63 % of its final depth. */
	constexpr double ScourTimeConstant = 8.0;

	/**
	 * A dish where outwash blows the loose surface away (snow and sand only): nearly flat-bottomed
	 * with a crisp edge and a deposit ring (a smooth 20 m bowl had no slope to see). Depth grows
	 * with ExposureSeconds of steady wash, 1 - e^(-t/8 s), toward a fraction of the loose layer set
	 * by how far the wind at the ground exceeds the threshold.
	 */
	inline bool MakeScour(const DVec3& Centre, double Radius, double OutwashMs, const MaterialResponse& Ground, const Clocks& C, Stamp& Out,
		double ExposureSeconds = 1.0e9)
	{
		Out = Stamp();
		Out.Kind = Shape::Disc;
		Out.A = Out.B = Centre;
		Out.HalfWidth = Radius;
		Out.Bowl = 0.35;
		Out.bScour = true;
		Out.SnowClock = C.Snow;
		Out.SandClock = C.Sand;
		Out.Time = C.Time;
		const double Grow = 1.0 - std::exp(-std::max(0.0, ExposureSeconds) / ScourTimeConstant);
		if (OutwashMs > SnowScourSpeed)
		{
			Out.SnowDepth = Ground.SnowDepth * Sat((OutwashMs - SnowScourSpeed) / 12.0) * 0.85 * Grow;
		}
		if (OutwashMs > SandScourSpeed)
		{
			Out.SandDepth = Ground.GranularDepth * Sat((OutwashMs - SandScourSpeed) / 15.0) * 0.7 * Grow;
		}
		return Out.SnowDepth > 0.002 || Out.SandDepth > 0.002;
	}
} // namespace AV::Render::Trails
