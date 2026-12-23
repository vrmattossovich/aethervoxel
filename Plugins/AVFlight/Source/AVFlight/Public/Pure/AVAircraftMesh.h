// Copyright AetherVoxel. All rights reserved.
//
// AVAircraftMesh.h — the light sport aircraft's hard-surface airframe, generated from the numbers
// the flight model flies (AVFlightModel.h MakeLightSportSpec): 11 m span, hinge lines, gear legs
// where the contact solver puts the wheels, hull points inside the skin. Engine-free and tested.
//
// How the shapes are made
//   Fuselage  superelliptic sections (half width W, top T, bottom B, height of the widest point Zc,
//             exponent n), each a monotone cubic in x, so the skin is one smooth surface from the
//             cowling to the tail cone. The canopy is the part of the same surface above the sill
//             line: glass and skin meet exactly.
//   Wing/tail NACA four-digit sections lofted along the span, parametrised by sqrt(chord fraction)
//             so the leading edge is round, with a concave cove ahead of every hinge line and
//             control surfaces whose round noses turn inside it.
//   Gear      oleo legs that really fold: mains inward into the wing, nose wheel aft (GearPose).
//
// Frames (metres, x forward, y right, z up): Airframe, Details, Cockpit and the well covers are in
// hull coordinates; every moving part is built in its own pivot frame:
//   control surfaces  hinge line along +Y (rudder: +Z), SurfaceHinge gives origin and rest rotation
//   canopy            origin CanopyPivot, opens by pitching up
//   propeller         origin PropPivot, turns about +X
//   gear              upper leg: origin at the fold pivot, leg down -Z; lower leg: origin at the
//                     wheel's centre, slides up the leg with compression; wheel: axle along Y
// UV1 is (vehicle x, z) on the fuselage and fin, (vehicle x, |y|) on wing and tailplane.

#pragma once

#include "Pure/AVFlightModel.h"
#include "Pure/AVHardSurface.h"

#include <cmath>
#include <vector>

namespace AV::Flight::Mesh
{
	namespace HS = AV::HardSurface;
	using HS::Builder;
	using HS::Cosine;
	using HS::Finish;
	using HS::Linear;
	using HS::Mix;
	using HS::ProfilePoint;
	using HS::Section;
	using HS::Smooth;
	using HS::Vertex;

	// --- Reference dimensions (shared with AAVAircraft) -----------------------------------------------

	constexpr double CockpitAft = -0.40, CockpitFore = 1.85; // canopy opening
	constexpr double SillZ = 0.42;
	constexpr double FloorZ = -0.30;
	constexpr double NoseX = 2.70;
	constexpr double WingHingeX = -1.125, TailHingeX = -4.75;
	constexpr double WingTipY = 5.5, TailTipY = 1.8;
	constexpr double TailZ = 0.15;
	constexpr double RudderBottomZ = 0.29, FinTopZ = 1.66;

	inline DVec3 CanopyPivot() { return {CockpitAft, 0.0, 1.0}; }
	inline DVec3 PropPivot() { return {NoseX + 0.02, 0.0, 0.0}; }
	constexpr double PropRadius = 0.9;

	// --- Fuselage loft --------------------------------------------------------------------------------

	struct Fuselage
	{
		HS::Curve W{{-4.86, -4.4, -3.4, -2.2, -1.2, -0.4, 0.3, 0.9, 1.4, 1.85, 2.1, 2.45, 2.70},
			{0.060, 0.115, 0.225, 0.37, 0.51, 0.605, 0.635, 0.635, 0.625, 0.60, 0.575, 0.525, 0.46}};
		HS::Curve TAft{{-4.86, -4.4, -3.4, -2.2, -1.2, -0.4}, {0.235, 0.30, 0.42, 0.59, 0.82, 1.03}};
		HS::Curve TCanopy{{-0.4, 0.25, 0.8, 1.25, 1.6, 1.85}, {1.03, 1.095, 1.075, 0.965, 0.80, 0.655}};
		HS::Curve TCowl{{1.85, 2.1, 2.45, 2.70}, {0.655, 0.585, 0.455, 0.335}};
		HS::Curve B{{-4.86, -4.4, -3.4, -2.2, -1.2, -0.4, 0.3, 1.4, 1.85, 2.1, 2.45, 2.70},
			{0.045, -0.03, -0.17, -0.35, -0.51, -0.605, -0.635, -0.635, -0.61, -0.58, -0.49, -0.39}};
		HS::Curve Zc{{-4.86, -3.4, -1.2, -0.4, 0.9, 1.85, 2.2, 2.70}, {0.14, 0.14, 0.12, 0.10, 0.10, 0.05, 0.02, 0.0}};
		HS::Curve N{{-4.86, -2.2, -0.4, 1.4, 2.0, 2.70}, {2.0, 2.15, 2.3, 2.4, 2.6, 2.7}};

		double T(double X) const { return X < CockpitAft ? TAft(X) : (X <= CockpitFore ? TCanopy(X) : TCowl(X)); }

		/** Skin point at x and polar angle A (0 = right, pi/2 = top) of the normalised section. */
		DVec3 At(double X, double A, double Shrink = 0.0) const
		{
			const double C = std::cos(A), S = std::sin(A), Nn = N(X), Z = Zc(X);
			const double K = std::pow(std::pow(std::fabs(C), Nn) + std::pow(std::fabs(S), Nn), -1.0 / Nn);
			const double H = (S >= 0.0 ? T(X) - Z : Z - B(X)) - Shrink;
			return {X, (W(X) - Shrink) * K * C, Z + H * K * S};
		}

		double HalfWidth(double X, double Z, double Shrink = 0.0) const
		{
			const double Zm = Zc(X), Nn = N(X);
			const double H = (Z >= Zm ? T(X) - Zm : Zm - B(X)) - Shrink;
			const double R = std::fabs(Z - Zm) / H;
			return R >= 1.0 ? 0.0 : (W(X) - Shrink) * std::pow(1.0 - std::pow(R, Nn), 1.0 / Nn);
		}

		/** Section angle on the right side where the skin is at height Z. */
		double AngleAt(double X, double Z, double Shrink = 0.0) const
		{
			const double Zm = Zc(X), Nn = N(X);
			const double H = (Z >= Zm ? T(X) - Zm : Zm - B(X)) - Shrink;
			const double R = HS::Clamp01(std::fabs(Z - Zm) / H);
			const double A = std::atan2(R, std::pow(1.0 - std::pow(R, Nn), 1.0 / Nn));
			return Z >= Zm ? A : -A;
		}

		/** The canopy's lower edge: level sill, sweeping up to the top of the cowling at the front. */
		double Sill(double X) const { return Mix(SillZ, T(CockpitFore), Smooth((X - 1.25) / (CockpitFore - 1.25))); }
		double SillAngle(double X) const { return X >= CockpitFore - 1e-9 ? 0.5 * Pi : AngleAt(X, Sill(X)); }
	};

	// --- Wing and tail sections -------------------------------------------------------------------------

	/**
	 * A lifting surface as functions of the span coordinate s: leading and trailing edge x, thickness
	 * ratio, camber, and the placement of (s, x, height above the chord line) in the vehicle.
	 * Kind: 0 wing (s = y), 1 tailplane (s = y), 2 fin (s = z).
	 */
	struct AeroShape
	{
		int Kind = 0;

		/** Rounded tip: 1 inboard, falling to 0 at the very end. */
		double TipFade(double S) const
		{
			const double End = Kind == 0 ? WingTipY : (Kind == 1 ? TailTipY : FinTopZ), Len = Kind == 0 ? 0.22 : 0.12;
			const double A = Kind == 2 ? S : std::fabs(S);
			const double E = HS::Clamp01((A - (End - Len)) / Len);
			return std::sqrt(std::fmax(0.0, 1.0 - E * E));
		}

		double RawLe(double S) const
		{
			const double A = std::fabs(S);
			if (Kind == 0) { return A < 1.0 ? 0.375 + 0.16 * Smooth((1.0 - A) / 0.5) : Mix(0.375, 0.10, (A - 1.0) / (WingTipY - 1.0)); }
			if (Kind == 1) { return Mix(-3.92, -4.10, A / TailTipY); }
			// Fin: swept, with a dorsal fairing that runs forward into the turtledeck.
			return Mix(-3.72, -4.24, HS::Clamp01((S - 0.2) / (FinTopZ - 0.2))) + 0.75 * std::pow(HS::Clamp01((0.62 - S) / 0.42), 2.2);
		}
		double RawTe(double S) const
		{
			if (Kind == 0) { return WingHingeX - 0.35; }
			if (Kind == 1) { return TailHingeX - 0.30; }
			return TailHingeX - Mix(0.40, 0.29, HS::Clamp01((S - 0.2) / (FinTopZ - 0.2)));
		}
		double Le(double S) const { return RawLe(S) - (1.0 - TipFade(S)) * 0.45 * (RawLe(S) - RawTe(S)); }
		double Te(double S) const { return RawTe(S) + (1.0 - TipFade(S)) * 0.10 * (RawLe(S) - RawTe(S)); }
		double Thickness(double S) const
		{
			// Chord grows at the root while the spar's depth stays: the ratio is relative to the raw chord.
			const double A = std::fabs(S);
			const double T = Kind == 0 ? Mix(0.135, 0.115, A / WingTipY) : (Kind == 1 ? 0.095 : 0.09);
			const double Root = Kind == 0 ? 1.85 / (RawLe(S) - RawTe(S)) : 1.0;
			return T * std::fmin(1.0, Root) * TipFade(S);
		}
		double Camber() const { return Kind == 0 ? 0.02 : 0.0; }
		double Height(double S) const { return Kind == 0 ? -0.42 + 0.035 * std::fmax(0.0, std::fabs(S) - 0.6) : (Kind == 1 ? TailZ : 0.0); }

		DVec3 Map(double S, double X, double H) const
		{
			return Kind == 2 ? DVec3{X, -H, S} : DVec3{X, S, Height(S) + H};
		}

		/** NACA four-digit half thickness and camber line (fractions of the chord), closed trailing edge. */
		static double HalfThick(double Xc, double T)
		{
			Xc = HS::Clamp01(Xc);
			return 5.0 * T * (0.2969 * std::sqrt(Xc) - 0.1260 * Xc - 0.3516 * Xc * Xc + 0.2843 * Xc * Xc * Xc - 0.1036 * Xc * Xc * Xc * Xc);
		}
		double CamberAt(double Xc) const
		{
			const double M = Camber(), P = 0.4;
			return Xc < P ? M / (P * P) * (2.0 * P * Xc - Xc * Xc) : M / ((1.0 - P) * (1.0 - P)) * (1.0 - 2.0 * P + 2.0 * P * Xc - Xc * Xc);
		}

		/** Upper (Side > 0) or lower surface height above the chord line at vehicle x. */
		double SurfaceAt(double S, double X, double Side) const
		{
			const double L = Le(S), C = L - Te(S), Xc = HS::Clamp01((L - X) / C);
			return C * (CamberAt(Xc) * TipFade(S) + (Side > 0.0 ? 1.0 : -1.0) * HalfThick(Xc, Thickness(S)));
		}

		/** Point on the section, P in -1..1: lower surface, nose (0), upper surface, back to vehicle x = Xend. */
		DVec3 Skin(double S, double P, double Xend) const
		{
			const double L = Le(S), Lc = L - Xend, X = L - Lc * P * P;
			const double C = L - Te(S), Xc = Lc * P * P / C;
			const double T = HalfThick(Xc, Thickness(S));
			return Map(S, X, C * (CamberAt(Xc) * TipFade(S) + (P >= 0.0 ? T : -T)));
		}
	};

	enum SurfaceId : int { Elevator = 0, Rudder = 1, AileronL = 2, AileronR = 3, FlapL = 4, FlapR = 5, NumSurfaces = 6 };

	/** Hinge origin (hull coordinates) and rest rotation (dihedral) of a control surface. */
	inline void SurfaceHinge(int Id, DVec3& OutPivot, DQuat& OutRest)
	{
		OutRest = DQuat();
		if (Id == Elevator) { OutPivot = {TailHingeX, 0.0, TailZ}; return; }
		if (Id == Rudder) { OutPivot = {TailHingeX, 0.0, 0.95}; return; }
		const double Y = (Id == AileronL || Id == AileronR ? 4.1 : 1.85) * (Id == AileronL || Id == FlapL ? -1.0 : 1.0);
		const AeroShape Wing;
		const double H = 0.5 * (Wing.SurfaceAt(Y, WingHingeX, 1.0) + Wing.SurfaceAt(Y, WingHingeX, -1.0));
		OutPivot = {WingHingeX, Y, Wing.Height(Y) + H};
		OutRest = DQuat::FromAxisAngle({1.0, 0.0, 0.0}, (Y > 0.0 ? 1.0 : -1.0) * std::atan(0.035));
	}

	// --- Landing gear -----------------------------------------------------------------------------------

	/** One gear leg's visual pose in hull coordinates for the solver's state. */
	struct GearPose
	{
		DVec3 Pivot;         // fold pivot (upper leg origin)
		DQuat Leg;           // fold rotation (identity = down)
		DVec3 Wheel;         // wheel centre
		double Reach = 0.0;  // pivot to wheel centre, uncompressed
	};

	constexpr double GearPivotRise = 0.105; // the fold pivot sits inside the wing, above the solver's attach point

	/** Fold: nose leg swings aft (about +Y), mains swing inboard (about X). */
	inline GearPose PoseGear(const ContactSpec& C, double Extension, double Compression)
	{
		GearPose P;
		P.Pivot = C.Attach + DVec3{0.0, 0.0, GearPivotRise};
		P.Reach = C.Length - C.WheelRadius + GearPivotRise;
		const double Fold = (1.0 - Smooth(Extension)) * 0.5 * Pi;
		const bool bNose = std::fabs(C.Attach.Y) < 0.05;
		P.Leg = bNose ? DQuat::FromAxisAngle({0.0, 1.0, 0.0}, Fold)
			: DQuat::FromAxisAngle({1.0, 0.0, 0.0}, C.Attach.Y > 0.0 ? -Fold : Fold);
		P.Wheel = P.Pivot + P.Leg.Rotate({0.0, 0.0, -(P.Reach - Compression)});
		return P;
	}

	// --- Builders ---------------------------------------------------------------------------------------

	/** Livery coordinates of wing-like skins: (x, |y|), and UV0 = (span, signed distance behind the nose). */
	inline void WingUv(Builder& M, size_t From, const AeroShape& A)
	{
		for (size_t I = From; I < M.Out.Vertices.size(); ++I)
		{
			Vertex& V = M.Out.Vertices[I];
			const double S = A.Kind == 2 ? V.Pz : V.Py;
			const double Up = A.Kind == 2 ? -V.Ny : V.Nz;
			V.U0 = static_cast<float>(S);
			// Straight spanwise joints: the wing root's glove and the fin's fairing do not bend them.
			const double Ref = A.Kind == 0 && std::fabs(S) < 1.0 ? 0.375 : (A.Kind == 2 ? Mix(-3.72, -4.24, (S - 0.2) / (FinTopZ - 0.2)) : A.Le(S));
			V.V0 = static_cast<float>((Up >= 0.0 ? 1.0 : -1.0) * (Ref - V.Px));
			V.V1 = A.Kind == 2 ? V.Pz : static_cast<float>(std::fabs(S));
		}
	}

	/** Fixed part of a lifting surface between span stations, cut at Xend (or whole to the trailing edge). */
	inline void FixedPanel(Builder& M, const AeroShape& A, const std::vector<double>& S, bool bCut, double Xcut, Finish F, bool bCapLo, bool bCapHi)
	{
		const size_t From = M.Out.Vertices.size();
		auto End = [&A, bCut, Xcut](double Sp) { return bCut ? Xcut : A.Te(Sp); };
		M.Patch([&](double Sp, double P) { return A.Skin(Sp, P, End(Sp)); }, S, Linear(-1.0, 1.0, 44), F, false, 1.0, 0.0, bCut ? 0.6 : 0.8);
		if (bCut)
		{
			// The cove ahead of the hinge: a shallow concave wall between the skins.
			M.Patch([&](double Sp, double T)
			{
				const DVec3 Lo = A.Skin(Sp, -1.0, Xcut), Hi = A.Skin(Sp, 1.0, Xcut);
				const double H = (Hi - Lo).Length();
				return Lo * (1.0 - T) + Hi * T + DVec3{0.62 * H * std::sin(Pi * T), 0.0, 0.0};
			}, S, Linear(0.0, 1.0, 8), Finish::Cavity, true, 0.35);
		}
		for (int K = 0; K < 2; ++K)
		{
			if (K == 0 ? !bCapLo : !bCapHi) { continue; }
			const double Sp = K == 0 ? S.front() : S.back();
			M.Patch([&](double P, double T) { return A.Skin(Sp, -P, End(Sp)) * (1.0 - T) + A.Skin(Sp, P, End(Sp)) * T; },
				Linear(0.0, 1.0, 20), Linear(0.0, 1.0, 2), F, K == 0, 0.8);
		}
		WingUv(M, From, A);
	}

	/** A control surface from the hinge to the trailing edge, in its hinge frame. */
	inline Section MovingPanel(const AeroShape& A, int Id, const std::vector<double>& S, Finish F, bool bRightHanded)
	{
		const double S0 = S.front(), S1 = S.back();
		Builder M("Surface", bRightHanded);
		const double Xh = A.Kind == 0 ? WingHingeX : TailHingeX;
		auto P = [&A, Xh](double Sp, double Q)
		{
			// Q in -1..1: lower trailing edge, round nose about the hinge line, upper trailing edge.
			const double Nose = 0.35, Aq = std::fabs(Q);
			const double Hi = A.SurfaceAt(Sp, Xh, 1.0), Lo = A.SurfaceAt(Sp, Xh, -1.0);
			const double Mid = 0.5 * (Hi + Lo), R = 0.5 * (Hi - Lo);
			if (Aq < Nose)
			{
				const double Ang = 0.5 * Pi * Q / Nose;
				return A.Map(Sp, Xh + R * std::cos(Ang), Mid + R * std::sin(Ang));
			}
			const double X = Mix(Xh, A.Te(Sp), (Aq - Nose) / (1.0 - Nose));
			return A.Map(Sp, X, A.SurfaceAt(Sp, X, Q));
		};
		const std::vector<double> Q = Linear(-1.0, 1.0, 40);
		M.Patch(P, S, Q, F, false, 1.0, 0.7, 0.9);
		for (int K = 0; K < 2; ++K)
		{
			const double Sp = K == 0 ? S0 : S1;
			M.Patch([&](double T, double V) { return P(Sp, -T) * (1.0 - V) + P(Sp, T) * V; }, Linear(0.0, 1.0, 20), Linear(0.0, 1.0, 2), F, K == 0, 0.85, 0.6, 0.6);
		}
		WingUv(M, 0, A);
		// Trim tab line and hinge fittings.
		if (A.Kind != 2)
		{
			const double Mid = 0.5 * (S0 + S1), Half = 0.36 * (S1 - S0);
			for (const double Sp : {Mid - Half, Mid, Mid + Half})
			{
				if (std::fabs(Sp) < 0.15) { continue; }
				const double Lo = A.Height(Sp) + A.SurfaceAt(Sp, Xh, -1.0);
				M.Box({Xh + 0.02, Sp, Lo - 0.008}, {0.055, 0.014, 0.016}, 0.008, Finish::DarkMetal);
			}
		}
		DVec3 Pivot;
		DQuat Rest;
		SurfaceHinge(Id, Pivot, Rest);
		for (Vertex& V : M.Out.Vertices)
		{
			const DVec3 Pl = Rest.Unrotate(HS::PosOf(V) - Pivot), Nl = Rest.Unrotate(HS::NrmOf(V)), Tl = Rest.Unrotate(DVec3{V.Tx, V.Ty, V.Tz});
			V.Px = static_cast<float>(Pl.X); V.Py = static_cast<float>(Pl.Y); V.Pz = static_cast<float>(Pl.Z);
			V.Nx = static_cast<float>(Nl.X); V.Ny = static_cast<float>(Nl.Y); V.Nz = static_cast<float>(Nl.Z);
			V.Tx = static_cast<float>(Tl.X); V.Ty = static_cast<float>(Tl.Y); V.Tz = static_cast<float>(Tl.Z);
		}
		return M.Out;
	}

	/** Skins, wings, tail, cowling: everything that makes the silhouette. */
	inline Section BuildAirframe(bool bRightHanded)
	{
		Builder M("Airframe", bRightHanded);
		const Fuselage Fu;
		// Going from nose to tail with the angle falling keeps the outside in front.
		auto Loop = [&Fu](double X, double V) { return Fu.At(X, -0.5 * Pi - TwoPi * V); };
		std::vector<double> CowlX = Linear(NoseX - 0.05, CockpitFore, 18);
		M.Patch(Loop, CowlX, Linear(0.0, 1.0, 88), Finish::SkinFuselage, true, 1.0, 0.3, 0.0, -NoseX);
		M.Patch([&Fu](double X, double V)
		{
			const double A = Fu.SillAngle(X);
			return Fu.At(X, Mix(A, -Pi - A, V));
		}, Cosine(CockpitFore, CockpitAft, 40), Linear(0.0, 1.0, 72), Finish::SkinFuselage, true, 1.0, 0.0, 0.5, -CockpitFore);
		M.Patch(Loop, Linear(CockpitAft, -4.86, 56), Linear(0.0, 1.0, 88), Finish::SkinFuselage, true, 1.0, 0.0, 0.0, -CockpitAft);

		// Nose bowl: a quarter-round into the flat face behind the spinner.
		const double Rb = 0.05;
		M.Patch([&Fu, Rb](double T, double V)
		{
			const double A = 0.5 * Pi * T;
			const DVec3 P = Fu.At(NoseX - 0.05, -0.5 * Pi - TwoPi * V, Rb * (1.0 - std::cos(A)));
			return DVec3{NoseX - 0.05 + Rb * std::sin(A), P.Y, P.Z};
		}, Linear(1.0, 0.0, 6), Linear(0.0, 1.0, 88), Finish::SkinFuselage, true, 1.0, 0.0, 0.0);
		M.Patch([&Fu, Rb](double T, double V)
		{
			const DVec3 P = Fu.At(NoseX - 0.05, -0.5 * Pi - TwoPi * V, Rb);
			return DVec3{NoseX, P.Y * T, P.Z * T};
		}, Linear(0.0, 1.0, 6), Linear(0.0, 1.0, 88), Finish::SkinFuselage, true);

		// Tail cone end with the white position light.
		M.Patch([&Fu](double T, double V)
		{
			const DVec3 P = Fu.At(-4.86, -0.5 * Pi - TwoPi * V), C{-4.86, 0.0, 0.14};
			const double A = 0.5 * Pi * T;
			return C + (P - C) * std::cos(A) + DVec3{-0.07 * std::sin(A), 0.0, 0.0};
		}, Linear(0.0, 1.0, 6), Linear(0.0, 1.0, 40), Finish::LensWhite, true);

		// Wings: root fairing panel, the long span ahead of flaps and ailerons, and the tip.
		const AeroShape Wing;
		const double Xc = WingHingeX + 0.006;
		for (const double Side : {1.0, -1.0})
		{
			auto Span = [Side](std::vector<double> S)
			{
				if (Side > 0.0) { return S; }
				std::vector<double> R;
				for (size_t I = S.size(); I-- > 0;) { R.push_back(-S[I]); }
				return R;
			};
			const bool bR = Side > 0.0;
			FixedPanel(M, Wing, Span(Linear(0.30, 0.84, 8)), false, Xc, Finish::SkinWing, !bR, bR);
			FixedPanel(M, Wing, Span(Linear(0.84, 5.31, 40)), true, Xc, Finish::SkinWing, false, false);
			std::vector<double> Tip = Linear(5.31, 5.36, 2);
			for (int I = 1; I <= 12; ++I) { Tip.push_back(5.36 + 0.14 * std::sin(0.5 * Pi * I / 12.0)); }
			FixedPanel(M, Wing, Span(Tip), false, Xc, Finish::SkinWing, bR, !bR);

			// Root fillet: concave blend from the fuselage side onto the wing's upper surface, widening aft.
			const size_t From = M.Out.Vertices.size();
			M.Patch([&](double X, double T)
			{
				const double Yw = Side * 0.75;
				const double Zw = Wing.Height(Yw) + Wing.SurfaceAt(Yw, X, 1.0);
				const double R = Mix(0.035, 0.17, Smooth((0.45 - X) / 1.8));
				const double Zt = Zw + R, Yf = Fu.HalfWidth(X, Zt) - 0.004;
				const double Yo = Fu.HalfWidth(X, Zw) + R;
				// Quadratic from the side skin (vertical) to the wing skin (level): control point in the corner.
				const double A = (1.0 - T) * (1.0 - T), Bq = 2.0 * T * (1.0 - T), Cq = T * T;
				const double Yc = Fu.HalfWidth(X, Zw + 0.3 * R);
				const double Zo = Wing.Height(Yo) + Wing.SurfaceAt(Side * Yo, X, 1.0) + 0.002;
				return DVec3{X, Side * (A * Yf + Bq * Yc + Cq * Yo), A * Zt + Bq * Zw + Cq * Zo};
			}, Linear(0.46, -1.47, 40), Linear(0.0, 1.0, 10), Finish::SkinFuselage, bR, 0.9);
			(void)From;
		}

		// Tailplane and fin.
		AeroShape Stab, Fin;
		Stab.Kind = 1;
		Fin.Kind = 2;
		std::vector<double> Ts;
		for (int I = 0; I <= 10; ++I) { Ts.push_back(-TailTipY + 0.12 * (1.0 - std::cos(0.5 * Pi * I / 10.0))); }
		for (int I = 1; I < 24; ++I) { Ts.push_back(Mix(-TailTipY + 0.12, TailTipY - 0.12, I / 24.0)); }
		for (int I = 10; I >= 0; --I) { Ts.push_back(TailTipY - 0.12 * (1.0 - std::cos(0.5 * Pi * I / 10.0))); }
		FixedPanel(M, Stab, Ts, true, TailHingeX + 0.005, Finish::SkinWing, false, false);
		std::vector<double> Fs = Linear(0.20, FinTopZ - 0.12, 26);
		for (int I = 1; I <= 10; ++I) { Fs.push_back(FinTopZ - 0.12 + 0.12 * std::sin(0.5 * Pi * I / 10.0)); }
		FixedPanel(M, Fin, Fs, true, TailHingeX + 0.005, Finish::SkinTail, false, false);

		// Cowling: two oval cooling inlets with polished lips, a chin intake, exhaust stubs, louvres.
		for (const double Side : {1.0, -1.0})
		{
			const DVec3 C{NoseX, Side * 0.295, 0.02};
			auto Oval = [C](double Ry, double Rz, double V, double X) { return DVec3{C.X + X, C.Y + Ry * std::cos(TwoPi * V), C.Z + Rz * std::sin(TwoPi * V)}; };
			M.Patch([&Oval](double T, double V)
			{
				const double A = Pi * T; // lip: from the face out, around, and into the duct
				const double R = 0.016 * (1.0 - std::cos(A)) * 0.5;
				return Oval(0.125 - 2.0 * R, 0.098 - 2.0 * R, V, -0.004 + 0.022 * std::sin(A));
			}, Linear(0.0, 1.0, 10), Linear(0.0, 1.0, 48), Finish::BareMetal, false, 1.0);
			M.Patch([&Oval](double T, double V) { return Oval(0.093 * (1.0 - T), 0.066 * (1.0 - T), V, 0.0015 + 0.002 * T); },
				Linear(0.0, 1.0, 4), Linear(0.0, 1.0, 48), Finish::Cavity, false, 0.25);
			// Cooling fins of the front cylinder glimpsed in the inlet.
			for (int I = -3; I <= 3; ++I) { M.Box({NoseX + 0.004, Side * 0.295, 0.02 + I * 0.0155}, {0.004, 0.082 * std::sqrt(1.0 - std::pow(I * 0.0155 / 0.066, 2.0)), 0.0028}, 0.0015, Finish::DarkMetal, DQuat(), 0.45); }
			// Exhaust: a bent stub out of the lower cowl.
			const double Zb = Fu.B(1.98);
			M.Tube({{2.12, Side * 0.22, Zb + 0.10}, {2.03, Side * 0.24, Zb - 0.005}, {1.90, Side * 0.25, Zb - 0.055}, {1.74, Side * 0.25, Zb - 0.065}}, 0.034, Finish::HotSteel, 20, 8);
			M.Disc({1.7385, Side * 0.25, Zb - 0.065}, {-1.0, 0.0, 0.0}, 0.028, Finish::Cavity, 20, 0.2);
			// Louvres on the cowl side: five hoods, each a swept half shell.
			for (int I = 0; I < 5; ++I)
			{
				const double X = 2.02 + I * 0.062, Z = -0.13;
				const DVec3 P = Fu.At(X, Side > 0.0 ? Fu.AngleAt(X, Z) : Pi - Fu.AngleAt(X, Z));
				M.Box(P + DVec3{0.0, -Side * 0.002, 0.0}, {0.020, 0.012, 0.075}, 0.0095, Finish::SkinFuselage, DQuat::FromAxisAngle({0.0, 0.0, 1.0}, Side * 0.32));
				M.Box(P + DVec3{-0.021, -Side * 0.001, 0.0}, {0.003, 0.007, 0.066}, 0.002, Finish::Cavity, DQuat(), 0.3);
			}
		}
		// Chin intake with the landing light in it.
		{
			const DVec3 C{NoseX - 0.015, 0.0, -0.245};
			M.Patch([C](double T, double V)
			{
				const double A = Pi * T, R = 0.012 * (1.0 - std::cos(A)) * 0.5;
				const double Cs = std::cos(TwoPi * V), Sn = std::sin(TwoPi * V), K = std::pow(std::pow(std::fabs(Cs), 3.0) + std::pow(std::fabs(Sn), 3.0), -1.0 / 3.0);
				return C + DVec3{0.015 + 0.03 * std::sin(A), (0.150 - 2.0 * R) * K * Cs, (0.075 - 2.0 * R) * K * Sn};
			}, Linear(0.0, 1.0, 10), Linear(0.0, 1.0, 56), Finish::Accent, false);
			M.Patch([C](double T, double V)
			{
				const double Cs = std::cos(TwoPi * V), Sn = std::sin(TwoPi * V), K = std::pow(std::pow(std::fabs(Cs), 3.0) + std::pow(std::fabs(Sn), 3.0), -1.0 / 3.0);
				return C + DVec3{0.0165, 0.127 * (1.0 - T) * K * Cs, 0.052 * (1.0 - T) * K * Sn};
			}, Linear(0.0, 1.0, 4), Linear(0.0, 1.0, 56), Finish::Cavity, false, 0.3);
			std::vector<ProfilePoint> Lamp{{0.0, 0.026, 0.0f, 1.0f}};
			HS::HM::SampleArc(Lamp, 0.0, -0.05, 0.076, 0.5 * Pi, 0.20 * Pi, 10, 0.0f);
			M.Lathe(Lamp, C + DVec3{0.012, 0.0, 0.0}, {1.0, 0.0, 0.0}, Finish::LandingLens, 32);
			M.Ring(C + DVec3{0.018, 0.0, 0.0}, {1.0, 0.0, 0.0}, 0.057, 0.005, Finish::Chrome, 32, 8);
		}

		// Registration on both sides of the rear fuselage, read from outside.
		const char* Reg = "AV-432";
		const double Hr = 0.24, Wr = Builder::TextWidth(Reg, Hr);
		for (const double Side : {1.0, -1.0})
		{
			M.Text(Reg, Hr, 0.034, Finish::Stencil, [&](double X, double Y)
			{
				// Right side: the nose is to the reader's right, so text runs forward; left side: aft.
				const double Vx = Side > 0.0 ? -1.62 - Wr + X : -1.62 - X;
				const double Z = 0.07 + Y;
				const DVec3 P = Fu.At(Vx, Side > 0.0 ? Fu.AngleAt(Vx, Z) : Pi - Fu.AngleAt(Vx, Z));
				return P + DVec3{0.0, Side * 0.0016, 0.0004};
			}, false);
		}
		return M.Out;
	}

	/** Small exterior parts, culled by the renderer at distance: fittings, antennas, probes, lights, screws. */
	inline Section BuildDetails(bool bRightHanded)
	{
		Builder M("Details", bRightHanded);
		const Fuselage Fu;
		const AeroShape Wing;
		auto Top = [&Wing](double X, double Y, double Off) { return DVec3{X, Y, Wing.Height(Y) + Wing.SurfaceAt(Y, X, 1.0) + Off}; };
		auto Under = [&Wing](double X, double Y, double Off) { return DVec3{X, Y, Wing.Height(Y) + Wing.SurfaceAt(Y, X, -1.0) - Off}; };
		const DVec3 UpZ{0.0, 0.0, 1.0}, DownZ{0.0, 0.0, -1.0};

		for (const double Side : {1.0, -1.0})
		{
			// Position light and strobe in the wingtip's leading edge.
			const double Yt = Side * 5.36;
			const DVec3 Tip{Wing.Le(Yt) - 0.045, Yt, Wing.Height(Yt) + 0.012};
			M.Box(Tip + DVec3{0.012, Side * 0.030, 0.0}, {0.062, 0.030, 0.021}, 0.0205, Side > 0.0 ? Finish::LensGreen : Finish::LensRed, DQuat::FromAxisAngle({0.0, 0.0, 1.0}, -Side * 0.45), 1.0, 6);
			M.Box(Tip + DVec3{-0.095, Side * 0.062, 0.0}, {0.030, 0.026, 0.016}, 0.0155, Finish::LensWhite, DQuat::FromAxisAngle({0.0, 0.0, 1.0}, -Side * 0.75), 1.0, 5);
			// Fuel cap: recessed ring, cap, flip tab.
			const DVec3 Cap = Top(0.02, Side * 1.75, 0.0015);
			M.Ring(Cap, UpZ, 0.052, 0.004, Finish::BareMetal, 40, 8);
			M.Rod(Cap + UpZ * 0.004, Cap - UpZ * 0.004, 0.047, Finish::DarkMetal, 36);
			M.Box(Cap + UpZ * 0.006, {0.030, 0.009, 0.004}, 0.003, Finish::WarnRed);
			M.Text("FUEL 100", 0.030, 0.0045, Finish::Stencil, [&](double X, double Y) { return Top(-0.09 + Y, Side * 1.75 + (X - 0.09), 0.0012); }, true);
			M.Text("NO STEP", 0.045, 0.007, Finish::WarnRed, [&](double X, double Y) { return Top(-0.98 + Y, Side * 2.0 + (X - 0.14), 0.0012); }, true);
			// Flap track fairings and their screws.
			for (const double Y : {1.15, 2.05, 2.72, 3.5, 4.8})
			{
				const DVec3 P = Under(-0.98, Side * Y, 0.0);
				M.Box(P + DVec3{0.0, 0.0, -0.002}, {0.15, 0.018, 0.022}, 0.0175, Finish::SkinWing, DQuat::FromAxisAngle({0.0, 1.0, 0.0}, -0.10), 1.0, 5);
			}
			// Stall strip, tie-down ring, static wicks.
			M.Box({Wing.Le(Side * 1.6) + 0.002, Side * 1.6, Wing.Height(Side * 1.6) - 0.006}, {0.008, 0.16, 0.004}, 0.003, Finish::Accent);
			M.Ring(Under(-0.30, Side * 3.3, 0.018), {1.0, 0.0, 0.0}, 0.020, 0.004, Finish::DarkMetal, 24, 8);
			for (const double Y : {5.34, 5.385, 5.43})
			{
				const double Xt = Wing.Te(Side * Y), Zt = Wing.Height(Side * Y);
				M.Rod({Xt + 0.03, Side * Y, Zt}, {Xt - 0.13, Side * Y, Zt - 0.004}, 0.0028, Finish::Rubber, 8);
			}
			for (const double Y : {1.2, 1.5})
			{
				const double Xt = TailHingeX + 0.05;
				M.Box({Xt, Side * Y, TailZ + 0.036}, {0.05, 0.010, 0.006}, 0.004, Finish::DarkMetal);
			}
			// Attitude thruster blocks (the vacuum controls): four ports round each flank, nose and tail.
			for (const double X : {2.38, -4.25})
			{
				const double R = X > 0.0 ? 0.017 : 0.012;
				const double Z = X > 0.0 ? 0.24 : 0.12;
				const double A = Side > 0.0 ? Fu.AngleAt(X, Z) : Pi - Fu.AngleAt(X, Z);
				const DVec3 P = Fu.At(X, A);
				const DVec3 N = DVec3{0.0, P.Y, P.Z - Fu.Zc(X)}.Normalized();
				M.Box(P - N * 0.004, {3.4 * R, 3.0 * R, 0.010}, 0.008, Finish::DarkMetal, Builder::ZTo(N));
				for (int K = 0; K < 4; ++K)
				{
					const DVec3 D = Builder::ZTo(N).Rotate({(K % 2 == 0 ? 1.0 : -1.0) * 1.6 * R, (K / 2 == 0 ? 1.0 : -1.0) * 1.35 * R, 0.0065});
					M.Ring(P + D, N, R, 0.22 * R, Finish::HotSteel, 20, 8);
					M.Disc(P + D * 1.0 + N * 0.0008, N, 0.9 * R, Finish::Cavity, 16, 0.25);
				}
			}
			// Cowl fasteners: a row of quarter-turn studs along the split line and the firewall ring.
			for (int I = 0; I < 9; ++I)
			{
				const double X = 1.93 + I * 0.083;
				const DVec3 P = Fu.At(X, Side > 0.0 ? Fu.AngleAt(X, 0.055) : Pi - Fu.AngleAt(X, 0.055));
				const DVec3 N{0.1, Side, 0.0};
				M.Rod(P + N * 0.0022, P - N * 0.003, 0.0085, Finish::BareMetal, 14, 0.001);
			}
			for (int I = 0; I < 8; ++I)
			{
				const double A = -1.35 + I * 0.32, Ar = Side > 0.0 ? A : Pi - A;
				const DVec3 P = Fu.At(1.885, Ar), Pn = Fu.At(1.885, Ar + 0.01) - Fu.At(1.885, Ar - 0.01);
				const DVec3 N = DVec3{0.0, Pn.Z, -Pn.Y}.Normalized();
				M.Rod(P + N * 0.0022, P - N * 0.003, 0.0085, Finish::BareMetal, 14, 0.001);
			}
			// Boarding step and grab handle.
			M.Tube({{-0.72, Side * 0.46, -0.52}, {-0.72, Side * 0.66, -0.74}, {-0.72, Side * 0.74, -0.79}, {-0.72, Side * 0.80, -0.79}}, 0.013, Finish::DarkMetal, 12, 6);
			M.Box({-0.72, Side * 0.80, -0.783}, {0.075, 0.058, 0.008}, 0.006, Finish::Rubber);
			{
				const double X0 = -0.62, X1 = -0.84, Z = 0.56;
				const double Y0 = Fu.HalfWidth(X0, Z), Y1 = Fu.HalfWidth(X1, Z);
				M.Tube({{X0, Side * (Y0 - 0.01), Z}, {X0 - 0.015, Side * (Y0 + 0.035), Z + 0.012}, {X1 + 0.015, Side * (Y1 + 0.035), Z + 0.012}, {X1, Side * (Y1 - 0.01), Z}}, 0.0085, Finish::Chrome, 12, 6);
			}
		}

		// Pitot-static mast under the left wing.
		{
			const DVec3 P = Under(-0.10, -3.6, 0.0);
			M.Box(P + DownZ * 0.055, {0.034, 0.006, 0.065}, 0.0055, Finish::SkinWing);
			M.Rod(P + DVec3{0.24, 0.0, -0.122}, P + DVec3{-0.06, 0.0, -0.122}, 0.011, Finish::BareMetal, 16, 0.004);
			M.Rod(P + DVec3{0.275, 0.0, -0.122}, P + DVec3{0.235, 0.0, -0.122}, 0.007, Finish::HotSteel, 14, 0.002);
		}
		// Antennas: two blades and a GPS puck on the turtledeck, a whip under the belly.
		auto Blade = [&M](const DVec3& O, double H, double Chord, double Sweep, double Dir)
		{
			M.Patch([=](double S, double V)
			{
				const double C = Chord * Mix(1.0, 0.55, S), A = TwoPi * V;
				return O + DVec3{-Sweep * S + 0.5 * C * std::cos(A), 0.0085 * Mix(1.0, 0.5, S) * std::sin(A), Dir * H * S};
			}, Linear(0.0, 1.0, 6), Linear(0.0, 1.0, 28), Finish::SkinFuselage, Dir > 0.0);
			M.Rod(O + DVec3{-Sweep, 0.0, Dir * H - 0.002 * Dir}, O + DVec3{-Sweep - 0.002, 0.0, Dir * H}, 0.003, Finish::SkinFuselage, 8);
			M.Box(O + DVec3{0.0, 0.0, Dir * 0.001}, {0.62 * Chord, 0.020, 0.004}, 0.003, Finish::SkinFuselage);
		};
		Blade({-1.05, 0.0, Fu.T(-1.05) - 0.004}, 0.21, 0.10, 0.075, 1.0);
		Blade({-1.75, 0.0, Fu.T(-1.75) - 0.004}, 0.13, 0.08, 0.05, 1.0);
		Blade({-1.40, 0.0, Fu.B(-1.40) + 0.004}, 0.12, 0.09, 0.05, -1.0);
		M.Box({-0.68, 0.0, Fu.T(-0.68) + 0.002}, {0.058, 0.042, 0.013}, 0.0125, Finish::Composite, DQuat::FromAxisAngle({0.0, 1.0, 0.0}, -0.21), 1.0, 5);
		// Anti-collision beacons: fin tip and belly.
		std::vector<ProfilePoint> Dome{{0.0, 0.052, 0.0f, 1.0f}};
		HS::HM::SampleArc(Dome, 0.0, 0.024, 0.028, 0.45 * Pi, 0.0, 8, 0.0f);
		Dome.push_back({0.028, 0.0, 0.0f, 1.0f});
		M.Lathe(Dome, {-4.52, 0.0, FinTopZ - 0.015}, UpZ, Finish::Beacon, 28);
		M.Lathe(Dome, {0.05, 0.0, Fu.B(0.05) + 0.003}, DownZ, Finish::Beacon, 28);
		M.Ring({0.05, 0.0, Fu.B(0.05)}, DownZ, 0.031, 0.004, Finish::BareMetal, 28, 8);
		// Fuel drains, static ports, tail tie-down.
		M.Rod({-0.05, 0.12, Fu.B(-0.05) + 0.02}, {-0.05, 0.12, Fu.B(-0.05) - 0.018}, 0.007, Finish::BareMetal, 12);
		M.Ring({-4.45, 0.0, Fu.B(-4.45) - 0.014}, {0.0, 1.0, 0.0}, 0.020, 0.004, Finish::DarkMetal, 24, 8);
		// Vacuum drive: a small bell let into the belly line behind the wing, one each side.
		for (const double Side : {1.0, -1.0})
		{
			const DVec3 O{-1.72, Side * 0.315, -0.235};
			std::vector<ProfilePoint> Bell;
			for (int I = 0; I <= 10; ++I) { const double T = I / 10.0; Bell.push_back({0.030 + 0.045 * std::sqrt(T), 0.10 - 0.02 - 0.20 * T, 0.0f, 1.0f}); }
			HS::HM::SampleArc(Bell, 0.071, -0.12, 0.004, 0.0, -Pi, 6, 1.0f);
			for (int I = 10; I >= 0; --I) { const double T = I / 10.0; Bell.push_back({0.024 + 0.043 * std::sqrt(T), 0.10 - 0.02 - 0.20 * T, 0.0f, static_cast<float>(0.15 + 0.6 * T)}); }
			Bell.push_back({0.0, 0.08, 0.0f, 0.1f});
			M.Lathe(Bell, O, {1.0, 0.0, 0.0}, Finish::HotSteel, 40);
			M.Box(O + DVec3{0.16, -Side * 0.045, 0.02}, {0.17, 0.095, 0.075}, 0.05, Finish::DarkMetal, DQuat::FromAxisAngle({0.0, 0.0, 1.0}, Side * 0.10), 1.0, 6);
		}
		// Livery coordinates for the painted small parts on the wing.
		for (Vertex& V : M.Out.Vertices)
		{
			if (static_cast<int>(V.B * 32.0f + 0.5f) == static_cast<int>(Finish::SkinWing)) { V.V1 = std::fabs(V.Py); }
		}
		return M.Out;
	}

	/** Everything inside the canopy: tub, seat, harness, panel, coaming, consoles, stick, pedals. */
	inline Section BuildCockpit(bool bRightHanded)
	{
		Builder M("Cockpit", bRightHanded);
		const Fuselage Fu;
		const double In = 0.028; // skin to liner
		const double X0 = CockpitAft + 0.012, X1 = 1.80;
		// Liner: both side walls from the sill down to the floor, facing in; then the floor.
		for (const double Side : {1.0, -1.0})
		{
			auto Wall = [&](double X, double T)
			{
				const double As = Fu.AngleAt(X, Fu.Sill(X) - 0.002, In), Af = Fu.AngleAt(X, FloorZ, In);
				DVec3 P = Fu.At(X, Mix(As, Af, T), In);
				P.Y *= Side;
				return P;
			};
			M.Patch(Wall, Linear(X0, X1, 36), Linear(0.0, 1.0, 14), Finish::CockpitGrey, Side > 0.0, 0.75);
			// Sill cap: a padded rail over the cut edge of the skin.
			M.Patch([&](double X, double T)
			{
				const double A = Fu.SillAngle(X);
				DVec3 O = Fu.At(X, A), I = Fu.At(X, Fu.AngleAt(X, Fu.Sill(X) - 0.002, In), In);
				const double Lift = 0.006 * std::sin(Pi * T);
				return DVec3{X, Side * Mix(O.Y, I.Y, T), Mix(O.Z, I.Z, T) + Lift};
			}, Linear(X0, CockpitFore - 0.02, 40), Linear(0.0, 1.0, 6), Finish::CockpitBlack, Side > 0.0, 0.95);
			// Stringers and a wiring loom along the liner.
			for (const double Z : {0.20, -0.08})
			{
				std::vector<DVec3> P;
				for (int I = 0; I <= 8; ++I) { const double X = Mix(-0.30, 1.72, I / 8.0); P.push_back({X, Side * (Fu.HalfWidth(X, Z, In) - 0.007), Z}); }
				M.Tube(P, Z > 0.0 ? 0.011 : 0.007, Z > 0.0 ? Finish::BareMetal : Finish::Rubber, 8, 3, 0.8);
			}
			for (int I = 0; I < 4; ++I)
			{
				const double X = -0.05 + I * 0.42;
				std::vector<DVec3> P;
				for (int K = 0; K <= 6; ++K) { const double Z = Mix(0.38, -0.28, K / 6.0); P.push_back({X, Side * (Fu.HalfWidth(X, Z, In) - 0.004), Z}); }
				M.Strap(P, {1.0, 0.0, 0.0}, 0.034, 0.012, Finish::CockpitGrey);
			}
		}
		M.Patch([&](double X, double T) { return DVec3{X, Mix(-1.0, 1.0, T) * Fu.HalfWidth(X, FloorZ, In), FloorZ}; }, Linear(X0, X1, 12), Linear(0.0, 1.0, 6), Finish::CockpitGrey, false, 0.55);
		// Bulkheads: seat-back wall (carries the canopy's rear arch) and the firewall.
		M.Patch([&](double T, double Z)
		{
			const double X = X0;
			return DVec3{X, Mix(-1.0, 1.0, T) * Fu.HalfWidth(X, Z, 0.006), Z};
		}, Linear(0.0, 1.0, 10), Cosine(FloorZ, Fu.T(X0) - 0.0065, 30), Finish::CockpitGrey, false, 0.7);
		M.Patch([&](double T, double Z) { return DVec3{X1, Mix(-1.0, 1.0, T) * Fu.HalfWidth(X1, Z, 0.01), Z}; },
			Linear(0.0, 1.0, 8), Linear(FloorZ, 0.62, 12), Finish::DarkMetal, true, 0.4);
		// Parcel shelf nets, first aid box and extinguisher behind the seat.
		M.Box({-0.30, 0.33, 0.30}, {0.055, 0.10, 0.075}, 0.015, Finish::WarnRed);
		M.Rod({-0.315, -0.36, 0.40}, {-0.315, -0.36, 0.08}, 0.045, Finish::WarnRed, 24, 0.03);
		M.Rod({-0.315, -0.36, 0.45}, {-0.315, -0.36, 0.39}, 0.018, Finish::BareMetal, 16);

		// Coaming: the glareshield from the panel to the windscreen base, with a padded, stitched lip.
		M.Patch([&](double X, double T)
		{
			const double S = Mix(-1.0, 1.0, T), Zd = Mix(0.733, 0.640, (X - 1.12) / 0.72);
			const double Y = std::fmax(0.02, Fu.HalfWidth(X, Zd, 0.010));
			return DVec3{X, S * Y, Zd + 0.012 * (1.0 - S * S)};
		}, Linear(1.12, 1.84, 16), Linear(0.0, 1.0, 20), Finish::CockpitBlack, false, 0.95);
		{
			const double Y = Fu.HalfWidth(1.12, 0.72, 0.012);
			std::vector<DVec3> P;
			for (int I = 0; I <= 10; ++I) { const double S = -1.0 + 0.2 * I; P.push_back({1.12 + 0.02 * S * S, S * Y, 0.7235 + 0.012 * (1.0 - S * S)}); }
			M.Tube(P, 0.0135, Finish::Leather, 14, 5);
		}

		// Instrument panel: crackle-black face at x = 1.19 (AAVAircraft puts the displays on it).
		M.Box({1.205, 0.0, 0.530}, {0.015, 0.492, 0.176}, 0.008, Finish::CockpitBlack);
		for (const double Side : {1.0, -1.0})
		{
			for (const double Z : {0.372, 0.690}) { M.Bolt({1.190, Side * 0.475, Z}, {-1.0, 0.0, 0.0}, 0.0045, Finish::BareMetal); }
			M.Bolt({1.190, Side * 0.118, 0.690}, {-1.0, 0.0, 0.0}, 0.0035, Finish::BareMetal);
		}
		// Control row: a slotted guide and a placard under each lever.
		const double CtlY[7] = {-0.38, -0.30, -0.18, -0.08, 0.18, 0.28, 0.38};
		const char* CtlName[7] = {"GEAR", "FLAP", "ENG", "ASST", "PARK", "LAND", "CNPY"};
		auto PanelText = [&M](const char* Str, double Yc, double Z, double H, Finish F)
		{
			const double Wt = Builder::TextWidth(Str, H);
			// The pilot looks along +X with +Y to the right: the line runs toward +Y.
			M.Text(Str, H, 0.16 * H, F, [=](double X, double Y) { return DVec3{1.1892, Yc - 0.5 * Wt + X, Z + Y}; }, true);
		};
		for (int I = 0; I < 7; ++I)
		{
			M.Box({1.1895, CtlY[I], 0.415}, {0.0022, 0.021, 0.034}, 0.002, Finish::DarkMetal);
			M.Box({1.1880, CtlY[I], 0.415}, {0.0010, 0.0045, 0.027}, 0.0009, Finish::Cavity, DQuat(), 0.3);
			PanelText(CtlName[I], CtlY[I], 0.3655, 0.0085, Finish::Placard);
		}
		// Sub-panel: two rows of circuit breakers with white collars, and warning placards.
		M.Box({1.245, 0.0, 0.265}, {0.012, 0.44, 0.080}, 0.006, Finish::CockpitBlack, DQuat::FromAxisAngle({0.0, 1.0, 0.0}, -0.22));
		for (int R = 0; R < 2; ++R)
		{
			for (int I = 0; I < 9; ++I)
			{
				const double Y = 0.075 + I * 0.040, Z = 0.292 - R * 0.045;
				const DVec3 N = DVec3{-1.0, 0.0, 0.22}.Normalized(), O{1.2325 + (0.265 - Z) * -0.224 + 0.0, Y, Z};
				M.Rod(O + N * 0.003, O - N * 0.004, 0.0088, Finish::Placard, 14, 0.001);
				M.Rod(O + N * ((I * 7 + R * 3) % 11 == 0 ? 0.018 : 0.011), O, 0.0058, Finish::Rubber, 12, 0.0015);
			}
		}
		for (int I = 0; I < 6; ++I)
		{
			const double Y = -0.36 + I * 0.050, Z = 0.270;
			const DVec3 N = DVec3{-1.0, 0.0, 0.22}.Normalized(), O{1.2325, Y, Z};
			M.Rod(O + N * 0.004, O - N * 0.004, 0.009, Finish::BareMetal, 6, 0.001);
			M.Rod(O + DVec3{-0.026, 0.0, I % 2 == 0 ? 0.012 : -0.010}, O, 0.0036, Finish::Chrome, 12, 0.003);
		}

		// Side consoles: left with throttle quadrant, right with switches and rotary knobs.
		for (const double Side : {1.0, -1.0})
		{
			M.Box({0.62, Side * 0.470, -0.060}, {0.50, 0.060, 0.170}, 0.016, Finish::CockpitGrey, DQuat(), 0.9);
			M.Box({0.62, Side * 0.470, 0.1105}, {0.475, 0.052, 0.004}, 0.003, Finish::CockpitBlack);
			for (const double X : {0.17, 1.07}) { for (const double Dy : {-0.042, 0.042}) { M.Bolt({X, Side * 0.470 + Dy, 0.1145}, {0.0, 0.0, 1.0}, 0.0036); } }
		}
		// Throttle quadrant: slotted arc housing and two levers.
		M.Lathe({{0.0, 0.040, 0.0f, 1.0f}, {0.100, 0.040, 0.7f, 1.0f}, {0.106, 0.034, 0.7f, 1.0f}, {0.106, -0.034, 0.7f, 1.0f}, {0.100, -0.040, 0.7f, 1.0f}, {0.0, -0.040, 0.0f, 1.0f}},
			{0.74, -0.470, 0.100}, {0.0, 1.0, 0.0}, Finish::DarkMetal, 48);
		for (int I = 0; I < 2; ++I)
		{
			const double Y = -0.487 + I * 0.034, A = I == 0 ? 0.35 : -0.15;
			const DVec3 O{0.74, Y, 0.100}, D{std::sin(A), 0.0, std::cos(A)};
			M.Rod(O + D * 0.165, O + D * 0.05, 0.0052, Finish::Chrome, 12);
			if (I == 0) { M.Box(O + D * 0.180, {0.018, 0.013, 0.016}, 0.011, Finish::Rubber, DQuat(), 1.0, 5); }
			else { M.Rod(O + D * 0.190, O + D * 0.162, 0.013, Finish::WarnRed, 18, 0.005); }
		}
		for (int I = 0; I < 5; ++I)
		{
			const DVec3 O{0.26 + I * 0.062, 0.455, 0.1145};
			M.Rod(O + DVec3{0.0, 0.0, 0.005}, O, 0.0085, Finish::BareMetal, 6, 0.001);
			M.Rod(O + DVec3{I % 3 == 0 ? -0.012 : 0.012, 0.0, 0.028}, O, 0.0036, Finish::Chrome, 12, 0.003);
		}
		for (int I = 0; I < 3; ++I)
		{
			const DVec3 O{0.68 + I * 0.105, 0.474, 0.1145};
			M.Rod(O + DVec3{0.0, 0.0, 0.007}, O, 0.026, Finish::BareMetal, 32, 0.002);
			M.Rod(O + DVec3{0.0, 0.0, 0.026}, O, 0.019, Finish::Rubber, 24, 0.004);
			M.Box(O + DVec3{0.0, 0.010, 0.0265}, {0.0014, 0.007, 0.0008}, 0.0006, Finish::Placard);
		}
		M.Text("CABIN HEAT", 0.012, 0.0018, Finish::Placard, [](double X, double Y) { return DVec3{0.72 + Y, 0.434 + X * 0.8, 0.1152}; }, true);
		M.Text("THROTTLE", 0.012, 0.0018, Finish::Placard, [](double X, double Y) { return DVec3{0.56 + Y, -0.518 + X * 0.9, 0.1152}; }, true);

		// Seat: pan, cushions with bolsters, reclined back, headrest, rails.
		const DQuat Lean = DQuat::FromAxisAngle({0.0, 1.0, 0.0}, -0.20);
		M.Box({0.20, 0.0, -0.185}, {0.27, 0.235, 0.050}, 0.020, Finish::Composite, DQuat(), 0.7);
		M.Box({0.21, 0.0, -0.085}, {0.255, 0.165, 0.055}, 0.045, Finish::Leather, DQuat::FromAxisAngle({0.0, 1.0, 0.0}, -0.10), 1.0, 7);
		for (const double Side : {1.0, -1.0})
		{
			M.Box({0.20, Side * 0.195, -0.070}, {0.255, 0.045, 0.062}, 0.040, Finish::Leather, DQuat::FromAxisAngle({0.0, 1.0, 0.0}, -0.10), 1.0, 7);
			M.Box({-0.105, Side * 0.200, 0.270}, {0.062, 0.042, 0.300}, 0.038, Finish::Leather, Lean, 1.0, 7);
			M.Rod({0.46, Side * 0.20, -0.265}, {-0.28, Side * 0.20, -0.265}, 0.014, Finish::Chrome, 12);
			// Shoulder and lap straps to the central buckle.
			M.Strap({{-0.215, Side * 0.075, 0.640}, {-0.120, Side * 0.080, 0.560}, {-0.035, Side * 0.085, 0.340}, {0.035, Side * 0.070, 0.120}, {0.190, Side * 0.020, -0.012}}, {0.0, 1.0, 0.0}, 0.046, 0.0035, Finish::Webbing);
			M.Strap({{0.010, Side * 0.245, -0.120}, {0.060, Side * 0.215, -0.010}, {0.150, Side * 0.110, -0.008}, {0.205, Side * 0.025, -0.010}}, {1.0, Side * 0.35, 0.0}, 0.046, 0.0035, Finish::Webbing);
			M.Box({-0.030, Side * 0.085, 0.330}, {0.006, 0.028, 0.020}, 0.004, Finish::BareMetal, Lean);
		}
		M.Box({-0.120, 0.0, 0.270}, {0.050, 0.168, 0.330}, 0.045, Finish::Leather, Lean, 1.0, 7);
		for (const double Z : {0.05, 0.19, 0.33, 0.47}) { M.Box({-0.063 - 0.203 * (Z - 0.27), 0.0, Z}, {0.010, 0.150, 0.058}, 0.0099, Finish::Leather, Lean, 1.0, 6); }
		M.Box({-0.165, 0.0, 0.300}, {0.018, 0.235, 0.370}, 0.016, Finish::Composite, Lean);
		M.Box({-0.245, 0.0, 0.750}, {0.038, 0.125, 0.080}, 0.034, Finish::Leather, Lean, 1.0, 7);
		for (const double Side : {1.0, -1.0}) { M.Rod({-0.240, Side * 0.06, 0.70}, {-0.215, Side * 0.06, 0.58}, 0.006, Finish::Chrome, 10); }
		M.Lathe({{0.0, 0.010, 0.0f, 1.0f}, {0.024, 0.010, 0.5f, 1.0f}, {0.030, 0.004, 0.8f, 1.0f}, {0.030, -0.006, 0.8f, 1.0f}}, {0.205, 0.0, 0.000}, {0.25, 0.0, 1.0}, Finish::BareMetal, 28);
		M.Box({0.2075, 0.0, 0.0115}, {0.020, 0.005, 0.003}, 0.002, Finish::WarnRed, DQuat::FromAxisAngle({0.0, 1.0, 0.0}, 0.245));

		// Stick: gimbal boot, tube, moulded grip with trigger and hat switch.
		std::vector<ProfilePoint> Boot{{0.0, 0.105, 0.0f, 1.0f}, {0.018, 0.105, 0.0f, 1.0f}};
		for (int I = 0; I <= 24; ++I) { const double T = I / 24.0; Boot.push_back({Mix(0.022, 0.085, T * T) + 0.004 * std::sin(TwoPi * 4.0 * T), 0.100 - 0.10 * T, 0.0f, 1.0f}); }
		M.Lathe(Boot, {0.700, 0.0, FloorZ + 0.002}, {0.0, 0.0, 1.0}, Finish::Rubber, 40);
		M.Tube({{0.700, 0.0, -0.21}, {0.690, 0.0, -0.08}, {0.665, 0.0, 0.03}}, 0.0115, Finish::DarkMetal, 14, 6);
		M.Box({0.655, 0.0, 0.085}, {0.021, 0.017, 0.062}, 0.016, Finish::Rubber, DQuat::FromAxisAngle({0.0, 1.0, 0.0}, -0.22), 1.0, 6);
		M.Box({0.640, 0.0, 0.150}, {0.027, 0.022, 0.018}, 0.012, Finish::Rubber, DQuat::FromAxisAngle({0.0, 1.0, 0.0}, -0.35), 1.0, 5);
		M.Rod({0.634, 0.008, 0.177}, {0.638, 0.008, 0.160}, 0.0055, Finish::WarnRed, 14);
		M.Rod({0.628, -0.009, 0.180}, {0.634, -0.009, 0.160}, 0.0065, Finish::DarkMetal, 8);
		M.Box({0.683, 0.0, 0.118}, {0.006, 0.006, 0.015}, 0.005, Finish::WarnRed);

		// Nose-wheel tunnel between the pilot's feet, and rudder pedals with toe brakes.
		M.Box({1.36, 0.0, -0.225}, {0.44, 0.118, 0.090}, 0.030, Finish::CockpitGrey, DQuat(), 0.7);
		for (const double Side : {1.0, -1.0})
		{
			const DQuat Tilt = DQuat::FromAxisAngle({0.0, 1.0, 0.0}, 0.45);
			M.Box({1.52, Side * 0.225, -0.130}, {0.007, 0.052, 0.080}, 0.005, Finish::BareMetal, Tilt);
			for (int I = 0; I < 5; ++I) { M.Box({1.512 + 0.013 * (I - 2), Side * 0.225, -0.130 + 0.028 * (I - 2)}, {0.004, 0.046, 0.005}, 0.003, Finish::Rubber, Tilt); }
			M.Tube({{1.56, Side * 0.225, -0.07}, {1.62, Side * 0.225, 0.02}, {1.68, Side * 0.225, 0.10}}, 0.010, Finish::DarkMetal, 10, 4);
		}
		return M.Out;
	}

	/** Canopy frame (opaque), pivot frame. */
	inline Section BuildCanopyFrame(bool bRightHanded)
	{
		Builder M("CanopyFrame", bRightHanded);
		const Fuselage Fu;
		const DVec3 Piv = CanopyPivot();
		// A band of the canopy surface, outside and inside faces plus its free edges.
		auto Shell = [&Fu, &Piv](double X, double A, double Off) { return Fu.At(X, A, -Off) - Piv; };
		const double Out = 0.0035, Inn = -0.022;
		auto Band = [&](auto&& P, const std::vector<double>& U)
		{
			// P(u, w, off): u along the band, w across it 0..1; oriented so that du x dw points outside.
			M.Patch([&](double U1, double W1) { return P(U1, W1, Out); }, U, Linear(0.0, 1.0, 3), Finish::CockpitBlack, false, 1.0, 0.0, 0.5);
			M.Patch([&](double U1, double W1) { return P(U1, W1, Inn); }, U, Linear(0.0, 1.0, 3), Finish::CockpitBlack, true, 0.9);
			M.Patch([&](double U1, double W1) { return P(U1, 1.0, Mix(Out, Inn, W1)); }, U, Linear(0.0, 1.0, 2), Finish::CockpitBlack, false);
			M.Patch([&](double U1, double W1) { return P(U1, 0.0, Mix(Out, Inn, W1)); }, U, Linear(0.0, 1.0, 2), Finish::CockpitBlack, true);
		};
		// Bows across the bubble: rear arch and the windscreen bow over the panel.
		auto Bow = [&](double Xc, double Half)
		{
			Band([&, Xc, Half](double V, double W, double Off)
			{
				const double X = Xc + Mix(-Half, Half, W), A = Fu.SillAngle(X);
				return Shell(X, Mix(Pi - A, A, V), Off);
			}, Linear(0.0, 1.0, 48));
		};
		Bow(CockpitAft + 0.032, 0.028);
		Bow(1.16, 0.016);
		// Side rails along the sill.
		for (const double Side : {1.0, -1.0})
		{
			Band([&, Side](double X, double W, double Off)
			{
				const double A = Fu.SillAngle(X), D = 0.052 * (Side > 0.0 ? W : 1.0 - W);
				const double Lim = std::fmin(A + D, 0.5 * Pi);
				DVec3 P = Shell(X, Lim, Off);
				P.Y *= Side;
				return P;
			}, Linear(CockpitFore - 0.004, CockpitAft + 0.004, 44));
			// Latch lever, fixed hinge arms and gas strut end.
			const double Xl = 0.62, Zl = SillZ + 0.045;
			const double Y = Side * (Fu.HalfWidth(Xl, Zl) - 0.032);
			M.Box(DVec3{Xl, Y, Zl} - Piv, {0.050, 0.007, 0.010}, 0.006, Finish::WarnRed);
			M.Rod(DVec3{Xl + 0.045, Y + Side * 0.012, Zl} - Piv, DVec3{Xl + 0.045, Y - Side * 0.010, Zl} - Piv, 0.010, Finish::BareMetal, 14);
			M.Box({0.030, Side * 0.17, 0.006}, {0.055, 0.016, 0.010}, 0.007, Finish::DarkMetal);
		}
		return M.Out;
	}

	/** Canopy glass, pivot frame: one bubble, outside face (the frame carries the inside). */
	inline Section BuildCanopyGlass(bool bRightHanded)
	{
		Builder M("CanopyGlass", bRightHanded);
		const Fuselage Fu;
		const DVec3 Piv = CanopyPivot();
		M.Patch([&](double X, double V)
		{
			const double A = Fu.SillAngle(X);
			return Fu.At(X, Mix(A, Pi - A, V)) - Piv;
		}, Cosine(CockpitFore - 0.002, CockpitAft, 52), Linear(0.0, 1.0, 48), Finish::Chrome);
		return M.Out;
	}

	/** Spinner and hub (always shown), pivot at PropPivot, axis +X. */
	inline Section BuildSpinner(bool bRightHanded)
	{
		Builder M("Spinner", bRightHanded);
		std::vector<ProfilePoint> P;
		for (int I = 0; I <= 28; ++I)
		{
			const double T = 0.5 * Pi * I / 28.0;
			P.push_back({0.185 * std::pow(std::sin(T), 0.85), 0.05 + 0.27 * std::cos(T), 0.0f, 1.0f});
		}
		P.push_back({0.185, 0.012, 0.6f, 1.0f});
		HS::HM::SampleArc(P, 0.177, 0.008, 0.008, 0.0, -0.5 * Pi, 5, 0.8f);
		P.push_back({0.0, 0.0, 0.0f, 0.4f});
		M.Lathe(P, {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, Finish::Chrome, 72);
		for (int I = 0; I < 12; ++I)
		{
			const double A = TwoPi * (I + 0.5) / 12.0;
			const DVec3 N{0.0, std::cos(A), std::sin(A)};
			M.Rod(DVec3{0.030, 0.0, 0.0} + N * 0.1868, DVec3{0.030, 0.0, 0.0} + N * 0.18, 0.005, Finish::DarkMetal, 10, 0.001);
		}
		return M.Out;
	}

	/** Three scimitar blades, twisted for a 1.05 m pitch; orange tips. */
	inline Section BuildBlades(bool bRightHanded)
	{
		Builder M("Blades", bRightHanded);
		const HS::Curve Chord{{0.15, 0.25, 0.45, 0.70, 0.85, 0.90}, {0.062, 0.092, 0.128, 0.108, 0.070, 0.018}};
		for (int B = 0; B < 3; ++B)
		{
			const double Phi = TwoPi * B / 3.0;
			const DVec3 Er{0.0, std::sin(Phi), std::cos(Phi)}, Et{0.0, std::cos(Phi), -std::sin(Phi)}, Ex{1.0, 0.0, 0.0};
			auto P = [&](double R, double Q)
			{
				const double Beta = std::atan2(1.05, TwoPi * R), C = Chord(R);
				const DVec3 Cd = Et * std::cos(Beta) + Ex * std::sin(Beta);          // towards the leading edge
				const DVec3 Nd = Cross(Er, -Cd);
				const double Xc = Q * Q, T = AeroShape::HalfThick(Xc, Mix(0.20, 0.075, Smooth((R - 0.15) / 0.35)));
				const double Sweep = 0.055 * std::pow((R - 0.15) / 0.75, 2.0);
				return Er * R + Cd * (C * (0.35 - Xc) - Sweep) + Nd * (C * (0.03 * std::sin(Pi * Xc) + (Q >= 0.0 ? T : -T))) + Ex * 0.075;
			};
			M.Patch(P, Linear(0.15, 0.79, 22), Linear(-1.0, 1.0, 26), Finish::Composite, false, 1.0, 0.0, 0.4);
			M.Patch(P, Linear(0.79, PropRadius, 8), Linear(-1.0, 1.0, 26), Finish::Accent, false, 1.0, 0.0, 0.4);
		}
		M.SetUv1(0, [](const DVec3& V, double& A, double& B) { A = std::sqrt(V.Y * V.Y + V.Z * V.Z); B = 0.0; });
		return M.Out;
	}

	/** The spinning propeller's blur: an annulus seen from both sides. UV1 = (radius, angle / 2 pi). */
	inline Section BuildPropDisc(bool bRightHanded)
	{
		Builder M("PropDisc", bRightHanded);
		for (int F = 0; F < 2; ++F)
		{
			M.Patch([](double R, double A) { return DVec3{0.075, R * std::cos(TwoPi * A), R * std::sin(TwoPi * A)}; },
				Linear(0.17, PropRadius, 8), Linear(0.0, 1.0, 96), Finish::Composite, F == 1);
		}
		int32_t I = 0;
		for (Vertex& V : M.Out.Vertices)
		{
			const int32_t K = (I++ / 9) % 97;
			V.U1 = std::sqrt(V.Py * V.Py + V.Pz * V.Pz);
			V.V1 = static_cast<float>(K) / 96.0f;
		}
		return M.Out;
	}

	/** Gear parts for a solver leg. Upper: fold pivot at the origin. Lower and Wheel: wheel centre at the origin. */
	struct GearMesh
	{
		Section Upper, Lower, Wheel;
	};

	inline GearMesh BuildGear(const ContactSpec& C, bool bRightHanded)
	{
		GearMesh G;
		const bool bNose = std::fabs(C.Attach.Y) < 0.05;
		const double Out = C.Attach.Y >= 0.0 ? 1.0 : -1.0;
		const double R = C.WheelRadius, W = bNose ? 0.055 : 0.066; // tyre half width
		const double Reach = C.Length - R + GearPivotRise;
		const double Crown = R + 0.035;                             // fork crown above the axle
		const double Barrel = Reach - Crown - 0.155;                // outer cylinder length: 15 cm of bright piston shows
		{
			Builder M("GearUpper", bRightHanded);
			const DVec3 Tx = bNose ? DVec3{0.0, 1.0, 0.0} : DVec3{1.0, 0.0, 0.0};
			M.Rod(Tx * 0.095, Tx * -0.095, 0.024, Finish::DarkMetal, 24);
			M.Rod({0.0, 0.0, 0.03}, {0.0, 0.0, -Barrel}, bNose ? 0.033 : 0.038, Finish::SkinFuselage, 28);
			M.Ring({0.0, 0.0, -Barrel}, {0.0, 0.0, 1.0}, bNose ? 0.031 : 0.036, 0.007, Finish::BareMetal, 32, 10);
			M.Ring({0.0, 0.0, -0.55 * Barrel}, {0.0, 0.0, 1.0}, bNose ? 0.033 : 0.038, 0.005, Finish::DarkMetal, 32, 8);
			// Drag brace up into the well, and the hydraulic line clipped down the leg.
			const DVec3 Br = bNose ? DVec3{-0.26, 0.0, 0.0} : DVec3{0.0, -0.24 * Out, 0.0};
			M.Rod(DVec3{0.0, 0.0, -0.62 * Barrel}, Br, 0.014, Finish::BareMetal, 16);
			M.Tube({{0.022, 0.032, 0.02}, {0.030, 0.034, -0.4 * Barrel}, {0.026, 0.034, -0.85 * Barrel}, {0.04, 0.045, -Barrel - 0.05}, {0.02, 0.05, -Barrel - 0.10}}, 0.0055, Finish::Rubber, 8, 6);
			// Leg door: a curved plate on the side that faces down when folded.
			const DVec3 N = bNose ? DVec3{1.0, 0.0, 0.0} : DVec3{0.0, Out, 0.0};
			const DVec3 S = bNose ? DVec3{0.0, 1.0, 0.0} : DVec3{-Out, 0.0, 0.0};
			const double Half = bNose ? 0.10 : 0.115, Off = 0.076, Zlo = -(Reach - R - 0.02);
			for (int F = 0; F < 2; ++F)
			{
				M.Patch([&](double A, double Z) { return S * (A * Half) + N * (Off - 0.012 * A * A + (F == 0 ? 0.004 : -0.004)) + DVec3{0.0, 0.0, Z}; },
					Linear(-1.0, 1.0, 10), Linear(0.0, Zlo, 8), F == 0 ? Finish::SkinFuselage : Finish::DarkMetal, F == 0, 1.0, 0.8, 0.8);
			}
			for (const double Z : {-0.10, 0.8 * Zlo}) { M.Rod(N * 0.03 + DVec3{0.0, 0.0, Z}, N * (Off - 0.002) + DVec3{0.0, 0.0, Z}, 0.010, Finish::DarkMetal, 12); }
			G.Upper = M.Out;
		}
		{
			Builder M("GearLower", bRightHanded);
			M.Rod({0.0, 0.0, Crown + 0.30}, {0.0, 0.0, Crown - 0.005}, bNose ? 0.023 : 0.027, Finish::Chrome, 28);
			const double Ya = W + 0.024;
			if (bNose)
			{
				M.Box({0.0, 0.0, Crown + 0.006}, {0.034, Ya + 0.016, 0.017}, 0.012, Finish::SkinFuselage, DQuat(), 1.0, 4);
				for (const double Sd : {1.0, -1.0}) { M.Box({0.0, Sd * Ya, 0.5 * Crown - 0.008}, {0.027, 0.0095, 0.5 * Crown + 0.028}, 0.008, Finish::SkinFuselage); }
				M.Rod({0.0, Ya + 0.018, 0.0}, {0.0, -Ya - 0.018, 0.0}, 0.012, Finish::BareMetal, 20);
			}
			else
			{
				M.Box({0.0, -Out * 0.5 * Ya, Crown + 0.006}, {0.036, 0.5 * Ya + 0.036, 0.019}, 0.014, Finish::SkinFuselage, DQuat(), 1.0, 4);
				M.Box({0.0, -Out * Ya, 0.5 * Crown - 0.010}, {0.032, 0.012, 0.5 * Crown + 0.034}, 0.010, Finish::SkinFuselage);
				M.Rod({0.0, -Out * (Ya + 0.022), 0.0}, {0.0, Out * (0.8 * W), 0.0}, 0.015, Finish::BareMetal, 20);
				// Brake: caliper over the disc's rear edge with its line.
				M.Box({-0.088, -Out * (W + 0.004), 0.018}, {0.026, 0.019, 0.034}, 0.006, Finish::DarkMetal);
				M.Bolt({-0.088, -Out * (W + 0.023), 0.032}, {0.0, -Out, 0.0}, 0.0055);
				M.Bolt({-0.088, -Out * (W + 0.023), 0.004}, {0.0, -Out, 0.0}, 0.0055);
				M.Tube({{-0.088, -Out * (W + 0.02), 0.052}, {-0.075, -Out * (W + 0.045), 0.12}, {-0.045, -Out * 0.06, Crown + 0.03}, {-0.03, -Out * 0.035, Crown + 0.16}}, 0.0045, Finish::Rubber, 8, 6);
			}
			// Torque link: the scissor behind the piston.
			const double Zk = Crown + 0.085;
			for (const double Sd : {1.0, -1.0})
			{
				M.Rod({-0.030, Sd * 0.018, Crown + 0.012}, {-0.105, Sd * 0.006, Zk}, 0.0075, Finish::BareMetal, 10);
				M.Rod({-0.105, Sd * 0.006, Zk}, {-0.034, Sd * 0.018, Crown + 0.158}, 0.0075, Finish::BareMetal, 10);
			}
			M.Rod({-0.105, 0.017, Zk}, {-0.105, -0.017, Zk}, 0.009, Finish::DarkMetal, 14);
			G.Lower = M.Out;
		}
		{
			Builder M("Wheel", bRightHanded);
			const DVec3 Ax{0.0, 1.0, 0.0}, O{0.0, 0.0, 0.0};
			const double Rim = 0.56 * R;
			// Tyre: superelliptic carcass with circumferential grooves cut into the tread.
			std::vector<ProfilePoint> T;
			const int Nt = 84;
			for (int I = 0; I <= Nt; ++I)
			{
				const double A = Mix(0.86 * Pi, -0.86 * Pi, static_cast<double>(I) / Nt), Ca = std::cos(A), Sa = std::sin(A);
				const double K = std::pow(std::pow(std::fabs(Ca), 2.6) + std::pow(std::fabs(Sa), 2.6), -1.0 / 2.6);
				const double Rc = 0.5 * (R + Rim) + 0.008, Hr = R - Rc;
				double Rr = Rc + Hr * K * Ca;
				const double Z = W * K * Sa;
				double Groove = 0.0;
				if (Ca > 0.0) { for (const double G0 : {-0.46, 0.0, 0.46}) { Groove = std::fmax(Groove, 1.0 - Smooth(std::fabs(Z / W - G0) / 0.10)); } }
				Rr -= 0.0055 * Groove;
				T.push_back({Rr, Z, 0.0f, static_cast<float>(1.0 - 0.6 * Groove)});
			}
			M.Lathe(T, O, Ax, Finish::Rubber, 60);
			// Split rim, both faces: flange, dished web, hub, bolts and lightening holes.
			for (const double Sd : {1.0, -1.0})
			{
				std::vector<ProfilePoint> P{{0.0, 0.56 * W, 0.0f, 1.0f}, {0.026, 0.56 * W, 0.8f, 1.0f}, {0.030, 0.52 * W, 0.8f, 1.0f}, {0.034, 0.30 * W, 0.0f, 0.7f}};
				P.push_back({0.78 * Rim, 0.36 * W, 0.0f, 0.8f});
				P.push_back({0.92 * Rim, 0.74 * W, 0.4f, 0.9f});
				HS::HM::SampleArc(P, Rim, 0.76 * W, 0.010, Pi, 0.0, 8, 0.9f);
				P.push_back({Rim + 0.010, 0.5 * W, 0.0f, 0.5f});
				M.Lathe(P, O, Ax * Sd, Finish::BareMetal, 56);
				for (int I = 0; I < 6; ++I)
				{
					const double A = TwoPi * I / 6.0, Ah = A + Pi / 6.0;
					const DVec3 E{std::cos(A), 0.0, std::sin(A)}, Eh{std::cos(Ah), 0.0, std::sin(Ah)};
					M.Bolt(E * (0.44 * Rim) + Ax * (Sd * 0.315 * W), Ax * Sd, 0.0062, Finish::DarkMetal);
					M.Ring(Eh * (0.62 * Rim) + Ax * (Sd * 0.345 * W), Ax * Sd, 0.015, 0.0028, Finish::BareMetal, 20, 6);
					M.Disc(Eh * (0.62 * Rim) + Ax * (Sd * 0.352 * W), Ax * Sd, 0.0145, Finish::Cavity, 16, 0.2);
				}
			}
			// Drilled brake disc on the inboard side of the mains.
			if (!bNose)
			{
				M.Rod({0.0, -Out * (W + 0.008), 0.0}, {0.0, -Out * (W + 0.001), 0.0}, 0.105, Finish::HotSteel, 56, 0.001);
				M.Rod({0.0, -Out * (W + 0.013), 0.0}, {0.0, -Out * 0.5 * W, 0.0}, 0.050, Finish::DarkMetal, 32, 0.003);
			}
			G.Wheel = M.Out;
		}
		// Painted gear parts sit in a plain field of the livery (white; the nose door in the belly's graphite).
		for (Section* Part : {&G.Upper, &G.Lower, &G.Wheel})
		{
			for (Vertex& V : Part->Vertices)
			{
				const bool bDoor = Part == &G.Upper && bNose && V.Px > 0.05f;
				V.U1 = 0.0f;
				V.V1 = bDoor ? -0.5f : 0.6f;
			}
		}
		return G;
	}

	/** Wheel wells: the opening (dark, shown with the gear out) and the closed door skin (gear up). */
	inline void BuildWells(const AircraftSpec& S, bool bRightHanded, Section& OutOpen, Section& OutClosed)
	{
		Builder Open("WellsOpen", bRightHanded), Closed("WellsClosed", bRightHanded);
		const Fuselage Fu;
		const AeroShape Wing;
		for (int I = 0; I < S.NumContacts; ++I)
		{
			const ContactSpec& C = S.Contacts[I];
			if (C.Kind != ContactKind::Gear) { continue; }
			const GearPose Up = PoseGear(C, 0.0, 0.0);
			const double R = C.WheelRadius + 0.02;
			if (std::fabs(C.Attach.Y) < 0.05)
			{
				// Nose well: along the keel from behind the folded wheel to the pivot.
				auto P = [&](double X, double T, double Off)
				{
					const double Y = Mix(-0.105, 0.105, T), A = -0.5 * Pi + Y / (Fu.W(X) * 1.1);
					return Fu.At(X, A, -Off);
				};
				const std::vector<double> Xs = Linear(Up.Wheel.X - R, C.Attach.X + 0.07, 16), Ts = Linear(0.0, 1.0, 6);
				Open.Patch([&](double X, double T) { return P(X, T, 0.002); }, Xs, Ts, Finish::Cavity, true, 0.25);
				Closed.Patch([&](double X, double T) { return P(X, T, 0.002); }, Xs, Ts, Finish::SkinFuselage, true, 1.0, 1.0, 1.0, -NoseX);
			}
			else
			{
				const double Side = C.Attach.Y > 0.0 ? 1.0 : -1.0;
				// Main well: a slot for the leg that widens into a round bay for the wheel.
				const double Yw = std::fabs(Up.Wheel.Y), Y0 = std::fmax(0.42, Yw - R), Y1 = std::fabs(C.Attach.Y) + 0.05, Xm = C.Attach.X;
				auto P = [&](double Y, double T)
				{
					const double D = (Y - Yw) / R;
					const double Round = std::fabs(D) < 1.0 ? R * std::sqrt(1.0 - D * D) : 0.0;
					const double Half = std::fmax(Round, Y > Yw ? 0.12 : 0.0);
					const double X = Xm + Mix(Half, -Half, T), Ys = Side * Y;
					return DVec3{X, Ys, Wing.Height(Ys) + Wing.SurfaceAt(Ys, X, -1.0) - 0.002};
				};
				const std::vector<double> Ys = Linear(Y0, Y1, 44), Ts = Linear(0.0, 1.0, 6);
				Open.Patch(P, Ys, Ts, Finish::Cavity, Side > 0.0, 0.25);
				const size_t From = Closed.Out.Vertices.size();
				Closed.Patch(P, Ys, Ts, Finish::SkinWing, Side > 0.0, 1.0, 1.0, 1.0);
				WingUv(Closed, From, Wing); // the same panel grid as the skin around it
			}
		}
		OutOpen = Open.Out;
		OutClosed = Closed.Out;
	}

	/** Everything the renderer needs, in the frames listed in the header comment. */
	struct AircraftMeshSet
	{
		Section Airframe, Details, Cockpit, CanopyFrame, CanopyGlass, Spinner, Blades, PropDisc, WellsOpen, WellsClosed;
		Section Surfaces[NumSurfaces];
		std::vector<GearMesh> Gear; // one per gear contact, in contact order
	};

	inline AircraftMeshSet BuildAircraftMeshes(const AircraftSpec& S, bool bRightHanded = true)
	{
		AircraftMeshSet M;
		M.Airframe = BuildAirframe(bRightHanded);
		M.Details = BuildDetails(bRightHanded);
		M.Cockpit = BuildCockpit(bRightHanded);
		M.CanopyFrame = BuildCanopyFrame(bRightHanded);
		M.CanopyGlass = BuildCanopyGlass(bRightHanded);
		M.Spinner = BuildSpinner(bRightHanded);
		M.Blades = BuildBlades(bRightHanded);
		M.PropDisc = BuildPropDisc(bRightHanded);
		AeroShape Wing, Stab, Fin;
		Stab.Kind = 1;
		Fin.Kind = 2;
		M.Surfaces[AileronL] = MovingPanel(Wing, AileronL, Linear(-5.30, -2.90, 20), Finish::SkinWing, bRightHanded);
		M.Surfaces[AileronR] = MovingPanel(Wing, AileronR, Linear(2.90, 5.30, 20), Finish::SkinWing, bRightHanded);
		M.Surfaces[FlapL] = MovingPanel(Wing, FlapL, Linear(-2.86, -0.85, 18), Finish::SkinWing, bRightHanded);
		M.Surfaces[FlapR] = MovingPanel(Wing, FlapR, Linear(0.85, 2.86, 18), Finish::SkinWing, bRightHanded);
		// Rudder and elevators follow the rounded tips, sampled densely where the outline curves.
		auto ToTip = [](double A, double End)
		{
			std::vector<double> Stations = Linear(A, End - 0.12, 16);
			for (int I = 1; I <= 8; ++I) { Stations.push_back(End - 0.12 + 0.1195 * std::sin(0.5 * Pi * I / 8.0)); }
			return Stations;
		};
		const std::vector<double> ElevR = ToTip(0.13, TailTipY);
		std::vector<double> ElevL;
		for (size_t I = ElevR.size(); I-- > 0;) { ElevL.push_back(-ElevR[I]); }
		M.Surfaces[Rudder] = MovingPanel(Fin, Rudder, ToTip(RudderBottomZ, FinTopZ), Finish::SkinTail, bRightHanded);
		// The elevator is two halves on one torque tube, with room for the rudder between them.
		M.Surfaces[Elevator] = MovingPanel(Stab, Elevator, ElevL, Finish::SkinWing, bRightHanded);
		{
			Builder Tube("Elevator", bRightHanded);
			Tube.Rod({0.0, -0.16, 0.0}, {0.0, 0.16, 0.0}, 0.016, Finish::DarkMetal, 16);
			for (const Section& Part : {MovingPanel(Stab, Elevator, ElevR, Finish::SkinWing, bRightHanded), Tube.Out})
			{
				const int32_t Base = static_cast<int32_t>(M.Surfaces[Elevator].Vertices.size());
				M.Surfaces[Elevator].Vertices.insert(M.Surfaces[Elevator].Vertices.end(), Part.Vertices.begin(), Part.Vertices.end());
				for (const int32_t I : Part.Triangles) { M.Surfaces[Elevator].Triangles.push_back(I + Base); }
			}
		}
		for (int I = 0; I < S.NumContacts; ++I)
		{
			if (S.Contacts[I].Kind == ContactKind::Gear) { M.Gear.push_back(BuildGear(S.Contacts[I], bRightHanded)); }
		}
		BuildWells(S, bRightHanded, M.WellsOpen, M.WellsClosed);
		return M;
	}
} // namespace AV::Flight::Mesh
