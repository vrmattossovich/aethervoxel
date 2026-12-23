// Copyright AetherVoxel. All rights reserved.
//
// AVRocketDetailMesh.h — the Kestrel's hard-surface detail, built on the smooth stages of
// AVRocketMesh.h with the kit of AVHardSurface.h (engine-free, tested in CI).
//
// The stages' shape is the flight model's and does not change. This adds:
//   Ship     cable raceways, thruster pods, crew hatch, window frames, flap hinges, service panel,
//            handrails, engine boots on the base plate, lettering
//   Booster  propellant downcomer and raceway with brackets, interstage flange and vents, fin root
//            fairings, foot actuators, engine boots, lettering
//   ShipLegs sleeve, piston collar, side braces, hydraulic lines and ribbed pads on the leg struts
//   Bells    stiffener hoops, coolant manifold and drain lines, in the engine's gimbal frame
//   Cabin    instrument panel with hood and lever guides, seat with harness, side consoles,
//            lockers, frames, ceiling hatch and floor plate
//
// Vehicle coordinates (metres, X up the stack, Y right, Z dorsal), except the bells.

#pragma once

#include "Pure/AVHardSurface.h"
#include "Pure/AVRocketMesh.h"

#include <cmath>
#include <vector>

namespace AV::Rocket::DetailMesh
{
	namespace HS = AV::HardSurface;
	namespace RM = AV::Rocket::Mesh;
	using HS::Builder;
	using HS::Finish;
	using HS::Linear;
	using HS::Mix;
	using RM::Section;

	/** A stage's outside: azimuth Th runs from +Y toward +Z. */
	struct Skin
	{
		const StageSpec* St = nullptr;

		double Radius(double X) const { return St->Role == StageRole::Ship ? RM::ShipRadiusAt(*St, X) : St->Radius; }

		DVec3 Normal(double X, double Th) const
		{
			double Nx = 0.0, Nr = 1.0;
			if (St->Role == StageRole::Ship && X > St->BaseX + 0.02) { RM::ShipSlopeAt(*St, X, Nx, Nr); }
			return DVec3{Nx, Nr * std::cos(Th), Nr * std::sin(Th)}.Normalized();
		}

		DVec3 At(double X, double Th, double Lift = 0.0) const
		{
			const double R = Radius(X);
			return DVec3{X, R * std::cos(Th), R * std::sin(Th)} + Normal(X, Th) * Lift;
		}

		/** Local X up the hull, Y around (falling azimuth), Z out. */
		DQuat Frame(double X, double Th) const
		{
			const DVec3 N = Normal(X, Th), Around{0.0, std::sin(Th), -std::cos(Th)};
			return BasisToQuat(Cross(Around, N).Normalized(), Around, N);
		}
	};

	/** Low domed fastener (50 triangles). */
	inline void Stud(Builder& M, const DVec3& O, const DVec3& N, double Radius)
	{
		M.Lathe({{0.0, 0.62 * Radius, 0.0f, 1.0f}, {0.62 * Radius, 0.52 * Radius, 0.3f, 1.0f}, {0.96 * Radius, 0.22 * Radius, 0.5f, 1.0f}, {1.05 * Radius, -0.1 * Radius, 0.0f, 0.6f}}, O, N, Finish::BareMetal, 8);
	}

	/** Bolted plate that follows the hull: centre (X, Th), half sizes Hx up and Ha around (m). */
	inline void Plate(Builder& M, const Skin& K, double X, double Th, double Hx, double Ha, double Lift, Finish F, int BoltsX, int BoltsA)
	{
		auto P = [&](double A, double B)
		{
			const double Xx = X + A * Hx, E = std::fmin((1.0 - std::fabs(A)) * Hx, (1.0 - std::fabs(B)) * Ha);
			return K.At(Xx, Th - B * Ha / K.Radius(Xx), Mix(-0.004, Lift, HS::Smooth(E / 0.008)));
		};
		auto Steps = [](double H)
		{
			const double E = 0.008 / H;
			std::vector<double> S{-1.0, -1.0 + 0.5 * E};
			for (const double T : Linear(-1.0 + E, 1.0 - E, 6)) { S.push_back(T); }
			S.push_back(1.0 - 0.5 * E);
			S.push_back(1.0);
			return S;
		};
		M.Patch(P, Steps(Hx), Steps(Ha), F, false, 1.0, 0.7, 0.7);
		auto BoltAt = [&](double A, double B)
		{
			const double Xx = X + A * (Hx - 0.03), T = Th - B * (Ha - 0.03) / K.Radius(Xx);
			Stud(M, K.At(Xx, T, Lift - 0.0005), K.Normal(Xx, T), 0.009);
		};
		for (const double S : {-1.0, 1.0})
		{
			for (int I = 0; I < BoltsX; ++I) { BoltAt(-1.0 + 2.0 * I / (BoltsX - 1), S); }
			for (int I = 1; I + 1 < BoltsA; ++I) { BoltAt(S, -1.0 + 2.0 * I / (BoltsA - 1)); }
		}
	}

	/** Lettering on the hull, centred: upright (across the hull) or running up the stack. */
	inline void Label(Builder& M, const Skin& K, const char* Str, double X, double Th, double Height, Finish F, bool bUpStack)
	{
		const double W = Builder::TextWidth(Str, Height);
		// Facing the hull with the nose up, the reader's right is the direction of falling azimuth.
		M.Text(Str, Height, 0.15 * Height, F, [&K, X, Th, W, Height, bUpStack](double Tx, double Ty)
		{
			const double A = Tx - 0.5 * W, B = Ty - 0.5 * Height;
			const double Xx = X + (bUpStack ? A : B), Right = bUpStack ? -B : A;
			return K.At(Xx, Th - Right / K.Radius(Xx), 0.0025 + 0.006 * Height); // big letters are seen from afar: clear of the hull's depth
		}, true);
	}

	/** Straight duct up a cylindrical barrel, with brackets. */
	inline void Raceway(Builder& M, const Skin& K, double X0, double X1, double Th, double HalfW, double HalfH)
	{
		const DQuat Q = K.Frame(X0, Th);
		M.Box(K.At(0.5 * (X0 + X1), Th, HalfH), {0.5 * (X1 - X0), HalfW, HalfH}, 0.35 * HalfH, Finish::BareMetal, Q);
		const int N = static_cast<int>((X1 - X0) / 0.9) + 1;
		for (int I = 0; I <= N; ++I)
		{
			const double X = Mix(X0 + 0.12, X1 - 0.12, static_cast<double>(I) / N);
			M.Box(K.At(X, Th, HalfH + 0.006), {0.030, HalfW + 0.008, HalfH + 0.004}, 0.006, Finish::DarkMetal, Q, 1.0, 1);
			for (const double S : {-1.0, 1.0})
			{
				const double T = Th + S * (HalfW + 0.030) / K.Radius(X);
				M.Box(K.At(X, T, 0.006), {0.030, 0.028, 0.006}, 0.003, Finish::DarkMetal, K.Frame(X, T), 1.0, 1);
				Stud(M, K.At(X, T, 0.0115), K.Normal(X, T), 0.010);
			}
		}
		for (const double X : {X0, X1})
		{
			M.Box(K.At(X, Th, HalfH + 0.004), {0.10, HalfW + 0.030, HalfH + 0.014}, 0.020, Finish::DarkMetal, Q);
		}
	}

	/** Fairing with four thruster bells: out, both ways around, and down the stack. */
	inline void ThrusterPod(Builder& M, const Skin& K, double X, double Th)
	{
		const DQuat Q = K.Frame(X, Th);
		auto P = [&](double A, double B, double C) { return K.At(X, Th) + Q.Rotate({A, B, C}); };
		M.Box(P(0.0, 0.0, 0.040), {0.24, 0.16, 0.075}, 0.060, Finish::Composite, Q, 1.0, 6);
		auto Bell = [&](const DVec3& O, const DVec3& Dir)
		{
			M.Lathe({{0.056, 0.060, 0.8f, 0.8f}, {0.060, 0.063, 1.0f, 1.0f}, {0.065, 0.059, 1.0f, 1.0f}, {0.048, 0.022, 0.2f, 1.0f}, {0.036, -0.010, 0.0f, 0.7f}}, O, Dir, Finish::HotSteel, 28);
			M.Lathe({{0.0, -0.004, 0.0f, 0.2f}, {0.020, 0.0, 0.0f, 0.3f}, {0.043, 0.030, 0.0f, 0.6f}, {0.057, 0.060, 0.5f, 0.9f}}, O, Dir, Finish::Cavity, 28, 0.6);
		};
		Bell(P(0.06, 0.0, 0.110), Q.Rotate({0.0, 0.0, 1.0}));
		Bell(P(0.06, 0.150, 0.050), Q.Rotate({0.0, 1.0, 0.15}));
		Bell(P(0.06, -0.150, 0.050), Q.Rotate({0.0, -1.0, 0.15}));
		Bell(P(-0.225, 0.0, 0.050), Q.Rotate({-1.0, 0.0, 0.15}));
		for (const double S : {-1.0, 1.0}) { Stud(M, P(0.19, S * 0.10, 0.108), Q.Rotate({0.35, 0.0, 1.0}), 0.010); }
	}

	/** Collars where a stage's bells pass through its base plate, and lines across the plate. */
	inline void EngineBoots(Builder& M, const StageSpec& St)
	{
		const DVec3 Down{-1.0, 0.0, 0.0};
		for (const DVec3& O : RM::EngineMounts(St))
		{
			const DVec3 C{St.BaseX, O.Y, O.Z};
			const double R = 0.86 * St.Engine.ExitRadius;
			M.Lathe({{R - 0.050, 0.015, 0.0f, 0.4f}, {R - 0.040, 0.050, 0.6f, 0.8f}, {R - 0.015, 0.060, 0.9f, 1.0f}, {R + 0.020, 0.045, 0.6f, 1.0f}, {R + 0.035, 0.0, 0.2f, 0.7f}}, C, Down, Finish::DarkMetal, 48);
			for (int I = 0; I < 12; ++I)
			{
				const double A = TwoPi * I / 12.0;
				Stud(M, C + DVec3{-0.054, (R - 0.002) * std::cos(A), (R - 0.002) * std::sin(A)}, Down, 0.010);
			}
		}
		// Heat-shield blanket seams: a ring near the rim with fasteners.
		const double Rr = St.Radius - 0.16;
		M.Ring({St.BaseX - 0.004, 0.0, 0.0}, Down, Rr, 0.012, Finish::BareMetal, 96, 8);
		for (int I = 0; I < 36; ++I) { const double A = TwoPi * I / 36.0; Stud(M, {St.BaseX, (Rr + 0.045) * std::cos(A), (Rr + 0.045) * std::sin(A)}, Down, 0.011); }
	}

	inline Section BuildShip(const RocketSpec& S, bool bRightHanded)
	{
		Builder M("ShipDetail", bRightHanded);
		const StageSpec& Sh = S.Stages[S.ShipIndex()];
		Skin K;
		K.St = &Sh;
		const double Dorsal = 0.5 * Pi, Barrel = Sh.TopX - Sh.NoseLength;
		EngineBoots(M, Sh);
		for (const double D : {-0.62, 0.62}) { Raceway(M, K, 1.5, Barrel - 0.3, Dorsal + D, 0.060, 0.028); }
		for (const double D : {-1.15, 1.15}) { ThrusterPod(M, K, Barrel - 0.2, Dorsal + D); ThrusterPod(M, K, 1.10, Dorsal + D); }
		Label(M, K, "KESTREL", 0.5 * Barrel + 0.6, Dorsal, 0.62, Finish::Stencil, true);
		Label(M, K, "AV-01", 1.55, Dorsal, 0.24, Finish::Accent, false);

		// Window frames: a raised, bolted surround for each cabin window.
		for (int I = 0; I < RM::NumCabinWindows; ++I)
		{
			const double Th = RM::CabinWindowAngle(I);
			const DQuat Q = K.Frame(S.CabinX, Th);
			auto P = [&](double A, double B, double C) { return K.At(S.CabinX, Th) + Q.Rotate({A, B, C}); };
			const double Ha = RM::CabinWindowHalfAlong + 0.012, Hb = 0.158;
			for (const double E : {-1.0, 1.0})
			{
				M.Box(P(E * Ha, 0.0, 0.018), {0.022, Hb + 0.016, 0.022}, 0.010, Finish::DarkMetal, Q);
				M.Box(P(0.0, E * Hb, 0.018), {Ha + 0.016, 0.014, 0.022}, 0.009, Finish::DarkMetal, Q);
				for (int J = -1; J <= 1; ++J) { Stud(M, P(E * Ha, 0.055 * J * 2.0, 0.0395), Q.Rotate({0.0, 0.0, 1.0}), 0.008); }
				for (int J = -2; J <= 2; ++J) { Stud(M, P(0.115 * J, E * Hb, 0.0395), Q.Rotate({0.0, 0.0, 1.0}), 0.007); }
			}
		}
		// Crew hatch on the right side: door, seal frame, hinges, handle, port and rescue lettering.
		{
			const double Th = 0.50, X = S.CabinX - 0.30; // between the flap's hinge line and the windows
			Plate(M, K, X, Th, 0.56, 0.42, 0.012, Finish::DarkMetal, 9, 7);
			Plate(M, K, X, Th, 0.47, 0.33, 0.026, Finish::BareMetal, 0, 0);
			const DQuat Q = K.Frame(X, Th);
			auto P = [&](double A, double B, double C) { return K.At(X, Th) + Q.Rotate({A, B, C}); };
			for (const double E : {-0.27, 0.27}) { M.Rod(P(E - 0.075, 0.385, 0.026), P(E + 0.075, 0.385, 0.026), 0.024, Finish::DarkMetal, 18); }
			M.Lathe({{0.090, 0.004, 0.0f, 0.6f}, {0.094, 0.022, 0.6f, 0.9f}, {0.110, 0.028, 0.9f, 1.0f}, {0.128, 0.020, 0.7f, 1.0f}, {0.134, -0.004, 0.2f, 0.7f}}, P(0.24, 0.0, 0.024), Q.Rotate({0.0, 0.0, 1.0}), Finish::BareMetal, 36);
			M.Disc(P(0.24, 0.0, 0.036), Q.Rotate({0.0, 0.0, 1.0}), 0.094, Finish::CockpitBlack, 32);
			M.Rod(P(-0.12, -0.10, 0.052), P(-0.12, -0.10, 0.015), 0.050, Finish::DarkMetal, 28, 0.006);
			M.Rod(P(-0.12, -0.13, 0.060), P(-0.12, 0.07, 0.060), 0.013, Finish::WarnRed, 14);
			Label(M, K, "RESCUE", X - 0.68, Th, 0.080, Finish::WarnRed, false);
		}
		// Handrails beside the raceways, and a service panel with propellant couplings near the base.
		for (int I = 0; I < 8; ++I)
		{
			const double X = 2.4 + 1.05 * I, Th = Dorsal - 0.86;
			M.Tube({K.At(X - 0.20, Th, 0.0), K.At(X - 0.19, Th, 0.065), K.At(X + 0.19, Th, 0.065), K.At(X + 0.20, Th, 0.0)}, 0.012, Finish::Accent, 10, 5);
		}
		Plate(M, K, 4.90, Pi - 0.25, 0.34, 0.27, 0.010, Finish::DarkMetal, 6, 5); // above the aft flap
		for (int I = 0; I < 4; ++I)
		{
			const double X = 4.75 + 0.30 * (I / 2), Th = Pi - 0.25 + (I % 2 == 0 ? -0.075 : 0.075);
			const DVec3 N = K.Normal(X, Th);
			M.Lathe({{0.0, 0.022, 0.0f, 0.4f}, {0.030, 0.022, 0.0f, 0.4f}, {0.034, 0.046, 0.6f, 0.9f}, {0.046, 0.050, 0.9f, 1.0f}, {0.052, 0.044, 0.7f, 1.0f}, {0.052, 0.012, 0.0f, 0.7f}, {0.068, 0.006, 0.5f, 0.8f}}, K.At(X, Th, 0.006), N, I < 2 ? Finish::BareMetal : Finish::Accent, 28);
		}
		Label(M, K, "FUEL", 5.32, Pi - 0.25, 0.070, Finish::Placard, false);
		// Flap hinge lines: knuckled barrels on a fairing.
		for (int I = 0; I < NumFlaps; ++I)
		{
			double Chord = 0.0, Span = 0.0;
			RM::FlapSize(S.Flaps, I, Chord, Span);
			const double Xc = I < 2 ? S.Flaps.ForeX : S.Flaps.AftX, Th = I % 2 == 0 ? Pi : 0.0;
			const int Knuckles = 9;
			for (int J = 0; J < Knuckles; ++J)
			{
				const double X0 = Xc + Chord * (static_cast<double>(J) / Knuckles - 0.5) + 0.008, X1 = X0 + Chord / Knuckles - 0.016;
				M.Rod(K.At(X0, Th, 0.010), K.At(X1, Th, 0.010), 0.088, J % 2 == 0 ? Finish::DarkMetal : Finish::BareMetal, 24, 0.010);
			}
		}
		// Air data probes and an antenna farm on the dorsal nose.
		for (const double D : {-0.35, 0.35})
		{
			const double X = Barrel + 0.45;
			const DVec3 O = K.At(X, Dorsal + D);
			const DQuat Q = K.Frame(X, Dorsal + D);
			M.Rod(O + Q.Rotate({0.0, 0.0, 0.10}), O, 0.012, Finish::BareMetal, 12);
			M.Rod(O + Q.Rotate({0.17, 0.0, 0.10}), O + Q.Rotate({-0.02, 0.0, 0.10}), 0.009, Finish::HotSteel, 12, 0.003);
		}
		M.SetUv1(0, [](const DVec3&, double& U, double& V) { U = 0.0; V = 0.0; }); // plain field of the livery
		return M.Out;
	}

	inline Section BuildBooster(const RocketSpec& S, bool bRightHanded)
	{
		Builder M("BoosterDetail", bRightHanded);
		const StageSpec& B = S.Stages[0];
		Skin K;
		K.St = &B;
		const double Dorsal = 0.5 * Pi;
		EngineBoots(M, B);
		Raceway(M, K, B.BaseX + 0.6, B.TopX - B.InterstageLength - 0.25, 0.25 * Pi, 0.075, 0.035);
		// Propellant downcomer: insulated pipe with bellows and saddle clamps, turning into the tank at the top.
		{
			const double Th = 0.75 * Pi, X0 = B.TankBottomX - 0.3, X1 = -9.5;
			const DVec3 N = K.Normal(X0, Th);
			M.Tube({K.At(X0 - 0.42, Th, -0.10), K.At(X0 - 0.30, Th, 0.06), K.At(X0, Th, 0.135), K.At(X0 + 0.4, Th, 0.135)}, 0.105, Finish::Placard, 24, 8);
			M.Rod(K.At(X0 + 0.39, Th, 0.135), K.At(X1 - 0.39, Th, 0.135), 0.105, Finish::Placard, 28, 0.004);
			M.Tube({K.At(X1 - 0.4, Th, 0.135), K.At(X1, Th, 0.135), K.At(X1 + 0.30, Th, 0.06), K.At(X1 + 0.42, Th, -0.10)}, 0.105, Finish::Placard, 24, 8);
			for (int I = 0; I <= 10; ++I)
			{
				const double X = Mix(X0 + 0.6, X1 - 0.6, I / 10.0);
				const DVec3 O = K.At(X, Th, 0.135);
				M.Ring(O, {1.0, 0.0, 0.0}, 0.108, 0.014, Finish::DarkMetal, 28, 8);
				M.Box(K.At(X, Th, 0.020), {0.045, 0.13, 0.022}, 0.008, Finish::DarkMetal, K.Frame(X, Th), 1.0, 1);
				for (const double E : {-0.105, 0.105}) { Stud(M, K.At(X, Th + E / B.Radius, 0.044), N, 0.012); }
			}
			for (const double Xb : {X0 + 0.44, X1 - 0.44}) { for (int J = 0; J < 5; ++J) { M.Ring(K.At(Xb + 0.030 * (J - 2), Th, 0.135), {1.0, 0.0, 0.0}, 0.112, 0.011, Finish::BareMetal, 28, 8); } }
		}
		// Interstage: bolted flange, hot-staging vents, separation joint.
		const double Xi = B.TopX - B.InterstageLength;
		for (const double X : {Xi, B.TopX - 0.10})
		{
			M.Lathe({{B.Radius - 0.004, 0.045, 0.2f, 0.7f}, {B.Radius + 0.024, 0.040, 0.9f, 1.0f}, {B.Radius + 0.028, 0.0, 0.7f, 1.0f}, {B.Radius + 0.024, -0.040, 0.9f, 1.0f}, {B.Radius - 0.004, -0.045, 0.2f, 0.7f}}, {X, 0.0, 0.0}, {1.0, 0.0, 0.0}, Finish::DarkMetal, 128);
			for (int I = 0; I < 48; ++I) { const double Th = TwoPi * I / 48.0; Stud(M, K.At(X, Th, 0.027), K.Normal(X, Th), 0.014); }
		}
		for (int I = 0; I < 16; ++I)
		{
			const double Th = TwoPi * (I + 0.5) / 16.0, X = B.TopX - 0.62;
			const DQuat Q = K.Frame(X, Th);
			M.Box(K.At(X, Th, 0.002), {0.300, 0.145, 0.010}, 0.008, Finish::DarkMetal, Q);
			for (int J = 0; J < 3; ++J)
			{
				const double Xs = X - 0.19 + 0.19 * J;
				M.Box(K.At(Xs, Th, 0.010), {0.072, 0.118, 0.004}, 0.003, Finish::Cavity, Q, 0.2, 1);
				M.Box(K.At(Xs + 0.03, Th, 0.020), {0.050, 0.118, 0.003}, 0.002, Finish::BareMetal, Q * DQuat::FromAxisAngle({0.0, 1.0, 0.0}, 0.35), 1.0, 1);
			}
		}
		Label(M, K, "KESTREL", -10.5, Dorsal, 0.90, Finish::Stencil, true);
		Label(M, K, "KESTREL", -10.5, -Dorsal, 0.90, Finish::Stencil, true);
		Label(M, K, "AV-01", -17.2, Dorsal, 0.34, Finish::Accent, false);
		// Tank access covers and pressurant lines.
		for (const double X : {-4.4, -13.0, -21.0}) { Plate(M, K, X, 0.0, 0.26, 0.26, 0.008, Finish::DarkMetal, 6, 6); Plate(M, K, X, Pi, 0.26, 0.26, 0.008, Finish::BareMetal, 6, 6); }
		// Fin roots: bolted angle fairings; the foot actuator on each fin tip.
		for (int F = 0; F < B.NumFins && F < 4; ++F)
		{
			const double Th = F * 0.5 * Pi;
			const DVec3 N = K.Normal(B.FinX, Th), Side{0.0, -std::sin(Th), std::cos(Th)}, X{1.0, 0.0, 0.0};
			for (const double E : {-1.0, 1.0})
			{
				const DQuat Q = BasisToQuat(X, N, Cross(X, N));
				M.Box(DVec3{B.FinX, 0.0, 0.0} + N * (B.Radius + 0.075) + Side * (E * 0.068), {0.44 * B.FinRootLength, 0.085, 0.014}, 0.008, Finish::DarkMetal, Q);
				for (int I = 0; I < 14; ++I)
				{
					Stud(M, DVec3{B.FinX + B.FinRootLength * (I / 13.0 - 0.5) * 0.84, 0.0, 0.0} + N * (B.Radius + 0.115) + Side * (E * 0.0815), Side * E, 0.012);
				}
			}
		}
		for (int I = 0; I < B.NumContacts; ++I)
		{
			const ContactSpec& C = B.Contacts[I];
			if (C.Kind != ContactKind::Gear) { continue; }
			const DVec3 D = C.Dir.Normalized(), In = DVec3{0.0, -C.Attach.Y, -C.Attach.Z}.Normalized();
			M.Rod(C.Attach - D * 0.35, C.Attach + D * (0.52 * C.Length), 0.135, Finish::DarkMetal, 36, 0.014);
			for (const double T : {0.02, 0.50}) { M.Ring(C.Attach + D * (T * C.Length), D, 0.135, 0.022, Finish::BareMetal, 36, 10); }
			M.Tube({C.Attach + In * 0.17, C.Attach + D * 0.6 + In * 0.19, C.Attach + D * (0.7 * C.Length) + In * 0.15, C.Attach + D * (C.Length - 0.12) + In * 0.10}, 0.016, Finish::Rubber, 10, 6);
			const DVec3 Sole = C.Attach + D * C.Length;
			for (int J = 0; J < 8; ++J)
			{
				const double A = TwoPi * J / 8.0;
				const DVec3 Dir{0.0, std::cos(A), std::sin(A)};
				M.Box(Sole - D * 0.105 + Dir * 0.175, {0.030, 0.095, 0.011}, 0.006, Finish::BareMetal, BasisToQuat({1.0, 0.0, 0.0}, Dir, Cross(DVec3{1.0, 0.0, 0.0}, Dir)));
			}
		}
		M.SetUv1(0, [](const DVec3&, double& U, double& V) { U = 0.0; V = 0.0; });
		return M.Out;
	}

	inline Section BuildShipLegs(const RocketSpec& S, bool bRightHanded)
	{
		Builder M("ShipLegDetail", bRightHanded);
		const StageSpec& Sh = S.Stages[S.ShipIndex()];
		const DVec3 X{1.0, 0.0, 0.0};
		for (int I = 0; I < Sh.NumContacts; ++I)
		{
			const ContactSpec& C = Sh.Contacts[I];
			if (C.Kind != ContactKind::Gear) { continue; }
			const DVec3 D = C.Dir.Normalized(), Out = DVec3{0.0, C.Attach.Y, C.Attach.Z}.Normalized(), Side = Cross(X, Out);
			auto On = [&](double T) { return C.Attach + D * (T * C.Length); };
			M.Rod(C.Attach - D * 0.10, On(0.46), 0.110, Finish::DarkMetal, 36, 0.012);
			for (const double T : {0.05, 0.25, 0.45}) { M.Ring(On(T), D, 0.110, 0.018, Finish::BareMetal, 36, 10); }
			M.Rod(On(0.455), On(0.93), 0.079, Finish::Chrome, 32, 0.004);
			// Hinge block on the hull and two braces from the hull to the sleeve's end.
			M.Rod(C.Attach + Side * 0.20, C.Attach - Side * 0.20, 0.060, Finish::BareMetal, 24);
			const DVec3 Clevis = On(0.42);
			M.Rod(Clevis + Side * 0.16, Clevis - Side * 0.16, 0.034, Finish::BareMetal, 18);
			for (const double E : {-1.0, 1.0})
			{
				const DVec3 Root = DVec3{0.10, 0.0, 0.0} + Out * (Sh.Radius * 0.955) + Side * (E * 0.42);
				M.Rod(Root, Clevis + Side * (E * 0.13), 0.036, Finish::DarkMetal, 18);
				M.Box(Root, {0.075, 0.075, 0.060}, 0.015, Finish::BareMetal, BasisToQuat(X, Out, Cross(X, Out)));
				M.Tube({C.Attach + Side * (E * 0.10) - D * 0.05, On(0.20) + Side * (E * 0.135), On(0.46) + Side * (E * 0.150), On(0.70) + Side * (E * 0.125), On(0.92) + Side * (E * 0.070)}, 0.013, Finish::Rubber, 10, 6);
			}
			// Pad: ball socket and ribs on the strut's 8 cm plate.
			const DVec3 Sole = On(1.0);
			M.Lathe({{0.0, 0.215, 0.0f, 1.0f}, {0.070, 0.200, 0.0f, 1.0f}, {0.112, 0.160, 0.0f, 0.9f}, {0.118, 0.110, 0.0f, 0.7f}, {0.150, 0.078, 0.3f, 0.7f}}, Sole, X, Finish::BareMetal, 36);
			for (int J = 0; J < 8; ++J)
			{
				const double A = TwoPi * J / 8.0;
				const DVec3 Dir{0.0, std::cos(A), std::sin(A)};
				M.Box(Sole + X * 0.092 + Dir * 0.170, {0.022, 0.058, 0.009}, 0.005, Finish::DarkMetal, BasisToQuat(X, Dir, Cross(X, Dir)));
			}
		}
		M.SetUv1(0, [](const DVec3&, double& U, double& V) { U = 0.0; V = 0.0; });
		return M.Out;
	}

	/** Outer bell radius a fraction T of the way from the throat to the exit (AVRocketMesh's contour). */
	inline void BellPoint(const EngineSpec& E, double T, double& OutX, double& OutR)
	{
		const double Zt = E.ThroatX - E.GimbalX, Len = Zt - (E.ExitX - E.GimbalX);
		const double T0 = std::tan(30.0 * DegToRad), T2 = std::tan(8.0 * DegToRad);
		const double D1 = Clamp((E.ExitRadius - E.ThroatRadius - T2 * Len) / (T0 - T2), 0.05 * Len, 0.95 * Len);
		const double U = 1.0 - T;
		OutR = U * U * E.ThroatRadius + 2.0 * U * T * (E.ThroatRadius + T0 * D1) + T * T * E.ExitRadius;
		OutX = Zt - (2.0 * U * T * D1 + T * T * Len);
	}

	inline Section BuildBell(const EngineSpec& E, bool bRightHanded)
	{
		Builder M("BellDetail", bRightHanded);
		const DVec3 Ax{1.0, 0.0, 0.0};
		for (const double T : {0.30, 0.45, 0.60, 0.74, 0.87})
		{
			double X = 0.0, R = 0.0;
			BellPoint(E, T, X, R);
			M.Lathe({{R - 0.004, 0.018, 0.2f, 0.7f}, {R + 0.012, 0.014, 0.8f, 1.0f}, {R + 0.012, -0.014, 0.8f, 1.0f}, {R - 0.002, -0.018, 0.2f, 0.7f}}, {X, 0.0, 0.0}, Ax, Finish::HotSteel, 56);
		}
		double Xm = 0.0, Rm = 0.0;
		BellPoint(E, 0.955, Xm, Rm);
		M.Ring({Xm, 0.0, 0.0}, Ax, Rm + 0.018, 0.022, Finish::HotSteel, 64, 12);
		for (int I = 0; I < 3; ++I)
		{
			const double A = TwoPi * I / 3.0 + 0.4;
			std::vector<DVec3> P;
			for (const double T : {0.10, 0.30, 0.50, 0.70, 0.85, 0.955})
			{
				double X = 0.0, R = 0.0;
				BellPoint(E, T, X, R);
				P.push_back({X, (R + 0.026) * std::cos(A), (R + 0.026) * std::sin(A)});
			}
			M.Tube(P, 0.013, Finish::HotSteel, 10, 5);
		}
		M.SetUv1(0, [](const DVec3&, double& U, double& V) { U = 0.0; V = 0.0; });
		return M.Out;
	}

	/** The instrument panel's frame: AAVRocket puts its displays and controls on it. */
	struct PanelFrame
	{
		DVec3 Centre, Face, Up, Left;
	};

	inline PanelFrame MakePanelFrame(const RocketSpec& S)
	{
		PanelFrame P;
		P.Centre = {S.CabinX - 0.34, 0.0, 0.72};
		P.Face = (DVec3{S.CabinX, 0.0, 0.25} - P.Centre).Normalized(); // toward the pilot's head
		const DVec3 X{1.0, 0.0, 0.0};
		P.Up = (X - P.Face * Dot(X, P.Face)).Normalized();
		P.Left = Cross(P.Up, P.Face); // = +Y: the pilot faces +Z with the nose overhead
		return P;
	}

	constexpr double LeverY[5] = {0.30, 0.15, 0.0, -0.15, -0.30}; // panel left, metres
	constexpr double LeverZ = -0.155;

	inline Section BuildCabin(const RocketSpec& S, bool bRightHanded)
	{
		Builder M("RocketCabin", bRightHanded);
		const StageSpec& Sh = S.Stages[S.ShipIndex()];
		const double Cx = S.CabinX;
		const DVec3 X{1.0, 0.0, 0.0};
		auto Wall = [&Sh](double Xx) { return RM::ShipRadiusAt(Sh, Xx) - RM::CabinInset; };

		// Panel: face 5 mm behind the display plane, hood, lever guides and placards.
		const PanelFrame F = MakePanelFrame(S);
		const DQuat Pq = BasisToQuat(F.Face, F.Left, F.Up);
		auto Pp = [&](double Out, double L, double U) { return F.Centre + F.Face * Out + F.Left * L + F.Up * U; };
		M.Box(Pp(-0.030, 0.0, 0.0), {0.025, 0.470, 0.200}, 0.010, Finish::CockpitBlack, Pq);
		M.Box(Pp(-0.085, 0.0, -0.01), {0.045, 0.430, 0.170}, 0.020, Finish::DarkMetal, Pq);
		M.Box(Pp(0.002, 0.0, 0.207), {0.045, 0.478, 0.011}, 0.010, Finish::Leather, Pq, 1.0, 5);
		for (const double E : {-1.0, 1.0})
		{
			for (const double U : {-0.183, 0.178}) { M.Bolt(Pp(-0.005, E * 0.452, U), F.Face, 0.005); }
			M.Rod(Pp(-0.06, E * 0.40, -0.12), {Cx - RM::CabinBelow + 0.01, E * 0.46, 0.80}, 0.024, Finish::BareMetal, 18);
			M.Rod({Cx - RM::CabinBelow + 0.025, E * 0.46, 0.80}, {Cx - RM::CabinBelow - 0.005, E * 0.46, 0.80}, 0.060, Finish::DarkMetal, 24, 0.006);
		}
		const char* Names[5] = {"ENG", "GUID", "RCS", "STAGE", "LIGHT"};
		for (int I = 0; I < 5; ++I)
		{
			M.Box(Pp(-0.0045, LeverY[I], LeverZ), {0.0030, 0.030, 0.026}, 0.002, I == 3 ? Finish::WarnRed : Finish::DarkMetal, Pq);
			M.Box(Pp(-0.0012, LeverY[I], LeverZ), {0.0008, 0.0055, 0.022}, 0.0007, Finish::Cavity, Pq, 0.3);
			const double H = 0.010, Yl = LeverY[I];
			M.Text(Names[I], H, 0.16 * H, Finish::Placard, [&](double Tx, double Ty) { return Pp(-0.0038, Yl - 0.036 - Tx, LeverZ - 0.005 + Ty); }, true);
		}

		// Seat (the crew sits with the nose overhead, facing the dorsal windows): shell, cushions, harness.
		const double Bz = -0.42;
		M.Box({Cx - 0.35, 0.0, Bz - 0.050}, {0.52, 0.300, 0.026}, 0.022, Finish::Composite, DQuat(), 1.0, 5);
		M.Box({Cx - 0.37, 0.0, Bz}, {0.46, 0.200, 0.050}, 0.044, Finish::Leather, DQuat(), 1.0, 7);
		for (int I = 0; I < 6; ++I) { M.Box({Cx - 0.74 + 0.145 * I, 0.0, Bz + 0.045}, {0.064, 0.185, 0.012}, 0.0115, Finish::Leather, DQuat(), 1.0, 5); }
		M.Box({Cx + 0.05, 0.0, Bz + 0.10}, {0.110, 0.150, 0.045}, 0.040, Finish::Leather, DQuat(), 1.0, 7);
		M.Box({Cx - 0.875, 0.0, Bz + 0.27}, {0.028, 0.260, 0.270}, 0.022, Finish::Composite, DQuat(), 1.0, 5);
		M.Box({Cx - 0.815, 0.0, Bz + 0.29}, {0.045, 0.200, 0.235}, 0.040, Finish::Leather, DQuat(), 1.0, 7);
		for (const double E : {-1.0, 1.0})
		{
			M.Box({Cx - 0.37, E * 0.245, Bz + 0.030}, {0.44, 0.046, 0.070}, 0.043, Finish::Leather, DQuat(), 1.0, 7);
			M.Strap({{Cx + 0.02, E * 0.095, Bz + 0.060}, {Cx - 0.10, E * 0.095, Bz + 0.085}, {Cx - 0.35, E * 0.090, Bz + 0.120}, {Cx - 0.60, E * 0.050, Bz + 0.150}, {Cx - 0.70, E * 0.015, Bz + 0.165}}, {0.0, 1.0, 0.0}, 0.048, 0.004, Finish::Webbing);
			M.Strap({{Cx - 0.80, E * 0.270, Bz + 0.080}, {Cx - 0.76, E * 0.180, Bz + 0.150}, {Cx - 0.71, E * 0.030, Bz + 0.166}}, {1.0, E * 0.3, 0.3}, 0.048, 0.004, Finish::Webbing);
			// Legs of the seat frame down to the floor, and shock struts to the belly wall.
			M.Rod({Cx - 0.86, E * 0.24, Bz - 0.03}, {Cx - RM::CabinBelow - 0.005, E * 0.30, Bz - 0.10}, 0.026, Finish::BareMetal, 18);
			M.Rod({Cx - 0.86, E * 0.24, Bz + 0.45}, {Cx - RM::CabinBelow - 0.005, E * 0.30, Bz + 0.45}, 0.026, Finish::BareMetal, 18);
			M.Rod({Cx + 0.02, E * 0.22, Bz - 0.06}, {Cx + 0.02, E * 0.30, -std::sqrt(Wall(Cx) * Wall(Cx) - 0.09) + 0.02}, 0.030, Finish::DarkMetal, 18);
			// Armrest consoles with a stick (right) and a throttle handle (left).
			M.Box({Cx - 0.64, E * 0.400, Bz + 0.28}, {0.060, 0.070, 0.300}, 0.020, Finish::CockpitGrey, DQuat(), 0.95, 4);
			M.Box({Cx - 0.575, E * 0.400, Bz + 0.16}, {0.014, 0.060, 0.150}, 0.013, Finish::Leather, DQuat(), 1.0, 5);
			const DVec3 O{Cx - 0.580, E * 0.400, Bz + 0.45};
			M.Rod(O + X * 0.012, O, 0.036, Finish::DarkMetal, 28, 0.004);
			if (E < 0.0)
			{
				M.Rod(O + X * 0.120, O, 0.008, Finish::Chrome, 14);
				M.Rod(O + X * 0.125 + DVec3{0.0, 0.045, 0.0}, O + X * 0.125 - DVec3{0.0, 0.045, 0.0}, 0.016, Finish::Rubber, 18, 0.007);
			}
			else
			{
				M.Rod(O + X * 0.130, O, 0.017, Finish::Rubber, 20, 0.010);
				M.Box(O + X * 0.140, {0.022, 0.020, 0.024}, 0.015, Finish::CockpitBlack, DQuat(), 1.0, 5);
				M.Rod(O + X * 0.168, O + X * 0.150, 0.006, Finish::WarnRed, 14);
			}
		}
		M.Rod({Cx - 0.71, 0.0, Bz + 0.180}, {Cx - 0.71, 0.0, Bz + 0.158}, 0.032, Finish::BareMetal, 28, 0.006);

		// Hull frames, clear of the windows, with a wiring loom and handrails between them.
		for (const double Dx : {-1.10, -0.62, 0.42, 0.95})
		{
			const double R = Wall(Cx + Dx) - 0.016;
			M.Lathe({{R + 0.020, 0.040, 0.0f, 0.7f}, {R - 0.026, 0.034, 0.6f, 1.0f}, {R - 0.030, 0.0, 0.2f, 1.0f}, {R - 0.026, -0.034, 0.6f, 1.0f}, {R + 0.020, -0.040, 0.0f, 0.7f}}, {Cx + Dx, 0.0, 0.0}, -X, Finish::CockpitGrey, 96);
		}
		for (const double Th : {0.12, Pi - 0.12, -0.35, Pi + 0.35})
		{
			std::vector<DVec3> P;
			for (int I = 0; I <= 6; ++I) { const double Xx = Cx - 1.30 + 0.40 * I, R = Wall(Xx) - 0.075; P.push_back({Xx, R * std::cos(Th), R * std::sin(Th)}); }
			M.Tube(P, std::fabs(Th) < 0.2 || std::fabs(Th - Pi) < 0.2 ? 0.016 : 0.022, std::sin(Th) > 0.0 ? Finish::Accent : Finish::Rubber, 12, 4);
		}
		// Equipment lockers on both sides below the windows, with latches and breaker rows.
		for (const double E : {-1.0, 1.0})
		{
			for (int I = 0; I < 2; ++I)
			{
				const double Xx = Cx - 1.05 + 0.52 * I, Th = (E > 0.0 ? 0.42 : Pi - 0.42), R = Wall(Xx + 0.25) - 0.150;
				const DVec3 N{0.0, -std::cos(Th), -std::sin(Th)}, Around = Cross(N, X);
				const DQuat Q = BasisToQuat(X, Around, N);
				const DVec3 C{Xx, R * std::cos(Th), R * std::sin(Th)};
				M.Box(C, {0.220, 0.170, 0.110}, 0.014, Finish::CockpitGrey, Q);
				M.Box(C + N * 0.111, {0.190, 0.142, 0.005}, 0.004, I == 0 ? Finish::CockpitGrey : Finish::CockpitBlack, Q);
				if (I == 0)
				{
					for (const double L : {-0.09, 0.09}) { M.Box(C + N * 0.120 + X * 0.150 + Around * L, {0.010, 0.026, 0.006}, 0.004, Finish::Chrome, Q); }
				}
				else
				{
					for (int J = 0; J < 15; ++J)
					{
						const DVec3 O = C + N * 0.115 + X * (0.10 - 0.095 * (J / 5)) + Around * (0.050 * (J % 5 - 2));
						M.Rod(O + N * 0.004, O, 0.012, Finish::Placard, 16, 0.001);
						M.Rod(O + N * (J % 7 == 3 ? 0.022 : 0.014), O, 0.0075, J % 6 == 0 ? Finish::WarnRed : Finish::Rubber, 14, 0.002);
					}
				}
			}
		}
		// Ceiling: docking hatch and a lamp ring; floor: a studded plate and its access cover.
		const double Top = Cx + RM::CabinAbove, Floor = Cx - RM::CabinBelow;
		M.Rod({Top - 0.028, 0.0, 0.0}, {Top + 0.004, 0.0, 0.0}, 0.36, Finish::BareMetal, 64, 0.008);
		M.Ring({Top - 0.004, 0.0, 0.0}, X, 0.40, 0.026, Finish::DarkMetal, 64, 10);
		M.Ring({Top - 0.075, 0.0, 0.0}, X, 0.13, 0.012, Finish::WarnRed, 40, 10);
		for (int I = 0; I < 3; ++I) { const double A = TwoPi * I / 3.0; M.Rod({Top - 0.075, 0.13 * std::cos(A), 0.13 * std::sin(A)}, {Top - 0.045, 0.0, 0.0}, 0.008, Finish::BareMetal, 12); }
		M.Rod({Top - 0.060, 0.0, 0.0}, {Top - 0.020, 0.0, 0.0}, 0.030, Finish::DarkMetal, 24);
		const double Rf = Wall(Floor) - 0.10;
		M.Rod({Floor + 0.012, 0.0, 0.0}, {Floor - 0.004, 0.0, 0.0}, Rf, Finish::Rubber, 96, 0.004);
		for (int I = 0; I < 24; ++I) { const double A = TwoPi * I / 24.0; Stud(M, {Floor + 0.012, (Rf - 0.05) * std::cos(A), (Rf - 0.05) * std::sin(A)}, X, 0.012); }
		return M.Out;
	}

	struct RocketDetailSet
	{
		Section Ship, ShipLegs, Booster, Cabin, ShipBell, BoosterBell;
	};

	inline RocketDetailSet BuildRocketDetails(const RocketSpec& S, bool bRightHanded = true)
	{
		RocketDetailSet Out;
		Out.Ship = BuildShip(S, bRightHanded);
		Out.ShipLegs = BuildShipLegs(S, bRightHanded);
		Out.Cabin = BuildCabin(S, bRightHanded);
		Out.ShipBell = BuildBell(S.Stages[S.ShipIndex()].Engine, bRightHanded);
		if (S.ShipIndex() > 0)
		{
			Out.Booster = BuildBooster(S, bRightHanded);
			Out.BoosterBell = BuildBell(S.Stages[0].Engine, bRightHanded);
		}
		return Out;
	}
} // namespace AV::Rocket::DetailMesh
