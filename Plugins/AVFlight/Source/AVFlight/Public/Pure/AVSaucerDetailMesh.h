// Copyright AetherVoxel. All rights reserved.
//
// AVSaucerDetailMesh.h — the saucer's hard-surface detail, built on the smooth hull of
// AVSaucerHullMesh.h with the kit of AVHardSurface.h (engine-free, tested in CI).
//
// The hull's shape is the flight model's and does not change. This adds what sits on it and in it:
//   Exterior  bolted access hatches, cooling louvres, dome clamps and seal, attitude thruster pods,
//             navigation lamps, antennas, handholds, lettering; emitter claws in the drive groove;
//             belly lamp, sensor domes and boarding hatch
//   Bays      leg bays: open wells with a rim, or closed doors flush with the hull
//   Cabin     console with bezels and lever guides, seat with harness, side consoles with stick and
//             throttle, equipment benches along the wall, dome ribs
//   Leg       sleeve, chrome piston, torque links, hydraulic hoses and a ribbed foot, origin at the
//             contact's attach point, down -Z, sole at the contact length
//
// Everything is in hull coordinates (metres, X forward, Y right, Z up) except Leg.

#pragma once

#include "Pure/AVHardSurface.h"
#include "Pure/AVSaucerHullMesh.h"
#include "Pure/AVSaucerModel.h"

#include <cmath>
#include <vector>

namespace AV::Saucer::DetailMesh
{
	namespace HS = AV::HardSurface;
	namespace HM = AV::Saucer::HullMesh;
	using HS::Builder;
	using HS::Finish;
	using HS::Linear;
	using HS::Mix;
	using HS::Section;

	constexpr double ConsoleFaceX = 0.62;    // AAVSaucer's text columns and controls sit just in front
	constexpr double LeverZ = 1.10;
	constexpr double BayRadius = 0.43;       // opening for the 0.38 m foot

	/** A skin the details sit on: height and outward normal as functions of the radius. */
	struct Skin
	{
		HM::Dimensions D;
		int Side = 0; // 0 upper hull, 1 lower hull, 2 belly

		double Z(double R) const
		{
			if (Side == 0)
			{
				const double T = HS::Clamp01((R - D.CollarRadius) / (D.RimRadius - D.LipRadius - D.CollarRadius));
				return D.ShoulderZ + (D.CollarZ - D.ShoulderZ) * std::pow(1.0 - T, 1.6) * (1.0 + 1.6 * T);
			}
			if (Side == 1)
			{
				const double R0 = D.RimRadius - D.LipRadius;
				const double T = HS::Clamp01((R0 - R) / (R0 - D.DriveOuter - D.DriveFillet));
				return -D.LipRadius + (D.LowerZ + D.LipRadius) * std::pow(T, 1.5);
			}
			const double T = HS::Clamp01(R / (D.DriveInner - D.DriveFillet));
			return D.BellyZ + (D.LowerZ - D.BellyZ) * T * T * (3.0 - 2.0 * T);
		}

		DVec3 Normal(double R, double Th) const
		{
			const double Slope = (Z(R + 1e-4) - Z(R - 1e-4)) / 2e-4, S = Side == 0 ? 1.0 : -1.0;
			return DVec3{-Slope * std::cos(Th) * S, -Slope * std::sin(Th) * S, S}.Normalized();
		}

		/** The point at radius R, azimuth Th, Lift metres off the skin. */
		DVec3 At(double R, double Th, double Lift = 0.0) const
		{
			return DVec3{R * std::cos(Th), R * std::sin(Th), Z(R)} + Normal(R, Th) * Lift;
		}

		/** Axes of the skin at a point: X outward along the slope, Y along the azimuth, Z the normal. */
		DQuat Frame(double R, double Th) const
		{
			const DVec3 N = Normal(R, Th);
			const DQuat Tilt = Builder::ZTo(N);
			const DVec3 X = Tilt.Unrotate((At(R + 1e-3, Th) - At(R - 1e-3, Th)).Normalized());
			return Tilt * DQuat::FromAxisAngle({0.0, 0.0, 1.0}, std::atan2(X.Y, X.X));
		}
	};

	/** Low domed fastener: 50 triangles, for the hundreds seen from metres away. */
	inline void Stud(Builder& M, const DVec3& O, const DVec3& N, double Radius)
	{
		M.Lathe({{0.0, 0.62 * Radius, 0.0f, 1.0f}, {0.62 * Radius, 0.52 * Radius, 0.3f, 1.0f}, {0.96 * Radius, 0.22 * Radius, 0.5f, 1.0f}, {1.05 * Radius, -0.1 * Radius, 0.0f, 0.6f}}, O, N, Finish::BareMetal, 8);
	}

	/** Raised plate that follows the skin: centre (R, Th), half sizes Hr x Ha (m), bevelled border, bolts. */
	inline void Plate(Builder& M, const Skin& K, double R, double Th, double Hr, double Ha, double Lift, Finish F, int BoltsR, int BoltsA)
	{
		auto P = [&](double A, double B)
		{
			const double Rr = R + A * Hr;
			const double Ea = (1.0 - std::fabs(A)) * Hr, Eb = (1.0 - std::fabs(B)) * Ha;
			const double H = HS::Smooth(std::fmin(Ea, Eb) / 0.008);
			return K.At(Rr, Th + B * Ha / Rr, Mix(-0.004, Lift, H));
		};
		auto Steps = [](double H, int N)
		{
			const double E = 0.008 / H;
			std::vector<double> S{-1.0, -1.0 + 0.5 * E};
			for (const double T : Linear(-1.0 + E, 1.0 - E, N)) { S.push_back(T); }
			S.push_back(1.0 - 0.5 * E);
			S.push_back(1.0);
			return S;
		};
		M.Patch(P, Steps(Hr, 6), Steps(Ha, 6), F, K.Side != 0, 1.0, 0.7, 0.7);
		auto BoltAt = [&](double A, double B)
		{
			const double Rr = R + A * (Hr - 0.028), T = Th + B * (Ha - 0.028) / Rr;
			Stud(M, K.At(Rr, T, Lift - 0.0005), K.Normal(Rr, T), 0.0085);
		};
		for (const double S : {-1.0, 1.0})
		{
			for (int I = 0; I < BoltsR; ++I) { BoltAt(-1.0 + 2.0 * I / (BoltsR - 1), S); }
			for (int I = 1; I + 1 < BoltsA; ++I) { BoltAt(S, -1.0 + 2.0 * I / (BoltsA - 1)); }
		}
	}

	/** Lettering centred at (R, Th), upright for someone outside the rim facing the hub (looking up, for the lower skins). */
	inline void Label(Builder& M, const Skin& K, const char* Str, double R, double Th, double Height, Finish F)
	{
		const double W = Builder::TextWidth(Str, Height);
		const double Rise = K.Side == 0 ? -1.0 : 1.0;
		M.Text(Str, Height, 0.15 * Height, F, [&K, R, Th, W, Height, Rise](double X, double Y)
		{
			// Facing the hub, the reader's right is the direction of falling azimuth.
			const double Rr = R + Rise * (Y - 0.5 * Height);
			return K.At(Rr, Th - (X - 0.5 * W) / Rr, 0.0022);
		}, true);
	}

	inline void Upper(Builder& M)
	{
		Skin K;
		// Dome seat: a rubber seal, a clamp ring and 36 toggle clamps.
		M.Ring({0.0, 0.0, 1.245}, {0.0, 0.0, 1.0}, 2.525, 0.022, Finish::Rubber, 144, 10);
		M.Lathe({{2.56, 1.243, 0.6f, 0.8f}, {2.565, 1.262, 0.8f, 1.0f}, {2.575, 1.268, 0.8f, 1.0f}, {2.665, 1.264, 0.8f, 1.0f}, {2.675, 1.258, 0.8f, 1.0f}, {2.682, 1.225, 0.4f, 0.7f}},
			{0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, Finish::BareMetal, 144);
		for (int I = 0; I < 36; ++I)
		{
			const double Th = TwoPi * (I + 0.5) / 36.0;
			const DQuat Q = DQuat::FromAxisAngle({0.0, 0.0, 1.0}, Th);
			auto P = [&](double X, double Y, double Z) { return Q.Rotate({X, Y, 0.0}) + DVec3{0.0, 0.0, Z}; };
			M.Box(P(2.62, 0.0, 1.276), {0.040, 0.026, 0.012}, 0.005, Finish::DarkMetal, Q, 1.0, 1);
			M.Rod(P(2.632, -0.034, 1.288), P(2.632, 0.034, 1.288), 0.007, Finish::Chrome, 10);
			Stud(M, P(2.602, 0.0, 1.287), {0.0, 0.0, 1.0}, 0.009);
		}
		// Access hatches: large equipment bays between the louvre groups, small service panels further out.
		for (int I = 0; I < 8; ++I)
		{
			const double Th = TwoPi * (I + 0.5) / 8.0;
			Plate(M, K, 3.55, Th, 0.34, 0.46, 0.006, I % 3 == 0 ? Finish::DarkMetal : Finish::BareMetal, 6, 7);
			for (const double S : {-1.0, 1.0})
			{
				// Flush quarter-turn latches and a recessed handle.
				const double T = Th + S * 0.24 / 3.55;
				M.Rod(K.At(3.55, T, 0.0095), K.At(3.55, T, 0.002), 0.024, Finish::BareMetal, 20, 0.002);
				M.Box(K.At(3.55, T, 0.0100), {0.017, 0.0035, 0.0012}, 0.001, Finish::Cavity, K.Frame(3.55, T), 0.3);
			}
			M.Box(K.At(3.76, Th, 0.0075), {0.018, 0.075, 0.0025}, 0.002, Finish::Cavity, K.Frame(3.76, Th), 0.3);
			M.Tube({K.At(3.76, Th - 0.065 / 3.76, 0.006), K.At(3.76, Th - 0.055 / 3.76, 0.026), K.At(3.76, Th + 0.055 / 3.76, 0.026), K.At(3.76, Th + 0.065 / 3.76, 0.006)}, 0.006, Finish::Chrome, 8, 3);
			Plate(M, K, 5.55, Th + 0.12, 0.16, 0.22, 0.004, Finish::BareMetal, 4, 5);
		}
		// Radiator louvres: eight groups of raked slats over a dark tray.
		for (int G = 0; G < 8; ++G)
		{
			const double Th = TwoPi * G / 8.0;
			Plate(M, K, 4.62, Th, 0.40, 0.30, 0.003, Finish::Cavity, 0, 0);
			for (int I = 0; I < 11; ++I)
			{
				const double R = 4.29 + I * 0.066;
				M.Box(K.At(R, Th, 0.014), {0.026, 0.262, 0.0022}, 0.002, Finish::DarkMetal, K.Frame(R, Th) * DQuat::FromAxisAngle({0.0, 1.0, 0.0}, 0.45), 0.9, 1);
			}
			for (const double S : {-1.0, 1.0})
			{
				M.Box(K.At(4.62, Th + S * 0.280 / 4.62, 0.012), {0.405, 0.014, 0.013}, 0.005, Finish::BareMetal, K.Frame(4.62, Th + S * 0.280 / 4.62));
			}
		}
		// Attitude thruster pods: a fairing with three bells (up, and both ways along the rim).
		for (int I = 0; I < 4; ++I)
		{
			const double Th = 0.25 * Pi + 0.5 * Pi * I, R = 6.25;
			const DQuat Q = K.Frame(R, Th);
			auto P = [&](double X, double Y, double Z) { return K.At(R, Th) + Q.Rotate({X, Y, Z}); };
			M.Box(P(0.0, 0.0, 0.030), {0.17, 0.15, 0.055}, 0.045, Finish::Composite, Q, 1.0, 6);
			auto Bell = [&](const DVec3& O, const DVec3& Dir)
			{
				M.Lathe({{0.052, 0.050, 0.8f, 0.8f}, {0.056, 0.052, 1.0f, 1.0f}, {0.060, 0.049, 1.0f, 1.0f}, {0.046, 0.020, 0.2f, 1.0f}, {0.034, 0.0, 0.0f, 0.7f}}, O, Dir, Finish::HotSteel, 28);
				M.Lathe({{0.0, -0.004, 0.0f, 0.2f}, {0.018, 0.0, 0.0f, 0.3f}, {0.040, 0.026, 0.0f, 0.6f}, {0.053, 0.050, 0.5f, 0.9f}}, O, Dir, Finish::Cavity, 28, 0.6);
			};
			Bell(P(0.0, 0.0, 0.080), Q.Rotate({0.0, 0.0, 1.0}));
			Bell(P(0.0, 0.142, 0.038), Q.Rotate({0.0, 1.0, 0.12}));
			Bell(P(0.0, -0.142, 0.038), Q.Rotate({0.0, -1.0, 0.12}));
			for (const double Sx : {-1.0, 1.0}) { for (const double Sy : {-1.0, 1.0}) { M.Bolt(P(Sx * 0.145, Sy * 0.105, 0.078), Q.Rotate({Sx * 0.3, 0.0, 1.0}), 0.007); } }
			Label(M, K, "THRUSTER", 6.52, Th, 0.050, Finish::WarnRed);
		}
		// Boarding side (aft): anti-slip strip, handholds, lettering.
		for (int I = 0; I < 13; ++I)
		{
			const double R = 2.95 + I * 0.28;
			Plate(M, K, R, Pi, 0.115, 0.24, 0.004, Finish::Rubber, 0, 0);
		}
		for (const double S : {-1.0, 1.0})
		{
			for (const double R : {3.1, 4.3, 5.5})
			{
				const double T = Pi + S * 0.40 / R;
				M.Tube({K.At(R - 0.12, T, 0.0), K.At(R - 0.11, T, 0.055), K.At(R + 0.11, T, 0.055), K.At(R + 0.12, T, 0.0)}, 0.011, Finish::Accent, 12, 6);
				for (const double E : {-0.12, 0.12}) { M.Rod(K.At(R + E, T, 0.005), K.At(R + E, T, -0.004), 0.026, Finish::BareMetal, 20, 0.002); }
			}
		}
		Label(M, K, "NO STEP", 6.05, 0.5 * Pi + 0.18, 0.075, Finish::Stencil);
		Label(M, K, "NO STEP", 6.05, -0.5 * Pi + 0.18, 0.075, Finish::Stencil);
		Label(M, K, "RESCUE", 2.90, 0.5 * Pi, 0.060, Finish::WarnRed);
		Label(M, K, "AV-07", 5.95, -0.13, 0.22, Finish::Stencil);
		// Antennas: two blades and a domed navigation receiver.
		for (const double S : {-1.0, 1.0})
		{
			const double Th = Pi + S * 0.42, R = 5.0;
			const DQuat Q = K.Frame(R, Th);
			M.Box(K.At(R, Th, 0.004), {0.10, 0.030, 0.006}, 0.004, Finish::BareMetal, Q);
			M.Box(K.At(R, Th, 0.125), {0.050, 0.0065, 0.120}, 0.006, Finish::Composite, Q * DQuat::FromAxisAngle({0.0, 1.0, 0.0}, 0.25));
		}
		M.Lathe({{0.0, 0.060, 0.0f, 1.0f}, {0.045, 0.054, 0.0f, 1.0f}, {0.080, 0.036, 0.0f, 1.0f}, {0.098, 0.010, 0.2f, 0.9f}, {0.115, 0.006, 0.7f, 0.9f}, {0.118, -0.006, 0.7f, 0.8f}},
			K.At(5.1, 0.30), K.Normal(5.1, 0.30), Finish::Composite, 40);
		// Navigation lamps on the rim, where AAVSaucer's lights are: starboard green, port red, tail white.
		const double Az[3] = {0.5 * Pi, -0.5 * Pi, Pi};
		const Finish Lens[3] = {Finish::LensGreen, Finish::LensRed, Finish::LensWhite};
		for (int I = 0; I < 3; ++I)
		{
			const DQuat Q = DQuat::FromAxisAngle({0.0, 0.0, 1.0}, Az[I]);
			M.Box(Q.Rotate({6.985, 0.0, 0.0}), {0.030, 0.13, 0.050}, 0.020, Finish::DarkMetal, Q, 1.0, 4);
			M.Box(Q.Rotate({7.012, 0.0, 0.0}), {0.026, 0.095, 0.030}, 0.022, Lens[I], Q, 1.0, 5);
		}
	}

	inline void Lower(Builder& M, const SaucerSpec& S)
	{
		Skin K, B;
		K.Side = 1;
		B.Side = 2;
		const HM::Dimensions D;
		// Drive groove: 24 emitter claws bridge the slot, each with a coil and a busbar bolt.
		const double Mid = 0.5 * (D.DriveOuter + D.DriveInner), Roof = D.LowerZ + D.DriveDepth;
		for (int I = 0; I < 24; ++I)
		{
			const double Th = TwoPi * I / 24.0;
			const DQuat Q = DQuat::FromAxisAngle({0.0, 0.0, 1.0}, Th);
			auto P = [&](double X, double Y, double Z) { return Q.Rotate({X, Y, 0.0}) + DVec3{0.0, 0.0, Z}; };
			M.Box(P(Mid, 0.0, Roof - 0.105), {0.385, 0.030, 0.022}, 0.008, Finish::DarkMetal, Q, 0.9, 1);
			M.Rod(P(Mid - 0.20, 0.0, Roof - 0.070), P(Mid + 0.20, 0.0, Roof - 0.070), 0.024, Finish::HotSteel, 18);
			for (int C = 0; C < 7; ++C) { M.Ring(P(Mid - 0.165 + 0.055 * C, 0.0, Roof - 0.070), Q.Rotate({1.0, 0.0, 0.0}), 0.026, 0.0065, Finish::BareMetal, 14, 5); }
			for (const double E : {-0.335, 0.335}) { Stud(M, P(Mid + E, 0.0, Roof - 0.127), {0.0, 0.0, -1.0}, 0.012); }
		}
		// Service panels and vents between the legs.
		for (int I = 0; I < S.NumContacts; ++I)
		{
			const AV::Flight::ContactSpec& C = S.Contacts[I];
			if (C.Kind != AV::Flight::ContactKind::Gear) { continue; }
			const double Th = std::atan2(C.Attach.Y, C.Attach.X);
			Plate(M, K, 5.35, Th + 0.25 * Pi, 0.20, 0.34, 0.005, Finish::DarkMetal, 5, 6);
			Plate(M, K, 5.75, Th, 0.13, 0.20, 0.004, Finish::BareMetal, 4, 4);
			Label(M, K, "GEAR", 5.05, Th, 0.070, Finish::Placard);
			for (const double E : {-0.10, 0.0, 0.10})
			{
				const double T = Th + 0.25 * Pi + E;
				M.Box(K.At(4.75, T, 0.010), {0.10, 0.075, 0.018}, 0.015, Finish::DarkMetal, K.Frame(4.75, T), 1.0, 4);
				M.Box(K.At(4.88, T, 0.012), {0.004, 0.060, 0.010}, 0.003, Finish::Cavity, K.Frame(4.88, T), 0.25);
			}
		}
		// Belly: the landing lamp (AAVSaucer's BellyLight shines from here), sensor domes, boarding hatch.
		const DVec3 Down{0.0, 0.0, -1.0};
		const DVec3 Lamp{0.0, 0.0, D.BellyZ};
		M.Lathe({{0.150, -0.002, 0.2f, 0.5f}, {0.152, 0.020, 0.6f, 0.8f}, {0.160, 0.028, 1.0f, 1.0f}, {0.190, 0.028, 1.0f, 1.0f}, {0.205, 0.014, 0.8f, 1.0f}, {0.212, -0.006, 0.3f, 0.7f}},
			Lamp, Down, Finish::BareMetal, 56);
		M.Lathe({{0.0, 0.016, 0.0f, 1.0f}, {0.080, 0.013, 0.0f, 1.0f}, {0.153, 0.004, 0.0f, 0.8f}}, Lamp, Down, Finish::LandingLens, 48);
		for (int I = 0; I < 8; ++I) { const double A = TwoPi * I / 8.0; M.Bolt(Lamp + DVec3{0.175 * std::cos(A), 0.175 * std::sin(A), -0.0275}, Down, 0.007); }
		for (int I = 0; I < 3; ++I)
		{
			const double Th = TwoPi * I / 3.0 + 0.6;
			M.Lathe({{0.0, 0.075, 0.0f, 1.0f}, {0.040, 0.068, 0.0f, 1.0f}, {0.070, 0.042, 0.0f, 1.0f}, {0.080, 0.012, 0.0f, 0.9f}}, B.At(1.15, Th), B.Normal(1.15, Th), Finish::CockpitBlack, 36);
			M.Lathe({{0.080, 0.014, 0.8f, 0.8f}, {0.112, 0.012, 0.8f, 1.0f}, {0.120, -0.004, 0.4f, 0.8f}}, B.At(1.15, Th), B.Normal(1.15, Th), Finish::BareMetal, 36);
		}
		Plate(M, B, 2.10, Pi, 0.55, 0.42, 0.006, Finish::BareMetal, 9, 7);
		for (const double E : {-1.0, 1.0}) { M.Rod(B.At(1.53, Pi + E * 0.20 / 1.53 - 0.06, 0.008), B.At(1.53, Pi + E * 0.20 / 1.53 + 0.06, 0.008), 0.016, Finish::DarkMetal, 14); }
		Label(M, B, "HATCH", 2.35, Pi, 0.090, Finish::Accent);
	}

	/** Leg bays at the gear contacts, open (dark well with a rim) and closed (a flush door). */
	inline void BuildBays(const SaucerSpec& S, bool bRightHanded, Section& OutOpen, Section& OutClosed)
	{
		Builder Open("BaysOpen", bRightHanded), Closed("BaysClosed", bRightHanded);
		Skin K;
		K.Side = 1;
		for (int I = 0; I < S.NumContacts; ++I)
		{
			const AV::Flight::ContactSpec& C = S.Contacts[I];
			if (C.Kind != AV::Flight::ContactKind::Gear) { continue; }
			// Polar patch about the leg axis, projected down onto the hull.
			auto On = [&](double Rho, double A, double Lift)
			{
				const double X = C.Attach.X + Rho * std::cos(A), Y = C.Attach.Y + Rho * std::sin(A);
				return DVec3{X, Y, K.Z(std::sqrt(X * X + Y * Y)) - Lift};
			};
			const std::vector<double> Around = Linear(0.0, TwoPi, 64);
			Open.Patch([&](double A, double Rho) { return On(Rho, A, 0.004); }, Around, Linear(0.0, BayRadius, 5), Finish::Cavity, false, 0.25);
			// Two white-painted clamshell doors: under the hull there is no sky for bare metal to reflect, and a
			// shut bay must not look like an open one.
			Closed.Patch([&](double A, double Rho) { return On(Rho, A, 0.006); }, Around, Linear(0.0, BayRadius, 8), Finish::Placard, false);
			// An orange border, so the doors also show when the hull around them is lit white.
			Closed.Patch([&](double A, double Rho) { return On(Rho, A, 0.0070); }, Around, Linear(0.80 * BayRadius, 0.95 * BayRadius, 3), Finish::Accent, false);
			auto OnDoor = [&](double X, double Y, double Lift) { return On(std::sqrt(X * X + Y * Y), std::atan2(Y, X), Lift); };
			Closed.Patch([&](double X, double Y) { return OnDoor(X, Y, 0.0085); }, Linear(-0.93 * BayRadius, 0.93 * BayRadius, 20), Linear(-0.011, 0.011, 2), Finish::Cavity, true);
			for (const double E : {-1.0, 1.0})
			{
				// A stiffening bead on each leaf, a latch at the split and two hinge barrels at the rim.
				Closed.Patch([&](double X, double T) { return OnDoor(X, E * (0.19 + 0.020 * T), 0.006 + 0.009 * std::sin(0.5 * Pi * (T + 1.0))); },
					Linear(-0.26, 0.26, 12), Linear(-1.0, 1.0, 6), Finish::BareMetal, E > 0.0);
				Closed.Rod(OnDoor(E * 0.15, -0.035, 0.012), OnDoor(E * 0.15, 0.035, 0.012), 0.012, Finish::DarkMetal, 14, 0.003);
				for (const double X : {-0.13, 0.13}) { Closed.Rod(OnDoor(X - 0.045, E * 0.375, 0.014), OnDoor(X + 0.045, E * 0.375, 0.014), 0.014, Finish::DarkMetal, 14, 0.003); }
			}
			for (int J = 0; J < 16; ++J) { const double A = TwoPi * J / 16.0; Stud(Closed, On(0.385, A, 0.0045), {0.0, 0.0, -1.0}, 0.009); }
			for (Builder* M : {&Open, &Closed})
			{
				// Rim: a rounded lip around the opening.
				M->Patch([&](double A, double T)
				{
					const double Q = Pi * T;
					return On(BayRadius + 0.022 - 0.024 * std::cos(Q), A, 0.002 + 0.018 * std::sin(Q));
				}, Around, Linear(0.0, 1.0, 8), Finish::BareMetal, false, 1.0, 0.0, 0.5);
				// Bay lamps on the lip, lit with the navigation lights.
				for (int J = 0; J < 6; ++J)
				{
					const DVec3 At = On(BayRadius + 0.022, TwoPi * (J + 0.5) / 6.0, 0.020);
					M->Rod(At, At - DVec3{0.0, 0.0, 0.010}, 0.014, Finish::LensWhite, 16, 0.004);
				}
			}
		}
		OutOpen = Open.Out;
		OutClosed = Closed.Out;
	}

	/** One landing leg: origin at the attach point, down -Z, the sole at Length. */
	inline Section BuildLeg(double Length, bool bRightHanded)
	{
		Builder M("Leg", bRightHanded);
		const DVec3 Up{0.0, 0.0, 1.0};
		const double Foot = -Length;
		M.Rod({0.0, 0.0, 0.0}, {0.0, 0.0, -0.62 * Length}, 0.105, Finish::DarkMetal, 40, 0.012);
		for (const double Z : {-0.20, -0.62 * Length + 0.035})
		{
			M.Lathe({{0.104, 0.030, 0.4f, 0.8f}, {0.122, 0.026, 0.9f, 1.0f}, {0.122, -0.026, 0.9f, 1.0f}, {0.104, -0.030, 0.4f, 0.8f}}, {0.0, 0.0, Z}, Up, Finish::BareMetal, 40);
		}
		M.Rod({0.0, 0.0, -0.60 * Length}, {0.0, 0.0, Foot + 0.13}, 0.070, Finish::Chrome, 36, 0.004);
		// Torque links: two arms folding behind the piston, pinned at sleeve, elbow and foot.
		const DVec3 Top{-0.125, 0.0, -0.55 * Length}, Elbow{-0.285, 0.0, -0.72 * Length}, Low{-0.095, 0.0, Foot + 0.17};
		for (const double Y : {-0.048, 0.048})
		{
			M.Rod(Top + DVec3{0.0, Y, 0.0}, Elbow + DVec3{0.0, 0.45 * Y, 0.0}, 0.017, Finish::BareMetal, 14);
			M.Rod(Low + DVec3{0.0, Y, 0.0}, Elbow + DVec3{0.0, 0.45 * Y, 0.0}, 0.017, Finish::BareMetal, 14);
		}
		for (const DVec3& P : {Top, Elbow, Low}) { M.Rod(P + DVec3{0.0, -0.066, 0.0}, P + DVec3{0.0, 0.066, 0.0}, 0.021, Finish::DarkMetal, 16); }
		M.Rod({0.0, 0.0, Foot + 0.215}, {0.0, 0.0, Foot + 0.125}, 0.095, Finish::DarkMetal, 36, 0.010);
		// Hydraulic lines from the sleeve to the foot actuator, with clips.
		for (const double Y : {-1.0, 1.0})
		{
			M.Tube({{0.085, Y * 0.075, -0.05}, {0.100, Y * 0.088, -0.35 * Length}, {0.125, Y * 0.100, -0.60 * Length}, {0.150, Y * 0.085, -0.76 * Length}, {0.085, Y * 0.060, Foot + 0.18}}, 0.010, Finish::Rubber, 10, 8);
			M.Box({0.088, Y * 0.080, -0.24}, {0.022, 0.022, 0.012}, 0.004, Finish::BareMetal);
		}
		// Foot: ball joint, dished plate with eight ribs, rubber sole.
		M.Lathe({{0.0, 0.150, 0.0f, 1.0f}, {0.055, 0.145, 0.0f, 1.0f}, {0.084, 0.118, 0.0f, 0.9f}, {0.088, 0.088, 0.0f, 0.7f}, {0.110, 0.080, 0.3f, 0.7f}}, {0.0, 0.0, Foot}, Up, Finish::BareMetal, 40);
		M.Lathe({{0.100, 0.082, 0.3f, 0.7f}, {0.200, 0.066, 0.0f, 0.9f}, {0.330, 0.050, 0.2f, 1.0f}, {0.368, 0.044, 0.9f, 1.0f}, {0.378, 0.034, 1.0f, 1.0f}, {0.378, 0.020, 0.6f, 0.8f}},
			{0.0, 0.0, Foot}, Up, Finish::DarkMetal, 64);
		M.Rod({0.0, 0.0, Foot + 0.022}, {0.0, 0.0, Foot}, 0.380, Finish::Rubber, 64, 0.008);
		for (int I = 0; I < 8; ++I)
		{
			const double A = TwoPi * I / 8.0;
			const DVec3 Dir{std::cos(A), std::sin(A), 0.0};
			M.Box(Dir * 0.215 + DVec3{0.0, 0.0, Foot + 0.078}, {0.105, 0.009, 0.018}, 0.005, Finish::DarkMetal,
				DQuat::FromAxisAngle({0.0, 0.0, 1.0}, A) * DQuat::FromAxisAngle({0.0, 1.0, 0.0}, 0.13));
			const DVec3 E{std::cos(A + Pi / 8.0), std::sin(A + Pi / 8.0), 0.0};
			M.Bolt(E * 0.325 + DVec3{0.0, 0.0, Foot + 0.0505}, Up, 0.011);
		}
		return M.Out;
	}

	inline Section BuildCabin(bool bRightHanded)
	{
		Builder M("Cabin", bRightHanded);
		const HM::Dimensions D;
		const double Fl = D.FloorZ;
		const DVec3 Up{0.0, 0.0, 1.0};

		// Console: body, padded cowl, three instrument bezels, lever row with guides and placards.
		M.Box({0.82, 0.0, 1.30}, {0.20, 0.78, 0.34}, 0.020, Finish::CockpitBlack, DQuat(), 1.0, 4);
		M.Box({0.800, 0.0, 1.650}, {0.200, 0.80, 0.014}, 0.010, Finish::Rubber, DQuat(), 1.0, 4);
		M.Rod({0.592, -0.80, 1.650}, {0.592, 0.80, 1.650}, 0.021, Finish::Leather, 20, 0.010);
		// Back of the console, seen through the dome: a bolted cover, a louvre and the cable trunks.
		M.Box({1.021, 0.0, 1.38}, {0.006, 0.62, 0.20}, 0.004, Finish::DarkMetal);
		for (const double Y : {-0.59, -0.20, 0.20, 0.59}) { for (const double Z : {1.21, 1.55}) { Stud(M, {1.0265, Y, Z}, {1.0, 0.0, 0.0}, 0.010); } }
		for (int I = 0; I < 9; ++I) { M.Box({1.032, 0.0, 1.28 + 0.026 * I}, {0.009, 0.30, 0.003}, 0.002, Finish::BareMetal, DQuat::FromAxisAngle({0.0, 1.0, 0.0}, 0.5), 0.9, 1); }
		for (const double Y : {-0.45, -0.38, 0.38, 0.45}) { M.Tube({{1.015, Y, 1.12}, {1.10, Y, 1.08}, {1.16, 0.95 * Y, Fl + 0.03}, {1.55, 0.6 * Y, Fl + 0.025}, {1.96, 0.5 * Y, Fl + 0.025}}, 0.018, Finish::Rubber, 10, 6); }
		M.Box({0.84, 0.0, 0.985}, {0.16, 0.70, 0.045}, 0.012, Finish::DarkMetal);
		const double Col[3][2] = {{-0.70, -0.235}, {-0.225, 0.235}, {0.245, 0.70}};
		for (const auto& C : Col)
		{
			const double Yc = 0.5 * (C[0] + C[1]), Hy = 0.5 * (C[1] - C[0]) - 0.004, Z0 = 1.345, Z1 = 1.622;
			for (const double Z : {Z0, Z1}) { M.Box({ConsoleFaceX - 0.002, Yc, Z}, {0.008, Hy, 0.007}, 0.004, Finish::DarkMetal); }
			for (const double S : {-1.0, 1.0})
			{
				M.Box({ConsoleFaceX - 0.002, Yc + S * (Hy - 0.007), 0.5 * (Z0 + Z1)}, {0.008, 0.007, 0.5 * (Z1 - Z0)}, 0.004, Finish::DarkMetal);
				for (const double Z : {Z0, Z1}) { M.Bolt({ConsoleFaceX - 0.0095, Yc + S * (Hy - 0.007), Z}, {-1.0, 0.0, 0.0}, 0.0035); }
			}
		}
		auto Face = [&M](const char* Str, double Yc, double Z, double H, Finish F)
		{
			const double W = Builder::TextWidth(Str, H);
			M.Text(Str, H, 0.16 * H, F, [=](double X, double Y) { return DVec3{ConsoleFaceX - 0.0012, Yc - 0.5 * W + X, Z + Y}; }, true);
		};
		const char* Names[5] = {"LEGS", "DRIVE", "ASSIST", "SHIELD", "LIGHTS"};
		for (int I = 0; I < 5; ++I)
		{
			const double Y = -0.40 + 0.20 * I;
			M.Box({ConsoleFaceX - 0.0015, Y, LeverZ}, {0.0035, 0.034, 0.046}, 0.003, Finish::DarkMetal);
			M.Box({ConsoleFaceX - 0.0046, Y, LeverZ}, {0.0010, 0.0065, 0.036}, 0.0009, Finish::Cavity, DQuat(), 0.3);
			Face(Names[I], Y, 1.028, 0.014, Finish::Placard);
		}
		for (const double S : {-1.0, 1.0})
		{
			// Toggle and rotary cluster at each end of the lever row.
			for (int I = 0; I < 3; ++I)
			{
				const DVec3 O{ConsoleFaceX, S * (0.53 + 0.075 * I), LeverZ};
				M.Rod(O + DVec3{-0.006, 0.0, 0.0}, O + DVec3{0.004, 0.0, 0.0}, 0.012, Finish::BareMetal, 6, 0.001);
				M.Rod(O + DVec3{-0.036, 0.0, I == 1 ? -0.014 : 0.014}, O, 0.0045, Finish::Chrome, 12, 0.004);
			}
			for (const double Z : {1.02, 1.60}) { M.Bolt({ConsoleFaceX, S * 0.745, Z}, {-1.0, 0.0, 0.0}, 0.007); }
		}

		// Seat: pedestal on rails, shell, cushions, headrest, harness.
		const DQuat Lean = DQuat::FromAxisAngle({0.0, 1.0, 0.0}, -0.14);
		M.Lathe({{0.12, 0.17, 0.0f, 0.8f}, {0.09, 0.13, 0.0f, 0.8f}, {0.08, 0.05, 0.0f, 0.7f}, {0.13, 0.022, 0.4f, 0.7f}, {0.20, 0.016, 0.8f, 0.9f}, {0.205, 0.0, 0.5f, 0.7f}}, {-0.50, 0.0, Fl}, Up, Finish::DarkMetal, 40);
		M.Box({-0.50, 0.0, 1.125}, {0.31, 0.30, 0.025}, 0.018, Finish::Composite);
		M.Box({-0.47, 0.0, 1.200}, {0.29, 0.205, 0.060}, 0.050, Finish::Leather, DQuat::FromAxisAngle({0.0, 1.0, 0.0}, -0.07), 1.0, 7);
		M.Box({-0.885, 0.0, 1.560}, {0.024, 0.300, 0.420}, 0.020, Finish::Composite, Lean, 1.0, 5);
		M.Box({-0.825, 0.0, 1.560}, {0.050, 0.200, 0.380}, 0.045, Finish::Leather, Lean, 1.0, 7);
		for (int I = 0; I < 5; ++I) { const double Z = 1.29 + 0.13 * I; M.Box({-0.779 - 0.141 * (Z - 1.56), 0.0, Z}, {0.012, 0.185, 0.056}, 0.0115, Finish::Leather, Lean, 1.0, 6); }
		M.Box({-0.925, 0.0, 2.050}, {0.045, 0.145, 0.085}, 0.040, Finish::Leather, Lean, 1.0, 7);
		for (const double S : {-1.0, 1.0})
		{
			M.Box({-0.47, S * 0.245, 1.215}, {0.28, 0.048, 0.068}, 0.045, Finish::Leather, DQuat::FromAxisAngle({0.0, 1.0, 0.0}, -0.07), 1.0, 7);
			M.Box({-0.800, S * 0.245, 1.560}, {0.070, 0.048, 0.350}, 0.045, Finish::Leather, Lean, 1.0, 7);
			M.Rod({-0.930, S * 0.07, 2.00}, {-0.905, S * 0.07, 1.90}, 0.008, Finish::Chrome, 12);
			M.Rod({0.05, S * 0.22, Fl + 0.018}, {-1.05, S * 0.22, Fl + 0.018}, 0.016, Finish::Chrome, 14);
			M.Strap({{-0.900, S * 0.090, 1.960}, {-0.800, S * 0.092, 1.860}, {-0.735, S * 0.095, 1.620}, {-0.690, S * 0.075, 1.400}, {-0.520, S * 0.020, 1.278}}, {0.0, 1.0, 0.0}, 0.050, 0.004, Finish::Webbing);
			M.Strap({{-0.660, S * 0.300, 1.190}, {-0.620, S * 0.262, 1.290}, {-0.560, S * 0.130, 1.284}, {-0.510, S * 0.030, 1.280}}, {1.0, S * 0.3, 0.0}, 0.050, 0.004, Finish::Webbing);
			// Side consoles with armrest, stick (right) and speed lever (left).
			M.Box({-0.30, S * 0.470, 1.110}, {0.42, 0.095, 0.160}, 0.022, Finish::CockpitGrey, DQuat(), 0.9, 4);
			M.Box({-0.52, S * 0.470, 1.300}, {0.17, 0.070, 0.030}, 0.026, Finish::Leather, DQuat(), 1.0, 6);
			M.Box({-0.12, S * 0.470, 1.2705}, {0.20, 0.082, 0.004}, 0.003, Finish::CockpitBlack);
			for (int I = 0; I < 4; ++I)
			{
				const DVec3 O{0.015 + 0.0 * I, S * (0.420 + 0.033 * I), 1.2745};
				M.Rod(O + DVec3{0.0, 0.0, 0.006}, O, 0.010, Finish::BareMetal, 6, 0.001);
				M.Rod(O + DVec3{I % 2 == 0 ? 0.012 : -0.012, 0.0, 0.030}, O, 0.004, Finish::Chrome, 12, 0.003);
			}
		}
		M.Rod({-0.495, 0.0, 1.292}, {-0.495, 0.0, 1.268}, 0.034, Finish::BareMetal, 28, 0.006);
		{
			const DVec3 O{-0.16, 0.470, 1.274};
			M.Lathe({{0.012, 0.070, 0.0f, 0.8f}, {0.022, 0.050, 0.0f, 0.9f}, {0.026, 0.040, 0.0f, 0.7f}, {0.034, 0.028, 0.0f, 0.9f}, {0.040, 0.016, 0.0f, 0.7f}, {0.050, 0.0, 0.0f, 0.8f}}, O, Up, Finish::Rubber, 28);
			M.Rod(O + DVec3{0.012, 0.0, 0.17}, O + DVec3{0.0, 0.0, 0.05}, 0.018, Finish::Rubber, 20, 0.010);
			M.Box(O + DVec3{0.016, 0.0, 0.185}, {0.024, 0.021, 0.024}, 0.016, Finish::CockpitBlack, DQuat(), 1.0, 5);
			M.Rod(O + DVec3{0.012, -0.008, 0.216}, O + DVec3{0.012, -0.008, 0.200}, 0.006, Finish::WarnRed, 14);
		}
		{
			const DVec3 O{-0.16, -0.470, 1.274};
			M.Box(O + DVec3{0.0, 0.0, 0.001}, {0.110, 0.012, 0.002}, 0.0015, Finish::Cavity, DQuat(), 0.3);
			M.Rod(O + DVec3{0.030, 0.0, 0.110}, O, 0.008, Finish::Chrome, 14);
			M.Rod(O + DVec3{0.032, -0.045, 0.118}, O + DVec3{0.032, 0.045, 0.118}, 0.017, Finish::Rubber, 20, 0.008);
		}

		// Equipment benches along the wall, open ahead of the pilot: cabinet, sloped top, doors, vents.
		for (int I = 0; I < 9; ++I)
		{
			const double Gap = 0.025, A0 = 0.75 + (TwoPi - 1.5) * I / 9.0 + Gap / 2.0, A1 = 0.75 + (TwoPi - 1.5) * (I + 1) / 9.0 - Gap / 2.0;
			auto Pol = [](double R, double A, double Z) { return DVec3{R * std::cos(A), R * std::sin(A), Z}; };
			const std::vector<double> As = Linear(A0, A1, 14);
			const double Ri = 1.98, Ro = 2.40, H0 = 1.19, H1 = 1.27;
			M.Patch([&](double A, double Z) { return Pol(Ri, A, Z); }, As, Linear(Fl, H0, 4), Finish::CockpitGrey, true, 0.85, 0.4, 0.0);
			M.Patch([&](double A, double R) { return Pol(R, A, Mix(H0, H1, (R - Ri) / (Ro - Ri))); }, As, Linear(Ri, Ro, 5), Finish::CockpitBlack, true, 0.95, 0.4, 0.5);
			for (const double A : {A0, A1})
			{
				M.Patch([&](double R, double T) { return Pol(R, A, Mix(Fl, Mix(H0, H1, (R - Ri) / (Ro - Ri)), T)); }, Linear(Ri, Ro, 4), Linear(0.0, 1.0, 3), Finish::CockpitGrey, A == A1, 0.6);
			}
			const double Am = 0.5 * (A0 + A1);
			const DQuat Q = DQuat::FromAxisAngle(Up, Am);
			for (const double S : {-1.0, 1.0})
			{
				const double Ad = Am + S * 0.125;
				M.Box(Pol(Ri - 0.001, Ad, 1.075), {0.007, 0.205, 0.090}, 0.005, Finish::CockpitGrey, DQuat::FromAxisAngle(Up, Ad));
				M.Box(Pol(Ri - 0.010, Ad, 1.135), {0.005, 0.045, 0.006}, 0.004, Finish::Chrome, DQuat::FromAxisAngle(Up, Ad));
			}
			const double Slope = std::atan2(H1 - H0, Ro - Ri);
			const DQuat Top = Q * DQuat::FromAxisAngle({0.0, 1.0, 0.0}, -Slope);
			const DVec3 C = Pol(2.18, Am, Mix(H0, H1, (2.18 - Ri) / (Ro - Ri)));
			if (I % 3 == 1)
			{
				for (int J = 0; J < 9; ++J) { M.Box(C + Top.Rotate({-0.11 + 0.0275 * J, 0.0, 0.003}), {0.008, 0.20, 0.004}, 0.003, Finish::DarkMetal, Top); }
			}
			else
			{
				M.Box(C + Top.Rotate({0.0, 0.0, 0.004}), {0.13, 0.26, 0.006}, 0.004, Finish::DarkMetal, Top);
				for (int J = 0; J < 12; ++J)
				{
					const DVec3 O = C + Top.Rotate({-0.07 + 0.07 * (J / 6 == 0 ? 0.0 : 1.0), -0.20 + 0.08 * (J % 6), 0.010});
					const Finish F = J % 5 == 0 ? Finish::WarnRed : (J % 4 == 1 ? Finish::Placard : Finish::Rubber);
					M.Rod(O + Top.Rotate({0.0, 0.0, 0.016}), O, 0.013, F, 18, 0.004);
				}
			}
		}
		// Floor: raised walkway plates and a cable trunk behind the seat.
		for (const double S : {-1.0, 1.0})
		{
			M.Box({-0.30, S * 1.10, Fl + 0.006}, {0.85, 0.40, 0.006}, 0.004, Finish::Rubber, DQuat(), 0.9);
			for (const double X : {-1.10, 0.50}) { for (const double Y : {0.74, 1.46}) { M.Bolt({X, S * Y, Fl + 0.012}, Up, 0.008); } }
			M.Tube({{-1.05, S * 0.10, Fl + 0.03}, {-1.40, S * 0.14, Fl + 0.03}, {-1.75, S * 0.12, Fl + 0.03}, {-1.97, S * 0.12, Fl + 0.09}}, 0.022, Finish::Rubber, 12, 6);
		}
		// Dome ribs: five slim arches clear of the view ahead, a base ring, and the apex hub with a lamp.
		auto DomeAt = [&D](double T, double In) { return DVec3{(D.CanopyRadius - In) * std::cos(T), 0.0, D.CanopyBaseZ + (D.CanopyTopZ - D.CanopyBaseZ - In) * std::sin(T)}; };
		for (int I = 0; I < 5; ++I)
		{
			const DQuat Q = DQuat::FromAxisAngle(Up, Pi / 3.0 * (I + 1));
			std::vector<DVec3> P;
			for (int J = 0; J <= 12; ++J) { P.push_back(Q.Rotate(DomeAt(0.02 + (0.5 * Pi - 0.10) * J / 12.0, 0.022))); }
			M.Strap(P, Q.Rotate({0.0, 1.0, 0.0}), 0.034, 0.024, Finish::DarkMetal);
			M.Box(Q.Rotate(DomeAt(0.03, 0.045)), {0.022, 0.050, 0.045}, 0.008, Finish::BareMetal, Q);
		}
		M.Ring({0.0, 0.0, D.CanopyBaseZ + 0.012}, Up, D.CanopyRadius - 0.030, 0.020, Finish::DarkMetal, 144, 10);
		M.Rod({0.0, 0.0, D.CanopyTopZ - 0.018}, {0.0, 0.0, D.CanopyTopZ - 0.050}, 0.24, Finish::DarkMetal, 48, 0.010);
		M.Rod({0.0, 0.0, D.CanopyTopZ - 0.046}, {0.0, 0.0, D.CanopyTopZ - 0.062}, 0.13, Finish::LensWhite, 40, 0.006);
		return M.Out;
	}

	struct SaucerDetailSet
	{
		Section Exterior, Cabin, BaysOpen, BaysClosed, Leg;
	};

	inline SaucerDetailSet BuildSaucerDetails(const SaucerSpec& S, bool bRightHanded = true)
	{
		SaucerDetailSet Out;
		Builder M("Exterior", bRightHanded);
		Upper(M);
		Lower(M, S);
		// The vehicle material reads UV1 as a place in the aircraft's livery; keep to its plain field.
		M.SetUv1(0, [](const DVec3&, double& U, double& V) { U = 0.0; V = 0.0; });
		Out.Exterior = M.Out;
		Out.Cabin = BuildCabin(bRightHanded);
		BuildBays(S, bRightHanded, Out.BaysOpen, Out.BaysClosed);
		double Length = 1.35;
		for (int I = 0; I < S.NumContacts; ++I)
		{
			if (S.Contacts[I].Kind == AV::Flight::ContactKind::Gear) { Length = S.Contacts[I].Length; break; }
		}
		Out.Leg = BuildLeg(Length, bRightHanded);
		return Out;
	}
} // namespace AV::Saucer::DetailMesh
