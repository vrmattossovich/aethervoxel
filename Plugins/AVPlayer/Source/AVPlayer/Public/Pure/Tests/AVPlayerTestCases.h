// Copyright AetherVoxel. All rights reserved.
//
// AVPlayerTestCases.h — WS4 player math test cases.
//
// Written once, run by two harnesses (same pattern as AVCore):
//   * Plugins/AVPlayer/Tests/PlayerMathTests (plain C++, CI, no Unreal)
//   * AetherVoxel.Player.Math automation test inside the editor
// The walk tests use the real WS0 home-planet radius (500 km) and the stub environment model.

#pragma once

#include "Pure/AVPlayerMath.h"
#include "Pure/AVShotMetrics.h"
#include "Pure/AVEnvironmentModel.h"
#include "Pure/Tests/AVCoreTestCases.h" // AV::Tests::Reporter

#include <cmath>
#include <vector>

namespace AV::Tests::Player
{
	using namespace AV::Player;

	inline double Dist(const DVec3& A, const DVec3& B) { return (A - B).Length(); }

	/** Orthonormality error of a basis: |X.Y| + |Y.Z| + |Z.X| + sum of | |axis| - 1 |. */
	inline double OrthoError(const GravityBasis& B)
	{
		const DVec3 X = B.Forward(), Y = B.Right(), Z = B.Up();
		return std::fabs(Dot(X, Y)) + std::fabs(Dot(Y, Z)) + std::fabs(Dot(Z, X)) +
			std::fabs(X.Length() - 1.0) + std::fabs(Y.Length() - 1.0) + std::fabs(Z.Length() - 1.0);
	}

	// --- Rotations ---------------------------------------------------------------------------

	inline void MinimalRotationCases(Reporter& R)
	{
		const DVec3 Pairs[][2] = {
			{{0, 0, 1}, {0, 0, 1}},
			{{0, 0, 1}, {1, 0, 0}},
			{{0, 0, 1}, DVec3{1, 1, 1}.Normalized()},
			{{0, 0, 1}, {0, 0, -1}},                       // antiparallel: upside down
			{{1, 0, 0}, {-1, 0, 0}},
			{DVec3{0.3, -0.2, 0.9}.Normalized(), DVec3{-0.3, 0.2, -0.9}.Normalized()},
			{DVec3{0.6, 0.0, 0.8}, DVec3{0.6, 1e-9, 0.8}.Normalized()}, // nearly identical
		};
		double WorstMap = 0.0;
		double WorstTwist = 0.0;
		for (const auto& P : Pairs)
		{
			const DQuat Q = MinimalRotation(P[0], P[1]);
			WorstMap = std::fmax(WorstMap, Dist(Q.Rotate(P[0]), P[1]));
			// Minimal rotation's axis is perpendicular to both vectors: rotation angle equals the
			// angle between them (no extra twist).
			const double Angle = 2.0 * std::acos(Clamp(std::fabs(Q.W), 0.0, 1.0));
			WorstTwist = std::fmax(WorstTwist, std::fabs(Angle - AngleBetween(P[0], P[1])));
		}
		R.Near("MinimalRotation maps A onto B (incl. antiparallel)", WorstMap, 1e-12);
		R.Near("MinimalRotation angle equals angle(A,B): no twist", WorstTwist, 1e-7);
	}

	inline void RotateTowardsCases(Reporter& R)
	{
		const DVec3 A{0, 0, 1};
		const DVec3 B{1, 0, 0};
		const DVec3 Step = RotateTowards(A, B, 0.25);
		R.Near("RotateTowards limits the step angle", std::fabs(AngleBetween(A, Step) - 0.25), 1e-12);
		R.Near("RotateTowards stays on the great circle", std::fabs(Step.Y), 1e-15);
		R.Near("RotateTowards snaps when within reach", Dist(RotateTowards(A, B, 2.0), B), 0.0);
		const DVec3 Flip = RotateTowards(A, DVec3{0, 0, -1}, 0.1);
		R.Near("RotateTowards handles antiparallel", std::fabs(AngleBetween(A, Flip) - 0.1), 1e-12);
	}

	// --- Gravity basis ------------------------------------------------------------------------

	inline void BasisYawPitch(Reporter& R)
	{
		GravityBasis B;
		B.AddYaw(Pi / 2.0); // turn right 90 degrees
		R.Near("AddYaw +90 deg faces old right (+Y)", Dist(B.Forward(), DVec3{0, 1, 0}), 1e-12);
		R.Near("AddYaw keeps up", Dist(B.Up(), DVec3{0, 0, 1}), 1e-12);

		const double Pitch = 30.0 * Pi / 180.0;
		const DVec3 Look = B.ViewOrientation(Pitch).Rotate(DVec3{1, 0, 0});
		R.Near("Positive pitch looks up", std::fabs(Dot(Look, B.Up()) - std::sin(Pitch)), 1e-12);
		R.Near("Pitch keeps heading in the vertical plane", std::fabs(Dot(Look, B.Right())), 1e-12);
	}

	/**
	 * Walk once around a great circle of the 500 km home planet at walking pace with a 60 Hz
	 * tick, through the "south pole" where engine-space up is -Z. The basis must stay aligned
	 * with gravity, stay orthonormal, keep the heading tangent, and come back with the heading
	 * it started with (a great circle has no holonomy).
	 */
	inline void WalkGreatCircle(Reporter& R)
	{
		const BodyEnvironmentModel Env; // WS0 home planet: 500 km, 1 g
		DVec3 Pos{0.0, 0.0, Env.Radius};  // north pole
		GravityBasis B; // forward +X, up +Z
		const double Dt = 1.0 / 60.0;
		const double Speed = 2000.0; // m/s: a sped-up walk so the loop takes ~26 simulated minutes
		const int Steps = static_cast<int>(std::ceil(TwoPi * Env.Radius / (Speed * Dt)));
		double WorstUp = 0.0, WorstOrtho = 0.0, WorstTangent = 0.0;
		bool bPassedSouthPole = false;
		for (int I = 0; I < Steps; ++I)
		{
			// Move along the current heading, then project back onto the sphere (ground snap).
			Pos = (Pos + B.Forward() * (Speed * Dt)).Normalized() * Env.Radius;
			const DVec3 Up = (Env.Gravity(Pos) * -1.0).Normalized();
			B.Transport(Up);
			WorstUp = std::fmax(WorstUp, Dist(B.Up(), Up));
			WorstOrtho = std::fmax(WorstOrtho, OrthoError(B));
			WorstTangent = std::fmax(WorstTangent, std::fabs(Dot(B.Forward(), Up)));
			bPassedSouthPole = bPassedSouthPole || Pos.Z < -0.999 * Env.Radius;
		}
		R.True("Walk: passed the south pole (engine up = -Z)", bPassedSouthPole);
		R.Near("Walk: body up == -gravity every tick", WorstUp, 1e-12);
		R.Near("Walk: basis stays orthonormal after ~94k transports", WorstOrtho, 1e-9);
		R.Near("Walk: heading stays tangent to the ground", WorstTangent, 1e-12);
		R.Near("Walk: back near the start after one circumference (m)", Dist(Pos, DVec3{0, 0, Env.Radius}), Speed * Dt);
		R.Near("Walk: heading returns to +X (no drift, no twist)", Dist(B.Forward(), DVec3{1, 0, 0}), 1e-3);
	}

	/** Teleport straight to the antipode: the basis must re-align without NaNs. */
	inline void BasisFlip(Reporter& R)
	{
		GravityBasis B;
		B.AddYaw(0.7);
		B.Transport(DVec3{0, 0, -1});
		const bool bFinite = std::isfinite(B.Orientation.W) && std::isfinite(B.Orientation.X) &&
			std::isfinite(B.Orientation.Y) && std::isfinite(B.Orientation.Z);
		R.True("Flip: orientation finite", bFinite);
		R.Near("Flip: up is now -Z", Dist(B.Up(), DVec3{0, 0, -1}), 1e-12);
		R.Near("Flip: orthonormal", OrthoError(B), 1e-12);
		const GravityBasis S = GravityBasis::FromOrientation(DQuat::FromAxisAngle(DVec3{1, 2, 3}, 2.0), DVec3{0, 1, 0});
		R.Near("FromOrientation aligns up", Dist(S.Up(), DVec3{0, 1, 0}), 1e-12);
	}

	// --- Springs ------------------------------------------------------------------------------

	inline void Springs(Reporter& R)
	{
		// Exact critical spring: 30 fps and 240 fps land on the same value.
		CriticalSpring<double> A, B;
		A.Value = B.Value = 0.0;
		A.Velocity = B.Velocity = -3.0; // landing kick
		for (int I = 0; I < 30; ++I) A.Step(1.0, 12.0, 1.0 / 30.0);
		for (int I = 0; I < 240; ++I) B.Step(1.0, 12.0, 1.0 / 240.0);
		R.Near("CriticalSpring: frame-rate independent", std::fabs(A.Value - B.Value) + std::fabs(A.Velocity - B.Velocity), 1e-9);
		R.Near("CriticalSpring: settles in 1 s at w=12", std::fabs(A.Value - 1.0), 1e-3);

		// Critical damping never overshoots from rest.
		CriticalSpring<double> C;
		double Max = 0.0;
		for (int I = 0; I < 600; ++I) { C.Step(1.0, 8.0, 1.0 / 120.0); Max = std::fmax(Max, C.Value); }
		R.True("CriticalSpring: no overshoot from rest", Max <= 1.0 + 1e-12);

		// Under-damped spring overshoots a little, stays stable at a 10 fps hitch, and is close
		// to frame-rate independent thanks to fixed sub-steps.
		DampedSpring<double> D30, D144, DHitch;
		double Peak = 0.0;
		for (int I = 0; I < 30; ++I) { D30.Step(1.0, 14.0, 0.5, 1.0 / 30.0); Peak = std::fmax(Peak, D30.Value); }
		for (int I = 0; I < 144; ++I) D144.Step(1.0, 14.0, 0.5, 1.0 / 144.0);
		for (int I = 0; I < 10; ++I) DHitch.Step(1.0, 14.0, 0.5, 0.1);
		R.True("DampedSpring: zeta 0.5 overshoots (physical dip)", Peak > 1.05 && Peak < 1.25);
		R.Near("DampedSpring: 30 vs 144 fps within 1%", std::fabs(D30.Value - D144.Value), 0.01);
		R.Near("DampedSpring: stable through 100 ms hitches", std::fabs(DHitch.Value - 1.0), 0.01);

		// Works for vector types (camera offsets).
		CriticalSpring<DVec3> V;
		for (int I = 0; I < 120; ++I) V.Step(DVec3{1, 2, 3}, 10.0, 1.0 / 60.0);
		R.Near("CriticalSpring<DVec3> converges", Dist(V.Value, DVec3{1, 2, 3}), 1e-3);
	}

	// --- Jump assist --------------------------------------------------------------------------

	/** Runs a scripted sequence at 120 Hz. Returns the time the jump fired, or -1. */
	inline double RunJump(double LeaveGroundAt, double PressAt, double LandAt, double EndAt)
	{
		JumpAssist J;
		const double Dt = 1.0 / 120.0;
		bool bPressed = false;
		for (double T = 0.0; T < EndAt; T += Dt)
		{
			const bool bGrounded = T < LeaveGroundAt || T >= LandAt;
			J.Tick(Dt, bGrounded);
			if (!bPressed && T >= PressAt)
			{
				J.PressJump();
				bPressed = true;
			}
			if (J.ShouldJump(bGrounded))
			{
				J.ConsumeJump();
				return T;
			}
		}
		return -1.0;
	}

	inline void JumpAssistCases(Reporter& R)
	{
		R.True("Jump: grounded press fires immediately", std::fabs(RunJump(10.0, 1.0, 20.0, 2.0) - 1.0) < 0.01);
		R.True("Coyote: press 80 ms after leaving the ledge fires", RunJump(1.0, 1.08, 5.0, 2.0) > 0.0);
		R.True("Coyote: press 250 ms after leaving the ledge does not", RunJump(1.0, 1.25, 5.0, 2.0) < 0.0);
		const double Buffered = RunJump(0.5, 0.9, 1.0, 2.0);
		R.True("Buffer: press 100 ms before landing fires on landing", Buffered >= 1.0 && Buffered < 1.01);
		R.True("Buffer: press 300 ms before landing is dropped", RunJump(0.5, 0.7, 1.0, 2.0) < 0.0);

		// No double jump: after a coyote jump, a second press while still airborne is refused.
		JumpAssist J;
		J.Tick(0.01, true);
		J.Tick(0.05, false);
		J.PressJump();
		const bool bFirst = J.ShouldJump(false);
		J.ConsumeJump();
		J.Tick(0.01, false);
		J.PressJump();
		R.True("Coyote: one jump per ledge", bFirst && !J.ShouldJump(false));
	}

	// --- Movement state -----------------------------------------------------------------------

	inline void MoveStateCases(Reporter& R)
	{
		MoveStateInputs In;
		In.bGrounded = true;
		R.True("State: grounded", SelectMoveState(MoveState::Airborne, In) == MoveState::Grounded);
		In.bGrounded = false;
		R.True("State: airborne", SelectMoveState(MoveState::Grounded, In) == MoveState::Airborne);

		In.GravityMagnitude = 0.1; // inside the hysteresis band
		R.True("ZeroG: not entered inside the band", SelectMoveState(MoveState::Airborne, In) == MoveState::Airborne);
		R.True("ZeroG: not left inside the band", SelectMoveState(MoveState::ZeroG, In) == MoveState::ZeroG);
		In.GravityMagnitude = 0.01;
		R.True("ZeroG: entered below the enter threshold", SelectMoveState(MoveState::Airborne, In) == MoveState::ZeroG);
		In.bGrounded = true;
		R.True("ZeroG: never entered while standing", SelectMoveState(MoveState::Grounded, In) == MoveState::Grounded);
		In.bGrounded = false;
		In.GravityMagnitude = 0.2;
		R.True("ZeroG: left above the exit threshold", SelectMoveState(MoveState::ZeroG, In) == MoveState::Airborne);

		In.bInWater = true;
		R.True("Priority: water over air", SelectMoveState(MoveState::Airborne, In) == MoveState::Swimming);
		In.bOnLadder = true;
		R.True("Priority: ladder over water", SelectMoveState(MoveState::Swimming, In) == MoveState::Ladder);
		In.bSeated = true;
		R.True("Priority: seat over everything", SelectMoveState(MoveState::Ladder, In) == MoveState::Seated);
	}

	// --- Suit -------------------------------------------------------------------------------

	inline void SuitUnderwaterCases(Reporter& R)
	{
		SuitParams P;
		SuitState S;
		SuitWater W;
		W.bSubmerged = true;
		W.DepthM = 10.0;
		W.Density = 1025.0;
		SuitReadoutValues A = S.Step(P, 9.81, 101325.0, 288.15, 60.0, 1.3, W);
		R.True("Suit: under water the helmet seals even beneath breathable air", A.bHelmetSealed && !A.bBreathable);
		R.Near("Suit: 60 s swimming (x1.3) burns 78 s of O2", std::fabs(S.O2Seconds - (P.O2CapacitySeconds - 78.0)), 1e-9);
		R.Near("Suit: 10 m of sea water reads ~201.9 kPa", std::fabs(A.PressureKPa - (101.325 + 1025.0 * 9.81 * 10.0 / 1000.0)), 1e-9);
		R.True("Suit: submerged flag and depth reported", A.bSubmerged && std::fabs(A.DepthM - 10.0) < 1e-12);
		R.True("Suit: no depth warning at 10 m", !A.bDepthWarning);
		W.DepthM = 0.85 * P.MaxDepthM;
		A = S.Step(P, 9.81, 101325.0, 288.15, 0.1, 1.0, W);
		R.True("Suit: depth warning past 80% of the rating", A.bDepthWarning);
		const double Before = S.O2Seconds;
		A = S.Step(P, 9.81, 101325.0, 288.15, 5.0, 1.0); // surfaced
		R.True("Suit: surfacing in breathable air opens the helmet and refills", A.bBreathable && !A.bHelmetSealed && S.O2Seconds > Before);
		R.True("Suit: surfaced readout clears the water fields", !A.bSubmerged && A.DepthM == 0.0 && !A.bDepthWarning);
	}

	inline void SuitCases(Reporter& R)
	{
		const BodyEnvironmentModel Home;
		BodyEnvironmentModel Moon;
		Moon.Radius = 150000.0;
		Moon.SurfaceGravity = 1.6;
		Moon.SeaLevelDensity = 0.0;

		SuitParams P;
		SuitState S;
		const DVec3 HomeSurface{0, 0, Home.Radius};
		SuitReadoutValues A = S.Step(P, Home.Gravity(HomeSurface).Length(), Home.Pressure(HomeSurface), Home.Temperature(HomeSurface), 1.0, 1.0);
		R.Near("Suit: home surface reads 1.00 g", std::fabs(A.GravityG - 9.81 / StandardGravity), 1e-12);
		R.Near("Suit: home surface 101.3 kPa", std::fabs(A.PressureKPa - 101.325), 1e-9);
		R.Near("Suit: home surface 15 C", std::fabs(A.TemperatureC - 15.0), 1e-9);
		R.True("Suit: breathable on the home surface, helmet open", A.bBreathable && !A.bHelmetSealed);

		const DVec3 MoonSurface{0, 0, Moon.Radius};
		const double MoonG = Moon.Gravity(MoonSurface).Length();
		for (int I = 0; I < 600; ++I) // 10 minutes at rest on the moon
		{
			A = S.Step(P, MoonG, Moon.Pressure(MoonSurface), 250.0, 1.0, 1.0);
		}
		R.True("Suit: vacuum seals the helmet", !A.bBreathable && A.bHelmetSealed);
		R.Near("Suit: 10 min at rest burns 600 s of O2", std::fabs(S.O2Seconds - (P.O2CapacitySeconds - 600.0)), 1e-9);
		R.Near("Suit: moon reads 0.163 g", std::fabs(A.GravityG - 1.6 / StandardGravity), 1e-12);

		for (int I = 0; I < 1000; ++I) // sprinting until empty
		{
			A = S.Step(P, MoonG, 0.0, 250.0, 1.0, 1.6);
		}
		R.True("Suit: reserve clamps at zero and warns", S.O2Seconds == 0.0 && A.bO2Warning);

		// High altitude on the home planet: below 50 kPa the helmet seals (~5.9 km scale).
		const DVec3 High{0, 0, Home.Radius + 7000.0};
		A = S.Step(P, Home.Gravity(High).Length(), Home.Pressure(High), Home.Temperature(High), 1.0, 1.0);
		R.True("Suit: 7 km altitude is not breathable", !A.bBreathable);
		A = S.Step(P, 9.81, 101325.0, 288.15, 10.0, 1.0); // reserve was empty
		R.Near("Suit: refills in breathable air", std::fabs(S.O2Seconds - 10.0 * P.RefillRate), 1e-9);
		A = S.Step(P, 9.81, 101325.0, 288.15, 3600.0, 1.0);
		R.Near("Suit: refill clamps at capacity", std::fabs(S.O2Seconds - P.O2CapacitySeconds), 0.0);
		A = S.Step(P, 9.81, 101325.0, 200.0, 0.0, 1.0);
		R.True("Suit: cold warning below -20 C", A.bTemperatureWarning);
	}

	inline void LadderMath(Reporter& R)
	{
		const DVec3 Bottom{0, 0, 0}, Top{0, 0, 4};
		R.Near("Ladder: mid", std::fabs(SegmentParameter(Bottom, Top, DVec3{1, 0, 2}) - 0.5), 1e-15);
		R.True("Ladder: above top", SegmentParameter(Bottom, Top, DVec3{0, 0, 5}) > 1.0);
		R.True("Ladder: below bottom", SegmentParameter(Bottom, Top, DVec3{0, 0, -1}) < 0.0);
	}

	/** Image checks used by the disaster self-test on its screenshots (synthetic frames). */
	inline void ShotMetricsCases(Reporter& R)
	{
		const int W = 320, H = 180;
		std::vector<uint8_t> Px(static_cast<size_t>(W * H * 4));
		auto Fill = [&](uint8_t B, uint8_t G, uint8_t Rr)
		{
			for (size_t I = 0; I < Px.size(); I += 4)
			{
				Px[I] = B; Px[I + 1] = G; Px[I + 2] = Rr; Px[I + 3] = 255;
			}
		};
		auto Put = [&](int X, int Y, uint8_t B, uint8_t G, uint8_t Rr)
		{
			if (X < 0 || Y < 0 || X >= W || Y >= H) { return; }
			uint8_t* P = &Px[(static_cast<size_t>(Y) * W + static_cast<size_t>(X)) * 4];
			P[0] = B; P[1] = G; P[2] = Rr;
		};
		const Shot::Image Img{Px.data(), W, H};
		const Shot::Region All;

		// Night sky: 60 single-pixel stars, then one 3 px wide streak 80 px long.
		Fill(6, 5, 5);
		for (int K = 0; K < 60; ++K) { Put((K * 37) % W, (K * 53) % H, 220, 220, 220); }
		// Bloomed bright stars: 5x5 blobs, which a 2x2 block count took for streaks (Kanpeki round 3).
		for (int K = 0; K < 12; ++K)
		{
			for (int Dy = -2; Dy <= 2; ++Dy) { for (int Dx = -2; Dx <= 2; ++Dx) { Put(20 + K * 24 + Dx, 150 + Dy, 200, 200, 200); } }
		}
		R.True("Shot: stars, even bloomed ones, are not streaks", Shot::Streaks(Img, All).Count == 0);
		for (int T = 0; T < 80; ++T)
		{
			for (int Wd = 0; Wd < 3; ++Wd) { Put(100 + T, 40 + T / 2 + Wd, 200, 230, 210); }
		}
		const Shot::StreakResult Sr = Shot::Streaks(Img, All);
		R.True("Shot: a 3 px meteor streak is one streak, 80 px long", Sr.Count == 1 && Sr.Longest >= 78);

		// A meteor seen by day-lit haze (Kanpeki round 4): a bloomed 9x9 head and a 1 px tail 40 px
		// long on a grey sky; the old pixel-count thinness test dropped it. A dense star field of
		// touching pairs and a ring (HUD dial) stay out.
		Fill(130, 128, 125);
		for (int K = 0; K < 400; ++K) { Put((K * 37) % W, (K * 53) % H, 200, 200, 200); Put((K * 37) % W + 1, (K * 53) % H, 200, 200, 200); }
		for (int K = 0; K < 360; K += 2)
		{
			const double A = K * 3.14159265358979 / 180.0;
			Put(60 + static_cast<int>(std::lround(20.0 * std::cos(A))), 90 + static_cast<int>(std::lround(20.0 * std::sin(A))), 230, 230, 230);
		}
		R.True("Shot: a dense star field and a ring are not streaks", Shot::Streaks(Img, All).Count == 0);
		for (int Dy = -4; Dy <= 4; ++Dy) { for (int Dx = -4; Dx <= 4; ++Dx) { Put(250 + Dx, 120 + Dy, 255, 255, 255); } }
		for (int T = 5; T < 45; ++T) { Put(250 - T, 120 - T / 3, 200, 205, 200); }
		const Shot::StreakResult Sh = Shot::Streaks(Img, All);
		R.True("Shot: a streak with a bloomed head counts", Sh.Count == 1 && Sh.Longest >= 40);
		// Inside its own box, a short fat dash counts without the elongation test.
		Fill(5, 5, 5);
		for (int Dy = -4; Dy <= 4; ++Dy) { for (int Dx = -8; Dx <= 8; ++Dx) { Put(160 + Dx, 90 + Dy, 255, 255, 255); } }
		const Shot::Region Dash{140.0 / W, 75.0 / H, 180.0 / W, 105.0 / H};
		R.True("Shot: a fat dash fails the elongation test but counts in its box",
			Shot::Streaks(Img, Dash).Count == 0 && Shot::Streaks(Img, Dash, 24.0, 4, false).Longest == 17);

		// Blow-out: a fifth of the frame clipped.
		Fill(90, 110, 130);
		for (int Y = 0; Y < H; ++Y) { for (int X = 0; X < W / 5; ++X) { Put(X, Y, 255, 255, 255); } }
		R.Near("Shot: blown fraction", std::fabs(Shot::BlownFraction(Img, All) - 0.2), 1e-9);
		R.True("Shot: a region away from the clipped band has none", Shot::BlownFraction(Img, Shot::Region{0.5, 0.0, 1.0, 1.0}) == 0.0);

		// Snow: dark blobs on a grey sky score; light ones do not.
		Fill(120, 120, 120);
		R.True("Shot: a flat sky has no specks", Shot::DarkSpeckFraction(Img, All) == 0.0);
		for (int K = 0; K < 200; ++K)
		{
			const int Cx = (K * 41) % W, Cy = (K * 23) % H;
			for (int Dy = -1; Dy <= 1; ++Dy) { for (int Dx = -1; Dx <= 1; ++Dx) { Put(Cx + Dx, Cy + Dy, 25, 25, 25); } }
		}
		const double Dark = Shot::DarkSpeckFraction(Img, All);
		Fill(120, 120, 120);
		for (int K = 0; K < 200; ++K)
		{
			const int Cx = (K * 41) % W, Cy = (K * 23) % H;
			for (int Dy = -1; Dy <= 1; ++Dy) { for (int Dx = -1; Dx <= 1; ++Dx) { Put(Cx + Dx, Cy + Dy, 235, 235, 235); } }
		}
		R.True("Shot: dark flakes on a grey sky are specks, white flakes are not", Dark > 0.02 && Shot::DarkSpeckFraction(Img, All) == 0.0);

		// Contrast: a striped field loses most of it under a uniform veil (dust wall).
		for (int Y = 0; Y < H; ++Y) { for (int X = 0; X < W; ++X) { const uint8_t V = (X / 8) % 2 ? 200 : 60; Put(X, Y, V, V, V); } }
		const double Clear = Shot::Stats(Img, All).Contrast();
		for (int Y = 0; Y < H; ++Y) { for (int X = 0; X < W; ++X) { const uint8_t V = (X / 8) % 2 ? 150 : 129; Put(X, Y, V, V, V); } }
		R.True("Shot: a veil cuts RMS contrast", Clear > 0.5 && Shot::Stats(Img, All).Contrast() < 0.2 * Clear);

		// Lava: orange pixels counted, grey and blue sky not.
		Fill(150, 140, 130);
		for (int Y = 0; Y < H / 10; ++Y) { for (int X = 0; X < W; ++X) { Put(X, H - 1 - Y, 20, 90, 230); } }
		R.True("Shot: lava-lit band is orange", std::fabs(Shot::OrangeFraction(Img, All) - 0.1) < 0.01);

		// Debug paint and the inside/outside split (where a volume is, and whether it shows there).
		{
			std::vector<uint8_t> Mk(Px.size());
			const Shot::Image Mask{Mk.data(), W, H};
			for (size_t I = 0; I < Mk.size(); I += 4) { Mk[I] = 40; Mk[I + 1] = 60; Mk[I + 2] = 80; Mk[I + 3] = 255; }
			// A painted column 20 px wide, x 150..170, y 40..140 (tonemapped magenta: 250, 70, 245).
			for (int Y = 40; Y < 140; ++Y) { for (int X = 150; X < 170; ++X) { uint8_t* Q = &Mk[(static_cast<size_t>(Y) * W + static_cast<size_t>(X)) * 4]; Q[0] = 245; Q[1] = 70; Q[2] = 250; } }
			const uint8_t White[4] = {250, 250, 250, 255}, Pink[4] = {200, 160, 230, 255};
			R.True("Shot: white and a pale pink sky are not paint", !Shot::IsPaint(White) && !Shot::IsPaint(Pink));
			// Paint the tonemapper paled (round 6: a filled column read 1.3%, a visible ring 0%).
			const uint8_t PalePaint[4] = {255, 200, 255, 255}, DimPaint[4] = {120, 30, 125, 255}, RedBanner[4] = {60, 70, 230, 255};
			R.True("Shot: pale and dim paint count, a red banner does not", Shot::IsPaint(PalePaint) && Shot::IsPaint(DimPaint) && !Shot::IsPaint(RedBanner));
			const Shot::Region ColBox{150.0 / W, 40.0 / H, 170.0 / W, 140.0 / H};
			R.Near("Shot: painted box is all paint", std::fabs(Shot::PaintFraction(Mask, ColBox) - 1.0), 1e-9);
			R.True("Shot: no paint elsewhere", Shot::PaintFraction(Mask, Shot::Region{0.0, 0.0, 0.4, 1.0}) == 0.0);
			// Normal frame: a sky of 150 with the column at 90 where painted -> it shows.
			Fill(150, 150, 150);
			for (int Y = 40; Y < 140; ++Y) { for (int X = 150; X < 170; ++X) { Put(X, Y, 90, 90, 90); } }
			const Shot::SplitResult Sp = Shot::SplitByPaint(Img, Mask, Shot::Region{0.3, 0.1, 0.7, 0.9});
			R.True("Shot: a dark column against the sky differs inside its paint mask", Sp.NIn == 2000 && Sp.Difference() > 0.3);
			// Same mask on a frame where nothing is drawn there -> no difference.
			Fill(150, 150, 150);
			R.True("Shot: an empty view does not", Shot::SplitByPaint(Img, Mask, Shot::Region{0.3, 0.1, 0.7, 0.9}).Difference() < 1e-9);
			for (int Y = 40; Y < 140; ++Y) { for (int X = 150; X < 170; ++X) { Put(X, Y, 90, 90, 90); } }
			const Shot::SplitResult Br = Shot::SplitBoxRing(Img, ColBox, Shot::Region{100.0 / W, 20.0 / H, 220.0 / W, 160.0 / H});
			R.True("Shot: box vs ring", Br.NIn == 2000 && std::fabs(Br.MeanIn - 90.0) < 1.0 && std::fabs(Br.MeanOut - 150.0) < 1.0);
			// Edge step: the column at 90 on a 150 sky steps by 60 at its edge; on a flat frame, none.
			long long En = 0;
			R.True("Shot: a silhouette steps at its paint edge", std::fabs(Shot::EdgeStep(Img, Mask, Shot::Region{0.3, 0.1, 0.7, 0.9}, 2, &En) - 60.0) < 1.0 && En > 0);
			Fill(150, 150, 150);
			R.True("Shot: no step where nothing is drawn", Shot::EdgeStep(Img, Mask, Shot::Region{0.3, 0.1, 0.7, 0.9}, 2) < 1e-9);
			// Banner red: warning text counts, a sunset orange and the amber caution do not.
			for (int X = 100; X < 200; ++X) { Put(X, 20, 40, 50, 230); }
			R.True("Shot: banner red counts", Shot::WarningRedFraction(Img, Shot::Region{100.0 / W, 20.0 / H, 200.0 / W, 21.0 / H}) > 0.99);
			for (int X = 100; X < 200; ++X) { Put(X, 20, 60, 140, 240); Put(X, 21, 40, 200, 255); }
			R.True("Shot: orange and amber do not", Shot::WarningRedFraction(Img, Shot::Region{100.0 / W, 20.0 / H, 200.0 / W, 22.0 / H}) == 0.0);
		}
	}

	/** Soft ground: deeper is slower, trodden is easier, firm ground changes nothing. */
	inline void SoftGround(Reporter& R)
	{
		const double Boot = 30.0; // kPa, a suited explorer at 1 g
		const GroundFeel Rock = WalkOn(0.0, 0.0, 0.0, false, Boot), Sand = WalkOn(0.0, 0.07, 0.0, false, Boot), Snow = WalkOn(0.3, 0.0, 0.0, false, Boot),
			Mud = WalkOn(0.0, 0.10, 0.0, true, Boot), Turf = WalkOn(0.0, 0.03, 0.0, false, Boot);
		R.True("Soft ground: rock is firm", Rock.SinkM == 0.0 && Rock.SpeedFactor == 1.0);
		R.True("Soft ground: turf, sand, mud and snow slow the walk more and more",
			Turf.SpeedFactor > Sand.SpeedFactor && Sand.SpeedFactor > Mud.SpeedFactor && Mud.SpeedFactor > Snow.SpeedFactor && Snow.SpeedFactor > 0.5);
		R.True("Soft ground: snow swallows the boot, sand a few centimetres", Snow.SinkM > 0.2 && Snow.SinkM < 0.3 && Sand.SinkM > 0.03 && Sand.SinkM < 0.07);
		R.True("Soft ground: a trodden path is easier", WalkOn(0.3, 0.0, 0.25, false, Boot).SpeedFactor > Snow.SpeedFactor + 0.1);
		R.True("Soft ground: low gravity sinks less", WalkOn(0.3, 0.0, 0.0, false, Boot * 0.16).SinkM < Snow.SinkM);
		const GroundFeel Odd = WalkOn(-1.0, 50.0, -5.0, true, 1.0e9);
		R.True("Soft ground: odd input stays in range", Odd.SinkM <= 0.35 && Odd.SpeedFactor >= 0.55 && Odd.SpeedFactor <= 1.0);
	}

	inline void RunAll(Reporter& R)
	{
		MinimalRotationCases(R);
		RotateTowardsCases(R);
		BasisYawPitch(R);
		WalkGreatCircle(R);
		BasisFlip(R);
		Springs(R);
		JumpAssistCases(R);
		MoveStateCases(R);
		SuitCases(R);
		SuitUnderwaterCases(R);
		LadderMath(R);
		ShotMetricsCases(R);
		SoftGround(R);
	}
} // namespace AV::Tests::Player
