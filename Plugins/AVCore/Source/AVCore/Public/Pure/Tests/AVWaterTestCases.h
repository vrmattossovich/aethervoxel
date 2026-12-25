// Copyright AetherVoxel. All rights reserved.
//
// AVWaterTestCases.h — tests for AVWater.h (waves, optics, pressure, diver, swim mode, ripples,
// spray). Run by Tools/CoreMathTests (CI) and the AetherVoxel.Core.Water automation test.

#pragma once

#include "AVCoreTestCases.h" // Reporter
#include "../AVWater.h"

#include <cmath>
#include <limits>
#include <vector>

namespace AV::Tests::Water
{
	using namespace AV::Water;

	// --- Waves --------------------------------------------------------------------------------

	inline void Waves(Reporter& R)
	{
		// Periodic in the 1024 m texture space: shifting by a period changes nothing.
		const DVec3 P{1234.5, -876.25, 498765.0};
		const WaveSample A = SampleWaves(P, 17.3, 1.0);
		const WaveSample B = SampleWaves(P + DVec3{1024.0, -2048.0, 1024.0}, 17.3, 1.0);
		R.Near("Waves periodic over the 1024 m texture space (height)", std::fabs(A.Height - B.Height), 1e-9);

		// Gradient equals the finite difference of the height field.
		double WorstGrad = 0.0;
		double WorstDt = 0.0;
		const double E = 1e-4;
		const DVec3 Pts[] = {{10.0, 20.0, 30.0}, {-500.0, 333.3, 7.0}, {900.1, -1.0, 512.5}};
		for (const DVec3& Q : Pts)
		{
			const WaveSample S = SampleWaves(Q, 3.0, 1.3);
			const double Gx = (SampleWaves(Q + DVec3{E, 0, 0}, 3.0, 1.3).Height - SampleWaves(Q - DVec3{E, 0, 0}, 3.0, 1.3).Height) / (2 * E);
			const double Gy = (SampleWaves(Q + DVec3{0, E, 0}, 3.0, 1.3).Height - SampleWaves(Q - DVec3{0, E, 0}, 3.0, 1.3).Height) / (2 * E);
			const double Gz = (SampleWaves(Q + DVec3{0, 0, E}, 3.0, 1.3).Height - SampleWaves(Q - DVec3{0, 0, E}, 3.0, 1.3).Height) / (2 * E);
			WorstGrad = std::fmax(WorstGrad, (S.Gradient - DVec3{Gx, Gy, Gz}).Length());
			const double Ht = (SampleWaves(Q, 3.0 + E, 1.3).Height - SampleWaves(Q, 3.0 - E, 1.3).Height) / (2 * E);
			WorstDt = std::fmax(WorstDt, std::fabs(S.VerticalSpeed - Ht));
		}
		R.Near("Wave gradient matches finite differences", WorstGrad, 1e-6);
		R.Near("Wave vertical speed matches d(height)/dt", WorstDt, 1e-6);

		// Height bounded by the amplitude sum; chop 0 is flat.
		double MaxH = 0.0;
		for (int I = 0; I < 2000; ++I)
		{
			const DVec3 Q{I * 0.731, I * 1.37, I * 0.11};
			MaxH = std::fmax(MaxH, std::fabs(SampleWaves(Q, I * 0.05, 1.0).Height));
		}
		R.True("Wave height never exceeds the amplitude sum", MaxH <= MaxWaveHeight(1.0) + 1e-12);
		R.True("Waves are not trivially small (> 40% of the bound seen)", MaxH > 0.4 * MaxWaveHeight(1.0));
		R.Near("Chop 0 is flat water", std::fabs(SampleWaves(P, 5.0, 0.0).Height), 0.0);

		// Wave numbers are whole cycles per 1024 m and obey deep-water dispersion.
		double WorstDisp = 0.0;
		for (int I = 0; I < NumWaves; ++I)
		{
			const double C = WaveAngularFrequency(I) / WaveNumber(I); // phase speed
			WorstDisp = std::fmax(WorstDisp, std::fabs(C * C - WaveGravity / WaveNumber(I)));
		}
		R.Near("Deep-water dispersion c^2 = g / k", WorstDisp, 1e-9);

		// Normal tilts against the slope and stays unit.
		const WaveSample S = SampleWaves(DVec3{3.0, 4.0, 0.0}, 0.0, 1.0);
		const DVec3 N = S.Normal(DVec3{0, 0, 1});
		R.Near("Wave normal is unit", std::fabs(N.Length() - 1.0), 1e-12);
		R.True("Wave normal leans away from the uphill direction", Dot(N, DVec3{S.Gradient.X, S.Gradient.Y, 0.0}) <= 1e-12);

		// Sea state.
		R.Near("Calm sea keeps a low swell (chop 0.25)", std::fabs(ChopFromWind(0.0) - 0.25), 1e-12);
		R.Near("10 m/s wind = reference sea (chop 1)", std::fabs(ChopFromWind(10.0) - 1.0), 1e-12);
		R.True("Chop saturates in a gale", ChopFromWind(60.0) <= 2.2 + 1e-12);
		R.True("Lakes are calmer than the ocean at the same wind", ChopFromWind(10.0, true) < 0.5 * ChopFromWind(10.0));
		R.Near("Wind read back from the sea it raises", std::fabs(WindFromChop(ChopFromWind(7.0)) - 7.0), 1e-9);
		R.Near("Frozen water has no waves", ChopFromWind(30.0, false, true), 0.0);
	}

	// --- Optics and pressure ------------------------------------------------------------------

	inline void OpticsAndPressure(Reporter& R)
	{
		const Optics O;
		const DVec3 T = O.Transmittance(10.0);
		R.True("Red dies first under water, blue survives longest", T.X < T.Y && T.Y < T.Z);
		R.Near("Transmittance over 0 m is 1", (O.Transmittance(0.0) - DVec3{1, 1, 1}).Length(), 1e-15);
		const DVec3 D30 = O.DaylightAtDepth(30.0);
		R.True("At 30 m red daylight is all but gone (< 1e-3)", D30.X < 1e-3);
		R.True("At 30 m blue daylight is dimmed but present (3-40%)", D30.Z > 0.03 && D30.Z < 0.4);
		R.Near("Snell's window half-angle 48.6 degrees", std::fabs(SnellWindowHalfAngle() * 180.0 / 3.141592653589793 - 48.6), 0.05);
		R.Near("Fresnel at normal incidence ~2%", std::fabs(FresnelSchlick(1.0) - 0.0204), 2e-4);
		R.Near("Fresnel at grazing incidence is total", std::fabs(FresnelSchlick(0.0) - 1.0), 1e-12);

		// Refraction: straight down passes straight; beyond the critical angle reflects totally.
		DVec3 Out;
		R.True("Vertical ray refracts straight through", Refract(DVec3{0, 0, -1}, DVec3{0, 0, 1}, 1.0, RefractiveIndex, Out) && (Out - DVec3{0, 0, -1}).Length() < 1e-12);
		const double Ang = 60.0 * 3.141592653589793 / 180.0; // from below, 60 deg off vertical
		const DVec3 Up60{std::sin(Ang), 0.0, std::cos(Ang)};
		R.True("Looking up 60 deg off vertical from below: total internal reflection", !Refract(Up60, DVec3{0, 0, -1}, RefractiveIndex, 1.0, Out));
		const double Ang30 = 30.0 * 3.141592653589793 / 180.0;
		R.True("Looking up 30 deg off vertical: inside Snell's window", Refract(DVec3{std::sin(Ang30), 0.0, std::cos(Ang30)}, DVec3{0, 0, -1}, RefractiveIndex, 1.0, Out));

		const double P10 = PressureAtDepth(101325.0, OceanDensity, 9.81, 10.0);
		R.Near("10 m of sea water adds ~1 atm", std::fabs(P10 / 101325.0 - 1.9927), 1e-3);
		R.Near("No extra pressure above the surface", std::fabs(PressureAtDepth(101325.0, OceanDensity, 9.81, -3.0) - 101325.0), 0.0);
	}

	// --- Immersion ----------------------------------------------------------------------------

	inline void Capsule(Reporter& R)
	{
		const double Rr = 0.34, Hh = 0.9;
		const double Total = 4.0 / 3.0 * Pi * Rr * Rr * Rr + Pi * Rr * Rr * 2.0 * (Hh - Rr);
		R.Near("Capsule volume = sphere + cylinder", std::fabs(CapsuleVolume(Rr, Hh) - Total), 1e-12);
		R.Near("Half-submerged capsule displaces half", std::fabs(CapsuleVolumeBelow(Rr, Hh, Hh) - 0.5 * Total), 1e-12);
		bool bMono = true;
		double Last = -1.0;
		for (int I = 0; I <= 200; ++I)
		{
			const double V = CapsuleVolumeBelow(Rr, Hh, 2.0 * Hh * I / 200.0);
			bMono = bMono && V >= Last - 1e-15;
			Last = V;
		}
		R.True("Capsule submerged volume is monotonic in depth", bMono);
		R.Near("Capsule volume below the bottom is 0", CapsuleVolumeBelow(Rr, Hh, -1.0), 0.0);
		// Continuity at the cap/cylinder joints.
		const double J1 = std::fabs(CapsuleVolumeBelow(Rr, Hh, Rr - 1e-9) - CapsuleVolumeBelow(Rr, Hh, Rr + 1e-9));
		const double J2 = std::fabs(CapsuleVolumeBelow(Rr, Hh, 2 * Hh - Rr - 1e-9) - CapsuleVolumeBelow(Rr, Hh, 2 * Hh - Rr + 1e-9));
		R.Near("Capsule volume continuous at the joints", std::fmax(J1, J2), 1e-8);
	}

	// --- Diver --------------------------------------------------------------------------------

	/** Let a diver settle with no input for Seconds; returns final eye depth and speed. */
	inline void Settle(const DiverParams& P, double G, double StartEyeDepth, double Seconds, double Dt, double& OutEyeDepth, double& OutSpeed)
	{
		SwimEnvironment Env;
		Env.Gravity = DVec3{0, 0, -G};
		DVec3 V;
		double Eye = StartEyeDepth;
		const int Steps = static_cast<int>(Seconds / Dt);
		for (int I = 0; I < Steps; ++I)
		{
			Env.EyeDepth = Eye;
			V = StepSwim(P, Env, SwimInput{}, V, Dt);
			Eye -= V.Z * Dt;
		}
		OutEyeDepth = Eye;
		OutSpeed = V.Length();
	}

	inline void Diver(Reporter& R)
	{
		const DiverParams P;
		R.Near("Default diver is neutral at 12 m of sea water", std::fabs(NeutralDepth(P, OceanDensity, 101325.0, 9.81) - 12.0), 0.05);
		R.True("Diver floats in fresh water too, but is neutral shallower", NeutralDepth(P, FreshDensity, 101325.0, 9.81) < NeutralDepth(P, OceanDensity, 101325.0, 9.81));
		const DiverParams P20 = WithNeutralDepth(P, 20.0);
		R.Near("Re-trimming the diver moves the neutral depth where asked (20 m)", std::fabs(NeutralDepth(P20, OceanDensity, 101325.0, 9.81) - 20.0), 1e-9);
		const double FloatEye = FloatingEyeHeight(P, OceanDensity, 101325.0);
		R.True("Floating at rest, the eye rides 15-30 cm above calm water (camera clear of the waves)", FloatEye > 0.15 && FloatEye < 0.30);

		double Eye = 0.0, Speed = 0.0;
		Settle(P, 9.81, 2.0, 40.0, 1.0 / 60.0, Eye, Speed);
		R.Near("Released at 2 m, the diver surfaces and floats at the predicted line", std::fabs(-Eye - FloatEye), 0.01);
		R.True("... and comes to rest (< 2 cm/s)", Speed < 0.02);

		// Kanpeki: arriving with a splash left the diver hanging 0.7-1.6 m under. Idle near the
		// surface the swimmer treads water up: from 1.6 m the eye clears within 4 s.
		double EyeQuick = 0.0, SpeedQuick = 0.0;
		Settle(P, 9.81, 1.6, 4.0, 1.0 / 60.0, EyeQuick, SpeedQuick);
		R.True("Idle at 1.6 m, the eye is back above the water within 4 s", EyeQuick < 0.0);
		double EyeDeep = 0.0, SpeedDeep = 0.0;
		Settle(P, 9.81, 20.0, 3.0, 1.0 / 60.0, EyeDeep, SpeedDeep);
		R.True("Idle at 20 m there is no kick: the diver sinks (past neutral)", EyeDeep > 20.0);

		double EyeMoon = 0.0, SpeedMoon = 0.0;
		Settle(P, 1.62, 2.0, 80.0, 1.0 / 60.0, EyeMoon, SpeedMoon);
		R.Near("Float line is the same in low gravity (Archimedes scales with g)", std::fabs(EyeMoon - Eye), 0.01);

		// Deep: below neutral the diver sinks, above it rises.
		SwimEnvironment Env;
		Env.Gravity = DVec3{0, 0, -9.81};
		Env.EyeDepth = 30.0;
		DVec3 V = StepSwim(P, Env, SwimInput{}, DVec3{}, 2.0);
		R.True("At 30 m (below neutral) a resting diver sinks", V.Z < -0.05);
		Env.EyeDepth = 4.0;
		V = StepSwim(P, Env, SwimInput{}, DVec3{}, 2.0);
		R.True("At 4 m (above neutral) a resting diver rises", V.Z > 0.05);

		// Swim speed: full input reaches cruise; sprint reaches the hydro-jet speed.
		Env.EyeDepth = 12.0; // neutral: no vertical bias
		SwimInput In;
		In.Wish = DVec3{1, 0, 0};
		V = DVec3{};
		for (int I = 0; I < 1200; ++I)
		{
			V = StepSwim(P, Env, In, V, 1.0 / 60.0);
		}
		R.Near("Full input cruises at the cruise speed", std::fabs(V.X - P.CruiseSpeed) / P.CruiseSpeed, 0.01);
		In.bSprint = true;
		for (int I = 0; I < 1200; ++I)
		{
			V = StepSwim(P, Env, In, V, 1.0 / 60.0);
		}
		R.True("Sprint is faster than cruise", V.X > 1.6 * P.CruiseSpeed);

		// Can't swim up into the air: upward wish at the surface leaves you at the float line.
		In = SwimInput{};
		In.Wish = DVec3{0, 0, 1};
		SwimEnvironment Top = Env;
		DVec3 Vu;
		double EyeD = 0.5;
		for (int I = 0; I < 600; ++I)
		{
			Top.EyeDepth = EyeD;
			Vu = StepSwim(P, Top, In, Vu, 1.0 / 60.0);
			EyeD -= Vu.Z / 60.0;
		}
		R.True("Swimming up stops at the surface (eye < 40 cm above the water)", -EyeD < 0.4);

		// Frame-rate independence of a dive entry: 30 Hz vs 144 Hz.
		auto Dive = [&](double Dt)
		{
			SwimEnvironment E2;
			E2.Gravity = DVec3{0, 0, -9.81};
			DVec3 Vd{0, 0, -14.0}; // 10 m drop
			double Ed = -0.3;
			double Deepest = Ed;
			for (double T = 0.0; T < 6.0; T += Dt)
			{
				E2.EyeDepth = Ed;
				Vd = StepSwim(P, E2, SwimInput{}, Vd, Dt);
				Ed -= Vd.Z * Dt;
				Deepest = std::fmax(Deepest, Ed);
			}
			return Deepest;
		};
		const double D30 = Dive(1.0 / 30.0), D144 = Dive(1.0 / 144.0);
		R.True("A 10 m jump plunges 2-6 m deep before buoyancy wins", D144 > 2.0 && D144 < 6.0);
		R.Near("Plunge depth is frame-rate independent (30 vs 144 Hz)", std::fabs(D30 - D144), 0.25);

		// Waves carry a floating diver up and down.
		SwimEnvironment Wave = Env;
		Wave.EyeDepth = -FloatEye;
		Wave.SurfaceVerticalSpeed = 0.5;
		const DVec3 Vw = StepSwim(P, Wave, SwimInput{}, DVec3{}, 0.5);
		R.True("A rising swell lifts a floating diver", Vw.Z > 0.1);

		// A floater rides the swell: idle in a moderate and a rough sea, the eye keeps its float line
		// (Froude-Krylov + added mass follow the water's acceleration). Before, a chop-1 sea took
		// the eye from 0.4 m out to 0.75 m under, and a rough sea 2 m under.
		auto RideRange = [&](double Chop, double Dt)
		{
			const double Rr = 500000.0;
			double Z = Rr + 0.2;
			DVec3 Vr;
			double Lo = 1e9, Hi = -1e9;
			for (double T = 0.0; T < 40.0; T += Dt)
			{
				const WaveSample Ws = SampleWaves(DVec3{0, 0, Rr}, T, Chop);
				SwimEnvironment Er;
				Er.EyeDepth = Rr + Ws.Height - Z;
				Er.SurfaceVerticalSpeed = Ws.VerticalSpeed;
				Er.SurfaceVerticalAccel = Ws.VerticalAccel;
				SwimForces Fr;
				Vr = StepSwim(P, Er, SwimInput{}, Vr, Dt, &Fr);
				Z += Fr.Displacement.Z;
				if (T > 10.0)
				{
					Lo = std::fmin(Lo, Er.EyeDepth);
					Hi = std::fmax(Hi, Er.EyeDepth);
				}
			}
			return Hi - Lo;
		};
		R.True("A floater in a moderate sea keeps its float line within 10 cm", RideRange(1.0, 1.0 / 60.0) < 0.1);
		R.True("A floater in a rough sea keeps its float line within 20 cm", RideRange(2.2, 1.0 / 60.0) < 0.2);
		R.True("Riding the swell holds at 30 Hz too", RideRange(2.2, 1.0 / 30.0) < 0.25);

		// Long frames (a 0.36 s hitch every second, as a screenshot stalls the game): the water is
		// sampled at the end of each frame, as the game does. Before, the body was integrated
		// against a frozen swell and moved by its final velocity: under in ~30 % of frames.
		{
			const double Rr = 500000.0;
			double Z = Rr + 0.22, T = 0.0;
			DVec3 Vh;
			int Under = 0, Frames = 0;
			for (int I = 0; I < 60 * 40; ++I)
			{
				const double Dt = (I % 60 == 59) ? 0.36 : 1.0 / 60.0;
				T += Dt;
				const WaveSample Ws = SampleWaves(DVec3{0, 0, Rr}, T, 1.0);
				SwimEnvironment Eh;
				Eh.EyeDepth = Rr + Ws.Height - Z;
				Eh.SurfaceVerticalSpeed = Ws.VerticalSpeed;
				Eh.SurfaceVerticalAccel = Ws.VerticalAccel;
				Eh.SampleTime = Dt;
				if (T > 10.0)
				{
					Under += Eh.EyeDepth > 0.0 ? 1 : 0;
					++Frames;
				}
				SwimForces Fh;
				Vh = StepSwim(P, Eh, SwimInput{}, Vh, Dt, &Fh);
				Z += Fh.Displacement.Z;
			}
			R.True("A floater with a long frame every second stays out of the water (under in < 2 % of frames)", Under * 50 < Frames);
		}
	}

	// --- Swim mode ----------------------------------------------------------------------------

	inline void SwimMode(Reporter& R)
	{
		R.True("Knee-deep water: keep walking", !ShouldSwim(false, 0.5, true));
		R.Near("Dry ground: no wading drag", WadeSpeedFactor(0.0) - 1.0, 0.0);
		R.True("Knee-deep wading: a 4.2 m/s walk drops to 1.4-2.0 m/s", 4.2 * WadeSpeedFactor(0.5) > 1.4 && 4.2 * WadeSpeedFactor(0.5) < 2.0);
		R.True("Waist-deep wading: under 1.1 m/s walking", 4.2 * WadeSpeedFactor(1.0) < 1.1);
		R.True("Wading drag grows with depth", WadeSpeedFactor(0.2) > WadeSpeedFactor(0.5) && WadeSpeedFactor(0.5) > WadeSpeedFactor(1.0));
		R.True("Wading drag is finite for NaN depth", WadeSpeedFactor(std::nan("")) == 1.0);
		R.True("Chest-deep water: start swimming", ShouldSwim(false, 1.3, true));
		R.True("In the hysteresis band a swimmer keeps swimming", ShouldSwim(true, 1.15, true));
		R.True("In the band a walker keeps walking", !ShouldSwim(false, 1.15, true));
		R.True("Shallow with a floor under the feet: stand up", !ShouldSwim(true, 0.9, true));
		R.True("Shallow but no floor (over a drop-off): keep swimming", ShouldSwim(true, 0.9, false));
		R.True("Out of the water entirely: stop swimming", !ShouldSwim(true, -0.1, false));
		R.True("Ledge 0.8 m above the water is climbable", LedgeClimbSpeed(0.8, 9.81) > 0.0);
		R.Near("Ledge launch speed lifts the body over the ledge", std::fabs(LedgeClimbSpeed(0.8, 9.81) - std::sqrt(2 * 9.81 * 1.05)), 1e-12);
		R.Near("Ledge 2 m above the water is out of reach", LedgeClimbSpeed(2.0, 9.81), 0.0);
	}

	// --- Ripples ------------------------------------------------------------------------------

	inline void Ripples(Reporter& R)
	{
		// The old single-speed wave equation (AV.Water.RippleModel 0), kept for A/B.
		RippleField F;
		F.Model = 0;
		F.Init(128, 0.25);
		R.True("Ripple scheme is inside its CFL limit", F.WaveSpeed * F.StepSeconds / F.Cell < 0.7071);
		F.AddDisturbance(F.CentreX(), F.CentreY(), 0.6, 0.2, 0.5);
		const double E0 = [&] { RippleField G = F; G.StepOnce(F.StepSeconds); return G.Energy(); }();

		// Symmetric source stays symmetric.
		for (int I = 0; I < 60; ++I)
		{
			F.StepOnce(F.StepSeconds);
		}
		double Asym = 0.0;
		for (int J = 0; J < F.N; ++J)
		{
			for (int I = 0; I < F.N; ++I)
			{
				Asym = std::fmax(Asym, std::fabs(F.HeightAtCell(I, J) - F.HeightAtCell(F.N - 1 - I, J)));
				Asym = std::fmax(Asym, std::fabs(F.HeightAtCell(I, J) - F.HeightAtCell(J, I)));
			}
		}
		R.Near("A centred splash spreads symmetrically (float rounding only)", Asym, 1e-4);

		// Front speed ~ c: after 1 s the ring is ~1.4 m out.
		int Ring = 0;
		double Peak = 0.0;
		const int C = F.N / 2;
		for (int I = C; I < F.N; ++I)
		{
			const double A = std::fabs(F.HeightAtCell(I, C));
			if (A > Peak && I - C > 2)
			{
				Peak = A;
				Ring = I - C;
			}
		}
		const double RingM = Ring * F.Cell;
		R.True("Ripple front after 1 s lies 0.8-2.2 m out (c = 1.4 m/s)", RingM > 0.8 && RingM < 2.2);

		// Energy never grows; the sponge and damping absorb it.
		double MaxE = 0.0;
		for (int I = 0; I < 3000; ++I)
		{
			F.StepOnce(F.StepSeconds);
			MaxE = std::fmax(MaxE, F.Energy());
		}
		R.True("Ripple energy never grows (stable)", MaxE <= E0 * 1.0001);
		R.True("After 50 s the ripples have died away (< 1% energy)", F.Energy() < 0.01 * E0);

		// Dispersive ripples (the default): every wavelength at its own speed, w^2 = g k.
		{
			RippleField D;
			D.Init(192, 0.25);
			R.True("Ripples are dispersive by default", D.Model == 1);
			R.True("The dispersive kernel never pushes water away from flat (stable)", D.MinKernelResponse() > -1e-9);
			bool bClose = true;
			for (double Lambda : {0.5, 0.75, 1.0, 1.5})
			{
				const double True = std::sqrt(9.81 * 2.0 * 3.14159265358979 / Lambda);
				bClose &= std::fabs(D.ModelOmega(Lambda) / True - 1.0) < 0.06;
			}
			R.True("Ripples of 0.5-1.5 m run at the speed of real gravity waves (within 6 %)", bClose);
			R.True("Short ripples run slower than long ones", D.ModelOmega(0.5) / (2.0 * 3.14159265358979 / 0.5) < 0.8 * D.ModelOmega(1.5) / (2.0 * 3.14159265358979 / 1.5));
			R.True("A finer grid keeps the kernel's reach in metres", [] { RippleField Fine; Fine.Init(64, 0.125); return std::fabs(Fine.ModelOmega(1.0) / std::sqrt(9.81 * 2.0 * 3.14159265358979) - 1.0) < 0.06; }());

			// A body-sized splash: a train of rings, the long ones ahead, then the water calms and
			// the field goes idle (exactly flat, so calm water costs nothing).
			const SplashPlan Body = PlanSplash(9.0, 0.8);
			D.AddDisturbance(D.CentreX(), D.CentreY(), Body.RippleRadius, Body.RippleDepth, 0.0);
			double MaxAt1 = 0.0, MaxLater = 0.0;
			int Crests = 0;
			double Outer = 0.0;
			bool bFinite = true;
			for (int Step = 1; Step <= 60 * 120; ++Step)
			{
				D.StepOnce(D.StepSeconds);
				double M = 0.0;
				if (Step % 30 == 0 || Step == 180)
				{
					for (float Hv : D.Heights())
					{
						bFinite &= std::isfinite(Hv);
						M = std::fmax(M, std::fabs(Hv));
					}
				}
				if (Step == 60)
				{
					MaxAt1 = M;
				}
				else if (Step > 60 && (Step % 30 == 0))
				{
					MaxLater = std::fmax(MaxLater, M);
				}
				if (Step == 180)
				{
					// Count crests along a radius after 3 s.
					const int Mid = D.N / 2;
					double LineMax = 0.0;
					for (int I = Mid; I < D.N - D.Sponge; ++I)
					{
						LineMax = std::fmax(LineMax, std::fabs(D.HeightAtCell(I, Mid)));
					}
					for (int I = Mid + 1; I < D.N - D.Sponge - 1; ++I)
					{
						const float A = D.HeightAtCell(I - 1, Mid), B = D.HeightAtCell(I, Mid), E = D.HeightAtCell(I + 1, Mid);
						if (B > A && B >= E && B > 0.15 * LineMax)
						{
							++Crests;
							Outer = (I - Mid) * D.Cell;
						}
					}
				}
			}
			R.True("A splash spreads a train of rings (>= 3 crests after 3 s)", Crests >= 3);
			R.True("The leading ring runs ahead at the long waves' speed (3-6 m after 3 s)", Outer > 3.0 && Outer < 6.0);
			R.True("Dispersive ripples never grow (stable)", bFinite && MaxLater <= MaxAt1 * 1.05);
			bool bFlat = true;
			for (float Hv : D.Heights())
			{
				bFlat &= Hv == 0.0f;
			}
			R.True("Two minutes after a splash the field is exactly flat (calm water goes idle)", bFlat);
			R.True("A flat field has no curvature", D.MaxCurvature() == 0.0);
			R.True("Dispersive ripples stay stable stepped at 30 Hz (AV.Water.RippleStepHz 30)", []
			{
				RippleField H30;
				H30.StepSeconds = 1.0 / 30.0;
				H30.Init(96, 0.25);
				H30.AddDisturbance(H30.CentreX(), H30.CentreY(), 0.48, 0.2, 0.0);
				double Early = 0.0, Late = 0.0;
				for (int Sn = 0; Sn < 30 * 40; ++Sn)
				{
					H30.StepOnce(H30.StepSeconds);
					for (float Hv : H30.Heights())
					{
						(Sn < 30 ? Early : Late) = std::fmax(Sn < 30 ? Early : Late, std::fabs(Hv));
					}
				}
				return std::isfinite(Late) && Late < Early;
			}());

			// Rings bend the surface enough for the caustics to show: a wader at a walk (push 1.6)
			// curves the water by > 0.5 /m near the body, which on a 0.8 m bed is a > 10 % caustic band.
			RippleField Wd;
			Wd.Init(96, 0.25);
			double Xw = Wd.CentreX() - 2.25;
			for (int I = 0; I < 180; ++I)
			{
				Xw += 1.5 / 60.0;
				Wd.AddDisturbance(Xw, Wd.CentreY(), 0.3, 0.0012 * 1.5 * std::sqrt(0.84) * 1.6, 0.0);
				Wd.StepOnce(Wd.StepSeconds);
			}
			R.True("A walking wader's rings curve the water enough to cast caustics (> 0.5 /m)", 0.25 * 0.8 * Wd.MaxCurvature() > 0.1);
		}

		// Non-finite input is refused and can never spread (Kanpeki rounds 3-5: a black sea that
		// only cleared when the renderer's history was reset).
		{
			RippleField Z;
			Z.Init(32, 0.25);
			const double NaN = std::numeric_limits<double>::quiet_NaN();
			Z.AddDisturbance(Z.CentreX(), Z.CentreY(), 0.6, NaN, 0.0);
			Z.AddDisturbance(NaN, Z.CentreY(), 0.6, 0.1, 0.0);
			Z.AddDisturbance(Z.CentreX(), Z.CentreY(), 0.6, std::numeric_limits<double>::infinity(), 0.0);
			R.True("Non-finite disturbances are refused", Z.RejectedDisturbances == 3);
			Z.AddDisturbance(Z.CentreX(), Z.CentreY(), 0.6, 50.0, 0.0); // absurd but finite
			bool bFinite = true;
			double MaxH = 0.0;
			for (int I = 0; I < 120; ++I)
			{
				Z.StepOnce(Z.StepSeconds);
			}
			for (int J = 0; J < Z.N; ++J)
			{
				for (int I = 0; I < Z.N; ++I)
				{
					bFinite &= std::isfinite(Z.HeightAtCell(I, J)) && std::isfinite(Z.FoamAtCell(I, J));
					MaxH = std::fmax(MaxH, std::fabs(Z.HeightAtCell(I, J)));
				}
			}
			R.True("The ripple field stays finite", bFinite);
			R.True("Ripple heights are clamped to MaxHeight", MaxH <= Z.MaxHeight + 1e-6);
		}

		// Recentring keeps a ripple fixed in the world.
		RippleField S;
		S.Init(64, 0.25);
		S.Recentre(0.0, 0.0);
		S.AddDisturbance(1.0, -0.5, 0.4, 0.1);
		const double Before = S.HeightAt(1.0, -0.5);
		S.Recentre(3.0, 2.0); // 12 and 8 cells
		R.Near("Scrolling the grid keeps ripples in place", std::fabs(S.HeightAt(1.0, -0.5) - Before), 1e-7);
		S.Recentre(1000.0, 0.0);
		R.Near("Jumping far away clears the field", std::fabs(S.HeightAt(1000.0, 0.0)), 0.0);

		// A moving disturbance leaves a V-shaped wake behind it, not ahead.
		RippleField W;
		W.Init(160, 0.25);
		const double Y = W.CentreY();
		double X = W.CentreX() - 15.0;
		for (int I = 0; I < 240; ++I) // 4 s at 3 m/s (> c): supersonic wake
		{
			X += 3.0 / 60.0;
			W.AddDisturbance(X, Y, 0.35, 0.01, 0.02);
			W.StepOnce(W.StepSeconds);
		}
		const double Ahead = std::fabs(W.HeightAt(X + 2.0, Y));
		double Behind = 0.0;
		for (int K = 1; K < 16; ++K)
		{
			Behind = std::fmax(Behind, std::fabs(W.HeightAt(X - 4.0, Y + K * 0.25)));
		}
		R.True("A swimmer faster than the ripples leaves a wake behind, calm water ahead", Behind > 10.0 * Ahead);

		// Foam: added by disturbances, decays.
		RippleField Fo;
		Fo.Init(32, 0.25);
		Fo.AddDisturbance(Fo.CentreX(), Fo.CentreY(), 0.5, 0.0, 1.0);
		const float F0 = Fo.FoamAtCell(16, 16);
		for (int I = 0; I < 600; ++I)
		{
			Fo.StepOnce(Fo.StepSeconds);
		}
		R.True("Foam appears where the water is churned", F0 > 0.5f);
		R.True("Foam fades within ~10 s", Fo.FoamAtCell(16, 16) < 0.15f * F0);

		// Foam on the outer ring decays too (it used to stay forever once scrolled there).
		RippleField Fb;
		Fb.Init(32, 0.25);
		Fb.AddDisturbance(0.0 + Fb.Cell * 0.5, Fb.CentreY(), 0.25, 0.0, 1.0);
		const float B0 = Fb.FoamAtCell(0, 16);
		for (int I = 0; I < 600; ++I)
		{
			Fb.StepOnce(Fb.StepSeconds);
		}
		R.True("Foam on the field's border decays", B0 > 0.5f && Fb.FoamAtCell(0, 16) < 0.15f * B0);

		// Gentle rings (a wader's, slope ~0.4) do not whiten; breaking crests (slope > 0.55) do.
		RippleField Gw;
		Gw.Init(48, 0.25);
		Gw.AddDisturbance(Gw.CentreX(), Gw.CentreY(), 0.5, 0.3);
		float GentleFoam = 0.0f;
		for (int I = 0; I < 120; ++I)
		{
			Gw.StepOnce(Gw.StepSeconds);
			for (int J = 0; J < Gw.N; ++J)
			{
				for (int K = 0; K < Gw.N; ++K)
				{
					GentleFoam = std::fmax(GentleFoam, Gw.FoamAtCell(K, J));
				}
			}
		}
		R.True("A wader's gentle rings leave no foam", GentleFoam < 0.001f);

		// A wader (the player's capsule: push radius 0.3 m, froth strip 0.45 of that, rate scaled to
		// keep foam per metre) leaves a visible trail: sparse at a walk, white at a sprint, and it
		// stays a narrow strip, not a sheet. Below ~0.1 the material's froth shows nothing.
		R.Near("Standing in water makes no foam", WakeFoamPerSecond(0.5), 0.0);
		auto WadeTrail = [](double Speed, float& TrailPeak, int& Foamy, int& N2)
		{
			RippleField Wk;
			Wk.Init(96, 0.25);
			const double Radius = 0.3, FoamR = Radius * WakeFoamWidthDefault;
			for (int I = 0; I < 180; ++I)
			{
				const double WadeX = Wk.CentreX() - 0.5 * Speed * 3.0 + Speed * I / 60.0;
				Wk.AddDisturbance(WadeX, Wk.CentreY(), Radius, 0.0, WakeFoamPerSecond(Speed) / 60.0 * (Radius / FoamR), FoamR);
				Wk.StepOnce(Wk.StepSeconds);
			}
			TrailPeak = 0.0f;
			Foamy = 0;
			for (float Fv : Wk.FoamValues())
			{
				TrailPeak = std::fmax(TrailPeak, Fv);
				Foamy += Fv > 0.1f ? 1 : 0;
			}
			N2 = Wk.N * Wk.N;
		};
		float WalkPeak = 0.0f, SprintPeak = 0.0f;
		int WalkFoamy = 0, SprintFoamy = 0, Cells = 1;
		WadeTrail(1.5, WalkPeak, WalkFoamy, Cells);   // wading walk at the knee (Kanpeki: 1.50 m/s)
		WadeTrail(2.6, SprintPeak, SprintFoamy, Cells); // wading sprint (Kanpeki: 2.47-2.66 m/s)
		R.True("A walking wader leaves light flecks (0.06-0.25)", WalkPeak > 0.06f && WalkPeak < 0.25f);
		R.True("A sprinting wader leaves a white trail (0.35-0.9)", SprintPeak > 0.35f && SprintPeak < 0.9f);
		R.True("A walk leaves clearly less foam than a sprint (< 40 %)", WalkPeak < 0.4f * SprintPeak);
		R.True("Wake foam is a narrow trail, not a sheet (< 2 % of the field)", SprintFoamy > 0 && SprintFoamy < Cells / 50);
		// It lingers: after 3 s on its own the sprint trail still has froth to show (> 0.1).
		R.True("Wake froth lingers a few seconds", SprintPeak * std::exp(-RippleField().FoamDecay * 3.0) > 0.1);

		// A narrower foam radius keeps the push (the rings) and pulls the froth in toward the track.
		RippleField Fw, Fn;
		Fw.Init(48, 0.25);
		Fn.Init(48, 0.25);
		Fw.AddDisturbance(Fw.CentreX(), Fw.CentreY(), 0.6, 0.02, 0.5);
		Fn.AddDisturbance(Fn.CentreX(), Fn.CentreY(), 0.6, 0.02, 0.5, 0.25);
		R.Near("A narrow foam radius leaves the push alone", std::fabs(Fn.HeightAtCell(27, 24) - Fw.HeightAtCell(27, 24)), 1e-7);
		R.True("A narrow foam radius keeps the froth near the track", Fn.FoamAtCell(27, 24) < 0.25f * Fw.FoamAtCell(27, 24) && Fn.FoamAtCell(24, 24) > 0.25f);
		R.True("Foam diagnostics see the froth", Fw.FoamCoverage(0.1f) > 0.0 && Fw.FoamCoverage(0.1f) < 0.05);
		R.True("A flat field has no slope", RippleField().MaxSlope() == 0.0);

		// Fixed-step accumulator: frame rate does not change the result.
		RippleField A1, A2;
		A1.Init(48, 0.25);
		A2.Init(48, 0.25);
		A1.AddDisturbance(A1.CentreX(), A1.CentreY(), 0.5, 0.1);
		A2.AddDisturbance(A2.CentreX(), A2.CentreY(), 0.5, 0.1);
		for (int I = 0; I < 60; ++I)
		{
			A1.Step(1.0 / 60.0);
		}
		for (int I = 0; I < 30; ++I)
		{
			A2.Step(1.0 / 30.0);
		}
		R.Near("Ripples are identical at 30 and 60 fps", std::fabs(A1.HeightAtCell(30, 24) - A2.HeightAtCell(30, 24)), 1e-6);
	}

	// --- Spray --------------------------------------------------------------------------------

	inline void Spray(Reporter& R)
	{
		const SplashPlan Small = PlanSplash(1.0, 0.3);
		const SplashPlan Body = PlanSplash(9.0, 0.8);
		const SplashPlan Crash = PlanSplash(60.0, 12.0);
		R.True("Splashes grow with impact energy", Small.Energy01 < Body.Energy01 && Body.Energy01 < Crash.Energy01);
		R.True("A crashing aircraft is a full-size splash", Crash.Energy01 > 0.95);
		R.True("A slow wade makes no splash", PlanSplash(0.2, 0.5).Droplets == 0);
		R.True("Droplet count respects the cap", Crash.Droplets <= 400);

		SprayPool Pool;
		Pool.Reserve(500);
		Pool.Seed(42);
		const int Made = Pool.Spawn(DVec3{0, 0, 0}, DVec3{0, 0, 1}, Body);
		R.True("A body splash spawns its droplets", Made == Body.Droplets);
		std::vector<DropletImpact> Impacts;
		double MaxHeight = 0.0;
		for (int I = 0; I < 400 && Pool.Num() > 0; ++I)
		{
			Pool.Step(1.0 / 60.0, DVec3{0, 0, -9.81}, [](const DVec3& P) { return P.Z; }, Impacts);
			for (const Droplet& D : Pool.Droplets())
			{
				MaxHeight = std::fmax(MaxHeight, D.Position.Z);
			}
		}
		R.True("Every droplet comes back down or ages out", Pool.Num() == 0);
		R.True("Most droplets fall back into the water (re-disturb it)", Impacts.size() > static_cast<size_t>(Made) / 2);
		R.True("Spray rises no higher than its launch speed allows (v^2 / 2g)", MaxHeight <= Body.JetSpeed * Body.JetSpeed / (2 * 9.81) + 0.05);

		SprayPool P1, P2;
		P1.Seed(7);
		P2.Seed(7);
		P1.Spawn(DVec3{1, 2, 3}, DVec3{0, 0, 1}, Body);
		P2.Spawn(DVec3{1, 2, 3}, DVec3{0, 0, 1}, Body);
		R.Near("Spray is deterministic per seed", (P1.Droplets()[5].Velocity - P2.Droplets()[5].Velocity).Length(), 0.0);
	}

	inline void Meniscus(Reporter& R)
	{
		const MeniscusParams P;
		// A floating head riding the waterline: +-8 cm waves at 0.4 Hz around +2 cm.
		MeniscusState S, Old;
		int Flips = 0, OldFlips = 0;
		bool Was = false, OldWas = false;
		double MinClear = 1.0;
		for (int i = 0; i < 60 * 30; ++i)
		{
			const double T = i / 60.0;
			const double Head = 0.02 + 0.08 * std::sin(2.0 * Pi * 0.4 * T);
			const double Shift = MeniscusLensShift(S, Head, 1.0 / 60.0, P, true);
			MeniscusLensShift(Old, Head, 1.0 / 60.0, P, false);
			if (i > 0 && S.bUnder != Was) { ++Flips; }
			if (i > 0 && Old.bUnder != OldWas) { ++OldFlips; }
			Was = S.bUnder;
			OldWas = Old.bUnder;
			MinClear = std::fmin(MinClear, std::fabs(Head - Shift));
		}
		R.True("The old nearest-side rule flips with every wave while floating", OldFlips >= 20);
		R.True("With hysteresis a floating head keeps the lens on one side", Flips == 0);
		R.True("The lens stays the band's width clear of the surface", MinClear >= P.Band - 1e-9);

		// A dive: the head goes down at 1 m/s; the lens must follow within the dive depth.
		MeniscusState D;
		MeniscusLensShift(D, -0.3, 1.0 / 60.0, P);
		double DownAt = -1.0;
		for (int i = 0; i < 60; ++i)
		{
			const double Head = -0.3 + i / 60.0;
			MeniscusLensShift(D, Head, 1.0 / 60.0, P);
			if (D.bUnder && DownAt < 0.0) { DownAt = Head; }
		}
		R.True("A dive (1 m/s down) takes the lens under within 15 cm", DownAt > 0.0 && DownAt <= 0.15);
		// Sinking slowly to 12 cm: under once the mean depth passes SettleDepth (about a second).
		MeniscusState K;
		MeniscusLensShift(K, -0.1, 1.0 / 60.0, P);
		double Time = 0.0;
		while (!K.bUnder && Time < 8.0)
		{
			Time += 1.0 / 60.0;
			MeniscusLensShift(K, std::fmin(0.12, -0.1 + 0.1 * Time), 1.0 / 60.0, P); // sinks at 10 cm/s
		}
		// The head reaches 12 cm at 2.2 s; the mean follows a few seconds behind.
		R.True("A head sinking slowly to 12 cm takes the lens under a few seconds after", K.bUnder && Time > 2.2 && Time < 7.0);
		// Rougher water past a floating head (+-15 cm at 0.3 Hz): still one side.
		MeniscusState Rough;
		int RoughFlips = 0;
		bool RoughWas = false;
		for (int i = 0; i < 60 * 30; ++i)
		{
			MeniscusLensShift(Rough, 0.03 + 0.15 * std::sin(2.0 * Pi * 0.3 * i / 60.0), 1.0 / 60.0, P);
			if (i > 0 && Rough.bUnder != RoughWas) { ++RoughFlips; }
			RoughWas = Rough.bUnder;
		}
		R.True("Rougher water past a floating head keeps the lens on one side", RoughFlips == 0);
		// Surfacing: back above as soon as the head clears the water.
		MeniscusLensShift(K, -0.03, 1.0 / 60.0, P);
		R.True("Surfacing brings the lens up as soon as the head is out", !K.bUnder);
		R.Near("Deep under, the lens is not moved", MeniscusLensShift(K, 2.0, 1.0 / 60.0, P), 0.0);
	}

	inline void RunAll(Reporter& R)
	{
		Waves(R);
		OpticsAndPressure(R);
		Capsule(R);
		Diver(R);
		SwimMode(R);
		Ripples(R);
		Spray(R);
		Meniscus(R);
	}
} // namespace AV::Tests::Water
