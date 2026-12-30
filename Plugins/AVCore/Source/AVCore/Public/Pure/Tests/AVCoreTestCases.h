// Copyright AetherVoxel. All rights reserved.
//
// AVCoreTestCases.h — the M0 precision, handoff, clock and determinism test cases.
//
// Written once, run by two harnesses:
//   * Tools/CoreMathTests (plain C++, runs in CI without Unreal)
//   * AetherVoxel.Core.* automation tests inside the editor (Private/Tests)
// Each case reports through a tiny Reporter so neither harness's framework leaks in here.

#pragma once

#include "../AVMath.h"
#include "../AVCoordinates.h"
#include "../AVFrames.h"
#include "../AVChunkColumn.h"
#include "../AVClock.h"
#include "../AVEnvironmentModel.h"
#include "../AVDensity.h"
#include "../AVHash.h"
#include "../AVSolar.h"
#include "../AVGeographic.h"
#include "../AVGasGiantAtmosphere.h"
#include "../AVGasGiantLook.h"
#include "../AVGasGiantDepth.h"
#include "../AVQualityPreset.h"
#include "../AVStartHold.h"

#include <cmath>
#include <cstdint>

namespace AV::Tests
{
	struct Reporter
	{
		virtual ~Reporter() = default;
		/** Value must be <= Tolerance (use for absolute errors). */
		virtual void Near(const char* Name, double Error, double Tolerance) = 0;
		virtual void True(const char* Name, bool bCondition) = 0;
	};

	inline double Dist(const DVec3& A, const DVec3& B) { return (A - B).Length(); }

	// --- Precision ------------------------------------------------------------------------

	/** 1 mm steps accumulated far from the universe root must survive exactly enough. */
	inline void UniverseAccumulation(Reporter& R)
	{
		const double Distances[] = {1.0e9, 1.0e12, 1.0e15, 1.0e18};
		for (double D : Distances)
		{
			UniversePos Start = UniversePos::FromMetres({D, -D * 0.5, D * 0.25});
			UniversePos P = Start;
			for (int I = 0; I < 1000; ++I)
			{
				P += DVec3{0.001, 0.0, 0.0};
			}
			const DVec3 Delta = P.Minus(Start);
			// 1000 additions at sector-local magnitude <= 5.5e11 m: worst case ~1000 * 6e-5 m.
			R.Near("Universe: 1000 x 1 mm steps far from root", std::fabs(Delta.X - 1.0), 0.07);
			R.Near("Universe: no drift on untouched axes", std::fabs(Delta.Y) + std::fabs(Delta.Z), 0.0);
		}
	}

	inline void UniverseNormalizeInvariant(Reporter& R)
	{
		UniversePos P = UniversePos::FromMetres({UniverseSectorSize * 3.75, -UniverseSectorSize * 2.25, 12.5});
		const bool bInRange =
			P.Offset.X >= -UniverseSectorHalf && P.Offset.X < UniverseSectorHalf &&
			P.Offset.Y >= -UniverseSectorHalf && P.Offset.Y < UniverseSectorHalf;
		R.True("Universe: offsets normalised into sector", bInRange);
		R.True("Universe: sector index correct (X)", P.SX == 4);
		R.True("Universe: sector index correct (Y)", P.SY == -2);
		const DVec3 Back = P.Minus(UniversePos{});
		R.Near("Universe: round trip to metres", Dist(Back, {UniverseSectorSize * 3.75, -UniverseSectorSize * 2.25, 12.5}), 1e-3);
	}

	/** Frame-local motion at planet scale: millimetre moves at the surface of a 500 km+ world. */
	inline void FrameLocalSurfacePrecision(Reporter& R)
	{
		const double Radii[] = {5.0e5, 2.0e6, 6.4e6};
		for (double Radius : Radii)
		{
			const DVec3 P{Radius * 0.6, Radius * 0.48, Radius * 0.64};
			const DVec3 Q = P + DVec3{0.001, 0.0005, -0.0002};
			R.Near("Frame-local: 1 mm displacement at surface", std::fabs((Q - P).Length() - DVec3{0.001, 0.0005, -0.0002}.Length()), 1e-8);
		}
	}

	/** Camera-relative narrowing keeps sub-mm accuracy; naive float world coords do not. */
	inline void RenderTierPrecision(Reporter& R)
	{
		const DVec3 Camera{1.0e9, -3.0e8, 2.5e8};
		const DVec3 Object = Camera + DVec3{10.0, 0.25, -3.0};
		const FVec3f Rel = ToRenderRelative(Object, Camera);
		const double Err = Dist({Rel.X, Rel.Y, Rel.Z}, {10.0, 0.25, -3.0});
		R.Near("Render: camera-relative float error at 1e9 m", Err, 1e-5);

		const float NaiveObjX = static_cast<float>(Object.X);
		const float NaiveCamX = static_cast<float>(Camera.X);
		R.True("Render: naive float world coords lose the 10 m offset (sanity)", std::fabs((NaiveObjX - NaiveCamX) - 10.0f) > 1.0f);
	}

	/** Rebasing changes engine coordinates, never frame-local truth. */
	inline void RebaseInvariance(Reporter& R)
	{
		RebaseState State;
		const DVec3 FrameTruth{512345.678901, -20481.25, 3.0e5};
		DVec3 Engine = State.FrameToEngine(FrameTruth);
		R.True("Rebase: no shift inside threshold", ComputeRebaseShift({100.0, 0.0, 0.0}, 20000.0, 1024.0).LengthSquared() == 0.0);
		const DVec3 Shift = ComputeRebaseShift(Engine, 20000.0, 1024.0);
		R.True("Rebase: shift computed beyond threshold", Shift.LengthSquared() > 0.0);
		ApplyRebase(State, Shift);
		Engine -= Shift;
		R.Near("Rebase: frame-local position invariant", Dist(State.EngineToFrame(Engine), FrameTruth), 1e-9);
		R.True("Rebase: focus brought back near origin", Engine.Length() < 1024.0);
	}

	// --- Frames and handoff ---------------------------------------------------------------

	struct TestSystem
	{
		// A 500 km home planet at the system origin's orbit, a 150 km moon orbiting it at
		// 30,000 km. Spins and tilt are deliberately non-trivial.
		CircularOrbit PlanetOrbit{{0, 0, 0}, 1.496e11, 365.25 * 86400.0, 0.3};
		BodySpin PlanetSpin{6.0 * 3600.0, 0.1, DQuat::FromAxisAngle({1, 0, 0}, 0.41)};
		BodySpin MoonSpin{3.0 * 86400.0, 1.2, DQuat::FromAxisAngle({0, 1, 0}, 0.05)};
		double MoonDistance = 3.0e7;
		double MoonPeriod = 3.0 * 86400.0;

		FrameState Planet(double T) const { return MakeBodyFrame(PlanetOrbit.At(T), PlanetSpin, T); }
		FrameState Moon(double T) const
		{
			CircularOrbit MoonOrbit{PlanetOrbit.At(T).Position, MoonDistance, MoonPeriod, 2.0};
			KinematicState O = MoonOrbit.At(T);
			O.Velocity += PlanetOrbit.At(T).Velocity;
			return MakeBodyFrame(O, MoonSpin, T);
		}
	};

	inline void SurfacePointSystemSpeed(Reporter& R)
	{
		TestSystem S;
		const double T = 12345.0;
		const FrameState P = S.Planet(T);
		const double Radius = 5.0e5;
		const KinematicState Equator{{Radius, 0, 0}, {0, 0, 0}};
		const KinematicState Sys = P.ToParent(Equator);
		const double Expected = TwoPi / S.PlanetSpin.RotationPeriod * Radius;
		const double Measured = (Sys.Velocity - P.Velocity).Length();
		R.Near("Frames: point at rest on equator moves at w*R in system frame", std::fabs(Measured - Expected), 1e-9);
	}

	inline void HandoffRoundTrip(Reporter& R)
	{
		TestSystem S;
		const double Times[] = {0.0, 3600.0, 86400.0 * 17.3, 86400.0 * 365.0 * 3.0};
		for (double T : Times)
		{
			const FrameState P = S.Planet(T);
			const FrameState M = S.Moon(T);
			// A ship 28,000 km from the planet, heading for the moon at 2.4 km/s (planet frame).
			const KinematicState Ship{{2.8e7, 1.1e6, -3.0e5}, {2400.0, 150.0, -20.0}};
			const KinematicState InMoon = TransferState(Ship, P, M);
			const KinematicState Back = TransferState(InMoon, M, P);
			R.Near("Handoff: planet->moon->planet position error (m)", Dist(Back.Position, Ship.Position), 1e-4);
			R.Near("Handoff: planet->moon->planet velocity error (m/s)", Dist(Back.Velocity, Ship.Velocity), 1e-6);

			// Physical check: the separation is frame-independent.
			const DVec3 MoonCentreInPlanet = P.FromParent({M.Origin, M.Velocity}).Position;
			const double DistFromMoonA = Dist(Ship.Position, MoonCentreInPlanet);
			const double DistFromMoonB = InMoon.Position.Length();
			R.Near("Handoff: distance to moon centre agrees in both frames (m)", std::fabs(DistFromMoonA - DistFromMoonB), 1e-4);
		}
	}

	inline void SubFrameInterior(Reporter& R)
	{
		// Ship interior frame parented to a planet frame: a crew member standing still inside a
		// banking, climbing ship must inherit ship velocity plus w x r, and convert back exactly.
		FrameState ShipFrame;
		ShipFrame.Origin = {5.01e5, 200.0, -30.0};
		ShipFrame.Velocity = {0.0, 250.0, 15.0};
		ShipFrame.Orientation = DQuat::FromAxisAngle({0.2, 1.0, 0.1}, 0.7);
		ShipFrame.AngularVelocity = {0.0, 0.0, 0.3};
		const KinematicState Crew{{3.0, -1.5, 0.9}, {0.0, 0.0, 0.0}};
		const KinematicState InPlanet = ShipFrame.ToParent(Crew);
		const DVec3 Expected = ShipFrame.Velocity + Cross(ShipFrame.AngularVelocity, ShipFrame.Orientation.Rotate(Crew.Position));
		R.Near("Sub-frame: crew velocity = ship velocity + w x r", Dist(InPlanet.Velocity, Expected), 1e-9);
		const KinematicState Back = ShipFrame.FromParent(InPlanet);
		R.Near("Sub-frame: round trip", Dist(Back.Position, Crew.Position) + Dist(Back.Velocity, Crew.Velocity), 1e-9);
	}

	inline void SphereOfInfluence(Reporter& R)
	{
		// Earth/Moon sanity: Moon SOI ~ 66,100 km.
		const double Soi = SphereOfInfluenceRadius(3.844e8, 7.342e22, 5.972e24);
		R.Near("SOI: Laplace radius of the Moon (km)", std::fabs(Soi / 1000.0 - 66183.0), 500.0);

		// Designed-gravity helpers: Earth's g and radius give Earth's mass; Moon period ~27.3 d.
		const double EarthMass = MassFromSurfaceGravity(9.81, 6.371e6);
		R.Near("Bodies: mass from surface gravity (relative)", std::fabs(EarthMass / 5.972e24 - 1.0), 0.01);
		R.Near("Bodies: circular period of the Moon (days)", std::fabs(CircularOrbitPeriod(3.844e8, 5.972e24) / 86400.0 - 27.4), 0.2);
	}

	// --- Clock ----------------------------------------------------------------------------

	inline void ClockFixedStep(Reporter& R)
	{
		UniversalClock Clock(0.0, 1.0 / 120.0);
		uint64_t Seed = 42;
		double Real = 0.0;
		int64_t Steps = 0;
		for (int I = 0; I < 10000; ++I)
		{
			Seed = Mix64(Seed);
			const double Dt = 0.004 + HashToUnit(Seed) * 0.03; // 4..34 ms frames
			Real += Dt;
			Steps += Clock.Advance(Dt);
		}
		R.Near("Clock: time tracks real time at warp 1 (s)", std::fabs(Clock.GetTime() - Real), 1e-6);
		R.Near("Clock: substeps match elapsed time within one step", std::fabs(static_cast<double>(Steps) * Clock.GetFixedStep() - Real), Clock.GetFixedStep());

		Clock.SetWarp(1000.0);
		const double Before = Clock.GetTime();
		Clock.Advance(0.016);
		R.Near("Clock: warp scales time", std::fabs((Clock.GetTime() - Before) - 16.0), 1e-9);

		const double Stalled = Clock.GetTime();
		Clock.SetWarp(1.0);
		Clock.Advance(5.0); // 5 s hitch
		R.Near("Clock: hitch clamped to MaxRealDelta", std::fabs((Clock.GetTime() - Stalled) - UniversalClock::MaxRealDelta), 1e-12);

		const double Held = Clock.GetTime();
		Clock.ForceWarp(60.0);
		Clock.SetWarp(1.0); // flight asks for its own warp every frame
		Clock.Advance(0.1);
		R.Near("Clock: a forced warp outlasts SetWarp", std::fabs((Clock.GetTime() - Held) - 6.0), 1e-9);
		Clock.ForceWarp(-1.0);
		R.Near("Clock: letting go returns to the last SetWarp", std::fabs(Clock.GetWarp() - 1.0), 1e-12);
	}

	// --- Environment and density stubs ---------------------------------------------------

	inline void EnvironmentModel(Reporter& R)
	{
		BodyEnvironmentModel E;
		const DVec3 Surface{E.Radius, 0, 0};
		R.Near("Env: surface gravity", std::fabs(E.Gravity(Surface).Length() - E.SurfaceGravity), 1e-12);
		R.True("Env: gravity points to centre", E.Gravity(Surface).X < 0.0);
		R.Near("Env: inverse square at 2R", std::fabs(E.Gravity(Surface * 2.0).Length() - E.SurfaceGravity / 4.0), 1e-12);
		R.Near("Env: density falls by 1/e per scale height", std::fabs(E.AirDensity({E.Radius + E.ScaleHeight, 0, 0}) - E.SeaLevelDensity / std::exp(1.0)), 1e-12);
		BodyEnvironmentModel Airless;
		Airless.SeaLevelDensity = 0.0;
		R.True("Env: airless body has no air", Airless.AirDensity(Surface) == 0.0 && Airless.Pressure(Surface) == 0.0);
	}

	inline void DensityStubAndDeterminism(Reporter& R)
	{
		SphereDensityModel M;
		R.True("Density: inside is solid", M.Sample(1, {M.Radius - 10.0, 0, 0}, 0).Distance < 0.0f);
		R.True("Density: outside is air", M.Sample(1, {0, M.Radius + 10.0, 0}, 0).Distance > 0.0f);
		R.Near("Density: surface distance ~0", std::fabs(M.Sample(1, {0, 0, M.Radius}, 0).Distance), 0.05);

		SphereDensityModel Bumpy;
		Bumpy.BumpAmplitude = 3.0;
		const DVec3 P{Bumpy.Radius * 0.6, Bumpy.Radius * 0.8, 12.0};
		const float A = Bumpy.Sample(1234, P, 0).Distance;
		const float B = Bumpy.Sample(1234, P, 0).Distance;
		const float C = Bumpy.Sample(9999, P, 0).Distance;
		R.True("Determinism: same seed, same sample", A == B);
		R.True("Determinism: different seed, different sample", A != C);

		// Golden values pin the hash so an accidental change to generation is caught.
		R.True("Determinism: Mix64 golden", Mix64(0) == 0xE220A8397B1DCDAFull);
		R.True("Determinism: HashLattice golden", HashLattice(1234, -5, 7, 1ll << 40) == 0xCD4E0E77B7A593FFull);
	}

	/** Day/night from the frames alone: hour angle, elevation, solar day, time-to-hour. */
	inline void SolarTime(Reporter& R)
	{
		const double R0 = 5.0e5;
		const double Period = 12.0 * 3600.0;
		const double AU = 1.495978707e11;
		const BodySpin Spin{Period, 0.0, DQuat::Identity()};
		const DVec3 P{R0, 0.0, 0.0};

		// Light steps (AV.Sky.SunStepDeg 0.06, sun 0.5 degrees wide): an eighth of the shadow edge's blur at any sun height.
		{
			const double Deg = Pi / 180.0;
			double Least = 1.0, Most = 0.0;
			for (double E = 5.0; E <= 85.0; E += 0.5)
			{
				const double J = Solar::ShadowJumpPerBlur(E * Deg, 0.06 * Deg, 0.5 * Deg);
				Least = std::fmin(Least, J);
				Most = std::fmax(Most, J);
			}
			R.True("Solar: a light step moves shadow edges by an eighth of their blur, morning to noon", Least > 0.11 && Most < 0.13);
		}

		// Body parked at +X (no orbit motion): the point facing +X faces away from the star.
		{
			const KinematicState Parked{{AU, 0.0, 0.0}, {}};
			const FrameState F0 = MakeBodyFrame(Parked, Spin, 0.0);
			const DVec3 S0 = Solar::StarDirectionLocal(F0, P);
			R.Near("Solar: midnight elevation -90 deg", std::fabs(Solar::Elevation(P, S0) + Pi / 2.0), 1e-6);
			const double H0 = Solar::LocalSolarHours(P, S0);
			R.Near("Solar: midnight is 0h", std::fmin(H0, 24.0 - H0), 1e-6);

			const FrameState F1 = MakeBodyFrame(Parked, Spin, Period / 4.0);
			const DVec3 S1 = Solar::StarDirectionLocal(F1, P);
			// Parallax: the point is R0 off the body centre, so the star is R0/AU (3e-6 rad) off the ideal.
			R.Near("Solar: quarter turn later is sunrise (6h)", std::fabs(Solar::LocalSolarHours(P, S1) - 6.0), 1e-4);
			R.Near("Solar: sunrise on the horizon", std::fabs(Solar::Elevation(P, S1)), 1e-5);

			const FrameState F2 = MakeBodyFrame(Parked, Spin, Period / 2.0);
			const DVec3 S2 = Solar::StarDirectionLocal(F2, P);
			R.Near("Solar: noon overhead at the equator", std::fabs(Solar::Elevation(P, S2) - Pi / 2.0), 1e-6);
			R.Near("Solar: noon is 12h", std::fabs(Solar::LocalSolarHours(P, S2) - 12.0), 1e-6);

			// Latitude must not skew the hour: a 50 deg N point at the same longitude.
			const double Lat = 50.0 * Pi / 180.0;
			const DVec3 PN{R0 * std::cos(Lat), 0.0, R0 * std::sin(Lat)};
			R.Near("Solar: hour independent of latitude", std::fabs(Solar::LocalSolarHours(PN, S1) - 6.0), 1e-4);
			R.Near("Solar: noon elevation at 50N is 40 deg", std::fabs(Solar::Elevation(PN, S2) - (Pi / 2.0 - Lat)), 1e-6);
		}

		// Orbiting body: the solar day is longer than the sidereal day by the orbital motion.
		{
			const double StarMass = 1.989e30;
			const CircularOrbit Orbit{{0, 0, 0}, AU, CircularOrbitPeriod(AU, StarMass), 0.0};
			const FrameState F = MakeBodyFrame(Orbit.At(1000.0), Spin, 1000.0);
			const double Day = Solar::SolarDaySeconds(F);
			const double Expected = 1.0 / (1.0 / Period - 1.0 / Orbit.Period);
			R.Near("Solar: solar day from spin and orbit (s)", std::fabs(Day - Expected), 1e-3);

			const double T0 = 5000.0;
			const FrameState A = MakeBodyFrame(Orbit.At(T0), Spin, T0);
			const double H = Solar::LocalSolarHours(P, Solar::StarDirectionLocal(A, P));
			const double Wait = Solar::SecondsUntilLocalTime(H, 15.25, Day);
			const FrameState B = MakeBodyFrame(Orbit.At(T0 + Wait), Spin, T0 + Wait);
			const double HB = Solar::LocalSolarHours(P, Solar::StarDirectionLocal(B, P));
			R.Near("Solar: SecondsUntilLocalTime lands on the hour (h)", std::fabs(HB - 15.25), 1e-4);
			R.True("Solar: wait is under one solar day", Wait >= 0.0 && Wait < Day);
		}

		R.Near("Solar: full phase", std::fabs(Solar::IlluminatedFraction({1, 0, 0}, {1, 0, 0}) - 1.0), 1e-12);
		R.Near("Solar: new phase", std::fabs(Solar::IlluminatedFraction({1, 0, 0}, {-1, 0, 0})), 1e-12);
		R.Near("Solar: daylight 1 at +10 deg", std::fabs(Solar::DaylightFactor(10.0 * Pi / 180.0) - 1.0), 1e-12);
		R.Near("Solar: daylight 0 at -10 deg", Solar::DaylightFactor(-10.0 * Pi / 180.0), 1e-12);
	}


	// --- Gas giant deep atmosphere --------------------------------------------------------

	/** The CloudGiant's environment (AVPlanetGen preset values), deep atmosphere on. */
	inline BodyEnvironmentModel MakeCloudGiantEnvironment()
	{
		BodyEnvironmentModel E;
		E.Radius = 2400000.0;
		E.SurfaceGravity = 11.0;
		E.SeaLevelDensity = 1.6;
		E.ScaleHeight = 27000.0;
		E.SeaLevelPressure = 160000.0;
		E.SeaLevelTemperature = 165.0;
		E.HeatCapacityRatio = 1.4;
		E.bDeepAtmosphere = true;
		return E;
	}

	inline void GasGiantDeepAtmosphere(Reporter& R)
	{
		const BodyEnvironmentModel E = MakeCloudGiantEnvironment();
		auto At = [&E](double Depth) { return DVec3{0.0, E.Radius - Depth, 0.0}; };
		const double Rs = E.SpecificGasConstant();

		// Continuity at the datum, from above and below.
		const DVec3 Above = At(-0.01), Below = At(0.01);
		R.Near("GasGiant: pressure continuous at the datum (Pa)", std::fabs(E.Pressure(Above) - E.Pressure(Below)), 1.0);
		R.Near("GasGiant: density continuous at the datum", std::fabs(E.AirDensity(Above) - E.AirDensity(Below)), 1e-5);
		R.Near("GasGiant: temperature continuous at the datum (K)", std::fabs(E.Temperature(Above) - E.Temperature(Below)), 1e-3);
		R.Near("GasGiant: cold deck stays isothermal aloft (not warmed to the tropopause)", std::fabs(E.Temperature(At(-5000.0)) - 165.0), 1e-9);

		// Hydrostatic balance dP/dd = rho g0: integrate with RK4 and compare with the closed form.
		double P = E.SeaLevelPressure;
		const double Step = 50.0;
		auto Rho = [&E, Rs](double Pressure)
		{
			// Along the adiabat: T = T0 (P/P0)^((g-1)/g), rho = P / (R T).
			const double T = E.SeaLevelTemperature * std::pow(Pressure / E.SeaLevelPressure, (E.HeatCapacityRatio - 1.0) / E.HeatCapacityRatio);
			return Pressure / (Rs * T);
		};
		for (double D = 0.0; D < 60000.0 - 1e-9; D += Step)
		{
			const double K1 = Rho(P) * E.SurfaceGravity;
			const double K2 = Rho(P + 0.5 * Step * K1) * E.SurfaceGravity;
			const double K3 = Rho(P + 0.5 * Step * K2) * E.SurfaceGravity;
			const double K4 = Rho(P + Step * K3) * E.SurfaceGravity;
			P += Step * (K1 + 2.0 * K2 + 2.0 * K3 + K4) / 6.0;
		}
		R.Near("GasGiant: polytrope is hydrostatic (RK4 to 60 km, relative)", std::fabs(P / E.Pressure(At(60000.0)) - 1.0), 1e-6);
		const DVec3 Deep = At(45000.0);
		R.Near("GasGiant: ideal gas P = rho R T at 45 km (relative)", std::fabs(E.Pressure(Deep) / (E.AirDensity(Deep) * Rs * E.Temperature(Deep)) - 1.0), 1e-12);

		// Where the layers are on the CloudGiant (documented depths).
		const double D20 = GasGiant::DepthOfPressure(E, 2.0e6), D200 = GasGiant::DepthOfPressure(E, 2.0e7);
		R.Near("GasGiant: 20 bar ~34 km down (km)", std::fabs(D20 / 1000.0 - 33.6), 1.0);
		R.Near("GasGiant: 200 bar ~94 km down (km)", std::fabs(D200 / 1000.0 - 94.0), 2.0);
		R.Near("GasGiant: DepthOfPressure inverts Pressure (Pa)", std::fabs(E.Pressure(At(D20)) - 2.0e6), 1.0);
		R.True("GasGiant: hotter, denser and higher pressure with depth",
			E.Temperature(At(30000.0)) > E.Temperature(At(10000.0)) && E.AirDensity(At(30000.0)) > E.AirDensity(At(10000.0)) && E.Pressure(At(30000.0)) > E.Pressure(At(10000.0)));

		BodyEnvironmentModel Rocky = E;
		Rocky.bDeepAtmosphere = false;
		R.True("GasGiant: a rocky body keeps sea-level air below its datum", Rocky.AirDensity(At(500.0)) == Rocky.SeaLevelDensity);

		// Layers in order with depth.
		const GasGiant::Params G;
		const double Depths[] = {-30000.0, -5000.0, 6000.0, 20000.0, 60000.0, 120000.0};
		const GasGiant::Layer Expect[] = {GasGiant::Layer::UpperHaze, GasGiant::Layer::AmmoniaDeck, GasGiant::Layer::Hydrosulfide,
			GasGiant::Layer::WaterClouds, GasGiant::Layer::DeepAtmosphere, GasGiant::Layer::Abyss};
		bool bLayers = true;
		for (int I = 0; I < 6; ++I)
		{
			const GasGiant::Sample S = GasGiant::Evaluate(G, E, At(Depths[I]), 0.0);
			bLayers = bLayers && S.LayerId == Expect[I];
		}
		R.True("GasGiant: layers haze > ammonia > hydrosulfide > water > deep > abyss with depth", bLayers);
	}

	inline void GasGiantWinds(Reporter& R)
	{
		const BodyEnvironmentModel E = MakeCloudGiantEnvironment();
		const GasGiant::Params G;
		auto Dir = [](double LatDeg) { const double L = LatDeg * Pi / 180.0; return DVec3{std::cos(L), 0.0, std::sin(L)}; };
		const DVec3 EqDeck = Dir(0.0) * E.Radius;
		const GasGiant::Sample Eq = GasGiant::Evaluate(G, E, EqDeck, 0.0);
		DVec3 Up, East, North;
		GasGiant::LocalAxes(EqDeck, Up, East, North);
		R.Near("GasGiant: equatorial jet is prograde at the jet speed (m/s)", std::fabs(Dot(Eq.MeanWind, East) - G.JetSpeed), 1e-6);
		R.Near("GasGiant: mean wind is horizontal", std::fabs(Dot(Eq.MeanWind, Up)), 1e-9);
		// Alternating belts: at 30 deg (cos 6 lat = -1) the jet runs retrograde.
		const DVec3 P30 = Dir(30.0) * E.Radius;
		GasGiant::LocalAxes(P30, Up, East, North);
		R.True("GasGiant: retrograde jet in the 30 deg belt", Dot(GasGiant::Evaluate(G, E, P30, 0.0).MeanWind, East) < -20.0);
		// Deeper is faster (to the water clouds), higher is slower.
		const double WaterDepth = GasGiant::DepthOfPressure(E, G.WaterCloudTop);
		const double Deep = Dot(GasGiant::Evaluate(G, E, Dir(0.0) * (E.Radius - WaterDepth - 5000.0), 0.0).MeanWind, DVec3{0, 1, 0});
		R.Near("GasGiant: jets 1.5x stronger below the water-cloud top (m/s)", std::fabs(Deep - 1.5 * G.JetSpeed), 1e-6);
		R.True("GasGiant: jets weaken above the cloud tops",
			std::fabs(Dot(GasGiant::Evaluate(G, E, Dir(0.0) * (E.Radius + 30000.0), 0.0).MeanWind, DVec3{0, 1, 0})) < 0.6 * G.JetSpeed);

		// Turbulence by layer: the water clouds are the roughest air, the deep layer calmer.
		auto Sigma = [&](double Depth) { return GasGiant::Evaluate(G, E, Dir(10.0) * (E.Radius - Depth), 0.0).GustSigma; };
		const double SAmmonia = Sigma(-3000.0), SWater = Sigma(24000.0), SDeep = Sigma(70000.0);
		R.True("GasGiant: water-cloud turbulence above the ammonia decks'", SWater > SAmmonia * 1.5);
		R.True("GasGiant: deep atmosphere calmer than the water clouds", SDeep < SWater * 0.6);

		// Convection and lightning live in the water clouds only.
		double MaxUp = 0.0, MaxRate = 0.0, OutsideRate = 0.0;
		for (int I = 0; I < 400; ++I)
		{
			const double Lat = -40.0 + 0.2 * I;
			const GasGiant::Sample W = GasGiant::Evaluate(G, E, Dir(Lat) * (E.Radius - 24000.0), 0.0);
			MaxUp = std::fmax(MaxUp, W.Updraft);
			MaxRate = std::fmax(MaxRate, W.LightningRate);
			OutsideRate = std::fmax(OutsideRate, GasGiant::Evaluate(G, E, Dir(Lat) * (E.Radius - 2000.0), 0.0).LightningRate
				+ GasGiant::Evaluate(G, E, Dir(Lat) * (E.Radius - 80000.0), 0.0).LightningRate);
		}
		R.True("GasGiant: storm updrafts of 10+ m/s in the water clouds", MaxUp > 10.0);
		R.True("GasGiant: lightning in the water clouds", MaxRate > 0.1);
		R.True("GasGiant: no lightning in the ammonia decks or the deep", OutsideRate == 0.0);

		// Continuous in space and time: a 120 Hz step at 150 m/s (1.25 m) through storm-strength gusts
		// changes the wind by under 1 m/s, and a ten times shorter step by a tenth of that (no steps).
		double MaxJump = 0.0;
		DVec3 Prev = GasGiant::WindAt(G, E, Dir(12.0) * (E.Radius - 20000.0), 100.0);
		for (int I = 1; I <= 2400; ++I)
		{
			const DVec3 P = Dir(12.0) * (E.Radius - 20000.0) + DVec3{0.0, 1.25 * I, 0.0};
			const DVec3 W = GasGiant::WindAt(G, E, P, 100.0 + I / 120.0);
			MaxJump = std::fmax(MaxJump, (W - Prev).Length());
			Prev = W;
		}
		R.Near("GasGiant: wind continuous along a 120 Hz flight path (m/s per step)", MaxJump, 1.0);
		double MaxFine = 0.0;
		Prev = GasGiant::WindAt(G, E, Dir(12.0) * (E.Radius - 20000.0), 100.0);
		for (int I = 1; I <= 24000; ++I)
		{
			const DVec3 P = Dir(12.0) * (E.Radius - 20000.0) + DVec3{0.0, 0.125 * I, 0.0};
			const DVec3 W = GasGiant::WindAt(G, E, P, 100.0 + I / 1200.0);
			MaxFine = std::fmax(MaxFine, (W - Prev).Length());
			Prev = W;
		}
		R.True("GasGiant: wind is Lipschitz (10x shorter step, ~10x smaller change)", MaxFine < 0.15 * MaxJump + 1e-6);
		const DVec3 A = GasGiant::WindAt(G, E, Dir(5.0) * (E.Radius - 15000.0), 42.0);
		const DVec3 B = GasGiant::WindAt(G, E, Dir(5.0) * (E.Radius - 15000.0), 42.0);
		R.True("GasGiant: wind is deterministic", A.X == B.X && A.Y == B.Y && A.Z == B.Z);
	}

	/** The look from orbit (Pure/AVGasGiantLook.h): map, storms, optics, hand-off. */
	inline void GasGiantLook(Reporter& R)
	{
		using namespace GasGiant;
		const Params G;
		const Look L = MakeLook(G, {}, 27000.0, 2414000.0);
		auto Dir = [](double LatDeg, double LonDeg)
		{
			const double La = LatDeg * Pi / 180.0, Lo = LonDeg * Pi / 180.0;
			return DVec3{std::cos(La) * std::cos(Lo), std::cos(La) * std::sin(Lo), std::sin(La)};
		};

		// Deterministic, and unique per body.
		const Look L2 = MakeLook(G, {}, 27000.0, 2414000.0);
		const AlbedoSample A1 = AlbedoAt(L, Dir(12.0, 40.0)), A2 = AlbedoAt(L2, Dir(12.0, 40.0));
		R.True("GasGiantLook: deterministic", A1.Albedo.R == A2.Albedo.R && A1.Albedo.G == A2.Albedo.G && A1.Height == A2.Height
			&& L.Vortices.size() == L2.Vortices.size());
		Params Other = G;
		Other.Seed = 0x5EEDull;
		const Look Lo = MakeLook(Other, {}, 27000.0, 2414000.0);
		R.True("GasGiantLook: another body gets other storms", std::fabs(Lo.Vortices[0].Lon - L.Vortices[0].Lon) > 1e-6);

		// One great oval, in a southern low-latitude zone edge; polar cyclones near both poles.
		int Great = 0, PolarN = 0, PolarS = 0;
		double GreatLat = 0.0, GreatLon = 0.0;
		for (const Vortex& V : L.Vortices)
		{
			if (V.Kind == VortexKind::GreatOval) { ++Great; GreatLat = V.Lat; GreatLon = V.Lon; }
			if (V.Kind == VortexKind::PolarCyclone) { (V.Lat > 1.3 ? PolarN : (V.Lat < -1.3 ? PolarS : Great)) += 1; }
		}
		R.True("GasGiantLook: exactly one great oval", Great == 1);
		R.True("GasGiantLook: great oval at 15-30 deg south", GreatLat < -15.0 * Pi / 180.0 && GreatLat > -30.0 * Pi / 180.0);
		R.True("GasGiantLook: polar cyclone clusters at both poles", PolarN >= 5 && PolarS >= 5);
		const Rgb Oval = AlbedoAt(L, Dir(GreatLat * 180.0 / Pi, GreatLon * 180.0 / Pi)).Albedo;
		R.True("GasGiantLook: the great oval is redder than its surroundings",
			Oval.R / Oval.B > 1.15 * (AlbedoAt(L, Dir(GreatLat * 180.0 / Pi, GreatLon * 180.0 / Pi + 90.0)).Albedo.R
				/ AlbedoAt(L, Dir(GreatLat * 180.0 / Pi, GreatLon * 180.0 / Pi + 90.0)).Albedo.B));

		// Belts and zones follow the jets: zone where the shear is anticyclonic (sign(lat) dU/dlat > 0).
		bool bSign = true;
		for (double LatDeg = 4.0; LatDeg < 60.0; LatDeg += 1.0)
		{
			for (double S : {1.0, -1.0})
			{
				const double Lat = S * LatDeg * Pi / 180.0;
				double DU = 0.0;
				ZonalShape(G, Lat, &DU);
				const double Anti = S * DU / (0.6 * G.JetBands);
				if (std::fabs(Anti) > 0.3 && std::fabs(Lat) > 0.12)
				{
					bSign = bSign && ((ZoneIndex(G, Lat) > 0.0) == (Anti > 0.0));
				}
			}
		}
		R.True("GasGiantLook: zones sit where the jets' shear is anticyclonic, belts where cyclonic", bSign);
		auto Transitions = [](const Params& P)
		{
			int N = 0;
			double Prev = ZoneIndex(P, -1.2);
			for (int I = 1; I <= 2400; ++I)
			{
				const double Z = ZoneIndex(P, -1.2 + 2.4 * I / 2400.0);
				N += (Z > 0.0) != (Prev > 0.0) ? 1 : 0;
				Prev = Z;
			}
			return N;
		};
		Params Many = G;
		Many.JetBands = 10;
		R.True("GasGiantLook: more jets, more bands", Transitions(Many) > Transitions(G));

		// Zones are brighter than belts on the map itself (not just the index), by about 2x.
		double ZoneLum = 0.0, BeltLum = 0.0, MinLum = 1.0, MaxLum = 0.0, Sum = 0.0;
		int Zn = 0, Bn = 0, Count = 0;
		for (double LatDeg = -54.0; LatDeg <= 54.0; LatDeg += 0.75)
		{
			const double Z = ZoneIndex(G, LatDeg * Pi / 180.0);
			for (double LonDeg = -180.0; LonDeg < 180.0; LonDeg += 7.5)
			{
				const double Lum = AlbedoAt(L, Dir(LatDeg, LonDeg)).Albedo.Luminance();
				MinLum = std::fmin(MinLum, Lum);
				MaxLum = std::fmax(MaxLum, Lum);
				Sum += Lum;
				++Count;
				if (Z > 0.6) { ZoneLum += Lum; ++Zn; }
				if (Z < -0.6) { BeltLum += Lum; ++Bn; }
			}
		}
		R.True("GasGiantLook: zones at least 1.4x brighter than belts", Zn > 0 && Bn > 0 && (ZoneLum / Zn) > 1.4 * (BeltLum / Bn));
		R.True("GasGiantLook: physical cloud-top albedos (0.05..0.9, mean 0.3..0.65)",
			MinLum > 0.05 && MaxLum < 0.9 && Sum / Count > 0.3 && Sum / Count < 0.65);

		// No seam at the map's longitude wrap; poles are continuous too.
		double Seam = 0.0, Interior = 0.0;
		for (double LatDeg = -85.0; LatDeg <= 85.0; LatDeg += 1.0)
		{
			const Rgb W = AlbedoAt(L, Dir(LatDeg, 179.99)).Albedo, E = AlbedoAt(L, Dir(LatDeg, -179.99)).Albedo;
			Seam = std::fmax(Seam, std::fabs(W.Luminance() - E.Luminance()));
			const Rgb A = AlbedoAt(L, Dir(LatDeg, 0.01)).Albedo, B = AlbedoAt(L, Dir(LatDeg, -0.01)).Albedo;
			Interior = std::fmax(Interior, std::fabs(A.Luminance() - B.Luminance()));
		}
		// The map has real detail at this 0.02 deg spacing: compare with the same step at 0 deg.
		R.True("GasGiantLook: no seam at 180 deg longitude (step no larger than across 0 deg)", Seam <= 1.5 * Interior + 0.005);
		double Pole = 0.0;
		const Rgb P0 = AlbedoAt(L, Dir(89.999, 0.0)).Albedo;
		for (double LonDeg = 0.0; LonDeg < 360.0; LonDeg += 30.0)
		{
			Pole = std::fmax(Pole, std::fabs(AlbedoAt(L, Dir(89.999, LonDeg)).Albedo.Luminance() - P0.Luminance()));
		}
		R.Near("GasGiantLook: continuous at the pole (albedo spread)", Pole, 0.03);

		// Baked map rows wrap: the first and last columns match like any neighbouring columns do.
		const int W = 256, H = 128;
		std::vector<uint8_t> Map(static_cast<size_t>(W) * H * 4);
		BakeRows(L, W, H, 0, H, Map.data());
		double WrapDiff = 0.0, NeighbourDiff = 0.0;
		for (int Y = 0; Y < H; ++Y)
		{
			const uint8_t* Row = Map.data() + static_cast<size_t>(Y) * W * 4;
			WrapDiff += std::fabs(double(Row[0]) - double(Row[(W - 1) * 4]));
			NeighbourDiff += std::fabs(double(Row[(W / 2) * 4]) - double(Row[(W / 2 - 1) * 4]));
		}
		R.True("GasGiantLook: baked map wraps in longitude like any interior column pair", WrapDiff <= 2.0 * NeighbourDiff + H);

		// Mip chain: a flat colour stays the same colour; 2x2 averages in linear light and wraps.
		std::vector<uint8_t> Flat(4 * 2 * 4, 0), Half(2 * 1 * 4);
		for (size_t I = 0; I < Flat.size(); I += 4) { Flat[I] = 200; Flat[I + 1] = 120; Flat[I + 2] = 40; Flat[I + 3] = 77; }
		DownsampleRgba8(Flat.data(), 4, 2, Half.data());
		R.True("GasGiantLook: mip of a flat colour is the same colour", Half[0] == 200 && Half[1] == 120 && Half[2] == 40 && Half[3] == 77);
		std::vector<uint8_t> Checker = {0, 0, 0, 0, 255, 255, 255, 255, 255, 255, 255, 255, 0, 0, 0, 0};
		uint8_t One[4];
		DownsampleRgba8(Checker.data(), 2, 2, One);
		R.True("GasGiantLook: mips average in linear light (black/white -> sRGB 188)", One[0] >= 186 && One[0] <= 189);

		// Optics. Night side and backside are black; limb darkening on the day side.
		const Optics& O = L.Haze;
		const Rgb Grey{0.5, 0.5, 0.5};
		const Rgb Night = DiscRadiance(O, Grey, -0.2, 0.8, 0.0);
		R.True("GasGiantLook: night side is dark", Night.R == 0.0 && Night.G == 0.0 && Night.B == 0.0);
		Optics Clear = O;
		Clear.Tau = {0.0, 0.0, 0.0};
		double Prev = 1e9;
		bool bDarkens = true;
		for (int I = 0; I <= 20; ++I)
		{
			const double Mu = 1.0 - 0.045 * I;               // zero phase: mu0 = mu, centre to limb
			const double Lr = DiscRadiance(Clear, Grey, Mu, Mu, 1.0).G;
			bDarkens = bDarkens && Lr < Prev;
			Prev = Lr;
		}
		R.True("GasGiantLook: Minnaert limb darkening at full phase", bDarkens);
		// The haze tints the limb with phase: at low phase its blue extinction reddens and dims the
		// edge (as in true-colour images of real giants); at high phase forward scattering makes the
		// limb glow brighter and bluer than the disc centre.
		const Rgb LowC = DiscRadiance(O, Grey, 0.5, 1.0, -0.9), LowL = DiscRadiance(O, Grey, 0.5, 0.03, -0.9);
		R.True("GasGiantLook: low phase: limb redder than the centre", LowL.B / LowL.R < 0.8 * (LowC.B / LowC.R));
		const Rgb HiC = DiscRadiance(O, Grey, 0.5, 1.0, 0.9), HiL = DiscRadiance(O, Grey, 0.5, 0.03, 0.9);
		R.True("GasGiantLook: high phase: limb glows brighter and bluer than the centre", HiL.G > 2.0 * HiC.G && HiL.B / HiL.R > HiC.B / HiC.R);
		// Directional-hemispherical reflectance of the brightest map albedo stays below 1.
		double Refl = 0.0;
		const int NMu = 400;
		for (int I = 0; I < NMu; ++I)
		{
			const double Mu = (I + 0.5) / NMu;
			Refl += DiscRadiance(O, Rgb{0.8, 0.8, 0.8}, 1.0, Mu, -Mu).G * Mu * TwoPi / NMu;
		}
		R.True("GasGiantLook: reflectance of an overhead-lit deck below 1 (energy)", Refl < 1.0 && Refl > 0.5);
		// Forward scattering: the crescent's haze glows more looking toward the sun.
		R.True("GasGiantLook: forward-scattering haze (crescent glow)",
			DiscRadiance(O, Grey, 0.2, 0.1, 0.9).B > 2.0 * DiscRadiance(O, Grey, 0.2, 0.1, -0.9).B);

		// Rim against space: of the same order as the limb glow at the edge, fading out above it,
		// dark where the tangent point is in the planet's shadow.
		const Rgb Edge = RimRadiance(O, O.DeckRadius * (1.0 + 1e-6), 1.0, 0.0);
		const Rgb LimbGlow = DiscRadiance(O, Rgb{0.0, 0.0, 0.0}, 0.5, 1e-3, 0.0);
		R.True("GasGiantLook: rim meets the limb glow (within 3x) at the edge",
			Edge.B > LimbGlow.B / 3.0 && Edge.B < LimbGlow.B * 3.0 && Edge.R > LimbGlow.R / 3.0 && Edge.R < LimbGlow.R * 3.0);
		bool bFalls = true;
		double PrevRim = 1e9;
		for (int I = 0; I <= 40; ++I)
		{
			const double Br = RimRadiance(O, O.DeckRadius + 5000.0 * I, 1.0, 0.0).B;
			bFalls = bFalls && Br < PrevRim;
			PrevRim = Br;
		}
		R.True("GasGiantLook: rim fades with height", bFalls);
		const double Top = RimTopHeight(O);
		R.True("GasGiantLook: rim top a few scale heights up (2..12 H)", Top > 2.0 * O.HazeScaleHeight && Top < 12.0 * O.HazeScaleHeight);
		R.True("GasGiantLook: rim negligible at its top", RimRadiance(O, O.DeckRadius + Top, 1.0, 0.0).B < 2e-3 * Edge.B);
		R.True("GasGiantLook: rim dark in the planet's shadow", RimRadiance(O, O.DeckRadius + 10000.0, -0.5, 0.0).B == 0.0);
		R.True("GasGiantLook: rim zero over the disc", RimRadiance(O, O.DeckRadius * 0.99, 1.0, 0.0).B == 0.0);

		// Hand-off opacity.
		R.True("GasGiantLook: impostor hidden at the hand-off altitude", HandoffOpacity(150000.0, 150000.0, 60000.0) == 0.0);
		R.True("GasGiantLook: impostor opaque above the fade band", HandoffOpacity(210000.0, 150000.0, 60000.0) == 1.0);
		bool bMono = true;
		double PrevO = -1.0;
		for (int I = 0; I <= 120; ++I)
		{
			const double Op = HandoffOpacity(140000.0 + 1000.0 * I, 150000.0, 60000.0);
			bMono = bMono && Op >= PrevO && Op >= 0.0 && Op <= 1.0;
			PrevO = Op;
		}
		R.True("GasGiantLook: hand-off opacity rises smoothly", bMono);
	}

	// --- Compass (AV::Geo) ------------------------------------------------------------------

	/**
	 * East is +longitude (the spin direction, where the sun rises) at every latitude, north is the
	 * -Z pole, and east is the right hand of someone facing north in Unreal's axes, so a compass
	 * reads clockwise on screen. Kanpeki water tests (2026-12) caught the HUD reading 360 - heading.
	 */
	/** Inside the giant below its cloud tops (Pure/AVGasGiantDepth.h): haze, light, colour. */
	inline void GasGiantDepth(Reporter& R)
	{
		using namespace GasGiant;
		const Params G;
		const BodyEnvironmentModel E = MakeCloudGiantEnvironment();

		// Blend: the haze owns the inside of the decks and everything below; above the tops, nothing.
		R.True("GasGiantDepth: no haze above the cloud tops", EvaluateDepth(G, E, G.CloudTop, 1.0).Blend == 0.0 && EvaluateDepth(G, E, G.CloudTop + 5000.0, 1.0).Blend == 0.0);
		R.True("GasGiantDepth: full haze inside the deck and below", EvaluateDepth(G, E, 5000.0, 1.0).Blend == 1.0 && EvaluateDepth(G, E, 0.0, 1.0).Blend == 1.0
			&& EvaluateDepth(G, E, -2000.0, 1.0).Blend == 1.0);
		R.True("GasGiantDepth: haze eases out through the top of the deck", EvaluateDepth(G, E, G.CloudTop - 1500.0, 1.0).Blend > 0.3 && EvaluateDepth(G, E, G.CloudTop - 1500.0, 1.0).Blend < 0.7);
		const DepthLook InDeck = EvaluateDepth(G, E, 5000.0, 1.0);
		R.True("GasGiantDepth: inside the deck it is bright diffuse haze, little beam", InDeck.Diffuse.G > 0.2 && InDeck.Direct.G < 0.1);

		// The playtest depth (10 km down, 4 bar, hydrosulfide haze): visibility as the saucer's VIS
		// (13 km), the sun's beam gone, diffuse light dim and brown.
		const DepthLook D = EvaluateDepth(G, E, -10000.0, 1.0);
		const Sample S = Evaluate(G, E, DVec3{0.0, 0.0, E.Radius - 10000.0}, 0.0);
		R.Near("GasGiantDepth: visibility matches the instruments inside a layer", std::fabs(D.Visibility - S.Visibility) / S.Visibility, 0.1);
		R.True("GasGiantDepth: 10 km down the decks above are optically thick", D.TauAbove > 5.0 && D.TauAbove < 12.0);
		R.True("GasGiantDepth: no direct sun 10 km down", D.Direct.R < 0.01);
		R.True("GasGiantDepth: diffuse daylight 10 km down is dim, not black", D.Diffuse.G > 0.05 && D.Diffuse.G < 0.4);
		R.True("GasGiantDepth: brown, not grey (blue absorbed most)", D.Diffuse.R > D.Diffuse.G && D.Diffuse.G > D.Diffuse.B && D.Luminance.B < 0.8 * D.Luminance.R);

		// Monotonic with depth: darker, thicker, redder; no step at any layer boundary.
		double LastTau = -1.0, LastLum = 1e9, WorstStep = 0.0, LastExt = HazeExtinction(G, E, 0.0);
		bool bMonotonic = true;
		for (double H = 0.0; H > -90000.0; H -= 250.0)
		{
			const DepthLook L = EvaluateDepth(G, E, H, 0.8);
			const double Lum = L.Luminance.R * 0.2126 + L.Luminance.G * 0.7152 + L.Luminance.B * 0.0722;
			bMonotonic = bMonotonic && L.TauAbove > LastTau && Lum < LastLum;
			LastTau = L.TauAbove;
			LastLum = Lum;
			const double Ext = HazeExtinction(G, E, H - 250.0);
			WorstStep = std::fmax(WorstStep, std::fabs(Ext - LastExt) / LastExt);
			LastExt = Ext;
		}
		R.True("GasGiantDepth: darker and thicker all the way down", bMonotonic);
		R.True("GasGiantDepth: haze changes smoothly across the layer boundaries (< 25% per 250 m)", WorstStep < 0.25);
		const DepthLook Deep = EvaluateDepth(G, E, -60000.0, 1.0);
		R.True("GasGiantDepth: the deep atmosphere is a dim red murk", Deep.Luminance.G < 0.1 * D.Luminance.G && Deep.Tint.R > 1.3 * Deep.Tint.B);

		// Night: nothing but black (lightning is drawn elsewhere); dusk still glows faintly.
		R.True("GasGiantDepth: black at night", EvaluateDepth(G, E, -10000.0, -0.3).Luminance.R == 0.0);
		R.True("GasGiantDepth: the deck carries light just past the terminator", EvaluateDepth(G, E, -10000.0, 0.0).Luminance.R > 0.0);

		// What falls: snow in the decks, rain in the warm water clouds, nothing in the deep layers.
		R.True("GasGiantDepth: full precipitation in the decks", PrecipitationAtDepth(G, E, 5000.0) == 1.0 && PrecipitationAtDepth(G, E, -1000.0) > 0.9);
		R.True("GasGiantDepth: ammonia falls as snow", PrecipitationIsSnow(G, E, -1000.0));
		R.True("GasGiantDepth: thin through the hydrosulfide haze", PrecipitationAtDepth(G, E, -6000.0) < 0.6);
		R.True("GasGiantDepth: rain in the water clouds 30 km down", PrecipitationAtDepth(G, E, -30000.0) > 0.4 && !PrecipitationIsSnow(G, E, -30000.0));
		R.True("GasGiantDepth: nothing falls in the deep atmosphere (60 km down)", PrecipitationAtDepth(G, E, -60000.0) == 0.0);
	}

	inline void GeographicCompass(Reporter& R)
	{
		const double Rad = 6.0e5;
		const double Lats[] = {-80.0, -45.0, -10.0, 0.0, 10.0, 45.0, 80.0};
		const double Lons[] = {0.0, 75.0, -140.0, 179.0};
		const BodySpin Spin{3600.0, 0.0, DQuat::Identity()};
		double WorstRoundTrip = 0.0, WorstEast = 0.0, WorstNorth = 0.0, WorstRight = 0.0, WorstSpin = 0.0;
		bool bEastIncreasesLon = true, bNorthIncreasesLat = true, bEastKeepsLat = true;
		for (double LatD : Lats)
		{
			for (double LonD : Lons)
			{
				const double Lat = LatD * Pi / 180.0, Lon = LonD * Pi / 180.0;
				const DVec3 P{Rad * std::cos(Lat) * std::cos(Lon), Rad * std::cos(Lat) * std::sin(Lon), -Rad * std::sin(Lat)};
				WorstRoundTrip = std::fmax(WorstRoundTrip, std::fabs(Geo::LatitudeRad(P) - Lat) + std::fabs(std::remainder(Geo::LongitudeRad(P) - Lon, TwoPi)));
				const Geo::LocalBasis B = Geo::BasisAt(P);
				// A metre east: longitude grows, latitude stays; a metre north: latitude grows.
				const double DLon = std::remainder(Geo::LongitudeRad(P + B.East) - Lon, TwoPi);
				bEastIncreasesLon = bEastIncreasesLon && DLon > 0.0;
				bEastKeepsLat = bEastKeepsLat && std::fabs(Geo::LatitudeRad(P + B.East) - Lat) < 1e-11;
				bNorthIncreasesLat = bNorthIncreasesLat && Geo::LatitudeRad(P + B.North) > Lat;
				// Analytic d(position)/d(longitude) reads heading 90, d/d(latitude) reads 0.
				const DVec3 TowardLon{-std::sin(Lon), std::cos(Lon), 0.0};
				const DVec3 TowardLat{-std::sin(Lat) * std::cos(Lon), -std::sin(Lat) * std::sin(Lon), -std::cos(Lat)};
				WorstEast = std::fmax(WorstEast, std::fabs(Geo::HeadingDeg(P, TowardLon) - 90.0));
				const double HN = Geo::HeadingDeg(P, TowardLat);
				WorstNorth = std::fmax(WorstNorth, std::fmin(HN, 360.0 - HN));
				// Unreal: right = Up x Forward (body Y = Z x X). Facing north, the right hand is east.
				WorstRight = std::fmax(WorstRight, (Cross(B.Up, B.North) - B.East).Length());
				// The ground turns towards the east: spin velocity at P is along East.
				const DVec3 V = Cross(Spin.AngularVelocity(), P).Normalized();
				WorstSpin = std::fmax(WorstSpin, (V - B.East).Length());
			}
		}
		R.Near("Geo: latitude/longitude round trip (rad)", WorstRoundTrip, 1e-12);
		R.True("Geo: a step east increases longitude at every latitude", bEastIncreasesLon);
		R.True("Geo: a step east keeps the latitude", bEastKeepsLat);
		R.True("Geo: a step north increases latitude", bNorthIncreasesLat);
		R.Near("Geo: +longitude reads heading 90 at every latitude (deg)", WorstEast, 1e-9);
		R.Near("Geo: +latitude reads heading 0 at every latitude (deg)", WorstNorth, 1e-9);
		R.Near("Geo: facing north, the right hand (Up x North) is east", WorstRight, 1e-12);
		R.Near("Geo: east is the direction the ground turns (spin about +Z)", WorstSpin, 1e-12);

		// Turning right increases the heading (clockwise on screen).
		{
			const DVec3 P{Rad * 0.5, Rad * 0.5, -Rad * 0.70710678};
			const Geo::LocalBasis B = Geo::BasisAt(P);
			const DVec3 F = (B.North * std::cos(0.4) + B.East * std::sin(0.4));
			const DVec3 Right = Cross(B.Up, F);
			R.Near("Geo: the right hand reads 90 deg more than the nose", std::fabs(Geo::HeadingDeg(P, Right) - Geo::HeadingDeg(P, F) - 90.0), 1e-9);
			R.Near("Geo: DirectionForHeading round trip", std::fabs(Geo::HeadingDeg(P, Geo::DirectionForHeading(P, 2.0)) * Pi / 180.0 - 2.0), 1e-12);
			R.Near("Geo: bearing to a point 10 m east = 90", std::fabs(Geo::BearingDeg(P, P + B.East * 10.0) - 90.0), 1e-6);
		}

		// The sun rises in the east: a quarter turn after midnight it is on the horizon at 90.
		{
			const double Period = 12.0 * 3600.0;
			const BodySpin DaySpin{Period, 0.0, DQuat::Identity()};
			const KinematicState Parked{{1.495978707e11, 0.0, 0.0}, {}};
			const double Lat = 40.0 * Pi / 180.0;
			for (const DVec3& P : {DVec3{Rad, 0.0, 0.0}, DVec3{Rad * std::cos(Lat), 0.0, -Rad * std::sin(Lat)}, DVec3{Rad * std::cos(Lat), 0.0, Rad * std::sin(Lat)}})
			{
				const FrameState Dawn = MakeBodyFrame(Parked, DaySpin, Period / 4.0);
				const double Az = Geo::HeadingDeg(P, Solar::StarDirectionLocal(Dawn, P));
				R.Near("Geo: sunrise azimuth is 90 (east) at 0, 40 N and 40 S", std::fabs(Az - 90.0), 1e-3);
			}
		}

		// Poles stay finite.
		R.True("Geo: heading finite at both poles",
			std::isfinite(Geo::HeadingDeg({0.0, 0.0, Rad}, {1.0, 0.2, 0.0})) && std::isfinite(Geo::HeadingDeg({0.0, 0.0, -Rad}, {1.0, 0.2, 0.0})));
		R.Near("Geo: the -Z pole is latitude +90", std::fabs(Geo::LatitudeRad({0.0, 0.0, -Rad}) - Pi / 2.0), 1e-12);
	}

} // namespace AV::Tests

#include "AVHazardTestCases.h"

namespace AV::Tests
{
	/** Parked vehicles stay on their body across frame handoffs; the ridden one travels. */
	inline void BodyResidencyRules(Reporter& R)
	{
		using AV::BodyMove;
		using AV::BodyResidency;
		const int Home = 1, Moon = 2, Giant = 3;
		R.True("BodyResidency: a parked saucer stays home when the player leaves", BodyResidency(true, false, false, Home, Home, Moon) == BodyMove::Leave);
		R.True("BodyResidency: the vehicle the player rides travels", BodyResidency(true, true, false, Home, Home, Moon) == BodyMove::Travel);
		R.True("BodyResidency: ...even if it was flagged away (boarded on return)", BodyResidency(true, true, true, Home, Moon, Home) == BodyMove::Travel);
		R.True("BodyResidency: anchors not bound to a body travel", BodyResidency(false, false, false, Home, Home, Moon) == BodyMove::Travel);
		R.True("BodyResidency: it comes back when the player returns", BodyResidency(true, false, true, Home, Moon, Home) == BodyMove::Return);
		R.True("BodyResidency: a third body leaves it away", BodyResidency(true, false, true, Home, Moon, Giant) == BodyMove::StayAway);
		R.True("BodyResidency: a vehicle on the Moon stays there when the player goes home", BodyResidency(true, false, false, Moon, Moon, Home) == BodyMove::Leave);
		R.True("BodyResidency: a re-handoff to the same frame changes nothing", BodyResidency(true, false, false, Home, Home, Home) == BodyMove::Travel);
		// Round trip: Home -> Moon -> Giant -> Home for a saucer parked at home.
		bool bAway = false;
		const int Hops[3][2] = {{Home, Moon}, {Moon, Giant}, {Giant, Home}};
		const BodyMove Want[3] = {BodyMove::Leave, BodyMove::StayAway, BodyMove::Return};
		bool bTrip = true;
		for (int I = 0; I < 3; ++I)
		{
			const BodyMove M = BodyResidency(true, false, bAway, Home, Hops[I][0], Hops[I][1]);
			bTrip = bTrip && M == Want[I];
			bAway = M == BodyMove::Leave ? true : (M == BodyMove::Return ? false : bAway);
		}
		R.True("BodyResidency: home -> Moon -> giant -> home leaves, stays away, returns", bTrip && !bAway);
	}

	/** Shared ground of chunk columns, against the plain definition on a small face. */
	inline void ChunkColumnsOverlap(Reporter& R)
	{
		using namespace AV::ChunkColumn;
		constexpr uint32_t Top = 3;
		const auto Shares = [](uint32_t La, uint32_t Xa, uint32_t Ya, uint32_t Lb, uint32_t Xb, uint32_t Yb)
		{
			return La <= Lb ? (Xa >> (Lb - La)) == Xb && (Ya >> (Lb - La)) == Yb : (Xb >> (La - Lb)) == Xa && (Yb >> (La - Lb)) == Ya;
		};
		bool bAll = true, bFace = true;
		for (uint32_t La = 0; La <= Top; ++La)
		{
			for (uint32_t A = 0; A < (64u >> (2 * La)); ++A)
			{
				const uint32_t Na = 8u >> La, Xa = A % Na, Ya = A / Na;
				Set S(Top);
				S.Add(Pack(2, La, Xa, Ya));
				for (uint32_t Lb = 0; Lb <= Top; ++Lb)
				{
					for (uint32_t B = 0; B < (64u >> (2 * Lb)); ++B)
					{
						const uint32_t Nb = 8u >> Lb, Xb = B % Nb, Yb = B / Nb;
						bAll &= S.Overlaps(Pack(2, Lb, Xb, Yb)) == Shares(La, Xa, Ya, Lb, Xb, Yb);
						bFace &= !S.Overlaps(Pack(3, Lb, Xb, Yb));
					}
				}
			}
		}
		R.True("Chunk columns: a cell shares ground with the cells inside it and round it, and no others", bAll);
		R.True("Chunk columns: another cube face is other ground", bFace);
		// A refined chunk (LOD 1) goes only when the last of its four children has come.
		Set Awaited(Top);
		Awaited.Add(Pack(0, 0, 5, 2));
		R.True("Chunk columns: one missing child holds its parent, not the parent's neighbour", Awaited.Overlaps(Pack(0, 1, 2, 1)) && !Awaited.Overlaps(Pack(0, 1, 3, 1)));
		R.True("Chunk columns: nothing awaited holds nothing", !Set(Top).Overlaps(Pack(0, 0, 0, 0)));
	}

	/** The start curtain waits for the craft, and always ends. */
	inline void StartHoldsEnd(Reporter& R)
	{
		using namespace AV::Start;
		Holds H;
		R.True("Start: nothing pending opens at once", !H.Waits(10.0, 10.0, 5.0));
		H.Set(Work::Saucer, true, 8.0);
		H.Set(Work::Rocket, true, 8.0);
		H.Set(Work::Saucer, false, 11.0);
		R.True("Start: waits for the last craft", H.IsPending(Work::Rocket) && !H.IsPending(Work::Saucer) && H.Waits(12.0, 10.0, 5.0));
		R.True("Start: never past the limit", !H.Waits(15.0, 10.0, 5.0));
		H.Set(Work::Rocket, false, 12.0);
		H.Set(Work::Rocket, false, 12.4); // said every frame: must not start the pause again
		R.True("Start: a moment more for the upload, then opens", H.Waits(12.3, 10.0, 5.0) && !H.Waits(12.6, 10.0, 5.0));
		R.True("Start: limit 0 doesn't wait", !H.Waits(12.1, 12.1, 0.0));
	}

	inline void QualityPresetHolds(Reporter& R)
	{
		using namespace AV::Quality;
		const Item Most{"m", Rule::AtMost, 2.0};
		const Item Least{"l", Rule::AtLeast, -0.5};
		double V = 3.0, W = 0.0;
		Held H;
		R.True("Quality: the preset lowers a setting once", H.Hold(Most, V, W) && W == 2.0 && !H.Hold(Most, V = W, W));
		// The graphics menu writes Epic again, then Low: Epic is lowered, Low is left alone.
		R.True("Quality: a menu change is lowered again", H.Hold(Most, 3.0, W) && W == 2.0);
		R.True("Quality: a cheaper setting is not raised", !H.Hold(Most, 0.0, W));
		R.True("Quality: nothing to put back after that", !H.Release(0.0, W));
		H = Held();
		H.Hold(Least, -1.5, W);
		R.True("Quality: off puts the old value back", W == -0.5 && H.Release(-0.5, W) && W == -1.5 && !H.bHeld);
		H.Hold(Least, -1.5, W);
		R.True("Quality: off leaves a value somebody else wrote", !H.Release(0.25, W));
	}

	inline void RunAll(Reporter& R)
	{
		QualityPresetHolds(R);
		ChunkColumnsOverlap(R);
		StartHoldsEnd(R);
		BodyResidencyRules(R);
		UniverseAccumulation(R);
		UniverseNormalizeInvariant(R);
		FrameLocalSurfacePrecision(R);
		RenderTierPrecision(R);
		RebaseInvariance(R);
		SurfacePointSystemSpeed(R);
		HandoffRoundTrip(R);
		SubFrameInterior(R);
		SphereOfInfluence(R);
		ClockFixedStep(R);
		EnvironmentModel(R);
		DensityStubAndDeterminism(R);
		SolarTime(R);
		GasGiantDeepAtmosphere(R);
		GasGiantWinds(R);
		RunHazardTests(R);
		GasGiantLook(R);
		GasGiantDepth(R);
		GeographicCompass(R);
	}
} // namespace AV::Tests
