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
#include "../AVClock.h"
#include "../AVEnvironmentModel.h"
#include "../AVDensity.h"
#include "../AVHash.h"
#include "../AVSolar.h"
#include "../AVGasGiantAtmosphere.h"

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

} // namespace AV::Tests

#include "AVHazardTestCases.h"

namespace AV::Tests
{
	inline void RunAll(Reporter& R)
	{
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
	}
} // namespace AV::Tests
