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
	}
} // namespace AV::Tests
