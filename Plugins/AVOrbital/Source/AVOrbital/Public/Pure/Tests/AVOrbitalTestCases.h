// Copyright AetherVoxel. All rights reserved.
//
// AVOrbitalTestCases.h — WS6 orbital test cases.
//
// Written once, run by two harnesses (same pattern as AVCore, AVPlayer, AVFlight):
//   * Plugins/AVOrbital/Tests/OrbitalMathTests (plain C++, CI, no Unreal)
//   * AetherVoxel.Orbital.Math automation test inside the editor
//
// The centrepiece is MissionRoundTrip: a point-mass ship with a 2.5 g drive, integrated at the
// game's 120 Hz in the body's ROTATING frame with the same equation AVFlight uses
//   a = F/m + g - 2 W x v - W x (W x r)
// lifts off the home planet, reaches a 200 km orbit, transfers to the moon on rails with a real
// frame handoff (AVCore TransferState between rotating frames), lands, lifts off again, returns,
// re-enters the atmosphere through the plasma blackout and lands at home.

#pragma once

#include "Pure/AVKepler.h"
#include "Pure/AVStarSystem.h"
#include "Pure/AVPatchedConics.h"
#include "Pure/AVTransfer.h"
#include "Pure/AVTravel.h"
#include "Pure/AVAutopilot.h"
#include "Pure/AVWormhole.h"
#include "Pure/Tests/AVCoreTestCases.h" // AV::Tests::Reporter

#include <cmath>
#include <cstdio>
#include <string>

namespace AV::Tests::Orbital
{
	using namespace AV::Orbital;

	inline double RelErr(double A, double B) { return std::fabs(A - B) / (std::fabs(B) > 0.0 ? std::fabs(B) : 1.0); }

	// --- Kepler -------------------------------------------------------------------------------------

	inline void KeplerBasics(Reporter& R)
	{
		const double Mu = 9.81 * 500000.0 * 500000.0;

		// Circular orbit: readout and one period.
		const KinematicState C = CircularOrbitState(Mu, 700000.0, {1, 0, 0}, {0, 1, 0});
		const OrbitDescription Oc = DescribeOrbit(C, Mu);
		R.Near("circular: e = 0", Oc.Eccentricity, 1e-12);
		R.Near("circular: apo = peri = r", std::fabs(Oc.ApoapsisRadius - 700000.0) + std::fabs(Oc.PeriapsisRadius - 700000.0), 1e-6);
		R.Near("circular: period 2 pi sqrt(a^3/mu)", RelErr(Oc.Period, TwoPi * std::sqrt(700000.0 * 700000.0 * 700000.0 / Mu)), 1e-12);
		R.Near("circular: returns after one period (m)", Dist(Propagate(C, Mu, Oc.Period).Position, C.Position), 1e-6);

		// Eccentric, inclined orbit: forward/back round trip, conservation, 1000 periods of rails.
		const KinematicState E{{650000.0, 20000.0, -5000.0}, {150.0, 2100.0, 700.0}};
		const OrbitDescription Oe = DescribeOrbit(E, Mu);
		R.True("eccentric test orbit is closed", Oe.IsClosed() && Oe.Eccentricity > 0.1);
		const KinematicState Back = Propagate(Propagate(E, Mu, 12345.678), Mu, -12345.678);
		R.Near("elliptic +dt then -dt (m)", Dist(Back.Position, E.Position), 1e-5);
		const KinematicState Far = Propagate(E, Mu, 1000.0 * Oe.Period + 777.0);
		const OrbitDescription Of = DescribeOrbit(Far, Mu);
		R.Near("energy conserved over 1000 periods (rel)", RelErr(Of.Energy, Oe.Energy), 1e-10);
		R.Near("angular momentum conserved (rel)", (Of.AngularMomentum - Oe.AngularMomentum).Length() / Oe.AngularMomentum.Length(), 1e-10);
		R.Near("1000 periods + 777 s == 777 s (m)", Dist(Far.Position, Propagate(E, Mu, 777.0).Position), 1e-3);

		// Elements round trip.
		OrbitalElements El;
		R.True("state -> elements", StateToElements(E, Mu, 50.0, El));
		const KinematicState E2 = ElementsToState(El, Mu, 50.0);
		R.Near("elements -> state round trip (m)", Dist(E2.Position, E.Position), 1e-4);
		R.Near("elements -> state round trip (m/s)", Dist(E2.Velocity, E.Velocity), 1e-9);
		const KinematicState E3 = ElementsToState(El, Mu, 50.0 + 4321.0);
		R.Near("elements at t+dt == propagate dt (m)", Dist(E3.Position, Propagate(E, Mu, 4321.0).Position), 1e-3);

		// Hyperbola: round trip, conservation, the asymptotic speed.
		const KinematicState H{{700000.0, 0.0, 0.0}, {0.0, 4000.0, 300.0}};
		const OrbitDescription Oh = DescribeOrbit(H, Mu);
		R.True("hyperbolic readout", Oh.Kind == ConicKind::Hyperbolic && Oh.SemiMajorAxis < 0.0);
		const KinematicState H1 = Propagate(H, Mu, 50000.0);
		R.Near("hyperbolic +dt then -dt (m)", Dist(Propagate(H1, Mu, -50000.0).Position, H.Position), 1e-4);
		R.Near("hyperbolic energy conserved (rel)", RelErr(DescribeOrbit(H1, Mu).Energy, Oh.Energy), 1e-10);

		// Near-parabolic (z ~ 0 through the Stumpff series).
		const KinematicState P{{700000.0, 0.0, 0.0}, {0.0, EscapeSpeed(Mu, 700000.0) * (1.0 + 1e-9), 0.0}};
		const KinematicState P1 = Propagate(P, Mu, 3000.0);
		R.Near("near-parabolic +dt then -dt (m)", Dist(Propagate(P1, Mu, -3000.0).Position, P.Position), 1e-4);
		R.Near("near-parabolic energy ~ 0 (J/kg)", std::fabs(DescribeOrbit(P1, Mu).Energy), 1e-2);

		// Time to apoapsis / periapsis agree with propagation.
		const KinematicState AtApo = Propagate(E, Mu, Oe.TimeToApoapsis);
		R.Near("time to apoapsis lands on r_apo (m)", std::fabs(AtApo.Position.Length() - Oe.ApoapsisRadius), 1e-2);
		const KinematicState AtPeri = Propagate(E, Mu, Oe.TimeToPeriapsis);
		R.Near("time to periapsis lands on r_peri (m)", std::fabs(AtPeri.Position.Length() - Oe.PeriapsisRadius), 1e-2);
	}

	inline void LambertSolver(Reporter& R)
	{
		const double Mu = 9.81 * 500000.0 * 500000.0;
		const DVec3 R1{700000.0, 0.0, 0.0};
		const DVec3 R2{-2.0e7, 1.2e7, 3.0e6};
		for (double Tof : {40000.0, 90000.0, 200000.0})
		{
			DVec3 V1, V2;
			const bool bOk = SolveLambert(R1, R2, Tof, Mu, {0, 0, 1}, V1, V2);
			const KinematicState End = Propagate({R1, V1}, Mu, Tof);
			char Name[96];
			std::snprintf(Name, sizeof(Name), "Lambert tof %.0f s reaches r2 (m)", Tof);
			R.Near(Name, bOk ? Dist(End.Position, R2) : 1e30, 0.05);
			std::snprintf(Name, sizeof(Name), "Lambert tof %.0f s arrival velocity (m/s)", Tof);
			R.Near(Name, bOk ? Dist(End.Velocity, V2) : 1e30, 1e-5);
		}
	}

	// --- The system ---------------------------------------------------------------------------------

	inline void StarSystemRails(Reporter& R)
	{
		const StarSystem S = MakeDefaultSystem();
		R.True("default system validates", S.Validate().empty());
		const int Home = S.Find("HomePlanet"), Moon = S.Find("Moon"), Dune = S.Find("DuneWorld"), Giant = S.Find("CloudGiant");
		R.True("four bodies found", Home == 0 && Moon == 1 && Dune >= 0 && Giant >= 0);
		const int Cinder = S.Find("Cinder"), Rime = S.Find("Rime");
		R.True("Cinder and Rime found (Rime orbits CloudGiant)", Cinder >= 0 && Rime >= 0 && S.Body(Rime).Parent == Giant);
		R.True("Rime sits well inside the giant's SOI", S.Body(Rime).Orbit.SemiMajorAxis * 3.0 < S.Body(Giant).SoiRadius && S.Body(Rime).SoiRadius > 5.0 * S.Body(Rime).Env.Radius);
		R.True("Cinder's SOI clears its surface and air", S.Body(Cinder).SoiRadius > 10.0 * S.Body(Cinder).SafeRadius());

		// HomePlanet rails are the WS0 stub's circular orbit and spin (nothing else in the game moves).
		const double StubMass = MassFromSurfaceGravity(9.81, 500000.0);
		const CircularOrbit StubOrbit{{0, 0, 0}, 1.496e11, CircularOrbitPeriod(1.496e11, 1.989e30), 0.0};
		const BodySpin StubSpin{12.0 * 3600.0, 0.0, DQuat::FromAxisAngle({1, 0, 0}, 18.0 * Pi / 180.0)};
		double MaxPos = 0.0, MaxRot = 0.0;
		for (double T : {0.0, 1234.5, 86400.0 * 37.25, 86400.0 * 400.0})
		{
			MaxPos = std::fmax(MaxPos, Dist(S.StateInSystem(Home, T).Position, StubOrbit.At(T).Position));
			const FrameState F = S.BodyFrame(Home, T);
			const FrameState G = MakeBodyFrame(StubOrbit.At(T), StubSpin, T);
			MaxRot = std::fmax(MaxRot, Dist(F.Orientation.Rotate({1, 2, 3}), G.Orientation.Rotate({1, 2, 3})));
		}
		R.Near("HomePlanet rails == WS0 stub orbit (m, 400 days)", MaxPos, 0.05);
		R.Near("HomePlanet spin == WS0 stub spin", MaxRot, 1e-9);
		R.Near("HomePlanet mu == WS0 stub mass (rel)", RelErr(S.Body(Home).Mu, StubMass * GravitationalConstant), 1e-12);
		R.Near("Moon SOI ~ 5,570 km (rel)", RelErr(S.Body(Moon).SoiRadius, 5.571e6), 2e-3);

		// Tidal lock: the moon's sub-planet point barely moves (only the eccentricity libration).
		const double MoonPeriod = OrbitalPeriod(S.Body(Moon).Orbit.SemiMajorAxis, S.Body(Home).Mu);
		auto SubPlanet = [&](double T)
		{
			const FrameState F = S.BodyFrame(Moon, T);
			const DVec3 ToHome = -S.StateInParent(Moon, T).Position;
			return F.Orientation.Unrotate(ToHome).Normalized();
		};
		double MaxLib = 0.0;
		for (int I = 1; I <= 8; ++I)
		{
			MaxLib = std::fmax(MaxLib, std::acos(ClampD(Dot(SubPlanet(0.0), SubPlanet(MoonPeriod * I / 8.0)), -1.0, 1.0)));
		}
		R.Near("Moon tidally locked: libration (rad, ~2e + inclination)", MaxLib, 0.2);

		// Relative states sum only to the common ancestor and agree with System differences.
		const double T = 5.0e5;
		const KinematicState Rel = S.RelativeState(Moon, Home, T);
		R.Near("Moon relative to Home == rails (m)", Dist(Rel.Position, S.StateInParent(Moon, T).Position), 1e-9);
		const KinematicState Sys = S.RelativeState(Moon, Dune, T);
		const DVec3 Diff = S.StateInSystem(Moon, T).Position - S.StateInSystem(Dune, T).Position;
		R.Near("Moon relative to DuneWorld == System difference (m)", Dist(Sys.Position, Diff), 1e-3);

		// Dominant body: the innermost SOI wins, with hysteresis.
		const DVec3 NearMoon = S.StateInParent(Moon, T).Position + DVec3{1.0e6, 0.0, 0.0};
		R.True("dominant body near the moon is the Moon", S.DominantBody(Home, NearMoon, T) == Moon);
		R.True("dominant body in low orbit is HomePlanet", S.DominantBody(Home, {7.0e5, 0.0, 0.0}, T) == Home);
		R.True("dominant body far out is the star", S.DominantBody(Home, {3.0e8, 0.0, 0.0}, T) == -1);
		R.True("from the star, back into HomePlanet's SOI", S.DominantBody(-1, S.StateInSystem(Home, T).Position + DVec3{0, 7.0e5, 0}, T) == Home);
		const double Soi = S.Body(Home).SoiRadius;
		R.True("hysteresis: stays just outside", S.DominantBody(Home, {Soi * 1.005, 0, 0}, T, 0.01) == Home);
		R.True("hysteresis: leaves beyond (1+h) SOI", S.DominantBody(Home, {Soi * 1.02, 0, 0}, T, 0.01) == -1);
	}

	/** A pure SOI handoff through AVCore's rotating frames equals the BCI transfer, both ways. */
	inline void FrameHandoffMatchesRails(Reporter& R)
	{
		const StarSystem S = MakeDefaultSystem();
		const int Home = 0, Moon = 1;
		const double T = 7.77e5;
		const KinematicState MoonRel = S.StateInParent(Moon, T);
		const KinematicState ShipBciHome{MoonRel.Position + DVec3{4.0e6, -1.0e6, 2.0e5}, MoonRel.Velocity + DVec3{-300.0, 120.0, 40.0}};

		const FrameState Fh = S.BodyFrame(Home, T), Fm = S.BodyFrame(Moon, T);
		const KinematicState LocalHome = BciToFrameLocal(Fh, ShipBciHome);
		const KinematicState LocalMoon = TransferState(LocalHome, Fh, Fm); // what UAVFrameSubsystem does
		const KinematicState ViaFrames = FrameLocalToBci(Fm, LocalMoon);
		const KinematicState ViaRails = S.Transfer(ShipBciHome, Home, Moon, T);
		R.Near("handoff Home->Moon via rotating frames == rails transfer (m)", Dist(ViaFrames.Position, ViaRails.Position), 1e-3);
		R.Near("handoff Home->Moon velocity (m/s)", Dist(ViaFrames.Velocity, ViaRails.Velocity), 1e-6);
		const KinematicState BackLocal = TransferState(LocalMoon, Fm, Fh);
		R.Near("handoff Moon->Home round trip (m)", Dist(BackLocal.Position, LocalHome.Position), 1e-3);
		R.Near("handoff Moon->Home round trip (m/s)", Dist(BackLocal.Velocity, LocalHome.Velocity), 1e-6);
		const KinematicState L2 = BciToFrameLocal(Fh, FrameLocalToBci(Fh, LocalHome));
		R.Near("BCI <-> rotating frame round trip (m)", Dist(L2.Position, LocalHome.Position), 1e-6);
	}

	// --- Physics vs rails ---------------------------------------------------------------------------

	/** One semi-implicit Euler step in a rotating body frame: AVFlight's translation equation. */
	inline void StepRotating(KinematicState& L, const BodyEnvironmentModel& Env, const DVec3& Spin, const DVec3& ThrustAccel, const DVec3& Drag, double Dt)
	{
		const DVec3 Pseudo = Cross(Spin, L.Velocity) * -2.0 - Cross(Spin, Cross(Spin, L.Position));
		const DVec3 A = ThrustAccel + Drag + Env.Gravity(L.Position) + Pseudo;
		L.Velocity += A * Dt;
		L.Position += L.Velocity * Dt;
	}

	inline void PhysicsMatchesRails(Reporter& R)
	{
		const StarSystem S = MakeDefaultSystem();
		const BodyDef& Home = S.Body(0);
		const double T0 = 1000.0, Dt = 1.0 / 120.0;
		const KinematicState Bci = CircularOrbitState(Home.Mu, Home.Env.Radius + 200000.0, {0.3, 0.9, 0.1}, {0.0, -0.2, 1.0});
		const FrameState F0 = S.BodyFrame(0, T0);
		KinematicState L = BciToFrameLocal(F0, Bci);
		const DVec3 Spin = F0.Orientation.Unrotate(F0.AngularVelocity);
		const int Steps = 120 * 600; // ten minutes at the physics rate
		for (int I = 0; I < Steps; ++I)
		{
			StepRotating(L, Home.Env, Spin, {}, {}, Dt);
		}
		const double T1 = T0 + Steps * Dt;
		const KinematicState Rails = BciToFrameLocal(S.BodyFrame(0, T1), Propagate(Bci, Home.Mu, T1 - T0));
		// Semi-implicit Euler at 120 Hz lags a little in phase; rails and physics must agree closely
		// enough that dropping in and out of warp is invisible.
		R.Near("120 Hz rotating-frame physics vs rails after 10 min (m)", Dist(L.Position, Rails.Position), 25.0);
		R.Near("... velocity (m/s)", Dist(L.Velocity, Rails.Velocity), 0.05);
	}

	inline void PatchedConicEvents(Reporter& R)
	{
		const StarSystem S = MakeDefaultSystem();
		const int Home = 0, Moon = 1;
		const BodyDef& H = S.Body(Home);

		// Escape: exits HomePlanet's SOI exactly at its radius, continues around the star.
		const KinematicState Esc{{H.Env.Radius + 300000.0, 0, 0}, {0, EscapeSpeed(H.Mu, H.Env.Radius + 300000.0) * 1.3, 0}};
		const std::vector<ConicPatch> P = PredictTrajectory(S, Home, Esc, 0.0);
		R.True("escape: two patches, SOI exit to the star", P.size() >= 2 && P[0].EndReason == PatchEnd::SoiExit && P[1].Body == -1);
		if (!P.empty())
		{
			R.Near("escape: exit radius == (1 + hysteresis) SOI (m)", std::fabs(P[0].End.Position.Length() - H.SoiRadius * 1.01), 5.0);
		}

		// Sub-orbital hop: ends at the atmosphere top, then at the surface when asked.
		const double R0 = H.Env.Radius + 200000.0;
		const KinematicState Hop{{R0, 0, 0}, {0, CircularSpeed(H.Mu, R0) * 0.9, 0}};
		const std::vector<ConicPatch> Pa = PredictTrajectory(S, Home, Hop, 0.0);
		R.True("hop: atmosphere entry event", !Pa.empty() && Pa[0].EndReason == PatchEnd::AtmosphereEntry);
		if (!Pa.empty())
		{
			R.Near("hop: event at the atmosphere top (m)", std::fabs(Pa[0].End.Position.Length() - (H.Env.Radius + H.AtmosphereTop())), 5.0);
		}
		PredictOptions NoAir;
		NoAir.bStopAtAtmosphere = false;
		const std::vector<ConicPatch> NoAirPatches = PredictTrajectory(S, Home, Hop, 0.0, NoAir);
		R.True("hop without air: impact event", !NoAirPatches.empty() && NoAirPatches[0].EndReason == PatchEnd::Impact);

		// A stable low orbit with a moon around: no event within a day.
		const KinematicState Leo = CircularOrbitState(H.Mu, R0, {1, 0, 0}, {0, 1, 0});
		PredictOptions Day;
		Day.Horizon = 86400.0;
		const std::vector<ConicPatch> Pl = PredictTrajectory(S, Home, Leo, 0.0, Day);
		R.True("LEO: one patch to the horizon", Pl.size() == 1 && Pl[0].EndReason == PatchEnd::Horizon);

		// Skimming 2 km above the air for 30 days: nothing to search. With the far end at the moon's distance the search
		// runs, but the air below doesn't shorten its steps (it took 100,000s of them, a freeze twice a second in game).
		{
			const double Low = H.Env.Radius + H.AtmosphereTop() + 2000.0;
			const std::vector<ConicPatch> Skim = PredictTrajectory(S, Home, CircularOrbitState(H.Mu, Low + 1000.0, {1, 0, 0}, {0, 1, 0}), 0.0);
			R.True("skimming orbit: no event, no search", Skim.size() == 1 && Skim[0].EndReason == PatchEnd::Horizon && Skim[0].Steps == 0);
			const double Far = S.Body(Moon).Orbit.SemiMajorAxis;
			const KinematicState Long{{Low, 0, 0}, {0, 0, std::sqrt(2.0 * H.Mu * Far / (Low * (Low + Far)))}}; // over the poles: passes the moon's distance off its plane
			const std::vector<ConicPatch> Pf = PredictTrajectory(S, Home, Long, 0.0);
			R.True("long ellipse past the moon: a short search", !Pf.empty() && Pf[0].Steps < 5000);
		}

		// Moon transfer: the predictor's SOI entry matches the rails geometry.
		const TransferPlan Plan = PlanTransferToChild(S, Home, Leo, 0.0, Moon, S.Body(Moon).Env.Radius + 50000.0);
		R.True("transfer to Moon planned", Plan.bValid);
		const int Mi = FindPatch(Plan.Trajectory, Moon);
		R.True("transfer enters the Moon's SOI", Mi >= 1);
		if (Mi >= 1)
		{
			const ConicPatch& Pm = Plan.Trajectory[static_cast<size_t>(Mi)];
			R.Near("entry happens at (1 - hysteresis) x the Moon's SOI radius (m)", std::fabs(Pm.Start.Position.Length() - S.Body(Moon).SoiRadius * 0.99), 50.0);
			R.Near("arrival periapsis 50 km above the Moon (m)", std::fabs(Plan.PeriapsisRadius - (S.Body(Moon).Env.Radius + 50000.0)), 500.0);
		}
		R.True("transfer delta-v is Hohmann-like (600-1000 m/s)", Plan.Departure.DeltaV.Length() > 600.0 && Plan.Departure.DeltaV.Length() < 1000.0);
	}

	// --- Cruise, warp, entry ------------------------------------------------------------------------

	inline void CruiseToDuneWorld(Reporter& R)
	{
		const StarSystem S = MakeDefaultSystem();
		const int Home = 0, Dune = S.Find("DuneWorld");
		const CruiseParams P;
		double T = 2.0e6;
		int Body = Home;
		KinematicState Ship = CircularOrbitState(S.Body(Home).Mu, S.Body(Home).Env.Radius + 200000.0, {0, 1, 0}, {1, 0, 0});
		R.True("cruise engages from 200 km orbit", CanEngageCruise(S, P, Body, Ship.Position, T));
		R.True("cruise refuses at 50 km (inside the atmosphere)",
			!CanEngageCruise(S, P, Body, CircularOrbitState(S.Body(Home).Mu, S.Body(Home).Env.Radius + 50000.0, {0, 1, 0}, {1, 0, 0}).Position, T));

		CruiseState C;
		C.bEngaged = true;
		C.Target = Dune;
		const double Dt = 1.0 / 120.0;
		double MinClearanceRatio = Infinity; // clearance / clearance one step earlier
		double MinClear = Infinity;
		double MinStarClear = Infinity;
		bool bArrived = false;
		int Handoffs = 0;
		const double Start = T;
		for (int I = 0; I < 120 * 3600 && !bArrived; ++I)
		{
			const double Before = CruiseClearance(S, Body, Ship.Position, T);
			const DVec3 Heading = CruiseHeading(S, Body, Ship.Position, Dune, T);
			bArrived = StepCruise(S, P, C, Body, Ship, Heading, 1.0, T, Dt);
			T += Dt;
			const double After = CruiseClearance(S, Body, Ship.Position, T);
			MinClear = std::fmin(MinClear, After);
			MinStarClear = std::fmin(MinStarClear, (Ship.Position + S.RelativeState(Body, -1, T).Position).Length());
			if (After < Before) { MinClearanceRatio = std::fmin(MinClearanceRatio, After / Before); }
			const int Next = S.DominantBody(Body, Ship.Position, T, 0.01);
			if (Next != Body)
			{
				Ship = S.Transfer(Ship, Body, Next, T);
				Body = Next;
				++Handoffs;
			}
		}
		R.True("cruise arrives at DuneWorld", bArrived && Body == Dune);
		R.Near("cruise trip time under 10 minutes (s)", T - Start > 600.0 ? T - Start : 0.0, 0.0);
		R.True("cruise never touches a safe radius", MinClear > 0.0);
		R.True("cruise steered around the star", MinStarClear > 3.0 * S.StarRadius);
		R.True("cruise closes at most WellGain*dt of the clearance per step", MinClearanceRatio >= 1.0 - P.WellGain / 120.0 - 1e-9);
		R.True("cruise handed off Home -> Star -> DuneWorld", Handoffs == 2);
		std::printf("      cruise: %.0f s to DuneWorld, closest to the star %.1f radii\n", T - Start, MinStarClear / S.StarRadius);
		DropOutOfCruise(S, C, Body, Ship, DirectionToBody(S, Body, Ship.Position, Dune, T));
		const OrbitDescription O = DescribeOrbit(Ship, S.Body(Dune).Mu);
		R.Near("drop-out orbit is circular", O.Eccentricity, 1e-9);
		R.True("drop-out orbit is above DuneWorld's air and peaks", O.PeriapsisRadius > S.Body(Dune).SafeRadius());
	}

	inline void WarpPolicy(Reporter& R)
	{
		const StarSystem S = MakeDefaultSystem();
		const BodyDef& H = S.Body(0);
		const double Fd = 1.0 / 60.0;
		const KinematicState Leo = CircularOrbitState(H.Mu, H.Env.Radius + 200000.0, {1, 0, 0}, {0, 1, 0});
		const WarpDecision A = DecideWarp(S, 0, Leo, 0.0, 1000.0, Fd, true, false, false);
		R.True("LEO: 1000x on rails", A.bRails && A.Warp == 1000.0);
		R.True("thrusting: physics warp only", DecideWarp(S, 0, Leo, 0.0, 1000.0, Fd, true, true, false).Warp == MaxPhysicsWarp);
		R.True("vehicle without rails support: physics warp", !DecideWarp(S, 0, Leo, 0.0, 1000.0, Fd, false, false, false).bRails);
		const KinematicState Low = CircularOrbitState(H.Mu, H.Env.Radius + 50000.0, {1, 0, 0}, {0, 1, 0});
		R.True("inside the atmosphere: physics warp", !DecideWarp(S, 0, Low, 0.0, 100.0, Fd, true, false, false).bRails);

		// Falling towards the atmosphere: the warp shrinks with the time left and returns to 1x.
		const double R0 = H.Env.Radius + 200000.0;
		const KinematicState Hop{{R0, 0, 0}, {0, CircularSpeed(H.Mu, R0) * 0.9, 0}};
		const std::vector<ConicPatch> P = PredictTrajectory(S, 0, Hop, 0.0);
		const double TEntry = P.empty() ? 0.0 : P[0].EndTime;
		const WarpDecision Far = DecideWarp(S, 0, Hop, 0.0, 100000.0, Fd, true, false, false);
		R.True("far from entry: capped below the request", Far.Warp < 100000.0 && Far.Warp * Fd * 4.0 <= TEntry + 1e-6);
		const KinematicState Near = Propagate(Hop, H.Mu, TEntry - 1.0);
		const WarpDecision Close = DecideWarp(S, 0, Near, TEntry - 1.0, 1000.0, Fd, true, false, false);
		R.True("one second before entry: back to 1x physics", !Close.bRails && Close.Warp == 1.0);
		R.True("warp level index", WarpLevelIndex(1000.0) == 6 && WarpLevelIndex(3.0) == 1);
	}

	inline void EntryHeating(Reporter& R)
	{
		R.Near("vacuum: no heating", ComputeEntry(0.0, 7000.0).HeatFlux, 0.0);
		const EntryReadout E = ComputeEntry(0.01, 2000.0, 0.5);
		R.Near("Sutton-Graves at rho 0.01, 2 km/s (rel)", RelErr(E.HeatFlux, SuttonGravesK * std::sqrt(0.02) * 8.0e9), 1e-12);
		R.True("plasma glow grows with speed", ComputeEntry(0.005, 2500.0).Plasma > ComputeEntry(0.005, 1500.0).Plasma);
		R.True("slow flight: no blackout", !ComputeEntry(1.225, 100.0).bBlackout);
		R.True("fast entry: blackout", ComputeEntry(0.01, 2500.0).bBlackout);
	}

	// --- The whole trip -----------------------------------------------------------------------------

	struct MissionShip
	{
		int Body = 0;
		KinematicState Local;      // rotating frame of Body
		double T = 0.0;
		double DeltaV = 0.0;       // m/s spent by the drive (burns + guidance)
		int Handoffs = 0;
	};

	constexpr double MissionDt = 1.0 / 120.0;
	constexpr double DriveAccel = 2.5 * 9.80665;

	inline FrameState MissionFrame(const StarSystem& S, const MissionShip& M) { return S.BodyFrame(M.Body, M.T); }
	inline KinematicState MissionBci(const StarSystem& S, const MissionShip& M) { return FrameLocalToBci(MissionFrame(S, M), M.Local); }
	inline void SetBci(const StarSystem& S, MissionShip& M, const KinematicState& Bci) { M.Local = BciToFrameLocal(MissionFrame(S, M), Bci); }

	/** One physics step with a commanded acceleration given in BCI axes (clamped to the drive). */
	inline void MissionStep(const StarSystem& S, MissionShip& M, DVec3 CmdBci, double DragPerRho = 0.0, double* OutPlasma = nullptr)
	{
		const double A = CmdBci.Length();
		if (A > DriveAccel) { CmdBci = CmdBci * (DriveAccel / A); }
		const FrameState F = MissionFrame(S, M);
		const BodyEnvironmentModel& Env = S.Body(M.Body).Env;
		const DVec3 Spin = F.Orientation.Unrotate(F.AngularVelocity);
		DVec3 Drag;
		if (DragPerRho > 0.0)
		{
			const double Rho = Env.AirDensity(M.Local.Position);
			const double V = M.Local.Velocity.Length();
			Drag = M.Local.Velocity * (-0.5 * Rho * V * DragPerRho);
			if (OutPlasma) { *OutPlasma = ComputeEntry(Rho, V).Plasma; }
		}
		StepRotating(M.Local, Env, Spin, F.Orientation.Unrotate(CmdBci), Drag, MissionDt);
		M.T += MissionDt;
		M.DeltaV += CmdBci.Length() * MissionDt;
	}

	/** Guided ascent from the surface to a circular orbit of radius Target. Returns false on timeout. */
	inline bool MissionAscent(const StarSystem& S, MissionShip& M, double Target)
	{
		const BodyDef& B = S.Body(M.Body);
		const double Mu = B.Mu;
		enum { Boost, Coast, Circularize } Phase = Boost;
		for (int I = 0; I < 120 * 3600; ++I)
		{
			const KinematicState Bci = MissionBci(S, M);
			const OrbitDescription O = DescribeOrbit(Bci, Mu);
			const DVec3 Up = Bci.Position.Normalized();
			const double Alt = Bci.Position.Length() - B.Env.Radius;
			DVec3 Cmd;
			if (Phase == Boost)
			{
				if (O.IsClosed() && O.ApoapsisRadius >= Target)
				{
					Phase = Coast;
					continue;
				}
				// Gravity turn: vertical, then pitch over towards the inertial prograde horizon by ~70 km.
				DVec3 East = Cross(S.BodyFrame(M.Body, M.T).AngularVelocity.Normalized(), Up);
				if (B.Spin.RotationPeriod > 1.0e6 || East.LengthSquared() < 1e-6) { East = Cross(DVec3{0, 0, 1}, Up); }
				DVec3 Horizontal = Bci.Velocity - Up * Dot(Bci.Velocity, Up);
				Horizontal = Horizontal.Length() > 50.0 ? Horizontal.Normalized() : East.Normalized();
				const double Pitch = ClampD(Alt / 70000.0, 0.0, 1.0) * (Pi * 0.5 * 0.92);
				Cmd = (Up * std::cos(Pitch) + Horizontal * std::sin(Pitch)) * DriveAccel;
			}
			else if (Phase == Coast)
			{
				if (O.RadialSpeed <= 0.0 || (O.IsClosed() && O.TimeToApoapsis < 15.0))
				{
					Phase = Circularize;
				}
			}
			else
			{
				const DVec3 Need = CircularizeDeltaV(Bci, Mu);
				if (Need.Length() < 0.05 && O.Eccentricity < 0.01)
				{
					return true;
				}
				Cmd = Need / MissionDt; // clamped to the drive
			}
			MissionStep(S, M, Cmd);
		}
		return false;
	}

	/** Powered descent from orbit to a gentle touchdown (velocity-tracking guidance in the body frame). */
	inline bool MissionLand(const StarSystem& S, MissionShip& M, double* OutTouchdownSpeed, double DragPerRho = 0.0)
	{
		const BodyDef& B = S.Body(M.Body);
		for (int I = 0; I < 120 * 7200; ++I)
		{
			const DVec3 Up = M.Local.Position.Normalized();
			const double H = M.Local.Position.Length() - B.Env.Radius;
			if (H <= 0.5)
			{
				*OutTouchdownSpeed = M.Local.Velocity.Length();
				M.Local.Velocity = {};
				return true;
			}
			// Desired: no horizontal motion, sink rate sqrt(2 a h) capped, 1.5 m/s at the bottom.
			const double Sink = ClampD(std::sqrt(2.0 * 0.4 * DriveAccel * (H > 0.0 ? H : 0.0)), 1.5, 600.0);
			const DVec3 VWant = Up * -Sink;
			const FrameState F = MissionFrame(S, M);
			const DVec3 GLocal = B.Env.Gravity(M.Local.Position);
			// Feed-forward the profile's own deceleration (d/dt sqrt(2 a h) = a while on it), so the
			// first-order tracker has no steady lag; then 1 s velocity tracking and gravity cancel.
			// Scaled by how much of the profile's sink rate we actually have, so a ship hovering
			// above the profile is not held up by it.
			const double SinkNow = -Dot(M.Local.Velocity, Up);
			const double ProfileAccel = (Sink > 1.5 && Sink < 600.0) ? 0.4 * DriveAccel * ClampD(SinkNow / Sink, 0.0, 1.0) : 0.0;
			const DVec3 CmdLocal = (VWant - M.Local.Velocity) * 1.0 + Up * ProfileAccel - GLocal;
			// Never push towards the ground: gravity (and drag) do the falling for free.
			const double Down = Dot(CmdLocal, Up);
			const DVec3 Thrust = Down < 0.0 ? CmdLocal - Up * Down : CmdLocal;
			MissionStep(S, M, F.Orientation.Rotate(Thrust), DragPerRho);
		}
		return false;
	}

	/**
	 * Coast on rails until T1, handing the ship between SOIs through the rotating frames exactly as
	 * UAVFrameSubsystem does (1 % hysteresis). Steps shrink near any SOI boundary like a warp frame
	 * would. Returns early right after a handoff (the autopilot reacts to it).
	 */
	inline void MissionCoast(const StarSystem& S, MissionShip& M, double T1, double MaxStep = 120.0)
	{
		const double H = 0.01;
		while (M.T < T1)
		{
			const KinematicState Now = MissionBci(S, M);
			const double V = Now.Velocity.Length() + 1.0;
			double Gap = M.Body >= 0 ? S.Body(M.Body).SoiRadius * (1.0 + H) - Now.Position.Length() : Infinity;
			for (int K : S.Children(M.Body))
			{
				const KinematicState C = S.StateInParent(K, M.T);
				Gap = std::fmin(Gap, (Now.Position - C.Position).Length() - S.Body(K).SoiRadius * (1.0 - H));
			}
			const double Dt = std::fmin(std::fmin(MaxStep, std::fmax(0.25, 0.25 * Gap / V)), T1 - M.T);
			const KinematicState Bci = Propagate(Now, S.Body(M.Body).Mu, Dt);
			M.T += Dt;
			SetBci(S, M, Bci);
			const int Next = S.DominantBody(M.Body, Bci.Position, M.T, H);
			if (Next != M.Body && Next >= 0)
			{
				// Exactly what UAVFrameSubsystem::HandoffInternal does to every anchor.
				M.Local = TransferState(M.Local, S.BodyFrame(M.Body, M.T), S.BodyFrame(Next, M.T));
				M.Body = Next;
				++M.Handoffs;
				return;
			}
		}
	}

	/** Run the rails autopilot to an orbit around Target, coasting between its actions. */
	inline bool MissionAutopilot(const StarSystem& S, MissionShip& M, int Target, double Altitude, std::string& OutStatus)
	{
		Autopilot AP;
		AP.Start(Target, Altitude);
		for (int I = 0; I < 10000 && AP.IsActive(); ++I)
		{
			const AutopilotOutput O = AP.Update(S, M.Body, MissionBci(S, M), M.T);
			if (O.bSetState)
			{
				SetBci(S, M, O.State);
				M.DeltaV += O.BurnDeltaV;
			}
			if (AP.IsActive())
			{
				// A warp frame never lands exactly on the action time: overshoot a little, the
				// autopilot applies burns retroactively.
				MissionCoast(S, M, std::fmin(O.NextActionTime + 0.37, M.T + 86400.0));
			}
		}
		OutStatus = AP.Status;
		return AP.Phase == AutopilotPhase::Done;
	}

	inline void ApplyBurn(const StarSystem& S, MissionShip& M, const DVec3& DvBci)
	{
		KinematicState Bci = MissionBci(S, M);
		Bci.Velocity += DvBci;
		SetBci(S, M, Bci);
		M.DeltaV += DvBci.Length();
	}

	inline void MissionRoundTrip(Reporter& R)
	{
		const StarSystem S = MakeDefaultSystem();
		const int Home = 0, Moon = 1;
		const BodyDef& H = S.Body(Home);
		const BodyDef& Mo = S.Body(Moon);
		const double HomeOrbit = H.Env.Radius + 200000.0;
		const double MoonOrbit = Mo.Env.Radius + 50000.0;

		// 1. On the ground at the home planet's equator, at rest in the rotating frame.
		MissionShip M;
		M.Body = Home;
		M.T = 3600.0;
		M.Local = {{H.Env.Radius + 2.0, 0.0, 0.0}, {}};

		// 2. Ascent to a 200 km orbit.
		const bool bUp = MissionAscent(S, M, HomeOrbit);
		const OrbitDescription O1 = DescribeOrbit(MissionBci(S, M), H.Mu);
		R.True("mission: ascent reaches orbit", bUp);
		R.Near("mission: home orbit altitude (m)", std::fabs(O1.SemiMajorAxis - HomeOrbit), 5000.0);
		R.True("mission: home orbit above the atmosphere", O1.PeriapsisRadius > H.SafeRadius());

		// 3. Autopilot to the moon on rails: burn, frame handoff, trim, circularise at periapsis.
		std::string Status;
		R.True("mission: autopilot to the Moon", MissionAutopilot(S, M, Moon, MoonOrbit - Mo.Env.Radius, Status));
		R.True("mission: handed off to the Moon", M.Body == Moon && M.Handoffs == 1);
		const OrbitDescription O2 = DescribeOrbit(MissionBci(S, M), Mo.Mu);
		R.Near("mission: lunar orbit radius (m)", std::fabs(O2.SemiMajorAxis - MoonOrbit), 1000.0);
		R.Near("mission: circular lunar orbit", O2.Eccentricity, 1e-6);
		// Kanpeki playtest: the arrival was over the night side and the Moon was invisible.
		const double SunCos = SunBelow(S, Moon, MissionBci(S, M), M.T);
		char Lit[96];
		std::snprintf(Lit, sizeof(Lit), "mission: arrives over the Moon's day side (cos zenith %.2f)", SunCos);
		R.True(Lit, SunCos > 0.15);

		// 4. Land on the moon, lift off again.
		double Touch = 1e9;
		R.True("mission: lunar landing", MissionLand(S, M, &Touch));
		R.Near("mission: lunar touchdown speed (m/s, gear crash speed is 6)", Touch, 4.0);
		R.True("mission: lunar ascent", MissionAscent(S, M, MoonOrbit));

		// 5. Autopilot back to a 200 km home orbit.
		R.True("mission: autopilot home", MissionAutopilot(S, M, Home, HomeOrbit - H.Env.Radius, Status));
		R.True("mission: handed back to HomePlanet", M.Body == Home && M.Handoffs == 2);
		const OrbitDescription O3 = DescribeOrbit(MissionBci(S, M), H.Mu);
		R.Near("mission: home orbit radius after return (m)", std::fabs(O3.SemiMajorAxis - HomeOrbit), 1000.0);
		R.True("mission: home orbit above the atmosphere after return", O3.PeriapsisRadius > H.SafeRadius());

		// 6. De-orbit, coast to the atmosphere, re-enter with drag through the blackout, land.
		{
			const KinematicState Bci = MissionBci(S, M);
			const double Rp = H.Env.Radius + 25000.0;
			const double R0 = Bci.Position.Length();
			const double VNeed = VisViva(H.Mu, R0, 0.5 * (R0 + Rp));
			ApplyBurn(S, M, Bci.Velocity.Normalized() * (VNeed - Bci.Velocity.Length()));
		}
		const std::vector<ConicPatch> Fall = PredictTrajectory(S, Home, MissionBci(S, M), M.T);
		R.True("mission: de-orbit falls into the atmosphere", !Fall.empty() && Fall[0].EndReason == PatchEnd::AtmosphereEntry);
		MissionCoast(S, M, Fall.empty() ? M.T : Fall[0].EndTime);
		const double DragPerRho = 1.0 / 300.0; // Cd A / m for a 300 kg/m^2 ballistic coefficient
		double MaxPlasma = 0.0, Plasma = 0.0;
		for (int I = 0; I < 120 * 3600 && M.Local.Velocity.Length() > 250.0; ++I)
		{
			MissionStep(S, M, {}, DragPerRho, &Plasma);
			MaxPlasma = std::fmax(MaxPlasma, Plasma);
		}
		R.True("mission: entry slowed below 250 m/s above the ground", M.Local.Position.Length() - H.Env.Radius > 2000.0);
		R.True("mission: plasma blackout during entry", MaxPlasma >= 0.6);
		R.True("mission: home landing", MissionLand(S, M, &Touch, DragPerRho));
		R.Near("mission: home touchdown speed (m/s, gear crash speed is 6)", Touch, 4.0);
		R.True("mission: delta-v budget under 9 km/s", M.DeltaV < 9000.0);
		std::printf("      mission: %.1f days, %d handoffs, delta-v %.0f m/s, peak plasma %.2f\n", (M.T - 3600.0) / 86400.0, M.Handoffs, M.DeltaV, MaxPlasma);
	}

	// --- Wormhole jump arrival ---------------------------------------------------------------------

	inline void WormholeArrival(Reporter& R)
	{
		const StarSystem Sys = MakeDefaultSystem();
		const double T = 123456.0;
		// Axes helper is a proper rotation.
		const DQuat Q = QuatFromAxes({0.0, 1.0, 0.0}, {-1.0, 0.0, 0.0}, {0.0, 0.0, 1.0});
		R.Near("Jump: axes -> quaternion maps body X", (Q.Rotate({1.0, 0.0, 0.0}) - DVec3{0.0, 1.0, 0.0}).Length(), 1e-12);
		R.Near("Jump: axes -> quaternion maps body Y", (Q.Rotate({0.0, 1.0, 0.0}) - DVec3{-1.0, 0.0, 0.0}).Length(), 1e-12);

		const DVec3 HomePos = Sys.StateInSystem(0, T).Position;
		const DVec3 From = HomePos + DVec3{0.0, 0.0, 700000.0};
		bool bAll = true, bSafe = true, bInside = true, bDay = true, bNose = true, bUp = true, bView = true, bHold = true;
		double MaxG = 0.0;
		for (int I = 0; I < Sys.NumBodies(); ++I)
		{
			const JumpArrival A = PlanJumpArrival(Sys, I, From, T);
			const BodyDef& B = Sys.Body(I);
			bAll = bAll && A.bValid && A.Body == I;
			const double Radius = B.Env.Radius + A.Altitude;
			bSafe = bSafe && Radius > B.SafeRadius() + 29999.0;
			bInside = bInside && Radius < 0.5 * B.SoiRadius + 1.0;
			// Frame-local and System agree.
			const FrameState F = Sys.BodyFrame(I, T);
			const DVec3 Sys2 = F.Origin + F.Orientation.Rotate(A.PositionLocal);
			bAll = bAll && (Sys2 - A.PositionSystem).Length() < 1e-3 * Radius * 1e-6 + 1.0;
			// Day side, offset from the sub-solar point by the sunward angle.
			const DVec3 Dir = (A.PositionSystem - F.Origin).Normalized();
			bDay = bDay && std::fabs(std::acos(Dot(Dir, A.SunDirectionSystem)) - JumpParams().SunwardAngle) < 1e-6;
			// Nose at the centre, disc up toward north.
			const DVec3 Nose = A.OrientationLocal.Rotate({1.0, 0.0, 0.0});
			const DVec3 Top = A.OrientationLocal.Rotate({0.0, 0.0, 1.0});
			bNose = bNose && Dot(Nose, A.PositionLocal.Normalized() * -1.0) > 1.0 - 1e-9;
			bUp = bUp && std::fabs(Dot(Top, Nose)) < 1e-9 && Top.Z > 0.0;
			// The body fills a big part of a 90 deg view (60..90 deg across).
			const double Across = 2.0 * std::asin(B.Env.Radius / Radius) * 180.0 / Pi;
			bView = bView && Across > 50.0 && Across < 90.0;
			const double G = B.Mu / (Radius * Radius);
			MaxG = G > MaxG ? G : MaxG;
			std::printf("  jump to %-11s alt %7.0f km, disc %4.1f deg, g %.2f m/s^2, %.3g m away\n", B.Id.c_str(), A.Altitude / 1000.0, Across, G, A.JumpDistance);
		}
		bHold = MaxG < 25.0; // the saucer's field drive (500 m/s^2) holds any of them with ease
		R.True("Jump: every body has a valid arrival", bAll);
		R.True("Jump: arrival is above the air and the peaks (30 km margin)", bSafe);
		R.True("Jump: arrival is well inside the body's SOI", bInside);
		R.True("Jump: arrival on the day side, 35 deg off the sub-solar point", bDay);
		R.True("Jump: nose at the body's centre", bNose);
		R.True("Jump: disc up toward the body's north", bUp);
		R.True("Jump: the body fills 50..90 deg of the view", bView);
		R.True("Jump: arrival gravity is small (hold with the field drive)", bHold);

		// The approach side decides which way the arrival leans; same inputs, same answer.
		const DVec3 Giant = Sys.StateInSystem(3, T).Position;
		const JumpArrival A1 = PlanJumpArrival(Sys, 3, From, T);
		const JumpArrival A2 = PlanJumpArrival(Sys, 3, From, T);
		R.True("Jump: deterministic", A1.PositionSystem.X == A2.PositionSystem.X && A1.PositionSystem.Y == A2.PositionSystem.Y
			&& A1.PositionSystem.Z == A2.PositionSystem.Z);
		const DVec3 Approach = (From - Giant).Normalized();
		const DVec3 Arrive = (A1.PositionSystem - Giant).Normalized();
		R.True("Jump: arrival leans toward the side we came from", Dot(Arrive - A1.SunDirectionSystem * Dot(Arrive, A1.SunDirectionSystem),
			Approach - A1.SunDirectionSystem * Dot(Approach, A1.SunDirectionSystem)) > 0.0);
		// Jumping to the body we are at (from its surface) still comes out in front of it, in space.
		const JumpArrival Self = PlanJumpArrival(Sys, 0, HomePos + DVec3{500000.0, 0.0, 0.0}, T);
		R.True("Jump: to the current body works too (out into space, facing it)", Self.bValid && Self.Altitude > 250000.0);
		R.True("Jump: unknown body is refused", !PlanJumpArrival(Sys, 99, From, T).bValid && !PlanJumpArrival(Sys, -1, From, T).bValid);
	}

	/**
	 * The orbit readout on the Moon (Kanpeki, rockets round 10: the panel read ESCAPE, ECC 1.000 standing
	 * on the Moon and during the landing burn). The tidally locked Moon turns once in 183 h, so a rocket
	 * at rest near a pole (the default spawn direction is +Z, the spin axis) or descending vertically has
	 * an almost radial inertial velocity: DescribeOrbit says Degenerate or, by rounding, Hyperbolic.
	 * The readout must call every bound state closed.
	 */
	inline void MoonReadout(Reporter& R)
	{
		const StarSystem S = MakeDefaultSystem();
		const int Moon = 1;
		const double Mu = S.Bodies[Moon].Mu;
		const double Rb = S.Bodies[Moon].Env.Radius;
		const FrameState F = S.BodyFrame(Moon, 4.0e5);
		struct Case { const char* Name; DVec3 Up; double Agl; double Vv; double Vh; };
		const DVec3 Mid = DVec3{0.6, 0.0, 0.8}.Normalized();
		const Case Cases[] = {
			{"at rest, pole (spawn +Z)",            {0.0, 0.0, 1.0}, 700.0,  0.0, 0.0},
			{"at rest, 0.3 deg from the pole",      DVec3{0.005, 0.0, 1.0}.Normalized(), 700.0, 0.0, 0.0},
			{"at rest, mid latitude",               Mid,             700.0,  0.0, 0.0},
			{"landing burn, vertical at 800 m",     {0.0, 0.0, 1.0}, 800.0, -25.0, 0.0},
			{"landing burn, vertical at 60 m",      {0.0, 0.0, 1.0},  60.0,  -3.0, 0.0},
			{"landing burn, 0.4 m/s drift",         Mid,             300.0, -12.0, 0.4},
			{"lift-off, vertical climb",            {0.0, 0.0, 1.0}, 200.0,  40.0, 0.0},
		};
		bool bAllClosed = true, bEUnder1 = true, bApoSane = true, bSuborbital = true, bTimes = true;
		double RestApoErr = 0.0;
		for (const Case& C : Cases)
		{
			DVec3 East = Cross(DVec3{0.0, 0.0, 1.0}, C.Up);
			East = East.LengthSquared() > 1e-12 ? East.Normalized() : DVec3{1.0, 0.0, 0.0};
			const KinematicState Local{C.Up * (Rb + C.Agl), C.Up * C.Vv + East * C.Vh};
			const KinematicState Bci = FrameLocalToBci(F, Local);
			const OrbitDescription O = DescribeOrbitForReadout(Bci, Mu);
			const bool bOk = O.IsClosed() && O.Eccentricity < 1.0 && std::isfinite(O.Period) && std::isfinite(O.ApoapsisRadius);
			if (!bOk)
			{
				std::printf("    %s: kind %d e %.12f\n", C.Name, static_cast<int>(O.Kind), O.Eccentricity);
			}
			bAllClosed = bAllClosed && O.IsClosed();
			bEUnder1 = bEUnder1 && O.Eccentricity < 1.0;
			bApoSane = bApoSane && std::isfinite(O.ApoapsisRadius) && O.ApoapsisRadius >= O.Radius * (1.0 - 1e-9);
			bSuborbital = bSuborbital && O.PeriapsisRadius < Rb;
			bTimes = bTimes && std::isfinite(O.TimeToApoapsis) && O.TimeToApoapsis >= 0.0 && O.TimeToApoapsis <= O.Period
				&& std::isfinite(O.TimeToPeriapsis) && O.TimeToPeriapsis >= 0.0 && O.TimeToPeriapsis <= O.Period * (1.0 + 1e-12);
			if (C.Vv == 0.0 && C.Vh == 0.0)
			{
				const double E = std::fabs(O.ApoapsisRadius - O.Radius);
				RestApoErr = E > RestApoErr ? E : RestApoErr;
			}
		}
		R.True("Moon readout: every bound state (at rest, landing burn, climb) reads closed", bAllClosed);
		R.True("Moon readout: e stays under 1", bEUnder1);
		R.True("Moon readout: apoapsis finite and not below the ship", bApoSane);
		R.True("Moon readout: periapsis inside the Moon (suborbital)", bSuborbital);
		R.True("Moon readout: times to Ap and Pe finite, within a period", bTimes);
		R.Near("Moon readout: at rest the apoapsis is where it stands", RestApoErr, 1.0);

		// The raw description still calls the pole case degenerate (propagation relies on it), and the
		// readout changes nothing for ordinary or open orbits.
		const KinematicState Pole = FrameLocalToBci(F, KinematicState{DVec3{0.0, 0.0, Rb + 700.0}, DVec3{}});
		R.True("Moon readout: DescribeOrbit itself is unchanged (pole at rest is not closed there)", !DescribeOrbit(Pole, Mu).IsClosed());
		const double Rc = Rb + 60000.0;
		const KinematicState Low{DVec3{Rc, 0.0, 0.0}, DVec3{0.0, std::sqrt(Mu / Rc) * 1.01, 0.0}};
		const OrbitDescription A = DescribeOrbit(Low, Mu), B = DescribeOrbitForReadout(Low, Mu);
		R.Near("Moon readout: an ordinary orbit reads the same", std::fabs(A.ApoapsisRadius - B.ApoapsisRadius) + std::fabs(A.Eccentricity - B.Eccentricity)
			+ std::fabs(A.TimeToApoapsis - B.TimeToApoapsis), 0.0);
		const KinematicState Fast{DVec3{Rc, 0.0, 0.0}, DVec3{0.0, std::sqrt(2.0 * Mu / Rc) * 1.05, 0.0}};
		R.True("Moon readout: above escape speed still reads open", !DescribeOrbitForReadout(Fast, Mu).IsClosed());
	}

	inline void RunAll(Reporter& R)
	{
		MoonReadout(R);
		KeplerBasics(R);
		LambertSolver(R);
		StarSystemRails(R);
		FrameHandoffMatchesRails(R);
		PhysicsMatchesRails(R);
		PatchedConicEvents(R);
		CruiseToDuneWorld(R);
		WarpPolicy(R);
		EntryHeating(R);
		MissionRoundTrip(R);
		WormholeArrival(R);
	}
} // namespace AV::Tests::Orbital
