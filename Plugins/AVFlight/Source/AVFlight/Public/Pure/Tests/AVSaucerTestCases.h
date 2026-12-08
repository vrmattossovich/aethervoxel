// Copyright AetherVoxel. All rights reserved.
//
// AVSaucerTestCases.h — the gas-giant saucer: flight model, fly-by-wire, hull limits, protection.
//
// Run by the same two harnesses as the aircraft cases (Tests/FlightMathTests in CI, and the
// AetherVoxel.Flight.Math automation test). Scenarios fly on the WS0 home planet and on the
// CloudGiant (AVPlanetGen preset values) through AVCore's deep atmosphere and jet streams.

#pragma once

#include "Pure/AVSaucerModel.h"
#include "Pure/AVGasGiantAtmosphere.h"
#include "Pure/AVEnvironmentModel.h"
#include "Pure/Tests/AVCoreTestCases.h" // Reporter, MakeCloudGiantEnvironment

#include <cmath>
#include <cstdio>

namespace AV::Tests::Saucer
{
	using namespace AV::Saucer;
	using AV::Flight::SphereGround;

	constexpr double Dt = 1.0 / 120.0;

	/** One body for the saucer: environment model, optional gas-giant winds, analytic ground. */
	struct SaucerWorld
	{
		BodyEnvironmentModel Model;
		bool bGasGiant = false;
		bool bWind = true;
		GasGiant::Params Gas;
		SphereGround Ground{500000.0};
		bool bHasGround = true;

		SaucerWorld() = default;
		explicit SaucerWorld(const BodyEnvironmentModel& M, bool bGas) : Model(M), bGasGiant(bGas), Ground(M.Radius), bHasGround(!bGas) {}

		SaucerEnvironment At(const DVec3& P, double T) const
		{
			SaucerEnvironment E;
			E.Gravity = Model.Gravity(P);
			E.Density = Model.AirDensity(P);
			E.Pressure = Model.Pressure(P);
			E.Temperature = Model.SeaLevelDensity > 0.0 ? Model.Temperature(P) : 0.0;
			if (bHasGround)
			{
				// Radar altimeter: from the leg pads (2.35 m below the centre) to the sphere.
				E.GroundDistance = P.Length() - Model.Radius - 2.35;
			}
			if (bGasGiant && bWind)
			{
				const GasGiant::Sample S = GasGiant::Evaluate(Gas, Model, P, T);
				E.MeanWind = S.MeanWind;
				E.Wind = S.Wind();
			}
			return E;
		}
		const IGroundQuery* GroundQuery() const { return bHasGround ? &Ground : nullptr; }
	};

	inline SaucerWorld Home() { return SaucerWorld(BodyEnvironmentModel(), false); }
	inline SaucerWorld Giant() { return SaucerWorld(AV::Tests::MakeCloudGiantEnvironment(), true); }

	inline SaucerState MakeOnGround(const SaucerSpec& S, const SaucerWorld& W)
	{
		SaucerState St;
		St.Hull.ShieldEnergy = S.Shield.Capacity;
		St.Position = {W.Model.Radius + RestingHeight(S, W.Model.SurfaceGravity) + 0.02, 0.0, 0.0};
		St.Orientation = AV::Flight::LevelOrientation(St.Position, {0.0, 0.0, 1.0});
		St.Phase = SaucerPhase::Grounded;
		return St;
	}

	/** Level, hovering at Altitude (m above the datum; negative = below a gas giant's deck). */
	inline SaucerState MakeHovering(const SaucerSpec& S, const SaucerWorld& W, double Altitude, double LatDeg = 8.0)
	{
		SaucerState St;
		St.Hull.ShieldEnergy = S.Shield.Capacity;
		const double L = LatDeg * DegToRad;
		St.Position = DVec3{std::cos(L), 0.0, std::sin(L)} * (W.Model.Radius + Altitude);
		St.Orientation = AV::Flight::LevelOrientation(St.Position, {0.0, 0.0, 1.0});
		St.Velocity = W.At(St.Position, 0.0).MeanWind;
		St.LegExtension = 0.0;
		St.Phase = SaucerPhase::Airborne;
		const SaucerEnvironment E = W.At(St.Position, 0.0);
		St.LiftSpool = (S.EmptyMass * E.Gravity.Length() - BuoyancyForce(S, E.Density, E.Gravity.Length())) / S.Drive.MaxLift;
		St.Hull.SkinTemperature = E.Temperature > 300.0 ? E.Temperature : 300.0;
		return St;
	}

	inline void Run(const SaucerSpec& S, const SaucerWorld& W, const SaucerControls& C, SaucerState& St, double Seconds)
	{
		const int N = static_cast<int>(Seconds / Dt + 0.5);
		for (int I = 0; I < N; ++I)
		{
			Step(S, C, W.At(St.Position, St.Time), W.GroundQuery(), Dt, St);
		}
	}

	inline double Altitude(const SaucerWorld& W, const SaucerState& St) { return St.Position.Length() - W.Model.Radius; }
	inline double TiltDeg(const SaucerState& St)
	{
		const double C = Dot(St.Orientation.Rotate({0.0, 0.0, 1.0}), St.Position.Normalized());
		return std::acos(C > 1.0 ? 1.0 : (C < -1.0 ? -1.0 : C)) * RadToDeg;
	}

	// --- Aerodynamics and buoyancy -----------------------------------------------------------------

	inline void DiscAerodynamics(Reporter& R)
	{
		const SaucerSpec S = MakeGasGiantSaucerSpec();
		const double Slope = (LiftCoefficient(S, 4.0 * DegToRad) - LiftCoefficient(S, 2.0 * DegToRad)) / (2.0 * DegToRad);
		R.Near("Saucer: low-AR disc lift slope (per rad)", std::fabs(Slope - S.Aero.CLalpha), 0.05);
		R.True("Saucer: lift is odd in incidence", std::fabs(LiftCoefficient(S, 0.2) + LiftCoefficient(S, -0.2)) < 1e-12);
		R.Near("Saucer: broadside drag of a flat disc", std::fabs(DragCoefficient(S, 90.0 * DegToRad, 0.1) - (S.Aero.CD0 + S.Aero.CDNormal)), 0.01);
		R.True("Saucer: edge-on drag is small", DragCoefficient(S, 0.0, 0.1) < 0.06);

		// Axisymmetric: flying sideways or backwards through the air gives the same forces.
		const SaucerWorld W = Home();
		double Lifts[4];
		for (int K = 0; K < 4; ++K)
		{
			SaucerState St = MakeHovering(S, W, 2000.0);
			const double A = K * 90.0 * DegToRad;
			St.Velocity = St.Orientation.Rotate({60.0 * std::cos(A), 60.0 * std::sin(A), -6.0});
			SaucerControls C;
			C.Assist = SaucerAssist::Direct;
			SaucerDiagnostics D;
			Step(S, C, W.At(St.Position, 0.0), nullptr, Dt, St, &D);
			Lifts[K] = Dot(D.AeroForceFrame, St.Position.Normalized());
		}
		R.True("Saucer: aero lift the same for any heading through the air",
			std::fabs(Lifts[0] - Lifts[1]) < 1e-6 * std::fabs(Lifts[0]) && std::fabs(Lifts[0] - Lifts[2]) < 1e-6 * std::fabs(Lifts[0]) && Lifts[0] > 0.0);

		const SaucerWorld G = Giant();
		const DVec3 Deep{0.0, G.Model.Radius - 60000.0, 0.0};
		const SaucerEnvironment E = G.At(Deep, 0.0);
		R.Near("Saucer: buoyancy = rho V g (N)", std::fabs(BuoyancyForce(S, E.Density, E.Gravity.Length()) - E.Density * S.Hull.Volume * E.Gravity.Length()), 1e-6);
		R.True("Saucer: deep air carries over 15 % of the weight at 60 km", BuoyancyForce(S, E.Density, E.Gravity.Length()) > 0.15 * S.EmptyMass * E.Gravity.Length());
	}

	// --- Fly-by-wire -------------------------------------------------------------------------------

	inline void LiftOffHoverAndLand(Reporter& R)
	{
		const SaucerSpec S = MakeGasGiantSaucerSpec();
		const SaucerWorld W = Home();
		SaucerState St = MakeOnGround(S, W);
		SaucerControls C;
		Run(S, W, C, St, 3.0);
		R.True("Saucer: settles on its three legs", St.LegsOnGround == 3 && !St.bHullContact && St.Phase == SaucerPhase::Grounded);
		R.Near("Saucer: resting height on the legs (m)", std::fabs(Altitude(W, St) - RestingHeight(S, W.Model.SurfaceGravity)), 0.03);
		R.True("Saucer: no drive at rest", St.LiftSpool < 0.01);

		C.Collective = 0.6;
		Run(S, W, C, St, 4.0);
		R.True("Saucer: lifts off on collective", St.Phase == SaucerPhase::Airborne && Altitude(W, St) > 20.0);
		C.Collective = 0.0;
		C.bLegsDown = false;
		Run(S, W, C, St, 4.0);
		const double Hold = Altitude(W, St);
		Run(S, W, C, St, 30.0);
		R.Near("Saucer: altitude hold over 30 s (m)", std::fabs(Altitude(W, St) - Hold), 0.5);
		const DVec3 Up = St.Position.Normalized();
		R.Near("Saucer: no horizontal drift in still air (m/s)", (St.Velocity - Up * Dot(St.Velocity, Up)).Length(), 0.05);
		R.True("Saucer: legs retract in flight", St.LegExtension < 0.01);
		R.Near("Saucer: hovers level (deg)", TiltDeg(St), 0.5);

		// Fly forward at full stick: tilts nose-down into the acceleration, reaches the commanded speed.
		C.Pitch = -1.0;
		Run(S, W, C, St, 6.0);
		const double PeakTilt = TiltDeg(St);
		Run(S, W, C, St, 30.0);
		const DVec3 Fwd = St.Orientation.Rotate({1.0, 0.0, 0.0});
		R.True("Saucer: tilts into the acceleration (< 20 deg)", PeakTilt > 2.0 && PeakTilt <= 20.5);
		R.Near("Saucer: reaches the commanded speed (m/s)", std::fabs(Dot(St.Velocity, Fwd) - S.Fbw.MaxSpeed), 3.0);
		R.Near("Saucer: holds altitude in forward flight (m)", std::fabs(Altitude(W, St) - Hold), 8.0);
		// Stop and land.
		C.Pitch = 0.0;
		Run(S, W, C, St, 25.0);
		R.Near("Saucer: stops when the stick is released (m/s)", St.Velocity.Length(), 0.5);
		C.bLegsDown = true;
		C.Collective = -0.4;
		int Guard = 0;
		while (St.Phase == SaucerPhase::Airborne && Guard++ < 120 * 60)
		{
			Run(S, W, C, St, Dt);
		}
		C.Collective = 0.0;
		Run(S, W, C, St, 5.0);
		R.True("Saucer: lands on its legs without damage", St.Phase == SaucerPhase::Grounded && St.LegsOnGround == 3 && St.Hull.Integrity > 0.999);
		R.True("Saucer: at rest after landing", IsAtRest(St));
	}

	inline void HardLandingDestroys(Reporter& R)
	{
		const SaucerSpec S = MakeGasGiantSaucerSpec();
		const SaucerWorld W = Home();
		SaucerState St = MakeHovering(S, W, 4.0, 0.0);
		St.LegExtension = 1.0;
		St.Velocity = St.Position.Normalized() * -9.0;
		SaucerControls C;
		C.bDriveOn = false;
		Run(S, W, C, St, 2.0);
		R.True("Saucer: a 9 m/s arrival breaks it (impact)", St.Phase == SaucerPhase::Destroyed && St.Hull.Failure == HullFailure::Impact);
	}

	inline void StationAndDriftInJetStream(Reporter& R)
	{
		const SaucerSpec S = MakeGasGiantSaucerSpec();
		const SaucerWorld G = Giant();
		// In the ammonia decks, 3 km above the datum at 8 deg: a ~110 m/s jet.
		SaucerState St = MakeHovering(S, G, 3000.0, 8.0);
		St.Velocity = {}; // start station-keeping, at rest over the rotating frame
		SaucerControls C;
		C.bLegsDown = false;
		const DVec3 Start = St.Position;
		Run(S, G, C, St, 60.0);
		const double Wind = G.At(St.Position, St.Time).MeanWind.Length();
		R.True("Saucer: the ammonia-deck jet is strong (> 80 m/s)", Wind > 80.0);
		R.True("Saucer: Station holds position against the jet (< 150 m in 60 s)", (St.Position - Start).Length() < 150.0);
		R.True("Saucer: Station keeps the hull intact in the decks", St.Hull.Integrity > 0.999 && St.Phase == SaucerPhase::Airborne);
		R.True("Saucer: leans into the wind but stays controllable (< 25 deg)", TiltDeg(St) < 25.0);

		// Drift: ride the jet. Airspeed stays near zero (only gusts), ground speed is the jet's.
		C.Assist = SaucerAssist::Drift;
		Run(S, G, C, St, 60.0);
		const SaucerEnvironment E = G.At(St.Position, St.Time);
		R.Near("Saucer: Drift rides the mean wind (m/s)", (St.Velocity - E.MeanWind).Length(), 8.0);
		R.True("Saucer: Drift ground speed is the jet's", St.Velocity.Length() > 0.8 * E.MeanWind.Length());
	}

	inline void DiveThroughTheLayers(Reporter& R)
	{
		const SaucerSpec S = MakeGasGiantSaucerSpec();
		SaucerWorld G = Giant();
		G.bWind = false; // the hull test: winds would only add noise

		// Descend at full collective from the water clouds until the hull gives up. (Sinking through
		// the deep air is slow, ~10 m/s at 70 km, like a submarine: the deep layers are an expedition.)
		SaucerState Dv = MakeHovering(S, G, -50000.0);
		SaucerControls Down;
		Down.bLegsDown = false;
		Down.Collective = -1.0;
		double Caution = 0.0;
		for (int I = 0; I < 120 * 60 * 90 && Dv.Phase != SaucerPhase::Destroyed; ++I)
		{
			Step(S, Down, G.At(Dv.Position, Dv.Time), nullptr, Dt, Dv);
			if (Caution == 0.0 && Dv.Hull.Caution())
			{
				Caution = -Altitude(G, Dv);
			}
		}
		const double Bare = -Altitude(G, Dv);
		std::printf("  saucer dive: caution at %.1f km, hull fails at %.1f km (%s, %.0f bar, %.0f K) after %.0f s\n", Caution / 1000.0,
			Bare / 1000.0, FailureName(Dv.Hull.Failure), G.Model.Pressure(Dv.Position) / 1e5, G.Model.Temperature(Dv.Position), Dv.Time);
		R.True("Saucer: caution well before the hull fails", Caution > 0.0 && Caution < Bare - 3000.0);
		R.True("Saucer: unshielded hull fails in the deep atmosphere (70-90 km)", Bare > 70000.0 && Bare < 90000.0);

		// Below the bare rating (85 km, ~150 bar, ~600 K): the shield holds the hull for minutes.
		auto Hold = [&](bool bShield)
		{
			SaucerState St = MakeHovering(S, G, -85000.0);
			SaucerControls C;
			C.bLegsDown = false;
			C.bShield = bShield;
			Run(S, G, C, St, 180.0);
			return St;
		};
		const SaucerState HBare = Hold(false), HShield = Hold(true);
		R.True("Saucer: without the shield the hull fails at 85 km within 3 min", HBare.Phase == SaucerPhase::Destroyed);
		R.True("Saucer: with the shield it holds 3 min at 85 km", HShield.Phase != SaucerPhase::Destroyed && HShield.Hull.PressureStress < 1.0);

		// Hovering in the water clouds (25 km, ~10 bar, ~295 K): indefinitely safe.
		SaucerState St = MakeHovering(S, G, -25000.0);
		SaucerControls C;
		C.bLegsDown = false;
		Run(S, G, C, St, 120.0);
		R.True("Saucer: holds in the water clouds indefinitely", St.Hull.Integrity > 0.999 && St.Hull.MaxStress() < 0.85);
		R.Near("Saucer: altitude hold in dense air (m)", std::fabs(Altitude(G, St) + 25000.0), 2.0);
		R.Near("Saucer: cabin stays at 1 atm (Pa)", std::fabs(St.Hull.CabinPressure - 101325.0), 1e-6);
	}

	inline void HeatSoakAndShieldEnergy(Reporter& R)
	{
		const SaucerSpec S = MakeGasGiantSaucerSpec();
		SaucerWorld G = Giant();
		G.bWind = false;
		// Park in hot deep air (82 km, ~600 K) with a cool skin: it soaks toward the gas temperature.
		auto Soak = [&](bool bShield, double Seconds)
		{
			SaucerState St = MakeHovering(S, G, -82000.0);
			St.Hull.SkinTemperature = 300.0;
			SaucerControls C;
			C.bShield = bShield;
			C.bLegsDown = false;
			Run(S, G, C, St, Seconds);
			return St;
		};
		const SaucerState Bare = Soak(false, 60.0);
		const SaucerState Shielded = Soak(true, 60.0);
		std::printf("  saucer soak 60 s at 82 km (%.0f K gas): skin %.0f K bare, %.0f K shielded\n",
			G.Model.Temperature(Bare.Position), Bare.Hull.SkinTemperature, Shielded.Hull.SkinTemperature);
		R.True("Saucer: skin soaks toward the hot gas", Bare.Hull.SkinTemperature > 420.0);
		R.True("Saucer: the shield slows the heat soak", Shielded.Hull.SkinTemperature < Bare.Hull.SkinTemperature - 60.0);
		R.Near("Saucer: shield energy drains at its rated power (J)",
			std::fabs((S.Shield.Capacity - Shielded.Hull.ShieldEnergy) - S.Shield.Drain * 60.0), S.Shield.Drain * Dt * 2.0);

		// An empty shield drops, and recharges once off.
		SaucerState St = MakeHovering(S, G, -20000.0);
		St.Hull.ShieldEnergy = S.Shield.Drain * 2.0;
		SaucerControls C;
		C.bShield = true;
		C.bLegsDown = false;
		Run(S, G, C, St, 3.0);
		R.True("Saucer: shield trips when its energy runs out (and stays off)", !St.Hull.bShieldActive && St.Hull.bShieldTripped);
		C.bShield = false;
		const double Before = St.Hull.ShieldEnergy;
		Run(S, G, C, St, 10.0);
		R.Near("Saucer: shield recharges when off (J)", std::fabs(St.Hull.ShieldEnergy - Before - S.Shield.Recharge * 10.0), S.Shield.Recharge * Dt * 2.0);
		C.bShield = true;
		Run(S, G, C, St, Dt);
		R.True("Saucer: switching it off and on re-arms the shield", St.Hull.bShieldActive);

		// Entry: a 5 km/s plunge into thin upper air heats the skin, but the heat sink copes.
		SaucerState E = MakeHovering(S, G, 140000.0);
		E.Velocity = E.Orientation.Rotate({5000.0, 0.0, -300.0});
		E.Hull.SkinTemperature = 300.0;
		SaucerControls Coast;
		Coast.bDriveOn = false;
		Coast.Assist = SaucerAssist::Direct;
		Coast.bLegsDown = false;
		double PeakFlux = 0.0;
		for (int I = 0; I < 120 * 20; ++I)
		{
			Step(S, Coast, G.At(E.Position, E.Time), nullptr, Dt, E);
			PeakFlux = std::fmax(PeakFlux, E.Hull.EntryHeatFlux);
		}
		R.True("Saucer: entry heating is real (Sutton-Graves > 1 kW/m2)", PeakFlux > 1000.0);
		R.Near("Saucer: Sutton-Graves formula (W/m2)", std::fabs(EntryHeatFlux(0.01, 4000.0, 7.0) - SuttonGravesK * std::sqrt(0.01 / 7.0) * 6.4e10), 1e-6);
	}

	inline void ImplosionAndLeak(Reporter& R)
	{
		const SaucerSpec S = MakeGasGiantSaucerSpec();
		SaucerWorld G = Giant();
		G.bWind = false;
		// Teleported into the abyss: instant implosion.
		SaucerState St = MakeHovering(S, G, -110000.0);
		SaucerControls C;
		C.bLegsDown = false;
		Run(S, G, C, St, Dt);
		R.True("Saucer: the abyss implodes the hull at once", St.Phase == SaucerPhase::Destroyed && St.Hull.Failure == HullFailure::Implosion);

		// A damaged hull leaks: the cabin equalises with the outside.
		SaucerState L = MakeHovering(S, G, -20000.0);
		L.Hull.Integrity = 0.1;
		Run(S, G, C, L, 20.0);
		R.True("Saucer: a badly damaged hull leaks (cabin pressure rises toward the outside)",
			L.Hull.CabinPressure > 101325.0 + 0.5 * (G.Model.Pressure(L.Position) - 101325.0));
		R.True("Saucer: time-to-failure readout when wearing", TimeToFailure(L) < 0.0 || TimeToFailure(L) > 0.0);
	}

	inline void VacuumAndDirect(Reporter& R)
	{
		const SaucerSpec S = MakeGasGiantSaucerSpec();
		BodyEnvironmentModel Moon;
		Moon.Radius = 150000.0;
		Moon.SurfaceGravity = 1.6;
		Moon.SeaLevelDensity = 0.0;
		SaucerWorld V(Moon, false);
		SaucerState St = MakeHovering(S, V, 5000.0);
		SaucerControls C;
		C.Collective = 0.6; // hover assist still works on an airless world (gravity, no air)
		C.bLegsDown = false;
		Run(S, V, C, St, 5.0);
		R.True("Saucer: flies on an airless moon (field drive)", Altitude(V, St) > 5000.0 && St.Air.Qbar == 0.0);

		// Deep space: no gravity -> body-axis translation; gyros turn it.
		SaucerWorld Space(BodyEnvironmentModel(), false);
		Space.Model.SurfaceGravity = 0.0;
		Space.Model.SeaLevelDensity = 0.0;
		SaucerState D = MakeHovering(S, Space, 1.0e6);
		D.Velocity = {};
		D.LiftSpool = 0.0;
		SaucerControls T;
		T.Pitch = -1.0; // forward
		T.bLegsDown = false;
		Run(S, Space, T, D, 2.0);
		R.True("Saucer: translates forward in space", Dot(D.Velocity, D.Orientation.Rotate({1.0, 0.0, 0.0})) > 5.0);
		T.Pitch = 0.0;
		T.Yaw = 1.0;
		Run(S, Space, T, D, 2.0);
		R.True("Saucer: gyros yaw it in vacuum", D.AngularVelocity.Z > 0.3);
		const double MaxAccel = S.Drive.MaxLift / S.EmptyMass;
		R.True("Saucer: lift drive over 2 g (climbs out of the giant's gravity)", MaxAccel > 2.0 * 9.81);
	}

	inline void TurbulenceControllable(Reporter& R)
	{
		const SaucerSpec S = MakeGasGiantSaucerSpec();
		const SaucerWorld G = Giant();
		// Water-cloud storms at 24 km, Drift mode: the roughest air on the planet.
		double MaxTilt = 0.0, MaxLoad = 0.0;
		int Destroyed = 0;
		for (int Lat = -30; Lat <= 30; Lat += 15)
		{
			SaucerState St = MakeHovering(S, G, -24000.0, Lat);
			SaucerControls C;
			C.Assist = SaucerAssist::Drift;
			C.bLegsDown = false;
			for (int I = 0; I < 120 * 60; ++I)
			{
				Step(S, C, G.At(St.Position, St.Time), nullptr, Dt, St);
				MaxTilt = std::fmax(MaxTilt, TiltDeg(St));
				MaxLoad = std::fmax(MaxLoad, St.Air.LoadFactor);
			}
			Destroyed += St.Phase == SaucerPhase::Destroyed ? 1 : 0;
		}
		std::printf("  saucer storm: max tilt %.1f deg, max load %.2f g\n", MaxTilt, MaxLoad);
		R.True("Saucer: survives a minute in water-cloud storms (5 latitudes)", Destroyed == 0);
		R.True("Saucer: turbulence rocks it but it stays upright (< 35 deg)", MaxTilt < 35.0 && MaxTilt > 0.5);
		R.True("Saucer: storm loads below the structural limit", MaxLoad < S.Hull.MaxLoadFactor);
	}

	inline void Deterministic(Reporter& R)
	{
		const SaucerSpec S = MakeGasGiantSaucerSpec();
		const SaucerWorld G = Giant();
		SaucerState A = MakeHovering(S, G, -15000.0), B = A;
		SaucerControls C;
		C.Pitch = -0.5;
		C.Roll = 0.3;
		C.Collective = -0.2;
		C.bLegsDown = false;
		Run(S, G, C, A, 20.0);
		Run(S, G, C, B, 20.0);
		R.True("Saucer: bit-identical runs", A.Position.X == B.Position.X && A.Position.Y == B.Position.Y && A.Position.Z == B.Position.Z
			&& A.Hull.SkinTemperature == B.Hull.SkinTemperature);
	}

	inline void RunAll(Reporter& R)
	{
		DiscAerodynamics(R);
		LiftOffHoverAndLand(R);
		HardLandingDestroys(R);
		StationAndDriftInJetStream(R);
		DiveThroughTheLayers(R);
		HeatSoakAndShieldEnergy(R);
		ImplosionAndLeak(R);
		VacuumAndDirect(R);
		TurbulenceControllable(R);
		Deterministic(R);
	}
} // namespace AV::Tests::Saucer
