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
		R.True("Saucer: time-to-failure readout when wearing", TimeToFailure(S, L) < 0.0 || TimeToFailure(S, L) > 0.0);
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

	// --- Vector mode: point and go, 45,000 km/h, hold in place --------------------------------------

	inline double AngleDeg(const DVec3& A, const DVec3& B)
	{
		const double L = A.Length() * B.Length();
		const double C = L > 0.0 ? Dot(A, B) / L : 1.0;
		return std::acos(C > 1.0 ? 1.0 : (C < -1.0 ? -1.0 : C)) * RadToDeg;
	}

	inline void VectorEnvelopeAndLadder(Reporter& R)
	{
		const SaucerSpec S = MakeGasGiantSaucerSpec();
		const BodyEnvironmentModel M;
		const double KmH = 1.0 / 3.6;
		R.True("Vector: design ceiling above 30,000 km/h", S.Vector.MaxSpeed > 30000.0 * KmH);
		const SpeedEnvelope Space = VectorEnvelope(S, 0.0, 0.0, 1.0e9, false);
		R.True("Vector: in vacuum the ceiling is the only limit", Space.Reason == SpeedLimit::Design && Space.Speed == S.Vector.MaxSpeed);
		const double Rho0 = M.SeaLevelDensity;
		const SpeedEnvelope Sea = VectorEnvelope(S, Rho0, M.SeaLevelTemperature, 1.0e9, false);
		const SpeedEnvelope SeaShield = VectorEnvelope(S, Rho0, M.SeaLevelTemperature, 1.0e9, true);
		std::printf("  vector envelope: sea level %.0f m/s (%s), shielded %.0f m/s\n", Sea.Speed, SpeedLimitName(Sea.Reason), SeaShield.Speed);
		R.True("Vector: sea-level air limits it to around Mach 1 (drag load)", Sea.Speed > 250.0 && Sea.Speed < 450.0 && Sea.Reason == SpeedLimit::DragLoad);
		R.True("Vector: the shield's field sheath raises the limit", SeaShield.Speed > Sea.Speed);
		const DVec3 Mid{M.Radius + 40000.0, 0.0, 0.0};
		const SpeedEnvelope MidBare = VectorEnvelope(S, M.AirDensity(Mid), M.Temperature(Mid), 1.0e9, false);
		const SpeedEnvelope MidShield = VectorEnvelope(S, M.AirDensity(Mid), M.Temperature(Mid), 1.0e9, true);
		std::printf("  vector envelope at 40 km: %.0f m/s (%s), shielded %.0f m/s (%s)\n", MidBare.Speed, SpeedLimitName(MidBare.Reason), MidShield.Speed, SpeedLimitName(MidShield.Reason));
		R.True("Vector: up high the sheath opens much more speed (x1.4)", MidShield.Speed > 1.4 * MidBare.Speed);
		// Envelope respects the hull: at the capped speed the q̄ and nose heat are inside the limits.
		const double QAtCap = 0.5 * Rho0 * Sea.Speed * Sea.Speed;
		const double HeatAtCap = EntryHeatFlux(Rho0, Sea.Speed, S.Hull.NoseRadius) * S.Hull.NoseArea;
		const double DragGAtCap = QAtCap * S.RefArea() * DragCoefficient(S, 0.0, Sea.Speed / AV::Flight::SpeedOfSound(M.SeaLevelTemperature)) / S.EmptyMass / StandardGravity;
		R.True("Vector: capped speed keeps the drag load below the g limit", DragGAtCap <= S.Hull.MaxLoadFactor * S.Vector.LoadFraction * 1.0001);
		R.True("Vector: capped speed keeps q below the hull limit", QAtCap <= S.Hull.MaxQbar * S.Vector.QbarFraction * 1.0001);
		R.True("Vector: capped speed keeps entry heat inside the cooling", HeatAtCap <= S.Hull.CoolingPower * S.Vector.HeatFraction * 1.0001);
		// High in a home-like atmosphere with the shield on: 30,000 km/h opens up.
		const DVec3 High{M.Radius + 100000.0, 0.0, 0.0};
		const SpeedEnvelope Top = VectorEnvelope(S, M.AirDensity(High), M.Temperature(High), 1.0e9, true);
		R.True("Vector: 30,000+ km/h at 100 km with the shield on", Top.Speed > 30000.0 * KmH);
		const SpeedEnvelope Low = VectorEnvelope(S, 0.0, 0.0, 20.0, false);
		R.True("Vector: terrain limit near the ground", Low.Reason == SpeedLimit::Terrain && std::fabs(Low.Speed - 210.0) < 1e-9);

		// Speed ladder: a tap is fine control, a few seconds reach orbital speed, down snaps to 0.
		double Set = 0.0;
		for (int I = 0; I < 12; ++I) { Set = StepSpeedSetpoint(S.Vector, Set, 1.0, Dt); }
		R.True("Vector: a 0.1 s tap sets a fraction of a m/s", Set > 0.05 && Set < 0.5);
		for (int I = 0; I < 120 * 10; ++I) { Set = StepSpeedSetpoint(S.Vector, Set, 1.0, Dt); }
		R.True("Vector: 10 s of input passes 30,000 km/h", Set > 30000.0 * KmH);
		for (int I = 0; I < 120 * 12; ++I) { Set = StepSpeedSetpoint(S.Vector, Set, -1.0, Dt); }
		R.True("Vector: holding slow-down returns the setpoint to 0", Set == 0.0);
	}

	inline void VectorThirtyThousand(Reporter& R)
	{
		const SaucerSpec S = MakeGasGiantSaucerSpec();
		const SaucerWorld W = Home();
		// 300 km up (above the air), hovering in Station, then Vector at 32,400 km/h along the nose.
		SaucerState St = MakeHovering(S, W, 300000.0, 0.0);
		SaucerControls C;
		C.bLegsDown = false;
		C.bShield = true;
		Run(S, W, C, St, 2.0);
		EnterVector(S, C, St);
		C.TargetSpeed = 9000.0;
		double MaxLoad = 0.0;
		double Reached = -1.0;
		for (int I = 0; I < 120 * 60; ++I)
		{
			Step(S, C, W.At(St.Position, St.Time), W.GroundQuery(), Dt, St);
			MaxLoad = std::fmax(MaxLoad, St.Air.LoadFactor);
			if (Reached < 0.0 && St.Velocity.Length() > 0.99 * 9000.0) { Reached = St.Time; }
		}
		const DVec3 Nose = St.Orientation.Rotate({1.0, 0.0, 0.0});
		std::printf("  vector: 9000 m/s reached in %.1f s, max load %.3f g\n", Reached - 2.0, MaxLoad);
		R.True("Vector: reaches 32,400 km/h in under 40 s", Reached > 0.0 && Reached - 2.0 < 40.0);
		R.Near("Vector: holds the speed setpoint (m/s)", std::fabs(St.Velocity.Length() - 9000.0), 5.0);
		R.True("Vector: flies where the nose points (< 0.5 deg)", AngleDeg(St.Velocity, Nose) < 0.5);
		R.True("Vector: inertial field loads nothing (< 0.05 g felt)", MaxLoad < 0.05);
		R.True("Vector: hull intact at 32,400 km/h in space", St.Hull.Integrity > 0.999 && St.Phase == SaucerPhase::Airborne);

		// Pull the nose up for 10 s: the velocity follows the nose.
		const DVec3 V0 = St.Velocity;
		C.Pitch = 1.0;
		Run(S, W, C, St, 10.0);
		C.Pitch = 0.0;
		Run(S, W, C, St, 6.0);
		const DVec3 Nose2 = St.Orientation.Rotate({1.0, 0.0, 0.0});
		std::printf("  vector: turned %.1f deg at 9 km/s, velocity %.2f deg off the nose\n", AngleDeg(V0, St.Velocity), AngleDeg(St.Velocity, Nose2));
		R.True("Vector: turns at speed (> 15 deg in 10 s)", AngleDeg(V0, St.Velocity) > 15.0);
		R.True("Vector: velocity catches the nose after the turn (< 1 deg)", AngleDeg(St.Velocity, Nose2) < 1.0);
		R.True("Vector: wings stay level through the pitch-up", std::fabs(AV::Flight::ComputeHorizon(St.Position, St.Orientation).Roll) < 2.0 * DegToRad);

		// All stop: setpoint 0, it brakes and then holds a point of the frame in space.
		C.TargetSpeed = 0.0;
		Run(S, W, C, St, 40.0);
		R.True("Vector: all stop from 9 km/s in 40 s", St.Velocity.Length() < 0.5 && St.bPositionHold);
		Run(S, W, C, St, 20.0);
		const DVec3 Held = St.Position;
		Run(S, W, C, St, 60.0);
		R.Near("Vector: hovers in place in space, drift over 60 s (m)", (St.Position - Held).Length(), 0.2);
		R.Near("Vector: at rest relative to the planet (m/s)", St.Velocity.Length(), 0.01);
	}

	inline void VectorSlowAndHover(Reporter& R)
	{
		const SaucerSpec S = MakeGasGiantSaucerSpec();
		const SaucerWorld W = Home();
		// Lift off in Vector from the ground: moving keeps 8 m of clearance.
		SaucerState St = MakeOnGround(S, W);
		SaucerControls C;
		Run(S, W, C, St, 2.0);
		EnterVector(S, C, St);
		Run(S, W, C, St, 2.0);
		R.True("Vector: rests on the legs with setpoint 0", St.Phase == SaucerPhase::Grounded && St.LegsOnGround == 3);
		C.TargetSpeed = 0.3;
		Run(S, W, C, St, 20.0);
		const DVec3 Nose = St.Orientation.Rotate({1.0, 0.0, 0.0});
		const DVec3 Up = St.Position.Normalized();
		R.True("Vector: lifts off to keep its clearance when moving", St.Phase == SaucerPhase::Airborne && Altitude(W, St) > 8.0);
		R.Near("Vector: creeps at 0.3 m/s along the nose (m/s)", std::fabs(Dot(St.Velocity, Nose - Up * Dot(Nose, Up)) - 0.3), 0.02);
		C.TargetSpeed = 0.0;
		Run(S, W, C, St, 10.0);
		const DVec3 Held = St.Position;
		Run(S, W, C, St, 30.0);
		R.Near("Vector: hovers in place 10 m up (m)", (St.Position - Held).Length(), 0.05);
		R.True("Vector: no lift drive used (the field holds it)", std::fabs(St.LiftSpool) < 1e-3);

		// Mode changes do not drop or lurch it.
		const double Alt0 = Altitude(W, St);
		LeaveVector(S, C, St, SaucerAssist::Station);
		Run(S, W, C, St, 3.0);
		R.Near("Vector -> Station: no drop (m)", Altitude(W, St) - Alt0, 0.3);
		EnterVector(S, C, St);
		Run(S, W, C, St, 3.0);
		R.Near("Station -> Vector: no jump (m)", Altitude(W, St) - Alt0, 0.3);
	}

	inline void VectorHoldInJetAndProtection(Reporter& R)
	{
		const SaucerSpec S = MakeGasGiantSaucerSpec();
		const SaucerWorld G = Giant();
		// Holding a point in a 110 m/s jet stream 3 km above the giant's deck.
		SaucerState St = MakeHovering(S, G, 3000.0, 8.0);
		St.Velocity = {};
		SaucerControls C;
		C.bLegsDown = false;
		EnterVector(S, C, St);
		Run(S, G, C, St, 20.0);
		const DVec3 Held = St.Position;
		Run(S, G, C, St, 60.0);
		R.True("Vector: holds a point against the jet and its gusts (< 3 m)", (St.Position - Held).Length() < 3.0);
		R.True("Vector: hull fine while holding in the jet", St.Hull.Integrity > 0.999);

		// Envelope protection in thick air: asks for 9 km/s, gets what the hull allows, survives.
		const SaucerWorld W = Home();
		SaucerState A = MakeHovering(S, W, 2000.0, 0.0);
		SaucerControls P;
		P.bLegsDown = false;
		EnterVector(S, P, A);
		P.TargetSpeed = 9000.0;
		double MaxStress = 0.0;
		for (int I = 0; I < 120 * 60; ++I)
		{
			Step(S, P, W.At(A.Position, A.Time), W.GroundQuery(), Dt, A);
			MaxStress = std::fmax(MaxStress, A.Hull.MaxStress());
		}
		std::printf("  vector protected at 2 km: %.0f m/s (%s), max hull stress %.2f\n", A.Velocity.Length(), SpeedLimitName(A.SpeedCapReason), MaxStress);
		R.True("Vector: protection caps the speed in thick air", A.Velocity.Length() < 1000.0 && A.SpeedCapReason == SpeedLimit::DragLoad);
		R.True("Vector: protected flight keeps every hull stress below its limit", MaxStress < 1.0 && A.Hull.Integrity > 0.999);
		// Protection off: the hull pays for it.
		SaucerState B = MakeHovering(S, W, 2000.0, 0.0);
		SaucerControls U = P;
		EnterVector(S, U, B);
		U.TargetSpeed = 3000.0;
		U.bEnvelope = false;
		double First = -1.0, Lost = -1.0, Quarter = -1.0;
		for (int I = 0; I < 120 * 30; ++I)
		{
			Step(S, U, W.At(B.Position, B.Time), W.GroundQuery(), Dt, B);
			if (First < 0.0 && B.Hull.MaxStress() > 1.05) { First = B.Time; }
			if (Quarter < 0.0 && B.Hull.Integrity < 0.75) { Quarter = B.Time; }
			if (Lost < 0.0 && B.Phase == SaucerPhase::Destroyed) { Lost = B.Time; }
		}
		std::printf("  vector unprotected at 2 km: over the limit at %.1f s, hull 75 %% at %.1f s, lost at %.1f s\n", First, Quarter, Lost);
		R.True("Vector: a hull past its limits leaves 6 s from the first warning, 4 s from the second", Lost < 0.0 || (Lost - First > 6.0 && Lost - Quarter > 4.0));
		R.True("Vector: with protection off, Mach 9 at 2 km wrecks the hull", B.Hull.Integrity < 0.5 || B.Phase == SaucerPhase::Destroyed);
	}

	/**
	 * Full speed near the ground with protection on: neither wind, gusts nor hard turns may wear the hull.
	 * (Played on Kanpeki, 2026-12-26: 10 m/s of headwind took the whole hull in 20 s at 800 km/h, and
	 * turning up at that speed in still air did the same in a few seconds.)
	 */
	inline void VectorProtectedInWindAndTurns(Reporter& R)
	{
		const SaucerSpec S = MakeGasGiantSaucerSpec();
		SaucerWorld W = Home();
		double Worst = 0.0, LeastHull = 1.0, SlowestTurn = 1e9, LeastSpeed = 1e9;
		for (const bool bShield : {false, true})
		{
			for (const double Headwind : {-20.0, 0.0, 10.0, 20.0, 30.0})
			{
				for (int Turn = 0; Turn < 4; ++Turn) // straight, nose up, nose down, yaw
				{
					SaucerState A = MakeHovering(S, W, 4000.0, 0.0);
					SaucerControls C;
					C.bLegsDown = false;
					C.bShield = bShield;
					EnterVector(S, C, A);
					C.TargetSpeed = 3000.0 / 3.6;
					const DVec3 Forward = A.Orientation.Rotate({1.0, 0.0, 0.0});
					DVec3 Before;
					for (int I = 0; I < 120 * 30; ++I)
					{
						SaucerEnvironment E = W.At(A.Position, A.Time);
						const double Gust = 4.0 * (std::sin(A.Time * 3.8) + 0.6 * std::sin(A.Time * 9.2 + 1.0));
						E.Wind = Forward * (Gust - Headwind) + A.Position.Normalized() * Gust;
						const bool bTurning = A.Time >= 10.0 && A.Time < 13.0;
						C.Pitch = bTurning ? (Turn == 1 ? 1.0 : (Turn == 2 ? -1.0 : 0.0)) : 0.0;
						C.Yaw = bTurning && Turn == 3 ? 1.0 : 0.0;
						if (I == 120 * 10)
						{
							Before = A.Velocity;
							LeastSpeed = std::fmin(LeastSpeed, A.Velocity.Length());
						}
						Step(S, C, E, W.GroundQuery(), Dt, A);
						Worst = std::fmax(Worst, A.Hull.LoadStress);
						if (I == 120 * 13 && Turn > 0)
						{
							SlowestTurn = std::fmin(SlowestTurn, AngleDeg(Before, A.Velocity) / 3.0);
						}
					}
					LeastHull = std::fmin(LeastHull, A.Hull.Integrity);
				}
			}
		}
		std::printf("  vector protected in wind and turns: worst load %.2f of the limit, hull %.3f, slowest %.0f m/s, slowest turn %.1f deg/s\n",
			Worst, LeastHull, LeastSpeed, SlowestTurn);
		R.True("Vector: wind, gusts and hard turns at full speed cost no hull", LeastHull > 0.98 && Worst < 1.2);
		R.True("Vector: protection leaves it fast and able to turn", LeastSpeed > 200.0 && SlowestTurn > 5.0);

		// The limits are the air's: a headwind comes off the ground speed, a tailwind adds to it, and wind through the disc costs some.
		const SpeedEnvelope Still = VectorEnvelope(S, 1.1, 285.0, 1.0e9, false);
		const SpeedEnvelope Head = VectorEnvelope(S, 1.1, 285.0, 1.0e9, false, 20.0);
		const SpeedEnvelope Tail = VectorEnvelope(S, 1.1, 285.0, 1.0e9, false, -20.0);
		const SpeedEnvelope Across = VectorEnvelope(S, 1.1, 285.0, 1.0e9, false, 0.0, 20.0);
		R.Near("Vector: headwind comes off the speed limit (m/s)", std::fabs(Still.Speed - Head.Speed - 20.0), 1e-6);
		R.Near("Vector: tailwind adds to it (m/s)", std::fabs(Tail.Speed - Still.Speed - 20.0), 1e-6);
		R.True("Vector: wind across the disc lowers it", Across.Speed < Still.Speed - 1.0);
		R.True("Vector: a storm faster than the limit leaves a crawl, not a negative speed", VectorEnvelope(S, 60.0, 300.0, 1.0e9, false, 400.0).Speed >= 1.0);
		R.True("Vector: no wind effect in vacuum", VectorEnvelope(S, 0.0, 0.0, 1.0e9, false, 20.0).Reason == SpeedLimit::Design);
	}

	/**
	 * The console's HDG is ComputeHorizon's heading (AVSaucer::UpdateConsole): facing the -Z pole
	 * reads 0 (AV::Geo north), and full right yaw raises the heading (clockwise on screen).
	 */
	inline void ConsoleHeadingFollowsYaw(Reporter& R)
	{
		const SaucerSpec S = MakeGasGiantSaucerSpec();
		const SaucerWorld W = Home();
		SaucerState St = MakeHovering(S, W, 300.0);
		St.Orientation = AV::Flight::LevelOrientation(St.Position, {0.0, 0.0, -1.0});
		const double H0 = AV::Flight::ComputeHorizon(St.Position, St.Orientation).Heading;
		R.Near("Saucer console: facing the -Z pole reads HDG 000", std::fmin(H0, TwoPi - H0), 1e-9);
		SaucerControls C;
		C.Yaw = 1.0;
		Run(S, W, C, St, 2.0);
		double D = AV::Flight::ComputeHorizon(St.Position, St.Orientation).Heading - H0;
		D = D > Pi ? D - TwoPi : (D < -Pi ? D + TwoPi : D);
		char Name[120];
		std::snprintf(Name, sizeof(Name), "Saucer console: 2 s of right yaw raises HDG (turned %+.0f deg)", D / DegToRad);
		R.True(Name, D > 5.0 * DegToRad && D < Pi);
	}

	/** Kanpeki: AV.Saucer.Hover 80 15 climbed to 160 m, then dived into the ground at -28 m/s. The
	 *  flare floor asked for more braking than the vertical loop has, so full collective down from
	 *  150 m or more also hit the ground at ~20 m/s. */
	inline void FlareFromHeight(Reporter& R)
	{
		const SaucerSpec S = MakeGasGiantSaucerSpec();
		const SaucerWorld W = Home();
		bool bAllSoft = true;
		double Worst = 0.0;
		for (const double Start : {80.0, 150.0, 300.0, 390.0})
		{
			SaucerState St = MakeHovering(S, W, Start, 0.0);
			SaucerControls C;
			C.Collective = -1.0;
			C.bLegsDown = true;
			double Vtd = 0.0;
			for (int I = 0; I < 120 * 60 && St.Phase == SaucerPhase::Airborne; ++I)
			{
				Vtd = Dot(St.Velocity, St.Position.Normalized());
				Run(S, W, C, St, Dt);
			}
			const bool bSoft = St.Phase == SaucerPhase::Grounded && St.Hull.Integrity > 0.999;
			bAllSoft = bAllSoft && bSoft;
			Worst = -Vtd > Worst ? -Vtd : Worst;
		}
		R.True("Saucer: full collective down from 80-390 m lands intact (flare within the braking it has)", bAllSoft);
		R.True("Saucer: ...touching down under 2 m/s", Worst < 2.0);
		std::printf("    flare: worst touchdown %.2f m/s\n", Worst);
		R.True("Saucer: the flare limit never needs more than half the vertical acceleration",
			FlareSinkLimit(S.Fbw, 400.0) <= std::sqrt(S.Fbw.TouchdownSink * S.Fbw.TouchdownSink + S.Fbw.MaxVertAccel * 400.0) + 1e-9
			&& std::fabs(FlareSinkLimit(S.Fbw, 0.0) - S.Fbw.TouchdownSink) < 1e-12);

		// The scripted hover's law (AAVSaucer::SetScriptedHover): 0.5 m/s of climb per metre of error.
		SaucerState St = MakeOnGround(S, W);
		SaucerControls C;
		C.bLegsDown = true;
		double MaxAgl = 0.0;
		for (int I = 0; I < 25 * 60; ++I)
		{
			const double Agl = W.At(St.Position, St.Time).GroundDistance;
			MaxAgl = Agl > MaxAgl ? Agl : MaxAgl;
			const double Cmd = 0.5 * (80.0 - Agl) / S.Fbw.MaxClimb;
			C.Collective = Cmd > 1.0 ? 1.0 : (Cmd < -1.0 ? -1.0 : Cmd);
			Run(S, W, C, St, Dt);
		}
		const double EndAgl = W.At(St.Position, St.Time).GroundDistance;
		R.True("Saucer: scripted hover to 80 m settles there (no overshoot past 90 m, ends within 5 m)",
			St.Phase == SaucerPhase::Airborne && MaxAgl < 90.0 && std::fabs(EndAgl - 80.0) < 5.0);
		std::printf("    hover 80 m: peak %.1f m, end %.1f m\n", MaxAgl, EndAgl);
	}

	inline void RunAll(Reporter& R)
	{
		FlareFromHeight(R);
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
		VectorEnvelopeAndLadder(R);
		VectorThirtyThousand(R);
		VectorSlowAndHover(R);
		VectorHoldInJetAndProtection(R);
		VectorProtectedInWindAndTurns(R);
		ConsoleHeadingFollowsYaw(R);
	}
} // namespace AV::Tests::Saucer
