// Copyright AetherVoxel. All rights reserved.
//
// AVStarSystem.h — a star system on Keplerian rails.
//
// Every celestial body follows fixed orbital elements around its parent (the star, or a planet
// for a moon), so its state is a pure function of universal time: no integration, no drift, the
// same answer on every machine and after any time warp. Each body also has a spin (rotating frame
// for terrain and physics), an analytic environment, and a sphere of influence (SOI).
//
// Hierarchy and precision
//   Body states are kept RELATIVE TO THE PARENT and only summed up the chain when a System-frame
//   value is asked for. Relative quantities between two bodies (moon seen from its planet, ship
//   handed from one SOI to another) are summed only up to their common ancestor, so they never
//   carry the 1.5e11 m star distance and keep sub-millimetre precision.
//
// Patched conics
//   Inside a body's SOI only that body's gravity acts (the classic patched-conic model). This is
//   also exactly what the game's physics does: IAVEnvironmentQuery gives the active body's gravity,
//   so a ship integrated at 120 Hz and a ship propagated on rails follow the same conic.

#pragma once

#include "Pure/AVKepler.h"
#include "Pure/AVEnvironmentModel.h"

#include <string>
#include <vector>

namespace AV::Orbital
{
	constexpr double AstronomicalUnit = 1.495978707e11; // m
	constexpr double GravConstant = 6.67430e-11;

	/** Laplace SOI radius: a (m / M)^(2/5), written with gravitational parameters. */
	inline double LaplaceSoi(double SemiMajorAxis, double Mu, double ParentMu)
	{
		return SemiMajorAxis * std::pow(Mu / ParentMu, 0.4);
	}

	/** Altitude where the exponential atmosphere falls below Density (0 when airless). */
	inline double AtmosphereTopAltitude(const BodyEnvironmentModel& Env, double Density = 1e-7)
	{
		if (Env.SeaLevelDensity <= Density || Env.ScaleHeight <= 0.0)
		{
			return 0.0;
		}
		return Env.ScaleHeight * std::log(Env.SeaLevelDensity / Density);
	}

	struct BodyDef
	{
		std::string Id;
		int Parent = -1;                 // index into StarSystem::Bodies; -1 = the star
		OrbitalElements Orbit;           // around the parent
		BodySpin Spin;
		BodyEnvironmentModel Env;        // radius, surface gravity, air
		double Mu = 0.0;                 // G M, from Env (g R^2) unless set explicitly
		double SoiRadius = 0.0;          // computed by Finalize
		double TerrainMaxHeight = 12000.0; // m above Env.Radius: rails and cruise keep clear of it
		double Colour[3] = {0.5, 0.5, 0.5}; // linear RGB for distant impostors and map icons
		bool bSolidSurface = true;

		double AtmosphereTop() const { return AtmosphereTopAltitude(Env); }
		/** Lowest radius at which a ship may coast on rails or cruise: above air and every mountain. */
		double SafeRadius() const
		{
			const double Air = AtmosphereTop();
			return Env.Radius + (Air > TerrainMaxHeight ? Air : TerrainMaxHeight);
		}
	};

	class StarSystem
	{
	public:
		std::string StarId = "Star";
		double StarMu = GravConstant * 1.989e30;
		double StarRadius = 6.96e8;
		std::vector<BodyDef> Bodies;

		int Find(const std::string& Id) const
		{
			for (size_t I = 0; I < Bodies.size(); ++I)
			{
				if (Bodies[I].Id == Id)
				{
					return static_cast<int>(I);
				}
			}
			return -1;
		}

		int NumBodies() const { return static_cast<int>(Bodies.size()); }
		double ParentMu(int I) const { return Bodies[static_cast<size_t>(I)].Parent < 0 ? StarMu : Bodies[static_cast<size_t>(Bodies[static_cast<size_t>(I)].Parent)].Mu; }
		const BodyDef& Body(int I) const { return Bodies[static_cast<size_t>(I)]; }

		/** Fill Mu from surface gravity and SOI radii from the Laplace rule. Call after editing Bodies. */
		void Finalize()
		{
			for (BodyDef& B : Bodies)
			{
				if (B.Mu <= 0.0)
				{
					B.Mu = B.Env.SurfaceGravity * B.Env.Radius * B.Env.Radius;
				}
			}
			for (size_t I = 0; I < Bodies.size(); ++I)
			{
				BodyDef& B = Bodies[I];
				B.SoiRadius = LaplaceSoi(B.Orbit.SemiMajorAxis, B.Mu, ParentMu(static_cast<int>(I)));
			}
		}

		/** Human-readable problems (empty = valid): ordering, overlapping SOIs, bodies inside bodies. */
		std::vector<std::string> Validate() const
		{
			std::vector<std::string> Errors;
			for (size_t I = 0; I < Bodies.size(); ++I)
			{
				const BodyDef& B = Bodies[I];
				if (B.Parent >= static_cast<int>(I))
				{
					Errors.push_back(B.Id + ": parent must be listed before the body");
					continue;
				}
				if (B.Orbit.Eccentricity < 0.0 || B.Orbit.Eccentricity >= 1.0)
				{
					Errors.push_back(B.Id + ": rails need a closed orbit (0 <= e < 1)");
				}
				if (B.Mu <= 0.0 || B.SoiRadius <= B.Env.Radius * 2.0)
				{
					Errors.push_back(B.Id + ": sphere of influence too small for its radius");
				}
				const double Peri = B.Orbit.SemiMajorAxis * (1.0 - B.Orbit.Eccentricity);
				const double Apo = B.Orbit.SemiMajorAxis * (1.0 + B.Orbit.Eccentricity);
				if (B.Parent >= 0)
				{
					const BodyDef& P = Bodies[static_cast<size_t>(B.Parent)];
					if (Apo + B.SoiRadius > P.SoiRadius)
					{
						Errors.push_back(B.Id + ": orbit leaves its parent's sphere of influence");
					}
					if (Peri - B.SoiRadius < P.SafeRadius())
					{
						Errors.push_back(B.Id + ": sphere of influence dips into the parent's atmosphere");
					}
				}
				else if (Peri - B.SoiRadius < StarRadius * 3.0)
				{
					Errors.push_back(B.Id + ": too close to the star");
				}
				for (size_t J = 0; J < I; ++J)
				{
					const BodyDef& O = Bodies[J];
					if (O.Parent != B.Parent)
					{
						continue;
					}
					const double OPeri = O.Orbit.SemiMajorAxis * (1.0 - O.Orbit.Eccentricity);
					const double OApo = O.Orbit.SemiMajorAxis * (1.0 + O.Orbit.Eccentricity);
					// Siblings' SOI annuli must not overlap, so at most one sibling SOI contains a point.
					if (!(Apo + B.SoiRadius < OPeri - O.SoiRadius || OApo + O.SoiRadius < Peri - B.SoiRadius))
					{
						Errors.push_back(B.Id + ": sphere of influence can overlap " + O.Id + "'s");
					}
				}
			}
			return Errors;
		}

		// --- Rails ---------------------------------------------------------------------------------

		/** Body state relative to its parent (BCI of the parent). */
		KinematicState StateInParent(int I, double T) const
		{
			const BodyDef& B = Body(I);
			return ElementsToState(B.Orbit, ParentMu(I), T);
		}

		/** Body state in the System frame (star at the origin). */
		KinematicState StateInSystem(int I, double T) const
		{
			KinematicState S{};
			for (int C = I; C >= 0; C = Body(C).Parent)
			{
				const KinematicState P = StateInParent(C, T);
				S.Position += P.Position;
				S.Velocity += P.Velocity;
			}
			return S;
		}

		int Depth(int I) const
		{
			int D = 0;
			for (int C = I; C >= 0; C = Body(C).Parent)
			{
				++D;
			}
			return D;
		}

		/**
		 * State of body A's centre relative to body B's centre (non-rotating axes). Index -1 is the
		 * star. Sums only up to the common ancestor.
		 */
		KinematicState RelativeState(int A, int B, double T) const
		{
			KinematicState Sa{}, Sb{};
			int Ca = A, Cb = B;
			int Da = Ca < 0 ? 0 : Depth(Ca);
			int Db = Cb < 0 ? 0 : Depth(Cb);
			auto Climb = [&](int& C, int& D, KinematicState& Acc)
			{
				const KinematicState P = StateInParent(C, T);
				Acc.Position += P.Position;
				Acc.Velocity += P.Velocity;
				C = Body(C).Parent;
				--D;
			};
			while (Da > Db) { Climb(Ca, Da, Sa); }
			while (Db > Da) { Climb(Cb, Db, Sb); }
			while (Ca != Cb) { Climb(Ca, Da, Sa); Climb(Cb, Db, Sb); }
			return {Sa.Position - Sb.Position, Sa.Velocity - Sb.Velocity};
		}

		/** The rotating body frame (relative to the System frame), as UAVFrameSubsystem wants it. */
		FrameState BodyFrame(int I, double T) const
		{
			return MakeBodyFrame(StateInSystem(I, T), Body(I).Spin, T);
		}

		double MuOf(int I) const { return I < 0 ? StarMu : Body(I).Mu; }
		double SoiOf(int I) const { return I < 0 ? Infinity : Body(I).SoiRadius; }
		double RadiusOf(int I) const { return I < 0 ? StarRadius : Body(I).Env.Radius; }

		/** Re-express a ship state relative to body From as a state relative to body To. */
		KinematicState Transfer(const KinematicState& Ship, int From, int To, double T) const
		{
			if (From == To)
			{
				return Ship;
			}
			const KinematicState Rel = RelativeState(From, To, T);
			return {Ship.Position + Rel.Position, Ship.Velocity + Rel.Velocity};
		}

		/**
		 * The body whose SOI a ship (state relative to Current) belongs to: a child of Current whose
		 * SOI it is inside, else Current while inside Current's SOI, else up the chain. Hysteresis H
		 * (fraction) enters at (1-H) SOI and leaves at (1+H) SOI, like UAVFrameSubsystem.
		 */
		int DominantBody(int Current, const DVec3& ShipPos, double T, double H = 0.0) const
		{
			// Leave upwards while outside the current SOI.
			DVec3 P = ShipPos;
			int C = Current;
			while (C >= 0 && P.Length() > SoiOf(C) * (1.0 + H))
			{
				P = P + StateInParent(C, T).Position;
				C = Body(C).Parent;
			}
			// Descend into the innermost child SOI.
			for (bool bDescended = true; bDescended;)
			{
				bDescended = false;
				for (int I = 0; I < NumBodies(); ++I)
				{
					if (Body(I).Parent != C)
					{
						continue;
					}
					const DVec3 Rel = P - StateInParent(I, T).Position;
					if (Rel.Length() < Body(I).SoiRadius * (1.0 - H))
					{
						C = I;
						P = Rel;
						bDescended = true;
						break;
					}
				}
			}
			return C;
		}

		std::vector<int> Children(int Parent) const
		{
			std::vector<int> Out;
			for (int I = 0; I < NumBodies(); ++I)
			{
				if (Body(I).Parent == Parent)
				{
					Out.push_back(I);
				}
			}
			return Out;
		}
	};

	// --- The default system ---------------------------------------------------------------------

	/**
	 * The AetherVoxel home system: six unique worlds (see AVPlanetGen presets).
	 *   HomePlanet  500 km temperate world, 1 AU, 12 h day, 18 deg tilt (identical rails to the WS0
	 *               test system, so day/night and every existing test are unchanged)
	 *   Moon        150 km airless moon, 30,000 km out, e 0.02, 4 deg inclined, tidally locked
	 *   DuneWorld   620 km desert world, 1.24 AU, thin dusty air
	 *   CloudGiant  2,400 km gas giant with floating islands, 2.8 AU
	 *   Cinder      420 km lifeless volcanic world, 0.64 AU, thin toxic CO2/SO2 air
	 *   Rime        260 km lifeless ice moon of CloudGiant, 60,000 km out, tidally locked, thin N2
	 * Bodies 0-3 keep their indices (saves, tests and tours name them).
	 */
	inline StarSystem MakeDefaultSystem()
	{
		StarSystem S;
		const double DegToRad = Pi / 180.0;

		BodyDef Home;
		Home.Id = "HomePlanet";
		Home.Orbit.SemiMajorAxis = 1.496e11; // the WS0 stub's AU
		Home.Spin = {12.0 * 3600.0, 0.0, DQuat::FromAxisAngle({1, 0, 0}, 18.0 * DegToRad)};
		Home.TerrainMaxHeight = 12000.0;
		Home.Colour[0] = 0.18; Home.Colour[1] = 0.32; Home.Colour[2] = 0.55;
		S.Bodies.push_back(Home);

		BodyDef Moon;
		Moon.Id = "Moon";
		Moon.Parent = 0;
		Moon.Orbit.SemiMajorAxis = 3.0e7;
		Moon.Orbit.Eccentricity = 0.02;
		Moon.Orbit.Inclination = 4.0 * DegToRad;
		Moon.Orbit.MeanAnomalyAtEpoch = 1.0;
		Moon.Env.Radius = 150000.0;
		Moon.Env.SurfaceGravity = 1.62;
		Moon.Env.SeaLevelDensity = 0.0;
		Moon.Env.SeaLevelPressure = 0.0;
		Moon.TerrainMaxHeight = 9000.0;
		Moon.Colour[0] = 0.45; Moon.Colour[1] = 0.44; Moon.Colour[2] = 0.42;
		S.Bodies.push_back(Moon);

		BodyDef Dune;
		Dune.Id = "DuneWorld";
		Dune.Orbit.SemiMajorAxis = 1.85e11;
		Dune.Orbit.Eccentricity = 0.04;
		Dune.Orbit.Inclination = 2.0 * DegToRad;
		Dune.Orbit.AscendingNode = 0.7;
		Dune.Orbit.ArgOfPeriapsis = 1.9;
		Dune.Orbit.MeanAnomalyAtEpoch = 0.6;
		Dune.Spin = {20.0 * 3600.0, 0.3, DQuat::FromAxisAngle({1, 0, 0}, 25.0 * DegToRad)};
		Dune.Env.Radius = 620000.0;
		Dune.Env.SurfaceGravity = 7.4;
		Dune.Env.SeaLevelDensity = 0.9;
		Dune.Env.ScaleHeight = 9500.0;
		Dune.Env.SeaLevelPressure = 70000.0;
		Dune.Env.SeaLevelTemperature = 305.0;
		Dune.TerrainMaxHeight = 14000.0;
		Dune.Colour[0] = 0.62; Dune.Colour[1] = 0.45; Dune.Colour[2] = 0.27;
		S.Bodies.push_back(Dune);

		BodyDef Giant;
		Giant.Id = "CloudGiant";
		Giant.Orbit.SemiMajorAxis = 4.2e11;
		Giant.Orbit.Eccentricity = 0.05;
		Giant.Orbit.Inclination = 1.5 * DegToRad;
		Giant.Orbit.AscendingNode = 2.2;
		Giant.Orbit.ArgOfPeriapsis = 0.4;
		Giant.Orbit.MeanAnomalyAtEpoch = 2.5;
		Giant.Spin = {10.0 * 3600.0, 1.1, DQuat::FromAxisAngle({1, 0, 0}, 8.0 * DegToRad)};
		Giant.Env.Radius = 2400000.0;
		Giant.Env.SurfaceGravity = 11.0;
		Giant.Env.SeaLevelDensity = 1.6;
		Giant.Env.ScaleHeight = 27000.0;
		Giant.Env.SeaLevelPressure = 150000.0;
		Giant.Env.SeaLevelTemperature = 260.0;
		Giant.TerrainMaxHeight = 20000.0;
		Giant.bSolidSurface = false;
		Giant.Colour[0] = 0.70; Giant.Colour[1] = 0.62; Giant.Colour[2] = 0.50;
		S.Bodies.push_back(Giant);

		BodyDef Cinder;
		Cinder.Id = "Cinder";
		Cinder.Orbit.SemiMajorAxis = 9.6e10;
		Cinder.Orbit.Eccentricity = 0.07;
		Cinder.Orbit.Inclination = 3.0 * DegToRad;
		Cinder.Orbit.AscendingNode = 4.1;
		Cinder.Orbit.ArgOfPeriapsis = 2.6;
		Cinder.Orbit.MeanAnomalyAtEpoch = 4.0;
		Cinder.Spin = {16.0 * 3600.0, 2.0, DQuat::FromAxisAngle({1, 0, 0}, 6.0 * DegToRad)};
		Cinder.Env.Radius = 420000.0;
		Cinder.Env.SurfaceGravity = 6.8;
		Cinder.Env.SeaLevelDensity = 0.35;
		Cinder.Env.ScaleHeight = 11000.0;
		Cinder.Env.SeaLevelPressure = 30000.0;
		Cinder.Env.SeaLevelTemperature = 330.0;
		Cinder.Env.HeatCapacityRatio = 1.3;
		Cinder.TerrainMaxHeight = 12000.0;
		Cinder.Colour[0] = 0.22; Cinder.Colour[1] = 0.19; Cinder.Colour[2] = 0.17;
		S.Bodies.push_back(Cinder);

		BodyDef Rime;
		Rime.Id = "Rime";
		Rime.Parent = 3; // CloudGiant
		Rime.Orbit.SemiMajorAxis = 6.0e7;
		Rime.Orbit.Eccentricity = 0.01;
		Rime.Orbit.Inclination = 1.0 * DegToRad;
		Rime.Orbit.MeanAnomalyAtEpoch = 2.2;
		Rime.Env.Radius = 260000.0;
		Rime.Env.SurfaceGravity = 1.3;
		Rime.Env.SeaLevelDensity = 0.3;
		Rime.Env.ScaleHeight = 18000.0;
		Rime.Env.SeaLevelPressure = 9000.0;
		Rime.Env.SeaLevelTemperature = 95.0;
		Rime.TerrainMaxHeight = 8000.0;
		Rime.Colour[0] = 0.78; Rime.Colour[1] = 0.84; Rime.Colour[2] = 0.88;
		S.Bodies.push_back(Rime);

		S.Finalize();
		// Tidally locked moon: one turn per orbit (mean motion), near side towards the planet.
		BodyDef& M = S.Bodies[1];
		M.Spin = {OrbitalPeriod(M.Orbit.SemiMajorAxis, S.Bodies[0].Mu), 0.0, DQuat::Identity()};
		// Rime is tidally locked to the giant too (the giant hangs fixed in its sky).
		BodyDef& Ri = S.Bodies[5];
		Ri.Spin = {OrbitalPeriod(Ri.Orbit.SemiMajorAxis, S.Bodies[3].Mu), 0.0, DQuat::Identity()};
		return S;
	}
} // namespace AV::Orbital
