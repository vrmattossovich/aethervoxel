// Copyright AetherVoxel. All rights reserved.
//
// AVFlightSpawnPlanner.h — where to put an aircraft so the player can take off from it.
//
// Pure C++17, no Unreal: the same code runs on a worker thread in the game and in the CI tests.
//
// Why analytic
//   The first spawn search used collision overlaps. Kanpeki round 2 showed why that fails in a
//   forest: vegetation and terrain only get collision in the finest LOD chunks (a few hundred
//   metres), so a far site looked clear because its trees had no collision yet, and a near site
//   was among trees. IAVPlanetSurface::ScatterVegetation is pure: it gives every tree, shrub, rock
//   and crystal that will ever stand in an area, loaded or not. The planner works on that list.
//
// Model
//   Everything happens in a tangent plane at the player (x = right, y = forward, metres). The
//   curvature error over 1 km on a 500 km body is 1 m of height and 0.2 mm of distance, far
//   below the margins used.
//
//   ClearanceMap   2 m raster of "distance to the nearest obstacle edge", capped. Stamping an
//                  obstacle is O(r²); a corridor test samples the centreline only, because a
//                  centreline point with clearance >= w means a disc of radius w around it is
//                  free, and the union of those discs is the corridor (Minkowski sum). One cell
//                  of extra margin absorbs the raster sampling error. Unknown ground (a scatter
//                  tile that crosses a cube-face edge) is stamped as clearance 0.
//   Plan           rings from MinDistance outwards, positions on each ring starting dead ahead
//                  of the player, headings starting at the preferred one. A site must have
//                    * room for the airframe, and ClearRun metres of obstacle-free corridor
//                      ahead (the take-off distance over a 15 m obstacle, plus margin);
//                    * dry, gentle ground for GroundRun metres (the ground roll, plus margin),
//                      no step of more than MaxRise + MaxGrade·s from the site's height.
//                  Ground queries are the expensive part (a planet surface lookup each), so they
//                  are cached on a 5 m lattice and only made for obstacle-clear corridors.
//   EstimateTakeoff flies the real flight model off a flat sphere in the body's gravity and air,
//                  so the run asked for follows the planet: thin air asks for a longer field.
//   Wind           lift-off comes at an airspeed, so a tailwind w makes the wheels run at V + w and
//                  the roll grows as ((V + w) / V)^2. SizeRuns flies EstimateTakeoff in still air and
//                  in the strongest tailwind a heading may have; each heading then asks for the
//                  length in between that its own tailwind needs. The roll is convex in w, so the
//                  straight line between the two is never short. A headwind is not counted on, and
//                  a heading that would need far more ground than still air is refused: the same
//                  strip works from its other end.

#pragma once

#include "Pure/AVFlightModel.h"

#include <cmath>
#include <cstdint>
#include <unordered_map>
#include <vector>

namespace AV::Flight::Spawn
{
	struct Obstacle
	{
		double X = 0.0, Y = 0.0; // tangent plane, metres
		double Radius = 1.0;     // footprint at wing height, metres
	};

	class ClearanceMap
	{
	public:
		/** A square of +-InHalfExtent metres, InCell metres per cell, clearances capped at InCap. */
		void Reset(double InHalfExtent, double InCell = 2.0, double InCap = 16.0)
		{
			Cell = InCell > 0.1 ? InCell : 0.1;
			N = static_cast<int>(std::ceil(2.0 * InHalfExtent / Cell));
			N = N < 1 ? 1 : N;
			HalfExtent = 0.5 * N * Cell;
			Cap = InCap;
			Values.assign(static_cast<size_t>(N) * static_cast<size_t>(N), static_cast<float>(Cap));
		}

		double GetHalfExtent() const { return HalfExtent; }
		double GetCell() const { return Cell; }
		double GetCap() const { return Cap; }

		void AddObstacle(const Obstacle& O)
		{
			const double Reach = O.Radius + Cap;
			int I0, I1, J0, J1;
			if (!CellRange(O.X - Reach, O.Y - Reach, O.X + Reach, O.Y + Reach, I0, J0, I1, J1))
			{
				return;
			}
			for (int J = J0; J <= J1; ++J)
			{
				const double Dy = CentreOf(J) - O.Y;
				for (int I = I0; I <= I1; ++I)
				{
					const double Dx = CentreOf(I) - O.X;
					double D = std::sqrt(Dx * Dx + Dy * Dy) - O.Radius;
					D = D < 0.0 ? 0.0 : D;
					float& V = Values[Index(I, J)];
					if (D < V)
					{
						V = static_cast<float>(D);
					}
				}
			}
		}

		/** Ground nobody could vouch for (no scatter data): treated as solid. */
		void BlockRect(double X0, double Y0, double X1, double Y1)
		{
			int I0, I1, J0, J1;
			if (!CellRange(X0, Y0, X1, Y1, I0, J0, I1, J1))
			{
				return;
			}
			for (int J = J0; J <= J1; ++J)
			{
				for (int I = I0; I <= I1; ++I)
				{
					Values[Index(I, J)] = 0.0f;
				}
			}
		}

		/** Clearance at a point (nearest cell); 0 outside the map. */
		double Clearance(double X, double Y) const
		{
			const int I = static_cast<int>(std::floor((X + HalfExtent) / Cell));
			const int J = static_cast<int>(std::floor((Y + HalfExtent) / Cell));
			if (I < 0 || J < 0 || I >= N || J >= N)
			{
				return 0.0;
			}
			return Values[Index(I, J)];
		}

		/**
		 * How far the corridor of half-width HalfWidth along (DirX, DirY) from (X, Y), starting
		 * Behind metres back, stays clear: Length if all of it, otherwise the distance ahead of
		 * (X, Y) of the first blocked sample (negative if blocked behind the start).
		 */
		double ClearLength(double X, double Y, double DirX, double DirY, double HalfWidth, double Behind, double Length) const
		{
			const double Need = HalfWidth + Cell; // raster sampling margin
			for (double S = -Behind; S <= Length + 1e-9; S += Cell)
			{
				if (Clearance(X + DirX * S, Y + DirY * S) < Need)
				{
					return S;
				}
			}
			return Length;
		}

	private:
		double CentreOf(int I) const { return -HalfExtent + (I + 0.5) * Cell; }
		size_t Index(int I, int J) const { return static_cast<size_t>(J) * static_cast<size_t>(N) + static_cast<size_t>(I); }

		bool CellRange(double X0, double Y0, double X1, double Y1, int& I0, int& J0, int& I1, int& J1) const
		{
			I0 = static_cast<int>(std::floor((X0 + HalfExtent) / Cell));
			J0 = static_cast<int>(std::floor((Y0 + HalfExtent) / Cell));
			I1 = static_cast<int>(std::floor((X1 + HalfExtent) / Cell));
			J1 = static_cast<int>(std::floor((Y1 + HalfExtent) / Cell));
			if (I1 < 0 || J1 < 0 || I0 >= N || J0 >= N)
			{
				return false;
			}
			I0 = I0 < 0 ? 0 : I0;
			J0 = J0 < 0 ? 0 : J0;
			I1 = I1 >= N ? N - 1 : I1;
			J1 = J1 >= N ? N - 1 : J1;
			return true;
		}

		double HalfExtent = 0.0, Cell = 2.0, Cap = 16.0;
		int N = 0;
		std::vector<float> Values;
	};

	/** The ground under a tangent-plane point. */
	struct GroundPoint
	{
		bool bValid = false;    // false: no answer (outside the body's data)
		bool bWater = false;    // under a lake or the sea
		double Height = 0.0;    // metres along the local up, any datum (only differences matter)
		double SlopeDegrees = 0.0;
	};

	struct PlannerSpec
	{
		double MinDistance = 25.0;   // from the player, metres
		double MaxDistance = 600.0;
		double RingStep = 15.0;      // ring spacing and spacing of positions along a ring
		int Headings = 72;           // 5° steps: a 40 m wide clearing is found at any orientation
		double HalfWidth = 10.0;     // half span 5.5 m + 4.5 m (crosswind skid just before lift-off)
		double Behind = 8.0;         // tail and a margin behind the centre of mass
		double ClearRun = 350.0;     // obstacle-free corridor ahead (home: 311 m to 15 m, +10 %)
		double GroundRun = 280.0;    // rollable ground ahead (home: 208 m roll, +30 %)
		double GroundStep = 10.0;
		double MaxSiteSlopeDegrees = 6.0;
		double MaxRunSlopeDegrees = 10.0;
		double MaxRise = 3.0;        // metres of height change allowed at the start of the run...
		double MaxGrade = 0.03;      // ...growing by this per metre along it
		int MaxGroundQueries = 30000;
		int MaxSites = 8;

		// Wind (SizeRuns fills these in). The runs above are for still air or a headwind.
		double WindX = 0.0, WindY = 0.0;   // mean wind in the tangent plane, m/s, the way it blows
		double Gust = 0.0;                 // added to every heading's tailwind, m/s
		double MaxTailwind = 0.0;          // the tailwind the two runs below are for; 0: ignore wind
		double TailClearRun = 350.0;       // ClearRun at MaxTailwind
		double TailGroundRun = 280.0;      // GroundRun at MaxTailwind

		/** The tailwind to allow for along (DirX, DirY), m/s; 0 with the wind ahead. */
		double Tailwind(double DirX, double DirY) const
		{
			const double W = WindX * DirX + WindY * DirY + Gust;
			return MaxTailwind > 0.0 && W > 0.0 ? W : 0.0;
		}

		/** The runs a heading with this tailwind needs. False: too much wind from behind to use it. */
		bool RunsFor(double Tail, double& OutClear, double& OutGround) const
		{
			const double A = MaxTailwind > 0.0 ? Tail / MaxTailwind : 0.0;
			OutClear = ClearRun + (TailClearRun - ClearRun) * A;
			OutGround = GroundRun + (TailGroundRun - GroundRun) * A;
			return A <= 1.0 + 1e-9;
		}

		/** The longest corridor any heading can ask for. */
		double LongestRun() const { return MaxTailwind > 0.0 && TailClearRun > ClearRun ? TailClearRun : ClearRun; }
	};

	struct Site
	{
		double X = 0.0, Y = 0.0;
		double Heading = 0.0;   // radians from +Y (forward) towards +X (right)
		double Height = 0.0;    // ground height at the site, GroundPoint datum
		double Distance = 0.0;  // from the player
		double Tailwind = 0.0;  // allowed for on this heading, m/s
		double ClearRun = 0.0;  // checked ahead: free of obstacles, metres
		double GroundRun = 0.0; // checked ahead: rollable, metres
	};

	struct PlanStats
	{
		int Candidates = 0;       // position x heading pairs looked at
		int ObstacleClear = 0;    // of which the corridor was free of obstacles
		int GroundQueries = 0;
		double BestClearRun = 0.0; // longest obstacle-free run seen (diagnostics)
	};

	/** Lazily evaluated, 5 m-lattice cached ground lookups. */
	template <class GroundFn>
	class GroundCache
	{
	public:
		GroundCache(GroundFn& InFn, double InLattice) : Fn(InFn), Lattice(InLattice) {}

		const GroundPoint& At(double X, double Y, int& Queries)
		{
			const int64_t I = static_cast<int64_t>(std::floor(X / Lattice + 0.5));
			const int64_t J = static_cast<int64_t>(std::floor(Y / Lattice + 0.5));
			const int64_t Key = (I + (int64_t(1) << 30)) * (int64_t(1) << 31) + (J + (int64_t(1) << 30));
			auto It = Cache.find(Key);
			if (It != Cache.end())
			{
				return It->second;
			}
			++Queries;
			GroundPoint P;
			Fn(static_cast<double>(I) * Lattice, static_cast<double>(J) * Lattice, P);
			return Cache.emplace(Key, P).first->second;
		}

	private:
		GroundFn& Fn;
		double Lattice;
		std::unordered_map<int64_t, GroundPoint> Cache;
	};

	/**
	 * Take-off sites around a player at the origin, nearest first, at most Spec.MaxSites.
	 * PreferredHeading: radians, tried first at every position (usually the player's facing).
	 * Ground(X, Y, GroundPoint&) answers the ground under a tangent-plane point.
	 */
	template <class GroundFn>
	inline int Plan(const ClearanceMap& Map, const PlannerSpec& Spec, double PreferredHeading, GroundFn&& Ground,
		std::vector<Site>& Out, PlanStats* Stats = nullptr)
	{
		PlanStats Local;
		PlanStats& St = Stats ? *Stats : Local;
		GroundCache<GroundFn> Cache(Ground, Spec.GroundStep * 0.5);
		const double MaxSlopeSite = Spec.MaxSiteSlopeDegrees, MaxSlopeRun = Spec.MaxRunSlopeDegrees;
		const int Found0 = static_cast<int>(Out.size());
		const int Headings = Spec.Headings > 0 ? Spec.Headings : 1;
		const double Spacing = Spec.RingStep > 1.0 ? Spec.RingStep : 1.0;

		for (double R = Spec.MinDistance; R <= Spec.MaxDistance + 1e-9; R += Spacing)
		{
			const int Around = static_cast<int>(std::ceil(2.0 * Pi * R / Spacing));
			const int Positions = Around < 8 ? 8 : Around;
			for (int P = 0; P < Positions; ++P)
			{
				// 0, +1, -1, +2, -2 ... steps from straight ahead.
				const int K = (P + 1) / 2 * ((P & 1) ? 1 : -1);
				const double A = 2.0 * Pi * K / Positions;
				const double X = R * std::sin(A), Y = R * std::cos(A);
				if (Map.Clearance(X, Y) < Spec.HalfWidth + Map.GetCell())
				{
					continue; // the airframe does not fit here
				}
				for (int H = 0; H < Headings; ++H)
				{
					if (St.GroundQueries >= Spec.MaxGroundQueries)
					{
						return static_cast<int>(Out.size()) - Found0;
					}
					const int HK = (H + 1) / 2 * ((H & 1) ? 1 : -1);
					const double Heading = PreferredHeading + 2.0 * Pi * HK / Headings;
					const double Dx = std::sin(Heading), Dy = std::cos(Heading);
					++St.Candidates;
					const double Tail = Spec.Tailwind(Dx, Dy);
					double ClearRun = 0.0, GroundRun = 0.0;
					if (!Spec.RunsFor(Tail, ClearRun, GroundRun))
					{
						continue; // use this ground from the other end
					}
					const double Clear = Map.ClearLength(X, Y, Dx, Dy, Spec.HalfWidth, Spec.Behind, ClearRun);
					St.BestClearRun = Clear > St.BestClearRun ? Clear : St.BestClearRun;
					if (Clear < ClearRun)
					{
						continue;
					}
					++St.ObstacleClear;

					const GroundPoint& G0 = Cache.At(X, Y, St.GroundQueries);
					if (!G0.bValid || G0.bWater || G0.SlopeDegrees > MaxSlopeSite)
					{
						break; // the site itself is bad for every heading
					}
					const double H0 = G0.Height;
					bool bRollable = true;
					for (double S = Spec.GroundStep; S <= GroundRun + 1e-9 && bRollable; S += Spec.GroundStep)
					{
						const GroundPoint& G = Cache.At(X + Dx * S, Y + Dy * S, St.GroundQueries);
						bRollable = G.bValid && !G.bWater && G.SlopeDegrees <= MaxSlopeRun
							&& std::fabs(G.Height - H0) <= Spec.MaxRise + Spec.MaxGrade * S;
					}
					if (!bRollable)
					{
						continue;
					}
					Site Found;
					Found.X = X;
					Found.Y = Y;
					Found.Heading = Heading;
					Found.Height = H0;
					Found.Distance = R;
					Found.Tailwind = Tail;
					Found.ClearRun = ClearRun;
					Found.GroundRun = GroundRun;
					Out.push_back(Found);
					if (static_cast<int>(Out.size()) - Found0 >= Spec.MaxSites)
					{
						return static_cast<int>(Out.size()) - Found0;
					}
					break; // one heading per position is enough; look for alternatives elsewhere
				}
			}
		}
		return static_cast<int>(Out.size()) - Found0;
	}

	struct TakeoffEstimate
	{
		bool bFlies = false;
		double GroundRoll = 0.0;  // metres to lift-off
		double Over15m = 0.0;     // metres to 15 m above the runway
	};

	/**
	 * Take-off distances for this aircraft on this body: the real flight model, full throttle,
	 * flaps 1 (the spawn sets them), Assist, stick held back once past 1.1 Vs. On the wheels the
	 * rotation law sets the lift-off attitude; in the air the AoA limiter and the 30° attitude
	 * limit make that a best-angle climb, which is how a pilot leaves a forest clearing. Flat
	 * ground, a steady wind from behind (Tailwind, m/s). About 5k model steps: cheap enough for a spawn.
	 */
	inline TakeoffEstimate EstimateTakeoff(const AircraftSpec& S, double Gravity, double Density, double TemperatureK, double Tailwind = 0.0)
	{
		TakeoffEstimate Out;
		const double Radius = 1.0e6;
		const SphereGround Ground(Radius);
		State St;
		St.Fuel = S.FuelCapacity;
		St.Position = {Radius + RestingHeight(S, Gravity) + 0.01, 0.0, 0.0};
		St.Orientation = LevelOrientation(St.Position, {0.0, 0.0, 1.0});
		St.Phase = FlightPhase::Grounded;
		const DVec3 Start = St.Position;
		Controls C;
		C.Throttle = 1.0;
		C.FlapStage = 1;
		C.Assist = AssistMode::Assist;
		const double Dt = 1.0 / 120.0;
		for (int I = 0; I < 120 * 120; ++I)
		{
			Environment Env;
			const DVec3 Up = St.Position.Normalized();
			Env.Gravity = Up * -Gravity;
			Env.Density = Density;
			Env.Temperature = TemperatureK;
			Env.Wind = DVec3{0.0, 0.0, 1.0} * Tailwind; // the runway heading
			C.Pitch = (!St.HasWeightOnWheels() || St.Air.TrueAirspeed > 1.1 * St.Air.StallSpeed) ? 1.0 : 0.0;
			Step(S, C, Env, &Ground, Dt, St);
			if (St.Phase == FlightPhase::Crashed)
			{
				return Out;
			}
			if (Out.GroundRoll == 0.0 && St.AirborneTime > 0.25)
			{
				Out.GroundRoll = (St.Position - Start).Length();
			}
			if (St.Position.Length() - Radius > 15.0 + RestingHeight(S, Gravity))
			{
				Out.Over15m = (St.Position - Start).Length();
				Out.bFlies = Out.GroundRoll > 0.0;
				return Out;
			}
		}
		return Out;
	}

	/**
	 * Fill in the runs a site needs for this aircraft in this air and wind, and return the still-air
	 * estimate. WindX, WindY: mean wind in the tangent plane, m/s. Gust: how far the wind strays from it.
	 */
	inline TakeoffEstimate SizeRuns(PlannerSpec& Spec, const AircraftSpec& S, double Gravity, double Density, double TemperatureK,
		double WindX = 0.0, double WindY = 0.0, double Gust = 0.0)
	{
		auto ClearFor = [](const TakeoffEstimate& T) { return Clamp(T.Over15m * 1.1, 150.0, 800.0); };
		auto GroundFor = [](const TakeoffEstimate& T) { return Clamp(T.GroundRoll * 1.3, 100.0, 700.0); };
		Spec.WindX = Spec.WindY = Spec.Gust = Spec.MaxTailwind = 0.0;
		const TakeoffEstimate Still = EstimateTakeoff(S, Gravity, Density, TemperatureK);
		if (!Still.bFlies)
		{
			// No wing-borne take-off here (airless): any clear, flat pad will do.
			Spec.ClearRun = Spec.TailClearRun = 40.0;
			Spec.GroundRun = Spec.TailGroundRun = 30.0;
			return Still;
		}
		Spec.ClearRun = Spec.TailClearRun = ClearFor(Still);
		Spec.GroundRun = Spec.TailGroundRun = GroundFor(Still);

		const double Wind = std::sqrt(WindX * WindX + WindY * WindY);
		if (Wind < 0.1)
		{
			return Still;
		}
		Spec.WindX = WindX;
		Spec.WindY = WindY;
		Spec.Gust = Clamp(Gust, 0.0, Wind); // straight into the wind always counts as no tailwind
		// The strongest tailwind worth planning for: at most half as much ground again as in still air.
		constexpr double MaxStretch = 1.5;
		double Tail = Wind + Spec.Gust;
		for (int I = 0; I < 12; ++I, Tail *= 0.75)
		{
			const TakeoffEstimate T = EstimateTakeoff(S, Gravity, Density, TemperatureK, Tail);
			if (T.bFlies && T.Over15m <= MaxStretch * Still.Over15m && T.GroundRoll <= MaxStretch * Still.GroundRoll
				&& T.Over15m * 1.1 <= 800.0 && T.GroundRoll * 1.3 <= 700.0)
			{
				Spec.TailClearRun = std::fmax(Spec.ClearRun, ClearFor(T));
				Spec.TailGroundRun = std::fmax(Spec.GroundRun, GroundFor(T));
				break;
			}
		}
		Spec.MaxTailwind = Tail;
		return Still;
	}
} // namespace AV::Flight::Spawn
