// Copyright AetherVoxel. All rights reserved.
//
// AVHazards.h — planetary climate eras and natural disasters as a pure function of
// (body seed, hazard profile, universal time, position). Plain C++17, double math, tested in CI.
//
// Like the weather (AVRender Pure/AVWeatherModel.h) nothing here is simulated or saved: every
// event is drawn from hashes of (seed, hazard, place, time window), so time warp just works, a
// save needs no disaster state, and two clients that agree on the clock see the same eruption.
//
// Three layers:
//
//   1. Climate era. A slow, seeded two-tone cycle per body gives a Severity in 0..1 that drifts
//      between calm and extreme over game days ("climate change"). It scales every hazard rate
//      (x0.25 at Severity 0 to x4 at 1), shifts temperature and moisture, and scales storminess
//      and dust for the weather model. Bodies without a profile stay at a fixed, calm era.
//
//   2. Events. Each HazardDef says how often a place on the body is hit (MeanIntervalHours, at
//      Severity 0.5), how big and long events are, where they form (latitude band) and how fast
//      they drift. Three placements:
//        * Regional: cube-sphere cells sized to the event; each (cell, window, slot) holds an
//          event with a probability that makes the local recurrence equal MeanIntervalHours.
//        * Vent: eruptions come from the body's volcanic vents (AVPlanetGen stamps a cone at each
//          one, from the same landmark layer, so lava never erupts from a flat plain).
//        * Global: body-wide (meteor showers, solar storms).
//      An event lives inside one time window plus spill-over into the next, so a query only ever
//      looks at windows k-1, k and k+1 (k+1 for warnings that start before the event).
//
//   3. Effects at a point. Intensity = envelope(time) x footprint(distance) x severity, plus
//      physical readouts: peak ground acceleration from an attenuation law for quakes, ash fall
//      downwind of eruptions, radiation dose behind the atmosphere's column mass, and a weather
//      overlay (dust, ash, snow, storm, wind) that the cloud atlas and camera effects read.
//
// Physical references (deliberately simple, game-tuned):
//   * Quake attenuation: Joyner & Boore (1981), log10 PGA[g] = -1.02 + 0.249 M - log10 r - 0.00255 r,
//     r = sqrt(d_km^2 + 7.3^2). Shaking duration grows ~x2 per magnitude unit; airless, dry bodies
//     (the Moon) ring for many minutes because nothing damps the waves (Ringing).
//   * Plume height: Mastin et al. (2009), H[km] ~ 2 V^0.241 with V the erupted volume rate; mapped
//     from severity to 4..32 km.
//   * Radiation: dose falls ~e-fold per 1,000 kg/m^2 of air (Earth's 10,300 kg/m^2 column stops a
//     solar particle event entirely; the Moon has none).

#pragma once

#include "AVHash.h"
#include "AVMath.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

namespace AV::Hazard
{
	enum class Kind : uint8_t
	{
		Quake,        // ground shaking from an epicentre (tectonic, tidal or impact)
		Eruption,     // volcanic or cryovolcanic: plume, ash or ice fall, lava glow, lightning
		MeteorShower, // streaks in any air, impacts everywhere (unburnt on airless bodies)
		IceStorm,     // blizzard / freezing rain: whiteout, glaze ice, gales
		Haboob,       // a travelling wall of dust
		SolarStorm,   // particle event: radiation where the air is thin, aurora, radio static
		Superstorm,   // giant cyclone (gas giants): lightning, extreme winds
		Count
	};

	constexpr int KindCount = static_cast<int>(Kind::Count);

	inline const char* KindName(Kind K)
	{
		switch (K)
		{
		case Kind::Quake: return "Quake";
		case Kind::Eruption: return "Eruption";
		case Kind::MeteorShower: return "Meteor shower";
		case Kind::IceStorm: return "Ice storm";
		case Kind::Haboob: return "Haboob";
		case Kind::SolarStorm: return "Solar storm";
		case Kind::Superstorm: return "Superstorm";
		case Kind::Count: break;
		}
		return "?";
	}

	enum class Placement : uint8_t
	{
		Regional,
		Vent,
		Global,
	};

	inline Placement PlacementOf(Kind K)
	{
		switch (K)
		{
		case Kind::Eruption: return Placement::Vent;
		case Kind::MeteorShower:
		case Kind::SolarStorm: return Placement::Global;
		default: return Placement::Regional;
		}
	}

	/** One kind of disaster on one body (archetype data). */
	struct HazardDef
	{
		Kind Type = Kind::Quake;
		/** Mean hours between events felt at one place (regional), per vent (vent) or on the body
		 *  (global), at climate Severity 0.5. Game time. */
		double MeanIntervalHours = 24.0;
		double DurationMin = 120.0; // s
		double DurationMax = 600.0; // s
		/** Footprint radius, m. Sets the spatial density of events (a place is inside one footprint
		 *  every MeanIntervalHours). Quakes: the strong-shaking radius; the event's own Radius is
		 *  then its felt radius (PGA 0.002 g) from the attenuation law, which is larger. */
		double RadiusMin = 20000.0;
		double RadiusMax = 60000.0;
		double SeverityMin = 0.2; // 0..1
		double SeverityMax = 1.0;
		/** |latitude| band where events form, degrees. */
		double LatitudeMinDeg = 0.0;
		double LatitudeMaxDeg = 90.0;
		/** Drift speed of the footprint, m/s (storms travel; quakes do not). */
		double MoveSpeed = 0.0;
		/** Seconds of warning before onset (forecast, precursor tremors, the wall on the horizon). */
		double WarningLead = 120.0;
		/** Eruption: true for cryovolcanic plumes (ice and snow, no lava, no ash). */
		bool bCryo = false;
		/** Quake: duration multiplier for undamped bodies (the Moon rings for minutes). */
		double Ringing = 1.0;
	};

	/** The climate-era cycle of a body. */
	struct ClimateCycle
	{
		double BaselineSeverity = 0.25; // 0..1 era severity at the cycle's mean
		double SeverityAmplitude = 0.0; // 0..0.5 swing either side
		double PeriodHours = 96.0;      // main period, game hours; a second tone at 0.37x adds irregularity
		double TemperatureSwingC = 0.0; // +- degrees C between the coolest and hottest era
		double MoistureSwing = 0.0;     // +- moisture between eras
	};

	/** A volcanic vent (from AVPlanetGen's volcano landmarks). */
	struct Vent
	{
		DVec3 Dir{0, 0, 1};    // unit direction from the body centre
		double ConeRadius = 0; // m
		double ConeHeight = 0; // m above the surrounding ground
	};

	/** Everything a body's disasters need, filled once per body. */
	struct BodyProfile
	{
		uint64_t Seed = 0;
		double Radius = 500000.0;          // m
		double AirColumnMass = 10300.0;    // kg/m^2 at the surface (p0 / g); 0 = airless
		bool bHasAtmosphere = true;
		/** Display class, e.g. "Barren", "Volcanic", "Glacial"; empty = no profile (calm). */
		std::string ClimateClass;
		ClimateCycle Cycle;
		std::vector<HazardDef> Hazards;
		std::vector<Vent> Vents;

		bool Empty() const { return Hazards.empty() && Cycle.SeverityAmplitude <= 0.0; }
	};

	// --- Small math -----------------------------------------------------------------------------

	inline double Saturate(double X) { return X < 0.0 ? 0.0 : (X > 1.0 ? 1.0 : X); }
	inline double SmoothStep(double A, double B, double X)
	{
		const double T = Saturate((X - A) / (B - A));
		return T * T * (3.0 - 2.0 * T);
	}
	inline double Lerp(double A, double B, double T) { return A + (B - A) * T; }

	/** Great-circle distance between unit directions, in radians. */
	inline double Angle(const DVec3& A, const DVec3& B)
	{
		const double C = Dot(A, B);
		return std::acos(C > 1.0 ? 1.0 : (C < -1.0 ? -1.0 : C));
	}

	/** Local east and north at a unit direction (spin axis +Z). */
	inline void LocalAxes(const DVec3& Up, DVec3& OutEast, DVec3& OutNorth)
	{
		DVec3 E = Cross(DVec3{0, 0, 1}, Up);
		if (E.LengthSquared() < 1e-12)
		{
			E = DVec3{1, 0, 0};
		}
		OutEast = E.Normalized();
		OutNorth = Cross(Up, OutEast);
	}

	/** Rotate unit direction D about unit axis A by Theta (Rodrigues). */
	inline DVec3 RotateAbout(const DVec3& D, const DVec3& A, double Theta)
	{
		const double C = std::cos(Theta), S = std::sin(Theta);
		return D * C + Cross(A, D) * S + A * (Dot(A, D) * (1.0 - C));
	}

	// --- Climate era ----------------------------------------------------------------------------

	struct ClimateState
	{
		double Severity = 0.25;       // 0..1
		double TemperatureOffsetC = 0.0;
		double MoistureOffset = 0.0;
		double RateScale = 1.0;       // hazard rate multiplier
		double StormScale = 1.0;      // weather storminess multiplier (1 at the body's baseline era)
		double DustScale = 1.0;       // weather dust-storm multiplier
	};

	/** 0 Calm, 1 Unsettled, 2 Severe, 3 Extreme. */
	inline int Regime(double Severity) { return Severity < 0.25 ? 0 : (Severity < 0.5 ? 1 : (Severity < 0.75 ? 2 : 3)); }
	inline const char* RegimeName(double Severity)
	{
		static const char* Names[4] = {"Calm", "Unsettled", "Severe", "Extreme"};
		return Names[Regime(Severity)];
	}

	/** Hazard rate multiplier for an era severity: x0.25 at 0, x1 at 0.5, x4 at 1. */
	inline double RateScaleFor(double Severity) { return std::pow(4.0, 2.0 * Saturate(Severity) - 1.0); }

	/** The cycle's raw phase signal in [-1, 1] at universal time T. */
	inline double CycleSignal(const BodyProfile& B, double T)
	{
		const double P = (B.Cycle.PeriodHours > 1.0 ? B.Cycle.PeriodHours : 1.0) * 3600.0;
		const double Phi1 = HashToUnit(Mix64(B.Seed ^ 0xC11A7Eull)) * TwoPi;
		const double Phi2 = HashToUnit(Mix64(B.Seed ^ 0xC11A7Full)) * TwoPi;
		return 0.7 * std::sin(TwoPi * T / P + Phi1) + 0.3 * std::sin(TwoPi * T / (0.37 * P) + Phi2);
	}

	inline ClimateState ClimateAt(const BodyProfile& B, double T)
	{
		ClimateState S;
		const double Sig = B.Cycle.SeverityAmplitude > 0.0 ? CycleSignal(B, T) : 0.0;
		S.Severity = Saturate(B.Cycle.BaselineSeverity + B.Cycle.SeverityAmplitude * Sig);
		S.TemperatureOffsetC = B.Cycle.TemperatureSwingC * Sig;
		S.MoistureOffset = B.Cycle.MoistureSwing * Sig;
		S.RateScale = RateScaleFor(S.Severity);
		// Weather scales gently with the era, relative to the body's mean era (1 at the baseline, so
		// a body without a cycle keeps its archetype weather exactly): ~x0.7 calm .. ~x1.6 extreme.
		const double Base = 0.6 + Saturate(B.Cycle.BaselineSeverity);
		S.StormScale = (0.6 + S.Severity) / Base;
		S.DustScale = S.StormScale;
		return S;
	}

	// --- Cube-sphere cells (regional placement) ------------------------------------------------

	inline const DVec3* FaceBasis(int F)
	{
		static const DVec3 Basis[6][3] = {
			{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}},
			{{-1, 0, 0}, {0, -1, 0}, {0, 0, 1}},
			{{0, 1, 0}, {-1, 0, 0}, {0, 0, 1}},
			{{0, -1, 0}, {1, 0, 0}, {0, 0, 1}},
			{{0, 0, 1}, {0, 1, 0}, {-1, 0, 0}},
			{{0, 0, -1}, {0, 1, 0}, {1, 0, 0}},
		};
		return Basis[F];
	}

	/** Direction at equal-angle face coordinates (W, V) in [-1, 1]. */
	inline DVec3 FaceDirection(int F, double W, double V)
	{
		const DVec3* X = FaceBasis(F);
		return (X[0] + X[1] * std::tan(W * (Pi / 4.0)) + X[2] * std::tan(V * (Pi / 4.0))).Normalized();
	}

	/** Cells per face edge for events of this def (cell ~ 2x the mean footprint, at most 48 per edge). */
	inline int CellsPerFace(const HazardDef& D, double Radius)
	{
		const double Cell = (D.RadiusMin + D.RadiusMax) + 2.0 * D.MoveSpeed * D.DurationMax * 0.5;
		const double N = std::ceil((0.5 * Pi * Radius) / (Cell > 1.0 ? Cell : 1.0));
		return N < 1.0 ? 1 : (N > 48.0 ? 48 : static_cast<int>(N));
	}

	// --- Events ---------------------------------------------------------------------------------

	/**
	 * How fast an event reaches full strength: a fraction of its duration, capped in seconds by how
	 * the phenomenon really starts. An explosive eruption is at full blast in seconds, a haboob's
	 * wall arrives in about a minute, an ice storm sets in over minutes (Kanpeki: a fixed 15% of a
	 * 30-minute eruption meant 4.5 minutes of nothing much).
	 */
	inline double RiseFraction(Kind K) { return K == Kind::Quake ? 0.03 : (K == Kind::Haboob ? 0.08 : 0.15); }
	inline double RiseSecondsCap(Kind K)
	{
		switch (K)
		{
		case Kind::Eruption: return 20.0;
		case Kind::Haboob: return 40.0;
		case Kind::IceStorm: return 90.0;
		case Kind::Superstorm: return 120.0;
		default: return 1.0e30;
		}
	}

	/**
	 * How much an event of this kind matters to someone standing in it, for choosing the one alert to
	 * show. A meteor shower is mostly a spectacle (impacts are rare); a solar storm is a radiation
	 * hazard, so it outranks a shower of the same strength (Kanpeki: the banner kept saying METEOR
	 * SHOWER during a solar storm).
	 */
	inline double LeadWeight(Kind K)
	{
		switch (K)
		{
		case Kind::MeteorShower: return 0.4;
		case Kind::SolarStorm: return 0.9;
		default: return 1.0;
		}
	}

	struct Event
	{
		Kind Type = Kind::Quake;
		uint64_t Id = 0;
		int DefIndex = -1;
		int VentIndex = -1;
		DVec3 Center{0, 0, 1};  // unit direction at onset
		DVec3 Heading{1, 0, 0}; // unit tangent the footprint drifts along (and ash blows along)
		double MoveSpeed = 0.0; // m/s
		double Start = 0.0;     // universal seconds of onset
		double Duration = 0.0;  // s
		double Radius = 0.0;    // m
		double Severity = 0.0;  // 0..1
		double WarningLead = 0.0;
		double Ringing = 1.0;
		bool bCryo = false;

		double End() const { return Start + Duration; }
		bool Warning(double T) const { return T >= Start - WarningLead && T < Start; }
		bool Active(double T) const { return T >= Start && T < End(); }
		bool Relevant(double T) const { return T >= Start - WarningLead && T < End(); }

		/** Footprint centre at time T (great-circle drift along Heading). */
		DVec3 CenterAt(double T, double BodyRadius) const
		{
			if (MoveSpeed <= 0.0 || T <= Start)
			{
				return Center;
			}
			const double Theta = MoveSpeed * (T - Start) / BodyRadius;
			return RotateAbout(Center, Cross(Center, Heading).Normalized(), Theta).Normalized();
		}

		/** Heading at time T (it turns with the drift so it stays tangent). */
		DVec3 HeadingAt(double T, double BodyRadius) const
		{
			const DVec3 C = CenterAt(T, BodyRadius);
			const DVec3 Axis = Cross(Center, Heading).Normalized();
			return Cross(Axis, C).Normalized();
		}

		/** 0..1 activity over the event's life (rise, plateau, decay). */
		double Envelope(double T) const
		{
			if (!Active(T) || Duration <= 0.0)
			{
				return 0.0;
			}
			const double Tau = (T - Start) / Duration;
			const double Decay = Type == Kind::Quake ? 0.7 : 0.35;
			const double RiseS = std::fmin(RiseFraction(Type) * Duration, RiseSecondsCap(Type));
			return SmoothStep(0.0, RiseS, T - Start) * (1.0 - SmoothStep(1.0 - Decay, 1.0, Tau));
		}
	};

	/** Window length for a def: long enough that an event plus its warning never spans 3 windows. */
	inline double WindowSeconds(const HazardDef& D)
	{
		const double W = 2.0 * (D.DurationMax + D.WarningLead);
		return W < 600.0 ? 600.0 : W;
	}

	/** Quake: moment magnitude from severity (3 .. 8). */
	inline double QuakeMagnitude(double Severity) { return 3.0 + 5.0 * Saturate(Severity); }

	/** Joyner & Boore (1981) peak ground acceleration in g at epicentral distance DistM. */
	inline double PeakGroundAccelerationG(double Magnitude, double DistM)
	{
		const double Dk = DistM / 1000.0;
		const double R = std::sqrt(Dk * Dk + 7.3 * 7.3);
		return std::pow(10.0, -1.02 + 0.249 * Magnitude - std::log10(R) - 0.00255 * R);
	}

	/** Distance at which PGA drops to 0.002 g (barely felt), m, by bisection. */
	/**
	 * Perceived shaking 0..1 from peak ground acceleration: ~log-linear, like the Modified Mercalli
	 * scale (0.002 g barely felt, 0.6 g violent). Drives camera shake and the quake rumble.
	 */
	inline double FeltShake(double PgaG)
	{
		return Saturate(std::log(1.0 + std::max(0.0, PgaG) * 400.0) / std::log(1.0 + 0.6 * 400.0));
	}

	inline double FeltRadiusM(double Magnitude)
	{
		double Lo = 0.0, Hi = 2.0e6;
		if (PeakGroundAccelerationG(Magnitude, 0.0) < 0.002)
		{
			return 0.0;
		}
		for (int I = 0; I < 50; ++I)
		{
			const double Mid = 0.5 * (Lo + Hi);
			(PeakGroundAccelerationG(Magnitude, Mid) > 0.002 ? Lo : Hi) = Mid;
		}
		return 0.5 * (Lo + Hi);
	}

	/** Eruption column height above the vent, m (4 .. 32 km). */
	inline double PlumeHeightM(double Severity) { return 4000.0 + 28000.0 * std::pow(Saturate(Severity), 1.4); }

	/** Sign of the zonal surface wind at a latitude (+1 = toward the east), as the weather model's bands. */
	inline double ZonalSign(double LatRad) { return (0.2 - 0.8 * std::cos(6.0 * LatRad)) >= 0.0 ? 1.0 : -1.0; }

	namespace Detail
	{
		inline uint64_t DefSeed(const BodyProfile& B, int DefIndex)
		{
			return Mix64(B.Seed ^ (0x4A2A7Dull + static_cast<uint64_t>(DefIndex) * 0x9E3779B97F4A7C15ull));
		}

		inline double U(uint64_t H, uint64_t Salt) { return HashToUnit(Mix64(H ^ Salt)); }

		/** Fill the per-event random parts; returns false when the latitude band rejects it. */
		inline bool Finish(const BodyProfile& /*B*/, const HazardDef& D, uint64_t H, double WindowStart, double Window, Event& E)
		{
			const double Lat = std::asin(E.Center.Z < -1.0 ? -1.0 : (E.Center.Z > 1.0 ? 1.0 : E.Center.Z)) * (180.0 / Pi);
			if (std::fabs(Lat) < D.LatitudeMinDeg || std::fabs(Lat) > D.LatitudeMaxDeg)
			{
				return false;
			}
			E.Type = D.Type;
			E.Id = H;
			E.Duration = Lerp(D.DurationMin, D.DurationMax, U(H, 0x01));
			E.Start = WindowStart + U(H, 0x02) * Window * 0.5; // start in the first half: the event ends inside window k+1
			E.Severity = Lerp(D.SeverityMin, D.SeverityMax, std::pow(U(H, 0x03), 1.7)); // big events are rarer
			E.Radius = Lerp(D.RadiusMin, D.RadiusMax, E.Severity > 0.0 ? Saturate((E.Severity - D.SeverityMin) / (D.SeverityMax - D.SeverityMin + 1e-9)) : 0.0);
			E.MoveSpeed = D.MoveSpeed * Lerp(0.6, 1.3, U(H, 0x04));
			E.WarningLead = D.WarningLead;
			E.bCryo = D.bCryo;
			E.Ringing = D.Ringing;
			DVec3 East, North;
			LocalAxes(E.Center, East, North);
			if (D.Type == Kind::Eruption || D.Type == Kind::IceStorm || D.Type == Kind::Haboob || D.Type == Kind::Superstorm)
			{
				// Weather systems and ash drift with the zonal band, give or take 35 degrees.
				const double LatR = Lat * (Pi / 180.0);
				const double A = (U(H, 0x05) - 0.5) * 1.2;
				const DVec3 Down = East * ZonalSign(LatR);
				E.Heading = (Down * std::cos(A) + North * std::sin(A)).Normalized();
			}
			else
			{
				const double A = U(H, 0x05) * TwoPi;
				E.Heading = (East * std::cos(A) + North * std::sin(A)).Normalized();
			}
			if (D.Type == Kind::Quake)
			{
				const double M = QuakeMagnitude(E.Severity);
				E.Radius = FeltRadiusM(M);
				// Significant shaking: ~x2 per magnitude unit (10 s at M5), times the body's ringing.
				E.Duration = Lerp(0.7, 1.3, U(H, 0x06)) * 10.0 * std::pow(2.0, M - 5.0) * D.Ringing;
			}
			if (D.Type == Kind::Eruption)
			{
				// Ash fall reaches farther downwind for bigger eruptions.
				E.Radius = Lerp(D.RadiusMin, D.RadiusMax, E.Severity);
			}
			return true;
		}
	} // namespace Detail

	/**
	 * Every event of def DefIndex that is relevant (warning or active) at some time in [T0, T1].
	 * Appends to Out. Cost: 6 N^2 x 3 windows x 3 slots hashes for regional defs (N <= 48).
	 */
	inline void CollectDef(const BodyProfile& B, int DefIndex, const ClimateState* FixedClimate, double T0, double T1, std::vector<Event>& Out)
	{
		const HazardDef& D = B.Hazards[static_cast<size_t>(DefIndex)];
		if ((D.Type == Kind::IceStorm || D.Type == Kind::Haboob || D.Type == Kind::Superstorm) && !B.bHasAtmosphere)
		{
			return; // weather needs air
		}
		const double W = WindowSeconds(D);
		const int64_t K0 = static_cast<int64_t>(std::floor(T0 / W)) - 2;
		const int64_t K1 = static_cast<int64_t>(std::floor(T1 / W));
		const uint64_t S = Detail::DefSeed(B, DefIndex);
		const double MeanS = (D.MeanIntervalHours > 1e-3 ? D.MeanIntervalHours : 1e-3) * 3600.0;
		for (int64_t K = K0; K <= K1; ++K)
		{
			const double WStart = static_cast<double>(K) * W;
			const ClimateState Cl = FixedClimate ? *FixedClimate : ClimateAt(B, WStart + 0.5 * W);
			const uint64_t SK = Mix64(S ^ static_cast<uint64_t>(K) * 0xD1B54A32D192ED03ull);
			auto Keep = [&](Event& E) {
				if (E.Start - E.WarningLead <= T1 && E.End() >= T0)
				{
					Out.push_back(E);
				}
			};
			switch (PlacementOf(D.Type))
			{
			case Placement::Global:
			{
				const double P = Saturate(W / MeanS * Cl.RateScale);
				if (HashToUnit(SK) < P)
				{
					Event E;
					E.Center = DVec3{0, 0, 1};
					E.DefIndex = DefIndex;
					if (Detail::Finish(B, D, SK, WStart, W, E))
					{
						E.Radius = B.Radius * 4.0; // everywhere
						Keep(E);
					}
				}
				break;
			}
			case Placement::Vent:
			{
				const double P = Saturate(W / MeanS * Cl.RateScale);
				for (size_t V = 0; V < B.Vents.size(); ++V)
				{
					const uint64_t H = Mix64(SK ^ (static_cast<uint64_t>(V) * 0x2545F4914F6CDD1Dull + 0x7E47ull));
					if (HashToUnit(H) >= P)
					{
						continue;
					}
					Event E;
					E.Center = B.Vents[V].Dir;
					E.DefIndex = DefIndex;
					E.VentIndex = static_cast<int>(V);
					if (Detail::Finish(B, D, H, WStart, W, E))
					{
						Keep(E);
					}
				}
				break;
			}
			case Placement::Regional:
			{
				const int N = CellsPerFace(D, B.Radius);
				const double CellArea = 4.0 * Pi * B.Radius * B.Radius / (6.0 * double(N) * double(N));
				const double Rm = 0.5 * (D.RadiusMin + D.RadiusMax);
				const double Footprint = Pi * Rm * Rm;
				// Expected events per cell per window so that a point is hit every MeanS seconds.
				const double Lambda = W / MeanS * CellArea / Footprint * Cl.RateScale;
				constexpr int Slots = 3;
				const double P = Saturate(Lambda / Slots);
				if (P <= 0.0)
				{
					break;
				}
				for (int F = 0; F < 6; ++F)
				{
					for (int J = 0; J < N; ++J)
					{
						for (int I = 0; I < N; ++I)
						{
							const uint64_t HC = HashLattice(SK, F, I, J);
							for (int Sl = 0; Sl < Slots; ++Sl)
							{
								const uint64_t H = Mix64(HC + static_cast<uint64_t>(Sl) * 0x9E37ull);
								if (HashToUnit(H) >= P)
								{
									continue;
								}
								const double Wc = -1.0 + 2.0 * (double(I) + Detail::U(H, 0x11)) / double(N);
								const double Vc = -1.0 + 2.0 * (double(J) + Detail::U(H, 0x12)) / double(N);
								Event E;
								E.Center = FaceDirection(F, Wc, Vc);
								E.DefIndex = DefIndex;
								if (Detail::Finish(B, D, H, WStart, W, E))
								{
									Keep(E);
								}
							}
						}
					}
				}
				break;
			}
			}
		}
	}

	/** Every event on the body relevant at some time in [T0, T1], all defs. */
	inline void CollectEvents(const BodyProfile& B, double T0, double T1, std::vector<Event>& Out)
	{
		for (int I = 0; I < static_cast<int>(B.Hazards.size()); ++I)
		{
			CollectDef(B, I, nullptr, T0, T1, Out);
		}
	}

	// --- Effects at a point ---------------------------------------------------------------------

	/** What one event does to one place (weather overlay terms and physical readouts). */
	struct Contribution
	{
		double Intensity = 0.0;   // 0..1 overall
		double Ash = 0.0;         // airborne ash 0..1 (ash fall, plume)
		double Dust = 0.0;        // airborne dust 0..1 (haboob)
		double Snow = 0.0;        // forced snowfall 0..1 (blizzard, cryo plume)
		double Icing = 0.0;       // freezing-rain glaze rate 0..1
		double Storm = 0.0;       // convective storm 0..1 (lightning)
		double Cover = 0.0;       // cloud cover floor 0..1
		double Convection = 0.0;  // cloud type floor 0..1 (towering)
		double WindScale = 1.0;   // multiplier on the surface wind
		double PgaG = 0.0;        // peak ground acceleration, g
		double Plume = 0.0;       // 0..1 inside an eruption column (near the vent)
	};

	/**
	 * One event's effect at unit direction Dir and time T on body B. Pure; cheap (one acos, a few
	 * smoothsteps). Global events return their body-wide intensity only (their readouts come from
	 * Evaluate).
	 */
	inline Contribution Contribute(double BodyRadius, const Event& E, const DVec3& Dir, double T)
	{
		Contribution C;
		const double Env = E.Envelope(T);
		if (Env <= 0.0)
		{
			return C;
		}
		const double Sev = 0.35 + 0.65 * E.Severity;
		if (PlacementOf(E.Type) == Placement::Global)
		{
			C.Intensity = Env * Sev;
			return C;
		}
		const DVec3 Ctr = E.CenterAt(T, BodyRadius);
		const double DistM = Angle(Dir, Ctr) * BodyRadius;
		switch (E.Type)
		{
		case Kind::Quake:
		{
			const double Pga = PeakGroundAccelerationG(QuakeMagnitude(E.Severity), DistM);
			// Shaking decays from the strong phase (envelope) into a coda.
			C.PgaG = Pga * Env;
			C.Intensity = Saturate(std::log10(1.0 + C.PgaG * 500.0) / std::log10(1.0 + 0.5 * 500.0));
			break;
		}
		case Kind::Eruption:
		{
			if (DistM > E.Radius * 1.3 + 30000.0)
			{
				return C;
			}
			// Column: a pyrocumulonimbus over the vent, a few km wide, growing with severity.
			const double ColumnR = 1500.0 + 6000.0 * E.Severity;
			C.Plume = Env * (1.0 - SmoothStep(0.5 * ColumnR, ColumnR, DistM));
			// The umbrella: where the column hits its ceiling it spreads into a cloud tens of km wide.
			const double UmbrellaR = 6000.0 + 20000.0 * E.Severity;
			const double Umbrella = Env * (1.0 - SmoothStep(0.4 * UmbrellaR, UmbrellaR, DistM));
			// Ash (or ice) fall: an ellipse stretched downwind, sharper upwind.
			const DVec3 H = E.HeadingAt(T, BodyRadius);
			const DVec3 Off = Dir - Ctr * Dot(Dir, Ctr);
			const double Along = Dot(Off, H) * BodyRadius;
			const double Across = std::sqrt(std::fmax(0.0, DistM * DistM - Along * Along));
			const double A = Along >= 0.0 ? E.Radius : 0.2 * E.Radius;
			const double Bw = 0.3 * E.Radius;
			const double Q = std::sqrt((Along * Along) / (A * A) + (Across * Across) / (Bw * Bw));
			// The plume needs time to spread: the ash front advances at ~15 m/s.
			const double Front = 15.0 * (T - E.Start) + ColumnR;
			const double Reach = Saturate((Front - Along) / 5000.0 + (Along < 0.0 ? 1.0 : 0.0));
			const double Fall = Env * (1.0 - SmoothStep(0.4, 1.0, Q)) * (0.3 + 0.7 * Saturate(1.0 - Q)) * Reach;
			const double Load = Saturate(std::fmax(C.Plume, Fall) * Sev * 1.2);
			C.Convection = 0.9 * Umbrella;
			if (E.bCryo)
			{
				C.Snow = Load;
				C.Cover = std::fmax(Umbrella, 0.6 * Fall);
			}
			else
			{
				C.Ash = std::fmax(Load, 0.8 * Umbrella * Sev);
				C.Cover = std::fmax(Umbrella, 0.5 * Fall);
				C.Storm = 0.7 * C.Plume * E.Severity; // volcanic lightning in the column
				// Near-vent tremor: harmonic tremor felt within ~15 km.
				C.PgaG = Env * 0.08 * E.Severity * (1.0 - SmoothStep(2000.0, 15000.0, DistM));
			}
			C.Intensity = Saturate(std::fmax(Load, Saturate(C.PgaG * 10.0)));
			break;
		}
		case Kind::IceStorm:
		{
			const double S = Env * (1.0 - SmoothStep(0.55 * E.Radius, E.Radius, DistM));
			C.Snow = S * Sev;
			C.Icing = S * E.Severity;
			C.Cover = S;
			C.WindScale = 1.0 + 1.8 * S * Sev;
			C.Intensity = S * Sev;
			break;
		}
		case Kind::Haboob:
		{
			// A wall: sharp on the leading edge, a long dusty tail behind.
			const DVec3 H = E.HeadingAt(T, BodyRadius);
			const DVec3 Off = Dir - Ctr * Dot(Dir, Ctr);
			const double Along = Dot(Off, H) * BodyRadius;
			// The front is a wall ~2 km deep (Kanpeki: a 7 km ramp read as brown haze, not a wall).
			const double Edge = Along > 0.0 ? 1.0 - SmoothStep(0.95 * E.Radius, E.Radius, DistM) : 1.0 - SmoothStep(0.4 * E.Radius, E.Radius, DistM);
			const double S = Env * Edge;
			C.Dust = S * Sev;
			C.WindScale = 1.0 + 2.5 * S * Sev;
			C.Intensity = S * Sev;
			break;
		}
		case Kind::Superstorm:
		{
			const double S = Env * (1.0 - SmoothStep(0.45 * E.Radius, E.Radius, DistM));
			C.Storm = S * Sev;
			C.Cover = S;
			C.WindScale = 1.0 + 2.2 * S * Sev;
			C.Intensity = S * Sev;
			break;
		}
		default: break;
		}
		return C;
	}

	inline Contribution Contribute(const BodyProfile& B, const Event& E, const DVec3& Dir, double T)
	{
		return Contribute(B.Radius, E, Dir, T);
	}

	/** Everything the hazards do at one place and time (the sum over events). */
	struct PointState
	{
		ClimateState Climate;
		double Intensity[KindCount] = {};
		double PgaG = 0.0;
		double QuakeHz = 0.0;           // dominant shaking frequency (lower far away)
		double Ash = 0.0, Dust = 0.0, Snow = 0.0, Icing = 0.0, Storm = 0.0, Cover = 0.0, Plume = 0.0;
		double WindScale = 1.0;
		double MeteorsPerMinute = 0.0;  // visible streaks (needs air)
		double ImpactsPerHourPer100Km2 = 0.0;
		double RadiationMsvPerHour = 0.0;
		double RadioInterference = 0.0; // 0..1 added static
		double Aurora = 0.0;            // 0..1
		/** The event that matters most here (warning, approaching or active), or -1. */
		int Lead = -1;
		double LeadScore = 0.0;
		/** Seconds until the lead event's footprint reaches this point (moving storms), or -1. */
		double LeadArrivalSeconds = -1.0;
	};

	/** How long until a moving footprint (or one about to start) covers the point Dir, in seconds;
	 *  0 when it already does, -1 when it is not coming (moving away, passing by, or stationary
	 *  and out of reach). The centre drifts along a great circle at MoveSpeed: the closing speed is
	 *  the drift's component toward the point, so a storm passing to one side never "arrives". */
	inline double ArrivalSeconds(const Event& E, const DVec3& Dir, double T, double BodyRadius)
	{
		const double T0 = std::fmax(T, E.Start);
		const DVec3 C = E.CenterAt(T0, BodyRadius);
		const double Gap = Angle(Dir, C) * BodyRadius - E.Radius;
		const double Wait = T0 - T;
		if (Gap <= 0.0)
		{
			return Wait;
		}
		if (E.MoveSpeed <= 0.0)
		{
			return -1.0;
		}
		DVec3 Toward = Dir - C * Dot(Dir, C);
		if (Toward.LengthSquared() < 1e-18)
		{
			return Wait;
		}
		Toward = Toward.Normalized();
		const DVec3 H = E.HeadingAt(T0, BodyRadius);
		const double Cos = Dot(H, Toward);
		// The point must lie within the swept band: its offset across the track below the radius.
		const double Across = std::sqrt(std::fmax(0.0, 1.0 - Cos * Cos)) * (Gap + E.Radius);
		if (Cos <= 0.05 || Across >= E.Radius)
		{
			return -1.0;
		}
		const double Arrive = Wait + Gap / (E.MoveSpeed * Cos);
		return Arrive <= E.End() - T ? Arrive : -1.0;
	}

	/** Moving storms announce themselves this long before they arrive (the HUD countdown). */
	constexpr double ApproachAlertSeconds = 900.0;

	/** Survivable-but-noticeable dose rate at the peak of a severe solar storm on an airless body. */
	constexpr double PeakSolarDoseMsvPerHour = 50.0;

	/**
	 * Sum the events' effects at Dir (unit) and time T. Events must have been collected for a span
	 * that contains T (CollectEvents). Altitude only affects radiation (thinner air above).
	 */
	inline PointState Evaluate(const BodyProfile& B, const std::vector<Event>& Events, const DVec3& Dir, double T, double AltitudeM = 0.0)
	{
		PointState P;
		P.Climate = ClimateAt(B, T);
		const double LatAbs = std::fabs(std::asin(Dir.Z < -1.0 ? -1.0 : (Dir.Z > 1.0 ? 1.0 : Dir.Z))) * (180.0 / Pi);
		for (size_t I = 0; I < Events.size(); ++I)
		{
			const Event& E = Events[I];
			const bool bWarn = E.Warning(T);
			if (!bWarn && !E.Active(T))
			{
				continue;
			}
			const Contribution C = Contribute(B, E, Dir, T);
			const int K = static_cast<int>(E.Type);
			P.Intensity[K] = std::fmax(P.Intensity[K], C.Intensity);
			if (C.PgaG > P.PgaG)
			{
				P.PgaG = C.PgaG;
				const double DistKm = Angle(Dir, E.CenterAt(T, B.Radius)) * B.Radius / 1000.0;
				P.QuakeHz = 8.0 / (1.0 + DistKm / 25.0) + 0.6; // high frequencies die out with distance
			}
			P.Ash = std::fmax(P.Ash, C.Ash);
			P.Dust = std::fmax(P.Dust, C.Dust);
			P.Snow = std::fmax(P.Snow, C.Snow);
			P.Icing = std::fmax(P.Icing, C.Icing);
			P.Storm = std::fmax(P.Storm, C.Storm);
			P.Cover = std::fmax(P.Cover, C.Cover);
			P.Plume = std::fmax(P.Plume, C.Plume);
			P.WindScale = std::fmax(P.WindScale, C.WindScale);
			if (E.Type == Kind::MeteorShower && C.Intensity > 0.0)
			{
				P.MeteorsPerMinute += B.bHasAtmosphere ? 2.0 + 118.0 * C.Intensity * C.Intensity : 0.0;
				P.ImpactsPerHourPer100Km2 += (B.bHasAtmosphere ? 0.05 : 1.5) * C.Intensity;
			}
			if (E.Type == Kind::SolarStorm && C.Intensity > 0.0)
			{
				// Column mass above the observer (exponential atmosphere, ~8.5 km scale height).
				const double Column = B.AirColumnMass * std::exp(-std::fmax(0.0, AltitudeM) / 8500.0);
				P.RadiationMsvPerHour += PeakSolarDoseMsvPerHour * C.Intensity * std::exp(-Column / 1000.0);
				P.RadioInterference = std::fmax(P.RadioInterference, 0.75 * C.Intensity);
				P.Aurora = std::fmax(P.Aurora, B.bHasAtmosphere ? C.Intensity * SmoothStep(35.0, 65.0, LatAbs + 25.0 * C.Intensity) : 0.0);
			}
			// The lead event: the strongest effect here, or an approaching one within reach. A moving
			// storm that is active but not here yet is "approaching" until its edge arrives
			// (Kanpeki round 2: no banner while a haboob wall crossed the last 3 km).
			double Score = C.Intensity;
			double Arrival = -1.0;
			const bool bMoving = E.MoveSpeed > 0.0 && PlacementOf(E.Type) != Placement::Global;
			if (bMoving && C.Intensity < 0.05)
			{
				Arrival = ArrivalSeconds(E, Dir, T, B.Radius);
				const bool bComing = Arrival > 0.0 && Arrival < ApproachAlertSeconds;
				Score = bComing ? std::fmax(Score, 0.3 * E.Severity) : Score;
				Arrival = bComing ? Arrival : -1.0;
			}
			// Warned of, or an eruption going on within reach whose ash has not come here (upwind or
			// crosswind of a 28 km column 25 km away: Kanpeki round 4 showed no alert at all).
			if (Arrival < 0.0 && (bWarn || E.Type == Kind::Eruption))
			{
				const double DistM = Angle(Dir, E.CenterAt(E.Start, B.Radius)) * B.Radius;
				const double Reach = PlacementOf(E.Type) == Placement::Global ? 1.0 : (DistM < E.Radius * 1.2 ? 1.0 : 0.0);
				Score = std::fmax(Score, 0.3 * E.Severity * Reach);
			}
			Score *= LeadWeight(E.Type);
			if (Score > P.LeadScore + 1e-9)
			{
				P.LeadScore = Score;
				P.Lead = static_cast<int>(I);
				P.LeadArrivalSeconds = Arrival;
			}
		}
		return P;
	}

	// --- Meteor impacts --------------------------------------------------------------------------

	struct Impact
	{
		DVec3 Dir{0, 0, 1};
		double Time = 0.0;
		double EnergyKt = 0.0; // kilotons TNT
		uint64_t Id = 0;
	};

	/**
	 * Deterministic impacts within RangeM of Dir in [T0, T1), given the local impact rate (per hour
	 * per 100 km^2, from Evaluate). 10 km lattice cells x 4 s slots; appends to Out.
	 */
	inline void ImpactsNear(const BodyProfile& B, const DVec3& Dir, double RangeM, double T0, double T1, double RatePerHourPer100Km2, std::vector<Impact>& Out)
	{
		if (RatePerHourPer100Km2 <= 0.0 || T1 <= T0)
		{
			return;
		}
		constexpr double Cell = 10000.0;
		constexpr double Slot = 4.0;
		const double PerSlot = Saturate(RatePerHourPer100Km2 * (Cell * Cell / 1.0e8) * (Slot / 3600.0));
		const DVec3 P = Dir * B.Radius;
		const int64_t CX = static_cast<int64_t>(std::floor(P.X / Cell)), CY = static_cast<int64_t>(std::floor(P.Y / Cell)), CZ = static_cast<int64_t>(std::floor(P.Z / Cell));
		const int64_t Rc = static_cast<int64_t>(std::ceil(RangeM / Cell));
		const int64_t S0 = static_cast<int64_t>(std::floor(T0 / Slot)), S1 = static_cast<int64_t>(std::floor(T1 / Slot));
		const uint64_t Seed = Mix64(B.Seed ^ 0x13FAC7ull);
		for (int64_t Z = CZ - Rc; Z <= CZ + Rc; ++Z)
		{
			for (int64_t Y = CY - Rc; Y <= CY + Rc; ++Y)
			{
				for (int64_t X = CX - Rc; X <= CX + Rc; ++X)
				{
					// A shell one cell thick around the sphere: on average one cell per Cell^2 of surface.
					const DVec3 Mid{(double(X) + 0.5) * Cell, (double(Y) + 0.5) * Cell, (double(Z) + 0.5) * Cell};
					if (std::fabs(Mid.Length() - B.Radius) > 0.5 * Cell)
					{
						continue;
					}
					const uint64_t HC = HashLattice(Seed, X, Y, Z);
					for (int64_t Sl = S0; Sl <= S1; ++Sl)
					{
						const uint64_t H = Mix64(HC ^ static_cast<uint64_t>(Sl) * 0xA24BAED4963EE407ull);
						if (HashToUnit(H) >= PerSlot)
						{
							continue;
						}
						Impact I;
						const DVec3 Q{(double(X) + Detail::U(H, 1)) * Cell, (double(Y) + Detail::U(H, 2)) * Cell, (double(Z) + Detail::U(H, 3)) * Cell};
						I.Dir = Q.Normalized();
						I.Time = (double(Sl) + Detail::U(H, 4)) * Slot;
						if (I.Time < T0 || I.Time >= T1 || Angle(I.Dir, Dir) * B.Radius > RangeM)
						{
							continue;
						}
						I.EnergyKt = 0.001 * std::pow(1000.0, std::pow(Detail::U(H, 5), 3.0)); // 1 t .. 1 kt, mostly small
						I.Id = H;
						Out.push_back(I);
					}
				}
			}
		}
	}
} // namespace AV::Hazard
