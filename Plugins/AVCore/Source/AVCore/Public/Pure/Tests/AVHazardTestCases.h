// Copyright AetherVoxel. All rights reserved.
//
// Tests for Pure/AVHazards.h (climate eras and natural disasters). Run by Tools/CoreMathTests in CI.

#pragma once

#include "../AVHazards.h"
#include "../AVHash.h"
#include "../AVMath.h"

#include <cmath>
#include <cstdint>
#include <vector>

namespace AV::Tests
{
	namespace HazardDetail
	{
		inline Hazard::BodyProfile TestBody(bool bAir)
		{
			Hazard::BodyProfile B;
			B.Seed = 0x5EED1234ull;
			B.Radius = 500000.0;
			B.bHasAtmosphere = bAir;
			B.AirColumnMass = bAir ? 10300.0 : 0.0;
			B.ClimateClass = "Test";
			return B;
		}

		inline DVec3 RandomDir(uint64_t H)
		{
			const double Z = 2.0 * HashToUnit(Mix64(H ^ 1)) - 1.0;
			const double A = TwoPi * HashToUnit(Mix64(H ^ 2));
			const double S = std::sqrt(1.0 - Z * Z);
			return {S * std::cos(A), S * std::sin(A), Z};
		}
	}

	inline void HazardRecurrence(Reporter& R)
	{
		using namespace Hazard;
		BodyProfile B = HazardDetail::TestBody(true);
		HazardDef D;
		D.Type = Kind::IceStorm;
		D.MeanIntervalHours = 10.0;
		D.DurationMin = 300.0;
		D.DurationMax = 600.0;
		D.RadiusMin = D.RadiusMax = 50000.0;
		D.SeverityMin = 0.3;
		D.SeverityMax = 0.9;
		D.WarningLead = 60.0;
		B.Hazards.push_back(D);
		B.Cycle.BaselineSeverity = 0.5; // RateScale 1, no cycle
		const double Hours = 3000.0;
		std::vector<Event> Ev;
		CollectEvents(B, 0.0, Hours * 3600.0, Ev);
		// Events must be unique (each lives in exactly one window and cell).
		bool bUnique = true;
		for (size_t I = 1; I < Ev.size() && I < 4000; ++I)
		{
			for (size_t J = 0; J < I; ++J)
			{
				bUnique = bUnique && Ev[I].Id != Ev[J].Id;
			}
		}
		R.True("Hazard: every collected event is unique", bUnique);
		// A place is hit every ~10 h on average (averaged over 64 places).
		double Hits = 0.0;
		constexpr int Places = 64;
		for (int P = 0; P < Places; ++P)
		{
			const DVec3 X = HazardDetail::RandomDir(0xA11CEull + uint64_t(P));
			for (const Event& E : Ev)
			{
				if (E.Start >= 0.0 && E.Start < Hours * 3600.0 && Angle(X, E.Center) * B.Radius < E.Radius)
				{
					Hits += 1.0;
				}
			}
		}
		const double MeanInterval = Hours * Places / (Hits > 0.0 ? Hits : 1.0);
		R.Near("Hazard: regional local recurrence matches MeanIntervalHours (h)", std::fabs(MeanInterval - 10.0), 2.5);

		// Determinism: a second collection over a sub-span gives the same events.
		std::vector<Event> Ev2;
		CollectEvents(B, 1000.0 * 3600.0, 1010.0 * 3600.0, Ev2);
		int Found = 0;
		for (const Event& E2 : Ev2)
		{
			for (const Event& E : Ev)
			{
				if (E.Id == E2.Id && E.Start == E2.Start && E.Center.X == E2.Center.X && E.Severity == E2.Severity)
				{
					++Found;
					break;
				}
			}
		}
		R.True("Hazard: events are a pure function of (seed, time): sub-span agrees", Found == int(Ev2.size()) && Found > 0);

		// Weather hazards need air.
		BodyProfile Airless = B;
		Airless.bHasAtmosphere = false;
		std::vector<Event> None;
		CollectEvents(Airless, 0.0, 100.0 * 3600.0, None);
		R.True("Hazard: no ice storms on an airless body", None.empty());
	}

	inline void HazardGlobalAndVents(Reporter& R)
	{
		using namespace Hazard;
		BodyProfile B = HazardDetail::TestBody(false);
		B.Cycle.BaselineSeverity = 0.5;
		HazardDef Shower;
		Shower.Type = Kind::MeteorShower;
		Shower.MeanIntervalHours = 20.0;
		Shower.DurationMin = 1800.0;
		Shower.DurationMax = 3600.0;
		B.Hazards.push_back(Shower);
		HazardDef Erupt;
		Erupt.Type = Kind::Eruption;
		Erupt.MeanIntervalHours = 50.0;
		Erupt.DurationMin = 600.0;
		Erupt.DurationMax = 1200.0;
		Erupt.RadiusMin = 20000.0;
		Erupt.RadiusMax = 80000.0;
		B.Hazards.push_back(Erupt);
		for (int V = 0; V < 10; ++V)
		{
			Vent Vt;
			Vt.Dir = HazardDetail::RandomDir(0xF00Dull + uint64_t(V));
			Vt.ConeRadius = 3000.0;
			Vt.ConeHeight = 1200.0;
			B.Vents.push_back(Vt);
		}
		const double Hours = 4000.0;
		std::vector<Event> Ev;
		CollectEvents(B, 0.0, Hours * 3600.0, Ev);
		int Showers = 0, Eruptions = 0;
		bool bAtVents = true;
		for (const Event& E : Ev)
		{
			if (E.Start < 0.0 || E.Start >= Hours * 3600.0)
			{
				continue;
			}
			if (E.Type == Kind::MeteorShower)
			{
				++Showers;
			}
			else
			{
				++Eruptions;
				bAtVents = bAtVents && E.VentIndex >= 0 && Angle(E.Center, B.Vents[size_t(E.VentIndex)].Dir) < 1e-12;
			}
		}
		R.Near("Hazard: global showers every ~20 h (count over 4000 h)", std::fabs(Showers - 200.0), 50.0);
		R.Near("Hazard: each of 10 vents erupts every ~50 h (count over 4000 h)", std::fabs(Eruptions - 800.0), 120.0);
		R.True("Hazard: eruptions come only from vents", bAtVents);

		// Meteor impacts on an airless body during a shower: deterministic and near the rate.
		std::vector<Impact> A, Bi;
		const DVec3 Here = HazardDetail::RandomDir(77);
		ImpactsNear(B, Here, 30000.0, 0.0, 36000.0, 1.0, A);
		ImpactsNear(B, Here, 30000.0, 0.0, 36000.0, 1.0, Bi);
		bool bSame = A.size() == Bi.size();
		for (size_t I = 0; bSame && I < A.size(); ++I)
		{
			bSame = A[I].Id == Bi[I].Id && A[I].Time == Bi[I].Time;
		}
		R.True("Hazard: meteor impacts are deterministic", bSame);
		// pi 30^2 km^2 = 28.3 x 100 km^2, 10 h at 1 /h/100 km^2 -> ~283 impacts.
		R.Near("Hazard: impact count near the local rate", std::fabs(double(A.size()) - 283.0), 60.0);
		bool bInRange = true;
		for (const Impact& I : A)
		{
			bInRange = bInRange && Angle(I.Dir, Here) * B.Radius <= 30000.0 && I.Time >= 0.0 && I.Time < 36000.0;
		}
		R.True("Hazard: impacts stay within range and time span", bInRange);
		// Splitting the time span gives the same impacts (frame-by-frame queries never double up).
		std::vector<Impact> S1, S2;
		ImpactsNear(B, Here, 30000.0, 0.0, 18000.0, 1.0, S1);
		ImpactsNear(B, Here, 30000.0, 18000.0, 36000.0, 1.0, S2);
		R.True("Hazard: impacts split cleanly across query spans", S1.size() + S2.size() == A.size());
	}

	inline void HazardClimateCycle(Reporter& R)
	{
		using namespace Hazard;
		BodyProfile B = HazardDetail::TestBody(true);
		B.Cycle.BaselineSeverity = 0.5;
		B.Cycle.SeverityAmplitude = 0.4;
		B.Cycle.PeriodHours = 48.0;
		B.Cycle.TemperatureSwingC = 12.0;
		double Lo = 1.0, Hi = 0.0, MaxStep = 0.0, Prev = ClimateAt(B, 0.0).Severity;
		bool bTempTracks = true;
		for (int I = 1; I <= 20000; ++I)
		{
			const double T = I * 600.0;
			const ClimateState S = ClimateAt(B, T);
			Lo = std::fmin(Lo, S.Severity);
			Hi = std::fmax(Hi, S.Severity);
			MaxStep = std::fmax(MaxStep, std::fabs(S.Severity - Prev));
			Prev = S.Severity;
			bTempTracks = bTempTracks && std::fabs(S.TemperatureOffsetC) <= 12.0 + 1e-9;
		}
		R.True("Climate: eras swing from calm-ish to extreme-ish", Lo < 0.2 && Hi > 0.8);
		R.True("Climate: severity stays inside baseline +- amplitude", Lo >= 0.1 - 1e-9 && Hi <= 0.9 + 1e-9);
		R.Near("Climate: eras change slowly (max severity change per 10 game minutes)", MaxStep, 0.02);
		R.True("Climate: temperature swing bounded", bTempTracks);
		R.Near("Climate: rate x4 at severity 1", std::fabs(RateScaleFor(1.0) - 4.0), 1e-12);
		R.Near("Climate: rate x0.25 at severity 0", std::fabs(RateScaleFor(0.0) - 0.25), 1e-12);
		R.True("Climate: regime names", Regime(0.1) == 0 && Regime(0.3) == 1 && Regime(0.6) == 2 && Regime(0.9) == 3);
		BodyProfile Calm = HazardDetail::TestBody(true);
		R.True("Climate: a body without a cycle stays at its baseline", ClimateAt(Calm, 0.0).Severity == ClimateAt(Calm, 1.0e7).Severity);
		R.True("Climate: a body without a cycle keeps its archetype weather exactly",
			ClimateAt(Calm, 1234.0).StormScale == 1.0 && ClimateAt(Calm, 1234.0).DustScale == 1.0 && ClimateAt(Calm, 1234.0).TemperatureOffsetC == 0.0);

		// Extreme eras bring more events than calm ones.
		HazardDef D;
		D.Type = Kind::Quake;
		D.MeanIntervalHours = 5.0;
		D.RadiusMin = D.RadiusMax = 60000.0;
		D.DurationMin = 20.0;
		D.DurationMax = 60.0;
		B.Hazards.push_back(D);
		ClimateState CalmEra = ClimateAt(B, 0.0), Extreme = CalmEra;
		CalmEra.Severity = 0.1;
		CalmEra.RateScale = RateScaleFor(0.1);
		Extreme.Severity = 0.9;
		Extreme.RateScale = RateScaleFor(0.9);
		std::vector<Event> A, X;
		CollectDef(B, 0, &CalmEra, 0.0, 200.0 * 3600.0, A);
		CollectDef(B, 0, &Extreme, 0.0, 200.0 * 3600.0, X);
		R.True("Climate: extreme eras have several times more quakes than calm ones", X.size() > 4 * A.size() && !A.empty());
	}

	inline void HazardPhysics(Reporter& R)
	{
		using namespace Hazard;
		const double Pga = PeakGroundAccelerationG(7.0, 10000.0);
		R.True("Quake: M7 at 10 km gives ~0.4 g (Joyner-Boore)", Pga > 0.3 && Pga < 0.5);
		bool bMono = true;
		for (double D = 0.0; D < 300000.0; D += 5000.0)
		{
			bMono = bMono && PeakGroundAccelerationG(6.0, D + 5000.0) < PeakGroundAccelerationG(6.0, D);
		}
		R.True("Quake: shaking weakens with distance", bMono);
		R.True("Quake: bigger quakes are felt farther", FeltRadiusM(7.0) > 1.3 * FeltRadiusM(5.0) && FeltRadiusM(5.0) > 10000.0);
		R.True("Eruption: plume height 4..32 km", std::fabs(PlumeHeightM(0.0) - 4000.0) < 1e-9 && std::fabs(PlumeHeightM(1.0) - 32000.0) < 1e-6);

		BodyProfile B = HazardDetail::TestBody(true);
		B.Cycle.BaselineSeverity = 0.5;
		// A drifting storm moves at its speed along a great circle.
		Event E;
		E.Type = Kind::Haboob;
		E.Center = DVec3{1, 0, 0};
		E.Heading = DVec3{0, 1, 0};
		E.MoveSpeed = 10.0;
		E.Start = 100.0;
		E.Duration = 7200.0;
		E.Radius = 40000.0;
		E.Severity = 0.8;
		const DVec3 C1 = E.CenterAt(100.0 + 3600.0, B.Radius);
		R.Near("Hazard: storm drifts 36 km in an hour at 10 m/s", std::fabs(Angle(C1, E.Center) * B.Radius - 36000.0), 1.0);
		R.True("Hazard: drift follows the heading", C1.Y > 0.0 && std::fabs(C1.Z) < 1e-9);
		const DVec3 H1 = E.HeadingAt(100.0 + 3600.0, B.Radius);
		R.Near("Hazard: heading stays tangent", std::fabs(Dot(H1, C1)), 1e-12);

		// Effects are continuous in time and space (no pops in the clouds or camera effects).
		double MaxJump = 0.0;
		double Prev = Contribute(B, E, DVec3{1, 0, 0}, 100.0 + 600.0).Intensity;
		for (int I = 1; I <= 6000; ++I)
		{
			const double T = 100.0 + 600.0 + I * 0.5;
			const DVec3 P = DVec3{1.0, 0.0002 * std::sin(I * 0.01), 0.0}.Normalized();
			const double V = Contribute(B, E, P, T).Intensity;
			MaxJump = std::fmax(MaxJump, std::fabs(V - Prev));
			Prev = V;
		}
		R.Near("Hazard: haboob intensity continuous at 2 Hz (max step)", MaxJump, 0.02);
		R.True("Hazard: nothing before onset or after the end",
			Contribute(B, E, DVec3{1, 0, 0}, 99.0).Intensity == 0.0 && Contribute(B, E, DVec3{1, 0, 0}, 100.0 + 7200.0).Intensity == 0.0);
		R.True("Hazard: warning phase before onset", (E.WarningLead = 120.0, E.Warning(50.0) && !E.Warning(100.0) && !E.Warning(-30.0)));
		R.True("Hazard: haboob raises the wind", Contribute(B, E, DVec3{1, 0, 0}, 100.0 + 1800.0).WindScale > 2.0);

		// Radiation: deadly-ish on airless ground in a severe storm, nothing under Earth's air.
		HazardDef Sol;
		Sol.Type = Kind::SolarStorm;
		Event S;
		S.Type = Kind::SolarStorm;
		S.Start = 0.0;
		S.Duration = 10000.0;
		S.Severity = 1.0;
		S.Radius = 4.0 * B.Radius;
		std::vector<Event> L{S};
		BodyProfile Airless = HazardDetail::TestBody(false);
		Airless.Hazards.push_back(Sol);
		const PointState Bare = Evaluate(Airless, L, DVec3{0, 0, 1}, 5000.0);
		B.Hazards.push_back(Sol);
		const PointState Earth = Evaluate(B, L, DVec3{0, 0, 1}, 5000.0);
		const PointState Orbit = Evaluate(B, L, DVec3{0, 0, 1}, 5000.0, 200000.0);
		R.True("Solar storm: tens of mSv/h on airless ground", Bare.RadiationMsvPerHour > 20.0);
		R.True("Solar storm: Earth's air column stops it", Earth.RadiationMsvPerHour < 1e-2);
		R.True("Solar storm: above the air it is back", Orbit.RadiationMsvPerHour > 20.0);
		R.True("Solar storm: aurora at the pole only with air", Earth.Aurora > 0.5 && Bare.Aurora == 0.0);
		R.True("Solar storm: radio static", Earth.RadioInterference > 0.5);
		R.True("Solar storm: lead event reported", Earth.Lead == 0);

		// Quake shaking over an epicentre, felt far off, and gone past the felt radius.
		Event Q;
		Q.Type = Kind::Quake;
		Q.Center = DVec3{0, 0, 1};
		Q.Start = 0.0;
		Q.Duration = 60.0;
		Q.Severity = 0.8; // M7
		Q.Radius = FeltRadiusM(QuakeMagnitude(Q.Severity));
		const DVec3 Near = DVec3{0.01, 0.0, 1.0}.Normalized(); // 5 km
		const DVec3 Far = RotateAbout(DVec3{0, 0, 1}, DVec3{1, 0, 0}, (Q.Radius * 1.2) / B.Radius);
		const Contribution Cn = Contribute(B, Q, Near, 3.0);
		const Contribution Cf = Contribute(B, Q, Far, 3.0);
		R.True("Quake: violent near the epicentre", Cn.PgaG > 0.2 && Cn.Intensity > 0.8);
		R.True("Quake: imperceptible past the felt radius", Cf.PgaG < 0.002);
	}

	inline void HazardEruption(Reporter& R)
	{
		using namespace Hazard;
		BodyProfile B = HazardDetail::TestBody(true);
		Event E;
		E.Type = Kind::Eruption;
		E.Center = DVec3{1, 0, 0};
		E.Heading = DVec3{0, 1, 0};
		E.Start = 0.0;
		E.Duration = 3600.0;
		E.Radius = 60000.0;
		E.Severity = 0.8;
		auto At = [&](double AlongM, double AcrossM) {
			return RotateAbout(RotateAbout(DVec3{1, 0, 0}, DVec3{0, 0, 1}, AlongM / B.Radius), DVec3{0, -1, 0}, AcrossM / B.Radius).Normalized();
		};
		const double T = 2400.0; // the ash front is ~36 km out
		const Contribution Vent = Contribute(B, E, At(0.0, 0.0), T);
		const Contribution Down = Contribute(B, E, At(20000.0, 0.0), T);
		const Contribution Up = Contribute(B, E, At(-20000.0, 0.0), T);
		const Contribution Side = Contribute(B, E, At(0.0, 25000.0), T);
		const Contribution Beyond = Contribute(B, E, At(50000.0, 0.0), T);
		R.True("Eruption: a column over the vent with lightning", Vent.Plume > 0.8 && Vent.Storm > 0.3 && Vent.Cover > 0.8);
		R.True("Eruption: ash falls downwind", Down.Ash > 0.3);
		R.True("Eruption: little ash upwind or to the side", Up.Ash < 0.5 * Down.Ash && Side.Ash < 0.5 * Down.Ash);
		R.True("Eruption: the ash front has not reached 50 km yet", Beyond.Ash < 0.05);
		R.True("Eruption: tremor near the vent", Vent.PgaG > 0.01);
		E.bCryo = true;
		const Contribution Cryo = Contribute(B, E, At(20000.0, 0.0), T);
		R.True("Eruption: cryovolcanoes snow instead of ash", Cryo.Snow > 0.3 && Cryo.Ash == 0.0);
	}

	inline void HazardOnsetAndLead(Reporter& R)
	{
		using namespace Hazard;
		BodyProfile B = HazardDetail::TestBody(true);
		Event E;
		E.Type = Kind::Eruption;
		E.Center = DVec3{1, 0, 0};
		E.Heading = DVec3{0, 1, 0};
		E.Start = 100.0;
		E.Duration = 1800.0;
		E.Radius = 60000.0;
		E.Severity = 0.9;
		R.True("Onset: an eruption is at full blast within 30 s", Contribute(B, E, DVec3{1, 0, 0}, 130.0).Plume > 0.95);
		E.Type = Kind::IceStorm;
		E.Radius = 40000.0;
		R.True("Onset: an ice storm snows hard within 2 minutes", Contribute(B, E, DVec3{1, 0, 0}, 220.0).Snow > 0.8);
		E.Type = Kind::Quake;
		R.True("Onset: quakes keep their sharp 3% rise", E.Envelope(100.0 + 0.03 * 1800.0) > 0.99);

		// Lead: a solar storm outranks a meteor shower of the same strength.
		std::vector<Event> Both(2);
		Both[0].Type = Kind::MeteorShower;
		Both[1].Type = Kind::SolarStorm;
		for (Event& X : Both)
		{
			X.Start = 0.0;
			X.Duration = 3600.0;
			X.Severity = 0.8;
			X.Radius = 4.0 * B.Radius;
		}
		Both[0].Id = 1;
		Both[1].Id = 2;
		const PointState P = Evaluate(B, Both, DVec3{0, 0, 1}, 1800.0);
		R.True("Lead: solar storm outranks a meteor shower", P.Lead == 1);

		// Approach: a haboob whose wall is 3 km away, coming at 20 m/s, counts down to its arrival
		// (~150 s after onset) during the warning and while it crosses the gap; one passing to the
		// side or moving away never arrives.
		{
			const double Rb = B.Radius;
			const DVec3 Here{1, 0, 0};
			Event H;
			H.Type = Kind::Haboob;
			H.Id = 7;
			H.Radius = 40000.0;
			H.MoveSpeed = 20.0;
			H.Start = 20.0;
			H.Duration = 900.0;
			H.Severity = 0.9;
			H.WarningLead = 20.0;
			H.Center = RotateAbout(Here, DVec3{0, 0, 1}, (3000.0 + H.Radius) / Rb).Normalized();
			H.Heading = (Here - H.Center * Dot(Here, H.Center)).Normalized();
			const double A0 = ArrivalSeconds(H, Here, 8.0, Rb);
			R.True("Approach: arrival = wait + gap / speed", std::fabs(A0 - (12.0 + 150.0)) < 3.0);
			const std::vector<Event> One{H};
			const PointState Warn = Evaluate(B, One, Here, 8.0);
			R.True("Approach: the warning leads with the arrival countdown", Warn.Lead == 0 && std::fabs(Warn.LeadArrivalSeconds - A0) < 1e-6);
			const PointState Mid = Evaluate(B, One, Here, 100.0);
			R.True("Approach: still counting down while the wall crosses the gap", Mid.Lead == 0 && Mid.LeadArrivalSeconds > 60.0 && Mid.LeadArrivalSeconds < 100.0);
			const PointState In = Evaluate(B, One, Here, 260.0);
			R.True("Approach: inside, the storm itself leads (no countdown)", In.Lead == 0 && In.LeadArrivalSeconds < 0.0);
			Event Away = H;
			Away.Heading = Away.Heading * -1.0;
			R.True("Approach: a storm moving away never arrives", ArrivalSeconds(Away, Here, 100.0, Rb) < 0.0);
			Event Past = H;
			Past.Center = RotateAbout(Here, DVec3{0, 0, 1}, (60000.0 + H.Radius) / Rb).Normalized();
			Past.Heading = DVec3{0, 0, 1}; // northward, across the line of sight
			R.True("Approach: a storm passing 60 km to the side never arrives", ArrivalSeconds(Past, Here, 100.0, Rb) < 0.0);
		}

		// Eruption in reach: 25 km upwind of a going 0.9 eruption no ash falls, but the alert stays
		// up (Kanpeki round 4: no ERUPTION alert while the column stood in view); 150 km away none.
		{
			Event V;
			V.Type = Kind::Eruption;
			V.Id = 9;
			V.Center = DVec3{1, 0, 0};
			V.Heading = DVec3{0, 1, 0};
			V.Start = 0.0;
			V.Duration = 1200.0;
			V.Radius = 84000.0;
			V.Severity = 0.9;
			const std::vector<Event> One{V};
			const DVec3 Upwind = RotateAbout(V.Center, DVec3{0, 0, 1}, -25000.0 / B.Radius).Normalized();
			const PointState Near = Evaluate(B, One, Upwind, 60.0);
			R.True("Lead: an eruption 25 km upwind is the alert", Near.Lead == 0 && Near.Ash < 0.05);
			const DVec3 Far = RotateAbout(V.Center, DVec3{0, 0, 1}, -150000.0 / B.Radius).Normalized();
			R.True("Lead: 150 km away it is not", Evaluate(B, One, Far, 60.0).Lead < 0);
		}
	}

	inline void RunHazardTests(Reporter& R)
	{
		HazardOnsetAndLead(R);
		HazardRecurrence(R);
		HazardGlobalAndVents(R);
		HazardClimateCycle(R);
		HazardPhysics(R);
		HazardEruption(R);
	}
} // namespace AV::Tests
