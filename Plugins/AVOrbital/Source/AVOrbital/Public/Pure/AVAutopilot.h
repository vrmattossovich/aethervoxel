// Copyright AetherVoxel. All rights reserved.
//
// AVAutopilot.h — the rails autopilot: orbit around a planet <-> orbit around its moon.
//
// A small state machine shared by the game (UAVOrbitalSubsystem) and the CI mission test, so the
// test flies exactly the logic the player gets:
//
//   Planning       Lambert/predictor plan (AVTransfer.h)
//   WaitDeparture  coast (warp allowed) until the burn time
//   Coasting       burn done; coast until the frame hands the ship to the target body
//   Arrived        one correction burn trims the periapsis (perpendicular to the velocity)
//   WaitPeriapsis  coast to periapsis, circularise
//   WaitDaylight   coast on the new orbit until the ground below is in sunlight, so the player
//                  arrives looking at the body, not at a night side (Kanpeki playtest)
//   Done / Failed
//
// Burns are applied RETROACTIVELY: if the update arrives at time T after the burn time Tb (a warp
// frame overshot it), the ship is propagated back to Tb on its conic, the burn applied there, and
// the result propagated forward to T. On rails this is exact, so time warp never costs accuracy.
// Every update returns the time of the next action, which the caller's warp control must not
// skip far past.

#pragma once

#include "Pure/AVTransfer.h"

#include <string>

namespace AV::Orbital
{
	enum class AutopilotPhase : uint8_t
	{
		Idle,
		Planning,
		WaitDeparture,
		Coasting,
		WaitPeriapsis,
		Done,
		Failed,
		WaitDaylight,
	};

	inline const char* AutopilotPhaseName(AutopilotPhase P)
	{
		switch (P)
		{
		case AutopilotPhase::Planning: return "Planning";
		case AutopilotPhase::WaitDeparture: return "Waiting for departure";
		case AutopilotPhase::Coasting: return "Transfer coast";
		case AutopilotPhase::WaitPeriapsis: return "Coasting to periapsis";
		case AutopilotPhase::WaitDaylight: return "Coasting to the day side";
		case AutopilotPhase::Done: return "Arrived";
		case AutopilotPhase::Failed: return "Failed";
		default: return "Off";
		}
	}

	struct AutopilotOutput
	{
		bool bSetState = false;          // replace the ship's BCI state with State (a burn happened)
		KinematicState State;
		double BurnDeltaV = 0.0;         // m/s, for the log and the delta-v budget
		double NextActionTime = Infinity;// do not warp past this
	};

	/**
	 * Delta-v perpendicular to the velocity that sets the osculating periapsis to Desired
	 * (coordinate descent over the two perpendicular directions). Cheap: Kepler readouts only.
	 */
	inline DVec3 PeriapsisCorrection(const KinematicState& Ship, double Mu, double Desired, double MaxDv = 150.0)
	{
		const DVec3 Vh = Ship.Velocity.Normalized();
		DVec3 E1 = Ship.Position - Vh * Dot(Ship.Position, Vh);
		E1 = E1.LengthSquared() > 0.0 ? E1.Normalized() : DVec3{1, 0, 0};
		const DVec3 E2 = Cross(Vh, E1).Normalized();
		auto Cost = [&](double A, double B)
		{
			KinematicState S = Ship;
			S.Velocity += E1 * A + E2 * B;
			return std::fabs(DescribeOrbit(S, Mu).PeriapsisRadius - Desired);
		};
		double A = 0.0, B = 0.0, Best = Cost(0.0, 0.0);
		double Step = 2.0;
		for (int I = 0; I < 400 && Step > 1e-5 && Best > 1.0; ++I)
		{
			bool bImproved = false;
			const double Cand[4][2] = {{Step, 0}, {-Step, 0}, {0, Step}, {0, -Step}};
			for (const auto& C : Cand)
			{
				const double Na = A + C[0], Nb = B + C[1];
				if (Na * Na + Nb * Nb > MaxDv * MaxDv)
				{
					continue;
				}
				const double V = Cost(Na, Nb);
				if (V < Best)
				{
					Best = V;
					A = Na;
					B = Nb;
					bImproved = true;
				}
			}
			if (bImproved) { Step *= 1.5; } else { Step *= 0.5; }
		}
		return E1 * A + E2 * B;
	}

	/** Cosine of the sun's zenith angle at the point below the ship: 1 = noon below, < 0 = night. */
	inline double SunBelow(const StarSystem& Sys, int Body, const KinematicState& Ship, double T)
	{
		const DVec3 BodyPos = Body >= 0 ? Sys.StateInSystem(Body, T).Position : DVec3{};
		const DVec3 ToSun = BodyPos * -1.0; // the star sits at the System origin
		if (ToSun.LengthSquared() <= 0.0 || Ship.Position.LengthSquared() <= 0.0)
		{
			return 1.0;
		}
		return Dot(Ship.Position.Normalized(), ToSun.Normalized());
	}

	/**
	 * Seconds from T, coasting on Ship's (closed) orbit around Body, until the ground below is lit
	 * with the sun at least ~37 deg up (cos zenith 0.6). An orbit that never gets that far into the
	 * day (near the terminator plane) takes its best point if that is lit at all; 0 = no wait.
	 */
	inline double TimeToDaylight(const StarSystem& Sys, int Body, const KinematicState& Ship, double T, double MinCosZenith = 0.6)
	{
		const double Mu = Sys.MuOf(Body);
		const OrbitDescription O = DescribeOrbit(Ship, Mu);
		if (!O.IsClosed() || SunBelow(Sys, Body, Ship, T) >= MinCosZenith)
		{
			return 0.0;
		}
		constexpr int Samples = 240;
		double BestCos = -2.0, BestDt = 0.0;
		for (int I = 1; I <= Samples; ++I)
		{
			const double Dt = O.Period * I / Samples;
			const double C = SunBelow(Sys, Body, Propagate(Ship, Mu, Dt), T + Dt);
			if (C >= MinCosZenith)
			{
				return Dt;
			}
			if (C > BestCos) { BestCos = C; BestDt = Dt; }
		}
		return BestCos > 0.15 ? BestDt : 0.0;
	}

	class Autopilot
	{
	public:
		/** Fly to an orbit of altitude ArrivalAltitude (m above the mean radius) around Target. */
		void Start(int InTarget, double InArrivalAltitude)
		{
			*this = Autopilot();
			Target = InTarget;
			ArrivalAltitude = InArrivalAltitude;
			Phase = AutopilotPhase::Planning;
		}

		void Stop() { Phase = AutopilotPhase::Idle; }

		bool IsActive() const { return Phase != AutopilotPhase::Idle && Phase != AutopilotPhase::Done && Phase != AutopilotPhase::Failed; }

		/** Ship relative to Body (BCI) at universal time T. */
		AutopilotOutput Update(const StarSystem& Sys, int Body, const KinematicState& Ship, double T)
		{
			AutopilotOutput Out;
			switch (Phase)
			{
			case AutopilotPhase::Planning:
			{
				const double Desired = Sys.RadiusOf(Target) + ArrivalAltitude;
				if (Body == Target)
				{
					// Already here: just circularise at the next periapsis.
					const OrbitDescription O = DescribeOrbit(Ship, Sys.MuOf(Body));
					if (!O.IsClosed())
					{
						return Fail("not in a closed orbit");
					}
					PeriapsisTime = T + O.TimeToPeriapsis;
					Phase = AutopilotPhase::WaitPeriapsis;
					Out.NextActionTime = PeriapsisTime;
					return Out;
				}
				if (Target >= 0 && Sys.Body(Target).Parent == Body)
				{
					Plan = PlanTransferToChild(Sys, Body, Ship, T, Target, Desired);
				}
				else if (Body >= 0 && Sys.Body(Body).Parent == Target)
				{
					Plan = PlanTransferToParent(Sys, Body, Ship, T, Desired);
				}
				else
				{
					return Fail("rails autopilot flies planet <-> moon only (use the cruise drive)");
				}
				if (!Plan.bValid)
				{
					return Fail(Plan.Error);
				}
				Source = Body;
				Phase = AutopilotPhase::WaitDeparture;
				Out.NextActionTime = Plan.Departure.Time;
				return Out;
			}

			case AutopilotPhase::WaitDeparture:
				if (Body != Source)
				{
					return Fail("left the departure body before the burn");
				}
				if (T < Plan.Departure.Time)
				{
					Out.NextActionTime = Plan.Departure.Time;
					return Out;
				}
				Out = Retroactive(Sys, Body, Ship, T, Plan.Departure.Time, [&](const KinematicState&) { return Plan.Departure.DeltaV; });
				Phase = AutopilotPhase::Coasting;
				Out.NextActionTime = Plan.ArrivalTime;
				return Out;

			case AutopilotPhase::Coasting:
				if (Body == Source)
				{
					Out.NextActionTime = Plan.ArrivalTime;
					return Out;
				}
				if (Body != Target)
				{
					return Fail("the transfer missed its target");
				}
				{
					// Arrived in the target's SOI: trim the periapsis, then coast to it.
					const double Mu = Sys.MuOf(Body);
					const double Desired = Sys.RadiusOf(Target) + ArrivalAltitude;
					const DVec3 Dv = PeriapsisCorrection(Ship, Mu, Desired);
					KinematicState S = Ship;
					S.Velocity += Dv;
					const OrbitDescription O = DescribeOrbit(S, Mu);
					if (!(O.TimeToPeriapsis < Infinity) || O.PeriapsisRadius < Sys.RadiusOf(Target))
					{
						return Fail("arrival periapsis below the surface");
					}
					Out.bSetState = Dv.LengthSquared() > 0.0;
					Out.State = S;
					Out.BurnDeltaV = Dv.Length();
					PeriapsisTime = T + O.TimeToPeriapsis;
					Phase = AutopilotPhase::WaitPeriapsis;
					Out.NextActionTime = PeriapsisTime;
					return Out;
				}

			case AutopilotPhase::WaitPeriapsis:
				if (Body != Target)
				{
					return Fail("left the target's sphere of influence");
				}
				if (T < PeriapsisTime)
				{
					Out.NextActionTime = PeriapsisTime;
					return Out;
				}
				{
					const double Mu = Sys.MuOf(Body);
					Out = Retroactive(Sys, Body, Ship, T, PeriapsisTime, [&](const KinematicState& AtPeri) { return CircularizeDeltaV(AtPeri, Mu); });
					const double Wait = TimeToDaylight(Sys, Body, Out.bSetState ? Out.State : Ship, T);
					if (Wait > 1.0)
					{
						DaylightTime = T + Wait;
						Phase = AutopilotPhase::WaitDaylight;
						Status = "in orbit";
						Out.NextActionTime = DaylightTime;
						return Out;
					}
					Phase = AutopilotPhase::Done;
					Status = "Arrived";
					return Out;
				}

			case AutopilotPhase::WaitDaylight:
				if (Body != Target)
				{
					return Fail("left the target's sphere of influence");
				}
				if (T < DaylightTime)
				{
					Out.NextActionTime = DaylightTime;
					return Out;
				}
				Phase = AutopilotPhase::Done;
				Status = "Arrived";
				return Out;

			default:
				return Out;
			}
		}

		AutopilotPhase Phase = AutopilotPhase::Idle;
		int Target = -2;
		int Source = -2;
		double ArrivalAltitude = 0.0;
		double PeriapsisTime = 0.0;
		double DaylightTime = 0.0;
		TransferPlan Plan;
		std::string Status;

	private:
		AutopilotOutput Fail(const std::string& Why)
		{
			Phase = AutopilotPhase::Failed;
			Status = Why;
			return {};
		}

		template <typename TDeltaV>
		static AutopilotOutput Retroactive(const StarSystem& Sys, int Body, const KinematicState& Ship, double T, double Tb, TDeltaV&& DeltaVAt)
		{
			const double Mu = Sys.MuOf(Body);
			KinematicState AtBurn = Propagate(Ship, Mu, Tb - T);
			const DVec3 Dv = DeltaVAt(AtBurn);
			AtBurn.Velocity += Dv;
			AutopilotOutput Out;
			Out.bSetState = true;
			Out.State = Propagate(AtBurn, Mu, T - Tb);
			Out.BurnDeltaV = Dv.Length();
			return Out;
		}
	};
} // namespace AV::Orbital
