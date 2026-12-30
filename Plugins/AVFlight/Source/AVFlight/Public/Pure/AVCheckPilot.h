// Copyright AetherVoxel. All rights reserved.
//
// AVCheckPilot.h — a scripted pilot that shows every moving part of the light aircraft and lands it
// again, with nobody at the controls (AV.Flight.FlightTest, and the same flight in the pure tests).
//
//   Roll      full throttle, rotate at 1.1 Vs                       wheels, tyres, propeller
//   Climb     gear up above 10 m, hold a climb rate                 retraction, bay doors
//   Sweep     bank right, bank left, level, yaw right               ailerons, rudder, elevator
//   Configure gear and flaps down, slow to the approach speed       flaps, extension
//   Place     the caller puts the aircraft low over its start point, so the landing always gets
//             ground that was already clear for the take-off roll, and holds it there until the
//             streamed terrain under it is back
//   Land      engine idle, sink at a rate that falls with height, brake to a stop
//
// Vertical speed is held with v̇s = k (vsTarget - vs) on the stick: in Assist the stick commands load
// factor, so vs follows it as an integrator and a plain proportional law is stable.

#pragma once

#include "Pure/AVFlightModel.h"

namespace AV::Flight
{
	enum class CheckPhase { Roll, Climb, Sweep, Configure, Place, Land, Done };

	struct CheckPilot
	{
		static constexpr double PlaceHeight = 1.2; // m above resting height

		CheckPhase Phase = CheckPhase::Roll;
		double Time = 0.0;       // s in this phase
		double Total = 0.0;      // s since the start
		DVec3 StartPosition;     // frame-local m
		DVec3 StartForward;

		// What was seen.
		bool bGearWentUp = false, bGearCameDown = false, bTimedOut = false;
		double MaxBankRight = 0.0, MaxBankLeft = 0.0; // rad
		double TopHeight = 0.0, TouchdownSink = 0.0;  // m, m/s
		bool bTouched = false;

		void Begin(const State& St)
		{
			*this = CheckPilot();
			StartPosition = St.Position;
			StartForward = St.Orientation.Rotate({1.0, 0.0, 0.0});
		}

		bool Passed(const State& St) const
		{
			return Phase == CheckPhase::Done && !bTimedOut && St.Phase != FlightPhase::Crashed && bGearWentUp && bGearCameDown && bTouched
				&& MaxBankRight > 0.25 && MaxBankLeft > 0.25;
		}

		/** Bank angle, + = right wing down. */
		static double Bank(const State& St)
		{
			return -std::asin(Clamp(Dot(St.Orientation.Rotate({0.0, 1.0, 0.0}), St.Position.Normalized()), -1.0, 1.0));
		}

		/** Where Place wants the aircraft: over the start, level, on the approach airspeed (Tailwind: m/s along the strip). */
		void Placement(const State& St, DVec3& OutPosition, DVec3& OutVelocity, DQuat& OutOrientation, double Tailwind = 0.0) const
		{
			const DVec3 Up = StartPosition.Normalized();
			OutPosition = StartPosition + Up * PlaceHeight;
			OutOrientation = LevelOrientation(OutPosition, StartForward);
			OutVelocity = OutOrientation.Rotate({1.0, 0.0, 0.0}) * (ApproachSpeed(St) + Tailwind) - Up * 0.6;
		}

		static double ApproachSpeed(const State& St) { return 1.25 * Clamp(St.Air.StallSpeed, 15.0, 60.0); }

		/**
		 * Ground the whole check needs ahead, m: the still-air take-off roll with 30 % in hand, as the spawn
		 * planner asks for. The wind stretches it: lift-off comes at an airspeed, V = 1.15 Vs, so with a tailwind w
		 * the wheels run at V + w, and a constant acceleration takes ((V + w) / V)^2 times the distance. A headwind
		 * is not counted on.
		 */
		static double StripLength(double StillAirRoll, double Stall, double Tailwind)
		{
			const double V = 1.15 * Clamp(Stall, 15.0, 60.0);
			const double Stretch = 1.0 + std::fmax(0.0, Tailwind) / V;
			return 1.3 * StillAirRoll * Stretch * Stretch;
		}

		/** The caller has placed the aircraft. */
		void Placed() { Next(CheckPhase::Land); }

		/** One frame. Height: metres of the centre of mass above the ground; Rest: that height parked. */
		void Update(const State& St, double Height, double Rest, double Dt, Controls& C)
		{
			Time += Dt;
			Total += Dt;
			C.Assist = AssistMode::Assist;
			C.bEngineOn = true;
			C.bParkingBrake = false;
			C.Pitch = C.Roll = C.Yaw = C.Brake = 0.0;
			const double Sink = -Dot(St.Velocity, St.Position.Normalized());
			const double Vs = Clamp(St.Air.StallSpeed, 15.0, 60.0);
			auto Hold = [&C, Sink](double ClimbRate, double Gain = 0.10) { C.Pitch = Clamp(Gain * (ClimbRate + Sink), -0.5, 0.5); };
			auto Speed = [&C, &St](double Target) { C.Throttle = Clamp(0.45 + 0.08 * (Target - St.Air.TrueAirspeed), 0.0, 1.0); };
			TopHeight = std::fmax(TopHeight, Height);
			if (St.Phase == FlightPhase::Crashed) { Next(CheckPhase::Done); return; }

			switch (Phase)
			{
			case CheckPhase::Roll:
				C.Throttle = 1.0;
				C.FlapStage = 1;
				C.Pitch = St.Air.TrueAirspeed > 1.1 * Vs ? 0.5 : 0.0;
				if (Height > Rest + 6.0) { Next(CheckPhase::Climb); }
				break;
			case CheckPhase::Climb:
				C.Throttle = 1.0;
				Hold(Height < Rest + 40.0 ? 6.5 : 4.0); // over the trees at the strip's end first
				if (Height > Rest + 10.0) { C.bGearDown = false; }
				if (Height > Rest + 40.0) { C.FlapStage = 0; }
				bGearWentUp = bGearWentUp || St.GearExtension < 0.01;
				if (Height > Rest + 90.0 && bGearWentUp) { Next(CheckPhase::Sweep); }
				break;
			case CheckPhase::Sweep:
				Speed(1.7 * Vs);
				Hold(0.0);
				// Bank 35 deg each way (roll is a rate command, so steer it to the angle), then level.
				C.Roll = Time < 6.0 ? Clamp(2.0 * ((Time < 2.5 ? 0.6 : -0.6) - Bank(St)), -0.6, 0.6) : 0.0;
				C.Yaw = Time > 9.0 && Time < 10.5 ? 0.5 : 0.0;
				MaxBankRight = std::fmax(MaxBankRight, Bank(St));
				MaxBankLeft = std::fmax(MaxBankLeft, -Bank(St));
				if (Time > 13.0) { Next(CheckPhase::Configure); }
				break;
			case CheckPhase::Configure:
				Speed(1.35 * Vs);
				Hold(0.0);
				C.bGearDown = true;
				C.FlapStage = 2;
				bGearCameDown = bGearCameDown || St.GearExtension > 0.99;
				if (bGearCameDown && Time > 6.0) { Next(CheckPhase::Place); }
				break;
			case CheckPhase::Place:
				Speed(1.35 * Vs);
				Hold(0.0);
				break;
			case CheckPhase::Land:
			{
				const double Above = Height - Rest;
				C.Throttle = 0.0; // a metre up and over the threshold: power would only make it float down the strip
				if (St.HasWeightOnWheels())
				{
					if (!bTouched) { bTouched = true; TouchdownSink = LastSink; }
					C.Throttle = 0.0;
					C.Brake = 1.0;
					if (St.Velocity.Length() < 0.5) { C.bParkingBrake = true; Next(CheckPhase::Done); }
				}
				else
				{
					Hold(-Clamp(0.45 * Above, 0.4, 1.2), 0.35);
				}
				break;
			}
			case CheckPhase::Done:
			default:
				C.Throttle = 0.0;
				C.Brake = 1.0;
				break;
			}
			LastSink = Sink;
			if (Phase != CheckPhase::Done && (Time > 60.0 || Total > 180.0)) { bTimedOut = true; Next(CheckPhase::Done); }
		}

	private:
		double LastSink = 0.0;

		void Next(CheckPhase To) { Phase = To; Time = 0.0; }
	};
} // namespace AV::Flight
