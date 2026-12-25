// Copyright AetherVoxel. All rights reserved.
//
// AVPatchedConics.h — trajectory prediction across spheres of influence.
//
// A trajectory is a list of conic patches. Each patch is a Kepler orbit around one body, valid
// from its start time until the first event:
//
//   SoiExit         r reaches the body's SOI radius        -> next patch around the parent
//   SoiEntry        the ship enters a child body's SOI     -> next patch around the child
//   AtmosphereEntry r drops to the top of the atmosphere   -> stop (physics takes over)
//   Impact          r drops to the mean surface (airless)  -> stop
//   Horizon         prediction time limit reached          -> stop
//
// Event search uses conservative advancement: from each sample the step is bounded by
// (distance to the nearest event surface) / (closing-speed bound), so no crossing can be stepped
// over, and the crossing found is refined by bisection to ~1 ms. Every sample is an exact Kepler
// propagation from the patch start (no accumulated error). A closed orbit that can neither reach
// its SOI edge nor its floor and has no child bodies is skipped straight to the horizon.

#pragma once

#include "Pure/AVStarSystem.h"

#include <vector>

namespace AV::Orbital
{
	enum class PatchEnd : uint8_t
	{
		Horizon,
		SoiExit,
		SoiEntry,
		AtmosphereEntry,
		Impact,
	};

	inline const char* PatchEndName(PatchEnd E)
	{
		switch (E)
		{
		case PatchEnd::SoiExit: return "SOI exit";
		case PatchEnd::SoiEntry: return "SOI entry";
		case PatchEnd::AtmosphereEntry: return "Atmosphere";
		case PatchEnd::Impact: return "Impact";
		default: return "Horizon";
		}
	}

	struct ConicPatch
	{
		int Body = 0;                  // primary of this patch (-1 = star)
		double StartTime = 0.0;
		KinematicState Start;          // relative to Body, BCI axes
		double EndTime = 0.0;
		KinematicState End;
		PatchEnd EndReason = PatchEnd::Horizon;
		int NextBody = 0;              // primary of the next patch (SoiExit/SoiEntry)
		OrbitDescription Orbit;        // osculating orbit at the start
		double ClosestApproach = Infinity; // min radius reached within the patch (m)
		double ClosestApproachTime = 0.0;
		int Steps = 0; // of the event search (its cost)
	};

	struct PredictOptions
	{
		int MaxPatches = 5;
		double Horizon = 30.0 * 86400.0; // s after the start
		double MinStep = 0.5;            // s
		double TimeTolerance = 1e-3;     // s, bisection
		/** Treat the atmosphere top (airy bodies) as the floor; otherwise the mean surface. */
		bool bStopAtAtmosphere = true;
		/** Planners only need the osculating orbit of the last patch: skip its event search. */
		bool bSkipLastPatchSearch = false;
		/** SOI hysteresis, as AV.Frames.SoiHysteresis: leave at (1+h) SOI, enter at (1-h) SOI. Matching
		 *  the game's value makes predicted handoffs land where the frame subsystem really hands off. */
		double SoiHysteresis = 0.01;
	};

	/** Floor radius used for events around Body. */
	inline double FloorRadius(const StarSystem& Sys, int Body, bool bAtmosphere, PatchEnd& OutKind)
	{
		if (Body < 0)
		{
			OutKind = PatchEnd::Impact;
			return Sys.StarRadius;
		}
		const BodyDef& B = Sys.Body(Body);
		const double Air = B.AtmosphereTop();
		if (bAtmosphere && Air > 0.0)
		{
			OutKind = PatchEnd::AtmosphereEntry;
			return B.Env.Radius + Air;
		}
		OutKind = PatchEnd::Impact;
		return B.Env.Radius;
	}

	namespace Detail
	{
		struct EventProbe
		{
			// Signed distance to each event surface: positive = no event yet.
			double Exit = Infinity;
			double Floor = Infinity;
			double Child = Infinity;
			int ChildIndex = -1;
			double ClosingBound = 0.0; // m/s, upper bound on how fast any distance can shrink
		};

		inline EventProbe Probe(const StarSystem& Sys, int Body, const std::vector<int>& Kids, const KinematicState& S, double T, double Floor, double H)
		{
			EventProbe P;
			const double R = S.Position.Length();
			const double V = S.Velocity.Length();
			P.Exit = Sys.SoiOf(Body) * (1.0 + H) - R;
			P.Floor = R - Floor;
			P.ClosingBound = V;
			for (int K : Kids)
			{
				const KinematicState C = Sys.StateInParent(K, T);
				const double D = (S.Position - C.Position).Length() - Sys.Body(K).SoiRadius * (1.0 - H);
				const double Vc = (S.Velocity - C.Velocity).Length();
				if (Vc > P.ClosingBound) { P.ClosingBound = Vc; }
				if (D < P.Child)
				{
					P.Child = D;
					P.ChildIndex = K;
				}
			}
			return P;
		}
	} // namespace Detail

	/**
	 * Predict the trajectory of a ship given relative to Body at time T0.
	 * Returns at least one patch (unless the state is degenerate).
	 */
	inline std::vector<ConicPatch> PredictTrajectory(const StarSystem& Sys, int Body, const KinematicState& Ship, double T0,
		const PredictOptions& Opt = PredictOptions())
	{
		std::vector<ConicPatch> Out;
		const double TEnd = T0 + Opt.Horizon;
		int B = Body;
		KinematicState S0 = Ship;
		double TStart = T0;

		for (int PatchIndex = 0; PatchIndex < Opt.MaxPatches && TStart < TEnd; ++PatchIndex)
		{
			ConicPatch P;
			P.Body = B;
			P.StartTime = TStart;
			P.Start = S0;
			const double Mu = Sys.MuOf(B);
			P.Orbit = DescribeOrbit(S0, Mu);
			PatchEnd FloorKind;
			const double Floor = FloorRadius(Sys, B, Opt.bStopAtAtmosphere, FloorKind);
			const std::vector<int> Kids = Sys.Children(B);
			const double Soi = Sys.SoiOf(B) * (1.0 + Opt.SoiHysteresis);
			const double EntryScale = 1.0 - Opt.SoiHysteresis;

			auto At = [&](double T) { return Propagate(S0, Mu, T - TStart); };

			// Fast path: a closed orbit that never reaches the floor, the SOI edge or the innermost moon. Searching it
			// anyway for 30 days, in steps sized by the few km to the air below, froze the game for 0.1 to 0.6 s twice a
			// second in a low orbit (Kanpeki, playtest of PR 50).
			const bool bBounded = P.Orbit.IsClosed() && P.Orbit.ApoapsisRadius < Soi && P.Orbit.PeriapsisRadius > Floor;
			const bool bLastSkipped = Opt.bSkipLastPatchSearch && PatchIndex == Opt.MaxPatches - 1;
			if (bLastSkipped)
			{
				P.EndTime = TStart;
				P.End = S0;
				P.EndReason = PatchEnd::Horizon;
				P.ClosestApproach = P.Orbit.PeriapsisRadius;
				P.ClosestApproachTime = TStart + P.Orbit.TimeToPeriapsis;
				Out.push_back(P);
				break;
			}
			bool bMeetsMoon = false;
			for (const int K : Kids)
			{
				const BodyDef& M = Sys.Body(K);
				const double In = M.Orbit.SemiMajorAxis * (1.0 - M.Orbit.Eccentricity) - M.SoiRadius;
				const double Beyond = M.Orbit.SemiMajorAxis * (1.0 + M.Orbit.Eccentricity) + M.SoiRadius;
				bMeetsMoon = bMeetsMoon || (P.Orbit.ApoapsisRadius >= In && P.Orbit.PeriapsisRadius <= Beyond);
			}
			if (bBounded && !bMeetsMoon)
			{
				P.EndTime = TEnd;
				P.End = At(TEnd);
				P.EndReason = PatchEnd::Horizon;
				P.ClosestApproach = P.Orbit.PeriapsisRadius;
				P.ClosestApproachTime = TStart + P.Orbit.TimeToPeriapsis;
				Out.push_back(P);
				break;
			}

			// Step cap: a fraction of the orbit so the closest-approach tracking stays meaningful.
			double MaxStep = Opt.Horizon;
			if (P.Orbit.IsClosed())
			{
				MaxStep = P.Orbit.Period / 64.0;
			}
			else if (P.Orbit.Speed > 0.0)
			{
				MaxStep = (P.Orbit.Radius / P.Orbit.Speed) * 0.25 + 60.0;
			}

			double T = TStart;
			KinematicState S = S0;
			// A bounded orbit can only meet a moon: its distance to the floor and the SOI edge must not shorten the steps.
			auto ProbeAt = [&](const KinematicState& Sp, double Tp)
			{
				Detail::EventProbe Q = Detail::Probe(Sys, B, Kids, Sp, Tp, Floor, Opt.SoiHysteresis);
				if (bBounded)
				{
					Q.Exit = Q.Floor = Infinity;
				}
				return Q;
			};
			Detail::EventProbe Pr = ProbeAt(S, T);
			P.ClosestApproach = S.Position.Length();
			P.ClosestApproachTime = T;
			PatchEnd Reason = PatchEnd::Horizon;
			int Next = B;
			double THit = TEnd;

			while (T < TEnd)
			{
				double Nearest = Pr.Exit;
				if (Pr.Floor < Nearest) { Nearest = Pr.Floor; }
				if (Pr.Child < Nearest) { Nearest = Pr.Child; }
				double Dt = Pr.ClosingBound > 0.0 ? 0.5 * Nearest / Pr.ClosingBound : MaxStep;
				Dt = ClampD(Dt, Opt.MinStep, MaxStep);
				if (T + Dt > TEnd) { Dt = TEnd - T; }
				const double TN = T + Dt;
				const KinematicState SN = At(TN);
				const Detail::EventProbe PN = ProbeAt(SN, TN);
				++P.Steps;
				const double RN = SN.Position.Length();
				if (RN < P.ClosestApproach)
				{
					P.ClosestApproach = RN;
					P.ClosestApproachTime = TN;
				}

				// Which surface was crossed first? Bisect each crossed one and keep the earliest.
				bool bCrossed = false;
				double Best = TN;
				auto Refine = [&](auto Distance, PatchEnd Kind, int NextBody)
				{
					double Lo = T, Hi = TN;
					while (Hi - Lo > Opt.TimeTolerance)
					{
						const double Mid = 0.5 * (Lo + Hi);
						if (Distance(Mid) > 0.0) { Lo = Mid; } else { Hi = Mid; }
					}
					if (!bCrossed || Hi < Best)
					{
						bCrossed = true;
						Best = Hi;
						Reason = Kind;
						Next = NextBody;
					}
				};
				if (PN.Exit <= 0.0)
				{
					Refine([&](double Tm) { return Soi - At(Tm).Position.Length(); }, PatchEnd::SoiExit, B < 0 ? B : Sys.Body(B).Parent);
				}
				if (PN.Floor <= 0.0)
				{
					Refine([&](double Tm) { return At(Tm).Position.Length() - Floor; }, FloorKind, B);
				}
				if (PN.Child <= 0.0 && PN.ChildIndex >= 0)
				{
					const int K = PN.ChildIndex;
					Refine([&](double Tm) { return (At(Tm).Position - Sys.StateInParent(K, Tm).Position).Length() - Sys.Body(K).SoiRadius * EntryScale; },
						PatchEnd::SoiEntry, K);
				}
				if (bCrossed)
				{
					THit = Best;
					break;
				}
				T = TN;
				S = SN;
				Pr = PN;
			}

			P.EndTime = THit;
			P.End = At(THit);
			P.EndReason = Reason;
			P.NextBody = Next;
			if (P.End.Position.Length() < P.ClosestApproach)
			{
				P.ClosestApproach = P.End.Position.Length();
				P.ClosestApproachTime = THit;
			}
			Out.push_back(P);

			if (Reason != PatchEnd::SoiExit && Reason != PatchEnd::SoiEntry)
			{
				break;
			}
			S0 = Sys.Transfer(P.End, B, Next, THit);
			B = Next;
			TStart = THit;
		}
		return Out;
	}

	/** First patch around Body (searching from index From), or -1. */
	inline int FindPatch(const std::vector<ConicPatch>& Patches, int Body, int From = 0)
	{
		for (int I = From; I < static_cast<int>(Patches.size()); ++I)
		{
			if (Patches[static_cast<size_t>(I)].Body == Body)
			{
				return I;
			}
		}
		return -1;
	}

	/** Ship state on a predicted trajectory at time T (clamped to the trajectory), with its body. */
	inline KinematicState StateOnTrajectory(const StarSystem& Sys, const std::vector<ConicPatch>& Patches, double T, int& OutBody)
	{
		for (const ConicPatch& P : Patches)
		{
			if (T <= P.EndTime || &P == &Patches.back())
			{
				const double Tc = ClampD(T, P.StartTime, P.EndTime);
				OutBody = P.Body;
				return Propagate(P.Start, Sys.MuOf(P.Body), Tc - P.StartTime);
			}
		}
		OutBody = -1;
		return {};
	}
} // namespace AV::Orbital
