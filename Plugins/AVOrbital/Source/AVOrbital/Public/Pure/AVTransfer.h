// Copyright AetherVoxel. All rights reserved.
//
// AVTransfer.h — transfer planning for the orbital autopilot: planet <-> moon on rails.
//
//   Lambert        universal-variable solver (Bate, Mueller & White; Curtis Alg. 5.2): the velocity
//                  that takes r1 to r2 in a given time around one primary.
//   ToChild        planet orbit -> moon: grid over (departure time, time of flight) for the cheapest
//                  Lambert arc to the moon, then aim off the moon's centre by the impact parameter
//                  b = rp sqrt(1 + 2 mu / (rp v_inf^2)) and correct b with the patched-conic predictor
//                  until the periapsis inside the moon's SOI is the requested one.
//   ToParent       moon orbit -> planet: start from the analytic escape (asymptote aligned with the
//                  v_inf that drops the periapsis at the planet to the requested radius), then refine
//                  burn time and prograde/normal delta-v against the predictor.
//   Circularize    the burn at periapsis that makes the orbit circular.
//
// Burns are impulsive delta-v in the primary's non-rotating axes (BCI). The autopilot applies them
// instantly; with a 2-3 g drive the real burn would take well under a minute, so the error is small
// and the predictor's arrival corrections absorb it.

#pragma once

#include "Pure/AVPatchedConics.h"

#include <string>
#include <vector>

namespace AV::Orbital
{
	/** Velocities at r1 and r2 for a single-revolution transfer of duration Tof (prograde w.r.t. Normal). */
	inline bool SolveLambert(const DVec3& R1, const DVec3& R2, double Tof, double Mu, const DVec3& Normal, DVec3& OutV1, DVec3& OutV2)
	{
		const double Rm1 = R1.Length(), Rm2 = R2.Length();
		if (Rm1 <= 0.0 || Rm2 <= 0.0 || Tof <= 0.0 || Mu <= 0.0)
		{
			return false;
		}
		const double CosD = ClampD(Dot(R1, R2) / (Rm1 * Rm2), -1.0, 1.0);
		double DTheta = std::acos(CosD);
		if (Dot(Cross(R1, R2), Normal) < 0.0)
		{
			DTheta = TwoPi - DTheta;
		}
		const double SinD = std::sin(DTheta);
		if (std::fabs(1.0 - CosD) < 1e-12 || std::fabs(SinD) < 1e-9)
		{
			return false; // 0 or 180 deg: the transfer plane is undefined
		}
		const double A = SinD * std::sqrt(Rm1 * Rm2 / (1.0 - CosD));
		const double SqrtMu = std::sqrt(Mu);

		auto Y = [&](double Z)
		{
			double S, C;
			Stumpff(Z, S, C);
			return Rm1 + Rm2 + A * (Z * S - 1.0) / std::sqrt(C);
		};
		auto F = [&](double Z)
		{
			double S, C;
			Stumpff(Z, S, C);
			const double Yv = Rm1 + Rm2 + A * (Z * S - 1.0) / std::sqrt(C);
			return std::pow(Yv / C, 1.5) * S + A * std::sqrt(Yv) - SqrtMu * Tof;
		};

		// Single revolution: z < 4 pi^2. F increases with z where y > 0.
		double Hi = 4.0 * Pi * Pi - 1e-6;
		double Lo = -4.0 * Pi * Pi;
		while (Lo > -1e4 && F(Lo) > 0.0) { Lo *= 2.0; }
		if (Y(Lo) < 0.0)
		{
			// Raise Lo to where y turns positive (A > 0 case).
			double L = Lo, H = Hi;
			for (int I = 0; I < 200; ++I)
			{
				const double M = 0.5 * (L + H);
				if (Y(M) < 0.0) { L = M; } else { H = M; }
			}
			Lo = H;
		}
		if (F(Lo) > 0.0 || F(Hi) < 0.0)
		{
			return false;
		}
		for (int I = 0; I < 200; ++I)
		{
			const double M = 0.5 * (Lo + Hi);
			if (F(M) < 0.0) { Lo = M; } else { Hi = M; }
			if (Hi - Lo < 1e-14 * (std::fabs(M) + 1.0)) { break; }
		}
		const double Yv = Y(0.5 * (Lo + Hi));
		const double Fl = 1.0 - Yv / Rm1;
		const double G = A * std::sqrt(Yv / Mu);
		const double GDot = 1.0 - Yv / Rm2;
		OutV1 = (R2 - R1 * Fl) / G;
		OutV2 = (R2 * GDot - R1) / G;
		return true;
	}

	struct Burn
	{
		double Time = 0.0;
		DVec3 DeltaV;        // BCI axes of Body
		int Body = 0;
	};

	struct TransferPlan
	{
		bool bValid = false;
		std::string Error;
		int From = 0;
		int Target = 0;
		Burn Departure;
		double ArrivalTime = 0.0;        // SOI change
		double PeriapsisRadius = 0.0;    // around the target, as predicted
		double PeriapsisTime = 0.0;
		std::vector<ConicPatch> Trajectory;
	};

	/** Delta-v (BCI) that circularises the orbit at the state's position (horizontal, same sense). */
	inline DVec3 CircularizeDeltaV(const KinematicState& S, double Mu)
	{
		const DVec3 Up = S.Position.Normalized();
		DVec3 Horizontal = S.Velocity - Up * Dot(S.Velocity, Up);
		if (Horizontal.LengthSquared() < 1e-12)
		{
			return {};
		}
		Horizontal = Horizontal.Normalized();
		return Horizontal * CircularSpeed(Mu, S.Position.Length()) - S.Velocity;
	}

	/** Circular orbit state of radius R around a body: position along Dir, motion along Along (both BCI). */
	inline KinematicState CircularOrbitState(double Mu, double R, const DVec3& Dir, const DVec3& Along)
	{
		const DVec3 U = Dir.Normalized();
		DVec3 T = Along - U * Dot(Along, U);
		T = T.Normalized();
		return {U * R, T * CircularSpeed(Mu, R)};
	}

	namespace Detail
	{
		/** Predicted periapsis inside the target's SOI, or < 0 when the trajectory misses it. */
		inline double TargetPeriapsis(const StarSystem& Sys, int Body, const KinematicState& AfterBurn, double Tb, int Target,
			double Horizon, std::vector<ConicPatch>* OutPatches, double* OutArrival, double* OutPeriTime)
		{
			PredictOptions O;
			O.MaxPatches = 2;
			O.Horizon = Horizon;
			O.bSkipLastPatchSearch = true;
			std::vector<ConicPatch> P = PredictTrajectory(Sys, Body, AfterBurn, Tb, O);
			const int Idx = FindPatch(P, Target);
			if (Idx < 0)
			{
				return -1.0;
			}
			const ConicPatch& Pt = P[static_cast<size_t>(Idx)];
			if (!(Pt.Orbit.TimeToPeriapsis < Infinity))
			{
				return -1.0;
			}
			if (OutPatches) { *OutPatches = P; }
			if (OutArrival) { *OutArrival = Pt.StartTime; }
			if (OutPeriTime) { *OutPeriTime = Pt.StartTime + Pt.Orbit.TimeToPeriapsis; }
			return Pt.Orbit.PeriapsisRadius;
		}
	} // namespace Detail

	/**
	 * Plan the departure burn from an orbit around Body to Target, a moon of Body, arriving with
	 * periapsis radius PeriapsisRadius (m from the moon's centre).
	 */
	inline TransferPlan PlanTransferToChild(const StarSystem& Sys, int Body, const KinematicState& Ship, double T0, int Target,
		double PeriapsisRadius, double EarliestDelay = 60.0)
	{
		TransferPlan Plan;
		Plan.From = Body;
		Plan.Target = Target;
		if (Target < 0 || Sys.Body(Target).Parent != Body)
		{
			Plan.Error = "target is not a moon of the current body";
			return Plan;
		}
		const double Mu = Sys.MuOf(Body);
		const OrbitDescription O = DescribeOrbit(Ship, Mu);
		if (!O.IsClosed())
		{
			Plan.Error = "not in a closed orbit";
			return Plan;
		}
		const DVec3 Normal = O.AngularMomentum.Normalized();
		const double RTarget = Sys.Body(Target).Orbit.SemiMajorAxis;
		const double At = 0.5 * (O.SemiMajorAxis + RTarget);
		const double TofH = Pi * std::sqrt(At * At * At / Mu);

		// Cost of the Lambert arc to point Aim (relative offset from the moon centre) for (tb, tof).
		auto ArcDv = [&](double Tb, double Tof, const DVec3& Aim, DVec3* OutDv)
		{
			const KinematicState S = Propagate(Ship, Mu, Tb - T0);
			const KinematicState M = Sys.StateInParent(Target, Tb + Tof);
			DVec3 V1, V2;
			if (!SolveLambert(S.Position, M.Position + Aim, Tof, Mu, Normal, V1, V2))
			{
				return Infinity;
			}
			const DVec3 Dv = V1 - S.Velocity;
			if (OutDv) { *OutDv = Dv; }
			return Dv.Length();
		};

		// 1. Coarse grid for the cheapest arc to the moon's centre.
		double BestTb = 0.0, BestTof = 0.0, BestCost = Infinity;
		const int NTb = 72, NTof = 17;
		for (int I = 0; I < NTb; ++I)
		{
			const double Tb = T0 + EarliestDelay + O.Period * I / NTb;
			for (int J = 0; J < NTof; ++J)
			{
				const double Tof = TofH * (0.55 + 0.9 * J / (NTof - 1));
				const double C = ArcDv(Tb, Tof, {}, nullptr);
				if (C < BestCost)
				{
					BestCost = C;
					BestTb = Tb;
					BestTof = Tof;
				}
			}
		}
		if (!(BestCost < Infinity))
		{
			Plan.Error = "no Lambert solution";
			return Plan;
		}

		// 2. Coordinate descent on (tb, tof).
		double StepTb = O.Period / NTb, StepTof = TofH * 0.9 / (NTof - 1);
		for (int Iter = 0; Iter < 60 && (StepTb > 0.05 || StepTof > 0.5); ++Iter)
		{
			bool bImproved = false;
			const double Cand[4][2] = {{StepTb, 0}, {-StepTb, 0}, {0, StepTof}, {0, -StepTof}};
			for (const auto& D : Cand)
			{
				const double Tb = BestTb + D[0], Tof = BestTof + D[1];
				if (Tb < T0 + EarliestDelay || Tof <= 0.0)
				{
					continue;
				}
				const double C = ArcDv(Tb, Tof, {}, nullptr);
				if (C < BestCost)
				{
					BestCost = C;
					BestTb = Tb;
					BestTof = Tof;
					bImproved = true;
				}
			}
			if (!bImproved)
			{
				StepTb *= 0.5;
				StepTof *= 0.5;
			}
		}

		// 3. Aim off-centre by the impact parameter for the requested periapsis; correct with the predictor.
		const KinematicState ShipB = Propagate(Ship, Mu, BestTb - T0);
		const KinematicState MoonA = Sys.StateInParent(Target, BestTb + BestTof);
		DVec3 V1, V2;
		SolveLambert(ShipB.Position, MoonA.Position, BestTof, Mu, Normal, V1, V2);
		const DVec3 VInf = V2 - MoonA.Velocity;
		const double VInf2 = VInf.LengthSquared();
		const double MuT = Sys.MuOf(Target);
		DVec3 BDir = Cross(VInf, Normal);
		if (BDir.LengthSquared() < 1e-12)
		{
			BDir = Cross(VInf, DVec3{0, 0, 1});
		}
		BDir = BDir.Normalized(); // flyby angular momentum b x v_inf along the parking orbit's normal
		auto ImpactParameter = [&](double Rp) { return Rp * std::sqrt(1.0 + 2.0 * MuT / (Rp * VInf2)); };

		const double Horizon = BestTof * 2.0 + 86400.0;
		double B = ImpactParameter(PeriapsisRadius);
		double BestB = B, BestErr = Infinity;
		DVec3 BestDv;
		double PrevB = -1.0, PrevRp = 0.0;
		for (int Iter = 0; Iter < 12; ++Iter)
		{
			DVec3 Dv;
			if (!(ArcDv(BestTb, BestTof, BDir * B, &Dv) < Infinity))
			{
				break;
			}
			KinematicState After = ShipB;
			After.Velocity += Dv;
			const double Rp = Detail::TargetPeriapsis(Sys, Body, After, BestTb, Target, Horizon, nullptr, nullptr, nullptr);
			const double Err = Rp < 0.0 ? Infinity : std::fabs(Rp - PeriapsisRadius);
			if (Err < BestErr)
			{
				BestErr = Err;
				BestB = B;
				BestDv = Dv;
			}
			if (Rp < 0.0)
			{
				B *= 0.7; // missed the SOI: aim closer
				PrevB = -1.0;
				continue;
			}
			if (Err < 50.0)
			{
				break;
			}
			// Secant on rp(b), falling back to the b ~ rp scaling.
			double NextB = B * (PeriapsisRadius / Rp);
			if (PrevB > 0.0 && std::fabs(Rp - PrevRp) > 1e-6)
			{
				NextB = B + (PeriapsisRadius - Rp) * (B - PrevB) / (Rp - PrevRp);
			}
			PrevB = B;
			PrevRp = Rp;
			B = ClampD(NextB, 0.0, Sys.Body(Target).SoiRadius * 0.8);
		}
		if (!(BestErr < Infinity))
		{
			Plan.Error = "could not reach the target's sphere of influence";
			return Plan;
		}

		KinematicState After = ShipB;
		After.Velocity += BestDv;
		Plan.Departure = {BestTb, BestDv, Body};
		Plan.PeriapsisRadius = Detail::TargetPeriapsis(Sys, Body, After, BestTb, Target, Horizon, &Plan.Trajectory, &Plan.ArrivalTime, &Plan.PeriapsisTime);
		Plan.bValid = Plan.PeriapsisRadius > Sys.RadiusOf(Target);
		if (!Plan.bValid)
		{
			Plan.Error = "arrival periapsis is below the surface";
		}
		(void)BestB;
		return Plan;
	}

	/**
	 * Plan the escape from an orbit around Body (a moon) back to its parent, arriving with periapsis
	 * radius PeriapsisRadius around the parent.
	 */
	inline TransferPlan PlanTransferToParent(const StarSystem& Sys, int Body, const KinematicState& Ship, double T0,
		double PeriapsisRadius, double EarliestDelay = 60.0)
	{
		TransferPlan Plan;
		Plan.From = Body;
		Plan.Target = Body >= 0 ? Sys.Body(Body).Parent : -1;
		if (Body < 0 || Plan.Target < 0)
		{
			Plan.Error = "current body has no parent planet";
			return Plan;
		}
		const int Parent = Plan.Target;
		const double Mu = Sys.MuOf(Body);
		const double MuP = Sys.MuOf(Parent);
		const OrbitDescription O = DescribeOrbit(Ship, Mu);
		if (!O.IsClosed())
		{
			Plan.Error = "not in a closed orbit";
			return Plan;
		}
		const DVec3 Normal = O.AngularMomentum.Normalized();

		// Required v_inf: the transfer orbit from the moon's distance down to PeriapsisRadius, along the
		// moon's direction of motion, minus the moon's velocity.
		const KinematicState Moon = Sys.StateInParent(Body, T0);
		const double Rm = Moon.Position.Length();
		const double At = 0.5 * (Rm + PeriapsisRadius);
		const double VApo = VisViva(MuP, Rm, At);
		const DVec3 Tangent = (Moon.Velocity - Moon.Position.Normalized() * Dot(Moon.Velocity, Moon.Position.Normalized())).Normalized();
		const DVec3 VInfVec = Tangent * VApo - Moon.Velocity;
		const double VInf = VInfVec.Length();

		const double R0 = O.SemiMajorAxis; // ~circular parking orbit
		const double VDep = std::sqrt(VInf * VInf + 2.0 * Mu / R0);
		const double DvGuess = VDep - CircularSpeed(Mu, R0);
		const double Horizon = 20.0 * 86400.0;

		auto Evaluate = [&](double Tb, double DvPro, double DvNorm, std::vector<ConicPatch>* Out, double* Arr, double* PeriT)
		{
			const KinematicState S = Propagate(Ship, Mu, Tb - T0);
			KinematicState After = S;
			const DVec3 Pro = S.Velocity.Normalized();
			After.Velocity += Pro * DvPro + Normal * DvNorm;
			const double Rp = Detail::TargetPeriapsis(Sys, Body, After, Tb, Parent, Horizon, Out, Arr, PeriT);
			return Rp < 0.0 ? Infinity : std::fabs(Rp - PeriapsisRadius);
		};

		// 1. Scan the burn point around the parking orbit with the analytic delta-v.
		double BestTb = T0 + EarliestDelay, BestPro = DvGuess, BestNorm = 0.0, BestCost = Infinity;
		const int NTb = 96;
		for (int I = 0; I < NTb; ++I)
		{
			const double Tb = T0 + EarliestDelay + O.Period * I / NTb;
			for (double Scale : {0.9, 1.0, 1.15})
			{
				const double C = Evaluate(Tb, DvGuess * Scale, 0.0, nullptr, nullptr, nullptr);
				if (C < BestCost)
				{
					BestCost = C;
					BestTb = Tb;
					BestPro = DvGuess * Scale;
				}
			}
		}
		if (!(BestCost < Infinity))
		{
			Plan.Error = "no escape found";
			return Plan;
		}

		// 2. Coordinate descent on (tb, prograde, normal).
		double Steps[3] = {O.Period / NTb, DvGuess * 0.05, DvGuess * 0.05};
		for (int Iter = 0; Iter < 120 && BestCost > 100.0 && (Steps[0] > 0.05 || Steps[1] > 0.01); ++Iter)
		{
			bool bImproved = false;
			for (int Axis = 0; Axis < 3; ++Axis)
			{
				for (double Sgn : {1.0, -1.0})
				{
					double P[3] = {BestTb, BestPro, BestNorm};
					P[Axis] += Sgn * Steps[Axis];
					if (P[0] < T0 + EarliestDelay)
					{
						continue;
					}
					const double C = Evaluate(P[0], P[1], P[2], nullptr, nullptr, nullptr);
					if (C < BestCost)
					{
						BestCost = C;
						BestTb = P[0];
						BestPro = P[1];
						BestNorm = P[2];
						bImproved = true;
					}
				}
			}
			if (!bImproved)
			{
				for (double& S : Steps) { S *= 0.5; }
			}
		}

		const KinematicState S = Propagate(Ship, Mu, BestTb - T0);
		Plan.Departure = {BestTb, S.Velocity.Normalized() * BestPro + Normal * BestNorm, Body};
		Evaluate(BestTb, BestPro, BestNorm, &Plan.Trajectory, &Plan.ArrivalTime, &Plan.PeriapsisTime);
		const int Idx = FindPatch(Plan.Trajectory, Parent);
		Plan.PeriapsisRadius = Idx >= 0 ? Plan.Trajectory[static_cast<size_t>(Idx)].Orbit.PeriapsisRadius : 0.0;
		Plan.bValid = Idx >= 0 && Plan.PeriapsisRadius > Sys.RadiusOf(Parent);
		if (!Plan.bValid)
		{
			Plan.Error = "return periapsis is below the surface";
		}
		return Plan;
	}
} // namespace AV::Orbital
