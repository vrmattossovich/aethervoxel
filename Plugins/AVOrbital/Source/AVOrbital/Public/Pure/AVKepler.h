// Copyright AetherVoxel. All rights reserved.
//
// AVKepler.h — two-body (Kepler) orbits: elements, state vectors, propagation, orbit readout.
//
// All functions are pure C++17 (no Unreal), double precision, SI units. A "state" is position and
// velocity of a small body RELATIVE TO ITS PRIMARY, in non-rotating axes (the System frame's axes
// translated to the primary's centre: "body-centred inertial", BCI). Mu = G M of the primary.
//
// Propagation uses the universal variable chi (Battin; Curtis, Algorithm 3.4), which handles
// circular, elliptic, parabolic and hyperbolic orbits with one formula:
//
//   F(chi) = (r0 vr0 / sqrt(mu)) chi^2 C(z) + (1 - alpha r0) chi^3 S(z) + r0 chi - sqrt(mu) dt = 0
//   z = alpha chi^2,  alpha = 2/r0 - v0^2/mu  (= 1/a)
//
// dF/dchi equals the radius r(chi) > 0, so F is strictly increasing: we bracket the root and run a
// safeguarded Newton (falls back to bisection), which can never diverge. Elliptic propagation first
// reduces dt modulo the period, so a moon on rails stays exact after years of universal time.
//
// Then the Lagrange coefficients give the new state:
//   f = 1 - chi^2 C / r0             g = dt - chi^3 S / sqrt(mu)
//   fdot = sqrt(mu) (alpha chi^3 S - chi) / (r r0)    gdot = 1 - chi^2 C / r

#pragma once

#include "Pure/AVMath.h"
#include "Pure/AVFrames.h"

#include <cmath>
#include <limits>

namespace AV::Orbital
{
	constexpr double Infinity = std::numeric_limits<double>::infinity();

	inline double ClampD(double V, double Lo, double Hi) { return V < Lo ? Lo : (V > Hi ? Hi : V); }

	/** Wrap an angle to [0, 2 pi). */
	inline double WrapTwoPi(double A)
	{
		A = std::fmod(A, TwoPi);
		return A < 0.0 ? A + TwoPi : A;
	}

	/** Wrap an angle to [-pi, pi). */
	inline double WrapPi(double A)
	{
		A = WrapTwoPi(A + Pi);
		return A - Pi;
	}

	// --- Stumpff functions ---------------------------------------------------------------------

	/** S(z) and C(z), with a series near zero where the closed forms lose all their digits. */
	inline void Stumpff(double Z, double& S, double& C)
	{
		if (Z > 1e-3)
		{
			const double Sz = std::sqrt(Z);
			S = (Sz - std::sin(Sz)) / (Z * Sz);
			C = (1.0 - std::cos(Sz)) / Z;
		}
		else if (Z < -1e-3)
		{
			const double Sz = std::sqrt(-Z);
			S = (std::sinh(Sz) - Sz) / (-Z * Sz);
			C = (std::cosh(Sz) - 1.0) / (-Z);
		}
		else
		{
			// Taylor series to z^4: error < 1e-19 for |z| <= 1e-3.
			S = 1.0 / 6.0 - Z / 120.0 + Z * Z / 5040.0 - Z * Z * Z / 362880.0 + Z * Z * Z * Z / 39916800.0;
			C = 0.5 - Z / 24.0 + Z * Z / 720.0 - Z * Z * Z / 40320.0 + Z * Z * Z * Z / 3628800.0;
		}
	}

	// --- Classical elements --------------------------------------------------------------------

	/**
	 * Classical elements of a closed orbit (rails for celestial bodies). Angles in radians, in the
	 * parent's non-rotating axes: the reference plane is XY (the ecliptic), the reference direction +X.
	 */
	struct OrbitalElements
	{
		double SemiMajorAxis = 1.0;     // m
		double Eccentricity = 0.0;      // [0, 1)
		double Inclination = 0.0;       // rad
		double AscendingNode = 0.0;     // rad, longitude of the ascending node
		double ArgOfPeriapsis = 0.0;    // rad
		double MeanAnomalyAtEpoch = 0.0;// rad, at Epoch
		double Epoch = 0.0;             // s of universal time
	};

	inline double MeanMotion(double SemiMajorAxis, double Mu)
	{
		return std::sqrt(Mu / (SemiMajorAxis * SemiMajorAxis * SemiMajorAxis));
	}

	inline double OrbitalPeriod(double SemiMajorAxis, double Mu)
	{
		return TwoPi / MeanMotion(SemiMajorAxis, Mu);
	}

	/** Eccentric anomaly from mean anomaly (elliptic). Newton with a cubic-safe start, |error| < 1e-15. */
	inline double SolveKepler(double M, double E)
	{
		M = WrapPi(M);
		double Ea = E < 0.8 ? M : (M >= 0.0 ? Pi : -Pi);
		for (int I = 0; I < 50; ++I)
		{
			const double F = Ea - E * std::sin(Ea) - M;
			const double Fp = 1.0 - E * std::cos(Ea);
			const double D = F / Fp;
			Ea -= D;
			if (std::fabs(D) < 1e-15)
			{
				break;
			}
		}
		return Ea;
	}

	/** Rotation perifocal -> parent axes: Rz(Omega) Rx(i) Rz(omega). */
	inline DQuat PerifocalToParent(double AscendingNode, double Inclination, double ArgOfPeriapsis)
	{
		return DQuat::FromAxisAngle({0, 0, 1}, AscendingNode) * DQuat::FromAxisAngle({1, 0, 0}, Inclination)
			* DQuat::FromAxisAngle({0, 0, 1}, ArgOfPeriapsis);
	}

	/** State relative to the primary at universal time T. */
	inline KinematicState ElementsToState(const OrbitalElements& El, double Mu, double T)
	{
		const double A = El.SemiMajorAxis;
		const double E = El.Eccentricity;
		const double N = MeanMotion(A, Mu);
		// Reduce (T - Epoch) by whole periods before multiplying, so huge T keeps its precision.
		const double Period = TwoPi / N;
		const double Dt = std::fmod(T - El.Epoch, Period);
		const double M = El.MeanAnomalyAtEpoch + N * Dt;
		const double Ea = SolveKepler(M, E);
		const double CosE = std::cos(Ea), SinE = std::sin(Ea);
		const double B = A * std::sqrt(1.0 - E * E);
		const double R = A * (1.0 - E * CosE);
		const DVec3 Pf{A * (CosE - E), B * SinE, 0.0};
		const double EDot = N * A / R;
		const DVec3 Vf{-A * SinE * EDot, B * CosE * EDot, 0.0};
		const DQuat Q = PerifocalToParent(El.AscendingNode, El.Inclination, El.ArgOfPeriapsis);
		return {Q.Rotate(Pf), Q.Rotate(Vf)};
	}

	// --- Orbit description (state -> elements and readout) --------------------------------------

	enum class ConicKind : uint8_t
	{
		Elliptic,
		Parabolic,
		Hyperbolic,
		Degenerate, // radial or zero state: no meaningful conic
	};

	/** Everything a HUD, a planner or a test wants to know about an osculating orbit. */
	struct OrbitDescription
	{
		ConicKind Kind = ConicKind::Degenerate;
		double Mu = 0.0;
		double Energy = 0.0;            // v^2/2 - mu/r, J/kg
		DVec3 AngularMomentum;          // h = r x v
		DVec3 EccentricityVector;       // points at periapsis
		double SemiMajorAxis = Infinity;// m; negative for hyperbolas, infinite for parabolas
		double Eccentricity = 0.0;
		double SemiLatusRectum = 0.0;   // p = h^2 / mu
		double Inclination = 0.0;       // rad
		double AscendingNode = 0.0;     // rad
		double ArgOfPeriapsis = 0.0;    // rad
		double TrueAnomaly = 0.0;       // rad
		double PeriapsisRadius = 0.0;   // m
		double ApoapsisRadius = Infinity; // m, infinite when open
		double Period = Infinity;       // s, infinite when open
		double TimeSincePeriapsis = 0.0;// s; negative while approaching periapsis on an open orbit
		double TimeToPeriapsis = Infinity; // s, next periapsis (infinite if it lies in the past on an open orbit)
		double TimeToApoapsis = Infinity;  // s, next apoapsis (closed orbits only)
		double Radius = 0.0;
		double Speed = 0.0;
		double RadialSpeed = 0.0;       // m/s, > 0 climbing

		bool IsClosed() const { return Kind == ConicKind::Elliptic; }
	};

	/** Time since periapsis for true anomaly Nu on a conic (e, a, mu). */
	inline double TimeSincePeriapsisFromTrueAnomaly(double Nu, double E, double A, double P, double Mu)
	{
		if (E < 1.0 - 1e-9)
		{
			const double Ea = 2.0 * std::atan2(std::sqrt(1.0 - E) * std::sin(Nu * 0.5), std::sqrt(1.0 + E) * std::cos(Nu * 0.5));
			return (Ea - E * std::sin(Ea)) / MeanMotion(A, Mu);
		}
		if (E > 1.0 + 1e-9)
		{
			const double X = std::sqrt((E - 1.0) / (E + 1.0)) * std::tan(Nu * 0.5);
			const double H = 2.0 * std::atanh(ClampD(X, -1.0 + 1e-16, 1.0 - 1e-16));
			const double Na = -A; // a < 0
			return (E * std::sinh(H) - H) / std::sqrt(Mu / (Na * Na * Na));
		}
		// Barker's equation (parabola).
		const double D = std::tan(Nu * 0.5);
		return 0.5 * std::sqrt(P * P * P / Mu) * (D + D * D * D / 3.0);
	}

	inline OrbitDescription DescribeOrbit(const KinematicState& S, double Mu)
	{
		OrbitDescription O;
		O.Mu = Mu;
		const DVec3& R = S.Position;
		const DVec3& V = S.Velocity;
		const double Rm = R.Length();
		const double V2 = V.LengthSquared();
		O.Radius = Rm;
		O.Speed = std::sqrt(V2);
		if (Rm <= 0.0 || Mu <= 0.0)
		{
			return O;
		}
		O.RadialSpeed = Dot(R, V) / Rm;
		O.Energy = 0.5 * V2 - Mu / Rm;
		O.AngularMomentum = Cross(R, V);
		const double H = O.AngularMomentum.Length();
		O.EccentricityVector = Cross(V, O.AngularMomentum) / Mu - R / Rm;
		O.Eccentricity = O.EccentricityVector.Length();
		O.SemiLatusRectum = H * H / Mu;
		if (H < 1e-9 * Rm * (O.Speed + 1.0))
		{
			O.Kind = ConicKind::Degenerate; // radial trajectory
			O.PeriapsisRadius = 0.0;
			O.SemiMajorAxis = std::fabs(O.Energy) > 0.0 ? -Mu / (2.0 * O.Energy) : Infinity;
			return O;
		}

		const double E = O.Eccentricity;
		if (std::fabs(E - 1.0) < 1e-9)
		{
			O.Kind = ConicKind::Parabolic;
			O.SemiMajorAxis = Infinity;
		}
		else
		{
			O.Kind = E < 1.0 ? ConicKind::Elliptic : ConicKind::Hyperbolic;
			O.SemiMajorAxis = -Mu / (2.0 * O.Energy);
		}
		O.PeriapsisRadius = O.SemiLatusRectum / (1.0 + E);
		if (O.Kind == ConicKind::Elliptic)
		{
			O.ApoapsisRadius = O.SemiLatusRectum / (1.0 - E);
			O.Period = OrbitalPeriod(O.SemiMajorAxis, Mu);
		}

		// Orientation. Node vector n = z x h; equatorial and circular cases get conventional fallbacks.
		const DVec3 Hn = O.AngularMomentum / H;
		O.Inclination = std::acos(ClampD(Hn.Z, -1.0, 1.0));
		const DVec3 Node{-O.AngularMomentum.Y, O.AngularMomentum.X, 0.0};
		const double Nm = Node.Length();
		const bool bEquatorial = Nm < 1e-11 * H;
		const bool bCircular = E < 1e-11;
		O.AscendingNode = bEquatorial ? 0.0 : WrapTwoPi(std::atan2(Node.Y, Node.X));
		const DVec3 NodeDir = bEquatorial ? DVec3{1.0, 0.0, 0.0} : Node / Nm;
		// Reference direction for angles inside the orbital plane.
		const DVec3 Ref = bCircular ? NodeDir : O.EccentricityVector / E;
		O.ArgOfPeriapsis = bCircular ? 0.0
			: WrapTwoPi(std::atan2(Dot(Cross(NodeDir, Ref), Hn), Dot(NodeDir, Ref)));
		O.TrueAnomaly = WrapTwoPi(std::atan2(Dot(Cross(Ref, R), Hn), Dot(Ref, R)));

		// Timing.
		const double NuSigned = WrapPi(O.TrueAnomaly);
		O.TimeSincePeriapsis = TimeSincePeriapsisFromTrueAnomaly(NuSigned, E, O.SemiMajorAxis, O.SemiLatusRectum, Mu);
		if (O.Kind == ConicKind::Elliptic)
		{
			const double Tp = WrapTwoPi(-O.TimeSincePeriapsis / O.Period * TwoPi) / TwoPi * O.Period;
			O.TimeToPeriapsis = Tp;
			O.TimeToApoapsis = std::fmod(Tp + 0.5 * O.Period, O.Period);
		}
		else
		{
			O.TimeToPeriapsis = O.TimeSincePeriapsis < 0.0 ? -O.TimeSincePeriapsis : Infinity;
		}
		return O;
	}

	/**
	 * DescribeOrbit for a readout (HUD, orbit display). A bound state (negative energy) always reads
	 * as closed. Near-radial bound states are the norm on a slow-spinning airless world: standing near
	 * a pole of the tidally locked Moon, or the vertical last part of a landing burn. There h -> 0 and
	 * DescribeOrbit calls the state Degenerate, or rounding puts e a hair above 1 (Hyperbolic), and a
	 * display showed ESCAPE. Here the degenerate ellipse is kept: e just under 1, periapsis near the
	 * centre, apoapsis 2a - rp, and times from the eccentric anomaly (e cos E = 1 - r/a,
	 * e sin E = r.v / sqrt(mu a)), which stays well defined as e -> 1. Propagation and planning keep
	 * using DescribeOrbit.
	 */
	inline OrbitDescription DescribeOrbitForReadout(const KinematicState& S, double Mu)
	{
		OrbitDescription O = DescribeOrbit(S, Mu);
		if (O.Kind == ConicKind::Elliptic || !(O.Energy < 0.0) || O.Radius <= 0.0 || Mu <= 0.0)
		{
			return O;
		}
		O.Kind = ConicKind::Elliptic;
		O.Eccentricity = O.Eccentricity < 1.0 - 1e-12 ? O.Eccentricity : 1.0 - 1e-12;
		const double A = -Mu / (2.0 * O.Energy);
		O.SemiMajorAxis = A;
		const double Rp = O.SemiLatusRectum / (1.0 + O.Eccentricity);
		O.PeriapsisRadius = Rp;
		O.ApoapsisRadius = 2.0 * A - Rp;
		O.Period = OrbitalPeriod(A, Mu);
		const double EcosE = 1.0 - O.Radius / A;
		const double EsinE = Dot(S.Position, S.Velocity) / std::sqrt(Mu * A);
		double Ea = std::atan2(EsinE, EcosE);
		if (Ea < 0.0)
		{
			Ea += TwoPi;
		}
		const double N = TwoPi / O.Period;
		const double M = Ea - EsinE; // mean anomaly, 0..2pi
		O.TimeSincePeriapsis = M / N;
		O.TimeToPeriapsis = (TwoPi - M) / N;
		const double ToApo = (Pi - M) / N;
		O.TimeToApoapsis = ToApo >= 0.0 ? ToApo : ToApo + O.Period;
		return O;
	}

	/** Elements (closed orbits only) for a state at universal time T: inverse of ElementsToState. */
	inline bool StateToElements(const KinematicState& S, double Mu, double T, OrbitalElements& Out)
	{
		const OrbitDescription O = DescribeOrbit(S, Mu);
		if (!O.IsClosed())
		{
			return false;
		}
		Out.SemiMajorAxis = O.SemiMajorAxis;
		Out.Eccentricity = O.Eccentricity;
		Out.Inclination = O.Inclination;
		Out.AscendingNode = O.AscendingNode;
		Out.ArgOfPeriapsis = O.ArgOfPeriapsis;
		Out.MeanAnomalyAtEpoch = WrapTwoPi(O.TimeSincePeriapsis * MeanMotion(O.SemiMajorAxis, Mu));
		Out.Epoch = T;
		return true;
	}

	// --- Propagation ---------------------------------------------------------------------------

	/**
	 * Advance a two-body state by Dt seconds (any sign, any conic). Exact up to rounding; energy and
	 * angular momentum are conserved to ~1e-12 relative. Returns false only for a degenerate state.
	 */
	inline bool PropagateKepler(const KinematicState& S0, double Mu, double Dt, KinematicState& Out)
	{
		const DVec3& R0 = S0.Position;
		const DVec3& V0 = S0.Velocity;
		const double Rm0 = R0.Length();
		if (Rm0 <= 0.0 || Mu <= 0.0)
		{
			Out = S0;
			return false;
		}
		if (Dt == 0.0)
		{
			Out = S0;
			return true;
		}
		const double SqrtMu = std::sqrt(Mu);
		const double Vr0 = Dot(R0, V0) / Rm0;
		const double Alpha = 2.0 / Rm0 - V0.LengthSquared() / Mu;

		// Closed orbit: drop whole periods (keeps chi small and the result exact for long rails).
		if (Alpha > 1e-15)
		{
			const double Period = TwoPi / (SqrtMu * Alpha * std::sqrt(Alpha));
			Dt = std::fmod(Dt, Period);
			if (Dt == 0.0)
			{
				Out = S0;
				return true;
			}
		}

		const double K1 = Rm0 * Vr0 / SqrtMu;
		const double K2 = 1.0 - Alpha * Rm0;
		auto F = [&](double Chi, double& Deriv)
		{
			const double Z = Alpha * Chi * Chi;
			double S, C;
			Stumpff(Z, S, C);
			Deriv = K1 * Chi * (1.0 - Z * S) + K2 * Chi * Chi * C + Rm0; // = r(chi) > 0
			return K1 * Chi * Chi * C + K2 * Chi * Chi * Chi * S + Rm0 * Chi - SqrtMu * Dt;
		};

		// Bracket: F is increasing, F(0) = -sqrt(mu) dt.
		double Lo = 0.0, Hi = 0.0;
		double Guess = SqrtMu * Dt / Rm0;
		if (Alpha > 1e-15)
		{
			Guess = SqrtMu * Alpha * Dt;
		}
		else if (Alpha < -1e-15)
		{
			// Vallado's hyperbolic start: chi ~ sign(dt) sqrt(-a) ln(...). Newton from the linear guess
			// would crawl down the exponential branch one sqrt(-a) per step.
			const double A = 1.0 / Alpha;
			const double Sg = Dt > 0.0 ? 1.0 : -1.0;
			const double Num = -2.0 * Mu * Alpha * Dt;
			const double Den = Dot(R0, V0) + Sg * std::sqrt(-Mu * A) * (1.0 - Rm0 * Alpha);
			if (Num / Den > 0.0)
			{
				Guess = Sg * std::sqrt(-A) * std::log(Num / Den);
			}
		}
		if (Dt > 0.0)
		{
			Hi = Guess > 0.0 ? Guess : 1.0;
			double D;
			for (int I = 0; I < 200 && F(Hi, D) < 0.0; ++I)
			{
				Lo = Hi;
				Hi *= 2.0;
			}
		}
		else
		{
			Lo = Guess < 0.0 ? Guess : -1.0;
			double D;
			for (int I = 0; I < 200 && F(Lo, D) > 0.0; ++I)
			{
				Hi = Lo;
				Lo *= 2.0;
			}
		}
		double Chi = ClampD(Guess, Lo, Hi);
		double PrevAbsF = Infinity;
		for (int I = 0; I < 200; ++I)
		{
			double D;
			const double Fv = F(Chi, D);
			if (Fv < 0.0) { Lo = Chi; } else { Hi = Chi; }
			double Next = Chi - Fv / D;
			if (!(Next > Lo && Next < Hi) || std::fabs(Fv) > 0.5 * PrevAbsF)
			{
				Next = 0.5 * (Lo + Hi); // Newton left the bracket or is crawling: bisect
			}
			PrevAbsF = std::fabs(Fv);
			const double Step = std::fabs(Next - Chi);
			Chi = Next;
			if (Step <= 1e-13 * (std::fabs(Chi) + 1e-6) || Hi - Lo <= 1e-15 * (std::fabs(Chi) + 1e-6))
			{
				break;
			}
		}

		const double Z = Alpha * Chi * Chi;
		double S, C;
		Stumpff(Z, S, C);
		const double Fl = 1.0 - Chi * Chi * C / Rm0;
		const double Gl = Dt - Chi * Chi * Chi * S / SqrtMu;
		const DVec3 R = R0 * Fl + V0 * Gl;
		const double Rm = R.Length();
		const double FDot = SqrtMu / (Rm * Rm0) * (Alpha * Chi * Chi * Chi * S - Chi);
		const double GDot = 1.0 - Chi * Chi * C / Rm;
		Out = {R, R0 * FDot + V0 * GDot};
		return true;
	}

	inline KinematicState Propagate(const KinematicState& S0, double Mu, double Dt)
	{
		KinematicState Out;
		PropagateKepler(S0, Mu, Dt, Out);
		return Out;
	}

	// --- Handy speeds ------------------------------------------------------------------------------

	inline double CircularSpeed(double Mu, double R) { return std::sqrt(Mu / R); }
	inline double EscapeSpeed(double Mu, double R) { return std::sqrt(2.0 * Mu / R); }
	/** Vis-viva: speed at radius R on an orbit of semi-major axis A. */
	inline double VisViva(double Mu, double R, double A) { return std::sqrt(Mu * (2.0 / R - 1.0 / A)); }

	/**
	 * Body-centred inertial <-> rotating body frame (the frame terrain, physics and the engine use).
	 * Unlike FrameState::ToParent/FromParent these never add the body's System position (~1e11 m), so
	 * no precision is lost: BCI stays metres from the body centre.
	 *   r_bci = R r_loc            v_bci = R v_loc + w x r_bci
	 */
	inline KinematicState FrameLocalToBci(const FrameState& F, const KinematicState& Local)
	{
		const DVec3 R = F.Orientation.Rotate(Local.Position);
		return {R, F.Orientation.Rotate(Local.Velocity) + Cross(F.AngularVelocity, R)};
	}

	inline KinematicState BciToFrameLocal(const FrameState& F, const KinematicState& Bci)
	{
		return {F.Orientation.Unrotate(Bci.Position), F.Orientation.Unrotate(Bci.Velocity - Cross(F.AngularVelocity, Bci.Position))};
	}
} // namespace AV::Orbital
