// Copyright AetherVoxel. All rights reserved.
//
// AVWormholeFxTestCases.h — the wormhole jump's animation timeline (Pure/AVWormholeFx.h) and the
// tunnel mesh. Checks what makes the sequence read as one continuous shot: no camera channel jumps
// between acts, the white-out is total exactly when the teleport happens, everything returns to
// rest, a cancelled charge collapses cleanly, and the shake stays inside its bound.

#pragma once

#include "Pure/AVWormholeFx.h"
#include "Pure/AVSaucerHullMesh.h"
#include "Pure/Tests/AVCoreTestCases.h" // Reporter

#include <cmath>
#include <initializer_list>

namespace AV::Tests::WormholeFx
{
	using namespace AV::Saucer::WormholeFx;

	/** Largest difference over the channels the viewer always sees (camera, flash, tunnel). */
	inline double CameraJump(const Frame& A, const Frame& B)
	{
		double M = 0.0;
		auto Take = [&M](double X, double Y, double Scale) { const double D = std::fabs(X - Y) / Scale; M = D > M ? D : M; };
		Take(A.FovAdd, B.FovAdd, 34.0);
		Take(A.Shake, B.Shake, 1.0);
		Take(A.Fringe, B.Fringe, 1.0);
		Take(A.Vignette, B.Vignette, 1.0);
		Take(A.Flash, B.Flash, 1.0);
		Take(A.Tunnel, B.Tunnel, 1.0);
		Take(A.TunnelSpeed, B.TunnelSpeed, 1500.0);
		return M;
	}

	/** Largest difference over the mouth channels (only meaningful while the mouth shows). */
	inline double MouthJump(const Frame& A, const Frame& B)
	{
		double M = 0.0;
		auto Take = [&M](double X, double Y, double Scale) { const double D = std::fabs(X - Y) / Scale; M = D > M ? D : M; };
		Take(A.MouthOpen, B.MouthOpen, 1.0);
		Take(A.MouthAlong, B.MouthAlong, 45.0);
		Take(A.Glow, B.Glow, 1.0);
		Take(A.Lensing, B.Lensing, 1.0);
		Take(A.ThroatDepth, B.ThroatDepth, 1.0);
		Take(A.Light, B.Light, 1.5);
		Take(A.SwirlRate, B.SwirlRate, 3.0);
		return M;
	}

	inline double Visible(const Frame& F)
	{
		const double Values[] = {F.MouthOpen, F.Glow, F.Lensing, F.ThroatDepth, F.Light, std::fabs(F.FovAdd) / 34.0,
			F.Shake, F.Fringe, F.Vignette, F.Flash, F.Tunnel};
		double M = 0.0;
		for (double V : Values) { M = V > M ? V : M; }
		return M;
	}

	inline void ActSeams(Reporter& R)
	{
		const Timing Tm;
		const Frame ChargeEnd = EvaluateCharge(Tm.Charge, Tm), TransitStart = EvaluateTransit(0.0, Tm);
		const Frame TransitEnd = EvaluateTransit(Tm.Transit, Tm), ExitStart = EvaluateExit(0.0, Tm);
		R.Near("Wormhole fx: camera continuous charge -> transit", CameraJump(ChargeEnd, TransitStart), 1e-9);
		R.Near("Wormhole fx: mouth continuous charge -> transit", MouthJump(ChargeEnd, TransitStart), 1e-9);
		R.Near("Wormhole fx: camera continuous transit -> exit", CameraJump(TransitEnd, ExitStart), 1e-9);
		R.True("Wormhole fx: the mouth is hidden at the transit -> exit cut", TransitEnd.MouthOpen < 1e-9 && ExitStart.MouthOpen < 1e-9);
		R.True("Wormhole fx: nothing shows before the charge starts", Visible(EvaluateCharge(0.0, Tm)) < 1e-9);
	}

	/** No frame-to-frame pop anywhere inside an act at 120 fps (smooth curves, no hidden steps). */
	inline void Smoothness(Reporter& R)
	{
		const Timing Tm;
		const double Step = 1.0 / 120.0;
		double Worst = 0.0;
		for (Act A : {Act::Charge, Act::Transit, Act::Exit})
		{
			const double Len = ActLength(A, Tm);
			Frame Prev = Evaluate(A, 0.0, Tm);
			for (double T = Step; T <= Len + 1e-9; T += Step)
			{
				const Frame F = Evaluate(A, T, Tm);
				const double D = CameraJump(Prev, F);
				// Ignition flicker is intended; judge the mouth only once it is lit steadily.
				const double M = (A == Act::Charge && T < 0.15 * Tm.Charge) ? 0.0 : MouthJump(Prev, F);
				Worst = D > Worst ? D : Worst;
				Worst = M > Worst ? M : Worst;
				Prev = F;
			}
		}
		R.Near("Wormhole fx: largest per-frame change at 120 fps (fraction of range)", Worst, 0.08);
	}

	inline void FlashCoversTeleport(Reporter& R)
	{
		const Timing Tm;
		const double At = TeleportSeconds(Tm);
		const Frame F = EvaluateTransit(At, Tm);
		R.Near("Wormhole fx: total white-out at the teleport", 1.0 - F.Flash, 1e-9);
		R.True("Wormhole fx: tunnel is fully closed round the saucer at the teleport", F.Tunnel > 0.999);
		R.True("Wormhole fx: mouth has passed the camera before the teleport", EvaluateTransit(At, Tm).MouthOpen < 1e-6);
		R.True("Wormhole fx: flash still above 0.9 for 50 ms either side", EvaluateTransit(At - 0.05, Tm).Flash > 0.9
			&& EvaluateTransit(At + 0.05, Tm).Flash > 0.9);
		// The mouth rushes in: from the opening distance to the camera during the first 40 %.
		R.Near("Wormhole fx: mouth starts at the opening distance", std::fabs(EvaluateTransit(0.0, Tm).MouthAlong - Tm.Distance), 1e-9);
		R.True("Wormhole fx: mouth reaches the saucer at 40 % of transit", std::fabs(EvaluateTransit(0.4 * Tm.Transit, Tm).MouthAlong) < 6.5);
	}

	inline void ReturnsToRest(Reporter& R)
	{
		const Timing Tm;
		R.Near("Wormhole fx: everything at rest after the exit", Visible(EvaluateExit(Tm.Exit, Tm)), 1e-9);
		// The FOV springs back with one soft overshoot below rest, not a ring.
		double Min = 0.0;
		int Crossings = 0;
		double Prev = EvaluateExit(0.0, Tm).FovAdd;
		for (double T = 0.01; T <= Tm.Exit; T += 0.01)
		{
			const double V = EvaluateExit(T, Tm).FovAdd;
			Min = V < Min ? V : Min;
			Crossings += (V < 0.0) != (Prev < 0.0) ? 1 : 0;
			Prev = V;
		}
		R.True("Wormhole fx: exit FOV overshoots below rest", Min < -0.2);
		R.True("Wormhole fx: exit FOV overshoot stays soft (< 3 deg)", Min > -3.0);
		R.True("Wormhole fx: exit FOV crosses rest at most twice", Crossings <= 2);
	}

	inline void ChargeShape(Reporter& R)
	{
		const Timing Tm;
		// The iris opens with a soft overshoot and settles at exactly full size.
		double Peak = 0.0;
		for (double T = 0.0; T <= Tm.Charge; T += 0.01) { const double M = EvaluateCharge(T, Tm).MouthOpen; Peak = M > Peak ? M : Peak; }
		R.True("Wormhole fx: mouth overshoots while opening", Peak > 1.02);
		R.True("Wormhole fx: mouth overshoot stays under 8 %", Peak < 1.08);
		R.Near("Wormhole fx: mouth fully open at the end of the charge", std::fabs(EvaluateCharge(Tm.Charge, Tm).MouthOpen - 1.0), 1e-9);
		// Anticipation: the view narrows a little before it stretches.
		double MinFov = 0.0;
		for (double T = 0.0; T <= Tm.Charge; T += 0.01) { const double V = EvaluateCharge(T, Tm).FovAdd; MinFov = V < MinFov ? V : MinFov; }
		R.True("Wormhole fx: view narrows before the stretch (anticipation)", MinFov < -2.0 && MinFov > -4.0);
		// Swirl only speeds up during the charge.
		bool bMonotonic = true;
		double PrevSwirl = 0.0;
		for (double T = 0.0; T <= Tm.Charge; T += 0.05) { const double S = EvaluateCharge(T, Tm).SwirlRate; bMonotonic &= S >= PrevSwirl - 1e-12; PrevSwirl = S; }
		R.True("Wormhole fx: swirl spins up monotonically while charging", bMonotonic);
		// A different charge length stretches the same shape.
		Timing Long = Tm;
		Long.Charge = 8.0;
		R.Near("Wormhole fx: charge scales with its length", CameraJump(EvaluateCharge(2.0, Tm), EvaluateCharge(4.0, Long)), 1e-9);
	}

	inline void CancelCollapses(Reporter& R)
	{
		const Timing Tm;
		const Frame From = EvaluateCharge(0.7 * Tm.Charge, Tm);
		R.Near("Wormhole fx: collapse starts from the captured frame", CameraJump(From, EvaluateCollapse(0.0, From, Tm))
			+ MouthJump(From, EvaluateCollapse(0.0, From, Tm)), 1e-9);
		R.Near("Wormhole fx: collapse ends at rest", Visible(EvaluateCollapse(Tm.Collapse, From, Tm)), 1e-9);
		R.Near("Wormhole fx: collapsing mouth stays where it opened", std::fabs(EvaluateCollapse(0.5 * Tm.Collapse, From, Tm).MouthAlong - From.MouthAlong), 1e-9);
	}

	inline void ShakeBounded(Reporter& R)
	{
		double Worst = 0.0, Energy = 0.0;
		int N = 0;
		for (double T = 0.0; T < 30.0; T += 1.0 / 240.0)
		{
			const ShakeAngles S = Shake(T, 1.0, 1.4);
			const double M = std::fmax(std::fabs(S.Pitch), std::fmax(std::fabs(S.Yaw), std::fabs(S.Roll)));
			Worst = M > Worst ? M : Worst;
			Energy += S.Pitch * S.Pitch + S.Yaw * S.Yaw;
			++N;
		}
		R.True("Wormhole fx: shake never exceeds its bound", Worst <= 1.4 + 1e-9);
		R.True("Wormhole fx: shake is visible at full amplitude (rms > 0.3 deg)", std::sqrt(Energy / (2.0 * N)) > 0.3);
		const ShakeAngles Zero = Shake(3.7, 0.0, 1.4);
		R.Near("Wormhole fx: no shake at zero amplitude", std::fabs(Zero.Pitch) + std::fabs(Zero.Yaw) + std::fabs(Zero.Roll), 1e-12);
		// Smooth: at 120 fps no axis moves more than a fraction of the bound per frame.
		double Step = 0.0;
		ShakeAngles Prev = Shake(0.0, 1.0);
		for (double T = 1.0 / 120.0; T < 10.0; T += 1.0 / 120.0)
		{
			const ShakeAngles S = Shake(T, 1.0);
			Step = std::fmax(Step, std::fmax(std::fabs(S.Pitch - Prev.Pitch), std::fabs(S.Yaw - Prev.Yaw)));
			Prev = S;
		}
		R.True("Wormhole fx: shake moves < 0.35 deg per frame at 120 fps", Step < 0.35);
	}

	inline void TunnelMesh(Reporter& R)
	{
		using namespace AV::Saucer::HullMesh;
		const double Radius = 26.0, Half = 450.0;
		const Section S = Tunnel("Tunnel", 0, Radius, Half, 96, 24, true);
		double MaxR = 0.0, EndR = 0.0, MaxZ = 0.0;
		int Outward = 0, Rings = 0;
		for (const Vertex& V : S.Vertices)
		{
			const double R2 = std::sqrt(double(V.Px) * V.Px + double(V.Py) * V.Py);
			MaxR = R2 > MaxR ? R2 : MaxR;
			MaxZ = std::fabs(V.Pz) > MaxZ ? std::fabs(V.Pz) : MaxZ;
			if (std::fabs(std::fabs(V.Pz) - Half) < 1e-3) { EndR = R2 > EndR ? R2 : EndR; }
			if (R2 > 1.0)
			{
				++Rings;
				Outward += (V.Nx * V.Px + V.Ny * V.Py) > 0.0f ? 1 : 0;
			}
		}
		R.True("Wormhole tunnel: has geometry", !S.Vertices.empty() && !S.Triangles.empty());
		R.Near("Wormhole tunnel: full radius in the middle", std::fabs(MaxR - Radius), 0.05);
		R.Near("Wormhole tunnel: half length", std::fabs(MaxZ - Half), 1e-3);
		R.True("Wormhole tunnel: pinches shut at both ends", EndR < 0.05);
		R.True("Wormhole tunnel: normals face inward (the saucer flies inside)", Rings > 0 && Outward == 0);
		// UV1.y is z in metres: the material fades the ends from it.
		bool bUv = true;
		for (const Vertex& V : S.Vertices) { bUv &= std::fabs(double(V.V1) - double(V.Pz)) < 1e-3; }
		R.True("Wormhole tunnel: UV1.y carries z in metres", bUv);
	}

	inline void RunAll(Reporter& R)
	{
		ActSeams(R);
		Smoothness(R);
		FlashCoversTeleport(R);
		ReturnsToRest(R);
		ChargeShape(R);
		CancelCollapses(R);
		ShakeBounded(R);
		TunnelMesh(R);
	}
} // namespace AV::Tests::WormholeFx
