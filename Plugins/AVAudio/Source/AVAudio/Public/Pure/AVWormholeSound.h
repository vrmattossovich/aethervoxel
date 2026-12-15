// Copyright AetherVoxel. All rights reserved.
//
// AVWormholeSound.h — the saucer's wormhole jump, synthesised (no samples).
//
// The voice follows the same channels as the picture (AVFlight Pure/AVWormholeFx.h), published on
// the cockpit bus every frame, so sound and image can never drift apart:
//
//   Glow    the mouth's charge: a harmonic hum on the 432 Hz grid (A1 = 54 Hz) that rises an octave
//           as the field builds, with a slow "whomp" at the ring's arm-passing rate (3 arms x Swirl)
//           and a breathy noise riser sweeping 200 Hz -> 4 kHz
//   Shake   sub-bass rumble under everything (what the camera shake feels like)
//   Tunnel  a roaring rush: pink/brown noise through a moving band, with streaks whooshing past
//   Flash   as it rises the whole bed is sucked away (a held breath); on the rising edge past 0.85 (the moment of the jump): a boom — a sub drop 90 -> 28 Hz,
//           a noise burst, and a long reverb tail that rings on into the exit
//
// Stereo: noise layers are decorrelated left/right and the hum partials are spread, so it is wide
// in headphones and still mono-safe. Inside the cabin the whole thing is low-passed (structure-borne).

#pragma once

#include "Pure/AVAmbience.h" // IGenerator, WriteFrame
#include "Pure/AVDsp.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <initializer_list>

namespace AV::Audio
{
	struct WormholeSoundParams
	{
		float Glow = 0.0f;      // 0..1
		float Swirl = 0.0f;     // turns per second
		float Shake = 0.0f;     // 0..1
		float Tunnel = 0.0f;    // 0..1
		float Flash = 0.0f;     // 0..1
		float Gain = 1.0f;
		bool bInterior = true;  // heard from the cabin
	};

	/** True when a frame with these channels makes no sound of its own (the reverb may still ring). */
	inline bool WormholeSilent(const WormholeSoundParams& P)
	{
		return P.Glow < 1e-4f && P.Shake < 1e-4f && P.Tunnel < 1e-4f && P.Flash < 1e-4f;
	}

	class WormholeVoice final : public IGenerator
	{
	public:
		static constexpr double HumBaseHz = 54.0; // A1 on the 432 Hz table (432 / 8)

		explicit WormholeVoice(double InSampleRate, uint32_t Seed = 0x0A11u)
			: SampleRate(InSampleRate), RngL(Seed * 2u + 1u), RngR(Seed * 2u + 7u), RngB(Seed * 5u + 3u)
		{
			const float Sr = static_cast<float>(SampleRate);
			for (OnePole* S : {&SGlow, &SSwirl, &SShake, &STunnel, &SFlash})
			{
				S->SetTime(0.03f, Sr); // de-zipper the per-frame parameter steps
			}
			RumbleLp.Set(Biquad::Type::LowPass, 70.0f, 0.7f, Sr);
			RumbleLpR.Set(Biquad::Type::LowPass, 70.0f, 0.7f, Sr);
			CabinL.Set(Biquad::Type::LowPass, 2600.0f, 0.6f, Sr);
			CabinR.Set(Biquad::Type::LowPass, 2600.0f, 0.6f, Sr);
			BoomLp.Set(Biquad::Type::LowPass, 1800.0f, 0.7f, Sr);
			Verb.Init(Sr, 0.9f, 0.3f);
			Lim.Init(Sr);
		}

		void SetParams(const WormholeSoundParams& P) { Params = P; }
		const WormholeSoundParams& GetParams() const { return Params; }
		/** Booms triggered so far (one per jump). */
		int GetBoomCount() const { return Booms; }
		/** Output level envelope, for the host to know when the tail has died away. */
		float GetLevel() const { return Level; }

		virtual void Render(float* Out, int Frames, int NumChannels) override
		{
			const float Sr = static_cast<float>(SampleRate);
			const double Dt = 1.0 / SampleRate;
			for (int I = 0; I < Frames; ++I)
			{
				// Bands follow the smoothed controls; recomputing biquads is cheap at a 32-sample stride.
				const float Glow = Clamp01(SGlow.Process(Params.Glow));
				const float Swirl = std::max(0.0f, SSwirl.Process(Params.Swirl));
				const float Shake = Clamp01(SShake.Process(Params.Shake));
				const float Tunnel = Clamp01(STunnel.Process(Params.Tunnel));
				const float FlashRaw = Clamp01(Params.Flash);
				const float Flash = Clamp01(SFlash.Process(FlashRaw));
				if ((Counter++ & 31) == 0)
				{
					const float RiseHz = 200.0f * std::pow(20.0f, Glow * Glow);
					RiserL.Set(Biquad::Type::BandPass, RiseHz, 1.6f, Sr);
					RiserR.Set(Biquad::Type::BandPass, RiseHz * 1.07f, 1.6f, Sr);
					// The tunnel's band breathes with the streak rhythm.
					const float Breathe = 0.5f + 0.5f * static_cast<float>(std::sin(Phase * 2.0 * 3.14159265358979 * 0.9));
					const float RushHz = 280.0f + 900.0f * Tunnel + 500.0f * Breathe * Tunnel;
					RushL.Set(Biquad::Type::LowPass, RushHz, 0.9f, Sr);
					RushR.Set(Biquad::Type::LowPass, RushHz * 1.05f, 0.9f, Sr);
					WhooshL.Set(Biquad::Type::BandPass, 600.0f + 2200.0f * Breathe, 3.0f, Sr);
					WhooshR.Set(Biquad::Type::BandPass, 650.0f + 2100.0f * (1.0f - Breathe), 3.0f, Sr);
				}
				Phase += Dt;

				// Boom: once per rising edge of the flash through 0.85.
				if (FlashRaw > 0.85f && !bFlashHigh)
				{
					bFlashHigh = true;
					BoomTime = 0.0;
					++Booms;
				}
				else if (FlashRaw < 0.3f)
				{
					bFlashHigh = false;
				}

				// Just before the jump the bed is sucked away to near silence, so the boom lands on a
				// held breath; it comes back the moment the boom fires.
				const float Rise01 = Clamp01((Flash - 0.2f) / 0.65f);
				const float Duck = bFlashHigh || BoomTime >= 0.0 ? 1.0f : 1.0f - 0.85f * Rise01 * Rise01 * (3.0f - 2.0f * Rise01);

				// 1. Hum: partials 1, 2, 3, 5 of a base that rises an octave with the charge; L/R detuned.
				const double Base = HumBaseHz * (1.0 + static_cast<double>(Glow));
				HumPhase[0] += Base * Dt;
				HumPhase[1] += Base * 2.0 * 1.0021 * Dt;
				HumPhase[2] += Base * 3.0 * 0.9987 * Dt;
				HumPhase[3] += Base * 5.0 * 1.0013 * Dt;
				ArmPhase += 3.0 * static_cast<double>(Swirl) * Dt;
				const float Whomp = 0.65f + 0.35f * SinTurns(ArmPhase);
				const float H0 = SinTurns(HumPhase[0]), H1 = SinTurns(HumPhase[1]), H2 = SinTurns(HumPhase[2]), H3 = SinTurns(HumPhase[3]);
				const float HumAmp = std::pow(Glow, 1.5f) * Whomp * (1.0f - 0.7f * Tunnel) * Duck;
				float L = 0.45f * HumAmp * (0.5f * H0 + 0.3f * H1 + 0.18f * H2 + 0.1f * H3 * Glow);
				float R = 0.45f * HumAmp * (0.5f * H0 + 0.18f * H1 + 0.3f * H2 + 0.1f * H3 * Glow);

				// 2. Riser: breathy band of noise sweeping up with the charge.
				const float WL = RngL.Next(), WR = RngR.Next();
				const float RiseAmp = 0.35f * Glow * Glow * (1.0f - Tunnel) * Duck;
				L += RiserL.Process(WL) * RiseAmp;
				R += RiserR.Process(WR) * RiseAmp;

				// 3. Rumble: sub-bass that tracks the shake.
				const float B = Brown.Process(RngB.Next());
				L += RumbleLp.Process(B) * 0.6f * Shake * Duck;
				R += RumbleLpR.Process(B) * 0.6f * Shake * Duck;

				// 4. Tunnel rush and whooshes.
				const float PL = PinkL.Process(WL), PR = PinkR.Process(WR);
				L += (RushL.Process(PL) * 0.45f + WhooshL.Process(WL) * 0.3f) * Tunnel * Duck;
				R += (RushR.Process(PR) * 0.45f + WhooshR.Process(WR) * 0.3f) * Tunnel * Duck;

				// 5. Boom: sub drop + burst; it feeds the reverb heavily so the tail rings into the exit.
				float BoomS = 0.0f;
				if (BoomTime >= 0.0)
				{
					const double T = BoomTime;
					const double F = 28.0 + 62.0 * std::exp(-T * 3.0);
					BoomPhase += F * Dt;
					const float Sub = SinTurns(BoomPhase) * static_cast<float>(std::exp(-T / 1.1)) * std::min(1.0f, static_cast<float>(T / 0.004));
					const float Burst = BoomLp.Process(0.5f * (WL + WR)) * PercAt(T, 0.003f, 0.35f);
					BoomS = 1.5f * Sub + 0.9f * Burst;
					BoomTime += Dt;
					if (BoomTime > 9.0) // the sub has decayed 78 dB by now: no audible cut
					{
						BoomTime = -1.0;
					}
				}
				L += BoomS;
				R += BoomS;
				// A little white glare under the flash itself.
				L += WL * 0.08f * Flash;
				R += WR * 0.08f * Flash;

				// Reverb: a big space for the boom and the tunnel.
				const float Send = (0.25f * Tunnel + 0.1f * Glow) * Duck + 0.9f * (BoomTime >= 0.0 ? 1.0f : 0.0f) * std::fabs(BoomS);
				Verb.Process(L * Send, R * Send, 1.0f, L, R);

				if (Params.bInterior)
				{
					L = CabinL.Process(L);
					R = CabinR.Process(R);
				}
				L *= Params.Gain * 0.6f;
				R *= Params.Gain * 0.6f;
				Lim.Process(L, R);
				L = SoftClip(L);
				R = SoftClip(R);
				const float A = std::max(std::fabs(L), std::fabs(R));
				Level = A > Level ? A : Level * 0.9995f;
				WriteFrame(Out, I, NumChannels, L, R);
			}
		}

	private:
		double SampleRate;
		WormholeSoundParams Params;
		WhiteNoise RngL, RngR, RngB;
		PinkNoise PinkL, PinkR;
		BrownNoise Brown;
		OnePole SGlow, SSwirl, SShake, STunnel, SFlash;
		Biquad RiserL, RiserR, RushL, RushR, WhooshL, WhooshR, RumbleLp, RumbleLpR, CabinL, CabinR, BoomLp;
		Reverb Verb;
		Limiter Lim;
		double HumPhase[4] = {0.0, 0.0, 0.0, 0.0};
		double ArmPhase = 0.0, BoomPhase = 0.0, Phase = 0.0;
		double BoomTime = -1.0;
		bool bFlashHigh = false;
		int Booms = 0;
		int64_t Counter = 0;
		float Level = 0.0f;
	};
} // namespace AV::Audio
