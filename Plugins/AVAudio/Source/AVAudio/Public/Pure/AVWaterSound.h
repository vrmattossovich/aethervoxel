// Copyright AetherVoxel. All rights reserved.
//
// AVWaterSound.h — the sound of water around the listener, synthesised (no samples).
//
//   Under water   a deep, pressure-like rumble (brown noise below ~300 Hz) and the muffled surf
//                 overhead, which darkens and fades as you go deeper.
//   Regulator     with the helmet sealed under water you breathe through the suit: a soft inhale
//                 hiss, then the exhale leaves as a burst of bubbles. Breathing quickens with effort.
//   Bubbles       each bubble rings at its Minnaert resonance f = sqrt(3 gamma p / rho) / (2 pi r)
//                 (~3.3 kHz for a 1 mm bubble at 1 atm) with a short decay and a slight upward chirp
//                 as it rises; deeper water (higher p) raises the pitch a little.
//   Slosh         swimming at the surface: water slapping and churning in stroke rhythm.
//   Falls         a waterfall: a deep roar that swells slowly, and the hiss of the spray that distance
//                 takes away first.
//   Splashes      entering water: an impact crack, a bubble cloud and spray pattering back down;
//                 heard from under water it is a dull thump and a roar of bubbles. Size from the
//                 splash energy (AV::Water::PlanSplash), level and darkness from distance.
//
// One stereo generator (IGenerator), hosted by UAVWaterSoundComponent; parameters are plain structs
// applied between render blocks.

#pragma once

#include "Pure/AVAmbience.h"
#include "Pure/AVDsp.h"

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace AV::Audio
{
	/**
	 * Minnaert resonance (Hz) of an air bubble of RadiusM in water at absolute PressurePa:
	 * f = sqrt(3 gamma p / rho) / (2 pi r). Surface tension and damping are ignored (fine above 0.1 mm).
	 */
	inline double MinnaertFrequency(double RadiusM, double PressurePa = 101325.0, double Density = 1025.0, double Gamma = 1.4)
	{
		const double R = std::max(RadiusM, 1.0e-5);
		return std::sqrt(3.0 * Gamma * std::max(PressurePa, 1.0) / std::max(Density, 1.0)) / (2.0 * 3.141592653589793 * R);
	}

	struct WaterSoundParams
	{
		/** 0..1, ears under water (smoothed inside). */
		float Submerged = 0.0f;
		/** Listener depth, metres. */
		float DepthM = 0.0f;
		/** 0..1 swimming churn at the surface. */
		float Slosh = 0.0f;
		/** Breathing through the sealed suit under water. */
		bool bRegulator = false;
		/** Breathing rate scale (1 rest, ~2 hard swimming). */
		float Exertion = 1.0f;
		float MasterGain = 1.0f;
		/** Falling water near by: level after distance 0..1, direction -1..1, and how much of its hiss arrives. */
		float Falls = 0.0f;
		float FallsPan = 0.0f;
		float FallsLowpassHz = 20000.0f;
	};

	struct SplashSound
	{
		float Gain = 0.5f;        // after distance
		float Energy01 = 0.5f;    // size class
		float Pan = 0.0f;         // -1 left .. 1 right
		float LowpassHz = 20000.0f;
		bool bHeardUnderwater = false;
		bool bEntering = true;
	};

	class WaterSound final : public IGenerator
	{
	public:
		explicit WaterSound(double InSampleRate, uint32_t Seed = 0xB0BBu)
			: SampleRate(InSampleRate), Rng(Seed), RngR(Seed * 2246822519u + 7u)
		{
			const float Sr = static_cast<float>(SampleRate);
			RumbleLp.Set(Biquad::Type::LowPass, 280.0f, 0.7f, Sr);
			RumbleLpR = RumbleLp;
			SurfBp.Set(Biquad::Type::BandPass, 520.0f, 0.6f, Sr);
			SurfBpR = SurfBp;
			SloshBp.Set(Biquad::Type::BandPass, 900.0f, 0.9f, Sr);
			SloshBpR = SloshBp;
			HissBp.Set(Biquad::Type::BandPass, 2600.0f, 0.8f, Sr);
			CrackHp.Set(Biquad::Type::HighPass, 900.0f, 0.7f, Sr);
			ThumpLp.Set(Biquad::Type::LowPass, 160.0f, 0.8f, Sr);
			SplashRoarLp.Set(Biquad::Type::LowPass, 280.0f, 0.7f, Sr);
			SplashFallBp.Set(Biquad::Type::BandPass, 1400.0f, 0.7f, Sr);
			FallsLow.Set(Biquad::Type::LowPass, 420.0f, 0.6f, Sr);
			FallsMid.Set(Biquad::Type::BandPass, 1100.0f, 0.5f, Sr);
			FallsGain.SetTime(0.4f, Sr);
			FallsSide.SetTime(0.4f, Sr);
			for (auto* S : {&SubSmooth, &SloshSmooth, &DepthSmooth})
			{
				S->SetTime(0.12f, Sr);
			}
			Surf.Seed = Seed ^ 0x5u;
			Surf.Period = 2.3;
			ApplyLowpass(20000.0f, true);
		}

		void SetParams(const WaterSoundParams& P) { Params = P; }
		const WaterSoundParams& GetParams() const { return Params; }

		void TriggerSplash(const SplashSound& S)
		{
			Splash = S;
			SplashAge = 0.0;
			SplashLength = 0.4 + 2.6 * Clamp01(S.Energy01);
			ApplyLowpass(S.bHeardUnderwater ? std::min(S.LowpassHz, 900.0f) : S.LowpassHz, true);
			// The bubble cloud: entry splashes trap air (more, bigger bubbles for bigger splashes).
			const int Count = static_cast<int>(6 + 40 * Clamp01(S.Energy01));
			for (int I = 0; I < Count; ++I)
			{
				SpawnBubble(Lerp(0.6e-3f, 4.5e-3f, Rng.Unit() * Rng.Unit()) * (S.bHeardUnderwater ? 1.6f : 1.0f),
					S.Gain * (S.bHeardUnderwater ? 0.5f : 0.22f), S.Pan + 0.4f * Rng.Next(), Rng.Unit() * 0.35f * static_cast<float>(SplashLength));
			}
		}

		virtual void Render(float* Out, int Frames, int NumChannels) override
		{
			const float Sr = static_cast<float>(SampleRate);
			const double Dt = 1.0 / SampleRate;
			for (int I = 0; I < Frames; ++I)
			{
				const double T = static_cast<double>(Counter++) * Dt;
				const float Sub = SubSmooth.Process(Clamp01(Params.Submerged));
				const float Slosh = SloshSmooth.Process(Clamp01(Params.Slosh) * (1.0f - Sub));
				const float Depth = DepthSmooth.Process(std::max(Params.DepthM, 0.0f));
				const float WhiteL = Rng.Next();
				const float WhiteR = RngR.Next();
				const float PinkL = PinkL_.Process(WhiteL);
				const float PinkR = PinkR_.Process(WhiteR);
				float L = 0.0f, R = 0.0f;

				// Under water: the rumble of the sea and the surf overhead (fades with depth).
				if (Sub > 1.0e-3f)
				{
					const float Rumble = 0.075f * Sub;
					L += RumbleLp.Process(BrownL.Process(WhiteL)) * Rumble;
					R += RumbleLpR.Process(BrownR.Process(WhiteR)) * Rumble;
					const float SurfLevel = Sub * 0.16f * std::exp(-Depth / 12.0f) * (0.5f + 0.5f * static_cast<float>(Surf.At(T)));
					L += SurfBp.Process(PinkL) * SurfLevel;
					R += SurfBpR.Process(PinkR) * SurfLevel;
				}

				// Falls: one source, so one signal panned, with a little of the other channel's noise for width.
				const float Falls = FallsGain.Process(Clamp01(Params.Falls));
				const float Side = FallsSide.Process(Params.FallsPan);
				if (Falls > 1.0e-4f)
				{
					if ((Counter & 255) == 0)
					{
						const float Lp = std::clamp(Params.FallsLowpassHz, 200.0f, 18000.0f);
						FallsAirL.Set(Biquad::Type::LowPass, Lp, 0.707f, Sr);
						FallsAirR.Set(Biquad::Type::LowPass, Lp, 0.707f, Sr);
					}
					const float Swell = 0.8f + 0.2f * static_cast<float>(Surf.At(0.37 * T));
					const float Body = FallsLow.Process(FallsBrown.Process(WhiteL)) * 0.22f * Swell + FallsMid.Process(PinkL) * 0.9f;
					float GL = 0.7f, GR = 0.7f;
					PanGains(std::clamp(Side, -1.0f, 1.0f) * 0.8f, GL, GR);
					L += FallsAirL.Process(Body + WhiteL * 0.035f) * GL * Falls;
					R += FallsAirR.Process(Body * 0.85f + PinkR * 0.12f + WhiteR * 0.035f) * GR * Falls;
				}

				// Regulator: inhale hiss, then exhale bubbles.
				if (Params.bRegulator && Sub > 0.5f)
				{
					const double Period = 4.6 / std::clamp(static_cast<double>(Params.Exertion), 0.6, 2.5);
					BreathPhase += Dt / Period;
					if (BreathPhase >= 1.0)
					{
						BreathPhase -= 1.0;
					}
					if (BreathPhase < 0.38)
					{
						const float Env = static_cast<float>(std::sin(3.141592653589793 * BreathPhase / 0.38));
						const float H = HissBp.Process(WhiteL) * Env * Env * 0.09f;
						L += H;
						R += H;
					}
					else if (BreathPhase < 0.8)
					{
						// ~70 bubbles per exhale, burstier at the start.
						const double X = (BreathPhase - 0.38) / 0.42;
						const double Rate = 260.0 * (1.0 - X) * (1.0 - X) + 30.0;
						if (Rng.Unit() < Rate / SampleRate)
						{
							SpawnBubble(Lerp(0.8e-3f, 3.5e-3f, Rng.Unit()), 0.3f, 0.15f * Rng.Next(), 0.0f);
						}
					}
				}

				// Slosh at the surface: churn in stroke rhythm plus small bubbles.
				if (Slosh > 1.0e-3f)
				{
					StrokePhase += Dt * (0.7 + 0.6 * Slosh);
					const float Stroke = 0.35f + 0.65f * std::pow(0.5f + 0.5f * static_cast<float>(std::sin(6.283185307 * StrokePhase)), 3.0f);
					const float Level = Slosh * Stroke * 1.3f;
					L += SloshBp.Process(PinkL) * Level;
					R += SloshBpR.Process(PinkR) * Level;
					if (Rng.Unit() < Slosh * Stroke * 40.0f / Sr)
					{
						SpawnBubble(Lerp(1.0e-3f, 5.0e-3f, Rng.Unit()), 0.08f * Slosh, Rng.Next() * 0.6f, 0.0f);
					}
				}

				// Splash.
				float SL = 0.0f, SR = 0.0f;
				if (SplashAge < SplashLength)
				{
					const float E = Clamp01(Splash.Energy01);
					const float Age = static_cast<float>(SplashAge);
					float S = 0.0f;
					if (Splash.bHeardUnderwater)
					{
						// A dull thump and the roar of entrained air.
						S += ThumpLp.Process(WhiteL) * std::exp(-Age / 0.08f) * (0.8f + 1.2f * E) * 0.5f;
						S += SplashRoarLp.Process(SplashBrown.Process(WhiteL)) * std::exp(-Age / (0.3f + 0.9f * E)) * 0.12f;
					}
					else
					{
						// Crack of the impact, then the hiss of spray falling back.
						S += CrackHp.Process(WhiteL) * std::exp(-Age / (0.012f + 0.03f * E)) * 1.6f;
						const float Fall = std::exp(-std::max(Age - 0.15f, 0.0f) / (0.25f + 0.8f * E)) * Clamp01(Age / 0.12f);
						S += SplashFallBp.Process(PinkL) * Fall * (0.6f + 1.2f * E);
						if (Rng.Unit() < Fall * (300.0f + 2500.0f * E) / Sr)
						{
							S += Rng.Next() * 0.35f * Fall; // individual drops hitting the water
						}
					}
					const float G = Splash.Gain;
					float PL = 0.7f, PR = 0.7f;
					PanGains(std::clamp(Splash.Pan, -1.0f, 1.0f), PL, PR);
					SL = SplashLpL.Process(S * G * PL);
					SR = SplashLpR.Process(S * G * PR);
					SplashAge += Dt;
				}
				L += SL;
				R += SR;

				// Bubbles.
				float BL = 0.0f, BR = 0.0f;
				for (Bubble& B : Bubbles)
				{
					if (B.Delay > 0.0f)
					{
						B.Delay -= static_cast<float>(Dt);
						continue;
					}
					if (B.Amp > 1.0e-4f)
					{
						B.Phase += B.Hz / SampleRate;
						B.Hz *= B.Chirp;
						const float V = SinTurns(B.Phase) * B.Amp;
						B.Amp *= B.Decay;
						BL += V * B.PanL;
						BR += V * B.PanR;
					}
				}
				L += BL;
				R += BR;

				const float M = Params.MasterGain;
				WriteFrame(Out, I, NumChannels, SoftClip(L * M), SoftClip(R * M));
			}
		}

		/** Seconds left of the current splash (0 when quiet). */
		double SplashRemaining() const { return std::max(SplashLength - SplashAge, 0.0); }

	private:
		struct Bubble
		{
			double Phase = 0.0;
			double Hz = 2000.0;
			double Chirp = 1.0;
			float Amp = 0.0f;
			float Decay = 0.999f;
			float Delay = 0.0f;
			float PanL = 0.7f, PanR = 0.7f;
		};

		static float SoftClip(float X) { return X / (1.0f + std::fabs(X) * 0.6f); }

		void SpawnBubble(float RadiusM, float Gain, float Pan, float Delay)
		{
			Bubble& B = Bubbles[NextBubble];
			NextBubble = (NextBubble + 1) % NumBubbles;
			const double Pressure = 101325.0 + 1025.0 * 9.81 * std::max(Params.DepthM, 0.0f);
			B.Hz = std::min(MinnaertFrequency(RadiusM, Pressure), 0.45 * SampleRate);
			// A rising bubble's pitch creeps up (~10-30 % over its life).
			B.Chirp = 1.0 + (0.6 + 1.2 * Rng.Unit()) / SampleRate;
			const float DecaySeconds = Lerp(0.015f, 0.06f, Rng.Unit());
			B.Decay = std::exp(-1.0f / (DecaySeconds * static_cast<float>(SampleRate)));
			const float V = Rng.Unit();
			B.Amp = Gain * (0.3f + 0.7f * V * V);
			B.Phase = 0.0;
			B.Delay = Delay;
			PanGains(std::clamp(Pan, -1.0f, 1.0f), B.PanL, B.PanR);
		}

		void ApplyLowpass(float Hz, bool bForce)
		{
			const float Lp = std::clamp(Hz, 80.0f, 20000.0f);
			if (bForce || std::fabs(Lp - AppliedLp) > 0.03f * AppliedLp)
			{
				SplashLpL.Set(Biquad::Type::LowPass, Lp, 0.707f, static_cast<float>(SampleRate));
				SplashLpR = SplashLpL;
				AppliedLp = Lp;
			}
		}

		static constexpr int NumBubbles = 64;

		double SampleRate;
		WaterSoundParams Params;
		SplashSound Splash;
		double SplashAge = 1.0e9;
		double SplashLength = 0.0;
		WhiteNoise Rng, RngR;
		PinkNoise PinkL_, PinkR_;
		BrownNoise BrownL, BrownR, SplashBrown;
		Biquad RumbleLp, RumbleLpR, SurfBp, SurfBpR, SloshBp, SloshBpR, HissBp, CrackHp, ThumpLp, SplashRoarLp, SplashFallBp, SplashLpL, SplashLpR;
		BrownNoise FallsBrown;
		Biquad FallsLow, FallsMid, FallsAirL, FallsAirR;
		OnePole FallsGain, FallsSide;
		OnePole SubSmooth, SloshSmooth, DepthSmooth;
		ValueNoise Surf;
		Bubble Bubbles[NumBubbles];
		int NextBubble = 0;
		double BreathPhase = 0.0;
		double StrokePhase = 0.0;
		int64_t Counter = 0;
		float AppliedLp = 0.0f;
	};
} // namespace AV::Audio
