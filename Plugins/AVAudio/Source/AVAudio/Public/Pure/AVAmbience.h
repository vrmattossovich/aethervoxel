// Copyright AetherVoxel. All rights reserved.
//
// AVAmbience.h — procedural world sound: the weather bed (rain, snow hush, wind, dust, airflow),
// thunder, the aircraft engine and suit warning chimes. No sample assets: every sound is
// synthesised from noise and oscillators and driven by live simulation values, so a storm on a
// thin-air desert world and one on the temperate home world sound different for physical reasons.
//
//   Wind      pink noise through a resonant band-pass whose centre rises with wind speed; gusts
//             are smoothed hashed value noise; strong wind adds a narrow "howl" band.
//   Rain      high-passed pink hiss plus discrete drops (Poisson arrivals, short damped sines).
//             On a canopy the drops get denser, lower and harder ("patter") and the hiss recedes.
//   Snow      a soft, dark hush; no drops.
//   Dust      gritty high band with sparse sand ticks.
//   Airflow   rush over the airframe, loudness from dynamic pressure (AirflowLoudness).
//   Thunder   optional crack (close cloud-to-ground strikes) then brown-noise rumble built from
//             randomly timed bursts across the plan's duration, darkened by distance.
//   Engine    turboprop: blade-pass harmonic series, turbine whine, combustion roar; Doppler via
//             PitchScale; an interior mode for the cabin (structure-borne, darker, seat rumble).
//
// All generators share one interface (IGenerator) so the Unreal layer hosts any of them in the
// same synth component. Parameters are plain structs applied between render blocks.

#pragma once

#include "Pure/AVDsp.h"

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace AV::Audio
{
	/** Anything that fills an interleaved buffer (1 or 2 channels). */
	class IGenerator
	{
	public:
		virtual ~IGenerator() = default;
		virtual void Render(float* Interleaved, int Frames, int NumChannels) = 0;
	};

	inline void WriteFrame(float* Out, int I, int NumChannels, float L, float R)
	{
		const size_t Base = static_cast<size_t>(I) * static_cast<size_t>(NumChannels);
		if (NumChannels == 1)
		{
			Out[Base] = 0.5f * (L + R);
			return;
		}
		Out[Base] = L;
		Out[Base + 1] = R;
		for (int C = 2; C < NumChannels; ++C)
		{
			Out[Base + static_cast<size_t>(C)] = 0.0f;
		}
	}

	/** Smooth random 0..1 signal changing over Period seconds (cosine-interpolated hash). */
	struct ValueNoise
	{
		uint64_t Seed = 1;
		double Period = 1.0;

		float At(double T) const
		{
			const double X = T / Period;
			const double I = std::floor(X);
			const double F = X - I;
			const auto Key = static_cast<int64_t>(I);
			const float A = 0.5f * (HashNoise(Seed, Key) + 1.0f);
			const float B = 0.5f * (HashNoise(Seed, Key + 1) + 1.0f);
			const float W = static_cast<float>(0.5 - 0.5 * std::cos(PiD * F));
			return A + (B - A) * W;
		}
	};

	// --- Weather bed ------------------------------------------------------------------------------

	struct WeatherBedParams
	{
		/** 0..1 precipitation intensity (1 ~ 30 mm/h). */
		float Precipitation = 0.0f;
		bool bSnow = false;
		/** Listener is under a canopy/roof: rain drums on it. */
		bool bCanopy = false;
		/** Wind speed at the listener, m/s. */
		float WindMs = 0.0f;
		/** 0..1 gust strength. */
		float Gustiness = 0.0f;
		/** 0..1 airborne dust. */
		float Dust = 0.0f;
		/** Through-air path: thin-air gain times enclosure, and the enclosure low-pass. */
		float ExternalGain = 1.0f;
		float ExternalLowpassHz = 20000.0f;
		/** Airframe rush (cockpit), 0..1 loudness, and true airspeed m/s for its colour. */
		float Airflow = 0.0f;
		float AirspeedMs = 0.0f;
		float MasterGain = 1.0f;
	};

	class WeatherBed final : public IGenerator
	{
	public:
		explicit WeatherBed(double InSampleRate, uint32_t Seed = 0x5EEDu)
			: SampleRate(InSampleRate), Rng(Seed), RngR(Seed * 2654435761u + 1u)
		{
			const float Sr = static_cast<float>(SampleRate);
			HissHp.Set(Biquad::Type::HighPass, 1100.0f, 0.6f, Sr);
			HissHpR = HissHp;
			HissLp.Set(Biquad::Type::LowPass, 9000.0f, 0.6f, Sr);
			HissLpR = HissLp;
			SnowLp.Set(Biquad::Type::LowPass, 1500.0f, 0.5f, Sr);
			SnowLpR = SnowLp;
			DustHp.Set(Biquad::Type::HighPass, 3000.0f, 0.7f, Sr);
			DustHpR = DustHp;
			for (auto* S : {&RainSmooth, &WindSmooth, &DustSmooth, &GainSmooth, &AirSmooth, &CanopySmooth})
			{
				S->SetTime(0.25f, Sr);
			}
			Gust.Seed = Seed ^ 0x6057ull;
			Gust.Period = 1.7;
			Gust2.Seed = Seed ^ 0x6058ull;
			Gust2.Period = 0.45;
			ApplyFilters(true);
		}

		void SetParams(const WeatherBedParams& P) { Params = P; }
		const WeatherBedParams& GetParams() const { return Params; }

		virtual void Render(float* Out, int Frames, int NumChannels) override
		{
			const float Sr = static_cast<float>(SampleRate);
			for (int I = 0; I < Frames; ++I)
			{
				if ((Counter++ & 63) == 0)
				{
					ApplyFilters(false);
				}
				const double T = static_cast<double>(Counter) / SampleRate;
				const float Rain = RainSmooth.Process(Params.bSnow ? 0.0f : Clamp01(Params.Precipitation));
				const float Snow = Params.bSnow ? Clamp01(Params.Precipitation) : 0.0f;
				const float WindNorm = WindSmooth.Process(std::min(Params.WindMs / 25.0f, 1.6f));
				const float Dust = DustSmooth.Process(Clamp01(Params.Dust));
				const float Canopy = CanopySmooth.Process(Params.bCanopy ? 1.0f : 0.0f);
				const float Air = AirSmooth.Process(Clamp01(Params.Airflow));

				const float PinkL = PinkL_.Process(Rng.Next());
				const float PinkR = PinkR_.Process(RngR.Next());

				// Wind: gusts modulate level and pitch together.
				const float G = Clamp01(Params.Gustiness);
				const float GustLevel = 1.0f - 0.6f * G + 1.2f * G * (0.6f * Gust.At(T) + 0.4f * Gust2.At(T));
				const float WindAmp = std::pow(std::max(WindNorm, 0.0f), 1.3f) * GustLevel * 0.9f;
				float WL = WindBandL.Process(PinkL) * WindAmp;
				float WR = WindBandR.Process(PinkR) * WindAmp;
				if (WindNorm > 0.6f)
				{
					const float Howl = (WindNorm - 0.6f) * 0.8f * GustLevel;
					WL += HowlL.Process(PinkL) * Howl;
					WR += HowlR.Process(PinkR) * Howl;
				}

				// Rain hiss (recedes under a canopy) and snow hush.
				const float HissAmp = std::pow(Rain, 0.8f) * 0.22f * (1.0f - 0.6f * Canopy);
				float RL = HissLp.Process(HissHp.Process(PinkL)) * HissAmp + SnowLp.Process(PinkL) * Snow * 0.09f;
				float RR = HissLpR.Process(HissHpR.Process(PinkR)) * HissAmp + SnowLpR.Process(PinkR) * Snow * 0.09f;

				// Drops: Poisson arrivals.
				const float Rate = Rain * Lerp(900.0f, 2200.0f, Canopy) + (Rain > 0.01f ? 25.0f : 0.0f);
				if (Rng.Unit() < Rate / Sr)
				{
					SpawnDrop(Canopy);
				}
				float DL = 0.0f, DR = 0.0f;
				for (Drop& D : Drops)
				{
					if (D.Amp > 1.0e-4f)
					{
						D.Phase += D.Hz / SampleRate;
						const float S = SinTurns(D.Phase) * D.Amp;
						D.Amp *= D.Decay;
						DL += S * D.PanL;
						DR += S * D.PanR;
					}
				}
				const float DropGain = 0.16f * (0.5f + 0.5f * Rain);
				RL += DL * DropGain;
				RR += DR * DropGain;

				// Dust: grit band plus sand ticks.
				float SL = DustHp.Process(PinkL) * Dust * 0.12f;
				float SR = DustHpR.Process(PinkR) * Dust * 0.12f;
				if (Dust > 0.05f && Rng.Unit() < Dust * 300.0f / Sr)
				{
					const float Tick = Rng.Next() * 0.25f * Dust;
					SL += Tick;
					SR += Tick * 0.6f;
				}

				const float Ext = GainSmooth.Process(Params.ExternalGain);
				float L = ExtLpL.Process((WL + RL + SL) * Ext);
				float R = ExtLpR.Process((WR + RR + SR) * Ext);

				// Airframe rush is heard through the structure, not the outside air path.
				L += AirBandL.Process(PinkL) * Air * 0.32f;
				R += AirBandR.Process(PinkR) * Air * 0.32f;

				WriteFrame(Out, I, NumChannels, L * Params.MasterGain, R * Params.MasterGain);
			}
		}

	private:
		struct Drop
		{
			double Phase = 0.0;
			double Hz = 2000.0;
			float Amp = 0.0f;
			float Decay = 0.99f;
			float PanL = 0.7f, PanR = 0.7f;
		};

		void SpawnDrop(float Canopy)
		{
			Drop& D = Drops[NextDrop];
			NextDrop = (NextDrop + 1) % NumDrops;
			const float U = Rng.Unit();
			D.Hz = static_cast<double>(Lerp(Lerp(1600.0f, 700.0f, Canopy), Lerp(5200.0f, 2400.0f, Canopy), U));
			const float DecaySeconds = Lerp(0.004f, 0.012f, Rng.Unit()) * Lerp(1.0f, 0.7f, Canopy);
			D.Decay = std::exp(-1.0f / (DecaySeconds * static_cast<float>(SampleRate)));
			const float V = Rng.Unit();
			D.Amp = V * V * Lerp(1.0f, 1.6f, Canopy);
			D.Phase = 0.0;
			PanGains(Rng.Next() * 0.9f, D.PanL, D.PanR);
		}

		void ApplyFilters(bool bForce)
		{
			const float Sr = static_cast<float>(SampleRate);
			const float WindHz = 160.0f + 24.0f * std::min(Params.WindMs, 45.0f);
			if (bForce || std::fabs(WindHz - AppliedWindHz) > 3.0f)
			{
				WindBandL.Set(Biquad::Type::BandPass, WindHz, 0.9f, Sr);
				CopyCoefs(WindBandL, WindBandR);
				HowlL.Set(Biquad::Type::BandPass, WindHz * 2.3f, 7.0f, Sr);
				CopyCoefs(HowlL, HowlR);
				AppliedWindHz = WindHz;
			}
			const float Lp = std::clamp(Params.ExternalLowpassHz, 80.0f, 20000.0f);
			if (bForce || std::fabs(Lp - AppliedLp) > 0.03f * AppliedLp)
			{
				ExtLpL.Set(Biquad::Type::LowPass, Lp, 0.707f, Sr);
				CopyCoefs(ExtLpL, ExtLpR);
				AppliedLp = Lp;
			}
			const float AirHz = 250.0f + 7.0f * std::min(Params.AirspeedMs, 300.0f);
			if (bForce || std::fabs(AirHz - AppliedAirHz) > 5.0f)
			{
				AirBandL.Set(Biquad::Type::BandPass, AirHz, 0.5f, Sr);
				CopyCoefs(AirBandL, AirBandR);
				AppliedAirHz = AirHz;
			}
		}

		static void CopyCoefs(const Biquad& From, Biquad& To)
		{
			To.B0 = From.B0; To.B1 = From.B1; To.B2 = From.B2; To.A1 = From.A1; To.A2 = From.A2;
		}

		static constexpr int NumDrops = 24;

		double SampleRate;
		WeatherBedParams Params;
		WhiteNoise Rng, RngR;
		PinkNoise PinkL_, PinkR_;
		Biquad WindBandL, WindBandR, HowlL, HowlR;
		Biquad HissHp, HissHpR, HissLp, HissLpR, SnowLp, SnowLpR, DustHp, DustHpR;
		Biquad ExtLpL, ExtLpR, AirBandL, AirBandR;
		OnePole RainSmooth, WindSmooth, DustSmooth, GainSmooth, AirSmooth, CanopySmooth;
		ValueNoise Gust, Gust2;
		Drop Drops[NumDrops];
		int NextDrop = 0;
		int64_t Counter = 0;
		float AppliedWindHz = 0.0f, AppliedLp = 0.0f, AppliedAirHz = 0.0f;
	};

	// --- Thunder ----------------------------------------------------------------------------------

	struct ThunderParams
	{
		float DurationSeconds = 3.0f;
		float Gain = 0.5f;
		float LowpassHz = 6000.0f;
		float Crack = 0.0f;
		uint64_t Seed = 1;
	};

	/** One clap of thunder. Trigger(), then render until IsFinished(). */
	class ThunderVoice final : public IGenerator
	{
	public:
		explicit ThunderVoice(double InSampleRate) : SampleRate(InSampleRate) {}

		void Trigger(const ThunderParams& P)
		{
			Params = P;
			Elapsed = 0;
			Rng = WhiteNoise(static_cast<uint32_t>(P.Seed * 2654435761ull) | 1u);
			Brown = BrownNoise{};
			const float Sr = static_cast<float>(SampleRate);
			Lp.Reset();
			Lp.Set(Biquad::Type::LowPass, std::clamp(P.LowpassHz, 80.0f, 12000.0f), 0.6f, Sr);
			RumbleLp.Reset();
			RumbleLp.Set(Biquad::Type::LowPass, 900.0f, 0.7f, Sr);
			// Rumble bursts: path segments of the channel arriving at different times.
			NumBursts = 5 + static_cast<int>(HashUnitLocal(P.Seed, 99) * 5.0);
			for (int I = 0; I < NumBursts; ++I)
			{
				Bursts[I].Start = static_cast<float>(std::pow(HashUnitLocal(P.Seed, I * 3 + 1), 1.6) * P.DurationSeconds * 0.75);
				Bursts[I].Attack = static_cast<float>(0.04 + 0.3 * HashUnitLocal(P.Seed, I * 3 + 2));
				Bursts[I].Decay = static_cast<float>(P.DurationSeconds * (0.12 + 0.25 * HashUnitLocal(P.Seed, I * 3 + 3)));
				Bursts[I].Amp = static_cast<float>(0.4 + 0.6 * HashUnitLocal(P.Seed, I * 7 + 5)) * (I == 0 ? 1.0f : 0.8f);
			}
			Bursts[0].Start = 0.0f;
			bActive = true;
		}

		bool IsFinished() const { return !bActive; }

		virtual void Render(float* Out, int Frames, int NumChannels) override
		{
			for (int I = 0; I < Frames; ++I)
			{
				float S = 0.0f;
				if (bActive)
				{
					const double T = static_cast<double>(Elapsed++) / SampleRate;
					const float White = Rng.Next();
					float Env = 0.0f;
					for (int B = 0; B < NumBursts; ++B)
					{
						const Burst& Bu = Bursts[B];
						const double Tb = T - Bu.Start;
						if (Tb >= 0.0)
						{
							const float A = Tb < Bu.Attack ? static_cast<float>(Tb / Bu.Attack) : static_cast<float>(std::exp(-(Tb - Bu.Attack) / Bu.Decay));
							Env += A * Bu.Amp;
						}
					}
					// Normalise the burst sum so a long, busy rumble is no louder than a single clap.
					const float Rumble = RumbleLp.Process(Brown.Process(White)) * Env / (1.0f + 0.25f * static_cast<float>(NumBursts));
					const float Crack = (White - LastWhite) * Params.Crack * PercAt(T, 0.0008f, 0.06f) * 0.9f
						+ White * Params.Crack * PercAt(T - 0.05, 0.002f, 0.18f) * 0.35f;
					LastWhite = White;
					S = SoftClip(Lp.Process(Rumble * 0.9f + Crack)) * Params.Gain;
					if (T > Params.DurationSeconds + 1.5)
					{
						bActive = false;
					}
				}
				WriteFrame(Out, I, NumChannels, S, S);
			}
		}

	private:
		static double HashUnitLocal(uint64_t Seed, int I)
		{
			return 0.5 * (static_cast<double>(HashNoise(Seed, I)) + 1.0);
		}

		struct Burst
		{
			float Start = 0.0f, Attack = 0.1f, Decay = 1.0f, Amp = 1.0f;
		};

		double SampleRate;
		ThunderParams Params;
		WhiteNoise Rng;
		BrownNoise Brown;
		Biquad Lp, RumbleLp;
		Burst Bursts[10];
		int NumBursts = 0;
		int64_t Elapsed = 0;
		float LastWhite = 0.0f;
		bool bActive = false;
	};

	// --- Engine -----------------------------------------------------------------------------------

	struct EngineParams
	{
		/** 0..1 spool (EngineSpool::Rpm01). */
		float Rpm01 = 0.0f;
		float Throttle01 = 0.0f;
		/** Doppler ratio (1 in the cabin). */
		float PitchScale = 1.0f;
		float Gain = 1.0f;
		float LowpassHz = 20000.0f;
		/** Heard from inside the cabin (structure-borne colour) rather than outside. */
		bool bInterior = false;
	};

	class EngineVoice final : public IGenerator
	{
	public:
		static constexpr int NumHarmonics = 10;

		explicit EngineVoice(double InSampleRate, uint32_t Seed = 0xE61Eu) : SampleRate(InSampleRate), Rng(Seed)
		{
			const float Sr = static_cast<float>(SampleRate);
			RpmSmooth.SetTime(0.05f, Sr);
			PitchSmooth.SetTime(0.08f, Sr);
			GainSmooth.SetTime(0.05f, Sr);
			ThrottleSmooth.SetTime(0.1f, Sr);
			Roar.Set(Biquad::Type::BandPass, 380.0f, 0.6f, Sr);
			ApplyFilters(true);
		}

		void SetParams(const EngineParams& P) { Params = P; }
		const EngineParams& GetParams() const { return Params; }

		/** Blade-pass fundamental for a spool and Doppler ratio (exposed for tests). */
		static double FundamentalHz(double Rpm01, double PitchScale) { return (34.0 + 96.0 * Rpm01) * PitchScale; }

		virtual void Render(float* Out, int Frames, int NumChannels) override
		{
			for (int I = 0; I < Frames; ++I)
			{
				if ((Counter++ & 63) == 0)
				{
					ApplyFilters(false);
				}
				const float Rpm = RpmSmooth.Process(Clamp01(Params.Rpm01));
				const float Pitch = PitchSmooth.Process(std::clamp(Params.PitchScale, 0.25f, 4.0f));
				const float Thr = ThrottleSmooth.Process(Clamp01(Params.Throttle01));
				const float Gain = GainSmooth.Process(Params.Gain);
				const double F0 = FundamentalHz(Rpm, Pitch);
				const double Nyq = 0.45 * SampleRate;

				float Harm = 0.0f;
				for (int K = 0; K < NumHarmonics; ++K)
				{
					const double Fk = F0 * (K + 1);
					Phases[K] = Frac(Phases[K] + Fk / SampleRate);
					if (Fk < Nyq)
					{
						// Odd blade-pass harmonics a little stronger: the propeller's buzz.
						const float Amp = (K % 2 == 0 ? 1.0f : 0.7f) / static_cast<float>(K + 1);
						Harm += Amp * SinTurns(Phases[K]);
					}
				}
				const double WhineHz = (1700.0 + 2700.0 * Rpm) * Pitch;
				WhinePhase = Frac(WhinePhase + WhineHz / SampleRate);
				WhinePhase2 = Frac(WhinePhase2 + 1.51 * WhineHz / SampleRate);
				const float Whine = (SinTurns(WhinePhase) + 0.4f * SinTurns(WhinePhase2)) * Rpm * Rpm * (Params.bInterior ? 0.03f : 0.08f);
				const float Combustion = Roar.Process(Pink.Process(Rng.Next())) * (0.3f + 0.7f * Thr) * Rpm * 0.9f;

				float S = Harm * 0.22f + Whine + Combustion;
				if (Params.bInterior)
				{
					SeatPhase = Frac(SeatPhase + 0.5 * F0 / SampleRate);
					S = S * 0.8f + SinTurns(SeatPhase) * 0.12f * Rpm;
				}
				const float Level = std::pow(Rpm, 1.4f) * (0.55f + 0.45f * Thr);
				S = OutLp.Process(S) * Level * Gain;
				WriteFrame(Out, I, NumChannels, S, S);
			}
		}

	private:
		void ApplyFilters(bool bForce)
		{
			const float Sr = static_cast<float>(SampleRate);
			float Lp = std::clamp(Params.LowpassHz, 80.0f, 20000.0f);
			if (Params.bInterior)
			{
				Lp = std::min(Lp, 900.0f + 1600.0f * Clamp01(Params.Rpm01));
			}
			if (bForce || std::fabs(Lp - AppliedLp) > 0.03f * AppliedLp)
			{
				OutLp.Set(Biquad::Type::LowPass, Lp, 0.707f, Sr);
				AppliedLp = Lp;
			}
		}

		double SampleRate;
		EngineParams Params;
		WhiteNoise Rng;
		PinkNoise Pink;
		Biquad Roar, OutLp;
		OnePole RpmSmooth, PitchSmooth, GainSmooth, ThrottleSmooth;
		double Phases[NumHarmonics] = {};
		double WhinePhase = 0.0, WhinePhase2 = 0.0, SeatPhase = 0.0;
		int64_t Counter = 0;
		float AppliedLp = 0.0f;
	};

	// --- Chime ------------------------------------------------------------------------------------

	/** Two-tone suit warning, A5 -> E5 at A4 = 432 Hz (864 Hz, 648 Hz): urgent but not harsh. */
	class ChimeVoice final : public IGenerator
	{
	public:
		explicit ChimeVoice(double InSampleRate) : SampleRate(InSampleRate) {}

		void Trigger(float InGain, double HighHz = 864.0, double LowHz = 648.0)
		{
			Gain = InGain;
			High = HighHz;
			Low = LowHz;
			Elapsed = 0;
			bActive = true;
		}

		bool IsFinished() const { return !bActive; }

		virtual void Render(float* Out, int Frames, int NumChannels) override
		{
			for (int I = 0; I < Frames; ++I)
			{
				float S = 0.0f;
				if (bActive)
				{
					const double T = static_cast<double>(Elapsed++) / SampleRate;
					const double T2 = T - 0.18;
					S = (SinTurns(High * T) + 0.25f * SinTurns(2.0 * High * T)) * PercAt(T, 0.004f, 0.12f);
					if (T2 >= 0.0)
					{
						S += (SinTurns(Low * T2) + 0.25f * SinTurns(2.0 * Low * T2)) * PercAt(T2, 0.004f, 0.16f);
					}
					S *= Gain * 0.3f;
					if (T > 1.2)
					{
						bActive = false;
					}
				}
				WriteFrame(Out, I, NumChannels, S, S);
			}
		}

	private:
		double SampleRate;
		float Gain = 0.5f;
		double High = 864.0, Low = 648.0;
		int64_t Elapsed = 0;
		bool bActive = false;
	};

	/** Adapts a RadioReceiver-like object with Render(float*, int, int) to IGenerator. */
	template <typename T>
	class GeneratorAdapter final : public IGenerator
	{
	public:
		template <typename... TArgs>
		explicit GeneratorAdapter(TArgs&&... Args) : Inner(static_cast<TArgs&&>(Args)...) {}

		virtual void Render(float* Out, int Frames, int NumChannels) override { Inner.Render(Out, Frames, NumChannels); }

		T Inner;
	};
} // namespace AV::Audio
