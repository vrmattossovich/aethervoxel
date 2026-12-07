// Copyright AetherVoxel. All rights reserved.
//
// AVDsp.h — the small DSP toolkit every AVAudio generator is built from.
//
//   * Sine table oscillator (phase in turns, 4096-point table with linear interpolation:
//     about -100 dB harmonic error, a few ns per sample).
//   * Deterministic noise: a counter-based hash (pure function of seed and sample index, so a
//     broadcast sounds identical on every client) and a fast xorshift for local textures.
//   * Pink noise (Paul Kellet's refined filter), brown noise (leaky integrator).
//   * RBJ biquads (low-pass, high-pass, band-pass, peaking), a one-pole smoother.
//   * Envelopes evaluated as pure functions of elapsed time (no per-voice state to drift).
//   * Equal-power crossfade, dB helpers, a soft limiter and a compact stereo reverb.
//
// Conventions: float audio, double time. All state is plain members; nothing allocates after
// construction except Reverb (sized once from the sample rate). Denormals are flushed by adding
// a tiny DC offset inside the recursive filters.

#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>

namespace AV::Audio
{
	constexpr double PiD = 3.14159265358979323846;
	constexpr float PiF = 3.14159265358979323846f;
	constexpr float AntiDenormal = 1.0e-20f;

	inline float Clamp01(float X) { return X < 0.0f ? 0.0f : (X > 1.0f ? 1.0f : X); }
	inline float Lerp(float A, float B, float T) { return A + (B - A) * T; }
	inline float DbToGain(float Db) { return std::pow(10.0f, Db / 20.0f); }
	inline float GainToDb(float Gain) { return Gain > 1.0e-10f ? 20.0f * std::log10(Gain) : -200.0f; }

	/** Fractional part, always in [0, 1). */
	inline double Frac(double X) { return X - std::floor(X); }

	// --- Oscillators ----------------------------------------------------------------------------

	class SineTable
	{
	public:
		static constexpr int Size = 4096;

		static const SineTable& Get()
		{
			static const SineTable Table;
			return Table;
		}

		/** sin(2 pi * Turns), Turns in [0, 1). */
		float operator()(double Turns) const
		{
			const double Pos = Turns * Size;
			const int I = static_cast<int>(Pos);
			const float F = static_cast<float>(Pos - I);
			const int Index = I & (Size - 1);
			return Values[static_cast<size_t>(Index)] + (Values[static_cast<size_t>(Index) + 1] - Values[static_cast<size_t>(Index)]) * F;
		}

	private:
		SineTable()
		{
			for (int I = 0; I <= Size; ++I)
			{
				Values[static_cast<size_t>(I)] = static_cast<float>(std::sin(2.0 * PiD * I / Size));
			}
		}

		std::array<float, Size + 1> Values{};
	};

	/** Sine of a phase given in turns (any real value). */
	inline float SinTurns(double Turns)
	{
		return SineTable::Get()(Frac(Turns));
	}

	// --- Noise ----------------------------------------------------------------------------------

	/** Counter-based white noise in [-1, 1): a pure function of (Seed, Index). */
	inline float HashNoise(uint64_t Seed, int64_t Index)
	{
		uint64_t X = Seed ^ (static_cast<uint64_t>(Index) * 0x9E3779B97F4A7C15ull);
		X = (X ^ (X >> 30)) * 0xBF58476D1CE4E5B9ull;
		X = (X ^ (X >> 27)) * 0x94D049BB133111EBull;
		X ^= X >> 31;
		return static_cast<float>(static_cast<double>(X >> 40) * (2.0 / 16777216.0) - 1.0);
	}

	/** Fast local white noise (xorshift32), [-1, 1). For textures that need not be broadcast-exact. */
	struct WhiteNoise
	{
		uint32_t State = 0x12345678u;

		explicit WhiteNoise(uint32_t Seed = 0x12345678u) : State(Seed ? Seed : 0x12345678u) {}

		float Next()
		{
			State ^= State << 13;
			State ^= State >> 17;
			State ^= State << 5;
			return static_cast<float>(static_cast<double>(State >> 8) * (2.0 / 16777216.0) - 1.0);
		}

		/** Uniform [0, 1). */
		float Unit() { return 0.5f * (Next() + 1.0f); }
	};

	/** Pink (1/f) noise, Paul Kellet's refined method; roughly unit RMS for unit white input. */
	struct PinkNoise
	{
		float B0 = 0, B1 = 0, B2 = 0, B3 = 0, B4 = 0, B5 = 0, B6 = 0;

		float Process(float White)
		{
			B0 = 0.99886f * B0 + White * 0.0555179f;
			B1 = 0.99332f * B1 + White * 0.0750759f;
			B2 = 0.96900f * B2 + White * 0.1538520f;
			B3 = 0.86650f * B3 + White * 0.3104856f;
			B4 = 0.55000f * B4 + White * 0.5329522f;
			B5 = -0.7616f * B5 - White * 0.0168980f;
			const float Out = B0 + B1 + B2 + B3 + B4 + B5 + B6 + White * 0.5362f;
			B6 = White * 0.115926f;
			return Out * 0.11f;
		}
	};

	/** Brown (1/f^2) noise: leaky integrator of white noise, normalised to roughly unit peak. */
	struct BrownNoise
	{
		float Y = 0.0f;

		float Process(float White)
		{
			Y = 0.995f * Y + 0.06f * White + AntiDenormal;
			return Y * 3.0f;
		}
	};

	// --- Filters --------------------------------------------------------------------------------

	/** One-pole low-pass / parameter smoother. */
	struct OnePole
	{
		float A = 0.0f; // feedback coefficient
		float Y = 0.0f;

		void SetCutoff(float Hz, float SampleRate)
		{
			A = std::exp(-2.0f * PiF * std::max(Hz, 0.01f) / SampleRate);
		}

		/** Time constant form: reaches 63 % of a step in Seconds. */
		void SetTime(float Seconds, float SampleRate)
		{
			A = Seconds > 0.0f ? std::exp(-1.0f / (Seconds * SampleRate)) : 0.0f;
		}

		float Process(float X)
		{
			Y = X + A * (Y - X) + AntiDenormal;
			return Y;
		}
	};

	/** RBJ cookbook biquad, transposed direct form II. */
	struct Biquad
	{
		float B0 = 1, B1 = 0, B2 = 0, A1 = 0, A2 = 0;
		float Z1 = 0, Z2 = 0;

		enum class Type : uint8_t { LowPass, HighPass, BandPass, Peak };

		void Set(Type T, float Hz, float Q, float SampleRate, float GainDb = 0.0f)
		{
			const float Nyquist = 0.5f * SampleRate;
			const float F = std::min(std::max(Hz, 10.0f), Nyquist * 0.98f);
			const float W0 = 2.0f * PiF * F / SampleRate;
			const float CosW = std::cos(W0);
			const float SinW = std::sin(W0);
			const float Alpha = SinW / (2.0f * std::max(Q, 0.05f));
			float NB0 = 1, NB1 = 0, NB2 = 0, NA0 = 1, NA1 = 0, NA2 = 0;
			switch (T)
			{
			case Type::LowPass:
				NB0 = (1.0f - CosW) * 0.5f; NB1 = 1.0f - CosW; NB2 = NB0;
				NA0 = 1.0f + Alpha; NA1 = -2.0f * CosW; NA2 = 1.0f - Alpha;
				break;
			case Type::HighPass:
				NB0 = (1.0f + CosW) * 0.5f; NB1 = -(1.0f + CosW); NB2 = NB0;
				NA0 = 1.0f + Alpha; NA1 = -2.0f * CosW; NA2 = 1.0f - Alpha;
				break;
			case Type::BandPass: // constant 0 dB peak gain
				NB0 = Alpha; NB1 = 0.0f; NB2 = -Alpha;
				NA0 = 1.0f + Alpha; NA1 = -2.0f * CosW; NA2 = 1.0f - Alpha;
				break;
			case Type::Peak:
			{
				const float Amp = std::pow(10.0f, GainDb / 40.0f);
				NB0 = 1.0f + Alpha * Amp; NB1 = -2.0f * CosW; NB2 = 1.0f - Alpha * Amp;
				NA0 = 1.0f + Alpha / Amp; NA1 = -2.0f * CosW; NA2 = 1.0f - Alpha / Amp;
				break;
			}
			}
			B0 = NB0 / NA0; B1 = NB1 / NA0; B2 = NB2 / NA0; A1 = NA1 / NA0; A2 = NA2 / NA0;
		}

		float Process(float X)
		{
			const float Y = B0 * X + Z1;
			Z1 = B1 * X - A1 * Y + Z2 + AntiDenormal;
			Z2 = B2 * X - A2 * Y;
			return Y;
		}

		void Reset() { Z1 = Z2 = 0.0f; }
	};

	// --- Envelopes (pure functions of time) ----------------------------------------------------

	/**
	 * Attack-decay-sustain-release level at Elapsed seconds into a note held for Hold seconds.
	 * Linear attack, exponential-shaped decay and release (raised cosine for click-free ends).
	 */
	inline float AdsrAt(double Elapsed, double Hold, float Attack, float Decay, float Sustain, float Release)
	{
		if (Elapsed < 0.0)
		{
			return 0.0f;
		}
		auto HeldLevel = [&](double T) -> float
		{
			if (T < Attack)
			{
				const float X = static_cast<float>(T / std::max(Attack, 1.0e-4f));
				return 0.5f - 0.5f * std::cos(PiF * X);
			}
			const double D = T - Attack;
			return Sustain + (1.0f - Sustain) * static_cast<float>(std::exp(-D / std::max(Decay, 1.0e-4f)));
		};
		if (Elapsed < Hold)
		{
			return HeldLevel(Elapsed);
		}
		const double R = Elapsed - Hold;
		if (R >= Release)
		{
			return 0.0f;
		}
		const float X = static_cast<float>(R / std::max(Release, 1.0e-4f));
		return HeldLevel(Hold) * (0.5f + 0.5f * std::cos(PiF * X));
	}

	/** Percussive envelope: short attack then exponential decay with time constant Decay. */
	inline float PercAt(double Elapsed, float Attack, float Decay)
	{
		if (Elapsed < 0.0)
		{
			return 0.0f;
		}
		if (Elapsed < Attack)
		{
			return static_cast<float>(Elapsed / std::max(Attack, 1.0e-5f));
		}
		return static_cast<float>(std::exp(-(Elapsed - Attack) / std::max(Decay, 1.0e-4f)));
	}

	// --- Mixing helpers ---------------------------------------------------------------------------

	/** Equal-power crossfade gains for position X in [0, 1]: Out^2 + In^2 == 1. */
	struct CrossfadeGains
	{
		float Out = 1.0f;
		float In = 0.0f;
	};

	inline CrossfadeGains EqualPowerCrossfade(float X)
	{
		const float C = Clamp01(X);
		return {std::cos(C * 0.5f * PiF), std::sin(C * 0.5f * PiF)};
	}

	/** Constant-power pan, Pan in [-1, 1]. */
	inline void PanGains(float Pan, float& OutL, float& OutR)
	{
		const float P = 0.25f * PiF * (std::max(-1.0f, std::min(1.0f, Pan)) + 1.0f);
		OutL = std::cos(P);
		OutR = std::sin(P);
	}

	/** Smooth saturator: linear for small X, approaches +-1. */
	inline float SoftClip(float X)
	{
		if (X > 3.0f) return 1.0f;
		if (X < -3.0f) return -1.0f;
		const float X2 = X * X;
		return X * (27.0f + X2) / (27.0f + 9.0f * X2);
	}

	/** Program limiter: envelope follower with fast attack, slow release, then soft clip. */
	struct Limiter
	{
		float Threshold = 0.7f;
		float Env = 0.0f;
		float AttackCoef = 0.0f;
		float ReleaseCoef = 0.0f;

		void Init(float SampleRate)
		{
			AttackCoef = std::exp(-1.0f / (0.002f * SampleRate));
			ReleaseCoef = std::exp(-1.0f / (0.250f * SampleRate));
		}

		void Process(float& L, float& R)
		{
			const float Peak = std::max(std::fabs(L), std::fabs(R));
			const float Coef = Peak > Env ? AttackCoef : ReleaseCoef;
			Env = Peak + Coef * (Env - Peak) + AntiDenormal;
			const float Gain = Env > Threshold ? Threshold / Env : 1.0f;
			L = SoftClip(L * Gain);
			R = SoftClip(R * Gain);
		}
	};

	// --- Reverb -----------------------------------------------------------------------------------

	/**
	 * Compact stereo reverb (Schroeder/Moorer topology as in Freeverb): 4 damped combs and 2
	 * allpasses per channel, delay lengths scaled from 44.1 kHz and decorrelated between channels.
	 */
	class Reverb
	{
	public:
		void Init(float SampleRate, float RoomSize = 0.84f, float Damping = 0.35f)
		{
			const float Scale = SampleRate / 44100.0f;
			static constexpr int CombLengths[4] = {1557, 1617, 1491, 1422};
			static constexpr int AllpassLengths[2] = {556, 441};
			for (int C = 0; C < 2; ++C)
			{
				const int Spread = C == 0 ? 0 : 23;
				for (int I = 0; I < 4; ++I)
				{
					Combs[C][I].Init(static_cast<int>(static_cast<float>(CombLengths[I] + Spread) * Scale), RoomSize, Damping);
				}
				for (int I = 0; I < 2; ++I)
				{
					Allpasses[C][I].Init(static_cast<int>(static_cast<float>(AllpassLengths[I] + Spread) * Scale));
				}
			}
		}

		/** Adds the wet signal of (InL, InR) to (L, R). */
		void Process(float InL, float InR, float Wet, float& L, float& R)
		{
			const float In = (InL + InR) * 0.015f;
			float Out[2] = {0.0f, 0.0f};
			for (int C = 0; C < 2; ++C)
			{
				float Acc = 0.0f;
				for (auto& CombFilter : Combs[C])
				{
					Acc += CombFilter.Process(In);
				}
				for (auto& Ap : Allpasses[C])
				{
					Acc = Ap.Process(Acc);
				}
				Out[C] = Acc;
			}
			L += Out[0] * Wet;
			R += Out[1] * Wet;
		}

	private:
		struct Comb
		{
			std::vector<float> Buffer;
			size_t Index = 0;
			float Feedback = 0.84f;
			float Damp = 0.35f;
			float Store = 0.0f;

			void Init(int Length, float InFeedback, float InDamp)
			{
				Buffer.assign(static_cast<size_t>(std::max(Length, 1)), 0.0f);
				Index = 0;
				Feedback = InFeedback;
				Damp = InDamp;
				Store = 0.0f;
			}

			float Process(float X)
			{
				const float Y = Buffer[Index];
				Store = Y * (1.0f - Damp) + Store * Damp + AntiDenormal;
				Buffer[Index] = X + Store * Feedback;
				Index = Index + 1 == Buffer.size() ? 0 : Index + 1;
				return Y;
			}
		};

		struct Allpass
		{
			std::vector<float> Buffer;
			size_t Index = 0;

			void Init(int Length)
			{
				Buffer.assign(static_cast<size_t>(std::max(Length, 1)), 0.0f);
				Index = 0;
			}

			float Process(float X)
			{
				const float B = Buffer[Index];
				Buffer[Index] = X + B * 0.5f + AntiDenormal;
				Index = Index + 1 == Buffer.size() ? 0 : Index + 1;
				return B - X;
			}
		};

		Comb Combs[2][4];
		Allpass Allpasses[2][2];
	};
} // namespace AV::Audio
