// Copyright AetherVoxel. All rights reserved.
//
// AVRadioSynth.h — the 432 Hz radio: four generative broadcast channels and the receiver that
// tunes between them. Royalty-free by construction: every note is composed and synthesised here.
//
// Channels (all major-mode, consonant, slow: music to fly to)
//   0 Aether Drift   56 BPM  A lydian, just intonation  long pads, sub drone, sparse glass bells
//   1 Tidal Glass    72 BPM  D major pentatonic          kalimba arpeggios over soft bass and pad
//   2 Lo-Fi Orbit    80 BPM  F major                     FM electric piano 7ths, mellow drums, vinyl
//   3 Solar Choir    48 BPM  A major, just intonation    formant choir, root+fifth drone, overtone bells
//
// How a broadcast is made deterministic
//   * Composition: Station::ComposeStep(K) is a pure function of (channel seed, step K). Chords
//     follow a progression picked per 8-bar section by hash, so the music evolves for hours
//     without repeating exactly, yet any client computes the same notes.
//   * Synthesis: a note's sample at absolute index N is a pure function of the note and N
//     (oscillator phase = f * elapsed, envelopes evaluated from elapsed time, noise hashed by
//     index). Seeking re-composes a look-back window, so tuning in mid-chord sounds right.
//   * Only the bus (warmth filter, reverb, limiter) has state; it converges within ~2 s.
//
// Every pitch comes from TuningTable (AVTuning.h) with A4 = 432 Hz.

#pragma once

#include "Pure/AVBroadcast.h"
#include "Pure/AVDsp.h"
#include "Pure/AVTuning.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace AV::Audio
{
	enum class Instrument : uint8_t
	{
		Pad,
		Choir,
		EPiano,
		Bell,
		Kalimba,
		Bass,
		Drone,
		Kick,
		Hat,
		Rim,
	};

	struct NoteEvent
	{
		int64_t Start = 0;
		/** Held length in samples (release follows). */
		int64_t Hold = 0;
		double Hz = 432.0;
		float Velocity = 0.5f;
		float Pan = 0.0f;
		float Attack = 0.01f;
		float Release = 0.5f;
		/** Instrument-specific (bell decay scale, choir vowel 0 = oo .. 1 = ah). */
		float Colour = 0.0f;
		Instrument Kind = Instrument::Pad;
		uint64_t Seed = 0;
	};

	inline uint64_t HashU64(uint64_t A, uint64_t B)
	{
		uint64_t X = A ^ (B + 0x9E3779B97F4A7C15ull + (A << 6) + (A >> 2));
		X = (X ^ (X >> 30)) * 0xBF58476D1CE4E5B9ull;
		X = (X ^ (X >> 27)) * 0x94D049BB133111EBull;
		return X ^ (X >> 31);
	}

	inline double HashUnit(uint64_t A, uint64_t B)
	{
		return static_cast<double>(HashU64(A, B) >> 11) * (1.0 / 9007199254740992.0);
	}

	// --- Instruments: one note's mono sample at elapsed time T (seconds) -----------------------

	namespace Detail
	{
		/** Vowel formant weight of a partial at frequency F (oo -> ah as Colour goes 0 -> 1). */
		inline float FormantWeight(double F, float Colour)
		{
			const double F1 = 300.0 + 450.0 * Colour;   // oo 300 Hz, ah 750 Hz
			const double F2 = 870.0 + 350.0 * Colour;   // oo 870 Hz, ah 1220 Hz
			const double F3 = 2600.0;
			auto Bump = [](double X, double C, double W) { const double D = (X - C) / W; return std::exp(-D * D); };
			return static_cast<float>(Bump(F, F1, 140.0) + 0.6 * Bump(F, F2, 200.0) + 0.18 * Bump(F, F3, 380.0) + 0.02);
		}
	}

	/** A note in play: its event plus anything precomputed once from it (still pure). */
	struct ActiveNote
	{
		NoteEvent E;
		int64_t End = 0;
		float PanL = 0.7f;
		float PanR = 0.7f;
		float Partials[16] = {};
		int NumPartials = 0;

		void Prepare(double SampleRate)
		{
			PanGains(E.Pan, PanL, PanR);
			const double HoldS = static_cast<double>(E.Hold) / SampleRate;
			double Tail = E.Release;
			switch (E.Kind)
			{
			case Instrument::Bell: Tail = 4.5 * (1.0 + E.Colour); break;
			case Instrument::Kalimba: Tail = 2.4; break;
			case Instrument::Kick: Tail = 0.9; break;
			case Instrument::Hat: Tail = 0.15; break;
			case Instrument::Rim: Tail = 0.35; break;
			default: break;
			}
			const bool bPercussive = E.Kind == Instrument::Bell || E.Kind == Instrument::Kalimba ||
				E.Kind == Instrument::Kick || E.Kind == Instrument::Hat || E.Kind == Instrument::Rim;
			End = E.Start + static_cast<int64_t>(((bPercussive ? 0.0 : HoldS) + Tail) * SampleRate) + 1;

			if (E.Kind == Instrument::Choir)
			{
				NumPartials = 0;
				float Sum = 0.0f;
				for (int K = 1; K <= 16 && E.Hz * K < 4200.0; ++K)
				{
					const float W = Detail::FormantWeight(E.Hz * K, E.Colour) / std::sqrt(static_cast<float>(K));
					Partials[NumPartials++] = W;
					Sum += W;
				}
				for (int K = 0; K < NumPartials; ++K)
				{
					Partials[K] /= std::max(Sum, 1.0e-3f);
				}
			}
		}

		/** Mono sample at absolute index N. */
		float Sample(int64_t N, double SampleRate) const
		{
			const double T = static_cast<double>(N - E.Start) / SampleRate;
			if (T < 0.0)
			{
				return 0.0f;
			}
			const double HoldS = static_cast<double>(E.Hold) / SampleRate;
			const double F = E.Hz;
			const float V = E.Velocity;
			switch (E.Kind)
			{
			case Instrument::Pad:
			{
				const float Env = AdsrAt(T, HoldS, E.Attack, 6.0f, 0.75f, E.Release);
				if (Env <= 0.0f) return 0.0f;
				float S = 0.0f;
				// Six partials (1/k^1.35), each as a slowly beating detuned pair (+-4 cents): a warm string pad.
				static constexpr float Amps[6] = {0.5f, 0.1961f, 0.1131f, 0.0769f, 0.0570f, 0.0446f};
				for (int K = 1; K <= 6; ++K)
				{
					const double Fk = F * K;
					if (Fk > 9000.0) break;
					S += Amps[K - 1] * (SinTurns(Fk * 1.00231 * T + 0.13 * K) + SinTurns(Fk * 0.99769 * T + 0.71 * K));
				}
				return S * Env * V * 0.42f;
			}
			case Instrument::Choir:
			{
				const float Env = AdsrAt(T, HoldS, E.Attack, 8.0f, 0.85f, E.Release);
				if (Env <= 0.0f) return 0.0f;
				// Delayed vibrato, 5.1 Hz, +-0.35 %: phase is the analytic integral of the FM.
				const double Depth = 0.0035 * std::min(1.0, std::max(0.0, (T - 0.8) / 1.5));
				const double Fv = 5.1;
				const double Vib = Depth / (2.0 * PiD * Fv) * (1.0 - std::cos(2.0 * PiD * Fv * T));
				float S = 0.0f;
				for (int K = 0; K < NumPartials; ++K)
				{
					const double Fk = F * (K + 1);
					S += Partials[K] * SinTurns(Fk * (T + Vib) + 0.37 * K);
				}
				return S * Env * V * 0.9f;
			}
			case Instrument::EPiano:
			{
				const float Env = AdsrAt(T, HoldS, 0.002f, 1.4f, 0.28f, E.Release);
				if (Env <= 0.0f) return 0.0f;
				const double Index = 1.1 * std::exp(-T / 0.5) + 0.25;
				const double Mod = SinTurns(F * T);
				float S = SinTurns(F * T + Index / (2.0 * PiD) * Mod);
				if (F * 14.0 < 16000.0)
				{
					S += 0.12f * SinTurns(F * 14.0 * T) * PercAt(T, 0.0005f, 0.018f);
				}
				return S * Env * V * 0.5f;
			}
			case Instrument::Bell:
			{
				static constexpr double Ratios[5] = {1.0, 2.0, 3.01, 4.2, 5.43};
				static constexpr float Amps[5] = {1.0f, 0.45f, 0.22f, 0.11f, 0.07f};
				static constexpr float Decays[5] = {3.2f, 1.9f, 1.1f, 0.7f, 0.45f};
				const float Scale = 1.0f + E.Colour;
				float S = 0.0f;
				for (int K = 0; K < 5; ++K)
				{
					if (F * Ratios[K] > 14000.0) break;
					S += Amps[K] * SinTurns(F * Ratios[K] * T) * PercAt(T, 0.002f, Decays[K] * Scale);
				}
				return S * V * 0.35f;
			}
			case Instrument::Kalimba:
			{
				float S = SinTurns(F * T) * PercAt(T, 0.001f, 0.75f);
				// Tine overtone and pluck click are gone after 0.5 s / 40 ms: skip them then.
				if (T < 0.5 && F * 5.9 < 15000.0) S += 0.18f * SinTurns(F * 5.9 * T) * PercAt(T, 0.0005f, 0.06f);
				if (T < 0.04) S += 0.05f * HashNoise(E.Seed, N - E.Start) * PercAt(T, 0.0003f, 0.004f);
				return S * V * 0.5f;
			}
			case Instrument::Bass:
			{
				const float Env = AdsrAt(T, HoldS, 0.012f, 0.6f, 0.7f, E.Release);
				if (Env <= 0.0f) return 0.0f;
				return (SinTurns(F * T) + 0.22f * SinTurns(2.0 * F * T)) * Env * V * 0.55f;
			}
			case Instrument::Drone:
			{
				const float Env = AdsrAt(T, HoldS, E.Attack, 10.0f, 0.9f, E.Release);
				if (Env <= 0.0f) return 0.0f;
				const float Breath = 0.8f + 0.2f * SinTurns(0.07 * T + 0.25);
				return (SinTurns(F * T) + 0.45f * SinTurns(2.0 * F * T + 0.1) + 0.2f * SinTurns(3.0 * F * T + 0.3)) * Env * Breath * V * 0.4f;
			}
			case Instrument::Kick:
			{
				// f(t) = 46 + 64 e^(-t/40ms); phase is its integral.
				const double Turns = 46.0 * T + 64.0 * 0.04 * (1.0 - std::exp(-T / 0.04));
				return SinTurns(Turns) * PercAt(T, 0.001f, 0.22f) * V * 0.8f;
			}
			case Instrument::Hat:
			{
				const int64_t I = N - E.Start;
				const float Hp = HashNoise(E.Seed, I) - HashNoise(E.Seed, I - 1);
				return Hp * PercAt(T, 0.0004f, 0.03f) * V * 0.12f;
			}
			case Instrument::Rim:
			{
				const int64_t I = N - E.Start;
				const float Noise = HashNoise(E.Seed, I) * PercAt(T, 0.001f, 0.07f);
				const float Tone = SinTurns(F * T) * PercAt(T, 0.001f, 0.04f);
				return (0.5f * Noise + 0.6f * Tone) * V * 0.3f;
			}
			}
			return 0.0f;
		}
	};

	// --- Stations ---------------------------------------------------------------------------------

	enum class StationId : uint8_t
	{
		AetherDrift = 0,
		TidalGlass = 1,
		LoFiOrbit = 2,
		SolarChoir = 3,
		Count = 4,
	};

	constexpr int NumStations = static_cast<int>(StationId::Count);

	struct StationInfo
	{
		const char* Name = "";
		const char* Tagline = "";
		double Bpm = 60.0;
		int RootMidi = 45;
		Scale Mode = MajorScale;
		Temperament Tuning = Temperament::Equal;
		int TonicPitchClass = 9;
		/** Bus: warmth low-pass (Hz), reverb wet, output gain. */
		float WarmthHz = 9000.0f;
		float ReverbWet = 0.3f;
		float OutputGain = 1.0f;
	};

	inline StationInfo GetStationInfo(StationId Id)
	{
		StationInfo S;
		switch (Id)
		{
		case StationId::AetherDrift:
			S = {"Aether Drift", "Long pads and glass bells, A lydian", 56.0, 45, LydianScale, Temperament::Just, 9, 7000.0f, 0.55f, 1.35f};
			break;
		case StationId::TidalGlass:
			S = {"Tidal Glass", "Kalimba tides in D major", 72.0, 50, MajorScale, Temperament::Equal, 2, 9500.0f, 0.38f, 1.25f};
			break;
		case StationId::LoFiOrbit:
			S = {"Lo-Fi Orbit", "Mellow keys and soft beats", 80.0, 41, MajorScale, Temperament::Equal, 5, 6200.0f, 0.22f, 1.15f};
			break;
		case StationId::SolarChoir:
		default:
			S = {"Solar Choir", "Voices on the 432 Hz overtone series", 48.0, 45, MajorScale, Temperament::Just, 9, 6500.0f, 0.6f, 1.3f};
			break;
		}
		return S;
	}

	/**
	 * One broadcast channel: composer + voice renderer + bus. Render() continues from the last
	 * position; Seek() jumps (rebuilding the notes still sounding at the new position).
	 */
	class Station
	{
	public:
		Station(StationId InId, uint64_t BroadcastSeed, double InSampleRate)
			: Id(InId)
			, Info(GetStationInfo(InId))
			, Seed(HashU64(BroadcastSeed, static_cast<uint64_t>(InId) + 1))
			, SampleRate(InSampleRate)
		{
			Grid.Bpm = Info.Bpm;
			Grid.SampleRate = SampleRate;
			Table.ReferenceHz = A4Hz432;
			Table.Mode = Info.Tuning;
			Table.TonicPitchClass = Info.TonicPitchClass;
			const float Sr = static_cast<float>(SampleRate);
			WarmL.Set(Biquad::Type::LowPass, Info.WarmthHz, 0.6f, Sr);
			WarmR = WarmL;
			Room.Init(Sr, 0.86f, 0.3f);
			Limit.Init(Sr);
			Limit.Threshold = 0.6f;
			Active.reserve(64);
			Scratch.reserve(16);
		}

		StationId GetId() const { return Id; }
		const StationInfo& GetInfo() const { return Info; }
		const TuningTable& GetTuning() const { return Table; }
		const MusicalGrid& GetGrid() const { return Grid; }
		int64_t Position() const { return Pos; }
		size_t NumActiveNotes() const { return Active.size(); }

		/** Notes that start in step K (pure). Appends to Out. */
		void ComposeStep(int64_t K, std::vector<NoteEvent>& Out) const
		{
			switch (Id)
			{
			case StationId::AetherDrift: ComposeDrift(K, Out); break;
			case StationId::TidalGlass: ComposeTidal(K, Out); break;
			case StationId::LoFiOrbit: ComposeLoFi(K, Out); break;
			default: ComposeChoir(K, Out); break;
			}
		}

		/** Jump to absolute sample N, keeping every note that would still be sounding there. */
		void Seek(int64_t N)
		{
			Active.clear();
			const int64_t KNow = Grid.StepAt(N);
			const int64_t Lookback = static_cast<int64_t>(std::ceil(MaxNoteSeconds / Grid.StepSeconds())) + 1;
			for (int64_t K = KNow - Lookback; K <= KNow; ++K)
			{
				Scratch.clear();
				ComposeStep(K, Scratch);
				for (const NoteEvent& E : Scratch)
				{
					AddNote(E, N);
				}
			}
			NextStep = KNow + 1;
			Pos = N;
		}

		/** Render Frames stereo samples (planar) continuing from Position(). */
		void Render(float* OutL, float* OutR, int Frames)
		{
			for (int I = 0; I < Frames; ++I)
			{
				const int64_t N = Pos + I;
				while (Grid.StepStart(NextStep) <= N)
				{
					Scratch.clear();
					ComposeStep(NextStep, Scratch);
					for (const NoteEvent& E : Scratch)
					{
						AddNote(E, N);
					}
					++NextStep;
				}
				float L = 0.0f, R = 0.0f;
				for (const ActiveNote& A : Active)
				{
					if (N >= A.E.Start && N < A.End)
					{
						const float S = A.Sample(N, SampleRate);
						L += S * A.PanL;
						R += S * A.PanR;
					}
				}
				if (Id == StationId::LoFiOrbit)
				{
					// Vinyl: sparse hashed crackle plus a breath of hiss.
					const float H = HashNoise(Seed ^ 0xC0FFEEull, N);
					const float Crackle = std::fabs(H) > 0.9993f ? H * 0.12f : 0.0f;
					const float Hiss = HashNoise(Seed ^ 0xBEEFull, N) * 0.0025f;
					L += Crackle + Hiss;
					R += Crackle * 0.8f + Hiss;
				}
				float WL = WarmL.Process(L);
				float WR = WarmR.Process(R);
				float OL = WL, OR = WR;
				Room.Process(WL, WR, Info.ReverbWet, OL, OR);
				OL *= Info.OutputGain;
				OR *= Info.OutputGain;
				Limit.Process(OL, OR);
				OutL[I] = OL;
				OutR[I] = OR;
			}
			Pos += Frames;
			// Retire finished notes once per block.
			Active.erase(std::remove_if(Active.begin(), Active.end(), [this](const ActiveNote& A) { return A.End <= Pos; }), Active.end());
		}

		/** Longest note + tail any channel composes (drones: 32 bars at 48 BPM + 7 s release). */
		static constexpr double MaxNoteSeconds = 48.0;

	private:
		void AddNote(const NoteEvent& E, int64_t Now)
		{
			ActiveNote A;
			A.E = E;
			A.Prepare(SampleRate);
			if (A.End > Now)
			{
				Active.push_back(A);
			}
		}

		// Common helpers ---------------------------------------------------------------------------

		int64_t Bar(int64_t K) const { return Grid.BarOf(K); }
		int InBar(int64_t K) const { return Grid.StepInBar(K); }
		uint64_t SectionHash(int64_t K, int BarsPerSection = 8) const
		{
			return HashU64(Seed, static_cast<uint64_t>(FloorDiv64(Bar(K), BarsPerSection)) * 7919ull + 17ull);
		}
		double StepHash(int64_t K, uint64_t Salt) const { return HashUnit(Seed ^ Salt, static_cast<uint64_t>(K)); }
		int64_t StepSamplesInt(double Steps) const { return static_cast<int64_t>(Steps * Grid.StepSamples()); }
		double Hz(int Midi) const { return Table.NoteHz(Midi); }

		/** Chord root degree for step K from a progression set chosen per section. */
		int ChordDegree(int64_t K, const int (*Progressions)[4], int NumProgressions, int BarsPerChord) const
		{
			const uint64_t H = SectionHash(K);
			const int P = static_cast<int>(H % static_cast<uint64_t>(NumProgressions));
			const int64_t ChordIndex = FloorDiv64(Bar(K), BarsPerChord);
			return Progressions[P][PositiveMod64(ChordIndex, 4)];
		}

		NoteEvent Make(Instrument Kind, int64_t K, double Hz_, float Vel, float Pan, double HoldSteps, float Attack, float Release, float Colour = 0.0f, double OffsetSteps = 0.0) const
		{
			NoteEvent E;
			E.Kind = Kind;
			E.Start = Grid.StepStart(K) + StepSamplesInt(OffsetSteps);
			E.Hold = StepSamplesInt(HoldSteps);
			E.Hz = Hz_;
			E.Velocity = Vel;
			E.Pan = Pan;
			E.Attack = Attack;
			E.Release = Release;
			E.Colour = Colour;
			E.Seed = HashU64(Seed, static_cast<uint64_t>(K) * 131ull + static_cast<uint64_t>(Kind));
			return E;
		}

		// Channel 0: Aether Drift ------------------------------------------------------------------

		void ComposeDrift(int64_t K, std::vector<NoteEvent>& Out) const
		{
			static constexpr int Progs[3][4] = {{0, 1, 5, 4}, {0, 2, 1, 0}, {5, 4, 0, 1}};
			const int S = InBar(K);
			const int64_t B = Bar(K);
			const int Root = Info.RootMidi;
			const Scale& M = Info.Mode;
			const int Deg = ChordDegree(K, Progs, 3, 2);
			if (S == 0 && PositiveMod64(B, 2) == 0)
			{
				// Pad voicing: root, fifth, ninth, tenth over two bars, slow swell.
				const int Voicing[4] = {Deg, Deg + 4, Deg + 8, Deg + 9};
				for (int V = 0; V < 4; ++V)
				{
					const int Midi = M.Note(Root + 12, Voicing[V]);
					Out.push_back(Make(Instrument::Pad, K, Hz(Midi), 0.26f, -0.6f + 0.4f * static_cast<float>(V), 32.0, 3.2f, 4.5f));
				}
			}
			if (S == 0 && PositiveMod64(B, 8) == 0)
			{
				Out.push_back(Make(Instrument::Drone, K, Hz(Root - 12), 0.5f, 0.0f, 128.0, 6.0f, 6.0f));
			}
			// Glass bells on eighth notes, sparse; denser in "bright" sections.
			const double Density = (SectionHash(K) >> 7) % 3 == 0 ? 0.22 : 0.1;
			if (S % 2 == 0 && StepHash(K, 0xB311) < Density)
			{
				const int Pick = static_cast<int>(StepHash(K, 0x5EED) * 5.0);
				static constexpr int ChordTones[5] = {0, 2, 4, 6, 8};
				const int Midi = M.Note(Root + 24, Deg + ChordTones[Pick]);
				const float Pan = static_cast<float>(StepHash(K, 0x9A) * 1.4 - 0.7);
				Out.push_back(Make(Instrument::Bell, K, Hz(Midi), 0.32f, Pan, 0.0, 0.002f, 3.0f, 0.4f));
			}
		}

		// Channel 1: Tidal Glass ---------------------------------------------------------------------

		void ComposeTidal(int64_t K, std::vector<NoteEvent>& Out) const
		{
			static constexpr int Progs[3][4] = {{0, 5, 3, 4}, {0, 4, 5, 3}, {3, 0, 4, 5}};
			const int S = InBar(K);
			const int Root = Info.RootMidi;
			const Scale& M = Info.Mode;
			const int Deg = ChordDegree(K, Progs, 3, 1);
			if (S == 0)
			{
				Out.push_back(Make(Instrument::Bass, K, Hz(M.Note(Root - 12, Deg)), 0.55f, 0.0f, 14.0, 0.02f, 0.4f));
				const int Voicing[3] = {Deg, Deg + 2, Deg + 4};
				for (int V = 0; V < 3; ++V)
				{
					Out.push_back(Make(Instrument::Pad, K, Hz(M.Note(Root + 12, Voicing[V])), 0.13f, -0.4f + 0.4f * static_cast<float>(V), 15.0, 0.9f, 1.4f));
				}
			}
			// Kalimba arpeggio through the chord's pentatonic-safe tones; up then down per bar.
			const double Rest = (SectionHash(K) >> 9) % 2 == 0 ? 0.18 : 0.35;
			if (StepHash(K, 0xA1) >= Rest)
			{
				static constexpr int Pattern[16] = {0, 2, 4, 7, 9, 7, 4, 2, 0, 4, 7, 9, 11, 9, 7, 4};
				const int Tone = Pattern[S];
				// Chord tones by scale degree, kept inside the pentatonic (no 4th / 7th degree).
				int Midi = M.Note(Root + 24, Deg + Tone / 2);
				if (!MajorPentatonic.Contains(Midi - Root))
				{
					Midi -= 1; // drop to the neighbouring pentatonic note
					if (!MajorPentatonic.Contains(Midi - Root)) Midi -= 1;
				}
				const float Vel = static_cast<float>(0.28 + 0.2 * StepHash(K, 0xA2)) * (S % 4 == 0 ? 1.15f : 1.0f);
				const float Pan = static_cast<float>(std::sin(static_cast<double>(K) * 0.37) * 0.55);
				Out.push_back(Make(Instrument::Kalimba, K, Hz(Midi), Vel, Pan, 0.0, 0.001f, 1.5f));
			}
		}

		// Channel 2: Lo-Fi Orbit -----------------------------------------------------------------------

		void ComposeLoFi(int64_t K, std::vector<NoteEvent>& Out) const
		{
			static constexpr int Progs[3][4] = {{0, 5, 1, 4}, {3, 2, 5, 0}, {0, 3, 2, 5}};
			const int S = InBar(K);
			const int Root = Info.RootMidi;
			const Scale& M = Info.Mode;
			const int Deg = ChordDegree(K, Progs, 3, 1);
			const uint64_t Sec = SectionHash(K);
			const bool bDrums = (Sec >> 5) % 4 != 0; // one section in four is a drumless breather
			const double Swing = 0.17;               // second 8th of each beat arrives late

			// Keys: maj7/min7 with the 9th, on the one and syncopated pushes.
			const bool bPush = (S == 6 && StepHash(K, 0xE1) < 0.5) || (S == 10 && StepHash(K, 0xE2) < 0.35);
			if (S == 0 || bPush)
			{
				const int Voicing[4] = {Deg + 2, Deg + 4, Deg + 6, Deg + 8};
				const double HoldSteps = S == 0 ? 14.0 : 4.0;
				for (int V = 0; V < 4; ++V)
				{
					// Strum: each voice 6 ms after the last.
					Out.push_back(Make(Instrument::EPiano, K, Hz(M.Note(Root + 12, Voicing[V])), S == 0 ? 0.3f : 0.22f,
						-0.3f + 0.2f * static_cast<float>(V), HoldSteps, 0.002f, 0.5f, 0.0f, 0.04 * V));
				}
			}
			if (S == 0)
			{
				Out.push_back(Make(Instrument::Bass, K, Hz(M.Note(Root, Deg)), 0.6f, 0.0f, 6.0, 0.01f, 0.2f));
			}
			if (S == 10 && StepHash(K, 0xBA) < 0.7)
			{
				Out.push_back(Make(Instrument::Bass, K, Hz(M.Note(Root, Deg + 4)), 0.45f, 0.0f, 4.0, 0.01f, 0.2f, 0.0f, Swing));
			}
			if (bDrums)
			{
				if (S == 0 || (S == 7 && StepHash(K, 0xD1) < 0.5) || S == 10)
				{
					Out.push_back(Make(Instrument::Kick, K, 50.0, S == 0 ? 0.75f : 0.55f, 0.0f, 0.0, 0.001f, 0.3f, 0.0f, S == 10 ? Swing : 0.0));
				}
				if (S == 4 || S == 12)
				{
					Out.push_back(Make(Instrument::Rim, K, Hz(Root + 31), 0.55f, 0.15f, 0.0, 0.001f, 0.2f));
				}
				if (S % 2 == 0)
				{
					const bool bOff = S % 4 == 2;
					Out.push_back(Make(Instrument::Hat, K, 0.0, static_cast<float>(bOff ? 0.35 : 0.5) * static_cast<float>(0.8 + 0.4 * StepHash(K, 0xC3)),
						0.3f, 0.0, 0.0005f, 0.05f, 0.0f, bOff ? Swing : 0.0));
				}
			}
			// A little lead phrase in some sections, from the chord on the upbeats.
			if ((Sec >> 11) % 3 == 0 && (S == 3 || S == 9 || S == 13) && StepHash(K, 0x1EAD) < 0.55)
			{
				const int Midi = M.Note(Root + 24, Deg + 2 * static_cast<int>(StepHash(K, 0x1EAE) * 4.0));
				Out.push_back(Make(Instrument::Bell, K, Hz(Midi), 0.2f, -0.35f, 0.0, 0.002f, 1.5f, -0.4f, Swing));
			}
		}

		// Channel 3: Solar Choir -----------------------------------------------------------------------

		void ComposeChoir(int64_t K, std::vector<NoteEvent>& Out) const
		{
			static constexpr int Progs[3][4] = {{0, 3, 0, 4}, {0, 5, 3, 4}, {3, 0, 5, 4}};
			const int S = InBar(K);
			const int64_t B = Bar(K);
			const int Root = Info.RootMidi;
			const Scale& M = Info.Mode;
			const int Deg = ChordDegree(K, Progs, 3, 4);
			const float Vowel = static_cast<float>((SectionHash(K) >> 13) % 5) / 4.0f;
			if (S == 0 && PositiveMod64(B, 4) == 0)
			{
				const int Voicing[4] = {Deg - 7, Deg, Deg + 2, Deg + 4};
				for (int V = 0; V < 4; ++V)
				{
					Out.push_back(Make(Instrument::Choir, K, Hz(M.Note(Root + 12, Voicing[V])), 0.3f, -0.5f + 0.33f * static_cast<float>(V),
						64.0, 2.8f, 4.0f, Vowel));
				}
			}
			if (S == 0 && PositiveMod64(B, 8) == 0)
			{
				// Root and fifth drone: A1 = 54 Hz and E2 = 81 Hz (just 3:2) at A4 = 432.
				Out.push_back(Make(Instrument::Drone, K, Hz(Root - 12), 0.45f, -0.1f, 128.0, 8.0f, 7.0f));
				Out.push_back(Make(Instrument::Drone, K, Hz(Root - 5), 0.3f, 0.1f, 128.0, 8.0f, 7.0f));
			}
			// Overtone bells: harmonics 4..10 of the root (216, 270, 324, 378, 432, 486, 540 Hz).
			if (S % 4 == 0 && StepHash(K, 0x0B) < 0.16)
			{
				const int Harmonic = 4 + static_cast<int>(StepHash(K, 0x0C) * 7.0);
				const double F = Hz(Root - 12) * Harmonic;
				Out.push_back(Make(Instrument::Bell, K, F, 0.25f, static_cast<float>(StepHash(K, 0x0D) - 0.5), 0.0, 0.003f, 4.0f, 0.8f));
			}
		}

		StationId Id;
		StationInfo Info;
		uint64_t Seed;
		double SampleRate;
		MusicalGrid Grid;
		TuningTable Table;
		std::vector<ActiveNote> Active;
		std::vector<NoteEvent> Scratch;
		int64_t NextStep = 0;
		int64_t Pos = 0;
		Biquad WarmL, WarmR;
		Reverb Room;
		Limiter Limit;
	};

	// --- Receiver -----------------------------------------------------------------------------------

	struct RadioParams
	{
		bool bPower = true;
		/** 0..1 listener volume. */
		float Volume = 0.8f;
		/** 0..1 signal quality (planet radio conditions, caves, distance from the transmitter). */
		float Reception = 1.0f;
		/** 0..1 interference mixed under the programme. */
		float Interference = 0.0f;
		/** 0..1 re-entry plasma blackout. */
		float Blackout = 0.0f;
		/** Speaker the radio plays through (AcousticMix::RadioLowHz/HighHz/Drive). */
		float SpeakerLowHz = 80.0f;
		float SpeakerHighHz = 14000.0f;
		float SpeakerDrive = 0.1f;
		/** For a radio heard through air (a world radio): gain and low-pass from the acoustic model. */
		float PathGain = 1.0f;
		float PathLowpassHz = 20000.0f;
	};

	/**
	 * The receiver: holds all channels, tunes between them with an equal-power crossfade through a
	 * burst of static and a heterodyne whistle, degrades with reception, and plays through a
	 * band-limited speaker. Output is stereo or mono interleaved.
	 */
	class RadioReceiver
	{
	public:
		static constexpr float TuneSeconds = 0.9f;
		static constexpr int BlockFrames = 256;

		RadioReceiver(double InSampleRate, uint64_t BroadcastSeed)
			: SampleRate(InSampleRate)
		{
			for (int I = 0; I < NumStations; ++I)
			{
				Stations.emplace_back(static_cast<StationId>(I), BroadcastSeed, SampleRate);
			}
			const float Sr = static_cast<float>(SampleRate);
			VolumeSmooth.SetTime(0.03f, Sr);
			PowerSmooth.SetTime(0.04f, Sr);
			DropSmooth.SetTime(0.05f, Sr);
			StaticBandL.Set(Biquad::Type::BandPass, 2200.0f, 0.5f, Sr);
			StaticBandR = StaticBandL;
			UpdateSpeaker(true);
			BufL.resize(BlockFrames);
			BufR.resize(BlockFrames);
			OldL.resize(BlockFrames);
			OldR.resize(BlockFrames);
		}

		int GetChannel() const { return Current; }
		bool IsTuning() const { return Previous >= 0; }
		int64_t Position() const { return Pos; }
		double GetSampleRate() const { return SampleRate; }
		const Station& GetStation(int I) const { return Stations[static_cast<size_t>(I)]; }

		/** Hard jump of the broadcast clock (first start, time warp ended, save loaded). */
		void SyncTo(int64_t AbsoluteSample)
		{
			Pos = AbsoluteSample;
			Stations[static_cast<size_t>(Current)].Seek(Pos);
			Previous = -1;
			BeginTuneBurst();
		}

		void SetChannel(int Channel)
		{
			const int C = PositiveMod(Channel, NumStations);
			if (C == Current && Previous < 0)
			{
				return;
			}
			Previous = Current;
			Current = C;
			Stations[static_cast<size_t>(Current)].Seek(Pos);
			if (Stations[static_cast<size_t>(Previous)].Position() != Pos)
			{
				Stations[static_cast<size_t>(Previous)].Seek(Pos);
			}
			TuneProgress = 0.0f;
		}

		void SetParams(const RadioParams& P)
		{
			if (P.bPower && !Params.bPower)
			{
				BeginTuneBurst();
				Stations[static_cast<size_t>(Current)].Seek(Pos);
			}
			Params = P;
			UpdateSpeaker(false);
		}

		const RadioParams& GetParams() const { return Params; }

		/** Interleaved output, NumChannels 1 or 2. Advances the broadcast clock by Frames. */
		void Render(float* Out, int Frames, int NumChannels)
		{
			int Done = 0;
			while (Done < Frames)
			{
				const int N = std::min(BlockFrames, Frames - Done);
				RenderBlock(Out + static_cast<size_t>(Done) * static_cast<size_t>(NumChannels), N, NumChannels);
				Done += N;
			}
		}

	private:
		void BeginTuneBurst() { BurstRemaining = 0.35f; }

		void UpdateSpeaker(bool bForce)
		{
			const float Sr = static_cast<float>(SampleRate);
			auto Changed = [](float A, float B) { return std::fabs(A - B) > 0.02f * std::max(std::fabs(B), 1.0f); };
			if (bForce || Changed(Params.SpeakerLowHz, AppliedLow) || Changed(Params.SpeakerHighHz, AppliedHigh) || Changed(Params.PathLowpassHz, AppliedPath))
			{
				SpkHpL.Set(Biquad::Type::HighPass, Params.SpeakerLowHz, 0.707f, Sr);
				SpkLpL.Set(Biquad::Type::LowPass, Params.SpeakerHighHz, 0.707f, Sr);
				PathLpL.Set(Biquad::Type::LowPass, Params.PathLowpassHz, 0.707f, Sr);
				// Copy coefficients, keep each channel's state.
				CopyCoefs(SpkHpL, SpkHpR);
				CopyCoefs(SpkLpL, SpkLpR);
				CopyCoefs(PathLpL, PathLpR);
				AppliedLow = Params.SpeakerLowHz;
				AppliedHigh = Params.SpeakerHighHz;
				AppliedPath = Params.PathLowpassHz;
			}
		}

		static void CopyCoefs(const Biquad& From, Biquad& To)
		{
			To.B0 = From.B0; To.B1 = From.B1; To.B2 = From.B2; To.A1 = From.A1; To.A2 = From.A2;
		}

		void RenderBlock(float* Out, int Frames, int NumChannels)
		{
			const float Sr = static_cast<float>(SampleRate);
			Station& Cur = Stations[static_cast<size_t>(Current)];
			Cur.Render(BufL.data(), BufR.data(), Frames);
			const bool bTuning = Previous >= 0;
			if (bTuning)
			{
				Stations[static_cast<size_t>(Previous)].Render(OldL.data(), OldR.data(), Frames);
			}

			const float StaticBase = Clamp01(Params.Interference + (1.0f - Params.Reception) * 0.7f + Params.Blackout);
			const float ProgrammeBase = 1.0f - 0.92f * std::max(Params.Blackout, (1.0f - Params.Reception) * (1.0f - Params.Reception));
			const float Drive = 1.0f + 3.0f * Params.SpeakerDrive;
			const float DriveNorm = 1.0f / (1.0f + Params.SpeakerDrive);
			const float Target = Params.bPower ? Params.Volume * Params.PathGain : 0.0f;

			for (int I = 0; I < Frames; ++I)
			{
				const int64_t N = Pos + I;
				float L = BufL[static_cast<size_t>(I)];
				float R = BufR[static_cast<size_t>(I)];
				float Burst = 0.0f;
				float Whistle = 0.0f;
				if (bTuning)
				{
					const CrossfadeGains G = EqualPowerCrossfade(TuneProgress);
					L = G.In * L + G.Out * OldL[static_cast<size_t>(I)];
					R = G.In * R + G.Out * OldR[static_cast<size_t>(I)];
					Burst = std::sin(PiF * TuneProgress) * 0.55f;
					// Heterodyne whistle sweeping down as the carrier is found.
					const float WhistleHz = 2600.0f - 1900.0f * TuneProgress;
					WhistlePhase += static_cast<double>(WhistleHz) / SampleRate;
					Whistle = SinTurns(WhistlePhase) * 0.05f * std::sin(PiF * TuneProgress);
					TuneProgress += 1.0f / (TuneSeconds * Sr);
					if (TuneProgress >= 1.0f)
					{
						Previous = -1;
						TuneProgress = 1.0f;
					}
				}
				if (BurstRemaining > 0.0f)
				{
					Burst = std::max(Burst, 0.5f * BurstRemaining / 0.35f);
					BurstRemaining -= 1.0f / Sr;
				}

				// Fading: below 60 % reception the signal drops out in 200 ms windows.
				float Drop = 1.0f;
				if (Params.Reception < 0.6f)
				{
					const int64_t Window = N / static_cast<int64_t>(0.2 * SampleRate);
					const float P = (0.6f - Params.Reception) * 1.5f;
					Drop = HashUnit(0xFADEull, static_cast<uint64_t>(Window)) < P ? 0.08f : 1.0f;
				}
				const float Programme = ProgrammeBase * DropSmooth.Process(Drop);

				const float WhiteL = HashNoise(0x57A71Cull, N);
				const float WhiteR = HashNoise(0x57A71Dull, N);
				const float StaticAmt = std::min(1.0f, StaticBase + Burst);
				const float SL = (StaticBandL.Process(WhiteL) * 0.8f + WhiteL * 0.05f) * StaticAmt * 0.6f + Whistle;
				const float SR = (StaticBandR.Process(WhiteR) * 0.8f + WhiteR * 0.05f) * StaticAmt * 0.6f + Whistle;

				L = L * Programme + SL;
				R = R * Programme + SR;

				// Speaker: band-limit, gentle drive.
				L = SoftClip(SpkLpL.Process(SpkHpL.Process(L)) * Drive) * DriveNorm;
				R = SoftClip(SpkLpR.Process(SpkHpR.Process(R)) * Drive) * DriveNorm;
				// Air path (world radios only) and volume.
				L = PathLpL.Process(L);
				R = PathLpR.Process(R);
				const float Gain = VolumeSmooth.Process(Target) * PowerSmooth.Process(Params.bPower ? 1.0f : 0.0f);
				L *= Gain;
				R *= Gain;

				if (NumChannels == 1)
				{
					Out[I] = 0.5f * (L + R);
				}
				else
				{
					Out[static_cast<size_t>(I) * static_cast<size_t>(NumChannels)] = L;
					Out[static_cast<size_t>(I) * static_cast<size_t>(NumChannels) + 1] = R;
					for (int C = 2; C < NumChannels; ++C)
					{
						Out[static_cast<size_t>(I) * static_cast<size_t>(NumChannels) + static_cast<size_t>(C)] = 0.0f;
					}
				}
			}
			Pos += Frames;
		}

		double SampleRate;
		std::vector<Station> Stations;
		int Current = 0;
		int Previous = -1;
		float TuneProgress = 1.0f;
		float BurstRemaining = 0.0f;
		double WhistlePhase = 0.0;
		int64_t Pos = 0;
		RadioParams Params;
		float AppliedLow = 0.0f, AppliedHigh = 0.0f, AppliedPath = 0.0f;
		OnePole VolumeSmooth, PowerSmooth, DropSmooth;
		Biquad StaticBandL, StaticBandR;
		Biquad SpkHpL, SpkHpR, SpkLpL, SpkLpR, PathLpL, PathLpR;
		std::vector<float> BufL, BufR, OldL, OldR;
	};
} // namespace AV::Audio
