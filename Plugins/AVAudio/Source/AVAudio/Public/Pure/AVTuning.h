// Copyright AetherVoxel. All rights reserved.
//
// AVTuning.h — the radio's pitch system: an A4 = 432 Hz tuning table, temperaments, scales and
// the 440 -> 432 Hz retune ratio for imported recordings.
//
// Every pitch the radio plays goes through TuningTable::NoteHz, so "tuned to 432 Hz" is a single
// testable fact rather than a property of individual assets:
//   * Equal temperament:  f(n) = Ref * 2^((n - 69) / 12),  Ref = 432 Hz (A4, MIDI 69).
//   * Just intonation:    the key's tonic is taken from the equal-tempered table, every other
//                         degree is an exact 5-limit ratio of that tonic (pure thirds and fifths,
//                         the "beatless" chords the ambient channels use for their pads).
//   * Retuning a 440 Hz recording to 432 Hz is a resample by 432/440 = 0.98182 (-31.77 cents).
//
// Pure C++17, no Unreal types: built by CI (Plugins/AVAudio/Tests) and by the engine.

#pragma once

#include <cmath>
#include <cstdint>

namespace AV::Audio
{
	constexpr double A4Hz432 = 432.0;
	constexpr double A4Hz440 = 440.0;
	constexpr int A4Midi = 69;

	/** Resample ratio that moves an A440 recording to A432 (pitch and tempo both scale). */
	constexpr double RetuneRatio440To432 = A4Hz432 / A4Hz440;

	/** Interval from F1 to F2 in cents (positive when F2 is higher). */
	inline double CentsBetween(double F1, double F2)
	{
		return 1200.0 * std::log2(F2 / F1);
	}

	/** Frequency ratio for an interval in cents. */
	inline double RatioFromCents(double Cents)
	{
		return std::exp2(Cents / 1200.0);
	}

	enum class Temperament : uint8_t
	{
		Equal,
		/** 5-limit just intonation relative to the table's tonic. */
		Just,
	};

	/** 5-limit just ratios for the 12 semitones above a tonic. */
	constexpr double JustRatios[12] = {
		1.0, 16.0 / 15.0, 9.0 / 8.0, 6.0 / 5.0, 5.0 / 4.0, 4.0 / 3.0,
		45.0 / 32.0, 3.0 / 2.0, 8.0 / 5.0, 5.0 / 3.0, 9.0 / 5.0, 15.0 / 8.0,
	};

	inline int FloorDiv(int A, int B)
	{
		const int Q = A / B;
		return (A % B != 0 && ((A < 0) != (B < 0))) ? Q - 1 : Q;
	}

	inline int PositiveMod(int A, int B)
	{
		const int M = A % B;
		return M < 0 ? M + B : M;
	}

	struct TuningTable
	{
		/** Frequency of ReferenceMidi (A4 by default). */
		double ReferenceHz = A4Hz432;
		int ReferenceMidi = A4Midi;
		Temperament Mode = Temperament::Equal;
		/** Pitch class of the just-intonation tonic (0 = C ... 9 = A). Ignored in equal temperament. */
		int TonicPitchClass = 9;

		/** Equal-tempered frequency of a (possibly fractional) MIDI note. */
		double EqualHz(double Midi) const
		{
			return ReferenceHz * std::exp2((Midi - static_cast<double>(ReferenceMidi)) / 12.0);
		}

		/** Frequency of a MIDI note under this table's temperament. */
		double NoteHz(int Midi) const
		{
			if (Mode == Temperament::Equal)
			{
				return EqualHz(static_cast<double>(Midi));
			}
			// Nearest tonic at or below the note, from the equal-tempered table (so A stays at Ref
			// when the tonic is A, and every key shares the 432 Hz reference).
			const int Offset = PositiveMod(Midi - TonicPitchClass, 12);
			const int TonicMidi = Midi - Offset;
			return EqualHz(static_cast<double>(TonicMidi)) * JustRatios[Offset];
		}
	};

	/** The radio's default table: equal temperament, A4 = 432 Hz. */
	inline TuningTable Tuning432() { return TuningTable{}; }

	// --- Scales --------------------------------------------------------------------------------

	/** A scale as semitone offsets from its root, ascending within one octave. */
	struct Scale
	{
		int Steps[8] = {0, 2, 4, 5, 7, 9, 11, 0};
		int Count = 7;

		/**
		 * MIDI note of scale degree Degree (0 = root; wraps into higher/lower octaves) above Root.
		 */
		int Note(int RootMidi, int Degree) const
		{
			const int Octave = FloorDiv(Degree, Count);
			const int Index = PositiveMod(Degree, Count);
			return RootMidi + 12 * Octave + Steps[Index];
		}

		bool Contains(int PitchClassFromRoot) const
		{
			const int P = PositiveMod(PitchClassFromRoot, 12);
			for (int I = 0; I < Count; ++I)
			{
				if (Steps[I] == P)
				{
					return true;
				}
			}
			return false;
		}
	};

	constexpr Scale MajorScale{{0, 2, 4, 5, 7, 9, 11, 0}, 7};
	constexpr Scale LydianScale{{0, 2, 4, 6, 7, 9, 11, 0}, 7};
	constexpr Scale MixolydianScale{{0, 2, 4, 5, 7, 9, 10, 0}, 7};
	constexpr Scale MajorPentatonic{{0, 2, 4, 7, 9, 0, 0, 0}, 5};
	constexpr Scale DorianScale{{0, 2, 3, 5, 7, 9, 10, 0}, 7};
} // namespace AV::Audio
