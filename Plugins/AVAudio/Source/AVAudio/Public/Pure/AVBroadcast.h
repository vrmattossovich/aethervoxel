// Copyright AetherVoxel. All rights reserved.
//
// AVBroadcast.h — radio time. Every channel is a broadcast: what plays is a pure function of
// universal time, so two players (or one player who leaves and comes back) tuned to the same
// channel at the same moment hear the same note. No per-listener playback state exists.
//
//   * Universal time -> absolute sample index at the output rate (int64, exact for ~6 million years
//     at 48 kHz).
//   * Musical grid: sixteenth-note steps at the channel tempo; bars, chord changes and 8-bar
//     sections derive from the step index.
//   * Playlists of recorded tracks (for channels built from imported, 432-retuned music): which
//     track and offset is on air at a given time.

#pragma once

#include "Pure/AVTuning.h"

#include <cmath>
#include <cstdint>
#include <vector>

namespace AV::Audio
{
	inline int64_t FloorDiv64(int64_t A, int64_t B)
	{
		const int64_t Q = A / B;
		return (A % B != 0 && ((A < 0) != (B < 0))) ? Q - 1 : Q;
	}

	inline int64_t PositiveMod64(int64_t A, int64_t B)
	{
		const int64_t M = A % B;
		return M < 0 ? M + B : M;
	}

	/** Absolute sample index of a universal time at SampleRate. */
	inline int64_t SampleAt(double UniversalTime, double SampleRate)
	{
		return static_cast<int64_t>(std::floor(UniversalTime * SampleRate));
	}

	/** The sixteenth-note grid of a channel. */
	struct MusicalGrid
	{
		double Bpm = 60.0;
		double SampleRate = 48000.0;
		int StepsPerBar = 16;

		double StepSamples() const { return SampleRate * 60.0 / (Bpm * 4.0); }
		double StepSeconds() const { return 60.0 / (Bpm * 4.0); }

		/** First sample of step K (exact, monotonic). */
		int64_t StepStart(int64_t K) const
		{
			return static_cast<int64_t>(std::floor(static_cast<double>(K) * StepSamples()));
		}

		/** Step containing absolute sample N. */
		int64_t StepAt(int64_t N) const
		{
			int64_t K = static_cast<int64_t>(std::floor(static_cast<double>(N) / StepSamples()));
			// Guard the floor against rounding at exact boundaries.
			while (StepStart(K + 1) <= N) ++K;
			while (StepStart(K) > N) --K;
			return K;
		}

		int64_t BarOf(int64_t Step) const { return FloorDiv64(Step, StepsPerBar); }
		int StepInBar(int64_t Step) const { return static_cast<int>(PositiveMod64(Step, StepsPerBar)); }
	};

	/** A position inside a looping playlist. */
	struct PlaylistCursor
	{
		int Track = 0;
		double OffsetSeconds = 0.0;
	};

	/**
	 * Which track of a looping playlist is on air at UniversalTime. Durations are the lengths as
	 * played (after any 440 -> 432 retune, see RetunedDuration). Epoch shifts each channel's loop.
	 */
	inline PlaylistCursor PlaylistAt(const std::vector<double>& Durations, double UniversalTime, double Epoch = 0.0)
	{
		PlaylistCursor C;
		double Total = 0.0;
		for (double D : Durations)
		{
			Total += D > 0.0 ? D : 0.0;
		}
		if (Total <= 0.0)
		{
			return C;
		}
		double T = std::fmod(UniversalTime - Epoch, Total);
		if (T < 0.0)
		{
			T += Total;
		}
		for (size_t I = 0; I < Durations.size(); ++I)
		{
			const double D = Durations[I] > 0.0 ? Durations[I] : 0.0;
			if (T < D || I + 1 == Durations.size())
			{
				C.Track = static_cast<int>(I);
				C.OffsetSeconds = T < D ? T : D;
				return C;
			}
			T -= D;
		}
		return C;
	}

	/** Played length of a recording retuned from A440 to A432 by resampling (it gets longer). */
	inline double RetunedDuration(double OriginalSeconds)
	{
		return OriginalSeconds / RetuneRatio440To432;
	}
} // namespace AV::Audio
