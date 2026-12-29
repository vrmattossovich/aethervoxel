// Copyright AetherVoxel. All rights reserved.
//
// AVAudioTestCases.h — AVAudio's pure test cases, written once and run by two harnesses:
//   * Plugins/AVAudio/Tests (plain C++, CI job `audio`, no Unreal)
//   * the AetherVoxel.Audio.Pure automation test in the editor (Private/Tests)

#pragma once

#include "../AVAcoustics.h"
#include "../AVAmbience.h"
#include "../AVBroadcast.h"
#include "../AVDsp.h"
#include "../AVRadioSynth.h"
#include "../AVTuning.h"
#include "../AVWaterSound.h"
#include "../AVWormholeSound.h"

#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

namespace AV::AudioTests
{
	using namespace AV::Audio;

	struct Reporter
	{
		virtual ~Reporter() = default;
		virtual void Near(const char* Name, double Error, double Tolerance) = 0;
		virtual void True(const char* Name, bool bCondition) = 0;
	};

	constexpr double TestRate = 48000.0;

	// --- Helpers ------------------------------------------------------------------------------------

	/** Goertzel power of frequency F in a mono signal. */
	inline double Goertzel(const std::vector<float>& X, double F, double SampleRate)
	{
		const double W = 2.0 * PiD * F / SampleRate;
		const double Coef = 2.0 * std::cos(W);
		double S1 = 0.0, S2 = 0.0;
		for (float V : X)
		{
			const double S0 = static_cast<double>(V) + Coef * S1 - S2;
			S2 = S1;
			S1 = S0;
		}
		return S1 * S1 + S2 * S2 - Coef * S1 * S2;
	}

	inline double Rms(const std::vector<float>& X, size_t From = 0)
	{
		double S = 0.0;
		for (size_t I = From; I < X.size(); ++I) S += static_cast<double>(X[I]) * X[I];
		return X.size() > From ? std::sqrt(S / static_cast<double>(X.size() - From)) : 0.0;
	}

	inline float Peak(const std::vector<float>& X)
	{
		float P = 0.0f;
		for (float V : X) P = std::max(P, std::fabs(V));
		return P;
	}

	inline bool AllFinite(const std::vector<float>& X)
	{
		for (float V : X)
		{
			if (!std::isfinite(V)) return false;
		}
		return true;
	}

	/** X high-passed at Hz with a 4th-order Butterworth-like cascade. */
	inline std::vector<float> HighPassed(const std::vector<float>& X, double Hz, double SampleRate)
	{
		Biquad A, B;
		A.Set(Biquad::Type::HighPass, static_cast<float>(Hz), 0.5412f, static_cast<float>(SampleRate));
		B.Set(Biquad::Type::HighPass, static_cast<float>(Hz), 1.3066f, static_cast<float>(SampleRate));
		std::vector<float> Y(X.size());
		for (size_t I = 0; I < X.size(); ++I) Y[I] = B.Process(A.Process(X[I]));
		return Y;
	}

	/** Mean energy above Hz: absolute brightness. */
	inline double HighEnergy(const std::vector<float>& X, double Hz, double SampleRate)
	{
		const double R = Rms(HighPassed(X, Hz, SampleRate));
		return R * R;
	}

	/** Fraction of signal energy above Hz: relative brightness. */
	inline double HighShare(const std::vector<float>& X, double Hz, double SampleRate)
	{
		const double All = Rms(X);
		return All > 0.0 ? HighEnergy(X, Hz, SampleRate) / (All * All) : 0.0;
	}

	/** Render a station's mono mix (L+R)/2 for Seconds starting at absolute time StartSeconds. */
	inline std::vector<float> RenderStation(StationId Id, uint64_t Seed, double StartSeconds, double Seconds)
	{
		Station S(Id, Seed, TestRate);
		S.Seek(SampleAt(StartSeconds, TestRate));
		const int Frames = static_cast<int>(Seconds * TestRate);
		std::vector<float> L(static_cast<size_t>(Frames)), R(static_cast<size_t>(Frames)), M(static_cast<size_t>(Frames));
		S.Render(L.data(), R.data(), Frames);
		for (size_t I = 0; I < M.size(); ++I) M[I] = 0.5f * (L[I] + R[I]);
		return M;
	}

	template <typename TGen>
	std::vector<float> RenderMono(TGen& G, double Seconds)
	{
		std::vector<float> Out(static_cast<size_t>(Seconds * TestRate));
		const int Block = 512;
		for (size_t I = 0; I < Out.size(); I += Block)
		{
			const int N = static_cast<int>(std::min<size_t>(Block, Out.size() - I));
			G.Render(Out.data() + I, N, 1);
		}
		return Out;
	}

	// --- Tuning --------------------------------------------------------------------------------------

	inline void TuningTable432(Reporter& R)
	{
		const TuningTable T = Tuning432();
		R.Near("A4 = 432 Hz", std::fabs(T.NoteHz(69) - 432.0), 1e-12);
		R.Near("A3 = 216 Hz", std::fabs(T.NoteHz(57) - 216.0), 1e-12);
		R.Near("A5 = 864 Hz", std::fabs(T.NoteHz(81) - 864.0), 1e-12);
		R.Near("A1 = 54 Hz", std::fabs(T.NoteHz(33) - 54.0), 1e-12);
		R.Near("C4 = 256.87 Hz (equal temperament at A432)", std::fabs(T.NoteHz(60) - 256.8687), 1e-3);
		bool bOctaves = true, bSemis = true;
		for (int N = 0; N < 116; ++N)
		{
			bOctaves &= std::fabs(T.NoteHz(N + 12) / T.NoteHz(N) - 2.0) < 1e-12;
			bSemis &= std::fabs(CentsBetween(T.NoteHz(N), T.NoteHz(N + 1)) - 100.0) < 1e-9;
		}
		R.True("every octave doubles exactly", bOctaves);
		R.True("every semitone is 100 cents", bSemis);
		R.Near("440 -> 432 retune is -31.77 cents", std::fabs(CentsBetween(440.0, 440.0 * RetuneRatio440To432) + 31.7667), 1e-3);
		R.Near("retune maps 440 to 432", std::fabs(440.0 * RetuneRatio440To432 - 432.0), 1e-12);
	}

	inline void JustIntonation(Reporter& R)
	{
		TuningTable T;
		T.Mode = Temperament::Just;
		T.TonicPitchClass = 9; // A
		R.Near("just: tonic A4 stays 432", std::fabs(T.NoteHz(69) - 432.0), 1e-12);
		R.Near("just: E5 is a pure fifth (648 Hz)", std::fabs(T.NoteHz(76) - 648.0), 1e-9);
		R.Near("just: C#5 is a pure major third (540 Hz)", std::fabs(T.NoteHz(73) - 540.0), 1e-9);
		R.Near("just: D5 is a pure fourth (576 Hz)", std::fabs(T.NoteHz(74) - 576.0), 1e-9);
		R.Near("just: A2 = 108 Hz", std::fabs(T.NoteHz(45) - 108.0), 1e-9);
		bool bClose = true;
		for (int N = 21; N < 108; ++N)
		{
			bClose &= std::fabs(CentsBetween(T.EqualHz(N), T.NoteHz(N))) < 18.0;
		}
		R.True("just: every note within 18 cents of equal temperament", bClose);
	}

	inline void Scales(Reporter& R)
	{
		R.True("major degree 0 = root", MajorScale.Note(60, 0) == 60);
		R.True("major degree 4 = fifth", MajorScale.Note(60, 4) == 67);
		R.True("major degree 7 = octave", MajorScale.Note(60, 7) == 72);
		R.True("major degree -1 = leading tone below", MajorScale.Note(60, -1) == 59);
		R.True("major degree -7 = octave below", MajorScale.Note(60, -7) == 48);
		R.True("lydian has the raised fourth", LydianScale.Note(60, 3) == 66);
		R.True("pentatonic wraps after 5", MajorPentatonic.Note(60, 5) == 72);
		R.True("pentatonic excludes the fourth", !MajorPentatonic.Contains(5) && MajorPentatonic.Contains(7));
	}

	// --- Broadcast -----------------------------------------------------------------------------------

	inline void BroadcastGrid(Reporter& R)
	{
		MusicalGrid G;
		G.Bpm = 72.0;
		G.SampleRate = TestRate;
		bool bMonotonic = true, bInverse = true;
		for (int64_t K = -50; K < 5000; ++K)
		{
			bMonotonic &= G.StepStart(K + 1) > G.StepStart(K);
			bInverse &= G.StepAt(G.StepStart(K)) == K && G.StepAt(G.StepStart(K + 1) - 1) == K;
		}
		R.True("grid: step starts increase", bMonotonic);
		R.True("grid: StepAt inverts StepStart at both edges", bInverse);
		R.True("grid: bar of step -1 is -1", G.BarOf(-1) == -1 && G.StepInBar(-1) == 15);
		R.True("grid: sample index of universal time", SampleAt(1.5, TestRate) == 72000);

		const std::vector<double> D = {10.0, 20.0, 5.0};
		const PlaylistCursor A = PlaylistAt(D, 12.0);
		R.True("playlist: 12 s is track 1 at 2 s", A.Track == 1 && std::fabs(A.OffsetSeconds - 2.0) < 1e-9);
		const PlaylistCursor B = PlaylistAt(D, 35.0 * 3 + 31.0);
		R.True("playlist: loops (track 2 at 1 s)", B.Track == 2 && std::fabs(B.OffsetSeconds - 1.0) < 1e-9);
		const PlaylistCursor C = PlaylistAt(D, -1.0);
		R.True("playlist: negative time wraps to the end", C.Track == 2 && std::fabs(C.OffsetSeconds - 4.0) < 1e-9);
		const PlaylistCursor E = PlaylistAt(D, 12.0, 2.0);
		R.True("playlist: epoch shifts the loop", E.Track == 1 && std::fabs(E.OffsetSeconds) < 1e-9);
		R.Near("retuned track is 1.85 % longer", std::fabs(RetunedDuration(180.0) - 183.3333), 1e-3);
	}

	inline void CompositionIsPure(Reporter& R)
	{
		for (int I = 0; I < NumStations; ++I)
		{
			const Station A(static_cast<StationId>(I), 42, TestRate);
			const Station B(static_cast<StationId>(I), 42, TestRate);
			const Station C(static_cast<StationId>(I), 43, TestRate);
			bool bSame = true, bAnyDiff = false;
			int Notes = 0;
			for (int64_t K = 0; K < 16 * 64; ++K)
			{
				std::vector<NoteEvent> EA, EB, EC;
				A.ComposeStep(K, EA);
				B.ComposeStep(K, EB);
				C.ComposeStep(K, EC);
				Notes += static_cast<int>(EA.size());
				bSame &= EA.size() == EB.size();
				for (size_t N = 0; bSame && N < EA.size(); ++N)
				{
					bSame &= EA[N].Start == EB[N].Start && EA[N].Hz == EB[N].Hz && EA[N].Velocity == EB[N].Velocity;
				}
				bAnyDiff |= EA.size() != EC.size() || (!EA.empty() && !EC.empty() && EA[0].Hz != EC[0].Hz);
			}
			const std::string Name = GetStationInfo(static_cast<StationId>(I)).Name;
			R.True((Name + ": same seed composes the same notes").c_str(), bSame);
			R.True((Name + ": another seed composes different music").c_str(), bAnyDiff);
			R.True((Name + ": composes music (>= 40 notes in 64 bars)").c_str(), Notes >= 40);
		}
	}

	/** Every note's pitch is on the station's A432 table (and none is on an A440 grid). */
	inline void NotesOnThe432Table(Reporter& R)
	{
		for (int I = 0; I < NumStations; ++I)
		{
			const Station S(static_cast<StationId>(I), 7, TestRate);
			const TuningTable& T = S.GetTuning();
			bool bOn432 = true;
			int Pitched = 0;
			for (int64_t K = 0; K < 16 * 32; ++K)
			{
				std::vector<NoteEvent> E;
				S.ComposeStep(K, E);
				for (const NoteEvent& N : E)
				{
					if (N.Kind == Instrument::Kick || N.Kind == Instrument::Hat)
					{
						continue;
					}
					++Pitched;
					// Overtone bells are exact harmonics of a table note; everything else is a table note.
					bool bFound = false;
					for (int M = 12; M < 120 && !bFound; ++M)
					{
						for (int H = 1; H <= 10 && !bFound; ++H)
						{
							bFound = std::fabs(N.Hz - T.NoteHz(M) * H) < 1e-6;
						}
					}
					bOn432 &= bFound;
				}
			}
			const std::string Name = GetStationInfo(static_cast<StationId>(I)).Name;
			R.True((Name + ": every pitch comes from the A432 table").c_str(), bOn432 && Pitched > 20);
		}
	}

	/** Spectral check on rendered audio: energy sits on the A432 grid, not the A440 grid. */
	inline void SpectrumOn432Grid(Reporter& R)
	{
		for (int I = 0; I < NumStations; ++I)
		{
			const std::vector<float> X = RenderStation(static_cast<StationId>(I), 11, 600.0, 12.0);
			const TuningTable T432 = Tuning432();
			TuningTable T440;
			T440.ReferenceHz = 440.0;
			double E432 = 0.0, E440 = 0.0;
			for (int M = 33; M <= 93; ++M)
			{
				E432 += Goertzel(X, T432.NoteHz(M), TestRate);
				E440 += Goertzel(X, T440.NoteHz(M), TestRate);
			}
			const std::string Name = GetStationInfo(static_cast<StationId>(I)).Name;
			R.True((Name + ": spectral energy on the A432 grid >= 4x the A440 grid (ratio " + std::to_string(E432 / std::max(E440, 1e-30)) + ")").c_str(), E432 > 4.0 * E440);
		}
	}

	inline void StationLevelsAndSafety(Reporter& R)
	{
		for (int I = 0; I < NumStations; ++I)
		{
			const std::vector<float> X = RenderStation(static_cast<StationId>(I), 5, 3600.0, 20.0);
			const double Db = 20.0 * std::log10(std::max(Rms(X, static_cast<size_t>(TestRate * 2)), 1e-12));
			const std::string Name = GetStationInfo(static_cast<StationId>(I)).Name;
			R.True((Name + ": finite output").c_str(), AllFinite(X));
			R.True((Name + ": peak <= 1").c_str(), Peak(X) <= 1.0f);
			R.True((Name + ": loudness -30..-10 dBFS RMS (" + std::to_string(Db) + ")").c_str(), Db > -30.0 && Db < -10.0);
		}
	}

	/**
	 * Broadcast sync: a receiver that tunes in 3 s later converges to the same signal as one that
	 * has been listening (only the bus state differs and it decays within seconds).
	 */
	inline void BroadcastSync(Reporter& R)
	{
		for (int I = 0; I < NumStations; ++I)
		{
			const StationId Id = static_cast<StationId>(I);
			Station Early(Id, 99, TestRate), Late(Id, 99, TestRate);
			const int64_t T0 = SampleAt(1000.0, TestRate);
			const int64_t T1 = SampleAt(1003.0, TestRate);
			Early.Seek(T0);
			Late.Seek(T1);
			std::vector<float> Skip(static_cast<size_t>(T1 - T0)), SkipR(Skip.size());
			Early.Render(Skip.data(), SkipR.data(), static_cast<int>(Skip.size()));
			const int Frames = static_cast<int>(10.0 * TestRate);
			std::vector<float> AL(static_cast<size_t>(Frames)), AR(AL.size()), BL(AL.size()), BR(AL.size());
			Early.Render(AL.data(), AR.data(), Frames);
			Late.Render(BL.data(), BR.data(), Frames);
			double MaxErr = 0.0;
			for (size_t S = static_cast<size_t>(8.0 * TestRate); S < AL.size(); ++S)
			{
				MaxErr = std::max(MaxErr, static_cast<double>(std::fabs(AL[S] - BL[S])));
			}
			const std::string Name = std::string(GetStationInfo(Id).Name) + ": late tune-in matches the broadcast after 8 s";
			R.Near(Name.c_str(), MaxErr, 1e-3);
		}
		// Two identical receivers are bit-identical.
		RadioReceiver A(TestRate, 1234), B(TestRate, 1234);
		A.SyncTo(SampleAt(50.0, TestRate));
		B.SyncTo(SampleAt(50.0, TestRate));
		std::vector<float> OA(48000 * 2), OB(48000 * 2);
		A.Render(OA.data(), 48000, 2);
		B.Render(OB.data(), 48000, 2);
		R.True("receivers: same clock, same output (bit-identical)", OA == OB);
	}

	// --- Receiver -----------------------------------------------------------------------------------

	inline void EqualPower(Reporter& R)
	{
		double Worst = 0.0;
		for (int I = 0; I <= 20; ++I)
		{
			const CrossfadeGains G = EqualPowerCrossfade(static_cast<float>(I) / 20.0f);
			Worst = std::max(Worst, std::fabs(static_cast<double>(G.Out * G.Out + G.In * G.In) - 1.0));
		}
		R.Near("crossfade: Out^2 + In^2 = 1", Worst, 1e-6);
		const CrossfadeGains G0 = EqualPowerCrossfade(0.0f), G1 = EqualPowerCrossfade(1.0f);
		R.True("crossfade: endpoints", std::fabs(G0.Out - 1.0f) < 1e-6f && std::fabs(G1.In - 1.0f) < 1e-6f && std::fabs(G1.Out) < 1e-6f);
	}

	inline void ReceiverTuning(Reporter& R)
	{
		RadioReceiver Rx(TestRate, 77);
		Rx.SyncTo(SampleAt(200.0, TestRate));
		std::vector<float> Buf(static_cast<size_t>(TestRate) * 2);
		Rx.Render(Buf.data(), static_cast<int>(TestRate), 2);
		Rx.SetChannel(2);
		R.True("receiver: tuning starts on channel change", Rx.IsTuning() && Rx.GetChannel() == 2);
		std::vector<float> Tune(static_cast<size_t>(TestRate) * 2);
		Rx.Render(Tune.data(), static_cast<int>(TestRate), 2);
		R.True("receiver: tuning completes within 1 s", !Rx.IsTuning());
		R.True("receiver: tuning output finite and bounded", AllFinite(Tune) && Peak(Tune) < 1.2f);
		float MaxJump = 0.0f;
		for (size_t I = 2; I < Tune.size(); I += 2) MaxJump = std::max(MaxJump, std::fabs(Tune[I] - Tune[I - 2]));
		R.True("receiver: no clicks while tuning (max step < 0.35)", MaxJump < 0.35f);
		Rx.SetChannel(-1);
		R.True("receiver: channel wraps (-1 -> 3)", Rx.GetChannel() == NumStations - 1);
		R.True("receiver: position advanced", Rx.Position() == SampleAt(200.0, TestRate) + 2 * static_cast<int64_t>(TestRate));
	}

	inline void ReceiverPowerAndBlackout(Reporter& R)
	{
		RadioReceiver Rx(TestRate, 3);
		Rx.SyncTo(SampleAt(400.0, TestRate));
		std::vector<float> Buf(static_cast<size_t>(TestRate)); // mono
		Rx.Render(Buf.data(), static_cast<int>(TestRate), 1);
		RadioParams P = Rx.GetParams();
		P.bPower = false;
		Rx.SetParams(P);
		Rx.Render(Buf.data(), static_cast<int>(TestRate), 1);
		std::vector<float> Tail(Buf.begin() + static_cast<long>(TestRate * 0.4), Buf.end());
		R.True("receiver: power off is silent after 0.4 s", Peak(Tail) < 1e-4f);

		// Blackout: the programme is replaced by static. Compare with a clean receiver.
		RadioReceiver Clean(TestRate, 3), Black(TestRate, 3);
		Clean.SyncTo(SampleAt(800.0, TestRate));
		Black.SyncTo(SampleAt(800.0, TestRate));
		RadioParams BP = Black.GetParams();
		BP.Blackout = 1.0f;
		Black.SetParams(BP);
		const int F = static_cast<int>(TestRate * 4);
		std::vector<float> C(static_cast<size_t>(F)), Bk(static_cast<size_t>(F));
		Clean.Render(C.data(), F, 1);
		Black.Render(Bk.data(), F, 1);
		double Dot = 0.0, NC = 0.0, NB = 0.0;
		for (size_t I = static_cast<size_t>(TestRate); I < C.size(); ++I)
		{
			Dot += static_cast<double>(C[I]) * Bk[I];
			NC += static_cast<double>(C[I]) * C[I];
			NB += static_cast<double>(Bk[I]) * Bk[I];
		}
		const double Corr = Dot / std::sqrt(std::max(NC * NB, 1e-30));
		R.True(("receiver: blackout leaves < 30 % of the programme (corr " + std::to_string(Corr) + ")").c_str(), Corr < 0.3);
		R.True("receiver: blackout is audible static, not silence", Rms(Bk) > 0.01);

		// Helmet speaker band is darker than the open-air suit speaker.
		RadioReceiver Wide(TestRate, 9), Narrow(TestRate, 9);
		Wide.SyncTo(SampleAt(30.0, TestRate));
		Narrow.SyncTo(SampleAt(30.0, TestRate));
		RadioParams NP = Narrow.GetParams();
		NP.SpeakerLowHz = 300.0f;
		NP.SpeakerHighHz = 1800.0f;
		Narrow.SetParams(NP);
		std::vector<float> W(static_cast<size_t>(TestRate * 3)), Nw(W.size());
		Wide.Render(W.data(), static_cast<int>(W.size()), 1);
		Narrow.Render(Nw.data(), static_cast<int>(Nw.size()), 1);
		R.True("receiver: a narrow speaker band removes high frequencies", HighEnergy(Nw, 4000.0, TestRate) < 0.5 * HighEnergy(W, 4000.0, TestRate));
	}

	// --- Acoustics ----------------------------------------------------------------------------------

	inline AirState Mars()
	{
		AirState A;
		A.Density = 0.020;
		A.Pressure = 610.0;
		A.TemperatureK = 210.0;
		A.HeatCapacityRatio = 1.29;
		return A;
	}

	inline AirState Vacuum()
	{
		AirState A;
		A.Density = 0.0;
		A.Pressure = 0.0;
		return A;
	}

	inline void SpeedAndDoppler(Reporter& R)
	{
		const AirState Earth;
		R.Near("speed of sound, Earth sea level = 340.3 m/s", std::fabs(SpeedOfSound(Earth) - 340.29), 0.1);
		R.Near("speed of sound, Mars-like = sqrt(gamma P / rho)", std::fabs(SpeedOfSound(Mars()) - std::sqrt(1.29 * 610.0 / 0.02)), 1e-9);
		R.True("speed of sound, vacuum = 0", SpeedOfSound(Vacuum()) == 0.0);

		const double C = 340.0;
		const DVec3 O{0, 0, 0}, L{100, 0, 0}, Z{0, 0, 0};
		R.Near("doppler: source approaching at c/10 -> 1/(1-0.1)", std::fabs(DopplerRatio(O, {34, 0, 0}, L, Z, C) - 1.0 / 0.9), 1e-12);
		R.Near("doppler: source receding at c/10 -> 1/(1+0.1)", std::fabs(DopplerRatio(O, {-34, 0, 0}, L, Z, C) - 1.0 / 1.1), 1e-12);
		R.Near("doppler: listener approaching at c/10 -> 1.1", std::fabs(DopplerRatio(O, Z, L, {-34, 0, 0}, C) - 1.1), 1e-12);
		R.Near("doppler: crossing motion -> 1", std::fabs(DopplerRatio(O, {0, 50, 0}, L, Z, C) - 1.0), 1e-12);
		R.Near("doppler: moving together -> 1", std::fabs(DopplerRatio(O, {30, 0, 0}, L, {30, 0, 0}, C) - 1.0), 1e-12);
		const double Super = DopplerRatio(O, {500, 0, 0}, L, Z, C, 4.0);
		R.True("doppler: supersonic approach clamps to MaxRatio", std::isfinite(Super) && Super <= 4.0 + 1e-12);
		R.True("doppler: vacuum -> 1", DopplerRatio(O, {100, 0, 0}, L, Z, 0.0) == 1.0);
		R.True("doppler: thin air shifts more for the same speed",
			DopplerRatio(O, {34, 0, 0}, L, Z, SpeedOfSound(Mars())) > DopplerRatio(O, {34, 0, 0}, L, Z, 340.0));
	}

	inline void DistanceAndAir(Reporter& R)
	{
		R.True("distance: inside ref = 1", DistanceGain(5.0, 10.0) == 1.0);
		R.Near("distance: 2x ref = -6 dB", std::fabs(DistanceGain(20.0, 10.0) - 0.5), 1e-12);
		bool bMono = true;
		for (int D = 10; D < 20000; D += 37) bMono &= DistanceGain(D + 37, 10.0) < DistanceGain(D, 10.0);
		R.True("distance: gain falls monotonically", bMono);

		const AirState Earth;
		R.True("absorption: cutoff falls with distance",
			AirAbsorptionCutoffHz(100, Earth) > AirAbsorptionCutoffHz(1000, Earth) && AirAbsorptionCutoffHz(1000, Earth) > AirAbsorptionCutoffHz(3000, Earth));
		R.True("absorption: thin air absorbs faster", AirAbsorptionCutoffHz(200, Mars()) < AirAbsorptionCutoffHz(200, Earth));
		R.True("absorption: floor 120 Hz", AirAbsorptionCutoffHz(1e7, Earth) >= 120.0);
		R.Near("thin air: Earth = 1", std::fabs(ThinAirGain(Earth) - 1.0), 2e-3);
		const double MarsDb = 20.0 * std::log10(ThinAirGain(Mars()));
		R.True(("thin air: Mars-like about 20 dB quieter (" + std::to_string(MarsDb) + " dB)").c_str(), MarsDb < -15.0 && MarsDb > -26.0);
		R.True("thin air: vacuum silent", ThinAirGain(Vacuum()) == 0.0);
	}

	inline void AcousticSpaces(Reporter& R)
	{
		ListenerInput Open;
		ListenerInput Sealed;
		Sealed.Where = Space::Cockpit;
		Sealed.CabinSeal01 = 1.0;
		ListenerInput Canopy = Sealed;
		Canopy.CabinSeal01 = 0.0;
		ListenerInput Helmet;
		Helmet.Where = Space::Helmet;
		Helmet.Outside = Vacuum();

		const AcousticMix MO = ComputeAcousticMix(Open), MS = ComputeAcousticMix(Sealed), MC = ComputeAcousticMix(Canopy), MH = ComputeAcousticMix(Helmet);
		R.True("open air: full external sound", std::fabs(MO.ExternalGain - 1.0f) < 0.01f && MO.ExternalLowpassHz >= 19999.0f);
		R.True("sealed cockpit: outside muffled (>= 12 dB, < 1 kHz)", MS.ExternalGain < 0.25f && MS.ExternalLowpassHz < 1000.0f);
		R.True("open canopy: outside heard", MC.ExternalGain > 0.9f && MC.ExternalLowpassHz > 15000.0f);
		R.True("cockpit: cabin bed on", MS.InteriorGain == 1.0f && MO.InteriorGain == 0.0f);
		R.True("vacuum helmet: no outside sound at all", MH.ExternalGain == 0.0f && MH.SpeedOfSound == 0.0f);
		R.True("helmet: radio through a narrow comms band", MH.RadioLowHz >= 250.0f && MH.RadioHighHz <= 5000.0f);
		bool bMono = true;
		float Prev = 2.0f;
		for (int I = 0; I <= 10; ++I)
		{
			ListenerInput In = Sealed;
			In.CabinSeal01 = I / 10.0;
			const AcousticMix M = ComputeAcousticMix(In);
			bMono &= M.ExternalGain <= Prev + 1e-6f;
			Prev = M.ExternalGain;
		}
		R.True("cockpit: more seal, less outside", bMono);
		ListenerInput Hot = Sealed;
		Hot.Heating01 = 0.9;
		R.True("re-entry heating 0.9 blacks out the radio", ComputeAcousticMix(Hot).RadioBlackout >= 0.99f);
		Hot.Heating01 = 0.5;
		R.True("light heating leaves the radio clear", ComputeAcousticMix(Hot).RadioBlackout == 0.0f);
	}

	inline void Thunder(Reporter& R)
	{
		const AirState Earth;
		const ThunderPlan Near = PlanThunder(400.0, 1.0, true, Earth);
		const ThunderPlan Far = PlanThunder(6000.0, 1.0, true, Earth);
		R.Near("thunder: 3 km arrives after 8.8 s", std::fabs(PlanThunder(3000.0, 1.0, true, Earth).DelaySeconds - 3000.0 / 340.29), 0.01);
		R.True("thunder: far is quieter, darker and longer", Far.Gain < Near.Gain && Far.LowpassHz < Near.LowpassHz && Far.DurationSeconds > Near.DurationSeconds);
		R.True("thunder: only close ground strikes crack", Near.Crack > 0.5f && Far.Crack == 0.0f && PlanThunder(400.0, 1.0, false, Earth).Crack == 0.0f);
		R.True("thunder: none in vacuum", PlanThunder(500.0, 1.0, true, Vacuum()).DelaySeconds < 0.0);
		R.True("thunder: slower sound on a Mars-like world arrives later",
			PlanThunder(2000.0, 1.0, true, Mars()).DelaySeconds > PlanThunder(2000.0, 1.0, true, Earth).DelaySeconds);
		{
			const ThunderPlan Weak = PlanQuakeRumble(0.2, 6.0);
			const ThunderPlan Strong = PlanQuakeRumble(0.9, 30.0);
			R.True("quake rumble: none when not felt", PlanQuakeRumble(0.01, 10.0).DelaySeconds < 0.0);
			R.True("quake rumble: through the ground, no air delay, low", Weak.DelaySeconds == 0.0 && Strong.LowpassHz < 300.0f && Strong.Crack == 0.0f);
			R.True("quake rumble: stronger is louder and brighter", Strong.Gain > Weak.Gain && Strong.LowpassHz > Weak.LowpassHz);
			R.True("quake rumble: length bounded", Strong.DurationSeconds <= 14.0f && Weak.DurationSeconds >= 3.0f);
		}

		ThunderVoice V(TestRate);
		ThunderParams P;
		P.DurationSeconds = Near.DurationSeconds;
		P.Gain = Near.Gain;
		P.LowpassHz = Near.LowpassHz;
		P.Crack = Near.Crack;
		P.Seed = 17;
		V.Trigger(P);
		const std::vector<float> X = RenderMono(V, P.DurationSeconds + 2.0);
		R.True("thunder voice: finishes after its rumble", V.IsFinished());
		R.True("thunder voice: audible, bounded, finite", Rms(X) > 1e-3 && Peak(X) < 1.5f && AllFinite(X));
	}

	inline void EngineAndAirflow(Reporter& R)
	{
		EngineSpool S;
		for (int I = 0; I < 1200; ++I) S.Step(true, 0.0, 1.0 / 60.0);
		R.Near("spool: idles at Idle01 with throttle closed", std::fabs(S.Rpm01 - S.Idle01), 0.02);
		const double Before = S.Rpm01;
		S.Step(true, 1.0, S.SpoolUpSeconds);
		R.Near("spool: 63 % of the way after one time constant", std::fabs((S.Rpm01 - Before) / (1.0 - Before) - (1.0 - std::exp(-1.0))), 1e-9);
		for (int I = 0; I < 600; ++I) S.Step(false, 1.0, 1.0 / 60.0);
		R.True("spool: winds down when stopped", S.Rpm01 < 0.1);

		R.True("airflow: silent at rest", AirflowLoudness(1.225, 0.0) == 0.0);
		R.True("airflow: louder with speed", AirflowLoudness(1.225, 120.0) > AirflowLoudness(1.225, 40.0));
		R.True("airflow: none in vacuum", AirflowLoudness(0.0, 3000.0) == 0.0);

		EngineVoice Idle(TestRate), Full(TestRate);
		EngineParams PIdle;
		PIdle.Rpm01 = 0.3f;
		PIdle.Throttle01 = 0.0f;
		EngineParams PF;
		PF.Rpm01 = 1.0f;
		PF.Throttle01 = 1.0f;
		Idle.SetParams(PIdle);
		Full.SetParams(PF);
		const std::vector<float> XI = RenderMono(Idle, 1.5), XF = RenderMono(Full, 1.5);
		R.True("engine: full power louder than idle", Rms(XF, 24000) > 2.0 * Rms(XI, 24000));
		R.True("engine: finite and bounded", AllFinite(XF) && Peak(XF) < 1.5f);
		const double F0 = EngineVoice::FundamentalHz(1.0, 1.0);
		R.True("engine: blade-pass fundamental present", Goertzel(XF, F0, TestRate) > 20.0 * Goertzel(XF, F0 * 1.37, TestRate));
		R.Near("engine: Doppler scales the fundamental", std::fabs(EngineVoice::FundamentalHz(1.0, 1.1) / F0 - 1.1), 1e-12);

		EngineVoice Inside(TestRate);
		EngineParams PIn = PF;
		PIn.bInterior = true;
		Inside.SetParams(PIn);
		const std::vector<float> XIn = RenderMono(Inside, 1.5);
		R.True("engine: cabin hears a darker engine", HighShare(XIn, 2000.0, TestRate) < HighShare(XF, 2000.0, TestRate));
	}

	inline void WeatherBedResponds(Reporter& R)
	{
		auto Render = [](const WeatherBedParams& P) {
			WeatherBed B(TestRate, 4);
			B.SetParams(P);
			std::vector<float> X = RenderMono(B, 3.0);
			return std::vector<float>(X.begin() + 48000, X.end());
		};
		WeatherBedParams Calm;
		WeatherBedParams Light;
		Light.Precipitation = 0.25f;
		WeatherBedParams Heavy;
		Heavy.Precipitation = 1.0f;
		WeatherBedParams Canopy = Heavy;
		Canopy.bCanopy = true;
		Canopy.ExternalGain = 0.2f;
		Canopy.ExternalLowpassHz = 700.0f;
		WeatherBedParams Gale;
		Gale.WindMs = 30.0f;
		Gale.Gustiness = 0.8f;
		WeatherBedParams Breeze;
		Breeze.WindMs = 5.0f;
		WeatherBedParams VacuumStorm = Heavy;
		VacuumStorm.WindMs = 30.0f;
		VacuumStorm.ExternalGain = 0.0f;

		const std::vector<float> XC = Render(Calm), XL = Render(Light), XH = Render(Heavy), XCa = Render(Canopy), XG = Render(Gale), XB = Render(Breeze), XV = Render(VacuumStorm);
		R.True("weather: calm is silent", Rms(XC) < 1e-4);
		R.True("weather: heavy rain louder than light rain", Rms(XH) > 1.5 * Rms(XL));
		R.True("weather: gale louder than a breeze", Rms(XG) > 3.0 * Rms(XB));
		R.True("weather: under a sealed canopy the rain is darker", HighShare(XCa, 2000.0, TestRate) < HighShare(XH, 2000.0, TestRate));
		R.True("weather: no air path, no weather sound", Rms(XV) < 1e-4);
		R.True("weather: bounded and finite", AllFinite(XG) && Peak(XG) < 1.5f && AllFinite(XH) && Peak(XH) < 1.5f);
	}

	inline void ChimeIsTuned(Reporter& R)
	{
		ChimeVoice C(TestRate);
		C.Trigger(1.0f);
		const std::vector<float> X = RenderMono(C, 1.4);
		R.True("chime: finishes", C.IsFinished());
		R.True("chime: A5 = 864 Hz present, not 880 Hz", Goertzel(X, 864.0, TestRate) > 10.0 * Goertzel(X, 880.0, TestRate));
	}

	/** The wormhole jump's sound: silent at rest, a hum that grows with the charge, one boom per jump, a tail that dies. */
	inline void WormholeSound(Reporter& R)
	{
		auto RenderStereo = [](WormholeVoice& V, double Seconds, double& OutRms, float& OutPeak, bool& bFinite)
		{
			const int Frames = static_cast<int>(Seconds * TestRate);
			std::vector<float> Buf(static_cast<size_t>(Frames) * 2u);
			V.Render(Buf.data(), Frames, 2);
			double Sum = 0.0;
			OutPeak = 0.0f;
			bFinite = true;
			for (float X : Buf)
			{
				Sum += static_cast<double>(X) * X;
				OutPeak = std::fabs(X) > OutPeak ? std::fabs(X) : OutPeak;
				bFinite = bFinite && std::isfinite(X);
			}
			OutRms = Buf.empty() ? 0.0 : std::sqrt(Sum / static_cast<double>(Buf.size() > 0u ? Buf.size() : 1u));
		};
		double Rms0 = 0.0, RmsLow = 0.0, RmsHigh = 0.0, RmsTunnel = 0.0, RmsTail = 0.0;
		float Pk = 0.0f;
		bool bFinite = true, bAllFinite = true;
		float WorstPeak = 0.0f;

		WormholeVoice Quiet(TestRate);
		RenderStereo(Quiet, 1.0, Rms0, Pk, bFinite);
		R.True("wormhole sound: silent at rest", Rms0 < 1e-5 && Pk < 1e-4f);

		WormholeVoice V(TestRate);
		WormholeSoundParams P;
		P.Glow = 0.3f; P.Swirl = 0.5f; P.Shake = 0.1f;
		V.SetParams(P);
		RenderStereo(V, 1.0, RmsLow, Pk, bFinite);
		bAllFinite &= bFinite; WorstPeak = std::max(WorstPeak, Pk);
		P.Glow = 1.0f; P.Swirl = 1.6f; P.Shake = 0.5f;
		V.SetParams(P);
		RenderStereo(V, 1.0, RmsHigh, Pk, bFinite);
		bAllFinite &= bFinite; WorstPeak = std::max(WorstPeak, Pk);
		R.True("wormhole sound: the charge hum is audible and grows with the field", RmsLow > 0.005 && RmsHigh > 1.5 * RmsLow);

		P.Glow = 0.0f; P.Tunnel = 1.0f; P.Shake = 1.0f;
		V.SetParams(P);
		RenderStereo(V, 0.5, RmsTunnel, Pk, bFinite);
		bAllFinite &= bFinite; WorstPeak = std::max(WorstPeak, Pk);
		R.True("wormhole sound: the tunnel roars", RmsTunnel > 0.02);

		// The flash: one boom on the rising edge, none while it stays high.
		P.Flash = 1.0f;
		V.SetParams(P);
		RenderStereo(V, 0.3, RmsTail, Pk, bFinite);
		bAllFinite &= bFinite; WorstPeak = std::max(WorstPeak, Pk);
		RenderStereo(V, 0.3, RmsTail, Pk, bFinite);
		R.True("wormhole sound: one boom per flash", V.GetBoomCount() == 1);
		P.Flash = 0.0f;
		V.SetParams(P);
		RenderStereo(V, 0.2, RmsTail, Pk, bFinite);
		P.Flash = 1.0f;
		V.SetParams(P);
		RenderStereo(V, 0.2, RmsTail, Pk, bFinite);
		bAllFinite &= bFinite; WorstPeak = std::max(WorstPeak, Pk);
		R.True("wormhole sound: a second jump booms again", V.GetBoomCount() == 2);

		// Everything off: the reverb tail rings, then dies away.
		V.SetParams(WormholeSoundParams());
		RenderStereo(V, 1.0, RmsTail, Pk, bFinite);
		const double RmsRing = RmsTail;
		RenderStereo(V, 8.0, RmsTail, Pk, bFinite);
		RenderStereo(V, 1.0, RmsTail, Pk, bFinite);
		bAllFinite &= bFinite;
		R.True("wormhole sound: the tail rings after the boom", RmsRing > 1e-3);
		R.True("wormhole sound: the tail dies away", RmsTail < 1e-4 && V.GetLevel() < 1e-3f);
		R.True("wormhole sound: bounded and finite throughout", bAllFinite && WorstPeak <= 1.0f);
	}

	inline void WaterSounds(Reporter& R)
	{
		// Minnaert: a 1 mm bubble at the surface rings near 3.26 kHz; deeper (higher pressure) is higher.
		R.Near("minnaert: 1 mm bubble ~3.26 kHz", std::fabs(MinnaertFrequency(1.0e-3, 101325.0, 1000.0) - 3260.0) / 3260.0, 0.02);
		R.True("minnaert: smaller bubbles ring higher", MinnaertFrequency(0.5e-3) > MinnaertFrequency(2.0e-3));
		R.True("minnaert: deeper bubbles ring higher", MinnaertFrequency(1.0e-3, 101325.0 + 1025.0 * 9.81 * 20.0) > 1.7 * MinnaertFrequency(1.0e-3));

		ListenerInput Under;
		Under.Where = Space::Underwater;
		const AcousticMix MU = ComputeAcousticMix(Under);
		const AcousticMix MO = ComputeAcousticMix(ListenerInput());
		R.True("underwater: airborne sound >= 20 dB down and dull", MU.ExternalGain < 0.1f * MO.ExternalGain && MU.ExternalLowpassHz < 600.0f);
		R.True("underwater: sound speed of water", std::fabs(MU.SpeedOfSound - 1482.0f) < 1.0f);
		R.True("underwater: radio still plays through the suit band", MU.RadioHighHz <= 5000.0f && MU.RadioLowHz >= 200.0f);

		auto RenderStereo = [](WaterSound& W, double Seconds, double& OutRms, float& OutPeak, bool& bFinite) {
			const int Frames = static_cast<int>(Seconds * TestRate);
			std::vector<float> Buf(static_cast<size_t>(Frames) * 2u);
			W.Render(Buf.data(), Frames, 2);
			double Sum = 0.0;
			OutPeak = 0.0f;
			bFinite = true;
			for (float X : Buf)
			{
				Sum += static_cast<double>(X) * X;
				OutPeak = std::fabs(X) > OutPeak ? std::fabs(X) : OutPeak;
				bFinite = bFinite && std::isfinite(X);
			}
			OutRms = Buf.empty() ? 0.0 : std::sqrt(Sum / static_cast<double>(Buf.size()));
		};
		double Rms = 0.0;
		float Pk = 0.0f, Worst = 0.0f;
		bool bFinite = true, bAll = true;

		WaterSound Quiet(TestRate);
		RenderStereo(Quiet, 1.0, Rms, Pk, bFinite);
		R.True("water sound: silent in air with nothing happening", Rms < 1e-6 && Pk < 1e-5f);

		WaterSound Dive(TestRate, 3);
		WaterSoundParams P;
		P.Submerged = 1.0f;
		P.DepthM = 4.0f;
		Dive.SetParams(P);
		double RmsAmbient = 0.0;
		RenderStereo(Dive, 2.0, RmsAmbient, Pk, bFinite);
		bAll &= bFinite; Worst = std::max(Worst, Pk);
		R.True("water sound: under water there is a rumble", RmsAmbient > 1e-3);

		P.bRegulator = true;
		Dive.SetParams(P);
		double RmsBreath = 0.0;
		RenderStereo(Dive, 9.2, RmsBreath, Pk, bFinite); // two breaths at rest
		bAll &= bFinite; Worst = std::max(Worst, Pk);
		R.True("water sound: regulator breathing adds hiss and bubbles", RmsBreath > RmsAmbient * 1.05);

		WaterSound Air(TestRate, 4);
		SplashSound S;
		S.Gain = 0.8f;
		S.Energy01 = 1.0f;
		Air.TriggerSplash(S);
		double RmsSplash = 0.0, RmsAfter = 0.0;
		RenderStereo(Air, 0.5, RmsSplash, Pk, bFinite);
		bAll &= bFinite; Worst = std::max(Worst, Pk);
		R.True("water sound: a big splash is loud", RmsSplash > 0.01);
		RenderStereo(Air, 4.0, Rms, Pk, bFinite);
		RenderStereo(Air, 1.0, RmsAfter, Pk, bFinite);
		bAll &= bFinite;
		R.True("water sound: the splash dies away", RmsAfter < RmsSplash * 0.02 && Air.SplashRemaining() == 0.0);

		WaterSound Small(TestRate, 4);
		SplashSound Tiny = S;
		Tiny.Energy01 = 0.05f;
		Tiny.Gain = 0.3f;
		Small.TriggerSplash(Tiny);
		double RmsTiny = 0.0;
		RenderStereo(Small, 0.5, RmsTiny, Pk, bFinite);
		R.True("water sound: small splashes are quieter", RmsTiny < RmsSplash * 0.6);

		WaterSound Swim(TestRate, 5);
		WaterSoundParams Sw;
		Sw.Slosh = 1.0f;
		Swim.SetParams(Sw);
		RenderStereo(Swim, 3.0, Rms, Pk, bFinite);
		bAll &= bFinite; Worst = std::max(Worst, Pk);
		R.True("water sound: swimming at the surface sloshes", Rms > 5e-3);

		// A waterfall: heard, on the side it is on, and dull from afar.
		auto Falls = [&](float Pan, float Lp, double& OutLeft, double& OutRight, double& OutBright) {
			WaterSound W(TestRate, 6);
			WaterSoundParams F;
			F.Falls = 1.0f;
			F.FallsPan = Pan;
			F.FallsLowpassHz = Lp;
			W.SetParams(F);
			std::vector<float> Buf(static_cast<size_t>(2.0 * TestRate) * 2u);
			W.Render(Buf.data(), static_cast<int>(Buf.size() / 2), 2);
			OutLeft = OutRight = OutBright = 0.0;
			for (size_t I = Buf.size() / 2; I + 3 < Buf.size(); I += 2)
			{
				OutLeft += static_cast<double>(Buf[I]) * Buf[I];
				OutRight += static_cast<double>(Buf[I + 1]) * Buf[I + 1];
				const double Step = static_cast<double>(Buf[I + 2]) - Buf[I];
				OutBright += Step * Step;
				bAll = bAll && std::isfinite(Buf[I]) && std::isfinite(Buf[I + 1]);
				Worst = std::max({Worst, std::fabs(Buf[I]), std::fabs(Buf[I + 1])});
			}
			OutBright /= OutLeft > 0.0 ? OutLeft : 1.0;
		};
		double NearL = 0.0, NearR = 0.0, NearBright = 0.0, FarL = 0.0, FarR = 0.0, FarBright = 0.0;
		Falls(-1.0f, 18000.0f, NearL, NearR, NearBright);
		Falls(0.0f, 700.0f, FarL, FarR, FarBright);
		R.True("water sound: a waterfall roars on its side", NearL / TestRate > 1.0e-4 && NearL > 3.0 * NearR);
		R.True("water sound: distance takes the hiss of a waterfall", FarBright < 0.3 * NearBright);
		R.True("water sound: bounded and finite", bAll && Worst <= 1.0f);
	}

	inline void RunAll(Reporter& R)
	{
		TuningTable432(R);
		JustIntonation(R);
		Scales(R);
		BroadcastGrid(R);
		CompositionIsPure(R);
		NotesOnThe432Table(R);
		SpectrumOn432Grid(R);
		StationLevelsAndSafety(R);
		BroadcastSync(R);
		EqualPower(R);
		ReceiverTuning(R);
		ReceiverPowerAndBlackout(R);
		SpeedAndDoppler(R);
		DistanceAndAir(R);
		AcousticSpaces(R);
		Thunder(R);
		EngineAndAirflow(R);
		WeatherBedResponds(R);
		ChimeIsTuned(R);
		WormholeSound(R);
		WaterSounds(R);
	}
} // namespace AV::AudioTests
