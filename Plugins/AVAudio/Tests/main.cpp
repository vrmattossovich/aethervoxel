// Copyright AetherVoxel. All rights reserved.
//
// AVAudio pure tests (CI job `audio`, no Unreal), plus two tools:
//   av_audio_tests                 run the test cases and a render-speed benchmark
//   av_audio_tests --render DIR S  write S seconds of each radio channel and the ambience
//                                  scenes as 16-bit 48 kHz WAV files into DIR (for listening)

#include "Pure/Tests/AVAudioTestCases.h"

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

namespace
{
	struct ConsoleReporter final : AV::AudioTests::Reporter
	{
		int Checks = 0;
		int Failures = 0;

		void Near(const char* Name, double Error, double Tolerance) override
		{
			++Checks;
			if (!(Error <= Tolerance))
			{
				++Failures;
				std::printf("  FAIL: %s (err %.3e, tol %.1e)\n", Name, Error, Tolerance);
			}
		}

		void True(const char* Name, bool bCondition) override
		{
			++Checks;
			if (!bCondition)
			{
				++Failures;
				std::printf("  FAIL: %s\n", Name);
			}
		}
	};

	void Put16(std::ofstream& F, uint16_t V)
	{
		const char B[2] = {static_cast<char>(V & 0xFF), static_cast<char>(V >> 8)};
		F.write(B, 2);
	}
	void Put32(std::ofstream& F, uint32_t V) { Put16(F, static_cast<uint16_t>(V & 0xFFFF)); Put16(F, static_cast<uint16_t>(V >> 16)); }

	bool WriteWav(const std::string& Path, const std::vector<float>& Interleaved, int Channels, int Rate)
	{
		std::ofstream F(Path, std::ios::binary);
		if (!F) return false;
		const uint32_t Bytes = static_cast<uint32_t>(Interleaved.size() * 2);
		F.write("RIFF", 4); Put32(F, 36 + Bytes); F.write("WAVEfmt ", 8);
		Put32(F, 16); Put16(F, 1); Put16(F, static_cast<uint16_t>(Channels)); Put32(F, static_cast<uint32_t>(Rate));
		Put32(F, static_cast<uint32_t>(Rate * Channels * 2)); Put16(F, static_cast<uint16_t>(Channels * 2)); Put16(F, 16);
		F.write("data", 4); Put32(F, Bytes);
		for (float V : Interleaved)
		{
			const float C = V > 1.0f ? 1.0f : (V < -1.0f ? -1.0f : V);
			Put16(F, static_cast<uint16_t>(static_cast<int16_t>(C * 32767.0f)));
		}
		return static_cast<bool>(F);
	}

	int Render(const std::string& Dir, double Seconds)
	{
		using namespace AV::Audio;
		const int Rate = 48000;
		const int Frames = static_cast<int>(Seconds * Rate);
		for (int I = 0; I < NumStations; ++I)
		{
			RadioReceiver Rx(Rate, 432);
			Rx.SyncTo(SampleAt(3600.0 * (I + 1), Rate));
			Rx.SetChannel(I);
			std::vector<float> Out(static_cast<size_t>(Frames) * 2);
			Rx.Render(Out.data(), Frames, 2);
			std::string Name = GetStationInfo(static_cast<StationId>(I)).Name;
			for (char& C : Name) if (C == ' ') C = '_';
			const std::string Path = Dir + "/radio_" + std::to_string(I + 1) + "_" + Name + ".wav";
			std::printf("%s %s\n", WriteWav(Path, Out, 2, Rate) ? "wrote" : "FAILED", Path.c_str());
		}
		// Ambience scenes.
		struct Scene { const char* Name; WeatherBedParams P; };
		std::vector<Scene> Scenes(4);
		Scenes[0].Name = "ambience_rain_open"; Scenes[0].P.Precipitation = 0.7f; Scenes[0].P.WindMs = 6.0f; Scenes[0].P.Gustiness = 0.4f;
		Scenes[1].Name = "ambience_rain_on_canopy"; Scenes[1].P = Scenes[0].P; Scenes[1].P.bCanopy = true; Scenes[1].P.ExternalGain = 0.25f; Scenes[1].P.ExternalLowpassHz = 900.0f;
		Scenes[2].Name = "ambience_gale"; Scenes[2].P.WindMs = 28.0f; Scenes[2].P.Gustiness = 0.9f;
		Scenes[3].Name = "ambience_dust_storm"; Scenes[3].P.WindMs = 18.0f; Scenes[3].P.Gustiness = 0.6f; Scenes[3].P.Dust = 0.8f;
		const int AmbFrames = std::min(Frames, 20 * Rate);
		for (const Scene& S : Scenes)
		{
			WeatherBed B(Rate, 9);
			B.SetParams(S.P);
			std::vector<float> Out(static_cast<size_t>(AmbFrames) * 2);
			B.Render(Out.data(), AmbFrames, 2);
			const std::string Path = Dir + "/" + S.Name + ".wav";
			std::printf("%s %s\n", WriteWav(Path, Out, 2, Rate) ? "wrote" : "FAILED", Path.c_str());
		}
		// Thunder near then far, and an engine run-up.
		{
			std::vector<float> Out(static_cast<size_t>(16 * Rate), 0.0f);
			ThunderVoice V(Rate);
			const AirState Earth;
			const ThunderPlan Near = PlanThunder(500.0, 1.0, true, Earth);
			V.Trigger({Near.DurationSeconds, Near.Gain, Near.LowpassHz, Near.Crack, 5});
			V.Render(Out.data(), 7 * Rate, 1);
			const ThunderPlan Far = PlanThunder(4000.0, 1.0, true, Earth);
			V.Trigger({Far.DurationSeconds, Far.Gain * 2.5f, Far.LowpassHz, Far.Crack, 6});
			V.Render(Out.data() + 7 * Rate, 9 * Rate, 1);
			std::printf("wrote %s/thunder_near_far.wav\n", Dir.c_str());
			WriteWav(Dir + "/thunder_near_far.wav", Out, 1, Rate);
		}
		{
			EngineVoice E(Rate);
			EngineSpool Spool;
			std::vector<float> Out(static_cast<size_t>(14 * Rate));
			const int Block = 480;
			for (int I = 0; I < 14 * Rate; I += Block)
			{
				const double T = static_cast<double>(I) / Rate;
				const double Throttle = T < 4.0 ? 0.0 : (T < 10.0 ? 1.0 : 0.2);
				Spool.Step(true, Throttle, static_cast<double>(Block) / Rate);
				EngineParams P;
				P.Rpm01 = static_cast<float>(Spool.Rpm01);
				P.Throttle01 = static_cast<float>(Throttle);
				E.SetParams(P);
				E.Render(Out.data() + I, Block, 1);
			}
			std::printf("wrote %s/engine_runup.wav\n", Dir.c_str());
			WriteWav(Dir + "/engine_runup.wav", Out, 1, Rate);
		}
		// Water: swim at the surface, jump in (heard above, then from below), dive with the regulator.
		{
			const int Len = 24 * Rate;
			std::vector<float> Out(static_cast<size_t>(Len) * 2, 0.0f);
			WaterSound W(Rate, 11);
			const int Block = 480;
			bool bSplash1 = false, bSplash2 = false;
			for (int I = 0; I < Len; I += Block)
			{
				const double T = static_cast<double>(I) / Rate;
				WaterSoundParams P;
				if (T < 6.0)
				{
					P.Slosh = 0.8f; // swimming at the surface
				}
				else if (T >= 8.0)
				{
					P.Submerged = 1.0f;
					P.DepthM = static_cast<float>(std::min((T - 8.0) * 1.2, 15.0));
					P.bRegulator = true;
					P.Exertion = 1.4f;
				}
				W.SetParams(P);
				if (!bSplash1 && T >= 6.5)
				{
					SplashSound S; S.Gain = 0.7f; S.Energy01 = 0.6f; S.Pan = 0.3f;
					W.TriggerSplash(S);
					bSplash1 = true;
				}
				if (!bSplash2 && T >= 18.0)
				{
					SplashSound S; S.Gain = 0.6f; S.Energy01 = 0.8f; S.Pan = -0.5f; S.bHeardUnderwater = true; S.LowpassHz = 900.0f;
					W.TriggerSplash(S);
					bSplash2 = true;
				}
				W.Render(Out.data() + static_cast<size_t>(I) * 2, std::min(Block, Len - I), 2);
			}
			std::printf("wrote %s/water_swim_splash_dive.wav\n", Dir.c_str());
			WriteWav(Dir + "/water_swim_splash_dive.wav", Out, 2, Rate);
		}
		return 0;
	}

	void Benchmark()
	{
		using namespace AV::Audio;
		const int Rate = 48000;
		const int Frames = 10 * Rate;
		std::vector<float> Out(static_cast<size_t>(Frames) * 2);
		for (int I = 0; I < NumStations; ++I)
		{
			RadioReceiver Rx(Rate, 1);
			Rx.SyncTo(SampleAt(500.0, Rate));
			Rx.SetChannel(I);
			const auto T0 = std::chrono::steady_clock::now();
			Rx.Render(Out.data(), Frames, 2);
			const double Ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - T0).count();
			std::printf("  bench: %-13s %.2f %% of one core in real time\n", GetStationInfo(static_cast<StationId>(I)).Name, Ms / 100.0);
		}
		WeatherBed B(Rate, 1);
		WeatherBedParams P;
		P.Precipitation = 1.0f;
		P.WindMs = 30.0f;
		P.Dust = 0.5f;
		P.Airflow = 0.5f;
		B.SetParams(P);
		const auto T0 = std::chrono::steady_clock::now();
		B.Render(Out.data(), Frames, 2);
		const double Ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - T0).count();
		std::printf("  bench: %-13s %.2f %% of one core in real time\n", "weather bed", Ms / 100.0);
	}
}

int main(int Argc, char** Argv)
{
	if (Argc >= 3 && std::strcmp(Argv[1], "--render") == 0)
	{
		return Render(Argv[2], Argc >= 4 ? std::atof(Argv[3]) : 30.0);
	}
	ConsoleReporter R;
	AV::AudioTests::RunAll(R);
	Benchmark();
	std::printf("AVAudio pure tests: %d checks, %d failures\n", R.Checks, R.Failures);
	return R.Failures == 0 ? 0 : 1;
}
