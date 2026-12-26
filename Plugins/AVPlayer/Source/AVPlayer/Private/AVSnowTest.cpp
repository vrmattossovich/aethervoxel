// Copyright AetherVoxel. All rights reserved.
//
// AVSnowTest.cpp — AV.Snow.SelfTest [Material=Grass] [Body=-] [Shots=1] | stop
//
// A scripted look at snow that needs no keyboard (Docs/Snow.md): goes to that ground at noon, lays snow in steps, walks
// through it, lets it snow under time warp until the trail has filled in, then raises the wind. Lines start with
// "AVSnowTest:"; shots are Saved/Screenshots/<platform>/AVSnowTest_<nn>_<name>.png; the run ends with a PASS/FAIL list and
// the frame time of every step, and puts the weather back.

#include "AVPlayerCharacter.h"
#include "AVGravityMovementComponent.h"
#include "AVPlayerModule.h"
#include "AVPlayerTuning.h"
#include "AVCoreConversions.h"
#include "Contracts/AVSurfaceTrails.h"
#include "Contracts/AVWeatherQuery.h"
#include "Containers/Ticker.h"
#include "Engine/Engine.h"
#include "Engine/World.h"
#include "Frames/AVFrameSubsystem.h"
#include "GameFramework/PlayerController.h"
#include "HAL/IConsoleManager.h"
#include "Misc/Paths.h"
#include "Services/AVServiceRegistry.h"
#include "Time/AVUniversalClockSubsystem.h"
#include "UnrealClient.h"

namespace AVSnowTestPrivate
{
	class FSnowTest
	{
	public:
		void Start(AAVPlayerCharacter* P, const FString& InMaterial, FName InBody, bool bInShots)
		{
			Stop(TEXT("restarted"));
			Player = P;
			Material = InMaterial;
			Body = InBody;
			bShots = bInShots;
			ShotIndex = 0;
			Results.Reset();
			Enter(0);
			Handle = FTSTicker::GetCoreTicker().AddTicker(FTickerDelegate::CreateLambda([this](float Dt) { return Tick(Dt); }));
			UE_LOG(LogAVPlayer, Log, TEXT("AVSnowTest: started on %s."), *Material);
		}

		void Stop(const TCHAR* Why)
		{
			if (Handle.IsValid())
			{
				FTSTicker::GetCoreTicker().RemoveTicker(Handle);
				Handle.Reset();
				Restore();
				UE_LOG(LogAVPlayer, Log, TEXT("AVSnowTest: stopped (%s)."), Why);
			}
		}

	private:
		void Enter(int32 InStep)
		{
			if (Frames > 0 && Time > 1.0)
			{
				UE_LOG(LogAVPlayer, Log, TEXT("AVSnowTest: step %d took %.1f s, %.1f ms a frame on average, worst %.1f ms."), Step, Time, Time * 1000.0 / Frames, WorstMs);
			}
			Step = InStep;
			Time = WorstMs = 0.0;
			Frames = 0;
			bFirst = true;
			bShot = false;
		}

		void Exec(const FString& Cmd) const
		{
			if (GEngine && Player.IsValid())
			{
				UE_LOG(LogAVPlayer, Log, TEXT("AVSnowTest: > %s"), *Cmd);
				GEngine->Exec(Player->GetWorld(), *Cmd);
			}
		}

		/** Universal seconds, to say how much snowfall a step really had under time warp. */
		double GameTime() const
		{
			const UAVUniversalClockSubsystem* Clock = UAVUniversalClockSubsystem::Get(Player.Get());
			return Clock ? Clock->GetUniversalTime() : 0.0;
		}
		double GameMinutes() const { return (GameTime() - SnowStart) / 60.0; }

		void Restore() const
		{
			Exec(TEXT("AV.Sky.Warp 1"));
			Exec(TEXT("AV.Weather.ForceRain -1"));
			Exec(TEXT("AV.Weather.ForceWind -1"));
			Exec(TEXT("AV.Weather.ForceTemperature 1000"));
			Exec(TEXT("AV.Weather.SnowCover 0"));
			if (AAVPlayerCharacter* P = Player.Get())
			{
				P->SetMoveInput(FVector2D::ZeroVector);
			}
		}

		const IAVSurfaceTrails* Trails() const
		{
			const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(Player.Get());
			return Registry ? Registry->Get<IAVSurfaceTrails>() : nullptr;
		}

		float Cover() const
		{
			const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(Player.Get());
			const IAVWeatherQuery* Weather = Registry ? Registry->Get<IAVWeatherQuery>() : nullptr;
			return Weather ? Weather->QueryWeather(Player->GetActorLocation()).SnowCover : 0.0f;
		}

		AV::DVec3 Feet() const
		{
			const UAVFrameSubsystem* F = UAVFrameSubsystem::Get(Player.Get());
			return F ? F->EngineToFrameLocal(Player->GetActorLocation() - AV::ToFVector(Player->GetBodyBasis().Up()) * 90.0) : AV::DVec3{0, 0, 1};
		}

		/** Deepest trace on the first 5 m of the walk, and the median along the left leg's line. */
		void Measure(double& OutDeepest, double& OutLine) const
		{
			OutDeepest = OutLine = 0.0;
			const UAVFrameSubsystem* F = UAVFrameSubsystem::Get(Player.Get());
			const IAVSurfaceTrails* T = Trails();
			const AV::DVec3 Along = WalkEnd - WalkStart;
			if (!F || !T || Along.Length() < 3.0)
			{
				return;
			}
			const AV::DVec3 Dir = Along.Normalized(), Left = AV::Cross(WalkStart.Normalized(), Dir) * -1.0;
			TArray<double> Line;
			for (double S = 1.0; S < FMath::Min(Along.Length() - 1.0, 6.0); S += 0.05)
			{
				for (const double Side : {-0.12, 0.0, 0.12})
				{
					const double D = T->QueryGround(F->FrameLocalToEngine(WalkStart + Dir * S + Left * Side)).TraceDepthM;
					OutDeepest = FMath::Max(OutDeepest, D);
					if (Side < 0.0) { Line.Add(D); }
				}
			}
			Line.Sort();
			OutLine = Line.IsEmpty() ? 0.0 : Line[Line.Num() / 2];
		}

		void Face(const AV::DVec3* Target, float PitchDeg) const
		{
			AAVPlayerCharacter* P = Player.Get();
			const AV::Player::GravityBasis& B = P->GetBodyBasis();
			double YawDeg = 0.0;
			if (Target)
			{
				const AV::DVec3 D = *Target - Feet();
				YawDeg = FMath::RadiansToDegrees(FMath::Atan2(AV::Dot(D, B.Right()), AV::Dot(D, B.Forward())));
			}
			const double S = FMath::Max(double(P->GetTuning().LookSensitivity), 1e-3);
			P->AddLookInput(FVector2D(YawDeg / S, (PitchDeg - P->GetViewPitchDegrees()) / S));
		}

		void Shot(const TCHAR* Name)
		{
			if (bShot)
			{
				return;
			}
			bShot = true;
			UE_LOG(LogAVPlayer, Log, TEXT("AVSnowTest: [%s] cover %.2f"), Name, Cover());
			if (bShots)
			{
				FScreenshotRequest::RequestScreenshot(FPaths::Combine(FPaths::ScreenShotDir(), FString::Printf(TEXT("AVSnowTest_%02d_%s.png"), ++ShotIndex, Name)), true, false);
			}
		}

		void Result(const TCHAR* Name, bool bPass, const FString& Detail)
		{
			Results.Add(FString::Printf(TEXT("%s %s (%s)"), bPass ? TEXT("PASS") : TEXT("FAIL"), Name, *Detail));
			UE_LOG(LogAVPlayer, Log, TEXT("AVSnowTest: %s"), *Results.Last());
		}

		bool Tick(float Dt)
		{
			AAVPlayerCharacter* P = Player.Get();
			if (!P || !P->GetGravityMovement() || !P->GetWorld())
			{
				Handle.Reset();
				return false;
			}
			Time += Dt;
			++Frames;
			WorstMs = FMath::Max(WorstMs, double(Dt) * 1000.0);
			const bool bOn = bFirst;
			bFirst = false;
			const bool bGround = !P->IsSeated() && !P->IsAwaitingGround() && P->GetMoveState() == EAVPlayerMoveState::Grounded;
			static const TCHAR* CoverNames[4] = {TEXT("bare"), TEXT("first_snow"), TEXT("half"), TEXT("deep")};
			static const TCHAR* Covers[4] = {TEXT("0"), TEXT("0.12"), TEXT("0.35"), TEXT("1")};

			switch (Step)
			{
			case 0: // streaming
				if ((Trails() && bGround && Time > 6.0) || Time > 120.0) { P->GotoGround(Material, Body); Enter(1); }
				break;
			case 1: // arrive; cold and calm, noon
				if ((bGround && Time > 12.0) || Time > 90.0)
				{
					Exec(TEXT("AV.Sky.SetTime 12"));
					Exec(TEXT("AV.Weather.ForceTemperature -8"));
					Exec(TEXT("AV.Weather.ForceWind 3"));
					Exec(TEXT("AV.Weather.ForceRain 0"));
					Enter(2);
				}
				break;
			case 2: case 3: case 4: case 5: // snow in four steps
				if (bOn)
				{
					Exec(FString::Printf(TEXT("AV.Weather.SnowCover %s"), Covers[Step - 2]));
					Face(nullptr, -14.0f);
				}
				if (Time > 6.0) { Shot(CoverNames[Step - 2]); }
				if (Time > 6.3) { Enter(Step + 1); }
				break;
			case 6: // walk through it
				if (bOn) { WalkStart = Feet(); }
				P->SetMoveInput(FVector2D(0.0, 1.0));
				if (Time > 8.0)
				{
					P->SetMoveInput(FVector2D::ZeroVector);
					WalkEnd = Feet();
					Enter(7);
				}
				break;
			case 7: // look back along the trail
				if (Time > 0.8 && !bShot && Time - Dt <= 0.8) { Face(&WalkStart, -26.0f); }
				if (Time > 2.5) { Shot(TEXT("trail")); }
				if (Time > 2.8)
				{
					Measure(FreshDeepest, FreshLine);
					Result(TEXT("walking leaves a deep trail"), FreshDeepest > 0.15, FString::Printf(TEXT("%.1f m walked, deepest print %.1f cm"), (WalkEnd - WalkStart).Length(), FreshDeepest * 100.0));
					Result(TEXT("legs plough a furrow between the prints"), FreshLine > 0.04, FString::Printf(TEXT("%.1f cm along the leg's line"), FreshLine * 100.0));
					Enter(8);
				}
				break;
			case 8: // close look
				if (bOn) { Face(nullptr, -55.0f); }
				if (Time > 1.5) { Shot(TEXT("trail_close")); }
				if (Time > 1.8) { Enter(9); }
				break;
			case 9: // it snows, real time
				if (bOn) { Face(nullptr, -20.0f); Exec(TEXT("AV.Weather.ForceRain 1")); SnowStart = GameTime(); }
				if (Time > 8.0) { Shot(TEXT("snowfall")); }
				if (Time > 8.3) { Enter(10); }
				break;
			case 10: // seven minutes in seven seconds
				if (bOn) { Exec(TEXT("AV.Sky.Warp 60")); }
				if (Time > 7.0)
				{
					Exec(TEXT("AV.Sky.Warp 1"));
					Enter(11);
				}
				break;
			case 11:
				if (Time > 1.0) { Shot(TEXT("half_filled")); }
				if (Time > 1.3)
				{
					double Deepest = 0.0, Line = 0.0;
					Measure(Deepest, Line);
					Result(TEXT("snowfall fills the trail"), Deepest > 0.0 && Deepest < FreshDeepest - 0.05, FString::Printf(TEXT("deepest %.1f -> %.1f cm after %.1f game minutes"), FreshDeepest * 100.0, Deepest * 100.0, GameMinutes()));
					Exec(TEXT("AV.Sky.Warp 60"));
					Enter(12);
				}
				break;
			case 12: // eleven more
				if (Time > 11.0) { Exec(TEXT("AV.Sky.Warp 1")); Enter(13); }
				break;
			case 13:
				if (Time > 1.0) { Shot(TEXT("filled")); }
				if (Time > 1.3)
				{
					double Deepest = 0.0, Line = 0.0;
					Measure(Deepest, Line);
					Result(TEXT("the trail is gone"), Deepest < 0.02, FString::Printf(TEXT("deepest %.1f cm after %.1f game minutes"), Deepest * 100.0, GameMinutes()));
					Exec(TEXT("AV.Weather.SnowCover 0"));
					SnowStart = GameTime();
					Exec(TEXT("AV.Sky.Warp 60"));
					Enter(14);
				}
				break;
			case 14: // bare ground again: snowfall alone must build it up
				if (Time > 6.0)
				{
					Exec(TEXT("AV.Sky.Warp 1"));
					Result(TEXT("snowfall builds up"), Cover() > 0.25f && Cover() < 0.7f, FString::Printf(TEXT("cover %.2f after %.1f game minutes of heavy snow"), Cover(), GameMinutes()));
					Exec(TEXT("AV.Weather.ForceRain 0"));
					Exec(TEXT("AV.Weather.SnowCover 1"));
					Enter(15);
				}
				break;
			case 15: case 16: // wind: snakes over the ground, then a ground blizzard
				if (bOn) { Exec(Step == 15 ? TEXT("AV.Weather.ForceWind 9") : TEXT("AV.Weather.ForceWind 16")); Face(nullptr, -10.0f); }
				if (Time > 7.0) { Shot(Step == 15 ? TEXT("drift") : TEXT("ground_blizzard")); }
				if (Time > 7.4) { Enter(Step + 1); }
				break;
			case 17: // sprint through it: streaks must not be dragged along
				P->SetMoveInput(FVector2D(0.0, 1.0));
				if (Time > 4.0) { Shot(TEXT("walking_in_drift")); }
				if (Time > 4.4) { P->SetMoveInput(FVector2D::ZeroVector); Enter(18); }
				break;
			case 18: // low sun over snow: glitter, relief, no hatching
				if (bOn)
				{
					Exec(TEXT("AV.Weather.ForceWind 3"));
					Exec(TEXT("AV.Sky.SetTime 17.6"));
				}
				if (Time > 8.0) { Shot(TEXT("low_sun")); }
				if (Time > 8.4) { Enter(19); }
				break;
			default:
			{
				int32 Fails = 0;
				for (const FString& R : Results) { Fails += R.StartsWith(TEXT("FAIL")) ? 1 : 0; }
				UE_LOG(LogAVPlayer, Log, TEXT("AVSnowTest: finished, %d screenshots, %d of %d checks failed:"), ShotIndex, Fails, Results.Num());
				for (const FString& R : Results) { UE_LOG(LogAVPlayer, Log, TEXT("AVSnowTest:   %s"), *R); }
				Restore();
				Handle.Reset();
				return false;
			}
			}
			return true;
		}

		TWeakObjectPtr<AAVPlayerCharacter> Player;
		FTSTicker::FDelegateHandle Handle;
		FString Material;
		FName Body;
		bool bShots = true, bFirst = true, bShot = false;
		int32 Step = 0, Frames = 0, ShotIndex = 0;
		double Time = 0.0, WorstMs = 0.0, FreshDeepest = 0.0, FreshLine = 0.0;
		double SnowStart = 0.0; // universal time the snowfall of this check began
		AV::DVec3 WalkStart{0, 0, 1}, WalkEnd{0, 0, 1};
		TArray<FString> Results;
	};
	FSnowTest GSnowTest;
}

static FAutoConsoleCommandWithWorldAndArgs GAVSnowSelfTestCmd(
	TEXT("AV.Snow.SelfTest"),
	TEXT("AV.Snow.SelfTest [Material=Grass] [Body=- (current)] [Shots=1] | stop — scripted snow: build-up, a walked trail, refill, drifting, low sun (no input needed)."),
	FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
	{
		using namespace AVSnowTestPrivate;
		if (Args.Num() > 0 && Args[0].Equals(TEXT("stop"), ESearchCase::IgnoreCase))
		{
			GSnowTest.Stop(TEXT("asked"));
			return;
		}
		APlayerController* PC = World ? World->GetFirstPlayerController() : nullptr;
		AAVPlayerCharacter* Player = PC ? Cast<AAVPlayerCharacter>(PC->GetPawn()) : nullptr;
		if (!Player)
		{
			UE_LOG(LogAVPlayer, Warning, TEXT("AVSnowTest: no AetherVoxel player pawn (on foot)."));
			return;
		}
		GSnowTest.Start(Player, Args.Num() > 0 ? Args[0] : FString(TEXT("Grass")), (Args.Num() > 1 && Args[1] != TEXT("-")) ? FName(*Args[1]) : NAME_None,
			Args.Num() > 2 ? FCString::Atoi(*Args[2]) != 0 : true);
	}));
