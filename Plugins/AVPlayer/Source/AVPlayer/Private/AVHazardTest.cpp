// Copyright AetherVoxel. All rights reserved.
//
// AVHazardTest.cpp — a scripted tour of the disasters that needs no keyboard or mouse, so a tester
// can run it from -ExecCmds or the console while someone else is at the PC.
//
//   AV.Hazards.SelfTest [Stages=all] [Shots=1]   full tour (or a comma list of stage names), then stops
//   AV.Hazards.SelfTest stop                     abort
//
// Stages (in this order; each travels, waits for terrain and collision, sets the time of day, then
// triggers the disaster with AV.Hazards.Trigger, turns toward it and takes its own screenshots):
//   eruption   Cinder, afternoon: the whole column and umbrella from 40 km, ERUPTION alert
//   ashfall    Cinder: 6 km downwind, under the umbrella: ash at the camera
//   lava       Cinder, night: the lava-lit underside of a fresh column 10 km away
//   quake      Cinder: shaking on the ground, none 600 m up
//   meteors    Cinder, midnight: streaks overhead
//   solar      Moon: a meteor shower, then a solar storm that must take the alert, radiation, static
//   blizzard   Rime, noon: snowfall and icing at the camera
//   cryo       Rime: the white column of a cryovolcano 12 km away
//   haboob     DuneWorld, afternoon: the countdown, the wall 3 km out coming in at 20 m/s, then dust and low visibility
//   superstorm CloudGiant, 60 km above the 1-bar level, 150 km out: bands and eye; the jets strengthen
// Every step logs to LogAVPlayer as "AVHazardTest:" lines, with the hazard sample, the weather at
// the camera and what the visuals draw. With Shots=1 each view is saved as
// Saved/Screenshots/<platform>/AVHazardTest_<nn>_<stage>_<tag>.png, and the frame itself is measured
// (AVShotMetrics.h): blown-out share, contrast, meteor streak pixels, dark specks in snow, lava-lit
// pixels. Image checks join the PASS/FAIL summary, and the HUD alert strip is logged (AV.UI.Alerts)
// with every shot. Motion blur is off for the run (a turn or a landing smeared shots).

#include "AVPlayerCharacter.h"
#include "AVGravityMovementComponent.h"
#include "AVPlayerModule.h"
#include "AVPlayerTuning.h"
#include "AVCoreConversions.h"
#include "Camera/PlayerCameraManager.h"
#include "Containers/Ticker.h"
#include "Contracts/AVEnvironmentQuery.h"
#include "Contracts/AVHazardQuery.h"
#include "Contracts/AVPlanetSurface.h"
#include "Contracts/AVWeatherQuery.h"
#include "Engine/Engine.h"
#include "Engine/GameViewportClient.h"
#include "Engine/World.h"
#include "Events/AVEventBus.h"
#include "Frames/AVFrameSubsystem.h"
#include "GameFramework/PlayerController.h"
#include "HAL/IConsoleManager.h"
#include "ImageCore.h"
#include "ImageUtils.h"
#include "Misc/Paths.h"
#include "Pure/AVShotMetrics.h"
#include "Services/AVServiceRegistry.h"
#include "UnrealClient.h"

namespace AVHazardTestPrivate
{
	/** One look at the scene, seconds after the trigger (negative = during the warning). */
	struct FShotAt
	{
		double At;
		const TCHAR* Tag;
	};

	struct FStage
	{
		const TCHAR* Name;
		const TCHAR* Body;
		const TCHAR* Material;   // ground for AV.Player.GotoGround; nullptr = hold altitude in the air
		double LocalHour;        // AV.Sky.SetTime; < 0 = leave
		const TCHAR* Trigger;    // AV.Hazards.Trigger arguments
		EAVHazardKind Kind;
		float PitchDeg;          // view pitch once turned toward the event
		double CheckAt;          // seconds after the trigger for the checks
		double EndAt;            // seconds after the trigger to move on
		TArray<FShotAt> Shots;
		const TCHAR* PreTrigger = nullptr; // optional AV.Hazards.Trigger arguments fired 3 s before
		double AirAltM = 20000.0;          // air stages: height above the gas giant's 1-bar level
	};

	class FHazardTest
	{
	public:
		enum class EPhase : uint8 { WaitReady, Travel, Arrive, Run, Done };

		void Start(AAVPlayerCharacter* P, const FString& InStages, bool bInShots)
		{
			Stop(TEXT("restarted"));
			Player = P;
			bShots = bInShots;
			ShotIndex = 0;
			Results.Reset();
			Shots.Reset();
			Pending.Reset();
			MeteorStreakMax = 0;
			BuildStages(InStages);
			StageIndex = 0;
			Enter(EPhase::WaitReady);
			if (UAVEventBus* Bus = UAVEventBus::Get(P))
			{
				EventHandle = Bus->Subscribe<FAVHazardEvent>([this](const FAVHazardEvent& E) { OnHazard(E); });
			}
			// Screenshots come back through the viewport's capture event so the frame can be measured;
			// with the event bound the engine does not write the file, so OnCaptured does.
			CaptureHandle = UGameViewportClient::OnScreenshotCaptured().AddLambda([this](int32 W, int32 H, const TArray<FColor>& Px) { OnCaptured(W, H, Px); });
			if (IConsoleVariable* Blur = IConsoleManager::Get().FindConsoleVariable(TEXT("r.MotionBlurQuality")))
			{
				SavedBlurQuality = Blur->GetInt();
				Blur->Set(0, ECVF_SetByConsole);
			}
			Handle = FTSTicker::GetCoreTicker().AddTicker(FTickerDelegate::CreateLambda([this](float Dt) { return Tick(Dt); }));
			UE_LOG(LogAVPlayer, Log, TEXT("AVHazardTest: started, %d stages, screenshots %s."), Stages.Num(), bShots ? TEXT("on") : TEXT("off"));
		}

		void Stop(const TCHAR* Why)
		{
			if (Handle.IsValid())
			{
				FTSTicker::GetCoreTicker().RemoveTicker(Handle);
				Handle.Reset();
				UE_LOG(LogAVPlayer, Log, TEXT("AVHazardTest: stopped (%s)."), Why);
			}
			Unsubscribe();
		}

	private:
		void Unsubscribe()
		{
			if (CaptureHandle.IsValid())
			{
				UGameViewportClient::OnScreenshotCaptured().Remove(CaptureHandle);
				CaptureHandle.Reset();
			}
			if (SavedBlurQuality >= 0)
			{
				if (IConsoleVariable* Blur = IConsoleManager::Get().FindConsoleVariable(TEXT("r.MotionBlurQuality")))
				{
					Blur->Set(SavedBlurQuality, ECVF_SetByConsole);
				}
				SavedBlurQuality = -1;
			}
			Pending.Reset();
			if (EventHandle.IsValid())
			{
				if (UAVEventBus* Bus = Player.IsValid() ? UAVEventBus::Get(Player.Get()) : nullptr)
				{
					Bus->Unsubscribe(EventHandle);
				}
				EventHandle = FAVEventHandle();
			}
		}

		void BuildStages(const FString& Filter)
		{
			Stages.Reset();
			auto Add = [&](FStage S)
			{
				if (Filter.IsEmpty() || Filter.Equals(TEXT("all"), ESearchCase::IgnoreCase))
				{
					Stages.Add(MoveTemp(S));
					return;
				}
				TArray<FString> Names;
				Filter.ParseIntoArray(Names, TEXT(","));
				for (const FString& N : Names)
				{
					if (N.TrimStartAndEnd().Equals(S.Name, ESearchCase::IgnoreCase))
					{
						Stages.Add(MoveTemp(S));
						return;
					}
				}
			};
			// A 28 km column is seen whole from ~25 km (from 6 km the view was all umbrella underside and
			// ash haze, Kanpeki round 3); the ash fall itself is its own stage, under the umbrella.
			// Round 5: from 40 km the 27 km column (top 34 degrees up) and its umbrella, which spreads
			// once the column tops out (~4 min), fit the frame whole; from 25 km the umbrella ran off
			// the top and the view read as a cloud bank.
			Add({TEXT("eruption"), TEXT("Cinder"), TEXT("Ash"), 15.0, TEXT("eruption 0.9 40 1200"), EAVHazardKind::Eruption, 14.0f, 60.0, 410.0,
				{{-12.0, TEXT("warning_countdown")}, {8.0, TEXT("blast")}, {120.0, TEXT("column")}, {400.0, TEXT("column_tall")}}});
			Add({TEXT("ashfall"), TEXT("Cinder"), TEXT("Ash"), 15.0, TEXT("eruption 0.9 6 1200"), EAVHazardKind::Eruption, 25.0f, 60.0, 65.0,
				{{55.0, TEXT("ash_overhead")}}});
			// Every ground stage names a ground material: without one a stage run alone (or first on a
			// body) stayed at the 20 km arrival height and never touched down (Kanpeki round 4).
			// Lava at night from 10 km: the lit underside of the column stands over the horizon.
			Add({TEXT("lava"), TEXT("Cinder"), TEXT("Ash"), 22.0, TEXT("eruption 0.9 10 1200"), EAVHazardKind::Eruption, 8.0f, 40.0, 50.0,
				{{25.0, TEXT("lava_glow_night")}, {45.0, TEXT("lava_glow_night_2")}}});
			Add({TEXT("quake"), TEXT("Cinder"), TEXT("Ash"), 15.0, TEXT("quake 0.8 5"), EAVHazardKind::Quake, -5.0f, 5.0, 14.0,
				{{4.0, TEXT("shaking")}}});
			Add({TEXT("meteors"), TEXT("Cinder"), TEXT("Ash"), 0.0, TEXT("meteors 1.0 0 240"), EAVHazardKind::MeteorShower, 60.0f, 40.0, 60.0,
				{{20.0, TEXT("streaks_overhead")}, {30.0, TEXT("streaks_overhead_2")}, {38.0, TEXT("streaks_overhead_3")}}});
			Add({TEXT("solar"), TEXT("Moon"), TEXT("Regolith"), 12.0, TEXT("solar 0.9 0 300"), EAVHazardKind::SolarStorm, 0.0f, 70.0, 75.0,
				{{65.0, TEXT("radiation_alert")}}, TEXT("meteors 0.9 0 600")});
			Add({TEXT("blizzard"), TEXT("Rime"), TEXT("Snow"), 12.0, TEXT("blizzard 0.8 0 900"), EAVHazardKind::IceStorm, 5.0f, 110.0, 115.0,
				{{30.0, TEXT("snow_starting")}, {105.0, TEXT("blizzard")}}});
			// A ~11 km geyser column fits the frame whole from 12 km.
			Add({TEXT("cryo"), TEXT("Rime"), TEXT("Snow"), 12.0, TEXT("cryo 0.8 12 900"), EAVHazardKind::Eruption, 18.0f, 60.0, 95.0,
				{{30.0, TEXT("cryo_plume")}, {90.0, TEXT("cryo_plume_tall")}}});
			Add({TEXT("haboob"), TEXT("DuneWorld"), TEXT("Sand"), 16.0, TEXT("haboob 0.9 3 900"), EAVHazardKind::Haboob, 6.0f, 60.0, 222.0,
				{{-8.0, TEXT("warning_countdown")}, {15.0, TEXT("wall_rising")}, {60.0, TEXT("wall_coming")}, {130.0, TEXT("wall_close")}, {212.0, TEXT("inside")}}});
			// The storm is 600 km across with a 60 km eye: from inside the 20 km deck it was one dark
			// band (round 4). Seen from 60 km up and 150 km out, looking down 18 degrees at the eye.
			Add({TEXT("superstorm"), TEXT("CloudGiant"), nullptr, 12.0, TEXT("superstorm 0.9 150 900"), EAVHazardKind::Superstorm, -18.0f, 130.0, 135.0,
				{{60.0, TEXT("superstorm")}, {130.0, TEXT("superstorm_2")}}, nullptr, 60000.0});
		}

		void Enter(EPhase P)
		{
			Phase = P;
			PhaseTime = 0.0;
			bFaced = false;
			bTriggered = bPreTriggered = bChecked = bTimeSet = bQuieted = false;
			ShotsTaken = 0;
			GroundedFor = 0.0;
			ShotWaitedFor = 0.0;
		}

		UWorld* World() const { return Player.IsValid() ? Player->GetWorld() : nullptr; }
		const FStage& Stage() const { return Stages[StageIndex]; }

		void Exec(const FString& Cmd) const
		{
			if (GEngine && World())
			{
				UE_LOG(LogAVPlayer, Log, TEXT("AVHazardTest: > %s"), *Cmd);
				GEngine->Exec(World(), *Cmd);
			}
		}

		template <typename T>
		const T* Service() const
		{
			const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(Player.Get());
			return Registry ? Registry->Get<T>() : nullptr;
		}

		AV::DVec3 HereFrameLocal() const
		{
			const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(Player.Get());
			return Frames ? Frames->EngineToFrameLocal(Player->GetActorLocation()) : AV::DVec3{0, 0, 1};
		}

		FName ActiveBody() const
		{
			const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(Player.Get());
			return Frames ? Frames->GetActiveFrameId() : NAME_None;
		}

		bool OnGround() const
		{
			const AAVPlayerCharacter* P = Player.Get();
			return !P->IsSeated() && !P->IsAwaitingGround() && P->GetMoveState() == EAVPlayerMoveState::Grounded;
		}

		FVector CameraLocation() const
		{
			const APlayerController* PC = World() ? World()->GetFirstPlayerController() : nullptr;
			return PC && PC->PlayerCameraManager ? PC->PlayerCameraManager->GetCameraLocation() : Player->GetActorLocation();
		}

		void OnHazard(const FAVHazardEvent& E)
		{
			if (Phase != EPhase::Run || E.Kind != Stage().Kind || E.Phase == EAVHazardPhase::Clear || E.Phase == EAVHazardPhase::Impulse)
			{
				return;
			}
			if (const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(Player.Get()))
			{
				EventAt = Frames->EngineToFrameLocal(E.EnginePosition);
				bEventAt = E.DistanceM > 1.0f; // body-wide events report the camera itself
			}
			UE_LOG(LogAVPlayer, Log, TEXT("AVHazardTest: [%s] event %s, %.1f km away, severity %.2f, %.0f s"), Stage().Name,
				E.Phase == EAVHazardPhase::Warning ? TEXT("WARNING") : TEXT("ONSET"), E.DistanceM / 1000.0f, E.Severity, E.Seconds);
		}

		/** Turn toward the event (or keep the heading) and set the view pitch. */
		void Face(float PitchDeg)
		{
			AAVPlayerCharacter* P = Player.Get();
			const AV::Player::GravityBasis& B = P->GetBodyBasis();
			double YawDeg = 0.0;
			if (bEventAt)
			{
				const AV::DVec3 Here = HereFrameLocal();
				const AV::DVec3 Up = Here.Normalized();
				AV::DVec3 D = EventAt - Here;
				D = D - Up * AV::Dot(D, Up);
				if (D.Length() > 0.1)
				{
					YawDeg = FMath::RadiansToDegrees(FMath::Atan2(AV::Dot(D, B.Right()), AV::Dot(D, B.Forward())));
				}
			}
			const double S = FMath::Max(double(P->GetTuning().LookSensitivity), 1e-3);
			P->AddLookInput(FVector2D(YawDeg / S, (PitchDeg - P->GetViewPitchDegrees()) / S));
		}

		void Shot(const TCHAR* Tag)
		{
			Report(Tag);
			Exec(TEXT("AV.UI.Alerts"));
			if (bShots)
			{
				const FString Name = FPaths::Combine(FPaths::ScreenShotDir(), FString::Printf(TEXT("AVHazardTest_%02d_%s_%s.png"), ++ShotIndex, Stage().Name, Tag));
				Pending.Add({Name, FString(Stage().Name), FString(Tag)});
				FScreenshotRequest::RequestScreenshot(Name, /*bShowUI*/ true, /*bAddFilenameSuffix*/ false);
			}
		}

		// --- Image checks ------------------------------------------------------------------------
		// Regions leave out the HUD: the compass, banners and engine messages on top, the suit panel
		// bottom left and the stat readout on the right.
		static AV::Shot::Region Scene() { return {0.0, 0.25, 0.86, 0.80}; }
		static AV::Shot::Region Sky() { return {0.05, 0.25, 0.85, 0.62}; }
		static AV::Shot::Region Middle() { return {0.15, 0.30, 0.85, 0.80}; }

		struct FPendingShot
		{
			FString File, StageName, Tag;
		};

		struct FShotStats
		{
			double Blown = 0.0, Mean = 0.0, Contrast = 0.0, SkyMean = 0.0, Specks = 0.0, Orange = 0.0;
			int32 Streaks = 0, StreakLongest = 0;
		};

		void OnCaptured(int32 W, int32 H, const TArray<FColor>& Colors)
		{
			if (Pending.Num() == 0 || W <= 0 || H <= 0 || Colors.Num() < W * H)
			{
				return;
			}
			const FPendingShot P = Pending[0];
			Pending.RemoveAt(0);
			TArray<FColor> Px(Colors);
			for (FColor& C : Px)
			{
				C.A = 255;
			}
			const bool bSaved = FImageUtils::SaveImageByExtension(*P.File, FImageView(Px.GetData(), W, H));
			static_assert(sizeof(FColor) == 4, "AVShotMetrics reads 4-byte BGRA pixels");
			const AV::Shot::Image Img{reinterpret_cast<const uint8_t*>(Px.GetData()), W, H};
			FShotStats S;
			S.Blown = AV::Shot::BlownFraction(Img, Scene());
			const AV::Shot::LumaStats M = AV::Shot::Stats(Img, Middle());
			S.Mean = M.Mean;
			S.Contrast = M.Contrast();
			S.SkyMean = AV::Shot::Stats(Img, Sky()).Mean;
			// Streaks anywhere in the sky part of the frame, around the HUD: the one visible streak in
			// round 4 was low in the frame, outside Sky(). Bottom band left of the vitals dial
			// excluded (its ring and text), as is the stats column on the right.
			const AV::Shot::StreakResult Sr = AV::Shot::Streaks(Img, {0.02, 0.24, 0.87, 0.80});
			const AV::Shot::StreakResult Sb = AV::Shot::Streaks(Img, {0.24, 0.80, 0.87, 0.97});
			S.Streaks = Sr.Count + Sb.Count;
			S.StreakLongest = FMath::Max(Sr.Longest, Sb.Longest);
			S.Specks = AV::Shot::DarkSpeckFraction(Img, Scene());
			S.Orange = AV::Shot::OrangeFraction(Img, Scene());
			const FString Key = P.StageName + TEXT("/") + P.Tag;
			Shots.Add(Key, S);
			UE_LOG(LogAVPlayer, Log, TEXT("AVHazardTest: [%s] image %s %dx%d: blown %.2f%%, mean %.0f, contrast %.2f, sky %.0f, streaks %d (longest %d px), dark specks %.2f%%, orange %.2f%%"),
				*Key, bSaved ? TEXT("saved") : TEXT("NOT SAVED"), W, H, 100.0 * S.Blown, S.Mean, S.Contrast, S.SkyMean, S.Streaks, S.StreakLongest, 100.0 * S.Specks, 100.0 * S.Orange);
			ImageChecks(P.StageName, P.Tag, S);
		}

		void ImageChecks(const FString& StageName, const FString& Tag, const FShotStats& S)
		{
			const FString Key = StageName + TEXT("/") + Tag;
			if (Tag == TEXT("before"))
			{
				return;
			}
			const FShotStats* Before = Shots.Find(StageName + TEXT("/before"));
			if (StageName == TEXT("eruption") && Tag != TEXT("warning_countdown"))
			{
				// A daylit ash column is dark grey-brown: no clipped glow (round 2 had a third of the frame).
				Result(Key + TEXT(": not blown out"), S.Blown < 0.03, FString::Printf(TEXT("%.2f%% clipped"), 100.0 * S.Blown));
			}
			if (StageName == TEXT("eruption") && Tag == TEXT("column_tall") && Before)
			{
				// The column and its umbrella must change the view toward the vent.
				const double DMean = FMath::Abs(S.SkyMean - Before->SkyMean) / FMath::Max(1.0, Before->SkyMean);
				Result(Key + TEXT(": column visible against the sky"), DMean > 0.08 || S.Contrast > Before->Contrast + 0.05,
					FString::Printf(TEXT("sky mean %.0f vs %.0f before, contrast %.2f vs %.2f"), S.SkyMean, Before->SkyMean, S.Contrast, Before->Contrast));
			}
			if (StageName == TEXT("lava"))
			{
				Result(Key + TEXT(": lava glow seen"), S.Orange > 0.003, FString::Printf(TEXT("%.2f%% orange"), 100.0 * S.Orange));
				Result(Key + TEXT(": glow not blown out"), S.Blown < 0.08, FString::Printf(TEXT("%.2f%% clipped"), 100.0 * S.Blown));
			}
			if (StageName == TEXT("meteors"))
			{
				MeteorStreakMax = FMath::Max<int64>(MeteorStreakMax, S.StreakLongest);
			}
			auto Changed = [&](const TCHAR* What, double MinChange)
			{
				if (!Before)
				{
					return;
				}
				const double DMean = FMath::Abs(S.SkyMean - Before->SkyMean) / FMath::Max(1.0, Before->SkyMean);
				const double DContrast = FMath::Abs(S.Contrast - Before->Contrast);
				Result(Key + What, DMean > MinChange || DContrast > MinChange,
					FString::Printf(TEXT("sky mean %.0f vs %.0f before, contrast %.2f vs %.2f"), S.SkyMean, Before->SkyMean, S.Contrast, Before->Contrast));
			};
			if (StageName == TEXT("superstorm"))
			{
				Changed(TEXT(": the storm changes the view"), 0.1);
			}
			if (StageName == TEXT("cryo") && Tag == TEXT("cryo_plume_tall"))
			{
				Changed(TEXT(": plume visible"), 0.08);
			}
			if (StageName == TEXT("haboob") && (Tag == TEXT("wall_coming") || Tag == TEXT("wall_close")))
			{
				Result(Key + TEXT(": not blown out"), S.Blown < 0.03, FString::Printf(TEXT("%.2f%% clipped"), 100.0 * S.Blown));
			}
			if (StageName == TEXT("blizzard") && Tag == TEXT("blizzard"))
			{
				// Snow is white or grey against the sky, never black blobs (round 2).
				Result(Key + TEXT(": no dark flakes"), S.Specks < 0.004, FString::Printf(TEXT("%.2f%% dark specks"), 100.0 * S.Specks));
			}
			if (StageName == TEXT("haboob") && Tag == TEXT("inside") && Before)
			{
				// Inside the dust the near field washes out.
				Result(Key + TEXT(": dust veils the view"), S.Contrast < 0.6 * Before->Contrast,
					FString::Printf(TEXT("contrast %.2f vs %.2f before"), S.Contrast, Before->Contrast));
			}
			if (StageName == TEXT("haboob") && Tag == TEXT("wall_close") && Before)
			{
				const double DMean = FMath::Abs(S.SkyMean - Before->SkyMean) / FMath::Max(1.0, Before->SkyMean);
				Result(Key + TEXT(": wall fills the sky"), DMean > 0.08, FString::Printf(TEXT("sky mean %.0f vs %.0f before"), S.SkyMean, Before->SkyMean));
			}
		}

		struct FSnapshot
		{
			FAVHazardSample H;
			FAVHazardVisuals V;
			FAVWeatherSample W;
			float WindMs = 0.0f;
		};

		FSnapshot Sample() const
		{
			FSnapshot S;
			const FVector Cam = CameraLocation();
			if (const IAVHazardQuery* H = Service<IAVHazardQuery>())
			{
				S.H = H->QueryHazards(Cam);
				S.V = H->GetHazardVisuals();
			}
			if (const IAVWeatherQuery* W = Service<IAVWeatherQuery>())
			{
				S.W = W->QueryWeather(Cam);
			}
			if (const IAVEnvironmentQuery* E = Service<IAVEnvironmentQuery>())
			{
				S.WindMs = float(E->QueryEnvironment(Cam).Wind.Size() / AV::MetresToUU);
			}
			return S;
		}

		void Report(const TCHAR* Tag) const
		{
			const FSnapshot S = Sample();
			UE_LOG(LogAVPlayer, Log,
				TEXT("AVHazardTest: [%s/%s] t%+.0f s on %s | lead %s%s %.0f s sev %.2f | PGA %.3f g ash %.2f plume %.2f icing %.2f wind x%.2f meteors %.0f/min rad %.2f mSv/h static %.2f | weather cover %.2f precip %.2f %s dust %.2f vis %.0f m wind %.1f m/s | visuals: %d volumes [%s] streaks %d (born %d) lava lights %d shake %.3f g ground %.2f"),
				Stage().Name, Tag, PhaseTime - TriggerAt, *ActiveBody().ToString(), AV::Hazard::KindLabel(S.H.LeadKind), S.H.bLeadIsWarning ? TEXT(" (warning)") : TEXT(""),
				S.H.LeadSeconds, S.H.LeadSeverity, S.H.QuakePgaG, S.H.Ash, S.H.Plume, S.H.Icing, S.H.WindScale, S.H.MeteorsPerMinute, S.H.RadiationMsvPerHour,
				S.H.RadioInterference, S.W.CloudCover, S.W.Precipitation, S.W.PrecipitationType == EAVPrecipitation::Snow ? TEXT("snow") : (S.W.PrecipitationType == EAVPrecipitation::Rain ? TEXT("rain") : TEXT("none")),
				S.W.Dust, S.W.VisibilityM, S.WindMs, S.V.Volumes, *S.V.Description, S.V.StreaksAlive, S.V.StreaksBorn, S.V.LavaLightsOn, S.V.ShakePgaG, S.V.OnGround);
		}

		void Result(const FString& Name, bool bPass, const FString& Detail)
		{
			Results.Add(FString::Printf(TEXT("%s %s (%s)"), bPass ? TEXT("PASS") : TEXT("FAIL"), *Name, *Detail));
			UE_LOG(LogAVPlayer, Log, TEXT("AVHazardTest: %s %s: %s"), bPass ? TEXT("PASS") : TEXT("FAIL"), *Name, *Detail);
		}

		/** Hold a gas-giant test point: put the player back where the stage started (it falls through air). */
		void HoldAltitude()
		{
			if (UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(Player.Get()))
			{
				Frames->TeleportFocus(FName(Stage().Body), HoldAt);
			}
		}

		void Checks(const FStage& St)
		{
			const FSnapshot S = Sample();
			const FString N = St.Name;
			const bool bLead = S.H.LeadKind == St.Kind;
			if (N == TEXT("eruption"))
			{
				Result(TEXT("eruption: column drawn"), S.V.Volumes >= 1 && S.V.Description.Contains(TEXT("eruption column")), S.V.Description);
				Result(TEXT("eruption: ERUPTION alert"), bLead, AV::Hazard::KindLabel(S.H.LeadKind));
			}
			else if (N == TEXT("ashfall"))
			{
				Result(TEXT("ashfall: ash at the camera 6 km downwind"), S.H.Ash > 0.3f && S.W.Dust > 0.3f, FString::Printf(TEXT("ash %.2f, weather dust %.2f"), S.H.Ash, S.W.Dust));
			}
			else if (N == TEXT("lava"))
			{
				Result(TEXT("lava: glow lights on"), S.V.LavaLightsOn >= 1 && S.V.Volumes >= 1, FString::Printf(TEXT("%d lights, %d volumes"), S.V.LavaLightsOn, S.V.Volumes));
			}
			else if (N == TEXT("quake"))
			{
				Result(TEXT("quake: the ground shakes"), S.V.ShakePgaG > 0.05f && S.H.QuakePgaG > 0.05f && bLead,
					FString::Printf(TEXT("camera %.3f g, ground %.3f g, lead %s"), S.V.ShakePgaG, S.H.QuakePgaG, AV::Hazard::KindLabel(S.H.LeadKind)));
				// 600 m up: no shaking (only the ground shakes), then back down at once.
				const AV::DVec3 Here = HereFrameLocal();
				QuakeGround = Here;
				if (UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(Player.Get()))
				{
					Frames->TeleportFocus(ActiveBody(), Here.Normalized() * (Here.Length() + 600.0));
				}
				bQuakeAloft = true;
				QuakeAloftAt = PhaseTime;
			}
			else if (N == TEXT("meteors"))
			{
				const int32 Born = S.V.StreaksBorn - StreaksAtTrigger;
				Result(TEXT("meteors: streaks drawn"), Born >= 10 && S.H.MeteorsPerMinute > 30.0f, FString::Printf(TEXT("%d streaks in %.0f s, %.0f per minute"), Born, St.CheckAt, S.H.MeteorsPerMinute));
			}
			else if (N == TEXT("solar"))
			{
				Result(TEXT("solar: the storm takes the alert from the meteor shower"), bLead, AV::Hazard::KindLabel(S.H.LeadKind));
				Result(TEXT("solar: radiation on an airless body"), S.H.RadiationMsvPerHour > 20.0f, FString::Printf(TEXT("%.1f mSv/h"), S.H.RadiationMsvPerHour));
				Result(TEXT("solar: radio static"), S.H.RadioInterference > 0.3f, FString::Printf(TEXT("%.2f"), S.H.RadioInterference));
			}
			else if (N == TEXT("blizzard"))
			{
				Result(TEXT("blizzard: snowing hard at the camera"), S.W.Precipitation > 0.5f && S.W.PrecipitationType == EAVPrecipitation::Snow,
					FString::Printf(TEXT("precip %.2f, type %d"), S.W.Precipitation, int32(S.W.PrecipitationType)));
				Result(TEXT("blizzard: icing and stronger wind"), S.H.Icing > 0.3f && S.H.WindScale > 1.5f, FString::Printf(TEXT("icing %.2f, wind x%.2f"), S.H.Icing, S.H.WindScale));
			}
			else if (N == TEXT("cryo"))
			{
				Result(TEXT("cryo: white plume drawn, no lava"), S.V.Description.Contains(TEXT("cryo plume")) && S.V.LavaLightsOn == 0, S.V.Description);
			}
			else if (N == TEXT("haboob"))
			{
				Result(TEXT("haboob: wall drawn and coming"), S.V.Description.Contains(TEXT("haboob wall")), S.V.Description);
			}
			else if (N == TEXT("superstorm"))
			{
				Result(TEXT("superstorm: jets strengthen"), S.H.WindScale > 1.5f && S.WindMs > 1.3f * WindBefore,
					FString::Printf(TEXT("wind x%.2f, %.1f m/s now vs %.1f m/s before"), S.H.WindScale, S.WindMs, WindBefore));
			}
		}

		bool Tick(float Dt)
		{
			AAVPlayerCharacter* P = Player.Get();
			if (!P || !World())
			{
				Handle.Reset();
				Unsubscribe();
				return false;
			}
			PhaseTime += Dt;
			switch (Phase)
			{
			case EPhase::WaitReady:
				if ((OnGround() && PhaseTime > 6.0) || PhaseTime > 120.0)
				{
					Enter(StageIndex < Stages.Num() ? EPhase::Travel : EPhase::Done);
				}
				break;

			case EPhase::Travel:
			{
				const FStage& St = Stage();
				bEventAt = false;
				if (St.Material)
				{
					const bool bOk = P->GotoGround(St.Material, FName(St.Body));
					if (!bOk)
					{
						Result(FString::Printf(TEXT("%s: go to %s on %s"), St.Name, St.Material, St.Body), false, TEXT("GotoGround failed; testing where the player stands"));
					}
				}
				else if (ActiveBody() != FName(St.Body))
				{
					// Air stage (gas giant): AirAltM above the 1-bar level, on the day side's equator.
					const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(P);
					const IAVPlanetSurface* Surface = Registry ? Registry->Get<IAVPlanetSurface>(FName(St.Body)) : nullptr;
					const double R = Surface ? Surface->GetMeanRadius() : 0.0;
					HoldAt = AV::DVec3{1, 0, 0} * (R + St.AirAltM);
					UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(P);
					const bool bOk = R > 0.0 && Frames && Frames->TeleportFocus(FName(St.Body), HoldAt);
					Result(FString::Printf(TEXT("%s: go to %s"), St.Name, St.Body), bOk, FString::Printf(TEXT("radius %.0f km"), R / 1000.0));
				}
				Enter(EPhase::Arrive);
				break;
			}

			case EPhase::Arrive:
			{
				const FStage& St = Stage();
				const bool bAir = St.Material == nullptr && FName(St.Body) == FName(TEXT("CloudGiant"));
				// On the ground for 3 s straight: a landing still in progress smeared shots (round 2).
				GroundedFor = OnGround() ? GroundedFor + Dt : 0.0;
				const bool bReady = bAir ? PhaseTime > 8.0 : (GroundedFor > 3.0 && PhaseTime > 2.0);
				if (bAir && PhaseTime > 1.0 && FMath::Fmod(PhaseTime, 5.0) < Dt)
				{
					HoldAltitude();
				}
				if (bReady && !bTimeSet && St.LocalHour >= 0.0)
				{
					bTimeSet = true;
					TimeSetAt = PhaseTime;
					Exec(FString::Printf(TEXT("AV.Sky.SetTime %.1f"), St.LocalHour));
				}
				// A few seconds for the light, streaming and the weather atlas to settle.
				if ((bReady && (bTimeSet ? PhaseTime > TimeSetAt + 4.0 : PhaseTime > 4.0)) || PhaseTime > 90.0)
				{
					if (!bReady)
					{
						Result(FString::Printf(TEXT("%s: arrive"), St.Name), false, TEXT("no ground contact after 90 s; going on"));
					}
					const FSnapshot S = Sample();
					WindBefore = S.WindMs;
					StreaksAtTrigger = S.V.StreaksBorn;
					Shot(TEXT("before")); // the reference frame for the image checks
					Enter(EPhase::Run);
					TriggerAt = St.PreTrigger ? 3.0 : 0.0;
				}
				break;
			}

			case EPhase::Run:
			{
				const FStage& St = Stage();
				const double Since = PhaseTime - TriggerAt;
				if (!bQuieted)
				{
					// Only what this stage triggers: a natural event (Rime's meteor shower) held the
					// alert through the cryo stage in round 3.
					bQuieted = true;
					Exec(TEXT("AV.Hazards.Clear")); // the previous stage's triggered event (same body)
					Exec(TEXT("AV.Hazards.Quiet 900"));
				}
				if (St.PreTrigger && !bPreTriggered)
				{
					bPreTriggered = true;
					Exec(FString::Printf(TEXT("AV.Hazards.Trigger %s"), St.PreTrigger));
				}
				if (!bTriggered && PhaseTime >= TriggerAt)
				{
					bTriggered = true;
					Exec(FString::Printf(TEXT("AV.Hazards.Trigger %s"), St.Trigger));
					// Forced events warn for 20 s (quakes 3 s): the clock below counts from the onset.
					TriggerAt += St.Kind == EAVHazardKind::Quake ? 3.0 : 20.0;
				}
				if (FName(St.Body) == FName(TEXT("CloudGiant")) && FMath::Fmod(PhaseTime, 5.0) < Dt)
				{
					HoldAltitude();
				}
				// Face the event as soon as its position is known, and again at the onset.
				if (bEventAt && !bFaced)
				{
					bFaced = true;
					Face(St.PitchDeg);
				}
				else if (!bEventAt && !bFaced && bTriggered)
				{
					bFaced = true; // body-wide: just the pitch
					Face(St.PitchDeg);
				}
				if (ShotsTaken < St.Shots.Num() && bTriggered && Since >= St.Shots[ShotsTaken].At)
				{
					// Meteors: wait (up to 8 s) for a streak to be alive, so the frame has one to judge.
					bool bGo = true;
					if (St.Kind == EAVHazardKind::MeteorShower && ShotWaitedFor < 8.0)
					{
						const IAVHazardQuery* Hq = Service<IAVHazardQuery>();
						bGo = !Hq || Hq->GetHazardVisuals().StreaksAlive > 0;
						ShotWaitedFor += bGo ? 0.0 : Dt;
					}
					if (bGo)
					{
						Shot(St.Shots[ShotsTaken].Tag);
						++ShotsTaken;
						ShotWaitedFor = 0.0;
					}
				}
				if (bTriggered && !bChecked && Since >= St.CheckAt)
				{
					bChecked = true;
					Checks(St);
				}
				if (bQuakeAloft && PhaseTime > QuakeAloftAt + 1.5)
				{
					const FSnapshot S = Sample();
					Result(TEXT("quake: no shaking 600 m up"), S.V.ShakePgaG < 0.01f && S.V.OnGround < 0.05f,
						FString::Printf(TEXT("camera %.3f g, on-ground %.2f"), S.V.ShakePgaG, S.V.OnGround));
					if (UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(P))
					{
						Frames->TeleportFocus(ActiveBody(), QuakeGround.Normalized() * (QuakeGround.Length() + 1.0));
					}
					bQuakeAloft = false;
				}
				// The haboob countdown must show during the warning.
				if (St.Kind == EAVHazardKind::Haboob && !bCountdownChecked && bTriggered && Since > -10.0 && Since < -4.0)
				{
					bCountdownChecked = true;
					Exec(TEXT("AV.UI.Alerts")); // the banner itself, as the HUD has it
					const FSnapshot S = Sample();
					Result(TEXT("haboob: countdown during the warning"), S.H.LeadKind == EAVHazardKind::Haboob && S.H.bLeadIsWarning && S.H.LeadSeconds > 1.0f,
						FString::Printf(TEXT("lead %s, warning %d, %.0f s"), AV::Hazard::KindLabel(S.H.LeadKind), S.H.bLeadIsWarning ? 1 : 0, S.H.LeadSeconds));
				}
				if (St.Kind == EAVHazardKind::Haboob && !bInsideChecked && bTriggered && Since > 215.0)
				{
					bInsideChecked = true;
					const FSnapshot S = Sample();
					Result(TEXT("haboob: inside the dust"), S.W.Dust > 0.5f && S.W.VisibilityM < 3000.0f, FString::Printf(TEXT("dust %.2f, visibility %.0f m"), S.W.Dust, S.W.VisibilityM));
				}
				if (bTriggered && Since >= St.EndAt)
				{
					if (St.Kind == EAVHazardKind::MeteorShower && bShots)
					{
						Result(TEXT("meteors: a streak visible in the shots"), MeteorStreakMax >= 18,
							FString::Printf(TEXT("longest streak %lld px"), MeteorStreakMax));
					}
					bCountdownChecked = bInsideChecked = false;
					++StageIndex;
					Enter(StageIndex < Stages.Num() ? EPhase::Travel : EPhase::Done);
				}
				break;
			}

			case EPhase::Done:
			{
				int32 Fails = 0;
				for (const FString& R : Results)
				{
					Fails += R.StartsWith(TEXT("FAIL")) ? 1 : 0;
				}
				UE_LOG(LogAVPlayer, Log, TEXT("AVHazardTest: finished, %d screenshots, %d of %d checks failed:"), ShotIndex, Fails, Results.Num());
				for (const FString& R : Results)
				{
					UE_LOG(LogAVPlayer, Log, TEXT("AVHazardTest:   %s"), *R);
				}
				Exec(TEXT("AV.Hazards.Quiet 0"));
				Exec(TEXT("AV.Player.GotoGround Grass HomePlanet"));
				Handle.Reset();
				Unsubscribe();
				return false;
			}
			}
			return true;
		}

		TWeakObjectPtr<AAVPlayerCharacter> Player;
		FTSTicker::FDelegateHandle Handle;
		FAVEventHandle EventHandle;
		TArray<FStage> Stages;
		int32 StageIndex = 0;
		bool bShots = true;
		EPhase Phase = EPhase::Done;
		double PhaseTime = 0.0;
		double TriggerAt = 0.0;
		double TimeSetAt = 0.0;
		bool bFaced = false, bTriggered = false, bPreTriggered = false, bChecked = false, bTimeSet = false;
		bool bCountdownChecked = false, bInsideChecked = false, bQuieted = false;
		int32 ShotsTaken = 0;
		int32 ShotIndex = 0;
		TArray<FString> Results;

		AV::DVec3 EventAt{0, 0, 1};
		bool bEventAt = false;
		AV::DVec3 HoldAt{1, 0, 0};
		AV::DVec3 QuakeGround{0, 0, 1};
		bool bQuakeAloft = false;
		double QuakeAloftAt = 0.0;
		float WindBefore = 0.0f;
		int32 StreaksAtTrigger = 0;
		FDelegateHandle CaptureHandle;
		int32 SavedBlurQuality = -1;
		TArray<FPendingShot> Pending;
		TMap<FString, FShotStats> Shots;
		int64 MeteorStreakMax = 0;
		double ShotWaitedFor = 0.0;
		double GroundedFor = 0.0;
	};
	FHazardTest GHazardTest;
}

static FAutoConsoleCommandWithWorldAndArgs GAVHazardsSelfTestCmd(
	TEXT("AV.Hazards.SelfTest"),
	TEXT("AV.Hazards.SelfTest [Stages=all | eruption,ashfall,lava,quake,meteors,solar,blizzard,cryo,haboob,superstorm] [Shots=1] | stop — scripted tour of the disasters with screenshots and PASS/FAIL checks (no input needed)."),
	FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
	{
		using namespace AVHazardTestPrivate;
		if (Args.Num() > 0 && Args[0].Equals(TEXT("stop"), ESearchCase::IgnoreCase))
		{
			GHazardTest.Stop(TEXT("asked"));
			return;
		}
		APlayerController* PC = World ? World->GetFirstPlayerController() : nullptr;
		AAVPlayerCharacter* Player = PC ? Cast<AAVPlayerCharacter>(PC->GetPawn()) : nullptr;
		if (!Player)
		{
			UE_LOG(LogAVPlayer, Warning, TEXT("AVHazardTest: no AetherVoxel player pawn (on foot)."));
			return;
		}
		GHazardTest.Start(Player, Args.Num() > 0 ? Args[0] : FString(TEXT("all")), Args.Num() > 1 ? FCString::Atoi(*Args[1]) != 0 : true);
	}));
