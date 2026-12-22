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
		float PitchDeg;          // view pitch once turned toward the event; AutoPitch = aim at the subject's middle
		double CheckAt;          // seconds after the trigger for the checks
		double EndAt;            // seconds after the trigger to move on
		TArray<FShotAt> Shots;
		const TCHAR* PreTrigger = nullptr; // optional AV.Hazards.Trigger arguments fired 3 s before
		double AirAltM = 20000.0;          // air stages: height above the gas giant's 1-bar level
	};

	/** PitchDeg value: aim yaw and pitch at the middle of the stage's subject (column, plume, eye). */
	static constexpr float AutoPitch = 1000.0f;

	/** Shot variants: the normal frame, the same view with AV.Hazards.DebugPaint, and with meshes. */
	enum class EShotVariant : uint8 { Normal, Paint, Mesh };

	/** One step of the variant sequence after a shot: a console command or a shot, Delay after the previous step. */
	struct FAction
	{
		double Delay = 0.0;
		FString Cmd;
		FString ShotTag;
		EShotVariant Variant = EShotVariant::Normal;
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
			NormalFrames.Reset();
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
			if (bDebugDirty)
			{
				bDebugDirty = false;
				Exec(TEXT("AV.Hazards.DebugPaint 0"));
				Exec(TEXT("AV.Hazards.CloudVolumes 1"));
			}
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
			Add({TEXT("eruption"), TEXT("Cinder"), TEXT("Ash"), 15.0, TEXT("eruption 0.9 40 1200"), EAVHazardKind::Eruption, AutoPitch, 60.0, 410.0,
				{{-12.0, TEXT("warning_countdown")}, {8.0, TEXT("blast")}, {120.0, TEXT("column")}, {400.0, TEXT("column_tall")}}});
			Add({TEXT("ashfall"), TEXT("Cinder"), TEXT("Ash"), 15.0, TEXT("eruption 0.9 6 1200"), EAVHazardKind::Eruption, 25.0f, 60.0, 65.0,
				{{55.0, TEXT("ash_overhead")}}});
			// Every ground stage names a ground material: without one a stage run alone (or first on a
			// body) stayed at the 20 km arrival height and never touched down (Kanpeki round 4).
			// Lava at night from 10 km: the lit underside of the column stands over the horizon.
			Add({TEXT("lava"), TEXT("Cinder"), TEXT("Ash"), 22.0, TEXT("eruption 0.9 10 1200"), EAVHazardKind::Eruption, AutoPitch, 40.0, 50.0,
				{{25.0, TEXT("lava_glow_night")}, {45.0, TEXT("lava_glow_night_2")}}});
			Add({TEXT("quake"), TEXT("Cinder"), TEXT("Ash"), 15.0, TEXT("quake 0.8 5"), EAVHazardKind::Quake, -5.0f, 5.0, 14.0,
				{{4.0, TEXT("shaking")}}});
			// Pitch 45 covers elevations 15-75 degrees, where nearly all streaks burn (80-110 km up,
			// 30-250 km out); each shot waits for a streak in the frame at its brightest.
			Add({TEXT("meteors"), TEXT("Cinder"), TEXT("Ash"), 0.0, TEXT("meteors 1.0 0 240"), EAVHazardKind::MeteorShower, 45.0f, 40.0, 75.0,
				{{15.0, TEXT("streaks_overhead")}, {30.0, TEXT("streaks_overhead_2")}, {45.0, TEXT("streaks_overhead_3")}}});
			Add({TEXT("solar"), TEXT("Moon"), TEXT("Regolith"), 12.0, TEXT("solar 0.9 0 300"), EAVHazardKind::SolarStorm, 0.0f, 70.0, 75.0,
				{{65.0, TEXT("radiation_alert")}}, TEXT("meteors 0.9 0 600")});
			Add({TEXT("blizzard"), TEXT("Rime"), TEXT("Snow"), 12.0, TEXT("blizzard 0.8 0 900"), EAVHazardKind::IceStorm, 5.0f, 110.0, 115.0,
				{{30.0, TEXT("snow_starting")}, {105.0, TEXT("blizzard")}}});
			// A ~11 km geyser column fits the frame whole from 12 km.
			Add({TEXT("cryo"), TEXT("Rime"), TEXT("Snow"), 12.0, TEXT("cryo 0.8 12 900"), EAVHazardKind::Eruption, AutoPitch, 60.0, 95.0,
				{{30.0, TEXT("cryo_plume")}, {90.0, TEXT("cryo_plume_tall")}}});
			Add({TEXT("haboob"), TEXT("DuneWorld"), TEXT("Sand"), 16.0, TEXT("haboob 0.9 3 900"), EAVHazardKind::Haboob, 6.0f, 60.0, 222.0,
				{{-8.0, TEXT("warning_countdown")}, {15.0, TEXT("wall_rising")}, {60.0, TEXT("wall_coming")}, {130.0, TEXT("wall_close")}, {212.0, TEXT("inside")}}});
			// The storm is 600 km across with a 60 km eye: from inside the 20 km deck it was one dark
			// band (round 4). Seen from 60 km up and 150 km out, looking down 18 degrees at the eye.
			Add({TEXT("superstorm"), TEXT("CloudGiant"), nullptr, 12.0, TEXT("superstorm 0.9 150 900"), EAVHazardKind::Superstorm, AutoPitch, 130.0, 135.0,
				{{60.0, TEXT("superstorm")}, {130.0, TEXT("superstorm_2")}}, nullptr, 60000.0});
		}

		void Enter(EPhase P)
		{
			Phase = P;
			PhaseTime = 0.0;
			bFaced = false;
			bAimLogged = false;
			Actions.Reset();
			ActionClock = 0.0;
			if (bDebugDirty)
			{
				// A stage ended mid-sequence: never leave the paint or the meshes on.
				bDebugDirty = false;
				Exec(TEXT("AV.Hazards.DebugPaint 0"));
				Exec(TEXT("AV.Hazards.CloudVolumes 1"));
			}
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

		/** Set the view pitch only (body-wide events, or before the subject is drawn). */
		void SetPitch(float PitchDeg)
		{
			AAVPlayerCharacter* P = Player.Get();
			const double S = FMath::Max(double(P->GetTuning().LookSensitivity), 1e-3);
			P->AddLookInput(FVector2D(0.0, (PitchDeg - P->GetViewPitchDegrees()) / S));
		}

		FAVHazardVisuals Visuals() const
		{
			const IAVHazardQuery* H = Service<IAVHazardQuery>();
			return H ? H->GetHazardVisuals() : FAVHazardVisuals();
		}

		/**
		 * The markers that make up the stage's subject: the nearest column (with its umbrella and
		 * vent, which follow it in the list), cryo plume, storm eye or haboob. Empty for body-wide
		 * events and before the subject is drawn.
		 */
		TArray<FAVHazardMarker> Subject(const FAVHazardVisuals& V) const
		{
			TArray<FAVHazardMarker> Out;
			const FString N = Stage().Name;
			const TCHAR* Head = (N == TEXT("eruption") || N == TEXT("ashfall") || N == TEXT("lava")) ? TEXT("column")
				: N == TEXT("cryo") ? TEXT("cryo plume") : N == TEXT("superstorm") ? TEXT("storm eye") : N == TEXT("haboob") ? TEXT("haboob") : nullptr;
			if (!Head)
			{
				return Out;
			}
			const FVector Cam = CameraLocation();
			int32 Best = -1;
			double BestD = 1.0e300;
			for (int32 I = 0; I < V.Markers.Num(); ++I)
			{
				const double D = FVector::Dist(Cam, V.Markers[I].EngineBase);
				if (V.Markers[I].Label == Head && D < BestD)
				{
					BestD = D;
					Best = I;
				}
			}
			if (Best < 0)
			{
				return Out;
			}
			Out.Add(V.Markers[Best]);
			for (int32 I = Best + 1; I < V.Markers.Num() && (V.Markers[I].Label == TEXT("umbrella") || V.Markers[I].Label == TEXT("vent")); ++I)
			{
				Out.Add(V.Markers[I]);
			}
			return Out;
		}

		/** What the camera should look at: the column's middle, the vent's lowest 3 km (lava), the eye. */
		bool AimPoint(const TArray<FAVHazardMarker>& Subj, FVector& Out) const
		{
			if (Subj.Num() == 0)
			{
				return false;
			}
			const FAVHazardMarker& M = Subj[0];
			const FString N = Stage().Name;
			if (N == TEXT("lava"))
			{
				Out = M.EngineBase + (M.EngineTop - M.EngineBase).GetSafeNormal() * (1500.0 * AV::MetresToUU);
			}
			else if (N == TEXT("superstorm"))
			{
				Out = M.EngineTop; // the eye at the top of the deck
			}
			else if (N == TEXT("haboob"))
			{
				Out = M.EngineBase;
			}
			else
			{
				Out = 0.5 * (M.EngineBase + M.EngineTop);
			}
			return true;
		}

		FVector LocalUp() const
		{
			const AV::DVec3 U = HereFrameLocal().Normalized();
			return FVector(U.X, U.Y, U.Z); // frame-local axes are engine axes (rebases only translate)
		}

		/**
		 * Turn the view toward Target (yaw; pitch too when PitchDeg is AutoPitch), measured from the
		 * camera's actual rotation every tick, so it converges whatever the look input does (round 5:
		 * a one-shot turn ran a frame before the event's position was known and never turned).
		 * Returns the remaining error, degrees.
		 */
		double AimAt(const FVector& Target, float PitchDeg)
		{
			AAVPlayerCharacter* P = Player.Get();
			const APlayerController* PC = World() ? World()->GetFirstPlayerController() : nullptr;
			if (!PC || !PC->PlayerCameraManager)
			{
				return 0.0;
			}
			const FVector Up = LocalUp();
			const FVector D = (Target - PC->PlayerCameraManager->GetCameraLocation()).GetSafeNormal();
			const FVector F = PC->PlayerCameraManager->GetCameraRotation().Vector();
			const FVector Fh = (F - Up * FVector::DotProduct(F, Up)).GetSafeNormal();
			const FVector Dh = (D - Up * FVector::DotProduct(D, Up)).GetSafeNormal();
			const FVector Right = FVector::CrossProduct(Up, Fh); // UE is left-handed: Up x Forward = Right
			const double YawErr = FMath::RadiansToDegrees(FMath::Atan2(FVector::DotProduct(Dh, Right), FVector::DotProduct(Dh, Fh)));
			const double Want = PitchDeg >= AutoPitch ? FMath::Clamp(FMath::RadiansToDegrees(FMath::Asin(FMath::Clamp(FVector::DotProduct(D, Up), -1.0, 1.0))), -70.0, 70.0) : double(PitchDeg);
			const double PitchErr = Want - P->GetViewPitchDegrees();
			if (FMath::Abs(YawErr) > 0.2 || FMath::Abs(PitchErr) > 0.2)
			{
				const double S = FMath::Max(double(P->GetTuning().LookSensitivity), 1e-3);
				P->AddLookInput(FVector2D(YawErr / S, PitchErr / S));
			}
			return FMath::Max(FMath::Abs(YawErr), FMath::Abs(PitchErr));
		}

		// --- Where things are on screen ------------------------------------------------------------

		struct FProj
		{
			bool bFront = false;
			double X = 0.0, Y = 0.0; // fractions of the viewport
		};

		FProj Project(const FVector& P) const
		{
			FProj R;
			const APlayerController* PC = World() ? World()->GetFirstPlayerController() : nullptr;
			int32 Vx = 0, Vy = 0;
			FVector2D S(0.0, 0.0);
			if (PC)
			{
				PC->GetViewportSize(Vx, Vy);
				R.bFront = PC->ProjectWorldLocationToScreen(P, S, false);
			}
			if (Vx > 0 && Vy > 0)
			{
				R.X = S.X / Vx;
				R.Y = S.Y / Vy;
			}
			return R;
		}

		static bool InFrame(const FProj& P) { return P.bFront && P.X >= 0.0 && P.X <= 1.0 && P.Y >= 0.0 && P.Y <= 1.0; }

		/** Above the geometric horizon of the camera's ground sphere (terrain relief is not counted). */
		bool AboveHorizon(const FVector& P) const
		{
			const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(Player.Get());
			if (!Frames)
			{
				return true;
			}
			const AV::DVec3 C = Frames->EngineToFrameLocal(CameraLocation());
			const AV::DVec3 Q = Frames->EngineToFrameLocal(P);
			const double Rg = HereFrameLocal().Length() - 1.0;
			const AV::DVec3 Dv = Q - C;
			const double A = AV::Dot(Dv, Dv), B = 2.0 * AV::Dot(C, Dv), Cc = AV::Dot(C, C) - Rg * Rg;
			const double Disc = B * B - 4.0 * A * Cc;
			if (A <= 0.0 || Disc <= 0.0)
			{
				return true;
			}
			const double T1 = (-B - FMath::Sqrt(Disc)) / (2.0 * A);
			return !(T1 > 1e-6 && T1 < 1.0 - 1e-6);
		}

		/** Screen box (fractions) of a marker: its base-to-top segment, widened by its radius. */
		struct FBox
		{
			bool bValid = false;
			double X0 = 1.0, Y0 = 1.0, X1 = 0.0, Y1 = 0.0;
			void Add(const FProj& P)
			{
				if (!P.bFront)
				{
					return;
				}
				bValid = true;
				X0 = FMath::Min(X0, P.X); Y0 = FMath::Min(Y0, P.Y); X1 = FMath::Max(X1, P.X); Y1 = FMath::Max(Y1, P.Y);
			}
			void Add(const FBox& B)
			{
				if (B.bValid)
				{
					bValid = true;
					X0 = FMath::Min(X0, B.X0); Y0 = FMath::Min(Y0, B.Y0); X1 = FMath::Max(X1, B.X1); Y1 = FMath::Max(Y1, B.Y1);
				}
			}
			FBox Padded(double Px, double Py) const
			{
				FBox B = *this;
				B.X0 -= Px; B.Y0 -= Py; B.X1 += Px; B.Y1 += Py;
				return B;
			}
			AV::Shot::Region Region() const
			{
				return {FMath::Clamp(X0, 0.0, 1.0), FMath::Clamp(Y0, 0.0, 1.0), FMath::Clamp(X1, 0.0, 1.0), FMath::Clamp(Y1, 0.0, 1.0)};
			}
			bool OnScreen() const { return bValid && X1 > 0.0 && X0 < 1.0 && Y1 > 0.0 && Y0 < 1.0; }
		};

		FBox MarkerBox(const FAVHazardMarker& M, const FVector& Base, const FVector& Top) const
		{
			FBox B;
			// A cylinder around the marker's axis, sampled all round: a wide flat element seen obliquely
			// (the storm's eyewall) spreads vertically on screen, which a camera-right-only width missed
			// (Kanpeki round 7: the painted ring fell outside the box).
			FVector Axis = (Top - Base).GetSafeNormal();
			if (Axis.IsNearlyZero())
			{
				Axis = LocalUp();
			}
			const FVector E1 = FVector::CrossProduct(Axis, FMath::Abs(Axis.Z) < 0.9 ? FVector::UpVector : FVector::ForwardVector).GetSafeNormal();
			const FVector E2 = FVector::CrossProduct(Axis, E1);
			const double Rr = double(M.RadiusM) * AV::MetresToUU;
			for (int32 K = 0; K <= 8; ++K)
			{
				const FVector Q = FMath::Lerp(Base, Top, K / 8.0);
				B.Add(Project(Q));
				for (int32 A = 0; A < 8 && Rr > 0.0; ++A)
				{
					const double Ang = A * (UE_DOUBLE_PI / 4.0);
					B.Add(Project(Q + (E1 * FMath::Cos(Ang) + E2 * FMath::Sin(Ang)) * Rr));
				}
			}
			return B;
		}

		/** Logs every marker's place on screen; returns the subject's box (lava: the vent's lowest 3 km). */
		FBox LogMarkers(const TCHAR* Tag, const FAVHazardVisuals& V, const TArray<FAVHazardMarker>& Subj, FAVHazardMarker* OutMeteor) const
		{
			int32 Vx = 0, Vy = 0;
			if (const APlayerController* PC = World() ? World()->GetFirstPlayerController() : nullptr)
			{
				PC->GetViewportSize(Vx, Vy);
			}
			const FVector Cam = CameraLocation();
			double BestMeteor = -1.0;
			for (const FAVHazardMarker& M : V.Markers)
			{
				const FProj Pb = Project(M.EngineBase), Pt = Project(M.EngineTop);
				const FBox B = MarkerBox(M, M.EngineBase, M.EngineTop);
				int32 Above = 0;
				for (int32 K = 0; K <= 8; ++K)
				{
					Above += AboveHorizon(FMath::Lerp(M.EngineBase, M.EngineTop, K / 8.0)) ? 1 : 0;
				}
				const double HeightPx = FMath::Sqrt(FMath::Square((Pt.X - Pb.X) * Vx) + FMath::Square((Pt.Y - Pb.Y) * Vy));
				UE_LOG(LogAVPlayer, Log, TEXT("AVHazardTest: [%s/%s] marker %s%s %.1f km: base (%.3f, %.3f)%s top (%.3f, %.3f)%s, %.0f px long, box %.3f-%.3f x %.3f-%.3f (%.0f x %.0f px), %s, %d/9 above the horizon%s"),
					Stage().Name, Tag, *M.Label, M.bCloudPass ? TEXT(" [cloud pass]") : TEXT(""), FVector::Dist(Cam, M.EngineBase) / AV::MetresToUU / 1000.0,
					Pb.X, Pb.Y, Pb.bFront ? TEXT("") : TEXT(" behind"), Pt.X, Pt.Y, Pt.bFront ? TEXT("") : TEXT(" behind"), HeightPx,
					B.X0, B.X1, B.Y0, B.Y1, (B.X1 - B.X0) * Vx, (B.Y1 - B.Y0) * Vy, B.OnScreen() ? TEXT("IN FRAME") : TEXT("OUT OF FRAME"), Above,
					M.Age01 >= 0.0f ? *FString::Printf(TEXT(", age %.2f, brightness %.1f"), M.Age01, M.Brightness) : TEXT(""));
				// The meteor to judge: in frame, nearest its brightest moment (age 0.5), brightest.
				if (OutMeteor && M.Label == TEXT("meteor") && InFrame(Pb) && InFrame(Pt))
				{
					const double Score = M.Brightness * FMath::Sin(UE_DOUBLE_PI * FMath::Clamp(double(M.Age01), 0.0, 1.0));
					if (Score > BestMeteor)
					{
						BestMeteor = Score;
						*OutMeteor = M;
					}
				}
			}
			FBox Box;
			if (Subj.Num() > 0 && FString(Stage().Name) == TEXT("lava"))
			{
				const FAVHazardMarker& M = Subj[0];
				const FVector Up = (M.EngineTop - M.EngineBase).GetSafeNormal();
				FAVHazardMarker Vent = M;
				Vent.RadiusM = 2000.0f;
				Box = MarkerBox(Vent, M.EngineBase, M.EngineBase + Up * (3000.0 * AV::MetresToUU));
			}
			else
			{
				for (const FAVHazardMarker& M : Subj)
				{
					Box.Add(MarkerBox(M, M.EngineBase, M.EngineTop));
				}
			}
			if (Subj.Num() > 0)
			{
				UE_LOG(LogAVPlayer, Log, TEXT("AVHazardTest: [%s/%s] subject %s box %.3f-%.3f x %.3f-%.3f, %s"), Stage().Name, Tag, *Subj[0].Label,
					Box.X0, Box.X1, Box.Y0, Box.Y1, Box.OnScreen() ? TEXT("in frame") : TEXT("NOT IN FRAME"));
			}
			return Box;
		}

		/** A meteor in the frame near its brightest (age 0.3-0.7), or false. */
		bool MeteorReady() const
		{
			const FAVHazardVisuals V = Visuals();
			for (const FAVHazardMarker& M : V.Markers)
			{
				if (M.Label == TEXT("meteor") && M.Age01 > 0.3f && M.Age01 < 0.7f && InFrame(Project(M.EngineBase)) && InFrame(Project(M.EngineTop)))
				{
					return true;
				}
			}
			return false;
		}

		void Shot(const TCHAR* Tag, EShotVariant Variant = EShotVariant::Normal)
		{
			Report(Tag);
			Exec(TEXT("AV.UI.Alerts"));
			const FAVHazardVisuals V = Visuals();
			FAVHazardMarker Meteor;
			const TArray<FAVHazardMarker> Subj = Subject(V);
			const FBox Box = LogMarkers(Tag, V, Subj, &Meteor);
			if (bShots)
			{
				const FString Name = FPaths::Combine(FPaths::ScreenShotDir(), FString::Printf(TEXT("AVHazardTest_%02d_%s_%s.png"), ++ShotIndex, Stage().Name, Tag));
				FPendingShot Ps{Name, FString(Stage().Name), FString(Tag)};
				Ps.Variant = Variant;
				Ps.Box = Box;
				Ps.bSubjectCloud = Subj.Num() == 0 || Subj[0].bCloudPass;
				if (!Meteor.Label.IsEmpty())
				{
					// The streak to judge, padded ~1.5% (it moves for a frame before the capture).
					FBox Mb;
					Mb.Add(Project(Meteor.EngineBase));
					Mb.Add(Project(Meteor.EngineTop));
					int32 Vx = 0, Vy = 0;
					if (const APlayerController* PC = World()->GetFirstPlayerController())
					{
						PC->GetViewportSize(Vx, Vy);
					}
					Ps.MeteorLenPx = FMath::Sqrt(FMath::Square((Mb.X1 - Mb.X0) * Vx) + FMath::Square((Mb.Y1 - Mb.Y0) * Vy));
					Ps.Box = Mb.Padded(0.015, 0.025);
				}
				Pending.Add(Ps);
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
			EShotVariant Variant = EShotVariant::Normal;
			FBox Box;                  // the subject (or the meteor) on screen, when known
			double MeteorLenPx = 0.0;  // the judged meteor's projected length
			bool bSubjectCloud = true; // the subject is drawn by the cloud pass (paint applies), not as a mesh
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
			if (P.Variant == EShotVariant::Normal)
			{
				ImageChecks(P.StageName, P.Tag, S);
			}
			BoxChecks(P, Img, Px);
		}

		/**
		 * Checks on the subject's own pixels, from its projected box: the paint frame must be painted
		 * inside the box, and the normal frame must differ inside the paint mask from around it.
		 */
		void BoxChecks(const FPendingShot& P, const AV::Shot::Image& Img, const TArray<FColor>& Px)
		{
			const FString Base = P.Variant == EShotVariant::Normal ? P.Tag : P.Tag.LeftChop(P.Variant == EShotVariant::Paint ? 6 : 5);
			const FString Key = P.StageName + TEXT("/") + Base;
			const AV::Shot::Region Box = P.Box.Region();
			const AV::Shot::Region Around = P.Box.Padded(FMath::Max(0.05, 0.5 * (P.Box.X1 - P.Box.X0)), FMath::Max(0.05, 0.5 * (P.Box.Y1 - P.Box.Y0))).Region();
			if (P.Variant == EShotVariant::Normal && (P.StageName == TEXT("cryo") || P.StageName == TEXT("eruption"))
				&& P.Tag != TEXT("before") && P.Tag != TEXT("warning_countdown") && P.Tag != TEXT("blast"))
			{
				// The banner as drawn (red text under the compass), not only the alert list (round 7:
				// CRYOVOLCANO was listed but no screenshot showed it).
				const double Red = AV::Shot::WarningRedFraction(Img, {0.3, 0.10, 0.7, 0.18});
				Result(Key + TEXT(": warning banner drawn"), Red >= 0.005, FString::Printf(TEXT("%.2f%% banner-red pixels under the compass"), 100.0 * Red));
			}
			if (P.StageName == TEXT("meteors") && P.Variant == EShotVariant::Normal && P.Tag != TEXT("before"))
			{
				if (P.MeteorLenPx <= 0.0)
				{
					Result(Key + TEXT(": a live meteor in the frame at the shot"), false, TEXT("none in frame; see the marker lines"));
					return;
				}
				// Inside its own small box any bright component counts: a streak with a bloomed head is
				// a short fat dash, which the elongation test (meant for the whole star field) dropped
				// (0 px on three plainly visible streaks, Kanpeki round 6; checked on those frames).
				const AV::Shot::StreakResult Sr = AV::Shot::Streaks(Img, Box, 24.0, 4, false);
				const double Need = FMath::Min(18.0, 0.6 * P.MeteorLenPx);
				MeteorStreakMax = FMath::Max<int64>(MeteorStreakMax, Sr.Longest);
				Result(Key + TEXT(": the meteor shows where it is drawn"), Sr.Longest >= Need,
					FString::Printf(TEXT("longest streak %d px in its box, projected length %.0f px, need %.0f"), Sr.Longest, P.MeteorLenPx, Need));
				return;
			}
			if (!P.Box.bValid)
			{
				return;
			}
			const double BoxPx = (P.Box.X1 - P.Box.X0) * Img.W * (P.Box.Y1 - P.Box.Y0) * Img.H;
			if (BoxPx < 1600.0)
			{
				UE_LOG(LogAVPlayer, Log, TEXT("AVHazardTest: [%s] subject box only %.0f px: too small to judge (no check)"), *Key, BoxPx);
				return;
			}
			if (!P.bSubjectCloud)
			{
				// A mesh subject (cryo plumes by default) is not painted: judge its box against the ring.
				if (P.Variant == EShotVariant::Normal)
				{
					const AV::Shot::SplitResult Mb = AV::Shot::SplitBoxRing(Img, Box, Around);
					Result(Key + TEXT(": visible in its box (mesh)"), Mb.Difference() >= 0.08,
						FString::Printf(TEXT("mean luma %.0f in the box vs %.0f around it (%.0f%% apart)"), Mb.MeanIn, Mb.MeanOut, 100.0 * Mb.Difference()));
				}
				return;
			}
			if (P.Variant == EShotVariant::Paint)
			{
				const double InBox = AV::Shot::PaintFraction(Img, Box);
				const double All = AV::Shot::PaintFraction(Img, {0.0, 0.0, 1.0, 1.0});
				Result(Key + TEXT(": drawn inside its projected box (debug paint)"), InBox >= 0.02,
					FString::Printf(TEXT("%.1f%% of the box painted, %.2f%% of the frame"), 100.0 * InBox, 100.0 * All));
				if (const TArray<FColor>* Normal = NormalFrames.Find(Key))
				{
					if (Normal->Num() == Px.Num())
					{
						const AV::Shot::Image NImg{reinterpret_cast<const uint8_t*>(Normal->GetData()), Img.W, Img.H};
						const AV::Shot::SplitResult Sp = AV::Shot::SplitByPaint(NImg, Img, Around);
						// Or a step at the silhouette's edge: against cumulus of the same mean brightness
						// the column read 95 vs 96 (round 7). Tested on the round-6 frames: 6.4-24 luma
						// levels on real silhouettes, at most 4.4 with the mask on an unrelated frame.
						long long EdgeN = 0;
						const double Edge = AV::Shot::EdgeStep(NImg, Img, Around, FMath::Max(1, Img.W / 530), &EdgeN);
						Result(Key + TEXT(": visible where it is drawn"), Sp.NIn >= 150 && (Sp.Difference() >= 0.08 || (EdgeN >= 100 && Edge >= 6.0)),
							FString::Printf(TEXT("normal frame: mean luma %.0f on the %lld painted pixels vs %.0f around them (%.0f%% apart); edge step %.1f over %lld"),
								Sp.MeanIn, Sp.NIn, Sp.MeanOut, 100.0 * Sp.Difference(), Edge, EdgeN));
					}
				}
				return;
			}
			const AV::Shot::SplitResult Br = AV::Shot::SplitBoxRing(Img, Box, Around);
			UE_LOG(LogAVPlayer, Log, TEXT("AVHazardTest: [%s] %s box: mean %.0f vs ring %.0f (%.0f%% apart), orange %.2f%% in the box"),
				*Key, P.Variant == EShotVariant::Mesh ? TEXT("MESH") : TEXT("cloud pass"), Br.MeanIn, Br.MeanOut, 100.0 * Br.Difference(), 100.0 * AV::Shot::OrangeFraction(Img, Box));
			if (P.Variant == EShotVariant::Normal)
			{
				NormalFrames.Add(Key, Px);
				if (P.StageName == TEXT("lava"))
				{
					Result(Key + TEXT(": lava glow at the vent"), AV::Shot::OrangeFraction(Img, Box) >= 0.02,
						FString::Printf(TEXT("%.2f%% orange in the vent box"), 100.0 * AV::Shot::OrangeFraction(Img, Box)));
				}
			}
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
			// Whether the column, plume and storm show is judged on their own pixels (BoxChecks): the
			// whole-sky comparisons here passed on cloud contrast with the column out of view (round 5).
			if (StageName == TEXT("lava"))
			{
				Result(Key + TEXT(": lava glow seen"), S.Orange > 0.003, FString::Printf(TEXT("%.2f%% orange"), 100.0 * S.Orange));
				Result(Key + TEXT(": glow not blown out"), S.Blown < 0.08, FString::Printf(TEXT("%.2f%% clipped"), 100.0 * S.Blown));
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
				Stage().Name, Tag, PhaseTime - TriggerAt, *ActiveBody().ToString(), AV::Hazard::LeadLabel(S.H), S.H.bLeadIsWarning ? TEXT(" (warning)") : TEXT(""),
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
				Result(TEXT("cryo: CRYOVOLCANO alert, not ERUPTION"), bLead && S.H.bLeadIsCryo, AV::Hazard::LeadLabel(S.H));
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

		/**
		 * After a shot of a drawn subject: the same view with debug paint (where the volumes are), and
		 * for columns and plumes with meshes instead of the cloud pass (is the cloud pass at fault?).
		 */
		void QueueVariants(const FStage& St, const TCHAR* Tag)
		{
			const FString N = St.Name;
			const FString T = Tag;
			if (!bShots || T == TEXT("before") || T == TEXT("warning_countdown"))
			{
				return;
			}
			const bool bColumn = N == TEXT("eruption") || N == TEXT("lava") || N == TEXT("cryo");
			if (!bColumn && N != TEXT("superstorm") && N != TEXT("meteors"))
			{
				return;
			}
			const TArray<FAVHazardMarker> Subj = Subject(Visuals());
			if (Subj.Num() > 0 && !Subj[0].bCloudPass)
			{
				return; // drawn as a mesh already (cryo plumes): nothing to paint or swap
			}
			bDebugDirty = true;
			// The cloud pass reprojects over several frames: give the paint 1.5 s to settle.
			Actions.Add({0.0, TEXT("AV.Hazards.DebugPaint 1"), FString(), EShotVariant::Normal});
			Actions.Add({1.5, FString(), T + TEXT("_paint"), EShotVariant::Paint});
			Actions.Add({0.1, TEXT("AV.Hazards.DebugPaint 0"), FString(), EShotVariant::Normal});
			if (bColumn)
			{
				Actions.Add({0.1, TEXT("AV.Hazards.CloudVolumes 0"), FString(), EShotVariant::Normal});
				Actions.Add({1.8, FString(), T + TEXT("_mesh"), EShotVariant::Mesh});
				Actions.Add({0.1, TEXT("AV.Hazards.CloudVolumes 1"), FString(), EShotVariant::Normal});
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
				// Aim every tick at the subject's marker (or, before it is drawn, at the announced event).
				if (bTriggered)
				{
					const TArray<FAVHazardMarker> Subj = Subject(Visuals());
					FVector Aim = FVector::ZeroVector;
					const float Pitch = St.PitchDeg >= AutoPitch && Subj.Num() == 0 ? 10.0f : St.PitchDeg;
					bool bAim = AimPoint(Subj, Aim);
					if (!bAim && bEventAt)
					{
						if (const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(P))
						{
							Aim = Frames->FrameLocalToEngine(EventAt);
							bAim = true;
						}
					}
					if (bAim)
					{
						const double Err = AimAt(Aim, Pitch);
						if (Subj.Num() > 0 && !bAimLogged && Err < 1.0)
						{
							bAimLogged = true;
							UE_LOG(LogAVPlayer, Log, TEXT("AVHazardTest: [%s] aimed at the %s, %.1f km away (error %.2f deg)"), St.Name, *Subj[0].Label,
								FVector::Dist(CameraLocation(), Aim) / AV::MetresToUU / 1000.0, Err);
						}
					}
					else if (!bFaced)
					{
						bFaced = true; // body-wide: just the pitch
						SetPitch(Pitch);
					}
				}
				// The variant sequence after a shot (paint, meshes), one step at a time.
				if (Actions.Num() > 0)
				{
					ActionClock += Dt;
					FAction& A = Actions[0];
					if (ActionClock >= A.Delay)
					{
						const bool bMeteorGate = !A.ShotTag.IsEmpty() && St.Kind == EAVHazardKind::MeteorShower && ShotWaitedFor < 10.0 && !MeteorReady();
						if (bMeteorGate)
						{
							ShotWaitedFor += Dt;
						}
						else
						{
							if (!A.Cmd.IsEmpty())
							{
								Exec(A.Cmd);
							}
							if (!A.ShotTag.IsEmpty())
							{
								Shot(*A.ShotTag, A.Variant);
							}
							ShotWaitedFor = 0.0;
							ActionClock = 0.0;
							Actions.RemoveAt(0);
						}
					}
				}
				else if (ShotsTaken < St.Shots.Num() && bTriggered && Since >= St.Shots[ShotsTaken].At)
				{
					// Meteors: wait (up to 10 s) for a streak in the frame near its brightest.
					const bool bGo = St.Kind != EAVHazardKind::MeteorShower || ShotWaitedFor >= 10.0 || MeteorReady();
					ShotWaitedFor += bGo ? 0.0 : Dt;
					if (bGo)
					{
						const TCHAR* Tag = St.Shots[ShotsTaken].Tag;
						Shot(Tag);
						++ShotsTaken;
						ShotWaitedFor = 0.0;
						QueueVariants(St, Tag);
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
				if (bTriggered && Since >= St.EndAt && Actions.Num() == 0)
				{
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
		bool bAimLogged = false;
		bool bDebugDirty = false;        // paint or meshes may be on: switched back at the next stage
		TArray<FAction> Actions;
		double ActionClock = 0.0;
		TMap<FString, TArray<FColor>> NormalFrames; // normal frames by stage/tag, for the paint-mask check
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
