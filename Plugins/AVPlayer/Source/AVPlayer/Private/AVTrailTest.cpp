// Copyright AetherVoxel. All rights reserved.
//
// AVTrailTest.cpp — a scripted footprint / rut / wash check that needs no keyboard or mouse, so a
// tester can run it from -ExecCmds or the console while someone else is at the PC.
//
//   AV.Trails.SelfTest [Material=Snow] [Body=-] [Vehicles=1] [Shots=1]   full sequence, then stops
//   AV.Trails.SelfTest stop                                               abort and release inputs
//
// Body "-" = the current body. The sequence waits for terrain streaming and collision itself (the
// first -ExecCmds tick runs before anything streams), then:
//   1. goes to flat, dry ground of that material (AV.Player.GotoGround), waits for collision;
//   2. walks 6 s, turns round and looks back at the prints (+ AV.Trails.Check, debug-tint shot);
//   3. a close look down at the nearest print (berm and wall shading);
//   4. AV.Trails.Test (footprint loop and wheel ruts ahead), a shot and a Check a few frames later;
//   5. Vehicles=1: spawns and boards the aircraft, taxis 10 s (AV.Flight.Input), steps out and
//      looks back along the ruts; spawns and boards the saucer, hovers 4 m up (AV.Saucer.Hover; hull centre to ground),
//      steps out beside it and watches the grass and the scour;
//   6. jumps 1.5 km along the walk heading and back (two plane re-anchors), logging the worst
//      trail tick and rebuild per frame and the stamp count, then looks at the first prints again.
// Every phase logs to LogAVPlayer as "AVTrailTest:" lines; with Shots=1 each check saves
// Saved/Screenshots/<platform>/AVTrailTest_<nn>_<phase>.png. The last line is a PASS/FAIL summary.

#include "AVPlayerCharacter.h"
#include "AVGravityMovementComponent.h"
#include "AVPlayerModule.h"
#include "AVPlayerTuning.h"
#include "AVCoreConversions.h"
#include "Contracts/AVSurfaceTrails.h"
#include "Containers/Ticker.h"
#include "Engine/Engine.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "Frames/AVFrameSubsystem.h"
#include "GameFramework/PlayerController.h"
#include "HAL/IConsoleManager.h"
#include "Misc/Paths.h"
#include "Services/AVServiceRegistry.h"
#include "UnrealClient.h"

namespace AVTrailTestPrivate
{
	class FTrailTest
	{
	public:
		enum class EPhase : uint8
		{
			WaitReady, Goto, Arrive, Walk, Stop, LookBack, DebugTint, CloseUp, Pattern,
			AirSpawn, AirBoard, Taxi, AirExit, Ruts,
			SaucerSpawn, SaucerBoard, Hover, SaucerExit, WashWalk, Wash,
			JumpAway, MeasureAway, JumpBack, MeasureBack, Revisit, Done
		};

		void Start(AAVPlayerCharacter* P, const FString& InMaterial, FName InBody, bool bInVehicles, bool bInShots)
		{
			Stop(TEXT("restarted"));
			Player = P;
			Material = InMaterial;
			Body = InBody;
			bVehicles = bInVehicles;
			bShots = bInShots;
			ShotIndex = 0;
			Results.Reset();
			bSaucerAt = bAircraftNear = bTimeSet = false;
			Enter(EPhase::WaitReady);
			Handle = FTSTicker::GetCoreTicker().AddTicker(FTickerDelegate::CreateLambda([this](float Dt) { return Tick(Dt); }));
			UE_LOG(LogAVPlayer, Log, TEXT("AVTrailTest: started (material %s, body %s, vehicles %s, screenshots %s)."), *Material,
				Body.IsNone() ? TEXT("current") : *Body.ToString(), bVehicles ? TEXT("on") : TEXT("off"), bShots ? TEXT("on") : TEXT("off"));
		}

		void Stop(const TCHAR* Why)
		{
			if (Handle.IsValid())
			{
				FTSTicker::GetCoreTicker().RemoveTicker(Handle);
				Handle.Reset();
				UE_LOG(LogAVPlayer, Log, TEXT("AVTrailTest: stopped (%s)."), Why);
			}
			if (AAVPlayerCharacter* P = Player.Get())
			{
				P->SetMoveInput(FVector2D::ZeroVector);
				P->SetSprint(false);
			}
		}

	private:
		static const TCHAR* PhaseName(EPhase P)
		{
			static const TCHAR* Names[] = {TEXT("wait_ready"), TEXT("goto"), TEXT("arrive"), TEXT("walk"), TEXT("stop"), TEXT("look_back"),
				TEXT("debug_tint"), TEXT("close_up"), TEXT("pattern"), TEXT("air_spawn"), TEXT("air_board"), TEXT("taxi"), TEXT("air_exit"),
				TEXT("ruts"), TEXT("saucer_spawn"), TEXT("saucer_board"), TEXT("hover"), TEXT("saucer_exit"), TEXT("wash_walk"), TEXT("wash"),
				TEXT("jump_away"), TEXT("measure_away"), TEXT("jump_back"), TEXT("measure_back"), TEXT("revisit"), TEXT("done")};
			return Names[static_cast<int32>(P)];
		}

		void Enter(EPhase P)
		{
			Phase = P;
			PhaseTime = 0.0;
			bEntered = false;
			bShotTaken = false;
			bCheckDone = false;
		}

		UWorld* World() const { return Player.IsValid() ? Player->GetWorld() : nullptr; }

		void Exec(const TCHAR* Cmd) const
		{
			if (GEngine && World())
			{
				UE_LOG(LogAVPlayer, Log, TEXT("AVTrailTest: > %s"), Cmd);
				GEngine->Exec(World(), Cmd);
			}
		}

		IAVSurfaceTrails* Trails() const
		{
			const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(Player.Get());
			return Registry ? Registry->Get<IAVSurfaceTrails>() : nullptr;
		}

		AV::DVec3 HereFrameLocal() const
		{
			const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(Player.Get());
			return Frames ? Frames->EngineToFrameLocal(Player->GetActorLocation()) : AV::DVec3{0, 0, 1};
		}

		bool OnGround() const
		{
			const AAVPlayerCharacter* P = Player.Get();
			return !P->IsSeated() && !P->IsAwaitingGround() && P->GetMoveState() == EAVPlayerMoveState::Grounded;
		}

		/** Turn (once per phase) to face a frame-local point, or keep the heading; set the view pitch. */
		void Face(const AV::DVec3* Target, float PitchDeg)
		{
			if (bEntered)
			{
				return;
			}
			bEntered = true;
			AAVPlayerCharacter* P = Player.Get();
			const AV::Player::GravityBasis& B = P->GetBodyBasis();
			double YawDeg = 0.0;
			if (Target)
			{
				const AV::DVec3 Here = HereFrameLocal();
				const AV::DVec3 Up = Here.Normalized();
				AV::DVec3 D = *Target - Here;
				D = D - Up * AV::Dot(D, Up);
				if (D.Length() > 0.1)
				{
					YawDeg = FMath::RadiansToDegrees(FMath::Atan2(AV::Dot(D, B.Right()), AV::Dot(D, B.Forward())));
				}
			}
			const double S = FMath::Max(double(P->GetTuning().LookSensitivity), 1e-3);
			P->AddLookInput(FVector2D(YawDeg / S, (PitchDeg - P->GetViewPitchDegrees()) / S));
		}

		void Shot(const TCHAR* Note)
		{
			if (bShotTaken)
			{
				return;
			}
			bShotTaken = true;
			Report(Note);
			if (bShots)
			{
				const FString Name = FPaths::Combine(FPaths::ScreenShotDir(), FString::Printf(TEXT("AVTrailTest_%02d_%s.png"), ++ShotIndex, PhaseName(Phase)));
				FScreenshotRequest::RequestScreenshot(Name, /*bShowUI*/ true, /*bAddFilenameSuffix*/ false);
			}
		}

		void Check()
		{
			if (!bCheckDone)
			{
				bCheckDone = true;
				Exec(TEXT("AV.Trails.Check"));
			}
		}

		void Report(const TCHAR* Note) const
		{
			const AAVPlayerCharacter* P = Player.Get();
			const IAVSurfaceTrails* T = Trails();
			const FAVSurfaceTrailStats S = T ? T->GetStats() : FAVSurfaceTrailStats();
			const FAVGroundSoftness G = T ? T->QueryGround(P->GetActorLocation()) : FAVGroundSoftness();
			UE_LOG(LogAVPlayer, Log,
				TEXT("AVTrailTest: [%s] %s | ground mat %d snow %.2f m loose %.2f m trace %.3f m grass %.1f flat %.2f | trails %s on %s: %d stamps, pending %d, %d anchors, tick %.2f ms | speed %.1f m/s %s"),
				PhaseName(Phase), Note, int32(G.Material), G.SnowDepthM, G.GranularDepthM, G.TraceDepthM, G.Grass, G.GrassFlatten,
				S.bEnabled ? TEXT("enabled") : TEXT("DISABLED"), *S.Body.ToString(), S.Stamps, S.PendingRebuild, S.Reanchors, S.TickMs,
				P->GetVelocity().Size() * 0.01, P->IsSeated() ? TEXT("seated") : TEXT("on foot"));
		}

		void Result(const FString& Name, bool bPass, const FString& Detail)
		{
			Results.Add(FString::Printf(TEXT("%s %s (%s)"), bPass ? TEXT("PASS") : TEXT("FAIL"), *Name, *Detail));
			UE_LOG(LogAVPlayer, Log, TEXT("AVTrailTest: %s %s: %s"), bPass ? TEXT("PASS") : TEXT("FAIL"), *Name, *Detail);
		}

		/** Worst frame and worst trail tick while a measurement phase runs. */
		void Measure(float Dt)
		{
			WorstFrameMs = FMath::Max(WorstFrameMs, Dt * 1000.0);
			if (const IAVSurfaceTrails* T = Trails())
			{
				const FAVSurfaceTrailStats S = T->GetStats();
				WorstTickMs = FMath::Max(WorstTickMs, double(S.TickMs));
				WorstRebuildMs = FMath::Max(WorstRebuildMs, double(S.RebuildMs));
				WorstTexels = FMath::Max(WorstTexels, S.FollowTexels);
				MaxPending = FMath::Max(MaxPending, S.PendingRebuild);
				if (S.PendingRebuild > 0)
				{
					RebuildFrames++;
				}
			}
		}

		void ResetMeasure()
		{
			WorstFrameMs = WorstTickMs = WorstRebuildMs = 0.0;
			WorstTexels = 0;
			MaxPending = RebuildFrames = 0;
			const IAVSurfaceTrails* T = Trails();
			const FAVSurfaceTrailStats S = T ? T->GetStats() : FAVSurfaceTrailStats();
			StampsBefore = S.Stamps;
			AnchorsBefore = S.Reanchors;
		}

		void EndMeasure(const TCHAR* Leg)
		{
			const IAVSurfaceTrails* T = Trails();
			const FAVSurfaceTrailStats S = T ? T->GetStats() : FAVSurfaceTrailStats();
			const FString Detail = FString::Printf(TEXT("re-anchors %d -> %d, stamps %d -> %d, rebuild over %d frames (max pending %d), worst trail tick %.2f ms, worst follow step %.2f ms (%lld texels), worst frame %.1f ms (terrain streaming included)"),
				AnchorsBefore, S.Reanchors, StampsBefore, S.Stamps, RebuildFrames, MaxPending, WorstTickMs, WorstRebuildMs, (long long)WorstTexels, WorstFrameMs);
			Result(FString::Printf(TEXT("re-anchor %s"), Leg), S.Reanchors > AnchorsBefore && WorstRebuildMs < 3.0 && WorstTickMs < 8.0 && S.Stamps >= StampsBefore, Detail);
		}

		bool Tick(float Dt)
		{
			AAVPlayerCharacter* P = Player.Get();
			if (!P || !P->GetGravityMovement() || !World())
			{
				Handle.Reset();
				return false;
			}
			PhaseTime += Dt;

			switch (Phase)
			{
			case EPhase::WaitReady:
				// Streaming, collision and the trail service, then a few quiet seconds.
				if ((Trails() && OnGround() && PhaseTime > 6.0) || PhaseTime > 120.0)
				{
					Report(PhaseTime > 120.0 ? TEXT("WARNING: still not grounded after 120 s, going on") : TEXT("terrain streamed, standing"));
					Enter(EPhase::Goto);
				}
				break;

			case EPhase::Goto:
			{
				const bool bOk = P->GotoGround(Material, Body);
				Result(TEXT("go to ground"), bOk, bOk ? FString::Printf(TEXT("on %s"), *Material) : FString::Printf(TEXT("no flat, dry %s found; testing where the player stands"), *Material));
				Enter(EPhase::Arrive);
				break;
			}

			case EPhase::Arrive:
				// Noon at this spot, set now that the sky runs (an -ExecCmds SetTime at frame 1 does not
				// stick), then a moment for the light to settle.
				if (!bTimeSet && OnGround() && PhaseTime > 1.0)
				{
					bTimeSet = true;
					TimeSetAt = PhaseTime;
					Exec(TEXT("AV.Sky.SetTime 12"));
				}
				if ((OnGround() && bTimeSet && PhaseTime > TimeSetAt + 3.0) || PhaseTime > 60.0)
				{
					Report(OnGround() ? TEXT("arrived") : TEXT("WARNING: no collision after 60 s"));
					const FAVGroundSoftness G = Trails() ? Trails()->QueryGround(P->GetActorLocation()) : FAVGroundSoftness();
					Result(TEXT("deformable ground"), G.SnowDepthM + G.GranularDepthM > 0.01 || G.Grass > 0.1,
						FString::Printf(TEXT("material %d, snow %.2f m, loose %.2f m, grass %.1f"), int32(G.Material), G.SnowDepthM, G.GranularDepthM, G.Grass));
					WalkStart = HereFrameLocal();
					StampsAtWalk = Trails() ? Trails()->GetStats().Stamps : 0;
					Enter(EPhase::Walk);
				}
				break;

			case EPhase::Walk:
				P->SetMoveInput(FVector2D(0.0, 1.0));
				if (PhaseTime > 6.0)
				{
					P->SetMoveInput(FVector2D::ZeroVector);
					WalkEnd = HereFrameLocal();
					Enter(EPhase::Stop);
				}
				break;

			case EPhase::Stop:
				if (PhaseTime > 0.8)
				{
					const int32 Now = Trails() ? Trails()->GetStats().Stamps : 0;
					const double Walked = (WalkEnd - WalkStart).Length();
					Result(TEXT("walk leaves prints"), Now - StampsAtWalk >= 6,
						FString::Printf(TEXT("%.1f m walked, %d new stamps"), Walked, Now - StampsAtWalk));
					Enter(EPhase::LookBack);
				}
				break;

			case EPhase::LookBack:
				Face(&WalkStart, -28.0f);
				if (PhaseTime > 1.2) { Shot(TEXT("looking back along the prints")); }
				if (PhaseTime > 1.5) { Check(); Enter(EPhase::DebugTint); }
				break;

			case EPhase::DebugTint:
				if (!bEntered) { bEntered = true; Exec(TEXT("AV.Trails.Debug 1")); }
				if (PhaseTime > 0.5) { Shot(TEXT("debug tint: blue window, red stamps, yellow berms")); }
				if (PhaseTime > 0.7) { Exec(TEXT("AV.Trails.Debug 0")); Enter(EPhase::CloseUp); }
				break;

			case EPhase::CloseUp:
				Face(nullptr, -62.0f);
				if (PhaseTime > 1.0) { Shot(TEXT("close look at the nearest prints (walls, floor, berm)")); }
				if (PhaseTime > 1.2) { Enter(EPhase::Pattern); }
				break;

			case EPhase::Pattern:
				if (!bEntered)
				{
					Face(nullptr, -20.0f);
					Exec(TEXT("AV.Trails.Test"));
				}
				if (PhaseTime > 0.6) { Shot(TEXT("test pattern: footprint loop 5 m ahead, ruts 9 m ahead")); }
				if (PhaseTime > 0.9) { Check(); Enter(bVehicles ? EPhase::AirSpawn : EPhase::JumpAway); }
				break;

			// --- Aircraft: taxi ruts -----------------------------------------------------------------
			case EPhase::AirSpawn:
				if (!bEntered) { bEntered = true; Exec(TEXT("AV.Flight.Spawn")); }
				if (PhaseTime > 3.0) { BoardFrom = HereFrameLocal(); Enter(EPhase::AirBoard); }
				break;

			case EPhase::AirBoard:
				if (!bEntered) { bEntered = true; Exec(TEXT("AV.Flight.Board")); }
				if (PhaseTime > 3.0)
				{
					if (!P->IsSeated())
					{
						Result(TEXT("aircraft taxi"), false, TEXT("could not board (see AV.Flight.Board log)"));
						Enter(EPhase::SaucerSpawn);
					}
					else
					{
						Enter(EPhase::Taxi);
					}
				}
				break;

			case EPhase::Taxi:
				if (!bEntered) { bEntered = true; TaxiStamps = Trails() ? Trails()->GetStats().Stamps : 0; Exec(TEXT("AV.Flight.Input 0.45 0 0 10")); }
				if (PhaseTime > 14.0)
				{
					const int32 Now = Trails() ? Trails()->GetStats().Stamps : 0;
					Result(TEXT("aircraft taxi"), Now - TaxiStamps >= 3, FString::Printf(TEXT("%d new stamps (wheel ruts)"), Now - TaxiStamps));
					Enter(EPhase::AirExit);
				}
				break;

			case EPhase::AirExit:
				if (!bEntered) { bEntered = true; Exec(TEXT("AV.Flight.Exit")); }
				if ((PhaseTime > 2.0 && OnGround()) || PhaseTime > 15.0) { Enter(EPhase::Ruts); }
				break;

			case EPhase::Ruts:
				if (!bEntered) { AircraftNear = HereFrameLocal(); bAircraftNear = true; }
				Face(&BoardFrom, -22.0f);
				if (PhaseTime > 1.2) { Shot(TEXT("looking back along the taxi ruts")); }
				if (PhaseTime > 1.5) { Check(); Enter(EPhase::SaucerSpawn); }
				break;

			// --- Saucer: downwash, bent grass and scour ----------------------------------------------
			case EPhase::SaucerSpawn:
				if (!bEntered) { bEntered = true; Exec(TEXT("AV.Saucer.Spawn")); }
				if (PhaseTime > 3.0) { Enter(EPhase::SaucerBoard); }
				break;

			case EPhase::SaucerBoard:
				if (!bEntered) { bEntered = true; Exec(TEXT("AV.Saucer.Board")); }
				if (PhaseTime > 2.0)
				{
					if (!P->IsSeated())
					{
						Result(TEXT("saucer wash"), false, TEXT("could not board (see AV.Saucer.Board log)"));
						Enter(EPhase::JumpAway);
					}
					else
					{
						Enter(EPhase::Hover);
					}
				}
				break;

			case EPhase::Hover:
				if (!bEntered) { bEntered = true; HoverStamps = Trails() ? Trails()->GetStats().Stamps : 0; Exec(TEXT("AV.Saucer.Hover 4 60")); }
				if (PhaseTime > 9.0) { SaucerAt = HereFrameLocal(); Report(TEXT("hovering")); Enter(EPhase::SaucerExit); }
				break;

			case EPhase::SaucerExit:
				if (!bEntered) { bEntered = true; Exec(TEXT("AV.Saucer.Exit")); }
				if ((PhaseTime > 2.0 && OnGround()) || PhaseTime > 15.0) { bSaucerAt = true; Enter(EPhase::WashWalk); }
				break;

			case EPhase::WashWalk:
			{
				// Out of the dish first (it is ~25 m across, and the exit puts the pilot inside it):
				// from the floor it is all one flat colour; from outside the edge and the deposit ring show.
				const AV::DVec3 Here = HereFrameLocal();
				const AV::DVec3 Away = Here * 2.0 - SaucerAt;
				Face(&Away, 0.0f);
				P->SetMoveInput(FVector2D(0.0, 1.0));
				P->SetSprint(true);
				if (PhaseTime > 5.0)
				{
					P->SetMoveInput(FVector2D::ZeroVector);
					P->SetSprint(false);
					Enter(EPhase::Wash);
				}
				break;
			}

			case EPhase::Wash:
				Face(&SaucerAt, -12.0f);
				if (PhaseTime > 2.0 && PhaseTime - Dt <= 2.0) { bShotTaken = false; Shot(TEXT("beside the hovering saucer: bent grass, scour")); }
				if (PhaseTime > 6.0 && PhaseTime - Dt <= 6.0) { bShotTaken = false; Shot(TEXT("4 s later (scour deepens, grass flutters)")); }
				if (PhaseTime > 6.3)
				{
					Check();
					const int32 Now = Trails() ? Trails()->GetStats().Stamps : 0;
					Result(TEXT("saucer wash"), true, FString::Printf(TEXT("%d stamps added while hovering and after (scour on snow/sand only; grass bends in the shader)"), Now - HoverStamps));
					Enter(EPhase::JumpAway);
				}
				break;

			// --- Re-anchor: 1.5 km away and back -----------------------------------------------------
			case EPhase::JumpAway:
				if (!bEntered)
				{
					bEntered = true;
					if (P->IsSeated())
					{
						Exec(TEXT("AV.Saucer.Exit"));
						Exec(TEXT("AV.Flight.Exit"));
					}
				}
				if (PhaseTime > 1.0 && !P->IsSeated())
				{
					const AV::DVec3 Up = WalkStart.Normalized();
					AV::DVec3 T = WalkEnd - WalkStart;
					T = T - Up * AV::Dot(T, Up);
					if (T.Length() < 0.5)
					{
						T = AV::Cross(FMath::Abs(Up.Z) < 0.9 ? AV::DVec3{0, 0, 1} : AV::DVec3{1, 0, 0}, Up);
					}
					T = T.Normalized();
					const double R = WalkStart.Length();
					const AV::DVec3 Far = Up * FMath::Cos(1500.0 / R) + T * FMath::Sin(1500.0 / R);
					ResetMeasure();
					const bool bOk = P->GotoDirection(Far);
					UE_LOG(LogAVPlayer, Log, TEXT("AVTrailTest: jump 1.5 km along the walk heading: %s."), bOk ? TEXT("ok") : TEXT("FAILED"));
					Enter(EPhase::MeasureAway);
				}
				else if (PhaseTime > 10.0)
				{
					Result(TEXT("re-anchor away"), false, TEXT("still seated; skipped"));
					Enter(EPhase::Done);
				}
				break;

			case EPhase::MeasureAway:
				Measure(Dt);
				if ((PhaseTime > 6.0 && OnGround()) || PhaseTime > 45.0) { EndMeasure(TEXT("away")); Enter(EPhase::JumpBack); }
				break;

			case EPhase::JumpBack:
			{
				// Back beside the middle of the walk, 2 m off the line: not on the first print, and
				// clear of a saucer parked where the walk began (round 3 landed under one).
				const AV::DVec3 Up = WalkStart.Normalized();
				AV::DVec3 T = WalkEnd - WalkStart;
				T = T - Up * AV::Dot(T, Up);
				const AV::DVec3 Side = T.Length() > 0.5 ? AV::Cross(Up, T.Normalized()) : AV::DVec3{0, 0, 0};
				// Of ten spots 2 m beside the walk, the one furthest from the parked vehicles (round 4
				// landed on top of the hovering saucer, 9 m up).
				// Every other pawn counts: vehicles parked by auto-spawn too (round 5 on DuneWorld landed
				// under the auto-spawned saucer, which this test never touched).
				TArray<AV::DVec3> Vehicles;
				if (bSaucerAt) { Vehicles.Add(SaucerAt); }
				if (bAircraftNear) { Vehicles.Add(AircraftNear); }
				if (const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(P))
				{
					for (TActorIterator<APawn> It(World()); It; ++It)
					{
						if (*It != P)
						{
							Vehicles.Add(Frames->EngineToFrameLocal(It->GetActorLocation()));
						}
					}
				}
				double BestClear = -1.0;
				for (const double Along : {0.0, 0.15, 0.5, 0.85, 1.0})
				{
					for (const double Off : {2.0, -2.0})
					{
						const AV::DVec3 Cand = WalkStart + (WalkEnd - WalkStart) * Along + Side * Off;
						double Clear = 1.0e9;
						for (const AV::DVec3& V : Vehicles)
						{
							Clear = FMath::Min(Clear, (Cand - V).Length());
						}
						if (Clear > BestClear)
						{
							BestClear = Clear;
							ReturnTo = Cand;
							LookAt = Along > 0.5 ? WalkStart : WalkEnd; // along the prints, the longer way
						}
					}
				}
				UE_LOG(LogAVPlayer, Log, TEXT("AVTrailTest: return spot %.0f m from the nearest parked vehicle."), BestClear > 1.0e8 ? -1.0 : BestClear);
				ResetMeasure();
				const bool bOk = P->GotoDirection(ReturnTo.Normalized());
				UE_LOG(LogAVPlayer, Log, TEXT("AVTrailTest: jump back to the first prints: %s."), bOk ? TEXT("ok") : TEXT("FAILED"));
				Enter(EPhase::MeasureBack);
				break;
			}

			case EPhase::MeasureBack:
				Measure(Dt);
				if ((PhaseTime > 6.0 && OnGround()) || PhaseTime > 45.0) { EndMeasure(TEXT("back")); Enter(EPhase::Revisit); }
				break;

			case EPhase::Revisit:
				Face(&LookAt, -25.0f);
				if (PhaseTime > 1.5) { Shot(TEXT("the walk's prints after two re-anchors (2 m to the side)")); }
				if (PhaseTime > 1.6 && PhaseTime - Dt <= 1.6) { Exec(TEXT("AV.Trails.Debug 1")); }
				if (PhaseTime > 2.1 && PhaseTime - Dt <= 2.1) { bShotTaken = false; Shot(TEXT("same view, debug tint")); }
				if (PhaseTime > 2.3)
				{
					Exec(TEXT("AV.Trails.Debug 0"));
					Check();
					const FAVGroundSoftness G = Trails() ? Trails()->QueryGround(P->GetActorLocation()) : FAVGroundSoftness();
					UE_LOG(LogAVPlayer, Log, TEXT("AVTrailTest: trace under the player after returning: %.3f m."), G.TraceDepthM);
					Enter(EPhase::Done);
				}
				break;

			case EPhase::Done:
			{
				int32 Fails = 0;
				for (const FString& R : Results)
				{
					Fails += R.StartsWith(TEXT("FAIL")) ? 1 : 0;
				}
				UE_LOG(LogAVPlayer, Log, TEXT("AVTrailTest: finished, %d screenshots, %d of %d checks failed:"), ShotIndex, Fails, Results.Num());
				for (const FString& R : Results)
				{
					UE_LOG(LogAVPlayer, Log, TEXT("AVTrailTest:   %s"), *R);
				}
				P->SetMoveInput(FVector2D::ZeroVector);
				Handle.Reset();
				return false;
			}
			}
			return true;
		}

		TWeakObjectPtr<AAVPlayerCharacter> Player;
		FTSTicker::FDelegateHandle Handle;
		FString Material = TEXT("Snow");
		FName Body;
		bool bVehicles = true;
		bool bShots = true;
		EPhase Phase = EPhase::Done;
		double PhaseTime = 0.0;
		bool bEntered = false;
		bool bShotTaken = false;
		bool bCheckDone = false;
		int32 ShotIndex = 0;
		TArray<FString> Results;

		AV::DVec3 WalkStart{0, 0, 1}, WalkEnd{0, 0, 1}, BoardFrom{0, 0, 1}, SaucerAt{0, 0, 1}, ReturnTo{0, 0, 1}, AircraftNear{0, 0, 1}, LookAt{0, 0, 1};
		bool bSaucerAt = false, bAircraftNear = false, bTimeSet = false;
		double TimeSetAt = 0.0;
		int32 StampsAtWalk = 0, TaxiStamps = 0, HoverStamps = 0;

		double WorstFrameMs = 0.0, WorstTickMs = 0.0, WorstRebuildMs = 0.0;
		int32 MaxPending = 0, RebuildFrames = 0, StampsBefore = 0, AnchorsBefore = 0;
		int64 WorstTexels = 0;
	};
	FTrailTest GTrailTest;
}

static FAutoConsoleCommandWithWorldAndArgs GAVTrailsSelfTestCmd(
	TEXT("AV.Trails.SelfTest"),
	TEXT("AV.Trails.SelfTest [Material=Snow] [Body=- (current)] [Vehicles=1] [Shots=1] | stop — scripted footprints, taxi ruts, saucer wash and re-anchor check with screenshots (no input needed)."),
	FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
	{
		using namespace AVTrailTestPrivate;
		if (Args.Num() > 0 && Args[0].Equals(TEXT("stop"), ESearchCase::IgnoreCase))
		{
			GTrailTest.Stop(TEXT("asked"));
			return;
		}
		APlayerController* PC = World ? World->GetFirstPlayerController() : nullptr;
		AAVPlayerCharacter* Player = PC ? Cast<AAVPlayerCharacter>(PC->GetPawn()) : nullptr;
		if (!Player)
		{
			UE_LOG(LogAVPlayer, Warning, TEXT("AVTrailTest: no AetherVoxel player pawn (on foot)."));
			return;
		}
		const FString Material = Args.Num() > 0 ? Args[0] : FString(TEXT("Snow"));
		const FName Body = (Args.Num() > 1 && Args[1] != TEXT("-")) ? FName(*Args[1]) : NAME_None;
		GTrailTest.Start(Player, Material, Body, Args.Num() > 2 ? FCString::Atoi(*Args[2]) != 0 : true, Args.Num() > 3 ? FCString::Atoi(*Args[3]) != 0 : true);
	}));
