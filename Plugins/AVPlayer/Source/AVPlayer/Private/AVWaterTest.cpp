// Copyright AetherVoxel. All rights reserved.
//
// AVWaterTest.cpp — scripted swim and dive checks that need no keyboard or mouse, so a tester can
// run them from -ExecCmds or the console while someone else is at the PC.
//
//   AV.Player.WaterTest [MinDepthM=12] [Shots=1]   full sequence (below), then stops by itself
//   AV.Player.WaterTest stop                       abort and release the inputs
//   AV.Player.Input <Fwd> <Right> <Up> <Sprint> <Seconds>   hold movement input for a while
//   AV.Player.Look <PitchDeg> [YawDeltaDeg]       set the view pitch, turn by a yaw
//
// The sequence: go to open water, float, look down at the surface, swim, sprint, dive to 20 m
// (or 70 % of the column), hold still (sinks: past neutral buoyancy), look up (Snell's window),
// look down (caustics on the bed), rise and surface (wet visor), swim to the nearest shore and
// climb out, then a splash. With Shots=1 a diagnostic pass follows at the beach: it logs what
// view rays toward the sea hit ("AVWaterTest: probe" lines) and takes A/B screenshots with one
// render feature off at a time (diag_<feature>), to find the black far field. The diag_w_* shots
// run in the first ~12 s after climbing out, while the far sea is still unlit. Each phase logs depth, mode, speed, buoyancy and suit pressure to
// LogAVPlayer as "AVWaterTest:" lines, and with Shots=1 saves a screenshot
// (Saved/Screenshots/.../AVWaterTest_<nn>_<phase>.png).

#include "AVPlayerCharacter.h"
#include "AVGravityMovementComponent.h"
#include "AVPlayerCameraRig.h"
#include "AVPlayerModule.h"
#include "AVCoreConversions.h"
#include "Contracts/AVPlanetSurface.h"
#include "Contracts/AVWeatherQuery.h"
#include "Contracts/AVWaterQuery.h"
#include "Pure/AVSolar.h"
#include "Camera/PlayerCameraManager.h"
#include "Components/LocalLightComponent.h"
#include "Components/PrimitiveComponent.h"
#include "Engine/Engine.h"
#include "Engine/SkyLight.h"
#include "EngineUtils.h"
#include "Engine/World.h"
#include "Frames/AVFrameSubsystem.h"
#include "GameFramework/PlayerController.h"
#include "GameFramework/WorldSettings.h"
#include "HAL/IConsoleManager.h"
#include "Containers/Ticker.h"
#include "Misc/Paths.h"
#include "Services/AVServiceRegistry.h"
#include "UnrealClient.h"
#include "UObject/UObjectIterator.h"

// PR 29 round 4: the far band past the beach stays dark for ~20 s in every build, however fast
// the terrain settles (old streaming took 444 s to settle and was bright by 20 s too). With
// this on, the terrain's LOD selection is frozen the moment the player is out of the water, so
// the base / base_after_20s shots compare one fixed terrain: if the far band still brightens,
// the cause is not terrain streaming.
static TAutoConsoleVariable<bool> CVarWaterTestFreezeTerrain(TEXT("AV.Player.WaterTestFreezeTerrain"), false,
	TEXT("AV.Player.WaterTest: freeze voxel LOD selection (AV.Voxel.Freeze 1) once out of the water at the beach, restored when the test ends."));

namespace AVWaterTestPrivate
{
	AAVPlayerCharacter* FindPlayer(UWorld* World)
	{
		APlayerController* PC = World ? World->GetFirstPlayerController() : nullptr;
		return PC ? Cast<AAVPlayerCharacter>(PC->GetPawn()) : nullptr;
	}

	static TAutoConsoleVariable<float> CVarWaterTestTime(TEXT("AV.Player.WaterTestTime"), 12.1f,
		TEXT("Local solar time (hours) AV.Player.WaterTest sets once the player floats at the site, so runs see the same sun. Negative: leave the clock."));
	// The beach of every dark-sea run (PR 28/29 Kanpeki, overlay "rebase origin (-482394, -4096, 133120) m"
	// on HomePlanet). Runs that searched for a site by the sun went elsewhere (once to a polar sea at
	// sun +0.3 deg) and never showed the dark sea, so the test pins this one.
	static TAutoConsoleVariable<bool> CVarWaterTestControl(TEXT("AV.Player.WaterTestControl"), false,
		TEXT("AV.Player.WaterTest diagnostics: 1 = no toggles in the first 25 s after climbing out, one shot (and state line) a second instead, to see the natural switch-over."));
	static TAutoConsoleVariable<bool> CVarWaterTestCycles(TEXT("AV.Player.WaterTestCycles"), true,
		TEXT("AV.Player.WaterTest diagnostics: after the beach shots, go back into the sea, dive 2.5 s and climb out again once per suspect, with that suspect held off from before the dive to the end of the watch (cycle_<n>_<suspect>_tNN shots). A suspect whose cycle stays bright from t01 is the cause."));
	static TAutoConsoleVariable<bool> CVarWaterTestLook(TEXT("AV.Player.WaterTestLook"), true,
		TEXT("Wake-look pass (PR 34): one dive cycle, then the frame after climbing out is held (world slowed to 2 %) and shot with one ")
		TEXT("suspect hidden each (visor drops, waterline, underwater view, spray, ripple shading, local lights, bloom, lens flare); then the ")
		TEXT("player wades in and is shot mid-wake at a walk, a sprint, a walk with the old single-speed ripples and a waist-deep walk ")
		TEXT("(held stopped frames: caustics debug view, off, gain 1.5, round 2's soft bands). The look_down and surfaced frames are also held and ")
		TEXT("shot with the player frozen 4 cm above a flattened sea: engine lens flares back on, plus bloom off or spray hidden, and the old view-edge lookup (the bottom-edge glows). 0 = the five dark-sea cycles."));
	static TAutoConsoleVariable<FString> CVarWaterTestSite(TEXT("AV.Player.WaterTestSite"), TEXT("15.4267 -179.5135"),
		TEXT("\"<lat> <lon>\" degrees: AV.Player.WaterTest starts in the nearest water MinDepth deep (with a shore within 600 m) to this point. Empty: search the planet for the sunniest site, as before."));

	/** Scripted input held for a while (AV.Player.Input), independent of the full sequence. */
	struct FHeldInput
	{
		TWeakObjectPtr<AAVPlayerCharacter> Player;
		FVector2D Move = FVector2D::ZeroVector;
		float Vertical = 0.0f;
		bool bSprint = false;
		double Remaining = 0.0;
		FTSTicker::FDelegateHandle Handle;

		void Start(AAVPlayerCharacter* P, FVector2D InMove, float InVertical, bool bInSprint, double Seconds)
		{
			Stop();
			Player = P;
			Move = InMove;
			Vertical = InVertical;
			bSprint = bInSprint;
			Remaining = Seconds;
			Handle = FTSTicker::GetCoreTicker().AddTicker(FTickerDelegate::CreateLambda([this](float Dt) { return Tick(Dt); }));
		}

		bool Tick(float Dt)
		{
			AAVPlayerCharacter* P = Player.Get();
			if (!P)
			{
				Handle.Reset();
				return false;
			}
			Remaining -= Dt;
			if (Remaining <= 0.0)
			{
				P->SetMoveInput(FVector2D::ZeroVector);
				P->SetVerticalThrustInput(0.0f);
				P->SetSprint(false);
				Handle.Reset();
				return false;
			}
			P->SetMoveInput(Move);
			P->SetVerticalThrustInput(Vertical);
			P->SetSprint(bSprint);
			return true;
		}

		void Stop()
		{
			if (Handle.IsValid())
			{
				FTSTicker::GetCoreTicker().RemoveTicker(Handle);
				Handle.Reset();
			}
		}
	};
	FHeldInput GHeldInput;

	class FWaterTest
	{
	public:
		enum class EPhase : uint8
		{
			Arrive, Float, LookDown, Swim, Sprint, Dive, HoldDeep, LookUp, LookBed, Ascend, Surfaced, ToShore, Splash, Diag, CycleOut, CycleDive, CycleBack, CycleWatch, SplashNoDraw, SplashWarm,
			Elim, WadeIn, Wade, Done
		};

		void Start(AAVPlayerCharacter* P, double InMinDepth, bool bInShots)
		{
			Stop(TEXT("restarted"));
			Player = P;
			MinDepth = InMinDepth;
			bShots = bInShots;
			ShotIndex = 0;
			PeakDepth = 0.0;
			bWakeShot = false;
			AV::DVec3 Site;
			if (FindPinnedSite(Site) || FindSite(Site))
			{
				if (!P->PlaceOnWater(Site, 0.5))
				{
					return;
				}
			}
			else
			{
				UE_LOG(LogAVPlayer, Warning, TEXT("AVWaterTest: no sunlit site with a near shore; using the nearest water instead."));
				if (!P->GotoWater(MinDepth, 0.5))
				{
					UE_LOG(LogAVPlayer, Warning, TEXT("AVWaterTest: FAILED, no water %.0f m deep nearby."), MinDepth);
					return;
				}
			}
			Enter(EPhase::Arrive);
			Handle = FTSTicker::GetCoreTicker().AddTicker(FTickerDelegate::CreateLambda([this](float Dt) { return Tick(Dt); }));
			UE_LOG(LogAVPlayer, Log, TEXT("AVWaterTest: started (min depth %.0f m, screenshots %s)."), MinDepth, bShots ? TEXT("on") : TEXT("off"));
		}

		void Stop(const TCHAR* Why)
		{
			if (Handle.IsValid())
			{
				FTSTicker::GetCoreTicker().RemoveTicker(Handle);
				Handle.Reset();
				UE_LOG(LogAVPlayer, Log, TEXT("AVWaterTest: stopped (%s)."), Why);
			}
			if (Phase == EPhase::Diag && DiagIndex < DiagSteps().Num())
			{
				RestoreDiagCVar(DiagSteps()[DiagIndex].CVar);
			}
			else if (Phase == EPhase::SplashNoDraw)
			{
				RestoreDiagCVar(TEXT("AV.Water.SprayDraw"));
			}
			else if (Phase >= EPhase::CycleOut && Phase <= EPhase::CycleWatch && CycleIndex < Cycles().Num())
			{
				RestoreDiagCVar(Cycles()[CycleIndex].CVar);
			}
			else if (Phase == EPhase::Elim)
			{
				EndElimStep();
				SetWorldSlow(false);
			}
			else if (Phase == EPhase::Wade)
			{
				RestorePush();
				SetWorldSlow(false);
			}
			Phase = EPhase::Done;
			FreezeTerrain(false);
			Release();
		}

	private:
		static const TCHAR* PhaseName(EPhase P)
		{
			static const TCHAR* Names[] = {TEXT("arrive"), TEXT("float"), TEXT("look_down"), TEXT("swim"), TEXT("sprint"), TEXT("dive"),
				TEXT("hold_deep"), TEXT("look_up"), TEXT("look_bed"), TEXT("ascend"), TEXT("surfaced"), TEXT("to_shore"), TEXT("splash"), TEXT("diag"), TEXT("cycle_out"), TEXT("cycle_dive"), TEXT("cycle_back"), TEXT("cycle_watch"), TEXT("splash_no_draw"), TEXT("splash_warm"),
				TEXT("elim"), TEXT("wade_in"), TEXT("wade"), TEXT("done")};
			return Names[static_cast<int32>(P)];
		}

		void FreezeTerrain(bool bFreeze)
		{
			IConsoleVariable* V = IConsoleManager::Get().FindConsoleVariable(TEXT("AV.Voxel.Freeze"));
			if (!V)
			{
				return;
			}
			if (bFreeze && CVarWaterTestFreezeTerrain.GetValueOnGameThread() && !bTerrainFrozen)
			{
				bTerrainFrozen = true;
				V->Set(TEXT("1"), ECVF_SetByConsole);
				UE_LOG(LogAVPlayer, Log, TEXT("AVWaterTest: terrain LOD selection frozen at the beach (AV.Player.WaterTestFreezeTerrain)."));
			}
			else if (!bFreeze && bTerrainFrozen)
			{
				bTerrainFrozen = false;
				V->Set(TEXT("0"), ECVF_SetByConsole);
				UE_LOG(LogAVPlayer, Log, TEXT("AVWaterTest: terrain LOD selection unfrozen."));
			}
		}

		void Release()
		{
			if (AAVPlayerCharacter* P = Player.Get())
			{
				P->SetMoveInput(FVector2D::ZeroVector);
				P->SetVerticalThrustInput(0.0f);
				P->SetSprint(false);
			}
		}

		void Enter(EPhase P)
		{
			Phase = P;
			PhaseTime = 0.0;
			bShotTaken = false;
		}

		void Input(FVector2D Move, float Vertical, bool bSprint)
		{
			AAVPlayerCharacter* P = Player.Get();
			P->SetMoveInput(Move);
			P->SetVerticalThrustInput(Vertical);
			P->SetSprint(bSprint);
		}

		void Report(const TCHAR* Note) const
		{
			const AAVPlayerCharacter* P = Player.Get();
			const UAVGravityMovementComponent* M = P->GetGravityMovement();
			// The helmet's sample (as the HUD and suit read it); the body eye drives the swim physics.
			const FAVWaterSample& W = P->GetHelmetWater();
			const FAVWaterSample& Body = M->GetWaterAtEye();
			const FAVSuitReadout S = P->GetSuitReadout();
			const AV::Water::SwimForces& F = M->GetSwimForces();
			const FVector Up = W.bHasWater ? W.Up : P->GetActorUpVector();
			const FVector V = P->GetVelocity();
			UE_LOG(LogAVPlayer, Log,
				TEXT("AVWaterTest: [%s] %s | eye depth %.2f m (body eye %.2f, lens %+.2f, lens side flips %d) (column %.1f m) mode %s | speed %.2f m/s (vertical %+.2f) | buoyancy %.2f g net %+.2f m/s2 submerged %.0f%% | suit %.1f kPa O2 %.0f%% %s%s"),
				PhaseName(Phase), Note, W.bHasWater ? W.Depth : -999.0, Body.bHasWater ? Body.Depth : -999.0,
				W.bHasWater ? W.Depth - (P->GetCameraRigComponent() ? P->GetCameraRigComponent()->GetLensShiftM() : 0.0) : -999.0,
				P->GetCameraRigComponent() ? P->GetCameraRigComponent()->GetLensSideFlips() : -1, W.ColumnDepth,
				P->GetMoveState() == EAVPlayerMoveState::Swimming ? TEXT("Swimming") : (P->GetMoveState() == EAVPlayerMoveState::Grounded ? TEXT("Grounded") : TEXT("Other")),
				V.Size() * 0.01, (V | Up) * 0.01, F.BuoyancyAccel / 9.81, F.NetVerticalAccel, F.SubmergedFraction * 100.0,
				S.PressureKPa, S.O2Fraction * 100.0f, S.bHelmetSealed ? TEXT("sealed") : TEXT("open"), S.bDepthWarning ? TEXT(" DEPTH WARNING") : TEXT(""));
		}

		void Shot(const TCHAR* Label = nullptr)
		{
			if (bShotTaken)
			{
				return;
			}
			bShotTaken = true;
			Report(Label ? Label : TEXT("check"));
			if (bShots)
			{
				const FString Tag = Label ? FString::Printf(TEXT("diag_%s"), Label) : FString(PhaseName(Phase));
				const FString Name = FPaths::Combine(FPaths::ScreenShotDir(), FString::Printf(TEXT("AVWaterTest_%02d_%s.png"), ++ShotIndex, *Tag));
				FScreenshotRequest::RequestScreenshot(Name, /*bShowUI*/ true, /*bAddFilenameSuffix*/ false);
			}
		}

		/** At 1.0 s into the phase: a 2 m object hits the first open water 5-40 m ahead at 8 m/s. Then
		 *  averages the frame time over the next 0.35 s (the spray's busiest part). */
		void RunSplash(AAVPlayerCharacter* P, float Dt)
		{
			if (PhaseTime > 1.0 && PhaseTime - Dt <= 1.0)
			{
				SplashFrames = 0;
				SplashSeconds = 0.0;
				const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(P);
				IAVWaterQuery* WaterQ = Registry ? Registry->Get<IAVWaterQuery>() : nullptr; // non-const: DisturbWater mutates
				const AV::Player::GravityBasis& B = P->GetBodyBasis();
				const FVector Fwd = AV::ToFVector(B.Forward());
				for (double D = 500.0; WaterQ && D <= 4000.0; D += 250.0)
				{
					const FAVWaterSample S = WaterQ->QueryWater(P->GetActorLocation() + Fwd * D);
					if (S.bHasWater && S.ColumnDepth > 1.0)
					{
						WaterQ->DisturbWater(S.SurfacePosition, 1.0f, 0.0f, 0.0f, FVector::ZeroVector, 8.0f);
						UE_LOG(LogAVPlayer, Log, TEXT("AVWaterTest: splash %.0f m ahead."), D * 0.01);
						break;
					}
				}
			}
			else if (PhaseTime > 1.0)
			{
				++SplashFrames;
				SplashSeconds += Dt;
			}
		}

		// --- Diagnostics: the black far field seen from the beach (Kanpeki rounds 3 and 4) -----

		struct FDiagStep { const TCHAR* Label; const TCHAR* CVar; const TCHAR* Value; bool bCameraCut = false; double ShotAt = 1.5; };

		// Dark-sea hunt, PR 28/29 rounds E/F: the far sea fades from near-black to teal over 8-10 s
		// after climbing out, and toggling a feature inside that window cannot be told from the
		// fade itself. Each cycle re-creates the window instead (back in, dive, climb out) with one
		// suspect held off from before the dive to the end of the watch: the cycle whose t01 is
		// already as bright as its t10 names the cause. "control" holds nothing and shows whether
		// a dive alone brings the dark back. Suspects: everything on the sea's look that changes
		// over seconds (underwater post-process and wet visor, auto exposure, Lumen reflections and
		// their history, the sky light's real-time capture, sea chop easing, the ripple field).
		struct FCycle { const TCHAR* Label; const TCHAR* CVar; const TCHAR* Value; };
		static const TArray<FCycle>& Cycles()
		{
			if (CVarWaterTestLook.GetValueOnGameThread())
			{
				static const TArray<FCycle> One = {{TEXT("control"), nullptr, nullptr}};
				return One; // the wake-look pass: one climb-out, held and taken apart (EPhase::Elim)
			}
			// Run G named the ripples; the split run (e22f165) named ripple foam through the water's
			// opacity (foam_opacity_off alone cured it). Fixed: foam now whitens through scattering
			// and wading deposits far less of it. foam_opacity_on brings the old term back as the
			// A/B: it should go dark again, while control is bright from t01.
			// Wake-look follow-up: the dark sea is fixed (be0a01c), so the cycles now compare the
			// wake (each cycle shoots it close) and keep the beach's brightness under watch:
			// foam_smooth = the old smooth foam haze against crisp froth, rings_x3 = ripple normals
			// three times as strong, push_x3 = wake rings three times as high, spray_off = the
			// glows at the frame's bottom edge seen in control_again (if they were spray, they go).
			static const TArray<FCycle> List = {
				{TEXT("control"), nullptr, nullptr},
				{TEXT("foam_smooth"), TEXT("AV.Water.FoamCrisp"), TEXT("0")},
				{TEXT("rings_x3"), TEXT("AV.Water.RippleNormals"), TEXT("3")},
				{TEXT("push_x3"), TEXT("AV.Water.WakePush"), TEXT("3")},
				{TEXT("spray_off"), TEXT("AV.Water.SprayDraw"), TEXT("0")},
				{TEXT("control_again"), nullptr, nullptr},
			};
			return List;
		}
		static constexpr int32 NumCycleShots = 4;
		static constexpr double CycleShotTimes[NumCycleShots] = {1.0, 3.0, 6.0, 10.0};
		static const TArray<FDiagStep>& DiagSteps()
		{
			if (CVarWaterTestControl.GetValueOnGameThread())
			{
				// Control: the same view with nothing touched, a shot a second for 25 s, then the
				// later block. Shows when the far sea lights up by itself.
				static const TArray<FDiagStep> Control = []()
				{
					static const TCHAR* Labels[] = {TEXT("t01"), TEXT("t02"), TEXT("t03"), TEXT("t04"), TEXT("t05"), TEXT("t06"), TEXT("t07"), TEXT("t08"), TEXT("t09"), TEXT("t10"),
						TEXT("t11"), TEXT("t12"), TEXT("t13"), TEXT("t14"), TEXT("t15"), TEXT("t16"), TEXT("t17"), TEXT("t18"), TEXT("t19"), TEXT("t20"),
						TEXT("t21"), TEXT("t22"), TEXT("t23"), TEXT("t24"), TEXT("t25")};
					TArray<FDiagStep> Out;
					Out.Add({TEXT("base"), nullptr, nullptr, false, 0.5});
					for (const TCHAR* L : Labels)
					{
						Out.Add({L, nullptr, nullptr, false, 0.6});
					}
					const TArray<FDiagStep>& Full = FullSteps();
					for (const FDiagStep& S : Full)
					{
						if (FCString::Strncmp(S.Label, TEXT("w_"), 2) != 0 && FCString::Strcmp(S.Label, TEXT("base")) != 0)
						{
							Out.Add(S);
						}
					}
					return Out;
				}();
				return Control;
			}
			return FullSteps();
		}

		static const TArray<FDiagStep>& FullSteps()
		{
			static const TArray<FDiagStep> Steps = {
				{TEXT("base"), nullptr, nullptr, false, 0.5},
				// PR 29 round 5 (terrain frozen): the far sea stays unlit for ~20 s after climbing
				// out, then turns teal by itself. Every toggle below base_after_40s ran after that,
				// so none of them was tested in the dark state. Test the likely causes inside the
				// window: each toggle is shot, restored, and base is shot again (w_after_*), so a
				// toggle that "fixes" the sea for good (a cache rebuilt) shows up as a lit w_after.
				// Least sticky first: reflections, cloud shadows, then shadow maps.
				{TEXT("w_no_lumen_reflections"), TEXT("r.Lumen.Reflections.Allow"), TEXT("0"), false, 0.8},
				{TEXT("w_after_lumen_reflections"), nullptr, nullptr, false, 0.6},
				{TEXT("w_no_slw_reflection"), TEXT("r.Water.SingleLayer.Reflection"), TEXT("0"), false, 0.8},
				{TEXT("w_after_slw_reflection"), nullptr, nullptr, false, 0.6},
				// Round 6: r.Water.SingleLayer.Reflection 0 gives the same black far sea as the dark
				// base, while Lumen reflections, screen traces and SSR barely matter: the water's
				// reflection comes from the sky light's cubemap. Test that path in the window.
				{TEXT("w_no_realtime_sky_capture"), TEXT("r.SkyLight.RealTimeReflectionCapture"), TEXT("0"), false, 0.8},
				{TEXT("w_after_realtime_sky_capture"), nullptr, nullptr, false, 0.6},
				{TEXT("w_sky_capture_no_timeslice"), TEXT("r.SkyLight.RealTimeReflectionCapture.TimeSlice"), TEXT("0"), false, 0.8},
				{TEXT("w_after_sky_capture_timeslice"), nullptr, nullptr, false, 0.6},
				{TEXT("w_no_clouds"), TEXT("AV.Clouds.Enable"), TEXT("0"), false, 0.8},
				{TEXT("w_after_clouds"), nullptr, nullptr, false, 0.6},
				{TEXT("w_no_vsm"), TEXT("r.Shadow.Virtual.Enable"), TEXT("0"), false, 0.8},
				{TEXT("w_after_vsm"), nullptr, nullptr, false, 0.6},
				{TEXT("w_no_underwater_pp"), TEXT("AV.Water.Underwater"), TEXT("0"), false, 0.8},
				{TEXT("w_after_underwater_pp"), nullptr, nullptr, false, 0.6},
				// Round 12: the view settled by itself over a minute or two, so later A/B shots were
				// compared with a different state. Wait and shoot base again before any toggle.
				{TEXT("base_after_20s"), nullptr, nullptr, false, 20.0},
				{TEXT("base_after_40s"), nullptr, nullptr, false, 20.0},
				// Round 5: the black never came back once the water had been hidden for one shot, so
				// every later A/B shot was clean. Reset the renderer's temporal history first: if
				// after_reset is clean the black was a bad value kept in history, not a live effect.
				// Round 6: r.ResetViewState doesn't exist in a game build. A camera cut makes the
				// renderer drop its temporal history (TSR, Lumen, shadows) for that view.
				{TEXT("history_reset"), nullptr, nullptr, true, 0.1},
				{TEXT("after_reset"), nullptr, nullptr},
				{TEXT("no_water"), TEXT("AV.Water.Enable"), TEXT("0")},
				{TEXT("no_underwater_pp"), TEXT("AV.Water.Underwater"), TEXT("0")},
				{TEXT("no_ripples"), TEXT("AV.Water.Ripples"), TEXT("0")},
				{TEXT("no_lakes"), TEXT("AV.Water.Lakes"), TEXT("0")},
				{TEXT("no_clouds"), TEXT("AV.Clouds.Enable"), TEXT("0")},
				{TEXT("no_lumen_reflections"), TEXT("r.Lumen.Reflections.Allow"), TEXT("0")},
				{TEXT("no_vsm"), TEXT("r.Shadow.Virtual.Enable"), TEXT("0")},
				{TEXT("no_slw_lumen"), TEXT("r.Water.SingleLayer.Reflection"), TEXT("0")},
				// Round 11: past the shallows, at 1-2 degrees grazing, the sea shows only its dark
				// in-scatter, as if its reflection were missing. Suspect: screen-space reflection
				// traces leaving the surface "hit" the depth of the sand bed a metre below.
				{TEXT("no_refl_screen_traces"), TEXT("r.Lumen.Reflections.ScreenTraces"), TEXT("0")},
				{TEXT("thin_refl_screen_traces"), TEXT("r.Lumen.Reflections.HierarchicalScreenTraces.RelativeDepthThickness"), TEXT("0.001")},
				{TEXT("no_ssr"), TEXT("r.SSR.Quality"), TEXT("0")},
				{TEXT("no_atmosphere"), TEXT("AV.Atmosphere.Enable"), TEXT("0")},
				{TEXT("no_per_pixel_transmittance"), TEXT("AV.Sky.PerPixelTransmittance"), TEXT("0")},
				{TEXT("base_end"), nullptr, nullptr},
			};
			return Steps;
		}

		void SetDiagCVar(const TCHAR* Name, const TCHAR* Value)
		{
			if (!Name)
			{
				return;
			}
			if (IConsoleVariable* V = IConsoleManager::Get().FindConsoleVariable(Name))
			{
				DiagSaved = V->GetString();
				V->Set(Value, ECVF_SetByConsole);
				UE_LOG(LogAVPlayer, Log, TEXT("AVWaterTest: diag %s = %s (was %s)."), Name, Value, *DiagSaved);
			}
			else
			{
				UE_LOG(LogAVPlayer, Log, TEXT("AVWaterTest: diag %s does not exist here; shot is a repeat of base."), Name);
			}
		}

		void RestoreDiagCVar(const TCHAR* Name)
		{
			if (Name && !DiagSaved.IsEmpty())
			{
				if (IConsoleVariable* V = IConsoleManager::Get().FindConsoleVariable(Name))
				{
					V->Set(*DiagSaved, ECVF_SetByConsole);
					UE_LOG(LogAVPlayer, Log, TEXT("AVWaterTest: diag %s restored to %s (now %s)."), Name, *DiagSaved, *V->GetString());
				}
			}
			DiagSaved.Reset();
		}

		// --- Wake-look pass (PR 34 round 2) -------------------------------------------------------

		// The pale ovals and red-orange glows seen looking down after climbing out (Kanpeki 2a1def9)
		// are not spray ("spray 0 live"). The frame is held by slowing the world to 2 % (wake, foam,
		// visor drops and wave time all nearly stop; this test ticks in real time) and shot once per
		// suspect hidden. The step whose shot loses them names the system.
		struct FElimStep { const TCHAR* Label; const TCHAR* CVar; const TCHAR* Value; bool bHideLights; };
		static const TArray<FElimStep>& ElimSteps()
		{
			// Round 2 named them: the oval went only with ripple shading off (a splash's foam blob,
			// thresholded solid), the glows only with bloom off (a few sun-glint pixels). Round 5's
			// bottom-centre glow sits where flat water mirrors the 74 degree sun: specular_old (0.5)
			// should make it bigger, specular_off remove it.
			static const TArray<FElimStep> List = {
				{TEXT("ref"), nullptr, nullptr, false},
				{TEXT("old_roughness"), TEXT("AV.Water.MinRoughness"), TEXT("0"), false},
				{TEXT("bloom_off"), TEXT("r.BloomQuality"), TEXT("0"), false},
				{TEXT("debug_foam"), TEXT("AV.Water.DebugFoam"), TEXT("1"), false},
				{TEXT("specular_old"), TEXT("AV.Water.Specular"), TEXT("0.5"), false},
				{TEXT("specular_off"), TEXT("AV.Water.Specular"), TEXT("0"), false},
				{TEXT("foam_mode_0_scatter"), TEXT("AV.Water.FoamMode"), TEXT("0"), false},
				{TEXT("foam_mode_2_emissive"), TEXT("AV.Water.FoamMode"), TEXT("2"), false},
				{TEXT("ripple_shading_off"), TEXT("AV.Water.RippleShading"), TEXT("0"), false},
				{TEXT("local_lights_off"), nullptr, nullptr, true},
				{TEXT("ref_again"), nullptr, nullptr, false},
			};
			return List;
		}

		void SetWorldSlow(bool bSlow)
		{
			AAVPlayerCharacter* P = Player.Get();
			if (AWorldSettings* WS = P && P->GetWorld() ? P->GetWorld()->GetWorldSettings() : nullptr)
			{
				WS->SetTimeDilation(bSlow ? 0.02f : 1.0f);
				UE_LOG(LogAVPlayer, Log, TEXT("AVWaterTest: world time %s."), bSlow ? TEXT("held at 2 %") : TEXT("normal"));
			}
		}

		void BeginElimStep()
		{
			const FElimStep& Step = ElimSteps()[ElimIndex];
			SetDiagCVar(Step.CVar, Step.Value);
			HiddenLights.Reset();
			AAVPlayerCharacter* P = Player.Get();
			if (Step.bHideLights && P && P->GetWorld())
			{
				// Every point, spot and rect light in the world (aircraft, saucer, anything else).
				for (TObjectIterator<ULocalLightComponent> It; It; ++It)
				{
					if (It->GetWorld() == P->GetWorld() && It->IsVisible())
					{
						It->SetVisibility(false);
						HiddenLights.Add(*It);
					}
				}
				UE_LOG(LogAVPlayer, Log, TEXT("AVWaterTest: elim hid %d local lights."), HiddenLights.Num());
			}
		}

		void EndElimStep()
		{
			if (ElimIndex < ElimSteps().Num())
			{
				RestoreDiagCVar(ElimSteps()[ElimIndex].CVar);
			}
			for (const TWeakObjectPtr<ULocalLightComponent>& L : HiddenLights)
			{
				if (L.IsValid())
				{
					L->SetVisibility(true);
				}
			}
			HiddenLights.Reset();
		}

		void RestorePush()
		{
			IConsoleVariable* V = SavedStepVar.IsEmpty() ? nullptr : IConsoleManager::Get().FindConsoleVariable(*SavedStepVar);
			if (V && !SavedPush.IsEmpty())
			{
				V->Set(*SavedPush, ECVF_SetByConsole);
				UE_LOG(LogAVPlayer, Log, TEXT("AVWaterTest: %s restored to %s."), *SavedStepVar, *SavedPush);
			}
			SavedPush.Reset();
			SavedStepVar.Reset();
		}

		/** Glow check (PR 34 follow-up): cvars set for a held frame, all restored together. */
		void SetGlowCVar(const TCHAR* Name, const TCHAR* Value)
		{
			if (IConsoleVariable* V = IConsoleManager::Get().FindConsoleVariable(Name))
			{
				if (!GlowSaved.Contains(Name))
				{
					GlowSaved.Add(Name, V->GetString());
				}
				V->Set(Value, ECVF_SetByConsole);
				UE_LOG(LogAVPlayer, Log, TEXT("AVWaterTest: glow check %s = %s."), Name, Value);
			}
		}

		void RestoreGlowCVars()
		{
			for (const TPair<FString, FString>& KV : GlowSaved)
			{
				if (IConsoleVariable* V = IConsoleManager::Get().FindConsoleVariable(*KV.Key))
				{
					V->Set(*KV.Value, ECVF_SetByConsole);
				}
			}
			GlowSaved.Reset();
			UE_LOG(LogAVPlayer, Log, TEXT("AVWaterTest: glow check cvars restored."));
		}

		/**
		 * The glows along the frame's bottom edge (PR 34 rounds 1-6) and the coloured discs across
		 * look_down (PR 40 round 1). Suspects: the engine's lens flare ghosts (mirrored about the
		 * centre from bright highlights, drawn in the bloom pass: round 2's bloom_off removed them),
		 * spray near the lens (round 1's spray_off cycle had none), and the underwater view's edge
		 * lookup. PR 40 round 1 could not judge: the camera dipped under between shots. So the player
		 * is frozen in place (movement off, velocity zero) and the world held at 2 % for the whole
		 * check, and each step changes one thing from the defaults (lens flare now off):
		 * ref, flare_engine (the engine's flares back: the glows should return), flare_engine with
		 * bloom off, flare_engine with spray hidden, edge_old (the old edge lookup only), ref_again.
		 * Returns true once done.
		 */
		struct FGlowStep { const TCHAR* Label; const TCHAR* CVar1; const TCHAR* Value1; const TCHAR* CVar2; const TCHAR* Value2; };
		static constexpr double GlowStepSeconds = 0.5;
		static const TArray<FGlowStep>& GlowSteps()
		{
			static const TArray<FGlowStep> List = {
				{TEXT("ref"), nullptr, nullptr, nullptr, nullptr},
				// Leftovers after PR 40. The glows are gone in every variant (round 3), so these shots
				// now find what the pale oval spots and the turquoise band below the horizon are.
				{TEXT("caustics_off"), TEXT("AV.Water.RippleCaustics"), TEXT("0"), nullptr, nullptr},
				{TEXT("caustics_no_fresnel"), TEXT("AV.Water.CausticFresnel"), TEXT("0"), nullptr, nullptr},
				{TEXT("debug_foam"), TEXT("AV.Water.DebugFoam"), TEXT("1"), nullptr, nullptr},
				{TEXT("foam_off"), TEXT("AV.Water.RippleFoam"), TEXT("0"), nullptr, nullptr},
				{TEXT("glint_soft"), TEXT("AV.Water.MinRoughness"), TEXT("0.25"), nullptr, nullptr},
				{TEXT("calm_lake"), TEXT("AV.Water.ForceChop"), TEXT("0.25"), nullptr, nullptr},
				{TEXT("flare_engine"), TEXT("AV.Sky.LensFlare"), TEXT("-1"), nullptr, nullptr},
				{TEXT("ref_again"), nullptr, nullptr, nullptr, nullptr},
			};
			return List;
		}

		void FreezePlayer(bool bFreeze)
		{
			AAVPlayerCharacter* P = Player.Get();
			UAVGravityMovementComponent* M = P ? P->GetGravityMovement() : nullptr;
			if (M)
			{
				if (bFreeze)
				{
					M->Velocity = FVector::ZeroVector;
				}
				M->SetComponentTickEnabled(!bFreeze);
				UE_LOG(LogAVPlayer, Log, TEXT("AVWaterTest: player %s."), bFreeze ? TEXT("frozen in place") : TEXT("released"));
			}
		}

		/**
		 * Round 2 froze the pawn but the camera still sat at or under the waterline in every glow shot
		 * (waves moving past a fixed eye, and the swim camera's bob). So the sea is flattened for the
		 * check (AV.Water.ForceChop 0, instant) and the frozen pawn is moved so the head sits
		 * GlowEyeHeight above the water. The camera rig then lifts the lens out of the 15 cm meniscus
		 * band, so the lens ends 15 cm up. Round 3 measured the camera after the rig had already moved
		 * the lens, so its log said 4 cm while the head and lens were elsewhere; it now measures the
		 * head (the rig's own sample, as the HUD does) and logs both.
		 */
		static constexpr double GlowEyeHeight = 0.04; // m of head above the surface

		/** Returns true if the pawn was moved. Quiet (no log) for the per-frame hold. */
		bool PlaceEyeAboveWater(bool bLog = true)
		{
			AAVPlayerCharacter* P = Player.Get();
			const UAVPlayerCameraRig* Rig = P ? P->GetCameraRigComponent() : nullptr;
			const UAVServiceRegistry* Registry = P ? UAVServiceRegistry::Get(P) : nullptr;
			const IAVWaterQuery* WaterQ = Registry ? Registry->Get<IAVWaterQuery>() : nullptr;
			if (!P || !Rig || !WaterQ)
			{
				return false;
			}
			// The head before the lens shift: the rig's position minus this frame's shift.
			const FAVWaterSample& Last = Rig->GetHeadWater();
			const FVector Head = Rig->GetComponentLocation() - (Last.bHasWater ? Last.Up * (Rig->GetLensShiftM() * 100.0) : FVector::ZeroVector);
			const FAVWaterSample W = WaterQ->QueryWater(Head);
			if (!W.bHasWater || (!bLog && FMath::Abs(W.Depth + GlowEyeHeight) < 0.015))
			{
				return false;
			}
			const double Move = W.Depth + GlowEyeHeight; // metres to raise the pawn
			P->AddActorWorldOffset(W.Up * Move * 100.0, false, nullptr, ETeleportType::TeleportPhysics);
			++GlowHoldMoves;
			if (bLog)
			{
				UE_LOG(LogAVPlayer, Log, TEXT("AVWaterTest: glow check head depth %+.3f m (lens %+.3f), moved %+.3f m so the head sits %.2f m above the flat sea (lens about %.2f m)."),
					W.Depth, W.Depth - Rig->GetLensShiftM(), Move, GlowEyeHeight, FMath::Max(GlowEyeHeight, 0.15));
			}
			return true;
		}

		/**
		 * Floating at the waterline. Round 1 of PR 44 measured from the moment the phase began, while
		 * the swimmer was still bobbing up from the arrival drop (the "flip" was the surfacing) or
		 * still under. Now: settle first (head within 45 cm above to 5 cm under for 1.5 s, at
		 * most 15 s), then 4 s with the side hysteresis and 4 s with the old rule (no screenshots),
		 * then 12.5 s in a moderate sea (ForceChop 1) with a shot every second, and 12.5 s more with the
		 * old water texture origin (AV.Water.TexOriginFromBounds 0) as the A/B. Each part logs the head's
		 * depth range and how often the lens changed side.
		 */
		bool TickFloat(AAVPlayerCharacter* P, float Dt)
		{
			const UAVPlayerCameraRig* Rig = P->GetCameraRigComponent();
			IConsoleVariable* Hyst = IConsoleManager::Get().FindConsoleVariable(TEXT("AV.Player.MeniscusHysteresis"));
			IConsoleVariable* Chop = IConsoleManager::Get().FindConsoleVariable(TEXT("AV.Water.ForceChop"));
			if (!Rig)
			{
				return PhaseTime > 4.0;
			}
			const FAVWaterSample& HW = Rig->GetHeadWater();
			auto BeginPart = [&](int32 NewPart)
			{
				FloatPart = NewPart;
				FloatPartTime = 0.0;
				FloatFlips0 = Rig->GetLensSideFlips();
				FloatHeadMin = 1e9;
				FloatHeadMax = -1e9;
			};
			auto EndPart = [&](const TCHAR* Name)
			{
				UE_LOG(LogAVPlayer, Log, TEXT("AVWaterTest: floating (%s): head depth %+.2f to %+.2f m, lens side flips %d."),
					Name, FloatHeadMin, FloatHeadMax, Rig->GetLensSideFlips() - FloatFlips0);
			};
			if (PhaseTime - Dt <= 0.0)
			{
				BeginPart(0);
				FloatSettled = 0.0;
			}
			FloatPartTime += Dt;
			if (HW.bHasWater)
			{
				FloatHeadMin = FMath::Min(FloatHeadMin, HW.Depth);
				FloatHeadMax = FMath::Max(FloatHeadMax, HW.Depth);
			}
			switch (FloatPart)
			{
			case 0: // settle
				FloatSettled = (HW.bHasWater && HW.Depth > -0.45 && HW.Depth < 0.05) ? FloatSettled + Dt : 0.0;
				if (FloatSettled > 1.5 || FloatPartTime > 15.0)
				{
					UE_LOG(LogAVPlayer, Log, TEXT("AVWaterTest: floating: %s after %.1f s (head %+.2f m)."),
						FloatSettled > 1.5 ? TEXT("settled at the surface") : TEXT("NOT settled"), FloatPartTime, HW.bHasWater ? HW.Depth : -999.0);
					BeginPart(1);
				}
				break;
			case 1: // calm, hysteresis on
				if (FloatPartTime > 4.0)
				{
					EndPart(TEXT("calm, side hysteresis on"));
					if (Hyst) { SavedHyst = Hyst->GetString(); Hyst->Set(TEXT("0"), ECVF_SetByConsole); }
					BeginPart(2);
				}
				break;
			case 2: // calm, old rule
				if (FloatPartTime > 4.0)
				{
					EndPart(TEXT("calm, old nearest-side rule"));
					if (Hyst) { Hyst->Set(SavedHyst.IsEmpty() ? TEXT("1") : *SavedHyst, ECVF_SetByConsole); }
					if (Chop) { SavedFloatChop = Chop->GetString(); Chop->Set(TEXT("1"), ECVF_SetByConsole); }
					if (IConsoleVariable* LogV = IConsoleManager::Get().FindConsoleVariable(TEXT("AV.Water.LogFrames")))
					{
						LogV->Set(TEXT("12.5"), ECVF_SetByConsole); // the water's side of each frame
					}
					BeginPart(3);
				}
				break;
			case 3: // moderate sea, texture origin at the bounds centre (the fix)
			case 4: // moderate sea, old texture origin (mesh origin)
			{
				// The swimmer's side of each frame (round 2: the head went -0.54 to +0.73 m here while
				// the pure step alone keeps it within 10 cm; this shows which input differs).
				{
					const UAVGravityMovementComponent* M = P->GetGravityMovement();
					const FAVWaterSample& BW = M->GetWaterAtEye();
					const AV::Water::SwimForces& F = M->GetSwimForces();
					const FVector Up = BW.bHasWater ? BW.Up : P->GetActorUpVector();
					UE_LOG(LogAVPlayer, Log, TEXT("AVWaterTest frame t %.3f dt %.4f | mode %s | head %+.3f body eye %+.3f lens shift %+.3f side %s | v up %+.3f m/s surf v %+.3f a %+.3f | in water %.2f net %+.2f buoy %.3f g"),
						P->GetWorld()->GetTimeSeconds(), Dt,
						P->GetMoveState() == EAVPlayerMoveState::Swimming ? TEXT("swim") : (P->GetMoveState() == EAVPlayerMoveState::Grounded ? TEXT("ground") : TEXT("other")),
						HW.bHasWater ? HW.Depth : -999.0, BW.bHasWater ? BW.Depth : -999.0, Rig->GetLensShiftM(), Rig->GetLensShiftM() < 0.0 ? TEXT("under") : (Rig->GetLensShiftM() > 0.0 ? TEXT("above") : (HW.Depth > 0.0 ? TEXT("under") : TEXT("above"))),
						(P->GetVelocity() | Up) * 0.01, BW.SurfaceVerticalSpeed, BW.SurfaceVerticalAccel,
						F.SubmergedFraction, F.NetVerticalAccel, F.BuoyancyAccel / 9.81);
				}
				// A shot a second. Round 4: the surface was missing in 7 of 21 shots, every one taken in
				// a trough with the camera below mean sea level, at normal frame times (not the stall).
				const int32 Slot = FMath::FloorToInt32(FloatPartTime);
				if (Slot >= 1 && Slot <= 12 && FloatPartTime - Dt < Slot)
				{
					const FString L = FString::Printf(TEXT("float_chop_%s_%02ds"), FloatPart == 3 ? TEXT("fixed") : TEXT("old_origin"), Slot);
					bShotTaken = false;
					LogState(*L);
					Shot(*L);
				}
				IConsoleVariable* TexV = IConsoleManager::Get().FindConsoleVariable(TEXT("AV.Water.TexOriginFromBounds"));
				if (FloatPart == 3 && FloatPartTime > 12.5)
				{
					EndPart(TEXT("moderate sea, ForceChop 1, texture origin at the bounds centre"));
					if (TexV) { SavedTexOrigin = TexV->GetString(); TexV->Set(TEXT("0"), ECVF_SetByConsole); }
					if (IConsoleVariable* LogV = IConsoleManager::Get().FindConsoleVariable(TEXT("AV.Water.LogFrames")))
					{
						LogV->Set(TEXT("12.5"), ECVF_SetByConsole);
					}
					BeginPart(4);
				}
				else if (FloatPart == 4 && FloatPartTime > 12.5)
				{
					EndPart(TEXT("moderate sea, ForceChop 1, OLD texture origin"));
					if (TexV) { TexV->Set(SavedTexOrigin.IsEmpty() ? TEXT("1") : *SavedTexOrigin, ECVF_SetByConsole); }
					if (Chop) { Chop->Set(SavedFloatChop.IsEmpty() ? TEXT("-1") : *SavedFloatChop, ECVF_SetByConsole); }
					return true;
				}
				break;
			}
			default:
				return true;
			}
			return false;
		}

		bool GlowCheck(const TCHAR* Base, double At, float Dt)
		{
			auto Cross = [&](double T) { return PhaseTime > T && PhaseTime - Dt <= T; };
			const int32 Num = GlowSteps().Num();
			if (Cross(At))
			{
				FreezePlayer(true);
				SetWorldSlow(true);
				if (IConsoleVariable* Chop = IConsoleManager::Get().FindConsoleVariable(TEXT("AV.Water.ForceChop")))
				{
					SavedChop = Chop->GetString();
					Chop->Set(TEXT("0"), ECVF_SetByConsole);
				}
			}
			if (Cross(At + 0.08))
			{
				// The visor's run-off (5 s after the lens comes out of the water) would cover the shots.
				if (IConsoleVariable* V = IConsoleManager::Get().FindConsoleVariable(TEXT("AV.Water.WetVisorDraw")))
				{
					SavedWetVisor = V->GetString();
					V->Set(TEXT("0"), ECVF_SetByConsole);
				}
				GlowHoldMoves = 0;
				PlaceEyeAboveWater();
			}
			// Round 1 placed the head twice, and the surface (the ripples the swimmer left, still
			// moving in held time) rose over it again before the surfaced shots: the lens ended 15 cm
			// under in all but one. The head is now held 4 cm up every frame until the last shot.
			if (PhaseTime > At + 0.1 && PhaseTime < At + 0.2 + GlowStepSeconds * Num)
			{
				PlaceEyeAboveWater(false);
			}
			for (int32 Gi = 0; Gi < Num; ++Gi)
			{
				const FGlowStep& G = GlowSteps()[Gi];
				const double T0 = At + 0.2 + GlowStepSeconds * Gi;
				if (Cross(T0))
				{
					if (G.CVar1) { SetGlowCVar(G.CVar1, G.Value1); }
					if (G.CVar2) { SetGlowCVar(G.CVar2, G.Value2); }
				}
				if (Cross(T0 + 0.35))
				{
					const FString L = FString::Printf(TEXT("%s_glow_%s"), Base, G.Label);
					bShotTaken = false;
					LogState(*L);
					Shot(*L);
				}
				if (Cross(T0 + 0.45))
				{
					RestoreGlowCVars();
				}
			}
			const double End = At + 0.2 + GlowStepSeconds * Num;
			if (Cross(End))
			{
				SetWorldSlow(false);
				FreezePlayer(false);
				if (IConsoleVariable* Chop = IConsoleManager::Get().FindConsoleVariable(TEXT("AV.Water.ForceChop")))
				{
					Chop->Set(SavedChop.IsEmpty() ? TEXT("-1") : *SavedChop, ECVF_SetByConsole);
				}
				SavedChop.Reset();
				if (IConsoleVariable* V = IConsoleManager::Get().FindConsoleVariable(TEXT("AV.Water.WetVisorDraw")))
				{
					V->Set(SavedWetVisor.IsEmpty() ? TEXT("1") : *SavedWetVisor, ECVF_SetByConsole);
				}
				SavedWetVisor.Reset();
				UE_LOG(LogAVPlayer, Log, TEXT("AVWaterTest: %s glow check held the head with %d moves."), Base, GlowHoldMoves);
			}
			return PhaseTime > End + 0.1;
		}

		/** Foam and ripples around the player now: logged with each wake shot; no foam = nothing to judge. */
		FAVWaterSurfaceStats WakeStats(const TCHAR* Label, bool bNeedFoam) const
		{
			const AAVPlayerCharacter* P = Player.Get();
			const UAVServiceRegistry* Registry = P ? UAVServiceRegistry::Get(P) : nullptr;
			const IAVWaterQuery* WaterQ = Registry ? Registry->Get<IAVWaterQuery>() : nullptr;
			FAVWaterSurfaceStats S;
			if (WaterQ)
			{
				S = WaterQ->SampleSurfaceStats(P->GetActorLocation(), 4.0f);
			}
			UE_LOG(LogAVPlayer, Log, TEXT("AVWaterTest: [%s] wake within 4 m: max foam %.2f, foam > 0.1 on %.0f %%, max slope %.3f, max height %.3f m%s"),
				Label, S.MaxFoam, S.FoamCover * 100.0f, S.MaxSlope, S.MaxHeight,
				(bNeedFoam && S.MaxFoam < 0.1f) ? TEXT("  FAILED: no foam to judge") : TEXT(""));
			return S;
		}

		/** What view rays across the lower screen hit: terrain distance, the sea surface, the water there. */
		void Probe() const
		{
			AAVPlayerCharacter* P = Player.Get();
			APlayerController* PC = P ? Cast<APlayerController>(P->GetController()) : nullptr;
			UWorld* World = P ? P->GetWorld() : nullptr;
			const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(P);
			const IAVWaterQuery* WaterQ = Registry ? Registry->Get<IAVWaterQuery>() : nullptr;
			if (!PC || !World || !WaterQ)
			{
				return;
			}
			int32 SX = 0, SY = 0;
			PC->GetViewportSize(SX, SY);
			const FAVWaterSample Here = WaterQ->QueryWater(PC->PlayerCameraManager->GetCameraLocation());
			UE_LOG(LogAVPlayer, Log, TEXT("AVWaterTest: probe camera water %s depth %+.2f column %.2f surface normal z-dot %.3f"),
				Here.bHasWater ? TEXT("yes") : TEXT("no"), Here.Depth, Here.ColumnDepth, Here.bHasWater ? (Here.SurfaceNormal | Here.Up) : 0.0);
			// Lakes nearby: a lake disc above sea level reaching over the beach is a suspect for the
			// black water there (round 7: only hiding all water cleared it).
			{
				UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(P);
				const IAVPlanetSurface* Surface = (Frames && Registry) ? Cast<IAVPlanetSurface>(Registry->GetRaw(UAVPlanetSurface::StaticClass(), Frames->GetActiveFrameId())) : nullptr;
				double Sea = 0.0;
				if (Surface && Surface->GetSeaLevelRadius(Sea))
				{
					const AV::DVec3 CamL = Frames->EngineToFrameLocal(PC->PlayerCameraManager->GetCameraLocation());
					TArray<FAVWaterBody> Lakes;
					Surface->GetLakes(FVector3d(CamL.X, CamL.Y, CamL.Z), 3000.0, Lakes);
					for (const FAVWaterBody& L : Lakes)
					{
						const AV::DVec3 C{L.CentreDirection.X, L.CentreDirection.Y, L.CentreDirection.Z};
						const double Dist = (C.Normalized() * CamL.Length() - CamL).Length();
						UE_LOG(LogAVPlayer, Log, TEXT("AVWaterTest: probe lake %llu centre %.0f m away, shore radius %.0f m (disc %.0f m), level %+.2f m vs sea%s"),
							(unsigned long long)L.Id, Dist, L.ShoreRadius, L.ShoreRadius * 1.12, L.SurfaceRadius - Sea, L.bFrozen ? TEXT(", frozen") : TEXT(""));
					}
					UE_LOG(LogAVPlayer, Log, TEXT("AVWaterTest: probe %d lakes within 3 km."), Lakes.Num());
				}
			}
			for (const double Fy : {0.45, 0.55, 0.7, 0.85})
			{
				for (const double Fx : {0.1, 0.5, 0.75, 0.9})
				{
					FVector O, D;
					if (!PC->DeprojectScreenPositionToWorld(Fx * SX, Fy * SY, O, D))
					{
						continue;
					}
					FHitResult Hit;
					FCollisionQueryParams Q(SCENE_QUERY_STAT(AVWaterProbe), true, P);
					const bool bHit = World->LineTraceSingleByChannel(Hit, O, O + D * 1.0e6, ECC_Visibility, Q);
					// March for the first point under the water surface (5 m steps, then 2 cm bisection).
					double WetAt = -1.0, Column = 0.0;
					double Prev = 0.0;
					const double MaxT = bHit ? Hit.Distance : 1.0e6;
					for (double T = 50.0; T <= FMath::Min(MaxT, 300000.0); T += 500.0)
					{
						const FAVWaterSample S = WaterQ->QueryWater(O + D * T);
						if (S.bHasWater && S.Depth > 0.0)
						{
							double A = Prev, B = T;
							for (int32 K = 0; K < 14; ++K)
							{
								const double M = 0.5 * (A + B);
								const FAVWaterSample SM = WaterQ->QueryWater(O + D * M);
								(SM.bHasWater && SM.Depth > 0.0 ? B : A) = M;
							}
							WetAt = B;
							Column = S.ColumnDepth;
							break;
						}
						Prev = T;
					}
					const FString What = bHit && Hit.GetComponent() ? Hit.GetComponent()->GetName() : FString(TEXT("-"));
					UE_LOG(LogAVPlayer, Log, TEXT("AVWaterTest: probe screen (%.2f, %.2f) pitch %+.1f deg | hit %s at %.1f m | water surface at %.1f m (column %.1f m)"),
						Fx, Fy, FMath::RadiansToDegrees(FMath::Asin(FMath::Clamp(D | P->GetActorUpVector(), -1.0, 1.0))),
						*What, bHit ? Hit.Distance * 0.01 : -1.0, WetAt * 0.01, Column);
				}
			}
		}

		/** Latitude, longitude (deg) and frame-local position of the player. */
		bool PlayerLatLon(AV::DVec3& OutPos, double& OutLat, double& OutLon) const
		{
			const AAVPlayerCharacter* P = Player.Get();
			const UAVFrameSubsystem* Frames = P ? UAVFrameSubsystem::Get(P) : nullptr;
			if (!Frames)
			{
				return false;
			}
			OutPos = Frames->EngineToFrameLocal(P->GetActorLocation());
			const AV::DVec3 U = OutPos.Normalized();
			OutLat = FMath::RadiansToDegrees(FMath::Asin(FMath::Clamp(U.Z, -1.0, 1.0)));
			OutLon = FMath::RadiansToDegrees(FMath::Atan2(U.Y, U.X));
			return true;
		}

		/**
		 * One line that pins the view for comparing runs: where (lat/lon), which way the camera
		 * looks (compass heading, pitch), the sun (elevation, azimuth, local solar time) and the
		 * shore the climb-out headed for.
		 */
		void LogState(const TCHAR* Label) const
		{
			const AAVPlayerCharacter* P = Player.Get();
			const UAVFrameSubsystem* Frames = P ? UAVFrameSubsystem::Get(P) : nullptr;
			const APlayerController* PC = P ? Cast<APlayerController>(P->GetController()) : nullptr;
			AV::DVec3 Pos;
			double Lat = 0.0, Lon = 0.0;
			if (!Frames || !PC || !PC->PlayerCameraManager || !PlayerLatLon(Pos, Lat, Lon))
			{
				return;
			}
			const AV::DVec3 Up = Pos.Normalized();
			const AV::DVec3 Axis{0.0, 0.0, 1.0};
			AV::DVec3 East = AV::Cross(Axis, Up);
			East = East.Length() > 1e-9 ? East.Normalized() : AV::DVec3{1.0, 0.0, 0.0};
			const AV::DVec3 North = AV::Cross(Up, East);
			auto Compass = [&](const AV::DVec3& D)
			{
				const double H = FMath::RadiansToDegrees(FMath::Atan2(AV::Dot(D, East), AV::Dot(D, North)));
				return H < 0.0 ? H + 360.0 : H;
			};
			const FVector CamE = PC->PlayerCameraManager->GetCameraLocation();
			const FVector FwdE = PC->PlayerCameraManager->GetCameraRotation().Vector();
			const AV::DVec3 Fwd = (Frames->EngineToFrameLocal(CamE + FwdE * 100.0) - Frames->EngineToFrameLocal(CamE)).Normalized();
			const double Pitch = FMath::RadiansToDegrees(FMath::Asin(FMath::Clamp(AV::Dot(Fwd, Up), -1.0, 1.0)));
			const AV::DVec3 Sun = AV::Solar::StarDirectionLocal(Frames->GetActiveFrameState(), Pos);
			const double SunEl = FMath::RadiansToDegrees(AV::Solar::Elevation(Pos, Sun));
			const double Hours = AV::Solar::LocalSolarHours(Pos, Sun);
			const AV::DVec3 ShoreL = (Frames->EngineToFrameLocal(CamE + ShoreDir * 100.0) - Frames->EngineToFrameLocal(CamE)).Normalized();
			// Where the sky light's real-time capture is taken, against sea level (the atmosphere's
			// bottom): a capture from below it sees the dark "ground" all round.
			double SkyAlt = -9999.0, SkyDist = -1.0, CamAlt = -9999.0;
			const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(P);
			const IAVPlanetSurface* Surface = Registry ? Cast<IAVPlanetSurface>(Registry->GetRaw(UAVPlanetSurface::StaticClass(), Frames->GetActiveFrameId())) : nullptr;
			double SeaR = 0.0;
			if (Surface && Surface->GetSeaLevelRadius(SeaR))
			{
				CamAlt = Frames->EngineToFrameLocal(CamE).Length() - SeaR;
				for (TActorIterator<ASkyLight> It(P->GetWorld()); It; ++It)
				{
					SkyAlt = Frames->EngineToFrameLocal(It->GetActorLocation()).Length() - SeaR;
					SkyDist = FVector::Dist(It->GetActorLocation(), CamE) * 0.01;
					break;
				}
			}
			if (GEngine)
			{
				GEngine->Exec(P->GetWorld(), *FString::Printf(TEXT("AV.Water.TraceNow %s"), Label));
			}
			UE_LOG(LogAVPlayer, Log, TEXT("AVWaterTest: state [%s] site %.4f %.4f | view heading %.0f deg pitch %+.0f (geographic: east = +longitude) | sun %+.1f deg azimuth %.0f, local %.2f h | shore heading %.0f deg | camera %+.2f m, sky light %+.2f m above sea level, %.1f m away"),
				Label, Lat, Lon, Compass(Fwd), Pitch, SunEl, Compass(Sun), Hours, Compass(ShoreL), CamAlt, SkyAlt, SkyDist);
		}

		/** Nearest water MinDepth deep, with dry ground within 600 m, to AV.Player.WaterTestSite. */
		bool FindPinnedSite(AV::DVec3& OutDir) const
		{
			TArray<FString> Parts;
			CVarWaterTestSite.GetValueOnGameThread().ParseIntoArrayWS(Parts);
			if (Parts.Num() < 2)
			{
				return false;
			}
			const AAVPlayerCharacter* P = Player.Get();
			UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(P);
			const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(P);
			const IAVPlanetSurface* Surface = (Frames && Registry) ? Cast<IAVPlanetSurface>(Registry->GetRaw(UAVPlanetSurface::StaticClass(), Frames->GetActiveFrameId())) : nullptr;
			if (!Surface)
			{
				return false;
			}
			const double Lat = FMath::DegreesToRadians(FCString::Atod(*Parts[0]));
			const double Lon = FMath::DegreesToRadians(FCString::Atod(*Parts[1]));
			const AV::DVec3 Up{FMath::Cos(Lat) * FMath::Cos(Lon), FMath::Cos(Lat) * FMath::Sin(Lon), FMath::Sin(Lat)};
			const AV::DVec3 Axis = FMath::Abs(Up.Z) < 0.9 ? AV::DVec3{0, 0, 1} : AV::DVec3{1, 0, 0};
			const AV::DVec3 East = AV::Cross(Axis, Up).Normalized();
			const AV::DVec3 North = AV::Cross(Up, East);
			const double R = Surface->GetMeanRadius();
			auto At = [&](const AV::DVec3& From, const AV::DVec3& T, double D) { return (From * FMath::Cos(D / R) + T * FMath::Sin(D / R)).Normalized(); };
			auto Deep = [&](const AV::DVec3& Q)
			{
				const FAVSurfacePoint S = Surface->QuerySurface(FVector3d(Q.X, Q.Y, Q.Z), 0);
				return S.bUnderwater && S.WaterSurfaceHeight - S.Height >= MinDepth;
			};
			// Rings 100 m apart out to 8 km, 36 spokes, in a fixed order: the same terrain gives the
			// same site every run.
			for (double Ring = 0.0; Ring <= 8000.0; Ring += 100.0)
			{
				const int32 Spokes = Ring <= 0.0 ? 1 : 36;
				for (int32 I = 0; I < Spokes; ++I)
				{
					const double A = UE_DOUBLE_TWO_PI * I / Spokes;
					const AV::DVec3 Q = Ring <= 0.0 ? Up : At(Up, East * FMath::Cos(A) + North * FMath::Sin(A), Ring);
					if (!Deep(Q))
					{
						continue;
					}
					const AV::DVec3 QAxis = FMath::Abs(Q.Z) < 0.9 ? AV::DVec3{0, 0, 1} : AV::DVec3{1, 0, 0};
					const AV::DVec3 QE = AV::Cross(QAxis, Q).Normalized();
					const AV::DVec3 QN = AV::Cross(Q, QE);
					for (int32 K = 0; K < 8; ++K)
					{
						const double B = UE_DOUBLE_TWO_PI * K / 8.0;
						for (double D = 50.0; D <= 600.0; D += 50.0)
						{
							const AV::DVec3 Dry = At(Q, QE * FMath::Cos(B) + QN * FMath::Sin(B), D);
							if (!Surface->QuerySurface(FVector3d(Dry.X, Dry.Y, Dry.Z), 0).bUnderwater)
							{
								OutDir = Q;
								UE_LOG(LogAVPlayer, Log, TEXT("AVWaterTest: pinned site %.0f m from %s, %.0f m deep water, shore %.0f m away."),
									Ring, *CVarWaterTestSite.GetValueOnGameThread(), MinDepth, D);
								return true;
							}
						}
					}
				}
			}
			UE_LOG(LogAVPlayer, Warning, TEXT("AVWaterTest: no %.0f m deep water with a shore within 8 km of %s; searching by the sun."), MinDepth, *CVarWaterTestSite.GetValueOnGameThread());
			return false;
		}

		/**
		 * A test site: water at least MinDepth deep, in daylight (sun above 20 degrees, so the
		 * underwater light and Snell's window are judged in sun, not at a polar dawn), with dry
		 * ground within 500 m so the climb-out runs. Scans latitudes +-5..50 every 5 degrees and
		 * longitudes every 10 (one surface query each), then checks shores for the sunniest.
		 */
		bool FindSite(AV::DVec3& OutDir) const
		{
			const AAVPlayerCharacter* P = Player.Get();
			UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(P);
			const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(P);
			const IAVPlanetSurface* Surface = (Frames && Registry) ? Cast<IAVPlanetSurface>(Registry->GetRaw(UAVPlanetSurface::StaticClass(), Frames->GetActiveFrameId())) : nullptr;
			if (!Surface)
			{
				return false;
			}
			const IAVWeatherQuery* Weather = Registry->Get<IAVWeatherQuery>();
			const double R = Surface->GetMeanRadius();
			struct FCandidate { AV::DVec3 Dir; double Sun; };
			TArray<FCandidate> Wet;
			for (int32 La = -10; La <= 10; ++La)
			{
				if (La == 0)
				{
					continue;
				}
				const double Lat = FMath::DegreesToRadians(5.0 * La);
				for (int32 Lo = 0; Lo < 36; ++Lo)
				{
					const double Lon = FMath::DegreesToRadians(10.0 * Lo);
					const AV::DVec3 Dir{FMath::Cos(Lat) * FMath::Cos(Lon), FMath::Cos(Lat) * FMath::Sin(Lon), FMath::Sin(Lat)};
					const FAVSurfacePoint C = Surface->QuerySurface(FVector3d(Dir.X, Dir.Y, Dir.Z), 0);
					if (!C.bUnderwater || C.WaterSurfaceHeight - C.Height < MinDepth)
					{
						continue;
					}
					double Sun = 45.0;
					if (Weather)
					{
						Sun = Weather->QueryWeather(Frames->FrameLocalToEngine(Dir * (R + C.WaterSurfaceHeight))).SunElevationDeg;
					}
					if (Sun >= 20.0)
					{
						Wet.Add({Dir, Sun});
					}
				}
			}
			Wet.Sort([](const FCandidate& A, const FCandidate& B) { return A.Sun > B.Sun; });
			// From the 12 sunniest deep spots march out in 8 directions (~5k queries at most): the first point
			// still MinDepth deep with dry ground within 500 m of it is the site.
			int32 Checked = 0;
			for (const FCandidate& C : Wet)
			{
				if (++Checked > 12)
				{
					break;
				}
				const AV::DVec3 Up = C.Dir;
				const AV::DVec3 Axis = FMath::Abs(Up.Z) < 0.9 ? AV::DVec3{0, 0, 1} : AV::DVec3{1, 0, 0};
				const AV::DVec3 East = AV::Cross(Axis, Up).Normalized();
				const AV::DVec3 North = AV::Cross(Up, East);
				for (int32 K = 0; K < 8; ++K)
				{
					const double A = UE_DOUBLE_TWO_PI * K / 8.0;
					const AV::DVec3 T = East * FMath::Cos(A) + North * FMath::Sin(A);
					// March outwards in 150 m steps until the ground comes up (up to 6 km), keeping
					// the last point that is still MinDepth deep.
					AV::DVec3 LastDeep = Up;
					for (double D = 150.0; D <= 6000.0; D += 150.0)
					{
						const AV::DVec3 Q = (Up * FMath::Cos(D / R) + T * FMath::Sin(D / R)).Normalized();
						const FAVSurfacePoint S = Surface->QuerySurface(FVector3d(Q.X, Q.Y, Q.Z), 0);
						if (!S.bUnderwater)
						{
							break;
						}
						if (S.WaterSurfaceHeight - S.Height >= MinDepth)
						{
							LastDeep = Q;
						}
					}
					// Distance from LastDeep to the first dry point along T.
					const AV::DVec3 Probe = LastDeep;
					for (double D = 50.0; D <= 500.0; D += 50.0)
					{
						const AV::DVec3 Q = (Probe * FMath::Cos(D / R) + T * FMath::Sin(D / R)).Normalized();
						if (!Surface->QuerySurface(FVector3d(Q.X, Q.Y, Q.Z), 0).bUnderwater)
						{
							OutDir = Probe;
							UE_LOG(LogAVPlayer, Log, TEXT("AVWaterTest: site at sun %.0f deg, shore %.0f m away (%d candidates)."), C.Sun, D, Wet.Num());
							return true;
						}
					}
				}
			}
			return false;
		}

		/** Direction (engine axes, tangent) to the nearest dry ground within 2.5 km, by rings outwards. */
		bool FindShore(FVector& OutDir, double& OutDistanceM) const
		{
			const AAVPlayerCharacter* P = Player.Get();
			UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(P);
			const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(P);
			const IAVPlanetSurface* Surface = (Frames && Registry) ? Cast<IAVPlanetSurface>(Registry->GetRaw(UAVPlanetSurface::StaticClass(), Frames->GetActiveFrameId())) : nullptr;
			if (!Surface)
			{
				return false;
			}
			const AV::DVec3 Here = Frames->EngineToFrameLocal(P->GetActorLocation());
			const AV::DVec3 Up = Here.Normalized();
			const AV::DVec3 Axis = FMath::Abs(Up.Z) < 0.9 ? AV::DVec3{0, 0, 1} : AV::DVec3{1, 0, 0};
			const AV::DVec3 East = AV::Cross(Axis, Up).Normalized();
			const AV::DVec3 North = AV::Cross(Up, East);
			const double R = Surface->GetMeanRadius();
			// 5 degree spokes, rings 10% apart: at most ~3k surface queries (a short hitch, test only).
			for (double Ring = 15.0; Ring <= 2500.0; Ring += FMath::Max(15.0, Ring * 0.1))
			{
				const int32 N = 72;
				for (int32 I = 0; I < N; ++I)
				{
					const double A = UE_DOUBLE_TWO_PI * I / N;
					const AV::DVec3 Tangent = East * FMath::Cos(A) + North * FMath::Sin(A);
					const AV::DVec3 Dir = (Up * FMath::Cos(Ring / R) + Tangent * FMath::Sin(Ring / R)).Normalized();
					if (!Surface->QuerySurface(FVector3d(Dir.X, Dir.Y, Dir.Z), 0).bUnderwater)
					{
						OutDir = AV::ToFVector(Tangent); // frame axes = engine axes (translation only)
						OutDistanceM = Ring;
						UE_LOG(LogAVPlayer, Log, TEXT("AVWaterTest: nearest shore %.0f m away."), Ring);
						return true;
					}
				}
			}
			return false;
		}

		bool Tick(float Dt)
		{
			AAVPlayerCharacter* P = Player.Get();
			if (!P || !P->GetGravityMovement())
			{
				Handle.Reset();
				return false;
			}
			PhaseTime += Dt;
			const FAVWaterSample& W = P->GetGravityMovement()->GetWaterAtEye();
			const double Depth = W.bHasWater ? W.Depth : -999.0;
			const bool bSwimming = P->GetMoveState() == EAVPlayerMoveState::Swimming;
			PeakDepth = FMath::Max(PeakDepth, Depth);
			const double DiveTarget = FMath::Min(20.0, 0.7 * FMath::Max(W.ColumnDepth, 1.0));

			switch (Phase)
			{
			case EPhase::Arrive:
				Input(FVector2D::ZeroVector, 0.0f, false);
				if ((bSwimming && PhaseTime > 2.0 && Depth < 0.0) || PhaseTime > 30.0)
				{
					Report(bSwimming ? (Depth < 0.0 ? TEXT("arrived, floating head-out") : TEXT("swimming but still under after 30 s")) : TEXT("FAILED to enter swim mode in 30 s"));
					// Same sun every run. Set here, not in Start: AV.Sky.SetTime reads the local time
					// at the camera, which was still at the old place on the frame of the teleport
					// (round 7: "12.10 h" set, base read 11:35 and sun +0.3 deg).
					const float Hours = CVarWaterTestTime.GetValueOnGameThread();
					if (Hours >= 0.0f && GEngine)
					{
						GEngine->Exec(P->GetWorld(), *FString::Printf(TEXT("AV.Sky.SetTime %.3f"), Hours));
						UE_LOG(LogAVPlayer, Log, TEXT("AVWaterTest: local time set to %.2f h at the site (AV.Player.WaterTestTime)."), Hours);
					}
					LogState(TEXT("site"));
					Enter(EPhase::Float);
				}
				break;
			case EPhase::Float:
				P->SetViewPitchDegrees(0.0f);
				if (TickFloat(P, Dt)) { Enter(EPhase::LookDown); }
				break;
			case EPhase::LookDown:
				P->SetViewPitchDegrees(-35.0f);
				if (PhaseTime > 2.0) { Shot(); }
				if (GlowCheck(TEXT("look_down"), 2.1, Dt)) { Enter(EPhase::Swim); }
				break;
			case EPhase::Swim:
				P->SetViewPitchDegrees(0.0f);
				Input(FVector2D(0.0, 1.0), 0.0f, false);
				if (PhaseTime > 5.0) { Shot(); Enter(EPhase::Sprint); }
				break;
			case EPhase::Sprint:
				Input(FVector2D(0.0, 1.0), 0.0f, true);
				if (PhaseTime > 3.0) { Shot(); Enter(EPhase::Dive); }
				break;
			case EPhase::Dive:
				P->SetViewPitchDegrees(-60.0f);
				Input(FVector2D(0.0, 1.0), -1.0f, true);
				if (Depth >= DiveTarget || PhaseTime > 45.0)
				{
					Report(Depth >= DiveTarget ? TEXT("reached dive depth") : TEXT("dive timed out"));
					Enter(EPhase::HoldDeep);
				}
				break;
			case EPhase::HoldDeep:
				Input(FVector2D::ZeroVector, 0.0f, false);
				P->SetViewPitchDegrees(0.0f);
				if (PhaseTime > 4.0) { Shot(); Enter(EPhase::LookUp); }
				break;
			case EPhase::LookUp:
				// 45 degrees up: the window's edge (48.6 degrees from the zenith) crosses the middle of
				// the view. At 80 (rounds 1-4) the whole frame sat inside the window, so no edge showed.
				P->SetViewPitchDegrees(45.0f);
				if (PhaseTime > 2.5) { Shot(); Enter(EPhase::LookBed); }
				break;
			case EPhase::LookBed:
				P->SetViewPitchDegrees(-70.0f);
				if (PhaseTime > 2.5) { Shot(); Enter(EPhase::Ascend); }
				break;
			case EPhase::Ascend:
				P->SetViewPitchDegrees(30.0f);
				Input(FVector2D::ZeroVector, 1.0f, true);
				if ((Depth < -0.05 && PhaseTime > 1.0) || PhaseTime > 60.0)
				{
					Report(Depth < -0.05 ? TEXT("surfaced") : TEXT("ascent timed out"));
					Enter(EPhase::Surfaced);
				}
				break;
			case EPhase::Surfaced:
				Input(FVector2D::ZeroVector, 0.0f, false);
				P->SetViewPitchDegrees(0.0f);
				if (PhaseTime > 0.6) { Shot(); }
				if (GlowCheck(TEXT("surfaced"), 0.7, Dt) && PhaseTime > 3.0)
				{
					FVector Dir;
					double ShoreM = 0.0;
					if (FindShore(Dir, ShoreM))
					{
						ShoreDir = Dir;
						ShoreLimit = 60.0 + ShoreM / 2.5; // sprint is 3.2 m/s
						Enter(EPhase::ToShore);
					}
					else
					{
						Report(TEXT("no shore within 2.5 km, skipping the climb-out"));
						Enter(EPhase::Splash);
					}
				}
				break;
			case EPhase::ToShore:
				P->FaceDirection(ShoreDir);
				P->SetViewPitchDegrees(0.0f);
				Input(FVector2D(0.0, 1.0), 0.0f, true);
				if (P->GetMoveState() == EAVPlayerMoveState::Grounded && PhaseTime > 1.0)
				{
					Report(TEXT("out of the water"));
					FreezeTerrain(true);
					Input(FVector2D::ZeroVector, 0.0f, false);
					P->FaceDirection(-ShoreDir);
					Enter(EPhase::Splash);
				}
				else if (PhaseTime > ShoreLimit)
				{
					Report(TEXT("FAILED to reach and climb the shore in time"));
					Enter(EPhase::Splash);
				}
				break;
			case EPhase::Splash:
				Input(FVector2D::ZeroVector, 0.0f, false);
				P->SetViewPitchDegrees(-12.0f); // look down a little at the splash ahead
				if (PhaseTime - Dt <= 0.0)
				{
					bImpactShot = bImpactLateShot = false;
				}
				RunSplash(P, Dt);
				// The splash at impact and 0.3 s on, with the field's rings and foam on the same frame.
				if (PhaseTime > 1.0 && !bImpactShot)
				{
					bImpactShot = true;
					bShotTaken = false;
					LogState(TEXT("splash_impact"));
					Shot(TEXT("splash_impact"));
				}
				else if (PhaseTime > 1.3 && !bImpactLateShot)
				{
					bImpactLateShot = true;
					bShotTaken = false;
					LogState(TEXT("splash_plus_0_3s"));
					Shot(TEXT("splash_plus_0_3s"));
				}
				if (PhaseTime > 1.35)
				{
					LogState(TEXT("splash"));
					bShotTaken = false;
					Shot();
					SplashFrameMs[0] = SplashFrames > 0 ? SplashSeconds * 1000.0 / SplashFrames : 0.0;
					Enter(bShots ? EPhase::Diag : EPhase::Done);
					DiagIndex = 0;
				}
				break;
			case EPhase::SplashNoDraw:
				// The same splash with the spray simulated but not drawn: the difference in frame time
				// is the spray's draw cost (round 6: ~4 ms render-thread Draw, cause unclear).
				Input(FVector2D::ZeroVector, 0.0f, false);
				P->SetViewPitchDegrees(-12.0f);
				if (PhaseTime - Dt <= 0.0)
				{
					SetDiagCVar(TEXT("AV.Water.SprayDraw"), TEXT("0"));
				}
				RunSplash(P, Dt);
				if (PhaseTime > 1.35)
				{
					SplashFrameMs[1] = SplashFrames > 0 ? SplashSeconds * 1000.0 / SplashFrames : 0.0;
					RestoreDiagCVar(TEXT("AV.Water.SprayDraw"));
					Enter(EPhase::SplashWarm);
				}
				break;
			case EPhase::SplashWarm:
				// Drawn again, now that the spray's shaders and pipeline states exist: the first
				// splash of a session can include their creation (render-thread hitches).
				Input(FVector2D::ZeroVector, 0.0f, false);
				P->SetViewPitchDegrees(-12.0f);
				RunSplash(P, Dt);
				if (PhaseTime > 1.35)
				{
					SplashFrameMs[2] = SplashFrames > 0 ? SplashSeconds * 1000.0 / SplashFrames : 0.0;
					Shot();
					UE_LOG(LogAVPlayer, Log, TEXT("AVWaterTest: splash frame time: first %.2f ms, simulated only %.2f ms, drawn again %.2f ms (draw cost %.2f ms warm, %.2f ms first)."),
						SplashFrameMs[0], SplashFrameMs[1], SplashFrameMs[2], SplashFrameMs[2] - SplashFrameMs[1], SplashFrameMs[0] - SplashFrameMs[1]);
					Enter(EPhase::Done);
				}
				break;
			case EPhase::Diag:
			{
				// Each step: switch one feature off, let Lumen and the shadows settle 1.5 s, shoot, restore.
				Input(FVector2D::ZeroVector, 0.0f, false);
				P->SetViewPitchDegrees(-12.0f);
				const TArray<FDiagStep>& Steps = DiagSteps();
				if (DiagIndex >= Steps.Num())
				{
					CycleIndex = 0;
					Enter(CVarWaterTestCycles.GetValueOnGameThread() ? EPhase::CycleOut : EPhase::SplashNoDraw);
					break;
				}
				const FDiagStep& Step = Steps[DiagIndex];
				if (PhaseTime - Dt <= 0.0)
				{
					if (DiagIndex == 0)
					{
						LogState(TEXT("base"));
						Probe();
					}
					SetDiagCVar(Step.CVar, Step.Value);
				}
				if (Step.bCameraCut && PhaseTime < 0.08)
				{
					if (APlayerController* PC = Cast<APlayerController>(P->GetController()))
					{
						if (PC->PlayerCameraManager)
						{
							PC->PlayerCameraManager->SetGameCameraCutThisFrame();
						}
					}
				}
				if (PhaseTime > Step.ShotAt)
				{
					if (!bShotTaken)
					{
						LogState(Step.Label);
					}
					Shot(Step.Label);
				}
				if (PhaseTime > Step.ShotAt + 0.4)
				{
					RestoreDiagCVar(Step.CVar);
					++DiagIndex;
					PhaseTime = 0.0;
					bShotTaken = false;
				}
				break;
			}
			case EPhase::CycleOut:
			{
				if (CycleIndex >= Cycles().Num())
				{
					Enter(EPhase::SplashNoDraw);
					break;
				}
				if (PhaseTime - Dt <= 0.0)
				{
					UE_LOG(LogAVPlayer, Log, TEXT("AVWaterTest: cycle %d (%s): back into the sea."), CycleIndex, Cycles()[CycleIndex].Label);
					SetDiagCVar(Cycles()[CycleIndex].CVar, Cycles()[CycleIndex].Value);
				}
				P->FaceDirection(-ShoreDir);
				P->SetViewPitchDegrees(0.0f);
				Input(FVector2D(0.0, 1.0), 0.0f, true);
				if ((bSwimming && PhaseTime > 1.0) || PhaseTime > 40.0)
				{
					Report(bSwimming ? TEXT("cycle: swimming") : TEXT("cycle: FAILED to reach swimming depth in 40 s"));
					Enter(EPhase::CycleDive);
				}
				break;
			}
			case EPhase::CycleDive:
				Input(FVector2D::ZeroVector, -1.0f, false);
				if (PhaseTime > 2.5)
				{
					Report(Depth > 0.0 ? TEXT("cycle: dived, camera under") : TEXT("cycle: dive did not take the camera under"));
					Enter(EPhase::CycleBack);
				}
				break;
			case EPhase::CycleBack:
				P->FaceDirection(ShoreDir);
				P->SetViewPitchDegrees(0.0f);
				Input(FVector2D(0.0, 1.0), PhaseTime < 3.0 ? 1.0f : 0.0f, true);
				if ((P->GetMoveState() == EAVPlayerMoveState::Grounded && PhaseTime > 1.0) || PhaseTime > 60.0)
				{
					Report(PhaseTime > 60.0 ? TEXT("cycle: FAILED to climb back out in 60 s") : TEXT("cycle: out of the water"));
					Input(FVector2D::ZeroVector, 0.0f, false);
					P->FaceDirection(-ShoreDir);
					CycleShot = 0;
					bDownShot = false;
					bWakeShot = false;
					Enter(EPhase::CycleWatch);
				}
				break;
			case EPhase::CycleWatch:
			{
				Input(FVector2D::ZeroVector, 0.0f, false);
				// Every cycle: one close look down at the fresh wake (rings and froth, per variant),
				// then -12 degrees.
				const bool bWakeLook = PhaseTime < 0.8;
				P->SetViewPitchDegrees(bWakeLook ? -45.0f : -12.0f);
				if (bWakeLook && PhaseTime > 0.5 && !bWakeShot)
				{
					bWakeShot = true;
					bShotTaken = false;
					const FString Wake = FString::Printf(TEXT("cycle_%d_%s_wake"), CycleIndex, Cycles()[CycleIndex].Label);
					LogState(*Wake);
					WakeStats(*Wake, false);
					Shot(*Wake);
					if (CVarWaterTestLook.GetValueOnGameThread())
					{
						// Hold this frame and take it apart (the ovals and glows were in it).
						RestoreDiagCVar(Cycles()[CycleIndex].CVar);
						SetWorldSlow(true);
						ElimIndex = 0;
						Enter(EPhase::Elim);
						BeginElimStep();
						break;
					}
				}
				// Beside t01: the same moment looking down at the near water (pitch -45).
				// (held until +0.6 s so the screenshot, taken a frame or two later, still looks down)
				if (CycleShot == 1 && PhaseTime > CycleShotTimes[0] + 0.15 && PhaseTime < CycleShotTimes[0] + 0.6)
				{
					P->SetViewPitchDegrees(-45.0f);
					if (!bDownShot && PhaseTime > CycleShotTimes[0] + 0.3)
					{
						bDownShot = true;
						const FString Down = FString::Printf(TEXT("cycle_%d_%s_t01_down"), CycleIndex, Cycles()[CycleIndex].Label);
						bShotTaken = false;
						LogState(*Down);
						Shot(*Down);
					}
				}
				if (CycleShot < NumCycleShots && PhaseTime > CycleShotTimes[CycleShot])
				{
					const FString Label = FString::Printf(TEXT("cycle_%d_%s_t%02d"), CycleIndex, Cycles()[CycleIndex].Label, int32(CycleShotTimes[CycleShot]));
					bShotTaken = false;
					LogState(*Label);
					Shot(*Label);
					++CycleShot;
				}
				if (CycleShot >= NumCycleShots && PhaseTime > CycleShotTimes[NumCycleShots - 1] + 0.4)
				{
					RestoreDiagCVar(Cycles()[CycleIndex].CVar);
					++CycleIndex;
					Enter(EPhase::CycleOut);
				}
				break;
			}
			case EPhase::Elim:
			{
				// The held frame: same view, one suspect hidden per step (0.35 s real time each to
				// apply, then the shot; restore at 0.5 s).
				Input(FVector2D::ZeroVector, 0.0f, false);
				P->SetViewPitchDegrees(-45.0f);
				if (PhaseTime > 0.35 && !bShotTaken)
				{
					const FString Label = FString::Printf(TEXT("elim_%02d_%s"), ElimIndex, ElimSteps()[ElimIndex].Label);
					LogState(*Label);
					Shot(*Label);
				}
				if (PhaseTime > 0.5)
				{
					EndElimStep();
					++ElimIndex;
					PhaseTime = 0.0;
					bShotTaken = false;
					if (ElimIndex >= ElimSteps().Num())
					{
						SetWorldSlow(false);
						Enter(EPhase::WadeIn);
					}
					else
					{
						BeginElimStep();
					}
				}
				break;
			}
			case EPhase::WadeIn:
			{
				// From the beach walk out until the water is 0.5-0.7 m deep over the soles.
				const double Wade = P->GetGravityMovement()->GetWadeDepth();
				P->FaceDirection(-ShoreDir);
				P->SetViewPitchDegrees(-20.0f);
				Input(FVector2D(0.0, (bSwimming || Wade > 0.7) ? -1.0 : 1.0), 0.0f, false);
				if ((Wade > 0.5 && Wade < 0.7 && !bSwimming) || PhaseTime > 25.0)
				{
					Report(PhaseTime > 25.0 ? TEXT("wade: FAILED to reach 0.5-0.7 m in 25 s, wading where it stands") : TEXT("wade: 0.5-0.7 m deep"));
					Input(FVector2D::ZeroVector, 0.0f, false);
					WadeStep = 0;
					bWadeReady = false;
					Enter(EPhase::Wade);
				}
				break;
			}
			case EPhase::Wade:
			{
				// Along the shore. Steps: walk, sprint and sprint at the old ring push in 0.5-0.7 m,
				// then a walk in 0.9-1.1 m (waist deep). Each step first walks to its depth band, moves
				// 3 s (shot at 2.5 s), stops, and once below 0.3 m/s (or 2.5 s) shoots looking back
				// down the trail; that frame is then held and shot as the foam debug view and the two
				// other foam modes.
				// Rings (PR 34 follow-up): step 2 walks again with the old single-speed ripples
				// (AV.Water.RippleModel 0) against step 0's dispersive ones; the held stopped frame is
				// shot as the caustics debug view, without caustics, at gain 1.5 and as round 2's soft bands.
				static const TCHAR* Names[] = {TEXT("walk"), TEXT("sprint"), TEXT("walk_model_0"), TEXT("walk_waist")};
				static constexpr int32 NumWadeSteps = 4;
				const bool bSprintStep = WadeStep == 1;
				const double Lo = WadeStep == 3 ? 0.9 : 0.5;
				const double Hi = WadeStep == 3 ? 1.1 : 0.7;
				const double Side = (WadeStep % 2 == 0) ? 1.0 : -1.0;
				const FVector UpA = P->GetActorUpVector();
				const FVector Along = FVector::CrossProduct(UpA, ShoreDir).GetSafeNormal() * Side;
				const double WadeNow = P->GetGravityMovement()->GetWadeDepth();
				const double Seaward = WadeNow < Lo ? 0.6 : (WadeNow > Hi ? -0.6 : 0.0);
				const double SpeedNow = P->GetVelocity().Size() * 0.01;
				if (!bWadeReady)
				{
					// Walk to the band first (does not count toward the step's timeline).
					P->FaceDirection(-ShoreDir);
					P->SetViewPitchDegrees(-20.0f);
					Input(FVector2D(0.0, bSwimming ? -1.0 : (Seaward > 0.0 ? 1.0 : (Seaward < 0.0 ? -1.0 : 0.0))), 0.0f, false);
					if ((Seaward == 0.0 && !bSwimming && SpeedNow < 0.3) || PhaseTime > 15.0)
					{
						Report(PhaseTime > 15.0 ? TEXT("wade: FAILED to reach the step's depth in 15 s, going on") : TEXT("wade: at the step's depth"));
						bWadeReady = true;
						PhaseTime = 0.0;
						WadeStopShotAt = -1.0;
						WadeStartPos = P->GetActorLocation();
						if (WadeStep == 2)
						{
							// The old ripples, for comparison (switching clears the field). Saved apart
							// from DiagSaved: the held variants switch other cvars meanwhile.
							if (IConsoleVariable* ModelVar = IConsoleManager::Get().FindConsoleVariable(TEXT("AV.Water.RippleModel")))
							{
								SavedStepVar = TEXT("AV.Water.RippleModel");
								SavedPush = ModelVar->GetString();
								ModelVar->Set(TEXT("0"), ECVF_SetByConsole);
								UE_LOG(LogAVPlayer, Log, TEXT("AVWaterTest: AV.Water.RippleModel = 0 (was %s)."), *SavedPush);
							}
						}
					}
					break;
				}
				const bool bMoving = PhaseTime < 3.0;
				if (bMoving)
				{
					P->FaceDirection(bSprintStep ? Along : -ShoreDir);
					P->SetViewPitchDegrees(-45.0f);
					if (bSprintStep)
					{
						// Facing along the shore: the sea is to one side.
						const double SeaSide = FVector::DotProduct(-ShoreDir, FVector::CrossProduct(UpA, Along)) >= 0.0 ? 1.0 : -1.0;
						Input(FVector2D(Seaward * SeaSide, 1.0), 0.0f, true);
					}
					else
					{
						Input(FVector2D(Side, Seaward), 0.0f, false);
					}
				}
				else
				{
					// Look back the way it came (round 4: the walk strafed toward -Along, so facing
					// -Along looked ahead, away from its trail).
					FVector Back = WadeStartPos - P->GetActorLocation();
					Back -= UpA * (Back | UpA);
					P->FaceDirection(Back.SizeSquared() > 100.0 ? Back.GetSafeNormal() : -Along);
					P->SetViewPitchDegrees(-35.0f);
					Input(FVector2D::ZeroVector, 0.0f, false);
				}
				const FString Moving = FString::Printf(TEXT("wade_%s_moving"), Names[WadeStep]);
				if (PhaseTime > 2.5 && PhaseTime - Dt <= 2.5)
				{
					bShotTaken = false;
					LogState(*Moving);
					WakeStats(*Moving, bSprintStep); // a walk against the water's drag (1 to 1.5 m/s) leaves next to none, by design
					Report(*Moving);
					Shot(*Moving);
				}
				if (!bMoving && WadeStopShotAt < 0.0 && (SpeedNow < 0.3 || PhaseTime > 5.5))
				{
					const FString Stopped = FString::Printf(TEXT("wade_%s_stopped"), Names[WadeStep]);
					bShotTaken = false;
					LogState(*Stopped);
					WakeStats(*Stopped, bSprintStep);
					Report(*Stopped);
					Shot(*Stopped);
					WadeStopShotAt = PhaseTime;
				}
				if (WadeStopShotAt >= 0.0)
				{
					// Held frame: 0.2 s after the shot slow the world, then four variants 0.5 s apart.
					// Caustics (PR 40 round 1: gains 0-4 through Color Scale Behind Water looked the
					// same): the pattern unlit, off, gain 1.5, and round 2's soft grey bands (no sharpening,
					// no sand tint) against the default crisp ones.
					struct FVar { const TCHAR* Label; const TCHAR* C1; const TCHAR* V1; const TCHAR* C2; const TCHAR* V2; };
					static const FVar Vars[] = {
						{TEXT("debug_caustics"), TEXT("AV.Water.DebugCaustics"), TEXT("1"), nullptr, nullptr},
						{TEXT("caustics_off"), TEXT("AV.Water.RippleCaustics"), TEXT("0"), nullptr, nullptr},
						{TEXT("caustics_1_5"), TEXT("AV.Water.RippleCaustics"), TEXT("1.5"), nullptr, nullptr},
						{TEXT("soft_round2"), TEXT("AV.Water.CausticCrisp"), TEXT("1"), TEXT("AV.Water.CausticTint"), TEXT("0")},
					};
					const double S0 = WadeStopShotAt;
					if (PhaseTime > S0 + 0.2 && PhaseTime - Dt <= S0 + 0.2)
					{
						SetWorldSlow(true);
					}
					for (int32 Vi = 0; Vi < 4; ++Vi)
					{
						const double T0 = S0 + 0.4 + 0.5 * Vi;
						if (PhaseTime > T0 && PhaseTime - Dt <= T0)
						{
							if (Vars[Vi].C1) { SetGlowCVar(Vars[Vi].C1, Vars[Vi].V1); }
							if (Vars[Vi].C2) { SetGlowCVar(Vars[Vi].C2, Vars[Vi].V2); }
						}
						if (PhaseTime > T0 + 0.3 && PhaseTime - Dt <= T0 + 0.3)
						{
							const FString L = FString::Printf(TEXT("wade_%s_stopped_%s"), Names[WadeStep], Vars[Vi].Label);
							bShotTaken = false;
							Shot(*L);
						}
						if (PhaseTime > T0 + 0.45 && PhaseTime - Dt <= T0 + 0.45)
						{
							RestoreGlowCVars();
						}
					}
					if (PhaseTime > S0 + 2.5 && PhaseTime - Dt <= S0 + 2.5)
					{
						SetWorldSlow(false);
					}
					if (PhaseTime > S0 + 5.5)
					{
						// ~3 s of world time after the stopped shot (1.8 s of the wait was held).
						const FString Later = FString::Printf(TEXT("wade_%s_stopped_3s"), Names[WadeStep]);
						WakeStats(*Later, false);
						if (WadeStep == 2)
						{
							RestorePush();
						}
						bWadeReady = false;
						PhaseTime = 0.0;
						bShotTaken = false;
						if (++WadeStep >= NumWadeSteps)
						{
							Enter(EPhase::SplashNoDraw);
						}
					}
				}
				break;
			}
			case EPhase::Done:
				UE_LOG(LogAVPlayer, Log, TEXT("AVWaterTest: finished, deepest %.1f m, %d screenshots."), PeakDepth, ShotIndex);
				FreezeTerrain(false);
				Release();
				Handle.Reset();
				return false;
			}
			return true;
		}

		TWeakObjectPtr<AAVPlayerCharacter> Player;
		FTSTicker::FDelegateHandle Handle;
		EPhase Phase = EPhase::Done;
		double PhaseTime = 0.0;
		double MinDepth = 12.0;
		double PeakDepth = 0.0;
		bool bShots = true;
		bool bShotTaken = false;
		bool bTerrainFrozen = false;
		int32 ShotIndex = 0;
		int32 DiagIndex = 0;
		int32 CycleIndex = 0;
		int32 CycleShot = 0;
		bool bWakeShot = false;
		int32 ElimIndex = 0;
		int32 WadeStep = 0;
		bool bWadeReady = false;
		double WadeStopShotAt = -1.0;
		FVector WadeStartPos = FVector::ZeroVector;
		FString SavedPush;
		FString SavedStepVar;
		FString SavedChop;
		FString SavedWetVisor;
		int32 FloatFlips0 = 0;
		double FloatHeadMin = 0.0, FloatHeadMax = 0.0;
		int32 FloatPart = 0;
		FString SavedTexOrigin;
		double FloatPartTime = 0.0;
		double FloatSettled = 0.0;
		FString SavedHyst;
		FString SavedFloatChop;
		int32 GlowHoldMoves = 0;
		TMap<FString, FString> GlowSaved;
		bool bImpactShot = false;
		bool bImpactLateShot = false;
		TArray<TWeakObjectPtr<ULocalLightComponent>> HiddenLights;
		bool bDownShot = false;
		int32 SplashFrames = 0;
		double SplashSeconds = 0.0;
		double SplashFrameMs[3] = {0.0, 0.0, 0.0};
		FString DiagSaved;
		FVector ShoreDir = FVector::ForwardVector;
		double ShoreLimit = 150.0;
	};
	FWaterTest GWaterTest;
}

static FAutoConsoleCommandWithWorldAndArgs GAVPlayerWaterTestCmd(
	TEXT("AV.Player.WaterTest"),
	TEXT("AV.Player.WaterTest [MinDepthM=12] [Shots=1] | stop — scripted swim/dive/climb-out check with screenshots (no input needed)."),
	FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
	{
		using namespace AVWaterTestPrivate;
		if (Args.Num() > 0 && Args[0].Equals(TEXT("stop"), ESearchCase::IgnoreCase))
		{
			GWaterTest.Stop(TEXT("asked"));
			return;
		}
		AAVPlayerCharacter* Player = FindPlayer(World);
		if (!Player)
		{
			UE_LOG(LogAVPlayer, Warning, TEXT("AVWaterTest: no AetherVoxel player pawn."));
			return;
		}
		GWaterTest.Start(Player, Args.Num() > 0 ? FCString::Atod(*Args[0]) : 12.0, Args.Num() > 1 ? FCString::Atoi(*Args[1]) != 0 : true);
	}));

static FAutoConsoleCommandWithWorldAndArgs GAVPlayerInputCmd(
	TEXT("AV.Player.Input"),
	TEXT("AV.Player.Input <Forward> <Right> <Up> <Sprint 0|1> <Seconds> — hold movement input (each -1..1) for a while."),
	FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
	{
		using namespace AVWaterTestPrivate;
		AAVPlayerCharacter* Player = FindPlayer(World);
		if (!Player || Args.Num() < 5)
		{
			UE_LOG(LogAVPlayer, Warning, TEXT("AV.Player.Input <Forward> <Right> <Up> <Sprint 0|1> <Seconds>"));
			return;
		}
		GHeldInput.Start(Player, FVector2D(FCString::Atod(*Args[1]), FCString::Atod(*Args[0])), FCString::Atof(*Args[2]),
			FCString::Atoi(*Args[3]) != 0, FCString::Atod(*Args[4]));
	}));

static FAutoConsoleCommandWithWorldAndArgs GAVPlayerLookCmd(
	TEXT("AV.Player.Look"),
	TEXT("AV.Player.Look <PitchDeg> [YawDeltaDeg=0] — set the view pitch (up +) and turn right by a yaw."),
	FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
	{
		using namespace AVWaterTestPrivate;
		AAVPlayerCharacter* Player = FindPlayer(World);
		if (!Player || Args.Num() < 1)
		{
			return;
		}
		Player->SetViewPitchDegrees(FCString::Atof(*Args[0]));
		if (Args.Num() > 1)
		{
			const double Yaw = FMath::DegreesToRadians(FCString::Atod(*Args[1]));
			const AV::Player::GravityBasis& B = Player->GetBodyBasis();
			Player->FaceDirection(AV::ToFVector(B.Forward() * FMath::Cos(Yaw) + B.Right() * FMath::Sin(Yaw)));
		}
	}));
