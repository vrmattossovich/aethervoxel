// Copyright AetherVoxel. All rights reserved.
//
// AVSeaTest.cpp — travel to living reefs and a scripted dive that needs no keyboard or mouse.
//
//   AV.Player.GotoReef [warm|kelp]        float over the nearest good coral reef or kelp forest
//   AV.Player.SeaTest [Shots=1]           both sites, then sharks and giants up close
//   AV.Player.SeaTest bench               dive on the reef, wait for it to settle, run AV.Perf.Bench there
//   AV.Player.SeaTest shadows             hold still where you are and save one shot per suspect of a shadow fault
//   AV.Player.SeaTest shadows route [Stop=3.2]
//                                         the same, after swimming to the known fault on the warm reef: shots while
//                                         passing, a dead stop Stop seconds into the sprint, then shots over 8 s that
//                                         show whether the shade fades by itself, then the suspects
//   AV.Player.SeaTest stop
//
// The sequence, at each site: set noon, wait for the terrain and the plants, look at the surface,
// dive to a few metres over the bed, look around in four directions, wait, look around again. Then
// open-water guests are called one after the other with AV.Sea.Spawn (AVLife) and watched. Every
// phase logs "AVSea:" lines (frame rate, depth, plus AV.Sea.Report) and with Shots=1 saves
// AVSeaTest_<nn>_<site>_<phase>.png.

#include "AVPlayerCharacter.h"
#include "AVGravityMovementComponent.h"
#include "AVPlayerModule.h"
#include "AVCoreConversions.h"
#include "Contracts/AVPlanetSurface.h"
#include "Contracts/AVWaterQuery.h"
#include "Debug/AVPerfBenchSubsystem.h"
#include "Containers/Ticker.h"
#include "Engine/Engine.h"
#include "Engine/World.h"
#include "Frames/AVFrameSubsystem.h"
#include "GameFramework/PlayerController.h"
#include "HAL/IConsoleManager.h"
#include "HAL/PlatformTime.h"
#include "Misc/Paths.h"
#include "Services/AVServiceRegistry.h"
#include "UnrealClient.h"

namespace AVSeaTestPrivate
{
	AAVPlayerCharacter* SeaTestPlayer(UWorld* World)
	{
		APlayerController* PC = World ? World->GetFirstPlayerController() : nullptr;
		return PC ? Cast<AAVPlayerCharacter>(PC->GetPawn()) : nullptr;
	}

	/** The nearest place with 7-15 m of water and dense reef (or kelp) all around it. */
	bool FindReef(const AAVPlayerCharacter* P, bool bKelp, AV::DVec3& OutDir)
	{
		const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(P);
		const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(P);
		if (!Frames || !Registry)
		{
			return false;
		}
		const FName Body = Frames->GetActiveFrameId();
		const IAVPlanetSurface* Surface = Cast<IAVPlanetSurface>(Registry->GetRaw(UAVPlanetSurface::StaticClass(), Body));
		if (!Surface || !Surface->HasSolidSurface())
		{
			UE_LOG(LogAVPlayer, Warning, TEXT("AV.Player.GotoReef: %s has no sea."), *Body.ToString());
			return false;
		}
		const double T0 = FPlatformTime::Seconds();
		const double R = Surface->GetMeanRadius();
		const AV::DVec3 Here = Frames->EngineToFrameLocal(P->GetActorLocation()).Normalized();
		auto Cover = [&](const AV::DVec3& D, double& OutDepth)
		{
			const FAVSurfacePoint S = Surface->QuerySurface(FVector3d(D.X, D.Y, D.Z), 2);
			OutDepth = S.bUnderwater && S.WaterKind == EAVWaterKind::Ocean ? S.WaterSurfaceHeight - S.Height : 0.0;
			return double(bKelp ? S.KelpCover : S.ReefCover);
		};
		// Even spread of points over the planet (about 9 km apart), nearest first match kept.
		constexpr int32 Points = 40000;
		double Best = -2.0;
		bool bFound = false;
		for (int32 I = 0; I < Points; ++I)
		{
			const double Z = 1.0 - (2.0 * I + 1.0) / Points;
			const double Phi = 2.399963229728653 * I, Rr = FMath::Sqrt(1.0 - Z * Z);
			const AV::DVec3 D{Rr * FMath::Cos(Phi), Rr * FMath::Sin(Phi), Z};
			const double Near = AV::Dot(D, Here);
			double Depth = 0.0;
			if (Near <= Best || Cover(D, Depth) < (bKelp ? 0.8 : 0.95) || Depth < 7.0 || Depth > 15.0)
			{
				continue;
			}
			// A real patch, not a single plant: look 12 m around.
			const AV::DVec3 E = AV::Cross(FMath::Abs(D.Z) < 0.9 ? AV::DVec3{0, 0, 1} : AV::DVec3{1, 0, 0}, D).Normalized(), N = AV::Cross(D, E);
			double Sum = 0.0;
			for (int32 K = 0; K < 8; ++K)
			{
				const double A = UE_DOUBLE_TWO_PI * K / 8.0;
				double Around = 0.0;
				Sum += Cover((D + (E * FMath::Cos(A) + N * FMath::Sin(A)) * (12.0 / R)).Normalized(), Around) / 8.0;
			}
			if (Sum > (bKelp ? 0.55 : 0.8))
			{
				Best = Near;
				OutDir = D;
				bFound = true;
			}
		}
		const FAVSurfacePoint S = bFound ? Surface->QuerySurface(FVector3d(OutDir.X, OutDir.Y, OutDir.Z), 0) : FAVSurfacePoint();
		UE_LOG(LogAVPlayer, Log, TEXT("AVSea: %s %s (%.0f km away, %.1f m deep, %.1f C, search %.0f ms)"), bKelp ? TEXT("kelp forest") : TEXT("coral reef"),
			bFound ? TEXT("found") : TEXT("NOT FOUND"), bFound ? FMath::Acos(FMath::Clamp(Best, -1.0, 1.0)) * R / 1000.0 : 0.0, S.WaterSurfaceHeight - S.Height, S.TemperatureC, (FPlatformTime::Seconds() - T0) * 1000.0);
		return bFound;
	}

	bool GotoReef(AAVPlayerCharacter* P, bool bKelp)
	{
		AV::DVec3 Dir;
		return P && FindReef(P, bKelp, Dir) && P->PlaceOnWater(Dir, 0.5);
	}

	class FSeaTest
	{
	public:
		void Start(AAVPlayerCharacter* P, bool bInShots, bool bInBench)
		{
			Stop(TEXT("restarted"));
			Player = P;
			bShots = bInShots;
			bBench = bInBench;
			ShotIndex = 0;
			Failures = 0;
			Site = 0;
			Step = 0;
			if (!Travel())
			{
				return;
			}
			Handle = FTSTicker::GetCoreTicker().AddTicker(FTickerDelegate::CreateLambda([this](float Dt) { return Tick(Dt); }));
			UE_LOG(LogAVPlayer, Log, TEXT("AVSea: test started (screenshots %s)."), bShots ? TEXT("on") : TEXT("off"));
		}

		/** Elimination shots from the current place and view: one renderer feature changed at a time. */
		void StartShadows(AAVPlayerCharacter* P, bool bRoute, double InSprintSeconds)
		{
			Stop(TEXT("restarted"));
			if (bRoute && !GotoReef(P, /*bKelp*/ false))
			{
				UE_LOG(LogAVPlayer, Warning, TEXT("AVSea: FAILED to reach the reef; no shadow shots."));
				return;
			}
			SprintSeconds = FMath::Clamp(InSprintSeconds, 0.5, 20.0);
			Player = P;
			bShots = true;
			bBench = false;
			ShotIndex = 0;
			Failures = 0;
			Site = 0;
			TargetDepth = P->GetGravityMovement()->GetWaterAtEye().Depth;
			Next(bRoute ? RouteStep : ShadowStep);
			Handle = FTSTicker::GetCoreTicker().AddTicker(FTickerDelegate::CreateLambda([this](float Dt) { return Tick(Dt); }));
			UE_LOG(LogAVPlayer, Log, TEXT("AVSea: shadow elimination started (%s), %d suspects."), bRoute ? TEXT("route") : TEXT("from here"), Suspects().Num());
		}

		void Stop(const TCHAR* Why)
		{
			if (!Handle.IsValid())
			{
				return;
			}
			FTSTicker::GetCoreTicker().RemoveTicker(Handle);
			Handle.Reset();
			if (AAVPlayerCharacter* P = Player.Get())
			{
				Move(P, 0.0f);
				Run(TEXT("AV.Sea.Clear"));
				RestoreSuspect();
				if (Step == 11 && bDone) // stopped during the colour comparison
				{
					Run(*FString::Printf(TEXT("AV.Water.ColourBalance %f"), Balance));
				}
			}
			UE_LOG(LogAVPlayer, Log, TEXT("AVSea: test stopped (%s), %d sites failed."), Why, Failures);
		}

	private:
		struct FGuest
		{
			const TCHAR* Name;
			const TCHAR* Spawn;
			double WatchSeconds;
			int32 Early; // shots soon after the call, while the guest is still ahead (several = a burst that shows motion)
		};
		static const TArray<FGuest>& Guests()
		{
			static const TArray<FGuest> List = {
				{TEXT("sardines"), TEXT("AV.Sea.Spawn Sardine 5 200"), 6.0, 1},
				{TEXT("reef_sharks"), TEXT("AV.Sea.Spawn ReefShark 7 2"), 16.0, 4},
				{TEXT("hammerhead"), TEXT("AV.Sea.Spawn Hammerhead 8 1"), 12.0, 1},
				{TEXT("great_white"), TEXT("AV.Sea.Spawn GreatWhite 10 1"), 14.0, 4},
				{TEXT("manta"), TEXT("AV.Sea.Spawn MantaRay 7 2"), 5.0, 1},
				{TEXT("turtle"), TEXT("AV.Sea.Spawn GreenTurtle 3.5 1"), 4.0, 1},
				{TEXT("whale_shark"), TEXT("AV.Sea.Spawn WhaleShark 13 1"), 6.0, 1},
				{TEXT("jellyfish"), TEXT("AV.Sea.Spawn MoonJelly 3 8"), 5.0, 0},
				{TEXT("clownfish"), TEXT("AV.Sea.Spawn Clownfish 1.6 3"), 3.0, 1},
			};
			return List;
		}

		static constexpr int32 ShadowStep = 60;
		static constexpr int32 RouteStep = 90; // settle, swim out, sprint, stop dead; then ShadowStep
		struct FSuspect
		{
			const TCHAR* Name;
			const TCHAR* Variable; // null = nothing changed
			const TCHAR* Value;
		};
		static const TArray<FSuspect>& Suspects()
		{
			static const TArray<FSuspect> List = {
				{TEXT("base"), nullptr, nullptr},
				{TEXT("no_shadows"), TEXT("ShowFlag.DynamicShadows"), TEXT("0")},                           // is it a shadow at all?
				{TEXT("base_again"), nullptr, nullptr},
				{TEXT("vsm_no_cache"), TEXT("r.Shadow.Virtual.Cache"), TEXT("0")},                          // stale cached pages
				{TEXT("base_after_cache"), nullptr, nullptr},                                              // did redrawing them cure it?
				{TEXT("vsm_more_pages"), TEXT("r.Shadow.Virtual.MaxPhysicalPages"), TEXT("8192")},          // page pool overflow
				{TEXT("vsm_finer"), TEXT("r.Shadow.Virtual.ResolutionLodBiasDirectional"), TEXT("-2.5")},   // coarse clipmap level
				{TEXT("vsm_no_coarse_non_nanite"), TEXT("r.Shadow.Virtual.NonNanite.IncludeInCoarsePages"), TEXT("0")},
				{TEXT("vsm_no_far_cull"), TEXT("r.Shadow.Virtual.UseFarShadowCulling"), TEXT("0")},
				{TEXT("vsm_off"), TEXT("r.Shadow.Virtual.Enable"), TEXT("0")},
				{TEXT("no_sea_plants"), TEXT("AV.Vegetation.SeaPlants"), TEXT("0")},                        // boulders and corals as casters
				{TEXT("no_plant_shadows"), TEXT("AV.Vegetation.ShadowMaxLod"), TEXT("-1")},                 // land plants too
				{TEXT("no_clouds"), TEXT("AV.Clouds.Enable"), TEXT("0")},
				{TEXT("no_lumen_gi"), TEXT("r.Lumen.DiffuseIndirect.Allow"), TEXT("0")},
				{TEXT("no_ocean"), TEXT("AV.Water.Enable"), TEXT("0")},
				{TEXT("no_underwater_view"), TEXT("AV.Water.Underwater"), TEXT("0")},
				{TEXT("base_end"), nullptr, nullptr},
			};
			return List;
		}

		void ApplySuspect(const FSuspect& S)
		{
			RestoreSuspect();
			if (!S.Variable)
			{
				return;
			}
			const FString Name = S.Variable;
			if (Name.StartsWith(TEXT("ShowFlag."))) // these read back as 2 = "not forced"
			{
				Run(*FString::Printf(TEXT("%s %s"), S.Variable, S.Value));
				RestoreName = Name;
				RestoreValue = TEXT("2");
			}
			else if (IConsoleVariable* V = IConsoleManager::Get().FindConsoleVariable(S.Variable))
			{
				RestoreName = Name;
				RestoreValue = V->GetString();
				V->Set(S.Value, ECVF_SetByConsole);
			}
			else
			{
				UE_LOG(LogAVPlayer, Warning, TEXT("AVSea: %s does not exist in this build; its shot equals the base."), S.Variable);
			}
		}

		void RestoreSuspect()
		{
			if (RestoreName.IsEmpty())
			{
				return;
			}
			if (IConsoleVariable* V = IConsoleManager::Get().FindConsoleVariable(*RestoreName))
			{
				V->Set(*RestoreValue, ECVF_SetByConsole);
			}
			else
			{
				Run(*FString::Printf(TEXT("%s %s"), *RestoreName, *RestoreValue));
			}
			RestoreName.Reset();
		}

		const TCHAR* SiteName() const { return Site == 0 ? TEXT("reef") : TEXT("kelp"); }

		void Run(const TCHAR* Command) const
		{
			if (const AAVPlayerCharacter* P = Player.Get(); P && GEngine)
			{
				GEngine->Exec(P->GetWorld(), Command);
			}
		}

		static void Move(AAVPlayerCharacter* P, float Vertical)
		{
			P->SetMoveInput(FVector2D::ZeroVector);
			P->SetVerticalThrustInput(Vertical);
			P->SetSprint(Vertical < 0.0f);
		}

		bool Travel()
		{
			for (; Site < 2; ++Site)
			{
				if (GotoReef(Player.Get(), Site == 1))
				{
					Next(0);
					return true;
				}
				++Failures;
				UE_LOG(LogAVPlayer, Warning, TEXT("AVSea: FAILED to reach the %s site."), SiteName());
			}
			return false;
		}

		void Next(int32 InStep)
		{
			Step = InStep;
			Time = 0.0;
			Frames = 0;
			bDone = false;
			Early = 0;
			bShotTaken = false;
		}

		void Shot(const TCHAR* Label)
		{
			const FAVWaterSample& W = Player->GetGravityMovement()->GetWaterAtEye();
			UE_LOG(LogAVPlayer, Log, TEXT("AVSea: [%s %s] depth %.1f of %.1f m, %.1f fps over the phase"), SiteName(), Label, W.bHasWater ? W.Depth : -1.0, W.ColumnDepth, Time > 0.0 ? Frames / Time : 0.0);
			Run(TEXT("AV.Sea.Report"));
			if (bShots)
			{
				const FString Name = FPaths::Combine(FPaths::ScreenShotDir(), FString::Printf(TEXT("AVSeaTest_%02d_%s_%s.png"), ++ShotIndex, SiteName(), Label));
				FScreenshotRequest::RequestScreenshot(Name, /*bShowUI*/ false, /*bAddFilenameSuffix*/ false);
			}
		}

		/** Hold depth: a gentle push against buoyancy or weight. */
		void HoldDepth(AAVPlayerCharacter* P, const FAVWaterSample& W) const
		{
			Move(P, float(FMath::Clamp((W.Depth - TargetDepth) * 0.8, -1.0, 1.0)));
			P->SetSprint(false);
		}

		/** Stop drifting: without this the diver coasts for metres after the last stroke. */
		static void Brake(AAVPlayerCharacter* P)
		{
			UAVGravityMovementComponent* M = P->GetGravityMovement();
			const FVector Down = M->GetGravityDirection();
			M->Velocity = Down * (M->Velocity | Down);
		}

		/** The way to the stepped shade seen on the warm reef, from the spot and heading GotoReef gives. */
		void TickRoute(AAVPlayerCharacter* P, const FAVWaterSample& W)
		{
			constexpr double SettleSeconds = 45.0, SwimSeconds = 14.0;
			static constexpr double Passing[] = {2.0, 2.6};
			static constexpr double Held[] = {0.1, 0.5, 1.0, 2.0, 4.0, 8.0};
			constexpr int32 NumPassing = UE_ARRAY_COUNT(Passing), NumHeld = UE_ARRAY_COUNT(Held);
			const int32 Leg = Step - RouteStep;
			P->SetViewPitchDegrees(-15.0f);
			if (Leg == 0) // terrain and plants stream in
			{
				if (!bDone && Time > 1.0)
				{
					bDone = true;
					Run(TEXT("AV.Sky.SetTime 12.1"));
				}
				if (Time > SettleSeconds) { Next(RouteStep + 1); }
			}
			else if (Leg == 1) // forward and slowly down
			{
				P->SetMoveInput(FVector2D(0.0, 1.0));
				P->SetVerticalThrustInput(0.0f);
				P->SetSprint(false);
				if (Time > SwimSeconds) { Next(RouteStep + 2); }
			}
			else if (Leg == 2) // turn right and sprint past the first reef heads
			{
				if (!bDone)
				{
					bDone = true;
					Run(TEXT("AV.Player.Look -15 90"));
				}
				P->SetMoveInput(FVector2D(0.0, 1.0));
				P->SetSprint(true);
				if (Early < NumPassing && Time > Passing[Early] && Passing[Early] < SprintSeconds)
				{
					Shot(*FString::Printf(TEXT("shadow_passing_%04dms"), FMath::RoundToInt32(Passing[Early] * 1000.0)));
					++Early;
				}
				if (Time > SprintSeconds)
				{
					TargetDepth = W.Depth;
					Next(RouteStep + 3);
				}
			}
			else // held still: does the shade stay, or fade as shadow pages are redrawn?
			{
				HoldDepth(P, W);
				Brake(P);
				if (Early < NumHeld && Time > Held[Early])
				{
					Shot(*FString::Printf(TEXT("shadow_held_%04dms"), FMath::RoundToInt32(Held[Early] * 1000.0)));
					++Early;
				}
				else if (Early == NumHeld && Time > Held[NumHeld - 1] + 0.5)
				{
					Next(ShadowStep);
				}
			}
		}

		bool Tick(float Dt)
		{
			AAVPlayerCharacter* P = Player.Get();
			if (!P)
			{
				Handle.Reset();
				return false;
			}
			Time += Dt;
			++Frames;
			const FAVWaterSample& W = P->GetGravityMovement()->GetWaterAtEye();
			constexpr int32 FirstLook = 3, Looks = 4, ColourStep = 11, FirstGuest = 20, BenchStep = 50;
			if (Step >= RouteStep)
			{
				TickRoute(P, W);
				return true;
			}
			if (Step >= ShadowStep)
			{
				HoldDepth(P, W);
				Brake(P);
				if (!bDone)
				{
					bDone = true;
					ApplySuspect(Suspects()[Step - ShadowStep]);
				}
				if (Time > 2.0 && !bShotTaken) // time for shadow pages, Lumen and TSR to settle
				{
					bShotTaken = true;
					Shot(*FString::Printf(TEXT("shadow_%s"), Suspects()[Step - ShadowStep].Name));
				}
				if (Time > 2.5) // the shot is taken at the end of its frame
				{
					if (Step + 1 < ShadowStep + Suspects().Num())
					{
						Next(Step + 1);
					}
					else
					{
						RestoreSuspect();
						return Finish();
					}
				}
				return true;
			}
			if (Step == 0) // arrive: sun, terrain, plants
			{
				P->SetViewPitchDegrees(-15.0f);
				if (!bDone && Time > 1.0)
				{
					bDone = true;
					Run(TEXT("AV.Sky.SetTime 12.1")); // reads the local time at the camera, so only after the move
				}
				if (Time > 25.0) { Shot(TEXT("surface")); Next(1); }
			}
			else if (Step == 1) // dive
			{
				TargetDepth = FMath::Max(2.5, W.ColumnDepth - 3.0);
				P->SetViewPitchDegrees(-35.0f);
				Move(P, -1.0f);
				if ((W.bHasWater && W.Depth >= TargetDepth) || Time > 30.0)
				{
					if (W.Depth < TargetDepth) { UE_LOG(LogAVPlayer, Warning, TEXT("AVSea: dive timed out at %.1f m."), W.Depth); }
					Next(2);
				}
			}
			else if (Step == 2) // settle: the chunks under the diver refine, fish calm down
			{
				HoldDepth(P, W);
				P->SetViewPitchDegrees(-20.0f);
				if (Time > 10.0) { Shot(TEXT("dive")); Next(bBench ? BenchStep : FirstLook); }
			}
			else if (Step == BenchStep) // frame cost of each feature from one still view of the reef
			{
				HoldDepth(P, W);
				UAVPerfBenchSubsystem* Bench = P->GetWorld()->GetSubsystem<UAVPerfBenchSubsystem>();
				constexpr double SettleSeconds = 45.0; // the coast keeps streaming for a while after the dive
				if (!Bench || (bDone && !Bench->IsRunning()))
				{
					Run(TEXT("AV.Vegetation.Report"));
					return Finish();
				}
				if (!bDone && Time > SettleSeconds)
				{
					bDone = true;
					Bench->Start(240, /*bProfileGpu*/ true);
				}
			}
			else if (Step >= FirstLook && Step < FirstLook + 2 * Looks) // look around, twice
			{
				HoldDepth(P, W);
				if (!bDone)
				{
					bDone = true;
					Run(TEXT("AV.Player.Look -14 90"));
				}
				if (Time > 3.0)
				{
					Shot(*FString::Printf(TEXT("look_%d"), Step - FirstLook + 1));
					const int32 After = Step + 1;
					if (After < FirstLook + 2 * Looks)
					{
						Next(After);
					}
					else if (Site == 0)
					{
						Next(ColourStep);
					}
					else
					{
						return Finish();
					}
				}
			}
			else if (Step == ColourStep) // the same view with the bare eye's colours
			{
				HoldDepth(P, W);
				if (!bDone)
				{
					bDone = true;
					if (const IConsoleVariable* V = IConsoleManager::Get().FindConsoleVariable(TEXT("AV.Water.ColourBalance")))
					{
						Balance = V->GetFloat();
					}
					Run(TEXT("AV.Water.ColourBalance 0"));
				}
				if (Time > 1.5)
				{
					if (Early == 0)
					{
						Early = 1;
						Shot(TEXT("bare_eye_colours"));
					}
					else if (Time > 2.0) // the shot is taken at the end of its frame
					{
						Run(*FString::Printf(TEXT("AV.Water.ColourBalance %f"), Balance));
						Next(FirstGuest);
					}
				}
			}
			else if (Step >= FirstGuest && Step < FirstGuest + Guests().Num()) // guests, one at a time
			{
				const FGuest& G = Guests()[Step - FirstGuest];
				HoldDepth(P, W);
				if (!bDone)
				{
					bDone = true;
					P->SetViewPitchDegrees(5.0f);
					Run(G.Spawn);
				}
				if (Early < G.Early && Time > 1.5 + 0.3 * Early)
				{
					++Early;
					Shot(*FString::Printf(TEXT("%s_early%d"), G.Name, Early));
				}
				// The last shot is drawn at the end of its frame: leave for the next site only after that.
				const bool bLast = Step + 1 == FirstGuest + Guests().Num();
				if (Time > G.WatchSeconds && !bShotTaken)
				{
					bShotTaken = true;
					Shot(G.Name);
				}
				if (Time > G.WatchSeconds + (bLast ? 1.0 : 0.0))
				{
					if (Step + 1 < FirstGuest + Guests().Num())
					{
						Next(Step + 1);
					}
					else
					{
						Run(TEXT("AV.Sea.Clear"));
						++Site;
						if (!Travel())
						{
							return Finish();
						}
					}
				}
			}
			return true;
		}

		bool Finish()
		{
			Handle.Reset(); // the ticker goes with the return value
			if (AAVPlayerCharacter* P = Player.Get())
			{
				Move(P, 0.0f);
			}
			UE_LOG(LogAVPlayer, Log, TEXT("AVSea: test %s, %d screenshots."), Failures == 0 ? TEXT("DONE") : TEXT("DONE WITH FAILURES"), ShotIndex);
			return false;
		}

		TWeakObjectPtr<AAVPlayerCharacter> Player;
		FTSTicker::FDelegateHandle Handle;
		bool bShots = true;
		bool bBench = false;
		bool bDone = false;
		int32 ShotIndex = 0;
		int32 Failures = 0;
		int32 Site = 0;
		int32 Step = 0;
		int32 Frames = 0;
		int32 Early = 0;
		float Balance = 1.0f;
		FString RestoreName; // variable changed by the current suspect (empty = none) ...
		FString RestoreValue; // ... and its value before
		bool bShotTaken = false;
		double Time = 0.0;
		double TargetDepth = 5.0;
		double SprintSeconds = 3.2; // shadow route: how long to sprint before the dead stop
	};
	FSeaTest GSeaTest;
}

static FAutoConsoleCommandWithWorldAndArgs GAVPlayerGotoReefCmd(
	TEXT("AV.Player.GotoReef"),
	TEXT("AV.Player.GotoReef [warm|kelp] - debug travel: float over the nearest coral reef (warm, default) or kelp forest."),
	FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
	{
		AVSeaTestPrivate::GotoReef(AVSeaTestPrivate::SeaTestPlayer(World), Args.Num() > 0 && Args[0].Equals(TEXT("kelp"), ESearchCase::IgnoreCase));
	}));

static FAutoConsoleCommandWithWorldAndArgs GAVPlayerSeaTestCmd(
	TEXT("AV.Player.SeaTest"),
	TEXT("AV.Player.SeaTest [Shots=1] | bench | shadows [route [Stop=3.2]] | stop - scripted dive on a coral reef and in a kelp forest, with sharks and giants called in (about 4 minutes); bench measures what each feature costs under water; shadows saves one shot per suspect from where you float, or after swimming to the known fault (route)."),
	FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
	{
		if (Args.Num() > 0 && Args[0].Equals(TEXT("stop"), ESearchCase::IgnoreCase))
		{
			AVSeaTestPrivate::GSeaTest.Stop(TEXT("by command"));
		}
		else if (AAVPlayerCharacter* P = AVSeaTestPrivate::SeaTestPlayer(World))
		{
			if (Args.Num() > 0 && Args[0].Equals(TEXT("shadows"), ESearchCase::IgnoreCase))
			{
				const bool bRoute = Args.Num() > 1 && Args[1].Equals(TEXT("route"), ESearchCase::IgnoreCase);
				AVSeaTestPrivate::GSeaTest.StartShadows(P, bRoute, Args.Num() > 2 ? FCString::Atod(*Args[2]) : 3.2);
				return;
			}
			AVSeaTestPrivate::GSeaTest.Start(P, Args.Num() == 0 || FCString::Atoi(*Args[0]) != 0, Args.Num() > 0 && Args[0].Equals(TEXT("bench"), ESearchCase::IgnoreCase));
		}
	}));
