// Copyright AetherVoxel. All rights reserved.
//
// AVAirTest.cpp — the sea and a lake seen from the air, still and in motion, with no keyboard or mouse.
//
//   AV.Player.AirTest [scenes=all] [Frames=20] [Chop=0.6]   a comma list picks scenes; Chop < 0 leaves the sea to the wind
//   AV.Player.AirTest stop
//
// The player waits on the water at the site while a camera of its own flies above it, so two builds see
// exactly the same views (site: AV.Player.WaterTestSite's beach). Per scene:
//   still   a picture after settling, the average frame rate over 3 s, and one picture with the water painted flat
//           (AV.Water.DebugFlat), which tells Tools/water_flicker.py which pixels are water
//   hold    Frames consecutive frames from a fixed camera
//   slow    the same moving ahead at 100 m/s
//   fast    the same at two heights a second, so the sea's grid is rebuilt inside the burst
// Bursts run at a fixed 1/60 s a frame, whatever saving costs, and are kept in memory until they are complete.
// Pictures go to Saved/Screenshots/<platform>/AVAirTest/<scene>_<burst>_<nn>.png with the camera's place for every frame
// in <scene>_<burst>.csv (frame-local metres), which lets the script line the frames up and see what flickers.

#include "AVPlayerCharacter.h"
#include "AVPlayerModule.h"
#include "AVCoreConversions.h"
#include "Camera/CameraActor.h"
#include "Camera/CameraComponent.h"
#include "Components/DirectionalLightComponent.h"
#include "Containers/Ticker.h"
#include "Contracts/AVPlanetSurface.h"
#include "Engine/DirectionalLight.h"
#include "Engine/Engine.h"
#include "Engine/GameViewportClient.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "Frames/AVFrameSubsystem.h"
#include "GameFramework/PlayerController.h"
#include "HAL/IConsoleManager.h"
#include "ImageCore.h"
#include "ImageUtils.h"
#include "Misc/App.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Services/AVServiceRegistry.h"
#include "UnrealClient.h"

namespace AVAirTestPrivate
{
	enum class ELook : uint8 { Shore, Sun, Lake };

	struct FScene
	{
		const TCHAR* Name;
		ELook Look;
		double Height; // m above the water
		double Pitch;  // degrees
	};

	const TArray<FScene>& AllScenes()
	{
		static const TArray<FScene> List = {
			{TEXT("coast_60"), ELook::Shore, 60.0, -10.0},
			{TEXT("coast_300"), ELook::Shore, 300.0, -18.0},
			{TEXT("coast_1000"), ELook::Shore, 1000.0, -25.0},
			{TEXT("coast_3000"), ELook::Shore, 3000.0, -30.0},
			{TEXT("coast_10000"), ELook::Shore, 10000.0, -35.0},
			{TEXT("sun_300"), ELook::Sun, 300.0, -22.0},
			{TEXT("sun_3000"), ELook::Sun, 3000.0, -30.0},
			{TEXT("down_600"), ELook::Sun, 600.0, -80.0},
			{TEXT("lake_200"), ELook::Lake, 200.0, -20.0},
			{TEXT("lake_1000"), ELook::Lake, 1000.0, -35.0},
		};
		return List;
	}

	class FAirTest
	{
	public:
		void Start(AAVPlayerCharacter* P, const FString& Filter, int32 InFrames, double InChop)
		{
			Stop(TEXT("restarted"));
			Player = P;
			FrameCount = FMath::Clamp(InFrames, 3, 60);
			Scenes.Reset();
			TArray<FString> Names;
			Filter.ParseIntoArray(Names, TEXT(","));
			for (const FScene& S : AllScenes())
			{
				if (Names.Num() == 0 || Names.Contains(TEXT("all")) || Names.Contains(S.Name))
				{
					Scenes.Add(S);
				}
			}
			UWorld* World = P->GetWorld();
			APlayerController* PC = World->GetFirstPlayerController();
			if (Scenes.Num() == 0 || !PC || !FindSea())
			{
				UE_LOG(LogAVPlayer, Warning, TEXT("AVAirTest: FAILED to start (%d scenes)."), Scenes.Num());
				return;
			}
			FActorSpawnParameters Params;
			Params.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
			ACameraActor* C = World->SpawnActor<ACameraActor>(P->GetActorLocation(), FRotator::ZeroRotator, Params);
			if (!C)
			{
				return;
			}
			C->GetCameraComponent()->bConstrainAspectRatio = false;
			C->GetCameraComponent()->SetFieldOfView(90.0f);
			Camera = C;
			PC->SetViewTarget(C);
			Dir = FPaths::ConvertRelativePathToFull(FPaths::Combine(FPaths::ScreenShotDir(), TEXT("AVAirTest")));
			CaptureHandle = UGameViewportClient::OnScreenshotCaptured().AddLambda([this](int32 W, int32 H, const TArray<FColor>& Px)
			{
				if (bWantFrame && W > 0 && H > 0 && Px.Num() >= W * H)
				{
					bWantFrame = false;
					Shots.Add({W, H, Px});
				}
			});
			Set(TEXT("r.MotionBlurQuality"), TEXT("0"));
			Set(TEXT("AV.Water.ForceChop"), *FString::SanitizeFloat(InChop));
			Set(TEXT("AV.Weather.Precipitation"), TEXT("0")); // rain in front of the water would count as flicker
			SceneIndex = 0;
			bAtLake = false;
			bPlaced = false;
			Next(EStep::Settle);
			Handle = FTSTicker::GetCoreTicker().AddTicker(FTickerDelegate::CreateLambda([this](float Dt) { return Tick(Dt); }));
			UE_LOG(LogAVPlayer, Log, TEXT("AVAirTest: started, %d scenes, %d frames a burst, chop %.2f, pictures in %s"), Scenes.Num(), FrameCount, InChop, *Dir);
		}

		void Stop(const TCHAR* Why)
		{
			if (!Handle.IsValid())
			{
				return;
			}
			FTSTicker::GetCoreTicker().RemoveTicker(Handle);
			CleanUp(Why);
		}

	private:
		enum class EStep : uint8 { Settle, Still, Mask, Hold, Slow, Fast };

		struct FShot
		{
			int32 W = 0, H = 0;
			TArray<FColor> Px;
		};

		void CleanUp(const TCHAR* Why)
		{
			Handle.Reset();
			UGameViewportClient::OnScreenshotCaptured().Remove(CaptureHandle);
			CaptureHandle.Reset();
			FixedStep(false);
			for (const auto& It : Saved)
			{
				if (IConsoleVariable* V = IConsoleManager::Get().FindConsoleVariable(*It.Key))
				{
					V->Set(*It.Value, ECVF_SetByConsole);
				}
			}
			Saved.Reset();
			Shots.Reset();
			if (ACameraActor* C = Camera.Get())
			{
				APlayerController* PC = C->GetWorld()->GetFirstPlayerController();
				if (PC && PC->GetPawn())
				{
					PC->SetViewTarget(PC->GetPawn());
				}
				C->Destroy();
			}
			Camera.Reset();
			UE_LOG(LogAVPlayer, Log, TEXT("AVAirTest: %s."), Why);
		}

		/** Set a console variable for the length of the test. */
		void Set(const TCHAR* Name, const TCHAR* Value)
		{
			if (IConsoleVariable* V = IConsoleManager::Get().FindConsoleVariable(Name))
			{
				if (!Saved.Contains(Name))
				{
					Saved.Add(Name, V->GetString());
				}
				V->Set(Value, ECVF_SetByConsole);
			}
		}

		void FixedStep(bool bOn)
		{
			if (bOn == bFixed)
			{
				return;
			}
			bFixed = bOn;
			if (bOn)
			{
				bWasFixed = FApp::UseFixedTimeStep();
				WasDelta = FApp::GetFixedDeltaTime();
				FApp::SetFixedDeltaTime(1.0 / 60.0);
				FApp::SetUseFixedTimeStep(true);
			}
			else
			{
				FApp::SetFixedDeltaTime(WasDelta);
				FApp::SetUseFixedTimeStep(bWasFixed);
			}
		}

		const IAVPlanetSurface* Surface() const
		{
			const UAVFrameSubsystem* F = UAVFrameSubsystem::Get(Player.Get());
			const UAVServiceRegistry* R = UAVServiceRegistry::Get(Player.Get());
			return F && R ? Cast<IAVPlanetSurface>(R->GetRaw(UAVPlanetSurface::StaticClass(), F->GetActiveFrameId())) : nullptr;
		}

		static AV::DVec3 East(const AV::DVec3& Up) { return AV::Cross(FMath::Abs(Up.Z) < 0.9 ? AV::DVec3{0, 0, 1} : AV::DVec3{1, 0, 0}, Up).Normalized(); }

		/** Along the surface from the unit direction From toward the tangent T. */
		static AV::DVec3 Along(const AV::DVec3& From, const AV::DVec3& T, double Angle) { return (From * FMath::Cos(Angle) + T * FMath::Sin(Angle)).Normalized(); }

		/** The first water at least 12 m deep near AV.Player.WaterTestSite, and the way to its nearest shore. */
		bool FindSea()
		{
			const IAVPlanetSurface* S = Surface();
			const IConsoleVariable* V = IConsoleManager::Get().FindConsoleVariable(TEXT("AV.Player.WaterTestSite"));
			TArray<FString> Parts;
			if (V)
			{
				V->GetString().ParseIntoArrayWS(Parts);
			}
			double Sea = 0.0;
			if (!S || !S->HasSolidSurface() || !S->GetSeaLevelRadius(Sea) || Parts.Num() < 2)
			{
				return false;
			}
			const double Lat = FMath::DegreesToRadians(FCString::Atod(*Parts[0])), Lon = FMath::DegreesToRadians(FCString::Atod(*Parts[1]));
			const AV::DVec3 Site{FMath::Cos(Lat) * FMath::Cos(Lon), FMath::Cos(Lat) * FMath::Sin(Lon), FMath::Sin(Lat)};
			const auto At = [S](const AV::DVec3& D) { return S->QuerySurface(FVector3d(D.X, D.Y, D.Z), 0); };
			const auto Spoke = [](const AV::DVec3& Up, int32 K, int32 N)
			{
				const double A = UE_DOUBLE_TWO_PI * K / N;
				const AV::DVec3 E = East(Up);
				return E * FMath::Cos(A) + AV::Cross(Up, E) * FMath::Sin(A);
			};
			for (double Ring = 0.0; Ring <= 8000.0; Ring += 100.0)
			{
				for (int32 I = 0; I < (Ring > 0.0 ? 36 : 1); ++I)
				{
					const AV::DVec3 Q = Along(Site, Spoke(Site, I, 36), Ring / Sea);
					const FAVSurfacePoint P = At(Q);
					if (!P.bUnderwater || P.WaterKind != EAVWaterKind::Ocean || P.WaterSurfaceHeight - P.Height < 12.0)
					{
						continue;
					}
					for (double D = 50.0; D <= 3000.0; D += 50.0)
					{
						for (int32 K = 0; K < 24; ++K)
						{
							const AV::DVec3 T = Spoke(Q, K, 24);
							if (!At(Along(Q, T, D / Sea)).bUnderwater)
							{
								SeaDir = Q;
								ShoreWay = T;
								ShoreAway = D;
								SeaRadius = Sea;
								UE_LOG(LogAVPlayer, Log, TEXT("AVAirTest: sea site %.0f m from the pinned one, shore %.0f m away."), Ring, D);
								return true;
							}
						}
					}
				}
			}
			return false;
		}

		/** The nearest open lake at least 300 m in radius within 120 km of the sea site. */
		bool FindLake()
		{
			const IAVPlanetSurface* S = Surface();
			TArray<FAVWaterBody> Found;
			if (S)
			{
				S->GetLakes(FVector3d(SeaDir.X, SeaDir.Y, SeaDir.Z) * SeaRadius, 120000.0, Found);
			}
			double Best = 1.0e30;
			for (const FAVWaterBody& L : Found)
			{
				const AV::DVec3 D{L.CentreDirection.X, L.CentreDirection.Y, L.CentreDirection.Z};
				const double Away = (D - SeaDir).Length();
				if (!L.bFrozen && L.ShoreRadius >= 300.0 && Away < Best)
				{
					Best = Away;
					LakeDir = D;
					LakeSurface = L.SurfaceRadius;
					LakeShore = L.ShoreRadius;
				}
			}
			if (Best < 1.0e30)
			{
				UE_LOG(LogAVPlayer, Log, TEXT("AVAirTest: lake %.0f m in radius, %.1f km from the sea site."), LakeShore, Best * SeaRadius / 1000.0);
			}
			return Best < 1.0e30;
		}

		/** The way the sun's light comes from, frame-local (engine axes are frame-local axes). */
		AV::DVec3 SunWay() const
		{
			for (TActorIterator<ADirectionalLight> It(Player->GetWorld()); It; ++It)
			{
				const UDirectionalLightComponent* L = Cast<UDirectionalLightComponent>(It->GetLightComponent());
				if (L && L->IsUsedAsAtmosphereSunLight() && L->GetAtmosphereSunLightIndex() == 0)
				{
					const FVector D = -L->GetDirection();
					return AV::DVec3{D.X, D.Y, D.Z};
				}
			}
			return East(SeaDir);
		}

		/** Where the scene's camera starts (over the water, unit direction) and which way it looks and flies. */
		void Aim(const FScene& S)
		{
			const AV::DVec3 Site = S.Look == ELook::Lake ? LakeDir : SeaDir;
			Level = S.Look == ELook::Lake ? LakeSurface : SeaRadius;
			AV::DVec3 Way = ShoreWay;
			double Back = 0.0;
			if (S.Look == ELook::Shore)
			{
				// Along the coast at a slant, from out at sea: water in front, the shore crossing the picture.
				const AV::DVec3 Side = AV::Cross(SeaDir, ShoreWay);
				Way = (ShoreWay * FMath::Cos(UE_DOUBLE_PI / 4.0) + Side * FMath::Sin(UE_DOUBLE_PI / 4.0)).Normalized();
				Back = FMath::Max(0.0, S.Height * 1.5 - ShoreAway);
			}
			else if (S.Look == ELook::Sun)
			{
				const AV::DVec3 Sun = SunWay();
				Way = (Sun - Site * AV::Dot(Sun, Site)).Normalized();
				Back = 0.0;
			}
			else
			{
				Way = East(Site);
				Back = LakeShore + S.Height * 0.5;
			}
			PathStart = Along(Site, Way * -1.0, Back / Level);
			// The heading carried to the start along the same great circle.
			Heading = (Way * FMath::Cos(Back / Level) + Site * FMath::Sin(Back / Level)).Normalized();
			bPlaced = true;
		}

		/** Move the camera to where it is Metres along its path. */
		void Place(double Metres)
		{
			const UAVFrameSubsystem* F = UAVFrameSubsystem::Get(Player.Get());
			ACameraActor* C = Camera.Get();
			const FScene& S = Scenes[SceneIndex];
			const double A = Metres / (Level + S.Height);
			const AV::DVec3 Up = Along(PathStart, Heading, A);
			const AV::DVec3 Ahead = (Heading * FMath::Cos(A) - PathStart * FMath::Sin(A)).Normalized();
			Eye = Up * (Level + S.Height);
			const double P = FMath::DegreesToRadians(S.Pitch);
			Forward = Ahead * FMath::Cos(P) + Up * FMath::Sin(P);
			ViewUp = Up * FMath::Cos(P) - Ahead * FMath::Sin(P);
			C->SetActorLocationAndRotation(F->FrameLocalToEngine(Eye), FRotationMatrix::MakeFromXZ(AV::ToFVector(Forward), AV::ToFVector(ViewUp)).ToQuat());
		}

		void Next(EStep S)
		{
			Step = S;
			Time = 0.0;
			Ticks = 0;
			Travelled = 0.0;
			bShot = false;
			Shots.Reset();
			Poses.Reset();
		}

		void Request()
		{
			bWantFrame = true;
			FScreenshotRequest::RequestScreenshot(FPaths::Combine(Dir, TEXT("unused.png")), /*bShowUI*/ false, /*bAddFilenameSuffix*/ false); // comes back through the capture event
		}

		void Save(const TCHAR* Burst)
		{
			const FScene& S = Scenes[SceneIndex];
			FString Csv = TEXT("frame,eye_x,eye_y,eye_z,fwd_x,fwd_y,fwd_z,up_x,up_y,up_z,level,fov\n");
			int32 Bad = 0;
			for (int32 I = 0; I < Shots.Num(); ++I)
			{
				for (FColor& C : Shots[I].Px)
				{
					C.A = 255;
				}
				const FString Name = FPaths::Combine(Dir, FString::Printf(TEXT("%s_%s_%02d.png"), S.Name, Burst, I));
				Bad += FImageUtils::SaveImageByExtension(*Name, FImageView(Shots[I].Px.GetData(), Shots[I].W, Shots[I].H)) ? 0 : 1;
				Csv += Poses.IsValidIndex(I) ? FString::Printf(TEXT("%d,%s\n"), I, *Poses[I]) : FString();
			}
			Bad += FFileHelper::SaveStringToFile(Csv, *FPaths::Combine(Dir, FString::Printf(TEXT("%s_%s.csv"), S.Name, Burst))) ? 0 : 1;
			UE_LOG(LogAVPlayer, Log, TEXT("AVAirTest: [%s %s] %d pictures%s"), S.Name, Burst, Shots.Num(), Bad ? TEXT(", SOME NOT SAVED") : TEXT(""));
		}

		/** One picture, then on. */
		void Single(const TCHAR* Name, double After, EStep Then)
		{
			if (!bShot && Time > After)
			{
				bShot = true;
				Poses.Add(Pose());
				Request();
			}
			else if (Shots.Num() > 0)
			{
				Save(Name);
				Next(Then);
			}
		}

		FString Pose() const
		{
			return FString::Printf(TEXT("%.6f,%.6f,%.6f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.4f,90"), Eye.X, Eye.Y, Eye.Z, Forward.X, Forward.Y, Forward.Z, ViewUp.X, ViewUp.Y, ViewUp.Z, Level);
		}

		/** Consecutive frames at Speed; true when saved. The picture asked for here is of the frame drawn next. */
		bool Burst(const TCHAR* Name, double Speed)
		{
			constexpr int32 Lead = 30; // frames under way before the first picture, for the temporal upscaler
			FixedStep(true);
			++Ticks;
			Travelled += Speed / 60.0;
			Place(Travelled);
			if (Ticks <= Lead)
			{
				return false;
			}
			if (Poses.Num() < FrameCount)
			{
				Poses.Add(Pose());
				Request();
				return false;
			}
			if (Shots.Num() < FrameCount && Ticks < Lead + FrameCount + 30)
			{
				return false;
			}
			if (Shots.Num() != Poses.Num())
			{
				UE_LOG(LogAVPlayer, Warning, TEXT("AVAirTest: %d pictures for %d frames; the poses may not match."), Shots.Num(), Poses.Num());
			}
			Save(Name);
			FixedStep(false);
			return true;
		}

		bool Tick(float Dt)
		{
			AAVPlayerCharacter* P = Player.Get();
			if (!P || !Camera.IsValid())
			{
				CleanUp(TEXT("stopped: the player or the camera is gone"));
				return false;
			}
			if (SceneIndex >= Scenes.Num())
			{
				CleanUp(TEXT("DONE"));
				return false;
			}
			const FScene& S = Scenes[SceneIndex];
			Time += Dt;
			if (Step == EStep::Settle)
			{
				if (!bPlaced)
				{
					const bool bLake = S.Look == ELook::Lake;
					bTravelled = SceneIndex == 0 || bLake != bAtLake;
					bAtLake = bLake;
					if ((bLake && !FindLake()) || (bTravelled && !P->PlaceOnWater(bLake ? LakeDir : SeaDir, 0.5)))
					{
						UE_LOG(LogAVPlayer, Warning, TEXT("AVAirTest: [%s] SKIPPED, no such water."), S.Name);
						++SceneIndex;
						return true;
					}
					Aim(S);
					bTimed = false;
					Time = 0.0;
				}
				Place(0.0);
				if (!bTimed && Time > 1.0) // reads the local time at the camera, so only after the move
				{
					bTimed = true;
					GEngine->Exec(P->GetWorld(), TEXT("AV.Sky.SetTime 14.5"));
				}
				if (bTimed && Time > 2.0 && S.Look == ELook::Sun)
				{
					Aim(S); // the sun has moved
				}
				if (Time > (bTravelled ? 60.0 : 30.0))
				{
					Next(EStep::Still);
				}
				return true;
			}
			if (Step == EStep::Still)
			{
				Place(0.0);
				if (Shots.Num() == 0)
				{
					++Ticks;
				}
				if (!bShot && Time > 3.0)
				{
					UE_LOG(LogAVPlayer, Log, TEXT("AVAirTest: [%s] %.0f m up, %.1f fps standing still"), S.Name, S.Height, Ticks / Time);
				}
				Single(TEXT("still"), 3.0, EStep::Mask);
				return true;
			}
			if (Step == EStep::Mask)
			{
				Place(0.0);
				Set(TEXT("AV.Water.DebugFlat"), TEXT("5"));
				Single(TEXT("mask"), 1.0, EStep::Hold);
				if (Step != EStep::Mask)
				{
					Set(TEXT("AV.Water.DebugFlat"), TEXT("0"));
				}
				return true;
			}
			if (Step == EStep::Hold)
			{
				if (Time < 6.0 && Ticks == 0) // the paint leaves the picture's history and its exposure
				{
					return true;
				}
				if (Burst(TEXT("hold"), 0.0))
				{
					Next(EStep::Slow);
				}
			}
			else if (Step == EStep::Slow)
			{
				if (Burst(TEXT("slow"), 100.0))
				{
					Next(EStep::Fast);
				}
			}
			else if (Burst(TEXT("fast"), 2.0 * S.Height))
			{
				++SceneIndex;
				bPlaced = false;
				Next(EStep::Settle);
			}
			return true;
		}

		TWeakObjectPtr<AAVPlayerCharacter> Player;
		TWeakObjectPtr<ACameraActor> Camera;
		FTSTicker::FDelegateHandle Handle;
		FDelegateHandle CaptureHandle;
		TArray<FScene> Scenes;
		TArray<FShot> Shots;
		TArray<FString> Poses;
		TMap<FString, FString> Saved;
		FString Dir;
		int32 SceneIndex = 0;
		int32 FrameCount = 20;
		int32 Ticks = 0;
		EStep Step = EStep::Settle;
		double Time = 0.0;
		double Travelled = 0.0;
		double WasDelta = 1.0 / 30.0;
		bool bFixed = false;
		bool bWasFixed = false;
		bool bShot = false;
		bool bWantFrame = false;
		bool bPlaced = false;
		bool bTimed = false;
		bool bAtLake = false;
		bool bTravelled = false;

		AV::DVec3 SeaDir, ShoreWay, LakeDir; // unit, frame-local
		double SeaRadius = 0.0, ShoreAway = 0.0, LakeSurface = 0.0, LakeShore = 0.0;
		AV::DVec3 PathStart, Heading; // the current scene's path
		double Level = 0.0;       // its water's radius
		AV::DVec3 Eye, Forward, ViewUp;
	};
	FAirTest GAirTest;
}

static FAutoConsoleCommandWithWorldAndArgs GAVPlayerAirTestCmd(
	TEXT("AV.Player.AirTest"),
	TEXT("AV.Player.AirTest [scenes=all] [Frames=20] [Chop=0.6] | stop - the sea and a lake from 60 m to 10 km up: pictures, frame rate and bursts of consecutive frames still and moving, for Tools/water_flicker.py."),
	FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
	{
		if (Args.Num() > 0 && Args[0].Equals(TEXT("stop"), ESearchCase::IgnoreCase))
		{
			AVAirTestPrivate::GAirTest.Stop(TEXT("stopped by command"));
			return;
		}
		APlayerController* PC = World ? World->GetFirstPlayerController() : nullptr;
		if (AAVPlayerCharacter* P = PC ? Cast<AAVPlayerCharacter>(PC->GetPawn()) : nullptr)
		{
			AVAirTestPrivate::GAirTest.Start(P, Args.Num() > 0 ? Args[0] : FString(), Args.Num() > 1 ? FCString::Atoi(*Args[1]) : 20, Args.Num() > 2 ? FCString::Atod(*Args[2]) : 0.6);
		}
		else
		{
			UE_LOG(LogAVPlayer, Warning, TEXT("AVAirTest: needs the player on foot."));
		}
	}));
