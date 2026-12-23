// Copyright AetherVoxel. All rights reserved.
//
// AVVehicleCheck.cpp — looks at the vehicles and flies the aircraft with nobody at the keyboard.
//
//   AV.Vehicle.Shots [aircraft|saucer|rocket|booster] [tag]
//       A camera on the vehicle takes one screenshot from each of its fixed places: always the same
//       framing, whatever the vehicle's attitude, so two builds can be compared.
//       Saved/Screenshots/<platform>/AVVehicle_<vehicle>_<view>[_tag].png
//   AV.Flight.FlightTest
//       AV::Flight::CheckPilot flies the boarded aircraft: take-off, gear up, banks, rudder, gear and
//       flaps down, landing on the same strip. Screenshots of each, then one PASS/FAIL line.

#include "AVAircraft.h"
#include "AVFlightModule.h"
#include "AVFlightMovementComponent.h"
#include "AVFlightSubsystem.h"
#include "AVCoreConversions.h"
#include "AVRocket.h"
#include "AVRocketMovementComponent.h"
#include "AVRocketSubsystem.h"
#include "AVSaucer.h"
#include "AVSaucerSubsystem.h"
#include "Camera/CameraActor.h"
#include "Camera/CameraComponent.h"
#include "Components/SpotLightComponent.h"
#include "Containers/Ticker.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "Frames/AVFrameSubsystem.h"
#include "GameFramework/PlayerController.h"
#include "HAL/IConsoleManager.h"
#include "Pure/AVCheckPilot.h"
#include "Pure/AVSaucerModel.h"
#include "UnrealClient.h"

namespace AVVehicleCheck
{
	/** A camera place about a vehicle, levelled with the local vertical. */
	struct FView
	{
		const TCHAR* Name;
		float Azimuth;   // deg from the nose (rocket: from the window side), + = to its right
		float Elevation; // deg above the horizon
		float Distance;  // m from the focus
		FVector Focus;   // m, vehicle axes
		bool bFill = false; // a lamp on the camera: undersides are black against the sky
	};

	const FView AircraftViews[] = {
		{TEXT("front"), 20.0f, 6.0f, 12.0f, FVector(0.0, 0.0, 0.0)},
		{TEXT("side"), 90.0f, 5.0f, 13.0f, FVector(-0.8, 0.0, 0.2)},
		{TEXT("rear"), 155.0f, 14.0f, 12.0f, FVector(-0.8, 0.0, 0.0)},
		{TEXT("above"), 35.0f, 60.0f, 13.0f, FVector(-0.8, 0.0, 0.0)},
		{TEXT("nose"), 40.0f, 3.0f, 4.5f, FVector(2.0, 0.0, -0.2)},
		{TEXT("gear"), 60.0f, -3.0f, 3.5f, FVector(0.0, 0.8, -0.7)},
		{TEXT("canopy"), 60.0f, 30.0f, 4.0f, FVector(0.5, 0.0, 0.5)},
		{TEXT("tail"), 140.0f, 15.0f, 4.5f, FVector(-4.2, 0.0, 0.6)},
	};
	/** Just below the first leg bay. */
	FVector SaucerBay()
	{
		const AV::Saucer::SaucerSpec S = AV::Saucer::MakeGasGiantSaucerSpec();
		for (int32 I = 0; I < S.NumContacts; ++I)
		{
			if (S.Contacts[I].Kind == AV::Flight::ContactKind::Gear)
			{
				return FVector(S.Contacts[I].Attach.X, S.Contacts[I].Attach.Y, -1.75);
			}
		}
		return FVector(3.0, 0.0, -1.75);
	}

	const FView SaucerViews[] = {
		{TEXT("front"), 15.0f, 8.0f, 17.0f, FVector(0.0, 0.0, 0.0)},
		{TEXT("above"), 30.0f, 50.0f, 17.0f, FVector(0.0, 0.0, 0.5)},
		{TEXT("below"), 30.0f, -28.0f, 15.0f, FVector(0.0, 0.0, -1.0), true},
		{TEXT("bay"), 25.0f, -30.0f, 4.0f, SaucerBay(), true},
		{TEXT("hatches"), 60.0f, 35.0f, 5.0f, FVector(2.0, 4.0, 0.8)},
		{TEXT("dome"), 160.0f, 40.0f, 6.0f, FVector(0.0, 0.0, 1.6)},
	};
	const FView StackViews[] = {
		{TEXT("stack"), 35.0f, 3.0f, 72.0f, FVector(-5.0, 0.0, 0.0)},
		{TEXT("engines"), 30.0f, 1.0f, 8.0f, FVector(-25.0, 0.0, 0.0)},
		{TEXT("interstage"), 30.0f, 5.0f, 9.0f, FVector(-1.5, 0.0, 0.0)},
		{TEXT("hatch"), 40.0f, 5.0f, 6.0f, FVector(12.3, 0.0, 0.5)},
	};
	const FView ShuttleViews[] = {
		{TEXT("shuttle"), 35.0f, 4.0f, 27.0f, FVector(6.5, 0.0, 0.0)},
		{TEXT("legs"), 30.0f, 6.0f, 9.0f, FVector(0.0, 0.0, 0.0)},
		{TEXT("feet"), 45.0f, 8.0f, 3.5f, FVector(-1.8, 2.6, 2.6)},
		{TEXT("hatch"), 40.0f, 5.0f, 6.0f, FVector(12.3, 0.0, 0.5)},
		{TEXT("tiles"), 180.0f, 8.0f, 14.0f, FVector(7.0, 0.0, 0.0)},
	};
	const FView BoosterViews[] = {
		{TEXT("dropped"), 40.0f, 12.0f, 26.0f, FVector(-12.0, 0.0, 0.0)},
		{TEXT("dropped_top"), 40.0f, 15.0f, 12.0f, FVector(-2.0, 0.0, 0.0)},
	};

	/** The camera: rides on the vehicle, so a moving one stays sharp and framed. */
	class FVehicleCamera
	{
	public:
		bool Begin(AActor* InTarget)
		{
			End();
			UWorld* World = InTarget ? InTarget->GetWorld() : nullptr;
			APlayerController* PC = World ? World->GetFirstPlayerController() : nullptr;
			if (!PC)
			{
				return false;
			}
			FActorSpawnParameters Params;
			Params.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
			ACameraActor* C = World->SpawnActor<ACameraActor>(InTarget->GetActorLocation(), FRotator::ZeroRotator, Params);
			if (!C)
			{
				return false;
			}
			C->GetCameraComponent()->bConstrainAspectRatio = false;
			C->GetCameraComponent()->SetFieldOfView(60.0f);
			C->AttachToActor(InTarget, FAttachmentTransformRules::KeepWorldTransform);
			USpotLightComponent* L = NewObject<USpotLightComponent>(C);
			L->SetupAttachment(C->GetCameraComponent());
			L->SetMobility(EComponentMobility::Movable);
			L->SetIntensityUnits(ELightUnits::Candelas);
			L->SetCastShadows(false);
			L->SetOuterConeAngle(45.0f);
			L->SetAttenuationRadius(static_cast<float>(60.0 * AV::MetresToUU));
			L->SetVisibility(false);
			L->RegisterComponent();
			Lamp = L;
			Camera = C;
			Target = InTarget;
			Chosen = nullptr;
			PC->SetViewTarget(C);
			return true;
		}

		/** Call every frame: the vehicle may turn under the view. False if the vehicle is gone. */
		bool Place(const FView& V)
		{
			ACameraActor* C = Camera.Get();
			const AActor* T = Target.Get();
			const UAVFrameSubsystem* Frames = T ? UAVFrameSubsystem::Get(T) : nullptr;
			if (!C || !Frames)
			{
				return false;
			}
			const FTransform At(T->GetActorQuat(), T->GetActorLocation());
			const FVector Up = AV::ToFVector(Frames->EngineToFrameLocal(T->GetActorLocation()).Normalized());
			// A standing rocket's nose is the vertical: its window side stands in for "ahead".
			FVector Ahead = FVector::VectorPlaneProject(T->GetActorForwardVector(), Up);
			if (Ahead.SizeSquared() < 0.25 || T->IsA<AAVRocket>() || T->IsA<AAVRocketDebris>())
			{
				Ahead = FVector::VectorPlaneProject(T->GetActorUpVector(), Up);
			}
			Ahead = Ahead.GetSafeNormal();
			if (Ahead.IsNearlyZero())
			{
				Ahead = FVector::VectorPlaneProject(T->GetActorRightVector(), Up).GetSafeNormal();
			}
			const FVector Right = FVector::CrossProduct(Up, Ahead);
			const FVector Focus = At.TransformPosition(V.Focus * AV::MetresToUU);
			// Never under the ground or behind a tree: go round the vehicle, then higher, for a clear line. The
			// place is chosen once per view, or the picture would jump while it settles.
			FCollisionQueryParams Params(SCENE_QUERY_STAT(AVVehicleCheck), false, T);
			Params.AddIgnoredActor(C);
			if (const APlayerController* PC = T->GetWorld()->GetFirstPlayerController())
			{
				Params.AddIgnoredActor(PC->GetPawn());
			}
			auto Clear = [&](float AzDeg, float ElDeg, FVector& OutEye) -> double
			{
				const double Az = FMath::DegreesToRadians(static_cast<double>(AzDeg)), El = FMath::DegreesToRadians(static_cast<double>(ElDeg));
				const FVector Dir = (Ahead * FMath::Cos(Az) + Right * FMath::Sin(Az)) * FMath::Cos(El) + Up * FMath::Sin(El);
				OutEye = Focus + Dir * V.Distance * AV::MetresToUU;
				FHitResult Hit;
				if (T->GetWorld()->SweepSingleByChannel(Hit, Focus, OutEye, FQuat::Identity, ECC_Visibility, FCollisionShape::MakeSphere(25.0f), Params) && !Hit.bStartPenetrating)
				{
					OutEye = Hit.Location;
					return Hit.Time;
				}
				return 1.0;
			};
			FVector Eye;
			if (Chosen != V.Name)
			{
				Chosen = V.Name;
				double Best = -1.0;
				for (const float Raise : {0.0f, 1.0f})
				{
					for (const float Turn : {0.0f, 25.0f, -25.0f, 50.0f, -50.0f, 80.0f, -80.0f, 120.0f, -120.0f})
					{
						const float ElTry = Raise > 0.0f ? FMath::Max(V.Elevation + 12.0f, 1.0f) : V.Elevation;
						const double Free = Clear(V.Azimuth + Turn, ElTry, Eye);
						if (Free > Best + 0.02)
						{
							Best = Free;
							ChosenAzimuth = V.Azimuth + Turn;
							ChosenElevation = ElTry;
						}
					}
				}
			}
			Clear(ChosenAzimuth, ChosenElevation, Eye);
			if (USpotLightComponent* L = Lamp.Get())
			{
				// About a tenth of full sun on the subject, whatever the distance.
				const double Metres = FVector::Dist(Eye, Focus) * AV::UUToMetres;
				L->SetIntensity(static_cast<float>(10000.0 * Metres * Metres));
				L->SetVisibility(V.bFill);
			}
			C->SetActorLocationAndRotation(Eye, FRotationMatrix::MakeFromXZ(Focus - Eye, Up).ToQuat());
			return true;
		}

		static void Shoot(const FString& Name)
		{
			FScreenshotRequest::RequestScreenshot(Name + TEXT(".png"), /*bShowUI*/ false, /*bAddFilenameSuffix*/ false);
			UE_LOG(LogAVFlight, Log, TEXT("AVVehicleCheck: screenshot %s."), *Name);
		}

		void End()
		{
			if (ACameraActor* C = Camera.Get())
			{
				APlayerController* PC = C->GetWorld() ? C->GetWorld()->GetFirstPlayerController() : nullptr;
				if (PC && PC->GetViewTarget() == C && PC->GetPawn())
				{
					PC->SetViewTarget(PC->GetPawn());
				}
				C->Destroy();
			}
			Camera.Reset();
			Target.Reset();
		}

	private:
		TWeakObjectPtr<ACameraActor> Camera;
		TWeakObjectPtr<USpotLightComponent> Lamp;
		TWeakObjectPtr<AActor> Target;
		const TCHAR* Chosen = nullptr; // the view whose place is chosen (the views' names are literals)
		float ChosenAzimuth = 0.0f, ChosenElevation = 0.0f;
	};

	/** AV.Vehicle.Shots: each view settles (temporal AA, streaming, exposure), then one screenshot. */
	class FShots
	{
	public:
		void Start(AActor* Vehicle, const FString& InPrefix, const FString& InTag, TConstArrayView<FView> InViews)
		{
			Stop();
			if (!Camera.Begin(Vehicle))
			{
				return;
			}
			Prefix = InPrefix;
			Tag = InTag;
			Views = InViews;
			Index = 0;
			Clock = 0.0f;
			bShot = false;
			Handle = FTSTicker::GetCoreTicker().AddTicker(FTickerDelegate::CreateLambda([this](float Dt) { return Tick(Dt); }));
		}

		void Stop()
		{
			if (Handle.IsValid())
			{
				FTSTicker::GetCoreTicker().RemoveTicker(Handle);
				Handle.Reset();
			}
			Camera.End();
		}

	private:
		bool Tick(float Dt)
		{
			constexpr float Settle = 1.5f, Hold = 0.4f; // s before the shot, and after it (it is taken at the frame's end)
			const bool bAlive = Views.IsValidIndex(Index) && Camera.Place(Views[Index]);
			if (!bAlive)
			{
				UE_LOG(LogAVFlight, Log, TEXT("AV.Vehicle.Shots: %s, %d of %d views."), Index == Views.Num() ? TEXT("done") : TEXT("stopped, the vehicle is gone"), Index, Views.Num());
				Handle.Reset(); // returning false removes the ticker
				Camera.End();
				return false;
			}
			Clock += Dt;
			if (!bShot && Clock > Settle)
			{
				bShot = true;
				FVehicleCamera::Shoot(FString::Printf(TEXT("AVVehicle_%s_%s%s%s"), *Prefix, Views[Index].Name, Tag.IsEmpty() ? TEXT("") : TEXT("_"), *Tag));
			}
			else if (bShot && Clock > Settle + Hold)
			{
				++Index;
				Clock = 0.0f;
				bShot = false;
			}
			return true;
		}

		FVehicleCamera Camera;
		FTSTicker::FDelegateHandle Handle;
		TConstArrayView<FView> Views;
		FString Prefix, Tag;
		int32 Index = 0;
		float Clock = 0.0f;
		bool bShot = false;
	};

	/** AV.Flight.FlightTest. */
	class FFlightTest
	{
	public:
		void Start(AAVAircraft* InAircraft)
		{
			Stop();
			Aircraft = InAircraft;
			Pilot.Begin(InAircraft->GetFlightMovement()->GetState());
			NextShot = 0;
			DoneClock = 0.0f;
			TerrainSeconds = 0.0f;
			Camera.Begin(InAircraft);
			Handle = FTSTicker::GetCoreTicker().AddTicker(FTickerDelegate::CreateLambda([this](float Dt) { return Tick(Dt); }));
			UE_LOG(LogAVFlight, Log, TEXT("AV.Flight.FlightTest: started."));
		}

		void Stop()
		{
			if (Handle.IsValid())
			{
				FTSTicker::GetCoreTicker().RemoveTicker(Handle);
				Handle.Reset();
			}
			Camera.End();
		}

	private:
		struct FShot
		{
			AV::Flight::CheckPhase Phase;
			double Time; // s into the phase
			FView View;
		};

		static TConstArrayView<FShot> Shots()
		{
			using AV::Flight::CheckPhase;
			static const FShot List[] = {
				{CheckPhase::Roll, 4.0, {TEXT("roll"), 60.0f, 6.0f, 12.0f, FVector::ZeroVector}},
				{CheckPhase::Climb, 4.0, {TEXT("gear_moving"), 40.0f, -25.0f, 9.0f, FVector::ZeroVector}},
				{CheckPhase::Climb, 13.0, {TEXT("gear_up"), 40.0f, -35.0f, 10.0f, FVector::ZeroVector}},
				{CheckPhase::Sweep, 0.5, {TEXT("ailerons_right"), 180.0f, 14.0f, 9.0f, FVector(-1.0, 0.0, 0.0)}},
				{CheckPhase::Sweep, 2.3, {TEXT("bank_right"), 180.0f, 10.0f, 13.0f, FVector::ZeroVector}},
				{CheckPhase::Sweep, 5.5, {TEXT("bank_left"), 180.0f, 10.0f, 13.0f, FVector::ZeroVector}},
				{CheckPhase::Sweep, 9.8, {TEXT("rudder_right"), 180.0f, 30.0f, 8.0f, FVector(-3.0, 0.0, 0.3)}},
				{CheckPhase::Configure, 5.0, {TEXT("flaps_gear_down"), 150.0f, -12.0f, 10.0f, FVector::ZeroVector}},
				{CheckPhase::Land, 1.0, {TEXT("landing"), 60.0f, 6.0f, 13.0f, FVector::ZeroVector}},
				{CheckPhase::Done, 1.0, {TEXT("stopped"), 30.0f, 8.0f, 12.0f, FVector::ZeroVector}},
			};
			return List;
		}

		bool Tick(float Dt)
		{
			using AV::Flight::CheckPhase;
			AAVAircraft* A = Aircraft.Get();
			UAVFlightMovementComponent* Move = A ? A->GetFlightMovement() : nullptr;
			if (!Move || (!A->IsOccupied() && Pilot.Phase != CheckPhase::Done))
			{
				UE_LOG(LogAVFlight, Warning, TEXT("AV.Flight.FlightTest: FAIL, the aircraft or its pilot is gone."));
				return Finish();
			}
			if (Dt <= 0.0f)
			{
				return true;
			}
			const AV::Flight::State& St = Move->GetState();
			const double Gravity = Move->GetEnvironment().Gravity.Size() * AV::UUToMetres;
			AV::Flight::Controls Want = Move->GetControls();
			const CheckPhase Before = Pilot.Phase;
			Pilot.Update(St, Move->GetGroundDistance(), AV::Flight::RestingHeight(Move->GetPureSpec(), FMath::Max(Gravity, 0.5)), Dt, Want);
			if (Pilot.Phase == CheckPhase::Place)
			{
				AV::DVec3 Position, Velocity;
				AV::DQuat Orientation;
				Pilot.Placement(St, Position, Velocity, Orientation);
				Move->SetSimKinematics(Position, Velocity, Orientation, AV::DVec3());
				// Teleported over a kilometre: hold it there until the terrain under it has its collision again.
				TerrainSeconds = Move->GetGroundDistance() < 20.0 && !Move->IsUsingAnalyticGround() ? TerrainSeconds + Dt : 0.0f;
				if (TerrainSeconds > 2.0f || Pilot.Time > 30.0)
				{
					UE_LOG(LogAVFlight, Log, TEXT("AV.Flight.FlightTest: held %.1f s over the strip, terrain %s."), Pilot.Time, TerrainSeconds > 2.0f ? TEXT("ready") : TEXT("NOT ready"));
					Pilot.Placed();
				}
			}
			if (Pilot.Phase != Before)
			{
				UE_LOG(LogAVFlight, Log, TEXT("AV.Flight.FlightTest: %.1f s, phase %d, TAS %.1f m/s, AGL %.1f m."), Pilot.Total, static_cast<int32>(Pilot.Phase),
					St.Air.TrueAirspeed, Move->GetGroundDistance());
			}
			if (A->IsOccupied())
			{
				// Levers go straight to the controls; the sticks go the way the pilot's do.
				AV::Flight::Controls& C = Move->GetControls();
				C.bGearDown = Want.bGearDown;
				C.FlapStage = Want.FlapStage;
				C.Assist = Want.Assist;
				A->SetScriptedInput(static_cast<float>(Want.Throttle), static_cast<float>(Want.Yaw), static_cast<float>(Want.Brake), 0.5f,
					static_cast<float>(Want.Pitch), static_cast<float>(Want.Roll));
				C.bParkingBrake = Want.bParkingBrake;
			}

			const TConstArrayView<FShot> List = Shots();
			while (List.IsValidIndex(NextShot) && List[NextShot].Phase < Pilot.Phase)
			{
				++NextShot; // its phase was over before its time came
			}
			if (List.IsValidIndex(NextShot))
			{
				if (Hold <= 0.0f)
				{
					Camera.Place(List[NextShot].View);
				}
				if (List[NextShot].Phase == Pilot.Phase && FMath::Max(Pilot.Time, static_cast<double>(DoneClock)) >= List[NextShot].Time)
				{
					FVehicleCamera::Shoot(FString::Printf(TEXT("AVFlightTest_%02d_%s"), NextShot + 1, List[NextShot].View.Name));
					Hold = 0.3f;
					Held = List[NextShot].View;
					++NextShot;
				}
			}
			if (Hold > 0.0f)
			{
				Hold -= Dt; // the shot is taken at the end of the frame: keep its framing until then
				Camera.Place(Held);
			}
			if (Pilot.Phase == CheckPhase::Done)
			{
				DoneClock += Dt;
				if (DoneClock > 2.5f)
				{
					UE_LOG(LogAVFlight, Log, TEXT("AV.Flight.FlightTest: %s. %.0f s, top %.0f m, bank right %.0f left %.0f deg, gear up %d down %d, touchdown %.2f m/s%s%s."),
						Pilot.Passed(St) ? TEXT("PASS") : TEXT("FAIL"), Pilot.Total, Pilot.TopHeight, FMath::RadiansToDegrees(Pilot.MaxBankRight),
						FMath::RadiansToDegrees(Pilot.MaxBankLeft), Pilot.bGearWentUp ? 1 : 0, Pilot.bGearCameDown ? 1 : 0, Pilot.TouchdownSink,
						A->IsCrashed() ? TEXT(", crashed") : TEXT(""), Pilot.bTimedOut ? TEXT(", timed out") : TEXT(""));
					return Finish();
				}
			}
			return true;
		}

		bool Finish()
		{
			Handle.Reset(); // returning false removes the ticker
			Camera.End();
			return false;
		}

		TWeakObjectPtr<AAVAircraft> Aircraft;
		AV::Flight::CheckPilot Pilot;
		FVehicleCamera Camera;
		FTSTicker::FDelegateHandle Handle;
		FView Held = {TEXT(""), 0.0f, 0.0f, 10.0f, FVector::ZeroVector};
		int32 NextShot = 0;
		float DoneClock = 0.0f, Hold = 0.0f, TerrainSeconds = 0.0f;
	};

	FShots GShots;
	FFlightTest GFlightTest;

	FAutoConsoleCommandWithWorldAndArgs GShotsCmd(TEXT("AV.Vehicle.Shots"),
		TEXT("AV.Vehicle.Shots [aircraft|saucer|rocket|booster] [tag]: screenshots of the nearest one from fixed places around it (booster = the last dropped stage)."),
		FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
		{
			const FString Kind = Args.Num() > 0 ? Args[0].ToLower() : FString(TEXT("aircraft"));
			const FString Tag = Args.Num() > 1 ? Args[1] : FString();
			AActor* Vehicle = nullptr;
			TConstArrayView<FView> Views;
			if (!World)
			{
				return;
			}
			if (Kind == TEXT("saucer"))
			{
				const UAVSaucerSubsystem* S = World->GetSubsystem<UAVSaucerSubsystem>();
				Vehicle = S ? S->FindNearestSaucer() : nullptr;
				Views = SaucerViews;
			}
			else if (Kind == TEXT("rocket"))
			{
				const UAVRocketSubsystem* S = World->GetSubsystem<UAVRocketSubsystem>();
				AAVRocket* Rocket = S ? S->FindNearestRocket() : nullptr;
				Vehicle = Rocket;
				Views = Rocket && Rocket->GetRocketMovement()->GetState().FirstStage > 0 ? TConstArrayView<FView>(ShuttleViews) : TConstArrayView<FView>(StackViews);
			}
			else if (Kind == TEXT("booster"))
			{
				for (TActorIterator<AAVRocketDebris> It(World); It; ++It)
				{
					Vehicle = *It;
				}
				Views = BoosterViews;
			}
			else
			{
				const UAVFlightSubsystem* S = World->GetSubsystem<UAVFlightSubsystem>();
				Vehicle = S ? S->FindNearestAircraft() : nullptr;
				Views = AircraftViews;
			}
			if (!Vehicle)
			{
				UE_LOG(LogAVFlight, Warning, TEXT("AV.Vehicle.Shots: no %s here."), *Kind);
				return;
			}
			GShots.Start(Vehicle, Kind, Tag, Views);
		}));

	FAutoConsoleCommandWithWorld GFlightTestCmd(TEXT("AV.Flight.FlightTest"),
		TEXT("Fly the boarded aircraft with no hands: take-off, gear up, banks, rudder, gear and flaps down, landing on the same strip. Screenshots, then PASS/FAIL."),
		FConsoleCommandWithWorldDelegate::CreateLambda([](UWorld* World)
		{
			const UAVFlightSubsystem* S = World ? World->GetSubsystem<UAVFlightSubsystem>() : nullptr;
			AAVAircraft* A = S ? S->FindNearestAircraft() : nullptr;
			if (!A || !A->IsOccupied() || A->IsCrashed() || A->GetFlightMovement()->GetGroundDistance() > 5.0)
			{
				UE_LOG(LogAVFlight, Warning, TEXT("AV.Flight.FlightTest: needs a boarded aircraft standing on the ground (AV.Flight.Spawn, AV.Flight.Board)."));
				return;
			}
			GFlightTest.Start(A);
		}));
} // namespace AVVehicleCheck
