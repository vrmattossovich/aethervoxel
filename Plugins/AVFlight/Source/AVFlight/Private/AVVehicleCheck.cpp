// Copyright AetherVoxel. All rights reserved.
//
// AVVehicleCheck.cpp — looks at the vehicles and flies the aircraft with nobody at the keyboard.
//
//   AV.Vehicle.Shots [aircraft|saucer|rocket|booster] [tag]
//       A camera on the vehicle takes one screenshot from each of its fixed places: always the same
//       framing, whatever the vehicle's attitude, so two builds can be compared.
//       Saved/Screenshots/<platform>/AVVehicle_<vehicle>_<view>[_tag].png
//   AV.Flight.FlightTest [tag]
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
#include "Contracts/AVPlanetSurface.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "Frames/AVFrameSubsystem.h"
#include "GameFramework/PlayerController.h"
#include "HAL/IConsoleManager.h"
#include "Pure/AVCheckPilot.h"
#include "Pure/AVSaucerModel.h"
#include "Services/AVServiceRegistry.h"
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
		{TEXT("engines"), 60.0f, 1.0f, 5.5f, FVector(-25.0, 0.0, 0.0)},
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
				// About a hazy sky's light on the subject, whatever the distance: more bleaches a pale hull.
				const double Metres = FVector::Dist(Eye, Focus) * AV::UUToMetres;
				L->SetIntensity(static_cast<float>(1200.0 * Metres * Metres));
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

	/**
	 * Metres of dry, even, open ground ahead of a point (up to Wanted), as the wheels will meet it: a step
	 * of more than 0.35 m in 2.5 m (a channel's edge, a tree's trunk or crown, a rock) ends it, and so does water.
	 */
	double ClearRunAhead(const AActor* Aircraft, const FVector& Start, const FVector& Heading, const FVector& Up, double Wanted)
	{
		constexpr double StepM = 2.5, MaxRiseM = 0.35;
		const UWorld* World = Aircraft->GetWorld();
		const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(Aircraft);
		const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(Aircraft);
		const IAVPlanetSurface* Surface = Registry && Frames ? Registry->Get<IAVPlanetSurface>(Frames->GetActiveFrameId()) : nullptr;
		FCollisionObjectQueryParams Objects;
		Objects.AddObjectTypesToQuery(ECC_WorldStatic);
		Objects.AddObjectTypesToQuery(ECC_WorldDynamic);
		FCollisionQueryParams Params(SCENE_QUERY_STAT(AVFlightTestStrip), false, Aircraft);
		TArray<AActor*> Attached;
		Aircraft->GetAttachedActors(Attached, true, true);
		Params.AddIgnoredActors(Attached);
		const FQuat Rot = FRotationMatrix::MakeFromXZ(Heading, Up).ToQuat();
		const FVector HalfBox = FVector(0.5 * StepM, 5.5, 1.3) * AV::MetresToUU; // the airframe, from 0.7 m to 3.3 m up

		FVector Last;
		for (int32 K = 0; K * StepM <= Wanted; ++K)
		{
			const FVector Near = (K == 0 ? Start : Last + Heading * (StepM * AV::MetresToUU));
			FHitResult Hit;
			if (!World->LineTraceSingleByObjectType(Hit, Near + Up * (4.0 * AV::MetresToUU), Near - Up * (8.0 * AV::MetresToUU), Objects, Params)
				|| (K > 0 && FMath::Abs(FVector::DotProduct(Hit.ImpactPoint - Last, Up)) > MaxRiseM * AV::MetresToUU)
				|| World->OverlapAnyTestByObjectType(Hit.ImpactPoint + Up * (2.0 * AV::MetresToUU), Rot, Objects, FCollisionShape::MakeBox(HalfBox), Params))
			{
				return FMath::Max(0.0, (K - 1) * StepM);
			}
			Last = Hit.ImpactPoint;
			if (Surface && K % 4 == 0)
			{
				const AV::DVec3 D = Frames->EngineToFrameLocal(Last).Normalized();
				if (Surface->QuerySurface(FVector3d(D.X, D.Y, D.Z), 0).bUnderwater)
				{
					return FMath::Max(0.0, (K - 4) * StepM);
				}
			}
		}
		return Wanted;
	}

	/** AV.Flight.FlightTest. */
	class FFlightTest
	{
	public:
		void Start(AAVAircraft* InAircraft, const FString& InTag)
		{
			Stop();
			Aircraft = InAircraft;
			Tag = InTag;
			LastHeight = InAircraft->GetFlightMovement()->GetGroundDistance();
			bFlying = false;
			WaitSeconds = 0.0f;
			GoodLooks = 0;
			NextLook = 1.0f;
			NextShot = 0;
			DoneClock = 0.0f;
			TerrainSeconds = 0.0f;
			Camera.Begin(InAircraft);
			Handle = FTSTicker::GetCoreTicker().AddTicker(FTickerDelegate::CreateLambda([this](float Dt) { return Tick(Dt); }));
			UE_LOG(LogAVFlight, Log, TEXT("AV.Flight.FlightTest: started, waiting for the ground around the aircraft."));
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
		/**
		 * Turn the standing aircraft to the longest clear run around it, its own heading first. AV.Flight.Spawn
		 * only looks for 120 m, and this aircraft needs about 210 m to lift off and 195 m to land.
		 */
		static double FaceClearRun(const AAVAircraft& A, UAVFlightMovementComponent& Move, bool bTurn)
		{
			constexpr double Wanted = 260.0;
			const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(&A);
			if (!Frames)
			{
				return 0.0;
			}
			const FVector At = A.GetActorLocation();
			const FVector Up = AV::ToFVector(Frames->EngineToFrameLocal(At).Normalized());
			const FVector Ahead = FVector::VectorPlaneProject(A.GetActorForwardVector(), Up).GetSafeNormal();
			double Best = -1.0, BestTurn = 0.0;
			for (int32 I = 0; I < 24 && Best < Wanted; ++I)
			{
				const double Turn = ((I + 1) / 2) * (I % 2 == 0 ? 15.0 : -15.0); // 0, -15, 15, -30 ... 180
				const double Run = ClearRunAhead(&A, At, Ahead.RotateAngleAxis(Turn, Up), Up, Wanted);
				if (Run > Best + 5.0)
				{
					Best = Run;
					BestTurn = Turn;
				}
			}
			if (!bTurn)
			{
				return Best;
			}
			UE_LOG(LogAVFlight, Log, TEXT("AV.Flight.FlightTest: %.0f m of clear ground at %.0f deg from the aircraft's heading."), Best, BestTurn);
			if (Best < LongEnough)
			{
				UE_LOG(LogAVFlight, Warning, TEXT("AV.Flight.FlightTest: that is too short for this check."));
			}
			if (BestTurn != 0.0)
			{
				const AV::DVec3 Position = Move.GetState().Position;
				const AV::DVec3 Forward = Frames->EngineToFrameLocal(At + Ahead.RotateAngleAxis(BestTurn, Up) * AV::MetresToUU) - Frames->EngineToFrameLocal(At);
				Move.SetSimKinematics(Position, AV::DVec3(), AV::Flight::LevelOrientation(Position, Forward), AV::DVec3());
			}
			return Best;
		}

		/**
		 * Boarding from afar (AV.Flight.Board) moves the player, and the terrain streams in again: there is no run
		 * to measure until its collision is back. Three good looks a second apart, then off.
		 */
		bool WaitForGround(const AAVAircraft& A, UAVFlightMovementComponent& Move, float Dt)
		{
			WaitSeconds += Dt;
			Move.GetControls().bParkingBrake = true;
			if (WaitSeconds < NextLook)
			{
				return false;
			}
			NextLook = WaitSeconds + 1.0f;
			const bool bGood = !Move.IsUsingAnalyticGround() && FaceClearRun(A, Move, false) >= LongEnough;
			GoodLooks = bGood ? GoodLooks + 1 : 0;
			if (GoodLooks < 3)
			{
				return false;
			}
			UE_LOG(LogAVFlight, Log, TEXT("AV.Flight.FlightTest: waited %.1f s for the ground."), WaitSeconds);
			// The height from before the turn: turning clears the measured one, and the pilot must not think it is flying.
			LastHeight = Move.GetGroundDistance() < 1.0e8 ? Move.GetGroundDistance() : LastHeight;
			FaceClearRun(A, Move, true);
			Pilot.Begin(Move.GetState());
			return true;
		}

		/** Where the aircraft is along the line it started on, and beside it, m. */
		FString Where(const AV::Flight::State& St) const
		{
			const AV::DVec3 D = St.Position - Pilot.StartPosition;
			const double Along = AV::Dot(D, Pilot.StartForward);
			const double Beside = AV::Dot(D, AV::Cross(Pilot.StartPosition.Normalized(), Pilot.StartForward));
			return FString::Printf(TEXT("%.0f m along the strip, %.0f m beside it"), Along, Beside);
		}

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
			if (!bFlying)
			{
				Camera.Place(Shots()[0].View);
				bFlying = WaitForGround(*A, *Move, Dt);
				if (!bFlying && WaitSeconds > 60.0f)
				{
					UE_LOG(LogAVFlight, Warning, TEXT("AV.Flight.FlightTest: FAIL, no %.0f m of clear, loaded ground in any direction (longest %.0f m, %s ground)."), LongEnough,
						FaceClearRun(*A, *Move, false), Move->IsUsingAnalyticGround() ? TEXT("analytic") : TEXT("terrain"));
					return Finish();
				}
				return true;
			}
			const AV::Flight::State& St = Move->GetState();
			const double Gravity = Move->GetEnvironment().Gravity.Size() * AV::UUToMetres;
			AV::Flight::Controls Want = Move->GetControls();
			const CheckPhase Before = Pilot.Phase;
			const bool bTouchedBefore = Pilot.bTouched;
			// Moving the aircraft clears the measured height until the next fixed step: keep the last one.
			const bool bMeasured = Move->GetGroundDistance() < 1.0e8;
			if (bMeasured)
			{
				LastHeight = Move->GetGroundDistance();
			}
			Pilot.Update(St, LastHeight, AV::Flight::RestingHeight(Move->GetPureSpec(), FMath::Max(Gravity, 0.5)), Dt, Want);
			if (Pilot.bTouched && !bTouchedBefore)
			{
				UE_LOG(LogAVFlight, Log, TEXT("AV.Flight.FlightTest: touched down at %.2f m/s, %s, %.1f m/s."), Pilot.TouchdownSink, *Where(St), St.Velocity.Length());
			}
			if (Pilot.Phase == CheckPhase::Place)
			{
				const bool bTerrain = bMeasured && LastHeight < 20.0 && !Move->IsUsingAnalyticGround(); // read before the move clears it
				AV::DVec3 Position, Velocity;
				AV::DQuat Orientation;
				Pilot.Placement(St, Position, Velocity, Orientation);
				Move->SetSimKinematics(Position, Velocity, Orientation, AV::DVec3());
				// Teleported over a kilometre: hold it there until the terrain under it has its collision again.
				TerrainSeconds = bTerrain ? TerrainSeconds + Dt : (bMeasured ? 0.0f : TerrainSeconds);
				if (TerrainSeconds > 2.0f || Pilot.Time > 30.0)
				{
					UE_LOG(LogAVFlight, Log, TEXT("AV.Flight.FlightTest: held %.1f s over the strip, terrain %s."), Pilot.Time, TerrainSeconds > 2.0f ? TEXT("ready") : TEXT("NOT ready"));
					Pilot.Placed();
				}
			}
			if (Pilot.Phase != Before)
			{
				UE_LOG(LogAVFlight, Log, TEXT("AV.Flight.FlightTest: %.1f s, phase %d, TAS %.1f m/s, AGL %.1f m, %s."), Pilot.Total, static_cast<int32>(Pilot.Phase),
					St.Air.TrueAirspeed, LastHeight, *Where(St));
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
					FVehicleCamera::Shoot(FString::Printf(TEXT("AVFlightTest_%02d_%s%s%s"), NextShot + 1, List[NextShot].View.Name, Tag.IsEmpty() ? TEXT("") : TEXT("_"), *Tag));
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
					UE_LOG(LogAVFlight, Log, TEXT("AV.Flight.FlightTest: %s. %.0f s, top %.0f m, bank right %.0f left %.0f deg, gear up %d down %d, touchdown %.2f m/s, stopped %s%s%s."),
						Pilot.Passed(St) ? TEXT("PASS") : TEXT("FAIL"), Pilot.Total, Pilot.TopHeight, FMath::RadiansToDegrees(Pilot.MaxBankRight),
						FMath::RadiansToDegrees(Pilot.MaxBankLeft), Pilot.bGearWentUp ? 1 : 0, Pilot.bGearCameDown ? 1 : 0, Pilot.TouchdownSink, *Where(St),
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
		static constexpr double LongEnough = 220.0; // m
		FString Tag;
		bool bFlying = false; // the ground is there and the pilot has begun
		float WaitSeconds = 0.0f, NextLook = 0.0f;
		int32 GoodLooks = 0;
		int32 NextShot = 0;
		double LastHeight = 0.0; // m, last measured height above the ground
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

	FAutoConsoleCommandWithWorldAndArgs GFlightTestCmd(TEXT("AV.Flight.FlightTest"),
		TEXT("AV.Flight.FlightTest [tag]: fly the boarded aircraft with no hands: take-off, gear up, banks, rudder, gear and flaps down, landing on the same strip. Screenshots, then PASS/FAIL."),
		FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
		{
			const UAVFlightSubsystem* S = World ? World->GetSubsystem<UAVFlightSubsystem>() : nullptr;
			AAVAircraft* A = S ? S->FindNearestAircraft() : nullptr;
			if (!A || !A->IsOccupied() || A->IsCrashed() || A->GetFlightMovement()->GetGroundDistance() > 5.0)
			{
				UE_LOG(LogAVFlight, Warning, TEXT("AV.Flight.FlightTest: needs a boarded aircraft standing on the ground (AV.Flight.Spawn, AV.Flight.Board)."));
				return;
			}
			GFlightTest.Start(A, Args.Num() > 0 ? Args[0] : FString());
		}));
} // namespace AVVehicleCheck
