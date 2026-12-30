// Copyright AetherVoxel. All rights reserved.
//
// AVVehicleCheck.cpp — looks at the vehicles and flies the aircraft with nobody at the keyboard.
//
//   AV.Vehicle.Shots [aircraft|saucer|rocket|booster] [tag]
//       A camera on the vehicle takes one screenshot from each of its fixed places: always the same
//       framing, whatever the vehicle's attitude, so two builds can be compared.
//       Saved/Screenshots/<platform>/AVVehicle_<vehicle>_<view>[_tag].png
//   AV.Vehicle.Solid
//       Sweeps the player's own capsule at every craft here from 16 sides at walking height. PASS if each
//       side stops it outside of what can be seen there: the camera may not end up under or inside the craft.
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
#include "Components/CapsuleComponent.h"
#include "Components/SpotLightComponent.h"
#include "Containers/Ticker.h"
#include "Contracts/AVPlanetSurface.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "Frames/AVFrameAnchorComponent.h"
#include "Frames/AVFrameSubsystem.h"
#include "GameFramework/Character.h"
#include "GameFramework/PlayerController.h"
#include "HAL/IConsoleManager.h"
#include "Pure/AVAircraftMesh.h"
#include "Pure/AVCheckPilot.h"
#include "Pure/AVFlightSpawnPlanner.h"
#include "Pure/AVSaucerHullMesh.h"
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
	 * of more than 0.45 m in 2.5 m (a channel's edge, a tree's trunk or crown, a rock) ends it, and so does water.
	 * OutEnd says what ended it, for the log.
	 *
	 * Terrain has collision only on its two finest levels. Around a standing aircraft those reach 242 m after a
	 * minute (Kanpeki), as every selection shares its chunks out over the whole view. Beyond LoadedMin the generator's surface
	 * therefore stands in where nothing is loaded, as it does for the wheels (AV.Flight.AnalyticGround) and for the
	 * spawn planner. OutLoaded: metres before the first point without collision.
	 */
	double ClearRunAhead(const AActor* Aircraft, const FVector& Start, const FVector& Heading, const FVector& Up, double Wanted, double LoadedMin,
		const TCHAR*& OutEnd, double& OutLoaded)
	{
		OutLoaded = Wanted;
		bool bAllLoaded = true, bLastLoaded = true;
		OutEnd = TEXT("nothing in the way");
		constexpr double StepM = 2.5, MaxRiseM = 0.45; // the planner allows 10 deg = 0.44 m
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
		const FVector HalfBox = FVector(0.5 * StepM, 5.5, 1.3) * AV::MetresToUU; // the airframe, from 0.7 m to 3.3 m up, tilted with the ground

		FVector Last;
		for (int32 K = 0; K * StepM <= Wanted; ++K)
		{
			const FVector Near = (K == 0 ? Start : Last + Heading * (StepM * AV::MetresToUU));
			FHitResult Hit;
			bool bOpen = false;
			if (!World->LineTraceSingleByObjectType(Hit, Near + Up * (4.0 * AV::MetresToUU), Near - Up * (8.0 * AV::MetresToUU), Objects, Params))
			{
				if (bAllLoaded)
				{
					OutLoaded = FMath::Max(0.0, (K - 1) * StepM);
					bAllLoaded = false;
				}
				if (!Surface || !Surface->HasSolidSurface() || OutLoaded < LoadedMin)
				{
					OutEnd = TEXT("no loaded ground");
					return FMath::Max(0.0, (K - 1) * StepM);
				}
				auto GroundAt = [&](const FVector& P, FAVSurfacePoint& Out)
				{
					const AV::DVec3 D = Frames->EngineToFrameLocal(P).Normalized();
					Out = Surface->QuerySurface(FVector3d(D.X, D.Y, D.Z), 0);
					return Frames->FrameLocalToEngine(D * (Surface->GetMeanRadius() + Out.Height));
				};
				FAVSurfacePoint Mid, Side;
				const FVector Point = GroundAt(Near, Mid);
				const FVector Right = FVector::CrossProduct(Up, Heading) * (5.0 * AV::MetresToUU);
				const double Rise = FMath::Abs(FVector::DotProduct(Point - Last, Up)) * AV::UUToMetres;
				double Lean = 0.0; // m over 5 m to either side
				for (const double Sign : {-1.0, 1.0})
				{
					Lean = FMath::Max(Lean, FMath::Abs(FVector::DotProduct(GroundAt(Near + Right * Sign, Side) - Point, Up)) * AV::UUToMetres);
				}
				// Loaded ground lies up to a few decimetres off the generator's: no step where one takes over from the other.
				OutEnd = Mid.bUnderwater ? TEXT("water") : (!bLastLoaded && Rise > MaxRiseM) ? TEXT("a step") : Lean > 1.6 ? TEXT("a slope") : OutEnd;
				if (Mid.bUnderwater || (!bLastLoaded && Rise > MaxRiseM) || Lean > 1.6) // 18 deg, as for loaded ground
				{
					return FMath::Max(0.0, (K - 1) * StepM);
				}
				Last = Point;
				bLastLoaded = false;
				continue;
			}
			const bool bSameGround = bLastLoaded;
			bLastLoaded = true;
			if (K > 0 && bSameGround && FMath::Abs(FVector::DotProduct(Hit.ImpactPoint - Last, Up)) > MaxRiseM * AV::MetresToUU)
			{
				OutEnd = TEXT("a step");
			}
			else if (FVector::DotProduct(Hit.ImpactNormal, Up) < 0.95)
			{
				OutEnd = TEXT("a slope");
			}
			else if (World->OverlapAnyTestByObjectType(Hit.ImpactPoint + Hit.ImpactNormal * (2.0 * AV::MetresToUU), FRotationMatrix::MakeFromZX(Hit.ImpactNormal, Heading).ToQuat(), Objects, FCollisionShape::MakeBox(HalfBox), Params))
			{
				OutEnd = TEXT("an obstacle");
			}
			else
			{
				bOpen = true;
			}
			if (!bOpen)
			{
				return FMath::Max(0.0, (K - 1) * StepM);
			}
			Last = Hit.ImpactPoint;
			if (Surface && K % 4 == 0)
			{
				const AV::DVec3 D = Frames->EngineToFrameLocal(Last).Normalized();
				if (Surface->QuerySurface(FVector3d(D.X, D.Y, D.Z), 0).bUnderwater)
				{
					OutEnd = TEXT("water");
					return FMath::Max(0.0, (K - 4) * StepM);
				}
			}
		}
		return Wanted;
	}

	/** Metres of ground with collision along a level heading, up to MaxM, to 10 m: what the wheels will find loaded. */
	double LoadedAhead(const AActor* Aircraft, const FVector& Heading, const FVector& Up, double Height, double MaxM)
	{
		FCollisionObjectQueryParams Objects;
		Objects.AddObjectTypesToQuery(ECC_WorldStatic);
		const FCollisionQueryParams Params(SCENE_QUERY_STAT(AVFlightTestLoaded), false, Aircraft);
		const FVector At = Aircraft->GetActorLocation();
		for (double M = 0.0; M < MaxM; M += 10.0)
		{
			const FVector P = At + Heading * (M * AV::MetresToUU);
			FHitResult Hit;
			if (!Aircraft->GetWorld()->LineTraceSingleByObjectType(Hit, P + Up * (30.0 * AV::MetresToUU), P - Up * ((Height + 60.0) * AV::MetresToUU), Objects, Params))
			{
				return M;
			}
		}
		return MaxM;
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
			StillAirRoll = 0.0;
			GoodLooks = 0;
			NextLook = 1.0f;
			NextShot = 0;
			DoneClock = 0.0f;
			TerrainSeconds = 0.0f;
			NextTrace = 0.0f;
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
		/** One direction from the standing aircraft. */
		struct FStrip
		{
			double Turn = 0.0; // deg from its heading, + = right
			double Run = 0.0;  // m of clear ground
			double Loaded = 0.0; // m of it with collision already; the rest is the generator's
			double Need = 0.0; // m the check needs in this wind
			double Tail = 0.0; // m/s of wind from behind
			const TCHAR* End = TEXT(""); // what ends the run
			bool IsLongEnough() const { return Run >= Need; }
		};

		static double TailWind(const UAVFlightMovementComponent& Move, const FVector& Heading)
		{
			return FVector::DotProduct(Move.GetEnvironment().Wind, Heading) * AV::UUToMetres;
		}

		/**
		 * The strip to use: straight ahead if that is long enough, because the spawn planner chose that heading for
		 * its take-off run (it waits for the terrain there: Kanpeki, PR 67, turned across a meadow into the trees
		 * most likely before the far end of the planned run had loaded); else the direction with the most ground in hand. Needs follow from the aircraft's
		 * still-air roll here and the wind (CheckPilot::StripLength).
		 */
		FStrip FindStrip(const AAVAircraft& A, const UAVFlightMovementComponent& Move) const
		{
			FStrip Best;
			const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(&A);
			if (!Frames)
			{
				return Best;
			}
			constexpr double PlantHalfWidth = 6.0; // m, to the plants' footprints; the planner keeps 10 m
			constexpr double LoadedMin = 100.0;    // m that must have collision before the roll starts
			constexpr float AheadPatience = 40.0f; // s for the ground straight ahead to load before another direction may do
			const UAVFlightSubsystem* Flight = A.GetWorld()->GetSubsystem<UAVFlightSubsystem>();
			const FVector At = A.GetActorLocation();
			const FVector Up = AV::ToFVector(Frames->EngineToFrameLocal(At).Normalized());
			const FVector Ahead = FVector::VectorPlaneProject(A.GetActorForwardVector(), Up).GetSafeNormal();
			for (int32 I = 0; I < 24; ++I)
			{
				FStrip S;
				S.Turn = ((I + 1) / 2) * (I % 2 == 0 ? 15.0 : -15.0); // 0, -15, 15, -30 ... 180
				const FVector Heading = Ahead.RotateAngleAxis(S.Turn, Up);
				S.Tail = TailWind(Move, Heading);
				S.Need = AV::Flight::CheckPilot::StripLength(StillAirRoll, Move.GetState().Air.StallSpeed, S.Tail);
				S.Run = ClearRunAhead(&A, At, Heading, Up, S.Need + 60.0, LoadedMin, S.End, S.Loaded);
				// Plants have collision only near the camera: ask the scatter for the ones farther down the strip.
				if (Flight && S.IsLongEnough())
				{
					const double Clear = Flight->ClearOfPlants(A, Heading, S.Run, PlantHalfWidth);
					S.End = Clear < S.Run ? TEXT("a plant") : S.End;
					S.Run = Clear;
				}
				if (I == 0 && (S.IsLongEnough() || WaitSeconds < AheadPatience))
				{
					return S; // too short may only mean that the terrain has not loaded yet: the caller looks again
				}
				if (I == 0 || S.Run - S.Need > Best.Run - Best.Need + 5.0)
				{
					Best = S;
				}
			}
			return Best;
		}

		/** Stand the aircraft along the strip. */
		static void Face(const AAVAircraft& A, UAVFlightMovementComponent& Move, double Turn)
		{
			const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(&A);
			if (!Frames || Turn == 0.0)
			{
				return;
			}
			const FVector At = A.GetActorLocation();
			const FVector Up = AV::ToFVector(Frames->EngineToFrameLocal(At).Normalized());
			const FVector Heading = FVector::VectorPlaneProject(A.GetActorForwardVector(), Up).GetSafeNormal().RotateAngleAxis(Turn, Up);
			const AV::DVec3 Position = Move.GetState().Position;
			const AV::DVec3 Forward = Frames->EngineToFrameLocal(At + Heading * AV::MetresToUU) - Frames->EngineToFrameLocal(At);
			Move.SetSimKinematics(Position, AV::DVec3(), AV::Flight::LevelOrientation(Position, Forward), AV::DVec3());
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
			if (Move.IsUsingAnalyticGround())
			{
				GoodLooks = 0;
				return false;
			}
			if (StillAirRoll <= 0.0)
			{
				// Not at the start: a parked aircraft has not sampled its air yet.
				const FAVEnvironmentSample& Env = Move.GetEnvironment();
				StillAirRoll = AV::Flight::Spawn::EstimateTakeoff(Move.GetPureSpec(), FMath::Max(Env.Gravity.Size() * AV::UUToMetres, 0.5), Env.AirDensity,
					Env.Temperature > 0.0 ? Env.Temperature : 288.15).GroundRoll;
				if (StillAirRoll <= 0.0)
				{
					return false; // no take-off in this air
				}
			}
			const FStrip Strip = FindStrip(A, Move);
			if (!Strip.IsLongEnough())
			{
				UE_LOG(LogAVFlight, Log, TEXT("AV.Flight.FlightTest: after %.0f s %.0f m clear of %.0f m needed, %.0f deg from the nose, then %s. %.0f m have collision."),
					WaitSeconds, Strip.Run, Strip.Need, Strip.Turn, Strip.End, Strip.Loaded);
			}
			GoodLooks = Strip.IsLongEnough() ? GoodLooks + 1 : 0;
			if (GoodLooks < 3)
			{
				return false;
			}
			UE_LOG(LogAVFlight, Log, TEXT("AV.Flight.FlightTest: waited %.1f s for the ground. Strip: %.0f m clear, %.0f m needed (still-air roll %.0f m, tail wind %.1f m/s), %.0f m have collision, %s."),
				WaitSeconds, Strip.Run, Strip.Need, StillAirRoll, Strip.Tail, Strip.Loaded,
				Strip.Turn == 0.0 ? TEXT("straight ahead") : *FString::Printf(TEXT("turned %.0f deg, straight ahead is too short"), Strip.Turn));
			// The height from before the turn: turning clears the measured one, and the pilot must not think it is flying.
			LastHeight = Move.GetGroundDistance() < 1.0e8 ? Move.GetGroundDistance() : LastHeight;
			Face(A, Move, Strip.Turn);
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
					if (StillAirRoll <= 0.0)
					{
						UE_LOG(LogAVFlight, Warning, TEXT("AV.Flight.FlightTest: FAIL, not flown: no loaded ground, or this aircraft cannot take off in this air."));
						return Finish();
					}
					const FStrip Strip = FindStrip(*A, *Move);
					UE_LOG(LogAVFlight, Warning, TEXT("AV.Flight.FlightTest: FAIL, not flown: no strip is long enough here. The best has %.0f m clear of the %.0f m needed, %.0f deg from the aircraft's heading (tail wind %.1f m/s, %s ground)."),
						Strip.Run, Strip.Need, Strip.Turn, Strip.Tail, Move->IsUsingAnalyticGround() ? TEXT("analytic") : TEXT("terrain"));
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
				const FVector Strip = AV::ToFVector(Pilot.StartForward); // engine and frame-local axes coincide
				Pilot.Placement(St, Position, Velocity, Orientation, TailWind(*Move, Strip));
				Move->SetSimKinematics(Position, Velocity, Orientation, AV::DVec3());
				// Teleported over a kilometre: hold it there until the terrain under it has its collision again.
				TerrainSeconds = bTerrain ? TerrainSeconds + Dt : (bMeasured ? 0.0f : TerrainSeconds);
				if (TerrainSeconds > 2.0f || Pilot.Time > 30.0)
				{
					UE_LOG(LogAVFlight, Log, TEXT("AV.Flight.FlightTest: held %.1f s over the strip, terrain %s."), Pilot.Time, TerrainSeconds > 2.0f ? TEXT("ready") : TEXT("NOT ready"));
					Pilot.Placed();
				}
			}
			// The whole way to the climb once a second: enough to say why a take-off failed, and whether the terrain
			// becomes solid faster than the aircraft comes to it.
			NextTrace -= Dt;
			if (NextTrace <= 0.0f && (Pilot.Phase == CheckPhase::Roll || Pilot.Phase == CheckPhase::Climb || Pilot.Phase == CheckPhase::Land))
			{
				NextTrace = 1.0f;
				const FVector Up = AV::ToFVector(St.Position.Normalized());
				const FVector Heading = FVector::VectorPlaneProject(A->GetActorForwardVector(), Up).GetSafeNormal();
				UE_LOG(LogAVFlight, Log, TEXT("AV.Flight.FlightTest: %.1f s, phase %d, %s, %.1f m/s, %.1f m up, %d wheels down, bank %.0f deg, %s ground below, collision for %.0f m ahead."),
					Pilot.Total, static_cast<int32>(Pilot.Phase), *Where(St), St.Velocity.Length(), LastHeight, St.WheelsOnGround,
					FMath::RadiansToDegrees(AV::Flight::CheckPilot::Bank(St)), Move->IsUsingAnalyticGround() ? TEXT("generator") : TEXT("loaded"),
					LoadedAhead(A, Heading, Up, LastHeight, 600.0));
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
		double StillAirRoll = 0.0; // m, this aircraft's take-off roll here without wind
		FString Tag;
		bool bFlying = false; // the ground is there and the pilot has begun
		float WaitSeconds = 0.0f, NextLook = 0.0f;
		int32 GoodLooks = 0;
		int32 NextShot = 0;
		double LastHeight = 0.0; // m, last measured height above the ground
		float NextTrace = 0.0f;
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

	/** What can be seen of a craft at walking height, and how it stands. Metres. */
	struct FSolidCase
	{
		const TCHAR* Kind = TEXT("");
		double From = 12.0;         // where the walk at it starts, from its middle
		double Room = 0.0;          // the eye has to stay this far outside
		double Outline = 0.0;       // round craft: radius of the outermost part
		std::vector<AV::DVec3> Points; // others: vertices, craft axes
		double Standing = 0.0;      // its middle above the ground, for when that is not loaded
	};

	/** The aircraft's fixed parts; the ones that turn on hinges lie within them or just behind. */
	FSolidCase AircraftCase(const AV::Flight::AircraftSpec& Spec)
	{
		FSolidCase C;
		C.Kind = TEXT("aircraft");
		C.From = 9.0;
		C.Standing = AV::Flight::RestingHeight(Spec, 9.81);
		const AV::Flight::Mesh::AircraftMeshSet M = AV::Flight::Mesh::BuildAircraftMeshes(Spec);
		for (const auto* S : {&M.Airframe, &M.Details})
		{
			for (const auto& V : S->Vertices)
			{
				C.Points.push_back(AV::DVec3{V.Px, V.Py, V.Pz});
			}
		}
		return C;
	}

	/** True if the player's capsule, sent at this craft from all sides, is stopped before the camera is under or in it. */
	bool CheckSolid(UWorld* World, const ACharacter* Player, AActor* Craft, const FSolidCase& Case)
	{
		const TCHAR* Kind = Case.Kind;
		const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(World);
		const UCapsuleComponent* Capsule = Player->GetCapsuleComponent();
		const FVector Middle = Craft->GetActorLocation();
		const FVector Up = Frames ? AV::ToFVector(Frames->EngineToFrameLocal(Middle).Normalized()) : FVector::UpVector;
		const FVector E1 = FVector::VectorPlaneProject(FMath::Abs(Up.Z) < 0.9 ? FVector::UpVector : FVector::ForwardVector, Up).GetSafeNormal();
		const FVector E2 = FVector::CrossProduct(Up, E1);
		const FCollisionShape Shape = Capsule->GetCollisionShape();
		const FQuat Upright = FQuat::FindBetweenNormals(FVector::UpVector, Up);
		const double Out = Case.From * AV::MetresToUU;

		// Where a walker's feet are.
		FCollisionObjectQueryParams Ground;
		Ground.AddObjectTypesToQuery(ECC_WorldStatic);
		Ground.AddObjectTypesToQuery(ECC_WorldDynamic);
		FCollisionQueryParams Down(SCENE_QUERY_STAT(AVVehicleSolidGround), false, Player);
		Down.AddIgnoredActor(Craft);
		FHitResult Floor;
		const bool bGround = World->LineTraceSingleByObjectType(Floor, Middle, Middle - Up * (80.0 * AV::MetresToUU), Ground, Down);
		if (!bGround && Case.Standing <= 0.0)
		{
			UE_LOG(LogAVFlight, Warning, TEXT("AV.Vehicle.Solid: %s %s stands on nothing, not checked."), Kind, *Craft->GetName());
			return false;
		}
		const FVector Feet = bGround ? FVector(Floor.ImpactPoint) : Middle - Up * (Case.Standing * AV::MetresToUU);
		const FVector Centre = Feet + Up * (Capsule->GetScaledCapsuleHalfHeight() + 10.0);

		std::vector<FVector> Seen; // points at walking height, from the middle of the craft
		for (const AV::DVec3& P : Case.Points)
		{
			const FVector At = Craft->GetActorTransform().TransformPosition(FVector(P.X, P.Y, P.Z) * AV::MetresToUU) - Feet;
			const double Height = FVector::DotProduct(At, Up);
			if (Height > 5.0 && Height < 190.0)
			{
				Seen.push_back(At - Up * Height);
			}
		}

		int32 Stopped = 0, Inside = 0;
		double Closest = 1.0e9; // of the eye to what can be seen
		double Nearest = 1.0e9, Farthest = 0.0;
		TSet<FString> By;
		for (int32 K = 0; K < 16; ++K)
		{
			const double A = UE_DOUBLE_TWO_PI * K / 16.0;
			const FVector Side = E1 * FMath::Cos(A) + E2 * FMath::Sin(A);
			const FVector From = Centre + Side * Out;
			double Outline = Case.Outline;
			for (const FVector& P : Seen)
			{
				const double Along = FVector::DotProduct(P, Side);
				if (Along > 0.0 && (P - Side * Along).SizeSquared() < FMath::Square(Capsule->GetScaledCapsuleRadius()))
				{
					Outline = FMath::Max(Outline, Along * AV::UUToMetres);
				}
			}
			FCollisionQueryParams Params(SCENE_QUERY_STAT(AVVehicleSolid), false, Player);
			for (int32 Try = 0; Try < 32; ++Try) // whatever stands in between is looked past
			{
				FHitResult Hit;
				if (!World->SweepSingleByChannel(Hit, From, Centre, Upright, Capsule->GetCollisionObjectType(), Shape, Params, FCollisionResponseParams(Capsule->GetCollisionResponseToChannels())))
				{
					break;
				}
				if (Hit.GetActor() == Craft)
				{
					const double D = FVector::Dist(Hit.Location, Centre) * AV::UUToMetres;
					Nearest = FMath::Min(Nearest, D);
					Farthest = FMath::Max(Farthest, D);
					By.Add(GetNameSafe(Hit.GetComponent()));
					++Stopped;
					Closest = FMath::Min(Closest, D - Outline);
					Inside += D < Outline + Case.Room ? 1 : 0;
					break;
				}
				if (Hit.GetComponent())
				{
					Params.AddIgnoredComponent(Hit.GetComponent());
				}
			}
		}
		const UPrimitiveComponent* Root = Cast<UPrimitiveComponent>(Craft->GetRootComponent());
		const FBodyInstance* Body = Root ? Root->GetBodyInstance() : nullptr;
		UE_LOG(LogAVFlight, Log, TEXT("AV.Vehicle.Solid: %s %s %s: stopped from %d of 16 sides, %.1f to %.1f m from its middle, by %s; eye at least %.2f m outside its outline (needs %.1f, %d sides too close)%s; root body %s, collision %s."),
			Stopped == 16 && Inside == 0 ? TEXT("PASS") : TEXT("FAIL"), Kind, *Craft->GetName(), Stopped, Stopped ? Nearest : 0.0, Farthest, *FString::Join(By, TEXT(", ")),
			Stopped ? Closest : 0.0, Case.Room, Inside, bGround ? TEXT("") : TEXT("; ground not loaded, level from its legs"),
			Body && Body->IsValidBodyInstance() ? TEXT("exists") : TEXT("MISSING"), Craft->GetActorEnableCollision() ? TEXT("on") : TEXT("OFF"));
		return Stopped == 16 && Inside == 0;
	}

	FAutoConsoleCommandWithWorld GSolidCmd(TEXT("AV.Vehicle.Solid"),
		TEXT("Sweep the player's capsule at every parked aircraft, saucer and rocket from 16 sides at walking height: PASS if it is stopped outside of what can be seen there."),
		FConsoleCommandWithWorldDelegate::CreateLambda([](UWorld* World)
		{
			const APlayerController* PC = World ? World->GetFirstPlayerController() : nullptr;
			const ACharacter* Player = PC ? Cast<ACharacter>(PC->GetPawn()) : nullptr;
			if (!Player)
			{
				UE_LOG(LogAVFlight, Warning, TEXT("AV.Vehicle.Solid: needs the player on foot."));
				return;
			}
			for (TActorIterator<AAVSaucer> It(World); It; ++It)
			{
				if (!(It->GetFrameAnchor() && It->GetFrameAnchor()->IsAway())) 
				{
					FSolidCase C;
					C.Kind = TEXT("saucer");
					C.Room = 0.5;
					C.Outline = AV::Saucer::HullMesh::Dimensions().RimRadius;
					C.Standing = AV::Saucer::RestingHeight(AV::Saucer::MakeGasGiantSaucerSpec(), 9.81);
					CheckSolid(World, Player, *It, C);
				}
			}
			for (TActorIterator<AAVRocket> It(World); It; ++It)
			{
				if (!It->GetRocketMovement()->IsAway()) 
				{
					const AV::Rocket::RocketSpec& Spec = It->GetRocketMovement()->GetPureSpec();
					const int32 First = It->GetRocketMovement()->GetState().FirstStage;
					FSolidCase C;
					C.Kind = TEXT("rocket");
					C.From = 15.0;
					C.Room = 0.5;
					C.Outline = AV::Rocket::FootOutline(Spec, First);
					C.Standing = -AV::Rocket::FootX(Spec, First);
					CheckSolid(World, Player, *It, C);
				}
			}
			for (TActorIterator<AAVAircraft> It(World); It; ++It)
			{
				if (!(It->GetFrameAnchor() && It->GetFrameAnchor()->IsAway())) { CheckSolid(World, Player, *It, AircraftCase(It->GetFlightMovement()->GetPureSpec())); }
			}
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
