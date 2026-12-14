// Copyright AetherVoxel. All rights reserved.

#include "AVRocketMovementComponent.h"
#include "AVFlightModule.h"
#include "AVFlightStats.h"
#include "AVCoreConversions.h"
#include "Contracts/AVEnvironmentQuery.h"
#include "Contracts/AVPlanetSurface.h"
#include "Events/AVCoreEvents.h"
#include "Frames/AVFrameSubsystem.h"
#include "Services/AVServiceRegistry.h"
#include "Time/AVUniversalClockSubsystem.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "HAL/IConsoleManager.h"

static TAutoConsoleVariable<int32> CVarRocketPseudoForces(
	TEXT("AV.Rocket.PseudoForces"), 1,
	TEXT("1 = include Coriolis and centrifugal terms of the body's rotating frame (default; orbits need them)."));

// Long names on purpose: AVFlight is a unity build (see AVSaucerMovementComponent.cpp).
namespace AVRocketMovementLocal
{
	/** Leg, fin-foot and hull rays as scene traces, with the analytic surface as a safety net. */
	struct FRocketSceneGround final : AV::Flight::IGroundQuery
	{
		const UWorld* World = nullptr;
		const UAVFrameSubsystem* Frames = nullptr;
		FCollisionQueryParams Params;
		FCollisionObjectQueryParams Objects;
		bool bScene = true;
		bool bAnalytic = false;
		double AnalyticRadius = 0.0;

		virtual bool Raycast(const AV::DVec3& Start, const AV::DVec3& Dir, double Length, AV::Flight::GroundHit& Out) const override
		{
			if (bScene)
			{
				const FVector From = Frames->FrameLocalToEngine(Start);
				const FVector To = From + AV::ToFVector(Dir) * (Length * AV::MetresToUU);
				FHitResult Hit;
				if (World->LineTraceSingleByObjectType(Hit, From, To, Objects, Params))
				{
					Out.Distance = Hit.bStartPenetrating ? 0.0 : Hit.Distance * AV::UUToMetres;
					Out.Normal = AV::ToDVec(Hit.ImpactNormal.GetSafeNormal());
					return true;
				}
			}
			return bAnalytic && AV::Flight::SphereGround(AnalyticRadius).Raycast(Start, Dir, Length, Out);
		}
	};

	FCollisionObjectQueryParams RocketGroundObjects()
	{
		FCollisionObjectQueryParams P;
		P.AddObjectTypesToQuery(ECC_WorldStatic);
		P.AddObjectTypesToQuery(ECC_WorldDynamic);
		return P;
	}

	constexpr double RocketGroundProbeLength = 600.0; // m
	constexpr double RocketUnknownGround = 1.0e9;
	constexpr double RocketContactRange = 80.0;      // m: closer than this, contacts are traced in the scene
	constexpr double RocketAnalyticRange = 5000.0;   // m: closer than this, the analytic sphere backs them up

	AV::DVec3 RocketAxis(const AV::DQuat& Q) { return Q.Rotate(AV::DVec3{1.0, 0.0, 0.0}); }
}

using namespace AVRocketMovementLocal;

UAVRocketMovementComponent::UAVRocketMovementComponent()
{
	PrimaryComponentTick.bCanEverTick = true;
	PrimaryComponentTick.TickGroup = TG_PrePhysics;
	bUpdateOnlyIfRendered = false;
	bAutoUpdateTickRegistration = false;
	bConstrainToPlane = false;
	Spec = AV::Rocket::MakeKestrelSpec();
	AV::Rocket::ResetVehicle(Spec, Sim);
	PrevSim = Sim;
}

void UAVRocketMovementComponent::BeginPlay()
{
	Super::BeginPlay();
	ResetFromActor(false);
	bInitialised = true;

	if (UAVUniversalClockSubsystem* Clock = UAVUniversalClockSubsystem::Get(this))
	{
		StepHandle = Clock->OnFixedStep.AddUObject(this, &UAVRocketMovementComponent::OnFixedStep);
	}
	if (UAVEventBus* Bus = UAVEventBus::Get(this))
	{
		TWeakObjectPtr<UAVRocketMovementComponent> WeakThis(this);
		HandoffHandle = Bus->Subscribe<FAVFrameHandoffEvent>([WeakThis](const FAVFrameHandoffEvent&)
		{
			UAVRocketMovementComponent* Self = WeakThis.Get();
			if (!Self)
			{
				return;
			}
			Self->ResetFromActor(true);
			// Dropped stages restart from where they are drawn, in the new frame.
			const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(Self);
			for (FAVRocketDebrisSim& D : Self->Debris)
			{
				if (const AActor* A = D.Actor.Get())
				{
					if (Frames)
					{
						D.Now.Orientation = AV::ToDQuat(A->GetActorQuat()).Normalized();
						D.Now.Position = Frames->EngineToFrameLocal(A->GetActorLocation()) + RocketAxis(D.Now.Orientation) * D.Now.CmX;
						D.Prev = D.Now;
					}
				}
			}
		});
	}
}

void UAVRocketMovementComponent::EndPlay(const EEndPlayReason::Type Reason)
{
	if (UAVUniversalClockSubsystem* Clock = UAVUniversalClockSubsystem::Get(this))
	{
		Clock->OnFixedStep.Remove(StepHandle);
	}
	if (UAVEventBus* Bus = UAVEventBus::Get(this))
	{
		Bus->Unsubscribe(HandoffHandle);
	}
	Super::EndPlay(Reason);
}

void UAVRocketMovementComponent::ResetFromActor(bool bKeepAngularVelocity)
{
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const AActor* Owner = GetOwner();
	if (!Frames || !Owner)
	{
		return;
	}
	Sim.Position = Frames->EngineToFrameLocal(Owner->GetActorLocation());
	Sim.Orientation = AV::ToDQuat(Owner->GetActorQuat()).Normalized();
	if (Sim.Phase != AV::Rocket::RocketPhase::Clamped && Sim.Phase != AV::Rocket::RocketPhase::Parked)
	{
		Sim.Velocity = AV::ToMetres(Velocity);
	}
	if (!bKeepAngularVelocity)
	{
		Sim.AngularVelocity = {};
	}
	Sim.Gd.bHoldValid = false; // attitude hold re-captures in the new frame
	PrevSim = Sim;
	RenderPosition = Sim.Position;
	RenderOrientation = Sim.Orientation;
	RestSeconds = 0.0f;
}

void UAVRocketMovementComponent::SetPiloted(bool bInPiloted)
{
	bPiloted = bInPiloted;
	if (bPiloted)
	{
		Unpark();
	}
}

void UAVRocketMovementComponent::Unpark()
{
	if (Sim.Phase == AV::Rocket::RocketPhase::Parked)
	{
		Sim.Phase = AV::Rocket::RocketPhase::Grounded;
		PrevSim.Phase = Sim.Phase;
	}
	RestSeconds = 0.0f;
}

void UAVRocketMovementComponent::SetSimKinematics(const AV::DVec3& Position, const AV::DVec3& InVelocity, const AV::DQuat& Orientation,
	const AV::DVec3& AngularVelocity)
{
	Sim.Position = Position;
	Sim.Velocity = InVelocity;
	Sim.Orientation = Orientation.Normalized();
	Sim.AngularVelocity = AngularVelocity;
	if (Sim.Phase != AV::Rocket::RocketPhase::Destroyed)
	{
		Sim.Phase = AV::Rocket::RocketPhase::Flying;
	}
	for (AV::Flight::ContactState& C : Sim.Contacts)
	{
		C = AV::Flight::ContactState();
	}
	Sim.LegsOnGround = 0;
	Sim.bHullContact = false;
	Sim.Gd.bHoldValid = false;
	PrevSim = Sim;
	RestSeconds = 0.0f;
	RenderPosition = Sim.Position;
	RenderOrientation = Sim.Orientation;
	Velocity = AV::ToUU(Sim.Velocity);
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	if (Frames && UpdatedComponent)
	{
		UpdatedComponent->SetWorldLocationAndRotation(Frames->FrameLocalToEngine(Sim.Position), AV::ToFQuat(Sim.Orientation),
			false, nullptr, ETeleportType::TeleportPhysics);
		UpdateComponentVelocity();
	}
	GroundDistance = RocketUnknownGround;
}

void UAVRocketMovementComponent::PlaceOnGround(const AV::DVec3& GroundPoint, const AV::DVec3& DorsalHint, bool bFullStack)
{
	const AV::DVec3 Up = GroundPoint.Normalized();
	const int32 First = bFullStack ? 0 : Spec.ShipIndex();
	double G = Environment.Gravity.Size() * AV::UUToMetres;
	if (G < 0.05)
	{
		const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
		const AV::BodyEnvironmentModel* Model = Frames ? Frames->GetActiveEnvironmentModel() : nullptr;
		G = Model ? Model->SurfaceGravity : 9.81;
	}
	Sim.Position = GroundPoint + Up * (AV::Rocket::StandingHeight(Spec, First, G > 0.05 ? G : 9.81) + 0.02);
	Sim.Orientation = AV::Rocket::UprightOrientation(Sim.Position, DorsalHint);
	AV::Rocket::ResetVehicle(Spec, Sim);
	if (!bFullStack)
	{
		for (int32 I = 0; I < First; ++I)
		{
			Sim.Propellant[I] = 0.0;
		}
		Sim.FirstStage = First;
		Sim.Phase = AV::Rocket::RocketPhase::Grounded;
	}
	Controls.bEngineOn = false;
	Controls.Throttle = 0.0;
	Controls.Guidance = AV::Rocket::RocketGuidance::Hold;
	PrevSim = Sim;
	RenderPosition = Sim.Position;
	RenderOrientation = Sim.Orientation;
	Velocity = FVector::ZeroVector;
	RestSeconds = 0.0f;
	SeenSeparations = Sim.Separations;
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	if (Frames && UpdatedComponent)
	{
		UpdatedComponent->SetWorldLocationAndRotation(Frames->FrameLocalToEngine(Sim.Position), AV::ToFQuat(Sim.Orientation),
			false, nullptr, ETeleportType::TeleportPhysics);
		UpdateComponentVelocity();
	}
	GroundDistance = 0.0;
}

void UAVRocketMovementComponent::ResetOnGround(bool bFullStack)
{
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const AV::DVec3 Up = Sim.Position.Normalized();
	const AV::DVec3 Foot = Sim.Position + RocketAxis(Sim.Orientation) * AV::Rocket::FootX(Spec, Sim.FirstStage);
	AV::DVec3 Ground = Foot;
	if (GroundDistance < RocketUnknownGround)
	{
		Ground = Foot - Up * GroundDistance;
	}
	else if (Frames)
	{
		const double R = AnalyticSurfaceRadius(*Frames, Up);
		Ground = R > 0.0 ? Up * R : Foot;
	}
	const AV::DVec3 Dorsal = Sim.Orientation.Rotate(AV::DVec3{0.0, 0.0, 1.0});
	PlaceOnGround(Ground, Dorsal, bFullStack);
}

double UAVRocketMovementComponent::AnalyticSurfaceRadius(const UAVFrameSubsystem& Frames, const AV::DVec3& Dir) const
{
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	if (const IAVPlanetSurface* Surface = Registry ? Registry->Get<IAVPlanetSurface>(Frames.GetActiveFrameId()) : nullptr)
	{
		if (Surface->HasSolidSurface())
		{
			const AV::DVec3 D = Dir.Normalized();
			return Surface->GetMeanRadius() + Surface->QuerySurface(FVector3d(D.X, D.Y, D.Z), 0).Height;
		}
		return 0.0;
	}
	if (const AV::BodyEnvironmentModel* Model = Frames.GetActiveEnvironmentModel())
	{
		return Model->bDeepAtmosphere ? 0.0 : Model->Radius; // WS0 stub sphere; a gas giant has no floor
	}
	return 0.0;
}

void UAVRocketMovementComponent::CollectIgnoredActors(TArray<AActor*>& Out) const
{
	Out.Reset();
	if (AActor* Owner = GetOwner())
	{
		Out.Add(Owner);
		Owner->GetAttachedActors(Out, false, true); // the seated pilot
	}
	for (const FAVRocketDebrisSim& D : Debris)
	{
		if (AActor* A = D.Actor.Get())
		{
			Out.Add(A);
		}
	}
}

void UAVRocketMovementComponent::SampleEnvironment(const AV::DVec3& At, AV::Rocket::RocketEnvironment& Out, bool bMain)
{
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	const IAVEnvironmentQuery* Query = Registry ? Registry->Get<IAVEnvironmentQuery>() : nullptr;
	const FAVEnvironmentSample Sample = (Query && Frames) ? Query->QueryEnvironment(Frames->FrameLocalToEngine(At)) : FAVEnvironmentSample();
	if (bMain)
	{
		Environment = Sample;
	}
	Out.Gravity = AV::ToMetres(Sample.Gravity);
	Out.Wind = AV::ToMetres(Sample.Wind);
	Out.Density = Sample.AirDensity;
	Out.Pressure = Sample.Pressure;
	Out.Temperature = Sample.AirDensity > 0.0 ? Sample.Temperature : 0.0;
	if (Out.Pressure <= 0.0 && Out.Density > 0.0 && Out.Temperature > 0.0)
	{
		Out.Pressure = Out.Density * 287.05 * Out.Temperature; // a provider without pressure: ideal gas, air
	}
	Out.FrameSpin = {};
	Out.BodyRadius = 500000.0;
	Out.Mu = 0.0;
	Out.bAtmosphere = true;
	if (Frames)
	{
		if (CVarRocketPseudoForces.GetValueOnGameThread() != 0)
		{
			const AV::FrameState& F = Frames->GetActiveFrameState();
			Out.FrameSpin = F.Orientation.Unrotate(F.AngularVelocity);
		}
		if (const AV::BodyEnvironmentModel* Model = Frames->GetActiveEnvironmentModel())
		{
			Out.BodyRadius = Model->Radius;
			Out.Mu = Model->SurfaceGravity * Model->Radius * Model->Radius;
			Out.bAtmosphere = Model->SeaLevelDensity > 0.0;
		}
		const IAVPlanetSurface* Surface = Registry ? Registry->Get<IAVPlanetSurface>(Frames->GetActiveFrameId()) : nullptr;
		if (Surface && Surface->HasSolidSurface())
		{
			// Altitudes and orbits are measured from the mean radius the terrain is built on.
			const double Mean = Surface->GetMeanRadius();
			// (μ stays the body's: it does not depend on which radius altitudes are counted from.)
			if (Mean > 1000.0)
			{
				Out.BodyRadius = Mean;
			}
		}
	}
	Out.GroundDistance = RocketUnknownGround;
}

void UAVRocketMovementComponent::UpdateGroundProbe(const UAVFrameSubsystem& Frames, const AV::DVec3& Foot, const AV::DVec3& Down)
{
	const FVector From = Frames.FrameLocalToEngine(Foot);
	const FVector To = From + AV::ToFVector(Down) * (RocketGroundProbeLength * AV::MetresToUU);
	FCollisionQueryParams Params(SCENE_QUERY_STAT(AVRocketGroundProbe), false);
	TArray<AActor*> Ignored;
	CollectIgnoredActors(Ignored);
	Params.AddIgnoredActors(Ignored);
	FHitResult Hit;
	if (GetWorld()->LineTraceSingleByObjectType(Hit, From, To, RocketGroundObjects(), Params))
	{
		GroundDistance = Hit.bStartPenetrating ? 0.0 : Hit.Distance * AV::UUToMetres;
		bAnalyticGround = false;
		return;
	}
	const double Radius = AnalyticSurfaceRadius(Frames, Foot);
	if (Radius > 0.0)
	{
		AnalyticGroundRadius = Radius;
		GroundDistance = FMath::Max(0.0, Foot.Length() - Radius);
		bAnalyticGround = GroundDistance < RocketAnalyticRange;
	}
	else
	{
		GroundDistance = RocketUnknownGround;
		bAnalyticGround = false;
	}
}

void UAVRocketMovementComponent::OnFixedStep(double UniversalTime, double StepSeconds)
{
	AV_SCOPE_CYCLE(STAT_AV_RocketStep, AetherVoxel_RocketStep);

	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	if (!Frames || !bInitialised)
	{
		return;
	}
	PrevSim = Sim;

	StepDebris(*Frames, StepSeconds);

	if (ExternalControl == EAVExternalControl::Rails)
	{
		Velocity = AV::ToUU(Sim.Velocity);
		OnStepped.Broadcast(StepSeconds);
		return;
	}

	// On the pad with nobody aboard and nothing lit: the clamps hold it, nothing to integrate.
	if (Sim.Phase == AV::Rocket::RocketPhase::Clamped && !bPiloted && !Controls.bEngineOn && !Sim.bEngineRunning
		&& Controls.Guidance != AV::Rocket::RocketGuidance::Ascent)
	{
		Velocity = FVector::ZeroVector;
		OnStepped.Broadcast(StepSeconds);
		return;
	}

	const AV::Rocket::MassProperties MP = AV::Rocket::ComputeMass(Spec, Sim);
	const AV::DVec3 Axis = RocketAxis(Sim.Orientation);
	AV::Rocket::RocketEnvironment Env;
	SampleEnvironment(Sim.Position + Axis * MP.CmX, Env, true);

	if (ExternalControl == EAVExternalControl::Cruise)
	{
		// Attitude only: the cruise drive owns translation; the engines stay quiet.
		const AV::DVec3 KeepPosition = Sim.Position;
		const AV::DVec3 KeepVelocity = Sim.Velocity;
		AV::Rocket::RocketEnvironment Space = Env;
		Space.Gravity = {};
		Space.Wind = {};
		Space.FrameSpin = {};
		Space.Density = Space.Pressure = Space.Temperature = 0.0;
		AV::Rocket::RocketControls Quiet = Controls;
		Quiet.Throttle = 0.0;
		Quiet.bEngineOn = false;
		if (Quiet.Guidance == AV::Rocket::RocketGuidance::Ascent || Quiet.Guidance == AV::Rocket::RocketGuidance::Land)
		{
			Quiet.Guidance = AV::Rocket::RocketGuidance::Hold;
		}
		AV::Rocket::Step(Spec, Quiet, Space, nullptr, StepSeconds, Sim, &LastDiag);
		Sim.Position = KeepPosition;
		Sim.Velocity = KeepVelocity;
		LastEnv = Env;
		Velocity = AV::ToUU(Sim.Velocity);
		OnStepped.Broadcast(StepSeconds);
		return;
	}

	// Radar: the lowest foot, straight down.
	AV::DVec3 Down = Env.Gravity.Normalized();
	if (Down.LengthSquared() < 0.5)
	{
		Down = -Sim.Position.Normalized();
	}
	const AV::DVec3 Foot = Sim.Position + Axis * AV::Rocket::FootX(Spec, Sim.FirstStage);
	UpdateGroundProbe(*Frames, Foot, Down);
	Env.GroundDistance = GroundDistance;
	LastEnv = Env;

	FRocketSceneGround Ground;
	Ground.World = GetWorld();
	Ground.Frames = Frames;
	Ground.Params = FCollisionQueryParams(SCENE_QUERY_STAT(AVRocketContact), false);
	TArray<AActor*> Ignored;
	CollectIgnoredActors(Ignored);
	Ground.Params.AddIgnoredActors(Ignored);
	Ground.Objects = RocketGroundObjects();
	Ground.bScene = GroundDistance < RocketContactRange;
	Ground.bAnalytic = AnalyticGroundRadius > 0.0 && GroundDistance < RocketAnalyticRange;
	Ground.AnalyticRadius = AnalyticGroundRadius;
	const bool bNearGround = Ground.bScene || Ground.bAnalytic;

	AV::Rocket::Step(Spec, Controls, Env, bNearGround ? &Ground : nullptr, StepSeconds, Sim, &LastDiag);

	// Fast and low: sweep the centre of mass so terrain cannot pass between two steps.
	const double Speed = Sim.Velocity.Length();
	if (Sim.Phase != AV::Rocket::RocketPhase::Destroyed && Speed > SweepMinSpeed && Ground.bScene)
	{
		const AV::Rocket::MassProperties After = AV::Rocket::ComputeMass(Spec, Sim);
		const FVector From = Frames->FrameLocalToEngine(PrevSim.Position + RocketAxis(PrevSim.Orientation) * MP.CmX);
		const FVector To = Frames->FrameLocalToEngine(Sim.Position + RocketAxis(Sim.Orientation) * After.CmX);
		FHitResult Hit;
		if (GetWorld()->SweepSingleByObjectType(Hit, From, To, FQuat::Identity, RocketGroundObjects(),
			FCollisionShape::MakeSphere(SweepRadius * AV::MetresToUU), Ground.Params) && !Hit.bStartPenetrating)
		{
			UE_LOG(LogAVFlight, Log, TEXT("%s hit %s at %.1f m/s"), *GetOwner()->GetName(), *GetNameSafe(Hit.GetActor()), Speed);
			Sim.Position = Frames->EngineToFrameLocal(Hit.Location) - RocketAxis(Sim.Orientation) * After.CmX;
			Sim.Phase = AV::Rocket::RocketPhase::Destroyed;
			Sim.Failure = AV::Rocket::RocketFailure::Impact;
			Sim.Integrity = 0.0;
			Sim.Velocity = {};
			Sim.AngularVelocity = {};
			Sim.bEngineRunning = false;
			Sim.ThrottleActual = 0.0;
		}
	}

	// A stage dropped this step: hand it to the pawn for an actor, then simulate it here.
	if (Sim.Separations != SeenSeparations)
	{
		SeenSeparations = Sim.Separations;
		FAVRocketDebrisSim D;
		D.Now = Sim.LastDebris;
		D.Prev = D.Now;
		if (OnStageSeparated.IsBound())
		{
			D.Actor = OnStageSeparated.Execute(D.Now);
		}
		UE_LOG(LogAVFlight, Log, TEXT("%s: stage %d separated at %.0f m, %.0f m/s"), *GetOwner()->GetName(), D.Now.Stage,
			Sim.Air.AltitudeMean, Sim.Velocity.Length());
		Debris.Add(D);
		while (Debris.Num() > FMath::Max(1, MaxDebris))
		{
			if (AActor* Old = Debris[0].Actor.Get())
			{
				Old->Destroy();
			}
			Debris.RemoveAt(0);
		}
	}

	// Park when nobody is aboard and it stands still on its legs.
	if (!bPiloted && Sim.Phase == AV::Rocket::RocketPhase::Grounded && AV::Rocket::IsAtRest(Sim))
	{
		RestSeconds += static_cast<float>(StepSeconds);
		if (RestSeconds >= ParkAfterSeconds)
		{
			Sim.Phase = AV::Rocket::RocketPhase::Parked;
			Sim.Velocity = {};
			Sim.AngularVelocity = {};
		}
	}
	else
	{
		RestSeconds = 0.0f;
	}

	Velocity = AV::ToUU(Sim.Velocity);
	OnStepped.Broadcast(StepSeconds);
}

void UAVRocketMovementComponent::StepDebris(const UAVFrameSubsystem& Frames, double StepSeconds)
{
	if (Debris.Num() == 0)
	{
		return;
	}
	TArray<AActor*> Ignored;
	CollectIgnoredActors(Ignored);
	for (int32 I = Debris.Num() - 1; I >= 0; --I)
	{
		FAVRocketDebrisSim& D = Debris[I];
		D.Prev = D.Now;
		const bool bResting = D.Now.bLanded || D.Now.bDestroyed;
		if (bResting)
		{
			D.LandedSeconds += StepSeconds;
			const double Away = (D.Now.Position - Sim.Position).Length();
			if (!D.Actor.IsValid() || (D.LandedSeconds > DebrisLingerSeconds && Away > DebrisCullDistance))
			{
				if (AActor* A = D.Actor.Get())
				{
					A->Destroy();
				}
				Debris.RemoveAt(I);
			}
			continue;
		}
		AV::Rocket::RocketEnvironment Env;
		SampleEnvironment(D.Now.Position, Env, false);
		// Ground for the stage's feet and hull points.
		AV::DVec3 Up = D.Now.Position.Normalized();
		const double Radius = AnalyticSurfaceRadius(Frames, Up);
		const double Height = Radius > 0.0 ? D.Now.Position.Length() - Radius : RocketUnknownGround;
		FRocketSceneGround Ground;
		Ground.World = GetWorld();
		Ground.Frames = &Frames;
		Ground.Params = FCollisionQueryParams(SCENE_QUERY_STAT(AVRocketDebrisContact), false);
		Ground.Params.AddIgnoredActors(Ignored);
		Ground.Objects = RocketGroundObjects();
		Ground.bScene = Height < RocketContactRange + 40.0;
		Ground.bAnalytic = Radius > 0.0 && Height < RocketAnalyticRange;
		Ground.AnalyticRadius = Radius;
		const bool bNear = Ground.bScene || Ground.bAnalytic;
		AV::Rocket::StepDebris(Spec, Env, bNear ? &Ground : nullptr, StepSeconds, D.Now);
		if (D.Now.bDestroyed && !D.Prev.bDestroyed)
		{
			UE_LOG(LogAVFlight, Log, TEXT("Dropped stage %d hit the ground at %.0f m/s."), D.Now.Stage, D.Now.MaxImpactSpeed);
		}
		else if (D.Now.bLanded && !D.Prev.bLanded)
		{
			UE_LOG(LogAVFlight, Log, TEXT("Dropped stage %d came to rest (touchdown %.1f m/s)."), D.Now.Stage, D.Now.MaxImpactSpeed);
		}
	}
}

void UAVRocketMovementComponent::ClearDebris()
{
	for (FAVRocketDebrisSim& D : Debris)
	{
		if (AActor* A = D.Actor.Get())
		{
			A->Destroy();
		}
	}
	Debris.Reset();
	SeenSeparations = Sim.Separations;
}

void UAVRocketMovementComponent::PlaceDebris(const UAVFrameSubsystem& Frames, float Alpha)
{
	const double A = FMath::Clamp(static_cast<double>(Alpha), 0.0, 1.0);
	for (FAVRocketDebrisSim& D : Debris)
	{
		AActor* Actor = D.Actor.Get();
		if (!Actor)
		{
			continue;
		}
		const AV::DVec3 Cm = D.Prev.Position + (D.Now.Position - D.Prev.Position) * A;
		const AV::DQuat Q = AV::Flight::Nlerp(D.Prev.Orientation, D.Now.Orientation, A);
		// The stage's mesh is in vehicle coordinates: its origin is the reference point, CmX below the centre of mass.
		const AV::DVec3 Origin = Cm - RocketAxis(Q) * D.Now.CmX;
		Actor->SetActorLocationAndRotation(Frames.FrameLocalToEngine(Origin), AV::ToFQuat(Q), false, nullptr, ETeleportType::TeleportPhysics);
	}
}

void UAVRocketMovementComponent::PlaceActor(float Alpha)
{
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	if (!Frames || !UpdatedComponent)
	{
		return;
	}
	const double A = FMath::Clamp(static_cast<double>(Alpha), 0.0, 1.0);
	RenderPosition = PrevSim.Position + (Sim.Position - PrevSim.Position) * A;
	RenderOrientation = AV::Flight::Nlerp(PrevSim.Orientation, Sim.Orientation, A);
	UpdatedComponent->SetWorldLocationAndRotation(Frames->FrameLocalToEngine(RenderPosition), AV::ToFQuat(RenderOrientation),
		false, nullptr, ETeleportType::TeleportPhysics);
	Velocity = AV::ToUU(Sim.Velocity);
	UpdateComponentVelocity();
	PlaceDebris(*Frames, Alpha);
}

void UAVRocketMovementComponent::TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction)
{
	Super::TickComponent(DeltaTime, TickType, ThisTickFunction);
	if (!bInitialised)
	{
		return;
	}
	const UAVUniversalClockSubsystem* Clock = UAVUniversalClockSubsystem::Get(this);
	PlaceActor(Clock ? static_cast<float>(Clock->GetInterpolationAlpha()) : 1.0f);
}
