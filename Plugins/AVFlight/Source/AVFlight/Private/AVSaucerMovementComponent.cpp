// Copyright AetherVoxel. All rights reserved.

#include "AVSaucerMovementComponent.h"
#include "AVSurfaceContactEmitter.h"
#include "AVFlightModule.h"
#include "AVFlightStats.h"
#include "AVCoreConversions.h"
#include "Contracts/AVEnvironmentQuery.h"
#include "Contracts/AVPlanetSurface.h"
#include "Contracts/AVWaterQuery.h"
#include "Events/AVCoreEvents.h"
#include "Frames/AVFrameAnchorComponent.h"
#include "Frames/AVFrameSubsystem.h"
#include "Services/AVServiceRegistry.h"
#include "Time/AVUniversalClockSubsystem.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "HAL/IConsoleManager.h"

static TAutoConsoleVariable<int32> CVarSaucerPseudoForces(
	TEXT("AV.Saucer.PseudoForces"), 1,
	TEXT("1 = include Coriolis and centrifugal terms of the body's rotating frame (default)."));

// Names here are deliberately long: AVFlight builds as a unity build, and file-scope names share
// one translation unit with AVFlightMovementComponent.cpp.
namespace AVSaucerMovementLocal
{
	/** Leg and hull contact rays as scene traces, with the analytic surface as a safety net. */
	struct FSaucerSceneGround final : AV::Flight::IGroundQuery
	{
		const UWorld* World = nullptr;
		const UAVFrameSubsystem* Frames = nullptr;
		FCollisionQueryParams Params;
		FCollisionObjectQueryParams Objects;
		bool bAnalytic = false;
		double AnalyticRadius = 0.0;

		virtual bool Raycast(const AV::DVec3& Start, const AV::DVec3& Dir, double Length, AV::Flight::GroundHit& Out) const override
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
			return bAnalytic && AV::Flight::SphereGround(AnalyticRadius).Raycast(Start, Dir, Length, Out);
		}
	};

	FCollisionObjectQueryParams SaucerGroundObjects()
	{
		FCollisionObjectQueryParams P;
		P.AddObjectTypesToQuery(ECC_WorldStatic);
		P.AddObjectTypesToQuery(ECC_WorldDynamic);
		return P;
	}

	constexpr double SaucerGroundProbeLength = 400.0; // m
	constexpr double SaucerUnknownGround = 1.0e9;
	constexpr double SaucerContactRange = 60.0;      // m: closer than this, contacts are traced
}

using namespace AVSaucerMovementLocal;

UAVSaucerMovementComponent::UAVSaucerMovementComponent()
{
	PrimaryComponentTick.bCanEverTick = true;
	PrimaryComponentTick.TickGroup = TG_PrePhysics;
	bUpdateOnlyIfRendered = false;
	bAutoUpdateTickRegistration = false;
	bConstrainToPlane = false;
	Spec = AV::Saucer::MakeGasGiantSaucerSpec();
}

double UAVSaucerMovementComponent::PadDepth() const
{
	// Lowest point of the extended legs below the centre of mass (the radar altimeter's zero).
	double Depth = 0.0;
	for (int32 I = 0; I < Spec.NumContacts; ++I)
	{
		const AV::Flight::ContactSpec& C = Spec.Contacts[I];
		if (C.Kind == AV::Flight::ContactKind::Gear)
		{
			Depth = FMath::Max(Depth, -(C.Attach + C.Dir * C.Length).Z);
		}
	}
	return Depth;
}

void UAVSaucerMovementComponent::BeginPlay()
{
	Super::BeginPlay();
	ResetFromActor(false);
	bInitialised = true;

	if (UAVUniversalClockSubsystem* Clock = UAVUniversalClockSubsystem::Get(this))
	{
		StepHandle = Clock->OnFixedStep.AddUObject(this, &UAVSaucerMovementComponent::OnFixedStep);
	}
	if (UAVEventBus* Bus = UAVEventBus::Get(this))
	{
		TWeakObjectPtr<UAVSaucerMovementComponent> WeakThis(this);
		HandoffHandle = Bus->Subscribe<FAVFrameHandoffEvent>([WeakThis](const FAVFrameHandoffEvent&)
		{
			if (UAVSaucerMovementComponent* Self = WeakThis.Get())
			{
				Self->ResetFromActor(true);
			}
		});
	}
}

void UAVSaucerMovementComponent::EndPlay(const EEndPlayReason::Type Reason)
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

void UAVSaucerMovementComponent::ResetFromActor(bool bKeepAngularVelocity)
{
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const AActor* Owner = GetOwner();
	if (!Frames || !Owner)
	{
		return;
	}
	Sim.Position = Frames->EngineToFrameLocal(Owner->GetActorLocation());
	Sim.Orientation = AV::ToDQuat(Owner->GetActorQuat()).Normalized();
	Sim.Velocity = AV::ToMetres(Velocity);
	if (!bKeepAngularVelocity)
	{
		Sim.AngularVelocity = {};
	}
	if (Sim.Phase == AV::Saucer::SaucerPhase::Grounded)
	{
		Sim.Phase = AV::Saucer::SaucerPhase::Airborne; // the next step finds any contact again
	}
	// Holds re-capture at the new place; the field (a frame vector) restarts in the new frame.
	AV::Saucer::ResetHolds(Sim);
	Sim.FieldAccel = {};
	bMeanWindValid = false;
	PrevSim = Sim;
	RenderPosition = Sim.Position;
	RenderOrientation = Sim.Orientation;
	RestSeconds = 0.0f;
}

void UAVSaucerMovementComponent::SetPiloted(bool bInPiloted)
{
	bPiloted = bInPiloted;
	if (bPiloted)
	{
		Unpark();
	}
}

void UAVSaucerMovementComponent::Unpark()
{
	if (Sim.Phase == AV::Saucer::SaucerPhase::Parked)
	{
		Sim.Phase = AV::Saucer::SaucerPhase::Grounded;
		PrevSim.Phase = Sim.Phase;
	}
	RestSeconds = 0.0f;
}

void UAVSaucerMovementComponent::SetSimKinematics(const AV::DVec3& Position, const AV::DVec3& InVelocity, const AV::DQuat& Orientation,
	const AV::DVec3& AngularVelocity)
{
	Sim.Position = Position;
	Sim.Velocity = InVelocity;
	Sim.Orientation = Orientation.Normalized();
	Sim.AngularVelocity = AngularVelocity;
	if (Sim.Phase == AV::Saucer::SaucerPhase::Parked || Sim.Phase == AV::Saucer::SaucerPhase::Grounded)
	{
		Sim.Phase = AV::Saucer::SaucerPhase::Airborne;
	}
	for (AV::Flight::ContactState& C : Sim.Contacts)
	{
		C = AV::Flight::ContactState();
	}
	Sim.LegsOnGround = 0;
	Sim.bHullContact = false;
	AV::Saucer::ResetHolds(Sim);
	Sim.FieldAccel = {};
	bMeanWindValid = false;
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
	GroundDistance = SaucerUnknownGround;
}

void UAVSaucerMovementComponent::Repair()
{
	const AV::DVec3 Up = Sim.Position.Normalized();
	const bool bGround = GroundDistance < SaucerUnknownGround;
	if (bGround)
	{
		const double G = Environment.Gravity.Size() * AV::UUToMetres;
		const double Clearance = AV::Saucer::RestingHeight(Spec, G > 0.1 ? G : 9.81) + 0.2;
		Sim.Position = Sim.Position - Up * GroundDistance + Up * Clearance;
	}
	Sim.Orientation = AV::Flight::LevelOrientation(Sim.Position, Sim.Orientation.Rotate({1.0, 0.0, 0.0}));
	Sim.Velocity = bMeanWindValid && !bGround ? MeanWind : AV::DVec3{};
	Sim.AngularVelocity = {};
	Sim.LiftSpool = 0.0;
	Sim.LateralSpool = {};
	Sim.LegExtension = 1.0;
	AV::Saucer::ResetHolds(Sim);
	Sim.FieldAccel = {};
	Sim.Hull = AV::Saucer::HullState();
	Sim.Hull.ShieldEnergy = Spec.Shield.Capacity;
	Sim.Hull.CabinPressure = Spec.Hull.CabinPressure;
	Sim.Phase = bGround ? AV::Saucer::SaucerPhase::Grounded : AV::Saucer::SaucerPhase::Airborne;
	Controls.bLegsDown = true;
	Controls.bDriveOn = true;
	PrevSim = Sim;
	RestSeconds = 0.0f;
}

bool UAVSaucerMovementComponent::GetHeightAboveWater(double& OutMetres) const
{
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	const IAVWaterQuery* Water = Registry ? Registry->Get<IAVWaterQuery>() : nullptr;
	if (!Water || !Frames)
	{
		return false;
	}
	const FAVWaterSample Sample = Water->QueryWater(Frames->FrameLocalToEngine(Sim.Position));
	OutMetres = -Sample.MeanDepth;
	return Sample.bHasWater;
}

void UAVSaucerMovementComponent::Refit(double OverLand, double OverWater)
{
	const AV::DVec3 Wreck = Sim.Position;
	double Lift = OverLand - GroundDistance;
	double AboveWater = 0.0;
	if (GetHeightAboveWater(AboveWater))
	{
		Lift = OverWater - AboveWater; // over sea the ground distance is the bed's
	}
	Repair();
	Sim.Position = Wreck + Wreck.Normalized() * FMath::Max(0.0, Lift);
	Sim.Orientation = AV::Flight::LevelOrientation(Sim.Position, Sim.Orientation.Rotate({1.0, 0.0, 0.0}));
	Sim.Phase = AV::Saucer::SaucerPhase::Airborne;
	for (AV::Flight::ContactState& C : Sim.Contacts)
	{
		C = AV::Flight::ContactState();
	}
	Sim.LegsOnGround = 0;
	Sim.bHullContact = false;
	// The lift that carries it, so it does not sag while the drive spools up.
	const double Weight = Spec.EmptyMass * Environment.Gravity.Size() * AV::UUToMetres;
	Sim.LiftSpool = Spec.Drive.MaxLift > 0.0 ? FMath::Clamp(Weight / Spec.Drive.MaxLift, 0.0, 1.0) : 0.0;
	Controls.Assist = AV::Saucer::SaucerAssist::Station;
	Controls.TargetSpeed = 0.0;
	Controls.bEnvelope = true;
	PrevSim = Sim;
	Unpark();
}

void UAVSaucerMovementComponent::SampleEnvironment(double StepSeconds, AV::Saucer::SaucerEnvironment& Out)
{
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	const IAVEnvironmentQuery* Query = Registry ? Registry->Get<IAVEnvironmentQuery>() : nullptr;
	Environment = (Query && Frames) ? Query->QueryEnvironment(Frames->FrameLocalToEngine(Sim.Position)) : FAVEnvironmentSample();

	Out.Gravity = AV::ToMetres(Environment.Gravity);
	Out.Wind = AV::ToMetres(Environment.Wind);
	Out.Density = Environment.AirDensity;
	Out.Pressure = Environment.Pressure;
	Out.Temperature = Environment.AirDensity > 0.0 ? Environment.Temperature : 0.0;
	if (Out.Pressure <= 0.0 && Out.Density > 0.0 && Out.Temperature > 0.0)
	{
		Out.Pressure = Out.Density * 287.05 * Out.Temperature; // a provider without pressure: ideal gas, air
	}
	// The air mass Drift rides: the wind, low-passed (gusts and storm cells average out).
	if (!bMeanWindValid)
	{
		MeanWind = Out.Wind;
		bMeanWindValid = true;
	}
	else
	{
		const double A = 1.0 - FMath::Exp(-StepSeconds / FMath::Max(0.1, static_cast<double>(MeanWindTau)));
		MeanWind = MeanWind + (Out.Wind - MeanWind) * A;
	}
	Out.MeanWind = MeanWind;
	Out.FrameSpin = {};
	if (Frames && CVarSaucerPseudoForces.GetValueOnGameThread() != 0)
	{
		const AV::FrameState& F = Frames->GetActiveFrameState();
		Out.FrameSpin = F.Orientation.Unrotate(F.AngularVelocity);
	}
	Out.GroundDistance = GroundDistance < SaucerUnknownGround ? GroundDistance - PadDepth() : SaucerUnknownGround;
}

void UAVSaucerMovementComponent::UpdateGroundProbe(const UAVFrameSubsystem& Frames)
{
	AV::DVec3 Down = AV::ToDVec(Environment.Gravity).Normalized();
	if (Down.LengthSquared() < 0.5)
	{
		Down = -Sim.Position.Normalized();
	}
	const FVector From = Frames.FrameLocalToEngine(Sim.Position);
	const FVector To = From + AV::ToFVector(Down) * (SaucerGroundProbeLength * AV::MetresToUU);
	FCollisionQueryParams Params(SCENE_QUERY_STAT(AVSaucerGroundProbe), false, GetOwner());
	TArray<AActor*> Attached;
	GetOwner()->GetAttachedActors(Attached, true, true);
	Params.AddIgnoredActors(Attached);
	FHitResult Hit;
	if (GetWorld()->LineTraceSingleByObjectType(Hit, From, To, SaucerGroundObjects(), Params))
	{
		GroundDistance = Hit.Distance * AV::UUToMetres;
		bAnalyticGround = false;
		return;
	}
	// No collision below: the planet's analytic ground, if it has one (gas giants do not).
	double Radius = 0.0;
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	if (const IAVPlanetSurface* Surface = Registry ? Registry->Get<IAVPlanetSurface>(Frames.GetActiveFrameId()) : nullptr)
	{
		if (Surface->HasSolidSurface())
		{
			const AV::DVec3 Dir = Sim.Position.Normalized();
			Radius = Surface->GetMeanRadius() + Surface->QuerySurface(FVector3d(Dir.X, Dir.Y, Dir.Z), 0).Height;
		}
	}
	else if (const AV::BodyEnvironmentModel* Model = Frames.GetActiveEnvironmentModel())
	{
		Radius = Model->bDeepAtmosphere ? 0.0 : Model->Radius; // WS0 stub sphere; a deep atmosphere has no floor
	}
	if (Radius > 0.0)
	{
		AnalyticGroundRadius = Radius;
		GroundDistance = Sim.Position.Length() - Radius;
		bAnalyticGround = GroundDistance < SaucerGroundProbeLength;
	}
	else
	{
		GroundDistance = SaucerUnknownGround;
		bAnalyticGround = false;
	}
}

void UAVSaucerMovementComponent::OnFixedStep(double UniversalTime, double StepSeconds)
{
	AV_SCOPE_CYCLE(STAT_AV_SaucerStep, AetherVoxel_SaucerStep);

	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	if (!Frames || !bInitialised || IsLeftOnAnotherBody())
	{
		return; // left behind on its own body: frozen until the player is back there
	}
	PrevSim = Sim;

	if (ExternalControl == EAVExternalControl::Rails)
	{
		Velocity = AV::ToUU(Sim.Velocity);
		OnStepped.Broadcast(StepSeconds);
		return;
	}

	AV::Saucer::SaucerEnvironment Env;
	SampleEnvironment(StepSeconds, Env);

	if (ExternalControl == EAVExternalControl::Cruise)
	{
		// Attitude only: the cruise drive owns translation. Hull keeps soaking in whatever air there is.
		const AV::DVec3 KeepPosition = Sim.Position;
		const AV::DVec3 KeepVelocity = Sim.Velocity;
		AV::Saucer::SaucerEnvironment Space = Env;
		Space.Gravity = {};
		Space.Wind = Space.MeanWind = {};
		Space.FrameSpin = {};
		Space.GroundDistance = SaucerUnknownGround;
		AV::Saucer::Step(Spec, Controls, Space, nullptr, StepSeconds, Sim, &LastDiag);
		Sim.Position = KeepPosition;
		Sim.Velocity = KeepVelocity;
		LastEnv = Env;
		Velocity = AV::ToUU(Sim.Velocity);
		OnStepped.Broadcast(StepSeconds);
		return;
	}

	UpdateGroundProbe(*Frames);
	Env.GroundDistance = GroundDistance < SaucerUnknownGround ? GroundDistance - PadDepth() : SaucerUnknownGround;
	LastEnv = Env;

	FSaucerSceneGround Ground;
	Ground.World = GetWorld();
	Ground.Frames = Frames;
	Ground.Params = FCollisionQueryParams(SCENE_QUERY_STAT(AVSaucerContact), false, GetOwner());
	TArray<AActor*> Attached;
	GetOwner()->GetAttachedActors(Attached, true, true);
	Ground.Params.AddIgnoredActors(Attached); // the seated pilot
	Ground.Objects = SaucerGroundObjects();
	Ground.bAnalytic = bAnalyticGround;
	Ground.AnalyticRadius = AnalyticGroundRadius;

	const bool bNearGround = GroundDistance < SaucerContactRange;
	AV::Saucer::Step(Spec, Controls, Env, bNearGround ? &Ground : nullptr, StepSeconds, Sim, &LastDiag);

	// Obstacles the contact rays could tunnel past at speed (a 14 m disc: sweep a 3 m sphere).
	const double Speed = Sim.Velocity.Length();
	if (Sim.Phase != AV::Saucer::SaucerPhase::Destroyed && Speed > SweepMinSpeed && bNearGround)
	{
		const FVector From = Frames->FrameLocalToEngine(PrevSim.Position);
		const FVector To = Frames->FrameLocalToEngine(Sim.Position);
		FHitResult Hit;
		if (GetWorld()->SweepSingleByObjectType(Hit, From, To, FQuat::Identity, SaucerGroundObjects(),
			FCollisionShape::MakeSphere(ObstacleSweepRadius * AV::MetresToUU), Ground.Params) && !Hit.bStartPenetrating)
		{
			UE_LOG(LogAVFlight, Log, TEXT("%s hit %s at %.1f m/s"), *GetOwner()->GetName(), *GetNameSafe(Hit.GetActor()), Speed);
			Sim.Position = Frames->EngineToFrameLocal(Hit.Location);
			Sim.Phase = AV::Saucer::SaucerPhase::Destroyed;
			Sim.Hull.Failure = AV::Saucer::HullFailure::Impact;
			Sim.Hull.Integrity = 0.0;
			Sim.Velocity = {};
			Sim.AngularVelocity = {};
		}
	}

	// Park when nobody is aboard and it has come to rest on its legs.
	if (!bPiloted && Sim.Phase == AV::Saucer::SaucerPhase::Grounded && AV::Saucer::IsAtRest(Sim))
	{
		RestSeconds += static_cast<float>(StepSeconds);
		if (RestSeconds >= ParkAfterSeconds)
		{
			Sim.Phase = AV::Saucer::SaucerPhase::Parked;
			Sim.Velocity = {};
			Sim.AngularVelocity = {};
		}
	}
	else
	{
		RestSeconds = 0.0f;
	}

	EmitSurfaceTrails(*Frames);
	Velocity = AV::ToUU(Sim.Velocity);
	OnStepped.Broadcast(StepSeconds);
}

void UAVSaucerMovementComponent::EmitSurfaceTrails(const UAVFrameSubsystem& Frames)
{
	IAVSurfaceTrails* Trails = AV::FlightTrails::Get(this);
	if (!Trails || Sim.Phase == AV::Saucer::SaucerPhase::Destroyed)
	{
		return;
	}
	const uint64 Key = uint64(GetOwner() ? GetOwner()->GetUniqueID() : GetUniqueID());
	AV::FlightTrails::EmitContacts(*Trails, Frames, Spec.Contacts, Sim.Contacts, Spec.NumContacts, Sim.Position, Sim.Orientation, Sim.Velocity, Key);
	// The field drive pushes air down like a hovering disc: radial outwash flattens grass and
	// scours snow and sand when it hovers low. Momentum theory with the weight it holds up.
	const double Height = GroundDistance;
	const double Density = Environment.AirDensity;
	const double Radius = 0.5 * Spec.Diameter;
	if (Sim.Phase != AV::Saucer::SaucerPhase::Parked && Height < 6.0 * Radius && Density > 0.02)
	{
		// The field's downwash reaches further than a rotor's wake (Kanpeki round 1: nothing
		// moved at 22 m, the lowest hover): fade over ~3 diameters instead of ~1.6.
		const double G = Environment.Gravity.Size() * AV::UUToMetres;
		const double Vi = FMath::Sqrt(Spec.EmptyMass * G / (2.0 * Density * PI * Radius * Radius));
		const double Fade = FMath::Exp(-0.5 * FMath::Square(FMath::Max(0.0, Height) / (2.0 * Radius)));
		const AV::DVec3 Up = Sim.Position.Normalized();
		const AV::DVec3 Ground = Sim.Position - Up * FMath::Max(0.0, Height);
		Trails->SetWashSource((Key << 6) | 63u, Frames.FrameLocalToEngine(Ground), FVector::ZeroVector, float(Radius), float(2.0 * Vi * Fade));
	}
}

void UAVSaucerMovementComponent::PlaceActor(float Alpha)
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
}

bool UAVSaucerMovementComponent::IsLeftOnAnotherBody() const
{
	const AActor* Owner = GetOwner();
	const UAVFrameAnchorComponent* Anchor = Owner ? Owner->FindComponentByClass<UAVFrameAnchorComponent>() : nullptr;
	return Anchor && Anchor->IsAway();
}

void UAVSaucerMovementComponent::TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction)
{
	Super::TickComponent(DeltaTime, TickType, ThisTickFunction);
	if (!bInitialised || IsLeftOnAnotherBody())
	{
		return;
	}
	const UAVUniversalClockSubsystem* Clock = UAVUniversalClockSubsystem::Get(this);
	PlaceActor(Clock ? static_cast<float>(Clock->GetInterpolationAlpha()) : 1.0f);
}
