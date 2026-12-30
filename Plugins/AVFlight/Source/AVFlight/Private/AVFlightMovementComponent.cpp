// Copyright AetherVoxel. All rights reserved.

#include "AVFlightMovementComponent.h"
#include "AVSurfaceContactEmitter.h"
#include "AVAircraftSpec.h"
#include "AVFlightModule.h"
#include "AVFlightStats.h"
#include "AVCoreConversions.h"
#include "Contracts/AVEnvironmentQuery.h"
#include "Contracts/AVPlanetSurface.h"
#include "Events/AVCoreEvents.h"
#include "Frames/AVFrameAnchorComponent.h"
#include "Frames/AVFrameSubsystem.h"
#include "Services/AVServiceRegistry.h"
#include "Time/AVUniversalClockSubsystem.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "HAL/IConsoleManager.h"

static TAutoConsoleVariable<int32> CVarFlightPseudoForces(
	TEXT("AV.Flight.PseudoForces"), 1,
	TEXT("1 = include Coriolis and centrifugal terms of the planet's rotating frame (default)."));

static TAutoConsoleVariable<int32> CVarFlightAnalyticGround(
	TEXT("AV.Flight.AnalyticGround"), 1,
	TEXT("1 = use the planet's analytic surface where terrain collision has not streamed in yet."));

namespace
{
	/** Contact rays as scene traces, with the analytic surface as a safety net. */
	struct FSceneGround final : AV::Flight::IGroundQuery
	{
		const UWorld* World = nullptr;
		const UAVFrameSubsystem* Frames = nullptr;
		FCollisionQueryParams Params;
		FCollisionObjectQueryParams Objects;
		bool bAnalytic = false;
		double AnalyticRadius = 0.0;

		// The edge of the loaded terrain: the centre of mass can stand over solid ground while the nose wheel is
		// already past it. Set while the aircraft is low over solid ground; nothing is looked up until a ray misses.
		const IAVPlanetSurface* Edge = nullptr;
		mutable double EdgeRadius = 0.0; // analytic ground under the first ray that missed, m

		/** A ray that met nothing: is it past the edge of the loaded terrain, with ground there all the same? */
		bool PastEdge(const AV::DVec3& Start, const AV::DVec3& Dir, double Length, AV::Flight::GroundHit& Out) const
		{
			auto RadiusUnder = [this](const AV::DVec3& P)
			{
				const AV::DVec3 D = P.Normalized();
				return Edge->GetMeanRadius() + Edge->QuerySurface(FVector3d(D.X, D.Y, D.Z), 0).Height;
			};
			if (EdgeRadius <= 0.0)
			{
				EdgeRadius = RadiusUnder(Start);
			}
			if (Start.Length() - Length > EdgeRadius + 2.0) // the other rays start a few metres away
			{
				return false; // simply in the air
			}
			if (!AV::Flight::SphereGround(RadiusUnder(Start)).Raycast(Start, Dir, Length, Out))
			{
				return false;
			}
			// Ground by the generator, none by the ray: either it has been dug away there, or it has no collision yet.
			const FVector Up = AV::ToFVector(Start.Normalized()) * AV::MetresToUU;
			const FVector At = Frames->FrameLocalToEngine(Start);
			FHitResult Hit;
			return !World->LineTraceSingleByObjectType(Hit, At + Up * 20.0, At - Up * 100.0, Objects, Params);
		}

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
			if (bAnalytic)
			{
				return AV::Flight::SphereGround(AnalyticRadius).Raycast(Start, Dir, Length, Out);
			}
			return Edge && PastEdge(Start, Dir, Length, Out);
		}
	};

	FCollisionObjectQueryParams GroundObjects()
	{
		FCollisionObjectQueryParams P;
		P.AddObjectTypesToQuery(ECC_WorldStatic);
		P.AddObjectTypesToQuery(ECC_WorldDynamic);
		return P;
	}

	constexpr double GroundProbeLength = 300.0; // m
	constexpr double UnknownGround = 1.0e9;
	constexpr double EdgeProbeHeight = 10.0; // m, below this wheels may touch down past the edge of the loaded terrain
}

UAVFlightMovementComponent::UAVFlightMovementComponent()
{
	PrimaryComponentTick.bCanEverTick = true;
	PrimaryComponentTick.TickGroup = TG_PrePhysics;
	bUpdateOnlyIfRendered = false;
	bAutoUpdateTickRegistration = false;
	bConstrainToPlane = false;
	Spec = AV::Flight::MakeLightSportSpec();
}

void UAVFlightMovementComponent::ApplySpec(const UAVAircraftSpec* InSpec)
{
	Spec = InSpec ? InSpec->ToPure() : AV::Flight::MakeLightSportSpec();
	Sim.Fuel = FMath::Min(Sim.Fuel, Spec.FuelCapacity);
	if (!bInitialised)
	{
		Sim.Fuel = Spec.FuelCapacity;
	}
}

void UAVFlightMovementComponent::BeginPlay()
{
	Super::BeginPlay();

	Sim.Fuel = Spec.FuelCapacity;
	ResetFromActor(false);
	bInitialised = true;

	if (UAVUniversalClockSubsystem* Clock = UAVUniversalClockSubsystem::Get(this))
	{
		StepHandle = Clock->OnFixedStep.AddUObject(this, &UAVFlightMovementComponent::OnFixedStep);
	}
	if (UAVEventBus* Bus = UAVEventBus::Get(this))
	{
		TWeakObjectPtr<UAVFlightMovementComponent> WeakThis(this);
		HandoffHandle = Bus->Subscribe<FAVFrameHandoffEvent>([WeakThis](const FAVFrameHandoffEvent&)
		{
			// The frame anchor has already re-expressed our transform and Velocity in the new
			// frame; the simulation simply restarts from them.
			if (UAVFlightMovementComponent* Self = WeakThis.Get())
			{
				Self->ResetFromActor(true);
			}
		});
	}
}

void UAVFlightMovementComponent::EndPlay(const EEndPlayReason::Type Reason)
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

void UAVFlightMovementComponent::ResetFromActor(bool bKeepAngularVelocity)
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
	if (Sim.Phase != AV::Flight::FlightPhase::Crashed && Sim.Phase != AV::Flight::FlightPhase::Parked)
	{
		Sim.Phase = AV::Flight::FlightPhase::Grounded;
	}
	PrevSim = Sim;
	RenderPosition = Sim.Position;
	RenderOrientation = Sim.Orientation;
	RestSeconds = 0.0f;
}

void UAVFlightMovementComponent::SetPiloted(bool bInPiloted)
{
	bPiloted = bInPiloted;
	if (bPiloted)
	{
		Unpark();
	}
}

void UAVFlightMovementComponent::Unpark()
{
	if (Sim.Phase == AV::Flight::FlightPhase::Parked)
	{
		Sim.Phase = AV::Flight::FlightPhase::Grounded;
		PrevSim.Phase = Sim.Phase;
	}
	RestSeconds = 0.0f;
}

void UAVFlightMovementComponent::SetSimKinematics(const AV::DVec3& Position, const AV::DVec3& InVelocity, const AV::DQuat& Orientation,
	const AV::DVec3& AngularVelocity)
{
	Sim.Position = Position;
	Sim.Velocity = InVelocity;
	Sim.Orientation = Orientation.Normalized();
	Sim.AngularVelocity = AngularVelocity;
	if (Sim.Phase == AV::Flight::FlightPhase::Parked || Sim.Phase == AV::Flight::FlightPhase::Grounded)
	{
		Sim.Phase = AV::Flight::FlightPhase::Airborne; // the next step finds any contact again
	}
	for (AV::Flight::ContactState& C : Sim.Contacts)
	{
		C = AV::Flight::ContactState();
	}
	Sim.WheelsOnGround = 0;
	Sim.bHullContact = false;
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
	GroundDistance = 1.0e9; // re-probed on the next step
}

void UAVFlightMovementComponent::Repair()
{
	const AV::DVec3 Up = Sim.Position.Normalized();
	if (GroundDistance < UnknownGround)
	{
		const double Clearance = AV::Flight::RestingHeight(Spec, 9.81) + 0.3;
		Sim.Position = Sim.Position - Up * GroundDistance + Up * Clearance;
	}
	Sim.Orientation = AV::Flight::LevelOrientation(Sim.Position, Sim.Orientation.Rotate({1.0, 0.0, 0.0}));
	Sim.Velocity = {};
	Sim.AngularVelocity = {};
	Sim.Fuel = Spec.FuelCapacity;
	Sim.GearExtension = 1.0;
	Sim.PitchIntegrator = Sim.RollIntegrator = 0.0;
	Sim.Phase = AV::Flight::FlightPhase::Grounded;
	Controls.bGearDown = true;
	PrevSim = Sim;
	RestSeconds = 0.0f;
}

void UAVFlightMovementComponent::SampleEnvironment(AV::Flight::Environment& Out)
{
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	const IAVEnvironmentQuery* Query = Registry ? Registry->Get<IAVEnvironmentQuery>() : nullptr;
	if (Query && Frames)
	{
		Environment = Query->QueryEnvironment(Frames->FrameLocalToEngine(Sim.Position));
	}
	else
	{
		Environment = FAVEnvironmentSample(); // vacuum, no gravity
	}
	// Engine axes == frame-local axes; only the unit changes.
	Out.Gravity = AV::ToMetres(Environment.Gravity);
	Out.Wind = AV::ToMetres(Environment.Wind);
	Out.Density = Environment.AirDensity;
	Out.Temperature = Environment.Temperature > 0.0 ? Environment.Temperature : 288.15;
	Out.FrameSpin = {};
	if (Frames && CVarFlightPseudoForces.GetValueOnGameThread() != 0)
	{
		const AV::FrameState& F = Frames->GetActiveFrameState();
		Out.FrameSpin = F.Orientation.Unrotate(F.AngularVelocity);
	}
}

void UAVFlightMovementComponent::UpdateGroundProbe(const UAVFrameSubsystem& Frames)
{
	AV_SCOPE_CYCLE(STAT_AV_FlightGround, AetherVoxel_FlightGround);

	AV::DVec3 Down = AV::ToDVec(Environment.Gravity).Normalized();
	if (Down.LengthSquared() < 0.5)
	{
		Down = -Sim.Position.Normalized();
	}
	const FVector From = Frames.FrameLocalToEngine(Sim.Position);
	const FVector To = From + AV::ToFVector(Down) * (GroundProbeLength * AV::MetresToUU);
	FCollisionQueryParams Params(SCENE_QUERY_STAT(AVFlightGroundProbe), false, GetOwner());
	FHitResult Hit;
	if (GetWorld()->LineTraceSingleByObjectType(Hit, From, To, GroundObjects(), Params))
	{
		GroundDistance = Hit.Distance * AV::UUToMetres;
		bAnalyticGround = false;
		return;
	}

	// No collision under us: ask the planet where its ground is.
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
		Radius = Model->Radius; // WS0 stub sphere
	}

	if (Radius > 0.0)
	{
		AnalyticGroundRadius = Radius;
		GroundDistance = Sim.Position.Length() - Radius;
		bAnalyticGround = CVarFlightAnalyticGround.GetValueOnGameThread() != 0 && GroundDistance < GroundProbeLength;
	}
	else
	{
		GroundDistance = UnknownGround;
		bAnalyticGround = false;
	}
}

void UAVFlightMovementComponent::OnFixedStep(double UniversalTime, double StepSeconds)
{
	AV_SCOPE_CYCLE(STAT_AV_FlightStep, AetherVoxel_FlightStep);

	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	if (!Frames || !bInitialised || IsLeftOnAnotherBody())
	{
		return; // left behind on its own body: frozen until the player is back there
	}
	PrevSim = Sim;
	if (Sim.Phase == AV::Flight::FlightPhase::Parked)
	{
		Velocity = FVector::ZeroVector;
		return;
	}

	if (ExternalControl == EAVExternalControl::Rails)
	{
		// AVOrbital propagates the orbit and writes the state every frame.
		Velocity = AV::ToUU(Sim.Velocity);
		OnStepped.Broadcast(StepSeconds);
		return;
	}

	AV::Flight::Environment Env;
	SampleEnvironment(Env);
	if (ExternalControl == EAVExternalControl::Cruise)
	{
		// Attitude only: the cruise drive owns translation (it already moved us this step).
		const AV::DVec3 KeepPosition = Sim.Position;
		const AV::DVec3 KeepVelocity = Sim.Velocity;
		Env.Gravity = {};
		Env.Density = 0.0;
		Env.Wind = {};
		Env.FrameSpin = {};
		AV::Flight::Step(Spec, Controls, Env, nullptr, StepSeconds, Sim, &LastDiag);
		Sim.Position = KeepPosition;
		Sim.Velocity = KeepVelocity;
		if (Sim.Phase == AV::Flight::FlightPhase::Crashed)
		{
			Sim.Phase = AV::Flight::FlightPhase::Airborne;
		}
		Velocity = AV::ToUU(Sim.Velocity);
		OnStepped.Broadcast(StepSeconds);
		return;
	}
	UpdateGroundProbe(*Frames);

	FSceneGround Ground;
	Ground.World = GetWorld();
	Ground.Frames = Frames;
	Ground.Params = FCollisionQueryParams(SCENE_QUERY_STAT(AVFlightContact), false, GetOwner());
	TArray<AActor*> Attached;
	GetOwner()->GetAttachedActors(Attached, true, true);
	Ground.Params.AddIgnoredActors(Attached); // the seated pilot
	Ground.Objects = GroundObjects();
	Ground.bAnalytic = bAnalyticGround;
	Ground.AnalyticRadius = AnalyticGroundRadius;
	if (!bAnalyticGround && GroundDistance < EdgeProbeHeight && CVarFlightAnalyticGround.GetValueOnGameThread() != 0)
	{
		const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
		const IAVPlanetSurface* Surface = Registry ? Registry->Get<IAVPlanetSurface>(Frames->GetActiveFrameId()) : nullptr;
		Ground.Edge = Surface && Surface->HasSolidSurface() ? Surface : nullptr;
	}

	// Skip contact work entirely when far above any ground.
	const bool bNearGround = GroundDistance < 50.0; // negative = below the analytic surface: still contacts
	AV::Flight::Step(Spec, Controls, Env, bNearGround ? &Ground : nullptr, StepSeconds, Sim, &LastDiag);
	if (Sim.Phase == AV::Flight::FlightPhase::Crashed && PrevSim.Phase != AV::Flight::FlightPhase::Crashed)
	{
		UE_LOG(LogAVFlight, Log, TEXT("%s crashed on the ground: %.1f m/s, sinking %.1f m/s, centre %.1f m above %s ground."), *GetOwner()->GetName(),
			PrevSim.Velocity.Length(), -AV::Dot(PrevSim.Velocity, PrevSim.Position.Normalized()), GroundDistance,
			bAnalyticGround ? TEXT("not yet loaded") : TEXT("loaded"));
	}

	// Obstacles the contact rays could tunnel past at speed.
	const double Speed = Sim.Velocity.Length();
	if (Sim.Phase != AV::Flight::FlightPhase::Crashed && Speed > SweepMinSpeed)
	{
		const FVector From = Frames->FrameLocalToEngine(PrevSim.Position);
		const FVector To = Frames->FrameLocalToEngine(Sim.Position);
		FHitResult Hit;
		if (GetWorld()->SweepSingleByObjectType(Hit, From, To, FQuat::Identity, GroundObjects(),
			FCollisionShape::MakeSphere(ObstacleSweepRadius * AV::MetresToUU), Ground.Params) && !Hit.bStartPenetrating)
		{
			UE_LOG(LogAVFlight, Log, TEXT("%s hit %s at %.1f m/s"), *GetOwner()->GetName(), *GetNameSafe(Hit.GetActor()), Speed);
			Sim.Position = Frames->EngineToFrameLocal(Hit.Location);
			Sim.Phase = AV::Flight::FlightPhase::Crashed;
			Sim.Velocity = {};
			Sim.AngularVelocity = {};
			Sim.EngineSpool = 0.0;
		}
	}

	// Park when nobody is aboard and it has come to rest.
	if (!bPiloted && Sim.Phase == AV::Flight::FlightPhase::Grounded && AV::Flight::IsAtRest(Sim))
	{
		RestSeconds += static_cast<float>(StepSeconds);
		if (RestSeconds >= ParkAfterSeconds)
		{
			Sim.Phase = AV::Flight::FlightPhase::Parked;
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

void UAVFlightMovementComponent::EmitSurfaceTrails(const UAVFrameSubsystem& Frames)
{
	IAVSurfaceTrails* Trails = AV::FlightTrails::Get(this);
	if (!Trails || Sim.Phase == AV::Flight::FlightPhase::Crashed)
	{
		return;
	}
	const uint64 Key = uint64(GetOwner() ? GetOwner()->GetUniqueID() : GetUniqueID());
	if (Sim.WheelsOnGround > 0 || Sim.bHullContact)
	{
		AV::FlightTrails::EmitContacts(*Trails, Frames, Spec.Contacts, Sim.Contacts, Spec.NumContacts, Sim.Position, Sim.Orientation, Sim.Velocity, Key);
	}
	// Propeller slipstream along the ground behind the aircraft (grass streams back, dust).
	const double Height = GroundDistance;
	const double Density = Environment.AirDensity;
	if (Height < 12.0 && Sim.Air.Thrust > 200.0 && Density > 0.05)
	{
		constexpr double PropRadius = 0.95; // m
		const double Vi = FMath::Sqrt(Sim.Air.Thrust / (2.0 * Density * PI * PropRadius * PropRadius));
		const AV::DVec3 Up = Sim.Position.Normalized();
		const AV::DVec3 Fwd = Sim.Orientation.Rotate(AV::DVec3{1.0, 0.0, 0.0});
		const AV::DVec3 Ground = Sim.Position - Up * FMath::Max(0.0, Height) + Fwd * 1.5;
		const float Speed = float(1.2 * Vi * FMath::Clamp(1.0 - Height / 12.0, 0.0, 1.0));
		Trails->SetWashSource((Key << 6) | 63u, Frames.FrameLocalToEngine(Ground), AV::ToFVector(-Fwd), float(PropRadius), Speed);
	}
}

void UAVFlightMovementComponent::PlaceActor(float Alpha)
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

bool UAVFlightMovementComponent::IsLeftOnAnotherBody() const
{
	const AActor* Owner = GetOwner();
	const UAVFrameAnchorComponent* Anchor = Owner ? Owner->FindComponentByClass<UAVFrameAnchorComponent>() : nullptr;
	return Anchor && Anchor->IsAway();
}

void UAVFlightMovementComponent::TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction)
{
	Super::TickComponent(DeltaTime, TickType, ThisTickFunction);
	if (!bInitialised || IsLeftOnAnotherBody())
	{
		return;
	}
	const UAVUniversalClockSubsystem* Clock = UAVUniversalClockSubsystem::Get(this);
	PlaceActor(Clock ? static_cast<float>(Clock->GetInterpolationAlpha()) : 1.0f);
}
