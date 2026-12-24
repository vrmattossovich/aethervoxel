// Copyright AetherVoxel. All rights reserved.

#include "AVGravityMovementComponent.h"
#include "AVPlayerTuning.h"
#include "AVPlayerStats.h"
#include "AVCoreConversions.h"
#include "Contracts/AVEnvironmentQuery.h"
#include "Services/AVServiceRegistry.h"
#include "Pure/AVPlayerMath.h"
#include "Contracts/AVWaterQuery.h"
#include "Components/CapsuleComponent.h"
#include "Engine/World.h"
#include "GameFramework/Character.h"
#include "GameFramework/PhysicsVolume.h"

UAVGravityMovementComponent::UAVGravityMovementComponent()
{
	// The character owns facing; CMC must not rotate toward movement or controller.
	bOrientRotationToMovement = false;
	bUseControllerDesiredRotation = false;
	// Single-player baseline (decision 6 default). Custom gravity direction is not part of
	// CMC's saved-move prediction, so a multiplayer pass must add it to FSavedMove.
	bRunPhysicsWithNoController = true;
	NavAgentProps.bCanJump = true;
	NavAgentProps.bCanFly = true;
}

void UAVGravityMovementComponent::ApplyTuning(const UAVPlayerTuning& InTuning)
{
	Tuning = &InTuning;
	MaxWalkSpeed = InTuning.WalkSpeed;
	MaxAcceleration = InTuning.MaxAcceleration;
	BrakingDecelerationWalking = InTuning.BrakingDeceleration;
	GroundFriction = InTuning.GroundFriction;
	AirControl = InTuning.AirControl;
	SetWalkableFloorAngle(InTuning.WalkableFloorAngle);
	MaxStepHeight = InTuning.MaxStepHeight;
	JumpZVelocity = InTuning.JumpVelocity;
	MaxFlySpeed = InTuning.ThrusterMaxSpeed;
	BrakingDecelerationFlying = InTuning.ThrusterBraking;
	MaxCustomMovementSpeed = InTuning.LadderClimbSpeed;
}

void UAVGravityMovementComponent::TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction)
{
	{
		AV_SCOPE_CYCLE(STAT_AV_PlayerGravity, AetherVoxel_PlayerGravity);
		RefreshGravity();
		RefreshWater();
		ClimbCooldown = FMath::Max(0.0f, ClimbCooldown - DeltaTime);
		UpdateSwimMode();
	}
	Super::TickComponent(DeltaTime, TickType, ThisTickFunction);
}

void UAVGravityMovementComponent::RefreshWater()
{
	WaterAtEye = FAVWaterSample();
	if (!UpdatedComponent)
	{
		return;
	}
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	const IAVWaterQuery* Water = Registry ? Registry->Get<IAVWaterQuery>() : nullptr;
	if (!Water)
	{
		return;
	}
	const FVector Eye = UpdatedComponent->GetComponentLocation() + UpdatedComponent->GetUpVector() * EyeHeight;
	WaterAtEye = Water->QueryWater(Eye);
}

void UAVGravityMovementComponent::UpdateSwimMode()
{
	if (!UpdatedComponent || !CharacterOwner || MovementMode == MOVE_None || MovementMode == MOVE_Flying || IsOnLadder())
	{
		return;
	}
	const bool bSwimming = IsSwimming();
	if (!WaterAtEye.bHasWater)
	{
		WadeDepth = 0.0;
		if (bSwimming)
		{
			SetMovementMode(MOVE_Falling);
		}
		return;
	}
	const float HalfHeight = CharacterOwner->GetCapsuleComponent()->GetScaledCapsuleHalfHeight();
	// How deep the water stands over the soles: eye depth plus the eye's height above them.
	const double Wade = WaterAtEye.Depth + (EyeHeight + HalfHeight) * 0.01;
	WadeDepth = FMath::Max(Wade, 0.0);
	const AV::Water::SwimModeParams Params = Tuning ? Tuning->MakeSwimModeParams() : AV::Water::SwimModeParams();

	bool bFloor = IsMovingOnGround();
	if (bSwimming && Wade >= 0.0 && Wade < Params.ExitWadeDepth)
	{
		FFindFloorResult Floor;
		FindFloor(UpdatedComponent->GetComponentLocation(), Floor, false);
		bFloor = Floor.IsWalkableFloor() && Floor.GetDistanceToFloor() < 2.0f * MAX_FLOOR_DIST;
	}
	if (!bSwimming && ClimbCooldown > 0.0f)
	{
		return; // just hopped out onto a bank: do not fall straight back into swimming
	}
	const bool bWant = AV::Water::ShouldSwim(bSwimming, Wade, bFloor, Params);
	if (bWant && !bSwimming)
	{
		SetMovementMode(MOVE_Custom, AVPlayerMove::Swim);
	}
	else if (!bWant && bSwimming)
	{
		SetMovementMode(bFloor ? MOVE_Walking : MOVE_Falling);
	}
}

void UAVGravityMovementComponent::RefreshEnvironment()
{
	if (!UpdatedComponent)
	{
		return;
	}
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	const IAVEnvironmentQuery* Query = Registry ? Registry->Get<IAVEnvironmentQuery>() : nullptr;
	if (Query)
	{
		Environment = Query->QueryEnvironment(UpdatedComponent->GetComponentLocation());
		return;
	}
	// No AetherVoxel environment in this world (plain test maps): behave like a stock character
	// on flat ground under world gravity, sea-level air.
	Environment = FAVEnvironmentSample();
	Environment.Gravity = FVector(0.0, 0.0, UMovementComponent::GetGravityZ());
	Environment.AirDensity = 1.225;
	Environment.Pressure = 101325.0;
	Environment.Temperature = 288.15;
}

void UAVGravityMovementComponent::PushGravityOverride(UObject* Source, FVector GravityCmPerS2, int32 Priority)
{
	if (!Source)
	{
		return;
	}
	PopGravityOverride(Source);
	GravityOverrides.Add({Source, GravityCmPerS2, Priority});
}

void UAVGravityMovementComponent::PopGravityOverride(UObject* Source)
{
	GravityOverrides.RemoveAll([Source](const FGravityOverride& O) { return !O.Source.IsValid() || O.Source.Get() == Source; });
}

void UAVGravityMovementComponent::RefreshGravity()
{
	RefreshEnvironment();

	GravityOverrides.RemoveAll([](const FGravityOverride& O) { return !O.Source.IsValid(); });
	const FGravityOverride* Best = nullptr;
	for (const FGravityOverride& O : GravityOverrides)
	{
		if (!Best || O.Priority > Best->Priority)
		{
			Best = &O;
		}
	}
	EffectiveGravity = Best ? Best->Gravity : Environment.Gravity;

	// CMC takes direction and magnitude separately: magnitude = |world gravity| * GravityScale.
	const double Magnitude = EffectiveGravity.Size();
	if (Magnitude > UE_KINDA_SMALL_NUMBER)
	{
		SetGravityDirection(EffectiveGravity / Magnitude);
	}
	const double WorldMagnitude = FMath::Abs(UMovementComponent::GetGravityZ());
	ensureMsgf(WorldMagnitude > 1.0, TEXT("AVPlayer needs non-zero world gravity to scale from; check World Settings."));
	GravityScale = WorldMagnitude > 1.0 ? static_cast<float>(Magnitude / WorldMagnitude) : 0.0f;
}

float UAVGravityMovementComponent::GetMaxSpeed() const
{
	// Wading: the water over the soles slows the stride (no drag here before PR 34: 4.2 m/s
	// through 1.1 m of water on Kanpeki).
	const float Wading = IsMovingOnGround() ? float(AV::Water::WadeSpeedFactor(WadeDepth)) * GroundSpeedFactor : 1.0f;
	if (Tuning && bSprinting && (IsMovingOnGround() || IsFalling()))
	{
		return Tuning->RunSpeed * Wading;
	}
	return Super::GetMaxSpeed() * Wading;
}

float UAVGravityMovementComponent::GetMaxAcceleration() const
{
	const float Base = Super::GetMaxAcceleration();
	if (!Tuning)
	{
		return Base;
	}
	if (MovementMode == MOVE_Flying)
	{
		return Tuning->ThrusterAcceleration;
	}
	if (IsSwimming())
	{
		return Base; // only the direction and size of the input are used (StepSwim sets the thrust)
	}
	if (!IsMovingOnGround())
	{
		return Base;
	}
	const float SpeedFraction = static_cast<float>(Velocity.Size()) / FMath::Max(GetMaxSpeed(), 1.0f);
	float Scale = UAVPlayerTuning::EvalCurve(Tuning->AccelerationBySpeed, SpeedFraction, 1.0f);
	if ((Velocity | Acceleration) < 0.0)
	{
		Scale *= Tuning->ReversalAccelerationScale;
	}
	return Base * Scale;
}

void UAVGravityMovementComponent::PhysicsRotation(float DeltaTime)
{
	if (!bHasDesiredBodyRotation || !UpdatedComponent || MovementMode == MOVE_None)
	{
		return;
	}
	if (UpdatedComponent->GetComponentQuat().Equals(DesiredBodyRotation, 1e-7))
	{
		return;
	}
	// Up changes by microradians per tick on a 500 km world; heading changes come from look
	// input. Neither needs a sweep (the capsule is symmetric about its up axis).
	MoveUpdatedComponent(FVector::ZeroVector, DesiredBodyRotation, /*bSweep*/ false);
}

// --- Ladder ----------------------------------------------------------------------------------

void UAVGravityMovementComponent::BeginLadder(const FVector& Bottom, const FVector& Top, const FVector& OutwardNormal)
{
	LadderBottom = Bottom;
	LadderTop = Top;
	LadderOutward = OutwardNormal.GetSafeNormal();
	LadderInput = 0.0f;
	Velocity = FVector::ZeroVector;
	SetMovementMode(MOVE_Custom, AVPlayerMove::Ladder);
}

void UAVGravityMovementComponent::EndLadder(bool bJumpOff)
{
	if (!IsOnLadder())
	{
		return;
	}
	SetMovementMode(MOVE_Falling);
	if (bJumpOff)
	{
		Velocity = LadderOutward * 300.0 - GetGravityDirection() * 200.0;
	}
}

void UAVGravityMovementComponent::PhysCustom(float DeltaTime, int32 Iterations)
{
	if (CustomMovementMode == AVPlayerMove::Ladder)
	{
		PhysLadder(DeltaTime, Iterations);
		return;
	}
	if (CustomMovementMode == AVPlayerMove::Swim)
	{
		PhysSwim(DeltaTime, Iterations);
		return;
	}
	Super::PhysCustom(DeltaTime, Iterations);
}

// --- Swim ------------------------------------------------------------------------------------

void UAVGravityMovementComponent::PhysSwim(float DeltaTime, int32 Iterations)
{
	if (DeltaTime < MIN_TICK_TIME || !UpdatedComponent)
	{
		return;
	}
	if (!WaterAtEye.bHasWater)
	{
		SetMovementMode(MOVE_Falling);
		StartNewPhysics(DeltaTime, Iterations);
		return;
	}

	const AV::Water::DiverParams Diver = Tuning ? Tuning->MakeDiverParams() : AV::Water::DiverParams();
	AV::Water::SwimEnvironment Env;
	Env.Gravity = AV::ToDVec(EffectiveGravity) * 0.01;
	Env.Up = AV::ToDVec(WaterAtEye.Up);
	Env.EyeDepth = WaterAtEye.Depth;
	Env.SurfaceVerticalSpeed = WaterAtEye.SurfaceVerticalSpeed;
	Env.SurfaceVerticalAccel = WaterAtEye.SurfaceVerticalAccel;
	Env.SampleTime = DeltaTime; // RefreshWater sampled after the world clock advanced: the step's end
	Env.Density = WaterAtEye.Density;
	Env.SurfacePressure = Environment.Pressure > 0.0 ? Environment.Pressure : 101325.0;

	// Input arrives as CMC acceleration (direction x input size x max acceleration).
	AV::Water::SwimInput In;
	In.Wish = AV::ToDVec(Acceleration / FMath::Max(GetMaxAcceleration(), 1.0f));
	In.bSprint = bSprinting;

	const AV::DVec3 NewV = AV::Water::StepSwim(Diver, Env, In, AV::ToDVec(Velocity) * 0.01, DeltaTime, &SwimForces);
	Velocity = AV::ToFVector(NewV) * 100.0;

	const FVector OldLocation = UpdatedComponent->GetComponentLocation();
	// The path the sub-steps took, not the final velocity x DeltaTime (far off over a long frame).
	const FVector Delta = AV::ToFVector(SwimForces.Displacement) * 100.0;
	FHitResult Hit(1.0f);
	SafeMoveUpdatedComponent(Delta, UpdatedComponent->GetComponentQuat(), true, Hit);
	if (Hit.IsValidBlockingHit())
	{
		const FVector Up = WaterAtEye.Up;
		const FVector Forward = Acceleration - Up * (Acceleration | Up);
		if (ClimbCooldown <= 0.0f && WaterAtEye.Depth < 0.6 && Forward.SizeSquared() > 1.0 && (Hit.ImpactNormal | Up) < 0.5
			&& TryClimbOutOfWater(Forward.GetSafeNormal()))
		{
			return;
		}
		HandleImpact(Hit, DeltaTime, Delta);
		SlideAlongSurface(Delta, 1.0f - Hit.Time, Hit.Normal, Hit, true);
	}
	// Velocity is what actually happened, so pushing into a wall or the bed builds nothing up.
	// In open water keep the step's end velocity (the average over a long frame lags the swell).
	if (!bJustTeleported && Hit.IsValidBlockingHit())
	{
		Velocity = (UpdatedComponent->GetComponentLocation() - OldLocation) / DeltaTime;
	}
}

bool UAVGravityMovementComponent::TryClimbOutOfWater(const FVector& Forward)
{
	if (!CharacterOwner || !GetWorld())
	{
		return false;
	}
	const UCapsuleComponent* Capsule = CharacterOwner->GetCapsuleComponent();
	const float Radius = Capsule->GetScaledCapsuleRadius();
	const float HalfHeight = Capsule->GetScaledCapsuleHalfHeight();
	const FVector Up = WaterAtEye.Up;
	const FVector Loc = UpdatedComponent->GetComponentLocation();
	const FQuat Rot = UpdatedComponent->GetComponentQuat();
	const float MaxLedge = Tuning ? Tuning->SwimLedgeClimbHeight : 110.0f;

	// Soles relative to the water surface (cm, negative while swimming).
	const double SolesAbove = ((Loc - Up * HalfHeight) - WaterAtEye.SurfacePosition) | Up;
	const double Raise = MaxLedge + 10.0 - SolesAbove;
	if (Raise <= 0.0)
	{
		return false;
	}

	FCollisionQueryParams Query(SCENE_QUERY_STAT(AVSwimClimb), false, CharacterOwner);
	FCollisionResponseParams Response;
	InitCollisionParams(Query, Response);
	const ECollisionChannel Channel = UpdatedComponent->GetCollisionObjectType();
	const FCollisionShape Shape = FCollisionShape::MakeCapsule(Radius, HalfHeight);
	FHitResult Probe;

	// Room to rise, room to move over the bank, and a walkable top to land on.
	const FVector Lifted = Loc + Up * Raise;
	if (GetWorld()->SweepSingleByChannel(Probe, Loc, Lifted, Rot, Channel, Shape, Query, Response))
	{
		return false;
	}
	const FVector Over = Lifted + Forward * (Radius + 30.0f);
	if (GetWorld()->SweepSingleByChannel(Probe, Lifted, Over, Rot, Channel, Shape, Query, Response))
	{
		return false;
	}
	FHitResult Down;
	if (!GetWorld()->SweepSingleByChannel(Down, Over, Over - Up * (Raise + 20.0), Rot, Channel, Shape, Query, Response))
	{
		return false;
	}
	if ((Down.ImpactNormal | Up) < GetWalkableFloorZ())
	{
		return false;
	}
	const double LedgeAboveWater = ((Down.Location - Up * HalfHeight) - WaterAtEye.SurfacePosition) | Up;
	if (LedgeAboveWater > MaxLedge)
	{
		return false;
	}
	// A pull-and-hop: rise from where the soles are now to the top of the bank.
	const double Rise = (LedgeAboveWater - SolesAbove) * 0.01;
	const double Speed = AV::Water::LedgeClimbSpeed(Rise, EffectiveGravity.Size() * 0.01, Rise + 1.0, 0.2);
	if (Speed <= 0.0)
	{
		return false;
	}
	Velocity = Up * (Speed * 100.0) + Forward * 220.0;
	SetMovementMode(MOVE_Falling);
	ClimbCooldown = 0.8f;
	return true;
}

void UAVGravityMovementComponent::PhysLadder(float DeltaTime, int32 Iterations)
{
	if (DeltaTime < MIN_TICK_TIME || !UpdatedComponent)
	{
		return;
	}

	const FVector Pos = UpdatedComponent->GetComponentLocation();
	const FVector Rail = LadderTop - LadderBottom;
	const FVector Axis = Rail.GetSafeNormal();
	const double T = AV::Player::SegmentParameter(AV::ToDVec(LadderBottom), AV::ToDVec(LadderTop), AV::ToDVec(Pos));

	if (T >= 1.0 && LadderInput > 0.0f)
	{
		// Climbed past the top: step up and over onto the ledge behind the ladder.
		SetMovementMode(MOVE_Falling);
		Velocity = -GetGravityDirection() * 250.0 - LadderOutward * 250.0;
		StartNewPhysics(DeltaTime, Iterations);
		return;
	}
	if (T <= 0.0 && LadderInput < 0.0f)
	{
		// Reached the bottom: let go and stand.
		SetMovementMode(MOVE_Falling);
		Velocity = FVector::ZeroVector;
		StartNewPhysics(DeltaTime, Iterations);
		return;
	}

	// Climb along the rail and pull gently back onto it laterally.
	const FVector OnRail = LadderBottom + Rail * FMath::Clamp(T, 0.0, 1.0);
	FVector Lateral = OnRail - Pos;
	Lateral -= Axis * (Lateral | Axis);
	const FVector Pull = (Lateral / DeltaTime * 0.5).GetClampedToMaxSize(200.0);
	Velocity = Axis * (LadderInput * GetMaxSpeed()) + Pull;

	const FVector Delta = Velocity * DeltaTime;
	FHitResult Hit(1.0f);
	SafeMoveUpdatedComponent(Delta, UpdatedComponent->GetComponentQuat(), true, Hit);
	if (Hit.Time < 1.0f)
	{
		SlideAlongSurface(Delta, 1.0f - Hit.Time, Hit.Normal, Hit, true);
	}
}
