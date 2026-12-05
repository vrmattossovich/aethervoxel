// Copyright AetherVoxel. All rights reserved.

#include "AVGravityMovementComponent.h"
#include "AVPlayerTuning.h"
#include "AVPlayerStats.h"
#include "AVCoreConversions.h"
#include "Contracts/AVEnvironmentQuery.h"
#include "Services/AVServiceRegistry.h"
#include "Pure/AVPlayerMath.h"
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
	}
	Super::TickComponent(DeltaTime, TickType, ThisTickFunction);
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
	if (Tuning && bSprinting && (IsMovingOnGround() || IsFalling()))
	{
		return Tuning->RunSpeed;
	}
	return Super::GetMaxSpeed();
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
	Super::PhysCustom(DeltaTime, Iterations);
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
