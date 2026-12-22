// Copyright AetherVoxel. All rights reserved.

#include "Frames/AVFrameAnchorComponent.h"
#include "Frames/AVFrameSubsystem.h"
#include "Components/PrimitiveComponent.h"
#include "GameFramework/Actor.h"
#include "GameFramework/MovementComponent.h"

UAVFrameAnchorComponent::UAVFrameAnchorComponent()
{
	PrimaryComponentTick.bCanEverTick = false;
}

void UAVFrameAnchorComponent::BeginPlay()
{
	Super::BeginPlay();
	if (UAVFrameSubsystem* Frames = GetWorld()->GetSubsystem<UAVFrameSubsystem>())
	{
		BodyId = Frames->GetActiveFrameId();
		Frames->RegisterAnchor(this);
	}
}

void UAVFrameAnchorComponent::Leave(const AV::DVec3& InBodyLocalPosition, const AV::DQuat& InBodyLocalRotation)
{
	BodyLocalPosition = InBodyLocalPosition;
	BodyLocalRotation = InBodyLocalRotation;
	bAway = true;
	if (AActor* Owner = GetOwner())
	{
		Owner->SetActorHiddenInGame(true);
		Owner->SetActorEnableCollision(false);
		Owner->SetActorTickEnabled(false);
		if (UMovementComponent* Move = Owner->FindComponentByClass<UMovementComponent>())
		{
			Move->Velocity = FVector::ZeroVector;
		}
	}
}

void UAVFrameAnchorComponent::Return(const FVector& EnginePosition, const FQuat& EngineRotation)
{
	bAway = false;
	if (AActor* Owner = GetOwner())
	{
		ApplyEngineState(EnginePosition, EngineRotation, FVector::ZeroVector, FVector::ZeroVector);
		Owner->SetActorHiddenInGame(false);
		Owner->SetActorEnableCollision(true);
		Owner->SetActorTickEnabled(true);
	}
}

void UAVFrameAnchorComponent::EndPlay(const EEndPlayReason::Type Reason)
{
	if (UAVFrameSubsystem* Frames = GetWorld() ? GetWorld()->GetSubsystem<UAVFrameSubsystem>() : nullptr)
	{
		Frames->UnregisterAnchor(this);
	}
	Super::EndPlay(Reason);
}

static UPrimitiveComponent* SimulatingRoot(const AActor* Owner)
{
	UPrimitiveComponent* Root = Owner ? Cast<UPrimitiveComponent>(Owner->GetRootComponent()) : nullptr;
	return (Root && Root->IsSimulatingPhysics()) ? Root : nullptr;
}

FVector UAVFrameAnchorComponent::GetEngineVelocity() const
{
	const AActor* Owner = GetOwner();
	if (const UPrimitiveComponent* Root = SimulatingRoot(Owner))
	{
		return Root->GetPhysicsLinearVelocity();
	}
	if (const UMovementComponent* Move = Owner ? Owner->FindComponentByClass<UMovementComponent>() : nullptr)
	{
		return Move->Velocity;
	}
	return Owner ? Owner->GetVelocity() : FVector::ZeroVector;
}

FVector UAVFrameAnchorComponent::GetEngineAngularVelocityRad() const
{
	const UPrimitiveComponent* Root = SimulatingRoot(GetOwner());
	return Root ? Root->GetPhysicsAngularVelocityInRadians() : FVector::ZeroVector;
}

void UAVFrameAnchorComponent::ApplyEngineState(const FVector& Position, const FQuat& Rotation, const FVector& Velocity, const FVector& AngularVelocityRad)
{
	AActor* Owner = GetOwner();
	if (!Owner)
	{
		return;
	}
	Owner->SetActorLocationAndRotation(Position, Rotation, false, nullptr, ETeleportType::TeleportPhysics);
	if (UPrimitiveComponent* Root = SimulatingRoot(Owner))
	{
		Root->SetPhysicsLinearVelocity(Velocity);
		Root->SetPhysicsAngularVelocityInRadians(AngularVelocityRad);
	}
	else if (UMovementComponent* Move = Owner->FindComponentByClass<UMovementComponent>())
	{
		Move->Velocity = Velocity;
	}
}
