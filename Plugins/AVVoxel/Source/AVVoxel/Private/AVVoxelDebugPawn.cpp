// Copyright AetherVoxel. All rights reserved.

#include "AVVoxelDebugPawn.h"
#include "AVVoxelWorldSubsystem.h"
#include "Frames/AVFrameAnchorComponent.h"
#include "Frames/AVFrameSubsystem.h"
#include "Services/AVServiceRegistry.h"
#include "GameFramework/FloatingPawnMovement.h"

AAVVoxelDebugPawn::AAVVoxelDebugPawn()
{
	PrimaryActorTick.bCanEverTick = true;
	FrameAnchor = CreateDefaultSubobject<UAVFrameAnchorComponent>(TEXT("FrameAnchor"));
	FrameAnchor->bIsFocus = true;
}

void AAVVoxelDebugPawn::BeginPlay()
{
	Super::BeginPlay();
	if (UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this))
	{
		Registry->Register<IAVStreamingFocus>(this, GetFName());
	}
}

void AAVVoxelDebugPawn::EndPlay(const EEndPlayReason::Type Reason)
{
	if (UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this))
	{
		Registry->Unregister<IAVStreamingFocus>(this, GetFName());
	}
	Super::EndPlay(Reason);
}

FAVStreamingFocusInfo AAVVoxelDebugPawn::GetStreamingFocus() const
{
	FAVStreamingFocusInfo F;
	F.EnginePosition = GetActorLocation();
	F.Velocity = GetVelocity();
	F.LookAheadSeconds = 2.0f; // fast free flight: stream ahead like an aircraft
	F.Priority = 1.0f;
	F.bNeedsCollision = true;
	return F;
}

void AAVVoxelDebugPawn::Tick(float DeltaSeconds)
{
	Super::Tick(DeltaSeconds);
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const UAVVoxelWorldSubsystem* Voxel = UAVVoxelWorldSubsystem::Get(this);
	UFloatingPawnMovement* Move = Cast<UFloatingPawnMovement>(GetMovementComponent());
	if (!Frames || !Move)
	{
		return;
	}
	double Altitude = 1000.0;
	if (const AV::Voxel::CubeSphereLattice* L = Voxel ? Voxel->GetLattice() : nullptr)
	{
		Altitude = FMath::Max(Frames->EngineToFrameLocal(GetActorLocation()).Length() - L->MeanRadius, 1.0);
	}
	const double Speed = FMath::Clamp(Altitude * SpeedPerMetre, double(MinSpeed), double(MaxSpeed));
	Move->MaxSpeed = float(Speed * 100.0);
	Move->Acceleration = Move->MaxSpeed * 4.0f;
	Move->Deceleration = Move->MaxSpeed * 8.0f;
}
