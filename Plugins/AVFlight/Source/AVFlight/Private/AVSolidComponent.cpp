// Copyright AetherVoxel. All rights reserved.

#include "AVSolidComponent.h"

#include "AVFlightModule.h"
#include "Engine/CollisionProfile.h"
#include "Engine/World.h"
#include "GameFramework/Pawn.h"
#include "GameFramework/PlayerController.h"
#include "PhysicsEngine/BodySetup.h"

UAVSolidComponent::UAVSolidComponent(const FObjectInitializer& ObjectInitializer)
	: Super(ObjectInitializer)
{
	PrimaryComponentTick.bCanEverTick = false;
	Mobility = EComponentMobility::Movable;
	SetGenerateOverlapEvents(false);
	SetCanEverAffectNavigation(false);
	bHiddenInGame = true;
	CastShadow = false;
	bVisibleInRayTracing = false;
}

void UAVSolidComponent::MakeHull()
{
	SetCollisionProfileName(UCollisionProfile::BlockAllDynamic_ProfileName);
	SetCollisionResponseToChannel(ECC_Visibility, ECR_Ignore);
	SetCollisionResponseToChannel(ECC_Camera, ECR_Ignore);
}

void UAVSolidComponent::MakeWalkerBlock()
{
	SetCollisionObjectType(ECC_Vehicle);
	SetCollisionResponseToAllChannels(ECR_Ignore);
	SetCollisionResponseToChannel(ECC_Pawn, ECR_Block);
	SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics);
}

void UAVSolidComponent::Reset()
{
	if (!Body)
	{
		Body = NewObject<UBodySetup>(this, NAME_None, RF_Transient);
		Body->CollisionTraceFlag = CTF_UseSimpleAsComplex;
		Body->bNeverNeedsCookedCollisionData = true;
	}
	Body->AggGeom.BoxElems.Reset();
	Extent = FBox(ForceInit);
}

void UAVSolidComponent::AddPrism(int32 Axis, double Radius, double Lo, double Hi, int32 Boxes)
{
	if (!Body || Radius <= 0.0 || Hi <= Lo || Boxes < 1)
	{
		return;
	}
	const double Width = Boxes > 1 ? Radius * FMath::Tan(UE_DOUBLE_PI / (2.0 * Boxes)) : Radius;
	const FVector Along = Axis == 0 ? FVector::ForwardVector : FVector::UpVector;
	const FVector Centre = Along * (0.5 * (Lo + Hi));
	for (int32 I = 0; I < Boxes; ++I)
	{
		FKBoxElem Box;
		// Full sizes, before the turn.
		Box.X = float(Axis == 0 ? Hi - Lo : 2.0 * Radius);
		Box.Y = float(Axis == 0 ? 2.0 * Radius : 2.0 * Width);
		Box.Z = float(Axis == 0 ? 2.0 * Width : Hi - Lo);
		Box.Center = Centre;
		Box.Rotation = FQuat(Along, UE_DOUBLE_PI * I / Boxes).Rotator();
		Body->AggGeom.BoxElems.Add(Box);
	}
	const double Corner = FMath::Sqrt(Radius * Radius + Width * Width);
	const FVector Half = Axis == 0 ? FVector(0.5 * (Hi - Lo), Corner, Corner) : FVector(Corner, Corner, 0.5 * (Hi - Lo));
	Extent += FBox(Centre - Half, Centre + Half);
	PrismAxis = Axis;
	PrismCorner = Corner;
	PrismLo = Lo;
	PrismHi = Hi;
}

void UAVSolidComponent::Finish()
{
	UpdateBounds();
	if (IsRegistered())
	{
		RecreatePhysicsState();
	}
}

void UAVSolidComponent::Raise(bool bUp, const AActor* Occupant)
{
	if ((GetCollisionEnabled() != ECollisionEnabled::NoCollision) == bUp)
	{
		return;
	}
	const APlayerController* PC = bUp && GetWorld() ? GetWorld()->GetFirstPlayerController() : nullptr;
	APawn* Player = PC ? PC->GetPawn() : nullptr;
	if (Player && Player != GetOwner() && Player != Occupant && Player->GetActorEnableCollision())
	{
		const FTransform& Frame = GetComponentTransform();
		const FVector At = Frame.InverseTransformPosition(Player->GetActorLocation());
		const double Along = PrismAxis == 0 ? At.X : At.Z;
		const FVector2D Across = PrismAxis == 0 ? FVector2D(At.Y, At.Z) : FVector2D(At.X, At.Y);
		float PawnRadius = 0.0f, PawnHalfHeight = 0.0f;
		Player->GetSimpleCollisionCylinder(PawnRadius, PawnHalfHeight);
		if (Across.Size() < PrismCorner + PawnRadius && Along > PrismLo - PawnHalfHeight && Along < PrismHi + PawnHalfHeight)
		{
			const FVector2D Out = (Across.Size() > 10.0 ? Across.GetSafeNormal() : FVector2D(1.0, 0.0)) * (PrismCorner + PawnRadius + 15.0);
			bool bMoved = false;
			for (const double Lift : {30.0, 100.0, 200.0}) // the ground may rise that way
			{
				const double Height = Along + Lift;
				const FVector Beside = PrismAxis == 0 ? FVector(Height, Out.X, Out.Y) : FVector(Out.X, Out.Y, Height);
				if (Player->TeleportTo(Frame.TransformPosition(Beside), Player->GetActorRotation()))
				{
					bMoved = true;
					break;
				}
			}
			if (!bMoved)
			{
				return;
			}
			UE_LOG(LogAVFlight, Log, TEXT("%s: set the player down beside it."), *GetNameSafe(GetOwner()));
		}
	}
	SetCollisionEnabled(bUp ? ECollisionEnabled::QueryAndPhysics : ECollisionEnabled::NoCollision);
}

FBoxSphereBounds UAVSolidComponent::CalcBounds(const FTransform& LocalToWorld) const
{
	return Extent.IsValid ? FBoxSphereBounds(Extent).TransformBy(LocalToWorld) : FBoxSphereBounds(LocalToWorld.GetLocation(), FVector::ZeroVector, 0.0);
}
