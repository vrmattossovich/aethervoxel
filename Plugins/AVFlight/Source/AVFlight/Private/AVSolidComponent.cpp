// Copyright AetherVoxel. All rights reserved.

#include "AVSolidComponent.h"

#include "Engine/CollisionProfile.h"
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
}

void UAVSolidComponent::Finish()
{
	UpdateBounds();
	if (IsRegistered())
	{
		RecreatePhysicsState();
	}
}

FBoxSphereBounds UAVSolidComponent::CalcBounds(const FTransform& LocalToWorld) const
{
	return Extent.IsValid ? FBoxSphereBounds(Extent).TransformBy(LocalToWorld) : FBoxSphereBounds(LocalToWorld.GetLocation(), FVector::ZeroVector, 0.0);
}
