// Copyright AetherVoxel. All rights reserved.
//
// UAVSolidComponent — an invisible collision shape put together from boxes, for the generated vehicles.
//
// Their hulls are procedural meshes with a convex collision shape that has to be cooked while the game
// runs. On the test PC a player walked straight through one, so what must stop somebody is made of boxes
// instead: they need no cooking, and one component is one physics body however many boxes it holds.

#pragma once

#include "CoreMinimal.h"
#include "Components/PrimitiveComponent.h"
#include "AVSolidComponent.generated.h"

class UBodySetup;

UCLASS()
class AVFLIGHT_API UAVSolidComponent : public UPrimitiveComponent
{
	GENERATED_BODY()

public:
	UAVSolidComponent(const FObjectInitializer& ObjectInitializer);

	/** Solid to everything physical, but not to view and camera traces: the pilot sits inside and works the controls. */
	void MakeHull();
	/** Solid to pawns only, and of a type that ground traces and landing legs don't look for. */
	void MakeWalkerBlock();

	/** Take all boxes away. Follow with AddPrism calls and one Finish. */
	void Reset();
	/**
	 * A round-ish prism about the component's X (Axis 0) or Z (Axis 2) axis, from Lo to Hi along it: Boxes long
	 * boxes turned evenly, whose flats lie at Radius (4 boxes: corners 8 % farther out, 8 boxes: 2 %). Centimetres.
	 */
	void AddPrism(int32 Axis, double Radius, double Lo, double Hi, int32 Boxes);
	/** Puts the boxes into the physics scene. */
	void Finish();

	virtual UBodySetup* GetBodySetup() override { return Body; }
	virtual FBoxSphereBounds CalcBounds(const FTransform& LocalToWorld) const override;

private:
	UPROPERTY(Transient) TObjectPtr<UBodySetup> Body;
	FBox Extent = FBox(ForceInit);
};
