// Copyright AetherVoxel. All rights reserved.
//
// UAVSolidComponent — an invisible collision shape put together from boxes, for the generated vehicles.
//
// Boxes need no cooking while the game runs, and one component is one physics body however many it holds.
// Two uses: the hull itself, solid to everything, and a wider walker block that stops only pawns, a metre
// outside the outermost part of a standing craft, so nobody ends up looking at it from underneath.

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

	/**
	 * A walker block goes up when its craft stands and away when it leaves; call every frame. If the player is
	 * inside as it goes up they are set down beside it; without room there it stays open and tries again.
	 */
	void Raise(bool bUp, const AActor* Occupant);

	virtual UBodySetup* GetBodySetup() override { return Body; }
	virtual FBoxSphereBounds CalcBounds(const FTransform& LocalToWorld) const override;

private:
	UPROPERTY(Transient) TObjectPtr<UBodySetup> Body;
	FBox Extent = FBox(ForceInit);
	// The last prism, for Raise.
	int32 PrismAxis = 2;
	double PrismCorner = 0.0, PrismLo = 0.0, PrismHi = 0.0;
};
