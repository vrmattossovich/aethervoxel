// Copyright AetherVoxel. All rights reserved.
//
// IAVCockpitDisplayHost — a vehicle that has room for avionics. The vehicle (AVFlight's aircraft
// today) owns the airframe and knows where its panel is; AVUI owns what is drawn there. The host
// registers itself in UAVServiceRegistry under its own name at BeginPlay:
//
//   Registry->Register<IAVCockpitDisplayHost>(this, GetFName());
//
// AVUI then asks for the mounts, attaches its glass displays and radio head to them, and hands
// back the clickable bezel keys and knobs it created so the pilot's view trace can focus them.
// A host that has its own fallback gauges hides them while external instruments are attached.
//
// Mount convention: RelativeTransform is relative to Parent, in engine units (cm). The display
// face is the mount's YZ plane and faces +X, towards the pilot (the side a UWidgetComponent or
// UTextRenderComponent is readable from). Seen by the pilot, right is the mount's -Y and up is
// +Z. SizeCm is the usable glass (width, height); the bezel may extend beyond it.
//
// Contract: game thread.

#pragma once

#include "CoreMinimal.h"
#include "UObject/Interface.h"
#include "Components/SceneComponent.h"
#include "AVCockpitDisplays.generated.h"

class UPrimitiveComponent;

namespace AV::CockpitDisplayRole
{
	/** Primary flight display: attitude, speed, altitude, heading, vertical speed. */
	inline const FName Primary(TEXT("PFD"));
	/** Multi-function display: orbit, navigation and systems pages. */
	inline const FName MultiFunction(TEXT("MFD"));
	/** Radio head: the 432 Hz receiver's display and knobs. */
	inline const FName Radio(TEXT("Radio"));
}

USTRUCT(BlueprintType)
struct AVCORE_API FAVCockpitDisplayMount
{
	GENERATED_BODY()

	/** One of AV::CockpitDisplayRole. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Cockpit") FName Role;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Cockpit") TWeakObjectPtr<USceneComponent> Parent;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Cockpit") FTransform RelativeTransform;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Cockpit") FVector2D SizeCm = FVector2D::ZeroVector;
};

UINTERFACE(MinimalAPI, meta = (CannotImplementInterfaceInBlueprint))
class UAVCockpitDisplayHost : public UInterface
{
	GENERATED_BODY()
};

class AVCORE_API IAVCockpitDisplayHost
{
	GENERATED_BODY()

public:
	virtual void GetCockpitDisplayMounts(TArray<FAVCockpitDisplayMount>& Out) const = 0;

	/** True while a player sits in this cockpit (avionics powered, IAVCockpitBus registered). */
	virtual bool IsCockpitOccupied() const = 0;

	/** External instruments are attached (true) or gone (false): hide or restore fallback gauges. */
	virtual void SetExternalInstrumentsActive(bool bActive) = 0;

	/**
	 * A clickable control (implements IAVInteractable) that AVUI placed on this cockpit. The host
	 * includes it in the pilot's focus trace and sends it Interact on click.
	 */
	virtual void AddCockpitInteractable(UPrimitiveComponent* Control) = 0;
	virtual void RemoveCockpitInteractable(UPrimitiveComponent* Control) = 0;
};
