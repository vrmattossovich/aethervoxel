// Copyright AetherVoxel. All rights reserved.
//
// UAVCockpitKeyComponent — a physical key or knob that AVUI mounts on a cockpit bezel: the MFD
// page keys and the radio head's knobs and keys. It is an IAVInteractable, handed to the vehicle
// through IAVCockpitDisplayHost::AddCockpitInteractable, so the pilot clicks it exactly like the
// vehicle's own levers. A press travels 2.5 mm into the bezel and springs back.

#pragma once

#include "CoreMinimal.h"
#include "Components/StaticMeshComponent.h"
#include "Contracts/AVInteractable.h"
#include "AVCockpitKeyComponent.generated.h"

class UAVUISubsystem;

UENUM(BlueprintType)
enum class EAVCockpitKey : uint8
{
	MfdOrbit,
	MfdNav,
	MfdSystems,
	RadioPower,
	RadioTune,
	RadioPrev,
	RadioNext,
	RadioVolumeDown,
	RadioVolumeUp,
};

UCLASS(ClassGroup = (AetherVoxel))
class AVUI_API UAVCockpitKeyComponent : public UStaticMeshComponent, public IAVInteractable
{
	GENERATED_BODY()

public:
	UAVCockpitKeyComponent();

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|UI")
	EAVCockpitKey Key = EAVCockpitKey::MfdOrbit;

	/** The cockpit host (vehicle) this key is mounted on; the key works only while it is occupied. */
	TWeakObjectPtr<UObject> Host;
	TWeakObjectPtr<UAVUISubsystem> Owner;
	/** Parent-space unit vector a press moves the key along (into the bezel). */
	FVector PressAxis = FVector::ZeroVector;

	static FText Describe(EAVCockpitKey Key);

	virtual bool CanInteract_Implementation(AActor* Interactor) const override;
	virtual FText GetInteractionPrompt_Implementation(AActor* Interactor) const override;
	virtual float GetHoldDuration_Implementation() const override { return 0.0f; }
	virtual void Interact_Implementation(AActor* Interactor, EAVInteractionPhase Phase) override;

	virtual void TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction) override;

	/** Call once placed: the rest pose the press animates from. */
	void CaptureRest();

private:
	FVector RestLocation = FVector::ZeroVector;
	float PressAge = 10.0f;
};
