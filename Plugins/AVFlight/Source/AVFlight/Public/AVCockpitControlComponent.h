// Copyright AetherVoxel. All rights reserved.
//
// UAVCockpitControlComponent — one clickable control in the cockpit (gear lever, flap lever,
// engine master, shield, ...). Its owner is an AAVAircraft, an AAVSaucer or an AAVRocket. It is a small mesh on the panel and an IAVInteractable, so the pilot's
// view trace (AAVAircraft) and anything else that uses interactables can operate it. Its
// visual state (lever up/down, lit/unlit) is refreshed by the aircraft from the flight state.

#pragma once

#include "CoreMinimal.h"
#include "Components/StaticMeshComponent.h"
#include "Contracts/AVInteractable.h"
#include "AVCockpitControlComponent.generated.h"

class AAVAircraft;
class AAVSaucer;
class AAVRocket;

UENUM(BlueprintType)
enum class EAVCockpitControl : uint8
{
	GearLever,
	FlapLever,
	EngineMaster,
	AssistMode,
	ParkingBrake,
	Canopy,
	LandingLight,
	/** Saucer: pressure/thermal shield on/off. */
	Shield,
	/** Rocket: reaction control thrusters on/off. */
	Rcs,
	/** Rocket: drop the bottom stage (guarded: arms on the first press, fires on the second). */
	Stage,
};

UCLASS(ClassGroup = (AetherVoxel), meta = (BlueprintSpawnableComponent))
class AVFLIGHT_API UAVCockpitControlComponent : public UStaticMeshComponent, public IAVInteractable
{
	GENERATED_BODY()

public:
	UAVCockpitControlComponent();

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Cockpit")
	EAVCockpitControl Control = EAVCockpitControl::GearLever;

	/** Show the control as on/active (lever down, switch lit). */
	void SetVisualState(bool bActive, float Travel01);

	/**
	 * Optional: the small lever that is seen while this component is only the (larger, hidden) target
	 * for the pilot's view trace. It is a child, so it moves with the control, and it takes the tint.
	 */
	UPROPERTY(VisibleAnywhere, Category = "AetherVoxel|Flight") TObjectPtr<UStaticMeshComponent> Knob;

	/** Create Knob (constructor only): Owner's default subobject "<this>Knob", Scale times a 1 m mesh. */
	void AddKnob(AActor& Owner, UStaticMesh* Mesh, const FVector& Scale);
	/** Runtime: gives what is seen (Knob, or this) its tint, and Knob its baked mesh (av_setup_cockpit.py). */
	void DressKnob();

	virtual bool CanInteract_Implementation(AActor* Interactor) const override;
	virtual FText GetInteractionPrompt_Implementation(AActor* Interactor) const override;
	virtual float GetHoldDuration_Implementation() const override { return 0.0f; }
	virtual void Interact_Implementation(AActor* Interactor, EAVInteractionPhase Phase) override;

	static FText DescribeControl(EAVCockpitControl Control);

private:
	AAVAircraft* GetAircraft() const;
	AAVSaucer* GetSaucer() const;
	AAVRocket* GetRocket() const;
	FVector RestLocation = FVector::ZeroVector;
	bool bRestCaptured = false;
};
