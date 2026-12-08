// Copyright AetherVoxel. All rights reserved.
//
// UAVInteractionComponent — finds what the player is looking at and drives IAVInteractable.
//
// Every tick: a short sphere sweep from the camera along the view. The hit COMPONENT is checked
// first (a cockpit switch can be one component of a ship actor), then its actor. The focused
// object's prompt is published through OnFocusChanged for the HUD (AVUI wires it in content).
//
// Phases sent to the interactable (EAVInteractionPhase):
//   instant (hold 0):  Pressed on press, Released on release.
//   hold (> 0 s):      Pressed on press, Held once the hold completes, Released on release
//                      after completion; Cancelled if released early or focus is lost.

#pragma once

#include "CoreMinimal.h"
#include "Components/ActorComponent.h"
#include "Engine/EngineTypes.h"
#include "AVCoreTypes.h"
#include "AVInteractionComponent.generated.h"

class UCameraComponent;

DECLARE_DYNAMIC_MULTICAST_DELEGATE_TwoParams(FAVInteractionFocusChanged, UObject*, Focused, FText, Prompt);

UCLASS(ClassGroup = (AetherVoxel), meta = (BlueprintSpawnableComponent))
class AVPLAYER_API UAVInteractionComponent : public UActorComponent
{
	GENERATED_BODY()

public:
	UAVInteractionComponent();

	virtual void BeginPlay() override;
	virtual void TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction) override;

	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Interaction")
	void PressInteract();

	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Interaction")
	void ReleaseInteract();

	/** Forget any press in progress without notifying the target (control was handed away). */
	void ResetState();

	/** The focused IAVInteractable (component or actor), or null. */
	UFUNCTION(BlueprintPure, Category = "AetherVoxel|Interaction")
	UObject* GetFocused() const { return Focused.Get(); }

	UFUNCTION(BlueprintPure, Category = "AetherVoxel|Interaction")
	FText GetPrompt() const { return Prompt; }

	/** 0..1 while a hold interaction is in progress. */
	UFUNCTION(BlueprintPure, Category = "AetherVoxel|Interaction")
	float GetHoldProgress() const { return HoldProgress; }

	UPROPERTY(BlueprintAssignable, Category = "AetherVoxel|Interaction")
	FAVInteractionFocusChanged OnFocusChanged;

	/** Trace channel for the focus sweep. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Interaction")
	TEnumAsByte<ECollisionChannel> TraceChannel = ECC_Visibility;

	/** Range/radius; the character fills these from its tuning asset. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Interaction")
	float Range = 260.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Interaction")
	float Radius = 6.0f;

	/** Off while seated with the controller given away, or in menus. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Interaction")
	bool bTraceEnabled = true;

private:
	UObject* FindInteractable() const;
	void SetFocus(UObject* NewFocus);
	void Send(UObject* Target, EAVInteractionPhase Phase);
	void CancelActive();
	/** FAVInteractionPromptEvent for the HUD, on change only. */
	void PublishPrompt();

	UPROPERTY(Transient)
	TObjectPtr<UCameraComponent> Camera = nullptr;

	TWeakObjectPtr<UObject> Focused;
	FText Prompt;

	/** Object receiving the current press (may differ from focus after focus moves). */
	TWeakObjectPtr<UObject> Active;
	float HoldDuration = 0.0f;
	float HoldElapsed = 0.0f;
	float HoldProgress = 0.0f;
	bool bHoldCompleted = false;

	FText LastPublishedPrompt;
	float LastPublishedHold = 0.0f;
};
