// Copyright AetherVoxel. All rights reserved.
//
// AAVSaucer — the gas-giant flying saucer: the one craft built to go down into a giant planet.
//
//   Physics     UAVSaucerMovementComponent (AV::Saucer: field-lift drive, gyros, buoyancy, disc
//               aerodynamics, pressure/thermal hull and shield) in the body's rotating frame.
//   Hull        generated, not imported: AV::Saucer::HullMesh revolves the analytic profile into
//               seven smooth sections (upper hull, rim, lower heat-shield, drive ring, belly, glass
//               dome, cabin floor) in one UProceduralMeshComponent, with convex collision. The
//               geometry is the flight model's (diameter, belly, dome and legs match the contact
//               points), so what you see is what touches the ground.
//   Materials   /Game/AVFlight/Saucer/M_AVSaucerHull, _Glass, _Glow (Tools/Editor/av_setup_saucer.py
//               builds them) as dynamic instances driven every frame by the hull state:
//                 SkinHeat 0..1   (300 K -> 620 K limit: heat-bluing then incandescence)
//                 Frost 0..1      (cold soak in the upper decks)
//                 Soot 0..1       (accumulated entry heating, never cleaned)
//                 Wetness 0..1    (inside cloud layers)
//                 Damage 0..1     (1 - integrity: cracks, darkened panels)
//                 Glow 0..1       (drive ring: field output)
//               Without the assets the engine's BasicShapeMaterial stands in, tinted per section.
//   Cockpit     pilot seat under the dome, a console with text instruments (flight, hull, outside
//               air, gas-giant layer and weather), annunciator, clickable controls.
//   Boarding    IAVInteractable + IAVSeatOccupant handshake, as AAVAircraft; E works anywhere
//               under or within ~3.5 m of the landed disc (BoardingZone), with a floating prompt; leaving inherits the hull point's
//               velocity. On a gas giant there is nowhere to step out to: F asks twice.
//   Travel      IAVOrbitalVehicle (rails, warp, cruise, autopilot) through AVOrbital.
//
// Controls (default Enhanced Input built at runtime):
//   W/S forward/back   A/D strafe   Q/E yaw   Shift/Ctrl climb/descend (Direct: lift throttle)
//   X assist (STATION -> DRIFT -> DIRECT)   G legs   H shield   I drive   L lights   V camera
//   C recentre view   F hold to leave   LMB cockpit control   J cruise  N nav target  U autopilot
//   . / , warp   Mouse look   Gamepad: left stick translate, shoulders yaw, triggers climb/descend

#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Pawn.h"
#include "AVCoreTypes.h"
#include "Contracts/AVCockpitBus.h"
#include "Contracts/AVInteractable.h"
#include "Contracts/AVListenerContextProvider.h"
#include "Contracts/AVOrbitalTravel.h"
#include "Contracts/AVStreamingFocus.h"
#include "AVCockpitControlComponent.h"
#include "AVSaucer.generated.h"

class UBoxComponent;
class UCameraComponent;
class USpringArmComponent;
class UStaticMeshComponent;
class UTextRenderComponent;
class USpotLightComponent;
class UPointLightComponent;
class UProceduralMeshComponent;
class UMaterialInterface;
class UMaterialInstanceDynamic;
class UInputAction;
class UInputMappingContext;
struct FInputActionValue;
class UAVFrameAnchorComponent;
class UAVSaucerMovementComponent;
struct FAVSaucerLayerReadout;

UCLASS(Config = Game)
class AVFLIGHT_API AAVSaucer : public APawn,
	public IAVCockpitBus,
	public IAVStreamingFocus,
	public IAVListenerContextProvider,
	public IAVInteractable,
	public IAVOrbitalVehicle
{
	GENERATED_BODY()

public:
	AAVSaucer(const FObjectInitializer& ObjectInitializer);

	virtual void OnConstruction(const FTransform& Transform) override;
	virtual void PostInitializeComponents() override;
	virtual void BeginPlay() override;
	virtual void EndPlay(const EEndPlayReason::Type Reason) override;
	virtual void Tick(float DeltaSeconds) override;
	virtual void SetupPlayerInputComponent(UInputComponent* PlayerInputComponent) override;
	virtual void PawnClientRestart() override;
	virtual void PossessedBy(AController* NewController) override;
	virtual void UnPossessed() override;

	// --- Contracts -----------------------------------------------------------------------------

	virtual const FAVCockpitState& GetCockpitState() const override { return CockpitState; }
	virtual FAVStreamingFocusInfo GetStreamingFocus() const override;
	virtual FAVListenerContext GetListenerContext() const override;

	virtual bool CanInteract_Implementation(AActor* Interactor) const override;
	virtual FText GetInteractionPrompt_Implementation(AActor* Interactor) const override;
	virtual float GetHoldDuration_Implementation() const override { return 0.0f; }
	virtual void Interact_Implementation(AActor* Interactor, EAVInteractionPhase Phase) override;

	virtual bool GetOrbitalKinematics(FAVVehicleKinematics& Out) const override;
	virtual void SetOrbitalKinematics(const FAVVehicleKinematics& In) override;
	virtual void SetExternalControl(EAVExternalControl Mode) override;
	virtual EAVExternalControl GetExternalControl() const override;
	virtual FAVVehicleStatus GetVehicleStatus() const override;

	// --- Gameplay API --------------------------------------------------------------------------

	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Saucer")
	void OperateCockpitControl(EAVCockpitControl Control);

	bool IsCockpitControlUsable(const AActor* Interactor) const;

	/** Leave the seat (onto the ground, or into the air when bForce). False if nobody is aboard. */
	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Saucer")
	bool ExitSaucer(bool bForce);

	UFUNCTION(BlueprintPure, Category = "AetherVoxel|Saucer")
	bool IsOccupied() const { return Occupant.IsValid(); }

	UFUNCTION(BlueprintPure, Category = "AetherVoxel|Saucer")
	bool IsWrecked() const;

	/** New hull, full shield, upright (debug, respawn). */
	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Saucer")
	void Repair();

	/** Board the local player without walking up to it (debug: AV.Saucer.Board). */
	bool BoardPawn(APawn* Pawn);

	UAVSaucerMovementComponent* GetSaucerMovement() const { return SaucerMovement; }

	/** Rebuild the generated hull (after AV.Saucer.FlipWinding or a change of segment count). */
	void RebuildHull();

	// --- Configuration -------------------------------------------------------------------------

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer|Look") TSoftObjectPtr<UMaterialInterface> HullMaterial;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer|Look") TSoftObjectPtr<UMaterialInterface> GlassMaterial;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer|Look") TSoftObjectPtr<UMaterialInterface> GlowMaterial;
	/** Steps around the spin axis: 192 keeps the rim silhouette smooth at arm's length. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer|Look", meta = (ClampMin = "32", ClampMax = "512")) int32 HullSegments = 192;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer|Input") TObjectPtr<UInputMappingContext> SaucerMappingContext = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer|Input") TObjectPtr<UInputAction> ForwardAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer|Input") TObjectPtr<UInputAction> StrafeAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer|Input") TObjectPtr<UInputAction> YawAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer|Input") TObjectPtr<UInputAction> CollectiveAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer|Input") TObjectPtr<UInputAction> LookAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer|Input") TObjectPtr<UInputAction> AssistAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer|Input") TObjectPtr<UInputAction> LegsAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer|Input") TObjectPtr<UInputAction> ShieldAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer|Input") TObjectPtr<UInputAction> DriveAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer|Input") TObjectPtr<UInputAction> LightAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer|Input") TObjectPtr<UInputAction> CameraAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer|Input") TObjectPtr<UInputAction> RecenterAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer|Input") TObjectPtr<UInputAction> ExitAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer|Input") TObjectPtr<UInputAction> ClickAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer|Input") TObjectPtr<UInputAction> CruiseAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer|Input") TObjectPtr<UInputAction> NavTargetAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer|Input") TObjectPtr<UInputAction> AutopilotAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer|Input") TObjectPtr<UInputAction> WarpUpAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer|Input") TObjectPtr<UInputAction> WarpDownAction = nullptr;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Saucer") float LookSensitivity = 0.6f;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Saucer") float RestHeadPitch = -14.0f;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Saucer") float ExitHoldSeconds = 0.35f;
	/** Leaving away from the ground (or on a gas giant) needs this long a hold: there is nothing to stand on. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Saucer") float ForceExitHoldSeconds = 2.5f;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Saucer") float MaxStepOutSpeed = 2.0f;
	/** Where a pilot stands after stepping out (body metres: beside the rim, by the boarding leg). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Saucer") FVector ExitOffset = FVector(-8.2, 0.0, -1.2);
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Saucer") FName StreamingFocusKey = TEXT("Vehicle");

protected:
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer") TObjectPtr<UProceduralMeshComponent> HullMesh;
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer") TObjectPtr<UAVFrameAnchorComponent> FrameAnchor;
	/**
	 * The space around and under the landed disc, answering only Visibility traces: the player's
	 * interaction trace (2.6 m) otherwise passes under a rim that sits above head height, so E
	 * would only work pressed against the hull (Kanpeki). Enabled while landed and empty.
	 */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer") TObjectPtr<UBoxComponent> BoardingZone;
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer") TObjectPtr<UAVSaucerMovementComponent> SaucerMovement;
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer") TObjectPtr<USceneComponent> Seat;
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer") TObjectPtr<USceneComponent> Head;
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer") TObjectPtr<UCameraComponent> PilotCamera;
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer") TObjectPtr<USpringArmComponent> ChaseArm;
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer") TObjectPtr<UCameraComponent> ChaseCamera;
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer") TObjectPtr<USpotLightComponent> BellyLight;
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer") TObjectPtr<UPointLightComponent> CabinLight;
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer") TArray<TObjectPtr<UPointLightComponent>> NavLights;
	/** One procedural mesh per landing leg (strut + foot pad), moved with its compression. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer") TArray<TObjectPtr<UProceduralMeshComponent>> Legs;
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer") TObjectPtr<UProceduralMeshComponent> Interior;

	UPROPERTY(VisibleAnywhere, Category = "AetherVoxel|Saucer|Cockpit") TObjectPtr<UTextRenderComponent> FlightText;
	UPROPERTY(VisibleAnywhere, Category = "AetherVoxel|Saucer|Cockpit") TObjectPtr<UTextRenderComponent> HullText;
	UPROPERTY(VisibleAnywhere, Category = "AetherVoxel|Saucer|Cockpit") TObjectPtr<UTextRenderComponent> AirText;
	UPROPERTY(VisibleAnywhere, Category = "AetherVoxel|Saucer|Cockpit") TObjectPtr<UTextRenderComponent> Annunciator;
	/** "E  Board saucer", floating over the rim toward a player on foot nearby (no HUD needed). */
	UPROPERTY(VisibleAnywhere, Category = "AetherVoxel|Saucer") TObjectPtr<UTextRenderComponent> BoardPrompt;
	UPROPERTY(VisibleAnywhere, Category = "AetherVoxel|Saucer|Cockpit") TArray<TObjectPtr<UAVCockpitControlComponent>> CockpitControls;

	UPROPERTY(Transient) TArray<TObjectPtr<UMaterialInstanceDynamic>> HullMIDs;

private:
	UTextRenderComponent* MakeText(FName Name, const FVector& LocM, const FRotator& Rot, float SizeCm);
	UAVCockpitControlComponent* MakeControl(FName Name, EAVCockpitControl Control, const FVector& LocM);
	void BuildGeometry();
	void ApplyMaterials();
	void BuildDefaultInput();
	void RegisterServices();
	void UnregisterServices();
	void OnSaucerStepped(double StepSeconds);
	void UpdateCockpitState();
	void UpdateVisuals(float DeltaSeconds);
	void UpdateInstruments();
	void UpdateCockpitFocus();
	void UpdateExitHold(float DeltaSeconds);
	void UpdateBoarding(bool bLanded);
	void CollectOverlay(TArray<FString>& Lines) const;
	FTransform MakeExitTransform(const FVector& OffsetM) const;
	IAVOrbitalNavigation* GetNavigation() const;
	bool SampleGasLayer(FAVSaucerLayerReadout& Out) const;

	void OnForward(const FInputActionValue& V);
	void OnStrafe(const FInputActionValue& V);
	void OnYaw(const FInputActionValue& V);
	void OnCollective(const FInputActionValue& V);
	void OnLook(const FInputActionValue& V);
	void OnAssist(const FInputActionValue& V) { OperateCockpitControl(EAVCockpitControl::AssistMode); }
	void OnLegs(const FInputActionValue& V) { OperateCockpitControl(EAVCockpitControl::GearLever); }
	void OnShield(const FInputActionValue& V) { OperateCockpitControl(EAVCockpitControl::Shield); }
	void OnDrive(const FInputActionValue& V) { OperateCockpitControl(EAVCockpitControl::EngineMaster); }
	void OnLight(const FInputActionValue& V) { OperateCockpitControl(EAVCockpitControl::LandingLight); }
	void OnCamera(const FInputActionValue& V);
	void OnRecenter(const FInputActionValue& V);
	void OnExitStarted(const FInputActionValue& V);
	void OnExitCompleted(const FInputActionValue& V);
	void OnClick(const FInputActionValue& V);
	void OnCruise(const FInputActionValue& V);
	void OnNavTarget(const FInputActionValue& V);
	void OnAutopilot(const FInputActionValue& V);
	void OnWarpUp(const FInputActionValue& V);
	void OnWarpDown(const FInputActionValue& V);

	FAVCockpitState CockpitState;

	float ForwardInput = 0.0f, StrafeInput = 0.0f, YawInput = 0.0f, CollectiveInput = 0.0f;
	float Throttle = 0.0f; // Direct mode lift throttle (integrates the collective)
	float HeadYaw = 0.0f, HeadPitch = -14.0f;
	bool bChaseCamera = false;
	bool bLights = false;
	TWeakObjectPtr<UAVCockpitControlComponent> FocusedControl;

	// Hull look state (integrated per frame from the hull state).
	float Soot01 = 0.0f;
	float Wetness01 = 0.0f;
	float DriveGlow01 = 0.0f;
	float NavBlink = 0.0f;
	float InstrumentTimer = 0.0f;
	int32 BuiltWindingSign = 0;

	TWeakObjectPtr<AActor> Occupant;
	bool bExitHeld = false;
	float ExitHeldSeconds = 0.0f;

	bool bServicesRegistered = false;
	FDelegateHandle SteppedHandle;
	FDelegateHandle OverlayHandle;
};
