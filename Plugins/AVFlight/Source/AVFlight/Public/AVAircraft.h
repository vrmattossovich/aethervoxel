// Copyright AetherVoxel. All rights reserved.
//
// AAVAircraft — a flyable aircraft: placeholder airframe, cockpit, controls, contracts.
//
//   Physics        UAVFlightMovementComponent (AV::Flight in the planet's rotating frame, 120 Hz)
//   Frames         UAVFrameAnchorComponent; focus while piloted
//   Boarding       the whole airframe is an IAVInteractable: the walking player uses it, the
//                  aircraft calls IAVSeatOccupant::EnterSeat with PossessPawn = this; leaving
//                  calls ExitSeat with the exit point's velocity (v + ω × r) so a pilot who
//                  steps out of a rolling plane, or ejects from a flying one, keeps moving with it.
//   Cockpit        IAVCockpitBus + FAVCockpitStateEvent every fixed step; diegetic instruments
//                  (text gauges + attitude bar) and clickable controls on the panel.
//   Services       while possessed by a player: IAVStreamingFocus "Vehicle" (3 s look-ahead) and
//                  IAVListenerContextProvider (cockpit, cabin seal from the canopy).
//
// Controls (built at runtime if no Enhanced Input assets are assigned, so it flies out of the box):
//   W/S pitch   A/D roll   Q/E rudder & nose-wheel   Shift/Ctrl throttle   B brakes
//   G gear   T flaps   I engine   X assist mode   P parking brake   L landing light   O canopy
//   Mouse look   C recentre view   V cockpit/chase camera   LMB use the cockpit control under the view
//   F hold to leave (on the ground, slow) or hold longer to eject (in flight)
//   K vacuum drive   J cruise drive   N next nav target   U autopilot to the target
//   . / , time warp up / down   (orbital keys go to IAVOrbitalNavigation, AVOrbital)
//   Gamepad: left stick pitch/roll, shoulders rudder, triggers throttle, right stick look, A gear

#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Pawn.h"
#include "AVCoreTypes.h"
#include "Contracts/AVCockpitBus.h"
#include "Contracts/AVInteractable.h"
#include "Contracts/AVListenerContextProvider.h"
#include "Contracts/AVOrbitalTravel.h"
#include "Contracts/AVCockpitDisplays.h"
#include "Contracts/AVStreamingFocus.h"
#include "AVCockpitControlComponent.h"
#include "AVExitHint.h"
#include "AVAircraft.generated.h"

class UBoxComponent;
class UCameraComponent;
class USpringArmComponent;
class UStaticMeshComponent;
class UStaticMesh;
class UTextRenderComponent;
class UProceduralMeshComponent;
class UMaterialInterface;
class UMaterialInstanceDynamic;
class USpotLightComponent;
class UPointLightComponent;
class UInputAction;
class UInputMappingContext;
struct FInputActionValue;
class UAVFrameAnchorComponent;
class UAVFlightMovementComponent;
class UAVAircraftSpec;

UCLASS(Config = Game)
class AVFLIGHT_API AAVAircraft : public APawn,
	public IAVCockpitBus,
	public IAVStreamingFocus,
	public IAVListenerContextProvider,
	public IAVInteractable,
	public IAVOrbitalVehicle,
	public IAVCockpitDisplayHost
{
	GENERATED_BODY()

public:
	AAVAircraft(const FObjectInitializer& ObjectInitializer);

	// --- AActor / APawn ------------------------------------------------------------------------

	virtual void PostInitializeComponents() override;
	virtual void OnConstruction(const FTransform& Transform) override;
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

	// --- IAVCockpitDisplayHost (AVUI's glass cockpit and radio head) ----------------------------

	virtual void GetCockpitDisplayMounts(TArray<FAVCockpitDisplayMount>& Out) const override;
	virtual bool IsCockpitOccupied() const override { return Occupant.IsValid(); }
	virtual void SetExternalInstrumentsActive(bool bActive) override;
	virtual void AddCockpitInteractable(UPrimitiveComponent* Control) override;
	virtual void RemoveCockpitInteractable(UPrimitiveComponent* Control) override;

	// --- Gameplay API (input, Blueprints, cockpit controls) ------------------------------------

	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Flight")
	void OperateCockpitControl(EAVCockpitControl Control);

	bool IsCockpitControlUsable(const AActor* Interactor) const;

	/** Leave the seat. bEject throws the pilot clear upward (in flight). Returns false if nobody is aboard. */
	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Flight")
	bool ExitAircraft(bool bEject);

	UFUNCTION(BlueprintPure, Category = "AetherVoxel|Flight")
	bool IsOccupied() const { return Occupant.IsValid(); }

	/**
	 * Scripted pilot input for tests and demos with nobody at the keyboard (AV.Flight.Input):
	 * throttle 0..1 set directly, rudder/nosewheel, pitch (+ = nose up) and roll (+ = right) -1..1
	 * and brake 0..1 held, for Seconds; then
	 * throttle idle and brakes on. Needs a pilot aboard (AV.Flight.Board); releases the parking brake.
	 */
	void SetScriptedInput(float InThrottle, float InYaw, float InBrake, float Seconds, float InPitch = 0.0f, float InRoll = 0.0f);
	bool IsScriptedInputActive() const { return ScriptedSeconds > 0.0f; }

	UFUNCTION(BlueprintPure, Category = "AetherVoxel|Flight")
	bool IsCrashed() const;

	/** Clear a crash, refuel and stand upright here (debug, respawn). */
	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Flight")
	void Repair();

	UAVFlightMovementComponent* GetFlightMovement() const { return FlightMovement; }

	// --- Configuration -------------------------------------------------------------------------

	/** Aircraft data. Null = the built-in light sport plane. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Flight")
	TObjectPtr<UAVAircraftSpec> Spec = nullptr;

	/** Optional designer input; anything left null is created at runtime with the default keys. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Flight|Input")
	TObjectPtr<UInputMappingContext> FlightMappingContext = nullptr;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Flight|Input") TObjectPtr<UInputAction> PitchAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Flight|Input") TObjectPtr<UInputAction> RollAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Flight|Input") TObjectPtr<UInputAction> YawAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Flight|Input") TObjectPtr<UInputAction> ThrottleAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Flight|Input") TObjectPtr<UInputAction> BrakeAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Flight|Input") TObjectPtr<UInputAction> LookAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Flight|Input") TObjectPtr<UInputAction> GearAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Flight|Input") TObjectPtr<UInputAction> FlapsAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Flight|Input") TObjectPtr<UInputAction> EngineAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Flight|Input") TObjectPtr<UInputAction> AssistAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Flight|Input") TObjectPtr<UInputAction> ParkingBrakeAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Flight|Input") TObjectPtr<UInputAction> LightAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Flight|Input") TObjectPtr<UInputAction> CanopyAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Flight|Input") TObjectPtr<UInputAction> CameraAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Flight|Input") TObjectPtr<UInputAction> RecenterAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Flight|Input") TObjectPtr<UInputAction> ExitAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Flight|Input") TObjectPtr<UInputAction> ClickAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Flight|Input") TObjectPtr<UInputAction> DriveAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Flight|Input") TObjectPtr<UInputAction> CruiseAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Flight|Input") TObjectPtr<UInputAction> NavTargetAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Flight|Input") TObjectPtr<UInputAction> AutopilotAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Flight|Input") TObjectPtr<UInputAction> WarpUpAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Flight|Input") TObjectPtr<UInputAction> WarpDownAction = nullptr;

	/** Throttle change per second while the throttle input is held. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Flight") float ThrottleRate = 0.6f;
	/** Degrees of view per unit of look input. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Flight") float LookSensitivity = 0.6f;
	/** Resting view pitch in the cockpit (degrees, negative = looking down): panel and horizon both in view. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Flight") float RestHeadPitch = -6.0f;
	/** Hold time (s) for F to leave on the ground / to eject in flight. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Flight") float ExitHoldSeconds = 0.35f;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Flight") float EjectHoldSeconds = 1.5f;
	/** Above this ground speed (m/s), or airborne, leaving means ejecting. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Flight") float MaxStepOutSpeed = 3.0f;
	/** Where a pilot stands after stepping out (body metres: behind the left wing root). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Flight") FVector ExitOffset = FVector(-2.0, -1.5, 0.2);
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Flight") FVector EjectOffset = FVector(0.4, 0.0, 2.4);
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Flight") float EjectSpeed = 18.0f;
	/** Start the engine and close the canopy automatically when a pilot boards. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Flight") bool bAutoStartOnBoard = true;
	/** Registry key for the streaming focus while piloted. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Flight") FName StreamingFocusKey = TEXT("Vehicle");

	// --- Look ----------------------------------------------------------------------------------

	/**
	 * Draw the generated airframe (Pure/AVAircraftMesh.h). Off = show the basic-shape parts, for a
	 * Blueprint subclass that swaps its own meshes into them.
	 */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Flight|Look") bool bGeneratedAirframe = true;
	/** Built by Tools/Editor/av_setup_vehicles.py; without them parts get plain tinted materials. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Flight|Look") TSoftObjectPtr<UMaterialInterface> SurfaceMaterial;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Flight|Look") TSoftObjectPtr<UMaterialInterface> GlassMaterial;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Flight|Look") TSoftObjectPtr<UMaterialInterface> PropMaterial;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Flight|Look") FLinearColor PaintBase = FLinearColor(0.78f, 0.77f, 0.73f);
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Flight|Look") FLinearColor PaintAccent = FLinearColor(0.78f, 0.20f, 0.022f);
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Flight|Look") FLinearColor PaintDark = FLinearColor(0.045f, 0.052f, 0.062f);
	/** How worn and how dirty the airframe is, 0..1. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Flight|Look") float WearLevel = 0.45f;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Flight|Look") float DirtLevel = 0.35f;

	/** Force the weather layers for tests (AV.Flight.Look): each 0..1, negative = back to the weather's own. */
	void SetLookOverride(float Wet, float Frost, float Snow, float Dust);

	/** Start building the default airframe's geometry on a worker, so spawning only uploads it. */
	static void PrewarmGeometry();

	/** Its frame anchor: IsAway() while it waits on another body. */
	UAVFrameAnchorComponent* GetFrameAnchor() const { return FrameAnchor; }

protected:
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Flight") TObjectPtr<UBoxComponent> Hull;
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Flight") TObjectPtr<UAVFrameAnchorComponent> FrameAnchor;
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Flight") TObjectPtr<UAVFlightMovementComponent> FlightMovement;
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Flight") TObjectPtr<USceneComponent> Seat;
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Flight") TObjectPtr<USceneComponent> Head;
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Flight") TObjectPtr<UCameraComponent> PilotCamera;
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Flight") TObjectPtr<USpringArmComponent> ChaseArm;
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Flight") TObjectPtr<UCameraComponent> ChaseCamera;
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Flight") TObjectPtr<USpotLightComponent> LandingLight;
	/** Dim panel flood light, on while piloted: gauges stay readable at night and on an orbit's night side. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Flight") TObjectPtr<UPointLightComponent> PanelLight;

	// Generated airframe (Pure/AVAircraftMesh.h). The moving parts hang on the hinges below.
	UPROPERTY(VisibleAnywhere, Category = "AetherVoxel|Flight|Airframe") TObjectPtr<UProceduralMeshComponent> AirframeMesh;
	UPROPERTY(VisibleAnywhere, Category = "AetherVoxel|Flight|Airframe") TObjectPtr<UProceduralMeshComponent> DetailMesh;
	UPROPERTY(VisibleAnywhere, Category = "AetherVoxel|Flight|Airframe") TObjectPtr<UProceduralMeshComponent> CockpitMesh;
	UPROPERTY(VisibleAnywhere, Category = "AetherVoxel|Flight|Airframe") TObjectPtr<UProceduralMeshComponent> WellMesh;
	UPROPERTY(VisibleAnywhere, Category = "AetherVoxel|Flight|Airframe") TObjectPtr<UProceduralMeshComponent> CanopyMesh;
	UPROPERTY(VisibleAnywhere, Category = "AetherVoxel|Flight|Airframe") TObjectPtr<UProceduralMeshComponent> PropMesh;
	/** Elevator, rudder, left and right aileron, left and right flap (AV::Flight::Mesh::SurfaceId). */
	UPROPERTY(VisibleAnywhere, Category = "AetherVoxel|Flight|Airframe") TArray<TObjectPtr<UProceduralMeshComponent>> SurfaceMeshes;
	/** Three per leg: fold (upper leg), slide (piston, fork), wheel. */
	UPROPERTY(VisibleAnywhere, Category = "AetherVoxel|Flight|Airframe") TArray<TObjectPtr<UProceduralMeshComponent>> GearMeshes;

	// Basic shapes: simple collision for the airframe, hidden unless bGeneratedAirframe is off.
	UPROPERTY(VisibleAnywhere, Category = "AetherVoxel|Flight|Airframe") TObjectPtr<UStaticMeshComponent> Fuselage;
	UPROPERTY(VisibleAnywhere, Category = "AetherVoxel|Flight|Airframe") TObjectPtr<UStaticMeshComponent> TailBoom;
	UPROPERTY(VisibleAnywhere, Category = "AetherVoxel|Flight|Airframe") TObjectPtr<UStaticMeshComponent> Wing;
	UPROPERTY(VisibleAnywhere, Category = "AetherVoxel|Flight|Airframe") TObjectPtr<UStaticMeshComponent> Stabilizer;
	UPROPERTY(VisibleAnywhere, Category = "AetherVoxel|Flight|Airframe") TObjectPtr<UStaticMeshComponent> Fin;
	UPROPERTY(VisibleAnywhere, Category = "AetherVoxel|Flight|Airframe") TObjectPtr<UStaticMeshComponent> Spinner;
	UPROPERTY(VisibleAnywhere, Category = "AetherVoxel|Flight|Airframe") TObjectPtr<UStaticMeshComponent> Propeller;
	UPROPERTY(VisibleAnywhere, Category = "AetherVoxel|Flight|Airframe") TObjectPtr<USceneComponent> CanopyHinge;
	UPROPERTY(VisibleAnywhere, Category = "AetherVoxel|Flight|Airframe") TObjectPtr<UStaticMeshComponent> Canopy;
	UPROPERTY(VisibleAnywhere, Category = "AetherVoxel|Flight|Airframe") TObjectPtr<UStaticMeshComponent> PilotSeatMesh;
	UPROPERTY(VisibleAnywhere, Category = "AetherVoxel|Flight|Airframe") TObjectPtr<USceneComponent> ElevatorHinge;
	UPROPERTY(VisibleAnywhere, Category = "AetherVoxel|Flight|Airframe") TObjectPtr<USceneComponent> RudderHinge;
	UPROPERTY(VisibleAnywhere, Category = "AetherVoxel|Flight|Airframe") TObjectPtr<USceneComponent> AileronHingeL;
	UPROPERTY(VisibleAnywhere, Category = "AetherVoxel|Flight|Airframe") TObjectPtr<USceneComponent> AileronHingeR;
	UPROPERTY(VisibleAnywhere, Category = "AetherVoxel|Flight|Airframe") TObjectPtr<USceneComponent> FlapHingeL;
	UPROPERTY(VisibleAnywhere, Category = "AetherVoxel|Flight|Airframe") TObjectPtr<USceneComponent> FlapHingeR;
	UPROPERTY(VisibleAnywhere, Category = "AetherVoxel|Flight|Airframe") TArray<TObjectPtr<UStaticMeshComponent>> GearStruts;
	UPROPERTY(VisibleAnywhere, Category = "AetherVoxel|Flight|Airframe") TArray<TObjectPtr<UStaticMeshComponent>> GearWheels;

	// Cockpit.
	UPROPERTY(VisibleAnywhere, Category = "AetherVoxel|Flight|Cockpit") TObjectPtr<UStaticMeshComponent> Panel;
	UPROPERTY(VisibleAnywhere, Category = "AetherVoxel|Flight|Cockpit") TObjectPtr<UStaticMeshComponent> HorizonBar;
	UPROPERTY(VisibleAnywhere, Category = "AetherVoxel|Flight|Cockpit") TObjectPtr<UTextRenderComponent> GaugesLeft;
	UPROPERTY(VisibleAnywhere, Category = "AetherVoxel|Flight|Cockpit") TObjectPtr<UTextRenderComponent> GaugesRight;
	UPROPERTY(VisibleAnywhere, Category = "AetherVoxel|Flight|Cockpit") TObjectPtr<UTextRenderComponent> Annunciator;
	UPROPERTY(VisibleAnywhere, Category = "AetherVoxel|Flight|Cockpit") TArray<TObjectPtr<UAVCockpitControlComponent>> CockpitControls;

private:
	// Construction helpers.
	UStaticMeshComponent* MakePart(FName Name, UStaticMesh* Mesh, USceneComponent* Parent, const FVector& LocM,
		const FRotator& Rot, const FVector& SizeM, bool bCollides = true);
	USceneComponent* MakeHinge(FName Name, USceneComponent* Parent, const FVector& LocM);
	UAVCockpitControlComponent* MakeControl(FName Name, EAVCockpitControl Control, const FVector& LocM, UStaticMesh* Mesh);
	UTextRenderComponent* MakeText(FName Name, const FVector& LocM, float SizeCm);

	// Runtime.
	void ApplyColours();
	void BuildGeneratedAirframe();
	void UpdateGeneratedGear(float DeltaSeconds);
	void UpdateLook(float DeltaSeconds);
	void BuildDefaultInput();
	void RegisterServices();
	void UnregisterServices();
	void OnFlightStepped(double StepSeconds);
	void UpdateCockpitState();
	void UpdateVisuals(float DeltaSeconds);
	void UpdateInstruments();
	void UpdateCockpitFocus();
	void UpdateExitHold(float DeltaSeconds);
	void CollectOverlay(TArray<FString>& Lines) const;
	FTransform MakeExitTransform(const FVector& OffsetM) const;

	// Input handlers.
	void OnPitch(const FInputActionValue& V);
	void OnRoll(const FInputActionValue& V);
	void OnYaw(const FInputActionValue& V);
	void OnThrottle(const FInputActionValue& V);
	void OnBrake(const FInputActionValue& V);
	void OnLook(const FInputActionValue& V);
	void OnGear(const FInputActionValue& V) { OperateCockpitControl(EAVCockpitControl::GearLever); }
	void OnFlaps(const FInputActionValue& V) { OperateCockpitControl(EAVCockpitControl::FlapLever); }
	void OnEngine(const FInputActionValue& V) { OperateCockpitControl(EAVCockpitControl::EngineMaster); }
	void OnAssist(const FInputActionValue& V) { OperateCockpitControl(EAVCockpitControl::AssistMode); }
	void OnParkingBrake(const FInputActionValue& V) { OperateCockpitControl(EAVCockpitControl::ParkingBrake); }
	void OnLight(const FInputActionValue& V) { OperateCockpitControl(EAVCockpitControl::LandingLight); }
	void OnCanopy(const FInputActionValue& V) { OperateCockpitControl(EAVCockpitControl::Canopy); }
	void OnCamera(const FInputActionValue& V);
	void OnRecenter(const FInputActionValue& V);
	void OnExitStarted(const FInputActionValue& V);
	void OnExitCompleted(const FInputActionValue& V);
	void OnClick(const FInputActionValue& V);
	void OnDrive(const FInputActionValue& V);
	void OnCruise(const FInputActionValue& V);
	void OnNavTarget(const FInputActionValue& V);
	void OnAutopilot(const FInputActionValue& V);
	void OnWarpUp(const FInputActionValue& V);
	void OnWarpDown(const FInputActionValue& V);
	IAVOrbitalNavigation* GetNavigation() const;
	void PublishCockpitPrompt();

	FAVCockpitState CockpitState;

	// Pilot input (held values; the throttle integrates ThrottleInput).
	float PitchInput = 0.0f, RollInput = 0.0f, YawInput = 0.0f, ThrottleInput = 0.0f, BrakeInput = 0.0f;
	float Throttle = 0.0f;
	// Scripted input (SetScriptedInput): overrides the pilot's while ScriptedSeconds > 0.
	float ScriptedThrottle = 0.0f, ScriptedYaw = 0.0f, ScriptedBrake = 0.0f, ScriptedPitch = 0.0f, ScriptedRoll = 0.0f, ScriptedSeconds = 0.0f;

	// View.
	float HeadYaw = 0.0f, HeadPitch = -6.0f;
	bool bChaseCamera = false;
	/** The control under the pilot's view: one of CockpitControls or one AVUI added (bezel keys, radio knobs). */
	TWeakObjectPtr<UPrimitiveComponent> FocusedControl;
	TArray<TWeakObjectPtr<UPrimitiveComponent>> ExternalControls;
	bool bExternalInstruments = false;
	FText LastPublishedPrompt;

	// Cockpit state.
	float CanopyOpen01 = 1.0f;
	bool bCanopyWantsOpen = true;
	bool bLandingLight = false;
	float PropAngle = 0.0f;
	float InstrumentTimer = 0.0f;

	// Look: one material instance per kind for the whole aircraft, and the weather it has collected.
	UPROPERTY(Transient) TObjectPtr<UMaterialInstanceDynamic> SurfaceMID;
	UPROPERTY(Transient) TObjectPtr<UMaterialInstanceDynamic> GlassMID;
	UPROPERTY(Transient) TObjectPtr<UMaterialInstanceDynamic> PropMID;
	int32 BuiltWindingSign = 0;
	FIntPoint BladeSections = FIntPoint::ZeroValue, DiscSections = FIntPoint::ZeroValue;   // first, count
	FIntPoint WellOpenSections = FIntPoint::ZeroValue, WellClosedSections = FIntPoint::ZeroValue;
	FQuat SurfaceRest[6];
	TArray<float> WheelSpin, WheelRate; // per leg: angle (rad), rate (rad/s)
	FVector4f LookOverride = FVector4f(-1.0f, -1.0f, -1.0f, -1.0f); // wet, frost, snow, dust
	float Wet01 = 0.0f, Frost01 = 0.0f, Snow01 = 0.0f, Dust01 = 0.0f;
	float RainRate = 0.0f, SnowRate = 0.0f, DustRate = 0.0f; // from the weather, sampled once a second
	float LookTimer = 0.0f, WeatherTimer = 0.0f, BeaconPhase = 0.0f;

	// Seat.
	TWeakObjectPtr<AActor> Occupant;
	bool bExitHeld = false;
	float ExitHeldSeconds = 0.0f;
	FAVExitHint ExitHint;

	bool bServicesRegistered = false;
	FDelegateHandle SteppedHandle;
	FDelegateHandle OverlayHandle;
};
