// Copyright AetherVoxel. All rights reserved.
//
// AAVRocket — the Kestrel: a two-stage launcher whose upper stage is a crewed orbital shuttle that
// flies to orbit, re-enters belly first and lands on its legs (AV::Rocket, AVRocketModel.h).
//
//   Physics     UAVRocketMovementComponent (staging, mass flow, slender-body aerodynamics, thrust
//               vector + flap + RCS attitude control, thermal protection, guidance) in the body's
//               rotating frame; dropped stages keep flying as AAVRocketDebris.
//   Geometry    generated, not imported (AV::Rocket::Mesh, from the same RocketSpec): shuttle hull
//               with tiled belly and nose cap, cabin windows and lining, booster with interstage
//               and fins, engine bells on gimbals, four entry flaps on their hinges, landing legs,
//               exhaust plumes. The actor's origin is the vehicle's reference point (shuttle base).
//   Materials   /Game/AVFlight/Rocket/M_AVRocketHull, _Glass, _Nozzle, _Plume
//               and /Game/AVFlight/Vehicles/M_AVVehicleSurface for the detail (av_setup_vehicles.py)
//               (Tools/Editor/av_setup_rocket.py) as dynamic instances driven by the thermal state:
//                 HeatTiles 0..1   belly / nose-cap tiles (300 K -> limit: glow)
//                 HeatSteel 0..1   bare dorsal skin (heat-bluing, then the limit)
//                 NozzleHeat 0..1  the bells of the burning stage (cherry red to white)
//                 Soot 0..1        exhaust soot on the base, accumulated with burn time
//                 Frost 0..1       cryogenic tank frost on the pad and early in the ascent
//                 Damage 0..1      1 - integrity
//                 Glow, Throttle   plumes: intensity and throttle (vacuum widens them)
//               Without the assets the engine's BasicShapeMaterial stands in, tinted per part.
//   Cockpit     a seat facing the dorsal windows (head toward the nose), a panel with the AVUI
//               glass cockpit (IAVCockpitDisplayHost: PFD, MFD, radio head) and fallback text
//               instruments, clickable controls (engines, guidance, RCS, stage, lights).
//   Boarding    IAVInteractable + IAVSeatOccupant handshake, as the aircraft and the saucer: E at
//               the base of the bottom stage (BoardingZone) or anywhere on the hull; F (hold) leaves
//               when standing on the ground and inherits the hull point's velocity.
//   Travel      IAVOrbitalVehicle (rails, warp, cruise, autopilot) through AVOrbital.
//
// Controls (default Enhanced Input built at runtime):
//   W/S pitch   A/D yaw   Q/E roll   Shift/Ctrl throttle up/down   X full   Z cut
//   Space ignite (engines off) / stage (engines running)   T RCS   L lights
//   1 MANUAL  2 HOLD  3 PROGRADE  4 RETROGRADE  5 VERTICAL  6 ASCENT (to orbit)  7 LAND (deorbit and land)
//   V camera   C recentre view   F hold to leave   LMB cockpit control   J cruise   N nav target
//   U autopilot   . / , warp   Mouse look

#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Pawn.h"
#include "AVCoreTypes.h"
#include "Contracts/AVCockpitBus.h"
#include "Contracts/AVCockpitDisplays.h"
#include "Contracts/AVInteractable.h"
#include "Contracts/AVListenerContextProvider.h"
#include "Contracts/AVOrbitalTravel.h"
#include "Contracts/AVStreamingFocus.h"
#include "AVCockpitControlComponent.h"
#include "AVExitHint.h"
#include "Pure/AVRocketModel.h"
#include "AVRocket.generated.h"

class UBoxComponent;
class UCameraComponent;
class USpringArmComponent;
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
class UAVRocketMovementComponent;
class UAVSolidComponent;

/**
 * A dropped stage: its hull, fins, feet and engines as one procedural mesh with collision, placed
 * every frame by the rocket's movement component (StepDebris).
 */
UCLASS(NotPlaceable)
class AVFLIGHT_API AAVRocketDebris : public AActor
{
	GENERATED_BODY()

public:
	AAVRocketDebris(const FObjectInitializer& ObjectInitializer);

	/** Build the stage's geometry (vehicle coordinates) and paint it. */
	void Build(const AV::Rocket::RocketSpec& Spec, int32 Stage, bool bRightHanded, UMaterialInterface* HullMaterial,
		UMaterialInterface* NozzleMaterial, UMaterialInterface* DetailMaterial, float Soot01);

protected:
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Rocket") TObjectPtr<UProceduralMeshComponent> Mesh;
};

UCLASS(Config = Game)
class AVFLIGHT_API AAVRocket : public APawn,
	public IAVCockpitBus,
	public IAVStreamingFocus,
	public IAVListenerContextProvider,
	public IAVInteractable,
	public IAVOrbitalVehicle,
	public IAVCockpitDisplayHost
{
	GENERATED_BODY()

public:
	AAVRocket(const FObjectInitializer& ObjectInitializer);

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

	virtual void GetCockpitDisplayMounts(TArray<FAVCockpitDisplayMount>& Out) const override;
	virtual bool IsCockpitOccupied() const override { return Occupant.IsValid() || IsPlayerControlled(); }
	virtual void SetExternalInstrumentsActive(bool bActive) override;
	virtual void AddCockpitInteractable(UPrimitiveComponent* Control) override;
	virtual void RemoveCockpitInteractable(UPrimitiveComponent* Control) override;

	// --- Gameplay API --------------------------------------------------------------------------

	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Rocket")
	void OperateCockpitControl(EAVCockpitControl Control);

	bool IsCockpitControlUsable(const AActor* Interactor) const;

	/** Leave the seat (onto the ground, or anywhere when bForce). False if nobody is aboard. */
	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Rocket")
	bool ExitRocket(bool bForce);

	UFUNCTION(BlueprintPure, Category = "AetherVoxel|Rocket")
	bool IsOccupied() const { return Occupant.IsValid(); }

	UFUNCTION(BlueprintPure, Category = "AetherVoxel|Rocket")
	bool IsWrecked() const;

	/** Full tanks, cold tiles, upright on the ground below: the whole stack (on its clamps) or the shuttle alone. */
	void Refit(bool bFullStack);

	/** Board the local player without walking up to it (debug: AV.Rocket.Board). */
	bool BoardPawn(APawn* Pawn);

	/** Choose a guidance mode (the pure model starts its phases over on a change). */
	void SetGuidance(AV::Rocket::RocketGuidance Mode);

	/** Automatic ascent to a circular orbit TargetKm above the mean radius (<= 0: the body's default). */
	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Rocket")
	void StartAscent(double TargetKm = 0.0);

	/** Automatic deorbit (if in orbit), entry and powered landing. */
	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Rocket")
	void StartLanding();
	/** Seconds until a planned deorbit burn (StartLanding over a world with oceans waits for a burn
	 *  time whose touchdown is on land), or -1 when none is pending. */
	double GetDeorbitWaitSeconds() const;
	/** Where the last deorbit plan expected the touchdown (unit direction, frame-local); false if none. */
	bool GetPlannedTouchdown(FVector3d& OutDirection) const { OutDirection = PlannedTouchdown; return bPlannedTouchdown; }

	/** Drop the bottom stage now (false when only the shuttle is left). */
	bool StageNow();

	/** Default circular orbit for the current body (m above the mean radius): above the air, or 30 km. */
	double DefaultOrbitAltitude() const;

	UAVRocketMovementComponent* GetRocketMovement() const { return RocketMovement; }

	/** Start building the generated geometry on a worker, so spawning only uploads it. */
	static void PrewarmGeometry();

	/** Rebuild the generated meshes (after AV.Rocket.FlipWinding). */
	void RebuildMeshes();

	// --- Configuration -------------------------------------------------------------------------

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Rocket|Look") TSoftObjectPtr<UMaterialInterface> HullMaterial;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Rocket|Look") TSoftObjectPtr<UMaterialInterface> GlassMaterial;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Rocket|Look") TSoftObjectPtr<UMaterialInterface> NozzleMaterial;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Rocket|Look") TSoftObjectPtr<UMaterialInterface> PlumeMaterial;
	/** Hatches, pods, legs, hoops and cabin: the shared vehicle material (Tools/Editor/av_setup_vehicles.py). */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Rocket|Look") TSoftObjectPtr<UMaterialInterface> DetailMaterial;
	/** Steps around the axis: 128 keeps a 3 m hull silhouette smooth from the cockpit to the pad. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Rocket|Look", meta = (ClampMin = "32", ClampMax = "512")) int32 MeshSegments = 128;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Rocket|Input") TObjectPtr<UInputMappingContext> RocketMappingContext = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Rocket|Input") TObjectPtr<UInputAction> PitchAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Rocket|Input") TObjectPtr<UInputAction> YawAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Rocket|Input") TObjectPtr<UInputAction> RollAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Rocket|Input") TObjectPtr<UInputAction> ThrottleAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Rocket|Input") TObjectPtr<UInputAction> FullThrottleAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Rocket|Input") TObjectPtr<UInputAction> CutThrottleAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Rocket|Input") TObjectPtr<UInputAction> IgniteStageAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Rocket|Input") TObjectPtr<UInputAction> RcsAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Rocket|Input") TObjectPtr<UInputAction> LightAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Rocket|Input") TArray<TObjectPtr<UInputAction>> GuidanceActions;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Rocket|Input") TObjectPtr<UInputAction> LookAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Rocket|Input") TObjectPtr<UInputAction> CameraAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Rocket|Input") TObjectPtr<UInputAction> RecenterAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Rocket|Input") TObjectPtr<UInputAction> ExitAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Rocket|Input") TObjectPtr<UInputAction> ClickAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Rocket|Input") TObjectPtr<UInputAction> CruiseAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Rocket|Input") TObjectPtr<UInputAction> NavTargetAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Rocket|Input") TObjectPtr<UInputAction> AutopilotAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Rocket|Input") TObjectPtr<UInputAction> WarpUpAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Rocket|Input") TObjectPtr<UInputAction> WarpDownAction = nullptr;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Rocket") float LookSensitivity = 0.6f;
	/** Looking down at the panel from the seat (degrees). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Rocket") float RestHeadPitch = -18.0f; // panel low in view, the window band above it
	/** Throttle change per second with Shift/Ctrl held. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Rocket") float ThrottleRate = 0.6f;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Rocket") float ExitHoldSeconds = 0.35f;
	/** Leaving anywhere but standing still on the ground needs this long a hold. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Rocket") float ForceExitHoldSeconds = 2.5f;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Rocket") float MaxStepOutSpeed = 1.5f;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Rocket") FName StreamingFocusKey = TEXT("Vehicle");

protected:
	/** Root: the shuttle's hull (with the stack's convex collision). */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Rocket") TObjectPtr<UProceduralMeshComponent> ShipMesh;
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Rocket") TObjectPtr<UProceduralMeshComponent> ShipLegsMesh;
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Rocket") TObjectPtr<UProceduralMeshComponent> BoosterMesh;
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Rocket") TObjectPtr<UProceduralMeshComponent> InteriorMesh;
	/** Hard-surface detail (AV::Rocket::DetailMesh): looks only, no collision. Shown with the part it sits on. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Rocket") TObjectPtr<UProceduralMeshComponent> ShipDetailMesh;
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Rocket") TObjectPtr<UProceduralMeshComponent> ShipLegDetailMesh;
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Rocket") TObjectPtr<UProceduralMeshComponent> BoosterDetailMesh;
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Rocket") TArray<TObjectPtr<UProceduralMeshComponent>> ShipEngines;
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Rocket") TArray<TObjectPtr<UProceduralMeshComponent>> BoosterEngines;
	/** One per engine, children of the engines (booster plumes first, then the shuttle's). */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Rocket") TArray<TObjectPtr<UProceduralMeshComponent>> Plumes;
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Rocket") TArray<TObjectPtr<UProceduralMeshComponent>> Flaps;
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Rocket") TObjectPtr<UAVFrameAnchorComponent> FrameAnchor;
	/** Visibility-only box around the base of the bottom stage: E boards from there. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Rocket") TObjectPtr<UBoxComponent> BoardingZone;
	/** Solid to pawns only: the gap between the ground and the engine bay, where a walker would end up inside the bells. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Rocket") TObjectPtr<UAVSolidComponent> Skirt;
	/** The hull for collisions: boxes along its outline. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Rocket") TObjectPtr<UAVSolidComponent> HullSolid;
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Rocket") TObjectPtr<UAVRocketMovementComponent> RocketMovement;
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Rocket") TObjectPtr<USceneComponent> Seat;
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Rocket") TObjectPtr<USceneComponent> Head;
	/** The instrument panel's frame: +X faces the pilot, +Z is the pilot's up (toward the nose). */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Rocket") TObjectPtr<USceneComponent> Panel;
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Rocket") TObjectPtr<UCameraComponent> PilotCamera;
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Rocket") TObjectPtr<USpringArmComponent> ChaseArm;
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Rocket") TObjectPtr<UCameraComponent> ChaseCamera;
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Rocket") TObjectPtr<USpotLightComponent> LandingLight;
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Rocket") TObjectPtr<UPointLightComponent> CabinLight;
	/** Exhaust light under the burning stage. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Rocket") TObjectPtr<UPointLightComponent> ExhaustLight;

	UPROPERTY(VisibleAnywhere, Category = "AetherVoxel|Rocket|Cockpit") TObjectPtr<UTextRenderComponent> FlightText;
	UPROPERTY(VisibleAnywhere, Category = "AetherVoxel|Rocket|Cockpit") TObjectPtr<UTextRenderComponent> OrbitText;
	UPROPERTY(VisibleAnywhere, Category = "AetherVoxel|Rocket|Cockpit") TObjectPtr<UTextRenderComponent> Annunciator;
	UPROPERTY(VisibleAnywhere, Category = "AetherVoxel|Rocket") TObjectPtr<UTextRenderComponent> BoardPrompt;
	UPROPERTY(VisibleAnywhere, Category = "AetherVoxel|Rocket|Cockpit") TArray<TObjectPtr<UAVCockpitControlComponent>> CockpitControls;

	UPROPERTY(Transient) TArray<TObjectPtr<UMaterialInstanceDynamic>> SkinMIDs;
	UPROPERTY(Transient) TArray<TObjectPtr<UMaterialInstanceDynamic>> NozzleMIDs;
	UPROPERTY(Transient) TArray<TObjectPtr<UMaterialInstanceDynamic>> PlumeMIDs;
	UPROPERTY(Transient) TObjectPtr<UMaterialInstanceDynamic> DetailMID;
	UPROPERTY(Transient) TObjectPtr<UMaterialInstanceDynamic> CabinMID;

private:
	UTextRenderComponent* MakeText(FName Name, USceneComponent* Parent, const FVector& LocM, const FRotator& Rot, float SizeCm);
	UAVCockpitControlComponent* MakeControl(FName Name, EAVCockpitControl Control, const FVector& PanelLocM);
	void BuildGeometry();
	void BuildDetail(bool bRightHanded);
	/** Upload the next part of the detail; false when all of it is there. */
	bool UploadNextDetail();
	void ApplyMaterials();
	void BuildDefaultInput();
	void RegisterServices();
	void UnregisterServices();
	void OnRocketStepped(double StepSeconds);
	AActor* SpawnDebris(const AV::Rocket::DebrisState& Debris);
	void UpdateStackVisibility();
	void UpdateCockpitState();
	void UpdateVisuals(float DeltaSeconds);
	void UpdateInstruments();
	void UpdateCockpitFocus();
	void PublishCockpitPrompt();
	void UpdateExitHold(float DeltaSeconds);
	void UpdateBoarding();
	void CollectOverlay(TArray<FString>& Lines) const;
	FTransform MakeExitTransform() const;
	IAVOrbitalNavigation* GetNavigation() const;
	void Flash(const FString& Message, float Seconds = 4.0f);

	void OnPitch(const FInputActionValue& V);
	void OnYaw(const FInputActionValue& V);
	void OnRoll(const FInputActionValue& V);
	void OnThrottle(const FInputActionValue& V);
	void TakeOverOnGround();
	void OnFullThrottle(const FInputActionValue& V);
	void OnCutThrottle(const FInputActionValue& V);
	void OnIgniteStage(const FInputActionValue& V);
	void OnRcs(const FInputActionValue& V) { OperateCockpitControl(EAVCockpitControl::Rcs); }
	void OnLight(const FInputActionValue& V) { OperateCockpitControl(EAVCockpitControl::LandingLight); }
	void OnGuidance0(const FInputActionValue& V) { SetGuidance(AV::Rocket::RocketGuidance::Off); }
	void OnGuidance1(const FInputActionValue& V) { SetGuidance(AV::Rocket::RocketGuidance::Hold); }
	void OnGuidance2(const FInputActionValue& V) { SetGuidance(AV::Rocket::RocketGuidance::Prograde); }
	void OnGuidance3(const FInputActionValue& V) { SetGuidance(AV::Rocket::RocketGuidance::Retrograde); }
	void OnGuidance4(const FInputActionValue& V) { SetGuidance(AV::Rocket::RocketGuidance::Vertical); }
	void OnGuidance5(const FInputActionValue& V) { StartAscent(0.0); }
	void OnGuidance6(const FInputActionValue& V) { StartLanding(); }
	void OnLook(const FInputActionValue& V);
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

	float PitchInput = 0.0f, YawInput = 0.0f, RollInput = 0.0f, ThrottleInput = 0.0f;
	float HeadYaw = 0.0f, HeadPitch = -32.0f;
	bool bChaseCamera = false;
	bool bLights = false;
	/** Stage control: the first press arms it, a second within 3 s fires. */
	float StageArmedSeconds = 0.0f;
	bool bDeorbitPending = false;
	double DeorbitAtSimTime = 0.0;
	bool bPlannedTouchdown = false;
	FVector3d PlannedTouchdown = FVector3d::ZeroVector;
	/** Plans the deorbit burn time (see AVRocketPlanner.h). False: burn now. */
	bool PlanDeorbit(double& OutDelaySeconds);
	TWeakObjectPtr<UPrimitiveComponent> FocusedControl;
	TArray<TWeakObjectPtr<UPrimitiveComponent>> ExternalControls;
	bool bExternalInstruments = false;
	FText LastPublishedPrompt;

	// Look state integrated per frame.
	float Soot01 = 0.0f;
	float BurnSeconds = 0.0f;
	float Frost01 = 1.0f;
	float InstrumentTimer = 0.0f;
	int32 BuiltWindingSign = 0;
	int32 NextDetail = -1; // next detail part to upload, -1 when done
	int32 ShownFirstStage = -1;
	/** Head base rotation: the seat faces the dorsal windows with the nose overhead. */
	FQuat HeadBase = FQuat::Identity;

	TWeakObjectPtr<AActor> Occupant;
	bool bExitHeld = false;
	float ExitHeldSeconds = 0.0f;
	FAVExitHint ExitHint;
	bool bPilotAboard = false; // a body sat down and has not left: notices when it vanishes
	FString FlashText;
	float FlashSeconds = 0.0f;
	FString LastFailure;

	bool bServicesRegistered = false;
	FDelegateHandle SteppedHandle;
	FDelegateHandle OverlayHandle;
};
