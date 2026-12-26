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
//               within ~3.5 m of the landed disc's rim (BoardingZone; the Skirt stops a walker 1.3 m outside it), with a floating prompt; leaving inherits the hull point's
//               velocity. On a gas giant there is nowhere to step out to: F asks twice.
//   Travel      IAVOrbitalVehicle (rails, warp, cruise, autopilot) through AVOrbital.
//   Vector      point and go on the inertial field drive (AV::Saucer::VectorFlyByWire): 0.1 m/s to
//               45,000 km/h along the nose, all stop and hold in place anywhere (in a jet stream,
//               over a planet, in space), envelope protection that keeps the hull alive.
//   Wormhole    B opens a wormhole to the nav target (N): a 4 s charge (the mouth irises open
//               ahead, its throat bending the stars), a 1.6 s transit (the saucer lunges through,
//               a tunnel of streaks, a white-out under which the jump happens) and a 2.2 s exit
//               (out of a second mouth, the view springs back). It comes out in front of that body,
//               on its day side, at rest and facing it, holding there in Vector (AVOrbital
//               IAVOrbitalNavigation::JumpTo). The whole look is Pure/AVWormholeFx.h. A jump costs
//               a third of the shield store.
//
// Controls (default Enhanced Input built at runtime):
//   STATION/DRIFT  W/S forward/back   A/D strafe   Q/E yaw   Shift/Ctrl climb/descend
//   VECTOR         W/S nose down/up   A/D roll (wings level when released)   Q/E yaw
//                  Shift/Space faster  Ctrl slower (x10 per 2 s held; a tap is fine control)
//                  Z all stop and hold   P envelope protection on/off
//   DIRECT         stick = rates, Shift/Ctrl lift throttle
//   X assist (STATION -> DRIFT -> VECTOR; hold X 1 s for DIRECT)   G legs   H shield   I drive   L lights
//   V camera   C recentre view   F hold to leave   LMB cockpit control   J cruise  N nav target
//   U autopilot   B wormhole jump to the nav target   . / , warp   Mouse look
//   Gamepad: left stick translate, shoulders yaw, triggers climb/descend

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
#include "AVExitHint.h"
#include "Pure/AVSaucerModel.h"
#include "Pure/AVWormholeFx.h"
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
class UAVSolidComponent;
struct FAVSaucerLayerReadout;

/** Wormhole jump sequence (not reflected). */
enum class EAVSaucerJumpPhase : uint8
{
	Idle,
	Charging,   // the mouth irises open ahead (B cancels)
	Transit,    // the saucer lunges through: tunnel, white-out; the jump happens under the flash
	Arrival,    // out of a second mouth that sweeps behind and collapses; the view settles
};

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

	/** The way on after a lost hull (Z in a wreck): a new hull hovering in Station where the wreck is, clear of ground and water. */
	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Saucer")
	void Refit();

	/** Board the local player without walking up to it (debug: AV.Saucer.Board). */
	bool BoardPawn(APawn* Pawn);

	/** Change the fly-by-wire mode with the hand-over each mode needs (no drop, no lurch). */
	void SetAssist(AV::Saucer::SaucerAssist Mode);

	/** Vector mode at this speed along the nose (m/s; 0 = all stop and hold). Switches to Vector. */
	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Saucer")
	void SetVectorSpeed(double MetresPerSecond);

	/** All stop: Vector mode, setpoint 0, hold the point where it comes to rest. */
	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Saucer")
	void AllStop();

	/**
	 * Scripted stick input for tests with nobody at the keyboard (AV.Saucer.Input): forward,
	 * strafe, yaw and collective (-1..1, as the keys) held for Seconds, then released. In Station
	 * (the default assist) collective is the climb rate and release holds the point.
	 */
	void SetScriptedInput(float InForward, float InStrafe, float InYaw, float InCollective, float Seconds);
	/** Scripted hover: climb or sink to HeightM above the ground and hold it for Seconds (AV.Saucer.Hover). */
	void SetScriptedHover(double HeightM, float Seconds);
	bool IsScriptedInputActive() const { return ScriptedSeconds > 0.0f; }
	/** Ground below the hull probe, m (very large with no ground in reach). */
	double GetGroundDistance() const;

	/**
	 * Open a wormhole to BodyId (None = the nav target): charge, then jump to the front of that body.
	 * False with a reason on the annunciator (and in OutWhy) when it cannot start.
	 */
	bool StartWormholeJump(FName BodyId, FString* OutWhy = nullptr);
	void CancelWormholeJump();
	bool IsJumping() const { return JumpPhase != EAVSaucerJumpPhase::Idle; }
	/** Seconds since the last completed jump (large when none yet). */
	float GetSecondsSinceJump() const { return SecondsSinceJump; }
	FName GetLastJumpTarget() const { return LastJumpTarget; }

	/** Start building the generated detail on a worker, so spawning only uploads it. */
	static void PrewarmGeometry();

	UAVSaucerMovementComponent* GetSaucerMovement() const { return SaucerMovement; }

	/** Rebuild the generated hull (after AV.Saucer.FlipWinding or a change of segment count). */
	void RebuildHull();

	// --- Configuration -------------------------------------------------------------------------

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer|Look") TSoftObjectPtr<UMaterialInterface> HullMaterial;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer|Look") TSoftObjectPtr<UMaterialInterface> GlassMaterial;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer|Look") TSoftObjectPtr<UMaterialInterface> GlowMaterial;
	/** Hatches, legs and cabin (Pure/AVSaucerDetailMesh.h): the vehicle material of Tools/Editor/av_setup_vehicles.py. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer|Look") TSoftObjectPtr<UMaterialInterface> DetailMaterial;
	/** Wormhole materials (Tools/Editor/av_setup_saucer.py). Missing ones fall back to the glow material. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer|Look") TSoftObjectPtr<UMaterialInterface> WormholeRingMaterial;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer|Look") TSoftObjectPtr<UMaterialInterface> WormholeThroatMaterial;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer|Look") TSoftObjectPtr<UMaterialInterface> WormholeTunnelMaterial;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer|Look") TSoftObjectPtr<UMaterialInterface> WormholePostMaterial;
	/** Steps around the spin axis: 192 keeps the rim silhouette smooth at arm's length. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer|Look", meta = (ClampMin = "32", ClampMax = "512")) int32 HullSegments = 192;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer|Input") TObjectPtr<UInputMappingContext> SaucerMappingContext = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer|Input") TObjectPtr<UInputAction> ForwardAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer|Input") TObjectPtr<UInputAction> StrafeAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer|Input") TObjectPtr<UInputAction> YawAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer|Input") TObjectPtr<UInputAction> CollectiveAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer|Input") TObjectPtr<UInputAction> LookAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer|Input") TObjectPtr<UInputAction> AssistAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Saucer|Input") float AssistHoldSeconds = 1.0f;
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
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer|Input") TObjectPtr<UInputAction> HoldAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer|Input") TObjectPtr<UInputAction> JumpAction = nullptr;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer|Input") TObjectPtr<UInputAction> ProtectionAction = nullptr;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Saucer") float LookSensitivity = 0.6f;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Saucer") float RestHeadPitch = -14.0f;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Saucer") float ExitHoldSeconds = 0.35f;
	/** Leaving away from the ground (or on a gas giant) needs this long a hold: there is nothing to stand on. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Saucer") float ForceExitHoldSeconds = 2.5f;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Saucer") float MaxStepOutSpeed = 2.0f;
	/** Where a pilot stands after stepping out (body metres: beside the rim, by the boarding leg). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Saucer") FVector ExitOffset = FVector(-9.3, 0.0, -1.2);
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Saucer") FName StreamingFocusKey = TEXT("Vehicle");

	/** Wormhole: seconds of charge before the jump, and its cost from the shield store (J). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Saucer|Wormhole") float JumpChargeSeconds = 4.0f;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Saucer|Wormhole") double JumpEnergy = 3.0e8;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Saucer|Wormhole") float JumpCooldownSeconds = 8.0f;
	/** Mouth radius (m) at full charge and its distance ahead of the saucer. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Saucer|Wormhole") float WormholeRadius = 18.0f;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Saucer|Wormhole") float WormholeDistance = 45.0f;
	/** Length (s) of the tunnel transit and of the exit (AV::Saucer::WormholeFx timeline). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Saucer|Wormhole") float WormholeTransitSeconds = 1.6f;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Saucer|Wormhole") float WormholeExitSeconds = 2.2f;
	/** Camera shake at its peak (degrees), and the tunnel's radius and half length (m). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Saucer|Wormhole") float WormholeShakeDegrees = 1.4f;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Saucer|Wormhole") float WormholeTunnelRadius = 26.0f;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Saucer|Wormhole") float WormholeTunnelHalfLength = 450.0f;
	/** Ring plasma colour, and the light that shows through the throat for each destination. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Saucer|Wormhole") FLinearColor WormholeColor = FLinearColor(0.35f, 0.75f, 1.0f);
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AetherVoxel|Saucer|Wormhole") TMap<FName, FLinearColor> WormholeDestinationColors;

	/** Its frame anchor: IsAway() while it waits on another body. */
	UAVFrameAnchorComponent* GetFrameAnchor() const { return FrameAnchor; }

protected:
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer") TObjectPtr<UProceduralMeshComponent> HullMesh;
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer") TObjectPtr<UAVFrameAnchorComponent> FrameAnchor;
	/**
	 * The space around and under the landed disc, answering only Visibility traces: the player's
	 * interaction trace (2.6 m) otherwise passes under a rim that sits above head height, so E
	 * would only work pressed against the hull (Kanpeki). Enabled while landed and empty.
	 */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer") TObjectPtr<UBoxComponent> BoardingZone;
	/**
	 * What keeps a walker out from under the landed disc: solid to pawns only, from the ground to the rim.
	 * The rim is 2.25 m up and the hull falls to 0.8 m further in, so without it a runner is wedged under
	 * the hull with the camera against it.
	 */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer") TObjectPtr<UAVSolidComponent> Skirt;
	/** The hull for collisions: boxes along its outline. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer") TObjectPtr<UAVSolidComponent> HullSolid;
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer") TObjectPtr<UAVSaucerMovementComponent> SaucerMovement;
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer") TObjectPtr<USceneComponent> Seat;
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer") TObjectPtr<USceneComponent> Head;
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer") TObjectPtr<UCameraComponent> PilotCamera;
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer") TObjectPtr<USpringArmComponent> ChaseArm;
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer") TObjectPtr<UCameraComponent> ChaseCamera;
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer") TObjectPtr<USpotLightComponent> BellyLight;
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer") TObjectPtr<UPointLightComponent> CabinLight;
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer") TArray<TObjectPtr<UPointLightComponent>> NavLights;
	/** Hatches, louvres, thruster pods and lamps on the hull, and the leg bays (open or closed). */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer") TObjectPtr<UProceduralMeshComponent> DetailMesh;
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer") TObjectPtr<UProceduralMeshComponent> BayMesh;
	/** One procedural mesh per landing leg, moved with its compression. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer") TArray<TObjectPtr<UProceduralMeshComponent>> Legs;
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer") TObjectPtr<UProceduralMeshComponent> Interior;
	/** The wormhole: a glowing mouth (torus) and its throat (thin lens), hidden until a jump charges. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer|Wormhole") TObjectPtr<UProceduralMeshComponent> WormholeMouth;
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer|Wormhole") TObjectPtr<UProceduralMeshComponent> WormholeThroat;
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer|Wormhole") TObjectPtr<UPointLightComponent> WormholeLight;
	/** The tunnel the saucer flies through during the transit (a spindle along the nose). */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Saucer|Wormhole") TObjectPtr<UProceduralMeshComponent> WormholeTunnel;

	UPROPERTY(VisibleAnywhere, Category = "AetherVoxel|Saucer|Cockpit") TObjectPtr<UTextRenderComponent> FlightText;
	UPROPERTY(VisibleAnywhere, Category = "AetherVoxel|Saucer|Cockpit") TObjectPtr<UTextRenderComponent> HullText;
	UPROPERTY(VisibleAnywhere, Category = "AetherVoxel|Saucer|Cockpit") TObjectPtr<UTextRenderComponent> AirText;
	UPROPERTY(VisibleAnywhere, Category = "AetherVoxel|Saucer|Cockpit") TObjectPtr<UTextRenderComponent> Annunciator;
	/** "E  Board saucer", floating over the rim toward a player on foot nearby (no HUD needed). */
	UPROPERTY(VisibleAnywhere, Category = "AetherVoxel|Saucer") TObjectPtr<UTextRenderComponent> BoardPrompt;
	UPROPERTY(VisibleAnywhere, Category = "AetherVoxel|Saucer|Cockpit") TArray<TObjectPtr<UAVCockpitControlComponent>> CockpitControls;

	UPROPERTY(Transient) TArray<TObjectPtr<UMaterialInstanceDynamic>> HullMIDs;
	UPROPERTY(Transient) TObjectPtr<UMaterialInstanceDynamic> MouthMID;
	UPROPERTY(Transient) TObjectPtr<UMaterialInstanceDynamic> ThroatMID;
	UPROPERTY(Transient) TObjectPtr<UMaterialInstanceDynamic> TunnelMID;
	UPROPERTY(Transient) TObjectPtr<UMaterialInstanceDynamic> PostMID;

private:
	UTextRenderComponent* MakeText(FName Name, const FVector& LocM, const FRotator& Rot, float SizeCm);
	UAVCockpitControlComponent* MakeControl(FName Name, EAVCockpitControl Control, const FVector& LocM);
	void BuildGeometry();
	void BuildDetail(bool bRightHanded);
	void UpdateDetail(float SkinHeat, float Frost, float Damage, bool bNavOn);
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
	/** The skirt is solid while landed; a player who is under the hull by then is set down beside the rim. */
	void CollectOverlay(TArray<FString>& Lines) const;
	FTransform MakeExitTransform(const FVector& OffsetM) const;
	IAVOrbitalNavigation* GetNavigation() const;
	bool SampleGasLayer(FAVSaucerLayerReadout& Out) const;

	void OnForward(const FInputActionValue& V);
	void OnStrafe(const FInputActionValue& V);
	void OnYaw(const FInputActionValue& V);
	void OnCollective(const FInputActionValue& V);
	void OnLook(const FInputActionValue& V);
	void OnAssist(const FInputActionValue& V);
	void OnAssistHeld(const FInputActionValue& V);
	void OnAssistReleased(const FInputActionValue& V);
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
	void OnHold(const FInputActionValue& V) { if (IsWrecked()) { Refit(); } else { AllStop(); } }
	void OnJump(const FInputActionValue& V);
	void OnProtection(const FInputActionValue& V);
	void UpdateWormhole(float DeltaSeconds);
	/** Apply one frame of the wormhole timeline to the meshes, light, cameras and post-process. */
	void ApplyWormholeFx(const AV::Saucer::WormholeFx::Frame& F, float DeltaSeconds);
	AV::Saucer::WormholeFx::Timing MakeWormholeTiming() const;
	void BeginWormholeCollapse();
	bool PerformWormholeTeleport();
	void Flash(const FString& Message, float Seconds = 4.0f);

	FAVCockpitState CockpitState;

	float ForwardInput = 0.0f, StrafeInput = 0.0f, YawInput = 0.0f, CollectiveInput = 0.0f;
	// Scripted input (SetScriptedInput): overrides the pilot's while ScriptedSeconds > 0.
	float ScriptedForward = 0.0f, ScriptedStrafe = 0.0f, ScriptedYaw = 0.0f, ScriptedCollective = 0.0f, ScriptedSeconds = 0.0f;
	double ScriptedHoverM = 0.0; // > 0: collective closes on this height above the ground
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
	UPROPERTY(Transient) TObjectPtr<UMaterialInstanceDynamic> DetailMID;
	FIntPoint BayOpenSections = FIntPoint::ZeroValue, BayClosedSections = FIntPoint::ZeroValue; // first, count

	TWeakObjectPtr<AActor> Occupant;
	bool bExitHeld = false;
	float ExitHeldSeconds = 0.0f;
	FAVExitHint ExitHint;

	// Wormhole jump.
	EAVSaucerJumpPhase JumpPhase = EAVSaucerJumpPhase::Idle;
	float JumpTimer = 0.0f;
	float SecondsSinceJump = 1.0e6f;
	FName JumpTarget;
	FName LastJumpTarget;
	bool bJumpTeleported = false;
	// Wormhole animation state: the frame shown last (a cancel collapses from it), the collapse
	// clock, and phases integrated from the timeline's rates so speed changes never jump.
	AV::Saucer::WormholeFx::Frame WormholeFrame;
	AV::Saucer::WormholeFx::Frame CollapseFrom;
	float CollapseTimer = -1.0f;   // < 0: no collapse running
	double WormholeSwirlPhase = 0.0;
	double WormholeTravel = 0.0;
	double WormholeClock = 0.0;
	FLinearColor JumpDestColor = FLinearColor(0.4f, 0.7f, 1.0f);
	bool bWormholeFxShown = false;
	bool bWormholeMaterials = false; // the authored wormhole materials loaded (else the glow fallback)
	FRotator WormholeShake = FRotator::ZeroRotator;
	FString FlashText;
	/** X: a press cycles the assisted modes; holding it AssistHoldSeconds selects DIRECT (no overshooting into it). */
	double AssistPressTime = -1.0;
	bool bAssistHoldDone = false;
	float FlashSeconds = 0.0f;

	/** Warnings as the hull wears: the next share of it to announce, and whether its loss has been. */
	void WatchHull();
	/** A wreck takes no commands: says so and returns true. */
	bool RefuseAsWreck();
	double NextHullWarning = 0.75;
	bool bHullLossTold = false;
	bool bOverLimitTold = false;

	bool bServicesRegistered = false;
	FDelegateHandle SteppedHandle;
	FDelegateHandle OverlayHandle;
};
