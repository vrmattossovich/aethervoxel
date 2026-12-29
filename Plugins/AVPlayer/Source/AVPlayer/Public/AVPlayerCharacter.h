// Copyright AetherVoxel. All rights reserved.
//
// AAVPlayerCharacter — the on-foot player on curved, rebasing, frame-switching worlds.
//
// Per-frame flow (game thread)
//   PrePhysics   Character::Tick
//                  1. Body frame: parallel-transport the GravityBasis to -gravity, apply yaw
//                     input, clamp pitch. Hand the body rotation to the movement component
//                     and write a world-space ControlRotation for aim/AI consumers.
//                  2. Movement input -> world directions from the basis (walk), from the view
//                     (zero-g thrusters) or along the rail (ladder).
//                  3. Movement state machine (AV::Player::SelectMoveState) and mode switches.
//                  4. Coyote time + jump buffer (AV::Player::JumpAssist).
//                  5. Suit readouts from the environment sample the movement component took.
//   PrePhysics   UAVGravityMovementComponent: sample gravity, set direction/scale, move.
//   PostPhysics  UAVPlayerCameraRig: up smoothing, head spring, bob, lean, FOV.
//                UAVInteractionComponent: focus sweep, hold timing.
//
// Frames: carries a UAVFrameAnchorComponent (focus) so SOI handoffs move it with its velocity;
// on FAVFrameHandoffEvent it re-seeds the basis from its new rotation and snaps the camera.
// Rebasing needs nothing: it is a pure translation and every quantity here is relative.
//
// Services while possessed by a player controller (UAVServiceRegistry, priority 0):
//   IAVStreamingFocus "Player", IAVListenerContextProvider, IAVSuitTelemetry.
// Seats: implements IAVSeatOccupant; a vehicle that takes the controller takes those services.
// Interior hooks (Blueprint): PushGravityOverride on the movement component, SetAcousticOverride.

#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Character.h"
#include "AVCoreTypes.h"
#include "AVPlayerTypes.h"
#include "Contracts/AVStreamingFocus.h"
#include "Contracts/AVListenerContextProvider.h"
#include "Contracts/AVSeatOccupant.h"
#include "Contracts/AVSuitTelemetry.h"
#include "Events/AVEventBus.h"
#include "Pure/AVPlayerMath.h"
#include "AVPlayerCharacter.generated.h"

class UCameraComponent;
class UInputAction;
class UInputMappingContext;
struct FInputActionValue;
struct FAVWaterSample;
class UAVFrameAnchorComponent;
class UAVGravityMovementComponent;
class UAVPlayerCameraRig;
class UAVInteractionComponent;
class UAVSuitComponent;
class UAVLadderComponent;
class UAVPlayerTuning;
class IAVSurfaceTrails;

DECLARE_DYNAMIC_MULTICAST_DELEGATE_TwoParams(FAVMoveStateChanged, EAVPlayerMoveState, Previous, EAVPlayerMoveState, Current);

UCLASS(Config = Game)
class AVPLAYER_API AAVPlayerCharacter : public ACharacter,
	public IAVStreamingFocus,
	public IAVListenerContextProvider,
	public IAVSeatOccupant,
	public IAVSuitTelemetry
{
	GENERATED_BODY()

public:
	/**
	 * Debug travel: move to another body's surface (its recommended start, or straight above
	 * the pole), at rest, through UAVFrameSubsystem::TeleportFocus. Console: AV.Player.GotoBody.
	 */
	bool GotoBody(FName BodyId);

	/**
	 * Debug travel: stand at the edge of the Index-th nearest point of interest (IAVPointsOfInterest
	 * of the current body, nearest first, within 40 km), at rest, on its south side so it lies due
	 * north. Console: AV.Player.GotoPOI [Index].
	 */
	bool GotoPointOfInterest(int32 Index);

	/**
	 * Debug travel: float on the nearest open water at least MinColumnDepthM deep (ocean or lake,
	 * searched outwards up to 60 km), DropHeightM above its surface (a few metres = a splash).
	 * Console: AV.Player.GotoWater [MinDepthM=8] [DropM=0.5].
	 */
	bool GotoWater(double MinColumnDepthM, double DropHeightM);

	/**
	 * Debug travel: the nearest lake at its own level, or (bPond) the nearest pond at sea level with no way to the
	 * sea. Floats in its middle, or (bShore) stands on its bank facing the water. Console: AV.Player.GotoLake.
	 */
	bool GotoLake(bool bPond, bool bShore);

	/** Debug travel: stand beside the nearest cave opening in dry ground, facing it. Console: AV.Player.GotoCave. */
	bool GotoCave();

	/** Debug travel: the barest ground near here with a tree 8 to 18 m away, facing it. Console: AV.Player.GotoClearing. */
	bool GotoClearing();

	/**
	 * Debug travel: stand on the best-worn animal trail near here, looking along it; with Biome (part of its name),
	 * the nearest one in such a biome. Takes a second or so. Console: AV.Player.GotoTrail [Biome].
	 */
	bool GotoTrail(const FString& Biome);

	/** Debug travel: stand 5 m from the nearest plant or rock of a species, anywhere on this world. Console: AV.Player.GotoPlant <species>. */
	bool GotoPlant(const FString& Name);

	/**
	 * Debug travel: an alpine valley, facing its falls. Away < 0: on the lower lake shore. Otherwise that many metres from the
	 * foot of the highest fall; 0 = beside its lip, looking down. Index counts outwards from where this was first used, up to
	 * 400 km. Console: AV.Player.GotoValley [Number] [falls [metres] | lip].
	 */
	bool GotoValley(int32 Index, double Away);

	/** Stand at Dir (frame axes) on the active body, facing the frame-local point Target. */
	bool StandFacing(const AV::DVec3& Dir, const AV::DVec3& Target);

	/** Debug travel: float on the water at UnitDirection (frame axes), DropHeightM above it. */
	bool PlaceOnWater(const AV::DVec3& UnitDirection, double DropHeightM);

	/** The camera is below the water surface (waves included). */
	bool IsCameraUnderwater() const;

	/**
	 * Debug travel: stand on the nearest flat, dry ground whose surface terrain material is
	 * MaterialName ("Snow", "Sand", "Grass", ...; AV::DefaultMaterialTable names), on BodyId (None =
	 * the current body). Searches outward in rings up to the whole body. For testing footprints.
	 * bSteep looks for a slope of 28-45 degrees instead: bare rock and gravel hardly ever lie flat.
	 */
	bool GotoGround(const FString& MaterialName, FName BodyId = NAME_None, bool bSteep = false);

	/** Debug travel on the current body: stand on the ground above frame-local direction Dir, at rest. */
	bool GotoDirection(const AV::DVec3& Dir);

	/** True from spawn or a teleport until terrain collision is under the capsule. */
	bool IsAwaitingGround() const { return bAwaitingGround; }

	AAVPlayerCharacter(const FObjectInitializer& ObjectInitializer);

	// --- AActor / APawn / ACharacter -----------------------------------------------------------

	virtual void BeginPlay() override;
	virtual void EndPlay(const EEndPlayReason::Type Reason) override;
	virtual void Tick(float DeltaSeconds) override;
	virtual void SetupPlayerInputComponent(UInputComponent* PlayerInputComponent) override;
	virtual void PawnClientRestart() override;
	virtual void PossessedBy(AController* NewController) override;
	virtual void UnPossessed() override;
	virtual void Landed(const FHitResult& Hit) override;
	virtual bool CanJumpInternal_Implementation() const override;
	virtual void OnJumped_Implementation() override;

	// --- Contracts -----------------------------------------------------------------------------

	virtual FAVStreamingFocusInfo GetStreamingFocus() const override;
	virtual FAVListenerContext GetListenerContext() const override;
	virtual FAVSuitReadout GetSuitReadout() const override;

	/** Water at the helmet: the camera rig's head sample (bob included, before the lens leaves the
	 *  meniscus band), or the movement component's body eye until the rig has one. */
	const FAVWaterSample& GetHelmetWater() const;
	UAVPlayerCameraRig* GetCameraRigComponent() const { return CameraRig; }
	virtual bool CanEnterSeat(const FAVSeatRequest& Request) const override;
	virtual bool EnterSeat(const FAVSeatRequest& Request) override;
	virtual bool ExitSeat(const FTransform& ExitTransform, const FVector& InheritedVelocity) override;
	virtual bool IsSeated() const override { return bSeated; }

	// --- Input (bound to Enhanced Input; also callable from Blueprint or other input layers) ----

	/** X = right, Y = forward, each -1..1. */
	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Player|Input")
	void SetMoveInput(FVector2D Value) { MoveInput = Value.GetClampedToMaxSize(1.0); }

	/** Zero-g only: thrust along local up (-1..1). */
	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Player|Input")
	void SetVerticalThrustInput(float Value) { VerticalThrustInput = FMath::Clamp(Value, -1.0f, 1.0f); }

	/** X = yaw (right +), Y = pitch (up +), in input units scaled by LookSensitivity degrees. */
	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Player|Input")
	void AddLookInput(FVector2D Value) { PendingLook += Value; }

	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Player|Input")
	void PressJump();

	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Player|Input")
	void ReleaseJump();

	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Player|Input")
	void SetSprint(bool bInSprint);

	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Player|Input")
	void PressInteract();

	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Player|Input")
	void ReleaseInteract();

	// --- State & hooks -------------------------------------------------------------------------

	UFUNCTION(BlueprintPure, Category = "AetherVoxel|Player")
	EAVPlayerMoveState GetMoveState() const { return MoveState; }

	UPROPERTY(BlueprintAssignable, Category = "AetherVoxel|Player")
	FAVMoveStateChanged OnMoveStateChanged;

	/** Grab a ladder (normally called by UAVLadderComponent on use). */
	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Player")
	void StartClimbing(UAVLadderComponent* Ladder);

	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Player")
	void StopClimbing(bool bJumpOff);

	/**
	 * Interior hook for content: override what audio hears (a pressurised ship interior =
	 * Cockpit with seal 1; an open hangar = OpenAir). Seats set this themselves.
	 */
	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Player")
	void SetAcousticOverride(bool bActive, EAVAcousticSpace Space = EAVAcousticSpace::Cockpit, float CabinSeal01 = 1.0f);

	/** Re-seed the body frame and camera from the current actor rotation (after teleports). */
	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Player")
	void ResyncBodyFrame();

	UFUNCTION(BlueprintPure, Category = "AetherVoxel|Player")
	float GetViewPitchDegrees() const { return static_cast<float>(FMath::RadiansToDegrees(PitchRad)); }

	/** Scripted view (tests, cinematics): pitch above the horizon, degrees (clamped to tuning). */
	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Player")
	void SetViewPitchDegrees(float Degrees);

	/** Scripted view: turn (yaw about local up) to face a world direction. */
	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Player")
	void FaceDirection(const FVector& EngineDirection);

	/** View orientation before camera-rig effects: body frame + pitch (+ head yaw when seated). */
	FQuat GetViewQuat() const;

	const UAVPlayerTuning& GetTuning() const;
	UAVGravityMovementComponent* GetGravityMovement() const { return GravityMovement; }
	UCameraComponent* GetCamera() const { return Camera; }
	UAVSuitComponent* GetSuit() const { return Suit; }
	UAVInteractionComponent* GetInteraction() const { return Interaction; }
	const AV::Player::GravityBasis& GetBodyBasis() const { return Basis; }

	// --- Configuration -------------------------------------------------------------------------

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Player")
	TObjectPtr<UAVPlayerTuning> Tuning = nullptr;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Player|Input")
	TObjectPtr<UInputMappingContext> DefaultMappingContext = nullptr;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Player|Input")
	TObjectPtr<UInputAction> MoveAction = nullptr;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Player|Input")
	TObjectPtr<UInputAction> LookAction = nullptr;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Player|Input")
	TObjectPtr<UInputAction> JumpAction = nullptr;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Player|Input")
	TObjectPtr<UInputAction> SprintAction = nullptr;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Player|Input")
	TObjectPtr<UInputAction> InteractAction = nullptr;

	/** Zero-g up/down thrust (1D axis). */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Player|Input")
	TObjectPtr<UInputAction> VerticalThrustAction = nullptr;

	/** Name the streaming focus is registered under. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Player")
	FName StreamingFocusKey = TEXT("Player");

protected:
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Player")
	TObjectPtr<UAVFrameAnchorComponent> FrameAnchor;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Player")
	TObjectPtr<UAVPlayerCameraRig> CameraRig;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Player")
	TObjectPtr<UCameraComponent> Camera;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Player")
	TObjectPtr<UAVInteractionComponent> Interaction;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AetherVoxel|Player")
	TObjectPtr<UAVSuitComponent> Suit;

	UPROPERTY(Transient)
	TObjectPtr<UAVGravityMovementComponent> GravityMovement;

private:
	void ApplyTuning();
	void UpdateBodyFrame(float DeltaSeconds);
	void ApplyMovementInput();
	void UpdateMoveState();
	void SetMoveState(EAVPlayerMoveState NewState);
	void UpdateJump(float DeltaSeconds);
	/** Footprints in snow/sand, trampled grass, grass parting around the body (IAVSurfaceTrails). */
	void UpdateSurfaceTrails(float DeltaSeconds);
	/** Snow, sand and mud: the boots sink in and the walk slows (AV::Player::WalkOn). */
	void UpdateGroundFeel(const IAVSurfaceTrails* Trails, const FVector& Up);
	void EmitFootprint(bool bLeft, float LoadScale);
	void UpdateSeatBlend(float DeltaSeconds);
	void RegisterServices();
	void UnregisterServices();
	void CollectOverlay(TArray<FString>& Lines) const;

	/** Spawn safety: lift onto the terrain surface, then hold still until ground collision exists. */
	bool TryPlaceOnTerrainSurface();
	/** A new game does not begin at night: sets the clock on to AV.Player.StartHour if the sun is low there. */
	void StartInDaylight(const AV::DVec3& Dir) const;
	void UpdateAwaitGround(float DeltaSeconds);
	/** Hold still and wait for ground again (handoff, teleport, or caught inside the terrain). */
	void BeginAwaitGround(const TCHAR* Reason);
	/** After a handoff the terrain restreams: if we were near the ground, wait for it. */
	void OnFrameHandoff();
	/** Caught below the terrain with no collision under us (streaming hiccup): put us back on top. */
	void CheckFallThrough(float DeltaSeconds);

	void OnMoveAction(const FInputActionValue& Value);
	void OnLookAction(const FInputActionValue& Value);
	void OnVerticalThrustAction(const FInputActionValue& Value);
	void OnSprintStarted(const FInputActionValue& Value) { SetSprint(true); }
	void OnSprintCompleted(const FInputActionValue& Value) { SetSprint(false); }
	void OnJumpStarted(const FInputActionValue& Value) { PressJump(); }
	void OnJumpCompleted(const FInputActionValue& Value) { ReleaseJump(); }
	void OnInteractStarted(const FInputActionValue& Value) { PressInteract(); }
	void OnInteractCompleted(const FInputActionValue& Value) { ReleaseInteract(); }

	// Body frame & look
	AV::Player::GravityBasis Basis;
	double PitchRad = 0.0;
	/** Free-look yaw relative to the seat, seated only. */
	double SeatHeadYawRad = 0.0;
	FVector2D PendingLook = FVector2D::ZeroVector;
	/**
	 * Debug travel (AV.Player.GotoPOI) turns the view towards this frame-local point until the
	 * player has settled on the ground, or until the player looks around. Heading is re-aimed
	 * every frame because the teleport, frame rebasing and ground wait all transport the basis.
	 */
	FName FaceTargetBody = NAME_None;
	/** The place AV.Player.GotoValley counts from, and the body it is on. */
	FName ValleysBody = NAME_None;
	FVector3d ValleysFrom = FVector3d::ZeroVector;
	AV::DVec3 FaceTargetLocal = AV::DVec3{0.0, 0.0, 0.0};
	float FaceTargetSettle = 0.0f;
	void UpdateFaceTarget(float DeltaSeconds, bool bLooked);

	// Input state
	FVector2D MoveInput = FVector2D::ZeroVector;
	float VerticalThrustInput = 0.0f;
	bool bWantsSprint = false;

	// Movement
	EAVPlayerMoveState MoveState = EAVPlayerMoveState::Airborne;
	AV::Player::JumpAssist JumpAssist;
	/** Set for the frame JumpAssist fires, so CanJumpInternal accepts coyote jumps. */
	bool bJumpGranted = false;
	float StrideDistance = 0.0f;   // m walked since the last footprint
	bool bNextFootLeft = false;
	TWeakObjectPtr<UAVLadderComponent> ActiveLadder;

	// Seat
	bool bSeated = false;
	FAVSeatRequest SeatRequest;
	TWeakObjectPtr<AController> SeatedController;
	FTransform SeatBlendStart = FTransform::Identity; // relative to the seat
	float SeatBlendElapsed = 0.0f;
	bool bSeatBlendDone = true;

	// Audio
	bool bAcousticOverride = false;
	EAVAcousticSpace AcousticOverrideSpace = EAVAcousticSpace::Cockpit;
	float AcousticOverrideSeal = 1.0f;

	// Spawn: voxel terrain streams in after BeginPlay, so the player waits for ground collision.
	bool bAwaitingGround = true;
	bool bPlacedOnSurface = false;
	float AwaitGroundElapsed = 0.0f;
	/** The one-time move to the planet's recommended start has been considered. */
	bool bSpawnRelocated = false;
	/** Placement found us well above the ground: release into a fall instead of waiting. */
	bool bFallFromAbove = false;
	float FallThroughCheckTimer = 0.0f;

	// Plumbing
	bool bServicesRegistered = false;
	FAVEventHandle HandoffHandle;
	FDelegateHandle OverlayHandle;
};
