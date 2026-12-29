// Copyright AetherVoxel. All rights reserved.

#include "AVPlayerCharacter.h"
#include "AVPlayerModule.h"
#include "AVPlayerStats.h"
#include "AVPlayerTuning.h"
#include "AVGravityMovementComponent.h"
#include "AVPlayerCameraRig.h"
#include "AVInteractionComponent.h"
#include "AVSuitComponent.h"
#include "AVLadderComponent.h"
#include "AVCoreConversions.h"
#include "Debug/AVDebugSubsystem.h"
#include "Events/AVCoreEvents.h"
#include "Frames/AVFrameAnchorComponent.h"
#include "Frames/AVFrameSubsystem.h"
#include "Contracts/AVDensitySource.h"
#include "Contracts/AVPlanetSurface.h"
#include "Contracts/AVPointsOfInterest.h"
#include "Contracts/AVWaterQuery.h"
#include "Contracts/AVSurfaceTrails.h"
#include "Pure/AVInlandWater.h"
#include "Pure/AVSolar.h"
#include "Pure/AVTerrainMaterials.h"
#include "HAL/IConsoleManager.h"
#include "Services/AVServiceRegistry.h"
#include "Time/AVUniversalClockSubsystem.h"

#include "Camera/CameraComponent.h"
#include "Components/CapsuleComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/LocalPlayer.h"
#include "Engine/World.h"
#include "EnhancedInputComponent.h"
#include "EnhancedInputSubsystems.h"
#include "GameFramework/PlayerController.h"
#include "InputActionValue.h"

static_assert(static_cast<uint8>(EAVPlayerMoveState::Grounded) == static_cast<uint8>(AV::Player::MoveState::Grounded)
	&& static_cast<uint8>(EAVPlayerMoveState::Airborne) == static_cast<uint8>(AV::Player::MoveState::Airborne)
	&& static_cast<uint8>(EAVPlayerMoveState::Swimming) == static_cast<uint8>(AV::Player::MoveState::Swimming)
	&& static_cast<uint8>(EAVPlayerMoveState::ZeroG) == static_cast<uint8>(AV::Player::MoveState::ZeroG)
	&& static_cast<uint8>(EAVPlayerMoveState::Seated) == static_cast<uint8>(AV::Player::MoveState::Seated)
	&& static_cast<uint8>(EAVPlayerMoveState::Ladder) == static_cast<uint8>(AV::Player::MoveState::Ladder),
	"EAVPlayerMoveState must mirror AV::Player::MoveState");

namespace
{
	/** Passenger seats allow looking around this far from the seat's forward. */
	constexpr double SeatHeadYawLimitRad = 2.1; // ~120 degrees

	TAutoConsoleVariable<bool> CVarSoftGround(TEXT("AV.Player.SoftGround"), true,
		TEXT("Snow, sand and mud: the boots sink in and walking slows down. 0 = every ground is firm."));

	TAutoConsoleVariable<float> CVarFixedGroundPace(TEXT("AV.Player.FixedGroundPace"), 0.0f,
		TEXT("For comparing builds: walk and run at this share of full speed on every ground (0.3..1). 0 = the ground decides."));
}

AAVPlayerCharacter::AAVPlayerCharacter(const FObjectInitializer& ObjectInitializer)
	: Super(ObjectInitializer.SetDefaultSubobjectClass<UAVGravityMovementComponent>(ACharacter::CharacterMovementComponentName))
{
	PrimaryActorTick.bCanEverTick = true;
	PrimaryActorTick.TickGroup = TG_PrePhysics;

	// Facing is owned by the gravity basis, never by world-space controller rotation.
	bUseControllerRotationPitch = false;
	bUseControllerRotationYaw = false;
	bUseControllerRotationRoll = false;

	GetCapsuleComponent()->InitCapsuleSize(34.0f, 90.0f);
	BaseEyeHeight = 68.0f;

	GravityMovement = Cast<UAVGravityMovementComponent>(GetCharacterMovement());

	FrameAnchor = CreateDefaultSubobject<UAVFrameAnchorComponent>(TEXT("FrameAnchor"));
	FrameAnchor->bIsFocus = true;

	CameraRig = CreateDefaultSubobject<UAVPlayerCameraRig>(TEXT("CameraRig"));
	CameraRig->SetupAttachment(GetCapsuleComponent());
	CameraRig->SetRelativeLocation(FVector(0.0, 0.0, BaseEyeHeight));

	Camera = CreateDefaultSubobject<UCameraComponent>(TEXT("Camera"));
	Camera->SetupAttachment(CameraRig);
	Camera->bUsePawnControlRotation = false;
	CameraRig->SetCamera(Camera);

	Interaction = CreateDefaultSubobject<UAVInteractionComponent>(TEXT("Interaction"));
	Suit = CreateDefaultSubobject<UAVSuitComponent>(TEXT("Suit"));
}

const UAVPlayerTuning& AAVPlayerCharacter::GetTuning() const
{
	return Tuning ? *Tuning : *GetDefault<UAVPlayerTuning>();
}

void AAVPlayerCharacter::ApplyTuning()
{
	const UAVPlayerTuning& T = GetTuning();
	if (GravityMovement)
	{
		GravityMovement->ApplyTuning(T);
		GravityMovement->SetEyeHeight(T.EyeHeight);
	}
	JumpMaxHoldTime = T.JumpMaxHoldTime;
	JumpAssist.CoyoteTime = T.CoyoteTime;
	JumpAssist.BufferTime = T.JumpBufferTime;
	Interaction->Range = T.InteractionRange;
	Interaction->Radius = T.InteractionRadius;
	Camera->SetFieldOfView(T.BaseFieldOfView);
	CameraRig->SetRelativeLocation(FVector(0.0, 0.0, T.EyeHeight));
	BaseEyeHeight = T.EyeHeight;
}

// --- Lifecycle -------------------------------------------------------------------------------

void AAVPlayerCharacter::BeginPlay()
{
	Super::BeginPlay();
	ApplyTuning();
	CameraRig->SetCamera(Camera);

	if (GravityMovement)
	{
		GravityMovement->RefreshGravity();
		// Hold still until the terrain under us has collision (see UpdateAwaitGround).
		GravityMovement->SetMovementMode(MOVE_None);
	}
	ResyncBodyFrame();

	if (UAVEventBus* Bus = UAVEventBus::Get(this))
	{
		TWeakObjectPtr<AAVPlayerCharacter> WeakThis(this);
		HandoffHandle = Bus->Subscribe<FAVFrameHandoffEvent>([WeakThis](const FAVFrameHandoffEvent&)
		{
			// The anchor has already re-expressed our position, velocity and rotation in the new
			// frame; re-seed the basis from that rotation so heading carries over exactly.
			if (AAVPlayerCharacter* Self = WeakThis.Get())
			{
				if (Self->GravityMovement)
				{
					Self->GravityMovement->RefreshGravity();
				}
				Self->ResyncBodyFrame();
				Self->OnFrameHandoff();
			}
		});
	}

	if (UAVDebugSubsystem* Debug = GetWorld()->GetSubsystem<UAVDebugSubsystem>())
	{
		OverlayHandle = Debug->OnCollectOverlayLines.AddUObject(this, &AAVPlayerCharacter::CollectOverlay);
	}

	if (Controller && Controller->IsPlayerController())
	{
		RegisterServices();
	}
}

void AAVPlayerCharacter::EndPlay(const EEndPlayReason::Type Reason)
{
	UnregisterServices();
	if (UAVEventBus* Bus = UAVEventBus::Get(this))
	{
		Bus->Unsubscribe(HandoffHandle);
	}
	if (UAVDebugSubsystem* Debug = GetWorld() ? GetWorld()->GetSubsystem<UAVDebugSubsystem>() : nullptr)
	{
		Debug->OnCollectOverlayLines.Remove(OverlayHandle);
	}
	Super::EndPlay(Reason);
}

void AAVPlayerCharacter::PossessedBy(AController* NewController)
{
	Super::PossessedBy(NewController);
	if (NewController && NewController->IsPlayerController())
	{
		FrameAnchor->bIsFocus = true;
		Interaction->bTraceEnabled = true;
		if (HasActorBegunPlay())
		{
			RegisterServices();
		}
	}
}

void AAVPlayerCharacter::UnPossessed()
{
	UnregisterServices();
	Interaction->bTraceEnabled = false;
	Interaction->ResetState();
	Super::UnPossessed();
}

void AAVPlayerCharacter::RegisterServices()
{
	if (bServicesRegistered)
	{
		return;
	}
	if (UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this))
	{
		Registry->Register<IAVStreamingFocus>(this, StreamingFocusKey);
		Registry->Register<IAVListenerContextProvider>(this);
		Registry->Register<IAVSuitTelemetry>(this);
		bServicesRegistered = true;
	}
}

void AAVPlayerCharacter::UnregisterServices()
{
	if (!bServicesRegistered)
	{
		return;
	}
	if (UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this))
	{
		Registry->Unregister<IAVStreamingFocus>(this, StreamingFocusKey);
		Registry->Unregister<IAVListenerContextProvider>(this);
		Registry->Unregister<IAVSuitTelemetry>(this);
	}
	bServicesRegistered = false;
}

// --- Input -----------------------------------------------------------------------------------

void AAVPlayerCharacter::PawnClientRestart()
{
	Super::PawnClientRestart();
	const APlayerController* PC = Cast<APlayerController>(Controller);
	if (PC && DefaultMappingContext)
	{
		if (UEnhancedInputLocalPlayerSubsystem* Input = ULocalPlayer::GetSubsystem<UEnhancedInputLocalPlayerSubsystem>(PC->GetLocalPlayer()))
		{
			Input->AddMappingContext(DefaultMappingContext, 0);
		}
	}
}

void AAVPlayerCharacter::SetupPlayerInputComponent(UInputComponent* PlayerInputComponent)
{
	Super::SetupPlayerInputComponent(PlayerInputComponent);
	UEnhancedInputComponent* Input = Cast<UEnhancedInputComponent>(PlayerInputComponent);
	if (!Input)
	{
		UE_LOG(LogAVPlayer, Warning, TEXT("%s: no EnhancedInputComponent; drive the BlueprintCallable input functions instead."), *GetName());
		return;
	}
	if (MoveAction)
	{
		Input->BindAction(MoveAction, ETriggerEvent::Triggered, this, &AAVPlayerCharacter::OnMoveAction);
		Input->BindAction(MoveAction, ETriggerEvent::Completed, this, &AAVPlayerCharacter::OnMoveAction);
	}
	if (LookAction)
	{
		Input->BindAction(LookAction, ETriggerEvent::Triggered, this, &AAVPlayerCharacter::OnLookAction);
	}
	if (VerticalThrustAction)
	{
		Input->BindAction(VerticalThrustAction, ETriggerEvent::Triggered, this, &AAVPlayerCharacter::OnVerticalThrustAction);
		Input->BindAction(VerticalThrustAction, ETriggerEvent::Completed, this, &AAVPlayerCharacter::OnVerticalThrustAction);
	}
	if (JumpAction)
	{
		Input->BindAction(JumpAction, ETriggerEvent::Started, this, &AAVPlayerCharacter::OnJumpStarted);
		Input->BindAction(JumpAction, ETriggerEvent::Completed, this, &AAVPlayerCharacter::OnJumpCompleted);
	}
	if (SprintAction)
	{
		Input->BindAction(SprintAction, ETriggerEvent::Started, this, &AAVPlayerCharacter::OnSprintStarted);
		Input->BindAction(SprintAction, ETriggerEvent::Completed, this, &AAVPlayerCharacter::OnSprintCompleted);
	}
	if (InteractAction)
	{
		Input->BindAction(InteractAction, ETriggerEvent::Started, this, &AAVPlayerCharacter::OnInteractStarted);
		Input->BindAction(InteractAction, ETriggerEvent::Completed, this, &AAVPlayerCharacter::OnInteractCompleted);
	}
}

void AAVPlayerCharacter::OnMoveAction(const FInputActionValue& Value)
{
	// Completed delivers the released (zero) value, so the same handler stops movement.
	SetMoveInput(Value.Get<FVector2D>());
}

void AAVPlayerCharacter::OnLookAction(const FInputActionValue& Value)
{
	AddLookInput(Value.Get<FVector2D>());
}

void AAVPlayerCharacter::OnVerticalThrustAction(const FInputActionValue& Value)
{
	SetVerticalThrustInput(Value.Get<float>());
}

void AAVPlayerCharacter::PressJump()
{
	if (bSeated)
	{
		return;
	}
	if (MoveState == EAVPlayerMoveState::Ladder)
	{
		StopClimbing(/*bJumpOff*/ true);
		return;
	}
	JumpAssist.PressJump();
}

void AAVPlayerCharacter::ReleaseJump()
{
	StopJumping();
}

void AAVPlayerCharacter::SetSprint(bool bInSprint)
{
	bWantsSprint = bInSprint;
}

void AAVPlayerCharacter::PressInteract()
{
	Interaction->PressInteract();
}

void AAVPlayerCharacter::ReleaseInteract()
{
	Interaction->ReleaseInteract();
}

// --- Tick ------------------------------------------------------------------------------------

void AAVPlayerCharacter::Tick(float DeltaSeconds)
{
	Super::Tick(DeltaSeconds);
	AV_SCOPE_CYCLE(STAT_AV_PlayerTick, AetherVoxel_PlayerTick);

	if (!GravityMovement)
	{
		return;
	}
	const UAVPlayerTuning& T = GetTuning();

	UpdateBodyFrame(DeltaSeconds);
	if (bAwaitingGround)
	{
		UpdateAwaitGround(DeltaSeconds);
	}
	else if (!bSeated)
	{
		CheckFallThrough(DeltaSeconds);
	}
	if (bSeated)
	{
		UpdateSeatBlend(DeltaSeconds);
	}
	else
	{
		ApplyMovementInput();
		UpdateMoveState();
		UpdateJump(DeltaSeconds);
		UpdateSurfaceTrails(DeltaSeconds);
	}

	float Exertion = GravityMovement->IsSprinting() ? T.SprintO2Multiplier : 1.0f;
	if (MoveState == EAVPlayerMoveState::Swimming)
	{
		Exertion = GravityMovement->IsSwimSprinting() ? T.SwimSprintO2Multiplier : T.SwimO2Multiplier;
	}
	// The helmet is where the eye is: under water it seals and the depth reads out. The head's own
	// sample (bob included, before the lens leaves the meniscus band) is the helmet; the body eye
	// stands in until the rig has ticked.
	const FAVWaterSample& Water = GetHelmetWater();
	AV::Player::SuitWater SuitWater;
	SuitWater.bSubmerged = !bSeated && Water.IsSubmerged();
	SuitWater.DepthM = Water.Depth;
	SuitWater.Density = Water.Density;
	Suit->UpdateSuit(GravityMovement->GetEnvironment(), GravityMovement->GetGravityMagnitudeMs2(), DeltaSeconds, Exertion, T.MakeSuitParams(), SuitWater);
}

void AAVPlayerCharacter::UpdateBodyFrame(float DeltaSeconds)
{
	const UAVPlayerTuning& T = GetTuning();
	const FVector2D Look = PendingLook * T.LookSensitivity;
	PendingLook = FVector2D::ZeroVector;
	const double DeltaYaw = FMath::DegreesToRadians(Look.X);
	PitchRad = FMath::Clamp(PitchRad + FMath::DegreesToRadians(Look.Y),
		FMath::DegreesToRadians(static_cast<double>(T.MinPitch)), FMath::DegreesToRadians(static_cast<double>(T.MaxPitch)));

	if (bSeated)
	{
		SeatHeadYawRad = FMath::Clamp(SeatHeadYawRad + DeltaYaw, -SeatHeadYawLimitRad, SeatHeadYawLimitRad);
	}
	else
	{
		// Parallel transport keeps heading continuous over the whole sphere (see AVPlayerMath.h).
		// In true zero gravity the last basis is kept, so the view does not wander.
		const FVector G = GravityMovement->GetEffectiveGravity();
		if (!G.IsNearlyZero(1e-3))
		{
			Basis.Transport(AV::ToDVec(-G.GetSafeNormal()));
		}
		Basis.AddYaw(DeltaYaw);
		UpdateFaceTarget(DeltaSeconds, !Look.IsNearlyZero());
		GravityMovement->SetDesiredBodyRotation(AV::ToFQuat(Basis.Orientation));
	}

	// World-space control rotation for aim, AI and anything reading GetBaseAimRotation(). The
	// view itself does not use it (pitch/roll clamps on world rotators break upside down).
	if (Controller)
	{
		Controller->SetControlRotation(GetViewQuat().Rotator());
	}
}

void AAVPlayerCharacter::UpdateFaceTarget(float DeltaSeconds, bool bLooked)
{
	if (FaceTargetBody.IsNone())
	{
		return;
	}
	UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	// Any look input hands the view back; so does leaving the body or a full settle.
	if (bLooked || !Frames || Frames->GetActiveFrameId() != FaceTargetBody)
	{
		FaceTargetBody = NAME_None;
		return;
	}
	if (!bAwaitingGround)
	{
		FaceTargetSettle += DeltaSeconds;
		if (FaceTargetSettle > 0.75f)
		{
			FaceTargetBody = NAME_None;
			return;
		}
	}
	// Yaw about the gravity-aligned up so the site is dead ahead; AddYaw(a) maps Forward to
	// Forward cos a + Right sin a, so the angle is atan2 of the target's right/forward parts.
	const AV::DVec3 To = AV::ToDVec(Frames->FrameLocalToEngine(FaceTargetLocal) - GetActorLocation());
	const double F = AV::Dot(To, Basis.Forward());
	const double R = AV::Dot(To, Basis.Right());
	if (F * F + R * R > 1e-6)
	{
		Basis.AddYaw(FMath::Atan2(R, F));
	}
	PitchRad = 0.0;
}

void AAVPlayerCharacter::SetViewPitchDegrees(float Degrees)
{
	const UAVPlayerTuning& T = GetTuning();
	PitchRad = FMath::DegreesToRadians(static_cast<double>(FMath::Clamp(Degrees, T.MinPitch, T.MaxPitch)));
}

void AAVPlayerCharacter::FaceDirection(const FVector& EngineDirection)
{
	if (bSeated)
	{
		return;
	}
	const AV::DVec3 To = AV::ToDVec(EngineDirection);
	const double F = AV::Dot(To, Basis.Forward());
	const double R = AV::Dot(To, Basis.Right());
	if (F * F + R * R > 1e-9)
	{
		Basis.AddYaw(FMath::Atan2(R, F));
		if (GravityMovement)
		{
			GravityMovement->SetDesiredBodyRotation(AV::ToFQuat(Basis.Orientation));
		}
	}
}

FQuat AAVPlayerCharacter::GetViewQuat() const
{
	if (bSeated)
	{
		return GetActorQuat() * FQuat(FVector::UpVector, SeatHeadYawRad) * FQuat(FVector::RightVector, -PitchRad);
	}
	return AV::ToFQuat(Basis.ViewOrientation(PitchRad));
}

void AAVPlayerCharacter::ResyncBodyFrame()
{
	const FVector G = GravityMovement ? GravityMovement->GetEffectiveGravity() : FVector::ZeroVector;
	const FVector Up = G.IsNearlyZero(1e-3) ? GetActorUpVector() : -G.GetSafeNormal();
	Basis = AV::Player::GravityBasis::FromOrientation(AV::ToDQuat(GetActorQuat()), AV::ToDVec(Up));
	if (GravityMovement)
	{
		GravityMovement->SetDesiredBodyRotation(AV::ToFQuat(Basis.Orientation));
	}
	CameraRig->Snap();
}

void AAVPlayerCharacter::ApplyMovementInput()
{
	// Swimming sprints in any direction you push (the suit's hydro-jets); walking only forward.
	const bool bSwim = MoveState == EAVPlayerMoveState::Swimming;
	GravityMovement->SetSprinting(bWantsSprint && (bSwim ? (MoveInput.Size() > 0.1 || FMath::Abs(VerticalThrustInput) > 0.1f) : MoveInput.Y > 0.1));

	switch (MoveState)
	{
	case EAVPlayerMoveState::Ladder:
		GravityMovement->SetLadderInput(static_cast<float>(MoveInput.Y));
		break;

	case EAVPlayerMoveState::ZeroG:
	case EAVPlayerMoveState::Swimming:
	{
		// Thrust/swim where you look, plus explicit up/down along the body's up.
		const FQuat View = GetViewQuat();
		AddMovementInput(View.GetForwardVector(), static_cast<float>(MoveInput.Y));
		AddMovementInput(View.GetRightVector(), static_cast<float>(MoveInput.X));
		AddMovementInput(AV::ToFVector(Basis.Up()), VerticalThrustInput);
		break;
	}

	default:
		// Walk in the tangent plane; CMC also constrains input to the gravity plane.
		AddMovementInput(AV::ToFVector(Basis.Forward()), static_cast<float>(MoveInput.Y));
		AddMovementInput(AV::ToFVector(Basis.Right()), static_cast<float>(MoveInput.X));
		break;
	}
}

void AAVPlayerCharacter::UpdateMoveState()
{
	const UAVPlayerTuning& T = GetTuning();
	if (MoveState == EAVPlayerMoveState::Ladder && !ActiveLadder.IsValid())
	{
		GravityMovement->EndLadder(false);
	}

	AV::Player::MoveStateInputs In;
	In.bSeated = bSeated;
	In.bOnLadder = GravityMovement->IsOnLadder();
	In.bInWater = GravityMovement->IsSwimming();
	In.bGrounded = GravityMovement->IsMovingOnGround();
	In.GravityMagnitude = GravityMovement->GetGravityMagnitudeMs2();
	const AV::Player::ZeroGThresholds Z{T.ZeroGEnterThreshold, FMath::Max(T.ZeroGExitThreshold, T.ZeroGEnterThreshold)};
	SetMoveState(ToUnreal(AV::Player::SelectMoveState(ToPure(MoveState), In, Z)));
}

void AAVPlayerCharacter::SetMoveState(EAVPlayerMoveState NewState)
{
	if (NewState == MoveState)
	{
		return;
	}
	const EAVPlayerMoveState Previous = MoveState;
	MoveState = NewState;

	if (NewState == EAVPlayerMoveState::ZeroG)
	{
		GravityMovement->SetMovementMode(MOVE_Flying); // suit thrusters, low braking = drift
	}
	else if (Previous == EAVPlayerMoveState::ZeroG && GravityMovement->MovementMode == MOVE_Flying)
	{
		GravityMovement->SetMovementMode(MOVE_Falling);
	}
	if (Previous == EAVPlayerMoveState::Ladder)
	{
		ActiveLadder.Reset();
	}
	OnMoveStateChanged.Broadcast(Previous, NewState);
}

void AAVPlayerCharacter::UpdateJump(float DeltaSeconds)
{
	bJumpGranted = false;
	const bool bGrounded = MoveState == EAVPlayerMoveState::Grounded;
	JumpAssist.Tick(DeltaSeconds, bGrounded);
	if ((bGrounded || MoveState == EAVPlayerMoveState::Airborne) && JumpAssist.ShouldJump(bGrounded))
	{
		JumpAssist.ConsumeJump();
		bJumpGranted = true; // lets CanJumpInternal accept a coyote jump this frame
		Jump();
	}
}

bool AAVPlayerCharacter::CanJumpInternal_Implementation() const
{
	if (Super::CanJumpInternal_Implementation())
	{
		return true;
	}
	// Coyote time: CMC sees a falling character, JumpAssist already decided it is allowed.
	return bJumpGranted && !bIsCrouched && GravityMovement && GravityMovement->IsFalling();
}

void AAVPlayerCharacter::OnJumped_Implementation()
{
	Super::OnJumped_Implementation();
	bJumpGranted = false;
}

void AAVPlayerCharacter::Landed(const FHitResult& Hit)
{
	Super::Landed(Hit);
	// Velocity is still the pre-impact falling velocity here.
	const FVector Up = AV::ToFVector(Basis.Up());
	const float ImpactSpeed = static_cast<float>(FMath::Max(0.0, -(GetVelocity() | Up)));
	CameraRig->AddLandingImpulse(ImpactSpeed);
	// Both boots land together and press deeper the harder the landing.
	const float LoadScale = 1.5f + FMath::Min(ImpactSpeed / 400.0f, 2.0f);
	EmitFootprint(true, LoadScale);
	EmitFootprint(false, LoadScale);
	StrideDistance = 0.0f;
}

// --- Surface trails ----------------------------------------------------------------------------

void AAVPlayerCharacter::UpdateSurfaceTrails(float DeltaSeconds)
{
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	IAVSurfaceTrails* Trails = Registry ? Registry->Get<IAVSurfaceTrails>() : nullptr;
	if (!GravityMovement)
	{
		return;
	}
	const FVector Up = AV::ToFVector(Basis.Up());
	UpdateGroundFeel(Trails, Up);
	if (!Trails)
	{
		return;
	}
	const float HalfHeight = GetCapsuleComponent() ? GetCapsuleComponent()->GetScaledCapsuleHalfHeight() : 90.0f;
	// Grass parts around the legs whenever we stand or walk in it.
	if (MoveState == EAVPlayerMoveState::Grounded)
	{
		Trails->SetPusher(uint64(GetUniqueID()) << 8, GetActorLocation() - Up * (HalfHeight - 30.0f), 0.45f);
	}
	else
	{
		StrideDistance = 0.0f;
		return;
	}
	// One print per step: stride grows with speed (0.7 m walking, ~1.6 m sprinting).
	const FVector V = GetVelocity() - Up * (GetVelocity() | Up);
	const float Speed = static_cast<float>(V.Size()) * 0.01f;
	if (Speed < 0.2f)
	{
		return;
	}
	StrideDistance += Speed * DeltaSeconds;
	const float Stride = FMath::Clamp(0.55f + Speed * 0.17f, 0.6f, 1.7f);
	if (StrideDistance >= Stride)
	{
		StrideDistance -= Stride;
		EmitFootprint(bNextFootLeft, 1.0f + FMath::Clamp((Speed - 1.5f) * 0.12f, 0.0f, 0.6f));
		bNextFootLeft = !bNextFootLeft;
	}
}

void AAVPlayerCharacter::UpdateGroundFeel(const IAVSurfaceTrails* Trails, const FVector& Up)
{
	AV::Player::GroundFeel Feel;
	if (Trails && CVarSoftGround.GetValueOnGameThread() && MoveState == EAVPlayerMoveState::Grounded && GravityMovement->IsMovingOnGround())
	{
		// Standing on a deck, a ramp or a rock: the terrain under it does not matter.
		const UPrimitiveComponent* Floor = GravityMovement->CurrentFloor.HitResult.GetComponent();
		if (Floor && Floor->IsA<UMeshComponent>() && !Floor->IsA<UStaticMeshComponent>() && !Cast<APawn>(Floor->GetOwner()))
		{
			const float HalfHeight = GetCapsuleComponent() ? GetCapsuleComponent()->GetScaledCapsuleHalfHeight() : 90.0f;
			const FAVGroundSoftness G = Trails->QueryGround(GetActorLocation() - Up * HalfHeight);
			// A 95 kg explorer on one 10.5 x 29 cm sole.
			const double PressureKPa = 95.0 * GravityMovement->GetGravityMagnitudeMs2() / (0.105 * 0.29) * 0.001;
			Feel = AV::Player::WalkOn(G.SnowDepthM, G.GranularDepthM, G.TraceDepthM, G.Material == uint8(AV::Mat::Mud), PressureKPa);
		}
	}
	// Two builds compared on a walk must go the same way at the same pace, whatever ground each has under the feet.
	const float Fixed = CVarFixedGroundPace.GetValueOnGameThread();
	GravityMovement->SetGroundSpeedFactor(Fixed > 0.0f ? Fixed : float(Feel.SpeedFactor));
	if (CameraRig)
	{
		CameraRig->SetGroundSink(float(Feel.SinkM * 100.0));
	}
}

void AAVPlayerCharacter::EmitFootprint(bool bLeft, float LoadScale)
{
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	IAVSurfaceTrails* Trails = Registry ? Registry->Get<IAVSurfaceTrails>() : nullptr;
	if (!Trails || !GravityMovement || bSeated)
	{
		return;
	}
	const FVector Up = AV::ToFVector(Basis.Up());
	FVector Forward = GetVelocity() - Up * (GetVelocity() | Up);
	if (Forward.SizeSquared() < 100.0)
	{
		Forward = AV::ToFVector(Basis.Forward());
	}
	Forward.Normalize();
	const FVector Right = FVector::CrossProduct(Up, Forward).GetSafeNormal();
	const float HalfHeight = GetCapsuleComponent() ? GetCapsuleComponent()->GetScaledCapsuleHalfHeight() : 90.0f;
	FAVSurfaceContact C;
	C.Kind = EAVSurfaceContactKind::Foot;
	// Feet 12 cm either side of the centre line; the ground is just under the capsule bottom.
	C.Position = GetActorLocation() - Up * HalfHeight + Right * (bLeft ? -12.0f : 12.0f);
	C.Forward = Forward;
	C.bLeft = bLeft;
	C.Key = uint64(GetUniqueID());
	C.WidthM = 0.105f;
	// Suited explorer ~95 kg; one boot carries it at each step.
	C.LoadN = 95.0f * GravityMovement->GetGravityMagnitudeMs2() * LoadScale;
	Trails->AddContact(C);
}

// --- Ladder ----------------------------------------------------------------------------------

void AAVPlayerCharacter::StartClimbing(UAVLadderComponent* Ladder)
{
	if (!Ladder || bSeated || !GravityMovement)
	{
		return;
	}
	FVector Bottom, Top, Outward;
	Ladder->GetClimbRail(GetCapsuleComponent()->GetScaledCapsuleRadius(), GetCapsuleComponent()->GetScaledCapsuleHalfHeight(), Bottom, Top, Outward);
	ActiveLadder = Ladder;
	GravityMovement->BeginLadder(Bottom, Top, Outward);
	SetMoveState(EAVPlayerMoveState::Ladder);
}

void AAVPlayerCharacter::StopClimbing(bool bJumpOff)
{
	if (GravityMovement)
	{
		GravityMovement->EndLadder(bJumpOff);
	}
	ActiveLadder.Reset();
}

// --- Seats -----------------------------------------------------------------------------------

bool AAVPlayerCharacter::CanEnterSeat(const FAVSeatRequest& Request) const
{
	return !bSeated && Request.AttachTo != nullptr && GravityMovement != nullptr;
}

bool AAVPlayerCharacter::EnterSeat(const FAVSeatRequest& Request)
{
	if (!CanEnterSeat(Request))
	{
		return false;
	}
	if (MoveState == EAVPlayerMoveState::Ladder)
	{
		StopClimbing(false);
	}

	bSeated = true;
	GravityMovement->SetGroundSpeedFactor(1.0f);
	CameraRig->SetGroundSink(0.0f);
	SeatRequest = Request;
	SeatBlendElapsed = 0.0f;
	bSeatBlendDone = false;
	SeatHeadYawRad = 0.0;
	MoveInput = FVector2D::ZeroVector;
	bWantsSprint = false;

	GravityMovement->StopMovementImmediately();
	GravityMovement->DisableMovement();
	SetActorEnableCollision(false);
	AttachToComponent(Request.AttachTo, FAttachmentTransformRules::KeepWorldTransform);
	SeatBlendStart = GetRootComponent()->GetRelativeTransform();
	SetMoveState(EAVPlayerMoveState::Seated);

	if (Request.PossessPawn && Controller)
	{
		// The vehicle becomes focus, listener and streaming source; we step aside until exit.
		SeatedController = Controller;
		FrameAnchor->bIsFocus = false;
		Controller->Possess(Request.PossessPawn);
	}
	return true;
}

void AAVPlayerCharacter::UpdateSeatBlend(float DeltaSeconds)
{
	if (bSeatBlendDone)
	{
		return;
	}
	SeatBlendElapsed += DeltaSeconds;
	const float Duration = SeatRequest.BlendSeconds;
	const float Alpha = Duration > 0.0f ? FMath::Clamp(SeatBlendElapsed / Duration, 0.0f, 1.0f) : 1.0f;
	FTransform Relative;
	Relative.Blend(SeatBlendStart, FTransform::Identity, FMath::SmoothStep(0.0f, 1.0f, Alpha));
	GetRootComponent()->SetRelativeTransform(Relative);
	bSeatBlendDone = Alpha >= 1.0f;
}

bool AAVPlayerCharacter::ExitSeat(const FTransform& ExitTransform, const FVector& InheritedVelocity)
{
	if (!bSeated)
	{
		return false;
	}
	DetachFromActor(FDetachmentTransformRules::KeepWorldTransform);
	SetActorEnableCollision(true);

	FVector Location = ExitTransform.GetLocation();
	GetWorld()->FindTeleportSpot(this, Location, ExitTransform.Rotator());
	SetActorLocationAndRotation(Location, ExitTransform.GetRotation(), false, nullptr, ETeleportType::TeleportPhysics);

	bSeated = false;
	SeatRequest = FAVSeatRequest();
	PitchRad = 0.0;
	SeatHeadYawRad = 0.0;

	GravityMovement->RefreshGravity();
	GravityMovement->SetMovementMode(MOVE_Falling);
	GravityMovement->Velocity = InheritedVelocity;
	ResyncBodyFrame();
	Interaction->ResetState();
	SetMoveState(EAVPlayerMoveState::Airborne);

	if (AController* Previous = SeatedController.Get())
	{
		SeatedController.Reset();
		Previous->Possess(this); // PossessedBy restores focus and services
	}
	return true;
}

// --- Contracts -------------------------------------------------------------------------------

FAVStreamingFocusInfo AAVPlayerCharacter::GetStreamingFocus() const
{
	FAVStreamingFocusInfo Focus;
	Focus.EnginePosition = GetActorLocation();
	Focus.Velocity = GetVelocity();
	Focus.LookAheadSeconds = 0.5f;
	Focus.Priority = 1.0f;
	Focus.bNeedsCollision = true;
	return Focus;
}

FAVListenerContext AAVPlayerCharacter::GetListenerContext() const
{
	FAVListenerContext Context;
	Context.Velocity = GetVelocity();
	Context.ExternalAirDensity = GravityMovement ? static_cast<float>(GravityMovement->GetEnvironment().AirDensity) : 1.225f;
	if (bSeated)
	{
		Context.Space = SeatRequest.AcousticSpace;
		Context.CabinSeal01 = SeatRequest.CabinSeal01;
	}
	else if (bAcousticOverride)
	{
		Context.Space = AcousticOverrideSpace;
		Context.CabinSeal01 = AcousticOverrideSeal;
	}
	else if (IsCameraUnderwater())
	{
		// Ears under water: airborne sound barely crosses the surface, the water rumbles.
		Context.Space = EAVAcousticSpace::Underwater;
		Context.CabinSeal01 = 1.0f;
	}
	else if (Suit->GetReadout().bHelmetSealed)
	{
		// Vacuum or thin air: the world reaches you through the helmet only.
		Context.Space = EAVAcousticSpace::Helmet;
		Context.CabinSeal01 = 1.0f;
	}
	else
	{
		Context.Space = EAVAcousticSpace::OpenAir;
		Context.CabinSeal01 = 0.0f;
	}
	return Context;
}

bool AAVPlayerCharacter::IsCameraUnderwater() const
{
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	const IAVWaterQuery* Water = Registry ? Registry->Get<IAVWaterQuery>() : nullptr;
	if (!Water || !Camera)
	{
		return false;
	}
	return Water->QueryWater(Camera->GetComponentLocation()).Depth > 0.02;
}

FAVSuitReadout AAVPlayerCharacter::GetSuitReadout() const
{
	return Suit->GetReadout();
}

void AAVPlayerCharacter::SetAcousticOverride(bool bActive, EAVAcousticSpace Space, float CabinSeal01)
{
	bAcousticOverride = bActive;
	AcousticOverrideSpace = Space;
	AcousticOverrideSeal = FMath::Clamp(CabinSeal01, 0.0f, 1.0f);
}

// --- Debug -----------------------------------------------------------------------------------

static TAutoConsoleVariable<float> CVarStartHour(TEXT("AV.Player.StartHour"), 10.0f,
	TEXT("Local solar time a new game is set on to when its start lies in the dark (sun below 20 degrees). -1 = leave the clock alone."));
static TAutoConsoleVariable<bool> CVarSpawnAtRecommended(TEXT("AV.Player.SpawnAtRecommended"), true,
	TEXT("On the first placement, move the player to the planet's recommended start (dry, mild, among vegetation) instead of straight below the PlayerStart."));

namespace
{
	/**
	 * Outermost ground along Dir: march down from the top of the terrain to the first solid sample
	 * (so caves and overhangs never trap us), then bisect to ~1 cm. Returns false when the ray
	 * finds no solid ground. OutAirR is the last radius in air.
	 */
	bool FindOuterSurface(const IAVDensitySource& Density, const AV::DVec3& Dir, double& OutAirR)
	{
		double MinR = 0.0, MaxR = 0.0;
		Density.GetRadiusBounds(MinR, MaxR);
		constexpr double Step = 4.0;
		auto DistanceAt = [&](double R) { return double(Density.Sample(Dir.X * R, Dir.Y * R, Dir.Z * R, 0).Distance); };
		auto IsSolid = [&](double R) { return DistanceAt(R) < 0.0; };
		double Air = MaxR + Step, Solid = Air;
		// Steps shrink with the distance to the ground: fixed 4 m steps passed through cave roofs thinner
		// than that and put the player in the dark below (2 of 4,000 random places on DuneWorld).
		for (double R = MaxR; R >= MinR - Step;)
		{
			const double Distance = DistanceAt(R);
			if (Distance < 0.0)
			{
				Solid = R;
				break;
			}
			Air = R;
			R -= FMath::Clamp(0.6 * Distance, 0.2, Step);
		}
		if (Solid >= Air)
		{
			return false;
		}
		for (int32 I = 0; I < 12; ++I)
		{
			const double Mid = 0.5 * (Air + Solid);
			(IsSolid(Mid) ? Solid : Air) = Mid;
		}
		OutAirR = Air;
		return true;
	}

	/**
	 * A frozen lake's ice reaches some way under its banks, so that no gap shows at the shore. Whoever stands on that part
	 * is under the ground: it is no floor. (Kanpeki, 2026-12-26: teleported to a shore, the player ended up on it, the land
	 * overhead invisible from below and its plants in the air.)
	 */
	bool IsIceUnderLand(const FHitResult& Hit, const UAVFrameSubsystem& Frames, const IAVPlanetSurface* Surface)
	{
		const UPrimitiveComponent* Floor = Hit.GetComponent();
		if (!Surface || !Floor || !Floor->ComponentHasTag(TEXT("AVLakeIce")))
		{
			return false;
		}
		const AV::DVec3 At = Frames.EngineToFrameLocal(Hit.ImpactPoint), Up = At.Normalized();
		const FAVSurfacePoint Ground = Surface->QuerySurface(FVector3d(Up.X, Up.Y, Up.Z), 0);
		return Surface->GetMeanRadius() + Ground.Height > At.Length() + 0.3;
	}

	/** Above the ground by more than this when placed: fall instead of hovering until collision. */
	constexpr double FallFromAboveMetres = 30.0;
} // namespace

void AAVPlayerCharacter::StartInDaylight(const AV::DVec3& Dir) const
{
	const double Hour = CVarStartHour.GetValueOnGameThread();
	UAVUniversalClockSubsystem* Clock = UAVUniversalClockSubsystem::Get(this);
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	if (Hour < 0.0 || !Clock || !Frames)
	{
		return;
	}
	const AV::FrameState& State = Frames->GetActiveFrameState();
	const AV::DVec3 P = Dir * 500000.0; // only its direction counts
	const AV::DVec3 Sun = AV::Solar::StarDirectionLocal(State, P);
	const double Now = AV::Solar::LocalSolarHours(P, Sun), High = AV::Solar::Elevation(P, Sun) * (180.0 / UE_DOUBLE_PI);
	if (High > 20.0)
	{
		return; // day already
	}
	const double Wait = AV::Solar::SecondsUntilLocalTime(Now, FMath::Fmod(Hour, 24.0), AV::Solar::SolarDaySeconds(State));
	Clock->SetUniversalTime(Clock->GetUniversalTime() + Wait);
	UE_LOG(LogAVPlayer, Log, TEXT("The start lies in the dark (%.1f h, sun %.0f deg): the clock starts %.0f s later, at %.1f h."), Now, High, Wait, Hour);
}

bool AAVPlayerCharacter::TryPlaceOnTerrainSurface()
{
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	if (!Frames || !Registry)
	{
		return false;
	}
	const IAVDensitySource* Density = Cast<IAVDensitySource>(Registry->GetRaw(UAVDensitySource::StaticClass(), Frames->GetActiveFrameId()));
	if (!Density)
	{
		return false; // no terrain body (yet, or deep space)
	}

	const AV::DVec3 P = Frames->EngineToFrameLocal(GetActorLocation());
	double Len = P.Length();
	AV::DVec3 Dir = Len > 1.0 ? P / Len : AV::DVec3{0.0, 0.0, 1.0};

	// First placement: the planet may recommend a better start than "straight down from the
	// PlayerStart" (which lands on the north-pole glacier of the home planet).
	bool bRelocated = false;
	if (!bSpawnRelocated && CVarSpawnAtRecommended.GetValueOnGameThread())
	{
		bSpawnRelocated = true;
		const IAVPlanetSurface* Surface = Cast<IAVPlanetSurface>(Registry->GetRaw(UAVPlanetSurface::StaticClass(), Frames->GetActiveFrameId()));
		FVector3d Recommended;
		if (Surface && Surface->FindSpawnDirection(Recommended))
		{
			Dir = AV::DVec3{Recommended.X, Recommended.Y, Recommended.Z};
			bRelocated = true;
			UE_LOG(LogAVPlayer, Log, TEXT("Spawn moved to the planet's recommended start (dir %.4f, %.4f, %.4f)."), Dir.X, Dir.Y, Dir.Z);
			StartInDaylight(Dir);
		}
	}
	double MinR = 0.0, MaxR = 0.0;
	Density->GetRadiusBounds(MinR, MaxR);
	if (Len > MaxR + FallFromAboveMetres && !bRelocated)
	{
		bFallFromAbove = true; // above everything: just fall (terrain streams in on the way down)
		return true;
	}

	double Air = 0.0;
	if (!FindOuterSurface(*Density, Dir, Air))
	{
		return true; // no solid found along this ray
	}

	const double HalfHeightM = GetCapsuleComponent()->GetScaledCapsuleHalfHeight() * 0.01;
	const double TargetR = Air + HalfHeightM + 0.5;
	if (Len < TargetR || bRelocated)
	{
		SetActorLocation(Frames->FrameLocalToEngine(Dir * TargetR), false, nullptr, ETeleportType::TeleportPhysics);
		UE_LOG(LogAVPlayer, Log, TEXT("Placed %.1f m onto the terrain surface (r = %.1f m)."), TargetR - Len, Air);
	}
	else if (Len > TargetR + FallFromAboveMetres)
	{
		// Well above the ground (e.g. 4 km up after a jump): collision only exists on fine chunks
		// near the player, so a short trace would never find it. Fall; the terrain refines below
		// us on the way down, and CheckFallThrough catches a miss.
		bFallFromAbove = true;
	}
	return true;
}

void AAVPlayerCharacter::UpdateAwaitGround(float DeltaSeconds)
{
	if (!bPlacedOnSurface)
	{
		bPlacedOnSurface = TryPlaceOnTerrainSurface();
	}
	AwaitGroundElapsed += DeltaSeconds;

	// Release once collision exists under our feet. With no terrain body (deep space, ship frame)
	// release after 5 s; with terrain, keep waiting while it streams (safety cap 180 s).
	const float Timeout = bPlacedOnSurface ? 180.0f : 5.0f;
	const FVector Down = -AV::ToFVector(Basis.Up());
	const FVector Start = GetActorLocation();
	const FVector End = Start + Down * (GetCapsuleComponent()->GetScaledCapsuleHalfHeight() + 300.0);
	FCollisionQueryParams Params(SCENE_QUERY_STAT(AVAwaitGround), false, this);
	FHitResult Hit;
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const IAVPlanetSurface* Surface = Registry && Frames ? Cast<IAVPlanetSurface>(Registry->GetRaw(UAVPlanetSurface::StaticClass(), Frames->GetActiveFrameId())) : nullptr;
	const bool bGround = bPlacedOnSurface && GetWorld()->LineTraceSingleByChannel(Hit, Start, End, ECC_Pawn, Params) && !(Frames && IsIceUnderLand(Hit, *Frames, Surface));
	const bool bFall = bPlacedOnSurface && bFallFromAbove;
	// In open water (or just above it) the water holds us: no need to wait for the sea bed.
	const IAVWaterQuery* WaterQuery = Registry ? Registry->Get<IAVWaterQuery>() : nullptr;
	const FAVWaterSample WaterHere = WaterQuery ? WaterQuery->QueryWater(Start) : FAVWaterSample();
	const bool bWater = bPlacedOnSurface && WaterHere.bHasWater && WaterHere.Depth > -4.0 && WaterHere.ColumnDepth > 1.5;
	if (bGround || bFall || bWater || AwaitGroundElapsed > Timeout)
	{
		bAwaitingGround = false;
		bFallFromAbove = false;
		if (GravityMovement && GravityMovement->MovementMode == MOVE_None && !bSeated)
		{
			GravityMovement->SetMovementMode(MOVE_Falling);
		}
		if (bWater && !bGround)
		{
			UE_LOG(LogAVPlayer, Log, TEXT("Over open water (%.1f m deep): released into the water."), WaterHere.ColumnDepth);
		}
		else if (bFall && !bGround)
		{
			UE_LOG(LogAVPlayer, Log, TEXT("Well above the terrain: falling to it."));
		}
		else if (!bGround)
		{
			UE_LOG(LogAVPlayer, Warning, TEXT("No ground collision under the player after %.0f s; releasing anyway."), AwaitGroundElapsed);
		}
	}
}

void AAVPlayerCharacter::BeginAwaitGround(const TCHAR* Reason)
{
	if (bSeated)
	{
		return;
	}
	bAwaitingGround = true;
	bPlacedOnSurface = false;
	bFallFromAbove = false;
	AwaitGroundElapsed = 0.0f;
	if (GravityMovement)
	{
		GravityMovement->StopMovementImmediately();
		GravityMovement->SetMovementMode(MOVE_None);
	}
	UE_LOG(LogAVPlayer, Log, TEXT("Holding still until ground collision exists (%s)."), Reason);
}

void AAVPlayerCharacter::OnFrameHandoff()
{
	// The terrain of the new frame starts streaming from nothing. Near the ground, hold still
	// (and get lifted back on top if needed) instead of falling through while it loads; far
	// from any terrain (flight, space) carry on.
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	const IAVDensitySource* Density = Frames && Registry ? Cast<IAVDensitySource>(Registry->GetRaw(UAVDensitySource::StaticClass(), Frames->GetActiveFrameId())) : nullptr;
	if (!Density || bSeated)
	{
		return;
	}
	double MinR = 0.0, MaxR = 0.0;
	Density->GetRadiusBounds(MinR, MaxR);
	if (Frames->EngineToFrameLocal(GetActorLocation()).Length() < MaxR + 200.0)
	{
		BeginAwaitGround(TEXT("frame handoff"));
	}
}

void AAVPlayerCharacter::CheckFallThrough(float DeltaSeconds)
{
	FallThroughCheckTimer -= DeltaSeconds;
	if (FallThroughCheckTimer > 0.0f)
	{
		return;
	}
	FallThroughCheckTimer = 0.25f;
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	const IAVDensitySource* Density = Frames && Registry ? Cast<IAVDensitySource>(Registry->GetRaw(UAVDensitySource::StaticClass(), Frames->GetActiveFrameId())) : nullptr;
	if (!Density)
	{
		return;
	}
	// Feet well inside generated rock...
	const AV::DVec3 Feet = Frames->EngineToFrameLocal(GetActorLocation() - AV::ToFVector(Basis.Up()) * GetCapsuleComponent()->GetScaledCapsuleHalfHeight());
	if (Density->Sample(Feet.X, Feet.Y, Feet.Z, 0).Distance > -2.0f)
	{
		return;
	}
	// ...and no collision floor under us. (A hole dug by edits has a floor; the density source
	// does not know about edits, so the floor check keeps us from being lifted out of it.)
	const FVector Start = GetActorLocation();
	const FVector End = Start - AV::ToFVector(Basis.Up()) * (GetCapsuleComponent()->GetScaledCapsuleHalfHeight() + 300.0);
	FCollisionQueryParams Params(SCENE_QUERY_STAT(AVFallThrough), false, this);
	FHitResult Hit;
	if (GetWorld()->LineTraceSingleByChannel(Hit, Start, End, ECC_Pawn, Params))
	{
		const IAVPlanetSurface* Surface = Cast<IAVPlanetSurface>(Registry->GetRaw(UAVPlanetSurface::StaticClass(), Frames->GetActiveFrameId()));
		if (!IsIceUnderLand(Hit, *Frames, Surface))
		{
			return;
		}
		// Ice reached through a hole someone dug is a floor: then nothing lies between us and the open air.
		const AV::DVec3 Up = Feet.Normalized();
		const FAVSurfacePoint Ground = Surface->QuerySurface(FVector3d(Up.X, Up.Y, Up.Z), 0);
		const FVector Above = Frames->FrameLocalToEngine(Up * (Surface->GetMeanRadius() + Ground.Height + 3.0));
		FHitResult Roof;
		if (!GetWorld()->LineTraceSingleByChannel(Roof, Above, Start, ECC_Pawn, Params))
		{
			return; // or the ground isn't there yet: asked again in a moment
		}
	}
	BeginAwaitGround(TEXT("caught below the terrain surface"));
}

bool AAVPlayerCharacter::GotoBody(FName BodyId)
{
	UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	if (!Frames || !Registry || !Frames->HasFrame(BodyId))
	{
		UE_LOG(LogAVPlayer, Warning, TEXT("AV.Player.GotoBody: unknown body %s."), *BodyId.ToString());
		return false;
	}
	const IAVDensitySource* Density = Cast<IAVDensitySource>(Registry->GetRaw(UAVDensitySource::StaticClass(), BodyId));
	const IAVPlanetSurface* Surface = Cast<IAVPlanetSurface>(Registry->GetRaw(UAVPlanetSurface::StaticClass(), BodyId));
	if (!Density)
	{
		UE_LOG(LogAVPlayer, Warning, TEXT("AV.Player.GotoBody: %s has no terrain to stand on."), *BodyId.ToString());
		return false;
	}
	AV::DVec3 Dir{0.0, 0.0, 1.0};
	FVector3d Recommended;
	if (Surface && Surface->FindSpawnDirection(Recommended))
	{
		Dir = AV::DVec3{Recommended.X, Recommended.Y, Recommended.Z}.Normalized();
	}
	double Air = 0.0;
	if (Surface && !Surface->HasSolidSurface())
	{
		// A gas giant: straight down there is only its core, thousands of kilometres below any light. Arrive on an
		// island in the clouds on the day side, a third of the way from noon to the terminator, or else above the deck.
		AV::FrameState State;
		if (Frames->GetFrameState(BodyId, State))
		{
			const AV::DVec3 Noon = AV::Solar::StarDirectionLocal(State, AV::DVec3{});
			const AV::DVec3 Aside = AV::Cross(std::fabs(Noon.Z) < 0.9 ? AV::DVec3{0.0, 0.0, 1.0} : AV::DVec3{1.0, 0.0, 0.0}, Noon).Normalized();
			Dir = (Noon * 0.866 + Aside * 0.5).Normalized();
		}
		FVector3d Island;
		if (Surface->FindIsland(FVector3d(Dir.X, Dir.Y, Dir.Z), Island))
		{
			Dir = AV::DVec3{Island.X, Island.Y, Island.Z}.Normalized();
			Air = Island.Size();
		}
		else
		{
			double MinR = 0.0;
			Density->GetRadiusBounds(MinR, Air);
		}
	}
	else if (!FindOuterSurface(*Density, Dir, Air))
	{
		double MinR = 0.0, MaxR = 0.0;
		Density->GetRadiusBounds(MinR, MaxR);
		Air = MaxR;
	}
	const double TargetR = Air + GetCapsuleComponent()->GetScaledCapsuleHalfHeight() * 0.01 + 0.5;
	if (!Frames->TeleportFocus(BodyId, Dir * TargetR))
	{
		UE_LOG(LogAVPlayer, Warning, TEXT("AV.Player.GotoBody: this player is not the frame focus."));
		return false;
	}
	// The handoff event already started a ground wait; we are on the surface, so no relocation.
	bSpawnRelocated = true;
	UE_LOG(LogAVPlayer, Log, TEXT("AV.Player.GotoBody: on %s at r = %.1f m."), *BodyId.ToString(), TargetR);
	return true;
}

bool AAVPlayerCharacter::GotoPointOfInterest(int32 Index)
{
	UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	if (!Frames || !Registry)
	{
		return false;
	}
	const FName BodyId = Frames->GetActiveFrameId();
	const IAVPointsOfInterest* Pois = Cast<IAVPointsOfInterest>(Registry->GetRaw(UAVPointsOfInterest::StaticClass(), BodyId));
	const IAVDensitySource* Density = Cast<IAVDensitySource>(Registry->GetRaw(UAVDensitySource::StaticClass(), BodyId));
	if (!Pois || !Density)
	{
		UE_LOG(LogAVPlayer, Warning, TEXT("AV.Player.GotoPOI: %s has no points of interest."), *BodyId.ToString());
		return false;
	}
	const AV::DVec3 Here = Frames->EngineToFrameLocal(GetActorLocation());
	TArray<FAVPointOfInterest> List;
	Pois->GetPointsOfInterest(FVector3d(Here.X, Here.Y, Here.Z), 40000.0, false, List);
	if (!List.IsValidIndex(Index))
	{
		UE_LOG(LogAVPlayer, Warning, TEXT("AV.Player.GotoPOI: only %d points of interest within 40 km (asked for [%d])."), List.Num(), Index);
		return false;
	}
	const FAVPointOfInterest& Poi = List[Index];
	// North of the site (towards the -Z pole, AV::Geo), clear of its footprint, looking back south at it.
	const FVector3d Up = Poi.Up.GetSafeNormal();
	FVector3d East = FVector3d::CrossProduct(FVector3d::UnitZ(), Up);
	East = East.SizeSquared() > 1e-12 ? East.GetSafeNormal() : FVector3d::UnitX();
	const FVector3d North = FVector3d::CrossProduct(Up, East);
	const FVector3d Stand = Poi.Location - North * (Poi.Radius + 12.0);
	const AV::DVec3 Dir = AV::DVec3{Stand.X, Stand.Y, Stand.Z}.Normalized();
	double Air = 0.0;
	if (!FindOuterSurface(*Density, Dir, Air))
	{
		Air = Stand.Size();
	}
	const double TargetR = Air + GetCapsuleComponent()->GetScaledCapsuleHalfHeight() * 0.01 + 0.5;
	if (!Frames->TeleportFocus(BodyId, Dir * TargetR))
	{
		UE_LOG(LogAVPlayer, Warning, TEXT("AV.Player.GotoPOI: this player is not the frame focus."));
		return false;
	}
	bSpawnRelocated = true;
	// Face the site: aim at a point a third of the way up it, re-aimed until we settle.
	FaceTargetBody = BodyId;
	const FVector3d Aim = Poi.Location + Up * (Poi.Height * 0.33);
	FaceTargetLocal = AV::DVec3{Aim.X, Aim.Y, Aim.Z};
	FaceTargetSettle = 0.0f;
	UE_LOG(LogAVPlayer, Log, TEXT("AV.Player.GotoPOI: at %s (%s), %.0f m north of its centre, facing it (south)."),
		*Poi.DisplayName, *Poi.Layer.ToString(), Poi.Radius + 12.0);
	return true;
}

bool AAVPlayerCharacter::GotoWater(double MinColumnDepthM, double DropHeightM)
{
	UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	if (!Frames || !Registry)
	{
		return false;
	}
	const FName BodyId = Frames->GetActiveFrameId();
	const IAVPlanetSurface* Surface = Cast<IAVPlanetSurface>(Registry->GetRaw(UAVPlanetSurface::StaticClass(), BodyId));
	if (!Surface || !Surface->HasSolidSurface())
	{
		UE_LOG(LogAVPlayer, Warning, TEXT("AV.Player.GotoWater: %s has no surface water."), *BodyId.ToString());
		return false;
	}
	// Rings outwards from the player in the tangent plane; ring spacing grows with distance so
	// a 60 km search stays under ~40k surface queries. The first hit is (about) the nearest.
	const AV::DVec3 Here = Frames->EngineToFrameLocal(GetActorLocation());
	const AV::DVec3 Up = Here.Normalized();
	const AV::DVec3 Axis = FMath::Abs(Up.Z) < 0.9 ? AV::DVec3{0, 0, 1} : AV::DVec3{1, 0, 0};
	const AV::DVec3 East = AV::Cross(Axis, Up).Normalized();
	const AV::DVec3 North = AV::Cross(Up, East);
	const double R = Surface->GetMeanRadius();
	auto Try = [&](const AV::DVec3& Dir, FAVSurfacePoint& Out)
	{
		Out = Surface->QuerySurface(FVector3d(Dir.X, Dir.Y, Dir.Z), 0);
		return Out.bUnderwater && (Out.WaterSurfaceHeight - Out.Height) >= MinColumnDepthM;
	};
	FAVSurfacePoint Found;
	AV::DVec3 FoundDir = Up;
	bool bFound = Try(Up, Found);
	int32 Queries = 1;
	for (double Ring = 120.0; !bFound && Ring <= 60000.0; Ring += FMath::Max(120.0, Ring * 0.04))
	{
		const int32 N = FMath::Max(12, FMath::CeilToInt32(UE_DOUBLE_TWO_PI * Ring / FMath::Max(120.0, Ring * 0.04)));
		for (int32 I = 0; I < N && !bFound; ++I)
		{
			const double A = UE_DOUBLE_TWO_PI * I / N;
			const double Arc = Ring / R;
			const AV::DVec3 Tangent = East * FMath::Cos(A) + North * FMath::Sin(A);
			const AV::DVec3 Dir = (Up * FMath::Cos(Arc) + Tangent * FMath::Sin(Arc)).Normalized();
			++Queries;
			if (Try(Dir, Found))
			{
				FoundDir = Dir;
				bFound = true;
			}
		}
	}
	if (!bFound)
	{
		UE_LOG(LogAVPlayer, Warning, TEXT("AV.Player.GotoWater: no water %.0f m deep within 60 km (%d queries)."), MinColumnDepthM, Queries);
		return false;
	}
	if (!PlaceOnWater(FoundDir, DropHeightM))
	{
		return false;
	}
	UE_LOG(LogAVPlayer, Log, TEXT("AV.Player.GotoWater: %s %.1f m deep, %.1f km away (%d queries), %.1f m above the surface."),
		Found.WaterKind == EAVWaterKind::Lake ? TEXT("lake") : TEXT("ocean"), Found.WaterSurfaceHeight - Found.Height,
		(FoundDir * R - Up * R).Length() / 1000.0, Queries, DropHeightM);
	return true;
}

namespace
{
	/** What grows around a place, for the debug travel commands: they must not end in a crown or in reeds. */
	struct FPlantsNear
	{
		int32 Undergrowth = 0;        // everything but trees, rocks and fungi within UndergrowthM
		double NearestTreeM = 1.0e30;
		AV::DVec3 NearestTree;        // its foot, frame-local metres
	};

	FPlantsNear PlantsNear(const IAVPlanetSurface& Surface, const AV::DVec3& Dir, double TreesM, double UndergrowthM)
	{
		const double R = Surface.GetMeanRadius();
		const AV::DVec3 X = AV::Cross(FMath::Abs(Dir.Z) < 0.9 ? AV::DVec3{0, 0, 1} : AV::DVec3{1, 0, 0}, Dir).Normalized();
		const AV::DVec3 Y = AV::Cross(Dir, X); // X x Y points up: the corners run counter-clockwise from outside
		FVector3d Quad[4];
		const double Sx[4] = {-1.0, 1.0, 1.0, -1.0}, Sy[4] = {-1.0, -1.0, 1.0, 1.0};
		for (int32 I = 0; I < 4; ++I)
		{
			const AV::DVec3 Q = (Dir * R + (X * Sx[I] + Y * Sy[I]) * TreesM).Normalized();
			Quad[I] = FVector3d(Q.X, Q.Y, Q.Z);
		}
		TArray<FAVScatterInstance> Plants;
		Surface.ScatterVegetation(Quad, 0, Plants);
		const TConstArrayView<FAVVegetationType> Types = Surface.GetVegetationTypes();
		FPlantsNear Out;
		for (const FAVScatterInstance& P : Plants)
		{
			if (!Types.IsValidIndex(P.Type))
			{
				continue;
			}
			const EAVVegetationKind Kind = Types[P.Type].Kind;
			const AV::DVec3 Foot{P.Position.X, P.Position.Y, P.Position.Z};
			const double Away = (Foot.Normalized() - Dir).Length() * R;
			if (Kind == EAVVegetationKind::Tree)
			{
				if (Away < Out.NearestTreeM)
				{
					Out.NearestTreeM = Away;
					Out.NearestTree = Foot;
				}
			}
			else if (Kind != EAVVegetationKind::Rock && Kind != EAVVegetationKind::Fungus && Away < UndergrowthM)
			{
				++Out.Undergrowth;
			}
		}
		return Out;
	}
}

bool AAVPlayerCharacter::StandFacing(const AV::DVec3& Dir, const AV::DVec3& Target)
{
	UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	if (!Frames || !Registry)
	{
		return false;
	}
	const FName BodyId = Frames->GetActiveFrameId();
	const IAVPlanetSurface* Surface = Cast<IAVPlanetSurface>(Registry->GetRaw(UAVPlanetSurface::StaticClass(), BodyId));
	const IAVDensitySource* Density = Cast<IAVDensitySource>(Registry->GetRaw(UAVDensitySource::StaticClass(), BodyId));
	if (!Surface)
	{
		return false;
	}
	double Air = 0.0;
	if (!Density || !FindOuterSurface(*Density, Dir, Air))
	{
		Air = Surface->GetMeanRadius() + Surface->QuerySurface(FVector3d(Dir.X, Dir.Y, Dir.Z), 0).Height;
	}
	if (!Frames->TeleportFocus(BodyId, Dir * (Air + GetCapsuleComponent()->GetScaledCapsuleHalfHeight() * 0.01 + 0.5)))
	{
		UE_LOG(LogAVPlayer, Warning, TEXT("AV.Player: this player is not the frame focus."));
		return false;
	}
	bSpawnRelocated = true;
	FaceTargetBody = BodyId;
	FaceTargetLocal = Target;
	FaceTargetSettle = 0.0f;
	return true;
}

bool AAVPlayerCharacter::GotoTrail(const FString& Biome)
{
	UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	const IAVPlanetSurface* Surface = Frames && Registry ? Cast<IAVPlanetSurface>(Registry->GetRaw(UAVPlanetSurface::StaticClass(), Frames->GetActiveFrameId())) : nullptr;
	if (!Surface || !Surface->HasSolidSurface())
	{
		return false;
	}
	const double R = Surface->GetMeanRadius();
	const AV::DVec3 Up = Frames->EngineToFrameLocal(GetActorLocation()).Normalized();
	const AV::DVec3 East = AV::Cross(FMath::Abs(Up.Z) < 0.9 ? AV::DVec3{0, 0, 1} : AV::DVec3{1, 0, 0}, Up).Normalized();
	const AV::DVec3 North = AV::Cross(Up, East);
	auto Fits = [&](const FVector3d& Dir, FName* OutBiome)
	{
		const FAVSurfacePoint P = Surface->QuerySurface(Dir, 3);
		if (OutBiome)
		{
			*OutBiome = P.Biome;
		}
		return !P.bUnderwater && P.Height > 5.0 && (Biome.IsEmpty() || P.Biome.ToString().Contains(Biome));
	};
	// Rings outwards. Only places in the right biome are simulated (about 40 ms per cell), a few dozen at most.
	int32 Tried = 0;
	for (double Ring = 0.0; Ring < R * 2.5 && Tried < 40; Ring += FMath::Max(400.0, Ring * 0.06))
	{
		const int32 N = Ring > 0.0 ? 48 : 1; // wetland is under one per cent of the land
		for (int32 I = 0; I < N && Tried < 40; ++I)
		{
			const double A = UE_DOUBLE_TWO_PI * (I + 0.5 * (int32(Ring) & 1)) / N;
			const AV::DVec3 At = (Up * FMath::Cos(Ring / R) + (East * FMath::Cos(A) + North * FMath::Sin(A)) * FMath::Sin(Ring / R)).Normalized();
			const FVector3d Dir(At.X, At.Y, At.Z);
			if (!Fits(Dir, nullptr))
			{
				continue;
			}
			++Tried;
			TArray<FAVTrailGroup> Groups;
			Surface->GetTrails(Dir * R, 100.0, Groups);
			const FAVTrailGroup::FTrail* Best = nullptr;
			int32 BestPoint = 0;
			for (const FAVTrailGroup& G : Groups)
			{
				for (const FAVTrailGroup::FTrail& T : G.Trails)
				{
					const int32 Mid = T.Points.Num() / 2;
					if (T.Points.Num() > 12 && (!Best || T.Wear > Best->Wear) && Fits(T.Points[Mid].GetSafeNormal(), nullptr))
					{
						Best = &T;
						BestPoint = Mid;
					}
				}
			}
			if (Best)
			{
				const FVector3d Stand = Best->Points[BestPoint].GetSafeNormal(), Ahead = Best->Points[BestPoint + 4].GetSafeNormal();
				FName Where;
				Fits(Stand, &Where);
				const FVector3d Target = Ahead * (R + Surface->QuerySurface(Ahead, 0).Height + 0.3);
				UE_LOG(LogAVPlayer, Log, TEXT("AV.Player.GotoTrail: a trail of %d m in %s, wear %.2f, %.1f km from here (%d places tried)."),
					Best->Points.Num() * 3, *Where.ToString(), Best->Wear, Ring * 0.001, Tried);
				return StandFacing(AV::DVec3{Stand.X, Stand.Y, Stand.Z}, AV::DVec3{Target.X, Target.Y, Target.Z});
			}
		}
	}
	UE_LOG(LogAVPlayer, Warning, TEXT("AV.Player.GotoTrail: no trail found%s%s (%d places tried)."), Biome.IsEmpty() ? TEXT("") : TEXT(" in biome "), *Biome, Tried);
	return false;
}

bool AAVPlayerCharacter::GotoPlant(const FString& Name)
{
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	const IAVPlanetSurface* Surface = Frames && Registry ? Cast<IAVPlanetSurface>(Registry->GetRaw(UAVPlanetSurface::StaticClass(), Frames->GetActiveFrameId())) : nullptr;
	if (!Surface || !Surface->HasSolidSurface())
	{
		return false;
	}
	const TConstArrayView<FAVVegetationType> Types = Surface->GetVegetationTypes();
	TSet<int32> Wanted;
	TSet<FName> Biomes;
	int32 Lod = 3;
	for (int32 I = 0; I < Types.Num(); ++I)
	{
		if (Types[I].Name.ToString().Equals(Name, ESearchCase::IgnoreCase))
		{
			Wanted.Add(I);
			Biomes.Add(Types[I].Biome);
			Lod = FMath::Clamp(Types[I].MaxLod, 0, Lod);
		}
	}
	const double R = Surface->GetMeanRadius();
	const AV::DVec3 Up = Frames->EngineToFrameLocal(GetActorLocation()).Normalized();
	const AV::DVec3 East = AV::Cross(FMath::Abs(Up.Z) < 0.9 ? AV::DVec3{0, 0, 1} : AV::DVec3{1, 0, 0}, Up).Normalized();
	const AV::DVec3 North = AV::Cross(Up, East);
	// Rings outwards, a square of 128 m at each place in the right biome: a few milliseconds each.
	int32 Tried = 0;
	for (double Ring = 0.0; !Wanted.IsEmpty() && Ring < R * 3.0 && Tried < 200; Ring += FMath::Max(200.0, Ring * 0.12))
	{
		const int32 N = Ring > 0.0 ? 16 : 1;
		for (int32 I = 0; I < N && Tried < 200; ++I)
		{
			const double A = UE_DOUBLE_TWO_PI * I / N;
			const AV::DVec3 At = (Up * FMath::Cos(Ring / R) + (East * FMath::Cos(A) + North * FMath::Sin(A)) * FMath::Sin(Ring / R)).Normalized();
			if (!Biomes.Contains(Surface->QuerySurface(FVector3d(At.X, At.Y, At.Z), 3).Biome))
			{
				continue;
			}
			++Tried;
			const AV::DVec3 E = AV::Cross(FMath::Abs(At.Z) < 0.9 ? AV::DVec3{0, 0, 1} : AV::DVec3{1, 0, 0}, At).Normalized(), Q = AV::Cross(At, E);
			FVector3d Corners[4]; // counter-clockwise from outside
			for (int32 K = 0; K < 4; ++K)
			{
				const AV::DVec3 C = (At * R + E * (K == 1 || K == 2 ? 64.0 : -64.0) + Q * (K >= 2 ? 64.0 : -64.0)).Normalized();
				Corners[K] = FVector3d(C.X, C.Y, C.Z);
			}
			TArray<FAVScatterInstance> Plants;
			Surface->ScatterVegetation(Corners, Lod, Plants);
			const FAVScatterInstance* Best = nullptr;
			for (const FAVScatterInstance& P : Plants)
			{
				if (Wanted.Contains(P.Type) && (!Best || P.Scale > Best->Scale))
				{
					Best = &P;
				}
			}
			if (Best)
			{
				const AV::DVec3 Foot{Best->Position.X, Best->Position.Y, Best->Position.Z};
				UE_LOG(LogAVPlayer, Log, TEXT("AV.Player.GotoPlant: %s in %s, scale %.2f, %.1f km from here (%d places tried)."), *Name, *Types[Best->Type].Biome.ToString(),
					Best->Scale, Ring * 0.001, Tried);
				return StandFacing((Foot + E * 5.0).Normalized(), Foot + At * 0.5);
			}
		}
	}
	UE_LOG(LogAVPlayer, Warning, TEXT("AV.Player.GotoPlant: %s '%s' (%d places tried)."), Wanted.IsEmpty() ? TEXT("this world has no") : TEXT("found no"), *Name, Tried);
	return false;
}

bool AAVPlayerCharacter::GotoValley(int32 Index, double Away)
{
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	if (!Frames || !Registry)
	{
		return false;
	}
	const FName BodyId = Frames->GetActiveFrameId();
	const IAVPlanetSurface* Surface = Cast<IAVPlanetSurface>(Registry->GetRaw(UAVPlanetSurface::StaticClass(), BodyId));
	const IAVPointsOfInterest* Pois = Cast<IAVPointsOfInterest>(Registry->GetRaw(UAVPointsOfInterest::StaticClass(), BodyId));
	if (!Surface || !Pois)
	{
		return false;
	}
	// Counted from where this was first asked, so a number means the same valley for the rest of the game.
	if (ValleysBody != BodyId)
	{
		const AV::DVec3 Here = Frames->EngineToFrameLocal(GetActorLocation());
		ValleysBody = BodyId;
		ValleysFrom = FVector3d(Here.X, Here.Y, Here.Z);
	}
	// The list of places is cheap; only the chosen valley's stream is traced.
	TArray<FAVPointOfInterest> List;
	for (double Radius = 100000.0; List.Num() <= Index && Radius <= 400000.0; Radius *= 2.0)
	{
		List.Reset();
		Pois->GetPointsOfInterest(ValleysFrom, Radius, true, List);
		List.RemoveAll([](const FAVPointOfInterest& P) { return P.Kind != EAVPointOfInterestKind::Valley; });
	}
	List.Sort([this](const FAVPointOfInterest& A, const FAVPointOfInterest& B)
	{
		return (A.Location - ValleysFrom).SizeSquared() < (B.Location - ValleysFrom).SizeSquared();
	});
	TArray<FAVValley> Found;
	if (List.IsValidIndex(Index))
	{
		Surface->GetValleys(List[Index].Location, 10.0, Found);
	}
	if (Found.IsEmpty() || Found[0].Stream.IsEmpty())
	{
		UE_LOG(LogAVPlayer, Warning, TEXT("AV.Player.GotoValley: only %d valleys within 400 km."), List.Num());
		return false;
	}
	const FAVValley& V = Found[0];
	// The highest fall.
	double Drop = 0.0, Highest = 0.0;
	int32 Foot = V.Stream.Num() - 1;
	for (int32 I = 1; I < V.Stream.Num(); ++I)
	{
		Drop = V.Stream[I].bFalling ? Drop + V.Stream[I - 1].Position.Size() - V.Stream[I].Position.Size() : 0.0;
		if (Drop > Highest)
		{
			Highest = Drop;
			Foot = I;
		}
	}
	const FVector3d Fall = V.Stream[Foot].Position, Side = FVector3d::CrossProduct(V.Centre, V.Axis);
	FVector3d Stand = Fall, Aim = Fall + V.Centre * (0.5 * Highest);
	auto GroundAt = [&](const FVector3d& P) { return Surface->GetMeanRadius() + Surface->QuerySurface(P.GetSafeNormal(), 0).Height; };
	if (Away > 0.0)
	{
		// As straight before the fall as there is dry ground, looking at the lower part of it. Pools are wider than 5 m: there it
		// is where the head stays highest over the water.
		double Best = -UE_DOUBLE_BIG_NUMBER;
		for (int32 K = 0; K <= 36; ++K)
		{
			const double Turn = FMath::DegreesToRadians((K % 2 ? 1.0 : -1.0) * 2.5 * ((K + 1) / 2) * 2.0);
			const FVector3d P = Fall + (Side * FMath::Sin(Turn) - V.Axis * FMath::Cos(Turn)) * Away;
			// The water beside it: the nearest point of the stream.
			double Near = UE_DOUBLE_BIG_NUMBER, Water = 0.0;
			for (int32 I = Foot; I < V.Stream.Num(); ++I)
			{
				if (const double D = (V.Stream[I].Position - P).SizeSquared(); D < Near)
				{
					Near = D;
					Water = V.Stream[I].Position.Size();
				}
			}
			const double Over = GroundAt(P) - Water;
			// Dry is enough; a rock face far above the water is no place to look from.
			const double Score = FMath::Min(Over, 0.3) * 40.0 - FMath::Max(Over - 6.0, 0.0) * 4.0 - FMath::Abs(FMath::RadiansToDegrees(Turn)) * 0.1;
			if (Score > Best)
			{
				Best = Score;
				Stand = P;
			}
		}
		Aim = Fall + V.Centre * FMath::Min(0.3 * Highest, 0.6 * Away);
	}
	else if (Away == 0.0)
	{
		// The last calm water before the drop, a step from its edge.
		int32 Lip = Foot;
		while (Lip > 0 && V.Stream[Lip].bFalling)
		{
			--Lip;
		}
		const FAVValley::FStreamPoint& P = V.Stream[Lip];
		Stand = P.Position + V.Axis * 5.0 + FVector3d(P.Across) * (P.Right + 2.0);
		Aim = P.Position - V.Centre * 4.0 - V.Axis * 2.0;
	}
	else
	{
		// The shore wanders: from the lake's middle down the valley to the first dry ground, and some steps on.
		double Out = 0.3 * V.LakeRadius;
		while (Out < 1.2 * V.LakeRadius && Surface->QuerySurface((V.Centre * V.LakeSurface - V.Axis * Out).GetSafeNormal(), 2).bUnderwater)
		{
			Out += 3.0;
		}
		Stand = V.Centre * V.LakeSurface - V.Axis * (Out + 14.0);
	}
	const FVector3d Up = Stand.GetSafeNormal();
	UE_LOG(LogAVPlayer, Log, TEXT("AV.Player.GotoValley: number %d, %s, %.1f km from where the count began, lake up to %.0f m across, falls start %.0f m above it, the highest is %.0f m."),
		Index, *List[Index].DisplayName, (List[Index].Location - ValleysFrom).Size() * 0.001, V.LakeRadius * 2.0, V.Stream[0].Position.Size() - V.LakeSurface, Highest);
	return StandFacing(AV::DVec3{Up.X, Up.Y, Up.Z}, AV::DVec3{Aim.X, Aim.Y, Aim.Z});
}

bool AAVPlayerCharacter::GotoLake(bool bPond, bool bShore)
{
	UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	const IAVPlanetSurface* Surface = Frames && Registry ? Cast<IAVPlanetSurface>(Registry->GetRaw(UAVPlanetSurface::StaticClass(), Frames->GetActiveFrameId())) : nullptr;
	if (!Surface || !Surface->HasSolidSurface())
	{
		return false;
	}
	const AV::DVec3 Here = Frames->EngineToFrameLocal(GetActorLocation());
	const AV::DVec3 Up = Here.Normalized();
	const double R = Surface->GetMeanRadius();
	auto Point = [&](const AV::DVec3& D) { return Surface->QuerySurface(FVector3d(D.X, D.Y, D.Z), 0); };
	AV::DVec3 Middle;
	double Best = 1.0e30;
	if (bPond)
	{
		double Sea = 0.0;
		if (Surface->GetSeaLevelRadius(Sea))
		{
			// The same map the water material reads, and the pond cell nearest to here with some depth.
			AV::Water::InlandParams P;
			P.Centre = Up;
			P.Radius = Sea;
			const AV::Water::InlandMap Map = AV::Water::BuildInlandMap(P, [&](const AV::DVec3& D)
			{
				const FAVSurfacePoint At = Surface->QuerySurface(FVector3d(D.X, D.Y, D.Z), 5);
				return At.bUnderwater && At.WaterKind == EAVWaterKind::Ocean;
			});
			for (int32 J = 0; J < Map.N; ++J)
			{
				for (int32 I = 0; I < Map.N; ++I)
				{
					const AV::DVec3 D = Map.Direction(I, J);
					const double Away = (D - Up).Length() * R;
					if (Away < Best && Map.Sample(D * Sea) > 0.95)
					{
						const FAVSurfacePoint At = Point(D);
						if (At.bUnderwater && At.WaterKind == EAVWaterKind::Ocean && At.WaterSurfaceHeight - At.Height > 2.0)
						{
							Best = Away;
							Middle = D;
						}
					}
				}
			}
		}
	}
	else
	{
		TArray<FAVWaterBody> Lakes;
		Surface->GetLakes(FVector3d(Here.X, Here.Y, Here.Z), 60000.0, Lakes);
		for (const FAVWaterBody& L : Lakes)
		{
			const AV::DVec3 D = AV::DVec3{L.CentreDirection.X, L.CentreDirection.Y, L.CentreDirection.Z}.Normalized();
			const double Away = (D - Up).Length() * R;
			if (!L.bFrozen && Away < Best && Point(D).bUnderwater)
			{
				Best = Away;
				Middle = D;
			}
		}
	}
	const TCHAR* What = bPond ? TEXT("pond") : TEXT("lake");
	if (Best > 1.0e29)
	{
		UE_LOG(LogAVPlayer, Warning, TEXT("AV.Player.GotoLake: no open %s near here."), What);
		return false;
	}
	UE_LOG(LogAVPlayer, Log, TEXT("AV.Player.GotoLake: %s %.1f km away, direction %.6f %.6f %.6f%s."), What, Best * 0.001, Middle.X, Middle.Y, Middle.Z,
		bShore ? TEXT(", on its bank") : TEXT(""));
	if (!bShore)
	{
		return PlaceOnWater(Middle, 0.2);
	}
	// Out from the middle in the direction that reaches dry ground first, and a few steps further up the bank.
	const AV::DVec3 T1 = AV::Cross(FMath::Abs(Middle.Z) < 0.9 ? AV::DVec3{0, 0, 1} : AV::DVec3{1, 0, 0}, Middle).Normalized();
	const AV::DVec3 T2 = AV::Cross(Middle, T1);
	// First a bank free of all plants (reeds hide the lake), else one with no tree within 6 m to stand inside of.
	for (const bool bBare : {true, false})
	{
		for (double Arc = 2.0; Arc < 6000.0; Arc += FMath::Max(2.0, Arc * 0.01))
		{
			for (int32 K = 0; K < 16; ++K)
			{
				const double A = UE_DOUBLE_TWO_PI * K / 16.0;
				const AV::DVec3 T = T1 * FMath::Cos(A) + T2 * FMath::Sin(A);
				if (Point((Middle * R + T * Arc).Normalized()).bUnderwater)
				{
					continue;
				}
				// The water's edge, not dry land some way behind it.
				if (!Point((Middle * R + T * (Arc - FMath::Max(4.0, Arc * 0.012))).Normalized()).bUnderwater)
				{
					continue;
				}
				const AV::DVec3 Bank = (Middle * R + T * (Arc + 3.0)).Normalized();
				if (Point(Bank).bUnderwater)
				{
					continue;
				}
				const FPlantsNear Near = PlantsNear(*Surface, Bank, 8.0, 4.0);
				if (Near.NearestTreeM >= 6.0 && (!bBare || Near.Undergrowth == 0))
				{
					const FAVSurfacePoint M = Point(Middle);
					return StandFacing(Bank, Middle * (R + M.WaterSurfaceHeight));
				}
			}
		}
	}
	return PlaceOnWater(Middle, 0.2);
}

bool AAVPlayerCharacter::GotoClearing()
{
	UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	const FName BodyId = Frames ? Frames->GetActiveFrameId() : NAME_None;
	const IAVPlanetSurface* Surface = Registry ? Cast<IAVPlanetSurface>(Registry->GetRaw(UAVPlanetSurface::StaticClass(), BodyId)) : nullptr;
	if (!Frames || !Surface || !Surface->HasSolidSurface())
	{
		return false;
	}
	const AV::DVec3 Up = Frames->EngineToFrameLocal(GetActorLocation()).Normalized();
	const AV::DVec3 T1 = AV::Cross(FMath::Abs(Up.Z) < 0.9 ? AV::DVec3{0, 0, 1} : AV::DVec3{1, 0, 0}, Up).Normalized();
	const AV::DVec3 T2 = AV::Cross(Up, T1);
	const double R = Surface->GetMeanRadius();
	// The barest of the places tried, nearest first; a bare one ends the search.
	AV::DVec3 Best, BestTree;
	int32 Fewest = MAX_int32, Tried = 0;
	double BestArc = 0.0;
	for (double Arc = 10.0; Arc < 1500.0 && Tried < 3000 && Fewest > 0; Arc += 15.0)
	{
		const int32 N = FMath::Max(6, FMath::CeilToInt32(UE_DOUBLE_TWO_PI * Arc / 15.0));
		for (int32 I = 0; I < N && Fewest > 0; ++I)
		{
			const double A = UE_DOUBLE_TWO_PI * I / N;
			const AV::DVec3 D = (Up * R + (T1 * FMath::Cos(A) + T2 * FMath::Sin(A)) * Arc).Normalized();
			const FAVSurfacePoint At = Surface->QuerySurface(FVector3d(D.X, D.Y, D.Z), 0);
			++Tried;
			if (At.bUnderwater || At.Height < 1.0)
			{
				continue;
			}
			const FPlantsNear Near = PlantsNear(*Surface, D, 20.0, 5.0);
			if (Near.NearestTreeM >= 8.0 && Near.NearestTreeM <= 18.0 && Near.Undergrowth < Fewest)
			{
				Fewest = Near.Undergrowth;
				Best = D;
				BestTree = Near.NearestTree;
				BestArc = Arc;
			}
		}
	}
	if (Fewest == MAX_int32)
	{
		UE_LOG(LogAVPlayer, Warning, TEXT("AV.Player.GotoClearing: none within 1.5 km (%d places tried)."), Tried);
		return false;
	}
	UE_LOG(LogAVPlayer, Log, TEXT("AV.Player.GotoClearing: %.0f m away, %d low plants within 5 m (%d places tried), direction %.6f %.6f %.6f."),
		BestArc, Fewest, Tried, Best.X, Best.Y, Best.Z);
	return StandFacing(Best, BestTree);
}

bool AAVPlayerCharacter::GotoCave()
{
	UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	const FName BodyId = Frames ? Frames->GetActiveFrameId() : NAME_None;
	const IAVPlanetSurface* Surface = Registry ? Cast<IAVPlanetSurface>(Registry->GetRaw(UAVPlanetSurface::StaticClass(), BodyId)) : nullptr;
	const IAVDensitySource* Density = Registry ? Cast<IAVDensitySource>(Registry->GetRaw(UAVDensitySource::StaticClass(), BodyId)) : nullptr;
	if (!Frames || !Surface || !Density || !Surface->HasSolidSurface())
	{
		return false;
	}
	const AV::DVec3 Up = Frames->EngineToFrameLocal(GetActorLocation()).Normalized();
	const AV::DVec3 T1 = AV::Cross(FMath::Abs(Up.Z) < 0.9 ? AV::DVec3{0, 0, 1} : AV::DVec3{1, 0, 0}, Up).Normalized();
	const AV::DVec3 T2 = AV::Cross(Up, T1);
	const double R = Surface->GetMeanRadius();
	// Open: dry land by the height field, yet air from its top to 6 m under it (a thin roof is no opening).
	auto IsOpen = [&](const AV::DVec3& D)
	{
		const FAVSurfacePoint At = Surface->QuerySurface(FVector3d(D.X, D.Y, D.Z), 0);
		if (At.bUnderwater || At.Height < 1.0)
		{
			return false;
		}
		for (const double Below : {0.3, 1.0, 2.0, 4.0, 6.0})
		{
			const AV::DVec3 Q = D * (R + At.Height - Below);
			if (Density->Sample(Q.X, Q.Y, Q.Z, 0).Distance <= 0.0f) // air next to ground carries its material too
			{
				return false;
			}
		}
		return true;
	};
	// Bushes at the rim hide the hole: the clearest of the first openings, a clear one ends the search.
	int32 Probes = 0, Found = 0, Fewest = MAX_int32;
	double BestArc = 0.0;
	AV::DVec3 BestStand, BestHole;
	for (double Arc = 10.0; Arc < 4000.0 && Found < 60 && Fewest > 0; Arc += 8.0)
	{
		const int32 N = FMath::Max(8, FMath::CeilToInt32(UE_DOUBLE_TWO_PI * Arc / 8.0));
		for (int32 I = 0; I < N && Found < 60 && Fewest > 0; ++I)
		{
			const double A = UE_DOUBLE_TWO_PI * I / N;
			const AV::DVec3 T = T1 * FMath::Cos(A) + T2 * FMath::Sin(A);
			const AV::DVec3 Hole = (Up * R + T * Arc).Normalized();
			++Probes;
			// Wide enough to see from a few steps away, not a crack in the ground.
			const AV::DVec3 Side = AV::Cross(Hole, T);
			if (!IsOpen(Hole) || !IsOpen((Hole * R + Side * 2.0).Normalized()) || !IsOpen((Hole * R - Side * 2.0).Normalized())
				|| !IsOpen((Hole * R + T * 2.0).Normalized()))
			{
				continue;
			}
			// Back towards the start to the rim, and 3 m on: from further away litter and plants hide a hole in flat ground.
			double Back = 0.0;
			while (Back < 30.0 && IsOpen((Hole * R - T * Back).Normalized()))
			{
				Back += 0.5;
			}
			const AV::DVec3 Stand = (Hole * R - T * (Back + 3.0)).Normalized();
			++Found;
			const FPlantsNear Near = PlantsNear(*Surface, Stand, 8.0, 3.5);
			const int32 Plants = Near.Undergrowth + (Near.NearestTreeM < 4.0 ? 1000 : 0);
			if (Plants < Fewest)
			{
				Fewest = Plants;
				BestArc = Arc;
				BestStand = Stand;
				BestHole = Hole;
			}
		}
	}
	if (Found > 0)
	{
		const double Ground = R + Surface->QuerySurface(FVector3d(BestHole.X, BestHole.Y, BestHole.Z), 0).Height;
		UE_LOG(LogAVPlayer, Log, TEXT("AV.Player.GotoCave: opening %.0f m away (%d probes, clearest of %d), direction %.6f %.6f %.6f."),
			BestArc, Probes, Found, BestHole.X, BestHole.Y, BestHole.Z);
		return StandFacing(BestStand, BestHole * (Ground - 3.0));
	}
	UE_LOG(LogAVPlayer, Warning, TEXT("AV.Player.GotoCave: no opening within 4 km (%d probes)."), Probes);
	return false;
}

bool AAVPlayerCharacter::PlaceOnWater(const AV::DVec3& UnitDirection, double DropHeightM)
{
	UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	if (!Frames || !Registry)
	{
		return false;
	}
	const FName BodyId = Frames->GetActiveFrameId();
	const IAVPlanetSurface* Surface = Cast<IAVPlanetSurface>(Registry->GetRaw(UAVPlanetSurface::StaticClass(), BodyId));
	if (!Surface)
	{
		return false;
	}
	const AV::DVec3 Dir = UnitDirection.Normalized();
	const FAVSurfacePoint Col = Surface->QuerySurface(FVector3d(Dir.X, Dir.Y, Dir.Z), 0);
	if (!Col.bUnderwater)
	{
		UE_LOG(LogAVPlayer, Warning, TEXT("PlaceOnWater: no water there."));
		return false;
	}
	const double TargetR = Surface->GetMeanRadius() + Col.WaterSurfaceHeight + GetCapsuleComponent()->GetScaledCapsuleHalfHeight() * 0.01 + FMath::Max(DropHeightM, 0.0);
	if (!Frames->TeleportFocus(BodyId, Dir * TargetR))
	{
		UE_LOG(LogAVPlayer, Warning, TEXT("PlaceOnWater: this player is not the frame focus."));
		return false;
	}
	bSpawnRelocated = true;
	return true;
}

static FAutoConsoleCommandWithWorldAndArgs GAVPlayerGotoWaterCmd(
	TEXT("AV.Player.GotoWater"),
	TEXT("AV.Player.GotoWater [MinDepthM=8] [DropM=0.5] — debug travel: float on the nearest water at least MinDepthM deep, DropM above it (try 6 for a dive)."),
	FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
	{
		if (!World)
		{
			return;
		}
		APlayerController* PC = World->GetFirstPlayerController();
		if (AAVPlayerCharacter* Player = PC ? Cast<AAVPlayerCharacter>(PC->GetPawn()) : nullptr)
		{
			Player->GotoWater(Args.Num() > 0 ? FCString::Atod(*Args[0]) : 8.0, Args.Num() > 1 ? FCString::Atod(*Args[1]) : 0.5);
		}
	}));

static FAutoConsoleCommandWithWorldAndArgs GAVPlayerGotoLakeCmd(
	TEXT("AV.Player.GotoLake"),
	TEXT("AV.Player.GotoLake [pond] [shore] — debug travel: float in the middle of the nearest lake, or stand on its bank facing it. pond = the nearest\n")
	TEXT("water at sea level with no way to the sea."),
	FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
	{
		APlayerController* PC = World ? World->GetFirstPlayerController() : nullptr;
		if (AAVPlayerCharacter* Player = PC ? Cast<AAVPlayerCharacter>(PC->GetPawn()) : nullptr)
		{
			Player->GotoLake(Args.Contains(TEXT("pond")), Args.Contains(TEXT("shore")));
		}
	}));

static FAutoConsoleCommandWithWorldAndArgs GAVPlayerGotoCaveCmd(
	TEXT("AV.Player.GotoCave"),
	TEXT("AV.Player.GotoCave — debug travel: stand at the rim of the nearest cave opening in dry ground, facing it."),
	FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>&, UWorld* World)
	{
		APlayerController* PC = World ? World->GetFirstPlayerController() : nullptr;
		if (AAVPlayerCharacter* Player = PC ? Cast<AAVPlayerCharacter>(PC->GetPawn()) : nullptr)
		{
			Player->GotoCave();
		}
	}));

static FAutoConsoleCommandWithWorldAndArgs GAVPlayerGotoClearingCmd(
	TEXT("AV.Player.GotoClearing"),
	TEXT("AV.Player.GotoClearing — debug travel: stand on the barest ground near here with a tree 8 to 18 m away, facing it (for looking at tree shadows)."),
	FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>&, UWorld* World)
	{
		APlayerController* PC = World ? World->GetFirstPlayerController() : nullptr;
		if (AAVPlayerCharacter* Player = PC ? Cast<AAVPlayerCharacter>(PC->GetPawn()) : nullptr)
		{
			Player->GotoClearing();
		}
	}));

static FAutoConsoleCommandWithWorldAndArgs GAVPlayerGotoValleyCmd(
	TEXT("AV.Player.GotoValley"),
	TEXT("AV.Player.GotoValley [Number=0] [falls [metres=45] | lip] — debug travel: the lower lake shore of an alpine valley, facing its falls; with falls, that far from the foot of the highest; with lip, at its top. Numbers count outwards from where this was first used and keep their valley."),
	FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
	{
		APlayerController* PC = World ? World->GetFirstPlayerController() : nullptr;
		if (AAVPlayerCharacter* Player = PC ? Cast<AAVPlayerCharacter>(PC->GetPawn()) : nullptr)
		{
			double Away = -1.0;
			if (Args.Contains(TEXT("lip")))
			{
				Away = 0.0;
			}
			else if (const int32 At = Args.IndexOfByKey(TEXT("falls")); At != INDEX_NONE)
			{
				Away = Args.IsValidIndex(At + 1) ? FMath::Clamp(FCString::Atod(*Args[At + 1]), 3.0, 1000.0) : 45.0;
			}
			Player->GotoValley(Args.Num() > 0 ? FMath::Max(FCString::Atoi(*Args[0]), 0) : 0, Away);
		}
	}));

static FAutoConsoleCommandWithWorldAndArgs GAVPlayerGotoTrailCmd(
	TEXT("AV.Player.GotoTrail"),
	TEXT("AV.Player.GotoTrail [Biome] — debug travel: stand on the nearest well-worn animal trail, looking along it; Biome is part of a biome's name (Savanna, Tundra, Boreal, ...)."),
	FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
	{
		APlayerController* PC = World ? World->GetFirstPlayerController() : nullptr;
		if (AAVPlayerCharacter* Player = PC ? Cast<AAVPlayerCharacter>(PC->GetPawn()) : nullptr)
		{
			Player->GotoTrail(FString::Join(Args, TEXT(" ")));
		}
	}));

static FAutoConsoleCommandWithWorldAndArgs GAVPlayerGotoPlantCmd(
	TEXT("AV.Player.GotoPlant"),
	TEXT("AV.Player.GotoPlant <species> — debug travel: stand 5 m from the nearest plant or rock of that name, wherever on this world it grows (Desert Boulder, Saguaro, ...)."),
	FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
	{
		APlayerController* PC = World ? World->GetFirstPlayerController() : nullptr;
		if (AAVPlayerCharacter* Player = PC ? Cast<AAVPlayerCharacter>(PC->GetPawn()) : nullptr)
		{
			Player->GotoPlant(FString::Join(Args, TEXT(" ")));
		}
	}));

static FAutoConsoleCommandWithWorldAndArgs GAVPlayerGotoPoiCmd(
	TEXT("AV.Player.GotoPOI"),
	TEXT("AV.Player.GotoPOI [Index=0] — debug travel: stand beside the Index-th nearest ruin or landmark (see AV.POI.List), at rest."),
	FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
	{
		if (!World)
		{
			return;
		}
		APlayerController* PC = World->GetFirstPlayerController();
		if (AAVPlayerCharacter* Player = PC ? Cast<AAVPlayerCharacter>(PC->GetPawn()) : nullptr)
		{
			Player->GotoPointOfInterest(Args.Num() > 0 ? FCString::Atoi(*Args[0]) : 0);
		}
	}));

bool AAVPlayerCharacter::GotoGround(const FString& MaterialName, FName BodyId, bool bSteep)
{
	UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	if (!Frames || !Registry)
	{
		return false;
	}
	if (BodyId.IsNone())
	{
		BodyId = Frames->GetActiveFrameId();
	}
	// Case-insensitive name; a family is accepted: "Sand" also finds RedSand (DuneWorld's ergs are
	// RedSand on top), "Regolith" also DarkRegolith.
	uint8 Wanted = 0;
	for (int32 I = 0; I < AV::DefaultMaterialCount; ++I)
	{
		if (FCString::Stricmp(*MaterialName, ANSI_TO_TCHAR(AV::DefaultMaterialTable[I].Name)) == 0)
		{
			Wanted = AV::DefaultMaterialTable[I].Id;
		}
	}
	uint8 Alias = Wanted;
	if (Wanted == AV::Mat::Sand) { Alias = AV::Mat::RedSand; }
	else if (Wanted == AV::Mat::RedSand) { Alias = AV::Mat::Sand; }
	else if (Wanted == AV::Mat::Regolith) { Alias = AV::Mat::DarkRegolith; }
	else if (Wanted == AV::Mat::DarkRegolith) { Alias = AV::Mat::Regolith; }
	const IAVDensitySource* Density = Cast<IAVDensitySource>(Registry->GetRaw(UAVDensitySource::StaticClass(), BodyId));
	const IAVPlanetSurface* Surface = Cast<IAVPlanetSurface>(Registry->GetRaw(UAVPlanetSurface::StaticClass(), BodyId));
	if (Wanted == 0 || !Density || !Surface || !Surface->HasSolidSurface())
	{
		UE_LOG(LogAVPlayer, Warning, TEXT("AV.Player.GotoGround: unknown material '%s' or %s has no solid ground (names: Snow, Sand, RedSand, Grass, Regolith, Ash, Mud, ...)."),
			*MaterialName, *BodyId.ToString());
		return false;
	}
	// Start from here on the current body, else the body's recommended start.
	AV::DVec3 Start{0.0, 0.0, 1.0};
	if (BodyId == Frames->GetActiveFrameId())
	{
		Start = Frames->EngineToFrameLocal(GetActorLocation()).Normalized();
	}
	else if (FVector3d Rec; Surface->FindSpawnDirection(Rec))
	{
		Start = AV::DVec3{Rec.X, Rec.Y, Rec.Z}.Normalized();
	}
	const double MeanR = Surface->GetMeanRadius();
	// The finest ground knows the animal trails, and finding those takes tens of milliseconds for each new place: a look at
	// the coarser ground (LOD 3, no trails) sorts out nearly every place first. bNear: the material is there, but second.
	auto Glance = [&](const AV::DVec3& Dir, bool& bNear) -> bool
	{
		constexpr int32 Lod = 3;
		const FAVSurfacePoint P = Surface->QuerySurface(FVector3d(Dir.X, Dir.Y, Dir.Z), Lod);
		if (P.bUnderwater || P.SlopeDegrees > 22.0)
		{
			return false;
		}
		for (const double Below : {0.25, 2.0, 6.0})
		{
			const AV::DVec3 Q = Dir * (MeanR + P.Height - Below);
			const FAVVoxelSample S = Density->Sample(Q.X, Q.Y, Q.Z, Lod);
			if (S.Material != AV::Mat::None)
			{
				bNear = S.SecondaryMaterial == Wanted || S.SecondaryMaterial == Alias;
				return S.Material == Wanted || S.Material == Alias;
			}
		}
		return false;
	};
	auto Probe = [&](const AV::DVec3& Dir) -> bool
	{
		const FAVSurfacePoint P = Surface->QuerySurface(FVector3d(Dir.X, Dir.Y, Dir.Z), 0);
		if (P.bUnderwater || (bSteep ? (P.SlopeDegrees < 28.0 || P.SlopeDegrees > 62.0) : P.SlopeDegrees > 18.0))
		{
			return false;
		}
		// The analytic height and the SDF surface can differ by dune and rock detail: try just
		// under the analytic surface, then deeper. The first solid one is what lies on top: sandstone under
		// a metre of clay is not sandstone ground.
		for (const double Below : {0.05, 0.25, 1.0, 2.0})
		{
			const AV::DVec3 Q = Dir * (MeanR + P.Height - Below);
			const uint8 M = Density->Sample(Q.X, Q.Y, Q.Z, 0).Material;
			if (M != AV::Mat::None)
			{
				if (M != Wanted && M != Alias)
				{
					return false;
				}
				// Dry all around as well: a sand bank or a reed bed ends in the water a few steps on.
				const AV::DVec3 T1 = AV::Cross(std::fabs(Dir.Z) < 0.9 ? AV::DVec3{0, 0, 1} : AV::DVec3{1, 0, 0}, Dir).Normalized();
				const AV::DVec3 T2 = AV::Cross(Dir, T1);
				for (const double Away : {15.0, 40.0, 80.0})
				{
					for (int32 K = 0; K < 8; ++K)
					{
						const double B = 0.25 * PI * K;
						const AV::DVec3 D = (Dir * MeanR + (T1 * FMath::Cos(B) + T2 * FMath::Sin(B)) * Away).Normalized();
						if (Surface->QuerySurface(FVector3d(D.X, D.Y, D.Z), 0).bUnderwater)
						{
							return false;
						}
					}
				}
				return true;
			}
		}
		return false;
	};
	// Rings of growing angular radius around Start (100 m first, then x1.5 to the antipode).
	AV::DVec3 E1 = AV::Cross(std::fabs(Start.Z) < 0.9 ? AV::DVec3{0, 0, 1} : AV::DVec3{1, 0, 0}, Start).Normalized();
	const AV::DVec3 E2 = AV::Cross(Start, E1);
	AV::DVec3 Found;
	bool bFound = Probe(Start);
	if (bFound)
	{
		Found = Start;
	}
	int32 Probes = 1;
	// About 8,600 places: cliffs and mud are small and rare (DuneWorld: 3 sandstone slopes in that many).
	const double Growth = 1.12;
	const double Step = 0.05;
	for (double Arc = 100.0; !bFound && Arc / MeanR < PI; Arc *= Growth)
	{
		const double Theta = Arc / MeanR;
		const int32 N = FMath::Clamp(int32(2.0 * PI * FMath::Sin(Theta) * MeanR / FMath::Max(Arc * Step, 50.0)), 12, 1440);
		for (int32 I = 0; I < N && !bFound; ++I)
		{
			const double A = 2.0 * PI * (I + 0.5 * (int32(Arc) & 1)) / N;
			const AV::DVec3 Dir = (Start * FMath::Cos(Theta) + (E1 * FMath::Cos(A) + E2 * FMath::Sin(A)) * FMath::Sin(Theta)).Normalized();
			++Probes;
			bool bNear = false;
			if (bSteep ? Probe(Dir) : Glance(Dir, bNear) && Probe(Dir))
			{
				bFound = true;
				Found = Dir;
			}
			// Mud lies in hollows a few metres wide between the grass: where it is mixed in, look round.
			const AV::DVec3 T1 = AV::Cross(std::fabs(Dir.Z) < 0.9 ? AV::DVec3{0, 0, 1} : AV::DVec3{1, 0, 0}, Dir).Normalized();
			const AV::DVec3 T2 = AV::Cross(Dir, T1);
			for (int32 K = 1; bNear && !bFound && K <= 64; ++K)
			{
				const double B = 2.39996323 * K;
				const double Away = 25.0 * FMath::Sqrt(double(K)); // to 200 m
				const AV::DVec3 D = (Dir * MeanR + (T1 * FMath::Cos(B) + T2 * FMath::Sin(B)) * Away).Normalized();
				bool bAgain = false;
				++Probes;
				if (Glance(D, bAgain) && Probe(D))
				{
					bFound = true;
					Found = D;
				}
			}
		}
	}
	if (!bFound)
	{
		UE_LOG(LogAVPlayer, Warning, TEXT("AV.Player.GotoGround: no %s, dry %s on %s (%d probes)."), bSteep ? TEXT("sloping") : TEXT("flat"), *MaterialName, *BodyId.ToString(), Probes);
		return false;
	}
	double Air = 0.0;
	if (!FindOuterSurface(*Density, Found, Air))
	{
		Air = MeanR + Surface->QuerySurface(FVector3d(Found.X, Found.Y, Found.Z), 0).Height;
	}
	const double TargetR = Air + GetCapsuleComponent()->GetScaledCapsuleHalfHeight() * 0.01 + 0.5;
	if (!Frames->TeleportFocus(BodyId, Found * TargetR))
	{
		UE_LOG(LogAVPlayer, Warning, TEXT("AV.Player.GotoGround: this player is not the frame focus."));
		return false;
	}
	bSpawnRelocated = true;
	const double Km = FMath::Acos(FMath::Clamp(AV::Dot(Start, Found), -1.0, 1.0)) * MeanR * 0.001;
	UE_LOG(LogAVPlayer, Log, TEXT("AV.Player.GotoGround: on %s %s, %.1f km from the start (%d probes)."), *MaterialName, *BodyId.ToString(), Km, Probes);
	return true;
}

bool AAVPlayerCharacter::GotoDirection(const AV::DVec3& Dir)
{
	UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	if (!Frames || !Registry)
	{
		return false;
	}
	const FName BodyId = Frames->GetActiveFrameId();
	const IAVDensitySource* Density = Cast<IAVDensitySource>(Registry->GetRaw(UAVDensitySource::StaticClass(), BodyId));
	const IAVPlanetSurface* Surface = Cast<IAVPlanetSurface>(Registry->GetRaw(UAVPlanetSurface::StaticClass(), BodyId));
	if (!Density || !Surface)
	{
		return false;
	}
	const AV::DVec3 Up = Dir.Normalized();
	double Air = 0.0;
	if (!FindOuterSurface(*Density, Up, Air))
	{
		Air = Surface->GetMeanRadius() + Surface->QuerySurface(FVector3d(Up.X, Up.Y, Up.Z), 0).Height;
	}
	// Over water: to its surface, not to the bed (4 km down at Aster's south pole). Ice carries on its own.
	if (const FAVSurfacePoint At = Surface->QuerySurface(FVector3d(Up.X, Up.Y, Up.Z), 0); At.bUnderwater)
	{
		Air = FMath::Max(Air, Surface->GetMeanRadius() + At.WaterSurfaceHeight);
	}
	if (!Frames->TeleportFocus(BodyId, Up * (Air + GetCapsuleComponent()->GetScaledCapsuleHalfHeight() * 0.01 + 0.5)))
	{
		UE_LOG(LogAVPlayer, Warning, TEXT("AV.Player.GotoMap: this player is not the frame focus (in a craft? get out first)."));
		return false;
	}
	bSpawnRelocated = true;
	return true;
}

static FAutoConsoleCommandWithWorldAndArgs GAVPlayerGotoMapCmd(
	TEXT("AV.Player.GotoMap"),
	TEXT("AV.Player.GotoMap <Latitude> <Longitude> — debug travel: the place of the current planet at these degrees (north and east positive), as on its map."),
	FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
	{
		APlayerController* PC = World ? World->GetFirstPlayerController() : nullptr;
		AAVPlayerCharacter* Player = PC ? Cast<AAVPlayerCharacter>(PC->GetPawn()) : nullptr;
		if (!Player || Args.Num() < 2)
		{
			return;
		}
		// The game's north is the -Z pole (Pure/AVGeographic.h).
		const double Lat = FMath::DegreesToRadians(FCString::Atod(*Args[0])), Lon = FMath::DegreesToRadians(FCString::Atod(*Args[1]));
		const bool bOk = Player->GotoDirection(AV::DVec3{FMath::Cos(Lat) * FMath::Cos(Lon), FMath::Cos(Lat) * FMath::Sin(Lon), -FMath::Sin(Lat)});
		UE_LOG(LogAVPlayer, Display, TEXT("GotoMap %s %s: %s"), *Args[0], *Args[1], bOk ? TEXT("there") : TEXT("no ground found"));
	}));

static FAutoConsoleCommandWithWorldAndArgs GAVPlayerGotoGroundCmd(
	TEXT("AV.Player.GotoGround"),
	TEXT("AV.Player.GotoGround <Material> [BodyId|-] [slope] — debug travel: nearest flat, dry ground of that terrain material (Snow, Sand, RedSand, Grass, Regolith, Ash, Mud, ...); with slope, the nearest 28-60 degree slope of it (Rock, Gravel, ...)."),
	FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
	{
		if (!World || Args.Num() == 0)
		{
			return;
		}
		APlayerController* PC = World->GetFirstPlayerController();
		if (AAVPlayerCharacter* Player = PC ? Cast<AAVPlayerCharacter>(PC->GetPawn()) : nullptr)
		{
			Player->GotoGround(Args[0], Args.Num() > 1 && Args[1] != TEXT("-") ? FName(*Args[1]) : NAME_None, Args.Num() > 2 && Args[2] == TEXT("slope"));
		}
	}));

static FAutoConsoleCommandWithWorldAndArgs GAVPlayerGotoBodyCmd(
	TEXT("AV.Player.GotoBody"),
	TEXT("AV.Player.GotoBody <BodyId> — debug travel: stand on another body's surface (its recommended start), at rest."),
	FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
	{
		if (!World || Args.Num() == 0)
		{
			return;
		}
		APlayerController* PC = World->GetFirstPlayerController();
		if (AAVPlayerCharacter* Player = PC ? Cast<AAVPlayerCharacter>(PC->GetPawn()) : nullptr)
		{
			Player->GotoBody(FName(*Args[0]));
		}
	}));

void AAVPlayerCharacter::CollectOverlay(TArray<FString>& Lines) const
{
	if (bAwaitingGround)
	{
		Lines.Add(FString::Printf(TEXT("Player  waiting for terrain collision  %.1f s"), AwaitGroundElapsed));
	}
	if (!Controller || !Controller->IsLocalPlayerController())
	{
		return;
	}
	const FVector Up = AV::ToFVector(Basis.Up());
	const FVector V = GetVelocity();
	const double Horizontal = (V - Up * (V | Up)).Size() * 0.01;
	const double Vertical = (V | Up) * 0.01;
	Lines.Add(FString::Printf(TEXT("Player  %s  h %.1f m/s  v %+.1f m/s  g %.2f m/s2  pitch %+.0f%s"),
		*StaticEnum<EAVPlayerMoveState>()->GetNameStringByValue(static_cast<int64>(MoveState)),
		Horizontal, Vertical, GravityMovement ? GravityMovement->GetGravityMagnitudeMs2() : 0.0f,
		GetViewPitchDegrees(), GravityMovement && GravityMovement->IsSprinting() ? TEXT("  sprint") : TEXT("")));

	const FAVSuitReadout& S = Suit->GetReadout();
	Lines.Add(FString::Printf(TEXT("Suit    %.2f g  %.1f kPa  %.1f C  O2 %.0f%% (%.0f s)  %s%s%s"),
		S.GravityG, S.PressureKPa, S.TemperatureC, S.O2Fraction * 100.0f, S.O2SecondsRemaining,
		S.bHelmetSealed ? TEXT("helmet sealed") : TEXT("helmet open"),
		S.bO2Warning ? TEXT("  O2 LOW") : TEXT(""), S.bTemperatureWarning ? TEXT("  TEMP") : TEXT("")));

	const FAVWaterSample W = GravityMovement ? GetHelmetWater() : FAVWaterSample();
	if (W.bHasWater && W.Depth > -5.0)
	{
		const AV::Water::SwimForces& F = GravityMovement->GetSwimForces();
		const double Lens = CameraRig ? W.Depth - CameraRig->GetLensShiftM() : W.Depth;
		Lines.Add(FString::Printf(TEXT("Water   %s  eye %+.2f m (lens %+.2f)  column %.1f m  chop %.2f  %s  in water %.0f%%  buoyancy %.2f g  %.0f kPa"),
			W.Kind == EAVWaterKind::Lake ? TEXT("lake") : TEXT("ocean"), W.Depth, Lens, W.ColumnDepth, W.Chop,
			MoveState == EAVPlayerMoveState::Swimming ? (GravityMovement->IsSwimSprinting() ? TEXT("swim (jets)") : TEXT("swim")) : TEXT("wading"),
			F.SubmergedFraction * 100.0, F.BuoyancyAccel / FMath::Max(GravityMovement->GetGravityMagnitudeMs2(), 0.01f), F.AbsolutePressure / 1000.0));
	}
	if (S.bSubmerged)
	{
		Lines.Add(FString::Printf(TEXT("Depth   %.1f m of %.0f m rated%s"), S.DepthM, S.MaxDepthM, S.bDepthWarning ? TEXT("  DEPTH WARNING") : TEXT("")));
	}

	if (const UObject* Focused = Interaction->GetFocused())
	{
		Lines.Add(FString::Printf(TEXT("Use     %s  [%s]%s"), *Interaction->GetPrompt().ToString(), *Focused->GetName(),
			Interaction->GetHoldProgress() > 0.0f ? *FString::Printf(TEXT("  hold %.0f%%"), Interaction->GetHoldProgress() * 100.0f) : TEXT("")));
	}
}

const FAVWaterSample& AAVPlayerCharacter::GetHelmetWater() const
{
	if (CameraRig && CameraRig->GetHeadWater().bHasWater)
	{
		return CameraRig->GetHeadWater();
	}
	static const FAVWaterSample None;
	return GravityMovement ? GravityMovement->GetWaterAtEye() : None;
}
