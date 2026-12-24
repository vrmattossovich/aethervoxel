// Copyright AetherVoxel. All rights reserved.

#include "AVPlayerCameraRig.h"
#include "AVPlayerCharacter.h"
#include "AVPlayerTuning.h"
#include "AVPlayerStats.h"
#include "AVGravityMovementComponent.h"
#include "AVCoreConversions.h"
#include "Camera/CameraComponent.h"
#include "Contracts/AVWaterQuery.h"
#include "Services/AVServiceRegistry.h"
#include "HAL/IConsoleManager.h"

static TAutoConsoleVariable<int32> CVarMeniscusHysteresis(TEXT("AV.Player.MeniscusHysteresis"), 1,
	TEXT("Camera side at the waterline: 1 = with hysteresis (a floating swimmer's view stays above the water as waves pass); 0 = nearest side every frame (flips with each wave)."));

UAVPlayerCameraRig::UAVPlayerCameraRig()
{
	PrimaryComponentTick.bCanEverTick = true;
	PrimaryComponentTick.TickGroup = TG_PostPhysics;
}

void UAVPlayerCameraRig::BeginPlay()
{
	Super::BeginPlay();
	Snap();
}

void UAVPlayerCameraRig::Snap()
{
	bNeedsSnap = true;
	Meniscus = AV::Water::MeniscusState();
}

void UAVPlayerCameraRig::AddLandingImpulse(float ImpactSpeed)
{
	const AAVPlayerCharacter* Character = Cast<AAVPlayerCharacter>(GetOwner());
	if (!Character)
	{
		return;
	}
	const UAVPlayerTuning& T = Character->GetTuning();
	HeadSpring.AddImpulse(-FMath::Max(ImpactSpeed, 0.0f) * T.LandingDipPerImpactSpeed * T.HeadSpringFrequency);
}

void UAVPlayerCameraRig::TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction)
{
	Super::TickComponent(DeltaTime, TickType, ThisTickFunction);
	AV_SCOPE_CYCLE(STAT_AV_PlayerCamera, AetherVoxel_PlayerCamera);

	const AAVPlayerCharacter* Character = Cast<AAVPlayerCharacter>(GetOwner());
	if (!Character || DeltaTime <= 0.0f)
	{
		return;
	}
	const UAVPlayerTuning& T = Character->GetTuning();
	const double Dt = DeltaTime;

	const FQuat Body = Character->GetActorQuat();
	const AV::DVec3 BodyUp = AV::ToDVec(Body.GetAxisZ());
	const FVector Velocity = Character->GetVelocity();

	if (bNeedsSnap)
	{
		SmoothedUp = BodyUp;
		HeadSpring = {};
		LeanSpring = {};
		SinkSpring = {};
		SinkSpring.Value = GroundSink;
		FovSpring.Value = 0.0;
		FovSpring.Velocity = 0.0;
		PreviousVelocity = Velocity;
		BobWeight = 0.0;
		bNeedsSnap = false;
	}

	// 1. Up smoothing.
	SmoothedUp = AV::Player::RotateTowards(SmoothedUp, BodyUp, FMath::DegreesToRadians(T.CameraUpFollowRate) * Dt);
	const FQuat UpCorrection = AV::ToFQuat(AV::Player::MinimalRotation(BodyUp, SmoothedUp));

	// 2. Head bob, phase driven by planar distance travelled on the ground.
	const FVector Up = Body.GetAxisZ();
	const FVector Planar = Velocity - Up * (Velocity | Up);
	const double Speed = Planar.Size();
	const bool bGrounded = Character->GetMoveState() == EAVPlayerMoveState::Grounded;
	const double TargetWeight = bGrounded ? FMath::Clamp(Speed / FMath::Max(T.RunSpeed, 1.0f), 0.0, 1.0) : 0.0;
	BobWeight += (TargetWeight - BobWeight) * FMath::Min(1.0, Dt * 8.0);
	if (bGrounded)
	{
		BobPhase = FMath::Fmod(BobPhase + Speed * Dt / FMath::Max(T.HeadBobStrideLength, 1.0f) * AV::TwoPi, AV::TwoPi);
	}
	const double BobVertical = T.HeadBobAmplitude * BobWeight * FMath::Sin(2.0 * BobPhase);
	const double BobLateral = 0.5 * T.HeadBobAmplitude * BobWeight * FMath::Sin(BobPhase);

	HeadSpring.Step(BobVertical, T.HeadSpringFrequency, T.HeadSpringDamping, Dt);
	HeadSpring.Value = FMath::Clamp(HeadSpring.Value, -static_cast<double>(T.MaxLandingDip), static_cast<double>(T.MaxLandingDip));

	// Soft ground: the body stands lower than the untouched surface (about a quarter second to settle).
	SinkSpring.Step(static_cast<double>(GroundSink), 9.0, Dt);

	// 3. Strafe lean from lateral acceleration.
	const FVector Accel = (Velocity - PreviousVelocity) / Dt;
	PreviousVelocity = Velocity;
	const double Lateral = Accel | Body.GetAxisY();
	const double LeanTarget = bGrounded ? -FMath::Clamp(Lateral / FMath::Max(T.MaxAcceleration, 1.0f), -1.0, 1.0) * T.StrafeLeanDegrees : 0.0;
	LeanSpring.Step(LeanTarget, 10.0, Dt);

	// 4. Compose: smoothed-up correction * view (body + pitch) * lean roll.
	const FQuat Lean(FVector::ForwardVector, FMath::DegreesToRadians(LeanSpring.Value));
	const FQuat View = Character->GetViewQuat();
	SetWorldRotation(UpCorrection * View * Lean);
	SetRelativeLocation(FVector(0.0, BobLateral, T.EyeHeight + HeadSpring.Value - SinkSpring.Value));

	// 4b. Keep the lens out of the water surface. The surface is one-sided (seen from above) and
	// the underwater view decides per pixel which side it is on; with the lens a few centimetres
	// from the wavy surface the near clip plane cuts it and a crest overhead hides it, so the sea
	// seems to vanish. Within the meniscus band (15 cm) the lens moves to one side, chosen with
	// hysteresis (AV::Water::MeniscusLensShift): a floating head rides the waterline, and the
	// nearest-side rule flipped the view above and below the water with every passing wave.
	// AV.Player.MeniscusHysteresis 0 = that old rule.
	HeadWater = FAVWaterSample();
	LensShiftM = 0.0;
	if (const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this))
	{
		if (const IAVWaterQuery* Water = Registry->Get<IAVWaterQuery>())
		{
			const FAVWaterSample W = Water->QueryWater(GetComponentLocation());
			HeadWater = W;
			if (W.bHasWater && W.Depth > -1.0 && W.Depth < 2.0)
			{
				const bool bWasInit = Meniscus.bInit;
				const bool bWasUnder = Meniscus.bUnder;
				const double Shift = AV::Water::MeniscusLensShift(Meniscus, W.Depth, Dt, AV::Water::MeniscusParams(), CVarMeniscusHysteresis.GetValueOnGameThread() != 0);
				if (bWasInit && Meniscus.bUnder != bWasUnder)
				{
					++LensSideFlips;
				}
				if (Shift != 0.0)
				{
					SetWorldLocation(GetComponentLocation() + W.Up * (Shift * 100.0));
					LensShiftM = Shift;
				}
			}
			else
			{
				Meniscus = AV::Water::MeniscusState(); // away from the surface: re-pick the side on return
			}
		}
	}

	// 5. Speed FOV.
	if (Camera)
	{
		const double Boost = UAVPlayerTuning::EvalCurve(T.FieldOfViewBoostBySpeed, static_cast<float>(Speed / FMath::Max(T.RunSpeed, 1.0f)), 0.0f);
		FovSpring.Step(Boost, 6.0, Dt);
		Camera->SetFieldOfView(static_cast<float>(T.BaseFieldOfView + FovSpring.Value));
	}
}
