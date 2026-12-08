// Copyright AetherVoxel. All rights reserved.

#include "AVCockpitKeyComponent.h"
#include "AVUISubsystem.h"
#include "Contracts/AVCockpitDisplays.h"

#define LOCTEXT_NAMESPACE "AVUI"

UAVCockpitKeyComponent::UAVCockpitKeyComponent()
{
	PrimaryComponentTick.bCanEverTick = true;
	PrimaryComponentTick.bStartWithTickEnabled = false;
	SetCollisionEnabled(ECollisionEnabled::QueryOnly);
	SetCollisionResponseToAllChannels(ECR_Ignore);
	SetCollisionResponseToChannel(ECC_Visibility, ECR_Block);
	SetGenerateOverlapEvents(false);
	SetCanEverAffectNavigation(false);
	CastShadow = false;
}

FText UAVCockpitKeyComponent::Describe(EAVCockpitKey InKey)
{
	switch (InKey)
	{
	case EAVCockpitKey::MfdOrbit: return LOCTEXT("KeyOrbit", "MFD: orbit page");
	case EAVCockpitKey::MfdNav: return LOCTEXT("KeyNav", "MFD: navigation page");
	case EAVCockpitKey::MfdSystems: return LOCTEXT("KeySys", "MFD: systems page");
	case EAVCockpitKey::RadioPower: return LOCTEXT("KeyPower", "Radio power");
	case EAVCockpitKey::RadioTune: return LOCTEXT("KeyTune", "Radio: next channel");
	case EAVCockpitKey::RadioPrev: return LOCTEXT("KeyPrev", "Radio: previous channel");
	case EAVCockpitKey::RadioNext: return LOCTEXT("KeyNext", "Radio: next channel");
	case EAVCockpitKey::RadioVolumeDown: return LOCTEXT("KeyVolDown", "Radio volume down");
	case EAVCockpitKey::RadioVolumeUp: return LOCTEXT("KeyVolUp", "Radio volume up");
	default: return FText::GetEmpty();
	}
}

bool UAVCockpitKeyComponent::CanInteract_Implementation(AActor* Interactor) const
{
	const IAVCockpitDisplayHost* H = Cast<IAVCockpitDisplayHost>(Host.Get());
	return H && H->IsCockpitOccupied() && Owner.IsValid();
}

FText UAVCockpitKeyComponent::GetInteractionPrompt_Implementation(AActor* Interactor) const
{
	return Describe(Key);
}

void UAVCockpitKeyComponent::Interact_Implementation(AActor* Interactor, EAVInteractionPhase Phase)
{
	if (Phase != EAVInteractionPhase::Pressed)
	{
		return;
	}
	if (UAVUISubsystem* S = Owner.Get())
	{
		S->PressCockpitKey(Key);
	}
	PressAge = 0.0f;
	SetComponentTickEnabled(true);
}

void UAVCockpitKeyComponent::CaptureRest()
{
	RestLocation = GetRelativeLocation();
}

void UAVCockpitKeyComponent::TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction)
{
	Super::TickComponent(DeltaTime, TickType, ThisTickFunction);
	PressAge += DeltaTime;
	// 2.5 mm travel into the bezel, 60 ms in, 120 ms back.
	const float In = FMath::Clamp(PressAge / 0.06f, 0.0f, 1.0f);
	const float Out = FMath::Clamp((PressAge - 0.06f) / 0.12f, 0.0f, 1.0f);
	const float Travel = 0.25f * (In - Out);
	SetRelativeLocation(RestLocation + PressAxis * Travel);
	if (PressAge > 0.2f)
	{
		SetRelativeLocation(RestLocation);
		SetComponentTickEnabled(false);
	}
}

#undef LOCTEXT_NAMESPACE
