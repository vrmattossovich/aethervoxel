// Copyright AetherVoxel. All rights reserved.

#include "AVCockpitControlComponent.h"
#include "AVAircraft.h"
#include "AVSaucer.h"
#include "AVRocket.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Render/AVCockpitPartLibrary.h"

#define LOCTEXT_NAMESPACE "AVFlight"

UAVCockpitControlComponent::UAVCockpitControlComponent()
{
	SetCollisionEnabled(ECollisionEnabled::QueryOnly);
	SetCollisionResponseToAllChannels(ECR_Ignore);
	SetCollisionResponseToChannel(ECC_Visibility, ECR_Block);
	SetGenerateOverlapEvents(false);
	CastShadow = false;
}

void UAVCockpitControlComponent::AddKnob(AActor& Owner, UStaticMesh* Mesh, const FVector& Scale)
{
	Knob = Owner.CreateDefaultSubobject<UStaticMeshComponent>(*(GetName() + TEXT("Knob")));
	Knob->SetupAttachment(this);
	Knob->SetMobility(EComponentMobility::Movable);
	Knob->SetStaticMesh(Mesh);
	Knob->SetUsingAbsoluteScale(true); // the control is scaled to its aiming size
	Knob->SetRelativeScale3D(Scale);
	Knob->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	Knob->SetCanEverAffectNavigation(false);
	Knob->SetCastShadow(false);
}

void UAVCockpitControlComponent::DressKnob()
{
	UStaticMeshComponent& Seen = Knob ? *Knob : *this;
	UAVCockpitPartLibrary::Dress(Seen, Seen.GetRelativeScale3D() * 100.0, false, FLinearColor(0.6f, 0.08f, 0.05f));
}

AAVAircraft* UAVCockpitControlComponent::GetAircraft() const
{
	return Cast<AAVAircraft>(GetOwner());
}

AAVSaucer* UAVCockpitControlComponent::GetSaucer() const
{
	return Cast<AAVSaucer>(GetOwner());
}

AAVRocket* UAVCockpitControlComponent::GetRocket() const
{
	return Cast<AAVRocket>(GetOwner());
}

FText UAVCockpitControlComponent::DescribeControl(EAVCockpitControl InControl)
{
	switch (InControl)
	{
	case EAVCockpitControl::GearLever: return LOCTEXT("Gear", "Landing gear");
	case EAVCockpitControl::FlapLever: return LOCTEXT("Flaps", "Flaps");
	case EAVCockpitControl::EngineMaster: return LOCTEXT("Engine", "Engine master");
	case EAVCockpitControl::AssistMode: return LOCTEXT("Assist", "Flight assist mode");
	case EAVCockpitControl::ParkingBrake: return LOCTEXT("Park", "Parking brake");
	case EAVCockpitControl::Canopy: return LOCTEXT("Canopy", "Canopy");
	case EAVCockpitControl::LandingLight: return LOCTEXT("Light", "Landing light");
	case EAVCockpitControl::Shield: return LOCTEXT("Shield", "Pressure shield");
	case EAVCockpitControl::Rcs: return LOCTEXT("Rcs", "Reaction control");
	case EAVCockpitControl::Stage: return LOCTEXT("Stage", "Stage separation (press twice)");
	default: return FText::GetEmpty();
	}
}

bool UAVCockpitControlComponent::CanInteract_Implementation(AActor* Interactor) const
{
	if (const AAVAircraft* Aircraft = GetAircraft())
	{
		return Aircraft->IsCockpitControlUsable(Interactor);
	}
	if (const AAVSaucer* Saucer = GetSaucer())
	{
		return Saucer->IsCockpitControlUsable(Interactor);
	}
	const AAVRocket* Rocket = GetRocket();
	return Rocket && Rocket->IsCockpitControlUsable(Interactor);
}

FText UAVCockpitControlComponent::GetInteractionPrompt_Implementation(AActor* Interactor) const
{
	return DescribeControl(Control);
}

void UAVCockpitControlComponent::Interact_Implementation(AActor* Interactor, EAVInteractionPhase Phase)
{
	if (Phase != EAVInteractionPhase::Pressed)
	{
		return;
	}
	if (AAVAircraft* Aircraft = GetAircraft())
	{
		Aircraft->OperateCockpitControl(Control);
	}
	else if (AAVSaucer* Saucer = GetSaucer())
	{
		Saucer->OperateCockpitControl(Control);
	}
	else if (AAVRocket* Rocket = GetRocket())
	{
		Rocket->OperateCockpitControl(Control);
	}
}

void UAVCockpitControlComponent::SetVisualState(bool bActive, float Travel01)
{
	if (!bRestCaptured)
	{
		RestLocation = GetRelativeLocation();
		bRestCaptured = true;
	}
	// Levers and switches move 3 cm along the panel's up axis between their two ends.
	SetRelativeLocation(RestLocation + FVector(0.0, 0.0, (FMath::Clamp(Travel01, 0.0f, 1.0f) - 0.5f) * 3.0f));
	if (UMaterialInstanceDynamic* MID = Cast<UMaterialInstanceDynamic>(Knob ? Knob->GetMaterial(0) : GetMaterial(0)))
	{
		MID->SetVectorParameterValue(TEXT("Color"), bActive ? FLinearColor(0.1f, 0.9f, 0.2f) : FLinearColor(0.6f, 0.08f, 0.05f));
	}
}

#undef LOCTEXT_NAMESPACE
