// Copyright AetherVoxel. All rights reserved.

#include "AVLadderComponent.h"
#include "AVPlayerCharacter.h"

UAVLadderComponent::UAVLadderComponent()
{
	InitBoxExtent(FVector(10.0, 40.0, 200.0));
	// Visible to the interaction trace only; the character walks through the volume.
	SetCollisionEnabled(ECollisionEnabled::QueryOnly);
	SetCollisionResponseToAllChannels(ECR_Ignore);
	SetCollisionResponseToChannel(ECC_Visibility, ECR_Block);
	SetGenerateOverlapEvents(false);
}

void UAVLadderComponent::GetClimbRail(float CapsuleRadius, float CapsuleHalfHeight, FVector& OutBottom, FVector& OutTop, FVector& OutOutward) const
{
	const FTransform& X = GetComponentTransform();
	const FVector Extent = GetScaledBoxExtent();
	const FVector Up = X.GetUnitAxis(EAxis::Z);
	OutOutward = X.GetUnitAxis(EAxis::X);
	const FVector Face = X.GetLocation() + OutOutward * (Extent.X + CapsuleRadius + 2.0);
	// Feet at the ladder's foot at the bottom; feet at its top edge at the top.
	OutBottom = Face - Up * (Extent.Z - CapsuleHalfHeight);
	OutTop = Face + Up * (Extent.Z + CapsuleHalfHeight);
}

bool UAVLadderComponent::CanInteract_Implementation(AActor* Interactor) const
{
	const AAVPlayerCharacter* Character = Cast<AAVPlayerCharacter>(Interactor);
	return Character && !Character->IsSeated();
}

void UAVLadderComponent::Interact_Implementation(AActor* Interactor, EAVInteractionPhase Phase)
{
	AAVPlayerCharacter* Character = Cast<AAVPlayerCharacter>(Interactor);
	if (!Character || Phase != EAVInteractionPhase::Pressed)
	{
		return;
	}
	if (Character->GetMoveState() == EAVPlayerMoveState::Ladder)
	{
		Character->StopClimbing(false);
	}
	else
	{
		Character->StartClimbing(this);
	}
}
