// Copyright AetherVoxel. All rights reserved.

#include "AVInteractionComponent.h"
#include "AVPlayerModule.h"
#include "AVPlayerStats.h"
#include "Contracts/AVInteractable.h"
#include "Events/AVCoreEvents.h"
#include "Events/AVEventBus.h"
#include "Camera/CameraComponent.h"
#include "Components/PrimitiveComponent.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"

UAVInteractionComponent::UAVInteractionComponent()
{
	PrimaryComponentTick.bCanEverTick = true;
	PrimaryComponentTick.TickGroup = TG_PostPhysics; // after the camera rig moved the view
}

void UAVInteractionComponent::BeginPlay()
{
	Super::BeginPlay();
	Camera = GetOwner() ? GetOwner()->FindComponentByClass<UCameraComponent>() : nullptr;
}

static bool CanUse(UObject* Obj, AActor* Interactor)
{
	return Obj && Obj->Implements<UAVInteractable>() && IAVInteractable::Execute_CanInteract(Obj, Interactor);
}

UObject* UAVInteractionComponent::FindInteractable() const
{
	AActor* Owner = GetOwner();
	if (!Owner || !Camera || !bTraceEnabled)
	{
		return nullptr;
	}
	const FVector Start = Camera->GetComponentLocation();
	const FVector End = Start + Camera->GetForwardVector() * Range;
	FCollisionQueryParams Params(SCENE_QUERY_STAT(AVInteract), /*bTraceComplex*/ false, Owner);
	FHitResult Hit;
	if (!GetWorld()->SweepSingleByChannel(Hit, Start, End, FQuat::Identity, TraceChannel, FCollisionShape::MakeSphere(Radius), Params))
	{
		return nullptr;
	}
	if (UPrimitiveComponent* Comp = Hit.GetComponent(); CanUse(Comp, Owner))
	{
		return Comp;
	}
	if (AActor* HitActor = Hit.GetActor(); CanUse(HitActor, Owner))
	{
		return HitActor;
	}
	return nullptr;
}

void UAVInteractionComponent::TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction)
{
	Super::TickComponent(DeltaTime, TickType, ThisTickFunction);
	AV_SCOPE_CYCLE(STAT_AV_PlayerInteraction, AetherVoxel_PlayerInteraction);

	SetFocus(FindInteractable());

	// Hold in progress.
	UObject* Target = Active.Get();
	if (Active.IsValid() && !bHoldCompleted && HoldDuration > 0.0f)
	{
		if (Target != Focused.Get())
		{
			CancelActive();
			PublishPrompt();
			return;
		}
		HoldElapsed += DeltaTime;
		HoldProgress = FMath::Clamp(HoldElapsed / HoldDuration, 0.0f, 1.0f);
		if (HoldElapsed >= HoldDuration)
		{
			bHoldCompleted = true;
			Send(Target, EAVInteractionPhase::Held);
		}
	}
	PublishPrompt();
}

void UAVInteractionComponent::PublishPrompt()
{
	// The HUD (AVUI) draws the prompt; publish only on change (hold progress in 2% steps).
	const float Hold = FMath::RoundToFloat(HoldProgress * 50.0f) / 50.0f;
	if (Prompt.EqualTo(LastPublishedPrompt) && Hold == LastPublishedHold)
	{
		return;
	}
	UObject* F = Focused.Get();
	const bool bHold = F && F->Implements<UAVInteractable>() && IAVInteractable::Execute_GetHoldDuration(F) > 0.0f;
	LastPublishedPrompt = Prompt;
	LastPublishedHold = Hold;
	if (UAVEventBus* Bus = UAVEventBus::Get(this))
	{
		FAVInteractionPromptEvent E;
		E.Prompt = Prompt;
		E.KeyHint = NSLOCTEXT("AVPlayer", "InteractHint", "E");
		E.HoldProgress01 = Hold;
		E.bRequiresHold = bHold;
		E.Source = TEXT("OnFoot");
		Bus->Publish(E);
	}
}

void UAVInteractionComponent::SetFocus(UObject* NewFocus)
{
	if (NewFocus == Focused.Get())
	{
		return;
	}
	Focused = NewFocus;
	Prompt = NewFocus ? IAVInteractable::Execute_GetInteractionPrompt(NewFocus, GetOwner()) : FText::GetEmpty();
	OnFocusChanged.Broadcast(NewFocus, Prompt);
}

void UAVInteractionComponent::Send(UObject* Target, EAVInteractionPhase Phase)
{
	if (Target && Target->Implements<UAVInteractable>())
	{
		IAVInteractable::Execute_Interact(Target, GetOwner(), Phase);
	}
}

void UAVInteractionComponent::PressInteract()
{
	if (Active.IsValid())
	{
		UE_LOG(LogAVPlayer, Log, TEXT("AVPlayer: use pressed while %s is still being used."), *GetNameSafe(Active.Get()));
		return;
	}
	SetFocus(FindInteractable()); // where the view points now, not where it did last frame
	UObject* Target = Focused.Get();
	UE_LOG(LogAVPlayer, Log, TEXT("AVPlayer: use pressed on %s."), Target ? *GetNameSafe(Target) : TEXT("nothing in reach"));
	if (!Target)
	{
		return;
	}
	Active = Target;
	HoldDuration = FMath::Max(0.0f, IAVInteractable::Execute_GetHoldDuration(Target));
	HoldElapsed = 0.0f;
	HoldProgress = 0.0f;
	bHoldCompleted = HoldDuration <= 0.0f;
	Send(Target, EAVInteractionPhase::Pressed);
}

void UAVInteractionComponent::ReleaseInteract()
{
	UObject* Target = Active.Get();
	if (!Target)
	{
		Active.Reset();
		return;
	}
	if (bHoldCompleted)
	{
		Send(Target, EAVInteractionPhase::Released);
		Active.Reset();
		HoldProgress = 0.0f;
	}
	else
	{
		CancelActive();
	}
}

void UAVInteractionComponent::CancelActive()
{
	if (UObject* Target = Active.Get())
	{
		Send(Target, EAVInteractionPhase::Cancelled);
	}
	Active.Reset();
	HoldProgress = 0.0f;
	HoldElapsed = 0.0f;
	bHoldCompleted = false;
}

void UAVInteractionComponent::ResetState()
{
	Active.Reset();
	HoldDuration = 0.0f;
	HoldElapsed = 0.0f;
	HoldProgress = 0.0f;
	bHoldCompleted = false;
	SetFocus(nullptr);
	PublishPrompt();
}
