// Copyright AetherVoxel. All rights reserved.
//
// FAVUIInputProcessor — AVUI's keys, seen by Slate before any pawn or input mapping: Esc and
// gamepad View open/close the menus, Tab and D-pad down drive the radio wheel. While the wheel is
// open it takes the mouse motion and the right stick (so the camera does not swing) and the
// mouse wheel (volume). Everything else passes through untouched.

#pragma once

#include "CoreMinimal.h"
#include "Framework/Application/IInputProcessor.h"

class UAVUISubsystem;

class FAVUIInputProcessor final : public IInputProcessor
{
public:
	explicit FAVUIInputProcessor(UAVUISubsystem* InOwner) : Owner(InOwner) {}

	virtual void Tick(const float DeltaTime, FSlateApplication& SlateApp, TSharedRef<ICursor> Cursor) override {}
	virtual bool HandleKeyDownEvent(FSlateApplication& SlateApp, const FKeyEvent& InKeyEvent) override;
	virtual bool HandleKeyUpEvent(FSlateApplication& SlateApp, const FKeyEvent& InKeyEvent) override;
	virtual bool HandleAnalogInputEvent(FSlateApplication& SlateApp, const FAnalogInputEvent& InAnalogInputEvent) override;
	virtual bool HandleMouseMoveEvent(FSlateApplication& SlateApp, const FPointerEvent& MouseEvent) override;
	virtual bool HandleMouseButtonDownEvent(FSlateApplication& SlateApp, const FPointerEvent& MouseEvent) override;
	virtual bool HandleMouseWheelOrGestureEvent(FSlateApplication& SlateApp, const FPointerEvent& InWheelEvent, const FPointerEvent* InGestureEvent) override;
	virtual const TCHAR* GetDebugName() const override { return TEXT("AVUI"); }

	void Detach() { Owner.Reset(); }

private:
	UAVUISubsystem* GetOwner() const;

	TWeakObjectPtr<UAVUISubsystem> Owner;
	FVector2D Stick = FVector2D::ZeroVector;
};
