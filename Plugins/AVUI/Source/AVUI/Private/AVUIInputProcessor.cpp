// Copyright AetherVoxel. All rights reserved.

#include "AVUIInputProcessor.h"
#include "AVUISubsystem.h"
#include "Framework/Application/SlateApplication.h"
#include "InputCoreTypes.h"

UAVUISubsystem* FAVUIInputProcessor::GetOwner() const
{
	UAVUISubsystem* S = Owner.Get();
	// In the editor the same Slate application serves the editor UI: act only while the game
	// viewport (or our menus inside it) has focus.
	return S && S->IsGameViewportFocused() ? S : nullptr;
}

bool FAVUIInputProcessor::HandleKeyDownEvent(FSlateApplication& SlateApp, const FKeyEvent& E)
{
	UAVUISubsystem* S = GetOwner();
	if (!S)
	{
		return false;
	}
	const FKey K = E.GetKey();
	if (K == EKeys::Escape || K == EKeys::Gamepad_Special_Left)
	{
		if (!E.IsRepeat())
		{
			S->Back();
		}
		return true;
	}
	if (S->IsMenuOpen())
	{
		if (K == EKeys::Gamepad_FaceButton_Right)
		{
			S->Back();
			return true;
		}
		return false; // menus navigate with Slate's own handling
	}
	if (K == EKeys::Tab || K == EKeys::Gamepad_DPad_Down)
	{
		if (!E.IsRepeat())
		{
			S->WheelKeyDown();
		}
		return true;
	}
	return false;
}

bool FAVUIInputProcessor::HandleKeyUpEvent(FSlateApplication& SlateApp, const FKeyEvent& E)
{
	UAVUISubsystem* S = Owner.Get(); // key-up even if focus moved, so the wheel never sticks open
	if (!S)
	{
		return false;
	}
	const FKey K = E.GetKey();
	if ((K == EKeys::Tab || K == EKeys::Gamepad_DPad_Down) && !S->IsMenuOpen())
	{
		S->WheelKeyUp();
		return true;
	}
	return false;
}

bool FAVUIInputProcessor::HandleAnalogInputEvent(FSlateApplication& SlateApp, const FAnalogInputEvent& E)
{
	UAVUISubsystem* S = GetOwner();
	if (!S || !S->IsWheelOpen())
	{
		return false;
	}
	const FKey K = E.GetKey();
	if (K == EKeys::Gamepad_RightX) { Stick.X = E.GetAnalogValue(); }
	else if (K == EKeys::Gamepad_RightY) { Stick.Y = E.GetAnalogValue(); }
	else { return false; }
	S->WheelStick(Stick);
	return true;
}

bool FAVUIInputProcessor::HandleMouseMoveEvent(FSlateApplication& SlateApp, const FPointerEvent& E)
{
	UAVUISubsystem* S = GetOwner();
	if (!S || !S->IsWheelOpen())
	{
		return false;
	}
	S->WheelPointerDelta(FVector2D(E.GetCursorDelta()));
	return true; // the camera stays put while choosing
}

bool FAVUIInputProcessor::HandleMouseButtonDownEvent(FSlateApplication& SlateApp, const FPointerEvent& E)
{
	UAVUISubsystem* S = GetOwner();
	if (!S || !S->IsWheelOpen())
	{
		return false;
	}
	if (E.GetEffectingButton() == EKeys::LeftMouseButton)
	{
		S->WheelCommit();
	}
	else
	{
		S->WheelCancel();
	}
	return true;
}

bool FAVUIInputProcessor::HandleMouseWheelOrGestureEvent(FSlateApplication& SlateApp, const FPointerEvent& E, const FPointerEvent* Gesture)
{
	UAVUISubsystem* S = GetOwner();
	if (!S || !S->IsWheelOpen())
	{
		return false;
	}
	const float D = E.GetWheelDelta();
	if (D != 0.0f)
	{
		S->RadioVolumeStep(D > 0.0f ? 1 : -1);
	}
	return true;
}
