// Copyright AetherVoxel. All rights reserved.

#include "AVExitHint.h"

#include "Events/AVCoreEvents.h"
#include "Events/AVEventBus.h"

void FAVExitHint::Show(const UObject* Vehicle)
{
	Left = 2.5f;
	Publish(Vehicle, NSLOCTEXT("AVFlight", "ExitHoldHint", "Hold to get out"));
}

bool FAVExitHint::Tick(const UObject* Vehicle, float DeltaSeconds, bool bDone)
{
	if (Left <= 0.0f)
	{
		return false;
	}
	Left = bDone ? 0.0f : Left - DeltaSeconds;
	if (Left > 0.0f)
	{
		return false;
	}
	Publish(Vehicle, FText::GetEmpty());
	return true;
}

void FAVExitHint::Publish(const UObject* Vehicle, const FText& Prompt) const
{
	if (UAVEventBus* Bus = UAVEventBus::Get(Vehicle))
	{
		FAVInteractionPromptEvent E;
		E.Prompt = Prompt;
		E.KeyHint = NSLOCTEXT("AVFlight", "ExitHoldKey", "F");
		E.Source = TEXT("VehicleExit");
		Bus->Publish(E);
	}
}
