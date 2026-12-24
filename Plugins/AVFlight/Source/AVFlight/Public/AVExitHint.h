// Copyright AetherVoxel. All rights reserved.
//
// FAVExitHint — "Hold to get out", shown for a moment when F was only tapped. Getting out takes a held
// key, so that nobody falls out of a craft by accident; without a word about it a tap looks like a fault.

#pragma once

#include "CoreMinimal.h"

struct AVFLIGHT_API FAVExitHint
{
	/** Shows it, or starts its time again. */
	void Show(const UObject* Vehicle);
	/** Every frame; bDone takes it away at once (the key is held now, or the pilot is out). True as it goes. */
	bool Tick(const UObject* Vehicle, float DeltaSeconds, bool bDone);

private:
	void Publish(const UObject* Vehicle, const FText& Prompt) const;

	float Left = 0.0f; // seconds
};
