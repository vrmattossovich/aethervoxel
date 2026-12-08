// Copyright AetherVoxel. All rights reserved.
//
// IAVRadioControl — the 432 Hz radio as other plugins see it. AVAudio's audio subsystem
// implements it (one per world, registered in UAVServiceRegistry) and publishes
// FAVRadioStateEvent on the event bus whenever the state changes. Consumers:
//   * AVUI     — radio wheel / HUD readout, settings
//   * AVFlight — cockpit radio knobs and buttons (IAVInteractable controls call these)
//
// Contract: game thread. Channel indices wrap (StepRadioChannel(-1) from 0 goes to the last).

#pragma once

#include "CoreMinimal.h"
#include "UObject/Interface.h"
#include "AVRadioControl.generated.h"

USTRUCT(BlueprintType)
struct AVCORE_API FAVRadioState
{
	GENERATED_BODY()

	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Radio") bool bPower = true;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Radio") int32 Channel = 0;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Radio") int32 NumChannels = 0;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Radio") FString ChannelName;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Radio") FString Tagline;
	/** 0..1 listener volume. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Radio") float Volume = 0.8f;
	/** 0..1 signal quality after planet conditions and re-entry blackout. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Radio") float Signal01 = 1.0f;
	/** Pitch reference every channel is tuned to (A4), Hz. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Radio") float ReferencePitchHz = 432.0f;
};

/** Published by AVAudio when the radio's power, channel or volume changes. */
USTRUCT(BlueprintType)
struct AVCORE_API FAVRadioStateEvent
{
	GENERATED_BODY()

	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Radio") FAVRadioState State;
};

UINTERFACE(MinimalAPI, meta = (CannotImplementInterfaceInBlueprint))
class UAVRadioControl : public UInterface
{
	GENERATED_BODY()
};

class AVCORE_API IAVRadioControl
{
	GENERATED_BODY()

public:
	virtual FAVRadioState GetRadioState() const = 0;
	virtual void SetRadioPower(bool bOn) = 0;
	virtual void TuneRadio(int32 Channel) = 0;
	virtual void StepRadioChannel(int32 Delta) = 0;
	virtual void SetRadioVolume(float Volume01) = 0;

	/** Name and tagline of any channel (radio wheel labels). Empty = unknown; AVUI shows "CH n". */
	virtual FString GetRadioChannelName(int32 Channel) const { return FString(); }
	virtual FString GetRadioChannelTagline(int32 Channel) const { return FString(); }
};
