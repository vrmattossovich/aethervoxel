// Copyright AetherVoxel. All rights reserved.
//
// AVCoreEvents.h — events published by AVCore on the typed event bus.
// Feature plugins declare their own event structs in their own Public/Events folders, but any
// event another plugin must SUBSCRIBE to has to live here (plugins never include each other).

#pragma once

#include "CoreMinimal.h"
#include "AVCoreTypes.h"
#include "AVCoreEvents.generated.h"

/** The active frame changed (SOI crossing or forced). All anchored actors are already moved. */
USTRUCT(BlueprintType)
struct AVCORE_API FAVFrameHandoffEvent
{
	GENERATED_BODY()

	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Frames") FName FromFrame;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Frames") FName ToFrame;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Frames") double UniversalTime = 0.0;
};

/** The engine origin moved inside the active frame. Engine positions shifted by -ShiftUU. */
USTRUCT(BlueprintType)
struct AVCORE_API FAVOriginRebasedEvent
{
	GENERATED_BODY()

	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Frames") FVector ShiftUU = FVector::ZeroVector;
	/** FrameLocal metres of the new engine origin, stored as UU for Blueprint convenience. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Frames") FVector NewRebaseOriginUU = FVector::ZeroVector;
};

/** A service implementation was registered or removed in UAVServiceRegistry. */
USTRUCT(BlueprintType)
struct AVCORE_API FAVServiceChangedEvent
{
	GENERATED_BODY()

	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Services") TObjectPtr<UClass> Interface = nullptr;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Services") FName Key;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Services") bool bRegistered = true;
};

/** Published by AVFlight every physics substep for the possessed vehicle. */
USTRUCT(BlueprintType)
struct AVCORE_API FAVCockpitStateEvent
{
	GENERATED_BODY()

	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Cockpit") FName VehicleId;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Cockpit") FAVCockpitState State;
};
