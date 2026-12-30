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

/**
 * What the player can use right now and how far a hold has got. Published by whoever runs the
 * focus trace (AVPlayer on foot, AVFlight in the cockpit) when the focus, its prompt or the hold
 * progress changes; an empty Prompt clears it. AVUI draws it at the centre of the view.
 */
USTRUCT(BlueprintType)
struct AVCORE_API FAVInteractionPromptEvent
{
	GENERATED_BODY()

	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Interaction") FText Prompt;
	/** Key or button that performs it, as the player reads it ("E", "LMB"). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Interaction") FText KeyHint;
	/** 0 = not a hold, or not started; 0..1 while held. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Interaction") float HoldProgress01 = 0.0f;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Interaction") bool bRequiresHold = false;
	/** Who published it; a source clears only its own prompt. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Interaction") FName Source;
};

/**
 * A lightning strike near the camera (AVRender's weather). AVAudio schedules thunder from it:
 * the sound arrives Distance / 343 m/s later. Positions are engine space at publish time.
 */
USTRUCT(BlueprintType)
struct AVCORE_API FAVLightningEvent
{
	GENERATED_BODY()

	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Weather") FName BodyId;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Weather") FVector EnginePosition = FVector::ZeroVector;
	/** Straight-line distance from the camera, metres. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Weather") float DistanceM = 0.0f;
	/** 0..1; cloud-to-ground strikes near 1, in-cloud flashes lower. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Weather") float Energy = 1.0f;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Weather") bool bCloudToGround = false;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Weather") double UniversalTime = 0.0;
};

/** One voxel terrain chunk as other plugins need to see it (vegetation, decals, AI). */
struct AVCORE_API FAVTerrainChunkInfo
{
	/** Stable key, unique per body (AVVoxel's packed chunk key). */
	uint64 Key = 0;
	int32 Lod = 0;
	/** Unit directions of the chunk's four corners, counter-clockwise seen from outside. */
	FVector3d Corners[4] = {FVector3d::UnitZ(), FVector3d::UnitZ(), FVector3d::UnitZ(), FVector3d::UnitZ()};
	/**
	 * Radial span, metres from the body centre: [MinRadius, MaxRadius). Chunks stack radially, so
	 * two chunks can share one column of corners; anything placed on the ground belongs to the
	 * chunk whose span contains its radius.
	 */
	double MinRadius = 0.0;
	double MaxRadius = 0.0;
	/** The ground it stands on, for finding what replaces what (Pure/AVChunkColumn.h). */
	uint64 Column = 0;
};

/**
 * Published by AVVoxel on the game thread in the frame a new leaf set becomes visible: the chunks
 * that appeared and the keys that disappeared (a refined chunk appears as its children plus its
 * own removal, in the same event). Only chunks that cross the surface are listed.
 */
USTRUCT()
struct AVCORE_API FAVTerrainChunksChangedEvent
{
	GENERATED_BODY()

	FName BodyId;
	TArray<FAVTerrainChunkInfo> Added;
	TArray<uint64> Removed;
	/** True when the body changed or the terrain restreamed: drop everything for older bodies. */
	bool bReset = false;
};

/**
 * Published by AVRender's water when something hits or leaves the water hard enough to splash
 * (a player diving in, a hull slapping a wave, an aircraft ditching). AVAudio plays it.
 */
USTRUCT(BlueprintType)
struct AVCORE_API FAVWaterSplashEvent
{
	GENERATED_BODY()

	/** Where on the surface, engine axes. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Water") FVector EnginePosition = FVector::ZeroVector;
	/** 0..1 size class (AV::Water::PlanSplash). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Water") float Energy01 = 0.0f;
	/** Speed through the surface, m/s. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Water") float ImpactSpeedMs = 0.0f;
	/** Rough size of the body across the surface, metres. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Water") float SizeM = 0.0f;
	/** True going in, false bursting out (a breach). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Water") bool bEntering = true;
};
