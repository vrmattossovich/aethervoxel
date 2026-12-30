// Copyright AetherVoxel. All rights reserved.
//
// UAVNaniteTwins — draws a vehicle's generated parts as Nanite static meshes.
//
// The vehicles are generated in code onto procedural mesh components, which Unreal cannot draw with
// Nanite. Tools/Editor/av_setup_nanite_vehicles.py bakes every section into a static mesh once
// (UAVNaniteTwinBaker), named after a checksum of its geometry. In the game this component looks each
// section up by that checksum, attaches the baked mesh to the procedural component and empties the
// section. The procedural component stays in charge: its transform, visibility, section visibility,
// materials and shadow setting are carried over every frame, so the vehicle code does not change.
//
// A changed shape has another checksum, so a stale mesh is never shown: without a baked match the
// section is drawn as before. Glass, plumes and other translucent parts always are: Nanite has no
// translucency.

#pragma once

#include "Components/ActorComponent.h"
#include "CoreMinimal.h"
#include "Kismet/BlueprintFunctionLibrary.h"
#include "UObject/SoftObjectPath.h"
#include "AVNaniteTwins.generated.h"

class UProceduralMeshComponent;
class UStaticMesh;
class UStaticMeshComponent;

/** One baked section. */
USTRUCT()
struct FAVNaniteTwin
{
	GENERATED_BODY()

	UPROPERTY() TObjectPtr<UProceduralMeshComponent> Source = nullptr;
	UPROPERTY() TObjectPtr<UStaticMeshComponent> Mesh = nullptr;
	int32 Section = 0;
};

UCLASS()
class AVFLIGHT_API UAVNaniteTwins : public UActorComponent
{
	GENERATED_BODY()

public:
	UAVNaniteTwins();

	virtual void TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction) override;

	int32 NumTwins() const { return Twins.Num(); }
	/** Every part has been looked up once: nothing is left to load for this vehicle. */
	bool IsSettled() const;

	/** Packages of all baked parts, to load ahead of the vehicles. Empty when nothing is baked or AV.Flight.Nanite is off. */
	static void FindBaked(TArray<FSoftObjectPath>& Out);

private:
	/** Replaces one filled section. Returns false when it has to stay procedural. */
	bool Replace(UProceduralMeshComponent& Source, int32 Section);

	UPROPERTY(Transient) TArray<FAVNaniteTwin> Twins;
	/** Sections with no baked mesh or with a translucent material: source, section -> vertex count. */
	TMap<TPair<TWeakObjectPtr<UProceduralMeshComponent>, int32>, int32> Plain;
	bool bReported = false;
};

UCLASS()
class AVFLIGHT_API UAVNaniteTwinBaker : public UBlueprintFunctionLibrary
{
	GENERATED_BODY()

public:
	/**
	 * Editor only: bakes every procedural section of an actor (spawned in the editor world, which
	 * builds its geometry). Returns the meshes that are new; the caller saves them.
	 */
	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Editor")
	static TArray<UStaticMesh*> BakeActor(AActor* Actor);
};
