// Copyright AetherVoxel. All rights reserved.
//
// UAVPlanetGenSubsystem — builds one PlanetGenerator per bound body (UAVPlanetGenSettings) at
// BeginPlay and registers it as that body's IAVDensitySource. Adds planet lines to the debug
// overlay (AV.Debug.Overlay 1): world, biome under the focus, height, slope, climate.
//
//   AV.PlanetGen.Enable 0          keep the WS0 sphere stubs (read at BeginPlay)
//   AV.PlanetGen.Preview <Body>    write equirectangular height/biome PNGs to Saved/PlanetPreviews
//   AV.POI.List [Km] [natural]     log ruins and landmarks near the focus (distance, bearing, id)
//
// It also registers each planet as the body's IAVPointsOfInterest and adds the nearest landmark
// (name, distance, bearing) to the overlay.

#pragma once

#include "CoreMinimal.h"
#include "Subsystems/WorldSubsystem.h"
#include "Contracts/AVPointsOfInterest.h"
#include "AVPlanetGenSubsystem.generated.h"

class UAVPlanetDensitySource;
class UAVPlanetArchetype;

UCLASS()
class AVPLANETGEN_API UAVPlanetGenSubsystem final : public UWorldSubsystem
{
	GENERATED_BODY()

public:
	virtual void Initialize(FSubsystemCollectionBase& Collection) override;
	virtual void Deinitialize() override;
	virtual void OnWorldBeginPlay(UWorld& InWorld) override;

	/** The density source of a body, if this subsystem built one. */
	UAVPlanetDensitySource* GetPlanet(FName BodyId) const;

	static UAVPlanetGenSubsystem* Get(const UObject* WorldContext);

protected:
	virtual bool DoesSupportWorldType(const EWorldType::Type WorldType) const override;

private:
	void CollectOverlayLines(TArray<FString>& Lines);
	void WritePreview(const TArray<FString>& Args);
	void ListPointsOfInterest(const TArray<FString>& Args);
	/** Compass bearing in degrees from one frame-local point to another (0 = north, the +Z pole). */
	static double BearingDegrees(const FVector3d& From, const FVector3d& To);

	UPROPERTY() TMap<FName, TObjectPtr<UAVPlanetDensitySource>> Planets;
	UPROPERTY() TArray<TObjectPtr<UAVPlanetArchetype>> LoadedArchetypes;

	FDelegateHandle OverlayHandle;
	IConsoleObject* PreviewCommand = nullptr;
	IConsoleObject* PoiCommand = nullptr;

	// Overlay: the last landmark search and where it was made.
	UPROPERTY() TArray<FAVPointOfInterest> PoiCache;
	FVector3d PoiCacheCentre = FVector3d(1e30);
	FName PoiCacheBody;
};
