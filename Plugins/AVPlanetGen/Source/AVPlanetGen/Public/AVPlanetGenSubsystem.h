// Copyright AetherVoxel. All rights reserved.
//
// UAVPlanetGenSubsystem — builds one PlanetGenerator per bound body (UAVPlanetGenSettings) at
// BeginPlay and registers it as that body's IAVDensitySource. Adds planet lines to the debug
// overlay (AV.Debug.Overlay 1): world, biome under the focus, height, slope, climate.
//
//   AV.PlanetGen.Enable 0          keep the WS0 sphere stubs (read at BeginPlay)
//   AV.PlanetGen.Preview <Body>    write equirectangular height/biome PNGs to Saved/PlanetPreviews

#pragma once

#include "CoreMinimal.h"
#include "Subsystems/WorldSubsystem.h"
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

	UPROPERTY() TMap<FName, TObjectPtr<UAVPlanetDensitySource>> Planets;
	UPROPERTY() TArray<TObjectPtr<UAVPlanetArchetype>> LoadedArchetypes;

	FDelegateHandle OverlayHandle;
	IConsoleObject* PreviewCommand = nullptr;
};
