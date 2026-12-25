// Copyright AetherVoxel. All rights reserved.
//
// UAVAtmosphereSubsystem — makes the level's sky fit a round planet.
//
// Unreal's default sky set-up assumes a flat world with +Z up: SkyAtmosphere puts the planet top
// at the world origin, and ExponentialHeightFog thins out along world Z. On a 500 km sphere,
// away from the pole, "up" is tilted from Z (58 degrees at the first spawn), so the fog becomes a
// wall along the slope of Z and the sun sits below the atmosphere's horizon (near-black sky
// light, near-black ocean).
//
// Each frame this subsystem:
//   * switches SkyAtmosphere to PlanetCenterAtComponentTransform and keeps the component at the
//     active body's centre (engine space), with bottom radius = sea level (or mean radius) and
//     scattering scaled from the archetype atmosphere (density, scale height, sky tint);
//     airless bodies hide it;
//   * hides ExponentialHeightFog on bodies (it cannot follow a sphere; aerial perspective from
//     SkyAtmosphere replaces it) unless AV.Atmosphere.KeepHeightFog is set;
//   * flags the first directional light as the atmosphere sun and the sky light as real-time
//     capture, so lighting follows the sky.
// It also thickens and tints the Mie layer from the weather at the camera (rain haze, dust
// storms). A missing SkyAtmosphere is spawned (transient). Nothing here touches gameplay.

#pragma once

#include "CoreMinimal.h"
#include "Subsystems/WorldSubsystem.h"
#include "Events/AVEventBus.h"
#include "Contracts/AVPlanetSurface.h"
#include "Pure/AVGasGiantDepth.h"
#include "AVAtmosphereSubsystem.generated.h"

class USkyAtmosphereComponent;
class UExponentialHeightFogComponent;
class UDirectionalLightComponent;

UCLASS()
class AVRENDER_API UAVAtmosphereSubsystem final : public UTickableWorldSubsystem
{
	GENERATED_BODY()

public:
	virtual void Initialize(FSubsystemCollectionBase& Collection) override;
	virtual void Deinitialize() override;
	virtual void OnWorldBeginPlay(UWorld& InWorld) override;
	virtual void Tick(float DeltaTime) override;
	virtual TStatId GetStatId() const override;

	/**
	 * Inside a gas giant below its cloud deck: 0 above the datum, 1 once the camera is inside the deep
	 * haze (stars are hidden by it, the sky subsystem reads this).
	 */
	float GetDeepHazeBlend() const { return DeepBlend; }

	/** How far the atmosphere's ground lies under sea level (km): cloud altitudes count from that ground. */
	double GetBelowSeaKm() const { return BelowSeaKm; }

protected:
	virtual bool DoesSupportWorldType(const EWorldType::Type WorldType) const override;

private:
	void Bind();
	void ApplyBody();
	void ApplyHaze(float DeltaTime);
	void UpdateLocalSunColour();
	void UpdateDeepHaze();
	void ApplySunUnderDeck(float Blend, const AV::GasGiant::DepthLook& D, float Mu0);
	void CollectOverlay(TArray<FString>& Lines) const;

	TWeakObjectPtr<USkyAtmosphereComponent> Sky;
	FName ActiveBody;
	bool bHasAtmosphere = false;
	bool bRebind = true;
	double BottomRadiusKm = 0.0;
	double BelowSeaKm = 0.0;
	float AppliedBelowSea = 0.0f;
	double NextBindSeconds = 0.0;
	int32 HiddenFogs = 0;
	float BaseMieScale = 0.003996f;
	float BaseMieAbsorption = 0.000444f;
	FLinearColor DustTint = FLinearColor(0.75f, 0.55f, 0.35f);
	float SmoothedHaze = 0.0f;
	float AppliedHaze = 0.0f;
	float SmoothedAbsorb = 0.0f;
	float AppliedAbsorb = 0.0f;

	// Deep haze inside a gas giant (Pure/AVGasGiantDepth.h).
	bool bDeepBody = false;
	AV::GasGiant::Params GasParams;
	TWeakObjectPtr<UDirectionalLightComponent> SunLight;
	TWeakObjectPtr<UExponentialHeightFogComponent> DeepFog;
	TWeakObjectPtr<AActor> DeepFogActor;
	float DeepBlend = 0.0f;
	AV::GasGiant::DepthLook LastDepth;
	bool bSunTouched = false;          // the sun's colour and angle are ours to restore
	FLinearColor SunBaseColour = FLinearColor::White;
	float SunBaseAngle = 0.5357f;

	FDelegateHandle OverlayHandle;
	FAVEventHandle HandoffHandle;
	FAVEventHandle ServiceHandle;
};
