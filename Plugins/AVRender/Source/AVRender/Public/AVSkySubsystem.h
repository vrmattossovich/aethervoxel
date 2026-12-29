// Copyright AetherVoxel. All rights reserved.
//
// UAVSkySubsystem — day/night, clouds, stars and exposure on a round planet.
//
// Day and night come from the frames (AV::Solar): the body spins in its frame and orbits the star
// at the System origin, so the universal clock alone moves the sun. Each frame this subsystem:
//
//   * Sun: points the atmosphere sun light (index 0) from the star direction at the camera and
//     fades it through twilight; the light is hidden at night so its virtual shadow maps cost
//     nothing. Cloud shadows, shadows on clouds and per-pixel atmosphere transmittance are on
//     (the terminator crosses the planet; one transmittance for the whole view is wrong there).
//   * Night light: the brightest body in NightLightBodies (moon, or the planet seen from a moon)
//     drives a second atmosphere light (index 1), scaled by its phase. Only one of the two
//     directional lights casts shadows at a time.
//   * Clouds: a VolumetricCloud with M_AVClouds. It inherits the planet centre and radius from the
//     planet-centred SkyAtmosphere, so the layer is a spherical shell around the body. The
//     material samples UAVWeatherSubsystem's cube-sphere weather atlas by direction from the
//     planet centre (never by world XY, which only works on a flat world). Layer base/thickness
//     and tint are archetype data. Tracing distances grow with altitude for views from orbit.
//     On a gas giant the deck takes its colours from the body's cloud-top map
//     (UAVGasGiantLookSubsystem, MPC GasLook), the same map AVOrbital's impostor shows from orbit.
//   * Stars: an after-tonemapping post-process on sky pixels (scene depth); view directions turn
//     into System axes, so the sky turns as the planet spins. Faded by daylight, airmass, cloud.
//   * Night fill: a dim, shadowless zenith light (starlight, airglow) when the moon is down.
//   * Sky light: moved to the camera (its real-time capture is taken at the actor; at the origin
//     of a planet-centred sky it misses the clouds in reflections).
//   * Exposure: an unbound post-process volume with a wide auto-exposure range, darker nights and
//     a slight desaturation under heavy overcast and rain.
//   * MPC_AVSky: every shared parameter the sky, cloud, star, precipitation and terrain materials
//     read (planet centre, layer, wind drift, inertial basis, wetness, snow cover, lightning).
//
// `AV.Render.Benchmark` measures what clouds, stars and precipitation cost on the GPU (A/B over
// the same view), so the budget stays measured on every machine.

#pragma once

#include "CoreMinimal.h"
#include "Subsystems/WorldSubsystem.h"
#include "Events/AVEventBus.h"
#include "AVSkySubsystem.generated.h"

class ADirectionalLight;
class APostProcessVolume;
class UDirectionalLightComponent;
class UMaterialInstanceDynamic;
class UMaterialParameterCollection;
class UStaticMeshComponent;
class UVolumetricCloudComponent;
class UTexture;

UCLASS()
class AVRENDER_API UAVSkySubsystem final : public UTickableWorldSubsystem
{
	GENERATED_BODY()

public:
	virtual void Initialize(FSubsystemCollectionBase& Collection) override;
	virtual void Deinitialize() override;
	virtual void OnWorldBeginPlay(UWorld& InWorld) override;
	virtual void Tick(float DeltaTime) override;
	virtual TStatId GetStatId() const override;

	/** Advance the universal clock to the next time it is Hours (local solar time) at the camera. */
	void SetLocalTime(double Hours);
	/** Start the GPU A/B benchmark (clouds, stars, precipitation), FramesPerPhase each. */
	void StartBenchmark(int32 FramesPerPhase);

	float GetSunElevationDeg() const { return SunElevationDeg; }
	/** The atmosphere sun light (null before the scene is bound). Water reads it for underwater light. */
	UDirectionalLightComponent* GetSunLight() const { return Sun.Get(); }
	/** 0 at night .. 1 in full day, as last applied to the sky. */
	float GetDaylight() const { return LastDaylight; }
	/** Whether the sky's post-process volume sets exposure (AV.Sky.Exposure), and the bias it uses now, in stops. */
	bool ControlsExposure() const;
	float GetExposureBias() const;
	float GetLocalSolarHours() const { return LocalHours; }
	/** True while the volumetric cloud layer is drawn (the hazard volumes then ride in it). */
	bool AreCloudsDrawn() const { return CloudQuality > 0.0f; }

protected:
	virtual bool DoesSupportWorldType(const EWorldType::Type WorldType) const override;

private:
	void BindScene();
	void UpdateSunAndNight(const FVector& CamEngine, double& OutDaylight);
	void UpdateClouds(const FVector& CamEngine, double AltitudeM, double BottomRadiusM);
	void UpdateCloudShadowReach(double AltitudeM, double LayerTopM, double BottomRadiusM);
	void UpdateStars(const FVector& CamEngine, double Daylight);
	void UpdateSkyLight(const FVector& CamEngine);
	void UpdatePostProcess(double Daylight);
	void UpdateParameters(const FVector& CamEngine, double BottomRadiusM);
	void TickBenchmark(float DeltaTime);
	void CollectOverlay(TArray<FString>& Lines) const;

	// Scene objects (found in the level, or spawned transient)
	TWeakObjectPtr<UDirectionalLightComponent> Sun;
	TWeakObjectPtr<UDirectionalLightComponent> NightLight;
	TWeakObjectPtr<UVolumetricCloudComponent> Clouds;
	TWeakObjectPtr<AActor> SkyLightActor;
	UPROPERTY(Transient) TObjectPtr<APostProcessVolume> PostVolume = nullptr;
	UPROPERTY(Transient) TObjectPtr<APostProcessVolume> StarVolume = nullptr;
	TWeakObjectPtr<UDirectionalLightComponent> NightFill;
	TWeakObjectPtr<UDirectionalLightComponent> ForwardLeader;
	float LastDaylight = 1.0f; // highest ForwardShadingPriority
	UPROPERTY(Transient) TObjectPtr<UMaterialInstanceDynamic> CloudMID = nullptr;
	UPROPERTY(Transient) TObjectPtr<UMaterialParameterCollection> Parameters = nullptr;
	UPROPERTY(Transient) TObjectPtr<UTexture> BoundWeatherTexture = nullptr;
	UPROPERTY(Transient) TObjectPtr<UTexture> BoundGasMap = nullptr;
	float GasLookAmount = 0.0f;  // MPC GasLook.x: gas-giant deck tint from the cloud-top map
	float GasZoneInv = 1.0f;     // MPC GasLook.y: 1 / brightest zone albedo

	TWeakObjectPtr<UVolumetricCloudComponent> MaterialAppliedTo;
	int32 AppliedQuality = -1;
	bool bAppliedShafts = false;
	/** Rain near enough to draw shafts: checked every 2 s, kept for 20 s after the last sighting. */
	double NextShaftCheckSeconds = 0.0;
	double ShaftsWantedUntil = 0.0;
	bool bUnderRain = false; // rain or snow falls on the camera from a closed deck
	double UnderRainHoldUntil = 0.0;
	float AppliedSampleScale = -1.0f;
	/** 1 in the open, 0 in caves and under water (smoothed): scales the daytime shade fill. */
	float ShadeOpenness = 1.0f;
	/** Snow under the camera 0..1 (checked twice a second) and its smoothed value: brightens daytime exposure. */
	double NextSnowCheckSeconds = 0.0;
	float SnowUnderfoot = 0.0f;
	float SnowExposure = 0.0f;
	float WetExposure = 0.0f; // 0..1, follows the soaked ground
	float AppliedStartMaxKm = -1.0f;
	// Cloud shadows seen from high above the layer (UpdateCloudShadowReach).
	bool bAtmosphereCloudShadows = false; // clouds shadow the air: AV.Clouds.AirShadows
	bool bAtmosphereMeshShadows = true;   // terrain shadows the air: off far above the clouds
	float AppliedCloudShadowExtentKm = -1.0f;
	float SunBaseIntensity = -1.0f;
	// Directions last given to the shadow-casting lights (see AV.Sky.SunStepDeg); zero = none yet.
	FVector AppliedSunDir = FVector::ZeroVector;
	FVector AppliedNightDir = FVector::ZeroVector;
	float NightBaseIntensity = -1.0f;
	double NextBindSeconds = 0.0;
	bool bWarnedMaterials = false;

	// State for the overlay
	float SunElevationDeg = 0.0f;
	float LocalHours = 12.0f;
	float NightPhase = 0.0f;
	float NightElevationDeg = -90.0f;
	float SunLightFactor = 1.0f;
	FVector LastCam = FVector::ZeroVector;
	bool bHaveLastCam = false;
	float MotionBlurHoldSeconds = 0.0f;
	FName NightBody;
	float CloudQuality = 0.0f;
	double AppliedHazardTopKm = 0.0;
	double CloudBottomKm = 0.0;
	double AppliedGroundKm = 0.0; // the atmosphere ground under the sea, as last given to the cloud layer
	double CloudHeightKm = 0.0;

	// Benchmark
	struct FBenchPhase
	{
		const TCHAR* Name;
		bool bClouds, bStars, bPrecip;
		double SumMs = 0.0;
		int32 Count = 0;
	};
	TArray<FBenchPhase> Bench;
	int32 BenchPhase = -1;
	int32 BenchFrame = 0;
	int32 BenchFrames = 240;

	FDelegateHandle OverlayHandle;
	FAVEventHandle HandoffHandle;
};
