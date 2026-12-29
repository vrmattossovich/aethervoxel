// Copyright AetherVoxel. All rights reserved.
//
// UAVWeatherSubsystem — planetary weather for the active body (IAVWeatherQuery provider).
//
//   IAVPlanetSurface ──climate per texel (once per body, worker)──┐
//   FAVAtmosphereInfo (archetype weather personality) ────────────┤
//   universal time ───────────────────────────────────────────────┴─► AV::Render::Weather (pure)
//        │                                                                  │
//        │  every AV.Weather.AtlasSeconds: whole cube atlas on a worker      │ at the camera, 10 Hz
//        ▼                                                                  ▼
//   UTexture2D weather atlas (RGBA8: cover, convection, rain, dust)    local cell: rain/snow/dust,
//   ── read by M_AVClouds through UAVSkySubsystem                      wind, wetness, snow cover,
//                                                                       lightning (FAVLightningEvent)
//
// Visuals owned here: rain, snow and blowing dust on three camera-centred open cylinders
// (M_AVPrecipitation), tilted into the wind; the MPC wetness and snow-cover values the terrain
// material reads. Nothing here moves gameplay objects.

#pragma once

#include "CoreMinimal.h"
#include "Subsystems/WorldSubsystem.h"
#include "Contracts/AVEnvironmentQuery.h"
#include "Contracts/AVPlanetSurface.h"
#include "Contracts/AVWeatherQuery.h"
#include "Events/AVEventBus.h"
#include "Pure/AVWeatherModel.h"
#include "Tasks/Task.h"
#include "AVWeatherSubsystem.generated.h"

class UTexture2D;
class UProceduralMeshComponent;
class UMaterialInstanceDynamic;

/** What the camera experiences now (smoothed for visuals). */
struct FAVLocalWeather
{
	AV::Render::Weather::Cell Cell;
	float Rain = 0.0f;       // visual intensity 0..1 (0 under cover)
	float Snow = 0.0f;
	float Dust = 0.0f;
	float Ash = 0.0f;        // part of Dust that is volcanic ash (tints the blowing particles grey)
	float Icing = 0.0f;      // freezing glaze rate 0..1 (ice storms)
	float Wetness = 0.0f;
	float SnowCover = 0.0f;
	float Flash = 0.0f;      // lightning flash 0..1, decays in ~0.3 s
	float GroundTemperatureC = 15.0f;
	float HeightAboveGroundM = 0.0f;
	bool bUnderCover = false;
	FVector WindEngine = FVector::ZeroVector; // cm/s
};

UCLASS()
class AVRENDER_API UAVWeatherSubsystem final : public UTickableWorldSubsystem, public IAVWeatherQuery, public IAVEnvironmentQuery
{
	GENERATED_BODY()

public:
	virtual void Initialize(FSubsystemCollectionBase& Collection) override;
	virtual void Deinitialize() override;
	virtual void OnWorldBeginPlay(UWorld& InWorld) override;
	virtual void Tick(float DeltaTime) override;
	virtual TStatId GetStatId() const override;

	// IAVWeatherQuery
	virtual FAVWeatherSample QueryWeather(const FVector& EnginePosition) const override;

	/**
	 * IAVEnvironmentQuery, registered above the AVCore stub: forwards to the next provider (gravity,
	 * air, altitude) and adds the weather wind (altitude profile, gusts, storm drafts). Game thread
	 * only for the wind; other threads get the base sample unchanged. Does not allocate.
	 */
	virtual FAVEnvironmentSample QueryEnvironment(const FVector& EnginePosition) const override;

	/** Current weather atlas for the cloud material (null until the first one is built). */
	UTexture2D* GetWeatherTexture() const { return WeatherTexture; }
	bool HasAtmosphere() const { return bHasAtmosphere; }
	const FAVAtmosphereInfo& GetAtmosphereInfo() const { return Atmosphere; }
	const FAVLocalWeather& GetLocal() const { return Local; }
	/** Universal seconds the weather advanced in its last tick (0 while paused, large under time warp). */
	double GetGameDt() const { return LastGameDt; }
	/** Brightness factor of camera-near particles: translucent lighting knows nothing of the cloud deck. */
	float GetParticleShade() const;
	/** Debug: put fresh snow on the ground here (0..1, 1 = AV::Render::Snow::FullCoverDepth). */
	void SetSnowCover(float Cover);
	/** Debug: make the ground here this wet (0..1). */
	void SetWetness(float Wetness);
	/** Whether rain shafts could be seen within DistanceM of the camera (true until the atlas exists). Game thread. */
	bool HasRainShaftsWithin(double DistanceM) const;
	/** Wind drift of the cloud detail noise, frame-local metres, wrapped to the noise period. */
	FVector GetCloudWindOffset() const { return CloudWindOffset; }

	static constexpr int32 FaceSize = 128;       // keep in step with M_AVClouds (av_setup_sky.py)
	static constexpr double CloudNoisePeriod = 51200.0; // m; multiple of the shape and detail tiles

protected:
	virtual bool DoesSupportWorldType(const EWorldType::Type WorldType) const override;

private:
	struct FClimateCache
	{
		FName Body;
		TArray<AV::Render::Weather::Climate> Texels;
	};

	void ResetBody();
	void StartClimate();
	void StartAtlas(double UniversalTime);
	void UploadAtlas(const TArray<uint8>& Rgba);
	void UpdateLocal(double UniversalTime, double GameDt, float RealDt);
	void UpdatePrecipitationVisuals(float RealDt);
	void EnsurePrecipitationActor();
	AV::Render::Weather::Climate ClimateAt(const AV::DVec3& Dir) const;
	bool CameraFrameLocal(AV::DVec3& Out, FVector* OutEngine = nullptr) const;
	void CollectOverlay(TArray<FString>& Lines) const;
	void ResolveBaseEnvironment();
	void UpdateForceZone(const AV::DVec3& CameraDir);
	/** Pulls live disasters and the climate era from UAVHazardSubsystem into Params. */
	void SyncHazards(double UniversalTime);
	/** Disaster wind multiplier at a frame-local direction (1 without a hazard subsystem). */
	double HazardWindScale(const AV::DVec3& Dir, double UniversalTime) const;

	// Body
	FName ActiveBody;
	bool bHasAtmosphere = false;
	bool bBodyDirty = true;
	FAVAtmosphereInfo Atmosphere;
	AV::Render::Weather::WorldParams Params;
	/** Climate era last applied (the atlas is rebuilt early when it moves a lot). */
	double AppliedEraSeverity = -1.0;
	int32 AppliedHazardCount = -1;
	/** Gas giants (no solid surface): layered jets, storms and turbulence from AV::GasGiant replace the
	 *  surface weather model's wind, for every vehicle that asks IAVEnvironmentQuery. */
	bool bGasGiant = false;
	AV::GasGiant::Params GasParams;
	TWeakObjectPtr<UObject> SurfaceObject;
	/** The environment provider below this one (the body model), cached so queries never allocate. */
	TWeakObjectPtr<UObject> BaseEnvironment;
	const IAVPlanetSurface* GetSurface() const { return Cast<IAVPlanetSurface>(SurfaceObject.Get()); }

	// Climate and atlas jobs (results are shared pointers handed back by the tasks)
	TSharedPtr<FClimateCache, ESPMode::ThreadSafe> Climate;
	UE::Tasks::TTask<TSharedPtr<FClimateCache, ESPMode::ThreadSafe>> ClimateJob;
	bool bClimateInFlight = false;
	UE::Tasks::TTask<TSharedPtr<TArray<uint8>, ESPMode::ThreadSafe>> AtlasJob;
	bool bAtlasInFlight = false;
	double AtlasBuiltForTime = -1.0e30;
	double NextAtlasRealSeconds = 0.0;
	double LastAtlasMs = 0.0;
	double ClimateMs = 0.0;
	TSharedPtr<TArray<uint8>, ESPMode::ThreadSafe> AtlasCpu;
	int32 AtlasesBuilt = 0;

	UPROPERTY(Transient) TObjectPtr<UTexture2D> WeatherTexture = nullptr;

	// Camera-local state
	FAVLocalWeather Local;
	double LastUniversalTime = -1.0;
	double LastGameDt = 0.0;
	double NaturalTemperatureC = 15.0; // ground under the camera, before any forced temperature
	bool bGroundTemperature = false;   // NaturalTemperatureC was asked on this body
	double NextLocalRealSeconds = 0.0;
	double NextCoverCheckSeconds = 0.0;
	FVector CloudWindOffset = FVector::ZeroVector;
	float ForceApplied[6] = {-2.0f, -2.0f, -2.0f, -2.0f, -2.0f, -2.0f}; // rain, storm, dust, radius, temperature, wind last applied
	double ForceAnchoredAt = -1.0e30;
	AV::DVec3 GroundAnchor;  // where the ground wetness and snow were integrated
	bool bGroundAnchor = false;
	FRandomStream Rng{0xF1A5};
	float FlashTimer = 0.0f;
	int32 FlashPulses = 0;
	int32 Strikes = 0;

	// Precipitation visuals
	UPROPERTY(Transient) TObjectPtr<AActor> PrecipActor = nullptr;
	UPROPERTY(Transient) TObjectPtr<UProceduralMeshComponent> PrecipMesh = nullptr;
	UPROPERTY(Transient) TObjectPtr<UMaterialInstanceDynamic> PrecipMID = nullptr;

	FDelegateHandle OverlayHandle;
	FAVEventHandle HandoffHandle;
	FAVEventHandle ServiceHandle;
};
