// Copyright AetherVoxel. All rights reserved.
//
// UAVHazardSubsystem — climate eras and natural disasters for the active body (IAVHazardQuery).
//
//   IAVPlanetDescription::HazardProfile (AVPlanetGen: cycle, hazards, volcano vents)
//        │
//        │ every ~2 s real (worker): AV::Hazard::CollectEvents over [now, now + lookahead]
//        ▼
//   live event list ──► UAVWeatherSubsystem (WorldParams.Hazards + era): clouds, ash, dust walls,
//        │              blizzards, eruption columns, superstorms, wind
//        │ 10 Hz at the camera: AV::Hazard::Evaluate
//        ▼
//   FAVHazardSample ──► IAVHazardQuery (audio, flight, player, UI)
//   FAVHazardEvent  ──► event bus: warning / onset / clear per event, impulses for meteor impacts
//   visuals owned here: quake camera shake (UAVHazardCameraModifier), meteor streaks and impact
//   flashes, lava glow at erupting vents
//
// Everything is a pure function of (body, universal time); nothing here is saved or replicated.

#pragma once

#include "CoreMinimal.h"
#include "Camera/CameraModifier.h"
#include "Contracts/AVHazardQuery.h"
#include "Events/AVEventBus.h"
#include "Pure/AVHazards.h"
#include "Subsystems/WorldSubsystem.h"
#include "Tasks/Task.h"
#include "AVHazardSubsystem.generated.h"

class UPointLightComponent;
class UProceduralMeshComponent;
class UMaterialInstanceDynamic;

/** Adds ground shaking (quakes, eruption tremor, nearby impacts) to the player camera. */
UCLASS()
class AVRENDER_API UAVHazardCameraModifier final : public UCameraModifier
{
	GENERATED_BODY()

public:
	/** Peak ground acceleration (g), dominant frequency (Hz); set every frame by the subsystem. */
	float PgaG = 0.0f;
	float Hz = 2.0f;
	/** One-off jolt (impacts, blasts), decays over ~1.5 s. */
	void Kick(float Strength01);

	virtual bool ModifyCamera(float DeltaTime, FMinimalViewInfo& InOutPOV) override;

	/** The camera manager this modifier is attached to (CameraOwner is protected in UCameraModifier). */
	APlayerCameraManager* GetOwnerCamera() const { return CameraOwner; }

private:
	float KickAmount = 0.0f;
	double Phase = 0.0;
	FRandomStream Rng{0x5EA7};
	float PhaseOffsets[6] = {0.0f, 1.3f, 2.1f, 3.7f, 4.4f, 5.9f};
};

UCLASS()
class AVRENDER_API UAVHazardSubsystem final : public UTickableWorldSubsystem, public IAVHazardQuery
{
	GENERATED_BODY()

public:
	virtual void Initialize(FSubsystemCollectionBase& Collection) override;
	virtual void Deinitialize() override;
	virtual void OnWorldBeginPlay(UWorld& InWorld) override;
	virtual void Tick(float DeltaTime) override;
	virtual TStatId GetStatId() const override;

	// IAVHazardQuery
	virtual FAVHazardSample QueryHazards(const FVector& EnginePosition) const override;
	virtual FAVHazardVisuals GetHazardVisuals() const override;

	/** Live events (collected plus debug-triggered), for the weather model. Game thread. */
	const std::vector<AV::Hazard::Event>& GetEvents() const { return Events; }
	/** The active body's profile (null on calm bodies and before one is resolved). */
	const AV::Hazard::BodyProfile* GetProfile() const { return Profile.Get(); }
	/** Climate era at universal time T (calm defaults without a profile; AV.Hazards.Era overrides). */
	AV::Hazard::ClimateState GetClimate(double T) const;
	/** Weather multiplier of the disasters on the wind at a frame-local direction (gas giants). */
	double WindScaleAt(const AV::DVec3& Dir, double T) const;
	const FAVHazardSample& GetCameraSample() const { return CameraSample; }

	/** Disaster volumes the cloud material raymarches with the clouds (eruption columns and their
	 *  umbrellas, cryovolcanic plumes, haboob walls): MaxCloudVolumes x 4 vectors in the layout of
	 *  M_AVClouds' HzVol inputs, refreshed every frame. OutTopM is the highest top above the ground
	 *  (0 = none), so the sky can stretch the traced layer down to the ground and up to it. */
	static constexpr int32 MaxCloudVolumes = 4;
	const FLinearColor* GetCloudVolumes(double& OutTopM) const { OutTopM = CloudVolumeTopM; return CloudVolumeParams; }
	/** AV.Hazards.DebugPaint: volumes and meteors drawn flat magenta (M_AVClouds reads HzDebug). */
	static bool IsDebugPaint();

	/** Debug: hide natural events until universal time T (AV.Hazards.Quiet; < 0 ends it). */
	void SetQuietUntil(double T) { QuietUntil = T; }
	/** Debug: end every event started with TriggerNearCamera (AV.Hazards.Clear). */
	void ClearTriggered() { Forced.clear(); }

	/** Debug: start an event of a kind near the camera now (AV.Hazards.Trigger). */
	bool TriggerNearCamera(AV::Hazard::Kind Kind, double Severity, double DistanceKm, double DurationS);

protected:
	virtual bool DoesSupportWorldType(const EWorldType::Type WorldType) const override;

private:
	void ResetBody();
	void StartCollect(double T, double Span);
	void UpdateCamera(double T, double GameDt, float RealDt);
	void PublishTransitions(double T, const AV::DVec3& CamDir, const AV::DVec3& CamLocal, const FVector& CamEngine);
	void UpdateImpacts(double T0, double T1, const AV::Hazard::PointState& P, const AV::DVec3& CamDir, const AV::DVec3& CamLocal);
	void UpdateShake(const AV::Hazard::PointState& P, const AV::DVec3& CamLocal, float RealDt);
	void UpdateMeteors(const AV::Hazard::PointState& P, const AV::DVec3& CamLocal, const FVector& CamEngine, float RealDt);
	void UpdateLavaGlow(double T, const AV::DVec3& CamLocal);
	/** Eruption columns and umbrella clouds, cryo plumes and haboob walls: raymarched in the cloud
	 *  pass when the cloud layer is drawn, billowing meshes otherwise (airless bodies). */
	void UpdateVolumes(double T, const AV::DVec3& CamLocal);
	void EnsureVolumeActor();
	void EnsureVisualActor();
	FAVHazardSample MakeSample(const AV::Hazard::PointState& P, const AV::DVec3& Dir, double T) const;
	FVector EventEnginePosition(const AV::Hazard::Event& E, double T) const;
	double GroundRadiusAt(const AV::DVec3& Dir) const;
	bool CameraFrameLocal(AV::DVec3& Out, FVector* OutEngine) const;
	void CollectOverlay(TArray<FString>& Lines) const;

	// Body
	FName ActiveBody;
	bool bBodyDirty = true;
	TSharedPtr<const AV::Hazard::BodyProfile, ESPMode::ThreadSafe> Profile;
	FString ClimateClass;
	TWeakObjectPtr<UObject> SurfaceObject;

	// Events
	std::vector<AV::Hazard::Event> Collected;
	std::vector<AV::Hazard::Event> Forced; // AV.Hazards.Trigger
	std::vector<AV::Hazard::Event> Events; // Collected + Forced
	UE::Tasks::TTask<TSharedPtr<std::vector<AV::Hazard::Event>, ESPMode::ThreadSafe>> CollectJob;
	bool bCollectInFlight = false;
	double CollectedFrom = -1.0e30, CollectedTo = -1.0e30;
	double NextCollectRealSeconds = 0.0;
	double LastCollectMs = 0.0;
	uint64 ForcedCounter = 0;

	// Camera
	FAVHazardSample CameraSample;
	AV::Hazard::PointState CameraState;
	double LastUniversalTime = -1.0;
	double NextLocalRealSeconds = 0.0;
	double NextGroundCheckSeconds = 0.0;
	double CachedGroundRadius = 0.0;
	/** 1 on the ground, 0 above 300 m (only the ground shakes). */
	float OnGround01 = 1.0f;
	AV::DVec3 GroundCheckDir{0, 0, 1};
	/** Phase announced per event id: 0 none, 1 warning, 2 onset. */
	TMap<uint64, uint8> Announced;
	int32 ImpactsSeen = 0;
	int32 EventsPublished = 0;

	// Visuals
	UPROPERTY(Transient) TObjectPtr<UAVHazardCameraModifier> ShakeModifier = nullptr;
	UPROPERTY(Transient) TObjectPtr<AActor> VisualActor = nullptr;
	UPROPERTY(Transient) TObjectPtr<UProceduralMeshComponent> MeteorMesh = nullptr;
	UPROPERTY(Transient) TObjectPtr<UMaterialInstanceDynamic> MeteorMID = nullptr;
	UPROPERTY(Transient) TArray<TObjectPtr<UPointLightComponent>> LavaLights;
	UPROPERTY(Transient) TObjectPtr<UPointLightComponent> FlashLight = nullptr;

	struct FStreak
	{
		FVector Start;     // engine position at birth
		FVector Velocity;  // engine units per second
		float Age = 0.0f;
		float Life = 0.6f;
		float Brightness = 1.0f;
		float LengthUU = 0.0f;
	};
	TArray<FStreak> Streaks;
	FVector ShowerRadiant = FVector::UpVector;
	float FlashLeft = 0.0f;
	float FlashPeak = 0.0f;
	FRandomStream VisualRng{0x3E7E0};
	int32 StreaksBorn = 0;

	// Volumes (their own actor: the meteor actor follows the camera every frame)
	UPROPERTY(Transient) TObjectPtr<AActor> VolumeActor = nullptr;
	UPROPERTY(Transient) TObjectPtr<UProceduralMeshComponent> VolumeMesh = nullptr;
	UPROPERTY(Transient) TObjectPtr<UMaterialInstanceDynamic> VolumeMID = nullptr;
	AV::DVec3 VolumeAnchor{0, 0, 0};   // frame-local origin of the volume vertices
	double NextVolumeBuildSeconds = 0.0;
	int32 VolumesDrawn = 0;
	FString VolumeLines;
	TArray<FAVHazardMarker> VolumeMarkers; // where each pick is (GetHazardVisuals().Markers)
	FLinearColor BodyDustColor = FLinearColor(0.75f, 0.55f, 0.35f);
	FLinearColor CloudVolumeParams[MaxCloudVolumes * 4];
	double CloudVolumeTopM = 0.0;
	double QuietUntil = -1.0;
	int32 CloudVolumesDrawn = 0;

	FDelegateHandle OverlayHandle;
	FAVEventHandle HandoffHandle;
	FAVEventHandle ServiceHandle;
};
