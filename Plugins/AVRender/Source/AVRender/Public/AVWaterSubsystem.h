// Copyright AetherVoxel. All rights reserved.
//
// UAVWaterSubsystem — the ocean and lakes of the active body (IAVPlanetSurface), and the water
// everyone else feels (IAVWaterQuery).
//
//   Ocean      one camera-centred sphere cap at sea level (AV::Render::OceanParams), rebuilt when
//              the camera has moved ten inner-ring spacings or changed altitude by 30%. Terrain
//              above sea level hides it by depth, so coastlines come from the voxel mesh for free.
//   Lakes      queried on a worker (IAVPlanetSurface::GetLakes) around the camera with a radius
//              that grows with altitude, one small cap per lake at its own level, kept by lake id.
//              Frozen lakes are ice with collision (you walk on them). Lakes of a terrain map are not
//              round: they come as square sheets (FAVWaterSheet), drawn a few per frame.
//   Waves      AV::Water::SampleWaves: the material displaces the surface (WPO) and shades it with
//              the same six waves the physics samples, so swimmers ride the crests you see. The
//              sea state follows the wind at the camera (IAVEnvironmentQuery), lakes are calmer.
//   Ripples    AV::Water::RippleField, 192 x 192 cells of 25 cm around the camera in the tangent
//              plane, uploaded each frame as an RGBA16F texture (height, slope x/y, foam): every
//              pawn that cuts the surface leaves rings, wakes and foam; spray falling back adds more.
//   Spray      AV::Water::SprayPool droplets on an instanced mesh; splashes publish
//              FAVWaterSplashEvent for audio.
//   Underwater an unbound post-process (M_AVUnderwater) while the camera is near or below the
//              surface: Beer-Lambert absorption and in-scatter, depth darkening, Snell's window and
//              total internal reflection seen from below, caustics on the bed, light shafts, the
//              meniscus line when half in, and drops running off the visor after surfacing.
//
// Components are attached to one actor, so floating-origin rebases move them with everything
// else; positions are recomputed from frame-local metres on every rebuild.
//
// Console: AV.Water.Enable, AV.Water.Lakes, AV.Water.LakeSearchKm, AV.Water.Ripples,
//          AV.Water.Spray, AV.Water.Underwater, AV.Water.ForceChop, AV.Water.Splash <size m> <speed>.

#pragma once

#include "CoreMinimal.h"
#include "Subsystems/WorldSubsystem.h"
#include "Pure/AVMath.h"
#include "Pure/AVInlandWater.h"
#include "Pure/AVWater.h"
#include "Pure/AVWaterMesh.h"
#include "Events/AVEventBus.h"
#include "Contracts/AVPlanetSurface.h"
#include "Contracts/AVWaterQuery.h"
#include "Tasks/Task.h"
#include <atomic>
#include "AVWaterSubsystem.generated.h"

class APawn;
class APostProcessVolume;
class UInstancedStaticMeshComponent;
class UMaterialInstanceDynamic;
class UMaterialInterface;
class UPrimitiveComponent;
class UProceduralMeshComponent;
class UTexture2D;

UCLASS()
class AVRENDER_API UAVWaterSubsystem final : public UTickableWorldSubsystem, public IAVWaterQuery
{
	GENERATED_BODY()

public:
	static UAVWaterSubsystem* Get(const UObject* WorldContext);

	virtual void Initialize(FSubsystemCollectionBase& Collection) override;
	virtual void Deinitialize() override;
	virtual void OnWorldBeginPlay(UWorld& InWorld) override;
	virtual void Tick(float DeltaTime) override;
	virtual TStatId GetStatId() const override;

	// IAVWaterQuery
	virtual FAVWaterSample QueryWater(const FVector& EnginePosition) const override;
	virtual void DisturbWater(const FVector& EnginePosition, float RadiusM, float DisplacementM, float FoamAmount,
		const FVector& VelocityCmS, float SplashSpeedMs) override;
	virtual FAVWaterSurfaceStats SampleSurfaceStats(const FVector& EnginePosition, float RadiusM) const override;

	int32 GetLakeCount() const { return Lakes.Num(); }
	double GetOceanChop() const { return OceanChop; }

protected:
	virtual bool DoesSupportWorldType(const EWorldType::Type WorldType) const override;

public:
	/** The material of running water, with the light, clock and colour that lakes get (MakeRunningWater). Null without it. */
	UMaterialInterface* GetRiverMaterial();

private:
	struct FLakeEntry
	{
		FAVWaterBody Body;
		TObjectPtr<UProceduralMeshComponent> Component = nullptr;
	};

	/** Cached IAVPlanetSurface::QuerySurface per ~2 m column (the physics asks every frame). */
	struct FColumn
	{
		int64 Key = MIN_int64;
		FAVSurfacePoint Point;
	};

	/** Last known relation of a pawn to the water (for entry splashes and wakes). */
	struct FPawnWater
	{
		double BottomDepth = -1.0e9; // m, depth of the pawn's lowest point below the surface
		double TopDepth = -1.0e9;
		double LastSeen = 0.0;
	};

	bool CameraFrameLocal(AV::DVec3& Out) const;
	void ResetBody();
public:
	/** One log line with every time-dependent input of the water's look (AV.Water.TraceNow). */
	void TraceState(const FString& Label) const;
private:
	void UpdateOcean(const AV::DVec3& Cam);
	void UpdateLakes(const AV::DVec3& Cam);
	void UpdateSeaState(float DeltaTime);
	void UpdateRipples(float DeltaTime, const AV::DVec3& Cam);
	void UpdatePawns(float DeltaTime);
	void UpdateSpray(float DeltaTime);
	void UpdateUnderwater(float DeltaTime);
	void UpdateReflectionLighting();
	/** From a height: the sky light's blurred reflection instead of Lumen's mirror (AV.Water.SkyReflectionAbove). */
	void UpdateReflectionMode(const AV::DVec3& Cam);
	void RestoreReflectionMode();
	/** AV.Water.Enable: hide or show the ocean, lakes and spray (idempotent, cheap every tick). */
	void SetWaterVisible(bool bVisible);
	void EnsureSprayMesh();
	void WarmSpray();
	bool IsSprayMaterialReady() const;
	void RestoreReflectionLighting();
	void UpdateMaterialParameters();
	UProceduralMeshComponent* NewWaterComponent(const TCHAR* Name);
	/** Place: where the component stands; the vertices are relative to it. */
	void UploadCap(UProceduralMeshComponent* Component, const struct FAVCapUpload& Mesh, UMaterialInterface* Material, bool bCollision, const AV::DVec3& Place);
	UMaterialInterface* LoadMaterial(const TSoftObjectPtr<UMaterialInterface>& Path, const TCHAR* What);
	void CollectOverlay(TArray<FString>& Lines) const;

	const FAVSurfacePoint& Column(const AV::DVec3& Dir) const;
	double ChopFor(EAVWaterKind Kind) const { return Kind == EAVWaterKind::Lake ? LakeChop : OceanChop; }
	/** Frame-local point -> tangent-plane metres of the ripple grid. */
	void RipplePlane(const AV::DVec3& P, double& X, double& Y) const;
	void Splash(const AV::DVec3& SurfacePoint, const AV::DVec3& Up, double ImpactSpeed, double SizeM, const AV::DVec3& Carry, bool bEntering);
	double WorldTime() const;
	/** Texture-space origin for the water material (custom primitive data 8-10, mod 1024 m). */
	static void SetTexOrigin(UPrimitiveComponent* C, const AV::DVec3& FrameLocalM);

	FName ActiveBody;
	UPROPERTY() TObjectPtr<UObject> SurfaceObject;
	const IAVPlanetSurface* Surface = nullptr;
	UPROPERTY() TObjectPtr<AActor> WaterActor;
	UPROPERTY() TObjectPtr<UProceduralMeshComponent> Ocean;
	UPROPERTY() TObjectPtr<UMaterialInterface> WaterMaterial;
	UPROPERTY() TObjectPtr<UMaterialInterface> IceMaterial;
	/** Ocean and lake instances of M_AVWater (each with its own sea state, shared ripples). */
	UPROPERTY() TObjectPtr<UMaterialInstanceDynamic> OceanMID;
	UPROPERTY() TObjectPtr<UMaterialInstanceDynamic> LakeMID;
	UPROPERTY() TObjectPtr<UMaterialInstanceDynamic> PoolMID; // a marsh's dark water
	UPROPERTY() TObjectPtr<UMaterialInstanceDynamic> RiverMID;
	bool bRiverMaterialTried = false;

	/** A lake disc being checked, a few vertices a frame, for spill over lower ground outside its
	 *  basin (Kanpeki round 7: water drawn black over a sea beach). Rebuilt clipped when done. */
	struct FLakeTrim
	{
		uint64 Id = 0;
		AV::Render::SphereCapMesh Mesh;
		std::vector<uint8_t> Keep;
		size_t Next = 0;
		int32 Rejected = 0;
	};
	TArray<FLakeTrim> LakeTrims;
	int32 LakeTrianglesTrimmed = 0;
	void UpdateLakeTrims();
	TMap<uint64, FLakeEntry> Lakes;
	/** What the last search found and isn't drawn yet, the nearest last; then what it no longer found goes. */
	TArray<FAVWaterBody> LakesToBuild;
	TSet<uint64> LakesToKeep;
	bool bLakesToDrop = false;
	void BuildLake(const FAVWaterBody& W);

	double SeaRadius = 0.0;
	/** r.Lumen.HardwareRayTracing.LightingMode before this subsystem changed it; -1 = untouched. */
	int32 SavedLumenLightingMode = -1;
	int32 SavedWaterReflection = -1; // r.Water.SingleLayer.Reflection before we changed it; -1 = untouched
	bool bHasOcean = false;
	AV::DVec3 OceanBuiltAt;
	double OceanBuiltSpacing = 0.0;
	int32 OceanBuiltRings = 0;
	AV::DVec3 OceanOrigin; // where the component stands; the grid moves within it
	AV::DVec3 OceanPole;   // the grid's centre
	bool bOceanBuilt = false;

	// Lake queries run on a worker; the surface object stays referenced until they finish.
	UE::Tasks::TTask<TArray<FAVWaterBody>> LakeQuery;
	bool bLakeQueryInFlight = false;
	AV::DVec3 LakesQueriedAt;
	double LakesQueryRadius = 0.0;
	bool bLakesQueried = false;
	// Pools of marshes: many, small, so only those near the camera are drawn, and asked for more often than the lakes.
	TArray<FAVWaterBody> FoundLakes;
	UE::Tasks::TTask<TArray<FAVWaterBody>> PoolQuery;
	bool bPoolQueryInFlight = false;
	AV::DVec3 PoolsQueriedAt;
	float PoolsQueriedWith = -1.0f; // the search radius they were found with
	bool bPoolsQueried = false;
	TArray<FAVWaterBody> FoundPools;

	/** Where the sea's sheet is only a pond (Pure/AVInlandWater.h): made on a worker, read by the material and the underwater view. */
	void UpdateInland(const AV::DVec3& Cam);
	void DropInland();
	/** 0 (open sea) to 1 (lake water) at a frame-local point under or on this kind of water. */
	double LakeShare(const AV::DVec3& P, EAVWaterKind Kind) const;
	AV::Water::InlandMap Inland;
	UE::Tasks::TTask<AV::Water::InlandMap> InlandQuery;
	bool bInlandInFlight = false;
	TSharedPtr<std::atomic<bool>> InlandCancel;
	UPROPERTY() TObjectPtr<UTexture2D> InlandTexture;

	// Sea state (smoothed: seas build and fall over tens of seconds).
	double OceanChop = 0.25;
	double LakeChop = 0.25 * AV::Water::LakeChopScale;
	double WindAtCamera = 0.0;                 // m/s, on the water under the camera
	AV::DVec3 WindWay{1, 0, 0};                // the way it blows, frame-local, smoothed; not a unit while it turns

	mutable FColumn Columns[16];
	mutable int32 NextColumn = 0;

	// Ripples
	AV::Water::RippleField Ripples;
	AV::DVec3 RippleAnchor;    // frame-local metres, on the water sphere
	AV::DVec3 RippleAxisX;     // frame-local unit tangents
	AV::DVec3 RippleAxisY;
	bool bRippleAnchored = false;
	bool bRippleDirty = false;
	/** Water depth under the eye (m), for the ripple caustics' lens estimate. */
	double RippleBedDepth = 1.0;
	/** Direct sun's share of the light on the water at the last material update (trace line). */
	float LastCausticSun = 0.0f;
	UPROPERTY() TObjectPtr<UTexture2D> RippleTexture;
	TArray<FFloat16Color> RippleTexels;

	// Spray
	AV::Water::SprayPool Spray;
	std::vector<AV::Water::DropletImpact> SprayImpacts;
	UPROPERTY() TObjectPtr<UProceduralMeshComponent> SprayMesh;
	UPROPERTY() TObjectPtr<UMaterialInterface> SprayMaterialRef;
	TArray<FVector> SprayVerts;
	TArray<FColor> SprayColors;
	int32 SprayQuadCapacity = 0;
	FVector SprayAnchor = FVector::ZeroVector; // engine position the spray quads are relative to (fixed per burst)
	bool bWaterHidden = false;
	bool bLakesHidden = false;
	bool bSprayAnchored = false;
	int32 SprayWarmFrames = 0;
	int32 SprayWarmExtra = 0;   // frames the spray material has been pre-drawn (WarmSpray)
	double SeaDistanceM = 1.0e9; // camera height above the mean sea, metres
	/** Surface columns under the spray, ~2 m cells; kept apart from Columns so a splash can't
	 *  evict the player's and audio's cached columns (Kanpeki: beach splash 56 fps). */
	TMap<int64, FAVSurfacePoint> SprayColumns;
	int32 SprayColumnQueries = 0;

	// Pawns cutting the surface
	TMap<TWeakObjectPtr<APawn>, FPawnWater> PawnWater;

	// Underwater view
	UPROPERTY() TObjectPtr<APostProcessVolume> UnderwaterVolume;
	UPROPERTY() TObjectPtr<UMaterialInstanceDynamic> UnderwaterMID;
	float WetVisor = 0.0f;
	bool bCameraWasUnder = false;
	float LogFramesLeft = 0.0f;
	double CameraDepth = -1.0e9;
	// Kept for AV.Water.TraceNow (the dark-sea hunt): last underwater post-process inputs.
	double LastMeanDepth = -1.0e9;
	float LastSunLum = 0.0f;
	float LastSkyLum = 0.0f;
	float LastDaylight = 0.0f;
	int32 OceanBuilds = 0;

	FDelegateHandle OverlayHandle;
	FDelegateHandle PostActorTickHandle;
	void OnPostActorTick(UWorld* InWorld, ELevelTick TickType, float DeltaTime);
	FAVEventHandle HandoffHandle;
	FAVEventHandle RebaseHandle;
	FAVEventHandle ServiceHandle;
	bool bResetRequested = true;
	bool bServiceRegistered = false;
	double LastOceanBuildMs = 0.0;
	/** Ocean texture space (AV.Water.TexOriginFromBounds): its bounds centre, frame-local, the
	 *  mesh origin minus that centre (the old texture-space error), and which one CPD 8-10 hold. */
	AV::DVec3 OceanBoundsCentre;
	AV::DVec3 OceanOldTexShift;
	bool bOceanTexFromBounds = true;
	double LastRippleMs = 0.0;
	int32 SplashCount = 0;
};
