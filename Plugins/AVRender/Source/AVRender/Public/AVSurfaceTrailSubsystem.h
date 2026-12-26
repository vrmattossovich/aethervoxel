// Copyright AetherVoxel. All rights reserved.
//
// UAVSurfaceTrailSubsystem — footprints, wheel tracks, gear ruts and scour in snow and sand, and
// trampled grass, for the active body. Implements IAVSurfaceTrails (AVCore) for AVPlayer/AVFlight.
//
// Data flow (see Pure/AVSurfaceTrails.h for the model and Docs/Trails.md for the design)
//   contacts --> Trails::Stamp (depth from the terrain material under the contact + fresh snow)
//            --> per-body log (frame-local, survives walking away and coming back this session)
//            --> 3 camera-following toroidal cascades (2.5 cm / 12.5 cm / 50 cm, 1024^2 RGBA32F)
//            --> dirty rectangles uploaded into RT_AVTrail0..2 (render target assets the materials sample)
//   weather   --> snow / sand fill clocks (MPC_AVSky.TrailClock): tracks fill in by themselves
//   live      --> pushers and wash sources (MPC_AVSky.TrailPusher*, TrailWash*) for grass bending
//
// The terrain (M_AVTerrain) and every grass material read the same textures and MPC parameters
// through MF_AVTrailSample / MF_AVGrassInteraction (Tools/Editor/av_setup_trails.py), so third-party
// grass only needs that one function in its World Position Offset.
//
// Cost: game thread ~0.05 ms per frame walking (a footprint is ~500 texels), uploads a few KB;
// a window scroll re-rasterises one strip (log scan + ~64 rows); a re-anchor (every km) rebuilds
// all three cascades (~2-6 ms, once).

#pragma once

#include "CoreMinimal.h"
#include "Subsystems/WorldSubsystem.h"
#include "Contracts/AVSurfaceTrails.h"
#include "Pure/AVSurfaceTrails.h"
#include "AVSurfaceTrailSubsystem.generated.h"

class UTextureRenderTarget2D;
class UMaterialParameterCollection;

UCLASS()
class AVRENDER_API UAVSurfaceTrailSubsystem final : public UTickableWorldSubsystem, public IAVSurfaceTrails
{
	GENERATED_BODY()

public:
	virtual void Initialize(FSubsystemCollectionBase& Collection) override;
	virtual void Deinitialize() override;
	virtual void OnWorldBeginPlay(UWorld& InWorld) override;
	virtual void Tick(float DeltaTime) override;
	virtual TStatId GetStatId() const override;

	// IAVSurfaceTrails
	virtual void AddContact(const FAVSurfaceContact& Contact) override;
	virtual void SetWashSource(uint64 Key, const FVector& GroundPosition, const FVector& Direction, float RadiusM, float SpeedMs) override;
	virtual void SetPusher(uint64 Key, const FVector& Position, float RadiusM) override;
	virtual FAVGroundSoftness QueryGround(const FVector& EnginePosition) const override;
	virtual FAVSurfaceTrailStats GetStats() const override;

	/** Debug: stamp a walk loop of footprints and a wheel track in front of the camera. */
	void StampTestPattern();
	/** Debug: log assets, window, CPU and read-back GPU texels and MPC values (AV.Trails.Check). */
	void LogCheck();
	/** Debug: forget every trace on the active body. */
	void ClearActive();

	int32 GetStampCount() const;

protected:
	virtual bool DoesSupportWorldType(const EWorldType::Type WorldType) const override;

private:
	struct FBodyTrails
	{
		TUniquePtr<AV::Render::Trails::Field> Field;
		AV::Render::Trails::Clocks Clocks;
	};

	struct FTrack
	{
		AV::DVec3 Last;   // frame-local m
		double Time = 0.0; // trail clock time
	};

	struct FWash
	{
		FVector Ground = FVector::ZeroVector; // engine cm
		FVector Direction = FVector::ZeroVector;
		float Radius = 1.0f;
		float Speed = 0.0f;
		double Expire = 0.0;
		double NextScour = 0.0;
		// One dish per wash, deepened in place while the wash stays over it (not a stamp a second).
		uint64 ScourSerial = 0;
		AV::DVec3 ScourCentre;
		double ScourSeconds = 0.0;
	};

	struct FPusher
	{
		FVector Position = FVector::ZeroVector;
		float Radius = 0.5f;
		double Expire = 0.0;
	};

	bool ResolveAssets();
	FBodyTrails* ActiveTrails();
	const FBodyTrails* ActiveTrails() const;
	void UpdateBody();
	void UpdateClocks(float DeltaTime);
	void UpdateLive(double Now);
	void Upload();
	void WriteParameters();
	void CollectOverlay(TArray<FString>& Lines) const;

	/** Terrain material id under a frame-local point (cached on a 1 m grid). */
	uint8 MaterialAt(const AV::DVec3& FrameLocal, const AV::DVec3& Up) const;
	AV::Render::Trails::MaterialResponse GroundAt(const AV::DVec3& FrameLocal, const AV::DVec3& Up) const;
	void AddStamp(const AV::Render::Trails::ContactParams& P, const AV::Render::Trails::MaterialResponse& Ground);

	UPROPERTY() TObjectPtr<UTextureRenderTarget2D> Targets[3];
	/** Dirty bands still to upload, per cascade (budgeted per frame). */
	TArray<AV::Render::Trails::Rect> UploadQueue[3];
	UPROPERTY() TObjectPtr<UMaterialParameterCollection> Parameters;

	TMap<FName, FBodyTrails> Bodies;
	FName ActiveBody;
	TMap<uint64, FTrack> Tracks;
	TMap<uint64, FTrack> LegTracks; // the last print of each foot
	TMap<uint64, FWash> Washes;
	TMap<uint64, FPusher> Pushers;
	mutable TMap<FIntVector, uint8> MaterialCache;

	bool bAssetsResolved = false;
	bool bAssetsOk = false;
	bool bWarnedAssets = false;
	FVector CameraEngine = FVector::ZeroVector;
	float SnowCover = 0.0f;
	float LocalSnowDepth = 0.0f; // m of loose snow under the camera, fresh or a snowfield (last frame)
	FVector DriftDirection = FVector::ZeroVector; // engine axes, slow (minutes) low-pass of the surface wind
	FVector RippleDirection = FVector::ZeroVector; // what the ripples follow: held until the wind has really turned
	float RippleShow = 0.0f;                       // 0..1, ripples fade out and back in around a change
	float DriftSpeed = 0.0f;

	// Stats
	int64 UploadBytesFrame = 0;
	double LastTickMs = 0.0;
	double LastRebuildMs = 0.0;
	double FollowMs = 0.0;   // this frame: window follow + amortised rebuild step
	double NextPrune = 0.0;

	AV::DVec3 GroundQueryAt;
	double GroundHeight = 0.0;
	bool bGroundValid = false;

	FDelegateHandle OverlayHandle;
};
