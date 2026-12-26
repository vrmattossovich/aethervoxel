// Copyright AetherVoxel. All rights reserved.
//
// UAVBlowingSnowSubsystem — loose snow streaming over the ground in the wind (Pure/AVSnow.h, Docs/Snow.md).
//
// Four upright bands stand around the camera on the terrain (M_AVBlowingSnow lifts each one onto a smooth curve
// through sampled ground heights), and the terrain material draws the same streaks on the ground out to 140 m.
// Both read MPC_AVSky.SnowWind and SnowStream. The pattern is fixed to the world and carried by the wind: the
// stream offset adds up the camera's own movement and takes away the wind's.

#pragma once

#include "CoreMinimal.h"
#include "Subsystems/WorldSubsystem.h"
#include "Pure/AVMath.h"
#include "Pure/AVSnow.h"
#include "AVBlowingSnowSubsystem.generated.h"

class UMaterialInstanceDynamic;
class UMaterialParameterCollection;
class UProceduralMeshComponent;

UCLASS()
class AVRENDER_API UAVBlowingSnowSubsystem final : public UTickableWorldSubsystem
{
	GENERATED_BODY()

public:
	virtual void Initialize(FSubsystemCollectionBase& Collection) override;
	virtual void OnWorldBeginPlay(UWorld& InWorld) override;
	virtual void Deinitialize() override;
	virtual void Tick(float DeltaTime) override;
	virtual TStatId GetStatId() const override;

	/** Drifting snow at the camera now, 0..1. */
	float GetAmount() const { return Amount; }

protected:
	virtual bool DoesSupportWorldType(const EWorldType::Type WorldType) const override;

private:
	static constexpr int32 NumRings = 4;

	bool EnsureActor();
	void Hide();
	/** Measure a few ground heights around the camera (all of them within eight frames). */
	void SampleGround(const FVector& Camera, const FVector& Up, const FVector& Downwind, const FVector& Across, double CameraRadius, float DeltaTime);
	void WriteParameters(const FVector& Downwind, double WindMs) const;
	void CollectOverlay(TArray<FString>& Lines) const;

	UPROPERTY(Transient) TObjectPtr<AActor> Actor = nullptr;
	UPROPERTY(Transient) TObjectPtr<UProceduralMeshComponent> Mesh = nullptr;
	UPROPERTY(Transient) TObjectPtr<UMaterialInstanceDynamic> Material = nullptr;
	UPROPERTY(Transient) TObjectPtr<UMaterialParameterCollection> Parameters = nullptr;
	bool bMaterialMissing = false;

	FName Body;
	AV::DVec3 LastCamera;       // frame-local m
	bool bHaveCamera = false;
	double StreamAlong = 0.0, StreamAcross = 0.0; // m, wrapped
	float Amount = 0.0f;
	float SnowDepth = 0.0f;     // m of loose snow under the camera
	double NextGroundCheck = 0.0;

	double Heights[NumRings][AV::Render::Snow::RingSamples] = {}; // m from the planet's centre, so a jump does not move them
	AV::Render::Snow::RingProfile Profiles[NumRings];
	int32 NextSample = 0;
	bool bGroundKnown = false;

	FDelegateHandle OverlayHandle;
};
