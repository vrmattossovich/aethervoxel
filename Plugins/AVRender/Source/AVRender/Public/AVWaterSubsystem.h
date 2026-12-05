// Copyright AetherVoxel. All rights reserved.
//
// UAVWaterSubsystem — the ocean and lakes of the active body (IAVPlanetSurface).
//
//   Ocean  one camera-centred sphere cap at sea level (AV::Render::OceanParams), rebuilt when the
//          camera has moved a few inner-ring spacings or changed altitude by 30%. Terrain above
//          sea level hides it by depth, so coastlines come from the voxel mesh for free.
//   Lakes  queried on a worker (IAVPlanetSurface::GetLakes) around the camera with a radius that
//          grows with altitude, one small cap per lake at its own level, kept by lake id.
//
// Components are attached to one actor, so floating-origin rebases move them with everything
// else; positions are recomputed from frame-local metres on every rebuild.

#pragma once

#include "CoreMinimal.h"
#include "Subsystems/WorldSubsystem.h"
#include "Pure/AVMath.h"
#include "Events/AVEventBus.h"
#include "Contracts/AVPlanetSurface.h"
#include "Tasks/Task.h"
#include "AVWaterSubsystem.generated.h"

class UProceduralMeshComponent;
class UMaterialInterface;

UCLASS()
class AVRENDER_API UAVWaterSubsystem final : public UTickableWorldSubsystem
{
	GENERATED_BODY()

public:
	virtual void Initialize(FSubsystemCollectionBase& Collection) override;
	virtual void Deinitialize() override;
	virtual void OnWorldBeginPlay(UWorld& InWorld) override;
	virtual void Tick(float DeltaTime) override;
	virtual TStatId GetStatId() const override;

	int32 GetLakeCount() const { return Lakes.Num(); }

protected:
	virtual bool DoesSupportWorldType(const EWorldType::Type WorldType) const override;

private:
	struct FLakeEntry
	{
		FAVWaterBody Body;
		TObjectPtr<UProceduralMeshComponent> Component = nullptr;
	};

	bool CameraFrameLocal(AV::DVec3& Out) const;
	void ResetBody();
	void UpdateOcean(const AV::DVec3& Cam);
	void UpdateLakes(const AV::DVec3& Cam);
	UProceduralMeshComponent* NewWaterComponent(const TCHAR* Name);
	void UploadCap(UProceduralMeshComponent* Component, const struct FAVCapUpload& Mesh, UMaterialInterface* Material);
	UMaterialInterface* LoadMaterial(const TSoftObjectPtr<UMaterialInterface>& Path, const TCHAR* What);
	void CollectOverlay(TArray<FString>& Lines) const;

	FName ActiveBody;
	UPROPERTY() TObjectPtr<UObject> SurfaceObject;
	const IAVPlanetSurface* Surface = nullptr;
	UPROPERTY() TObjectPtr<AActor> WaterActor;
	UPROPERTY() TObjectPtr<UProceduralMeshComponent> Ocean;
	UPROPERTY() TObjectPtr<UMaterialInterface> WaterMaterial;
	UPROPERTY() TObjectPtr<UMaterialInterface> IceMaterial;
	UPROPERTY() TArray<TObjectPtr<UProceduralMeshComponent>> LakePool;
	TMap<uint64, FLakeEntry> Lakes;

	double SeaRadius = 0.0;
	bool bHasOcean = false;
	AV::DVec3 OceanBuiltAt;
	double OceanBuiltSpacing = 0.0;
	AV::DVec3 OceanOrigin;
	bool bOceanBuilt = false;

	// Lake queries run on a worker; the surface object stays referenced until they finish.
	UE::Tasks::TTask<TArray<FAVWaterBody>> LakeQuery;
	bool bLakeQueryInFlight = false;
	AV::DVec3 LakesQueriedAt;
	double LakesQueryRadius = 0.0;
	bool bLakesQueried = false;

	FDelegateHandle OverlayHandle;
	FAVEventHandle HandoffHandle;
	FAVEventHandle RebaseHandle;
	FAVEventHandle ServiceHandle;
	bool bResetRequested = true;
	double LastOceanBuildMs = 0.0;
};
