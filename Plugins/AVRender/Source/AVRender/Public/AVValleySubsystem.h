// Copyright AetherVoxel. All rights reserved.
//
// UAVValleySubsystem — the moving water and the mist of alpine valleys (IAVPlanetSurface::GetValleys).
//
// Each valley near the camera gets one mesh for its stream and falls (Pure/AVFallingWater.h, M_AVWaterfall), one
// local fog volume over its lake that thickens towards dawn, and a small one where each fall lands. The lakes
// themselves belong to UAVWaterSubsystem, the roar to AVAudio.

#pragma once

#include "CoreMinimal.h"
#include "Contracts/AVPlanetSurface.h"
#include "Pure/AVFallingWater.h"
#include "Subsystems/WorldSubsystem.h"
#include "Tasks/Task.h"
#include "AVValleySubsystem.generated.h"

class ULocalFogVolumeComponent;
class UMaterialInstanceDynamic;
class UProceduralMeshComponent;

UCLASS()
class AVRENDER_API UAVValleySubsystem final : public UTickableWorldSubsystem
{
	GENERATED_BODY()

public:
	virtual void Initialize(FSubsystemCollectionBase& Collection) override;
	virtual void OnWorldBeginPlay(UWorld& InWorld) override;
	virtual void Deinitialize() override;
	virtual void Tick(float DeltaTime) override;
	virtual TStatId GetStatId() const override;

protected:
	virtual bool DoesSupportWorldType(const EWorldType::Type WorldType) const override;

private:
	/** A valley as the worker prepares it. */
	struct FBuilt
	{
		FAVValley Valley;
		AV::Render::Falls::Mesh Mesh; // metres from the lake's centre
		std::vector<AV::Render::Falls::Foot> Feet;
	};
	struct FShown
	{
		uint64 Id = 0;
		AV::DVec3 Lake;        // frame-local m, on the water
		double LakeRadius = 0.0;
		std::vector<AV::Render::Falls::Foot> Feet; // from Lake
		TWeakObjectPtr<UProceduralMeshComponent> Water;
		TWeakObjectPtr<ULocalFogVolumeComponent> Mist;
		TArray<TWeakObjectPtr<ULocalFogVolumeComponent>> Spray;
	};

	static TArray<FBuilt> Build(const IAVPlanetSurface* Surface, const FVector3d& At, const TArray<uint64>& Known);
	void Show(const FBuilt& Built);
	void Remove(FShown& Shown);
	void Clear();
	void UpdateMist(const AV::DVec3& Camera);
	void WaitForQuery();
	ULocalFogVolumeComponent* MakeFog(const AV::DVec3& Up);
	void CollectOverlay(TArray<FString>& Lines) const;

	UPROPERTY(Transient) TObjectPtr<AActor> Actor = nullptr;
	UPROPERTY(Transient) TObjectPtr<UMaterialInstanceDynamic> Material = nullptr;
	bool bMaterialMissing = false;

	TArray<FShown> Valleys;
	UE::Tasks::TTask<TArray<FBuilt>> Query;
	bool bQueryInFlight = false;
	bool bAsked = false;
	AV::DVec3 AskedAt;
	FName Body;
	double NextMist = 0.0;
	double Mist = 0.0; // 0..1
	FDelegateHandle OverlayHandle;
};
