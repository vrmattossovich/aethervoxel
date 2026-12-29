// Copyright AetherVoxel. All rights reserved.
//
// UAVValleySubsystem — the moving water and the mist of alpine valleys (IAVPlanetSurface::GetValleys).
//
// Each valley near the camera gets one mesh for its stream, pools and falls (Pure/AVRiverMesh.h, AVFallingWater.h;
// M_AVRiver, M_AVWaterfall), a layer of mist over its lake that thickens towards dawn (M_AVValleyMist) and spray where each
// fall lands (M_AVFallSpray). These two are boxes whose material walks the ray through them (av_vapour_hlsl.py); the shadow
// of the mountains on them comes from the ground itself (Pure/AVVapour.h). Within some 70 m a fall is thousands of clumps of
// torn water (Pure/AVFallDrops.h, M_AVFallDrops). The lakes belong to UAVWaterSubsystem, the roar to AVAudio.

#pragma once

#include "CoreMinimal.h"
#include "Contracts/AVPlanetSurface.h"
#include "Pure/AVRiverMesh.h"
#include "Pure/AVVapour.h"
#include "Subsystems/WorldSubsystem.h"
#include "Tasks/Task.h"
#include "AVValleySubsystem.generated.h"

class UMaterialInstanceDynamic;
class UMaterialInterface;
class UPointLightComponent;
class UProceduralMeshComponent;
class UTexture2D;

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
		AV::Render::River::Water Water; // metres from the lake's centre
	};
	/** A box of mist or spray. */
	struct FVapour
	{
		TWeakObjectPtr<UProceduralMeshComponent> Box;
		TWeakObjectPtr<UMaterialInstanceDynamic> Material; // kept by the box
		AV::DVec3 At; // m from Lake
	};
	/** How high the land stands against the sky towards the sun, as tangents. */
	struct FHorizon
	{
		uint64 Id = 0;
		AV::DVec3 Way;       // the sun's level direction it holds for
		TArray<float> Lake;  // Vapour::ShadeCells squared, along the axis first
		TArray<FVector3f> Feet; // at the pool, at the top of the spray, at the lip
	};
	struct FShown
	{
		uint64 Id = 0;
		AV::DVec3 Lake;        // frame-local m, on the water
		double LakeRadius = 0.0;
		std::vector<AV::Render::Falls::Foot> Feet; // from Lake
		TWeakObjectPtr<UProceduralMeshComponent> Water;
		AV::DVec3 Up, Axis;
		FVapour Mist;
		TWeakObjectPtr<UTexture2D> ShadeMap; // kept by the mist's material
		TArray<FVapour> Spray;               // one per foot
		TArray<FVapour> Falling;             // one per foot: clumps of torn water, from close by
		TArray<TWeakObjectPtr<UPointLightComponent>> Glow; // one per foot: what the white water throws on the rock around it
		FHorizon Horizon;
		TArray<uint8> Shade;                 // what the map holds
	};

	static TArray<FBuilt> Build(const IAVPlanetSurface* Surface, const FVector3d& At, const TArray<uint64>& Known, int32 Layers);
	void Show(const FBuilt& Built);
	void Remove(FShown& Shown);
	void Clear();
	static FHorizon FindHorizon(const IAVPlanetSurface* Surface, uint64 Id, const AV::DVec3& Lake, const AV::DVec3& Axis, double LakeRadius,
		const std::vector<AV::Render::Falls::Foot>& Feet, const AV::DVec3& Sun);
	void UpdateVapour(const IAVPlanetSurface* Surface, const AV::DVec3& Camera);
	void WaitForQuery();
	UMaterialInterface* LoadVapour(const TSoftObjectPtr<UMaterialInterface>& From);
	FVapour MakeVapour(UMaterialInterface* From, const AV::DVec3& At, const AV::DVec3& Lo, const AV::DVec3& Hi, const AV::DVec3& AxisX, const AV::DVec3& Up);
	FVapour MakeDrops(UMaterialInterface* From, const AV::Render::Falls::Foot& Foot, const AV::DVec3& Up);
	/** The vapour's and the streams' noise, made once. */
	UTexture2D* GetNoise();
	UPointLightComponent* MakeGlow(const AV::Render::Falls::Foot& Foot);
	void CollectOverlay(TArray<FString>& Lines) const;

	UPROPERTY(Transient) TObjectPtr<AActor> Actor = nullptr;
	UPROPERTY(Transient) TObjectPtr<UMaterialInstanceDynamic> Material = nullptr;
	UPROPERTY(Transient) TObjectPtr<UMaterialInterface> MistMaterial = nullptr;
	UPROPERTY(Transient) TObjectPtr<UMaterialInterface> SprayMaterial = nullptr;
	UPROPERTY(Transient) TObjectPtr<UMaterialInterface> DropsMaterial = nullptr;
	UPROPERTY(Transient) TObjectPtr<UTexture2D> Noise = nullptr;
	bool bMaterialMissing = false;
	bool bVapourTried = false;

	TArray<FShown> Valleys;
	UE::Tasks::TTask<TArray<FBuilt>> Query;
	bool bQueryInFlight = false;
	UE::Tasks::TTask<FHorizon> HorizonQuery;
	bool bHorizonInFlight = false;
	bool bAsked = false;
	AV::DVec3 AskedAt;
	FName Body;
	double NextMist = 0.0;
	double Mist = 0.0; // 0..1
	FDelegateHandle OverlayHandle;
};
