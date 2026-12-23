// Copyright AetherVoxel. All rights reserved.
//
// UAVSeaLifeSubsystem — the animals of the sea around the camera, and the meshes of its plants.
//
// Per frame
//   1. Near open water a worker samples the sea bed around the camera (64 x 64 x 4 m) from the body's
//      IAVPlanetSurface: depth, temperature, reef and kelp cover. The simulation frame moves with it.
//   2. AV::Life::Sim (Pure/AVSeaLifeSim.h) brings in the groups that live here (hashed from planet
//      cells and the world's fauna list) and moves them.
//   3. Each species draws through three instanced meshes, one per level of detail; an animal moves
//      between them by distance. Previous transforms are supplied, so motion blur and TSR see fish
//      move. The swimming itself is vertex animation in M_AVFish, driven by per-instance data.
//
// Away from water nothing runs. Everything drawn is generated in code; the materials come from
// Tools/Editor/av_setup_sealife.py (a plain engine material stands in when they are missing).

#pragma once

#include "CoreMinimal.h"
#include "Subsystems/WorldSubsystem.h"
#include "Contracts/AVPlanetSurface.h"
#include "Contracts/AVVegetationMeshes.h"
#include "Events/AVCoreEvents.h"
#include "Events/AVEventBus.h"
#include "Pure/AVSeaLifeSim.h"
#include "Tasks/Task.h"
#include "AVSeaLifeSubsystem.generated.h"

class AActor;
class UInstancedStaticMeshComponent;
class UMaterialInstanceDynamic;
class UMaterialInterface;
class UStaticMesh;

/** Everything one species needs to be drawn. */
USTRUCT()
struct FAVSeaSpeciesVisual
{
	GENERATED_BODY()

	static constexpr int32 NumLods = 3;

	UPROPERTY() TObjectPtr<UMaterialInstanceDynamic> Material;
	UPROPERTY() TArray<TObjectPtr<UStaticMesh>> Meshes;                       // by LOD
	UPROPERTY() TArray<TObjectPtr<UInstancedStaticMeshComponent>> Components; // by LOD

	// Rebuilt every frame, by LOD.
	TArray<FTransform> Current[NumLods];
	TArray<FTransform> Previous[NumLods];
	TArray<float> Data[NumLods];
	int32 Capacity[NumLods] = {0, 0, 0};
	int32 Drawn[NumLods] = {0, 0, 0}; // animals, without the hidden spares
	float FacingDot = 0.0f;           // running mean of nose direction . direction travelled (1 = right)
};

/** Sea bed samples made on a worker, with the frame they are expressed in. */
struct FAVSeaBedSample
{
	AV::Life::Anchor Frame;
	AV::Life::BedField Field;
	double Milliseconds = 0.0;
	int32 WetNodes = 0;
};

UCLASS()
class AVLIFE_API UAVSeaLifeSubsystem final : public UTickableWorldSubsystem, public IAVVegetationMeshProvider
{
	GENERATED_BODY()

public:
	virtual void Initialize(FSubsystemCollectionBase& Collection) override;
	virtual void Deinitialize() override;
	virtual void OnWorldBeginPlay(UWorld& InWorld) override;
	virtual void Tick(float DeltaTime) override;
	virtual TStatId GetStatId() const override;

	// IAVVegetationMeshProvider
	virtual bool GetVegetationMeshes(const FAVVegetationType& Type, FAVVegetationMeshSet& Out) override;

	/** AV.Sea.Spawn: a group in front of the camera that stays until AV.Sea.Clear. */
	bool SpawnInView(const FString& SpeciesName, double DistanceM, int32 Count);
	/** Removes every animal; the residents come back at the next population pass. */
	void ClearAnimals();
	/** AV.Sea.Report: what lives here and what it costs. */
	void Report() const;

protected:
	virtual bool DoesSupportWorldType(const EWorldType::Type WorldType) const override;

private:
	void ResetBody();
	void WaitForBed();
	void CollectOverlay(TArray<FString>& Lines) const;
	bool CameraFrameLocal(AV::DVec3& OutPosition, FVector& OutForward) const;
	void UpdateBed(const AV::DVec3& Camera);
	AV::Life::Diver FindDiver() const;
	void Render(const AV::Life::Vec3& Camera);
	void HideAll();
	bool EnsureVisual(int32 Species);
	void FlushLod(FAVSeaSpeciesVisual& Visual, int32 Lod);
	UMaterialInterface* LoadSeaMaterial(const TCHAR* Name);

	UPROPERTY() TObjectPtr<AActor> Host;
	UPROPERTY() TMap<int32, FAVSeaSpeciesVisual> Visuals; // by species index
	/** Reef meshes by library index; they outlive body changes. */
	UPROPERTY() TArray<TObjectPtr<UStaticMesh>> ReefMeshes;
	TMap<int32, TArray<int32>> ReefMeshIndex; // library index -> indices into ReefMeshes
	UPROPERTY() TArray<TObjectPtr<UMaterialInterface>> KeepMaterials;

	const IAVPlanetSurface* Surface = nullptr;
	TWeakObjectPtr<UObject> SurfaceObject;
	FName ActiveBody;
	uint64 LifeSeed = 0;
	bool bResetRequested = true;
	bool bActive = false;        // near water, simulating
	bool bMaterialsMissing = false;

	AV::Life::Sim Sim;
	AV::Life::Anchor Frame;
	AV::Life::CellGrid Cells;
	UE::Tasks::TTask<TSharedPtr<FAVSeaBedSample>> BedTask;
	AV::DVec3 BedCentre;         // frame-local position the last request was made for
	bool bHaveBed = false;
	int32 WetNodes = 0;
	double PopulateTimer = 0.0;
	uint32 NextPinned = 1;
	/** Component-space transforms of the last frame, by group: supplies motion vectors. */
	TMap<uint64, TArray<FTransform>> LastTransforms;
	TArray<int32> MeshQueue;     // species to build, one per frame

	double LastBedMs = 0.0;
	double LastSimMs = 0.0;
	double LastRenderMs = 0.0;
	double MeshBuildMs = 0.0;

	FDelegateHandle OverlayHandle;
	FAVEventHandle HandoffHandle;
	FAVEventHandle ServiceHandle;
};
