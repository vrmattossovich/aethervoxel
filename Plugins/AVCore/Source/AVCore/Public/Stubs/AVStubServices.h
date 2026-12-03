// Copyright AetherVoxel. All rights reserved.
//
// WS0 stub services. Every workstream develops against these until the real implementation
// registers itself at a higher priority in UAVServiceRegistry:
//
//   UAVSphereDensityStub    IAVDensitySource      sphere (optionally bumpy) per body
//   UAVEnvironmentStub      IAVEnvironmentQuery   analytic gravity/air from the active body
//   UAVTestSystemSubsystem  frames                home planet (500 km) + moon (150 km) + star
//
// Disable the test system with AV.Stubs.TestSystem 0 once AVOrbital provides real frames.

#pragma once

#include "CoreMinimal.h"
#include "UObject/Object.h"
#include "Subsystems/WorldSubsystem.h"
#include "Contracts/AVDensitySource.h"
#include "Contracts/AVEnvironmentQuery.h"
#include "Pure/AVDensity.h"
#include "AVStubServices.generated.h"

UCLASS()
class AVCORE_API UAVSphereDensityStub final : public UObject, public IAVDensitySource
{
	GENERATED_BODY()

public:
	void Configure(FName InBodyId, uint64 InSeed, const AV::SphereDensityModel& InModel)
	{
		BodyId = InBodyId;
		Seed = InSeed;
		Model = InModel;
	}

	virtual FName GetBodyId() const override { return BodyId; }
	virtual uint64 GetPlanetSeed() const override { return Seed; }
	virtual double GetMeanRadius() const override { return Model.Radius; }
	virtual void GetRadiusBounds(double& OutMin, double& OutMax) const override
	{
		OutMin = Model.Radius - Model.BumpAmplitude;
		OutMax = Model.Radius + Model.BumpAmplitude;
	}
	virtual FAVVoxelSample Sample(double X, double Y, double Z, int32 Lod) const override;

private:
	FName BodyId;
	uint64 Seed = 0;
	AV::SphereDensityModel Model;
};

UCLASS()
class AVCORE_API UAVEnvironmentStub final : public UObject, public IAVEnvironmentQuery
{
	GENERATED_BODY()

public:
	virtual FAVEnvironmentSample QueryEnvironment(const FVector& EnginePosition) const override;
};

UCLASS()
class AVCORE_API UAVTestSystemSubsystem final : public UWorldSubsystem
{
	GENERATED_BODY()

public:
	virtual void Initialize(FSubsystemCollectionBase& Collection) override;
	virtual void OnWorldBeginPlay(UWorld& InWorld) override;

	static const FName HomePlanetId;
	static const FName MoonId;

protected:
	virtual bool DoesSupportWorldType(const EWorldType::Type WorldType) const override;

private:
	UPROPERTY() TObjectPtr<UAVEnvironmentStub> Environment;
	UPROPERTY() TArray<TObjectPtr<UAVSphereDensityStub>> DensityStubs;
};
