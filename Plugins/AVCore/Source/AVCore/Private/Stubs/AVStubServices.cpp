// Copyright AetherVoxel. All rights reserved.

#include "Stubs/AVStubServices.h"
#include "Frames/AVFrameSubsystem.h"
#include "Frames/AVFrameSource.h"
#include "Services/AVServiceRegistry.h"
#include "Time/AVUniversalClockSubsystem.h"
#include "Events/AVEventBus.h"
#include "AVCoreConversions.h"
#include "AVCoreModule.h"
#include "Engine/World.h"
#include "HAL/IConsoleManager.h"

static TAutoConsoleVariable<bool> CVarStubTestSystem(
	TEXT("AV.Stubs.TestSystem"), true,
	TEXT("Register the WS0 test star system (home planet + moon) and stub services at BeginPlay."));

const FName UAVTestSystemSubsystem::HomePlanetId(TEXT("HomePlanet"));
const FName UAVTestSystemSubsystem::MoonId(TEXT("Moon"));

FAVVoxelSample UAVSphereDensityStub::Sample(double X, double Y, double Z, int32 Lod) const
{
	const AV::VoxelSample S = Model.Sample(Seed, {X, Y, Z}, Lod);
	FAVVoxelSample Out;
	Out.Distance = S.Distance;
	Out.Material = S.Material;
	Out.SecondaryMaterial = S.SecondaryMaterial;
	Out.Blend = S.Blend;
	return Out;
}

FAVEnvironmentSample UAVEnvironmentStub::QueryEnvironment(const FVector& EnginePosition) const
{
	FAVEnvironmentSample Out;
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const AV::BodyEnvironmentModel* Env = Frames ? Frames->GetActiveEnvironmentModel() : nullptr;
	if (!Env)
	{
		return Out; // deep space: zero-g vacuum
	}
	// Rebasing is a pure translation, so engine axes == frame-local axes.
	const AV::DVec3 P = Frames->EngineToFrameLocal(EnginePosition);
	Out.BodyId = Frames->GetActiveFrameId();
	Out.Gravity = AV::ToUU(Env->Gravity(P));
	Out.AirDensity = Env->AirDensity(P);
	Out.Pressure = Env->Pressure(P);
	Out.Temperature = Env->Temperature(P);
	Out.Altitude = Env->Altitude(P);
	return Out;
}

bool UAVTestSystemSubsystem::DoesSupportWorldType(const EWorldType::Type WorldType) const
{
	return WorldType == EWorldType::Game || WorldType == EWorldType::PIE;
}

void UAVTestSystemSubsystem::Initialize(FSubsystemCollectionBase& Collection)
{
	Super::Initialize(Collection);
	Collection.InitializeDependency<UAVFrameSubsystem>();
	Collection.InitializeDependency<UAVServiceRegistry>();
}

void UAVTestSystemSubsystem::OnWorldBeginPlay(UWorld& InWorld)
{
	Super::OnWorldBeginPlay(InWorld);
	if (!CVarStubTestSystem.GetValueOnGameThread())
	{
		return;
	}

	UAVFrameSubsystem* Frames = InWorld.GetSubsystem<UAVFrameSubsystem>();
	UAVServiceRegistry* Registry = InWorld.GetSubsystem<UAVServiceRegistry>();
	if (!Frames || !Registry || Frames->HasFrame(HomePlanetId))
	{
		return;
	}

	// Star: Sun-like. Bodies use designed surface gravity; masses follow from it.
	constexpr double StarMass = 1.989e30;
	constexpr double AU = 1.496e11;

	AV::BodyEnvironmentModel HomeEnv; // 500 km, 1 g, Earth-like air (defaults)
	const double HomeMass = AV::MassFromSurfaceGravity(HomeEnv.SurfaceGravity, HomeEnv.Radius);
	const AV::CircularOrbit HomeOrbit{{0, 0, 0}, AU, AV::CircularOrbitPeriod(AU, StarMass), 0.0};
	const AV::BodySpin HomeSpin{12.0 * 3600.0, 0.0, AV::DQuat::FromAxisAngle({1, 0, 0}, FMath::DegreesToRadians(18.0))};
	const double HomeSoi = AV::SphereOfInfluenceRadius(AU, HomeMass, StarMass);
	TSharedRef<FAVSimpleBodyFrameSource> Home = MakeShared<FAVSimpleBodyFrameSource>(HomeOrbit, HomeSpin, HomeEnv, HomeSoi);

	AV::BodyEnvironmentModel MoonEnv;
	MoonEnv.Radius = 150000.0;
	MoonEnv.SurfaceGravity = 1.6;
	MoonEnv.SeaLevelDensity = 0.0; // airless
	const double MoonMass = AV::MassFromSurfaceGravity(MoonEnv.SurfaceGravity, MoonEnv.Radius);
	constexpr double MoonDistance = 3.0e7;
	const AV::CircularOrbit MoonOrbit{{0, 0, 0}, MoonDistance, AV::CircularOrbitPeriod(MoonDistance, HomeMass), 1.0};
	const AV::BodySpin MoonSpin{MoonOrbit.Period, 0.0, AV::DQuat::Identity()}; // tidally locked
	const double MoonSoi = AV::SphereOfInfluenceRadius(MoonDistance, MoonMass, HomeMass);
	TSharedRef<FAVSimpleBodyFrameSource> Moon = MakeShared<FAVSimpleBodyFrameSource>(MoonOrbit, MoonSpin, MoonEnv, MoonSoi, Home);

	Frames->RegisterFrame(HomePlanetId, Home);
	Frames->RegisterFrame(MoonId, Moon);
	// Engine origin at the home planet's +Z pole surface (the south pole in the AV::Geo compass): PlayerStart at (0,0,0) stands on it.
	Frames->SetActiveFrameImmediate(HomePlanetId, {0.0, 0.0, HomeEnv.Radius});

	Environment = NewObject<UAVEnvironmentStub>(this);
	Registry->Register<IAVEnvironmentQuery>(Environment, NAME_None, AV::StubServicePriority);

	auto AddDensity = [&](FName Id, double Radius, uint64 Seed)
	{
		UAVSphereDensityStub* Stub = NewObject<UAVSphereDensityStub>(this);
		AV::SphereDensityModel Model;
		Model.Radius = Radius;
		Model.BumpAmplitude = 2.0;
		Stub->Configure(Id, Seed, Model);
		DensityStubs.Add(Stub);
		Registry->Register<IAVDensitySource>(Stub, Id, AV::StubServicePriority);
	};
	AddDensity(HomePlanetId, HomeEnv.Radius, 0xAE7E4u);
	AddDensity(MoonId, MoonEnv.Radius, 0x4D00Eu);

	UE_LOG(LogAetherVoxel, Log, TEXT("Test system registered: HomePlanet r=%.0f km SOI=%.0f km, Moon r=%.0f km SOI=%.0f km period=%.2f d"),
		HomeEnv.Radius / 1000.0, HomeSoi / 1000.0, MoonEnv.Radius / 1000.0, MoonSoi / 1000.0, MoonOrbit.Period / 86400.0);
}
