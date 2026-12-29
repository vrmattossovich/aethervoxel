// Copyright AetherVoxel. All rights reserved.
//
// Editor harness for the WS2 test cases (PlanetGen/Tests/AVPlanetGenTestCases.h) plus the
// Unreal-only checks: the Data Asset round trip and the density-source wrapper.
// Run: UnrealEditor-Cmd AetherVoxel.uproject -ExecCmds="Automation RunTests AetherVoxel.PlanetGen;Quit" -unattended -nullrhi

#include "Misc/AutomationTest.h"
#include "PlanetGen/Tests/AVPlanetGenTestCases.h"
#include "AVPlanetArchetype.h"
#include "AVPlanetDensitySource.h"

#if WITH_DEV_AUTOMATION_TESTS

namespace
{
	struct FAutomationReporter final : AV::Tests::Reporter
	{
		explicit FAutomationReporter(FAutomationTestBase& InTest) : Test(InTest) {}

		virtual void Near(const char* Name, double Error, double Tolerance) override
		{
			Test.TestTrue(FString::Printf(TEXT("%hs (err %.3e, tol %.1e)"), Name, Error, Tolerance), Error <= Tolerance);
		}

		virtual void True(const char* Name, bool bCondition) override
		{
			Test.TestTrue(FString(ANSI_TO_TCHAR(Name)), bCondition);
		}

		FAutomationTestBase& Test;
	};
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FAVPlanetGenPureTest, "AetherVoxel.PlanetGen.Pure",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::ClientContext | EAutomationTestFlags::ProductFilter)

bool FAVPlanetGenPureTest::RunTest(const FString& Parameters)
{
	FAutomationReporter Reporter(*this);
	AV::PlanetGen::Tests::RunAll(Reporter);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FAVPlanetGenAssetRoundTripTest, "AetherVoxel.PlanetGen.AssetRoundTrip",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::ClientContext | EAutomationTestFlags::ProductFilter)

bool FAVPlanetGenAssetRoundTripTest::RunTest(const FString& Parameters)
{
	using namespace AV::PlanetGen;
	// Preset -> Data Asset -> pure must generate the identical planet (golden hash unchanged),
	// which proves the asset mirrors every generation field.
	for (const Tests::GoldenEntry& E : Tests::Golden)
	{
		UAVPlanetArchetype* Asset = NewObject<UAVPlanetArchetype>();
		Asset->FromPure(Presets::Make(E.Preset));
		PlanetDesc Desc;
		Asset->ToPure(Desc.Archetype);
		Desc.Seed = E.Seed;
		if (Desc.Archetype.Trails.bEnabled)
		{
			TestEqual(TEXT("Round trip keeps the trails"), Tests::TrailHash(PlanetGenerator(Desc)), Tests::GoldenTrailHash);
			Desc.Archetype.Trails.bEnabled = false; // the planet hashes are pinned without them
		}
		const PlanetGenerator G(Desc);
		TestEqual(FString::Printf(TEXT("Round trip keeps the golden hash: %hs"), Presets::Make(E.Preset).Name.c_str()),
			Tests::GoldenHash(G), E.Hash);
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FAVPlanetGenDensitySourceTest, "AetherVoxel.PlanetGen.DensitySource",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::ClientContext | EAutomationTestFlags::ProductFilter)

bool FAVPlanetGenDensitySourceTest::RunTest(const FString& Parameters)
{
	using namespace AV::PlanetGen;
	PlanetDesc Desc;
	Desc.Archetype = Presets::TemperateHome();
	Desc.Seed = Presets::HomePlanetSeed;
	TSharedRef<const PlanetGenerator> Gen = MakeShared<const PlanetGenerator>(Desc);
	UAVPlanetDensitySource* Source = NewObject<UAVPlanetDensitySource>();
	Source->Initialize(TEXT("HomePlanet"), Gen);

	TestEqual(TEXT("Seed"), Source->GetPlanetSeed(), static_cast<uint64>(Presets::HomePlanetSeed));
	TestEqual(TEXT("Mean radius"), Source->GetMeanRadius(), 500000.0);

	const AV::DVec3 D = AV::DVec3{0.3, 0.5, 0.81}.Normalized();
	const double Ground = Gen->QuerySurface(D, 0).Height;
	const AV::DVec3 O = D * (Gen->GetRadius() + Ground) - AV::DVec3{4, 4, 4};
	constexpr int32 Dim = 9;
	TArray<FAVVoxelSample> Block;
	Block.SetNum(Dim * Dim * Dim);
	Source->SampleBlock(O.X, O.Y, O.Z, 1.0, Dim, 0, Block);
	bool bSame = true;
	for (int32 I = 0; I < Block.Num(); ++I)
	{
		const int32 X = I % Dim, Y = (I / Dim) % Dim, Z = I / (Dim * Dim);
		const FAVVoxelSample S = Source->Sample(O.X + X, O.Y + Y, O.Z + Z, 0);
		bSame &= S.Distance == Block[I].Distance && S.Material == Block[I].Material;
	}
	TestTrue(TEXT("SampleBlock matches Sample through the Unreal wrapper"), bSame);
	TestFalse(TEXT("Surface query names a biome"), Source->QuerySurfaceAt(D * 500000.0).Biome.IsNone());
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FAVPlanetGenDescriptionTest, "AetherVoxel.PlanetGen.Description",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::ClientContext | EAutomationTestFlags::ProductFilter)

bool FAVPlanetGenDescriptionTest::RunTest(const FString& Parameters)
{
	using namespace AV::PlanetGen;
	auto Make = [](Presets::Id Id, FName Body)
	{
		PlanetDesc Desc;
		Desc.Archetype = Presets::Make(Id);
		Desc.Seed = 7;
		UAVPlanetDensitySource* Source = NewObject<UAVPlanetDensitySource>();
		Source->Initialize(Body, MakeShared<const PlanetGenerator>(Desc));
		return Source;
	};
	const FAVPlanetDescriptionInfo& Home = Make(Presets::Id::TemperateHome, TEXT("HomePlanet"))->GetPlanetDescription();
	TestEqual(TEXT("Description: body id"), Home.BodyId, FName(TEXT("HomePlanet")));
	TestTrue(TEXT("Description: home air is breathable"), Home.Atmosphere.bBreathable);
	TestTrue(TEXT("Description: home speed of sound is Earth-like (320..360 m/s)"), Home.Atmosphere.SpeedOfSound > 320.0 && Home.Atmosphere.SpeedOfSound < 360.0);
	TestTrue(TEXT("Description: home lists biomes, hazards and activities"), Home.Biomes.Num() > 3 && Home.Hazards.Num() > 0 && Home.Activities.Num() > 0);
	const AV::BodyEnvironmentModel Env = AV::MakeEnvironmentModel(Home);
	TestEqual(TEXT("Description: environment model radius"), Env.Radius, Home.MeanRadius);

	const FAVPlanetDescriptionInfo& Moon = Make(Presets::Id::AirlessMoon, TEXT("Moon"))->GetPlanetDescription();
	TestTrue(TEXT("Description: airless moon carries no sound, no wind"), Moon.Atmosphere.SpeedOfSound == 0.0 && Moon.Wind.MeanSurfaceSpeed == 0.0 && !Moon.Atmosphere.bBreathable);

	const FAVPlanetDescriptionInfo& Giant = Make(Presets::Id::CloudGiant, TEXT("Giant"))->GetPlanetDescription();
	TestFalse(TEXT("Description: gas giant has no solid surface"), Giant.bSolidSurface);
	return true;
}

#endif // WITH_DEV_AUTOMATION_TESTS
