// Copyright AetherVoxel. All rights reserved.

#include "AVPlanetDensitySource.h"
#include "Debug/AVStats.h"

DECLARE_CYCLE_STAT(TEXT("PlanetGen SampleBlock"), STAT_AV_PlanetGenSampleBlock, STATGROUP_AetherVoxel);
DECLARE_DWORD_ACCUMULATOR_STAT(TEXT("PlanetGen samples"), STAT_AV_PlanetGenSamples, STATGROUP_AetherVoxel);

namespace
{
	FORCEINLINE FAVVoxelSample ToUnreal(const AV::VoxelSample& S)
	{
		FAVVoxelSample Out;
		Out.Distance = S.Distance;
		Out.Material = S.Material;
		Out.SecondaryMaterial = S.SecondaryMaterial;
		Out.Blend = S.Blend;
		return Out;
	}
}

void UAVPlanetDensitySource::Initialize(FName InBodyId, TSharedRef<const AV::PlanetGen::PlanetGenerator> InGenerator)
{
	BodyId = InBodyId;
	Generator = InGenerator;
}

uint64 UAVPlanetDensitySource::GetPlanetSeed() const
{
	return Generator.IsValid() ? Generator->GetSeed() : 0;
}

double UAVPlanetDensitySource::GetMeanRadius() const
{
	return Generator.IsValid() ? Generator->GetRadius() : 0.0;
}

void UAVPlanetDensitySource::GetRadiusBounds(double& OutMin, double& OutMax) const
{
	OutMin = OutMax = 0.0;
	if (Generator.IsValid())
	{
		Generator->GetRadiusBounds(OutMin, OutMax);
	}
}

FAVVoxelSample UAVPlanetDensitySource::Sample(double X, double Y, double Z, int32 Lod) const
{
	check(Generator.IsValid());
	return ToUnreal(Generator->Sample({X, Y, Z}, Lod));
}

void UAVPlanetDensitySource::SampleBlock(double OriginX, double OriginY, double OriginZ, double Spacing, int32 Dim, int32 Lod, TArrayView<FAVVoxelSample> Out) const
{
	AV_SCOPE_CYCLE(STAT_AV_PlanetGenSampleBlock, PlanetGen_SampleBlock);
	check(Generator.IsValid());
	const int32 Count = Dim * Dim * Dim;
	check(Out.Num() >= Count);
	INC_DWORD_STAT_BY(STAT_AV_PlanetGenSamples, Count);

	// Generate into the pure layout, then convert (same field order, but keep the types decoupled).
	TArray<AV::VoxelSample> Scratch;
	Scratch.SetNumUninitialized(Count);
	Generator->SampleBlock({OriginX, OriginY, OriginZ}, Spacing, Dim, Lod, Scratch.GetData());
	for (int32 I = 0; I < Count; ++I)
	{
		Out[I] = ToUnreal(Scratch[I]);
	}
}

void UAVPlanetDensitySource::SampleColumns(TArrayView<const FVector3d> UnitDirections, TArrayView<const double> Radii, int32 Lod, TArrayView<FAVVoxelSample> Out) const
{
	AV_SCOPE_CYCLE(STAT_AV_PlanetGenSampleBlock, PlanetGen_SampleBlock);
	check(Generator.IsValid());
	const int32 Count = UnitDirections.Num() * Radii.Num();
	check(Out.Num() >= Count);
	INC_DWORD_STAT_BY(STAT_AV_PlanetGenSamples, Count);

	TArray<AV::DVec3> Dirs;
	Dirs.SetNumUninitialized(UnitDirections.Num());
	for (int32 I = 0; I < Dirs.Num(); ++I)
	{
		Dirs[I] = {UnitDirections[I].X, UnitDirections[I].Y, UnitDirections[I].Z};
	}
	TArray<AV::VoxelSample> Scratch;
	Scratch.SetNumUninitialized(Count);
	Generator->SampleColumns(Dirs.GetData(), Dirs.Num(), Radii.GetData(), Radii.Num(), Lod, Scratch.GetData());
	for (int32 I = 0; I < Count; ++I)
	{
		Out[I] = ToUnreal(Scratch[I]);
	}
}

FAVPlanetSurfaceInfo UAVPlanetDensitySource::QuerySurfaceAt(const AV::DVec3& FrameLocal) const
{
	FAVPlanetSurfaceInfo Info;
	if (!Generator.IsValid() || Generator->Archetype().Kind != AV::PlanetGen::WorldKind::Rocky || FrameLocal.LengthSquared() < 1.0)
	{
		return Info;
	}
	const AV::PlanetGen::SurfaceInfo S = Generator->InterpolatedSurface(FrameLocal.Normalized(), 0);
	Info.Height = S.Height;
	Info.SlopeDegrees = FMath::RadiansToDegrees(FMath::Atan(S.Slope));
	Info.TemperatureC = S.TemperatureC;
	Info.Moisture = S.Moisture;
	Info.bUnderwater = S.bUnderwater;
	if (S.Biome >= 0)
	{
		Info.Biome = FName(UTF8_TO_TCHAR(Generator->Archetype().Biomes[S.Biome].Name.c_str()));
	}
	return Info;
}
