// Copyright AetherVoxel. All rights reserved.

#include "AVPlanetDensitySource.h"
#include "AVPlanetArchetype.h"
#include "PlanetGen/AVPGHazards.h"
#include "AVPlanetGenModule.h"
#include "Debug/AVStats.h"
#include "Engine/StaticMesh.h"

DECLARE_CYCLE_STAT(TEXT("PlanetGen SampleBlock"), STAT_AV_PlanetGenSampleBlock, STATGROUP_AetherVoxel);
DECLARE_CYCLE_STAT(TEXT("PlanetGen ColumnBounds"), STAT_AV_PlanetGenColumnBounds, STATGROUP_AetherVoxel);
DECLARE_DWORD_ACCUMULATOR_STAT(TEXT("PlanetGen samples"), STAT_AV_PlanetGenSamples, STATGROUP_AetherVoxel);
DECLARE_CYCLE_STAT(TEXT("PlanetGen Scatter"), STAT_AV_PlanetGenScatter, STATGROUP_AetherVoxel);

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

void UAVPlanetDensitySource::Initialize(FName InBodyId, TSharedRef<const AV::PlanetGen::PlanetGenerator> InGenerator, const UAVPlanetArchetype* Asset)
{
	namespace PG = AV::PlanetGen;
	BodyId = InBodyId;
	Generator = InGenerator;

	// Flatten the vegetation catalogue once; type ids are indices into it.
	const PG::PlanetArchetype& A = Generator->Archetype();
	Catalog = MakeUnique<PG::VegetationCatalog>(A);
	VegetationTypes.Reset(int32(Catalog->Types.size()));
	for (const PG::VegetationCatalog::Type& T : Catalog->Types)
	{
		FAVVegetationType& U = VegetationTypes.AddDefaulted_GetRef();
		U.Name = FName(UTF8_TO_TCHAR(T.Entry->Name.c_str()));
		U.Biome = FName(UTF8_TO_TCHAR(T.BiomeName.c_str()));
		U.Kind = static_cast<EAVVegetationKind>(T.Entry->Kind);
		U.MaxLod = PG::EffectiveMaxLod(*T.Entry);
		U.MinScale = float(T.Entry->MinScale);
		U.MaxScale = float(T.Entry->MaxScale);
		U.bAquatic = PG::IsAquatic(*T.Entry);
		if (Asset)
		{
			// The asset mirrors the archetype 1:1, so (biome, entry) indexes it directly.
			const TArray<FAVVegetationEntry>* List = T.Biome >= 0
				? (Asset->Biomes.IsValidIndex(T.Biome) ? &Asset->Biomes[T.Biome].Vegetation : nullptr)
				: &Asset->Lakes.ShoreVegetation;
			if (List && List->IsValidIndex(T.EntryIndex))
			{
				U.Mesh = (*List)[T.EntryIndex].Mesh;
			}
		}
	}

	SeaLife.Reset(int32(A.Fauna.size()));
	for (const PG::FaunaEntry& F : A.Fauna)
	{
		SeaLife.Add(PG::ToSeaLifeEntry(F));
	}
	BuildDescription();

	AV::DVec3 D;
	bHasSpawn = PG::FindSpawnDirection(*Generator, D);
	SpawnDirection = FVector3d(D.X, D.Y, D.Z);
}

void UAVPlanetDensitySource::BuildDescription()
{
	namespace PG = AV::PlanetGen;
	const PG::PlanetArchetype& A = Generator->Archetype();
	auto Name = [](const std::string& S) { return FName(UTF8_TO_TCHAR(S.c_str())); };
	FAVPlanetDescriptionInfo& D = Description;
	D = FAVPlanetDescriptionInfo();
	D.BodyId = BodyId;
	D.DisplayName = UTF8_TO_TCHAR(A.Name.c_str());
	D.Description = UTF8_TO_TCHAR(A.Description.c_str());
	D.Seed = Generator->GetSeed();
	D.MeanRadius = Generator->GetRadius();
	D.SurfaceGravity = A.SurfaceGravity;
	D.bSolidSurface = A.Kind == PG::WorldKind::Rocky;
	D.bHasOcean = D.bSolidSurface && A.Terrain.bHasOcean;

	FAVAtmospherePhysics& Air = D.Atmosphere;
	Air.SeaLevelDensity = A.Atmosphere.SeaLevelDensity;
	Air.ScaleHeight = A.Atmosphere.ScaleHeight;
	Air.SeaLevelPressure = A.Atmosphere.SeaLevelDensity > 0.0 ? A.Atmosphere.SeaLevelPressure : 0.0;
	Air.SeaLevelTemperatureK = A.Atmosphere.SeaLevelTemperatureK;
	Air.bBreathable = A.Atmosphere.SeaLevelDensity > 0.0 && A.Atmosphere.bBreathable;
	Air.Composition = UTF8_TO_TCHAR(A.Atmosphere.Composition.c_str());
	// The archetype has no heat-capacity field yet: CO2-dominated air is ~1.3, diatomic air 1.4.
	Air.HeatCapacityRatio = A.Atmosphere.Composition.rfind("CO2", 0) == 0 ? 1.3 : 1.4;
	Air.SpeedOfSound = AV::SpeedOfSound(Air.HeatCapacityRatio, Air.SeaLevelPressure, Air.SeaLevelDensity);

	D.Wind.MeanSurfaceSpeed = Air.SeaLevelDensity > 0.0 ? A.World.MeanWindSpeed : 0.0;
	D.Wind.Turbulence = Air.SeaLevelDensity > 0.0 ? A.World.Turbulence : 0.0;
	D.Radio.Reception = A.World.RadioReception;
	D.Radio.Interference = A.World.RadioInterference;

	for (const PG::BiomeDef& B : A.Biomes) D.Biomes.Add(Name(B.Name));
	for (const std::string& H : A.World.Hazards) D.Hazards.Add(Name(H));
	for (const std::string& Ac : A.World.Activities) D.Activities.Add(Name(Ac));
	for (const PG::ResourceDef& R : A.World.Resources)
	{
		FAVResourceInfo& Out = D.Resources.AddDefaulted_GetRef();
		Out.Name = Name(R.Name);
		Out.HostBiome = R.HostBiome.empty() ? NAME_None : Name(R.HostBiome);
		Out.MinDepth = R.MinDepth;
		Out.MaxDepth = R.MaxDepth;
		Out.Abundance = R.Abundance;
	}

	// Climate eras and disasters: the vents are this planet's volcano cones (one enumeration of
	// the vent layer's lattice cells, ~10^4 hashes, at body creation).
	const double T0 = FPlatformTime::Seconds();
	TSharedPtr<AV::Hazard::BodyProfile, ESPMode::ThreadSafe> Hazards = MakeShared<AV::Hazard::BodyProfile, ESPMode::ThreadSafe>(PG::MakeHazardProfile(*Generator));
	D.ClimateClass = UTF8_TO_TCHAR(Hazards->ClimateClass.c_str());
	if (!Hazards->Empty())
	{
		UE_LOG(LogAVPlanetGen, Log, TEXT("%s: climate '%s', %d hazards, %d vents (%.1f ms)."), *BodyId.ToString(), *D.ClimateClass,
			int32(Hazards->Hazards.size()), int32(Hazards->Vents.size()), (FPlatformTime::Seconds() - T0) * 1000.0);
	}
	D.HazardProfile = Hazards;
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

// FVector3d and AV::DVec3 hold the same three doubles, but the pure code must not depend on that.
static TArray<AV::DVec3> ToPure(TArrayView<const FVector3d> In)
{
	TArray<AV::DVec3> Out;
	Out.SetNumUninitialized(In.Num());
	for (int32 I = 0; I < Out.Num(); ++I)
	{
		Out[I] = {In[I].X, In[I].Y, In[I].Z};
	}
	return Out;
}

bool UAVPlanetDensitySource::ColumnBounds(TArrayView<const FVector3d> UnitDirections, int32 Lod, double& OutSolidBelow, double& OutTunnelBelow, double& OutAirAbove) const
{
	AV_SCOPE_CYCLE(STAT_AV_PlanetGenColumnBounds, PlanetGen_ColumnBounds);
	check(Generator.IsValid());
	const TArray<AV::DVec3> Dirs = ToPure(UnitDirections);
	AV::PlanetGen::PlanetGenerator::ColumnRange Range;
	if (!Generator->ColumnBounds(Dirs.GetData(), Dirs.Num(), Lod, Range))
	{
		return false;
	}
	OutSolidBelow = Range.SolidBelow;
	OutTunnelBelow = Range.TunnelBelow;
	OutAirAbove = Range.AirAbove;
	return true;
}

bool UAVPlanetDensitySource::NoTunnel(TArrayView<const FVector3d> UnitDirections, double R0, double R1, int32 Lod) const
{
	AV_SCOPE_CYCLE(STAT_AV_PlanetGenColumnBounds, PlanetGen_ColumnBounds);
	check(Generator.IsValid());
	const TArray<AV::DVec3> Dirs = ToPure(UnitDirections);
	return Generator->NoTunnel(Dirs.GetData(), Dirs.Num(), R0, R1, Lod);
}

FAVPlanetSurfaceInfo UAVPlanetDensitySource::QuerySurfaceAt(const AV::DVec3& FrameLocal) const
{
	FAVPlanetSurfaceInfo Info;
	if (!Generator.IsValid() || Generator->Archetype().Kind != AV::PlanetGen::WorldKind::Rocky || FrameLocal.LengthSquared() < 1.0)
	{
		return Info;
	}
	const AV::PlanetGen::SurfaceInfo S = Generator->InterpolatedSurface(FrameLocal.Normalized(), 0, nullptr, AV::PlanetGen::PlanetGenerator::TrailUse::IfMade);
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

// --- IAVPlanetSurface ---------------------------------------------------------------------------

bool UAVPlanetDensitySource::HasSolidSurface() const
{
	return Generator.IsValid() && Generator->Archetype().Kind == AV::PlanetGen::WorldKind::Rocky;
}

bool UAVPlanetDensitySource::GetSeaLevelRadius(double& OutRadius) const
{
	if (!HasSolidSurface() || !Generator->Archetype().Terrain.bHasOcean)
	{
		return false;
	}
	OutRadius = Generator->GetRadius();
	return true;
}

bool UAVPlanetDensitySource::GetAtmosphere(FAVAtmosphereInfo& Out) const
{
	if (!Generator.IsValid())
	{
		return false;
	}
	const AV::PlanetGen::AtmosphereDef& A = Generator->Archetype().Atmosphere;
	if (A.SeaLevelDensity <= 0.0)
	{
		return false;
	}
	Out.SeaLevelDensity = A.SeaLevelDensity;
	Out.ScaleHeight = A.ScaleHeight;
	Out.CloudCoverage = A.CloudCoverage;
	// Archetype sky colours are authored as "what the sky looks like"; express them relative to
	// the Earth-like default (120, 170, 235) so white means unmodified Rayleigh scattering.
	auto Ratio = [](uint8 V, double Ref) { return float(FMath::Clamp(double(V) / Ref, 0.05, 2.0)); };
	Out.SkyTint = FLinearColor(Ratio(A.SkyTint.R, 120.0), Ratio(A.SkyTint.G, 170.0), Ratio(A.SkyTint.B, 235.0));
	Out.CloudBase = A.CloudBase;
	Out.CloudThickness = A.CloudThickness;
	Out.CloudTint = FLinearColor::FromSRGBColor(FColor(A.CloudTint.R, A.CloudTint.G, A.CloudTint.B));
	Out.Precipitation = A.Precipitation;
	Out.Storminess = A.Storminess;
	Out.DustStorms = A.DustStorms;
	Out.DustColor = FLinearColor::FromSRGBColor(FColor(A.DustColor.R, A.DustColor.G, A.DustColor.B));
	Out.WindSpeed = A.WindSpeed;
	Out.BandColors.Reset();
	for (const AV::PlanetGen::Rgb8& Band : Generator->Archetype().Gas.BandColors)
	{
		Out.BandColors.Add(FLinearColor::FromSRGBColor(FColor(Band.R, Band.G, Band.B)));
	}
	return true;
}

FAVSurfacePoint UAVPlanetDensitySource::QuerySurface(const FVector3d& UnitDirection, int32 Lod) const
{
	FAVSurfacePoint P;
	if (!HasSolidSurface() || UnitDirection.SizeSquared() < 1e-12)
	{
		return P;
	}
	const FVector3d U = UnitDirection.GetSafeNormal();
	const AV::PlanetGen::SurfaceInfo S = Generator->InterpolatedSurface({U.X, U.Y, U.Z}, FMath::Max(Lod, 0), nullptr,
		AV::PlanetGen::PlanetGenerator::TrailUse::IfMade); // searches ask all over the planet
	P.Height = S.Height;
	P.SlopeDegrees = FMath::RadiansToDegrees(FMath::Atan(S.Slope));
	P.TemperatureC = S.TemperatureC;
	P.Moisture = S.Moisture;
	P.bUnderwater = S.bUnderwater;
	P.WaterSurfaceHeight = S.WaterLevel > AV::PlanetGen::NoWater * 0.5 ? S.WaterLevel : 0.0;
	P.WaterKind = (S.LakeT < 1.0 && S.WaterLevel > 0.0) ? EAVWaterKind::Lake : EAVWaterKind::Ocean;
	P.bFrozenOver = S.bUnderwater && S.bLakeFrozen && P.WaterKind == EAVWaterKind::Lake;
	if (S.Biome >= 0)
	{
		P.Biome = FName(UTF8_TO_TCHAR(Generator->Archetype().Biomes[S.Biome].Name.c_str()));
	}
	if (S.Biome2 >= 0 && S.Blend2 > 0.0)
	{
		P.SecondBiome = FName(UTF8_TO_TCHAR(Generator->Archetype().Biomes[S.Biome2].Name.c_str()));
		P.SecondBiomeWeight = S.Blend2;
	}
	if (S.bUnderwater)
	{
		double Reef = 0.0, Kelp = 0.0;
		AV::PlanetGen::SeaCover(*Generator, S, {U.X, U.Y, U.Z}, Reef, Kelp);
		P.ReefCover = float(Reef);
		P.KelpCover = float(Kelp);
	}
	return P;
}

void UAVPlanetDensitySource::GetValleys(const FVector3d& FrameLocalPosition, double SearchRadius, TArray<FAVValley>& Out) const
{
	if (!HasSolidSurface() || FrameLocalPosition.IsNearlyZero())
	{
		return;
	}
	const double R = Generator->GetRadius();
	const FVector3d Q = FrameLocalPosition.GetUnsafeNormal() * R;
	Generator->VisitValleys(AV::DVec3{Q.X, Q.Y, Q.Z}, SearchRadius, [&](const AV::PlanetGen::ValleySite& V)
	{
		{
			const FScopeLock Lock(&ValleyLock);
			if (const FAVValley* Known = ValleyCache.Find(V.Id))
			{
				Out.Add(*Known);
				return true;
			}
		}
		FAVValley Valley;
		Valley.Id = V.Id;
		Valley.Centre = FVector3d(V.Centre.X, V.Centre.Y, V.Centre.Z) / R;
		Valley.Axis = FVector3d(V.Axis.X, V.Axis.Y, V.Axis.Z);
		Valley.LakeRadius = V.LakeRadius;
		Valley.LakeSurface = R + V.Level;
		Valley.Reach = Generator->Archetype().Valleys.Reach;
		Valley.StreamHalfWidth = V.StreamHalfWidth;
		std::vector<AV::PlanetGen::StreamPoint> Stream;
		Generator->TraceStream(V, 0.5, Stream);
		Valley.Stream.Reserve(int32(Stream.size()));
		for (const AV::PlanetGen::StreamPoint& P : Stream)
		{
			const AV::DVec3 At = P.Up * (R + P.Height);
			Valley.Stream.Add({FVector3d(At.X, At.Y, At.Z), FVector3f(float(P.Across.X), float(P.Across.Y), float(P.Across.Z)), float(P.Left), float(P.Right), float(P.Depth), P.bFalling, float(P.Behind), float(P.SkewLeft), float(P.SkewRight)});
		}
		const FScopeLock Lock(&ValleyLock);
		if (ValleyCache.Num() >= 32)
		{
			ValleyCache.Reset();
		}
		ValleyCache.Add(V.Id, Valley);
		Out.Add(MoveTemp(Valley));
		return true;
	});
}

void UAVPlanetDensitySource::GetTrails(const FVector3d& FrameLocalPosition, double SearchRadius, TArray<FAVTrailGroup>& Out) const
{
	if (!HasSolidSurface() || FrameLocalPosition.IsNearlyZero())
	{
		return;
	}
	const FVector3d Up = FrameLocalPosition.GetUnsafeNormal();
	Generator->VisitTrailCells(AV::DVec3{Up.X, Up.Y, Up.Z}, SearchRadius, [&Out](const AV::PlanetGen::Trails::Cell& Cell)
	{
		auto ToUE = [](const AV::DVec3& V) { return FVector3d(V.X, V.Y, V.Z); };
		FAVTrailGroup& Group = Out.AddDefaulted_GetRef();
		Group.Hub = ToUE(Cell.Hub);
		for (const AV::DVec3& P : Cell.Feeding)
		{
			Group.Feeding.Add(ToUE(P));
		}
		for (const AV::DVec3& P : Cell.Bedding)
		{
			Group.Bedding.Add(ToUE(P));
		}
		for (const std::vector<AV::PlanetGen::Trails::Point>& Line : Cell.Lines)
		{
			FAVTrailGroup::FTrail& Trail = Group.Trails.AddDefaulted_GetRef();
			Trail.Wear = Line[Line.size() / 2].Wear;
			Trail.Points.Reserve(int32(Line.size()));
			for (const AV::PlanetGen::Trails::Point& P : Line)
			{
				Trail.Points.Add(ToUE(Cell.Anchor + P.P));
			}
		}
	});
}

namespace
{
	/** Sheets of water of the generator as water bodies. R = the planet's mean radius, m. */
	void AddSheets(const std::vector<AV::PlanetGen::PlanetGenerator::LakeSheet>& Sheets, double R, TArray<FAVWaterBody>& Out)
	{
		for (const AV::PlanetGen::PlanetGenerator::LakeSheet& L : Sheets)
		{
			FAVWaterBody& W = Out.AddDefaulted_GetRef();
			W.Kind = EAVWaterKind::Lake;
			W.Id = L.Id;
			W.CentreDirection = FVector3d(L.Centre.X, L.Centre.Y, L.Centre.Z);
			W.SurfaceRadius = R + L.Level;
			W.ShoreRadius = L.HalfWidth;
			W.bFrozen = L.bFrozen;
			TSharedRef<FAVWaterSheet> Sheet = MakeShared<FAVWaterSheet>();
			Sheet->Steps = L.Steps;
			Sheet->Offsets.Reserve(int32(L.Points.size()));
			for (const AV::DVec3& D : L.Points)
			{
				const AV::DVec3 Off = (D - L.Centre) * W.SurfaceRadius;
				Sheet->Offsets.Add(FVector3f(float(Off.X), float(Off.Y), float(Off.Z)));
			}
			Sheet->Wet.Append(L.Wet.data(), int32(L.Wet.size()));
			W.Sheet = Sheet;
		}
	}
}

void UAVPlanetDensitySource::GetLakes(const FVector3d& FrameLocalPosition, double SearchRadius, TArray<FAVWaterBody>& Out) const
{
	if (!HasSolidSurface())
	{
		return;
	}
	std::vector<AV::PlanetGen::LakeSite> Sites;
	Generator->LakesNear({FrameLocalPosition.X, FrameLocalPosition.Y, FrameLocalPosition.Z}, SearchRadius, Sites);
	const double R = Generator->GetRadius();
	for (const AV::PlanetGen::LakeSite& L : Sites)
	{
		FAVWaterBody& W = Out.AddDefaulted_GetRef();
		W.Kind = EAVWaterKind::Lake;
		W.Id = L.Id;
		W.CentreDirection = FVector3d(L.Centre.X, L.Centre.Y, L.Centre.Z) / R;
		W.SurfaceRadius = R + L.Level;
		W.ShoreRadius = L.Radius;
		W.MaxDepth = L.Depth;
		W.bFrozen = L.bFrozen;
	}

	// Lakes of a terrain map. Further off than this the ground itself is drawn as water (FlatLakesFromLod).
	constexpr double SheetsWithin = 40000.0, FineWithin = 4500.0;
	std::vector<AV::PlanetGen::PlanetGenerator::LakeSheet> Sheets;
	Generator->MapLakesNear({FrameLocalPosition.X, FrameLocalPosition.Y, FrameLocalPosition.Z}, FMath::Min(SearchRadius, SheetsWithin),
		SearchRadius <= 16000.0 ? FineWithin : 0.0, Sheets);
	AddSheets(Sheets, R, Out);
}

void UAVPlanetDensitySource::GetPools(const FVector3d& FrameLocalPosition, double SearchRadius, TArray<FAVWaterBody>& Out) const
{
	if (!HasSolidSurface())
	{
		return;
	}
	std::vector<AV::PlanetGen::PlanetGenerator::LakeSheet> Sheets;
	Generator->PoolsNear({FrameLocalPosition.X, FrameLocalPosition.Y, FrameLocalPosition.Z}, SearchRadius, Sheets);
	const int32 First = Out.Num();
	AddSheets(Sheets, Generator->GetRadius(), Out);
	for (int32 I = First; I < Out.Num(); ++I)
	{
		Out[I].bPool = true;
	}
}

void UAVPlanetDensitySource::ScatterVegetation(const FVector3d (&Corners)[4], int32 Lod, TArray<FAVScatterInstance>& Out) const
{
	if (!HasSolidSurface() || !Catalog.IsValid())
	{
		return;
	}
	AV_SCOPE_CYCLE(STAT_AV_PlanetGenScatter, PlanetGen_Scatter);
	const AV::DVec3 C[4] = {
		{Corners[0].X, Corners[0].Y, Corners[0].Z}, {Corners[1].X, Corners[1].Y, Corners[1].Z},
		{Corners[2].X, Corners[2].Y, Corners[2].Z}, {Corners[3].X, Corners[3].Y, Corners[3].Z}};
	std::vector<AV::PlanetGen::ScatterInstance> Pure;
	AV::PlanetGen::ScatterQuad(*Generator, *Catalog, C, FMath::Max(Lod, 0), Pure);
	Out.Reserve(Out.Num() + int32(Pure.size()));
	for (const AV::PlanetGen::ScatterInstance& I : Pure)
	{
		FAVScatterInstance& U = Out.AddDefaulted_GetRef();
		U.Position = FVector3d(I.Position.X, I.Position.Y, I.Position.Z);
		U.Up = FVector3f(float(I.Up.X), float(I.Up.Y), float(I.Up.Z));
		U.Scale = float(I.Scale);
		U.Yaw01 = float(I.Yaw01);
		U.Type = I.Type;
	}
}

void UAVPlanetDensitySource::GetPointsOfInterest(const FVector3d& FrameLocalPosition, double SearchRadius, bool bIncludeNatural, TArray<FAVPointOfInterest>& Out) const
{
	if (!HasSolidSurface())
	{
		return;
	}
	std::vector<AV::PlanetGen::PointOfInterest> Pure;
	AV::PlanetGen::PointsOfInterestNear(*Generator, {FrameLocalPosition.X, FrameLocalPosition.Y, FrameLocalPosition.Z}, SearchRadius, bIncludeNatural, Pure);
	Out.Reserve(Out.Num() + int32(Pure.size()));
	for (const AV::PlanetGen::PointOfInterest& P : Pure)
	{
		FAVPointOfInterest& U = Out.AddDefaulted_GetRef();
		U.Id = P.Id;
		U.BodyId = BodyId;
		U.DisplayName = UTF8_TO_TCHAR(P.Name.c_str());
		U.Kind = static_cast<EAVPointOfInterestKind>(P.Kind);
		U.Layer = FName(UTF8_TO_TCHAR(P.Layer.c_str()));
		U.Location = FVector3d(P.Location.X, P.Location.Y, P.Location.Z);
		U.Up = FVector3d(P.Up.X, P.Up.Y, P.Up.Z);
		U.Radius = P.Radius;
		U.Height = P.Height;
		U.bNatural = P.bNatural;
	}
}

bool UAVPlanetDensitySource::FindSpawnDirection(FVector3d& OutUnitDirection) const
{
	if (!bHasSpawn)
	{
		return false;
	}
	OutUnitDirection = SpawnDirection;
	return true;
}

bool UAVPlanetDensitySource::FindIsland(const FVector3d& NearDirection, FVector3d& OutGround) const
{
	AV::DVec3 P;
	if (!Generator || !AV::PlanetGen::FindIsland(*Generator, AV::DVec3{NearDirection.X, NearDirection.Y, NearDirection.Z}, P))
	{
		return false;
	}
	OutGround = FVector3d(P.X, P.Y, P.Z);
	return true;
}
