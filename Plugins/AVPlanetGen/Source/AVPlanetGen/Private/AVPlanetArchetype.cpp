// Copyright AetherVoxel. All rights reserved.

#include "AVPlanetArchetype.h"
#include "PlanetGen/AVPGPresets.h"
#include "Misc/DataValidation.h"

#define LOCTEXT_NAMESPACE "AVPlanetArchetype"

static_assert(int(EAVHazardKind::Superstorm) == int(AV::Hazard::Kind::Superstorm) && int(EAVHazardKind::None) == AV::Hazard::KindCount, "EAVHazardKind mirrors AV::Hazard::Kind");
static_assert(int(EAVLandmarkKind::Volcano) == int(AV::PlanetGen::LandmarkKind::Volcano), "EAVLandmarkKind mirrors LandmarkKind");
static_assert(int(EAVPlanetPreset::FrozenMoon) + 1 == int(AV::PlanetGen::Presets::Id::Count), "EAVPlanetPreset mirrors Presets::Id");

namespace
{
	namespace PG = AV::PlanetGen;

	std::string ToStd(const FString& S) { return std::string(TCHAR_TO_UTF8(*S)); }
	std::string ToStd(const FName& N) { return N.IsNone() ? std::string() : ToStd(N.ToString()); }
	FString ToFString(const std::string& S) { return FString(UTF8_TO_TCHAR(S.c_str())); }
	FName ToFName(const std::string& S) { return S.empty() ? NAME_None : FName(*ToFString(S)); }

	/** Slopes are authored in degrees and stored as rise/run (generation never calls tan). */
	double SlopeFromDegrees(double Deg) { return FMath::Tan(FMath::DegreesToRadians(FMath::Clamp(Deg, 0.0, 89.0))); }
	double DegreesFromSlope(double Slope) { return FMath::RadiansToDegrees(FMath::Atan(Slope)); }

	PG::Rgb8 ToRgb(const FColor& C) { return {C.R, C.G, C.B}; }
	FColor ToColor(const PG::Rgb8& C) { return FColor(C.R, C.G, C.B); }

	PG::NoiseLayer ToPure(const FAVNoiseLayer& L)
	{
		PG::NoiseLayer O;
		O.Kind = static_cast<PG::NoiseKind>(L.Kind);
		O.Wavelength = L.Wavelength;
		O.Octaves = L.Octaves;
		O.Lacunarity = L.Lacunarity;
		O.Gain = L.Gain;
		O.Erosion = L.Erosion;
		O.Salt = static_cast<uint64>(static_cast<uint32>(L.Salt));
		return O;
	}

	PG::VegetationEntry ToPure(const FAVVegetationEntry& V)
	{
		PG::VegetationEntry E;
		E.Name = ToStd(V.Name);
		E.Kind = static_cast<PG::VegetationKind>(V.Kind);
		E.DensityPer100m2 = V.DensityPer100m2;
		E.MaxSlope = SlopeFromDegrees(V.MaxSlopeDegrees);
		E.MinAltitude = V.MinAltitude;
		E.MaxAltitude = V.MaxAltitude;
		E.MinScale = V.MinScale;
		E.MaxScale = V.MaxScale;
		E.bAlignToNormal = V.bAlignToNormal;
		E.MaxLod = V.MaxLod;
		E.MinTempC = V.MinTempC;
		E.MaxTempC = V.MaxTempC;
		E.PatchSize = V.PatchSize;
		E.PatchCover = V.PatchCover;
		E.PatchSalt = V.PatchSalt;
		E.bAquatic = V.bAquatic;
		E.GrowHeight = V.GrowHeight;
		E.MinLight = V.MinLight;
		E.MaxLight = V.MaxLight;
		E.MinSoil = V.MinSoil;
		E.MaxSoil = V.MaxSoil;
		E.bTurf = V.bTurf;
		E.CrownRadius = V.CrownRadius;
		return E;
	}

	PG::FaunaEntry ToPure(const FAVSeaLifeEntry& F)
	{
		PG::FaunaEntry E;
		E.Species = ToStd(F.Species);
		E.GroupsPerHectare = F.GroupsPerHectare;
		E.GroupMin = F.GroupMin;
		E.GroupMax = F.GroupMax;
		E.MinTempC = F.MinTempC;
		E.MaxTempC = F.MaxTempC;
		E.MinDepth = F.MinDepth;
		E.MaxDepth = F.MaxDepth;
		E.ReefAffinity = F.ReefAffinity;
		E.KelpAffinity = F.KelpAffinity;
		E.bLake = F.bLake;
		return E;
	}

	FAVVegetationEntry FromPure(const PG::VegetationEntry& V)
	{
		FAVVegetationEntry E;
		E.Name = ToFName(V.Name);
		E.Kind = static_cast<EAVVegetationKind>(V.Kind);
		E.DensityPer100m2 = V.DensityPer100m2;
		E.MaxSlopeDegrees = DegreesFromSlope(V.MaxSlope);
		E.MinAltitude = V.MinAltitude;
		E.MaxAltitude = V.MaxAltitude;
		E.MinScale = V.MinScale;
		E.MaxScale = V.MaxScale;
		E.bAlignToNormal = V.bAlignToNormal;
		E.MaxLod = V.MaxLod;
		E.MinTempC = V.MinTempC;
		E.MaxTempC = V.MaxTempC;
		E.PatchSize = V.PatchSize;
		E.PatchCover = V.PatchCover;
		E.PatchSalt = V.PatchSalt;
		E.bAquatic = V.bAquatic;
		E.GrowHeight = V.GrowHeight;
		E.MinLight = V.MinLight;
		E.MaxLight = V.MaxLight;
		E.MinSoil = V.MinSoil;
		E.MaxSoil = V.MaxSoil;
		E.bTurf = V.bTurf;
		E.CrownRadius = V.CrownRadius;
		return E;
	}

	FAVNoiseLayer FromPure(const PG::NoiseLayer& L)
	{
		FAVNoiseLayer O;
		O.Kind = static_cast<EAVNoiseKind>(L.Kind);
		O.Wavelength = L.Wavelength;
		O.Octaves = L.Octaves;
		O.Lacunarity = L.Lacunarity;
		O.Gain = L.Gain;
		O.Erosion = L.Erosion;
		O.Salt = static_cast<int32>(static_cast<uint32>(L.Salt));
		return O;
	}
} // namespace

void UAVPlanetArchetype::ToPure(PG::PlanetArchetype& O) const
{
	O = PG::PlanetArchetype{};
	O.Name = ToStd(GetName());
	O.Description = ToStd(Description.ToString());
	O.Kind = static_cast<PG::WorldKind>(Kind);
	O.DefaultRadius = DefaultRadius;
	O.SurfaceGravity = SurfaceGravity;

	PG::TerrainShape& T = O.Terrain;
	T.Warp = ::ToPure(Terrain.Warp);
	T.WarpAmplitude = Terrain.WarpAmplitude;
	T.Continents = ::ToPure(Terrain.Continents);
	T.SeaLevelBias = Terrain.SeaLevelBias;
	T.LandHeight = Terrain.LandHeight;
	T.OceanDepth = Terrain.OceanDepth;
	T.bHasOcean = Terrain.bHasOcean;
	T.Mountains = ::ToPure(Terrain.Mountains);
	T.MountainHeight = Terrain.MountainHeight;
	T.MountainMaskStart = Terrain.MountainMaskStart;
	T.MountainMaskEnd = Terrain.MountainMaskEnd;
	T.Hills = ::ToPure(Terrain.Hills);
	T.HillHeight = Terrain.HillHeight;
	T.Detail = ::ToPure(Terrain.Detail);
	T.DetailHeight = Terrain.DetailHeight;
	T.Map.File = TCHAR_TO_UTF8(*Terrain.MapFile);
	T.Map.HeightScale = Terrain.MapHeightScale;
	T.Map.StartLatitude = Terrain.MapStartLatitude;
	T.Map.StartLongitude = Terrain.MapStartLongitude;

	PG::ClimateModel& C = O.Climate;
	C.EquatorTempC = Climate.EquatorTempC;
	C.PoleTempC = Climate.PoleTempC;
	C.LatitudeCurve = Climate.LatitudeCurve;
	C.LapseRatePerKm = Climate.LapseRatePerKm;
	C.TemperatureNoise = ::ToPure(Climate.TemperatureNoise);
	C.TemperatureNoiseC = Climate.TemperatureNoiseC;
	C.MoistureBase = Climate.MoistureBase;
	C.MoistureNoise = ::ToPure(Climate.MoistureNoise);
	C.MoistureNoiseAmount = Climate.MoistureNoiseAmount;
	C.ContinentalDrying = Climate.ContinentalDrying;
	C.InlandScale = Climate.InlandScale;

	for (const FAVBiomeDef& B : Biomes)
	{
		PG::BiomeDef P;
		P.Name = ToStd(B.Name);
		P.PreviewColor = ToRgb(B.PreviewColor);
		P.TempCenterC = B.TempCenterC;
		P.TempRangeC = B.TempRangeC;
		P.MoistureCenter = B.MoistureCenter;
		P.MoistureRange = B.MoistureRange;
		P.MinAltitude = B.MinAltitude;
		P.MaxAltitude = B.MaxAltitude;
		P.MinAltitudeFade = B.MinAltitudeFade;
		P.MaxAltitudeFade = B.MaxAltitudeFade;
		P.SurfaceMaterial = B.SurfaceMaterial;
		P.SubsurfaceMaterial = B.SubsurfaceMaterial;
		P.CliffMaterial = B.CliffMaterial;
		P.CoverMaterial = B.CoverMaterial;
		P.CoverDensity = B.CoverDensity;
		P.TrailTraffic = B.TrailTraffic;
		P.TrailWidth = B.TrailWidth;
		P.TrailDepth = B.TrailDepth;
		P.TrailMaterial = B.TrailMaterial;
		P.TrailBraid = B.TrailBraid;
		P.Pools = B.Pools;
		P.TopsoilDepth = B.TopsoilDepth;
		P.SoilDepth = B.SoilDepth;
		P.CliffSlope = SlopeFromDegrees(B.CliffSlopeDegrees);
		P.Relief = ::ToPure(B.Relief);
		P.ReliefHeight = B.ReliefHeight;
		for (const FAVVegetationEntry& V : B.Vegetation)
		{
			P.Vegetation.push_back(::ToPure(V));
		}
		O.Biomes.push_back(P);
	}
	for (const FAVSeaLifeEntry& F : Fauna)
	{
		O.Fauna.push_back(::ToPure(F));
	}
	O.BiomeBlendWidth = BiomeBlendWidth;
	O.BiomeAltitudeSoftness = BiomeAltitudeSoftness;

	for (const FAVStratum& S : Strata.Layers)
	{
		O.Strata.Layers.push_back({S.Material, S.Thickness});
	}
	O.Strata.BedrockMaterial = Strata.BedrockMaterial;
	O.Strata.Warp = ::ToPure(Strata.Warp);
	O.Strata.WarpAmplitude = Strata.WarpAmplitude;

	O.Caves.bEnabled = Caves.bEnabled;
	O.Caves.Tunnels = ::ToPure(Caves.Tunnels);
	O.Caves.Radius = Caves.Radius;
	O.Caves.MinDepth = Caves.MinDepth;
	O.Caves.MaxDepth = Caves.MaxDepth;
	O.Caves.RegionMask = ::ToPure(Caves.RegionMask);
	O.Caves.RegionThreshold = Caves.RegionThreshold;
	O.Caves.MaxLod = Caves.MaxLod;

	for (const FAVLandmarkLayer& L : Landmarks)
	{
		PG::LandmarkLayer P;
		P.Name = ToStd(L.Name);
		P.Kind = static_cast<PG::LandmarkKind>(L.Kind);
		P.CellSize = L.CellSize;
		P.Probability = L.Probability;
		P.RadiusMin = L.RadiusMin;
		P.RadiusMax = L.RadiusMax;
		P.HeightMin = L.HeightMin;
		P.HeightMax = L.HeightMax;
		P.DepthRatio = L.DepthRatio;
		P.RimRatio = L.RimRatio;
		P.Material = L.Material;
		O.Landmarks.push_back(P);
	}

	for (const FAVRuinLayer& L : Ruins)
	{
		PG::RuinLayer P;
		P.Name = ToStd(L.Name);
		for (const FName& N : L.Blueprints)
		{
			P.Blueprints.push_back(ToStd(N));
		}
		P.CellSize = L.CellSize;
		P.Probability = L.Probability;
		P.ScaleMin = L.ScaleMin;
		P.ScaleMax = L.ScaleMax;
		P.DecayMin = L.DecayMin;
		P.DecayMax = L.DecayMax;
		P.BurialMin = L.BurialMin;
		P.BurialMax = L.BurialMax;
		P.ErosionAmount = L.ErosionAmount;
		P.MaxSlope = L.MaxSlope;
		P.MinAltitude = L.MinAltitude;
		P.MaxAltitude = L.MaxAltitude;
		for (const FName& N : L.Biomes)
		{
			P.Biomes.push_back(ToStd(N));
		}
		P.StoneMaterial = L.StoneMaterial;
		P.CoverMaterial = L.CoverMaterial;
		P.CoverHeight = L.CoverHeight;
		P.CoverAmount = L.CoverAmount;
		P.bCoverFollowsMoisture = L.bCoverFollowsMoisture;
		P.GladeClear = L.GladeClear;
		P.GladeThin = L.GladeThin;
		P.BlendRadius = L.BlendRadius;
		O.Ruins.push_back(P);
	}

	PG::EcologyDef& Ec = O.Ecology;
	Ec.bEnabled = Ecology.bEnabled;
	Ec.GladeShare = Ecology.GladeShare;
	Ec.GladeTrees = Ecology.GladeTrees;
	Ec.SoilVariation = Ecology.SoilVariation;
	Ec.ShoreWetness = Ecology.ShoreWetness;
	Ec.SlopeDrying = Ecology.SlopeDrying;
	Ec.SunDrying = Ecology.SunDrying;
	Ec.Glades = ::ToPure(Ecology.Glades);
	Ec.Soil = ::ToPure(Ecology.Soil);
	Ec.SnowFromC = Ecology.SnowFromC;
	Ec.SnowFullC = Ecology.SnowFullC;
	Ec.SnowAltitude = Ecology.SnowAltitude;
	Ec.SnowMaterial = Ecology.SnowMaterial;
	O.Valleys.bEnabled = Valleys.bEnabled;
	O.Valleys.CellSize = Valleys.CellSize;
	O.Valleys.Probability = Valleys.Probability;
	O.Valleys.Reach = Valleys.Reach;
	O.Valleys.LakeRadiusMin = Valleys.LakeRadiusMin;
	O.Valleys.LakeRadiusMax = Valleys.LakeRadiusMax;
	O.Valleys.LakeDepth = Valleys.LakeDepth;
	O.Valleys.Tries = Valleys.Tries;
	O.Valleys.MinRugged = Valleys.MinRugged;
	O.Valleys.WallsMin = Valleys.WallsMin;
	O.Valleys.Sharpen = Valleys.Sharpen;
	O.Valleys.FallsMin = Valleys.FallsMin;
	O.Valleys.FallsMax = Valleys.FallsMax;
	O.Valleys.MinAltitude = Valleys.MinAltitude;
	O.Valleys.MaxAltitude = Valleys.MaxAltitude;
	O.Valleys.MinMoisture = Valleys.MinMoisture;
	O.Valleys.MinTempC = Valleys.MinTempC;
	O.Valleys.MaxTempC = Valleys.MaxTempC;
	O.Valleys.PeakChill = Valleys.PeakChill;
	O.Valleys.StreamMaterial = Valleys.StreamMaterial;
	O.Valleys.WetRockMaterial = Valleys.WetRockMaterial;
	O.Trails.bEnabled = Trails.bEnabled;
	O.Trails.CellSize = Trails.CellSize;
	O.Trails.MudSoil = Trails.MudSoil;
	O.Trails.MudMaterial = Trails.MudMaterial;

	PG::LakeDef& Lk = O.Lakes;
	Lk.bEnabled = Lakes.bEnabled;
	Lk.CellSize = Lakes.CellSize;
	Lk.Probability = Lakes.Probability;
	Lk.RadiusMin = Lakes.RadiusMin;
	Lk.RadiusMax = Lakes.RadiusMax;
	Lk.DepthRatio = Lakes.DepthRatio;
	Lk.MaxDepth = Lakes.MaxDepth;
	Lk.BankWidth = Lakes.BankWidth;
	Lk.BankHeight = Lakes.BankHeight;
	Lk.MinAltitude = Lakes.MinAltitude;
	Lk.MaxAltitude = Lakes.MaxAltitude;
	Lk.MaxSlope = SlopeFromDegrees(Lakes.MaxSlopeDegrees);
	Lk.MinMoisture = Lakes.MinMoisture;
	Lk.FreezeBelowC = Lakes.FreezeBelowC;
	Lk.BedMaterial = Lakes.BedMaterial;
	Lk.ShoreMaterial = Lakes.ShoreMaterial;
	Lk.ShoreBand = Lakes.ShoreBand;
	for (const FAVVegetationEntry& V : Lakes.ShoreVegetation)
	{
		Lk.ShoreVegetation.push_back(::ToPure(V));
	}
	Lk.ShoreVegetationInner = Lakes.ShoreVegetationInner;
	Lk.ShoreVegetationOuter = Lakes.ShoreVegetationOuter;

	PG::GasWorldDef& G = O.Gas;
	G.CoreRadiusFraction = Gas.CoreRadiusFraction;
	G.CoreMaterial = Gas.CoreMaterial;
	G.IslandCellSize = Gas.IslandCellSize;
	G.IslandProbability = Gas.IslandProbability;
	G.IslandRadiusMin = Gas.IslandRadiusMin;
	G.IslandRadiusMax = Gas.IslandRadiusMax;
	G.IslandAltitudeMin = Gas.IslandAltitudeMin;
	G.IslandAltitudeMax = Gas.IslandAltitudeMax;
	G.IslandDepthRatio = Gas.IslandDepthRatio;
	G.IslandTopThickness = Gas.IslandTopThickness;
	G.IslandNoise = ::ToPure(Gas.IslandNoise);
	G.IslandNoiseAmount = Gas.IslandNoiseAmount;
	G.IslandRockMaterial = Gas.IslandRockMaterial;
	for (const FColor& Band : Gas.BandColors)
	{
		G.BandColors.push_back(ToRgb(Band));
	}

	PG::AtmosphereDef& A = O.Atmosphere;
	A.SeaLevelDensity = Atmosphere.SeaLevelDensity;
	A.ScaleHeight = Atmosphere.ScaleHeight;
	A.SeaLevelPressure = Atmosphere.SeaLevelPressure;
	A.SeaLevelTemperatureK = Atmosphere.SeaLevelTemperatureK;
	A.bBreathable = Atmosphere.bBreathable;
	A.Composition = ToStd(Atmosphere.Composition);
	A.CloudCoverage = Atmosphere.CloudCoverage;
	A.SkyTint = ToRgb(Atmosphere.SkyTint);
	A.CloudBase = Atmosphere.CloudBase;
	A.CloudThickness = Atmosphere.CloudThickness;
	A.Precipitation = Atmosphere.Precipitation;
	A.Storminess = Atmosphere.Storminess;
	A.DustStorms = Atmosphere.DustStorms;
	A.WindSpeed = Atmosphere.WindSpeed;
	A.CloudTint = ToRgb(Atmosphere.CloudTint);
	A.DustColor = ToRgb(Atmosphere.DustColor);

	PG::WorldPossibilities& W = O.World;
	for (const FAVResourceDef& R : World.Resources)
	{
		PG::ResourceDef P;
		P.Name = ToStd(R.Name);
		P.HostBiome = ToStd(R.HostBiome);
		P.MinDepth = R.MinDepth;
		P.MaxDepth = R.MaxDepth;
		P.Abundance = R.Abundance;
		W.Resources.push_back(P);
	}
	for (const FName& H : World.Hazards) W.Hazards.push_back(ToStd(H));
	for (const FName& Act : World.Activities) W.Activities.push_back(ToStd(Act));
	W.MeanWindSpeed = World.MeanWindSpeed;
	W.Turbulence = World.Turbulence;
	W.RadioReception = World.RadioReception;
	W.RadioInterference = World.RadioInterference;

	PG::HazardProfileDef& Hp = O.HazardProfile;
	Hp.ClimateClass = ToStd(HazardProfile.ClimateClass);
	Hp.Cycle.BaselineSeverity = HazardProfile.BaselineSeverity;
	Hp.Cycle.SeverityAmplitude = HazardProfile.SeverityAmplitude;
	Hp.Cycle.PeriodHours = HazardProfile.PeriodHours;
	Hp.Cycle.TemperatureSwingC = HazardProfile.TemperatureSwingC;
	Hp.Cycle.MoistureSwing = HazardProfile.MoistureSwing;
	Hp.VentLandmarkLayer = HazardProfile.VentLandmarkLayer;
	for (const FAVHazardDef& U : HazardProfile.Hazards)
	{
		if (U.Kind == EAVHazardKind::None)
		{
			continue;
		}
		AV::Hazard::HazardDef H;
		H.Type = static_cast<AV::Hazard::Kind>(U.Kind);
		H.MeanIntervalHours = U.MeanIntervalHours;
		H.DurationMin = U.DurationMin;
		H.DurationMax = U.DurationMax;
		H.RadiusMin = U.RadiusMin;
		H.RadiusMax = U.RadiusMax;
		H.SeverityMin = U.SeverityMin;
		H.SeverityMax = U.SeverityMax;
		H.LatitudeMinDeg = U.LatitudeMinDeg;
		H.LatitudeMaxDeg = U.LatitudeMaxDeg;
		H.MoveSpeed = U.MoveSpeed;
		H.WarningLead = U.WarningLead;
		H.bCryo = U.bCryo;
		H.Ringing = U.Ringing;
		Hp.Hazards.push_back(H);
	}
}

void UAVPlanetArchetype::FromPure(const PG::PlanetArchetype& In)
{
	DisplayName = FText::FromString(ToFString(In.Name));
	Description = FText::FromString(ToFString(In.Description));
	Kind = static_cast<EAVWorldKind>(In.Kind);
	DefaultRadius = In.DefaultRadius;
	SurfaceGravity = In.SurfaceGravity;

	const PG::TerrainShape& T = In.Terrain;
	Terrain.Warp = ::FromPure(T.Warp);
	Terrain.WarpAmplitude = T.WarpAmplitude;
	Terrain.Continents = ::FromPure(T.Continents);
	Terrain.SeaLevelBias = T.SeaLevelBias;
	Terrain.LandHeight = T.LandHeight;
	Terrain.OceanDepth = T.OceanDepth;
	Terrain.bHasOcean = T.bHasOcean;
	Terrain.Mountains = ::FromPure(T.Mountains);
	Terrain.MountainHeight = T.MountainHeight;
	Terrain.MountainMaskStart = T.MountainMaskStart;
	Terrain.MountainMaskEnd = T.MountainMaskEnd;
	Terrain.Hills = ::FromPure(T.Hills);
	Terrain.HillHeight = T.HillHeight;
	Terrain.Detail = ::FromPure(T.Detail);
	Terrain.DetailHeight = T.DetailHeight;
	Terrain.MapFile = UTF8_TO_TCHAR(T.Map.File.c_str());
	Terrain.MapHeightScale = T.Map.HeightScale;
	Terrain.MapStartLatitude = T.Map.StartLatitude;
	Terrain.MapStartLongitude = T.Map.StartLongitude;

	const PG::ClimateModel& C = In.Climate;
	Climate.EquatorTempC = C.EquatorTempC;
	Climate.PoleTempC = C.PoleTempC;
	Climate.LatitudeCurve = C.LatitudeCurve;
	Climate.LapseRatePerKm = C.LapseRatePerKm;
	Climate.TemperatureNoise = ::FromPure(C.TemperatureNoise);
	Climate.TemperatureNoiseC = C.TemperatureNoiseC;
	Climate.MoistureBase = C.MoistureBase;
	Climate.MoistureNoise = ::FromPure(C.MoistureNoise);
	Climate.MoistureNoiseAmount = C.MoistureNoiseAmount;
	Climate.ContinentalDrying = C.ContinentalDrying;
	Climate.InlandScale = C.InlandScale;

	Biomes.Reset();
	for (const PG::BiomeDef& B : In.Biomes)
	{
		FAVBiomeDef& U = Biomes.AddDefaulted_GetRef();
		U.Name = ToFName(B.Name);
		U.PreviewColor = ToColor(B.PreviewColor);
		U.TempCenterC = B.TempCenterC;
		U.TempRangeC = B.TempRangeC;
		U.MoistureCenter = B.MoistureCenter;
		U.MoistureRange = B.MoistureRange;
		U.MinAltitude = B.MinAltitude;
		U.MaxAltitude = B.MaxAltitude;
		U.MinAltitudeFade = B.MinAltitudeFade;
		U.MaxAltitudeFade = B.MaxAltitudeFade;
		U.SurfaceMaterial = B.SurfaceMaterial;
		U.SubsurfaceMaterial = B.SubsurfaceMaterial;
		U.CliffMaterial = B.CliffMaterial;
		U.CoverMaterial = B.CoverMaterial;
		U.CoverDensity = B.CoverDensity;
		U.TrailTraffic = B.TrailTraffic;
		U.TrailWidth = B.TrailWidth;
		U.TrailDepth = B.TrailDepth;
		U.TrailMaterial = B.TrailMaterial;
		U.TrailBraid = B.TrailBraid;
		U.Pools = B.Pools;
		U.TopsoilDepth = B.TopsoilDepth;
		U.SoilDepth = B.SoilDepth;
		U.CliffSlopeDegrees = DegreesFromSlope(B.CliffSlope);
		U.Relief = ::FromPure(B.Relief);
		U.ReliefHeight = B.ReliefHeight;
		for (const PG::VegetationEntry& V : B.Vegetation)
		{
			U.Vegetation.Add(::FromPure(V));
		}
	}
	Fauna.Reset();
	for (const PG::FaunaEntry& F : In.Fauna)
	{
		Fauna.Add(AV::PlanetGen::ToSeaLifeEntry(F));
	}
	BiomeBlendWidth = In.BiomeBlendWidth;
	BiomeAltitudeSoftness = In.BiomeAltitudeSoftness;

	Strata.Layers.Reset();
	for (const PG::Stratum& S : In.Strata.Layers)
	{
		FAVStratum& U = Strata.Layers.AddDefaulted_GetRef();
		U.Material = S.Material;
		U.Thickness = S.Thickness;
	}
	Strata.BedrockMaterial = In.Strata.BedrockMaterial;
	Strata.Warp = ::FromPure(In.Strata.Warp);
	Strata.WarpAmplitude = In.Strata.WarpAmplitude;

	Caves.bEnabled = In.Caves.bEnabled;
	Caves.Tunnels = ::FromPure(In.Caves.Tunnels);
	Caves.Radius = In.Caves.Radius;
	Caves.MinDepth = In.Caves.MinDepth;
	Caves.MaxDepth = In.Caves.MaxDepth;
	Caves.RegionMask = ::FromPure(In.Caves.RegionMask);
	Caves.RegionThreshold = In.Caves.RegionThreshold;
	Caves.MaxLod = In.Caves.MaxLod;

	Landmarks.Reset();
	for (const PG::LandmarkLayer& L : In.Landmarks)
	{
		FAVLandmarkLayer& U = Landmarks.AddDefaulted_GetRef();
		U.Name = ToFName(L.Name);
		U.Kind = static_cast<EAVLandmarkKind>(L.Kind);
		U.CellSize = L.CellSize;
		U.Probability = L.Probability;
		U.RadiusMin = L.RadiusMin;
		U.RadiusMax = L.RadiusMax;
		U.HeightMin = L.HeightMin;
		U.HeightMax = L.HeightMax;
		U.DepthRatio = L.DepthRatio;
		U.RimRatio = L.RimRatio;
		U.Material = L.Material;
	}

	Ruins.Reset();
	for (const PG::RuinLayer& L : In.Ruins)
	{
		FAVRuinLayer& U = Ruins.AddDefaulted_GetRef();
		U.Name = ToFName(L.Name);
		for (const std::string& N : L.Blueprints)
		{
			U.Blueprints.Add(ToFName(N));
		}
		U.CellSize = L.CellSize;
		U.Probability = L.Probability;
		U.ScaleMin = L.ScaleMin;
		U.ScaleMax = L.ScaleMax;
		U.DecayMin = L.DecayMin;
		U.DecayMax = L.DecayMax;
		U.BurialMin = L.BurialMin;
		U.BurialMax = L.BurialMax;
		U.ErosionAmount = L.ErosionAmount;
		U.MaxSlope = L.MaxSlope;
		U.MinAltitude = L.MinAltitude;
		U.MaxAltitude = L.MaxAltitude;
		for (const std::string& N : L.Biomes)
		{
			U.Biomes.Add(ToFName(N));
		}
		U.StoneMaterial = L.StoneMaterial;
		U.CoverMaterial = L.CoverMaterial;
		U.CoverHeight = L.CoverHeight;
		U.CoverAmount = L.CoverAmount;
		U.bCoverFollowsMoisture = L.bCoverFollowsMoisture;
		U.GladeClear = L.GladeClear;
		U.GladeThin = L.GladeThin;
		U.BlendRadius = L.BlendRadius;
	}

	const PG::EcologyDef& Ec = In.Ecology;
	Ecology.bEnabled = Ec.bEnabled;
	Ecology.GladeShare = Ec.GladeShare;
	Ecology.GladeTrees = Ec.GladeTrees;
	Ecology.SoilVariation = Ec.SoilVariation;
	Ecology.ShoreWetness = Ec.ShoreWetness;
	Ecology.SlopeDrying = Ec.SlopeDrying;
	Ecology.SunDrying = Ec.SunDrying;
	Ecology.Glades = ::FromPure(Ec.Glades);
	Ecology.Soil = ::FromPure(Ec.Soil);
	Ecology.SnowFromC = Ec.SnowFromC;
	Ecology.SnowFullC = Ec.SnowFullC;
	Ecology.SnowAltitude = Ec.SnowAltitude;
	Ecology.SnowMaterial = Ec.SnowMaterial;
	Valleys.bEnabled = In.Valleys.bEnabled;
	Valleys.CellSize = In.Valleys.CellSize;
	Valleys.Probability = In.Valleys.Probability;
	Valleys.Reach = In.Valleys.Reach;
	Valleys.LakeRadiusMin = In.Valleys.LakeRadiusMin;
	Valleys.LakeRadiusMax = In.Valleys.LakeRadiusMax;
	Valleys.LakeDepth = In.Valleys.LakeDepth;
	Valleys.Tries = In.Valleys.Tries;
	Valleys.MinRugged = In.Valleys.MinRugged;
	Valleys.WallsMin = In.Valleys.WallsMin;
	Valleys.Sharpen = In.Valleys.Sharpen;
	Valleys.FallsMin = In.Valleys.FallsMin;
	Valleys.FallsMax = In.Valleys.FallsMax;
	Valleys.MinAltitude = In.Valleys.MinAltitude;
	Valleys.MaxAltitude = In.Valleys.MaxAltitude;
	Valleys.MinMoisture = In.Valleys.MinMoisture;
	Valleys.MinTempC = In.Valleys.MinTempC;
	Valleys.MaxTempC = In.Valleys.MaxTempC;
	Valleys.PeakChill = In.Valleys.PeakChill;
	Valleys.StreamMaterial = In.Valleys.StreamMaterial;
	Valleys.WetRockMaterial = In.Valleys.WetRockMaterial;
	Trails.bEnabled = In.Trails.bEnabled;
	Trails.CellSize = In.Trails.CellSize;
	Trails.MudSoil = In.Trails.MudSoil;
	Trails.MudMaterial = In.Trails.MudMaterial;

	const PG::LakeDef& Lk = In.Lakes;
	Lakes.bEnabled = Lk.bEnabled;
	Lakes.CellSize = Lk.CellSize;
	Lakes.Probability = Lk.Probability;
	Lakes.RadiusMin = Lk.RadiusMin;
	Lakes.RadiusMax = Lk.RadiusMax;
	Lakes.DepthRatio = Lk.DepthRatio;
	Lakes.MaxDepth = Lk.MaxDepth;
	Lakes.BankWidth = Lk.BankWidth;
	Lakes.BankHeight = Lk.BankHeight;
	Lakes.MinAltitude = Lk.MinAltitude;
	Lakes.MaxAltitude = Lk.MaxAltitude;
	Lakes.MaxSlopeDegrees = DegreesFromSlope(Lk.MaxSlope);
	Lakes.MinMoisture = Lk.MinMoisture;
	Lakes.FreezeBelowC = Lk.FreezeBelowC;
	Lakes.BedMaterial = Lk.BedMaterial;
	Lakes.ShoreMaterial = Lk.ShoreMaterial;
	Lakes.ShoreBand = Lk.ShoreBand;
	Lakes.ShoreVegetation.Reset();
	for (const PG::VegetationEntry& V : Lk.ShoreVegetation)
	{
		Lakes.ShoreVegetation.Add(::FromPure(V));
	}
	Lakes.ShoreVegetationInner = Lk.ShoreVegetationInner;
	Lakes.ShoreVegetationOuter = Lk.ShoreVegetationOuter;

	const PG::GasWorldDef& G = In.Gas;
	Gas.CoreRadiusFraction = G.CoreRadiusFraction;
	Gas.CoreMaterial = G.CoreMaterial;
	Gas.IslandCellSize = G.IslandCellSize;
	Gas.IslandProbability = G.IslandProbability;
	Gas.IslandRadiusMin = G.IslandRadiusMin;
	Gas.IslandRadiusMax = G.IslandRadiusMax;
	Gas.IslandAltitudeMin = G.IslandAltitudeMin;
	Gas.IslandAltitudeMax = G.IslandAltitudeMax;
	Gas.IslandDepthRatio = G.IslandDepthRatio;
	Gas.IslandTopThickness = G.IslandTopThickness;
	Gas.IslandNoise = ::FromPure(G.IslandNoise);
	Gas.IslandNoiseAmount = G.IslandNoiseAmount;
	Gas.IslandRockMaterial = G.IslandRockMaterial;
	Gas.BandColors.Reset();
	for (const PG::Rgb8& Band : G.BandColors)
	{
		Gas.BandColors.Add(ToColor(Band));
	}

	const PG::AtmosphereDef& A = In.Atmosphere;
	Atmosphere.SeaLevelDensity = A.SeaLevelDensity;
	Atmosphere.ScaleHeight = A.ScaleHeight;
	Atmosphere.SeaLevelPressure = A.SeaLevelPressure;
	Atmosphere.SeaLevelTemperatureK = A.SeaLevelTemperatureK;
	Atmosphere.bBreathable = A.bBreathable;
	Atmosphere.Composition = ToFString(A.Composition);
	Atmosphere.CloudCoverage = A.CloudCoverage;
	Atmosphere.SkyTint = ToColor(A.SkyTint);
	Atmosphere.CloudBase = A.CloudBase;
	Atmosphere.CloudThickness = A.CloudThickness;
	Atmosphere.Precipitation = A.Precipitation;
	Atmosphere.Storminess = A.Storminess;
	Atmosphere.DustStorms = A.DustStorms;
	Atmosphere.WindSpeed = A.WindSpeed;
	Atmosphere.CloudTint = ToColor(A.CloudTint);
	Atmosphere.DustColor = ToColor(A.DustColor);

	World.Resources.Reset();
	for (const PG::ResourceDef& R : In.World.Resources)
	{
		FAVResourceDef& U = World.Resources.AddDefaulted_GetRef();
		U.Name = ToFName(R.Name);
		U.HostBiome = ToFName(R.HostBiome);
		U.MinDepth = R.MinDepth;
		U.MaxDepth = R.MaxDepth;
		U.Abundance = R.Abundance;
	}
	World.Hazards.Reset();
	for (const std::string& H : In.World.Hazards) World.Hazards.Add(ToFName(H));
	World.Activities.Reset();
	for (const std::string& Act : In.World.Activities) World.Activities.Add(ToFName(Act));
	World.MeanWindSpeed = In.World.MeanWindSpeed;
	World.Turbulence = In.World.Turbulence;
	World.RadioReception = In.World.RadioReception;
	World.RadioInterference = In.World.RadioInterference;

	const PG::HazardProfileDef& Hp = In.HazardProfile;
	HazardProfile = FAVHazardProfile();
	HazardProfile.ClimateClass = ToFString(Hp.ClimateClass);
	HazardProfile.BaselineSeverity = Hp.Cycle.BaselineSeverity;
	HazardProfile.SeverityAmplitude = Hp.Cycle.SeverityAmplitude;
	HazardProfile.PeriodHours = Hp.Cycle.PeriodHours;
	HazardProfile.TemperatureSwingC = Hp.Cycle.TemperatureSwingC;
	HazardProfile.MoistureSwing = Hp.Cycle.MoistureSwing;
	HazardProfile.VentLandmarkLayer = Hp.VentLandmarkLayer;
	for (const AV::Hazard::HazardDef& H : Hp.Hazards)
	{
		FAVHazardDef& U = HazardProfile.Hazards.AddDefaulted_GetRef();
		U.Kind = static_cast<EAVHazardKind>(H.Type);
		U.MeanIntervalHours = H.MeanIntervalHours;
		U.DurationMin = H.DurationMin;
		U.DurationMax = H.DurationMax;
		U.RadiusMin = H.RadiusMin;
		U.RadiusMax = H.RadiusMax;
		U.SeverityMin = H.SeverityMin;
		U.SeverityMax = H.SeverityMax;
		U.LatitudeMinDeg = H.LatitudeMinDeg;
		U.LatitudeMaxDeg = H.LatitudeMaxDeg;
		U.MoveSpeed = H.MoveSpeed;
		U.WarningLead = H.WarningLead;
		U.bCryo = H.bCryo;
		U.Ringing = H.Ringing;
	}
}

PG::PlanetArchetype UAVPlanetArchetype::MakePresetPure(EAVPlanetPreset Preset)
{
	return PG::Presets::Make(static_cast<PG::Presets::Id>(Preset));
}

#if WITH_EDITOR
void UAVPlanetArchetype::LoadPreset()
{
	Modify();
	FromPure(MakePresetPure(PresetToLoad));
	MarkPackageDirty();
}

EDataValidationResult UAVPlanetArchetype::IsDataValid(FDataValidationContext& Context) const
{
	EDataValidationResult Result = Super::IsDataValid(Context);
	PG::PlanetArchetype Pure;
	ToPure(Pure);
	for (const std::string& Error : Pure.Validate())
	{
		Context.AddError(FText::FromString(ToFString(Error)));
		Result = EDataValidationResult::Invalid;
	}
	return Result;
}
#endif

#undef LOCTEXT_NAMESPACE
