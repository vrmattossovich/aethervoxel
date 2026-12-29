// Copyright AetherVoxel. All rights reserved.

#include "AVWeatherSubsystem.h"
#include "AVRenderSettings.h"
#include "AVHazardSubsystem.h"
#include "AVAtmosphereSubsystem.h"

#include "AVCoreConversions.h"
#include "AVCoreModule.h"
#include "Debug/AVDebugSubsystem.h"
#include "Debug/AVStats.h"
#include "Events/AVCoreEvents.h"
#include "Frames/AVFrameSubsystem.h"
#include "Pure/AVGasGiantDepth.h"
#include "Pure/AVGeographic.h"
#include "Pure/AVSolar.h"
#include "Services/AVServiceRegistry.h"
#include "Time/AVUniversalClockSubsystem.h"

#include "Async/ParallelFor.h"
#include "Misc/Crc.h"
#include "Camera/PlayerCameraManager.h"
#include "Engine/Texture2D.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "GameFramework/PlayerController.h"
#include "HAL/IConsoleManager.h"
#include "HAL/PlatformTime.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Materials/MaterialInterface.h"
#include "ProceduralMeshComponent.h"
#include "TextureResource.h"

DECLARE_CYCLE_STAT(TEXT("Weather update"), STAT_AV_WeatherUpdate, STATGROUP_AetherVoxel);

namespace W = AV::Render::Weather;

static TAutoConsoleVariable<bool> CVarWeatherEnable(TEXT("AV.Weather.Enable"), true,
	TEXT("Planetary weather: cloud atlas, rain/snow/dust, wetness, lightning."));
static TAutoConsoleVariable<float> CVarAtlasSeconds(TEXT("AV.Weather.AtlasSeconds"), 2.0f,
	TEXT("Real seconds between weather atlas rebuilds (sooner under time warp: at most 120 game seconds apart)."));
static TAutoConsoleVariable<float> CVarEnvWind(TEXT("AV.Weather.Wind"), 1.0f,
	TEXT("Scale of the weather wind handed to IAVEnvironmentQuery users (aircraft, player, audio); 0 = calm."));
static TAutoConsoleVariable<bool> CVarPrecipVisuals(TEXT("AV.Weather.Precipitation"), true,
	TEXT("Draw rain, snow and blowing dust around the camera."));
static TAutoConsoleVariable<bool> CVarLightning(TEXT("AV.Weather.Lightning"), true, TEXT("Lightning flashes and FAVLightningEvent."));
static TAutoConsoleVariable<float> CVarForceRain(TEXT("AV.Weather.ForceRain"), -1.0f,
	TEXT("Debug: force precipitation at the camera to this 0..1 value (-1 = off). Snow below freezing."));
static TAutoConsoleVariable<float> CVarForceDust(TEXT("AV.Weather.ForceDust"), -1.0f, TEXT("Debug: force dust at the camera (-1 = off)."));
static TAutoConsoleVariable<float> CVarForceRadius(TEXT("AV.Weather.ForceRadiusKm"), 20.0f,
	TEXT("Debug: radius of the forced-weather zone. It is anchored where the camera was when a Force value changed, so you can fly out and look at it."));
static TAutoConsoleVariable<float> CVarCloudWarpCap(TEXT("AV.Clouds.MaxVisualWarp"), 8.0f,
	TEXT("Cloud noise drifts at most this many times real-time speed during time warp (faster drift defeats temporal reprojection: grainy, blocky clouds)."));
static TAutoConsoleVariable<float> CVarForceStorm(TEXT("AV.Weather.ForceStorm"), -1.0f, TEXT("Debug: force storm activity at the camera (-1 = off)."));

static TAutoConsoleVariable<float> CVarForceTemperature(TEXT("AV.Weather.ForceTemperature"), 1000.0f,
	TEXT("Debug: ground temperature in the forced-weather zone, C (1000 = off). Below 1 C precipitation is snow; below 0 C it stays."));
static TAutoConsoleVariable<float> CVarForceWind(TEXT("AV.Weather.ForceWind"), -1.0f,
	TEXT("Debug: surface wind speed in the forced-weather zone, m/s (-1 = off). Loose snow drifts above about 5 m/s."));

static FAutoConsoleCommandWithWorldAndArgs GSnowCoverCmd(TEXT("AV.Weather.SnowCover"),
	TEXT("AV.Weather.SnowCover <0..1>: put that much fresh snow on the ground here now (1 = 25 cm). It then grows with snowfall and melts above 0 C (see AV.Weather.ForceTemperature)."),
	FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
	{
		if (UAVWeatherSubsystem* Weather = World && Args.Num() > 0 ? World->GetSubsystem<UAVWeatherSubsystem>() : nullptr)
		{
			Weather->SetSnowCover(FCString::Atof(*Args[0]));
		}
	}));

static FAutoConsoleCommandWithWorldAndArgs GWetnessCmd(TEXT("AV.Weather.Wetness"),
	TEXT("AV.Weather.Wetness <0..1>: make the ground here that wet now (0.25 = a minute of heavy rain, 1 = puddles everywhere). Rain adds to it, and it dries in about 20 minutes."),
	FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
	{
		if (UAVWeatherSubsystem* Weather = World && Args.Num() > 0 ? World->GetSubsystem<UAVWeatherSubsystem>() : nullptr)
		{
			Weather->SetWetness(FCString::Atof(*Args[0]));
		}
	}));

namespace
{
	constexpr int32 NumRings = 3;
	constexpr float RingRadiusM[NumRings] = {4.0f, 10.0f, 24.0f};

	/** Open cylinder (no caps) of unit height along +Z, UV0 in metres, UV1.x = ring index. */
	void BuildRainCylinders(TArray<FVector>& V, TArray<int32>& T, TArray<FVector>& N, TArray<FVector2D>& UV0, TArray<FVector2D>& UV1)
	{
		constexpr int32 Segments = 40;
		for (int32 R = 0; R < NumRings; ++R)
		{
			const float Radius = RingRadiusM[R];
			const float Half = Radius * 1.5f; // taller than wide: the camera sees no ends at normal pitch
			const int32 Base = V.Num();
			for (int32 S = 0; S <= Segments; ++S)
			{
				const float A = float(S) / Segments * 2.0f * PI;
				const FVector Dir(FMath::Cos(A), FMath::Sin(A), 0.0f);
				for (int32 K = 0; K < 2; ++K)
				{
					const float Z = K == 0 ? -Half : Half;
					V.Add(Dir * Radius * AV::MetresToUU + FVector(0, 0, Z * AV::MetresToUU));
					N.Add(-Dir);
					UV0.Add(FVector2D(float(S) / Segments * 2.0f * PI * Radius, Z));
					UV1.Add(FVector2D(float(R), Radius));
				}
			}
			for (int32 S = 0; S < Segments; ++S)
			{
				const int32 A0 = Base + 2 * S, A1 = A0 + 1, B0 = A0 + 2, B1 = A0 + 3;
				T.Append({A0, B0, A1, A1, B0, B1});
			}
		}
	}
} // namespace

bool UAVWeatherSubsystem::DoesSupportWorldType(const EWorldType::Type WorldType) const
{
	return WorldType == EWorldType::Game || WorldType == EWorldType::PIE;
}

TStatId UAVWeatherSubsystem::GetStatId() const
{
	RETURN_QUICK_DECLARE_CYCLE_STAT(UAVWeatherSubsystem, STATGROUP_Tickables);
}

void UAVWeatherSubsystem::Initialize(FSubsystemCollectionBase& Collection)
{
	Super::Initialize(Collection);
	Collection.InitializeDependency<UAVFrameSubsystem>();
	Collection.InitializeDependency<UAVServiceRegistry>();
	Collection.InitializeDependency<UAVEventBus>();
	Collection.InitializeDependency<UAVDebugSubsystem>();
	Collection.InitializeDependency<UAVUniversalClockSubsystem>();
}

void UAVWeatherSubsystem::OnWorldBeginPlay(UWorld& InWorld)
{
	Super::OnWorldBeginPlay(InWorld);
	if (UAVEventBus* Bus = UAVEventBus::Get(this))
	{
		HandoffHandle = Bus->Subscribe<FAVFrameHandoffEvent>([this](const FAVFrameHandoffEvent&) { bBodyDirty = true; });
		ServiceHandle = Bus->Subscribe<FAVServiceChangedEvent>([this](const FAVServiceChangedEvent& E)
		{
			if (E.Interface == UAVPlanetSurface::StaticClass())
			{
				bBodyDirty = true;
			}
			else if (E.Interface == UAVEnvironmentQuery::StaticClass())
			{
				ResolveBaseEnvironment();
			}
		});
	}
	if (UAVDebugSubsystem* Debug = InWorld.GetSubsystem<UAVDebugSubsystem>())
	{
		OverlayHandle = Debug->OnCollectOverlayLines.AddUObject(this, &UAVWeatherSubsystem::CollectOverlay);
	}
	if (UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this))
	{
		Registry->Register<IAVWeatherQuery>(this, NAME_None, 0);
		Registry->Register<IAVEnvironmentQuery>(this, NAME_None, AV::DefaultServicePriority);
	}
	ResolveBaseEnvironment();
}

void UAVWeatherSubsystem::ResolveBaseEnvironment()
{
	BaseEnvironment.Reset();
	if (const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this))
	{
		TArray<UObject*> All;
		Registry->GetAllRaw(UAVEnvironmentQuery::StaticClass(), All);
		for (UObject* O : All) // highest priority first; skip ourselves
		{
			if (O && O != this)
			{
				BaseEnvironment = O;
				break;
			}
		}
	}
}

void UAVWeatherSubsystem::Deinitialize()
{
	if (bClimateInFlight)
	{
		ClimateJob.Wait();
		bClimateInFlight = false;
	}
	if (bAtlasInFlight)
	{
		AtlasJob.Wait();
		bAtlasInFlight = false;
	}
	if (UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this))
	{
		Registry->Unregister<IAVWeatherQuery>(this, NAME_None);
		Registry->Unregister<IAVEnvironmentQuery>(this, NAME_None);
	}
	if (UAVEventBus* Bus = UAVEventBus::Get(this))
	{
		Bus->Unsubscribe(HandoffHandle);
		Bus->Unsubscribe(ServiceHandle);
	}
	if (UAVDebugSubsystem* Debug = GetWorld() ? GetWorld()->GetSubsystem<UAVDebugSubsystem>() : nullptr)
	{
		Debug->OnCollectOverlayLines.Remove(OverlayHandle);
	}
	Super::Deinitialize();
}

bool UAVWeatherSubsystem::CameraFrameLocal(AV::DVec3& Out, FVector* OutEngine) const
{
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const UWorld* World = GetWorld();
	const APlayerController* PC = World ? World->GetFirstPlayerController() : nullptr;
	if (!Frames || !PC || !PC->PlayerCameraManager)
	{
		return false;
	}
	const FVector Cam = PC->PlayerCameraManager->GetCameraLocation();
	Out = Frames->EngineToFrameLocal(Cam);
	if (OutEngine)
	{
		*OutEngine = Cam;
	}
	return true;
}

// --- Body, climate, atlas ----------------------------------------------------------------------

void UAVWeatherSubsystem::ResetBody()
{
	bBodyDirty = false;
	if (bClimateInFlight)
	{
		ClimateJob.Wait();
		bClimateInFlight = false;
	}
	if (bAtlasInFlight)
	{
		AtlasJob.Wait();
		bAtlasInFlight = false;
	}
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	ActiveBody = Frames ? Frames->GetActiveFrameId() : NAME_None;
	SurfaceObject = Registry ? Registry->GetRaw(UAVPlanetSurface::StaticClass(), ActiveBody) : nullptr;
	const IAVPlanetSurface* S = GetSurface();
	Climate.Reset();
	AtlasCpu.Reset();
	AtlasBuiltForTime = -1.0e30;
	Local = FAVLocalWeather();
	bGroundAnchor = false;
	bGroundTemperature = false;
	NextCoverCheckSeconds = 0.0;
	Atmosphere = FAVAtmosphereInfo();
	bHasAtmosphere = S && S->GetAtmosphere(Atmosphere);

	Params = W::WorldParams();
	Params.bHasAtmosphere = bHasAtmosphere;
	bGasGiant = false;
	ForceApplied[0] = ForceApplied[1] = ForceApplied[2] = ForceApplied[3] = -2.0f; // re-anchor on the new body
	if (S)
	{
		// FName hashes differ between runs; the body name string does not.
		Params.Seed = AV::Mix64(uint64(FCrc::StrCrc32(*ActiveBody.ToString())) ^ 0x57EA7E4ull);
		Params.Radius = S->GetMeanRadius();
		Params.Coverage = Atmosphere.CloudCoverage;
		Params.Precipitation = Atmosphere.Precipitation;
		Params.Storminess = Atmosphere.Storminess;
		Params.DustStorms = Atmosphere.DustStorms;
		Params.WindSpeed = Atmosphere.WindSpeed;
		Params.CloudBase = FMath::Max(0.0, Atmosphere.CloudBase);
		Params.CloudTop = Params.CloudBase + FMath::Max(500.0, Atmosphere.CloudThickness);
		Params.ScaleHeight = FMath::Max(1000.0, Atmosphere.ScaleHeight);
		bGasGiant = bHasAtmosphere && !S->HasSolidSurface();
		if (bGasGiant)
		{
			GasParams = AV::GasGiant::MakeParams(Atmosphere, ActiveBody);
		}
		StartClimate();
	}
	UE_LOG(LogAetherVoxel, Log, TEXT("AVRender: weather for %s: %s (cover %.2f, rain x%.2f, storms %.2f, dust %.2f, wind %.0f m/s)."),
		*ActiveBody.ToString(), bHasAtmosphere ? TEXT("on") : TEXT("none"), Params.Coverage, Params.Precipitation,
		Params.Storminess, Params.DustStorms, Params.WindSpeed);
}

void UAVWeatherSubsystem::StartClimate()
{
	const IAVPlanetSurface* S = GetSurface();
	if (!S || !bHasAtmosphere)
	{
		return;
	}
	const FName Body = ActiveBody;
	bClimateInFlight = true;
	const double Start = FPlatformTime::Seconds();
	ClimateJob = UE::Tasks::Launch(UE_SOURCE_LOCATION, [S, Body, Start, this]()
	{
		TSharedPtr<FClimateCache, ESPMode::ThreadSafe> Out = MakeShared<FClimateCache, ESPMode::ThreadSafe>();
		Out->Body = Body;
		W::Atlas A;
		A.FaceSize = FaceSize;
		const int32 Wd = A.Width(), Ht = A.Height();
		Out->Texels.SetNum(Wd * Ht);
		const bool bSolid = S->HasSolidSurface();
		// One query per texel at a coarse LOD (climate is smooth); rows in parallel.
		ParallelFor(Ht, [&](int32 Y)
		{
			for (int32 X = 0; X < Wd; ++X)
			{
				const AV::DVec3 D = A.TexelDirection(X, Y);
				W::Climate& C = Out->Texels[Y * Wd + X];
				if (!bSolid)
				{
					C.Moisture = 0.7;
					C.TemperatureC = -60.0; // deep, cold cloud decks: ammonia snow
					C.bWater = false;
					continue;
				}
				const FAVSurfacePoint P = S->QuerySurface(FVector3d(D.X, D.Y, D.Z), 6);
				C.Moisture = P.Moisture;
				C.TemperatureC = P.TemperatureC;
				C.bWater = P.bUnderwater;
			}
		});
		ClimateMs = (FPlatformTime::Seconds() - Start) * 1000.0;
		return Out;
	}, UE::Tasks::ETaskPriority::BackgroundNormal);
}

W::Climate UAVWeatherSubsystem::ClimateAt(const AV::DVec3& Dir) const
{
	if (!Climate.IsValid())
	{
		return W::Climate();
	}
	W::Atlas A;
	A.FaceSize = FaceSize;
	double X = 0.0, Y = 0.0;
	A.DirectionToTexel(Dir, X, Y);
	const int32 IX = FMath::Clamp(int32(X), 0, A.Width() - 1);
	const int32 IY = FMath::Clamp(int32(Y), 0, A.Height() - 1);
	return Climate->Texels[IY * A.Width() + IX];
}

void UAVWeatherSubsystem::StartAtlas(double UniversalTime)
{
	if (!Climate.IsValid())
	{
		return;
	}
	bAtlasInFlight = true;
	AtlasBuiltForTime = UniversalTime;
	TSharedPtr<FClimateCache, ESPMode::ThreadSafe> Cl = Climate;
	const W::WorldParams P = Params;
	const double Start = FPlatformTime::Seconds();
	AtlasJob = UE::Tasks::Launch(UE_SOURCE_LOCATION, [Cl, P, UniversalTime, Start, this]()
	{
		W::Atlas A;
		A.FaceSize = FaceSize;
		TSharedPtr<TArray<uint8>, ESPMode::ThreadSafe> Out = MakeShared<TArray<uint8>, ESPMode::ThreadSafe>();
		Out->SetNumZeroed(A.Width() * A.Height() * 4);
		constexpr int32 Band = 13;
		const int32 Bands = (A.Height() + Band - 1) / Band;
		ParallelFor(Bands, [&](int32 B)
		{
			const int32 R0 = B * Band, R1 = FMath::Min(A.Height(), R0 + Band);
			W::FillAtlasRows(A, P, UniversalTime, [&](int I) { return Cl->Texels[I]; }, R0, R1, Out->GetData());
		});
		LastAtlasMs = (FPlatformTime::Seconds() - Start) * 1000.0;
		return Out;
	}, UE::Tasks::ETaskPriority::BackgroundNormal);
}

void UAVWeatherSubsystem::UploadAtlas(const TArray<uint8>& Rgba)
{
	W::Atlas A;
	A.FaceSize = FaceSize;
	const int32 Wd = A.Width(), Ht = A.Height();
	if (!WeatherTexture)
	{
		WeatherTexture = UTexture2D::CreateTransient(Wd, Ht, PF_R8G8B8A8, TEXT("AV_WeatherAtlas"));
		if (!WeatherTexture)
		{
			return;
		}
		WeatherTexture->SRGB = false;
		WeatherTexture->Filter = TF_Bilinear;
		WeatherTexture->AddressX = TA_Clamp;
		WeatherTexture->AddressY = TA_Clamp;
		WeatherTexture->CompressionSettings = TC_VectorDisplacementmap;
		WeatherTexture->NeverStream = true;
		WeatherTexture->UpdateResource();
	}
	// UpdateTextureRegions copies from our buffer on the render thread: hand it its own copy.
	TArray<uint8>* Copy = new TArray<uint8>(Rgba);
	FUpdateTextureRegion2D* Region = new FUpdateTextureRegion2D(0, 0, 0, 0, uint32(Wd), uint32(Ht));
	WeatherTexture->UpdateTextureRegions(0, 1, Region, uint32(Wd * 4), 4, Copy->GetData(),
		[Copy](uint8*, const FUpdateTextureRegion2D* Regions)
		{
			delete Copy;
			delete Regions;
		});
	++AtlasesBuilt;
}

bool UAVWeatherSubsystem::HasRainShaftsWithin(double DistanceM) const
{
	AV::DVec3 Cam;
	if (!AtlasCpu.IsValid() || !CameraFrameLocal(Cam))
	{
		return true;
	}
	W::Atlas A;
	A.FaceSize = FaceSize;
	const double Radius = Cam.Length();
	if (AtlasCpu->Num() != A.Width() * A.Height() * 4 || Radius < 1.0)
	{
		return true;
	}
	return W::AnyShaftsNear(A, AtlasCpu->GetData(), Cam, DistanceM / Radius);
}

// --- Query -------------------------------------------------------------------------------------

FAVEnvironmentSample UAVWeatherSubsystem::QueryEnvironment(const FVector& EnginePosition) const
{
	FAVEnvironmentSample Out;
	const IAVEnvironmentQuery* Base = Cast<IAVEnvironmentQuery>(BaseEnvironment.Get());
	if (Base)
	{
		Out = Base->QueryEnvironment(EnginePosition);
	}
	const float Scale = CVarEnvWind.GetValueOnAnyThread();
	if (!IsInGameThread() || !bHasAtmosphere || Scale <= 0.0f || !CVarWeatherEnable.GetValueOnAnyThread())
	{
		return Out;
	}
	if (!Out.BodyId.IsNone() && Out.BodyId != ActiveBody)
	{
		return Out; // a sample in another body's frame (mid-handoff)
	}
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const UAVUniversalClockSubsystem* Clock = UAVUniversalClockSubsystem::Get(this);
	if (!Frames || !Clock)
	{
		return Out;
	}
	const AV::DVec3 P = Frames->EngineToFrameLocal(EnginePosition);
	if (P.LengthSquared() < 1.0)
	{
		return Out;
	}
	const double T = Clock->GetUniversalTime();
	if (bGasGiant)
	{
		// Zonal jets by latitude and depth, gusts and convective storms by layer (AV::GasGiant).
		if (const AV::BodyEnvironmentModel* Model = Frames->GetActiveEnvironmentModel())
		{
			// Superstorms spin up the jets inside their walls (AV::Hazard::Contribution::WindScale).
			const AV::DVec3 GasWind = AV::GasGiant::WindAt(GasParams, *Model, P, T) * (double(Scale) * HazardWindScale(P.Normalized(), T));
			Out.Wind += FVector(GasWind.X, GasWind.Y, GasWind.Z) * AV::MetresToUU;
			return Out;
		}
	}
	const AV::DVec3 Dir = P.Normalized();
	const W::Climate C = ClimateAt(Dir);
	const W::Cell Cell = W::Evaluate(Params, Dir, C, T);
	const double Gust = FMath::Clamp(0.15 + Cell.Storm * 0.7 + Cell.Dust * 0.5, 0.0, 1.0);
	const double Altitude = Base ? Out.Altitude : FMath::Sqrt(P.LengthSquared()) - Params.Radius;
	const AV::DVec3 Wind = W::WindAt(Params, P, Cell, C.bWater, Altitude, Gust, T).Total() * double(Scale);
	// Frame-local axes are engine axes (the frame subsystem only translates).
	Out.Wind += FVector(Wind.X, Wind.Y, Wind.Z) * AV::MetresToUU;
	return Out;
}

FAVWeatherSample UAVWeatherSubsystem::QueryWeather(const FVector& EnginePosition) const
{
	FAVWeatherSample Out;
	Out.BodyId = ActiveBody;
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const UAVUniversalClockSubsystem* Clock = UAVUniversalClockSubsystem::Get(this);
	if (!Frames || !Clock)
	{
		return Out;
	}
	const AV::DVec3 P = Frames->EngineToFrameLocal(EnginePosition);
	const AV::DVec3 Dir = P.Normalized();
	const AV::DVec3 Sun = AV::Solar::StarDirectionLocal(Frames->GetActiveFrameState(), P);
	Out.SunElevationDeg = float(FMath::RadiansToDegrees(AV::Solar::Elevation(P, Sun)));
	Out.LocalSolarHours = float(AV::Solar::LocalSolarHours(P, Sun));
	if (!bHasAtmosphere || Dir.LengthSquared() < 0.5)
	{
		return Out;
	}
	if (bGasGiant)
	{
		if (const AV::BodyEnvironmentModel* Model = Frames->GetActiveEnvironmentModel())
		{
			const AV::GasGiant::Sample G = AV::GasGiant::Evaluate(GasParams, *Model, P, Clock->GetUniversalTime());
			Out.GasLayer = FName(AV::GasGiant::LayerName(G.LayerId));
			Out.LightningPerMinute = float(G.LightningRate * 60.0);
			Out.CloudCover = 1.0f;
			Out.Convection = float(FMath::Clamp(FMath::Abs(G.Updraft) / FMath::Max(1.0, GasParams.StormUpdraft), 0.0, 1.0));
			Out.Storm = float(FMath::Clamp(G.LightningRate / 0.3, 0.0, 1.0));
			Out.VisibilityM = float(G.Visibility);
			Out.Gustiness = float(FMath::Clamp(G.GustSigma / 8.0, 0.0, 1.0));
			Out.Wind = FVector(G.MeanWind.X, G.MeanWind.Y, G.MeanWind.Z) * AV::MetresToUU;
			return Out;
		}
	}
	const W::Climate C = ClimateAt(Dir);
	// Near the camera rain or snow is what is seen falling there (vehicles, sound).
	AV::DVec3 Cam;
	const bool bHere = bGroundTemperature && CameraFrameLocal(Cam) && (Cam.Normalized() - Dir).Length() * Params.Radius < W::GroundStateRadius;
	const W::Cell Cell = bHere ? W::EvaluateAbove(Params, Dir, C, Clock->GetUniversalTime(), NaturalTemperatureC) : W::Evaluate(Params, Dir, C, Clock->GetUniversalTime());
	Out.CloudCover = float(Cell.Coverage);
	Out.Convection = float(Cell.Convection);
	Out.Precipitation = float(Cell.Precipitation);
	Out.PrecipitationType = Cell.Precipitation < 0.02 ? EAVPrecipitation::None : (Cell.bSnow ? EAVPrecipitation::Snow : EAVPrecipitation::Rain);
	Out.Dust = float(Cell.Dust);
	Out.Storm = float(Cell.Storm);
	Out.VisibilityM = float(W::Visibility(Cell));
	Out.Gustiness = float(FMath::Clamp(0.15 + Cell.Storm * 0.7 + Cell.Dust * 0.5, 0.0, 1.0));
	// Local east/north tangent basis (spin axis +Z), engine axes = frame-local axes.
	const AV::DVec3 East = AV::Cross(AV::DVec3{0, 0, 1}, Dir).Normalized();
	const AV::DVec3 North = AV::Cross(Dir, East);
	const AV::DVec3 Wind = East * Cell.WindEast + North * Cell.WindNorth;
	Out.Wind = FVector(Wind.X, Wind.Y, Wind.Z) * AV::MetresToUU;
	// Wetness and snow cover are integrated at the camera only.
	Out.GroundWetness = Local.Wetness;
	Out.SnowCover = Local.SnowCover;
	if (Local.bUnderCover)
	{
		Out.Precipitation = 0.0f;
		Out.PrecipitationType = EAVPrecipitation::None;
	}
	return Out;
}

// --- Tick --------------------------------------------------------------------------------------

void UAVWeatherSubsystem::Tick(float DeltaTime)
{
	Super::Tick(DeltaTime);
	AV_SCOPE_CYCLE(STAT_AV_WeatherUpdate, AetherVoxel_WeatherUpdate);
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const UAVUniversalClockSubsystem* Clock = UAVUniversalClockSubsystem::Get(this);
	if (!Frames || !Clock || !CVarWeatherEnable.GetValueOnGameThread())
	{
		if (PrecipActor)
		{
			PrecipActor->SetActorHiddenInGame(true);
		}
		LastGameDt = 0.0;
		return;
	}
	if (bBodyDirty || Frames->GetActiveFrameId() != ActiveBody)
	{
		ResetBody();
	}

	// Collect finished jobs.
	if (bClimateInFlight && ClimateJob.IsCompleted())
	{
		bClimateInFlight = false;
		TSharedPtr<FClimateCache, ESPMode::ThreadSafe> R = ClimateJob.GetResult();
		if (R.IsValid() && R->Body == ActiveBody)
		{
			Climate = R;
			NextAtlasRealSeconds = 0.0;
		}
	}
	if (bAtlasInFlight && AtlasJob.IsCompleted())
	{
		bAtlasInFlight = false;
		AtlasCpu = AtlasJob.GetResult();
		if (AtlasCpu.IsValid())
		{
			UploadAtlas(*AtlasCpu);
		}
	}

	const double Now = FPlatformTime::Seconds();
	const double T = Clock->GetUniversalTime();
	SyncHazards(T);
	if (bHasAtmosphere && Climate.IsValid() && !bAtlasInFlight)
	{
		const bool bTimeDue = Now >= NextAtlasRealSeconds || FMath::Abs(T - AtlasBuiltForTime) > 120.0;
		if (bTimeDue)
		{
			StartAtlas(T);
			NextAtlasRealSeconds = Now + FMath::Max(0.25f, CVarAtlasSeconds.GetValueOnGameThread());
		}
	}

	const double GameDt = LastUniversalTime < 0.0 ? 0.0 : FMath::Clamp(T - LastUniversalTime, 0.0, 3600.0);
	LastGameDt = GameDt;
	LastUniversalTime = T;
	UpdateLocal(T, GameDt, DeltaTime);
	UpdatePrecipitationVisuals(DeltaTime);
}

void UAVWeatherSubsystem::SyncHazards(double UniversalTime)
{
	const UWorld* World = GetWorld();
	const UAVHazardSubsystem* Hazards = World ? World->GetSubsystem<UAVHazardSubsystem>() : nullptr;
	if (!Hazards || !bHasAtmosphere)
	{
		Params.Hazards.clear();
		Params.TemperatureOffsetC = Params.MoistureOffset = 0.0;
		return;
	}
	// The era shifts the whole climate (warmer/wetter or colder/drier) and scales storms and dust
	// storms; both scales are exactly 1 at the body's baseline era and on bodies without a cycle,
	// so the home planet's weather is unchanged.
	const AV::Hazard::ClimateState Era = Hazards->GetClimate(UniversalTime);
	Params.TemperatureOffsetC = Era.TemperatureOffsetC;
	Params.MoistureOffset = Era.MoistureOffset;
	Params.Storminess = FMath::Clamp(double(Atmosphere.Storminess) * Era.StormScale, 0.0, 1.0);
	Params.DustStorms = FMath::Clamp(double(Atmosphere.DustStorms) * Era.DustScale, 0.0, 1.0);
	// Live events (eruption columns, ash plumes, dust walls, blizzards, superstorms). The atlas job
	// copies Params, so the vector is never shared with a worker while it changes here.
	const std::vector<AV::Hazard::Event>& Live = Hazards->GetEvents();
	const bool bChanged = int32(Live.size()) != AppliedHazardCount || FMath::Abs(Era.Severity - AppliedEraSeverity) > 0.05;
	Params.Hazards = Live;
	if (bChanged)
	{
		AppliedHazardCount = int32(Live.size());
		AppliedEraSeverity = Era.Severity;
		NextAtlasRealSeconds = 0.0; // a new storm wall or ash cloud shows in the sky now
	}
}

double UAVWeatherSubsystem::HazardWindScale(const AV::DVec3& Dir, double UniversalTime) const
{
	const UWorld* World = GetWorld();
	const UAVHazardSubsystem* Hazards = World ? World->GetSubsystem<UAVHazardSubsystem>() : nullptr;
	return Hazards ? Hazards->WindScaleAt(Dir, UniversalTime) : 1.0;
}

void UAVWeatherSubsystem::UpdateForceZone(const AV::DVec3& CameraDir)
{
	const float Rain = CVarForceRain.GetValueOnGameThread();
	const float Storm = CVarForceStorm.GetValueOnGameThread();
	const float Dust = CVarForceDust.GetValueOnGameThread();
	const float Radius = FMath::Max(1.0f, CVarForceRadius.GetValueOnGameThread()) * 1000.0f;
	const float Temperature = CVarForceTemperature.GetValueOnGameThread();
	const float Wind = CVarForceWind.GetValueOnGameThread();
	W::WorldParams::ForceZone& F = Params.Force;
	const bool bChanged = Temperature != ForceApplied[4] || Wind != ForceApplied[5] || Rain != ForceApplied[0] || Storm != ForceApplied[1] || Dust != ForceApplied[2] || Radius != ForceApplied[3];
	// Startup commands run before the player is placed on the planet: a pawn exists on frame 1 but
	// is moved to the spawn later (Kanpeki: the zone ended up 536 km away). While the anchor is young
	// (10 s), a jump of the camera far outside the zone re-anchors it at the new position.
	const double Now = FPlatformTime::Seconds();
	const bool bYoung = F.Active() && Now - ForceAnchoredAt < 10.0;
	const double CosA = AV::Dot(CameraDir, F.Dir);
	const bool bJumped = bYoung && FMath::Acos(FMath::Clamp(CosA, -1.0, 1.0)) * Params.Radius > 2.0 * F.RadiusM;
	if (bJumped)
	{
		F.Dir = CameraDir;
		NextAtlasRealSeconds = 0.0;
		UE_LOG(LogAetherVoxel, Log, TEXT("AVRender: forced weather re-anchored at the player (it moved after the zone was set)."));
		return;
	}
	if (!bChanged)
	{
		return;
	}
	ForceAnchoredAt = Now;
	ForceApplied[0] = Rain;
	ForceApplied[1] = Storm;
	ForceApplied[2] = Dust;
	ForceApplied[3] = Radius;
	ForceApplied[4] = Temperature;
	ForceApplied[5] = Wind;
	F.TemperatureC = Temperature;
	F.WindMs = Wind;
	F.Rain = Rain;
	F.Storm = Storm;
	F.Dust = Dust;
	F.RadiusM = Radius;
	F.Dir = CameraDir;
	NextAtlasRealSeconds = 0.0; // show it in the clouds now, not at the next scheduled atlas
	if (F.Active())
	{
		UE_LOG(LogAetherVoxel, Log, TEXT("AVRender: forced weather (rain %.2f storm %.2f dust %.2f temperature %.0f C wind %.0f m/s; 1000 and -1 = off) within %.0f km of the player."),
			Rain, Storm, Dust, Temperature, Wind, Radius / 1000.0f);
	}
}

void UAVWeatherSubsystem::UpdateLocal(double UniversalTime, double GameDt, float RealDt)
{
	AV::DVec3 Cam;
	FVector CamEngine;
	if (!bHasAtmosphere || !CameraFrameLocal(Cam, &CamEngine))
	{
		Local.Rain = Local.Snow = Local.Dust = 0.0f;
		Local.Flash = 0.0f;
		return;
	}
	const AV::DVec3 Dir = Cam.Normalized();
	const W::Climate C = ClimateAt(Dir);
	// Anchor forced weather only once a pawn exists: from startup commands the camera manager sits
	// at its default spot before the player spawns (Kanpeki: the zone ended up 510 km away).
	const APlayerController* PC = GetWorld() ? GetWorld()->GetFirstPlayerController() : nullptr;
	if (PC && PC->GetPawn())
	{
		UpdateForceZone(Dir);
	}
	// Under cover: below the ground (caves, overhangs streamed as terrain) or under water.
	const double Now = FPlatformTime::Seconds();
	const IAVPlanetSurface* S = GetSurface();
	if (S && S->HasSolidSurface() && Now >= NextCoverCheckSeconds)
	{
		NextCoverCheckSeconds = Now + 0.25;
		const FAVSurfacePoint P = S->QuerySurface(FVector3d(Dir.X, Dir.Y, Dir.Z), 0);
		const double Alt = Cam.Length() - S->GetMeanRadius();
		Local.bUnderCover = Alt < P.Height - 3.0 || (P.bUnderwater && Alt < P.WaterSurfaceHeight);
		NaturalTemperatureC = P.TemperatureC;
		bGroundTemperature = true;
		Local.HeightAboveGroundM = float(Alt - P.Height);
	}

	Local.GroundTemperatureC = float(W::ForcedTemperature(Params, Dir, NaturalTemperatureC));
	const W::Cell Cell = bGroundTemperature ? W::EvaluateAbove(Params, Dir, C, UniversalTime, NaturalTemperatureC) : W::Evaluate(Params, Dir, C, UniversalTime);
	Local.Cell = Cell;

	// Smooth the visuals over a couple of seconds so cell edges never pop.
	const float K = 1.0f - FMath::Exp(-RealDt / 1.5f);
	// Nothing falls above the cloud tops (orbit, high flight): fade it out a few km over them.
	const double CloudTop = bGasGiant ? GasParams.CloudTop : Params.CloudTop;
	const float Aloft = float(W::PrecipitationAltitudeFade(Cam.Length() - Params.Radius, CloudTop));
	float Precip = Local.bUnderCover ? 0.0f : float(Cell.Precipitation) * Aloft;
	bool bSnow = Cell.bSnow;
	// Inside a gas giant: what falls depends on the layer (ammonia snow in the decks, water rain in the
	// water clouds, nothing in the deep atmosphere, where it has evaporated; Pure/AVGasGiantDepth.h).
	const UAVFrameSubsystem* DepthFrames = UAVFrameSubsystem::Get(this);
	const AV::BodyEnvironmentModel* DepthModel = DepthFrames ? DepthFrames->GetActiveEnvironmentModel() : nullptr;
	if (bGasGiant && DepthModel && DepthModel->bDeepAtmosphere)
	{
		const double Alt = DepthModel->Altitude(Cam);
		Precip *= float(AV::GasGiant::PrecipitationAtDepth(GasParams, *DepthModel, Alt));
		bSnow = AV::GasGiant::PrecipitationIsSnow(GasParams, *DepthModel, Alt);
	}
	Local.Rain += ((bSnow ? 0.0f : Precip) - Local.Rain) * K;
	Local.Snow += ((bSnow ? Precip : 0.0f) - Local.Snow) * K;
	Local.Dust += ((Local.bUnderCover ? 0.0f : float(Cell.Dust) * Aloft) - Local.Dust) * K;
	Local.Ash += (float(Cell.Ash) - Local.Ash) * K;
	Local.Icing += ((Local.bUnderCover ? 0.0f : float(Cell.Icing) * Aloft) - Local.Icing) * K;
	if (Aloft <= 0.0f)
	{
		Local.Rain = Local.Snow = Local.Dust = Local.Icing = 0.0f; // leaving the deck at orbital speed: no lingering fade
	}

	// Ground state integrates in game time (time warp dries the ground faster too). It belongs to
	// the ground where it was integrated: after a jump of more than 3 km (teleport, fast flight) it
	// is re-estimated from the weather there (Kanpeki: a teleport out of a storm kept wet 0.97 and
	// flooded dry land 27 km away).
	if (!bGroundAnchor || (Cam - GroundAnchor).Length() > W::GroundStateRadius)
	{
		double Wet = 0.0, Snow = 0.0;
		W::EstimateGround(Cell, Wet, Snow);
		if (bGroundAnchor)
		{
			Local.Wetness = float(Wet);
			Local.SnowCover = float(Snow);
		}
		GroundAnchor = Cam;
		bGroundAnchor = true;
	}
	Local.Wetness = float(W::StepWetness(Local.Wetness, bSnow ? 0.0 : Cell.Precipitation, Local.GroundTemperatureC, GameDt));
	Local.SnowCover = float(W::StepSnow(Local.SnowCover, bSnow ? Cell.Precipitation : 0.0, Local.GroundTemperatureC, GameDt));

	// Wind (engine cm/s) and the cloud-level drift of the detail noise.
	const AV::DVec3 East = AV::Cross(AV::DVec3{0, 0, 1}, Dir).Normalized();
	const AV::DVec3 North = AV::Cross(Dir, East);
	const AV::DVec3 WindM = East * Cell.WindEast + North * Cell.WindNorth;
	Local.WindEngine = FVector(WindM.X, WindM.Y, WindM.Z) * AV::MetresToUU;
	// Cloud level is ~2.2x the surface wind. Under time warp the drift is capped: clouds moving
	// kilometres per frame defeat the cloud renderer's temporal reprojection (Kanpeki, warp 600).
	const double VisualDt = FMath::Min(GameDt, double(RealDt) * FMath::Max(1.0f, CVarCloudWarpCap.GetValueOnGameThread()));
	const AV::DVec3 Drift = WindM * (VisualDt / 0.45);
	CloudWindOffset = FVector(W::WrapPeriodic(CloudWindOffset.X + Drift.X, CloudNoisePeriod),
		W::WrapPeriodic(CloudWindOffset.Y + Drift.Y, CloudNoisePeriod),
		W::WrapPeriodic(CloudWindOffset.Z + Drift.Z, CloudNoisePeriod));

	// Lightning: Poisson strikes near the camera while a storm is overhead; each flash is 2-3 pulses.
	if (FlashTimer > 0.0f)
	{
		FlashTimer -= RealDt;
		if (FlashTimer <= 0.0f && FlashPulses > 0)
		{
			--FlashPulses;
			Local.Flash = Rng.FRandRange(0.5f, 1.0f);
			FlashTimer = Rng.FRandRange(0.05f, 0.12f);
		}
	}
	Local.Flash = FMath::Max(0.0f, Local.Flash - RealDt / 0.15f);
	const double Rate = W::LightningRate(Cell.Storm);
	if (CVarLightning.GetValueOnGameThread() && Rate > 0.0 && Rng.FRand() < float(Rate * RealDt))
	{
		const AV::DVec3 Tangent = (East * double(Rng.FRandRange(-1.f, 1.f)) + North * double(Rng.FRandRange(-1.f, 1.f))).Normalized();
		const double Dist = double(Rng.FRandRange(1500.0f, 14000.0f));
		const bool bGround = Rng.FRand() < 0.35f;
		const double CloudBase = Atmosphere.CloudBase + 800.0;
		const double GroundR = S ? S->GetMeanRadius() : Cam.Length();
		const AV::DVec3 At = (Cam + Tangent * Dist).Normalized() * (bGround ? GroundR : GroundR + CloudBase);
		const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
		const UAVUniversalClockSubsystem* Clock = UAVUniversalClockSubsystem::Get(this);
		FAVLightningEvent E;
		E.BodyId = ActiveBody;
		E.EnginePosition = Frames ? Frames->FrameLocalToEngine(At) : FVector::ZeroVector;
		E.DistanceM = float((At - Cam).Length());
		E.bCloudToGround = bGround;
		E.Energy = bGround ? Rng.FRandRange(0.7f, 1.0f) : Rng.FRandRange(0.2f, 0.6f);
		E.UniversalTime = Clock ? Clock->GetUniversalTime() : 0.0;
		Local.Flash = FMath::Clamp(E.Energy * (1.0f - E.DistanceM / 20000.0f) + 0.2f, 0.0f, 1.0f);
		FlashPulses = Rng.RandRange(1, 3);
		FlashTimer = Rng.FRandRange(0.06f, 0.15f);
		++Strikes;
		if (UAVEventBus* Bus = UAVEventBus::Get(this))
		{
			Bus->Publish(E);
		}
	}
}

// --- Precipitation visuals ---------------------------------------------------------------------

void UAVWeatherSubsystem::EnsurePrecipitationActor()
{
	if (PrecipActor)
	{
		return;
	}
	UWorld* World = GetWorld();
	if (!World)
	{
		return;
	}
	FActorSpawnParameters SP;
	SP.Name = TEXT("AV_Precipitation");
	SP.ObjectFlags |= RF_Transient;
	PrecipActor = World->SpawnActor<AActor>(AActor::StaticClass(), FTransform::Identity, SP);
	if (!PrecipActor)
	{
		return;
	}
	PrecipMesh = NewObject<UProceduralMeshComponent>(PrecipActor, TEXT("Precipitation"));
	PrecipActor->SetRootComponent(PrecipMesh);
	PrecipMesh->SetMobility(EComponentMobility::Movable);
	PrecipMesh->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	PrecipMesh->SetCastShadow(false);
	PrecipMesh->bVisibleInRayTracing = false;
	PrecipMesh->bAffectDistanceFieldLighting = false;
	PrecipMesh->SetTranslucentSortPriority(10);
	TArray<FVector> V, N;
	TArray<int32> Tri;
	TArray<FVector2D> UV0, UV1;
	BuildRainCylinders(V, Tri, N, UV0, UV1);
	PrecipMesh->CreateMeshSection_LinearColor(0, V, Tri, N, UV0, UV1, {}, {}, {}, {}, false);
	PrecipMesh->RegisterComponent();
	const UAVRenderSettings* Settings = GetDefault<UAVRenderSettings>();
	if (UMaterialInterface* M = Settings->PrecipitationMaterial.LoadSynchronous())
	{
		PrecipMID = UMaterialInstanceDynamic::Create(M, this);
		PrecipMesh->SetMaterial(0, PrecipMID);
	}
	else
	{
		UE_LOG(LogAetherVoxel, Warning, TEXT("AVRender: no precipitation material (%s). Run Tools/Editor/av_setup_sky.py."),
			*Settings->PrecipitationMaterial.ToString());
	}
}

float UAVWeatherSubsystem::GetParticleShade() const
{
	// Translucent lighting is not shadowed by the volumetric clouds: dim the streaks under overcast.
	// Inside a gas giant's deep haze the only light is the dim diffuse field: shade them to it.
	const UAVAtmosphereSubsystem* Atmo = GetWorld() ? GetWorld()->GetSubsystem<UAVAtmosphereSubsystem>() : nullptr;
	const float Deep = Atmo ? Atmo->GetDeepHazeBlend() : 0.0f;
	return float(FMath::Lerp(1.0, 0.3, FMath::SmoothStep(0.6, 1.0, Local.Cell.Coverage))) * FMath::Lerp(1.0f, 0.4f, Deep);
}

void UAVWeatherSubsystem::SetSnowCover(float Cover)
{
	Local.SnowCover = FMath::Clamp(Cover, 0.0f, 1.0f);
	AV::DVec3 Cam;
	if (CameraFrameLocal(Cam))
	{
		GroundAnchor = Cam; // the snow lies here, whatever was estimated for the last place
		bGroundAnchor = true;
	}
	UE_LOG(LogAetherVoxel, Log, TEXT("AVRender: snow cover set to %.2f (%.0f cm), ground %.1f C."), Local.SnowCover, Local.SnowCover * 25.0f, Local.GroundTemperatureC);
}

void UAVWeatherSubsystem::SetWetness(float Wetness)
{
	Local.Wetness = FMath::Clamp(Wetness, 0.0f, 1.0f);
	AV::DVec3 Cam;
	if (CameraFrameLocal(Cam))
	{
		GroundAnchor = Cam;
		bGroundAnchor = true;
	}
	UE_LOG(LogAetherVoxel, Log, TEXT("AVRender: ground wetness set to %.2f."), Local.Wetness);
}

void UAVWeatherSubsystem::UpdatePrecipitationVisuals(float RealDt)
{
	const float Amount = FMath::Max3(Local.Rain, Local.Snow, Local.Dust);
	const bool bShow = CVarPrecipVisuals.GetValueOnGameThread() && Amount > 0.01f;
	if (!bShow)
	{
		if (PrecipActor && !PrecipActor->IsHidden())
		{
			PrecipActor->SetActorHiddenInGame(true);
		}
		return;
	}
	EnsurePrecipitationActor();
	AV::DVec3 Cam;
	FVector CamEngine;
	if (!PrecipActor || !PrecipMID || !CameraFrameLocal(Cam, &CamEngine))
	{
		return;
	}
	PrecipActor->SetActorHiddenInGame(false);
	// Axis = fall line: local up tilted by the wind against the fall speed (rain 9 m/s, snow 1.2).
	const AV::DVec3 Up = Cam.Normalized();
	const FVector UpE(Up.X, Up.Y, Up.Z);
	const bool bSnow = Local.Snow > Local.Rain;
	const float Fall = bSnow ? 1.2f : 9.0f;
	const FVector WindM = Local.WindEngine / AV::MetresToUU;
	const FVector Axis = (Local.Dust > FMath::Max(Local.Rain, Local.Snow)) ? UpE : (UpE * Fall - WindM).GetSafeNormal();
	const FQuat Rot = FQuat::FindBetweenNormals(FVector::UpVector, Axis);
	PrecipActor->SetActorLocationAndRotation(CamEngine, Rot);

	// Wind across the cylinder, in the cylinder's frame, for blowing dust and snow drift.
	const FVector WindLocal = Rot.UnrotateVector(WindM);
	PrecipMID->SetScalarParameterValue(TEXT("Rain"), Local.Rain);
	PrecipMID->SetScalarParameterValue(TEXT("Snow"), Local.Snow);
	PrecipMID->SetScalarParameterValue(TEXT("Dust"), Local.Dust);
	PrecipMID->SetScalarParameterValue(TEXT("FallSpeed"), FMath::Sqrt(Fall * Fall + float(WindM.SizeSquared())));
	PrecipMID->SetScalarParameterValue(TEXT("WindSpeed"), float(FVector2D(WindLocal.X, WindLocal.Y).Size()));
	// Volcanic ash is grey-black whatever the planet's soil colour (fresh basaltic/andesitic tephra).
	const FLinearColor AshColor(0.16f, 0.15f, 0.145f, 1.0f);
	PrecipMID->SetVectorParameterValue(TEXT("DustColor"), FMath::Lerp(Atmosphere.DustColor, AshColor, FMath::Clamp(Local.Ash, 0.0f, 1.0f)));
	PrecipMID->SetScalarParameterValue(TEXT("Shade"), GetParticleShade());
	(void)RealDt;
}

void UAVWeatherSubsystem::CollectOverlay(TArray<FString>& Lines) const
{
	if (!bHasAtmosphere)
	{
		Lines.Add(TEXT("weather   none (airless or no surface contract)"));
		return;
	}
	const W::Cell& C = Local.Cell;
	Lines.Add(FString::Printf(TEXT("weather   cover %.2f conv %.2f %s %.2f dust %.2f storm %.2f wind %.1f m/s  wet %.2f snowcover %.2f%s"),
		C.Coverage, C.Convection, Local.Snow > Local.Rain ? TEXT("snow") : TEXT("rain"), FMath::Max(Local.Rain, Local.Snow), Local.Dust,
		C.Storm, Local.WindEngine.Size() / AV::MetresToUU, Local.Wetness, Local.SnowCover, Local.bUnderCover ? TEXT("  (under cover)") : TEXT("")));
	{
		FVector CamEngine;
		AV::DVec3 CamLocal;
		if (CameraFrameLocal(CamLocal, &CamEngine))
		{
			const FAVEnvironmentSample Env = QueryEnvironment(CamEngine);
			const FVector Up = FVector(CamLocal.X, CamLocal.Y, CamLocal.Z).GetSafeNormal();
			const FVector Wm = Env.Wind / AV::MetresToUU;
			Lines.Add(FString::Printf(TEXT("weather   air at camera: wind %.1f m/s (vertical %+.1f) at %.0f m"),
				Wm.Size(), FVector::DotProduct(Wm, Up), Env.Altitude));
			if (Params.Force.Active())
			{
				// Where the forced zone is, so it can be found and watched from outside.
				const AV::DVec3 Dir = CamLocal.Normalized();
				const AV::DVec3 To = Params.Force.Dir - Dir * AV::Dot(Params.Force.Dir, Dir);
				const double DistKm = FMath::Acos(FMath::Clamp(AV::Dot(Dir, Params.Force.Dir), -1.0, 1.0)) * Params.Radius / 1000.0;
				const double Bearing = AV::Geo::HeadingDeg(Dir, To); // AV::Geo compass, same as the HUD
				Lines.Add(FString::Printf(TEXT("weather   forced zone: centre %.1f km away, bearing %03.0f deg, radius %.0f km"),
					DistKm, Bearing, Params.Force.RadiusM / 1000.0));
			}
		}
	}
	if (Local.Ash > 0.01f || Local.Icing > 0.01f || Params.TemperatureOffsetC != 0.0)
	{
		Lines.Add(FString::Printf(TEXT("weather   hazards: ash %.2f icing %.2f  era %+.1f C moisture %+.2f  storms x%.2f dust x%.2f  %d events"),
			Local.Ash, Local.Icing, Params.TemperatureOffsetC, Params.MoistureOffset, Params.Storminess / FMath::Max(1e-6, double(Atmosphere.Storminess)),
			Params.DustStorms / FMath::Max(1e-6, double(Atmosphere.DustStorms)), int32(Params.Hazards.size())));
	}
	Lines.Add(FString::Printf(TEXT("weather   atlas %dx%d built %d (last %.0f ms, climate %.0f ms%s)  strikes %d"),
		3 * (FaceSize + 2), 2 * (FaceSize + 2), AtlasesBuilt, LastAtlasMs, ClimateMs, bClimateInFlight ? TEXT(", computing") : TEXT(""), Strikes));
}
