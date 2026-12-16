// Copyright AetherVoxel. All rights reserved.

#include "AVPlanetGenSubsystem.h"
#include "AVPlanetArchetype.h"
#include "AVPlanetDensitySource.h"
#include "AVPlanetGenSettings.h"
#include "AVPlanetGenModule.h"
#include "PlanetGen/AVPGPreview.h"
#include "Services/AVServiceRegistry.h"
#include "Frames/AVFrameSubsystem.h"
#include "Frames/AVFrameAnchorComponent.h"
#include "Debug/AVDebugSubsystem.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "HAL/IConsoleManager.h"
#include "ImageUtils.h"
#include "ImageCore.h"
#include "Misc/Paths.h"

static TAutoConsoleVariable<bool> CVarPlanetGenEnable(
	TEXT("AV.PlanetGen.Enable"), true,
	TEXT("Register AVPlanetGen density sources at BeginPlay (0 keeps the WS0 sphere stubs)."));

UAVPlanetGenSubsystem* UAVPlanetGenSubsystem::Get(const UObject* WorldContext)
{
	const UWorld* World = WorldContext ? WorldContext->GetWorld() : nullptr;
	return World ? World->GetSubsystem<UAVPlanetGenSubsystem>() : nullptr;
}

bool UAVPlanetGenSubsystem::DoesSupportWorldType(const EWorldType::Type WorldType) const
{
	return WorldType == EWorldType::Game || WorldType == EWorldType::PIE;
}

void UAVPlanetGenSubsystem::Initialize(FSubsystemCollectionBase& Collection)
{
	Super::Initialize(Collection);
	Collection.InitializeDependency<UAVServiceRegistry>();
	Collection.InitializeDependency<UAVFrameSubsystem>();
	Collection.InitializeDependency<UAVDebugSubsystem>();

	PoiCommand = IConsoleManager::Get().RegisterConsoleCommand(
		TEXT("AV.POI.List"),
		TEXT("AV.POI.List [RadiusKm=15] [natural 0|1]: log ruins and landmarks near the frame focus, nearest first, with distance and bearing."),
		FConsoleCommandWithArgsDelegate::CreateUObject(this, &UAVPlanetGenSubsystem::ListPointsOfInterest),
		ECVF_Default);

	PreviewCommand = IConsoleManager::Get().RegisterConsoleCommand(
		TEXT("AV.PlanetGen.Preview"),
		TEXT("AV.PlanetGen.Preview <BodyId> [Width]: write height and biome maps to Saved/PlanetPreviews."),
		FConsoleCommandWithArgsDelegate::CreateUObject(this, &UAVPlanetGenSubsystem::WritePreview),
		ECVF_Default);
}

void UAVPlanetGenSubsystem::Deinitialize()
{
	if (PreviewCommand)
	{
		IConsoleManager::Get().UnregisterConsoleObject(PreviewCommand);
		PreviewCommand = nullptr;
	}
	if (PoiCommand)
	{
		IConsoleManager::Get().UnregisterConsoleObject(PoiCommand);
		PoiCommand = nullptr;
	}
	if (UAVDebugSubsystem* Debug = GetWorld() ? GetWorld()->GetSubsystem<UAVDebugSubsystem>() : nullptr)
	{
		Debug->OnCollectOverlayLines.Remove(OverlayHandle);
	}
	if (UAVServiceRegistry* Registry = GetWorld() ? GetWorld()->GetSubsystem<UAVServiceRegistry>() : nullptr)
	{
		for (const TPair<FName, TObjectPtr<UAVPlanetDensitySource>>& Pair : Planets)
		{
			Registry->Unregister<IAVDensitySource>(Pair.Value, Pair.Key);
			Registry->Unregister<IAVPlanetSurface>(Pair.Value, Pair.Key);
			Registry->Unregister<IAVPlanetDescription>(Pair.Value, Pair.Key);
			Registry->Unregister<IAVPointsOfInterest>(Pair.Value, Pair.Key);
		}
	}
	Planets.Reset();
	Super::Deinitialize();
}

void UAVPlanetGenSubsystem::OnWorldBeginPlay(UWorld& InWorld)
{
	Super::OnWorldBeginPlay(InWorld);
	if (!CVarPlanetGenEnable.GetValueOnGameThread())
	{
		return;
	}
	UAVServiceRegistry* Registry = InWorld.GetSubsystem<UAVServiceRegistry>();
	if (!Registry)
	{
		return;
	}

	for (const FAVPlanetBinding& Binding : GetDefault<UAVPlanetGenSettings>()->Planets)
	{
		if (Binding.BodyId.IsNone() || Planets.Contains(Binding.BodyId))
		{
			continue;
		}

		AV::PlanetGen::PlanetDesc Desc;
		// Synchronous load at BeginPlay is fine for a handful of small data assets.
		UAVPlanetArchetype* Asset = Binding.Archetype.LoadSynchronous();
		if (Asset)
		{
			LoadedArchetypes.Add(Asset);
			Asset->ToPure(Desc.Archetype);
		}
		else
		{
			Desc.Archetype = UAVPlanetArchetype::MakePresetPure(Binding.FallbackPreset);
		}
		Desc.Seed = static_cast<uint64>(Binding.Seed);
		Desc.RadiusOverride = Binding.RadiusOverride;

		const std::vector<std::string> Errors = Desc.Archetype.Validate();
		if (!Errors.empty())
		{
			for (const std::string& E : Errors)
			{
				UE_LOG(LogAVPlanetGen, Error, TEXT("%s: %hs"), *Binding.BodyId.ToString(), E.c_str());
			}
			continue; // leave the stub in place rather than generate a broken world
		}

		TSharedRef<const AV::PlanetGen::PlanetGenerator> Generator = MakeShared<const AV::PlanetGen::PlanetGenerator>(Desc);
		UAVPlanetDensitySource* Source = NewObject<UAVPlanetDensitySource>(this);
		Source->Initialize(Binding.BodyId, Generator, Asset);
		Planets.Add(Binding.BodyId, Source);
		Registry->Register<IAVDensitySource>(Source, Binding.BodyId, AV::DefaultServicePriority);
		Registry->Register<IAVPlanetSurface>(Source, Binding.BodyId, AV::DefaultServicePriority);
		Registry->Register<IAVPlanetDescription>(Source, Binding.BodyId, AV::DefaultServicePriority);
		Registry->Register<IAVPointsOfInterest>(Source, Binding.BodyId, AV::DefaultServicePriority);

		double Min = 0.0, Max = 0.0;
		Generator->GetRadiusBounds(Min, Max);
		UE_LOG(LogAVPlanetGen, Log, TEXT("%s: %hs, seed 0x%llx, r = %.0f km, solid in [%.2f, %.2f] km"),
			*Binding.BodyId.ToString(), Desc.Archetype.Name.c_str(), static_cast<unsigned long long>(Desc.Seed),
			Generator->GetRadius() / 1000.0, Min / 1000.0, Max / 1000.0);
	}

	if (UAVDebugSubsystem* Debug = InWorld.GetSubsystem<UAVDebugSubsystem>())
	{
		OverlayHandle = Debug->OnCollectOverlayLines.AddUObject(this, &UAVPlanetGenSubsystem::CollectOverlayLines);
	}
}

UAVPlanetDensitySource* UAVPlanetGenSubsystem::GetPlanet(FName BodyId) const
{
	const TObjectPtr<UAVPlanetDensitySource>* Found = Planets.Find(BodyId);
	return Found ? Found->Get() : nullptr;
}

void UAVPlanetGenSubsystem::CollectOverlayLines(TArray<FString>& Lines)
{
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	if (!Frames)
	{
		return;
	}
	const UAVPlanetDensitySource* Planet = GetPlanet(Frames->GetActiveFrameId());
	const UAVFrameAnchorComponent* Focus = Frames->GetFocus();
	if (!Planet || !Focus || !Focus->GetOwner())
	{
		return;
	}
	const AV::PlanetGen::PlanetArchetype& A = Planet->GetGenerator().Archetype();
	Lines.Add(FString::Printf(TEXT("World     %hs (seed 0x%llx)  air %.2f kg/m3%s"),
		A.Name.c_str(), static_cast<unsigned long long>(Planet->GetPlanetSeed()), A.Atmosphere.SeaLevelDensity,
		A.Atmosphere.bBreathable ? TEXT("  breathable") : TEXT("  suit required")));

	const AV::DVec3 P = Frames->EngineToFrameLocal(Focus->GetOwner()->GetActorLocation());
	const FAVPlanetSurfaceInfo S = Planet->QuerySurfaceAt(P);
	if (!S.Biome.IsNone())
	{
		if (S.bUnderwater)
		{
			// The climate temperature is the surface air's. Liquid sea water cannot be colder than
			// its freezing point (-1.9 C at 35 PSU), so under water the line shows both.
			const double WaterC = FMath::Max(S.TemperatureC, -1.9);
			Lines.Add(FString::Printf(TEXT("Ground    %s  bed %.1f m  slope %.0f deg  water %.1f C (climate air %.1f C)  moisture %.2f  (under water)"),
				*S.Biome.ToString(), S.Height, S.SlopeDegrees, WaterC, S.TemperatureC, S.Moisture));
		}
		else
		{
			Lines.Add(FString::Printf(TEXT("Ground    %s  h %.1f m  slope %.0f deg  %.1f C  moisture %.2f"),
				*S.Biome.ToString(), S.Height, S.SlopeDegrees, S.TemperatureC, S.Moisture));
		}
	}

	// Nearest ruin or landmark. The search costs a few ms, so it reruns only after moving 300 m
	// (or changing body); distance and bearing are recomputed every frame from the cached site.
	const FVector3d Here(P.X, P.Y, P.Z);
	if (PoiCacheBody != Frames->GetActiveFrameId() || FVector3d::DistSquared(Here, PoiCacheCentre) > 300.0 * 300.0)
	{
		PoiCacheBody = Frames->GetActiveFrameId();
		PoiCacheCentre = Here;
		PoiCache.Reset();
		Planet->GetPointsOfInterest(Here, 20000.0, false, PoiCache);
	}
	if (PoiCache.Num() > 0)
	{
		const FAVPointOfInterest* Best = nullptr;
		double BestD = 1e30;
		for (const FAVPointOfInterest& Poi : PoiCache)
		{
			const double D = FVector3d::Dist(Poi.Location, Here);
			if (D < BestD)
			{
				BestD = D;
				Best = &Poi;
			}
		}
		Lines.Add(FString::Printf(TEXT("Landmark  %s (%s)  %.2f km  bearing %.0f deg  [AV.POI.List / AV.Player.GotoPOI]"),
			*Best->DisplayName, *Best->Layer.ToString(), BestD / 1000.0, BearingDegrees(Here, Best->Location)));
	}
	else
	{
		Lines.Add(TEXT("Landmark  none within 20 km"));
	}
}

double UAVPlanetGenSubsystem::BearingDegrees(const FVector3d& From, const FVector3d& To)
{
	// Compass bearing on the body: 0 = towards the +Z spin pole, 90 = east.
	const FVector3d Up = From.GetSafeNormal();
	FVector3d East = FVector3d::CrossProduct(FVector3d::UnitZ(), Up);
	if (East.SizeSquared() < 1e-12)
	{
		East = FVector3d::UnitX();
	}
	East.Normalize();
	const FVector3d North = FVector3d::CrossProduct(Up, East);
	const FVector3d D = To - From;
	double Deg = FMath::RadiansToDegrees(FMath::Atan2(FVector3d::DotProduct(D, East), FVector3d::DotProduct(D, North)));
	return Deg < 0.0 ? Deg + 360.0 : Deg;
}

void UAVPlanetGenSubsystem::ListPointsOfInterest(const TArray<FString>& Args)
{
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const UAVFrameAnchorComponent* Focus = Frames ? Frames->GetFocus() : nullptr;
	const UAVPlanetDensitySource* Planet = Frames ? GetPlanet(Frames->GetActiveFrameId()) : nullptr;
	if (!Planet || !Focus || !Focus->GetOwner())
	{
		UE_LOG(LogAVPlanetGen, Warning, TEXT("AV.POI.List: no planet under the frame focus."));
		return;
	}
	const double RadiusKm = Args.Num() > 0 ? FMath::Clamp(FCString::Atod(*Args[0]), 0.5, 60.0) : 15.0;
	const bool bNatural = Args.Num() > 1 ? FCString::Atoi(*Args[1]) != 0 : true;
	const AV::DVec3 P = Frames->EngineToFrameLocal(Focus->GetOwner()->GetActorLocation());
	const FVector3d Here(P.X, P.Y, P.Z);
	const double T0 = FPlatformTime::Seconds();
	TArray<FAVPointOfInterest> List;
	Planet->GetPointsOfInterest(Here, RadiusKm * 1000.0, bNatural, List);
	UE_LOG(LogAVPlanetGen, Display, TEXT("AV.POI.List: %d points of interest within %.1f km of the focus on %s (%.1f ms):"),
		List.Num(), RadiusKm, *Frames->GetActiveFrameId().ToString(), (FPlatformTime::Seconds() - T0) * 1000.0);
	for (int32 I = 0; I < List.Num(); ++I)
	{
		const FAVPointOfInterest& Poi = List[I];
		UE_LOG(LogAVPlanetGen, Display, TEXT("  [%2d] %-28s %-22s %6.2f km  bearing %3.0f  r %.0f m  h %.0f m  id 0x%016llx"),
			I, *Poi.DisplayName, *Poi.Layer.ToString(), FVector3d::Dist(Here, Poi.Location) / 1000.0, BearingDegrees(Here, Poi.Location),
			Poi.Radius, Poi.Height, static_cast<unsigned long long>(Poi.Id));
	}
}

void UAVPlanetGenSubsystem::WritePreview(const TArray<FString>& Args)
{
	const FName BodyId = Args.Num() > 0 ? FName(*Args[0]) : FName(TEXT("HomePlanet"));
	const int32 Width = Args.Num() > 1 ? FMath::Clamp(FCString::Atoi(*Args[1]), 64, 4096) : 1024;
	const UAVPlanetDensitySource* Planet = GetPlanet(BodyId);
	if (!Planet)
	{
		UE_LOG(LogAVPlanetGen, Warning, TEXT("AV.PlanetGen.Preview: no planet '%s'"), *BodyId.ToString());
		return;
	}

	const FString Dir = FPaths::ProjectSavedDir() / TEXT("PlanetPreviews");
	auto Save = [&](const AV::PlanetGen::PreviewImage& Img, const TCHAR* Suffix)
	{
		TArray<FColor> Pixels;
		Pixels.SetNumUninitialized(Img.Width * Img.Height);
		for (int32 I = 0; I < Pixels.Num(); ++I)
		{
			Pixels[I] = FColor(Img.Rgb[I * 3], Img.Rgb[I * 3 + 1], Img.Rgb[I * 3 + 2], 255);
		}
		const FString Path = Dir / FString::Printf(TEXT("%s_%s.png"), *BodyId.ToString(), Suffix);
		const FImageView View(Pixels.GetData(), Img.Width, Img.Height);
		const bool bOk = FImageUtils::SaveImageByExtension(*Path, View);
		UE_LOG(LogAVPlanetGen, Log, TEXT("AV.PlanetGen.Preview: %s %s"), bOk ? TEXT("wrote") : TEXT("FAILED"), *Path);
	};

	AV::PlanetGen::PreviewImage Img;
	AV::PlanetGen::RenderHeightMap(Planet->GetGenerator(), Width, Width / 2, 10, Img);
	Save(Img, TEXT("height"));
	AV::PlanetGen::RenderBiomeMap(Planet->GetGenerator(), Width, Width / 2, 10, Img);
	Save(Img, TEXT("biomes"));
}
