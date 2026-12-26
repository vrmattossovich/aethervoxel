// Copyright AetherVoxel. All rights reserved.

#include "AVTerrainMapLoader.h"
#include "AVPlanetGenModule.h"
#include "Async/ParallelFor.h"
#include "HAL/IConsoleManager.h"
#include "HAL/PlatformTime.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include <atomic>

static TAutoConsoleVariable<bool> CVarPlanetGenTerrainMap(
	TEXT("AV.PlanetGen.TerrainMap"), true,
	TEXT("Worlds that have a terrain map use it (read at BeginPlay; 0 = the noise continents from before)."));

namespace AV::PlanetGen
{
	std::shared_ptr<const TerrainMap> LoadTerrainMap(const PlanetArchetype& Archetype)
	{
		if (Archetype.Kind != WorldKind::Rocky || Archetype.Terrain.Map.File.empty() || !CVarPlanetGenTerrainMap.GetValueOnGameThread())
		{
			return nullptr;
		}
		const FString Name = UTF8_TO_TCHAR(Archetype.Terrain.Map.File.c_str());
		static TMap<FString, std::weak_ptr<const TerrainMap>> Loaded;
		if (const std::weak_ptr<const TerrainMap>* Known = Loaded.Find(Name))
		{
			if (std::shared_ptr<const TerrainMap> Map = Known->lock())
			{
				return Map;
			}
		}
		const double Start = FPlatformTime::Seconds();
		const FString Path = FPaths::ProjectContentDir() / TEXT("AVPlanets") / FPaths::GetCleanFilename(Name);
		TArray64<uint8> Bytes;
		if (!FFileHelper::LoadFileToArray(Bytes, *Path))
		{
			UE_LOG(LogAVPlanetGen, Error, TEXT("Terrain map %s is missing: %hs falls back to its noise continents."), *Path, Archetype.Name.c_str());
			return nullptr;
		}
		std::shared_ptr<TerrainMap> Map = std::make_shared<TerrainMap>();
		std::string Error;
		if (!Map->Open(Bytes.GetData(), static_cast<size_t>(Bytes.Num()), &Error))
		{
			UE_LOG(LogAVPlanetGen, Error, TEXT("Terrain map %s: %hs. %hs falls back to its noise continents."), *Path, Error.c_str(), Archetype.Name.c_str());
			return nullptr;
		}
		std::atomic<bool> bGood{true};
		TerrainMap* Raw = Map.get();
		ParallelFor(Map->NumStrips(), [Raw, &bGood](int32 I)
		{
			if (!Raw->DecodeStrip(I))
			{
				bGood = false;
			}
		});
		if (!bGood)
		{
			UE_LOG(LogAVPlanetGen, Error, TEXT("Terrain map %s is damaged. %hs falls back to its noise continents."), *Path, Archetype.Name.c_str());
			return nullptr;
		}
		Map->Finish();
		UE_LOG(LogAVPlanetGen, Log, TEXT("Terrain map %s: %d x %d, heights %.0f to %.0f m, %d lakes, read in %.2f s."), *Name, Map->Width(), Map->Height(),
			Map->MinHeight(), Map->MaxHeight(), Map->NumLakes(), FPlatformTime::Seconds() - Start);
		Loaded.Add(Name, Map);
		return Map;
	}
}
