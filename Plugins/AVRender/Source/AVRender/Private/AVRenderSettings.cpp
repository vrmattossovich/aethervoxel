// Copyright AetherVoxel. All rights reserved.

#include "AVRenderSettings.h"
#include "AVVegetationLibrary.h"
#include "Misc/PackageName.h"

TSoftObjectPtr<UAVVegetationLibrary> UAVRenderSettings::FindLocalVegetationLibrary() const
{
	// Only named when the package is there, so clones without packs log nothing about a missing asset.
	for (const TSoftObjectPtr<UAVVegetationLibrary>* Path : {&OwnVegetationLibrary, &LocalVegetationLibrary})
	{
		if (!Path->IsNull() && FPackageName::DoesPackageExist(Path->GetLongPackageName()))
		{
			return *Path;
		}
	}
	return TSoftObjectPtr<UAVVegetationLibrary>();
}
