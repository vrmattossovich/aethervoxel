// Copyright AetherVoxel. All rights reserved.

#pragma once

#include "CoreMinimal.h"
#include "Templates/SharedPointer.h"

struct FAVTerrainMesh;

/** One chunk (or shell patch) of the set a FAVTerrainLayer commit shows. */
struct FAVTerrainCommitItem
{
	uint64 Key = 0;
	uint64 Version = 0;
	TSharedPtr<const FAVTerrainMesh> Mesh;
};
