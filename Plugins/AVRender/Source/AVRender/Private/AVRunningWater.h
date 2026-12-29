// Copyright AetherVoxel. All rights reserved.

#pragma once

#include "Pure/AVRiverMesh.h"

class AActor;
class UMaterialInterface;
class UProceduralMeshComponent;

/** One mesh for running water and its falls (Pure/AVRiverMesh.h), Centre in frame-local metres. Null when nothing is drawn. */
UProceduralMeshComponent* MakeRunningWater(AActor* Owner, const AV::Render::River::Water& Water, const AV::DVec3& Centre,
	UMaterialInterface* RiverMaterial, UMaterialInterface* FallMaterial);
