// Copyright AetherVoxel. All rights reserved.
//
// IAVVegetationMeshProvider — meshes for scattered things that are generated in code instead of
// bound in a vegetation library (AVLife grows its corals, kelp and seagrass this way).
//
// Order in AVRender: the archetype's own mesh, a library binding for exactly this type name, this
// provider, a library binding for the kind, placeholder shapes. So scanned or bought assets can
// replace any generated plant by name, on one machine or for everyone.
//
// Registered in UAVServiceRegistry; AVRender re-resolves when a provider appears. Game thread only.

#pragma once

#include "CoreMinimal.h"
#include "UObject/Interface.h"
#include "Contracts/AVPlanetSurface.h"
#include "AVVegetationMeshes.generated.h"

/** How to draw one vegetation type. The provider keeps the meshes alive. */
struct FAVVegetationMeshSet
{
	/** Variants (one is picked per instance). Real size at scale 1, +Z up, pivot on the ground. */
	TArray<UStaticMesh*> Meshes;
	float CullDistanceM = 80.0f;
	/** How far the pivot goes into the ground, m at scale 1. */
	float SinkDepthM = 0.05f;
	bool bCastShadow = true;
};

UINTERFACE(MinimalAPI, meta = (CannotImplementInterfaceInBlueprint))
class UAVVegetationMeshProvider : public UInterface
{
	GENERATED_BODY()
};

class AVCORE_API IAVVegetationMeshProvider
{
	GENERATED_BODY()

public:
	/** False when this provider has nothing for the type. May build meshes, so call it while loading. */
	virtual bool GetVegetationMeshes(const FAVVegetationType& Type, FAVVegetationMeshSet& Out) = 0;
};
