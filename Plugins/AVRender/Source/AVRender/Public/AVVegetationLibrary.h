// Copyright AetherVoxel. All rights reserved.
//
// UAVVegetationLibrary — which meshes stand for each kind of vegetation. Planets name their
// vegetation in archetype data ("Broadleaf Tree", "Reeds"); this asset turns names into meshes.
//
// Lookup per type (IAVPlanetSurface::GetVegetationTypes): the archetype entry's own mesh, then a
// binding whose TypeName matches, then the binding for the type's Kind, then a placeholder.
// Several meshes per binding are picked per instance by a hash, so a forest is not one tree.

#pragma once

#include "CoreMinimal.h"
#include "Engine/DataAsset.h"
#include "Contracts/AVPlanetSurface.h"
#include "AVVegetationLibrary.generated.h"

class UMaterialInterface;
class UStaticMesh;
class UMaterialParameterCollection;

USTRUCT(BlueprintType)
struct AVRENDER_API FAVVegetationBinding
{
	GENERATED_BODY()

	/** Archetype vegetation name, e.g. "Broadleaf Tree". None = this binding is the fallback for Kind. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Vegetation") FName TypeName;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Vegetation") EAVVegetationKind Kind = EAVVegetationKind::Tree;
	/** Variants; one is picked per instance. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Vegetation") TArray<TSoftObjectPtr<UStaticMesh>> Meshes;
	/** Multiplies the archetype's scale (Megascans plants are authored at real size: keep 1).
	 *  Ignored for species with a known natural size (Pure/AVPlantSizes.h): their meshes are measured. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Vegetation", meta = (ClampMin = "0.01")) float ScaleMultiplier = 1.0f;
	/** Instances fade out at this distance (m); 0 = default for the kind. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Vegetation", meta = (ClampMin = "0", Units = "m")) float CullDistance = 0.0f;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Vegetation") bool bCastShadow = true;
	/** Blocks the player (trees, rocks, cacti). Only on chunks at LOD 0-1. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Vegetation") bool bCollision = false;
	/** Sink into the ground by this much (m) so trunks and rocks never float on slopes. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Vegetation", meta = (Units = "m")) float SinkDepth = 0.1f;
	/** Drawn on every slot in place of the meshes' own materials: one scan as black lava, pumice or ice. Needs the Nanite and instancing usage flags. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Vegetation") TSoftObjectPtr<UMaterialInterface> Material;
	/** This species isn't drawn at all, not even as its generated plant or a placeholder: a gap looks better than a wrong plant. Needs a TypeName. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Vegetation") bool bAbsent = false;

	/** Leaves the species of its name out. */
	bool LeavesOut() const { return bAbsent && !TypeName.IsNone(); }
};

/**
 * Optional bridge to a foliage pack's own global material parameters (wind and snow collections
 * that third-party vegetation materials read). AVRender writes them every frame from the local
 * weather, so imported plants sway with the AetherVoxel wind and frost over where snow lies.
 * Empty Collection = off. Direction: Param = frac(DirectionOffset + DirectionScale * Heading),
 * Heading = engine-XY wind heading in turns (atan2(Y, X) / 2pi).
 */
USTRUCT(BlueprintType)
struct AVRENDER_API FAVPackParameters
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Wind") TSoftObjectPtr<UMaterialParameterCollection> WindCollection;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Wind") FName DirectionParam;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Wind") float DirectionOffset = 0.0f;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Wind") float DirectionScale = 1.0f;
	/** Strength = clamp(StrengthPerMs * wind speed (m/s) * (1 + gust), StrengthMin, StrengthMax). */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Wind") FName StrengthParam;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Wind") float StrengthPerMs = 0.5f;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Wind") float StrengthMin = 0.5f;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Wind") float StrengthMax = 10.0f;
	/** Speed = SpeedBase + SpeedPerMs * wind speed (m/s). */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Wind") FName SpeedParam;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Wind") float SpeedBase = 0.2f;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Wind") float SpeedPerMs = 0.02f;

	/** Snow on foliage = clamp(SnowBias + SnowScale * ground snow cover, 0, 1). */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Snow") TSoftObjectPtr<UMaterialParameterCollection> SnowCollection;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Snow") FName SnowParam;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Snow") float SnowScale = 1.0f;
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Snow") float SnowBias = 0.0f;
};

UCLASS(BlueprintType)
class AVRENDER_API UAVVegetationLibrary : public UPrimaryDataAsset
{
	GENERATED_BODY()

public:
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Vegetation") TArray<FAVVegetationBinding> Bindings;

	/** Wind/snow parameters of the pack these meshes come from (optional). */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Pack") FAVPackParameters PackParameters;

	/** Binding for a type: by name first, then the kind fallback. Null when neither exists. */
	const FAVVegetationBinding* Find(FName TypeName, EAVVegetationKind Kind) const
	{
		const FAVVegetationBinding* ByKind = nullptr;
		for (const FAVVegetationBinding& B : Bindings)
		{
			if (B.Meshes.IsEmpty() && !B.LeavesOut())
			{
				continue;
			}
			if (!B.TypeName.IsNone() && B.TypeName == TypeName)
			{
				return &B;
			}
			if (B.TypeName.IsNone() && B.Kind == Kind && !ByKind)
			{
				ByKind = &B;
			}
		}
		return ByKind;
	}
};
