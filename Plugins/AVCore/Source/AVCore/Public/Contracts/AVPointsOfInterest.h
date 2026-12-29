// Copyright AetherVoxel. All rights reserved.
//
// IAVPointsOfInterest â€” places worth finding on a body: ruins and constructed landmarks
// (temples, arches, stone circles, towers, monoliths) and the larger natural landmarks (craters,
// mesas, spires). Provided by AVPlanetGen (one per body, keyed by body id in UAVServiceRegistry);
// consumed by
//   * AVUI     â€” map markers, the HUD's nearest-landmark cue, discovery toasts (planned)
//   * AVPlayer â€” debug travel (AV.Player.GotoPOI)
//   * AVAudio  â€” later: an ambience or radio cue near a site
//
// Contract
//   * Pure: every answer is a function of (seed, archetype, arguments). A site's Id never changes,
//     so UI and save games may key discovery state by (BodyId, Id).
//   * Thread-safe const methods. Cost grows with (SearchRadius / layer cell size)^3 lattice probes
//     plus one ground query per candidate: call from a worker or cache, and keep radii to tens of km.
//   * Positions are FrameLocal metres (body-centred, rotating frame), never engine cm.

#pragma once

#include "CoreMinimal.h"
#include "UObject/Interface.h"
#include "AVPointsOfInterest.generated.h"

UENUM(BlueprintType)
enum class EAVPointOfInterestKind : uint8
{
	Ruin,
	Monolith,
	StoneCircle,
	Tower,
	Temple,
	Arch,
	Crater,
	Mesa,
	Spire,
	Volcano,
	Valley,
};

/** One point of interest. */
USTRUCT(BlueprintType)
struct AVCORE_API FAVPointOfInterest
{
	GENERATED_BODY()

	/** Stable per body (the site's lattice hash). */
	uint64 Id = 0;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|POI") FName BodyId;
	/** e.g. "Temple of Velmaris", "Arch of Korneth", "Mesa". */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|POI") FString DisplayName;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|POI") EAVPointOfInterestKind Kind = EAVPointOfInterestKind::Ruin;
	/** Archetype layer it comes from, e.g. "Overgrown ruins". */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|POI") FName Layer;
	/** Ground point at the centre, frame-local metres. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|POI") FVector Location = FVector::ZeroVector; // FVector is double (FVector3d); UHT only accepts this spelling
	/** Unit radial up at the centre (frame-local). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|POI") FVector Up = FVector::UnitZ();
	/** Horizontal reach, metres (a marker's footprint; where "arrived" starts). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|POI") double Radius = 0.0;
	/** Top above the ground, metres (negative for craters: their depth). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|POI") double Height = 0.0;
	/** Natural landmark (crater, mesa, spire) rather than something built. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|POI") bool bNatural = false;
};

UINTERFACE(MinimalAPI, meta = (CannotImplementInterfaceInBlueprint))
class UAVPointsOfInterest : public UInterface
{
	GENERATED_BODY()
};

class AVCORE_API IAVPointsOfInterest
{
	GENERATED_BODY()

public:
	/**
	 * Points of interest within SearchRadius metres (along the surface, approximately) of
	 * FrameLocalPosition, nearest first. bIncludeNatural adds craters, mesas and spires of the
	 * larger landmark layers. Appends to Out.
	 */
	virtual void GetPointsOfInterest(const FVector3d& FrameLocalPosition, double SearchRadius, bool bIncludeNatural, TArray<FAVPointOfInterest>& Out) const = 0;
};
