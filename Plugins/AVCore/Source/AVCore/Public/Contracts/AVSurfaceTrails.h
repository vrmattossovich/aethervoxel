// Copyright AetherVoxel. All rights reserved.
//
// IAVSurfaceTrails — feet, wheels, skids and downwash leave traces in snow, sand and grass.
// Provided by AVRender's UAVSurfaceTrailSubsystem (one per world, registered in UAVServiceRegistry);
// called by AVPlayer (footsteps, landings, grass parting around the body) and AVFlight (wheels,
// landing pads, belly skids, prop wash, saucer field wash).
//
// Contract
//   * Game thread. Cheap: callers report what touched the ground; the provider decides what the
//     ground there is (terrain material, fresh snow) and how deep the trace gets.
//   * Engine positions (cm) and engine-axis directions, like IAVEnvironmentQuery.
//   * Wheels and skids are continuous: report every step with a stable Key per wheel; the provider
//     joins consecutive reports into one track and drops reports closer than a few cm apart.
//   * Wash sources and pushers are live: they last ~0.25 s unless reported again, so callers
//     simply report them every frame while they apply.
//   * Fire and forget: with no provider registered (or trails off) nothing happens.

#pragma once

#include "CoreMinimal.h"
#include "UObject/Interface.h"
#include "AVSurfaceTrails.generated.h"

UENUM(BlueprintType)
enum class EAVSurfaceContactKind : uint8
{
	/** A boot sole: Position = centre of the sole on the ground, Forward = toe direction. */
	Foot,
	/** A tyre: Position = contact patch centre, Forward = rolling direction, Width = tread width. */
	Wheel,
	/** A sliding hull point or skid (belly landing, sled): like Wheel, but wider and it gouges. */
	Skid,
	/** A pad, foot plate or body lying down: Position = centre, Width = diameter. */
	Pad,
};

USTRUCT(BlueprintType)
struct AVCORE_API FAVSurfaceContact
{
	GENERATED_BODY()

	UPROPERTY(BlueprintReadWrite, Category = "AetherVoxel|Trails") EAVSurfaceContactKind Kind = EAVSurfaceContactKind::Foot;
	/** Engine cm, on the ground. */
	UPROPERTY(BlueprintReadWrite, Category = "AetherVoxel|Trails") FVector Position = FVector::ZeroVector;
	/** Engine axes, tangent to the ground (any length; only its direction is used). */
	UPROPERTY(BlueprintReadWrite, Category = "AetherVoxel|Trails") FVector Forward = FVector::ForwardVector;
	/** Normal load on this contact, newtons (weight share plus dynamics). */
	UPROPERTY(BlueprintReadWrite, Category = "AetherVoxel|Trails") float LoadN = 800.0f;
	/** Metres: sole width (feet, default 0.10), tread width (wheels), skid width, pad diameter. */
	UPROPERTY(BlueprintReadWrite, Category = "AetherVoxel|Trails") float WidthM = 0.10f;
	/** Contact patch length along Forward, metres (wheels and skids; pressure = load / (width x length)). */
	UPROPERTY(BlueprintReadWrite, Category = "AetherVoxel|Trails") float LengthM = 0.0f;
	/** Feet: which sole (the print is mirrored). */
	UPROPERTY(BlueprintReadWrite, Category = "AetherVoxel|Trails") bool bLeft = false;
	/** A stable id: per wheel or skid (owner unique id x 64 + index), per walker for feet (joins the steps
	 *  of one leg in deep snow). 0 = one-off. */
	uint64 Key = 0;
};

/** What the ground is like at a point (for footstep sounds, speed in deep snow, UI). */
USTRUCT(BlueprintType)
struct AVCORE_API FAVGroundSoftness
{
	GENERATED_BODY()

	/** Terrain material id there (AV::Mat), 0 if unknown. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Trails") uint8 Material = 0;
	/** Loose snow depth (snowfield or fresh snow), metres. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Trails") float SnowDepthM = 0.0f;
	/** Loose granular layer (sand, ash, regolith, soil), metres. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Trails") float GranularDepthM = 0.0f;
	/** Depth of an existing trace right here (already trodden ground is firmer), metres. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Trails") float TraceDepthM = 0.0f;
	/** Grass growth 0..1 and how flattened it is now 0..1. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Trails") float Grass = 0.0f;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Trails") float GrassFlatten = 0.0f;
};

/** Live numbers for tests and overlays. */
struct FAVSurfaceTrailStats
{
	bool bEnabled = false;
	FName Body;                 // body whose log is shown
	int32 Stamps = 0;           // in that body's log
	int32 PendingRebuild = 0;   // stamps still to draw after a re-anchor (amortised)
	int32 Reanchors = 0;        // re-anchors of that body's plane so far
	float TickMs = 0.0f;        // last tick, game thread (rebuild and upload included)
	float RebuildMs = 0.0f;     // last tick's share spent re-rasterising
	int64 FollowTexels = 0;     // texels the last window follow evaluated (scrolled strips + rebuild step)
};

UINTERFACE(MinimalAPI, meta = (CannotImplementInterfaceInBlueprint))
class UAVSurfaceTrails : public UInterface
{
	GENERATED_BODY()
};

class AVCORE_API IAVSurfaceTrails
{
	GENERATED_BODY()

public:
	/** Something touched the ground. */
	virtual void AddContact(const FAVSurfaceContact& Contact) = 0;

	/**
	 * Air blown at the ground this frame: a rotor, the saucer's field, a propeller's slipstream.
	 * GroundPosition = where the jet meets the ground (engine cm). Direction = zero for radial
	 * outwash (hovering disc), else the engine-axis direction the slipstream runs along the ground.
	 * SpeedMs = wind speed it makes at the ground near RadiusM (disc radius / jet half-width).
	 * Grass bends and ripples; strong outwash scours loose snow and sand into a shallow dish.
	 */
	virtual void SetWashSource(uint64 Key, const FVector& GroundPosition, const FVector& Direction, float RadiusM, float SpeedMs) = 0;

	/** A body moving through grass this frame (grass parts around it): engine cm, radius m. */
	virtual void SetPusher(uint64 Key, const FVector& Position, float RadiusM) = 0;

	/** Ground softness under an engine position (cheap: cached material, one texel read). */
	virtual FAVGroundSoftness QueryGround(const FVector& EnginePosition) const = 0;

	/** Live numbers (tests, overlays). */
	virtual FAVSurfaceTrailStats GetStats() const { return FAVSurfaceTrailStats(); }
};
