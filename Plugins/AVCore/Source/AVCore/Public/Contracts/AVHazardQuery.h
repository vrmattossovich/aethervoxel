// Copyright AetherVoxel. All rights reserved.
//
// IAVHazardQuery — climate eras and natural disasters at a point: quakes, eruptions, meteor
// showers, ice storms, haboobs, solar storms and superstorms. Provided by AVRender's hazard
// subsystem (one per world, registered in UAVServiceRegistry); consumed by
//   * AVRender  — the weather subsystem folds ash, dust, snow, storm and wind into the clouds
//   * AVAudio   — quake rumble, eruption and impact booms (FAVHazardEvent), radio static
//   * AVFlight  — ash ingestion, icing, gusts (FAVHazardSample)
//   * AVPlayer  — suit warnings: radiation dose, toxic ash (FAVHazardSample)
//   * AVUI      — hazard alerts with countdowns, the climate era on the planet card
//
// The model itself is AVCore Pure/AVHazards.h; the per-body data (AV::Hazard::BodyProfile) comes
// from IAVPlanetDescription (AVPlanetGen builds it from the archetype and its volcano landmarks).
//
// Contract
//   * Game thread. QueryHazards is cheap (a loop over the body's live events, usually < 30).
//   * Deterministic per (body, universal time, position): clients agree without replication.
//   * Engine positions in, like IAVWeatherQuery.

#pragma once

#include "CoreMinimal.h"
#include "UObject/Interface.h"
#include "AVHazardQuery.generated.h"

/** Mirrors AV::Hazard::Kind (same order). */
UENUM(BlueprintType)
enum class EAVHazardKind : uint8
{
	Quake,
	Eruption,
	MeteorShower,
	IceStorm,
	Haboob,
	SolarStorm,
	Superstorm,
	None UMETA(Hidden),
};

UENUM(BlueprintType)
enum class EAVHazardPhase : uint8
{
	/** Forecast / precursor: the event has not started yet. */
	Warning,
	Onset,
	/** Ended or moved out of reach. */
	Clear,
	/** A one-off moment inside an event: a meteor impact, a volcanic blast. */
	Impulse,
};

/** What the disasters are doing at one place now. */
USTRUCT(BlueprintType)
struct AVCORE_API FAVHazardSample
{
	GENERATED_BODY()

	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Hazards") FName BodyId;
	/** Climate era: 0 calm .. 1 extreme, its name ("Calm", "Unsettled", "Severe", "Extreme") and the
	 *  body's climate class ("Volcanic", "Glacial", ...; empty when the body has no hazards). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Hazards") float EraSeverity = 0.0f;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Hazards") FString EraName;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Hazards") FString ClimateClass;
	/** Era offset to the climate's temperature, degrees C. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Hazards") float TemperatureOffsetC = 0.0f;

	/** Ground shaking: peak acceleration in g and dominant frequency (Hz). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Hazards") float QuakePgaG = 0.0f;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Hazards") float QuakeHz = 0.0f;
	/** Airborne volcanic ash 0..1 (engines, visibility, suit filters). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Hazards") float Ash = 0.0f;
	/** Inside an eruption column 0..1 (lightning, ballistic debris, extreme turbulence). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Hazards") float Plume = 0.0f;
	/** Freezing glaze rate 0..1 (airframe icing). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Hazards") float Icing = 0.0f;
	/** Multiplier the disasters put on the surface wind (1 = none). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Hazards") float WindScale = 1.0f;
	/** Visible meteors per minute (needs air) and impacts per hour per 100 km^2. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Hazards") float MeteorsPerMinute = 0.0f;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Hazards") float ImpactsPerHour = 0.0f;
	/** Particle-radiation dose rate, mSv/h, after the air column above the point. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Hazards") float RadiationMsvPerHour = 0.0f;
	/** Added radio static 0..1 and aurora strength 0..1. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Hazards") float RadioInterference = 0.0f;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Hazards") float Aurora = 0.0f;

	/** The event that matters most here (None when all is quiet). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Hazards") EAVHazardKind LeadKind = EAVHazardKind::None;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Hazards") bool bLeadIsWarning = false;
	/** The lead is a cryovolcanic eruption (ice and gas, no lava): alerts say so. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Hazards") bool bLeadIsCryo = false;
	/** Seconds until onset (warning) or until it ends (active). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Hazards") float LeadSeconds = 0.0f;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Hazards") float LeadSeverity = 0.0f;
	/** Great-circle distance to the lead event's centre, metres (0 for body-wide events). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Hazards") float LeadDistanceM = 0.0f;
	/** Intensity 0..1 of each kind here, indexed by EAVHazardKind. */
	float Intensity[7] = {};
};

/**
 * A disaster event changing state near the camera (warning, onset, clear) or a one-off impulse
 * (meteor impact, eruption blast). Published on the AVCore event bus by AVRender's hazard
 * subsystem. Positions are engine space at publish time.
 */
USTRUCT(BlueprintType)
struct AVCORE_API FAVHazardEvent
{
	GENERATED_BODY()

	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Hazards") FName BodyId;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Hazards") EAVHazardKind Kind = EAVHazardKind::None;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Hazards") EAVHazardPhase Phase = EAVHazardPhase::Warning;
	/** Stable id of the event (the same on every client). */
	uint64 EventId = 0;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Hazards") float Severity = 0.0f;
	/** Engine position of the event centre (epicentre, vent, impact point; the camera for body-wide events). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Hazards") FVector EnginePosition = FVector::ZeroVector;
	/** Straight-line distance from the camera, metres. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Hazards") float DistanceM = 0.0f;
	/** Impulses: energy 0..1 for audio (log-scaled kilotons for impacts). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Hazards") float Energy = 0.0f;
	/** Warning: seconds to onset. Onset: expected duration. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Hazards") float Seconds = 0.0f;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Hazards") double UniversalTime = 0.0;
};

/**
 * Where one drawn disaster element is, so a test can project it on screen and check it is in the
 * frame (Kanpeki, PR 30 round 5: checks passed on whole-sky statistics while the column was out of
 * view). Base and top are engine positions; a point element has Top == Base.
 */
USTRUCT(BlueprintType)
struct AVCORE_API FAVHazardMarker
{
	GENERATED_BODY()

	/** "column", "umbrella", "vent", "cryo plume", "storm eye", "storm", "haboob", "meteor", "lava light". */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Hazards") FString Label;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Hazards") EAVHazardKind Kind = EAVHazardKind::None;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Hazards") FVector EngineBase = FVector::ZeroVector;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Hazards") FVector EngineTop = FVector::ZeroVector;
	/** Horizontal radius of the element, metres (0 for lines and points). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Hazards") float RadiusM = 0.0f;
	/** Meteors: age over lifetime, 0..1 (brightest at 0.5); -1 for everything else. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Hazards") float Age01 = -1.0f;
	/** Meteors: peak brightness multiplier. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Hazards") float Brightness = 0.0f;
	/** Drawn by the volumetric cloud pass (true) or as meshes / particles (false). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Hazards") bool bCloudPass = false;
};

/** What the disaster visuals are drawing now (for overlays and scripted tests). */
USTRUCT(BlueprintType)
struct AVCORE_API FAVHazardVisuals
{
	GENERATED_BODY()

	/** Eruption columns, cryo plumes and haboob walls drawn. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Hazards") int32 Volumes = 0;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Hazards") int32 StreaksAlive = 0;
	/** Meteor streaks drawn since arriving on this body. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Hazards") int32 StreaksBorn = 0;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Hazards") int32 LavaLightsOn = 0;
	/** Shaking the camera modifier applies (g, after the fade above the ground) and that fade (1 on the ground). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Hazards") float ShakePgaG = 0.0f;
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Hazards") float OnGround = 1.0f;
	/** One clause per volume: kind, distance, height. */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Hazards") FString Description;
	/** Every drawn element and where it is (volumes, the storm's eye, lava lights, live meteors). */
	UPROPERTY(BlueprintReadOnly, Category = "AetherVoxel|Hazards") TArray<FAVHazardMarker> Markers;
};

UINTERFACE(MinimalAPI, meta = (CannotImplementInterfaceInBlueprint))
class UAVHazardQuery : public UInterface
{
	GENERATED_BODY()
};

class AVCORE_API IAVHazardQuery
{
	GENERATED_BODY()

public:
	virtual FAVHazardSample QueryHazards(const FVector& EnginePosition) const = 0;
	/** What the visuals are doing now (nothing by default, for providers without visuals). */
	virtual FAVHazardVisuals GetHazardVisuals() const { return FAVHazardVisuals(); }
};

namespace AV::Hazard
{
	inline const TCHAR* KindLabel(EAVHazardKind K)
	{
		switch (K)
		{
		case EAVHazardKind::Quake: return TEXT("QUAKE");
		case EAVHazardKind::Eruption: return TEXT("ERUPTION");
		case EAVHazardKind::MeteorShower: return TEXT("METEOR SHOWER");
		case EAVHazardKind::IceStorm: return TEXT("ICE STORM");
		case EAVHazardKind::Haboob: return TEXT("HABOOB");
		case EAVHazardKind::SolarStorm: return TEXT("SOLAR STORM");
		case EAVHazardKind::Superstorm: return TEXT("SUPERSTORM");
		default: return TEXT("");
		}
	}

	/** The alert text for the lead event: KindLabel, except a cryovolcanic eruption (Kanpeki round 6). */
	inline const TCHAR* LeadLabel(const FAVHazardSample& S)
	{
		return S.LeadKind == EAVHazardKind::Eruption && S.bLeadIsCryo ? TEXT("CRYOVOLCANO") : KindLabel(S.LeadKind);
	}
}
