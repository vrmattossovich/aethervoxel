// Copyright AetherVoxel. All rights reserved.
//
// UAVSuitComponent — suit readouts and the oxygen reserve. Fed once per tick by the character
// with the environment sample it already took (no second query). The math is
// AV::Player::SuitState (tested without Unreal); this component converts it to FAVSuitReadout,
// the AVCore type that AVUI and AVAudio read through IAVSuitTelemetry.

#pragma once

#include "CoreMinimal.h"
#include "Components/ActorComponent.h"
#include "AVCoreTypes.h"
#include "Contracts/AVSuitTelemetry.h"
#include "Pure/AVPlayerMath.h"
#include "AVSuitComponent.generated.h"

DECLARE_DYNAMIC_MULTICAST_DELEGATE_TwoParams(FAVSuitWarningsChanged, bool, bO2Warning, bool, bTemperatureWarning);
DECLARE_DYNAMIC_MULTICAST_DELEGATE_OneParam(FAVHelmetSealChanged, bool, bSealed);

UCLASS(ClassGroup = (AetherVoxel), meta = (BlueprintSpawnableComponent))
class AVPLAYER_API UAVSuitComponent : public UActorComponent
{
	GENERATED_BODY()

public:
	UAVSuitComponent();

	/**
	 * Advance the suit by Dt. GravityMs2 is the effective gravity magnitude (m/s^2). Water is the
	 * helmet's relation to open water (sealed, draining and deeper pressure when submerged).
	 */
	void UpdateSuit(const FAVEnvironmentSample& Env, double GravityMs2, float Dt, float Exertion, const AV::Player::SuitParams& Params,
		const AV::Player::SuitWater& Water = AV::Player::SuitWater());

	UFUNCTION(BlueprintPure, Category = "AetherVoxel|Suit")
	const FAVSuitReadout& GetReadout() const { return Readout; }

	/** Refill or set the reserve (spawn, save load, oxygen pickups). */
	UFUNCTION(BlueprintCallable, Category = "AetherVoxel|Suit")
	void SetOxygenSeconds(float Seconds) { State.O2Seconds = FMath::Max(0.0f, Seconds); }

	UPROPERTY(BlueprintAssignable, Category = "AetherVoxel|Suit")
	FAVSuitWarningsChanged OnWarningsChanged;

	UPROPERTY(BlueprintAssignable, Category = "AetherVoxel|Suit")
	FAVHelmetSealChanged OnHelmetSealChanged;

private:
	AV::Player::SuitState State;
	FAVSuitReadout Readout;
	bool bInitialised = false;
};
