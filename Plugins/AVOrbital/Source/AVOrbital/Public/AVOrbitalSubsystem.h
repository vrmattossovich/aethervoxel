// Copyright AetherVoxel. All rights reserved.
//
// UAVOrbitalSubsystem — WS6: the star system on rails and everything that moves the player
// between worlds.
//
//   Frames      one FAVKeplerFrameSource per body (AV::Orbital::StarSystem), registered with
//               UAVFrameSubsystem under the body id. HomePlanet keeps the WS0 rails exactly, so the
//               WS0 test system can stay enabled: whichever registers first, these sources win.
//               Body radius, gravity and air come from IAVPlanetDescription (AVPlanetGen) when it is
//               registered, so physics, rails and terrain agree.
//   Time warp   1x/2x/4x real physics; above that the focus vehicle goes on rails (Kepler) through
//               IAVOrbitalVehicle, with the warp eased down before the atmosphere, the ground and
//               autopilot actions (AV::Orbital::DecideWarp).
//   Cruise      the field drive for interplanetary trips (AV::Orbital::StepCruise) at 120 Hz.
//   Autopilot   planet <-> moon on rails (AV::Orbital::Autopilot), anything else by cruise.
//   Readout     FAVOrbitalStateEvent every frame, IAVOrbitalNavigation service, debug overlay.
//   Impostors   every body that is not the active one is drawn as a lit sphere, scaled into a
//               fixed distance so its angular size is right without huge engine coordinates.
//               The active body too above 2 radii, and a gas giant above AV.Orbital.GasImpostorAltitude
//               (150 km), as a cloud-top shell 14 km over the datum that hides its islands and core.
//               Gas giants are analytic spheres (M_AVGasGiant traces the view ray against the true
//               deck: a perfect limb at any size) shaded with the shared albedo map of
//               UAVGasGiantLookSubsystem and the haze optics of Pure/AVGasGiantLook.h, plus a thin
//               additive atmospheric rim (M_AVGasGiantRim). Over AV.Orbital.GasImpostorFade (60 km)
//               above the hide altitude the impostor dithers out and the tinted cloud deck takes over.
//
// Tick order (all on the universal clock):
//   OnFixedStep     cruise moves the vehicle (before the vehicle's own step, which keeps attitude)
//   OnClockAdvanced after UAVFrameSubsystem re-evaluated frames for time T: rails place the
//                   vehicle at T, UAVFrameSubsystem::UpdateNow() runs SOI handoff and rebasing for
//                   that position, then autopilot, warp decision for the next frame, readout,
//                   impostors.
//
// Console: AV.Orbital.Warp <x> | WarpUp | WarpDown, AV.Orbital.Cruise, AV.Orbital.Target <Body>,
// AV.Orbital.Autopilot <Body> [altitude km], AV.Orbital.Stop, AV.Orbital.PlaceInOrbit <Body> <km>,
// AV.Orbital.Status, AV.Orbital.Coast <minutes>, AV.Orbital.Soak (automated ground-free round trip, logs PASS/FAIL).

#pragma once

#include "CoreMinimal.h"
#include "Subsystems/WorldSubsystem.h"
#include "Contracts/AVOrbitalTravel.h"
#include "Events/AVEventBus.h"
#include "Pure/AVAutopilot.h"
#include "Pure/AVTravel.h"
#include "AVOrbitalSubsystem.generated.h"

class AActor;
class UStaticMeshComponent;
class UMaterialInstanceDynamic;
class UAVFrameSubsystem;

UCLASS()
class AVORBITAL_API UAVOrbitalSubsystem final : public UWorldSubsystem, public IAVOrbitalNavigation
{
	GENERATED_BODY()

public:
	virtual void Initialize(FSubsystemCollectionBase& Collection) override;
	virtual void Deinitialize() override;
	virtual void OnWorldBeginPlay(UWorld& InWorld) override;

	// --- IAVOrbitalNavigation ----------------------------------------------------------------------
	virtual const FAVOrbitalState& GetOrbitalState() const override { return Readout; }
	virtual void StepWarp(int32 Direction) override;
	virtual void SetRequestedWarp(double Warp) override;
	virtual bool ToggleCruise() override;
	virtual FName CycleNavTarget() override;
	virtual void SetNavTarget(FName BodyId) override;
	virtual bool StartAutopilot(FName BodyId, double ArrivalAltitude) override;
	virtual void StopAutopilot() override;
	virtual bool JumpTo(FName BodyId, FString& OutMessage) override;

	// --- Tools -------------------------------------------------------------------------------------
	/** Debug: put the focus vehicle in a circular orbit AltitudeM above BodyId. */
	bool PlaceInOrbit(FName BodyId, double AltitudeM);
	/** Coast Seconds ahead at full rails warp (only from a safe coasting orbit), then back to 1x. */
	bool CoastFor(double Seconds);
	/** Automated round trip: orbit -> Moon -> HomePlanet -> DuneWorld -> HomePlanet. */
	void StartSoak();
	void LogStatus() const;

	const AV::Orbital::StarSystem* GetSystem() const { return System.Get(); }
	int32 BodyIndex(FName BodyId) const;
	FName BodyName(int32 Index) const;

	static UAVOrbitalSubsystem* Get(const UObject* WorldContext);

protected:
	virtual bool DoesSupportWorldType(const EWorldType::Type WorldType) const override;

private:
	struct FFocus
	{
		AActor* Actor = nullptr;
		IAVOrbitalVehicle* Vehicle = nullptr;
		FAVVehicleStatus Status;
		int32 Body = -1;
		AV::KinematicState Local;     // frame-local
		AV::KinematicState Bci;       // body-centred inertial
		AV::DQuat Orientation;        // body -> frame
		bool bValid = false;
	};

	void BuildSystem(bool bLog);
	void RegisterFrames();
	void EnsureFallbackServices();
	bool RefreshFromDescriptions();

	void OnFixedStep(double UniversalTime, double StepSeconds);
	void OnClockAdvanced(double UniversalTime, double ScaledDelta);
	void OnHandoff();

	bool ReadFocus(FFocus& Out) const;
	void WriteFocusBci(const FFocus& F, const AV::KinematicState& Bci, const AV::DQuat* OrientationOverride = nullptr);

	void UpdateRails(double T);
	void EnterRails(const FFocus& F, double T);
	void LeaveRails();
	void UpdateAutopilot(double T);
	void UpdateWarp(double T);
	void UpdateReadout(double T);
	void UpdateImpostors(double T);
	void UpdateSoak(double T);
	void SetCruise(bool bEngage, int32 Target);
	void CollectOverlayLines(TArray<FString>& Lines);

	TSharedPtr<const AV::Orbital::StarSystem> System;
	AV::Orbital::CruiseParams CruiseParams;
	AV::Orbital::CruiseState Cruise;
	AV::Orbital::Autopilot Autopilot;
	bool bCruiseAutopilot = false;     // the autopilot is flying a cruise leg
	double AutopilotAltitude = 0.0;

	// Rails.
	bool bRails = false;
	int32 RailsBody = -1;
	double RailsEpoch = 0.0;
	AV::KinematicState RailsBci;
	AV::DQuat RailsAttitudeBci;        // body -> BCI axes (inertially fixed while coasting)
	TWeakObjectPtr<AActor> RailsActor;

	double RequestedWarp = 1.0;
	double LastRealDelta = 1.0 / 60.0;
	double LastRealTime = 0.0;
	int32 NavTarget = -2;              // -2 none, -1 star, >= 0 body
	FString WarpLimitReason;
	double NextActionTime = TNumericLimits<double>::Max();

	double CoastUntil = -1.0;          // AV.Orbital.Coast target time, < 0 none
	FString SunInfo;                   // overlay: sun elevation / orbit shadow at the focus

	FAVOrbitalState Readout;
	double NextEventRefresh = 0.0;     // real seconds

	// Fallback services when nothing else provides them (WS0 test system disabled).
	UPROPERTY() TObjectPtr<UObject> FallbackEnvironment;
	UPROPERTY() TArray<TObjectPtr<UObject>> FallbackDensity;

	// Impostors.
	UPROPERTY() TObjectPtr<AActor> ImpostorActor;
	UPROPERTY() TArray<TObjectPtr<UStaticMeshComponent>> Impostors;
	UPROPERTY() TArray<TObjectPtr<UStaticMeshComponent>> GasRims;   // per body; null unless a gas giant with M_AVGasGiantRim
	TWeakObjectPtr<class UDirectionalLightComponent> SceneSun;
	float SunIlluminanceMax = 0.0f;
	FLinearColor SunColour = FLinearColor::White;
	FString GasStatus;                 // overlay
	float SunIlluminance();
public:
	/** AV.Orbital.GasStorms [goto]: log the active gas giant's storms; goto parks the vehicle facing the great oval. */
	void LogGasStorms(bool bGoto = false);
private:

	// Soak.
	int32 SoakStep = -1;
	double SoakStepStart = 0.0;
	double SoakStart = 0.0;
	TArray<FString> SoakLog;
	bool bSoakFailed = false;

	bool bBuilt = false;
	bool bDescriptionsApplied = false;
	bool bFallbacksChecked = false;
	FDelegateHandle FixedStepHandle;
	FDelegateHandle ClockHandle;
	FDelegateHandle OverlayHandle;
	FAVEventHandle HandoffHandle;
	FAVEventHandle ServiceHandle;
};
