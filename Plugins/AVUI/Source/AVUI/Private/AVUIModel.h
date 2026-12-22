// Copyright AetherVoxel. All rights reserved.
//
// FAVUIModel — one snapshot of everything AVUI shows, rebuilt by UAVUISubsystem once per frame
// from the AVCore contracts (cockpit bus, orbital navigation, suit telemetry, radio control) and
// events (interaction prompts). Every widget reads it; no widget talks to a contract directly, so
// the HUD and the cockpit glass can never disagree, and widgets stay trivially testable.

#pragma once

#include "CoreMinimal.h"
#include "AVCoreTypes.h"
#include "Contracts/AVHazardQuery.h"
#include "Contracts/AVOrbitalTravel.h"
#include "Contracts/AVRadioControl.h"
#include "Contracts/AVSuitTelemetry.h"
#include "Pure/AVUIAlerts.h"
#include "Pure/AVUIMath.h"
#include "Pure/AVUISettingsModel.h"

#include <vector>

/** MFD pages, in soft-key order (top to bottom). */
enum class EAVMfdPage : uint8
{
	Orbit,
	Nav,
	Systems,
	Count,
};

struct FAVUIModel
{
	/** Real (unpaused) seconds since start: animations and toasts. */
	double Now = 0.0;
	AV::UI::Settings Settings;

	// Vehicle (valid while bPiloting).
	bool bPiloting = false;
	FName VehicleId;
	FAVCockpitState Cockpit;
	/** Camera is away from the pilot's seat (chase view): the screen HUD takes over from the glass. */
	bool bChaseView = false;

	// Orbit / position (valid while bHasOrbit).
	bool bHasOrbit = false;
	FAVOrbitalState Orbit;
	FString BodyName;
	double BodyRadius = 0.0;

	// Suit (valid while bHasSuit: walking, or seated with the suit reporting).
	bool bHasSuit = false;
	FAVSuitReadout Suit;

	// Radio (valid while bHasRadio).
	bool bHasRadio = false;
	FAVRadioState Radio;
	double RadioChangedAt = -1000.0;
	TArray<FString> ChannelNames;
	TArray<FString> ChannelTaglines;

	// Interaction prompt.
	FText Prompt;
	FText PromptKey;
	float PromptHold = 0.0f;
	bool bPromptHold = false;

	// Where the camera looks (valid while bHasHeading).
	bool bHasHeading = false;
	double Heading = 0.0;
	double CameraPitch = 0.0;

	// Disasters at the camera (refreshed at 4 Hz while a hazard service exists).
	FAVHazardSample Hazard;

	std::vector<AV::UI::Alert> Alerts;
	bool bMasterWarning = false;
	bool bMasterCaution = false;

	EAVMfdPage MfdPage = EAVMfdPage::Orbit;
	/** Soft key / knob last pressed and when (bezel key light). */
	int32 LastKey = -1;
	double LastKeyAt = -1000.0;

	// Radio wheel.
	bool bWheelOpen = false;
	int32 WheelSelection = -1;
	AV::UI::WheelPointer WheelPointer;
	double WheelOpenedAt = 0.0;

	// Menus.
	bool bMenuOpen = false;

	FString ChannelLabel(int32 Index) const
	{
		if (ChannelNames.IsValidIndex(Index) && !ChannelNames[Index].IsEmpty())
		{
			return ChannelNames[Index];
		}
		return FString::Printf(TEXT("CH %d"), Index + 1);
	}

	/** Radio wheel sectors: every channel, then "Off"/"On". */
	int32 NumWheelSectors() const { return bHasRadio ? Radio.NumChannels + 1 : 0; }
	bool IsPowerSector(int32 Sector) const { return bHasRadio && Sector == Radio.NumChannels; }
};
