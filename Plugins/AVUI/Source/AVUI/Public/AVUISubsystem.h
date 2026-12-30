// Copyright AetherVoxel. All rights reserved.
//
// UAVUISubsystem — WS8, everything the player reads and touches that is not the world itself.
//
//   Model        once per frame, FAVUIModel is rebuilt from AVCore contracts only: IAVCockpitBus
//                (flight data), IAVOrbitalNavigation (orbit, warp, autopilot), IAVSuitTelemetry,
//                IAVRadioControl, IAVPlanetSurface (body radius), FAVInteractionPromptEvent and
//                FAVRadioStateEvent. AVUI never includes another feature plugin.
//   Glass cockpit for every IAVCockpitDisplayHost (registered vehicles) it mounts three Slate
//                instruments in UWidgetComponents (PFD, MFD, radio head) plus bezels, page keys and
//                radio knobs; the keys go back to the host as interactables.
//   HUD          one Slate overlay on the game viewport: helmet readouts on foot, a flight strip in
//                chase view, alerts, the interaction prompt, the radio toast and the radio wheel.
//   Menus        pause (Esc / gamepad View) and settings; settings persist in GameUserSettings.ini.
//   Input        a Slate input pre-processor, so menus and the wheel work whatever pawn is possessed
//                and without input assets: Esc, Tab (tap = next channel, hold = radio wheel),
//                gamepad View (pause) and D-pad down (wheel).
//
// Console: AV.UI.Hud 0|1, AV.UI.Menu, AV.UI.Settings, AV.UI.Page 0..2, AV.UI.Units 0..2,
//          AV.UI.Brightness <x>, AV.UI.Wheel 0|1.

#pragma once

#include "CoreMinimal.h"
#include "Subsystems/WorldSubsystem.h"
#include "Events/AVEventBus.h"
#include "AVCockpitKeyComponent.h"
#include "Pure/AVUISettingsModel.h"
#include "AVUISubsystem.generated.h"

struct FAVUIModel;
class FAVUIInputProcessor;
class SAVHudRoot;
class SWidget;
class UWidgetComponent;
class UStaticMeshComponent;
class UPrimitiveComponent;
class UMaterialInterface;
class UStaticMesh;
class USceneComponent;
class APlayerController;
class IAVRadioControl;
class SAVGlassDisplay;

UCLASS()
class AVUI_API UAVUISubsystem final : public UTickableWorldSubsystem
{
	GENERATED_BODY()

public:
	virtual bool DoesSupportWorldType(const EWorldType::Type WorldType) const override;
	virtual void Initialize(FSubsystemCollectionBase& Collection) override;
	virtual void OnWorldBeginPlay(UWorld& InWorld) override;
	virtual void Deinitialize() override;
	virtual void Tick(float DeltaTime) override;
	virtual TStatId GetStatId() const override;
	virtual bool IsTickableWhenPaused() const override { return true; }

	static UAVUISubsystem* Get(const UObject* WorldContext);

	TSharedRef<const FAVUIModel> GetModel() const;

	// --- Menus ---------------------------------------------------------------------------------
	bool IsMenuOpen() const;
	void OpenPauseMenu();
	void ClosePauseMenu();
	void ShowSettings(bool bShow);
	bool IsSettingsOpen() const;
	void QuitGame();
	/** Escape / gamepad B: closes the innermost layer (wheel, settings, pause) or opens pause. */
	void Back();

	// --- Radio (through IAVRadioControl) ---------------------------------------------------------
	void RadioStep(int32 Delta);
	void RadioTune(int32 Channel);
	void RadioTogglePower();
	void RadioVolumeStep(int32 Direction);

	// --- Radio wheel -----------------------------------------------------------------------------
	void WheelKeyDown();
	void WheelKeyUp();
	bool IsWheelOpen() const;
	void OpenWheelNow();
	/** Relative pointer motion (mouse), screen pixels, Y down. */
	void WheelPointerDelta(const FVector2D& Delta);
	/** Absolute stick position, -1..1, Y up (gamepad convention). */
	void WheelStick(const FVector2D& Stick);
	void WheelCommit();
	void WheelCancel();

	// --- Cockpit ---------------------------------------------------------------------------------
	void PressCockpitKey(EAVCockpitKey Key);
	/** 0 orbit, 1 nav, 2 systems. */
	void SetMfdPage(int32 Page);

	// --- Settings --------------------------------------------------------------------------------
	/** Edit AVUI's settings (clamped, applied and saved by the call). */
	void EditSettings(TFunctionRef<void(AV::UI::Settings&)> Edit);
	/** The preset in force (AV.Quality.Preset), also when it was typed in the console and not chosen in the menu. */
	bool IsGameplayPreset() const;
	void SetGameplayPreset(bool bOn);
	void SaveSettings();
	void SetHudVisible(bool bVisible);

	/** True when the game viewport (or something in it, like our menus) has keyboard focus. */
	bool IsGameViewportFocused() const;

private:
	struct FCockpitInstall
	{
		TWeakObjectPtr<UObject> Host;
		TArray<TWeakObjectPtr<UWidgetComponent>> Displays;
		TArray<TWeakObjectPtr<UPrimitiveComponent>> Parts;
		TArray<TWeakObjectPtr<UAVCockpitKeyComponent>> Keys;
		TArray<TSharedPtr<SAVGlassDisplay>> Widgets;
		float AppliedBrightness = -1.0f;
	};

	void UpdateModel(float DeltaTime);
	void UpdateCockpits();
	void InstallCockpit(UObject* Host);
	void UninstallCockpit(FCockpitInstall& Install, bool bHostAlive);
	void EnsureHud();
	void RemoveHud();
	void ApplyQualityPreset();
	void ApplyCameraSettings();
	void ApplyAudioSettings();
	void LoadSettings();
	void SetPausedState(bool bPaused);
	APlayerController* GetPlayerController() const;
	IAVRadioControl* GetRadio() const;
	void CollectOverlay(TArray<FString>& Lines) const;
	UStaticMeshComponent* MakeBezelPart(AActor* Owner, USceneComponent* Parent, const FTransform& Relative, const FVector& SizeCm, const FLinearColor& Colour, UStaticMesh* Mesh);

	TSharedPtr<FAVUIModel> Model;
	TArray<FCockpitInstall> Installs;
	TSharedPtr<SAVHudRoot> Hud;
	TSharedPtr<SWidget> HudContainer;
	TWeakObjectPtr<class UGameViewportClient> HudViewport;
	TSharedPtr<FAVUIInputProcessor> InputProcessor;

	FAVEventHandle PromptHandle;
	FName PromptSource;
	FDelegateHandle OverlayHandle;

	UPROPERTY(Transient) TObjectPtr<UStaticMesh> CubeMesh;
	UPROPERTY(Transient) TObjectPtr<UStaticMesh> CylinderMesh;

	bool bHudVisible = true;
	bool bSettingsOpen = false;
	bool bPausedByMenu = false;
	bool bFovLocked = false;
	bool bRadioVolumeSynced = false;
	bool bWheelKeyDown = false;
	double WheelKeyDownAt = 0.0;
	float AppliedMasterVolume = -1.0f;
	double StartSeconds = 0.0;
	float HazardTimer = 0.0f;
	bool bSettingsDirty = false;
};
