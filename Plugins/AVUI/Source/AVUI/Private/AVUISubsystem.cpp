// Copyright AetherVoxel. All rights reserved.

#include "AVUISubsystem.h"
#include "Camera/CameraComponent.h"
#include "AVCockpitKeyComponent.h"
#include "AVUIInputProcessor.h"
#include "AVUIModel.h"
#include "Widgets/SAVGlassDisplays.h"
#include "Widgets/SAVHud.h"
#include "Widgets/SAVMenus.h"

#include "Contracts/AVCockpitBus.h"
#include "Contracts/AVCockpitDisplays.h"
#include "Contracts/AVHazardQuery.h"
#include "Contracts/AVOrbitalTravel.h"
#include "Contracts/AVPlanetSurface.h"
#include "Contracts/AVRadioControl.h"
#include "Contracts/AVSuitTelemetry.h"
#include "Debug/AVDebugSubsystem.h"
#include "Events/AVCoreEvents.h"
#include "Frames/AVFrameSubsystem.h"
#include "Pure/AVEnvironmentModel.h"
#include "Render/AVCockpitPartLibrary.h"
#include "Services/AVServiceRegistry.h"

#include "AudioDevice.h"
#include "Camera/PlayerCameraManager.h"
#include "Components/StaticMeshComponent.h"
#include "Components/WidgetComponent.h"
#include "Engine/Engine.h"
#include "Engine/GameViewportClient.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "Framework/Application/SlateApplication.h"
#include "GameFramework/PlayerController.h"
#include "HAL/IConsoleManager.h"
#include "Kismet/GameplayStatics.h"
#include "Kismet/KismetSystemLibrary.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Materials/MaterialInterface.h"
#include "Misc/ConfigCacheIni.h"
#include "Widgets/SViewport.h"

DEFINE_LOG_CATEGORY_STATIC(LogAVUI, Log, All);

namespace
{
	const TCHAR* SettingsSection = TEXT("/Script/AVUI.AVUISettings");

	/** Bezel keys and knobs, in cm in mount space (X towards the pilot, -Y = pilot's right). */
	constexpr float KeyDepth = 0.8f;
	constexpr float KeyWidth = 2.0f;
	constexpr float KeyHeight = 1.3f;
	constexpr float KnobDiameter = 2.4f;
	constexpr float KnobLength = 1.6f;

	/** Pixels across for each display's render target: sharp from the seat, cheap to redraw. */
	constexpr int32 DisplayPixelsWide = 1024;

	const FLinearColor BezelColour(0.022f, 0.023f, 0.026f);
	const FLinearColor KeyColour(0.05f, 0.052f, 0.058f);
	const FLinearColor KnobColour(0.09f, 0.09f, 0.095f);

	void WithSubsystem(UWorld* World, TFunctionRef<void(UAVUISubsystem&)> Fn)
	{
		if (UAVUISubsystem* S = World ? World->GetSubsystem<UAVUISubsystem>() : nullptr)
		{
			Fn(*S);
		}
	}

	FAutoConsoleCommandWithWorldAndArgs CmdHud(TEXT("AV.UI.Hud"), TEXT("AV.UI.Hud 0|1: hide or show the HUD (setting)."),
		FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World) {
			WithSubsystem(World, [&](UAVUISubsystem& S) {
				const bool bOn = Args.Num() > 0 ? FCString::Atoi(*Args[0]) != 0 : !S.GetModel()->Settings.bHud;
				S.EditSettings([bOn](AV::UI::Settings& X) { X.bHud = bOn; });
			});
		}));
	// Logs what the HUD alert strip holds right now (self-tests print it next to their screenshots,
	// since a warning blinks and a screenshot can land in the off phase).
	FAutoConsoleCommandWithWorldAndArgs CmdAlerts(TEXT("AV.UI.Alerts"), TEXT("Log the alerts the HUD and cockpit show now."),
		FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>&, UWorld* World) {
			WithSubsystem(World, [](UAVUISubsystem& S) {
				const TSharedRef<const FAVUIModel> Mp = S.GetModel();
				const FAVUIModel& M = *Mp;
				FString Alerts;
				for (const AV::UI::Alert& A : M.Alerts)
				{
					const TCHAR* L = A.Level == AV::UI::AlertLevel::Warning ? TEXT("W") : (A.Level == AV::UI::AlertLevel::Caution ? TEXT("C") : TEXT("A"));
					Alerts += FString::Printf(TEXT("%s%s:%s"), Alerts.IsEmpty() ? TEXT("") : TEXT(", "), L, UTF8_TO_TCHAR(A.Text.c_str()));
				}
				UE_LOG(LogAVUI, Log, TEXT("AV.UI.Alerts: hud %d, %s, hazard lead %s%s %.0f s | [%s]"), M.Settings.bHud ? 1 : 0,
					M.bPiloting ? TEXT("piloting") : TEXT("on foot"), AV::Hazard::LeadLabel(M.Hazard),
					M.Hazard.bLeadIsWarning ? TEXT(" (approaching)") : TEXT(""), M.Hazard.LeadSeconds, *Alerts);
			});
		}));
	FAutoConsoleCommandWithWorldAndArgs CmdMenu(TEXT("AV.UI.Menu"), TEXT("Open or close the pause menu."),
		FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>&, UWorld* World) {
			WithSubsystem(World, [](UAVUISubsystem& S) { S.IsMenuOpen() ? S.ClosePauseMenu() : S.OpenPauseMenu(); });
		}));
	FAutoConsoleCommandWithWorldAndArgs CmdSettings(TEXT("AV.UI.Settings"), TEXT("Open the settings screen."),
		FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>&, UWorld* World) {
			WithSubsystem(World, [](UAVUISubsystem& S) { if (!S.IsMenuOpen()) { S.OpenPauseMenu(); } S.ShowSettings(true); });
		}));
	FAutoConsoleCommandWithWorldAndArgs CmdPage(TEXT("AV.UI.Page"), TEXT("AV.UI.Page 0|1|2: MFD page (orbit, nav, systems)."),
		FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World) {
			WithSubsystem(World, [&](UAVUISubsystem& S) { S.SetMfdPage(Args.Num() > 0 ? FCString::Atoi(*Args[0]) : 0); });
		}));
	FAutoConsoleCommandWithWorldAndArgs CmdUnits(TEXT("AV.UI.Units"), TEXT("AV.UI.Units 0|1|2: metric, aviation, imperial."),
		FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World) {
			WithSubsystem(World, [&](UAVUISubsystem& S) {
				const int32 U = Args.Num() > 0 ? FCString::Atoi(*Args[0]) : 0;
				S.EditSettings([U](AV::UI::Settings& X) { X.UnitSystem = static_cast<AV::UI::Units>(U); });
			});
		}));
	FAutoConsoleCommandWithWorldAndArgs CmdBrightness(TEXT("AV.UI.Brightness"), TEXT("AV.UI.Brightness <0.25..3>: cockpit display brightness."),
		FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World) {
			WithSubsystem(World, [&](UAVUISubsystem& S) {
				const double B = Args.Num() > 0 ? FCString::Atod(*Args[0]) : 1.0;
				S.EditSettings([B](AV::UI::Settings& X) { X.DisplayBrightness = B; });
			});
		}));
	FAutoConsoleCommandWithWorldAndArgs CmdWheel(TEXT("AV.UI.Wheel"), TEXT("AV.UI.Wheel 1 [sector]: open the radio wheel (pointing at a sector); 0 closes it."),
		FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World) {
			WithSubsystem(World, [&](UAVUISubsystem& S) {
				if (Args.Num() > 0 && FCString::Atoi(*Args[0]) == 0) { S.WheelCancel(); return; }
				S.OpenWheelNow();
				if (Args.Num() > 1)
				{
					const int32 N = FMath::Max(1, S.GetModel()->NumWheelSectors());
					const double A = FMath::DegreesToRadians(360.0 * FCString::Atoi(*Args[1]) / N);
					S.WheelStick(FVector2D(FMath::Sin(A), FMath::Cos(A)));
				}
			});
		}));
}

// --- Lifecycle ---------------------------------------------------------------------------------------

bool UAVUISubsystem::DoesSupportWorldType(const EWorldType::Type WorldType) const
{
	return WorldType == EWorldType::Game || WorldType == EWorldType::PIE;
}

UAVUISubsystem* UAVUISubsystem::Get(const UObject* WorldContext)
{
	const UWorld* World = WorldContext ? WorldContext->GetWorld() : nullptr;
	return World ? World->GetSubsystem<UAVUISubsystem>() : nullptr;
}

TStatId UAVUISubsystem::GetStatId() const
{
	RETURN_QUICK_DECLARE_CYCLE_STAT(UAVUISubsystem, STATGROUP_Tickables);
}

TSharedRef<const FAVUIModel> UAVUISubsystem::GetModel() const
{
	return Model.ToSharedRef();
}

void UAVUISubsystem::Initialize(FSubsystemCollectionBase& Collection)
{
	Super::Initialize(Collection);
	Model = MakeShared<FAVUIModel>();
	StartSeconds = FPlatformTime::Seconds();
	LoadSettings();
	CubeMesh = LoadObject<UStaticMesh>(nullptr, TEXT("/Engine/BasicShapes/Cube.Cube"));
	CylinderMesh = LoadObject<UStaticMesh>(nullptr, TEXT("/Engine/BasicShapes/Cylinder.Cylinder"));
}

void UAVUISubsystem::OnWorldBeginPlay(UWorld& InWorld)
{
	Super::OnWorldBeginPlay(InWorld);
	if (UAVEventBus* Bus = UAVEventBus::Get(this))
	{
		TWeakObjectPtr<UAVUISubsystem> Weak(this);
		PromptHandle = Bus->Subscribe<FAVInteractionPromptEvent>([Weak](const FAVInteractionPromptEvent& E)
		{
			UAVUISubsystem* S = Weak.Get();
			if (!S)
			{
				return;
			}
			FAVUIModel& M = *S->Model;
			if (E.Prompt.IsEmpty())
			{
				// A source clears only its own prompt (leaving the seat must not wipe the cockpit's).
				if (S->PromptSource == E.Source || S->PromptSource.IsNone())
				{
					M.Prompt = FText::GetEmpty();
					M.PromptHold = 0.0f;
					S->PromptSource = NAME_None;
				}
				return;
			}
			S->PromptSource = E.Source;
			M.Prompt = E.Prompt;
			M.PromptKey = E.KeyHint;
			M.PromptHold = E.HoldProgress01;
			M.bPromptHold = E.bRequiresHold;
		});
	}
	if (FSlateApplication::IsInitialized())
	{
		InputProcessor = MakeShared<FAVUIInputProcessor>(this);
		FSlateApplication::Get().RegisterInputPreProcessor(InputProcessor, 0);
	}
	if (UAVDebugSubsystem* Debug = InWorld.GetSubsystem<UAVDebugSubsystem>())
	{
		OverlayHandle = Debug->OnCollectOverlayLines.AddUObject(this, &UAVUISubsystem::CollectOverlay);
	}
	UE_LOG(LogAVUI, Log, TEXT("AVUI ready: HUD %s, units %hs, display brightness %.2f."), Model->Settings.bHud ? TEXT("on") : TEXT("off"),
		AV::UI::UnitsName(Model->Settings.UnitSystem), Model->Settings.DisplayBrightness);
}

void UAVUISubsystem::Deinitialize()
{
	if (InputProcessor.IsValid())
	{
		InputProcessor->Detach();
		if (FSlateApplication::IsInitialized())
		{
			FSlateApplication::Get().UnregisterInputPreProcessor(InputProcessor);
		}
		InputProcessor.Reset();
	}
	if (UAVEventBus* Bus = UAVEventBus::Get(this))
	{
		Bus->Unsubscribe(PromptHandle);
	}
	if (UAVDebugSubsystem* Debug = GetWorld() ? GetWorld()->GetSubsystem<UAVDebugSubsystem>() : nullptr)
	{
		Debug->OnCollectOverlayLines.Remove(OverlayHandle);
	}
	for (FCockpitInstall& I : Installs)
	{
		UninstallCockpit(I, I.Host.IsValid());
	}
	Installs.Reset();
	if (bPausedByMenu)
	{
		SetPausedState(false);
	}
	RemoveHud();
	if (bSettingsDirty)
	{
		SaveSettings();
	}
	Super::Deinitialize();
}

void UAVUISubsystem::Tick(float DeltaTime)
{
	Super::Tick(DeltaTime);
	if (!Model.IsValid())
	{
		return;
	}
	Model->Now = FPlatformTime::Seconds() - StartSeconds;
	UpdateModel(DeltaTime);
	UpdateCockpits();
	EnsureHud();
	ApplyCameraSettings();
	ApplyAudioSettings();

	// Radio wheel: a held key opens it after the hold time (a tap steps the channel instead).
	if (bWheelKeyDown && !Model->bWheelOpen && Model->Now - WheelKeyDownAt >= Model->Settings.WheelHoldSeconds)
	{
		OpenWheelNow();
	}
}

// --- Model ---------------------------------------------------------------------------------------------

void UAVUISubsystem::UpdateModel(float DeltaTime)
{
	FAVUIModel& M = *Model;
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);

	// Vehicle.
	UObject* BusObject = Registry ? Registry->GetRaw(UAVCockpitBus::StaticClass(), NAME_None) : nullptr;
	const IAVCockpitBus* Bus = Cast<IAVCockpitBus>(BusObject);
	M.bPiloting = Bus != nullptr;
	if (Bus)
	{
		M.Cockpit = Bus->GetCockpitState();
		M.VehicleId = BusObject->GetFName();
	}
	else
	{
		M.VehicleId = NAME_None;
	}

	// Orbit and body.
	const IAVOrbitalNavigation* Nav = Registry ? Registry->Get<IAVOrbitalNavigation>() : nullptr;
	M.bHasOrbit = Nav != nullptr;
	if (Nav)
	{
		M.Orbit = Nav->GetOrbitalState();
		// AVOrbital reports an idle autopilot as "Off"; the UI treats an empty status as off.
		if (M.Orbit.AutopilotStatus.Equals(TEXT("Off"), ESearchCase::IgnoreCase))
		{
			M.Orbit.AutopilotStatus.Reset();
		}
	}
	const FName Body = M.bHasOrbit && !M.Orbit.BodyId.IsNone() ? M.Orbit.BodyId : (Frames ? Frames->GetActiveFrameId() : NAME_None);
	M.BodyName = Body.IsNone() ? FString() : FName::NameToDisplayString(Body.ToString(), false);
	M.BodyRadius = 0.0;
	if (const IAVPlanetSurface* Surface = Registry && !Body.IsNone() ? Registry->Get<IAVPlanetSurface>(Body) : nullptr)
	{
		M.BodyRadius = Surface->GetMeanRadius();
	}
	else if (const AV::BodyEnvironmentModel* Env = Frames ? Frames->GetActiveEnvironmentModel() : nullptr)
	{
		M.BodyRadius = Env->Radius;
	}

	// Suit.
	const IAVSuitTelemetry* Suit = Registry ? Registry->Get<IAVSuitTelemetry>() : nullptr;
	M.bHasSuit = Suit != nullptr;
	if (Suit)
	{
		M.Suit = Suit->GetSuitReadout();
	}

	// Radio.
	IAVRadioControl* Radio = GetRadio();
	const bool bHadRadio = M.bHasRadio;
	M.bHasRadio = Radio != nullptr;
	if (Radio)
	{
		const FAVRadioState S = Radio->GetRadioState();
		if (!bHadRadio || S.bPower != M.Radio.bPower || S.Channel != M.Radio.Channel || FMath::Abs(S.Volume - M.Radio.Volume) > 0.004f)
		{
			M.RadioChangedAt = M.Now;
		}
		M.Radio = S;
		if (M.ChannelNames.Num() != S.NumChannels)
		{
			M.ChannelNames.SetNum(S.NumChannels);
			M.ChannelTaglines.SetNum(S.NumChannels);
			for (int32 I = 0; I < S.NumChannels; ++I)
			{
				M.ChannelNames[I] = Radio->GetRadioChannelName(I);
				M.ChannelTaglines[I] = Radio->GetRadioChannelTagline(I);
			}
		}
		if (S.Channel >= 0 && S.Channel < M.ChannelNames.Num() && M.ChannelNames[S.Channel].IsEmpty())
		{
			M.ChannelNames[S.Channel] = S.ChannelName; // learn names from what we hear
			M.ChannelTaglines[S.Channel] = S.Tagline;
		}
		// The saved radio volume wins once at start; afterwards the radio's own volume (keys,
		// knobs) is what the setting remembers.
		if (!bRadioVolumeSynced)
		{
			bRadioVolumeSynced = true;
			if (FMath::Abs(S.Volume - static_cast<float>(M.Settings.RadioVolume)) > 0.005f)
			{
				Radio->SetRadioVolume(static_cast<float>(M.Settings.RadioVolume));
			}
		}
		else if (FMath::Abs(S.Volume - static_cast<float>(M.Settings.RadioVolume)) > 0.005f)
		{
			M.Settings.RadioVolume = S.Volume;
			bSettingsDirty = true;
		}
	}
	else
	{
		bRadioVolumeSynced = false;
		if (M.bWheelOpen)
		{
			WheelCancel();
		}
	}

	// Where the camera looks: compass heading on the local horizon (same convention as AVFlight).
	M.bHasHeading = false;
	M.bChaseView = false;
	if (const APlayerController* PC = GetPlayerController(); PC && PC->PlayerCameraManager && Frames)
	{
		const FVector Loc = PC->PlayerCameraManager->GetCameraLocation();
		const FVector Fwd = PC->PlayerCameraManager->GetCameraRotation().Vector();
		const AV::DVec3 Pos = Frames->EngineToFrameLocal(Loc);
		if (Pos.LengthSquared() > 1.0)
		{
			M.bHasHeading = true;
			M.Heading = AV::UI::HeadingDeg(Pos, AV::DVec3(Fwd.X, Fwd.Y, Fwd.Z));
			M.CameraPitch = AV::UI::ElevationDeg(Pos, AV::DVec3(Fwd.X, Fwd.Y, Fwd.Z));
		}
		if (M.bPiloting)
		{
			// Chase view = the camera is well away from our glass displays in this cockpit. A vehicle
			// without our displays (the saucer has its own console) says where its camera is.
			M.bChaseView = M.Cockpit.bExternalView;
			for (const FCockpitInstall& I : Installs)
			{
				if (I.Host.Get() == BusObject && I.Displays.Num() > 0 && I.Displays[0].IsValid())
				{
					// Use the vehicle's active camera, not the camera manager's cached view: that is a frame
					// old, and at orbital speed (2 km/s) a frame is tens of metres.
					FVector CamLoc = Loc;
					if (const AActor* HostActor = Cast<AActor>(I.Host.Get()))
					{
						TInlineComponentArray<UCameraComponent*> Cameras(HostActor);
						for (const UCameraComponent* Cam : Cameras)
						{
							if (Cam && Cam->IsActive())
							{
								CamLoc = Cam->GetComponentLocation();
								break;
							}
						}
					}
					M.bChaseView = FVector::Dist(I.Displays[0]->GetComponentLocation(), CamLoc) > 250.0;
				}
			}
		}
	}

	// Crew alerting.
	AV::UI::AlertInputs In;
	In.bPiloting = M.bPiloting;
	if (M.bPiloting)
	{
		const FAVCockpitState& C = M.Cockpit;
		In.bCrashed = C.bCrashed;
		In.bStall = C.bStallWarning;
		In.bAirData = C.bAirData;
		In.bOnGround = C.bOnGround;
		In.bEngineOn = C.bEngineOn || !C.bHasEngine;
		In.bGearDown = C.bGearDown || !C.bHasGear;
		In.bParkingBrake = C.bParkingBrake;
		In.bDriveArmed = C.bDriveArmed;
		In.AglM = C.bAglValid ? C.AltitudeAGL : 1.0e9; // no ground in range: nothing to pull up from
		In.VerticalSpeed = C.VerticalSpeed;
		In.Airspeed = C.TrueAirspeed;
		In.NeverExceed = C.NeverExceedSpeed;
		In.StallSpeed = C.StallSpeed;
		In.Fuel01 = C.bHasFuel ? C.Fuel01 : 1.0;
		In.Heating01 = C.Heating01;
		In.CabinSeal01 = C.CabinSeal01;
		In.AirDensity = C.AirDensity;
		In.RcsAuthority01 = C.RcsAuthority01;
	}
	if (M.bHasOrbit)
	{
		In.bRadioBlackout = M.Orbit.bRadioBlackout;
		In.HeatFluxWm2 = M.Orbit.HeatFlux;
		In.Warp = M.Orbit.Warp;
		In.bOnRails = M.Orbit.bOnRails;
		In.WarpLimit = TCHAR_TO_UTF8(*M.Orbit.WarpLimit.ToUpper());
		In.bCruise = M.Orbit.bCruise;
		In.AutopilotStatus = TCHAR_TO_UTF8(*M.Orbit.AutopilotStatus.ToUpper());
	}
	if (M.bHasSuit && !M.bPiloting)
	{
		In.bSuit = true;
		In.bO2Warning = M.Suit.bO2Warning;
		In.O2SecondsRemaining = M.Suit.O2SecondsRemaining;
		In.bBreathable = M.Suit.bBreathable;
		In.bHelmetSealed = M.Suit.bHelmetSealed;
		In.bTemperatureWarning = M.Suit.bTemperatureWarning;
		In.TemperatureC = M.Suit.TemperatureC;
	}
	// Disasters at the camera: lead event (countdown while approaching) and radiation.
	if (const IAVHazardQuery* Hazards = Registry ? Registry->Get<IAVHazardQuery>() : nullptr)
	{
		const APlayerController* PC = GetWorld() ? GetWorld()->GetFirstPlayerController() : nullptr;
		if (PC && PC->PlayerCameraManager)
		{
			HazardTimer -= DeltaTime;
			if (HazardTimer <= 0.0f)
			{
				HazardTimer = 0.25f; // a full point evaluation: 4 Hz is plenty for a countdown
				M.Hazard = Hazards->QueryHazards(PC->PlayerCameraManager->GetCameraLocation());
			}
			const FAVHazardSample& H = M.Hazard;
			if (H.LeadKind != EAVHazardKind::None)
			{
				In.HazardName = TCHAR_TO_UTF8(AV::Hazard::LeadLabel(H));
				In.bHazardApproaching = H.bLeadIsWarning;
				In.HazardSeconds = H.LeadSeconds;
				In.HazardSeverity = H.LeadSeverity;
			}
			In.RadiationMsvPerHour = H.RadiationMsvPerHour;
			In.bShielded = M.bPiloting && M.Cockpit.CabinSeal01 > 0.99;
		}
	}
	M.Alerts = AV::UI::EvaluateAlerts(In);
	M.bMasterWarning = AV::UI::AnyAtLeast(M.Alerts, AV::UI::AlertLevel::Warning);
	M.bMasterCaution = !M.bMasterWarning && AV::UI::AnyAtLeast(M.Alerts, AV::UI::AlertLevel::Caution);
}

// --- Cockpit installation ------------------------------------------------------------------------------

void UAVUISubsystem::UpdateCockpits()
{
	TArray<UObject*> Hosts;
	if (const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this))
	{
		Registry->GetAllRaw(UAVCockpitDisplayHost::StaticClass(), Hosts);
	}
	for (int32 I = Installs.Num() - 1; I >= 0; --I)
	{
		UObject* H = Installs[I].Host.Get();
		if (!H || !Hosts.Contains(H))
		{
			UninstallCockpit(Installs[I], H != nullptr);
			Installs.RemoveAt(I);
		}
	}
	for (UObject* H : Hosts)
	{
		if (!Installs.ContainsByPredicate([H](const FCockpitInstall& I) { return I.Host.Get() == H; }))
		{
			InstallCockpit(H);
		}
	}

	const FAVUIModel& M = *Model;
	const float B = static_cast<float>(M.Settings.DisplayBrightness);
	for (FCockpitInstall& I : Installs)
	{
		const IAVCockpitDisplayHost* Host = Cast<IAVCockpitDisplayHost>(I.Host.Get());
		const bool bPowered = Host && Host->IsCockpitOccupied() && M.bPiloting && I.Host.Get()->GetFName() == M.VehicleId;
		for (int32 D = 0; D < I.Displays.Num() && D < I.Widgets.Num(); ++D)
		{
			UWidgetComponent* WC = I.Displays[D].Get();
			const TSharedPtr<SAVGlassDisplay>& W = I.Widgets[D];
			if (!WC || !W.IsValid())
			{
				continue;
			}
			if (bPowered != W->IsPowered())
			{
				W->SetPowered(bPowered);
				W->SetPowerOnTime(M.Now);
				// Dark glass does not need redrawing; powered glass redraws at 30 Hz.
				WC->SetManuallyRedraw(!bPowered);
				WC->RequestRedraw();
			}
			if (I.AppliedBrightness != B)
			{
				WC->SetTintColorAndOpacity(FLinearColor(B, B, B, 1.0f));
			}
		}
		I.AppliedBrightness = B;
	}
}

UStaticMeshComponent* UAVUISubsystem::MakeBezelPart(AActor* Owner, USceneComponent* Parent, const FTransform& Relative, const FVector& SizeCm,
	const FLinearColor& Colour, UStaticMesh* Mesh)
{
	UStaticMeshComponent* C = NewObject<UStaticMeshComponent>(Owner, MakeUniqueObjectName(Owner, UStaticMeshComponent::StaticClass(), TEXT("AVUI_Bezel")));
	C->SetStaticMesh(Mesh);
	C->SetMobility(EComponentMobility::Movable);
	C->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	C->SetCastShadow(false);
	C->SetCanEverAffectNavigation(false);
	C->SetupAttachment(Parent);
	// Basic shapes are 100 uu across, so scale = size in cm / 100.
	C->SetRelativeTransform(FTransform(Relative.GetRotation(), Relative.GetLocation(), SizeCm / 100.0));
	C->RegisterComponent();
	Owner->AddInstanceComponent(C);
	UAVCockpitPartLibrary::Dress(*C, SizeCm, false, Colour);
	return C;
}

void UAVUISubsystem::InstallCockpit(UObject* HostObject)
{
	IAVCockpitDisplayHost* Host = Cast<IAVCockpitDisplayHost>(HostObject);
	AActor* Owner = Cast<AActor>(HostObject);
	if (!Owner)
	{
		if (const UActorComponent* AsComponent = Cast<UActorComponent>(HostObject))
		{
			Owner = AsComponent->GetOwner();
		}
	}
	FCockpitInstall& Install = Installs.AddDefaulted_GetRef();
	Install.Host = HostObject;
	if (!Host || !Owner || !CubeMesh)
	{
		return;
	}
	TArray<FAVCockpitDisplayMount> Mounts;
	Host->GetCockpitDisplayMounts(Mounts);

	// Mount space -> parent space.
	auto InMount = [](const FAVCockpitDisplayMount& M, const FVector& LocalCm, const FRotator& LocalRot = FRotator::ZeroRotator)
	{
		const FTransform Local(LocalRot, LocalCm);
		const FTransform Mount(M.RelativeTransform.GetRotation(), M.RelativeTransform.GetLocation());
		return Local * Mount;
	};

	for (const FAVCockpitDisplayMount& M : Mounts)
	{
		USceneComponent* Parent = M.Parent.Get();
		if (!Parent || M.SizeCm.X <= 0.0 || M.SizeCm.Y <= 0.0)
		{
			continue;
		}
		const bool bMfd = M.Role == AV::CockpitDisplayRole::MultiFunction;
		const bool bRadio = M.Role == AV::CockpitDisplayRole::Radio;
		TSharedPtr<SAVGlassDisplay> Widget;
		if (bMfd) { Widget = SNew(SAVMultiFunctionDisplay).Model(Model); }
		else if (bRadio) { Widget = SNew(SAVRadioHeadDisplay).Model(Model); }
		else { Widget = SNew(SAVPrimaryFlightDisplay).Model(Model); }

		const double W = M.SizeCm.X, H = M.SizeCm.Y;
		// Bezel margins (cm): room for the soft keys on the MFD's right, knobs and keys on the radio.
		const double Left = bRadio ? 4.4 : 1.4;          // pilot's left = mount +Y
		const double Right = bRadio ? 4.4 : (bMfd ? 4.2 : 1.4);
		const double Top = 1.4;
		const double Bottom = bRadio ? 3.4 : 1.4;
		const FVector BezelSize(1.0, W + Left + Right, H + Top + Bottom);
		const FVector BezelCentre(-0.6, (Left - Right) * 0.5, (Bottom > Top ? -(Bottom - Top) * 0.5 : 0.0));
		Install.Parts.Add(MakeBezelPart(Owner, Parent, InMount(M, BezelCentre), BezelSize, BezelColour, CubeMesh));

		// The glass itself.
		const int32 PxW = DisplayPixelsWide;
		const int32 PxH = FMath::Max(64, FMath::RoundToInt(PxW * H / W));
		UWidgetComponent* WC = NewObject<UWidgetComponent>(Owner, MakeUniqueObjectName(Owner, UWidgetComponent::StaticClass(), *FString::Printf(TEXT("AVUI_%s"), *M.Role.ToString())));
		WC->SetWidgetSpace(EWidgetSpace::World);
		WC->SetDrawSize(FVector2D(PxW, PxH));
		WC->SetPivot(FVector2D(0.5, 0.5));
		WC->SetBlendMode(EWidgetBlendMode::Opaque);
		WC->SetTwoSided(false);
		WC->SetTickWhenOffscreen(false);
		WC->SetWindowFocusable(false);
		WC->SetRedrawTime(1.0f / 30.0f);
		WC->SetCollisionEnabled(ECollisionEnabled::NoCollision);
		WC->SetCastShadow(false);
		WC->SetGenerateOverlapEvents(false);
		WC->SetMobility(EComponentMobility::Movable);
		WC->SetupAttachment(Parent);
		const double S = W / PxW;
		const FTransform GlassT = InMount(M, FVector(0.08, 0.0, 0.0));
		WC->SetRelativeTransform(FTransform(GlassT.GetRotation(), GlassT.GetLocation(), FVector(S)));
		WC->RegisterComponent();
		WC->SetSlateWidget(Widget);
		WC->SetManuallyRedraw(true);
		Owner->AddInstanceComponent(WC);
		Install.Displays.Add(WC);
		Install.Widgets.Add(Widget);

		// Keys and knobs. Mount -X is "into the bezel".
		const FVector PressAxis = M.RelativeTransform.GetRotation().RotateVector(FVector(-1.0, 0.0, 0.0));
		auto AddKey = [&](EAVCockpitKey Key, const FVector& LocalCm, bool bKnob)
		{
			UAVCockpitKeyComponent* K = NewObject<UAVCockpitKeyComponent>(Owner, MakeUniqueObjectName(Owner, UAVCockpitKeyComponent::StaticClass(), TEXT("AVUI_Key")));
			K->Key = Key;
			K->Host = HostObject;
			K->Owner = this;
			K->PressAxis = PressAxis;
			K->SetStaticMesh(bKnob ? CylinderMesh.Get() : CubeMesh.Get());
			K->SetMobility(EComponentMobility::Movable);
			K->SetupAttachment(Parent);
			// Cylinders stand on Z: pitch them so the knob's axis points at the pilot.
			const FTransform T = InMount(M, LocalCm, bKnob ? FRotator(90.0f, 0.0f, 0.0f) : FRotator::ZeroRotator);
			const FVector Size = bKnob ? FVector(KnobDiameter, KnobDiameter, KnobLength) : FVector(KeyDepth, KeyWidth, KeyHeight);
			K->SetRelativeTransform(FTransform(T.GetRotation(), T.GetLocation(), Size / 100.0));
			K->RegisterComponent();
			Owner->AddInstanceComponent(K);
			K->CaptureRest();
			UAVCockpitPartLibrary::Dress(*K, Size, bKnob, bKnob ? KnobColour : KeyColour);
			Host->AddCockpitInteractable(K);
			Install.Keys.Add(K);
		};
		if (bMfd)
		{
			const double KeyY = -(W * 0.5 + 1.9);
			AddKey(EAVCockpitKey::MfdOrbit, FVector(0.2, KeyY, H / 3.0), false);
			AddKey(EAVCockpitKey::MfdNav, FVector(0.2, KeyY, 0.0), false);
			AddKey(EAVCockpitKey::MfdSystems, FVector(0.2, KeyY, -H / 3.0), false);
		}
		else if (bRadio)
		{
			const double KeyZ = -(H * 0.5 + 1.6);
			// Pilot-right offsets -6.6, -2.2, 2.2, 6.6 cm; the pilot's right is mount -Y.
			AddKey(EAVCockpitKey::RadioPrev, FVector(0.2, 6.6, KeyZ), false);
			AddKey(EAVCockpitKey::RadioNext, FVector(0.2, 2.2, KeyZ), false);
			AddKey(EAVCockpitKey::RadioVolumeDown, FVector(0.2, -2.2, KeyZ), false);
			AddKey(EAVCockpitKey::RadioVolumeUp, FVector(0.2, -6.6, KeyZ), false);
			AddKey(EAVCockpitKey::RadioPower, FVector(0.4, W * 0.5 + 2.2, 0.0), true);
			AddKey(EAVCockpitKey::RadioTune, FVector(0.4, -(W * 0.5 + 2.2), 0.0), true);
		}
	}
	Host->SetExternalInstrumentsActive(Install.Displays.Num() > 0);
	UE_LOG(LogAVUI, Log, TEXT("Glass cockpit installed in %s: %d displays, %d keys."), *Owner->GetName(), Install.Displays.Num(), Install.Keys.Num());
}

void UAVUISubsystem::UninstallCockpit(FCockpitInstall& Install, bool bHostAlive)
{
	IAVCockpitDisplayHost* Host = bHostAlive ? Cast<IAVCockpitDisplayHost>(Install.Host.Get()) : nullptr;
	for (const TWeakObjectPtr<UAVCockpitKeyComponent>& K : Install.Keys)
	{
		if (UAVCockpitKeyComponent* C = K.Get())
		{
			if (Host)
			{
				Host->RemoveCockpitInteractable(C);
			}
			C->DestroyComponent();
		}
	}
	for (const TWeakObjectPtr<UWidgetComponent>& D : Install.Displays)
	{
		if (UWidgetComponent* C = D.Get())
		{
			C->SetSlateWidget(nullptr);
			C->DestroyComponent();
		}
	}
	for (const TWeakObjectPtr<UPrimitiveComponent>& P : Install.Parts)
	{
		if (UPrimitiveComponent* C = P.Get())
		{
			C->DestroyComponent();
		}
	}
	if (Host)
	{
		Host->SetExternalInstrumentsActive(false);
	}
	Install.Keys.Reset();
	Install.Displays.Reset();
	Install.Parts.Reset();
	Install.Widgets.Reset();
}

// --- HUD -----------------------------------------------------------------------------------------------

void UAVUISubsystem::EnsureHud()
{
	UWorld* World = GetWorld();
	UGameViewportClient* Viewport = World ? World->GetGameViewport() : nullptr;
	if (!Viewport || (Hud.IsValid() && HudViewport.Get() == Viewport))
	{
		return;
	}
	RemoveHud();
	Hud = SNew(SAVHudRoot).Model(Model);
	HudContainer = Hud;
	Viewport->AddViewportWidgetContent(HudContainer.ToSharedRef(), 20);
	HudViewport = Viewport;
}

void UAVUISubsystem::RemoveHud()
{
	if (UGameViewportClient* Viewport = HudViewport.Get(); Viewport && HudContainer.IsValid())
	{
		Viewport->RemoveViewportWidgetContent(HudContainer.ToSharedRef());
	}
	Hud.Reset();
	HudContainer.Reset();
	HudViewport.Reset();
}

void UAVUISubsystem::SetHudVisible(bool bVisible)
{
	EditSettings([bVisible](AV::UI::Settings& S) { S.bHud = bVisible; });
}

bool UAVUISubsystem::IsGameViewportFocused() const
{
	if (!GIsEditor)
	{
		return true; // a packaged or -game build: the game owns the window
	}
	const UWorld* World = GetWorld();
	const UGameViewportClient* Viewport = World ? World->GetGameViewport() : nullptr;
	const TSharedPtr<SViewport> Widget = Viewport ? Viewport->GetGameViewportWidget() : nullptr;
	if (!Widget.IsValid() || !FSlateApplication::IsInitialized())
	{
		return false;
	}
	FSlateApplication& App = FSlateApplication::Get();
	return App.GetUserFocusedWidget(0) == Widget || App.HasUserFocusedDescendants(Widget.ToSharedRef(), 0);
}

// --- Menus ---------------------------------------------------------------------------------------------

APlayerController* UAVUISubsystem::GetPlayerController() const
{
	const UWorld* World = GetWorld();
	return World ? World->GetFirstPlayerController() : nullptr;
}

bool UAVUISubsystem::IsMenuOpen() const
{
	return Model.IsValid() && Model->bMenuOpen;
}

bool UAVUISubsystem::IsSettingsOpen() const
{
	return bSettingsOpen;
}

void UAVUISubsystem::SetPausedState(bool bPaused)
{
	UWorld* World = GetWorld();
	if (!World)
	{
		return;
	}
	if (bPaused)
	{
		if (!UGameplayStatics::IsGamePaused(World) && UGameplayStatics::SetGamePaused(World, true))
		{
			bPausedByMenu = true;
		}
	}
	else if (bPausedByMenu)
	{
		UGameplayStatics::SetGamePaused(World, false);
		bPausedByMenu = false;
	}
}

void UAVUISubsystem::OpenPauseMenu()
{
	EnsureHud();
	if (!Hud.IsValid())
	{
		return;
	}
	WheelCancel();
	Model->bMenuOpen = true;
	bSettingsOpen = false;
	const FText Subtitle = Model->BodyName.IsEmpty()
		? NSLOCTEXT("AVUI", "Paused", "Paused")
		: FText::Format(NSLOCTEXT("AVUI", "PausedAt", "Paused  ·  {0}"), FText::FromString(Model->BodyName));
	TSharedRef<SAVPauseMenu> Menu = SNew(SAVPauseMenu).Owner(this).Subtitle(Subtitle);
	Hud->SetMenu(Menu);
	SetPausedState(true);
	if (APlayerController* PC = GetPlayerController())
	{
		FInputModeUIOnly Mode;
		Mode.SetWidgetToFocus(Menu->GetDefaultFocus());
		Mode.SetLockMouseToViewportBehavior(EMouseLockMode::DoNotLock);
		PC->SetInputMode(Mode);
		PC->SetShowMouseCursor(true);
	}
	if (FSlateApplication::IsInitialized() && Menu->GetDefaultFocus().IsValid())
	{
		FSlateApplication::Get().SetAllUserFocus(Menu->GetDefaultFocus(), EFocusCause::SetDirectly);
	}
}

void UAVUISubsystem::ClosePauseMenu()
{
	if (Hud.IsValid())
	{
		Hud->SetMenu(nullptr);
	}
	Model->bMenuOpen = false;
	bSettingsOpen = false;
	SetPausedState(false);
	if (APlayerController* PC = GetPlayerController())
	{
		PC->SetInputMode(FInputModeGameOnly());
		PC->SetShowMouseCursor(false);
	}
	if (FSlateApplication::IsInitialized())
	{
		FSlateApplication::Get().SetAllUserFocusToGameViewport();
	}
	if (bSettingsDirty)
	{
		SaveSettings();
	}
}

void UAVUISubsystem::ShowSettings(bool bShow)
{
	if (!Hud.IsValid() || !Model->bMenuOpen)
	{
		return;
	}
	TSharedPtr<SWidget> Focus;
	if (bShow)
	{
		TSharedRef<SAVSettingsMenu> Menu = SNew(SAVSettingsMenu).Owner(this);
		Hud->SetMenu(Menu);
		Focus = Menu->GetDefaultFocus();
		bSettingsOpen = true;
	}
	else
	{
		if (bSettingsDirty)
		{
			SaveSettings();
		}
		bSettingsOpen = false;
		OpenPauseMenu();
		return;
	}
	if (Focus.IsValid() && FSlateApplication::IsInitialized())
	{
		FSlateApplication::Get().SetAllUserFocus(Focus, EFocusCause::SetDirectly);
	}
}

void UAVUISubsystem::Back()
{
	if (Model->bWheelOpen)
	{
		WheelCancel();
	}
	else if (bSettingsOpen)
	{
		ShowSettings(false);
	}
	else if (Model->bMenuOpen)
	{
		ClosePauseMenu();
	}
	else
	{
		OpenPauseMenu();
	}
}

void UAVUISubsystem::QuitGame()
{
	if (bSettingsDirty)
	{
		SaveSettings();
	}
	UKismetSystemLibrary::QuitGame(GetWorld(), GetPlayerController(), EQuitPreference::Quit, false);
}

// --- Radio -----------------------------------------------------------------------------------------------

IAVRadioControl* UAVUISubsystem::GetRadio() const
{
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	return Registry ? Registry->Get<IAVRadioControl>() : nullptr;
}

void UAVUISubsystem::RadioStep(int32 Delta)
{
	if (IAVRadioControl* R = GetRadio())
	{
		if (!R->GetRadioState().bPower)
		{
			R->SetRadioPower(true);
		}
		R->StepRadioChannel(Delta);
	}
}

void UAVUISubsystem::RadioTune(int32 Channel)
{
	if (IAVRadioControl* R = GetRadio())
	{
		if (!R->GetRadioState().bPower)
		{
			R->SetRadioPower(true);
		}
		R->TuneRadio(Channel);
	}
}

void UAVUISubsystem::RadioTogglePower()
{
	if (IAVRadioControl* R = GetRadio())
	{
		R->SetRadioPower(!R->GetRadioState().bPower);
	}
}

void UAVUISubsystem::RadioVolumeStep(int32 Direction)
{
	if (IAVRadioControl* R = GetRadio())
	{
		const double V = AV::UI::StepValue(R->GetRadioState().Volume, 0.05, Direction, 0.0, 1.0);
		R->SetRadioVolume(static_cast<float>(V));
		Model->Settings.RadioVolume = V;
		bSettingsDirty = true;
	}
}

// --- Radio wheel -------------------------------------------------------------------------------------------

void UAVUISubsystem::WheelKeyDown()
{
	if (Model->bMenuOpen)
	{
		return;
	}
	bWheelKeyDown = true;
	WheelKeyDownAt = Model->Now;
}

void UAVUISubsystem::OpenWheelNow()
{
	if (!Model->bMenuOpen && Model->bHasRadio)
	{
		Model->bWheelOpen = true;
		Model->WheelOpenedAt = Model->Now;
		Model->WheelPointer.Reset();
		Model->WheelSelection = -1;
	}
}

void UAVUISubsystem::WheelKeyUp()
{
	if (!bWheelKeyDown)
	{
		return;
	}
	bWheelKeyDown = false;
	if (Model->bWheelOpen)
	{
		WheelCommit();
	}
	else
	{
		RadioStep(1); // a tap: next channel
	}
}

bool UAVUISubsystem::IsWheelOpen() const
{
	return Model.IsValid() && Model->bWheelOpen;
}

void UAVUISubsystem::WheelPointerDelta(const FVector2D& Delta)
{
	FAVUIModel& M = *Model;
	M.WheelPointer.Add(Delta.X, Delta.Y, SAVRadioWheel::PointerRadius);
	M.WheelSelection = AV::UI::WheelSector(M.WheelPointer.X, M.WheelPointer.Y, M.NumWheelSectors(), SAVRadioWheel::PointerRadius * 0.2);
}

void UAVUISubsystem::WheelStick(const FVector2D& Stick)
{
	FAVUIModel& M = *Model;
	if (Stick.Size() < 0.5)
	{
		return; // keep the last choice when the stick springs back before the button is released
	}
	M.WheelPointer.X = Stick.X * SAVRadioWheel::PointerRadius;
	M.WheelPointer.Y = -Stick.Y * SAVRadioWheel::PointerRadius;
	M.WheelSelection = AV::UI::WheelSector(M.WheelPointer.X, M.WheelPointer.Y, M.NumWheelSectors(), SAVRadioWheel::PointerRadius * 0.2);
}

void UAVUISubsystem::WheelCommit()
{
	FAVUIModel& M = *Model;
	const int32 Sel = M.WheelSelection;
	if (M.bWheelOpen && Sel >= 0)
	{
		if (M.IsPowerSector(Sel))
		{
			RadioTogglePower();
		}
		else
		{
			RadioTune(Sel);
		}
	}
	WheelCancel();
}

void UAVUISubsystem::WheelCancel()
{
	FAVUIModel& M = *Model;
	M.bWheelOpen = false;
	M.WheelSelection = -1;
	M.WheelPointer.Reset();
	bWheelKeyDown = false;
}

// --- Cockpit keys ------------------------------------------------------------------------------------------

void UAVUISubsystem::PressCockpitKey(EAVCockpitKey Key)
{
	FAVUIModel& M = *Model;
	M.LastKeyAt = M.Now;
	switch (Key)
	{
	case EAVCockpitKey::MfdOrbit: M.LastKey = 0; SetMfdPage(0); break;
	case EAVCockpitKey::MfdNav: M.LastKey = 1; SetMfdPage(1); break;
	case EAVCockpitKey::MfdSystems: M.LastKey = 2; SetMfdPage(2); break;
	case EAVCockpitKey::RadioPrev: M.LastKey = 10; RadioStep(-1); break;
	case EAVCockpitKey::RadioNext: M.LastKey = 11; RadioStep(1); break;
	case EAVCockpitKey::RadioVolumeDown: M.LastKey = 12; RadioVolumeStep(-1); break;
	case EAVCockpitKey::RadioVolumeUp: M.LastKey = 13; RadioVolumeStep(1); break;
	case EAVCockpitKey::RadioPower: M.LastKey = 14; RadioTogglePower(); break;
	case EAVCockpitKey::RadioTune: M.LastKey = 15; RadioStep(1); break;
	default: break;
	}
}

void UAVUISubsystem::SetMfdPage(int32 Page)
{
	Model->MfdPage = static_cast<EAVMfdPage>(FMath::Clamp(Page, 0, static_cast<int32>(EAVMfdPage::Count) - 1));
}

// --- Settings ----------------------------------------------------------------------------------------------

void UAVUISubsystem::LoadSettings()
{
	AV::UI::Settings S;
	std::vector<AV::UI::SettingsPair> Pairs;
	if (GConfig)
	{
		for (const AV::UI::SettingsPair& Def : AV::UI::ToPairs(S))
		{
			FString Value;
			if (GConfig->GetString(SettingsSection, UTF8_TO_TCHAR(Def.Key.c_str()), Value, GGameUserSettingsIni))
			{
				Pairs.push_back({Def.Key, std::string(TCHAR_TO_UTF8(*Value))});
			}
		}
	}
	AV::UI::FromPairs(Pairs, S);
	Model->Settings = S;
	ApplyQualityPreset();
}

void UAVUISubsystem::SaveSettings()
{
	bSettingsDirty = false;
	if (!GConfig || !Model.IsValid())
	{
		return;
	}
	for (const AV::UI::SettingsPair& P : AV::UI::ToPairs(Model->Settings))
	{
		GConfig->SetString(SettingsSection, UTF8_TO_TCHAR(P.Key.c_str()), UTF8_TO_TCHAR(P.Value.c_str()), GGameUserSettingsIni);
	}
	GConfig->Flush(false, GGameUserSettingsIni);
}

void UAVUISubsystem::EditSettings(TFunctionRef<void(AV::UI::Settings&)> Edit)
{
	AV::UI::Settings& S = Model->Settings;
	const double OldRadio = S.RadioVolume;
	Edit(S);
	AV::UI::ClampSettings(S);
	if (S.RadioVolume != OldRadio)
	{
		if (IAVRadioControl* R = GetRadio())
		{
			R->SetRadioVolume(static_cast<float>(S.RadioVolume));
		}
	}
	ApplyQualityPreset();
	SaveSettings();
}

void UAVUISubsystem::ApplyQualityPreset()
{
	IConsoleVariable* V = IConsoleManager::Get().FindConsoleVariable(TEXT("AV.Quality.Preset"));
	// Below the console's priority: a preset typed there (tests) stays until the game ends.
	if (V && V->GetInt() != Model->Settings.QualityPreset
		&& (uint32(V->GetFlags()) & uint32(ECVF_SetByMask)) < uint32(ECVF_SetByConsole))
	{
		V->Set(Model->Settings.QualityPreset, ECVF_SetByGameSetting);
	}
}

bool UAVUISubsystem::IsGameplayPreset() const
{
	const IConsoleVariable* V = IConsoleManager::Get().FindConsoleVariable(TEXT("AV.Quality.Preset"));
	return (V ? V->GetInt() : Model->Settings.QualityPreset) == 1;
}

void UAVUISubsystem::SetGameplayPreset(bool bOn)
{
	// A choice in the menu counts even after one typed in the console.
	if (IConsoleVariable* V = IConsoleManager::Get().FindConsoleVariable(TEXT("AV.Quality.Preset")))
	{
		V->SetWithCurrentPriority(bOn ? TEXT("1") : TEXT("0"));
	}
	EditSettings([bOn](AV::UI::Settings& S) { S.QualityPreset = bOn ? 1 : 0; });
}

void UAVUISubsystem::ApplyCameraSettings()
{
	APlayerController* PC = GetPlayerController();
	APlayerCameraManager* Cam = PC ? PC->PlayerCameraManager.Get() : nullptr;
	if (!Cam)
	{
		return;
	}
	const double Fov = Model->Settings.FieldOfView;
	if (Fov > 0.0)
	{
		Cam->SetFOV(static_cast<float>(Fov));
		bFovLocked = true;
	}
	else if (bFovLocked)
	{
		Cam->UnlockFOV();
		bFovLocked = false;
	}
}

void UAVUISubsystem::ApplyAudioSettings()
{
	const float V = static_cast<float>(Model->Settings.MasterVolume);
	if (FMath::Abs(V - AppliedMasterVolume) < 1e-3f)
	{
		return;
	}
	UWorld* World = GetWorld();
	FAudioDeviceHandle Device = World ? World->GetAudioDevice() : FAudioDeviceHandle();
	if (Device.IsValid())
	{
		Device->SetTransientPrimaryVolume(V);
		AppliedMasterVolume = V;
	}
}

// --- Debug -------------------------------------------------------------------------------------------------

void UAVUISubsystem::CollectOverlay(TArray<FString>& Lines) const
{
	const FAVUIModel& M = *Model;
	FString Alerts;
	for (const AV::UI::Alert& A : M.Alerts)
	{
		Alerts += FString::Printf(TEXT("%s%s"), Alerts.IsEmpty() ? TEXT("") : TEXT(", "), UTF8_TO_TCHAR(A.Text.c_str()));
	}
	Lines.Add(FString::Printf(TEXT("UI: %s%s%s  cockpits %d  radio %s  wheel %s  menu %s  alerts [%s]"),
		M.Settings.bHud ? TEXT("hud") : TEXT("hud off"), M.bPiloting ? *FString::Printf(TEXT("  piloting %s"), *M.VehicleId.ToString()) : TEXT(""),
		M.bChaseView ? TEXT(" (chase)") : TEXT(""), Installs.Num(),
		M.bHasRadio ? (M.Radio.bPower ? *FString::Printf(TEXT("ch %d vol %.2f"), M.Radio.Channel + 1, M.Radio.Volume) : TEXT("off")) : TEXT("none"),
		M.bWheelOpen ? *FString::Printf(TEXT("sel %d"), M.WheelSelection) : TEXT("closed"),
		M.bMenuOpen ? (bSettingsOpen ? TEXT("settings") : TEXT("pause")) : TEXT("closed"), *Alerts));
}
