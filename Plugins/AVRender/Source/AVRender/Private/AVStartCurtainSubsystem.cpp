// Copyright AetherVoxel. All rights reserved.

#include "AVStartCurtainSubsystem.h"

#include "AVCoreModule.h"
#include "AVVegetationSubsystem.h"
#include "Camera/PlayerCameraManager.h"
#include "Engine/World.h"
#include "GameFramework/PlayerController.h"
#include "HAL/IConsoleManager.h"

static TAutoConsoleVariable<float> CVarStartCurtain(TEXT("AV.Render.StartCurtain"), 15.0f,
	TEXT("At the start of a game the picture stays black until the ground around the player and its plants stand, at most this many seconds. 0 = show everything from the first frame."));

namespace
{
	constexpr double SettleSeconds = 0.4; // ready for this long: a late change of the ground would pop in plain view
	constexpr double MiddleSeconds = 2.0; // the plants 350 to 700 m off get this long after the near ones
	constexpr float FadeSeconds = 0.8f;
}

bool UAVStartCurtainSubsystem::DoesSupportWorldType(const EWorldType::Type WorldType) const
{
	return WorldType == EWorldType::Game || WorldType == EWorldType::PIE;
}

TStatId UAVStartCurtainSubsystem::GetStatId() const
{
	RETURN_QUICK_DECLARE_CYCLE_STAT(UAVStartCurtainSubsystem, STATGROUP_Tickables);
}

void UAVStartCurtainSubsystem::Tick(float DeltaTime)
{
	Super::Tick(DeltaTime);
	UWorld* World = GetWorld();
	const APlayerController* PC = World ? World->GetFirstPlayerController() : nullptr;
	APlayerCameraManager* Camera = PC ? PC->PlayerCameraManager.Get() : nullptr;
	const float Longest = CVarStartCurtain.GetValueOnGameThread();
	if (!Camera || (!bDown && Longest <= 0.0f))
	{
		bDone = Longest <= 0.0f;
		return;
	}
	const double Now = FPlatformTime::Seconds();
	if (!bDown)
	{
		bDown = true;
		StartedAt = Now;
		Camera->SetManualCameraFade(1.0f, FLinearColor::Black, /*bInFadeAudio*/ false);
	}
	if (Now < NextLook)
	{
		return;
	}
	NextLook = Now + 0.1;
	UAVVegetationSubsystem* Vegetation = World->GetSubsystem<UAVVegetationSubsystem>();
	FString Missing = TEXT("no plants subsystem");
	if (Vegetation)
	{
		Vegetation->SetHurry(true);
	}
	if (!Vegetation || !Vegetation->IsPlaceReady(1, &Missing))
	{
		ReadySince = 0.0;
	}
	else if (ReadySince <= 0.0)
	{
		ReadySince = Now;
	}
	const double Stood = ReadySince > 0.0 ? Now - ReadySince : 0.0;
	const bool bReady = Stood >= SettleSeconds && (Stood >= MiddleSeconds || Vegetation->IsPlaceReady(2));
	if (Now - LoggedAt >= 1.0)
	{
		LoggedAt = Now;
		UE_LOG(LogAetherVoxel, Log, TEXT("AVRender: start curtain, %.1f s: %s."), Now - StartedAt, *Missing);
	}
	if (bReady || Now - StartedAt >= Longest)
	{
		if (Vegetation)
		{
			Vegetation->SetHurry(false);
		}
		Camera->StartCameraFade(1.0f, 0.0f, FadeSeconds, FLinearColor::Black, /*bShouldFadeAudio*/ false, /*bHoldWhenFinished*/ false);
		UE_LOG(LogAetherVoxel, Log, TEXT("AVRender: the first picture after %.1f s (%s)."), Now - StartedAt, bReady ? TEXT("ground and plants stand") : *(TEXT("gave up waiting: ") + Missing));
		bDone = true;
	}
}
