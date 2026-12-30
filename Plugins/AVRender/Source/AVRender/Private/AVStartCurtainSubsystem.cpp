// Copyright AetherVoxel. All rights reserved.

#include "AVStartCurtainSubsystem.h"

#include "AVCoreModule.h"
#include "AVVegetationSubsystem.h"
#include "Camera/PlayerCameraManager.h"
#include "Engine/GameViewportClient.h"
#include "Engine/World.h"
#include "GameFramework/PlayerController.h"
#include "HAL/IConsoleManager.h"
#include "Materials/MaterialInterface.h"
#include "PipelineStateCache.h"
#include "Services/AVStartHoldSubsystem.h"
#include "Styling/CoreStyle.h"
#include "Widgets/Layout/SBox.h"
#include "Widgets/Text/STextBlock.h"
#if WITH_EDITOR
#include "AssetCompilingManager.h"
#include "ShaderCompiler.h"
#endif

static TAutoConsoleVariable<float> CVarStartCurtain(TEXT("AV.Render.StartCurtain"), 15.0f,
	TEXT("At the start of a game the picture stays black until the ground around the player and its plants stand, at most this many seconds. 0 = show everything from the first frame."));
static TAutoConsoleVariable<float> CVarStartCurtainShaders(TEXT("AV.Render.StartCurtainShaders"), 240.0f,
	TEXT("Seconds the start curtain may stay down longer while shaders compile and textures are built, on the first start after an update. 0 = don't wait for them."));
static TAutoConsoleVariable<float> CVarStartCurtainCraft(TEXT("AV.Render.StartCurtainCraft"), 5.0f,
	TEXT("Seconds the start curtain may stay down longer until the saucer and the rocket are placed. 0 = don't wait for them."));

namespace
{
	constexpr double SettleSeconds = 0.4; // ready for this long: a late change of the ground would pop in plain view
	constexpr double MiddleSeconds = 2.0; // the plants 350 to 700 m off get this long after the near ones
	constexpr float FadeSeconds = 0.8f;
	constexpr double StuckSeconds = 4.0;    // a count that hasn't changed for this long is not waited for
	constexpr double AssetsStuckSeconds = 20.0; // one large scan alone can take ten
	constexpr double PipelineSeconds = 3.0; // pipeline states trickle in at every start: this long after the place stands
	constexpr double NoticeSeconds = 5.0;   // compiling for longer than this needs a word; shaders from the cache take 2 s
	constexpr double AskSeconds = 2.0;      // materials load bit by bit: ask for the shaders of the new ones this often
}

bool UAVStartCurtainSubsystem::DoesSupportWorldType(const EWorldType::Type WorldType) const
{
	return WorldType == EWorldType::Game || WorldType == EWorldType::PIE;
}

TStatId UAVStartCurtainSubsystem::GetStatId() const
{
	RETURN_QUICK_DECLARE_CYCLE_STAT(UAVStartCurtainSubsystem, STATGROUP_Tickables);
}

void UAVStartCurtainSubsystem::Deinitialize()
{
	ShowNotice(false);
	Super::Deinitialize();
}

void UAVStartCurtainSubsystem::CountShaders(double Now, bool bWait, bool bStands)
{
	int32 NewJobs = 0;
#if WITH_EDITOR
	if (bWait && !bAskedLast && (bStands || Now >= NextAsk))
	{
		// Materials compile when they are first drawn. The ground round the feet is first drawn some steps into a walk.
		// Asked for while the ground still loads: even shaders from the cache take 2 s, on every start (Kanpeki). The last
		// time is when the near plants stand, because every material of the start is loaded then.
		bAskedLast = bStands;
		NextAsk = Now + AskSeconds;
		UMaterialInterface::SubmitRemainingJobsForWorld(nullptr, EMaterialShaderPrecompileMode::Background);
	}
	NewJobs = GShaderCompilingManager ? GShaderCompilingManager->GetNumRemainingJobs() : 0;
#endif
	// Textures and meshes are built the first time, too. Until then a texture is a checker, and trees stand there magenta
	// (Kanpeki, 2026-12-29: 203 textures were left when the curtain rose).
	int32 NewAssets = 0;
#if WITH_EDITOR
	NewAssets = FMath::Max(FAssetCompilingManager::Get().GetNumRemainingAssets() - NewJobs, 0); // it counts shaders as well
#endif
	AssetsMovedAt = NewAssets != Assets ? Now : AssetsMovedAt;
	Assets = NewAssets;
	const int32 NewPipelines = int32(PipelineStateCache::NumActivePrecacheRequests());
	JobsMovedAt = NewJobs != Jobs ? Now : JobsMovedAt;
	PipelinesMovedAt = NewPipelines != Pipelines ? Now : PipelinesMovedAt;
	Jobs = NewJobs;
	Pipelines = NewPipelines;
}

void UAVStartCurtainSubsystem::ShowNotice(bool bShow)
{
	UGameViewportClient* Viewport = GetWorld() ? GetWorld()->GetGameViewport() : nullptr;
	if (bShow && !Notice.IsValid() && Viewport)
	{
		Notice = SNew(SBox).HAlign(HAlign_Center).VAlign(VAlign_Center).Visibility(EVisibility::HitTestInvisible)
		[
			SNew(STextBlock)
			.Text(NSLOCTEXT("AVRender", "FirstStart", "Preparing the world for the first start. This happens once after an update."))
			.Font(FCoreStyle::GetDefaultFontStyle("Regular", 16))
			.ColorAndOpacity(FLinearColor(0.75f, 0.8f, 0.85f, 0.9f))
		];
		Viewport->AddViewportWidgetContent(Notice.ToSharedRef(), 30);
	}
	else if (!bShow && Notice.IsValid())
	{
		if (Viewport)
		{
			Viewport->RemoveViewportWidgetContent(Notice.ToSharedRef());
		}
		Notice.Reset();
	}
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
	const float Extra = FMath::Max(0.0f, CVarStartCurtainShaders.GetValueOnGameThread());
	CountShaders(Now, Extra > 0.0f, ReadySince > 0.0);
	const bool bBuilding = Extra > 0.0f && Assets > 0 && Now - AssetsMovedAt < AssetsStuckSeconds;
	const bool bCompiling = bBuilding || (Extra > 0.0f && Jobs > 0 && Now - JobsMovedAt < StuckSeconds);
	CompilingSince = !bCompiling ? 0.0 : CompilingSince > 0.0 ? CompilingSince : Now;
	const bool bPipelines = Extra > 0.0f && Pipelines > 0 && Now - PipelinesMovedAt < StuckSeconds && Stood < PipelineSeconds;
	const bool bPlace = Stood >= SettleSeconds && (Stood >= MiddleSeconds || Vegetation->IsPlaceReady(2)) && !bCompiling && !bPipelines;
	UAVStartHoldSubsystem* Hold = World->GetSubsystem<UAVStartHoldSubsystem>();
	if (Hold)
	{
		Hold->SetPhase(Stood >= SettleSeconds ? AV::Start::Phase::PlaceStands : AV::Start::Phase::Loading);
	}
	// Counted from the first time, not again when new materials of the craft compile.
	CraftSince = CraftSince <= 0.0 && bPlace ? Now : CraftSince;
	const bool bCraft = Hold && CraftSince > 0.0 && Hold->GetHolds().Waits(Now, CraftSince, FMath::Max(0.0f, CVarStartCurtainCraft.GetValueOnGameThread()));
	const bool bReady = bPlace && !bCraft;
	// The usual limit counts from the end of the compiling: meshes wait for their shaders, and plants for their meshes.
	BusyAt = bCompiling || bCraft ? Now : FMath::Max(BusyAt, StartedAt);
	const bool bGiveUp = Now - BusyAt >= Longest || Now - StartedAt >= Longest + Extra;
	ShowNotice(!bReady && !bGiveUp && bCompiling && Now - CompilingSince >= NoticeSeconds);
	if (Now - LoggedAt >= 1.0)
	{
		LoggedAt = Now;
		UE_LOG(LogAetherVoxel, Log, TEXT("AVRender: start curtain, %.1f s: %s; %d shaders to compile, %d textures and meshes to build, %d pipeline states to build%s."), Now - StartedAt, *Missing, Jobs, Assets, Pipelines, bCraft ? TEXT("; craft to place") : TEXT(""));
	}
	if (bReady || bGiveUp)
	{
		if (Vegetation)
		{
			Vegetation->SetHurry(false);
		}
		if (Hold)
		{
			Hold->SetPhase(AV::Start::Phase::Open);
		}
		ShowNotice(false);
		Camera->StartCameraFade(1.0f, 0.0f, FadeSeconds, FLinearColor::Black, /*bShouldFadeAudio*/ false, /*bHoldWhenFinished*/ false);
		UE_LOG(LogAetherVoxel, Log, TEXT("AVRender: the first picture after %.1f s (%s)."), Now - StartedAt, bReady ? TEXT("ground and plants stand") : *(TEXT("gave up waiting: ") + Missing));
		bDone = true;
	}
}
