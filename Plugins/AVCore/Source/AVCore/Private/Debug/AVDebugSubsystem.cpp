// Copyright AetherVoxel. All rights reserved.

#include "Debug/AVDebugSubsystem.h"
#include "Frames/AVFrameSubsystem.h"
#include "Frames/AVFrameAnchorComponent.h"
#include "Time/AVUniversalClockSubsystem.h"
#include "Services/AVServiceRegistry.h"
#include "Contracts/AVEnvironmentQuery.h"
#include "AVCoreConversions.h"
#include "Engine/Engine.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "HAL/IConsoleManager.h"

static TAutoConsoleVariable<int32> CVarDebugOverlay(
	TEXT("AV.Debug.Overlay"), 0,
	TEXT("1 = show the AetherVoxel frames/clock/environment overlay."));

void UAVDebugSubsystem::Tick(float DeltaTime)
{
	SmoothedFrameMs = FMath::Lerp(SmoothedFrameMs, DeltaTime * 1000.0, 0.05);
	if (CVarDebugOverlay.GetValueOnGameThread() == 0 || !GEngine)
	{
		return;
	}

	TArray<FString> Lines;
	const UWorld* World = GetWorld();
	const UAVUniversalClockSubsystem* Clock = World->GetSubsystem<UAVUniversalClockSubsystem>();
	const UAVFrameSubsystem* Frames = World->GetSubsystem<UAVFrameSubsystem>();

	Lines.Add(FString::Printf(TEXT("frame %.2f ms (%.0f fps)"), SmoothedFrameMs, 1000.0 / FMath::Max(SmoothedFrameMs, 0.001)));
	if (Clock)
	{
		Lines.Add(FString::Printf(TEXT("universal t %.3f s  warp x%.0f  substeps %d"), Clock->GetUniversalTime(), Clock->GetWarp(), Clock->GetLastFrameSubsteps()));
	}
	if (Frames)
	{
		const AV::DVec3& R = Frames->GetRebaseOrigin();
		Lines.Add(FString::Printf(TEXT("active frame %s  rebase origin (%.0f, %.0f, %.0f) m"), *Frames->GetActiveFrameId().ToString(), R.X, R.Y, R.Z));
		if (const UAVFrameAnchorComponent* Focus = Frames->GetFocus(); Focus && Focus->GetOwner())
		{
			const FVector EnginePos = Focus->GetOwner()->GetActorLocation();
			const AV::DVec3 Local = Frames->EngineToFrameLocal(EnginePos);
			const AV::KinematicState Sys = Frames->EngineToSystem(EnginePos, Focus->GetEngineVelocity());
			Lines.Add(FString::Printf(TEXT("focus engine (%.1f, %.1f, %.1f) m"), EnginePos.X * 0.01, EnginePos.Y * 0.01, EnginePos.Z * 0.01));
			Lines.Add(FString::Printf(TEXT("focus frame-local |r| %.3f km"), Local.Length() / 1000.0));
			Lines.Add(FString::Printf(TEXT("focus system (%.4e, %.4e, %.4e) m  |v| %.1f m/s"), Sys.Position.X, Sys.Position.Y, Sys.Position.Z, Sys.Velocity.Length()));

			if (const UAVServiceRegistry* Registry = World->GetSubsystem<UAVServiceRegistry>())
			{
				if (const IAVEnvironmentQuery* Env = Registry->Get<IAVEnvironmentQuery>())
				{
					const FAVEnvironmentSample S = Env->QueryEnvironment(EnginePos);
					Lines.Add(FString::Printf(TEXT("alt %.1f m  g %.2f m/s2  rho %.4f kg/m3  T %.1f K"), S.Altitude, S.Gravity.Size() * 0.01, S.AirDensity, S.Temperature));
				}
			}
		}
	}
	OnCollectOverlayLines.Broadcast(Lines);

	// Fixed keys so lines update in place instead of scrolling.
	for (int32 I = 0; I < Lines.Num(); ++I)
	{
		GEngine->AddOnScreenDebugMessage(static_cast<uint64>(0xAE70000 + I), 0.0f, FColor::Cyan, Lines[I]);
	}
}

TStatId UAVDebugSubsystem::GetStatId() const
{
	RETURN_QUICK_DECLARE_CYCLE_STAT(UAVDebugSubsystem, STATGROUP_Tickables);
}

bool UAVDebugSubsystem::DoesSupportWorldType(const EWorldType::Type WorldType) const
{
	return WorldType == EWorldType::Game || WorldType == EWorldType::PIE;
}
