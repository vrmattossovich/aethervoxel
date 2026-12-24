// Copyright AetherVoxel. All rights reserved.

#include "Debug/AVPerfBenchSubsystem.h"
#include "AVCoreModule.h"

#include "Engine/Engine.h"
#include "Engine/World.h"
#include "HAL/IConsoleManager.h"
#include "HAL/PlatformTime.h"
#include "Misc/DateTime.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "RHI.h"
#include "RenderCore.h"

namespace
{
	FAutoConsoleCommandWithWorldAndArgs GPerfBenchCmd(TEXT("AV.Perf.Bench"),
		TEXT("AV.Perf.Bench [frames=240] [profile]: A/B the frame cost of each feature on the current view (keep the camera still).\n")
		TEXT("Results go to the log (\"AV perf\") and Saved/AetherVoxel/Perf/. \"profile\" adds one ProfileGPU dump at the end."),
		FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
		{
			UAVPerfBenchSubsystem* B = World ? World->GetSubsystem<UAVPerfBenchSubsystem>() : nullptr;
			if (!B)
			{
				UE_LOG(LogAetherVoxel, Warning, TEXT("AV.Perf.Bench: run it in the game or PIE viewport console."));
				return;
			}
			int32 Frames = 240;
			bool bProfile = false;
			for (const FString& A : Args)
			{
				if (A.Equals(TEXT("profile"), ESearchCase::IgnoreCase)) { bProfile = true; }
				else if (A.IsNumeric()) { Frames = FCString::Atoi(*A); }
			}
			B->Start(Frames, bProfile);
		}));

	constexpr int32 WarmupFrames = 60;

	double Median(TArray<float> V)
	{
		if (V.Num() == 0) { return 0.0; }
		V.Sort();
		return V[V.Num() / 2];
	}
}

TStatId UAVPerfBenchSubsystem::GetStatId() const
{
	RETURN_QUICK_DECLARE_CYCLE_STAT(UAVPerfBenchSubsystem, STATGROUP_Tickables);
}

bool UAVPerfBenchSubsystem::DoesSupportWorldType(const EWorldType::Type WorldType) const
{
	return WorldType == EWorldType::Game || WorldType == EWorldType::PIE;
}

void UAVPerfBenchSubsystem::BuildPhases()
{
	Phases.Reset();
	auto Add = [this](const TCHAR* Name, TArray<FString> Apply, TArray<FString> Revert = {})
	{
		FPhase& P = Phases.AddDefaulted_GetRef();
		P.Name = Name;
		P.Apply = MoveTemp(Apply);
		P.Revert = MoveTemp(Revert);
	};
	// Shipping features: what each one costs now.
	Add(TEXT("baseline (everything on)"), {});
	Add(TEXT("sun turns every frame (old)"), {TEXT("AV.Sky.SunStepDeg 0")});
	Add(TEXT("clouds off"), {TEXT("AV.Clouds.Enable 0")});
	Add(TEXT("rain shafts off"), {TEXT("AV.Clouds.RainShafts 0")});
	Add(TEXT("stars off"), {TEXT("AV.Sky.Stars 0")});
	Add(TEXT("vegetation hidden"), {TEXT("ShowFlag.InstancedStaticMeshes 0"), TEXT("ShowFlag.InstancedFoliage 0")},
		{TEXT("ShowFlag.InstancedStaticMeshes 2"), TEXT("ShowFlag.InstancedFoliage 2")});
	Add(TEXT("plants past their draw distance kept (old)"), {TEXT("AV.Vegetation.HideOutOfRange 0")});
	Add(TEXT("plant shadows off"), {TEXT("AV.Vegetation.ShadowMaxLod -1")});
	// Ways to make plants cheaper, one at a time (the look has to be judged separately).
	Add(TEXT("plant lever: leaf masks to 40 m"), {TEXT("AV.Vegetation.MaskDistance 40")});
	Add(TEXT("plant lever: leaf masks to 80 m"), {TEXT("AV.Vegetation.MaskDistance 80")});
	Add(TEXT("plant lever: wind to 30 m"), {TEXT("AV.Vegetation.WindDistance 30")});
	Add(TEXT("plant lever: shadows sway to 10 m"), {TEXT("AV.Vegetation.ShadowSwayDistance 10")});
	Add(TEXT("plant lever: shadows never sway"), {TEXT("AV.Vegetation.ShadowCache 1")});
	Add(TEXT("plant lever: shadows to LOD 2"), {TEXT("AV.Vegetation.ShadowMaxLod 2")});
	Add(TEXT("plant lever: shadow budget 1.5"), {TEXT("r.Shadow.Virtual.DynamicRes.LoadBudget 1.5")});
	Add(TEXT("plant lever: no coarse shadow pages"), {TEXT("r.Shadow.Virtual.MarkCoarsePagesDirectional 0")});
	Add(TEXT("sea plants hidden"), {TEXT("AV.Vegetation.SeaPlants 0")});
	Add(TEXT("sea animals off"), {TEXT("AV.Sea.Enable 0")});
	Add(TEXT("underwater view off"), {TEXT("AV.Water.Underwater 0")});
	Add(TEXT("ocean hidden"), {TEXT("AV.Water.Enable 0")});
	Add(TEXT("orbital impostors off"), {TEXT("AV.Orbital.Impostors 0")});
	Add(TEXT("cockpit glass hidden"), {TEXT("ShowFlag.WidgetComponents 0")}, {TEXT("ShowFlag.WidgetComponents 2")});
	Add(TEXT("HUD hidden"), {TEXT("ShowFlag.HUD 0")}, {TEXT("ShowFlag.HUD 2")});
	Add(TEXT("audio off"), {TEXT("AV.Audio.Enable 0")});
	Add(TEXT("translucency hidden (rain, particles)"), {TEXT("ShowFlag.Translucency 0")}, {TEXT("ShowFlag.Translucency 2")});
	// Engine features: diagnostics only, to see how the rest of the frame splits.
	Add(TEXT("diag: VSM cache off"), {TEXT("r.Shadow.Virtual.Cache 0")});
	Add(TEXT("diag: dynamic shadows off"), {TEXT("ShowFlag.DynamicShadows 0")}, {TEXT("ShowFlag.DynamicShadows 2")});
	Add(TEXT("diag: VSM non-Nanite coarse pages off"), {TEXT("r.Shadow.Virtual.NonNanite.IncludeInCoarsePages 0")});
	Add(TEXT("diag: Lumen reflections off"), {TEXT("r.Lumen.Reflections.Allow 0")});
	Add(TEXT("diag: Lumen GI off"), {TEXT("r.Lumen.DiffuseIndirect.Allow 0")});
	Add(TEXT("diag: sky light real-time capture off"), {TEXT("r.SkyLight.RealTimeReflectionCapture 0")});
	Add(TEXT("diag: volumetric fog off"), {TEXT("r.VolumetricFog 0")});
	Add(TEXT("diag: atmosphere hidden"), {TEXT("ShowFlag.Atmosphere 0")}, {TEXT("ShowFlag.Atmosphere 2")});
	Add(TEXT("diag: fog hidden"), {TEXT("ShowFlag.Fog 0")}, {TEXT("ShowFlag.Fog 2")});
	Add(TEXT("diag: motion blur off"), {TEXT("r.MotionBlurQuality 0")});
	Add(TEXT("diag: 67% screen percentage"), {TEXT("r.ScreenPercentage 67")});
	Add(TEXT("baseline again (drift check)"), {});
}

void UAVPerfBenchSubsystem::Start(int32 FramesPerPhase, bool bProfileGpu)
{
	if (Phase >= 0)
	{
		UE_LOG(LogAetherVoxel, Warning, TEXT("AV.Perf.Bench is already running."));
		return;
	}
	Frames = FMath::Clamp(FramesPerPhase, 30, 5000);
	bProfile = bProfileGpu;
	BuildPhases();
	Phase = 0;
	Frame = 0;
	UE_LOG(LogAetherVoxel, Display, TEXT("AV perf: benchmark started, %d phases x (%d warm-up + %d measured frames). Keep the camera still."),
		Phases.Num(), WarmupFrames, Frames);
}

void UAVPerfBenchSubsystem::BeginPhase(FPhase& P)
{
	IConsoleManager& CM = IConsoleManager::Get();
	for (const FString& Cmd : P.Apply)
	{
		FString Name, Value;
		if (!Cmd.Split(TEXT(" "), &Name, &Value))
		{
			Name = Cmd;
		}
		if (IConsoleVariable* V = CM.FindConsoleVariable(*Name))
		{
			if (V->TestFlags(ECVF_ReadOnly))
			{
				// Set() may still change the value, but the engine only expects it at start-up, so the
				// numbers would mean nothing. Compare two starts with -dpcvars instead.
				P.bSkipped = true;
				P.bNeedsRestart = true;
				continue;
			}
			P.Saved.Emplace(Name, V->GetString());
			V->Set(*Value, ECVF_SetByConsole);
		}
		else if (Name.StartsWith(TEXT("ShowFlag.")) || CM.FindConsoleObject(*Name))
		{
			GEngine->Exec(GetWorld(), *Cmd);
		}
		else
		{
			P.bSkipped = true; // that feature is not in this build
		}
	}
}

void UAVPerfBenchSubsystem::EndPhase(FPhase& P)
{
	IConsoleManager& CM = IConsoleManager::Get();
	for (int32 I = P.Saved.Num() - 1; I >= 0; --I)
	{
		if (IConsoleVariable* V = CM.FindConsoleVariable(*P.Saved[I].Key))
		{
			V->Set(*P.Saved[I].Value, ECVF_SetByConsole);
		}
	}
	for (const FString& Cmd : P.Revert)
	{
		GEngine->Exec(GetWorld(), *Cmd);
	}
}

void UAVPerfBenchSubsystem::Tick(float DeltaTime)
{
	Super::Tick(DeltaTime);
	if (Phase < 0 || !GEngine)
	{
		return;
	}
	FPhase& P = Phases[Phase];
	if (Frame == 0)
	{
		BeginPhase(P);
	}
	if (Frame >= WarmupFrames && !P.bSkipped)
	{
		const double Gpu = FPlatformTime::ToMilliseconds64(RHIGetGPUFrameCycles(0));
		if (Gpu > 0.0 && Gpu < 1000.0)
		{
			P.Gpu += Gpu;
			P.GpuSamples.Add(float(Gpu));
			P.Game += FPlatformTime::ToMilliseconds(GGameThreadTime);
			P.Render += FPlatformTime::ToMilliseconds(GRenderThreadTime);
			P.Rhi += FPlatformTime::ToMilliseconds(GRHIThreadTime);
			P.Frame += DeltaTime * 1000.0;
			++P.Count;
		}
	}
	GEngine->AddOnScreenDebugMessage(static_cast<uint64>(0xAE7B000), 0.0f, FColor::Yellow,
		FString::Printf(TEXT("AV perf bench %d/%d: %s  (keep the camera still)"), Phase + 1, Phases.Num(), *P.Name));

	const bool bDone = P.bSkipped ? Frame >= 1 : Frame >= WarmupFrames + Frames;
	if (!bDone)
	{
		++Frame;
		return;
	}
	EndPhase(P);
	Frame = 0;
	if (++Phase >= Phases.Num())
	{
		Phase = -1;
		Report();
		if (bProfile)
		{
			if (IConsoleVariable* V = IConsoleManager::Get().FindConsoleVariable(TEXT("r.ProfileGPU.ShowUI")))
			{
				V->Set(0, ECVF_SetByConsole); // print the tree to the log instead of opening a window
			}
			GEngine->Exec(GetWorld(), TEXT("ProfileGPU"));
		}
	}
}

void UAVPerfBenchSubsystem::Report()
{
	const FPhase& Base = Phases[0];
	const double BaseGpu = Base.Count ? Base.Gpu / Base.Count : 0.0;
	const double BaseFrame = Base.Count ? Base.Frame / Base.Count : 0.0;
	TArray<FString> Csv;
	Csv.Add(TEXT("phase,gpu_ms,gpu_median_ms,gpu_delta_ms,game_ms,render_ms,rhi_ms,frame_ms,fps,frame_delta_ms,samples"));
	UE_LOG(LogAetherVoxel, Display, TEXT("AV perf  %-42s %8s %8s %8s %7s %7s %7s %8s %6s"),
		TEXT("phase"), TEXT("GPU"), TEXT("median"), TEXT("vs base"), TEXT("game"), TEXT("render"), TEXT("RHI"), TEXT("frame"), TEXT("fps"));
	for (const FPhase& P : Phases)
	{
		if (P.bSkipped || P.Count == 0)
		{
			UE_LOG(LogAetherVoxel, Display, TEXT("AV perf  %-42s skipped (%s)"), *P.Name,
				P.bNeedsRestart ? TEXT("read-only while running: compare two starts with -dpcvars") : TEXT("not in this build"));
			Csv.Add(FString::Printf(TEXT("\"%s\",,,,,,,,,,0"), *P.Name));
			continue;
		}
		const double N = P.Count;
		const double Gpu = P.Gpu / N, Med = Median(P.GpuSamples), Gt = P.Game / N, Rt = P.Render / N, Rhi = P.Rhi / N, Fr = P.Frame / N;
		UE_LOG(LogAetherVoxel, Display, TEXT("AV perf  %-42s %8.2f %8.2f %+8.2f %7.2f %7.2f %7.2f %8.2f %6.1f"),
			*P.Name, Gpu, Med, Gpu - BaseGpu, Gt, Rt, Rhi, Fr, 1000.0 / FMath::Max(Fr, 0.001));
		Csv.Add(FString::Printf(TEXT("\"%s\",%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.2f,%.3f,%d"),
			*P.Name, Gpu, Med, Gpu - BaseGpu, Gt, Rt, Rhi, Fr, 1000.0 / FMath::Max(Fr, 0.001), Fr - BaseFrame, P.Count));
	}
	const FString Path = FPaths::ProjectSavedDir() / TEXT("AetherVoxel/Perf") / FString::Printf(TEXT("bench-%s.csv"), *FDateTime::Now().ToString(TEXT("%Y%m%d-%H%M%S")));
	if (FFileHelper::SaveStringArrayToFile(Csv, *Path))
	{
		UE_LOG(LogAetherVoxel, Display, TEXT("AV perf: results written to %s"), *FPaths::ConvertRelativePathToFull(Path));
	}
	if (GEngine)
	{
		GEngine->AddOnScreenDebugMessage(-1, 20.0f, FColor::Green, TEXT("AV perf bench done: see the log (\"AV perf\") or Saved/AetherVoxel/Perf/."));
	}
}
