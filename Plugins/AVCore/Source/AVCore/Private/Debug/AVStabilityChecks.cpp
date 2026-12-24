// Copyright AetherVoxel. All rights reserved.
//
// Two checks for "nothing in the game is unstable":
//   AV.Nanite.Audit          what is drawn without Nanite right now, by class and mesh
//   AV.Perf.MemoryWatch [m]  samples memory while the game is played or a test route runs, then says
//                            whether it kept growing (a leak ends in a crash hours later)

#include "AVCoreModule.h"

#include "Components/InstancedStaticMeshComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Containers/Ticker.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "HAL/IConsoleManager.h"
#include "HAL/PlatformMemory.h"
#include "HAL/PlatformTime.h"
#include "RHI.h"
#include "RHIStats.h"
#include "UObject/UObjectArray.h"
#include "UObject/UObjectIterator.h"

namespace
{
	void NaniteAudit(UWorld* World)
	{
		if (!World)
		{
			return;
		}
		struct FEntry { int32 Components = 0; int64 Instances = 0; };
		TMap<FString, FEntry> Plain;
		int32 NumNanite = 0;
		int64 NaniteInstances = 0;
		for (TObjectIterator<UPrimitiveComponent> It; It; ++It)
		{
			const UPrimitiveComponent* C = *It;
			if (C->GetWorld() != World || !C->IsRegistered() || !C->IsVisible() || !C->SceneProxy)
			{
				continue;
			}
			FString Name = C->GetClass()->GetName();
			int64 Instances = 1;
			if (const UStaticMeshComponent* S = Cast<UStaticMeshComponent>(C))
			{
				const UStaticMesh* Mesh = S->GetStaticMesh();
				if (const UInstancedStaticMeshComponent* I = Cast<UInstancedStaticMeshComponent>(S))
				{
					Instances = I->GetInstanceCount();
				}
				if (!Mesh || Instances == 0)
				{
					continue;
				}
				if (C->SceneProxy->IsNaniteMesh())
				{
					++NumNanite;
					NaniteInstances += Instances;
					continue;
				}
				// "has Nanite data": the mesh is fine, the material or the component keeps it from being used.
				Name += TEXT(" ") + Mesh->GetPathName() + (Mesh->HasValidNaniteData() ? TEXT(" (has Nanite data)") : TEXT(""));
			}
			FEntry& E = Plain.FindOrAdd(Name);
			++E.Components;
			E.Instances += Instances;
		}
		Plain.KeySort([](const FString& A, const FString& B) { return A < B; });
		UE_LOG(LogAetherVoxel, Display, TEXT("AVNanite: %d Nanite components (%lld instances); %d kinds drawn without Nanite:"), NumNanite, NaniteInstances, Plain.Num());
		for (const TPair<FString, FEntry>& P : Plain)
		{
			UE_LOG(LogAetherVoxel, Display, TEXT("AVNanite:   %s: %d components, %lld instances"), *P.Key, P.Value.Components, P.Value.Instances);
		}
	}

	FAutoConsoleCommandWithWorld GNaniteAuditCmd(TEXT("AV.Nanite.Audit"),
		TEXT("Log everything on screen that is not drawn by Nanite, by component class and mesh (\"AVNanite\" lines)."),
		FConsoleCommandWithWorldDelegate::CreateStatic(&NaniteAudit));

	struct FMemorySample
	{
		double Minutes = 0.0;
		double SystemMB = 0.0;
		double GpuMB = 0.0; // streaming and other textures plus buffers the RHI reports
		int32 Objects = 0;
	};

	struct FMemoryWatch
	{
		TArray<FMemorySample> Samples;
		double Start = 0.0;
		double Length = 0.0; // min
		FTSTicker::FDelegateHandle Handle;
	};
	FMemoryWatch GWatch;

	FMemorySample TakeSample()
	{
		FMemorySample S;
		S.Minutes = (FPlatformTime::Seconds() - GWatch.Start) / 60.0;
		S.SystemMB = double(FPlatformMemory::GetStats().UsedVirtual) / 1048576.0;
		FTextureMemoryStats T;
		RHIGetTextureMemoryStats(T);
		S.GpuMB = double(T.StreamingMemorySize + T.NonStreamingMemorySize) / 1048576.0;
		S.Objects = GUObjectArray.GetObjectArrayNumMinusAvailable();
		return S;
	}

	/** Lowest value in a slice of the run: the floor after garbage collection, not a passing peak. */
	template <typename TGet>
	double Floor(int32 From, int32 To, TGet Get)
	{
		double Low = TNumericLimits<double>::Max();
		for (int32 I = From; I < To; ++I)
		{
			Low = FMath::Min(Low, double(Get(GWatch.Samples[I])));
		}
		return Low;
	}

	void FinishWatch()
	{
		const int32 N = GWatch.Samples.Num();
		if (N < 12)
		{
			UE_LOG(LogAetherVoxel, Warning, TEXT("AVMemory: only %d samples, no verdict; run it for at least 3 minutes."), N);
			return;
		}
		// The first third is loading and warming up: compare the floors of the other two.
		const int32 A = N / 3, B = 2 * N / 3;
		auto System = [](const FMemorySample& S) { return S.SystemMB; };
		auto Gpu = [](const FMemorySample& S) { return S.GpuMB; };
		auto Objects = [](const FMemorySample& S) { return double(S.Objects); };
		const double Minutes = GWatch.Samples[(B + N) / 2].Minutes - GWatch.Samples[(A + B) / 2].Minutes;
		const double SystemRise = Floor(B, N, System) - Floor(A, B, System);
		const double GpuRise = Floor(B, N, Gpu) - Floor(A, B, Gpu);
		const double ObjectRise = Floor(B, N, Objects) - Floor(A, B, Objects);
		const bool bPass = SystemRise < 300.0 && GpuRise < 300.0 && ObjectRise < 20000.0;
		UE_LOG(LogAetherVoxel, Display, TEXT("AVMemory: %s after %.1f min; over the last %.1f min system %+.0f MB, textures %+.0f MB, objects %+.0f"),
			bPass ? TEXT("PASS") : TEXT("FAIL (still growing)"), GWatch.Samples.Last().Minutes, Minutes, SystemRise, GpuRise, ObjectRise);
	}

	FAutoConsoleCommand GMemoryWatchCmd(TEXT("AV.Perf.MemoryWatch"),
		TEXT("AV.Perf.MemoryWatch [minutes=30]: sample memory every 10 s and say at the end whether it kept growing (\"AVMemory\" lines). 0 stops and reports now."),
		FConsoleCommandWithArgsDelegate::CreateLambda([](const TArray<FString>& Args)
		{
			const double Minutes = Args.Num() > 0 ? FCString::Atod(*Args[0]) : 30.0;
			if (GWatch.Handle.IsValid())
			{
				FTSTicker::GetCoreTicker().RemoveTicker(GWatch.Handle);
				GWatch.Handle.Reset();
				FinishWatch();
			}
			if (Minutes <= 0.0)
			{
				return;
			}
			GWatch.Samples.Reset();
			GWatch.Start = FPlatformTime::Seconds();
			GWatch.Length = Minutes;
			GWatch.Handle = FTSTicker::GetCoreTicker().AddTicker(FTickerDelegate::CreateLambda([](float)
			{
				const FMemorySample S = TakeSample();
				GWatch.Samples.Add(S);
				UE_LOG(LogAetherVoxel, Display, TEXT("AVMemory: %.1f min system %.0f MB textures %.0f MB objects %d"), S.Minutes, S.SystemMB, S.GpuMB, S.Objects);
				if (S.Minutes < GWatch.Length)
				{
					return true;
				}
				FinishWatch();
				GWatch.Handle.Reset();
				return false;
			}), 10.0f);
		}));
}
