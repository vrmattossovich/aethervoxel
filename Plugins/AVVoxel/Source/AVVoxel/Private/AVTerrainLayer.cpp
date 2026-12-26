// Copyright AetherVoxel. All rights reserved.

#include "AVTerrainLayer.h"

#include "AVCoreConversions.h"
#include "AVCoreModule.h"
#include "AVTerrainMeshComponent.h"
#include "Pure/AVTerrainClusters.h"

#include "Async/Async.h"
#include "Components/PrimitiveComponent.h"
#include "GameFramework/Actor.h"
#include "HAL/PlatformTime.h"
#include "Materials/MaterialInterface.h"
#include "Misc/QueuedThreadPool.h"
#include "ProceduralMeshComponent.h"
#include "UObject/GCObject.h"

// --- Mesh building (workers) ------------------------------------------------------------------------

namespace AVTerrain
{
	/**
	 * Per-vertex material ids -> a per-mesh palette (up to 8 ids, by total weight) and per-vertex
	 * slot weights. Weights interpolate correctly across triangles, unlike ids (interpolating id 3
	 * and id 9 would show id 6 in between). A vertex whose id missed the palette (rare: more than
	 * 8 materials in one chunk) gives its weight to the dominant material.
	 */
	static void BuildMaterialWeights(const std::vector<uint8_t>& Materials, int32 NumVerts, FAVTerrainMesh& R)
	{
		float Total[256] = {};
		for (int32 I = 0; I < NumVerts; ++I)
		{
			const uint8 M = Materials[size_t(3 * I)], S = Materials[size_t(3 * I + 1)];
			const float B = Materials[size_t(3 * I + 2)] / 255.0f;
			Total[M] += (M != 0) ? 1.0f - B : 0.0f;
			Total[S] += (S != 0) ? B : 0.0f;
		}
		int32 Slot[256];
		for (int32& V : Slot)
		{
			V = INDEX_NONE;
		}
		R.PaletteCount = 0;
		for (int32 K = 0; K < PaletteSize; ++K)
		{
			int32 BestId = 0;
			for (int32 Id = 1; Id < 256; ++Id)
			{
				if (Slot[Id] == INDEX_NONE && Total[Id] > Total[BestId])
				{
					BestId = Id;
				}
			}
			if (BestId == 0 || Total[BestId] <= 0.0f)
			{
				break;
			}
			Slot[BestId] = K;
			R.Palette[K] = uint8(BestId);
			++R.PaletteCount;
		}
		if (R.PaletteCount == 0)
		{
			R.Palette[0] = 2; // nothing but air ids: show rock rather than nothing
			R.PaletteCount = 1;
		}

		R.Colors.SetNumUninitialized(NumVerts);
		R.UV0.SetNumUninitialized(NumVerts);
		R.UV1.SetNumUninitialized(NumVerts);
		for (int32 I = 0; I < NumVerts; ++I)
		{
			float W[PaletteSize] = {};
			const uint8 M = Materials[size_t(3 * I)], S = Materials[size_t(3 * I + 1)];
			const float B = (S != 0) ? Materials[size_t(3 * I + 2)] / 255.0f : 0.0f;
			auto Add = [&](uint8 Id, float Weight)
			{
				const int32 K = (Id != 0 && Slot[Id] != INDEX_NONE) ? Slot[Id] : 0;
				W[K] += Weight;
			};
			Add(M, 1.0f - B);
			if (B > 0.0f)
			{
				Add(S, B);
			}
			auto Q = [](float V) { return uint8(FMath::Clamp(FMath::RoundToInt(V * 255.0f), 0, 255)); };
			R.Colors[I] = FColor(Q(W[0]), Q(W[1]), Q(W[2]), Q(W[3]));
			R.UV0[I] = FVector2f(W[4], W[5]);
			R.UV1[I] = FVector2f(W[6], W[7]);
		}
	}

	void BuildMesh(const std::vector<AV::DVec3>& Positions, const std::vector<float>& Normals, const std::vector<uint8_t>& Materials,
		const std::vector<uint32_t>& Indices, const AV::DVec3& Origin, bool bFlip, FAVTerrainMesh& Out)
	{
		Out.Origin = Origin;
		const int32 NumVerts = int32(Positions.size());
		Out.Vertices.SetNumUninitialized(NumVerts);
		Out.Normals.SetNumUninitialized(NumVerts);
		for (int32 I = 0; I < NumVerts; ++I)
		{
			const AV::DVec3 L = Positions[size_t(I)] - Origin;
			Out.Vertices[I] = FVector3f(float(L.X * 100.0), float(L.Y * 100.0), float(L.Z * 100.0));
			Out.Normals[I] = FVector3f(Normals[size_t(3 * I)], Normals[size_t(3 * I + 1)], Normals[size_t(3 * I + 2)]);
		}
		BuildMaterialWeights(Materials, NumVerts, Out);
		const int32 NumIdx = int32(Indices.size());
		Out.Triangles.SetNumUninitialized(NumIdx);
		for (int32 I = 0; I + 2 < NumIdx; I += 3)
		{
			// The mesher winds counter-clockwise seen from outside (right-handed algebra);
			// Unreal's front faces use the opposite algebraic order.
			Out.Triangles[I] = Indices[size_t(I)];
			Out.Triangles[I + 1] = Indices[size_t(bFlip ? I + 2 : I + 1)];
			Out.Triangles[I + 2] = Indices[size_t(bFlip ? I + 1 : I + 2)];
		}
	}

	TArray<TSharedPtr<const FAVTerrainBatch>> MergeCluster(const TArray<TSharedPtr<const FAVTerrainMesh>>& Members, bool bFillGpu)
	{
		TArray<TSharedPtr<const FAVTerrainBatch>> Out;
		if (Members.IsEmpty())
		{
			return Out;
		}
		std::vector<AV::Voxel::TerrainPalette> Palettes(size_t(Members.Num()));
		for (int32 I = 0; I < Members.Num(); ++I)
		{
			AV::Voxel::TerrainPalette& P = Palettes[size_t(I)];
			P.Count = Members[I]->PaletteCount;
			for (int32 K = 0; K < P.Count; ++K)
			{
				P.Ids[K] = Members[I]->Palette[K];
			}
		}
		std::vector<AV::Voxel::PaletteGroup> Groups;
		AV::Voxel::GroupPalettes(Palettes, Groups);

		for (const AV::Voxel::PaletteGroup& G : Groups)
		{
			TSharedPtr<FAVTerrainBatch> B = MakeShared<FAVTerrainBatch>();
			const FAVTerrainMesh& First = *Members[G.Members.front()];
			B->Origin = First.Origin;
			B->Lod = First.Lod;
			B->PaletteCount = G.Palette.Count;
			for (int32 K = 0; K < PaletteSize; ++K)
			{
				B->Palette[K] = K < G.Palette.Count ? G.Palette.Ids[K] : G.Palette.Ids[0];
			}
			int32 NumV = 0, NumI = 0;
			for (const int32 M : G.Members)
			{
				NumV += Members[M]->Vertices.Num();
				NumI += Members[M]->Triangles.Num();
			}
			B->Positions.Reserve(NumV);
			B->Normals.Reserve(NumV);
			B->Colors.Reserve(NumV);
			B->UV0.Reserve(NumV);
			B->UV1.Reserve(NumV);
			B->Indices.Reserve(NumI);
			FVector3f Extent(1.0f);
			for (const int32 MI : G.Members)
			{
				const FAVTerrainMesh& M = *Members[MI];
				const uint32 Base = uint32(B->Positions.Num());
				const AV::DVec3 D = (M.Origin - B->Origin) * 100.0;
				for (const FVector3f& V : M.Vertices)
				{
					const FVector3f P(float(D.X + double(V.X)), float(D.Y + double(V.Y)), float(D.Z + double(V.Z)));
					B->Positions.Add(P);
					Extent = Extent.ComponentMax(P.GetAbs());
				}
				B->Normals.Append(M.Normals);
				int32 Remap[PaletteSize];
				G.Palette.Remap(Palettes[size_t(MI)], Remap);
				bool bIdentity = true;
				for (int32 K = 0; K < PaletteSize; ++K)
				{
					bIdentity &= Remap[K] == K || K >= Palettes[size_t(MI)].Count;
				}
				if (bIdentity)
				{
					B->Colors.Append(M.Colors);
					B->UV0.Append(M.UV0);
					B->UV1.Append(M.UV1);
				}
				else
				{
					for (int32 V = 0; V < M.Vertices.Num(); ++V)
					{
						const FColor C = M.Colors[V];
						const float In[PaletteSize] = {C.R / 255.0f, C.G / 255.0f, C.B / 255.0f, C.A / 255.0f, M.UV0[V].X, M.UV0[V].Y, M.UV1[V].X, M.UV1[V].Y};
						float W[PaletteSize] = {};
						for (int32 K = 0; K < PaletteSize; ++K)
						{
							W[Remap[K]] += In[K];
						}
						auto Q = [](float X) { return uint8(FMath::Clamp(FMath::RoundToInt(X * 255.0f), 0, 255)); };
						B->Colors.Add(FColor(Q(W[0]), Q(W[1]), Q(W[2]), Q(W[3])));
						B->UV0.Add(FVector2f(W[4], W[5]));
						B->UV1.Add(FVector2f(W[6], W[7]));
					}
				}
				for (const uint32 Idx : M.Triangles)
				{
					B->Indices.Add(Base + Idx);
				}
				++B->NumChunks;
			}
			B->HalfExtent = Extent + FVector3f(1.0f);
			if (bFillGpu)
			{
				B->FillGpu();
			}
			Out.Add(B);
		}
		return Out;
	}
} // namespace AVTerrain

// --- Layer --------------------------------------------------------------------------------------------

FAVTerrainLayer::~FAVTerrainLayer()
{
	// Components belong to the owner actor and go away with it; only wait for worker tasks.
	if (bHasPlanTask)
	{
		PlanTask.Wait();
		if (const TSharedPtr<FPlan>& Plan = PlanTask.GetResult())
		{
			Plan->Merges->Cancel();
		}
	}
	if (Merges)
	{
		Merges->Cancel();
	}
}

const TCHAR* FAVTerrainLayer::PhaseName() const
{
	switch (Phase)
	{
	case EPhase::Planning: return TEXT("planning");
	case EPhase::Merging: return TEXT("merging");
	case EPhase::Uploading: return TEXT("uploading");
	case EPhase::WaitingCollision: return TEXT("cooking collision");
	default: return TEXT("idle");
	}
}

void FAVTerrainLayer::Configure(AActor* InOwner, UMaterialInterface* InMaterial, const FAVTerrainLayerSettings& InSettings)
{
	AbortCommit(); // staged batches were built for the old settings
	if (Settings.Renderer != InSettings.Renderer)
	{
		// Pooled components of the other type are of no use any more. Displayed ones stay until
		// the next swap releases them (Release destroys a component of the wrong type).
		Pool.DestroyAll();
	}
	Owner = InOwner;
	Material = InMaterial;
	Settings = InSettings;
}

void FAVTerrainLayer::AddReferencedObjects(FReferenceCollector& Collector)
{
	Pool.AddReferencedObjects(Collector);
	Collector.AddReferencedObject(Material);
	for (auto& It : Displayed)
	{
		Collector.AddReferencedObjects(It.Value.Components);
	}
	for (FStaged& S : Staged)
	{
		Collector.AddReferencedObjects(S.Cluster.Components);
	}
	for (FCluster& L : Leaving)
	{
		Collector.AddReferencedObjects(L.Components);
	}
	for (FCluster& R : Retired)
	{
		Collector.AddReferencedObjects(R.Components);
	}
}

bool FAVTerrainLayer::NeedsCommit(const TArray<FAVTerrainCommitItem>& Target) const
{
	const FChunkMap& Shown = *DisplayedChunks;
	if (Target.Num() != Shown.Num())
	{
		return true;
	}
	for (const FAVTerrainCommitItem& T : Target)
	{
		const FChunkState* D = Shown.Find(T.Key);
		if (!D || D->Version != T.Version)
		{
			return true;
		}
	}
	return false;
}

/** Shared by the layers that merge; gone with the last of them. */
struct FAVTerrainLayer::FMergeThreads
{
	FQueuedThreadPool* Pool = nullptr;

	explicit FMergeThreads(int32 Threads) : Pool(FQueuedThreadPool::Allocate())
	{
		verify(Pool->Create(uint32(Threads), 256 * 1024, TPri_BelowNormal, TEXT("AVTerrainMerge")));
	}
	~FMergeThreads()
	{
		Pool->Destroy();
		delete Pool;
	}
};

TSharedPtr<FAVTerrainLayer::FPlan> FAVTerrainLayer::MakePlan(TArray<FAVTerrainCommitItem>&& Target, const TMap<uint64, uint64>& DisplayedSignatures,
	const TSharedPtr<const FChunkMap>& Shown, int32 ClusterLevels, int32 RootLod, bool bFillGpu, int32 MergeTasks, FMergeThreads* Threads)
{
	TSharedPtr<FPlan> Plan = MakeShared<FPlan>();
	TSharedPtr<FChunkMap> TargetChunks = MakeShared<FChunkMap>();
	TargetChunks->Reserve(Target.Num());
	TMap<uint64, TArray<const FAVTerrainCommitItem*>> ByCluster;
	for (const FAVTerrainCommitItem& T : Target)
	{
		const bool bNonEmpty = T.Mesh.IsValid() && !T.Mesh->Triangles.IsEmpty();
		TargetChunks->Add(T.Key, FChunkState{T.Version, bNonEmpty});
		if (bNonEmpty)
		{
			const uint64 Id = AV::Voxel::ClusterOf(T.Key, ClusterLevels, RootLod);
			Plan->TargetClusters.Add(Id); // clusters with something to draw
			ByCluster.FindOrAdd(Id).Add(&T);
		}
	}

	// Chunk diff for FAVTerrainChunksChangedEvent, against what is displayed now (nothing else
	// changes the displayed set while a commit runs).
	for (const auto& It : *Shown)
	{
		const FChunkState* T = TargetChunks->Find(It.Key);
		if (It.Value.bNonEmpty && (!T || T->Version != It.Value.Version))
		{
			Plan->Diff.Removed.Add(It.Key);
		}
	}
	for (const auto& It : *TargetChunks)
	{
		const FChunkState* D = Shown->Find(It.Key);
		if (It.Value.bNonEmpty && (!D || D->Version != It.Value.Version))
		{
			Plan->Diff.Added.Add(It.Key);
		}
	}

	TSharedPtr<FMerges> Merges = MakeShared<FMerges>();
	Merges->bFillGpu = bFillGpu;
	for (auto& It : ByCluster)
	{
		std::vector<std::pair<uint64_t, uint64_t>> KV;
		KV.reserve(size_t(It.Value.Num()));
		for (const FAVTerrainCommitItem* T : It.Value)
		{
			KV.emplace_back(T->Key, T->Version);
		}
		const uint64 Signature = AV::Voxel::ClusterSignature(KV);
		if (const uint64* D = DisplayedSignatures.Find(It.Key); D && *D == Signature)
		{
			++Plan->Kept;
			continue;
		}
		++Plan->Merged;
		It.Value.Sort([](const FAVTerrainCommitItem& A, const FAVTerrainCommitItem& B) { return A.Key < B.Key; });
		TArray<TSharedPtr<const FAVTerrainMesh>>& Members = Merges->Members.AddDefaulted_GetRef();
		Members.Reserve(It.Value.Num());
		for (const FAVTerrainCommitItem* T : It.Value)
		{
			Members.Add(T->Mesh);
		}
		FStaged& S = Plan->Staged.AddDefaulted_GetRef();
		S.Id = It.Key;
		S.Signature = Signature;
		S.Cluster.Signature = Signature;
	}
	const int32 NumMerges = Merges->Members.Num();
	Merges->Results.SetNum(NumMerges);
	const int32 NumTasks = MergeTasks > 0 ? FMath::Min(MergeTasks, NumMerges) : NumMerges;
	Merges->Tasks.Reserve(NumTasks);
	for (int32 I = 0; I < NumTasks; ++I)
	{
		// Waited for before the last reference goes (IsDone, Cancel), so a plain pointer: a shared one would keep itself alive.
		TUniqueFunction<void()> Run = [M = Merges.Get()]() { M->Run(); };
		Merges->Tasks.Add(Threads ? AsyncPool(*Threads->Pool, MoveTemp(Run)) : Async(EAsyncExecution::ThreadPool, MoveTemp(Run)));
	}
	Plan->Merges = MoveTemp(Merges);
	Plan->TargetChunks = MoveTemp(TargetChunks);
	return Plan;
}

TSharedPtr<FAVTerrainLayer::FMergeThreads> FAVTerrainLayer::GetMergeThreads(int32 Threads)
{
	static TWeakPtr<FMergeThreads> Shared; // game thread only
	TSharedPtr<FMergeThreads> T = Shared.Pin();
	if (!T && Threads > 0)
	{
		T = MakeShared<FMergeThreads>(FMath::Min(Threads, 16));
		Shared = T;
	}
	return T;
}

void FAVTerrainLayer::FMerges::Run()
{
	for (int32 I = Next++; I < Members.Num() && !bCancel; I = Next++)
	{
		Results[I] = AVTerrain::MergeCluster(Members[I], bFillGpu);
		Members[I].Empty();
	}
}

bool FAVTerrainLayer::FMerges::IsDone() const
{
	for (const TFuture<void>& T : Tasks)
	{
		if (!T.IsReady())
		{
			return false;
		}
	}
	return true;
}

void FAVTerrainLayer::FMerges::Cancel()
{
	bCancel = true;
	for (const TFuture<void>& T : Tasks)
	{
		T.Wait();
	}
}

void FAVTerrainLayer::BeginCommit(TArray<FAVTerrainCommitItem>&& Target)
{
	check(Phase == EPhase::Idle);
	// Grouping, signatures and the chunk diff run on a worker: the game thread only snapshots
	// the displayed cluster signatures (a few hundred entries).
	TMap<uint64, uint64> Signatures;
	Signatures.Reserve(Displayed.Num());
	for (const auto& It : Displayed)
	{
		Signatures.Add(It.Key, It.Value.Signature);
	}
	const bool bFillGpu = Settings.Renderer == EAVTerrainRenderer::Proxy && UAVTerrainMeshComponent::IsPrebuildEnabled();
	if (!MergeThreads)
	{
		MergeThreads = GetMergeThreads(Settings.MergeTasks);
	}
	FMergeThreads* Threads = Settings.MergeTasks > 0 ? MergeThreads.Get() : nullptr;
	PlanTask = UE::Tasks::Launch(UE_SOURCE_LOCATION,
		[Target = MoveTemp(Target), Signatures = MoveTemp(Signatures), Shown = DisplayedChunks, Levels = Settings.ClusterLevels, Root = Settings.RootLod, bFillGpu, MergeTasks = Settings.MergeTasks, Threads]() mutable
		{
			return MakePlan(MoveTemp(Target), Signatures, Shown, Levels, Root, bFillGpu, MergeTasks, Threads);
		},
		UE::Tasks::ETaskPriority::BackgroundHigh);
	bHasPlanTask = true;
	Phase = EPhase::Planning;
}

bool FAVTerrainLayer::Tick(double Deadline, TFunctionRef<FVector(const AV::DVec3&)> ToEngine, FAVTerrainChunkDiff& OutDiff)
{
	if (!Leaving.IsEmpty() && GFrameCounter >= LeavingUntil)
	{
		HideLeaving();
	}
	if (HideAllAt != 0 && GFrameCounter >= HideAllAt)
	{
		HideAllAt = 0;
		for (auto& It : Displayed)
		{
			for (UPrimitiveComponent* C : It.Value.Components)
			{
				C->SetVisibility(false);
			}
		}
	}
	HandOverCollision(false);
	DrainRetired(Deadline, FMath::Max(8, DrainPerFrame));
	if (Phase == EPhase::Idle)
	{
		return false;
	}
	if (Phase == EPhase::Planning)
	{
		if (!PlanTask.IsCompleted())
		{
			return false;
		}
		TSharedPtr<FPlan> Plan = PlanTask.GetResult();
		PlanTask = {};
		bHasPlanTask = false;
		Staged = MoveTemp(Plan->Staged);
		Merges = MoveTemp(Plan->Merges);
		TargetClusters = MoveTemp(Plan->TargetClusters);
		TargetChunks = MoveTemp(Plan->TargetChunks);
		PendingDiff = MoveTemp(Plan->Diff);
		StatKeptClusters = Plan->Kept;
		StatMergedClusters = Plan->Merged;
		Phase = EPhase::Merging;
	}
	if (Phase == EPhase::Merging)
	{
		if (!Merges->IsDone())
		{
			return false;
		}
		for (int32 I = 0; I < Staged.Num(); ++I)
		{
			Staged[I].Cluster.Batches = MoveTemp(Merges->Results[I]);
		}
		Merges.Reset();
		StatStagedBytes = 0;
		StatStagedFrames = 0;
		for (const FStaged& S : Staged)
		{
			for (const TSharedPtr<const FAVTerrainBatch>& B : S.Cluster.Batches)
			{
				StatStagedBytes += B->GetGpuBytes();
			}
		}
		UploadBudget = FMath::Max3(int64(1), Settings.UploadBytesPerFrame, StatStagedBytes / FMath::Max(1, Settings.UploadMaxFrames));
		Phase = EPhase::Uploading;
	}
	if (Phase == EPhase::Uploading)
	{
		if (!Owner.IsValid())
		{
			AbortCommit();
			return false;
		}
		// At least one batch per frame so the commit always advances.
		int32 Uploaded = 0;
		int64 UploadedBytes = 0;
		++StatStagedFrames;
		for (FStaged& S : Staged)
		{
			while (S.NextUpload < S.Cluster.Batches.Num())
			{
				const int64 Bytes = S.Cluster.Batches[S.NextUpload]->GetGpuBytes();
				if (Uploaded > 0 && (UploadedBytes + Bytes > UploadBudget || FPlatformTime::Seconds() >= Deadline))
				{
					return false;
				}
				UploadedBytes += Bytes;
				UPrimitiveComponent* C = Acquire();
				Upload(C, S.Cluster.Batches[S.NextUpload], ToEngine);
				S.Cluster.Components.Add(C);
				++S.NextUpload;
				++Uploaded;
			}
		}
		Phase = EPhase::WaitingCollision;
		CollisionDeadline = FPlatformTime::Seconds() + Settings.CollisionWaitSeconds;
		NearDeadline = 0.0;
		bNearReady = false;
	}
	if (Phase == EPhase::WaitingCollision)
	{
		bool bPending = false;
		for (const FStaged& S : Staged)
		{
			for (UPrimitiveComponent* C : S.Cluster.Components)
			{
				bPending |= IsCollisionPending(C);
			}
		}
		if (bPending)
		{
			if (FPlatformTime::Seconds() < CollisionDeadline)
			{
				return false;
			}
			++StatCollisionTimeouts;
		}
		if (bNearWaits && !bNearReady)
		{
			const double Now = FPlatformTime::Seconds();
			if (NearDeadline == 0.0)
			{
				NearDeadline = Now + NearWaitSeconds;
			}
			if (Now < NearDeadline)
			{
				return false;
			}
		}
	}
	Swap(OutDiff);
	return true;
}

void FAVTerrainLayer::Swap(FAVTerrainChunkDiff& OutDiff)
{
	OutDiff = MoveTemp(PendingDiff);
	PendingDiff = {};
	HandOverCollision(true); // of the swap before, if it came this soon
	HideLeaving();
	StatLeftRetired = Retired.Num();
	DrainRetired(0.0, Retired.Num() - MaxRetired); // swaps in quick succession must not pile up their memory

	// Clusters that left the set or are replaced go. They stay visible for a few more frames, so that a new one that
	// misses its first frame, for whatever reason, leaves no hole with the sea in it. Clearing them (render state, collision,
	// tens of MB of arrays) took most of a 10 ms swap frame: DrainRetired does it afterwards.
	//
	// Switching collision costs the physics scene 0.1 to 0.3 ms per piece: 60 ms in the swap frame after some minutes of
	// walking (Kanpeki). So the new ground becomes solid over the next frames, nearest first, and the old ground stays
	// solid until all of it is: there is always something to stand on. Only where nothing at all was solid (an arrival)
	// everything becomes solid now, because whatever is placed there next looks for it. With solid terrain about but none
	// of it near (a craft 50 m up or more), only what is within reach does: all of it at once took 22 to 57 ms (Kanpeki).
	TSet<uint64> Replaced;
	for (const FStaged& S : Staged)
	{
		Replaced.Add(S.Id);
	}
	bool bGroundNear = false, bAnyGround = false;
	for (const auto& It : Displayed)
	{
		for (int32 I = 0; I < It.Value.Batches.Num() && !bGroundNear; ++I)
		{
			const bool bSolid = WantsCollision(It.Value.Batches[I]->Lod);
			bAnyGround |= bSolid;
			bGroundNear = bSolid && DistanceToFocus(*It.Value.Batches[I]) < 50.0;
		}
	}
	for (auto It = Displayed.CreateIterator(); It; ++It)
	{
		if (!TargetClusters.Contains(It.Key()) || Replaced.Contains(It.Key()))
		{
			for (int32 I = 0; I < It.Value().Components.Num(); ++I)
			{
				UPrimitiveComponent* C = It.Value().Components[I];
				if (WantsCollision(It.Value().Batches[I]->Lod))
				{
					CollisionOff.Add({DistanceToFocus(*It.Value().Batches[I]), C});
				}
				else
				{
					C->SetCollisionEnabled(ECollisionEnabled::NoCollision);
				}
				if (UAVTerrainMeshComponent* T = Cast<UAVTerrainMeshComponent>(C))
				{
					T->SetReplaced();
				}
			}
			Leaving.Add(MoveTemp(It.Value()));
			It.RemoveCurrent();
		}
	}
	const uint64 Overlap = bVisible ? UAVTerrainMeshComponent::GetOverlapFrames() : 0;
	LeavingUntil = GFrameCounter + Overlap;
	UE_LOG(LogAetherVoxel, Verbose, TEXT("AVVoxel %s: frame %llu shows %d new clusters, frame %llu hides %d old ones."),
		Name, (unsigned long long)GFrameCounter, Staged.Num(), (unsigned long long)LeavingUntil, Leaving.Num());
	if (Overlap == 0)
	{
		HideLeaving();
	}
	// Show the staged ones.
	for (FStaged& S : Staged)
	{
		for (int32 I = 0; I < S.Cluster.Components.Num(); ++I)
		{
			UPrimitiveComponent* C = S.Cluster.Components[I];
			C->SetVisibility(bVisible);
			if (WantsCollision(S.Cluster.Batches[I]->Lod))
			{
				CollisionOn.Add({DistanceToFocus(*S.Cluster.Batches[I]), C});
			}
		}
		Displayed.Add(S.Id, MoveTemp(S.Cluster));
	}
	Staged.Reset();
	auto FarFirst = [](const FHandOver& A, const FHandOver& B) { return A.Distance > B.Distance; };
	CollisionOn.Sort(FarFirst);
	CollisionOff.Sort(FarFirst);
	constexpr double Reach = 150.0; // m: half a second at the fastest a saucer may fly this low
	HandOverCollision(!bAnyGround || Settings.CollisionSwapSeconds <= 0.0, bGroundNear ? 0.0 : Reach);
	if (TargetChunks.IsValid())
	{
		DisplayedChunks = MoveTemp(TargetChunks);
	}
	else
	{
		DisplayedChunks = MakeShared<FChunkMap>();
	}
	TargetChunks.Reset();
	TargetClusters.Reset();
	Phase = EPhase::Idle;
	++StatCommits;

	DisplayedBatchCount = 0;
	DisplayedTriangles = 0;
	DisplayedGpuBytes = 0;
	for (const auto& It : Displayed)
	{
		for (const TSharedPtr<const FAVTerrainBatch>& B : It.Value.Batches)
		{
			++DisplayedBatchCount;
			DisplayedTriangles += B->Indices.Num() / 3;
			DisplayedGpuBytes += B->GetGpuBytes();
		}
	}
}

double FAVTerrainLayer::DistanceToFocus(const FAVTerrainBatch& B) const
{
	double Nearest = TraceAround.IsEmpty() ? 0.0 : TNumericLimits<double>::Max();
	for (const AV::DVec3& P : TraceAround)
	{
		const AV::DVec3 D = B.Origin - P;
		const FVector Outside(
			FMath::Max(0.0, FMath::Abs(D.X) - double(B.HalfExtent.X) * AV::UUToMetres),
			FMath::Max(0.0, FMath::Abs(D.Y) - double(B.HalfExtent.Y) * AV::UUToMetres),
			FMath::Max(0.0, FMath::Abs(D.Z) - double(B.HalfExtent.Z) * AV::UUToMetres));
		Nearest = FMath::Min(Nearest, Outside.Size());
	}
	return Nearest;
}

void FAVTerrainLayer::HandOverCollision(bool bAll, double NowWithin)
{
	constexpr int32 MinPerFrame = 2;
	const double Until = FPlatformTime::Seconds() + Settings.CollisionSwapSeconds;
	for (int32 Done = 0; !CollisionOn.IsEmpty() || !CollisionOff.IsEmpty(); ++Done)
	{
		const bool bNow = bAll || (!CollisionOn.IsEmpty() && CollisionOn.Last().Distance < NowWithin); // sorted far first
		if (!bNow && Done >= MinPerFrame && FPlatformTime::Seconds() >= Until)
		{
			return;
		}
		const bool bOn = !CollisionOn.IsEmpty();
		UPrimitiveComponent* C = (bOn ? CollisionOn : CollisionOff).Pop(EAllowShrinking::No).Component;
		if (IsValid(C))
		{
			C->SetCollisionEnabled(bOn ? ECollisionEnabled::QueryAndPhysics : ECollisionEnabled::NoCollision);
		}
	}
}

void FAVTerrainLayer::HideLeaving()
{
	for (FCluster& L : Leaving)
	{
		for (UPrimitiveComponent* C : L.Components)
		{
			C->SetVisibility(false);
		}
		Retired.Add(MoveTemp(L));
	}
	Leaving.Reset();
	DrainPerFrame = FMath::DivideAndRoundUp(Retired.Num(), 40);
}

void FAVTerrainLayer::DrainRetired(double Deadline, int32 AtLeast)
{
	if (Retired.IsEmpty() || AtLeast <= 0 || !CollisionOn.IsEmpty() || !CollisionOff.IsEmpty())
	{
		return; // replaced ground may still be what the player stands on
	}
	TArray<TSharedPtr<const FAVTerrainBatch>> Garbage;
	for (int32 Done = 0; !Retired.IsEmpty() && (Done < AtLeast || (Done < 64 && FPlatformTime::Seconds() < Deadline)); ++Done)
	{
		FCluster R = Retired.Pop(EAllowShrinking::No);
		for (UPrimitiveComponent* C : R.Components)
		{
			Release(C);
		}
		Garbage.Append(MoveTemp(R.Batches));
	}
	// The last references go on a worker: freeing arrays of this size returns pages to the OS.
	UE::Tasks::Launch(UE_SOURCE_LOCATION, [Garbage = MoveTemp(Garbage)]() mutable { Garbage.Empty(); }, UE::Tasks::ETaskPriority::BackgroundNormal);
}

void FAVTerrainLayer::AbortCommit()
{
	if (bHasPlanTask)
	{
		// Rare (body change, renderer change): wait for the plan so its merges can be drained.
		PlanTask.Wait();
		if (TSharedPtr<FPlan> Plan = PlanTask.GetResult())
		{
			Plan->Merges->Cancel();
		}
		PlanTask = {};
		bHasPlanTask = false;
	}
	if (Merges)
	{
		Merges->Cancel();
		Merges.Reset();
	}
	for (FStaged& S : Staged)
	{
		for (UPrimitiveComponent* C : S.Cluster.Components)
		{
			Release(C);
		}
	}
	Staged.Reset();
	TargetChunks.Reset();
	TargetClusters.Reset();
	PendingDiff = {};
	Phase = EPhase::Idle;
}

void FAVTerrainLayer::SetVisible(bool bInVisible)
{
	if (bVisible == bInVisible)
	{
		return;
	}
	bVisible = bInVisible;
	HideAllAt = 0;
	if (!bVisible)
	{
		HideLeaving();
		if (const uint64 Overlap = UAVTerrainMeshComponent::GetOverlapFrames(); Overlap > 0 && !Displayed.IsEmpty())
		{
			HideAllAt = GFrameCounter + Overlap; // what takes over from this layer appears in this very frame
			return;
		}
	}
	for (auto& It : Displayed)
	{
		for (UPrimitiveComponent* C : It.Value.Components)
		{
			C->SetVisibility(bVisible);
		}
	}
}

void FAVTerrainLayer::ForEachDisplayed(TFunctionRef<void(UPrimitiveComponent*, const TSharedPtr<const FAVTerrainBatch>&)> Visit) const
{
	for (const auto& It : Displayed)
	{
		for (int32 I = 0; I < It.Value.Components.Num(); ++I)
		{
			Visit(It.Value.Components[I], It.Value.Batches[I]);
		}
	}
}

void FAVTerrainLayer::ForEachNext(TFunctionRef<void(UPrimitiveComponent*, const TSharedPtr<const FAVTerrainBatch>&)> Visit) const
{
	TSet<uint64> Replaced;
	for (const FStaged& S : Staged)
	{
		Replaced.Add(S.Id);
		for (int32 I = 0; I < S.Cluster.Components.Num(); ++I)
		{
			Visit(S.Cluster.Components[I], S.Cluster.Batches[I]);
		}
	}
	for (const auto& It : Displayed)
	{
		if (TargetClusters.Contains(It.Key) && !Replaced.Contains(It.Key))
		{
			for (int32 I = 0; I < It.Value.Components.Num(); ++I)
			{
				Visit(It.Value.Components[I], It.Value.Batches[I]);
			}
		}
	}
}

void FAVTerrainLayer::ReleaseAll(TArray<uint64>* OutRemoved)
{
	AbortCommit();
	CollisionOn.Reset(); // Release switches it off
	CollisionOff.Reset();
	HideLeaving();
	HideAllAt = 0;
	DrainRetired(0.0, Retired.Num());
	if (OutRemoved)
	{
		for (const auto& It : *DisplayedChunks)
		{
			if (It.Value.bNonEmpty)
			{
				OutRemoved->Add(It.Key);
			}
		}
	}
	for (auto& It : Displayed)
	{
		for (UPrimitiveComponent* C : It.Value.Components)
		{
			Release(C);
		}
	}
	Displayed.Reset();
	DisplayedChunks = MakeShared<FChunkMap>();
	DisplayedBatchCount = 0;
	DisplayedTriangles = 0;
	DisplayedGpuBytes = 0;
}

// --- Components -----------------------------------------------------------------------------------------

UPrimitiveComponent* FAVTerrainLayer::Acquire()
{
	UPrimitiveComponent* C = Pool.Take();
	if (!C)
	{
		AActor* A = Owner.Get();
		if (Settings.Renderer == EAVTerrainRenderer::Proxy)
		{
			C = NewObject<UAVTerrainMeshComponent>(A);
		}
		else
		{
			UProceduralMeshComponent* P = NewObject<UProceduralMeshComponent>(A);
			P->bUseAsyncCooking = true;
			C = P;
		}
		C->SetMobility(EComponentMobility::Movable);
		C->SetupAttachment(A->GetRootComponent());
		C->SetVisibleInRayTracing(false);
		C->SetVisibility(false);
		C->RegisterComponent();
	}
	C->SetVisibility(false); // hidden primitives are not in the scene (nor the ray tracing scene)
	C->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	return C;
}

void FAVTerrainLayer::Release(UPrimitiveComponent* C)
{
	if (!C)
	{
		return;
	}
	C->SetVisibility(false);
	C->SetVisibleInRayTracing(false);
	C->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	const bool bProxyComponent = C->IsA<UAVTerrainMeshComponent>();
	if (bProxyComponent != (Settings.Renderer == EAVTerrainRenderer::Proxy))
	{
		C->DestroyComponent(); // made for the renderer the layer used before a Configure
		return;
	}
	if (UAVTerrainMeshComponent* T = Cast<UAVTerrainMeshComponent>(C))
	{
		T->ClearBatch();
	}
	else if (UProceduralMeshComponent* P = Cast<UProceduralMeshComponent>(C))
	{
		P->ClearAllMeshSections();
	}
	Pool.Add(C);
}

bool FAVTerrainLayer::IsCollisionPending(UPrimitiveComponent* C) const
{
	const UAVTerrainMeshComponent* T = Cast<UAVTerrainMeshComponent>(C);
	return T && T->IsCollisionPending();
}

bool FAVTerrainLayer::IsTraced(const FAVTerrainBatch& B) const
{
	// From LOD 4 (8 m voxels) on, terrain is refined long before the player gets near it, so a far batch
	// left out here is replaced by finer ones, with geometry, before any ray could reach it.
	if (!Settings.bRayTracing || TraceRange <= 0.0 || TraceAround.IsEmpty() || B.Lod < 4)
	{
		return Settings.bRayTracing;
	}
	const double Reach = TraceRange + double(B.HalfExtent.Size()) * AV::UUToMetres;
	for (const AV::DVec3& P : TraceAround)
	{
		if ((B.Origin - P).Length() < Reach)
		{
			return true;
		}
	}
	return false;
}

void FAVTerrainLayer::Upload(UPrimitiveComponent* C, const TSharedPtr<const FAVTerrainBatch>& Batch, TFunctionRef<FVector(const AV::DVec3&)> ToEngine)
{
	const FAVTerrainBatch& B = *Batch;
	C->SetWorldLocation(ToEngine(B.Origin));
	C->SetCastShadow(Settings.ShadowMaxLod < 0 || B.Lod <= Settings.ShadowMaxLod);
	// Set while hidden, so the proxy that SetVisibility(true) creates already has it.
	C->SetVisibleInRayTracing(IsTraced(B));
	if (Material)
	{
		C->SetMaterial(0, Material);
	}
	// Palette and texture-space origin for AVRender's terrain material (see AV.Voxel.Material).
	for (int32 K = 0; K < AVTerrain::PaletteSize; ++K)
	{
		C->SetCustomPrimitiveDataFloat(K, float(B.Palette[K]));
	}
	auto Wrap = [](double V) { const double P = AVTerrain::TextureWrapMetres; const double M = FMath::Fmod(V, P); return float(M < 0.0 ? M + P : M); };
	C->SetCustomPrimitiveDataFloat(8, Wrap(B.Origin.X));
	C->SetCustomPrimitiveDataFloat(9, Wrap(B.Origin.Y));
	C->SetCustomPrimitiveDataFloat(10, Wrap(B.Origin.Z));
	C->SetCustomPrimitiveDataFloat(11, float(B.Lod));

	const bool bCollision = WantsCollision(B.Lod);
	if (UAVTerrainMeshComponent* T = Cast<UAVTerrainMeshComponent>(C))
	{
		T->SetBatch(Batch, bCollision, Settings.bStaticDrawPath);
	}
	else if (UProceduralMeshComponent* P = Cast<UProceduralMeshComponent>(C))
	{
		// Fallback: ProcMesh copies everything on the game thread. Two unreferenced vertices make
		// its bounds symmetric around the origin (the material's Object Position).
		const int32 N = B.Positions.Num();
		TArray<FVector> V;
		TArray<FVector> Nrm;
		TArray<FVector2D> U0, U1;
		TArray<FColor> Col;
		V.Reserve(N + 2);
		Nrm.Reserve(N + 2);
		U0.Reserve(N + 2);
		U1.Reserve(N + 2);
		Col.Reserve(N + 2);
		for (int32 I = 0; I < N; ++I)
		{
			V.Add(FVector(B.Positions[I]));
			Nrm.Add(FVector(B.Normals[I]));
			U0.Add(FVector2D(B.UV0[I]));
			U1.Add(FVector2D(B.UV1[I]));
			Col.Add(B.Colors[I]);
		}
		for (const float S : {-1.0f, 1.0f})
		{
			V.Add(FVector(B.HalfExtent * S));
			Nrm.Add(FVector::UpVector);
			U0.Add(FVector2D::ZeroVector);
			U1.Add(FVector2D::ZeroVector);
			Col.Add(FColor::Black);
		}
		TArray<int32> Tri;
		Tri.SetNumUninitialized(B.Indices.Num());
		for (int32 I = 0; I < B.Indices.Num(); ++I)
		{
			Tri[I] = int32(B.Indices[I]);
		}
		static const TArray<FVector2D> NoUVs;
		static const TArray<FProcMeshTangent> NoTangents;
		P->CreateMeshSection(0, V, Tri, Nrm, U0, U1, NoUVs, NoUVs, Col, NoTangents, bCollision);
	}
	C->SetCollisionEnabled(ECollisionEnabled::NoCollision); // staged batches never collide
}
