// Copyright AetherVoxel. All rights reserved.

#include "AVNearGround.h"

#include "AVTerrainLayer.h"
#include "AVTerrainMeshComponent.h"
#include "AVCoreModule.h"
#include "GameFramework/Actor.h"
#include "HAL/IConsoleManager.h"
#include "Materials/MaterialInterface.h"
#include "Pure/AVGroundTessellation.h"

static TAutoConsoleVariable<bool> CVarNear(TEXT("AV.Ground.Near"), true,
	TEXT("Ground around the player as fine geometry: prints sink, berms rise, stones stand out. 0 = painted relief only."));
static TAutoConsoleVariable<float> CVarNearEdge(TEXT("AV.Ground.NearEdgeCm"), 4.0f,
	TEXT("Triangle edge length of the near ground at the player's feet (cm)."));
static TAutoConsoleVariable<float> CVarNearEdgeGrowth(TEXT("AV.Ground.NearEdgePerMetre"), 2.2f,
	TEXT("Edge length allowed per metre of distance (cm)."));
static TAutoConsoleVariable<float> CVarNearSmooth(TEXT("AV.Ground.NearSmooth"), 0.5f,
	TEXT("Rounds the coarse terrain's facets near the player (0 = flat facets, 0.75 = roundest)."));
static TAutoConsoleVariable<float> CVarNearStep(TEXT("AV.Ground.NearStep"), 1.0f,
	TEXT("The near ground is rebuilt after the player has moved this far (m)."));
static TAutoConsoleVariable<bool> CVarNearLog(TEXT("AV.Ground.NearLog"), false,
	TEXT("Log every time the near ground's patches are replaced (tests)."));
static TAutoConsoleVariable<FString> CVarNearMaterial(TEXT("AV.Ground.NearMaterial"), TEXT("/Game/AVRender/Materials/M_AVTerrainNear.M_AVTerrainNear"),
	TEXT("Material of the near ground (built by av_setup_environment.py). Missing = no near ground."));

namespace AVNearGroundPrivate
{
	namespace Tess = AV::Voxel::Tess;
	constexpr double DisplaceRadius = 8.0; // m
	constexpr double CutRadius = 10.0;     // m
	constexpr double MaxSpeed = 20.0;      // m/s: faster, and a patch would be behind before it is shown
	constexpr float BoundsMargin = 60.0f;  // cm the material may move a vertex

	bool Overlaps(const FAVTerrainBatch& B, const AV::DVec3& Centre)
	{
		const AV::DVec3 D = (Centre - B.Origin) * 100.0;
		const double R = CutRadius * 100.0;
		return FMath::Abs(D.X) <= B.HalfExtent.X + R && FMath::Abs(D.Y) <= B.HalfExtent.Y + R && FMath::Abs(D.Z) <= B.HalfExtent.Z + R;
	}

	/** Worker: the fine version of one batch around Centre. */
	void RefineBatch(const FAVTerrainBatch& In, const AV::DVec3& Centre, Tess::Params Params, TSharedPtr<const FAVTerrainBatch>& OutBatch,
		TSharedPtr<const TArray<uint32>>& OutRest)
	{
		const AV::DVec3 C = (Centre - In.Origin) * 100.0;
		Params.Centre[0] = float(C.X);
		Params.Centre[1] = float(C.Y);
		Params.Centre[2] = float(C.Z);
		auto Get = [&In](uint32 I)
		{
			Tess::Vertex V;
			const FColor Q = In.Colors[I];
			const float W[8] = {Q.R / 255.0f, Q.G / 255.0f, Q.B / 255.0f, Q.A / 255.0f, In.UV0[I].X, In.UV0[I].Y, In.UV1[I].X, In.UV1[I].Y};
			for (int32 K = 0; K < 3; ++K)
			{
				V.P[K] = In.Positions[I][K];
				V.N[K] = In.Normals[I][K];
			}
			FMemory::Memcpy(V.W, W, sizeof(W));
			return V;
		};
		const Tess::Result R = Tess::Refine(Params, size_t(In.Positions.Num()), In.Indices.GetData(), size_t(In.Indices.Num()), Get);
		if (R.Empty())
		{
			return;
		}
		TSharedPtr<FAVTerrainBatch> Out = MakeShared<FAVTerrainBatch>();
		Out->Origin = In.Origin;
		Out->Lod = In.Lod;
		FMemory::Memcpy(Out->Palette, In.Palette, sizeof(Out->Palette));
		Out->PaletteCount = In.PaletteCount;
		Out->NumChunks = In.NumChunks;
		Out->HalfExtent = In.HalfExtent + FVector3f(BoundsMargin);
		Out->bRayTracing = false;
		const int32 N = int32(R.Vertices.size());
		Out->Positions.SetNumUninitialized(N);
		Out->Normals.SetNumUninitialized(N);
		Out->Colors.SetNumUninitialized(N);
		Out->UV0.SetNumUninitialized(N);
		Out->UV1.SetNumUninitialized(N);
		auto Byte = [](float X) { return uint8(FMath::Clamp(FMath::RoundToInt(X * 255.0f), 0, 255)); };
		for (int32 I = 0; I < N; ++I)
		{
			const Tess::Vertex& V = R.Vertices[size_t(I)];
			Out->Positions[I] = FVector3f(V.P[0], V.P[1], V.P[2]);
			Out->Normals[I] = FVector3f(V.N[0], V.N[1], V.N[2]);
			Out->Colors[I] = FColor(Byte(V.W[0]), Byte(V.W[1]), Byte(V.W[2]), Byte(V.W[3]));
			Out->UV0[I] = FVector2f(V.W[4], V.W[5]);
			Out->UV1[I] = FVector2f(V.W[6], V.W[7]);
		}
		Out->Indices.Append(R.Indices.data(), int32(R.Indices.size()));
		if (UAVTerrainMeshComponent::IsPrebuildEnabled())
		{
			Out->FillGpu();
		}
		OutBatch = Out;
		TSharedPtr<TArray<uint32>> Rest = MakeShared<TArray<uint32>>();
		Rest->Append(R.Kept.data(), int32(R.Kept.size()));
		OutRest = Rest;
	}
}

bool FAVNearGround::FSource::IsDisplayed() const
{
	const UAVTerrainMeshComponent* C = Component.Get();
	return C && Batch.IsValid() && C->GetBatch() == Batch.Get() && C->IsVisible() && !C->IsReplaced();
}

FAVNearGround::~FAVNearGround()
{
	if (bJob)
	{
		Job.Wait(); // it only touches its own shared data; this keeps it inside the module's lifetime
	}
}

UMaterialInterface* FAVNearGround::GetMaterial()
{
	const double Now = FPlatformTime::Seconds();
	if (!Material && Now >= NextMaterialTry)
	{
		NextMaterialTry = Now + 1e9; // once: a missing asset does not appear while playing
		Material = LoadObject<UMaterialInterface>(nullptr, *CVarNearMaterial.GetValueOnGameThread(), nullptr, LOAD_NoWarn | LOAD_Quiet);
		if (!Material)
		{
			UE_LOG(LogAetherVoxel, Log, TEXT("AVVoxel: no near-ground material (run Tools/Editor/av_setup_environment.py); prints stay painted."));
		}
	}
	return Material;
}

void FAVNearGround::Tick(FAVTerrainLayer& Layer, AActor* Owner, const AV::DVec3& Feet, const AV::DVec3& Velocity, bool bWanted,
	TFunctionRef<FVector(const AV::DVec3&)> ToEngine)
{
	using namespace AVNearGroundPrivate;
	const FAVTerrainLayerSettings& Settings = Layer.GetSettings();
	bWanted = bWanted && Owner && CVarNear.GetValueOnGameThread() && Settings.Renderer == EAVTerrainRenderer::Proxy && !Settings.bStaticDrawPath &&
		Layer.IsVisible() && Velocity.Length() < MaxSpeed && GetMaterial() != nullptr;
	if (!Leaving.IsEmpty() || !Cuts.IsEmpty())
	{
		if (!bWanted || GFrameCounter >= LeavingUntil)
		{
			FinishLeaving();
		}
	}
	if (!bWanted)
	{
		Release(Staged, false);
		Release(Shown, true);
		Layer.SetNearWaits(false);
		bStagedNext = false;
		Triangles = 0;
		bStale = true;
		return; // a running job is picked up, and dropped as stale, when the ground is wanted again
	}

	// A commit is ready to swap. If it took the ground here away under its patch, that ground would be coarse for the
	// frames a new patch takes, every few seconds: so the patch for the next set is made first, and both show at once.
	const bool bNext = Layer.IsNextStaged();
	Layer.SetNearWaits(!Shown.IsEmpty());

	// Swapped before a patch was ready (it took too long): the new batch is drawn whole, so the old patch goes.
	for (int32 I = Shown.Num() - 1; I >= 0; --I)
	{
		if (!Shown[I].Part.Source.IsDisplayed())
		{
			TArray<FPatch> Gone;
			Gone.Add(MoveTemp(Shown[I]));
			Shown.RemoveAtSwap(I);
			Leave(MoveTemp(Gone));
			bStale = true;
		}
	}
	if (bNext && bStagedNext)
	{
		Layer.SetNearReady(); // uploaded last tick, and hidden until the swap
		return;
	}
	for (const FPatch& P : Staged)
	{
		if (!P.Part.Source.IsDisplayed())
		{
			Release(Staged, false);
			bStale = true;
			break;
		}
	}
	if (!Staged.IsEmpty())
	{
		Show(); // uploaded last tick, or waiting for the swap that came in this one
		bStale = bStale && !bStagedNext;
	}
	bStagedNext = false;

	if (bJob)
	{
		if (!Job.IsCompleted())
		{
			return;
		}
		bJob = false;
		TSharedPtr<FJobResult> Result = Job.GetResult();
		Job = {};
		bool bCurrent = Result.IsValid() && (JobCentre - Feet).Length() < DisplaceRadius * 0.5;
		if (bJobNext && bNext && Result.IsValid())
		{
			bStagedNext = true; // also when nothing of the next set is near
			if (!Result->Parts.IsEmpty())
			{
				Stage(MoveTemp(*Result), Owner, ToEngine);
			}
			return;
		}
		for (int32 I = 0; bCurrent && I < Result->Parts.Num(); ++I)
		{
			bCurrent = Result->Parts[I].Source.IsDisplayed();
		}
		if (bCurrent)
		{
			Stage(MoveTemp(*Result), Owner, ToEngine);
			return;
		}
		bStale = true;
	}

	const double Step = FMath::Clamp(double(CVarNearStep.GetValueOnGameThread()), 0.25, 3.0);
	const AV::DVec3 Current = Staged.IsEmpty() ? ShownCentre : StagedCentre;
	// Ahead of a moving player by the time a build takes to appear.
	AV::DVec3 Lead = Velocity * 0.15;
	if (Lead.Length() > 1.5)
	{
		Lead = Lead.Normalized() * 1.5;
	}
	const AV::DVec3 Centre = Feet + Lead;
	const bool bPrepare = bNext && !Shown.IsEmpty() && !Layer.IsNearReady();
	if (!bPrepare && !bStale && (Centre - Current).Length() < Step)
	{
		return;
	}

	TArray<FSource> Sources;
	const auto Collect = [&](UPrimitiveComponent* C, const TSharedPtr<const FAVTerrainBatch>& Batch)
	{
		if (UAVTerrainMeshComponent* T = Cast<UAVTerrainMeshComponent>(C); T && Batch.IsValid() && Batch->Lod == 0 && Overlaps(*Batch, Centre))
		{
			Sources.Add({T, Batch});
		}
	};
	if (bPrepare)
	{
		Layer.ForEachNext(Collect);
	}
	else
	{
		Layer.ForEachDisplayed(Collect);
	}
	bJobNext = bPrepare;
	JobCentre = Centre;
	bStale = false;
	if (Sources.IsEmpty() && Shown.IsEmpty())
	{
		ShownCentre = Centre; // in the air: look again after the next step
		return;
	}
	Tess::Params Params;
	Params.DisplaceRadius = float(DisplaceRadius * 100.0);
	Params.CutRadius = float(CutRadius * 100.0);
	Params.MinEdge = FMath::Clamp(CVarNearEdge.GetValueOnGameThread(), 2.0f, 50.0f);
	Params.EdgePerDistance = FMath::Clamp(CVarNearEdgeGrowth.GetValueOnGameThread(), 1.0f, 20.0f) * 0.01f;
	Params.Smooth = FMath::Clamp(CVarNearSmooth.GetValueOnGameThread(), 0.0f, 0.75f);
	bJob = true;
	Job = UE::Tasks::Launch(UE_SOURCE_LOCATION, [Sources = MoveTemp(Sources), Centre, Params]()
	{
		const double Start = FPlatformTime::Seconds();
		TSharedPtr<FJobResult> R = MakeShared<FJobResult>();
		for (const FSource& S : Sources)
		{
			FRefined Part;
			Part.Source = S;
			RefineBatch(*S.Batch, Centre, Params, Part.Batch, Part.Rest);
			if (Part.Batch.IsValid())
			{
				R->Parts.Add(MoveTemp(Part));
			}
		}
		R->Ms = (FPlatformTime::Seconds() - Start) * 1000.0;
		return R;
	}, UE::Tasks::ETaskPriority::BackgroundHigh);
}

void FAVNearGround::Stage(FJobResult&& Result, AActor* Owner, TFunctionRef<FVector(const AV::DVec3&)> ToEngine)
{
	using namespace AVNearGroundPrivate;
	Release(Staged, false);
	StagedCentre = JobCentre;
	JobMs = Result.Ms;
	for (FRefined& Part : Result.Parts)
	{
		const FAVTerrainBatch& B = *Part.Batch;
		UAVTerrainMeshComponent* C = Acquire(Owner);
		C->SetWorldLocation(ToEngine(B.Origin));
		C->SetMaterial(0, Material);
		for (int32 K = 0; K < AVTerrain::PaletteSize; ++K)
		{
			C->SetCustomPrimitiveDataFloat(K, float(B.Palette[K]));
		}
		auto Wrap = [](double V) { const double P = AVTerrain::TextureWrapMetres; const double M = FMath::Fmod(V, P); return float(M < 0.0 ? M + P : M); };
		C->SetCustomPrimitiveDataFloat(8, Wrap(B.Origin.X));
		C->SetCustomPrimitiveDataFloat(9, Wrap(B.Origin.Y));
		C->SetCustomPrimitiveDataFloat(10, Wrap(B.Origin.Z));
		C->SetCustomPrimitiveDataFloat(11, float(B.Lod));
		// Where the material may move vertices: centre (cm from the batch origin) and radius (m).
		const AV::DVec3 Local = (JobCentre - B.Origin) * 100.0;
		C->SetCustomPrimitiveDataFloat(12, float(Local.X));
		C->SetCustomPrimitiveDataFloat(13, float(Local.Y));
		C->SetCustomPrimitiveDataFloat(14, float(Local.Z));
		C->SetCustomPrimitiveDataFloat(15, float(DisplaceRadius));
		C->SetBatch(Part.Batch, false, false); // hidden: its buffers are filled this frame
		FPatch P;
		P.Component = C;
		P.Part = MoveTemp(Part);
		Staged.Add(MoveTemp(P));
	}
	if (Staged.IsEmpty())
	{
		Show(); // nothing near any more
	}
}

void FAVNearGround::Leave(TArray<FPatch>&& Patches)
{
	Leaving.Append(MoveTemp(Patches));
	Patches.Reset();
	LeavingUntil = GFrameCounter + UAVTerrainMeshComponent::GetOverlapFrames();
}

void FAVNearGround::FinishLeaving()
{
	for (const FCut& Cut : Cuts)
	{
		if (Cut.Source.IsDisplayed()) // replaced ground keeps its old hole: the new ground and patch are on screen
		{
			Cut.Source.Component->SetDrawnTriangles(Cut.Rest);
		}
	}
	Cuts.Reset();
	Release(Leaving, false);
}

void FAVNearGround::Show()
{
	if (LeavingUntil != GFrameCounter + UAVTerrainMeshComponent::GetOverlapFrames())
	{
		FinishLeaving(); // of the change before, if this one came that soon; not what the swap of this frame replaced
	}
	// A new patch may miss its first frame: until it surely draws, the old patch stays and nothing is taken out of the
	// ground below. Only ground that appears in this same frame has its hole from the start, over the old ground.
	for (const FPatch& Old : Shown)
	{
		const bool bAgain = Staged.ContainsByPredicate([&Old](const FPatch& P) { return P.Part.Source.Component == Old.Part.Source.Component; });
		if (!bAgain)
		{
			Cuts.Add(FCut{Old.Part.Source, nullptr});
		}
	}
	Triangles = 0;
	for (FPatch& P : Staged)
	{
		const bool bHadPatch = Shown.ContainsByPredicate([&P](const FPatch& Old) { return P.Part.Source.Component == Old.Part.Source.Component; });
		if (bStagedNext && !bHadPatch)
		{
			if (UAVTerrainMeshComponent* C = P.Part.Source.Component.Get())
			{
				C->SetDrawnTriangles(P.Part.Rest);
			}
		}
		else
		{
			Cuts.Add(FCut{P.Part.Source, P.Part.Rest});
		}
		P.Component->SetVisibility(true);
		Triangles += P.Part.Batch->Indices.Num() / 3;
	}
	Leave(MoveTemp(Shown));
	if (UAVTerrainMeshComponent::GetOverlapFrames() == 0)
	{
		FinishLeaving();
	}
	Shown = MoveTemp(Staged);
	Staged.Reset();
	ShownCentre = StagedCentre;
	if (CVarNearLog.GetValueOnGameThread())
	{
		UE_LOG(LogAetherVoxel, Log, TEXT("AVVoxel near ground: frame %llu shows %d patches, %.0fk triangles, built in %.1f ms."),
			(unsigned long long)GFrameCounter, Shown.Num(), Triangles / 1000.0, JobMs);
	}
}

UAVTerrainMeshComponent* FAVNearGround::Acquire(AActor* Owner)
{
	while (UAVTerrainMeshComponent* C = Pool.Take())
	{
		if (C->IsRegistered() && C->GetOwner() == Owner)
		{
			return C;
		}
	}
	UAVTerrainMeshComponent* C = NewObject<UAVTerrainMeshComponent>(Owner);
	C->SetMobility(EComponentMobility::Movable);
	C->SetupAttachment(Owner->GetRootComponent());
	C->SetVisibleInRayTracing(false);
	C->SetVisibility(false);
	C->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	// The material sinks new prints into the patch between rebuilds: a cached shadow would still show
	// the untouched ground above them. Only the few shadow pages around the player are redrawn.
	C->ShadowCacheInvalidationBehavior = EShadowCacheInvalidationBehavior::Always;
	C->RegisterComponent();
	return C;
}

void FAVNearGround::Release(TArray<FPatch>& Patches, bool bRestoreSources)
{
	for (FPatch& P : Patches)
	{
		if (bRestoreSources && P.Part.Source.IsDisplayed())
		{
			P.Part.Source.Component->SetDrawnTriangles(nullptr);
		}
		if (IsValid(P.Component))
		{
			P.Component->SetVisibility(false);
			P.Component->ClearBatch();
			Pool.Add(P.Component);
		}
	}
	Patches.Reset();
}

void FAVNearGround::Reset()
{
	FinishLeaving();
	Release(Staged, false);
	Release(Shown, true);
	bStagedNext = false;
	Triangles = 0;
	bStale = true;
}

void FAVNearGround::AddReferencedObjects(FReferenceCollector& Collector)
{
	for (TArray<FPatch>* Patches : {&Shown, &Staged, &Leaving})
	{
		for (FPatch& P : *Patches)
		{
			Collector.AddReferencedObject(P.Component);
		}
	}
	Pool.AddReferencedObjects(Collector);
	Collector.AddReferencedObject(Material);
}
