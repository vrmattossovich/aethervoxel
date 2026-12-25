// Copyright AetherVoxel. All rights reserved.

#include "AVTerrainMeshComponent.h"

#include "Engine/CollisionProfile.h"
#include "Engine/World.h"
#include "Materials/Material.h"
#include "Materials/MaterialInterface.h"
#include "MaterialDomain.h"
#include "Misc/EngineVersionComparison.h"
#include "PhysicsEngine/BodySetup.h"
#include "PrimitiveSceneProxy.h"
#include "PrimitiveViewRelevance.h"
#include "HAL/IConsoleManager.h"
#include "Misc/ScopeLock.h"
#include "SceneInterface.h"

#include <atomic>

#if AV_VOXEL_WITH_PROXY
#include "DynamicMeshBuilder.h"
#include "LocalVertexFactory.h"
#include "MeshBatch.h"
#include "RHI.h"
#include "RenderResource.h"
#include "RenderingThread.h"
#include "SceneManagement.h"
#include "StaticMeshResources.h"
#if RHI_RAYTRACING && AV_VOXEL_PROXY_RAYTRACING
#include "RayTracingGeometry.h"
#include "RayTracingInstance.h"
#endif
#endif

static TAutoConsoleVariable<bool> CVarPrebuildGpu(TEXT("AV.Voxel.PrebuildGpu"), true,
	TEXT("Build a staged terrain batch's GPU buffers (and BLAS) while it is still hidden, spread over the staging frames, ")
	TEXT("so the frame that shows a whole new target only adds primitives. 0 = build them when the proxy is created (old)."));

static TAutoConsoleVariable<bool> CVarCompactRayTracing(TEXT("AV.Voxel.CompactRayTracing"), true,
	TEXT("Build terrain ray tracing structures for tracing speed, which lets the engine compact them. 0 = fast builds, never ")
	TEXT("compacted (old). Applies to terrain built from now on."), ECVF_RenderThreadSafe);

static TAutoConsoleVariable<int32> CVarSwapOverlap(TEXT("AV.Voxel.SwapOverlapFrames"), 3,
	TEXT("Frames replaced ground stays visible together with its replacement, in case that misses its first frame. 0 = both in one frame (old)."));

/** Terrain that a frame asked for and could not draw or trace: what the eye sees as a flicker. */
static std::atomic<uint32> GTerrainNotDrawn{0};
static std::atomic<uint32> GTerrainNotTraced{0};

void UAVTerrainMeshComponent::TakeFlicker(uint32& OutNotDrawn, uint32& OutNotTraced)
{
	OutNotDrawn = GTerrainNotDrawn.exchange(0, std::memory_order_relaxed);
	OutNotTraced = GTerrainNotTraced.exchange(0, std::memory_order_relaxed);
}

#if AV_VOXEL_WITH_PROXY

class FAVTerrainSceneProxy;

#if RHI_RAYTRACING && AV_VOXEL_PROXY_RAYTRACING && !UE_VERSION_OLDER_THAN(5, 5, 0)
/**
 * Evicted terrain BLASes, made resident again on the render thread.
 *
 * In UE 5.8 GetDynamicRayTracingInstances runs on parallel render workers, where the immediate
 * command list must not be touched (Kanpeki, PR 29: assert IsInRenderingThread in
 * RHICommandList.h from FAVTerrainSceneProxy::BuildRayTracingInstance). The worker only records
 * the proxy here and enqueues one render command per batch of requests. A proxy is deleted on
 * the render thread and takes itself out of the set first, under the same lock, so the command
 * never touches a deleted proxy, whatever order it runs in relative to the scene's removals.
 */
namespace AVTerrainResidency
{
	FCriticalSection Lock;
	TSet<FAVTerrainSceneProxy*> Requests;
	bool bCommandQueued = false; // guarded by Lock

	void Request(FAVTerrainSceneProxy* Proxy);
	void Forget(FAVTerrainSceneProxy* Proxy)
	{
		FScopeLock L(&Lock);
		Requests.Remove(Proxy);
	}
}
#endif

/**
 * The GPU side of one terrain batch, owned by its proxy. Kept apart so that a proxy deleted off
 * the render thread (Kanpeki: FAVTerrainSceneProxy's destructor on a background worker, access
 * violation) never releases RHI resources there: its destructor hands this to a render command,
 * which releases and deletes it in queue order, after every command that might still use it.
 */
struct FAVTerrainGpu
{
	FStaticMeshVertexBuffers VertexBuffers;
	FDynamicMeshIndexBuffer32 IndexBuffer;
	FDynamicMeshIndexBuffer32 DrawnIndexBuffer; // SetDrawnTriangles; only while bDrawnOnly
	FLocalVertexFactory VertexFactory;
#if RHI_RAYTRACING && AV_VOXEL_PROXY_RAYTRACING
	FRayTracingGeometry RayTracingGeometry;
#endif

	explicit FAVTerrainGpu(ERHIFeatureLevel::Type FeatureLevel) : VertexFactory(FeatureLevel, "FAVTerrainSceneProxy") {}

	/** Render thread only. */
	void Release()
	{
		VertexBuffers.PositionVertexBuffer.ReleaseResource();
		VertexBuffers.StaticMeshVertexBuffer.ReleaseResource();
		VertexBuffers.ColorVertexBuffer.ReleaseResource();
		IndexBuffer.ReleaseResource();
		DrawnIndexBuffer.ReleaseResource();
		VertexFactory.ReleaseResource();
#if RHI_RAYTRACING && AV_VOXEL_PROXY_RAYTRACING
		RayTracingGeometry.ReleaseResource();
#endif
	}

	/** Render thread only, between frames: draw these triangles only (null: all). */
	void SetDrawn(FRHICommandListBase& RHICmdList, const TArray<uint32>* Indices)
	{
		DrawnIndexBuffer.ReleaseResource(); // the RHI buffer itself lives until the GPU is done with it
		DrawnIndexBuffer.Indices.Reset();
		bDrawnOnly = Indices != nullptr;
		if (Indices && !Indices->IsEmpty())
		{
			DrawnIndexBuffer.Indices = *Indices;
			DrawnIndexBuffer.InitResource(RHICmdList);
		}
	}

	/** Any thread, before Init: pack the vertex and index data. Touches no RHI object. */
	void Fill(const FAVTerrainBatch& B)
	{
		const int32 NumVertices = B.Positions.Num();
		if (NumVertices == 0 || B.Indices.IsEmpty())
		{
			return;
		}
		FPositionVertexBuffer& Positions = VertexBuffers.PositionVertexBuffer;
		FStaticMeshVertexBuffer& Tangents = VertexBuffers.StaticMeshVertexBuffer;
		FColorVertexBuffer& Colors = VertexBuffers.ColorVertexBuffer;
		// Not kept after the upload: the batch (shared with the mesh cache) is the CPU copy.
		Positions.Init(uint32(NumVertices), false);
		Tangents.Init(uint32(NumVertices), 2, false);
		Colors.Init(uint32(NumVertices), false);
		for (int32 I = 0; I < NumVertices; ++I)
		{
			Positions.VertexPosition(I) = B.Positions[I];
			const FVector3f N = B.Normals[I];
			// The terrain material builds its own (triplanar) tangent frame; any orthonormal
			// frame around the normal will do.
			FVector3f T = FMath::Abs(N.Z) < 0.9f ? FVector3f::CrossProduct(FVector3f::UnitZ(), N) : FVector3f::CrossProduct(FVector3f::UnitX(), N);
			T.Normalize();
			Tangents.SetVertexTangents(I, T, FVector3f::CrossProduct(N, T), N);
			Tangents.SetVertexUV(I, 0, B.UV0[I]);
			Tangents.SetVertexUV(I, 1, B.UV1[I]);
			Colors.VertexColor(I) = B.Colors[I];
		}
		IndexBuffer.Indices = B.Indices;
		bFilled = true;
	}

	/** Render thread only: create the GPU buffers (and the BLAS) from the batch. */
	void Init(FRHICommandListBase& RHICmdList, const FAVTerrainBatch& B, bool bTraced)
	{
		const int32 NumVertices = B.Positions.Num();
		const int32 NumIndices = B.Indices.Num();
		if (NumVertices == 0 || NumIndices == 0)
		{
			return;
		}
		if (!bFilled)
		{
			Fill(B);
		}
		FPositionVertexBuffer& Positions = VertexBuffers.PositionVertexBuffer;
		FStaticMeshVertexBuffer& Tangents = VertexBuffers.StaticMeshVertexBuffer;
		FColorVertexBuffer& Colors = VertexBuffers.ColorVertexBuffer;
		Positions.InitResource(RHICmdList);
		Tangents.InitResource(RHICmdList);
		Colors.InitResource(RHICmdList);

		FLocalVertexFactory::FDataType Data;
		Positions.BindPositionVertexBuffer(&VertexFactory, Data);
		Tangents.BindTangentVertexBuffer(&VertexFactory, Data);
		Tangents.BindPackedTexCoordVertexBuffer(&VertexFactory, Data);
		Tangents.BindLightMapVertexBuffer(&VertexFactory, Data, 0);
		Colors.BindColorVertexBuffer(&VertexFactory, Data);
		VertexFactory.SetData(RHICmdList, Data);
		VertexFactory.InitResource(RHICmdList);

		IndexBuffer.InitResource(RHICmdList);
		IndexBuffer.Indices.Empty(); // uploaded; the batch still has them

#if RHI_RAYTRACING && AV_VOXEL_PROXY_RAYTRACING
		if (IsRayTracingEnabled() && bTraced && B.bRayTracing)
		{
			FRayTracingGeometryInitializer Initializer;
			Initializer.DebugName = FName(TEXT("AVTerrainBatch"));
			Initializer.IndexBuffer = IndexBuffer.IndexBufferRHI;
			Initializer.TotalPrimitiveCount = uint32(NumIndices / 3);
			Initializer.GeometryType = RTGT_Triangles;
			// Only structures built for fast tracing are compacted, to about half their size, and rays
			// cross them faster. The builds are slower on the GPU, but staging spreads them over frames.
			Initializer.bFastBuild = !CVarCompactRayTracing.GetValueOnAnyThread();
			Initializer.bAllowUpdate = false;
			FRayTracingGeometrySegment Segment;
			Segment.VertexBuffer = Positions.VertexBufferRHI;
			Segment.NumPrimitives = Initializer.TotalPrimitiveCount;
			Segment.MaxVertices = uint32(NumVertices);
			Initializer.Segments.Add(Segment);
			RayTracingGeometry.SetInitializer(Initializer);
			RayTracingGeometry.InitResource(RHICmdList);
			bRayTracingReady = true;
		}
#endif
		bReady = true;
	}

	bool bFilled = false;          // before Init: whoever fills it; then render thread
	bool bReady = false;           // render thread
	bool bDrawnOnly = false;       // render thread
	bool bRayTracingReady = false; // render thread
};

/**
 * Scene proxy for one terrain batch. Dynamic relevance by default (the path
 * ProceduralMeshComponent uses); AV.Voxel.StaticDrawPath 1 switches to static relevance, which
 * caches mesh draw commands (less render-thread work per draw) — measure both on Kanpeki.
 */
class FAVTerrainSceneProxy final : public FPrimitiveSceneProxy
{
public:
	/** InPrebuilt: GPU buffers the component already built for this batch while it was hidden (owned from here). */
	FAVTerrainSceneProxy(UAVTerrainMeshComponent* Component, TSharedPtr<const FAVTerrainBatch> InBatch, bool bInStaticPath, FAVTerrainGpu* InPrebuilt)
		: FPrimitiveSceneProxy(Component)
		, Gpu(InPrebuilt ? InPrebuilt : new FAVTerrainGpu(GetScene().GetFeatureLevel()))
		, VertexBuffers(Gpu->VertexBuffers)
		, IndexBuffer(Gpu->IndexBuffer)
		, VertexFactory(Gpu->VertexFactory)
#if UE_VERSION_OLDER_THAN(5, 7, 0)
		, MaterialRelevance(Component->GetMaterialRelevance(GetScene().GetFeatureLevel()))
#else
		, MaterialRelevance(Component->GetMaterialRelevance(GetFeatureLevelShaderPlatform_Checked(GetScene().GetFeatureLevel())))
#endif
		, bStaticPath(bInStaticPath)
#if RHI_RAYTRACING && AV_VOXEL_PROXY_RAYTRACING
		, RayTracingGeometry(Gpu->RayTracingGeometry)
#endif
	{
		Material = Component->GetMaterial(0);
		if (!Material)
		{
			Material = UMaterial::GetDefaultMaterial(MD_Surface);
		}
		NumVertices = InBatch.IsValid() ? InBatch->Positions.Num() : 0;
		NumIndices = InBatch.IsValid() ? InBatch->Indices.Num() : 0;
		bHasDeformableMesh = false; // static geometry: virtual shadow map pages stay cached
		EnableGPUSceneSupportFlags();

		if (InPrebuilt)
		{
			// Built by an earlier render command (queued when the batch was staged); this one
			// runs after it and before the command that adds the primitive to the scene.
			ENQUEUE_RENDER_COMMAND(AVTerrainProxyAdopt)(
				[this](FRHICommandListImmediate&)
				{
					AdoptGpuState();
				});
		}
		else if (NumVertices > 0 && NumIndices > 0)
		{
			// The copy into GPU buffers happens on the render thread; this command runs before the
			// command that adds the primitive to the scene, so the buffers are ready when it draws.
			ENQUEUE_RENDER_COMMAND(AVTerrainProxyInit)(
				[this, Data = MoveTemp(InBatch), bTraced = IsVisibleInRayTracing()](FRHICommandListImmediate& RHICmdList)
				{
					Gpu->Init(RHICmdList, *Data, bTraced);
					AdoptGpuState();
				});
		}
	}

	virtual ~FAVTerrainSceneProxy() override
	{
#if RHI_RAYTRACING && AV_VOXEL_PROXY_RAYTRACING && !UE_VERSION_OLDER_THAN(5, 5, 0)
		AVTerrainResidency::Forget(this);
#endif
		if (IsInRenderingThread())
		{
			Gpu->Release();
			delete Gpu;
		}
		else
		{
			// Deleted on a worker (UE 5.8 can do that): release on the render thread, in order.
			ENQUEUE_RENDER_COMMAND(AVTerrainProxyRelease)(
				[G = Gpu](FRHICommandListImmediate&)
				{
					G->Release();
					delete G;
				});
		}
		Gpu = nullptr;
	}

	/** Game thread: see UAVTerrainMeshComponent::SetDrawnTriangles. */
	void SetDrawnTriangles_GameThread(TSharedPtr<const TArray<uint32>> Indices)
	{
		// The proxy (and Gpu) can only be deleted by a later command.
		ENQUEUE_RENDER_COMMAND(AVTerrainDrawnTriangles)(
			[G = Gpu, Indices = MoveTemp(Indices)](FRHICommandListImmediate& RHICmdList)
			{
				G->SetDrawn(RHICmdList, Indices.Get());
			});
	}

	virtual SIZE_T GetTypeHash() const override
	{
		static size_t UniquePointer;
		return reinterpret_cast<size_t>(&UniquePointer);
	}

	virtual uint32 GetMemoryFootprint() const override { return sizeof(*this) + GetAllocatedSize(); }

	virtual bool CanBeOccluded() const override { return !MaterialRelevance.bDisableDepthTest; }

	virtual FPrimitiveViewRelevance GetViewRelevance(const FSceneView* View) const override
	{
		FPrimitiveViewRelevance Result;
		Result.bDrawRelevance = IsShown(View) && bReady;
		if (!bReady && IsShown(View))
		{
			GTerrainNotDrawn.fetch_add(1, std::memory_order_relaxed);
		}
		Result.bShadowRelevance = IsShadowCast(View);
		Result.bStaticRelevance = bStaticPath;
		Result.bDynamicRelevance = !bStaticPath;
		Result.bRenderInMainPass = ShouldRenderInMainPass();
		Result.bUsesLightingChannels = GetLightingChannelMask() != GetDefaultLightingChannelMask();
		Result.bRenderCustomDepth = ShouldRenderCustomDepth();
		Result.bTranslucentSelfShadow = bCastVolumetricTranslucentShadow;
		MaterialRelevance.SetPrimitiveViewRelevance(Result);
		// Never false to save motion vectors: the depth pass leaves out whatever it expects the velocity pass to
		// draw (a material that moves vertices, a component that seems to have moved), so without that pass the ground
		// has no depth and does not show at all. False motion is prevented by letting pooled components rest.
		Result.bVelocityRelevance = DrawsVelocity() && Result.bOpaque && Result.bRenderInMainPass;
		return Result;
	}

	virtual void DrawStaticElements(FStaticPrimitiveDrawInterface* PDI) override
	{
		if (!bStaticPath || !bReady)
		{
			return;
		}
		FMeshBatch Mesh;
		SetupMeshBatch(Mesh);
		PDI->DrawMesh(Mesh, FLT_MAX);
	}

	virtual void GetDynamicMeshElements(const TArray<const FSceneView*>& Views, const FSceneViewFamily& ViewFamily, uint32 VisibilityMap,
		FMeshElementCollector& Collector) const override
	{
		if (bStaticPath || !bReady || (Gpu->bDrawnOnly && Gpu->DrawnIndexBuffer.Indices.Num() < 3))
		{
			return;
		}
		for (int32 ViewIndex = 0; ViewIndex < Views.Num(); ++ViewIndex)
		{
			if (VisibilityMap & (1u << ViewIndex))
			{
				FMeshBatch& Mesh = Collector.AllocateMesh();
				SetupMeshBatch(Mesh);
				if (Gpu->bDrawnOnly)
				{
					FMeshBatchElement& E = Mesh.Elements[0];
					E.IndexBuffer = &Gpu->DrawnIndexBuffer;
					E.NumPrimitives = uint32(Gpu->DrawnIndexBuffer.Indices.Num() / 3);
				}
				Collector.AddMesh(ViewIndex, Mesh);
			}
		}
	}

#if RHI_RAYTRACING && AV_VOXEL_PROXY_RAYTRACING
	virtual bool IsRayTracingRelevant() const override { return true; }
	virtual bool HasRayTracingRepresentation() const override { return true; }

#if UE_VERSION_OLDER_THAN(5, 5, 0)
	virtual void GetDynamicRayTracingInstances(FRayTracingMaterialGatheringContext& Context, TArray<FRayTracingInstance>& OutRayTracingInstances) override
	{
		FRayTracingInstance Instance;
		if (BuildRayTracingInstance(Instance))
		{
			OutRayTracingInstances.Add(MoveTemp(Instance));
		}
	}
#else
	virtual void GetDynamicRayTracingInstances(FRayTracingInstanceCollector& Collector) override
	{
		// Evicted BLAS: tell the geometry manager it is referenced, so it makes it resident again on
		// the render thread (the engine's own pattern, TextRenderComponent). This runs on a parallel
		// gather task, where FRHICommandListImmediate must not be touched (IsInRenderingThread assert).
		if (bRayTracingReady && RayTracingGeometry.IsEvicted())
		{
			Collector.AddReferencedGeometry(RayTracingGeometry.GetGeometryHandle());
			if (IsDrawnInGame())
			{
				GTerrainNotTraced.fetch_add(1, std::memory_order_relaxed);
			}
			return;
		}
		FRayTracingInstance Instance;
		if (!BuildRayTracingInstance(Instance))
		{
			return;
		}
#if UE_VERSION_OLDER_THAN(5, 7, 0)
		Collector.AddRayTracingInstance(MoveTemp(Instance));
#else
		const TConstArrayView<const FSceneView*> Views = Collector.GetViews();
		const uint32 VisibilityMap = Collector.GetVisibilityMap();
		for (int32 ViewIndex = 0; ViewIndex < Views.Num(); ++ViewIndex)
		{
			if (VisibilityMap & (1u << ViewIndex))
			{
				Collector.AddRayTracingInstance(ViewIndex, Instance);
			}
		}
#endif
	}
#endif
#endif // RHI_RAYTRACING

private:
	void AdoptGpuState()
	{
		bReady = Gpu->bReady;
#if RHI_RAYTRACING && AV_VOXEL_PROXY_RAYTRACING
		bRayTracingReady = Gpu->bRayTracingReady;
#endif
	}

	void SetupMeshBatch(FMeshBatch& Mesh) const
	{
		Mesh.VertexFactory = &VertexFactory;
		Mesh.MaterialRenderProxy = Material->GetRenderProxy();
		Mesh.ReverseCulling = IsLocalToWorldDeterminantNegative();
		Mesh.Type = PT_TriangleList;
		Mesh.DepthPriorityGroup = SDPG_World;
		Mesh.bCanApplyViewModeOverrides = true;
		Mesh.LODIndex = 0;
		FMeshBatchElement& E = Mesh.Elements[0];
		E.IndexBuffer = &IndexBuffer;
		E.FirstIndex = 0;
		E.NumPrimitives = uint32(NumIndices / 3);
		E.MinVertexIndex = 0;
		E.MaxVertexIndex = uint32(NumVertices - 1);
	}

#if RHI_RAYTRACING && AV_VOXEL_PROXY_RAYTRACING
	bool BuildRayTracingInstance(FRayTracingInstance& Instance) const
	{
		if (!bRayTracingReady || !IsVisibleInRayTracing())
		{
			return false;
		}
#if !UE_VERSION_OLDER_THAN(5, 5, 0)
		// The ray tracing geometry manager evicts BLASes of primitives it thinks are unused (memory
		// budget). A dynamic instance must never point at an evicted one: the renderer skips it
		// with an ensure ("geometry 'AVTerrainBatch' is evicted", Kanpeki playtest). Ask for it
		// to be made resident on the render thread (this runs on a parallel render worker in
		// 5.8) and leave it out until it is back.
		if (RayTracingGeometry.IsEvicted())
		{
			AVTerrainResidency::Request(const_cast<FAVTerrainSceneProxy*>(this));
			return false;
		}
#endif
		Instance.Geometry = &RayTracingGeometry;
		Instance.InstanceTransforms.Add(GetLocalToWorld());
		FMeshBatch Mesh;
		SetupMeshBatch(Mesh);
		Mesh.SegmentIndex = 0;
		Mesh.bCanApplyViewModeOverrides = false;
		Mesh.CastRayTracedShadow = CastsDynamicShadow();
		Instance.Materials.Add(Mesh);
		return true;
	}
#endif

public:
#if RHI_RAYTRACING && AV_VOXEL_PROXY_RAYTRACING && !UE_VERSION_OLDER_THAN(5, 5, 0)
	/** Render thread only (AVTerrainResidency's command). */
	void MakeRayTracingResident(FRHICommandListImmediate& RHICmdList)
	{
		check(IsInRenderingThread());
		if (bRayTracingReady && RayTracingGeometry.IsEvicted())
		{
			RayTracingGeometry.MakeResident(RHICmdList);
		}
	}
#endif

private:
	UMaterialInterface* Material = nullptr;
	FAVTerrainGpu* Gpu = nullptr; // owned; released and deleted on the render thread (see ~FAVTerrainSceneProxy)
	FStaticMeshVertexBuffers& VertexBuffers;
	FDynamicMeshIndexBuffer32& IndexBuffer;
	FLocalVertexFactory& VertexFactory;
	FMaterialRelevance MaterialRelevance;
	int32 NumVertices = 0;
	int32 NumIndices = 0;
	bool bStaticPath = false;
	bool bReady = false; // written once on the render thread, read on the render thread
#if RHI_RAYTRACING && AV_VOXEL_PROXY_RAYTRACING
	FRayTracingGeometry& RayTracingGeometry;
	bool bRayTracingReady = false;
#endif
};

#if RHI_RAYTRACING && AV_VOXEL_PROXY_RAYTRACING && !UE_VERSION_OLDER_THAN(5, 5, 0)
void AVTerrainResidency::Request(FAVTerrainSceneProxy* Proxy)
{
	{
		FScopeLock L(&Lock);
		Requests.Add(Proxy);
		if (bCommandQueued)
		{
			return;
		}
		bCommandQueued = true;
	}
	ENQUEUE_RENDER_COMMAND(AVTerrainMakeResident)(
		[](FRHICommandListImmediate& RHICmdList)
		{
			FScopeLock L(&Lock);
			for (FAVTerrainSceneProxy* P : Requests)
			{
				P->MakeRayTracingResident(RHICmdList);
			}
			Requests.Reset();
			bCommandQueued = false;
		});
}
#endif

#endif // AV_VOXEL_WITH_PROXY

// --- Batch -----------------------------------------------------------------------------------------

FAVTerrainBatch::~FAVTerrainBatch()
{
#if AV_VOXEL_WITH_PROXY
	delete FilledGpu; // never taken, so never initialised: nothing for the render thread to release
#endif
}

void FAVTerrainBatch::FillGpu()
{
#if AV_VOXEL_WITH_PROXY
	if (!FilledGpu && !Positions.IsEmpty() && !Indices.IsEmpty())
	{
		FilledGpu = new FAVTerrainGpu(GMaxRHIFeatureLevel);
		FilledGpu->Fill(*this);
	}
#endif
}

FAVTerrainGpu* FAVTerrainBatch::TakeGpu() const
{
	FAVTerrainGpu* G = FilledGpu;
	FilledGpu = nullptr;
	return G;
}

// --- Component -------------------------------------------------------------------------------------

uint64 UAVTerrainMeshComponent::GetOverlapFrames()
{
	return uint64(FMath::Clamp(CVarSwapOverlap.GetValueOnGameThread(), 0, 120));
}

bool UAVTerrainMeshComponent::IsPrebuildEnabled()
{
	return CVarPrebuildGpu.GetValueOnAnyThread();
}

UAVTerrainMeshComponent::UAVTerrainMeshComponent(const FObjectInitializer& ObjectInitializer)
	: Super(ObjectInitializer)
{
	PrimaryComponentTick.bCanEverTick = false;
	BodyInstance.SetCollisionProfileNameDeferred(UCollisionProfile::BlockAll_ProfileName);
	SetGenerateOverlapEvents(false);
	bCanEverAffectNavigation = false;
}

void UAVTerrainMeshComponent::SetBatch(TSharedPtr<const FAVTerrainBatch> InBatch, bool bCollision, bool bStaticDrawPath)
{
	Batch = MoveTemp(InBatch);
	DrawnTriangles.Reset(); // the new proxy starts whole
	bReplaced = false;
	bStaticPath = bStaticDrawPath;
	bWantsCollision = bCollision && Batch.IsValid() && Batch->Indices.Num() > 0;
	ReleasePrebuilt();
	PrebuildGpu();
	UpdateBounds();
	MarkRenderStateDirty();
	if (bWantsCollision)
	{
		UpdateCollision();
	}
	else if (BodySetup)
	{
		for (UBodySetup* Old : AsyncBodySetupQueue)
		{
			Old->AbortPhysicsMeshAsyncCreation();
		}
		AsyncBodySetupQueue.Empty();
		UBodySetup* Old = BodySetup;
		BodySetup = nullptr;
		bCollisionPending = false;
		RecreatePhysicsState();
		// The object waits for the garbage collector, minutes maybe; its triangles (megabytes) must not.
		Old->ClearPhysicsMeshes();
	}
}

void UAVTerrainMeshComponent::ClearBatch()
{
	SetBatch(nullptr, false, bStaticPath);
}

void UAVTerrainMeshComponent::SetDrawnTriangles(TSharedPtr<const TArray<uint32>> Indices)
{
#if AV_VOXEL_WITH_PROXY
	if (bStaticPath || DrawnTriangles == Indices)
	{
		return;
	}
	DrawnTriangles = MoveTemp(Indices);
	// Without a proxy, or with one that is about to be recreated, CreateSceneProxy passes it on.
	if (SceneProxy && !IsRenderStateDirty())
	{
		static_cast<FAVTerrainSceneProxy*>(SceneProxy)->SetDrawnTriangles_GameThread(DrawnTriangles);
		// Virtual shadow maps keep the terrain in their static cache, and only a moved primitive leaves
		// it. Without this the triangles taken out go on casting their shadow, and the finer ground
		// drawn a little below them stands in it: dark prints, a dark disc around the player (Kanpeki).
		bNudged = !bNudged;
		MarkRenderTransformDirty();
	}
#endif
}

void UAVTerrainMeshComponent::PrebuildGpu()
{
#if AV_VOXEL_WITH_PROXY
	// Only a hidden component: a visible one creates its proxy (which builds its own buffers) at the
	// end of this frame anyway. The layer stages hidden components, time-sliced over many frames,
	// and shows a whole target in one frame; building here keeps the buffer fill, uploads and BLAS
	// builds out of that frame (Kanpeki: 25 fps, render thread 38 ms, on the last big commit).
	UWorld* World = GetWorld();
	if (!CVarPrebuildGpu.GetValueOnGameThread() || IsVisible() || !Batch.IsValid() || Batch->Indices.IsEmpty() || !World || !World->Scene)
	{
		return;
	}
	FAVTerrainGpu* G = Batch->TakeGpu(); // packed on a worker
	if (!G)
	{
		G = new FAVTerrainGpu(World->Scene->GetFeatureLevel());
	}
	PrebuiltGpu = G;
	PrebuiltFor = Batch.Get();
	ENQUEUE_RENDER_COMMAND(AVTerrainPrebuild)(
		[G, Data = Batch, bTraced = bVisibleInRayTracing != 0](FRHICommandListImmediate& RHICmdList)
		{
			G->Init(RHICmdList, *Data, bTraced);
		});
#endif
}

void UAVTerrainMeshComponent::ReleasePrebuilt()
{
#if AV_VOXEL_WITH_PROXY
	if (FAVTerrainGpu* G = PrebuiltGpu)
	{
		// Queued after its Init command, so it never releases half-built buffers.
		ENQUEUE_RENDER_COMMAND(AVTerrainPrebuildRelease)(
			[G](FRHICommandListImmediate&)
			{
				G->Release();
				delete G;
			});
	}
#endif
	PrebuiltGpu = nullptr;
	PrebuiltFor = nullptr;
}

void UAVTerrainMeshComponent::OnUnregister()
{
	ReleasePrebuilt();
	Super::OnUnregister();
}

void UAVTerrainMeshComponent::BeginDestroy()
{
	ReleasePrebuilt();
	Super::BeginDestroy();
}

FPrimitiveSceneProxy* UAVTerrainMeshComponent::CreateSceneProxy()
{
#if AV_VOXEL_WITH_PROXY
	if (!Batch.IsValid() || Batch->Indices.IsEmpty())
	{
		return nullptr;
	}
	FAVTerrainGpu* Prebuilt = nullptr;
	if (PrebuiltGpu && PrebuiltFor == Batch.Get())
	{
		Prebuilt = PrebuiltGpu; // the proxy owns it from here
		PrebuiltGpu = nullptr;
		PrebuiltFor = nullptr;
	}
	FAVTerrainSceneProxy* Proxy = new FAVTerrainSceneProxy(this, Batch, bStaticPath, Prebuilt);
	if (DrawnTriangles.IsValid())
	{
		Proxy->SetDrawnTriangles_GameThread(DrawnTriangles);
	}
	return Proxy;
#else
	return nullptr;
#endif
}

FMatrix UAVTerrainMeshComponent::GetRenderMatrix() const
{
	// A tenth of a millimetre to and fro, for the renderer only (SetDrawnTriangles).
	const FMatrix M = Super::GetRenderMatrix();
	return bNudged ? M.ConcatTranslation(FVector(0.0, 0.0, 0.01)) : M;
}

FBoxSphereBounds UAVTerrainMeshComponent::CalcBounds(const FTransform& LocalToWorld) const
{
	const FVector E = Batch.IsValid() ? FVector(Batch->HalfExtent) : FVector(1.0);
	return FBoxSphereBounds(FBox(-E, E)).TransformBy(LocalToWorld);
}

UBodySetup* UAVTerrainMeshComponent::GetBodySetup()
{
	return BodySetup;
}

bool UAVTerrainMeshComponent::ContainsPhysicsTriMeshData(bool InUseAllTriData) const
{
	return bWantsCollision && Batch.IsValid() && Batch->Indices.Num() >= 3;
}

bool UAVTerrainMeshComponent::GetPhysicsTriMeshData(FTriMeshCollisionData* CollisionData, bool InUseAllTriData)
{
	if (!ContainsPhysicsTriMeshData(InUseAllTriData))
	{
		return false;
	}
	CollisionData->Vertices = Batch->Positions;
	const int32 NumTris = Batch->Indices.Num() / 3;
	CollisionData->Indices.SetNumUninitialized(NumTris);
	CollisionData->MaterialIndices.SetNumZeroed(NumTris);
	for (int32 T = 0; T < NumTris; ++T)
	{
		FTriIndices& Tri = CollisionData->Indices[T];
		Tri.v0 = int32(Batch->Indices[3 * T]);
		Tri.v1 = int32(Batch->Indices[3 * T + 1]);
		Tri.v2 = int32(Batch->Indices[3 * T + 2]);
	}
	CollisionData->bFlipNormals = true; // same convention as ProceduralMeshComponent
	CollisionData->bDeformableMesh = false;
	CollisionData->bFastCook = true;
	return true;
}

UBodySetup* UAVTerrainMeshComponent::CreateBodySetupHelper()
{
	UBodySetup* NewBodySetup = NewObject<UBodySetup>(this, NAME_None, IsTemplate() ? RF_Public | RF_ArchetypeObject : RF_NoFlags);
	NewBodySetup->BodySetupGuid = FGuid::NewGuid();
	NewBodySetup->bGenerateMirroredCollision = false;
	NewBodySetup->bDoubleSidedGeometry = true;
	NewBodySetup->CollisionTraceFlag = CTF_UseComplexAsSimple;
	return NewBodySetup;
}

void UAVTerrainMeshComponent::UpdateCollision()
{
	const UWorld* World = GetWorld();
	const bool bAsync = World && World->IsGameWorld();
	bCollisionPending = true;
	if (bAsync)
	{
		for (UBodySetup* Old : AsyncBodySetupQueue)
		{
			Old->AbortPhysicsMeshAsyncCreation();
		}
		UBodySetup* NewSetup = CreateBodySetupHelper();
		AsyncBodySetupQueue.Add(NewSetup);
		NewSetup->CreatePhysicsMeshesAsync(FOnAsyncPhysicsCookFinished::CreateUObject(this, &UAVTerrainMeshComponent::FinishPhysicsAsyncCook, NewSetup));
	}
	else
	{
		AsyncBodySetupQueue.Empty();
		BodySetup = CreateBodySetupHelper();
		BodySetup->bHasCookedCollisionData = true;
		BodySetup->InvalidatePhysicsData();
		BodySetup->CreatePhysicsMeshes();
		bCollisionPending = false;
		RecreatePhysicsState();
	}
}

void UAVTerrainMeshComponent::FinishPhysicsAsyncCook(bool bSuccess, UBodySetup* FinishedBodySetup)
{
	int32 FoundIndex = INDEX_NONE;
	if (!AsyncBodySetupQueue.Find(FinishedBodySetup, FoundIndex))
	{
		return; // superseded or aborted
	}
	if (bSuccess)
	{
		UBodySetup* Old = BodySetup;
		BodySetup = FinishedBodySetup;
		RecreatePhysicsState();
		if (Old && Old != BodySetup)
		{
			Old->ClearPhysicsMeshes(); // see SetBatch
		}
	}
	// Drop this setup and every older one; newer ones are still cooking.
	AsyncBodySetupQueue.RemoveAt(0, FoundIndex + 1);
	bCollisionPending = !AsyncBodySetupQueue.IsEmpty();
}
