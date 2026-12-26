// Copyright AetherVoxel. All rights reserved.

#include "AVSurfaceTrailSubsystem.h"
#include "AVRenderSettings.h"
#include "AVWeatherSubsystem.h"

#include "AVCoreConversions.h"
#include "AVCoreModule.h"
#include "Contracts/AVDensitySource.h"
#include "Contracts/AVPlanetSurface.h"
#include "Debug/AVDebugSubsystem.h"
#include "Debug/AVStats.h"
#include "Frames/AVFrameSubsystem.h"
#include "Services/AVServiceRegistry.h"

#include "Camera/PlayerCameraManager.h"
#include "Engine/TextureRenderTarget2D.h"
#include "Engine/World.h"
#include "GameFramework/PlayerController.h"
#include "HAL/IConsoleManager.h"
#include "HAL/PlatformTime.h"
#include "Materials/MaterialParameterCollection.h"
#include "Materials/MaterialParameterCollectionInstance.h"
#include "RHICommandList.h"
#include "RenderingThread.h"
#include "TextureResource.h"

DECLARE_CYCLE_STAT(TEXT("Surface trails tick"), STAT_AV_TrailsTick, STATGROUP_AetherVoxel);
DECLARE_CYCLE_STAT(TEXT("Surface trails contact"), STAT_AV_TrailsContact, STATGROUP_AetherVoxel);

namespace TR = AV::Render::Trails;

static TAutoConsoleVariable<bool> CVarTrailsEnable(TEXT("AV.Trails.Enable"), true,
	TEXT("Footprints, tracks and scour in snow and sand, trampled grass (MPC_AVSky.TrailAxisX.w)."));
static TAutoConsoleVariable<float> CVarTrailsMaxAgl(TEXT("AV.Trails.MaxHeight"), 2000.0f,
	TEXT("Above this height over the ground (m) the trail window stops following the camera and the materials skip it."));
static TAutoConsoleVariable<int32> CVarTrailsDebug(TEXT("AV.Trails.Debug"), 0,
	TEXT("1: terrain debug tint (blue = inside a trail window, green = deformable, red = stamp here, yellow = still deep). See AV.Trails.Check."));
static TAutoConsoleVariable<float> CVarTrailsFootLoad(TEXT("AV.Trails.FootDepthScale"), 1.0f,
	TEXT("Debug: multiplies the load of every reported contact (deeper or shallower prints)."));

namespace
{
	const TCHAR* TargetPaths[3] = {
		TEXT("/Game/AVRender/Trails/RT_AVTrail0.RT_AVTrail0"),
		TEXT("/Game/AVRender/Trails/RT_AVTrail1.RT_AVTrail1"),
		TEXT("/Game/AVRender/Trails/RT_AVTrail2.RT_AVTrail2"),
	};

	constexpr double LiveSeconds = 0.25;       // pushers / wash sources not refreshed for this long vanish
	constexpr double TrackGapSeconds = 0.35;   // a wheel report older than this starts a new track
	constexpr double LegGapSeconds = 3.0;      // a pause longer than this and the leg was lifted out
	constexpr double LegMaxStep = 4.0;         // m between two prints of one foot; more is a jump or a teleport
	constexpr double TrackMinStep = 0.4;       // m between joined wheel reports (rounded caps overlap smoothly)
	constexpr double TrackMaxStep = 6.0;       // m: farther than this is a teleport, start again

	bool GetCameraEngine(const UWorld* World, FVector& Out)
	{
		const APlayerController* PC = World ? World->GetFirstPlayerController() : nullptr;
		if (!PC || !PC->PlayerCameraManager)
		{
			return false;
		}
		Out = PC->PlayerCameraManager->GetCameraLocation();
		return true;
	}

	AV::DVec3 Tangent(const FVector& Dir, const AV::DVec3& Up)
	{
		const AV::DVec3 D = AV::ToDVec(Dir);
		const AV::DVec3 T = D - Up * AV::Dot(D, Up);
		return T.LengthSquared() > 1e-12 ? T.Normalized() : AV::DVec3{};
	}

	FLinearColor Vec4(const FVector& V, double W)
	{
		return FLinearColor(float(V.X), float(V.Y), float(V.Z), float(W));
	}

	FLinearColor Vec4(const AV::DVec3& V, double W)
	{
		return FLinearColor(float(V.X), float(V.Y), float(V.Z), float(W));
	}

	FAutoConsoleCommandWithWorld GTestCmd(TEXT("AV.Trails.Test"),
		TEXT("AV.Trails.Test: stamp a loop of footprints and a wheel track in front of the camera (materials under them decide how they look)."),
		FConsoleCommandWithWorldDelegate::CreateLambda([](UWorld* World)
		{
			if (UAVSurfaceTrailSubsystem* T = World ? World->GetSubsystem<UAVSurfaceTrailSubsystem>() : nullptr)
			{
				T->StampTestPattern();
			}
		}));

	FAutoConsoleCommandWithWorld GCheckCmd(TEXT("AV.Trails.Check"),
		TEXT("AV.Trails.Check: log what the trail system sees under the camera (assets, window, CPU texel, the GPU texel read back, MPC)."),
		FConsoleCommandWithWorldDelegate::CreateLambda([](UWorld* World)
		{
			if (UAVSurfaceTrailSubsystem* T = World ? World->GetSubsystem<UAVSurfaceTrailSubsystem>() : nullptr)
			{
				T->LogCheck();
			}
		}));

	FAutoConsoleCommandWithWorld GClearCmd(TEXT("AV.Trails.Clear"),
		TEXT("AV.Trails.Clear: forget every footprint and track on the current body."),
		FConsoleCommandWithWorldDelegate::CreateLambda([](UWorld* World)
		{
			if (UAVSurfaceTrailSubsystem* T = World ? World->GetSubsystem<UAVSurfaceTrailSubsystem>() : nullptr)
			{
				T->ClearActive();
			}
		}));
} // namespace

bool UAVSurfaceTrailSubsystem::DoesSupportWorldType(const EWorldType::Type WorldType) const
{
	return WorldType == EWorldType::Game || WorldType == EWorldType::PIE;
}

TStatId UAVSurfaceTrailSubsystem::GetStatId() const
{
	RETURN_QUICK_DECLARE_CYCLE_STAT(UAVSurfaceTrailSubsystem, STATGROUP_Tickables);
}

void UAVSurfaceTrailSubsystem::Initialize(FSubsystemCollectionBase& Collection)
{
	Super::Initialize(Collection);
	Collection.InitializeDependency<UAVFrameSubsystem>();
	Collection.InitializeDependency<UAVServiceRegistry>();
	Collection.InitializeDependency<UAVDebugSubsystem>();
	Collection.InitializeDependency<UAVWeatherSubsystem>();
}

void UAVSurfaceTrailSubsystem::OnWorldBeginPlay(UWorld& InWorld)
{
	Super::OnWorldBeginPlay(InWorld);
	if (UAVDebugSubsystem* Debug = InWorld.GetSubsystem<UAVDebugSubsystem>())
	{
		OverlayHandle = Debug->OnCollectOverlayLines.AddUObject(this, &UAVSurfaceTrailSubsystem::CollectOverlay);
	}
	if (UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this))
	{
		Registry->Register<IAVSurfaceTrails>(this, NAME_None, AV::DefaultServicePriority);
	}
}

void UAVSurfaceTrailSubsystem::Deinitialize()
{
	if (UWorld* World = GetWorld())
	{
		if (UAVDebugSubsystem* Debug = World->GetSubsystem<UAVDebugSubsystem>())
		{
			Debug->OnCollectOverlayLines.Remove(OverlayHandle);
		}
	}
	if (UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this))
	{
		Registry->Unregister<IAVSurfaceTrails>(this);
	}
	FlushRenderingCommands(); // uploads hold raw resource pointers
	Bodies.Empty();
	Super::Deinitialize();
}

bool UAVSurfaceTrailSubsystem::ResolveAssets()
{
	if (bAssetsResolved)
	{
		return bAssetsOk;
	}
	bAssetsResolved = true;
	const UAVRenderSettings* Settings = GetDefault<UAVRenderSettings>();
	Parameters = Settings ? Settings->SkyParameters.LoadSynchronous() : nullptr;
	bAssetsOk = Parameters != nullptr;
	const int32 Size = TR::FieldConfig().Size;
	for (int32 K = 0; K < 3; ++K)
	{
		Targets[K] = LoadObject<UTextureRenderTarget2D>(nullptr, TargetPaths[K], nullptr, LOAD_NoWarn | LOAD_Quiet);
		if (!Targets[K])
		{
			bAssetsOk = false;
			continue;
		}
		if (Targets[K]->SizeX != Size || Targets[K]->SizeY != Size || Targets[K]->RenderTargetFormat != RTF_RGBA32f)
		{
			UE_LOG(LogAetherVoxel, Warning, TEXT("AVRender: %s is %dx%d format %d; trails need %dx%d RGBA32f (re-run av_setup_trails.py). Resizing for this session."),
				TargetPaths[K], Targets[K]->SizeX, Targets[K]->SizeY, int32(Targets[K]->RenderTargetFormat.GetValue()), Size, Size);
			Targets[K]->RenderTargetFormat = RTF_RGBA32f;
			Targets[K]->SizeX = Size;
			Targets[K]->SizeY = Size;
			Targets[K]->UpdateResourceImmediate(false);
		}
	}
	if (!bAssetsOk && !bWarnedAssets)
	{
		bWarnedAssets = true;
		UE_LOG(LogAetherVoxel, Warning, TEXT("AVRender: trail assets missing (render targets /Game/AVRender/Trails/RT_AVTrail0..2 or MPC_AVSky). ")
			TEXT("Footprints and tracks are off. Run Tools/Editor/av_setup_trails.py, then av_setup_environment.py."));
	}
	return bAssetsOk;
}

UAVSurfaceTrailSubsystem::FBodyTrails* UAVSurfaceTrailSubsystem::ActiveTrails()
{
	FBodyTrails* B = ActiveBody.IsNone() ? nullptr : Bodies.Find(ActiveBody);
	return B && B->Field.IsValid() ? B : nullptr;
}

const UAVSurfaceTrailSubsystem::FBodyTrails* UAVSurfaceTrailSubsystem::ActiveTrails() const
{
	const FBodyTrails* B = ActiveBody.IsNone() ? nullptr : Bodies.Find(ActiveBody);
	return B && B->Field.IsValid() ? B : nullptr;
}

int32 UAVSurfaceTrailSubsystem::GetStampCount() const
{
	const FBodyTrails* B = ActiveTrails();
	return B ? int32(B->Field->GetStamps().size()) : 0;
}

void UAVSurfaceTrailSubsystem::UpdateBody()
{
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const FName Body = Frames ? Frames->GetActiveFrameId() : NAME_None;
	if (Body == ActiveBody)
	{
		return;
	}
	ActiveBody = Body;
	Tracks.Empty();
	LegTracks.Empty();
	LocalSnowDepth = 0.0f;
	Washes.Empty();
	Pushers.Empty();
	MaterialCache.Empty();
	bGroundValid = false;
	if (!Body.IsNone() && !Bodies.Contains(Body))
	{
		FBodyTrails& B = Bodies.Add(Body);
		B.Field = MakeUnique<TR::Field>();
	}
	// A different field: every cascade texel must be rewritten.
	if (FBodyTrails* B = ActiveTrails())
	{
		for (int32 K = 0; K < B->Field->NumCascades(); ++K)
		{
			UploadQueue[K].Reset();
			B->Field->GetCascade(K).MarkAllDirty();
		}
	}
}

void UAVSurfaceTrailSubsystem::UpdateClocks(float DeltaTime)
{
	FBodyTrails* B = ActiveTrails();
	UWorld* World = GetWorld();
	const UAVWeatherSubsystem* Weather = World ? World->GetSubsystem<UAVWeatherSubsystem>() : nullptr;
	if (!B || !Weather)
	{
		return;
	}
	const FAVLocalWeather& L = Weather->GetLocal();
	const FAVAtmosphereInfo Info = Weather->GetAtmosphereInfo();
	TR::ClockInputs In;
	In.Snowfall = L.Snow;
	In.Rain = L.Rain;
	In.WindSpeed = L.WindEngine.Size() * AV::UUToMetres;
	In.DensityRatio = Weather->HasAtmosphere() ? Info.SeaLevelDensity / 1.225 : 0.0;
	In.TemperatureC = Weather->HasAtmosphere() ? L.GroundTemperatureC : -100.0; // airless: nothing melts a print away
	SnowCover = L.SnowCover;
	In.LooseSnow = FMath::Clamp(double(LocalSnowDepth) / TR::FreshSnowDepthAtFullCover, 0.0, 1.0);
	TR::AdvanceClocks(B->Clocks, In, Weather->GetGameDt(), DeltaTime);

	// Prevailing wind for ripples and drifts: a ~5 minute low-pass, so dunes do not swing with gusts.
	const float K = 1.0f - FMath::Exp(-DeltaTime / 300.0f);
	const FVector W = L.WindEngine * AV::UUToMetres;
	const FVector Avg = DriftDirection * DriftSpeed;
	const FVector NewAvg = Avg + (W - Avg) * K;
	DriftSpeed = float(NewAvg.Size());
	DriftDirection = DriftSpeed > 1e-3f ? NewAvg / DriftSpeed : FVector::ZeroVector;

	// The ripples' phase is measured from up to 1 km away, so even this slow turn slid them along every
	// frame and temporal antialiasing smeared them. They keep one direction, and take the new one only
	// after the wind has turned 25 degrees: flat for a moment in between, never sliding.
	const bool bTurned = RippleDirection.IsZero() || FVector::DotProduct(RippleDirection, DriftDirection) < 0.906;
	RippleShow = FMath::Clamp(RippleShow + (bTurned ? -DeltaTime : DeltaTime) / 4.0f, 0.0f, 1.0f);
	if (bTurned && RippleShow <= 0.0f)
	{
		RippleDirection = DriftDirection;
	}
}

uint8 UAVSurfaceTrailSubsystem::MaterialAt(const AV::DVec3& P, const AV::DVec3& Up) const
{
	const FIntVector Cell(FMath::FloorToInt(P.X), FMath::FloorToInt(P.Y), FMath::FloorToInt(P.Z));
	if (const uint8* Hit = MaterialCache.Find(Cell))
	{
		return *Hit;
	}
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	const IAVDensitySource* Density = Registry ? Registry->Get<IAVDensitySource>(ActiveBody) : nullptr;
	uint8 Id = 0;
	if (Density)
	{
		// Just under the surface: the material the top voxel layer carries. Callers also ask from the body's
		// middle or the camera, up to ~2.5 m above the ground: look further down until something is solid.
		// (Air answered "no snow here", which left snow scenes a dull grey, and was remembered for the cell.)
		for (const double Below : {0.2, 0.8, 1.4, 2.0, 2.6})
		{
			const AV::DVec3 Q = P - Up * Below;
			Id = Density->Sample(Q.X, Q.Y, Q.Z, 0).Material;
			if (Id != AV::Mat::None)
			{
				break;
			}
		}
	}
	if (Id == AV::Mat::None)
	{
		return Id;
	}
	if (MaterialCache.Num() > 4096)
	{
		MaterialCache.Empty();
	}
	MaterialCache.Add(Cell, Id);
	return Id;
}

TR::MaterialResponse UAVSurfaceTrailSubsystem::GroundAt(const AV::DVec3& P, const AV::DVec3& Up) const
{
	return TR::GroundResponse(MaterialAt(P, Up), SnowCover);
}

void UAVSurfaceTrailSubsystem::AddStamp(const TR::ContactParams& P, const TR::MaterialResponse& Ground)
{
	FBodyTrails* B = ActiveTrails();
	if (!B)
	{
		return;
	}
	TR::Stamp S;
	if (TR::MakeStamp(P, Ground, B->Clocks, S))
	{
		B->Field->Add(S);
	}
}

void UAVSurfaceTrailSubsystem::AddContact(const FAVSurfaceContact& C)
{
	SCOPE_CYCLE_COUNTER(STAT_AV_TrailsContact);
	if (!CVarTrailsEnable.GetValueOnGameThread() || !ActiveTrails())
	{
		return;
	}
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	if (!Frames)
	{
		return;
	}
	const AV::DVec3 P = Frames->EngineToFrameLocal(C.Position);
	const AV::DVec3 Up = P.Normalized();
	TR::ContactParams Params;
	Params.A = Params.B = P;
	Params.Forward = Tangent(C.Forward, Up);
	Params.LoadN = double(FMath::Max(0.0f, C.LoadN)) * double(CVarTrailsFootLoad.GetValueOnGameThread());
	const double Width = FMath::Max(0.02, double(C.WidthM));
	const UWorld* World = GetWorld();
	const double Now = World ? World->GetTimeSeconds() : 0.0;

	switch (C.Kind)
	{
	case EAVSurfaceContactKind::Foot:
		Params.Kind = TR::Shape::Foot;
		Params.bLeft = C.bLeft;
		Params.HalfWidth = Width * 0.5;
		Params.AreaM2 = 0.03 * FMath::Square(Width / 0.10);
		break;

	case EAVSurfaceContactKind::Pad:
		Params.Kind = TR::Shape::Disc;
		Params.HalfWidth = Width * 0.5;
		Params.AreaM2 = PI * FMath::Square(Width * 0.5);
		Params.GrassHoldScale = 1.5;
		if (C.Key != 0)
		{
			// A pad resting (or shuffling) in place prints once, not every physics step: Kanpeki
			// round 1 had a parked saucer add 360 stamps a second (21k stamps, slow rebuilds).
			FTrack* T = Tracks.Find(C.Key);
			if (T && Now - T->Time < TrackGapSeconds && (P - T->Last).Length() < 0.25 * Width + 0.05)
			{
				T->Time = Now;
				return;
			}
			FTrack& Track = Tracks.FindOrAdd(C.Key);
			Track.Last = P;
			Track.Time = Now;
		}
		break;

	case EAVSurfaceContactKind::Wheel:
	case EAVSurfaceContactKind::Skid:
	{
		Params.Kind = TR::Shape::Capsule;
		Params.HalfWidth = Width * 0.5;
		Params.AreaM2 = Width * FMath::Max(0.08, double(C.LengthM));
		Params.GrassHoldScale = C.Kind == EAVSurfaceContactKind::Skid ? 2.0 : 1.0;
		if (C.Key != 0)
		{
			FTrack* T = Tracks.Find(C.Key);
			if (T && Now - T->Time < TrackGapSeconds)
			{
				const double Step = (P - T->Last).Length();
				if (Step < TrackMinStep)
				{
					T->Time = Now; // rolling slowly or parked: wait until it has moved
					return;
				}
				if (Step < TrackMaxStep)
				{
					Params.A = T->Last;
					if (Params.Forward.LengthSquared() < 0.5)
					{
						Params.Forward = (P - T->Last).Normalized();
					}
				}
			}
			FTrack& Track = Tracks.FindOrAdd(C.Key);
			Track.Last = P;
			Track.Time = Now;
		}
		break;
	}
	}
	if (Params.Forward.LengthSquared() < 0.5)
	{
		// No direction given: any tangent (discs and feet without heading still print).
		const TR::Plane Pl = TR::Plane::Make(P, Up);
		Params.Forward = Pl.AxisX;
	}
	const TR::MaterialResponse Ground = GroundAt(P, Up);
	AddStamp(Params, Ground);
	if (C.Kind == EAVSurfaceContactKind::Foot && C.Key != 0)
	{
		// Deep snow: the leg ploughs a furrow from its last print to this one.
		const uint64 Leg = C.Key * 2 + (C.bLeft ? 1 : 0);
		FTrack* T = LegTracks.Find(Leg);
		FBodyTrails* B = ActiveTrails();
		TR::Stamp Furrow;
		if (T && B && Now - T->Time < LegGapSeconds && (P - T->Last).Length() < LegMaxStep && TR::MakeLegFurrow(T->Last, P, Ground, B->Clocks, Furrow))
		{
			B->Field->Add(Furrow);
		}
		FTrack& Track = LegTracks.FindOrAdd(Leg);
		Track.Last = P;
		Track.Time = Now;
	}
}

void UAVSurfaceTrailSubsystem::SetWashSource(uint64 Key, const FVector& GroundPosition, const FVector& Direction, float RadiusM, float SpeedMs)
{
	const UWorld* World = GetWorld();
	if (!World || SpeedMs <= 0.1f)
	{
		Washes.Remove(Key);
		return;
	}
	FWash& W = Washes.FindOrAdd(Key);
	W.Ground = GroundPosition;
	W.Direction = Direction.GetSafeNormal();
	W.Radius = FMath::Max(0.2f, RadiusM);
	W.Speed = SpeedMs;
	W.Expire = World->GetTimeSeconds() + LiveSeconds;
}

void UAVSurfaceTrailSubsystem::SetPusher(uint64 Key, const FVector& Position, float RadiusM)
{
	const UWorld* World = GetWorld();
	if (!World)
	{
		return;
	}
	FPusher& P = Pushers.FindOrAdd(Key);
	P.Position = Position;
	P.Radius = FMath::Max(0.05f, RadiusM);
	P.Expire = World->GetTimeSeconds() + LiveSeconds;
}

FAVGroundSoftness UAVSurfaceTrailSubsystem::QueryGround(const FVector& EnginePosition) const
{
	FAVGroundSoftness Out;
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const FBodyTrails* B = ActiveTrails();
	if (!Frames || !B)
	{
		return Out;
	}
	const AV::DVec3 P = Frames->EngineToFrameLocal(EnginePosition);
	const AV::DVec3 Up = P.Normalized();
	Out.Material = MaterialAt(P, Up);
	const TR::MaterialResponse G = TR::GroundResponse(Out.Material, SnowCover);
	Out.SnowDepthM = float(G.SnowDepth);
	Out.GranularDepthM = float(G.GranularDepth);
	Out.Grass = float(G.Grass);
	const TR::Decoded D = B->Field->Query(P, B->Clocks);
	Out.TraceDepthM = float(FMath::Min(D.SnowDepth, G.SnowDepth) + FMath::Min(D.SandDepth, G.GranularDepth));
	Out.GrassFlatten = float(D.Flatten * G.Grass);
	return Out;
}

void UAVSurfaceTrailSubsystem::UpdateLive(double Now)
{
	for (auto It = Pushers.CreateIterator(); It; ++It)
	{
		if (It.Value().Expire < Now)
		{
			It.RemoveCurrent();
		}
	}
	FBodyTrails* B = ActiveTrails();
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	for (auto It = Washes.CreateIterator(); It; ++It)
	{
		FWash& W = It.Value();
		if (W.Expire < Now)
		{
			It.RemoveCurrent();
			continue;
		}
		// Strong radial outwash blows loose snow and sand away into a shallow dish.
		if (B && Frames && W.Direction.IsNearlyZero() && W.Speed > float(TR::SnowScourSpeed) && Now >= W.NextScour && CVarTrailsEnable.GetValueOnGameThread())
		{
			W.NextScour = Now + 1.0;
			const AV::DVec3 P = Frames->EngineToFrameLocal(W.Ground);
			const AV::DVec3 Up = P.Normalized();
			const bool bSameSpot = W.ScourSerial != 0 && (P - W.ScourCentre).Length() < 1.0;
			W.ScourSeconds = bSameSpot ? W.ScourSeconds + 1.0 : 1.0;
			TR::Stamp S;
			if (TR::MakeScour(bSameSpot ? W.ScourCentre : P, double(W.Radius) * 1.6, double(W.Speed), GroundAt(P, Up), B->Clocks, S, W.ScourSeconds))
			{
				if (!bSameSpot || !B->Field->Deepen(W.ScourSerial, S.SnowDepth, S.SandDepth))
				{
					B->Field->Add(S);
					W.ScourSerial = B->Field->GetLastSerial();
					W.ScourCentre = P;
				}
			}
		}
	}
}

void UAVSurfaceTrailSubsystem::Upload()
{
	FBodyTrails* B = ActiveTrails();
	UploadBytesFrame = 0;
	if (!B || !bAssetsOk)
	{
		return;
	}
	// Dirty rectangles join a per-cascade queue in bands of at most 64 rows, and at most
	// UploadBudgetBytes go up per frame, finest cascade first: a re-anchor dirties up to 48 MB,
	// which took ~6 ms to pack in one frame (Kanpeki round 4). Queued bands read the storage when
	// they go up, so a late band still carries the newest texels.
	constexpr int32 BandRows = 64;
	constexpr int64 UploadBudgetBytes = 8 * 1024 * 1024;
	int64 BudgetLeft = UploadBudgetBytes;
	for (int32 K = 0; K < 3 && K < B->Field->NumCascades(); ++K)
	{
		TR::Cascade& C = B->Field->GetCascade(K);
		for (const TR::Rect& R : C.TakeDirty())
		{
			if (R.X0 == 0 && R.Y0 == 0 && R.X1 == C.GetSize() && R.Y1 == C.GetSize())
			{
				UploadQueue[K].Reset(); // the whole grid supersedes anything queued
			}
			for (int32 Y = R.Y0; Y < R.Y1; Y += BandRows)
			{
				UploadQueue[K].Add(TR::Rect{R.X0, Y, R.X1, FMath::Min(R.Y1, Y + BandRows)});
			}
		}
		if (UploadQueue[K].Num() == 0 || !Targets[K])
		{
			continue;
		}
		FTextureRenderTargetResource* Resource = Targets[K]->GameThread_GetRenderTargetResource();
		if (!Resource)
		{
			continue; // not created yet: the queue waits
		}
		std::vector<TR::Rect> Rects;
		int32 Taken = 0;
		while (Taken < UploadQueue[K].Num() && (BudgetLeft > 0 || (K == 0 && Taken == 0)))
		{
			const TR::Rect& R = UploadQueue[K][Taken++];
			Rects.push_back(R);
			BudgetLeft -= int64(R.Width()) * R.Height() * int64(sizeof(TR::Texel));
		}
		UploadQueue[K].RemoveAt(0, Taken, EAllowShrinking::No);
		if (Rects.empty())
		{
			continue;
		}
		// Pack every rectangle's rows into one blob for the render thread.
		const int32 Size = C.GetSize();
		int64 Bytes = 0;
		for (const TR::Rect& R : Rects)
		{
			Bytes += int64(R.Width()) * R.Height() * int64(sizeof(TR::Texel));
		}
		TArray<uint8> Blob;
		Blob.SetNumUninitialized(int32(Bytes));
		TArray<FUpdateTextureRegion2D> Regions;
		TArray<int64> Offsets;
		int64 Offset = 0;
		const std::vector<TR::Texel>& Data = C.Storage();
		for (const TR::Rect& R : Rects)
		{
			Regions.Add(FUpdateTextureRegion2D(uint32(R.X0), uint32(R.Y0), 0, 0, uint32(R.Width()), uint32(R.Height())));
			Offsets.Add(Offset);
			const int64 RowBytes = int64(R.Width()) * int64(sizeof(TR::Texel));
			for (int32 Y = R.Y0; Y < R.Y1; ++Y)
			{
				FMemory::Memcpy(Blob.GetData() + Offset, &Data[size_t(Y) * size_t(Size) + size_t(R.X0)], RowBytes);
				Offset += RowBytes;
			}
		}
		UploadBytesFrame += Bytes;
		ENQUEUE_RENDER_COMMAND(AVTrailUpload)(
			[Resource, Regions = MoveTemp(Regions), Offsets = MoveTemp(Offsets), Blob = MoveTemp(Blob)](FRHICommandListImmediate& RHICmdList)
			{
				FRHITexture* Texture = Resource->GetRenderTargetTexture();
				if (!Texture)
				{
					return;
				}
				for (int32 I = 0; I < Regions.Num(); ++I)
				{
					RHICmdList.UpdateTexture2D(Texture, 0, Regions[I], Regions[I].Width * uint32(sizeof(TR::Texel)), Blob.GetData() + Offsets[I]);
				}
			});
	}
}

void UAVSurfaceTrailSubsystem::WriteParameters()
{
	UWorld* World = GetWorld();
	UMaterialParameterCollectionInstance* I = (World && Parameters) ? World->GetParameterCollectionInstance(Parameters) : nullptr;
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	if (!I || !Frames)
	{
		return;
	}
	const FBodyTrails* B = ActiveTrails();
	const bool bOn = B && B->Field->HasAnchor() && bAssetsOk && CVarTrailsEnable.GetValueOnGameThread();
	if (!bOn)
	{
		I->SetVectorParameterValue(TEXT("TrailAxisX"), FLinearColor(1.0f, 0.0f, 0.0f, 0.0f));
		return;
	}
	const TR::Field& F = *B->Field;
	const TR::Plane& P = F.GetPlane();
	const FVector Origin = Frames->FrameLocalToEngine(P.Origin);
	I->SetVectorParameterValue(TEXT("TrailAnchor"), Vec4(Origin, double(F.GetConfig().Size)));
	I->SetVectorParameterValue(TEXT("TrailAxisX"), Vec4(P.AxisX, 1.0));
	I->SetVectorParameterValue(TEXT("TrailAxisY"), Vec4(P.AxisY, TR::GrassRecoverSeconds));
	I->SetVectorParameterValue(TEXT("TrailTexel"), FLinearColor(float(F.GetCascade(0).GetTexel()), float(F.GetCascade(1).GetTexel()),
		float(F.GetCascade(2).GetTexel()), float(TR::HeightTolerance)));
	I->SetVectorParameterValue(TEXT("TrailCentre01"), FLinearColor(float(F.GetCascade(0).CentreU()), float(F.GetCascade(0).CentreV()),
		float(F.GetCascade(1).CentreU()), float(F.GetCascade(1).CentreV())));
	I->SetVectorParameterValue(TEXT("TrailCentre2"), FLinearColor(float(F.GetCascade(2).CentreU()), float(F.GetCascade(2).CentreV()), 0.0f, 0.0f));
	I->SetVectorParameterValue(TEXT("TrailClock"), FLinearColor(float(B->Clocks.Snow), float(B->Clocks.Sand), float(B->Clocks.Time),
		float(CVarTrailsDebug.GetValueOnGameThread())));
	I->SetVectorParameterValue(TEXT("TrailDrift"), Vec4(RippleDirection, DriftSpeed * RippleShow));

	// Live grass benders: the four pushers and two wash sources nearest the camera.
	TArray<const FPusher*> NearPushers;
	for (const auto& Pair : Pushers)
	{
		NearPushers.Add(&Pair.Value);
	}
	NearPushers.Sort([this](const FPusher& A, const FPusher& Bp)
	{
		return FVector::DistSquared(A.Position, CameraEngine) < FVector::DistSquared(Bp.Position, CameraEngine);
	});
	static const TCHAR* PusherNames[4] = {TEXT("TrailPusher0"), TEXT("TrailPusher1"), TEXT("TrailPusher2"), TEXT("TrailPusher3")};
	for (int32 K = 0; K < 4; ++K)
	{
		I->SetVectorParameterValue(PusherNames[K], K < NearPushers.Num() ? Vec4(NearPushers[K]->Position, NearPushers[K]->Radius) : FLinearColor::Transparent);
	}
	TArray<const FWash*> NearWash;
	for (const auto& Pair : Washes)
	{
		NearWash.Add(&Pair.Value);
	}
	NearWash.Sort([this](const FWash& A, const FWash& Bw)
	{
		return FVector::DistSquared(A.Ground, CameraEngine) < FVector::DistSquared(Bw.Ground, CameraEngine);
	});
	static const TCHAR* WashNames[2] = {TEXT("TrailWash0"), TEXT("TrailWash1")};
	static const TCHAR* WashDirNames[2] = {TEXT("TrailWashDir0"), TEXT("TrailWashDir1")};
	for (int32 K = 0; K < 2; ++K)
	{
		if (K < NearWash.Num())
		{
			I->SetVectorParameterValue(WashNames[K], Vec4(NearWash[K]->Ground, NearWash[K]->Radius));
			I->SetVectorParameterValue(WashDirNames[K], Vec4(NearWash[K]->Direction, NearWash[K]->Speed));
		}
		else
		{
			I->SetVectorParameterValue(WashNames[K], FLinearColor::Transparent);
			I->SetVectorParameterValue(WashDirNames[K], FLinearColor::Transparent);
		}
	}
}

void UAVSurfaceTrailSubsystem::Tick(float DeltaTime)
{
	Super::Tick(DeltaTime);
	SCOPE_CYCLE_COUNTER(STAT_AV_TrailsTick);
	const double T0 = FPlatformTime::Seconds();
	UWorld* World = GetWorld();
	if (!World || !ResolveAssets())
	{
		return;
	}
	UpdateBody();
	UpdateClocks(DeltaTime);
	UpdateLive(World->GetTimeSeconds());

	FBodyTrails* B = ActiveTrails();
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	bool bFollowing = false;
	if (B && Frames && GetCameraEngine(World, CameraEngine))
	{
		const AV::DVec3 Cam = Frames->EngineToFrameLocal(CameraEngine);
		const AV::DVec3 Up = Cam.Normalized();
		// Follow the ground under the camera (anchor heights stay small for aircraft too).
		const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
		const IAVPlanetSurface* Surface = Registry ? Registry->Get<IAVPlanetSurface>(ActiveBody) : nullptr;
		double GroundR = Cam.Length();
		if (Surface && Surface->HasSolidSurface())
		{
			// The ground height under the camera changes slowly: re-query every 20 m.
			if (!bGroundValid || (Cam - GroundQueryAt).LengthSquared() > 400.0)
			{
				GroundQueryAt = Cam;
				GroundHeight = Surface->QuerySurface(AV::ToFVector(Up), 0).Height;
				bGroundValid = true;
			}
			GroundR = Surface->GetMeanRadius() + GroundHeight;
		}
		const double Agl = Cam.Length() - GroundR;
		LocalSnowDepth = Surface && Surface->HasSolidSurface() ? float(GroundAt(Up * GroundR, Up).SnowDepth) : 0.0f;
		if (Surface && Surface->HasSolidSurface() && Agl < double(CVarTrailsMaxAgl.GetValueOnGameThread()))
		{
			const double R0 = FPlatformTime::Seconds();
			const bool bReanchored = B->Field->Follow(Up * GroundR, Up);
			FollowMs = (FPlatformTime::Seconds() - R0) * 1000.0;
			if (bReanchored)
			{
				LastRebuildMs = FollowMs;
			}
			bFollowing = true;
		}
	}
	if (B && World->GetTimeSeconds() >= NextPrune)
	{
		NextPrune = World->GetTimeSeconds() + 10.0;
		B->Field->Prune(B->Clocks);
	}
	Upload();
	WriteParameters();
	if (!bFollowing && Parameters)
	{
		if (UMaterialParameterCollectionInstance* I = World->GetParameterCollectionInstance(Parameters))
		{
			I->SetVectorParameterValue(TEXT("TrailAxisX"), FLinearColor(1.0f, 0.0f, 0.0f, 0.0f)); // materials skip the trail branch
		}
	}
	LastTickMs = (FPlatformTime::Seconds() - T0) * 1000.0;
	if (!bFollowing)
	{
		FollowMs = 0.0;
	}
}

FAVSurfaceTrailStats UAVSurfaceTrailSubsystem::GetStats() const
{
	FAVSurfaceTrailStats S;
	S.bEnabled = CVarTrailsEnable.GetValueOnGameThread();
	S.Body = ActiveBody;
	if (const FBodyTrails* B = ActiveTrails())
	{
		S.Stamps = int32(B->Field->GetStamps().size());
		S.PendingRebuild = int32(B->Field->PendingRebuild());
		S.Reanchors = B->Field->GetReanchorCount();
		S.FollowTexels = B->Field->GetLastScrollTexels() + B->Field->GetLastRebuildTexels();
	}
	S.TickMs = float(LastTickMs);
	S.RebuildMs = float(FollowMs);
	return S;
}

void UAVSurfaceTrailSubsystem::StampTestPattern()
{
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const UWorld* World = GetWorld();
	const APlayerController* PC = World ? World->GetFirstPlayerController() : nullptr;
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	const IAVPlanetSurface* Surface = Registry ? Registry->Get<IAVPlanetSurface>(ActiveBody) : nullptr;
	if (!Frames || !PC || !PC->PlayerCameraManager || !Surface || !ActiveTrails())
	{
		UE_LOG(LogAetherVoxel, Warning, TEXT("AVRender: AV.Trails.Test needs a player camera on a solid body."));
		return;
	}
	const AV::DVec3 Cam = Frames->EngineToFrameLocal(PC->PlayerCameraManager->GetCameraLocation());
	const AV::DVec3 Up = Cam.Normalized();
	const AV::DVec3 Fwd = Tangent(PC->PlayerCameraManager->GetCameraRotation().Vector(), Up);
	const AV::DVec3 Right = AV::Cross(Fwd, Up).Normalized();
	auto Ground = [&](const AV::DVec3& P) -> AV::DVec3
	{
		const AV::DVec3 D = P.Normalized();
		return D * (Surface->GetMeanRadius() + Surface->QuerySurface(AV::ToFVector(D), 0).Height);
	};
	// A walking loop (radius 2.5 m) 5 m ahead, then a 12 m wheel pair crossing the view 9 m ahead.
	const AV::DVec3 Centre = Cam + Fwd * 5.0;
	const int32 Steps = 22;
	for (int32 S = 0; S < Steps; ++S)
	{
		const double A = 2.0 * PI * S / Steps;
		const double Side = (S & 1) ? -0.12 : 0.12;
		const AV::DVec3 Radial = Fwd * FMath::Cos(A) + Right * FMath::Sin(A);
		const AV::DVec3 Heading = Right * FMath::Cos(A) - Fwd * FMath::Sin(A);
		const AV::DVec3 P = Ground(Centre + Radial * (2.5 + Side));
		FAVSurfaceContact C;
		C.Kind = EAVSurfaceContactKind::Foot;
		C.Position = Frames->FrameLocalToEngine(P);
		C.Forward = AV::ToFVector(Heading);
		C.bLeft = (S & 1) != 0;
		C.LoadN = 80.0f * 9.81f;
		AddContact(C);
	}
	for (int32 Wheel = 0; Wheel < 2; ++Wheel)
	{
		const uint64 Key = 0x7E57000ull + uint64(Wheel);
		Tracks.Remove(Key);
		for (int32 S = 0; S <= 24; ++S)
		{
			const AV::DVec3 P = Ground(Cam + Fwd * (9.0 + Wheel * 1.8) + Right * (-6.0 + S * 0.5));
			FAVSurfaceContact C;
			C.Kind = EAVSurfaceContactKind::Wheel;
			C.Position = Frames->FrameLocalToEngine(P);
			C.Forward = AV::ToFVector(Right);
			C.WidthM = 0.18f;
			C.LengthM = 0.15f;
			C.LoadN = 4000.0f;
			C.Key = Key;
			AddContact(C);
		}
	}
	UE_LOG(LogAetherVoxel, Log, TEXT("AVRender: AV.Trails.Test stamped %d footprints and 2 wheel tracks; %d stamps on %s."), Steps, GetStampCount(), *ActiveBody.ToString());
}

void UAVSurfaceTrailSubsystem::LogCheck()
{
	UWorld* World = GetWorld();
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const FBodyTrails* B = ActiveTrails();
	UE_LOG(LogAetherVoxel, Log, TEXT("AV.Trails.Check: body %s, assets %s, enabled %d, debug %d, stamps %d, pending rebuild %d"),
		*ActiveBody.ToString(), bAssetsOk ? TEXT("ok") : TEXT("MISSING"), int32(CVarTrailsEnable.GetValueOnGameThread()),
		CVarTrailsDebug.GetValueOnGameThread(), GetStampCount(), B ? int32(B->Field->PendingRebuild()) : -1);
	if (!B || !Frames || !World || !B->Field->HasAnchor())
	{
		UE_LOG(LogAetherVoxel, Log, TEXT("AV.Trails.Check: no anchor yet (not following: too high, no solid surface, or no camera)."));
		return;
	}
	const TR::Field& F = *B->Field;
	const TR::Plane& P = F.GetPlane();
	const AV::DVec3 Cam = Frames->EngineToFrameLocal(CameraEngine);
	double U = 0, V = 0, H = 0;
	P.Project(Cam, U, V, H);
	UE_LOG(LogAetherVoxel, Log, TEXT("  camera in plane: u %.2f v %.2f h %.2f m (anchor engine %s); fill snow %.4f sand %.4f t %.1f; snow cover %.2f"),
		U, V, H, *Frames->FrameLocalToEngine(P.Origin).ToString(), B->Clocks.Snow, B->Clocks.Sand, B->Clocks.Time, SnowCover);
	// Nearest stamp and what the CPU grid holds there.
	double Best = 1e30;
	const TR::Stamp* Near = nullptr;
	for (const TR::Stamp& S : F.GetStamps())
	{
		const double D = (S.Mid() - Cam).LengthSquared();
		if (D < Best) { Best = D; Near = &S; }
	}
	if (!Near)
	{
		UE_LOG(LogAetherVoxel, Log, TEXT("  no stamps on this body yet (walk, or AV.Trails.Test)."));
		return;
	}
	const TR::MaterialResponse G = GroundAt(Near->Mid(), Near->Mid().Normalized());
	const TR::Decoded D = F.Query(Near->Mid(), B->Clocks);
	UE_LOG(LogAetherVoxel, Log, TEXT("  nearest stamp %.1f m away: kind %d, snow %.3f sand %.3f m, grass hold %.0f s; ground mat %d (snow %.3f gran %.3f grass %.1f)"),
		FMath::Sqrt(Best), int32(Near->Kind), Near->SnowDepth, Near->SandDepth, Near->GrassHold, int32(MaterialAt(Near->Mid(), Near->Mid().Normalized())),
		G.SnowDepth, G.GranularDepth, G.Grass);
	UE_LOG(LogAetherVoxel, Log, TEXT("  CPU decode there: valid %d snow %.3f sand %.3f flatten %.2f"), int32(D.bValid), D.SnowDepth, D.SandDepth, D.Flatten);
	{
		// The stamp's centre is inside the print, so its berm reads 0 there: probe the ring around it.
		const TR::Plane& Pl = F.GetPlane();
		const double Reach = FMath::Min(Near->Reach() + 0.05, 16.0); // a scour's deposit ring sits ~11-14 m out
		const double Step = FMath::Max(0.025, Reach / 60.0);
		double SnowRim = 0.0, SandRim = 0.0, Deepest = 0.0;
		for (double Dy = -Reach; Dy <= Reach; Dy += Step)
		{
			for (double Dx = -Reach; Dx <= Reach; Dx += Step)
			{
				const TR::Decoded Q = F.Query(Near->Mid() + Pl.AxisX * Dx + Pl.AxisY * Dy, B->Clocks);
				SnowRim = FMath::Max(SnowRim, Q.SnowRim);
				SandRim = FMath::Max(SandRim, Q.SandRim);
				Deepest = FMath::Max(Deepest, FMath::Max(Q.SnowDepth, Q.SandDepth));
			}
		}
		UE_LOG(LogAetherVoxel, Log, TEXT("  around it (%.2f m): deepest %.3f m, highest berm snow %.3f sand %.3f m"), Reach, Deepest, SnowRim, SandRim);
	}
	// Read the same texel back from the GPU (cascade 1 covers the most): proves the upload.
	double Su = 0, Sv = 0, Sh = 0;
	P.Project(Near->Mid(), Su, Sv, Sh);
	for (int32 K = 0; K < 3; ++K)
	{
		const TR::Cascade& C = F.GetCascade(K);
		const int32 I = FMath::FloorToInt(Su / C.GetTexel()), J = FMath::FloorToInt(Sv / C.GetTexel());
		if (!C.InWindow(I, J) || !Targets[K])
		{
			continue;
		}
		const TR::Texel& Cpu = C.At(I, J);
		const int32 X = ((I % C.GetSize()) + C.GetSize()) % C.GetSize(), Y = ((J % C.GetSize()) + C.GetSize()) % C.GetSize();
		TArray<FLinearColor> Px;
		FTextureRenderTargetResource* Res = Targets[K]->GameThread_GetRenderTargetResource();
		FReadSurfaceDataFlags Flags(RCM_MinMax);
		Flags.SetLinearToGamma(false);
		const bool bRead = Res && Res->ReadLinearColorPixels(Px, Flags, FIntRect(X, Y, X + 1, Y + 1)) && Px.Num() > 0;
		UE_LOG(LogAetherVoxel, Log, TEXT("  cascade %d texel (%d,%d): CPU %.4f %.4f %.1f %.0f | GPU %s"), K, X, Y, Cpu.R, Cpu.G, Cpu.B, Cpu.A,
			bRead ? *FString::Printf(TEXT("%.4f %.4f %.1f %.0f"), Px[0].R, Px[0].G, Px[0].B, Px[0].A) : TEXT("(read failed)"));
	}
	if (Parameters)
	{
		if (UMaterialParameterCollectionInstance* I = World->GetParameterCollectionInstance(Parameters))
		{
			FLinearColor AX, Clock;
			const bool bA = I->GetVectorParameterValue(FName(TEXT("TrailAxisX")), AX);
			const bool bC = I->GetVectorParameterValue(FName(TEXT("TrailClock")), Clock);
			UE_LOG(LogAetherVoxel, Log, TEXT("  MPC TrailAxisX %s (found %d), TrailClock %s (found %d) - not found means MPC_AVSky lacks the Trail* parameters: run av_setup_trails.py"),
				*AX.ToString(), int32(bA), *Clock.ToString(), int32(bC));
		}
	}
}

void UAVSurfaceTrailSubsystem::ClearActive()
{
	if (FBodyTrails* B = ActiveTrails())
	{
		B->Field->Clear();
	}
	Tracks.Empty();
}

void UAVSurfaceTrailSubsystem::CollectOverlay(TArray<FString>& Lines) const
{
	const FBodyTrails* B = ActiveTrails();
	if (!B)
	{
		return;
	}
	const TR::Field& F = *B->Field;
	Lines.Add(FString::Printf(TEXT("trails    %s  %d stamps  fill snow %.3f sand %.3f m  push %d wash %d  upload %.1f KB  tick %.2f ms  rebuild %.1f ms (%d anchors)%s"),
		*ActiveBody.ToString(), int32(F.GetStamps().size()), B->Clocks.Snow, B->Clocks.Sand, Pushers.Num(), Washes.Num(),
		double(UploadBytesFrame) / 1024.0, LastTickMs, LastRebuildMs, F.GetReanchorCount(),
		bAssetsOk ? TEXT("") : TEXT("  (ASSETS MISSING: run av_setup_trails.py)")));
}
