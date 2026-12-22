// Copyright AetherVoxel. All rights reserved.

#include "Frames/AVFrameSubsystem.h"
#include "Frames/AVFrameAnchorComponent.h"
#include "Time/AVUniversalClockSubsystem.h"
#include "Events/AVEventBus.h"
#include "Events/AVCoreEvents.h"
#include "AVCoreConversions.h"
#include "AVCoreModule.h"
#include "Debug/AVStats.h"
#include "Engine/World.h"
#include "Engine/Engine.h"
#include "Components/LocalLightComponent.h"
#include "UObject/UObjectIterator.h"
#include "GameFramework/WorldSettings.h"
#include "HAL/PlatformTime.h"
#include "HAL/IConsoleManager.h"

DECLARE_CYCLE_STAT(TEXT("Frames update"), STAT_AV_FramesUpdate, STATGROUP_AetherVoxel);
DECLARE_CYCLE_STAT(TEXT("Frame handoff"), STAT_AV_FrameHandoff, STATGROUP_AetherVoxel);

static TAutoConsoleVariable<int32> CVarRefreshLightsOnRebase(
	TEXT("AV.Frames.RefreshLightsOnRebase"), 1,
	TEXT("1: after a floating-origin shift, re-register every point, spot and rect light so the GPU scene gets its new\n")
	TEXT("position. A world-origin shift moves the render scene's lights without marking the GPU scene's light data dirty,\n")
	TEXT("which trips the GPUScene 'LightData' compare ensure. 0: leave them (to compare)."),
	ECVF_Default);

static TAutoConsoleVariable<float> CVarRebaseThreshold(
	TEXT("AV.Frames.RebaseThreshold"), 20000.0f,
	TEXT("Metres from the engine origin at which the focus triggers a floating-origin rebase."));

static TAutoConsoleVariable<float> CVarRebaseSnap(
	TEXT("AV.Frames.RebaseSnap"), 1024.0f,
	TEXT("Rebase shifts are snapped to multiples of this many metres (keep a power of two)."));

static TAutoConsoleVariable<float> CVarSoiHysteresis(
	TEXT("AV.Frames.SoiHysteresis"), 0.01f,
	TEXT("Fractional SOI margin: enter at (1-h)*SOI, leave at (1+h)*SOI. Prevents handoff flapping."));

static TAutoConsoleVariable<float> CVarHandoffCooldown(
	TEXT("AV.Frames.HandoffCooldown"), 1.0f,
	TEXT("Seconds after any handoff before the automatic SOI selection may hand off again (time hysteresis on top of AV.Frames.SoiHysteresis)."));

static FAutoConsoleCommandWithWorldAndArgs GAVFramesGotoCmd(
	TEXT("AV.Frames.Handoff"),
	TEXT("AV.Frames.Handoff <FrameId> — hand off to a frame whose SOI the focus is inside (debug). ")
	TEXT("Refused otherwise: the SOI selection would hand straight back. To travel, use AV.Player.GotoBody <BodyId>."),
	FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
	{
		UAVFrameSubsystem* Frames = World ? World->GetSubsystem<UAVFrameSubsystem>() : nullptr;
		if (!Frames || Args.Num() == 0)
		{
			return;
		}
		const FName To(*Args[0]);
		if (!Frames->HasFrame(To))
		{
			UE_LOG(LogAetherVoxel, Warning, TEXT("AV.Frames.Handoff: unknown frame %s."), *To.ToString());
			return;
		}
		if (To != AV::SystemFrameId && !Frames->IsFocusInsideSoi(To))
		{
			UE_LOG(LogAetherVoxel, Warning, TEXT("AV.Frames.Handoff: the focus is outside %s's sphere of influence, so the handoff would be undone at once. Use AV.Player.GotoBody %s to travel there."),
				*To.ToString(), *To.ToString());
			return;
		}
		Frames->RequestHandoff(To);
	}));

void UAVFrameSubsystem::Initialize(FSubsystemCollectionBase& Collection)
{
	Super::Initialize(Collection);
	Collection.InitializeDependency<UAVUniversalClockSubsystem>();
	Collection.InitializeDependency<UAVEventBus>();

	RegisterFrame(AV::SystemFrameId, MakeShared<FAVSystemFrameSource>());

	if (UAVUniversalClockSubsystem* Clock = GetWorld()->GetSubsystem<UAVUniversalClockSubsystem>())
	{
		CurrentTime = Clock->GetUniversalTime();
		ClockHandle = Clock->OnClockAdvanced.AddUObject(this, &UAVFrameSubsystem::OnClockAdvanced);
	}
}

void UAVFrameSubsystem::OnWorldBeginPlay(UWorld& InWorld)
{
	Super::OnWorldBeginPlay(InWorld);
	// Engine Z is a rebased, frame-local axis, not "down": KillZ (-10.5 km by default) would destroy
	// any pawn whose movement component checks it, e.g. a pilot sitting in a craft that descends
	// more than 10.5 km between two rebases (AV.Frames.RebaseThreshold is 20 km).
	if (AWorldSettings* Settings = InWorld.GetWorldSettings())
	{
		if (Settings->bEnableWorldBoundsChecks)
		{
			Settings->bEnableWorldBoundsChecks = false;
			UE_LOG(LogAetherVoxel, Log, TEXT("Frames: world bounds / KillZ checks off (floating-origin planets)."));
		}
	}
}

void UAVFrameSubsystem::Deinitialize()
{
	if (UAVUniversalClockSubsystem* Clock = GetWorld() ? GetWorld()->GetSubsystem<UAVUniversalClockSubsystem>() : nullptr)
	{
		Clock->OnClockAdvanced.Remove(ClockHandle);
	}
	Frames.Reset();
	Anchors.Reset();
	Super::Deinitialize();
}

bool UAVFrameSubsystem::DoesSupportWorldType(const EWorldType::Type WorldType) const
{
	return WorldType == EWorldType::Game || WorldType == EWorldType::PIE;
}

void UAVFrameSubsystem::RegisterFrame(FName FrameId, TSharedRef<const IAVFrameSource> Source)
{
	FFrameEntry Entry{Source, Source->Evaluate(CurrentTime)};
	Frames.Add(FrameId, MoveTemp(Entry));
}

void UAVFrameSubsystem::UnregisterFrame(FName FrameId)
{
	if (FrameId == AV::SystemFrameId)
	{
		return;
	}
	if (FrameId == ActiveFrameId)
	{
		RequestHandoff(AV::SystemFrameId);
	}
	Frames.Remove(FrameId);
}

void UAVFrameSubsystem::SetActiveFrameImmediate(FName FrameId, const AV::DVec3& InitialRebaseOrigin)
{
	if (const FFrameEntry* Entry = Frames.Find(FrameId))
	{
		ActiveFrameId = FrameId;
		ActiveState = Entry->State;
		Rebase.RebaseOrigin = InitialRebaseOrigin;
	}
	else
	{
		UE_LOG(LogAetherVoxel, Warning, TEXT("SetActiveFrameImmediate: unknown frame %s"), *FrameId.ToString());
	}
}

bool UAVFrameSubsystem::GetFrameState(FName FrameId, AV::FrameState& Out) const
{
	if (const FFrameEntry* Entry = Frames.Find(FrameId))
	{
		Out = Entry->State;
		return true;
	}
	return false;
}

const AV::BodyEnvironmentModel* UAVFrameSubsystem::GetActiveEnvironmentModel() const
{
	const FFrameEntry* Entry = Frames.Find(ActiveFrameId);
	return Entry ? Entry->Source->GetEnvironmentModel() : nullptr;
}

AV::DVec3 UAVFrameSubsystem::EngineToFrameLocal(const FVector& EngineUU) const
{
	return Rebase.EngineToFrame(AV::ToMetres(EngineUU));
}

FVector UAVFrameSubsystem::FrameLocalToEngine(const AV::DVec3& FrameLocalM) const
{
	return AV::ToUU(Rebase.FrameToEngine(FrameLocalM));
}

AV::KinematicState UAVFrameSubsystem::EngineToSystem(const FVector& PosUU, const FVector& VelUU) const
{
	return ActiveState.ToParent({EngineToFrameLocal(PosUU), AV::ToMetres(VelUU)});
}

void UAVFrameSubsystem::SystemToEngine(const AV::KinematicState& System, FVector& OutPosUU, FVector& OutVelUU) const
{
	const AV::KinematicState Local = ActiveState.FromParent(System);
	OutPosUU = FrameLocalToEngine(Local.Position);
	OutVelUU = AV::ToUU(Local.Velocity);
}

void UAVFrameSubsystem::RegisterAnchor(UAVFrameAnchorComponent* Anchor)
{
	Anchors.AddUnique(Anchor);
}

void UAVFrameSubsystem::UnregisterAnchor(UAVFrameAnchorComponent* Anchor)
{
	Anchors.Remove(Anchor);
}

UAVFrameAnchorComponent* UAVFrameSubsystem::GetFocus() const
{
	for (const TWeakObjectPtr<UAVFrameAnchorComponent>& Weak : Anchors)
	{
		if (UAVFrameAnchorComponent* A = Weak.Get(); A && A->bIsFocus)
		{
			return A;
		}
	}
	return nullptr;
}

void UAVFrameSubsystem::OnClockAdvanced(double UniversalTime, double /*ScaledDelta*/)
{
	AV_SCOPE_CYCLE(STAT_AV_FramesUpdate, FramesUpdate);
	EvaluateFrames(UniversalTime);
	UpdateNow();
}

void UAVFrameSubsystem::EvaluateFrames(double UniversalTime)
{
	CurrentTime = UniversalTime;
	for (TPair<FName, FFrameEntry>& Pair : Frames)
	{
		Pair.Value.State = Pair.Value.Source->Evaluate(UniversalTime);
	}
	if (const FFrameEntry* Active = Frames.Find(ActiveFrameId))
	{
		ActiveState = Active->State;
	}
}

void UAVFrameSubsystem::UpdateNow()
{
	const FName Wanted = SelectFrameForFocus();
	const bool bCooling = FPlatformTime::Seconds() - LastHandoffRealTime < double(CVarHandoffCooldown.GetValueOnGameThread());
	if (Wanted != ActiveFrameId && !bCooling)
	{
		RequestHandoff(Wanted);
	}
	MaybeRebase();
}

FName UAVFrameSubsystem::SelectFrameForFocus() const
{
	const UAVFrameAnchorComponent* Focus = GetFocus();
	const AActor* Owner = Focus ? Focus->GetOwner() : nullptr;
	if (!Owner)
	{
		return ActiveFrameId;
	}

	const AV::DVec3 SystemPos = EngineToSystem(Owner->GetActorLocation(), FVector::ZeroVector).Position;
	const double H = FMath::Max(0.0, static_cast<double>(CVarSoiHysteresis.GetValueOnGameThread()));

	FName Best = AV::SystemFrameId;
	double BestSoi = TNumericLimits<double>::Max();
	for (const TPair<FName, FFrameEntry>& Pair : Frames)
	{
		const double Soi = Pair.Value.Source->GetSphereOfInfluence();
		if (Soi <= 0.0)
		{
			continue;
		}
		const double Limit = Soi * (Pair.Key == ActiveFrameId ? 1.0 + H : 1.0 - H);
		const double Dist = (SystemPos - Pair.Value.State.Origin).Length();
		if (Dist < Limit && Soi < BestSoi) // innermost SOI wins (moon inside planet SOI)
		{
			Best = Pair.Key;
			BestSoi = Soi;
		}
	}
	return Best;
}

bool UAVFrameSubsystem::IsFocusInsideSoi(FName FrameId) const
{
	const FFrameEntry* Entry = Frames.Find(FrameId);
	const UAVFrameAnchorComponent* Focus = GetFocus();
	if (!Entry || !Focus || !Focus->GetOwner())
	{
		return false;
	}
	const double Soi = Entry->Source->GetSphereOfInfluence();
	if (Soi <= 0.0)
	{
		return FrameId == AV::SystemFrameId;
	}
	const double H = FMath::Max(0.0, static_cast<double>(CVarSoiHysteresis.GetValueOnGameThread()));
	const AV::DVec3 SystemPos = EngineToSystem(Focus->GetOwner()->GetActorLocation(), FVector::ZeroVector).Position;
	return (SystemPos - Entry->State.Origin).Length() < Soi * (FrameId == ActiveFrameId ? 1.0 + H : 1.0 - H);
}

bool UAVFrameSubsystem::RequestHandoff(FName ToFrame)
{
	if (ToFrame == ActiveFrameId)
	{
		return false;
	}
	return HandoffInternal(ToFrame, nullptr);
}

bool UAVFrameSubsystem::TeleportFocus(FName ToFrame, const AV::DVec3& FrameLocalPosition)
{
	if (!GetFocus())
	{
		return false;
	}
	return HandoffInternal(ToFrame, &FrameLocalPosition);
}

bool UAVFrameSubsystem::HandoffInternal(FName ToFrame, const AV::DVec3* FocusPositionOverride)
{
	AV_SCOPE_CYCLE(STAT_AV_FrameHandoff, FrameHandoff);

	const FFrameEntry* To = Frames.Find(ToFrame);
	if (!To)
	{
		return false;
	}

	const AV::FrameState From = ActiveState;
	const AV::FrameState& Target = To->State;
	const AV::DQuat FromToTarget = Target.Orientation.Conjugate() * From.Orientation;

	// Place the new engine origin on the focus so it starts near (0,0,0) in the new frame.
	AV::DVec3 NewRebase;
	const UAVFrameAnchorComponent* FocusAnchor = GetFocus();
	if (FocusAnchor)
	{
		const AV::DVec3 FocusLocalA = EngineToFrameLocal(FocusAnchor->GetOwner()->GetActorLocation());
		const AV::DVec3 FocusLocalB = FocusPositionOverride ? *FocusPositionOverride : AV::TransferState({FocusLocalA, {}}, From, Target).Position;
		NewRebase = AV::ComputeRebaseShift(FocusLocalB, 0.0, CVarRebaseSnap.GetValueOnGameThread());
	}

	struct FPending
	{
		UAVFrameAnchorComponent* Anchor;
		FVector Pos;
		FQuat Rot;
		FVector Vel;
		FVector AngVel;
	};
	TArray<FPending, TInlineAllocator<16>> Pending;
	TArray<UAVFrameAnchorComponent*, TInlineAllocator<8>> Returning;
	int32 LeftBehind = 0;

	for (const TWeakObjectPtr<UAVFrameAnchorComponent>& Weak : Anchors)
	{
		UAVFrameAnchorComponent* Anchor = Weak.Get();
		AActor* Owner = Anchor ? Anchor->GetOwner() : nullptr;
		if (!Owner)
		{
			continue;
		}
		const bool bAttached = Owner->GetAttachParentActor() != nullptr;
		// Parked vehicles stay on their own body; the one the player rides travels (AV::BodyResidency).
		const AV::BodyMove Move = AV::BodyResidency(Anchor->bStaysOnBody, Anchor == FocusAnchor || bAttached, Anchor->IsAway(),
			Anchor->GetBodyId(), ActiveFrameId, ToFrame);
		if (Move == AV::BodyMove::Leave)
		{
			Anchor->Leave(EngineToFrameLocal(Owner->GetActorLocation()), AV::ToDQuat(Owner->GetActorQuat()).Normalized());
			++LeftBehind;
			UE_LOG(LogAetherVoxel, Log, TEXT("Frames: %s stays on %s while the player is away."), *Owner->GetName(), *Anchor->GetBodyId().ToString());
			continue;
		}
		if (Move == AV::BodyMove::Return)
		{
			Returning.Add(Anchor); // placed once the new frame is active
			continue;
		}
		if (Move == AV::BodyMove::StayAway)
		{
			continue;
		}
		if (Anchor->IsAway())
		{
			Anchor->Return(Owner->GetActorLocation(), Owner->GetActorQuat()); // carried off while away: visible again
		}
		Anchor->SetBodyId(ToFrame);
		if (bAttached)
		{
			// Carried by its parent (a pilot in a seat): the parent's move takes it along. Placing it on its
			// own would drop it at its old frame-local spot, e.g. back on the ground after a teleport to orbit.
			continue;
		}
		const AV::KinematicState LocalA{EngineToFrameLocal(Owner->GetActorLocation()), AV::ToMetres(Anchor->GetEngineVelocity())};
		AV::KinematicState LocalB = AV::TransferState(LocalA, From, Target);
		if (FocusPositionOverride && Anchor == FocusAnchor)
		{
			LocalB = AV::KinematicState{*FocusPositionOverride, AV::DVec3{0.0, 0.0, 0.0}}; // teleported, at rest in the target frame
		}

		// Angular velocity: to parent axes, add frame spin, remove target spin, to target axes.
		const AV::DVec3 OmegaParent = From.DirectionToParent(AV::ToDVec(Anchor->GetEngineAngularVelocityRad())) + From.AngularVelocity;
		const AV::DVec3 OmegaB = Target.DirectionFromParent(OmegaParent - Target.AngularVelocity);

		const AV::DQuat RotB = (FromToTarget * AV::ToDQuat(Owner->GetActorQuat())).Normalized();
		Pending.Add({Anchor, AV::ToUU(LocalB.Position - NewRebase), AV::ToFQuat(RotB), AV::ToUU(LocalB.Velocity), AV::ToFVector(OmegaB)});
	}

	const FName FromId = ActiveFrameId;
	LastHandoffRealTime = FPlatformTime::Seconds();
	ActiveFrameId = ToFrame;
	ActiveState = Target;
	Rebase.RebaseOrigin = NewRebase;

	for (const FPending& P : Pending)
	{
		P.Anchor->ApplyEngineState(P.Pos, P.Rot, P.Vel, P.AngVel);
	}
	for (UAVFrameAnchorComponent* Anchor : Returning)
	{
		// Body-local pose kept since it left; frame-local axes are this frame's engine axes.
		Anchor->Return(FrameLocalToEngine(Anchor->GetBodyLocalPosition()), AV::ToFQuat(Anchor->GetBodyLocalRotation()));
		UE_LOG(LogAetherVoxel, Log, TEXT("Frames: %s is back on %s where it stood."), *Anchor->GetOwner()->GetName(), *ToFrame.ToString());
	}

	UE_LOG(LogAetherVoxel, Log, TEXT("Frame handoff %s -> %s at t=%.3f (%d anchors moved, %d left behind, %d back)"), *FromId.ToString(), *ToFrame.ToString(),
		CurrentTime, Pending.Num(), LeftBehind, Returning.Num());

	if (UAVEventBus* Bus = GetWorld()->GetSubsystem<UAVEventBus>())
	{
		FAVFrameHandoffEvent E;
		E.FromFrame = FromId;
		E.ToFrame = ToFrame;
		E.UniversalTime = CurrentTime;
		Bus->Publish(E);
	}
	return true;
}

void UAVFrameSubsystem::MaybeRebase()
{
	const UAVFrameAnchorComponent* Focus = GetFocus();
	if (!Focus || !Focus->GetOwner())
	{
		return;
	}
	const AV::DVec3 FocusEngineM = AV::ToMetres(Focus->GetOwner()->GetActorLocation());
	const AV::DVec3 Shift = AV::ComputeRebaseShift(FocusEngineM, CVarRebaseThreshold.GetValueOnGameThread(), CVarRebaseSnap.GetValueOnGameThread());
	if (Shift.LengthSquared() > 0.0)
	{
		ShiftWorld(Shift);
	}
}

void UAVFrameSubsystem::ShiftWorld(const AV::DVec3& ShiftM)
{
	UWorld* World = GetWorld();
	const FVector ShiftUU = AV::ToUU(ShiftM);

	// UE 5.8 has no public UWorld::ApplyWorldOffset. SetNewWorldOrigin does the same work
	// (render scene, physics, every visible level, navigation, actorless components) and moves
	// everything by (OldOrigin - NewOrigin) = -Shift. Shifts are snapped to whole metres, so the
	// integer-cm origin is exact. We still track the true origin ourselves in doubles, because
	// UWorld::OriginLocation is int32 cm and saturates at about +/-21,000 km from the start.
	// Interplanetary trips accumulate far more than that, so when the next origin would not fit we
	// re-zero UWorld's bookkeeping first (nothing moves: only the integer label changes; nothing in
	// AetherVoxel reads OriginLocation), and a single shift larger than the int32 range (a long
	// cruise frame) is applied in several steps.
	constexpr int64 StepLimitCm = 1000000000; // 10,000 km
	const int64 SX = FMath::RoundToInt64(ShiftUU.X), SY = FMath::RoundToInt64(ShiftUU.Y), SZ = FMath::RoundToInt64(ShiftUU.Z);
	const int64 MaxAbs = FMath::Max3(FMath::Abs(SX), FMath::Abs(SY), FMath::Abs(SZ));
	const int32 Steps = int32(FMath::Max<int64>(1, (MaxAbs + StepLimitCm - 1) / StepLimitCm));
	int64 DoneX = 0, DoneY = 0, DoneZ = 0;
	for (int32 Step = 1; Step <= Steps; ++Step)
	{
		const int64 TX = SX * Step / Steps, TY = SY * Step / Steps, TZ = SZ * Step / Steps;
		const FIntVector Old = World->OriginLocation;
		const int64 Lim = int64(MAX_int32) - StepLimitCm;
		if (FMath::Abs(int64(Old.X)) > Lim || FMath::Abs(int64(Old.Y)) > Lim || FMath::Abs(int64(Old.Z)) > Lim)
		{
			World->OriginLocation = FIntVector::ZeroValue;
			World->RequestedOriginLocation = FIntVector::ZeroValue;
			UE_LOG(LogAetherVoxel, Log, TEXT("Engine origin label re-zeroed (true origin is tracked in doubles)."));
		}
		const FIntVector Base = World->OriginLocation;
		const FIntVector Next(int32(Base.X + (TX - DoneX)), int32(Base.Y + (TY - DoneY)), int32(Base.Z + (TZ - DoneZ)));
		if (!World->SetNewWorldOrigin(Next))
		{
			// A streaming level is mid-add; MaybeRebase runs again next frame for the rest.
			break;
		}
		DoneX = TX; DoneY = TY; DoneZ = TZ;
	}
	if (DoneX == 0 && DoneY == 0 && DoneZ == 0 && MaxAbs > 0)
	{
		return;
	}
	const AV::DVec3 Applied{double(DoneX) * AV::UUToMetres, double(DoneY) * AV::UUToMetres, double(DoneZ) * AV::UUToMetres};
	const FVector AppliedUU{double(DoneX), double(DoneY), double(DoneZ)};
	AV::ApplyRebase(Rebase, Applied);

	int32 Refreshed = 0;
	if (CVarRefreshLightsOnRebase.GetValueOnGameThread() != 0)
	{
		// Rebases are rare (every 20 km of travel) and local lights few, so a full re-register is cheap.
		for (TObjectIterator<ULocalLightComponent> It; It; ++It)
		{
			if (It->GetWorld() == World && It->IsRegistered())
			{
				It->MarkRenderStateDirty();
				++Refreshed;
			}
		}
	}
	UE_LOG(LogAetherVoxel, Verbose, TEXT("Origin shift %.0f, %.0f, %.0f m (%d local lights re-registered)."), Applied.X, Applied.Y, Applied.Z, Refreshed);

	if (UAVEventBus* Bus = GetWorld()->GetSubsystem<UAVEventBus>())
	{
		FAVOriginRebasedEvent E;
		E.ShiftUU = AppliedUU;
		E.NewRebaseOriginUU = AV::ToUU(Rebase.RebaseOrigin);
		Bus->Publish(E);
	}
}

UAVFrameSubsystem* UAVFrameSubsystem::Get(const UObject* WorldContext)
{
	const UWorld* World = GEngine ? GEngine->GetWorldFromContextObject(WorldContext, EGetWorldErrorMode::ReturnNull) : nullptr;
	return World ? World->GetSubsystem<UAVFrameSubsystem>() : nullptr;
}
