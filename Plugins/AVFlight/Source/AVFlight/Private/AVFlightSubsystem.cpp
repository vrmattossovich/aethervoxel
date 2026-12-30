// Copyright AetherVoxel. All rights reserved.

#include "AVFlightSubsystem.h"
#include "AVAircraft.h"
#include "AVRocket.h"
#include "AVSaucer.h"
#include "AVAircraftSpec.h"
#include "AVFlightModule.h"
#include "AVNaniteTwins.h"
#include "AVFlightMovementComponent.h"
#include "AVCoreConversions.h"
#include "Contracts/AVEnvironmentQuery.h"
#include "Contracts/AVInteractable.h"
#include "Contracts/AVPlanetSurface.h"
#include "Debug/AVDebugSubsystem.h"
#include "Events/AVCoreEvents.h"
#include "Frames/AVFrameAnchorComponent.h"
#include "Frames/AVFrameSubsystem.h"
#include "Pure/AVFlightSpawnPlanner.h"
#include "Services/AVServiceRegistry.h"
#include "Services/AVStartHoldSubsystem.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Engine/AssetManager.h"
#include "Engine/Engine.h"
#include "Engine/StaticMesh.h"
#include "Engine/StreamableManager.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "GameFramework/Pawn.h"
#include "GameFramework/PlayerController.h"
#include "HAL/IConsoleManager.h"
#include "HAL/PlatformTime.h"
#include "Materials/MaterialInterface.h"
#include "Misc/PackageName.h"
#include "UObject/UnrealType.h"
#include "Async/ParallelFor.h"
#include <atomic>
#include <vector>

static TAutoConsoleVariable<int32> CVarFlightAutoSpawn(
	TEXT("AV.Flight.AutoSpawn"), 1,
	TEXT("1 = spawn an aircraft next to the player once the terrain under them has collision."));

static TAutoConsoleVariable<FString> CVarFlightAircraftClass(
	TEXT("AV.Flight.AircraftClass"), TEXT("/Game/AVFlight/BP_AVAircraft.BP_AVAircraft_C"),
	TEXT("Aircraft class to spawn. Falls back to the native AAVAircraft if it does not load."));

static FAutoConsoleCommandWithWorld GAVFlightSpawnCmd(
	TEXT("AV.Flight.Spawn"),
	TEXT("Spawn (or move) the aircraft next to the player."),
	FConsoleCommandWithWorldDelegate::CreateLambda([](UWorld* World)
	{
		if (UAVFlightSubsystem* Flight = UAVFlightSubsystem::Get(World))
		{
			if (!Flight->SpawnNearPlayer())
			{
				UE_LOG(LogAVFlight, Warning, TEXT("AV.Flight.Spawn: no player pawn, or no flat, clear ground near the player yet."));
			}
		}
	}));

static FAutoConsoleCommandWithWorldAndArgs GAVFlightRunCheckCmd(
	TEXT("AV.Flight.RunCheck"),
	TEXT("AV.Flight.RunCheck [length m, default 400]: log the trees and rocks near the run ahead of the nearest aircraft, from the scatter and as rendered."),
	FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
	{
		UAVFlightSubsystem* Flight = UAVFlightSubsystem::Get(World);
		const AAVAircraft* Aircraft = Flight ? Flight->FindNearestAircraft() : nullptr;
		if (!Aircraft)
		{
			UE_LOG(LogAVFlight, Warning, TEXT("AV.Flight.RunCheck: no aircraft."));
			return;
		}
		Flight->LogRunCheck(*Aircraft, Args.Num() > 0 ? FMath::Max(50.0, FCString::Atod(*Args[0])) : 400.0);
	}));

static FAutoConsoleCommandWithWorld GAVFlightRepairCmd(
	TEXT("AV.Flight.Repair"),
	TEXT("Clear a crash, refuel and stand the nearest aircraft upright."),
	FConsoleCommandWithWorldDelegate::CreateLambda([](UWorld* World)
	{
		if (UAVFlightSubsystem* Flight = UAVFlightSubsystem::Get(World))
		{
			if (AAVAircraft* Aircraft = Flight->FindNearestAircraft())
			{
				Aircraft->Repair();
			}
		}
	}));

static FAutoConsoleCommandWithWorld GAVFlightBoardCmd(
	TEXT("AV.Flight.Board"),
	TEXT("Board the nearest aircraft from wherever the player stands (tests, soak runs)."),
	FConsoleCommandWithWorldDelegate::CreateLambda([](UWorld* World)
	{
		UAVFlightSubsystem* Flight = UAVFlightSubsystem::Get(World);
		AAVAircraft* Aircraft = Flight ? Flight->FindNearestAircraft() : nullptr;
		APlayerController* PC = World ? World->GetFirstPlayerController() : nullptr;
		APawn* Pawn = PC ? PC->GetPawn() : nullptr;
		if (!Aircraft || !Pawn || Pawn == Aircraft)
		{
			UE_LOG(LogAVFlight, Warning, TEXT("AV.Flight.Board: needs a walking player and an aircraft (AV.Flight.Spawn)."));
			return;
		}
		if (!IAVInteractable::Execute_CanInteract(Aircraft, Pawn))
		{
			UE_LOG(LogAVFlight, Warning, TEXT("AV.Flight.Board: %s cannot be boarded now."), *Aircraft->GetName());
			return;
		}
		IAVInteractable::Execute_Interact(Aircraft, Pawn, EAVInteractionPhase::Pressed);
		UE_LOG(LogAVFlight, Log, TEXT("AV.Flight.Board: %s %s."), *Aircraft->GetName(), Aircraft->IsOccupied() ? TEXT("boarded") : TEXT("refused"));
	}));

static FAutoConsoleCommandWithWorldAndArgs GAVFlightInputCmd(
	TEXT("AV.Flight.Input"),
	TEXT("AV.Flight.Input <Throttle 0..1> <Rudder -1..1> <Brake 0..1> <Seconds> [Pitch -1..1, + = nose up] [Roll -1..1, + = right]: scripted pilot input for the boarded aircraft (no keyboard needed)."),
	FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
	{
		UAVFlightSubsystem* Flight = UAVFlightSubsystem::Get(World);
		AAVAircraft* Aircraft = Flight ? Flight->FindNearestAircraft() : nullptr;
		if (!Aircraft || !Aircraft->IsOccupied() || Args.Num() < 4)
		{
			UE_LOG(LogAVFlight, Warning, TEXT("AV.Flight.Input <Throttle> <Rudder> <Brake> <Seconds>: needs a boarded aircraft (AV.Flight.Spawn, AV.Flight.Board)."));
			return;
		}
		Aircraft->SetScriptedInput(FCString::Atof(*Args[0]), FCString::Atof(*Args[1]), FCString::Atof(*Args[2]), FCString::Atof(*Args[3]),
			Args.Num() > 4 ? FCString::Atof(*Args[4]) : 0.0f, Args.Num() > 5 ? FCString::Atof(*Args[5]) : 0.0f);
		UE_LOG(LogAVFlight, Log, TEXT("AV.Flight.Input: throttle %s rudder %s brake %s for %s s."), *Args[0], *Args[1], *Args[2], *Args[3]);
	}));

static FAutoConsoleCommandWithWorld GAVFlightExitCmd(
	TEXT("AV.Flight.Exit"),
	TEXT("Leave the boarded aircraft (as the exit key)."),
	FConsoleCommandWithWorldDelegate::CreateLambda([](UWorld* World)
	{
		UAVFlightSubsystem* Flight = UAVFlightSubsystem::Get(World);
		AAVAircraft* Aircraft = Flight ? Flight->FindNearestAircraft() : nullptr;
		if (!Aircraft || !Aircraft->IsOccupied() || !Aircraft->ExitAircraft(false))
		{
			UE_LOG(LogAVFlight, Warning, TEXT("AV.Flight.Exit: no boarded aircraft, or it cannot be left now (moving?)."));
		}
	}));

static FAutoConsoleCommandWithWorldAndArgs GAVFlightLookCmd(
	TEXT("AV.Flight.Look"),
	TEXT("AV.Flight.Look <Wet> <Frost> <Snow> <Dust>: force the weather layers on the nearest aircraft, each 0..1 (-1 or left out = back to the weather's own)."),
	FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
	{
		UAVFlightSubsystem* Flight = UAVFlightSubsystem::Get(World);
		if (AAVAircraft* Aircraft = Flight ? Flight->FindNearestAircraft() : nullptr)
		{
			auto Arg = [&Args](int32 I) { return Args.IsValidIndex(I) ? FMath::Min(FCString::Atof(*Args[I]), 1.0f) : -1.0f; };
			Aircraft->SetLookOverride(Arg(0), Arg(1), Arg(2), Arg(3));
			UE_LOG(LogAVFlight, Log, TEXT("AV.Flight.Look: wet %.2f frost %.2f snow %.2f dust %.2f on %s."), Arg(0), Arg(1), Arg(2), Arg(3), *Aircraft->GetName());
		}
	}));

UAVFlightSubsystem* UAVFlightSubsystem::Get(const UObject* WorldContext)
{
	const UWorld* World = GEngine ? GEngine->GetWorldFromContextObject(WorldContext, EGetWorldErrorMode::ReturnNull) : nullptr;
	return World ? World->GetSubsystem<UAVFlightSubsystem>() : nullptr;
}

bool UAVFlightSubsystem::DoesSupportWorldType(const EWorldType::Type WorldType) const
{
	return WorldType == EWorldType::Game || WorldType == EWorldType::PIE;
}

TStatId UAVFlightSubsystem::GetStatId() const
{
	RETURN_QUICK_DECLARE_CYCLE_STAT(UAVFlightSubsystem, STATGROUP_Tickables);
}

UClass* UAVFlightSubsystem::ResolveAircraftClass() const
{
	const FString Path = CVarFlightAircraftClass.GetValueOnGameThread();
	if (!Path.IsEmpty())
	{
		if (UClass* Cls = LoadClass<AAVAircraft>(nullptr, *Path, nullptr, LOAD_Quiet | LOAD_NoWarn))
		{
			return Cls;
		}
	}
	return AAVAircraft::StaticClass();
}

AAVAircraft* UAVFlightSubsystem::FindNearestAircraft() const
{
	const APlayerController* PC = GetWorld()->GetFirstPlayerController();
	const FVector From = PC && PC->GetPawn() ? PC->GetPawn()->GetActorLocation() : FVector::ZeroVector;
	AAVAircraft* Best = nullptr;
	double BestD = TNumericLimits<double>::Max();
	for (TActorIterator<AAVAircraft> It(GetWorld()); It; ++It)
	{
		if (It->GetFrameAnchor() && It->GetFrameAnchor()->IsAway())
		{
			continue; // parked on another body
		}
		const double D = FVector::DistSquared(From, It->GetActorLocation());
		if (D < BestD)
		{
			BestD = D;
			Best = *It;
		}
	}
	return Best;
}


// --- Background site search --------------------------------------------------------------------

/** Everything the worker needs, captured on the game thread. Frame-local metres throughout. */
struct FAVSpawnPlanInput
{
	const IAVPlanetSurface* Surface = nullptr;
	FName BodyId;
	double MeanRadius = 0.0;
	AV::DVec3 Origin;            // the player, frame-local
	AV::DVec3 Up, Right, Forward;
	AV::Flight::AircraftSpec Aircraft;
	double Gravity = 9.81, Density = 1.225, Temperature = 288.15;
	AV::DVec3 Wind;              // mean wind around the player, m/s
	double Gust = 0.0;           // RMS spread of the samples around that mean, m/s
};

struct FAVSpawnSite
{
	AV::DVec3 Ground;  // frame-local point on the analytic ground
	AV::DVec3 Up;      // local vertical there
	AV::DVec3 Heading; // take-off direction, tangent
	double Distance = 0.0;
};

struct FAVSpawnPlanResult
{
	TArray<FAVSpawnSite> Sites;
	FString Summary;     // for the log and the overlay
};

struct FAVSpawnPlanJob
{
	FAVSpawnPlanInput Input;
	FAVSpawnPlanResult Result;
	std::atomic<bool> bCancel{false};
	std::atomic<bool> bDone{false};
};

namespace AVFlightSpawnSearch
{
	/** Footprint radius at wing height per kind, metres at scale 1 (0 = not an obstacle). */
	double FootprintRadius(EAVVegetationKind Kind)
	{
		switch (Kind)
		{
		case EAVVegetationKind::Tree: return 3.0;
		case EAVVegetationKind::Shrub: return 1.0;
		case EAVVegetationKind::Rock: return 1.1;
		case EAVVegetationKind::Cactus: return 0.5;
		case EAVVegetationKind::Crystal: return 0.5;
		default: return 0.0; // grass, flowers, fungus, coral, kelp: roll through or under water
		}
	}

	int32 CubeFace(const AV::DVec3& D)
	{
		const double AX = FMath::Abs(D.X), AY = FMath::Abs(D.Y), AZ = FMath::Abs(D.Z);
		if (AX >= AY && AX >= AZ) { return D.X < 0.0 ? 1 : 0; }
		if (AY >= AZ) { return D.Y < 0.0 ? 3 : 2; }
		return D.Z < 0.0 ? 5 : 4;
	}

	/** Scatter tiles of the tangent plane. Tiles are aligned on the player, so a wider pass only adds a ring. */
	class FObstacleSource
	{
	public:
		explicit FObstacleSource(const FAVSpawnPlanInput& InInput) : In(InInput)
		{
			const TConstArrayView<FAVVegetationType> Types = In.Surface->GetVegetationTypes();
			Radii.Reserve(Types.Num());
			for (const FAVVegetationType& T : Types)
			{
				Radii.Add(T.bAquatic ? 0.0 : FootprintRadius(T.Kind));
			}
		}

		AV::DVec3 Direction(double X, double Y) const { return (In.Origin + In.Right * X + In.Forward * Y).Normalized(); }

		/** Stamp every obstacle within +-HalfExtent not stamped by an earlier call. False if cancelled. */
		bool Fill(AV::Flight::Spawn::ClearanceMap& Map, double HalfExtent, const std::atomic<bool>& bCancel)
		{
			const int32 Tiles = FMath::CeilToInt32(HalfExtent / TileSize);
			// Scatter the tiles this pass adds, in parallel (the contract is thread-safe; each tile
			// is independent). Kanpeki round 3: 900 tiles one after another took 9.5 s.
			TArray<FIntPoint> Missing;
			for (int32 J = -Tiles; J < Tiles; ++J)
			{
				for (int32 I = -Tiles; I < Tiles; ++I)
				{
					if (!Done.Contains(FIntPoint(I, J)))
					{
						Missing.Add(FIntPoint(I, J));
					}
				}
			}
			TArray<TArray<AV::Flight::Spawn::Obstacle>> Scatters;
			Scatters.SetNum(Missing.Num());
			ParallelFor(Missing.Num(), [this, &Missing, &Scatters, &bCancel](int32 K)
			{
				if (!bCancel.load(std::memory_order_relaxed))
				{
					Scatters[K] = ScatterTile(Missing[K].X, Missing[K].Y);
				}
			});
			if (bCancel.load())
			{
				return false;
			}
			// Stamp only the new tiles: the map is sized for the widest pass up front, and each
			// pass's extent keeps its corridors well inside what has been stamped so far.
			for (int32 K = 0; K < Missing.Num(); ++K)
			{
				const int32 I = Missing[K].X, J = Missing[K].Y;
				Done.Add(Missing[K]);
				for (const AV::Flight::Spawn::Obstacle& O : Scatters[K])
				{
					if (O.Radius < 0.0)
					{
						// Marker: this tile crosses a cube-face edge and was only partly scattered.
						Map.BlockRect(I * TileSize, J * TileSize, (I + 1) * TileSize, (J + 1) * TileSize);
					}
					else
					{
						Map.AddObstacle(O);
					}
				}
			}
			return true;
		}

		int32 NumScattered() const { return Scattered.load(); }

		/**
		 * Re-check a planned run against the scatter at Lod (0 = everything the nearest chunks
		 * show): obstacles whose footprint reaches into the corridor. Kanpeki (PR 19): a lone tree
		 * stood on the centreline of a run the planner called clear, so every site is verified
		 * before the aircraft is placed, and what is found is logged.
		 */
		int32 CountBlockers(const AV::Flight::Spawn::Site& S, const AV::Flight::Spawn::PlannerSpec& Spec, int32 Lod, FString& Detail,
			TArray<AV::Flight::Spawn::Obstacle>* OutObstacles = nullptr) const
		{
			const double Dx = FMath::Sin(S.Heading), Dy = FMath::Cos(S.Heading);
			const double Nx = Dy, Ny = -Dx; // right of the run
			const double Half = Spec.HalfWidth + 4.0;
			const TConstArrayView<FAVVegetationType> Types = In.Surface->GetVegetationTypes();
			int32 Blockers = 0;
			constexpr double Segment = 64.0;
			for (double A0 = -Spec.Behind; A0 < S.ClearRun; A0 += Segment)
			{
				const double A1 = FMath::Min(A0 + Segment, S.ClearRun);
				auto At = [&](double Along, double Lat) { return Direction(S.X + Dx * Along + Nx * Lat, S.Y + Dy * Along + Ny * Lat); };
				AV::DVec3 C[4] = {At(A0, -Half), At(A0, Half), At(A1, Half), At(A1, -Half)};
				if (AV::Dot(AV::Cross(C[0], C[1]), C[2]) < 0.0)
				{
					Swap(C[1], C[3]);
				}
				const int32 Face = CubeFace((C[0] + C[1] + C[2] + C[3]).Normalized());
				if (CubeFace(C[0]) != Face || CubeFace(C[1]) != Face || CubeFace(C[2]) != Face || CubeFace(C[3]) != Face)
				{
					Detail += FString::Printf(TEXT(" [%.0f-%.0f m crosses a cube face: unchecked]"), A0, A1);
					continue;
				}
				const FVector3d Corners[4] = {FVector3d(C[0].X, C[0].Y, C[0].Z), FVector3d(C[1].X, C[1].Y, C[1].Z),
					FVector3d(C[2].X, C[2].Y, C[2].Z), FVector3d(C[3].X, C[3].Y, C[3].Z)};
				TArray<FAVScatterInstance> Instances;
				In.Surface->ScatterVegetation(Corners, Lod, Instances);
				for (const FAVScatterInstance& Inst : Instances)
				{
					const double Radius = Radii.IsValidIndex(Inst.Type) ? Radii[Inst.Type] * FMath::Max(0.3, double(Inst.Scale)) : 0.0;
					if (Radius <= 0.0)
					{
						continue;
					}
					const AV::DVec3 Rel = AV::DVec3{Inst.Position.X, Inst.Position.Y, Inst.Position.Z} - In.Origin;
					const double X = AV::Dot(Rel, In.Right) - S.X, Y = AV::Dot(Rel, In.Forward) - S.Y;
					const double Along = X * Dx + Y * Dy, Lat = X * Nx + Y * Ny;
					if (Along < A0 || Along >= A1 || FMath::Abs(Lat) >= Spec.HalfWidth + Radius)
					{
						continue;
					}
					++Blockers;
					if (OutObstacles)
					{
						OutObstacles->Add({X + S.X, Y + S.Y, Radius});
					}
					if (Blockers <= 4)
					{
						const FName Name = Types.IsValidIndex(Inst.Type) ? Types[Inst.Type].Name : NAME_None;
						Detail += FString::Printf(TEXT(" [%s r %.1f m at %.0f m along, %+.1f m off the line]"), *Name.ToString(), Radius, Along, Lat);
					}
				}
			}
			return Blockers;
		}

	private:
		TArray<AV::Flight::Spawn::Obstacle> ScatterTile(int32 I, int32 J) const
		{
			TArray<AV::Flight::Spawn::Obstacle> Out;
			const double X0 = I * TileSize, Y0 = J * TileSize;
			AV::DVec3 C[4] = {Direction(X0, Y0), Direction(X0 + TileSize, Y0), Direction(X0 + TileSize, Y0 + TileSize), Direction(X0, Y0 + TileSize)};
			// The contract wants counter-clockwise seen from outside: inside means Dot(Ck x Ck+1, d) >= 0.
			if (AV::Dot(AV::Cross(C[0], C[1]), C[2]) < 0.0)
			{
				Swap(C[1], C[3]);
			}
			const int32 Face = CubeFace((C[0] + C[1] + C[2] + C[3]).Normalized());
			for (const AV::DVec3& D : C)
			{
				if (CubeFace(D) != Face)
				{
					Out.Add({0.0, 0.0, -1.0});
					return Out;
				}
			}
			const FVector3d Corners[4] = {
				FVector3d(C[0].X, C[0].Y, C[0].Z), FVector3d(C[1].X, C[1].Y, C[1].Z),
				FVector3d(C[2].X, C[2].Y, C[2].Z), FVector3d(C[3].X, C[3].Y, C[3].Z)};
			TArray<FAVScatterInstance> Instances;
			In.Surface->ScatterVegetation(Corners, ScatterLod, Instances);
			Scattered.fetch_add(Instances.Num(), std::memory_order_relaxed);
			for (const FAVScatterInstance& Inst : Instances)
			{
				const double Radius = Radii.IsValidIndex(Inst.Type) ? Radii[Inst.Type] : 0.0;
				if (Radius <= 0.0)
				{
					continue;
				}
				const AV::DVec3 Rel = AV::DVec3{Inst.Position.X, Inst.Position.Y, Inst.Position.Z} - In.Origin;
				Out.Add({AV::Dot(Rel, In.Right), AV::Dot(Rel, In.Forward), Radius * FMath::Max(0.3, double(Inst.Scale))});
			}
			return Out;
		}

		static constexpr double TileSize = 128.0;
		static constexpr int32 ScatterLod = 2; // skips the grass pass; trees, shrubs, rocks all scatter here
		const FAVSpawnPlanInput& In;
		TArray<double> Radii;
		TSet<FIntPoint> Done; // tiles already stamped
		mutable std::atomic<int32> Scattered{0};
	};

	void Run(FAVSpawnPlanJob& Job)
	{
		using namespace AV::Flight::Spawn;
		const FAVSpawnPlanInput& In = Job.Input;
		const double T0 = FPlatformTime::Seconds();

		// 1. How long a field this aircraft needs here, on each heading in this wind.
		PlannerSpec Spec;
		const TakeoffEstimate Takeoff = SizeRuns(Spec, In.Aircraft, In.Gravity, In.Density, In.Temperature,
			AV::Dot(In.Wind, In.Right), AV::Dot(In.Wind, In.Forward), In.Gust);
		Spec.HalfWidth = In.Aircraft.Span * 0.5 + 4.5; // room for a crosswind skid just before lift-off

		FObstacleSource Source(In);
		auto Ground = [&In, &Source](double X, double Y, GroundPoint& G)
		{
			const AV::DVec3 D = Source.Direction(X, Y);
			const FAVSurfacePoint P = In.Surface->QuerySurface(FVector3d(D.X, D.Y, D.Z), 0);
			G.bValid = true;
			G.bWater = P.bUnderwater;
			G.Height = P.Height;
			G.SlopeDegrees = P.SlopeDegrees;
		};

		struct FPass { double MaxDistance; bool bRelaxed; const TCHAR* Name; };
		// Widen in steps: tiles are cached, so each pass only scatters its new ring of ground.
		const FPass Passes[] = {{600.0, false, TEXT("within 600 m")}, {1000.0, false, TEXT("within 1 km")},
			{1500.0, false, TEXT("within 1.5 km")}, {1500.0, true, TEXT("within 1.5 km, roll-only run")}};
		std::vector<Site> Sites;
		PlanStats Stats;
		const TCHAR* Used = nullptr;
		// One raster for the widest pass; each pass stamps only its new tiles. A pass reaches at
		// most MaxDistance + LongestRun + Behind, 2 half-widths + 12 m short of its stamped extent,
		// so obstacles not stamped yet can never make one of its corridors look clear.
		const double HalfWidth = Spec.HalfWidth;
		auto ExtentFor = [&Spec, HalfWidth](double MaxDistance) { return MaxDistance + Spec.LongestRun() + 2.0 * HalfWidth + 20.0; };
		const double MaxExtent = ExtentFor(Passes[UE_ARRAY_COUNT(Passes) - 1].MaxDistance);
		ClearanceMap Map;
		Map.Reset(MaxExtent, FMath::Max(2.0, MaxExtent / 900.0));
		Map.AddObstacle({0.0, 0.0, 3.0}); // keep the take-off run off the player
		double MapExtent = -1.0;
		// Verify every site against the full-detail scatter; drop any with something on its run.
		FString Rejected;
		int32 NumRejected = 0;
		auto VerifySites = [&](const PlannerSpec& P)
		{
			for (int32 I = int32(Sites.size()) - 1; I >= 0 && !Job.bCancel.load(); --I)
			{
				FString Detail0, Detail2;
				TArray<Obstacle> Found;
				const int32 At0 = Source.CountBlockers(Sites[size_t(I)], P, 0, Detail0, &Found);
				if (At0 > 0)
				{
					// Tells a planner miss at its own scatter LOD (raster/corridor maths) from one only
					// the finest scatter shows (a type that is filtered out at coarser LODs).
					const int32 At2 = Source.CountBlockers(Sites[size_t(I)], P, 2, Detail2);
					Rejected += FString::Printf(TEXT("\n  site %.0f m away, heading %.0f deg: %d obstacle(s) on the run at LOD 0, %d at LOD 2:%s"),
						Sites[size_t(I)].Distance, FMath::RadiansToDegrees(Sites[size_t(I)].Heading), At0, At2, *Detail0);
					Sites.erase(Sites.begin() + I);
					++NumRejected;
					for (const Obstacle& O : Found)
					{
						Map.AddObstacle(O); // real obstacles: the next plan steers clear of them
					}
				}
			}
		};

		for (const FPass& Pass : Passes)
		{
			PlannerSpec P = Spec;
			P.MaxDistance = Pass.MaxDistance;
			if (Pass.bRelaxed)
			{
				P.ClearRun = Spec.GroundRun;
				P.TailClearRun = Spec.TailGroundRun;
			}
			const double Extent = ExtentFor(Pass.MaxDistance);
			if (Extent > MapExtent)
			{
				if (!Source.Fill(Map, Extent, Job.bCancel))
				{
					return;
				}
				MapExtent = Extent;
			}
			// Plan, verify, and re-plan around whatever the check found (a few rounds at most).
			for (int32 Round = 0; Round < 4 && Sites.empty() && !Job.bCancel.load(); ++Round)
			{
				Stats = PlanStats();
				const int32 RejectedBefore = NumRejected;
				Plan(Map, P, 0.0, Ground, Sites, &Stats);
				VerifySites(P);
				if (NumRejected == RejectedBefore)
				{
					break; // nothing rejected: the plan stands (or found nothing)
				}
			}
			if (!Sites.empty())
			{
				Used = Pass.Name;
				Spec = P;
				break;
			}
			if (Job.bCancel.load())
			{
				return;
			}
		}

		if (NumRejected > 0)
		{
			UE_LOG(LogAVFlight, Warning, TEXT("Spawn search: %d planned site(s) failed the full-detail check:%s"), NumRejected, *Rejected);
		}

		for (const Site& S : Sites)
		{
			FAVSpawnSite& Out = Job.Result.Sites.AddDefaulted_GetRef();
			const AV::DVec3 Dir = Source.Direction(S.X, S.Y);
			Out.Up = Dir;
			Out.Ground = Dir * (In.MeanRadius + S.Height);
			const AV::DVec3 Flat = In.Forward * FMath::Cos(S.Heading) + In.Right * FMath::Sin(S.Heading);
			Out.Heading = (Flat - Dir * AV::Dot(Flat, Dir)).Normalized();
			Out.Distance = S.Distance;
		}
		const double Ms = (FPlatformTime::Seconds() - T0) * 1000.0;
		Job.Result.Summary = Used
			? FString::Printf(TEXT("site %.0f m away %s: %.0f m clear of trees, %.0f m rollable (still-air take-off here: %.0f m roll, %.0f m to 15 m; wind %.1f m/s, gusts %.1f, tailwind allowed for %.1f); %d obstacles scattered, %d ground queries, %.0f ms"),
				Sites.front().Distance, Used, Sites.front().ClearRun, Sites.front().GroundRun, Takeoff.GroundRoll, Takeoff.Over15m,
				In.Wind.Length(), In.Gust, Sites.front().Tailwind, Source.NumScattered(), Stats.GroundQueries, Ms)
			: FString::Printf(TEXT("no clear take-off run within 1.5 km (longest obstacle-free run %.0f m of %.0f m needed); %d obstacles scattered, %.0f ms"),
				Stats.BestClearRun, Spec.ClearRun, Source.NumScattered(), Ms);
		Job.Result.Summary += FString::Printf(TEXT("; full-detail run check rejected %d site(s)"), NumRejected);
	}
} // namespace AVFlightSpawnSearch

void UAVFlightSubsystem::Initialize(FSubsystemCollectionBase& Collection)
{
	Super::Initialize(Collection);
	Collection.InitializeDependency<UAVFrameSubsystem>();
	Collection.InitializeDependency<UAVServiceRegistry>();
	Collection.InitializeDependency<UAVEventBus>();
	Collection.InitializeDependency<UAVDebugSubsystem>();
}

void UAVFlightSubsystem::OnWorldBeginPlay(UWorld& InWorld)
{
	Super::OnWorldBeginPlay(InWorld);
	if (InWorld.IsGameWorld())
	{
		// About 60, 45 and 35 ms on workers, so spawning only uploads.
		AAVAircraft::PrewarmGeometry();
		AAVSaucer::PrewarmGeometry();
		AAVRocket::PrewarmGeometry();
		PreloadCraft();
	}
	if (UAVEventBus* Bus = UAVEventBus::Get(this))
	{
		// The search reads the surface through a raw pointer on a worker: stop it before the
		// surface can go, and drop it when the player changes body.
		ServiceHandle = Bus->Subscribe<FAVServiceChangedEvent>([this](const FAVServiceChangedEvent& E)
		{
			if (E.Interface == UAVPlanetSurface::StaticClass())
			{
				CancelPlan();
			}
		});
		HandoffHandle = Bus->Subscribe<FAVFrameHandoffEvent>([this](const FAVFrameHandoffEvent&) { CancelPlan(); });
	}
	if (UAVDebugSubsystem* Debug = InWorld.GetSubsystem<UAVDebugSubsystem>())
	{
		OverlayHandle = Debug->OnCollectOverlayLines.AddUObject(this, &UAVFlightSubsystem::CollectOverlay);
	}
}

void UAVFlightSubsystem::PreloadCraft()
{
	TArray<FSoftObjectPath> Paths;
	UAVNaniteTwins::FindBaked(Paths);
	const int32 Parts = Paths.Num();
	// The materials are soft pointers on the classes. Setup scripts make them, so any may be missing.
	for (const UClass* Class : {AAVAircraft::StaticClass(), AAVSaucer::StaticClass(), AAVRocket::StaticClass()})
	{
		for (TFieldIterator<FSoftObjectProperty> It(Class); It; ++It)
		{
			if (!It->PropertyClass || !It->PropertyClass->IsChildOf(UMaterialInterface::StaticClass()))
			{
				continue;
			}
			const FSoftObjectPath Path = It->GetPropertyValue_InContainer(Class->GetDefaultObject()).ToSoftObjectPath();
			if (!Path.IsNull() && FPackageName::DoesPackageExist(Path.GetLongPackageName()))
			{
				Paths.AddUnique(Path);
			}
		}
	}
	if (Paths.IsEmpty())
	{
		return;
	}
	const int32 Total = Paths.Num();
	const double T0 = FPlatformTime::Seconds();
	// Ahead of the plants' few hundred packages: the aircraft comes first of all.
	CraftAssets = UAssetManager::GetStreamableManager().RequestAsyncLoad(MoveTemp(Paths), FStreamableDelegate::CreateLambda([Total, Parts, T0]()
	{
		UE_LOG(LogAVFlight, Log, TEXT("Craft loaded ahead: %d parts and %d materials after %.1f s."), Parts, Total - Parts, FPlatformTime::Seconds() - T0);
	}), FStreamableManager::AsyncLoadHighPriority);
}

void UAVFlightSubsystem::Deinitialize()
{
	CancelPlan();
	CraftAssets.Reset();
	if (UAVEventBus* Bus = UAVEventBus::Get(this))
	{
		Bus->Unsubscribe(ServiceHandle);
		Bus->Unsubscribe(HandoffHandle);
	}
	if (UAVDebugSubsystem* Debug = GetWorld() ? GetWorld()->GetSubsystem<UAVDebugSubsystem>() : nullptr)
	{
		Debug->OnCollectOverlayLines.Remove(OverlayHandle);
	}
	Super::Deinitialize();
}

void UAVFlightSubsystem::CancelPlan()
{
	if (PlanJob.IsValid())
	{
		PlanJob->bCancel.store(true);
		PlanTask.Wait(); // at most one scatter tile or one planner ring
		PlanJob.Reset();
		SpawnNote.Reset();
	}
}

bool UAVFlightSubsystem::StartPlan(const APawn& Pawn)
{
	UWorld* World = GetWorld();
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(World);
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(World);
	if (!Frames || !Registry)
	{
		return false;
	}
	const IAVPlanetSurface* Surface = Registry->Get<IAVPlanetSurface>(Frames->GetActiveFrameId());
	if (!Surface || !Surface->HasSolidSurface())
	{
		return false;
	}
	CancelPlan();

	TSharedPtr<FAVSpawnPlanJob, ESPMode::ThreadSafe> Job = MakeShared<FAVSpawnPlanJob, ESPMode::ThreadSafe>();
	FAVSpawnPlanInput& In = Job->Input;
	In.Surface = Surface;
	In.BodyId = Frames->GetActiveFrameId();
	In.MeanRadius = Surface->GetMeanRadius();
	In.Origin = Frames->EngineToFrameLocal(Pawn.GetActorLocation());
	In.Up = In.Origin.Normalized();
	if (const IAVEnvironmentQuery* Env = Registry->Get<IAVEnvironmentQuery>())
	{
		const FAVEnvironmentSample E = Env->QueryEnvironment(Pawn.GetActorLocation());
		if (!E.Gravity.IsNearlyZero())
		{
			In.Up = AV::ToDVec(-E.Gravity.GetSafeNormal()); // engine and frame-local axes coincide
			In.Gravity = E.Gravity.Size() * AV::UUToMetres; // cm/s² -> m/s²
		}
		In.Density = FMath::Max(0.0, E.AirDensity);
		In.Temperature = E.Temperature > 0.0 ? E.Temperature : 288.15;
	}
	FVector Fwd = FVector::VectorPlaneProject(Pawn.GetActorForwardVector(), AV::ToFVector(In.Up)).GetSafeNormal();
	if (Fwd.IsNearlyZero())
	{
		Fwd = FVector::VectorPlaneProject(FVector::ForwardVector, AV::ToFVector(In.Up)).GetSafeNormal();
	}
	In.Forward = AV::ToDVec(Fwd);
	In.Right = AV::Cross(In.Up, In.Forward).Normalized();
	if (const IAVEnvironmentQuery* Env = Registry->Get<IAVEnvironmentQuery>())
	{
		// One sample may sit in a lull. Turbulence cells are 50 to 150 m across, so a 300 m ring
		// around the player gives the mean wind and how far the gusts stray from it.
		constexpr int32 Ring = 8;
		AV::DVec3 Winds[Ring];
		for (int32 I = 0; I < Ring; ++I)
		{
			const double A = I * (UE_DOUBLE_PI * 2.0 / Ring);
			const AV::DVec3 At = In.Origin + (In.Right * FMath::Sin(A) + In.Forward * FMath::Cos(A)) * 300.0;
			const AV::DVec3 W = AV::ToMetres(Env->QueryEnvironment(Frames->FrameLocalToEngine(At)).Wind);
			Winds[I] = W - In.Up * AV::Dot(W, In.Up);
			In.Wind += Winds[I] * (1.0 / Ring);
		}
		double Square = 0.0;
		for (const AV::DVec3& W : Winds)
		{
			Square += (W - In.Wind).LengthSquared() / Ring;
		}
		In.Gust = FMath::Sqrt(Square * 0.5); // along any one heading
	}
	In.Aircraft = AV::Flight::MakeLightSportSpec(In.Gravity);
	if (const AAVAircraft* Cdo = GetDefault<AAVAircraft>(ResolveAircraftClass()))
	{
		if (Cdo->Spec)
		{
			In.Aircraft = Cdo->Spec->ToPure();
		}
	}

	PlanJob = Job;
	SpawnNote = TEXT("looking for a clear take-off run...");
	PlanTask = UE::Tasks::Launch(UE_SOURCE_LOCATION, [Job]()
	{
		AVFlightSpawnSearch::Run(*Job);
		Job->bDone.store(true, std::memory_order_release);
	});
	return true;
}

void UAVFlightSubsystem::FinishPlan()
{
	TSharedPtr<FAVSpawnPlanJob, ESPMode::ThreadSafe> Job = PlanJob;
	PlanJob.Reset();
	UWorld* World = GetWorld();
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(World);
	const APlayerController* PC = World ? World->GetFirstPlayerController() : nullptr;
	const APawn* Pawn = PC ? PC->GetPawn() : nullptr;
	if (!Job.IsValid() || !Frames || Frames->GetActiveFrameId() != Job->Input.BodyId || !Pawn || Pawn->IsA<AAVAircraft>())
	{
		SpawnNote.Reset();
		return;
	}
	UE_LOG(LogAVFlight, Log, TEXT("Spawn search: %s"), *Job->Result.Summary);

	FCollisionObjectQueryParams Objects;
	Objects.AddObjectTypesToQuery(ECC_WorldStatic);
	Objects.AddObjectTypesToQuery(ECC_WorldDynamic);
	FCollisionQueryParams Params(SCENE_QUERY_STAT(AVFlightSpawnVerify), false, Pawn);
	if (Spawned.IsValid())
	{
		Params.AddIgnoredActor(Spawned.Get());
	}
	const double RestUU = (AV::Flight::RestingHeight(Job->Input.Aircraft, Job->Input.Gravity) + 0.3) * AV::MetresToUU;

	for (const FAVSpawnSite& Site : Job->Result.Sites)
	{
		const FVector Up = AV::ToFVector(Site.Up);
		const FQuat Rot = FRotationMatrix::MakeFromXZ(AV::ToFVector(Site.Heading), Up).ToQuat();
		FVector GroundUU = Frames->FrameLocalToEngine(Site.Ground);
		// Where collision has streamed in, trust it over the analytic height, and make sure
		// nothing with collision (a placed actor, an unscattered rock) occupies the spot.
		FHitResult Hit;
		if (World->LineTraceSingleByObjectType(Hit, GroundUU + Up * 3000.0, GroundUU - Up * 3000.0, Objects, Params))
		{
			GroundUU = Hit.ImpactPoint;
			if (World->OverlapAnyTestByObjectType(GroundUU + Up * 190.0, Rot, Objects, FCollisionShape::MakeBox(FVector(500.0, 600.0, 150.0)), Params))
			{
				continue;
			}
		}
		if (PlaceAircraft(GroundUU + Up * RestUU, Rot, Job->Result.Summary))
		{
			bAutoSpawnDone = true;
			if (Spawned.IsValid())
			{
				LogRunCheck(*Spawned.Get(), 400.0, 25.0);
			}
			return;
		}
	}

	// Nothing analytic: the old collision search, so there is at least an aircraft to look at.
	FVector Location;
	FQuat Rotation;
	if (FindSpotByCollision(*Pawn, Location, Rotation) && PlaceAircraft(Location, Rotation, TEXT("collision fallback: ") + Job->Result.Summary))
	{
		bAutoSpawnDone = true;
		return;
	}
	SpawnNote = TEXT("no take-off site yet: ") + Job->Result.Summary;
	RetrySeconds = 10.0f;
}

bool UAVFlightSubsystem::PlaceAircraft(const FVector& Location, const FQuat& Rotation, const FString& Why)
{
	UWorld* World = GetWorld();
	AAVAircraft* Aircraft = Spawned.Get();
	if (Aircraft && Aircraft->GetFrameAnchor() && Aircraft->GetFrameAnchor()->IsAway())
	{
		Aircraft = nullptr; // the last one waits on another body: this one is new
	}
	if (Aircraft && Aircraft->IsOccupied())
	{
		return false;
	}
	if (Aircraft)
	{
		Aircraft->Repair();
		Aircraft->SetActorLocationAndRotation(Location, Rotation, false, nullptr, ETeleportType::TeleportPhysics);
		Aircraft->GetFlightMovement()->Velocity = FVector::ZeroVector;
		Aircraft->GetFlightMovement()->ResetFromActor(false);
	}
	else
	{
		FActorSpawnParameters SpawnParams;
		SpawnParams.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
		Aircraft = World->SpawnActor<AAVAircraft>(ResolveAircraftClass(), Location, Rotation.Rotator(), SpawnParams);
		if (!Aircraft)
		{
			return false;
		}
		Spawned = Aircraft;
	}
	Aircraft->GetFlightMovement()->GetControls().FlapStage = 1; // take-off flaps: the site was sized for them
	const APlayerController* PC = World->GetFirstPlayerController();
	const double Dist = PC && PC->GetPawn() ? FVector::Dist(Location, PC->GetPawn()->GetActorLocation()) * AV::UUToMetres : 0.0;
	UE_LOG(LogAVFlight, Log, TEXT("Placed %s %.0f m from the player (%s)"), *Aircraft->GetName(), Dist, *Why);
	SpawnNote.Reset();
	return true;
}

void UAVFlightSubsystem::CollectOverlay(TArray<FString>& Lines) const
{
	const APlayerController* PC = GetWorld() ? GetWorld()->GetFirstPlayerController() : nullptr;
	const APawn* Pawn = PC ? PC->GetPawn() : nullptr;
	if (!SpawnNote.IsEmpty())
	{
		Lines.Add(TEXT("Aircraft: ") + SpawnNote);
	}
	const AAVAircraft* Aircraft = Spawned.Get();
	if (!Aircraft || !Pawn || Pawn == Aircraft || Aircraft->IsOccupied())
	{
		return;
	}
	const FVector To = Aircraft->GetActorLocation() - Pawn->GetActorLocation();
	const FVector Up = Pawn->GetActorUpVector();
	const FVector Flat = FVector::VectorPlaneProject(To, Up);
	const FVector View = FVector::VectorPlaneProject(PC->GetControlRotation().Vector(), Up).GetSafeNormal();
	const double Angle = FMath::RadiansToDegrees(FMath::Atan2(FVector::DotProduct(FVector::CrossProduct(View, Flat.GetSafeNormal()), Up), FVector::DotProduct(View, Flat.GetSafeNormal())));
	Lines.Add(FString::Printf(TEXT("Aircraft: %.0f m away, %.0f deg %s of where you look"), To.Size() * AV::UUToMetres, FMath::Abs(Angle), Angle >= 0.0 ? TEXT("right") : TEXT("left")));
}

bool UAVFlightSubsystem::FindSpotByCollision(const APawn& Pawn, FVector& OutLocation, FQuat& OutRotation) const
{
	UWorld* World = GetWorld();
	FVector Up = Pawn.GetActorUpVector();
	if (const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(World))
	{
		if (const IAVEnvironmentQuery* Env = Registry->Get<IAVEnvironmentQuery>())
		{
			const FVector G = Env->QueryEnvironment(Pawn.GetActorLocation()).Gravity;
			if (!G.IsNearlyZero())
			{
				Up = -G.GetSafeNormal();
			}
		}
	}
	FVector Fwd = FVector::VectorPlaneProject(Pawn.GetActorForwardVector(), Up).GetSafeNormal();
	if (Fwd.IsNearlyZero())
	{
		Fwd = FVector::VectorPlaneProject(FVector::ForwardVector, Up).GetSafeNormal();
	}
	const FVector Right = FVector::CrossProduct(Up, Fwd);

	FCollisionObjectQueryParams Objects;
	Objects.AddObjectTypesToQuery(ECC_WorldStatic);
	Objects.AddObjectTypesToQuery(ECC_WorldDynamic);
	FCollisionQueryParams Params(SCENE_QUERY_STAT(AVFlightSpawn), false, &Pawn);
	if (Spawned.IsValid())
	{
		Params.AddIgnoredActor(Spawned.Get());
	}

	const double RestingHeightUU = AV::Flight::RestingHeight(AV::Flight::MakeLightSportSpec(), 9.81) * 100.0;

	// Ground under a point: hit, and flat enough to roll on.
	auto Ground = [&](const FVector& Near, FHitResult& Hit, double MinFlatness)
	{
		const FVector Top = Near + Up * 3000.0;
		return World->LineTraceSingleByObjectType(Hit, Top, Top - Up * 8000.0, Objects, Params)
			&& FVector::DotProduct(Hit.ImpactNormal, Up) >= MinFlatness;
	};
	// Anything solid (terrain bumps, trees, rocks) in a 10 m slice of the airframe's swept volume,
	// from 0.4 m above the local ground to 3.4 m: wings sit ~0.8 m up, the fin tops out near 2.9 m.
	const FVector SliceHalf(500.0, 600.0, 150.0);
	auto SliceBlocked = [&](const FVector& GroundPoint, const FQuat& Rot)
	{
		return World->OverlapAnyTestByObjectType(GroundPoint + Up * 190.0, Rot, Objects, FCollisionShape::MakeBox(SliceHalf), Params);
	};

	constexpr int32 CorridorSlices = 12;      // 10 m each: a 120 m clear take-off run ahead
	constexpr double SliceLength = 1000.0;
	double BestScore = -1.0;
	int32 BestClear = -1;

	// Rings from 25 m out to 180 m; at each candidate try eight headings, the player's facing first.
	for (const double Radius : {2500.0, 4000.0, 6000.0, 9000.0, 13000.0, 18000.0})
	{
		for (int32 I = 0; I < 16; ++I)
		{
			const double A = I * (UE_DOUBLE_PI * 2.0 / 16.0);
			const FVector Offset = Right * (FMath::Cos(A) * Radius) + Fwd * (FMath::Sin(A) * Radius);
			FHitResult Hit;
			if (!Ground(Pawn.GetActorLocation() + Offset, Hit, 0.97))
			{
				continue;
			}
			for (int32 H = 0; H < 8; ++H)
			{
				const FVector Heading = Fwd.RotateAngleAxis(H * 45.0, Up);
				const FQuat Rot = FRotationMatrix::MakeFromXZ(Heading, Up).ToQuat();
				if (SliceBlocked(Hit.ImpactPoint, Rot))
				{
					continue; // the airframe itself does not fit here
				}
				int32 ClearSlices = 0;
				for (int32 K = 1; K <= CorridorSlices; ++K)
				{
					FHitResult G;
					const FVector Ahead = Hit.ImpactPoint + Heading * (K * SliceLength);
					if (!Ground(Ahead, G, 0.95) || FMath::Abs(FVector::DotProduct(G.ImpactPoint - Hit.ImpactPoint, Up)) > 300.0
						|| SliceBlocked(G.ImpactPoint, Rot))
					{
						break;
					}
					++ClearSlices;
				}
				const double Score = ClearSlices * 10.0 + FVector::DotProduct(Hit.ImpactNormal, Up) - Radius * 1e-5;
				if (Score > BestScore)
				{
					BestScore = Score;
					BestClear = ClearSlices;
					OutLocation = Hit.ImpactPoint + Up * (RestingHeightUU + 30.0);
					OutRotation = Rot;
				}
				if (ClearSlices == CorridorSlices)
				{
					UE_LOG(LogAVFlight, Log, TEXT("Spawn site %.0f m from the player with a clear %d m take-off run"), Radius / 100.0, ClearSlices * 10);
					return true;
				}
			}
		}
	}
	if (BestScore >= 0.0)
	{
		UE_LOG(LogAVFlight, Log, TEXT("Spawn site: no fully clear run found; best has %d m of clear ground ahead"), BestClear * 10);
		return true;
	}
	return false;
}


bool UAVFlightSubsystem::SpawnNearPlayer()
{
	UWorld* World = GetWorld();
	const APlayerController* PC = World ? World->GetFirstPlayerController() : nullptr;
	const APawn* Pawn = PC ? PC->GetPawn() : nullptr;
	if (!Pawn || Pawn->IsA<AAVAircraft>())
	{
		return false;
	}
	if (const AAVAircraft* Existing = Spawned.Get())
	{
		if (Existing->IsOccupied())
		{
			return false;
		}
	}
	if (StartPlan(*Pawn))
	{
		return true; // placed by FinishPlan when the search completes
	}
	FVector Location;
	FQuat Rotation;
	return FindSpotByCollision(*Pawn, Location, Rotation) && PlaceAircraft(Location, Rotation, TEXT("collision search (no planet surface data)"));
}

void UAVFlightSubsystem::Tick(float DeltaTime)
{
	if (UAVStartHoldSubsystem* Hold = GetWorld()->GetSubsystem<UAVStartHoldSubsystem>())
	{
		// Up to the first answer only: with no take-off site near, the next try is 10 s away.
		Hold->SetPending(AV::Start::Work::Aircraft, PlanJob.IsValid());
	}
	if (PlanJob.IsValid())
	{
		if (PlanJob->bDone.load(std::memory_order_acquire))
		{
			FinishPlan();
		}
		return;
	}
	if (bAutoSpawnDone || CVarFlightAutoSpawn.GetValueOnGameThread() == 0)
	{
		return;
	}
	const APlayerController* PC = GetWorld()->GetFirstPlayerController();
	const APawn* Pawn = PC ? PC->GetPawn() : nullptr;
	if (!Pawn || Pawn->IsA<AAVAircraft>() || Pawn->IsA<AAVRocket>())
	{
		StillSeconds = 0.0f;
		return;
	}
	// The player is placed and the terrain has collision once it stops falling.
	StillSeconds = Pawn->GetVelocity().Size() < 50.0 ? StillSeconds + DeltaTime : 0.0f;
	RetrySeconds -= DeltaTime;
	if (StillSeconds < 2.0f || RetrySeconds > 0.0f)
	{
		return;
	}
	if (TActorIterator<AAVAircraft>(GetWorld()))
	{
		bAutoSpawnDone = true; // a level-placed aircraft already exists
		return;
	}
	if (!SpawnNearPlayer())
	{
		RetrySeconds = 1.0f;
	}
	else if (!PlanJob.IsValid())
	{
		bAutoSpawnDone = true; // placed synchronously
	}
}

// --- Run check (diagnostic) -------------------------------------------------------------------------

namespace AVFlightSpawnSearch
{
	/**
	 * Every obstacle of the scatter at LOD 0 in a box ahead of Origin (engine space), From..To metres along Fwd and
	 * HalfWidthM to each side, in 64 m segments, nearest segment first: Visit(Along, Lat, Radius, Instance), false
	 * stops after its segment. Returns how many segments cross a cube face (ScatterVegetation cannot do those).
	 */
	int32 ForEachObstacle(const IAVPlanetSurface& Surface, const UAVFrameSubsystem& Frames, const FVector& Origin, const FVector& Fwd, const FVector& Right,
		double From, double To, double HalfWidthM, TFunctionRef<bool(double, double, double, const FAVScatterInstance&)> Visit)
	{
		const TConstArrayView<FAVVegetationType> Types = Surface.GetVegetationTypes();
		int32 Unchecked = 0;
		bool bGoOn = true;
		for (double A0 = From; A0 < To && bGoOn; A0 += 64.0)
		{
			const double A1 = FMath::Min(A0 + 64.0, To);
			auto Dir = [&](double Along, double Lat)
			{
				return Frames.EngineToFrameLocal(Origin + (Fwd * Along + Right * Lat) * AV::MetresToUU).Normalized();
			};
			AV::DVec3 C[4] = {Dir(A0, -HalfWidthM), Dir(A0, HalfWidthM), Dir(A1, HalfWidthM), Dir(A1, -HalfWidthM)};
			if (AV::Dot(AV::Cross(C[0], C[1]), C[2]) < 0.0)
			{
				Swap(C[1], C[3]);
			}
			const int32 Face = CubeFace((C[0] + C[1] + C[2] + C[3]).Normalized());
			bool bOneFace = true;
			for (const AV::DVec3& D : C)
			{
				bOneFace &= CubeFace(D) == Face;
			}
			if (!bOneFace)
			{
				++Unchecked;
				continue;
			}
			const FVector3d Corners[4] = {FVector3d(C[0].X, C[0].Y, C[0].Z), FVector3d(C[1].X, C[1].Y, C[1].Z),
				FVector3d(C[2].X, C[2].Y, C[2].Z), FVector3d(C[3].X, C[3].Y, C[3].Z)};
			TArray<FAVScatterInstance> Instances;
			Surface.ScatterVegetation(Corners, 0, Instances);
			for (const FAVScatterInstance& I : Instances)
			{
				if (!Types.IsValidIndex(I.Type) || Types[I.Type].bAquatic)
				{
					continue;
				}
				const double Footprint = FootprintRadius(Types[I.Type].Kind);
				if (Footprint <= 0.0)
				{
					continue;
				}
				const FVector D = (Frames.FrameLocalToEngine(AV::DVec3{I.Position.X, I.Position.Y, I.Position.Z}) - Origin) * AV::UUToMetres;
				const double Along = FVector::DotProduct(D, Fwd);
				if (Along >= A0 && Along < A1)
				{
					bGoOn &= Visit(Along, FVector::DotProduct(D, Right), Footprint * FMath::Max(0.3, double(I.Scale)), I);
				}
			}
		}
		return Unchecked;
	}
} // namespace AVFlightSpawnSearch

double UAVFlightSubsystem::ClearOfPlants(const AAVAircraft& Aircraft, const FVector& Heading, double LengthM, double HalfWidthM) const
{
	const UWorld* World = GetWorld();
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(World);
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(World);
	const IAVPlanetSurface* Surface = (Frames && Registry) ? Registry->Get<IAVPlanetSurface>(Frames->GetActiveFrameId()) : nullptr;
	if (!Surface || !Surface->HasSolidSurface())
	{
		return LengthM;
	}
	constexpr double WidestCrown = 6.0; // m: the scatter gives plants by their stem, and a crown reaches in from beside the strip
	const FVector Origin = Aircraft.GetActorLocation();
	const FVector Up = AV::ToFVector(Frames->EngineToFrameLocal(Origin).Normalized());
	double Clear = LengthM;
	AVFlightSpawnSearch::ForEachObstacle(*Surface, *Frames, Origin, Heading, FVector::CrossProduct(Up, Heading), 0.0, LengthM, HalfWidthM + WidestCrown,
		[&](double Along, double Lat, double Size, const FAVScatterInstance&)
		{
			if (FMath::Abs(Lat) < HalfWidthM + Size)
			{
				Clear = FMath::Min(Clear, FMath::Max(0.0, Along - Size));
				return false;
			}
			return true;
		});
	return Clear;
}

void UAVFlightSubsystem::LogRunCheck(const AAVAircraft& Aircraft, double LengthM, double HalfWidthM) const
{
	UWorld* World = GetWorld();
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(World);
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(World);
	const IAVPlanetSurface* Surface = (Frames && Registry) ? Registry->Get<IAVPlanetSurface>(Frames->GetActiveFrameId()) : nullptr;
	if (!World || !Frames || !Surface)
	{
		UE_LOG(LogAVFlight, Warning, TEXT("RunCheck: no planet surface here."));
		return;
	}
	const FVector Origin = Aircraft.GetActorLocation();
	const AV::DVec3 OriginFl = Frames->EngineToFrameLocal(Origin);
	const FVector Up = AV::ToFVector(OriginFl.Normalized());
	const FVector Fwd = FVector::VectorPlaneProject(Aircraft.GetActorForwardVector(), Up).GetSafeNormal();
	const FVector Right = FVector::CrossProduct(Up, Fwd);
	auto RunCoords = [&](const FVector& EnginePos, double& Along, double& Lat)
	{
		const FVector D = (EnginePos - Origin) * AV::UUToMetres;
		Along = FVector::DotProduct(D, Fwd);
		Lat = FVector::DotProduct(D, Right);
	};
	struct FHitLine { double Along, Lat, Size; FString What; };

	// 1. The analytic scatter, the planner's source.
	TArray<FHitLine> Scatter;
	const TConstArrayView<FAVVegetationType> Types = Surface->GetVegetationTypes();
	const int32 Unchecked = AVFlightSpawnSearch::ForEachObstacle(*Surface, *Frames, Origin, Fwd, Right, -10.0, LengthM, HalfWidthM,
		[&](double Along, double Lat, double Size, const FAVScatterInstance& I)
		{
			if (FMath::Abs(Lat) <= HalfWidthM)
			{
				Scatter.Add({Along, Lat, Size, FString::Printf(TEXT("%s (%s, scale %.2f)"), *Types[I.Type].Name.ToString(),
					*UEnum::GetDisplayValueAsText(Types[I.Type].Kind).ToString(), I.Scale)});
			}
			return true;
		});

	// 2. What is rendered: every instanced mesh of the vegetation actor inside the same box.
	TArray<FHitLine> Rendered;
	const FVector Centre = Origin + Fwd * (0.5 * (LengthM - 10.0)) * AV::MetresToUU;
	// World axes are not the local horizon on a planet: a cube that holds the whole run.
	const FBox Box = FBox::BuildAABB(Centre, FVector(0.5 * (LengthM + 10.0) + HalfWidthM) * AV::MetresToUU);
	for (TActorIterator<AActor> It(World); It; ++It)
	{
		if (!It->GetName().StartsWith(TEXT("AV_Vegetation")))
		{
			continue;
		}
		TInlineComponentArray<UInstancedStaticMeshComponent*> Ismcs(*It);
		for (const UInstancedStaticMeshComponent* Ismc : Ismcs)
		{
			const UStaticMesh* Mesh = Ismc ? Ismc->GetStaticMesh() : nullptr;
			if (!Mesh)
			{
				continue;
			}
			for (const int32 Index : Ismc->GetInstancesOverlappingBox(Box, true))
			{
				FTransform T;
				if (!Ismc->GetInstanceTransform(Index, T, true))
				{
					continue;
				}
				double Along, Lat;
				RunCoords(T.GetLocation(), Along, Lat);
				const double Radius = 0.5 * FMath::Max(T.GetScale3D().X, T.GetScale3D().Y) * Mesh->GetBounds().BoxExtent.X * 2.0 * AV::UUToMetres;
				if (Along >= -10.0 && Along < LengthM && FMath::Abs(Lat) <= HalfWidthM && Radius > 0.4)
				{
					Rendered.Add({Along, Lat, Radius, FString::Printf(TEXT("%s%s"), *Mesh->GetName(), Ismc->GetCollisionEnabled() != ECollisionEnabled::NoCollision ? TEXT(" +collision") : TEXT(""))});
				}
			}
		}
	}

	auto Print = [](const TCHAR* Title, TArray<FHitLine>& Lines)
	{
		Lines.Sort([](const FHitLine& A, const FHitLine& B) { return FMath::Abs(A.Lat) - A.Size < FMath::Abs(B.Lat) - B.Size; });
		UE_LOG(LogAVFlight, Log, TEXT("RunCheck %s: %d within the box; closest to the nose line:"), Title, Lines.Num());
		for (int32 I = 0; I < FMath::Min(Lines.Num(), 8); ++I)
		{
			UE_LOG(LogAVFlight, Log, TEXT("  %6.0f m along  %+6.1f m right  radius %.1f m  %s"), Lines[I].Along, Lines[I].Lat, Lines[I].Size, *Lines[I].What);
		}
	};
	UE_LOG(LogAVFlight, Log, TEXT("RunCheck for %s at engine %s, heading %.1f deg, %.0f m ahead, +-%.0f m (%d scatter segment(s) cross a cube face, unchecked):"),
		*Aircraft.GetName(), *Origin.ToCompactString(), Aircraft.GetCockpitState().HorizonAttitude.Yaw, LengthM, HalfWidthM, Unchecked);
	Print(TEXT("scatter (planner's view, LOD 0)"), Scatter);
	Print(TEXT("rendered vegetation"), Rendered);
}
