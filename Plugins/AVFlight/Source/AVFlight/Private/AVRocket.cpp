// Copyright AetherVoxel. All rights reserved.

#include "AVRocket.h"
#include "AVNaniteTwins.h"
#include "AVFlightModule.h"
#include "AVFlightStats.h"
#include "AVRocketMovementComponent.h"
#include "AVSolidComponent.h"
#include "AVCoreConversions.h"
#include "AVHardSurfaceUpload.h"
#include "Async/Async.h"
#include "Contracts/AVPlanetSurface.h"
#include "Contracts/AVSeatOccupant.h"
#include "Debug/AVDebugSubsystem.h"
#include "Events/AVCoreEvents.h"
#include "Events/AVEventBus.h"
#include "Frames/AVFrameAnchorComponent.h"
#include "Frames/AVFrameSubsystem.h"
#include "Pure/AVRocketDetailMesh.h"
#include "Pure/AVRocketMesh.h"
#include "Pure/AVRocketPlanner.h"
#include "Services/AVServiceRegistry.h"
#include "Time/AVUniversalClockSubsystem.h"

#include "Camera/CameraComponent.h"
#include "Camera/PlayerCameraManager.h"
#include "Components/BoxComponent.h"
#include "Pure/AVParking.h"
#include "Components/PointLightComponent.h"
#include "Components/SpotLightComponent.h"
#include "Components/TextRenderComponent.h"
#include "Engine/CollisionProfile.h"
#include "Engine/LocalPlayer.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "EnhancedInputComponent.h"
#include "EnhancedInputSubsystems.h"
#include "GameFramework/GameModeBase.h"
#include "GameFramework/PlayerController.h"
#include "GameFramework/SpringArmComponent.h"
#include "HAL/IConsoleManager.h"
#include "HAL/PlatformTime.h"
#include "InputAction.h"
#include "InputCoreTypes.h"
#include "InputMappingContext.h"
#include "InputModifiers.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Materials/MaterialInterface.h"
#include "ProceduralMeshComponent.h"
#include "UObject/ConstructorHelpers.h"

#define LOCTEXT_NAMESPACE "AVFlight"

static TAutoConsoleVariable<int32> CVarRocketFlipWinding(
	TEXT("AV.Rocket.FlipWinding"), 0,
	TEXT("1 = build the generated rocket meshes with the opposite triangle winding (default 0 = Unreal's front face,\n")
	TEXT("the mirror of the pure meshes' right-handed winding, as for the saucer)."));

// Long, prefixed names: AVFlight is a unity build and AVSaucer.cpp opens its helper namespace at file scope.
namespace AVRocketLocal
{
	constexpr float RocketUUPerMetre = 100.0f;

	FVector RocketUU(const AV::DVec3& M) { return FVector(M.X, M.Y, M.Z) * RocketUUPerMetre; }
	AV::DVec3 RocketDV(const FVector& V) { return {V.X, V.Y, V.Z}; }

	/** Copy a generated section into a procedural mesh section (metres -> UU). */
	void RocketUploadSection(UProceduralMeshComponent* Mesh, int32 Index, const AV::Saucer::HullMesh::Section& S)
	{
		const int32 N = static_cast<int32>(S.Vertices.size());
		TArray<FVector> Positions;
		TArray<FVector> Normals;
		TArray<FVector2D> UV0, UV1, Empty;
		TArray<FLinearColor> Colours;
		TArray<FProcMeshTangent> Tangents;
		Positions.Reserve(N);
		Normals.Reserve(N);
		UV0.Reserve(N);
		UV1.Reserve(N);
		Colours.Reserve(N);
		Tangents.Reserve(N);
		for (const AV::Saucer::HullMesh::Vertex& V : S.Vertices)
		{
			Positions.Add(FVector(V.Px, V.Py, V.Pz) * RocketUUPerMetre);
			Normals.Add(FVector(V.Nx, V.Ny, V.Nz));
			UV0.Add(FVector2D(V.U0, V.V0));
			UV1.Add(FVector2D(V.U1, V.V1));
			Colours.Add(FLinearColor(V.R, V.G, V.B, V.A));
			Tangents.Add(FProcMeshTangent(FVector(V.Tx, V.Ty, V.Tz), false));
		}
		TArray<int32> Triangles;
		Triangles.Reserve(static_cast<int32>(S.Triangles.size()));
		for (const int32_t I : S.Triangles)
		{
			Triangles.Add(I);
		}
		Mesh->CreateMeshSection_LinearColor(Index, Positions, Triangles, Normals, UV0, UV1, Empty, Empty, Colours, Tangents, false);
	}

	UMaterialInterface* RocketLoadOr(const TSoftObjectPtr<UMaterialInterface>& Soft, UMaterialInterface* Fallback)
	{
		UMaterialInterface* M = Soft.IsNull() ? nullptr : Soft.LoadSynchronous();
		return M ? M : Fallback;
	}

	UMaterialInterface* RocketBasicMaterial()
	{
		return LoadObject<UMaterialInterface>(nullptr, TEXT("/Engine/BasicShapes/BasicShapeMaterial.BasicShapeMaterial"));
	}

	/** One convex element: rings of points along the axis (vehicle metres -> UU). */
	void RocketAddConvex(UProceduralMeshComponent* Mesh, const TArray<FVector2D>& XR)
	{
		TArray<FVector> Points;
		for (const FVector2D& P : XR)
		{
			if (P.Y <= 1e-3)
			{
				Points.Add(FVector(P.X, 0.0, 0.0) * RocketUUPerMetre);
				continue;
			}
			for (int32 K = 0; K < 16; ++K)
			{
				const double A = UE_TWO_PI * K / 16.0;
				Points.Add(FVector(P.X, P.Y * FMath::Cos(A), P.Y * FMath::Sin(A)) * RocketUUPerMetre);
			}
		}
		Mesh->AddCollisionConvexMesh(Points);
	}

	/** The default Kestrel's hull, as below: the first rocket takes it. */
	TFuture<AV::Rocket::Mesh::RocketMeshSet> RocketHullJob;
	constexpr int32 RocketHullSegments = 128;

	/** The default Kestrel's detail being built on a worker (AAVRocket::PrewarmGeometry), Unreal's winding. */
	TFuture<AV::Rocket::DetailMesh::RocketDetailSet> RocketDetailJob;

	/** The Kestrel's detail, built once and shared by every rocket and dropped stage. Game thread only. */
	const AV::Rocket::DetailMesh::RocketDetailSet& RocketDetails(const AV::Rocket::RocketSpec& Spec, bool bRightHanded)
	{
		static AV::Rocket::DetailMesh::RocketDetailSet Cached;
		static int32 CachedSign = 0;
		check(IsInGameThread());
		if (RocketDetailJob.IsValid())
		{
			Cached = RocketDetailJob.Consume(); // waits if the worker is still at it: never longer than building here
			CachedSign = 1;
		}
		const int32 Sign = bRightHanded ? -1 : 1;
		if (CachedSign != Sign)
		{
			Cached = AV::Rocket::DetailMesh::BuildRocketDetails(Spec, bRightHanded);
			CachedSign = Sign;
		}
		return Cached;
	}

	FString RocketDistance(double Metres)
	{
		return FMath::Abs(Metres) < 10000.0 ? FString::Printf(TEXT("%.0f m"), Metres) : FString::Printf(TEXT("%.1f km"), Metres / 1000.0);
	}

	FString RocketTime(double Seconds)
	{
		if (Seconds < 0.0)
		{
			return TEXT("--");
		}
		const int64 S = static_cast<int64>(Seconds);
		return S >= 3600 ? FString::Printf(TEXT("%lld:%02lld:%02lld"), S / 3600, (S / 60) % 60, S % 60) : FString::Printf(TEXT("%lld:%02lld"), S / 60, S % 60);
	}

	const TCHAR* RocketPhaseName(AV::Rocket::RocketPhase P)
	{
		switch (P)
		{
		case AV::Rocket::RocketPhase::Parked: return TEXT("parked");
		case AV::Rocket::RocketPhase::Clamped: return TEXT("on the pad");
		case AV::Rocket::RocketPhase::Grounded: return TEXT("landed");
		case AV::Rocket::RocketPhase::Flying: return TEXT("flying");
		default: return TEXT("DESTROYED");
		}
	}
}

using namespace AVRocketLocal;

// --- Dropped stage ---------------------------------------------------------------------------------

AAVRocketDebris::AAVRocketDebris(const FObjectInitializer& ObjectInitializer)
	: Super(ObjectInitializer)
{
	PrimaryActorTick.bCanEverTick = false;
	Mesh = CreateDefaultSubobject<UProceduralMeshComponent>(TEXT("Mesh"));
	Mesh->bUseComplexAsSimpleCollision = false;
	Mesh->SetCollisionProfileName(UCollisionProfile::BlockAllDynamic_ProfileName);
	Mesh->SetMobility(EComponentMobility::Movable);
	Mesh->SetCanEverAffectNavigation(false);
	Mesh->bVisibleInRayTracing = false; // the procedural proxy cannot restore an evicted BLAS
	RootComponent = Mesh;
}

void AAVRocketDebris::Build(const AV::Rocket::RocketSpec& Spec, int32 Stage, bool bRightHanded, UMaterialInterface* HullMaterialIn,
	UMaterialInterface* NozzleMaterialIn, UMaterialInterface* DetailMaterialIn, float Soot01)
{
	namespace RM = AV::Rocket::Mesh;
	const RM::RocketMeshSet M = RM::BuildRocketMeshes(Spec, 64, bRightHanded);
	const bool bShip = Stage >= Spec.ShipIndex();
	Mesh->ClearAllMeshSections();
	RM::Section Engines;
	Engines.Name = "Engines";
	Engines.Id = RM::Nozzle;
	const std::vector<AV::DVec3>& Mounts = bShip ? M.ShipEngineMounts : M.BoosterEngineMounts;
	for (const AV::DVec3& At : Mounts)
	{
		RM::Section E = bShip ? M.ShipEngine : M.BoosterEngine;
		RM::Transform(E, AV::DQuat(), At);
		RM::Append(Engines, E);
	}
	if (bShip)
	{
		RocketUploadSection(Mesh, 0, M.ShipHull);
		RocketUploadSection(Mesh, 1, M.ShipLegs);
	}
	else
	{
		RocketUploadSection(Mesh, 0, M.BoosterHull);
		RocketUploadSection(Mesh, 1, M.BoosterFins);
		RocketUploadSection(Mesh, 2, M.BoosterFeet);
	}
	RocketUploadSection(Mesh, 3, Engines);

	const AV::Rocket::StageSpec& St = Spec.Stages[FMath::Clamp(Stage, 0, Spec.NumStages - 1)];
	Mesh->ClearCollisionConvexMeshes();
	RocketAddConvex(Mesh, {FVector2D(St.BaseX, St.Radius), FVector2D(St.TopX, St.Radius)});

	UMaterialInterface* Basic = RocketBasicMaterial();
	for (int32 I = 0; I < 4; ++I)
	{
		UMaterialInterface* Base = I == 3 ? (NozzleMaterialIn ? NozzleMaterialIn : Basic) : (HullMaterialIn ? HullMaterialIn : Basic);
		if (UMaterialInstanceDynamic* MID = Base ? Mesh->CreateDynamicMaterialInstance(I, Base) : nullptr)
		{
			MID->SetVectorParameterValue(TEXT("Color"), I == 3 ? FLinearColor(0.12f, 0.11f, 0.1f) : FLinearColor(0.70f, 0.71f, 0.73f));
			MID->SetScalarParameterValue(TEXT("SectionId"), static_cast<float>(I == 3 ? RM::Nozzle : RM::BoosterHull));
			MID->SetScalarParameterValue(TEXT("Soot"), Soot01);
			MID->SetScalarParameterValue(TEXT("Frost"), 0.0f);
		}
	}

	// The same detail as on the vehicle, so nothing vanishes at separation.
	const AV::Rocket::DetailMesh::RocketDetailSet& Detail = RocketDetails(Spec, bRightHanded);
	UMaterialInstanceDynamic* DetailMID = DetailMaterialIn ? UMaterialInstanceDynamic::Create(DetailMaterialIn, this) : nullptr;
	if (DetailMID)
	{
		DetailMID->SetScalarParameterValue(TEXT("Wear"), 0.35f);
		DetailMID->SetScalarParameterValue(TEXT("Dirt"), 0.25f);
		DetailMID->SetScalarParameterValue(TEXT("Soot"), Soot01);
	}
	AVHardSurfaceUpload::AddPart(Mesh, bShip ? Detail.Ship : Detail.Booster, DetailMID, Basic);
	if (bShip)
	{
		AVHardSurfaceUpload::AddPart(Mesh, Detail.ShipLegs, DetailMID, Basic);
	}
	AV::HardSurface::Section Bells;
	for (const AV::DVec3& At : Mounts)
	{
		AV::HardSurface::Section Bell = bShip ? Detail.ShipBell : Detail.BoosterBell;
		RM::Transform(Bell, AV::DQuat(), At);
		RM::Append(Bells, Bell);
	}
	AVHardSurfaceUpload::AddPart(Mesh, Bells, DetailMID, Basic);
}

// --- Construction --------------------------------------------------------------------------------

AAVRocket::AAVRocket(const FObjectInitializer& ObjectInitializer)
	: Super(ObjectInitializer)
{
	PrimaryActorTick.bCanEverTick = true;
	PrimaryActorTick.TickGroup = TG_PrePhysics;
	CreateDefaultSubobject<UAVNaniteTwins>(TEXT("NaniteTwins")); // draws the generated parts with Nanite where they are baked
	AutoPossessPlayer = EAutoReceiveInput::Disabled;
	AutoPossessAI = EAutoPossessAI::Disabled;
	bFindCameraComponentWhenViewTarget = true;

	HullMaterial = TSoftObjectPtr<UMaterialInterface>(FSoftObjectPath(TEXT("/Game/AVFlight/Rocket/M_AVRocketHull.M_AVRocketHull")));
	GlassMaterial = TSoftObjectPtr<UMaterialInterface>(FSoftObjectPath(TEXT("/Game/AVFlight/Rocket/M_AVRocketGlass.M_AVRocketGlass")));
	NozzleMaterial = TSoftObjectPtr<UMaterialInterface>(FSoftObjectPath(TEXT("/Game/AVFlight/Rocket/M_AVRocketNozzle.M_AVRocketNozzle")));
	PlumeMaterial = TSoftObjectPtr<UMaterialInterface>(FSoftObjectPath(TEXT("/Game/AVFlight/Rocket/M_AVRocketPlume.M_AVRocketPlume")));
	DetailMaterial = TSoftObjectPtr<UMaterialInterface>(FSoftObjectPath(TEXT("/Game/AVFlight/Vehicles/M_AVVehicleSurface.M_AVVehicleSurface")));

	static ConstructorHelpers::FObjectFinder<UStaticMesh> CubeF(TEXT("/Engine/BasicShapes/Cube.Cube"));
	const AV::Rocket::RocketSpec Spec = AV::Rocket::MakeKestrelSpec();
	const int32 ShipI = Spec.ShipIndex();
	const AV::Rocket::StageSpec& Ship = Spec.Stages[ShipI];
	const AV::Rocket::StageSpec& Booster = Spec.Stages[0];

	ShipMesh = CreateDefaultSubobject<UProceduralMeshComponent>(TEXT("ShipMesh"));
	ShipMesh->bUseComplexAsSimpleCollision = false;
	ShipMesh->SetCollisionProfileName(UCollisionProfile::BlockAllDynamic_ProfileName);
	ShipMesh->SetMobility(EComponentMobility::Movable);
	ShipMesh->SetCanEverAffectNavigation(false);
	ShipMesh->bVisibleInRayTracing = false; // the procedural proxy cannot restore an evicted BLAS
	RootComponent = ShipMesh;

	FrameAnchor = CreateDefaultSubobject<UAVFrameAnchorComponent>(TEXT("FrameAnchor"));
	RocketMovement = CreateDefaultSubobject<UAVRocketMovementComponent>(TEXT("RocketMovement"));
	RocketMovement->SetUpdatedComponent(ShipMesh);

	auto MakePart = [this](const TCHAR* Name, USceneComponent* Parent)
	{
		UProceduralMeshComponent* M = CreateDefaultSubobject<UProceduralMeshComponent>(Name);
		M->SetupAttachment(Parent);
		M->SetCollisionEnabled(ECollisionEnabled::NoCollision);
		M->SetCanEverAffectNavigation(false);
		M->bVisibleInRayTracing = false;
		return M;
	};
	ShipLegsMesh = MakePart(TEXT("ShipLegsMesh"), ShipMesh);
	BoosterMesh = MakePart(TEXT("BoosterMesh"), ShipMesh);
	InteriorMesh = MakePart(TEXT("InteriorMesh"), ShipMesh);
	InteriorMesh->SetCastShadow(false);
	InteriorMesh->SetCullDistance(150.0f * RocketUUPerMetre);
	ShipDetailMesh = MakePart(TEXT("ShipDetailMesh"), ShipMesh);
	ShipLegDetailMesh = MakePart(TEXT("ShipLegDetailMesh"), ShipLegsMesh);
	BoosterDetailMesh = MakePart(TEXT("BoosterDetailMesh"), BoosterMesh);
	for (UProceduralMeshComponent* D : {ShipDetailMesh.Get(), ShipLegDetailMesh.Get(), BoosterDetailMesh.Get()})
	{
		D->SetCullDistance(800.0f * RocketUUPerMetre);
	}

	ShipDetailMesh->SetCastShadow(false); // proud of hulls that cast their own
	BoosterDetailMesh->SetCastShadow(false);

	// Engines on their gimbal points, a plume hanging from each exit plane.
	auto MakeEngines = [this, &MakePart](const AV::Rocket::StageSpec& St, const TCHAR* Prefix, TArray<TObjectPtr<UProceduralMeshComponent>>& Out)
	{
		const std::vector<AV::DVec3> Mounts = AV::Rocket::Mesh::EngineMounts(St);
		for (size_t I = 0; I < Mounts.size(); ++I)
		{
			UProceduralMeshComponent* E = MakePart(*FString::Printf(TEXT("%sEngine%d"), Prefix, static_cast<int32>(I)), ShipMesh);
			E->SetRelativeLocation(RocketUU(Mounts[I]));
			// Gimballed every frame: as dynamic ray-tracing instances they tripped "geometry is evicted"
			// ensures at altitude; small, so they stay out of the ray-tracing scene (raster and VSM keep them).
			E->bVisibleInRayTracing = false;
			Out.Add(E);
			UProceduralMeshComponent* P = MakePart(*FString::Printf(TEXT("%sPlume%d"), Prefix, static_cast<int32>(I)), E);
			P->SetRelativeLocation(FVector(St.Engine.ExitX - St.Engine.GimbalX, 0.0, 0.0) * RocketUUPerMetre);
			P->SetCastShadow(false);
			P->bVisibleInRayTracing = false;
			P->SetVisibility(false);
			Plumes.Add(P);
		}
	};
	MakeEngines(Booster, TEXT("Booster"), BoosterEngines);
	MakeEngines(Ship, TEXT("Ship"), ShipEngines);
	for (int32 I = 0; I < AV::Rocket::NumFlaps; ++I)
	{
		Flaps.Add(MakePart(*FString::Printf(TEXT("Flap%d"), I), ShipMesh));
	}

	// Boarding: around the base of the bottom stage; Visibility only (never blocks anything else).
	BoardingZone = CreateDefaultSubobject<UBoxComponent>(TEXT("BoardingZone"));
	BoardingZone->SetupAttachment(ShipMesh);
	BoardingZone->SetCollisionEnabled(ECollisionEnabled::QueryOnly);
	BoardingZone->SetCollisionObjectType(ECC_Pawn);
	BoardingZone->SetCollisionResponseToAllChannels(ECR_Ignore);
	BoardingZone->SetCollisionResponseToChannel(ECC_Visibility, ECR_Block);
	BoardingZone->SetGenerateOverlapEvents(false);
	BoardingZone->SetCanEverAffectNavigation(false);
	BoardingZone->SetHiddenInGame(true);

	HullSolid = CreateDefaultSubobject<UAVSolidComponent>(TEXT("HullSolid"));
	HullSolid->SetupAttachment(ShipMesh);
	HullSolid->MakeHull();
	Skirt = CreateDefaultSubobject<UAVSolidComponent>(TEXT("Skirt"));
	Skirt->SetupAttachment(ShipMesh);
	Skirt->MakeWalkerBlock();
	Skirt->SetCollisionEnabled(ECollisionEnabled::NoCollision); // until it stands (Raise)

	// Crew seat facing the dorsal windows, nose overhead (the crew lies on its back in the belly flop).
	const FQuat SeatQ = FRotationMatrix::MakeFromXZ(FVector(0.0, 0.0, 1.0), FVector(1.0, 0.0, 0.0)).ToQuat();
	HeadBase = SeatQ;
	Seat = CreateDefaultSubobject<USceneComponent>(TEXT("Seat"));
	Seat->SetupAttachment(ShipMesh);
	Seat->SetRelativeLocationAndRotation(FVector(Spec.CabinX - 0.45, 0.0, 0.0) * RocketUUPerMetre, SeatQ);
	Head = CreateDefaultSubobject<USceneComponent>(TEXT("Head"));
	Head->SetupAttachment(ShipMesh);
	Head->SetRelativeLocationAndRotation(FVector(Spec.CabinX, 0.0, 0.25) * RocketUUPerMetre, SeatQ);
	PilotCamera = CreateDefaultSubobject<UCameraComponent>(TEXT("PilotCamera"));
	PilotCamera->SetupAttachment(Head);
	PilotCamera->SetFieldOfView(90.0f);
	PilotCamera->bUsePawnControlRotation = false;

	const AV::Rocket::DetailMesh::PanelFrame PF = AV::Rocket::DetailMesh::MakePanelFrame(Spec);
	Panel = CreateDefaultSubobject<USceneComponent>(TEXT("Panel"));
	Panel->SetupAttachment(ShipMesh);
	Panel->SetRelativeLocationAndRotation(RocketUU(PF.Centre),
		FRotationMatrix::MakeFromXZ(AV::ToFVector(PF.Face), AV::ToFVector(PF.Up)).ToQuat());

	ChaseArm = CreateDefaultSubobject<USpringArmComponent>(TEXT("ChaseArm"));
	ChaseArm->SetupAttachment(ShipMesh);
	ChaseArm->SetRelativeLocation(FVector(-6.0, 0.0, 0.0) * RocketUUPerMetre);
	ChaseArm->TargetArmLength = 70.0f * RocketUUPerMetre;
	ChaseArm->bDoCollisionTest = false;
	ChaseArm->bEnableCameraLag = true;
	ChaseArm->CameraLagSpeed = 8.0f;
	ChaseArm->bEnableCameraRotationLag = true;
	ChaseArm->CameraRotationLagSpeed = 4.0f;
	ChaseArm->bUsePawnControlRotation = false;
	ChaseCamera = CreateDefaultSubobject<UCameraComponent>(TEXT("ChaseCamera"));
	ChaseCamera->SetupAttachment(ChaseArm, USpringArmComponent::SocketName);
	ChaseCamera->SetFieldOfView(70.0f);
	ChaseCamera->SetAutoActivate(false);

	// Fallback instruments on the panel (hidden while AVUI's glass cockpit is attached).
	FlightText = MakeText(TEXT("FlightText"), Panel, FVector(0.006, 0.44, 0.15), FRotator::ZeroRotator, 1.9f);
	OrbitText = MakeText(TEXT("OrbitText"), Panel, FVector(0.006, 0.12, 0.15), FRotator::ZeroRotator, 1.9f);
	Annunciator = MakeText(TEXT("Annunciator"), Panel, FVector(0.006, -0.18, 0.15), FRotator::ZeroRotator, 2.1f);
	Annunciator->SetTextRenderColor(FColor(255, 190, 90));
	BoardPrompt = MakeText(TEXT("BoardPrompt"), ShipMesh, FVector::ZeroVector, FRotator::ZeroRotator, 24.0f);
	BoardPrompt->SetHorizontalAlignment(EHTA_Center);
	BoardPrompt->SetVerticalAlignment(EVRTA_TextCenter);
	BoardPrompt->SetTextRenderColor(FColor(235, 245, 255));
	BoardPrompt->SetVisibility(false);

	// Control row under the displays (pilot's left to right = panel +Y to -Y).
	MakeControl(TEXT("CtlEngines"), EAVCockpitControl::EngineMaster, FVector(0.0, 0.30, -0.155));
	MakeControl(TEXT("CtlGuidance"), EAVCockpitControl::AssistMode, FVector(0.0, 0.15, -0.155));
	MakeControl(TEXT("CtlRcs"), EAVCockpitControl::Rcs, FVector(0.0, 0.0, -0.155));
	MakeControl(TEXT("CtlStage"), EAVCockpitControl::Stage, FVector(0.0, -0.15, -0.155));
	MakeControl(TEXT("CtlLights"), EAVCockpitControl::LandingLight, FVector(0.0, -0.30, -0.155));
	for (UAVCockpitControlComponent* C : CockpitControls)
	{
		C->SetStaticMesh(CubeF.Object);
		C->SetHiddenInGame(true); // the aiming target; the knob in the panel's slot is what is seen
		C->AddKnob(*this, CubeF.Object, FVector(0.026, 0.020, 0.018));
	}

	LandingLight = CreateDefaultSubobject<USpotLightComponent>(TEXT("LandingLight"));
	LandingLight->SetupAttachment(ShipMesh);
	LandingLight->SetRelativeLocationAndRotation(FVector(Ship.BaseX - 0.2, 0.0, -Ship.Radius * 0.6) * RocketUUPerMetre, FRotator(0.0f, 180.0f, 0.0f));
	LandingLight->SetIntensity(200000.0f);
	LandingLight->SetAttenuationRadius(300.0f * RocketUUPerMetre);
	LandingLight->SetOuterConeAngle(40.0f);
	LandingLight->SetInnerConeAngle(22.0f);
	LandingLight->SetVisibility(false);

	CabinLight = CreateDefaultSubobject<UPointLightComponent>(TEXT("CabinLight"));
	CabinLight->SetupAttachment(ShipMesh);
	CabinLight->SetRelativeLocation(FVector(Spec.CabinX + 0.6, 0.0, 0.2) * RocketUUPerMetre);
	CabinLight->SetIntensityUnits(ELightUnits::Candelas);
	CabinLight->SetIntensity(6.0f);  // a dim, warm cabin: readable instruments and walls, windows still bright
	CabinLight->SetAttenuationRadius(3.0f * RocketUUPerMetre);
	CabinLight->SetLightColor(FLinearColor(1.0f, 0.86f, 0.7f));
	CabinLight->SetCastShadows(false);
	CabinLight->SetVisibility(false);

	ExhaustLight = CreateDefaultSubobject<UPointLightComponent>(TEXT("ExhaustLight"));
	ExhaustLight->SetupAttachment(ShipMesh);
	ExhaustLight->SetRelativeLocation(FVector(Booster.BaseX - 4.0, 0.0, 0.0) * RocketUUPerMetre);
	ExhaustLight->SetIntensityUnits(ELightUnits::Candelas);
	ExhaustLight->SetIntensity(0.0f);
	ExhaustLight->SetAttenuationRadius(250.0f * RocketUUPerMetre);
	ExhaustLight->SetLightColor(FLinearColor(1.0f, 0.62f, 0.3f));
	ExhaustLight->SetCastShadows(false); // a 250 m shadowed point light inside the plume costs more than it shows
	ExhaustLight->SetVisibility(false);
}

UTextRenderComponent* AAVRocket::MakeText(FName Name, USceneComponent* Parent, const FVector& LocM, const FRotator& Rot, float SizeCm)
{
	UTextRenderComponent* T = CreateDefaultSubobject<UTextRenderComponent>(Name);
	T->SetupAttachment(Parent);
	T->SetRelativeLocation(LocM * RocketUUPerMetre);
	T->SetRelativeRotation(Rot);
	T->SetWorldSize(SizeCm);
	T->SetHorizontalAlignment(EHTA_Left);
	T->SetVerticalAlignment(EVRTA_TextTop);
	T->SetTextRenderColor(FColor(140, 225, 255));
	T->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	T->SetCastShadow(false);
	return T;
}

UAVCockpitControlComponent* AAVRocket::MakeControl(FName Name, EAVCockpitControl Control, const FVector& PanelLocM)
{
	UAVCockpitControlComponent* C = CreateDefaultSubobject<UAVCockpitControlComponent>(Name);
	C->SetupAttachment(Panel);
	C->SetMobility(EComponentMobility::Movable);
	C->SetRelativeLocation(PanelLocM * RocketUUPerMetre + FVector(1.5, 0.0, 0.0));
	C->SetRelativeScale3D(FVector(0.03, 0.05, 0.03));
	C->Control = Control;
	CockpitControls.Add(C);
	return C;
}

void AAVRocket::BuildGeometry()
{
	namespace RM = AV::Rocket::Mesh;
	// Unreal's front faces are the mirror of the pure meshes' right-handed convention (Kanpeki, saucer).
	const bool bRightHanded = CVarRocketFlipWinding.GetValueOnGameThread() != 0;
	BuiltWindingSign = bRightHanded ? -1 : 1;
	const AV::Rocket::RocketSpec& Spec = RocketMovement->GetPureSpec();
	const int32 Segments = FMath::Clamp(MeshSegments, 32, 512);
	const bool bPrewarmed = RocketHullJob.IsValid() && Segments == RocketHullSegments && !bRightHanded;
	const RM::RocketMeshSet M = bPrewarmed ? RocketHullJob.Consume() : RM::BuildRocketMeshes(Spec, Segments, bRightHanded);

	ShipMesh->ClearAllMeshSections();
	RocketUploadSection(ShipMesh, 0, M.ShipHull);
	RocketUploadSection(ShipMesh, 1, M.ShipGlass);
	RocketUploadSection(ShipMesh, 2, M.ShipCabin);
	ShipLegsMesh->ClearAllMeshSections();
	RocketUploadSection(ShipLegsMesh, 0, M.ShipLegs);
	BoosterMesh->ClearAllMeshSections();
	RocketUploadSection(BoosterMesh, 0, M.BoosterHull);
	RocketUploadSection(BoosterMesh, 1, M.BoosterFins);
	RocketUploadSection(BoosterMesh, 2, M.BoosterFeet);
	for (UProceduralMeshComponent* E : BoosterEngines)
	{
		E->ClearAllMeshSections();
		RocketUploadSection(E, 0, M.BoosterEngine);
	}
	for (UProceduralMeshComponent* E : ShipEngines)
	{
		E->ClearAllMeshSections();
		RocketUploadSection(E, 0, M.ShipEngine);
	}
	for (UProceduralMeshComponent* P : Plumes)
	{
		P->ClearAllMeshSections();
		RocketUploadSection(P, 0, M.Plume);
	}
	for (int32 I = 0; I < Flaps.Num() && I < AV::Rocket::NumFlaps; ++I)
	{
		Flaps[I]->ClearAllMeshSections();
		RocketUploadSection(Flaps[I], 0, M.Flaps[I]);
	}

	BuildDetail(bRightHanded);

	ShownFirstStage = -1; // collision and visibility follow in UpdateStackVisibility
	UpdateStackVisibility();
}

void AAVRocket::PrewarmGeometry()
{
	check(IsInGameThread());
	static bool bStarted = false; // once per process: the result is kept
	if (!bStarted)
	{
		bStarted = true;
		RocketHullJob = Async(EAsyncExecution::ThreadPool, []() { return AV::Rocket::Mesh::BuildRocketMeshes(AV::Rocket::MakeKestrelSpec(), RocketHullSegments, false); });
		RocketDetailJob = Async(EAsyncExecution::ThreadPool, []() { return AV::Rocket::DetailMesh::BuildRocketDetails(AV::Rocket::MakeKestrelSpec(), false); });
	}
}

void AAVRocket::BuildDetail(bool bRightHanded)
{
	const double T0 = FPlatformTime::Seconds();
	RocketDetails(RocketMovement->GetPureSpec(), bRightHanded); // built or taken over now, uploaded below
	const double T1 = FPlatformTime::Seconds();

	UMaterialInterface* Base = RocketLoadOr(DetailMaterial, nullptr);
	auto Instance = [this, Base](float Wear, float Dirt) -> UMaterialInstanceDynamic*
	{
		UMaterialInstanceDynamic* MID = Base ? UMaterialInstanceDynamic::Create(Base, this) : nullptr;
		if (MID)
		{
			MID->SetScalarParameterValue(TEXT("Wear"), Wear);
			MID->SetScalarParameterValue(TEXT("Dirt"), Dirt);
		}
		return MID;
	};
	DetailMID = Instance(0.35f, 0.25f);
	CabinMID = Instance(0.25f, 0.10f); // never sees weather, soot or entry heat
	if (!Base)
	{
		UE_LOG(LogAVFlight, Warning, TEXT("%s: vehicle material missing (run Tools/Editor/av_setup_vehicles.py); using plain tinted parts."), *GetName());
	}
	for (UProceduralMeshComponent* C : {ShipDetailMesh.Get(), ShipLegDetailMesh.Get(), BoosterDetailMesh.Get(), InteriorMesh.Get()})
	{
		C->ClearAllMeshSections();
	}
	NextDetail = 0;
	const UWorld* World = GetWorld();
	if (!World || !World->IsGameWorld())
	{
		while (UploadNextDetail()) {}
	}
	UE_LOG(LogAVFlight, Log, TEXT("%s: detail geometry %.1f ms, materials %.1f ms; the upload follows, a part per frame."), *GetName(), (T1 - T0) * 1000.0,
		(FPlatformTime::Seconds() - T1) * 1000.0);
}

bool AAVRocket::UploadNextDetail()
{
	namespace HU = AVHardSurfaceUpload;
	if (NextDetail < 0)
	{
		return false;
	}
	const AV::Rocket::DetailMesh::RocketDetailSet& Detail = RocketDetails(RocketMovement->GetPureSpec(), BuiltWindingSign < 0);
	UMaterialInterface* Plain = RocketBasicMaterial();
	switch (NextDetail++)
	{
	case 0: HU::AddPart(ShipDetailMesh, Detail.Ship, DetailMID, Plain); break;
	case 1: HU::AddPart(BoosterDetailMesh, Detail.Booster, DetailMID, Plain); break;
	case 2: HU::AddPart(InteriorMesh, Detail.Cabin, CabinMID, Plain); break;
	case 3: HU::AddPart(ShipLegDetailMesh, Detail.ShipLegs, DetailMID, Plain); break;
	default:
		// Hoops and coolant lines turn with the bells: section 1 onward of each engine.
		for (UProceduralMeshComponent* E : BoosterEngines) { HU::AddPart(E, Detail.BoosterBell, DetailMID, Plain); }
		for (UProceduralMeshComponent* E : ShipEngines) { HU::AddPart(E, Detail.ShipBell, DetailMID, Plain); }
		NextDetail = -1;
		break;
	}
	return NextDetail >= 0;
}

void AAVRocket::UpdateStackVisibility()
{
	const AV::Rocket::RocketSpec& Spec = RocketMovement->GetPureSpec();
	const AV::Rocket::RocketState& St = RocketMovement->GetState();
	if (ShownFirstStage == St.FirstStage)
	{
		return;
	}
	ShownFirstStage = St.FirstStage;
	const bool bBooster = St.FirstStage == 0 && Spec.ShipIndex() > 0;
	BoosterMesh->SetVisibility(bBooster, true); // with its detail
	for (UProceduralMeshComponent* E : BoosterEngines)
	{
		E->SetVisibility(bBooster, true);
	}
	ShipLegsMesh->SetVisibility(!bBooster, true);

	// Collision: the shuttle (barrel + ogive), and the booster while it is attached.
	const AV::Rocket::StageSpec& Ship = Spec.Stages[Spec.ShipIndex()];
	ShipMesh->ClearCollisionConvexMeshes();
	TArray<FVector2D> ShipXR;
	ShipXR.Add(FVector2D(Ship.BaseX, Ship.Radius));
	const double NoseBase = Ship.TopX - Ship.NoseLength;
	ShipXR.Add(FVector2D(NoseBase, Ship.Radius));
	for (int32 K = 1; K <= 4; ++K)
	{
		const double X = NoseBase + Ship.NoseLength * K / 5.0;
		ShipXR.Add(FVector2D(X, AV::Rocket::Mesh::ShipRadiusAt(Ship, X)));
	}
	ShipXR.Add(FVector2D(Ship.TopX, 0.0));
	RocketAddConvex(ShipMesh, ShipXR);
	if (bBooster)
	{
		const AV::Rocket::StageSpec& B = Spec.Stages[0];
		RocketAddConvex(ShipMesh, {FVector2D(B.BaseX, B.Radius), FVector2D(B.TopX, B.Radius)});
	}

	// The same from boxes, which is what really stops a walker or another craft.
	auto Tube = [this](double Radius, double Lo, double Hi) { HullSolid->AddPrism(0, Radius * RocketUUPerMetre, Lo * RocketUUPerMetre, Hi * RocketUUPerMetre, 4); };
	HullSolid->Reset();
	Tube(0.96 * Ship.Radius, Ship.BaseX, NoseBase);
	for (int32 K = 0; K < 4; ++K)
	{
		const double X0 = NoseBase + Ship.NoseLength * K / 4.0, X1 = NoseBase + Ship.NoseLength * (K + 1) / 4.0;
		Tube(0.96 * AV::Rocket::Mesh::ShipRadiusAt(Ship, 0.5 * (X0 + X1)), X0, X1);
	}
	if (bBooster)
	{
		Tube(0.96 * Spec.Stages[0].Radius, Spec.Stages[0].BaseX, Spec.Stages[0].TopX);
	}
	HullSolid->Finish();

	// Boarding zone around the base of what is now the bottom stage.
	const double Foot = AV::Rocket::FootX(Spec, St.FirstStage);
	const double Reach = AV::Rocket::FootOutline(Spec, St.FirstStage) + AV::Parking::KeepOut;
	BoardingZone->SetBoxExtent(FVector(1.8, Reach + 2.0, Reach + 2.0) * RocketUUPerMetre);
	BoardingZone->SetRelativeLocation(FVector(Foot + 1.8, 0.0, 0.0) * RocketUUPerMetre);
	// Around the outermost foot or fin, from below the ground to above a walker's head.
	Skirt->Reset();
	Skirt->AddPrism(0, Reach * RocketUUPerMetre, (Foot - 1.0) * RocketUUPerMetre, (Foot + 2.4) * RocketUUPerMetre, 8);
	Skirt->Finish();
}

void AAVRocket::RebuildMeshes()
{
	BuildGeometry();
	ApplyMaterials();
}

void AAVRocket::OnConstruction(const FTransform& Transform)
{
	Super::OnConstruction(Transform);
	BuildGeometry();
}

void AAVRocket::ApplyMaterials()
{
	namespace RM = AV::Rocket::Mesh;
	UMaterialInterface* Basic = RocketBasicMaterial();
	UMaterialInterface* HullBase = RocketLoadOr(HullMaterial, Basic);
	UMaterialInterface* GlassBase = RocketLoadOr(GlassMaterial, Basic);
	UMaterialInterface* NozzleBase = RocketLoadOr(NozzleMaterial, Basic);
	UMaterialInterface* PlumeBase = RocketLoadOr(PlumeMaterial, Basic);
	SkinMIDs.Reset();
	NozzleMIDs.Reset();
	PlumeMIDs.Reset();
	auto Paint = [](UMeshComponent* C, int32 Section, UMaterialInterface* Base, const FLinearColor& Colour, int32 Id) -> UMaterialInstanceDynamic*
	{
		UMaterialInstanceDynamic* MID = (C && Base) ? C->CreateDynamicMaterialInstance(Section, Base) : nullptr;
		if (MID)
		{
			MID->SetVectorParameterValue(TEXT("Color"), Colour);
			MID->SetScalarParameterValue(TEXT("SectionId"), static_cast<float>(Id));
		}
		return MID;
	};
	const FLinearColor Steel(0.72f, 0.73f, 0.75f);
	SkinMIDs.Add(Paint(ShipMesh, 0, HullBase, Steel, RM::ShipHull));
	Paint(ShipMesh, 1, GlassBase, FLinearColor(0.02f, 0.03f, 0.04f), RM::Glass);
	Paint(ShipMesh, 2, HullBase, FLinearColor(0.32f, 0.33f, 0.35f), RM::Cabin);
	SkinMIDs.Add(Paint(ShipLegsMesh, 0, HullBase, FLinearColor(0.45f, 0.46f, 0.48f), RM::Leg));
	SkinMIDs.Add(Paint(BoosterMesh, 0, HullBase, FLinearColor(0.70f, 0.71f, 0.73f), RM::BoosterHull));
	SkinMIDs.Add(Paint(BoosterMesh, 1, HullBase, FLinearColor(0.55f, 0.56f, 0.58f), RM::Fin));
	SkinMIDs.Add(Paint(BoosterMesh, 2, HullBase, FLinearColor(0.40f, 0.41f, 0.43f), RM::Leg));
	for (UProceduralMeshComponent* F : Flaps)
	{
		SkinMIDs.Add(Paint(F, 0, HullBase, FLinearColor(0.66f, 0.67f, 0.69f), RM::Flap));
	}
	for (UProceduralMeshComponent* E : BoosterEngines)
	{
		NozzleMIDs.Add(Paint(E, 0, NozzleBase, FLinearColor(0.12f, 0.11f, 0.10f), RM::Nozzle));
	}
	for (UProceduralMeshComponent* E : ShipEngines)
	{
		NozzleMIDs.Add(Paint(E, 0, NozzleBase, FLinearColor(0.12f, 0.11f, 0.10f), RM::Nozzle));
	}
	for (UProceduralMeshComponent* P : Plumes)
	{
		PlumeMIDs.Add(Paint(P, 0, PlumeBase, FLinearColor(1.0f, 0.55f, 0.2f), RM::Plume));
	}
	for (UAVCockpitControlComponent* C : CockpitControls)
	{
		C->DressKnob();
	}
}

// --- Lifecycle -----------------------------------------------------------------------------------

void AAVRocket::PostInitializeComponents()
{
	Super::PostInitializeComponents();
	const UWorld* World = GetWorld();
	if (World && World->IsGameWorld())
	{
		BuildDefaultInput();
	}
}

void AAVRocket::BeginPlay()
{
	Super::BeginPlay();
	if (ShipMesh->GetNumSections() == 0)
	{
		BuildGeometry();
	}
	ApplyMaterials();
	PilotCamera->SetActive(true);
	ChaseCamera->SetActive(false);
	SteppedHandle = RocketMovement->OnStepped.AddUObject(this, &AAVRocket::OnRocketStepped);
	RocketMovement->OnStageSeparated.BindUObject(this, &AAVRocket::SpawnDebris);
	if (UAVDebugSubsystem* Debug = GetWorld()->GetSubsystem<UAVDebugSubsystem>())
	{
		OverlayHandle = Debug->OnCollectOverlayLines.AddUObject(this, &AAVRocket::CollectOverlay);
	}
	HeadPitch = RestHeadPitch;
	UpdateCockpitState();
	UpdateInstruments();
	// Room for avionics: AVUI (if present) finds this host and attaches its displays to the panel.
	if (UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this))
	{
		Registry->Register<IAVCockpitDisplayHost>(this, GetFName());
	}
}

void AAVRocket::EndPlay(const EEndPlayReason::Type Reason)
{
	UnregisterServices();
	if (UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this))
	{
		Registry->Unregister<IAVCockpitDisplayHost>(this, GetFName());
	}
	RocketMovement->OnStepped.Remove(SteppedHandle);
	RocketMovement->OnStageSeparated.Unbind();
	if (UAVDebugSubsystem* Debug = GetWorld() ? GetWorld()->GetSubsystem<UAVDebugSubsystem>() : nullptr)
	{
		Debug->OnCollectOverlayLines.Remove(OverlayHandle);
	}
	Super::EndPlay(Reason);
}

AActor* AAVRocket::SpawnDebris(const AV::Rocket::DebrisState& D)
{
	UWorld* World = GetWorld();
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	if (!World || !Frames)
	{
		return nullptr;
	}
	const AV::DVec3 Axis = D.Orientation.Rotate(AV::DVec3{1.0, 0.0, 0.0});
	const FTransform At(AV::ToFQuat(D.Orientation), Frames->FrameLocalToEngine(D.Position - Axis * D.CmX));
	FActorSpawnParameters Params;
	Params.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
	AAVRocketDebris* Debris = World->SpawnActor<AAVRocketDebris>(AAVRocketDebris::StaticClass(), At, Params);
	if (Debris)
	{
		UMaterialInterface* Basic = RocketBasicMaterial();
		Debris->Build(RocketMovement->GetPureSpec(), D.Stage, BuiltWindingSign < 0, RocketLoadOr(HullMaterial, Basic),
			RocketLoadOr(NozzleMaterial, Basic), RocketLoadOr(DetailMaterial, nullptr), Soot01);
	}
	UpdateStackVisibility();
	Flash(TEXT("STAGE SEPARATION"), 3.0f);
	return Debris;
}

// --- Input ---------------------------------------------------------------------------------------

void AAVRocket::BuildDefaultInput()
{
	auto MakeAction = [this](TObjectPtr<UInputAction>& Slot, const TCHAR* Name, EInputActionValueType Type)
	{
		if (!Slot)
		{
			Slot = NewObject<UInputAction>(this, Name);
			Slot->ValueType = Type;
		}
	};
	MakeAction(PitchAction, TEXT("IA_RocketPitch"), EInputActionValueType::Axis1D);
	MakeAction(YawAction, TEXT("IA_RocketYaw"), EInputActionValueType::Axis1D);
	MakeAction(RollAction, TEXT("IA_RocketRoll"), EInputActionValueType::Axis1D);
	MakeAction(ThrottleAction, TEXT("IA_RocketThrottle"), EInputActionValueType::Axis1D);
	MakeAction(FullThrottleAction, TEXT("IA_RocketFullThrottle"), EInputActionValueType::Boolean);
	MakeAction(CutThrottleAction, TEXT("IA_RocketCutThrottle"), EInputActionValueType::Boolean);
	MakeAction(IgniteStageAction, TEXT("IA_RocketIgniteStage"), EInputActionValueType::Boolean);
	MakeAction(RcsAction, TEXT("IA_RocketRcs"), EInputActionValueType::Boolean);
	MakeAction(LightAction, TEXT("IA_RocketLight"), EInputActionValueType::Boolean);
	MakeAction(LookAction, TEXT("IA_RocketLook"), EInputActionValueType::Axis2D);
	MakeAction(CameraAction, TEXT("IA_RocketCamera"), EInputActionValueType::Boolean);
	MakeAction(RecenterAction, TEXT("IA_RocketRecenter"), EInputActionValueType::Boolean);
	MakeAction(ExitAction, TEXT("IA_RocketExit"), EInputActionValueType::Boolean);
	MakeAction(ClickAction, TEXT("IA_RocketClick"), EInputActionValueType::Boolean);
	MakeAction(CruiseAction, TEXT("IA_RocketCruise"), EInputActionValueType::Boolean);
	MakeAction(NavTargetAction, TEXT("IA_RocketNavTarget"), EInputActionValueType::Boolean);
	MakeAction(AutopilotAction, TEXT("IA_RocketAutopilot"), EInputActionValueType::Boolean);
	MakeAction(WarpUpAction, TEXT("IA_RocketWarpUp"), EInputActionValueType::Boolean);
	MakeAction(WarpDownAction, TEXT("IA_RocketWarpDown"), EInputActionValueType::Boolean);
	while (GuidanceActions.Num() < 7)
	{
		TObjectPtr<UInputAction> Slot = nullptr;
		MakeAction(Slot, *FString::Printf(TEXT("IA_RocketGuidance%d"), GuidanceActions.Num() + 1), EInputActionValueType::Boolean);
		GuidanceActions.Add(Slot);
	}

	if (RocketMappingContext)
	{
		return;
	}
	UInputMappingContext* IMC = NewObject<UInputMappingContext>(this, TEXT("IMC_RocketDefault"));
	auto Map = [IMC](UInputAction* Action, const FKey& Key, bool bNegate = false)
	{
		FEnhancedActionKeyMapping& Mapping = IMC->MapKey(Action, Key);
		if (Key.IsAnalog() && !Key.IsMouseButton() && Key != EKeys::Mouse2D)
		{
			Mapping.Modifiers.Add(NewObject<UInputModifierDeadZone>(IMC));
		}
		if (bNegate)
		{
			Mapping.Modifiers.Add(NewObject<UInputModifierNegate>(IMC));
		}
	};
	// Pitch: S pulls the nose toward the dorsal side (+pitch), W pushes it toward the belly.
	Map(PitchAction, EKeys::S);
	Map(PitchAction, EKeys::W, true);
	Map(PitchAction, EKeys::Gamepad_LeftY, true);
	Map(YawAction, EKeys::D);
	Map(YawAction, EKeys::A, true);
	Map(YawAction, EKeys::Gamepad_LeftX);
	Map(RollAction, EKeys::E);
	Map(RollAction, EKeys::Q, true);
	Map(RollAction, EKeys::Gamepad_RightShoulder);
	Map(RollAction, EKeys::Gamepad_LeftShoulder, true);
	Map(ThrottleAction, EKeys::LeftShift);
	Map(ThrottleAction, EKeys::LeftControl, true);
	Map(ThrottleAction, EKeys::Gamepad_RightTriggerAxis);
	Map(ThrottleAction, EKeys::Gamepad_LeftTriggerAxis, true);
	Map(FullThrottleAction, EKeys::X);
	Map(CutThrottleAction, EKeys::Z);
	Map(IgniteStageAction, EKeys::SpaceBar);
	Map(IgniteStageAction, EKeys::Gamepad_FaceButton_Bottom);
	Map(RcsAction, EKeys::T);
	Map(LightAction, EKeys::L);
	const FKey Digits[7] = {EKeys::One, EKeys::Two, EKeys::Three, EKeys::Four, EKeys::Five, EKeys::Six, EKeys::Seven};
	for (int32 I = 0; I < 7; ++I)
	{
		Map(GuidanceActions[I], Digits[I]);
	}
	Map(LookAction, EKeys::Mouse2D);
	Map(LookAction, EKeys::Gamepad_Right2D);
	Map(CameraAction, EKeys::V);
	Map(CameraAction, EKeys::Gamepad_Special_Right);
	Map(RecenterAction, EKeys::C);
	Map(RecenterAction, EKeys::Gamepad_RightThumbstick);
	Map(ExitAction, EKeys::F);
	Map(ExitAction, EKeys::Gamepad_FaceButton_Top);
	Map(ClickAction, EKeys::LeftMouseButton);
	Map(ClickAction, EKeys::Gamepad_FaceButton_Right);
	Map(CruiseAction, EKeys::J);
	Map(NavTargetAction, EKeys::N);
	Map(AutopilotAction, EKeys::U);
	Map(WarpUpAction, EKeys::Period);
	Map(WarpDownAction, EKeys::Comma);
	RocketMappingContext = IMC;
}

void AAVRocket::SetupPlayerInputComponent(UInputComponent* PlayerInputComponent)
{
	Super::SetupPlayerInputComponent(PlayerInputComponent);
	UEnhancedInputComponent* Input = Cast<UEnhancedInputComponent>(PlayerInputComponent);
	if (!Input)
	{
		UE_LOG(LogAVFlight, Warning, TEXT("%s: no EnhancedInputComponent; rocket input is unavailable."), *GetName());
		return;
	}
	auto Axis = [this, Input](UInputAction* Action, void (AAVRocket::*Fn)(const FInputActionValue&))
	{
		if (Action)
		{
			Input->BindAction(Action, ETriggerEvent::Triggered, this, Fn);
			Input->BindAction(Action, ETriggerEvent::Completed, this, Fn);
		}
	};
	auto Press = [this, Input](UInputAction* Action, void (AAVRocket::*Fn)(const FInputActionValue&))
	{
		if (Action)
		{
			Input->BindAction(Action, ETriggerEvent::Started, this, Fn);
		}
	};
	Axis(PitchAction, &AAVRocket::OnPitch);
	Axis(YawAction, &AAVRocket::OnYaw);
	Axis(RollAction, &AAVRocket::OnRoll);
	Axis(ThrottleAction, &AAVRocket::OnThrottle);
	if (LookAction)
	{
		Input->BindAction(LookAction, ETriggerEvent::Triggered, this, &AAVRocket::OnLook);
	}
	Press(FullThrottleAction, &AAVRocket::OnFullThrottle);
	Press(CutThrottleAction, &AAVRocket::OnCutThrottle);
	Press(IgniteStageAction, &AAVRocket::OnIgniteStage);
	Press(RcsAction, &AAVRocket::OnRcs);
	Press(LightAction, &AAVRocket::OnLight);
	void (AAVRocket::*GuidanceFns[7])(const FInputActionValue&) = {
		&AAVRocket::OnGuidance0, &AAVRocket::OnGuidance1, &AAVRocket::OnGuidance2, &AAVRocket::OnGuidance3,
		&AAVRocket::OnGuidance4, &AAVRocket::OnGuidance5, &AAVRocket::OnGuidance6};
	for (int32 I = 0; I < 7 && I < GuidanceActions.Num(); ++I)
	{
		Press(GuidanceActions[I], GuidanceFns[I]);
	}
	Press(CameraAction, &AAVRocket::OnCamera);
	Press(RecenterAction, &AAVRocket::OnRecenter);
	Press(ClickAction, &AAVRocket::OnClick);
	Press(CruiseAction, &AAVRocket::OnCruise);
	Press(NavTargetAction, &AAVRocket::OnNavTarget);
	Press(AutopilotAction, &AAVRocket::OnAutopilot);
	Press(WarpUpAction, &AAVRocket::OnWarpUp);
	Press(WarpDownAction, &AAVRocket::OnWarpDown);
	if (ExitAction)
	{
		Input->BindAction(ExitAction, ETriggerEvent::Started, this, &AAVRocket::OnExitStarted);
		Input->BindAction(ExitAction, ETriggerEvent::Completed, this, &AAVRocket::OnExitCompleted);
		Input->BindAction(ExitAction, ETriggerEvent::Canceled, this, &AAVRocket::OnExitCompleted);
	}
}

void AAVRocket::PawnClientRestart()
{
	Super::PawnClientRestart();
	const APlayerController* PC = Cast<APlayerController>(Controller);
	if (PC && RocketMappingContext)
	{
		if (UEnhancedInputLocalPlayerSubsystem* Input = ULocalPlayer::GetSubsystem<UEnhancedInputLocalPlayerSubsystem>(PC->GetLocalPlayer()))
		{
			Input->AddMappingContext(RocketMappingContext, 10);
		}
	}
}

void AAVRocket::OnPitch(const FInputActionValue& V) { PitchInput = FMath::Clamp(V.Get<float>(), -1.0f, 1.0f); }
void AAVRocket::OnYaw(const FInputActionValue& V) { YawInput = FMath::Clamp(V.Get<float>(), -1.0f, 1.0f); }
void AAVRocket::OnRoll(const FInputActionValue& V) { RollInput = FMath::Clamp(V.Get<float>(), -1.0f, 1.0f); }
void AAVRocket::OnThrottle(const FInputActionValue& V) { ThrottleInput = FMath::Clamp(V.Get<float>(), -1.0f, 1.0f); }

void AAVRocket::TakeOverOnGround()
{
	// After an automatic landing LAND still commands the engines off: the pilot's ignition ends it.
	AV::Rocket::RocketControls& C = RocketMovement->GetControls();
	if (RocketMovement->GetState().LegsOnGround > 0 && C.Guidance == AV::Rocket::RocketGuidance::Land)
	{
		C.Guidance = AV::Rocket::RocketGuidance::Hold;
	}
}

void AAVRocket::OnFullThrottle(const FInputActionValue& V)
{
	AV::Rocket::RocketControls& C = RocketMovement->GetControls();
	C.Throttle = 1.0;
	RocketMovement->Unpark();
	TakeOverOnGround();
	if (!C.bEngineOn)
	{
		C.bEngineOn = true; // full power from cold engines can only mean "go"
		Flash(TEXT("IGNITION"), 3.0f);
	}
}

void AAVRocket::OnCutThrottle(const FInputActionValue& V)
{
	RocketMovement->GetControls().Throttle = 0.0;
}

void AAVRocket::OnIgniteStage(const FInputActionValue& V)
{
	AV::Rocket::RocketControls& C = RocketMovement->GetControls();
	const AV::Rocket::RocketState& St = RocketMovement->GetState();
	const bool bStanding = St.LegsOnGround > 0 || St.Phase == AV::Rocket::RocketPhase::Clamped || St.Phase == AV::Rocket::RocketPhase::Parked;
	if (!C.bEngineOn || (!St.bEngineRunning && (bStanding || (St.ThrottleActual < 0.05 && C.Throttle < 0.05))))
	{
		C.bEngineOn = true;
		TakeOverOnGround();
		if (C.Throttle < 0.05 || St.Phase == AV::Rocket::RocketPhase::Clamped)
		{
			C.Throttle = 1.0; // on the pad always: a part-raised throttle would burn against the clamps
		}
		RocketMovement->Unpark();
		Flash(St.Phase == AV::Rocket::RocketPhase::Clamped ? TEXT("IGNITION - CLAMPS RELEASE AT T/W 1.12") : TEXT("IGNITION"), 3.0f);
		return;
	}
	StageNow();
}

void AAVRocket::OnLook(const FInputActionValue& V)
{
	const FVector2D L = V.Get<FVector2D>();
	HeadYaw = FMath::Clamp(HeadYaw + static_cast<float>(L.X) * LookSensitivity, -170.0f, 170.0f);
	HeadPitch = FMath::Clamp(HeadPitch + static_cast<float>(L.Y) * LookSensitivity, -80.0f, 85.0f);
}

void AAVRocket::OnCamera(const FInputActionValue& V)
{
	bChaseCamera = !bChaseCamera;
	PilotCamera->SetActive(!bChaseCamera);
	ChaseCamera->SetActive(bChaseCamera);
	HeadYaw = 0.0f;
	HeadPitch = bChaseCamera ? 0.0f : RestHeadPitch;
}

void AAVRocket::OnRecenter(const FInputActionValue& V)
{
	HeadYaw = 0.0f;
	HeadPitch = bChaseCamera ? 0.0f : RestHeadPitch;
}

void AAVRocket::OnExitStarted(const FInputActionValue& V)
{
	bExitHeld = true;
	ExitHeldSeconds = 0.0f;
}

void AAVRocket::OnExitCompleted(const FInputActionValue& V)
{
	if (bExitHeld && Occupant.IsValid())
	{
		ExitHint.Show(this);
	}
	bExitHeld = false;
	ExitHeldSeconds = 0.0f;
}

void AAVRocket::OnClick(const FInputActionValue& V)
{
	UPrimitiveComponent* C = FocusedControl.Get();
	if (C && C->Implements<UAVInteractable>())
	{
		IAVInteractable::Execute_Interact(C, this, EAVInteractionPhase::Pressed);
	}
}

// --- Orbital travel ------------------------------------------------------------------------------

IAVOrbitalNavigation* AAVRocket::GetNavigation() const
{
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	return Registry ? Registry->Get<IAVOrbitalNavigation>() : nullptr;
}

void AAVRocket::OnCruise(const FInputActionValue& V)
{
	if (IAVOrbitalNavigation* Nav = GetNavigation()) { Nav->ToggleCruise(); }
}

void AAVRocket::OnNavTarget(const FInputActionValue& V)
{
	if (IAVOrbitalNavigation* Nav = GetNavigation()) { Nav->CycleNavTarget(); }
}

void AAVRocket::OnAutopilot(const FInputActionValue& V)
{
	IAVOrbitalNavigation* Nav = GetNavigation();
	if (!Nav)
	{
		return;
	}
	const FAVOrbitalState& O = Nav->GetOrbitalState();
	const bool bActive = O.bCruise || (!O.AutopilotStatus.IsEmpty() && !O.AutopilotStatus.StartsWith(TEXT("Off"))
		&& !O.AutopilotStatus.StartsWith(TEXT("Done")) && !O.AutopilotStatus.StartsWith(TEXT("Failed"))
		&& !O.AutopilotStatus.StartsWith(TEXT("Arrived")) && !O.AutopilotStatus.StartsWith(TEXT("Stopped")));
	if (bActive)
	{
		Nav->StopAutopilot();
	}
	else if (!O.NavTarget.IsNone())
	{
		Nav->StartAutopilot(O.NavTarget, 0.0);
	}
	else
	{
		Flash(TEXT("AUTOPILOT: PICK A TARGET FIRST (N)"), 3.0f);
	}
}

void AAVRocket::OnWarpUp(const FInputActionValue& V)
{
	if (IAVOrbitalNavigation* Nav = GetNavigation()) { Nav->StepWarp(1); }
}

void AAVRocket::OnWarpDown(const FInputActionValue& V)
{
	if (IAVOrbitalNavigation* Nav = GetNavigation()) { Nav->StepWarp(-1); }
}

bool AAVRocket::GetOrbitalKinematics(FAVVehicleKinematics& Out) const
{
	if (!RocketMovement)
	{
		return false;
	}
	const AV::Rocket::RocketState& St = RocketMovement->GetState();
	Out.Position = St.Position;
	Out.Velocity = St.Velocity;
	Out.Orientation = St.Orientation;
	Out.AngularVelocity = St.AngularVelocity;
	return true;
}

void AAVRocket::SetOrbitalKinematics(const FAVVehicleKinematics& In)
{
	if (RocketMovement)
	{
		RocketMovement->SetSimKinematics(In.Position, In.Velocity, In.Orientation, In.AngularVelocity);
	}
}

void AAVRocket::SetExternalControl(EAVExternalControl Mode)
{
	if (RocketMovement)
	{
		RocketMovement->SetExternalControl(Mode);
	}
}

EAVExternalControl AAVRocket::GetExternalControl() const
{
	return RocketMovement ? RocketMovement->GetExternalControl() : EAVExternalControl::None;
}

FAVVehicleStatus AAVRocket::GetVehicleStatus() const
{
	FAVVehicleStatus Out;
	if (!RocketMovement)
	{
		return Out;
	}
	const AV::Rocket::RocketState& St = RocketMovement->GetState();
	const AV::Rocket::RocketSpec& S = RocketMovement->GetPureSpec();
	Out.bPiloted = Occupant.IsValid();
	Out.bGrounded = St.LegsOnGround > 0 || St.bHullContact || St.Phase == AV::Rocket::RocketPhase::Parked
		|| St.Phase == AV::Rocket::RocketPhase::Clamped || St.Phase == AV::Rocket::RocketPhase::Grounded;
	Out.bCrashed = St.Phase == AV::Rocket::RocketPhase::Destroyed;
	// Warp and rails wait while anything pushes: the engines, or guidance about to light them.
	const bool bGuided = RocketMovement->GetControls().Guidance == AV::Rocket::RocketGuidance::Ascent
		&& St.Gd.Phase != AV::Rocket::GuidancePhase::Orbit && St.Gd.Phase != AV::Rocket::GuidancePhase::CoastToApoapsis;
	Out.bThrusting = St.ThrottleActual > 0.02 || St.bEngineRunning || bGuided;
	Out.Throttle01 = static_cast<float>(St.ThrottleActual);
	const double Mass = FMath::Max(1.0, St.Air.Mass > 0.0 ? St.Air.Mass : AV::Rocket::ComputeMass(S, St).Mass);
	Out.MaxVacuumAccel = S.Stages[St.FirstStage].Engine.ThrustVac / Mass;
	Out.NoseRadius = S.Thermal.NoseRadius;
	return Out;
}

// --- Cockpit display host (AVUI) ------------------------------------------------------------------

void AAVRocket::GetCockpitDisplayMounts(TArray<FAVCockpitDisplayMount>& Out) const
{
	// The panel faces the pilot's head (mount +X), with the pilot's up (toward the nose) as +Z and
	// the pilot's left as +Y: the PFD on the left, the MFD on the right, the radio head between
	// them in the upper gap, all 1.2 cm proud of the backing.
	const AV::Rocket::DetailMesh::PanelFrame PF = AV::Rocket::DetailMesh::MakePanelFrame(RocketMovement ? RocketMovement->GetPureSpec() : AV::Rocket::MakeKestrelSpec());
	const FQuat Q = FRotationMatrix::MakeFromXZ(AV::ToFVector(PF.Face), AV::ToFVector(PF.Up)).ToQuat();
	auto Mount = [&](FName MountRole, double YM, double ZM, double WM, double HM)
	{
		FAVCockpitDisplayMount& M = Out.AddDefaulted_GetRef();
		M.Role = MountRole;
		M.Parent = ShipMesh.Get();
		const AV::DVec3 At = PF.Centre + PF.Face * 0.012 + PF.Left * YM + PF.Up * ZM;
		M.RelativeTransform = FTransform(Q, RocketUU(At));
		M.SizeCm = FVector2D(WM * RocketUUPerMetre, HM * RocketUUPerMetre);
	};
	Mount(AV::CockpitDisplayRole::Primary, 0.29, 0.03, 0.32, 0.225);
	Mount(AV::CockpitDisplayRole::MultiFunction, -0.29, 0.03, 0.32, 0.225);
	Mount(AV::CockpitDisplayRole::Radio, 0.0, 0.085, 0.20, 0.085);
}

void AAVRocket::SetExternalInstrumentsActive(bool bActive)
{
	bExternalInstruments = bActive;
	for (USceneComponent* C : TArray<USceneComponent*>{FlightText, OrbitText})
	{
		if (C)
		{
			C->SetVisibility(!bActive);
		}
	}
	// The annunciator stays: failures and staging calls are read from it either way. Move it below
	// the control row when the glass covers its place.
	Annunciator->SetRelativeLocation((bActive ? FVector(0.006, 0.44, -0.205) : FVector(0.006, -0.18, 0.15)) * RocketUUPerMetre);
}

void AAVRocket::AddCockpitInteractable(UPrimitiveComponent* Control)
{
	if (Control && Control->Implements<UAVInteractable>())
	{
		ExternalControls.AddUnique(Control);
	}
}

void AAVRocket::RemoveCockpitInteractable(UPrimitiveComponent* Control)
{
	ExternalControls.Remove(Control);
	if (FocusedControl.Get() == Control)
	{
		FocusedControl.Reset();
	}
}

void AAVRocket::PublishCockpitPrompt()
{
	UPrimitiveComponent* F = FocusedControl.Get();
	FText Prompt = F && F->Implements<UAVInteractable>() ? IAVInteractable::Execute_GetInteractionPrompt(F, this) : FText::GetEmpty();
	FText Key = NSLOCTEXT("AVFlight", "RocketClickHint", "LMB");
	const AV::Rocket::RocketState& St = RocketMovement->GetState();
	if (Prompt.IsEmpty() && Occupant.IsValid() && Controller && St.Propellant[St.FirstStage] > 0.0
		&& (St.Phase == AV::Rocket::RocketPhase::Clamped || St.LegsOnGround > 0 || St.Phase == AV::Rocket::RocketPhase::Parked))
	{
		// Standing with nothing under the crosshair: say how to leave.
		if (!St.bEngineRunning)
		{
			Prompt = NSLOCTEXT("AVFlight", "RocketIgniteHint", "Light engines (6: auto to orbit)");
			Key = NSLOCTEXT("AVFlight", "RocketIgniteKey", "Space");
		}
		else if (St.Phase == AV::Rocket::RocketPhase::Clamped && RocketMovement->GetControls().Throttle < 0.95
			&& RocketMovement->GetControls().Guidance != AV::Rocket::RocketGuidance::Ascent)
		{
			Prompt = NSLOCTEXT("AVFlight", "RocketClampHint", "Full power frees the clamps");
			Key = NSLOCTEXT("AVFlight", "RocketClampKey", "Shift");
		}
	}
	if (Prompt.EqualTo(LastPublishedPrompt))
	{
		return;
	}
	LastPublishedPrompt = Prompt;
	if (UAVEventBus* Bus = UAVEventBus::Get(this))
	{
		FAVInteractionPromptEvent E;
		E.Prompt = Prompt;
		E.KeyHint = Key;
		E.Source = TEXT("Cockpit");
		Bus->Publish(E);
	}
}

// --- Possession and services ---------------------------------------------------------------------

void AAVRocket::PossessedBy(AController* NewController)
{
	Super::PossessedBy(NewController);
	if (!NewController || !NewController->IsPlayerController())
	{
		return;
	}
	FrameAnchor->bIsFocus = true;
	RocketMovement->SetPiloted(true);
	CabinLight->SetVisibility(true);
	RegisterServices();
	HeadYaw = 0.0f;
	HeadPitch = RestHeadPitch;
	PitchInput = YawInput = RollInput = ThrottleInput = 0.0f;
}

void AAVRocket::UnPossessed()
{
	if (const APlayerController* PC = Cast<APlayerController>(Controller))
	{
		if (UEnhancedInputLocalPlayerSubsystem* Input = ULocalPlayer::GetSubsystem<UEnhancedInputLocalPlayerSubsystem>(PC->GetLocalPlayer()))
		{
			if (RocketMappingContext)
			{
				Input->RemoveMappingContext(RocketMappingContext);
			}
		}
	}
	UnregisterServices();
	FrameAnchor->bIsFocus = false;
	RocketMovement->SetPiloted(false);
	CabinLight->SetVisibility(false);
	PitchInput = YawInput = RollInput = ThrottleInput = 0.0f;
	bExitHeld = false;
	FocusedControl.Reset();
	Super::UnPossessed();
	PublishCockpitPrompt(); // after: without a controller there is no prompt
}

void AAVRocket::RegisterServices()
{
	if (bServicesRegistered)
	{
		return;
	}
	if (UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this))
	{
		Registry->Register<IAVStreamingFocus>(this, StreamingFocusKey);
		Registry->Register<IAVListenerContextProvider>(this);
		Registry->Register<IAVCockpitBus>(this);
		bServicesRegistered = true;
	}
}

void AAVRocket::UnregisterServices()
{
	if (!bServicesRegistered)
	{
		return;
	}
	if (UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this))
	{
		Registry->Unregister<IAVStreamingFocus>(this, StreamingFocusKey);
		Registry->Unregister<IAVListenerContextProvider>(this);
		Registry->Unregister<IAVCockpitBus>(this);
	}
	bServicesRegistered = false;
}

FAVStreamingFocusInfo AAVRocket::GetStreamingFocus() const
{
	FAVStreamingFocusInfo Focus;
	Focus.EnginePosition = GetActorLocation();
	Focus.Velocity = RocketMovement->Velocity;
	Focus.LookAheadSeconds = 3.0f;
	Focus.Priority = 1.5f;
	Focus.bNeedsCollision = RocketMovement->GetGroundDistance() < 3000.0;
	return Focus;
}

FAVListenerContext AAVRocket::GetListenerContext() const
{
	FAVListenerContext Context;
	Context.Space = bChaseCamera ? EAVAcousticSpace::OpenAir : EAVAcousticSpace::Cockpit;
	Context.CabinSeal01 = bChaseCamera ? 0.0f : 1.0f;
	Context.ExternalAirDensity = static_cast<float>(RocketMovement->GetEnvironment().AirDensity);
	Context.Velocity = RocketMovement->Velocity;
	Context.bRadioBlackout = CockpitState.Heating01 > 0.6f;
	return Context;
}

// --- Boarding and leaving ------------------------------------------------------------------------

bool AAVRocket::IsWrecked() const
{
	return RocketMovement->GetState().Phase == AV::Rocket::RocketPhase::Destroyed;
}

bool AAVRocket::CanInteract_Implementation(AActor* Interactor) const
{
	const IAVSeatOccupant* Occ = Cast<IAVSeatOccupant>(Interactor);
	if (Occupant.IsValid() || !Occ || Interactor == this || IsWrecked() || RocketMovement->IsAway())
	{
		return false;
	}
	FAVSeatRequest Request;
	Request.AttachTo = Seat;
	Request.PossessPawn = const_cast<AAVRocket*>(this);
	return Occ->CanEnterSeat(Request);
}

FText AAVRocket::GetInteractionPrompt_Implementation(AActor* Interactor) const
{
	return RocketMovement->GetState().IsShipOnly(RocketMovement->GetPureSpec()) ? LOCTEXT("RocketBoardShip", "Board shuttle")
		: LOCTEXT("RocketBoard", "Board rocket");
}

void AAVRocket::Interact_Implementation(AActor* Interactor, EAVInteractionPhase Phase)
{
	if (Phase != EAVInteractionPhase::Pressed || Occupant.IsValid() || IsWrecked())
	{
		return;
	}
	IAVSeatOccupant* Occ = Cast<IAVSeatOccupant>(Interactor);
	if (!Occ)
	{
		return;
	}
	FAVSeatRequest Request;
	Request.AttachTo = Seat;
	Request.PossessPawn = this;
	Request.SeatId = TEXT("Pilot");
	Request.BlendSeconds = 1.2f; // the climb up the stack is long; the blend stands in for the lift
	Request.AcousticSpace = EAVAcousticSpace::Cockpit;
	Request.CabinSeal01 = 1.0f;
	Occupant = Interactor;
	RocketMovement->Unpark();
	if (!Occ->EnterSeat(Request))
	{
		Occupant.Reset();
	}
	bPilotAboard = Occupant.IsValid();
}

bool AAVRocket::BoardPawn(APawn* Pawn)
{
	if (!Pawn || !CanInteract_Implementation(Pawn))
	{
		return false;
	}
	Interact_Implementation(Pawn, EAVInteractionPhase::Pressed);
	return Occupant.IsValid();
}

FTransform AAVRocket::MakeExitTransform() const
{
	// Outside the walker block around the bottom stage's feet on the dorsal side, a metre above them, facing the hull.
	const AV::Rocket::RocketSpec& S = RocketMovement->GetPureSpec();
	const AV::Rocket::RocketState& St = RocketMovement->GetState();
	const FTransform Body = GetActorTransform();
	FVector Up = -RocketMovement->GetEnvironment().Gravity.GetSafeNormal();
	if (Up.IsNearlyZero())
	{
		Up = Body.GetUnitAxis(EAxis::X);
	}
	const double Out = AV::Rocket::FootOutline(S, St.FirstStage) + AV::Parking::KeepOut + 0.9;
	const FVector Local = FVector(AV::Rocket::FootX(S, St.FirstStage) + 1.0, 0.0, Out) * RocketUUPerMetre;
	const FVector Where = Body.TransformPosition(Local);
	FVector Fwd = FVector::VectorPlaneProject(Body.GetLocation() - Where, Up).GetSafeNormal();
	if (Fwd.IsNearlyZero())
	{
		Fwd = FVector::VectorPlaneProject(-Body.GetUnitAxis(EAxis::Z), Up).GetSafeNormal();
	}
	if (Fwd.IsNearlyZero())
	{
		Fwd = FVector::VectorPlaneProject(Body.GetUnitAxis(EAxis::Y), Up).GetSafeNormal();
	}
	return FTransform(FRotationMatrix::MakeFromXZ(Fwd, Up).ToQuat(), Where);
}

bool AAVRocket::ExitRocket(bool bForce)
{
	AActor* OccupantActor = Occupant.Get();
	IAVSeatOccupant* Occ = Cast<IAVSeatOccupant>(OccupantActor);
	if (!Occ)
	{
		Occupant.Reset();
		return false;
	}
	const FTransform Exit = MakeExitTransform();
	const FVector LocalM = GetActorTransform().InverseTransformPosition(Exit.GetLocation()) / RocketUUPerMetre;
	const FVector Inherited = AV::ToUU(AV::Rocket::PointVelocity(RocketMovement->GetState(), RocketDV(LocalM)));
	Occupant.Reset();
	bPilotAboard = false;
	if (!Occ->ExitSeat(Exit, Inherited))
	{
		Occupant = OccupantActor;
		bPilotAboard = true;
		return false;
	}
	UE_LOG(LogAVFlight, Log, TEXT("%s: pilot %s at %.1f m/s"), *GetName(), bForce ? TEXT("bailed out") : TEXT("stepped out"),
		Inherited.Size() / RocketUUPerMetre);
	return true;
}

void AAVRocket::UpdateBoarding()
{
	const AV::Rocket::RocketState& St = RocketMovement->GetState();
	const bool bStanding = St.Phase == AV::Rocket::RocketPhase::Parked || St.Phase == AV::Rocket::RocketPhase::Clamped
		|| (St.Phase == AV::Rocket::RocketPhase::Grounded && St.Velocity.Length() < 0.5);
	const ECollisionEnabled::Type Want = (bStanding && !Occupant.IsValid()) ? ECollisionEnabled::QueryOnly : ECollisionEnabled::NoCollision;
	if (BoardingZone->GetCollisionEnabled() != Want)
	{
		BoardingZone->SetCollisionEnabled(Want);
	}
	Skirt->Raise(bStanding, Occupant.Get());

	// Floating prompt at the base, on the player's side, turned to their camera about the local vertical.
	bool bShow = false;
	const APlayerController* PC = GetWorld() ? GetWorld()->GetFirstPlayerController() : nullptr;
	const APawn* Player = PC ? PC->GetPawn() : nullptr;
	if (Want == ECollisionEnabled::QueryOnly && Player && Player != this && PC->PlayerCameraManager)
	{
		const AV::Rocket::RocketSpec& S = RocketMovement->GetPureSpec();
		const double Foot = AV::Rocket::FootX(S, St.FirstStage);
		const FVector Local = GetActorTransform().InverseTransformPosition(Player->GetActorLocation()) / RocketUUPerMetre;
		const double Around = FVector2D(Local.Y, Local.Z).Size();
		const double Along = Local.X - Foot;
		if (Around < 14.0 && Along > -3.0 && Along < 8.0)
		{
			bShow = true;
			const FVector2D Dir = Around > 0.1 ? FVector2D(Local.Y, Local.Z) / Around : FVector2D(0.0, 1.0);
			const double R = S.Stages[St.FirstStage].Radius + 0.4;
			BoardPrompt->SetRelativeLocation(FVector(Foot + 3.2, Dir.X * R, Dir.Y * R) * RocketUUPerMetre);
			FVector Up = -RocketMovement->GetEnvironment().Gravity.GetSafeNormal();
			if (Up.IsNearlyZero())
			{
				Up = GetActorForwardVector();
			}
			const FVector Cam = PC->PlayerCameraManager->GetCameraLocation();
			FVector ToCam = Cam - BoardPrompt->GetComponentLocation();
			ToCam -= Up * FVector::DotProduct(ToCam, Up) * 0.5;
			if (ToCam.SizeSquared() < 1.0)
			{
				ToCam = GetActorTransform().TransformVectorNoScale(FVector(0.0, Dir.X, Dir.Y));
			}
			BoardPrompt->SetWorldRotation(FRotationMatrix::MakeFromXZ(ToCam, Up).Rotator());
			const FText Prompt = GetInteractionPrompt_Implementation(const_cast<APawn*>(Player));
			BoardPrompt->SetText(FText::Format(LOCTEXT("RocketPromptFmt", "[E]  {0}"), Prompt));
		}
	}
	if (BoardPrompt->IsVisible() != bShow)
	{
		BoardPrompt->SetVisibility(bShow);
	}
}

void AAVRocket::UpdateExitHold(float DeltaSeconds)
{
	if (ExitHint.Tick(this, DeltaSeconds, bExitHeld || !Occupant.IsValid()))
	{
		LastPublishedPrompt = FText::GetEmpty(); // it lay over the cockpit's own prompt: publish that again
	}
	if (!bExitHeld)
	{
		return;
	}
	if (!Occupant.IsValid())
	{
		// Possessed with no body in the seat (it was destroyed, or we were possessed directly):
		// holding F still gets the player out, in a fresh default pawn beside the base.
		APlayerController* PC = Cast<APlayerController>(Controller);
		AGameModeBase* Mode = GetWorld() ? GetWorld()->GetAuthGameMode() : nullptr;
		ExitHeldSeconds += DeltaSeconds;
		if (PC && Mode && ExitHeldSeconds >= ExitHoldSeconds)
		{
			bExitHeld = false;
			const FTransform Exit = MakeExitTransform();
			UE_LOG(LogAVFlight, Warning, TEXT("%s: no pilot body in the seat; restarting the player beside the rocket."), *GetName());
			PC->UnPossess();
			Mode->RestartPlayerAtTransform(PC, Exit);
		}
		return;
	}
	ExitHeldSeconds += DeltaSeconds;
	const AV::Rocket::RocketState& St = RocketMovement->GetState();
	const bool bStepOut = (St.LegsOnGround > 0 || St.Phase == AV::Rocket::RocketPhase::Parked || St.Phase == AV::Rocket::RocketPhase::Clamped)
		&& St.Velocity.Length() < MaxStepOutSpeed && !St.bEngineRunning;
	if (ExitHeldSeconds >= (bStepOut ? ExitHoldSeconds : ForceExitHoldSeconds))
	{
		bExitHeld = false;
		ExitRocket(!bStepOut);
	}
}

// --- Controls and guidance -----------------------------------------------------------------------

bool AAVRocket::IsCockpitControlUsable(const AActor* Interactor) const
{
	return Interactor && (Interactor == this || Interactor == Occupant.Get());
}

void AAVRocket::Flash(const FString& Message, float Seconds)
{
	FlashText = Message;
	FlashSeconds = Seconds;
	UE_LOG(LogAVFlight, Log, TEXT("%s: %s"), *GetName(), *Message);
}

void AAVRocket::SetGuidance(AV::Rocket::RocketGuidance Mode)
{
	bDeorbitPending = false; // the pilot's choice replaces a planned burn
	AV::Rocket::RocketControls& C = RocketMovement->GetControls();
	C.Guidance = Mode;
	RocketMovement->Unpark();
	Flash(FString::Printf(TEXT("GUIDANCE %s"), UTF8_TO_TCHAR(AV::Rocket::GuidanceName(Mode))), 2.5f);
}

double AAVRocket::DefaultOrbitAltitude() const
{
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const AV::BodyEnvironmentModel* Model = Frames ? Frames->GetActiveEnvironmentModel() : nullptr;
	if (Model && Model->SeaLevelDensity > 0.0 && Model->ScaleHeight > 0.0)
	{
		// Where the density falls to 1e-7 kg/m³ (drag negligible for days), plus 20 km.
		const double Top = Model->ScaleHeight * FMath::Loge(Model->SeaLevelDensity / 1.0e-7);
		return FMath::Clamp(Top + 20000.0, 40000.0, 400000.0);
	}
	return 30000.0;
}

void AAVRocket::StartAscent(double TargetKm)
{
	bDeorbitPending = false;
	AV::Rocket::RocketControls& C = RocketMovement->GetControls();
	C.TargetApoapsis = TargetKm > 0.0 ? TargetKm * 1000.0 : DefaultOrbitAltitude();
	C.bEngineOn = true;
	C.bAutoStage = true;
	C.Guidance = AV::Rocket::RocketGuidance::Ascent;
	RocketMovement->Unpark();
	Flash(FString::Printf(TEXT("ASCENT TO %.0f KM"), C.TargetApoapsis / 1000.0), 3.0f);
}

void AAVRocket::StartLanding()
{
	AV::Rocket::RocketControls& C = RocketMovement->GetControls();
	C.bEngineOn = true;
	RocketMovement->Unpark();
	double Delay = 0.0;
	if (PlanDeorbit(Delay) && Delay > 1.0)
	{
		// Coast nose-forward until the burn point; Tick switches to Land then.
		C.Guidance = AV::Rocket::RocketGuidance::Prograde;
		C.Throttle = 0.0;
		bDeorbitPending = true;
		DeorbitAtSimTime = RocketMovement->GetState().Time + Delay;
		const int32 Secs = FMath::RoundToInt32(Delay);
		Flash(FString::Printf(TEXT("LAND: DEORBIT BURN IN %d:%02d (TOUCHDOWN ON LAND)"), Secs / 60, Secs % 60), 6.0f);
		return;
	}
	bDeorbitPending = false;
	C.Guidance = AV::Rocket::RocketGuidance::Land;
	Flash(TEXT("LAND: DEORBIT, ENTRY, LANDING BURN"), 3.0f);
}

double AAVRocket::GetDeorbitWaitSeconds() const
{
	return bDeorbitPending ? FMath::Max(0.0, DeorbitAtSimTime - RocketMovement->GetState().Time) : -1.0;
}

bool AAVRocket::PlanDeorbit(double& OutDelaySeconds)
{
	OutDelaySeconds = 0.0;
	bPlannedTouchdown = false;
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	const AV::BodyEnvironmentModel* Model = Frames ? Frames->GetActiveEnvironmentModel() : nullptr;
	const IAVPlanetSurface* Surface = (Registry && Frames) ? Registry->Get<IAVPlanetSurface>(Frames->GetActiveFrameId()) : nullptr;
	double SeaRadius = 0.0;
	if (!Model || !Surface || !Surface->HasSolidSurface())
	{
		UE_LOG(LogAVFlight, Log, TEXT("Rocket deorbit plan: no solid surface model here; burning now."));
		return false;
	}
	if (!Surface->GetSeaLevelRadius(SeaRadius))
	{
		UE_LOG(LogAVFlight, Log, TEXT("Rocket deorbit plan: no ocean on this world; burning now."));
		return false; // nothing to miss: land wherever the profile comes down
	}
	const AV::Rocket::RocketState& St = RocketMovement->GetState();
	const AV::FrameState& F = Frames->GetActiveFrameState();
	const AV::DVec3 Spin = F.Orientation.Unrotate(F.AngularVelocity);
	// The orbit from the state itself: St.Air is only refreshed by the next step, and a mission
	// starts the landing right after AV.Rocket.Orbit has placed the shuttle.
	const double MuBody = Model->SurfaceGravity * Model->Radius * Model->Radius;
	const AV::Rocket::OrbitInfo Orbit = AV::Rocket::ComputeOrbit(St.Position, St.Velocity + AV::Cross(Spin, St.Position), MuBody,
		Surface->GetMeanRadius());
	if (!Orbit.bClosed || Orbit.PeriapsisAltitude < 60000.0 || Orbit.Eccentricity > 0.05)
	{
		UE_LOG(LogAVFlight, Log, TEXT("Rocket deorbit plan: not in a settled circular orbit (PE %.1f km, e %.3f); burning now."),
			Orbit.PeriapsisAltitude / 1000.0, Orbit.Eccentricity);
		return false; // the shift model needs a near-circular orbit
	}
	const double Start = FPlatformTime::Seconds();
	AV::BodyEnvironmentModel M = *Model;
	M.Radius = Surface->GetMeanRadius();
	const AV::Rocket::RocketSpec& S = RocketMovement->GetPureSpec();
	const AV::Rocket::LandingPrediction P = AV::Rocket::PredictLanding(S, St, M, Spin);
	if (!P.bLanded)
	{
		UE_LOG(LogAVFlight, Warning, TEXT("Rocket deorbit plan: the predicted profile does not land; burning now."));
		return false;
	}
	const AV::DVec3 Vi = St.Velocity + AV::Cross(Spin, St.Position);
	const AV::DVec3 Normal = AV::Cross(St.Position, Vi).Normalized();
	const double MeanMotion = Vi.Length() / FMath::Max(1.0, St.Position.Length());
	const double Mean = Surface->GetMeanRadius();

	// Biomes where trees grow: the landing wants open ground (meadow, steppe, desert, beach, tundra),
	// because the last-minute site search only reaches about 120 m.
	TSet<FName> TreeBiomes;
	for (const FAVVegetationType& T : Surface->GetVegetationTypes())
	{
		if (T.Kind == EAVVegetationKind::Tree && !T.bAquatic)
		{
			TreeBiomes.Add(T.Biome);
		}
	}

	// Ground around a touchdown direction: 0 = water somewhere, 1 = dry, 2 = dry and open. The centre
	// and rings at 4 and 10 km must be dry (the prediction's few kilometres of error); the centre
	// and the 4 km ring must also be outside tree biomes for "open".
	auto Score = [Surface, Mean, &TreeBiomes](const AV::DVec3& Dir) -> int32
	{
		AV::DVec3 T1 = AV::Cross(Dir, AV::DVec3{0.0, 0.0, 1.0});
		if (T1.LengthSquared() < 1e-6)
		{
			T1 = AV::Cross(Dir, AV::DVec3{1.0, 0.0, 0.0});
		}
		T1 = T1.Normalized();
		const AV::DVec3 T2 = AV::Cross(Dir, T1);
		bool bOpen = true;
		auto Check = [Surface, &TreeBiomes, &bOpen](const AV::DVec3& D, bool bNeedOpen)
		{
			const FAVSurfacePoint Pt = Surface->QuerySurface(FVector3d(D.X, D.Y, D.Z), 3);
			// Near a biome edge the scatter mixes in the neighbour's plants (up to half of them), so a
			// desert point beside a forest still grows its trees: both biomes must be treeless.
			if (bNeedOpen && (TreeBiomes.Contains(Pt.Biome) || (Pt.SecondBiomeWeight > 0.02 && TreeBiomes.Contains(Pt.SecondBiome))))
			{
				bOpen = false;
			}
			return !Pt.bUnderwater && Pt.Height > 5.0;
		};
		if (!Check(Dir, true))
		{
			return 0;
		}
		for (const double Ring : {1500.0, 4000.0, 10000.0})
		{
			for (int32 K = 0; K < 8; ++K)
			{
				const double Ang = K * 0.25 * PI;
				if (!Check((Dir * Mean + (T1 * FMath::Cos(Ang) + T2 * FMath::Sin(Ang)) * Ring).Normalized(), Ring < 5000.0))
				{
					return 0;
				}
			}
		}
		return bOpen ? 2 : 1;
	};

	const double Horizon = 2.0 * FMath::Max(Orbit.Period, 600.0);
	int32 Tried = 0;
	double FirstDry = -1.0;
	for (double Delay = 0.0; Delay <= Horizon; Delay += 15.0)
	{
		++Tried;
		const AV::DVec3 Td = AV::Rocket::ShiftTouchdown(P, Normal, MeanMotion, Spin, Delay).Normalized();
		const int32 Sc = Score(Td);
		if (Sc == 1 && FirstDry < 0.0)
		{
			FirstDry = Delay;
			PlannedTouchdown = FVector3d(Td.X, Td.Y, Td.Z);
		}
		if (Sc == 2)
		{
			OutDelaySeconds = Delay;
			bPlannedTouchdown = true;
			PlannedTouchdown = FVector3d(Td.X, Td.Y, Td.Z);
			const FAVSurfacePoint Pt = Surface->QuerySurface(FVector3d(Td.X, Td.Y, Td.Z), 3);
			const FString Edge = Pt.SecondBiomeWeight > 0.02 ? FString::Printf(TEXT(" edging %s %.0f%%"), *Pt.SecondBiome.ToString(), Pt.SecondBiomeWeight * 100.0) : FString();
			UE_LOG(LogAVFlight, Log, TEXT("Rocket deorbit plan: burn in %.0f s, touchdown %.0f km downrange on open land (%s%s, %.0f m; %.0f s descent, %d burn times tried, %.0f ms)."),
				Delay, FMath::Acos(FMath::Clamp(AV::Dot(St.Position.Normalized(), P.Touchdown.Normalized()), -1.0, 1.0)) * Mean / 1000.0,
				*Pt.Biome.ToString(), *Edge, Pt.Height, P.Seconds, Tried, (FPlatformTime::Seconds() - Start) * 1000.0);
			return true;
		}
	}
	if (FirstDry >= 0.0)
	{
		OutDelaySeconds = FirstDry;
		bPlannedTouchdown = true;
		UE_LOG(LogAVFlight, Log, TEXT("Rocket deorbit plan: no open ground in reach; burn in %.0f s for dry land among trees (%d tried, %.0f ms)."),
			FirstDry, Tried, (FPlatformTime::Seconds() - Start) * 1000.0);
		return true;
	}
	UE_LOG(LogAVFlight, Warning, TEXT("Rocket deorbit plan: no burn time in the next %.0f s comes down on land (%d tried); burning now."), Horizon, Tried);
	return false;
}

bool AAVRocket::StageNow()
{
	AV::Rocket::RocketState& St = RocketMovement->GetMutableState();
	const AV::Rocket::RocketSpec& S = RocketMovement->GetPureSpec();
	if (St.Phase != AV::Rocket::RocketPhase::Flying)
	{
		Flash(TEXT("STAGING ONLY IN FLIGHT"), 2.5f);
		return false;
	}
	if (!AV::Rocket::SeparateStage(S, St))
	{
		Flash(TEXT("NO STAGE LEFT TO DROP"), 2.5f);
		return false;
	}
	return true; // the movement component sees the separation on its next step and spawns the debris
}

void AAVRocket::Refit(bool bFullStack)
{
	if (bFullStack)
	{
		RocketMovement->ClearDebris();
	}
	RocketMovement->ResetOnGround(bFullStack);
	Soot01 = 0.0f;
	BurnSeconds = 0.0f;
	Frost01 = bFullStack ? 1.0f : 0.0f;
	LastFailure.Reset();
	ShownFirstStage = -1;
	UpdateStackVisibility();
}

void AAVRocket::OperateCockpitControl(EAVCockpitControl Control)
{
	AV::Rocket::RocketControls& C = RocketMovement->GetControls();
	switch (Control)
	{
	case EAVCockpitControl::EngineMaster:
		C.bEngineOn = !C.bEngineOn;
		Flash(C.bEngineOn ? TEXT("ENGINES ARMED") : TEXT("ENGINES SAFE"), 2.0f);
		break;
	case EAVCockpitControl::AssistMode:
	{
		using AV::Rocket::RocketGuidance;
		const RocketGuidance Order[] = {RocketGuidance::Off, RocketGuidance::Hold, RocketGuidance::Prograde, RocketGuidance::Retrograde,
			RocketGuidance::Vertical};
		constexpr int32 NumOrder = 5;
		int32 Next = 1;
		for (int32 I = 0; I < NumOrder; ++I)
		{
			if (Order[I] == C.Guidance)
			{
				Next = (I + 1) % NumOrder;
			}
		}
		SetGuidance(Order[Next]);
		break;
	}
	case EAVCockpitControl::Rcs:
		C.bRcs = !C.bRcs;
		Flash(C.bRcs ? TEXT("RCS ON") : TEXT("RCS OFF"), 2.0f);
		break;
	case EAVCockpitControl::Stage:
		if (StageArmedSeconds > 0.0f)
		{
			StageArmedSeconds = 0.0f;
			StageNow();
		}
		else
		{
			StageArmedSeconds = 3.0f;
			Flash(TEXT("STAGE ARMED - PRESS AGAIN"), 3.0f);
		}
		break;
	case EAVCockpitControl::LandingLight:
		bLights = !bLights;
		LandingLight->SetVisibility(bLights);
		break;
	default: break;
	}
	RocketMovement->Unpark();
}

void AAVRocket::UpdateCockpitFocus()
{
	FocusedControl.Reset();
	if (!Occupant.IsValid() || bChaseCamera)
	{
		PublishCockpitPrompt();
		return;
	}
	const FVector Start = PilotCamera->GetComponentLocation();
	const FVector End = Start + PilotCamera->GetForwardVector() * (1.4f * RocketUUPerMetre);
	FCollisionQueryParams Params(SCENE_QUERY_STAT(AVRocketCockpitFocus), false);
	float Best = TNumericLimits<float>::Max();
	auto Consider = [&](UPrimitiveComponent* C, float AcceptCm)
	{
		if (!C || !C->IsVisible())
		{
			return;
		}
		FHitResult Hit;
		const FVector Closest = FMath::ClosestPointOnSegment(C->GetComponentLocation(), Start, End);
		const float Miss = static_cast<float>(FVector::Dist(Closest, C->GetComponentLocation()));
		if (C->LineTraceComponent(Hit, Start, End, Params) || Miss < AcceptCm)
		{
			const float D = static_cast<float>(FVector::Dist(Start, Closest)) + Miss * 4.0f;
			if (D < Best)
			{
				Best = D;
				FocusedControl = C;
			}
		}
	};
	for (UAVCockpitControlComponent* C : CockpitControls)
	{
		Consider(C, 2.5f);
	}
	ExternalControls.RemoveAll([](const TWeakObjectPtr<UPrimitiveComponent>& W) { return !W.IsValid(); });
	for (const TWeakObjectPtr<UPrimitiveComponent>& W : ExternalControls)
	{
		Consider(W.Get(), 1.2f);
	}
	PublishCockpitPrompt();
}

// --- Per step: cockpit bus -----------------------------------------------------------------------

void AAVRocket::OnRocketStepped(double StepSeconds)
{
	UpdateCockpitState();
	if (UAVEventBus* Bus = UAVEventBus::Get(this))
	{
		FAVCockpitStateEvent Event;
		Event.VehicleId = GetFName();
		Event.State = CockpitState;
		Bus->Publish(Event);
	}
}

void AAVRocket::UpdateCockpitState()
{
	const AV::Rocket::RocketState& St = RocketMovement->GetState();
	const AV::Rocket::RocketSpec& S = RocketMovement->GetPureSpec();
	const AV::Rocket::RocketControls& C = RocketMovement->GetControls();
	const AV::DVec3 Up = St.Position.Normalized();
	const double R = St.Position.Length();

	double Datum = RocketMovement->GetBodyRadius();
	if (const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this))
	{
		const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
		if (const IAVPlanetSurface* Surface = Registry ? Registry->Get<IAVPlanetSurface>(Frames->GetActiveFrameId()) : nullptr)
		{
			double Sea = 0.0;
			Datum = Surface->GetSeaLevelRadius(Sea) ? Sea : Surface->GetMeanRadius();
		}
	}
	if (const UAVUniversalClockSubsystem* Clock = UAVUniversalClockSubsystem::Get(this))
	{
		CockpitState.UniversalTime = Clock->GetUniversalTime();
	}
	const AV::Rocket::RocketAir& Air = St.Air;
	CockpitState.TrueAirspeed = Air.TrueAirspeed;
	CockpitState.GroundSpeed = St.Velocity.Length();
	CockpitState.AltitudeASL = R - Datum;
	const double Ground = RocketMovement->GetGroundDistance();
	CockpitState.AltitudeAGL = Ground < 1.0e8 ? FMath::Max(0.0, Ground) : CockpitState.AltitudeASL;
	CockpitState.VerticalSpeed = AV::Dot(St.Velocity, Up);
	const AV::Flight::HorizonAttitude H = AV::Flight::ComputeHorizon(St.Position, St.Orientation);
	CockpitState.HorizonAttitude = FRotator(H.Pitch * AV::Flight::RadToDeg, H.Heading * AV::Flight::RadToDeg, H.Roll * AV::Flight::RadToDeg);
	CockpitState.AngleOfAttack = static_cast<float>(Air.FlowAngle * AV::Flight::RadToDeg);
	CockpitState.LoadFactorG = static_cast<float>(Air.LoadFactor);
	CockpitState.Throttle01 = static_cast<float>(St.ThrottleActual);
	const double StageProp = S.Stages[St.FirstStage].PropMass;
	CockpitState.Fuel01 = StageProp > 0.0 ? static_cast<float>(St.Propellant[St.FirstStage] / StageProp) : 0.0f;
	CockpitState.bGearDown = St.IsShipOnly(S);
	CockpitState.bStallWarning = false;
	CockpitState.CabinSeal01 = 1.0f;
	auto Heat = [](const AV::Rocket::ThermalNode& N, double Limit) { return (N.Temperature - 300.0) / FMath::Max(1.0, Limit - 300.0); };
	const double HeatMax = FMath::Max(FMath::Max(Heat(St.Nose, S.Thermal.NoseLimit), Heat(St.Belly, S.Thermal.BellyLimit)),
		FMath::Max(Heat(St.Dorsal, S.Thermal.DorsalLimit), Heat(St.Base, S.Thermal.BaseLimit)));
	CockpitState.Heating01 = static_cast<float>(FMath::Clamp(HeatMax, 0.0, 1.0));
	CockpitState.ExternalPressure = Air.Pressure;
	CockpitState.ExternalTemperature = Air.Temperature;
	CockpitState.HullIntegrity01 = static_cast<float>(St.Integrity);
	const double QAlphaShare = Air.QAlpha / FMath::Max(1.0, S.Stages[St.FirstStage].QAlphaLimit);
	CockpitState.HullStress01 = static_cast<float>(FMath::Clamp(FMath::Max(FMath::Max(QAlphaShare, Air.LoadFactor / S.Aero.MaxLoadG), HeatMax), 0.0, 1.5));
	CockpitState.bAirData = Air.Density > 1e-4;
	CockpitState.StallSpeed = 0.0f;
	CockpitState.NeverExceedSpeed = 0.0f;
	CockpitState.Mach = static_cast<float>(Air.Mach);
	CockpitState.AirDensity = static_cast<float>(Air.Density);
	CockpitState.EngineSpool01 = static_cast<float>(St.ThrottleActual);
	CockpitState.DriveSpool01 = 0.0f;
	CockpitState.RcsAuthority01 = S.Rcs.PropMass > 0.0 ? static_cast<float>(St.RcsPropellant / S.Rcs.PropMass) : 0.0f;
	CockpitState.GearExtension01 = St.IsShipOnly(S) ? 1.0f : 0.0f;
	CockpitState.FlapStage = 0;
	CockpitState.MaxFlapStage = 0;
	CockpitState.bEngineOn = C.bEngineOn;
	CockpitState.bDriveArmed = false;
	CockpitState.bParkingBrake = St.Phase == AV::Rocket::RocketPhase::Clamped;
	CockpitState.bLandingLight = bLights;
	CockpitState.bOnGround = St.LegsOnGround > 0 || St.bHullContact || St.Phase == AV::Rocket::RocketPhase::Parked
		|| St.Phase == AV::Rocket::RocketPhase::Clamped;
	CockpitState.bCrashed = St.Phase == AV::Rocket::RocketPhase::Destroyed;
	const FString Phase = UTF8_TO_TCHAR(AV::Rocket::GuidancePhaseName(St.Gd.Phase));
	CockpitState.AssistMode = Phase.IsEmpty() ? FString(UTF8_TO_TCHAR(AV::Rocket::GuidanceName(C.Guidance)))
		: FString::Printf(TEXT("%s %s"), UTF8_TO_TCHAR(AV::Rocket::GuidanceName(C.Guidance)), *Phase);
	CockpitState.bExternalView = bChaseCamera;
	CockpitState.bHasEngine = true;
	CockpitState.bHasFuel = true;
	CockpitState.bHasGear = St.IsShipOnly(S);
	CockpitState.bAglValid = Ground < 1.0e8;
}

// --- Per frame -----------------------------------------------------------------------------------

void AAVRocket::Tick(float DeltaSeconds)
{
	Super::Tick(DeltaSeconds);
	AV_SCOPE_CYCLE(STAT_AV_RocketTick, AetherVoxel_RocketTick);

	if (BuiltWindingSign != (CVarRocketFlipWinding.GetValueOnGameThread() == 0 ? 1 : -1))
	{
		RebuildMeshes();
	}

	UploadNextDetail();

	if (bPilotAboard && !Occupant.IsValid())
	{
		bPilotAboard = false;
		UE_LOG(LogAVFlight, Warning, TEXT("%s: the pilot's body is gone (destroyed while seated); hold F to step out with a new one."), *GetName());
	}
	AV::Rocket::RocketControls& C = RocketMovement->GetControls();
	if (Occupant.IsValid())
	{
		C.Pitch = PitchInput;
		C.Yaw = YawInput;
		C.Roll = RollInput;
		if (ThrottleInput != 0.0f)
		{
			C.Throttle = FMath::Clamp(C.Throttle + static_cast<double>(ThrottleInput * ThrottleRate * DeltaSeconds), 0.0, 1.0);
		}
		if (FMath::Abs(PitchInput) + FMath::Abs(YawInput) + FMath::Abs(RollInput) + FMath::Abs(ThrottleInput) > 0.0f)
		{
			RocketMovement->Unpark();
		}
	}
	else
	{
		// Nobody aboard: the sticks centre; guidance (console commands, a mission in flight) keeps flying.
		C.Pitch = C.Yaw = C.Roll = 0.0;
	}

	if (bDeorbitPending && RocketMovement->GetState().Time >= DeorbitAtSimTime)
	{
		bDeorbitPending = false;
		C.Guidance = AV::Rocket::RocketGuidance::Land;
		C.bEngineOn = true;
		RocketMovement->Unpark();
		Flash(TEXT("LAND: DEORBIT BURN"), 3.0f);
		UE_LOG(LogAVFlight, Log, TEXT("%s: planned deorbit burn starts."), *GetName());
	}
	StageArmedSeconds = FMath::Max(0.0f, StageArmedSeconds - DeltaSeconds);
	FlashSeconds = FMath::Max(0.0f, FlashSeconds - DeltaSeconds);
	const AV::Rocket::RocketState& St = RocketMovement->GetState();
	const FString Failure = UTF8_TO_TCHAR(AV::Rocket::FailureName(St.Failure));
	if (Failure != LastFailure)
	{
		LastFailure = Failure;
		if (!Failure.IsEmpty())
		{
			Flash(FString::Printf(TEXT("VEHICLE LOST: %s"), *Failure), 30.0f);
		}
	}

	UpdateStackVisibility();
	UpdateBoarding();
	UpdateExitHold(DeltaSeconds);
	UpdateVisuals(DeltaSeconds);
	UpdateCockpitFocus();

	InstrumentTimer += DeltaSeconds;
	// 15 Hz with a pilot aboard; an empty cockpit's panels only need a slow refresh.
	if (InstrumentTimer >= (Occupant.IsValid() ? 1.0f / 15.0f : 1.0f))
	{
		InstrumentTimer = 0.0f;
		UpdateInstruments();
	}
}

void AAVRocket::UpdateVisuals(float DeltaSeconds)
{
	const AV::Rocket::RocketState& St = RocketMovement->GetState();
	const AV::Rocket::RocketSpec& S = RocketMovement->GetPureSpec();

	Head->SetRelativeRotation(HeadBase * FRotator(HeadPitch, HeadYaw, 0.0f).Quaternion());
	// Chase view: from the dorsal side, the nose up the screen; the mouse orbits it.
	const FQuat ChaseBase = FRotationMatrix::MakeFromXZ(FVector(0.0, 0.0, -1.0), FVector(1.0, 0.0, 0.0)).ToQuat();
	ChaseArm->SetRelativeRotation(ChaseBase * FRotator(-8.0f + HeadPitch * 0.5f, HeadYaw, 0.0f).Quaternion());

	// Flaps on their hinges.
	for (int32 I = 0; I < Flaps.Num() && I < AV::Rocket::NumFlaps; ++I)
	{
		AV::DVec3 Pivot;
		AV::DQuat Rot;
		AV::Rocket::Mesh::FlapPlacement(S, I, St.FlapExposure[I], Pivot, Rot);
		Flaps[I]->SetRelativeLocationAndRotation(RocketUU(Pivot), AV::ToFQuat(Rot));
	}

	// Engines of the burning stage swing with the gimbal (pitch/yaw common, roll differential on the ring).
	const bool bBoosterBurning = St.FirstStage == 0 && S.ShipIndex() > 0;
	const TArray<TObjectPtr<UProceduralMeshComponent>>& Burning = bBoosterBurning ? BoosterEngines : ShipEngines;
	const int32 PlumeBase = bBoosterBurning ? 0 : BoosterEngines.Num();
	const AV::Rocket::EngineSpec& E = S.Stages[St.FirstStage].Engine;
	const double Thr = St.ThrottleActual;
	const double Vac = 1.0 - FMath::Clamp(St.Air.Pressure / AV::Rocket::SeaLevelPressureRef, 0.0, 1.0);
	for (int32 I = 0; I < Burning.Num(); ++I)
	{
		UProceduralMeshComponent* Eng = Burning[I];
		const FVector Mount = Eng->GetRelativeLocation() / RocketUUPerMetre;
		const FVector2D Ring(Mount.Y, Mount.Z);
		const FVector2D Tangent = Ring.Size() > 1e-3 ? FVector2D(-Ring.Y, Ring.X) / Ring.Size() : FVector2D::ZeroVector;
		const FVector Dir = FVector(1.0, St.GimbalY + Tangent.X * St.GimbalRoll, St.GimbalZ + Tangent.Y * St.GimbalRoll).GetSafeNormal();
		Eng->SetRelativeRotation(FQuat::FindBetweenNormals(FVector::ForwardVector, Dir));
	}
	// Plumes: length with throttle, wider and longer as the air thins (under-expanded exhaust).
	for (int32 I = 0; I < Plumes.Num(); ++I)
	{
		const bool bThis = I >= PlumeBase && I < PlumeBase + Burning.Num();
		const bool bOn = bThis && Thr > 0.02 && St.Phase != AV::Rocket::RocketPhase::Destroyed;
		UProceduralMeshComponent* P = Plumes[I];
		if (P->IsVisible() != bOn)
		{
			P->SetVisibility(bOn);
		}
		if (!bOn)
		{
			continue;
		}
		const double Length = (bBoosterBurning ? 9.0 : 6.0) * (0.35 + 0.65 * Thr) * (1.0 + 2.0 * Vac);
		const double Radius = E.ExitRadius * (0.8 + 0.2 * Thr) * (1.0 + 1.6 * Vac);
		P->SetRelativeScale3D(FVector(Length, Radius, Radius));
		if (PlumeMIDs.IsValidIndex(I) && PlumeMIDs[I])
		{
			const float Flicker = 0.92f + 0.08f * FMath::Sin(static_cast<float>(St.Time) * 61.0f + I * 1.7f);
			PlumeMIDs[I]->SetScalarParameterValue(TEXT("Glow"), static_cast<float>(Thr) * Flicker);
			PlumeMIDs[I]->SetScalarParameterValue(TEXT("Throttle"), static_cast<float>(Thr));
			PlumeMIDs[I]->SetScalarParameterValue(TEXT("Vacuum"), static_cast<float>(Vac));
		}
	}
	const bool bExhaust = Thr > 0.02 && St.Phase != AV::Rocket::RocketPhase::Destroyed;
	// Touch the light only when something changes: re-sending it every frame churned the GPU-scene light
	// data (a "GPU Scene Lights is stale" ensure showed up in long runs).
	if (ExhaustLight->IsVisible() != bExhaust)
	{
		ExhaustLight->SetVisibility(bExhaust);
	}
	if (bExhaust)
	{
		const float Want = static_cast<float>(4.0e5 * Thr * (bBoosterBurning ? 1.0 : 0.45));
		if (FMath::Abs(Want - ExhaustLight->Intensity) > 0.03f * FMath::Max(Want, 1.0f))
		{
			ExhaustLight->SetIntensity(Want);
		}
		const FVector Where = FVector(E.ExitX - 3.0, 0.0, 0.0) * RocketUUPerMetre; // ExitX is a vehicle x
		if (!ExhaustLight->GetRelativeLocation().Equals(Where, 1.0))
		{
			ExhaustLight->SetRelativeLocation(Where);
		}
	}

	// Surface state for the materials.
	if (bExhaust)
	{
		BurnSeconds += DeltaSeconds * static_cast<float>(Thr);
	}
	Soot01 = FMath::Clamp(BurnSeconds / 300.0f, 0.0f, 1.0f);
	const bool bCold = St.Phase == AV::Rocket::RocketPhase::Clamped && St.Propellant[St.FirstStage] > 0.5 * S.Stages[St.FirstStage].PropMass;
	Frost01 = FMath::FInterpConstantTo(Frost01, bCold ? 1.0f : 0.0f, DeltaSeconds, bCold ? 0.01f : 0.03f);
	auto Heat = [](const AV::Rocket::ThermalNode& N, double Limit) { return static_cast<float>(FMath::Clamp((N.Temperature - 300.0) / FMath::Max(1.0, Limit - 300.0), 0.0, 1.5)); };
	const float HeatTiles = FMath::Max(Heat(St.Belly, S.Thermal.BellyLimit), Heat(St.Nose, S.Thermal.NoseLimit));
	const float HeatSteel = Heat(St.Dorsal, S.Thermal.DorsalLimit);
	const float HeatBase = Heat(St.Base, S.Thermal.BaseLimit);
	const float Damage = static_cast<float>(1.0 - St.Integrity);
	for (UMaterialInstanceDynamic* MID : SkinMIDs)
	{
		if (!MID)
		{
			continue;
		}
		MID->SetScalarParameterValue(TEXT("HeatTiles"), HeatTiles);
		MID->SetScalarParameterValue(TEXT("HeatSteel"), HeatSteel);
		MID->SetScalarParameterValue(TEXT("HeatBase"), HeatBase);
		MID->SetScalarParameterValue(TEXT("Soot"), Soot01);
		MID->SetScalarParameterValue(TEXT("Frost"), Frost01);
		MID->SetScalarParameterValue(TEXT("Damage"), Damage);
	}
	if (DetailMID)
	{
		FVector Up = -RocketMovement->GetEnvironment().Gravity.GetSafeNormal();
		if (Up.IsNearlyZero())
		{
			Up = GetActorForwardVector(); // the nose
		}
		DetailMID->SetVectorParameterValue(TEXT("LocalUp"), FLinearColor(Up.X, Up.Y, Up.Z, 0.0f));
		DetailMID->SetScalarParameterValue(TEXT("SkinHeat"), HeatSteel);
		DetailMID->SetScalarParameterValue(TEXT("Soot"), Soot01);
		DetailMID->SetScalarParameterValue(TEXT("Frost"), 0.0f); // legs, rails and brackets sit off the cold tank walls
		DetailMID->SetScalarParameterValue(TEXT("Damage"), 0.6f * Damage);
	}
	const float NozzleHeat = static_cast<float>(FMath::Clamp((St.NozzleTemperature - 300.0) / 1400.0, 0.0, 1.0));
	for (int32 I = 0; I < NozzleMIDs.Num(); ++I)
	{
		if (UMaterialInstanceDynamic* MID = NozzleMIDs[I])
		{
			const bool bThis = I >= PlumeBase && I < PlumeBase + Burning.Num();
			MID->SetScalarParameterValue(TEXT("NozzleHeat"), bThis ? NozzleHeat : 0.0f);
			MID->SetScalarParameterValue(TEXT("Soot"), Soot01);
		}
	}
}

void AAVRocket::UpdateInstruments()
{
	const AV::Rocket::RocketState& St = RocketMovement->GetState();
	const AV::Rocket::RocketSpec& S = RocketMovement->GetPureSpec();
	const AV::Rocket::RocketControls& C = RocketMovement->GetControls();
	const AV::Rocket::RocketAir& Air = St.Air;
	const FAVCockpitState& CS = CockpitState;

	FlightText->SetText(FText::FromString(FString::Printf(
		TEXT("ALT %s<br>AGL %s<br>SPD %.0f m/s  M %.2f<br>V/S %+.1f m/s<br>Q %.1f kPa  %.1f g<br>THR %3.0f%%  %s<br>PROP %3.0f%%  RCS %3.0f%%"),
		*RocketDistance(CS.AltitudeASL), CS.bAglValid ? *RocketDistance(CS.AltitudeAGL) : TEXT("--"), Air.Orbit.Speed, Air.Mach,
		CS.VerticalSpeed, Air.Qbar / 1000.0, Air.LoadFactor, St.ThrottleActual * 100.0, C.bEngineOn ? TEXT("ARM") : TEXT("SAFE"),
		CS.Fuel01 * 100.0f, CS.RcsAuthority01 * 100.0f)));

	const AV::Rocket::OrbitInfo& O = Air.Orbit;
	OrbitText->SetText(FText::FromString(FString::Printf(
		TEXT("AP %s  T-%s<br>PE %s  T-%s<br>ECC %.3f%s<br>DV %.0f m/s (stage %.0f)<br>STAGE %d/%d  %s<br>%s"),
		O.ApoapsisAltitude >= 0.0 ? *RocketDistance(O.ApoapsisAltitude) : TEXT("ESCAPE"), *RocketTime(O.TimeToApoapsis),
		*RocketDistance(O.PeriapsisAltitude), *RocketTime(O.TimeToPeriapsis), O.Eccentricity, (O.bClosed && O.PeriapsisAltitude > 0.0) ? TEXT("  ORBIT") : TEXT(""),
		Air.DeltaV, Air.StageDeltaV, St.FirstStage + 1, S.NumStages, UTF8_TO_TCHAR(S.Stages[St.FirstStage].Name),
		*CS.AssistMode)));

	FString Warn;
	if (!LastFailure.IsEmpty())
	{
		Warn = FString::Printf(TEXT("VEHICLE LOST: %s<br>AV.Rocket.Repair to refit"), *LastFailure);
	}
	else
	{
		TArray<FString> Lines;
		if (FlashSeconds > 0.0f && !FlashText.IsEmpty()) { Lines.Add(FlashText); }
		if (St.Phase == AV::Rocket::RocketPhase::Clamped) { Lines.Add(TEXT("CLAMPS LOCKED")); }
		if (CS.HullStress01 > 0.8f) { Lines.Add(TEXT("STRUCTURE")); }
		if (CS.Heating01 > 0.7f) { Lines.Add(TEXT("HEAT")); }
		if (Air.Qbar > S.Guidance.MaxQ * 0.95) { Lines.Add(TEXT("MAX Q")); }
		if (CS.Fuel01 < 0.1f && St.FirstStage == S.ShipIndex()) { Lines.Add(TEXT("LOW PROPELLANT")); }
		if (CS.RcsAuthority01 < 0.15f) { Lines.Add(TEXT("RCS LOW")); }
		if (!C.bRcs) { Lines.Add(TEXT("RCS OFF")); }
		if (StageArmedSeconds > 0.0f) { Lines.Add(TEXT("STAGE ARMED")); }
		Warn = FString::Join(Lines, TEXT("<br>"));
	}
	Annunciator->SetText(FText::FromString(Warn));

	for (UAVCockpitControlComponent* Ctl : CockpitControls)
	{
		switch (Ctl->Control)
		{
		case EAVCockpitControl::EngineMaster: Ctl->SetVisualState(C.bEngineOn, C.bEngineOn ? 1.0f : 0.0f); break;
		case EAVCockpitControl::AssistMode: Ctl->SetVisualState(C.Guidance != AV::Rocket::RocketGuidance::Off, static_cast<float>(C.Guidance) / 6.0f); break;
		case EAVCockpitControl::Rcs: Ctl->SetVisualState(C.bRcs, C.bRcs ? 1.0f : 0.0f); break;
		case EAVCockpitControl::Stage: Ctl->SetVisualState(StageArmedSeconds > 0.0f, StageArmedSeconds > 0.0f ? 1.0f : 0.0f); break;
		case EAVCockpitControl::LandingLight: Ctl->SetVisualState(bLights, bLights ? 1.0f : 0.0f); break;
		default: break;
		}
	}
}

void AAVRocket::CollectOverlay(TArray<FString>& Lines) const
{
	const AV::Rocket::RocketState& St = RocketMovement->GetState();
	const AV::Rocket::RocketAir& Air = St.Air;
	const AV::Rocket::RocketControls& C = RocketMovement->GetControls();
	const FAVCockpitState& CS = CockpitState;
	Lines.Add(FString::Printf(TEXT("Rocket %s: %s%s  stage %d  %s  ALT %.0f  AGL %.0f  V %.1f (inertial %.0f) m/s  V/S %+.1f  M %.2f  q %.1f kPa  %.1fg"),
		*GetName(), RocketPhaseName(St.Phase), Occupant.IsValid() ? TEXT(" (piloted)") : TEXT(""), St.FirstStage,
		*CS.AssistMode, CS.AltitudeASL, CS.AltitudeAGL, CS.GroundSpeed, Air.Orbit.Speed, CS.VerticalSpeed, Air.Mach, Air.Qbar / 1000.0,
		Air.LoadFactor));
	Lines.Add(FString::Printf(TEXT("  thr %.0f%% (cmd %.0f%%%s)  thrust %.0f kN  mass %.0f kg  T/W %.2f  prop %.0f kg  rcs %.0f kg  dV %.0f m/s  AP %.1f km PE %.1f km e %.3f%s"),
		St.ThrottleActual * 100.0, C.Throttle * 100.0, C.bEngineOn ? TEXT(" armed") : TEXT(""), Air.Thrust / 1000.0, Air.Mass, Air.TWR,
		St.Propellant[St.FirstStage], St.RcsPropellant, Air.DeltaV, Air.Orbit.ApoapsisAltitude / 1000.0, Air.Orbit.PeriapsisAltitude / 1000.0,
		Air.Orbit.Eccentricity, Air.Orbit.bClosed ? TEXT(" closed") : TEXT("")));
	Lines.Add(FString::Printf(TEXT("  flow %.0f deg  qa %.0f Pa  nose %.0f K  belly %.0f K  dorsal %.0f K  base %.0f K  integrity %.0f%%  legs %d%s  flaps %.2f %.2f %.2f %.2f  debris %d%s"),
		Air.FlowAngle * AV::Flight::RadToDeg, Air.QAlpha, St.Nose.Temperature, St.Belly.Temperature, St.Dorsal.Temperature, St.Base.Temperature,
		St.Integrity * 100.0, St.LegsOnGround, St.bHullContact ? TEXT(" +hull") : TEXT(""), St.FlapExposure[0], St.FlapExposure[1],
		St.FlapExposure[2], St.FlapExposure[3], RocketMovement->GetDebris().Num(),
		LastFailure.IsEmpty() ? TEXT("") : *FString::Printf(TEXT("  FAILURE %s"), *LastFailure)));
}

#undef LOCTEXT_NAMESPACE
