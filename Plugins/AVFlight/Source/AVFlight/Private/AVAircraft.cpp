// Copyright AetherVoxel. All rights reserved.

#include "AVAircraft.h"
#include "AVNaniteTwins.h"
#include "AVAircraftSpec.h"
#include "AVFlightModule.h"
#include "AVFlightMovementComponent.h"
#include "AVFlightStats.h"
#include "AVCoreConversions.h"
#include "AVHardSurfaceUpload.h"
#include "Pure/AVAircraftMesh.h"
#include "Contracts/AVPlanetSurface.h"
#include "Contracts/AVSeatOccupant.h"
#include "Contracts/AVWeatherQuery.h"
#include "Debug/AVDebugSubsystem.h"
#include "Events/AVCoreEvents.h"
#include "Events/AVEventBus.h"
#include "Frames/AVFrameAnchorComponent.h"
#include "Frames/AVFrameSubsystem.h"
#include "Services/AVServiceRegistry.h"
#include "Time/AVUniversalClockSubsystem.h"

#include "Async/Async.h"
#include "Async/Future.h"
#include "Camera/CameraComponent.h"
#include "Components/BoxComponent.h"
#include "Components/PointLightComponent.h"
#include "Components/SpotLightComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Components/TextRenderComponent.h"
#include "Engine/CollisionProfile.h"
#include "Engine/LocalPlayer.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "EnhancedInputComponent.h"
#include "EnhancedInputSubsystems.h"
#include "GameFramework/PlayerController.h"
#include "GameFramework/SpringArmComponent.h"
#include "InputAction.h"
#include "InputMappingContext.h"
#include "InputModifiers.h"
#include "InputCoreTypes.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Materials/MaterialInterface.h"
#include "ProceduralMeshComponent.h"
#include "UObject/ConstructorHelpers.h"

#define LOCTEXT_NAMESPACE "AVFlight"

static TAutoConsoleVariable<int32> CVarFlightFlipWinding(
	TEXT("AV.Flight.FlipWinding"), 0,
	TEXT("1 = build the generated airframe with the opposite triangle winding. Default 0 is Unreal's front face, as for the saucer and rocket."));

/** The default aircraft's geometry, built once (on a worker when prewarmed). Game thread only, but for the worker's own build. */
struct FAVAircraftGeometry
{
	AV::Flight::AircraftSpec Spec;
	bool bRightHanded = false;
	AV::Flight::Mesh::AircraftMeshSet Meshes;

	using FPtr = TSharedPtr<const FAVAircraftGeometry, ESPMode::ThreadSafe>;

	static FPtr Build(const AV::Flight::AircraftSpec& Spec, bool bRightHanded)
	{
		TSharedPtr<FAVAircraftGeometry, ESPMode::ThreadSafe> G = MakeShared<FAVAircraftGeometry, ESPMode::ThreadSafe>();
		G->Spec = Spec;
		G->bRightHanded = bRightHanded;
		G->Meshes = AV::Flight::Mesh::BuildAircraftMeshes(Spec, bRightHanded);
		return G;
	}

	/** Only the gear legs shape the mesh: does this geometry fit the spec? */
	bool Fits(const AV::Flight::AircraftSpec& Other, bool bInRightHanded) const
	{
		bool bOk = bRightHanded == bInRightHanded && Spec.NumContacts == Other.NumContacts;
		for (int32 I = 0; bOk && I < Spec.NumContacts; ++I)
		{
			const AV::Flight::ContactSpec &A = Spec.Contacts[I], &B = Other.Contacts[I];
			bOk = A.Kind == B.Kind && (A.Attach - B.Attach).Length() < 1e-6 && FMath::IsNearlyEqual(A.Length, B.Length, 1e-6)
				&& FMath::IsNearlyEqual(A.WheelRadius, B.WheelRadius, 1e-6);
		}
		return bOk;
	}
};

static TFuture<FAVAircraftGeometry::FPtr> GAircraftGeometryJob;
static FAVAircraftGeometry::FPtr GAircraftGeometry;

static FAVAircraftGeometry::FPtr GetAircraftGeometry(const AV::Flight::AircraftSpec& Spec, bool bRightHanded)
{
	check(IsInGameThread());
	if (GAircraftGeometryJob.IsValid())
	{
		GAircraftGeometry = GAircraftGeometryJob.Get();
		GAircraftGeometryJob.Reset();
	}
	if (!GAircraftGeometry.IsValid() || !GAircraftGeometry->Fits(Spec, bRightHanded))
	{
		GAircraftGeometry = FAVAircraftGeometry::Build(Spec, bRightHanded);
	}
	return GAircraftGeometry;
}

namespace
{
	constexpr float UUPerMetre = 100.0f; // metres -> UU

	const TCHAR* AssistName(AV::Flight::AssistMode Mode)
	{
		switch (Mode)
		{
		case AV::Flight::AssistMode::Direct: return TEXT("DIRECT");
		case AV::Flight::AssistMode::Stability: return TEXT("STAB");
		default: return TEXT("ASSIST");
		}
	}

	const TCHAR* PhaseName(AV::Flight::FlightPhase Phase)
	{
		switch (Phase)
		{
		case AV::Flight::FlightPhase::Parked: return TEXT("parked");
		case AV::Flight::FlightPhase::Grounded: return TEXT("ground");
		case AV::Flight::FlightPhase::Airborne: return TEXT("airborne");
		default: return TEXT("CRASHED");
		}
	}
}

// --- Construction --------------------------------------------------------------------------------

AAVAircraft::AAVAircraft(const FObjectInitializer& ObjectInitializer)
	: Super(ObjectInitializer)
{
	PrimaryActorTick.bCanEverTick = true;
	PrimaryActorTick.TickGroup = TG_PrePhysics;
	CreateDefaultSubobject<UAVNaniteTwins>(TEXT("NaniteTwins")); // draws the generated parts with Nanite where they are baked
	AutoPossessPlayer = EAutoReceiveInput::Disabled;
	AutoPossessAI = EAutoPossessAI::Disabled;
	bFindCameraComponentWhenViewTarget = true;

	static ConstructorHelpers::FObjectFinder<UStaticMesh> CubeF(TEXT("/Engine/BasicShapes/Cube.Cube"));
	static ConstructorHelpers::FObjectFinder<UStaticMesh> CylinderF(TEXT("/Engine/BasicShapes/Cylinder.Cylinder"));
	static ConstructorHelpers::FObjectFinder<UStaticMesh> SphereF(TEXT("/Engine/BasicShapes/Sphere.Sphere"));
	UStaticMesh* Cube = CubeF.Object;
	UStaticMesh* Cylinder = CylinderF.Object;
	UStaticMesh* Sphere = SphereF.Object;

	Hull = CreateDefaultSubobject<UBoxComponent>(TEXT("Hull"));
	Hull->SetBoxExtent(FVector(2.9f * UUPerMetre, 0.65f * UUPerMetre, 0.7f * UUPerMetre));
	Hull->SetCollisionProfileName(UCollisionProfile::BlockAllDynamic_ProfileName);
	Hull->SetMobility(EComponentMobility::Movable);
	Hull->SetHiddenInGame(true);
	Hull->SetCanEverAffectNavigation(false);
	RootComponent = Hull;

	// The fuselage box ends at the tail and has no wings: these keep a walker out of the rest of the airframe.
	// Solid to pawns only, and of a type that ground traces, wheels and the obstacle sweep don't look for.
	struct FAirframeBox { const TCHAR* Name; FVector Centre, Half; };
	const FAirframeBox Airframe[] = {
		{TEXT("WingBlock"), FVector(-0.375, 0.0, -0.35), FVector(0.75, 5.5, 0.08)},
		{TEXT("TailBlock"), FVector(-3.9, 0.0, 0.12), FVector(1.0, 0.3, 0.32)},
		{TEXT("StabilizerBlock"), FVector(-4.35, 0.0, 0.15), FVector(0.42, 1.8, 0.05)},
		{TEXT("FinBlock"), FVector(-4.35, 0.0, 0.95), FVector(0.45, 0.06, 0.7)}};
	for (const FAirframeBox& B : Airframe)
	{
		UBoxComponent* Box = CreateDefaultSubobject<UBoxComponent>(B.Name);
		Box->SetupAttachment(Hull);
		Box->SetRelativeLocation(B.Centre * UUPerMetre);
		Box->SetBoxExtent(B.Half * UUPerMetre);
		Box->SetCollisionObjectType(ECC_Vehicle);
		Box->SetCollisionResponseToAllChannels(ECR_Ignore);
		Box->SetCollisionResponseToChannel(ECC_Pawn, ECR_Block);
		Box->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics);
		Box->SetGenerateOverlapEvents(false);
		Box->SetCanEverAffectNavigation(false);
		Box->SetHiddenInGame(true);
	}

	FrameAnchor = CreateDefaultSubobject<UAVFrameAnchorComponent>(TEXT("FrameAnchor"));
	FrameAnchor->bStaysOnBody = true; // parked, it waits on its own body while the player is elsewhere
	FlightMovement = CreateDefaultSubobject<UAVFlightMovementComponent>(TEXT("FlightMovement"));
	FlightMovement->SetUpdatedComponent(Hull);

	namespace FM = AV::Flight::Mesh;
	auto SurfacePivot = [this](int32 Id)
	{
		AV::DVec3 Pivot;
		AV::DQuat Rest;
		FM::SurfaceHinge(Id, Pivot, Rest);
		SurfaceRest[Id] = AV::ToFQuat(Rest);
		return FVector(Pivot.X, Pivot.Y, Pivot.Z);
	};
	auto MakeGenerated = [this](const TCHAR* Name, USceneComponent* Parent)
	{
		UProceduralMeshComponent* C = CreateDefaultSubobject<UProceduralMeshComponent>(Name);
		C->SetupAttachment(Parent);
		C->SetMobility(EComponentMobility::Movable);
		C->SetCollisionEnabled(ECollisionEnabled::NoCollision);
		C->SetCanEverAffectNavigation(false);
		C->bVisibleInRayTracing = false;
		return C;
	};
	SurfaceMaterial = TSoftObjectPtr<UMaterialInterface>(FSoftObjectPath(TEXT("/Game/AVFlight/Vehicles/M_AVVehicleSurface.M_AVVehicleSurface")));
	GlassMaterial = TSoftObjectPtr<UMaterialInterface>(FSoftObjectPath(TEXT("/Game/AVFlight/Vehicles/M_AVVehicleGlass.M_AVVehicleGlass")));
	PropMaterial = TSoftObjectPtr<UMaterialInterface>(FSoftObjectPath(TEXT("/Game/AVFlight/Vehicles/M_AVVehicleProp.M_AVVehicleProp")));

	// Collision and fallback airframe (metres, body axes, origin = centre of mass; matches AV::Flight::MakeLightSportSpec).
	const FRotator AlongX(90.0f, 0.0f, 0.0f); // cylinder axis Z -> X
	// Fuselage in three pieces around an open cockpit: the engine cowling ahead of the panel, a tub
	// whose sills stay below the panel (so the pilot sees every gauge), and the rear section.
	Fuselage = MakePart(TEXT("Fuselage"), Cylinder, Hull, FVector(1.95, 0, 0), AlongX, FVector(1.25, 1.25, 1.3));
	MakePart(TEXT("CockpitTub"), Cube, Hull, FVector(0.45, 0, -0.21), FRotator::ZeroRotator, FVector(1.7, 1.25, 0.83));
	MakePart(TEXT("CockpitSillL"), Cube, Hull, FVector(0.45, -0.6, 0.33), FRotator::ZeroRotator, FVector(1.7, 0.05, 0.25), false);
	MakePart(TEXT("CockpitSillR"), Cube, Hull, FVector(0.45, 0.6, 0.33), FRotator::ZeroRotator, FVector(1.7, 0.05, 0.25), false);
	MakePart(TEXT("RearFuselage"), Cylinder, Hull, FVector(-1.05, 0, 0), AlongX, FVector(1.25, 1.25, 1.3));
	TailBoom = MakePart(TEXT("TailBoom"), Cylinder, Hull, FVector(-3.2, 0, 0.12), AlongX, FVector(0.62, 0.62, 3.5));
	Wing = MakePart(TEXT("Wing"), Cube, Hull, FVector(-0.375, 0, -0.35), FRotator::ZeroRotator, FVector(1.5, 11.0, 0.14));
	Stabilizer = MakePart(TEXT("Stabilizer"), Cube, Hull, FVector(-4.35, 0, 0.15), FRotator::ZeroRotator, FVector(0.8, 3.6, 0.08));
	Fin = MakePart(TEXT("Fin"), Cube, Hull, FVector(-4.3, 0, 0.95), FRotator::ZeroRotator, FVector(0.9, 0.08, 1.4));
	Spinner = MakePart(TEXT("Spinner"), Sphere, Hull, FVector(2.65, 0, 0), FRotator::ZeroRotator, FVector(0.6, 0.45, 0.45), false);
	Propeller = MakePart(TEXT("Propeller"), Cube, Hull, FVector(2.95, 0, 0), FRotator::ZeroRotator, FVector(0.05, 1.8, 0.14), false);

	ElevatorHinge = MakeHinge(TEXT("ElevatorHinge"), Hull, SurfacePivot(FM::Elevator));
	MakePart(TEXT("Elevator"), Cube, ElevatorHinge, FVector(-0.15, 0, 0), FRotator::ZeroRotator, FVector(0.3, 3.6, 0.06), false);
	RudderHinge = MakeHinge(TEXT("RudderHinge"), Hull, SurfacePivot(FM::Rudder));
	MakePart(TEXT("Rudder"), Cube, RudderHinge, FVector(-0.17, 0, 0), FRotator::ZeroRotator, FVector(0.35, 0.06, 1.4), false);
	AileronHingeL = MakeHinge(TEXT("AileronHingeL"), Hull, SurfacePivot(FM::AileronL));
	MakePart(TEXT("AileronL"), Cube, AileronHingeL, FVector(-0.17, 0, 0), FRotator::ZeroRotator, FVector(0.35, 2.4, 0.06), false);
	AileronHingeR = MakeHinge(TEXT("AileronHingeR"), Hull, SurfacePivot(FM::AileronR));
	MakePart(TEXT("AileronR"), Cube, AileronHingeR, FVector(-0.17, 0, 0), FRotator::ZeroRotator, FVector(0.35, 2.4, 0.06), false);
	FlapHingeL = MakeHinge(TEXT("FlapHingeL"), Hull, SurfacePivot(FM::FlapL));
	MakePart(TEXT("FlapL"), Cube, FlapHingeL, FVector(-0.17, 0, 0), FRotator::ZeroRotator, FVector(0.35, 2.0, 0.06), false);
	FlapHingeR = MakeHinge(TEXT("FlapHingeR"), Hull, SurfacePivot(FM::FlapR));
	MakePart(TEXT("FlapR"), Cube, FlapHingeR, FVector(-0.17, 0, 0), FRotator::ZeroRotator, FVector(0.35, 2.0, 0.06), false);

	// Canopy hinged at its rear edge: opening lifts the front.
	CanopyHinge = MakeHinge(TEXT("CanopyHinge"), Hull, AV::ToFVector(FM::CanopyPivot()));
	Canopy = MakePart(TEXT("Canopy"), Sphere, CanopyHinge, FVector(0.9, 0, -0.4), FRotator::ZeroRotator, FVector(1.7, 1.2, 0.8), false);
	Canopy->SetCastShadow(false);

	// Landing gear: one strut + wheel per gear leg of the default spec (nose, left main, right main).
	const AV::Flight::AircraftSpec Default = AV::Flight::MakeLightSportSpec();
	int32 Leg = 0;
	for (int32 I = 0; I < Default.NumContacts && Leg < 3; ++I)
	{
		const AV::Flight::ContactSpec& C = Default.Contacts[I];
		if (C.Kind != AV::Flight::ContactKind::Gear)
		{
			continue;
		}
		const FVector A(C.Attach.X, C.Attach.Y, C.Attach.Z);
		UStaticMeshComponent* Strut = MakePart(*FString::Printf(TEXT("GearStrut%d"), Leg), Cylinder, Hull, A, FRotator::ZeroRotator, FVector(0.08, 0.08, 0.5), false);
		UStaticMeshComponent* Wheel = MakePart(*FString::Printf(TEXT("GearWheel%d"), Leg), Cylinder, Hull, A, FRotator(0.0f, 0.0f, 90.0f),
			FVector(C.WheelRadius * 2.0, C.WheelRadius * 2.0, 0.16), false);
		GearStruts.Add(Strut);
		GearWheels.Add(Wheel);
		++Leg;
	}

	// The generated airframe: what is actually seen.
	// None of it is ray traced: the procedural mesh proxy cannot bring back an evicted BLAS (Kanpeki: an
	// IsEvicted ensure), and 360k triangles of it push the terrain's own out of the ray-tracing pool.
	AirframeMesh = MakeGenerated(TEXT("AirframeMesh"), Hull);
	DetailMesh = MakeGenerated(TEXT("DetailMesh"), Hull);
	DetailMesh->SetCastShadow(false);
	DetailMesh->SetCullDistance(120.0f * UUPerMetre); // screws, antennas, probes: a few pixels beyond this
	CockpitMesh = MakeGenerated(TEXT("CockpitMesh"), Hull);
	CockpitMesh->SetCullDistance(250.0f * UUPerMetre);
	WellMesh = MakeGenerated(TEXT("WellMesh"), Hull);
	WellMesh->SetCastShadow(false);
	CanopyMesh = MakeGenerated(TEXT("CanopyMesh"), CanopyHinge);
	PropMesh = MakeGenerated(TEXT("PropMesh"), Hull);
	PropMesh->SetRelativeLocation(AV::ToFVector(FM::PropPivot()) * UUPerMetre);
	USceneComponent* const Hinges[FM::NumSurfaces] = {ElevatorHinge, RudderHinge, AileronHingeL, AileronHingeR, FlapHingeL, FlapHingeR};
	for (int32 I = 0; I < FM::NumSurfaces; ++I)
	{
		SurfaceMeshes.Add(MakeGenerated(*FString::Printf(TEXT("SurfaceMesh%d"), I), Hinges[I]));
	}
	for (int32 I = 0; I < Leg; ++I)
	{
		for (const TCHAR* Part : {TEXT("GearFold"), TEXT("GearSlide"), TEXT("GearTyre")})
		{
			GearMeshes.Add(MakeGenerated(*FString::Printf(TEXT("%s%d"), Part, I), Hull));
		}
	}
	WheelSpin.Init(0.0f, Leg);
	WheelRate.Init(0.0f, Leg);

	// Cockpit: seat, head + camera, panel, gauges, controls.
	Seat = CreateDefaultSubobject<USceneComponent>(TEXT("Seat"));
	Seat->SetupAttachment(Hull);
	Seat->SetRelativeLocation(FVector(0.3f * UUPerMetre, 0.0f, 0.25f * UUPerMetre));
	PilotSeatMesh = MakePart(TEXT("PilotSeatMesh"), Cube, Hull, FVector(-0.05, 0, 0.15), FRotator(-12.0f, 0.0f, 0.0f), FVector(0.12, 0.5, 0.75), false);

	Head = CreateDefaultSubobject<USceneComponent>(TEXT("Head"));
	Head->SetupAttachment(Hull);
	Head->SetRelativeLocation(FVector(0.45f * UUPerMetre, 0.0f, 0.82f * UUPerMetre));
	PilotCamera = CreateDefaultSubobject<UCameraComponent>(TEXT("PilotCamera"));
	PilotCamera->SetupAttachment(Head);
	PilotCamera->SetFieldOfView(85.0f);
	PilotCamera->bUsePawnControlRotation = false;

	ChaseArm = CreateDefaultSubobject<USpringArmComponent>(TEXT("ChaseArm"));
	ChaseArm->SetupAttachment(Hull);
	ChaseArm->TargetArmLength = 14.0f * UUPerMetre;
	ChaseArm->SocketOffset = FVector(0.0f, 0.0f, 3.0f * UUPerMetre);
	ChaseArm->bDoCollisionTest = false;
	ChaseArm->bEnableCameraLag = true;
	ChaseArm->CameraLagSpeed = 8.0f;
	ChaseArm->bEnableCameraRotationLag = true;
	ChaseArm->CameraRotationLagSpeed = 5.0f;
	ChaseArm->bUsePawnControlRotation = false;
	ChaseCamera = CreateDefaultSubobject<UCameraComponent>(TEXT("ChaseCamera"));
	ChaseCamera->SetupAttachment(ChaseArm, USpringArmComponent::SocketName);
	ChaseCamera->SetFieldOfView(80.0f);
	ChaseCamera->SetAutoActivate(false);

	Panel = MakePart(TEXT("Panel"), Cube, Hull, FVector(1.22, 0, 0.53), FRotator::ZeroRotator, FVector(0.06, 1.0, 0.34), false);
	HorizonBar = MakePart(TEXT("HorizonBar"), Cube, Hull, FVector(1.17, 0, 0.6), FRotator::ZeroRotator, FVector(0.005, 0.16, 0.006), false);
	HorizonBar->SetCastShadow(false);
	GaugesLeft = MakeText(TEXT("GaugesLeft"), FVector(1.185, -0.44, 0.685), 2.4f);
	GaugesRight = MakeText(TEXT("GaugesRight"), FVector(1.185, 0.12, 0.685), 2.4f);
	Annunciator = MakeText(TEXT("Annunciator"), FVector(1.185, -0.30, 0.50), 2.6f);

	MakeControl(TEXT("CtlGear"), EAVCockpitControl::GearLever, FVector(1.175, -0.38, 0.415), Cube);
	MakeControl(TEXT("CtlFlaps"), EAVCockpitControl::FlapLever, FVector(1.175, -0.30, 0.415), Cube);
	MakeControl(TEXT("CtlEngine"), EAVCockpitControl::EngineMaster, FVector(1.175, -0.18, 0.415), Cube);
	MakeControl(TEXT("CtlAssist"), EAVCockpitControl::AssistMode, FVector(1.175, -0.08, 0.415), Cube);
	MakeControl(TEXT("CtlPark"), EAVCockpitControl::ParkingBrake, FVector(1.175, 0.18, 0.415), Cube);
	MakeControl(TEXT("CtlLight"), EAVCockpitControl::LandingLight, FVector(1.175, 0.28, 0.415), Cube);
	MakeControl(TEXT("CtlCanopy"), EAVCockpitControl::Canopy, FVector(1.175, 0.38, 0.415), Cube);

	LandingLight = CreateDefaultSubobject<USpotLightComponent>(TEXT("LandingLight"));
	LandingLight->SetupAttachment(Hull);
	LandingLight->SetRelativeLocation(FVector(2.76f, 0.0f, -0.245f) * UUPerMetre); // in front of the chin lamp's lens
	LandingLight->SetRelativeRotation(FRotator(-6.0f, 0.0f, 0.0f));
	LandingLight->SetIntensity(60000.0f);
	LandingLight->SetAttenuationRadius(400.0f * UUPerMetre);
	LandingLight->SetOuterConeAngle(20.0f);
	LandingLight->SetInnerConeAngle(10.0f);
	LandingLight->SetVisibility(false);

	// Between the pilot's head and the panel, short range so nothing outside the cockpit is lit.
	PanelLight = CreateDefaultSubobject<UPointLightComponent>(TEXT("PanelLight"));
	PanelLight->SetupAttachment(Hull);
	// A glareshield lamp just above and behind the gauges: a small pool of light on the panel face
	// (Kanpeki: 6 cd from the head washed the whole cockpit; 0.6 cd at 1.1 m still lit it evenly).
	PanelLight->SetRelativeLocation(FVector(1.05f * UUPerMetre, 0.0f, 0.74f * UUPerMetre));
	PanelLight->SetIntensityUnits(ELightUnits::Candelas);
	PanelLight->SetIntensity(0.12f);
	PanelLight->SetAttenuationRadius(0.55f * UUPerMetre);
	PanelLight->SetLightColor(FLinearColor(1.0f, 0.72f, 0.45f));
	PanelLight->SetCastShadows(false);
	PanelLight->SetVisibility(false);
}

UStaticMeshComponent* AAVAircraft::MakePart(FName Name, UStaticMesh* Mesh, USceneComponent* Parent, const FVector& LocM,
	const FRotator& Rot, const FVector& SizeM, bool bCollides)
{
	UStaticMeshComponent* C = CreateDefaultSubobject<UStaticMeshComponent>(Name);
	C->SetupAttachment(Parent);
	C->SetMobility(EComponentMobility::Movable);
	if (Mesh)
	{
		C->SetStaticMesh(Mesh);
	}
	// Basic shapes are 1 m cubes/cylinders/spheres, so the scale is the size in metres.
	C->SetRelativeLocation(LocM * UUPerMetre);
	C->SetRelativeRotation(Rot);
	C->SetRelativeScale3D(SizeM);
	C->SetCanEverAffectNavigation(false);
	if (bCollides)
	{
		C->SetCollisionProfileName(UCollisionProfile::BlockAllDynamic_ProfileName);
	}
	else
	{
		C->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	}
	return C;
}

USceneComponent* AAVAircraft::MakeHinge(FName Name, USceneComponent* Parent, const FVector& LocM)
{
	USceneComponent* H = CreateDefaultSubobject<USceneComponent>(Name);
	H->SetupAttachment(Parent);
	H->SetRelativeLocation(LocM * UUPerMetre);
	return H;
}

UAVCockpitControlComponent* AAVAircraft::MakeControl(FName Name, EAVCockpitControl Control, const FVector& LocM, UStaticMesh* Mesh)
{
	UAVCockpitControlComponent* C = CreateDefaultSubobject<UAVCockpitControlComponent>(Name);
	C->SetupAttachment(Hull);
	C->SetMobility(EComponentMobility::Movable);
	C->SetStaticMesh(Mesh);
	C->SetRelativeLocation(LocM * UUPerMetre);
	C->SetRelativeScale3D(FVector(0.03, 0.045, 0.045)); // the size the pilot aims at; what is seen is the knob
	C->Control = Control;
	C->AddKnob(*this, Mesh, FVector(0.024, 0.015, 0.017)); // a lever in the panel's slot
	CockpitControls.Add(C);
	return C;
}

UTextRenderComponent* AAVAircraft::MakeText(FName Name, const FVector& LocM, float SizeCm)
{
	UTextRenderComponent* T = CreateDefaultSubobject<UTextRenderComponent>(Name);
	T->SetupAttachment(Hull);
	T->SetRelativeLocation(LocM * UUPerMetre);
	T->SetRelativeRotation(FRotator(0.0f, 180.0f, 0.0f)); // readable from the seat (facing -X)
	T->SetWorldSize(SizeCm);
	T->SetHorizontalAlignment(EHTA_Left);
	T->SetVerticalAlignment(EVRTA_TextTop);
	T->SetTextRenderColor(FColor(150, 255, 190));
	T->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	T->SetCastShadow(false);
	return T;
}

// --- Lifecycle -----------------------------------------------------------------------------------

void AAVAircraft::PostInitializeComponents()
{
	Super::PostInitializeComponents();
	FlightMovement->ApplySpec(Spec);
	const UWorld* World = GetWorld();
	if (World && World->IsGameWorld())
	{
		BuildDefaultInput();
	}
}

void AAVAircraft::OnConstruction(const FTransform& Transform)
{
	Super::OnConstruction(Transform);
	BuildGeneratedAirframe();
}

void AAVAircraft::BeginPlay()
{
	Super::BeginPlay();
	ApplyColours();
	BuildGeneratedAirframe(); // again if the spec or the winding changed since construction
	PilotCamera->SetActive(true);
	ChaseCamera->SetActive(false);
	SteppedHandle = FlightMovement->OnStepped.AddUObject(this, &AAVAircraft::OnFlightStepped);
	if (UAVDebugSubsystem* Debug = GetWorld()->GetSubsystem<UAVDebugSubsystem>())
	{
		OverlayHandle = Debug->OnCollectOverlayLines.AddUObject(this, &AAVAircraft::CollectOverlay);
	}
	FlightMovement->GetControls().bEngineOn = false;
	FlightMovement->GetControls().Throttle = 0.0;
	UpdateCockpitState();
	UpdateInstruments();
	// Room for avionics: AVUI (if present) finds this host, attaches its displays to the mounts.
	if (UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this))
	{
		Registry->Register<IAVCockpitDisplayHost>(this, GetFName());
	}
}

void AAVAircraft::EndPlay(const EEndPlayReason::Type Reason)
{
	UnregisterServices();
	if (UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this))
	{
		Registry->Unregister<IAVCockpitDisplayHost>(this, GetFName());
	}
	FlightMovement->OnStepped.Remove(SteppedHandle);
	if (UAVDebugSubsystem* Debug = GetWorld() ? GetWorld()->GetSubsystem<UAVDebugSubsystem>() : nullptr)
	{
		Debug->OnCollectOverlayLines.Remove(OverlayHandle);
	}
	Super::EndPlay(Reason);
}

void AAVAircraft::ApplyColours()
{
	UMaterialInterface* Base = LoadObject<UMaterialInterface>(nullptr, TEXT("/Engine/BasicShapes/BasicShapeMaterial.BasicShapeMaterial"));
	if (!Base)
	{
		return;
	}
	auto Paint = [Base](UStaticMeshComponent* C, const FLinearColor& Colour)
	{
		if (C)
		{
			if (UMaterialInstanceDynamic* MID = C->CreateDynamicMaterialInstance(0, Base))
			{
				MID->SetVectorParameterValue(TEXT("Color"), Colour);
			}
		}
	};
	const FLinearColor White(0.82f, 0.83f, 0.8f), Grey(0.55f, 0.57f, 0.6f), Accent(0.9f, 0.32f, 0.04f), Dark(0.03f, 0.03f, 0.035f);
	TArray<UStaticMeshComponent*> Meshes;
	GetComponents<UStaticMeshComponent>(Meshes);
	for (UStaticMeshComponent* C : Meshes)
	{
		if (UAVCockpitControlComponent* Control = Cast<UAVCockpitControlComponent>(C))
		{
			Control->DressKnob();
			continue;
		}
		if (Cast<UAVCockpitControlComponent>(C->GetAttachParent()))
		{
			continue; // a control's knob, dressed with it
		}
		const FString N = C->GetName();
		FLinearColor Colour = Grey;
		if (N == TEXT("Fuselage") || N == TEXT("TailBoom") || N == TEXT("Wing") || N == TEXT("CockpitTub") || N == TEXT("RearFuselage")) { Colour = White; }
		else if (N == TEXT("Fin") || N == TEXT("Stabilizer") || N == TEXT("Rudder") || N == TEXT("Elevator") || N == TEXT("Spinner")) { Colour = Accent; }
		else if (N == TEXT("Canopy")) { Colour = FLinearColor(0.02f, 0.05f, 0.08f); }
		else if (N == TEXT("Propeller") || N.StartsWith(TEXT("GearWheel")) || N == TEXT("Panel")) { Colour = Dark; }
		else if (N.StartsWith(TEXT("CockpitSill"))) { Colour = FLinearColor(0.15f, 0.15f, 0.16f); }
		else if (N == TEXT("PilotSeatMesh")) { Colour = FLinearColor(0.12f, 0.07f, 0.04f); }
		else if (N == TEXT("HorizonBar")) { Colour = FLinearColor(1.0f, 0.9f, 0.3f); }
		Paint(C, Colour);
	}
}

// --- Generated airframe ----------------------------------------------------------------------------

void AAVAircraft::PrewarmGeometry()
{
	check(IsInGameThread());
	if (!GAircraftGeometry.IsValid() && !GAircraftGeometryJob.IsValid())
	{
		GAircraftGeometryJob = Async(EAsyncExecution::ThreadPool, []() -> FAVAircraftGeometry::FPtr
		{
			return FAVAircraftGeometry::Build(AV::Flight::MakeLightSportSpec(), false);
		});
	}
}

void AAVAircraft::BuildGeneratedAirframe()
{
	namespace FM = AV::Flight::Mesh;
	namespace HU = AVHardSurfaceUpload;
	if (HasAnyFlags(RF_ClassDefaultObject) || !AirframeMesh)
	{
		return;
	}
	// The basic shapes (and the controls' aiming targets) keep their collision; only one airframe is seen.
	TArray<UStaticMeshComponent*> Shapes;
	GetComponents<UStaticMeshComponent>(Shapes);
	for (UStaticMeshComponent* C : Shapes)
	{
		const bool bKnob = Cast<UAVCockpitControlComponent>(C->GetAttachParent()) != nullptr;
		if (!bKnob && C != HorizonBar && C->CreationMethod == EComponentCreationMethod::Native)
		{
			C->SetHiddenInGame(bGeneratedAirframe);
		}
	}
	if (!bGeneratedAirframe)
	{
		return;
	}
	const bool bRightHanded = CVarFlightFlipWinding.GetValueOnGameThread() != 0;
	const int32 Sign = bRightHanded ? -1 : 1;
	const AV::Flight::AircraftSpec PureSpec = Spec ? Spec->ToPure() : AV::Flight::MakeLightSportSpec();
	const FAVAircraftGeometry::FPtr Before = GAircraftGeometry;
	const double T0 = FPlatformTime::Seconds();
	const FAVAircraftGeometry::FPtr Geometry = GetAircraftGeometry(PureSpec, bRightHanded);
	if (BuiltWindingSign == Sign && Before == Geometry && AirframeMesh->GetNumSections() > 0)
	{
		return; // already on the components
	}
	BuiltWindingSign = Sign;
	const double T1 = FPlatformTime::Seconds();

	UMaterialInterface* Plain = LoadObject<UMaterialInterface>(nullptr, TEXT("/Engine/BasicShapes/BasicShapeMaterial.BasicShapeMaterial"));
	auto Instance = [this](const TSoftObjectPtr<UMaterialInterface>& Soft) -> UMaterialInstanceDynamic*
	{
		UMaterialInterface* M = Soft.IsNull() ? nullptr : Soft.LoadSynchronous();
		return M ? UMaterialInstanceDynamic::Create(M, this) : nullptr;
	};
	SurfaceMID = Instance(SurfaceMaterial);
	GlassMID = Instance(GlassMaterial);
	PropMID = Instance(PropMaterial);
	if (!SurfaceMID || !GlassMID || !PropMID)
	{
		UE_LOG(LogAVFlight, Warning, TEXT("%s: vehicle materials missing (run Tools/Editor/av_setup_vehicles.py); using plain tinted parts."), *GetName());
	}

	const FM::AircraftMeshSet& M = Geometry->Meshes;
	int32 Triangles = 0;
	auto Put = [&](UProceduralMeshComponent* C, const FM::Section& S, bool bClear = true) -> FIntPoint
	{
		if (bClear)
		{
			C->ClearAllMeshSections();
		}
		Triangles += static_cast<int32>(S.Triangles.size() / 3);
		const HU::FSectionRange R = HU::AddPart(C, S, SurfaceMID, Plain);
		return FIntPoint(R.First, R.Count);
	};
	Put(AirframeMesh, M.Airframe);
	Put(DetailMesh, M.Details);
	Put(CockpitMesh, M.Cockpit);
	WellOpenSections = Put(WellMesh, M.WellsOpen);
	WellClosedSections = Put(WellMesh, M.WellsClosed, false);
	Put(CanopyMesh, M.CanopyFrame);
	if (GlassMID) // no plain fallback: opaque glass would blind the pilot's view in
	{
		HU::AddPart(CanopyMesh, M.CanopyGlass, GlassMID, nullptr);
	}
	Put(PropMesh, M.Spinner);
	BladeSections = Put(PropMesh, M.Blades, false);
	DiscSections = FIntPoint::ZeroValue;
	if (PropMID)
	{
		const HU::FSectionRange R = HU::AddPart(PropMesh, M.PropDisc, PropMID, nullptr);
		DiscSections = FIntPoint(R.First, R.Count);
	}
	for (int32 I = 0; I < FM::NumSurfaces && I < SurfaceMeshes.Num(); ++I)
	{
		Put(SurfaceMeshes[I], M.Surfaces[I]);
	}
	for (int32 I = 0; I < static_cast<int32>(M.Gear.size()) && 3 * I + 2 < GearMeshes.Num(); ++I)
	{
		Put(GearMeshes[3 * I], M.Gear[I].Upper);
		Put(GearMeshes[3 * I + 1], M.Gear[I].Lower);
		Put(GearMeshes[3 * I + 2], M.Gear[I].Wheel);
	}
	for (UMaterialInstanceDynamic* MID : {SurfaceMID.Get(), GlassMID.Get()})
	{
		if (MID)
		{
			MID->SetVectorParameterValue(TEXT("PaintA"), PaintBase);
			MID->SetVectorParameterValue(TEXT("PaintB"), PaintAccent);
			MID->SetVectorParameterValue(TEXT("PaintC"), PaintDark);
			MID->SetScalarParameterValue(TEXT("Wear"), WearLevel);
			MID->SetScalarParameterValue(TEXT("Dirt"), DirtLevel);
		}
	}
	UE_LOG(LogAVFlight, Log, TEXT("%s: airframe %d triangles, geometry %.1f ms, upload %.1f ms."), *GetName(), Triangles,
		(T1 - T0) * 1000.0, (FPlatformTime::Seconds() - T1) * 1000.0);
}

void AAVAircraft::UpdateGeneratedGear(float DeltaSeconds)
{
	namespace FM = AV::Flight::Mesh;
	const AV::Flight::State& St = FlightMovement->GetState();
	const AV::Flight::AircraftSpec& S = FlightMovement->GetPureSpec();
	const double Ext = FMath::Clamp(St.GearExtension, 0.0, 1.0);
	const bool bLegs = Ext > 0.02;
	const double Forward = AV::Dot(St.Velocity, St.Orientation.Rotate({1.0, 0.0, 0.0}));
	int32 Leg = 0;
	for (int32 I = 0; I < S.NumContacts && 3 * Leg + 2 < GearMeshes.Num(); ++I)
	{
		const AV::Flight::ContactSpec& C = S.Contacts[I];
		if (C.Kind != AV::Flight::ContactKind::Gear)
		{
			continue;
		}
		UProceduralMeshComponent* Fold = GearMeshes[3 * Leg];
		UProceduralMeshComponent* Slide = GearMeshes[3 * Leg + 1];
		UProceduralMeshComponent* Tyre = GearMeshes[3 * Leg + 2];
		if (Fold->IsVisible() != bLegs)
		{
			Fold->SetVisibility(bLegs);
			Slide->SetVisibility(bLegs);
			Tyre->SetVisibility(bLegs);
		}
		if (bLegs)
		{
			// Wheels roll with the ground speed while they carry load and spin down in the air.
			if (St.Contacts[I].bInContact)
			{
				WheelRate[Leg] = static_cast<float>(Forward / FMath::Max(0.05, C.WheelRadius));
			}
			else
			{
				WheelRate[Leg] *= FMath::Exp(-0.8f * DeltaSeconds);
			}
			WheelSpin[Leg] = FMath::Fmod(WheelSpin[Leg] + WheelRate[Leg] * DeltaSeconds, UE_TWO_PI);
			const FM::GearPose P = FM::PoseGear(C, Ext, St.Contacts[I].Compression * Ext);
			const FQuat LegQ = AV::ToFQuat(P.Leg);
			const FQuat SteerQ = LegQ * FQuat(FVector::UpVector, St.Contacts[I].SteerAngle * Ext);
			const FVector Wheel = AV::ToFVector(P.Wheel) * UUPerMetre;
			Fold->SetRelativeLocationAndRotation(AV::ToFVector(P.Pivot) * UUPerMetre, LegQ);
			Slide->SetRelativeLocationAndRotation(Wheel, SteerQ);
			Tyre->SetRelativeLocationAndRotation(Wheel, SteerQ * FQuat(FVector::RightVector, WheelSpin[Leg]));
		}
		++Leg;
	}
	const bool bOpen = Ext > 0.05;
	AVHardSurfaceUpload::FSectionRange{WellOpenSections.X, WellOpenSections.Y}.SetVisible(WellMesh, bOpen);
	AVHardSurfaceUpload::FSectionRange{WellClosedSections.X, WellClosedSections.Y}.SetVisible(WellMesh, !bOpen);
}

void AAVAircraft::SetLookOverride(float Wet, float Frost, float Snow, float Dust)
{
	LookOverride = FVector4f(Wet, Frost, Snow, Dust);
}

void AAVAircraft::UpdateLook(float DeltaSeconds)
{
	const AV::Flight::State& St = FlightMovement->GetState();
	const FAVEnvironmentSample& Env = FlightMovement->GetEnvironment();

	// Propeller: blades while they can be followed by eye, then their time average.
	const float Blur = FMath::Clamp((static_cast<float>(St.EngineSpool) - 0.12f) / 0.25f, 0.0f, 1.0f);
	const bool bDisc = PropMID && Blur > 0.02f;
	AVHardSurfaceUpload::FSectionRange{DiscSections.X, DiscSections.Y}.SetVisible(PropMesh, bDisc);
	AVHardSurfaceUpload::FSectionRange{BladeSections.X, BladeSections.Y}.SetVisible(PropMesh, !PropMID || Blur < 0.9f);

	LookTimer += DeltaSeconds;
	BeaconPhase = FMath::Fmod(BeaconPhase + DeltaSeconds, 1.1f);
	if (LookTimer < 1.0f / 20.0f || !SurfaceMID)
	{
		return;
	}
	const float Dt = LookTimer;
	CockpitMesh->SetCastShadow(Occupant.IsValid()); // the airframe's shadow is enough from outside
	LookTimer = 0.0f;

	WeatherTimer += Dt;
	if (WeatherTimer >= 1.0f)
	{
		WeatherTimer = 0.0f;
		RainRate = SnowRate = DustRate = 0.0f;
		const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
		if (const IAVWeatherQuery* Weather = Registry ? Registry->Get<IAVWeatherQuery>() : nullptr)
		{
			const FAVWeatherSample W = Weather->QueryWeather(GetActorLocation());
			RainRate = W.PrecipitationType == EAVPrecipitation::Rain ? W.Precipitation : 0.0f;
			SnowRate = W.PrecipitationType == EAVPrecipitation::Snow ? W.Precipitation : 0.0f;
			DustRate = W.Dust;
		}
	}
	// Exposure: rain wets in seconds and dries in a minute (faster in the slipstream), snow lies only
	// on a slow aircraft, rime grows below -2 C where there is air to bring moisture, dust stays
	// until rain washes it off.
	const float Speed = static_cast<float>(St.Air.TrueAirspeed);
	const float Slip = FMath::Clamp(Speed / 40.0f, 0.0f, 1.0f);
	const float Cold = Env.AirDensity > 0.05 ? static_cast<float>(FMath::Clamp((271.0 - Env.Temperature) / 20.0, 0.0, 1.0)) : 0.0f;
	Wet01 = FMath::Clamp(Wet01 + Dt * (RainRate > 0.02f ? 0.25f * RainRate + 0.05f : -(0.015f + 0.05f * Slip)), 0.0f, 1.0f);
	Snow01 = FMath::Clamp(Snow01 + Dt * (0.02f * SnowRate * (1.0f - Slip) - 0.35f * Slip - (Env.Temperature > 274.0 ? 0.02f : 0.0f) - 0.1f * RainRate), 0.0f, 1.0f);
	Frost01 = FMath::FInterpConstantTo(Frost01, 0.75f * Cold, Dt, Cold > 0.0f ? 0.02f : 0.04f);
	Dust01 = FMath::Clamp(Dust01 + Dt * (0.02f * DustRate - 0.08f * RainRate), 0.0f, 0.9f);
	auto Pick = [](float Override, float Value) { return Override >= 0.0f ? Override : Value; };
	const float Wet = Pick(LookOverride.X, Wet01), Frost = Pick(LookOverride.Y, Frost01), Snow = Pick(LookOverride.Z, Snow01), Dust = Pick(LookOverride.W, Dust01);

	FVector Up = -Env.Gravity.GetSafeNormal();
	if (Up.IsNearlyZero())
	{
		Up = GetActorUpVector();
	}
	for (UMaterialInstanceDynamic* MID : {SurfaceMID.Get(), GlassMID.Get()})
	{
		if (!MID)
		{
			continue;
		}
		MID->SetVectorParameterValue(TEXT("LocalUp"), FLinearColor(Up.X, Up.Y, Up.Z, 0.0f));
		MID->SetScalarParameterValue(TEXT("Wetness"), Wet);
		MID->SetScalarParameterValue(TEXT("Frost"), Frost);
		MID->SetScalarParameterValue(TEXT("Snow"), Snow);
		MID->SetScalarParameterValue(TEXT("Dust"), Dust);
	}
	if (GlassMID)
	{
		GlassMID->SetScalarParameterValue(TEXT("Airspeed"), Speed);
	}
	if (PropMID)
	{
		PropMID->SetScalarParameterValue(TEXT("Blur"), Blur);
	}
	const AV::Flight::Controls& C = FlightMovement->GetControls();
	const bool bPowered = (C.bEngineOn || Occupant.IsValid()) && !IsCrashed();
	SurfaceMID->SetScalarParameterValue(TEXT("SkinHeat"), CockpitState.Heating01 * 1.2f);
	SurfaceMID->SetScalarParameterValue(TEXT("Damage"), IsCrashed() ? 0.55f : 0.0f);
	SurfaceMID->SetScalarParameterValue(TEXT("NavLight"), bPowered ? 1.0f : 0.0f);
	SurfaceMID->SetScalarParameterValue(TEXT("Beacon"), bPowered && BeaconPhase < 0.14f ? 1.0f : 0.0f);
	SurfaceMID->SetScalarParameterValue(TEXT("LandingLight"), bLandingLight ? 1.0f : 0.0f);
}

// --- Input ---------------------------------------------------------------------------------------

void AAVAircraft::BuildDefaultInput()
{
	auto MakeAction = [this](TObjectPtr<UInputAction>& Slot, const TCHAR* Name, EInputActionValueType Type)
	{
		if (!Slot)
		{
			Slot = NewObject<UInputAction>(this, Name);
			Slot->ValueType = Type;
		}
	};
	MakeAction(PitchAction, TEXT("IA_FlightPitch"), EInputActionValueType::Axis1D);
	MakeAction(RollAction, TEXT("IA_FlightRoll"), EInputActionValueType::Axis1D);
	MakeAction(YawAction, TEXT("IA_FlightYaw"), EInputActionValueType::Axis1D);
	MakeAction(ThrottleAction, TEXT("IA_FlightThrottle"), EInputActionValueType::Axis1D);
	MakeAction(BrakeAction, TEXT("IA_FlightBrake"), EInputActionValueType::Boolean);
	MakeAction(LookAction, TEXT("IA_FlightLook"), EInputActionValueType::Axis2D);
	MakeAction(GearAction, TEXT("IA_FlightGear"), EInputActionValueType::Boolean);
	MakeAction(FlapsAction, TEXT("IA_FlightFlaps"), EInputActionValueType::Boolean);
	MakeAction(EngineAction, TEXT("IA_FlightEngine"), EInputActionValueType::Boolean);
	MakeAction(AssistAction, TEXT("IA_FlightAssist"), EInputActionValueType::Boolean);
	MakeAction(ParkingBrakeAction, TEXT("IA_FlightParkingBrake"), EInputActionValueType::Boolean);
	MakeAction(LightAction, TEXT("IA_FlightLight"), EInputActionValueType::Boolean);
	MakeAction(CanopyAction, TEXT("IA_FlightCanopy"), EInputActionValueType::Boolean);
	MakeAction(CameraAction, TEXT("IA_FlightCamera"), EInputActionValueType::Boolean);
	MakeAction(RecenterAction, TEXT("IA_FlightRecenter"), EInputActionValueType::Boolean);
	MakeAction(ExitAction, TEXT("IA_FlightExit"), EInputActionValueType::Boolean);
	MakeAction(ClickAction, TEXT("IA_FlightClick"), EInputActionValueType::Boolean);
	MakeAction(DriveAction, TEXT("IA_FlightDrive"), EInputActionValueType::Boolean);
	MakeAction(CruiseAction, TEXT("IA_FlightCruise"), EInputActionValueType::Boolean);
	MakeAction(NavTargetAction, TEXT("IA_FlightNavTarget"), EInputActionValueType::Boolean);
	MakeAction(AutopilotAction, TEXT("IA_FlightAutopilot"), EInputActionValueType::Boolean);
	MakeAction(WarpUpAction, TEXT("IA_FlightWarpUp"), EInputActionValueType::Boolean);
	MakeAction(WarpDownAction, TEXT("IA_FlightWarpDown"), EInputActionValueType::Boolean);

	if (FlightMappingContext)
	{
		return; // designer mapping: keys are theirs
	}
	UInputMappingContext* IMC = NewObject<UInputMappingContext>(this, TEXT("IMC_FlightDefault"));
	auto Map = [IMC](UInputAction* Action, const FKey& Key, bool bNegate = false)
	{
		FEnhancedActionKeyMapping& Mapping = IMC->MapKey(Action, Key);
		if (Key.IsAnalog() && !Key.IsMouseButton() && Key != EKeys::Mouse2D)
		{
			// Stick and trigger drift must not read as input (Assist would hold a bank or yaw).
			Mapping.Modifiers.Add(NewObject<UInputModifierDeadZone>(IMC));
		}
		if (bNegate)
		{
			Mapping.Modifiers.Add(NewObject<UInputModifierNegate>(IMC));
		}
	};
	Map(PitchAction, EKeys::S);
	Map(PitchAction, EKeys::W, true);
	Map(PitchAction, EKeys::Gamepad_LeftY, true);
	Map(RollAction, EKeys::D);
	Map(RollAction, EKeys::A, true);
	Map(RollAction, EKeys::Gamepad_LeftX);
	Map(YawAction, EKeys::E);
	Map(YawAction, EKeys::Q, true);
	Map(YawAction, EKeys::Gamepad_RightShoulder);
	Map(YawAction, EKeys::Gamepad_LeftShoulder, true);
	Map(ThrottleAction, EKeys::LeftShift);
	Map(ThrottleAction, EKeys::LeftControl, true);
	Map(ThrottleAction, EKeys::Gamepad_RightTriggerAxis);
	Map(ThrottleAction, EKeys::Gamepad_LeftTriggerAxis, true);
	Map(BrakeAction, EKeys::B);
	Map(BrakeAction, EKeys::Gamepad_FaceButton_Left);
	Map(LookAction, EKeys::Mouse2D);
	Map(LookAction, EKeys::Gamepad_Right2D);
	Map(GearAction, EKeys::G);
	Map(GearAction, EKeys::Gamepad_FaceButton_Bottom);
	Map(FlapsAction, EKeys::T);
	Map(EngineAction, EKeys::I);
	Map(AssistAction, EKeys::X);
	Map(ParkingBrakeAction, EKeys::P);
	Map(LightAction, EKeys::L);
	Map(CanopyAction, EKeys::O);
	Map(CameraAction, EKeys::V);
	Map(CameraAction, EKeys::Gamepad_Special_Right);
	Map(RecenterAction, EKeys::C);
	Map(RecenterAction, EKeys::Gamepad_RightThumbstick);
	Map(ExitAction, EKeys::F);
	Map(ExitAction, EKeys::Gamepad_FaceButton_Top);
	Map(ClickAction, EKeys::LeftMouseButton);
	Map(ClickAction, EKeys::Gamepad_FaceButton_Right);
	Map(DriveAction, EKeys::K);
	Map(CruiseAction, EKeys::J);
	Map(NavTargetAction, EKeys::N);
	Map(AutopilotAction, EKeys::U);
	Map(WarpUpAction, EKeys::Period);
	Map(WarpDownAction, EKeys::Comma);
	FlightMappingContext = IMC;
}

void AAVAircraft::SetupPlayerInputComponent(UInputComponent* PlayerInputComponent)
{
	Super::SetupPlayerInputComponent(PlayerInputComponent);
	UEnhancedInputComponent* Input = Cast<UEnhancedInputComponent>(PlayerInputComponent);
	if (!Input)
	{
		UE_LOG(LogAVFlight, Warning, TEXT("%s: no EnhancedInputComponent; flight input is unavailable."), *GetName());
		return;
	}
	auto Axis = [this, Input](UInputAction* Action, void (AAVAircraft::*Fn)(const FInputActionValue&))
	{
		if (Action)
		{
			Input->BindAction(Action, ETriggerEvent::Triggered, this, Fn);
			Input->BindAction(Action, ETriggerEvent::Completed, this, Fn);
		}
	};
	auto Press = [this, Input](UInputAction* Action, void (AAVAircraft::*Fn)(const FInputActionValue&))
	{
		if (Action)
		{
			Input->BindAction(Action, ETriggerEvent::Started, this, Fn);
		}
	};
	Axis(PitchAction, &AAVAircraft::OnPitch);
	Axis(RollAction, &AAVAircraft::OnRoll);
	Axis(YawAction, &AAVAircraft::OnYaw);
	Axis(ThrottleAction, &AAVAircraft::OnThrottle);
	Axis(BrakeAction, &AAVAircraft::OnBrake);
	if (LookAction)
	{
		Input->BindAction(LookAction, ETriggerEvent::Triggered, this, &AAVAircraft::OnLook);
	}
	Press(GearAction, &AAVAircraft::OnGear);
	Press(FlapsAction, &AAVAircraft::OnFlaps);
	Press(EngineAction, &AAVAircraft::OnEngine);
	Press(AssistAction, &AAVAircraft::OnAssist);
	Press(ParkingBrakeAction, &AAVAircraft::OnParkingBrake);
	Press(LightAction, &AAVAircraft::OnLight);
	Press(CanopyAction, &AAVAircraft::OnCanopy);
	Press(CameraAction, &AAVAircraft::OnCamera);
	Press(RecenterAction, &AAVAircraft::OnRecenter);
	Press(ClickAction, &AAVAircraft::OnClick);
	Press(DriveAction, &AAVAircraft::OnDrive);
	Press(CruiseAction, &AAVAircraft::OnCruise);
	Press(NavTargetAction, &AAVAircraft::OnNavTarget);
	Press(AutopilotAction, &AAVAircraft::OnAutopilot);
	Press(WarpUpAction, &AAVAircraft::OnWarpUp);
	Press(WarpDownAction, &AAVAircraft::OnWarpDown);
	if (ExitAction)
	{
		Input->BindAction(ExitAction, ETriggerEvent::Started, this, &AAVAircraft::OnExitStarted);
		Input->BindAction(ExitAction, ETriggerEvent::Completed, this, &AAVAircraft::OnExitCompleted);
		Input->BindAction(ExitAction, ETriggerEvent::Canceled, this, &AAVAircraft::OnExitCompleted);
	}
}

void AAVAircraft::PawnClientRestart()
{
	Super::PawnClientRestart();
	const APlayerController* PC = Cast<APlayerController>(Controller);
	if (PC && FlightMappingContext)
	{
		if (UEnhancedInputLocalPlayerSubsystem* Input = ULocalPlayer::GetSubsystem<UEnhancedInputLocalPlayerSubsystem>(PC->GetLocalPlayer()))
		{
			Input->AddMappingContext(FlightMappingContext, 10); // above the on-foot context
		}
	}
}

void AAVAircraft::OnPitch(const FInputActionValue& V) { PitchInput = FMath::Clamp(V.Get<float>(), -1.0f, 1.0f); }
void AAVAircraft::OnRoll(const FInputActionValue& V) { RollInput = FMath::Clamp(V.Get<float>(), -1.0f, 1.0f); }
void AAVAircraft::OnYaw(const FInputActionValue& V) { YawInput = FMath::Clamp(V.Get<float>(), -1.0f, 1.0f); }
void AAVAircraft::OnThrottle(const FInputActionValue& V) { ThrottleInput = FMath::Clamp(V.Get<float>(), -1.0f, 1.0f); }
void AAVAircraft::OnBrake(const FInputActionValue& V) { BrakeInput = V.Get<bool>() ? 1.0f : 0.0f; }

void AAVAircraft::OnLook(const FInputActionValue& V)
{
	const FVector2D L = V.Get<FVector2D>();
	HeadYaw = FMath::Clamp(HeadYaw + static_cast<float>(L.X) * LookSensitivity, -150.0f, 150.0f);
	HeadPitch = FMath::Clamp(HeadPitch + static_cast<float>(L.Y) * LookSensitivity, -70.0f, 80.0f);
}

void AAVAircraft::OnCamera(const FInputActionValue& V)
{
	bChaseCamera = !bChaseCamera;
	PilotCamera->SetActive(!bChaseCamera);
	ChaseCamera->SetActive(bChaseCamera);
	HeadYaw = 0.0f;
	HeadPitch = RestHeadPitch;
}

void AAVAircraft::OnRecenter(const FInputActionValue& V)
{
	HeadYaw = 0.0f;
	HeadPitch = RestHeadPitch;
}

void AAVAircraft::OnExitStarted(const FInputActionValue& V)
{
	bExitHeld = true;
	ExitHeldSeconds = 0.0f;
}

void AAVAircraft::OnExitCompleted(const FInputActionValue& V)
{
	if (bExitHeld && Occupant.IsValid())
	{
		ExitHint.Show(this);
	}
	bExitHeld = false;
	ExitHeldSeconds = 0.0f;
}

void AAVAircraft::OnClick(const FInputActionValue& V)
{
	UPrimitiveComponent* C = FocusedControl.Get();
	if (C && C->Implements<UAVInteractable>() && IAVInteractable::Execute_CanInteract(C, this))
	{
		IAVInteractable::Execute_Interact(C, this, EAVInteractionPhase::Pressed);
	}
}

// --- Cockpit display host (AVUI) --------------------------------------------------------------------

void AAVAircraft::GetCockpitDisplayMounts(TArray<FAVCockpitDisplayMount>& Out) const
{
	// The panel's face is at x = 1.19 m (hull space), spanning y -0.5..0.5 and z 0.36..0.70; the
	// control row sits at z = 0.415. Displays stand 4 mm proud of the face. Each mount faces the
	// pilot (mount +X = hull -X, yaw 180); the pilot's right is the hull's +Y, which is the mount's -Y.
	// PFD on the pilot's left, MFD on the right, radio head between them above the control row.
	const FRotator FacePilot(0.0f, 180.0f, 0.0f);
	auto Mount = [&](FName MountRole, float YM, float ZM, float WM, float HM)
	{
		FAVCockpitDisplayMount& M = Out.AddDefaulted_GetRef();
		M.Role = MountRole;
		M.Parent = Hull;
		M.RelativeTransform = FTransform(FacePilot, FVector(1.186f * UUPerMetre, YM * UUPerMetre, ZM * UUPerMetre));
		M.SizeCm = FVector2D(WM * UUPerMetre, HM * UUPerMetre);
	};
	Mount(AV::CockpitDisplayRole::Primary, -0.29f, 0.565f, 0.32f, 0.225f);
	Mount(AV::CockpitDisplayRole::MultiFunction, 0.29f, 0.565f, 0.32f, 0.225f);
	Mount(AV::CockpitDisplayRole::Radio, 0.0f, 0.60f, 0.20f, 0.085f);
}

void AAVAircraft::SetExternalInstrumentsActive(bool bActive)
{
	bExternalInstruments = bActive;
	for (USceneComponent* C : TArray<USceneComponent*>{GaugesLeft, GaugesRight, Annunciator, HorizonBar})
	{
		if (C)
		{
			C->SetVisibility(!bActive);
		}
	}
}

void AAVAircraft::AddCockpitInteractable(UPrimitiveComponent* Control)
{
	if (Control && Control->Implements<UAVInteractable>())
	{
		ExternalControls.AddUnique(Control);
	}
}

void AAVAircraft::RemoveCockpitInteractable(UPrimitiveComponent* Control)
{
	ExternalControls.Remove(Control);
	if (FocusedControl.Get() == Control)
	{
		FocusedControl.Reset();
	}
}

void AAVAircraft::PublishCockpitPrompt()
{
	UPrimitiveComponent* F = FocusedControl.Get();
	const FText Prompt = F && F->Implements<UAVInteractable>() ? IAVInteractable::Execute_GetInteractionPrompt(F, this) : FText::GetEmpty();
	if (Prompt.EqualTo(LastPublishedPrompt))
	{
		return;
	}
	LastPublishedPrompt = Prompt;
	if (UAVEventBus* Bus = UAVEventBus::Get(this))
	{
		FAVInteractionPromptEvent E;
		E.Prompt = Prompt;
		E.KeyHint = NSLOCTEXT("AVFlight", "ClickHint", "LMB");
		E.Source = TEXT("Cockpit");
		Bus->Publish(E);
	}
}

// --- Possession and services --------------------------------------------------------------------

// --- Orbital travel (WS6) --------------------------------------------------------------------------

IAVOrbitalNavigation* AAVAircraft::GetNavigation() const
{
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	return Registry ? Registry->Get<IAVOrbitalNavigation>() : nullptr;
}

void AAVAircraft::OnDrive(const FInputActionValue& V)
{
	AV::Flight::Controls& C = FlightMovement->GetControls();
	if (FlightMovement->GetPureSpec().Drive.MaxThrust <= 0.0)
	{
		UE_LOG(LogAVFlight, Log, TEXT("%s has no vacuum drive."), *GetName());
		return;
	}
	C.bDrive = !C.bDrive;
	UE_LOG(LogAVFlight, Log, TEXT("Vacuum drive %s."), C.bDrive ? TEXT("armed") : TEXT("off"));
}

void AAVAircraft::OnCruise(const FInputActionValue& V)
{
	if (IAVOrbitalNavigation* Nav = GetNavigation()) { Nav->ToggleCruise(); }
}

void AAVAircraft::OnNavTarget(const FInputActionValue& V)
{
	if (IAVOrbitalNavigation* Nav = GetNavigation()) { Nav->CycleNavTarget(); }
}

void AAVAircraft::OnAutopilot(const FInputActionValue& V)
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
		UE_LOG(LogAVFlight, Log, TEXT("Autopilot: pick a target first (N)."));
	}
}

void AAVAircraft::OnWarpUp(const FInputActionValue& V)
{
	if (IAVOrbitalNavigation* Nav = GetNavigation()) { Nav->StepWarp(1); }
}

void AAVAircraft::OnWarpDown(const FInputActionValue& V)
{
	if (IAVOrbitalNavigation* Nav = GetNavigation()) { Nav->StepWarp(-1); }
}

bool AAVAircraft::GetOrbitalKinematics(FAVVehicleKinematics& Out) const
{
	if (!FlightMovement)
	{
		return false;
	}
	const AV::Flight::State& St = FlightMovement->GetState();
	Out.Position = St.Position;
	Out.Velocity = St.Velocity;
	Out.Orientation = St.Orientation;
	Out.AngularVelocity = St.AngularVelocity;
	return true;
}

void AAVAircraft::SetOrbitalKinematics(const FAVVehicleKinematics& In)
{
	if (FlightMovement)
	{
		FlightMovement->SetSimKinematics(In.Position, In.Velocity, In.Orientation, In.AngularVelocity);
	}
}

void AAVAircraft::SetExternalControl(EAVExternalControl Mode)
{
	if (FlightMovement)
	{
		FlightMovement->SetExternalControl(Mode);
	}
}

EAVExternalControl AAVAircraft::GetExternalControl() const
{
	return FlightMovement ? FlightMovement->GetExternalControl() : EAVExternalControl::None;
}

FAVVehicleStatus AAVAircraft::GetVehicleStatus() const
{
	FAVVehicleStatus Out;
	if (!FlightMovement)
	{
		return Out;
	}
	const AV::Flight::State& St = FlightMovement->GetState();
	const AV::Flight::AircraftSpec& S = FlightMovement->GetPureSpec();
	const AV::Flight::Controls& C = FlightMovement->GetControls();
	Out.bPiloted = Occupant.IsValid();
	Out.bGrounded = St.WheelsOnGround > 0 || St.bHullContact || St.Phase == AV::Flight::FlightPhase::Parked;
	Out.bCrashed = St.Phase == AV::Flight::FlightPhase::Crashed;
	Out.bThrusting = St.DriveSpool > 0.02 || (St.Air.Density > 1e-6 && St.EngineSpool > 0.05);
	Out.Throttle01 = C.Throttle;
	Out.MaxVacuumAccel = S.Drive.MaxThrust > 0.0 ? S.Drive.MaxThrust / St.Mass(S) : 0.0;
	Out.NoseRadius = 0.6;
	return Out;
}

void AAVAircraft::PossessedBy(AController* NewController)
{
	Super::PossessedBy(NewController);
	if (!NewController || !NewController->IsPlayerController())
	{
		return;
	}
	FrameAnchor->bIsFocus = true;
	FlightMovement->SetPiloted(true);
	PanelLight->SetVisibility(true);
	RegisterServices();
	HeadYaw = 0.0f;
	HeadPitch = RestHeadPitch;
	PitchInput = RollInput = YawInput = ThrottleInput = BrakeInput = 0.0f;
	if (bAutoStartOnBoard && !IsCrashed())
	{
		FlightMovement->GetControls().bEngineOn = true;
		bCanopyWantsOpen = false;
	}
}

void AAVAircraft::UnPossessed()
{
	if (const APlayerController* PC = Cast<APlayerController>(Controller))
	{
		if (UEnhancedInputLocalPlayerSubsystem* Input = ULocalPlayer::GetSubsystem<UEnhancedInputLocalPlayerSubsystem>(PC->GetLocalPlayer()))
		{
			if (FlightMappingContext)
			{
				Input->RemoveMappingContext(FlightMappingContext);
			}
		}
	}
	UnregisterServices();
	FrameAnchor->bIsFocus = false;
	FlightMovement->SetPiloted(false);
	PanelLight->SetVisibility(false);
	PitchInput = RollInput = YawInput = ThrottleInput = BrakeInput = 0.0f;
	bExitHeld = false;
	FocusedControl.Reset();
	PublishCockpitPrompt();
	Super::UnPossessed();
}

void AAVAircraft::RegisterServices()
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

void AAVAircraft::UnregisterServices()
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

FAVStreamingFocusInfo AAVAircraft::GetStreamingFocus() const
{
	FAVStreamingFocusInfo Focus;
	Focus.EnginePosition = GetActorLocation();
	Focus.Velocity = FlightMovement->Velocity;
	Focus.LookAheadSeconds = 3.0f;
	Focus.Priority = 1.5f;
	Focus.bNeedsCollision = true;
	return Focus;
}

FAVListenerContext AAVAircraft::GetListenerContext() const
{
	FAVListenerContext Context;
	Context.Space = bChaseCamera ? EAVAcousticSpace::OpenAir : EAVAcousticSpace::Cockpit;
	Context.CabinSeal01 = bChaseCamera ? 0.0f : CockpitState.CabinSeal01;
	Context.ExternalAirDensity = static_cast<float>(FlightMovement->GetEnvironment().AirDensity);
	Context.Velocity = FlightMovement->Velocity;
	Context.bRadioBlackout = CockpitState.Heating01 > 0.8f;
	return Context;
}

// --- Boarding and leaving ------------------------------------------------------------------------

bool AAVAircraft::IsCrashed() const
{
	return FlightMovement->GetState().Phase == AV::Flight::FlightPhase::Crashed;
}

bool AAVAircraft::CanInteract_Implementation(AActor* Interactor) const
{
	const IAVSeatOccupant* Occ = Cast<IAVSeatOccupant>(Interactor);
	if (Occupant.IsValid() || !Occ || Interactor == this || FrameAnchor->IsAway())
	{
		return false;
	}
	FAVSeatRequest Request;
	Request.AttachTo = Seat;
	Request.PossessPawn = const_cast<AAVAircraft*>(this);
	return Occ->CanEnterSeat(Request);
}

FText AAVAircraft::GetInteractionPrompt_Implementation(AActor* Interactor) const
{
	return IsCrashed() ? LOCTEXT("BoardWreck", "Climb into the wreck") : LOCTEXT("Board", "Board aircraft");
}

void AAVAircraft::Interact_Implementation(AActor* Interactor, EAVInteractionPhase Phase)
{
	if (Phase != EAVInteractionPhase::Pressed || Occupant.IsValid())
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
	Request.BlendSeconds = 0.6f;
	Request.AcousticSpace = EAVAcousticSpace::Cockpit;
	Request.CabinSeal01 = 1.0f - CanopyOpen01;
	Occupant = Interactor; // before EnterSeat: it possesses us synchronously
	FlightMovement->Unpark();
	if (!Occ->EnterSeat(Request))
	{
		Occupant.Reset();
	}
}

FTransform AAVAircraft::MakeExitTransform(const FVector& OffsetM) const
{
	const FTransform Body = GetActorTransform();
	FVector Up = -FlightMovement->GetEnvironment().Gravity.GetSafeNormal();
	if (Up.IsNearlyZero())
	{
		Up = Body.GetUnitAxis(EAxis::Z);
	}
	FVector Fwd = FVector::VectorPlaneProject(Body.GetUnitAxis(EAxis::X), Up).GetSafeNormal();
	if (Fwd.IsNearlyZero())
	{
		Fwd = FVector::VectorPlaneProject(Body.GetUnitAxis(EAxis::Z), Up).GetSafeNormal();
	}
	return FTransform(FRotationMatrix::MakeFromXZ(Fwd, Up).ToQuat(), Body.TransformPosition(OffsetM * UUPerMetre));
}

bool AAVAircraft::ExitAircraft(bool bEject)
{
	AActor* OccupantActor = Occupant.Get();
	IAVSeatOccupant* Occ = Cast<IAVSeatOccupant>(OccupantActor);
	if (!Occ)
	{
		Occupant.Reset();
		return false;
	}
	const FVector OffsetM = bEject ? EjectOffset : ExitOffset;
	const FTransform Exit = MakeExitTransform(OffsetM);
	const AV::DVec3 Offset{OffsetM.X, OffsetM.Y, OffsetM.Z};
	FVector Inherited = AV::ToUU(AV::Flight::PointVelocity(FlightMovement->GetState(), Offset));
	if (bEject)
	{
		Inherited += GetActorUpVector() * (EjectSpeed * UUPerMetre);
	}
	bCanopyWantsOpen = true;
	if (bEject)
	{
		CanopyOpen01 = 1.0f;
	}
	FlightMovement->GetControls().Throttle = bEject ? FlightMovement->GetControls().Throttle : 0.0;
	if (!bEject)
	{
		Throttle = 0.0f;
	}
	Occupant.Reset(); // ExitSeat hands the controller back synchronously (our UnPossessed runs)
	if (!Occ->ExitSeat(Exit, Inherited))
	{
		Occupant = OccupantActor;
		return false;
	}
	UE_LOG(LogAVFlight, Log, TEXT("%s: pilot %s at %.1f m/s"), *GetName(), bEject ? TEXT("ejected") : TEXT("stepped out"), Inherited.Size() / UUPerMetre);
	return true;
}

void AAVAircraft::UpdateExitHold(float DeltaSeconds)
{
	if (ExitHint.Tick(this, DeltaSeconds, bExitHeld || !Occupant.IsValid()))
	{
		LastPublishedPrompt = FText::GetEmpty(); // it lay over the cockpit's own prompt: publish that again
	}
	if (!bExitHeld || !Occupant.IsValid())
	{
		return;
	}
	ExitHeldSeconds += DeltaSeconds;
	const AV::Flight::State& St = FlightMovement->GetState();
	const bool bStepOut = IsCrashed() || ((St.WheelsOnGround > 0 || St.bHullContact) && St.Velocity.Length() < MaxStepOutSpeed);
	if (ExitHeldSeconds >= (bStepOut ? ExitHoldSeconds : EjectHoldSeconds))
	{
		bExitHeld = false;
		ExitAircraft(!bStepOut);
	}
}

// --- Cockpit controls ----------------------------------------------------------------------------

bool AAVAircraft::IsCockpitControlUsable(const AActor* Interactor) const
{
	return Interactor && (Interactor == this || Interactor == Occupant.Get());
}

void AAVAircraft::OperateCockpitControl(EAVCockpitControl Control)
{
	AV::Flight::Controls& C = FlightMovement->GetControls();
	switch (Control)
	{
	case EAVCockpitControl::GearLever: C.bGearDown = !C.bGearDown; break;
	case EAVCockpitControl::FlapLever: C.FlapStage = (C.FlapStage + 1) % 3; break;
	case EAVCockpitControl::EngineMaster: C.bEngineOn = !C.bEngineOn; break;
	case EAVCockpitControl::AssistMode:
		C.Assist = C.Assist == AV::Flight::AssistMode::Assist ? AV::Flight::AssistMode::Direct
			: (C.Assist == AV::Flight::AssistMode::Direct ? AV::Flight::AssistMode::Stability : AV::Flight::AssistMode::Assist);
		break;
	case EAVCockpitControl::ParkingBrake: C.bParkingBrake = !C.bParkingBrake; break;
	case EAVCockpitControl::Canopy: bCanopyWantsOpen = !bCanopyWantsOpen; break;
	case EAVCockpitControl::LandingLight:
		bLandingLight = !bLandingLight;
		LandingLight->SetVisibility(bLandingLight);
		break;
	default: break;
	}
	FlightMovement->Unpark();
}

void AAVAircraft::UpdateCockpitFocus()
{
	FocusedControl.Reset();
	if (!Occupant.IsValid() || bChaseCamera)
	{
		PublishCockpitPrompt();
		return;
	}
	const FVector Start = PilotCamera->GetComponentLocation();
	const FVector End = Start + PilotCamera->GetForwardVector() * (1.6f * UUPerMetre);
	FCollisionQueryParams Params(SCENE_QUERY_STAT(AVCockpitFocus), false);
	float Best = TNumericLimits<float>::Max();
	auto Consider = [&](UPrimitiveComponent* C, float AcceptCm)
	{
		if (!C || !C->IsVisible())
		{
			return;
		}
		FHitResult Hit;
		// Slightly fat: test the centre ray and accept controls within AcceptCm of it.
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
		// Bezel keys and knobs are small: accept only what the ray really points at (1.2 cm).
		Consider(W.Get(), 1.2f);
	}
	PublishCockpitPrompt();
}

// --- Per step: cockpit bus -------------------------------------------------------------------------

void AAVAircraft::OnFlightStepped(double StepSeconds)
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

void AAVAircraft::UpdateCockpitState()
{
	const AV::Flight::State& St = FlightMovement->GetState();
	const AV::Flight::AircraftSpec& S = FlightMovement->GetPureSpec();
	const AV::Flight::Controls& C = FlightMovement->GetControls();
	const AV::DVec3 Up = St.Position.Normalized();
	const double R = St.Position.Length();

	double SeaLevel = R - FlightMovement->GetEnvironment().Altitude;
	if (const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this))
	{
		const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
		if (const IAVPlanetSurface* Surface = Registry ? Registry->Get<IAVPlanetSurface>(Frames->GetActiveFrameId()) : nullptr)
		{
			double Sea = 0.0;
			SeaLevel = Surface->GetSeaLevelRadius(Sea) ? Sea : Surface->GetMeanRadius();
		}
	}

	if (const UAVUniversalClockSubsystem* Clock = UAVUniversalClockSubsystem::Get(this))
	{
		CockpitState.UniversalTime = Clock->GetUniversalTime();
	}
	CockpitState.TrueAirspeed = St.Air.TrueAirspeed;
	CockpitState.GroundSpeed = St.Velocity.Length();
	CockpitState.AltitudeASL = R - SeaLevel;
	const double Ground = FlightMovement->GetGroundDistance();
	const double Rest = AV::Flight::RestingHeight(S, 9.81);
	CockpitState.AltitudeAGL = Ground < 1.0e8 ? FMath::Max(0.0, Ground - Rest) : CockpitState.AltitudeASL;
	CockpitState.VerticalSpeed = AV::Dot(St.Velocity, Up);
	const AV::Flight::HorizonAttitude H = AV::Flight::ComputeHorizon(St.Position, St.Orientation);
	CockpitState.HorizonAttitude = FRotator(H.Pitch * AV::Flight::RadToDeg, H.Heading * AV::Flight::RadToDeg, H.Roll * AV::Flight::RadToDeg);
	CockpitState.AngleOfAttack = static_cast<float>(St.Air.Alpha);
	CockpitState.LoadFactorG = static_cast<float>(St.Air.SpecificForceBody.Z / AV::Flight::StandardGravity);
	CockpitState.Throttle01 = static_cast<float>(C.Throttle);
	CockpitState.Fuel01 = S.FuelCapacity > 0.0 ? static_cast<float>(St.Fuel / S.FuelCapacity) : 0.0f;
	CockpitState.bGearDown = St.GearExtension > 0.99;
	CockpitState.bStallWarning = AV::Flight::StallWarning(S, St);
	CockpitState.CabinSeal01 = 1.0f - CanopyOpen01;
	const double V = St.Air.TrueAirspeed;
	CockpitState.Heating01 = static_cast<float>(FMath::Clamp(FMath::Sqrt(FMath::Max(0.0, St.Air.Density) / 1.225) * FMath::Pow(V / 2000.0, 3.0), 0.0, 1.0));

	// Avionics (AVUI glass cockpit).
	CockpitState.bAirData = St.Air.Qbar > AV::Flight::StallWarningMinQbar;
	CockpitState.StallSpeed = CockpitState.bAirData && St.Air.StallSpeed < 1.0e5 ? static_cast<float>(St.Air.StallSpeed) : 0.0f;
	CockpitState.NeverExceedSpeed = 0.0f;
	CockpitState.Mach = static_cast<float>(St.Air.Mach);
	CockpitState.AirDensity = static_cast<float>(St.Air.Density);
	CockpitState.EngineSpool01 = static_cast<float>(St.EngineSpool);
	CockpitState.DriveSpool01 = static_cast<float>(St.DriveSpool);
	CockpitState.RcsAuthority01 = static_cast<float>(St.Air.RcsAuthority);
	CockpitState.GearExtension01 = static_cast<float>(St.GearExtension);
	CockpitState.FlapStage = C.FlapStage;
	CockpitState.MaxFlapStage = 2;
	CockpitState.bExternalView = bChaseCamera;
	CockpitState.bAglValid = Ground < 1.0e8;
	CockpitState.bEngineOn = C.bEngineOn;
	CockpitState.bDriveArmed = C.bDrive;
	CockpitState.bParkingBrake = C.bParkingBrake;
	CockpitState.bLandingLight = bLandingLight;
	CockpitState.bOnGround = St.WheelsOnGround > 0 || St.bHullContact || St.Phase == AV::Flight::FlightPhase::Parked;
	CockpitState.bCrashed = St.Phase == AV::Flight::FlightPhase::Crashed;
	CockpitState.AssistMode = AssistName(C.Assist);
}

void AAVAircraft::SetScriptedInput(float InThrottle, float InYaw, float InBrake, float Seconds, float InPitch, float InRoll)
{
	ScriptedThrottle = FMath::Clamp(InThrottle, 0.0f, 1.0f);
	ScriptedYaw = FMath::Clamp(InYaw, -1.0f, 1.0f);
	ScriptedBrake = FMath::Clamp(InBrake, 0.0f, 1.0f);
	ScriptedPitch = FMath::Clamp(InPitch, -1.0f, 1.0f);
	ScriptedRoll = FMath::Clamp(InRoll, -1.0f, 1.0f);
	ScriptedSeconds = FMath::Max(0.0f, Seconds);
	AV::Flight::Controls& C = FlightMovement->GetControls();
	if (ScriptedSeconds > 0.0f && C.bParkingBrake && ScriptedThrottle > 0.0f)
	{
		C.bParkingBrake = false;
	}
	if (ScriptedSeconds > 0.0f && !IsCrashed())
	{
		C.bEngineOn = true;
	}
}

// --- Per frame -------------------------------------------------------------------------------------

void AAVAircraft::Tick(float DeltaSeconds)
{
	Super::Tick(DeltaSeconds);
	AV_SCOPE_CYCLE(STAT_AV_FlightAircraftTick, AetherVoxel_FlightAircraftTick);

	AV::Flight::Controls& C = FlightMovement->GetControls();
	if (ScriptedSeconds > 0.0f)
	{
		ScriptedSeconds -= DeltaSeconds;
		const bool bEnded = ScriptedSeconds <= 0.0f || !Occupant.IsValid();
		Throttle = bEnded ? 0.0f : ScriptedThrottle;
		ThrottleInput = 0.0f;
		YawInput = bEnded ? 0.0f : ScriptedYaw;
		BrakeInput = bEnded ? 1.0f : ScriptedBrake;
		PitchInput = bEnded ? 0.0f : ScriptedPitch;
		RollInput = bEnded ? 0.0f : ScriptedRoll;
		if (bEnded)
		{
			ScriptedSeconds = 0.0f;
			UE_LOG(LogAVFlight, Log, TEXT("AV.Flight.Input: scripted input ended (%s)."), Occupant.IsValid() ? TEXT("time") : TEXT("pilot left"));
		}
	}
	if (Occupant.IsValid())
	{
		Throttle = FMath::Clamp(Throttle + ThrottleInput * ThrottleRate * DeltaSeconds, 0.0f, 1.0f);
		C.Pitch = PitchInput;
		C.Roll = RollInput;
		C.Yaw = YawInput;
		C.Brake = BrakeInput;
		C.Throttle = Throttle;
		if (Throttle > 0.05f || FMath::Abs(PitchInput) + FMath::Abs(RollInput) + FMath::Abs(YawInput) > 0.0f)
		{
			FlightMovement->Unpark();
		}
	}
	else
	{
		C.Pitch = C.Roll = C.Yaw = 0.0;
		C.Brake = FlightMovement->GetState().Phase == AV::Flight::FlightPhase::Airborne ? 0.0 : 1.0;
	}

	UpdateExitHold(DeltaSeconds);
	UpdateVisuals(DeltaSeconds);
	UpdateCockpitFocus();

	InstrumentTimer += DeltaSeconds;
	if (InstrumentTimer >= 1.0f / 15.0f)
	{
		InstrumentTimer = 0.0f;
		UpdateInstruments();
	}
}

void AAVAircraft::UpdateVisuals(float DeltaSeconds)
{
	const AV::Flight::State& St = FlightMovement->GetState();
	const AV::Flight::AircraftSpec& S = FlightMovement->GetPureSpec();

	// Head and chase camera.
	Head->SetRelativeRotation(FRotator(HeadPitch, HeadYaw, 0.0f));
	ChaseArm->SetRelativeRotation(FRotator(-8.0f + HeadPitch * 0.5f, HeadYaw, 0.0f));

	// Control surfaces (see the header of AVFlightModel.h for the sign conventions).
	const float El = static_cast<float>(St.Elevator * S.Aero.MaxElevator * AV::Flight::RadToDeg);
	const float Ai = static_cast<float>(St.Aileron * S.Aero.MaxAileron * AV::Flight::RadToDeg);
	const float Ru = static_cast<float>(St.Rudder * S.Aero.MaxRudder * AV::Flight::RadToDeg);
	const float Fl = static_cast<float>(St.FlapExtension * 30.0);
	auto Turn = [this](USceneComponent* Hinge, int32 Id, const FRotator& Deflection)
	{
		Hinge->SetRelativeRotation(SurfaceRest[Id] * Deflection.Quaternion()); // deflect, then the hinge line's own tilt
	};
	Turn(ElevatorHinge, AV::Flight::Mesh::Elevator, FRotator(-El, 0.0f, 0.0f));
	Turn(RudderHinge, AV::Flight::Mesh::Rudder, FRotator(0.0f, -Ru, 0.0f));
	Turn(AileronHingeR, AV::Flight::Mesh::AileronR, FRotator(-Ai, 0.0f, 0.0f));
	Turn(AileronHingeL, AV::Flight::Mesh::AileronL, FRotator(Ai, 0.0f, 0.0f));
	Turn(FlapHingeL, AV::Flight::Mesh::FlapL, FRotator(Fl, 0.0f, 0.0f));
	Turn(FlapHingeR, AV::Flight::Mesh::FlapR, FRotator(Fl, 0.0f, 0.0f));

	// Propeller.
	PropAngle = FMath::Fmod(PropAngle + static_cast<float>(St.EngineSpool) * 1900.0f * DeltaSeconds + (St.EngineSpool > 0.01 ? 400.0f * DeltaSeconds : 0.0f), 360.0f);
	Propeller->SetRelativeRotation(FRotator(0.0f, 0.0f, PropAngle));
	PropMesh->SetRelativeRotation(FRotator(0.0f, 0.0f, PropAngle));

	// Canopy.
	CanopyOpen01 = FMath::FInterpConstantTo(CanopyOpen01, bCanopyWantsOpen ? 1.0f : 0.0f, DeltaSeconds, 0.7f);
	CanopyHinge->SetRelativeRotation(FRotator(55.0f * CanopyOpen01, 0.0f, 0.0f));

	// Gear: wheels follow their strut compression; retracting folds them into the airframe.
	int32 Leg = 0;
	for (int32 I = 0; I < S.NumContacts && Leg < GearWheels.Num(); ++I)
	{
		const AV::Flight::ContactSpec& CS = S.Contacts[I];
		if (CS.Kind != AV::Flight::ContactKind::Gear)
		{
			continue;
		}
		const double Ext = St.GearExtension;
		const double Travel = (CS.Length - CS.WheelRadius - St.Contacts[I].Compression) * Ext;
		const AV::DVec3 Wheel = CS.Attach + CS.Dir * Travel;
		const FVector WheelUU(Wheel.X * UUPerMetre, Wheel.Y * UUPerMetre, Wheel.Z * UUPerMetre);
		const FVector AttachUU(CS.Attach.X * UUPerMetre, CS.Attach.Y * UUPerMetre, CS.Attach.Z * UUPerMetre);
		GearWheels[Leg]->SetRelativeLocation(WheelUU);
		GearWheels[Leg]->SetRelativeRotation(FRotator(0.0f, static_cast<float>(St.Contacts[I].SteerAngle * AV::Flight::RadToDeg), 90.0f));
		GearStruts[Leg]->SetRelativeLocation((WheelUU + AttachUU) * 0.5f);
		GearStruts[Leg]->SetRelativeScale3D(FVector(0.08, 0.08, FMath::Max(0.01, Travel)));
		const bool bVisible = Ext > 0.05;
		GearWheels[Leg]->SetVisibility(bVisible);
		GearStruts[Leg]->SetVisibility(bVisible);
		++Leg;
	}

	if (bGeneratedAirframe)
	{
		if (BuiltWindingSign != (CVarFlightFlipWinding.GetValueOnGameThread() == 0 ? 1 : -1))
		{
			BuildGeneratedAirframe();
		}
		UpdateGeneratedGear(DeltaSeconds);
		UpdateLook(DeltaSeconds);
	}

	// Attitude bar: the horizon as the pilot sees it, counter-rotated against bank, lowered by pitch.
	const FRotator Att = CockpitState.HorizonAttitude;
	HorizonBar->SetRelativeLocation(FVector(1.17f * UUPerMetre, 0.0f, 0.6f * UUPerMetre - FMath::Clamp(static_cast<float>(Att.Pitch) * 0.2f, -5.0f, 5.0f)));
	HorizonBar->SetRelativeRotation(FRotator(0.0f, 0.0f, -static_cast<float>(Att.Roll)));
}

void AAVAircraft::UpdateInstruments()
{
	const AV::Flight::State& St = FlightMovement->GetState();
	const AV::Flight::Controls& C = FlightMovement->GetControls();
	const FAVCockpitState& CS = CockpitState;

	const FString Gear = CS.bGearDown ? TEXT("DOWN") : (St.GearExtension < 0.01 ? TEXT("UP") : TEXT("TRANSIT"));
	GaugesLeft->SetText(FText::FromString(FString::Printf(
		TEXT("SPD %4.0f km/h<br>ALT %6.0f m<br>AGL %5.0f m<br>V/S %+5.1f m/s<br>HDG %03.0f"),
		CS.TrueAirspeed * 3.6, CS.AltitudeASL, CS.AltitudeAGL, CS.VerticalSpeed, CS.HorizonAttitude.Yaw)));
	// No air on the vane (orbit, airless moons): AoA is meaningless, show dashes instead of noise.
	const FString Aoa = St.Air.Qbar > AV::Flight::StallWarningMinQbar
		? FString::Printf(TEXT("%4.1f"), CS.AngleOfAttack * AV::Flight::RadToDeg) : FString(TEXT(" --"));
	GaugesRight->SetText(FText::FromString(FString::Printf(
		TEXT("THR %3.0f%%<br>FUEL %3.0f%%<br>AOA %s  G %3.1f<br>GEAR %s  FLAP %d<br>%s"),
		CS.Throttle01 * 100.0f, CS.Fuel01 * 100.0f, *Aoa, CS.LoadFactorG,
		*Gear, C.FlapStage, AssistName(C.Assist))));

	TArray<FString> Warn;
	if (IsCrashed()) { Warn.Add(TEXT("DAMAGED - hold F to leave")); }
	if (CS.bStallWarning) { Warn.Add(TEXT("STALL")); }
	if (!C.bEngineOn) { Warn.Add(TEXT("ENGINE OFF (I)")); }
	if (C.bParkingBrake) { Warn.Add(TEXT("PARK BRAKE")); }
	if (St.Air.RcsAuthority > 0.5 && St.Phase == AV::Flight::FlightPhase::Airborne) { Warn.Add(TEXT("RCS")); }
	if (C.bDrive) { Warn.Add(St.DriveSpool > 0.02 ? FString::Printf(TEXT("DRIVE %.0f%%"), St.DriveSpool * 100.0) : FString(TEXT("DRIVE ARMED"))); }
	if (const IAVOrbitalNavigation* Nav = GetNavigation())
	{
		const FAVOrbitalState& O = Nav->GetOrbitalState();
		if (O.bRadioBlackout) { Warn.Add(TEXT("BLACKOUT")); }
		else if (O.HeatFlux > 20000.0) { Warn.Add(FString::Printf(TEXT("HEAT %.0f kW"), O.HeatFlux / 1000.0)); }
		if (O.bCruise) { Warn.Add(FString::Printf(TEXT("CRUISE %.3g km/s"), O.CruiseSpeed / 1000.0)); }
		if (O.Warp > 1.0 || O.RequestedWarp > 1.0) { Warn.Add(FString::Printf(TEXT("WARP %gx%s"), O.Warp, O.bOnRails ? TEXT(" RAILS") : TEXT(""))); }
		if (!O.NavTarget.IsNone()) { Warn.Add(FString::Printf(TEXT("NAV %s"), *O.NavTarget.ToString())); }
		if (!O.bInAtmosphere && !O.BodyId.IsNone() && St.Phase == AV::Flight::FlightPhase::Airborne)
		{
			Warn.Add(O.bClosedOrbit
				? FString::Printf(TEXT("AP %.0f km PE %.0f km"), O.ApoapsisAltitude / 1000.0, O.PeriapsisAltitude / 1000.0)
				: FString::Printf(TEXT("ESCAPE PE %.0f km"), O.PeriapsisAltitude / 1000.0));
		}
	}
	if (UPrimitiveComponent* F = FocusedControl.Get(); F && F->Implements<UAVInteractable>())
	{
		Warn.Add(FString::Printf(TEXT("[LMB] %s"), *IAVInteractable::Execute_GetInteractionPrompt(F, this).ToString()));
	}
	Annunciator->SetText(FText::FromString(FString::Join(Warn, TEXT("  "))));
	Annunciator->SetTextRenderColor(CS.bStallWarning || IsCrashed() ? FColor(255, 60, 40) : FColor(255, 200, 60));

	for (UAVCockpitControlComponent* Ctl : CockpitControls)
	{
		switch (Ctl->Control)
		{
		case EAVCockpitControl::GearLever: Ctl->SetVisualState(C.bGearDown, C.bGearDown ? 0.0f : 1.0f); break;
		case EAVCockpitControl::FlapLever: Ctl->SetVisualState(C.FlapStage > 0, 1.0f - C.FlapStage * 0.5f); break;
		case EAVCockpitControl::EngineMaster: Ctl->SetVisualState(C.bEngineOn, C.bEngineOn ? 1.0f : 0.0f); break;
		case EAVCockpitControl::AssistMode: Ctl->SetVisualState(C.Assist == AV::Flight::AssistMode::Assist, static_cast<float>(C.Assist) * 0.5f); break;
		case EAVCockpitControl::ParkingBrake: Ctl->SetVisualState(!C.bParkingBrake, C.bParkingBrake ? 0.0f : 1.0f); break;
		case EAVCockpitControl::Canopy: Ctl->SetVisualState(!bCanopyWantsOpen, bCanopyWantsOpen ? 1.0f : 0.0f); break;
		case EAVCockpitControl::LandingLight: Ctl->SetVisualState(bLandingLight, bLandingLight ? 1.0f : 0.0f); break;
		default: break;
		}
	}
}

void AAVAircraft::Repair()
{
	FlightMovement->Repair();
	FlightMovement->GetControls().bEngineOn = Occupant.IsValid();
}

void AAVAircraft::CollectOverlay(TArray<FString>& Lines) const
{
	const AV::Flight::State& St = FlightMovement->GetState();
	const FAVCockpitState& CS = CockpitState;
	// Same gate as the panel: with no dynamic pressure the AoA is meaningless noise.
	const FString AoaText = St.Air.Qbar > AV::Flight::StallWarningMinQbar
		? FString::Printf(TEXT("%.1f"), CS.AngleOfAttack * AV::Flight::RadToDeg) : FString(TEXT("--"));
	Lines.Add(FString::Printf(TEXT("Flight %s: %s%s  TAS %.1f m/s  ALT %.0f  AGL %.0f m  V/S %+.1f  AoA %s  %.1fg  thr %.0f%%  fuel %.0f%%  %s%s"),
		*GetName(), PhaseName(St.Phase), Occupant.IsValid() ? TEXT(" (piloted)") : TEXT(""),
		CS.TrueAirspeed, CS.AltitudeASL, CS.AltitudeAGL, CS.VerticalSpeed, *AoaText, CS.LoadFactorG,
		CS.Throttle01 * 100.0f, CS.Fuel01 * 100.0f, AssistName(FlightMovement->GetControls().Assist),
		FlightMovement->IsUsingAnalyticGround() ? TEXT("  [analytic ground]") : TEXT("")));
	// "wheels 0, off 0.1 s" during a take-off roll is a bounce over a bump, not a lift-off.
	const FString Contact = St.WheelsOnGround > 0 || St.bHullContact
		? FString::Printf(TEXT("wheels %d%s"), St.WheelsOnGround, St.bHullContact ? TEXT(" +hull") : TEXT(""))
		: FString::Printf(TEXT("wheels 0, off %.1f s"), St.AirborneTime);
	Lines.Add(FString::Printf(TEXT("  rho %.3f kg/m3  Vs %.1f m/s  %s  gear %.0f%%  flaps %.0f%%  RCS %.0f%%"),
		St.Air.Density, St.Air.StallSpeed < 1e6 ? St.Air.StallSpeed : 0.0, *Contact, St.GearExtension * 100.0,
		St.FlapExtension * 100.0, St.Air.RcsAuthority * 100.0));
}

#undef LOCTEXT_NAMESPACE
