// Copyright AetherVoxel. All rights reserved.

#include "AVSaucer.h"
#include "AVNaniteTwins.h"
#include "AVFlightModule.h"
#include "AVFlightStats.h"
#include "AVSaucerMovementComponent.h"
#include "AVSolidComponent.h"
#include "AVCoreConversions.h"
#include "AVHardSurfaceUpload.h"
#include "Contracts/AVPlanetSurface.h"
#include "Contracts/AVSeatOccupant.h"
#include "Debug/AVDebugSubsystem.h"
#include "Events/AVCoreEvents.h"
#include "Events/AVEventBus.h"
#include "Frames/AVFrameAnchorComponent.h"
#include "Frames/AVFrameSubsystem.h"
#include "Pure/AVGasGiantAtmosphere.h"
#include "Pure/AVSaucerDetailMesh.h"
#include "Pure/AVSaucerHullMesh.h"
#include "Services/AVServiceRegistry.h"
#include "Time/AVUniversalClockSubsystem.h"

#include "Async/Async.h"
#include "Camera/CameraComponent.h"
#include "Camera/PlayerCameraManager.h"
#include "Components/BoxComponent.h"
#include "Pure/AVParking.h"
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
#include "HAL/IConsoleManager.h"
#include "InputAction.h"
#include "InputCoreTypes.h"
#include "InputMappingContext.h"
#include "InputModifiers.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Materials/MaterialInterface.h"
#include "ProceduralMeshComponent.h"
#include "UObject/ConstructorHelpers.h"

#define LOCTEXT_NAMESPACE "AVFlight"

static TAutoConsoleVariable<int32> CVarSaucerFlipWinding(
	TEXT("AV.Saucer.FlipWinding"), 0,
	TEXT("1 = build the generated saucer hull with the opposite triangle winding. Default 0 is Unreal's front face:\n")
	TEXT("(c - a) x (b - a) points outward (Kanpeki, UE 5.8: the right-handed winding rendered inside-out)."));

/** What the instruments show about the gas-giant layer around the saucer. */
struct FAVSaucerLayerReadout
{
	AV::GasGiant::Sample Sample;
	FString LayerName;
};

namespace AVSaucerLocal
{
	constexpr float SaucerUUPerMetre = 100.0f;

	FVector SaucerUU(const AV::DVec3& M) { return FVector(M.X, M.Y, M.Z) * SaucerUUPerMetre; }

	const TCHAR* SaucerAssistName(AV::Saucer::SaucerAssist A)
	{
		switch (A)
		{
		case AV::Saucer::SaucerAssist::Drift: return TEXT("DRIFT");
		case AV::Saucer::SaucerAssist::Direct: return TEXT("DIRECT");
		case AV::Saucer::SaucerAssist::Vector: return TEXT("VECTOR");
		default: return TEXT("STATION");
		}
	}

	const TCHAR* SaucerPhaseName(AV::Saucer::SaucerPhase P)
	{
		switch (P)
		{
		case AV::Saucer::SaucerPhase::Parked: return TEXT("parked");
		case AV::Saucer::SaucerPhase::Grounded: return TEXT("landed");
		case AV::Saucer::SaucerPhase::Airborne: return TEXT("flying");
		default: return TEXT("DESTROYED");
		}
	}

	/** Copy a generated section into a procedural mesh section (metres -> UU). */
	void SaucerUploadSection(UProceduralMeshComponent* Mesh, int32 Index, const AV::Saucer::HullMesh::Section& S, const FVector& OffsetM = FVector::ZeroVector)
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
			Positions.Add((FVector(V.Px, V.Py, V.Pz) + OffsetM) * SaucerUUPerMetre);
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

	/** km/h with enough digits for creeping and for orbital speed alike. */
	FString SaucerKmh(double MetresPerSecond)
	{
		const double K = MetresPerSecond * 3.6;
		return K < 10.0 ? FString::Printf(TEXT("%.1f km/h"), K) : FString::Printf(TEXT("%s km/h"), *FText::AsNumber(FMath::RoundToInt64(K)).ToString());
	}

	UMaterialInterface* SaucerLoadOr(const TSoftObjectPtr<UMaterialInterface>& Soft, UMaterialInterface* Fallback)
	{
		UMaterialInterface* M = Soft.IsNull() ? nullptr : Soft.LoadSynchronous();
		return M ? M : Fallback;
	}
}

using namespace AVSaucerLocal;

// --- Construction --------------------------------------------------------------------------------

AAVSaucer::AAVSaucer(const FObjectInitializer& ObjectInitializer)
	: Super(ObjectInitializer)
{
	PrimaryActorTick.bCanEverTick = true;
	PrimaryActorTick.TickGroup = TG_PrePhysics;
	CreateDefaultSubobject<UAVNaniteTwins>(TEXT("NaniteTwins")); // draws the generated parts with Nanite where they are baked
	AutoPossessPlayer = EAutoReceiveInput::Disabled;
	AutoPossessAI = EAutoPossessAI::Disabled;
	bFindCameraComponentWhenViewTarget = true;

	HullMaterial = TSoftObjectPtr<UMaterialInterface>(FSoftObjectPath(TEXT("/Game/AVFlight/Saucer/M_AVSaucerHull.M_AVSaucerHull")));
	GlassMaterial = TSoftObjectPtr<UMaterialInterface>(FSoftObjectPath(TEXT("/Game/AVFlight/Saucer/M_AVSaucerGlass.M_AVSaucerGlass")));
	GlowMaterial = TSoftObjectPtr<UMaterialInterface>(FSoftObjectPath(TEXT("/Game/AVFlight/Saucer/M_AVSaucerGlow.M_AVSaucerGlow")));
	DetailMaterial = TSoftObjectPtr<UMaterialInterface>(FSoftObjectPath(TEXT("/Game/AVFlight/Vehicles/M_AVVehicleSurface.M_AVVehicleSurface")));
	WormholeRingMaterial = TSoftObjectPtr<UMaterialInterface>(FSoftObjectPath(TEXT("/Game/AVFlight/Saucer/M_AVWormholeRing.M_AVWormholeRing")));
	WormholeThroatMaterial = TSoftObjectPtr<UMaterialInterface>(FSoftObjectPath(TEXT("/Game/AVFlight/Saucer/M_AVWormholeThroat.M_AVWormholeThroat")));
	WormholeTunnelMaterial = TSoftObjectPtr<UMaterialInterface>(FSoftObjectPath(TEXT("/Game/AVFlight/Saucer/M_AVWormholeTunnel.M_AVWormholeTunnel")));
	WormholePostMaterial = TSoftObjectPtr<UMaterialInterface>(FSoftObjectPath(TEXT("/Game/AVFlight/Saucer/M_AVWormholePost.M_AVWormholePost")));
	// What shows through the throat: each world's own light (sky, regolith, dunes, cloud bands).
	WormholeDestinationColors.Add(TEXT("HomePlanet"), FLinearColor(0.35f, 0.62f, 1.0f));
	WormholeDestinationColors.Add(TEXT("Moon"), FLinearColor(0.72f, 0.74f, 0.8f));
	WormholeDestinationColors.Add(TEXT("DuneWorld"), FLinearColor(1.0f, 0.62f, 0.3f));
	WormholeDestinationColors.Add(TEXT("CloudGiant"), FLinearColor(0.95f, 0.78f, 0.52f));

	static ConstructorHelpers::FObjectFinder<UStaticMesh> CubeF(TEXT("/Engine/BasicShapes/Cube.Cube"));

	HullMesh = CreateDefaultSubobject<UProceduralMeshComponent>(TEXT("HullMesh"));
	HullMesh->bUseComplexAsSimpleCollision = false;
	HullMesh->SetCollisionProfileName(UCollisionProfile::BlockAllDynamic_ProfileName);
	HullMesh->SetMobility(EComponentMobility::Movable);
	HullMesh->SetCanEverAffectNavigation(false);
	HullMesh->bVisibleInRayTracing = false; // the procedural proxy cannot restore an evicted BLAS
	RootComponent = HullMesh;

	FrameAnchor = CreateDefaultSubobject<UAVFrameAnchorComponent>(TEXT("FrameAnchor"));
	FrameAnchor->bStaysOnBody = true; // parked, it waits on its own body while the player is elsewhere

	// Boarding zone: rim to ground, 3.5 m wider than the disc all round. Visibility only, so it never
	// blocks movement, physics or ground probes (those use object types and other channels).
	BoardingZone = CreateDefaultSubobject<UBoxComponent>(TEXT("BoardingZone"));
	BoardingZone->SetupAttachment(HullMesh);
	BoardingZone->SetBoxExtent(FVector(10.5f, 10.5f, 1.35f) * SaucerUUPerMetre); // rim + 3.5 m (Kanpeki: 2-3 m out missed)
	BoardingZone->SetRelativeLocation(FVector(0.0f, 0.0f, -1.15f) * SaucerUUPerMetre);
	BoardingZone->SetCollisionEnabled(ECollisionEnabled::QueryOnly);
	BoardingZone->SetCollisionObjectType(ECC_Pawn);
	BoardingZone->SetCollisionResponseToAllChannels(ECR_Ignore);
	BoardingZone->SetCollisionResponseToChannel(ECC_Visibility, ECR_Block);
	BoardingZone->SetGenerateOverlapEvents(false);
	BoardingZone->SetCanEverAffectNavigation(false);
	BoardingZone->SetHiddenInGame(true);
	HullSolid = CreateDefaultSubobject<UAVSolidComponent>(TEXT("HullSolid"));
	HullSolid->SetupAttachment(HullMesh);
	HullSolid->MakeHull();
	Skirt = CreateDefaultSubobject<UAVSolidComponent>(TEXT("Skirt"));
	Skirt->SetupAttachment(HullMesh);
	Skirt->MakeWalkerBlock();
	Skirt->SetCollisionEnabled(ECollisionEnabled::NoCollision); // until it stands (Raise)
	SaucerMovement = CreateDefaultSubobject<UAVSaucerMovementComponent>(TEXT("SaucerMovement"));
	SaucerMovement->SetUpdatedComponent(HullMesh);

	Interior = CreateDefaultSubobject<UProceduralMeshComponent>(TEXT("Interior"));
	Interior->SetupAttachment(HullMesh);
	Interior->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	Interior->SetCanEverAffectNavigation(false);
	Interior->bVisibleInRayTracing = false;
	Interior->SetCullDistance(300.0f * SaucerUUPerMetre);
	auto MakeDetail = [this](const TCHAR* Name, float CullMetres)
	{
		UProceduralMeshComponent* C = CreateDefaultSubobject<UProceduralMeshComponent>(Name);
		C->SetupAttachment(HullMesh);
		C->SetCollisionEnabled(ECollisionEnabled::NoCollision);
		C->SetCanEverAffectNavigation(false);
		C->bVisibleInRayTracing = false;
		C->SetCullDistance(CullMetres * SaucerUUPerMetre);
		return C;
	};
	DetailMesh = MakeDetail(TEXT("DetailMesh"), 400.0f);
	BayMesh = MakeDetail(TEXT("BayMesh"), 400.0f);
	DetailMesh->SetCastShadow(false); // a few centimetres proud of a hull that casts its own
	BayMesh->SetCastShadow(false);

	// Landing legs at the flight model's gear contacts.
	const AV::Saucer::SaucerSpec Default = AV::Saucer::MakeGasGiantSaucerSpec();
	int32 Leg = 0;
	for (int32 I = 0; I < Default.NumContacts; ++I)
	{
		const AV::Flight::ContactSpec& C = Default.Contacts[I];
		if (C.Kind != AV::Flight::ContactKind::Gear)
		{
			continue;
		}
		UProceduralMeshComponent* L = CreateDefaultSubobject<UProceduralMeshComponent>(*FString::Printf(TEXT("Leg%d"), Leg++));
		L->SetupAttachment(HullMesh);
		L->SetRelativeLocation(SaucerUU(C.Attach));
		L->bVisibleInRayTracing = false; // moves with the strut
		L->SetCollisionEnabled(ECollisionEnabled::NoCollision);
		L->SetCanEverAffectNavigation(false);
		Legs.Add(L);
	}

	// Pilot under the dome (cabin floor at z 0.95, dome apex 2.75).
	Seat = CreateDefaultSubobject<USceneComponent>(TEXT("Seat"));
	Seat->SetupAttachment(HullMesh);
	Seat->SetRelativeLocation(FVector(-0.5f, 0.0f, 1.38f) * SaucerUUPerMetre);
	Head = CreateDefaultSubobject<USceneComponent>(TEXT("Head"));
	Head->SetupAttachment(HullMesh);
	Head->SetRelativeLocation(FVector(-0.35f, 0.0f, 1.95f) * SaucerUUPerMetre);
	PilotCamera = CreateDefaultSubobject<UCameraComponent>(TEXT("PilotCamera"));
	PilotCamera->SetupAttachment(Head);
	PilotCamera->SetFieldOfView(90.0f);
	PilotCamera->bUsePawnControlRotation = false;

	ChaseArm = CreateDefaultSubobject<USpringArmComponent>(TEXT("ChaseArm"));
	ChaseArm->SetupAttachment(HullMesh);
	ChaseArm->TargetArmLength = 30.0f * SaucerUUPerMetre;
	ChaseArm->SocketOffset = FVector(0.0f, 0.0f, 6.0f * SaucerUUPerMetre);
	ChaseArm->bDoCollisionTest = false;
	ChaseArm->bEnableCameraLag = true;
	ChaseArm->CameraLagSpeed = 6.0f;
	ChaseArm->bEnableCameraRotationLag = true;
	ChaseArm->CameraRotationLagSpeed = 4.0f;
	ChaseArm->bUsePawnControlRotation = false;
	ChaseCamera = CreateDefaultSubobject<UCameraComponent>(TEXT("ChaseCamera"));
	ChaseCamera->SetupAttachment(ChaseArm, USpringArmComponent::SocketName);
	ChaseCamera->SetFieldOfView(80.0f);
	ChaseCamera->SetAutoActivate(false);

	// Console instruments: three text columns on the console face, the annunciator below them.
	FlightText = MakeText(TEXT("FlightText"), FVector(0.615, -0.66, 1.60), FRotator(0.0f, 180.0f, 0.0f), 2.4f);
	HullText = MakeText(TEXT("HullText"), FVector(0.615, -0.20, 1.60), FRotator(0.0f, 180.0f, 0.0f), 2.4f);
	AirText = MakeText(TEXT("AirText"), FVector(0.615, 0.26, 1.60), FRotator(0.0f, 180.0f, 0.0f), 2.4f);
	Annunciator = MakeText(TEXT("Annunciator"), FVector(0.615, -0.66, 1.30), FRotator(0.0f, 180.0f, 0.0f), 2.6f);
	BoardPrompt = MakeText(TEXT("BoardPrompt"), FVector(0.0, 0.0, 0.8), FRotator::ZeroRotator, 22.0f);
	BoardPrompt->SetHorizontalAlignment(EHTA_Center);
	BoardPrompt->SetVerticalAlignment(EVRTA_TextCenter);
	BoardPrompt->SetTextRenderColor(FColor(235, 245, 255));
	BoardPrompt->SetVisibility(false);

	MakeControl(TEXT("CtlLegs"), EAVCockpitControl::GearLever, FVector(0.60, -0.40, 1.10));
	MakeControl(TEXT("CtlDrive"), EAVCockpitControl::EngineMaster, FVector(0.60, -0.20, 1.10));
	MakeControl(TEXT("CtlAssist"), EAVCockpitControl::AssistMode, FVector(0.60, 0.0, 1.10));
	MakeControl(TEXT("CtlShield"), EAVCockpitControl::Shield, FVector(0.60, 0.20, 1.10));
	MakeControl(TEXT("CtlLights"), EAVCockpitControl::LandingLight, FVector(0.60, 0.40, 1.10));
	for (UAVCockpitControlComponent* C : CockpitControls)
	{
		C->SetStaticMesh(CubeF.Object);
		C->SetHiddenInGame(true); // the aiming target; the knob in the console's slot is what is seen
		C->AddKnob(*this, CubeF.Object, FVector(0.026, 0.020, 0.018));
	}

	BellyLight = CreateDefaultSubobject<USpotLightComponent>(TEXT("BellyLight"));
	BellyLight->SetupAttachment(HullMesh);
	BellyLight->SetRelativeLocation(FVector(0.0f, 0.0f, -1.75f) * SaucerUUPerMetre);
	BellyLight->SetRelativeRotation(FRotator(-90.0f, 0.0f, 0.0f));
	BellyLight->SetIntensity(120000.0f);
	BellyLight->SetAttenuationRadius(250.0f * SaucerUUPerMetre);
	BellyLight->SetOuterConeAngle(45.0f);
	BellyLight->SetInnerConeAngle(25.0f);
	BellyLight->SetVisibility(false);

	CabinLight = CreateDefaultSubobject<UPointLightComponent>(TEXT("CabinLight"));
	CabinLight->SetupAttachment(HullMesh);
	CabinLight->SetRelativeLocation(FVector(0.35f, 0.0f, 1.85f) * SaucerUUPerMetre);
	CabinLight->SetIntensityUnits(ELightUnits::Candelas);
	CabinLight->SetIntensity(0.15f);
	CabinLight->SetAttenuationRadius(0.7f * SaucerUUPerMetre);
	CabinLight->SetLightColor(FLinearColor(0.7f, 0.85f, 1.0f));
	CabinLight->SetCastShadows(false);
	CabinLight->SetVisibility(false);

	// Navigation lights on the rim: green starboard, red port, white tail.
	struct FNav { const TCHAR* Name; float AngleDeg; FLinearColor Colour; };
	const FNav Navs[] = {
		{TEXT("NavStarboard"), 90.0f, FLinearColor(0.1f, 1.0f, 0.25f)},
		{TEXT("NavPort"), -90.0f, FLinearColor(1.0f, 0.08f, 0.05f)},
		{TEXT("NavTail"), 180.0f, FLinearColor(1.0f, 1.0f, 1.0f)},
	};
	for (const FNav& N : Navs)
	{
		UPointLightComponent* L = CreateDefaultSubobject<UPointLightComponent>(N.Name);
		L->SetupAttachment(HullMesh);
		const float A = FMath::DegreesToRadians(N.AngleDeg);
		L->SetRelativeLocation(FVector(FMath::Cos(A) * 7.1f, FMath::Sin(A) * 7.1f, 0.0f) * SaucerUUPerMetre);
		L->SetIntensityUnits(ELightUnits::Candelas);
		// Only the spill on the surroundings (the lenses glow by themselves). The game's sun is 10 lux, not
		// 100,000: at 40 cd these lit the ground and a bush neon red and green in full daylight.
		L->SetIntensity(0.8f);
		L->SetAttenuationRadius(12.0f * SaucerUUPerMetre);
		L->SetLightColor(N.Colour);
		L->SetCastShadows(false);
		NavLights.Add(L);
	}

	// Wormhole mouth (torus) and throat (lens), axis along the nose; built in BuildGeometry, shown by
	// UpdateWormhole. Nothing collides with them.
	auto MakeFx = [this](const TCHAR* Name)
	{
		UProceduralMeshComponent* M = CreateDefaultSubobject<UProceduralMeshComponent>(Name);
		M->SetupAttachment(HullMesh);
		M->SetRelativeRotation(FRotator(-90.0f, 0.0f, 0.0f)); // component Z -> saucer X
		M->SetCollisionEnabled(ECollisionEnabled::NoCollision);
		M->SetCanEverAffectNavigation(false);
		M->SetCastShadow(false);
		M->bVisibleInRayTracing = false; // seen rarely, so its BLAS is evicted, which the procedural proxy cannot undo
		M->SetVisibility(false);
		return M;
	};
	WormholeMouth = MakeFx(TEXT("WormholeMouth"));
	WormholeThroat = MakeFx(TEXT("WormholeThroat"));
	WormholeTunnel = MakeFx(TEXT("WormholeTunnel"));
	WormholeTunnel->SetRelativeLocation(FVector(0.0f, 0.0f, 0.4f * SaucerUUPerMetre));
	WormholeTunnel->SetTranslucentSortPriority(-10); // behind the dome glass and the mouth
	WormholeTunnel->bNeverDistanceCull = true;
	WormholeLight = CreateDefaultSubobject<UPointLightComponent>(TEXT("WormholeLight"));
	WormholeLight->SetupAttachment(HullMesh);
	WormholeLight->SetIntensityUnits(ELightUnits::Candelas);
	WormholeLight->SetIntensity(0.0f);
	WormholeLight->SetAttenuationRadius(120.0f * SaucerUUPerMetre);
	WormholeLight->SetLightColor(FLinearColor(0.45f, 0.75f, 1.0f));
	WormholeLight->SetCastShadows(false);
	WormholeLight->SetVisibility(false);
}

UTextRenderComponent* AAVSaucer::MakeText(FName Name, const FVector& LocM, const FRotator& Rot, float SizeCm)
{
	UTextRenderComponent* T = CreateDefaultSubobject<UTextRenderComponent>(Name);
	T->SetupAttachment(HullMesh);
	T->SetRelativeLocation(LocM * SaucerUUPerMetre);
	T->SetRelativeRotation(Rot);
	T->SetWorldSize(SizeCm);
	T->SetHorizontalAlignment(EHTA_Left);
	T->SetVerticalAlignment(EVRTA_TextTop);
	T->SetTextRenderColor(FColor(140, 225, 255));
	T->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	T->SetCastShadow(false);
	return T;
}

UAVCockpitControlComponent* AAVSaucer::MakeControl(FName Name, EAVCockpitControl Control, const FVector& LocM)
{
	UAVCockpitControlComponent* C = CreateDefaultSubobject<UAVCockpitControlComponent>(Name);
	C->SetupAttachment(HullMesh);
	C->SetMobility(EComponentMobility::Movable);
	C->SetRelativeLocation(LocM * SaucerUUPerMetre);
	C->SetRelativeScale3D(FVector(0.03, 0.06, 0.04));
	C->Control = Control;
	CockpitControls.Add(C);
	return C;
}

void AAVSaucer::BuildGeometry()
{
	namespace HM = AV::Saucer::HullMesh;
	// Unreal's front faces wind the other way round from the pure mesh's right-handed convention
	// ((b - a) x (c - a) outward): verified on Kanpeki, where that build showed the hull inside-out.
	const bool bRightHanded = CVarSaucerFlipWinding.GetValueOnGameThread() != 0;
	BuiltWindingSign = bRightHanded ? -1 : 1;

	// Hull: seven sections of revolution.
	HullMesh->ClearAllMeshSections();
	const std::vector<HM::Section> Hull = HM::BuildHull(FMath::Clamp(HullSegments, 32, 512), bRightHanded);
	for (const HM::Section& S : Hull)
	{
		SaucerUploadSection(HullMesh, S.Id, S);
	}
	// Convex collision: the lens outline (the dome is part of it; the pilot is ignored by traces).
	HullMesh->ClearCollisionConvexMeshes();
	TArray<FVector> Convex;
	for (const AV::DVec3& P : HM::CollisionPoints())
	{
		Convex.Add(SaucerUU(P));
	}
	HullMesh->AddCollisionConvexMesh(Convex);

	// What really stops a walker or another craft: rim, shoulder and belly, dome.
	const HM::Dimensions Dims{};
	auto Disc = [](UAVSolidComponent* Solid, double Radius, double Lo, double Hi, int32 Boxes)
	{
		Solid->AddPrism(2, Radius * SaucerUUPerMetre, Lo * SaucerUUPerMetre, Hi * SaucerUUPerMetre, Boxes);
	};
	HullSolid->Reset();
	Disc(HullSolid, Dims.RimRadius - 0.15, -0.3, 0.18, 8);
	Disc(HullSolid, 4.5, -1.0, 0.85, 4);
	Disc(HullSolid, 2.3, Dims.LowerZ, 2.1, 4);
	HullSolid->Finish();
	// The skirt lies outside the rim, whose underside is above eye height, and reaches 1 m below the resting ground,
	// for pads that slope away.
	Skirt->Reset();
	Disc(Skirt, Dims.RimRadius + AV::Parking::KeepOut, -AV::Saucer::RestingHeight(AV::Saucer::MakeGasGiantSaucerSpec(), 9.81) - 1.0, 0.0, 8);
	Skirt->Finish();

	BuildDetail(bRightHanded);

	// Wormhole: full size; UpdateWormhole scales it open and shut.
	const double Mouth = FMath::Max(2.0, static_cast<double>(WormholeRadius));
	WormholeMouth->ClearAllMeshSections();
	SaucerUploadSection(WormholeMouth, 0, HM::Torus("Mouth", 8, Mouth, 0.06 * Mouth, 192, 24, bRightHanded));
	WormholeThroat->ClearAllMeshSections();
	SaucerUploadSection(WormholeThroat, 0, HM::Lens("Throat", 9, 0.96 * Mouth, 0.25, 192, bRightHanded));
	WormholeTunnel->ClearAllMeshSections();
	SaucerUploadSection(WormholeTunnel, 0, HM::Tunnel("Tunnel", 10, FMath::Max(12.0, static_cast<double>(WormholeTunnelRadius)),
		FMath::Max(100.0, static_cast<double>(WormholeTunnelHalfLength)), 96, 48, bRightHanded));
}

/** The saucer's detail. It depends only on the winding and the leg contacts, so saucers share one build. */
struct FAVSaucerDetailCache
{
	AV::Saucer::DetailMesh::SaucerDetailSet Meshes;
	AV::DVec3 Attach;
	double Length = 0.0;
	int32 Sign = 0;

	/** The leg (all alike) that Spec stands on. */
	static void GearOf(const AV::Saucer::SaucerSpec& Spec, AV::DVec3& OutAttach, double& OutLength)
	{
		for (int32 I = 0; I < Spec.NumContacts; ++I)
		{
			if (Spec.Contacts[I].Kind == AV::Flight::ContactKind::Gear)
			{
				OutAttach = Spec.Contacts[I].Attach;
				OutLength = Spec.Contacts[I].Length;
				return;
			}
		}
	}

	static FAVSaucerDetailCache Build(const AV::Saucer::SaucerSpec& Spec, bool bRightHanded)
	{
		FAVSaucerDetailCache C;
		C.Meshes = AV::Saucer::DetailMesh::BuildSaucerDetails(Spec, bRightHanded);
		C.Sign = bRightHanded ? -1 : 1;
		GearOf(Spec, C.Attach, C.Length);
		return C;
	}
};

static TFuture<FAVSaucerDetailCache> GSaucerDetailJob; // game thread only

void AAVSaucer::PrewarmGeometry()
{
	check(IsInGameThread());
	static bool bStarted = false; // once per process: the result is kept
	if (!bStarted)
	{
		bStarted = true;
		GSaucerDetailJob = Async(EAsyncExecution::ThreadPool, []() { return FAVSaucerDetailCache::Build(AV::Saucer::MakeGasGiantSaucerSpec(), false); });
	}
}

void AAVSaucer::BuildDetail(bool bRightHanded)
{
	namespace HU = AVHardSurfaceUpload;
	static FAVSaucerDetailCache Cache;
	check(IsInGameThread());
	const double T0 = FPlatformTime::Seconds();
	if (GSaucerDetailJob.IsValid())
	{
		Cache = GSaucerDetailJob.Consume(); // waits if the worker is still at it: never longer than building here
	}
	const AV::Saucer::SaucerSpec Spec = SaucerMovement ? SaucerMovement->GetPureSpec() : AV::Saucer::MakeGasGiantSaucerSpec();
	AV::DVec3 Attach;
	double Length = 0.0;
	FAVSaucerDetailCache::GearOf(Spec, Attach, Length);
	if (Cache.Sign != (bRightHanded ? -1 : 1) || Cache.Length != Length || (Cache.Attach - Attach).Length() > 1e-6)
	{
		Cache = FAVSaucerDetailCache::Build(Spec, bRightHanded);
	}
	const double T1 = FPlatformTime::Seconds();

	UMaterialInterface* Plain = LoadObject<UMaterialInterface>(nullptr, TEXT("/Engine/BasicShapes/BasicShapeMaterial.BasicShapeMaterial"));
	UMaterialInterface* Base = SaucerLoadOr(DetailMaterial, nullptr);
	DetailMID = Base ? UMaterialInstanceDynamic::Create(Base, this) : nullptr;
	if (DetailMID)
	{
		DetailMID->SetScalarParameterValue(TEXT("Wear"), 0.4f);
		DetailMID->SetScalarParameterValue(TEXT("Dirt"), 0.25f);
	}
	else
	{
		UE_LOG(LogAVFlight, Warning, TEXT("%s: vehicle material missing (run Tools/Editor/av_setup_vehicles.py); using plain tinted parts."), *GetName());
	}
	auto Put = [&](UProceduralMeshComponent* C, const AV::HardSurface::Section& S)
	{
		const HU::FSectionRange R = HU::AddPart(C, S, DetailMID, Plain);
		return FIntPoint(R.First, R.Count);
	};
	for (UProceduralMeshComponent* C : {DetailMesh.Get(), Interior.Get(), BayMesh.Get()})
	{
		C->ClearAllMeshSections();
	}
	Put(DetailMesh, Cache.Meshes.Exterior);
	Put(Interior, Cache.Meshes.Cabin);
	BayOpenSections = Put(BayMesh, Cache.Meshes.BaysOpen);
	BayClosedSections = Put(BayMesh, Cache.Meshes.BaysClosed);
	for (UProceduralMeshComponent* L : Legs)
	{
		L->ClearAllMeshSections();
		Put(L, Cache.Meshes.Leg);
	}
	UE_LOG(LogAVFlight, Log, TEXT("%s: detail geometry %.1f ms, upload %.1f ms."), *GetName(), (T1 - T0) * 1000.0, (FPlatformTime::Seconds() - T1) * 1000.0);
}

void AAVSaucer::UpdateDetail(float SkinHeat, float Frost, float Damage, bool bNavOn)
{
	Interior->SetCastShadow(Occupant.IsValid()); // from outside the hull's shadow is enough
	const bool bOpen = SaucerMovement->GetState().LegExtension > 0.03;
	AVHardSurfaceUpload::FSectionRange{BayOpenSections.X, BayOpenSections.Y}.SetVisible(BayMesh, bOpen);
	AVHardSurfaceUpload::FSectionRange{BayClosedSections.X, BayClosedSections.Y}.SetVisible(BayMesh, !bOpen);
	if (!DetailMID)
	{
		return;
	}
	FVector Up = -SaucerMovement->GetEnvironment().Gravity.GetSafeNormal();
	if (Up.IsNearlyZero())
	{
		Up = GetActorUpVector();
	}
	DetailMID->SetVectorParameterValue(TEXT("LocalUp"), FLinearColor(Up.X, Up.Y, Up.Z, 0.0f));
	DetailMID->SetScalarParameterValue(TEXT("SkinHeat"), SkinHeat);
	DetailMID->SetScalarParameterValue(TEXT("Frost"), 0.75f * Frost);
	DetailMID->SetScalarParameterValue(TEXT("Soot"), Soot01);
	DetailMID->SetScalarParameterValue(TEXT("Wetness"), Wetness01);
	DetailMID->SetScalarParameterValue(TEXT("Damage"), 0.6f * Damage);
	DetailMID->SetScalarParameterValue(TEXT("NavLight"), bNavOn ? 1.0f : 0.0f);
	DetailMID->SetScalarParameterValue(TEXT("LandingLight"), BellyLight->IsVisible() ? 1.0f : 0.0f);
}

void AAVSaucer::RebuildHull()
{
	BuildGeometry();
	ApplyMaterials();
}

void AAVSaucer::OnConstruction(const FTransform& Transform)
{
	Super::OnConstruction(Transform);
	BuildGeometry();
}

void AAVSaucer::ApplyMaterials()
{
	UMaterialInterface* Basic = LoadObject<UMaterialInterface>(nullptr, TEXT("/Engine/BasicShapes/BasicShapeMaterial.BasicShapeMaterial"));
	UMaterialInterface* HullBase = SaucerLoadOr(HullMaterial, Basic);
	UMaterialInterface* GlassBase = SaucerLoadOr(GlassMaterial, Basic);
	UMaterialInterface* GlowBase = SaucerLoadOr(GlowMaterial, Basic);
	HullMIDs.Reset();
	if (!HullBase)
	{
		return;
	}
	// One instance per section so the fallback material can tint each; the authored material
	// reads the section id from vertex colour B instead.
	namespace HM = AV::Saucer::HullMesh;
	const FLinearColor Tints[HM::Count] = {
		FLinearColor(0.62f, 0.64f, 0.66f),   // upper hull: titanium
		FLinearColor(0.85f, 0.86f, 0.88f),   // rim band: polished
		FLinearColor(0.07f, 0.07f, 0.075f),  // lower hull: ceramic heat tiles
		FLinearColor(0.02f, 0.05f, 0.08f),   // drive ring: emitter groove
		FLinearColor(0.1f, 0.1f, 0.11f),     // belly
		FLinearColor(0.02f, 0.04f, 0.06f),   // dome glass (opaque fallback; invisible from inside)
		FLinearColor(0.16f, 0.16f, 0.17f),   // cabin floor
	};
	for (int32 I = 0; I < HM::Count; ++I)
	{
		UMaterialInterface* Base = I == HM::Canopy ? GlassBase : (I == HM::DriveRing ? GlowBase : HullBase);
		UMaterialInstanceDynamic* MID = HullMesh->CreateDynamicMaterialInstance(I, Base);
		if (MID)
		{
			MID->SetVectorParameterValue(TEXT("Color"), Tints[I]);
			MID->SetScalarParameterValue(TEXT("SectionId"), static_cast<float>(I));
		}
		HullMIDs.Add(MID);
	}
	// Wormhole: the authored materials when av_setup_saucer.py has built them, else the glow ring.
	UMaterialInterface* RingBase = SaucerLoadOr(WormholeRingMaterial, nullptr);
	UMaterialInterface* ThroatBase = SaucerLoadOr(WormholeThroatMaterial, nullptr);
	UMaterialInterface* TunnelBase = SaucerLoadOr(WormholeTunnelMaterial, nullptr);
	UMaterialInterface* PostBase = SaucerLoadOr(WormholePostMaterial, nullptr);
	bWormholeMaterials = RingBase && ThroatBase;
	if (!bWormholeMaterials)
	{
		UE_LOG(LogAVFlight, Log, TEXT("%s: wormhole materials missing (run Tools/Editor/av_setup_saucer.py); using the glow fallback."), *GetName());
	}
	MouthMID = WormholeMouth->CreateDynamicMaterialInstance(0, bWormholeMaterials ? RingBase : (GlowBase ? GlowBase : Basic));
	ThroatMID = WormholeThroat->CreateDynamicMaterialInstance(0, bWormholeMaterials ? ThroatBase : (GlowBase ? GlowBase : Basic));
	TunnelMID = TunnelBase ? WormholeTunnel->CreateDynamicMaterialInstance(0, TunnelBase) : nullptr;
	if (PostBase && !PostMID)
	{
		PostMID = UMaterialInstanceDynamic::Create(PostBase, this);
		for (UCameraComponent* Cam : {PilotCamera.Get(), ChaseCamera.Get()})
		{
			Cam->PostProcessSettings.AddBlendable(PostMID.Get(), 0.0f); // weight follows the effect; 0 = off
		}
	}
	for (UAVCockpitControlComponent* C : CockpitControls)
	{
		C->DressKnob();
	}
}

// --- Lifecycle -----------------------------------------------------------------------------------

void AAVSaucer::PostInitializeComponents()
{
	Super::PostInitializeComponents();
	const UWorld* World = GetWorld();
	if (World && World->IsGameWorld())
	{
		BuildDefaultInput();
	}
}

void AAVSaucer::BeginPlay()
{
	Super::BeginPlay();
	if (HullMesh->GetNumSections() == 0)
	{
		BuildGeometry();
	}
	ApplyMaterials();
	PilotCamera->SetActive(true);
	ChaseCamera->SetActive(false);
	SteppedHandle = SaucerMovement->OnStepped.AddUObject(this, &AAVSaucer::OnSaucerStepped);
	if (UAVDebugSubsystem* Debug = GetWorld()->GetSubsystem<UAVDebugSubsystem>())
	{
		OverlayHandle = Debug->OnCollectOverlayLines.AddUObject(this, &AAVSaucer::CollectOverlay);
	}
	UpdateCockpitState();
	UpdateInstruments();
}

void AAVSaucer::EndPlay(const EEndPlayReason::Type Reason)
{
	UnregisterServices();
	SaucerMovement->OnStepped.Remove(SteppedHandle);
	if (UAVDebugSubsystem* Debug = GetWorld() ? GetWorld()->GetSubsystem<UAVDebugSubsystem>() : nullptr)
	{
		Debug->OnCollectOverlayLines.Remove(OverlayHandle);
	}
	Super::EndPlay(Reason);
}

// --- Input ---------------------------------------------------------------------------------------

void AAVSaucer::BuildDefaultInput()
{
	auto MakeAction = [this](TObjectPtr<UInputAction>& Slot, const TCHAR* Name, EInputActionValueType Type)
	{
		if (!Slot)
		{
			Slot = NewObject<UInputAction>(this, Name);
			Slot->ValueType = Type;
		}
	};
	MakeAction(ForwardAction, TEXT("IA_SaucerForward"), EInputActionValueType::Axis1D);
	MakeAction(StrafeAction, TEXT("IA_SaucerStrafe"), EInputActionValueType::Axis1D);
	MakeAction(YawAction, TEXT("IA_SaucerYaw"), EInputActionValueType::Axis1D);
	MakeAction(CollectiveAction, TEXT("IA_SaucerCollective"), EInputActionValueType::Axis1D);
	MakeAction(LookAction, TEXT("IA_SaucerLook"), EInputActionValueType::Axis2D);
	MakeAction(AssistAction, TEXT("IA_SaucerAssist"), EInputActionValueType::Boolean);
	MakeAction(LegsAction, TEXT("IA_SaucerLegs"), EInputActionValueType::Boolean);
	MakeAction(ShieldAction, TEXT("IA_SaucerShield"), EInputActionValueType::Boolean);
	MakeAction(DriveAction, TEXT("IA_SaucerDrive"), EInputActionValueType::Boolean);
	MakeAction(LightAction, TEXT("IA_SaucerLight"), EInputActionValueType::Boolean);
	MakeAction(CameraAction, TEXT("IA_SaucerCamera"), EInputActionValueType::Boolean);
	MakeAction(RecenterAction, TEXT("IA_SaucerRecenter"), EInputActionValueType::Boolean);
	MakeAction(ExitAction, TEXT("IA_SaucerExit"), EInputActionValueType::Boolean);
	MakeAction(ClickAction, TEXT("IA_SaucerClick"), EInputActionValueType::Boolean);
	MakeAction(CruiseAction, TEXT("IA_SaucerCruise"), EInputActionValueType::Boolean);
	MakeAction(NavTargetAction, TEXT("IA_SaucerNavTarget"), EInputActionValueType::Boolean);
	MakeAction(AutopilotAction, TEXT("IA_SaucerAutopilot"), EInputActionValueType::Boolean);
	MakeAction(WarpUpAction, TEXT("IA_SaucerWarpUp"), EInputActionValueType::Boolean);
	MakeAction(WarpDownAction, TEXT("IA_SaucerWarpDown"), EInputActionValueType::Boolean);
	MakeAction(HoldAction, TEXT("IA_SaucerHold"), EInputActionValueType::Boolean);
	MakeAction(JumpAction, TEXT("IA_SaucerJump"), EInputActionValueType::Boolean);
	MakeAction(ProtectionAction, TEXT("IA_SaucerProtection"), EInputActionValueType::Boolean);

	if (SaucerMappingContext)
	{
		return;
	}
	UInputMappingContext* IMC = NewObject<UInputMappingContext>(this, TEXT("IMC_SaucerDefault"));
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
	Map(ForwardAction, EKeys::W);
	Map(ForwardAction, EKeys::S, true);
	Map(ForwardAction, EKeys::Gamepad_LeftY);
	Map(StrafeAction, EKeys::D);
	Map(StrafeAction, EKeys::A, true);
	Map(StrafeAction, EKeys::Gamepad_LeftX);
	Map(YawAction, EKeys::E);
	Map(YawAction, EKeys::Q, true);
	Map(YawAction, EKeys::Gamepad_RightShoulder);
	Map(YawAction, EKeys::Gamepad_LeftShoulder, true);
	Map(CollectiveAction, EKeys::LeftShift);
	Map(CollectiveAction, EKeys::SpaceBar);
	Map(CollectiveAction, EKeys::LeftControl, true);
	Map(CollectiveAction, EKeys::Gamepad_RightTriggerAxis);
	Map(CollectiveAction, EKeys::Gamepad_LeftTriggerAxis, true);
	Map(LookAction, EKeys::Mouse2D);
	Map(LookAction, EKeys::Gamepad_Right2D);
	Map(AssistAction, EKeys::X);
	Map(LegsAction, EKeys::G);
	Map(LegsAction, EKeys::Gamepad_FaceButton_Bottom);
	Map(ShieldAction, EKeys::H);
	Map(ShieldAction, EKeys::Gamepad_FaceButton_Left);
	Map(DriveAction, EKeys::I);
	Map(LightAction, EKeys::L);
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
	Map(HoldAction, EKeys::Z);
	Map(HoldAction, EKeys::Gamepad_DPad_Down);
	Map(JumpAction, EKeys::B);
	Map(ProtectionAction, EKeys::P);
	SaucerMappingContext = IMC;
}

void AAVSaucer::SetupPlayerInputComponent(UInputComponent* PlayerInputComponent)
{
	Super::SetupPlayerInputComponent(PlayerInputComponent);
	UEnhancedInputComponent* Input = Cast<UEnhancedInputComponent>(PlayerInputComponent);
	if (!Input)
	{
		UE_LOG(LogAVFlight, Warning, TEXT("%s: no EnhancedInputComponent; saucer input is unavailable."), *GetName());
		return;
	}
	auto Axis = [this, Input](UInputAction* Action, void (AAVSaucer::*Fn)(const FInputActionValue&))
	{
		if (Action)
		{
			Input->BindAction(Action, ETriggerEvent::Triggered, this, Fn);
			Input->BindAction(Action, ETriggerEvent::Completed, this, Fn);
		}
	};
	auto Press = [this, Input](UInputAction* Action, void (AAVSaucer::*Fn)(const FInputActionValue&))
	{
		if (Action)
		{
			Input->BindAction(Action, ETriggerEvent::Started, this, Fn);
		}
	};
	Axis(ForwardAction, &AAVSaucer::OnForward);
	Axis(StrafeAction, &AAVSaucer::OnStrafe);
	Axis(YawAction, &AAVSaucer::OnYaw);
	Axis(CollectiveAction, &AAVSaucer::OnCollective);
	if (LookAction)
	{
		Input->BindAction(LookAction, ETriggerEvent::Triggered, this, &AAVSaucer::OnLook);
	}
	Press(AssistAction, &AAVSaucer::OnAssist);
	if (AssistAction)
	{
		Input->BindAction(AssistAction, ETriggerEvent::Triggered, this, &AAVSaucer::OnAssistHeld);
		Input->BindAction(AssistAction, ETriggerEvent::Completed, this, &AAVSaucer::OnAssistReleased);
	}
	Press(LegsAction, &AAVSaucer::OnLegs);
	Press(ShieldAction, &AAVSaucer::OnShield);
	Press(DriveAction, &AAVSaucer::OnDrive);
	Press(LightAction, &AAVSaucer::OnLight);
	Press(CameraAction, &AAVSaucer::OnCamera);
	Press(RecenterAction, &AAVSaucer::OnRecenter);
	Press(ClickAction, &AAVSaucer::OnClick);
	Press(CruiseAction, &AAVSaucer::OnCruise);
	Press(NavTargetAction, &AAVSaucer::OnNavTarget);
	Press(AutopilotAction, &AAVSaucer::OnAutopilot);
	Press(WarpUpAction, &AAVSaucer::OnWarpUp);
	Press(WarpDownAction, &AAVSaucer::OnWarpDown);
	Press(HoldAction, &AAVSaucer::OnHold);
	Press(JumpAction, &AAVSaucer::OnJump);
	Press(ProtectionAction, &AAVSaucer::OnProtection);
	if (ExitAction)
	{
		Input->BindAction(ExitAction, ETriggerEvent::Started, this, &AAVSaucer::OnExitStarted);
		Input->BindAction(ExitAction, ETriggerEvent::Completed, this, &AAVSaucer::OnExitCompleted);
		Input->BindAction(ExitAction, ETriggerEvent::Canceled, this, &AAVSaucer::OnExitCompleted);
	}
}

void AAVSaucer::PawnClientRestart()
{
	Super::PawnClientRestart();
	const APlayerController* PC = Cast<APlayerController>(Controller);
	if (PC && SaucerMappingContext)
	{
		if (UEnhancedInputLocalPlayerSubsystem* Input = ULocalPlayer::GetSubsystem<UEnhancedInputLocalPlayerSubsystem>(PC->GetLocalPlayer()))
		{
			Input->AddMappingContext(SaucerMappingContext, 10);
		}
	}
}

void AAVSaucer::OnForward(const FInputActionValue& V) { ForwardInput = FMath::Clamp(V.Get<float>(), -1.0f, 1.0f); }
void AAVSaucer::OnStrafe(const FInputActionValue& V) { StrafeInput = FMath::Clamp(V.Get<float>(), -1.0f, 1.0f); }
void AAVSaucer::OnYaw(const FInputActionValue& V) { YawInput = FMath::Clamp(V.Get<float>(), -1.0f, 1.0f); }
void AAVSaucer::OnCollective(const FInputActionValue& V) { CollectiveInput = FMath::Clamp(V.Get<float>(), -1.0f, 1.0f); }

void AAVSaucer::OnLook(const FInputActionValue& V)
{
	const FVector2D L = V.Get<FVector2D>();
	HeadYaw = FMath::Clamp(HeadYaw + static_cast<float>(L.X) * LookSensitivity, -170.0f, 170.0f);
	HeadPitch = FMath::Clamp(HeadPitch + static_cast<float>(L.Y) * LookSensitivity, -75.0f, 85.0f);
}

void AAVSaucer::OnCamera(const FInputActionValue& V)
{
	bChaseCamera = !bChaseCamera;
	PilotCamera->SetActive(!bChaseCamera);
	ChaseCamera->SetActive(bChaseCamera);
	HeadYaw = 0.0f;
	HeadPitch = RestHeadPitch;
}

void AAVSaucer::OnRecenter(const FInputActionValue& V)
{
	HeadYaw = 0.0f;
	HeadPitch = RestHeadPitch;
}

void AAVSaucer::OnExitStarted(const FInputActionValue& V)
{
	bExitHeld = true;
	ExitHeldSeconds = 0.0f;
}

void AAVSaucer::OnExitCompleted(const FInputActionValue& V)
{
	if (bExitHeld && Occupant.IsValid())
	{
		ExitHint.Show(this);
	}
	bExitHeld = false;
	ExitHeldSeconds = 0.0f;
}

void AAVSaucer::OnClick(const FInputActionValue& V)
{
	if (UAVCockpitControlComponent* C = FocusedControl.Get())
	{
		IAVInteractable::Execute_Interact(C, this, EAVInteractionPhase::Pressed);
	}
}

// --- Orbital travel ------------------------------------------------------------------------------

IAVOrbitalNavigation* AAVSaucer::GetNavigation() const
{
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	return Registry ? Registry->Get<IAVOrbitalNavigation>() : nullptr;
}

void AAVSaucer::OnCruise(const FInputActionValue& V)
{
	if (IAVOrbitalNavigation* Nav = GetNavigation()) { Nav->ToggleCruise(); }
}

void AAVSaucer::OnNavTarget(const FInputActionValue& V)
{
	IAVOrbitalNavigation* Nav = GetNavigation();
	if (!Nav)
	{
		Flash(TEXT("NAV: NO NAVIGATION"));
		return;
	}
	// Skip the body the saucer is already at: a wormhole to it would only hop 0.6 radii up.
	// The cycle is HomePlanet, Moon, DuneWorld, CloudGiant, none: bounded, so this always ends.
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const FName Here = Frames ? Frames->GetActiveFrameId() : NAME_None;
	FName Target = Nav->CycleNavTarget();
	for (int32 Guard = 0; Guard < 16 && !Target.IsNone() && Target == Here; ++Guard)
	{
		Target = Nav->CycleNavTarget();
	}
	Flash(Target.IsNone() ? FString(TEXT("NAV TARGET NONE (N cycles)"))
		: FString::Printf(TEXT("NAV TARGET %s - B OPENS A WORMHOLE"), *Target.ToString().ToUpper()), 3.0f);
}

void AAVSaucer::OnAutopilot(const FInputActionValue& V)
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

void AAVSaucer::OnWarpUp(const FInputActionValue& V)
{
	if (IAVOrbitalNavigation* Nav = GetNavigation()) { Nav->StepWarp(1); }
}

void AAVSaucer::OnWarpDown(const FInputActionValue& V)
{
	if (IAVOrbitalNavigation* Nav = GetNavigation()) { Nav->StepWarp(-1); }
}

bool AAVSaucer::GetOrbitalKinematics(FAVVehicleKinematics& Out) const
{
	if (!SaucerMovement)
	{
		return false;
	}
	const AV::Saucer::SaucerState& St = SaucerMovement->GetState();
	Out.Position = St.Position;
	Out.Velocity = St.Velocity;
	Out.Orientation = St.Orientation;
	Out.AngularVelocity = St.AngularVelocity;
	return true;
}

void AAVSaucer::SetOrbitalKinematics(const FAVVehicleKinematics& In)
{
	if (SaucerMovement)
	{
		SaucerMovement->SetSimKinematics(In.Position, In.Velocity, In.Orientation, In.AngularVelocity);
	}
}

void AAVSaucer::SetExternalControl(EAVExternalControl Mode)
{
	if (SaucerMovement)
	{
		SaucerMovement->SetExternalControl(Mode);
	}
}

EAVExternalControl AAVSaucer::GetExternalControl() const
{
	return SaucerMovement ? SaucerMovement->GetExternalControl() : EAVExternalControl::None;
}

FAVVehicleStatus AAVSaucer::GetVehicleStatus() const
{
	FAVVehicleStatus Out;
	if (!SaucerMovement)
	{
		return Out;
	}
	const AV::Saucer::SaucerState& St = SaucerMovement->GetState();
	const AV::Saucer::SaucerSpec& S = SaucerMovement->GetPureSpec();
	Out.bPiloted = Occupant.IsValid();
	Out.bGrounded = St.LegsOnGround > 0 || St.bHullContact || St.Phase == AV::Saucer::SaucerPhase::Parked;
	Out.bCrashed = St.Phase == AV::Saucer::SaucerPhase::Destroyed;
	// The field drive works anywhere, so in vacuum it is also the orbital engine (cruise throttle =
	// collective/throttle). It only counts as thrusting when it does more than hold the saucer.
	// The inertial field (Vector) always works against something while engaged: never coasting.
	Out.bThrusting = St.LateralSpool.Length() > 2000.0 || (St.Air.Density < 1e-6 && FMath::Abs(St.LiftSpool) > 0.05)
		|| St.FieldAccel.Length() > 0.05;
	Out.Throttle01 = FMath::Clamp(static_cast<double>(Throttle), 0.0, 1.0);
	Out.MaxVacuumAccel = S.Drive.MaxLift / S.EmptyMass;
	Out.NoseRadius = S.Hull.NoseRadius;
	return Out;
}

// --- Possession and services ---------------------------------------------------------------------

void AAVSaucer::PossessedBy(AController* NewController)
{
	Super::PossessedBy(NewController);
	if (!NewController || !NewController->IsPlayerController())
	{
		return;
	}
	FrameAnchor->bIsFocus = true;
	SaucerMovement->SetPiloted(true);
	CabinLight->SetVisibility(true);
	RegisterServices();
	HeadYaw = 0.0f;
	HeadPitch = RestHeadPitch;
	ForwardInput = StrafeInput = YawInput = CollectiveInput = 0.0f;
	if (!IsWrecked())
	{
		SaucerMovement->GetControls().bDriveOn = true;
	}
}

void AAVSaucer::UnPossessed()
{
	if (const APlayerController* PC = Cast<APlayerController>(Controller))
	{
		if (UEnhancedInputLocalPlayerSubsystem* Input = ULocalPlayer::GetSubsystem<UEnhancedInputLocalPlayerSubsystem>(PC->GetLocalPlayer()))
		{
			if (SaucerMappingContext)
			{
				Input->RemoveMappingContext(SaucerMappingContext);
			}
		}
	}
	UnregisterServices();
	FrameAnchor->bIsFocus = false;
	SaucerMovement->SetPiloted(false);
	CabinLight->SetVisibility(false);
	ForwardInput = StrafeInput = YawInput = CollectiveInput = 0.0f;
	bExitHeld = false;
	FocusedControl.Reset();
	Super::UnPossessed();
}

void AAVSaucer::RegisterServices()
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

void AAVSaucer::UnregisterServices()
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

FAVStreamingFocusInfo AAVSaucer::GetStreamingFocus() const
{
	FAVStreamingFocusInfo Focus;
	Focus.EnginePosition = GetActorLocation();
	Focus.Velocity = SaucerMovement->Velocity;
	Focus.LookAheadSeconds = 3.0f;
	Focus.Priority = 1.5f;
	Focus.bNeedsCollision = true;
	return Focus;
}

FAVListenerContext AAVSaucer::GetListenerContext() const
{
	FAVListenerContext Context;
	Context.Space = bChaseCamera ? EAVAcousticSpace::OpenAir : EAVAcousticSpace::Cockpit;
	Context.CabinSeal01 = bChaseCamera ? 0.0f : CockpitState.CabinSeal01;
	Context.ExternalAirDensity = static_cast<float>(SaucerMovement->GetEnvironment().AirDensity);
	Context.Velocity = SaucerMovement->Velocity;
	Context.bRadioBlackout = CockpitState.Heating01 > 0.8f;
	return Context;
}

// --- Boarding and leaving ------------------------------------------------------------------------

bool AAVSaucer::IsWrecked() const
{
	return SaucerMovement->GetState().Phase == AV::Saucer::SaucerPhase::Destroyed;
}

bool AAVSaucer::CanInteract_Implementation(AActor* Interactor) const
{
	const IAVSeatOccupant* Occ = Cast<IAVSeatOccupant>(Interactor);
	if (Occupant.IsValid() || !Occ || Interactor == this || FrameAnchor->IsAway())
	{
		return false;
	}
	FAVSeatRequest Request;
	Request.AttachTo = Seat;
	Request.PossessPawn = const_cast<AAVSaucer*>(this);
	return Occ->CanEnterSeat(Request);
}

FText AAVSaucer::GetInteractionPrompt_Implementation(AActor* Interactor) const
{
	return IsWrecked() ? LOCTEXT("SaucerWreck", "Climb into the wreck") : LOCTEXT("SaucerBoard", "Board saucer");
}

void AAVSaucer::Interact_Implementation(AActor* Interactor, EAVInteractionPhase Phase)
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
	Request.BlendSeconds = 0.8f;
	Request.AcousticSpace = EAVAcousticSpace::Cockpit;
	Request.CabinSeal01 = 1.0f;
	Occupant = Interactor;
	SaucerMovement->Unpark();
	if (!Occ->EnterSeat(Request))
	{
		Occupant.Reset();
	}
}

bool AAVSaucer::BoardPawn(APawn* Pawn)
{
	if (!Pawn || !CanInteract_Implementation(Pawn))
	{
		return false;
	}
	Interact_Implementation(Pawn, EAVInteractionPhase::Pressed);
	return Occupant.IsValid();
}

FTransform AAVSaucer::MakeExitTransform(const FVector& OffsetM) const
{
	const FTransform Body = GetActorTransform();
	FVector Up = -SaucerMovement->GetEnvironment().Gravity.GetSafeNormal();
	if (Up.IsNearlyZero())
	{
		Up = Body.GetUnitAxis(EAxis::Z);
	}
	FVector Fwd = FVector::VectorPlaneProject(Body.GetUnitAxis(EAxis::X), Up).GetSafeNormal();
	if (Fwd.IsNearlyZero())
	{
		Fwd = FVector::VectorPlaneProject(Body.GetUnitAxis(EAxis::Z), Up).GetSafeNormal();
	}
	return FTransform(FRotationMatrix::MakeFromXZ(Fwd, Up).ToQuat(), Body.TransformPosition(OffsetM * SaucerUUPerMetre));
}

bool AAVSaucer::ExitSaucer(bool bForce)
{
	AActor* OccupantActor = Occupant.Get();
	IAVSeatOccupant* Occ = Cast<IAVSeatOccupant>(OccupantActor);
	if (!Occ)
	{
		Occupant.Reset();
		return false;
	}
	const FTransform Exit = MakeExitTransform(ExitOffset);
	const AV::DVec3 Offset{ExitOffset.X, ExitOffset.Y, ExitOffset.Z};
	const FVector Inherited = AV::ToUU(AV::Saucer::PointVelocity(SaucerMovement->GetState(), Offset));
	Occupant.Reset();
	if (!Occ->ExitSeat(Exit, Inherited))
	{
		Occupant = OccupantActor;
		return false;
	}
	UE_LOG(LogAVFlight, Log, TEXT("%s: pilot %s at %.1f m/s"), *GetName(), bForce ? TEXT("bailed out") : TEXT("stepped out"),
		Inherited.Size() / SaucerUUPerMetre);
	return true;
}

void AAVSaucer::UpdateBoarding(bool bLanded)
{
	// E boards from anywhere around the landed disc; in flight or occupied the zone is off.
	const ECollisionEnabled::Type Want = (bLanded && !Occupant.IsValid()) ? ECollisionEnabled::QueryOnly : ECollisionEnabled::NoCollision;
	if (BoardingZone->GetCollisionEnabled() != Want)
	{
		BoardingZone->SetCollisionEnabled(Want);
	}

	// Floating prompt over the rim on the player's side, turned to their camera.
	bool bShow = false;
	const APlayerController* PC = GetWorld() ? GetWorld()->GetFirstPlayerController() : nullptr;
	const APawn* Player = PC ? PC->GetPawn() : nullptr;
	if (Want == ECollisionEnabled::QueryOnly && Player && Player != this && PC->PlayerCameraManager)
	{
		const FVector Local = GetActorTransform().InverseTransformPosition(Player->GetActorLocation()) / SaucerUUPerMetre;
		const double Horizontal = FVector2D(Local.X, Local.Y).Size();
		if (Horizontal < 12.0 && FMath::Abs(Local.Z) < 6.0)
		{
			bShow = true;
			const FVector2D Dir = Horizontal > 0.1 ? FVector2D(Local.X, Local.Y) / Horizontal : FVector2D(1.0, 0.0);
			// Just outside the rim lip (r 7.0, top z 0.15), a hand's width above it.
			const double R = FMath::Min(Horizontal, 7.4);
			BoardPrompt->SetRelativeLocation(FVector(Dir.X * R, Dir.Y * R, 0.55) * SaucerUUPerMetre);
			// Billboard about the saucer's up axis, not world Z: on a planet in the frame-local
			// coordinates local up is radial, and a world-Z rotator rolls the text sideways.
			const FVector Cam = PC->PlayerCameraManager->GetCameraLocation();
			const FVector Up = GetActorUpVector();
			FVector ToCam = Cam - BoardPrompt->GetComponentLocation();
			ToCam -= Up * FVector::DotProduct(ToCam, Up) * 0.5; // lean back only half of the camera's elevation
			if (ToCam.SizeSquared() < 1.0)
			{
				ToCam = GetActorTransform().TransformVectorNoScale(FVector(Dir.X, Dir.Y, 0.0));
			}
			BoardPrompt->SetWorldRotation(FRotationMatrix::MakeFromXZ(ToCam, Up).Rotator());
			const FText Prompt = GetInteractionPrompt_Implementation(const_cast<APawn*>(Player));
			BoardPrompt->SetText(FText::Format(LOCTEXT("SaucerPromptFmt", "[E]  {0}"), Prompt));
		}
	}
	if (BoardPrompt->IsVisible() != bShow)
	{
		BoardPrompt->SetVisibility(bShow);
	}
}

void AAVSaucer::UpdateExitHold(float DeltaSeconds)
{
	ExitHint.Tick(this, DeltaSeconds, bExitHeld || !Occupant.IsValid());
	if (!bExitHeld || !Occupant.IsValid())
	{
		return;
	}
	ExitHeldSeconds += DeltaSeconds;
	const AV::Saucer::SaucerState& St = SaucerMovement->GetState();
	const bool bStepOut = (St.LegsOnGround > 0 || St.bHullContact || St.Phase == AV::Saucer::SaucerPhase::Parked)
		&& St.Velocity.Length() < MaxStepOutSpeed;
	if (ExitHeldSeconds >= (bStepOut ? ExitHoldSeconds : ForceExitHoldSeconds))
	{
		bExitHeld = false;
		ExitSaucer(!bStepOut);
	}
}

// --- Cockpit controls ----------------------------------------------------------------------------

bool AAVSaucer::IsCockpitControlUsable(const AActor* Interactor) const
{
	return Interactor && (Interactor == this || Interactor == Occupant.Get());
}

void AAVSaucer::OperateCockpitControl(EAVCockpitControl Control)
{
	AV::Saucer::SaucerControls& C = SaucerMovement->GetControls();
	switch (Control)
	{
	case EAVCockpitControl::GearLever: C.bLegsDown = !C.bLegsDown; break;
	case EAVCockpitControl::EngineMaster: C.bDriveOn = !C.bDriveOn; break;
	case EAVCockpitControl::AssistMode:
	{
		using AV::Saucer::SaucerAssist;
		// DIRECT is left out of the cycle (Kanpeki: easy to overshoot into it near the ground); hold X for it.
		const SaucerAssist Next = C.Assist == SaucerAssist::Station ? SaucerAssist::Drift
			: C.Assist == SaucerAssist::Drift ? SaucerAssist::Vector : SaucerAssist::Station;
		SetAssist(Next);
		break;
	}
	case EAVCockpitControl::Shield: C.bShield = !C.bShield; break;
	case EAVCockpitControl::LandingLight:
		bLights = !bLights;
		BellyLight->SetVisibility(bLights);
		break;
	default: break;
	}
	SaucerMovement->Unpark();
}

void AAVSaucer::SetAssist(AV::Saucer::SaucerAssist Mode)
{
	using AV::Saucer::SaucerAssist;
	AV::Saucer::SaucerControls& C = SaucerMovement->GetControls();
	AV::Saucer::SaucerState& St = SaucerMovement->GetMutableState();
	const AV::Saucer::SaucerSpec& S = SaucerMovement->GetPureSpec();
	if (Mode == C.Assist)
	{
		return;
	}
	if (C.Assist == SaucerAssist::Vector)
	{
		AV::Saucer::LeaveVector(S, C, St, Mode);
	}
	else if (Mode == SaucerAssist::Vector)
	{
		AV::Saucer::EnterVector(S, C, St);
	}
	else
	{
		C.Assist = Mode;
		AV::Saucer::ResetHolds(St);
	}
	if (Mode == SaucerAssist::Direct)
	{
		// Start Direct at the lift that holds the saucer now, so switching does not drop it.
		Throttle = FMath::Clamp(static_cast<float>(St.LiftSpool), 0.0f, 1.0f);
	}
	SaucerMovement->Unpark();
}

void AAVSaucer::SetVectorSpeed(double MetresPerSecond)
{
	if (RefuseAsWreck())
	{
		return;
	}
	SetAssist(AV::Saucer::SaucerAssist::Vector);
	AV::Saucer::SaucerControls& C = SaucerMovement->GetControls();
	C.TargetSpeed = FMath::Clamp(MetresPerSecond, 0.0, SaucerMovement->GetPureSpec().Vector.MaxSpeed);
	SaucerMovement->Unpark();
}

void AAVSaucer::AllStop()
{
	if (RefuseAsWreck())
	{
		return;
	}
	SetVectorSpeed(0.0);
	Flash(TEXT("ALL STOP - HOLDING"), 2.5f);
}

void AAVSaucer::OnProtection(const FInputActionValue& V)
{
	AV::Saucer::SaucerControls& C = SaucerMovement->GetControls();
	C.bEnvelope = !C.bEnvelope;
	Flash(C.bEnvelope ? TEXT("ENVELOPE PROTECTION ON") : TEXT("PROTECTION OFF - THE HULL TAKES WHAT YOU GIVE IT"), 3.0f);
}

void AAVSaucer::OnAssist(const FInputActionValue& V)
{
	const UWorld* World = GetWorld();
	AssistPressTime = World ? World->GetRealTimeSeconds() : 0.0;
	bAssistHoldDone = false;
	OperateCockpitControl(EAVCockpitControl::AssistMode);
}

void AAVSaucer::OnAssistHeld(const FInputActionValue& V)
{
	const UWorld* World = GetWorld();
	if (!World || AssistPressTime < 0.0 || bAssistHoldDone)
	{
		return;
	}
	if (World->GetRealTimeSeconds() - AssistPressTime >= static_cast<double>(AssistHoldSeconds))
	{
		bAssistHoldDone = true;
		SetAssist(AV::Saucer::SaucerAssist::Direct);
		SaucerMovement->Unpark();
		Flash(TEXT("DIRECT - no assist (press X for STATION)"));
	}
}

void AAVSaucer::OnAssistReleased(const FInputActionValue& V)
{
	AssistPressTime = -1.0;
}

void AAVSaucer::Flash(const FString& Message, float Seconds)
{
	FlashText = Message;
	FlashSeconds = Seconds;
	UE_LOG(LogAVFlight, Log, TEXT("%s: %s"), *GetName(), *Message);
}

// --- Wormhole ------------------------------------------------------------------------------------

void AAVSaucer::OnJump(const FInputActionValue& V)
{
	if (JumpPhase == EAVSaucerJumpPhase::Charging)
	{
		CancelWormholeJump();
		return;
	}
	if (IsJumping())
	{
		return; // already through the mouth: nothing to cancel
	}
	StartWormholeJump(NAME_None);
}

bool AAVSaucer::StartWormholeJump(FName BodyId, FString* OutWhy)
{
	const AV::Saucer::SaucerState& St = SaucerMovement->GetState();
	const AV::Saucer::SaucerControls& C = SaucerMovement->GetControls();
	IAVOrbitalNavigation* Nav = GetNavigation();
	FString Why;
	FName Target = BodyId;
	if (Target.IsNone() && Nav)
	{
		Target = Nav->GetOrbitalState().NavTarget;
	}
	if (IsJumping()) { Why = TEXT("JUMP ALREADY CHARGING"); }
	else if (!Occupant.IsValid()) { Why = TEXT("NOBODY AT THE CONTROLS"); }
	else if (IsWrecked()) { Why = TEXT("HULL LOST"); }
	else if (!C.bDriveOn) { Why = TEXT("DRIVE OFF (I)"); }
	else if (St.Phase != AV::Saucer::SaucerPhase::Airborne) { Why = TEXT("LIFT OFF FIRST"); }
	else if (!Nav) { Why = TEXT("NO NAVIGATION"); }
	else if (Target.IsNone()) { Why = TEXT("SELECT A TARGET FIRST (N)"); }
	else if (SecondsSinceJump < JumpCooldownSeconds) { Why = FString::Printf(TEXT("FIELD RECOVERING %.0f s"), JumpCooldownSeconds - SecondsSinceJump); }
	else if (St.Hull.ShieldEnergy < JumpEnergy) { Why = TEXT("NOT ENOUGH FIELD ENERGY (SHIELD OFF TO RECHARGE)"); }
	if (!Why.IsEmpty())
	{
		Flash(FString::Printf(TEXT("WORMHOLE: %s"), *Why));
		if (OutWhy) { *OutWhy = Why; }
		return false;
	}
	JumpTarget = Target;
	JumpPhase = EAVSaucerJumpPhase::Charging;
	JumpTimer = 0.0f;
	bJumpTeleported = false;
	CollapseTimer = -1.0f;
	const FLinearColor* Dest = WormholeDestinationColors.Find(Target);
	JumpDestColor = Dest ? *Dest : WormholeColor;
	Flash(FString::Printf(TEXT("WORMHOLE TO %s - CHARGING (B cancels)"), *Target.ToString().ToUpper()), JumpChargeSeconds);
	return true;
}

void AAVSaucer::CancelWormholeJump()
{
	if (JumpPhase != EAVSaucerJumpPhase::Charging)
	{
		return; // past the mouth there is no turning back
	}
	Flash(TEXT("WORMHOLE CANCELLED"), 2.0f);
	BeginWormholeCollapse();
}

void AAVSaucer::BeginWormholeCollapse()
{
	JumpPhase = EAVSaucerJumpPhase::Idle;
	JumpTimer = 0.0f;
	CollapseFrom = WormholeFrame;
	CollapseTimer = 0.0f;
}

AV::Saucer::WormholeFx::Timing AAVSaucer::MakeWormholeTiming() const
{
	AV::Saucer::WormholeFx::Timing Tm;
	Tm.Charge = FMath::Max(0.5, static_cast<double>(JumpChargeSeconds));
	Tm.Transit = FMath::Max(0.6, static_cast<double>(WormholeTransitSeconds));
	Tm.Exit = FMath::Max(0.6, static_cast<double>(WormholeExitSeconds));
	Tm.Distance = FMath::Max(10.0, static_cast<double>(WormholeDistance));
	return Tm;
}

void AAVSaucer::ApplyWormholeFx(const AV::Saucer::WormholeFx::Frame& F, float DeltaSeconds)
{
	using namespace AV::Saucer::WormholeFx;
	WormholeFrame = F;
	WormholeClock += DeltaSeconds;
	WormholeSwirlPhase = FMath::Fmod(WormholeSwirlPhase + F.SwirlRate * DeltaSeconds, 1000.0);
	WormholeTravel = FMath::Fmod(WormholeTravel + F.TunnelSpeed * DeltaSeconds, 1.0e6);

	const bool bMouth = F.MouthOpen > 0.005;
	const bool bTunnel = F.Tunnel > 0.002;
	const bool bAny = bMouth || bTunnel || F.Flash > 0.001 || F.Light > 0.001 || FMath::Abs(F.FovAdd) > 0.01 || F.Shake > 0.001
		|| F.Fringe > 0.001 || F.Vignette > 0.001;

	// Mouth and throat, along the nose.
	const float Along = static_cast<float>(F.MouthAlong) * SaucerUUPerMetre;
	const FVector Scale(FMath::Max(static_cast<float>(F.MouthOpen), 0.001f));
	for (UProceduralMeshComponent* M : {WormholeMouth.Get(), WormholeThroat.Get()})
	{
		if (!M)
		{
			continue;
		}
		M->SetRelativeLocation(FVector(Along, 0.0f, 0.4f * SaucerUUPerMetre));
		M->SetRelativeScale3D(Scale);
		if (M->IsVisible() != bMouth)
		{
			M->SetVisibility(bMouth);
		}
	}
	const float Glow = static_cast<float>(F.Glow);
	const float Radius = FMath::Max(2.0f, WormholeRadius);
	if (bWormholeMaterials)
	{
		if (MouthMID)
		{
			MouthMID->SetScalarParameterValue(TEXT("Radius"), Radius);
			MouthMID->SetScalarParameterValue(TEXT("SwirlPhase"), static_cast<float>(WormholeSwirlPhase));
			MouthMID->SetScalarParameterValue(TEXT("Glow"), Glow);
			MouthMID->SetVectorParameterValue(TEXT("Color"), WormholeColor);
		}
		if (ThroatMID)
		{
			ThroatMID->SetScalarParameterValue(TEXT("Radius"), Radius);
			ThroatMID->SetScalarParameterValue(TEXT("SwirlPhase"), static_cast<float>(WormholeSwirlPhase));
			ThroatMID->SetScalarParameterValue(TEXT("Glow"), Glow);
			ThroatMID->SetScalarParameterValue(TEXT("Lensing"), static_cast<float>(F.Lensing));
			ThroatMID->SetScalarParameterValue(TEXT("Depth"), static_cast<float>(F.ThroatDepth));
			ThroatMID->SetVectorParameterValue(TEXT("Color"), WormholeColor);
			ThroatMID->SetVectorParameterValue(TEXT("DestColor"), JumpDestColor);
		}
	}
	else
	{
		// Glow-ring fallback (no authored materials): the old two-tone look.
		const FLinearColor Rim = FMath::Lerp(FLinearColor(0.05f, 0.1f, 0.25f), FLinearColor(0.55f, 0.85f, 1.0f), Glow);
		const FLinearColor Deep = FMath::Lerp(FLinearColor(0.0f, 0.0f, 0.0f), JumpDestColor * 0.3f, static_cast<float>(F.ThroatDepth));
		if (MouthMID)
		{
			MouthMID->SetVectorParameterValue(TEXT("Color"), Rim);
			MouthMID->SetScalarParameterValue(TEXT("Glow"), 0.5f + 1.5f * Glow);
		}
		if (ThroatMID)
		{
			ThroatMID->SetVectorParameterValue(TEXT("Color"), Deep);
			ThroatMID->SetScalarParameterValue(TEXT("Glow"), 0.3f * Glow);
		}
	}

	// Tunnel round the saucer.
	if (WormholeTunnel)
	{
		const bool bShowTunnel = bTunnel && TunnelMID != nullptr;
		if (WormholeTunnel->IsVisible() != bShowTunnel)
		{
			WormholeTunnel->SetVisibility(bShowTunnel);
		}
		if (TunnelMID && bShowTunnel)
		{
			TunnelMID->SetScalarParameterValue(TEXT("Half"), FMath::Max(100.0f, WormholeTunnelHalfLength));
			TunnelMID->SetScalarParameterValue(TEXT("Travel"), static_cast<float>(WormholeTravel));
			TunnelMID->SetScalarParameterValue(TEXT("SwirlPhase"), static_cast<float>(WormholeSwirlPhase));
			TunnelMID->SetScalarParameterValue(TEXT("Tunnel"), static_cast<float>(F.Tunnel));
			TunnelMID->SetVectorParameterValue(TEXT("Color"), WormholeColor);
			TunnelMID->SetVectorParameterValue(TEXT("DestColor"), JumpDestColor);
		}
	}

	// Light: from the mouth while it shows, then the tunnel's streaks washing over the cockpit.
	const float L = static_cast<float>(F.Light);
	const float TunnelPulse = static_cast<float>(F.Tunnel) * (0.75f + 0.25f * FMath::Sin(static_cast<float>(WormholeTravel) * 0.035f));
	const bool bLight = L > 0.001f || TunnelPulse > 0.001f;
	WormholeLight->SetVisibility(bLight);
	if (bLight)
	{
		const float MouthW = L * L * 4000.0f, TunnelW = TunnelPulse * 900.0f;
		const float W = FMath::Max(1e-3f, MouthW + TunnelW);
		const FVector MouthPos(Along * 0.8f, 0.0f, 0.4f * SaucerUUPerMetre);
		const FVector TunnelPos(4.0f * SaucerUUPerMetre, 0.0f, 3.0f * SaucerUUPerMetre);
		WormholeLight->SetRelativeLocation((MouthPos * MouthW + TunnelPos * TunnelW) / W);
		WormholeLight->SetIntensity(MouthW + TunnelW);
		WormholeLight->SetLightColor(FMath::Lerp(WormholeColor, JumpDestColor, static_cast<float>(F.ThroatDepth) * 0.5f));
	}

	// Cameras: field of view, shake (applied to the head and the chase arm in UpdateVisuals).
	const float BaseFov = 90.0f, ChaseFov = 80.0f;
	PilotCamera->SetFieldOfView(BaseFov + static_cast<float>(F.FovAdd));
	ChaseCamera->SetFieldOfView(ChaseFov + static_cast<float>(F.FovAdd));
	const ShakeAngles Sh = Shake(WormholeClock, F.Shake, FMath::Max(0.0f, WormholeShakeDegrees));
	WormholeShake = FRotator(static_cast<float>(Sh.Pitch), static_cast<float>(Sh.Yaw), static_cast<float>(Sh.Roll));
	// The chase camera's lag would swoop across the teleport: off from the lunge until the exit settles.
	const bool bLag = !(JumpPhase == EAVSaucerJumpPhase::Transit || (JumpPhase == EAVSaucerJumpPhase::Arrival && JumpTimer < 0.4f));
	ChaseArm->bEnableCameraLag = bLag;
	ChaseArm->bEnableCameraRotationLag = bLag;

	// Post-process: radial blur, fringing, tinted vignette, white-out.
	if (PostMID)
	{
		const float Blur = FMath::Clamp(static_cast<float>(FMath::Max(0.0, F.FovAdd) / 34.0 + 0.4 * F.Tunnel), 0.0f, 1.2f);
		PostMID->SetScalarParameterValue(TEXT("Flash"), static_cast<float>(F.Flash));
		PostMID->SetScalarParameterValue(TEXT("Blur"), Blur);
		PostMID->SetScalarParameterValue(TEXT("Fringe"), static_cast<float>(F.Fringe));
		PostMID->SetScalarParameterValue(TEXT("Vignette"), static_cast<float>(F.Vignette));
		PostMID->SetVectorParameterValue(TEXT("Tint"), FMath::Lerp(WormholeColor, JumpDestColor, static_cast<float>(F.ThroatDepth)));
		const float Weight = bAny ? 1.0f : 0.0f;
		for (UCameraComponent* Cam : {PilotCamera.Get(), ChaseCamera.Get()})
		{
			Cam->PostProcessSettings.AddBlendable(PostMID.Get(), Weight); // updates the weight of the existing entry
		}
	}
	bWormholeFxShown = bAny;
}

bool AAVSaucer::PerformWormholeTeleport()
{
	IAVOrbitalNavigation* Nav = GetNavigation();
	FString Message;
	if (!Nav || !Nav->JumpTo(JumpTarget, Message))
	{
		Flash(FString::Printf(TEXT("WORMHOLE COLLAPSED: %s"), Message.IsEmpty() ? TEXT("no navigation") : *Message), 5.0f);
		return false;
	}
	// Out the other side: pay the field energy and hold this point, facing the planet.
	AV::Saucer::SaucerState& Mut = SaucerMovement->GetMutableState();
	Mut.Hull.ShieldEnergy = FMath::Max(0.0, Mut.Hull.ShieldEnergy - JumpEnergy);
	Mut.LiftSpool = 0.0;      // the old lift and thrust pointed somewhere else: the field starts clean
	Mut.LateralSpool = {};
	SetAssist(AV::Saucer::SaucerAssist::Vector);
	SaucerMovement->GetControls().TargetSpeed = 0.0;
	AV::Saucer::ResetHolds(Mut);
	LastJumpTarget = JumpTarget;
	SecondsSinceJump = 0.0f;
	HeadYaw = 0.0f;
	HeadPitch = 0.0f;
	Flash(FString::Printf(TEXT("ARRIVED AT %s - HOLDING"), *JumpTarget.ToString().ToUpper()), 5.0f);
	return true;
}

void AAVSaucer::UpdateWormhole(float DeltaSeconds)
{
	using namespace AV::Saucer::WormholeFx;
	SecondsSinceJump += DeltaSeconds;
	FlashSeconds = FMath::Max(0.0f, FlashSeconds - DeltaSeconds);
	const Timing Tm = MakeWormholeTiming();

	if (JumpPhase == EAVSaucerJumpPhase::Idle)
	{
		if (CollapseTimer >= 0.0f)
		{
			CollapseTimer += DeltaSeconds;
			const bool bDone = CollapseTimer >= Tm.Collapse;
			ApplyWormholeFx(bDone ? Frame() : EvaluateCollapse(CollapseTimer, CollapseFrom, Tm), DeltaSeconds);
			if (bDone)
			{
				CollapseTimer = -1.0f;
			}
		}
		else if (bWormholeFxShown)
		{
			ApplyWormholeFx(Frame(), DeltaSeconds); // make sure everything is put away
		}
		return;
	}

	JumpTimer += DeltaSeconds;
	switch (JumpPhase)
	{
	case EAVSaucerJumpPhase::Charging:
	{
		const AV::Saucer::SaucerState& St = SaucerMovement->GetState();
		if (!Occupant.IsValid() || IsWrecked() || !SaucerMovement->GetControls().bDriveOn || St.Phase == AV::Saucer::SaucerPhase::Destroyed)
		{
			Flash(TEXT("WORMHOLE COLLAPSED"), 3.0f);
			BeginWormholeCollapse();
			return;
		}
		ApplyWormholeFx(EvaluateCharge(JumpTimer, Tm), DeltaSeconds);
		DriveGlow01 = FMath::Max(DriveGlow01, FMath::Clamp(JumpTimer / static_cast<float>(Tm.Charge), 0.0f, 1.0f));
		if (JumpTimer >= Tm.Charge)
		{
			JumpPhase = EAVSaucerJumpPhase::Transit;
			JumpTimer = 0.0f;
			bJumpTeleported = false;
		}
		return;
	}
	case EAVSaucerJumpPhase::Transit:
	{
		if (!bJumpTeleported && JumpTimer >= TeleportSeconds(Tm))
		{
			bJumpTeleported = true;
			if (!PerformWormholeTeleport())
			{
				BeginWormholeCollapse(); // collapses from the white-out back to where we were
				return;
			}
		}
		ApplyWormholeFx(EvaluateTransit(JumpTimer, Tm), DeltaSeconds);
		DriveGlow01 = 1.0f;
		if (JumpTimer >= Tm.Transit)
		{
			JumpPhase = EAVSaucerJumpPhase::Arrival;
			JumpTimer = 0.0f;
		}
		return;
	}
	case EAVSaucerJumpPhase::Arrival:
	default:
	{
		const bool bDone = JumpTimer >= Tm.Exit;
		ApplyWormholeFx(bDone ? Frame() : EvaluateExit(JumpTimer, Tm), DeltaSeconds);
		if (bDone)
		{
			JumpPhase = EAVSaucerJumpPhase::Idle;
			JumpTimer = 0.0f;
		}
		return;
	}
	}
}

void AAVSaucer::UpdateCockpitFocus()
{
	FocusedControl.Reset();
	if (!Occupant.IsValid() || bChaseCamera)
	{
		return;
	}
	const FVector Start = PilotCamera->GetComponentLocation();
	const FVector End = Start + PilotCamera->GetForwardVector() * (1.8f * SaucerUUPerMetre);
	FCollisionQueryParams Params(SCENE_QUERY_STAT(AVSaucerCockpitFocus), false);
	float Best = TNumericLimits<float>::Max();
	for (UAVCockpitControlComponent* C : CockpitControls)
	{
		FHitResult Hit;
		const FVector Closest = FMath::ClosestPointOnSegment(C->GetComponentLocation(), Start, End);
		const float Miss = static_cast<float>(FVector::Dist(Closest, C->GetComponentLocation()));
		if (C->LineTraceComponent(Hit, Start, End, Params) || Miss < 3.0f)
		{
			const float D = static_cast<float>(FVector::Dist(Start, Closest));
			if (D < Best)
			{
				Best = D;
				FocusedControl = C;
			}
		}
	}
}

// --- Per step: cockpit bus -----------------------------------------------------------------------

void AAVSaucer::OnSaucerStepped(double StepSeconds)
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

void AAVSaucer::UpdateCockpitState()
{
	const AV::Saucer::SaucerState& St = SaucerMovement->GetState();
	const AV::Saucer::SaucerSpec& S = SaucerMovement->GetPureSpec();
	const AV::DVec3 Up = St.Position.Normalized();
	const double R = St.Position.Length();

	double Datum = R - SaucerMovement->GetEnvironment().Altitude;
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
	CockpitState.TrueAirspeed = St.Air.TrueAirspeed;
	CockpitState.GroundSpeed = St.Velocity.Length();
	CockpitState.AltitudeASL = R - Datum;
	const double Ground = SaucerMovement->GetGroundDistance();
	const double G = FMath::Max(0.1, SaucerMovement->GetEnvironment().Gravity.Size() * AV::UUToMetres);
	const double Rest = AV::Saucer::RestingHeight(S, G);
	CockpitState.AltitudeAGL = Ground < 1.0e8 ? FMath::Max(0.0, Ground - Rest) : CockpitState.AltitudeASL;
	CockpitState.VerticalSpeed = AV::Dot(St.Velocity, Up);
	const AV::Flight::HorizonAttitude H = AV::Flight::ComputeHorizon(St.Position, St.Orientation);
	CockpitState.HorizonAttitude = FRotator(H.Pitch * AV::Flight::RadToDeg, H.Heading * AV::Flight::RadToDeg, H.Roll * AV::Flight::RadToDeg);
	CockpitState.AngleOfAttack = static_cast<float>(St.Air.Incidence);
	CockpitState.LoadFactorG = static_cast<float>(St.Air.LoadFactor);
	CockpitState.Throttle01 = static_cast<float>(FMath::Abs(St.LiftSpool));
	CockpitState.Fuel01 = S.Shield.Capacity > 0.0 ? static_cast<float>(St.Hull.ShieldEnergy / S.Shield.Capacity) : 0.0f; // shield charge
	// The wormhole channels the picture shows, for AVAudio's jump sound (all 0 when no jump).
	CockpitState.WormholeGlow01 = static_cast<float>(WormholeFrame.Glow);
	CockpitState.WormholeSwirl = static_cast<float>(WormholeFrame.SwirlRate);
	CockpitState.WormholeShake01 = static_cast<float>(WormholeFrame.Shake);
	CockpitState.WormholeTunnel01 = static_cast<float>(WormholeFrame.Tunnel);
	CockpitState.WormholeFlash01 = static_cast<float>(WormholeFrame.Flash);
	CockpitState.bGearDown = St.LegExtension > 0.99;
	CockpitState.bStallWarning = false;
	CockpitState.CabinSeal01 = static_cast<float>(FMath::Clamp(St.Hull.CabinPressure / FMath::Max(1.0, S.Hull.CabinPressure), 0.0, 1.0));
	CockpitState.Heating01 = static_cast<float>(FMath::Clamp(St.Hull.EntryHeatFlux / 60000.0, 0.0, 1.0));
	CockpitState.ExternalPressure = St.Air.Pressure;
	CockpitState.ExternalTemperature = St.Air.Temperature;
	CockpitState.HullIntegrity01 = static_cast<float>(St.Hull.Integrity);
	CockpitState.HullStress01 = static_cast<float>(St.Hull.MaxStress());
	// Shared instruments (AVUI HUD, alerts): a saucer has no engine to shut down, Fuel01 carries
	// the shield charge, legs instead of gear, no flaps and no stall (playtest: the aircraft's
	// ENGINE OFF / GEAR / FLAP strip sat over the saucer's console).
	CockpitState.bExternalView = bChaseCamera;
	CockpitState.bHasEngine = false;
	CockpitState.bEngineOn = true;
	CockpitState.bHasFuel = false;
	CockpitState.bHasGear = true;
	CockpitState.GearExtension01 = static_cast<float>(St.LegExtension);
	CockpitState.FlapStage = 0;
	CockpitState.MaxFlapStage = 0;
	CockpitState.bAglValid = Ground < 1.0e8;
	CockpitState.bOnGround = St.LegsOnGround > 0 || St.bHullContact || St.Phase == AV::Saucer::SaucerPhase::Parked;
	CockpitState.bCrashed = St.Phase == AV::Saucer::SaucerPhase::Destroyed;
	CockpitState.bAirData = St.Air.Density > 1e-3;
	CockpitState.AirDensity = static_cast<float>(St.Air.Density);
	CockpitState.AssistMode = SaucerAssistName(SaucerMovement->GetControls().Assist);
}

bool AAVSaucer::SampleGasLayer(FAVSaucerLayerReadout& Out) const
{
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	const AV::BodyEnvironmentModel* Model = Frames ? Frames->GetActiveEnvironmentModel() : nullptr;
	const IAVPlanetSurface* Surface = (Registry && Frames) ? Registry->Get<IAVPlanetSurface>(Frames->GetActiveFrameId()) : nullptr;
	const UAVUniversalClockSubsystem* Clock = UAVUniversalClockSubsystem::Get(this);
	if (!Model || !Model->bDeepAtmosphere || !Clock)
	{
		return false;
	}
	FAVAtmosphereInfo Atmosphere;
	if (Surface)
	{
		Surface->GetAtmosphere(Atmosphere);
	}
	else
	{
		Atmosphere.WindSpeed = 120.0;
		Atmosphere.CloudBase = 0.0;
		Atmosphere.CloudThickness = 20000.0;
		Atmosphere.Storminess = 0.8;
	}
	const AV::GasGiant::Params P = AV::GasGiant::MakeParams(Atmosphere, Frames->GetActiveFrameId());
	Out.Sample = AV::GasGiant::Evaluate(P, *Model, SaucerMovement->GetState().Position, Clock->GetUniversalTime());
	Out.LayerName = UTF8_TO_TCHAR(AV::GasGiant::LayerName(Out.Sample.LayerId));
	return true;
}

// --- Per frame -----------------------------------------------------------------------------------

void AAVSaucer::SetScriptedInput(float InForward, float InStrafe, float InYaw, float InCollective, float Seconds)
{
	ScriptedForward = FMath::Clamp(InForward, -1.0f, 1.0f);
	ScriptedStrafe = FMath::Clamp(InStrafe, -1.0f, 1.0f);
	ScriptedYaw = FMath::Clamp(InYaw, -1.0f, 1.0f);
	ScriptedCollective = FMath::Clamp(InCollective, -1.0f, 1.0f);
	ScriptedSeconds = FMath::Max(0.0f, Seconds);
	ScriptedHoverM = 0.0;
}

void AAVSaucer::SetScriptedHover(double HeightM, float Seconds)
{
	SetScriptedInput(0.0f, 0.0f, 0.0f, 0.0f, Seconds);
	ScriptedHoverM = FMath::Max(0.5, HeightM);
	if (SaucerMovement->GetControls().Assist != AV::Saucer::SaucerAssist::Station)
	{
		SetAssist(AV::Saucer::SaucerAssist::Station);
	}
}

double AAVSaucer::GetGroundDistance() const
{
	return SaucerMovement ? SaucerMovement->GetGroundDistance() : 1.0e9;
}

void AAVSaucer::Tick(float DeltaSeconds)
{
	Super::Tick(DeltaSeconds);
	AV_SCOPE_CYCLE(STAT_AV_SaucerTick, AetherVoxel_SaucerTick);

	if (BuiltWindingSign != (CVarSaucerFlipWinding.GetValueOnGameThread() == 0 ? 1 : -1))
	{
		RebuildHull();
	}

	AV::Saucer::SaucerControls& C = SaucerMovement->GetControls();
	if (ScriptedSeconds > 0.0f)
	{
		ScriptedSeconds -= DeltaSeconds;
		const bool bEnded = ScriptedSeconds <= 0.0f || !Occupant.IsValid();
		ForwardInput = bEnded ? 0.0f : ScriptedForward;
		StrafeInput = bEnded ? 0.0f : ScriptedStrafe;
		YawInput = bEnded ? 0.0f : ScriptedYaw;
		CollectiveInput = bEnded ? 0.0f : ScriptedCollective;
		if (!bEnded && ScriptedHoverM > 0.0)
		{
			// Station: collective is a climb-rate demand (full = MaxClimb). Ask for 0.5 m/s per metre of
			// height error: the vertical loop (Kvz 1.6/s, 9 m/s^2) follows that without overshoot. The old
			// 0.35 per metre of collective was 14 m/s per metre, far faster than the loop: 80 m overshot to
			// ~150 m and the reversal dived at -28 m/s into the ground.
			double Agl = GetGroundDistance();
			double AboveWater = 0.0;
			if (SaucerMovement->GetHeightAboveWater(AboveWater))
			{
				Agl = FMath::Min(Agl, AboveWater); // over sea the ground is its bed
			}
			const double MaxClimb = FMath::Max(1.0, SaucerMovement->GetPureSpec().Fbw.MaxClimb);
			CollectiveInput = Agl < 1.0e8 ? float(FMath::Clamp(0.5 * (ScriptedHoverM - Agl) / MaxClimb, -1.0, 1.0)) : -0.3f;
		}
		if (bEnded)
		{
			ScriptedSeconds = 0.0f;
			ScriptedHoverM = 0.0;
		}
	}
	if (Occupant.IsValid())
	{
		C.Pitch = -ForwardInput; // stick forward = move forward (Vector: nose down)
		C.Roll = StrafeInput;
		C.Yaw = YawInput;
		C.Collective = CollectiveInput;
		if (C.Assist == AV::Saucer::SaucerAssist::Vector)
		{
			// Shift/Space faster, Ctrl slower: the setpoint ladder (x10 per 2 s held, fine near zero).
			C.TargetSpeed = AV::Saucer::StepSpeedSetpoint(SaucerMovement->GetPureSpec().Vector, C.TargetSpeed, CollectiveInput, DeltaSeconds);
			C.Collective = 0.0;
		}
		if (C.Assist == AV::Saucer::SaucerAssist::Direct)
		{
			Throttle = FMath::Clamp(Throttle + CollectiveInput * 0.5f * DeltaSeconds, 0.0f, 1.0f);
		}
		C.Throttle = Throttle;
		if (FMath::Abs(ForwardInput) + FMath::Abs(StrafeInput) + FMath::Abs(YawInput) + FMath::Abs(CollectiveInput) > 0.0f)
		{
			SaucerMovement->Unpark();
		}
	}
	else
	{
		// Nobody aboard: hold station (or sit on the legs).
		C.Pitch = C.Roll = C.Yaw = C.Collective = 0.0;
		C.TargetSpeed = 0.0; // Vector: hold where it is
		if (C.Assist == AV::Saucer::SaucerAssist::Direct)
		{
			SetAssist(AV::Saucer::SaucerAssist::Station);
		}
	}

	{
		const AV::Saucer::SaucerState& Sst = SaucerMovement->GetState();
		const bool bLanded = Sst.Phase == AV::Saucer::SaucerPhase::Parked || Sst.Phase == AV::Saucer::SaucerPhase::Grounded
			|| (Sst.Phase == AV::Saucer::SaucerPhase::Destroyed && (Sst.LegsOnGround > 0 || Sst.bHullContact));
		UpdateBoarding(bLanded);
		Skirt->Raise(bLanded, Occupant.Get());
	}

	WatchHull();
	UpdateExitHold(DeltaSeconds);
	UpdateWormhole(DeltaSeconds);
	UpdateVisuals(DeltaSeconds);
	UpdateCockpitFocus();

	InstrumentTimer += DeltaSeconds;
	if (InstrumentTimer >= 1.0f / 15.0f)
	{
		InstrumentTimer = 0.0f;
		UpdateInstruments();
	}
}

void AAVSaucer::UpdateVisuals(float DeltaSeconds)
{
	const AV::Saucer::SaucerState& St = SaucerMovement->GetState();
	const AV::Saucer::SaucerSpec& S = SaucerMovement->GetPureSpec();
	const AV::Saucer::HullState& Hull = St.Hull;

	// Wormhole shake rides on top of the pilot's look (zero when no jump is under way).
	Head->SetRelativeRotation(FRotator(HeadPitch + WormholeShake.Pitch, HeadYaw + WormholeShake.Yaw, WormholeShake.Roll));
	ChaseArm->SetRelativeRotation(FRotator(-12.0f + HeadPitch * 0.5f + 0.6f * WormholeShake.Pitch, HeadYaw + 0.6f * WormholeShake.Yaw, 0.6f * WormholeShake.Roll));

	// Legs: follow strut compression; retracting draws them up into the hull.
	int32 Leg = 0;
	for (int32 I = 0; I < S.NumContacts && Leg < Legs.Num(); ++I)
	{
		const AV::Flight::ContactSpec& CS = S.Contacts[I];
		if (CS.Kind != AV::Flight::ContactKind::Gear)
		{
			continue;
		}
		const double Up = St.Contacts[I].Compression + (1.0 - St.LegExtension) * CS.Length;
		Legs[Leg]->SetRelativeLocation(SaucerUU(CS.Attach - CS.Dir * Up));
		Legs[Leg]->SetVisibility(St.LegExtension > 0.03);
		++Leg;
	}

	// Surface state for the materials.
	const double FieldShare = St.FieldAccel.Length() / FMath::Max(1.0, S.Drive.MaxLift / S.EmptyMass);
	DriveGlow01 = FMath::FInterpTo(DriveGlow01, static_cast<float>(FMath::Min(1.5, FMath::Max(FMath::Abs(St.LiftSpool), FieldShare))), DeltaSeconds, 4.0f);
	const float SkinHeat = static_cast<float>(FMath::Clamp((Hull.SkinTemperature - 300.0) / (S.Hull.MaxSkinTemperature - 300.0), 0.0, 1.5));
	const float Frost = static_cast<float>(FMath::Clamp((273.0 - Hull.SkinTemperature) / 40.0, 0.0, 1.0));
	Soot01 = FMath::Min(1.0f, Soot01 + DeltaSeconds * static_cast<float>(FMath::Max(0.0, Hull.EntryHeatFlux - 20000.0) / (40000.0 * 120.0)));
	const bool bInCloud = St.Air.Density > 0.02 && St.Air.Pressure > 3.0e4;
	Wetness01 = FMath::FInterpConstantTo(Wetness01, bInCloud ? 1.0f : 0.0f, DeltaSeconds, bInCloud ? 0.2f : 0.02f);
	const float Damage = static_cast<float>(1.0 - Hull.Integrity);
	const float ShieldOn = Hull.bShieldActive ? 1.0f : 0.0f;
	for (int32 I = 0; I < HullMIDs.Num(); ++I)
	{
		UMaterialInstanceDynamic* MID = HullMIDs[I];
		if (!MID)
		{
			continue;
		}
		MID->SetScalarParameterValue(TEXT("SkinHeat"), SkinHeat);
		MID->SetScalarParameterValue(TEXT("Frost"), Frost);
		MID->SetScalarParameterValue(TEXT("Soot"), Soot01);
		MID->SetScalarParameterValue(TEXT("Wetness"), Wetness01);
		MID->SetScalarParameterValue(TEXT("Damage"), Damage);
		MID->SetScalarParameterValue(TEXT("Shield"), ShieldOn);
		MID->SetScalarParameterValue(TEXT("Glow"), DriveGlow01);
		if (I == AV::Saucer::HullMesh::DriveRing)
		{
			// Fallback look: the emitter groove brightens toward cyan with the field output.
			MID->SetVectorParameterValue(TEXT("Color"), FMath::Lerp(FLinearColor(0.02f, 0.05f, 0.08f), FLinearColor(0.25f, 0.85f, 1.0f), DriveGlow01));
		}
	}

	// Navigation lights: steady while flying, a slow blink when parked; off when destroyed.
	NavBlink = FMath::Fmod(NavBlink + DeltaSeconds, 1.6f);
	const bool bNavOn = St.Phase != AV::Saucer::SaucerPhase::Destroyed && (St.Phase != AV::Saucer::SaucerPhase::Parked || NavBlink < 0.15f);
	for (UPointLightComponent* L : NavLights)
	{
		L->SetVisibility(bNavOn);
	}
	UpdateDetail(SkinHeat, Frost, Damage, bNavOn);
}

void AAVSaucer::UpdateInstruments()
{
	const AV::Saucer::SaucerState& St = SaucerMovement->GetState();
	const AV::Saucer::SaucerSpec& S = SaucerMovement->GetPureSpec();
	const AV::Saucer::SaucerControls& C = SaucerMovement->GetControls();
	const AV::Saucer::HullState& H = St.Hull;
	const FAVCockpitState& CS = CockpitState;

	const bool bGroundKnown = SaucerMovement->GetGroundDistance() < 1.0e8;
	const FString Agl = bGroundKnown ? FString::Printf(TEXT("%6.0f m"), CS.AltitudeAGL) : FString(TEXT("  none"));
	FString Vector;
	if (C.Assist == AV::Saucer::SaucerAssist::Vector)
	{
		Vector = St.bPositionHold ? FString(TEXT("<br>HOLDING POSITION"))
			: FString::Printf(TEXT("<br>SET %s<br>MAX %s %s"), *SaucerKmh(C.TargetSpeed), *SaucerKmh(St.SpeedCap),
				C.bEnvelope ? UTF8_TO_TCHAR(AV::Saucer::SpeedLimitName(St.SpeedCapReason)) : TEXT("UNPROTECTED"));
	}
	const FString Alt = FMath::Abs(CS.AltitudeASL) < 1.0e5 ? FString::Printf(TEXT("%+8.0f m"), CS.AltitudeASL) : FString::Printf(TEXT("%+8.1f km"), CS.AltitudeASL / 1000.0);
	FlightText->SetText(FText::FromString(FString::Printf(
		TEXT("SPD %s<br>AIR %s<br>ALT %s<br>AGL %s<br>V/S %+6.1f m/s<br>HDG %03.0f  %s%s"),
		*SaucerKmh(CS.GroundSpeed), *SaucerKmh(CS.TrueAirspeed), *Alt, *Agl, CS.VerticalSpeed, CS.HorizonAttitude.Yaw,
		SaucerAssistName(C.Assist), *Vector)));

	const FString ShieldState = H.bShieldTripped ? FString(TEXT("TRIPPED")) : (H.bShieldActive ? FString(TEXT("ON")) : FString(TEXT("off")));
	HullText->SetText(FText::FromString(FString::Printf(
		TEXT("HULL %3.0f%%<br>PRES %3.0f%%  HEAT %3.0f%%<br>Q %3.0f%%  LOAD %3.0f%%<br>SKIN %4.0f K<br>CABIN %5.1f kPa<br>SHIELD %3.0f%% %s"),
		H.Integrity * 100.0, H.PressureStress * 100.0, H.ThermalStress * 100.0, H.QbarStress * 100.0, H.LoadStress * 100.0,
		H.SkinTemperature, H.CabinPressure / 1000.0, CS.Fuel01 * 100.0f, *ShieldState)));

	FAVSaucerLayerReadout Layer;
	const double Weight = S.EmptyMass * FMath::Max(0.1, SaucerMovement->GetEnvironment().Gravity.Size() * AV::UUToMetres);
	const double Buoy = St.Air.Buoyancy / Weight * 100.0;
	if (SampleGasLayer(Layer))
	{
		const AV::GasGiant::Sample& G = Layer.Sample;
		const FString Vis = G.Visibility >= 10000.0 ? FString::Printf(TEXT("%.0f km"), G.Visibility / 1000.0) : FString::Printf(TEXT("%.0f m"), G.Visibility);
		AirText->SetText(FText::FromString(FString::Printf(
			TEXT("%s<br>P %8.2f bar  T %4.0f K<br>JET %4.0f km/h  GUST %4.1f<br>UPDRAFT %+5.1f m/s<br>VIS %s  LTNG %.1f/min<br>BUOYANCY %3.0f%%"),
			*Layer.LayerName.ToUpper(), St.Air.Pressure / 1.0e5, St.Air.Temperature, G.MeanWind.Length() * 3.6, G.GustSigma, G.Updraft,
			*Vis, G.LightningRate * 60.0, Buoy)));
	}
	else
	{
		AirText->SetText(FText::FromString(FString::Printf(
			TEXT("%s<br>P %8.3f bar  T %4.0f K<br>RHO %6.3f kg/m3<br>WIND %4.0f km/h<br>BUOYANCY %3.0f%%"),
			St.Air.Density > 1e-6 ? TEXT("ATMOSPHERE") : TEXT("VACUUM"), St.Air.Pressure / 1.0e5, St.Air.Temperature, St.Air.Density,
			AV::ToMetres(SaucerMovement->GetEnvironment().Wind).Length() * 3.6, Buoy)));
	}

	TArray<FString> Warn;
	if (St.Phase == AV::Saucer::SaucerPhase::Destroyed)
	{
		Warn.Add(FString::Printf(TEXT("HULL LOST: %s"), UTF8_TO_TCHAR(AV::Saucer::FailureName(H.Failure))));
		Warn.Add(TEXT("Z NEW HULL"));
	}
	else if (H.Warning())
	{
		const double Ttf = AV::Saucer::TimeToFailure(S, St);
		Warn.Add(Ttf > 0.0 ? FString::Printf(TEXT("HULL LIMIT - FAILURE IN %.0f s"), Ttf) : FString(TEXT("HULL LIMIT")));
	}
	else if (H.Caution())
	{
		Warn.Add(TEXT("HULL CAUTION"));
	}
	if (H.Integrity < S.Hull.LeakBelowIntegrity && St.Phase != AV::Saucer::SaucerPhase::Destroyed) { Warn.Add(TEXT("CABIN LEAK")); }
	if (H.bShieldTripped) { Warn.Add(TEXT("SHIELD EMPTY - H to reset")); }
	if (!C.bDriveOn) { Warn.Add(TEXT("DRIVE OFF (I)")); }
	if (St.LegExtension > 0.01 && St.LegExtension < 0.99) { Warn.Add(TEXT("LEGS TRANSIT")); }
	else if (!CS.bGearDown && bGroundKnown && CS.AltitudeAGL < 30.0) { Warn.Add(TEXT("LEGS UP")); }
	if (St.bAltitudeHold && C.Assist != AV::Saucer::SaucerAssist::Direct && C.Assist != AV::Saucer::SaucerAssist::Vector) { Warn.Add(TEXT("ALT HOLD")); }
	if (C.Assist == AV::Saucer::SaucerAssist::Vector)
	{
		if (St.bPositionHold) { Warn.Add(TEXT("HOLD")); }
		if (!C.bEnvelope) { Warn.Add(TEXT("PROTECTION OFF")); }
		else if (C.TargetSpeed > St.SpeedCap + 0.5) { Warn.Add(FString::Printf(TEXT("LIMIT %s"), UTF8_TO_TCHAR(AV::Saucer::SpeedLimitName(St.SpeedCapReason)))); }
	}
	if (JumpPhase == EAVSaucerJumpPhase::Charging)
	{
		Warn.Add(FString::Printf(TEXT("WORMHOLE %s %.1f s"), *JumpTarget.ToString().ToUpper(), FMath::Max(0.0f, JumpChargeSeconds - JumpTimer)));
	}
	if (FlashSeconds > 0.0f && !FlashText.IsEmpty()) { Warn.Add(FlashText); }
	if (const IAVOrbitalNavigation* Nav = GetNavigation())
	{
		const FAVOrbitalState& O = Nav->GetOrbitalState();
		if (O.bRadioBlackout) { Warn.Add(TEXT("BLACKOUT")); }
		if (O.bCruise) { Warn.Add(FString::Printf(TEXT("CRUISE %.3g km/s"), O.CruiseSpeed / 1000.0)); }
		if (O.Warp > 1.0 || O.RequestedWarp > 1.0) { Warn.Add(FString::Printf(TEXT("WARP %gx%s"), O.Warp, O.bOnRails ? TEXT(" RAILS") : TEXT(""))); }
		if (!O.NavTarget.IsNone()) { Warn.Add(FString::Printf(TEXT("NAV %s"), *O.NavTarget.ToString())); }
	}
	if (const UAVCockpitControlComponent* F = FocusedControl.Get())
	{
		Warn.Add(FString::Printf(TEXT("[LMB] %s"), *UAVCockpitControlComponent::DescribeControl(F->Control).ToString()));
	}
	FString Text;
	for (int32 I = 0; I < Warn.Num(); ++I)
	{
		Text += Warn[I];
		Text += (I % 2 == 1) ? TEXT("<br>") : TEXT("   ");
	}
	Annunciator->SetText(FText::FromString(Text));
	Annunciator->SetTextRenderColor(H.Warning() || St.Phase == AV::Saucer::SaucerPhase::Destroyed ? FColor(255, 60, 40) : FColor(255, 200, 60));

	for (UAVCockpitControlComponent* Ctl : CockpitControls)
	{
		switch (Ctl->Control)
		{
		case EAVCockpitControl::GearLever: Ctl->SetVisualState(C.bLegsDown, C.bLegsDown ? 0.0f : 1.0f); break;
		case EAVCockpitControl::EngineMaster: Ctl->SetVisualState(C.bDriveOn, C.bDriveOn ? 1.0f : 0.0f); break;
		case EAVCockpitControl::AssistMode: Ctl->SetVisualState(C.Assist != AV::Saucer::SaucerAssist::Direct, static_cast<float>(C.Assist) * 0.5f); break;
		case EAVCockpitControl::Shield: Ctl->SetVisualState(H.bShieldActive, C.bShield ? 1.0f : 0.0f); break;
		case EAVCockpitControl::LandingLight: Ctl->SetVisualState(bLights, bLights ? 1.0f : 0.0f); break;
		default: break;
		}
	}
}

void AAVSaucer::Repair()
{
	SaucerMovement->Repair();
	Soot01 = 0.0f;
}

void AAVSaucer::Refit()
{
	// The tallest trees reach about 40 m, and only the nearest have collision to look for.
	constexpr double OverLand = 50.0, OverWater = 15.0; // m
	SaucerMovement->Refit(OverLand, OverWater);
	Soot01 = 0.0f;
	Flash(TEXT("NEW HULL - STATION, HOLDING"), 5.0f);
}

bool AAVSaucer::RefuseAsWreck()
{
	if (!IsWrecked())
	{
		return false;
	}
	Flash(TEXT("NO DRIVE: HULL LOST - PRESS Z FOR A NEW ONE"), 5.0f);
	return true;
}

void AAVSaucer::WatchHull()
{
	const AV::Saucer::SaucerState& St = SaucerMovement->GetState();
	const AV::Saucer::HullState& H = St.Hull;
	auto Describe = [&St, &H]()
	{
		return FString::Printf(TEXT("load %.2f, dynamic pressure %.2f, heat %.2f, pressure %.2f of the limits, %.0f m/s through the air (Mach %.2f)"),
			H.LoadStress, H.QbarStress, H.ThermalStress, H.PressureStress, St.Air.TrueAirspeed, St.Air.Mach);
	};
	// What wears it most, so the pilot knows what to do about it.
	auto Cure = [&H]() -> const TCHAR*
	{
		const double Max = H.MaxStress();
		return Max <= 1.0 ? TEXT("") : Max == H.PressureStress ? TEXT(" - CLIMB") : Max == H.ThermalStress ? TEXT(" - SHIELD (H), GET OUT OF THE HEAT") : TEXT(" - SLOW DOWN");
	};
	if (IsWrecked())
	{
		if (!bHullLossTold)
		{
			bHullLossTold = true;
			UE_LOG(LogAVFlight, Warning, TEXT("%s: hull lost (%s): %s."), *GetName(), UTF8_TO_TCHAR(AV::Saucer::FailureName(H.Failure)), *Describe());
		}
		return;
	}
	bHullLossTold = false;
	if (H.Integrity < NextHullWarning)
	{
		Flash(FString::Printf(TEXT("HULL %.0f %%%s"), H.Integrity * 100.0, Cure()), 4.0f);
		UE_LOG(LogAVFlight, Warning, TEXT("%s: hull at %.0f %%: %s."), *GetName(), H.Integrity * 100.0, *Describe());
		while (NextHullWarning > 0.0 && H.Integrity < NextHullWarning)
		{
			NextHullWarning -= 0.25;
		}
	}
	else if (H.Integrity > 0.99)
	{
		NextHullWarning = 0.75;
	}
	// The first word comes with the first load past a limit, while the hull is still whole.
	if (H.MaxStress() > 1.05 && !bOverLimitTold)
	{
		bOverLimitTold = true;
		Flash(FString::Printf(TEXT("HULL OVER ITS LIMIT%s"), Cure()), 4.0f);
	}
	else if (H.MaxStress() < 0.9)
	{
		bOverLimitTold = false;
	}
}

void AAVSaucer::CollectOverlay(TArray<FString>& Lines) const
{
	const AV::Saucer::SaucerState& St = SaucerMovement->GetState();
	const AV::Saucer::HullState& H = St.Hull;
	const FAVCockpitState& CS = CockpitState;
	Lines.Add(FString::Printf(TEXT("Saucer %s: %s%s  %s  GS %.1f  TAS %.1f m/s  ALT %.0f  AGL %.0f  V/S %+.1f  lift %.0f%%  %.1fg  legs %d%s"),
		*GetName(), SaucerPhaseName(St.Phase), Occupant.IsValid() ? TEXT(" (piloted)") : TEXT(""),
		SaucerAssistName(SaucerMovement->GetControls().Assist), CS.GroundSpeed, CS.TrueAirspeed, CS.AltitudeASL, CS.AltitudeAGL,
		CS.VerticalSpeed, St.LiftSpool * 100.0, St.Air.LoadFactor, St.LegsOnGround, St.bHullContact ? TEXT(" +hull") : TEXT("")));
	Lines.Add(FString::Printf(TEXT("  P %.2f bar  T %.0f K  rho %.3f  hull %.0f%% (p %.0f%% t %.0f%% q %.0f%% n %.0f%%)  skin %.0f K  shield %.0f%%%s  %s"),
		St.Air.Pressure / 1.0e5, St.Air.Temperature, St.Air.Density, H.Integrity * 100.0, H.PressureStress * 100.0,
		H.ThermalStress * 100.0, H.QbarStress * 100.0, H.LoadStress * 100.0, H.SkinTemperature, CS.Fuel01 * 100.0f,
		H.bShieldActive ? TEXT(" ON") : TEXT(""), UTF8_TO_TCHAR(AV::Saucer::FailureName(H.Failure))));
	const AV::Saucer::SaucerControls& C = SaucerMovement->GetControls();
	if (C.Assist == AV::Saucer::SaucerAssist::Vector || IsJumping())
	{
		Lines.Add(FString::Printf(TEXT("  VECTOR set %.2f m/s (%s) flown %.2f cap %.0f m/s %s%s  field %.1f m/s^2%s  jump %s"),
			C.TargetSpeed, *SaucerKmh(C.TargetSpeed), St.CommandedSpeed, St.SpeedCap, UTF8_TO_TCHAR(AV::Saucer::SpeedLimitName(St.SpeedCapReason)),
			C.bEnvelope ? TEXT("") : TEXT(" (protection off)"), St.FieldAccel.Length(), St.bPositionHold ? TEXT("  HOLD") : TEXT(""),
			JumpPhase == EAVSaucerJumpPhase::Charging ? *FString::Printf(TEXT("charging %.1f s -> %s"), JumpTimer, *JumpTarget.ToString())
				: (JumpPhase == EAVSaucerJumpPhase::Transit ? (bJumpTeleported ? TEXT("in the tunnel (through)") : TEXT("in the tunnel"))
				: (JumpPhase == EAVSaucerJumpPhase::Arrival ? TEXT("arriving") : TEXT("ready")))));
	}
	if (Occupant.IsValid())
	{
		// Playtest: after a 40 km dive, V showed only sky. Say where the view really is.
		const UCameraComponent* Cam = bChaseCamera ? ChaseCamera.Get() : PilotCamera.Get();
		const APlayerController* PC = Cast<APlayerController>(GetController());
		const AActor* ViewTarget = PC ? PC->GetViewTarget() : nullptr;
		const FVector CamLoc = PC && PC->PlayerCameraManager ? PC->PlayerCameraManager->GetCameraLocation() : FVector::ZeroVector;
		Lines.Add(FString::Printf(TEXT("  view %s (cam %s)  head yaw %+.0f pitch %+.0f  view target %s  camera %.1f m from hull  hull %s%s"),
			bChaseCamera ? TEXT("CHASE") : TEXT("COCKPIT"), Cam && Cam->IsActive() ? TEXT("active") : TEXT("INACTIVE"),
			HeadYaw, HeadPitch, ViewTarget == this ? TEXT("saucer") : (ViewTarget ? *ViewTarget->GetName() : TEXT("none")),
			PC ? FVector::Dist(CamLoc, HullMesh->GetComponentLocation()) / SaucerUUPerMetre : -1.0,
			HullMesh->IsVisible() ? TEXT("visible") : TEXT("HIDDEN"), HullMesh->WasRecentlyRendered(0.5f) ? TEXT(" rendered") : TEXT(" NOT RENDERED")));
	}
}

#undef LOCTEXT_NAMESPACE
