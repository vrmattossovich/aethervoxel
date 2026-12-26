// Copyright AetherVoxel. All rights reserved.

#include "AVBlowingSnowSubsystem.h"
#include "AVRenderSettings.h"
#include "AVSurfaceTrailSubsystem.h"
#include "AVWeatherSubsystem.h"

#include "AVCoreConversions.h"
#include "AVCoreModule.h"
#include "Debug/AVDebugSubsystem.h"
#include "Frames/AVFrameSubsystem.h"

#include "Camera/PlayerCameraManager.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/World.h"
#include "GameFramework/Pawn.h"
#include "GameFramework/PlayerController.h"
#include "HAL/IConsoleManager.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Materials/MaterialInterface.h"
#include "Materials/MaterialParameterCollection.h"
#include "Materials/MaterialParameterCollectionInstance.h"
#include "ProceduralMeshComponent.h"

namespace SN = AV::Render::Snow;

static TAutoConsoleVariable<bool> CVarBlowingSnow(TEXT("AV.Snow.Blowing"), true,
	TEXT("Loose snow streams over the ground in strong wind."));
static TAutoConsoleVariable<float> CVarBlowingForce(TEXT("AV.Snow.ForceBlowing"), -1.0f,
	TEXT("Debug: amount of drifting snow, 0..1 (-1 = from snow, wind and temperature)."));

namespace
{
	constexpr float BandRadiusM[4] = {3.5f, 8.0f, 18.0f, 40.0f};
	constexpr float BandBottomM = -0.4f, BandTopM = 2.5f;
	constexpr float MaxCameraHeightM = 9.0f; // higher up the bands would show as rings; the ground streaks go on
	constexpr int32 SamplesPerFrame = 4;
	constexpr double MaxStepM = 14.0;        // ground further above or below the camera than this is not followed

	/** Upright bands. UV0 = azimuth from +X (rad), height over the ground (m); UV1 = ring, radius (m). */
	void BuildBands(TArray<FVector>& V, TArray<int32>& T, TArray<FVector>& N, TArray<FVector2D>& UV0, TArray<FVector2D>& UV1)
	{
		constexpr int32 Segments = 48;
		for (int32 R = 0; R < 4; ++R)
		{
			const int32 Base = V.Num();
			for (int32 S = 0; S <= Segments; ++S)
			{
				const double A = double(S) / Segments * UE_DOUBLE_TWO_PI;
				const FVector Dir(FMath::Cos(A), FMath::Sin(A), 0.0);
				for (int32 K = 0; K < 2; ++K)
				{
					const float H = K == 0 ? BandBottomM : BandTopM;
					V.Add((Dir * BandRadiusM[R] + FVector(0.0, 0.0, H)) * AV::MetresToUU);
					N.Add(-Dir);
					UV0.Add(FVector2D(A, H));
					UV1.Add(FVector2D(R, BandRadiusM[R]));
				}
			}
			for (int32 S = 0; S < Segments; ++S)
			{
				const int32 A0 = Base + 2 * S, A1 = A0 + 1, B0 = A0 + 2, B1 = A0 + 3;
				T.Append({A0, B0, A1, A1, B0, B1});
			}
		}
	}
} // namespace

bool UAVBlowingSnowSubsystem::DoesSupportWorldType(const EWorldType::Type WorldType) const
{
	return WorldType == EWorldType::Game || WorldType == EWorldType::PIE;
}

TStatId UAVBlowingSnowSubsystem::GetStatId() const
{
	RETURN_QUICK_DECLARE_CYCLE_STAT(UAVBlowingSnowSubsystem, STATGROUP_Tickables);
}

void UAVBlowingSnowSubsystem::Initialize(FSubsystemCollectionBase& Collection)
{
	Super::Initialize(Collection);
	Collection.InitializeDependency<UAVFrameSubsystem>();
	Collection.InitializeDependency<UAVDebugSubsystem>();
	Collection.InitializeDependency<UAVWeatherSubsystem>();
	Collection.InitializeDependency<UAVSurfaceTrailSubsystem>();
}

void UAVBlowingSnowSubsystem::OnWorldBeginPlay(UWorld& InWorld)
{
	Super::OnWorldBeginPlay(InWorld);
	const UAVRenderSettings* Settings = GetDefault<UAVRenderSettings>();
	Parameters = Settings ? Settings->SkyParameters.LoadSynchronous() : nullptr;
	if (UAVDebugSubsystem* Debug = InWorld.GetSubsystem<UAVDebugSubsystem>())
	{
		OverlayHandle = Debug->OnCollectOverlayLines.AddUObject(this, &UAVBlowingSnowSubsystem::CollectOverlay);
	}
}

void UAVBlowingSnowSubsystem::Deinitialize()
{
	if (UWorld* World = GetWorld())
	{
		if (UAVDebugSubsystem* Debug = World->GetSubsystem<UAVDebugSubsystem>())
		{
			Debug->OnCollectOverlayLines.Remove(OverlayHandle);
		}
	}
	Super::Deinitialize();
}

bool UAVBlowingSnowSubsystem::EnsureActor()
{
	if (Actor)
	{
		return Material != nullptr;
	}
	if (bMaterialMissing)
	{
		return false;
	}
	UMaterialInterface* M = GetDefault<UAVRenderSettings>()->BlowingSnowMaterial.LoadSynchronous();
	if (!M)
	{
		bMaterialMissing = true;
		UE_LOG(LogAetherVoxel, Warning, TEXT("AVRender: no blowing snow material (%s). Run Tools/Editor/av_setup_sky.py."),
			*GetDefault<UAVRenderSettings>()->BlowingSnowMaterial.ToString());
		return false;
	}
	FActorSpawnParameters SP;
	SP.Name = TEXT("AV_BlowingSnow");
	SP.ObjectFlags |= RF_Transient;
	Actor = GetWorld()->SpawnActor<AActor>(AActor::StaticClass(), FTransform::Identity, SP);
	if (!Actor)
	{
		return false;
	}
	Mesh = NewObject<UProceduralMeshComponent>(Actor, TEXT("Bands"));
	Actor->SetRootComponent(Mesh);
	Mesh->SetMobility(EComponentMobility::Movable);
	Mesh->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	Mesh->SetCastShadow(false);
	Mesh->bVisibleInRayTracing = false;
	Mesh->bAffectDistanceFieldLighting = false;
	Mesh->SetTranslucentSortPriority(9); // under falling snow
	Mesh->SetBoundsScale(1.6f);          // the material moves the bands up and down
	TArray<FVector> V, N;
	TArray<int32> T;
	TArray<FVector2D> UV0, UV1;
	BuildBands(V, T, N, UV0, UV1);
	Mesh->CreateMeshSection_LinearColor(0, V, T, N, UV0, UV1, {}, {}, {}, {}, false);
	Mesh->RegisterComponent();
	Material = UMaterialInstanceDynamic::Create(M, this);
	Mesh->SetMaterial(0, Material);
	return true;
}

void UAVBlowingSnowSubsystem::Hide()
{
	if (Actor && !Actor->IsHidden())
	{
		Actor->SetActorHiddenInGame(true);
	}
	bGroundKnown = false;
}

void UAVBlowingSnowSubsystem::SampleGround(const FVector& Camera, const FVector& Up, const FVector& Downwind, const FVector& Across, double CameraRadius, float DeltaTime)
{
	const UAVWeatherSubsystem* Weather = GetWorld()->GetSubsystem<UAVWeatherSubsystem>();
	const APlayerController* PC = GetWorld()->GetFirstPlayerController();
	const double Below = -double(Weather->GetLocal().HeightAboveGroundM);
	constexpr int32 Total = NumRings * SN::RingSamples;
	const int32 Count = bGroundKnown ? SamplesPerFrame : Total; // the first time all at once: no band may start in mid-air
	FCollisionQueryParams Params(SCENE_QUERY_STAT(AVBlowingSnow), false, PC ? PC->GetPawn() : nullptr);
	for (int32 I = 0; I < Count; ++I)
	{
		const int32 K = NextSample;
		NextSample = (NextSample + 1) % Total;
		const int32 Ring = K % NumRings, Step = K / NumRings;
		const double A = double(Step) / SN::RingSamples * UE_DOUBLE_TWO_PI;
		const FVector At = Camera + (Downwind * FMath::Cos(A) + Across * FMath::Sin(A)) * (double(BandRadiusM[Ring]) * AV::MetresToUU);
		double& Height = Heights[Ring][Step];
		FHitResult Hit;
		const bool bHit = GetWorld()->LineTraceSingleByChannel(Hit, At + Up * (MaxStepM * AV::MetresToUU), At - Up * ((MaxStepM + MaxCameraHeightM) * AV::MetresToUU), ECC_WorldStatic, Params);
		const UPrimitiveComponent* C = bHit ? Hit.GetComponent() : nullptr;
		if (C && !C->IsA<UStaticMeshComponent>() && !Cast<APawn>(C->GetOwner()))
		{
			Height = CameraRadius + ((Hit.ImpactPoint - Camera) | Up) * AV::UUToMetres;
		}
		else if (!bGroundKnown)
		{
			Height = CameraRadius + Below; // a tree, a rock or no collision yet: level with the ground under the camera
		}
	}
	const double Ease = bGroundKnown ? 1.0 - FMath::Exp(-double(DeltaTime) / 0.12) : 1.0;
	for (int32 Ring = 0; Ring < NumRings; ++Ring)
	{
		Profiles[Ring].Toward(SN::FitRing(Heights[Ring]), Ease);
	}
	bGroundKnown = true;
}

void UAVBlowingSnowSubsystem::WriteParameters(const FVector& Downwind, double WindMs) const
{
	UMaterialParameterCollectionInstance* I = Parameters ? GetWorld()->GetParameterCollectionInstance(Parameters) : nullptr;
	if (I)
	{
		I->SetVectorParameterValue(TEXT("SnowWind"), FLinearColor(float(Downwind.X), float(Downwind.Y), float(Downwind.Z), Amount > 0.01f ? Amount : 0.0f));
		I->SetVectorParameterValue(TEXT("SnowStream"), FLinearColor(float(StreamAlong), float(StreamAcross), float(SN::DriftHeight(Amount)), float(SN::DriftSpeed(WindMs))));
	}
}

void UAVBlowingSnowSubsystem::Tick(float DeltaTime)
{
	Super::Tick(DeltaTime);
	UWorld* World = GetWorld();
	const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(this);
	const UAVWeatherSubsystem* Weather = World ? World->GetSubsystem<UAVWeatherSubsystem>() : nullptr;
	const APlayerController* PC = World ? World->GetFirstPlayerController() : nullptr;
	if (!Frames || !Weather || !PC || !PC->PlayerCameraManager)
	{
		return;
	}
	const FVector Camera = PC->PlayerCameraManager->GetCameraLocation();
	const AV::DVec3 Cam = Frames->EngineToFrameLocal(Camera);
	const FVector Up = AV::ToFVector(Cam.Normalized()); // away from the planet's centre
	const FAVLocalWeather& L = Weather->GetLocal();
	if (Frames->GetActiveFrameId() != Body)
	{
		Body = Frames->GetActiveFrameId();
		bHaveCamera = bGroundKnown = false;
		Amount = SnowDepth = 0.0f;
	}

	FVector Wind = L.WindEngine * AV::UUToMetres;
	Wind -= Up * (Wind | Up);
	const double WindMs = Wind.Size();
	const FVector Downwind = WindMs > 0.1 ? Wind / WindMs : FVector::CrossProduct(Up, FMath::Abs(Up.X) < 0.7 ? FVector::ForwardVector : FVector::RightVector).GetSafeNormal();
	const FVector Across = FVector::CrossProduct(Up, Downwind);

	const double Now = World->GetTimeSeconds();
	if (Now >= NextGroundCheck)
	{
		NextGroundCheck = Now + 0.5;
		const UAVSurfaceTrailSubsystem* Trails = World->GetSubsystem<UAVSurfaceTrailSubsystem>();
		const FVector Ground = Camera - Up * (double(L.HeightAboveGroundM) * AV::MetresToUU);
		SnowDepth = FMath::Max(Trails ? Trails->QueryGround(Ground).SnowDepthM : 0.0f, L.SnowCover * float(SN::FullCoverDepth));
	}
	const double Density = Weather->HasAtmosphere() ? Weather->GetAtmosphereInfo().SeaLevelDensity / 1.225 : 0.0;
	double Target = SN::DriftAmount(SnowDepth, WindMs, Density, L.GroundTemperatureC);
	const float Forced = CVarBlowingForce.GetValueOnGameThread();
	Target = Forced >= 0.0f ? FMath::Min(double(Forced), 1.0) : Target;
	if (!CVarBlowingSnow.GetValueOnGameThread() || L.bUnderCover || !Weather->HasAtmosphere())
	{
		Target = 0.0;
	}
	Amount += (float(Target) - Amount) * (1.0f - FMath::Exp(-DeltaTime / 1.5f));

	if (bHaveCamera)
	{
		const FVector Moved = AV::ToFVector(Cam - LastCamera);
		StreamAlong = SN::WrapStream(StreamAlong + (Moved | Downwind) - SN::DriftSpeed(WindMs) * DeltaTime);
		StreamAcross = SN::WrapStream(StreamAcross + (Moved | Across));
	}
	LastCamera = Cam;
	bHaveCamera = true;
	WriteParameters(Downwind, WindMs);

	if (Amount <= 0.01f || L.HeightAboveGroundM > MaxCameraHeightM || !EnsureActor())
	{
		Hide();
		return;
	}
	const double CameraRadius = Cam.Length();
	SampleGround(Camera, Up, Downwind, Across, CameraRadius, DeltaTime);
	Actor->SetActorHiddenInGame(false);
	Actor->SetActorLocationAndRotation(Camera, FRotationMatrix::MakeFromXZ(Downwind, Up).ToQuat());
	static const TCHAR* NamesA[NumRings] = {TEXT("RingA0"), TEXT("RingA1"), TEXT("RingA2"), TEXT("RingA3")};
	static const TCHAR* NamesB[NumRings] = {TEXT("RingB0"), TEXT("RingB1"), TEXT("RingB2"), TEXT("RingB3")};
	for (int32 R = 0; R < NumRings; ++R)
	{
		const SN::RingProfile& P = Profiles[R];
		Material->SetVectorParameterValue(NamesA[R], FLinearColor(float(P.A0 - CameraRadius), float(P.A1), float(P.B1), float(P.A2)));
		Material->SetVectorParameterValue(NamesB[R], FLinearColor(float(P.B2), 0.0f, 0.0f, 0.0f));
	}
	Material->SetVectorParameterValue(TEXT("UpAxis"), FLinearColor(float(Up.X), float(Up.Y), float(Up.Z), 0.0f));
	// Thin the bands out before the height at which they are switched off.
	const float Low = 1.0f - FMath::SmoothStep(MaxCameraHeightM - 4.0f, MaxCameraHeightM, L.HeightAboveGroundM);
	Material->SetScalarParameterValue(TEXT("Shade"), Weather->GetParticleShade());
	Material->SetScalarParameterValue(TEXT("Low"), Low);
}

void UAVBlowingSnowSubsystem::CollectOverlay(TArray<FString>& Lines) const
{
	if (Amount > 0.01f || SnowDepth > 0.01f)
	{
		Lines.Add(FString::Printf(TEXT("snow      %.0f cm loose under the camera  drifting %.2f  layer %.0f cm"), SnowDepth * 100.0f, Amount, SN::DriftHeight(Amount) * 100.0));
	}
}
