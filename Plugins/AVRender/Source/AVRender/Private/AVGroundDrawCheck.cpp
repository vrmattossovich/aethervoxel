// Copyright AetherVoxel. All rights reserved.
//
// AV.Ground.DrawCheck: is the ground the player stands on really drawn?
//
// Collision, the terrain counters and the unit tests all passed while the fine ground around the player had no depth
// and the sea showed in its place (PR 49). This asks the picture instead: a small depth capture straight down from
// the eye, of the terrain alone, compared with where the terrain's collision says the ground is. A pixel whose depth
// lies well behind the ground, or has none, is a hole.
//
// A test tool: it does nothing until the command runs, and reading the picture back stalls the GPU while it does.

#include "AVCoreConversions.h"
#include "AVCoreModule.h"
#include "Camera/PlayerCameraManager.h"
#include "Components/PrimitiveComponent.h"
#include "Components/SceneCaptureComponent2D.h"
#include "Containers/Ticker.h"
#include "Engine/TextureRenderTarget2D.h"
#include "Engine/World.h"
#include "Frames/AVFrameSubsystem.h"
#include "GameFramework/Actor.h"
#include "GameFramework/Pawn.h"
#include "GameFramework/PlayerController.h"
#include "HAL/IConsoleManager.h"
#include "TextureResource.h"
#include "UObject/StrongObjectPtr.h"

namespace AVGroundDrawCheck
{
	constexpr int32 Size = 48;            // pixels
	constexpr int32 Stride = 6;           // one sample every so many pixels
	constexpr float FovDegrees = 100.0f;  // about 2 m around the feet from eye height
	constexpr double ReachCm = 2000.0;    // ground further below has no collision to compare with
	constexpr double ToleranceCm = 75.0;  // prints, berms and rounding move the fine ground against the collision
	constexpr int32 MinSamples = 8;

	struct FCheck
	{
		TWeakObjectPtr<UWorld> World;
		TWeakObjectPtr<AActor> Rig;
		TWeakObjectPtr<USceneCaptureComponent2D> Capture;
		TStrongObjectPtr<UTextureRenderTarget2D> Target;
		FTSTicker::FDelegateHandle Handle;
		double Remaining = 0.0;
		int32 Checked = 0;
		int32 Bad = 0;
		int32 Skipped = 0;

		void Start(UWorld* InWorld, double Seconds)
		{
			Stop();
			World = InWorld;
			Remaining = Seconds;
			Checked = Bad = Skipped = 0;
			FActorSpawnParameters Spawn;
			Spawn.ObjectFlags |= RF_Transient;
			AActor* A = InWorld->SpawnActor<AActor>(Spawn);
			UTextureRenderTarget2D* T = NewObject<UTextureRenderTarget2D>(GetTransientPackage());
			if (!A || !T)
			{
				return;
			}
			T->RenderTargetFormat = RTF_RGBA16f;
			T->ClearColor = FLinearColor::Black;
			T->InitAutoFormat(Size, Size);
			T->UpdateResourceImmediate(true);
			USceneCaptureComponent2D* C = NewObject<USceneCaptureComponent2D>(A);
			C->TextureTarget = T;
			C->CaptureSource = ESceneCaptureSource::SCS_SceneDepth;
			C->PrimitiveRenderMode = ESceneCapturePrimitiveRenderMode::PRM_UseShowOnlyList;
			C->FOVAngle = FovDegrees;
			C->bCaptureEveryFrame = false;
			C->bCaptureOnMovement = false;
			C->bAlwaysPersistRenderingState = true; // like the player's own view
			A->SetRootComponent(C);
			C->RegisterComponent();
			Rig = A;
			Capture = C;
			Target.Reset(T);
			Handle = FTSTicker::GetCoreTicker().AddTicker(FTickerDelegate::CreateLambda([this](float Dt) { return Tick(Dt); }));
		}

		void Stop()
		{
			if (Handle.IsValid())
			{
				FTSTicker::GetCoreTicker().RemoveTicker(Handle);
				Handle.Reset();
			}
			CleanUp();
		}

		void CleanUp()
		{
			if (AActor* A = Rig.Get())
			{
				A->Destroy();
			}
			Rig.Reset();
			Capture.Reset();
			Target.Reset();
		}

		bool Tick(float Dt)
		{
			if (World.IsValid() && Capture.IsValid())
			{
				Look();
				Remaining -= Dt;
				if (Remaining > 0.0)
				{
					return true;
				}
			}
			if (Checked == 0)
			{
				UE_LOG(LogAetherVoxel, Warning, TEXT("AV.Ground.DrawCheck: nothing checked, no terrain with collision within 20 m below the camera (%d frames)."), Skipped);
			}
			else if (Bad > 0)
			{
				UE_LOG(LogAetherVoxel, Error, TEXT("AV.Ground.DrawCheck: FAIL, the ground was not drawn in %d of %d frames (%d skipped)."), Bad, Checked, Skipped);
			}
			else
			{
				UE_LOG(LogAetherVoxel, Log, TEXT("AV.Ground.DrawCheck: PASS, the ground was drawn in all %d frames (%d skipped)."), Checked, Skipped);
			}
			Handle.Reset();
			CleanUp();
			return false;
		}

		void Look()
		{
			UWorld* W = World.Get();
			const UAVFrameSubsystem* Frames = UAVFrameSubsystem::Get(W);
			const APlayerController* PC = W->GetFirstPlayerController();
			if (!Frames || !PC || !PC->PlayerCameraManager)
			{
				++Skipped;
				return;
			}
			const FVector Eye = PC->PlayerCameraManager->GetCameraLocation();
			const FVector Down = -AV::ToFVector(Frames->EngineToFrameLocal(Eye).Normalized()); // engine axes == frame axes
			const FRotationMatrix Axes(FRotationMatrix::MakeFromX(Down).Rotator());
			const FVector X = Axes.GetScaledAxis(EAxis::X);
			const FVector Y = Axes.GetScaledAxis(EAxis::Y);
			const FVector Z = Axes.GetScaledAxis(EAxis::Z);
			const double Tan = FMath::Tan(FMath::DegreesToRadians(double(FovDegrees) * 0.5));

			struct FSample
			{
				int32 Pixel = 0;
				double Depth = 0.0;
			};
			TArray<FSample> Samples;
			AActor* Terrain = nullptr;
			FCollisionQueryParams Query(SCENE_QUERY_STAT(AVGroundDrawCheck), true, PC->GetPawn());
			for (int32 V = Stride / 2; V < Size; V += Stride)
			{
				for (int32 U = Stride / 2; U < Size; U += Stride)
				{
					const double A = (2.0 * (U + 0.5) / Size - 1.0) * Tan;
					const double B = (1.0 - 2.0 * (V + 0.5) / Size) * Tan;
					FHitResult Hit;
					if (!W->LineTraceSingleByChannel(Hit, Eye, Eye + (X + Y * A + Z * B) * ReachCm, ECC_Visibility, Query))
					{
						continue;
					}
					// By name: AVRender must not depend on AVVoxel. Plants, craft and stones in between are not looked at.
					const UPrimitiveComponent* C = Hit.GetComponent();
					if (C && C->GetClass()->GetFName() == FName(TEXT("AVTerrainMeshComponent")))
					{
						Terrain = C->GetOwner();
						Samples.Add(FSample{V * Size + U, FVector::DotProduct(Hit.ImpactPoint - Eye, X)});
					}
				}
			}
			if (!Terrain || Samples.Num() < MinSamples)
			{
				++Skipped;
				return;
			}
			USceneCaptureComponent2D* C = Capture.Get();
			C->ShowOnlyActors.Reset();
			C->ShowOnlyActors.Add(Terrain);
			C->SetWorldLocationAndRotation(Eye, Axes.Rotator());
			C->CaptureScene();
			TArray<FLinearColor> Pixels;
			FTextureRenderTargetResource* Resource = Target->GameThread_GetRenderTargetResource();
			if (!Resource || !Resource->ReadLinearColorPixels(Pixels, FReadSurfaceDataFlags(RCM_MinMax)) || Pixels.Num() != Size * Size)
			{
				++Skipped;
				return;
			}
			int32 Holes = 0;
			double Expected = 0.0;
			double Seen = 0.0;
			for (const FSample& S : Samples)
			{
				const double D = Pixels[S.Pixel].R;
				if (!FMath::IsFinite(D) || D <= 0.0 || D > S.Depth + ToleranceCm)
				{
					++Holes;
					Expected = S.Depth;
					Seen = D;
				}
			}
			++Checked;
			// A sample or two at the edge of a rock step may differ honestly.
			if (Holes * 10 > Samples.Num())
			{
				if (++Bad <= 10)
				{
					UE_LOG(LogAetherVoxel, Warning, TEXT("AV.Ground.DrawCheck: frame %llu, %d of %d samples see no ground (one expects it at %.0f cm, the picture has %.0f)."),
						(unsigned long long)GFrameCounter, Holes, Samples.Num(), Expected, Seen);
				}
			}
		}
	};

	static FCheck GCheck;

	static FAutoConsoleCommandWithWorldAndArgs GCommand(
		TEXT("AV.Ground.DrawCheck"),
		TEXT("AV.Ground.DrawCheck [Seconds=0] — compare the drawn depth under the camera with the terrain's collision, once or every frame for a while; logs PASS or FAIL."),
		FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World)
		{
			if (World)
			{
				GCheck.Start(World, Args.Num() > 0 ? FCString::Atod(*Args[0]) : 0.0);
			}
		}));
}
