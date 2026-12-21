// Copyright AetherVoxel. All rights reserved.

#include "Render/AVGasGiantLookSubsystem.h"
#include "AVCoreModule.h"
#include "Contracts/AVPlanetSurface.h"
#include "Services/AVServiceRegistry.h"
#include "Engine/Texture2D.h"
#include "Engine/World.h"
#include "HAL/IConsoleManager.h"
#include "Async/ParallelFor.h"
#include "TextureResource.h"
#include "UObject/Package.h"

static TAutoConsoleVariable<int32> CVarGasGiantMapSize(
	TEXT("AV.GasGiant.MapSize"), 4096,
	TEXT("Width of a gas giant's cloud-top albedo map (height is half). 1024..8192; AV.GasGiant.Rebake to apply."));

static FAutoConsoleCommandWithWorld GAVGasGiantRebakeCmd(
	TEXT("AV.GasGiant.Rebake"),
	TEXT("Drop every gas-giant albedo map; they rebake on the next ask (after changing AV.GasGiant.MapSize)."),
	FConsoleCommandWithWorldDelegate::CreateLambda([](UWorld* World)
	{
		if (UAVGasGiantLookSubsystem* S = World ? World->GetSubsystem<UAVGasGiantLookSubsystem>() : nullptr)
		{
			S->Rebake();
		}
	}));

namespace
{
	constexpr int32 PreviewWidth = 1024;
}

bool UAVGasGiantLookSubsystem::DoesSupportWorldType(const EWorldType::Type WorldType) const
{
	return WorldType == EWorldType::Game || WorldType == EWorldType::PIE;
}

UAVGasGiantLookSubsystem* UAVGasGiantLookSubsystem::Get(const UObject* WorldContext)
{
	const UWorld* World = WorldContext ? WorldContext->GetWorld() : nullptr;
	return World ? World->GetSubsystem<UAVGasGiantLookSubsystem>() : nullptr;
}

void UAVGasGiantLookSubsystem::Deinitialize()
{
	// Workers only touch their own copies of the look; waiting keeps shutdown deterministic.
	for (TPair<FName, FEntry>& P : Entries)
	{
		if (P.Value.Task.IsValid())
		{
			P.Value.Task.Wait();
		}
	}
	Entries.Reset();
	Maps.Reset();
	Super::Deinitialize();
}

void UAVGasGiantLookSubsystem::Rebake()
{
	for (TPair<FName, FEntry>& P : Entries)
	{
		if (P.Value.Task.IsValid())
		{
			P.Value.Task.Wait();
		}
	}
	Entries.Reset();
	Maps.Reset();
	UE_LOG(LogAetherVoxel, Display, TEXT("AV.GasGiant: maps dropped; they rebake at %d px."), CVarGasGiantMapSize.GetValueOnGameThread());
}

UAVGasGiantLookSubsystem::FEntry& UAVGasGiantLookSubsystem::Resolve(FName BodyId)
{
	FEntry& E = Entries.FindOrAdd(BodyId);
	if (E.bResolved)
	{
		return E;
	}
	const UAVServiceRegistry* Registry = UAVServiceRegistry::Get(this);
	const IAVPlanetSurface* S = Registry ? Registry->Get<IAVPlanetSurface>(BodyId) : nullptr;
	if (!S)
	{
		return E; // planet data not registered yet: try again on the next ask
	}
	E.bResolved = true;
	FAVAtmosphereInfo Atm;
	E.bGas = !S->HasSolidSurface() && S->GetAtmosphere(Atm);
	if (!E.bGas)
	{
		return E;
	}
	std::vector<AV::GasGiant::Rgb> Palette;
	for (const FLinearColor& C : Atm.BandColors)
	{
		Palette.push_back({C.R, C.G, C.B});
	}
	const AV::GasGiant::Params P = AV::GasGiant::MakeParams(Atm, BodyId);
	E.Look = MakeShared<AV::GasGiant::Look, ESPMode::ThreadSafe>(
		AV::GasGiant::MakeLook(P, Palette, Atm.ScaleHeight, S->GetMeanRadius() + AV::GasGiant::ImpostorDeckHeight));
	UE_LOG(LogAetherVoxel, Log, TEXT("AV.GasGiant: %s look: %d bands, %d vortices, %d palette colours."),
		*BodyId.ToString(), P.JetBands, int32(E.Look->Vortices.size()), Atm.BandColors.Num());
	return E;
}

void UAVGasGiantLookSubsystem::Pump(FName BodyId, FEntry& E)
{
	if (!E.bGas || !E.Look)
	{
		return;
	}
	if (E.bBaking && E.Task.IsCompleted())
	{
		E.bBaking = false;
		const TSharedPtr<FBaked, ESPMode::ThreadSafe> B = E.Task.GetResult();
		E.Task = {};
		if (B && B->Mips.Num() > 0)
		{
			if (UTexture2D* T = MakeTexture(BodyId, *B))
			{
				Maps.Add(BodyId, T);
				++E.Stage;
				E.BakeMs = B->Ms;
				E.MapWidth = B->Width;
				UE_LOG(LogAetherVoxel, Log, TEXT("AV.GasGiant: %s map %dx%d baked in %.0f ms."), *BodyId.ToString(), B->Width, B->Height, B->Ms);
			}
		}
	}
	if (E.bBaking || E.Stage >= 2)
	{
		return;
	}
	const int32 Width = E.Stage == 0 ? PreviewWidth : FMath::Clamp(CVarGasGiantMapSize.GetValueOnGameThread(), 1024, 8192);
	if (E.Stage == 1 && Width <= PreviewWidth)
	{
		E.Stage = 2;
		return;
	}
	TSharedPtr<const AV::GasGiant::Look, ESPMode::ThreadSafe> Look = E.Look;
	E.bBaking = true;
	E.Task = UE::Tasks::Launch(UE_SOURCE_LOCATION, [Look, Width]()
	{
		const double Start = FPlatformTime::Seconds();
		TSharedPtr<FBaked, ESPMode::ThreadSafe> B = MakeShared<FBaked, ESPMode::ThreadSafe>();
		B->Width = Width;
		B->Height = Width / 2;
		TArray<uint8>& Mip0 = B->Mips.AddDefaulted_GetRef();
		Mip0.SetNumUninitialized(B->Width * B->Height * 4);
		constexpr int32 RowsPerJob = 8;
		const int32 Jobs = (B->Height + RowsPerJob - 1) / RowsPerJob;
		ParallelFor(Jobs, [&](int32 J)
		{
			const int32 Y0 = J * RowsPerJob, Y1 = FMath::Min(B->Height, Y0 + RowsPerJob);
			AV::GasGiant::BakeRows(*Look, B->Width, B->Height, Y0, Y1, Mip0.GetData());
		});
		int32 W = B->Width, H = B->Height;
		while (W > 1 || H > 1)
		{
			const int32 DW = FMath::Max(1, W / 2), DH = FMath::Max(1, H / 2);
			TArray<uint8> Next;
			Next.SetNumUninitialized(DW * DH * 4);
			AV::GasGiant::DownsampleRgba8(B->Mips.Last().GetData(), W, H, Next.GetData());
			B->Mips.Add(MoveTemp(Next));
			W = DW;
			H = DH;
		}
		B->Ms = (FPlatformTime::Seconds() - Start) * 1000.0;
		return B;
	}, UE::Tasks::ETaskPriority::BackgroundNormal);
}

UTexture2D* UAVGasGiantLookSubsystem::MakeTexture(FName BodyId, const FBaked& B) const
{
	UTexture2D* T = NewObject<UTexture2D>(GetTransientPackage(), MakeUniqueObjectName(GetTransientPackage(), UTexture2D::StaticClass(),
		*FString::Printf(TEXT("AV_GasGiantMap_%s"), *BodyId.ToString())), RF_Transient);
	FTexturePlatformData* PD = new FTexturePlatformData();
	PD->SizeX = B.Width;
	PD->SizeY = B.Height;
	PD->PixelFormat = PF_R8G8B8A8;
	int32 W = B.Width, H = B.Height;
	for (const TArray<uint8>& Data : B.Mips)
	{
		FTexture2DMipMap* Mip = new FTexture2DMipMap();
		Mip->SizeX = W;
		Mip->SizeY = H;
		Mip->SizeZ = 1;
		Mip->BulkData.Lock(LOCK_READ_WRITE);
		void* Dst = Mip->BulkData.Realloc(Data.Num());
		FMemory::Memcpy(Dst, Data.GetData(), Data.Num());
		Mip->BulkData.Unlock();
		PD->Mips.Add(Mip);
		W = FMath::Max(1, W / 2);
		H = FMath::Max(1, H / 2);
	}
	T->SetPlatformData(PD);
	T->SRGB = true;
	T->Filter = TF_Trilinear;
	T->AddressX = TA_Wrap;
	T->AddressY = TA_Clamp;
	T->NeverStream = true;
	T->LODGroup = TEXTUREGROUP_World;
	T->UpdateResource();
	return T;
}

UTexture2D* UAVGasGiantLookSubsystem::GetMap(FName BodyId)
{
	FEntry& E = Resolve(BodyId);
	Pump(BodyId, E);
	const TObjectPtr<UTexture2D>* T = Maps.Find(BodyId);
	return T ? T->Get() : nullptr;
}

const AV::GasGiant::Look* UAVGasGiantLookSubsystem::GetLook(FName BodyId)
{
	const FEntry& E = Resolve(BodyId);
	return E.bGas ? E.Look.Get() : nullptr;
}

FString UAVGasGiantLookSubsystem::Describe(FName BodyId) const
{
	const FEntry* E = Entries.Find(BodyId);
	if (!E || !E->bGas)
	{
		return TEXT("none");
	}
	return FString::Printf(TEXT("map %d px%s (%.0f ms)"), E->MapWidth, E->bBaking ? TEXT(", baking") : TEXT(""), E->BakeMs);
}
