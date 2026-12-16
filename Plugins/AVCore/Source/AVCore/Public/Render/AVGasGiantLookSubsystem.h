// Copyright AetherVoxel. All rights reserved.
//
// UAVGasGiantLookSubsystem — the one cloud-top albedo map per gas giant, shared by every renderer.
//
// AVOrbital's impostor (the giant from orbit) and AVRender's volumetric cloud deck (the giant up
// close) must show the same belts and storms, or the hand-off between them pops. So the map is
// baked once, here in AVCore (which both depend on), from the body's IAVPlanetSurface atmosphere
// data and AV::GasGiant::MakeLook (Pure/AVGasGiantLook.h):
//   * First ask starts a background bake: a quick 1024 x 512 pass (ready in a fraction of a
//     second), then the full AV.GasGiant.MapSize pass (default 4096 x 2048). GetMap returns the
//     best one finished so far, nullptr until the first is.
//   * Rows bake in parallel; the mip chain is built on the worker too (averaged in linear light),
//     and the texture is created on the game thread: sRGB colour, linear cloud-top height in A,
//     wrapping in longitude, clamped at the poles, never streamed.
//   * Equirectangular: U = longitude from -180 deg, V = latitude from +90 deg, planet-fixed axes
//     (spin axis +Z), exactly AV::GasGiant::MapTexelDirection.
// Rocky bodies (HasSolidSurface) get nullptr. AV.GasGiant.Rebake drops the cache.

#pragma once

#include "CoreMinimal.h"
#include "Subsystems/WorldSubsystem.h"
#include "Tasks/Task.h"
#include "Pure/AVGasGiantLook.h"
#include "AVGasGiantLookSubsystem.generated.h"

class UTexture2D;

UCLASS()
class AVCORE_API UAVGasGiantLookSubsystem final : public UWorldSubsystem
{
	GENERATED_BODY()

public:
	virtual void Deinitialize() override;

	/** The body's albedo map, or nullptr (rocky body, no data yet, or still baking). Game thread. */
	UTexture2D* GetMap(FName BodyId);

	/** The body's look (optics, storms), or nullptr for a rocky / unknown body. Game thread. */
	const AV::GasGiant::Look* GetLook(FName BodyId);

	/** Forget every map (they rebake on the next ask). */
	void Rebake();

	/** Overlay / log line for a body: map size, bake time. */
	FString Describe(FName BodyId) const;

	static UAVGasGiantLookSubsystem* Get(const UObject* WorldContext);

protected:
	virtual bool DoesSupportWorldType(const EWorldType::Type WorldType) const override;

private:
	struct FBaked
	{
		int32 Width = 0;
		int32 Height = 0;
		TArray<TArray<uint8>> Mips;  // RGBA8, mip 0 first
		double Ms = 0.0;
	};

	struct FEntry
	{
		bool bResolved = false;      // looked up the body (bGas valid)
		bool bGas = false;
		TSharedPtr<const AV::GasGiant::Look, ESPMode::ThreadSafe> Look;
		int32 Stage = 0;             // 0 = nothing baked, 1 = preview map, 2 = full map
		bool bBaking = false;
		UE::Tasks::TTask<TSharedPtr<FBaked, ESPMode::ThreadSafe>> Task;
		double BakeMs = 0.0;
		int32 MapWidth = 0;
	};

	FEntry& Resolve(FName BodyId);
	void Pump(FName BodyId, FEntry& E);
	UTexture2D* MakeTexture(FName BodyId, const FBaked& B) const;

	TMap<FName, FEntry> Entries;
	UPROPERTY(Transient) TMap<FName, TObjectPtr<UTexture2D>> Maps;
};
