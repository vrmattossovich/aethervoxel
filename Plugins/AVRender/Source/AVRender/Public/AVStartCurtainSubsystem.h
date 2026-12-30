// Copyright AetherVoxel. All rights reserved.
//
// AVStartCurtainSubsystem.h — the game opens on a finished place.
//
// The first seconds of a world are a bare plain: coarse ground in flat colours, then its textures, then the plants. This
// holds the player's picture black until the fine ground and its plants stand, and fades it in. Picture only: the
// simulation, the streaming and the sound run as always, so nothing waits for it. AV.Render.StartCurtain.
//
// The first start after an update compiles shaders: without them the ground is flat grey and freezes on its way in. The
// curtain waits longer for that (AV.Render.StartCurtainShaders) and says so on the black picture.
//
// Placing the saucer and the rocket takes a frame of 100 to 200 ms each. AVFlight does that once the place stands, and the
// curtain waits for it (AV.Render.StartCurtainCraft; AVCore's UAVStartHoldSubsystem carries the word between the two).

#pragma once

#include "CoreMinimal.h"
#include "Subsystems/WorldSubsystem.h"

#include "AVStartCurtainSubsystem.generated.h"

UCLASS()
class AVRENDER_API UAVStartCurtainSubsystem : public UTickableWorldSubsystem
{
	GENERATED_BODY()

public:
	virtual bool DoesSupportWorldType(const EWorldType::Type WorldType) const override;
	virtual void Deinitialize() override;
	virtual void Tick(float DeltaTime) override;
	virtual bool IsTickable() const override { return !bDone && Super::IsTickable(); }
	virtual TStatId GetStatId() const override;

private:
	bool bDone = false;
	bool bDown = false;
	double StartedAt = 0.0;  // real seconds
	double ReadySince = 0.0; // real seconds the near ground and plants stand since, 0 = not yet
	double CraftSince = 0.0; // real seconds all but the craft is ready since, 0 = not yet
	double LoggedAt = 0.0;   // real seconds
	double NextLook = 0.0;

	/** Compile jobs and pipeline states still on their way. bWait: also asks for the shaders of all loaded materials, until the near place stands. */
	void CountShaders(double Now, bool bWait, bool bStands);
	void ShowNotice(bool bShow);
	int32 Jobs = 0;               // shader compile jobs left (development builds)
	int32 Assets = 0;             // textures and meshes to build (development builds)
	double AssetsMovedAt = 0.0;
	int32 Pipelines = 0;          // pipeline states being built
	double JobsMovedAt = 0.0;     // real seconds either count last changed: a count that is stuck is not waited for
	double PipelinesMovedAt = 0.0;
	double BusyAt = 0.0;          // last time first-start work was under way
	double CompilingSince = 0.0;  // real seconds, 0 = nothing compiles
	double NextAsk = 0.0;
	bool bAskedLast = false;
	TSharedPtr<class SWidget> Notice;
};
