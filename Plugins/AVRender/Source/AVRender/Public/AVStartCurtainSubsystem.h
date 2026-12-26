// Copyright AetherVoxel. All rights reserved.
//
// AVStartCurtainSubsystem.h — the game opens on a finished place.
//
// The first seconds of a world are a bare plain: coarse ground in flat colours, then its textures, then the plants. This
// holds the player's picture black until the fine ground and its plants stand, and fades it in. Picture only: the
// simulation, the streaming and the sound run as always, so nothing waits for it. AV.Render.StartCurtain.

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
	virtual void Tick(float DeltaTime) override;
	virtual bool IsTickable() const override { return !bDone && Super::IsTickable(); }
	virtual TStatId GetStatId() const override;

private:
	bool bDone = false;
	bool bDown = false;
	double StartedAt = 0.0;  // real seconds
	double ReadySince = 0.0; // real seconds the near ground and plants stand since, 0 = not yet
	double LoggedAt = 0.0;   // real seconds
	double NextLook = 0.0;
};
