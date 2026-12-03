// Copyright AetherVoxel. All rights reserved.
//
// UAVServiceRegistry — how plugins find each other's implementations without depending on
// each other. Keyed by contract interface + optional name (e.g. the body id for density).
//
//   Registry->Register<IAVDensitySource>(MyGenerator, TEXT("HomePlanet"), /*Priority*/ 10);
//   IAVDensitySource* Density = Registry->Get<IAVDensitySource>(TEXT("HomePlanet"));
//
// Highest priority wins, so a real implementation (priority >= 0) replaces a WS0 stub
// (priority -100) without either knowing about the other. Entries are weak: a destroyed
// implementation simply disappears.

#pragma once

#include "CoreMinimal.h"
#include "Subsystems/WorldSubsystem.h"
#include "AVServiceRegistry.generated.h"

namespace AV
{
	constexpr int32 StubServicePriority = -100;
	constexpr int32 DefaultServicePriority = 0;
}

UCLASS()
class AVCORE_API UAVServiceRegistry final : public UWorldSubsystem
{
	GENERATED_BODY()

public:
	template <typename TInterface>
	void Register(UObject* Implementation, FName Key = NAME_None, int32 Priority = AV::DefaultServicePriority)
	{
		check(Implementation && Implementation->GetClass()->ImplementsInterface(TInterface::UClassType::StaticClass()));
		RegisterRaw(TInterface::UClassType::StaticClass(), Implementation, Key, Priority);
	}

	template <typename TInterface>
	void Unregister(UObject* Implementation, FName Key = NAME_None)
	{
		UnregisterRaw(TInterface::UClassType::StaticClass(), Implementation, Key);
	}

	template <typename TInterface>
	TInterface* Get(FName Key = NAME_None) const
	{
		return Cast<TInterface>(GetRaw(TInterface::UClassType::StaticClass(), Key));
	}

	/** All live implementations of an interface, any key, highest priority first. */
	template <typename TInterface>
	void GetAll(TArray<TInterface*>& Out) const
	{
		TArray<UObject*> Raw;
		GetAllRaw(TInterface::UClassType::StaticClass(), Raw);
		for (UObject* O : Raw)
		{
			if (TInterface* I = Cast<TInterface>(O))
			{
				Out.Add(I);
			}
		}
	}

	void RegisterRaw(UClass* Interface, UObject* Implementation, FName Key, int32 Priority);
	void UnregisterRaw(UClass* Interface, UObject* Implementation, FName Key);
	UObject* GetRaw(UClass* Interface, FName Key) const;
	void GetAllRaw(UClass* Interface, TArray<UObject*>& Out) const;

	static UAVServiceRegistry* Get(const UObject* WorldContext);

private:
	struct FEntry
	{
		TWeakObjectPtr<UObject> Object;
		FName Key;
		int32 Priority = 0;
	};

	void Broadcast(UClass* Interface, FName Key, bool bRegistered);

	TMap<TObjectKey<UClass>, TArray<FEntry>> Entries;
};
