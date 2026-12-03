// Copyright AetherVoxel. All rights reserved.

#include "Services/AVServiceRegistry.h"
#include "Events/AVEventBus.h"
#include "Events/AVCoreEvents.h"
#include "AVCoreModule.h"
#include "Engine/World.h"
#include "Engine/Engine.h"

void UAVServiceRegistry::RegisterRaw(UClass* Interface, UObject* Implementation, FName Key, int32 Priority)
{
	check(IsInGameThread());
	TArray<FEntry>& List = Entries.FindOrAdd(TObjectKey<UClass>(Interface));
	List.RemoveAll([&](const FEntry& E) { return !E.Object.IsValid() || (E.Object.Get() == Implementation && E.Key == Key); });
	List.Add({Implementation, Key, Priority});
	// Stable sort keeps registration order among equal priorities.
	List.StableSort([](const FEntry& A, const FEntry& B) { return A.Priority > B.Priority; });
	UE_LOG(LogAetherVoxel, Verbose, TEXT("Service %s[%s] <- %s (priority %d)"), *Interface->GetName(), *Key.ToString(), *GetNameSafe(Implementation), Priority);
	Broadcast(Interface, Key, true);
}

void UAVServiceRegistry::UnregisterRaw(UClass* Interface, UObject* Implementation, FName Key)
{
	check(IsInGameThread());
	if (TArray<FEntry>* List = Entries.Find(TObjectKey<UClass>(Interface)))
	{
		const int32 Removed = List->RemoveAll([&](const FEntry& E) { return E.Object.Get() == Implementation && E.Key == Key; });
		if (Removed > 0)
		{
			Broadcast(Interface, Key, false);
		}
	}
}

UObject* UAVServiceRegistry::GetRaw(UClass* Interface, FName Key) const
{
	if (const TArray<FEntry>* List = Entries.Find(TObjectKey<UClass>(Interface)))
	{
		for (const FEntry& E : *List)
		{
			if (E.Key == Key)
			{
				if (UObject* O = E.Object.Get())
				{
					return O;
				}
			}
		}
	}
	return nullptr;
}

void UAVServiceRegistry::GetAllRaw(UClass* Interface, TArray<UObject*>& Out) const
{
	if (const TArray<FEntry>* List = Entries.Find(TObjectKey<UClass>(Interface)))
	{
		for (const FEntry& E : *List)
		{
			if (UObject* O = E.Object.Get())
			{
				Out.Add(O);
			}
		}
	}
}

void UAVServiceRegistry::Broadcast(UClass* Interface, FName Key, bool bRegistered)
{
	if (UAVEventBus* Bus = GetWorld() ? GetWorld()->GetSubsystem<UAVEventBus>() : nullptr)
	{
		FAVServiceChangedEvent E;
		E.Interface = Interface;
		E.Key = Key;
		E.bRegistered = bRegistered;
		Bus->Publish(E);
	}
}

UAVServiceRegistry* UAVServiceRegistry::Get(const UObject* WorldContext)
{
	const UWorld* World = GEngine ? GEngine->GetWorldFromContextObject(WorldContext, EGetWorldErrorMode::ReturnNull) : nullptr;
	return World ? World->GetSubsystem<UAVServiceRegistry>() : nullptr;
}
