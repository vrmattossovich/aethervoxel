// Copyright AetherVoxel. All rights reserved.

#include "Events/AVEventBus.h"
#include "Engine/World.h"
#include "Engine/Engine.h"

void UAVEventBus::Unsubscribe(FAVEventHandle& Handle)
{
	check(IsInGameThread());
	if (!Handle.IsValid())
	{
		return;
	}
	if (TArray<FListener>* List = Listeners.Find(Handle.Type))
	{
		List->RemoveAll([&Handle](const FListener& L) { return L.Id == Handle.Id; });
	}
	Handle = {};
}

int32 UAVEventBus::GetListenerCount(const UScriptStruct* Type) const
{
	const TArray<FListener>* List = Listeners.Find(Type);
	return List ? List->Num() : 0;
}

void UAVEventBus::Dispatch(const UScriptStruct* Type, const void* Payload)
{
	check(IsInGameThread());
	const TArray<FListener>* List = Listeners.Find(Type);
	if (!List || List->IsEmpty())
	{
		return;
	}

	// Snapshot ids, then look each one up live: handlers may subscribe/unsubscribe re-entrantly.
	TArray<uint64, TInlineAllocator<16>> Ids;
	for (const FListener& L : *List)
	{
		Ids.Add(L.Id);
	}
	for (const uint64 Id : Ids)
	{
		const TArray<FListener>* Live = Listeners.Find(Type);
		if (!Live)
		{
			return;
		}
		if (const FListener* L = Live->FindByPredicate([Id](const FListener& X) { return X.Id == Id; }))
		{
			// Copy the callable so a handler that unsubscribes itself does not destroy it mid-call.
			const TFunction<void(const void*)> Fn = L->Fn;
			Fn(Payload);
		}
	}
}

UAVEventBus* UAVEventBus::Get(const UObject* WorldContext)
{
	const UWorld* World = GEngine ? GEngine->GetWorldFromContextObject(WorldContext, EGetWorldErrorMode::ReturnNull) : nullptr;
	return World ? World->GetSubsystem<UAVEventBus>() : nullptr;
}
