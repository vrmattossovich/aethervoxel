// Copyright AetherVoxel. All rights reserved.
//
// UAVEventBus — typed publish/subscribe between plugins that may not include each other.
//
//   FAVEventHandle H = Bus->Subscribe<FAVFrameHandoffEvent>([](const FAVFrameHandoffEvent& E) { ... });
//   Bus->Publish(FAVFrameHandoffEvent{...});
//   Bus->Unsubscribe(H);
//
// Event types are USTRUCTs (keyed by their UScriptStruct). Delivery is synchronous, game
// thread only, in subscription order. Subscribing or unsubscribing from inside a handler is
// safe: dispatch iterates a snapshot. Intended for discrete events (handoffs, rebases, state
// at physics rate) — not for per-voxel or per-particle traffic.

#pragma once

#include "CoreMinimal.h"
#include "Subsystems/WorldSubsystem.h"
#include "AVEventBus.generated.h"

struct FAVEventHandle
{
	uint64 Id = 0;
	const UScriptStruct* Type = nullptr;
	bool IsValid() const { return Id != 0; }
};

UCLASS()
class AVCORE_API UAVEventBus final : public UWorldSubsystem
{
	GENERATED_BODY()

public:
	template <typename TEvent>
	FAVEventHandle Subscribe(TFunction<void(const TEvent&)> Handler)
	{
		check(IsInGameThread());
		const UScriptStruct* Type = TEvent::StaticStruct();
		FListener& L = Listeners.FindOrAdd(Type).AddDefaulted_GetRef();
		L.Id = ++NextId;
		L.Fn = [Handler = MoveTemp(Handler)](const void* Payload) { Handler(*static_cast<const TEvent*>(Payload)); };
		return {L.Id, Type};
	}

	template <typename TEvent>
	void Publish(const TEvent& Event)
	{
		Dispatch(TEvent::StaticStruct(), &Event);
	}

	void Unsubscribe(FAVEventHandle& Handle);

	int32 GetListenerCount(const UScriptStruct* Type) const;

	/** Convenience accessor; returns null outside a game world. */
	static UAVEventBus* Get(const UObject* WorldContext);

private:
	struct FListener
	{
		uint64 Id = 0;
		TFunction<void(const void*)> Fn;
	};

	void Dispatch(const UScriptStruct* Type, const void* Payload);

	TMap<const UScriptStruct*, TArray<FListener>> Listeners;
	uint64 NextId = 0;
};
