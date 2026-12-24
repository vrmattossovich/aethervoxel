// Copyright AetherVoxel. All rights reserved.
//
// TAVRestingPool: hidden components waiting to be used again, oldest first, and none before the renderer has
// forgotten where it last saw them.
//
// The renderer keeps an occlusion result per component id for GEngine->PrimitiveProbablyVisibleTime (8 s) after the
// component was last in view, whether or not it was hidden since. A component shown again elsewhere within that time
// starts with its old result: if trees or a hill had hidden it, it is left out of its first frame, and what lies
// behind shows through (Kanpeki, PR 49: patches of forest floor turned into the sea below them for one frame, in 7 of
// 11 terrain swaps). A component that has rested longer, like a new one, is drawn in its first frame.

#pragma once

#include "Engine/Engine.h"
#include "Engine/World.h"
#include "UObject/GCObject.h"

namespace AV
{
	/** Seconds of world real time after which a hidden component is as good as new to the renderer. */
	inline double ComponentRestSeconds()
	{
		return (GEngine ? double(GEngine->PrimitiveProbablyVisibleTime) : 8.0) + 1.0;
	}

	/** The clock the renderer's occlusion history runs on. */
	inline double ComponentRestClock(const UObject* Context)
	{
		const UWorld* World = Context ? Context->GetWorld() : nullptr;
		return World ? World->GetRealTimeSeconds() : 0.0;
	}
}

template <typename T>
class TAVRestingPool
{
public:
	void Add(T* C)
	{
		if (C)
		{
			Components.Add(C);
			ReleasedAt.Add(AV::ComponentRestClock(C));
		}
	}

	/** The component that rested longest; null when none has rested enough (make a new one). */
	T* Take()
	{
		while (!Components.IsEmpty())
		{
			T* C = Components[0];
			// A clock that went back belongs to another world: nothing in it saw this component.
			const double Rested = IsValid(C) ? AV::ComponentRestClock(C) - ReleasedAt[0] : 0.0;
			if (IsValid(C) && Rested >= 0.0 && Rested < AV::ComponentRestSeconds())
			{
				return nullptr;
			}
			Components.RemoveAt(0, 1, EAllowShrinking::No);
			ReleasedAt.RemoveAt(0, 1, EAllowShrinking::No);
			if (IsValid(C))
			{
				return C;
			}
		}
		return nullptr;
	}

	void DestroyAll()
	{
		for (T* C : Components)
		{
			if (IsValid(C))
			{
				C->DestroyComponent();
			}
		}
		Components.Empty();
		ReleasedAt.Empty();
	}

	int32 Num() const { return Components.Num(); }
	void AddReferencedObjects(FReferenceCollector& Collector) { Collector.AddReferencedObjects(Components); }

private:
	TArray<TObjectPtr<T>> Components; // oldest first
	TArray<double> ReleasedAt;
};
