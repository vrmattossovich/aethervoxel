// Copyright AetherVoxel. All rights reserved.
//
// AV.Quality.Preset: holds the console variables of Pure/AVQualityPreset.h while the gameplay preset is
// on and puts them back when it goes off. Checked a few times a second, because the graphics menu (and
// a quality group) writes the same variables. A value typed in the console, or given with -dpcvars'
// console priority, is left alone, so tests can still change single settings on top of the preset.

#include "Quality/AVQualityPreset.h"
#include "AVCoreModule.h"
#include "Pure/AVQualityPreset.h"

#include "Containers/Ticker.h"
#include "Engine/Engine.h"
#include "GameFramework/GameUserSettings.h"
#include "HAL/IConsoleManager.h"
#include "Misc/CoreMisc.h"

namespace
{
	TAutoConsoleVariable<int32> CVarQualityPreset(TEXT("AV.Quality.Preset"), 0,
		TEXT("0 = cinematic: every setting as the graphics menu has it. 1 = gameplay: cheaper Lumen, clouds and sun shadows, and a 3D resolution that follows the load, for 60 fps on foot."));

	constexpr int32 NumItems = UE_ARRAY_COUNT(AV::Quality::GameplayItems);
	AV::Quality::Held GHeld[NumItems];
	bool GHolding = false;

	IConsoleVariable* Find(int32 Index)
	{
		return IConsoleManager::Get().FindConsoleVariable(UTF8_TO_TCHAR(AV::Quality::GameplayItems[Index].Name), false);
	}

	bool TypedInConsole(const IConsoleVariable& V)
	{
		return (uint32(V.GetFlags()) & uint32(ECVF_SetByMask)) >= uint32(ECVF_SetByConsole);
	}

	void Write(IConsoleVariable& V, double Value)
	{
		// The same priority as before, so that the graphics menu can still set the variable later.
		V.SetWithCurrentPriority(*FString::SanitizeFloat(Value, 0));
	}

	bool TickPreset(float)
	{
		const bool bOn = CVarQualityPreset.GetValueOnGameThread() == int32(AV::Quality::Preset::Gameplay);
		double Value = 0.0;
		if (bOn)
		{
			for (int32 I = 0; I < NumItems; ++I)
			{
				IConsoleVariable* V = Find(I);
				if (V && !TypedInConsole(*V) && GHeld[I].Hold(AV::Quality::GameplayItems[I], V->GetFloat(), Value))
				{
					Write(*V, Value);
				}
			}
		}
		else if (GHolding)
		{
			for (int32 I = NumItems - 1; I >= 0; --I)
			{
				IConsoleVariable* V = Find(I);
				if (V && !TypedInConsole(*V) && GHeld[I].Release(V->GetFloat(), Value))
				{
					Write(*V, Value);
				}
				GHeld[I].bHeld = false;
			}
			// The menu may have moved to the very value that was held, which looks like no change here: let it have the last word.
			if (UGameUserSettings* Menu = GEngine ? GEngine->GetGameUserSettings() : nullptr)
			{
				Menu->ApplyNonResolutionSettings();
			}
		}
		if (bOn != GHolding)
		{
			GHolding = bOn;
			UE_LOG(LogAetherVoxel, Display, TEXT("AV quality: %s preset."), bOn ? TEXT("gameplay") : TEXT("cinematic"));
			for (int32 I = 0; bOn && I < NumItems; ++I)
			{
				const IConsoleVariable* V = Find(I);
				UE_LOG(LogAetherVoxel, Display, TEXT("AV quality:   %s = %s%s"), UTF8_TO_TCHAR(AV::Quality::GameplayItems[I].Name),
					V ? *V->GetString() : TEXT("MISSING"), V && TypedInConsole(*V) ? TEXT(" (from the console)") : TEXT(""));
			}
		}
		return true;
	}

	FTSTicker::FDelegateHandle GTicker;
}

namespace AV::Quality
{
	void Startup()
	{
		if (!IsRunningCommandlet())
		{
			// The renderer's variables may not exist yet: every tick looks them up.
			GTicker = FTSTicker::GetCoreTicker().AddTicker(FTickerDelegate::CreateStatic(&TickPreset), 0.25f);
		}
	}

	void Shutdown()
	{
		FTSTicker::GetCoreTicker().RemoveTicker(GTicker);
		GTicker.Reset();
	}
}
