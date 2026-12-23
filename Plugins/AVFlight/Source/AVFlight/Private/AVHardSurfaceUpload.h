// Copyright AetherVoxel. All rights reserved.
//
// AVHardSurfaceUpload.h — puts generated hard-surface sections (AVHardSurface.h) on procedural mesh
// components: one shared vehicle material, or, when that material has not been built
// (Tools/Editor/av_setup_vehicles.py), one plain tinted section per finish.

#pragma once

#include "CoreMinimal.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Materials/MaterialInterface.h"
#include "ProceduralMeshComponent.h"
#include "Pure/AVHardSurface.h"

#include <vector>

namespace AVHardSurfaceUpload
{
	/** Mesh sections a part occupies on its component (more than one only with the plain fallback). */
	struct FSectionRange
	{
		int32 First = 0;
		int32 Count = 0;

		void SetVisible(UProceduralMeshComponent* Mesh, bool bVisible) const
		{
			for (int32 I = First; Mesh && I < First + Count; ++I)
			{
				if (Mesh->IsMeshSectionVisible(I) != bVisible)
				{
					Mesh->SetMeshSectionVisible(I, bVisible);
				}
			}
		}
	};

	/** Copy one section (metres) into mesh section Index (UU). No collision: vehicles collide with simple shapes. */
	inline void Upload(UProceduralMeshComponent* Mesh, int32 Index, const AV::HardSurface::Section& S)
	{
		constexpr float MetresToUU = 100.0f;
		const int32 N = static_cast<int32>(S.Vertices.size());
		TArray<FVector> Positions, Normals;
		TArray<FVector2D> UV0, UV1, Empty;
		TArray<FLinearColor> Colours;
		TArray<FProcMeshTangent> Tangents;
		TArray<int32> Triangles;
		Positions.Reserve(N);
		Normals.Reserve(N);
		UV0.Reserve(N);
		UV1.Reserve(N);
		Colours.Reserve(N);
		Tangents.Reserve(N);
		for (const AV::HardSurface::Vertex& V : S.Vertices)
		{
			Positions.Add(FVector(V.Px, V.Py, V.Pz) * MetresToUU);
			Normals.Add(FVector(V.Nx, V.Ny, V.Nz));
			UV0.Add(FVector2D(V.U0, V.V0));
			UV1.Add(FVector2D(V.U1, V.V1));
			Colours.Add(FLinearColor(V.R, V.G, V.B, V.A));
			Tangents.Add(FProcMeshTangent(FVector(V.Tx, V.Ty, V.Tz), false));
		}
		Triangles.Reserve(static_cast<int32>(S.Triangles.size()));
		for (const int32_t I : S.Triangles)
		{
			Triangles.Add(I);
		}
		Mesh->CreateMeshSection_LinearColor(Index, Positions, Triangles, Normals, UV0, UV1, Empty, Empty, Colours, Tangents, false);
	}

	/** Flat colour of a finish for the plain fallback. */
	inline FLinearColor FinishColour(AV::HardSurface::Finish F)
	{
		using AV::HardSurface::Finish;
		switch (F)
		{
		case Finish::SkinFuselage:
		case Finish::SkinWing:
		case Finish::Placard: return FLinearColor(0.78f, 0.77f, 0.73f);
		case Finish::SkinTail:
		case Finish::Accent: return FLinearColor(0.78f, 0.20f, 0.022f);
		case Finish::BareMetal:
		case Finish::Chrome: return FLinearColor(0.60f, 0.61f, 0.62f);
		case Finish::LandingLens:
		case Finish::LensWhite: return FLinearColor(0.70f, 0.72f, 0.75f);
		case Finish::LensGreen: return FLinearColor(0.01f, 0.33f, 0.085f);
		case Finish::LensRed:
		case Finish::Beacon:
		case Finish::WarnRed: return FLinearColor(0.45f, 0.02f, 0.012f);
		case Finish::Leather: return FLinearColor(0.105f, 0.048f, 0.024f);
		case Finish::CockpitGrey: return FLinearColor(0.125f, 0.135f, 0.135f);
		case Finish::HotSteel: return FLinearColor(0.30f, 0.24f, 0.20f);
		case Finish::Webbing: return FLinearColor(0.10f, 0.105f, 0.095f);
		default: return FLinearColor(0.022f, 0.023f, 0.025f);
		}
	}

	/**
	 * Add a part after the component's existing sections. Shared: the vehicle material's instance, or
	 * null to split the part by finish and tint Plain for each.
	 */
	inline FSectionRange AddPart(UProceduralMeshComponent* Mesh, const AV::HardSurface::Section& S, UMaterialInterface* Shared, UMaterialInterface* Plain)
	{
		FSectionRange R;
		R.First = Mesh->GetNumSections();
		if (S.Triangles.empty())
		{
			return R;
		}
		if (Shared)
		{
			Upload(Mesh, R.First, S);
			Mesh->SetMaterial(R.First, Shared);
			R.Count = 1;
			return R;
		}
		std::vector<AV::HardSurface::Finish> Finishes;
		const std::vector<AV::HardSurface::Section> Parts = AV::HardSurface::SplitByFinish(S, Finishes);
		for (size_t I = 0; I < Parts.size(); ++I)
		{
			const int32 Index = R.First + static_cast<int32>(I);
			Upload(Mesh, Index, Parts[I]);
			if (UMaterialInstanceDynamic* MID = Plain ? Mesh->CreateDynamicMaterialInstance(Index, Plain) : nullptr)
			{
				MID->SetVectorParameterValue(TEXT("Color"), FinishColour(Finishes[I]));
			}
		}
		R.Count = static_cast<int32>(Parts.size());
		return R;
	}
} // namespace AVHardSurfaceUpload
