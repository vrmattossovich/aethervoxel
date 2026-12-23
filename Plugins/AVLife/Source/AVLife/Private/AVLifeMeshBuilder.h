// Copyright AetherVoxel. All rights reserved.
//
// Turns a generated AV::Life::Mesh into a UStaticMesh at run time.
//
// Vertex data (Tools/Editor/av_setup_sealife.py reads it):
//   UV0  the model's own surface coordinates
//   UV1  local X, Y (m)      UV2  local Z (m), flex 0..1
//   UV3  red, green (linear) UV4  blue, part (0 skin, 0.5 fin or leaf, 1 eye)
// Colour travels in UVs because vertex colours are 8 bit and change encoding on some build paths.

#pragma once

#include "CoreMinimal.h"
#include "Pure/AVSeaMesh.h"

class UMaterialInterface;
class UStaticMesh;

namespace AV::Life
{
	/**
	 * Lods[I] is used from SwitchM[I] metres away (SwitchM[0] is ignored; empty = one level).
	 * SwayM grows the bounds for vertices the material moves. Game thread.
	 */
	UStaticMesh* BuildStaticMesh(UObject* Outer, const FString& Name, const std::vector<Mesh>& Lods, const TArray<float>& SwitchM, UMaterialInterface* Material, float SwayM);
}
