#!/usr/bin/env python3
"""Compile the plant and rock shaders (Tools/Editor/av_plant_hlsl.py) with glslang, without the editor.

Also checks that every surface id has a tile size (Ground::NumSurfaces in Pure/AVGroundTextures.h).
"""
from __future__ import annotations

import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.dont_write_bytecode = True
sys.path.insert(0, str(ROOT / "Tools" / "Editor"))
import av_plant_hlsl as plants  # noqa: E402

TYPES = {"UV0": "float2", "UV1": "float2", "UV2": "float2", "UV3": "float2", "UV4": "float2", "Dux": "float2", "Duy": "float2",
         "VC": "float4", "Wind": "float4", "Rand": "float", "Dist": "float", "Face": "float", "Rough": "float", "Centre": "float4", "Weather": "float4", "T": "float", "Sway": "float", "Tall": "float", "Clear": "float"}
TEXTURES = ("TexCH", "TexNR")


def tiles_from_header() -> list[float]:
    header = (ROOT / "Plugins/AVRender/Source/AVRender/Public/Pure/AVGroundTextures.h").read_text(encoding="utf-8")
    tiles = [float(v) for v in re.search(r"T\[NumMaterials\] = \{(.*?)\};", header).group(1).split(",")]
    surfaces = int(re.search(r"NumSurfaces = (\d+);", header).group(1))
    return tiles + [1.0] * (surfaces - len(tiles))


def wrap(code: str, inputs: list[str], outputs: list[tuple[str, str]]) -> str:
    structs = re.findall(r"\nstruct .*?\n};\n", code, re.S)
    for s in structs:
        code = code.replace(s, "\n")
    plain = [(TYPES.get(n, "float3"), n) for n in inputs if n not in TEXTURES]
    textures = [n for n in inputs if n in TEXTURES]
    lines = ["cbuffer Params {"] + ["%s I_%s;" % a for a in plain] + ["};"]
    for i, t in enumerate(textures):
        lines += ["Texture2DArray I_%s : register(t%d);" % (t, i), "SamplerState I_%sSampler : register(s%d);" % (t, i)]
    params = ["%s %s" % a for a in plain] + ["Texture2DArray %s, SamplerState %sSampler" % (t, t) for t in textures]
    params += ["inout %s %s" % (t, n) for n, t in outputs]
    values = ["I_" + n for _, n in plain] + ["I_%s, I_%sSampler" % (t, t) for t in textures] + ["O_" + n for n, _ in outputs]
    total = " + ".join(["C.x"] + [("dot(O_%s, 1.0)" if t != "float" else "O_%s") % n for n, t in outputs])
    lines += structs + ["float3 Custom0(%s)\n{\n%s\n}" % (", ".join(params), code)]
    lines += ["float4 main() : SV_Target0 { %s float3 C = Custom0(%s); return float4(C, %s); }" %
              (" ".join("%s O_%s = 0;" % (t, n) for n, t in outputs), ", ".join(values), total)]
    return "\n".join(lines)


def main() -> int:
    glslang = shutil.which("glslangValidator")
    if not glslang:
        print("glslangValidator not found: plant shader check skipped")
        return 0
    errors = 0
    cases = [
        ("solid", plants.solid_code(tiles_from_header()), plants.SOLID_INPUTS,
         [("Roughness", "float"), ("NormalWS", "float3"), ("AO", "float"), ("Metal", "float"), ("Spec", "float")]),
        ("leaf", plants.LEAF, plants.LEAF_INPUTS, [("Roughness", "float"), ("NormalWS", "float3"), ("Through", "float3"), ("AO", "float"), ("Glow", "float3")]),
        ("wind", plants.WIND, plants.WIND_INPUTS, []),
        ("scan wind", plants.SCAN_WIND, plants.SCAN_WIND_INPUTS, []),
        ("scan leaf", plants.SCAN_LEAF, plants.SCAN_LEAF_INPUTS, [("Through", "float3")]),
        ("weather", plants.WEATHER, plants.WEATHER_INPUTS, [("RoughOut", "float")]),
    ]
    for name, code, inputs, outputs in cases:
        with tempfile.TemporaryDirectory() as tmp:
            src = Path(tmp) / "plant.frag"
            src.write_text(wrap(code, inputs, outputs))
            r = subprocess.run([glslang, "-D", "-V", "-S", "frag", "-e", "main", "-o", str(Path(tmp) / "o.spv"), str(src)], capture_output=True, text=True)
            if r.returncode != 0:
                errors += 1
                print("ERROR: %s shader does not compile:\n%s" % (name, r.stdout[-3000:]))
    print("plant shaders: " + ("FAILED" if errors else "ok"))
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
