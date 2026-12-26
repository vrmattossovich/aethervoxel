#!/usr/bin/env python3
"""Check M_AVTerrain's ground code (Tools/Editor/av_setup_environment.py) without the editor.

1. av_terrain_layers.json agrees with Pure/AVGroundTextures.h: number of materials and tile sizes.
2. Every tile size divides 1024 m, 16 x 16 m and smaller (the far copy is 16 tiles across).
3. With glslangValidator on the PATH (CI installs it), the textured and the noise-only versions both
   compile as an HLSL pixel shader, wrapped the way Unreal wraps a Custom node.
"""
from __future__ import annotations

import re
import shutil
import subprocess
import sys
import tempfile
import types
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.dont_write_bytecode = True
sys.path.insert(0, str(ROOT / "Tools" / "Editor"))


class Stub(types.ModuleType):
    """Stands in for the editor's 'unreal' module: any attribute, any call."""

    def __getattr__(self, name):
        if name.startswith("__"):
            raise AttributeError(name)
        return Stub(name)

    def __call__(self, *args, **kwargs):
        return Stub("result")


def load_setup() -> dict:
    sys.modules["unreal"] = Stub("unreal")
    path = ROOT / "Tools" / "Editor" / "av_setup_environment.py"
    source = path.read_text(encoding="utf-8")
    call = "\nmain(sys.argv[1:])\n"
    if call not in source:
        raise RuntimeError("av_setup_environment.py no longer ends with main(sys.argv[1:])")
    scope = {"__file__": str(path), "__name__": "av_setup_environment"}
    exec(compile(source.replace(call, "\n"), str(path), "exec"), scope)
    return scope


def wrap(code: str, textured: bool) -> str:
    # Unreal's compiler takes structs inside a function; glslang wants them outside.
    structs = re.findall(r"\nstruct .*?\n};\n", code, re.S)
    for s in structs:
        code = code.replace(s, "\n")
    args = [("float3", n) for n in ("LocalCm", "Org", "N")] + [("float4", "VC"), ("float2", "W45"), ("float2", "W67")]
    args += [("float", "P%d" % k) for k in range(8)]
    args += [("float", "Lod"), ("float3", "WP"), ("float4", "Centre"), ("float", "Depth"), ("float3", "Pp")]
    if textured:
        args += [("float3", "CamV"), ("float", "Parallax")]
    lines = ["#define PIXELSHADER 1", "struct FView { float MaterialTextureDerivativeMultiply; };", "cbuffer Params { FView View;"]
    lines += ["%s I_%s;" % a for a in args] + ["};"]
    textures = ["TexCH", "TexNR"] if textured else []
    for i, t in enumerate(textures):
        lines += ["Texture2DArray I_%s : register(t%d);" % (t, i), "SamplerState I_%sSampler : register(s%d);" % (t, i)]
    params = ["%s %s" % a for a in args] + ["Texture2DArray %s, SamplerState %sSampler" % (t, t) for t in textures]
    values = ["I_" + n for _, n in args] + ["I_%s, I_%sSampler" % (t, t) for t in textures]
    lines += structs
    lines += ["float3 Custom0(%s, inout float Roughness, inout float3 NormalWS, inout float AO, inout float Spec, inout float Soak)\n{\n%s\n}" % (", ".join(params), code)]
    lines += ["float4 main() : SV_Target0 { float R = 0, A = 0, Sp = 0, So = 0; float3 Nn = 0; float3 C = Custom0(%s, R, Nn, A, Sp, So); return float4(C * Nn, R * A + Sp + So); }" % ", ".join(values)]
    return "\n".join(lines)


def wrap_node(code: str, args: list, textures: list, outputs: list, returns: str, stage: str) -> str:
    """Any Custom node: args [(type, name)], textures [(type, name, has a sampler)], outputs [(type, name)]."""
    structs = re.findall(r"\nstruct .*?\n};\n", code, re.S)
    for s in structs:
        code = code.replace(s, "\n")
    lines = ["cbuffer Params {"] + ["%s I_%s;" % a for a in args] + ["};"]
    params = ["%s %s" % a for a in args]
    values = ["I_" + n for _, n in args]
    for i, (kind, t, sampled) in enumerate(textures):
        lines += ["%s I_%s : register(t%d);" % (kind, t, i)]
        params += ["%s %s" % (kind, t)]
        values += ["I_" + t]
        if sampled:
            lines += ["SamplerState I_%sSampler : register(s%d);" % (t, i)]
            params += ["SamplerState %sSampler" % t]
            values += ["I_%sSampler" % t]
    params += ["inout %s %s" % o for o in outputs]
    lines += structs + ["%s Custom0(%s)\n{\n%s\n}" % (returns, ", ".join(params), code)]
    decl = " ".join("%s O_%s = 0;" % o for o in outputs)
    values += ["O_" + n for _, n in outputs]
    total = " + ".join(["Custom0(%s).x" % ", ".join(values)] + ["O_%s%s" % (n, ".x" if t != "float" else "") for t, n in outputs])
    lines += ["float4 main() : %s { %s float R = %s; return float4(R, R, R, 1); }" % ("SV_Position" if stage == "vert" else "SV_Target0", decl, total)]
    return "\n".join(lines)


def trail_nodes(setup: dict, layers: list, info: list) -> list:
    """The footprint node (pixel) and the near ground's vertex offset, with and without baked relief."""
    trails = setup["av_trails"]
    base = [("float3", "WP"), ("float4", "Centre"), ("float4", "Weather"), ("float4", "VC"), ("float2", "W45"), ("float2", "W67")]
    base += [("float", "P%d" % k) for k in range(8)] + [("float3", "LocalCm"), ("float3", "Org")]
    maps = [("Texture2D", t, False) for t in ("T0", "T1", "T2")]
    pixel = [("float3", "BaseColor"), ("float", "Rough"), ("float3", "NormalWS"), ("float", "AO")] + base
    pixel += [("float3", "CamPos"), ("float4", "Drift"), ("float", "NearK")] + [("float4", p) for p, _ in trails.TERRAIN_MPC_INPUTS]
    vertex = base + [("float3", "N"), ("float4", "NearC")] + [("float4", p) for p, _ in trails.TRAIL_MPC_INPUTS]
    vec3 = {"BaseColor", "NormalWS", "VN", "LocalCm", "Org", "WP"}
    weather = [("float3" if n in vec3 else "float4" if n in ("Centre", "Weather") else "float", n) for n in setup["TERRAIN_WEATHER_INPUTS"]]
    arrays = setup["hlsl_array"]
    relief = (arrays("float", "ReliefM", [g[0] for g in info], lambda v: "%.4f" % v) +
              arrays("float", "Tile", [float(L["tiling_m"]) for L in layers], lambda v: "%.1f" % v))
    structs = setup["NOISE_HLSL"] + setup["GROUND_STRUCT_HLSL"]
    near = [("float3", "LocalCm"), ("float4", "NearC")]
    return [
        ("weather", "frag", wrap_node(setup["TERRAIN_WEATHER_HLSL"], weather, [], [("float", "RoughOut"), ("float3", "NormalOut"), ("float", "AOOut"), ("float", "SpecOut")], "float3", "frag")),
        ("footprints", "frag", wrap_node(trails.terrain_trail_hlsl(layers), pixel, maps, [("float", "RoughOut"), ("float3", "NormalOut"), ("float", "AOOut")], "float3", "frag")),
        ("near ground share", "frag", wrap_node(trails.NEAR_SHARE_HLSL, near, [], [("float", "Relief")], "float", "frag")),
        ("near ground, no baked relief", "vert", wrap_node(trails.near_wpo_hlsl(layers), vertex, maps[:1], [], "float3", "vert")),
        ("near ground", "vert", wrap_node(trails.near_wpo_hlsl(layers, relief, structs), vertex, maps[:1] + [("Texture2DArray", "TexCH", True)], [], "float3", "vert")),
    ]


def main() -> int:
    errors: list[str] = []
    setup = load_setup()
    layers = setup["load_layers"]()
    header = (ROOT / "Plugins/AVRender/Source/AVRender/Public/Pure/AVGroundTextures.h").read_text(encoding="utf-8")
    count = int(re.search(r"NumMaterials = (\d+);", header).group(1))
    tiles = [float(v) for v in re.search(r"T\[NumMaterials\] = \{(.*?)\};", header).group(1).split(",")]
    if len(layers) != count or [L["id"] for L in layers] != list(range(count)):
        errors.append("av_terrain_layers.json has %d layers, AVGroundTextures.h %d" % (len(layers), count))
    for L, t in zip(layers, tiles):
        if float(L["tiling_m"]) != t:
            errors.append("%s: tiling_m %s in the json, %s in TileMetres" % (L["name"], L["tiling_m"], t))
        if 1024 % (t * 16) != 0:
            errors.append("%s: 16 tiles of %s m do not divide 1024 m" % (L["name"], t))
    glslang = shutil.which("glslangValidator")
    if glslang:
        for name, info in (("textured", [(0.05, 0.1, 0.1, 0.1)] * count), ("noise-only", None)):
            with tempfile.TemporaryDirectory() as tmp:
                src = Path(tmp) / "terrain.frag"
                src.write_text(wrap(setup["terrain_hlsl"](layers, info), info is not None))
                r = subprocess.run([glslang, "-D", "-V", "-S", "frag", "-e", "main", "-o", str(Path(tmp) / "o.spv"), str(src)], capture_output=True, text=True)
                if r.returncode != 0:
                    errors.append("%s terrain does not compile:\n%s" % (name, r.stdout[-3000:]))
        for name, stage, code in trail_nodes(setup, layers, [(0.05, 0.1, 0.1, 0.1)] * count):
            with tempfile.TemporaryDirectory() as tmp:
                src = Path(tmp) / ("node." + stage)
                src.write_text(code)
                r = subprocess.run([glslang, "-D", "-V", "-S", stage, "-e", "main", "-o", str(Path(tmp) / "o.spv"), str(src)], capture_output=True, text=True)
                if r.returncode != 0:
                    errors.append("%s does not compile:\n%s" % (name, r.stdout[-3000:]))
    else:
        print("glslangValidator not found: compile check skipped")
    for e in errors:
        print("ERROR: " + e)
    print("terrain material: %d layers, %s" % (len(layers), "FAILED" if errors else "ok"))
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
