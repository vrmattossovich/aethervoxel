#!/usr/bin/env python3
"""Check that the water materials' HLSL reads the C++ wave table (Pure/AVWater.h).

The water material displaces and shades the surface with the same waves AVPlayer and AVRender's
physics sample; Tools/Editor/av_water_hlsl.py parses them from the header. This fails CI if the
header's layout changes so the parse breaks, or the table no longer has one amplitude per wave.
With glslangValidator on the PATH the surface node also has to compile with exactly the inputs and
outputs av_setup_environment.py gives it.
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
sys.path.insert(0, str(ROOT / "Tools"))

import av_water_hlsl  # noqa: E402
import check_terrain_hlsl  # noqa: E402

VECTORS = {"LocalCm", "Org", "N", "WP", "RipC", "RipAX", "RipAY", "Vcam", "ScatBase", "FoamLight", "AbsC", "LakeAbs", "LakeScat", "InlC", "InlAX", "InlAY", "FoamSky", "OrgWide", "WindWay"}


def body_node_errors() -> list[str]:
    """The node behind the Single Layer Water output: compiles, is wired in full, and is the only one there."""
    setup = (ROOT / "Tools/Editor/av_setup_environment.py").read_text(encoding="utf-8")
    call = re.search(r"av_water_hlsl\.water_body_hlsl\(\),\s*\[(.*?)\], F3, \[\(\"AbsOut\", F3\)\]\)\n    for n, src in (.*?):\n", setup, re.S)
    if not call:
        return ["the water body node is no longer where this check looks for it"]
    names = re.findall(r'"(\w+)"', call.group(1))
    errors = [] if re.findall(r'\("(\w+)", ', call.group(2)) == names else ["the water body node's inputs and its wires differ"]
    # Each input of that output runs what feeds it once more: the surface node there tripled the water's cost.
    if re.search(r"link(_any)?\(c, [^\n]*, out, ", setup):
        errors.append("the surface node must not feed the Single Layer Water output")
    return errors + compile_errors("body", av_water_hlsl.water_body_hlsl(), names, [("float3", "AbsOut")])


def compile_errors(what: str, code: str, names: list[str], outputs: list) -> list[str]:
    glslang = shutil.which("glslangValidator")
    if not glslang:
        print("glslangValidator not found: compile check skipped")
        return []
    textures = [("Texture2D", n, True) for n in names if n.endswith("Tex")]
    args = [("float3" if n in VECTORS else "float", n) for n in names if not n.endswith("Tex")]
    with tempfile.TemporaryDirectory() as tmp:
        src = Path(tmp) / "water.frag"
        unreal = "struct ViewShim { float4x4 ViewToClip; float4 ViewSizeAndInvSize; };\ncbuffer ViewParams { ViewShim View; };\n"
        unreal += "float4 Texture2DSampleLevel(Texture2D Tx, SamplerState Sm, float2 Uv, float Mip) { return Tx.SampleLevel(Sm, Uv, Mip); }\n"
        src.write_text(unreal + check_terrain_hlsl.wrap_node(code, args, textures, outputs, "float3", "frag"))
        r = subprocess.run([glslang, "-D", "-V", "-S", "frag", "-e", "main", "-o", str(Path(tmp) / "o.spv"), str(src)], capture_output=True, text=True)
    return [] if r.returncode == 0 else ["the water %s does not compile:\n" % what + r.stdout[-3000:]]


def surface_node_errors(shade: str) -> list[str]:
    """Compile the surface node as Unreal wraps it, with the inputs and outputs the setup script names."""
    setup = (ROOT / "Tools/Editor/av_setup_environment.py").read_text(encoding="utf-8")
    call = re.search(r"av_water_hlsl\.water_shade_hlsl\(\),\s*\[(.*?)\], F3,\s*\[(.*?)\]\)", setup, re.S)
    if not call:
        return ["the water surface node is no longer where this check looks for it"]
    names = re.findall(r'"(\w+)"', call.group(1))
    wired = re.search(r'for n, src in \(\("LocalCm", local\), \("Org", org\), \("N", nrm\), \("T", t\), \("Depth", depth\)(.*?)\):\n', setup, re.S)
    if not wired or set(re.findall(r'\("(\w+)", ', wired.group(1))) | {"LocalCm", "Org", "N", "T", "Depth"} != set(names):
        return ["the water surface node's inputs and its wires differ"]
    outputs = [("float3" if kind == "F3" else "float", n) for n, kind in re.findall(r'\("(\w+)", (F\d)\)', call.group(2))]
    return compile_errors("surface", shade, names, outputs)


def main() -> int:
    cycles, amps = av_water_hlsl.load_waves()
    header = (ROOT / "Plugins/AVCore/Source/AVCore/Public/Pure/AVWater.h").read_text()
    n = int(re.search(r"constexpr int NumWaves = (\d+);", header).group(1))
    errors = []
    if len(cycles) != n or len(amps) != n:
        errors.append(f"wave table: {len(cycles)} vectors, {len(amps)} amplitudes, NumWaves = {n}")
    for src in (av_water_hlsl.water_wpo_hlsl(), av_water_hlsl.water_shade_hlsl(), av_water_hlsl.underwater_hlsl()):
        for c in cycles:
            if "float3(%d, %d, %d)" % c not in src:
                errors.append(f"wave {c} missing from generated HLSL")
        if src.count("{") != src.count("}"):
            errors.append("unbalanced braces in generated HLSL")
    # Foam must never whiten by default through Single Layer Water opacity alone (opacity shuts the water volume off: the
    # PR 28 dark beach sea).
    shade = av_water_hlsl.water_shade_hlsl()
    for needle in ("OpacityOut = saturate(Foam * 0.9) * FoamOpS;", "Foam = lerp(Foam, Froth, saturate(FoamCrisp));",
                   "a *= 1.0 - saturate(LakeT * 3.0) * Away"):
        if needle not in shade:
            errors.append(f"foam step '{needle}' missing from the water HLSL")
    # The shading ripples repeat every 1024 m (whole cycles) and get no shorter than about 9 cm.
    for x, y, z, _phase in av_water_hlsl.ripples():
        k = (x * x + y * y + z * z) ** 0.5
        if not all(isinstance(v, int) for v in (x, y, z)) or not 500.0 < k < 11600.0:
            errors.append(f"ripple ({x}, {y}, {z}): not whole cycles, or outside 9 cm to 2 m")
    # The underwater view's refracted lookups stay inside the view (PR 34 follow-up: reading one
    # texel past the bottom edge drew red-orange glows there) and the ripple caustics are wired.
    under = av_water_hlsl.underwater_hlsl()
    if under.count("SceneTextureLookup(") != 1 or "clamp(Uv, Lo, 1.0 - Lo)" not in under:
        errors.append("underwater view: scene lookups must all go through SceneAt's clamp to the view")
    if "DepthMid" in under or "float3 Path = exp(-Kd * max(CamDepth, 0.0))" not in under:
        errors.append("underwater view: in-scatter must be integrated along the ray (AVUnderwaterLook.h)")
    if "CausticEmissive = Excess * Tr * FoamLight" not in shade:
        errors.append("ripple caustics step missing from the water HLSL")
    errors += surface_node_errors(shade) + body_node_errors()
    for e in errors:
        print("ERROR:", e)
    print(f"water HLSL: {n} waves, {'OK' if not errors else 'FAILED'}")
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
