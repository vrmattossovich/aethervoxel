#!/usr/bin/env python3
"""Compile the waterfall and river shaders with glslang, without the editor."""
from __future__ import annotations

import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.dont_write_bytecode = True
sys.path.insert(0, str(ROOT / "Tools"))
sys.path.insert(0, str(ROOT / "Tools" / "Editor"))
import av_falls_hlsl as falls  # noqa: E402
import av_river_hlsl as river  # noqa: E402
import av_drops_hlsl as drops  # noqa: E402
import av_vapour_hlsl as vapour  # noqa: E402
import check_terrain_hlsl  # noqa: E402

KINDS = {"UV0": "float2", "UV1": "float2", "UV2": "float2"}
KINDS.update({n: "float3" for n in ("Sun", "CamV", "LocalCm", "Org", "N", "Flow", "Vcam", "FoamSky", "LakeAbs", "LakeScat", "Rel", "AX", "AY", "AZ", "SunLight", "SkyLight")})
VAPOUR_KINDS = dict(KINDS, Pixel="float2", Size="float4", Shade="float2")
DROP_KINDS = dict(VAPOUR_KINDS, UV3="float2", ToCam="float3", Reach="float4", Card="float4")


def main() -> int:
    typed = lambda names: [(KINDS.get(n, "float"), n) for n in names]
    wrap = check_terrain_hlsl.wrap_node
    nodes = [
        ("waterfall", "frag", wrap(falls.HLSL, typed(falls.INPUTS), [], [(t, n) for n, t in falls.OUTPUTS], "float3", "frag")),
        ("river", "frag", wrap(river.HLSL, typed(river.INPUTS), [("Texture2D", t, True) for t in river.TEXTURES], [(t, n) for n, t in river.OUTPUTS], "float3", "frag")),
        ("river body", "frag", wrap(river.BODY_HLSL, typed(river.BODY_INPUTS), [], [(t, n) for n, t in river.BODY_OUTPUTS], "float3", "frag")),
        ("waterfall, towards the camera", "vert", wrap(falls.WPO_HLSL, typed(falls.WPO_INPUTS), [], [], "float3", "vert")),
    ]
    maps = [("Texture2D", t, True) for t in vapour.TEXTURES]
    seen = [(VAPOUR_KINDS.get(n, "float"), n) for n in vapour.INPUTS]
    drop = lambda names: [(DROP_KINDS.get(n, "float"), n) for n in names]
    nodes.append(("falling clumps", "frag", wrap(drops.HLSL, drop(drops.INPUTS), [("Texture2D", t, True) for t in drops.TEXTURES],
                                                 [(t, n) for n, t in drops.OUTPUTS], "float3", "frag")))
    nodes.append(("falling clumps, the whole card", "vert", wrap(drops.CARD_HLSL, drop(drops.CARD_INPUTS), [], [], "float4", "vert")))
    nodes.append(("falling clumps, where they are", "vert", wrap(drops.WPO_HLSL, drop(drops.WPO_INPUTS), [], [], "float3", "vert")))
    for name, code, inputs in (("mist", vapour.MIST_HLSL, seen), ("spray", vapour.SPRAY_HLSL, seen)):
        nodes.append((name, "frag", wrap(code, inputs, maps, [(t, n) for n, t in vapour.OUTPUTS], "float3", "frag")))
    glslang = shutil.which("glslangValidator")
    if not glslang:
        print("glslangValidator not found: compile check skipped")
        return 0
    failed = False
    for name, stage, code in nodes:
        with tempfile.TemporaryDirectory() as tmp:
            src = Path(tmp) / ("node." + stage)
            src.write_text(code)
            r = subprocess.run([glslang, "-D", "-V", "-S", stage, "-e", "main", "-o", str(Path(tmp) / "o.spv"), str(src)], capture_output=True, text=True)
            if r.returncode != 0:
                failed = True
                print("ERROR: %s does not compile:\n%s" % (name, r.stdout[-3000:]))
    print("waterfall and river shaders: " + ("FAILED" if failed else "ok"))
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
