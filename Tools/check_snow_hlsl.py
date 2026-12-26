#!/usr/bin/env python3
"""Compile the snow shaders with glslang, without the editor: falling flakes, drifting snow and grass under snow.

The terrain's snow is part of Tools/check_terrain_hlsl.py, the plants' of check_plant_hlsl.py. Also checks that
the shaders' stream noise repeats where AV::Render::Snow::StreamPeriod wraps.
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
sys.path.insert(0, str(ROOT / "Tools"))
sys.path.insert(0, str(ROOT / "Tools" / "Editor"))
import av_snow_hlsl as snow  # noqa: E402
import check_terrain_hlsl  # noqa: E402

VEC2, VEC3 = {"UV0", "UV1"}, {"WP", "Pivot", "Bounds"}
SCALAR = {"T", "Rain", "Snow", "Dust", "Fall", "Wind", "Shade", "Low", "RainGlow", "AmbientScale"}


def typed(names: list[str]) -> list[tuple[str, str]]:
    return [("float2" if n in VEC2 else "float3" if n in VEC3 else "float" if n in SCALAR else "float4", n) for n in names]


def nodes() -> list[tuple[str, str, str]]:
    wrap = check_terrain_hlsl.wrap_node
    sky = (ROOT / "Tools/Editor/av_setup_sky.py").read_text(encoding="utf-8")
    flakes = re.search(r'PRECIP_HLSL = r"""(.*?)"""', sky, re.S).group(1)
    trails = check_terrain_hlsl.load_setup()["av_trails"]
    grass = typed(["WP", "Pivot", "Bounds", "Centre", "T"] + [p for p, _ in trails.GRASS_MPC_INPUTS])
    return [
        ("falling flakes", "frag", wrap(flakes, typed(["UV0", "UV1", "T", "Rain", "Snow", "Dust", "Fall", "Wind", "Shade", "DustC", "RainGlow", "AmbientScale"]), [],
                                        [("float", "Opacity"), ("float3", "Emissive"), ("float", "FadeCm")], "float3", "frag")),
        ("drifting snow", "frag", wrap(snow.BLOWING_HLSL, typed(snow.BLOWING_INPUTS), [], [("float", "Opacity"), ("float3", "Emissive")], "float3", "frag")),
        ("drifting snow, on the ground", "vert", wrap(snow.BLOWING_WPO_HLSL, typed(snow.BLOWING_WPO_INPUTS), [], [], "float3", "vert")),
        ("grass", "vert", wrap(trails.GRASS_HLSL, grass, [("Texture2D", "T0", False), ("Texture2D", "T1", False)], [("float", "Flatten")], "float3", "vert")),
    ]


def main() -> int:
    errors = []
    header = (ROOT / "Plugins/AVRender/Source/AVRender/Public/Pure/AVSnow.h").read_text(encoding="utf-8")
    period = float(re.search(r"StreamPeriod = ([\d.]+);", header).group(1))
    if period != 512.0 or "512 m" not in (ROOT / "Tools/Editor/av_snow_hlsl.py").read_text(encoding="utf-8"):
        errors.append("StreamPeriod is %g m; the noise periods in av_snow_hlsl.py are made for 512 m" % period)
    glslang = shutil.which("glslangValidator")
    if glslang:
        for name, stage, code in nodes():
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
    print("snow shaders: " + ("FAILED" if errors else "ok"))
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
