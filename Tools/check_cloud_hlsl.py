#!/usr/bin/env python3
"""Compile the cloud material's HLSL (M_AVClouds, Tools/Editor/av_setup_sky.py) with glslangValidator.

A shader error there otherwise only shows in the editor on the test PC, as a sky without clouds. The node is wrapped
with exactly the inputs and outputs the setup script names. Without glslangValidator only the wiring is checked.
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

import check_terrain_hlsl  # noqa: E402

TEXTURES = {"WeatherTex", "ShapeTex", "DetailTex", "GasMap"}
VECTORS3 = {"WP", "Cam"}
SCALARS = {"HzTime", "HzDebug", "RainGlow", "Flash"}


def cloud_errors() -> list[str]:
    setup = (ROOT / "Tools/Editor/av_setup_sky.py").read_text(encoding="utf-8")
    code = re.search(r'CLOUD_HLSL = r"""\n(.*?)"""', setup, re.S)
    call = re.search(r"CLOUD_HLSL,\s*\[(.*?)\]\s*\+ hz_names, F3,", setup, re.S)
    if not code or not call:
        return ["the cloud node is no longer where this check looks for it"]
    names = re.findall(r'"(\w+)"', call.group(1)) + ["Hz%d" % i for i in range(16)]
    glslang = shutil.which("glslangValidator")
    if not glslang:
        print("glslangValidator not found: compile check skipped")
        return []
    textures = [("Texture2D", n, True) for n in names if n in TEXTURES]
    args = [("float3" if n in VECTORS3 else "float" if n in SCALARS else "float4", n) for n in names if n not in TEXTURES]
    outputs = [("float3", "Extinction"), ("float3", "Emissive")]
    with tempfile.TemporaryDirectory() as tmp:
        src = Path(tmp) / "clouds.frag"
        src.write_text(check_terrain_hlsl.wrap_node("\n" + code.group(1), args, textures, outputs, "float3", "frag"))
        r = subprocess.run([glslang, "-D", "-V", "-S", "frag", "-e", "main", "-o", str(Path(tmp) / "o.spv"), str(src)], capture_output=True, text=True)
    return [] if r.returncode == 0 else ["the cloud material does not compile:\n" + r.stdout[-3000:]]


def main() -> int:
    errors = cloud_errors()
    for e in errors:
        print("ERROR:", e)
    print("cloud HLSL: %s" % ("FAILED" if errors else "OK"))
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
