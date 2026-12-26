#!/usr/bin/env python3
"""Compile the waterfall shaders with glslang, without the editor."""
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
import check_terrain_hlsl  # noqa: E402

KINDS = {"UV0": "float2", "UV1": "float2", "CamV": "float3"}


def main() -> int:
    typed = lambda names: [(KINDS.get(n, "float"), n) for n in names]
    wrap = check_terrain_hlsl.wrap_node
    nodes = [
        ("waterfall", "frag", wrap(falls.HLSL, typed(falls.INPUTS), [], [("float", "Opacity"), ("float3", "Emissive"), ("float", "Roughness")], "float3", "frag")),
        ("waterfall, towards the camera", "vert", wrap(falls.WPO_HLSL, typed(falls.WPO_INPUTS), [], [], "float3", "vert")),
    ]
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
    print("waterfall shaders: " + ("FAILED" if failed else "ok"))
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
