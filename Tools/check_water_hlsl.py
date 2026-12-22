#!/usr/bin/env python3
"""Check that the water materials' HLSL reads the C++ wave table (Pure/AVWater.h).

The water material displaces and shades the surface with the same waves AVPlayer and AVRender's
physics sample; Tools/Editor/av_water_hlsl.py parses them from the header. This fails CI if the
header's layout changes so the parse breaks, or the table no longer has one amplitude per wave.
"""
from __future__ import annotations

import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "Tools" / "Editor"))

import av_water_hlsl  # noqa: E402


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
    # Ripple shading: the material must apply AV::Water::RippleShadeWeights with the header's
    # constants (a ripple field that tilted normals far outside its reach left the sea unlit).
    shade = av_water_hlsl.water_shade_hlsl()
    consts = av_water_hlsl.load_ripple_shade()
    for name, value in consts.items():
        if "%.6f" % value not in shade:
            errors.append(f"ripple shading constant {name} = {value} missing from the water HLSL")
    for needle in ("RipSlopeScale", "Foam = Rp.a * Edge", "+ RipRough"):
        if needle not in shade:
            errors.append(f"ripple shading step '{needle}' missing from the water HLSL")
    for e in errors:
        print("ERROR:", e)
    print(f"water HLSL: {n} waves, {'OK' if not errors else 'FAILED'}")
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
