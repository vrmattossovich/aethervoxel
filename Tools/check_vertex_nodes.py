#!/usr/bin/env python3
"""World position offset runs per vertex: find nodes behind it that only exist in the pixel shader.

Unreal refuses such a material and draws the grey default one instead, which no HLSL compile can show. The
setup scripts are read as text: inside each function, everything linked into what feeds the offset is followed.
"""
from __future__ import annotations

import re
import sys
from pathlib import Path

EDITOR = Path(__file__).resolve().parent / "Editor"
PIXEL_ONLY = ("CameraVectorWS", "ReflectionVectorWS", "PixelNormalWS", "PixelDepth", "SceneDepth", "SceneColor", "SceneTexture",
              "DepthFade", "TwoSidedSign", "DDX", "DDY", "ScreenPosition")
ARG = r"((?:[^(),]|\((?:[^()]|\((?:[^()]|\([^()]*\))*\))*\))+)"
LINK = re.compile(r"\blink\(\s*" + ARG + r",\s*" + ARG + r",\s*" + ARG + r",")
OFFSET = re.compile(r"\bto_prop\(\s*" + ARG + r",[^\n]*MP_WORLD_POSITION_OFFSET")


def faults(body: str) -> list[str]:
    made = {}
    for m in re.finditer(r"^\s*(\w+) = (.+)$", body, re.M):
        made.setdefault(m[1], []).append(m[2])
    found, seen = [], set()
    todo = [m[1].strip() for m in OFFSET.finditer(body)]
    while todo:
        name = todo.pop()
        if name in seen:
            continue
        seen.add(name)
        for text in made.get(name, []) + [name]:
            found += [n for n in PIXEL_ONLY if re.search(r"MaterialExpression%s\b" % n, text)]
        todo += [m[1].strip() for m in LINK.finditer(body) if m[3].strip() == name]
    return found


def main() -> int:
    bad = offsets = 0
    # The check must see the fault it was written for.
    sample = 'near = custom(mat)\nlink(node(mat, unreal.MaterialExpressionCameraVectorWS, -1, 7), "", near, "V")\nto_prop(near, "", unreal.MaterialProperty.MP_WORLD_POSITION_OFFSET)\n'
    if faults(sample) != ["CameraVectorWS"]:
        print("ERROR: the check does not find its own example")
        return 1
    for path in sorted(EDITOR.glob("av_*.py")):
        for body in re.split(r"^(?=def )", path.read_text(encoding="utf-8"), flags=re.M):
            offsets += len(OFFSET.findall(body))
            for node in faults(body):
                bad += 1
                print("ERROR: %s, %s: %s feeds the world position offset but only exists in the pixel shader" % (path.name, body.split("(")[0], node))
    print("%d world position offsets checked, %d faults" % (offsets, bad))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
