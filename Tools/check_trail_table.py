#!/usr/bin/env python3
# Copyright AetherVoxel. All rights reserved.
"""
check_trail_table.py - the terrain trail table must agree between C++ and the material builder.

AV::Render::Trails::ResponseOf (Plugins/AVRender/Source/AVRender/Public/Pure/AVSurfaceTrails.h)
decides how deep a footprint gets on each terrain material; Tools/Editor/av_trails.py writes the
same numbers into M_AVTerrain's HLSL (how strongly the pixel shows it). Run by CI; no Unreal needed.
"""

import ast
import os
import re
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
HEADER = os.path.join(ROOT, "Plugins/AVRender/Source/AVRender/Public/Pure/AVSurfaceTrails.h")
PY = os.path.join(ROOT, "Tools/Editor/av_trails.py")


def cpp_table():
    text = open(HEADER, encoding="utf-8").read()
    body = text[text.index("inline MaterialResponse ResponseOf"):]
    body = body[:body.index("default:")]
    rows = re.findall(r"case M::(\w+): return \{([-\d.]+), ([-\d.]+), ([-\d.]+)\};", body)
    return {name: tuple(float(v) for v in vals) for name, *vals in rows}


def py_table():
    tree = ast.parse(open(PY, encoding="utf-8").read())
    for node in tree.body:
        if isinstance(node, ast.Assign) and any(getattr(t, "id", "") == "TRAIL_RESPONSE" for t in node.targets):
            return {k: tuple(float(x) for x in v) for k, v in ast.literal_eval(node.value).items()}
    raise SystemExit("TRAIL_RESPONSE not found in av_trails.py")


def bare_macro_arguments():
    """HLSL macro arguments used next to an operator without brackets: they break when a sum is passed."""
    text = open(PY, encoding="utf-8").read()
    bad = []
    for name, args, body in re.findall(r"#define (\w+)\(([^)]*)\)((?:[^\n]*\\\n)*[^\n]*)", text):
        for arg in (a.strip() for a in args.split(",")):
            if re.search(r"(?<![\w.])%s\s*[-+*/]|[-+*/]\s*%s(?![\w])" % (arg, arg), body):
                bad.append("%s: argument '%s' needs brackets" % (name, arg))
    return bad


def main():
    bare = bare_macro_arguments()
    for line in bare:
        print("FAIL: " + line)
    if bare:
        return 1
    c, p = cpp_table(), py_table()
    if not c:
        print("FAIL: no ResponseOf cases parsed from AVSurfaceTrails.h")
        return 1
    bad = 0
    for name in sorted(set(c) | set(p)):
        if c.get(name) != p.get(name):
            print("FAIL: %s: C++ %s vs av_trails.py %s" % (name, c.get(name), p.get(name)))
            bad += 1
    print("trail table: %d materials, %d mismatches" % (len(c), bad))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
