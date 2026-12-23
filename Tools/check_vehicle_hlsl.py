#!/usr/bin/env python3
"""Check the vehicle materials' HLSL (Tools/Editor/av_vehicle_hlsl.py).

1. The finish table matches the C++ enum AV::HardSurface::Finish (the vertex colour carries it).
2. The setup script feeds every input and wires every output the code declares.
3. No pow() of a possibly negative base in the shared code (NaN pixels), braces balance.
4. With glslangValidator on the PATH (CI installs it), the code compiles as an HLSL pixel shader
   wrapped the way Unreal wraps a Custom node, so a typo fails here and not in the editor.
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

import av_vehicle_hlsl as H  # noqa: E402

TYPES = {"UV0": "float2", "UV1": "float2", "VC": "float3", "PaintA": "float3", "PaintB": "float3", "PaintC": "float3", "DustColor": "float3"}


def hoist(code: str) -> tuple[str, str]:
    """Split off the helper struct as free functions: glslang miscompiles HLSL struct methods (dxc, which Unreal uses, does not)."""
    m = re.match(r"\s*struct (\w+) \{\n(.*?)\n\};\s*\1 (\w+);\n", code, re.S)
    if not m:
        return "", code
    body, var = m.group(2), m.group(3)
    for name in re.findall(r"^    float (\w+)\(", body, re.M):
        body = re.sub(rf"\b{name}\(", f"{var}_{name}(", body)
    return body, code[m.end():].replace(f"{var}.", f"{var}_")


def wrap(code: str, inputs: list[str], outputs: list[tuple[str, int]]) -> str:
    args = ["%s %s" % (TYPES.get(n, "float"), n) for n in inputs]
    args += ["inout %s %s" % ("float" if w == 1 else "float%d" % w, n) for n, w in outputs]
    names = ", ".join("I_" + n for n in inputs) + "".join(", O_" + n for n, _ in outputs)
    lines = ["cbuffer Params { %s };" % " ".join("%s I_%s;" % (TYPES.get(n, "float"), n) for n in inputs)]
    helpers, code = hoist(code)
    lines.append(helpers)
    lines.append("float3 CustomExpression0(%s)\n{\n%s\n}" % (", ".join(args), code))
    lines.append("float4 main() : SV_Target0 {")
    lines += ["%s O_%s = 0;" % ("float" if w == 1 else "float%d" % w, n) for n, w in outputs]
    lines.append("float3 C = CustomExpression0(%s);" % names)
    lines.append("return float4(C, 1)" + "".join(" + " + ("O_%s" % n if w == 1 else "O_%s.xyzz" % n) for n, w in outputs) + ";\n}")
    return "\n".join(lines)


def main() -> int:
    errors: list[str] = []
    header = (ROOT / "Plugins/AVFlight/Source/AVFlight/Public/Pure/AVHardSurface.h").read_text()
    body = re.search(r"enum class Finish : int\s*\{(.*?)\};", header, re.S).group(1)
    enum = {n: int(v) for n, v in re.findall(r"(\w+) = (\d+)", body)}
    count = enum.pop("Count")
    if count != len(H.FINISHES) or [enum.get(n) for n in H.FINISHES] != list(range(count)):
        errors.append("FINISHES in av_vehicle_hlsl.py does not match AV::HardSurface::Finish")

    setup = (ROOT / "Tools/Editor/av_setup_vehicles.py").read_text()
    shaders = {
        "surface": (H.SURFACE_CODE, H.SURFACE_INPUTS, H.SURFACE_OUTPUTS),
        "glass": (H.GLASS_CODE, H.GLASS_INPUTS, H.GLASS_OUTPUTS),
        "prop": (H.PROP_CODE, H.PROP_INPUTS, H.PROP_OUTPUTS),
    }
    exe = shutil.which("glslangValidator")
    for name, (code, inputs, outputs) in shaders.items():
        if code.count("{") != code.count("}"):
            errors.append(f"{name}: unbalanced braces")
        if "pow(" in code:
            errors.append(f"{name}: pow() found; use bell() or a product (a negative base gives NaN pixels)")
        for n in inputs:
            if f'"{n}"' not in setup:
                errors.append(f"{name}: input {n} is not wired in av_setup_vehicles.py")
            if not re.search(rf"\b{n}\b", code):
                errors.append(f"{name}: input {n} is declared but not used")
        for n, _ in outputs:
            if f'"{n}"' not in setup or not re.search(rf"\b{n} =", code):
                errors.append(f"{name}: output {n} is not written or not wired")
        if exe:
            with tempfile.TemporaryDirectory() as d:
                src = Path(d) / f"{name}.hlsl"
                src.write_text(wrap(code, inputs, outputs))
                r = subprocess.run([exe, "-D", "-V", "-S", "frag", "-e", "main", "--auto-map-bindings", "--auto-map-locations",
                                    "-o", str(Path(d) / "o.spv"), str(src)], capture_output=True, text=True)
                if r.returncode != 0:
                    errors.append(f"{name}: does not compile as HLSL\n{r.stdout}{r.stderr}")
    for e in errors:
        print("ERROR:", e)
    print(f"vehicle HLSL: {count} finishes, {len(shaders)} shaders{' compiled' if exe else ' (glslangValidator not found: not compiled)'}, "
          f"{'OK' if not errors else 'FAILED'}")
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
