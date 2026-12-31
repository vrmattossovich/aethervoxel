#!/usr/bin/env python3
"""Compile the plant and rock shaders (Tools/Editor/av_plant_hlsl.py) with glslang, without the editor.

Also checks that every surface id has a tile size (Ground::NumSurfaces in Pure/AVGroundTextures.h), and bends stems with
the scanned plants' wind on the CPU, at the equator, half way and at the pole: g++ reads the same code through a few types.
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
import av_plant_hlsl as plants  # noqa: E402

TYPES = {"UV0": "float2", "UV1": "float2", "UV2": "float2", "UV3": "float2", "UV4": "float2", "Dux": "float2", "Duy": "float2",
         "VC": "float4", "Wind": "float4", "Rand": "float", "Dist": "float", "Face": "float", "Rough": "float", "Centre": "float4", "Weather": "float4", "T": "float", "Sway": "float", "Tall": "float", "Clear": "float"}
TEXTURES = ("TexCH", "TexNR")


def tiles_from_header() -> list[float]:
    header = (ROOT / "Plugins/AVRender/Source/AVRender/Public/Pure/AVGroundTextures.h").read_text(encoding="utf-8")
    tiles = [float(v) for v in re.search(r"T\[NumMaterials\] = \{(.*?)\};", header).group(1).split(",")]
    surfaces = int(re.search(r"NumSurfaces = (\d+);", header).group(1))
    return tiles + [1.0] * (surfaces - len(tiles))


def wrap(code: str, inputs: list[str], outputs: list[tuple[str, str]]) -> str:
    structs = re.findall(r"\nstruct .*?\n};\n", code, re.S)
    for s in structs:
        code = code.replace(s, "\n")
    plain = [(TYPES.get(n, "float3"), n) for n in inputs if n not in TEXTURES]
    textures = [n for n in inputs if n in TEXTURES]
    lines = ["cbuffer Params {"] + ["%s I_%s;" % a for a in plain] + ["};"]
    for i, t in enumerate(textures):
        lines += ["Texture2DArray I_%s : register(t%d);" % (t, i), "SamplerState I_%sSampler : register(s%d);" % (t, i)]
    params = ["%s %s" % a for a in plain] + ["Texture2DArray %s, SamplerState %sSampler" % (t, t) for t in textures]
    params += ["inout %s %s" % (t, n) for n, t in outputs]
    values = ["I_" + n for _, n in plain] + ["I_%s, I_%sSampler" % (t, t) for t in textures] + ["O_" + n for n, _ in outputs]
    total = " + ".join(["C.x"] + [("dot(O_%s, 1.0)" if t != "float" else "O_%s") % n for n, t in outputs])
    lines += structs + ["float3 Custom0(%s)\n{\n%s\n}" % (", ".join(params), code)]
    lines += ["float4 main() : SV_Target0 { %s float3 C = Custom0(%s); return float4(C, %s); }" %
              (" ".join("%s O_%s = 0;" % (t, n) for n, t in outputs), ", ".join(values), total)]
    return "\n".join(lines)


WIND_CHECK = r"""
#include <algorithm>
#include <cmath>
#include <cstdio>
#define float double
struct float2 { double x, y; };
struct float3 { double x = 0, y = 0, z = 0; float3() {} float3(double v) : x(v), y(v), z(v) {} float3(double a, double b, double c) : x(a), y(b), z(c) {}
    float2 xy() const { return {x, y}; } float3 xyz() const { return *this; } };
struct float4 { double x, y, z, w; float3 xyz() const { return {x, y, z}; } };
float3 operator+(float3 a, float3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
float3 operator-(float3 a, float3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
float3 operator*(float3 a, float3 b) { return {a.x * b.x, a.y * b.y, a.z * b.z}; }
float3 operator/(float3 a, double b) { return {a.x / b, a.y / b, a.z / b}; }
void operator+=(float3& a, float3 b) { a = a + b; }
void operator-=(float3& a, float3 b) { a = a - b; }
void operator*=(float3& a, float3 b) { a = a * b; }
double dot(float3 a, float3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
float3 cross(float3 a, float3 b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
double length(float3 a) { return std::sqrt(dot(a, a)); }
double length(float2 a) { return std::hypot(a.x, a.y); }
float3 normalize(float3 a) { return a / length(a); }
double saturate(double v) { return std::min(std::max(v, 0.0), 1.0); }
using std::min; using std::max; using std::sin; using std::exp; using std::sqrt;
float3 Offset(float3 Local, double Tall, float3 Obj, float4 Centre, double T, float4 Wind, double Sway, float3 Press)
{
@CODE@
}
int main()
{
    int Bad = 0;
    for (double Lat : {0.0, 45.0, 89.9}) for (double Speed : {0.0, 5.0, 15.0, 30.0}) for (double Tall : {0.6, 1.2, 2.0})
    {
        const double A = Lat * 0.017453292519943;
        const float3 Up(std::cos(A), 0, std::sin(A)), North(-std::sin(A), 0, std::cos(A)), East(0, 1, 0);
        const float3 Dir = North * 0.6 + East * 0.8, Obj = Up * 5.0e7; // cm from the middle of the planet
        const float4 Centre{0, 0, 0, 0}, Wind{Dir.x * Speed, Dir.y * Speed, Dir.z * Speed, 0.3};
        float3 Mean = 0;
        double Foot = 0, Longest = 0, Shortest = 1.0e9;
        const int Steps = 400, Bits = 50;
        for (int s = 0; s < Steps; ++s)
        {
            double Long = 0;
            float3 Last = 0;
            for (int i = 0; i <= Bits; ++i)
            {
                const double Z = Tall * 100.0 * i / Bits;
                const float3 Off = Offset(float3(0, 0, Z), Tall, Obj, Centre, s * 0.173, Wind, 1.0, 0), At = Up * Z + Off;
                Long += i ? length(At - Last) : 0.0;
                Last = At;
                Foot = i ? Foot : max(Foot, length(Off));
                if (i == Bits) Mean += Off / Steps;
            }
            Longest = max(Longest, Long / (Tall * 100.0));
            Shortest = min(Shortest, Long / (Tall * 100.0));
        }
        const double Along = dot(Mean, Dir), Aside = std::abs(dot(Mean, cross(Up, Dir))), Down = -dot(Mean, Up);
        const bool Ok = Foot < 1.0e-6 && Longest < 1.02 && Shortest > 0.98 && Aside < 0.05 * max(Along, 1.0) && Down >= -0.1 && (Speed > 0.0 ? Along > 0.5 : length(Mean) < 1.0e-6);
        Bad += !Ok;
        std::printf("%s latitude %4.1f, wind %4.1f m/s, stem %.1f m: tip leans %6.2f cm with the wind, %.2f aside, %.2f down; length %.3f to %.3f\n", Ok ? "ok   " : "WRONG", Lat, Speed, Tall, Along, Aside, Down, Shortest, Longest);
    }
    return Bad ? 1 : 0;
}
"""


def check_wind(verbose: bool) -> int:
    """The number of faults in how a scanned plant bends."""
    compiler = shutil.which("g++")
    if not compiler:
        print("g++ not found: stem bending check skipped")
        return 0
    code = re.sub(r"\.(xyz|xy)\b", r".\1()", plants.SCAN_WIND)
    with tempfile.TemporaryDirectory() as tmp:
        src, exe = Path(tmp) / "wind.cpp", Path(tmp) / "wind"
        src.write_text(WIND_CHECK.replace("@CODE@", code))
        r = subprocess.run([compiler, "-std=c++17", "-O1", "-o", str(exe), str(src)], capture_output=True, text=True)
        if r.returncode != 0:
            print("ERROR: the wind code does not compile on the CPU:\n" + r.stderr[-3000:])
            return 1
        r = subprocess.run([str(exe)], capture_output=True, text=True)
        if verbose or r.returncode != 0:
            print(r.stdout)
        return 1 if r.returncode != 0 else 0


def main() -> int:
    glslang = shutil.which("glslangValidator")
    if not glslang:
        print("glslangValidator not found: plant shader check skipped")
        return 0
    errors = check_wind("--verbose" in sys.argv[1:])
    cases = [
        ("solid", plants.solid_code(tiles_from_header()), plants.SOLID_INPUTS,
         [("Roughness", "float"), ("NormalWS", "float3"), ("AO", "float"), ("Metal", "float"), ("Spec", "float")]),
        ("leaf", plants.LEAF, plants.LEAF_INPUTS, [("Roughness", "float"), ("NormalWS", "float3"), ("Through", "float3"), ("AO", "float"), ("Glow", "float3")]),
        ("wind", plants.WIND, plants.WIND_INPUTS, []),
        ("scan wind", plants.SCAN_WIND, plants.SCAN_WIND_INPUTS, []),
        ("scan leaf", plants.SCAN_LEAF, plants.SCAN_LEAF_INPUTS, [("Through", "float3")]),
        ("weather", plants.WEATHER, plants.WEATHER_INPUTS, [("RoughOut", "float")]),
        ("leaf weather", plants.WEATHER_LEAF, plants.WEATHER_LEAF_INPUTS, [("RoughOut", "float"), ("ThroughOut", "float3")]),
    ]
    for name, code, inputs, outputs in cases:
        with tempfile.TemporaryDirectory() as tmp:
            src = Path(tmp) / "plant.frag"
            src.write_text(wrap(code, inputs, outputs))
            r = subprocess.run([glslang, "-D", "-V", "-S", "frag", "-e", "main", "-o", str(Path(tmp) / "o.spv"), str(src)], capture_output=True, text=True)
            if r.returncode != 0:
                errors += 1
                print("ERROR: %s shader does not compile:\n%s" % (name, r.stdout[-3000:]))
    print("plant shaders: " + ("FAILED" if errors else "ok"))
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
