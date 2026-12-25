# Copyright AetherVoxel. All rights reserved.
"""
water_air_preview.py - the sea from the air without Unreal: runs the real surface node of M_AVWater (av_water_hlsl.py) on
the GPU driver at hand (Mesa's software one will do) under a simple sky, to judge patterns and shimmer before a test in game.

    python Tools/water_air_preview.py OUT_DIR [--root OTHER_CHECKOUT] [--burst] [--mirror]

Light is only roughly Unreal's: a sky gradient with clouds, the sun's GGX lobe, the water's colour from its coefficients.
--mirror reflects as Lumen does (a mirror, whatever the roughness); the default spreads the reflection by the roughness,
as the sky light does. --burst writes frames and poses in AV.Player.AirTest's layout for Tools/water_flicker.py.
Needs glslangValidator, spirv-cross, moderngl, numpy and Pillow.
"""

import argparse
import re
import subprocess
import sys
import tempfile
from pathlib import Path

import moderngl
import numpy as np
from PIL import Image

HERE = Path(__file__).resolve().parent
RADIUS = 500000.0
#        name     height  pitch  metres a second  wind
SCENES = [("sun_60", 60.0, -12.0, 100.0, 6.0), ("sun_300", 300.0, -22.0, 100.0, 6.0), ("sun_1000", 1000.0, -25.0, 200.0, 6.0),
          ("sun_3000", 3000.0, -30.0, 600.0, 6.0), ("sun_10000", 10000.0, -30.0, 2000.0, 6.0), ("windy_600", 600.0, -30.0, 100.0, 12.0), ("down_600", 600.0, -62.0, 100.0, 6.0),
          ("lake_300", 300.0, -30.0, 100.0, 5.0), ("away_300", 300.0, -15.0, 100.0, 6.0)]

MAIN = r"""
cbuffer Cam { float4 EyeL; float4 Fwd; float4 Right; float4 Up; float4 Sun; float4 Misc; float4 Origin; float4 OriginWide; float4 Knobs; float4 East; float4 North; float4 Zenith; };
float3 Turn(float3 v) { return East.xyz * v.x + North.xyz * v.y + Zenith.xyz * v.z; } // this picture's axes to the planet's
// Eye: metres relative to the origin point on the sphere; Misc: tan half fov, aspect, time, radius; Knobs: wind, chop, lake, mirror
float H31(float3 p) { p = frac(p * 0.1031); p += dot(p, p.zyx + 31.32); return frac((p.x + p.y) * p.z); }
float N3(float3 p) { float3 i = floor(p), f = p - i; f = f * f * (3 - 2 * f);
  return lerp(lerp(lerp(H31(i), H31(i + float3(1,0,0)), f.x), lerp(H31(i + float3(0,1,0)), H31(i + float3(1,1,0)), f.x), f.y),
              lerp(lerp(H31(i + float3(0,0,1)), H31(i + float3(1,0,1)), f.x), lerp(H31(i + float3(0,1,1)), H31(i + float3(1,1,1)), f.x), f.y), f.z); }
float3 SkyAt(float3 D, float3 At, float3 Nz) {
  float e = saturate(dot(D, Nz));
  float3 c = lerp(float3(0.75, 0.85, 1.0), float3(0.12, 0.27, 0.62), pow(e, 0.45));
  if (At.z < 1400 && e > 0.02) { float3 q = At + D * ((1500 - At.z) / e); float n = N3(q / 900) * 0.6 + N3(q / 300) * 0.3 + N3(q / 90) * 0.1;
    c = lerp(c, float3(1.15, 1.12, 1.08), smoothstep(0.55, 0.68, n) * saturate(e * 8)); }
  return c;
}
float4 main(float2 Uv : TEXCOORD0) : SV_Target0 {
  float2 s = float2(Uv.x * 2 - 1, (1 - Uv.y * 2) / Misc.y) * Misc.x;
  float3 D = Fwd.xyz + Right.xyz * s.x + Up.xyz * s.y; float zlen = 1 / length(D); D = normalize(D);
  float R = Misc.w; float3 C = float3(0, 0, -R); float3 O = EyeL.xyz - C;
  float h = length(O) - R; float b = dot(O, D); float q = b * b - h * (2 * R + h);
  float3 SunD = Sun.xyz;
  if (b > 0 || q < 0) return float4(SkyAt(D, float3(EyeL.xy, h), normalize(O)) + 20 * pow(saturate(dot(D, SunD)), 20000), 1);
  float t = h * (2 * R + h) / (-b + sqrt(q));
  float3 P = EyeL.xyz + D * t; float3 N = normalize(P - C);
  float3 BaseO = 0, EmO = 0, ScatO = 0, AbsO = 0; float RoughO = 0, OpO = 0, SpecO = 0;
  float3 SunE = float3(1.0, 0.94, 0.85) * 4.0;
  float3 FoamL = (SunE * saturate(dot(N, SunD)) + float3(0.4, 0.55, 0.8)) / 3.14159;
  float3 Nw = CALL; Nw = float3(dot(Nw, East.xyz), dot(Nw, North.xyz), dot(Nw, Zenith.xyz));
  float3 V = -D; float NV = saturate(dot(Nw, V)); float F = 0.02 + 0.98 * pow(1 - NV, 5);
  float3 Ref = 0;
  float a = RoughO * RoughO;
  if (Knobs.w > 0.5) Ref = SkyAt(reflect(D, Nw), P + float3(0, 0, 1), N);
  else { float3 X = normalize(cross(N, float3(0.3, 1, 0.1))), Y = cross(N, X);
    for (int k = 0; k < 48; ++k) { float u = (k + 0.5) / 48, ph = k * 2.399963; float r = a * sqrt(u / (1 - u * 0.97)); float3 M = normalize(Nw + (X * cos(ph) + Y * sin(ph)) * r); float3 d = reflect(D, M); d += N * max(0, 0.02 - dot(d, N)); Ref += SkyAt(normalize(d), P + float3(0,0,1), N) / 48; } }
  float3 HV = normalize(V + SunD); float NH = saturate(dot(Nw, HV)), NL = saturate(dot(Nw, SunD));
  float a2 = max(a * a, 1e-6); float dd = NH * NH * (a2 - 1) + 1; float Dg = a2 / (3.14159 * dd * dd);
  float vis = 0.5 / max(NL * (NV * (1 - a) + a) + NV * (NL * (1 - a) + a), 1e-4);
  float Fs = 0.02 + 0.98 * pow(1 - saturate(dot(V, HV)), 5);
  float3 Glint = SunE * Dg * vis * Fs * NL;
  float3 Vol = ScatO / (ScatO + AbsO) * (SunE * saturate(dot(N, SunD)) * 0.25 + 0.35) * (1 - F) * (1 - OpO);
  float3 c = Vol + Ref * F * (1 - OpO) + Glint * (1 - OpO) + EmO + OpO * BaseO * SunE * saturate(dot(N, SunD)) / 3.14159;
  float air = 1 - exp(-t / 60000); c = lerp(c, float3(0.5, 0.65, 0.9), air);
  return float4(c, 1);
}
"""


def build(root):
    sys.dont_write_bytecode = True
    for m in ("av_water_hlsl", "check_terrain_hlsl"):
        sys.modules.pop(m, None)
    sys.path[:0] = [str(root / "Tools/Editor"), str(root / "Tools")]
    import av_water_hlsl
    import check_terrain_hlsl
    setup = (root / "Tools/Editor/av_setup_environment.py").read_text()
    call = re.search(r"av_water_hlsl\.water_shade_hlsl\(\),\s*\[(.*?)\], F3,\s*\[(.*?)\]\)", setup, re.S)
    names = re.findall(r'"(\w+)"', call.group(1))
    vectors = {"LocalCm", "Org", "N", "WP", "RipC", "RipAX", "RipAY", "Vcam", "ScatBase", "FoamLight", "AbsC", "LakeAbs", "LakeScat", "InlC", "InlAX", "InlAY", "FoamSky", "OrgWide", "WindWay"}
    args = [("float3" if n in vectors else "float", n) for n in names if not n.endswith("Tex")]
    texs = [("Texture2D", n, True) for n in names if n.endswith("Tex")]
    outs = [("float3" if k == "F3" else "float", n) for n, k in re.findall(r'\("(\w+)", (F\d)\)', call.group(2))]
    node = check_terrain_hlsl.wrap_node(av_water_hlsl.water_shade_hlsl(), args, texs, outs, "float3", "frag")
    node = node[: node.rindex("float4 main()")]
    value = {
        "LocalCm": "Turn(P) * 100", "Org": "Origin.xyz", "OrgWide": "OriginWide.xyz", "N": "Turn(N)", "T": "Misc.z", "Depth": "t * zlen * 100", "Chop": "Knobs.y", "Rough": "0.04", "WP": "Turn(P) * 100",
        "RipAX": "float3(1,0,0)", "RipAY": "float3(0,1,0)", "Vcam": "-Turn(D)", "MinReflectUp": "0.087", "ScatBase": "float3(0.0025,0.010,0.014)", "AbsC": "float3(0.35,0.065,0.035)",
        "LakeAbs": "float3(0.23,0.145,0.185)", "LakeScat": "float3(0.008,0.013,0.0135)", "Lake": "Knobs.z", "FoamCrisp": "1", "FoamMode": "1", "MinRough": "0.08", "FoamLight": "FoamL",
        "FoamSky": "float3(0.4,0.55,0.8) * 0.2", "FoamAlbedo": "0.6", "WaterSpec": "0.25", "WindMs": "Knobs.x", "WindWay": "Turn(normalize(float3(0.8,0.6,0)))", "CoefScale": "1.0", "MaxRough": "0.45",
        "InlAX": "float3(1,0,0)", "InlAY": "float3(0,1,0)", "CausticCrisp": "1", "RipInv": "0.0002", "RipTexel": "0.005", "ExpInv": "1",
    }
    call_args = [value.get(n, "(float3)0" if k == "float3" else "0") for k, n in args]
    for _, n, _ in texs:
        call_args += ["I_" + n, "I_%sSampler" % n]
    call_args += [{"BaseOut": "BaseO", "RoughOut": "RoughO", "OpacityOut": "OpO", "EmissiveOut": "EmO", "ScatterOut": "ScatO", "SpecOut": "SpecO", "AbsOut": "AbsO"}[n] for _, n in outs]
    src = "struct ViewShim { float4x4 ViewToClip; float4 ViewSizeAndInvSize; };\ncbuffer ViewParams { ViewShim View; };\n"
    src += "float4 Texture2DSampleLevel(Texture2D Tx, SamplerState Sm, float2 Uv, float Mip) { return Tx.SampleLevel(Sm, Uv, Mip); }\n"
    run = "Custom0(" + ", ".join(call_args) + ")"
    # The water's body is a node of its own (before 2026-12-25 the surface node gave its colours too).
    extra = re.search(r"av_water_hlsl\.water_body_hlsl\(\),\s*\[(.*?)\], F3", setup, re.S)
    body = ""
    if extra:
        names = re.findall(r'"(\w+)"', extra.group(1))
        args = [("float3" if n in vectors else "float", n) for n in names if not n.endswith("Tex")]
        body = check_terrain_hlsl.wrap_node(av_water_hlsl.water_body_hlsl(), args, [t for t in texs if t[1] in names], [("float3", "AbsOut")], "float3", "frag")
        body = body[body.index("struct AVBodyFns") : body.rindex("float4 main()")].replace("Custom0(", "Body0(")
        fill = [value.get(n, "(float3)0" if k == "float3" else "0") for k, n in args]
        for _, n, _ in texs:
            fill += ["I_" + n, "I_%sSampler" % n] if n in names else []
        run += "; ScatO = Body0(" + ", ".join(fill + ["AbsO"]) + ")"
    src += node + body + MAIN.replace("CALL", run)
    with tempfile.TemporaryDirectory() as tmp:
        f = Path(tmp) / "w.frag"
        f.write_text(src)
        r = subprocess.run(["glslangValidator", "-D", "-V", "-S", "frag", "-e", "main", "--auto-map-bindings", "-o", tmp + "/o.spv", str(f)], capture_output=True, text=True)
        if r.returncode:
            sys.exit(r.stdout[-3000:])
        return subprocess.run(["spirv-cross", tmp + "/o.spv", "--version", "430", "--no-es", "--combined-samplers-inherit-bindings"], capture_output=True, text=True, check=True).stdout


def cam(metres, height, pitch, heading):
    a, p = metres / (RADIUS + height), np.radians(pitch)
    ahead0 = np.array([np.cos(heading), np.sin(heading), 0.0])
    z = np.array([0, 0, 1.0])
    up = z * np.cos(a) + ahead0 * np.sin(a)
    ahead = ahead0 * np.cos(a) - z * np.sin(a)
    return up * (RADIUS + height), ahead * np.cos(p) + up * np.sin(p), up * np.cos(p) - ahead * np.sin(p)


def main():
    a = argparse.ArgumentParser()
    a.add_argument("out", type=Path)
    a.add_argument("--root", type=Path, default=HERE.parent)
    a.add_argument("--burst", action="store_true")
    a.add_argument("--mirror", action="store_true")
    a.add_argument("--scenes", default="")
    a.add_argument("--size", default="1280x720")
    a.add_argument("--place", default="-0.963,-0.009,0.268", help="where on the planet (up, planet axes): the waves' directions differ from place to place")
    a = a.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    w, h = map(int, a.size.split("x"))
    glsl = build(a.root.resolve())
    ctx = moderngl.create_context(standalone=True, backend="egl", require=430)
    glsl = re.sub(r"layout\(location = 0\) in vec2 (\w+);", r"in vec2 \1;", glsl)
    vin = re.search(r"in vec2 (\w+);", glsl).group(1)
    prog = ctx.program(vertex_shader="#version 430\nin vec2 p; out vec2 %s; void main(){ %s = vec2(p.x*.5+.5, .5-p.y*.5); gl_Position = vec4(p,0,1); }" % (vin, vin), fragment_shader=glsl)
    vao = ctx.vertex_array(prog, [(ctx.buffer(np.array([-1, -1, 3, -1, -1, 3], "f4").tobytes()), "2f", "p")])
    fbo = ctx.framebuffer([ctx.texture((w, h), 4, dtype="f4")])
    blocks = {n: prog[n] for n in prog if isinstance(prog[n], moderngl.UniformBlock)}
    bufs = {}
    for i, (n, b) in enumerate(blocks.items()):
        b.binding = i
        bufs[n] = ctx.buffer(reserve=b.size)
        bufs[n].bind_to_uniform_block(i)
        bufs[n].clear()
    view = next(n for n in blocks if "ViewParams" in n) if any("ViewParams" in n for n in blocks) else None
    camb = next(n for n in blocks if "Cam" in n)
    zenith = np.array([float(x) for x in a.place.split(",")])
    zenith /= np.linalg.norm(zenith)
    east = np.cross([0.0, 0.0, 1.0], zenith) if abs(zenith[2]) < 0.999 else np.array([1.0, 0.0, 0.0])
    east /= np.linalg.norm(east)
    north = np.cross(zenith, east)
    sun_el = np.radians(45.0)
    sun = np.array([np.cos(sun_el), 0, np.sin(sun_el)])

    def render(eye, fwd, up, t, wind, lake):
        base = np.array([0, 0, RADIUS])
        spot = zenith * RADIUS
        chop = float(np.clip(0.25 + 0.75 * (wind / 10) ** 2, 0.25, 2.2)) * (0.25 if lake else 1.0)
        right = np.cross(up, fwd) * -1  # this script's world is right-handed
        d = np.array([*(eye - base), 0, *fwd, 0, *right, 0, *up, 0, *sun, 0, 1.0, w / h, t, RADIUS, *(spot % 1024), 0, *(spot % 65536), 0, wind, chop, 1.0 if lake else 0.0, 1.0 if a.mirror else 0.0, *east, 0, *north, 0, *zenith, 0], "f4")
        bufs[camb].write(d.tobytes())
        if view:
            v = np.zeros(20, "f4")
            v[0], v[5], v[16], v[17] = 1.0, w / h, w, h
            bufs[view].write(v.tobytes())
        fbo.use()
        vao.render()
        img = np.frombuffer(fbo.read(components=3, dtype="f4"), "f4").reshape(h, w, 3)[::-1]
        img = np.nan_to_num(img, nan=50.0)
        img = np.clip(img * 0.9, 0, None)
        img = img * (2.51 * img + 0.03) / (img * (2.43 * img + 0.59) + 0.14)  # ACES fit
        return Image.fromarray((np.clip(img, 0, 1) ** (1 / 2.2) * 255 + 0.5).astype("u1"))

    head = "frame,eye_x,eye_y,eye_z,fwd_x,fwd_y,fwd_z,up_x,up_y,up_z,level,fov\n"
    row = lambda i, c: "%d,%s,%r,90\n" % (i, ",".join("%.9f" % x for v in c for x in v), RADIUS)
    for name, height, pitch, speed, wind in SCENES:
        if a.scenes and name not in a.scenes.split(","):
            continue
        heading = np.pi * 0.75 if name.startswith("away") else 0.0
        lake = name.startswith("lake")
        c = cam(0, height, pitch, heading)
        render(*c, 100.0, wind, lake).save(a.out / (name + "_still_00.png"))
        if a.burst:
            Image.new("RGB", (w, h), (255, 0, 255)).save(a.out / (name + "_mask_00.png"))
            (a.out / (name + "_mask.csv")).write_text(head + row(0, c))
            for b, v in (("hold", 0.0), ("slow", speed)):
                text = head
                for i in range(6):
                    c = cam(v * i / 60, height, pitch, heading)
                    text += row(i, c)
                    render(*c, 100.0 + i / 60, wind, lake).save(a.out / ("%s_%s_%02d.png" % (name, b, i)))
                (a.out / ("%s_%s.csv" % (name, b))).write_text(text)
        print(name)


if __name__ == "__main__":
    main()
