# Copyright AetherVoxel. All rights reserved.
"""
av_setup_environment.py - builds the environment materials AVVoxel and AVRender look for.

Run inside the Unreal Editor (Python Editor Script Plugin enabled):
    Tools > Execute Python Script...  ->  Tools/Editor/av_setup_environment.py
or from the Output Log's Python console:
    py "D:/AetherVoxel/Tools/Editor/av_setup_environment.py"
Optional flags (Python console only): --ground-size=1024 (ground textures; default 2048, about
320 MB of video memory), --flat-ground (no ground textures: the old noise-only layers).

It creates or rebuilds, under /Game/AVRender/Materials:
  M_AVTerrain                 triplanar terrain for the voxel mesh (AV.Voxel.Material default)
  M_AVWater                   Single Layer Water for the ocean and lakes (waves displaced from
                              AVWater.h, interactive ripples and foam from AVRender)
  M_AVUnderwater              post-process: the view near and under water
  M_AVSpray                   splash droplets
  M_AVIce                     frozen lakes
  M_AVVegetationPlaceholder   tinted stand-in for vegetation types with no mesh bound yet
M_AVTerrain also reads MPC_AVSky (created here if missing; see av_mpc.py and av_setup_sky.py)
for ground wetness and snow cover from the weather.

How M_AVTerrain reads the voxel mesh (contract with AVVoxel's UploadChunk):
  Custom primitive data 0-7   palette: the AV terrain material id of each of the chunk's 8 slots
  Vertex colour RGBA, UV0 xy, UV1 xy   weight of slots 0-3, 4-5, 6-7 (sum to 1, linear)
  Custom primitive data 8-10  chunk origin in frame-local metres, mod 1024 (texture space)
  Custom primitive data 11    chunk LOD (coarse chunks drop micro detail)
  MPC_AVSky.PlanetCentre      planet-relative position for the far field (km-scale variation)
Texture space is (pixel - object position) in metres + origin mod 1024, so every tiling period
must divide 1024 m: then textures and noise are seamless across chunks and never jitter far from
the world origin.

Each material id has its own generated 2K surface (relief, colour, normal, roughness, occlusion) in
/Game/AVRender/Textures, baked by UAVGroundTextureBaker from Pure/AVGroundTextures.h; the bake is
kept until the generator's version changes. Without it a layer is drawn from the noise-only
description in av_terrain_layers.json.
"""

import hashlib
import json
import math
import os
import re
import sys

import unreal

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import av_mpc  # noqa: E402  (shared sky/weather parameters: wetness and snow cover)
import av_usage  # noqa: E402
import av_trails  # noqa: E402  (footprints, tracks and trampled grass; assets from av_setup_trails.py)
MAT_DIR = "/Game/AVRender/Materials"
TEX_DIR = "/Game/AVRender/Textures"
GROUND_ARRAYS = ("TA_AVGround_ColourHeight", "TA_AVGround_NormalRoughAo")   # UAVGroundTextureBaker writes both

MEL = unreal.MaterialEditingLibrary
EAL = unreal.EditorAssetLibrary
TOOLS = unreal.AssetToolsHelpers.get_asset_tools()
F1, F2, F3, F4 = (unreal.CustomMaterialOutputType.CMOT_FLOAT1, unreal.CustomMaterialOutputType.CMOT_FLOAT2,
                  unreal.CustomMaterialOutputType.CMOT_FLOAT3, unreal.CustomMaterialOutputType.CMOT_FLOAT4)


def log(msg):
    unreal.log("[AetherVoxel] " + msg)


def warn(msg):
    unreal.log_warning("[AetherVoxel] " + msg)


# --------------------------------------------------------------------------------------------
# Helpers
# --------------------------------------------------------------------------------------------

def fresh_material(name):
    """Create the material from scratch, replacing any existing one.

    Clearing an existing material with delete_all_material_expressions keeps its Single Layer
    Water output node, so a re-run added a second one and M_AVWater failed to compile (the ocean
    fell back to the grey default material). Deleting and recreating the asset avoids that."""
    path = MAT_DIR + "/" + name
    if EAL.does_asset_exist(path) and not EAL.delete_asset(path):
        warn("could not delete %s to rebuild it; clearing it in place instead" % path)
        mat = EAL.load_asset(path)
        MEL.delete_all_material_expressions(mat)
        return mat
    return TOOLS.create_asset(name, MAT_DIR, unreal.Material, unreal.MaterialFactoryNew())


def node(mat, cls, x, y, **props):
    e = MEL.create_material_expression(mat, cls, x, y)
    for k, v in props.items():
        e.set_editor_property(k, v)
    return e


def link(src, src_out, dst, dst_in):
    if not MEL.connect_material_expressions(src, src_out, dst, dst_in):
        warn("could not connect %s.%s -> %s.%s" % (src.get_name(), src_out, dst.get_name(), dst_in))


def link_any(src, src_out, dst, names):
    """Connect to the first input name the engine accepts (display names differ by version)."""
    for n in names:
        if MEL.connect_material_expressions(src, src_out, dst, n):
            return
    warn("could not connect %s -> %s (%s)" % (src.get_name(), dst.get_name(), "/".join(names)))


def wave_time(mat, x, y):
    """The water's clock: the engine Time node, or the game thread's world time (WaveTime, set every
    frame by UAVWaterSubsystem) when UseWaveTime is 1 (AV.Water.CpuWaveTime). The physics samples the
    waves at UWorld::GetTimeSeconds(); if the material's Time ever ran on another clock, the surface
    drawn and the surface swum in (and the underwater view's side test) would drift apart."""
    t = node(mat, unreal.MaterialExpressionTime, x, y)
    wt = node(mat, unreal.MaterialExpressionScalarParameter, x, y + 40, parameter_name="WaveTime", default_value=0.0)
    use = node(mat, unreal.MaterialExpressionScalarParameter, x, y + 80, parameter_name="UseWaveTime", default_value=0.0)
    lerp = node(mat, unreal.MaterialExpressionLinearInterpolate, x + 200, y)
    link(t, "", lerp, "A")
    link(wt, "", lerp, "B")
    link(use, "", lerp, "Alpha")
    return lerp


def to_prop(src, src_out, prop):
    if not MEL.connect_material_property(src, src_out, prop):
        warn("could not connect %s.%s -> %s" % (src.get_name(), src_out, prop))


def custom(mat, x, y, desc, code, inputs, out_type, extra_outputs=()):
    c = node(mat, unreal.MaterialExpressionCustom, x, y)
    c.set_editor_property("description", desc)
    c.set_editor_property("code", code)
    c.set_editor_property("output_type", out_type)
    ins = []
    for n in inputs:
        ci = unreal.CustomInput()
        ci.set_editor_property("input_name", n)
        ins.append(ci)
    c.set_editor_property("inputs", ins)
    outs = []
    for n, t in extra_outputs:
        co = unreal.CustomOutput()
        co.set_editor_property("output_name", n)
        co.set_editor_property("output_type", t)
        outs.append(co)
    c.set_editor_property("additional_outputs", outs)
    return c


def cpd_scalar(mat, name, index, default, x, y):
    return node(mat, unreal.MaterialExpressionScalarParameter, x, y, parameter_name=name,
                default_value=default, use_custom_primitive_data=True, primitive_data_index=index)


def append(mat, a, a_out, b, b_out, x, y):
    n = node(mat, unreal.MaterialExpressionAppendVector, x, y)
    link(a, a_out, n, "A")
    link(b, b_out, n, "B")
    return n


def texture_space_inputs(mat, x, y):
    """(pixel - object position) in cm, and the chunk origin mod 1024 m from CPD 8-10."""
    wp = node(mat, unreal.MaterialExpressionWorldPosition, x, y)
    op = node(mat, unreal.MaterialExpressionObjectPositionWS, x, y + 80)
    local = node(mat, unreal.MaterialExpressionSubtract, x + 200, y + 40)
    link(wp, "", local, "A")
    link(op, "", local, "B")
    ox = cpd_scalar(mat, "OriginX", 8, 0.0, x, y + 180)
    oy = cpd_scalar(mat, "OriginY", 9, 0.0, x, y + 260)
    oz = cpd_scalar(mat, "OriginZ", 10, 0.0, x, y + 340)
    oxy = append(mat, ox, "", oy, "", x + 200, y + 220)
    org = append(mat, oxy, "", oz, "", x + 340, y + 260)
    return local, org


def wide_origin(mat, x, y):
    """The same origin mod 65536 m (CPD 11-13), for patterns that must not repeat every kilometre."""
    ox = cpd_scalar(mat, "WideX", 11, 0.0, x, y)
    oy = cpd_scalar(mat, "WideY", 12, 0.0, x, y + 80)
    oz = cpd_scalar(mat, "WideZ", 13, 0.0, x, y + 160)
    return append(mat, append(mat, ox, "", oy, "", x + 200, y + 40), "", oz, "", x + 340, y + 80)


def finish(mat):
    MEL.layout_material_expressions(mat)
    MEL.recompile_material(mat)
    EAL.save_loaded_asset(mat)
    log("saved " + mat.get_path_name())
    av_usage.check(mat)


def hlsl_array(kind, name, values, fmt):
    return "static const %s %s[%d] = {%s};\n" % (kind, name, len(values), ", ".join(fmt(v) for v in values))


# Shared HLSL: periodic integer-hash value noise. Period P is in lattice cells; at frequency F
# cells per metre the pattern repeats every 1024 m when P = 1024 * F.
from av_snow_hlsl import NOISE_HLSL, TERRAIN_WEATHER_HLSL, TERRAIN_WEATHER_INPUTS  # noqa: E402  (plain Python: CI compiles it)


# --------------------------------------------------------------------------------------------
# Terrain
# --------------------------------------------------------------------------------------------

def load_layers():
    with open(os.path.join(HERE, "av_terrain_layers.json"), "r") as f:
        return json.load(f)["layers"]


def srgb_to_linear(c):
    c = c / 255.0
    return c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4


# Layer "pattern" key: procedural cut-stone looks for ruin materials (see Docs/Ruins.md).
PATTERNS = {"ashlar": 1, "polished": 2}

# Ruin stone. "Up" is away from the planet centre (MPC_AVSky.PlanetCentre), so block courses are
# level with the ground, never with +Z. Joints run along a horizontal axis pair (H1, H2) that is
# fixed over a site: a wall picks the axis it faces least (box projection), a column's joints jump
# where its facing crosses 45 degrees, which reads as one more vertical joint. Tops are paved.
# No derivatives (Lumen/HWRT hit shaders have none): fades with the chunk LOD instead.
CUT_STONE_HLSL = r"""
if (PatA + PatP > 1e-3 * Wsum)
{
    float3 Upv = normalize(WP - Centre.xyz);
    float Fade = saturate(Detail * 1.5);
    if (PatA > 1e-3 * Wsum)
    {
        float a = PatA / Wsum * Fade;
        float3 H1 = normalize(cross(Upv, abs(Upv.z) < 0.9 ? float3(0, 0, 1) : float3(1, 0, 0)));
        float3 H2 = cross(Upv, H1);
        bool Top = abs(dot(Nv, Upv)) > 0.7;
        float3 Ta = Top ? H1 : (abs(dot(Nv, H1)) > abs(dot(Nv, H2)) ? H2 : H1);
        float3 Tb = Top ? H2 : Upv;
        float Ch = Top ? 0.9 : 0.55;              // course height (paving width on tops), m
        const float Bl = 1.15;                     // block length, m
        float v = dot(Pm, Tb) / Ch;
        float ci = floor(v);
        float u = dot(Pm, Ta) / Bl + Nz.Hash(float3(ci, 7.0, 3.0), 65536.0);   // running bond
        float bi = floor(u);
        float fu = u - bi, fv = v - ci;
        float du = min(fu, 1.0 - fu) * Bl, dv = min(fv, 1.0 - fv) * Ch;
        float e = min(du, dv);
        float Joint = 1.0 - smoothstep(0.012, 0.04, e);
        float Bevel = 1.0 - smoothstep(0.0, 0.07, e);
        float Rnd = Nz.Hash(float3(bi, ci, 11.0), 65536.0);
        // Chamfer: the face rolls away towards its nearest joint.
        float3 Tilt = du < dv ? Ta * (fu < 0.5 ? -1.0 : 1.0) : Tb * (fv < 0.5 ? -1.0 : 1.0);
        Alb *= lerp(1.0, (0.84 + 0.32 * Rnd) * lerp(1.0, 0.42, Joint), a);
        Rgh = lerp(Rgh, saturate(Rgh + 0.12 * Joint + (Rnd - 0.5) * 0.12), a);
        Occ *= lerp(1.0, 1.0 - 0.5 * Joint, a);
        Nw = normalize(Nw + Tilt * (0.6 * Bevel * a));
    }
    if (PatP > 1e-3 * Wsum)
    {
        // Polished dark stone: pale hairline veins, glossy faces with dull worn patches.
        float b = PatP / Wsum;
        float Vn = Nz.At(Pm + float3(13.0, 7.0, 3.0), 0.5) * 0.65 + Nz.At(Pm + float3(5.0, 11.0, 17.0), 2.0) * 0.35;
        float Vein = (1.0 - smoothstep(0.0, 0.02, abs(Vn - 0.5))) * Fade;
        Alb = lerp(Alb, Alb * (1.0 + 2.2 * Vein) + 0.015 * Vein, b);
        Rgh = lerp(Rgh, 0.18 + 0.25 * smoothstep(0.55, 0.8, Macro) + 0.15 * Vein, b);
    }
}
"""


GROUND_HLSL = r"""
// Generated ground textures (UAVGroundTextureBaker): one slice per material id - 1.
//   TexCH: colour (sRGB), height in alpha.  TexNR: normal xy, roughness, occlusion.
// Every sample passes its own gradients, so samples may sit in branches and ray tracing hit
// shaders (which have no derivatives) compile too.
#if PIXELSHADER
float3 Dx = ddx(Pm) * View.MaterialTextureDerivativeMultiply;
float3 Dy = ddy(Pm) * View.MaterialTextureDerivativeMultiply;
#else
float Foot = max(Depth * 0.01, 1.0) * 0.004;
float3 Dx = float3(Foot, Foot, 0), Dy = float3(0, Foot, Foot);
#endif
// One pixel on the ground, m: between its short side and the long one of a view along the ground.
#if PIXELSHADER
float PixelM = sqrt(max(length(ddx(Pm)) * length(ddy(Pm)), 1e-10));
#else
float PixelM = Foot;
#endif
// Projection planes: sharp weights, so most pixels need one plane only.
float3 Bw = abs(Nv);
Bw *= Bw; Bw *= Bw;
Bw = max(Bw / dot(Bw, 1.0) - 0.06, 0.0);
Bw /= dot(Bw, 1.0);

// Weights are known only at the vertices, half a metre apart, so a border between two materials ran in
// straight steps along the triangles (Kanpeki, 989e5cd: sand under a low sun). Noise finer than the
// triangles breaks it up. It acts only where materials mix, and fades before it is smaller than a pixel.
float Fray = 0.0;
float FrayK = saturate(2.0 - Depth * 0.01 / 60.0);
[branch] if (FrayK > 0.0 && max(max(max(W[0], W[1]), max(W[2], W[3])), max(max(W[4], W[5]), max(W[6], W[7]))) < 0.98)
{
    Fray = (Nz.At(Pm, 1.0) * 0.6 + Nz.At(Pm + 11.0, 4.0) * 0.4 - 0.5) * 2.4 * FrayK;
}

// The three heaviest slots.
int Top[3] = {0, 0, 0};
float TopW[3] = {-1.0, -1.0, -1.0};
[unroll] for (int k = 0; k < 8; ++k)
{
    int idf = clamp(int(Id[k] + 0.5), 0, NUM - 1);
    float w = W[k] > 0.001 ? W[k] + (lerp(F1, F2, frac(idf * 0.618034)) - 0.5) * 0.8 * FarK : -1.0;
    w += (idf & 1) != 0 ? Fray * max(W[k] * (1.0 - W[k]), 0.0) : -Fray * max(W[k] * (1.0 - W[k]), 0.0);
    if (w > TopW[0])      { TopW[2] = TopW[1]; Top[2] = Top[1]; TopW[1] = TopW[0]; Top[1] = Top[0]; TopW[0] = w; Top[0] = idf; }
    else if (w > TopW[1]) { TopW[2] = TopW[1]; Top[2] = Top[1]; TopW[1] = w; Top[1] = idf; }
    else if (w > TopW[2]) { TopW[2] = w; Top[2] = idf; }
}

AVGround Gs;
float3 Pt = Pm;
#if PIXELSHADER
// Parallax: near the eye the ground has depth. March the view ray through the heaviest layer's
// relief on the plane that faces it, and shift every sample to where the ray lands.
float ParK = saturate(1.6 - Depth * 0.01 / 7.0) * saturate(1.0 - Lod) * Parallax;
[branch] if (ParK > 0.01 && Top[0] > 0 && Top[0] != 29)
{
    int id0 = Top[0];
    float3 Vt = normalize(CamV);
    float Vn = max(dot(Vt, Nv), 0.3);
    float3 Slide = -(Vt - Nv * dot(Vt, Nv)) / Vn * (min(ReliefM[id0], 0.07) * ParK);
    int Plane = Bw.x > Bw.y ? (Bw.x > Bw.z ? 0 : 2) : (Bw.y > Bw.z ? 1 : 2);
    float2 U0 = Gs.Uv(Plane, Pm) / Tile[id0], U1 = Gs.Uv(Plane, Slide) / Tile[id0];
    float2 Gx = Gs.Uv(Plane, Dx) / Tile[id0], Gy = Gs.Uv(Plane, Dy) / Tile[id0];
    const int STEPS = 10;
    float Prev = 1.0, Tp = 0.0, Hit = 1.0;
    [loop] for (int i = 1; i <= STEPS; ++i)
    {
        float t = float(i) / float(STEPS);
        float Gap = (1.0 - t) - TexCH.SampleGrad(TexCHSampler, float3(U0 + U1 * t, id0 - 1), Gx, Gy).a;
        if (Gap <= 0.0)
        {
            Hit = lerp(Tp, t, Prev / max(Prev - Gap, 1e-4));
            break;
        }
        Prev = Gap;
        Tp = t;
    }
    Pt += Slide * Hit;
}
#endif

// Two copies of each layer, one turned 45 degrees and 1.41 x larger, trade places in patches a few
// metres wide, so the tile never shows as a grid.
float Swap = smoothstep(0.42, 0.58, Nz.At(Pm + 31.0, 0.125) * 0.7 + Mid * 0.3);
float4 LCH[3];
float4 LNR[3];
float3 LN[3];
float Hl[3];
float Hmax = -1.0;
[loop] for (int t3 = 0; t3 < 3; ++t3)
{
    int id = Top[t3];
    LCH[t3] = float4(Col[id], 0.5);
    LNR[t3] = float4(0.5, 0.5, Rough[id], 1.0);
    LN[t3] = Nv;
    Hl[t3] = -1.0;
    [branch] if (TopW[t3] > 0.001)
    {
        [branch] if (id > 0 && id != 29)
        {
            float4 Ch = 0, Nr = 0;
            float3 Ns = 0;
            [loop] for (int p = 0; p < 3; ++p)
            {
                float bw = p == 0 ? Bw.x : (p == 1 ? Bw.y : Bw.z);
                [branch] if (bw > 0.0)
                {
                    float2 uv = Gs.Uv(p, Pt) / Tile[id], gx = Gs.Uv(p, Dx) / Tile[id], gy = Gs.Uv(p, Dy) / Tile[id];
                    float4 c = 0, n = 0;
                    [branch] if (Swap < 0.995)
                    {
                        c = TexCH.SampleGrad(TexCHSampler, float3(uv, id - 1), gx, gy) * (1.0 - Swap);
                        n = TexNR.SampleGrad(TexNRSampler, float3(uv, id - 1), gx, gy);
                        n.xy = n.xy * 2.0 - 1.0;
                        n *= 1.0 - Swap;
                    }
                    [branch] if (Swap > 0.005)
                    {
                        // Integer matrix (1 1; -1 1) on half the scale keeps the 1024 m wrap.
                        float3 uvb = float3(Gs.Turn(uv) * 0.5 + 0.37, id - 1);
                        float2 gxb = Gs.Turn(gx) * 0.5, gyb = Gs.Turn(gy) * 0.5;
                        c += TexCH.SampleGrad(TexCHSampler, uvb, gxb, gyb) * Swap;
                        float4 nb = TexNR.SampleGrad(TexNRSampler, uvb, gxb, gyb);
                        nb.xy = nb.xy * 2.0 - 1.0;
                        nb.xy = float2(nb.x - nb.y, nb.x + nb.y) * 0.70711;
                        n += nb * Swap;
                    }
                    Ch += c * bw;
                    Nr += n * bw;
                    Ns += Gs.World(p, n.xy, Nv) * bw;
                }
            }
            // A tile only a few pixels wide shows nothing of its grain any more, only its own slow light and
            // dark over and over: rows of lines, turned 45 degrees where the second copy lies on top. Under a low
            // sun that was a herringbone over the whole beach from 300 m up (Kanpeki). Fade it to the layer's mean.
            float Keep = saturate((Tile[id] / PixelM - 12.0) / 40.0);
            LCH[t3] = float4(lerp(max(Mean[id], 0.01), Ch.rgb, Keep), lerp(0.5, Ch.a, Keep));
            // The gloss repeats as well, and against a low sun it shows long before the colour does: rows of lines over bare tundra
            // and snow, plain to see in the Roughness buffer (Kanpeki, 2026-12-31). It goes to its mean, the last mip, much earlier.
            float KeepR = saturate((Tile[id] / PixelM - 40.0) / 120.0);
            [branch] if (KeepR < 1.0)
            {
                Nr.z = lerp(TexNR.SampleLevel(TexNRSampler, float3(0.5, 0.5, id - 1), 16.0).z, Nr.z, KeepR);
            }
            LNR[t3] = float4(Nr.xyz, lerp(0.95, Nr.w, Keep));
            LN[t3] = normalize(lerp(Nv, normalize(Ns), Keep));
        }
        Hl[t3] = TopW[t3] + (LCH[t3].a - 0.5) * 0.6 * (1.0 - FarK);
        Hmax = max(Hmax, Hl[t3]);
    }
}
// Height blend: gravel stands out of sand, snow fills the hollows of rock.
float Win = lerp(0.12, 0.9, SoftK);
float Wsum = 0.0;
float3 Alb = 0, FarAlb = 0, Nsum = 0;
float Can = 0;
float Rgh = 0, Occ = 0, PatA = 0, PatP = 0;
float Matt = 0;
float3 Up = normalize(Pp);
float Steep = saturate((0.8 - abs(dot(Nv, Up))) / 0.35);
float AltM = length(Pp) * 0.01;
[loop] for (int t4 = 0; t4 < 3; ++t4)
{
    int id = Top[t4];
    float w = TopW[t4] > 0.001 ? max(Hl[t4] - (Hmax - Win), 0.0) : 0.0;
    [branch] if (w > 0.0)
    {
        float3 a = LCH[t4].rgb;
        // Past 25 m the relief blurs away and repeats could show: the same texture 7 x larger (and
        // turned) adds large, slow shape to the colour.
        float Broad = saturate(Depth * 0.01 / 40.0 - 0.6) * (1.0 - FarK);
        [branch] if (Broad > 0.0 && id > 0 && id != 29)
        {
            int Plane2 = Bw.x > Bw.y ? (Bw.x > Bw.z ? 0 : 2) : (Bw.y > Bw.z ? 1 : 2);
            float2 q = Gs.Uv(Plane2, Pm) / (Tile[id] * 16.0), qx = Gs.Uv(Plane2, Dx) / (Tile[id] * 16.0), qy = Gs.Uv(Plane2, Dy) / (Tile[id] * 16.0);
            float3 c = TexCH.SampleGrad(TexCHSampler, float3(Gs.Lean(q), id - 1), Gs.Lean(qx), Gs.Lean(qy)).rgb;
            a *= lerp(1.0, clamp(c / max(Mean[id], 0.01), 0.6, 1.5), 0.55 * Broad);
        }
        // Brighter, darker, drier and lusher patches tens of metres wide.
        a *= (0.84 + 0.32 * Macro) * lerp(float3(1.05, 1.0, 0.9), float3(0.95, 1.01, 1.05), F1);
        // Grass covers the grass layer up close and is no longer drawn from 40 to 90 m on. The scan under it is
        // half dry earth, so seen from the air every meadow was tan. The layer takes the colour of the grass that
        // stands on it: a little at the feet, nearly all of it where the last tufts end. Its light and dark stay.
        [branch] if (TurfNear[id] + TurfFar[id] > 0.0)
        {
            float Light = clamp(dot(a, float3(0.3, 0.6, 0.1)) / max(dot(Mean[id], float3(0.3, 0.6, 0.1)), 0.01), 0.55, 1.6);
            float3 Blades = TurfCol[id] * Light * lerp(float3(1.12, 1.0, 0.85), float3(0.92, 1.02, 1.0), Mid);
            // Between the tufts lies their own shade, less of it seen from afar. Without it the bare spots
            // came out four times as bright as the tufts, and two fifths of that was the sky mirrored in the soil: pale
            // mint (Kanpeki). Blades scatter that mirror, so it goes too.
            float Away = smoothstep(20.0, 95.0, Depth * 0.01);
            // No meadow is one green: dry, straw-coloured rises and steeper banks, deep green where water stays. At the feet
            // the tufts have one colour of their own, so the ground holds back there.
            float Dry = smoothstep(0.34, 0.72, Macro * 0.55 + Mid * 0.15 + F0 * 0.30 + 0.8 * saturate(1.0 - dot(Nv, Up) - 0.02));
            Blades *= lerp(float3(1.0, 1.0, 1.0), lerp(TurfWet[id], TurfDry[id], Dry), lerp(0.35, 1.0, Away));
            // Clumps with shade between them, where the tufts are too thin to hide the ground and past the last of them. Half a
            // metre here, six metres there: all of one size they looked like camouflage from 30 m up (Kanpeki, 2026-12-31).
            float Grain = saturate(2.0 - PixelM / 0.35);
            [branch] if (Grain > 0.0)
            {
                float Big1 = smoothstep(0.25, 0.75, Nz.Value(Pk / 31.0 + 37.0, 65536.0));
                float Clump = Nz.Value(Pk / 0.55 + 11.0, 65536.0) * lerp(0.50, 0.15, Big1) + Nz.Value(Pk / 1.7 + 23.0, 65536.0) * 0.30
                            + Nz.Value(Pk / 6.3 + 53.0, 65536.0) * lerp(0.20, 0.55, Big1);
                Blades *= lerp(1.0, lerp(0.68, 1.26, smoothstep(0.22, 0.78, Clump)), Grain * lerp(0.6, 1.0, saturate(Depth * 0.0005)));
            }
            // Between the tufts at your feet: short blades a few centimetres apart with dark between them, not a smooth lawn.
            float Fine = saturate(2.0 - PixelM / 0.012) * saturate(2.0 - Depth * 0.01 / 9.0);
            [branch] if (Fine > 0.0)
            {
                // Strokes 1.5 cm wide and 12 cm long that cross, along two axes and one turned 45 degrees, all bent (whole
                // waves to a metre, so that they meet where the 1024 m wrap).
                float3 Pb = Pm + 0.045 * sin(6.2831853 * (Pm.yzx + 0.10 * sin(6.2831853 * 2.0 * Pm.zxy))) + 0.006 * sin(6.2831853 * 3.0 * Pm.zxy);
                float Blade = max(Nz.Value(Pb * float3(64, 8, 64), 8192.0), max(Nz.Value(Pb.yzx * float3(64, 8, 64) + 71.0, 8192.0),
                                  Nz.Value(float3((Pb.x + Pb.z) * 48.0, (Pb.x - Pb.z) * 8.0, Pb.y * 48.0) + 37.0, 8192.0)));
                Blades *= lerp(1.0, lerp(0.35, 1.45, smoothstep(0.45, 0.95, Blade)), 0.8 * Fine);
            }
            a = lerp(a, Blades * lerp(0.3, 0.5, Away), lerp(TurfNear[id], TurfFar[id], Away));
            Matt += lerp(TurfNear[id], TurfFar[id], Away) * w;
        }
        // Bedding: rock on cliffs shows level layers, wandering a little, thick and thin.
        [branch] if (Strata[id] > 0.0 && Steep > 0.0)
        {
            float Lv = AltM + 2.2 * Macro + 0.5 * Mid;
            float Bed = Nz.Value(float3(Lv / 2.6, id, 0.5), 65536.0) * 0.6 + Nz.Value(float3(Lv / 0.7, id, 7.5), 65536.0) * 0.4;
            a *= lerp(1.0, lerp(float3(0.66, 0.62, 0.58), float3(1.26, 1.24, 1.18), smoothstep(0.25, 0.75, Bed)), Strata[id] * Steep * (1.0 - 0.7 * FarK));
        }
        // From a hundred metres on a scan has faded to its mean, and bare rock was a pale, even patch (Kanpeki, 2026-12-29): slabs
        // and faces from fifty metres down to five, lighter and darker. Each size goes before it is smaller than a pixel.
        float Crag = min(Strata[id] * 1.6, 1.0) * smoothstep(40.0, 160.0, Depth * 0.01) * (1.0 - FarK);
        [branch] if (Crag > 0.0)
        {
            float Dm2 = Depth * 0.01;
            float Slab = (Nz.Value(Pk / 47.0 + 3.0, 4096.0) - 0.5) * 0.9 + (Nz.Value(Pk / 15.0 + 29.0, 4096.0) - 0.5) * 0.8 * saturate(1.6 - Dm2 / 3000.0)
                       + (Nz.Value(Pk / 5.0 + 61.0, 4096.0) - 0.5) * 0.6 * saturate(1.6 - Dm2 / 900.0);
            a *= lerp(float3(1.0, 1.0, 1.0), lerp(float3(0.62, 0.62, 0.64), float3(1.26, 1.24, 1.20), smoothstep(-0.45, 0.45, Slab)), Crag);
        }
        Alb += a * w;
        FarAlb += FarCol[id] * w;
        Can += Canopy[id] * w;
        Rgh += LNR[t4].z * w;
        Occ += LNR[t4].w * w;
        Nsum += LN[t4] * w;
        PatA += Pattern[id] == 1 ? w : 0.0;
        PatP += Pattern[id] == 2 ? w : 0.0;
        Wsum += w;
    }
}
Wsum = max(Wsum, 1e-4);
Alb /= Wsum; FarAlb /= Wsum; Rgh /= Wsum; Occ /= Wsum;
FarAlb *= lerp(float3(1.06, 1.0, 0.86), float3(0.9, 1.02, 1.07), F2) * (0.72 + 0.56 * Big);
float3 Nw = normalize(lerp(Nsum / Wsum, Nv, FarK) + Nv * 1e-3);
// Relief smaller than a pixel still scatters light: without this, distant ground glints.
Rgh = lerp(Rgh, max(Rgh, 0.6), saturate(Depth * 0.01 / 300.0) * 0.8);
"""

# Helpers of the textured ground: plane coordinates, the two turned copies, normals to world space.
GROUND_STRUCT_HLSL = r"""
struct AVGround
{
    float2 Uv(int p, float3 v) { return p == 0 ? v.zy : (p == 1 ? v.xz : v.xy); }
    float2 Turn(float2 v) { return float2(v.x + v.y, v.y - v.x); }
    float2 Lean(float2 v) { return float2(2.0 * v.x + v.y, 2.0 * v.y - v.x); }
    // Whiteout blend: the texture's tilt is added to the surface's own on that plane.
    float3 World(int p, float2 n, float3 N)
    {
        float z = sqrt(saturate(1.0 - dot(n, n)));
        if (p == 0) return float3(z * N.x, n.y + N.y, n.x + N.z);
        if (p == 1) return float3(n.x + N.x, z * N.y, n.y + N.z);
        return float3(n.x + N.x, n.y + N.y, z * N.z);
    }
};
"""

PROCEDURAL_HLSL = r"""
const float E = 0.05;
float Fine = Nz.At(Pm, 1.0) * 0.6 + Nz.At(Pm, 4.0) * 0.4;
float Fx = Nz.At(Pm + float3(E, 0, 0), 1.0) * 0.6 + Nz.At(Pm + float3(E, 0, 0), 4.0) * 0.4;
float Fy = Nz.At(Pm + float3(0, E, 0), 1.0) * 0.6 + Nz.At(Pm + float3(0, E, 0), 4.0) * 0.4;
float Fz = Nz.At(Pm + float3(0, 0, E), 1.0) * 0.6 + Nz.At(Pm + float3(0, 0, E), 4.0) * 0.4;
float3 G = float3(Fx - Fine, Fy - Fine, Fz - Fine) / E;
G -= dot(G, Nv) * Nv;

// Height-blend: each slot's height = its weight + a layer-specific mix of the noise.
float H[8];
float Hmax = -1.0;
[unroll] for (int k = 0; k < 8; ++k)
{
    int id = clamp(int(Id[k] + 0.5), 0, NUM - 1);
    float v = lerp(Mid, Fine, frac(id * 0.618034));
    float vf = lerp(F1, F2, frac(id * 0.618034));
    H[k] = W[k] > 0.001 ? W[k] + (v - 0.5) * 0.5 * Bump[id] * (1.0 - FarK) + (vf - 0.5) * 0.8 * FarK : -1.0;
    Hmax = max(Hmax, H[k]);
}
float Win = lerp(0.2, 0.9, SoftK);
float Wsum = 0.0;
float3 Alb = 0;
float3 FarAlb = 0;
float Can = 0;
float Rgh = 0;
float Matt = 0;
float Bmp = 0;
float Occ = 0;
float PatA = 0;
float PatP = 0;
[unroll] for (int k2 = 0; k2 < 8; ++k2)
{
    float w = max(H[k2] - (Hmax - Win), 0.0);
    int id = clamp(int(Id[k2] + 0.5), 0, NUM - 1);
    float3 a = Col[id] * (0.78 + 0.44 * Macro) * (0.88 + 0.24 * lerp(Mid, Fine, Detail));
    Alb += a * w;
    FarAlb += FarCol[id] * w;
    Can += Canopy[id] * w;
    Rgh += saturate(Rough[id] + (Fine - 0.5) * 0.15) * w;
    Bmp += Bump[id] * w;
    Occ += lerp(1.0, 0.75 + 0.25 * Fine, Bump[id]) * w;
    Wsum += w;
    // Procedural cut-stone patterns.
    PatA += (Pattern[id] == 1) ? w : 0.0;
    PatP += (Pattern[id] == 2) ? w : 0.0;
}
Wsum = max(Wsum, 1e-4);
Alb /= Wsum; FarAlb /= Wsum; Rgh /= Wsum; Bmp /= Wsum; Occ /= Wsum;
// Drier and warmer or lusher and cooler patches, brighter and darker regions.
FarAlb *= lerp(float3(1.06, 1.0, 0.86), float3(0.9, 1.02, 1.07), F2) * (0.72 + 0.56 * Big);
float3 Nw = normalize(Nv - G * (0.12 * Bmp * Detail));
"""


# Ground that rain sinks into: it gets dark, but no puddle stays on it.
DRAINING = ("Sand", "RedSand", "Gravel", "Ash", "Pumice", "Snow", "Regolith", "DarkRegolith")


def terrain_hlsl(layers, ground=None):
    """ground = [(relief m, mean r, g, b)] per material id when the baked textures exist, else None."""
    n = len(layers)
    tables = ""
    tables += hlsl_array("float3", "Col", [[srgb_to_linear(c) for c in L["color_srgb"]] for L in layers],
                         lambda v: "float3(%.4f, %.4f, %.4f)" % tuple(v))
    tables += hlsl_array("float3", "FarCol", [[srgb_to_linear(c) for c in L.get("far_color_srgb", L["color_srgb"])] for L in layers],
                         lambda v: "float3(%.4f, %.4f, %.4f)" % tuple(v))
    # turf: colour of the low plants that hide the layer, and how much of it they hide at the feet and past their reach
    turf = [L.get("turf", {}) for L in layers]
    tables += hlsl_array("float3", "TurfCol", [[srgb_to_linear(c) for c in t.get("color_srgb", [0, 0, 0])] for t in turf],
                         lambda v: "float3(%.4f, %.4f, %.4f)" % tuple(v))
    # What dry rises and damp hollows do to the colour of the blades. Straw has less far to go than green grass: with the same
    # steps it was rust on the rises and a lawn in the hollows (Kanpeki, 2026-12-31).
    tables += hlsl_array("float3", "TurfWet", [t.get("wet", [0.74, 0.88, 0.86]) for t in turf], lambda v: "float3(%.2f, %.2f, %.2f)" % tuple(v))
    tables += hlsl_array("float3", "TurfDry", [t.get("dry", [1.62, 1.20, 1.42]) for t in turf], lambda v: "float3(%.2f, %.2f, %.2f)" % tuple(v))
    tables += hlsl_array("float", "TurfNear", [float(t.get("near", 0.0)) for t in turf], lambda v: "%.2f" % v)
    tables += hlsl_array("float", "TurfFar", [float(t.get("far", 0.0)) for t in turf], lambda v: "%.2f" % v)
    tables += hlsl_array("float", "Canopy", [float(L.get("canopy", 0.0)) for L in layers], lambda v: "%.2f" % v)
    tables += hlsl_array("float", "Rough", [L["roughness"] for L in layers], lambda v: "%.3f" % v)
    tables += hlsl_array("float", "Bump", [L["bumpiness"] for L in layers], lambda v: "%.3f" % v)
    tables += hlsl_array("float", "Tile", [float(L["tiling_m"]) for L in layers], lambda v: "%.1f" % v)
    tables += hlsl_array("float", "Drains", [1.0 if L["name"] in DRAINING else 0.0 for L in layers], lambda v: "%.1f" % v)
    tables += hlsl_array("int", "Pattern", [PATTERNS.get(L.get("pattern", ""), 0) for L in layers], lambda v: "%d" % v)
    use_arrays = ground is not None
    if use_arrays:
        tables += hlsl_array("float", "ReliefM", [g[0] for g in ground], lambda v: "%.4f" % v)
        tables += hlsl_array("float3", "Mean", [g[1:4] for g in ground], lambda v: "float3(%.4f, %.4f, %.4f)" % tuple(v))
        tables += hlsl_array("float", "Strata", [float(L.get("strata", 0.0)) for L in layers], lambda v: "%.2f" % v)

    code = NOISE_HLSL + (GROUND_STRUCT_HLSL if use_arrays else "") + "AVNoise Nz;\n" + tables + r"""
const int NUM = %d;
float3 Pm = LocalCm * 0.01 + Org;                 // texture-space metres (periodic in 1024)
float3 Nv = normalize(N);
float W[8] = {VC.r, VC.g, VC.b, VC.a, W45.x, W45.y, W67.x, W67.y};
float Id[8] = {P0, P1, P2, P3, P4, P5, P6, P7};
float Detail = 1.0 / (1.0 + max(Lod, 0.0));        // coarse chunks: less micro detail

// Shared noise fields (one set for all layers; layers differ by how they use them).
float Macro = Nz.At(Pm, 1.0 / 64.0) * 0.6 + Nz.At(Pm, 1.0 / 16.0) * 0.4;
float Mid = Nz.At(Pm, 0.25);

// Far field. Kilometres away nothing above is visible any more: the 1024 m texture space averages
// to one flat colour per layer, vegetation is no longer drawn (forest floor shows instead of
// canopy) and a vertex per 0.5-2 km turns layer edges into triangles. From orbit that read as
// flat colour islands with crisp outlines. So with distance (FarK: 1.5 km -> 13.5 km):
//  * each layer fades to its far colour (canopy green over forest floor, olive over scrub dirt),
//  * planet-scale noise on planet-relative metres (Pp: not periodic; float precision is ample
//    at kilometre scales and it is stable under origin rebasing) varies brightness and dryness,
//  * layer edges blend wider and meander with that noise instead of following triangles.
float FarK = saturate((Depth * 0.01 - 1500.0) / 12000.0);
// The grain that decides which layer lies on top is far smaller than a pixel from a few hundred metres up: there its average
// counts, a soft mix. Blended by grain all the way out, sand met silt in a line across the sea bed and a ring in every lake.
float SoftK = max(FarK, smoothstep(40.0, 350.0, Depth * 0.01));
float3 Pk = Pp * 0.01;
float F1 = Nz.Value(Pk / 1700.0, 4096.0);
float F2 = Nz.Value(Pk / 6100.0 + 17.0, 4096.0);
float F3 = Nz.Value(Pk / 23000.0 + 41.0, 4096.0);
float Big = F1 * 0.3 + F2 * 0.35 + F3 * 0.35;
float F0 = Nz.Value(Pk / 210.0 + 5.0, 4096.0);

"""
    code = code + (GROUND_HLSL if use_arrays else PROCEDURAL_HLSL) + CUT_STONE_HLSL + "\n"
    # Fill NUM by name: "A + B + C % n" formats only C, and CUT_STONE_HLSL may hold '%' (HLSL modulo).
    mud = next((L["id"] for L in layers if L["name"] == "Mud"), -1)
    code = code.replace("const int NUM = %d;", "const int NUM = %d;\nconst int MUD = %d;" % (n, mud), 1)

    code += r"""
// Trees are drawn out to 1.5 km (local packs) or 5 km (generated). Before the first of them stop, the
// ground under them turns the colour of their crowns, in crown-sized light and dark, so that a forest
// seen from the air goes on instead of ending in a line of bare floor.
float CanK = smoothstep(450.0, 1200.0, Depth * 0.01) * saturate(Can / Wsum);
float2 Step2 = 0.0; // metres a pixel covers, along and across the view
#if PIXELSHADER
Step2 = float2(length(ddx(Pp)), length(ddy(Pp))) * 0.01;
#endif
[branch] if (CanK > 0.0)
{
    // Crowns shade each other, so a canopy is darker than its leaves: bright tops, dark gaps. Each size of
    // light and dark leaves before it is smaller than a pixel; from orbit only the far colour is left.
    float Dm = Depth * 0.01;
    // The crowns are round, so the sun lights one side of each: without that a forest past the last tree was a smooth cloth.
    float Foot = max(sqrt(Step2.x * Step2.y), Dm * 0.0008);
    float Grove = saturate(2.0 - Foot / 9.0), OwnT, OwnG;
    float3 Bent = Pk + 3.5 * sin(Pk.yzx * 0.071 + 2.0 * sin(Pk.zxy * 0.023)); // no rows
    float4 T2 = Nz.Tops(Bent / 47.0 + 7.0, Nv, OwnG);
    // Each grove has its kind: narrow dark conifers, or broad crowns of two sizes. Crowns of one size read as cobblestones
    // (Kanpeki, 2026-12-31), so their outlines are bent and their gaps ragged as well.
    float Kind = frac(OwnG * 5.7), Cell = Kind < 0.35 ? 6.5 : (Kind < 0.75 ? 9.5 : 13.0);
    float3 Wavy = 0.13 * Cell * sin(Pk.zxy * (4.4 / Cell) + 3.0 * sin(Pk.yzx * (1.7 / Cell)));
    float4 T1 = Nz.Tops((Bent + Wavy) / Cell, Nv, OwnT);
    float Tree = saturate(2.0 - Foot * 2.9 / max(Cell, 8.0));
    float Gap = smoothstep(0.45, 0.95, T1.w + 0.35 * (Nz.Value(Pk / 2.1, 4096.0) - 0.5) * saturate(2.0 - Foot / 0.8));
    Nw = normalize(lerp(Nw, normalize(Nv + T1.xyz * (1.1 * Tree * (1.0 - 0.5 * smoothstep(0.5, 1.0, T1.w)))
                                         + T2.xyz * (0.3 * Grove * (1.0 - smoothstep(0.35, 0.9, T2.w)))), CanK));
    float Shade = lerp(0.66, lerp(1.0, 0.12, Gap) * (0.55 + 0.9 * frac(OwnT * 7.3)), Tree);
    Shade *= lerp(1.0, 0.8 + 0.5 * frac(OwnG * 3.1) - 0.2 * smoothstep(0.3, 1.0, T2.w), Grove);
    FarAlb *= lerp(1.0, lerp(float3(1.15, 1.03, 0.85), float3(0.72, 0.92, 0.95), Kind < 0.35 ? 0.9 : 0.6 * frac(OwnT * 13.7)), 0.8 * Grove * CanK);
    Shade *= (0.70 + 0.60 * Nz.Value(Pk / 140.0 + 9.0, 4096.0)) * (0.80 + 0.40 * Nz.Value(Pk / 450.0 + 3.0, 4096.0));
    FarAlb *= lerp(1.0, Shade, CanK * saturate(1.0 - (Dm - 5000.0) / 15000.0));
    Rgh = lerp(Rgh, 0.95, CanK); // leaves face every way: no sheen toward the sun
}
Alb = lerp(Alb, FarAlb, max(FarK * 0.85, CanK * 0.92));
Occ = lerp(Occ, 1.0, FarK);
// Mud holds water, rain or not: puddles a step or two long on its flats, with a dark wet margin. The mud of
// shores, bogs and the wet stretches of animal trails (AVPGTrails.h) all gets them. Sand lets it through (Soak).
float MudW = 0.0, SoakW = 0.0;
[unroll] for (int k5 = 0; k5 < 8; ++k5)
{
    int id5 = clamp(int(Id[k5] + 0.5), 0, NUM - 1);
    MudW += id5 == MUD ? W[k5] : 0.0;
    SoakW += Drains[id5] * W[k5];
}
Soak = saturate(SoakW);
// Below 0.25 the engine lowers the mirror at a flat angle as well. At 0.1 it still kept 40 %: meadows toward a low sun
// were pale mint, not green.
Spec = lerp(0.5, 0.02, max(saturate(Matt / Wsum), CanK));
float PoolD = Depth * 0.01;
[branch] if (MudW > 0.2 && PoolD < 250.0)
{
    float3 Zenith = normalize(Pp);
    // As in the rain (TERRAIN_WEATHER_HLSL): slope and the mud's edge raise the shore, they don't fade the water.
    float Tilt = 1.0 - saturate((dot(Nv, Zenith) - 0.974) / 0.022);
    float Low = Nz.Basin(Pm, PoolD) + 0.10 * (1.0 - Occ) * saturate(2.0 - PoolD / 10.0);
    float Edge = 0.60 + 0.35 * Tilt + 0.35 * saturate(1.0 - (MudW - 0.2) / 0.6) + 0.3 * saturate(PoolD / 125.0 - 1.0);
    float Bank = 0.02 + 0.06 * saturate(PoolD / 100.0);
    float Damp = smoothstep(Edge - 0.18, Edge, Low), Pool = smoothstep(Edge - 0.3 * Bank, Edge + Bank, Low);
    // A spot is water or ground, never half of each: a roughness between the two spreads the sun's glint into a white rim.
    float Mirror = step(0.6, Pool), Deep = saturate((Low - Edge) / 0.14);
    Alb *= 1.0 - 0.35 * Damp;
    Alb = lerp(Alb, Alb * 0.6 + float3(0.020, 0.016, 0.010) * Deep, Pool * (0.5 + 0.5 * Deep));
    Rgh = lerp(lerp(Rgh, min(Rgh, 0.6), Damp), 0.05, Mirror);
    Spec = lerp(lerp(Spec, min(Spec, 0.15), Damp), 0.25, Mirror);
    Nw = normalize(lerp(Nw, Zenith, smoothstep(0.0, 0.5, Pool)));
    Occ = lerp(Occ, 1.0, Pool);
}
Roughness = Rgh;
NormalWS = Nw;
AO = Occ;
return Alb;
"""
    return code


def build_terrain(layers):
    ground, arrays = bake_ground(layers)
    build_terrain_material("M_AVTerrain", layers, ground, arrays, False)
    # The fine ground around the player (AVVoxel's FAVNearGround). A material of its own, because a
    # vertex offset on all terrain would redraw its cached shadow pages every frame.
    if av_trails.load_targets():
        build_terrain_material("M_AVTerrainNear", layers, ground, arrays, True)


def build_near_offset(mat, mpc, layers, ground, arrays, near, targets, wp, centre, weather, local, org, nrm, vca, uv0, uv1, palette):
    """World Position Offset of M_AVTerrainNear: prints, ruts, berms and the ground's own relief."""
    relief = ""
    if ground:
        relief = (hlsl_array("float", "ReliefM", [g[0] for g in ground], lambda v: "%.4f" % v) +
                  hlsl_array("float", "Tile", [float(L["tiling_m"]) for L in layers], lambda v: "%.1f" % v))
    code = av_trails.near_wpo_hlsl(layers, relief, NOISE_HLSL + GROUND_STRUCT_HLSL if ground else "")
    inputs = (["LocalCm", "Org", "N", "WP", "Centre", "Weather", "VC", "W45", "W67"] + ["P%d" % k for k in range(8)] + ["NearC"] +
              [p for p, _ in av_trails.TRAIL_MPC_INPUTS] + ["T0"] + (["TexCH"] if ground else []))
    c = custom(mat, -300, 2600, "AV near ground (vertices)", code, inputs, F3)
    for pin, src in [("LocalCm", local), ("Org", org), ("N", nrm), ("WP", wp), ("Centre", centre), ("Weather", weather), ("VC", vca),
                     ("W45", uv0), ("W67", uv1), ("NearC", near)] + [("P%d" % k, palette[k]) for k in range(8)]:
        link(src, "", c, pin)
    for i, (pin, param) in enumerate(av_trails.TRAIL_MPC_INPUTS):
        link(av_mpc.collection_param(MEL, mat, mpc, param, -700, 2600 + 80 * i), "", c, pin)
    link(node(mat, unreal.MaterialExpressionTextureObject, -700, 3200, texture=targets[0]), "", c, "T0")
    if ground:
        link(node(mat, unreal.MaterialExpressionTextureObject, -700, 3320, texture=arrays[0],
                  sampler_type=unreal.MaterialSamplerType.SAMPLERTYPE_COLOR), "", c, "TexCH")
    to_prop(c, "", unreal.MaterialProperty.MP_WORLD_POSITION_OFFSET)


def build_terrain_material(name, layers, ground, arrays, is_near):
    mat = fresh_material(name)
    mat.set_editor_property("tangent_space_normal", False)

    local, org = texture_space_inputs(mat, -1600, -200)
    nrm = node(mat, unreal.MaterialExpressionVertexNormalWS, -1600, 300)
    vc = node(mat, unreal.MaterialExpressionVertexColor, -1600, 420)
    vca = append(mat, vc, "", vc, "A", -1400, 440)
    uv0 = node(mat, unreal.MaterialExpressionTextureCoordinate, -1600, 600, coordinate_index=0)
    uv1 = node(mat, unreal.MaterialExpressionTextureCoordinate, -1600, 700, coordinate_index=1)
    palette = [cpd_scalar(mat, "Palette%d" % k, k, 2.0, -1600, 820 + 80 * k) for k in range(8)]
    lod = cpd_scalar(mat, "ChunkLod", 11, 0.0, -1600, 1500)
    # Far field: pixel depth and the planet-relative position (cm). Subtracting in the graph keeps
    # the large-world-coordinate precision of the absolute position before it becomes a float.
    mpc = av_mpc.ensure_sky_mpc()
    depth = node(mat, unreal.MaterialExpressionPixelDepth, -1600, 1580)
    wp_abs = node(mat, unreal.MaterialExpressionWorldPosition, -1600, 1660)
    centre_far = av_mpc.collection_param(MEL, mat, mpc, "PlanetCentre", -1600, 1740)
    centre_xyz = node(mat, unreal.MaterialExpressionComponentMask, -1400, 1740, r=True, g=True, b=True, a=False)
    link(centre_far, "", centre_xyz, "")
    pp = node(mat, unreal.MaterialExpressionSubtract, -1250, 1700)
    link(wp_abs, "", pp, "A")
    link(centre_xyz, "", pp, "B")

    wp = node(mat, unreal.MaterialExpressionWorldPosition, -600, 900)
    centre = av_mpc.collection_param(MEL, mat, mpc, "PlanetCentre", -600, 1000)
    near = share = None
    if is_near:
        # Patch centre (cm from the batch origin) and radius (m), set by FAVNearGround.
        nx, ny, nz, nr = [cpd_scalar(mat, "Near" + a, 12 + i, 0.0, -1600, 2100 + 80 * i) for i, a in enumerate(("X", "Y", "Z", "Radius"))]
        near = append(mat, append(mat, nx, "", ny, "", -1400, 2120), "", append(mat, nz, "", nr, "", -1400, 2260), "", -1200, 2180)
        share = custom(mat, -1000, 2180, "AV near ground (share already in the vertices)", av_trails.NEAR_SHARE_HLSL, ["LocalCm", "NearC"], F1,
                       [("Relief", F1)])
        link(local, "", share, "LocalCm")
        link(near, "", share, "NearC")

    inputs = ["LocalCm", "Org", "N", "VC", "W45", "W67"] + ["P%d" % k for k in range(8)] + ["Lod", "WP", "Centre", "Depth", "Pp"]
    if ground:
        inputs += ["TexCH", "TexNR", "CamV", "Parallax"]
    c = custom(mat, -900, 200, "AV terrain (triplanar, palette blend)", terrain_hlsl(layers, ground), inputs, F3,
               [("Roughness", F1), ("NormalWS", F3), ("AO", F1), ("Spec", F1), ("Soak", F1)])
    link(local, "", c, "LocalCm")
    link(org, "", c, "Org")
    link(nrm, "", c, "N")
    link(vca, "", c, "VC")
    link(uv0, "", c, "W45")
    link(uv1, "", c, "W67")
    for k in range(8):
        link(palette[k], "", c, "P%d" % k)
    link(lod, "", c, "Lod")
    link(wp, "", c, "WP")
    link(centre, "", c, "Centre")
    link(depth, "", c, "Depth")
    link(pp, "", c, "Pp")
    if ground:
        kinds = (unreal.MaterialSamplerType.SAMPLERTYPE_COLOR, unreal.MaterialSamplerType.SAMPLERTYPE_LINEAR_COLOR)
        for i, (pin, tex) in enumerate(zip(("TexCH", "TexNR"), arrays)):
            t = node(mat, unreal.MaterialExpressionTextureObject, -1300, 1600 + 120 * i, texture=tex, sampler_type=kinds[i])
            link(t, "", c, pin)
        link(node(mat, unreal.MaterialExpressionCameraVectorWS, -1300, 1860), "", c, "CamV")
        # 0 turns the parallax off (it costs up to 10 samples per pixel within 11 m).
        parallax = node(mat, unreal.MaterialExpressionScalarParameter, -1300, 1960, parameter_name="Parallax", default_value=1.0)
        if share:
            # The vertices carry the large relief; a third of the painted kind keeps what is finer than a triangle.
            third = node(mat, unreal.MaterialExpressionLinearInterpolate, -1100, 1960, const_a=1.0, const_b=0.33)
            link(share, "Relief", third, "Alpha")
            left = node(mat, unreal.MaterialExpressionMultiply, -950, 1960)
            link(parallax, "", left, "A")
            link(third, "", left, "B")
            parallax = left
        link(parallax, "", c, "Parallax")

    # Weather on the ground (UAVWeatherSubsystem via MPC_AVSky): wet darkening and glossy puddles
    # on flats, snow cover on up-facing surfaces. "Up" is away from the planet centre, never +Z.
    weather = av_mpc.collection_param(MEL, mat, mpc, "Weather", -600, 1100)
    w = custom(mat, -300, 300, "AV wetness and snow cover", TERRAIN_WEATHER_HLSL,
               TERRAIN_WEATHER_INPUTS, F3, [("RoughOut", F1), ("NormalOut", F3), ("AOOut", F1), ("SpecOut", F1)])
    link(c, "", w, "BaseColor")
    link(c, "Roughness", w, "Rough")
    link(c, "NormalWS", w, "NormalWS")
    link(c, "AO", w, "AO")
    link(nrm, "", w, "VN")
    link(local, "", w, "LocalCm")
    link(org, "", w, "Org")
    link(depth, "", w, "Depth")
    link(wp, "", w, "WP")
    link(centre, "", w, "Centre")
    link(weather, "", w, "Weather")
    link(c, "Spec", w, "Spec")
    link(c, "Soak", w, "Soak")
    to_prop(w, "SpecOut", unreal.MaterialProperty.MP_SPECULAR)

    # Footprints, wheel tracks and scour in snow and sand (UAVSurfaceTrailSubsystem). Needs the
    # render targets from av_setup_trails.py; without them the terrain is built as before.
    targets = av_trails.load_targets()
    if targets:
        t = build_terrain_trails(mat, mpc, layers, targets, w, wp, centre, weather, local, org, vc, vca, uv0, uv1, palette, share)
        to_prop(t, "", unreal.MaterialProperty.MP_BASE_COLOR)
        to_prop(t, "RoughOut", unreal.MaterialProperty.MP_ROUGHNESS)
        to_prop(t, "NormalOut", unreal.MaterialProperty.MP_NORMAL)
        to_prop(t, "AOOut", unreal.MaterialProperty.MP_AMBIENT_OCCLUSION)
        log("terrain: footprints and tracks on (trail render targets found)")
    else:
        warn("terrain: no trail render targets (run av_setup_trails.py first): footprints and tracks are off")
        to_prop(w, "", unreal.MaterialProperty.MP_BASE_COLOR)
        to_prop(w, "RoughOut", unreal.MaterialProperty.MP_ROUGHNESS)
        to_prop(w, "NormalOut", unreal.MaterialProperty.MP_NORMAL)
        to_prop(w, "AOOut", unreal.MaterialProperty.MP_AMBIENT_OCCLUSION)
    if is_near:
        build_near_offset(mat, mpc, layers, ground, arrays, near, targets, wp_abs, centre, weather, local, org, nrm, vca, uv0, uv1, palette)
    finish(mat)


def build_terrain_trails(mat, mpc, layers, targets, w, wp, centre, weather, local, org, vc, vca, uv0, uv1, palette, share):
    """The trail node after the weather node: depressions, rims, parallax, ripples (av_trails.py)."""
    inputs = (["BaseColor", "Rough", "NormalWS", "AO", "WP", "Centre", "Weather", "VC", "W45", "W67"] +
              ["P%d" % k for k in range(8)] + ["LocalCm", "Org", "CamPos", "Drift"] +
              [p for p, _ in av_trails.TERRAIN_MPC_INPUTS] + ["NearK", "T0", "T1", "T2"])
    t = custom(mat, 0, 300, "AV footprints and tracks", av_trails.terrain_trail_hlsl(layers), inputs, F3,
               [("RoughOut", F1), ("NormalOut", F3), ("AOOut", F1)])
    link(w, "", t, "BaseColor")
    link(w, "RoughOut", t, "Rough")
    link(w, "NormalOut", t, "NormalWS")
    link(w, "AOOut", t, "AO")
    link(wp, "", t, "WP")
    link(centre, "", t, "Centre")
    link(weather, "", t, "Weather")
    link(share or node(mat, unreal.MaterialExpressionConstant, -300, 2020, r=0.0), "", t, "NearK")
    link(vca, "", t, "VC")
    link(uv0, "", t, "W45")
    link(uv1, "", t, "W67")
    for k in range(8):
        link(palette[k], "", t, "P%d" % k)
    link(local, "", t, "LocalCm")
    link(org, "", t, "Org")
    link(node(mat, unreal.MaterialExpressionCameraPositionWS, -300, 1300), "", t, "CamPos")
    link(av_mpc.collection_param(MEL, mat, mpc, "TrailDrift", -300, 1380), "", t, "Drift")
    for i, (pin, param) in enumerate(av_trails.TERRAIN_MPC_INPUTS):
        link(av_mpc.collection_param(MEL, mat, mpc, param, -300, 1460 + 80 * i), "", t, pin)
    for i, pin in enumerate(["T0", "T1", "T2"]):
        link(node(mat, unreal.MaterialExpressionTextureObject, -300, 2100 + 120 * i, texture=targets[i]), "", t, pin)
    return t


# --------------------------------------------------------------------------------------------
# Water and ice
# --------------------------------------------------------------------------------------------

# Water HLSL (waves read from AVWater.h, ripples, underwater view) lives in av_water_hlsl.py,
# plain Python so CI can check it against the C++ physics without the editor.
import av_falls_hlsl  # noqa: E402
import av_river_hlsl  # noqa: E402
import av_water_hlsl  # noqa: E402


ICE_HLSL = NOISE_HLSL + r"""
AVNoise Nz;
float3 Pm = LocalCm * 0.01 + Org;
float3 Nv = normalize(N);
float A = Nz.At(Pm, 0.125) * 0.5 + Nz.At(Pm, 0.5) * 0.3 + Nz.At(Pm, 2.0) * 0.2;
const float E = 0.1;
float Ax = Nz.At(Pm + float3(E, 0, 0), 0.5);
float Ay = Nz.At(Pm + float3(0, E, 0), 0.5);
float Az = Nz.At(Pm + float3(0, 0, E), 0.5);
float B = Nz.At(Pm, 0.5);
float3 G = float3(Ax - B, Ay - B, Az - B) / E;
G -= dot(G, Nv) * Nv;
NormalWS = normalize(Nv - G * 0.08);
float Crack = smoothstep(0.47, 0.5, Nz.At(Pm, 0.25)) * smoothstep(0.53, 0.5, Nz.At(Pm, 0.25));
Roughness = lerp(0.08, 0.35, A) + Crack * 0.3;
return lerp(float3(0.55, 0.70, 0.80), float3(0.80, 0.88, 0.93), A) * (1.0 - 0.35 * Crack);
"""


def try_set(obj, prop, value):
    try:
        obj.set_editor_property(prop, value)
        return True
    except Exception as e:
        warn("could not set %s.%s (%s)" % (obj.get_name(), prop, e))
        return False


def world_position(mat, x, y, mode_names):
    """World Position node with the first offset mode the engine knows (names differ by version)."""
    wp = node(mat, unreal.MaterialExpressionWorldPosition, x, y)
    for name in mode_names:
        mode = getattr(unreal.WorldPositionIncludedOffsets, name, None)
        if mode is not None and try_set(wp, "world_position_shader_offset", mode):
            break
    return wp


def ripple_texture_param(mat, x, y, name="RippleTex"):
    """A texture object the game fills in (black until then)."""
    t = node(mat, unreal.MaterialExpressionTextureObjectParameter, x, y, parameter_name=name)
    black = unreal.load_asset("/Engine/EngineResources/Black.Black")
    if black:
        try_set(t, "texture", black)
    return t


def build_water():
    mat = fresh_material("M_AVWater")
    mat.set_editor_property("tangent_space_normal", False)
    mat.set_editor_property("two_sided", False)
    local, org = texture_space_inputs(mat, -1600, -300)
    nrm = node(mat, unreal.MaterialExpressionVertexNormalWS, -1600, 200)
    t = wave_time(mat, -1800, 300)
    depth = node(mat, unreal.MaterialExpressionPixelDepth, -1600, 400)
    chop = node(mat, unreal.MaterialExpressionScalarParameter, -1600, 500, parameter_name="Choppiness", default_value=1.0)
    rough = node(mat, unreal.MaterialExpressionScalarParameter, -1600, 600, parameter_name="Roughness", default_value=0.04)
    wp = world_position(mat, -1600, 700, ("WPT_EXCLUDE_ALL_SHADER_OFFSETS", "WPT_EXCLUDING_MATERIAL_OFFSETS"))
    ripc = node(mat, unreal.MaterialExpressionVectorParameter, -1600, 800, parameter_name="RippleCentre",
                default_value=unreal.LinearColor(0.0, 0.0, 0.0, 0.0))
    ripx = node(mat, unreal.MaterialExpressionVectorParameter, -1600, 900, parameter_name="RippleAxisX",
                default_value=unreal.LinearColor(1.0, 0.0, 0.0, 0.0))
    ripy = node(mat, unreal.MaterialExpressionVectorParameter, -1600, 1000, parameter_name="RippleAxisY",
                default_value=unreal.LinearColor(0.0, 1.0, 0.0, 0.0))
    ripinv = node(mat, unreal.MaterialExpressionScalarParameter, -1600, 1100, parameter_name="RippleInvSize", default_value=1.0 / 4800.0)
    ripon = node(mat, unreal.MaterialExpressionScalarParameter, -1600, 1200, parameter_name="RippleStrength", default_value=0.0)
    riptex = ripple_texture_param(mat, -1600, 1300)

    # Waves displace the surface (vertex shader): camera distance for the fade.
    wpv = world_position(mat, -1300, -500, ("WPT_DEFAULT",))
    cam = node(mat, unreal.MaterialExpressionCameraPositionWS, -1300, -420)
    dist = node(mat, unreal.MaterialExpressionDistance, -1150, -460)
    link(wpv, "", dist, "A")
    link(cam, "", dist, "B")
    wpo = custom(mat, -900, -300, "AV water displacement (AVWater.h waves)", av_water_hlsl.water_wpo_hlsl(),
                 ["LocalCm", "Org", "N", "T", "Dist", "Chop"], F3)
    for n, src in (("LocalCm", local), ("Org", org), ("N", nrm), ("T", t), ("Dist", dist), ("Chop", chop)):
        link(src, "", wpo, n)
    to_prop(wpo, "", unreal.MaterialProperty.MP_WORLD_POSITION_OFFSET)

    camv = node(mat, unreal.MaterialExpressionCameraVectorWS, -1600, 1400)
    minup = node(mat, unreal.MaterialExpressionScalarParameter, -1600, 1500, parameter_name="MinReflectUp", default_value=0.09)
    # Live switches for the dark-beach hunt (AV.Water.RippleNormals / RippleFoam / FoamOpacity / DebugFlat).
    ripnrm = node(mat, unreal.MaterialExpressionScalarParameter, -1600, 1600, parameter_name="RippleNormalScale", default_value=1.0)
    ripfoam = node(mat, unreal.MaterialExpressionScalarParameter, -1600, 1700, parameter_name="RippleFoamScale", default_value=1.0)
    foamop = node(mat, unreal.MaterialExpressionScalarParameter, -1600, 1800, parameter_name="FoamOpacityScale", default_value=0.0)
    scat = node(mat, unreal.MaterialExpressionVectorParameter, -1600, 2000, parameter_name="ScatteringCoefficients",
                default_value=unreal.LinearColor(0.0025, 0.010, 0.014, 1.0))
    dbgflat = node(mat, unreal.MaterialExpressionScalarParameter, -1600, 1900, parameter_name="DebugFlat", default_value=0.0)
    # AV.Water.FoamCrisp: foam as crisp froth (1) or the old smooth haze (0).
    crisp = node(mat, unreal.MaterialExpressionScalarParameter, -1600, 2100, parameter_name="FoamCrisp", default_value=1.0)
    # AV.Water.FoamMode / DebugFoam / MinRoughness; FoamLight = sun + sky irradiance / pi (set each frame).
    foammode = node(mat, unreal.MaterialExpressionScalarParameter, -1600, 2200, parameter_name="FoamMode", default_value=1.0)
    dbgfoam = node(mat, unreal.MaterialExpressionScalarParameter, -1600, 2300, parameter_name="DebugFoam", default_value=0.0)
    minrough = node(mat, unreal.MaterialExpressionScalarParameter, -1600, 2400, parameter_name="MinRoughness", default_value=0.08)
    foamlight = node(mat, unreal.MaterialExpressionVectorParameter, -1600, 2500, parameter_name="FoamLight",
                     default_value=unreal.LinearColor(0.0, 0.0, 0.0, 0.0))
    foamalb = node(mat, unreal.MaterialExpressionScalarParameter, -1600, 2700, parameter_name="FoamAlbedo", default_value=0.6)
    wspec = node(mat, unreal.MaterialExpressionScalarParameter, -1600, 2800, parameter_name="WaterSpecular", default_value=0.25)
    # Ripple caustics on the bed (AV.Water.RippleCaustics): gain, texel size, bed depth at the eye, direct sun share.
    ripcaus = node(mat, unreal.MaterialExpressionScalarParameter, -1600, 2900, parameter_name="RippleCaustics", default_value=0.0)
    riptexel = node(mat, unreal.MaterialExpressionScalarParameter, -1600, 3000, parameter_name="RippleTexel", default_value=1.0 / 192.0)
    beddepth = node(mat, unreal.MaterialExpressionScalarParameter, -1600, 3100, parameter_name="BedDepth", default_value=1.0)
    caussun = node(mat, unreal.MaterialExpressionScalarParameter, -1600, 3200, parameter_name="CausticSun", default_value=0.0)
    causcrisp = node(mat, unreal.MaterialExpressionScalarParameter, -1600, 3300, parameter_name="CausticCrisp", default_value=1.8)
    caustint = node(mat, unreal.MaterialExpressionScalarParameter, -1600, 3600, parameter_name="CausticTint", default_value=1.0)
    dbgcaus = node(mat, unreal.MaterialExpressionScalarParameter, -1600, 3400, parameter_name="DebugCaustics", default_value=0.0)
    causfres = node(mat, unreal.MaterialExpressionScalarParameter, -1600, 3700, parameter_name="CausticFresnel", default_value=1.0)
    # 1 on lakes (AVWaterSubsystem): no long swell seen from afar.
    lake = node(mat, unreal.MaterialExpressionScalarParameter, -1600, 3800, parameter_name="Lake", default_value=0.0)
    # Lake water's own colour, and the map of where the sea's sheet is only a pond (Pure/AVInlandWater.h).
    lakeabs = node(mat, unreal.MaterialExpressionVectorParameter, -1600, 3900, parameter_name="LakeAbsorption",
                   default_value=unreal.LinearColor(0.23, 0.145, 0.185, 1.0))
    lakescat = node(mat, unreal.MaterialExpressionVectorParameter, -1600, 4000, parameter_name="LakeScattering",
                    default_value=unreal.LinearColor(0.008, 0.013, 0.0135, 1.0))
    inlon = node(mat, unreal.MaterialExpressionScalarParameter, -1600, 4100, parameter_name="InlandOn", default_value=0.0)
    inlinv = node(mat, unreal.MaterialExpressionScalarParameter, -1600, 4200, parameter_name="InlandInvSize", default_value=1.0 / 4800000.0)
    inlc = node(mat, unreal.MaterialExpressionVectorParameter, -1600, 4300, parameter_name="InlandCentre",
                default_value=unreal.LinearColor(0.0, 0.0, 0.0, 0.0))
    inlx = node(mat, unreal.MaterialExpressionVectorParameter, -1600, 4400, parameter_name="InlandAxisX",
                default_value=unreal.LinearColor(1.0, 0.0, 0.0, 0.0))
    inly = node(mat, unreal.MaterialExpressionVectorParameter, -1600, 4500, parameter_name="InlandAxisY",
                default_value=unreal.LinearColor(0.0, 1.0, 0.0, 0.0))
    inltex = ripple_texture_param(mat, -1600, 4600, "InlandTex")
    # The sky's part of it alone, for FoamMode 1 (AV.Water.FoamSkyFill).
    foamsky = node(mat, unreal.MaterialExpressionVectorParameter, -1600, 4700, parameter_name="FoamSky",
                   default_value=unreal.LinearColor(0.0, 0.0, 0.0, 0.0))
    # The far look: wind (m/s, and the way it blows), the wide origin, the highest roughness (AV.Water.MaxRoughness).
    windms = node(mat, unreal.MaterialExpressionScalarParameter, -1600, 4800, parameter_name="WindMs", default_value=5.0)
    windway = node(mat, unreal.MaterialExpressionVectorParameter, -1600, 4900, parameter_name="WindWay",
                   default_value=unreal.LinearColor(1.0, 0.0, 0.0, 0.0))
    maxrough = node(mat, unreal.MaterialExpressionScalarParameter, -1600, 5000, parameter_name="MaxRoughness", default_value=0.45)
    wide = wide_origin(mat, -1600, 5100)
    # Metres to the engine's centimetres for absorption and scattering (AV.Water.CoefficientScale).
    coefscale = node(mat, unreal.MaterialExpressionScalarParameter, -1600, 5500, parameter_name="CoefficientScale", default_value=0.01)
    foamlight_rgb = node(mat, unreal.MaterialExpressionComponentMask, -1400, 2500, r=True, g=True, b=True, a=False)
    link_any(foamlight, "", foamlight_rgb, ["", "Input"])
    # Eye-adaptation inverse: makes the foam debug view unlit and independent of exposure.
    try:
        expinv = node(mat, unreal.MaterialExpressionEyeAdaptationInverse, -1600, 2600)
    except Exception as e:  # older engines: the debug view follows exposure
        warn("water: EyeAdaptationInverse unavailable (%s); the foam debug view follows exposure" % e)
        expinv = node(mat, unreal.MaterialExpressionConstant, -1600, 2600, r=1.0)
    # Absorption: the Single Layer Water output's, and the caustics' emissive dims its bands by it.
    # Made before the custom node so every one of its inputs is wired when it first compiles
    # (round 2: "missing input 36 (AbsC)" while the link was still to come).
    absn = node(mat, unreal.MaterialExpressionVectorParameter, -500, 400, parameter_name="AbsorptionCoefficients",
                default_value=unreal.LinearColor(0.35, 0.065, 0.035, 1.0))
    absc_rgb = node(mat, unreal.MaterialExpressionComponentMask, -1100, 3500, r=True, g=True, b=True, a=False)
    link_any(absn, "", absc_rgb, ["", "Input"])
    c = custom(mat, -900, 200, "AV water waves, ripples and foam (world-space normal)", av_water_hlsl.water_shade_hlsl(),
               ["LocalCm", "Org", "N", "T", "Depth", "Chop", "Rough", "WP", "RipC", "RipAX", "RipAY", "RipInv", "RipOn", "RipTex", "Vcam", "MinReflectUp",
                "RipNrm", "RipFoamS", "FoamOpS", "DebugFlat", "FoamCrisp", "FoamMode", "DebugFoam", "MinRough", "FoamLight", "ExpInv", "FoamAlbedo", "WaterSpec",
                "RipCaus", "RipTexel", "BedDepth", "CausticSun", "CausticCrisp", "CausticTint", "DebugCaus", "AbsC", "CausticFres", "Lake",
                "LakeAbs", "InlOn", "InlInv", "InlC", "InlAX", "InlAY", "InlTex", "FoamSky", "OrgWide", "WindMs", "WindWay", "MaxRough"], F3,
               [("BaseOut", F3), ("RoughOut", F1), ("OpacityOut", F1), ("EmissiveOut", F3), ("SpecOut", F1)])
    for n, src in (("LocalCm", local), ("Org", org), ("N", nrm), ("T", t), ("Depth", depth), ("Chop", chop),
                   ("Rough", rough), ("WP", wp), ("RipC", ripc), ("RipAX", ripx), ("RipAY", ripy),
                   ("RipInv", ripinv), ("RipOn", ripon), ("RipTex", riptex), ("Vcam", camv), ("MinReflectUp", minup),
                   ("RipNrm", ripnrm), ("RipFoamS", ripfoam), ("FoamOpS", foamop), ("DebugFlat", dbgflat),
                   ("FoamCrisp", crisp), ("FoamMode", foammode), ("DebugFoam", dbgfoam), ("MinRough", minrough),
                   ("FoamLight", foamlight_rgb), ("ExpInv", expinv),
                   ("FoamAlbedo", foamalb), ("WaterSpec", wspec),
                   ("RipCaus", ripcaus), ("RipTexel", riptexel), ("BedDepth", beddepth), ("CausticSun", caussun),
                   ("CausticCrisp", causcrisp), ("CausticTint", caustint), ("DebugCaus", dbgcaus), ("AbsC", absc_rgb),
                   ("CausticFres", causfres), ("Lake", lake),
                   ("LakeAbs", lakeabs), ("InlOn", inlon), ("InlInv", inlinv), ("InlC", inlc),
                   ("InlAX", inlx), ("InlAY", inly), ("InlTex", inltex), ("FoamSky", foamsky),
                   ("OrgWide", wide), ("WindMs", windms), ("WindWay", windway), ("MaxRough", maxrough)):
        link(src, "", c, n)
    to_prop(c, "", unreal.MaterialProperty.MP_NORMAL)
    to_prop(c, "BaseOut", unreal.MaterialProperty.MP_BASE_COLOR)
    to_prop(c, "RoughOut", unreal.MaterialProperty.MP_ROUGHNESS)
    # Must be connected: Single Layer Water treats an unconnected Opacity as 1 (opaque, dark).
    to_prop(c, "OpacityOut", unreal.MaterialProperty.MP_OPACITY)
    to_prop(c, "EmissiveOut", unreal.MaterialProperty.MP_EMISSIVE_COLOR)
    to_prop(c, "SpecOut", unreal.MaterialProperty.MP_SPECULAR)

    out = node(mat, unreal.MaterialExpressionSingleLayerWaterMaterialOutput, -200, 300)
    phase = node(mat, unreal.MaterialExpressionConstant, -500, 550, r=0.1)
    # Each of these inputs becomes a shader function of its own and runs whatever feeds it once more, so they get a small
    # node of their own. Never wire the surface node (c) to them: it ran three times per pixel.
    body = custom(mat, -900, 700, "AV water body (scattering, absorption)", av_water_hlsl.water_body_hlsl(),
                  ["LocalCm", "OrgWide", "WP", "ScatBase", "AbsC", "Lake", "LakeAbs", "LakeScat",
                   "InlOn", "InlInv", "InlC", "InlAX", "InlAY", "InlTex", "CoefScale"], F3, [("AbsOut", F3)])
    for n, src in (("LocalCm", local), ("OrgWide", wide), ("WP", wp), ("ScatBase", scat), ("AbsC", absc_rgb), ("Lake", lake),
                   ("LakeAbs", lakeabs), ("LakeScat", lakescat), ("InlOn", inlon), ("InlInv", inlinv), ("InlC", inlc),
                   ("InlAX", inlx), ("InlAY", inly), ("InlTex", inltex), ("CoefScale", coefscale)):
        link(src, "", body, n)
    link_any(body, "", out, ["Scattering Coefficients", "ScatteringCoefficients"])
    link_any(body, "AbsOut", out, ["Absorption Coefficients", "AbsorptionCoefficients"])
    link_any(phase, "", out, ["Phase G", "PhaseG"])
    # Last: every edit recompiles, and this shading model fails until its output node is wired
    # (75 "Failed to compile M_AVWater" warnings per run, though the finished material was fine).
    mat.set_editor_property("shading_model", unreal.MaterialShadingModel.MSM_SINGLE_LAYER_WATER)
    finish(mat)


def build_river():
    """M_AVRiver: the running water of rivers (UAVRiverSubsystem, Pure/AVRiverMesh.h, av_river_hlsl.py)."""
    mat = fresh_material("M_AVRiver")
    mat.set_editor_property("tangent_space_normal", False)
    mat.set_editor_property("two_sided", False)
    local, org = texture_space_inputs(mat, -1600, -300)
    scalar = lambda name, y, v: node(mat, unreal.MaterialExpressionScalarParameter, -1600, y, parameter_name=name, default_value=v)
    vector = lambda name, y, v: node(mat, unreal.MaterialExpressionVectorParameter, -1600, y, parameter_name=name, default_value=unreal.LinearColor(*v))

    def rgb(src, y):
        m = node(mat, unreal.MaterialExpressionComponentMask, -1300, y, r=True, g=True, b=True, a=False)
        link_any(src, "", m, ["", "Input"])
        return m
    uv0 = node(mat, unreal.MaterialExpressionTextureCoordinate, -1600, 420, coordinate_index=0)
    ins = {"LocalCm": local, "Org": org,
           "N": node(mat, unreal.MaterialExpressionVertexNormalWS, -1600, 200),
           "Flow": node(mat, unreal.MaterialExpressionVertexTangentWS, -1600, 300),
           "UV0": uv0,
           "UV1": node(mat, unreal.MaterialExpressionTextureCoordinate, -1600, 520, coordinate_index=1),
           "T": wave_time(mat, -1900, 620),
           "Depth": node(mat, unreal.MaterialExpressionPixelDepth, -1600, 760),
           "Vcam": node(mat, unreal.MaterialExpressionCameraVectorWS, -1600, 840),
           "MinReflectUp": scalar("MinReflectUp", 940, 0.09), "MinRough": scalar("MinRoughness", 1040, 0.08),
           "MaxRough": scalar("MaxRoughness", 1140, 0.45), "FoamAlbedo": scalar("FoamAlbedo", 1240, 0.6),
           "FoamSky": rgb(vector("FoamSky", 1340, (0.0, 0.0, 0.0, 0.0)), 1340), "WaterSpec": scalar("WaterSpecular", 1460, 0.25)}
    # How far it is from the surface to what lies below, along the view: stones in the water get their froth.
    behind = node(mat, unreal.MaterialExpressionSubtract, -1300, 1420)
    below = node(mat, unreal.MaterialExpressionSceneDepthWithoutWater, -1600, 1400)
    try_set(below, "fallback_depth", 0.0)  # less than the water's own: "not known"
    link(below, "", behind, "A")
    link(ins["Depth"], "", behind, "B")
    ins["BehindCm"] = behind
    # The vapour's noise (UAVValleySubsystem::GetNoise); without it the froth is even.
    ins["NoiseTex"] = ripple_texture_param(mat, -1600, 1500, "NoiseTex")
    kinds = {"float": F1, "float3": F3}
    c = custom(mat, -900, 200, "AV river (current, rapids, foam; world-space normal)", av_river_hlsl.HLSL, av_river_hlsl.INPUTS + av_river_hlsl.TEXTURES, F3,
               [(n, kinds[k]) for n, k in av_river_hlsl.OUTPUTS])
    for n in av_river_hlsl.INPUTS + av_river_hlsl.TEXTURES:
        link(ins[n], "", c, n)
    to_prop(c, "", unreal.MaterialProperty.MP_NORMAL)
    to_prop(c, "BaseOut", unreal.MaterialProperty.MP_BASE_COLOR)
    to_prop(c, "RoughOut", unreal.MaterialProperty.MP_ROUGHNESS)
    to_prop(c, "OpacityOut", unreal.MaterialProperty.MP_OPACITY)  # unconnected it would count as 1
    to_prop(c, "EmissiveOut", unreal.MaterialProperty.MP_EMISSIVE_COLOR)
    to_prop(c, "SpecOut", unreal.MaterialProperty.MP_SPECULAR)

    # Far terrain is coarser than the bed and would swallow the water: bring it towards the camera.
    dist = node(mat, unreal.MaterialExpressionDistance, -1150, -460)
    link(world_position(mat, -1300, -500, ("WPT_EXCLUDE_ALL_SHADER_OFFSETS", "WPT_EXCLUDING_MATERIAL_OFFSETS")), "", dist, "A")
    link(node(mat, unreal.MaterialExpressionCameraPositionWS, -1300, -420), "", dist, "B")
    near = custom(mat, -900, -300, "AV river (towards the camera)", av_falls_hlsl.WPO_HLSL, av_falls_hlsl.WPO_INPUTS, F3)
    # Not CameraVectorWS: that node only exists in the pixel shader, and this runs per vertex.
    to_cam = node(mat, unreal.MaterialExpressionSubtract, -1150, -340)
    link(node(mat, unreal.MaterialExpressionCameraPositionWS, -1400, -340), "", to_cam, "A")
    link(world_position(mat, -1400, -260, ("WPT_EXCLUDE_ALL_SHADER_OFFSETS", "WPT_EXCLUDING_MATERIAL_OFFSETS")), "", to_cam, "B")
    cam_dir = node(mat, unreal.MaterialExpressionNormalize, -1000, -340)
    link(to_cam, "", cam_dir, "VectorInput")
    link(cam_dir, "", near, "CamV")
    link(dist, "", near, "CamDist")
    to_prop(near, "", unreal.MaterialProperty.MP_WORLD_POSITION_OFFSET)

    out = node(mat, unreal.MaterialExpressionSingleLayerWaterMaterialOutput, -200, 300)
    body = custom(mat, -900, 1500, "AV river body (scattering, absorption)", av_river_hlsl.BODY_HLSL, av_river_hlsl.BODY_INPUTS, F3,
                  [(n, kinds[k]) for n, k in av_river_hlsl.BODY_OUTPUTS])
    link(uv0, "", body, "UV0")
    link(ins["UV1"], "", body, "UV1")
    link(c, "WebOut", body, "Web")
    link(c, "OverOut", body, "Over")
    # Ripples bend the view of the bed: without it clear water over gravel looks like dry gravel. 1 = off.
    mode = getattr(unreal.RefractionMode, "RM_INDEX_OF_REFRACTION", None) if hasattr(unreal, "RefractionMode") else None
    if mode is not None and not try_set(mat, "refraction_method", mode):
        try_set(mat, "refraction_mode", mode)
    to_prop(scalar("Bend", 1900, 1.12), "", unreal.MaterialProperty.MP_REFRACTION)
    link(rgb(vector("LakeAbsorption", 1560, (0.23, 0.145, 0.185, 1.0)), 1560), "", body, "LakeAbs")
    link(rgb(vector("LakeScattering", 1680, (0.008, 0.013, 0.0135, 1.0)), 1680), "", body, "LakeScat")
    link(scalar("CoefficientScale", 1800, 0.01), "", body, "CoefScale")
    link_any(body, "", out, ["Scattering Coefficients", "ScatteringCoefficients"])
    link_any(body, "AbsOut", out, ["Absorption Coefficients", "AbsorptionCoefficients"])
    link_any(node(mat, unreal.MaterialExpressionConstant, -500, 550, r=0.1), "", out, ["Phase G", "PhaseG"])
    mat.set_editor_property("shading_model", unreal.MaterialShadingModel.MSM_SINGLE_LAYER_WATER)  # last, see build_water
    finish(mat)


def build_underwater():
    """M_AVUnderwater: post-process for the camera near or under water (see av_water_hlsl.py)."""
    mat = fresh_material("M_AVUnderwater")
    mat.set_editor_property("material_domain", unreal.MaterialDomain.MD_POST_PROCESS)
    # Before temporal upscaling: this view fogs by scene depth, which is jittered and unfiltered. Run after
    # TSR (as "before bloom" does) every edge against open water is stair-stepped and dithered jellyfish
    # show their dots (Kanpeki, sea life round 1).
    for name in ("BL_SCENE_COLOR_AFTER_DOF", "BL_SCENE_COLOR_BEFORE_DOF", "BL_SCENE_COLOR_BEFORE_BLOOM"):
        loc = getattr(unreal.BlendableLocation, name, None)
        if loc is not None and try_set(mat, "blendable_location", loc):
            break
    scene = node(mat, unreal.MaterialExpressionSceneTexture, -1600, -400,
                 scene_texture_id=unreal.SceneTextureId.PPI_POST_PROCESS_INPUT0)
    normal = node(mat, unreal.MaterialExpressionSceneTexture, -1600, -280,
                  scene_texture_id=unreal.SceneTextureId.PPI_WORLD_NORMAL)
    rel = world_position(mat, -1600, -160, ("WPT_CAMERA_RELATIVE", "WPT_CAMERA_RELATIVE_WORLD_POSITION"))
    sp = node(mat, unreal.MaterialExpressionScreenPosition, -1600, -60)
    t = wave_time(mat, -1800, 40)
    ins = {"Scene": (scene, "Color"), "SceneN": (normal, "Color"), "Rel": (rel, ""), "UV": (sp, "ViewportUV"), "Time": (t, "")}
    y = 140
    for name, default in av_water_hlsl.UNDERWATER_SCALARS:
        ins[name] = (node(mat, unreal.MaterialExpressionScalarParameter, -1600, y, parameter_name=name, default_value=default), "")
        y += 80
    for name, v in av_water_hlsl.UNDERWATER_VECTORS:
        ins[name] = (node(mat, unreal.MaterialExpressionVectorParameter, -1600, y, parameter_name=name,
                          default_value=unreal.LinearColor(v[0], v[1], v[2], 0.0)), "")
        y += 80
    ins["RipTex"] = (ripple_texture_param(mat, -1600, y), "")
    c = custom(mat, -900, 0, "AV underwater view (absorption, Snell's window, caustics, shafts, wet visor)",
               av_water_hlsl.underwater_hlsl(), list(ins.keys()), F3)
    for n, (src, out) in ins.items():
        link(src, out, c, n)
    to_prop(c, "", unreal.MaterialProperty.MP_EMISSIVE_COLOR)
    finish(mat)


def build_spray():
    """M_AVSpray: splash droplets (camera-facing quads streamed by AVWaterSubsystem).

    Built from stock nodes only (no Custom HLSL), so it cannot fail to compile into the grey
    WorldGridMaterial squares seen on Kanpeki in round 7. A clump is a cloud of millimetre drops:
    white, lit by the sun from any side, so it is deferred-lit with its normal facing the sun
    (MPC_AVSky.SunDirection) and masked to a round blob that shrinks as it ages (vertex alpha).
    """
    mat = fresh_material("M_AVSpray")
    try_set(mat, "tangent_space_normal", False)
    try_set(mat, "two_sided", True)
    try_set(mat, "blend_mode", unreal.BlendMode.BLEND_MASKED)
    try_set(mat, "opacity_mask_clip_value", 0.33)

    # Round mask: 1 - 2 * distance(UV, centre), times (0.35 + 0.65 * age fade).
    uv = node(mat, unreal.MaterialExpressionTextureCoordinate, -1200, 200)
    centre = node(mat, unreal.MaterialExpressionConstant2Vector, -1200, 300, r=0.5, g=0.5)
    dist = node(mat, unreal.MaterialExpressionDistance, -1000, 250)
    link(uv, "", dist, "A")
    link(centre, "", dist, "B")
    two = node(mat, unreal.MaterialExpressionMultiply, -850, 250, const_b=2.0)
    link(dist, "", two, "A")
    radial = node(mat, unreal.MaterialExpressionOneMinus, -700, 250)
    link_any(two, "", radial, ["", "Input"])
    vc = node(mat, unreal.MaterialExpressionVertexColor, -1000, 450)
    fade = node(mat, unreal.MaterialExpressionLinearInterpolate, -850, 450, const_a=0.35, const_b=1.0)
    link_any(vc, "A", fade, ["Alpha"])
    mask = node(mat, unreal.MaterialExpressionMultiply, -550, 300)
    link(radial, "", mask, "A")
    link(fade, "", mask, "B")
    to_prop(mask, "", unreal.MaterialProperty.MP_OPACITY_MASK)

    # Sun-facing normal (world space).
    try:
        mpc = av_mpc.ensure_sky_mpc()
        sun = av_mpc.collection_param(MEL, mat, mpc, "SunDirection", -1000, -100)
        rgb = node(mat, unreal.MaterialExpressionComponentMask, -800, -100, r=True, g=True, b=True, a=False)
        link_any(sun, "", rgb, ["", "Input"])
        nrm = node(mat, unreal.MaterialExpressionNormalize, -650, -100)
        link_any(rgb, "", nrm, ["", "VectorInput", "Input"])
        to_prop(nrm, "", unreal.MaterialProperty.MP_NORMAL)
    except Exception as e:  # no sky MPC: shade with the quad's own normal
        warn("spray: sky MPC unavailable (%s); clumps use the quad normal" % e)

    base = node(mat, unreal.MaterialExpressionConstant3Vector, -500, -250, constant=unreal.LinearColor(0.97, 0.985, 1.0, 1.0))
    rough = node(mat, unreal.MaterialExpressionConstant, -500, 0, r=0.75)
    to_prop(base, "", unreal.MaterialProperty.MP_BASE_COLOR)
    to_prop(rough, "", unreal.MaterialProperty.MP_ROUGHNESS)
    finish(mat)
    if not EAL.does_asset_exist(MAT_DIR + "/M_AVSpray"):
        warn("M_AVSpray was not saved: the spray will draw with the default material")


def build_ice():
    mat = fresh_material("M_AVIce")
    mat.set_editor_property("tangent_space_normal", False)
    local, org = texture_space_inputs(mat, -1400, -200)
    nrm = node(mat, unreal.MaterialExpressionVertexNormalWS, -1400, 300)
    c = custom(mat, -900, 100, "AV lake ice", ICE_HLSL, ["LocalCm", "Org", "N"], F3,
               [("Roughness", F1), ("NormalWS", F3)])
    link(local, "", c, "LocalCm")
    link(org, "", c, "Org")
    link(nrm, "", c, "N")
    to_prop(c, "", unreal.MaterialProperty.MP_BASE_COLOR)
    to_prop(c, "Roughness", unreal.MaterialProperty.MP_ROUGHNESS)
    to_prop(c, "NormalWS", unreal.MaterialProperty.MP_NORMAL)
    finish(mat)


def build_vegetation_placeholder():
    mat = fresh_material("M_AVVegetationPlaceholder")
    mat.set_editor_property("used_with_instanced_static_meshes", True)
    mat.set_editor_property("used_with_nanite", True)
    col = node(mat, unreal.MaterialExpressionVectorParameter, -500, 0, parameter_name="Color",
               default_value=unreal.LinearColor(0.1, 0.3, 0.1, 1.0))
    rough = node(mat, unreal.MaterialExpressionConstant, -500, 200, r=0.85)
    to_prop(col, "", unreal.MaterialProperty.MP_BASE_COLOR)
    to_prop(rough, "", unreal.MaterialProperty.MP_ROUGHNESS)
    # Wind sway from the weather (MPC_AVSky.Wind): tops bend downwind, each plant on its own phase.
    # AVRender turns WPO off past AV.Vegetation.WindDistance, so distant forests keep their
    # cached virtual shadow maps.
    try:
        mpc = av_mpc.ensure_sky_mpc()
        lp = node(mat, unreal.MaterialExpressionLocalPosition, -900, 400)
        op = node(mat, unreal.MaterialExpressionObjectPositionWS, -900, 500)
        t = node(mat, unreal.MaterialExpressionTime, -900, 600)
        wind = av_mpc.collection_param(MEL, mat, mpc, "Wind", -900, 700)
        sway = custom(mat, -500, 500, "AV foliage sway", FOLIAGE_SWAY_HLSL, ["LocalPos", "Obj", "T", "Wind", "Bounds"], F3)
        try:
            bounds = node(mat, unreal.MaterialExpressionObjectBounds, -900, 800)
        except Exception as e:  # older engines: assume a 10 m plant
            warn("ObjectBounds node unavailable (%s); sway assumes 10 m plants" % e)
            bounds = node(mat, unreal.MaterialExpressionConstant3Vector, -900, 800,
                          constant=unreal.LinearColor(1000.0, 1000.0, 1000.0, 0.0))
        link(bounds, "", sway, "Bounds")
        link(lp, "", sway, "LocalPos")
        link(op, "", sway, "Obj")
        link(t, "", sway, "T")
        link(wind, "", sway, "Wind")
        # Trampling, parting around the player and downwash (MF_AVGrassInteraction from
        # av_setup_trails.py): added to the wind sway when the function exists.
        mf_path = av_trails.TRAIL_DIR + "/MF_AVGrassInteraction"
        if EAL.does_asset_exist(mf_path):
            call = node(mat, unreal.MaterialExpressionMaterialFunctionCall, -500, 800)
            call.set_material_function(EAL.load_asset(mf_path))
            add = node(mat, unreal.MaterialExpressionAdd, -250, 600)
            link(sway, "", add, "A")
            link(call, "WPO", add, "B")
            to_prop(add, "", unreal.MaterialProperty.MP_WORLD_POSITION_OFFSET)
            log("vegetation placeholder: grass interaction on")
        else:
            warn("vegetation placeholder: MF_AVGrassInteraction missing (run av_setup_trails.py first)")
            to_prop(sway, "", unreal.MaterialProperty.MP_WORLD_POSITION_OFFSET)
    except Exception as e:
        warn("foliage sway skipped (%s)" % e)
    finish(mat)


# Engine placeholder shapes are 100 cm tall around their pivot (z -50..50).
FOLIAGE_SWAY_HLSL = r"""
// Engine placeholder shapes are 100 cm tall around their pivot (local z -50..50); instances are
// scaled, so the plant's real height comes from its world bounds (Kanpeki: the first version
// moved a 10 m tree by ~10 cm at 5 m/s, invisible).
float Frac = saturate((LocalPos.z + 50.0) / 100.0);
float Height = max(max(Bounds.x, Bounds.y), Bounds.z);
float Z = Frac * Height;                         // cm above the base
float Speed = min(length(Wind.xyz), 30.0);
float3 Dir = Speed > 0.01 ? Wind.xyz / max(length(Wind.xyz), 0.01) : float3(0, 0, 0);
float Phase = dot(Obj, float3(0.0013, 0.0017, 0.0011));
// Tilt grows with wind; short plants (grass, shrubs) bend further than trunks.
float Tilt = Speed * 0.006 * (1.0 + 3.0 * exp(-Z / 300.0));
float Osc = 0.6 + 0.4 * sin(T * (0.9 + Speed * 0.06) + Phase) * (1.0 + Wind.w);
float Bend = Tilt * Z * Frac * Osc;              // quadratic profile: the base stays put
float Flutter = Speed * 0.15 * Frac * sin(T * 7.0 + Phase * 5.0 + Z * 0.01) * (0.5 + Wind.w);
return Dir * (Bend + Flutter);
"""


VEG_DIR = "/Game/AVRender/Vegetation"


def build_placeholder_meshes():
    """Nanite copies of the engine shapes AVRender draws for vegetation with no mesh bound yet.
    The engine shapes are not Nanite and have one LOD, so a million placeholder trees cost the GPU
    far more than real Nanite plants would."""
    if not EAL.does_directory_exist(VEG_DIR):
        EAL.make_directory(VEG_DIR)
    for shape in ("Cone", "Sphere", "Cylinder"):
        dst = "%s/SM_AVPlaceholder_%s" % (VEG_DIR, shape)
        if not EAL.does_asset_exist(dst):
            if not EAL.duplicate_asset("/Engine/BasicShapes/" + shape, dst):
                warn("could not copy /Engine/BasicShapes/%s; vegetation placeholders stay non-Nanite" % shape)
                continue
        mesh = EAL.load_asset(dst)
        try:
            ns = mesh.get_editor_property("nanite_settings")
            ns.set_editor_property("enabled", True)
            mesh.set_editor_property("nanite_settings", ns)
        except Exception as e:  # property names differ between engine versions
            warn("could not enable Nanite on %s (%s): enable it by hand in the mesh editor" % (dst, e))
        EAL.save_loaded_asset(mesh)
        log("saved " + dst)


# --------------------------------------------------------------------------------------------
# Ground textures (generated: Pure/AVGroundTextures.h, or this machine's own scans)
# --------------------------------------------------------------------------------------------

GROUND_TAG = "AVGround"
# Which scanned surfaces of this machine's packs take the place of generated ones (Docs/WS3.md,
# "Licensed packs stay machine-local"). Gitignored with the packs; without it everything is generated.
# A copy's own file comes before the one it shares with the other copies on this machine.
CONTENT = os.path.join(HERE, "..", "..", "Content")
GROUND_SCANS = os.path.join(CONTENT, "AVLocal", "ground.json")
if not os.path.exists(GROUND_SCANS):
    GROUND_SCANS = os.path.join(CONTENT, "ThirdParty", "AVLocal", "ground.json")


def load_ground_scans(layers):
    """([unreal.AVGroundScan], fingerprint) from GROUND_SCANS; ([], "") without one or with --no-scans."""
    if "--no-scans" in sys.argv[1:] or not os.path.exists(GROUND_SCANS):
        return [], ""
    with open(GROUND_SCANS, "r") as f:
        spec = json.load(f)["layers"]
    ids = dict((l["name"], l["id"]) for l in layers)
    by_id = dict((l["id"], l) for l in layers)
    scans = []
    for name in sorted(spec):
        entry = spec[name]
        if name not in ids:
            warn("terrain: ground.json names no terrain material '%s'" % name)
            continue
        scan = unreal.AVGroundScan()
        scan.set_editor_property("surface", ids[name])
        scan.set_editor_property("size_m", float(entry.get("size_m", 2.0)))
        scan.set_editor_property("open_gl_normal", bool(entry.get("opengl_normal", False)))
        scan.set_editor_property("tint", unreal.LinearColor(*(list(entry.get("tint", [1.0, 1.0, 1.0])) + [1.0])))
        # "tone": the mean colour (linear) the scan is brought to, so that one scan can stand for several rocks.
        scan.set_editor_property("tone", unreal.LinearColor(*(list(entry.get("tone", [0.0, 0.0, 0.0])) + [1.0])))
        ok = True
        for key, prop, needed in (("colour", "colour", True), ("normal", "normal", True), ("roughness", "roughness", True),
                                  ("ao", "occlusion", False), ("height", "height", False)):
            if key not in entry:
                ok = ok and not needed
                continue
            path, _, channel = entry[key].partition(":")  # "/Game/Pack/T_Ground_ORM:G"
            tex = EAL.load_asset(path) if EAL.does_asset_exist(path) else None
            if not isinstance(tex, unreal.Texture2D):
                warn("terrain: %s %s: no texture %s" % (name, key, path))
                ok = ok and not needed
                continue
            scan.set_editor_property(prop, tex)
            if prop not in ("colour", "normal"):
                scan.set_editor_property(prop + "_channel", "RGBA".index(channel.upper() or "R"))
        if ok:
            # A small scan gets the whole layer and repeats more often: repeating it inside the layer
            # looks the same and wastes its detail (2 m on an 8 m layer keeps a quarter of the pixels).
            layer = by_id[ids[name]]
            wanted = 2.0 ** round(math.log2(max(float(entry.get("size_m", 2.0)), 0.01)))
            layer["tiling_m"] = min(max(wanted, 2.0), float(layer["tiling_m"]))
            scan.set_editor_property("tile_m", layer["tiling_m"])
            scans.append(scan)
        else:
            warn("terrain: %s stays generated (needs colour, normal and roughness)" % name)
    log("terrain: %d ground surfaces from local scans" % len(scans))
    used = json.dumps(spec, sort_keys=True) + "|%d|tile" % len(scans)
    return scans, "+" + hashlib.sha1(used.encode("utf-8")).hexdigest()[:10]


def keep_loaded(arrays):
    """The ground is on screen from the first frame. Streamed in, its layers were flat grey for the first second."""
    for t in arrays:
        if not t.get_editor_property("never_stream"):
            t.set_editor_property("never_stream", True)
            EAL.save_loaded_asset(t)
            log("terrain: %s is always loaded" % t.get_name())


def bake_ground(layers):
    """(info, [arrays]) with the baked arrays, reused when they are current; (None, None) without them."""
    baker = getattr(unreal, "AVGroundTextureBaker", None)
    if baker is None or "--flat-ground" in sys.argv[1:]:
        warn("terrain: no ground texture baker (AVRender not built?) or --flat-ground: procedural layers")
        return None, None
    size = 2048
    for a in sys.argv[1:]:
        if a.startswith("--ground-size="):
            size = int(a.split("=", 1)[1])
    scans, fingerprint = load_ground_scans(layers)
    stamp = "v%d@%d%s" % (baker.get_ground_texture_version(), size, fingerprint)
    paths = [TEX_DIR + "/" + n for n in GROUND_ARRAYS]
    if all(EAL.does_asset_exist(p) for p in paths):
        arrays = [EAL.load_asset(p) for p in paths]
        tags = [(EAL.get_metadata_tag(t, GROUND_TAG) or "").split("|") for t in arrays]
        if all(t[0] == stamp and len(t) == 2 for t in tags):
            log("terrain: ground textures %s are current" % stamp)
            keep_loaded(arrays)
            return ground_info(layers, [float(v) for v in tags[0][1].split(",")]), arrays
    if not EAL.does_directory_exist(TEX_DIR):
        EAL.make_directory(TEX_DIR)
    log("terrain: baking ground textures %s (a minute or two)" % stamp)
    info = list(baker.bake_ground_textures(TEX_DIR, size, scans))
    arrays = [EAL.load_asset(p) for p in paths] if info else []
    if not info or not all(arrays):
        warn("terrain: baking failed; procedural layers")
        return None, None
    for t in arrays:
        EAL.set_metadata_tag(t, GROUND_TAG, stamp + "|" + ",".join("%.5f" % v for v in info))
        EAL.save_loaded_asset(t)
    keep_loaded(arrays)
    return ground_info(layers, info), arrays


def ground_info(layers, flat):
    if len(flat) < 4 * len(layers):
        raise RuntimeError("AVGroundTextures.h knows %d materials, av_terrain_layers.json %d" % (len(flat) // 4, len(layers)))
    return [tuple(flat[4 * i:4 * i + 4]) for i in range(len(layers))]


def main(argv):
    if not EAL.does_directory_exist(MAT_DIR):
        EAL.make_directory(MAT_DIR)
    layers = load_layers()
    build_terrain(layers)
    build_water()
    build_river()
    build_underwater()
    build_spray()
    build_ice()
    build_vegetation_placeholder()
    build_placeholder_meshes()
    log("environment materials ready. Run Tools/Editor/av_bind_vegetation.py next to bind plant meshes.")


main(sys.argv[1:])
av_usage.require_all()
