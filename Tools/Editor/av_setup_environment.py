# Copyright AetherVoxel. All rights reserved.
"""
av_setup_environment.py - builds the environment materials AVVoxel and AVRender look for.

Run inside the Unreal Editor (Python Editor Script Plugin enabled):
    Tools > Execute Python Script...  ->  Tools/Editor/av_setup_environment.py
or from the Output Log's Python console:
    py "D:/AetherVoxel/Tools/Editor/av_setup_environment.py"
Optional flags (Python console only): --arrays (build terrain texture arrays from the
'textures' entries in av_terrain_layers.json first), --suggest (print candidate scanned texture
sets per layer and stop).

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

Each material id renders from av_terrain_layers.json: a procedural layer (colour, roughness,
bumpiness, periodic 3D noise) until the layer lists scanned textures; with texture arrays built
(--arrays) those layers switch to triplanar-sampled BaseColor/Normal/ORM, height-blended.
"""

import json
import os
import re
import sys

import unreal

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import av_mpc  # noqa: E402  (shared sky/weather parameters: wetness and snow cover)
import av_trails  # noqa: E402  (footprints, tracks and trampled grass; assets from av_setup_trails.py)
MAT_DIR = "/Game/AVRender/Materials"
TEX_DIR = "/Game/AVRender/Textures"
ARRAY_NAMES = {"BaseColor": "TA_AVTerrain_BaseColor", "Normal": "TA_AVTerrain_Normal", "ORM": "TA_AVTerrain_ORM"}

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


def finish(mat):
    MEL.layout_material_expressions(mat)
    MEL.recompile_material(mat)
    EAL.save_loaded_asset(mat)
    log("saved " + mat.get_path_name())


def hlsl_array(kind, name, values, fmt):
    return "static const %s %s[%d] = {%s};\n" % (kind, name, len(values), ", ".join(fmt(v) for v in values))


# Shared HLSL: periodic integer-hash value noise. Period P is in lattice cells; at frequency F
# cells per metre the pattern repeats every 1024 m when P = 1024 * F.
NOISE_HLSL = r"""
struct AVNoise
{
    float Hash(float3 C, float P)
    {
        C = C - P * floor(C / P);
        uint3 U = uint3(C);
        uint H = U.x * 1597334677u ^ U.y * 3812015801u ^ U.z * 2798796415u;
        H = (H ^ (H >> 16)) * 0x7feb352du;
        H = (H ^ (H >> 15)) * 0x846ca68bu;
        H ^= H >> 16;
        return float(H & 0xffffffu) / 16777215.0;
    }
    float Value(float3 X, float P)
    {
        float3 I = floor(X);
        float3 F = X - I;
        float3 U = F * F * F * (F * (F * 6.0 - 15.0) + 10.0);
        float A = lerp(Hash(I, P), Hash(I + float3(1, 0, 0), P), U.x);
        float B = lerp(Hash(I + float3(0, 1, 0), P), Hash(I + float3(1, 1, 0), P), U.x);
        float C = lerp(Hash(I + float3(0, 0, 1), P), Hash(I + float3(1, 0, 1), P), U.x);
        float D = lerp(Hash(I + float3(0, 1, 1), P), Hash(I + float3(1, 1, 1), P), U.x);
        return lerp(lerp(A, B, U.y), lerp(C, D, U.y), U.z);
    }
    // F must make 1024 * F a whole number.
    float At(float3 Pm, float F) { return Value(Pm * F, 1024.0 * F); }
};
"""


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


def terrain_hlsl(layers, slices):
    """slices[id] = texture-array slice of that material id, or -1 for procedural."""
    n = len(layers)
    tables = ""
    tables += hlsl_array("float3", "Col", [[srgb_to_linear(c) for c in L["color_srgb"]] for L in layers],
                         lambda v: "float3(%.4f, %.4f, %.4f)" % tuple(v))
    tables += hlsl_array("float3", "FarCol", [[srgb_to_linear(c) for c in L.get("far_color_srgb", L["color_srgb"])] for L in layers],
                         lambda v: "float3(%.4f, %.4f, %.4f)" % tuple(v))
    tables += hlsl_array("float", "Rough", [L["roughness"] for L in layers], lambda v: "%.3f" % v)
    tables += hlsl_array("float", "Bump", [L["bumpiness"] for L in layers], lambda v: "%.3f" % v)
    tables += hlsl_array("float", "Tile", [float(L["tiling_m"]) for L in layers], lambda v: "%.1f" % v)
    tables += hlsl_array("int", "Slice", slices, lambda v: "%d" % v)
    tables += hlsl_array("int", "Pattern", [PATTERNS.get(L.get("pattern", ""), 0) for L in layers], lambda v: "%d" % v)
    tables += hlsl_array("float", "OrmBIsHeight", [1.0 if L.get("textures", {}).get("orm_b_is_height", True) else 0.0 for L in layers],
                         lambda v: "%.1f" % v)
    use_arrays = any(s >= 0 for s in slices)

    code = NOISE_HLSL + "AVNoise Nz;\n" + tables + r"""
const int NUM = %d;
float3 Pm = LocalCm * 0.01 + Org;                 // texture-space metres (periodic in 1024)
float3 Nv = normalize(N);
float W[8] = {VC.r, VC.g, VC.b, VC.a, W45.x, W45.y, W67.x, W67.y};
float Id[8] = {P0, P1, P2, P3, P4, P5, P6, P7};
float Detail = 1.0 / (1.0 + max(Lod, 0.0));        // coarse chunks: less micro detail

// Shared noise fields (one set for all layers; layers differ by how they use them).
float Macro = Nz.At(Pm, 1.0 / 64.0) * 0.6 + Nz.At(Pm, 1.0 / 16.0) * 0.4;
float Mid = Nz.At(Pm, 0.25);
float Fine = Nz.At(Pm, 1.0) * 0.6 + Nz.At(Pm, 4.0) * 0.4;
const float E = 0.05;
float Fx = Nz.At(Pm + float3(E, 0, 0), 1.0) * 0.6 + Nz.At(Pm + float3(E, 0, 0), 4.0) * 0.4;
float Fy = Nz.At(Pm + float3(0, E, 0), 1.0) * 0.6 + Nz.At(Pm + float3(0, E, 0), 4.0) * 0.4;
float Fz = Nz.At(Pm + float3(0, 0, E), 1.0) * 0.6 + Nz.At(Pm + float3(0, 0, E), 4.0) * 0.4;
float3 G = float3(Fx - Fine, Fy - Fine, Fz - Fine) / E;
G -= dot(G, Nv) * Nv;

// Far field. Kilometres away nothing above is visible any more: the 1024 m texture space averages
// to one flat colour per layer, vegetation is no longer drawn (forest floor shows instead of
// canopy) and a vertex per 0.5-2 km turns layer edges into triangles. From orbit that read as
// flat colour islands with crisp outlines. So with distance (FarK: 1.5 km -> 13.5 km):
//  * each layer fades to its far colour (canopy green over forest floor, olive over scrub dirt),
//  * planet-scale noise on planet-relative metres (Pp: not periodic; float precision is ample
//    at kilometre scales and it is stable under origin rebasing) varies brightness and dryness,
//  * layer edges blend wider and meander with that noise instead of following triangles.
float FarK = saturate((Depth * 0.01 - 1500.0) / 12000.0);
float3 Pk = Pp * 0.01;
float F1 = Nz.Value(Pk / 1700.0, 4096.0);
float F2 = Nz.Value(Pk / 6100.0 + 17.0, 4096.0);
float F3 = Nz.Value(Pk / 23000.0 + 41.0, 4096.0);
float Big = F1 * 0.3 + F2 * 0.35 + F3 * 0.35;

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
float Win = lerp(0.2, 0.9, FarK);
float Wsum = 0.0;
float3 Alb = 0;
float3 FarAlb = 0;
float Rgh = 0;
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
    Rgh += saturate(Rough[id] + (Fine - 0.5) * 0.15) * w;
    Bmp += Bump[id] * w;
    Occ += lerp(1.0, 0.75 + 0.25 * Fine, Bump[id]) * w;
    Wsum += w;
    // Procedural cut-stone patterns; a layer with scanned textures draws its own.
    bool Proc = Slice[id] < 0;
    PatA += (Pattern[id] == 1 && Proc) ? w : 0.0;
    PatP += (Pattern[id] == 2 && Proc) ? w : 0.0;
}
Wsum = max(Wsum, 1e-4);
Alb /= Wsum; FarAlb /= Wsum; Rgh /= Wsum; Bmp /= Wsum; Occ /= Wsum;
// Drier and warmer or lusher and cooler patches, brighter and darker regions.
FarAlb *= lerp(float3(1.06, 1.0, 0.86), float3(0.9, 1.02, 1.07), F2) * (0.72 + 0.56 * Big);
float3 Nw = normalize(Nv - G * (0.12 * Bmp * Detail));
""" + CUT_STONE_HLSL + "\n"
    # Fill NUM by name: "A + B + C % n" formats only C, and CUT_STONE_HLSL may hold '%' (HLSL modulo).
    code = code.replace("const int NUM = %d;", "const int NUM = %d;" % n, 1)

    if use_arrays:
        code += r"""
// Scanned layers: triplanar BaseColor / Normal / ORM for the three heaviest slots (27 samples).
float3 Bw = pow(abs(Nv), 4.0);
Bw /= dot(Bw, 1.0);
int Top[3] = {0, 0, 0};
float TopW[3] = {-1.0, -1.0, -1.0};
[unroll] for (int k3 = 0; k3 < 8; ++k3)
{
    float w = max(H[k3] - (Hmax - 0.2), 0.0);
    if (w > TopW[0])      { TopW[2] = TopW[1]; Top[2] = Top[1]; TopW[1] = TopW[0]; Top[1] = Top[0]; TopW[0] = w; Top[0] = k3; }
    else if (w > TopW[1]) { TopW[2] = TopW[1]; Top[2] = Top[1]; TopW[1] = w; Top[1] = k3; }
    else if (w > TopW[2]) { TopW[2] = w; Top[2] = k3; }
}
float3 TAlb = 0; float TR = 0; float TO = 0; float3 TN = 0; float TW = 0; float PW = 0;
[unroll] for (int t = 0; t < 3; ++t)
{
    int id = clamp(int(Id[Top[t]] + 0.5), 0, NUM - 1);
    int s = max(Slice[id], 0);
    float w0 = max(TopW[t], 0.0);
    float w = Slice[id] >= 0 ? w0 : 0.0;   // no branch around the samples: gradients stay valid
    PW += w0 - w;
    float3 P = Pm / Tile[id];
    float2 Ux = P.zy, Uy = P.xz, Uz = P.xy;
    float3 Ax = TexBC.Sample(TexBCSampler, float3(Ux, s)).rgb;
    float3 Ay = TexBC.Sample(TexBCSampler, float3(Uy, s)).rgb;
    float3 Az = TexBC.Sample(TexBCSampler, float3(Uz, s)).rgb;
    float3 Ox = TexORM.Sample(TexORMSampler, float3(Ux, s)).rgb;
    float3 Oy = TexORM.Sample(TexORMSampler, float3(Uy, s)).rgb;
    float3 Oz = TexORM.Sample(TexORMSampler, float3(Uz, s)).rgb;
    float2 Nx2 = TexN.Sample(TexNSampler, float3(Ux, s)).rg * 2.0 - 1.0;
    float2 Ny2 = TexN.Sample(TexNSampler, float3(Uy, s)).rg * 2.0 - 1.0;
    float2 Nz2 = TexN.Sample(TexNSampler, float3(Uz, s)).rg * 2.0 - 1.0;
    // Whiteout triplanar normal blend (tangent normals swizzled onto each projection axis).
    float3 tx = float3(Nx2 + Nv.zy, sqrt(saturate(1.0 - dot(Nx2, Nx2))) * Nv.x);
    float3 ty = float3(Ny2 + Nv.xz, sqrt(saturate(1.0 - dot(Ny2, Ny2))) * Nv.y);
    float3 tz = float3(Nz2 + Nv.xy, sqrt(saturate(1.0 - dot(Nz2, Nz2))) * Nv.z);
    float3 n3 = normalize(tx.zyx * Bw.x + ty.xzy * Bw.y + tz.xyz * Bw.z);
    float3 orm = Ox * Bw.x + Oy * Bw.y + Oz * Bw.z;
    // Break up visible tiling with the macro noise.
    TAlb += (Ax * Bw.x + Ay * Bw.y + Az * Bw.z) * (0.85 + 0.3 * Macro) * w;
    TR += orm.g * w;
    TO += orm.r * w;
    TN += n3 * w;
    TW += w;
}
if (TW > 1e-4)
{
    float k = TW / max(TW + PW, 1e-4);   // share of the pixel drawn by scanned layers
    Alb = lerp(Alb, TAlb / TW, k);
    Rgh = lerp(Rgh, TR / TW, k);
    Occ = lerp(Occ, TO / TW, k);
    Nw = normalize(lerp(Nw, normalize(TN), k));
}
"""
    code += r"""
Alb = lerp(Alb, FarAlb, FarK * 0.85);
Occ = lerp(Occ, 1.0, FarK);
Roughness = Rgh;
NormalWS = Nw;
AO = Occ;
return Alb;
"""
    return code


def build_terrain(layers):
    slices = [-1] * len(layers)
    arrays = {k: EAL.load_asset(TEX_DIR + "/" + v) if EAL.does_asset_exist(TEX_DIR + "/" + v) else None
              for k, v in ARRAY_NAMES.items()}
    have_arrays = all(arrays.values())
    if have_arrays:
        s = 0
        for L in layers:
            if L.get("textures"):
                slices[L["id"]] = s
                s += 1
        if s == 0:
            have_arrays = False
    if not have_arrays:
        slices = [-1] * len(layers)
        log("terrain: procedural layers only (no texture arrays in %s; see --arrays)" % TEX_DIR)
    else:
        log("terrain: %d scanned layers from texture arrays" % sum(1 for s in slices if s >= 0))

    mat = fresh_material("M_AVTerrain")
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

    inputs = ["LocalCm", "Org", "N", "VC", "W45", "W67"] + ["P%d" % k for k in range(8)] + ["Lod", "WP", "Centre", "Depth", "Pp"]
    if have_arrays:
        inputs += ["TexBC", "TexN", "TexORM"]
    c = custom(mat, -900, 200, "AV terrain (triplanar, palette blend)", terrain_hlsl(layers, slices), inputs, F3,
               [("Roughness", F1), ("NormalWS", F3), ("AO", F1)])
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
    if have_arrays:
        samplers = {"BaseColor": unreal.MaterialSamplerType.SAMPLERTYPE_COLOR,
                    "Normal": unreal.MaterialSamplerType.SAMPLERTYPE_NORMAL,
                    "ORM": unreal.MaterialSamplerType.SAMPLERTYPE_MASKS}
        pins = {"BaseColor": "TexBC", "Normal": "TexN", "ORM": "TexORM"}
        for i, (k, tex) in enumerate(arrays.items()):
            t = node(mat, unreal.MaterialExpressionTextureObject, -1300, 1600 + 120 * i, texture=tex, sampler_type=samplers[k])
            link(t, "", c, pins[k])

    # Weather on the ground (UAVWeatherSubsystem via MPC_AVSky): wet darkening and glossy puddles
    # on flats, snow cover on up-facing surfaces. "Up" is away from the planet centre, never +Z.
    weather = av_mpc.collection_param(MEL, mat, mpc, "Weather", -600, 1100)
    w = custom(mat, -300, 300, "AV wetness and snow cover", TERRAIN_WEATHER_HLSL,
               ["BaseColor", "Rough", "NormalWS", "WP", "Centre", "Weather"], F3, [("RoughOut", F1)])
    link(c, "", w, "BaseColor")
    link(c, "Roughness", w, "Rough")
    link(c, "NormalWS", w, "NormalWS")
    link(wp, "", w, "WP")
    link(centre, "", w, "Centre")
    link(weather, "", w, "Weather")

    # Footprints, wheel tracks and scour in snow and sand (UAVSurfaceTrailSubsystem). Needs the
    # render targets from av_setup_trails.py; without them the terrain is built as before.
    targets = av_trails.load_targets()
    if targets:
        t = build_terrain_trails(mat, mpc, layers, targets, w, c, wp, centre, weather, local, org, vc, vca, uv0, uv1, palette)
        to_prop(t, "", unreal.MaterialProperty.MP_BASE_COLOR)
        to_prop(t, "RoughOut", unreal.MaterialProperty.MP_ROUGHNESS)
        to_prop(t, "NormalOut", unreal.MaterialProperty.MP_NORMAL)
        to_prop(t, "AOOut", unreal.MaterialProperty.MP_AMBIENT_OCCLUSION)
        log("terrain: footprints and tracks on (trail render targets found)")
    else:
        warn("terrain: no trail render targets (run av_setup_trails.py first): footprints and tracks are off")
        to_prop(w, "", unreal.MaterialProperty.MP_BASE_COLOR)
        to_prop(w, "RoughOut", unreal.MaterialProperty.MP_ROUGHNESS)
        to_prop(c, "NormalWS", unreal.MaterialProperty.MP_NORMAL)
        to_prop(c, "AO", unreal.MaterialProperty.MP_AMBIENT_OCCLUSION)
    finish(mat)


def build_terrain_trails(mat, mpc, layers, targets, w, c, wp, centre, weather, local, org, vc, vca, uv0, uv1, palette):
    """The trail node after the weather node: depressions, rims, parallax, ripples (av_trails.py)."""
    inputs = (["BaseColor", "Rough", "NormalWS", "AO", "WP", "Centre", "Weather", "VC", "W45", "W67"] +
              ["P%d" % k for k in range(8)] + ["LocalCm", "Org", "CamPos", "Drift"] +
              [p for p, _ in av_trails.TERRAIN_MPC_INPUTS] + ["T0", "T1", "T2"])
    t = custom(mat, 0, 300, "AV footprints and tracks", av_trails.terrain_trail_hlsl(layers), inputs, F3,
               [("RoughOut", F1), ("NormalOut", F3), ("AOOut", F1)])
    link(w, "", t, "BaseColor")
    link(w, "RoughOut", t, "Rough")
    link(c, "NormalWS", t, "NormalWS")
    link(c, "AO", t, "AO")
    link(wp, "", t, "WP")
    link(centre, "", t, "Centre")
    link(weather, "", t, "Weather")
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


TERRAIN_WEATHER_HLSL = r"""
float3 Up = normalize(WP - Centre.xyz);
float3 N = normalize(NormalWS);
float Flat = saturate((dot(N, Up) - 0.55) / 0.35);
float Wet = Weather.x;
float Snow = saturate(Weather.y * 1.3 * Flat - 0.2 * (1.0 - Flat));
// Porous (rough) ground darkens more when wet; smooth rock mostly turns glossy.
float Porous = saturate(Rough);
float3 C = BaseColor * lerp(1.0, lerp(0.75, 0.5, Porous), Wet * (0.4 + 0.6 * Flat));
RoughOut = lerp(Rough, lerp(0.35, 0.08, Flat), Wet);
C = lerp(C, float3(0.88, 0.9, 0.94), Snow);
RoughOut = lerp(RoughOut, 0.7, Snow);
return C;
"""


# --------------------------------------------------------------------------------------------
# Water and ice
# --------------------------------------------------------------------------------------------

# Water HLSL (waves read from AVWater.h, ripples, underwater view) lives in av_water_hlsl.py,
# plain Python so CI can check it against the C++ physics without the editor.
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


def ripple_texture_param(mat, x, y):
    t = node(mat, unreal.MaterialExpressionTextureObjectParameter, x, y, parameter_name="RippleTex")
    black = unreal.load_asset("/Engine/EngineResources/Black.Black")
    if black:
        try_set(t, "texture", black)
    return t


def build_water():
    mat = fresh_material("M_AVWater")
    mat.set_editor_property("shading_model", unreal.MaterialShadingModel.MSM_SINGLE_LAYER_WATER)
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
                "RipNrm", "RipFoamS", "FoamOpS", "DebugFlat", "ScatBase", "FoamCrisp", "FoamMode", "DebugFoam", "MinRough", "FoamLight", "ExpInv", "FoamAlbedo", "WaterSpec",
                "RipCaus", "RipTexel", "BedDepth", "CausticSun", "CausticCrisp", "CausticTint", "DebugCaus", "AbsC", "CausticFres"], F3,
               [("BaseOut", F3), ("RoughOut", F1), ("OpacityOut", F1), ("EmissiveOut", F3), ("ScatterOut", F3), ("SpecOut", F1)])
    for n, src in (("LocalCm", local), ("Org", org), ("N", nrm), ("T", t), ("Depth", depth), ("Chop", chop),
                   ("Rough", rough), ("WP", wp), ("RipC", ripc), ("RipAX", ripx), ("RipAY", ripy),
                   ("RipInv", ripinv), ("RipOn", ripon), ("RipTex", riptex), ("Vcam", camv), ("MinReflectUp", minup),
                   ("RipNrm", ripnrm), ("RipFoamS", ripfoam), ("FoamOpS", foamop), ("DebugFlat", dbgflat), ("ScatBase", scat),
                   ("FoamCrisp", crisp), ("FoamMode", foammode), ("DebugFoam", dbgfoam), ("MinRough", minrough),
                   ("FoamLight", foamlight_rgb), ("ExpInv", expinv),
                   ("FoamAlbedo", foamalb), ("WaterSpec", wspec),
                   ("RipCaus", ripcaus), ("RipTexel", riptexel), ("BedDepth", beddepth), ("CausticSun", caussun),
                   ("CausticCrisp", causcrisp), ("CausticTint", caustint), ("DebugCaus", dbgcaus), ("AbsC", absc_rgb),
                   ("CausticFres", causfres)):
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
    # Per pixel: foam (aerated water) scatters far more (av_water_hlsl.py ScatterOut).
    link_any(c, "ScatterOut", out, ["Scattering Coefficients", "ScatteringCoefficients"])
    link_any(absn, "", out, ["Absorption Coefficients", "AbsorptionCoefficients"])
    link_any(phase, "", out, ["Phase G", "PhaseG"])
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
# Scanned textures (optional)
# --------------------------------------------------------------------------------------------

SUFFIXES = {"BaseColor": ("_basecolor", "_albedo", "_d", "_bc", "_b", "_diffuse"),
            "Normal": ("_normal", "_n"),
            "ORM": ("_orm", "_ordp", "_ord", "_ard", "_arm")}


def suggest(layers):
    """Print texture sets whose asset names contain words of each layer's Fab search hint."""
    reg = unreal.AssetRegistryHelpers.get_asset_registry()
    flt = unreal.ARFilter(class_paths=[unreal.TopLevelAssetPath("/Script/Engine", "Texture2D")], package_paths=["/Game"], recursive_paths=True)
    names = [(str(a.asset_name), str(a.package_name)) for a in reg.get_assets(flt)]
    for L in layers:
        words = [w for w in L["fab_search"].replace("/", " ").split() if len(w) > 3]
        hits = [p for n, p in names if any(w in n.lower() for w in words) and n.lower().endswith(SUFFIXES["BaseColor"])]
        log("%-12s %s" % (L["name"], ", ".join(hits[:4]) if hits else "-"))


def build_arrays(layers):
    """Texture2DArrays of BaseColor/Normal/ORM in material-id order (only layers with textures).
    All source textures of one kind must share resolution and compression (download every Fab
    surface at the same size, e.g. 2K)."""
    if not EAL.does_directory_exist(TEX_DIR):
        EAL.make_directory(TEX_DIR)
    textured = [L for L in layers if L.get("textures")]
    if not textured:
        warn("no layer in av_terrain_layers.json has a 'textures' entry; nothing to build")
        return
    for kind, name in ARRAY_NAMES.items():
        srcs = []
        for L in textured:
            path = L["textures"].get(kind)
            tex = EAL.load_asset(path) if path else None
            if not tex:
                warn("layer %s: %s texture '%s' missing; arrays not built" % (L["name"], kind, path))
                return
            srcs.append(tex)
        full = TEX_DIR + "/" + name
        if EAL.does_asset_exist(full):
            EAL.delete_asset(full)
        try:
            factory = unreal.Texture2DArrayFactory()
            factory.set_editor_property("initial_textures", srcs)
            arr = TOOLS.create_asset(name, TEX_DIR, unreal.Texture2DArray, factory)
            if kind == "Normal":
                arr.set_editor_property("compression_settings", unreal.TextureCompressionSettings.TC_NORMALMAP)
            elif kind == "ORM":
                arr.set_editor_property("compression_settings", unreal.TextureCompressionSettings.TC_MASKS)
                arr.set_editor_property("srgb", False)
            EAL.save_loaded_asset(arr)
            log("built %s (%d slices)" % (full, len(srcs)))
        except Exception as e:  # editor API names differ between engine versions
            warn("could not build %s automatically (%s). Create it by hand: select the %s textures in "
                 "layer-id order > right click > Create Texture Array, name it %s, save under %s." % (name, e, kind, name, TEX_DIR))
            return


def main(argv):
    if not EAL.does_directory_exist(MAT_DIR):
        EAL.make_directory(MAT_DIR)
    layers = load_layers()
    if "--suggest" in argv:
        suggest(layers)
        return
    if "--arrays" in argv:
        build_arrays(layers)
    build_terrain(layers)
    build_water()
    build_underwater()
    build_spray()
    build_ice()
    build_vegetation_placeholder()
    build_placeholder_meshes()
    log("environment materials ready. Run Tools/Editor/av_bind_vegetation.py next to bind plant meshes.")


main(sys.argv[1:])
