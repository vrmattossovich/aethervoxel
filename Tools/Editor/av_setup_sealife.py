# Copyright AetherVoxel. All rights reserved.
"""
av_setup_sealife.py - builds the materials of the living sea (AVLife).

Run inside the Unreal Editor (Python Editor Script Plugin enabled):
    py "D:/AetherVoxel/Tools/Editor/av_setup_sealife.py"

Creates or rebuilds, under /Game/AVLife/Materials:
  M_AVFish     every animal. Vertex animation: body wave (fish, sharks), wing beat (manta), flipper
               stroke (turtle), bell pulse (jellyfish). Skin: scales, silver flanks, wet highlights,
               gill slits, glossy eyes, thin fins that let light through.
  M_AVReef     corals, sponges, fans, anemones: polyp grain, cavities, soft surge for the soft ones.
  M_AVReefStill  the same skin with no vertex motion, for stony corals. No motion means no velocity pass and
               shadow pages that stay cached: a dense reef is mostly this one.
  M_AVSeaLeaf  kelp and seagrass: two-sided leaves with light shining through, swaying in the surge.

Mesh data (Plugins/AVLife, AVLifeMeshBuilder.h):
  UV0 surface coordinates   UV1 local X, Y (m)   UV2 local Z (m), flex
  UV3 red, green (linear)   UV4 blue, part (0 skin, 0.5 fin or leaf, 1 eye)
Per-instance data of M_AVFish (UAVSeaLifeSubsystem::Render writes it every frame):
  0 swim phase (turns)  1 beat strength  2 body bend  3 tint 0..1
  4-6 side axis, 7-9 up axis (unit, world)  10 size (m)
Parameters (set per species or plant in code; names must match):
  M_AVFish   Motion 0 wave, 1 wings, 2 flippers, 3 pulse; BeatAmp; Shine; Gills; Scales; Glass
  M_AVReef, M_AVSeaLeaf   Sway: metres the tips move
Everything is procedural: no textures, nothing third-party.
"""

import os
import sys

import unreal

_HERE = os.path.dirname(os.path.abspath(__file__))
if _HERE not in sys.path:
    sys.path.insert(0, _HERE)
import av_mpc  # noqa: E402
import av_usage  # noqa: E402

MAT_DIR = "/Game/AVLife/Materials"
MEL = unreal.MaterialEditingLibrary
EAL = unreal.EditorAssetLibrary
TOOLS = unreal.AssetToolsHelpers.get_asset_tools()
F1, F3 = unreal.CustomMaterialOutputType.CMOT_FLOAT1, unreal.CustomMaterialOutputType.CMOT_FLOAT3
MP = unreal.MaterialProperty


def log(msg):
    unreal.log("[AetherVoxel] " + msg)


def warn(msg):
    unreal.log_warning("[AetherVoxel] " + msg)


def try_set(obj, prop, value):
    try:
        obj.set_editor_property(prop, value)
        return True
    except Exception as e:
        warn("could not set %s.%s (%s)" % (obj.get_name(), prop, e))
        return False


def fresh_material(name):
    if not EAL.does_directory_exist(MAT_DIR):
        EAL.make_directory(MAT_DIR)
    path = MAT_DIR + "/" + name
    if EAL.does_asset_exist(path) and not EAL.delete_asset(path):
        warn("could not delete %s; clearing it in place" % path)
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


def scalar(mat, name, default, x, y):
    return node(mat, unreal.MaterialExpressionScalarParameter, x, y, parameter_name=name, default_value=default)


def vector(mat, name, rgb, x, y):
    return node(mat, unreal.MaterialExpressionVectorParameter, x, y, parameter_name=name,
                default_value=unreal.LinearColor(rgb[0], rgb[1], rgb[2], 1.0))


def finish(mat):
    MEL.layout_material_expressions(mat)
    MEL.recompile_material(mat)
    EAL.save_loaded_asset(mat)
    log("saved " + mat.get_path_name())
    av_usage.check(mat)


def uvs(mat, x, y):
    return [node(mat, unreal.MaterialExpressionTextureCoordinate, x, y + 80 * i, coordinate_index=i) for i in range(5)]


# Local mesh coordinates are metres on a 1 m animal: X forward (nose +0.5), Y side, Z up.
FISH_WPO = r"""
const float Tau = 6.2831853;
float3 P = float3(UV1.x, UV1.y, UV2.x);
float Flex = UV2.y;
float3 D = float3(0, 0, 0);
float S = saturate(0.5 - P.x);              // 0 nose .. 1 tail
if (Motion < 0.5)
{
    // Travelling body wave: the head barely yaws, the tail sweeps widest.
    float Env = 0.10 + 0.05 * S * S + 0.85 * S * S * S;
    D.y = BeatAmp * Amp * Env * sin(Tau * (Phase - 0.85 * S));
    // Loose fin edges trail the body.
    D.y += 0.018 * Flex * Amp * sin(Tau * (Phase - 1.2 * S - 0.25 * Flex));
    // Turning curls the whole body around the inside of the turn.
    D.y += 0.22 * Bend * (S - 0.35) * (S - 0.35);
}
else if (Motion < 1.5)
{
    // Wing beat: the tips follow the roots, and the trailing edge follows the leading one.
    float W = abs(P.y) * 2.0;
    D.z = BeatAmp * Amp * W * sqrt(W) * sin(Tau * (Phase - 0.16 * W - 0.22 * S));
    D.y = -sign(P.y) * 0.10 * W * W * abs(D.z);
}
else if (Motion < 2.5)
{
    // Front flippers row together, the rear pair steers half a beat later.
    float Rear = P.x < 0.0 ? 0.5 : 0.0;
    float A = Tau * (Phase - Rear - 0.12 * Flex);
    D.z = BeatAmp * Amp * Flex * sin(A) * (Rear > 0.0 ? 0.35 : 1.0);
    D.x = -0.45 * BeatAmp * Amp * Flex * cos(A) * (Rear > 0.0 ? 0.35 : 1.0);
}
else
{
    // Bell: the margin snaps in and eases out; arms and tentacles trail behind the pulse.
    float Hang = saturate(-P.z * 1.6);
    float Beat = max(0.0, sin(Tau * (Phase - 0.35 * Hang)));
    D.xy = -P.xy * 0.26 * Flex * Beat * Beat * (1.0 - 0.7 * Hang);
    D.z = 0.05 * Flex * Beat;
    D.x += 0.07 * Hang * Hang * sin(Tau * Phase * 1.0 + 9.0 * P.z + 5.0 * P.y);
    D.y += 0.07 * Hang * Hang * cos(Tau * Phase * 1.0 + 8.0 * P.z + 5.0 * P.x);
}
float3 Side = float3(Sx, Sy, Sz), Up = float3(Ux, Uy, Uz);
float3 Fwd = cross(Side, Up);
return (Fwd * D.x + Side * D.y + Up * D.z) * (Size * 100.0);
"""

FISH_SKIN = r"""
struct AVSeaFns {
    float hash(float2 p) { return frac(sin(dot(p, float2(127.1, 311.7))) * 43758.5453); }
    float noise(float2 p) {
        float2 i = floor(p), f = frac(p); float2 u = f * f * (3.0 - 2.0 * f);
        return lerp(lerp(hash(i), hash(i + float2(1, 0)), u.x), lerp(hash(i + float2(0, 1)), hash(i + float2(1, 1)), u.x), u.y);
    }
};
AVSeaFns F;
float3 Base = float3(UV3.xy, UV4.x);
float Part = UV4.y;
float Fin = saturate(1.0 - abs(Part - 0.5) * 4.0), Eye = saturate(Part * 4.0 - 3.0), Skin = saturate(1.0 - Fin - Eye);
float2 Q = UV0;
// Overlapping rows of scales. Their detail fades before it could shimmer.
float2 G = float2(Q.x * 58.0, Q.y * 44.0);
float Row = floor(G.x);
G.y += 0.5 * fmod(Row, 2.0);
float2 C = float2(frac(G.x), frac(G.y) - 0.5);
float Edge = smoothstep(0.55, 1.0, length(float2(C.x * 0.85, C.y * 1.5)));
float Pixel = max(length(ddx(G)), length(ddy(G)));
float Near = saturate(1.2 - 1.6 * Pixel) * Skin;
float Id = F.hash(float2(Row, floor(G.y)));
float ScaleAmt = Scales * Near;
Base *= lerp(1.0, 0.86 + 0.22 * Id - 0.18 * Edge, ScaleAmt);
// Shark skin and everything else: fine mottling.
Base *= lerp(1.0, 0.90 + 0.20 * F.noise(Q * float2(90.0, 120.0)), Near * (1.0 - Scales));
// Every animal is its own shade.
Base *= 0.86 + 0.28 * Tint;
// Gill slits: five short dark lines behind the head, on the flank.
float Slit = 0.0;
for (int I = 0; I < 5; ++I)
{
    float X = Q.x - (0.205 + 0.014 * I);
    Slit = max(Slit, 1.0 - smoothstep(0.0012, 0.0032, abs(X)));
}
float Flank = saturate(1.0 - abs(UV2.x) * 28.0);
Base *= 1.0 - 0.75 * Gills * Slit * Flank * Skin;
// Silver flanks: guanine plates mirror the water around them.
float Silver = Shine * Skin;
Metallic = 0.55 * Silver;
Base = lerp(Base, max(Base, float3(0.62, 0.68, 0.72) * (0.75 + 0.35 * Id)), 0.45 * Silver);
Specular = lerp(0.42, 0.7, saturate(Silver + Eye));
Roughness = lerp(lerp(0.40, 0.24, Silver) + 0.10 * (Id - 0.5) * ScaleAmt, 0.32, Fin);
Roughness = lerp(Roughness, 0.05, Eye);
// Light through fins and jelly.
float Thin = saturate(Fin * 0.8 + Glass);
Through = Base * Thin;
Mask = 1.0;
if (Glass > 0.5)
{
    // The bell is a veil: dense at the rim (grazing view) and around the organs, open elsewhere.
    float Graze = pow(1.0 - saturate(abs(dot(N, V))), 1.6);
    float Organ = saturate((Base.x - Base.z) * 2.0 + 0.2);
    Mask = saturate(0.22 + 0.75 * Graze + 0.5 * Organ);
    Roughness = 0.12;
}
return saturate(Base);
"""

SURGE = r"""
// Two slow swells from different directions, felt less and less with depth in the plant (flex).
float3 Up = normalize(Pos - Centre.xyz);
float3 E = normalize(cross(abs(Up.z) < 0.9 ? float3(0, 0, 1) : float3(1, 0, 0), Up));
float3 N2 = cross(Up, E);
float Flex = UV2.y;
float Ph = dot(Pos, float3(0.0021, 0.0017, 0.0024));
float A = sin(T * 0.62 + Ph - Flex * 1.4) + 0.45 * sin(T * 1.13 + 1.7 * Ph - Flex * 2.6);
float B = 0.6 * sin(T * 0.47 + 2.1 * Ph + 1.0 - Flex * 1.9);
// Leaves flutter on top of the plant's own sway.
float Fl = 0.06 * sin(T * 2.3 + Ph * 3.0 + UV1.x * 9.0 + UV1.y * 7.0 + UV2.x * 2.0);
float Bend = pow(saturate(Flex), 1.4);
float3 Off = (E * (A + Fl) + N2 * (B + Fl)) * Bend * Sway * 55.0;
Off -= Up * dot(Off, Off) / max(400.0 * Sway + 1.0, 1.0) * 0.35;   // a bent plant is lower
return Off;
"""

REEF_SKIN = r"""
struct AVSeaFns {
    float hash(float3 p) { p = frac(p * 0.3183099 + 0.1); p *= 17.0; return frac(p.x * p.y * p.z * (p.x + p.y + p.z)); }
    float noise(float3 x) {
        float3 i = floor(x), f = frac(x); f = f * f * (3.0 - 2.0 * f);
        return lerp(lerp(lerp(hash(i), hash(i + float3(1,0,0)), f.x), lerp(hash(i + float3(0,1,0)), hash(i + float3(1,1,0)), f.x), f.y),
                    lerp(lerp(hash(i + float3(0,0,1)), hash(i + float3(1,0,1)), f.x), lerp(hash(i + float3(0,1,1)), hash(i + float3(1,1,1)), f.x), f.y), f.z);
    }
    // Distance to the nearest polyp cup.
    float cups(float3 x) {
        float3 i = floor(x), f = frac(x); float d = 1.0;
        [unroll] for (int k = 0; k < 27; ++k) {
            int a = k % 3 - 1, b = (k / 3) % 3 - 1, c = k / 9 - 1;
            float3 g = float3(a, b, c);
            float3 o = 0.25 + 0.5 * float3(hash(i + g), hash(i + g + 17.3), hash(i + g + 41.7));
            d = min(d, length(g + o - f));
        }
        return d;
    }
};
AVSeaFns F;
float3 P = float3(UV1.x, UV1.y, UV2.x);
float3 Base = float3(UV3.xy, UV4.x);
// Polyps about 9 mm apart, seen from up close only.
float Fade = saturate(1.4 - Dist / 350.0);
float Cup = 0.5;
[branch] if (Fade > 0.01) Cup = F.cups(P * 110.0);
float Pit = 1.0 - smoothstep(0.12, 0.34, Cup);
float Grain = F.noise(P * 38.0), Blotch = F.noise(P * 6.0 + Rand * 31.0);
Base *= lerp(1.0, 1.0 - 0.45 * Pit + 0.15 * smoothstep(0.34, 0.6, Cup), Fade);
Base *= 0.78 + 0.26 * Grain + 0.22 * Blotch;
// Pink crustose algae and silt on the old, low parts.
float Old = saturate(1.0 - P.z * 6.0) * smoothstep(0.45, 0.7, F.noise(P * 11.0 + 3.0));
Base = lerp(Base, float3(0.34, 0.17, 0.20), 0.6 * Old);
Base *= 0.85 + 0.3 * Rand;
Roughness = 0.62 + 0.25 * Grain;
AO = saturate(0.45 + P.z * 3.5) * lerp(1.0, 0.75, Pit * Fade);
Through = Base * 0.35;
return saturate(Base);
"""

LEAF_SKIN = r"""
struct AVSeaFns {
    float hash(float2 p) { return frac(sin(dot(p, float2(127.1, 311.7))) * 43758.5453); }
    float noise(float2 p) {
        float2 i = floor(p), f = frac(p); float2 u = f * f * (3.0 - 2.0 * f);
        return lerp(lerp(hash(i), hash(i + float2(1, 0)), u.x), lerp(hash(i + float2(0, 1)), hash(i + float2(1, 1)), u.x), u.y);
    }
};
AVSeaFns F;
float3 Base = float3(UV3.xy, UV4.x);
float Leaf = saturate(UV4.y * 2.0);
// Wrinkles along the blade, darker veins, and patches of encrusting growth on old leaves.
float W = F.noise(float2(UV0.x * 9.0, UV0.y * 34.0)) * 0.6 + F.noise(UV0 * float2(22.0, 70.0)) * 0.4;
Base *= lerp(1.0, 0.72 + 0.5 * W, Leaf);
float Crust = smoothstep(0.72, 0.86, F.noise(UV0 * float2(5.0, 11.0) + Rand * 17.0));
Base = lerp(Base, float3(0.42, 0.40, 0.33), 0.35 * Crust * Leaf);
Base *= 0.82 + 0.36 * Rand;
Roughness = lerp(0.55, 0.34 + 0.2 * W, Leaf);
Through = Base * float3(1.25, 1.35, 0.7) * Leaf;
return saturate(Base);
"""


def wire(c, inputs):
    for k, v in inputs.items():
        src, out = v if isinstance(v, tuple) else (v, "")
        link(src, out, c, k)


def build_fish():
    mat = fresh_material("M_AVFish")
    mat.set_editor_property("used_with_instanced_static_meshes", True)
    mat.set_editor_property("blend_mode", unreal.BlendMode.BLEND_MASKED)
    # Subsurface: fins and jellyfish glow against the light; skin has no "Through" and stays solid.
    mat.set_editor_property("shading_model", unreal.MaterialShadingModel.MSM_TWO_SIDED_FOLIAGE)
    try_set(mat, "two_sided", True)
    try_set(mat, "dithered_lod_transition", False)
    uv = uvs(mat, -2000, 0)
    names = ["Phase", "Amp", "Bend", "Tint", "Sx", "Sy", "Sz", "Ux", "Uy", "Uz", "Size"]
    defaults = [0.0, 1.0, 0.0, 0.5, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 1.0]
    data = {n: node(mat, unreal.MaterialExpressionPerInstanceCustomData, -2000, 500 + 80 * i, data_index=i, const_default_value=defaults[i])
            for i, n in enumerate(names)}
    motion = scalar(mat, "Motion", 0.0, -1700, 500)
    beat = scalar(mat, "BeatAmp", 0.09, -1700, 580)

    wpo_in = ["UV1", "UV2", "Motion", "BeatAmp"] + [n for n in names if n != "Tint"]
    w = custom(mat, -1200, 600, "AV swimming", FISH_WPO, wpo_in, F3)
    wire(w, {"UV1": uv[1], "UV2": uv[2], "Motion": motion, "BeatAmp": beat})
    wire(w, {n: data[n] for n in names if n != "Tint"})
    to_prop(w, "", MP.MP_WORLD_POSITION_OFFSET)

    # Per-instance data exists in the vertex shader only: hand the tint over.
    tint = data["Tint"]
    try:
        vi = node(mat, unreal.MaterialExpressionVertexInterpolator, -1500, 760)
        if MEL.connect_material_expressions(tint, "", vi, ""):
            tint = vi
        else:
            raise RuntimeError("no input")
    except Exception as e:
        warn("vertex interpolator unavailable (%s): every fish of a species has the same shade" % e)
        tint = node(mat, unreal.MaterialExpressionConstant, -1500, 760, r=0.5)

    n = node(mat, unreal.MaterialExpressionVertexNormalWS, -1500, 200)
    v = node(mat, unreal.MaterialExpressionCameraVectorWS, -1500, 280)
    c = custom(mat, -900, 0, "AV fish skin", FISH_SKIN, ["UV0", "UV2", "UV3", "UV4", "Tint", "Shine", "Gills", "Scales", "Glass", "N", "V"], F3,
               [("Metallic", F1), ("Specular", F1), ("Roughness", F1), ("Through", F3), ("Mask", F1)])
    wire(c, {"UV0": uv[0], "UV2": uv[2], "UV3": uv[3], "UV4": uv[4], "Tint": tint, "N": n, "V": v,
             "Shine": scalar(mat, "Shine", 0.0, -1500, -300), "Gills": scalar(mat, "Gills", 0.0, -1500, -220),
             "Scales": scalar(mat, "Scales", 1.0, -1500, -140), "Glass": scalar(mat, "Glass", 0.0, -1500, -60)})
    to_prop(c, "", MP.MP_BASE_COLOR)
    to_prop(c, "Metallic", MP.MP_METALLIC)
    to_prop(c, "Specular", MP.MP_SPECULAR)
    to_prop(c, "Roughness", MP.MP_ROUGHNESS)
    to_prop(c, "Through", MP.MP_SUBSURFACE_COLOR)
    # A dithered mask reads as a veil and still writes depth, so the underwater fog treats jellyfish
    # as near objects (a translucent bell would be fogged like the water behind it).
    try:
        dither = node(mat, unreal.MaterialExpressionMaterialFunctionCall, -500, 300)
        dither.set_material_function(EAL.load_asset("/Engine/Functions/Engine_MaterialFunctions02/Utility/DitherTemporalAA"))
        link(c, "Mask", dither, "Alpha Threshold")
        to_prop(dither, "Result", MP.MP_OPACITY_MASK)
        mat.set_editor_property("opacity_mask_clip_value", 0.3333)
    except Exception as e:
        warn("DitherTemporalAA unavailable (%s): jellyfish are solid" % e)
    finish(mat)


def surge(mat, uv, x, y):
    mpc = av_mpc.ensure_sky_mpc()
    s = custom(mat, x + 500, y, "AV surge", SURGE, ["UV1", "UV2", "Pos", "Centre", "T", "Sway"], F3)
    wire(s, {"UV1": uv[1], "UV2": uv[2],
             "Pos": node(mat, unreal.MaterialExpressionWorldPosition, x, y),
             "Centre": av_mpc.collection_param(MEL, mat, mpc, "PlanetCentre", x, y + 160),
             "T": node(mat, unreal.MaterialExpressionTime, x, y + 240),
             "Sway": scalar(mat, "Sway", 0.0, x, y + 320)})
    to_prop(s, "", MP.MP_WORLD_POSITION_OFFSET)


def build_reef(name, sways):
    mat = fresh_material(name)
    mat.set_editor_property("used_with_instanced_static_meshes", True)
    mat.set_editor_property("shading_model", unreal.MaterialShadingModel.MSM_TWO_SIDED_FOLIAGE)
    try_set(mat, "two_sided", True)  # plates and sponge tubes show their inside
    uv = uvs(mat, -1800, 0)
    c = custom(mat, -900, 0, "AV reef skin", REEF_SKIN, ["UV1", "UV2", "UV3", "UV4", "Dist", "Rand"], F3,
               [("Roughness", F1), ("AO", F1), ("Through", F3)])
    wire(c, {"UV1": uv[1], "UV2": uv[2], "UV3": uv[3], "UV4": uv[4],
             "Dist": node(mat, unreal.MaterialExpressionPixelDepth, -1500, 420),
             "Rand": node(mat, unreal.MaterialExpressionPerInstanceRandom, -1500, 500)})
    to_prop(c, "", MP.MP_BASE_COLOR)
    to_prop(c, "Roughness", MP.MP_ROUGHNESS)
    to_prop(c, "AO", MP.MP_AMBIENT_OCCLUSION)
    to_prop(c, "Through", MP.MP_SUBSURFACE_COLOR)
    if sways:
        surge(mat, uv, -1500, 700)
    finish(mat)


def build_leaf():
    mat = fresh_material("M_AVSeaLeaf")
    mat.set_editor_property("used_with_instanced_static_meshes", True)
    mat.set_editor_property("shading_model", unreal.MaterialShadingModel.MSM_TWO_SIDED_FOLIAGE)
    try_set(mat, "two_sided", True)
    uv = uvs(mat, -1800, 0)
    c = custom(mat, -900, 0, "AV sea leaf", LEAF_SKIN, ["UV0", "UV3", "UV4", "Rand"], F3, [("Roughness", F1), ("Through", F3)])
    wire(c, {"UV0": uv[0], "UV3": uv[3], "UV4": uv[4], "Rand": node(mat, unreal.MaterialExpressionPerInstanceRandom, -1500, 500)})
    to_prop(c, "", MP.MP_BASE_COLOR)
    to_prop(c, "Roughness", MP.MP_ROUGHNESS)
    to_prop(c, "Through", MP.MP_SUBSURFACE_COLOR)
    surge(mat, uv, -1500, 700)
    finish(mat)


def main():
    build_fish()
    build_reef("M_AVReef", True)
    build_reef("M_AVReefStill", False)
    build_leaf()
    log("sea life materials done: try AV.Player.GotoReef warm, then AV.Player.SeaTest.")


main()
av_usage.require_all()
