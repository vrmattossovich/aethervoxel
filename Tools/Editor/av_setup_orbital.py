# Copyright AetherVoxel. All rights reserved.
"""
av_setup_orbital.py - builds the materials AVOrbital's body impostors look for.

Run inside the Unreal Editor (Python Editor Script Plugin enabled):
    py "D:/AetherVoxel/Tools/Editor/av_setup_orbital.py"

Creates or rebuilds, under /Game/AVOrbital/Materials:
  M_AVGasGiant      a gas giant from orbit: unlit, masked. The view ray is traced against the true
                    cloud-deck sphere (the engine sphere around it is only a proxy, 3 % larger), so
                    the limb is a perfect circle at any size. Shaded with the body's baked cloud-top
                    map (UAVGasGiantLookSubsystem) and the haze optics of Pure/AVGasGiantLook.h:
                    Minnaert limb darkening, two-way haze transmission, single-scattered haze glow
                    (bright limb, glowing crescent at high phase), plus fine flow-aligned streaks
                    when the map is magnified. Dithers out with Opacity for the hand-off.
  M_AVGasGiantRim   the thin atmospheric rim against space: translucent, additive, unlit; the
                    grazing optical depth of the haze above the deck (Chapman), lit by the sun at
                    the tangent point. Zero over the disc itself, so it never double-counts.

The HLSL mirrors AV::GasGiant::DiscRadiance / RimRadiance line for line (the pure tests pin their
behaviour); change both together.

Contract with UAVOrbitalSubsystem::UpdateImpostors (set on dynamic instances every frame):
  Scalars  DeckRadius (UU, radius of the analytic deck at the impostor's scale), Opacity 0..1 (rim),
           RimGain, MapReady 0/1, MapWidth (texels), TrueScale (impostor UU -> true UU)
  NearFade x = true distance (UU) inside which the disc has handed over to the cloud deck, y = band
  TrueDepth 0..1: write depth at the true distance of the deck (pixel depth offset) so the volumetric
           clouds draw over the impostor; 0 keeps the proxy's depth
  Vectors  AxisX/Y/Z (the body's planet-fixed axes in world space; spin axis = AxisZ),
           SunDir (unit, world, from the body toward the star), Sun (illuminance, lux x colour),
           Tau (vertical haze optical depth RGB), Omega (single-scattering albedo RGB),
           Optics (HG g, Minnaert k, scale height / deck radius, rim top / deck radius),
           Color (flat colour until the map is baked)
  Texture  Map (equirectangular: U = longitude from -180 deg, V = latitude from +90 deg; sRGB)
Units: radiance per unit irradiance x Sun (lux) = luminance (cd/m2, nits), the same scale the
scene's directional sun puts on a lit surface, so the giant sits correctly under auto exposure.
"""

import unreal

MAT_DIR = "/Game/AVOrbital/Materials"
MEL = unreal.MaterialEditingLibrary
EAL = unreal.EditorAssetLibrary
TOOLS = unreal.AssetToolsHelpers.get_asset_tools()
F1, F3 = unreal.CustomMaterialOutputType.CMOT_FLOAT1, unreal.CustomMaterialOutputType.CMOT_FLOAT3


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


def link_any(src, src_out, dst, dst_names):
    """Connect to the first input name the node accepts (pin names differ between engine versions)."""
    for n in dst_names:
        if MEL.connect_material_expressions(src, src_out, dst, n):
            return True
    warn("could not connect %s.%s -> %s.%s" % (src.get_name(), src_out, dst.get_name(), "/".join(dst_names)))
    return False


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


def vector(mat, name, rgba, x, y):
    return node(mat, unreal.MaterialExpressionVectorParameter, x, y, parameter_name=name,
                default_value=unreal.LinearColor(rgba[0], rgba[1], rgba[2], rgba[3] if len(rgba) > 3 else 1.0))


def finish(mat):
    MEL.layout_material_expressions(mat)
    MEL.recompile_material(mat)
    EAL.save_loaded_asset(mat)
    log("saved " + mat.get_path_name())


# Shared preamble: the ray against the deck sphere, in camera-relative engine units (LWC-safe:
# both vectors are differences taken in the graph before they reach the custom node).
# Custom-node code runs inside a function, where HLSL allows no function definitions: helpers live
# as methods of a local struct (the usual UE custom-node idiom).
COMMON = r"""
struct AVGasFns
{
    float Hash(float3 P)
    {
        P = frac(P * 0.3183099 + 0.1);
        P *= 17.0;
        return frac(P.x * P.y * P.z * (P.x + P.y + P.z));
    }
    float Noise(float3 X)
    {
        float3 I = floor(X);
        float3 F = frac(X);
        F = F * F * F * (F * (F * 6.0 - 15.0) + 10.0);
        return lerp(lerp(lerp(Hash(I + float3(0, 0, 0)), Hash(I + float3(1, 0, 0)), F.x),
                         lerp(Hash(I + float3(0, 1, 0)), Hash(I + float3(1, 1, 0)), F.x), F.y),
                    lerp(lerp(Hash(I + float3(0, 0, 1)), Hash(I + float3(1, 0, 1)), F.x),
                         lerp(Hash(I + float3(0, 1, 1)), Hash(I + float3(1, 1, 1)), F.x), F.y), F.z);
    }
    float PhaseHG(float CosT, float G)
    {
        float D = 1.0 + G * G - 2.0 * G * CosT;
        return (1.0 - G * G) / (4.0 * 3.14159265 * D * sqrt(D));
    }
};
AVGasFns Fn;
float3 V = normalize(PixRel);
float Tc = dot(CentreRel, V);
float3 Closest = V * Tc - CentreRel;           // centre -> closest point of the ray
float B = length(Closest);
float CosS = dot(SunDir.xyz, V);               // cos(scattering angle) = -dot(toSun, toViewer)
"""

DISC_CODE = COMMON + r"""
Mask = 0.0;
Fade = 1.0;
Pdo = 0.0;
if (Tc <= 0.0 || B >= DeckRadius)
{
    return float3(0, 0, 0);
}
float Th = sqrt(DeckRadius * DeckRadius - B * B);
// Hand-off: the impostor gives way to the volumetric deck from the nearest cloud tops outward
// (true distance; NearFade.x = edge, .y = band, both in true engine units), so the deck shows where
// it is drawn and the impostor keeps the far deck that the clouds no longer reach.
Fade = saturate(((Tc - Th) * TrueScale - NearFade.x) / max(NearFade.y, 1.0));
// True depth: the impostor is a scaled-down model parked nearer than the body, so its depth would
// sit in front of the volumetric cloud deck and hide it. Push the written depth out to the true
// distance of the analytic deck (TrueDepth 0..1 blends in from the proxy's own depth): the clouds
// then composite over the impostor wherever they are drawn, the impostor fills in wherever they are
// not, and the sky's aerial perspective hazes both by the same true distance.
// View depth scales with distance along the ray, so true depth = PixDepth * (t_true / s).
float S = max(length(PixRel), 1e-3);
float TTrue = (Tc - Th) * lerp(1.0, TrueScale, saturate(TrueDepth));
Pdo = max(0.0, TTrue / S - 1.0) * PixDepth;
float3 N = (V * (Tc - Th) - CentreRel) / DeckRadius;    // unit normal at the deck
float3 Nl = float3(dot(N, AxisX.xyz), dot(N, AxisY.xyz), dot(N, AxisZ.xyz));
float Lat = asin(clamp(Nl.z, -1.0, 1.0));
float Lon = atan2(Nl.y, Nl.x);
float2 UV = float2((Lon + 3.14159265) / 6.2831853, (1.5707963 - Lat) / 3.14159265);
// Mip from the angular footprint of a pixel (the longitude seam would break hardware derivatives).
float Foot = max(length(ddx(Nl)), length(ddy(Nl)));
float Lod = log2(max(Foot * MapWidth / 6.2831853, 1e-4));
float4 M = Map.SampleLevel(MapSampler, UV, max(Lod, 0.0));
float3 A = lerp(Color.rgb, M.rgb, MapReady);
// Magnified (closer than one texel per pixel): fine streaks along the flow, drifting slowly, so the
// deck never turns to mush before the volumetric clouds take over.
float Mag = saturate(-Lod * 0.5);
if (Mag > 0.0)
{
    float Cl = cos(Lat);
    float3 Q = float3(cos(Lon) * Cl * 900.0, sin(Lon) * Cl * 900.0, Lat * 5400.0);
    Q.x += Time * 0.002;
    float Fine = Fn.Noise(Q) * 0.5 + Fn.Noise(Q * 2.03 + 7.1) * 0.3 + Fn.Noise(Q * 4.1 + 3.3) * 0.2;
    A *= 1.0 + (Fine - 0.5) * 0.16 * Mag;
}
Mask = 1.0;
float Mu0 = dot(N, SunDir.xyz);
float Mu = dot(N, -V);
if (Mu0 <= 0.0 || Mu <= 0.0)
{
    return float3(0, 0, 0);                    // night side: the haze glow ends at the terminator
}
float M0 = max(Mu0, 1e-3);
float Mv = max(Mu, 1e-3);
float K = Optics.y;
float Deck = pow(M0, K) * pow(Mv, K - 1.0) / 3.14159265;
float Geo = M0 / (M0 + Mv) * Fn.PhaseHG(CosS, Optics.x);
float3 T = exp(-Tau.rgb * (1.0 / Mv + 1.0 / M0));
float3 L = A * Deck * T + Omega.rgb * Geo * (1.0 - T);
return L * Sun.rgb;
"""

RIM_CODE = COMMON + r"""
float Bn = B / max(DeckRadius, 1.0);
if (Tc <= 0.0 || Bn < 1.0 || Bn > 1.0 + Optics.w)
{
    return float3(0, 0, 0);
}
float H = max(Optics.z, 1e-6);
float3 Nt = Closest / max(B, 1e-3);             // normal under the tangent point
float Dip = sqrt(2.0 * H * 4.0);
float Lit = smoothstep(-Dip, Dip, dot(Nt, SunDir.xyz));
float P = Fn.PhaseHG(CosS, Optics.x);
float3 TauT = Tau.rgb * exp(-(Bn - 1.0) / H) * sqrt(6.2831853 / H);
float3 L = Omega.rgb * P * (1.0 - exp(-TauT)) * Lit;
return L * Sun.rgb * RimGain * Opacity;
"""

PARAMS = [
    ("DeckRadius", "s", 5000000.0),
    ("AxisX", "v", (1.0, 0.0, 0.0, 0.0)),
    ("AxisY", "v", (0.0, 1.0, 0.0, 0.0)),
    ("AxisZ", "v", (0.0, 0.0, 1.0, 0.0)),
    ("SunDir", "v", (0.0, -1.0, 0.0, 0.0)),
    ("Sun", "v", (10.0, 10.0, 10.0, 1.0)),
    ("Tau", "v", (0.022, 0.032, 0.05, 0.0)),
    ("Omega", "v", (0.97, 0.955, 0.93, 0.0)),
    ("Optics", "v", (0.55, 0.86, 0.0112, 0.08)),
    ("Opacity", "s", 1.0),
    ("RimGain", "s", 1.0),
    ("Color", "v", (0.7, 0.62, 0.5, 1.0)),
    ("MapReady", "s", 0.0),
    ("MapWidth", "s", 1024.0),
    ("TrueScale", "s", 1.0),
    ("NearFade", "v", (-1.0e9, 1.0, 0.0, 0.0)),
    ("TrueDepth", "s", 0.0),
]


def rays(mat):
    """Camera-relative pixel and object-centre vectors (LWC-correct subtractions in the graph)."""
    wp = node(mat, unreal.MaterialExpressionWorldPosition, -1800, -400)
    cam = node(mat, unreal.MaterialExpressionCameraPositionWS, -1800, -300)
    obj = node(mat, unreal.MaterialExpressionObjectPositionWS, -1800, -200)
    pix = node(mat, unreal.MaterialExpressionSubtract, -1600, -400)
    link(wp, "", pix, "A")
    link(cam, "", pix, "B")
    cen = node(mat, unreal.MaterialExpressionSubtract, -1600, -250)
    link(obj, "", cen, "A")
    link(cam, "", cen, "B")
    return pix, cen


def params(mat, with_map):
    out = {}
    y = 0
    for name, kind, default in PARAMS:
        if kind == "s":
            out[name] = scalar(mat, name, default, -1800, y)
        else:
            # A vector parameter's default output is RGB (float3); the HLSL reads .w too (Optics.w),
            # so feed RGBA as Append(RGB, A).
            v = vector(mat, name, default, -1800, y)
            rgba = node(mat, unreal.MaterialExpressionAppendVector, -1650, y)
            link(v, "", rgba, "A")
            link(v, "A", rgba, "B")
            out[name] = rgba
        y += 80
    if with_map:
        white = unreal.load_asset("/Engine/EngineResources/WhiteSquareTexture")
        out["Map"] = node(mat, unreal.MaterialExpressionTextureObjectParameter, -1800, y, parameter_name="Map",
                          sampler_type=unreal.MaterialSamplerType.SAMPLERTYPE_COLOR)
        if white:
            try_set(out["Map"], "texture", white)
        out["Time"] = node(mat, unreal.MaterialExpressionTime, -1800, y + 120)
    return out


def build_disc():
    mat = fresh_material("M_AVGasGiant")
    mat.set_editor_property("blend_mode", unreal.BlendMode.BLEND_MASKED)
    mat.set_editor_property("shading_model", unreal.MaterialShadingModel.MSM_UNLIT)
    try_set(mat, "two_sided", True)  # the camera can be inside the proxy near the hand-off
    pix, cen = rays(mat)
    ps = params(mat, True)
    names = ["PixRel", "CentreRel"] + [n for n, _, _ in PARAMS] + ["Map", "Time", "PixDepth"]
    ps["PixDepth"] = node(mat, unreal.MaterialExpressionPixelDepth, -1800, -100)
    c = custom(mat, -900, 0, "AV gas giant disc (analytic sphere, Pure/AVGasGiantLook.h optics)", DISC_CODE, names, F3,
               [("Mask", F1), ("Fade", F1), ("Pdo", F1)])
    link(pix, "", c, "PixRel")
    link(cen, "", c, "CentreRel")
    for n in names[2:]:
        link(ps[n], "", c, n)
    # UE 5.8 Python's MaterialProperty has no MP_PIXEL_DEPTH_OFFSET, so when it is missing route
    # emissive, opacity mask and PDO through Make Material Attributes.
    attrs = None
    if hasattr(unreal.MaterialProperty, "MP_PIXEL_DEPTH_OFFSET"):
        to_prop(c, "", unreal.MaterialProperty.MP_EMISSIVE_COLOR)
        to_prop(c, "Pdo", unreal.MaterialProperty.MP_PIXEL_DEPTH_OFFSET)
    else:
        mat.set_editor_property("use_material_attributes", True)
        attrs = node(mat, unreal.MaterialExpressionMakeMaterialAttributes, -100, 0)
        link_any(c, "", attrs, ("EmissiveColor", "Emissive Color"))
        link_any(c, "Pdo", attrs, ("PixelDepthOffset", "Pixel Depth Offset"))
        to_prop(attrs, "", unreal.MaterialProperty.MP_MATERIAL_ATTRIBUTES)
    # Hand-off: temporal dither by Fade (near-to-far sweep driven by altitude), times the analytic silhouette.
    # In UE5 DitherTemporalAA is an engine material function, not an expression class.
    dither_fn = unreal.load_asset("/Engine/Functions/Engine_MaterialFunctions02/Utility/DitherTemporalAA")
    dither = node(mat, unreal.MaterialExpressionMaterialFunctionCall, -500, 300)
    dither.set_material_function(dither_fn)
    link(c, "Fade", dither, "Alpha Threshold")
    mask = node(mat, unreal.MaterialExpressionMultiply, -300, 300)
    link(c, "Mask", mask, "A")
    link(dither, "", mask, "B")
    if attrs is None:
        to_prop(mask, "", unreal.MaterialProperty.MP_OPACITY_MASK)
    else:
        link_any(mask, "", attrs, ("OpacityMask", "Opacity Mask"))
    finish(mat)


def build_rim():
    mat = fresh_material("M_AVGasGiantRim")
    mat.set_editor_property("blend_mode", unreal.BlendMode.BLEND_ADDITIVE)
    mat.set_editor_property("shading_model", unreal.MaterialShadingModel.MSM_UNLIT)
    try_set(mat, "two_sided", True)
    try_set(mat, "translucency_lighting_mode", unreal.TranslucencyLightingMode.TLM_SURFACE)
    for prop in ("use_translucency_vertex_fog", "apply_fogging"):
        if hasattr(mat, prop):
            try_set(mat, prop, False)
    pix, cen = rays(mat)
    ps = params(mat, False)
    names = ["PixRel", "CentreRel"] + [n for n, _, _ in PARAMS]
    c = custom(mat, -900, 0, "AV gas giant rim (grazing haze, Pure/AVGasGiantLook.h optics)", RIM_CODE, names, F3)
    link(pix, "", c, "PixRel")
    link(cen, "", c, "CentreRel")
    for n in names[2:]:
        link(ps[n], "", c, n)
    to_prop(c, "", unreal.MaterialProperty.MP_EMISSIVE_COLOR)
    finish(mat)


def main():
    build_disc()
    build_rim()
    log("orbital materials done: they load when the body impostors are first created (play, then AV.Saucer.Jump CloudGiant).")


main()
