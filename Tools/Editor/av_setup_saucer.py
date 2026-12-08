# Copyright AetherVoxel. All rights reserved.
"""
av_setup_saucer.py - builds the PBR materials AAVSaucer looks for.

Run inside the Unreal Editor (Python Editor Script Plugin enabled):
    py "D:/AetherVoxel/Tools/Editor/av_setup_saucer.py"

Creates or rebuilds, under /Game/AVFlight/Saucer:
  M_AVSaucerHull    hard-surface hull: brushed titanium upper hull, polished rim band, ceramic
                    heat tiles below, panel seams, rivets, edge wear, cavity AO, plus the state
                    layers the saucer drives every frame
  M_AVSaucerGlass   the dome: thin tinted glass with fresnel, frost and rain/condensation
  M_AVSaucerGlow    the drive ring: dark emitter groove that lights up with field output

Contract with AAVSaucer (C++ sets these on dynamic instances; names must match):
  Scalars  SkinHeat 0..1.5   300 K -> skin limit: heat-bluing, then incandescence above ~0.8
           Frost 0..1        cold soak            Soot 0..1     accumulated entry heating
           Wetness 0..1      inside cloud decks   Damage 0..1   1 - hull integrity
           Shield 0/1        shield field on      Glow 0..1     drive output
           SectionId         0 upper, 1 rim, 2 lower, 3 drive, 4 belly, 5 dome, 6 floor, 7 parts
  Vector   Color             base tint per section
Mesh data (AV::Saucer::HullMesh): UV0 = (angle / 2pi, arc length along the profile in metres),
UV1 = (radius, height) in metres, vertex colour R = edge-wear mask, G = cavity, B = id / 8.
Everything is procedural (no textures), so panels and rivets stay crisp at any distance and there
is no tiling: the layout follows the hull's own coordinates.
"""

import unreal

MAT_DIR = "/Game/AVFlight/Saucer"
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


# Shared HLSL: hashing, value noise, heat-bluing and blackbody colours.
# Custom-node code runs inside a function, where HLSL allows no function definitions: the helpers
# live as methods of a local struct (the usual UE custom-node idiom).
COMMON = r"""
struct AVSaucerFns {
    float hash(float2 p) { return frac(sin(dot(p, float2(127.1, 311.7))) * 43758.5453); }
    float noise(float2 p) {
        float2 i = floor(p), f = frac(p); float2 u = f * f * (3.0 - 2.0 * f);
        return lerp(lerp(hash(i), hash(i + float2(1, 0)), u.x), lerp(hash(i + float2(0, 1)), hash(i + float2(1, 1)), u.x), u.y);
    }
    float fbm(float2 p) { return 0.5 * noise(p) + 0.25 * noise(p * 2.03) + 0.125 * noise(p * 4.11) + 0.0625 * noise(p * 8.07); }
};
AVSaucerFns AVS;
"""

# Hull: returns base colour; extra outputs carry the rest of the PBR set.
HULL_CODE = COMMON + r"""
float sec = round(SectionId);
float th = UV0.x;                  // 0..1 around the spin axis
float s = UV0.y;                   // metres along the profile
float r = max(UV1.x, 0.25);        // metres from the axis
float circ = 6.2831853 * r;

// Panel layout per section: titanium plates above, small ceramic tiles below.
bool tiles = (sec > 1.5 && sec < 2.5) || (sec > 3.5 && sec < 4.5);
float nAround = sec < 0.5 ? 64.0 : (tiles ? 160.0 : 32.0);
float along = tiles ? 0.42 : 0.95;
float2 g = float2(th * nAround, s / along);
float2 f = frac(g);
float2 cellId = floor(g);
float2 toSeam = min(f, 1.0 - f) * float2(circ / nAround, along);   // metres to the nearest seam
float seamW = tiles ? 0.004 : 0.0025;
float seamX = 1.0 - smoothstep(seamW * 0.5, seamW, toSeam.x);
float seamY = 1.0 - smoothstep(seamW * 0.5, seamW, toSeam.y);
float seam = max(seamX, seamY);
if (sec > 0.5 && sec < 1.5) { seam = 0; }                          // rim band: one polished ring
if (sec > 5.5) { seam *= 0.5; }

// Rivets along the plate seams (titanium only): 9 mm heads every 11 cm, 2.4 cm off the seam.
float rivet = 0;
float2 rivetN = 0;
if (!tiles && sec < 0.5) {
    float sp = 0.11;
    float alongS = (frac(s / sp) - 0.5) * sp;
    float dx = toSeam.x - 0.024;
    float2 d = float2(dx, alongS);
    float rr = length(d);
    rivet = 1.0 - smoothstep(0.0035, 0.0047, rr);
    rivetN = rivet * d / max(rr, 1e-4) * 0.8;
}

// Per-panel variation (anodising batches, replaced panels) and fine brushing along the angle.
float pv = AVS.hash(cellId + sec * 17.0);
float brush = AVS.noise(float2(th * circ * 40.0, s * 1.5)) * 0.5 + AVS.noise(float2(th * circ * 160.0, s * 6.0)) * 0.5;
float macro = AVS.fbm(float2(th * circ * 0.15, s * 0.15) + sec);

float3 base = Color * (0.92 + 0.16 * pv) * (0.95 + 0.1 * macro);
float metal = 1.0;
float rough = 0.30 + 0.08 * pv + 0.06 * (brush - 0.5);
if (tiles) { metal = 0.0; rough = 0.72 + 0.12 * pv; base = Color * (0.8 + 0.4 * pv); }
if (sec > 0.5 && sec < 1.5) { rough = 0.14 + 0.04 * brush; }
if (sec > 5.5 && sec < 6.5) { metal = 0.6; rough = 0.62 + 0.1 * AVS.noise(float2(th * circ * 30.0, s * 30.0)); }
if (sec > 6.5) { metal = 0.55; rough = 0.45; }

// Seams are dark recessed gaps; rivet heads are slightly rougher.
base *= 1.0 - 0.75 * seam;
rough = lerp(rough, 0.85, seam);
rough = lerp(rough, rough + 0.1, rivet);

// Edge wear: the mesh marks lips and fillets (VC.r); wear shows bare bright metal in a noisy band.
float wearN = AVS.fbm(float2(th * circ * 3.0, s * 3.0));
float wear = saturate(VC.r * (wearN * 1.6 - 0.25));
base = lerp(base, float3(0.78, 0.78, 0.76), wear);
metal = lerp(metal, 1.0, wear);
rough = lerp(rough, 0.22, wear);

// Heat: bluing tints on metal (straw -> bronze -> purple -> blue) as the skin heats, then a
// dull red to orange glow past ~0.8 of the limit. Ceramic tiles only darken and glow.
float h = saturate(SkinHeat);
float3 blue = lerp(float3(1.0, 0.86, 0.55), float3(0.72, 0.45, 0.25), saturate(h * 3.0));
blue = lerp(blue, float3(0.45, 0.25, 0.55), saturate(h * 3.0 - 1.0));
blue = lerp(blue, float3(0.25, 0.38, 0.75), saturate(h * 3.0 - 2.0));
float bluing = saturate(h * 1.6) * (0.6 + 0.4 * macro) * metal;
base = lerp(base, base * blue * 1.3, bluing);
float glow = saturate((SkinHeat - 0.8) / 0.7);
float3 blackbody = lerp(float3(0.6, 0.05, 0.0), float3(1.0, 0.45, 0.08), glow);
float3 emissive = blackbody * glow * glow * (tiles ? 30.0 : 12.0) * (0.7 + 0.3 * macro);

// Soot from entry: mostly the heat-shield side and the leading surfaces, streaked along the profile.
float sootMask = Soot * (tiles ? 1.0 : 0.35) * saturate(AVS.fbm(float2(th * circ * 0.6, s * 4.0)) * 1.8 - 0.3);
base = lerp(base, float3(0.025, 0.022, 0.02), sootMask);
rough = lerp(rough, 0.9, sootMask);
metal = lerp(metal, 0.0, sootMask);

// Damage: scorched, dull patches and crack lines grow as integrity falls.
float dmgN = AVS.fbm(float2(th * circ * 1.2, s * 1.2) + 7.0);
float dmg = saturate((dmgN - (1.0 - Damage)) * 6.0);
base = lerp(base, base * 0.25, dmg);
rough = lerp(rough, 0.95, dmg);

// Frost: crystalline rime, thickest in cavities and on up-facing curves.
float frostN = AVS.fbm(float2(th * circ * 8.0, s * 8.0) + 3.0);
float frost = saturate(Frost * (frostN * 1.5 + 0.2 * (1.0 - VC.g)) - 0.1);
base = lerp(base, float3(0.82, 0.88, 0.95), frost);
rough = lerp(rough, 0.55, frost);
metal = lerp(metal, 0.0, frost);

// Wet: darker diffuse, glossy film.
float wet = saturate(Wetness) * (1.0 - frost);
base *= lerp(1.0, tiles ? 0.6 : 0.9, wet);
rough = lerp(rough, 0.08, wet * 0.85);

// Tangent-space normal: seam grooves, rivet domes, brushing, rime.
float3 n = float3(0, 0, 1);
n.x += (f.x < 0.5 ? -1.0 : 1.0) * seamX * 0.7;
n.y += (f.y < 0.5 ? -1.0 : 1.0) * seamY * 0.7;
n.xy += rivetN;
n.x += (brush - 0.5) * 0.04 * metal;
n.xy += (frostN - 0.5) * 0.25 * frost;
NormalTS = normalize(n);
Metallic = saturate(metal);
Roughness = saturate(rough);
Emissive = emissive;
AO = saturate(VC.g * (1.0 - 0.5 * seam));
return saturate(base);
"""

GLASS_CODE = COMMON + r"""
float th = UV0.x, s = UV0.y;
float circ = 6.2831853 * max(UV1.x, 0.25);
// Condensation / rain: droplets that streak down the dome while wet.
float drops = saturate(AVS.noise(float2(th * circ * 25.0, s * 6.0 + TimeS * 0.4 * Wetness)) * 2.2 - 1.4) * Wetness;
float frostN = AVS.fbm(float2(th * circ * 6.0, s * 6.0));
float frost = saturate(Frost * (frostN * 1.6 + 0.1) - 0.15);
float h = saturate((SkinHeat - 0.5) * 2.0);
Opacity = saturate(0.10 + 0.45 * Fres + 0.6 * frost + 0.25 * drops);
Roughness = saturate(0.04 + 0.5 * frost + 0.1 * drops);
Emissive = float3(1.0, 0.35, 0.05) * h * h * 2.0 + float3(0.25, 0.8, 1.0) * Shield * Fres * 1.5;
return lerp(float3(0.03, 0.06, 0.07), float3(0.85, 0.9, 0.95), frost);
"""

GLOW_CODE = COMMON + r"""
float th = UV0.x;
float g = saturate(Glow);
// Field emitters: 48 cells around the groove, a slow travelling ripple that speeds up with output.
float cell = frac(th * 48.0);
float edge = smoothstep(0.0, 0.08, cell) * smoothstep(1.0, 0.92, cell);
float ripple = 0.65 + 0.35 * sin(6.2831853 * (th * 6.0 - TimeS * (0.2 + 1.8 * g)));
Metallic = 0.8;
Roughness = 0.35;
Emissive = float3(0.25, 0.85, 1.0) * (g * g * 60.0 * edge * ripple + 0.15 * edge);
return float3(0.02, 0.025, 0.03);
"""


def build_hull():
    mat = fresh_material("M_AVSaucerHull")
    try_set(mat, "two_sided", False)
    uv0 = node(mat, unreal.MaterialExpressionTextureCoordinate, -1500, -300, coordinate_index=0)
    uv1 = node(mat, unreal.MaterialExpressionTextureCoordinate, -1500, -200, coordinate_index=1)
    vc = node(mat, unreal.MaterialExpressionVertexColor, -1500, -100)
    params = {
        "Color": vector(mat, "Color", (0.62, 0.64, 0.66), -1500, 0),
        "SkinHeat": scalar(mat, "SkinHeat", 0.0, -1500, 100),
        "Frost": scalar(mat, "Frost", 0.0, -1500, 180),
        "Soot": scalar(mat, "Soot", 0.0, -1500, 260),
        "Wetness": scalar(mat, "Wetness", 0.0, -1500, 340),
        "Damage": scalar(mat, "Damage", 0.0, -1500, 420),
        "SectionId": scalar(mat, "SectionId", 0.0, -1500, 500),
    }
    c = custom(mat, -900, 0, "AV saucer hull", HULL_CODE,
               ["UV0", "UV1", "VC", "Color", "SkinHeat", "Frost", "Soot", "Wetness", "Damage", "SectionId"], F3,
               [("Metallic", F1), ("Roughness", F1), ("NormalTS", F3), ("Emissive", F3), ("AO", F1)])
    link(uv0, "", c, "UV0")
    link(uv1, "", c, "UV1")
    link(vc, "", c, "VC")
    for k, p in params.items():
        link(p, "", c, k)
    # Shield: a faint cyan fresnel sheath over the whole hull.
    shield = scalar(mat, "Shield", 0.0, -1500, 600)
    fres = node(mat, unreal.MaterialExpressionFresnel, -900, 400)
    tint = node(mat, unreal.MaterialExpressionConstant3Vector, -900, 500, constant=unreal.LinearColor(0.2, 0.75, 1.0, 1.0))
    m1 = node(mat, unreal.MaterialExpressionMultiply, -650, 450)
    link(fres, "", m1, "A")
    link(tint, "", m1, "B")
    m2 = node(mat, unreal.MaterialExpressionMultiply, -500, 450)
    link(m1, "", m2, "A")
    link(shield, "", m2, "B")
    add = node(mat, unreal.MaterialExpressionAdd, -300, 300)
    link(c, "Emissive", add, "A")
    link(m2, "", add, "B")
    to_prop(c, "", unreal.MaterialProperty.MP_BASE_COLOR)
    to_prop(c, "Metallic", unreal.MaterialProperty.MP_METALLIC)
    to_prop(c, "Roughness", unreal.MaterialProperty.MP_ROUGHNESS)
    to_prop(c, "NormalTS", unreal.MaterialProperty.MP_NORMAL)
    to_prop(c, "AO", unreal.MaterialProperty.MP_AMBIENT_OCCLUSION)
    to_prop(add, "", unreal.MaterialProperty.MP_EMISSIVE_COLOR)
    finish(mat)


def build_glass():
    mat = fresh_material("M_AVSaucerGlass")
    mat.set_editor_property("blend_mode", unreal.BlendMode.BLEND_TRANSLUCENT)
    try_set(mat, "two_sided", False)  # single-sided on purpose: invisible from the pilot's seat
    if not try_set(mat, "translucency_lighting_mode", unreal.TranslucencyLightingMode.TLM_SURFACE_PER_PIXEL_LIGHTING):
        try_set(mat, "translucency_lighting_mode", unreal.TranslucencyLightingMode.TLM_SURFACE)
    uv0 = node(mat, unreal.MaterialExpressionTextureCoordinate, -1400, -200, coordinate_index=0)
    uv1 = node(mat, unreal.MaterialExpressionTextureCoordinate, -1400, -100, coordinate_index=1)
    t = node(mat, unreal.MaterialExpressionTime, -1400, 0)
    fres = node(mat, unreal.MaterialExpressionFresnel, -1400, 80)
    ps = {n: scalar(mat, n, 0.0, -1400, 200 + 80 * i) for i, n in enumerate(["Frost", "Wetness", "SkinHeat", "Shield"])}
    c = custom(mat, -800, 0, "AV saucer glass", GLASS_CODE, ["UV0", "UV1", "TimeS", "Fres", "Frost", "Wetness", "SkinHeat", "Shield"], F3,
               [("Opacity", F1), ("Roughness", F1), ("Emissive", F3)])
    link(uv0, "", c, "UV0")
    link(uv1, "", c, "UV1")
    link(t, "", c, "TimeS")
    link(fres, "", c, "Fres")
    for k, p in ps.items():
        link(p, "", c, k)
    spec = node(mat, unreal.MaterialExpressionConstant, -400, 200, r=0.9)
    to_prop(c, "", unreal.MaterialProperty.MP_BASE_COLOR)
    to_prop(c, "Opacity", unreal.MaterialProperty.MP_OPACITY)
    to_prop(c, "Roughness", unreal.MaterialProperty.MP_ROUGHNESS)
    to_prop(c, "Emissive", unreal.MaterialProperty.MP_EMISSIVE_COLOR)
    to_prop(spec, "", unreal.MaterialProperty.MP_SPECULAR)
    finish(mat)


def build_glow():
    mat = fresh_material("M_AVSaucerGlow")
    try_set(mat, "two_sided", False)
    uv0 = node(mat, unreal.MaterialExpressionTextureCoordinate, -1200, -100, coordinate_index=0)
    t = node(mat, unreal.MaterialExpressionTime, -1200, 0)
    g = scalar(mat, "Glow", 0.0, -1200, 100)
    c = custom(mat, -700, 0, "AV saucer drive ring", GLOW_CODE, ["UV0", "TimeS", "Glow"], F3,
               [("Metallic", F1), ("Roughness", F1), ("Emissive", F3)])
    link(uv0, "", c, "UV0")
    link(t, "", c, "TimeS")
    link(g, "", c, "Glow")
    to_prop(c, "", unreal.MaterialProperty.MP_BASE_COLOR)
    to_prop(c, "Metallic", unreal.MaterialProperty.MP_METALLIC)
    to_prop(c, "Roughness", unreal.MaterialProperty.MP_ROUGHNESS)
    to_prop(c, "Emissive", unreal.MaterialProperty.MP_EMISSIVE_COLOR)
    finish(mat)


def main():
    build_hull()
    build_glass()
    build_glow()
    log("saucer materials done: spawn one with AV.Saucer.Spawn (they load on BeginPlay).")


main()
