# Copyright AetherVoxel. All rights reserved.
"""
av_setup_rocket.py - builds the PBR materials AAVRocket (the Kestrel) looks for.

Run inside the Unreal Editor (Python Editor Script Plugin enabled):
    py "D:/AetherVoxel/Tools/Editor/av_setup_rocket.py"

Creates or rebuilds, under /Game/AVFlight/Rocket:
  M_AVRocketHull    stainless steel stack with tank-ring welds and brushed panels, hexagonal
                    black heat tiles where the mesh says (vertex alpha: shuttle belly half, nose
                    cap, flap windward faces), fins and legs, the cabin lining; plus the state
                    layers the rocket drives every frame (tile glow, heat-bluing, exhaust soot,
                    cryogenic frost, damage)
  M_AVRocketNozzle  engine bells: copper-alloy regeneratively cooled throat section, dark
                    niobium radiative extension that glows cherry to orange-white while firing
  M_AVRocketGlass   cabin windows: thick tinted glass, fresnel, frost at the edges when cold
  M_AVRocketPlume   exhaust: additive, unlit; a tight bright core with shock diamonds at sea
                    level that opens into a wide, faint bell in vacuum

Contract with AAVRocket (C++ sets these on dynamic instances; names must match):
  Hull     Color (vector), SectionId (0 shuttle, 1 booster, 3 flap, 5 fin, 6 leg, 8 cabin),
           HeatTiles 0..1.5 (tiles: 300 K -> 1650 K), HeatSteel 0..1.5 (dorsal steel: 300 K -> 900 K),
           HeatBase 0..1.5 (engine base), Soot 0..1, Frost 0..1, Damage 0..1
  Nozzle   Color, NozzleHeat 0..1 (300 K -> 1700 K), Soot
  Plume    Glow 0..1 (throttle x flicker), Throttle 0..1, Vacuum 0..1 (1 - p/p0)
Mesh data (AV::Rocket::Mesh): UV0 = (angle / 2pi, arc length along the profile in metres),
UV1 = (vehicle x, radius) in metres (plume: UV1.x = 0..1 downstream), vertex colour R = edge wear,
G = cavity, B = id / 8, A = heat-tile mask (nozzle: radiative extension). No textures: every
pattern is in the vehicle's own coordinates, so nothing tiles and nothing blurs up close.
"""

import unreal

MAT_DIR = "/Game/AVFlight/Rocket"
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
    if mat.get_editor_property("blend_mode") in (unreal.BlendMode.BLEND_OPAQUE, unreal.BlendMode.BLEND_MASKED):
        MEL.set_material_usage(mat, unreal.MaterialUsage.MATUSAGE_NANITE)  # baked parts (av_setup_nanite_vehicles.py)
    MEL.recompile_material(mat)
    EAL.save_loaded_asset(mat)
    log("saved " + mat.get_path_name())


# The VertexColor node's default output is RGB only (float3), so alpha comes in as its own input VA.
# Shared HLSL helpers as methods of a local struct (custom-node code allows no free functions).
COMMON = r"""
struct AVRocketFns {
    float hash(float2 p) { return frac(sin(dot(p, float2(127.1, 311.7))) * 43758.5453); }
    float noise(float2 p) {
        float2 i = floor(p), f = frac(p); float2 u = f * f * (3.0 - 2.0 * f);
        return lerp(lerp(hash(i), hash(i + float2(1, 0)), u.x), lerp(hash(i + float2(0, 1)), hash(i + float2(1, 1)), u.x), u.y);
    }
    float fbm(float2 p) { return 0.5 * noise(p) + 0.25 * noise(p * 2.03) + 0.125 * noise(p * 4.11) + 0.0625 * noise(p * 8.07); }
    // Hexagonal cells: xy = offset from the cell centre (metres), z = distance to the edge, w = cell id hash.
    float4 hex(float2 p, float size) {
        float2 q = p / size;
        float2 r = float2(1.0, 1.7320508);
        float2 h = r * 0.5;
        float2 a = fmod(abs(q), r) - h;
        float2 b = fmod(abs(q - h), r) - h;
        float2 gv = dot(a, a) < dot(b, b) ? a : b;
        float2 id = q - gv;
        float2 ag = abs(gv);
        float edge = 0.5 - max(dot(ag, normalize(float2(1.0, 1.7320508))), ag.x);
        return float4(gv * size, edge * size, hash(floor(id * 4.0)));
    }
    float3 blackbody(float t) {   // t 0..1: dull red -> orange -> yellow-white
        return lerp(lerp(float3(0.55, 0.03, 0.0), float3(1.0, 0.38, 0.05), saturate(t * 2.0)), float3(1.0, 0.85, 0.6), saturate(t * 2.0 - 1.0));
    }
};
AVRocketFns AVR;
"""

HULL_CODE = COMMON + r"""
float sec = round(SectionId);
float th = UV0.x;                    // 0..1 around the axis
float s = UV0.y;                     // metres along the profile
float x = UV1.x;                     // vehicle x (metres up the stack)
float rad = max(UV1.y, 0.2);
float circ = 6.2831853 * rad;
float2 p = float2(th * circ, x);     // unrolled skin, metres
bool cabin = sec > 7.5;
bool plate = (sec > 2.5 && sec < 3.5) || (sec > 4.5 && sec < 5.5); // flaps and fins: flat, not wrapped
bool leg = sec > 5.5 && sec < 6.5;
// UV0 runs around a plate's middle, so a pattern in it pinched to a point there. Plates are drawn
// in plain metres instead: across the span (UV1.y) and along the chord (x). A leg is a thin tube
// far from the axis: its own radius, not its distance from the axis, sets the scale around it.
if (plate) { circ = 1.0; p = float2(UV1.y, x); }
if (leg) { circ = 0.6; p = float2(th * circ, x); }
float tileMask = saturate(VA);

// Stainless: 1.8 m tank rings with weld beads, vertical seams every 1/12 turn, brushing along x.
float ring = frac(x / 1.8);
float toRing = min(ring, 1.0 - ring) * 1.8;
float weld = 1.0 - smoothstep(0.004, 0.012, toRing);
float seamA = frac(th * 12.0);
float toSeamA = min(seamA, 1.0 - seamA) * circ / 12.0;
float seam = (1.0 - smoothstep(0.0015, 0.004, toSeamA)) * 0.6;
// Below a pixel's width a seam fades to its average instead of shimmering. The derivative of the
// profile length and of the skin position skip th's wrap (its jump is a whole turn).
float px = max(max(length(float3(ddx(s), ddx(x), 0.0)), length(float3(ddy(s), ddy(x), 0.0))), 1e-5);
float2 dth = float2(ddx(th), ddy(th));
dth -= round(dth);
px = max(px, length(dth) * circ);
if (plate) { px = max(max(length(ddx(p)), length(ddy(p))), 1e-5); }
seam *= saturate(0.006 / px) * (plate || leg ? 0.0 : 1.0);
weld *= saturate(0.018 / px);
float brush = AVR.noise(float2(p.x * 2.0, p.y * 140.0)) * 0.5 + AVR.noise(float2(p.x * 8.0, p.y * 600.0)) * 0.5;
float macro = AVR.fbm(p * 0.25 + sec * 3.1);
float panel = AVR.hash(floor(float2(plate || leg ? 0.0 : th * 12.0, x / 1.8)) + sec * 17.0);
float3 steel = Color * (0.94 + 0.08 * panel) * (0.96 + 0.08 * macro);
float metal = 1.0;
float rough = 0.24 + 0.06 * panel + 0.08 * (brush - 0.5) + 0.05 * weld;
float3 base = steel * (1.0 - 0.35 * weld);
float3 n = float3(0, 0, 1);
n.y += (ring < 0.5 ? -1.0 : 1.0) * weld * 0.5;   // weld bead bulge
n.x += (brush - 0.5) * 0.05;

// Hexagonal heat tiles (15 cm), black glassy coating with per-tile tone and 3 mm gaps.
float4 hx = AVR.hex(p + float2(0.0, sec * 0.37), 0.15);
float gap = 1.0 - smoothstep(0.0015, 0.0035, hx.z);
float3 tile = float3(0.035, 0.034, 0.036) * (0.8 + 0.5 * hx.w);
float tileRough = 0.55 + 0.2 * hx.w;
float3 tn = float3(hx.xy / 0.15 * 0.15 * (1.0 - smoothstep(0.0, 0.02, hx.z)), 1.0);
base = lerp(base, tile * (1.0 - 0.7 * gap), tileMask);
metal = lerp(metal, 0.0, tileMask);
rough = lerp(rough, lerp(tileRough, 0.9, gap), tileMask);
n = lerp(n, tn, tileMask);

// Cabin lining: matte composite panels with fastener rows.
if (cabin) {
    float2 cp = float2(th * 16.0, x / 0.6);
    float2 cf = frac(cp);
    float cgap = 1.0 - smoothstep(0.01, 0.025, min(min(cf.x, 1.0 - cf.x), min(cf.y, 1.0 - cf.y)));
    base = Color * (0.9 + 0.2 * AVR.hash(floor(cp))) * (1.0 - 0.6 * cgap);
    metal = 0.0; rough = 0.75; n = float3(0, 0, 1);
}

// Edge wear: bright bare steel along marked edges (VC.r).
float wear = saturate(VC.r * (AVR.fbm(p * 3.0) * 1.6 - 0.25)) * (1.0 - tileMask);
base = lerp(base, float3(0.85, 0.84, 0.82), wear);
rough = lerp(rough, 0.18, wear);

// Heat: tiles glow (blackbody) above ~0.55 of their limit; steel blues (straw, bronze, purple, blue)
// and then glows dull red past its limit; the engine base gets its own heat.
float ht = saturate(HeatTiles);
float hs = saturate(HeatSteel);
float hb = saturate(HeatBase) * saturate(1.0 - (x - (sec > 0.5 && sec < 1.5 ? -25.0 : 0.0)) / 3.0);
float3 tint = lerp(float3(1.0, 0.86, 0.55), float3(0.72, 0.45, 0.25), saturate(hs * 3.0));
tint = lerp(tint, float3(0.45, 0.25, 0.55), saturate(hs * 3.0 - 1.0));
tint = lerp(tint, float3(0.25, 0.38, 0.75), saturate(hs * 3.0 - 2.0));
float bluing = saturate(max(hs, hb) * 1.6) * (0.6 + 0.4 * macro) * metal * (1.0 - tileMask);
base = lerp(base, base * tint * 1.25, bluing);
float tglow = saturate((ht - 0.55) / 0.45) * tileMask * (cabin ? 0.0 : 1.0);
float sglow = saturate((max(HeatSteel, HeatBase) - 0.9) / 0.6) * (1.0 - tileMask) * (cabin ? 0.0 : 1.0);
float3 emissive = AVR.blackbody(tglow) * tglow * tglow * 40.0 * (0.8 + 0.4 * hx.w) + AVR.blackbody(sglow * 0.6) * sglow * sglow * 15.0;

// Exhaust soot: from each stage's base upward, streaked along the stack (shuttle base x 0, booster -25).
float baseX = (sec > 0.5 && sec < 1.5) || (sec > 4.5 && sec < 6.5) ? -26.5 : -1.0;
float sootH = saturate(1.0 - (x - baseX) / 9.0);
float soot = Soot * sootH * saturate(AVR.fbm(float2(p.x * 1.5, p.y * 0.4)) * 1.8 - 0.2) * (cabin ? 0.0 : 1.0);
// Entry soot on the windward tiles' edges and the flaps.
soot = max(soot, Soot * 0.25 * tileMask * saturate(AVR.fbm(p * 2.0) - 0.4));
base = lerp(base, float3(0.02, 0.018, 0.016), soot);
rough = lerp(rough, 0.92, soot);
metal = lerp(metal, 0.0, soot);

// Cryogenic frost: an even white coat over the propellant tanks that ends at the tank domes, with
// bare streaks where it ran or fell off. Blobs of it over the whole stack read as dirt (PR 46).
float2 tank = sec < 0.5 ? float2(0.8, 10.2) : float2(-24.0, -4.3);   // vehicle x of the cold walls
float frostN = AVR.fbm(p * 9.0 + 3.0);
float ragged = 0.35 * (AVR.fbm(float2(p.x * 1.7, sec * 5.0)) - 0.47);
float zone = (sec < 1.5 ? 1.0 : 0.0) * smoothstep(tank.x - 0.25, tank.x + 0.25, x + ragged) * (1.0 - smoothstep(tank.y - 0.12, tank.y + 0.12, x + ragged));
float ran = AVR.noise(float2(p.x * 5.0, p.y * 0.22 + 9.0)) * AVR.noise(float2(p.x * 17.0, p.y * 0.6));
float frost = saturate(Frost * 1.15 - 0.15) * zone * saturate(0.88 + 0.25 * (frostN - 0.47) - 0.9 * smoothstep(0.42, 0.75, ran) - 0.35 * weld) * (1.0 - 0.85 * tileMask);
base = lerp(base, float3(0.86, 0.9, 0.96), frost);
rough = lerp(rough, 0.6, frost);
metal = lerp(metal, 0.0, frost);
n.xy += (frostN - 0.5) * 0.3 * frost;

// Damage: scorched dull patches and missing tiles as integrity falls.
float dmg = saturate((AVR.fbm(p * 0.8 + 7.0) - (1.0 - Damage)) * 6.0);
base = lerp(base, base * 0.25, dmg);
rough = lerp(rough, 0.95, dmg);

NormalTS = normalize(n);
Metallic = saturate(metal);
Roughness = saturate(rough);
Emissive = emissive;
AO = saturate(VC.g * (1.0 - 0.4 * gap * tileMask));
return saturate(base);
"""

NOZZLE_CODE = COMMON + r"""
float th = UV0.x, s = UV0.y;
float ext = saturate(VA);          // 1 on the radiatively cooled extension
float rad = max(UV1.y, 0.05);
float2 p = float2(th * 6.2831853 * rad, s);
// Regenerative section: copper alloy with cooling-channel ribs; extension: dark niobium coating.
float ribs = 0.5 + 0.5 * cos(th * 6.2831853 * 180.0);
float3 copper = float3(0.75, 0.42, 0.28) * (0.85 + 0.15 * ribs);
float3 niobium = Color * (0.9 + 0.2 * AVR.fbm(p * 4.0));
float3 base = lerp(copper, niobium, ext);
float metal = lerp(1.0, 0.8, ext);
float rough = lerp(0.35, 0.55, ext);
float h = saturate(NozzleHeat);
// Heat-bluing on the copper, glow on the extension (strongest at the throat end, fading to the lip).
float3 tint = lerp(float3(1.0, 0.8, 0.6), float3(0.45, 0.3, 0.6), saturate(h * 2.0));
base = lerp(base, base * tint, saturate(h * 1.5) * (1.0 - ext));
float along = saturate(1.0 - s / 3.0);
float g = saturate(h * (0.6 + 0.4 * along)) * ext;
float3 emissive = AVR.blackbody(g) * g * g * 60.0;
float soot = Soot * 0.6 * saturate(AVR.fbm(p * 2.0) * 1.5 - 0.3) * (1.0 - VC.g * 0.5);
base = lerp(base, float3(0.02, 0.02, 0.02), soot);
rough = lerp(rough, 0.9, soot);
Metallic = metal;
Roughness = rough;
Emissive = emissive;
AO = saturate(VC.g);
return saturate(base);
"""

GLASS_CODE = COMMON + r"""
float frostN = AVR.fbm(UV0 * float2(40.0, 40.0));
float frost = saturate(Frost * (frostN * 1.6 + 0.1) - 0.2);
Opacity = saturate(0.18 + 0.5 * Fres + 0.6 * frost);
Roughness = saturate(0.03 + 0.5 * frost);
// Clean glass scatters nothing: any base colour is lit like paint, and in sunlight that was a pale film over the
// view, cut into blocks by the coarse shadow map a translucent surface gets (Kanpeki, 92-125 km up).
return float3(0.85, 0.9, 0.95) * frost;
"""

PLUME_CODE = r"""
float t = saturate(UV1.x);                 // 0 at the exit plane, 1 at the tail
float g = saturate(Glow);
float vac = saturate(Vacuum);
// Core: bright near the exit, fading downstream; vacuum spreads it thinner and bluer.
float core = pow(1.0 - t, lerp(1.6, 0.9, vac));
// Shock diamonds at sea level (over-expanded exhaust), gone in vacuum.
float diamonds = (1.0 - vac) * saturate(0.5 + 0.5 * cos(t * 42.0)) * (1.0 - t) * 0.8;
// Turbulent flicker travelling down the plume.
float n = frac(sin(dot(float2(UV0.x * 24.0, t * 9.0 - TimeS * 30.0), float2(12.9898, 78.233))) * 43758.5453);
float edge = saturate(1.0 - Fres * 1.4);  // soft limb
float3 hot = lerp(float3(1.0, 0.55, 0.18), float3(0.55, 0.65, 1.0), vac * 0.7);
float3 white = float3(1.0, 0.92, 0.8);
// Only the first metre or so goes white; the rest keeps its orange (sea level) or blue-violet (vacuum)
// hue. Four plumes overlap and each is two-sided, so the gain stays low (30 burned out to a white column).
float3 col = lerp(hot, white, saturate(saturate(core * 1.6 - 0.9) + diamonds * 0.6));
float i = g * (core * 1.0 + diamonds) * edge * (0.85 + 0.15 * n) * lerp(1.0, 0.35, vac);
return col * i * 5.0;
"""


def build_hull():
    mat = fresh_material("M_AVRocketHull")
    try_set(mat, "two_sided", False)
    uv0 = node(mat, unreal.MaterialExpressionTextureCoordinate, -1500, -300, coordinate_index=0)
    uv1 = node(mat, unreal.MaterialExpressionTextureCoordinate, -1500, -200, coordinate_index=1)
    vc = node(mat, unreal.MaterialExpressionVertexColor, -1500, -100)
    names = ["HeatTiles", "HeatSteel", "HeatBase", "Soot", "Frost", "Damage", "SectionId"]
    params = {"Color": vector(mat, "Color", (0.72, 0.73, 0.75), -1500, 0)}
    for i, n in enumerate(names):
        params[n] = scalar(mat, n, 0.0, -1500, 100 + 80 * i)
    c = custom(mat, -900, 0, "AV rocket hull", HULL_CODE, ["UV0", "UV1", "VC", "VA", "Color"] + names, F3,
               [("Metallic", F1), ("Roughness", F1), ("NormalTS", F3), ("Emissive", F3), ("AO", F1)])
    link(uv0, "", c, "UV0")
    link(uv1, "", c, "UV1")
    link(vc, "", c, "VC")
    link(vc, "A", c, "VA")
    for k, p in params.items():
        link(p, "", c, k)
    to_prop(c, "", unreal.MaterialProperty.MP_BASE_COLOR)
    to_prop(c, "Metallic", unreal.MaterialProperty.MP_METALLIC)
    to_prop(c, "Roughness", unreal.MaterialProperty.MP_ROUGHNESS)
    to_prop(c, "NormalTS", unreal.MaterialProperty.MP_NORMAL)
    to_prop(c, "Emissive", unreal.MaterialProperty.MP_EMISSIVE_COLOR)
    to_prop(c, "AO", unreal.MaterialProperty.MP_AMBIENT_OCCLUSION)
    finish(mat)


def build_nozzle():
    mat = fresh_material("M_AVRocketNozzle")
    try_set(mat, "two_sided", False)
    uv0 = node(mat, unreal.MaterialExpressionTextureCoordinate, -1300, -200, coordinate_index=0)
    uv1 = node(mat, unreal.MaterialExpressionTextureCoordinate, -1300, -100, coordinate_index=1)
    vc = node(mat, unreal.MaterialExpressionVertexColor, -1300, 0)
    col = vector(mat, "Color", (0.12, 0.11, 0.10), -1300, 100)
    heat = scalar(mat, "NozzleHeat", 0.0, -1300, 200)
    soot = scalar(mat, "Soot", 0.0, -1300, 280)
    c = custom(mat, -800, 0, "AV rocket nozzle", NOZZLE_CODE, ["UV0", "UV1", "VC", "VA", "Color", "NozzleHeat", "Soot"], F3,
               [("Metallic", F1), ("Roughness", F1), ("Emissive", F3), ("AO", F1)])
    for src, name in ((uv0, "UV0"), (uv1, "UV1"), (vc, "VC"), (col, "Color"), (heat, "NozzleHeat"), (soot, "Soot")):
        link(src, "", c, name)
    link(vc, "A", c, "VA")
    to_prop(c, "", unreal.MaterialProperty.MP_BASE_COLOR)
    to_prop(c, "Metallic", unreal.MaterialProperty.MP_METALLIC)
    to_prop(c, "Roughness", unreal.MaterialProperty.MP_ROUGHNESS)
    to_prop(c, "Emissive", unreal.MaterialProperty.MP_EMISSIVE_COLOR)
    to_prop(c, "AO", unreal.MaterialProperty.MP_AMBIENT_OCCLUSION)
    finish(mat)


def build_glass():
    mat = fresh_material("M_AVRocketGlass")
    mat.set_editor_property("blend_mode", unreal.BlendMode.BLEND_TRANSLUCENT)
    try_set(mat, "two_sided", True)  # windows are seen from the seat as well as from outside
    if not try_set(mat, "translucency_lighting_mode", unreal.TranslucencyLightingMode.TLM_SURFACE_PER_PIXEL_LIGHTING):
        try_set(mat, "translucency_lighting_mode", unreal.TranslucencyLightingMode.TLM_SURFACE)
    uv0 = node(mat, unreal.MaterialExpressionTextureCoordinate, -1200, -100, coordinate_index=0)
    fres = node(mat, unreal.MaterialExpressionFresnel, -1200, 0)
    frost = scalar(mat, "Frost", 0.0, -1200, 100)
    c = custom(mat, -700, 0, "AV rocket glass", GLASS_CODE, ["UV0", "Fres", "Frost"], F3, [("Opacity", F1), ("Roughness", F1)])
    link(uv0, "", c, "UV0")
    link(fres, "", c, "Fres")
    link(frost, "", c, "Frost")
    spec = node(mat, unreal.MaterialExpressionConstant, -400, 200, r=0.9)
    to_prop(c, "", unreal.MaterialProperty.MP_BASE_COLOR)
    to_prop(c, "Opacity", unreal.MaterialProperty.MP_OPACITY)
    to_prop(c, "Roughness", unreal.MaterialProperty.MP_ROUGHNESS)
    to_prop(spec, "", unreal.MaterialProperty.MP_SPECULAR)
    finish(mat)


def build_plume():
    mat = fresh_material("M_AVRocketPlume")
    mat.set_editor_property("blend_mode", unreal.BlendMode.BLEND_ADDITIVE)
    mat.set_editor_property("shading_model", unreal.MaterialShadingModel.MSM_UNLIT)
    try_set(mat, "two_sided", True)
    uv0 = node(mat, unreal.MaterialExpressionTextureCoordinate, -1200, -200, coordinate_index=0)
    uv1 = node(mat, unreal.MaterialExpressionTextureCoordinate, -1200, -100, coordinate_index=1)
    t = node(mat, unreal.MaterialExpressionTime, -1200, 0)
    fres = node(mat, unreal.MaterialExpressionFresnel, -1200, 80)
    ps = {n: scalar(mat, n, 0.0, -1200, 200 + 80 * i) for i, n in enumerate(["Glow", "Throttle", "Vacuum"])}
    c = custom(mat, -700, 0, "AV rocket plume", PLUME_CODE, ["UV0", "UV1", "TimeS", "Fres", "Glow", "Throttle", "Vacuum"], F3)
    link(uv0, "", c, "UV0")
    link(uv1, "", c, "UV1")
    link(t, "", c, "TimeS")
    link(fres, "", c, "Fres")
    for k, p in ps.items():
        link(p, "", c, k)
    to_prop(c, "", unreal.MaterialProperty.MP_EMISSIVE_COLOR)
    finish(mat)


def main():
    build_hull()
    build_nozzle()
    build_glass()
    build_plume()
    log("rocket materials done: stand one up with AV.Rocket.Spawn (they load on BeginPlay).")


main()
