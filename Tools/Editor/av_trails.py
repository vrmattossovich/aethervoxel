# Copyright AetherVoxel. All rights reserved.
"""
av_trails.py - shared pieces of the snow/sand/grass trail system for the editor scripts.

Imported by av_setup_trails.py and av_setup_environment.py (no side effects on import). The
C++ side is AVRender's UAVSurfaceTrailSubsystem and its pure model Pure/AVSurfaceTrails.h; the
texel layout, the MPC parameters and the material table below must stay in step with it
(Tools/check_trail_table.py checks the table in CI).

Assets (under /Game/AVRender/Trails)
  RT_AVTrail0..2           1024^2 RGBA32f render targets the subsystem uploads into (2.5 / 12.5 / 50 cm)
  MF_AVGrassInteraction    World Position Offset for ANY grass/plant material: trampled grass from
                           the trail map, parting around pushers (the player), and downwash/prop wash.
                           Outputs: WPO (add to your own WPO), Flatten (0..1, e.g. darken trampled grass).
  MF_AVTrailSample         Trail depth and normal tilt at a world position for other surfaces
                           (Fab snow meshes, decals): Snow, Sand (m, before the surface's own factor),
                           Flatten, Heading.

MPC_AVSky parameters written by the subsystem every frame (see av_mpc.py)
  TrailAnchor    xyz engine cm of the plane origin, w = cascade size (texels)
  TrailAxisX     plane X axis, w = 1 when trails are on (0: materials skip the branch)
  TrailAxisY     plane Y axis, w = grass recovery seconds
  TrailTexel     texel size m of cascades 0, 1, 2; w = height tolerance m
  TrailCentre01  window centres (plane m) of cascades 0 (xy) and 1 (zw)
  TrailCentre2   window centre of cascade 2 (xy)
  TrailClock     snow fill clock m, sand fill clock m, time s
  TrailDrift     prevailing wind direction (engine axes), w = speed m/s (ripples, sastrugi)
  TrailPusher0-3 bodies in grass: xyz engine cm, w = radius m (0 = off)
  TrailWash0-1   wash on the ground: xyz engine cm, w = radius m
  TrailWashDir0-1 xyz = slipstream direction (0 = radial outwash), w = speed m/s
SnowWind and SnowStream (drifting snow) are described in av_snow_hlsl.py.
"""

import unreal

from av_snow_hlsl import GLINT_HLSL, GROUND_STREAK_HLSL, NOISE_HLSL, RIPPLES_HLSL

TRAIL_DIR = "/Game/AVRender/Trails"
SIZE = 1024
TARGETS = ["RT_AVTrail0", "RT_AVTrail1", "RT_AVTrail2"]

# Per terrain material name: (snow depth m, granular depth m, grass 0..1).
# Must match AV::Render::Trails::ResponseOf (Tools/check_trail_table.py).
TRAIL_RESPONSE = {
    "Snow": (0.30, 0.0, 0.0),
    "Permafrost": (0.03, 0.01, 0.0),
    "Sand": (0.0, 0.07, 0.0),
    "RedSand": (0.0, 0.07, 0.0),
    "Ash": (0.0, 0.09, 0.0),
    "Silt": (0.0, 0.05, 0.0),
    "Regolith": (0.0, 0.035, 0.0),
    "DarkRegolith": (0.0, 0.035, 0.0),
    "Pumice": (0.0, 0.03, 0.0),
    "Mud": (0.0, 0.10, 0.0),
    "Clay": (0.0, 0.025, 0.0),
    "Dirt": (0.0, 0.03, 0.1),
    "Gravel": (0.0, 0.015, 0.0),
    "ForestFloor": (0.0, 0.04, 0.3),
    "Grass": (0.0, 0.03, 1.0),
    "DryGrass": (0.0, 0.03, 1.0),
    "Moss": (0.0, 0.035, 0.5),
    "SkyLoam": (0.0, 0.03, 0.8),
    "Salt": (0.0, 0.006, 0.0),
}
# Loose dry grains that the wind combs into ripples (0..1). Soil, turf, mud and gravel have none.
WIND_RIPPLES = {"Sand": 1.0, "RedSand": 1.0, "Ash": 0.7, "Silt": 0.4}
FRESH_SNOW_DEPTH = 0.25  # m at full weather snow cover (TR::FreshSnowDepthAtFullCover)

# MPC_AVSky parameters this system adds (merged into av_mpc.VECTORS).
MPC_VECTORS = {
    "TrailAnchor": (0.0, 0.0, 0.0, 1024.0),
    "TrailAxisX": (1.0, 0.0, 0.0, 0.0),
    "TrailAxisY": (0.0, 1.0, 0.0, 45.0),
    "TrailTexel": (0.025, 0.125, 0.5, 1.2),
    "TrailCentre01": (0.0, 0.0, 0.0, 0.0),
    "TrailCentre2": (0.0, 0.0, 0.0, 0.0),
    "TrailClock": (0.0, 0.0, 0.0, 0.0),
    "TrailDrift": (1.0, 0.0, 0.0, 0.0),
    "TrailPusher0": (0.0, 0.0, 0.0, 0.0),
    "TrailPusher1": (0.0, 0.0, 0.0, 0.0),
    "TrailPusher2": (0.0, 0.0, 0.0, 0.0),
    "TrailPusher3": (0.0, 0.0, 0.0, 0.0),
    "TrailWash0": (0.0, 0.0, 0.0, 0.0),
    "TrailWash1": (0.0, 0.0, 0.0, 0.0),
    "TrailWashDir0": (0.0, 0.0, 0.0, 0.0),
    "TrailWashDir1": (0.0, 0.0, 0.0, 0.0),
    "SnowWind": (1.0, 0.0, 0.0, 0.0),
    "SnowStream": (0.0, 0.0, 0.1, 0.0),
}

# Inputs every trail custom node takes from MPC_AVSky, in this order.
TRAIL_MPC_INPUTS = [("Anchor", "TrailAnchor"), ("AX", "TrailAxisX"), ("AY", "TrailAxisY"), ("Tex", "TrailTexel"),
                    ("C01", "TrailCentre01"), ("C2", "TrailCentre2"), ("Clock", "TrailClock")]
# The terrain node also needs the sun (shadow inside prints, AVSkySubsystem) and drifting snow (UAVBlowingSnowSubsystem).
TERRAIN_MPC_INPUTS = TRAIL_MPC_INPUTS + [("Sun", "SunDirection"), ("SnowWd", "SnowWind"), ("SnowSt", "SnowStream")]


def log(msg):
    unreal.log("[AetherVoxel] " + msg)


def warn(msg):
    unreal.log_warning("[AetherVoxel] " + msg)


def ensure_targets():
    """The three cascade render targets (created once; format and size enforced on re-runs)."""
    eal = unreal.EditorAssetLibrary
    if not eal.does_directory_exist(TRAIL_DIR):
        eal.make_directory(TRAIL_DIR)
    tools = unreal.AssetToolsHelpers.get_asset_tools()
    out = []
    for name in TARGETS:
        path = TRAIL_DIR + "/" + name
        if eal.does_asset_exist(path):
            rt = eal.load_asset(path)
        else:
            rt = tools.create_asset(name, TRAIL_DIR, unreal.TextureRenderTarget2D, unreal.TextureRenderTargetFactoryNew())
        rt.set_editor_property("size_x", SIZE)
        rt.set_editor_property("size_y", SIZE)
        rt.set_editor_property("render_target_format", unreal.TextureRenderTargetFormat.RTF_RGBA32F)
        rt.set_editor_property("clear_color", unreal.LinearColor(0.0, 0.0, 0.0, 0.0))
        rt.set_editor_property("auto_generate_mips", False)
        rt.set_editor_property("filter", unreal.TextureFilter.TF_NEAREST)
        for prop, val in (("address_x", unreal.TextureAddress.TA_WRAP), ("address_y", unreal.TextureAddress.TA_WRAP)):
            try:
                rt.set_editor_property(prop, val)
            except Exception:
                pass
        eal.save_loaded_asset(rt)
        out.append(rt)
    log("trail render targets ready (%s)" % ", ".join(TARGETS))
    return out


def load_targets():
    eal = unreal.EditorAssetLibrary
    paths = [TRAIL_DIR + "/" + n for n in TARGETS]
    if all(eal.does_asset_exist(p) for p in paths):
        return [eal.load_asset(p) for p in paths]
    return None


def response_tables(layers):
    """HLSL arrays TrSnow/TrGran/TrRipple indexed by terrain material id (the layer table's ids)."""
    n = len(layers)
    snow = [0.0] * n
    gran = [0.0] * n
    ripples = [0.0] * n
    for L in layers:
        r = TRAIL_RESPONSE.get(L["name"], (0.0, 0.0, 0.0))
        snow[L["id"]] = r[0]
        gran[L["id"]] = r[1]
        ripples[L["id"]] = WIND_RIPPLES.get(L["name"], 0.0)
    fmt = lambda v: "%.3f" % v  # noqa: E731
    return ("static const float TrSnow[%d] = {%s};\n" % (n, ", ".join(fmt(v) for v in snow)) +
            "static const float TrGran[%d] = {%s};\n" % (n, ", ".join(fmt(v) for v in gran)) +
            "static const float TrRipple[%d] = {%s};\n" % (n, ", ".join(fmt(v) for v in ripples)))


# --------------------------------------------------------------------------------------------
# HLSL
# --------------------------------------------------------------------------------------------

# Shared decode: a struct (custom nodes cannot declare free functions). Mirrors TR::Decode.
TRAIL_COMMON_HLSL = r"""
// Toroidal texel fetch (point): plane index ij -> storage texel.
#define AV_FETCH(TT, ij) TT.Load(int3(int2(float2(ij) - Tr.Size * floor(float2(ij) / Tr.Size)), 0))
struct AVTrail
{
    float3 O; float3 X; float3 Y; float3 U; float Size; float4 Tx; float4 C01; float2 C2; float4 Clk; float Recover;

    float TexelOf(int k) { return k == 0 ? Tx.x : (k == 1 ? Tx.y : Tx.z); }
    float2 CentreOf(int k) { return k == 0 ? C01.xy : (k == 1 ? C01.zw : C2); }
    // 0..1: how far inside cascade k's window (0 outside, 1 well inside; fades over the outer 12%).
    float Inside(int k, float2 uv)
    {
        float2 d = abs(uv - CentreOf(k));
        float lim = (Size * 0.5 - 3.0) * TexelOf(k);
        return saturate((lim - max(d.x, d.y)) / (lim * 0.12));
    }
    // x snow depth, y sand depth (m; negative = berm height), z grass flatten, w heading; all 0
    // when the height does not match. Mirrors AV::Render::Trails::Decode.
    float Signed(float v, float clk) { return v >= 0.0 ? max(v - clk, 0.0) : -max(-v - clk, 0.0); }
    float4 Decode(float4 t, float h)
    {
        if (t.a < 0.5) return 0;
        float q = floor(t.a / 256.0);
        float hb = t.a - q * 256.0;
        float hs = (q - 32768.0) * 0.05;
        if (abs(hs - h) > Tx.w) return 0;
        return float4(Signed(t.r, Clk.x), Signed(t.g, Clk.y), sqrt(saturate((t.b - Clk.z) / Recover)), hb * (6.2831853 / 256.0));
    }
};
AVTrail Tr;
Tr.O = Anchor.xyz; Tr.X = AX.xyz; Tr.Y = AY.xyz; Tr.U = cross(AX.xyz, AY.xyz); Tr.Size = Anchor.w;
Tr.Tx = Tex; Tr.C01 = C01; Tr.C2 = C2.xy; Tr.Clk = Clock; Tr.Recover = max(AY.w, 1.0);
"""

# Terrain: snow/sand depressions with rims, parallax near the camera, packed-snow and
# disturbed-sand colour, and wind ripples / sastrugi on loose ground. Runs after the weather node.
TERRAIN_TRAIL_HLSL_BODY = r"""
RoughOut = Rough; NormalOut = NormalWS; AOOut = AO;
if (AX.w < 0.5) return BaseColor;

float W[8] = {VC.r, VC.g, VC.b, VC.a, W45.x, W45.y, W67.x, W67.y};
float Id[8] = {P0, P1, P2, P3, P4, P5, P6, P7};
float SnowM = 0.0, GranM = 0.0, Combed = 0.0;
[unroll] for (int k = 0; k < 8; ++k)
{
    int id = clamp(int(Id[k] + 0.5), 0, NUMTR - 1);
    SnowM += W[k] * TrSnow[id];
    GranM += W[k] * TrGran[id];
    Combed += W[k] * TrRipple[id];
}
float3 Nv = normalize(NormalWS);
float3 Up = normalize(WP - Centre.xyz);
float Flat = saturate((dot(Nv, Up) - 0.55) / 0.35);
SnowM = max(SnowM, Weather.y * FRESH * Flat);
float SnowF = saturate(SnowM / 0.05);
float GranF = saturate(GranM / 0.02);

float3 Rel = (WP - Tr.O) * 0.01;
float2 uv = float2(dot(Rel, Tr.X), dot(Rel, Tr.Y));
float h = dot(Rel, Tr.U);
float Dist = length(CamPos - WP) * 0.01;

// Finest cascade that covers the pixel, faded into the next one at its edge.
int K = 3;
float Fade = 0.0;
[unroll] for (int c = 2; c >= 0; --c)
{
    float f = Tr.Inside(c, uv);
    if (f > 0.0) { K = c; Fade = f; }
}

// AV.Trails.Debug 1: blue tint = inside a cascade window (darker = finer), green = deformable
// ground, red = a texel with a matching stamp (any depth), yellow = matching stamp still deep.
if (Clock.w > 0.5)
{
    float3 Dbg = BaseColor * 0.5;
    if (K <= 2)
    {
        Dbg.b += 0.15 * (3 - K);
        float tx = Tr.TexelOf(K);
        int2 ij = int2(floor(uv / tx));
        float4 raw = K == 0 ? AV_FETCH(T0, ij) : (K == 1 ? AV_FETCH(T1, ij) : AV_FETCH(T2, ij));
        float4 dd = Tr.Decode(raw, h);
        if (raw.a > 0.5) Dbg.r += 0.25;                       // any stamp (height may not match)
        if (dot(abs(dd), float4(1, 1, 1, 0)) > 0.0 || (raw.a > 0.5 && abs((floor(raw.a / 256.0) - 32768.0) * 0.05 - h) <= Tr.Tx.w)) Dbg.r += 0.6;
        if (dd.x + dd.y > 0.01) Dbg.g += 0.6;
        if (dd.x + dd.y < -0.002) Dbg = float3(1.0, 0.85, 0.1);   // berm
    }
    Dbg.g += 0.2 * saturate(SnowF + GranF);
    return Dbg;
}
if (SnowF + GranF < 0.01 || K > 2) return BaseColor;

// (Arguments in brackets: "uv + step / texel" read a far-off texel, so for a week prints had no slope,
// no parallax and no wall shadow, only a colour. Tools/check_trail_table.py looks for this now.)
// Bilinear depth (m) on cascade k at plane point p: the material factors weight snow and sand.
#define AV_DEPTH(TT, kk, p, outD) { \
    float tx_ = Tr.TexelOf(kk); float2 g_ = (p) / tx_ - 0.5; int2 i_ = int2(floor(g_)); float2 f_ = g_ - floor(g_); \
    float4 a_ = Tr.Decode(AV_FETCH(TT, i_), h), b_ = Tr.Decode(AV_FETCH(TT, i_ + int2(1, 0)), h); \
    float4 c_ = Tr.Decode(AV_FETCH(TT, i_ + int2(0, 1)), h), d_ = Tr.Decode(AV_FETCH(TT, i_ + int2(1, 1)), h); \
    float4 m_ = lerp(lerp(a_, b_, f_.x), lerp(c_, d_, f_.x), f_.y); \
    outD = min(m_.x, SnowM) * SnowF + min(m_.y, max(GranM, 0.0)) * GranF; }   /* < 0 on a berm */
#define AV_DEPTH_K(kk, p, outD) { if (kk == 0) AV_DEPTH(T0, 0, p, outD) else if (kk == 1) AV_DEPTH(T1, 1, p, outD) else AV_DEPTH(T2, 2, p, outD) }

float D0;
AV_DEPTH_K(K, uv, D0);
float Dc = 0.0;
if (K < 2) { AV_DEPTH_K(K + 1, uv, Dc); }
if (K < 2 && Fade < 1.0) { D0 = lerp(Dc, D0, Fade); }
else if (K == 2) { D0 *= Fade; }
// Loose ground: ripples and glitter run on around a print and end only where the ground is pressed or
// heaped: left out of the whole stamped area, they made it a patch of another colour with hard edges
// (Kanpeki, PR 48, red sand under a low sun).
float3 V = normalize(CamPos - WP);
AVNoise Nz;
RIPPLES
GLINTS
Rough = saturate(Rough + RipRough);
if (abs(D0) < 0.0005 && abs(Dc) < 0.0005)
{
    NormalOut = normalize(Nv - Rip - Glint);
    RoughOut = lerp(Rough, 0.2, GlintK);
    return BaseColor;
}

// Parallax near the camera: march the view ray down into the depression. Steps are sized so the
// ray moves at most ~1.5 texels sideways per step (an 8-step march at grazing angles jumped
// 15-20 cm, past whole prints, and drew them as flat, jagged decals), then 4 bisection steps.
float2 uvP = uv;
// NearK: how much of the depth the near ground's vertices already show (M_AVTerrainNear; 0 elsewhere).
float Rest = 1.0 - NearK;
if (Dist < 12.0 && K == 0 && D0 > 0.0005 && Rest > 0.02)
{
    float2 Vt = float2(dot(V, Tr.X), dot(V, Tr.Y));
    float Vn = max(dot(V, Tr.U), 0.25);
    float MaxD = (min(max(SnowM * SnowF, GranM * GranF), 0.35) + 0.01) * Rest;
    float2 Slope = Vt / Vn;                                   // sideways m per m of depth
    float Run = MaxD * length(Slope);
    int N = clamp(int(ceil(Run / (1.5 * Tr.TexelOf(0)))), 6, 28);
    float tPrev = 0.0, dPrev = D0 * Rest, tHit = -1.0, dHit = 0.0;
    [loop] for (int s = 1; s <= N; ++s)
    {
        float t = MaxD * s / N;
        float d;
        AV_DEPTH(T0, 0, uv - Slope * t, d);
        d *= Rest;
        if (t >= d) { tHit = t; dHit = d; break; }
        tPrev = t; dPrev = d;
    }
    if (tHit > 0.0)
    {
        [unroll] for (int b = 0; b < 4; ++b)
        {
            float tm = 0.5 * (tPrev + tHit), dm;
            AV_DEPTH(T0, 0, uv - Slope * tm, dm);
            dm *= Rest;
            if (tm >= dm) { tHit = tm; dHit = dm; } else { tPrev = tm; dPrev = dm; }
        }
        float a = (dPrev - tPrev) / max((dPrev - tPrev) - (dHit - tHit), 1e-5);
        uvP = uv - Slope * lerp(tPrev, tHit, saturate(a));
    }
    AV_DEPTH(T0, 0, uvP, D0);
    if (K < 2) { AV_DEPTH(T1, 1, uvP, Dc); }
}

// Height = -depth; berms (negative depth) are the snow and sand pushed out of the print.
float Tk = Tr.TexelOf(K);
float Hc = -D0;
float Dxp, Dxm, Dyp, Dym;
AV_DEPTH_K(K, uvP + float2(Tk, 0), Dxp);
AV_DEPTH_K(K, uvP - float2(Tk, 0), Dxm);
AV_DEPTH_K(K, uvP + float2(0, Tk), Dyp);
AV_DEPTH_K(K, uvP - float2(0, Tk), Dym);
float2 Grad = float2(Dxm - Dxp, Dym - Dyp) / (2.0 * Tk);     // gradient of -depth
Grad = clamp(Grad, -3.0, 3.0);
float3 Tilt = Tr.X * Grad.x + Tr.Y * Grad.y;
NormalOut = normalize(Nv - Tilt - Rip * saturate(1.0 - abs(D0) / 0.006) - Glint);

// Sun shadow inside the print: what makes a dent read as a dent (Kanpeki round 3: soft grey blobs
// under a low sun). Near the camera, march from the floor point toward the sun through the depth
// field; further out, the expected shaded share of the floor, depth x tan(zenith) / ~12 cm.
float Shadow = 0.0;
float3 Ls = normalize(Sun.xyz + 1e-6);
float SunN = dot(Ls, Tr.U);
if (Sun.w > 0.01 && SunN > 0.03 && D0 > 0.003)
{
    if (Dist < 12.0 && K == 0)
    {
        float2 Sl = float2(dot(Ls, Tr.X), dot(Ls, Tr.Y)) / SunN;   // sideways m per m of rise
        [loop] for (int q = 1; q <= 6; ++q)
        {
            float Rise = D0 * q / 6.0;
            float Dq;
            AV_DEPTH(T0, 0, uvP + Sl * Rise, Dq);
            // How far the wall stands above the sun ray: soft over 2 cm, as the sun is a disc and sand
            // walls slump. A yes/no answer filled whole prints with one flat dark tone (Kanpeki, PR 48).
            Shadow = max(Shadow, saturate((D0 - Rise - Dq - 0.003) / 0.02));
        }
    }
    else
    {
        float TanZ = sqrt(saturate(1.0 - SunN * SunN)) / SunN;
        Shadow = 0.85 * saturate(D0 * TanZ / 0.12);
    }
}
Shadow *= Sun.w * saturate(SunN * 5.0) * Rest;                // real walls cast real shadows

// Colour: packed snow is smoother and a little bluer, disturbed sand shows slightly darker grains. Up close
// the shape (parallax, walls, berm, sun shadow) carries the print and the tint stays light; with
// distance the tint grows, as the eye then reads prints by tone (round 3: faint dots at 15 m).
float FarW = saturate((Dist - 8.0) / 20.0);
float InPrint = saturate(D0 / lerp(0.03, 0.012, FarW));
float Rim = saturate(max(Hc, 0.0) / 0.008);
float SnowW = SnowF / max(SnowF + GranF, 1e-3);
float3 Packed = BaseColor * lerp(float3(0.93, 0.95, 1.0), float3(0.8, 0.85, 0.97), FarW);
// Dry sand keeps its colour when pressed: up close only the light tells the print from the ground.
float3 Damp = BaseColor * lerp(0.95, 0.85, FarW);
float3 C = lerp(BaseColor, lerp(Damp, Packed, SnowW), InPrint * 0.85);
// Berms: broken crust and loose spill catch the light (snow sparkles, dry sand is paler).
C *= 1.0 + Rim * lerp(0.07, 0.05, SnowW);
// Direct light blocked by the wall (base-colour shading: Lumen's sky light still fills it).
// Snow passes light on from grain to grain, so a print's shade in it is pale and soft (Kanpeki, PR 48:
// a flat dark pad): a third of the loss, and least along the walls that face the light.
C *= 1.0 - lerp(0.34, 0.15, SnowW) * Shadow * lerp(1.0, saturate(1.0 - 0.5 * length(Grad)), SnowW);
RoughOut = lerp(Rough, lerp(0.75, 0.42, SnowW), InPrint * 0.7);
RoughOut = lerp(lerp(RoughOut, 0.9, Rim * 0.5), 0.2, GlintK);
// Sky occlusion the terrain mesh cannot see (the print is parallax, not geometry): the floor of a
// 25 cm boot hole 10 cm wide sees well under half the sky. Under overcast skies that is all the
// shading a snow print gets (Kanpeki round 4: faint prints in flat light), so the floor term grows
// as direct sun fades.
float Direct = Sun.w * saturate(SunN * 3.0);
float FloorOcc = (lerp(0.05, 0.12, SnowW) + 0.2 * SnowW * (1.0 - Direct)) * saturate(D0 / 0.2);
AOOut = AO * (1.0 - 0.35 * saturate(D0 / 0.25) * saturate(length(Grad) * 0.5)) * (1.0 - FloorOcc);
// Overcast light is blue: an occluded snow floor reads cooler.
C *= lerp(float3(1, 1, 1), float3(0.9, 0.94, 1.0), SnowW * (1.0 - Direct) * saturate(D0 / 0.15));
// Rain stands in ruts and boot prints: the deepest part first, up to a finger below the rim when it has rained for long.
float Fill = saturate((Weather.x - 0.12) / 0.5) * (1.0 - SnowW) * Flat;
// More rain raises the level; it doesn't make half-shiny water (that glowed white round every print).
float Water = Fill > 0.0 ? smoothstep(0.045 - 0.03 * Fill, 0.055 - 0.03 * Fill, D0) : 0.0;
C *= 1.0 - 0.4 * Water;
RoughOut = lerp(RoughOut, 0.05, step(0.6, Water));
NormalOut = normalize(lerp(NormalOut, Up, Water));
return C;
"""


def terrain_trail_hlsl(layers):
    body = TERRAIN_TRAIL_HLSL_BODY.replace("RIPPLES\n", RIPPLES_HLSL).replace("GLINTS\n", GLINT_HLSL + GROUND_STREAK_HLSL)
    return (NOISE_HLSL + response_tables(layers) + TRAIL_COMMON_HLSL +
            body.replace("NUMTR", str(len(layers))).replace("FRESH", "%.3f" % FRESH_SNOW_DEPTH))


# Near ground (M_AVTerrainNear, Docs/NearGround.md): moves the fine triangles around the player.
# Vertex shader. The depth is the one the terrain pixel shader reads, along the trail plane's
# normal, so shape and shading agree. RELIEF is the scanned or generated ground height, when the
# baked arrays exist (av_setup_environment.py fills it in).
NEAR_WPO_HLSL_BODY = r"""
float NearD = length(LocalCm - NearC.xyz) * 0.01;
float Kt = saturate((NearC.w - 2.0 - NearD) / 2.0);        // trails
float Kr = saturate((NearC.w - 0.3 - NearD) / 2.5);        // ground relief
if (Kr <= 0.0) return float3(0, 0, 0);
float3 Nv = normalize(N);
float W[8] = {VC.r, VC.g, VC.b, VC.a, W45.x, W45.y, W67.x, W67.y};
float Id[8] = {P0, P1, P2, P3, P4, P5, P6, P7};
float3 Move = 0;
float Pressed = 0.0;
// Stones and clods sink into fresh snow, which has a smooth surface of its own.
float Buried = saturate(Weather.y * FRESH * saturate((dot(Nv, normalize(WP - Centre.xyz)) - 0.55) / 0.35) / 0.10);
[branch] if (AX.w > 0.5 && Kt > 0.0)
{
    float SnowM = 0.0, GranM = 0.0;
    [unroll] for (int k = 0; k < 8; ++k)
    {
        int id = clamp(int(Id[k] + 0.5), 0, NUMTR - 1);
        SnowM += W[k] * TrSnow[id];
        GranM += W[k] * TrGran[id];
    }
    float3 Up = normalize(WP - Centre.xyz);
    SnowM = max(SnowM, Weather.y * FRESH * saturate((dot(Nv, Up) - 0.55) / 0.35));
    float SnowF = saturate(SnowM / 0.05), GranF = saturate(GranM / 0.02);
    float3 Rel = (WP - Tr.O) * 0.01;
    float2 uv = float2(dot(Rel, Tr.X), dot(Rel, Tr.Y));
    float h = dot(Rel, Tr.U);
    float D = 0.0;
    float In = Tr.Inside(0, uv);
    // Averaged over about one triangle. Read at the vertices alone, a wall narrower than a triangle was hit by
    // some and missed by others, and its shadow lay along the trail like a string of beads (Kanpeki, 89960c9).
    float Half = 0.5 * max(0.04, 0.022 * NearD);             // half a triangle edge, m (AV.Ground.NearEdge*)
    const float2 Tap[5] = {float2(0, 0), float2(0.9, 0.35), float2(-0.35, 0.9), float2(-0.9, -0.35), float2(0.35, -0.9)};
    [branch] if (In > 0.0)
    [loop] for (int s = 0; s < 5; ++s)
    {
        float2 g = (uv + Tap[s] * Half) / Tr.TexelOf(0) - 0.5;
        int2 i = int2(floor(g));
        float2 f = g - floor(g);
        float4 a = Tr.Decode(AV_FETCH(T0, i), h), b = Tr.Decode(AV_FETCH(T0, i + int2(1, 0)), h);
        float4 c = Tr.Decode(AV_FETCH(T0, i + int2(0, 1)), h), d = Tr.Decode(AV_FETCH(T0, i + int2(1, 1)), h);
        float4 m = lerp(lerp(a, b, f.x), lerp(c, d, f.x), f.y);
        D += (min(m.x, SnowM) * SnowF + min(m.y, max(GranM, 0.0)) * GranF) * In * (s == 0 ? 0.28 : 0.18);
    }
    Move -= Tr.U * (D * Kt);                                 // berms are negative depth: they rise
    Pressed = saturate(D / 0.02);
}
RELIEF
return Move * 100.0;
"""

# Ground relief for the near ground: the same height, tiles and patch swap as the pixel shader
# (GROUND_HLSL), read at the mip whose texel matches the triangle size, so nothing aliases.
NEAR_RELIEF_HLSL = r"""
{
    AVNoise Nz;
    AVGround Gs;
    float3 Pm = LocalCm * 0.01 + Org;
    float3 Bw = abs(Nv);
    Bw *= Bw; Bw *= Bw;
    Bw = max(Bw / dot(Bw, 1.0) - 0.06, 0.0);
    Bw /= dot(Bw, 1.0);
    float Mid = Nz.At(Pm, 0.25);
    float Swap = smoothstep(0.42, 0.58, Nz.At(Pm + 31.0, 0.125) * 0.7 + Mid * 0.3);
    float Tw, Th, Tn;
    TexCH.GetDimensions(Tw, Th, Tn);
    float Tri = max(0.04, 0.022 * NearD);                   // triangle edge, m (AV.Ground.NearEdge*)
    float Lift = 0.0;
    [loop] for (int s = 0; s < 8; ++s)
    {
        int id = clamp(int(Id[s] + 0.5), 0, NUMTR - 1);
        [branch] if (W[s] > 0.02 && id > 0 && id < 29)
        {
            float Mip = max(log2(Tri * Tw / Tile[id]), 0.0);
            float H = 0.0;
            [loop] for (int p = 0; p < 3; ++p)
            {
                float bw = p == 0 ? Bw.x : (p == 1 ? Bw.y : Bw.z);
                [branch] if (bw > 0.0)
                {
                    float2 q = Gs.Uv(p, Pm) / Tile[id];
                    float ha = TexCH.SampleLevel(TexCHSampler, float3(q, id - 1), Mip).a;
                    float hb = TexCH.SampleLevel(TexCHSampler, float3(Gs.Turn(q) * 0.5 + 0.37, id - 1), max(Mip - 0.5, 0.0)).a;
                    H += lerp(ha, hb, Swap) * bw;
                }
            }
            Lift += (H - 0.5) * min(ReliefM[id], 0.12) * W[s];
        }
    }
    Move += Nv * (Lift * Kr * (1.0 - 0.8 * Pressed) * (1.0 - Buried));       // a print presses the stones in
}
"""


def near_wpo_hlsl(layers, relief_tables="", structs=""):
    body = NEAR_WPO_HLSL_BODY.replace("RELIEF", NEAR_RELIEF_HLSL if relief_tables else "")
    return (structs + response_tables(layers) + relief_tables + TRAIL_COMMON_HLSL +
            body.replace("NUMTR", str(len(layers))).replace("FRESH", "%.3f" % FRESH_SNOW_DEPTH))


# Pixel shader side: what the vertices already did (x trails, y relief), so the painted relief gives way.
NEAR_SHARE_HLSL = r"""
float d = length(LocalCm - NearC.xyz) * 0.01;
Relief = saturate((NearC.w - 0.3 - d) / 2.5);
return saturate((NearC.w - 2.0 - d) / 2.0);
"""


# Grass and plants: bend about the plant's base. Mirrors nothing in C++ beyond the decode; the
# outwash profile matches TR::OutwashSpeed past the hub (the caller passes speed at the disc edge).
GRASS_HLSL = TRAIL_COMMON_HLSL + r"""
Flatten = 0.0;
float3 Up = normalize(Pivot - Centre.xyz);
float3 V = WP - Pivot;
float Hv = dot(V, Up);
// Plant height: ObjectBounds when it is per-instance sized; instanced components can report the
// whole cluster's bounds (tens of metres), so past 25 m fall back to this vertex's own height.
float Height = Bounds.z > 1.0 && Bounds.z < 2500.0 ? max(Bounds.z, Hv) : max(Hv * 1.2, 20.0);   // cm
float Stiff = saturate(150.0 / Height); Stiff *= Stiff;                  // grass 1, shrubs ~1, trees ~0
float Frac = saturate(Hv / Height);
float3 B = 0;
// Fresh snow: the ground is drawn at the top of the snow, so low plants stand that much deeper in it, and
// lean under what lies on them, each its own way. Trees do neither.
float3 Sunk = -Up * min(Snowy.y * FRESH * 100.0 * saturate((220.0 - Height) / 80.0), Height * 0.95);
if (Snowy.y > 0.01)
{
    float Way = frac(dot(Pivot, float3(0.0171, 0.0113, 0.0197))) * 6.2831853;
    float3 E1 = normalize(cross(Up, abs(Up.x) < 0.7 ? float3(1, 0, 0) : float3(0, 1, 0)));
    B += (E1 * cos(Way) + cross(Up, E1) * sin(Way)) * (saturate(Snowy.y * 2.0) * 0.45 * saturate(1.4 - Height / 100.0));
}

// 1. Trampled: the trail map at the plant's base.
if (AX.w > 0.5)
{
    float3 Rel = (Pivot - Tr.O) * 0.01;
    float2 uv = float2(dot(Rel, Tr.X), dot(Rel, Tr.Y));
    float h = dot(Rel, Tr.U);
    float4 d = 0;
    if (Tr.Inside(0, uv) > 0.0)      d = Tr.Decode(AV_FETCH(T0, int2(floor(uv / Tr.TexelOf(0)))), h);
    else if (Tr.Inside(1, uv) > 0.0) d = Tr.Decode(AV_FETCH(T1, int2(floor(uv / Tr.TexelOf(1)))), h);
    if (d.z > 0.0)
    {
        float3 Lay = Tr.X * cos(d.w) + Tr.Y * sin(d.w);
        float side = frac(dot(Pivot, float3(0.0137, 0.0191, 0.0113))) - 0.5;   // blades splay a little
        Lay = normalize(Lay + cross(Up, Lay) * side * 0.6);
        B += Lay * d.z * 1.35;
        Flatten = d.z;
    }
}

// 2. Bodies pushing through: grass parts around them. A low tuft leans away whole. A tall one is as wide as the body:
// its blades part one by one, each from where it stands, and the more the higher it is.
float Tuft = saturate((Height - 50.0) / 50.0);
float3 Part = 0;
float4 Pp[4] = {Pu0, Pu1, Pu2, Pu3};
[unroll] for (int i = 0; i < 4; ++i)
{
    if (Pp[i].w <= 0.0) continue;
    float3 d = Pivot - Pp[i].xyz;
    d -= Up * dot(d, Up);
    float r = length(d) * 0.01;
    float R = Pp[i].w * 1.6;
    if (r < R && abs(dot(Pivot - Pp[i].xyz, Up)) < 250.0)
    {
        B += (d / max(length(d), 1.0)) * (1.0 - r / R) * 1.1 * (1.0 - Tuft);
    }
    float3 q = d + V - Up * Hv;
    float Rq = (Pp[i].w * 1.6 + 0.25) * 100.0, rq = length(q);      // cm
    if (Tuft > 0.0 && rq < Rq && abs(dot(Pivot - Pp[i].xyz, Up)) < 250.0)
    {
        float Go = min((Rq - rq) * 0.85, 50.0) * smoothstep(0.0, 60.0, Hv) * Tuft * Stiff;
        Part += q / max(rq, 5.0) * Go - Up * (0.25 * Go);
    }
}

// 3. Wash: radial outwash (hovering disc) or a slipstream along the ground (propeller).
float4 Wp[2] = {Wa0, Wa1};
float4 Wd[2] = {Wd0, Wd1};
float Phase = dot(Pivot, float3(0.0011, 0.0013, 0.0017));
[unroll] for (int j = 0; j < 2; ++j)
{
    if (Wp[j].w <= 0.0 || Wd[j].w <= 0.0) continue;
    float3 d = (Pivot - Wp[j].xyz) * 0.01;
    d -= Up * dot(d, Up);
    float R = Wp[j].w;
    float v = 0.0;
    float3 dir = 0;
    if (dot(Wd[j].xyz, Wd[j].xyz) < 0.25)
    {
        float r = length(d);
        v = Wd[j].w * saturate(r / R) * pow(R / max(r, R), 1.1) * saturate(1.0 - r / (R * 8.0));
        dir = d / max(r, 0.01);
    }
    else
    {
        float3 a = normalize(Wd[j].xyz - Up * dot(Wd[j].xyz, Up));
        float x = dot(d, a);
        float lat = length(d - a * x);
        float wdt = R + 0.15 * max(x, 0.0);
        v = x > 0.0 ? Wd[j].w * exp(-(lat * lat) / (wdt * wdt)) * (R * 4.0) / (R * 4.0 + x) : 0.0;
        dir = a;
    }
    float bend = saturate(v / 14.0);
    float flutter = sin(T * (6.0 + v * 0.8) + Phase * 7.0 + Hv * 0.05) * saturate(v / 6.0) * 0.3;
    B += dir * (bend + flutter);
}

float Ang = length(B);
if (Ang < 1e-3) return Sunk + Part;
Ang = min(Ang, 1.45) * Stiff;
float3 Kx = normalize(cross(Up, B / max(length(B), 1e-4)));
float Th = Ang * (0.35 + 0.65 * Frac);                    // blades curve: tips bend most
float cs = cos(Th), sn = sin(Th);
float3 Vr = V * cs + cross(Kx, V) * sn + Kx * dot(Kx, V) * (1.0 - cs);
return Vr - V + Sunk + Part;
""".replace("FRESH", "%.3f" % FRESH_SNOW_DEPTH)

GRASS_MPC_INPUTS = TRAIL_MPC_INPUTS + [("Pu0", "TrailPusher0"), ("Pu1", "TrailPusher1"), ("Pu2", "TrailPusher2"), ("Pu3", "TrailPusher3"),
                                       ("Wa0", "TrailWash0"), ("Wa1", "TrailWash1"), ("Wd0", "TrailWashDir0"), ("Wd1", "TrailWashDir1"),
                                       ("Snowy", "Weather")]

SAMPLE_HLSL = TRAIL_COMMON_HLSL + r"""
Sand = 0.0; Flatten = 0.0; Heading = 0.0;
if (AX.w < 0.5) return 0.0;
float3 Rel = (WP - Tr.O) * 0.01;
float2 uv = float2(dot(Rel, Tr.X), dot(Rel, Tr.Y));
float h = dot(Rel, Tr.U);
float4 d = 0;
if (Tr.Inside(0, uv) > 0.0)      d = Tr.Decode(AV_FETCH(T0, int2(floor(uv / Tr.TexelOf(0)))), h);
else if (Tr.Inside(1, uv) > 0.0) d = Tr.Decode(AV_FETCH(T1, int2(floor(uv / Tr.TexelOf(1)))), h);
else if (Tr.Inside(2, uv) > 0.0) d = Tr.Decode(AV_FETCH(T2, int2(floor(uv / Tr.TexelOf(2)))), h);
Sand = d.y; Flatten = d.z; Heading = d.w;
return d.x;
"""
