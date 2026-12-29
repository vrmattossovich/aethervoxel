# Copyright AetherVoxel. All rights reserved.
"""
av_setup_sky.py - builds the sky and weather assets AVRender's sky and weather subsystems look for.

Run inside the Unreal Editor (Python Editor Script Plugin enabled), then re-run
av_setup_environment.py so the terrain material picks up wetness and snow cover:
    py "D:/AetherVoxel/Tools/Editor/av_setup_sky.py"
    py "D:/AetherVoxel/Tools/Editor/av_setup_environment.py"

It creates or rebuilds, under /Game/AVRender:
  Materials/MPC_AVSky           shared parameters (see av_mpc.py), kept across runs
  Materials/M_AVClouds          volumetric cloud material on a sphere (weather atlas by direction)
  Materials/M_AVStars           additive star field, fixed in the System frame
  Materials/M_AVPrecipitation   rain streaks, snow flakes and blowing dust (camera cylinders)
  Materials/M_AVWaterfall       mountain streams and falls (UAVValleySubsystem)
  Materials/M_AVValleyMist      mist over the lakes of mountain valleys (UAVValleySubsystem)
  Materials/M_AVFallSpray       spray where falls land (UAVValleySubsystem)
  Materials/M_AVFallDrops, M_AVFallDropsSoft  falling water within some 70 m (UAVValleySubsystem)
  Materials/M_AVMeteor          additive meteor streaks (AVRender hazard subsystem, meteor showers)
  Textures/T_AVCloudShape       128^3 Perlin-Worley, padded tile atlas (Tools/Editor/Sky)
  Textures/T_AVCloudDetail      32^3 Worley octaves, padded tile atlas
  Textures/T_AVTornWater        clumps of torn water (Sky/gen_torn_water.py)
  Textures/T_AVWeatherDefault   flat 50% cover until the runtime weather atlas is bound

Every material is deleted and recreated from scratch (a cleared material keeps stale output
nodes; see av_setup_environment.py).

How M_AVClouds works (contract with UAVWeatherSubsystem / UAVSkySubsystem):
  * The VolumetricCloud inherits the planet centre and radius from the planet-centred
    SkyAtmosphere, so its layer is a spherical shell. The material works in planet-relative
    metres: P = (AbsoluteWorldPosition - PlanetCentre) / 100.
  * Coverage, convection (cloud type), precipitation come from the weather atlas sampled by
    direction from the planet centre, with exactly the cube-sphere mapping of
    AV::Render::Weather::Atlas (FaceSize 128, 1-texel gutters, equal-angle warp).
  * Altitude in the layer shapes the vertical profile (flat stratus to towering cumulonimbus);
    Perlin-Worley shape noise (12.8 km tiles) and Worley detail erosion (1.6 km tiles) are
    offset by the wind drift (wrapped to 51.2 km so float precision never degrades).
"""

import os
import sys

import unreal

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import av_snow_hlsl  # noqa: E402
import av_mpc  # noqa: E402
import av_usage  # noqa: E402
import av_falls_hlsl  # noqa: E402
import av_vapour_hlsl  # noqa: E402
import av_drops_hlsl  # noqa: E402

MAT_DIR = av_mpc.MAT_DIR
TEX_DIR = "/Game/AVRender/Textures"
SKY_SRC = os.path.join(HERE, "Sky")

MEL = unreal.MaterialEditingLibrary
EAL = unreal.EditorAssetLibrary
TOOLS = unreal.AssetToolsHelpers.get_asset_tools()
F1, F2, F3, F4 = (unreal.CustomMaterialOutputType.CMOT_FLOAT1, unreal.CustomMaterialOutputType.CMOT_FLOAT2,
                  unreal.CustomMaterialOutputType.CMOT_FLOAT3, unreal.CustomMaterialOutputType.CMOT_FLOAT4)


def log(msg):
    unreal.log("[AetherVoxel] " + msg)


def warn(msg):
    unreal.log_warning("[AetherVoxel] " + msg)


def try_set(obj, prop, value):
    try:
        obj.set_editor_property(prop, value)
        return True
    except Exception as e:  # property names drift between engine versions
        warn("could not set %s.%s (%s)" % (obj.get_name(), prop, e))
        return False


def fresh_material(name):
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


def finish(mat):
    MEL.layout_material_expressions(mat)
    MEL.recompile_material(mat)
    EAL.save_loaded_asset(mat)
    log("saved " + mat.get_path_name())
    av_usage.check(mat)


# --------------------------------------------------------------------------------------------
# Textures
# --------------------------------------------------------------------------------------------

def import_texture(filename, name, compression, srgb=False, mips=False):
    src = os.path.join(SKY_SRC, filename)
    if not os.path.exists(src):
        warn("missing %s (Tools/Editor/Sky/gen_*.py make them)" % src)
        return None
    if not EAL.does_directory_exist(TEX_DIR):
        EAL.make_directory(TEX_DIR)
    task = unreal.AssetImportTask()
    task.set_editor_property("filename", src)
    task.set_editor_property("destination_path", TEX_DIR)
    task.set_editor_property("destination_name", name)
    task.set_editor_property("replace_existing", True)
    task.set_editor_property("automated", True)
    task.set_editor_property("save", False)
    TOOLS.import_asset_tasks([task])
    tex = EAL.load_asset(TEX_DIR + "/" + name)
    if not tex:
        warn("import of %s failed" % src)
        return None
    tex.set_editor_property("srgb", srgb)
    tex.set_editor_property("compression_settings", compression)
    tex.set_editor_property("mip_gen_settings", unreal.TextureMipGenSettings.TMGS_SIMPLE_AVERAGE if mips else unreal.TextureMipGenSettings.TMGS_NO_MIPMAPS)
    tex.set_editor_property("filter", unreal.TextureFilter.TF_BILINEAR)
    tex.set_editor_property("never_stream", True)
    tex.set_editor_property("address_x", unreal.TextureAddress.TA_CLAMP)
    tex.set_editor_property("address_y", unreal.TextureAddress.TA_CLAMP)
    try_set(tex, "lod_group", unreal.TextureGroup.TEXTUREGROUP_EFFECTS if mips else unreal.TextureGroup.TEXTUREGROUP_EFFECTS_NOT_FILTERED)
    tex.set_editor_property("filter", unreal.TextureFilter.TF_TRILINEAR if mips else unreal.TextureFilter.TF_BILINEAR)
    EAL.save_loaded_asset(tex)
    log("imported " + tex.get_path_name())
    return tex


# --------------------------------------------------------------------------------------------
# Clouds
# --------------------------------------------------------------------------------------------

CLOUD_HLSL = r"""
struct AVCloudFns
{
    // Pseudo-volume lookup in a padded tile atlas: slice z at tile (z % Cols, z / Cols), each tile
    // N + 2 texels with a wrap border, so bilinear filtering is exactly periodic. Two slices lerped.
    float4 Pv(Texture2D Tx, SamplerState Sm, float3 P, float N, float Cols, float Rows)
    {
        float3 F = frac(P) * N;
        float Z = F.z - 0.5;
        float Z0 = floor(Z);
        float T = Z - Z0;
        float S0 = fmod(Z0 + N, N);
        float S1 = fmod(S0 + 1.0, N);
        float Stride = N + 2.0;
        float2 Size = float2(Cols, Rows) * Stride;
        float2 In = F.xy + 1.0;
        float2 A = float2(fmod(S0, Cols), floor(S0 / Cols)) * Stride + In;
        float2 B = float2(fmod(S1, Cols), floor(S1 / Cols)) * Stride + In;
        return lerp(Tx.SampleLevel(Sm, A / Size, 0), Tx.SampleLevel(Sm, B / Size, 0), T);
    }
};
AVCloudFns Fn;

// Planet-relative metres (frame-local axes; the planet centre is in engine cm).
float3 Pp = (WP - Centre.xyz) * 0.01;
float R = length(Pp);
float3 Dir = Pp / max(R, 1.0);
float Hr = (R - Centre.w * 0.01 - Layer.x) / max(Layer.y, 1.0);
float H = saturate(Hr);

// --- Disaster volumes (AVRender UAVHazardSubsystem::GetCloudVolumes) ---------------------------
// Up to 4 volumes, packed from slot 0, 4 vectors each: [0] base (planet-relative m) + kind
// (1 ash column, 2 cryo plume, 3 haboob, 4 superstorm).
//   column:     [1] top, vent radius, umbrella radius, extinction /m; [2] lean at the top (m) + lava
//               luminance; [3] single-scattering albedo + final height
//   haboob:     [1] wall height, storm radius, -, extinction; [2] heading; [3] albedo + drift speed
//   superstorm: [1] eye radius, storm radius, spin (rad/s), extinction; [2] -, strength;
//               [3] albedo
// They are clouds like any other: the renderer shadows and multiple-scatters them. Every test is
// bounded before any texture is read, and with no event (slot 0 empty) the whole block is one
// uniform branch.
float HzExt = 0.0;
float3 HzAlb = 0.0;
float3 HzEmi = 0.0;
float HzClear = 1.0; // multiplies the cloud's own extinction (a superstorm's eye)
float3 HzDeck = 1.0; // multiplies the deck's own albedo (a superstorm's bands seen from above)
float HzStormExt = 0.0; // superstorm towers: they take the deck's own colour (grey towers greyed the whole disc)
if (Hz0.w > 0.5)
{
    float4 HV[16] = {Hz0, Hz1, Hz2, Hz3, Hz4, Hz5, Hz6, Hz7, Hz8, Hz9, Hz10, Hz11, Hz12, Hz13, Hz14, Hz15};
    [loop] for (int Hi = 0; Hi < 4; ++Hi)
    {
        float4 HA = HV[Hi * 4], HB = HV[Hi * 4 + 1], HC = HV[Hi * 4 + 2], HD = HV[Hi * 4 + 3];
        if (HA.w < 0.5)
        {
            break; // packed: the first empty slot ends the list
        }
        float BaseR = length(HA.xyz);
        float3 Up = HA.xyz / max(BaseR, 1.0);
        float Hgt = R - BaseR; // metres above the vent (columns) or the ground at the camera (haboob)
        float Dens = 0.0;
        float Glow = 0.0;
        float3 Alb = HD.rgb;
        if (HA.w < 2.5)
        {
            // Eruption column / cryo plume.
            float Top = HB.x;
            if (Hgt < -300.0 || Hgt > Top + 300.0)
            {
                continue;
            }
            bool Cryo = HA.w > 1.5;
            float Full = max(HD.a, Top);
            float T01 = saturate(Hgt / max(Full, 1.0));
            // The axis bends downwind with height (lean grows with the square of the height).
            float Lh = saturate(Hgt / max(Top, 1.0));
            float3 Off = Pp - (Up * R + HC.xyz * (Lh * Lh));
            Off -= Up * dot(Off, Up);
            float Dl = length(Off);
            // Entrainment widens a buoyant plume with height (half-width ~0.1 z, Morton-Taylor-Turner;
            // the lobes below add the rest); the top rounds off into the overshooting dome. 0.16 made
            // a 9 km-wide mass that read as a storm cloud bank (Kanpeki round 4). Geysers stay narrow.
            float Rc = HB.y + (Cryo ? 0.07 : 0.10) * max(Hgt, 0.0);
            Rc *= sqrt(saturate((Top - Hgt) / max(0.12 * Top, 200.0)));
            // Umbrella: a lumpy lens above neutral buoyancy (~0.8 of the final height), drifting downwind.
            float Hc = 0.8 * Full;
            float3 Ou = Pp - (Up * R + HC.xyz * 1.2);
            Ou -= Up * dot(Ou, Up);
            float Du0 = length(Ou);
            bool InUmb = HB.z > 0.0 && abs(Hgt - Hc) < 0.2 * Full && Du0 < 1.5 * HB.z;
            // Bound before any texture read: well outside both the column and the umbrella.
            if (Dl > 1.5 * Rc + 300.0 && !InUmb)
            {
                continue;
            }
            // Churn: the noise frame rises with the column. 15 m/s reads as boiling without smearing
            // the cloud renderer's temporal reprojection (45 m/s did).
            float3 Qh = Pp - Up * (15.0 * HzTime) + float(Hi) * 731.0;
            // Cauliflower outline: two octaves of lobes push the surface in and out, the big ones
            // about half the column's radius, the small ones a few hundred metres.
            float N1 = Fn.Pv(ShapeTex, ShapeTexSampler, Qh / (0.5 * Rc + 500.0), 128.0, 16.0, 8.0).r;
            float N1b = Fn.Pv(ShapeTex, ShapeTexSampler, Qh / 900.0 + 0.53, 128.0, 16.0, 8.0).r;
            float Col = 1.0 - smoothstep(0.55 * Rc, Rc, Dl + (0.5 - N1) * 0.7 * Rc + (0.5 - N1b) * 600.0);
            float Umb = 0.0;
            if (InUmb)
            {
                float N2 = Fn.Pv(ShapeTex, ShapeTexSampler, Qh / (0.2 * HB.z) + 0.31, 128.0, 16.0, 8.0).r;
                float Du = Du0 + (0.5 - N2) * 0.45 * HB.z + (0.5 - N1b) * 1500.0;
                float Th = 0.14 * Full * (1.0 - 0.65 * saturate(Du / HB.z)) * (0.7 + 0.6 * N2);
                Umb = (1.0 - smoothstep(0.6 * HB.z, HB.z, Du)) * (1.0 - smoothstep(0.3 * Th, Th, abs(Hgt - Hc)));
            }
            float Bil = saturate((max(Col, Umb) - 0.12) / 0.5);
            if (Bil <= 0.0)
            {
                continue;
            }
            Dens = Bil;
            if (Bil < 0.97) // the solid core needs no erosion detail
            {
                float3 Dt = Fn.Pv(DetailTex, DetailTexSampler, Qh / 380.0, 64.0, 8.0, 8.0).rgb;
                float Fb = Dt.r * 0.625 + Dt.g * 0.25 + Dt.b * 0.125;
                Dens = saturate((Bil - Fb * 0.4) / 0.6);
            }
            if (Cryo)
            {
                Dens *= lerp(1.0, 0.55, T01); // the jet thins as it rises and spreads
            }
            else
            {
                Alb = lerp(Alb, float3(0.88, 0.88, 0.88), 0.6 * T01); // steam condenses higher up
            }
            // Lava light: the underside of the column is lit from below over its lowest ~1-2 km (as in
            // night photographs: it is what is seen over the horizon); the crater fountain (inside
            // the vent radius, lowest ~100 m) is ~30x brighter.
            float Hp = max(Hgt, 0.0);
            Glow = HC.w * (0.6 * exp(-Hp / 1200.0) + 30.0 * exp(-Hp / 90.0) * (1.0 - smoothstep(0.0, HB.y, Dl)));
        }
        else if (HA.w < 3.5)
        {
            // Haboob: the dust wall at the leading edge of an outflow disc, drifting along its heading.
            float Hh = HB.x;
            if (Hgt > Hh * 1.4)
            {
                continue;
            }
            float Dist = acos(clamp(dot(Dir, Up), -1.0, 1.0)) * BaseR;
            float X0 = HB.y - Dist;
            if (X0 < -2000.0)
            {
                continue;
            }
            float3 Away = Dir - Up * dot(Dir, Up);
            float Ahead = dot(Away / max(length(Away), 1e-6), HC.xyz);
            // The noise rides with the storm and churns upward in the head.
            float3 Qw = Pp - HC.xyz * (HD.a * HzTime) - Dir * (10.0 * HzTime) + float(Hi) * 517.0;
            // Ragged front (lobes a few km across push ahead or lag), needed only near the edge.
            float X = X0;
            if (X0 < 3500.0)
            {
                X += (Fn.Pv(ShapeTex, ShapeTexSampler, Qw / 7000.0 + 0.41, 128.0, 16.0, 8.0).r - 0.5) * 3000.0;
                if (X < -300.0)
                {
                    continue;
                }
            }
            float Front = smoothstep(-300.0, 250.0, X);
            // The trailing half thins toward the back (as the pure model's 0.4 R fade).
            float Body = 1.0 - saturate(-Ahead) * smoothstep(0.4 * HB.y, HB.y, Dist);
            // The gust-front head is tallest just behind the edge, lower farther back and on the flanks.
            float Head = lerp(0.45, 1.0, smoothstep(-0.3, 0.7, Ahead)) * lerp(1.0, 0.4, smoothstep(2000.0, 14000.0, X));
            if (Hgt > Hh * Head * 1.3)
            {
                continue;
            }
            float Hl = Hh * Head * (0.7 + 0.6 * Fn.Pv(ShapeTex, ShapeTexSampler, Qw / 2500.0 + 0.77, 128.0, 16.0, 8.0).r);
            float Vert = 1.0 - smoothstep(0.5 * Hl, Hl, Hgt);
            float S0 = Front * Body * Vert * lerp(1.0, 0.55, saturate(Hgt / max(Hl, 1.0)));
            if (S0 <= 0.001)
            {
                continue;
            }
            float Big = Fn.Pv(ShapeTex, ShapeTexSampler, Qw / 1700.0 + 0.13, 128.0, 16.0, 8.0).r;
            float Bil = saturate((S0 * (0.5 + 0.5 * Big) - 0.18) / 0.55);
            if (Bil <= 0.0)
            {
                continue;
            }
            Dens = Bil;
            if (Bil < 0.97)
            {
                float3 Dt = Fn.Pv(DetailTex, DetailTexSampler, Qw / 430.0, 64.0, 8.0, 8.0).rgb;
                float Fb = Dt.r * 0.625 + Dt.g * 0.25 + Dt.b * 0.125;
                Dens = saturate((Bil - Fb * 0.3) / 0.7);
            }
        }
        else
        {
            // Superstorm on a gas giant: spiral rain bands and a towering eyewall rising through the
            // deck, with a clear eye (the deck's own cloud thins there). Rigid rotation of the pattern.
            float Dist = acos(clamp(dot(Dir, Up), -1.0, 1.0)) * BaseR;
            float Rn = Dist / max(HB.y, 1.0);
            if (Rn > 1.1)
            {
                continue;
            }
            float Eye = 1.0 - smoothstep(0.7 * HB.x, 1.1 * HB.x, Dist);
            HzClear *= lerp(1.0, 0.12, Eye * HC.w);
            float3 Ref = abs(Up.z) < 0.9 ? float3(0.0, 0.0, 1.0) : float3(1.0, 0.0, 0.0);
            float3 E1 = normalize(cross(Ref, Up));
            float3 E2 = cross(Up, E1);
            float3 Away = Dir - Up * dot(Dir, Up);
            float Theta = atan2(dot(Away, E2), dot(Away, E1));
            // Three log-spiral rain bands, narrow and bright between wide dark moats (two broad
            // half-and-half arms blended into a uniform grey disc, Kanpeki round 6; previewed offline).
            float Phase = 3.0 * (Theta - HB.z * HzTime) + 7.0 * log(max(Rn, 0.02));
            float Arms = smoothstep(0.35, 0.9, 0.5 + 0.5 * cos(Phase)) * (1.0 - smoothstep(0.75, 1.05, Rn)) * smoothstep(0.08, 0.2, Rn);
            float Wall = exp(-pow((Dist - 1.35 * HB.x) / (0.45 * HB.x), 2.0));
            float Tower = max(0.75 * Arms, Wall) * HC.w;
            // Between the arms subsidence clears the upper deck (as the moats between a hurricane's
            // rain bands): seen from above the arms then stand as bright ridges over a darker, lower
            // floor. Round 4 had the whole deck at full height, so the towers merged into it.
            float Gap = (1.0 - max(Arms, Wall)) * smoothstep(0.1, 0.25, Rn) * (1.0 - smoothstep(0.8, 1.05, Rn));
            HzClear *= lerp(1.0, 0.15, Gap * HC.w * smoothstep(0.3, 0.5, H));
            // From above, density changes inside an already opaque deck do not show (Kanpeki round 5:
            // a flat grey oval). What reads is the cloud-top albedo, as in orbital imagery of real
            // storms: fresh ammonia ice in the arms and eyewall bright, the subsiding moats and the
            // deep eye dark. It tints the deck itself, so it shows as far as the deck is drawn.
            float In = (1.0 - smoothstep(0.8, 1.05, Rn)) * HC.w;
            float3 Band = lerp(float3(0.5, 0.44, 0.38), float3(1.15, 1.15, 1.17), max(Arms, Wall));
            HzDeck *= lerp(1.0.xxx, Band * lerp(1.0, 0.25, Eye), In);
            // Towers reach the top of the deck layer; bands between them stay lower.
            float TopH = lerp(0.45, 1.0, Tower);
            float Vert = (1.0 - smoothstep(TopH - 0.12, TopH, H)) * smoothstep(0.0, 0.08, H);
            if (Tower * Vert <= 0.01)
            {
                continue;
            }
            float Big = Fn.Pv(ShapeTex, ShapeTexSampler, (Pp + Wind.xyz) / 4000.0 + 0.19, 128.0, 16.0, 8.0).r;
            Dens = saturate((Tower * Vert * (0.45 + 0.55 * Big) - 0.15) / 0.5);
        }
        float Ex = Dens * HB.w;
        HzExt += Ex;
        if (HA.w > 3.5)
        {
            HzStormExt += Ex;
        }
        else
        {
            HzAlb += Ex * saturate(Alb);
        }
        HzEmi += Ex * Glow * float3(1.0, 0.36, 0.09);
    }
}

// Weather atlas by direction: mirror of AV::Render::Weather::Atlas (FaceSize 128, gutter 1).
static const float3 FN[6] = {float3(1, 0, 0), float3(-1, 0, 0), float3(0, 1, 0), float3(0, -1, 0), float3(0, 0, 1), float3(0, 0, -1)};
static const float3 FA[6] = {float3(0, 1, 0), float3(0, -1, 0), float3(-1, 0, 0), float3(1, 0, 0), float3(0, 1, 0), float3(0, 1, 0)};
static const float3 FB[6] = {float3(0, 0, 1), float3(0, 0, 1), float3(0, 0, 1), float3(0, 0, 1), float3(-1, 0, 0), float3(1, 0, 0)};
// Gas giants: the deck takes the colours of the same cloud-top map the orbital impostor shows
// (UAVGasGiantLookSubsystem), so the hand-off from orbit keeps its belts and storms.
// GasLook: x = amount (0 on rocky worlds), y = 1 / brightest zone albedo (zones read white),
// z = saturation kept.
// w = deep-haze blend (UAVAtmosphereSubsystem): inside the decks the haze replaces the deck near the camera.
float4 TintG = Tint;
if (GasLook.x > 0.0)
{
    float2 GUv = float2((atan2(Dir.y, Dir.x) + 3.14159265) / 6.2831853, (1.5707963 - asin(clamp(Dir.z, -1.0, 1.0))) / 3.14159265);
    float3 Band = GasMap.SampleLevel(GasMapSampler, GUv, 1.0).rgb;
    // Multiple scattering inside a deep deck multiplies the albedo many times over and so
    // amplifies its chroma: feed it a desaturated colour (GasLook.z) or the near deck reads
    // rust-orange against the paler impostor beyond it (Kanpeki, PR 26 round 2).
    float3 BandC = saturate(Band * GasLook.y);
    float BandL = dot(BandC, float3(0.2126, 0.7152, 0.0722));
    BandC = lerp(BandL.xxx, BandC, GasLook.z);
    TintG.rgb = lerp(Tint.rgb, BandC, GasLook.x);
}
float3 CloudAlb = TintG.rgb;
Extinction = 0;
Emissive = 0;
[loop] for (int Once = 0; Once < 1; ++Once)
{
    float3 Ad = abs(Dir);
    int F = (Ad.x >= Ad.y && Ad.x >= Ad.z) ? (Dir.x >= 0.0 ? 0 : 1) : ((Ad.y >= Ad.z) ? (Dir.y >= 0.0 ? 2 : 3) : (Dir.z >= 0.0 ? 4 : 5));
    float Inv = 1.0 / dot(Dir, FN[F]);
    float Wc = atan(dot(Dir, FA[F]) * Inv) * (4.0 / 3.14159265);
    float Vc = atan(dot(Dir, FB[F]) * Inv) * (4.0 / 3.14159265);
    const float FS = 128.0;
    const float ST = 130.0;
    float2 Px = float2(float(F % 3) * ST + 1.0 + (Wc + 1.0) * 0.5 * FS, float(F / 3) * ST + 1.0 + (Vc + 1.0) * 0.5 * FS);
    float4 Wx = WeatherTex.SampleLevel(WeatherTexSampler, Px / float2(3.0 * ST, 2.0 * ST), 0);
    float Cover = saturate(Wx.r + Layer.z);
    // A gas giant's deck is unbroken from above (gaps showed as dark blotches against the impostor).
    Cover = max(Cover, GasLook.x);
    float Conv = Wx.g;
    float Rain = Wx.b;

    float3 Q = Pp + Wind.xyz;
    Extinction = 0;
    Emissive = 0;

    // Below the cloud base (the traced layer reaches sea level on worlds that rain): grey rain shafts
    // under raining cells, streaked along local up and thinning toward the ground.
    if (Hr < 0.0)
    {
        float ShaftAmt = smoothstep(0.08, 0.35, Rain) * smoothstep(0.55, 0.75, Cover);
        if (ShaftAmt <= 0.0)
        {
            CloudAlb = TintG.rgb;
            break;
        }
        float Below = -Hr * Layer.y;
        // Curtains: a few rain cores per storm, each 1-2 km wide. Looking across a 20 km storm the
        // line of sight crosses many cores, so they must be sparse (~5% of the raining area) or they
        // merge into one grey band (Kanpeki, rounds 4-5). A coarse cell mask picks the cores, a finer
        // field gives each one ragged edges, both stretched ~10x along local up.
        float3 Qs = Q - Dir * dot(Q, Dir) * 0.9;
        float Cell = Fn.Pv(ShapeTex, ShapeTexSampler, Qs / 9000.0 + 0.23, 128.0, 16.0, 8.0).r;
        float Rag = Fn.Pv(ShapeTex, ShapeTexSampler, Qs / 2400.0 + 0.61, 128.0, 16.0, 8.0).r;
        // Soft edges: wide ramps on both fields (narrow ramps cut rectangular slabs, Kanpeki round 8).
        float Curtain = smoothstep(0.52, 0.86, Cell) * smoothstep(0.2, 0.7, Rag);
        Curtain *= Curtain;                                      // thin, wispy margins; dense cores
        float Fade = lerp(1.0, 0.5, saturate(Below / max(Layer.x, 1.0)));
        // Top: the curtain grows out of the base over ~500 m instead of starting at a flat line.
        float Top = smoothstep(0.0, 500.0, Below + 250.0 * (Rag - 0.5));
        Extinction = ShaftAmt * Curtain * 0.3 * Fade * (0.35 + 0.65 * Top) * Layer.w;
        // Under the deck the sun is shadowed by the cloud above; rain scatters the diffuse daylight.
        // RainGlow is that luminance, emitted in proportion to extinction and faded in below the base,
        // kept to mid grey so curtains stay darker than the cloud base (round 8 read near-white).
        Emissive = Extinction * RainGlow * Top * float3(0.5, 0.52, 0.56);
        CloudAlb = float3(0.55, 0.57, 0.6) * TintG.rgb;
        break;
    }
    // Far field: a 12.8 km tile repeated across a planet reads as a grid of dots from orbit
    // (Kanpeki, 487 km). Past ~30 km the shape blends toward a 51.2 km octave, detail erosion fades
    // out, and the coverage edge softens, so distant cloud fields are broad soft shapes.
    float Dist = length(WP - Cam) * 0.01;
    float Far = saturate((Dist - 30000.0) / 150000.0);
    float Top = lerp(0.18, 1.0, Conv * lerp(Conv, 1.0, GasLook.x)); // low stratus (Conv 0) to full-height cumulonimbus (Conv 1)
    float Base;
    [branch] if (GasLook.x > 0.5)
    {
        // Gas giant: an unbroken deck of broad billows.
        float Shape = Fn.Pv(ShapeTex, ShapeTexSampler, Q / 12800.0, 128.0, 16.0, 8.0).r;
        float ShapeFar = Fn.Pv(ShapeTex, ShapeTexSampler, Q / 51200.0 + 0.37, 128.0, 16.0, 8.0).r;
        Shape = lerp(Shape, ShapeFar * 0.7 + Shape * 0.3, Far);
        // No base to see: the deck thins into the haze below over its lowest ~6 km (0.3 of the layer),
        // where UAVAtmosphereSubsystem's deep haze takes over, instead of a cloud wall at the datum.
        float Profile = smoothstep(0.0, 0.3, H - 0.02 * Conv) * saturate((Top - H) / (0.35 * Top));
        Base = saturate((Shape * Profile - (1.0 - Cover)) / max(Cover * lerp(1.0, 1.6, Far), 0.05));
        // Inside the deck (GasLook.w, the deep-haze blend) the march near the camera is dark and grainy
        // (Kanpeki, 5 km up): the haze fog is the medium there, the deck's structure shows from ~12 km out.
        Base *= lerp(1.0, smoothstep(1500.0, 12000.0, Dist), GasLook.w);
    }
    else
    {
        if (H > Top + 0.02 || Cover < 0.02)
        {
            break;
        }
        // Where clouds stand: noise read on the sphere of the cloud base, so a whole column shares one
        // strength M. Air rises in columns and condenses at one level: flat bases, and the strongest
        // columns grow the highest domes. (Thresholding a 3D noise alone gave floating potatoes.)
        float3 Qb = Dir * (Centre.w * 0.01 + Layer.x) + Wind.xyz;
        float P1 = Fn.Pv(ShapeTex, ShapeTexSampler, Qb / 12800.0, 128.0, 16.0, 8.0).r;
        float P0 = Fn.Pv(ShapeTex, ShapeTexSampler, Qb / 51200.0 + 0.37, 128.0, 16.0, 8.0).r;
        float Place = lerp(P1 * 0.72 + P0 * 0.28, P0 * 0.7 + P1 * 0.3, Far);
        // Divided by at least 0.5, or a small cover makes every rim a cliff: tall blocks in fair weather.
        float M = (Place - (1.0 - Cover)) / max(Cover, 0.5);
        // Only a first sieve: the bent lookup below can reach into a neighbouring column's cloud, and cutting at 0
        // here would slice those parts off along straight upright walls.
        if (M <= -0.12 * (1.0 - Far))
        {
            break;
        }
        // The strength read a little aside, by an amount that changes with height, so that sides lean, bulge
        // and overhang. One value for the whole column gave clouds with walls, like blocks (Kanpeki).
        // (Hr is a share of the layer, not metres: read as metres, the lean stayed under 5 m and never showed. A small
        // cloud at spawn was a rounded square, taken for a square sun.) The finer bend, up to 125 m each way at any
        // height, breaks up small clouds, only a few 100 m cells of the shape noise across.
        [branch] if (Far < 1.0)
        {
            float3 Lean = Fn.Pv(DetailTex, DetailTexSampler, Q / 6400.0 + 0.41, 64.0, 8.0, 8.0).rgb - 0.5;
            // 3.2 km tile, not the 1.6 km one of the erosion: that turns within one ray step and doubled the grain seen
            // from inside the layer (Kanpeki, 2 km up).
            float3 Kink = Fn.Pv(DetailTex, DetailTexSampler, Q / 3200.0 + 0.73, 64.0, 8.0, 8.0).rgb - 0.5;
            float3 Bend = Lean * 800.0 * saturate(Hr * Layer.y / 600.0) + Kink * 250.0;
            float P2 = Fn.Pv(ShapeTex, ShapeTexSampler, (Qb + Bend) / 12800.0, 128.0, 16.0, 8.0).r;
            M = lerp(M, (P2 * 0.72 + P0 * 0.28 - (1.0 - Cover)) / max(Cover, 0.5), 1.0 - Far);
        }
        if (M <= 0.0)
        {
            break;
        }
        float Dome = Top * saturate(0.10 + 1.7 * M);          // height of this column's top
        float X = H / max(Dome, 0.01);
        if (X >= 1.0)
        {
            break;
        }
        // The body narrows upward; the base is cut off within ~120 m.
        float Body = saturate(M * 5.0) * (1.0 - X * X) * saturate(Hr * Layer.y / 120.0);
        // Thunderheads spread into an anvil under the top of the layer.
        Body = max(Body, saturate((Conv - 0.75) * 4.0) * saturate(M * 4.0) * smoothstep(Top - 0.25, Top - 0.06, H) * saturate((Top - H) / 0.05));
        // Billows a few hundred metres across carve the body (51.2 km / 19: the wind offset wraps there).
        float Lump = Fn.Pv(ShapeTex, ShapeTexSampler, Q * (19.0 / 51200.0) + 0.17, 128.0, 16.0, 8.0).r;
        Lump = lerp(Lump, 0.55, Far);
        Base = saturate((Body - (1.0 - Lump) * 0.72) / 0.8);
    }
    if (Base <= 0.0)
    {
        break;
    }
    // Erosion, in two sizes: lobes of 50-400 m, and near the eye 10-80 m, so an edge keeps its
    // detail however close it is. It eats the thin rim and leaves the core: wisps at the base, cauliflower above.
    float D = Base;
    float Fine = saturate(1.5 - Dist / 4000.0);
    [branch] if (Far < 1.0)
    {
        float3 Dn = Fn.Pv(DetailTex, DetailTexSampler, Q / 1600.0, 64.0, 8.0, 8.0).rgb;
        float Fbm = Dn.r * 0.55 + Dn.g * 0.29 + Dn.b * 0.16;
        [branch] if (Fine > 0.0)
        {
            float3 Df = Fn.Pv(DetailTex, DetailTexSampler, Q / 320.0 + 0.29, 64.0, 8.0, 8.0).rgb;
            Fbm = lerp(Fbm, Fbm * 0.72 + (Df.r * 0.5 + Df.g * 0.3 + Df.b * 0.2) * 0.28, Fine * 0.5);
        }
        float Billow = saturate(Hr * Layer.y / 400.0);
        float Ero = lerp(Fbm, 1.0 - Fbm, Billow) * lerp(lerp(0.6, 0.74, saturate(1.5 - Dist / 12000.0)), 0.68, GasLook.x) * (1.0 - Far) * (1.0 - GasLook.x * 0.4);
        // Only the rim: eaten into the body, it opened pinholes that showed the sky as blue grain (Kanpeki).
        Ero *= lerp(lerp(1.0, 0.25, smoothstep(0.35, 0.8, Base)), 1.0, GasLook.x);
        D = saturate((Base - Ero) / (1.0 - Ero) * lerp(1.0, 2.2, GasLook.x)); // soft enough for the ray steps (100-250 m): harder rims came out as grain (1.5 still did, 2 km up)
    }
    // Thin at the rim and near the base, dense in the core and the towers.
    D *= lerp(lerp(0.2, 0.35, GasLook.x), 1.0, D) * lerp(lerp(0.55, 1.0, saturate(Hr * Layer.y / 900.0)), 1.0, GasLook.x);
    D *= lerp(0.8, 1.2, Conv) * (1.0 + 0.2 * Rain); // rain clouds are denser, so darker underneath
    // A full overcast deck is many kilometres deep; at full density it went near-black at noon on
    // Kanpeki. Real overcast still passes ~10-30% of daylight, so thin solid decks.
    D *= lerp(1.0, 0.45, smoothstep(0.8, 1.0, Cover));
    Extinction = D * Layer.w;
    // Flash is a luminance (AVRender: a fraction of the sun's illuminance). Emission scales with the
    // extinction, so a thick cloud glows at about that luminance; without it emission integrated over
    // kilometres of cloud and lit the whole scene like day through the real-time sky light (Kanpeki).
    Emissive = Flash * D * Layer.w * smoothstep(0.3, 0.7, Conv) * float3(0.8, 0.85, 1.0);
    CloudAlb = saturate(TintG.rgb * HzDeck) * lerp(0.97, 0.85, Rain);
}
// Clouds and disaster volumes share the sample: extinctions add, albedo is extinction-weighted.
Extinction *= HzClear;
Emissive *= HzClear;
if (HzExt > 0.0)
{
    float CloudE = Extinction.x;
    CloudAlb = (CloudAlb * CloudE + HzAlb + HzStormExt * saturate(TintG.rgb * 1.15)) / max(CloudE + HzExt, 1e-6);
    Extinction += HzExt;
    Emissive += HzEmi;
    // AV.Hazards.DebugPaint: the volumes opaque and flat magenta (no scattering), so a screenshot
    // shows exactly which pixels they cover.
    if (HzDebug > 0.0)
    {
        Extinction += HzExt * 50.0;
        Emissive = (Extinction.x) * HzDebug * float3(1.0, 0.0, 1.0);
        CloudAlb = 0.0;
    }
}
return CloudAlb;
"""


def build_clouds(mpc, shape, detail, default_weather):
    mat = fresh_material("M_AVClouds")
    # Blend mode first: a volume-domain material with the default opaque blend fails validation
    # ("Volume materials must use Additive blend") the moment the domain is set (Kanpeki, PR 26).
    mat.set_editor_property("blend_mode", unreal.BlendMode.BLEND_ADDITIVE)
    mat.set_editor_property("material_domain", unreal.MaterialDomain.MD_VOLUME)
    try_set(mat, "used_with_volumetric_cloud", True)

    wp = node(mat, unreal.MaterialExpressionWorldPosition, -1500, -300)
    cam = node(mat, unreal.MaterialExpressionCameraPositionWS, -1500, -450)
    centre = av_mpc.collection_param(MEL, mat, mpc, "PlanetCentre", -1500, -150)
    layer = av_mpc.collection_param(MEL, mat, mpc, "CloudLayer", -1500, 0)
    wind = av_mpc.collection_param(MEL, mat, mpc, "CloudWind", -1500, 150)
    tint = av_mpc.collection_param(MEL, mat, mpc, "CloudTint", -1500, 300)
    flash = av_mpc.collection_param(MEL, mat, mpc, "Lightning", -1500, 450)
    glow = av_mpc.collection_param(MEL, mat, mpc, "RainGlow", -1500, 525)
    hzdebug = av_mpc.collection_param(MEL, mat, mpc, "HzDebug", -1800, 650)
    gaslook = av_mpc.collection_param(MEL, mat, mpc, "GasLook", -1500, 1200)
    gasmap = node(mat, unreal.MaterialExpressionTextureObjectParameter, -1500, 1300, parameter_name="GasMap",
                  sampler_type=unreal.MaterialSamplerType.SAMPLERTYPE_COLOR)
    white = unreal.load_asset("/Engine/EngineResources/WhiteSquareTexture")
    if white:
        try_set(gasmap, "texture", white)
    weather = node(mat, unreal.MaterialExpressionTextureObjectParameter, -1500, 600, parameter_name="WeatherMap",
                   texture=default_weather, sampler_type=unreal.MaterialSamplerType.SAMPLERTYPE_LINEAR_COLOR)
    shp = node(mat, unreal.MaterialExpressionTextureObject, -1500, 800, texture=shape,
               sampler_type=unreal.MaterialSamplerType.SAMPLERTYPE_LINEAR_GRAYSCALE)
    det = node(mat, unreal.MaterialExpressionTextureObject, -1500, 1000, texture=detail,
               sampler_type=unreal.MaterialSamplerType.SAMPLERTYPE_LINEAR_COLOR)

    # Disaster volumes (eruption columns, cryo plumes, haboob walls) from AVRender, and time for their churn.
    time = node(mat, unreal.MaterialExpressionTime, -1500, 1450)
    hz = [av_mpc.collection_param(MEL, mat, mpc, "HzVol%d" % i, -1800, -600 + 75 * i) for i in range(16)]
    hz_names = ["Hz%d" % i for i in range(16)]
    c = custom(mat, -900, 200, "AV clouds on a sphere (weather atlas + Perlin-Worley) + disaster volumes", CLOUD_HLSL,
               ["WP", "Cam", "Centre", "Layer", "Wind", "Tint", "Flash", "RainGlow", "WeatherTex", "ShapeTex", "DetailTex", "GasLook", "GasMap", "HzTime", "HzDebug"]
               + hz_names, F3,
               [("Extinction", F3), ("Emissive", F3)])
    for n, src in (("WP", wp), ("Cam", cam), ("Centre", centre), ("Layer", layer), ("Wind", wind), ("Tint", tint), ("Flash", flash), ("RainGlow", glow),
                   ("WeatherTex", weather), ("ShapeTex", shp), ("DetailTex", det), ("GasLook", gaslook), ("GasMap", gasmap), ("HzTime", time), ("HzDebug", hzdebug)):
        link(src, "", c, n)
    for n, src in zip(hz_names, hz):
        link(src, "", c, n)
    to_prop(c, "", unreal.MaterialProperty.MP_BASE_COLOR)
    to_prop(c, "Extinction", unreal.MaterialProperty.MP_SUBSURFACE_COLOR)
    to_prop(c, "Emissive", unreal.MaterialProperty.MP_EMISSIVE_COLOR)
    # Multiple scattering approximation: without it thick clouds render dark grey (blotchy dark
    # patches from orbit on Kanpeki). One extra octave keeps the cost moderate.
    try:
        adv = node(mat, unreal.MaterialExpressionVolumetricAdvancedMaterialOutput, -300, 600)
        for prop, val in (("multi_scattering_approximation_octave_count", 1),
                          ("const_multi_scattering_contribution", 0.6),
                          ("const_multi_scattering_occlusion", 0.45),
                          ("const_multi_scattering_eccentricity", 0.6),
                          # Two lobes: a bright rim towards the sun, and enough light thrown back
                          # that sunlit clouds opposite the sun stay white.
                          ("const_phase_g", 0.6),
                          ("const_phase_g2", -0.25),
                          ("const_phase_blend", 0.4),
                          # Light off the ground lifts the flat bases.
                          ("ground_contribution", True)):
            try_set(adv, prop, val)
    except Exception as e:
        warn("no VolumetricAdvancedMaterialOutput (%s): clouds without multiple scattering" % e)
    finish(mat)


# --------------------------------------------------------------------------------------------
# Stars
# --------------------------------------------------------------------------------------------

STARS_HLSL = r"""
struct AVStarFns
{
    uint Hash(int3 C)
    {
        uint3 U = uint3(C + 65536);
        uint H = U.x * 73856093u ^ U.y * 19349663u ^ U.z * 83492791u;
        H = H * 747796405u + 2891336453u;
        H = ((H >> ((H >> 28u) + 4u)) ^ H) * 277803737u;
        return (H >> 22u) ^ H;
    }
    float Unit(uint H) { return float(H & 0xFFFFu) / 65535.0; }
};
AVStarFns Fn;

// Post-process after tonemapping: Scene is the final display colour. Stars only on sky pixels
// (nothing opaque within 10,000 km: trees, terrain and the planet from orbit all hide them) and
// only where the sky is dark (twilight and moonlit clouds hide them too).
float Lum = dot(Scene.rgb, float3(0.2126, 0.7152, 0.0722));
float Mask = (SceneD > 1.0e9 ? 1.0 : 0.0) * saturate(1.0 - Lum * 5.0);
if (Mask <= 0.0 || Star.x <= 0.0)
{
    return Scene.rgb;
}
float3 V = normalize(View);
float3 S = normalize(V.x * FX.xyz + V.y * FY.xyz + V.z * FZ.xyz); // System axes: fixed in space
float3 Up = normalize(Cam - Centre.xyz);
float CosZ = dot(V, Up);

float3 Colour = 0.0;
[unroll] for (int L = 0; L < 2; ++L)
{
    float K = L == 0 ? 140.0 : 360.0;
    float3 G = S * K;
    float3 C = floor(G);
    uint H = Fn.Hash(int3(C) + L * 7919);
    float3 Off = float3(Fn.Unit(H), Fn.Unit(H * 1664525u + 1013904223u), Fn.Unit(H * 22695477u + 1u));
    float Mag = pow(Fn.Unit(H * 134775813u + 7u), L == 0 ? 14.0 : 24.0);
    float Px = max(length(fwidth(G)), 1e-4);
    float Dd = length(G - C - Off);
    float Spot = saturate(1.0 - Dd / (1.3 * Px));
    float Tmp = Fn.Unit(H * 2891336453u + 3u);
    Colour += lerp(float3(1.0, 0.8, 0.62), float3(0.75, 0.84, 1.0), Tmp) * Mag * Spot;
}
float3 Ng = normalize(float3(0.3, -0.5, 0.81));
float Band = exp(-pow(dot(S, Ng), 2.0) / 0.015) * (0.6 + 0.4 * sin(dot(S, float3(7.0, 3.0, 5.0)) * 3.0));
float Airmass = 1.0 / max(CosZ + 0.03, 0.03);
float Ext = exp(-0.25 * Star.z * Airmass) * (1.0 - 0.95 * Star.w);
float3 Add = (Colour * 1.3 + float3(0.10, 0.11, 0.14) * Band * 0.25) * Star.x * Star.y * Ext * Mask;
return Scene.rgb + Add;
"""


def build_stars(mpc):
    mat = fresh_material("M_AVStars")
    mat.set_editor_property("material_domain", unreal.MaterialDomain.MD_POST_PROCESS)
    try_set(mat, "blendable_location", unreal.BlendableLocation.BL_SCENE_COLOR_AFTER_TONEMAPPING)
    scene = node(mat, unreal.MaterialExpressionSceneTexture, -1300, -350,
                 scene_texture_id=unreal.SceneTextureId.PPI_POST_PROCESS_INPUT0)
    depth = node(mat, unreal.MaterialExpressionSceneTexture, -1300, -200,
                 scene_texture_id=unreal.SceneTextureId.PPI_SCENE_DEPTH)
    camv = node(mat, unreal.MaterialExpressionCameraVectorWS, -1300, -50)
    view = node(mat, unreal.MaterialExpressionMultiply, -1100, -50)
    link(camv, "", view, "A")
    try_set(view, "const_b", -1.0)  # CameraVector points toward the camera; we want the view ray
    cam = node(mat, unreal.MaterialExpressionCameraPositionWS, -1300, 50)
    ins = {"Scene": (scene, "Color"), "SceneD": (depth, "Color"), "View": (view, ""), "Cam": (cam, "")}
    y = 150
    for n, p in (("Centre", "PlanetCentre"), ("FX", "FrameToSystemX"), ("FY", "FrameToSystemY"),
                 ("FZ", "FrameToSystemZ"), ("Star", "StarParams")):
        ins[n] = (av_mpc.collection_param(MEL, mat, mpc, p, -1300, y), "")
        y += 150
    c = custom(mat, -700, 100, "AV star field (post-process, System frame)", STARS_HLSL, list(ins.keys()), F3)
    for n, (src, out) in ins.items():
        link(src, out, c, n)
    to_prop(c, "", unreal.MaterialProperty.MP_EMISSIVE_COLOR)
    finish(mat)


# --------------------------------------------------------------------------------------------
# Precipitation
# --------------------------------------------------------------------------------------------

PRECIP_HLSL = r"""
struct AVPrecipFns
{
    uint Hash(int2 C)
    {
        uint2 U = uint2(C + 65536);
        uint H = U.x * 73856093u ^ U.y * 19349663u;
        H = H * 747796405u + 2891336453u;
        H = ((H >> ((H >> 28u) + 4u)) ^ H) * 277803737u;
        return (H >> 22u) ^ H;
    }
    float Unit(uint H) { return float(H & 0xFFFFu) / 65535.0; }
    float Noise(float2 P)
    {
        float2 I = floor(P), F = frac(P);
        float2 U = F * F * (3.0 - 2.0 * F);
        int2 Ii = int2(I);
        uint Ha = Hash(Ii), Hb = Hash(Ii + int2(1, 0)), Hc = Hash(Ii + int2(0, 1)), Hd = Hash(Ii + int2(1, 1));
        float A = Unit(Ha), B = Unit(Hb), C = Unit(Hc), D = Unit(Hd);
        return lerp(lerp(A, B, U.x), lerp(C, D, U.x), U.y);
    }
};
AVPrecipFns Fn;

float2 P = UV0;                 // metres around and along the cylinder
float Ring = UV1.x;
float Scale = 1.0 + Ring * 0.9; // farther rings use bigger cells: even density on screen
float EndFade = 1.0 - smoothstep(0.55, 1.0, abs(P.y) / (1.5 * UV1.y));

// Rain: streak columns falling at their own speeds.
// Kanpeki: 8 cm columns read as huge white bars at 4 m. Drops blur to ~1-2 cm streaks.
float Cw = 0.045 * Scale;
float Col = floor(P.x / Cw);
uint Hr = Fn.Hash(int2(int(Col), int(Ring) * 977));
float H1 = Fn.Unit(Hr), H2 = Fn.Unit(Hr * 1664525u + 1013904223u);
float Len = (0.25 + 0.35 * H2) * Scale;
float Vv = P.y + T * Fall * (0.85 + 0.3 * H1) + H1 * 37.0;
float Fy = frac(Vv / (Len * 3.0));
float Streak = smoothstep(0.0, 0.04, Fy) * (1.0 - smoothstep(0.24, 0.33, Fy));
Streak *= 1.0 - smoothstep(0.05, 0.16, abs(frac(P.x / Cw) - 0.5) * 2.0);
float RainA = Streak * step(H2, saturate(Rain * 1.3)) * 0.22;

// Snow: flakes in cells, drifting and wobbling. Two sizes at once: a few big clusters, many small flakes.
float SnowA = 0.0;
[loop] for (int Sl = 0; Sl < 2; ++Sl)
{
    float Cs = (Sl == 0 ? 0.24 : 0.11) * Scale;
    float Slow = Sl == 0 ? 1.0 : 0.8;               // small flakes fall slower
    float2 Qs = float2(P.x + T * Wind * 0.6 + sin(T * 1.3 + P.y * 0.7 + Sl * 2.0) * 0.15 * Scale, P.y + T * Fall * Slow);
    float2 Cc = floor(Qs / Cs);
    float2 Fq = frac(Qs / Cs);
    uint Hs = Fn.Hash(int2(Cc) + int2(Sl * 7919, int(Ring) * 4099));
    float2 Off = 0.2 + 0.6 * float2(Fn.Unit(Hs), Fn.Unit(Hs * 22695477u + 1u));
    float Sz = 0.035 + 0.05 * Fn.Unit(Hs * 134775813u + 7u);
    float Flake = 1.0 - smoothstep(Sz * 0.35, Sz, length(Fq - Off));
    SnowA = max(SnowA, Flake * step(Fn.Unit(Hs * 2891336453u), saturate(Snow * 1.2)) * 0.85);
}

// Dust: sheets of noise blown across.
float2 Qd = float2(P.x + T * max(Wind, 3.0), P.y * 1.6) / (5.0 * Scale);
float N = Fn.Noise(Qd) * 0.65 + Fn.Noise(Qd * 2.7 + 13.0) * 0.35;
float DustA = Dust * saturate(0.25 + 0.75 * N) * 0.55;

Opacity = saturate(RainA + SnowA + DustA) * EndFade;
float Wt = max(RainA + SnowA + DustA, 1e-4);
// How softly the cylinder meets what is behind it (cm). Drops and flakes are separate, 60 cm is enough.
// Dust is a closed sheet: with 60 cm each cylinder cut the ground in a visible ring around the player
// (Kanpeki, PR 48: a "dark disc" on the salt pans). Over its own radius the haze builds up evenly.
FadeCm = lerp(60.0, 100.0 * UV1.y, DustA / Wt);
float3 Alb = (float3(0.36, 0.38, 0.41) * RainA + float3(0.95, 0.96, 0.98) * SnowA + DustC.rgb * DustA) / Wt;
// Skylight: the translucency lighting volume misses most of the sky's light near the camera, so
// under a storm deck snow read as black blobs against a grey sky (Kanpeki, round 2). A particle is
// lit from the whole sky like the ground is: albedo x sky illuminance / pi, with the sky's diffuse
// illuminance taken as AmbientScale x RainGlow (RainGlow = 3% of the sun's illuminance / pi, so 4x
// is ~12%, an overcast or clear sky's diffuse share). Black at night, as it should be.
Emissive = Alb * RainGlow * AmbientScale;
// Translucency lighting ignores cloud shadows, so AVRender passes Shade (dimmer under overcast).
return Shade * Alb;
"""


def build_precipitation(mpc):
    mat = fresh_material("M_AVPrecipitation")
    mat.set_editor_property("blend_mode", unreal.BlendMode.BLEND_TRANSLUCENT)
    mat.set_editor_property("two_sided", True)
    try_set(mat, "translucency_lighting_mode", unreal.TranslucencyLightingMode.TLM_VOLUMETRIC_NON_DIRECTIONAL)
    try_set(mat, "use_translucency_vertex_fog", True)
    uv0 = node(mat, unreal.MaterialExpressionTextureCoordinate, -1300, -200, coordinate_index=0)
    uv1 = node(mat, unreal.MaterialExpressionTextureCoordinate, -1300, -80, coordinate_index=1)
    t = node(mat, unreal.MaterialExpressionTime, -1300, 40)
    ins = {"UV0": uv0, "UV1": uv1, "T": t}
    y = 160
    for n, d in (("Rain", 0.0), ("Snow", 0.0), ("Dust", 0.0), ("Fall", 9.0), ("Wind", 0.0), ("Shade", 1.0)):
        p = {"Fall": "FallSpeed", "Wind": "WindSpeed"}.get(n, n)
        ins[n] = node(mat, unreal.MaterialExpressionScalarParameter, -1300, y, parameter_name=p, default_value=d)
        y += 100
    ins["DustC"] = node(mat, unreal.MaterialExpressionVectorParameter, -1300, y, parameter_name="DustColor",
                        default_value=unreal.LinearColor(0.75, 0.55, 0.35, 1.0))
    ins["RainGlow"] = av_mpc.collection_param(MEL, mat, mpc, "RainGlow", -1300, y + 120)
    ins["AmbientScale"] = node(mat, unreal.MaterialExpressionScalarParameter, -1300, y + 220, parameter_name="AmbientScale", default_value=4.0)
    c = custom(mat, -700, 100, "AV rain / snow / dust", PRECIP_HLSL, list(ins.keys()), F3, [("Opacity", F1), ("Emissive", F3), ("FadeCm", F1)])
    for n, src in ins.items():
        link(src, "", c, n)
    fade = node(mat, unreal.MaterialExpressionDepthFade, -300, 300)
    link(c, "Opacity", fade, "Opacity")
    try_set(fade, "fade_distance_default", 60.0)
    if not any(MEL.connect_material_expressions(c, "FadeCm", fade, pin) for pin in ("FadeDistance", "Fade Distance")):
        warn("precipitation: DepthFade has no FadeDistance input; dust sheets will show as rings on the ground")
    to_prop(c, "", unreal.MaterialProperty.MP_BASE_COLOR)
    to_prop(c, "Emissive", unreal.MaterialProperty.MP_EMISSIVE_COLOR)
    to_prop(fade, "", unreal.MaterialProperty.MP_OPACITY)
    rough = node(mat, unreal.MaterialExpressionConstant, -300, 450, r=0.4)
    to_prop(rough, "", unreal.MaterialProperty.MP_ROUGHNESS)
    finish(mat)


def build_blowing_snow(mpc):
    """Snow the wind carries over the ground (UAVBlowingSnowSubsystem): bands around the camera that stand on the terrain."""
    mat = fresh_material("M_AVBlowingSnow")
    mat.set_editor_property("blend_mode", unreal.BlendMode.BLEND_TRANSLUCENT)
    mat.set_editor_property("two_sided", True)
    try_set(mat, "translucency_lighting_mode", unreal.TranslucencyLightingMode.TLM_VOLUMETRIC_NON_DIRECTIONAL)
    try_set(mat, "use_translucency_vertex_fog", True)
    uv0 = node(mat, unreal.MaterialExpressionTextureCoordinate, -1300, -200, coordinate_index=0)
    uv1 = node(mat, unreal.MaterialExpressionTextureCoordinate, -1300, -80, coordinate_index=1)
    ins = {"UV0": uv0, "UV1": uv1,
           "SnowWd": av_mpc.collection_param(MEL, mat, mpc, "SnowWind", -1300, 40),
           "SnowSt": av_mpc.collection_param(MEL, mat, mpc, "SnowStream", -1300, 140),
           "Shade": node(mat, unreal.MaterialExpressionScalarParameter, -1300, 240, parameter_name="Shade", default_value=1.0),
           "Low": node(mat, unreal.MaterialExpressionScalarParameter, -1300, 540, parameter_name="Low", default_value=1.0),
           "RainGlow": av_mpc.collection_param(MEL, mat, mpc, "RainGlow", -1300, 340),
           "AmbientScale": node(mat, unreal.MaterialExpressionScalarParameter, -1300, 440, parameter_name="AmbientScale", default_value=4.0)}
    c = custom(mat, -700, 100, "AV drifting snow", av_snow_hlsl.BLOWING_HLSL, av_snow_hlsl.BLOWING_INPUTS, F3, [("Opacity", F1), ("Emissive", F3)])
    for n in av_snow_hlsl.BLOWING_INPUTS:
        link(ins[n], "", c, n)
    fade = node(mat, unreal.MaterialExpressionDepthFade, -300, 300)
    link(c, "Opacity", fade, "Opacity")
    try_set(fade, "fade_distance_default", 35.0)
    to_prop(c, "", unreal.MaterialProperty.MP_BASE_COLOR)
    to_prop(c, "Emissive", unreal.MaterialProperty.MP_EMISSIVE_COLOR)
    to_prop(fade, "", unreal.MaterialProperty.MP_OPACITY)
    to_prop(node(mat, unreal.MaterialExpressionConstant, -300, 450, r=0.6), "", unreal.MaterialProperty.MP_ROUGHNESS)
    lift = custom(mat, -700, 700, "AV drifting snow (stands on the ground)", av_snow_hlsl.BLOWING_WPO_HLSL, av_snow_hlsl.BLOWING_WPO_INPUTS, F3)
    link(uv0, "", lift, "UV0")
    link(uv1, "", lift, "UV1")
    vectors = [("RA%d" % i, "RingA%d" % i, 0.0) for i in range(4)] + [("RB%d" % i, "RingB%d" % i, 0.0) for i in range(4)] + [("UpAxis", "UpAxis", 1.0)]
    for i, (pin, param, z) in enumerate(vectors):
        v = node(mat, unreal.MaterialExpressionVectorParameter, -1300, 700 + 110 * i, parameter_name=param,
                 default_value=unreal.LinearColor(0.0, 0.0, z, 0.0))
        rgba = node(mat, unreal.MaterialExpressionAppendVector, -1000, 700 + 110 * i)
        link(v, "", rgba, "A")
        link(v, "A", rgba, "B")
        link(rgba, "", lift, pin)
    to_prop(lift, "", unreal.MaterialProperty.MP_WORLD_POSITION_OFFSET)
    finish(mat)


def build_waterfall(mpc):
    """Falling water (UAVValleySubsystem, Pure/AVFallingWater.h)."""
    mat = fresh_material("M_AVWaterfall")
    mat.set_editor_property("blend_mode", unreal.BlendMode.BLEND_TRANSLUCENT)
    mat.set_editor_property("two_sided", True)
    mat.set_editor_property("tangent_space_normal", False)
    # Lit per pixel, so that a fall in the shade of its mountain is in the shade: the lighting volume does not reach
    # beyond a few dozen metres, and falls stood out as white sticks in dark valleys (Kanpeki, 2026-12-29).
    if not try_set(mat, "translucency_lighting_mode", unreal.TranslucencyLightingMode.TLM_SURFACE_PER_PIXEL_LIGHTING):
        try_set(mat, "translucency_lighting_mode", unreal.TranslucencyLightingMode.TLM_SURFACE)
    try_set(mat, "use_translucency_vertex_fog", True)
    # The pattern falls at up to 50 m/s through a mesh that stands still. Averaged over frames the plumes run together into
    # one blurred column (Kanpeki, 2026-12-29), so it stays out of the history, like the meteors.
    try_set(mat, "enable_responsive_aa", True)
    dist = node(mat, unreal.MaterialExpressionDistance, -1300, 620)
    link(node(mat, unreal.MaterialExpressionWorldPosition, -1550, 600), "", dist, "A")
    link(node(mat, unreal.MaterialExpressionCameraPositionWS, -1550, 700), "", dist, "B")
    ins = {"UV0": node(mat, unreal.MaterialExpressionTextureCoordinate, -1300, -200, coordinate_index=0),
           "UV1": node(mat, unreal.MaterialExpressionTextureCoordinate, -1300, -80, coordinate_index=1),
           "UV2": node(mat, unreal.MaterialExpressionTextureCoordinate, -1300, 40, coordinate_index=2),
           "T": node(mat, unreal.MaterialExpressionTime, -1300, 140),
           "N": node(mat, unreal.MaterialExpressionVertexNormalWS, -1300, 240),
           "Sun": av_mpc.collection_param(MEL, mat, mpc, "SunDirection", -1300, 340),
           "Shade": node(mat, unreal.MaterialExpressionScalarParameter, -1300, 480, parameter_name="Shade", default_value=1.0),
           "NearEnd": node(mat, unreal.MaterialExpressionScalarParameter, -1300, 540, parameter_name="NearEnd", default_value=0.0),
           "CamDist": dist}
    kinds = {"float": F1, "float3": F3}
    c = custom(mat, -700, 100, "AV waterfall", av_falls_hlsl.HLSL, av_falls_hlsl.INPUTS, F3, [(n, kinds[k]) for n, k in av_falls_hlsl.OUTPUTS])
    for n in av_falls_hlsl.INPUTS:
        link(ins[n], "", c, n)
    fade = node(mat, unreal.MaterialExpressionDepthFade, -300, 300)
    link(c, "Opacity", fade, "Opacity")
    try_set(fade, "fade_distance_default", 20.0)
    to_prop(c, "", unreal.MaterialProperty.MP_BASE_COLOR)
    to_prop(c, "NormalOut", unreal.MaterialProperty.MP_NORMAL)
    to_prop(fade, "", unreal.MaterialProperty.MP_OPACITY)
    to_prop(c, "Roughness", unreal.MaterialProperty.MP_ROUGHNESS)
    to_prop(node(mat, unreal.MaterialExpressionConstant, -300, 450, r=0.2), "", unreal.MaterialProperty.MP_SPECULAR)
    near = custom(mat, -700, 700, "AV waterfall (towards the camera)", av_falls_hlsl.WPO_HLSL, av_falls_hlsl.WPO_INPUTS, F3)
    # Not CameraVectorWS: that node only exists in the pixel shader, and this runs per vertex.
    to_cam = node(mat, unreal.MaterialExpressionSubtract, -1300, 760)
    link(node(mat, unreal.MaterialExpressionCameraPositionWS, -1550, 800), "", to_cam, "A")
    link(node(mat, unreal.MaterialExpressionWorldPosition, -1550, 880), "", to_cam, "B")
    cam_dir = node(mat, unreal.MaterialExpressionNormalize, -1050, 760)
    link(to_cam, "", cam_dir, "VectorInput")
    link(cam_dir, "", near, "CamV")
    link(dist, "", near, "CamDist")
    to_prop(near, "", unreal.MaterialProperty.MP_WORLD_POSITION_OFFSET)
    finish(mat)


def build_drops(mpc, name, torn, masked):
    """Clumps of falling and splashing water on cards (av_drops_hlsl.py, Pure/AVFallDrops.h)."""
    mat = fresh_material(name)
    mat.set_editor_property("two_sided", True)
    if masked:
        # Solid, so it writes depth and how far it moved: the upscaler then follows every clump.
        mat.set_editor_property("blend_mode", unreal.BlendMode.BLEND_MASKED)
        mat.set_editor_property("opacity_mask_clip_value", 0.5)
        mat.set_editor_property("tangent_space_normal", False)
    else:
        mat.set_editor_property("blend_mode", unreal.BlendMode.BLEND_TRANSLUCENT)
        mat.set_editor_property("shading_model", unreal.MaterialShadingModel.MSM_UNLIT)
        try_set(mat, "use_translucency_vertex_fog", True)
        try_set(mat, "output_translucent_velocity", True)
        # Averaged over frames without knowing how it moves, falling water becomes a smear.
        try_set(mat, "enable_responsive_aa", True)

    def vector(param, y, rgba=False, x=0.0, up=0.0, z=0.0):
        v = node(mat, unreal.MaterialExpressionVectorParameter, -1500, y, parameter_name=param, default_value=unreal.LinearColor(x, up, z, 0.0))
        if not rgba:
            return v
        four = node(mat, unreal.MaterialExpressionAppendVector, -1250, y)
        link(v, "", four, "A")
        link(v, "A", four, "B")
        return four
    scalar = lambda param, y, v: node(mat, unreal.MaterialExpressionScalarParameter, -1500, y, parameter_name=param, default_value=v)
    ins = {"UV%d" % i: node(mat, unreal.MaterialExpressionTextureCoordinate, -1500, -500 + 80 * i, coordinate_index=i) for i in range(4)}
    ins.update({"T": node(mat, unreal.MaterialExpressionTime, -1500, -160), "AX": vector("AxisX", 0, x=1.0), "AY": vector("AxisY", 120, up=1.0), "AZ": vector("AxisZ", 240, z=1.0),
                "Size": vector("Size", 360, True), "Reach": vector("Reach", 480, True), "Count": scalar("DropCount", 600, 1.0), "Big": scalar("DropSize", 680, 1.0),
                "SplashHigh": scalar("SplashHigh", 760, 1.0), "Wearing": scalar("DropWear", 840, 1.0), "Bright": scalar("DropBright", 920, 1.0),
                "SunLight": vector("SunLight", 1000), "SkyLight": vector("SkyLight", 1120), "Shade": vector("Shade", 1240, x=1.0, up=1.0),
                "Sun": av_mpc.collection_param(MEL, mat, mpc, "SunDirection", -1500, 1360),
                "Vcam": node(mat, unreal.MaterialExpressionCameraVectorWS, -1500, 1460),
                "DropTex": node(mat, unreal.MaterialExpressionTextureObjectParameter, -1500, 1560, parameter_name="DropTex", texture=torn,
                                sampler_type=unreal.MaterialSamplerType.SAMPLERTYPE_LINEAR_COLOR),
                "Facing": node(mat, unreal.MaterialExpressionTwoSidedSign, -1500, 1640)})
    screen = node(mat, unreal.MaterialExpressionScreenPosition, -1500, 1700)
    kinds = {"float": F1, "float3": F3}
    names = av_drops_hlsl.INPUTS + av_drops_hlsl.TEXTURES
    c = custom(mat, -700, 100, "AV clump of torn water", av_drops_hlsl.HLSL.replace("AV_MASKED", "1" if masked else "0"), names, F3,
               [(n, kinds[k]) for n, k in av_drops_hlsl.OUTPUTS])
    for n in names:
        if n == "Pixel":
            link(screen, "PixelPosition", c, n)
        else:
            link(ins[n], "", c, n)
    if masked:
        to_prop(c, "", unreal.MaterialProperty.MP_BASE_COLOR)
        to_prop(c, "NormalOut", unreal.MaterialProperty.MP_NORMAL)
        to_prop(c, "Mask", unreal.MaterialProperty.MP_OPACITY_MASK)
        to_prop(node(mat, unreal.MaterialExpressionConstant, -300, 450, r=0.55), "", unreal.MaterialProperty.MP_ROUGHNESS)
        to_prop(node(mat, unreal.MaterialExpressionConstant, -300, 550, r=0.25), "", unreal.MaterialProperty.MP_SPECULAR)
    else:
        to_prop(c, "Glow", unreal.MaterialProperty.MP_EMISSIVE_COLOR)
        to_prop(c, "Mask", unreal.MaterialProperty.MP_OPACITY)
    # Every corner lies at the component's origin; the way from there to the camera, without this offset.
    place = custom(mat, -700, 900, "AV clump of torn water (where it is now)", av_drops_hlsl.WPO_HLSL, av_drops_hlsl.WPO_INPUTS, F3)
    here = node(mat, unreal.MaterialExpressionWorldPosition, -1300, 1800)
    for mode_name in ("WPT_EXCLUDE_ALL_SHADER_OFFSETS", "WPT_EXCLUDING_MATERIAL_OFFSETS"):
        mode = getattr(unreal.WorldPositionIncludedOffsets, mode_name, None)
        if mode is not None and try_set(here, "world_position_shader_offset", mode):
            break
    to_cam = node(mat, unreal.MaterialExpressionSubtract, -1000, 1760)
    link(node(mat, unreal.MaterialExpressionCameraPositionWS, -1300, 1700), "", to_cam, "A")
    link(here, "", to_cam, "B")
    ins["ToCam"] = to_cam
    for n in av_drops_hlsl.WPO_INPUTS:
        link(ins[n], "", place, n)
    to_prop(place, "", unreal.MaterialProperty.MP_WORLD_POSITION_OFFSET)
    finish(mat)


def build_vapour(name, code, what, inputs=av_vapour_hlsl.INPUTS):
    """Mist and spray: the inside of a box, lit in the shader (av_vapour_hlsl.py, Pure/AVVapour.h)."""
    mat = fresh_material(name)
    mat.set_editor_property("blend_mode", unreal.BlendMode.BLEND_TRANSLUCENT)
    mat.set_editor_property("shading_model", unreal.MaterialShadingModel.MSM_UNLIT)
    mat.set_editor_property("two_sided", False)
    # Only the far sides face the camera, also around it. The shader stops the ray at the scene's depth itself.
    mat.set_editor_property("disable_depth_test", True)
    try_set(mat, "use_translucency_vertex_fog", True)
    rel = node(mat, unreal.MaterialExpressionWorldPosition, -1300, -100)
    for mode_name in ("WPT_CAMERA_RELATIVE", "WPT_CAMERA_RELATIVE_WORLD_POSITION"):
        mode = getattr(unreal.WorldPositionIncludedOffsets, mode_name, None)
        if mode is not None and try_set(rel, "world_position_shader_offset", mode):
            break
    else:
        raise RuntimeError("no camera-relative world position: %s would be drawn in the wrong place" % name)

    def vector(param, y, rgba=False, z=0.0):
        v = node(mat, unreal.MaterialExpressionVectorParameter, -1300, y, parameter_name=param, default_value=unreal.LinearColor(0.0, 0.0, z, 0.0))
        if not rgba:
            return v
        four = node(mat, unreal.MaterialExpressionAppendVector, -1050, y)
        link(v, "", four, "A")
        link(v, "A", four, "B")
        return four

    def texture(param, y):
        t = node(mat, unreal.MaterialExpressionTextureObjectParameter, -1300, y, parameter_name=param)
        black = unreal.load_asset("/Engine/EngineResources/Black.Black")
        if black:
            try_set(t, "texture", black)
        return t
    screen = node(mat, unreal.MaterialExpressionScreenPosition, -1300, 200)
    ins = {"UV0": node(mat, unreal.MaterialExpressionTextureCoordinate, -1300, -300, coordinate_index=0),
           "UV1": node(mat, unreal.MaterialExpressionTextureCoordinate, -1300, -200, coordinate_index=1),
           "Rel": rel, "AX": vector("AxisX", 400), "AY": vector("AxisY", 500), "AZ": vector("AxisZ", 600, z=1.0),
           "SceneZ": node(mat, unreal.MaterialExpressionSceneDepth, -1300, 0),
           "PixelZ": node(mat, unreal.MaterialExpressionPixelDepth, -1300, 100),
           "T": node(mat, unreal.MaterialExpressionTime, -1300, 300),
           "Sun": vector("SunWay", 700, z=1.0), "SunLight": vector("SunLight", 800), "SkyLight": vector("SkyLight", 900),
           "Size": vector("Size", 1000, True),
           "Amount": node(mat, unreal.MaterialExpressionScalarParameter, -1300, 1100, parameter_name="Amount", default_value=0.0),
           "NoiseTex": texture("NoiseTex", 1300), "ShadeTex": texture("ShadeTex", 1400)}
    ins["Shade"] = vector("Shade", 1200)  # x, y are read
    names = inputs + av_vapour_hlsl.TEXTURES
    c = custom(mat, -600, 100, what, code, names, F3, [(n, F1) for n, _ in av_vapour_hlsl.OUTPUTS])
    for n in names:
        if n == "Pixel":
            link(screen, "PixelPosition", c, n)
        else:
            link(ins[n], "", c, n)
    to_prop(c, "", unreal.MaterialProperty.MP_EMISSIVE_COLOR)
    to_prop(c, "Opacity", unreal.MaterialProperty.MP_OPACITY)
    finish(mat)


METEOR_HLSL = r"""
// UV.x runs tail (0) to head (1), UV.y across the ribbon. Vertex colour: rgb = hue, a = brightness.
float U = saturate(UV.x);
float V = abs(UV.y * 2.0 - 1.0);
// Bright head, ionised train fading to the tail, soft edges across.
float Head = exp(-pow((1.0 - U) * 9.0, 2.0)) * 3.0;
float Train = pow(U, 2.2);
float Across = pow(saturate(1.0 - V), 2.5);
return Col.rgb * ColA * (Head + Train) * Across * Brightness;
"""


def build_meteor():
    mat = fresh_material("M_AVMeteor")
    mat.set_editor_property("blend_mode", unreal.BlendMode.BLEND_ADDITIVE)
    mat.set_editor_property("shading_model", unreal.MaterialShadingModel.MSM_UNLIT)
    mat.set_editor_property("two_sided", True)
    # A streak crosses many pixels per frame with no velocity of its own: TSR treated it as noise and
    # faded it to a faint dash (Kanpeki round 2). Responsive AA keeps it out of the history.
    try_set(mat, "enable_responsive_aa", True)
    try_set(mat, "output_translucent_velocity", True)
    try_set(mat, "use_translucency_vertex_fog", True)
    uv = node(mat, unreal.MaterialExpressionTextureCoordinate, -900, -100, coordinate_index=0)
    col = node(mat, unreal.MaterialExpressionVertexColor, -900, 20)
    bright = node(mat, unreal.MaterialExpressionScalarParameter, -900, 200, parameter_name="Brightness", default_value=40.0)
    c = custom(mat, -450, 0, "AV meteor streak", METEOR_HLSL, ["UV", "Col", "ColA", "Brightness"], F3)
    link(uv, "", c, "UV")
    link(col, "", c, "Col")
    link(col, "A", c, "ColA")  # VertexColor's default output is RGB only
    link(bright, "", c, "Brightness")
    to_prop(c, "", unreal.MaterialProperty.MP_EMISSIVE_COLOR)
    finish(mat)


HAZARD_VOLUME_HLSL = r"""
struct AVVolFns
{
    uint Hash(int3 C)
    {
        uint3 U = uint3(C + 1048576);
        uint H = U.x * 73856093u ^ U.y * 19349663u ^ U.z * 83492791u;
        H = H * 747796405u + 2891336453u;
        H = ((H >> ((H >> 28u) + 4u)) ^ H) * 277803737u;
        return (H >> 22u) ^ H;
    }
    float Unit(uint H) { return float(H & 0xFFFFu) / 65535.0; }
    float Noise(float3 P)
    {
        float3 I = floor(P), F = frac(P);
        float3 U = F * F * (3.0 - 2.0 * F);
        int3 B = int3(I);
        float N000 = Unit(Hash(B)), N100 = Unit(Hash(B + int3(1, 0, 0)));
        float N010 = Unit(Hash(B + int3(0, 1, 0))), N110 = Unit(Hash(B + int3(1, 1, 0)));
        float N001 = Unit(Hash(B + int3(0, 0, 1))), N101 = Unit(Hash(B + int3(1, 0, 1)));
        float N011 = Unit(Hash(B + int3(0, 1, 1))), N111 = Unit(Hash(B + int3(1, 1, 1)));
        return lerp(lerp(lerp(N000, N100, U.x), lerp(N010, N110, U.x), U.y),
                    lerp(lerp(N001, N101, U.x), lerp(N011, N111, U.x), U.y), U.z);
    }
};
AVVolFns Fn;

// UV0 = metres around / along and metres of height; UV1.x = height fraction, UV1.y = lava glow.
// Vertex colour: rgb = albedo, a = density. Billows are cauliflower lobes (3 octaves) that churn
// upward; the silhouette is softened by the view angle so the lathe never reads as a cylinder.
float H01 = saturate(UV1.x);
float3 Q = float3(UV0.x / 900.0, UV0.y / 900.0 - T * 0.012, T * 0.004);
float B = Fn.Noise(Q) * 0.55 + Fn.Noise(Q * 2.3 + 7.1) * 0.3 + Fn.Noise(Q * 5.1 + 3.7) * 0.15;
float Lobes = smoothstep(0.25, 0.75, B);
float Facing = abs(dot(normalize(N), normalize(V)));
float Edge = smoothstep(0.05, 0.55, Facing);
Opacity = saturate(ColA * Edge * (0.35 + 0.65 * Lobes) * 1.15);
// Lava light on the column's underside: strongest at the vent, flickering with the churn.
// Confined to the lowest ~300 m (an absolute height: the old 1/22 of the column lit a kilometre of a
// 20 km column and blew it out on Kanpeki), dimmed where the column is thin.
float Glow = UV1.y * exp(-UV0.y / 300.0) * (0.55 + 0.45 * Fn.Noise(Q * 3.0 + T * 0.6)) * Lobes;
Emissive = Glow * LavaNits * float3(1.0, 0.36, 0.09);
// Denser lobes are a little darker inside (self-shadowing the volumetric lighting cannot do).
return Col.rgb * (0.75 + 0.35 * Lobes);
"""


def build_hazard_volume():
    mat = fresh_material("M_AVHazardVolume")
    mat.set_editor_property("blend_mode", unreal.BlendMode.BLEND_TRANSLUCENT)
    mat.set_editor_property("two_sided", True)
    try_set(mat, "translucency_lighting_mode", unreal.TranslucencyLightingMode.TLM_VOLUMETRIC_NON_DIRECTIONAL)
    try_set(mat, "use_translucency_vertex_fog", True)
    uv0 = node(mat, unreal.MaterialExpressionTextureCoordinate, -1300, -250, coordinate_index=0)
    uv1 = node(mat, unreal.MaterialExpressionTextureCoordinate, -1300, -130, coordinate_index=1)
    col = node(mat, unreal.MaterialExpressionVertexColor, -1300, -10)
    t = node(mat, unreal.MaterialExpressionTime, -1300, 110)
    nrm = node(mat, unreal.MaterialExpressionVertexNormalWS, -1300, 200)
    cam = node(mat, unreal.MaterialExpressionCameraVectorWS, -1300, 290)
    nits = node(mat, unreal.MaterialExpressionScalarParameter, -1300, 380, parameter_name="LavaNits", default_value=25.0)
    c = custom(mat, -700, 50, "AV hazard volume", HAZARD_VOLUME_HLSL,
               ["UV0", "UV1", "Col", "ColA", "T", "N", "V", "LavaNits"], F3, [("Opacity", F1), ("Emissive", F3)])
    link(uv0, "", c, "UV0")
    link(uv1, "", c, "UV1")
    link(col, "", c, "Col")
    link(col, "A", c, "ColA")  # VertexColor's default output is RGB only
    link(t, "", c, "T")
    link(nrm, "", c, "N")
    link(cam, "", c, "V")
    link(nits, "", c, "LavaNits")
    fade = node(mat, unreal.MaterialExpressionDepthFade, -300, 300)
    link(c, "Opacity", fade, "Opacity")
    try_set(fade, "fade_distance_default", 30000.0)  # 300 m: no hard line where the column meets the ground
    to_prop(c, "", unreal.MaterialProperty.MP_BASE_COLOR)
    to_prop(c, "Emissive", unreal.MaterialProperty.MP_EMISSIVE_COLOR)
    to_prop(fade, "", unreal.MaterialProperty.MP_OPACITY)
    rough = node(mat, unreal.MaterialExpressionConstant, -300, 450, r=1.0)
    to_prop(rough, "", unreal.MaterialProperty.MP_ROUGHNESS)
    finish(mat)


def main(argv):
    if not EAL.does_directory_exist(MAT_DIR):
        EAL.make_directory(MAT_DIR)
    mpc = av_mpc.ensure_sky_mpc()
    shape = import_texture("T_AVCloudShape.png", "T_AVCloudShape", unreal.TextureCompressionSettings.TC_GRAYSCALE)
    detail = import_texture("T_AVCloudDetail.png", "T_AVCloudDetail", unreal.TextureCompressionSettings.TC_VECTOR_DISPLACEMENTMAP)
    default_weather = import_texture("T_AVWeatherDefault.png", "T_AVWeatherDefault", unreal.TextureCompressionSettings.TC_VECTOR_DISPLACEMENTMAP)
    if shape and detail and default_weather:
        build_clouds(mpc, shape, detail, default_weather)
    else:
        warn("cloud textures missing: M_AVClouds not built")
    build_stars(mpc)
    build_precipitation(mpc)
    build_blowing_snow(mpc)
    build_waterfall(mpc)
    build_vapour("M_AVValleyMist", av_vapour_hlsl.MIST_HLSL, "AV mist over a lake")
    build_vapour("M_AVFallSpray", av_vapour_hlsl.SPRAY_HLSL, "AV spray of a fall")
    torn = import_texture("T_AVTornWater.png", "T_AVTornWater", unreal.TextureCompressionSettings.TC_BC7, mips=True)
    if not torn:
        raise RuntimeError("no T_AVTornWater: falls would be white squares from close by")
    build_drops(mpc, "M_AVFallDrops", torn, True)
    build_drops(mpc, "M_AVFallDropsSoft", torn, False)
    build_meteor()
    build_hazard_volume()
    log("sky assets ready. Re-run Tools/Editor/av_setup_environment.py so the terrain gets wetness and snow cover.")


main(sys.argv[1:])
av_usage.require_all()
