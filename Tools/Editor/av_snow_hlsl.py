# Copyright AetherVoxel. All rights reserved.
"""
av_snow_hlsl.py - shader code of snow: how it builds up on the ground, glitters, and streams in the wind.

Plain Python, so Tools/check_snow_hlsl.py can compile it in CI without the editor. Used by
av_setup_environment.py (terrain), av_trails.py (snowfields, ripples) and av_setup_sky.py (blown snow).
The metres behind it are in Pure/AVSnow.h; design in Docs/Snow.md.

MPC_AVSky parameters written by UAVBlowingSnowSubsystem
  SnowWind     xyz = where the drifting snow goes (engine axes, tangent to the ground), w = amount 0..1
  SnowStream   offset of the drift pattern at the camera, m: x along the wind, y across it (both repeat
               every AV::Render::Snow::StreamPeriod); z = height of the layer, m; w = its speed, m/s
"""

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
    // Where water gathers on level ground, 0..1: hollows a step or two long, bent out of round, with ragged shores.
    float Basin(float3 Pm, float Dm)
    {
        float3 Q = Pm + (float3(At(Pm + 11.0, 0.5), At(Pm + 23.0, 0.5), At(Pm + 47.0, 0.5)) - 0.5) * 2.4;
        float Low = At(Q + 37.0, 0.25) * 0.42 + At(Q, 0.5) * 0.3;
        Low += lerp(At(Pm, 2.0), 0.5, saturate(Dm / 60.0 - 0.5)) * 0.17;
        return Low + lerp(At(Pm, 8.0), 0.5, saturate(Dm / 20.0 - 0.5)) * 0.11;
    }
    // Round tops side by side, as a forest shows from above; one to a cell, of many sizes. X in cells, N the ground's normal.
    // xyz: how far the top falls away here, along the ground; w: 0 its middle .. 1 the gap beside it; Own: a number of its own.
    float4 Tops(float3 X, float3 N, out float Own)
    {
        float3 B = floor(X - 0.5), Dir = 0;
        float Best = 9.0;
        Own = 0.5;
        [unroll] for (int i = 0; i < 8; ++i)
        {
            float3 C = B + float3(i & 1, (i >> 1) & 1, (i >> 2) & 1);
            uint3 U = uint3(C - 4096.0 * floor(C / 4096.0));
            uint H = U.x * 1597334677u ^ U.y * 3812015801u ^ U.z * 2798796415u;
            H = (H ^ (H >> 16)) * 0x7feb352du;
            H = (H ^ (H >> 15)) * 0x846ca68bu;
            H ^= H >> 16;
            float R = float(H >> 24) / 255.0, Size = 0.62 + 0.6 * R;
            float3 V = X - C - float3(H & 255u, (H >> 8) & 255u, (H >> 16) & 255u) / 255.0;
            V -= N * (dot(V, N) * 0.7); // a cell is as deep as it is wide; its top still belongs to the surface
            float D = dot(V, V) / (Size * Size);
            if (D < Best) { Best = D; Dir = V / Size; Own = R; }
        }
        return float4(Dir - N * dot(Dir, N), sqrt(Best));
    }
};
"""

# Rain and snow on the terrain. Weather = (wetness, snow cover, falling now, dust); cover 1 is 25 cm deep.
# Snow lies first in hollows and between stones, then closes over them, and takes the ground's fine relief
# with it: the normal goes over to the smooth shape of the land, with soft waves of its own.
TERRAIN_WEATHER_INPUTS = ["BaseColor", "Rough", "NormalWS", "AO", "VN", "LocalCm", "Org", "WP", "Centre", "Weather", "Depth", "Spec", "Soak"]
TERRAIN_WEATHER_HLSL = NOISE_HLSL + r"""
float3 Up = normalize(WP - Centre.xyz);
float3 N = normalize(NormalWS);
float Flat = saturate((dot(N, Up) - 0.55) / 0.35);
// Weather.x fills over about four minutes of heavy rain. The surface is wet through long before that: a minute.
// (In step with it, ground was 2 % darker after a minute of rain, and nobody saw that it was wet: Kanpeki.)
float Wet = saturate(Weather.x * 4.0);
Wet *= 2.0 - Wet;
// Porous (rough) ground darkens more when wet and its colours deepen; smooth rock mostly turns glossy.
float Porous = smoothstep(0.35, 0.8, Rough), Turf = saturate((0.5 - Spec) / 0.4);
float3 C = BaseColor * lerp(1.0, lerp(0.72, 0.45, Porous), Wet * (0.7 + 0.3 * Flat));
C = max(lerp(dot(C, float3(0.3, 0.59, 0.11)), C, 1.0 + 0.2 * Wet), 0.0);
// A film of water has half the reflection of dry ground (Spec 0.25), and leaves, grains and blades hide most of it from a low
// eye. With Spec 0.5 and roughness 0.4 the whole forest floor mirrored the white sky: paler wet than dry (Kanpeki).
// No damp surface goes below 0.45: under 0.4 Lumen traces reflection rays for it, and only standing water is worth them.
RoughOut = lerp(Rough, min(Rough, lerp(0.45, lerp(0.62, 0.8, Turf), Porous)), Wet);
SpecOut = lerp(Spec, min(Spec, lerp(0.25, 0.12, Porous)), Wet);
NormalOut = N;
AOOut = AO;
AVNoise Nz;
float3 Pm = LocalCm * 0.01 + Org;
float3 Nv = normalize(VN);
float Dm = Depth * 0.01;
// Puddles: from about a minute of heavy rain water gathers in the lowest spots of level ground, and it spreads while the
// rain lasts and shrinks back into them as they dry. In turf only the deepest rise above the grass, and sand (Soak) drinks all.
float Fill = saturate((Weather.x - 0.12) / 0.6);
[branch] if (Fill > 0.0 && Dm < 250.0)
{
    // Slope, turf and sand raise the shore instead of fading the water: what changes from vertex to vertex would draw
    // straight edges into it. Level: flat to 5 degrees, none from 13.
    float Tilt = 1.0 - saturate((dot(Nv, Up) - 0.974) / 0.022);
    float Low = Nz.Basin(Pm, Dm) + 0.10 * (1.0 - AO) * saturate(2.0 - Dm / 10.0);
    float Edge = lerp(0.74, 0.58, sqrt(Fill)) + 0.35 * Tilt + 0.03 * Turf + 0.35 * Soak + 0.3 * saturate(Dm / 125.0 - 1.0);
    float Bank = 0.02 + 0.06 * saturate(Dm / 100.0);
    float Damp = smoothstep(Edge - 0.09, Edge, Low);
    float Pool = smoothstep(Edge - 0.3 * Bank, Edge + Bank, Low);
    // A spot is water or ground, never half of each: a roughness between the two spreads the sun's glint into a white rim.
    float Mirror = step(0.6, Pool), Deep = saturate((Low - Edge) / 0.14);
    C *= 1.0 - 0.25 * Damp;
    // The bed shows through the first centimetres; deeper, stirred-up soil hides it.
    C = lerp(C, C * 0.6 + float3(0.020, 0.016, 0.010) * Deep, Pool * (0.5 + 0.5 * Deep));
    NormalOut = normalize(lerp(N, Up, smoothstep(0.0, 0.5, Pool)));
    RoughOut = lerp(RoughOut, 0.05 + 0.03 * saturate(Weather.z), Mirror); // drops ruffle it
    AOOut = lerp(AO, 1.0, Pool);
    SpecOut = lerp(SpecOut, 0.25, Mirror);
}
[branch] if (Weather.y > 0.002)
{
    // Steep ground sheds it; the land's slope counts more than a stone's.
    float Lay = Weather.y * smoothstep(0.42, 0.86, dot(Nv, Up) * 0.7 + dot(N, Up) * 0.3);
    // How much snow this spot needs before it is white: patches metres and hand-widths across, less in
    // crevices. Each size gives way to its average before it is smaller than a pixel.
    float Broad = Nz.At(Pm, 0.25), One = Nz.At(Pm, 1.0);
    float Patch = lerp(Broad, 0.5, smoothstep(400.0, 1600.0, Dm)) * 0.45 + lerp(One, 0.5, smoothstep(100.0, 400.0, Dm)) * 0.30;
    Patch += (Dm < 60.0 ? lerp(Nz.At(Pm, 4.0), 0.5, smoothstep(20.0, 60.0, Dm)) : 0.5) * 0.25;
    float Need = max(0.03 + 0.44 * saturate((Patch - 0.2) / 0.6) - 0.25 * (1.0 - AO), 0.02);
    float Soft = 0.05 + 0.10 * saturate(Dm / 80.0);
    float Snow = smoothstep(Need - Soft, Need + Soft, Lay) * saturate(Lay * 25.0);
    float Buried = Snow * saturate(Lay * 4.0);
    float3 Ns = Nv;
    [branch] if (Dm < 80.0 && Buried > 0.01)
    {
        const float E = 0.25;
        float3 G = float3(Nz.At(Pm + float3(E, 0, 0), 1.0), Nz.At(Pm + float3(0, E, 0), 1.0), Nz.At(Pm + float3(0, 0, E), 1.0)) - One;
        G = G / E - Nv * dot(G / E, Nv);
        Ns = normalize(Nv - G * (0.10 * saturate(2.0 - Dm / 40.0)));
    }
    NormalOut = normalize(lerp(NormalOut, Ns, Buried));
    AOOut = lerp(AO, 1.0, Buried * 0.85);
    C = lerp(C, float3(0.88, 0.9, 0.94), Snow);
    RoughOut = lerp(RoughOut, 0.75, Snow);
    SpecOut = lerp(SpecOut, 0.5, Snow);
}
return C;
"""

# Streaks of drifting snow ("snakes") at Sp: metres along and across the wind, stream offset added.
# Result Sk 0..1. Needs an AVNoise Nz. All periods divide the 512 m the offset wraps at.
STREAK_HLSL = r"""
float Meander = (Nz.Value(float3(Sp * 0.125, 0.5), 64.0) - 0.5) * 2.6;
float Snake = Nz.Value(float3(Sp.x * 0.25, (Sp.y + Meander) * 1.5, 1.5), 128.0) * 0.65;
Snake += Nz.Value(float3(Sp.x, (Sp.y + Meander) * 4.0, 3.5), 512.0) * 0.35;
Sk = smoothstep(0.42, 0.76, Snake);
"""

# Wind ripples in sand (12 cm) and sastrugi in snow (0.5 m), for the terrain trail node (av_trails.py).
# Needs Nz, Up, Nv, V (to the camera), Drift, Dist, SnowF, Combed (share of loose dry sand), LocalCm, Org. Adds to Rip (slope) and RipRough.
# Two rules, both learnt from a herringbone on the sand under a low sun (Kanpeki, 989e5cd):
#   * a ripple is drawn only while a wave spans several pixels ALONG the wind; past that it is roughness;
#   * sand and snow have a pattern each. One pattern whose wavelength followed the snow share ran through
#     hundreds of waves wherever snow met other ground, because its phase counts from far away.
RIPPLES_HLSL = r"""
float3 Rip = 0.0;
float RipRough = 0.0;
{
    float3 Wd = Drift.xyz - Up * dot(Drift.xyz, Up);
    float Ws = saturate((Drift.w - 3.0) / 9.0) * saturate(1.0 - Dist / 60.0) * (1.0 - 0.8 * Weather.x);
    [branch] if (Ws * (Combed + SnowF) > 0.01 && dot(Wd, Wd) > 1e-4)
    {
        Wd = normalize(Wd);
        float3 Pm = LocalCm * 0.01 + Org;
        float s = dot(Pm, Wd);
        // One pixel on the ground along the wind, m: longer when the view grazes along it.
        float Vn = max(dot(V, Nv), 0.06);
        float Along = dot(V, Wd);
        float Foot = Dist * 0.0009 * sqrt(1.0 + Along * Along / (Vn * Vn));
        // Crests wander, fork and fade: no two rows alike.
        float Wander = Nz.At(Pm, 0.5) - 0.5, Fine = Nz.At(Pm + 17.0, 2.0) - 0.5;
        float Live = smoothstep(0.25, 0.6, Nz.At(Pm + 53.0, 0.25));
        float KeepG = saturate(0.12 / (3.0 * Foot) - 1.0), KeepS = saturate(0.55 / (3.0 * Foot) - 1.0);
        float WaveG = (s + Wander * 0.30 + Fine * 0.06) * (6.2831853 / 0.12);
        float WaveS = (s + Wander * 1.10 + Fine * 0.25) * (6.2831853 / 0.55);
        float AmpG = Combed * (1.0 - SnowF) * Live, AmpS = SnowF * 0.6 * Live;
        // Steep lee, gentle windward side.
        Rip = Wd * ((cos(WaveG) + 0.25 * cos(2.0 * WaveG + 0.8)) * AmpG * KeepG + (cos(WaveS) + 0.35 * cos(2.0 * WaveS + 0.8)) * AmpS * KeepS) * (0.16 * Ws);
        RipRough = 0.12 * Ws * (AmpG * (1.0 - KeepG) + AmpS * (1.0 - KeepS));
    }
}
"""

# Ice crystals that catch the sun: single grains turned some other way, a pixel or two wide at any distance
# (the grid doubles as they would get smaller), fixed to the ground. The lights do the rest.
# Needs uv (m on the trail plane), Tr, Dist, SnowF. Gives Glint (slope) and GlintK (0..1).
GLINT_HLSL = r"""
float3 Glint = 0.0;
float GlintK = 0.0;
[branch] if (SnowF > 0.2 && Dist < 18.0)
{
    float Cell = 0.004 * exp2(ceil(log2(max(Dist * 0.0012 / 0.004, 1.0))));
    int2 Ic = int2(floor(uv / Cell));
    uint Hg = uint(Ic.x) * 1597334677u ^ uint(Ic.y) * 3812015801u;
    Hg = (Hg ^ (Hg >> 16)) * 0x7feb352du;
    Hg = (Hg ^ (Hg >> 15)) * 0x846ca68bu;
    Hg ^= Hg >> 16;
    if ((Hg & 127u) == 0u)
    {
        float Turn = float((Hg >> 7) & 1023u) * (6.2831853 / 1024.0), Lean = 0.15 + 0.7 * float((Hg >> 17) & 255u) / 255.0;
        GlintK = SnowF * saturate(2.0 - Dist / 9.0);
        Glint = (Tr.X * cos(Turn) + Tr.Y * sin(Turn)) * (Lean * GlintK);
    }
}
"""

# Drifting snow drawn on the ground itself: pale streaks that run with the wind, seen from standing height
# and from the air. Changes BaseColor and Rough. Needs Nz, WP, CamPos, Up, Dist, SnowF, SnowWd, SnowSt.
GROUND_STREAK_HLSL = r"""
[branch] if (SnowWd.w > 0.01 && SnowF > 0.05 && Dist < 140.0)
{
    float3 Rc = (WP - CamPos) * 0.01;
    float2 Sp = float2(dot(Rc, SnowWd.xyz), dot(Rc, cross(Up, SnowWd.xyz))) + SnowSt.xy;
    float Sk;
    STREAK
    float Show = SnowWd.w * SnowF * saturate(1.75 - Dist / 80.0);
    BaseColor = lerp(BaseColor * (1.0 - 0.10 * Show), float3(0.92, 0.94, 0.97), Sk * Show * 0.6);
    Rough = lerp(Rough, 0.85, Sk * Show);
}
""".replace("STREAK", STREAK_HLSL)

# The drift layer in the air (M_AVBlowingSnow): bands around the camera that stand on the ground.
# Vertex: lift each ring onto the ground (AV::Render::Snow::RingProfile, heights relative to the camera).
BLOWING_WPO_INPUTS = ["UV0", "UV1", "RA0", "RA1", "RA2", "RA3", "RB0", "RB1", "RB2", "RB3", "UpAxis"]
BLOWING_WPO_HLSL = r"""
float4 A[4] = {RA0, RA1, RA2, RA3};
float4 B[4] = {RB0, RB1, RB2, RB3};
int R = clamp(int(UV1.x + 0.5), 0, 3);
float Th = UV0.x;
float H = A[R].x + A[R].y * cos(Th) + A[R].z * sin(Th) + A[R].w * cos(2.0 * Th) + B[R].x * sin(2.0 * Th);
return UpAxis.xyz * (H * 100.0);
"""

# Pixel: UV0 = azimuth from downwind (rad), height over the ground (m); UV1 = ring, radius (m).
BLOWING_INPUTS = ["UV0", "UV1", "SnowWd", "SnowSt", "Shade", "Low", "RainGlow", "AmbientScale"]
BLOWING_HLSL = NOISE_HLSL + r"""
AVNoise Nz;
float H = UV0.y;
float2 Sp = UV1.y * float2(cos(UV0.x), sin(UV0.x)) + SnowSt.xy;
Sp.x += H * 0.8;                                         // the wind is faster higher up: streaks lean forward
float Sk;
STREAK
float Grain = Nz.Value(float3(Sp.x * 2.0, Sp.y * 8.0, H * 9.0 + 0.5), 4096.0);
float Billow = Nz.Value(float3(Sp.x * 0.5, Sp.y * 1.0, H * 2.5 + 7.5), 512.0);
float Layer = exp(-max(H, 0.0) / max(SnowSt.z * (0.55 + 0.9 * Billow), 0.02));
// Light winds: separate snakes. A storm: one sheet with snakes in it.
float Body = lerp(Sk, 0.45 + 0.55 * Sk, saturate(SnowWd.w * 1.2)) * (0.65 + 0.7 * Grain);
Opacity = saturate(SnowWd.w * 1.4) * Body * Layer * (1.0 - smoothstep(1.6, 2.5, H)) * 0.42 * Low;
// Lit like falling snow (PRECIP_HLSL in av_setup_sky.py).
float3 Alb = float3(0.93, 0.95, 0.98);
Emissive = Alb * RainGlow * AmbientScale;
return Shade * Alb;
""".replace("STREAK", STREAK_HLSL)
