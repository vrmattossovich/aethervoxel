# Copyright AetherVoxel. All rights reserved.
"""
av_water_hlsl.py - HLSL for the water materials, shared by av_setup_environment.py.

Plain Python (no unreal import), so Tools/check_water_hlsl.py can run in CI: the wave table is read
from the C++ physics header and must match what AVPlayer and AVRender's physics sample.
"""

import os
import re

HERE = os.path.dirname(os.path.abspath(__file__))

# The waves come from the C++ physics (Plugins/AVCore/.../Pure/AVWater.h, between AV_WAVES_BEGIN and
# AV_WAVES_END), so the surface you see is the surface swimmers and floating things feel. Wave
# vectors are whole cycles per 1024 m per axis (periodic in texture space); dispersion w = sqrt(g k)
# with g fixed at 9.81 (AV::Water::WaveGravity).
AVWATER_H = os.path.join(HERE, "..", "..", "Plugins", "AVCore", "Source", "AVCore", "Public", "Pure", "AVWater.h")


def load_waves():
    with open(AVWATER_H, "r") as f:
        text = f.read()
    block = text.split("AV_WAVES_BEGIN", 1)[1].split("AV_WAVES_END", 1)[0]
    cycles = [tuple(int(v) for v in m) for m in re.findall(r"\{\s*(-?\d+)\s*,\s*(-?\d+)\s*,\s*(-?\d+)\s*\}", block)]
    amps_src = re.search(r"WaveAmplitude\[NumWaves\]\s*=\s*\{([^}]*)\}", block).group(1)
    amps = [float(v) for v in amps_src.replace("\n", " ").split(",") if v.strip()]
    if len(cycles) != len(amps) or not cycles:
        raise RuntimeError("could not read the wave table from %s" % AVWATER_H)
    return cycles, amps


def waves_hlsl_arrays():
    cycles, amps = load_waves()
    n = len(cycles)
    return ("static const int AVNumWaves = %d;\n" % n
            + "static const float3 Kc[%d] = {%s};\n" % (n, ", ".join("float3(%d, %d, %d)" % c for c in cycles))
            + "static const float Am[%d] = {%s};\n" % (n, ", ".join("%.5f" % a for a in amps)))


def water_wpo_hlsl():
    # Vertex displacement along the normal: h = sum a sin(K.P - w t), faded with distance like
    # the shading so far-away triangles do not shimmer. Physics samples the same h (fade 1).
    return waves_hlsl_arrays() + r"""
float3 Pm = LocalCm * 0.01 + Org;
float D = Dist * 0.01;
float H = 0;
[unroll] for (int i = 0; i < AVNumWaves; ++i)
{
    float3 K = Kc[i] * (6.2831853 / 1024.0);
    float k = length(K);
    float w = sqrt(9.81 * k);
    H += Am[i] * Chop * exp(-D * k / 250.0) * sin(dot(K, Pm) - w * T);
}
return normalize(N) * (H * 100.0);
"""


def water_shade_hlsl():
    # Normal from the analytic wave gradient plus the interactive ripple texture (height, slope,
    # foam from AVRender's ripple field), and foam: churned water plus whitecaps in high seas.
    return waves_hlsl_arrays() + r"""
float3 Pm = LocalCm * 0.01 + Org;
float3 Nv = normalize(N);
float Dist = Depth * 0.01;
float3 G = 0;
float H = 0, Hmax = 0;
[unroll] for (int i = 0; i < AVNumWaves; ++i)
{
    float3 K = Kc[i] * (6.2831853 / 1024.0);
    float k = length(K);
    float w = sqrt(9.81 * k);
    float a = Am[i] * Chop * exp(-Dist * k / 250.0);
    float ph = dot(K, Pm) - w * T;
    G += a * cos(ph) * K;
    H += a * sin(ph);
    Hmax += a;
}
// Capillary and short gravity ripples below the wave table (0.4-1.7 m): wind-driven slope
// only, shading-side. They break the mirror up so calm water never reflects the sky like
// glass, and fade with distance, where roughness takes over (unresolved micro-facets).
float Cap = (0.25 + 0.75 * saturate(Chop)) * exp(-Dist / 45.0);
static const float3 CapD[4] = {float3(0.83, 0.55, 0.0), float3(-0.42, 0.91, 0.0), float3(0.97, -0.24, 0.0), float3(-0.71, -0.70, 0.0)};
static const float CapL[4] = {1.7, 1.1, 0.71, 0.43};
[unroll] for (int j = 0; j < 4; ++j)
{
    float3 Dj = normalize(CapD[j] - dot(CapD[j], Nv) * Nv + float3(0, 0, 1e-4));
    float kj = 6.2831853 / CapL[j];
    float wj = sqrt(9.81 * kj + 0.074 / 1025.0 * kj * kj * kj); // gravity-capillary dispersion
    float phj = kj * dot(Dj, Pm) - wj * T + j * 1.7;
    G += Dj * (cos(phj) * 0.035 * Cap);
}
G -= dot(G, Nv) * Nv;
float3 Nw = normalize(Nv - G);
float Foam = 0;
if (RipOn > 0.5)
{
    float3 R = WP - RipC;
    float2 uv = float2(dot(R, RipAX), dot(R, RipAY)) * RipInv + 0.5;
    float Edge = saturate(min(min(uv.x, 1.0 - uv.x), min(uv.y, 1.0 - uv.y)) * 12.0);
    float4 Rp = Texture2DSampleLevel(RipTex, RipTexSampler, saturate(uv), 0) * Edge;
    float3 Gr = (RipAX * Rp.g + RipAY * Rp.b) * RipNrm;
    Gr -= dot(Gr, Nw) * Nw;
    Nw = normalize(Nw - Gr);
    Foam = Rp.a * RipFoamS;
}
Foam = saturate(Foam + smoothstep(0.55, 0.95, H / max(Hmax, 1e-3)) * saturate(Chop - 0.9) * 0.7);
// Foam is froth: white bubble patches with clear water between them, not a haze. Fed straight to
// the scattering, thin foam spread over a wake (0.05-0.2) tinted metres of water a milky pale green
// (Kanpeki, PR 28 follow-up). Threshold the foam amount against a drifting bubble-cell pattern
// (~0.15-0.6 m): thin foam leaves a few streaks, thick foam closes into white, edges are sharp.
// FoamCrisp (AV.Water.FoamCrisp) blends back to the smooth field for A/B. Even thick foam keeps
// holes (~80 % cover at 1, ~35 % at 0.55, ~12 % at 0.27): a solid threshold turned a splash's round foam blob into a flat pale
// oval (Kanpeki, PR 34 round 2).
float RawFoam = Foam;
if (FoamCrisp > 0.0)
{
    float3 Q = Pm * 7.0 + float3(0.31, 0.17, 0.0) * T;
    float Cells = sin(Q.x + 1.9 * sin(Q.y * 0.71 + 0.4 * T)) * sin(Q.y * 1.13 + 1.6 * sin(Q.z * 0.83 + Q.x * 0.37))
                * sin(Q.z * 1.07 + 1.3 * sin(Q.x * 0.59 - 0.3 * T));
    float3 Q2 = Pm * 2.3 - float3(0.11, 0.23, 0.0) * T;
    float Streak = sin(Q2.x + 1.4 * sin(Q2.y * 0.9)) * sin(Q2.y * 1.2 + 1.1 * sin(Q2.z * 0.8 + Q2.x * 0.5));
    float Pat = saturate(0.5 + 0.35 * Cells + 0.25 * Streak);
    float Froth = saturate((Pat - (0.75 - 0.5 * Foam)) * 5.0) * saturate(Foam * 8.0);
    Foam = lerp(Foam, Froth, saturate(FoamCrisp));
}
BaseOut = Foam * float3(0.82, 0.86, 0.88);
// Single Layer Water Opacity is not a foam mask: it sets how much light enters the water volume
// (Epic: "at Opacity = 1 the water looks dark because no light gets through the surface"). Left
// unconnected it is 1 and the sea was black (Kanpeki rounds 3-9); driven by wake foam (0.8-0.9
// over a beach after wading out) it shut the volume off, so the bed showed with no water over it
// and the deeper water went black for ~10 s (Kanpeki, PR 28 dark sea, split run e22f165). Foam is
// aerated water: it scatters strongly, so it whitens the volume through the scattering
// coefficients (ScatterOut) instead. FoamOpS (AV.Water.FoamOpacity, default 0) keeps the old term
// for A/B only.
OpacityOut = saturate(Foam * 0.9) * FoamOpS;
// Bubbles scatter light hard and nearly white: blend the water's scattering toward that with foam.
ScatterOut = lerp(ScatBase, float3(1.6, 1.7, 1.8), saturate(Foam));
// Froth is an opaque white skin on the surface, which scattering alone cannot draw: over a pale
// sandy bed it barely changed anything (Kanpeki, PR 34 round 2: foam 0.9 in the field, no white on
// screen). FoamMode (AV.Water.FoamMode): 0 = scattering only; 1 = also the surface's own base
// colour through opacity, limited to the froth (Epic's way; at 0.9 over a wide area it once shut
// the volume off, so it waits on an A/B); 2 = also emissive, lit by the sun and sky passed in
// FoamLight (irradiance / pi, no shadowing), so froth is white whatever the surface lighting does.
float FoamSurf = Foam * (FoamMode > 0.5 && FoamMode < 1.5 ? 1.0 : 0.0);
OpacityOut = max(OpacityOut, saturate(FoamSurf * 0.95));
// Distant water looks rougher: wave facets smaller than a pixel blur the sky's reflection.
// Keep every reflection a few degrees above the horizon. At grazing angles (a swimmer's or
// wader's eye, the sea seen from a beach) the reflected rays run almost level over the water and
// hit the nearby shore and sandbars: the voxel terrain has no Lumen surface cache, so those hits
// come back black, and Fresnel has already faded the transmitted bed. Kanpeki round 12: from the
// beach the calm far sea stayed dark until spreading ripples tilted the rays up into the sky.
// Tilting the normal toward up until the reflected ray is MinReflectUp (sine, ~5 degrees) above
// the horizon trades the (dark) shore reflection for sky. Real waves do much the same: at
// grazing angles you see mostly their sky-facing front slopes.
float3 Vc = normalize(Vcam);
[unroll] for (int r = 0; r < 4; ++r)
{
    float3 Rf = reflect(-Vc, Nw);
    float Up = dot(Rf, Nv);
    if (Up < MinReflectUp)
    {
        Nw = normalize(Nw + Nv * (MinReflectUp - Up + 0.01));
    }
}
RoughOut = lerp(Rough + 0.07 * saturate(Dist / 350.0), 0.55, Foam);
// The sun's glint off tilted ripples right under the eye drew a few pixels at the sun's radiance
// (half-float range), which bloom turned into red-orange half-discs along the frame's bottom edge
// (Kanpeki, PR 34 round 2: gone only with bloom off). A small roughness floor spreads the glint
// over a resolvable lobe (MinRough, AV.Water.MinRoughness).
RoughOut = max(RoughOut, MinRough);
// Never hand the renderer a NaN normal: Lumen's and TSR's histories would keep it (as black) for
// as long as the water stays on screen.
if (!all(isfinite(Nw)) || !isfinite(RoughOut) || !isfinite(OpacityOut))
{
    Nw = Nv;
    RoughOut = Rough;
    BaseOut = 0;
    OpacityOut = 0;
}
if (!all(isfinite(ScatterOut)))
{
    ScatterOut = ScatBase;
}
EmissiveOut = Foam * float3(0.82, 0.86, 0.88) * FoamLight * (FoamMode > 1.5 ? 1.0 : 0.0);
if (!all(isfinite(BaseOut)) || !all(isfinite(EmissiveOut)))
{
    BaseOut = 0;
    EmissiveOut = 0;
}
// Debug (AV.Water.DebugFoam): foam as glowing colour - red = the field's foam, green = the froth
// drawn - to see whether the camera is looking at foam at all and what the material makes of it.
if (DebugFoam > 0.0)
{
    BaseOut = 0;
    OpacityOut = 1;
    EmissiveOut = float3(RawFoam, Foam, 0.0) * DebugFoam;
}
// Debug (AV.Water.DebugFlat): the surface as a flat glowing magenta, to see where the mesh is.
if (DebugFlat > 0.0)
{
    Nw = Nv;
    BaseOut = float3(1, 0, 1);
    OpacityOut = 1;
    RoughOut = 1;
    EmissiveOut = float3(1, 0, 1) * DebugFlat;
}
return Nw;
"""


def underwater_hlsl():
    """Post-process for the underwater view (M_AVUnderwater), before bloom, pre-exposed scene colour.

    Inputs: Scene, SceneN (world normal), Rel (camera-relative pixel position, cm), UV (viewport),
    Time, and the parameters UAVWaterSubsystem::UpdateUnderwater sets every frame.
    """
    return r"""
struct AVUnderwaterFns
{
    float Chop;
    float T;
    float4 Wave(float3 P)
    {
""" + "\n".join("        " + line for line in waves_hlsl_arrays().strip().split("\n")) + r"""
        float h = 0;
        float3 g = 0;
        [unroll] for (int i = 0; i < AVNumWaves; ++i)
        {
            float3 K = Kc[i] * (6.2831853 / 1024.0);
            float w = sqrt(9.81 * length(K));
            float a = Am[i] * Chop;
            float ph = dot(K, P) - w * T;
            h += a * sin(ph);
            g += a * cos(ph) * K;
        }
        return float4(h, g);
    }
    float2 Hash2(float2 p)
    {
        float3 q = frac(p.xyx * float3(0.1031, 0.1030, 0.0973));
        q += dot(q, q.yzx + 33.33);
        return frac((q.xx + q.yz) * q.zy);
    }
    // Caustic network: light focused by the wavy surface gathers where Voronoi cells meet.
    float Caustic(float2 p)
    {
        float c = 0;
        [unroll] for (int l = 0; l < 2; ++l)
        {
            float2 q = p * (l == 0 ? 0.9 : 1.6) + (l == 0 ? float2(0, 0) : float2(17.3, -9.1));
            float2 i = floor(q);
            float2 f = frac(q);
            float f1 = 8.0, f2 = 8.0;
            [unroll] for (int y = -1; y <= 1; ++y)
            {
                [unroll] for (int x = -1; x <= 1; ++x)
                {
                    float2 o = float2(x, y);
                    float2 h = Hash2(i + o);
                    float2 pt = o + 0.5 + 0.38 * sin(T * (0.5 + 0.6 * h) + 6.2831853 * h);
                    float d = length(pt - f);
                    if (d < f1) { f2 = f1; f1 = d; }
                    else if (d < f2) { f2 = d; }
                }
            }
            // Thin, bright filaments (Kanpeki round 3: soft blobs read as a glow, not caustics).
            c += exp(-(f2 - f1) * 16.0);
        }
        return c * 0.5;
    }
};
AVUnderwaterFns F;
F.Chop = Chop;
F.T = Time;

float3 Up = normalize(WaterUp);
float DistCm = length(Rel);
float3 V = Rel / max(DistCm, 1e-3);
float Dist = DistCm * 0.01;
float3 C0 = TexOrigin;

// --- Above water: drops running off the visor after surfacing --------------------------------
float3 Above = Scene;
if (WetVisor > 0.001)
{
    float2 Offs = 0;
    float Mask = 0;
    [unroll] for (int l = 0; l < 2; ++l)
    {
        float2 Grid = float2(16.0, 9.0) * (l == 0 ? 1.0 : 1.9);
        float2 G = UV * Grid;
        float2 Cell = floor(G);
        float2 H = F.Hash2(Cell + l * 31.7);
        float Slide = frac(H.y + Time * (0.04 + 0.06 * H.x));
        float2 Cd = Cell + float2(0.2 + 0.6 * H.x, Slide);
        float2 D = (G - Cd) * float2(1.0, 0.75);
        float R = (0.16 + 0.22 * H.y) * WetVisor * step(0.35, H.x);
        float M = saturate(1.0 - length(D) / max(R, 1e-3));
        Offs += D * M * 0.012;
        Mask = max(Mask, M);
    }
    float3 Refr = SceneTextureLookup(ViewportUVToBufferUV(saturate(UV - Offs)), 14, false).rgb;
    Above = lerp(Scene, Refr, saturate(Mask * 1.6));
}
if (CamDepth < -3.0)
{
    return Above;
}

// --- Which side of the surface is this pixel's near point on (the meniscus when half in)? -----
float3 Near = V * 0.12;
float NearDepth = CamDepth - dot(Near, Up) + F.Wave(C0 + Near).x;
float Under = saturate(NearDepth * 40.0 + 0.5);
// AV.Water.MeniscusAbove: elimination switch for the waterline across the lens with the eye above water.
Under *= CamDepth < 0.0 ? MeniscusAbove : 1.0;
if (Under <= 0.0)
{
    return Above;
}

float Vup = dot(V, Up);
float3 Ext = Absorption + Scattering;
float3 Kd = Absorption * 1.2 + Scattering * 0.3;
float PreExp = View.PreExposure;
float SunUp = saturate(dot(SunDir, Up));
float3 Esun = SunE.rgb * SunUp * 0.97 * PreExp;
float3 Esky = SkyE.rgb * PreExp;

// Where the view ray meets the wavy surface from below (fixed-point on the wave height).
float Tsurf = 1e9;
if (Vup > 1e-3)
{
    float t = max(CamDepth, 0.0) / Vup;
    [unroll] for (int k = 0; k < 3; ++k)
    {
        t = max(CamDepth + F.Wave(C0 + V * t).x, 0.0) / Vup;
    }
    Tsurf = t;
}
bool bSurf = Tsurf < Dist;
float L = min(min(Dist, Tsurf), 400.0);
float3 Trans = exp(-Ext * L);

// In-scatter: daylight left at the mid-path depth, single-scattered toward the eye.
float DepthMid = max(CamDepth - Vup * L * 0.5, 0.0);
float3 Ed = (Esun + Esky) * exp(-Kd * DepthMid);
float3 Albedo = Scattering / Ext;
float3 Glow = Ed * Albedo * 0.0796;
float3 Inscatter = Glow * (1.0 - Trans);
float CosS = dot(V, -SunDirWater);
const float Gp = 0.8; // water scatters strongly forward
float Hg = (1.0 - Gp * Gp) / pow(max(1.0 + Gp * Gp - 2.0 * Gp * CosS, 1e-4), 1.5) * 0.0796;
Inscatter += Esun * exp(-Kd * DepthMid) * Scattering * Hg * (1.0 - Trans) / Ext;

// Light shafts: the caustic pattern projected along the refracted sun is constant along each
// ray of light, so sampling it along the view ray draws shafts that sway with the waves.
float3 T1 = normalize(cross(abs(SunDirWater.z) < 0.9 ? float3(0, 0, 1) : float3(1, 0, 0), SunDirWater));
float3 T2 = cross(SunDirWater, T1);
float Jit = F.Hash2(UV * 1931.0 + frac(Time) * 17.0).x;
float Lr = min(L, 45.0);
float3 Rays = 0;
[loop] for (int i = 0; i < 12; ++i)
{
    float s = (i + Jit) / 12.0 * Lr;
    float3 Q = C0 + V * s;
    float Dq = max(CamDepth - Vup * s, 0.0);
    float Cq = F.Caustic(float2(dot(Q, T1), dot(Q, T2)) * 0.7);
    Rays += exp(-Ext * s) * exp(-Kd * Dq) * (Cq * Cq) * exp(-Dq * 0.05);
}
Rays *= (Lr / 12.0) * Scattering * Hg * Esun * 0.8;

float3 Seen;
if (bSurf)
{
    // The surface from below: Snell's window onto the world above, total internal reflection
    // of the depths outside it, waves and interactive ripples bending both.
    float3 Ps = C0 + V * Tsurf;
    float4 W = F.Wave(Ps);
    float3 G = W.yzw - dot(W.yzw, Up) * Up;
    float3 N = normalize(Up - G);
    // Fine normals alias into dark swirls from depth (Kanpeki round 3 at 16 m): ripples (25 cm
    // cells) fade out by 12 m of slant range, and the wave tilt is limited to what the pixel resolves.
    N = normalize(Up + (N - Up) * (1.0 / (1.0 + Tsurf * 0.04)));
    if (RippleStrength > 0.5 && Tsurf < 12.0)
    {
        float3 Rr = V * (Tsurf * 100.0) - RippleCentreRel;
        float2 Ruv = float2(dot(Rr, RippleAxisX), dot(Rr, RippleAxisY)) * RippleInvSize + 0.5;
        float Edge = saturate(min(min(Ruv.x, 1.0 - Ruv.x), min(Ruv.y, 1.0 - Ruv.y)) * 12.0);
        float4 Rp = Texture2DSampleLevel(RipTex, RipTexSampler, saturate(Ruv), 0) * Edge * saturate(1.0 - Tsurf / 12.0);
        float3 Gr = RippleAxisX * Rp.g + RippleAxisY * Rp.b;
        N = normalize(N - (Gr - dot(Gr, N) * N));
    }
    float CosI = saturate(dot(V, N));
    float Sin2T = 1.333 * 1.333 * (1.0 - CosI * CosI);
    float3 Deep = Glow * 1.2;
    if (Sin2T >= 1.0)
    {
        Seen = Deep;
    }
    else
    {
        float CosT = sqrt(1.0 - Sin2T);
        float Rs = (1.333 * CosI - CosT) / (1.333 * CosI + CosT);
        float Rpp = (CosI - 1.333 * CosT) / (CosI + 1.333 * CosT);
        float Fr = saturate(0.5 * (Rs * Rs + Rpp * Rpp));
        float3 Nd = N - Up;
        float2 Off = clamp(float2(dot(Nd, CamRight), -dot(Nd, CamUp)) * 0.25, -0.04, 0.04);
        float3 Sky = SceneTextureLookup(ViewportUVToBufferUV(saturate(UV + Off)), 14, false).rgb;
        // The whole sky hemisphere is squeezed into the window: the sun shows as a hard, bright
        // disc along the refracted ray, and the horizon piles up into a bright rim at its edge.
        float3 Tr = refract(V, -N, 1.333);
        float SunCos = saturate(dot(normalize(Tr), SunDir));
        float SunDisc = smoothstep(0.99985, 0.99997, SunCos) * 40.0 + pow(SunCos, 900.0) * 3.0;
        float Rim = smoothstep(0.75, 0.98, Sin2T) * 0.6;
        Sky = Sky * (1.0 + Rim) + Esun * SunDisc * 0.05;
        Seen = Sky * (1.0 - Fr) + Deep * Fr;
    }
}
else
{
    // Geometry under water: daylight attenuated down to it, caustics on its sunlit faces.
    float3 Pw = C0 + V * Dist;
    float Dp = max(CamDepth - Vup * Dist, 0.0);
    float Cw = F.Caustic(float2(dot(Pw, T1), dot(Pw, T2)) * 0.7);
    float Lit = saturate(dot(normalize(SceneN), SunDir));
    float Shallow = exp(-Dp * 0.035) * saturate(Dp * 3.0);
    // Caustics are sharp near the surface and blur with depth (the focus spreads). The pattern
    // redistributes light (bright filaments, darker cells) rather than only adding it, which is
    // what makes it read on a bed 20 m down (Kanpeki round 4: faint lines on plain blue).
    float Cc = pow(saturate(Cw), lerp(3.0, 1.6, saturate(Dp / 40.0)));
    Seen = Scene * exp(-Kd * Dp) * lerp(1.0, 0.45 + 4.0 * Cc, Lit * Shallow);
}
float3 Result = Seen * Trans + Inscatter + Rays;
// Keep the scene colour finite and below half-float range (the sun disc is very bright).
Result = all(isfinite(Result)) ? min(Result, 60000.0) : Above;
return lerp(Above, Result, Under);
"""


UNDERWATER_SCALARS = (("CamDepth", -10.0), ("Chop", 0.25), ("WetVisor", 0.0), ("RippleInvSize", 1.0 / 4800.0),
                      ("RippleStrength", 0.0), ("MeniscusAbove", 1.0))
UNDERWATER_VECTORS = (("WaterUp", (0.0, 0.0, 1.0)), ("TexOrigin", (0.0, 0.0, 0.0)), ("SunDir", (0.3, 0.2, 0.93)),
                      ("SunDirWater", (0.2, 0.1, -0.97)), ("SunE", (100000.0, 98000.0, 95000.0)),
                      ("SkyE", (12000.0, 16000.0, 22000.0)), ("Absorption", (0.35, 0.065, 0.035)),
                      ("Scattering", (0.004, 0.016, 0.022)), ("CamRight", (0.0, 1.0, 0.0)), ("CamUp", (0.0, 0.0, 1.0)),
                      ("RippleCentreRel", (0.0, 0.0, 0.0)), ("RippleAxisX", (1.0, 0.0, 0.0)), ("RippleAxisY", (0.0, 1.0, 0.0)))
