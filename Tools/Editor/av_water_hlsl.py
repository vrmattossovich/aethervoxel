# Copyright AetherVoxel. All rights reserved.
"""
av_water_hlsl.py - HLSL for the water materials, shared by av_setup_environment.py.

Plain Python (no unreal import), so Tools/check_water_hlsl.py can run in CI: the wave table is read
from the C++ physics header and must match what AVPlayer and AVRender's physics sample.
"""

import math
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


def ripples():
    """The shading-only ripples: (cycles x, y, z per 1024 m, phase), longest first. Directions are
    spread over the sphere, so every part of the planet sees most of them along its surface."""
    out = []
    n = 22
    for i in range(n):
        wavelength = 1.9 * (0.09 / 1.9) ** (i / (n - 1.0))
        z = 1.0 - 2.0 * ((i * 0.7548776662 + 0.21) % 1.0)  # R2 sequence: even, never repeating
        a = 2.0 * math.pi * ((i * 0.5698402910 + 0.63) % 1.0)
        r = math.sqrt(1.0 - z * z)
        k = 1024.0 / wavelength
        out.append((int(round(r * math.cos(a) * k)), int(round(r * math.sin(a) * k)), int(round(z * k)), (i * 2.399963) % (2.0 * math.pi)))
    return out


def ripples_hlsl_array():
    rip = ripples()
    return ("static const int AVNumRipples = %d;\n" % len(rip)
            + "static const float4 Rc[%d] = {%s};\n" % (len(rip), ", ".join("float4(%d, %d, %d, %.4f)" % r for r in rip)))


def swell():
    """The far sea: (cycles x, y, z per 65536 m, phase), 220 to 7 m long. Directions even over the sphere."""
    out = []
    n = 32
    for i in range(n):
        wavelength = 220.0 * (7.0 / 220.0) ** (i / (n - 1.0))
        z = 1.0 - 2.0 * ((i * 0.7548776662 + 0.43) % 1.0)
        a = 2.0 * math.pi * ((i * 0.5698402910 + 0.17) % 1.0)
        r = math.sqrt(1.0 - z * z)
        k = 65536.0 / wavelength
        out.append((int(round(r * math.cos(a) * k)), int(round(r * math.sin(a) * k)), int(round(z * k)), (i * 2.399963 + 1.0) % (2.0 * math.pi)))
    return out


def swell_hlsl_array():
    sw = swell()
    return ("static const int AVNumSwell = %d;\n" % len(sw)
            + "static const float4 Sc[%d] = {%s};\n" % (len(sw), ", ".join("float4(%d, %d, %d, %.4f)" % r for r in sw)))


def water_wpo_hlsl():
    # Vertex displacement along the normal: h = sum a sin(K.P - w t). Physics samples the same h
    # (fade 1). The grid's cells are about a tenth of the distance wide, so each wave fades out
    # before there are fewer than about three cells to it (D k = 20): beyond that its height at the
    # vertices was random, and jumped every time the grid followed the camera. The shading, which
    # works per pixel, keeps the wave much farther.
    return waves_hlsl_arrays() + r"""
float3 Pm = LocalCm * 0.01 + Org;
float D = Dist * 0.01;
float H = 0;
[unroll] for (int i = 0; i < AVNumWaves; ++i)
{
    float3 K = Kc[i] * (6.2831853 / 1024.0);
    float k = length(K);
    float w = sqrt(9.81 * k);
    H += Am[i] * Chop * exp(-D * k / 250.0 - (D * k) * (D * k) / 400.0) * sin(dot(K, Pm) - w * T);
}
return normalize(N) * (H * 100.0);
"""


# Members of a struct: a hash and value noise, for the surface and the water body.
VALUE_NOISE_HLSL = r"""    float Hash(int3 C)
    {
        uint3 v = uint3(C) * 1664525u + 1013904223u; // pcg3d
        v.x += v.y * v.z;
        v.y += v.z * v.x;
        v.z += v.x * v.y;
        v ^= v >> 16u;
        v.x += v.y * v.z;
        return float(v.x >> 8u) / 16777216.0;
    }
    // Value noise, 0..1, on cells of Cell metres (a power of two, so the pattern meets itself where P wraps at 65536 m).
    // Cells smaller than the pixel's footprint fade to the mean.
    float Noise(float3 P, float Cell, float Print)
    {
        float Seen = saturate(1.6 - 2.0 * Print / Cell);
        [branch] if (Seen <= 0.0)
        {
            return 0.5;
        }
        float3 Q = P / Cell;
        float3 I = floor(Q), f = Q - I;
        f = f * f * f * (f * (f * 6.0 - 15.0) + 10.0);
        int3 A = int3(I);
        int Mask = int(65536.0 / Cell + 0.5) - 1;
        float4 X;
        [unroll] for (int k = 0; k < 4; ++k)
        {
            int2 Yz = int2(k & 1, k >> 1);
            X[k] = lerp(Hash((A + int3(0, Yz)) & Mask), Hash((A + int3(1, Yz)) & Mask), f.x);
        }
        return lerp(0.5, lerp(lerp(X.x, X.y, f.y), lerp(X.z, X.w, f.y), f.z), Seen);
    }
"""

LAKE_SHARE_HLSL = r"""// How much this is lake water: 1 on lakes, and on the sea's own sheet wherever the inland map (AVInlandWater.h)
// says it only fills a hollow or a cave on land. Those ponds are most of the "lakes" seen from the air.
float LakeT = saturate(Lake);
// Small ponds on land are murky: as clear as a lake, a hand's depth of water was a green stain on the sand without an
// edge (Kanpeki, 2026-12-25). Denser at the same colour; the map gives large, clear waters 0.35.
float Murk = 1.0;
if (InlOn > 0.5)
{
    float3 Ri = WP - InlC;
    float2 Iuv = float2(dot(Ri, InlAX), dot(Ri, InlAY)) * InlInv + 0.5;
    float InlEdge = saturate(min(min(Iuv.x, 1.0 - Iuv.x), min(Iuv.y, 1.0 - Iuv.y)) * 20.0);
    float Pond = Texture2DSampleLevel(InlTex, InlTexSampler, saturate(Iuv), 0).r * InlEdge;
    LakeT = max(LakeT, Pond);
    Murk = lerp(1.0, 4.0, smoothstep(0.5, 1.0, Pond));
}
"""


def water_body_hlsl():
    """What light does inside the water: scattering (returned) and absorption (AbsOut), per centimetre.

    A node of its own on purpose. The Single Layer Water output compiles each of its inputs into a function of its own, so
    whatever feeds two of them runs once more for each: wired to the surface node, all its waves and noises ran three times
    per pixel (Kanpeki 2026-12-25: 5 ms from 600 m up). Keep it small, and never wire the surface node to that output.
    """
    return r"""
struct AVBodyFns
{
""" + VALUE_NOISE_HLSL + r"""};
AVBodyFns AVBody;
""" + LAKE_SHARE_HLSL + r"""// The water's own colour drifts over kilometres. A pixel of the sea is never wide enough to need this noise filtered.
float Tone = AVBody.Noise(LocalCm * 0.01 + OrgWide, 8192.0, 0.0);
// Everything counts per metre; the engine takes these two per centimetre. Unscaled (CoefScale 1, until 2026-12-25)
// the sea was a hundred times too dense: it hid its bed from the first centimetres and every coast was a cut-out.
AbsOut = lerp(AbsC, LakeAbs, LakeT) * lerp(0.88, 1.14, Tone) * Murk * CoefScale;
return lerp(ScatBase, LakeScat, LakeT) * lerp(1.12, 0.88, Tone) * Murk * CoefScale;
"""


def water_shade_hlsl():
    # Normal from the analytic wave gradient plus the interactive ripple texture (height, slope,
    # foam from AVRender's ripple field), and foam: churned water plus whitecaps in high seas.
    return waves_hlsl_arrays() + ripples_hlsl_array() + swell_hlsl_array() + r"""
struct AVFoamFns
{
""" + VALUE_NOISE_HLSL + r"""    // How much of a wave survives in a pixel. Step is its phase from one pixel to the next, along the view
    // and across it. A third gone at 6 pixels a wave, nothing left at two (where it would shimmer).
    float Keep(float2 Step)
    {
        return exp(-0.4 * dot(Step, Step));
    }
    // Three such noises for the price of one: the same cells, and one hash gives all three.
    float3 Noise3(float3 P, float Cell, float Print)
    {
        float Seen = saturate(1.6 - 2.0 * Print / Cell);
        [branch] if (Seen <= 0.0)
        {
            return 0.5;
        }
        float3 Q = P / Cell;
        float3 I = floor(Q), f = Q - I;
        f = f * f * f * (f * (f * 6.0 - 15.0) + 10.0);
        int3 A = int3(I);
        int Mask = int(65536.0 / Cell + 0.5) - 1;
        float3 Sum = 0;
        [unroll] for (int k = 0; k < 8; ++k)
        {
            int3 C = int3(k & 1, (k >> 1) & 1, k >> 2);
            uint3 v = uint3((A + C) & Mask) * 1664525u + 1013904223u; // pcg3d
            v.x += v.y * v.z;
            v.y += v.z * v.x;
            v.z += v.x * v.y;
            v ^= v >> 16u;
            v.x += v.y * v.z;
            v.y += v.z * v.x;
            v.z += v.x * v.y;
            float3 W = lerp(1.0 - f, f, float3(C));
            Sum += float3(v >> 8u) * (W.x * W.y * W.z);
        }
        return lerp(0.5, Sum / 16777216.0, Seen);
    }
    float2 Hash2(float2 p)
    {
        // Whole numbers in, integer arithmetic (pcg2d): a cell gets the same point whichever neighbour asks. The sine hash
        // used before rounded differently from one unrolled neighbour to the next, which cut patterns along the cell borders.
        uint2 v = uint2(int2(p));
        v = v * 1664525u + 1013904223u;
        v.x += v.y * 1664525u;
        v.y += v.x * 1664525u;
        v ^= v >> 16u;
        v.x += v.y * 1664525u;
        v.y += v.x * 1664525u;
        v ^= v >> 16u;
        return float2(v >> 8u) / 16777216.0;
    }
    // Distances to the nearest and second-nearest Voronoi points (cell units).
    float2 Vor(float2 P)
    {
        float2 I = floor(P);
        float2 Fr = P - I;
        float F1 = 9.0, F2 = 9.0;
        [unroll] for (int y = -1; y <= 1; ++y)
        {
            [unroll] for (int x = -1; x <= 1; ++x)
            {
                float2 O = float2(x, y);
                float D = length(O + Hash2(I + O) - Fr);
                F2 = D < F1 ? F1 : min(F2, D);
                F1 = min(F1, D);
            }
        }
        return float2(F1, F2);
    }
    // The ripple field at uv: bilinear, or as a cubic B-spline (smooth slopes and curvature) from four bilinear taps.
    float4 Ripple(Texture2D Tex, SamplerState Smp, float2 uv, float Texel, bool bCubic)
    {
        [branch] if (!bCubic)
        {
            return Tex.SampleLevel(Smp, saturate(uv), 0);
        }
        float2 P = uv / Texel - 0.5;
        float2 I = floor(P), f = P - I, g = 1.0 - f;
        float2 W0 = g * g * g / 6.0, W3 = f * f * f / 6.0;
        float2 W1 = 2.0 / 3.0 - 0.5 * f * f * (2.0 - f);
        float2 S0 = W0 + W1, S1 = 1.0 - S0;
        float2 T0 = (I - 0.5 + W1 / S0) * Texel, T1 = (I + 1.5 + W3 / S1) * Texel;
        return (Tex.SampleLevel(Smp, saturate(float2(T0.x, T0.y)), 0) * S0.x + Tex.SampleLevel(Smp, saturate(float2(T1.x, T0.y)), 0) * S1.x) * S0.y
             + (Tex.SampleLevel(Smp, saturate(float2(T0.x, T1.y)), 0) * S0.x + Tex.SampleLevel(Smp, saturate(float2(T1.x, T1.y)), 0) * S1.x) * S1.y;
    }
};
AVFoamFns AVFoam;
float3 Pm = LocalCm * 0.01 + Org;
float3 Pw = LocalCm * 0.01 + OrgWide; // the same place in a space that repeats after 65 km instead of 1
float3 Nv = normalize(N);
float Dist = Depth * 0.01;
// The pixel on the water, in metres: across the view, and along it, where a slanting view stretches it many times.
float3 Vn = normalize(Vcam);
float CosV0 = saturate(dot(Vn, Nv));
float3 ToEye = Vn - Nv * dot(Vn, Nv);
ToEye /= max(length(ToEye), 1e-4);
float3 Across = cross(Nv, ToEye);
float PrintB = Dist * 2.0 / max(abs(View.ViewToClip[0][0]) * View.ViewSizeAndInvSize.x, 1.0);
float PrintA = PrintB / max(CosV0, 0.02);
""" + LAKE_SHARE_HLSL + r"""float3 AbsMix = lerp(AbsC, LakeAbs, LakeT);
float3 G = 0;
float H = 0, Hmax = 0, LostWaves = 0;
// Away: past 40 m from the eye nobody can compare the shading with the surface they swim in, and it may add what the
// six physics waves lack. Under the eye the sum stays exactly the physics' waves.
float Away = saturate((Dist - 40.0) / 160.0);
// Gusts and calms, from 250 m to several km wide: they roughen or smooth the short waves in patches, the first thing one
// sees of a sea from a height. Tone: the water's own colour drifts over kilometres (as in water_body_hlsl).
float Tone = AVFoam.Noise(Pw, 8192.0, PrintA);
float3 Warp = float3(Tone, 1.0 - Tone, Tone) * 900.0;
// The two finer noises serve three times: here, and below as the far sea's wave groups and the wandering of its crests.
float3 Wide = AVFoam.Noise3(Pw + Warp + 0.6 * T, 512.0, PrintA), Close = AVFoam.Noise3(Pw - 1.1 * T, 128.0, PrintA);
float Patch = 0.45 * AVFoam.Noise(Pw + Warp, 2048.0, PrintA) + 0.33 * Wide.x + 0.22 * Close.x;
float Rv = lerp(0.35, 1.65, smoothstep(0.3, 0.7, Patch)); // share of the mean slope variance here
AbsMix *= lerp(0.88, 1.14, Tone) * Murk;
// Six waves seen from the air are a regular grid. Away from the eye their crests bend over ~200-500 m and each wave
// comes and goes in groups, as real swell does.
float3 Slow = Pw * (6.2831853 / 65536.0);
float3 Bend = float3(sin(dot(Slow, float3(131, -93, 117)) + 0.4) + 0.6 * sin(dot(Slow, float3(-189, 157, 223)) + 2.1),
                     sin(dot(Slow, float3(-103, 139, 97)) + 1.7) + 0.6 * sin(dot(Slow, float3(241, 131, -179)) + 0.3),
                     sin(dot(Slow, float3(149, 91, -113)) + 2.9) + 0.6 * sin(dot(Slow, float3(-139, -211, 199)) + 1.2)) * (14.0 * Away);
// Few waves with straight crests weave a cloth. Two noises shift their phases, each wave's by its own mix, so crests
// break off after a few lengths, as in a real short-crested sea.
// The ripples are shading only, so theirs may start sooner: at 50 m two of them drew a cross-hatch.
float4 Torn4 = 0;
float AwayRipple = saturate((Dist - 10.0) / 25.0);
[branch] if (AwayRipple > 0.0)
{
    float3 Coarse = AVFoam.Noise3(Pw, 32.0, PrintA), Small = AVFoam.Noise3(Pw, 8.0, PrintA);
    Torn4 = float4(Coarse.xy, Small.xy) * 2.0 - 1.0;
    Torn4 *= float4(Away, Away, AwayRipple, AwayRipple);
}
float AllWaves = 0; // slope variance of everything that could be drawn from close by
[unroll] for (int i = 0; i < AVNumWaves; ++i)
{
    float3 K = Kc[i] * (6.2831853 / 1024.0);
    float k = length(K);
    float w = sqrt(9.81 * k);
    // The bent crests run up to 1.5 times as dense as the straight ones.
    float a = Am[i] * Chop * AVFoam.Keep(float2(dot(K, ToEye) * PrintA, dot(K, Across) * PrintB) * (1.0 + 0.5 * Away));
    // The wind has too little room on a lake to raise the sea's swell: only waves up to a few metres
    // long live there. From the air the long ones drew rows of white dashes across every lake (each
    // crest mirrored a cloud). Near the eye they stay: there they are the waves the swimmer feels.
    // A large, clear lake (LakeT 0.35) is still far too small for swell.
    float Short = 1.0 - saturate(LakeT * 3.0) * Away * saturate((6.2831853 / k - 4.0) / 6.0);
    a *= 1.0 - saturate(LakeT * 3.0) * Away * saturate((6.2831853 / k - 4.0) / 6.0);
    float Group = sin(dot(Slow, float3(521 + 193 * i, 331 - 257 * i, 199 * i - 443)) - 0.03 * T + 1.9 * i) * sin(dot(Slow, float3(251 * i - 577, 449 + 131 * i, 383 - 317 * i)) + 2.7 * i);
    a *= 1.0 + 0.9 * Away * Group;
    a *= 1.0 - 0.5 * Away; // six waves draw a lattice; from afar the many of the far sea below take over
    float ph = dot(K, Pm + Bend * float3(sin(2.4 * i + 0.9), sin(1.7 * i + 2.2), sin(3.1 * i + 4.2))) - w * T
             + dot(Torn4.xy, float2(sin(2.0 * i + 0.3), cos(2.0 * i + 0.3))) * 2.5;
    G += a * cos(ph) * K;
    H += a * sin(ph);
    Hmax += a;
    float Full = Am[i] * Chop * Short;
    AllWaves += 0.5 * k * k * Full * Full;
    LostWaves += 0.5 * k * k * max(Full * Full - a * a, 0.0);
}
// The far sea: 9 to 300 m long, in the shading only and only from afar. The physics' six waves end at 26 m, so from 1 km up
// the sea was a blank sheet, and six are too few: lit by the sun they drew the lines of a fingerprint. Each wave runs
// with the wind (turned round if its own direction is against it; one square to the wind has no height, so nothing
// jumps as the wind turns), bends over kilometres and comes in groups.
float Open = Away * (1.0 - saturate(LakeT * 3.0));
[branch] if (Open > 0.0)
{
    float3 Bend2 = float3(sin(dot(Slow, float3(41, -29, 37)) + 1.1) + 0.45 * sin(dot(Slow, float3(-83, 71, 97)) + 0.2),
                          sin(dot(Slow, float3(-31, 47, 23)) + 2.6) + 0.45 * sin(dot(Slow, float3(103, -61, 79)) + 1.9),
                          sin(dot(Slow, float3(53, 19, -43)) + 0.7) + 0.45 * sin(dot(Slow, float3(-67, 89, 73)) + 2.8)) * 45.0;
    float Sea = 0.35 + 0.65 * min(Chop, 1.6);
    // From high up only a few of these are longer than a pixel, and few straight wave trains weave a cloth. Two noises a few
    // wave lengths wide shift each wave's phase by its own mix, so its crests are short and wander.
    float4 Tear = float4(Wide.xy, Close.xy) * 2.0 - 1.0;
    float2 Pack = float2(Wide.z, Close.z) * 2.0 - 1.0; // the groups they come in
    [unroll] for (int s = 0; s < AVNumSwell; ++s)
    {
        float3 Ks = Sc[s].xyz * (6.2831853 / 65536.0);
        float ks = length(Ks);
        float Down = dot(Ks - Nv * dot(Ks, Nv), WindWay) / ks;
        float Trains = clamp(1.0 + 1.4 * dot(Pack, float2(sin(1.3 * s + 0.4), cos(1.3 * s + 0.4))), 0.1, 2.0);
        float S0 = 0.045 * Sea * max(Down * Down - 0.05, 0.0) * Trains * Open;
        float Ss = 0.0;
        [branch] if (S0 > 0.001) // about a third run across the wind and are left out
        {
            Ss = max(S0 * AVFoam.Keep(float2(dot(Ks, ToEye) * PrintA, dot(Ks, Across) * PrintB) * 1.25) - 0.001, 0.0);
        }
        [branch] if (Ss > 0.0)
        {
            float3 Own = float3(sin(2.4 * s + 0.5), sin(1.7 * s + 2.0), sin(3.1 * s + 4.0)); // bends its own way, or all crests would wind together
            float phs = dot(Ks, Pw + Bend2 * Own) - (Down < 0.0 ? -1.0 : 1.0) * sqrt(9.81 * ks) * T + Sc[s].w;
            float Long = saturate(1.6 - 0.032 * 6.2831853 / ks); // 1 for waves up to 20 m, 0 from 50 m
            phs += dot(lerp(Tear.xy, Tear.zw, Long), float2(sin(2.0 * s + 0.7), cos(2.0 * s + 0.7))) * 7.0;
            phs += dot(Torn4.xy, float2(sin(2.9 * s + 1.1), cos(2.9 * s + 1.1))) * 2.5 * saturate(2.0 - 0.0625 * 6.2831853 / ks); // under 16-32 m
            G += Ks / ks * (Ss * cos(phs));
            H += 0.5 * Ss / ks * sin(phs);
            Hmax += 0.5 * Ss / ks;
        }
        AllWaves += 0.5 * S0 * S0;
        LostWaves += 0.5 * (S0 * S0 - Ss * Ss);
    }
}
// Short gravity and capillary ripples below the wave table (1.9 m down to 9 cm): shading-side
// slope only. 22 plane waves with whole cycles per 1024 m per axis, so the pattern runs on across
// chunk seams and the texture-space wrap. Each one is a pointed crest (the slope of exp(sin - 1))
// and shifts the place the next, shorter one is read, which breaks the lattice a plain sum of
// sines draws. Gusts tens of metres wide roughen and smooth the water in patches (cat's paws).
// A ripple fades out as it nears the size of a pixel, and the slope it no longer draws is kept as
// variance below.
float Gust = 0.75 + 0.25 * sin(dot(float3(19, -7, 13) * (6.2831853 / 1024.0), Pm) + 0.11 * T)
                  * sin(dot(float3(-11, 23, 17) * (6.2831853 / 1024.0), Pm) - 0.07 * T + 1.3)
           + 0.2 * sin(dot(float3(47, 31, -39) * (6.2831853 / 1024.0), Pm) - 0.23 * T);
Gust = lerp(Gust, sqrt(Rv) * 0.8, Away); // from afar the wide patches; these repeat every kilometre
float Cap = (0.3 + 0.7 * saturate(Chop)) * max(Gust, 0.25);
float Lost = 0; // slope variance too small to draw
float AllRipples = 0;
[branch] if (PrintB * (1.0 + AwayRipple) < 0.9) // the longest is 1.9 m
{
    float3 Pr = Pm;
    // Lumen mirrors the sky sharply in every facet: ripples a few pixels long cut the clouds' mirror image into a hatch
    // (Kanpeki, 60 m up). Away from the eye they fade at twice the length.
    float Coarser = 1.0 + AwayRipple;
    [unroll] for (int j = 0; j < AVNumRipples; ++j)
    {
        float3 Kj = Rc[j].xyz * (6.2831853 / 1024.0);
        float kj = length(Kj);
        float wj = sqrt(9.81 * kj + 0.074 / 1025.0 * kj * kj * kj); // gravity-capillary dispersion
        float Aj = 0.075 * Cap;
        AllRipples += Aj * Aj * 0.13; // 0.13: mean square of Sj, times 2/3 for the tangent part
        // Too short for a pixel: Keep would leave under 3 % of it.
        float Seen = 0.0;
        [branch] if (kj * PrintB * Coarser < 3.0)
        {
            float phj = dot(Kj, Pr) - wj * T + Rc[j].w + dot(Torn4.zw, float2(sin(2.0 * j + 0.3), cos(2.0 * j + 0.3))) * 6.0;
            float Sj = exp(sin(phj) - 1.0) * cos(phj);
            Seen = max(AVFoam.Keep(float2(dot(Kj, ToEye) * PrintA, dot(Kj, Across) * PrintB) * Coarser) - 0.03, 0.0) / 0.97;
            float3 Dj = Kj / kj;
            G += Dj * (Sj * Aj * Seen);
            Pr += Dj * (Sj * 0.16 / kj);
        }
        Lost += Aj * Aj * 0.13 * (1.0 - Seen * Seen);
    }
}
else
{
    AllRipples = AVNumRipples * 0.13 * 0.075 * 0.075 * Cap * Cap;
    Lost = AllRipples;
}
// What the wind makes and nobody draws: waves shorter than 9 cm. Measured seas have a slope variance of
// 0.003 + 0.00512 U (Cox and Munk 1954, U the wind in m/s); what the waves above fall short of it is added once a pixel
// is wide enough to hide such waves.
float Wind = max(WindMs, 2.5) * (1.0 - 0.3 * LakeT);
Lost += max((0.003 + 0.00512 * Wind) * Rv - AllWaves - AllRipples, 0.0) * saturate((PrintB - 0.01) / 0.06);
Lost += LostWaves;
G -= dot(G, Nv) * Nv;
// Of the slopes too small to draw, the eye sees more of those that face it, and at a low angle hardly any other: the sea
// toward the horizon mirrors the sky well above it and is darker than a flat mirror would be. This is the mean slope
// toward the eye over all facets in view, for Gaussian slopes of deviation Sg per axis: Sg^2 F / (c F + Sg f) with
// c = cot of the view angle, F and f the normal distribution and density at c / Sg.
float Sg = sqrt(max(0.5 * Lost, 1e-8));
float Cot = CosV0 / max(sqrt(1.0 - CosV0 * CosV0), 1e-3);
float Zc = min(Cot / Sg, 8.0);
float Fz = 1.0 / (1.0 + exp(-1.702 * Zc));
float Facing = Sg * Fz / (Zc * Fz + 0.39894 * exp(-0.5 * Zc * Zc));
float3 Nw = normalize(Nv - G + ToEye * Facing);
float Foam = 0;
float3 CausticEmissive = 0;
float CausticDebug = 0;
if (RipOn > 0.5)
{
    float3 R = WP - RipC;
    float2 uv = float2(dot(R, RipAX), dot(R, RipAY)) * RipInv + 0.5;
    float Edge = saturate(min(min(uv.x, 1.0 - uv.x), min(uv.y, 1.0 - uv.y)) * 12.0);
    // Near the eye the 25 cm cells are magnified: a cubic B-spline, because plain filtering creases at every cell.
    bool bSmooth = Dist < 12.0;
    float4 Rp = AVFoam.Ripple(RipTex, RipTexSampler, uv, RipTexel, bSmooth) * Edge;
    float3 Gr = (RipAX * Rp.g + RipAY * Rp.b) * RipNrm;
    Gr -= dot(Gr, Nw) * Nw;
    Nw = normalize(Nw - Gr);
    Foam = Rp.a * RipFoamS;
    // Ripple caustics on the bed: a ripple crest is a weak lens that gathers the sun onto the
    // sand under it, so rings show on a shallow bed as bright bands (in clear shallows that is how
    // you see them; their tilt alone barely moves the sky's reflection: Kanpeki, PR 34, no rings at
    // push 1-1.6). Thin-lens estimate for a high sun: a bed d metres down gets
    // I = 1 / (1 + d (1 - 1/n) lap h), lap h the surface curvature from the slope texture's
    // differences, scaled by the direct sun's share of the light (CausticSun), faded with distance
    // and at the field's edge. RipCaus (AV.Water.RippleCaustics) is the gain, 0 = off.
    // The bright bands are drawn as emissive: the extra sunlight a focused band puts on the bed
    // (irradiance / pi x the sand's albedo, CausticTint 1; 0 = round 2's grey 0.45), dimmed by the
    // water it crosses down and back up. (Single Layer Water's Color Scale Behind Water did nothing
    // here: Kanpeki PR 40 rounds 1-2.) CausticCrisp raises the excess to that power around 0.5 (its limit),
    // which narrows the bands toward the crest lines the 25 cm field blurs (round 2: soft, wide,
    // milky bands; 1 = that look).
    if (RipCaus > 0.0)
    {
        float2 Dt = float2(RipTexel, 0);
        float Lap = (AVFoam.Ripple(RipTex, RipTexSampler, uv + Dt.xy, RipTexel, bSmooth).g - AVFoam.Ripple(RipTex, RipTexSampler, uv - Dt.xy, RipTexel, bSmooth).g
                   + AVFoam.Ripple(RipTex, RipTexSampler, uv + Dt.yx, RipTexel, bSmooth).b - AVFoam.Ripple(RipTex, RipTexSampler, uv - Dt.yx, RipTexel, bSmooth).b)
                  / max(2.0 * RipTexel / max(RipInv * 100.0, 1e-6), 1e-3);
        float Focus = 1.0 / max(0.35, 1.0 + BedDepth * 0.25 * Lap * RipCaus);
        float Fade = Edge * saturate(1.0 - Dist / 30.0) * saturate(CausticSun);
        float Cs = lerp(1.0, clamp(Focus, 0.5, 2.2), Fade);
        float Excess = max(Cs - 1.0, 0.0);
        float CrispP = max(CausticCrisp, 1.0);
        // No more than half as much light again: the steep bow wave of a sprint in 1 m of water reached five times that over
        // half a metre, a white sheet ahead of the swimmer. A real focus that strong is a hair-thin line, which the 25 cm field cannot hold.
        Excess = pow(min(Excess, 0.5), CrispP) * pow(0.5, 1.0 - CrispP);
        float3 BedAlbedo = lerp(float3(0.45, 0.45, 0.45), float3(0.55, 0.47, 0.33), saturate(CausticTint));
        // Seen from above, the band reaches the eye only through the surface: times the
        // transmittance (1 - Fresnel, Schlick with water's F0 0.02) and dimmed along the refracted
        // path back up (d / cos t, Snell with n = 1.33). Emissive skips the surface's own Fresnel,
        // so without this the bands glowed at full strength at grazing angles: a bright turquoise
        // sheet (sand light through red-absorbing water) laid over the sky's reflection a few
        // metres out (Kanpeki PR 40 round 3, eye 15 cm above a flat sea).
        float CosV = saturate(dot(normalize(Vcam), Nv));
        // CausticFres (AV.Water.CausticFresnel) 0 = PR 40's look, for A/B.
        float Tr = lerp(1.0, 1.0 - (0.02 + 0.98 * pow(1.0 - CosV, 5.0)), saturate(CausticFres));
        float CosT = sqrt(saturate(1.0 - (1.0 - CosV * CosV) / 1.7689));
        CausticEmissive = Excess * Tr * FoamLight * BedAlbedo * exp(-AbsMix * BedDepth * lerp(2.0, 1.0 + 1.0 / max(CosT, 0.6), saturate(CausticFres)));
        CausticDebug = Cs - 1.0;
    }
}
Foam = saturate(Foam + smoothstep(0.55, 0.95, H / max(Hmax, 1e-3)) * saturate(Chop - 0.9) * 0.7 * (1.0 - Away));
// Foam is froth: white bubble patches with clear water between them, not a haze. Fed straight to
// the scattering, thin foam spread over a wake tinted metres of water a milky pale green (Kanpeki,
// PR 34 round 1); a sine pattern of ~0.5 m cells drew soft white blobs (round 3). The froth is now
// built at bubble scale and checked offline from the wader's eye before Kanpeki
// (Docs/Water.md, "The wake's look"): holes are the interiors of ~0.22 m Voronoi cells, their
// rims roughened by ~4.5 cm bubbles; foam over ~0.25 closes the cells into sheets with holes,
// thinner foam leaves flecks clustered along the cell rims, and under ~0.05 nothing. Past ~8 m
// the bubbles are under a pixel, so it fades to an even, sparser coverage. FoamCrisp
// (AV.Water.FoamCrisp) blends back to the smooth field for A/B.
float RawFoam = Foam;
// Foam under 0.002 is not worth the froth pattern, and must then draw nothing either: left as it was, it lay on the
// water as a faint haze that ended where the froth took over (which is empty until 0.04), a thin curved line with a
// dark inner side around a wader's trail (Kanpeki, PR 50).
if (Foam <= 0.002)
{
    Foam *= 1.0 - saturate(FoamCrisp);
}
else if (FoamCrisp > 0.0)
{
    float2 Fuv = float2(dot(Pm, RipAX), dot(Pm, RipAY)) + float2(0.013, 0.007) * T;
    // Bent cells: straight Voronoi sides read as beige paper scraps from a swimmer's eye (Kanpeki, PR 50).
    float2 Fine = Fuv; // the small bubbles stay round
    Fuv += 0.022 * sin(Fuv.yx * float2(31.0, 29.0) + 2.0 * sin(Fuv * float2(17.0, 19.0)))
         + 0.009 * sin(Fuv.yx * float2(83.0, 79.0) + Fuv * float2(41.0, -47.0));
    // Each size of bubble is drawn only while the pixel is small enough for it (under a quarter of it: all of it, over
    // two thirds: its average). Finer than that they flicker from pixel to pixel, and temporal upsampling turns the
    // flicker of a moving view into hard, stepped blocks (Kanpeki, 2026-12-26, a wader's own wake 2 to 5 m away).
    // Bubbles of ~1 cm gnaw the patches' edges and leave dark water in their middles.
    float Micro = saturate((4.0 - Dist) / 2.5) * saturate(1.6 - 2.4 * PrintA / 0.011);
    float Mid = saturate(1.6 - 2.4 * PrintA / 0.045);
    float2 C = float2(0.45, 0.45);
    [branch] if (Micro > 0.0)
    {
        C = AVFoam.Vor(Fine / 0.011 + float2(7.9, 5.1));
    }
    float Gnaw = Micro * (C.x - 0.45);
    float2 A = AVFoam.Vor(Fuv / 0.22);
    float2 B = float2(0.45, 0.75); // their average
    [branch] if (Mid > 0.0)
    {
        B = AVFoam.Vor(Fuv / 0.045 + float2(3.7, 1.3));
    }
    float E = A.y - A.x;
    float Lacy = E + 0.35 * (Mid * (B.x - 0.4)) + 0.3 * Gnaw;
    // Sheets close the cells as foam thickens, but never all of them: foam is capped at 0.75 here
    // so merged patches keep holes (round 4: near the eye thick foam merged into one white mass).
    // Their edge is never narrower than a pixel and a half, and thin foam runs out past it: a film, not a cut-out.
    float Full = -0.18 + 0.85 * min(Foam, 0.75) - Lacy;
    float Sheet = smoothstep(-0.5, 0.5, Full / max(0.10, 1.5 * PrintA / 0.11));
    Sheet = max(Sheet, 0.22 * saturate(1.0 + Full / 0.35));
    float Dot = 0.08 + 0.35 * Foam; // radius of the single bubbles, in cells
    float Fleck = lerp(saturate(3.14 * Dot * Dot), saturate((Dot + 0.04 - B.x - 0.35 * Gnaw) / 0.08), Mid) * saturate((0.15 + 0.6 * Foam - E) / 0.2);
    // Dying foam (under ~0.04, the ripple field's long tail) draws nothing: it left lone flecks,
    // pale crisp ovals scattered over clear water for tens of seconds (Kanpeki PR 43: they went
    // only with foam off). Same fullness as before from 0.2 up.
    float Froth = max(Sheet, Fleck) * saturate((Foam - 0.04) * 6.25) * (0.85 + 0.15 * lerp(0.75, saturate((B.y - B.x) * 3.0), Mid));
    Froth *= 1.0 - Micro * 0.7 * saturate((C.y - C.x) * 1.8 - 0.15);
    Froth = lerp(Froth, saturate(Foam * 0.5) * saturate((Foam - 0.002) * 50.0), saturate((Dist - 8.0) / 20.0)); // from 0, so no line at 0.002
    Foam = lerp(Foam, Froth, saturate(FoamCrisp));
}
// Whitecaps from afar, where the froth above is under a pixel: patches a few metres wide on the crests that come and go in
// ~10 s (the noise is cut at a height that climbs with time). They cover 3.84e-6 U^3.41 of the sea (Monahan and
// O'Muircheartaigh 1980), taken twice for the fading foam they leave; smaller than a pixel, that share is an even veil.
float CapShare = min(7.7e-6 * pow(max(WindMs, 0.0), 3.41) * Rv, 0.2) * saturate((Dist - 30.0) / 60.0) * (1.0 - saturate(LakeT * 3.0));
[branch] if (CapShare > 1e-5)
{
    float3 Pf = Pw + Nv * (0.8 * T) + Torn4.zwz * float3(2.2, -1.9, 1.7) + Torn4.wzw * float3(-0.8, 1.1, 2.0); // bent, or the noise's square cells show
    float Crest = H / max(Hmax, 0.05);
    float Fo = 0.62 * AVFoam.Noise(Pf, 8.0, 0.0) + 0.25 * Crest;
    float Lc = log(CapShare) + 4.605;
    float Cut = 0.8066 - 0.0509 * Lc - 0.0056 * Lc * Lc; // the height above which that share of the noise lies
    float SeenCap = saturate(1.5 - 0.35 * PrintA) * saturate(1.5 - 0.5 * PrintB);
    float Cap = 0.0;
    // Most of the sea can't reach that height whatever the finer noises add (0.38 + 0.085): they are left out there.
    [branch] if (SeenCap > 0.0 && Fo + 0.535 > Cut)
    {
        Fo += 0.38 * AVFoam.Noise(Pf + 3.7, 2.0, 0.0);
        float Torn = 1.0;
        float Nigh = saturate(1.5 - 2.0 * PrintB);
        [branch] if (Nigh > 0.0 && Fo + 0.155 > Cut)
        {
            float3 Fray = AVFoam.Noise3(Pf + 1.9, 0.5, PrintA);
            Fo += (0.10 * (Fray.x - 0.5) + 0.07 * (AVFoam.Noise(Pf - 2.3, 0.125, PrintA) - 0.5)) * Nigh; // frayed edges, seen from up close
            Torn = lerp(1.0, 0.45 + 1.1 * Fray.y, Nigh);
        }
        // A ragged white core and, round it, the thin foam it leaves behind.
        float Core = saturate((Fo - Cut) / 0.26);
        float Skirt = saturate((Fo - Cut + 0.07) / 0.2);
        Cap = saturate((Core * 0.8 + 0.1 * Skirt * Skirt) * Torn);
    }
    Foam = max(Foam, lerp(CapShare * 0.5, Cap, SeenCap));
}
BaseOut = Foam * float3(0.82, 0.86, 0.88);
// Single Layer Water Opacity is not a foam mask: it sets how much light enters the water volume
// (Epic: "at Opacity = 1 the water looks dark because no light gets through the surface"). Left
// unconnected it is 1 and the sea was black (Kanpeki rounds 3-9); driven by wake foam (0.8-0.9
// over a beach after wading out) it shut the volume off, so the bed showed with no water over it
// and the deeper water went black for ~10 s (Kanpeki, PR 28 dark sea, split run e22f165). FoamOpS
// (AV.Water.FoamOpacity, default 0) keeps the old term for A/B only.
OpacityOut = saturate(Foam * 0.9) * FoamOpS;
// Froth is an opaque white skin on the surface, which scattering alone cannot draw: over a pale
// sandy bed it barely changed anything (Kanpeki, PR 34 round 2: foam 0.9 in the field, no white).
// FoamMode (AV.Water.FoamMode): 0 = no froth drawn; 1 = also the surface's base colour through
// opacity (Epic's way; cream and dim here); 2 (default) = the froth covers the water (opacity) and
// is drawn as a white diffuse skin, albedo FoamAlbedo (AV.Water.FoamAlbedo), lit by the sun and sky passed in FoamLight
// (irradiance / pi, unshadowed) as emissive with no base colour, so it is exactly as bright as a
// white surface in the same light and never brighter (round 3 added emissive on top of the lit
// water and whitened scattering: a glaring blown-out patch).
float FoamCover = Foam * (FoamMode > 0.5 ? 1.0 : 0.0);
OpacityOut = max(OpacityOut, saturate(FoamCover * 0.95));
if (FoamMode > 1.5)
{
    BaseOut = 0;
}
// Distant water looks rougher: wave facets smaller than a pixel blur the sky's reflection.
// Keep every reflection a few degrees above the horizon. At grazing angles (a swimmer's or
// wader's eye, the sea seen from a beach) the reflected rays run almost level over the water and
// hit the nearby shore and sandbars: the voxel terrain has no Lumen surface cache, so those hits
// come back black, and Fresnel has already faded the transmitted bed. Kanpeki round 12: from the
// beach the calm far sea stayed dark until spreading ripples tilted the rays up into the sky.
// Tilting the normal toward up until the reflected ray is MinReflectUp (sine, ~5 degrees) above
// the horizon trades the (dark) shore reflection for sky. Real waves do much the same: at
// grazing angles you see mostly their sky-facing front slopes.
float3 Vc = Vn;
[unroll] for (int r = 0; r < 4; ++r)
{
    float3 Rf = reflect(-Vc, Nw);
    float Up = dot(Rf, Nv);
    if (Up < MinReflectUp)
    {
        Nw = normalize(Nw + Nv * (MinReflectUp - Up + 0.01));
    }
}
// GGX: alpha = roughness^2 and alpha^2 grows by the slope variance that is no longer drawn (both axes together).
// MaxRough (AV.Water.MaxRoughness): Lumen draws water as a mirror whatever this says; the sun's glint and the sky
// light's own reflection follow it.
RoughOut = min(sqrt(sqrt(pow(Rough, 4.0) + Lost)), max(Rough, MaxRough));
RoughOut = lerp(RoughOut, 0.55, Foam);
// The sun's glint off tilted ripples right under the eye drew a few pixels at the sun's radiance
// (half-float range), which bloom turned into red-orange half-discs along the frame's bottom edge
// (Kanpeki, PR 34 round 2: gone only with bloom off). A small roughness floor spreads the glint
// over a resolvable lobe (MinRough, AV.Water.MinRoughness).
RoughOut = max(RoughOut, MinRough);
// Froth is a matte skin: no sun highlight on top of its lit white (round 4 clipped near the eye).
RoughOut = lerp(RoughOut, 0.95, saturate(Foam) * (FoamMode > 1.5 ? 1.0 : 0.0));
// Never hand the renderer a NaN normal: Lumen's and TSR's histories would keep it (as black) for
// as long as the water stays on screen.
if (!all(isfinite(Nw)) || !isfinite(RoughOut) || !isfinite(OpacityOut))
{
    Nw = Nv;
    RoughOut = Rough;
    BaseOut = 0;
    OpacityOut = 0;
}
if (!all(isfinite(CausticEmissive)) || DebugFoam > 0.0 || DebugFlat > 0.0)
{
    CausticEmissive = 0;
}
EmissiveOut = saturate(Foam) * FoamAlbedo * FoamLight * (FoamMode > 1.5 ? 1.0 : 0.0);
// FoamMode 1: the engine lights the froth by the sun alone (Single Layer Water gets no sky light on its base colour),
// which made it beige. The sky's share, irradiance / pi (AV.Water.FoamSkyFill), is added here.
EmissiveOut += saturate(Foam) * FoamAlbedo * FoamSky * (FoamMode > 0.5 && FoamMode < 1.5 ? 1.0 : 0.0);
// Ripple caustics' bright bands, under any froth covering them.
EmissiveOut += CausticEmissive * (1.0 - saturate(Foam));
if (!all(isfinite(BaseOut)) || !all(isfinite(EmissiveOut)))
{
    BaseOut = 0;
    EmissiveOut = 0;
}
// Specular: water's F0 is 0.02 (UE Specular 0.25; it was 0.5, F0 0.04, which doubled the sun's
// glint under the eye - Kanpeki PR 34 round 5's bottom-centre glow, the mirror image of the 74 degree
// sun when looking 45 degrees down, which stayed even in the unlit debug view). AV.Water.Specular.
SpecOut = WaterSpec;
// Debug (AV.Water.DebugFoam): foam as unlit colour that ignores exposure (ExpInv, the eye
// adaptation inverse) - red = the field's foam, green = the froth drawn, dark blue = water with
// none - so the view can be trusted (round 3's lit debug blew out yellow everywhere).
if (DebugFoam > 0.0)
{
    BaseOut = 0;
    OpacityOut = 1;
    SpecOut = 0; // no reflections over the debug colours (round 5: the sun's glint showed through)
    EmissiveOut = float3(saturate(RawFoam), saturate(Foam), 0.12) * ExpInv * saturate(DebugFoam);
}
// Debug (AV.Water.DebugCaustics): the caustic pattern the bed should get, unlit and exposure-free:
// red = brighter than the sun alone, blue = darker, grey = 1 (none). Shows whether the pattern
// reaches the pixels at all (Kanpeki PR 40 round 1: every gain looked the same).
if (DebugCaus > 0.0)
{
    BaseOut = 0;
    OpacityOut = 1;
    SpecOut = 0;
    EmissiveOut = (float3(0.25, 0.25, 0.25) + float3(max(CausticDebug, 0.0), 0.0, max(-CausticDebug, 0.0)) * 2.0 * DebugCaus) * ExpInv;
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
    // Scene colour at a viewport UV, kept half a pixel inside the view. The lookups are point
    // sampled, so a UV of exactly 1 reads the texel just past the view's bottom (or right) edge:
    // outside the view rectangle at a render scale under 100 %, where the buffer holds whatever
    // was there before. The wet visor's drops and the Snell's window warp push UVs past the edge
    // and saturate() put them right on it (Kanpeki, PR 34 rounds 1-6: a row of red-orange glows
    // along the bottom edge in the look_down and surfaced shots, smeared upward by the drops).
    // EdgeClamp (AV.Water.ViewEdgeClamp) 0 brings the old lookup back for A/B.
    float3 SceneAt(float2 Uv, float2 InvSize, float EdgeClamp)
    {
        float2 Lo = EdgeClamp > 0.5 ? 0.5 * InvSize : 0.0;
        float3 C = SceneTextureLookup(ViewportUVToBufferUV(clamp(Uv, Lo, 1.0 - Lo)), 14, false).rgb;
        return all(isfinite(C)) ? min(C, 60000.0) : 0.0;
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

float2 ViewInv = View.ViewSizeAndInvSize.zw;
float3 Up = normalize(WaterUp);
float DistCm = length(Rel);
float3 V = Rel / max(DistCm, 1e-3);
float Dist = DistCm * 0.01;
float3 C0 = TexOrigin;

// --- Above water: drops running off the visor after surfacing --------------------------------
float3 Above = Scene;
if (WetVisor > 0.001)
{
    // Each cell sends one drop down its height, over and over; it swells and shrinks away at the ends, where it jumps
    // back. A drop reaches past its cell, so the neighbours' are looked at too: without that they were cut off along the
    // cells' edges (Kanpeki, PR 56).
    float2 Offs = 0;
    float Mask = 0;
    [unroll] for (int l = 0; l < 2; ++l)
    {
        float2 Grid = float2(16.0, 9.0) * (l == 0 ? 1.0 : 1.9);
        float2 G = UV * Grid;
        float2 Cell = floor(G);
        [unroll] for (int n = 0; n < 9; ++n)
        {
            float2 At = Cell + float2(n % 3 - 1, n / 3 - 1);
            float2 H = F.Hash2(At + l * 31.7);
            float2 Hs = F.Hash2(At + l * 31.7 + 57.3);
            float Slide = frac(H.y + Time * (0.04 + 0.06 * H.x));
            float2 D = (G - At - float2(H.x, Slide)) * float2(1.0, 0.75);
            float R = (0.10 + 0.22 * Hs.x * Hs.x) * WetVisor * step(0.45, Hs.y) * saturate(8.0 * min(Slide, 1.0 - Slide));
            float M = saturate(1.0 - length(D) / max(R, 1e-3));
            if (M > Mask)
            {
                Mask = M;
                Offs = D / Grid * (5.0 - 2.5 * M); // a small lens: a wider piece of the view, upside down
            }
        }
    }
    if (Mask > 0.0)
    {
        // This lookup comes back about four times brighter than the Scene input (pale drops, Kanpeki PR 56; why is not
        // known), so it is taken relative to the same lookup at this very pixel.
        float3 Lum = float3(0.3, 0.6, 0.1);
        float Gain = dot(Scene, Lum) / max(dot(F.SceneAt(UV, ViewInv, ViewEdgeClamp), Lum), 1e-6);
        float3 Refr = F.SceneAt(UV - Offs, ViewInv, ViewEdgeClamp) * min(Gain, 4.0);
        Above = lerp(Scene, Refr * (0.72 + 0.4 * saturate(Mask * 2.0)), smoothstep(0.0, 0.3, Mask));
    }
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

// In-scatter: daylight reaching each point of the ray, single-scattered toward the eye, integrated
// exactly (AV::Render::Underwater::InscatterPath). Daylight at the mid-path depth, used before, lit
// level views at 35 m as if from 17 m, with a hard bright edge at the horizon (Kanpeki, main 61ca948).
float3 PathX = (Ext - Kd * Vup) * L;
float3 PathSafe = PathX + 2e-3 * (1.0 - step(1e-3, abs(PathX))); // never 0; the ratio below is 1 there
float3 Path = exp(-Kd * max(CamDepth, 0.0)) * L * (1.0 - exp(-PathSafe)) / PathSafe;
float3 Inscatter = (Esun + Esky) * Scattering * 0.0796 * Path;
float CosS = dot(V, -SunDirWater);
const float Gp = 0.8; // water scatters strongly forward
float Hg = (1.0 - Gp * Gp) / pow(max(1.0 + Gp * Gp - 2.0 * Gp * CosS, 1e-4), 1.5) * 0.0796;
Inscatter += Esun * Scattering * Hg * Path;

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
    // The depths mirrored in the surface: the same integral, looking down from depth 0 forever.
    float3 Deep = (Esun + Esky) * Scattering * (0.0796 * 1.2) / (Ext + Kd * max(Vup, 0.0));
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
        float3 Sky = F.SceneAt(UV + Off, ViewInv, ViewEdgeClamp);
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
    // Crisp down to ~15 m, half gone at 20 m, a trace at 35 m, where the waves' focus has long spread out.
    float Shallow = exp(-Dp * Dp / 576.0) * saturate(Dp * 3.0);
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
                      ("RippleStrength", 0.0), ("MeniscusAbove", 1.0), ("ViewEdgeClamp", 1.0))
UNDERWATER_VECTORS = (("WaterUp", (0.0, 0.0, 1.0)), ("TexOrigin", (0.0, 0.0, 0.0)), ("SunDir", (0.3, 0.2, 0.93)),
                      ("SunDirWater", (0.2, 0.1, -0.97)), ("SunE", (100000.0, 98000.0, 95000.0)),
                      ("SkyE", (12000.0, 16000.0, 22000.0)), ("Absorption", (0.35, 0.065, 0.035)),
                      ("Scattering", (0.004, 0.016, 0.022)), ("CamRight", (0.0, 1.0, 0.0)), ("CamUp", (0.0, 0.0, 1.0)),
                      ("RippleCentreRel", (0.0, 0.0, 0.0)), ("RippleAxisX", (1.0, 0.0, 0.0)), ("RippleAxisY", (0.0, 1.0, 0.0)))
