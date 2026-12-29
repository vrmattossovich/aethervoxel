# Copyright AetherVoxel. All rights reserved.
"""
av_drops_hlsl.py - falling water from close by (M_AVFallDrops; Pure/AVFallDrops.h).

Plain Python, so Tools/check_falls_hlsl.py can compile it in CI without the editor.

A fall within AV.Valley.FallNear metres is thousands of clumps of torn water, each a small card that faces the camera. The vertex shader
carries every clump along the path of falling water, from the clock alone: nothing is simulated or uploaded. That is what
flat sheets and a ray-marched volume lacked (Kanpeki, 2026-12-29): clumps pass each other in depth, a clump is as fine as its texture, and nothing smears
(T_AVTornWater, Sky/gen_torn_water.py: above water that falls, below water that splashes, last in each row loose drops).

All corners of a card lie at the foot of the fall under the lip, the component's origin. UV0: corner, -1..1. UV1: phase,
place across (-1..1). UV2: kind (0 falls, 1 splashes, 2 loose drops), seed. UV3: size in m, order 0..1 for thinning out.
Size: drop, half the width at the lip and at the foot, how far they are drawn (m). Reach: see Falls::Foot.
"""

DROPS_STRUCT = r"""
struct AVDrops
{
    float Rand(float A, float B, float C)
    {
        uint3 U = uint3(int3(floor(float3(A, B, C) + 0.5)));
        uint H = U.x * 1597334677u ^ U.y * 3812015801u ^ U.z * 2798796415u;
        H = (H ^ (H >> 16)) * 0x7feb352du;
        H = (H ^ (H >> 15)) * 0x846ca68bu;
        H ^= H >> 16;
        return float(H & 0xffffffu) / 16777215.0;
    }
    // Falls::FallTime: air holds torn water back, it ends at 22 m/s.
    float FallTime(float Y)
    {
        float K = 0.02027 * Y;
        return 2.243 * (K + log(1.0 + sqrt(max(1.0 - exp(-2.0 * K), 0.0))));
    }
    // Smooth, 0..1: how rich the water is that left the lip at one place and time.
    float Plume(float X, float A, float Which)
    {
        float2 I = floor(float2(X, A)), F = float2(X, A) - I;
        F = F * F * (3.0 - 2.0 * F);
        float P0 = lerp(Rand(I.x, I.y, Which), Rand(I.x + 1.0, I.y, Which), F.x), P1 = lerp(Rand(I.x, I.y + 1.0, Which), Rand(I.x + 1.0, I.y + 1.0, Which), F.x);
        return lerp(P0, P1, F.y);
    }
    // Where a clump is now. Rich: 0 in the gaps between plumes, 1 in their hearts. P, Dir in the fall's own axes: x away from the rock, y across, z up; m. Turn: which of its lives.
    void Now(float2 Id, float2 Who, float Big, float T, float4 Size, float4 Reach, float SplashHigh,
        inout float3 P, inout float3 Dir, inout float Half, inout float Wear, inout float Turn, inout float Rich)
    {
        float Drop = max(Size.x, 0.5), Kind = floor(Who.x + 0.5), Seed = floor(Who.y + 0.5);
        [branch] if (Kind == 1.0)
        {
            // Thrown up where the fall lands, all around and mostly forwards; heavy bursts stay low.
            float High = (0.45 + 0.013 * min(Drop, 100.0)) * SplashHigh;
            float Own = Rand(Seed, 7.0, 1.0);
            float Up = sqrt(19.62 * High * (0.15 + 0.85 * Own * Own)), Life = Up / 4.905;
            float At = T / Life + Id.x;
            Turn = floor(At) - 4096.0 * floor(At / 4096.0);
            float S = frac(At) * Life, Way = 6.2832 * Rand(Seed, Turn, 2.0), Out = lerp(0.5, 2.4, Rand(Seed, Turn, 3.0)) * sqrt(High);
            float3 V0 = float3(cos(Way) * 0.8 + 0.35, sin(Way), 0.0) * Out;
            float3 From = float3(Reach.w + (Rand(Seed, Turn, 4.0) - 0.4) * 1.2, Id.y * Size.z * 0.9, -0.12 * Big);
            P = From + V0 * S + float3(0.0, 0.0, (Up - 4.905 * S) * S);
            Dir = normalize(float3(V0.xy * 0.35, 1.0 + Up * 0.3));
            Half = Big * lerp(0.55, 1.15, S / Life);
            Wear = 0.05 + 0.85 * pow(S / Life, 1.3);
        }
        else
        {
            float Life = FallTime(Drop), At = T / Life + Id.x;
            Turn = floor(At) - 4096.0 * floor(At / 4096.0);
            float S = frac(At) * Life;
            float E = exp(-0.8918 * S);                                          // 2 g / 22 m/s
            float Y = min(22.0 * S + 49.34 * log(0.5 * (1.0 + E)), Drop), Fast = 22.0 * (1.0 - E) / (1.0 + E);
            float Q = sqrt(Y / Drop) * 4.0;
            float X = Q < 1.0 ? Reach.x * Q : Q < 2.0 ? lerp(Reach.x, Reach.y, Q - 1.0) : Q < 3.0 ? lerp(Reach.y, Reach.z, Q - 2.0) : lerp(Reach.z, Reach.w, Q - 3.0);
            float Wide = Size.y * (1.0 + 0.006 * min(Y, 60.0)) + 0.028 * min(Y, 90.0);
            // Water leaves the lip in surges, and they stay together: plumes and gaps run down with the fall.
            float Torn = smoothstep(0.5, 14.0, Y), R1 = Rand(Seed, Turn, 5.0) - 0.5, R2 = Rand(Seed, Turn, 6.0), Loose = Kind == 2.0 ? 1.0 : 0.0;
            float Born = T - S, Metres = Id.y * Size.y;                          // when and where it left
            Born -= 1024.0 * floor(Born / 1024.0);
            float Large = Plume(Metres * 0.55 + 50.0, Born * 1.3, 21.0), Small = Plume(Metres * 1.5 + 90.0, Born * 3.4, 22.0);
            Rich = saturate(0.5 + 1.5 * (0.62 * Large + 0.38 * Small - 0.5));
            Rich = lerp(0.8, Rich, Torn);
            // Rich water draws its neighbours in and falls ahead of poor water.
            float A = Id.y + ((Plume(Metres * 0.55 + 51.0, Born * 1.3, 21.0) - Plume(Metres * 0.55 + 49.0, Born * 1.3, 21.0)) * 0.22 + 0.16 * R1) * Torn;
            P = float3(X + (R2 - 0.35) * (0.10 + 0.022 * min(Y, 50.0)) * (1.0 + Loose), A * Wide * (0.90 + 0.12 * Loose * Torn), Drop - Y);
            P.y += 0.10 * Torn * sin(S * 3.1 + Seed);
            Dir = normalize(float3(2.4 * exp(-0.6 * S), R1 * 0.5, -Fast - 0.5));
            Half = Big * lerp(0.42, 1.0, Torn) * (0.8 + 0.4 * R2);
            Wear = lerp(0.02, 0.16, saturate(Y / 90.0)) + 0.62 * Torn * (1.0 - Rich) * (1.0 - Rich) + 0.10 * abs(Id.y) + Loose * 0.2;
        }
    }
};
"""

WPO_INPUTS = ["UV0", "UV1", "UV2", "UV3", "ToCam", "T", "AX", "AY", "AZ", "Size", "Reach", "Count", "Big", "SplashHigh"]
WPO_HLSL = DROPS_STRUCT + r"""
// ToCam: from the component's origin to the camera, cm. Every card faces the camera and stands along its way.
AVDrops Dr;
if (UV3.y > Count || UV3.x <= 0.0) { return float3(0, 0, 0); }
float3 P = 0, Dir = float3(0, 0, -1);
float Half = 0.0, Wear = 0.0, Turn = 0.0, Rich = 1.0;
Dr.Now(UV1, UV2, UV3.x * Big, T, Size, Reach, SplashHigh, P, Dir, Half, Wear, Turn, Rich);
float3 At = AX * P.x + AY * P.y + AZ * P.z, Eye = ToCam * 0.01 - At;
float Far = max(length(Eye), 0.01);
// Never a card across the whole view, and none where the sheets have taken over.
float Shown = smoothstep(0.5, 1.8, Far);
if (Shown <= 0.0 || Far > Size.w) { return float3(0, 0, 0); }
Eye /= Far;
float3 Long = AX * Dir.x + AY * Dir.y + AZ * Dir.z;
float Flat = dot(Long, Eye);
Long -= Eye * Flat;
float Len = length(Long);
Long = Len > 0.05 ? Long / Len : normalize(cross(Eye, AX + 0.01));
if (UV2.x < 0.5 || UV2.x > 1.5) { Long = -Long; }                 // the texture's up is against the fall
float3 Side = normalize(cross(Long, Eye));
return (At + (Side * UV0.x + Long * UV0.y * lerp(1.0, UV2.x == 1.0 ? 1.1 : 1.6, Len)) * Half * Shown) * 100.0;
"""

# What is the same all over a card is worked out once per corner, not again for every pixel of a hundred cards that lie
# behind each other: which clump of the texture (0-3, + 4 mirrored, + 8 splash; + 0 to 0.9: how much it shows), how much of it is torn away, how bright, how
# high in the fall (0..1).
CARD_INPUTS = ["UV1", "UV2", "UV3", "ToCam", "T", "AX", "AY", "AZ", "Size", "Reach", "Big", "SplashHigh", "Wearing"]
CARD_HLSL = DROPS_STRUCT + r"""
AVDrops Dr;
float3 P = 0, Dir = float3(0, 0, -1);
float Half = 0.0, Wear = 0.0, Turn = 0.0, Rich = 1.0;
Dr.Now(UV1, UV2, UV3.x * Big, T, Size, Reach, SplashHigh, P, Dir, Half, Wear, Turn, Rich);
float Splash = (UV2.x > 0.5 && UV2.x < 1.5) ? 1.0 : 0.0, Seed = floor(UV2.y + 0.5);
// Loose water, and what the air has torn up most, is drops only.
float Column = (UV2.x > 1.5 || Wear > 0.55 || Dr.Rand(Seed, 3.0, 14.0) < 0.12) ? 3.0 : floor(Dr.Rand(Seed, Turn, 12.0) * 2.999);
float Mirror = Dr.Rand(Seed, Turn, 11.0) < 0.5 ? 1.0 : 0.0;
float Cut = saturate(Wear * Wearing) * (Column > 2.5 ? 0.25 : 1.0);
float Deep = lerp(0.56, 1.0, saturate(0.05 + 0.95 * Rich)) * (0.86 + 0.14 * Dr.Rand(Seed, Turn, 13.0));
if (Splash < 0.5) { Deep *= lerp(0.66, 1.0, Dr.Rand(Seed, Turn, 6.0)); }   // further back in the fall
// Where the sheets take over the clumps grow thin; they do not shrink: small ones far apart were white squares (Kanpeki,
// 2026-12-29).
float Far = length(ToCam * 0.01 - (AX * P.x + AY * P.y + AZ * P.z));
float Fade = 1.0 - smoothstep(0.76 * Size.w, 0.98 * Size.w, Far);
return float4(Column + 4.0 * Mirror + 8.0 * Splash + 0.9 * Fade, Cut, Deep, saturate(P.z / max(Size.x, 1.0)));
"""

INPUTS = ["UV0", "Card", "Vcam", "AZ", "Sun", "Bright", "SunLight", "SkyLight", "Shade"]
TEXTURES = ["DropTex"]
OUTPUTS = [("Mask", "float")]
HLSL = r"""
float Which = floor(Card.x + 0.02), Fade = saturate((Card.x - Which) / 0.9), Splash = Which >= 8.0 ? 1.0 : 0.0;
Which -= 8.0 * Splash;
float Flip = Which >= 4.0 ? -1.0 : 1.0, Column = Which >= 4.0 ? Which - 4.0 : Which;
float2 Cell = float2(UV0.x * Flip, -UV0.y) * 0.498 + 0.5;
float4 W = DropTex.Sample(DropTexSampler, (Cell + float2(Column, Splash)) * float2(0.25, 0.5));
float Cover = saturate((W.a - Card.y) / max(1.0 - Card.y, 0.15) * 1.6);
// Seen from the camera: right, up.
float3 V = normalize(Vcam), Up = normalize(AZ - V * dot(AZ, V) + 0.001), Right = normalize(cross(Up, V));
float2 Nt = W.rg * 2.0 - 1.0;
float3 N = normalize(Right * Nt.x * Flip + Up * Nt.y + V * sqrt(saturate(1.0 - dot(Nt, Nt))));
float3 S = normalize(Sun);
// Light bounces from drop to drop until it leaves on some side: torn water is as white as snow all over, hardly darker
// inside. Hollows and dark sides drawn like those of a solid made it falling gravel (Kanpeki, 2026-12-29).
float Light = lerp(0.55, 1.0, saturate(1.6 * W.b - 0.3)) * Card.z;
float Sunny = lerp(Shade.x, Shade.y, Card.w);
// Thin water lets the rock behind it through.
Mask = Cover * lerp(0.35, 0.80, Cover) * Fade;
return (SunLight * Sunny * (0.20 + 0.08 * saturate(dot(N, S)) + 0.10 * saturate(-dot(V, S))) + SkyLight * (0.95 + 0.10 * N.z)) * Light * Bright;
"""
