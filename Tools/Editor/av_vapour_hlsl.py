# Copyright AetherVoxel. All rights reserved.
"""
av_vapour_hlsl.py - mist over mountain lakes (M_AVValleyMist), spray at the feet of falls (M_AVFallSpray) and falling
water seen from close by (M_AVFallWater).

Plain Python, so Tools/check_falls_hlsl.py can compile it in CI without the editor. UAVValleySubsystem draws the inside of
a box and this walks the ray through it, from the camera (or where the ray enters) to the far side or the first solid
thing. Local fog volumes did this before: they are perfect balls, know no shadow, and looked like balls (Kanpeki,
2026-12-29). Here noise tears the outline, nothing in the density has a hard edge, and the light is that of the place:
the share of the sun that comes over the mountains (Pure/AVVapour.h), thinned by the air it came through.

Local metres. Mist: x up the valley, y across, z above the lake. Spray: x away from the rock, z above the pool.
UV0, UV1.x: the point on the far side of the box. Noise: value noise in one tap (green = red moved by 37, 17).
"""

_FUNCTIONS = r"""
struct AVVapour
{
    // Smooth 3D value noise, 0..1, repeats after 256 cells.
    float Noise(Texture2D Tex, SamplerState Smp, float3 P)
    {
        float3 I = floor(P), F = P - I;
        F = F * F * (3.0 - 2.0 * F);
        float2 At = (I.xy + float2(37.0, 17.0) * I.z + F.xy + 0.5) / 256.0;
        float2 V = Tex.SampleLevel(Smp, At, 0.0).xy;
        return lerp(V.x, V.y, F.z);
    }
    // Where the ray from C along D (unit) is inside the box. x > y: nowhere.
    float2 Box(float3 C, float3 D, float3 Lo, float3 Hi)
    {
        float3 S = float3(D.x < 0.0 ? -1.0 : 1.0, D.y < 0.0 ? -1.0 : 1.0, D.z < 0.0 ? -1.0 : 1.0);
        float3 Inv = S / max(abs(D), 1.0e-5);
        float3 A = (Lo - C) * Inv, B = (Hi - C) * Inv;
        float3 N = min(A, B), X = max(A, B);
        return float2(max(max(N.x, N.y), max(N.z, 0.0)), min(X.x, min(X.y, X.z)));
    }
    // Droplets send most light onwards: towards the sun mist glows, away from it it is dull. Thick mist evens that out.
    float Phase(float C)
    {
        const float G = 0.55;
        float D = 1.0 + G * G - 2.0 * G * C;
        return 0.10 + 0.55 * (1.0 - G * G) / (12.566 * D * sqrt(D));
    }
    // Mist at P, 0..1. Lift stretches it upwards; Step is how coarsely the ray samples there.
    float Mist(Texture2D Tex, SamplerState Smp, float3 P, float Step, float R, float Top, float Lift, float T)
    {
        float Coarse = saturate(1.6 - Step / 30.0), Fine = saturate(1.5 - Step / 9.0);
        // Banks: some of the lake is covered, some is not, and they reach over the shore where it is flat.
        float Bank = Noise(Tex, Smp, float3(P.xy / (0.30 * R) + float2(T * 0.0035 + 31.0, 57.0), T * 0.004 + 3.0));
        float Wisp = Noise(Tex, Smp, float3(P.xy / 38.0 + float2(T * 0.018 + 11.0, 90.0), P.z / 17.0 + T * 0.012 + 20.0));
        float Shred = Fine > 0.0 ? Noise(Tex, Smp, float3(P.xy / 11.0 + float2(T * 0.07 + 73.0, 21.0), P.z / 5.0 + T * 0.04 + 40.0)) : 0.5;
        float Torn = lerp(0.5, Wisp, Coarse) * 0.68 + lerp(0.5, Shred, Fine) * 0.32;
        float Out = length(P.xy) / R;
        float Cover = smoothstep(0.42, 1.02, 1.18 * Bank + 0.62 * (1.0 - Out) + 0.55 * (Torn - 0.5));
        Cover *= saturate((1.5 - Out) * 4.0);
        // It lies on the water and lifts off in tongues.
        float High = max((1.5 + 20.0 * Cover * Bank) * (0.12 + 3.2 * Torn * Torn), 0.5) * Lift, Z = max(P.z, 0.0);
        return Cover * exp(-Z / High * 1.2) * smoothstep(0.18, 0.62, Torn + 0.25 * Cover) * saturate((Top - P.z) * 0.2);
    }
    float Jitter(float2 Pixel, float T)
    {
        float Frame = floor(frac(T) * 60.0);
        return frac(52.9829189 * frac(dot(floor(Pixel) + 5.588238 * Frame, float2(0.06711056, 0.00583715))));
    }
};
"""

INPUTS = ["UV0", "UV1", "Rel", "AX", "AY", "AZ", "Pixel", "SceneZ", "PixelZ", "T", "Sun", "SunLight", "SkyLight", "Size", "Amount", "Shade"]
TEXTURES = ["NoiseTex", "ShadeTex"]
OUTPUTS = [("Opacity", "float")]
MIST_STEPS, SPRAY_STEPS = 16, 14

# Rel: from the camera to the far side, world cm. AX, AY, AZ: the box's axes in the world.
_RAY = r"""
AVVapour Vp;
float3 Exit = float3(UV0.x, UV0.y, UV1.x);
float3 Way = float3(dot(Rel, AX), dot(Rel, AY), dot(Rel, AZ)) * 0.01;
float Far = max(length(Way), 0.01);
float3 C = Exit - Way, D = Way / Far;
float Solid = Far * SceneZ / max(PixelZ, 1.0);      // m along the ray to what stands there
float3 SunL = float3(dot(Sun, AX), dot(Sun, AY), dot(Sun, AZ));
float Glow = Vp.Phase(dot(D, SunL)), Jit = Vp.Jitter(Pixel, T);
Opacity = 0.0;
"""

# Size: lake radius, top of the box, how high it stands (1 = as made). Amount: extinction per m where it is thickest. Shade: not used.
MIST_HLSL = _FUNCTIONS + _RAY + r"""
float R = Size.x, Top = Size.y;
float2 In = Vp.Box(C, D, float3(-1.5 * R, -1.5 * R, -2.0), float3(1.5 * R, 1.5 * R, Top));
In.y = min(In.y, Solid);
if (In.x >= In.y) { return float3(0, 0, 0); }
float Clear = 1.0, Lit = 0.0;
float Long = In.y - In.x, Before = 0.0;
[loop] for (int K = 0; K < 16; ++K)
{
    // Short steps near the eye, long ones far off.
    float S1 = (float(K) + 1.0) / 16.0, After = Long * S1 * (0.35 + 0.65 * S1), Step = After - Before;
    float3 P = C + D * (In.x + Before + Step * Jit);
    Before = After;
    float Dense = Vp.Mist(NoiseTex, NoiseTexSampler, P, Step, R, Top, Size.z, T);
    float Hide = 1.0 - exp(-Dense * Amount * Step);
    float Sunny = ShadeTex.SampleLevel(ShadeTexSampler, P.xy / (3.0 * R) + 0.5, 0.0).x;
    Lit += Clear * Hide * Sunny;
    Clear *= 1.0 - Hide;
}
// The lake mirrors its mist. The scene's reflections do not know it, and without it the mist ended in a straight white line
// along the far shore (Kanpeki, 2026-12-29).
float3 Hit = C + D * Solid;
float Lake = saturate(3.0 - abs(Hit.z) * 14.0) * step(D.z, -0.0005) * saturate((1.15 - length(Hit.xy) / R) * 20.0);
[branch] if (Lake > 0.0 && Clear > 0.02)
{
    float3 Up = float3(D.xy, -D.z);
    float Mirror = Lake * (0.02 + 0.93 * pow(1.0 + D.z, 5.0)), Reach = Vp.Box(float3(Hit.xy, 0.0), Up, float3(-1.5 * R, -1.5 * R, -2.0), float3(1.5 * R, 1.5 * R, Top)).y;
    float Clear2 = 1.0, Lit2 = 0.0, Step2 = Reach / 7.0;
    [loop] for (int J = 0; J < 7; ++J)
    {
        float3 P = float3(Hit.xy, 0.0) + Up * ((float(J) + Jit) * Step2);
        float Hide = 1.0 - exp(-Vp.Mist(NoiseTex, NoiseTexSampler, P, Step2, R, Top, Size.z, T) * Amount * Step2);
        Lit2 += Clear2 * Hide * ShadeTex.SampleLevel(ShadeTexSampler, P.xy / (3.0 * R) + 0.5, 0.0).x;
        Clear2 *= 1.0 - Hide;
    }
    Lit += Clear * Mirror * Lit2;
    Clear *= 1.0 - Mirror * (1.0 - Clear2);
}
Opacity = 1.0 - Clear;
return SunLight * (Glow * Lit / max(Opacity, 1.0e-4)) + SkyLight;
"""

# Size: how far it reaches from the rock, to each side, up; half the width of the fall there. Shade: sun at the pool and at
# the top of the cloud.
SPRAY_HLSL = _FUNCTIONS + _RAY + r"""
float2 In = Vp.Box(C, D, float3(-0.45 * Size.x, -Size.y, -1.0), float3(Size.x, Size.y, Size.z));
In.y = min(In.y, Solid);
if (In.x >= In.y) { return float3(0, 0, 0); }
float Clear = 1.0, Lit = 0.0, Step = (In.y - In.x) / 14.0;
float Cell = max(0.16 * Size.z, 1.2);                       // m: billows grow with the fall
[loop] for (int K = 0; K < 14; ++K)
{
    float3 P = C + D * (In.x + (float(K) + Jit) * Step);
    // The falling water drives air down and outwards: the spray rolls away from the rock, rises and thins out.
    float3 Q = P / Cell - float3(0.55, 0.0, 0.32) * T * (3.0 / Cell) + float3(300.0, 97.0, 200.0);
    Q -= 256.0 * floor(Q / 256.0);
    float N1 = Vp.Noise(NoiseTex, NoiseTexSampler, Q);
    float N2 = Vp.Noise(NoiseTex, NoiseTexSampler, Q * 2.7 + float3(17.0, 5.0, T * 0.35));
    float N3 = Vp.Noise(NoiseTex, NoiseTexSampler, Q * 6.9 + float3(43.0, 71.0, T * 0.8));
    float Torn = 0.52 * N1 + 0.31 * N2 + 0.17 * N3;
    float X = P.x > 0.0 ? P.x / Size.x : -P.x / (0.45 * Size.x), Y = max(abs(P.y) - Size.w, 0.0) / max(Size.y - Size.w, 1.0), Z = max(P.z, 0.0) / Size.z;
    float Near = exp(-2.6 * X * X - 3.0 * Y * Y - 2.6 * Z);   // 1 where the water lands
    Near *= saturate((1.0 - X) * 4.0) * saturate((1.0 - Y) * 4.0) * saturate((1.0 - Z) * 4.0);
    float Dense = Near * smoothstep(0.58 - 0.56 * Near, 0.95 - 0.45 * Near, Torn);
    float Hide = 1.0 - exp(-Dense * Amount * Step);
    Lit += Clear * Hide * lerp(Shade.x, Shade.y, saturate(Z));
    Clear *= 1.0 - Hide;
}
Opacity = 1.0 - Clear;
return SunLight * (Glow * Lit / max(Opacity, 1.0e-4)) + SkyLight;
"""

# Falling water up close (M_AVFallWater). Sheets cannot do this: from 15 m one sees that they are flat, and from 5 m one
# stands between them (Kanpeki, 2026-12-29). Here it is a body of torn water with depth: ropes at the lip, then plumes that
# shade each other, spray around them, and a churning heap where it lands. Local metres: x out from under the lip, y across,
# z above the pool. Size: drop, half the width at the lip and at the foot, how far this is drawn (the sheets of M_AVWaterfall
# take over there). Reach: how far out the water stands after 1/16, 1/4, 9/16 and all of the drop.
FALL_INPUTS = INPUTS + ["Reach"]
FALL_STEPS = 44
FALL_HLSL = _FUNCTIONS + _RAY + r"""
float Drop = Size.x, Near = Size.w, Heap = 0.7 + 0.014 * min(Drop, 100.0);
float2 In = Vp.Box(C, D, float3(-1.5, -Size.z - 4.0, -0.3), float3(Reach.w + Size.z + 4.0, Size.z + 4.0, Drop + 0.4));
In.y = min(min(In.y, Solid), Near);
if (In.x >= In.y) { return float3(0, 0, 0); }
float Clear = 1.0, At = In.x + 0.25 * Jit, SunL1 = 0.0, SkyL1 = 0.0;
[loop] for (int K = 0; K < 44; ++K)
{
    if (At >= In.y || Clear < 0.02) { break; }
    float3 P = C + D * At;
    float Y = clamp(Drop - P.z, 0.0, Drop), S = sqrt(Y / Drop) * 4.0;
    float X = S < 1.0 ? Reach.x * S : S < 2.0 ? lerp(Reach.x, Reach.y, S - 1.0) : S < 3.0 ? lerp(Reach.y, Reach.z, S - 2.0) : lerp(Reach.z, Reach.w, S - 3.0);
    float Thick = 0.16 + 0.028 * min(Y, 45.0), Wide = lerp(Size.y, Size.z, saturate(S * S / 16.0));
    float Dx = P.x - X, Side = abs(P.y);
    float2 Fr = float2(P.x - Reach.w, P.y);
    float Ring = length(Fr) / (Size.z + 1.5);
    float Gap = max(abs(Dx) * 0.95 - 2.4 * Thick, Side - Wide - 0.4);
    float GapHeap = max(P.z - 3.2 * Heap, (Ring - 1.7) * (Size.z + 1.5));
    Gap = min(Gap, GapHeap);
    float Step = max(clamp(0.38 * Thick, 0.10, 0.42) * (1.0 + 0.012 * At), (In.y - At) * 0.03 * step(float(34), float(K)));
    [branch] if (Gap > 0.0) { At += max(Gap * (0.65 + 0.35 * Jit), Step); continue; }
    // Seconds since the lip: what is laid out in it falls as the water does.
    // Air holds torn water back: it ends at some 22 m/s (Falls::FallTime).
    float Dr = 0.02027 * Y;
    float Age = 2.243 * (Dr + log(1.0 + sqrt(max(1.0 - exp(-2.0 * Dr), 0.0)))) - T;
    float Fine = saturate(1.6 - At / 26.0), Torn = smoothstep(0.5, 12.0, Y);
    float3 Q = float3(P.y * 0.62 + 40.0, Dx * 0.7 + 90.0, Age * 1.9);
    float N1 = Vp.Noise(NoiseTex, NoiseTexSampler, Q - 256.0 * floor(Q / 256.0));
    Q = float3(P.y * 1.9 + 11.0 + 1.1 * N1, Dx * 1.7 + 33.0, Age * 5.3);
    float N2 = Vp.Noise(NoiseTex, NoiseTexSampler, Q - 256.0 * floor(Q / 256.0));
    Q = float3(P.y * 5.7 + 71.0 + 1.6 * N2, Dx * 4.6 + 57.0, Age * 15.0);
    float N3 = Vp.Noise(NoiseTex, NoiseTexSampler, Q - 256.0 * floor(Q / 256.0));
    float N4 = 0.5;
    [branch] if (Fine > 0.0)
    {
        Q = float3(P.y * 16.0 + 23.0 + 1.3 * N3, Dx * 13.0 + 5.0, Age * 41.0);
        N4 = lerp(0.5, Vp.Noise(NoiseTex, NoiseTexSampler, Q - 256.0 * floor(Q / 256.0)), Fine);
    }
    float Body = 0.36 * N1 + 0.27 * N2 + 0.22 * N3 + 0.15 * N4;
    // The heart of the water is closed, its outside is torn.
    float Core = exp(-1.3 * Dx * Dx / (Thick * Thick)) * (1.0 - smoothstep(0.45, 1.08, Side / Wide + 0.5 * (N1 - 0.5)));
    float Low = lerp(0.40, 0.66, Torn) - 0.30 * Core;
    float Water = Core * smoothstep(Low, Low + 0.16, Body);
    float Dense = Water * lerp(11.0, 3.4, Torn) + 0.10 * Torn * Core * (0.4 + N2);
    // Where it lands: a heap of froth, thrown up and outwards.
    [branch] if (GapHeap <= 0.0)
    {
        float Fly = length(Fr) * 0.55 - T * 3.1;
        Q = float3(Fr * 1.3 + 120.0, Fly + P.z * 0.4);
        float H1 = Vp.Noise(NoiseTex, NoiseTexSampler, Q - 256.0 * floor(Q / 256.0));
        Q = float3(Fr * 5.1 + 160.0, Fly * 3.3 + P.z * 2.6);
        float H2 = Vp.Noise(NoiseTex, NoiseTexSampler, Q - 256.0 * floor(Q / 256.0));
        float High = Heap * (0.25 + 1.6 * H1 * H1) * (1.0 - smoothstep(0.55, 1.6, Ring));
        float Froth = saturate(1.0 - max(P.z, 0.0) / max(High, 0.05)) * smoothstep(0.30, 0.62, 0.55 * H1 + 0.45 * H2 + 0.1);
        Dense += 3.0 * Froth * (0.3 + 0.7 * N4 + 0.4 * H2);
        Body = lerp(Body, H2, Froth);
        Water = max(Water, Froth);
    }
    Dense *= 1.0 - smoothstep(0.62 * Near, Near, At);
    float Hide = 1.0 - exp(-Dense * Amount * Step);
    // Water in front of the sun shades what is behind it: thick places are bright outside and grey in their folds.
    float3 Ps = P + SunL * (0.35 + 0.5 * Thick);
    Q = float3(Ps.y * 1.9 + 11.0 + 1.1 * N1, (Ps.x - X) * 1.7 + 33.0, Age * 5.3 - SunL.z * 0.12);
    float Before = Vp.Noise(NoiseTex, NoiseTexSampler, Q - 256.0 * floor(Q / 256.0));
    float Fold = saturate((Body - 0.34) * 2.6), Rough = saturate(0.5 + 2.2 * (0.55 * N3 + 0.45 * N4 - 0.5));
    float Open = saturate(1.2 - 1.5 * Before * Water) * (0.30 + 0.85 * Fold) * (0.55 + 0.9 * Rough);
    SunL1 += Clear * Hide * Open * lerp(Shade.x, Shade.y, saturate(P.z / Drop));
    SkyL1 += Clear * Hide * (0.40 + 0.75 * Open);
    Clear *= 1.0 - Hide;
    At += Step;
}
Opacity = 1.0 - Clear;
float Inv = 1.0 / max(Opacity, 1.0e-4);
return (SunLight * (0.17 + 0.4 * Glow) * SunL1 + SkyLight * SkyL1) * Inv;
"""
