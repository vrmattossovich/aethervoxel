# Copyright AetherVoxel. All rights reserved.
"""
av_river_hlsl.py - shader code of rivers (M_AVRiver, UAVRiverSubsystem).

Plain Python, so Tools/check_falls_hlsl.py can compile it in CI without the editor. The mesh comes from
Pure/AVRiverMesh.h: the tangent points downstream, UV0 = speed (m/s) and white water 0..1, UV1 = place across the
water (0 middle, 1 bank) and depth of the bed (m).

The pattern moves with the water: it is carried downstream for a while and then starts again from where it was, two
copies half a period apart that take turns, so no copy is ever seen to jump. Waves of a rapid do the opposite, as in
nature: they stand where they are over the stones while the water runs through them.
"""

STRUCT_HLSL = r"""
struct AVRiverFns
{
    float Hash(int3 C, int P)
    {
        C = C - P * int3(floor(float3(C) / float(P)));
        uint3 U = uint3(C);
        uint H = U.x * 1597334677u ^ U.y * 3812015801u ^ U.z * 2798796415u;
        H = (H ^ (H >> 16)) * 0x7feb352du;
        H = (H ^ (H >> 15)) * 0x846ca68bu;
        H ^= H >> 16;
        return float(H & 0xffffffu) / 16777215.0;
    }
    // Smooth noise 0..1 (w) and its slope per cell (xyz). F cells a metre; 1024 * F must be a whole number.
    float4 Wave(float3 Pm, float F)
    {
        float3 X = Pm * F, I = floor(X), D = X - I;
        int3 C = int3(I);
        int P = int(1024.0 * F + 0.5);
        float3 U = D * D * D * (D * (D * 6.0 - 15.0) + 10.0), dU = 30.0 * D * D * (D * (D - 2.0) + 1.0);
        float A = Hash(C, P), B = Hash(C + int3(1, 0, 0), P), E = Hash(C + int3(0, 1, 0), P), G = Hash(C + int3(1, 1, 0), P);
        float H = Hash(C + int3(0, 0, 1), P), J = Hash(C + int3(1, 0, 1), P), K = Hash(C + int3(0, 1, 1), P), L = Hash(C + int3(1, 1, 1), P);
        float K1 = B - A, K2 = E - A, K3 = H - A, K4 = A - B - E + G, K5 = A - E - H + K, K6 = A - B - H + J, K7 = B + E + H + L - A - G - J - K;
        float V = A + K1 * U.x + K2 * U.y + K3 * U.z + K4 * U.x * U.y + K5 * U.y * U.z + K6 * U.z * U.x + K7 * U.x * U.y * U.z;
        float3 S = dU * float3(K1 + K4 * U.y + K6 * U.z + K7 * U.y * U.z, K2 + K5 * U.z + K4 * U.x + K7 * U.z * U.x, K3 + K6 * U.x + K5 * U.y + K7 * U.x * U.y);
        return float4(S, V);
    }
    // What is left of a pattern of F cells a metre when a pixel is Print metres wide.
    float Keep(float F, float Print) { return saturate(1.5 - 2.2 * Print * F); }
};
"""

INPUTS = ["LocalCm", "Org", "N", "Flow", "UV0", "UV1", "T", "Depth", "Vcam", "MinReflectUp", "MinRough", "MaxRough", "FoamAlbedo", "FoamSky", "WaterSpec", "BehindCm"]
OUTPUTS = [("BaseOut", "float3"), ("RoughOut", "float"), ("OpacityOut", "float"), ("EmissiveOut", "float3"), ("SpecOut", "float"), ("WebOut", "float"), ("OverOut", "float")]
HLSL = STRUCT_HLSL + r"""
AVRiverFns Rv;
float3 Pm = LocalCm * 0.01 + Org;
float3 Nv = normalize(N), Vn = normalize(Vcam);
// Level, not along the surface: where that tips over at a sill the pattern would be drawn out into lines.
float3 Way = dot(Flow, Flow) > 1e-6 ? normalize(Flow) : float3(0, 0, 0);
float Speed = max(UV0.x, 0.05), White = saturate(UV0.y), Across = saturate(UV1.x), Bed = max(UV1.y, 0.0);
// Width of a pixel on the water, longer along the view when looking flat.
float Print = Depth * 0.01 * 0.0011 * lerp(1.0, 3.0, 1.0 - saturate(dot(Vn, Nv)));

// Carried downstream, two copies in turn. Not all of the river changes over at once.
const float Period = 1.3; // short: how far a copy is out of place grows with it
float Shift = Rv.Wave(Pm, 0.0625).w * 2.0;
float Ta = T / Period + Shift;
float Pa = frac(Ta), Pb = frac(Ta + 0.5), Wa = 1.0 - abs(2.0 * Pa - 1.0);
float3 Drift = Way * (Speed * Period);
// Every turn starts from another place, so nobody sees it repeat.
float3 Xa = Pm - Drift * (Pa - 0.5) + floor(Ta) * float3(17.0, 31.0, 7.0);
float3 Xb = Pm - Drift * (Pb - 0.5) + floor(Ta + 0.5) * float3(17.0, 31.0, 7.0) + 53.0;
Xa -= 1024.0 * floor(Xa / 1024.0);
Xb -= 1024.0 * floor(Xb / 1024.0);

// Ripples: swirls of slow water a few metres wide, chop that grows with the speed, and the waves of a rapid.
float Lively = saturate(Speed / 3.0);
float K1 = Rv.Keep(0.375, Print), K2 = Rv.Keep(1.5, Print), K3 = Rv.Keep(5.0, Print);
float3 Slope = 0;
float Froth = 0.0, Lost = 0.0;
[branch] if (K1 > 0.0)
{
    float4 A = Rv.Wave(Xa, 0.375), B = Rv.Wave(Xb, 0.375);
    float4 M = lerp(B, A, Wa);
    Slope += M.xyz * (0.06 + 0.14 * Lively + 0.16 * White) * K1;
    Froth += (M.w - 0.5) * 0.20 * K1;
    // Standing waves: they stay, and breathe.
    float4 St = Rv.Wave(Pm + Nv * (T * 0.35), 0.625);
    Slope += St.xyz * (0.05 + 0.12 * Lively + 0.30 * White) * K1;
    Froth += (St.w - 0.5) * 0.20 * White * K1;
}
[branch] if (K2 > 0.0)
{
    float4 M = lerp(Rv.Wave(Xb, 1.5), Rv.Wave(Xa, 1.5), Wa);
    Slope += M.xyz * (0.09 + 0.22 * Lively + 0.20 * White) * K2;
    Froth += (M.w - 0.5) * 0.45 * K2;
}
[branch] if (K3 > 0.0)
{
    float4 M = lerp(Rv.Wave(Xb, 5.0), Rv.Wave(Xa, 5.0), Wa);
    Slope += M.xyz * (0.045 + 0.06 * Lively + 0.13 * White) * K3;
    Froth += (M.w - 0.5) * 0.55 * K3;
}
// Two copies laid over each other are flatter than one: keep the contrast steady through the change.
float Steady = 1.0 / sqrt(Wa * Wa + (1.0 - Wa) * (1.0 - Wa));
Froth *= Steady;
Slope *= Steady;
Lost = (1.0 - K2) * (0.02 + 0.06 * Lively + 0.16 * White) + (1.0 - K3) * (0.01 + 0.05 * White);

// How deep the water really is here: over a stone it is less than over the bed. BehindCm: along the view, to what lies
// under the water; below 0 if that is not known.
float Over = BehindCm >= 0.0 ? BehindCm * 0.01 * saturate(dot(Vn, Nv)) : Bed;
OverOut = Over;
// White water: where the bed throws it up, in streaks drawn out along the current.
float Streak = 0.0;
[branch] if (K2 > 0.0 && max(White, 0.4 * Lively) > 0.04)
{
    [unroll] for (int s = -1; s <= 1; ++s)
    {
        float3 O = Way * (0.55 * s) + 211.0;
        Streak += lerp(Rv.Wave(Xb + O, 2.0).w, Rv.Wave(Xa + O, 2.0).w, Wa);
    }
    Streak = (Streak / 3.0 - 0.5) * 1.3 * Steady * K2;
}
// A little froth drifts on any fast water and gathers along the banks of it.
// It thins out in the shallows, raggedly: froth up to the bank drew the pool's outline (Kanpeki, 2026-12-29).
float Ragged = Across + (Rv.Wave(Pm + Nv * (T * 0.2), 0.75).w - 0.5) * 0.34;
float Inner = 1.0 - smoothstep(0.62, 0.97, Ragged);
float Cover = max(White * Inner, 0.05 * Lively * (0.4 + 0.8 * Across * Across));
float Level = 0.5 + Froth * 0.8 + Streak;
// Froth is a lace of bubbles, not a blanket: closed only at its thickest, torn towards its edges.
float K4 = Rv.Keep(14.0, Print), K5 = Rv.Keep(40.0, Print);
float Lace = 0.5, Grain = 0.5;
[branch] if (K4 > 0.0 && (Cover > 0.04 || Over < 0.25))
{
    float Fine = lerp(Rv.Wave(Xb, 14.0).w, Rv.Wave(Xa, 14.0).w, Wa), Mid = lerp(Rv.Wave(Xb + 5.0, 6.0).w, Rv.Wave(Xa + 5.0, 6.0).w, Wa);
    [branch] if (K5 > 0.0)
    {
        Grain = lerp(0.5, lerp(Rv.Wave(Xb, 40.0).w, Rv.Wave(Xa, 40.0).w, Wa), K5);
    }
    Grain = lerp(Grain, Fine, 0.45 * K4);
    // Cells of open water between threads of bubbles.
    Lace = lerp(0.5, 0.55 * (1.0 - abs(2.0 * Mid - 1.0)) + 0.45 * (1.0 - abs(2.0 * Fine - 1.0)), K4);
}
float Thick = saturate((Level - (0.95 - (0.62 + 0.22 * smoothstep(0.55, 0.85, White)) * Cover)) / 0.42);
// Bubbles stand in threads and rafts: metre-wide patches of flat white looked like paint (Kanpeki, 2026-12-29).
float Fallen = smoothstep(0.12, 0.40, White);                 // below a fall it lies closer
float Threads = smoothstep(lerp(0.62, 0.42, Fallen), 0.96, Lace + lerp(0.30, 0.55, Fallen) * Thick);
float Foam = Thick * lerp(Threads, 1.0, 0.6 * smoothstep(0.35, 0.9, White) * Thick * Thick);
// Only where the bed throws it up: froth scattered over quiet water was white blotches (Kanpeki, 2026-12-29).
Foam *= lerp(0.12, 1.0, smoothstep(0.18, 0.55, White));
// Where a fall comes in it boils: torn froth, closing towards the middle, over water milky with bubbles (BODY_HLSL).
float Boil = smoothstep(0.55, 1.0, White) * Inner;
Foam = max(Foam, Boil * saturate(0.10 + 0.35 * Boil + 1.3 * (Level - 0.5) + 0.75 * (Lace - 0.45)));
Foam = lerp(Cover * Cover * 0.62, Foam, K2);          // from afar its mean
Foam *= 1.0 - smoothstep(0.90, 1.0, Across);
[branch] if (K2 > 0.0 && Over < 0.25)
{
    // Where the current runs against a stone it piles up and froths; along the banks it only licks.
    float Lick = Rv.Wave(Pm + Nv * (T * 0.8), 4.0).w * 0.6 + lerp(Rv.Wave(Xb, 6.0).w, Rv.Wave(Xa, 6.0).w, Wa) * 0.4;
    float Rim = 1.0 - smoothstep(0.02, 0.05 + 0.16 * Lick * saturate(Speed), Over);
    Foam = max(Foam, Rim * smoothstep(0.38, 0.62, Lick) * saturate(Speed * 0.8) * lerp(0.75, 0.25, smoothstep(0.6, 0.9, Across)) * K2);
    Foam *= smoothstep(0.0, 0.015, Over);
}
// Froth ends at a bubble, not in a haze: close by, half covered means bubbles on half of the water, with holes in it. Left as it
// was it looked like cotton wool from two metres (Kanpeki, 2026-12-29).
Foam = lerp(Foam, smoothstep(0.40, 0.62, Foam * 0.92 + (1.5 * (Grain - 0.5) + 1.1 * (Lace - 0.55)) * smoothstep(0.02, 0.30, Foam)), K4);
// Ripples gather the light into a web on the bed: bright lines round dull cells, where the water is shallow.
float Web = 0.0;
[branch] if (K2 > 0.0 && Over < 2.5 && Foam < 0.95)
{
    // It stays where it is and shimmers: carried along at a speed that differs from place to place it would be drawn out into lines.
    // Bent by a wider swirl, askew to the noise's own grid, and broken: left alone the lines closed into rounded boxes.
    float4 C1 = Rv.Wave(Pm + Nv * (T * 0.40), 0.75);
    float3 Q = (Pm + 0.16 * C1.xyz).yzx * 0.8 + (Pm + 0.16 * C1.zxy) * 0.6;
    float C2 = Rv.Wave(Q - floor(Q / 1024.0) * 1024.0 + Nv * (T * 0.55), 3.0).w;
    Web = pow(saturate(1.0 - abs(C2 - 0.5) * 4.5), 2.0) * smoothstep(0.35, 0.75, C1.w) * K2;
}
WebOut = Web;

float3 G = Slope - Nv * dot(Slope, Nv);
float Shore = lerp(0.35, 1.0, saturate(min(Bed, Over) / 0.35)); // hardly a ripple in a hand's depth
float3 Nw = normalize(Nv - G * Shore);
// No reflection of what lies below the water: that part of the scene is dark or missing.
[unroll] for (int r = 0; r < 3; ++r)
{
    float Up = dot(reflect(-Vn, Nw), Nv);
    if (Up < MinReflectUp)
    {
        Nw = normalize(Nw + Nv * (MinReflectUp - Up + 0.01));
    }
}
RoughOut = max(min(sqrt(0.0016 + 0.8 * Lost * Lost + 0.35 * Lost), max(MaxRough, 0.08)), MinRough);
RoughOut = lerp(RoughOut, 0.6, Foam);
// Heaps and hollows of the froth, and the light between them. It takes in light from all round, water and rock as well as sky:
// in the shade it is grey, where the sky's colour alone made it light blue paint (Kanpeki, 2026-12-29).
float Heap = lerp(1.0, 0.55 + 0.75 * smoothstep(0.25, 0.85, 0.5 * Grain + 0.5 * Lace), K4) * lerp(1.0, 0.72 + 0.5 * saturate(Level), K2);
float3 Around = lerp(dot(FoamSky, float3(0.25, 0.5, 0.25)).xxx, FoamSky, 0.35) * 0.8;
BaseOut = Foam * FoamAlbedo * 1.35 * Heap * float3(0.96, 0.99, 1.0);
OpacityOut = saturate(Foam * 0.95);
EmissiveOut = Foam * FoamAlbedo * Heap * Around;
SpecOut = WaterSpec;
if (!all(isfinite(Nw)) || !isfinite(RoughOut) || !isfinite(OpacityOut) || !all(isfinite(EmissiveOut)))
{
    Nw = Nv;
    RoughOut = 0.1;
    BaseOut = 0;
    OverOut = Bed;
    OpacityOut = 0;
    EmissiveOut = 0;
}
return Nw;
"""

# What light does inside the water, per centimetre (see av_water_hlsl.water_body_hlsl: a small node of its own).
# Rapids are full of bubbles: pale and dense.
BODY_INPUTS = ["UV0", "UV1", "Web", "Over", "LakeAbs", "LakeScat", "CoefScale"]
BODY_OUTPUTS = [("AbsOut", "float3")]
BODY_HLSL = r"""
float Bubbles = saturate(UV0.y) * (1.0 - smoothstep(0.70, 0.98, UV1.x));
// Wet stones are half as bright as dry ones. The bed under a brook is the dry ground's: what is missing is taken out of
// the light on its way through the water, over whatever depth there is.
float Deep = clamp(Over, 0.0, 3.0);
float Wet = lerp(0.60, 0.32, saturate(Web)) / max(Deep, 0.12) * saturate(1.0 - Deep / 2.5) * smoothstep(0.0, 0.02, Deep);
AbsOut = (LakeAbs + Wet * float3(0.92, 1.0, 1.1)) * CoefScale;
// Fine rock flour from the snow fields: what makes the pools of a mountain stream blue-green.
return (LakeScat * (1.0 + 2.0 * Bubbles) + float3(0.012, 0.040, 0.044) + float3(0.62, 0.80, 0.84) * Bubbles * Bubbles) * CoefScale;
"""
