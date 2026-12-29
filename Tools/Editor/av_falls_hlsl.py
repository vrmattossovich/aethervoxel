# Copyright AetherVoxel. All rights reserved.
"""
av_falls_hlsl.py - shader code of falling water (M_AVWaterfall, UAVValleySubsystem).

Plain Python, so Tools/check_falls_hlsl.py can compile it in CI without the editor. The mesh comes from
Pure/AVFallingWater.h: UV0 = place across the sheet (-1..1) and seconds since the lip, UV1 = metres fallen and metres in
all (below 0: a splash, -1 - share of its way), UV2 = a number of its own and half the width at the lip in metres.

What one sees in a high fall is not a curtain that slides down. Water leaves the lip as a sheet, tears into strands, and
the strands into plumes: a dense head that falls fastest, with a tail of spray it leaves behind. Everything is laid out
in (seconds since the lip - clock), so it moves at the water's own speed and is drawn out as it falls faster.
"""
import av_snow_hlsl

INPUTS = ["UV0", "UV1", "UV2", "T", "N", "Sun", "Shade", "CamDist", "NearEnd"]
OUTPUTS = [("Opacity", "float"), ("NormalOut", "float3"), ("Roughness", "float")]
HLSL = av_snow_hlsl.NOISE_HLSL.replace("};\n", r"""
    // Plumes: columns of heads and tails. X across in columns, Age in heads. x = how dense, y = how near the head.
    float2 Plumes(float X, float Age, float Seed)
    {
        float2 Out = 0;
        float C = floor(X);
        [unroll] for (int k = -1; k <= 1; ++k)
        {
            float I = C + float(k);
            float Off = Hash(float3(I + 512.0, Seed, 3.0), 1024.0), Side = Hash(float3(I + 512.0, Seed, 5.0), 1024.0);
            float A = Age + Off * 8.0, B = floor(A), F = A - B;       // F: 0 at the tail of one plume, 1 at its head
            float Size = Hash(float3(I + 512.0, B, Seed + 7.0), 1024.0); // some are hardly there
            float Way = 1.0 - F;                                      // from the head backwards (upwards)
            float Middle = I + 0.5 + (Side - 0.5) * 0.7 + 0.22 * sin(Way * 5.0 + Off * 40.0);
            // The head is blunt, the tail tapers off.
            float Wide = (0.26 + 0.5 * Size) * sqrt(saturate(Way * 9.0)) * (1.0 - 0.55 * Way);
            float Dense = saturate(1.0 - abs(X - Middle) / max(Wide, 0.02));
            Dense = Dense * Dense * (3.0 - 2.0 * Dense) * pow(1.0 - Way, 1.4) * smoothstep(0.12, 0.6, Size);
            Out = Dense > Out.x ? float2(Dense, 1.0 - Way) : Out;
        }
        return Out;
    }
};
""") + r"""
AVNoise Nz;
// Closer than NearEnd (cm; 0 = never) clumps of torn water take over: M_AVFallDrops, av_drops_hlsl.py.
float Shown = NearEnd > 0.0 ? smoothstep(0.58 * NearEnd, 0.82 * NearEnd, CamDist) : 1.0;
[branch] if (Shown <= 0.0)
{
    Opacity = 0.0;
    NormalOut = float3(0, 0, 1);
    Roughness = 1.0;
    return float3(0, 0, 0);
}
float Seed = floor(UV2.x + 0.5), Half = max(UV2.y, 0.5), A = UV0.x, X = A * Half;
float Age = UV0.y - T;                                         // carried along with the water
Age -= 1024.0 * floor(Age / 1024.0);
float Near = saturate(1.0 - CamDist / 12000.0), Mid = saturate(1.0 - CamDist / 60000.0); // finer than a pixel only shimmers
float White = 0.0;
[branch] if (UV1.x < -0.5)
{
    // Splash: a low burst of drops, dense where it leaves the water and gone before it falls back. The spray above it is
    // fog (UAVValleySubsystem): anything solid here reads as a tent of cloth.
    float S = saturate(-1.0 - UV1.x);
    float Burst = Nz.Value(float3(X * 0.9 + 64.0, Age * 2.2, Seed + 25.5), 2048.0) * 0.6 + Nz.Value(float3(X * 2.6 + 64.0, Age * 5.0, Seed + 0.5), 5120.0) * 0.4;
    float Drops = Nz.Value(float3(X * 9.0 + 64.0, Age * 14.0, Seed + 17.5), 14336.0) * 0.5 + Nz.Value(float3(X * 21.0 + 64.0, Age * 33.0, Seed + 9.5), 33792.0) * 0.5;
    float Reach = smoothstep(0.25, 0.75, Burst);                // some bursts carry far, others hardly leave the water
    float Dense = 1.0 - smoothstep(0.1, 0.35 + 0.65 * Reach, S);
    Dense *= lerp(0.55, smoothstep(0.62 - 0.5 * Dense, 0.95 - 0.35 * Dense, Drops), Near);
    Opacity = saturate(0.85 * Dense * smoothstep(0.0, 0.1, S));
    White = 0.9;
}
else
{
    float Y = UV1.x;
    float Torn = smoothstep(1.0, 14.0, Y);                     // sheet at the lip, plumes further down
    float Spray = smoothstep(18.0, 90.0, Y);                   // and in the end mostly spray
    float Wander = (Nz.Value(float3(X * 0.35 + 64.0, Age * 0.6, Seed + 0.5), 1024.0) - 0.5) * 1.6;
    float Xw = X + Wander * Torn;
    // At the lip: a clear sheet with ropes of white in it.
    float Rope = Nz.Value(float3(Xw * 1.6 + 64.0, Age * 0.8, Seed + 3.5), 1024.0) * 0.5 + Nz.Value(float3(Xw * 4.5 + 64.0, Age * 2.0, Seed + 13.5), 2048.0) * 0.5;
    float Thread = Nz.Value(float3(Xw * 14.0 + 64.0, Age * 5.0, Seed + 7.5), 5120.0);
    float Sheet = smoothstep(0.3, 0.75, Rope + 0.3 * (Thread - 0.5) * Near);
    // Plumes of three sizes, frayed by the air they push through.
    float Fray = (Thread - 0.5) * 0.5 * Near + (Nz.Value(float3(Xw * 5.0 + 64.0, Age * 6.0, Seed + 33.5), 6144.0) - 0.5) * 0.9 * Mid;
    float2 P1 = Nz.Plumes(Xw * 0.55 + 0.35 * Fray + 64.0, Age * 0.9 + 0.12 * Fray, Seed + 1.0);
    float2 P2 = Nz.Plumes(Xw * 1.25 + 0.6 * Fray + 64.0, Age * 1.7 + 0.2 * Fray, Seed + 23.0);
    float2 P3 = Mid > 0.0 ? Nz.Plumes(Xw * 3.0 + 0.9 * Fray + 64.0, Age * 3.3 + 0.3 * Fray, Seed + 41.0) * Mid : float2(0, 0);
    float Plume = 1.0 - (1.0 - 0.9 * P1.x) * (1.0 - 0.7 * P2.x) * (1.0 - 0.45 * P3.x);
    // Torn lace inside them: drops and gaps.
    float Lace = Nz.Value(float3(Xw * 7.0 + 64.0, Age * 9.0, Seed + 19.5), 9216.0) * 0.5 + Thread * 0.5;
    Plume *= lerp(1.0, smoothstep(0.1, 0.6, Lace + 0.4 * Plume), 0.6 * Near);
    // Strands of thinner water between them, and spray that drifts slower than they fall.
    float Strand = smoothstep(0.42, 0.85, Rope + 0.25 * (Thread - 0.5) * Near);
    float Haze = Nz.Value(float3(X * 0.5 + 64.0, UV0.y * 1.6 - T * 0.5 + 512.0 * ceil(T / 1024.0), Seed + 29.5), 4096.0);
    float Veil = lerp(0.06, 0.30, Spray) * smoothstep(0.3, 0.8, Haze);
    Plume = 1.0 - (1.0 - Plume) * (1.0 - 0.45 * Strand);
    White = lerp(Sheet, Plume, Torn);
    float Thick = lerp(lerp(0.22, 0.85, Sheet), 1.0 - (1.0 - 0.95 * Plume) * (1.0 - Veil), Torn);
    // The outline frays: strong water reaches further out than weak.
    float Edge = 1.0 - smoothstep(0.52 + 0.42 * lerp(Sheet, Plume, Torn), 0.74 + 0.36 * lerp(Sheet, Plume, Torn), abs(A));
    Opacity = saturate(Thick * Edge) * smoothstep(-0.02, 0.25, Y);
    White = saturate(0.12 + 0.95 * White + 0.25 * Spray * Haze);
}
// Drops send the light on in every direction: a sheet is about as bright from behind as from the front, brighter where it
// is thick. So the normal leans to the sun, and only the light's shadow and the sky decide.
float3 Nv = normalize(N), Sv = normalize(Sun.xyz);
NormalOut = normalize(lerp(Nv, Sv, 0.75) + 0.001);
Roughness = lerp(0.25, 0.75, White);
Opacity *= Shown;
return Shade * lerp(float3(0.20, 0.26, 0.28), float3(0.84, 0.86, 0.87), White);
"""

# Far terrain is coarser than the bed and would swallow the water: bring it towards the camera, more with distance.
WPO_INPUTS = ["CamV", "CamDist"]
WPO_HLSL = r"""
return CamV * clamp((CamDist - 8000.0) * 0.012, 0.0, 6000.0);
"""
