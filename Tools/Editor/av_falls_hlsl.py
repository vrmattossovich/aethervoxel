# Copyright AetherVoxel. All rights reserved.
"""
av_falls_hlsl.py - shader code of mountain streams and waterfalls (M_AVWaterfall, UAVValleySubsystem).

Plain Python, so Tools/check_falls_hlsl.py can compile it in CI without the editor. The mesh comes from
Pure/AVFallingWater.h: UV0 = place across the water (-1..1) and seconds since the source, UV1 = falling 0..1
and foam 0..1. A pattern in (seconds since the source - clock) drifts at the water's own speed.
"""
import av_snow_hlsl

INPUTS = ["UV0", "UV1", "T", "Shade", "RainGlow", "AmbientScale", "CamDist"]
HLSL = av_snow_hlsl.NOISE_HLSL + r"""
AVNoise Nz;
float A = UV0.x, Fall = UV1.x;
float Age = UV0.y - T;                                      // carried along with the water
Age -= 1024.0 * floor(Age / 1024.0);
// Falling water tears into strands that part and close again on the way down.
float Fine = saturate(1.0 - CamDist / 25000.0);             // details narrower than a pixel only shimmer
float Drift = 1.5 * Nz.Value(float3(A * 1.5, Age * 0.5, 3.5), 512.0);
float Strand = Nz.Value(float3(A * 5.0 + Drift + 64.0, Age * 2.0, 0.5), 2048.0);
float Thread = Nz.Value(float3(A * 17.0 + Drift * 2.0 + 64.0, Age * 5.0, 7.5), 5120.0);
float Pulse = Nz.Value(float3(A * 1.2 + 64.0, Age * 4.0, 11.5), 4096.0); // the water comes over the lip in surges
// Strong strands reach further out than weak ones, so the outline frays and moves.
float Body = lerp(0.5, Strand * 0.6 + Thread * 0.4, 0.3 + 0.7 * Fine);
float Reach = 0.35 + 0.9 * lerp(0.45, Body, 0.4 + 0.6 * Fine) + 0.3 * (Pulse - 0.5);
float Ragged = 1.0 - smoothstep(Reach - 0.3, Reach, abs(A));
Ragged *= 1.0 - smoothstep(0.85, 1.0, abs(A));
float FallWhite = smoothstep(0.17, 0.66, Body + 0.45 * (Pulse - 0.5) - 0.12 * abs(A));
float FallOpacity = Ragged * lerp(0.22, 0.93, FallWhite);
// The stream: clear dark water with a glint of ripples, and foam that thins out below each fall.
float Ripple = Nz.Value(float3(A * 4.0 + 64.0, Age * 3.0, 2.5), 3072.0);
float Froth = Nz.Value(float3(A * 7.0 + 64.0, Age * 6.0, 5.5), 6144.0) * 0.6 + 0.4 * Ripple;
float Foam = smoothstep(1.0 - 0.85 * UV1.y, 1.15 - 0.75 * UV1.y, Froth + 0.12);
float Edge = 1.0 - smoothstep(0.7, 1.0, abs(A));
float StreamOpacity = Edge * lerp(0.42 + 0.12 * Ripple, 0.92, Foam);
float White = lerp(Foam, FallWhite, Fall);
Opacity = saturate(lerp(StreamOpacity, FallOpacity, Fall));
Roughness = lerp(0.08, 0.55, White);
float3 Alb = lerp(float3(0.035, 0.06, 0.06), lerp(float3(0.62, 0.72, 0.76), float3(0.93, 0.95, 0.97), White), max(White, Fall));
Emissive = Alb * RainGlow * AmbientScale;
return Shade * Alb;
"""

# Far terrain is coarser than the bed and would swallow the water: bring it towards the camera, more with distance.
WPO_INPUTS = ["CamV", "CamDist"]
WPO_HLSL = r"""
return CamV * clamp((CamDist - 8000.0) * 0.012, 0.0, 6000.0);
"""
