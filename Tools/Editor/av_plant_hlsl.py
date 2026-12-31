# Copyright AetherVoxel. All rights reserved.
"""
av_plant_hlsl.py - shader code of the generated plants and rocks (av_setup_plants.py builds the materials).

Plain Python, so Tools/check_plant_hlsl.py can compile it in CI without the editor.
Mesh data: see AVPlantBaker.h. Structs come first in each snippet; Unreal allows them inside a function.
"""

NOISE = r"""
struct AVPlantNoise
{
    float Hash(float3 c)
    {
        uint3 u = uint3(int3(c) + 65536);
        uint h = u.x * 1597334677u ^ u.y * 3812015801u ^ u.z * 2798796415u;
        h = (h ^ (h >> 16)) * 0x7feb352du;
        h = (h ^ (h >> 15)) * 0x846ca68bu;
        h ^= h >> 16;
        return float(h & 0xffffffu) / 16777215.0;
    }
    float At(float3 x)
    {
        float3 i = floor(x), f = x - i;
        float3 u = f * f * (3.0 - 2.0 * f);
        float a = lerp(Hash(i), Hash(i + float3(1, 0, 0)), u.x), b = lerp(Hash(i + float3(0, 1, 0)), Hash(i + float3(1, 1, 0)), u.x);
        float c = lerp(Hash(i + float3(0, 0, 1)), Hash(i + float3(1, 0, 1)), u.x), d = lerp(Hash(i + float3(0, 1, 1)), Hash(i + float3(1, 1, 1)), u.x);
        return lerp(lerp(a, b, u.y), lerp(c, d, u.y), u.z);
    }
    float Fbm(float3 x) { return At(x) * 0.5 + At(x * 2.03 + 7.1) * 0.3 + At(x * 4.1 + 3.7) * 0.2; }
};
"""

# Bark (wrapped by UV), stone (projected on three planes in the mesh's own space, so a boulder keeps its
# markings when it leans) and clear crystal.
# Inputs: UV0-UV3, VC (colour, occlusion), Nw world normal, Dw*, Dp* and Du* screen derivatives of the
# world position (cm), the local position (m) and UV0, CamV view vector, Rand per instance, TexCH and
# TexNR the ground arrays. The turn and scale of the instance come from comparing Dw* with Dp*: no
# instance transform is needed, which not every shader stage has.
SOLID_INPUTS = ["UV0", "UV1", "UV2", "UV3", "VC", "Nw", "Dwx", "Dwy", "Dpx", "Dpy", "Dux", "Duy", "CamV", "Rand", "TexCH", "TexNR"]
SOLID = NOISE + r"""
AVPlantNoise Nz;
float3 Tint = VC.rgb * VC.rgb * 2.0;
float Occ = VC.a;
int Id = int(UV1.y + 0.5);
float Wrap = UV3.y;
float3 P = float3(UV2, UV3.x);
float3 N = normalize(Nw);
NormalWS = N;
Roughness = 0.65;
AO = Occ;
Metal = 0.0;
Spec = 0.4;
float3 Out = Tint;
// Local and world frames of the triangle under this pixel.
float3 Cl = cross(Dpx, Dpy), Cw = cross(Dwx, Dwy);
float Ll = length(Cl), Lw = length(Cw);
bool Framed = Ll > 1e-16 && Lw > 1e-12;   // false at ray tracing hits, which have no derivatives
float3 Tl = float3(1, 0, 0), Bl = float3(0, 1, 0), Fl = float3(0, 0, 1), Tw = Tl, Bw3 = Bl, Fw = Fl;
float Scale = 1.0;
[branch] if (Framed)
{
    Fl = Cl / Ll;
    Fw = Cw / Lw;
    Tl = normalize(Dpx);
    Tw = normalize(Dwx);
    Bl = cross(Fl, Tl);
    Bw3 = cross(Fw, Tw);
    Scale = clamp(length(Dwx) * 0.01 / max(length(Dpx), 1e-9), 0.05, 50.0);
}
float3 Nn = normalize(Tl * dot(N, Tw) + Bl * dot(N, Bw3) + Fl * dot(N, Fw));
float3 Nd = Nn;                            // the bumped normal, local
[branch] if (Wrap > 1.5)
{
    // Clear crystal: cloudy veins inside, seen deeper through the faces turned to the eye; growth lines across the faces.
    float Face = saturate(dot(N, normalize(CamV)));
    float3 Q = P - Nn * (0.05 * Face);
    float Cloud = Nz.Fbm(Q * 9.0 + Rand * 31.0), Vein = smoothstep(0.5, 0.75, Nz.Fbm(float3(Q.xy * 6.0, Q.z * 2.5) + 11.0 + Rand * 17.0));
    float Lines = Nz.At(float3(P.xy * 3.0, P.z * 160.0));
    float Dusty = smoothstep(0.55, 0.8, Nz.Fbm(P * 6.0 + 3.0)) * saturate(0.6 - P.z);
    Out = Tint * lerp(0.28, 1.0, Cloud * Cloud * 1.4) * (1.15 - 0.6 * Face);
    Out = lerp(Out, saturate(Tint * 0.7 + 0.22), 0.5 * Vein);
    Out = lerp(Out, float3(0.24, 0.20, 0.16), 0.7 * Dusty);
    Roughness = lerp(0.06 + 0.10 * Lines, 0.75, Dusty) + 0.12 * Vein;
    Spec = 0.6;
}
else [branch] if (Id > 0)
{
    float Foot = 0.0005; // keeps a mip where derivatives are missing (ray tracing hits)
    float3 Px = Dpx * Scale, Py = Dpy * Scale;
    [branch] if (Wrap > 0.5)
    {
        // Bark: u round the limb, v along it, in tiles of 1 m.
        float2 gx = Dux + float2(Foot, 0), gy = Duy + float2(0, Foot);
        float4 Ch = TexCH.SampleGrad(TexCHSampler, float3(UV0, Id - 1), gx, gy);
        float4 Nr = TexNR.SampleGrad(TexNRSampler, float3(UV0, Id - 1), gx, gy);
        float2 n = Nr.xy * 2.0 - 1.0;
        // Tangents from how position and UV change across the screen.
        float3 Ra = cross(Dpy, Nn), Rb = cross(Nn, Dpx);
        float Det = dot(Dpx, Ra), Sg = Det < 0.0 ? -1.0 : 1.0;
        float3 T = (Dux.x * Ra + Duy.x * Rb) * Sg, B = (Dux.y * Ra + Duy.y * Rb) * Sg;
        T /= max(length(T), 1e-9);
        B /= max(length(B), 1e-9);
        Nd = normalize(Nn * sqrt(saturate(1.0 - dot(n, n))) + T * n.x + B * n.y);
        // Algae and damp climb from the foot of the trunk.
        float Damp = saturate(0.8 - P.z * 0.7) * Nz.Fbm(P * 5.0 + Rand * 13.0);
        Out = Ch.rgb * Tint * (0.85 + 0.3 * Rand);
        Out = lerp(Out, Out * float3(0.55, 0.68, 0.40), Damp);
        Roughness = Nr.z;
        AO *= Nr.w;
    }
    else
    {
        // Stone: the same surface as the ground it broke from, and a second one (moss, snow) where V says.
        float3 Bw = abs(Nn);
        Bw *= Bw;
        Bw *= Bw;
        Bw = max(Bw / dot(Bw, 1.0) - 0.06, 0.0);
        Bw /= dot(Bw, 1.0);
        float3 Pm = P * Scale + float3(3.7, 5.1, 1.9) * floor(Rand * 64.0);
        Px += float3(Foot, 0, Foot);
        Py += float3(0, Foot, Foot);
        int Second = int(UV0.x + 0.5);
        float Share = Second > 0 ? saturate(UV0.y + (Nz.Fbm(Pm * 6.0) - 0.5) * 0.7) : 0.0;
        float4 Ca = 0, Na = 0, Cb = 0, Nb = 0;
        float3 Wa = 0, Wb = 0;
        [loop] for (int p = 0; p < 3; ++p)
        {
            float w = p == 0 ? Bw.x : (p == 1 ? Bw.y : Bw.z);
            [branch] if (w > 0.0)
            {
                float2 uv = p == 0 ? Pm.zy : (p == 1 ? Pm.xz : Pm.xy);
                float2 gx = p == 0 ? Px.zy : (p == 1 ? Px.xz : Px.xy), gy = p == 0 ? Py.zy : (p == 1 ? Py.xz : Py.xy);
                [loop] for (int s = 0; s < 2; ++s)
                {
                    int id = s == 0 ? Id : Second;
                    float ws = s == 0 ? 1.0 - Share : Share;
                    [branch] if (id > 0 && ws > 0.0)
                    {
                        float k = 1.0 / TileM[id];
                        float4 c = TexCH.SampleGrad(TexCHSampler, float3(uv * k, id - 1), gx * k, gy * k);
                        float4 r = TexNR.SampleGrad(TexNRSampler, float3(uv * k, id - 1), gx * k, gy * k);
                        float2 n = r.xy * 2.0 - 1.0;
                        float z = sqrt(saturate(1.0 - dot(n, n)));
                        float3 q = p == 0 ? float3(z * Nn.x, n.y + Nn.y, n.x + Nn.z) : (p == 1 ? float3(n.x + Nn.x, z * Nn.y, n.y + Nn.z) : float3(n.x + Nn.x, n.y + Nn.y, z * Nn.z));
                        if (s == 0) { Ca += c * w; Na += r * w; Wa += q * w; }
                        else        { Cb += c * w; Nb += r * w; Wb += q * w; }
                    }
                }
            }
        }
        // Height blend: moss and snow lie in the hollows first.
        float M = Second > 0 ? smoothstep(-0.12, 0.12, Share - 0.5 + (Cb.a - Ca.a) * 0.35 * step(0.001, Share) * step(Share, 0.999)) : 0.0;
        M = Share <= 0.0 ? 0.0 : (Share >= 1.0 ? 1.0 : M);
        Out = lerp(Ca.rgb * Tint, Cb.rgb, M) * (0.82 + 0.36 * Nz.Fbm(Pm * 1.3 + 9.0));
        Roughness = lerp(Na.z, Nb.z, M);
        AO *= lerp(Na.w, Nb.w, M);
        Nd = normalize(lerp(Wa, Wb, M) + Nn * 1e-3);
        // Earth stains the foot.
        float Soil = saturate(0.7 - P.z * Scale * 3.0) * Nz.Fbm(Pm * 4.0 + 5.0);
        Out = lerp(Out, Out * float3(0.62, 0.54, 0.44), Soil);
    }
}
if (Framed) NormalWS = normalize(Tw * dot(Nd, Tl) + Bw3 * dot(Nd, Bl) + Fw * dot(Nd, Fl));
return Out;
"""


def solid_code(tiles):
    """tiles: metres per tile of every surface id (Ground::TileMetres)."""
    table = "static const float TileM[%d] = {%s};\n" % (len(tiles), ", ".join("%.1f" % t for t in tiles))
    head, body = SOLID.split("AVPlantNoise Nz;\n", 1)
    return head + table + "AVPlantNoise Nz;\n" + body


# Leaves, petals and blades (light shines through), and skin: caps, bladders, cactus flesh.
LEAF_INPUTS = ["UV0", "UV1", "UV2", "UV3", "VC", "Nw", "Face", "Dist", "Rand"]
LEAF = NOISE + r"""
AVPlantNoise Nz;
float3 C = VC.rgb * VC.rgb * 2.0;
float3 P = float3(UV2, UV3.x);
float Near = saturate(1.5 - Dist * 0.01 / 12.0); // fine marks fade before they are smaller than a pixel
AO = VC.a;
Glow = 0;
// The engine turns the normal of a two-sided surface seen from behind. Crowns are shaded as volumes,
// with leaf normals that point out of the crown whichever side shows, so undo it for leaves.
NormalWS = UV3.y > 0.5 ? normalize(Nw) : normalize(Nw) * Face;
// No two plants of a stand share a colour: some yellower, some bluer, some paler.
C *= lerp(float3(1.10, 1.02, 0.82), float3(0.90, 0.99, 1.08), Rand) * (0.88 + 0.24 * frac(Rand * 7.31));
[branch] if (UV3.y > 0.5)
{
    float Pore = Nz.Fbm(P * 90.0), Stain = Nz.Fbm(P * 7.0 + Rand * 19.0);
    C *= 0.82 + 0.36 * Stain;
    C *= lerp(1.0, 0.8 + 0.4 * Pore, Near);
    Roughness = 0.42 + 0.25 * Pore;
    Through = C * 0.18;
    Glow = C * UV1.y * (0.6 + 0.8 * Stain);
}
else
{
    float Side = abs(UV0.x - 0.5) * 2.0;                       // 0 midrib .. 1 edge
    float Rib = (1.0 - smoothstep(0.03, 0.10, Side)) * (1.0 - 0.6 * UV0.y);
    float Veins = 1.0 - smoothstep(0.0, 0.30, abs(frac(UV0.y * 9.0 - Side * 1.6) - 0.5) * 2.0);
    float Blot = Nz.Fbm(P * 23.0);
    C *= 0.86 + 0.28 * Blot;
    C = lerp(C, C * 1.35 + 0.01, Near * 0.6 * Rib);
    C *= 1.0 + Near * 0.14 * Veins;
    // Some tips and edges have dried.
    float Dry = smoothstep(0.55, 0.85, Blot + 0.35 * Side * UV0.y) * 0.5;
    C = lerp(C, dot(C, float3(0.3, 0.6, 0.1)) * float3(1.5, 1.05, 0.45), Dry);
    Roughness = lerp(0.46, 0.68, Blot);
    // Light through a leaf comes out yellower; veins and dry spots block it.
    Through = C * float3(0.95, 1.05, 0.45) * (1.0 - 0.45 * Rib * Near) * (1.0 - 0.6 * Dry) * lerp(0.5, 1.0, VC.a);
    Glow = C * UV1.y;
}
return C;
"""

# Wind (cm): the whole plant leans and rocks, boughs follow with a delay, leaves flutter.
# Works in the plant's own size: archetypes scale plants by a third or so, which wind does not show.
# Rooted: nothing moves at the ground.
WIND_INPUTS = ["UV1", "UV2", "UV3", "Obj", "T", "Wind", "Sway", "Press"]
_BAKED = r"""
float3 P = float3(UV2, UV3.x);
// Flex and the plant's height share UV1.x (Plants::PackSway): Nanite has no fifth UV set.
float Step8 = floor(UV1.x * 0.5);
float Flex = saturate(UV1.x - 2.0 * Step8 - 0.5);
float Height = max(0.04 * exp2(Step8 / 8.0), 0.05);
float3 UpW = 0;
"""
_SWAY = r"""
float Q = saturate(P.z / Height);
float Zcm = max(P.z, 0.0) * 100.0;
float Speed = min(length(Wind.xyz), 30.0);
float3 Dir = Speed > 0.01 ? Wind.xyz / max(length(Wind.xyz), 0.01) : float3(0, 0, 0);
float Phase = dot(Obj, float3(0.0013, 0.0017, 0.0011));
// Low plants bend far further than trunks. Bigger plants rock more slowly.
float Tilt = Speed * (0.0035 + 0.020 * exp(-Height / 1.5));
float Slow = 1.0 / sqrt(max(Height, 0.3));
float Rock = 0.62 + 0.38 * sin(T * (1.2 + 2.4 * Slow) + Phase) * (1.0 + Wind.w);
float3 Off = Dir * (Tilt * Zcm * Q * Rock);
// Boughs: a slower wave that depends on where in the crown it is.
float Where = dot(P, float3(1.9, 1.3, 0.8));
float Bough = Flex * min(Speed, 18.0) * 0.45 * saturate(Height * 0.4) * sin(T * 2.1 + Phase * 3.0 + Where * 0.7);
// Leaves: quick, small, each on its own beat.
float Beat = Flex * min(Speed, 14.0) * 0.10 * saturate(Height * 3.0) * (0.4 + Wind.w);
float3 Jitter = float3(sin(T * 9.0 + Where * 17.0), sin(T * 11.0 + Where * 23.0 + 2.0), sin(T * 10.0 + Where * 19.0 + 4.0));
bool Upright = dot(UpW, UpW) > 0.5; // which way is up is known
float3 Loose = Upright ? cross(UpW, Dir) * 0.35 + UpW * 0.4 : float3(0.25, 0.25, 0.4);
Off += (Dir * 0.6 + Loose) * Bough + Jitter * Beat;
Off *= Sway * saturate(Q * 8.0);
// A stem that bends does not grow: its tip comes down by what the curve takes.
float Lean = dot(Off, Dir);
float Steep = Lean / max(Zcm, 1.0), Short = 1.0 / sqrt(1.0 + Steep * Steep);
if (Upright) Off -= Dir * (Lean * (1.0 - Short)) + UpW * (1.3 * Zcm * (1.0 - Short));
// Trampled, parted and blown aside (MF_AVGrassInteraction): low plants only.
return Off + (Height < 1.6 ? Press : 0.0);
"""
WIND = _BAKED + _SWAY

# The same wind for a scanned plant, which carries no sway data: its own position (cm) says how high and how far
# out a leaf is. Tall is the plant's height in its mesh, m; Centre the planet's middle. No axis of the world is used but
# for the leaves' flutter, so it holds anywhere on a planet (Tools/check_plant_hlsl.py bends stems at the equator and the pole).
SCAN_WIND_INPUTS = ["Local", "Tall", "Obj", "Centre", "T", "Wind", "Sway", "Press"]
SCAN_WIND = r"""
float3 P = Local * 0.01;
float Height = max(Tall, 0.05);
float Flex = saturate(P.z / Height) * saturate(0.25 + length(P.xy) / (0.35 * Height));
float3 UpW = normalize(Obj - Centre.xyz);
""" + _SWAY

# A scanned leaf: its own colour and the light it lets through, no two plants of a stand alike.
# Deep: 0..1, how dark it is at the foot of a dense tuft. Grass casts no shadow of its own (that was most of its cost), so
# this is what gives it depth.
SCAN_LEAF_INPUTS = ["Base", "Sss", "Rand", "Clear", "Deep", "Tall", "WP", "Obj", "Centre"]
SCAN_LEAF = r"""
float3 Tone = lerp(float3(1.08, 1.02, 0.86), float3(0.92, 0.99, 1.06), Rand) * (0.88 + 0.24 * frac(Rand * 7.31));
float Up01 = saturate(dot(WP - Obj, normalize(Obj - Centre.xyz)) * 0.01 / (0.5 * max(Tall, 0.05)));
Tone *= 1.0 - Deep * (1.0 - Up01) * (1.0 - Up01);
Through = saturate(Sss * Tone * Clear);
return saturate(Base * Tone);
"""

# Rain and snow, as on the terrain (TERRAIN_WEATHER_HLSL in av_setup_environment.py).
# P: any coordinates fixed to the plant, about a unit per metre (patches of snow must not swim as it sways).
WEATHER_INPUTS = ["BaseColor", "Rough", "NormalWS", "WP", "Centre", "Weather", "P"]
WEATHER = NOISE + r"""
float3 Up = normalize(WP - Centre.xyz);
float Upward = dot(normalize(NormalWS), Up);
float Flat = saturate((Upward - 0.35) / 0.45);
float Wet = saturate(Weather.x * 4.0); // wet through after a minute, as the ground is
Wet *= 2.0 - Wet;
float3 C = BaseColor * lerp(1.0, lerp(0.85, 0.6, saturate(Rough)), Wet * (0.4 + 0.6 * Flat));
// Not a mirror: glossier than this, whole bushes turned white under a grey sky.
RoughOut = lerp(Rough, min(Rough, lerp(0.55, 0.38, Flat)), Wet * 0.8);
[branch] if (Weather.y > 0.002)
{
    // Leaves and boughs carry far less than the ground: they are white early, on top first, in clumps.
    AVPlantNoise Nz;
    float Clump = Nz.At(P * 5.0 + 3.0) * 0.6 + Nz.At(P * 17.0) * 0.4;
    float Lay = saturate(Weather.y * 1.6) * smoothstep(-0.05, 0.65, Upward);
    float Snow = smoothstep(Clump * 0.75 - 0.10, Clump * 0.75 + 0.10, Lay) * saturate(Lay * 20.0);
    C = lerp(C, float3(0.86, 0.88, 0.92), Snow * 0.95);
    RoughOut = lerp(RoughOut, 0.75, Snow);
}
return C;
"""

# The same for scanned herbs. A film of water fills the hairs and wax that make a leaf dull: it turns deeper and more
# saturated, on both sides, and mirrors the sky wherever the film lies smooth. Beads break the mirror up.
# Sss: the light let through, which the water dims a little and snow stops. Grip: how far down a steep blade snow holds
# (0 for flat leaves; grass stands too steep to carry any without it).
WEATHER_LEAF_INPUTS = WEATHER_INPUTS + ["Sss", "Grip"]
WEATHER_LEAF = NOISE + r"""
float3 Up = normalize(WP - Centre.xyz);
float Upward = dot(normalize(NormalWS), Up);
float Flat = smoothstep(-0.2, 0.6, Upward);
float Wet = saturate(Weather.x * 4.0);
Wet *= 2.0 - Wet;
AVPlantNoise Nz;
float3 C = BaseColor * lerp(1.0, 0.56, Wet * (0.7 + 0.3 * Flat));
C = max(lerp(dot(C, float3(0.3, 0.6, 0.1)), C, 1.0 + 0.25 * Wet), 0.0);
ThroughOut = Sss * lerp(1.0, 0.75, Wet);
RoughOut = Rough;
[branch] if (Wet > 0.002)
{
    // Not below 0.2: from there on Lumen traces a ray for every leaf pixel.
    float Bead = smoothstep(0.45, 0.75, Nz.At(P * 70.0));
    RoughOut = lerp(Rough, min(Rough, lerp(0.36, 0.22, Flat) + 0.16 * Bead), Wet);
}
[branch] if (Weather.y > 0.002)
{
    float Clump = Nz.At(P * 5.0 + 3.0) * 0.6 + Nz.At(P * 17.0) * 0.4;
    float Lay = saturate(Weather.y * 1.6) * smoothstep(-0.05, 0.65, Upward + Grip);
    float Snow = smoothstep(Clump * 0.75 - 0.10, Clump * 0.75 + 0.10, Lay) * saturate(Lay * 20.0);
    C = lerp(C, float3(0.86, 0.88, 0.92), Snow * 0.95);
    RoughOut = lerp(RoughOut, 0.75, Snow);
    ThroughOut *= 1.0 - 0.8 * Snow;
}
return C;
"""
