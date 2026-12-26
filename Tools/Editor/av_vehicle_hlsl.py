# Copyright AetherVoxel. All rights reserved.
"""
av_vehicle_hlsl.py - the shading code of the shared vehicle materials, as plain strings.

Kept apart from av_setup_vehicles.py (which needs the Unreal Editor) so CI can compile it and check
its finish table against the C++ enum: Tools/check_vehicle_hlsl.py.

Inputs come from AVHardSurface.h's vertex contract: UV0 metres on the surface, UV1 the place on the
vehicle, vertex colour R wear, G cavity, B finish / 32. Every pattern is procedural and has a true
size, so rivets are 5 mm heads at any distance and nothing tiles. Lines thinner than a pixel fade
out by coverage (PixelM, the pixel's size in metres from its depth) instead of shimmering.
"""

# Must match AV::HardSurface::Finish (AVHardSurface.h).
FINISHES = [
    "SkinFuselage", "SkinWing", "SkinTail", "BareMetal", "Chrome", "DarkMetal", "Rubber", "CockpitBlack",
    "Leather", "Webbing", "HotSteel", "Stencil", "Cavity", "LensRed", "LensGreen", "LensWhite", "Accent",
    "CockpitGrey", "Composite", "LandingLens", "Placard", "Beacon", "WarnRed",
]

SURFACE_INPUTS = ["UV0", "UV1", "VC", "PixelM", "UpDot", "PaintA", "PaintB", "PaintC", "Wear", "Dirt", "Soot", "Frost", "Snow",
                  "Dust", "DustColor", "Wetness", "Damage", "SkinHeat", "NavLight", "Beacon", "LandingLight"]
SURFACE_OUTPUTS = [("Metallic", 1), ("Roughness", 1), ("NormalTS", 3), ("Emissive", 3), ("AO", 1), ("Specular", 1)]

# Custom-node code runs inside a function, where HLSL allows no function definitions: the helpers
# live as methods of a local struct.
COMMON = r"""
struct AVVehicleFns {
    float hash(float2 p) { float3 q = frac(float3(p.x, p.y, p.x) * 0.1031); q += dot(q, q.yzx + 33.33); return frac((q.x + q.y) * q.z); }
    float noise(float2 p) {
        float2 i = floor(p), f = frac(p); float2 u = f * f * (3.0 - 2.0 * f);
        return lerp(lerp(hash(i), hash(i + float2(1, 0)), u.x), lerp(hash(i + float2(0, 1)), hash(i + float2(1, 1)), u.x), u.y);
    }
    float fbm(float2 p) { return (0.5 * noise(p) + 0.25 * noise(p * 2.03 + 7.1) + 0.125 * noise(p * 4.11 + 3.7)) * 1.143; }
    // Coverage of a line of half width w at distance d, softened to the pixel and faded once thinner than it.
    float cover(float d, float w, float px) { return (1.0 - smoothstep(w - 0.5 * px, w + 0.5 * px + 1e-5, d)) * saturate(2.0 * w / max(px, 1e-5)); }
    float bell(float x, float w) { float t = x / w; return exp(-t * t); }
    // Distance to a rounded rectangle's outline.
    float rrect(float2 p, float2 h, float r) { float2 q = abs(p) - h + r; return length(max(q, 0.0)) + min(max(q.x, q.y), 0.0) - r; }
};
AVVehicleFns AVV;
"""

SURFACE_CODE = COMMON + r"""
int fin = (int)floor(VC.b * 32.0 + 0.5);
float2 p = UV0;                               // metres on the surface
float px = max(PixelM, 1e-5);
float3 base = PaintA;
float metal = 0.0, rough = 0.5, spec = 0.5, chipBase = 0.0;
float3 em = float3(0, 0, 0);
float2 g = float2(0, 0);                      // height gradient (d height / d p): the normal
bool skin = fin <= 2 || fin == 16;
float macro = AVV.fbm(p * 1.3 + 11.0);
float fine = AVV.noise(p * 90.0);
float gap = 0.0;                              // recessed gaps (dark, rough)
float fastener = 0.0;

if (skin) {
    // --- Livery: warm white over graphite, one orange sweep edged by a thin graphite line ---
    float lx = UV1.x, lz = UV1.y;
    if (fin == 0) {
        float sweep = -0.13 + 0.030 * (lx + 0.6) * (lx + 0.6);          // rises toward nose and tail
        float bandW = 0.036 + 0.022 * saturate((-lx - 0.2) * 0.3);
        float d = lz - sweep;
        float under = 1.0 - smoothstep(-0.5 * px, 0.5 * px, d + bandW + 0.030);
        base = lerp(PaintA, PaintC, under);
        base = lerp(base, PaintB, AVV.cover(abs(d), bandW, px));
        // Matte anti-glare panel on top of the cowling.
        float glare = lerp(0.505, 0.235, saturate((lx - 1.85) / 0.85));
        float ag = smoothstep(-0.5 * px, 0.5 * px, lz - glare) * step(1.852, lx);
        base = lerp(base, float3(0.018, 0.019, 0.021), ag);
        rough = lerp(0.24, 0.62, ag);
    } else if (fin == 1) {
        // Wing and tailplane: orange tip band cut on the bias, graphite de-icing boot along the nose.
        float tip = (lx < -3.0 ? lz - 1.38 : lz - 4.72) - 0.35 * (lx < -3.0 ? lx + 4.4 : lx + 0.5);
        base = lerp(PaintA, PaintB, smoothstep(-0.5 * px, 0.5 * px, tip));
        base = lerp(base, PaintC, AVV.cover(abs(tip + 0.055), 0.016, px));
        rough = 0.24;
        float boot = AVV.cover(abs(p.y), 0.075, px) * step(1.0, lz) * step(lz, lx < -3.0 ? 1.62 : 5.25);
        base = lerp(base, float3(0.022, 0.023, 0.025), boot);
        rough = lerp(rough, 0.55, boot);
        // Non-skid walkway on the root (upper side).
        float walk = (lx > -3.0 && p.y > 0.0) ? saturate((0.24 - abs(lz - 0.82)) / max(px, 0.002)) * saturate((0.60 - abs(lx + 0.42)) / max(px, 0.002)) : 0.0;
        float grit = AVV.noise(p * 700.0) * saturate(0.0025 / px);
        base = lerp(base, float3(0.03, 0.031, 0.033) * (0.8 + 0.6 * grit), walk);
        rough = lerp(rough, 0.92, walk);
        g += (grit - 0.5) * 0.5 * walk;
    } else if (fin == 2) {
        // Fin: orange, with two bias cuts of white and graphite near the root.
        float d = lz + 0.42 * (lx + 4.4) - 0.62;
        base = lerp(PaintA, PaintB, smoothstep(-0.5 * px, 0.5 * px, d));
        base = lerp(base, PaintC, AVV.cover(abs(d + 0.055), 0.018, px));
        rough = 0.24;
    } else {
        base = PaintB;
        rough = 0.26;
    }

    // --- Panel lines: butt joints 1.8 mm wide, frames and stringers offset row by row ---
    float2 cell = fin == 0 ? float2(0.62, 0.47) : (fin == 1 ? float2(0.72, 0.41) : float2(0.48, 0.44));
    float2 q = p / cell;
    float row = floor(q.y);
    q.x += 0.37 * AVV.hash(float2(row, 5.0 + (float)fin));
    float2 id = float2(floor(q.x), row), f = frac(q);
    float2 toSeam = min(f, 1.0 - f) * cell;
    float2 sgn = float2(f.x < 0.5 ? 1.0 : -1.0, f.y < 0.5 ? 1.0 : -1.0);
    if (fin == 16) { toSeam = float2(1, 1); }
    float sx = AVV.cover(toSeam.x, 0.0011, px), sy = AVV.cover(toSeam.y, 0.0011, px);
    gap = max(sx, sy);
    // Skins are never quite flat: a slight pillow between frames bends the reflections.
    float2 bow = (f - 0.5) * cell;
    g += -bow * 0.055 * (0.5 + AVV.hash(id + 3.0)) * (fin == 16 ? 0.0 : 1.0);
    // Dimpled flush rivets along each joint: 5 mm heads every 30 mm, 14 mm from the edge.
    float2 rp = float2(toSeam.x - 0.014, (frac(p.y / 0.030) - 0.5) * 0.030);
    float2 rq = float2((frac(p.x / 0.030) - 0.5) * 0.030, toSeam.y - 0.014);
    float r1 = length(rp), r2 = length(rq);
    float rr = min(r1, r2);
    float2 rd = r1 < r2 ? float2(rp.x * sgn.x, rp.y) : float2(rq.x, rq.y * sgn.y);
    float seen = saturate(0.004 / px) * (fin == 16 ? 0.0 : 1.0);
    float rim = AVV.bell(rr - 0.0025, 0.0006) * seen;
    fastener = rim;
    g += rd / max(rr, 1e-4) * AVV.bell(rr - 0.0034, 0.0012) * 0.16 * seen;
    // Access hatches: one cell in seven has a screwed rounded panel in it.
    if (AVV.hash(id + 41.0) > 0.86 && fin != 16) {
        float2 c = (f - 0.5) * cell;
        float2 h = float2(0.075, 0.055) + 0.05 * float2(AVV.hash(id + 9.0), AVV.hash(id + 10.0));
        float dr = AVV.rrect(c, h, 0.018);
        gap = max(gap, AVV.cover(abs(dr), 0.0010, px));
        float2 cs = abs(c) - h + 0.014;
        float ds = length(cs);
        float screw = AVV.cover(ds, 0.0036, px);
        fastener = max(fastener, 0.7 * screw);
        base = lerp(base, float3(0.35, 0.35, 0.36), 0.8 * screw);
    }
    // Panels weather and get replaced one by one: small tone and gloss steps.
    float pv = AVV.hash(id + 17.0);
    base *= 0.965 + 0.05 * pv;
    rough += 0.05 * (pv - 0.5) + 0.07 * (macro - 0.5);
    // Orange peel.
    g += (float2(AVV.noise(p * 230.0), AVV.noise(p * 230.0 + 31.0)) - 0.5) * 0.020 * saturate(0.003 / px);
    chipBase = 1.0;
}
else if (fin == 3 || fin == 5) {
    float br = AVV.noise(float2(p.x * 900.0, p.y * 12.0)) * saturate(0.0012 / px) + 0.5 * (1.0 - saturate(0.0012 / px));
    base = fin == 3 ? float3(0.80, 0.81, 0.82) : float3(0.085, 0.088, 0.095);
    metal = fin == 3 ? 1.0 : 0.75;
    rough = (fin == 3 ? 0.30 : 0.42) + 0.12 * (br - 0.5) + 0.12 * (macro - 0.5);
    g.x += (br - 0.5) * 0.06;
}
else if (fin == 4) { base = float3(0.77, 0.78, 0.79); metal = 1.0; rough = 0.07 + 0.05 * macro; }
else if (fin == 6) {
    base = float3(0.021, 0.021, 0.022) * (0.8 + 0.5 * macro);
    rough = 0.80 + 0.1 * fine;
    g += (float2(AVV.noise(p * 420.0), AVV.noise(p * 420.0 + 17.0)) - 0.5) * 0.10 * saturate(0.002 / px);
}
else if (fin == 7) {
    // Crackle paint: a fine cellular grain.
    float k = saturate(0.0016 / px);
    float a = AVV.noise(p * 850.0), b = AVV.noise(p * 850.0 + float2(0.6, 0.0)), c = AVV.noise(p * 850.0 + float2(0.0, 0.6));
    base = float3(0.017, 0.018, 0.019) * (0.85 + 0.3 * a);
    rough = 0.68;
    g += float2(a - b, a - c) * 0.55 * k;
}
else if (fin == 8) {
    // Leather: pebbled grain, long soft creases, a waxy sheen where it is rubbed.
    float k = saturate(0.003 / px);
    float a = AVV.noise(p * 380.0), b = AVV.noise(p * 380.0 + float2(0.5, 0.0)), c = AVV.noise(p * 380.0 + float2(0.0, 0.5));
    float crease = AVV.fbm(p * float2(9.0, 22.0));
    base = float3(0.105, 0.048, 0.024) * (0.72 + 0.5 * crease) * (0.9 + 0.2 * a);
    rough = 0.50 + 0.16 * a - 0.12 * macro;
    g += float2(a - b, a - c) * 0.30 * k + (crease - 0.5) * 0.10;
}
else if (fin == 9) {
    // Webbing: 1.6 mm weave with darker edges.
    float k = saturate(0.0012 / px);
    float2 w = frac(p / 0.0022) - 0.5;
    float over = (frac(floor(p.x / 0.0022) * 0.5 + floor(p.y / 0.0022) * 0.5) > 0.25) ? 1.0 : 0.0;
    base = float3(0.10, 0.105, 0.095) * lerp(1.0, 0.7 + 0.5 * over, k);
    rough = 0.86;
    g += w * (over > 0.5 ? float2(0.9, 0.2) : float2(0.2, 0.9)) * k;
}
else if (fin == 10) {
    // Heat-tempered steel: straw, bronze, violet, blue bands along the pipe, soot at the mouth.
    float t = saturate(0.55 * AVV.fbm(p * 6.0) + 0.6 * frac(abs(UV1.x) * 1.7));
    float3 tint = lerp(float3(0.62, 0.50, 0.33), float3(0.46, 0.27, 0.18), saturate(t * 3.0));
    tint = lerp(tint, float3(0.27, 0.19, 0.34), saturate(t * 3.0 - 1.0));
    tint = lerp(tint, float3(0.20, 0.29, 0.44), saturate(t * 3.0 - 2.0));
    base = lerp(float3(0.52, 0.50, 0.48), tint, 0.75);
    metal = 1.0;
    rough = 0.34 + 0.2 * macro;
}
else if (fin == 11) { base = float3(0.020, 0.021, 0.023); rough = 0.38; }
else if (fin == 12) { base = float3(0.008, 0.008, 0.009); rough = 0.95; spec = 0.15; }
else if (fin == 13 || fin == 14 || fin == 15) {
    float3 lens = fin == 13 ? float3(0.45, 0.012, 0.008) : (fin == 14 ? float3(0.010, 0.33, 0.085) : float3(0.62, 0.64, 0.66));
    float3 lit = fin == 13 ? float3(1.0, 0.045, 0.02) : (fin == 14 ? float3(0.03, 1.0, 0.24) : float3(1.0, 0.97, 0.92));
    float rib = 0.75 + 0.25 * sin(p.x * 2100.0) * saturate(0.0015 / px);
    base = lens * rib; rough = 0.06; spec = 0.6;
    em = lit * NavLight * 45.0 * rib;
}
else if (fin == 17) {
    // Cockpit liner: satin grey-green over sheet, scuffed.
    base = float3(0.125, 0.135, 0.135) * (0.86 + 0.28 * macro);
    rough = 0.55 + 0.15 * (macro - 0.5);
    float2 c = frac(p / float2(0.42, 0.24)) ; float2 d = min(c, 1.0 - c) * float2(0.42, 0.24);
    gap = max(AVV.cover(d.x, 0.0009, px), AVV.cover(d.y, 0.0009, px)) * 0.7;
    chipBase = 0.7;
}
else if (fin == 18) {
    // Carbon twill under lacquer: 2 x 2 weave, 3 mm tows, whose sheen flips with direction.
    float k = saturate(0.0018 / px);
    float2 c = floor(p / 0.003);
    float tw = frac((c.x + c.y) * 0.25) < 0.5 ? 1.0 : 0.0;
    base = float3(0.018, 0.019, 0.021) * lerp(1.15, 0.7 + 0.9 * tw, k);
    rough = 0.22 + 0.1 * macro;
    g += (tw > 0.5 ? float2(0.10, 0.0) : float2(0.0, 0.10)) * k;
}
else if (fin == 19) { base = float3(0.70, 0.72, 0.75); metal = 0.6; rough = 0.05; em = float3(1.0, 0.95, 0.86) * LandingLight * 160.0; }
else if (fin == 20) { base = float3(0.72, 0.73, 0.70); rough = 0.5; em = float3(0.72, 0.80, 0.72) * 0.012; }
else if (fin == 21) { base = float3(0.40, 0.012, 0.008); rough = 0.06; em = float3(1.0, 0.05, 0.02) * Beacon * 90.0; }
else { base = float3(0.46, 0.024, 0.014) * (0.9 + 0.2 * macro); rough = 0.36; chipBase = 0.6; }

// --- Gaps and fasteners ---
base *= 1.0 - 0.82 * gap;
rough = lerp(rough, 0.85, gap);
metal *= 1.0 - gap;
base *= 1.0 - 0.35 * fastener;

// --- Wear: paint chips to primer, then to bright metal, at edges, joints and fasteners ---
bool dry = fin == 6 || fin == 8 || fin == 9 || (fin >= 11 && fin <= 15) || fin >= 19 && fin <= 21;
float chipN = AVV.fbm(p * 34.0) * 0.65 + AVV.noise(p * 160.0) * 0.35;
float closeUp = saturate(0.006 / px);
float edge = saturate(VC.r * (skin ? 0.75 : 0.45) + 0.26 * gap * chipBase + 0.32 * fastener * chipBase);
float chip = smoothstep(0.0, 0.10, edge * Wear * 1.25 - chipN * 0.95 + 0.10 * Wear) * (dry ? 0.0 : 1.0);
chip *= closeUp * closeUp;
float bare = smoothstep(0.35, 0.75, chip);
if (chipBase > 0.0) {
    base = lerp(base, float3(0.30, 0.34, 0.20), chip * chipBase);
    rough = lerp(rough, 0.6, chip * chipBase);
}
base = lerp(base, float3(0.74, 0.74, 0.73), bare);
metal = lerp(metal, 1.0, bare);
rough = lerp(rough, 0.30, bare);

// --- Grime: streaks blown aft from joints and fasteners, oil under the cowling, exhaust soot ---
float streak = AVV.fbm(float2(p.x * 1.2, p.y * 26.0)) * AVV.fbm(p * 3.0 + 5.0);
float dirtMask = saturate(Dirt * (streak * 2.6 - 0.35) + Dirt * 0.8 * (1.0 - VC.g)) * (fin <= 2 || fin == 16 ? 1.0 : 0.5);
base = lerp(base, base * float3(0.42, 0.38, 0.33), dirtMask);
rough = lerp(rough, 0.72, 0.7 * dirtMask);
if (fin == 0) {
    float wake = saturate((1.95 - UV1.x) * 0.9) * exp(-max(1.75 - UV1.x, 0.0) * 0.75);
    float low = saturate((-0.34 - UV1.y) * 5.0);
    float so = saturate((Soot + 0.22 * Dirt) * wake * low * (0.55 + 0.9 * AVV.fbm(float2(p.x * 1.6, p.y * 14.0))));
    base = lerp(base, float3(0.020, 0.018, 0.017), so);
    rough = lerp(rough, 0.88, so);
    metal *= 1.0 - so;
}

// --- Heating: temper colours on metal and scorched paint, then incandescence ---
float h = saturate(SkinHeat);
base = lerp(base, base * float3(0.42, 0.30, 0.24), h * saturate(macro * 1.6) * (1.0 - metal));
float glow = saturate(SkinHeat - 0.8) * 1.4;
em += lerp(float3(0.6, 0.05, 0.0), float3(1.0, 0.45, 0.08), glow) * glow * glow * 14.0;

// --- Damage: skidded patches drawn out along the airflow, scored to bare metal, dented ---
float dmg = saturate((AVV.fbm(float2(p.x * 0.9, p.y * 3.2) + 7.0) - (1.02 - Damage)) * 4.0) * (fin >= 6 && fin <= 9 ? 0.0 : 1.0); // not rubber, cloth or the panel
float score = dmg * smoothstep(0.62, 0.74, AVV.fbm(float2(p.x * 3.0, p.y * 210.0) + 11.0) + 0.12 * dmg) * saturate(0.006 / px) * (skin ? 1.0 : 0.0);
float grime = dmg * (0.35 + 0.65 * AVV.fbm(float2(p.x * 7.0, p.y * 40.0) + 3.0));
base = lerp(base, base * float3(0.50, 0.45, 0.40), grime);
rough = lerp(rough, 0.85, grime);
base = lerp(base, float3(0.60, 0.60, 0.59), score);
metal = lerp(metal, 1.0, score);
rough = lerp(rough, 0.42, score);
g += (float2(AVV.noise(p * 9.0), AVV.noise(p * 9.0 + 4.0)) - 0.5) * 0.7 * dmg;

// --- Weather: dust and snow settle on what faces up, frost grows everywhere, rain wets ---
float inside = fin == 7 || fin == 8 || fin == 9 || fin == 17 || fin == 20 ? 0.0 : 1.0;
float up = saturate(UpDot);
float settle = AVV.fbm(p * 7.0 + 2.0);
float dust = saturate(Dust * (0.20 + 0.95 * up) * (0.45 + 1.0 * settle)) * inside;
base = lerp(base, DustColor * (0.85 + 0.3 * settle), 0.85 * dust);
rough = lerp(rough, 0.93, dust);
metal *= 1.0 - dust;
float frostN = AVV.fbm(p * 26.0 + 3.0);
float frost = saturate(Frost * (0.35 + 0.9 * frostN + 0.35 * up) - 0.18) * inside;
base = lerp(base, float3(0.78, 0.84, 0.90), 0.85 * frost);
rough = lerp(rough, 0.48, frost);
metal *= 1.0 - frost;
g += (float2(frostN, AVV.fbm(p * 26.0 + 9.0)) - 0.5) * 0.5 * frost;
float snow = smoothstep(0.35, 0.65, Snow * saturate(up * 1.7 - 0.55) + 0.35 * (settle - 0.5)) * inside * saturate(Snow * 8.0);
base = lerp(base, float3(0.86, 0.89, 0.93), snow);
rough = lerp(rough, 0.82, snow);
metal *= 1.0 - snow;
g *= 1.0 - 0.8 * snow;
float wet = saturate(Wetness) * inside * (1.0 - frost) * (1.0 - snow);
float2 bc = floor(p / 0.011), bf = frac(p / 0.011) - 0.5;
float bh = AVV.hash(bc + 77.0);
float2 bo = bf - 0.3 * (float2(AVV.hash(bc + 5.0), AVV.hash(bc + 6.0)) - 0.5);
float bead = saturate(1.0 - dot(bo, bo) / (0.02 + 0.07 * bh)) * step(0.45, bh) * wet * saturate(0.006 / px);
base *= lerp(1.0, metal > 0.5 ? 0.95 : 0.80, wet);
rough = lerp(rough, 0.07, 0.8 * wet);
g += bo * 3.0 * step(0.02, bead) * bead;
em *= 1.0 - 0.8 * snow;

Metallic = saturate(metal);
Roughness = clamp(rough, 0.04, 1.0);
Specular = spec;
Emissive = em;
AO = saturate(VC.g * (1.0 - 0.5 * gap));
NormalTS = normalize(float3(-g.x, -g.y, 1.0));
return saturate(base);
"""

GLASS_INPUTS = ["UV0", "PixelM", "Fres", "UpDot", "Frost", "Snow", "Dust", "DustColor", "Wetness", "TimeS", "Airspeed"]
GLASS_OUTPUTS = [("Opacity", 1), ("Roughness", 1), ("NormalTS", 3)]

GLASS_CODE = COMMON + r"""
float2 p = UV0;
float px = max(PixelM, 1e-5);
float up = saturate(UpDot);
// Edge-tinted acrylic with fine wiping scratches that only show in glancing light.
float scr = AVV.noise(float2(p.x * 9.0 + p.y * 30.0, p.y * 900.0 - p.x * 500.0));
scr = smoothstep(0.93, 1.0, scr) * saturate(0.0015 / px);
// Frost creeps in from the frame (UV0 runs from the edges) as ferns.
float rim = AVV.fbm(p * 5.0);
float fern = AVV.fbm(p * float2(30.0, 44.0) + 3.0 * rim);
float frost = saturate(Frost * (0.35 + 1.1 * fern) - 0.22);
float dust = saturate(Dust * (0.12 + 0.45 * up) * (0.4 + 1.1 * AVV.fbm(p * 9.0)));
float snow = smoothstep(0.45, 0.7, Snow * saturate(up * 1.8 - 0.8) + 0.3 * (rim - 0.5)) * saturate(Snow * 8.0);
// Rain: beads that sit when parked and run aft with the airflow.
float run = saturate(Airspeed / 25.0);
float2 rp = float2(p.x - TimeS * (0.02 + 0.9 * run), p.y);
float2 cs = lerp(float2(0.014, 0.014), float2(0.10, 0.011), run);
float2 c = floor(rp / cs), f = frac(rp / cs) - 0.5;
float bh = AVV.hash(c + 13.0);
float2 o = f - 0.35 * (float2(AVV.hash(c + 3.0), AVV.hash(c + 4.0)) - 0.5);
float bead = saturate(1.0 - dot(o, o) / (0.03 + 0.08 * bh)) * step(0.35, bh) * saturate(Wetness) * (1.0 - frost);
NormalTS = normalize(float3(-o * 2.2 * step(0.02, bead) * bead + (fern - 0.5) * 0.6 * frost, 1.0));
Opacity = saturate(0.075 + 0.55 * Fres + 0.72 * frost + 0.65 * dust + 0.95 * snow + 0.16 * bead + 0.10 * scr);
Roughness = saturate(0.035 + 0.55 * frost + 0.7 * dust + 0.7 * snow + 0.15 * scr);
// Clean glass scatters nothing: a base colour would be lit like paint, a pale film with blocky shadows in the sun.
float3 cover = float3(0.80, 0.86, 0.92) * saturate(frost + snow);
return lerp(cover, DustColor, saturate(dust * 1.4) * (1.0 - snow));
"""

PROP_INPUTS = ["UV1", "Blur"]
PROP_OUTPUTS = [("Opacity", 1)]

PROP_CODE = r"""
// A turning propeller's time average: opacity is the share of the circle the blades cover at each
// radius (3 c(r) / 2 pi r), warmed to orange at the painted tips, with a faint strobing ghost.
float r = UV1.x;
float chord = lerp(0.07, 0.128, saturate((r - 0.15) / 0.3)) * (1.0 - 0.75 * smoothstep(0.62, 0.90, r));
float cov = saturate(3.0 * chord / (6.2831853 * max(r, 0.1)));
float tip = smoothstep(0.785, 0.795, r);
float edge = 1.0 - smoothstep(0.885, 0.90, r);
Opacity = saturate(Blur) * edge * saturate(cov * 1.25 + 0.10 * tip);
return lerp(float3(0.02, 0.021, 0.023), float3(0.72, 0.20, 0.03), tip);
"""
