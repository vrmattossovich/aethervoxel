#!/usr/bin/env python3
# Copyright AetherVoxel. All rights reserved.
"""
gen_torn_water.py - T_AVTornWater.png, clumps of falling and splashing water for M_AVFallDrops (needs numpy, scipy).

Water torn by air is neither fog nor stretched noise: it is threads that thin out, break and end in drops. So each clump is
made the same way: thousands of parcels start in a lump, swirling air (noise without divergence) carries them for a
moment, and every one is drawn as a drop of its own size. Where many lie over each other the clump is closed and white.

4 x 2 cells of 512: above, water that falls (drawn out downwards); below, water that splashes up; the last of each row is
loose drops. R, G = normal (x right,
y up, 0.5 = 0), B = how much light gets there, A = cover; the material cuts it off higher and higher as a clump wears out.
"""
import sys
from pathlib import Path

import numpy as np
from scipy.ndimage import gaussian_filter, map_coordinates

S = 512


def smooth_noise(rng, cells):
    """Periodic noise on the cell's own grid, mean 0, about 1 high."""
    f = gaussian_filter(rng.standard_normal((S, S)), S / cells / 2.0, mode="wrap")
    return f / f.std()


def swirl(rng, x, y, strength, steps=5, tall=1.0):
    """Carries points through swirls of five sizes. Finer ones only curl the threads up like worms."""
    for cells, share in ((3, 0.55), (6, 0.55), (12, 0.48), (24, 0.34), (48, 0.13)):
        psi = smooth_noise(rng, cells) / cells
        gy, gx = np.gradient(psi, 1.0 / S)
        for _ in range(steps):
            at = np.stack([y * S, x * S])
            u = map_coordinates(gy, at, order=1, mode="wrap")
            v = -map_coordinates(gx, at, order=1, mode="wrap")
            x = x + u * strength * share / steps
            y = y + v * strength * share * tall / steps
    return x, y


def splat(x, y, r, w):
    """Adds drops: small ones as a pixel's share, large ones as balls. Returns how much water lies over each pixel, and balls."""
    mass = np.zeros((S, S))
    px, py = x * S - 0.5, y * S - 0.5
    ix, iy = np.floor(px).astype(int), np.floor(py).astype(int)
    fx, fy = px - ix, py - iy
    for dx, dy, share in ((0, 0, (1 - fx) * (1 - fy)), (1, 0, fx * (1 - fy)), (0, 1, (1 - fx) * fy), (1, 1, fx * fy)):
        ok = (ix + dx >= 0) & (ix + dx < S) & (iy + dy >= 0) & (iy + dy < S)
        np.add.at(mass, ((iy + dy)[ok], (ix + dx)[ok]), (share * w)[ok])
    ball = np.zeros((S, S))
    for cx, cy, q in zip(px[r > 1.1], py[r > 1.1], r[r > 1.1]):
        k = int(q + 2)
        x0, y0 = int(cx) - k, int(cy) - k
        if x0 < 0 or y0 < 0 or x0 + 2 * k >= S or y0 + 2 * k >= S:
            continue
        gx, gy = np.meshgrid(np.arange(x0, x0 + 2 * k), np.arange(y0, y0 + 2 * k))
        h = np.clip(1.0 - ((gx - cx) ** 2 + (gy - cy) ** 2) / q ** 2, 0.0, 1.0)
        ball[y0:y0 + 2 * k, x0:x0 + 2 * k] = np.maximum(ball[y0:y0 + 2 * k, x0:x0 + 2 * k], np.sqrt(h) * q)
    return mass, ball


def clump(seed, splash):
    rng = np.random.default_rng(seed)
    n = 260000
    if splash:
        # Jets thrown up from below in a few directions, each thin at its end.
        jets = 13
        side = rng.normal(0.0, 0.34, jets)
        high = rng.uniform(0.35, 1.0, jets) * (1.0 - 0.6 * np.abs(side))
        j = rng.integers(0, jets, n)
        t = rng.random(n) ** 1.5
        wide = 0.012 + 0.075 * t
        x = 0.5 + side[j] * t * 0.95 + rng.normal(0, 1, n) * wide
        y = 0.90 - high[j] * 0.80 * t + rng.normal(0, 1, n) * wide * 0.8 + 0.10 * (side[j] * t * 2) ** 2
        x, y = swirl(rng, x, y, 0.065)
        y = y + rng.uniform(-0.5, 0.5, n) * 0.014
        w = np.where(t < 0.5, 1.0, 1.0 - 0.7 * (t - 0.5) / 0.5)
    else:
        # A few lumps under each other, joined by threads.
        lumps = 14
        cy = rng.uniform(0.20, 0.80, lumps)
        cx = 0.5 + rng.normal(0.0, 0.10, lumps) * np.sqrt(np.clip(1.0 - (2.0 * cy - 1.0) ** 2, 0.1, 1.0))
        size = rng.uniform(0.35, 1.0, lumps)
        j = rng.choice(lumps, n, p=size ** 2 / (size ** 2).sum())
        x = cx[j] + rng.normal(0, 0.050, n) * size[j]
        y = cy[j] + rng.normal(0, 0.10, n) * size[j]
        x, y = swirl(rng, x, y, 0.075, tall=1.7)
        # At 20 m/s the eye sees every drop as a stroke, 15 to 30 cm long: frozen, falling water looked like gravel (Kanpeki, 2026-12-29).
        y = y + rng.uniform(-0.5, 0.5, n) * 0.13
        w = np.ones(n)
    # Loose drops fly off around it.
    m = 1500
    k = rng.integers(0, n, m)
    lx = 0.5 + (x[k] - 0.5) * rng.uniform(1.0, 1.7, m) + rng.normal(0, 0.02, m)
    ly = 0.5 + (y[k] - 0.5) * rng.uniform(1.0, 1.25, m) + rng.normal(0, 0.02, m)
    lr = np.clip(rng.lognormal(0.25, 0.42, m), 0.6, 4.2)
    r = np.where(rng.random(n) < 0.012, rng.lognormal(0.35, 0.4, n), 0.5)
    mass, ball = splat(np.concatenate([x, lx]), np.concatenate([y, ly]), np.concatenate([r, lr]), np.concatenate([w, np.full(m, 0.6)]))
    mass = gaussian_filter(mass, 0.6 if splash else (7.0, 0.7))
    ball = ball if splash else gaussian_filter(ball, (9.0, 0.6)) * 1.6
    cover = 1.0 - np.exp(-0.85 * mass)
    cover = np.maximum(cover, np.clip(ball / 1.6, 0, 1) * 0.95)
    # Nothing touches the border of the cell.
    gx, gy = np.meshgrid(np.linspace(-1, 1, S), np.linspace(-1, 1, S))
    far = np.maximum(np.sqrt(gx ** 2 + (0.72 * gy) ** 2), np.abs(gy)) if not splash else np.maximum(np.abs(gx), np.abs(gy))
    rim = np.clip((1.0 - far) / 0.42 + 0.16 * smooth_noise(rng, 14) - 0.12, 0, 1) * np.clip((1.0 - np.maximum(np.abs(gx), np.abs(gy))) / 0.04, 0, 1)
    cover = np.clip(cover * 1.02 - (1.0 - rim), 0, 1)
    # The lump's own shape: thick where much water lies, fine grain on top.
    high = 9.0 * np.log1p(0.5 * gaussian_filter(mass, 5.0)) + 3.2 * np.log1p(gaussian_filter(mass, 1.6)) + 1.0 * np.log1p(mass) + 0.8 * ball
    dy, dx = np.gradient(high)
    nx, ny, nz = -dx * 0.30, dy * 0.30, np.ones_like(dx)
    ln = np.sqrt(nx * nx + ny * ny + nz * nz)
    # Light: hollows between threads are darker, and so are thin places where the dark behind shows through.
    hollow = gaussian_filter(high, 7.0) - high
    light = np.clip(0.74 - 0.20 * hollow + 0.10 * np.clip(cover - 0.5, -0.5, 0.5), 0.15, 1.0)
    return np.stack([0.5 + 0.5 * nx / ln, 0.5 + 0.5 * ny / ln, light, cover], -1)


def drops(seed, stroke):
    """Water torn to the end: only drops, each a stroke as long as it moves while one looks, over a breath of the finest."""
    rng = np.random.default_rng(seed)
    n = 3400
    groups = 26
    gx, gy = rng.normal(0.5, 0.13, groups), rng.normal(0.5, 0.16, groups)
    j = rng.integers(0, groups, n)
    x, y = gx[j] + rng.normal(0, 0.045, n), gy[j] + rng.normal(0, 0.075, n)
    x, y = swirl(rng, x, y, 0.05)
    size = np.clip(rng.lognormal(-0.65, 0.55, n), 0.25, 2.6)              # px
    cover = np.zeros((S, S))
    light = np.full((S, S), 0.72)
    nx = np.zeros((S, S))
    for cx, cy, q in zip(x * S, y * S, size):
        long = stroke * (5.0 + 7.0 * q) * rng.uniform(0.6, 1.4)
        kx, ky = int(q + 3), int(long + q + 3)
        x0, y0 = int(cx) - kx, int(cy) - ky
        if x0 < 8 or y0 < 8 or x0 + 2 * kx >= S - 8 or y0 + 2 * ky >= S - 8:
            continue
        u, v = np.meshgrid(np.arange(x0, x0 + 2 * kx) - cx, np.arange(y0, y0 + 2 * ky) - cy)
        away = np.hypot(u, np.maximum(np.abs(v) - long * 0.5, 0.0))
        a = np.clip(q + 0.6 - away, 0, 1) * min(1.0, 0.35 + 0.5 * q) * np.clip(1.0 - 0.55 * np.abs(v) / (long * 0.5 + q), 0.3, 1.0)
        w = (slice(y0, y0 + 2 * ky), slice(x0, x0 + 2 * kx))
        over = a > cover[w]
        cover[w] = np.where(over, a, cover[w])
        light[w] = np.where(over, rng.uniform(0.62, 1.0), light[w])
        nx[w] = np.where(over, np.clip(u / (q + 0.6), -1, 1) * 0.6, nx[w])
    m = 60000
    k = rng.integers(0, groups, m)
    mist, _ = splat(gx[k] + rng.normal(0, 0.07, m), gy[k] + rng.normal(0, 0.11, m), np.full(m, 0.5), np.ones(m))
    mist = gaussian_filter(mist, (3.0 * stroke + 0.6, 0.7))
    cover = np.maximum(cover, 0.34 * (1.0 - np.exp(-0.9 * mist)))
    u, v = np.meshgrid(np.linspace(-1, 1, S), np.linspace(-1, 1, S))
    cover *= np.clip((1.0 - np.hypot(u, v * 0.9)) / 0.25, 0, 1)
    return np.stack([0.5 + 0.5 * nx, np.full((S, S), 0.5), light, cover], -1)


def main():
    from PIL import Image
    rows = [np.concatenate([clump(11 + i, False) for i in range(3)] + [drops(71, 2.2)], 1), np.concatenate([clump(41 + i, True) for i in range(3)] + [drops(72, 0.25)], 1)]
    a = np.concatenate(rows, 0)
    # Colour where there is no water would bleed into the smaller mips.
    a[..., :3] = np.where(a[..., 3:] > 0.004, a[..., :3], [0.5, 0.5, 0.6])
    # Finer steps than the eye sees only make the file larger.
    b = np.round(a * 255.0)
    b[..., :3] = np.round(b[..., :3] / 4.0) * 4.0
    out = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).with_name("T_AVTornWater.png")
    Image.fromarray(np.clip(b, 0, 255).astype(np.uint8), "RGBA").save(out, optimize=True)
    print(out, out.stat().st_size)


if __name__ == "__main__":
    main()
