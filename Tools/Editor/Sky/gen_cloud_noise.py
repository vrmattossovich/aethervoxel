# Copyright AetherVoxel. All rights reserved.
"""
gen_cloud_noise.py - bakes the tileable 3D cloud noises into padded 2D tile atlases (PNG).

Run offline (python3 + numpy + Pillow); the PNGs are committed next to this file, and
av_setup_sky.py imports them as ordinary 2D textures. The cloud material samples them as
"pseudo-volume" textures: slice z lives in tile (z % Cols, z / Cols), every tile carries a
1-texel wrap border so bilinear filtering is exactly periodic, and the material lerps two slices.

  T_AVCloudShape   128^3, one channel: Perlin-Worley (fBm Perlin remapped by inverted Worley),
                   16 x 8 tiles of 130 px  -> 2080 x 1040 grey PNG
  T_AVCloudDetail  64^3, RGB: inverted Worley at 3 frequencies (erodes edges into billows),
                   8 x 8 tiles of 66 px    -> 528 x 528 RGB PNG

Every noise is periodic over the cube, so the material can tile them in metres
(shape 51.2, 12.8 and 3.94 km, detail 1.6 and 0.32 km; all divide the 51.2 km wind-offset wrap).
Deterministic: fixed seeds, so re-running reproduces the same files.
"""
import os
import sys

import numpy as np
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))


def worley(n, cells, rng):
    """Tileable F1 Worley distance on an n^3 grid with cells^3 feature points, normalised to ~[0,1]."""
    pts = rng.random((cells, cells, cells, 3))
    c = (np.arange(n) + 0.5) * cells / n
    gx, gy, gz = np.meshgrid(c, c, c, indexing="ij")
    ix, iy, iz = np.floor(gx).astype(int), np.floor(gy).astype(int), np.floor(gz).astype(int)
    best = np.full(gx.shape, 9.0)
    for dx in (-1, 0, 1):
        for dy in (-1, 0, 1):
            for dz in (-1, 0, 1):
                cx, cy, cz = ix + dx, iy + dy, iz + dz
                p = pts[cx % cells, cy % cells, cz % cells]
                d2 = (cx + p[..., 0] - gx) ** 2 + (cy + p[..., 1] - gy) ** 2 + (cz + p[..., 2] - gz) ** 2
                np.minimum(best, d2, out=best)
    d = np.sqrt(best)
    return np.clip(d / 0.9, 0.0, 1.0)


def perlin(n, period, rng):
    """Tileable gradient noise, period lattice cells over the cube, range ~[-1, 1]."""
    g = rng.normal(size=(period, period, period, 3))
    g /= np.linalg.norm(g, axis=-1, keepdims=True)
    c = (np.arange(n) + 0.5) * period / n
    gx, gy, gz = np.meshgrid(c, c, c, indexing="ij")
    ix, iy, iz = np.floor(gx).astype(int), np.floor(gy).astype(int), np.floor(gz).astype(int)
    fx, fy, fz = gx - ix, gy - iy, gz - iz
    fade = lambda t: t * t * t * (t * (t * 6 - 15) + 10)
    ux, uy, uz = fade(fx), fade(fy), fade(fz)
    out = 0.0
    for dx in (0, 1):
        for dy in (0, 1):
            for dz in (0, 1):
                gg = g[(ix + dx) % period, (iy + dy) % period, (iz + dz) % period]
                dot = gg[..., 0] * (fx - dx) + gg[..., 1] * (fy - dy) + gg[..., 2] * (fz - dz)
                w = (ux if dx else 1 - ux) * (uy if dy else 1 - uy) * (uz if dz else 1 - uz)
                out = out + w * dot
    return out * 1.7


def remap(v, a, b, c, d):
    return c + (v - a) / (b - a) * (d - c)


def atlas(vol, cols):
    """Pack an (n, n, n[, ch]) volume (x, y, z) into padded tiles; slice z at (z % cols, z // cols)."""
    n = vol.shape[0]
    rows = n // cols
    s = n + 2
    ch = vol.shape[3] if vol.ndim == 4 else 1
    out = np.zeros((rows * s, cols * s, ch), dtype=np.uint8)
    q = np.clip(vol * 255.0 + 0.5, 0, 255).astype(np.uint8)
    if ch == 1:
        q = q[..., None]
    for z in range(n):
        tile = q[:, :, z]                      # (x, y, ch)
        tile = np.transpose(tile, (1, 0, 2))   # image rows = y, columns = x
        tile = np.pad(tile, ((1, 1), (1, 1), (0, 0)), mode="wrap")
        r, c = z // cols, z % cols
        out[r * s:(r + 1) * s, c * s:(c + 1) * s] = tile
    return out[..., 0] if ch == 1 else out


def main():
    rng = np.random.default_rng(0xC10D)
    n = 128
    print("shape noise 128^3 ...")
    p = (perlin(n, 4, rng) * 0.6 + perlin(n, 8, rng) * 0.3 + perlin(n, 16, rng) * 0.1) * 0.5 + 0.5
    w = 1.0 - (worley(n, 4, rng) * 0.625 + worley(n, 8, rng) * 0.25 + worley(n, 16, rng) * 0.125)
    pw = np.clip(remap(np.clip(p, 0, 1), w - 1.0, 1.0, 0.0, 1.0), 0.0, 1.0)  # Perlin-Worley
    shape = pw * 0.75 + w * 0.25
    lo, hi = np.percentile(shape, 0.5), np.percentile(shape, 99.5)
    shape = np.clip((shape - lo) / (hi - lo), 0.0, 1.0)  # use the full 8-bit range
    Image.fromarray(atlas(shape, 16), "L").save(os.path.join(HERE, "T_AVCloudShape.png"), optimize=True)

    print("detail noise 64^3 ...")
    m = 64
    det = np.stack([1.0 - worley(m, 4, rng), 1.0 - worley(m, 8, rng), 1.0 - worley(m, 16, rng)], axis=-1)
    for k in range(3):
        lo, hi = np.percentile(det[..., k], 0.5), np.percentile(det[..., k], 99.5)
        det[..., k] = np.clip((det[..., k] - lo) / (hi - lo), 0.0, 1.0)
    Image.fromarray(atlas(det, 8), "RGB").save(os.path.join(HERE, "T_AVCloudDetail.png"), optimize=True)
    print("written to", HERE)


if __name__ == "__main__":
    sys.exit(main())
