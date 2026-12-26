#!/usr/bin/env python3
"""Offline preview of the water's froth (M_AVWater, FoamCrisp) seen from a wader's eye.

Mirrors the froth block of av_water_hlsl.water_shade_hlsl(): the same sine hash (cell indices
mod 289), Voronoi scales (0.22 m holes, 0.045 m bubbles), thresholds and distance fade. It draws
a foam field (a wake trail or a splash's blob) on flat water, 1 m below the eye, and shades it in
relative radiance: sunlit froth = AV.Water.FoamAlbedo (0.6), sunlit dry sand = 0.40, the water over a
sandy bed ~0.30 teal. So froth can be judged for bubble size, holes, edges and brightness
before a Kanpeki run. Usage: water_froth_preview.py out.png
"""
import sys

import numpy as np
from PIL import Image


ALBEDO = 0.6  # AV.Water.FoamAlbedo


def hash2(px, py):
    px = np.fmod(px, 289.0)
    py = np.fmod(py, 289.0)
    a = np.sin(px * 127.1 + py * 311.7) * 43758.5453
    b = np.sin(px * 269.5 + py * 183.3) * 43758.5453
    return a - np.floor(a), b - np.floor(b)


def vor(u, v):
    iu, iv = np.floor(u), np.floor(v)
    fu, fv = u - iu, v - iv
    f1 = np.full(u.shape, 9.0)
    f2 = np.full(u.shape, 9.0)
    for oy in (-1, 0, 1):
        for ox in (-1, 0, 1):
            hx, hy = hash2(iu + ox, iv + oy)
            d = np.hypot(ox + hx - fu, oy + hy - fv)
            f2 = np.where(d < f1, f1, np.minimum(f2, d))
            f1 = np.minimum(f1, d)
    return f1, f2


def froth(u, v, foam, dist, print_a):
    print_a = np.maximum(print_a, 1e-5)  # the pixel's length on the water, m
    # Bent cells: straight Voronoi sides read as paper scraps from a swimmer's eye.
    u0, v0 = u, v
    u, v = (u + 0.022 * np.sin(v * 31.0 + 2.0 * np.sin(u * 17.0)) + 0.009 * np.sin(v * 83.0 + u * 41.0),
            v + 0.022 * np.sin(u * 29.0 + 2.0 * np.sin(v * 19.0)) + 0.009 * np.sin(u * 79.0 - v * 47.0))
    # Bubbles of ~1 cm: they gnaw the patches' edges and leave dark water in their middles.
    micro = np.clip((4.0 - dist) / 2.5, 0, 1) * np.clip(1.6 - 2.4 * print_a / 0.011, 0, 1)
    mid = np.clip(1.6 - 2.4 * print_a / 0.045, 0, 1)
    c1, c2 = vor(u0 / 0.011 + 7.9, v0 / 0.011 + 5.1)
    gnaw = micro * (c1 - 0.45)
    a1, a2 = vor(u / 0.22, v / 0.22)
    b1, b2 = vor(u / 0.045 + 3.7, v / 0.045 + 1.3)
    e = a2 - a1
    lacy = e + 0.35 * mid * (b1 - 0.4) + 0.3 * gnaw
    full = -0.18 + 0.85 * np.minimum(foam, 0.75) - lacy
    t = np.clip(full / np.maximum(0.10, 1.5 * print_a / 0.11) + 0.5, 0, 1)
    sheet = np.maximum(t * t * (3 - 2 * t), 0.22 * np.clip(1 + full / 0.35, 0, 1))
    dot = 0.08 + 0.35 * foam
    single = np.clip(3.14 * dot * dot, 0, 1) * (1 - mid) + mid * np.clip((dot + 0.04 - b1 - 0.35 * gnaw) / 0.08, 0, 1)
    fleck = single * np.clip((0.15 + 0.6 * foam - e) / 0.2, 0, 1)
    fr = np.maximum(sheet, fleck) * np.clip((foam - 0.04) * 6.25, 0, 1) * (0.85 + 0.15 * (0.75 * (1 - mid) + mid * np.clip((b2 - b1) * 3, 0, 1)))
    fr = fr * (1 - micro * 0.7 * np.clip((c2 - c1) * 1.8 - 0.15, 0, 1))
    far = np.clip((dist - 8) / 20, 0, 1)
    return fr * (1 - far) + far * np.clip(foam * 0.5, 0, 1)


def render(pitch_deg, field, w=1600, h=900, eye=1.0, fov_deg=90.0):
    j, i = np.mgrid[0:h, 0:w]
    x = (i + 0.5) / w * 2 - 1
    y = 1 - (j + 0.5) / h * 2
    t = np.tan(np.radians(fov_deg) / 2)
    dx, dy = x * t, y * t * h / w
    p = np.radians(pitch_deg)
    rx, ry, rz = dx, np.cos(p) - dy * np.sin(p), np.sin(p) + dy * np.cos(p)
    hit = rz < -1e-3
    tt = np.where(hit, eye / np.where(hit, -rz, 1), 0)
    u, v = rx * tt, ry * tt
    dist = tt * np.sqrt(rx ** 2 + ry ** 2 + rz ** 2)
    foam = np.where(hit, field(u, v), 0)
    print_b = dist * 2 * t / w
    fr = froth(u, v, foam, dist, print_b * dist / eye)[..., None]
    water = np.array([0.10, 0.30, 0.30])
    img = water * (1 - fr) + ALBEDO * fr
    img = np.where(hit[..., None], img, np.array([0.5, 0.65, 0.9]))
    img[h - 60:h - 10, 10:110] = 0.40  # sunlit dry sand, for brightness
    img[h - 60:h - 10, 120:220] = 0.75  # a white diffuse card in the same sun
    img = img / (img + 0.35) * 1.35  # simple tone curve
    return (np.clip(img, 0, 1) ** (1 / 2.2) * 255).astype(np.uint8)


def trail(peak, width=0.2, length=8.0, speed=2.8):
    def field(u, v):
        age = np.clip(v / speed, 0, None)
        a = peak * np.exp(-0.25 * age) * (v > 0.3) * (v < length)
        return a * np.exp(-((u - 0.15 * np.sin(v * 1.3)) / width) ** 2)
    return field


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else "froth_preview.png"
    views = [
        render(-35, trail(0.25)),  # wading walk (Kanpeki-scale peak), looking back down the trail
        render(-35, trail(0.9)),   # wading sprint
        render(-45, trail(0.5), eye=0.35),  # a swimmer's eye, just above the water
        render(-45, lambda u, v: 1.0 * np.exp(-((u - 0.2) ** 2 + (v - 1.2) ** 2) / 1.5)),  # merged thick foam near the eye
    ]
    Image.fromarray(np.concatenate(views, 0)).save(out)
    print("wrote", out)


if __name__ == "__main__":
    main()
