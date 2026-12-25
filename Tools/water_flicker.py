# Copyright AetherVoxel. All rights reserved.
"""
water_flicker.py - what flickers in AV.Player.AirTest's bursts, and contact sheets of its pictures.

    python Tools/water_flicker.py <.../Screenshots/<platform>/AVAirTest> [--out DIR]

Every pixel of a frame is a ray to a known point of the water's sphere, so the frames before and after it can be lined
up exactly (the camera's place is in the burst's csv). What is left after that is the waves' own motion, noise and
flicker. For each frame it takes the water's brightness against the average of its two neighbours (in 8-bit steps):
waves move smoothly and nearly cancel, a frame that differs from both sides does not.

    mean   the average of that over water: grain and shimmer
    p99    its 99th percentile: sparkling points
    worst  the frame that stands out most and by how much: "x3" is three times the burst's median, a flash
    level  the largest step in average brightness between two frames: the whole sea getting lighter or darker

Only water is looked at: the picture with the water painted flat (<scene>_mask.png) is lined up the same way.
Needs numpy and Pillow.
"""

import argparse
import csv
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

BURSTS = ("hold", "slow", "fast")


def poses(path):
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    v = lambda r, n: np.array([float(r[n + a]) for a in ("_x", "_y", "_z")])
    return [(v(r, "eye"), v(r, "fwd"), v(r, "up"), float(r["level"]), float(r["fov"])) for r in rows]


def hits(pose, w, h):
    """Where each pixel's ray meets the water (relative to the eye), and which rays do."""
    eye, fwd, up, level, fov = pose
    right = np.cross(up, fwd)  # Unreal: X ahead, Y right, Z up, left-handed
    t = np.tan(np.radians(fov) / 2)
    x = ((np.arange(w) + 0.5) / w * 2 - 1) * t
    y = (1 - (np.arange(h) + 0.5) / h * 2) * t * h / w
    d = fwd + x[None, :, None] * right + y[:, None, None] * up
    d /= np.linalg.norm(d, axis=-1, keepdims=True)
    b = d @ eye
    disc = b * b - (eye @ eye - level * level)
    s = np.where(disc > 0, -b - np.sqrt(np.maximum(disc, 0)), -1.0)
    return d * s[..., None], s > 0


def seen_at(points, eye_from, pose, w, h):
    """Pixel coordinates of those points in another frame."""
    eye, fwd, up, _, fov = pose
    p = points + (eye_from - eye)
    z = p @ fwd
    t = np.tan(np.radians(fov) / 2)
    with np.errstate(divide="ignore", invalid="ignore"):
        x = (p @ np.cross(up, fwd) / z / t + 1) / 2 * w - 0.5
        y = (1 - p @ up / z / t / (h / w)) / 2 * h - 0.5
    return x, y, (z > 0) & (x >= 0) & (y >= 0) & (x <= w - 1) & (y <= h - 1)


def sample(img, x, y):
    x, y = np.nan_to_num(x), np.nan_to_num(y)
    h, w = img.shape
    x0 = np.clip(np.floor(x).astype(int), 0, w - 2)
    y0 = np.clip(np.floor(y).astype(int), 0, h - 2)
    fx, fy = np.clip(x - x0, 0, 1), np.clip(y - y0, 0, 1)
    return ((img[y0, x0] * (1 - fx) + img[y0, x0 + 1] * fx) * (1 - fy) + (img[y0 + 1, x0] * (1 - fx) + img[y0 + 1, x0 + 1] * fx) * fy)


def luma(path):
    return np.asarray(Image.open(path).convert("L"), dtype=np.float32)


def measure(folder, scene, burst):
    files = sorted(folder.glob("%s_%s_*.png" % (scene, burst)))
    cams = poses(folder / ("%s_%s.csv" % (scene, burst)))
    if len(files) < 3 or len(files) != len(cams):
        return None
    paint = np.asarray(Image.open(folder / (scene + "_mask_00.png")).convert("RGB"), dtype=np.float32)
    painted = ((np.minimum(paint[..., 0], paint[..., 2]) - paint[..., 1]) > 40).astype(np.float32)
    mask_cam = poses(folder / (scene + "_mask.csv"))[0]
    pics = [luma(f) for f in files]
    h, w = pics[0].shape
    out = []
    worst_map = None
    for i in range(1, len(pics) - 1):
        points, wet = hits(cams[i], w, h)
        x, y, ok = seen_at(points, cams[i][0], mask_cam, w, h)
        wet &= ok & (sample(painted, x, y) > 0.99)
        around = np.zeros_like(pics[i])
        for j in (i - 1, i + 1):
            x, y, ok = seen_at(points, cams[i][0], cams[j], w, h)
            wet &= ok
            around += 0.5 * sample(pics[j], x, y)
        if wet.sum() < 0.01 * w * h:
            continue
        diff = np.where(wet, np.abs(pics[i] - around), 0)
        v = diff[wet]
        out.append((i, v.mean(), np.percentile(v, 99), pics[i][wet].mean(), diff))
    if not out:
        return None
    means = np.array([o[1] for o in out])
    k = int(means.argmax())
    worst_map = out[k][4]
    levels = np.array([o[3] for o in out])
    return {
        "mean": means.mean(), "p99": np.mean([o[2] for o in out]), "worst": out[k][0], "ratio": means[k] / max(np.median(means), 1e-3),
        "level": np.abs(np.diff(levels)).max() if len(levels) > 1 else 0.0, "map": worst_map, "file": files[out[k][0]],
    }


def sheet(cells, path, columns=3, width=960):
    if not cells:
        return
    pics = []
    for title, img in cells:
        img = img.convert("RGB")
        img = img.resize((width, round(img.height * width / img.width)), Image.LANCZOS)
        ImageDraw.Draw(img).text((8, 8), title, fill=(255, 255, 0))
        pics.append(img)
    h = max(p.height for p in pics)
    out = Image.new("RGB", (width * min(columns, len(pics)), h * ((len(pics) + columns - 1) // columns)))
    for i, p in enumerate(pics):
        out.paste(p, (width * (i % columns), h * (i // columns)))
    out.save(path, quality=92)


def main():
    a = argparse.ArgumentParser()
    a.add_argument("folder", type=Path)
    a.add_argument("--out", type=Path)
    a = a.parse_args()
    out = a.out or a.folder
    out.mkdir(parents=True, exist_ok=True)
    scenes = [f.name[: -len("_still_00.png")] for f in sorted(a.folder.glob("*_still_00.png"), key=lambda f: f.stat().st_mtime)]
    if not scenes:
        print("no <scene>_still_00.png in", a.folder)
        return 1
    lines = ["%-14s %-5s %6s %6s %16s %6s" % ("scene", "burst", "mean", "p99", "worst", "level")]
    stills, maps = [], []
    for s in scenes:
        stills.append((s, Image.open(a.folder / (s + "_still_00.png"))))
        for b in BURSTS:
            if not (a.folder / ("%s_%s.csv" % (s, b))).exists():
                continue
            m = measure(a.folder, s, b)
            if not m:
                lines.append("%-14s %-5s not enough water or frames" % (s, b))
                continue
            lines.append("%-14s %-5s %6.2f %6.1f   frame %02d x%4.1f %6.2f" % (s, b, m["mean"], m["p99"], m["worst"], m["ratio"], m["level"]))
            maps.append(("%s %s frame %02d x%.1f" % (s, b, m["worst"], m["ratio"]), Image.fromarray(np.clip(m["map"] * 8, 0, 255).astype(np.uint8))))
    (out / "flicker.txt").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))
    sheet(stills, out / "sheet_stills.jpg", columns=2)
    sheet(maps, out / "sheet_flicker_x8.jpg", columns=3, width=640)
    return 0


if __name__ == "__main__":
    sys.exit(main())
