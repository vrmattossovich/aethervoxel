"""Turns the Aster topology package into the inputs of av_map_bake (see README.md).

    python prepare_aster.py <unpacked package> <work folder>

Writes heights.i16 (sea level = 0) and side.bin (lake levels, lake runs, moisture). Needs numpy and Pillow.

Lakes: every inland water of MIN_TEXELS texels or more. Smaller ones, one to two texels across, stay dry
hollows; where such a hollow lies below the sea, it is filled to its spill height so that the game's sea
cannot stand in it. These are the only heights that differ from the package.

Moisture: read from the colours of the package's picture, whose greens and tans show where its author
sees forest, grass and desert. Snow and water say nothing about moisture and are filled from around.
"""
import os
import struct
import sys

import numpy as np
from PIL import Image

Image.MAX_IMAGE_PIXELS = None
MIN_TEXELS = 3
MOISTURE_SIZE = (1024, 512)


def label_lakes(mask):
    """Row runs of the mask and a component number for each (8-connected, longitude wraps)."""
    height, width = mask.shape
    runs, parent = [], []

    def root(a):
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a

    above = []
    for y in range(height):
        edge = np.flatnonzero(np.diff(np.concatenate(([0], mask[y].view(np.int8), [0]))))
        row = []
        for first, end in zip(edge[0::2].tolist(), edge[1::2].tolist()):
            me = len(runs)
            runs.append((y, first, end - first))
            parent.append(me)
            for (f, e, other) in above:
                touches = f <= end and e >= first or f + width <= end or e - width >= first
                if touches:
                    a, b = root(me), root(other)
                    parent[max(a, b)] = min(a, b)
            row.append((first, end, me))
        if row and row[0][0] == 0 and row[-1][1] == width:
            a, b = root(row[0][2]), root(row[-1][2])
            parent[max(a, b)] = min(a, b)
        above = row
    return runs, [root(i) for i in range(len(runs))]


def blur(a, passes):
    for _ in range(passes):
        a = (np.roll(a, 1, 1) + 2 * a + np.roll(a, -1, 1)) / 4
        p = np.pad(a, ((1, 1), (0, 0)), mode="edge")
        a = (p[:-2] + 2 * p[1:-1] + p[2:]) / 4
    return a


def moisture(picture, water):
    size = (2 * MOISTURE_SIZE[0], 2 * MOISTURE_SIZE[1])
    rgb = np.asarray(picture.resize(size, Image.BOX)).astype(np.float64)
    wet = np.asarray(water.resize(size, Image.BOX)).astype(np.float64)
    red, green = rgb[..., 0], rgb[..., 1]
    saturation = (rgb.max(2) - rgb.min(2)) / np.maximum(rgb.max(2), 1)
    known = ((wet[..., 0] < 5) & (wet[..., 1] < 5) & (saturation >= 0.16)).astype(np.float64)
    greenness = (green - red) / np.maximum(green + red, 1)
    value = np.interp(greenness, [-0.15, -0.05, 0.03, 0.09, 0.14, 0.19, 0.24, 0.30], [0.05, 0.13, 0.32, 0.42, 0.55, 0.66, 0.80, 0.88])
    # The same green needs less rain where it is cool: the middle latitudes are moister than their colour says.
    latitude = np.abs(90 - (np.arange(size[1]) + 0.5) * 180 / size[1])[:, None]
    cool = np.interp(latitude, [34, 44, 60, 70], [0, 1, 1, 0])
    value += 0.17 * cool * np.interp(greenness, [0.0, 0.06], [0, 1])
    # Fill what is unknown from ever wider averages of what is known; far from any land: 0.55.
    total, weight = value * known, known.copy()
    out = np.full(value.shape, 0.55)
    levels = [(total, weight)]
    while levels[-1][0].shape[0] > 8:
        t, w = levels[-1]
        levels.append(tuple(a.reshape(a.shape[0] // 2, 2, a.shape[1] // 2, 2).mean((1, 3)) for a in (t, w)))
    guess = np.full(levels[-1][0].shape, 0.55)
    for t, w in reversed(levels):
        if guess.shape != t.shape:
            guess = blur(np.kron(guess, np.ones((2, 2))), 2)
        guess = (t + 0.02 * guess) / (w + 0.02)
    out = blur(guess, 4)
    out = out.reshape(MOISTURE_SIZE[1], 2, MOISTURE_SIZE[0], 2).mean((1, 3))
    return np.clip(out * 255 + 0.5, 0, 255).astype(np.uint8)


def main(package, work):
    os.makedirs(work, exist_ok=True)
    load = lambda name: Image.open(os.path.join(package, name))
    bed = np.array(load("01_Global_Height/Aster_Height_8K.png")).astype(np.int32) - 32768
    stage = np.array(load("04_Water/Aster_Stage.png")).astype(np.int32) - 32768
    water = load("04_Water/Aster_WaterMasks.png")
    inland = np.asarray(water)[..., 1] > 127

    runs, roots = label_lakes(inland)
    texels = {}
    for (y, first, count), r in zip(runs, roots):
        texels[r] = texels.get(r, 0) + count
    number, levels, kept, filled = {}, [], [], 0
    for (y, first, count), r in zip(runs, roots):
        part = slice(first, first + count)
        if texels[r] < MIN_TEXELS:
            below = bed[y, part] < 0
            bed[y, part][below] = stage[y, part][below]
            filled += int(below.sum())
            continue
        if r not in number:
            number[r] = len(levels)
            levels.append(int(stage[y, first]))
        assert (stage[y, part] == levels[number[r]]).all(), "a lake with two levels"
        kept.append((y, first, count, number[r]))
    print(f"{len(levels)} lakes in {len(kept)} runs, {filled} texels of small sunken hollows filled")

    wet = moisture(load("05_Visual_Reference/Aster-World.jpg").convert("RGB"), water)
    bed.astype("<i2").tofile(os.path.join(work, "heights.i16"))
    with open(os.path.join(work, "side.bin"), "wb") as f:
        f.write(struct.pack("<6I", bed.shape[1], bed.shape[0], len(levels), len(kept), wet.shape[1], wet.shape[0]))
        f.write(np.array(levels, "<i2").tobytes())
        f.write(np.array(kept, "<u2").tobytes())
        f.write(wet.tobytes())


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
