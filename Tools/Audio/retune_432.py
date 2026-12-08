#!/usr/bin/env python3
"""Retune a recording from A4 = 440 Hz to A4 = 432 Hz for the AetherVoxel radio.

Only use music you own or that is licensed for it (royalty-free / CC0 / commissioned): the radio
ships no copyrighted tracks.

How: resample by 432/440 = 0.981818 (-31.77 cents). Pitch and tempo drop together, exactly like
playing a tape 1.8 % slower, so timbre stays natural (no time-stretch artefacts). Resampling is a
band-limited windowed-sinc interpolation (Kaiser, 64 taps), good to well below -90 dB aliasing.

    python Tools/Audio/retune_432.py in.wav out.wav            # 440 -> 432
    python Tools/Audio/retune_432.py in.wav out.wav --from 442 # orchestral A442 source
    python Tools/Audio/retune_432.py --check out.wav           # estimate the reference pitch

Input: 16/24/32-bit PCM WAV, any rate and channel count. Output: 16-bit PCM WAV at the input
rate (import into Unreal as a SoundWave for a playlist channel; AV::Audio::PlaylistAt keeps
it on universal time). Needs numpy.
"""
from __future__ import annotations

import argparse
import math
import sys
import wave

import numpy as np


def read_wav(path: str) -> tuple[np.ndarray, int]:
    with wave.open(path, "rb") as w:
        ch, width, rate, n = w.getnchannels(), w.getsampwidth(), w.getframerate(), w.getnframes()
        raw = w.readframes(n)
    if width == 2:
        x = np.frombuffer(raw, dtype="<i2").astype(np.float64) / 32768.0
    elif width == 3:
        b = np.frombuffer(raw, dtype=np.uint8).reshape(-1, 3)
        v = (b[:, 0].astype(np.int32) | (b[:, 1].astype(np.int32) << 8) | (b[:, 2].astype(np.int32) << 16))
        v = np.where(v >= 1 << 23, v - (1 << 24), v)
        x = v.astype(np.float64) / float(1 << 23)
    elif width == 4:
        x = np.frombuffer(raw, dtype="<i4").astype(np.float64) / float(1 << 31)
    else:
        raise SystemExit(f"unsupported sample width {width * 8} bits")
    return x.reshape(-1, ch), rate


def write_wav(path: str, x: np.ndarray, rate: int) -> None:
    y = np.clip(np.round(x * 32767.0), -32768, 32767).astype("<i2")
    with wave.open(path, "wb") as w:
        w.setnchannels(x.shape[1])
        w.setsampwidth(2)
        w.setframerate(rate)
        w.writeframes(y.tobytes())


def resample(x: np.ndarray, ratio: float, taps: int = 64, beta: float = 8.6) -> np.ndarray:
    """Output sample j reads input position j * ratio (ratio < 1: slower and lower)."""
    n_out = int(math.floor((x.shape[0] - 1) / ratio))
    out = np.zeros((n_out, x.shape[1]))
    half = taps // 2
    pad = np.pad(x, ((half, half + 1), (0, 0)))
    k = np.arange(-half + 1, half + 1)
    cutoff = min(1.0, ratio) * 0.97  # only matters when ratio > 1 (raising pitch)
    window = np.kaiser(taps, beta)
    block = 65536
    for start in range(0, n_out, block):
        j = np.arange(start, min(start + block, n_out))
        pos = j * ratio
        base = np.floor(pos).astype(np.int64)
        frac = pos - base
        t = k[None, :] - frac[:, None]
        h = cutoff * np.sinc(cutoff * t) * window[None, :]
        idx = base[:, None] + k[None, :] + half
        for c in range(x.shape[1]):
            out[j, c] = np.sum(pad[idx, c] * h, axis=1)
    return out


def estimate_reference(x: np.ndarray, rate: int) -> float:
    """Most likely A4 reference: fold spectral peaks onto the 12-TET cents grid (400..480 Hz)."""
    mono = x.mean(axis=1)
    seg = mono[: min(len(mono), rate * 60)]
    spec = np.abs(np.fft.rfft(seg * np.hanning(len(seg))))
    freqs = np.fft.rfftfreq(len(seg), 1.0 / rate)
    band = (freqs > 60) & (freqs < 4000)
    f, a = freqs[band], spec[band]
    best, best_score = 440.0, -1.0
    for ref in np.arange(420.0, 460.0, 0.25):
        cents = 1200.0 * np.log2(f / ref)
        dev = cents - 100.0 * np.round(cents / 100.0)
        score = float(np.sum(a * np.cos(2 * math.pi * dev / 100.0)))
        if score > best_score:
            best, best_score = float(ref), score
    return best


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("input")
    ap.add_argument("output", nargs="?")
    ap.add_argument("--from", dest="src", type=float, default=440.0, help="source reference A4 in Hz (default 440)")
    ap.add_argument("--to", dest="dst", type=float, default=432.0, help="target reference A4 in Hz (default 432)")
    ap.add_argument("--check", action="store_true", help="only estimate the input's reference pitch")
    a = ap.parse_args()

    x, rate = read_wav(a.input)
    if a.check:
        print(f"{a.input}: estimated A4 reference {estimate_reference(x, rate):.2f} Hz")
        return 0
    if not a.output:
        ap.error("output path required")
    ratio = a.dst / a.src
    y = resample(x, ratio)
    peak = float(np.max(np.abs(y))) if y.size else 0.0
    if peak > 0.999:
        y *= 0.999 / peak
    write_wav(a.output, y, rate)
    print(f"{a.input} -> {a.output}: x{ratio:.6f} ({1200 * math.log2(ratio):+.2f} cents), "
          f"{x.shape[0] / rate:.2f} s -> {y.shape[0] / rate:.2f} s")
    return 0


if __name__ == "__main__":
    sys.exit(main())
