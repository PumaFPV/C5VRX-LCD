#!/usr/bin/env python3
"""C5VRX-LCD port: synthetic composite generator for the host decoder tests.

Part of a derivative of C5VRX by Twotoz and the C5VRX contributors
(https://github.com/Twotoz/C5VRX). New work for the port. GPL-3.0-only.

Produces luma-only PAL or NTSC composite as the demodulator would deliver
it: 20 MS/s, 6-bit codes (0..63), with the full vertical interval
(equalising pulses, serrated broad pulses, both fields with the half-line
offset), an optional colour burst and impairments: Gaussian noise, FM
clicks, sync jitter, line-rate error, amplitude/offset drift and dropout
bursts.

    python3 cvbs_gen.py out.u8 --std pal --content moving --seconds 1 --noise 2
    python3 cvbs_gen.py out.u8 --dd     # [D,D] byte pairs like the BitScrambler

`reference()` renders what a correct decoder should display for one field,
so tests can measure geometry and noise.
"""
import argparse
import json
import math
import sys

import numpy as np

FS = 20e6

STD = {
    # line period (s), lines/frame, sync, eq, broad-low, active start/len (s)
    "pal": dict(T=64e-6, lines=625, hsync=4.7e-6, eq=2.35e-6, broad=27.3e-6,
                a0=10.5e-6, aw=52.0e-6, burst=(5.6e-6, 2.25e-6), fsc=4.43361875e6,
                field_rate=50.0, active=288),
    "ntsc": dict(T=63.5556e-6, lines=525, hsync=4.7e-6, eq=2.3e-6, broad=27.1e-6,
                 a0=9.4e-6, aw=52.66e-6, burst=(5.3e-6, 2.5e-6), fsc=3.579545e6,
                 field_rate=59.94, active=240),
}


def pal_line(n):
    """(first half, second half, video) of PAL frame line n (1..625).
    Half types: 'b' broad, 'e' equalising, 'h' H-sync (first half only), '-' none."""
    if n in (1, 2):
        return "b", "b", None
    if n == 3:
        return "b", "e", None
    if n in (4, 5, 311, 312, 624, 625, 316, 317):
        return "e", "e", None
    if n == 313:
        return "e", "b", None
    if n in (314, 315):
        return "b", "b", None
    if n == 318:
        return "e", "-", None
    if n == 23:
        return "h", "-", "second"
    if n == 623:
        return "h", "e", "first"
    if 24 <= n <= 310 or 336 <= n <= 622:
        return "h", "-", "full"
    return "h", "-", None


def ntsc_line(n):
    """Same for NTSC frame line n (1..525), SMPTE numbering."""
    if n in (1, 2, 3, 7, 8, 9, 264, 265, 270, 271):
        return "e", "e", None
    if n in (4, 5, 6, 267, 268):
        return "b", "b", None
    if n == 266:
        return "e", "b", None
    if n == 269:
        return "b", "e", None
    if n == 272:
        return "e", "-", None
    if n == 263:
        return "h", "e", "first"
    if 22 <= n <= 262 or 285 <= n <= 525:
        return "h", "-", "full"
    return "h", "-", None


def field_line_y(std, n):
    """Frame line n -> (field parity, normalised picture y in 0..1) or None."""
    s = STD[std]
    al = s["active"]
    if std == "pal":
        if 23 <= n <= 310:
            return 0, (2 * (n - 23) + 0.5) / (2 * al)
        if 336 <= n <= 623:
            return 1, (2 * (n - 336) + 1.5) / (2 * al)
    else:
        if 22 <= n <= 261:
            return 0, (2 * (n - 22) + 0.5) / (2 * al)
        if 285 <= n <= 524:
            return 1, (2 * (n - 285) + 1.5) / (2 * al)
    return None


# ---------------- picture content (normalised luma 0..1) ----------------

BAR_LEVELS = [1.0, 0.886, 0.701, 0.587, 0.413, 0.299, 0.114, 0.0]


def content(name, x, y, t):
    """x: array in 0..1 across the active line, y: scalar 0..1, t: seconds."""
    if name == "bars":
        idx = np.clip((x * 8).astype(int), 0, 7)
        return np.take(BAR_LEVELS, idx)
    if name == "flat":
        return np.full_like(x, 0.5)
    if name == "bright":
        # a sky-like picture: mostly near white, darker ground at the bottom
        # (the median of a line sits far above blanking)
        return np.full_like(x, 0.9 if y < 0.8 else 0.55)
    v = np.full_like(x, 0.45)
    # grid: 12 columns, 9 rows of white lines
    gx = np.abs(((x * 12) + 0.5) % 1.0 - 0.5) < 0.06
    gy = abs(((y * 9) + 0.5) % 1.0 - 0.5) < 0.05
    v = np.where(gx | gy, 0.95, v)
    # circle (4:3 picture: x spans 4/3 of y)
    dx = (x - 0.5) * 4.0 / 3.0
    dy = y - 0.5
    r = np.sqrt(dx * dx + dy * dy)
    v = np.where(np.abs(r - 0.4) < 0.012, 0.0, v)
    # grey steps across the centre band
    band = 0.44 < y < 0.56
    if band:
        inside = (x > 0.25) & (x < 0.75)
        v = np.where(inside, np.floor((x - 0.25) / 0.5 * 6) / 5.0, v)
    if name == "moving":
        bx = 0.1 + 0.8 * ((t * 0.5) % 1.0)
        v = np.where(np.abs(x - bx) < 0.02, 1.0, v)
        cx = 0.5 + 0.3 * math.cos(t * 2.0)
        cy = 0.5 + 0.3 * math.sin(t * 2.0)
        rr = np.sqrt(((x - cx) * 4.0 / 3.0) ** 2 + (y - cy) ** 2)
        v = np.where(rr < 0.06, 0.0, v)
    return v


# ---------------- generator ----------------

def generate(std="pal", content_name="card", seconds=1.0, tip=14.0, blank=25.0, white=None,
             noise=0.0, clicks=0.0, click_amp=20.0, jitter_ns=0.0, ppm=0.0,
             drift_amp=0.0, drift_off=0.0, drift_hz=2.0, dropouts=0.0, dropout_us=200.0,
             burst=True, rise_ns=150.0, start_line=1, start_offset_us=0.0, seed=1, hue_wheel=0.0):
    # hue_wheel > 0: chroma of that amplitude (x the sync depth) across the active line,
    # hue turning once from left to right; burst and chroma on one continuous
    # subcarrier (absolute time), as a camera sends it.
    s = STD[std]
    rng = np.random.default_rng(seed)
    if white is None:
        white = blank + (blank - tip) * 7.0 / 3.0
    T = s["T"] * (1.0 + ppm * 1e-6)
    total = int(seconds * FS)
    out = np.empty(total, dtype=np.float64)
    line_fn = pal_line if std == "pal" else ntsc_line
    nlines = s["lines"]
    tr = rise_ns * 1e-9
    half = T / 2.0
    t_line = -start_offset_us * 1e-6
    n = start_line
    frame_t = 0.0

    def pulse(tau, t0, width):
        a = np.clip((tau - t0) / tr + 0.5, 0.0, 1.0)
        b = np.clip((tau - t0 - width) / tr + 0.5, 0.0, 1.0)
        return a - b

    while True:
        i0 = max(0, int(math.ceil(t_line * FS)))
        i1 = min(total, int(math.ceil((t_line + T) * FS)))
        if i0 >= total:
            break
        if i1 > i0:
            jit = rng.normal(0.0, jitter_ns * 1e-9) if jitter_ns else 0.0
            tau = np.arange(i0, i1) / FS - (t_line + jit)
            first, second, video = line_fn(n)
            low = np.zeros_like(tau)
            for k, typ in ((0, first), (1, second)):
                t0 = k * half
                if typ == "b":
                    low += pulse(tau, t0, s["broad"])
                elif typ == "e":
                    low += pulse(tau, t0, s["eq"])
                elif typ == "h" and k == 0:
                    low += pulse(tau, t0, s["hsync"])
            low = np.minimum(low, 1.0)
            v = np.full_like(tau, blank)
            fy = field_line_y(std, n)
            if video and fy is not None:
                x = (tau - s["a0"]) / s["aw"]
                inside = (x >= 0) & (x < 1)
                if video == "second":
                    inside &= tau >= half
                if video == "first":
                    inside &= tau < half - 1.5e-6
                if inside.any():
                    pic = content(content_name, x[inside], fy[1], frame_t)
                    v[inside] = blank + pic * (white - blank)
            if burst and first == "h":
                b0, bw = s["burst"]
                m = (tau >= b0) & (tau < b0 + bw)
                ph = tau[m] + (t_line if hue_wheel else 0.0)
                v[m] += 0.5 * (blank - tip) * np.sin(2 * np.pi * s["fsc"] * ph)
            if hue_wheel and video and fy is not None:
                x = (tau - s["a0"]) / s["aw"]
                m = (x >= 0) & (x < 1)
                v[m] += hue_wheel * (blank - tip) * np.sin(2 * np.pi * s["fsc"] * (tau[m] + t_line) + np.pi + 2 * np.pi * x[m])
            v = v - low * (blank - tip)
            out[i0:i1] = v
        t_line += T
        n += 1
        if n > nlines:
            n = 1
        if n in (1, nlines // 2 + 1):
            frame_t = t_line

    # ~5 MHz video bandwidth
    out = np.convolve(out, np.array([1, 2, 3, 2, 1]) / 9.0, mode="same")
    tt = np.arange(total) / FS
    if drift_amp or drift_off:
        mid = blank
        out = mid + (out - mid) * (1.0 + drift_amp * np.sin(2 * np.pi * drift_hz * tt)) \
            + drift_off * np.sin(2 * np.pi * drift_hz * 0.7 * tt + 1.0)
    if noise:
        out += rng.normal(0.0, noise, total)
    if clicks:
        k = rng.random(total) < clicks
        idx = np.nonzero(k)[0]
        amp = rng.choice([-1.0, 1.0], size=idx.size) * click_amp * (0.5 + rng.random(idx.size))
        for d in range(3):
            j = np.clip(idx + d, 0, total - 1)
            out[j] += amp * (1.0 - d / 3.0)
    if dropouts:
        nb = rng.poisson(dropouts * seconds)
        for _ in range(nb):
            a = rng.integers(0, total)
            ln = int(dropout_us * 1e-6 * FS * (0.5 + rng.random()))
            out[a:a + ln] = rng.normal(blank + 5, 12.0, out[a:a + ln].size)
    return np.clip(np.rint(out), 0, 63).astype(np.uint8)


def reference(std, content_name, field_index, parity, width=284, height=240, crop_permille=0,
              tip=14.0, blank=25.0, white=None):
    """What a correct decoder shows for one field: gray 0..255 (black = 0,
    white = 255), sampled where the decoder samples, through the same 6-bit
    quantisation as the generated signal (the input itself limits PSNR)."""
    if white is None:
        white = blank + (blank - tip) * 7.0 / 3.0
    s = STD[std]
    al = s["active"]
    aw = 1040 if std == "pal" else 1053
    crop = aw * crop_permille // 1000
    step = (aw - crop) / width
    x = ((crop // 2) + np.arange(width) * step) / aw
    t = field_index / s["field_rate"]
    img = np.zeros((height, width))
    for r in range(height):
        i = (r * 2 * al + al) // (2 * height)
        y = (2 * i + parity + 0.5) / (2 * al)
        img[r] = content(content_name, x, y, t)
    codes = np.rint(blank + img * (white - blank))
    return np.clip((codes - blank) / (white - blank) * 255.0, 0, 255)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("out")
    ap.add_argument("--std", default="pal", choices=sorted(STD))
    ap.add_argument("--content", default="card", choices=["bars", "card", "moving", "flat", "bright"])
    ap.add_argument("--seconds", type=float, default=1.0)
    ap.add_argument("--tip", type=float, default=14.0)
    ap.add_argument("--blank", type=float, default=25.0)
    ap.add_argument("--white", type=float, default=None)
    ap.add_argument("--noise", type=float, default=0.0, help="Gaussian sigma, codes")
    ap.add_argument("--clicks", type=float, default=0.0, help="click probability per sample")
    ap.add_argument("--jitter-ns", type=float, default=0.0)
    ap.add_argument("--ppm", type=float, default=0.0)
    ap.add_argument("--drift-amp", type=float, default=0.0)
    ap.add_argument("--drift-off", type=float, default=0.0)
    ap.add_argument("--dropouts", type=float, default=0.0, help="bursts per second")
    ap.add_argument("--dropout-us", type=float, default=200.0)
    ap.add_argument("--no-burst", action="store_true")
    ap.add_argument("--start-line", type=int, default=1)
    ap.add_argument("--start-offset-us", type=float, default=0.0)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--dd", action="store_true", help="write [D,D] pairs (stride 2)")
    a = ap.parse_args()
    x = generate(a.std, a.content, a.seconds, a.tip, a.blank, a.white, a.noise, a.clicks,
                 jitter_ns=a.jitter_ns, ppm=a.ppm, drift_amp=a.drift_amp, drift_off=a.drift_off,
                 dropouts=a.dropouts, dropout_us=a.dropout_us, burst=not a.no_burst,
                 start_line=a.start_line, start_offset_us=a.start_offset_us, seed=a.seed)
    if a.dd:
        x = np.repeat(x, 2)
    x.tofile(a.out)
    json.dump(vars(a), sys.stderr)
    sys.stderr.write("\n")


if __name__ == "__main__":
    main()
