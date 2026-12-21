#!/usr/bin/env python3
"""C5VRX-LCD port: NTSC colour feasibility on a demod capture (host only).

Input: a capture from tools/capture_raw.py (one demod code per sample, 20 MS/s;
the .json beside it lists the gaps). Finds line syncs, locks a phase to the
colour burst (averaged over lines), demodulates I/Q in the active line, and
writes a colour PNG plus a gray PNG of the same lines, and prints the burst
SNR. Nothing here runs on the board.

    python3 research/colour/ntsc_colour.py capture.u8 out_prefix [--sat 1.0]
"""
import argparse, json, os
import numpy as np
from PIL import Image

FS = 20e6
FSC = 315e6 / 88          # 3.579545 MHz
LINE = 1271               # samples per NTSC line at 20 MS/s (63.556 us)


def find_syncs(a):
    """Line starts: falling edge into the sync tip (first sample under the
    mid level between tip and blank)."""
    tip = np.percentile(a, 1.0)
    blank = np.median(a)
    thr = (tip + blank) / 2
    low = a < thr
    starts = []
    i = 0
    n = len(a)
    while i < n - LINE:
        if low[i] and low[i:i + 60].mean() > 0.8:   # >= ~3 us low: a sync tip
            starts.append(i)
            i += LINE - 40
        else:
            i += 1
    return np.array(starts), tip, blank


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("capture")
    ap.add_argument("out")
    ap.add_argument("--sat", type=float, default=1.0, help="saturation gain")
    ap.add_argument("--burst-avg", type=int, default=16, help="lines the burst phase is averaged over")
    a = ap.parse_args()

    raw = np.fromfile(a.capture, np.uint8).astype(np.float32)
    gaps = []
    if os.path.exists(a.capture + ".json"):
        gaps = json.load(open(a.capture + ".json")).get("gaps", [])
    starts, tip, blank = find_syncs(raw)
    # whole, regular lines only (no gap inside, spacing ~ one line)
    good = []
    for s, e in zip(starts[:-1], starts[1:]):
        if abs(e - s - LINE) > 6:
            continue
        if any(s <= g < e + 10 for g in gaps):
            continue
        good.append(s)
    good = np.array(good)
    print(f"samples={len(raw)} syncs={len(starts)} whole_lines={len(good)} tip={tip:.1f} blank={blank:.1f}")

    n = np.arange(LINE)
    ref = np.exp(-2j * np.pi * FSC / FS * n)       # mixer, same absolute phase per sample index
    # burst: 5.3 us after the sync edge for ~2.5 us (skip the edges)
    b0, b1 = int(5.6e-6 * FS), int(7.6e-6 * FS)
    bursts, noise = [], []
    lines = []
    for s in good:
        seg = raw[s:s + LINE] - blank
        # the subcarrier phase at sample index s+k is 2pi fsc/fs (s+k): use absolute index
        mix = seg * np.exp(-2j * np.pi * FSC / FS * (s + n))
        bursts.append(mix[b0:b1].mean())
        noise.append((seg[b0:b1] * np.exp(-2j * np.pi * 2.0e6 / FS * n[b0:b1])).mean())   # off-frequency
        lines.append(mix)
    bursts = np.array(bursts)
    amp = np.abs(bursts)
    print(f"burst |amp| median={np.median(amp)*2:.2f} codes (peak), off-frequency reference {np.median(np.abs(noise))*2:.2f}; "
          f"sync depth {blank - tip:.1f} codes (burst should be ~{(blank - tip) / 2:.1f} peak if passed whole)")

    # burst phase reference, averaged over neighbouring lines (a PLL would do this on the board)
    k = a.burst_avg
    ker = np.ones(k) / k
    bref = np.convolve(bursts, ker, mode="same")
    # active video: 10.9 us .. 63 us after sync -> 754 samples (~52.6 us)
    v0, v1 = int(10.9e-6 * FS), int(62.5e-6 * FS)
    W = 284
    rows_rgb, rows_y = [], []
    lp = np.ones(12) / 12              # chroma low-pass ~1.3 MHz (I/Q average over ~2 cycles)
    for i, s in enumerate(good):
        seg = raw[s:s + LINE] - blank
        # luma: remove the subcarrier with a one-cycle boxcar (5.59 samples ~ 6)
        y = np.convolve(seg, np.ones(6) / 6, mode="same")
        c = np.convolve(lines[i], lp, mode="same")
        # rotate so the burst sits at 180 degrees (NTSC: burst at -U axis)
        rot = -np.conj(bref[i]) / (np.abs(bref[i]) + 1e-6)
        c = c * rot * 2
        u, v = c.real, c.imag
        Y = y[v0:v1]; U = u[v0:v1]; V = v[v0:v1]
        scale = 255.0 / max(1.0, (blank - tip) * 100 / 40)     # 100 IRE white = 2.5x sync depth
        Yn, Un, Vn = Y * scale, U * scale * a.sat, V * scale * a.sat
        R = Yn + 1.140 * Vn
        G = Yn - 0.395 * Un - 0.581 * Vn
        B = Yn + 2.032 * Un
        rgb = np.stack([R, G, B], 1)
        xs = np.linspace(0, len(Y) - 1, W).astype(int)
        rows_rgb.append(np.clip(rgb[xs], 0, 255))
        rows_y.append(np.clip(Yn[xs], 0, 255))
    if not rows_rgb:
        print("no whole lines")
        return
    img = np.array(rows_rgb, np.uint8)
    Image.fromarray(img, "RGB").resize((W * 2, len(rows_rgb) * 2), Image.NEAREST).save(a.out + "_colour.png")
    Image.fromarray(np.array(rows_y, np.uint8), "L").resize((W * 2, len(rows_y) * 2), Image.NEAREST).save(a.out + "_gray.png")
    # chroma energy in the active area versus a flat reference
    print(f"wrote {a.out}_colour.png and {a.out}_gray.png ({len(rows_rgb)} lines)")


if __name__ == "__main__":
    main()
