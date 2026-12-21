#!/usr/bin/env python3
"""C5VRX-LCD port: host regression tests for the composite decoder.

Part of a derivative of C5VRX by Twotoz and the C5VRX contributors. GPL-3.0-only.

Generates synthetic composite (cvbs_gen.py), runs host/build/cvbs_tool on it,
and checks lock time, field structure, geometry (best x/y shift against the
reference rendering) and picture quality (PSNR) per case. Writes a PNG per
case (decoded | reference) to --out for a visual check.

    cmake -S host -B host/build && cmake --build host/build
    python3 host/run_tests.py [--out DIR] [-k NAME]
"""
import argparse
import json
import os
import subprocess
import sys
import tempfile

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import cvbs_gen  # noqa: E402

TOOL = os.path.join(HERE, "build", "cvbs_tool")
EXTRA = []   # extra cvbs_tool arguments for every case (--extra "...")

# name, generator kwargs, tool args, limits
CASES = [
    ("pal_card_clean", dict(std="pal", content_name="card"), [],
     dict(psnr=25, lock_ms=5, max_missed_pct=0.5)),
    ("pal_bars_dd", dict(std="pal", content_name="bars"), ["--dd"],
     dict(psnr=30, lock_ms=5, max_missed_pct=0.5)),
    ("ntsc_card_clean", dict(std="ntsc", content_name="card"), [],
     dict(psnr=25, lock_ms=5, max_missed_pct=0.5, std=2)),
    ("pal_moving_noise2", dict(std="pal", content_name="moving", noise=2.0), [],
     dict(psnr=19, lock_ms=5, max_missed_pct=1)),
    ("pal_card_noise4", dict(std="pal", content_name="card", noise=4.0), [],
     dict(psnr=17, lock_ms=10, max_missed_pct=5)),
    ("pal_card_noise6_box", dict(std="pal", content_name="card", noise=6.0), ["--filter", "box"],
     dict(psnr=15, lock_ms=60, max_missed_pct=15)),
    # luma filter A/B at one noise level (board default BOX, 4-sample mean)
    ("ntsc_card_noise4", dict(std="ntsc", content_name="card", noise=4.0), ["--filter", "linear"],
     dict(psnr=16, lock_ms=10, max_missed_pct=5, std=2)),
    ("ntsc_card_noise4_box", dict(std="ntsc", content_name="card", noise=4.0), ["--filter", "box"],
     dict(psnr=16, lock_ms=10, max_missed_pct=5, std=2)),
    ("pal_card_clicks", dict(std="pal", content_name="card", noise=1.5, clicks=2e-3), [],
     dict(psnr=20, lock_ms=10, max_missed_pct=3)),
    ("pal_card_jitter_ppm", dict(std="pal", content_name="card", noise=1.0, jitter_ns=20, ppm=300), [],
     dict(psnr=24, lock_ms=5, max_missed_pct=1)),
    ("pal_card_drift", dict(std="pal", content_name="card", noise=1.0, drift_amp=0.15, drift_off=2.0), [],
     dict(psnr=20, lock_ms=5, max_missed_pct=1)),
    ("pal_card_dropouts", dict(std="pal", content_name="card", noise=1.0, dropouts=6, dropout_us=800), [],
     dict(psnr=20, lock_ms=10, max_missed_pct=8)),
    ("pal_card_lapped", dict(std="pal", content_name="card", noise=1.0), ["--lag-every", "40", "--lag", "30000"],
     dict(psnr=20, lock_ms=10, max_missed_pct=1, lost=True)),
    ("pal_low_depth", dict(std="pal", content_name="card", tip=20, blank=25, noise=0.7), [],
     dict(psnr=20, lock_ms=10, max_missed_pct=2)),
]


def psnr_shift(dec, ref, max_shift=6, margin=4):
    """Best PSNR over integer shifts; returns (psnr, dx, dy)."""
    best = (-1.0, 0, 0)
    h, w = dec.shape
    m = margin + max_shift
    r = ref[m:h - m, m:w - m]
    for dy in range(-max_shift, max_shift + 1):
        for dx in range(-max_shift, max_shift + 1):
            d = dec[m + dy:h - m + dy, m + dx:w - m + dx]
            mse = np.mean((d.astype(float) - r) ** 2)
            p = 99.0 if mse == 0 else 10 * np.log10(255.0 ** 2 / mse)
            if p > best[0]:
                best = (p, dx, dy)
    return best


def read_pgm(path):
    with open(path, "rb") as f:
        data = f.read()
    parts = data.split(b"\n", 3)
    w, h = map(int, parts[1].split())
    return np.frombuffer(parts[3], dtype=np.uint8).reshape(h, w)


def run_case(name, gen, args, lim, out_dir, seconds=0.5):
    tmp = tempfile.mkdtemp(prefix="cvbs_")
    dd = "--dd" in args
    targs = [a for a in args if a != "--dd"]
    x = cvbs_gen.generate(seconds=seconds, start_line=137, start_offset_us=17.3, seed=7, **gen)
    if dd:
        x = np.repeat(x, 2)
        targs += ["--stride", "2"]
    raw = os.path.join(tmp, "in.u8")
    x.tofile(raw)
    stats = os.path.join(tmp, "f.jsonl")
    nf = int(seconds * cvbs_gen.STD[gen["std"]]["field_rate"])
    check = nf - 3
    cmd = [TOOL, raw, "--stats", stats, "--pgm", os.path.join(tmp, "f"), "--fields", f"{check - 1}:{check}"] + targs + EXTRA
    summary = json.loads(subprocess.run(cmd, check=True, capture_output=True, text=True).stdout)
    fields = [json.loads(l) for l in open(stats)]
    res = dict(name=name, ok=True, why=[])

    def fail(msg):
        res["ok"] = False
        res["why"].append(msg)

    lock_ms = summary["lock_at"] / 20e3 if summary["lock_at"] else 1e9
    res["lock_ms"] = round(lock_ms, 2)
    if lock_ms > lim["lock_ms"]:
        fail(f"lock {lock_ms:.1f} ms > {lim['lock_ms']}")
    want_std = lim.get("std", 1)
    if summary["std"] != want_std:
        fail(f"standard {summary['std']} != {want_std}")
    steady = [f for f in fields if f["field"] >= 3]
    lines = summary["found"] + summary["missed"]
    missed_pct = 100.0 * summary["missed"] / max(1, lines)
    res["missed_pct"] = round(missed_pct, 2)
    if missed_pct > lim["max_missed_pct"]:
        fail(f"missed {missed_pct:.1f}% > {lim['max_missed_pct']}")
    if not lim.get("lost") and summary["lost"]:
        fail(f"lost {summary['lost']} lines without lapping")
    if lim.get("lost") and not summary["lost"]:
        fail("lapping test lost no lines")
    if summary["relocks"] and not lim.get("lost"):
        fail(f"{summary['relocks']} relocks")
    exp = cvbs_gen.STD[gen["std"]]["lines"]
    bad = [f for f in steady if f["lines"] not in (exp // 2, exp // 2 + 1) or not f["vlocked"]]
    if len(bad) > (len(steady) // 4 if gen.get("dropouts") or lim.get("lost") else 0):
        fail(f"{len(bad)} fields with wrong length / no V lock")
    pgm = os.path.join(tmp, f"f_{check:05d}.pgm")
    if not os.path.exists(pgm):   # --field-mask: the other parity was drawn
        check -= 1
        pgm = os.path.join(tmp, f"f_{check:05d}.pgm")
    if not os.path.exists(pgm):
        fail("no image")
        return res
    dec = read_pgm(pgm)
    par = [f for f in fields if f["field"] == check][0]["parity"]
    ref = cvbs_gen.reference(gen["std"], gen["content_name"], check, par,
                             tip=gen.get("tip", 14.0), blank=gen.get("blank", 25.0))
    p, dx, dy = psnr_shift(dec, ref)
    res.update(psnr=round(p, 1), dx=dx, dy=dy, reads_per_sample=summary["reads_per_sample"])
    if p < lim["psnr"]:
        fail(f"PSNR {p:.1f} < {lim['psnr']}")
    if gen["content_name"] == "bars":
        dy = 0                                   # vertical bars carry no vertical position
        res["dy"] = 0
    if abs(dx) > 1 or abs(dy) > 1:
        fail(f"geometry shift dx={dx} dy={dy}")
    if out_dir:
        from PIL import Image
        os.makedirs(out_dir, exist_ok=True)
        Image.fromarray(np.hstack([dec, ref.astype(np.uint8)])).save(os.path.join(out_dir, name + ".png"))
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=None, help="write decoded|reference PNGs here")
    ap.add_argument("-k", default=None, help="only cases containing this text")
    ap.add_argument("--extra", default="", help="extra cvbs_tool arguments for every case")
    a = ap.parse_args()
    EXTRA.extend(a.extra.split())
    if not os.path.exists(TOOL):
        sys.exit(f"build the tool first: {TOOL}")
    failed = 0
    for name, gen, args, lim in CASES:
        if a.k and a.k not in name:
            continue
        r = run_case(name, gen, args, lim, a.out)
        failed += not r["ok"]
        why = "" if r["ok"] else "  <- " + "; ".join(r["why"])
        print(f"{'PASS' if r['ok'] else 'FAIL'} {name:24s} lock={r.get('lock_ms')}ms missed={r.get('missed_pct')}% "
              f"psnr={r.get('psnr')} shift=({r.get('dx')},{r.get('dy')}) reads/sample={r.get('reads_per_sample')}{why}")
    print("all passed" if not failed else f"{failed} failed")
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
