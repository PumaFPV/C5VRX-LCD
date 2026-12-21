#!/usr/bin/env python3
"""C5VRX-LCD port: grab the colour picture the LCD shows, as a PNG.

Part of a derivative of C5VRX by Twotoz and the C5VRX contributors. GPL-3.0-only.

    python3 tools/grab_colour.py out.png [--port /dev/ttyACM0] [--scale 2]

Sends `Ph`; the firmware copies the next field exactly as it goes to the LCD
(RGB565, big-endian, after the YUV conversion) and dumps it as hex rows.
"""
import argparse

import numpy as np
from PIL import Image

from lcd_serial import command, open_port


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--port")
    ap.add_argument("--scale", type=int, default=1)
    a = ap.parse_args()
    ser = open_port(a.port)
    img = None
    bad = 0
    for line in command(ser, "h", "CGRAB_END", timeout=60):
        if line.startswith("CGRAB_REFUSED"):
            raise SystemExit(line)
        if line.startswith("CGRAB_BEGIN"):
            kv = dict(x.split("=") for x in line.split()[1:])
            img = np.zeros((int(kv["h"]), int(kv["w"]), 3), dtype=np.uint8)
            got = np.zeros(int(kv["h"]), dtype=bool)
        elif line.startswith("CGRAB_ROW") and img is not None:
            try:
                _, y, w, data = line.split()
                y = int(y)
                raw = bytes.fromhex(data)
                if len(raw) != 2 * img.shape[1] or not 0 <= y < img.shape[0]:
                    raise ValueError
            except ValueError:
                bad += 1     # a row mixed with another line on the link
                continue
            got[y] = True
            px = np.frombuffer(raw, dtype=">u2").astype(np.uint32)
            r = (px >> 11) & 31; g = (px >> 5) & 63; b = px & 31
            row = np.stack([(r << 3) | (r >> 2), (g << 2) | (g >> 4), (b << 3) | (b >> 2)], axis=1)
            img[y, :len(row)] = row.astype(np.uint8)
    if img is None:
        raise SystemExit("no CGRAB_BEGIN")
    missing = np.flatnonzero(~got)
    for y in missing:                    # fill from the row above (or below)
        img[y] = img[y - 1] if y > 0 else img[min(y + 1, img.shape[0] - 1)]
    if bad or len(missing):
        print(f"{bad} garbled rows, {len(missing)} rows filled from a neighbour")
    im = Image.fromarray(img, "RGB")
    if a.scale > 1:
        im = im.resize((im.width * a.scale, im.height * a.scale), Image.NEAREST)
    im.save(a.out)
    print(f"{a.out}: {img.shape[1]}x{img.shape[0]}")


if __name__ == "__main__":
    main()
