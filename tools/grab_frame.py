#!/usr/bin/env python3
"""C5VRX-LCD port: grab the picture the LCD shows, as a PNG.

Part of a derivative of C5VRX by Twotoz and the C5VRX contributors. GPL-3.0-only.

    python3 tools/grab_frame.py out.png [--port /dev/ttyACM0] [--scale 2]

Sends `Pg`; the firmware returns the decoded grayscale rows of the next drawn
field (with PSRAM in one field, without it in 40-row bands over several fields).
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
    for line in command(ser, "g", "GRAB_END", timeout=60):
        if line.startswith("GRAB_REFUSED"):
            raise SystemExit(line)
        if line.startswith("GRAB_BEGIN"):
            kv = dict(x.split("=") for x in line.split()[1:])
            img = np.zeros((int(kv["h"]), int(kv["w"])), dtype=np.uint8)
        elif line.startswith("GRAB_ROW") and img is not None:
            _, y, w, data = line.split()
            row = np.frombuffer(bytes.fromhex(data), dtype=np.uint8)
            img[int(y), :len(row)] = row
    im = Image.fromarray(img)
    if a.scale > 1:
        im = im.resize((im.width * a.scale, im.height * a.scale), Image.NEAREST)
    im.save(a.out)
    print(f"{a.out}: {img.shape[1]}x{img.shape[0]}, mean {img.mean():.1f}")


if __name__ == "__main__":
    main()
