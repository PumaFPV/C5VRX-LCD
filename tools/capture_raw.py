#!/usr/bin/env python3
"""C5VRX-LCD port: capture raw demodulated samples (6-bit, 20 MS/s) to a .u8 file.

Part of a derivative of C5VRX by Twotoz and the C5VRX contributors. GPL-3.0-only.

    python3 tools/capture_raw.py out.u8 --kib 512 [--port /dev/ttyACM0]
    host/build/cvbs_tool out.u8 --pgm out --stats out.jsonl

One byte per sample. Where the firmware's copy fell behind the ring, the file
continues after a gap; the offsets are printed and written to out.u8.json.
"""
import sys
import argparse
import json

from lcd_serial import command, open_port


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--kib", type=int, default=256)
    ap.add_argument("--port")
    a = ap.parse_args()
    ser = open_port(a.port)
    data = bytearray()
    meta = {"gaps": []}
    for line in command(ser, f"r {a.kib}", "RAW_END", timeout=120 + a.kib / 4):
        if line.startswith("RAW_REFUSED"):
            raise SystemExit(line)
        if line.startswith("RAW_BEGIN"):
            meta.update({("n_gaps" if k == "gaps" else k): v for k, v in (x.split("=") for x in line.split()[1:])})
        elif line.startswith("RAW_GAP"):
            meta["gaps"].append(int(line.split("=")[1]))
        elif line.startswith("RAW_DATA"):
            parts = line.split()
            try:
                _, off, n, hexdata = parts[:4]
                chunk = bytes.fromhex(hexdata)
                int(off)
            except ValueError:
                # a status line written into the middle of a data line (capture
                # colour2): keep going, that chunk stays zero
                print(f"  skipped a garbled data line ({len(line)} chars)", file=sys.stderr)
                continue
            off = int(off)
            if len(data) < off:
                data.extend(b"\0" * (off - len(data)))
            data[off:off + len(chunk)] = chunk
    with open(a.out, "wb") as f:
        f.write(data)
    with open(a.out + ".json", "w") as f:
        json.dump(meta, f)
    print(f"{a.out}: {len(data)} samples ({len(data) / 20e3:.1f} ms), gaps at {meta['gaps']}")


if __name__ == "__main__":
    main()
