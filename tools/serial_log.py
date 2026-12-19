#!/usr/bin/env python3
"""C5VRX-LCD port: log the console, optionally send commands.

Part of a derivative of C5VRX by Twotoz and the C5VRX contributors. GPL-3.0-only.

    python3 tools/serial_log.py --wait --seconds 30 | tee log.txt   # then plug the board in
    python3 tools/serial_log.py --reset --seconds 20 --send h

--wait   waits for the port to appear (plug in after starting) and opens it
         without touching DTR/RTS, so the board boots normally from power-up.
--reset  resets the chip through RTS (esptool style) before logging.
Each --send is written after 2 s, then every --every seconds (default 3) (a line starting with P gets a newline).
"""
import argparse
import glob
import os
import sys
import time

import serial

from lcd_serial import hard_reset, open_port


def wait_port(port):
    pat = port or "/dev/serial/by-id/usb-Espressif*"
    sys.stdout.write(f">>> waiting for {pat}\n")
    sys.stdout.flush()
    while True:
        found = [p for p in glob.glob(pat) if os.path.exists(p)]
        if found:
            s = serial.Serial()
            s.port, s.baudrate, s.timeout, s.write_timeout = found[0], 115200, 0.2, 2.0
            for _ in range(50):
                try:
                    s.open()
                    sys.stdout.write(f">>> opened {found[0]}\n")
                    return s
                except serial.SerialException:
                    time.sleep(0.02)
        time.sleep(0.02)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port")
    ap.add_argument("--seconds", type=float, default=15)
    ap.add_argument("--send", action="append", default=[])
    ap.add_argument("--every", type=float, default=3.0, help="seconds between --send commands")
    ap.add_argument("--reset", action="store_true", help="reset the board first to log the boot")
    ap.add_argument("--wait", action="store_true", help="wait for the port to appear (plug in after starting)")
    a = ap.parse_args()
    ser = wait_port(a.port) if a.wait else open_port(a.port)
    if a.reset:
        hard_reset(ser)
        sys.stdout.write(">>> reset\n")
    t0 = time.time()
    pending = list(a.send)
    next_send = t0 + 2
    got = 0
    try:
        while time.time() - t0 < a.seconds:
            try:
                data = ser.read(4096)
            except serial.SerialException as e:
                sys.stdout.write(f"\n>>> port lost after {time.time() - t0:.1f} s: {e}\n")
                break
            if data:
                got += len(data)
                sys.stdout.write(data.decode(errors="replace"))
                sys.stdout.flush()
            if pending and time.time() >= next_send:
                cmd = pending.pop(0)
                try:
                    ser.write((cmd + "\n").encode() if cmd.startswith("P") else cmd.encode())
                    sys.stdout.write(f"\n>>> sent {cmd!r}\n")
                except serial.SerialTimeoutException:
                    ser.reset_output_buffer()   # drop it, or closing the port hangs
                    sys.stdout.write(f"\n>>> board not reading, could not send {cmd!r}\n")
                next_send = time.time() + a.every
    finally:
        sys.stdout.write(f"\n>>> {got} bytes received in {time.time() - t0:.1f} s\n")
        sys.stdout.flush()
        try:
            ser.reset_output_buffer()
            ser.close()
        except Exception:
            pass


if __name__ == "__main__":
    main()
