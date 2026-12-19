"""C5VRX-LCD port: shared serial helper for grab_frame.py / capture_raw.py.

Part of a derivative of C5VRX by Twotoz and the C5VRX contributors. GPL-3.0-only.
Opens the USB Serial/JTAG console without touching DTR/RTS, sends one
'P' command line and yields the reply lines.
"""
import glob
import sys
import time

import serial  # pyserial (in the ESP-IDF Python environment)


def find_port(port=None):
    if port:
        return port
    ports = sorted(glob.glob("/dev/ttyACM*")) + sorted(glob.glob("/dev/tty.usbmodem*"))
    if len(ports) != 1:
        sys.exit(f"pass --port (found {ports or 'no port'})")
    return ports[0]


def open_port(port):
    """Open without touching DTR/RTS.

    Setting both low around the open (the old code) made the USB Serial/JTAG
    reset logic see a DTR/RTS sequence that left the chip stopped (frozen
    screen, no output, console not read) on the SensairShuttle; a plain open,
    as serial_log.py --wait does, leaves the running firmware alone.
    """
    s = serial.Serial()
    s.port = find_port(port)
    s.baudrate = 115200
    s.timeout = 0.5
    s.write_timeout = 2.0   # a board that is not reading must not hang the tool
    s.open()
    return s


def hard_reset(ser):
    """Reset the chip like esptool's hard reset (USB Serial/JTAG keeps the port)."""
    ser.dtr = False
    ser.rts = True
    time.sleep(0.1)
    ser.rts = False


def command(ser, line, until, timeout=30.0, start=None):
    """Send 'P' + line, yield decoded lines until one starts with `until`."""
    ser.reset_input_buffer()
    try:
        ser.write(b"P" + line.encode() + b"\n")
    except serial.SerialTimeoutException:
        raise SystemExit("board is not reading the console (write timed out): run serial_log.py --reset")
    ser.flush()
    end = time.time() + timeout
    buf = b""
    tag = until.split("_")[0] + "_"          # RAW_ / GRAB_
    data_lines = 0
    last = []
    while time.time() < end:
        chunk = ser.read(4096)
        if not chunk:
            continue
        buf += chunk
        while b"\n" in buf:
            raw, buf = buf.split(b"\n", 1)
            text = raw.decode(errors="replace").strip()
            if text.startswith(tag + "DATA") or text.startswith(tag + "ROW"):
                data_lines += 1
                if data_lines % 64 == 0:
                    print(f"  {data_lines} data lines", file=sys.stderr)
            else:
                last = (last + [text[:160]])[-8:]
                if text.startswith(tag):
                    print("  " + text[:160], file=sys.stderr)
            yield text
            if text.startswith(until):
                return
    print(f"timeout: {data_lines} data lines; last other lines:", file=sys.stderr)
    for t in last:
        print("  | " + t, file=sys.stderr)
    raise SystemExit(f"no {until} within {timeout} s")
