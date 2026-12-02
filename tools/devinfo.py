#!/usr/bin/env python3
"""Print what the device says right after a reset (hello) and its `info`. Only needs pyserial. No default port.

    devinfo.py --port /dev/ttyUSB0            # resets the board through RTS (EN), captures boot output, then asks info

Meant for the manual cable-pull test (README): after re-plugging the USB cable it shows which image booted
(`partition`, `fw`, `ota_pending`, `reset`). Exit code 0 when a hello arrived within 3 s and `info` was answered.
"""
import argparse
import json
import sys
import time

import serial


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", required=True)
    ap.add_argument("--no-reset", action="store_true", help="do not pulse EN; just listen for 3 s and ask info")
    a = ap.parse_args()
    ser = serial.Serial()
    ser.port, ser.baudrate, ser.timeout = a.port, 115200, 0.02
    ser.dtr = False
    ser.rts = False
    ser.open()
    buf = b""
    t0 = time.monotonic()
    if not a.no_reset:
        ser.reset_input_buffer()
        ser.rts = True
        time.sleep(0.1)
        ser.rts = False
    hello = None
    while time.monotonic() - t0 < 3.0 and hello is None:
        buf += ser.read(4096)
        while b"\n" in buf:
            raw, buf = buf.split(b"\n", 1)
            text = raw.decode("utf-8", "replace").strip("\r")
            try:
                obj = json.loads(text)
            except ValueError:
                print("[%.3f] boot: %s" % (time.monotonic() - t0, text))
                continue
            if isinstance(obj, dict) and obj.get("evt") == "hello":
                hello = obj
                print("[%.3f] HELLO %s" % (time.monotonic() - t0, json.dumps(obj)))
    ser.write(b'{"cmd":"info"}\n')
    ser.flush()
    t1 = time.monotonic()
    info = None
    while time.monotonic() - t1 < 1.0 and info is None:
        buf += ser.read(4096)
        while b"\n" in buf:
            raw, buf = buf.split(b"\n", 1)
            try:
                obj = json.loads(raw.decode("utf-8", "replace"))
            except ValueError:
                continue
            if isinstance(obj, dict) and obj.get("evt") == "info":
                info = obj
                print("[%.3f] INFO  %s" % (time.monotonic() - t0, json.dumps(obj)))
    if hello:
        print("RUNNING fw=%s partition=%s ota_pending=%s reset=%s" % (hello.get("fw"), hello.get("partition"), hello.get("ota_pending"), hello.get("reset")))
    return 0 if hello and info else 1


if __name__ == "__main__":
    sys.exit(main())
