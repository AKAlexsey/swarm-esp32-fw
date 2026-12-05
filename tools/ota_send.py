#!/usr/bin/env python3
"""Minimal, self-contained UART OTA sender for swarm-esp32-fw (contract v1, section 5). Only needs pyserial.

    ota_send.py --port /dev/ttyUSB0 --image .pio/build/esp32dev/firmware.bin --baud 460800
    ota_send.py ... --fault corrupt        # wrong sha256 in ota_begin  -> device must answer ota_error sha256
    ota_send.py ... --fault bad-crc        # one frame with a broken CRC -> NAK crc, resend, still succeeds
    ota_send.py ... --fault dup            # re-send an already ACKed frame -> ACK again, image still correct
    ota_send.py ... --fault skip           # send seq+1 first -> NAK seq expect=seq, still succeeds
    ota_send.py ... --fault abort          # ota_abort half way -> ota_aborted, old firmware keeps running
    ota_send.py ... --fault silence        # ota_begin, then no byte: device aborts after 10 s, drops to 115200 and
                                           #   only then sends ota_error timeout (contract 5.5)
    ota_send.py ... --no-confirm           # do not confirm -> expect rollback to the old image after ~30 s

Exit code 0 only if the device behaved as the chosen scenario expects. There is no default port on purpose.
Every line is printed with a timestamp; lines that are not JSON are shown as NOISE (ROM boot banner after resets).
"""
import argparse
import hashlib
import json
import struct
import sys
import time
import zlib

import serial

BAUDS = (115200, 230400, 460800, 921600)
T0 = time.monotonic()


def log(msg):
    print("[%7.3f] %s" % (time.monotonic() - T0, msg), flush=True)


class Link:
    def __init__(self, port):
        self.ser = serial.Serial()
        self.ser.port = port
        self.ser.baudrate = 115200
        self.ser.timeout = 0.02
        self.ser.dtr = False        # do not toggle EN/GPIO0 through the auto-reset circuit
        self.ser.rts = False
        self.ser.open()
        self.buf = b""

    def baud(self, b):
        self.ser.flush()            # TX drained before the switch, like the device does
        self.ser.baudrate = b

    def send_line(self, obj):
        raw = (json.dumps(obj, separators=(",", ":")) + "\n").encode()
        log("-> %s" % raw.decode().strip())
        self.ser.write(raw)
        self.ser.flush()

    def lines(self, timeout):
        """Yield decoded lines until `timeout` seconds pass without ending the generator early.
        JSON objects are yielded as dicts, anything else as ('NOISE', text)."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            chunk = self.ser.read(4096)
            if chunk:
                self.buf += chunk
            while b"\n" in self.buf:
                raw, self.buf = self.buf.split(b"\n", 1)
                text = raw.decode("utf-8", "replace").strip("\r")
                if not text.strip():
                    continue
                try:
                    obj = json.loads(text)
                    if isinstance(obj, dict):
                        yield obj
                        continue
                except ValueError:
                    pass
                yield ("NOISE", text)

    def wait_evt(self, evts, timeout, quiet=False):
        """Return the first JSON message whose evt is in `evts`; None on timeout. Other messages are logged."""
        for m in self.lines(timeout):
            if isinstance(m, tuple):
                log("<- NOISE %r" % m[1])
                continue
            log("<- %s" % json.dumps(m, separators=(",", ":")))
            if m.get("evt") in evts:
                return m
        return None

    def drain(self, quiet_s=0.15):
        end = time.monotonic() + quiet_s
        while time.monotonic() < end:
            if self.ser.read(4096):
                end = time.monotonic() + quiet_s
        self.buf = b""


def frame(seq, data, corrupt_crc=False):
    head = struct.pack("<IH", seq, len(data))
    crc = zlib.crc32(head + data) & 0xFFFFFFFF
    if corrupt_crc:
        crc ^= 0x00000100
    return b"\xA5" + head + data + struct.pack("<I", crc)


def device_info(link):
    link.send_line({"cmd": "info"})
    return link.wait_evt({"info"}, 2.0)


def hello_after(link, timeout):
    return link.wait_evt({"hello"}, timeout)


HELLO_WAIT_S = 3.0      # contract 3: `hello` comes at most 3 s after a reset
INFO_RETRY_S = 0.5


def wait_ready(link, timeout=None, retry_s=INFO_RETRY_S):
    """Return the device's `info` reply once it is up and listening, or None after `timeout` seconds.

    Opening the USB-serial port resets the board (DTR/RTS pulse EN): the first line it sends is `hello`, about 0.56 s later on the
    radio build, and everything written to it before that is lost (a first `info` at 0.2 s gets no answer). So: send `info` (it also
    answers at once when the board was NOT reset, e.g. a port that was already open or `--reset none` style wiring), and every
    `retry_s` again; the moment `hello` shows up the board is listening, so ask once more and take that answer. No fixed sleep."""
    timeout = HELLO_WAIT_S if timeout is None else timeout
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        link.send_line({"cmd": "info"})
        for m in link.lines(max(0.0, min(retry_s, end - time.monotonic()))):
            if isinstance(m, tuple):
                log("<- NOISE %r" % m[1])
                continue
            log("<- %s" % json.dumps(m, separators=(",", ":")))
            if m.get("evt") == "info":
                return m
            if m.get("evt") == "hello":
                log("hello seen %.2f s after the open: the device is listening" % (time.monotonic() - (end - timeout)))
                return device_info(link)
    return None


def run(a):
    with open(a.image, "rb") as f:
        image = f.read()
    sha = hashlib.sha256(image).hexdigest()
    log("image %s: %d bytes sha256 %s" % (a.image, len(image), sha))
    link = Link(a.port)

    before = wait_ready(link)
    if not before:
        log("FAIL: no hello and no info reply at 115200 within %.0f s of the open" % HELLO_WAIT_S)
        return 1
    send_sha = sha
    if a.fault == "corrupt":
        send_sha = ("0" if sha[0] != "0" else "1") + sha[1:]
        log("fault corrupt: announcing sha256 %s" % send_sha)

    t_begin = time.monotonic()
    link.send_line({"cmd": "ota_begin", "size": len(image), "sha256": send_sha, "baud": a.baud, "chunk": a.chunk})
    ready = link.wait_evt({"ota_ready", "ota_error", "error"}, 3.0)
    if not ready or ready.get("evt") != "ota_ready":
        log("FAIL: ota_begin -> %s" % ready)
        return 1
    t_ready = time.monotonic()
    log("ota_ready after %.0f ms (contract: <= 2000)" % ((t_ready - t_begin) * 1000))
    baud, chunk = ready["baud"], ready["chunk"]
    if baud not in BAUDS or baud > a.baud or chunk > a.chunk:
        log("FAIL: device answered baud=%s chunk=%s outside the request" % (baud, chunk))
        return 1
    link.baud(baud)
    time.sleep(0.1)
    link.drain(0.05)

    if a.fault == "silence":
        return finish_silence(link, before, t_ready)
    chunks = [image[i:i + chunk] for i in range(0, len(image), chunk)]
    mid = len(chunks) // 2
    bad_crc_done = dup_done = skip_done = False
    seq = 0
    tries = 0
    while seq < len(chunks):
        if a.fault == "abort" and seq == mid:
            return finish_abort(link, before)
        if a.fault == "skip" and seq == mid and not skip_done and seq + 1 < len(chunks):
            skip_done = True
            log("fault skip: sending seq %d before %d" % (seq + 1, seq))
            link.ser.write(frame(seq + 1, chunks[seq + 1]))
            m = link.wait_evt({"ota_nak", "ota_ack"}, 1.0)
            if not (m and m.get("evt") == "ota_nak" and m.get("reason") == "seq" and m.get("expect") == seq):
                log("FAIL: expected ota_nak seq expect=%d, got %s" % (seq, m))
                return 1
            log("OK: NAK seq/expect as specified")
        corrupt = a.fault == "bad-crc" and seq == mid and not bad_crc_done
        link.ser.write(frame(seq, chunks[seq], corrupt_crc=corrupt))
        m = link.wait_evt({"ota_ack", "ota_nak", "ota_error"}, 1.0)
        if corrupt:
            bad_crc_done = True
            if not (m and m.get("evt") == "ota_nak" and m.get("reason") == "crc" and m.get("seq") == seq):
                log("FAIL: expected ota_nak crc for seq %d, got %s" % (seq, m))
                return 1
            log("OK: NAK crc as specified")
            continue
        if m and m.get("evt") == "ota_ack" and m.get("seq") == seq:
            if a.fault == "dup" and seq == mid and not dup_done:
                dup_done = True
                log("fault dup: re-sending ACKed seq %d" % seq)
                link.ser.write(frame(seq, chunks[seq]))
                m2 = link.wait_evt({"ota_ack", "ota_nak"}, 1.0)
                if not (m2 and m2.get("evt") == "ota_ack" and m2.get("seq") == seq):
                    log("FAIL: duplicate seq %d not ACKed again: %s" % (seq, m2))
                    return 1
                log("OK: duplicate ACKed again")
            seq += 1
            tries = 0
            continue
        if m and m.get("evt") == "ota_error":
            log("device aborted the transfer: %s" % m)
            return back_to_normal(link, before, m.get("reason"), "sha256" if a.fault == "corrupt" else None)
        tries += 1
        log("seq %d: %s (try %d/5)" % (seq, "NAK/timeout" if not m else m, tries))
        if tries >= 5:
            log("FAIL: 5 failed tries for seq %d, aborting" % seq)
            link.send_line({"cmd": "ota_abort"})
            link.wait_evt({"ota_aborted"}, 2.0)
            link.baud(115200)
            return 1

    link.send_line({"cmd": "ota_end"})
    m = link.wait_evt({"ota_ok", "ota_error"}, 10.0)
    if not m:
        log("FAIL: no reply to ota_end")
        return 1
    if m["evt"] == "ota_error":
        return back_to_normal(link, before, m.get("reason"), "sha256" if a.fault == "corrupt" else None)
    if a.fault == "corrupt":
        log("FAIL: device accepted an image with a wrong sha256")
        return 1

    link.baud(115200)
    h = hello_after(link, 10.0)
    if not h:
        log("FAIL: no hello within 10 s after ota_ok")
        return 1
    ok = h.get("ota_pending") is True and h.get("sha256") == sha
    log("hello after OTA: fw=%s partition=%s ota_pending=%s sha256 %s" % (
        h.get("fw"), h.get("partition"), h.get("ota_pending"), "== image" if h.get("sha256") == sha else "MISMATCH %r" % h.get("sha256")))
    if not ok:
        log("FAIL: hello does not report the new image as pending with the right sha256 (not confirming)")
        return 1
    if a.no_confirm:
        log("--no-confirm: waiting for the automatic rollback (30 s rule) ...")
        h2 = hello_after(link, a.rollback_wait)
        if not h2:
            log("FAIL: no hello after the rollback window")
            return 1
        rolled = h2.get("partition") == before["partition"] and h2.get("ota_pending") is False
        log("hello after rollback: partition=%s fw=%s reset=%s -> %s" % (
            h2.get("partition"), h2.get("fw"), h2.get("reset"), "ROLLED BACK" if rolled else "NOT rolled back"))
        return 0 if rolled else 1
    link.send_line({"cmd": "ota_confirm"})
    m = link.wait_evt({"ota_confirmed"}, 2.0)
    if not m:
        log("FAIL: no ota_confirmed")
        return 1
    after = device_info(link)
    log("info after confirm: fw=%s partition=%s ota_pending=%s" % (after and after.get("fw"), after and after.get("partition"), after and after.get("ota_pending")))
    good = bool(after) and after.get("ota_pending") is False and after.get("sha256") == sha
    log("RESULT %s" % ("PASS" if good else "FAIL"))
    return 0 if good else 1


def back_to_normal(link, before, got_reason, want_reason):
    """After ota_error the device is at 115200 again and the old firmware must still answer.
    Passes only if the scenario WANTED this error (want_reason) and the device reported exactly that."""
    link.baud(115200)
    time.sleep(0.05)
    link.drain(0.1)
    after = device_info(link)
    same = bool(after) and after.get("fw") == before.get("fw") and after.get("partition") == before.get("partition")
    log("after ota_error %r: info -> %s; old firmware still running: %s" % (got_reason, after and after.get("fw"), same))
    good = same and want_reason is not None and got_reason == want_reason
    log("RESULT %s (wanted ota_error %r)" % ("PASS" if good else "FAIL", want_reason))
    return 0 if good else 1


def finish_abort(link, before):
    log("fault abort: sending ota_abort after half of the frames")
    link.send_line({"cmd": "ota_abort"})
    m = link.wait_evt({"ota_aborted"}, 2.0)
    if not m:
        log("FAIL: no ota_aborted")
        link.baud(115200)
        return 1
    link.baud(115200)
    time.sleep(0.05)
    link.drain(0.1)
    after = device_info(link)
    same = bool(after) and after.get("fw") == before.get("fw") and after.get("partition") == before.get("partition")
    log("RESULT %s (old firmware still running: %s)" % ("PASS" if same else "FAIL", same))
    return 0 if same else 1


def finish_silence(link, before, t_ready):
    """No frame at all. The device must give up after 10 s of silence and report `ota_error timeout` AT 115200
    (it drops the baud first). The host therefore switches to 115200 at ~9.5 s and listens there: an error sent at
    the transfer baud would arrive as garbage and fail this check."""
    log("fault silence: sending nothing for 9.5 s at the transfer baud")
    time.sleep(9.5)
    link.baud(115200)
    m = link.wait_evt({"ota_error"}, 4.0)
    t = time.monotonic() - t_ready
    log("ota_error after %.2f s of silence: %s" % (t, m))
    ok = bool(m) and m.get("reason") == "timeout" and 9.9 <= t <= 12.5
    link.drain(0.1)
    after = device_info(link)
    same = bool(after) and after.get("fw") == before.get("fw") and after.get("partition") == before.get("partition")
    log("RESULT %s (timeout at 115200: %s, old firmware still running: %s)" % ("PASS" if ok and same else "FAIL", ok, same))
    return 0 if ok and same else 1


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", required=True, help="serial device (no default: pick it deliberately)")
    ap.add_argument("--image", required=True)
    ap.add_argument("--baud", type=int, default=460800)
    ap.add_argument("--chunk", type=int, default=1024)
    ap.add_argument("--fault", choices=["none", "corrupt", "bad-crc", "dup", "skip", "abort", "silence"], default="none")
    ap.add_argument("--no-confirm", action="store_true")
    ap.add_argument("--rollback-wait", type=float, default=45.0, help="seconds to wait for the rollback hello")
    return run(ap.parse_args())


if __name__ == "__main__":
    sys.exit(main())
