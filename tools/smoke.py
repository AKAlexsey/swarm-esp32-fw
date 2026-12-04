#!/usr/bin/env python3
"""Smoke test for contract v1 section 4 (no OTA transfer). Only needs pyserial. No default port, on purpose.

    smoke.py --port /dev/ttyUSB0                 # resets the board through RTS/DTR, then checks everything
    smoke.py --port /dev/pts/5 --reset none      # simulator / board that is already running (no hello timing)

Checks: hello within 3 s of reset and exactly once, field formats, info (<= 500 ms), ping (<= 200 ms), rid echo,
every error reply (bad_json, unknown_cmd, bad_arg, bad_line), set_id persistence across a `reboot`, the OTA
command error paths that need no transfer (size, baud, bad args, ota_end/ota_abort/ota_confirm with nothing
running), and that NO line other than JSON objects (and the genuine ROM boot banner lines within 1 s after a reset)
ever appears.
Exit code 0 = all checks passed.
"""
import argparse
import json
import re
import sys
import time

import serial

# Genuine ESP32 ROM boot lines, matched in full (a log line such as "E (123) foo: bar", a brownout or "invalid header"
# message, or any line with non-ASCII bytes is NOT banner). Example of a normal boot:
#   ets Jun  8 2016 00:22:57 / rst:0x1 (POWERON_RESET),boot:0x13 (SPI_FAST_FLASH_BOOT) / configsip: 0, SPIWP:0xee /
#   clk_drv:0x00,q_drv:0x00,d_drv:0x00,cs0_drv:0x00,hd_drv:0x00,wp_drv:0x00 / mode:DIO, clock div:2 /
#   load:0x3fff0030,len:7176 / ho 0 tail 12 room 4 / entry 0x400805f8
ROM_BANNER = re.compile(
    r"^(ets [A-Z][a-z]{2} [ \d]\d \d{4} \d\d:\d\d:\d\d"
    r"|rst:0x[0-9a-f]+ \([A-Z0-9_]+\),boot:0x[0-9a-f]+ \([A-Z0-9_]+\)"
    r"|configsip: \d+, SPIWP:0x[0-9a-f]+"
    r"|clk_drv:0x[0-9a-f]{2}(,[a-z0-9]+_drv:0x[0-9a-f]{2})*"
    r"|mode:[A-Z]+, clock div:\d+"
    r"|load:0x[0-9a-f]+,len:\d+"
    r"|ho \d+ tail \d+ room \d+"
    r"|entry 0x[0-9a-f]+)$")
BANNER_WINDOW_S = 1.0     # the ROM banner can only appear within about this long after a reset


def is_rom_banner(text, since_reset):
    """True only for a genuine ROM boot line seen within BANNER_WINDOW_S after a reset (since_reset in seconds,
    None = no reset happened, so no banner is possible). Everything else on UART0 that is not a JSON object is stray."""
    return (since_reset is not None and 0.0 <= since_reset <= BANNER_WINDOW_S
            and text.isascii() and ROM_BANNER.match(text) is not None)

MAC_RE = re.compile(r"^[0-9A-F]{2}(:[0-9A-F]{2}){5}$")
ID_RE = re.compile(r"^[A-Z0-9_]{1,16}$")
HEX64 = re.compile(r"^[0-9a-f]{64}$")


class Smoke:
    def __init__(self, port, reset_mode):
        self.ser = serial.Serial()
        self.ser.port = port
        self.ser.baudrate = 115200
        self.ser.timeout = 0.02
        self.ser.dtr = False
        self.ser.rts = False
        self.ser.open()
        self.reset_mode = reset_mode
        self.buf = b""
        self.stray = []        # non-JSON lines that are not ROM banner
        self.banner = []
        self.reset_at = None   # monotonic time of the last reset we caused (RTS pulse or `reboot`)
        self.fails = 0
        self.checks = 0
        self.unsolicited = []  # JSON lines nobody waited for
        self.mesh_events = 0   # contract 8.2 events (v2 firmware only), checked as lines but not as v1 replies

    # ---- reporting
    def check(self, ok, what, detail=""):
        self.checks += 1
        if not ok:
            self.fails += 1
        print("%s %s%s" % ("PASS" if ok else "FAIL", what, ("  [" + str(detail) + "]") if detail != "" else ""), flush=True)
        return ok

    # ---- IO
    def _pump(self):
        chunk = self.ser.read(4096)
        if chunk:
            self.buf += chunk

    def read_msgs(self, timeout, stop=None):
        """Collect lines for `timeout` s (or until stop(msgs) is true). Returns [(t, obj)]; classifies noise."""
        msgs = []
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            self._pump()
            while b"\n" in self.buf:
                raw, self.buf = self.buf.split(b"\n", 1)
                t = time.monotonic() - t0
                text = raw.decode("utf-8", "replace").strip("\r")
                if not text.strip():
                    continue
                obj = None
                try:
                    obj = json.loads(text)
                except ValueError:
                    pass
                if isinstance(obj, dict):
                    if len(raw) + 1 > 512:
                        self.stray.append("line > 512 bytes: %r" % text[:60])
                    if is_mesh_event(obj):
                        self.mesh_events += 1
                        continue
                    msgs.append((t, obj))
                elif is_rom_banner(text.strip(), None if self.reset_at is None else time.monotonic() - self.reset_at):
                    self.banner.append(text)
                else:
                    self.stray.append(text)
            if stop and stop(msgs):
                break
        return msgs

    def cmd(self, obj, wait=0.5, evt=None, resets=False):
        raw = obj if isinstance(obj, (bytes, bytearray)) else (json.dumps(obj, separators=(",", ":")) + "\n").encode()
        self._pump()
        self.buf = b""
        t0 = time.monotonic()
        if resets:
            self.reset_at = t0
        self.ser.write(raw)
        self.ser.flush()
        msgs = self.read_msgs(wait, stop=(lambda m: any(x[1].get("evt") == evt for x in m)) if evt else (lambda m: len(m) >= 1))
        return [(round(t, 3), o) for t, o in msgs]

    def reset_board(self):
        """Hardware reset through the USB-serial auto-reset circuit (RTS=EN, DTR=GPIO0), GPIO0 kept high."""
        self.buf = b""
        self.ser.dtr = False
        self.ser.rts = True
        self.reset_at = time.monotonic()
        time.sleep(0.1)
        self.ser.rts = False

    def wait_hello(self, timeout=3.5):
        msgs = self.read_msgs(timeout, stop=lambda m: any(x[1].get("evt") == "hello" for x in m))
        # keep collecting 0.4 s: a second hello would be a bug
        msgs += self.read_msgs(0.4)
        return msgs


def is_mesh_event(o):
    """The unsolicited lines of protocol v2 (contract 8.2). A v1 conformance run does not wait for them and does not mistake
    them for a reply; they still have to be valid JSON lines of at most 512 bytes (checked where they are read)."""
    evt = o.get("evt")
    return (evt in ("rx", "peer_state", "peer") or (evt == "status" and "rid" not in o)
            or (evt == "error" and o.get("reason") == "dup_id"))


def first(msgs, evt):
    for t, o in msgs:
        if o.get("evt") == evt:
            return t, o
    return None, None


def check_ident(s, o, kind):
    # contract 3: proto 1 = the v1 firmware (no caps, meaning ["ota"]); proto 2 = the mesh firmware, caps lists "ota" and, only when
    # the radio really came up, "mesh" (["ota"] alone = a proto 2 image whose radio bring-up failed; the Pi reports it degraded)
    caps = o.get("caps")
    s.check(o.get("proto") == 1 and caps is None or o.get("proto") == 2 and caps in (["ota", "mesh"], ["ota"]),
            "%s.proto/caps is v1 (1, no caps) or v2 (2, [ota, mesh] or [ota])" % kind, (o.get("proto"), caps))
    fw = o.get("fw")
    s.check(isinstance(fw, str) and 1 <= len(fw) <= 31, "%s.fw is a string <= 31 chars" % kind, fw)
    sha = o.get("sha256")
    s.check(isinstance(sha, str) and (sha == "" or HEX64.match(sha) is not None), "%s.sha256 is 64 lower-case hex or \"\"" % kind, sha)
    s.check(isinstance(o.get("id"), str) and (o["id"] == "" or ID_RE.match(o["id"]) is not None), "%s.id matches ^[A-Z0-9_]{1,16}$ or \"\"" % kind, o.get("id"))
    s.check(isinstance(o.get("mac"), str) and MAC_RE.match(o["mac"]) is not None, "%s.mac upper-case AA:BB:..." % kind, o.get("mac"))
    s.check(o.get("partition") in ("ota_0", "ota_1"), "%s.partition is ota_0/ota_1" % kind, o.get("partition"))
    s.check(isinstance(o.get("ota_pending"), bool), "%s.ota_pending is a bool" % kind, o.get("ota_pending"))


def run(a):
    s = Smoke(a.port, a.reset)

    # ---------------------------------------------------------------- hello
    if a.reset == "dtr":
        s.reset_board()
        t_reset = time.monotonic()
        msgs = s.wait_hello()
        hellos = [(t, o) for t, o in msgs if o.get("evt") == "hello"]
        s.check(len(hellos) == 1, "exactly one hello after reset", "%d hello(s)" % len(hellos))
        if hellos:
            s.check(hellos[0][0] <= 3.0, "hello within 3 s of reset", "%.3f s" % hellos[0][0])
        others = [o for t, o in msgs if o.get("evt") != "hello"]
        s.check(not others, "nothing but hello during boot", others)
        hello = hellos[0][1] if hellos else None
        if hello:
            check_ident(s, hello, "hello")
            s.check(isinstance(hello.get("reset"), str) and hello["reset"] != "", "hello.reset present", hello.get("reset"))
            s.check(hello.get("reset") in ("poweron", "ext", "sw", "panic", "wdt", "brownout", "deepsleep", "sdio", "unknown"),
                    "hello.reset is a known name", hello.get("reset"))
    else:
        hello = None
        print("INFO --reset none: hello timing not checked")

    # ---------------------------------------------------------------- info / ping
    r = s.cmd({"cmd": "info", "rid": 41}, 1.0, evt="info")
    t, info = first(r, "info")
    s.check(info is not None, "info answered")
    if info:
        s.check(t <= 0.5, "info within 500 ms", "%.3f s" % t)
        check_ident(s, info, "info")
        s.check(info.get("rid") == 41, "info echoes rid", info.get("rid"))
        s.check(isinstance(info.get("uptime_ms"), int) and info["uptime_ms"] >= 0, "info.uptime_ms is an int", info.get("uptime_ms"))
        if hello:
            for k in ("proto", "caps", "fw", "sha256", "id", "mac", "partition", "ota_pending"):
                s.check(hello.get(k) == info.get(k), "hello.%s == info.%s" % (k, k), "%r vs %r" % (hello.get(k), info.get(k)))
    t, pong = first(s.cmd({"cmd": "ping", "rid": 0}, 0.5, evt="pong"), "pong")
    s.check(pong is not None and t <= 0.2, "ping -> pong within 200 ms", t)
    s.check(pong is not None and pong.get("rid") == 0 and isinstance(pong.get("uptime_ms"), int), "pong has uptime_ms and echoes rid 0", pong)
    t, pong = first(s.cmd({"cmd": "ping"}, 0.5, evt="pong"), "pong")
    s.check(pong is not None and "rid" not in pong, "pong without rid has no rid", pong)
    t, pong = first(s.cmd({"cmd": "ping", "rid": 2147483647}, 0.5, evt="pong"), "pong")
    s.check(pong is not None and pong.get("rid") == 2147483647, "rid 2^31-1 echoed", pong)

    # ---------------------------------------------------------------- error replies
    def err(line, reason, **extra):
        r = s.cmd(line if isinstance(line, bytes) else line, 0.6, evt="error")
        t, e = first(r, "error")
        ok = e is not None and e.get("reason") == reason and all(e.get(k) == v for k, v in extra.items())
        s.check(ok, "error %s for %r" % (reason, (line if isinstance(line, bytes) else line)[:50] if isinstance(line, bytes) else json.dumps(line)[:50]), e)

    err(b"this is not json\n", "bad_json")
    err(b"[]\n", "bad_json")
    err(b"5\n", "bad_json")
    err(b'{"cmd":"ping"\n', "bad_json")
    err({"cmd": "frobnicate", "rid": 5}, "unknown_cmd", cmd="frobnicate", rid=5)
    err({"cmd": 'we"ird\\name'}, "unknown_cmd", cmd='we"ird\\name')
    err({}, "bad_arg", field="cmd")
    err({"cmd": 5}, "bad_arg", field="cmd")
    err({"cmd": "ping", "rid": "x"}, "bad_arg", cmd="ping", field="rid")
    err({"cmd": "ping", "rid": -1}, "bad_arg", field="rid")
    err({"cmd": "ping", "rid": 2147483648}, "bad_arg", field="rid")
    err({"cmd": "set_id"}, "bad_arg", cmd="set_id", field="id")
    err({"cmd": "set_id", "id": 7}, "bad_arg", cmd="set_id", field="id")
    err({"cmd": "set_id", "id": "lower"}, "bad_arg", cmd="set_id", field="id")
    err({"cmd": "set_id", "id": ""}, "bad_arg", cmd="set_id", field="id")
    err({"cmd": "set_id", "id": "A" * 17}, "bad_arg", cmd="set_id", field="id")
    # overlong line: exactly one bad_line, then the link works again
    r = s.cmd(b"x" * 700 + b"\n", 0.6, evt="error")
    errs = [o for t, o in r if o.get("evt") == "error"]
    s.check(len(errs) == 1 and errs[0].get("reason") == "bad_line", "overlong line -> one bad_line", errs)
    t, pong = first(s.cmd({"cmd": "ping"}, 0.5, evt="pong"), "pong")
    s.check(pong is not None, "link works after an overlong line")
    r = s.cmd(b"   \n\r\n", 0.3)
    s.check(r == [], "blank lines are ignored", r)

    # ---------------------------------------------------------------- OTA command error paths (nothing is flashed)
    sha = "0" * 64
    def otaerr(obj, reason):
        t, e = first(s.cmd(obj, 1.0, evt="ota_error"), "ota_error")
        s.check(e is not None and e.get("reason") == reason, "ota_error %s for %s" % (reason, json.dumps(obj)[:60]), e)
    otaerr({"cmd": "ota_begin", "size": 0, "sha256": sha, "baud": 115200, "chunk": 256}, "size")
    otaerr({"cmd": "ota_begin", "size": 2 ** 31, "sha256": sha, "baud": 115200, "chunk": 256}, "size")
    otaerr({"cmd": "ota_begin", "size": 1000, "sha256": sha, "baud": 9600, "chunk": 256}, "baud")
    err({"cmd": "ota_begin", "size": 1000, "sha256": "ZZ", "baud": 115200, "chunk": 256}, "bad_arg", cmd="ota_begin", field="sha256")
    err({"cmd": "ota_begin", "size": "1000", "sha256": sha, "baud": 115200, "chunk": 256}, "bad_arg", cmd="ota_begin", field="size")
    err({"cmd": "ota_begin", "size": 1000, "sha256": sha, "baud": 115200, "chunk": 255}, "bad_arg", cmd="ota_begin", field="chunk")
    otaerr({"cmd": "ota_end"}, "begin")
    t, ab = first(s.cmd({"cmd": "ota_abort"}, 1.0, evt="ota_aborted"), "ota_aborted")
    s.check(ab is not None, "ota_abort with nothing running -> ota_aborted", ab)
    t, cf = first(s.cmd({"cmd": "ota_confirm", "rid": 3}, 1.0, evt="ota_confirmed"), "ota_confirmed")
    s.check(cf is not None and cf.get("rid") == 3, "ota_confirm with nothing pending -> ota_confirmed", cf)

    # ---------------------------------------------------------------- set_id persistence across reboot
    original = (first(s.cmd({"cmd": "info"}, 1.0, evt="info"), "info")[1] or {}).get("id", "")
    t, idm = first(s.cmd({"cmd": "set_id", "id": a.id, "rid": 9}, 1.0, evt="id"), "id")
    s.check(idm is not None and idm.get("id") == a.id and idm.get("rid") == 9, "set_id -> id reply", idm)
    r = s.cmd({"cmd": "reboot", "rid": 10}, 1.0, evt="rebooting", resets=True)
    t, rb = first(r, "rebooting")
    s.check(rb is not None and rb.get("rid") == 10, "reboot -> rebooting", rb)
    if a.reset == "dtr" or a.reboot_hello:
        msgs = s.read_msgs(3.5, stop=lambda m: any(x[1].get("evt") == "hello" for x in m))
        t, h2 = first(msgs, "hello")
        s.check(h2 is not None and t <= 3.0, "hello after reboot within 3 s", t)
        s.check(h2 is not None and h2.get("id") == a.id, "id persisted across reboot", h2 and h2.get("id"))
        s.check(h2 is not None and h2.get("reset") == "sw", "hello.reset == sw after reboot command", h2 and h2.get("reset"))
        s.read_msgs(0.4)
        if original and original != a.id:
            first(s.cmd({"cmd": "set_id", "id": original}, 1.0, evt="id"), "id")
            print("INFO id restored to %s" % original)
        elif not original:
            print("INFO id was empty before; it stays %s (an id cannot be unset)" % a.id)

    # ---------------------------------------------------------------- stray output
    s.read_msgs(0.5)
    s.check(not s.stray, "no line other than JSON objects (genuine ROM banner within %.0f s of a reset excepted)" % BANNER_WINDOW_S,
            s.stray[:5])
    if s.banner:
        print("INFO ROM banner lines seen (allowed): %d" % len(s.banner))
        for line in s.banner:
            print("INFO   banner: %s" % line)
    if s.mesh_events:
        print("INFO %d unsolicited mesh line(s) (contract 8.2) were valid JSON lines and are not part of the v1 checks" % s.mesh_events)
    print("\n%d checks, %d failures" % (s.checks, s.fails))
    return 1 if s.fails else 0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", required=True, help="serial device (no default: pick it deliberately)")
    ap.add_argument("--reset", choices=["dtr", "none"], default="dtr", help="hardware reset via RTS/DTR first (default)")
    ap.add_argument("--id", default="SMOKE_TEST", help="id used for the set_id persistence test")
    ap.add_argument("--reboot-hello", action="store_true", help="with --reset none: still check the hello after `reboot` (simulator)")
    return run(ap.parse_args())


if __name__ == "__main__":
    sys.exit(main())
