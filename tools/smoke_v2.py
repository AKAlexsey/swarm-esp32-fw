#!/usr/bin/env python3
"""UART v2 smoke, on one USB-only ESP32 or the real-session host simulator.

  smoke_v2.py --port /dev/ttyUSB0
  smoke_v2.py --port /dev/pts/N --reset none
  smoke_v2.py --port /dev/pts/N --reset none --sim-peers2 --sim-ctl FIFO

Every received byte is checked, including asynchronous traffic between replies.
--ota-pause begins/aborts an OTA and tests its timeout (the inactive slot may be
erased); full image transfers and rollback remain tools/ota_send.py's job.
--expect-empty-id checks a freshly erased board before setting SMOKE_V2. An empty
ID cannot be restored by the protocol. Other IDs and configuration are restored.
--sim-ctl FIFO (hostsim only) drives the simulated peers: a silent peer becomes `lost` and stays listed, comes back as
`joined`, a lost ACK gives tx_fail, a duplicate id is reported once, hostile message and state payloads (a second
line, invalid JSON, a raw line break) never reach the line stream, and a peer whose radio send status is lost
(`losestatus`) is out of the air for about a second and then transmits again.
--no-mesh checks a firmware whose radio bring-up failed (hostsim --no-mesh, or a board with the radio broken): hello and info say
caps ["ota"], every mesh command answers `busy`, the v1 commands still work; no mesh traffic is expected.
Simulator checks are plumbing evidence, never two-board radio acceptance.
Exit 0 means every requested check passed; no default serial port is provided.
"""
import argparse
import json
import math
import re
import sys
import time
from dataclasses import dataclass

import serial

from smoke import is_rom_banner


DEFAULTS = dict(channel=1, tx_power_dbm=8, state_hz=5,
                state_max_age_ms=500, peer_timeout_ms=3000, announce_ms=1000)
RANGES = dict(channel=(1, 13), tx_power_dbm=(2, 20), state_hz=(1, 10),
              state_max_age_ms=(100, 5000), peer_timeout_ms=(1000, 10000),
              announce_ms=(200, 5000))
# What the radio driver really does with `tx_power_dbm`, MEASURED on ESP32-D0WD-V3 boards with ESP-IDF 5.5.3 (platform espressif32 6.13.0),
# F3b 2026-12-05 (evidence 76_txpower_sweep_meshtest_raw.log). esp_wifi_set_max_tx_power() takes quarter dBm (request x 4) and quantises
# it differently from the table in the IDF header. Key: the request in whole dBm; value: esp_wifi_get_max_tx_power() in quarter dBm.
# `mesh_config` and `status` report the read-back in whole dBm (value // 4), so 2 and 3 read back 0 and 19 and 20 read back 18.
# A different IDF version may quantise otherwise: this test then fails on purpose, measure again (meshtest.py --only power) and update here.
TX_POWER_READBACK_QDBM = {2: 2, 3: 2, 4: 14, 5: 14, 6: 22, 7: 28, 8: 28, 9: 28, 10: 38, 11: 38, 12: 46, 13: 50, 14: 54,
                          15: 60, 16: 60, 17: 66, 18: 72, 19: 72, 20: 72}


def tx_power_readback_dbm(requested):
    """The whole-dBm value the firmware must report for a `tx_power_dbm` request (ESP-IDF 5.5.3, measured)."""
    return TX_POWER_READBACK_QDBM[requested] // 4


RX_FIELDS = ["evt", "from", "to", "mac", "rssi", "seq", "data"]     # contract 8.2
MESH_EVENTS = {"rx", "sent", "peer_state", "peer", "status", "mesh_config"}
MAC = re.compile(r"[0-9A-F]{2}(?::[0-9A-F]{2}){5}\Z")
ID = re.compile(r"[A-Z0-9_]{1,16}\Z")


def uint(value):
    return type(value) is int and value >= 0


def assemble_peers(objs):
    """Contract 8.1a: put the numbered parts of ONE `peers` reply together. Returns (peers, None) or (None, why).
    Every line must carry integer `part` and `parts` (also a single line: 1 of 1), the same `parts` everywhere, no `more`, and the parts
    1..N must each be there once. A missing, duplicated or out-of-range part makes the whole reply incomplete (the Pi asks again)."""
    if not objs:
        return None, "no peers line"
    seen, total = {}, None
    for obj in objs:
        part, parts = obj.get("part"), obj.get("parts")
        if "more" in obj:
            return None, '"more" is gone from the protocol'
        if type(part) is not int or type(parts) is not int:
            return None, "part/parts missing or not integers: %r/%r" % (part, parts)
        if parts < 1 or not 1 <= part <= parts:
            return None, "part %r out of range 1..%r" % (part, parts)
        if total is None:
            total = parts
        elif parts != total:
            return None, "parts changes inside one reply: %r then %r" % (total, parts)
        if part in seen:
            return None, "part %d is duplicated" % part
        if not isinstance(obj.get("peers"), list):
            return None, "part %d has no peers array" % part
        seen[part] = obj["peers"]
    missing = [n for n in range(1, total + 1) if n not in seen]
    if missing:
        return None, "part(s) %s of %d missing" % (missing, total)
    return [peer for n in range(1, total + 1) for peer in seen[n]], None


def strict_object(raw):
    """Python's JSON decoder otherwise accepts NaN/Infinity and lone surrogates."""
    def constant(value):
        raise ValueError("non-JSON constant " + value)

    def valid(value):
        if isinstance(value, str):
            value.encode("utf-8", "strict")
            if "\0" in value:
                raise ValueError("NUL in string")
        elif isinstance(value, float) and not math.isfinite(value):
            raise ValueError("non-finite number")
        elif isinstance(value, dict):
            for key, item in value.items():
                valid(key)
                valid(item)
        elif isinstance(value, list):
            for item in value:
                valid(item)

    obj = json.loads(raw.decode("utf-8", "strict"), parse_constant=constant)
    if not isinstance(obj, dict):
        raise ValueError("JSON value is not an object")
    valid(obj)
    return obj


@dataclass
class Message:
    at: float
    obj: dict
    raw: bytes


class Stream:
    """Bounded framing, strict decoding, and a complete chronological event log."""
    def __init__(self, log=print):
        self.log = log
        self.buf = bytearray()
        self.discard = False
        self.messages = []
        self.errors = []
        self.reset_at = None

    def fail(self, what):
        self.errors.append(what)
        self.log("INVALID " + what)

    def feed(self, chunk, now):
        for byte in chunk:
            if self.discard:
                if byte == 10:
                    self.discard = False
                continue
            self.buf.append(byte)
            if len(self.buf) > 512 or (len(self.buf) == 512 and byte != 10):
                self.fail("line exceeds 512 bytes including terminator")
                self.buf.clear()
                self.discard = byte != 10
                continue
            if byte != 10:
                continue
            raw = bytes(self.buf)
            self.buf.clear()
            since_reset = None if self.reset_at is None else now - self.reset_at
            body = raw[:-1]
            if body.endswith(b"\r"):
                body = body[:-1]
            try:
                obj = strict_object(body)
            except (ValueError, UnicodeError, RecursionError) as exc:
                try:
                    text = body.decode("ascii", "strict")
                except UnicodeError:
                    text = "<non-ASCII>"
                # The ESP32 ROM emits empty CRLF lines around its boot banner.
                blank_banner = not body and since_reset is not None and 0 <= since_reset <= 1
                if blank_banner or is_rom_banner(text, since_reset):
                    self.log("BANNER " + text)
                else:
                    self.fail("%s: %r" % (exc, raw[:90]))
                continue
            self.messages.append(Message(now, obj, raw))
            self.log("<- " + body.decode("utf-8"))

    def finish(self):
        if self.buf:
            self.fail("unterminated UART line: %r" % bytes(self.buf[:90]))
            self.buf.clear()


class Link:
    def __init__(self, ser, clock=time.monotonic, sleep=time.sleep, log=print):
        self.ser = ser
        self.clock = clock
        self.sleep = sleep
        self.stream = Stream(log)
        self.log = log
        self.rid = 100

    def collect(self, seconds, stop=None):
        deadline = self.clock() + seconds
        while self.clock() < deadline:
            self.stream.feed(self.ser.read(4096), self.clock())
            if stop and stop():
                break

    def write(self, obj):
        raw = obj if isinstance(obj, bytes) else (json.dumps(obj, separators=(",", ":"), ensure_ascii=False,
                                                           allow_nan=False) + "\n").encode("utf-8")
        self.log("-> " + repr(raw))
        self.ser.write(raw)
        self.ser.flush()

    def start(self, obj):
        self.rid += 1
        obj = dict(obj, rid=self.rid)
        start, at = len(self.stream.messages), self.clock()
        self.write(obj)
        return start, at, self.rid

    def request(self, obj, evt, timeout=0.6):
        start, at, rid = self.start(obj)

        def replies():
            return [m for m in self.stream.messages[start:]
                    if m.obj.get("evt") == evt and m.obj.get("rid") == rid]

        self.collect(timeout, replies)
        matches = replies()
        return (matches[0].obj, matches[0].at - at) if matches else (None, None)

    def reset(self):
        self.ser.dtr = False
        self.ser.rts = True
        self.stream.reset_at = self.clock()
        self.sleep(0.1)
        self.ser.rts = False

    def finish(self, timeout=0.6):
        """Finish the current line without starting a new sampling window.

        A timed observation can stop halfway through an otherwise valid UART
        line. Read only through its terminator; do not consume a later line's
        prefix and mistake that new prefix for truncated output.
        """
        deadline = self.clock() + timeout
        while self.stream.buf and self.clock() < deadline:
            self.stream.feed(self.ser.read(1), self.clock())
        self.stream.finish()


class Suite:
    def __init__(self, link, args, log=print):
        self.link, self.args, self.log = link, args, log
        self.checks = self.failures = 0
        self.original_id = None
        self.own_id = None
        self.original_config = None
        self.no_mesh = bool(getattr(args, "no_mesh", False))

    def check(self, ok, what, detail=None):
        self.checks += 1
        if not ok:
            self.failures += 1
        self.log(("PASS " if ok else "FAIL ") + what + (" [%r]" % (detail,) if detail is not None else ""))
        return ok

    def reply(self, obj, evt, limit=0.2):
        result, delay = self.link.request(obj, evt, max(0.6, limit + 0.1))
        self.check(result is not None, obj["cmd"] + " -> " + evt, result)
        if result is not None:
            self.check(delay <= limit, obj["cmd"] + " reply within %.0f ms" % (limit * 1000), round(delay, 4))
        return result or {}

    def error(self, obj, reason="bad_arg", field=None, evt="error"):
        result = self.reply(obj, evt)
        self.check(result.get("reason") == reason and result.get("cmd") == obj["cmd"]
                   and (field is None or result.get("field") == field),
                   "%s rejects %s" % (obj["cmd"], field or reason), result)

    def config(self, values):
        result = self.reply(dict(cmd="mesh_config", **values), "mesh_config")
        for key, requested in values.items():
            # The driver quantises the request: the effective value must be the measured one (TX_POWER_READBACK_QDBM), nothing else.
            allowed = {tx_power_readback_dbm(requested) if key == "tx_power_dbm" else requested}
            self.check(type(result.get(key)) is int and result[key] in allowed,
                       "effective " + key, result.get(key))
        return result

    def transmit(self, obj):
        """An announce/state may briefly occupy the broadcast destination."""
        deadline = self.link.clock() + 2
        while True:
            sent = self.reply(obj, "sent", 0.1)
            if sent.get("reason") != "queue_full" or self.link.clock() >= deadline:
                return sent
            self.log("INFO transient queue_full; retrying with a new rid")
            self.link.collect(0.05)

    def peer_list(self, limit=0.2):
        """`peers` with all its numbered parts (8.1a): the table, or None if the reply is incomplete. All parts within `limit` of the command."""
        start, at, rid = self.link.start({"cmd": "peers"})

        def lines():
            return [m for m in self.link.stream.messages[start:] if m.obj.get("evt") == "peers" and m.obj.get("rid") == rid]

        def complete():
            got = lines()
            return bool(got) and type(got[0].obj.get("parts")) is int and len(got) >= got[0].obj["parts"]

        self.link.collect(max(0.6, limit + 0.1), complete)
        self.link.collect(max(0.0, at + limit + 0.05 - self.link.clock()))   # the whole window: a surplus line (a duplicate) must not escape
        got = lines()
        self.check(bool(got), "peers -> peers", [m.obj for m in got][:1])
        table, why = assemble_peers([m.obj for m in got])
        self.check(table is not None, "peers reply is one complete set of numbered parts (%d line(s))" % len(got), why)
        if got:
            self.check(got[-1].at - at <= limit, "peers reply (every part) within %.0f ms" % (limit * 1000), round(got[-1].at - at, 4))
        return table

    def status(self):
        result = self.reply({"cmd": "status"}, "status")
        for key in ("peers", "tx_ok", "tx_fail", "rx", "uart_drops", "state_stale", "uptime_ms"):
            self.check(uint(result.get(key)), "status." + key + " is nonnegative integer", result.get(key))
        return result

    def identity(self):
        lnk = self.link
        if self.args.reset == "dtr":
            start = len(lnk.stream.messages)
            lnk.reset()
            lnk.collect(3.2, lambda: any(m.obj.get("evt") == "hello" for m in lnk.stream.messages[start:]))
            lnk.collect(0.35)
            hellos = [m for m in lnk.stream.messages[start:] if m.obj.get("evt") == "hello"]
            self.check(len(hellos) == 1, "exactly one hello after reset", len(hellos))
            if hellos:
                self.check(hellos[0].at - lnk.stream.reset_at <= 3, "hello within 3 s")
                self.ident_fields(hellos[0].obj)
        info = self.reply({"cmd": "info"}, "info", 0.5)
        self.ident_fields(info)
        self.original_id = info.get("id")
        self.check(info.get("ota_pending") is False, "running image is confirmed", info.get("ota_pending"))
        self.reply({"cmd": "ping"}, "pong")
        if self.args.expect_empty_id:
            self.check(self.original_id == "", "fresh board has empty id", self.original_id)
        if self.args.expect_empty_id and not self.no_mesh:
            self.error({"cmd": "send", "to": "*", "data": {}}, field="id")
            self.error({"cmd": "set_state", "data": {}}, field="id")
            # contract 8.3: without an id the mesh sends nothing (no announce, in particular): no frame ever reached the radio
            self.link.collect(1.4)
            quiet = self.reply({"cmd": "status"}, "status")
            self.check(quiet.get("tx_ok") == 0 and quiet.get("tx_fail") == 0,
                       "empty id: nothing is transmitted (tx_ok == tx_fail == 0 after one announce period)", quiet)
        if not self.original_id:
            self.reply({"cmd": "set_id", "id": "SMOKE_V2"}, "id", 0.5)
            self.log("INFO empty ID becomes SMOKE_V2; protocol cannot unset it")
        self.own_id = self.original_id or "SMOKE_V2"

    def ident_fields(self, obj):
        self.check(type(obj.get("proto")) is int and obj.get("proto") == 2, "proto == 2", obj.get("proto"))
        want = ["ota"] if self.no_mesh else ["ota", "mesh"]
        self.check(obj.get("caps") == want, "caps == %s" % json.dumps(want, separators=(",", ":")), obj.get("caps"))
        self.check(isinstance(obj.get("id"), str) and (obj["id"] == "" or ID.fullmatch(obj["id"]) is not None), "valid id")
        self.check(isinstance(obj.get("mac"), str) and MAC.fullmatch(obj["mac"]) is not None, "valid MAC")
        self.check(isinstance(obj.get("fw"), str) and 1 <= len(obj["fw"]) <= 32, "valid fw version")
        self.check(isinstance(obj.get("sha256"), str) and (obj["sha256"] == "" or
                   re.fullmatch("[0-9a-f]{64}", obj["sha256"]) is not None), "valid image hash")
        self.check(obj.get("partition") in ("ota_0", "ota_1") and type(obj.get("ota_pending")) is bool,
                   "valid OTA identity")

    def no_mesh_commands(self):
        """The radio did not come up: contract 3/11, the Pi treats this firmware as degraded, and the mesh commands say `busy`."""
        for obj in ({"cmd": "mesh_config"}, {"cmd": "peers"}, {"cmd": "status"}, {"cmd": "send", "to": "*", "data": {}},
                    {"cmd": "set_state", "data": {}}):
            self.error(obj, reason="busy")
        self.link.collect(0.5)
        self.check(not any(m.obj.get("evt") in MESH_EVENTS for m in self.link.stream.messages),
                   "no mesh event without a mesh", [m.obj for m in self.link.stream.messages if m.obj.get("evt") in MESH_EVENTS][:3])

    def configuration(self):
        baseline = self.reply({"cmd": "mesh_config"}, "mesh_config")
        self.original_config = {key: baseline[key] for key in DEFAULTS if key in baseline}
        self.check(len(self.original_config) == len(DEFAULTS), "config contains all effective fields", baseline)
        for key, (low, high) in RANGES.items():
            for invalid in (low - 1, high + 1, True, 1.5, "1", None):
                self.error(dict(cmd="mesh_config", **{key: invalid}), field=key)
        self.error({"cmd": "mesh_config", "channel": 13, "announce_ms": 1000, "peer_timeout_ms": 1000},
                   field="peer_timeout_ms")
        after = self.reply({"cmd": "mesh_config"}, "mesh_config")
        self.check(all(after.get(key) == value for key, value in self.original_config.items()),
                   "invalid config is atomic", after)
        self.config({key: limits[0] for key, limits in RANGES.items()})
        self.config({key: limits[1] for key, limits in RANGES.items()})
        self.config(dict(DEFAULTS, channel=13, tx_power_dbm=16))
        effective = self.config(DEFAULTS)
        status = self.status()
        self.check(all(status.get(key) == effective.get(key) for key in ("channel", "tx_power_dbm")),
                   "status matches radio read-back", status)

    def data_commands(self):
        peers = self.peer_list()
        self.check(isinstance(peers, list), "peers is an array", peers)
        if not self.args.sim_peers2:
            self.check(peers == [], "one-board peer table is empty (one line, part 1 of 1)", peers)
        no_peer = self.reply({"cmd": "send", "to": "NO_SUCH_PEER_V2", "data": {}}, "sent", 0.1)
        self.check(no_peer.get("ok") is False and no_peer.get("reason") == "no_peer", "unknown peer -> no_peer", no_peer)
        data180 = {"v": "x" * 172}
        for data in ({"nested": {"quote": '"\\', "unicode": "ä"}, "list": [1, True, None]}, data180):
            sent = self.transmit({"cmd": "send", "to": "*", "data": data})
            self.check(sent.get("ok") is True and sent.get("reason") is None and uint(sent.get("seq")),
                       "broadcast transmitted", sent)
        large = self.reply({"cmd": "send", "to": "*", "data": {"v": "x" * 173}}, "sent", 0.1)
        self.check(large.get("ok") is False and large.get("reason") == "too_big", "181-byte send rejected", large)
        for cmd in ("send", "set_state"):
            extra = {"to": "*"} if cmd == "send" else {}
            for invalid in (None, [], "{}", 1, True):
                self.error(dict(cmd=cmd, data=invalid, **extra), field="data")
            self.error(dict(cmd=cmd, **extra), field="data")
        for invalid in (None, "", "lower", "A" * 17, 7, True):
            self.error({"cmd": "send", "to": invalid, "data": {}}, field="to")
        self.error({"cmd": "send", "data": {}}, field="to")
        self.error({"cmd": "set_state", "data": {"v": "x" * 173}}, "too_big")
        for raw in (b'{"cmd":"set_state","data":NaN}\n', b'{"cmd":"send","to":"*","data":{"v":"\\ud800"}}\n',
                    b'{"cmd":"set_state","data":{"v":"\\u0000"}}\n',
                    b'{"cmd":"set_state","data":{"v":"\xff"}}\n', b'{"cmd":"set_state","data":{}}trailing\n'):
            start = len(self.link.stream.messages)
            self.link.write(raw)
            self.link.collect(0.4)
            errors = [m.obj for m in self.link.stream.messages[start:] if m.obj.get("evt") == "error"]
            self.check(len(errors) == 1 and errors[0].get("reason") == "bad_json", "malformed raw data rejected", errors)
            self.reply({"cmd": "ping"}, "pong")

    def state(self):
        self.config(dict(DEFAULTS, state_hz=10, state_max_age_ms=200))
        start, _, rid = self.link.start({"cmd": "set_state", "data": {"v": "x" * 172}})
        self.link.collect(0.06)
        self.check(not any(m.obj.get("rid") == rid for m in self.link.stream.messages[start:]),
                   "set_state success has no reply")
        baseline = self.status().get("state_stale")
        self.link.collect(0.65)
        expired = self.status().get("state_stale")
        self.check(uint(baseline) and uint(expired) and expired > baseline, "stale state increments state_stale",
                   (baseline, expired))
        self.link.start({"cmd": "set_state", "data": {"probe": 2}})
        self.link.collect(0.04)
        fresh = self.status().get("state_stale")
        for n in range(7):
            self.link.start({"cmd": "set_state", "data": {"probe": n}})
            self.link.collect(0.07)
        again = self.status().get("state_stale")
        self.check(uint(fresh) and fresh == again, "fresh updates stop stale skips", (fresh, again))
        self.config(DEFAULTS)

    def periodic(self):
        start = len(self.link.stream.messages)
        self.link.collect(10.6)
        statuses = [m for m in self.link.stream.messages[start:] if m.obj.get("evt") == "status" and "rid" not in m.obj]
        self.check(len(statuses) >= 2, "at least two unsolicited statuses", len(statuses))
        for left, right in zip(statuses, statuses[1:]):
            self.check(4.5 <= right.at - left.at <= 5.5, "unsolicited status period is 5 s", right.at - left.at)

    def ota_pause(self):
        for abort in (True, False):
            ready = self.reply(dict(cmd="ota_begin", size=256, sha256="0" * 64, baud=115200, chunk=256),
                               "ota_ready", 2)
            if not ready:
                return
            self.check(ready.get("baud") == 115200, "OTA pause probe stays at 115200", ready)
            ready_index = next(i for i, m in enumerate(self.link.stream.messages) if m.obj is ready)
            ready_at = self.link.stream.messages[ready_index].at
            self.link.sleep(0.1)
            start = ready_index + 1
            for obj in ({"cmd": "mesh_config"}, {"cmd": "peers"}, {"cmd": "status"},
                        {"cmd": "send", "to": "*", "data": {}}, {"cmd": "set_state", "data": {}}):
                self.error(obj, "busy")
            if abort:
                self.link.collect(5.1)
                terminal = self.reply({"cmd": "ota_abort"}, "ota_aborted", 2)
            else:
                self.link.collect(11, lambda: any(m.obj.get("evt") == "ota_error"
                                                for m in self.link.stream.messages[start:]))
                events = [m for m in self.link.stream.messages[start:] if m.obj.get("evt") == "ota_error"]
                terminal = events[-1].obj if events else {}
                self.check(terminal.get("reason") == "timeout", "OTA silence times out", terminal)
                self.check(9.8 <= self.link.clock() - ready_at <= 12.5,
                           "OTA timeout around 10 s", self.link.clock() - ready_at)
            end = next((i for i in range(start, len(self.link.stream.messages))
                        if self.link.stream.messages[i].obj is terminal), len(self.link.stream.messages))
            paused = self.link.stream.messages[start:end]
            # Direct busy errors and OTA replies are allowed; mesh events are not.
            self.check(not any(m.obj.get("evt") in MESH_EVENTS or m.obj.get("reason") == "dup_id" for m in paused),
                       "no mesh UART events during OTA")
            if not terminal:
                self.link.request({"cmd": "ota_abort"}, "ota_aborted", 2)
            self.status()
            sent = self.transmit({"cmd": "send", "to": "*", "data": {"after_ota": True}})
            self.check(sent.get("ok") is True, "broadcast recovers after OTA", sent)
            self.periodic()

    def simulated_peers(self):
        # Fixture IDs and scheduling are hostsim-only; release firmware has no test commands.
        # The device may have rebooted a moment ago: peers announce once a second, so allow them up to 3 announce periods.
        deadline = self.link.clock() + 3.2
        while True:
            peers = self.peer_list() or []
            if {p.get("id") for p in peers} >= {"SIM1", "SIM2"} or self.link.clock() >= deadline:
                break
            self.link.collect(0.3)
        self.check({p.get("id") for p in peers} >= {"SIM1", "SIM2"}, "simulated peers discovered", peers)
        for peer in ("SIM1", "SIM2"):
            sent = self.transmit({"cmd": "send", "to": peer, "data": {"opaque": [1, "ä", {"x": True}]}})
            self.check(sent.get("ok") is True, "simulated unicast ACK " + peer, sent)
        self.log("INFO --sim-peers2 proves simulator plumbing; radio measurements still require two boards")

    def control(self, line):
        """A hostsim control line (see test/hostsim.c ctl_line); the FIFO is held open read-write by the simulator."""
        self.log("CTL " + line)
        if callable(self.args.sim_ctl):
            self.args.sim_ctl(line)
        else:
            with open(self.args.sim_ctl, "w") as fifo:
                fifo.write(line + "\n")

    def wait_for(self, start, seconds, match):
        """The first message after index `start` that satisfies match(obj), waiting up to `seconds`."""
        def found():
            return any(match(m.obj) for m in self.link.stream.messages[start:])
        self.link.collect(seconds, found)
        return next((m.obj for m in self.link.stream.messages[start:] if match(m.obj)), None)

    def peer_states(self):
        peers = self.peer_list() or []
        return {p.get("id"): p.get("state") for p in peers}, peers

    def simulated_events(self):
        # Fast timing so a silent peer is declared lost within 1 s: announce 300 ms, timeout 1000 ms.
        self.config(dict(DEFAULTS, announce_ms=300, peer_timeout_ms=1000))
        states, _ = self.peer_states()
        self.check(states.get("SIM1") == "active" and states.get("SIM2") == "active", "both simulated peers active", states)

        # 1. SIM1 goes silent: `peer lost` once, the entry stays in `peers` (after the active ones), and it cannot be addressed
        mark = len(self.link.stream.messages)
        self.control("silent SIM1 1")
        lost = self.wait_for(mark, 3, lambda o: o.get("evt") == "peer" and o.get("from") == "SIM1" and o.get("state") == "lost")
        self.check(lost is not None and lost.get("mac") == "02:00:00:00:00:51", "silent peer -> peer lost", lost)
        self.link.collect(0.3)
        lost_events = [m for m in self.link.stream.messages[mark:] if m.obj.get("evt") == "peer" and m.obj.get("from") == "SIM1"]
        self.check(len(lost_events) == 1, "peer lost is reported once", len(lost_events))
        states, peers = self.peer_states()
        self.check(states.get("SIM1") == "lost" and states.get("SIM2") == "active", "lost peer stays listed as lost", states)
        order = [p.get("state") for p in peers]
        self.check(order == sorted(order), "peers lists active entries before lost ones", order)
        gone = self.reply({"cmd": "send", "to": "SIM1", "data": {}}, "sent", 0.1)
        self.check(gone.get("ok") is False and gone.get("reason") == "no_peer", "lost peer -> no_peer", gone)

        # 2. it comes back: `peer joined` with the same MAC
        mark = len(self.link.stream.messages)
        self.control("silent SIM1 0")
        joined = self.wait_for(mark, 4, lambda o: o.get("evt") == "peer" and o.get("from") == "SIM1" and o.get("state") == "joined")
        self.check(joined is not None and joined.get("mac") == "02:00:00:00:00:51", "returning peer -> peer joined", joined)
        states, _ = self.peer_states()
        self.check(states.get("SIM1") == "active", "returned peer is active again", states)

        # 3. a lost MAC ACK is tx_fail, a broadcast is still transmitted
        self.control("noack 1")
        failed = self.transmit({"cmd": "send", "to": "SIM1", "data": {"ack": False}})
        self.check(failed.get("ok") is False and failed.get("reason") == "tx_fail", "no MAC ACK -> tx_fail", failed)
        bcast = self.transmit({"cmd": "send", "to": "*", "data": {"ack": False}})
        self.check(bcast.get("ok") is True, "broadcast ok without any ACK", bcast)
        self.control("noack 0")
        acked = self.transmit({"cmd": "send", "to": "SIM1", "data": {"ack": True}})
        self.check(acked.get("ok") is True, "MAC ACK -> ok", acked)

        # 4. what a peer says is forwarded as it is, and only if it is one JSON object on one line
        hostile = [b'{"a":1}\n{"evt":"pwn"}', b'{"a":1}\r\n{"evt":"pwn"}', b'{"a":1}{"evt":"pwn"}', b'"pwn"', b'{"pwn":',
                   b'{"a":"\xff"}', b'{"a":NaN}', b'{"pad":"' + b"x" * 200 + b'"}']
        mark = len(self.link.stream.messages)
        for payload in hostile:
            self.control("msg SIM1 bcast " + payload.hex())
            self.control("state SIM2 " + payload.hex())
            self.link.collect(0.12)
        good = {"hello": "\u00e4", "n": [1, 2, {"z": None}]}
        text = json.dumps(good, separators=(",", ":"))
        self.control("msg SIM2 uni " + text.encode().hex())
        got = self.wait_for(mark, 2, lambda o: o.get("evt") == "rx" and o.get("from") == "SIM2")
        self.check(got is not None and got.get("data") == good and got.get("mac") == "02:00:00:00:00:52",
                   "a valid peer message arrives as rx, data intact", got)
        # contract 8.2: rx.to is "*" for a broadcast and our own id for a message sent to us alone; the field order is fixed
        self.check(got is not None and got.get("to") == self.own_id, "a unicast rx says to = our own id (%s)" % self.own_id, got)
        self.check(got is not None and list(got) == RX_FIELDS, "rx fields in the contract's order", list(got or []))
        mark_b = len(self.link.stream.messages)
        self.control("msg SIM1 bcast " + text.encode().hex())
        bcast = self.wait_for(mark_b, 2, lambda o: o.get("evt") == "rx" and o.get("from") == "SIM1")
        self.check(bcast is not None and bcast.get("data") == good, "a valid broadcast arrives as rx", bcast)
        self.check(bcast is not None and bcast.get("to") == "*", 'a broadcast rx says to = "*"', bcast)
        self.check(bcast is not None and list(bcast) == RX_FIELDS, "rx fields in the contract's order (broadcast)", list(bcast or []))
        self.link.collect(0.5)
        raw = b"".join(m.raw for m in self.link.stream.messages[mark:])
        self.check(b"pwn" not in raw, "no hostile payload reached the line stream")
        leaked = [m.obj for m in self.link.stream.messages[mark:]
                  if m.obj.get("evt") in ("rx", "peer_state") and m.obj.get("from") in ("SIM1", "SIM2")
                  and m.obj.get("data") != good and not str(m.obj.get("data", {}).get("sim", "")).startswith("SIM")]
        self.check(not leaked, "only well-formed objects were forwarded", leaked[:2])

        # 5. duplicate id: SIM2 announces as SIM1 (active): reported once, ignored; restored, it comes back
        mark = len(self.link.stream.messages)
        self.control("id SIM2 SIM1")
        dup = self.wait_for(mark, 4, lambda o: o.get("evt") == "error" and o.get("reason") == "dup_id")
        self.check(dup is not None and dup.get("id") == "SIM1" and dup.get("mac") == "02:00:00:00:00:52",
                   "duplicate id -> error dup_id with id and mac", dup)
        self.link.collect(2.5)
        dups = [m for m in self.link.stream.messages[mark:] if m.obj.get("reason") == "dup_id"]
        self.check(len(dups) == 1, "dup_id is reported once per (MAC, id)", len(dups))
        states, _ = self.peer_states()
        self.check(states.get("SIM1") == "active", "the original SIM1 is untouched", states)
        mark = len(self.link.stream.messages)
        self.control("id SIM2 SIM2")
        back = self.wait_for(mark, 5, lambda o: o.get("evt") == "peer" and o.get("from") == "SIM2" and o.get("state") == "joined")
        self.check(back is not None, "restored id -> SIM2 joins again", back)
        self.config(DEFAULTS)

    def lost_status(self):
        """F2b 1b: ONE radio send status of a peer is lost (hostsim `losestatus`). The engine allows one frame per destination and
        waits for its status, so without the reclaim (SW_CFG_STATUS_LOST_MS = 1 s) that peer would never transmit again and
        would be `lost` after peer_timeout_ms. With it the peer is out of the air for about a second and comes back by itself."""
        states, _ = self.peer_states()
        self.check(states.get("SIM1") == "active" and states.get("SIM2") == "active", "both simulated peers active before the loss", states)
        mark, t0 = len(self.link.stream.messages), self.link.clock()
        self.control("losestatus SIM1 1")
        self.link.collect(4.5)
        msgs = self.link.stream.messages[mark:]

        def stamps(peer):
            return [m.at for m in msgs if m.obj.get("evt") == "peer_state" and m.obj.get("from") == peer]

        sim1, sim2 = stamps("SIM1"), stamps("SIM2")
        gaps1 = [b - a for a, b in zip([t0] + sim1, sim1 + [t0 + 4.5])]
        self.check(max(gaps1) >= 0.8, "the lost status silenced SIM1 (the test is not vacuous)", round(max(gaps1), 2))
        self.check(max(gaps1) <= 2.0, "SIM1 recovered within about SW_CFG_STATUS_LOST_MS", round(max(gaps1), 2))
        self.check(bool(sim1) and sim1[-1] >= t0 + 3.5, "SIM1's state flows again at the end of the window", sim1[-3:])
        self.check(max([b - a for a, b in zip([t0] + sim2, sim2 + [t0 + 4.5])]) <= 0.8, "SIM2 is unaffected")
        lost = [m.obj for m in msgs if m.obj.get("evt") == "peer" and m.obj.get("state") == "lost"]
        self.check(not lost, "no peer was reported lost (peer_timeout_ms 3000 > the blocked second)", lost)
        states, _ = self.peer_states()
        self.check(states.get("SIM1") == "active" and states.get("SIM2") == "active", "both simulated peers still active", states)

    def cleanup(self):
        # A failed OTA check must not strand the device in transfer mode.
        if self.args.ota_pause:
            self.link.request({"cmd": "ota_abort"}, "ota_aborted", 2)
        if self.original_config and len(self.original_config) == len(DEFAULTS):
            self.config(self.original_config)
        if self.original_id:
            self.reply({"cmd": "set_id", "id": self.original_id}, "id", 0.5)
        self.reply({"cmd": "info"}, "info", 0.5)
        self.reply({"cmd": "ping"}, "pong")

    def run(self):
        try:
            self.identity()
            initial_hellos = sum(m.obj.get("evt") == "hello" for m in self.link.stream.messages)
            if self.no_mesh:
                self.no_mesh_commands()
            else:
                self.configuration()
                self.data_commands()
                self.state()
                self.periodic()
                if self.args.sim_peers2:
                    self.simulated_peers()
                    if getattr(self.args, "sim_ctl", None):
                        self.simulated_events()
                        self.lost_status()
                if self.args.ota_pause:
                    self.ota_pause()
        finally:
            self.cleanup()
        return self.finish(initial_hellos)

    def finish(self, initial_hellos):
        self.link.collect(0.1)
        self.link.finish()
        self.check(sum(m.obj.get("evt") == "hello" for m in self.link.stream.messages) == initial_hellos,
                   "no unexpected reboot during smoke")
        self.check(not self.link.stream.errors, "all UART lines are strict JSON objects <=512 bytes",
                   self.link.stream.errors[:5] or None)
        self.log("%d checks, %d failures" % (self.checks, self.failures))
        return 1 if self.failures else 0


def arguments(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--port", required=True, help="explicit serial port, USB-only spare or hostsim PTY")
    parser.add_argument("--reset", choices=("dtr", "none"), default="dtr")
    parser.add_argument("--expect-empty-id", action="store_true", help="requires freshly erased NVS; sets SMOKE_V2")
    parser.add_argument("--ota-pause", action="store_true", help="begin/abort/timeout OTA; may erase inactive slot")
    parser.add_argument("--sim-peers2", action="store_true", help="require hostsim's two simulated peers")
    parser.add_argument("--no-mesh", action="store_true", help="the firmware's radio is down: caps [ota], mesh commands answer busy")
    parser.add_argument("--sim-ctl", metavar="FIFO", help="hostsim control FIFO: silent peer, lost ACK, duplicate id, hostile payloads")
    return parser.parse_args(argv)


def main(argv=None):
    args = arguments(argv)
    started = time.monotonic()

    def log(text):
        print("[%8.3f] %s" % (time.monotonic() - started, text), flush=True)

    ser = serial.Serial()
    ser.port, ser.baudrate, ser.timeout = args.port, 115200, 0.02
    ser.dtr = ser.rts = False
    try:
        ser.open()
        return Suite(Link(ser, log=log), args, log=log).run()
    except (OSError, serial.SerialException, ValueError) as exc:
        log("FAIL " + str(exc))
        return 1
    finally:
        ser.close()


if __name__ == "__main__":
    sys.exit(main())
