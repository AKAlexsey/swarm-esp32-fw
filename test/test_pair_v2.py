#!/usr/bin/env python3
"""tools/pair_v2.py against two cross-wired fake boards in virtual time; no port is opened.

The fake boards model what the tool relies on (contract 8: ids, announce/join/lost, unicast with MAC ACK, broadcast, the state gate,
staleness, dup_id, id change, reset, mesh_config read-back) and can be given faults that must make the tool fail."""
import contextlib
import heapq
import io
import json
import os
import sys
import unittest
from types import SimpleNamespace

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "tools"))
import pair_v2 as pair  # noqa: E402

RATE = 11520.0                                     # bytes per second at 115200 baud
BANNER = b"ets Jul 29 2019 12:21:46\r\n\r\nrst:0x1 (POWERON_RESET),boot:0x13 (SPI_FAST_FLASH_BOOT)\r\nentry 0x40080560\r\n"


class Clock:
    def __init__(self):
        self.now = 0.0

    def __call__(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds


class World:
    def __init__(self, clock):
        self.clock, self.heap, self.n = clock, [], 0
        self.boards = []

    def at(self, when, fn):
        self.n += 1
        heapq.heappush(self.heap, (when, self.n, fn))

    def step(self):
        while self.heap and self.heap[0][0] <= self.clock():
            heapq.heappop(self.heap)[2]()


class Board:
    def __init__(self, world, mac, fault=None):
        self.w, self.mac, self.fault = world, mac, fault
        self.id = ""
        self.out = bytearray()
        self.rts = self.dtr = False
        self.partner = None
        self.boot_gen = 0
        self.boot(0.0)

    # --- uart facade used by the tool
    def read(self, size):
        self.w.step()
        data = bytes(self.out[:size])
        del self.out[:size]
        return data

    def flush(self):
        pass

    def write(self, raw):
        self.w.step()
        if self.up:
            for line in raw.splitlines():
                self.command(json.loads(line))
        return len(raw)

    def __setattr__(self, name, value):
        if name == "rts" and getattr(self, "rts", False) and not value:
            object.__setattr__(self, name, value)
            self.boot(self.w.clock())
            return
        object.__setattr__(self, name, value)

    # --- output
    def emit(self, obj, raw=None):
        line = (json.dumps(obj, separators=(",", ":"), ensure_ascii=False) + "\n").encode("utf-8")
        gen = self.boot_gen
        when = max(self.w.clock() + 0.002, getattr(self, "free_at", 0.0)) + len(line) / RATE      # one wire: lines keep their order
        self.free_at = when
        self.w.at(when, lambda: gen == self.boot_gen and self.out.extend(line))

    def error(self, reason, cmd, rid, field=None):
        self.emit(dict(evt="error", reason=reason, cmd=cmd, **({"field": field} if field else {}), rid=rid))

    # --- life cycle
    def boot(self, t):
        self.boot_gen += 1
        gen = self.boot_gen
        self.up = False
        self.cfg = dict(channel=1, tx_power_dbm=8, state_hz=5, state_max_age_ms=500, peer_timeout_ms=3000, announce_ms=1000)
        self.table = {}                              # mac -> dict(id, last, state, gate)
        self.dups = set()
        self.state_at = None
        self.stale = self.tx_ok = self.tx_fail = self.rx = 0
        self.t_boot = t
        self.w.at(t + 0.05, lambda: gen == self.boot_gen and self.out.extend(BANNER))
        self.w.at(t + 0.55, lambda: gen == self.boot_gen and self.start())

    def start(self):
        self.up = True
        self.emit(dict(evt="hello", proto=2, caps=["ota", "mesh"], fw="fake", sha256="", id=self.id, mac=self.mac, partition="ota_0",
                       ota_pending=False, reset="poweron"))
        self.next_announce = self.next_state = self.w.clock()
        self.tick(self.boot_gen)

    def tick(self, gen):
        if gen != self.boot_gen:
            return
        now = self.w.clock()
        if self.id:
            if now >= self.next_announce:
                self.tx(dict(kind="announce"))
                self.next_announce = now + self.cfg["announce_ms"] / 1000
            if now >= self.next_state:
                self.next_state = now + 1 / self.cfg["state_hz"]
                if self.state_at is not None:
                    if now - self.state_at <= self.cfg["state_max_age_ms"] / 1000:
                        self.tx(dict(kind="state", data=self.state))
                    else:
                        self.stale += 1
        for mac, p in self.table.items():
            if p["state"] == "active" and now - p["last"] > self.cfg["peer_timeout_ms"] / 1000 and self.fault != "no-lost":
                p["state"] = "lost"
                self.emit(dict(evt="peer", **{"from": p["id"]}, mac=mac, state="lost"))
        self.w.at(now + 0.01, lambda: self.tick(gen))

    # --- radio
    def tx(self, frame):
        frame.update(src=self.id, mac=self.mac)
        peer = self.partner
        if peer.up and peer.cfg["channel"] == self.cfg["channel"]:
            self.w.at(self.w.clock() + 0.002, lambda: peer.rx_frame(frame))
            return True
        return False

    def rx_frame(self, f):
        if not self.up or not f["src"] or self.cfg["channel"] != self.partner.cfg["channel"]:
            return
        now, mac = self.w.clock(), f["mac"]
        self.rx += 1
        if f["src"] == self.id:
            if (mac, f["src"]) not in self.dups:
                self.dups.add((mac, f["src"]))
                self.emit(dict(evt="error", reason="dup_id", id=f["src"], mac=mac))
            return
        p = self.table.get(mac)
        if p is None:
            self.table[mac] = dict(id=f["src"], last=now, state="active", gate=0.0)
            self.emit(dict(evt="peer", **{"from": f["src"]}, mac=mac, state="joined"))
        else:
            if p["id"] != f["src"]:
                self.emit(dict(evt="peer", **{"from": p["id"]}, mac=mac, state="lost"))
                p.update(id=f["src"], state="active")
                self.emit(dict(evt="peer", **{"from": f["src"]}, mac=mac, state="joined"))
            elif p["state"] == "lost":
                p["state"] = "active"
                self.emit(dict(evt="peer", **{"from": p["id"]}, mac=mac, state="joined"))
            p["last"] = now
        if f["kind"] == "state":
            if now >= p_gate(self.table[mac]):
                self.table[mac]["gate"] = now + 1 / self.cfg["state_hz"] - 0.01
                self.emit(dict(evt="peer_state", **{"from": f["src"]}, mac=mac, rssi=-10, age_ms=3, data=f["data"]))
        elif f["kind"] == "msg" and self.fault != "no-rx":
            data = f["data"] if self.fault != "bad-data" else dict(f["data"], extra=1)
            to = "*" if f["to"] == "*" else self.id
            self.emit(dict([("evt", "rx"), ("from", f["src"]), ("to", to if self.fault != "wrong-to" else "x"), ("mac", mac),
                            ("rssi", -10), ("seq", f["seq"]), ("data", data)]))

    # --- commands
    def command(self, obj):
        cmd, rid = obj["cmd"], obj.get("rid")
        if cmd == "info":
            self.emit(dict(evt="info", proto=2, caps=["ota", "mesh"], fw="fake", sha256="", id=self.id, mac=self.mac, partition="ota_0",
                           ota_pending=False, uptime_ms=int((self.w.clock() - self.t_boot) * 1000), rid=rid))
        elif cmd == "set_id":
            self.id = obj["id"]
            self.emit(dict(evt="id", id=self.id, rid=rid))
            self.next_announce = self.w.clock()
        elif cmd == "mesh_config":
            for key in self.cfg:
                if key in obj:
                    self.cfg[key] = obj[key]
            eff = dict(self.cfg, tx_power_dbm={8: 7, 16: 15}.get(self.cfg["tx_power_dbm"], self.cfg["tx_power_dbm"]))
            self.emit(dict(evt="mesh_config", **eff, rid=rid))
        elif cmd == "status":
            self.emit(dict(evt="status", peers=len(self.table), tx_ok=self.tx_ok, tx_fail=self.tx_fail, rx=self.rx, uart_drops=0,
                           state_stale=self.stale, channel=self.cfg["channel"],
                           tx_power_dbm={8: 7, 16: 15}.get(self.cfg["tx_power_dbm"], self.cfg["tx_power_dbm"]),
                           uptime_ms=int((self.w.clock() - self.t_boot) * 1000), time_offset_ms=0, rid=rid))
        elif cmd == "peers":
            peers = sorted(({"id": p["id"], "mac": m, "rssi": -10, "last_seen_ms": 5, "state": p["state"]}
                            for m, p in self.table.items()), key=lambda x: x["state"] != "active")
            self.emit(dict(evt="peers", part=1, parts=1, peers=peers, rid=rid))
        elif cmd == "set_state":
            if self.id and len(pair.text_of(obj["data"])) <= 180:
                self.state, self.state_at = obj["data"], self.w.clock()
        elif cmd == "send":
            self.send(obj, rid)

    def send(self, obj, rid):
        to, data = obj["to"], obj["data"]
        if len(pair.text_of(data)) > 180:
            return self.emit(dict(evt="sent", seq=0, ok=False, reason="too_big", rid=rid))
        self.seq = getattr(self, "seq", 0) + 1
        seq = self.seq
        if to == "*":
            self.tx(dict(kind="msg", to="*", data=data, seq=seq))
            self.tx_ok += 1
            return self.w.at(self.w.clock() + 0.003, lambda: self.emit(dict(evt="sent", seq=seq, ok=True, reason=None, rid=rid)))
        known = [p for p in self.table.values() if p["id"] == to and p["state"] == "active"]
        if not known:
            return self.emit(dict(evt="sent", seq=seq, ok=False, reason="no_peer", rid=rid))
        delivered = self.tx(dict(kind="msg", to=to, data=data, seq=seq))
        ok = delivered and self.fault != "ack-fail"
        self.tx_ok += ok
        self.tx_fail += not ok
        self.w.at(self.w.clock() + (0.006 if ok else 0.039), lambda: self.emit(dict(evt="sent", seq=seq, ok=bool(ok), reason=None if ok else "tx_fail", rid=rid)))


def p_gate(p):
    return p["gate"]


def args_for(**kw):
    base = dict(window=6, count=4, trials=2, gap=0.05, state_hz=5, to="PAIR_A", seconds=3.0, only=None, port=[], json=None)
    base.update(kw)
    return SimpleNamespace(**base)


def run(only, fault_a=None, fault_b=None, **kw):
    clock = Clock()
    world = World(clock)
    a, b = Board(world, "8C:94:DF:00:00:0A", fault_a), Board(world, "8C:94:DF:00:00:0B", fault_b)
    a.partner, b.partner = b, a
    out = io.StringIO()
    log = lambda text: print("%.3f %s" % (clock(), text), file=out)           # noqa: E731
    suite = pair.Suite(pair.Board("A", a, clock, log), pair.Board("B", b, clock, log), args_for(**kw), clock=clock, sleep=clock.sleep, log=log)
    for board in suite.boards:
        board.stream.reset_at = clock()
    code = suite.run(only)
    return code, out.getvalue(), suite


class PairTool(unittest.TestCase):
    def test_every_phase_passes_on_healthy_boards(self):
        code, log, suite = run(["boot", "discover", "unicast", "broadcast", "sizes", "state", "gate", "staleness", "channel", "power",
                                "silent", "reset", "dupid", "idchange"])
        self.assertEqual(code, 0, "\n".join(l for l in log.splitlines() if " FAIL " in l or "PROBLEM" in l))
        self.assertGreater(suite.checks, 200)
        self.assertEqual(suite.m["discover_ms"]["b_sees_a"]["n"], 2)
        self.assertEqual(suite.m["channel_readback"]["13"], {"A": 13, "B": 13})
        self.assertEqual(suite.m["tx_power_readback"]["16"], {"A": 15, "B": 15})
        self.assertIn("a_sees_b_lost_s", suite.m["leave_rejoin"])

    def test_faults_make_the_tool_fail(self):
        for fault, only, who in (("no-rx", ["boot", "unicast"], "b"), ("ack-fail", ["boot", "unicast"], "a"),
                                 ("wrong-to", ["boot", "unicast"], "b"), ("bad-data", ["boot", "broadcast"], "b"),
                                 ("no-lost", ["boot", "silent"], "a")):
            with self.subTest(fault=fault):
                code, log, _ = run(only, **{"fault_" + who: fault})
                self.assertEqual(code, 1, fault)
                self.assertIn("FAIL", log)

    def test_a_stray_line_fails_the_run(self):
        clock = Clock()
        world = World(clock)
        a, b = Board(world, "8C:94:DF:00:00:0A"), Board(world, "8C:94:DF:00:00:0B")
        a.partner, b.partner = b, a
        out = io.StringIO()
        log = lambda text: print(text, file=out)                                  # noqa: E731
        suite = pair.Suite(pair.Board("A", a, clock, log), pair.Board("B", b, clock, log), args_for(), clock=clock, sleep=clock.sleep, log=log)
        for board in suite.boards:
            board.stream.reset_at = clock()
        world.at(2.5, lambda: a.out.extend(b"I (123) rogue log\n"))
        self.assertEqual(suite.run(["boot", "unicast"]), 1)
        self.assertIn("rogue log", out.getvalue())

    def test_phase_selection(self):
        self.assertEqual(pair.phases_of(args_for(only="unicast", port=["a", "b"])), ["boot", "unicast"])
        self.assertEqual(pair.phases_of(args_for(only="feed", port=["b"])), ["feed"])
        with self.assertRaises(SystemExit):
            pair.phases_of(args_for(only="feed", port=["a", "b"]))
        with self.assertRaises(SystemExit):
            pair.phases_of(args_for(only="nonsense", port=["a", "b"]))

    def test_feed_and_recover(self):
        code, log, suite = run(["feed"], seconds=3.0)
        self.assertIn("MEASURE feed", log)
        code, log, _ = run(["boot", "recover"])
        self.assertEqual(code, 0, "\n".join(l for l in log.splitlines() if " FAIL " in l))


if __name__ == "__main__":
    with contextlib.redirect_stderr(sys.stderr):
        unittest.main()
