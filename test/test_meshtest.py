#!/usr/bin/env python3
"""tools/meshtest.py against two FAKE boards (an in-memory model of the meshtest build's UART0 protocol and of the radio
between them). No serial port, no hardware. It checks the script's plumbing - parsing, waiting, the phase logic, the
pass/fail verdicts - NOT the firmware: only the two-board run on real boards (README, "Mesh test build") can do that.

The fake config is announce 100 ms / timeout 400 ms / 10 Hz state so the whole run takes about 30 s."""
import json
import os
import queue
import sys
import threading
import time
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "tools"))
import meshtest  # noqa: E402

ANNOUNCE, TIMEOUT, HZ = 100, 400, 10


class FakeNet:
    def __init__(self):
        self.boards = []

    def others(self, b):
        return [o for o in self.boards if o is not b and o.mesh_up and o.ch == b.ch]


class FakeSerial:
    def __init__(self, board):
        self.board = board
        self.out = queue.Queue()
        self._rts = False
        self.dtr = False

    @property
    def rts(self):
        return self._rts

    @rts.setter
    def rts(self, v):
        if v and not self._rts:
            self.board.power_off()
        if not v and self._rts:
            self.board.power_on()
        self._rts = v

    def read(self, n):
        try:
            return self.out.get(timeout=0.05)
        except queue.Empty:
            return b""

    def write(self, data):
        self.board.on_uart(data)

    def flush(self):
        pass


class FakeBoard:
    def __init__(self, net, mac, fw="c3e5b1d-meshtest", race=False):
        self.net, self.mac, self.fw = net, mac, fw
        self.race = race               # the F3b race: an id set before the mesh runs reaches NVS (the `id` reply) but not the engine
        self.mesh_id = ""              # the id the engine announces
        self.ser = FakeSerial(self)
        self.id = ""
        self.up = self.mesh_up = False
        self.ch, self.txp = 1, 28
        self.stop = False
        net.boards.append(self)
        threading.Thread(target=self.loop, daemon=True).start()
        self.power_on()

    # ---- lifecycle
    def power_off(self):
        self.up = self.mesh_up = False

    def power_on(self):
        self.peers = {}
        self.cnt = dict(tx_state=0, st_uni_ok=0, st_uni_fail=0, st_bc_ok=0)
        self.hold = 0
        self.boot = time.monotonic()
        self.up = True
        self.mesh_up = False
        self.last_ann = self.last_state = self.last_status = 0
        self.sent_hello = False
        self.put(b"ets Jun  8 2016 00:22:57\r\n")

    def ms(self):
        return int(1000 * (time.monotonic() - self.boot))

    def put(self, raw):
        self.ser.out.put(raw)

    def emit(self, obj):
        self.put((json.dumps(obj, separators=(",", ":")) + "\n").encode())

    # ---- UART commands
    def on_uart(self, data):
        if not self.up:
            return
        for line in data.decode().splitlines():
            c = json.loads(line)
            cmd = c["cmd"]
            if cmd == "set_id":
                self.id = c["id"]
                if self.mesh_up or not self.race:
                    self.mesh_id = self.id
                self.emit({"evt": "id", "id": self.id})
            elif cmd == "dbg_state":
                self.hold = c["len"]
                self.emit({"evt": "dbg_ack", "cmd": "dbg_state", "ok": True})
            elif cmd == "dbg_radio":
                self.ch = c.get("ch") or self.ch
                self.txp = c.get("txp") or self.txp
                self.emit({"evt": "dbg_ack", "cmd": "dbg_radio", "ok": True})
            elif cmd == "dbg_send":
                self.send(c)

    def send(self, c):
        self.emit({"evt": "dbg_ack", "cmd": "dbg_send", "ok": True})
        tag = c.get("tag", 0)
        if c["dst"] == "bcast":
            for o in self.net.others(self):
                o.rx_msg(self, False, tag)
            self.cnt["st_bc_ok"] += 1
            return
        p = self.peers.get(c["dst"])
        target = [o for o in self.net.others(self) if o.mac == c["dst"]]
        if p is not None and target:
            target[0].rx_msg(self, True, tag)
            self.cnt["st_uni_ok"] += 1
            p["txok"] += 1
        else:
            self.cnt["st_uni_fail"] += 1
            if p is not None:
                p["txfail"] += 1

    # ---- radio
    def peer(self, src):
        p = self.peers.get(src.mac)
        if p is None:
            p = dict(mac=src.mac, id="", rssi=-45, avg=-45, last=0, rx=0, stream=0, lost=0, dup=0, old=0, resync=0,
                     txok=0, txfail=0, state_rx=0, state_age=0, state_len=0, msg_uni=0, msg_bc=0)
            self.peers[src.mac] = p
            self.emit({"evt": "dbg_join", "t": self.ms(), "mac": src.mac, "id": "", "rssi": -45})
        p["last"] = self.ms()
        p["rx"] += 1
        return p

    def rx_announce(self, src):
        p = self.peer(src)
        p["stream"] += 1
        p["id"] = src.mesh_id

    def rx_state(self, src):
        p = self.peer(src)
        p["stream"] += 1
        p["state_rx"] += 1
        p["state_len"] = 32

    def rx_msg(self, src, uni, tag):
        p = self.peer(src)
        p["msg_uni" if uni else "msg_bc"] += 1
        self.emit({"evt": "dbg_msg", "t": self.ms(), "src": src.mac, "uni": uni, "seq": 0, "len": 16, "tag": tag, "rssi": -45})

    def status(self):
        now = self.ms()
        self.emit({"evt": "dbg_status", "t": now, "up_ms": now, "id": self.id, "mac": self.mac, "ch": self.ch,
                   "txp": self.txp, "cc": "DE", "schan": 1, "nchan": 13, "t0": 250,
                   "cfg": {"announce": ANNOUNCE, "timeout": TIMEOUT, "state_hz": HZ, "state_age": 500, "swarm": 0x5357},
                   "heap": 150000, "heap_min": 140000, "stk_mesh": 2500, "stk_wr": 1500,
                   "cnt": dict(self.cnt, tx_announce=0),
                   "glue": dict(gap_max=12, rx_q_drops=0, txs_q_drops=0, cmd_q_drops=0, out_drops=0, send_fail=0),
                   "peers": [dict(p, age=now - p["last"]) for p in self.peers.values()]})

    def loop(self):
        while not self.stop:
            time.sleep(0.01)
            if not self.up:
                continue
            now = self.ms()
            if not self.sent_hello and now >= 100:
                self.sent_hello = True
                self.emit({"evt": "hello", "fw": self.fw, "mac": self.mac, "id": self.id})
            if not self.mesh_up and now >= 250:
                self.mesh_up = True
            if not self.mesh_up:
                continue
            if now - self.last_ann >= ANNOUNCE:
                self.last_ann = now
                for o in self.net.others(self):
                    o.rx_announce(self)
            if self.hold and now - self.last_state >= 1000 // HZ:
                self.last_state = now
                self.cnt["tx_state"] += 1
                for o in self.net.others(self):
                    o.rx_state(self)
            for mac, p in list(self.peers.items()):
                if now - p["last"] > TIMEOUT:
                    del self.peers[mac]
                    self.emit({"evt": "dbg_leave", "t": now, "mac": mac, "id": p["id"], "silent_ms": now - p["last"] + 3,
                               "rx": p["rx"], "lost": p["lost"]})
            if now - self.last_status >= 1000:
                self.last_status = now
                self.status()


class Args:
    count = 10
    window = 3
    soak = 4
    power_secs = 3


class MeshtestAgainstFakes(unittest.TestCase):
    def make(self, fw_b="c3e5b1d-meshtest", race=False):
        net = FakeNet()
        a = FakeBoard(net, "AA:AA:AA:AA:AA:01", race=race)
        b = FakeBoard(net, "AA:AA:AA:AA:AA:02", fw=fw_b, race=race)
        return a, b, meshtest.MeshTest(meshtest.Board("A", a.ser), meshtest.Board("B", b.ser), Args())

    def test_every_phase_passes_on_an_ideal_radio(self):
        a, b, t = self.make()
        try:
            code = t.run(None)
        finally:
            a.stop = b.stop = True
        failed = [r for r in t.rows if not r[1]]
        self.assertEqual(failed, [])
        self.assertEqual(code, 0)
        phases = {r[0] for r in t.rows}
        self.assertEqual(phases, set(meshtest.PHASES))
        self.assertEqual(t.data["unicast_A_B"]["received"], 10)
        self.assertAlmostEqual(t.data["window_A"]["state_rx_hz"], HZ, delta=1.5)
        self.assertGreater(t.data["leave"]["silent_ms"], TIMEOUT)

    def test_set_id_waits_for_the_mesh_to_run(self):
        """F3c 4: boards that lose an id set before their mesh runs (the F3b race) must still pass: the tool waits for the first
        dbg_status, which only a running mesh prints, before it sends set_id."""
        a, b, t = self.make(race=True)
        try:
            code = t.run({"discover", "unicast"})
        finally:
            a.stop = b.stop = True
        self.assertEqual([r for r in t.rows if not r[1]], [])
        self.assertEqual(code, 0)
        self.assertTrue(any("mesh up (first dbg_status) before set_id" in r[2] for r in t.rows if r[1]))
        self.assertEqual((a.mesh_id, b.mesh_id), (meshtest.ID_A, meshtest.ID_B))

    def test_refuses_a_release_image(self):
        a, b, t = self.make(fw_b="c3e5b1d")
        try:
            code = t.run({"unicast"})
        finally:
            a.stop = b.stop = True
        self.assertEqual(code, 1)
        self.assertTrue(any("not the meshtest build" in r[2] or "meshtest build" in r[2] for r in t.rows if not r[1]))
        self.assertFalse(any(r[0] == "unicast" for r in t.rows), "no traffic phase may run against a release image")

    def test_a_dead_radio_fails_discover(self):
        a, b, t = self.make()
        b.ch = 13                     # B never hears A
        try:
            code = t.run({"unicast"})
        finally:
            a.stop = b.stop = True
        self.assertEqual(code, 1)
        self.assertTrue(any(r[0] == "discover" and not r[1] for r in t.rows))


class PureHelpers(unittest.TestCase):
    def test_loss_and_rate(self):
        p0 = dict(lost=0, stream=100, state_rx=10)
        p1 = dict(lost=5, stream=195, state_rx=70)
        self.assertAlmostEqual(meshtest.loss_pct(p0, p1), 5.0)
        self.assertAlmostEqual(meshtest.rate_hz(p0, p1, "state_rx", 6000), 10.0)
        self.assertEqual(meshtest.loss_pct(p0, p0), 0.0)
        self.assertEqual(meshtest.stats([]), {"n": 0})
        self.assertEqual(meshtest.stats([-40, -50])["mean"], -45.0)


if __name__ == "__main__":
    unittest.main(verbosity=2)
