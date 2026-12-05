#!/usr/bin/env python3
"""Two-board radio test for the mesh glue (task F3a). Drives two ESP32 boards that run the TEST-ONLY image
`esp32dev_meshtest` and prints the measurements. Only needs pyserial. There is no default port, on purpose.

    meshtest.py --port /dev/ttyUSB0 --port /dev/ttyUSB1 [--window 60] [--soak 600] [--json out.json]

SAFETY
  * Boards on the LAPTOP's USB only. Never a board that is wired to a Pi / drone harness.
  * The image must be the meshtest build: every board's `hello.fw` has to end in "-meshtest", otherwise this script
    refuses to run (it would be talking to a release image).
  * It resets both boards through RTS (EN) like smoke.py, and stores the ids MT_A / MT_B on them (set_id, NVS).
    Afterwards flash the release build back (README, "Mesh test build").

The dbg_* commands and {"evt":"dbg_...} lines are TEST-ONLY and not part of any contract.

Phases (all run unless --only is given; names in PHASES): boot, discover, unicast, broadcast, window (state rate, RSSI,
loss), leave, channel, power, soak. Exit code 0 = every check passed.
"""
import argparse
import json
import statistics
import sys
import threading
import time

ID_A, ID_B = "MT_A", "MT_B"
PHASES = ["boot", "discover", "unicast", "broadcast", "window", "leave", "channel", "power", "soak"]


# ----------------------------------------------------------------------------------------------- one board

class Board:
    """One serial port with a reader thread. Every JSON object is kept with its host receive time."""

    def __init__(self, name, ser):
        self.name = name
        self.ser = ser
        self.events = []                 # [(host_t, obj)]
        self.stray = []                  # non-JSON lines (ROM banner, noise)
        self.cond = threading.Condition()
        self.status = None               # last dbg_status object
        self._stop = False
        self._buf = b""
        self.reset_at = None
        self.th = threading.Thread(target=self._run, daemon=True)
        self.th.start()

    def _run(self):
        while not self._stop:
            try:
                chunk = self.ser.read(4096)
            except Exception:           # port gone: stop quietly, the waits will time out and report it
                return
            if not chunk:
                continue
            self._buf += chunk
            while b"\n" in self._buf:
                raw, self._buf = self._buf.split(b"\n", 1)
                text = raw.decode("utf-8", "replace").strip("\r").strip()
                if not text:
                    continue
                try:
                    obj = json.loads(text)
                except ValueError:
                    obj = None
                with self.cond:
                    if isinstance(obj, dict):
                        t = time.monotonic()
                        self.events.append((t, obj))
                        if obj.get("evt") == "dbg_status":
                            self.status = obj
                    else:
                        self.stray.append(text)
                    self.cond.notify_all()

    def close(self):
        self._stop = True
        self.th.join(timeout=1.0)

    # --- commands
    def send(self, obj):
        self.ser.write((json.dumps(obj, separators=(",", ":")) + "\n").encode())
        self.ser.flush()

    def hold_reset(self):
        """EN low: the board is silent until release(). Used to make B's boot the SECOND boot."""
        self.ser.dtr = False
        self.ser.rts = True

    def release(self):
        """EN high (DTR = GPIO0 stays high). Returns the host time the board was released = its boot."""
        self.ser.rts = False
        self.reset_at = time.monotonic()
        return self.reset_at

    def reset(self):
        """EN pulse through RTS. Returns the host time the board was released."""
        self.hold_reset()
        time.sleep(0.1)
        return self.release()

    # --- waiting
    def mark(self):
        with self.cond:
            return len(self.events)

    def wait(self, pred, timeout, since=0):
        """First (t, obj) at index >= since with pred(obj) true, or None after `timeout` s."""
        end = time.monotonic() + timeout
        i = since
        with self.cond:
            while True:
                while i < len(self.events):
                    t, o = self.events[i]
                    i += 1
                    if pred(o):
                        return t, o
                left = end - time.monotonic()
                if left <= 0:
                    return None
                self.cond.wait(min(left, 0.2))

    def since(self, idx, evt=None):
        with self.cond:
            return [(t, o) for t, o in self.events[idx:] if evt is None or o.get("evt") == evt]

    def wait_status(self, pred, timeout, since=0):
        return self.wait(lambda o: o.get("evt") == "dbg_status" and pred(o), timeout, since)


# ----------------------------------------------------------------------------------------------- pure helpers

def peer(status, mac):
    for p in status.get("peers", []):
        if p.get("mac") == mac:
            return p
    return None


def stats(values):
    if not values:
        return {"n": 0}
    return {"n": len(values), "min": min(values), "max": max(values), "mean": round(statistics.fmean(values), 1)}


def loss_pct(p0, p1):
    """Loss over the window between two peer snapshots: lost / (lost + received stream frames)."""
    lost = p1["lost"] - p0["lost"]
    got = p1["stream"] - p0["stream"]
    return 0.0 if lost + got <= 0 else 100.0 * lost / (lost + got)


def rate_hz(p0, p1, key, dt_ms):
    return 1000.0 * (p1[key] - p0[key]) / dt_ms if dt_ms > 0 else 0.0


# ----------------------------------------------------------------------------------------------- the test

class MeshTest:
    def __init__(self, a, b, args):
        self.A, self.B = a, b
        self.args = args
        self.rows = []                   # (phase, ok, text)
        self.data = {}                   # measurements, dumped by --json
        self.mac = {}
        self.cfg = {}

    # --- reporting
    def check(self, phase, ok, text):
        self.rows.append((phase, bool(ok), text))
        print("%s [%s] %s" % ("PASS" if ok else "FAIL", phase, text), flush=True)
        return ok

    def info(self, phase, text):
        print("INFO [%s] %s" % (phase, text), flush=True)

    # --- helpers
    def wait_peers(self, timeout, want=True):
        """Both boards list the other (want) or neither does."""
        def ok(b, other):
            return lambda o: (peer(o, other) is not None) == want
        ra = self.A.wait_status(ok(self.A, self.mac["B"]), timeout, self.A.mark())
        rb = self.B.wait_status(ok(self.B, self.mac["A"]), timeout, self.B.mark())
        return ra is not None and rb is not None

    def both_status(self, timeout=3.0):
        ma, mb = self.A.mark(), self.B.mark()
        ra = self.A.wait_status(lambda o: True, timeout, ma)
        rb = self.B.wait_status(lambda o: True, timeout, mb)
        return (ra[1] if ra else None), (rb[1] if rb else None)

    def fresh_status(self, board, timeout=3.0):
        r = board.wait_status(lambda o: True, timeout, board.mark())
        return r[1] if r else None

    # --- phases
    def phase_boot(self):
        ph = "boot"
        self.B.hold_reset()                           # B stays silent until A has settled: B's boot is the SECOND boot
        t_a = self.A.reset()
        ha = self.A.wait(lambda o: o.get("evt") == "hello", 5.0)
        if not self.check(ph, ha is not None, "A: hello after reset (%s)" % ("%.2f s" % (ha[0] - t_a) if ha else "none")):
            return False
        self.fw = {"A": ha[1].get("fw", "")}
        self.mac["A"] = ha[1].get("mac", "")
        if not self.check(ph, self.A.wait_status(lambda o: True, 5.0) is not None, "A: mesh up (first dbg_status)"):
            return False
        if not self.fw["A"].endswith("-meshtest"):
            self.check(ph, False, "A runs fw=%s: not the meshtest build, refusing to continue" % self.fw["A"])
            return False
        time.sleep(1.0)
        self.mark_b = self.B.mark()
        self.t_boot_b = self.B.release()
        hb = self.B.wait(lambda o: o.get("evt") == "hello", 5.0, self.mark_b)
        if not self.check(ph, hb is not None, "B: hello after its boot (%s)" % ("%.2f s" % (hb[0] - self.t_boot_b) if hb else "none")):
            return False
        self.fw["B"] = hb[1].get("fw", "")
        self.mac["B"] = hb[1].get("mac", "")
        ok = all(v.endswith("-meshtest") for v in self.fw.values())
        self.check(ph, ok, "both images are the meshtest build: A fw=%s B fw=%s" % (self.fw["A"], self.fw["B"]))
        if not ok:
            return False                  # never drive a release image
        self.check(ph, self.mac["A"] and self.mac["A"] != self.mac["B"], "MACs: A=%s B=%s" % (self.mac["A"], self.mac["B"]))
        # set_id only once the mesh runs: the first dbg_status is printed by the mesh task, so it proves the radio is up (F3c 4). An id sent
        # during the bring-up used to reach NVS but not the engine (fixed in firmware F3c 1); the tool no longer depends on that timing.
        for name, bd, since in (("A", self.A, 0), ("B", self.B, self.mark_b)):
            if not self.check(ph, bd.wait_status(lambda o: True, 5.0, since) is not None, "%s: mesh up (first dbg_status) before set_id" % name):
                return False
        for name, bd, ident in (("A", self.A, ID_A), ("B", self.B, ID_B)):
            bd.send({"cmd": "set_id", "id": ident})
            r = bd.wait(lambda o: o.get("evt") == "id", 2.0)
            self.check(ph, r is not None and r[1].get("id") == ident, "%s: set_id %s" % (name, ident))
        return True

    def phase_discover(self):
        ph = "discover"
        # status lines carry the config and the mesh start time (t0) of each board
        sa = self.fresh_status(self.A, 4.0)
        sb = self.fresh_status(self.B, 4.0)
        if not self.check(ph, sa is not None and sb is not None, "dbg_status from both boards"):
            return False
        self.cfg = sa["cfg"]
        announce = self.cfg["announce"]
        self.info(ph, "config: %s  radio: ch=%s txp=%s cc=%s chans=%s..%s" % (
            json.dumps(self.cfg), sa["ch"], sa["txp"], sa["cc"], sa["schan"], sa["schan"] + sa["nchan"] - 1))
        # B's view: join event time is B's own ms since boot; t0 is when B's engine started
        jb = self.B.wait(lambda o: o.get("evt") == "dbg_join" and o.get("mac") == self.mac["A"], 3.0, self.mark_b)
        ja = self.A.wait(lambda o: o.get("evt") == "dbg_join" and o.get("mac") == self.mac["B"], 3.0, 0)
        # B only started talking after its boot, so A cannot have heard it earlier
        if self.check(ph, jb is not None, "B saw A join"):
            # B was reset after A was running, so A's announce reaches B within one announce period of B's start
            dt = jb[1]["t"] - sb["t0"]
            self.data["discover_b_ms"] = dt
            self.check(ph, dt <= 2 * announce, "B joined A %d ms after its mesh start (limit 2 x announce_ms = %d)" % (dt, 2 * announce))
        if self.check(ph, ja is not None, "A saw B join") and ja:
            dt = int(1000 * (ja[0] - self.t_boot_b)) - sb["t0"]
            self.data["discover_a_ms"] = dt
            self.check(ph, dt <= 2 * announce + 150, "A joined B %d ms after B's mesh start, host clock (limit 2 x announce_ms + 150 ms = %d)"
                       % (dt, 2 * announce + 150))
        sa, sb = self.both_status()
        pa, pb = peer(sa, self.mac["B"]), peer(sb, self.mac["A"])
        self.check(ph, pa and pa["id"] == ID_B and pb and pb["id"] == ID_A, "peer ids exchanged: A sees %s, B sees %s" % (
            pa and pa["id"], pb and pb["id"]))
        return True

    def burst(self, src, dst_mac, n, tag0, gap=0.05):
        """n dbg_send commands, `gap` s apart. Returns the number of acks that said ok."""
        oks = 0
        for i in range(n):
            m = src.mark()
            src.send({"cmd": "dbg_send", "dst": dst_mac, "len": 16, "tag": tag0 + i})
            r = src.wait(lambda o: o.get("evt") == "dbg_ack" and o.get("cmd") == "dbg_send", 1.0, m)
            oks += 1 if r and r[1].get("ok") else 0
            time.sleep(gap)
        return oks

    def phase_unicast(self):
        ph = "unicast"
        n = self.args.count
        for src, dst, sname, dname, dmac, smac in ((self.A, self.B, "A", "B", self.mac["B"], self.mac["A"]),
                                                   (self.B, self.A, "B", "A", self.mac["A"], self.mac["B"])):
            s0 = self.fresh_status(src)
            m0 = dst.mark()
            queued = self.burst(src, dmac, n, 1000)
            time.sleep(1.5)
            s1 = self.fresh_status(src)
            got = [o for _, o in dst.since(m0, "dbg_msg") if o.get("uni") and o.get("src") == smac]
            tags = sorted(o["tag"] for o in got)
            acked = s1["cnt"]["st_uni_ok"] - s0["cnt"]["st_uni_ok"]
            failed = s1["cnt"]["st_uni_fail"] - s0["cnt"]["st_uni_fail"]
            self.data["unicast_%s_%s" % (sname, dname)] = {"sent": n, "queued": queued, "received": len(got), "acked": acked, "failed": failed}
            self.check(ph, queued == n and len(got) == n and acked == n and failed == 0,
                       "%s->%s unicast: queued %d, received %d, MAC ACKs %d, MAC failures %d (of %d)" % (
                           sname, dname, queued, len(got), acked, failed, n))
            self.check(ph, tags == list(range(1000, 1000 + n)) or len(got) < n, "%s->%s payload tags arrive intact" % (sname, dname))
            if got:
                self.info(ph, "%s->%s rssi at receiver: %s" % (sname, dname, stats([o["rssi"] for o in got])))
        return True

    def phase_broadcast(self):
        ph = "broadcast"
        n = self.args.count
        for src, dst, sname, dname, smac in ((self.A, self.B, "A", "B", self.mac["A"]), (self.B, self.A, "B", "A", self.mac["B"])):
            m0 = dst.mark()
            s0 = self.fresh_status(src)
            queued = self.burst(src, "bcast", n, 5000)
            time.sleep(1.5)
            s1 = self.fresh_status(src)
            got = [o for _, o in dst.since(m0, "dbg_msg") if not o.get("uni") and o.get("src") == smac]
            self.data["broadcast_%s_%s" % (sname, dname)] = {"sent": n, "queued": queued, "received": len(got),
                                                             "status_ok": s1["cnt"]["st_bc_ok"] - s0["cnt"]["st_bc_ok"]}
            self.check(ph, queued == n and len(got) >= int(0.9 * n),
                       "%s->%s broadcast: queued %d, received %d of %d (broadcast has no MAC ACK; >= 90 %% expected at 1 m)"
                       % (sname, dname, queued, len(got), n))
        return True

    def phase_window(self):
        ph = "window"
        secs = self.args.window
        hz = self.cfg["state_hz"]
        for b in (self.A, self.B):
            b.send({"cmd": "dbg_state", "len": 32})
            b.wait(lambda o: o.get("evt") == "dbg_ack" and o.get("cmd") == "dbg_state", 1.0, b.mark())
        time.sleep(2.0)
        ma, mb = self.A.mark(), self.B.mark()
        sa0, sb0 = self.both_status()
        time.sleep(secs)
        sa1, sb1 = self.both_status()
        self.A.send({"cmd": "dbg_state", "len": 0})
        self.B.send({"cmd": "dbg_state", "len": 0})
        for name, s0, s1, other, board, mark in (("A", sa0, sa1, self.mac["B"], self.A, ma), ("B", sb0, sb1, self.mac["A"], self.B, mb)):
            p0, p1 = peer(s0, other), peer(s1, other)
            if not self.check(ph, p0 and p1, "%s still sees its peer through the window" % name):
                continue
            dt = s1["up_ms"] - s0["up_ms"]
            got = rate_hz(p0, p1, "state_rx", dt)
            tx = rate_hz({"v": s0["cnt"]["tx_state"]}, {"v": s1["cnt"]["tx_state"]}, "v", dt)
            lost = loss_pct(p0, p1)
            rssis = [peer(o, other)["rssi"] for _, o in board.since(mark, "dbg_status") if peer(o, other)]
            self.data["window_%s" % name] = {"seconds": dt / 1000.0, "state_rx_hz": round(got, 2), "state_tx_hz": round(tx, 2),
                                             "configured_hz": hz, "loss_pct": round(lost, 2), "rssi": stats(rssis),
                                             "resyncs": p1["resync"] - p0["resync"], "rx_seq_dup": p1["dup"] - p0["dup"]}
            self.check(ph, abs(got - hz) <= 0.1 * hz,
                       "%s receives state at %.2f Hz over %.1f s (configured %d Hz, +-10 %%); the peer sent %.2f Hz" % (
                           name, got, dt / 1000.0, hz, tx))
            self.info(ph, "%s: RSSI (about 1 m): %s dBm   loss over the window: %.2f %% (lost %d, received %d)   resyncs %d" % (
                name, stats(rssis), lost, p1["lost"] - p0["lost"], p1["stream"] - p0["stream"], p1["resync"] - p0["resync"]))
            self.check(ph, lost <= 5.0, "%s: loss %.2f %% <= 5 %%" % (name, lost))
        return True

    def phase_leave(self):
        ph = "leave"
        timeout, announce = self.cfg["timeout"], self.cfg["announce"]
        ma, mb = self.A.mark(), self.B.mark()
        # B is held in reset (EN low): a plain reset takes only about half a second, which is SHORTER than
        # peer_timeout_ms, so A would see a sender restart (seq resync), not a leave.
        self.B.hold_reset()
        t_off = time.monotonic()
        la = self.A.wait(lambda o: o.get("evt") == "dbg_leave" and o.get("mac") == self.mac["B"], timeout / 1000.0 + 4.0, ma)
        if not self.check(ph, la is not None, "A reported B leaving"):
            self.B.release()
            return False
        dt = la[0] - t_off
        silent = la[1]["silent_ms"]
        self.data["leave"] = {"host_ms_after_B_off": round(1000 * dt), "silent_ms": silent, "timeout_ms": timeout}
        self.check(ph, timeout < silent <= timeout + 100,
                   "A's own silence counter at the leave event: %d ms (peer_timeout_ms %d: leaves only after MORE than that, + <= 100 ms)"
                   % (silent, timeout))
        self.check(ph, timeout - announce - 100 <= 1000 * dt <= timeout + 100 + 200,
                   "leave %.0f ms after B was switched off, host clock (expected %d..%d: peer_timeout_ms minus up to one "
                   "announce period, since B's last frame was sent up to announce_ms before)"
                   % (1000 * dt, timeout - announce, timeout))
        self.mark_b = self.B.mark()
        t_boot = self.B.release()
        ja = self.A.wait(lambda o: o.get("evt") == "dbg_join" and o.get("mac") == self.mac["B"], 6.0, ma)
        if self.check(ph, ja is not None, "A reported B joining again"):
            self.data["leave"]["rejoin_host_ms_after_boot"] = round(1000 * (ja[0] - t_boot))
            self.info(ph, "re-join %.0f ms after B's boot (its boot + radio bring-up + first announce)" % (1000 * (ja[0] - t_boot)))
        hb = self.B.wait(lambda o: o.get("evt") == "hello", 3.0, self.mark_b)
        self.check(ph, hb is not None, "B booted again (hello)")
        # B's id persisted in NVS: A must see MT_B again
        sa = self.A.wait_status(lambda o: (peer(o, self.mac["B"]) or {}).get("id") == ID_B, 4.0, self.A.mark())
        self.check(ph, sa is not None, "A sees B's id %s after the re-join (NVS id survived the reset)" % ID_B)
        return True

    def set_radio(self, board, **kw):
        m = board.mark()
        board.send(dict(cmd="dbg_radio", **kw))
        r = board.wait(lambda o: o.get("evt") == "dbg_ack" and o.get("cmd") == "dbg_radio", 1.0, m)
        return r is not None and r[1].get("ok")

    def phase_channel(self):
        ph = "channel"
        # leave/rejoin of a moved board proves the channel really changed: a board on another channel is not heard
        for ch in (13, 1):
            ma, mb = self.A.mark(), self.B.mark()
            self.check(ph, self.set_radio(self.A, ch=ch), "A: dbg_radio ch=%d accepted" % ch)
            la = self.B.wait(lambda o: o.get("evt") == "dbg_leave" and o.get("mac") == self.mac["A"],
                             self.cfg["timeout"] / 1000.0 + 3.0, mb)
            self.check(ph, la is not None, "only A on channel %d: B stops hearing A (leave event)" % ch)
            self.check(ph, self.set_radio(self.B, ch=ch), "B: dbg_radio ch=%d accepted" % ch)
            ok = self.wait_peers(8.0, True)
            sa, sb = self.both_status()
            self.check(ph, ok, "both on channel %d: peers see each other again" % ch)
            self.check(ph, sa and sb and sa["ch"] == ch and sb["ch"] == ch,
                       "channel read back by esp_wifi_get_channel: A=%s B=%s (country %s, allowed %s..%s)" % (
                           sa and sa["ch"], sb and sb["ch"], sa and sa["cc"], sa and sa["schan"], sa and sa["schan"] + sa["nchan"] - 1))
            # traffic works on this channel
            m0 = self.B.mark()
            q = self.burst(self.A, self.mac["B"], 10, 7000 + ch * 10)
            time.sleep(1.0)
            got = [o for _, o in self.B.since(m0, "dbg_msg") if o.get("uni")]
            self.check(ph, q == 10 and len(got) == 10, "channel %d: 10 of 10 unicast frames A->B (got %d)" % (ch, len(got)))
        return True

    def phase_power(self):
        ph = "power"
        sa, sb = self.both_status()
        default = sa["txp"]
        other = 60 if default != 60 else 44
        self.info(ph, "default TX power read back (0.25 dBm units, quantised by the driver): A=%s B=%s" % (sa["txp"], sb["txp"]))
        rows = []
        for label, txp in (("default", None), ("other", other)):
            if txp is not None:
                self.check(ph, self.set_radio(self.A, txp=txp) and self.set_radio(self.B, txp=txp), "dbg_radio txp=%d accepted" % txp)
                time.sleep(1.5)
            sa, sb = self.both_status()
            ma, mb = self.A.mark(), self.B.mark()
            for b in (self.A, self.B):
                b.send({"cmd": "dbg_state", "len": 32})
            time.sleep(self.args.power_secs)
            ra = [peer(o, self.mac["B"])["rssi"] for _, o in self.A.since(ma, "dbg_status") if peer(o, self.mac["B"])]
            rb = [peer(o, self.mac["A"])["rssi"] for _, o in self.B.since(mb, "dbg_status") if peer(o, self.mac["A"])]
            rows.append((label, sa["txp"], stats(ra), stats(rb)))
            self.info(ph, "%s: txp read back A=%s B=%s   RSSI at A %s   RSSI at B %s" % (label, sa["txp"], sb["txp"], stats(ra), stats(rb)))
        for b in (self.A, self.B):
            b.send({"cmd": "dbg_state", "len": 0})
        self.data["power"] = rows
        self.check(ph, rows[0][1] != rows[1][1], "TX power read back differs between the two settings (%s vs %s)" % (rows[0][1], rows[1][1]))
        # back to the default for the rest of the run
        self.set_radio(self.A, txp=default)
        self.set_radio(self.B, txp=default)
        return True

    def phase_soak(self):
        ph = "soak"
        secs = self.args.soak
        for b in (self.A, self.B):
            b.send({"cmd": "dbg_state", "len": 32})
        time.sleep(2.0)
        sa0, sb0 = self.both_status()
        ma, mb = self.A.mark(), self.B.mark()
        end = time.monotonic() + secs
        i = 0
        while time.monotonic() < end:
            self.A.send({"cmd": "dbg_send", "dst": self.mac["B"], "len": 64, "tag": 90000 + i})   # a little unicast traffic too
            i += 1
            time.sleep(1.0)
        sa1, sb1 = self.both_status()
        for name, b, s0, mk in (("A", self.A, sa0, ma), ("B", self.B, sb0, mb)):
            sts = [o for _, o in b.since(mk, "dbg_status")]
            ups = [o["up_ms"] for o in sts]
            mono = all(y > x for x, y in zip(ups, ups[1:]))
            hellos = b.since(mk, "hello")
            heaps = [o["heap_min"] for o in sts]
            s1 = sts[-1] if sts else s0
            self.data["soak_%s" % name] = {"seconds": secs, "statuses": len(sts), "uptime_first": ups[0] if ups else None,
                                           "uptime_last": ups[-1] if ups else None, "heap_free_last": s1["heap"],
                                           "heap_min_first": heaps[0] if heaps else None, "heap_min_last": heaps[-1] if heaps else None,
                                           "stk_mesh": s1["stk_mesh"], "stk_wr": s1["stk_wr"], "gap_max": s1["glue"]["gap_max"],
                                           "rx_q_drops": s1["glue"]["rx_q_drops"], "txs_q_drops": s1["glue"]["txs_q_drops"],
                                           "cmd_q_drops": s1["glue"]["cmd_q_drops"],
                                           "out_drops": s1["glue"]["out_drops"], "send_fail": s1["glue"]["send_fail"]}
            self.check(ph, len(sts) >= 0.9 * secs and mono and not hellos,
                       "%s: %d status lines in %d s, uptime grows monotonically (%s -> %s ms), no reboot (hello events: %d)" % (
                           name, len(sts), secs, ups[0] if ups else None, ups[-1] if ups else None, len(hellos)))
            if heaps:
                self.check(ph, heaps[-1] >= heaps[0] - 512, "%s: minimum free heap stable: %d -> %d bytes (free now %d)" % (
                    name, heaps[0], heaps[-1], s1["heap"]))
            # a send status must never be lost (its own queue, F2b 1b); a reclaimed marker is the engine's recovery from a dead callback
            self.check(ph, s1["glue"]["txs_q_drops"] == 0, "%s: no send status was dropped (txs_q_drops %s; engine reclaims tx_status_lost %s)" % (
                name, s1["glue"]["txs_q_drops"], s1["cnt"].get("st_lost")))
            self.info(ph, "%s: mesh task stack: at least %d bytes were always free (high-water mark), dbg writer %s, longest tick gap %s ms, "
                          "rx_q_drops %s, txs_q_drops %s, cmd_q_drops %s, out_drops %s, radio send failures %s" % (
                              name, s1["stk_mesh"], s1["stk_wr"], s1["glue"]["gap_max"], s1["glue"]["rx_q_drops"],
                              s1["glue"]["txs_q_drops"], s1["glue"]["cmd_q_drops"], s1["glue"]["out_drops"], s1["glue"]["send_fail"]))
        for b in (self.A, self.B):
            b.send({"cmd": "dbg_state", "len": 0})
        return True

    def run(self, only):
        funcs = [("boot", self.phase_boot), ("discover", self.phase_discover), ("unicast", self.phase_unicast),
                 ("broadcast", self.phase_broadcast), ("window", self.phase_window), ("leave", self.phase_leave),
                 ("channel", self.phase_channel), ("power", self.phase_power), ("soak", self.phase_soak)]
        for name, fn in funcs:
            if only and name not in only and name not in ("boot", "discover"):
                continue                  # boot and discover set up what every other phase needs
            try:
                if fn() is False:
                    self.check(name, False, "phase stopped: the following phases need it")
                    break
            except Exception as e:        # a missing line (None) is a measurement failure, not a crash
                self.check(name, False, "phase aborted: %s: %s" % (type(e).__name__, e))
                break
        fails = [r for r in self.rows if not r[1]]
        print("\n%d checks, %d failed" % (len(self.rows), len(fails)))
        for b in (self.A, self.B):
            if b.stray:
                print("note: %s printed %d non-JSON lines (ROM banner after a reset is normal): first %r" % (b.name, len(b.stray), b.stray[0][:60]))
        return 0 if not fails else 1


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", action="append", required=True, help="exactly two, board A then board B")
    ap.add_argument("--window", type=int, default=60, help="seconds for the state-rate / RSSI / loss window")
    ap.add_argument("--soak", type=int, default=600, help="seconds for the soak")
    ap.add_argument("--power-secs", type=int, default=20, help="seconds of RSSI sampling per TX power setting")
    ap.add_argument("--count", type=int, default=50, help="frames per direction in the unicast / broadcast phases")
    ap.add_argument("--only", help="comma list of phases (boot and discover always run): " + ",".join(PHASES))
    ap.add_argument("--json", help="write the measurements here")
    a = ap.parse_args()
    if len(a.port) != 2 or a.port[0] == a.port[1]:
        ap.error("give two different --port values")
    only = set(a.only.split(",")) if a.only else None
    if only and not only <= set(PHASES):
        ap.error("unknown phase in --only")
    import serial
    boards = []
    for name, port in zip("AB", a.port):
        s = serial.Serial()
        s.port, s.baudrate, s.timeout = port, 115200, 0.05
        s.dtr = False
        s.rts = False
        s.open()
        boards.append(Board(name, s))
    t = MeshTest(boards[0], boards[1], a)
    try:
        code = t.run(only)
    finally:
        for b in boards:
            b.close()
    if a.json:
        with open(a.json, "w") as fh:
            json.dump({"checks": [{"phase": p, "ok": ok, "text": x} for p, ok, x in t.rows], "data": t.data}, fh, indent=1)
    return code


if __name__ == "__main__":
    sys.exit(main())
