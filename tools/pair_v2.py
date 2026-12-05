#!/usr/bin/env python3
"""Two-board UART v2 acceptance (F3b section 2) on the RELEASE image: drives board A and board B at the same time.

  pair_v2.py --port A_PORT --port B_PORT [--only discover,unicast,...] [--window 60] [--json out.json]
  pair_v2.py --port B_PORT --only feed --to PAIR_A --seconds 60      # B alone: state + unicast traffic while A takes an OTA
  pair_v2.py --port A_PORT --port B_PORT --only recover               # after an OTA error/abort on A: the mesh must be back

Only UART v2 commands and events of the contract are used (no test build, no dbg_*), so what is measured is what the Pi
sees. Every received byte is checked (Stream of smoke_v2.py: one JSON object per line, at most 512 bytes, banner after a reset
only). There is no default port, on purpose: boards on the laptop's USB only, never a Pi/drone harness.

Phases (in this order when --only is not given): boot, discover, unicast, broadcast, sizes, state, gate, staleness, channel,
power, silent, reset, dupid, idchange. Boards get the ids PAIR_A / PAIR_B (set_id, NVS); the config is restored at the end.
Latencies are host-side: from the end of the written `send` line to the end of the received `sent` / `rx` line.
Exit code 0 = every check passed.
"""
import argparse
import json
import statistics
import sys
import time

import serial

from smoke_v2 import DEFAULTS, MAC, RX_FIELDS, Stream

ID_A, ID_B, ID_C = "PAIR_A", "PAIR_B", "PAIR_C"
PHASES = ["boot", "discover", "unicast", "broadcast", "sizes", "state", "gate", "staleness", "channel", "power", "silent",
          "reset", "dupid", "idchange"]
SPECIAL = ["feed", "recover"]
SENT_FIELDS = ("evt", "rid", "seq", "ok", "reason")


def uint(value):
    return type(value) is int and value >= 0


def stats(values):
    """min / median / mean / p95 / max of a list of numbers (None when empty)."""
    if not values:
        return None
    s = sorted(values)
    return dict(n=len(s), min=round(s[0], 1), median=round(statistics.median(s), 1), mean=round(statistics.mean(s), 1),
                p95=round(s[min(len(s) - 1, int(0.95 * len(s)))], 1), max=round(s[-1], 1))


def text_of(data):
    return json.dumps(data, separators=(",", ":"), ensure_ascii=False, allow_nan=False)


class Board:
    """One serial port: reset lines, the checked line stream, and `send`-style writes with a host timestamp."""

    def __init__(self, name, ser, clock, log):
        self.name, self.ser, self.clock = name, ser, clock
        self.log = lambda text: log("[%s] %s" % (name, text))
        self.stream = Stream(self.log)
        self.rid = 1000 if name == "A" else 5000
        self.id = None
        self.mac = None
        self.hellos = 0                              # resets this run caused
        self.hello_base = 0

    @property
    def messages(self):
        return self.stream.messages

    def pump(self):
        chunk = self.ser.read(4096)
        if chunk:
            self.stream.feed(chunk, self.clock())

    def write(self, obj):
        raw = (text_of(obj) + "\n").encode("utf-8")
        self.log("-> " + raw.decode("utf-8").strip())
        self.ser.write(raw)
        self.ser.flush()
        return self.clock()

    def command(self, obj):
        """Write a command with a fresh rid; returns (rid, time the line was fully written)."""
        self.rid += 1
        return self.rid, self.write(dict(obj, rid=self.rid))

    def reset_assert(self):
        self.ser.dtr = False
        self.ser.rts = True

    def reset_release(self):
        self.ser.rts = False
        self.stream.reset_at = self.clock()
        return self.stream.reset_at


class Suite:
    def __init__(self, a, b, args, clock=time.monotonic, sleep=time.sleep, log=print):
        self.a, self.b, self.args, self.clock, self.sleep, self.log = a, b, args, clock, sleep, log
        self.boards = [x for x in (a, b) if x is not None]
        self.checks = self.failures = 0
        self.m = {}                                  # the measurements, written to --json
        self.last_peers = []

    # ------------------------------------------------------------------------------------------ plumbing
    def check(self, ok, what, detail=None):
        self.checks += 1
        if not ok:
            self.failures += 1
        self.log(("PASS " if ok else "FAIL ") + what + (" [%s]" % (detail,) if detail is not None else ""))
        return ok

    def pump(self):
        for board in self.boards:
            board.pump()

    def wait(self, pred, timeout):
        """Pump every port until pred() is truthy (returned) or `timeout` seconds pass (None)."""
        deadline = self.clock() + timeout
        while True:
            self.pump()
            found = pred()
            if found:
                return found
            if self.clock() >= deadline:
                return None
            self.sleep(0.002)

    def run_for(self, seconds):
        self.wait(lambda: False, seconds)

    @staticmethod
    def find(board, start, evt, **match):
        for msg in board.messages[start:]:
            o = msg.obj
            if o.get("evt") == evt and all(o.get(k) == v for k, v in match.items()):
                return msg
        return None

    @staticmethod
    def findall(board, start, evt, **match):
        return [m for m in board.messages[start:]
                if m.obj.get("evt") == evt and all(m.obj.get(k) == v for k, v in match.items())]

    def request(self, board, obj, evt, timeout=0.6):
        """(message, seconds from the end of the written line to the end of the reply line) or (None, None)."""
        start = len(board.messages)
        rid, t_end = board.command(obj)
        msg = self.wait(lambda: self.find(board, start, evt, rid=rid), timeout)
        return (msg, msg.at - t_end) if msg else (None, None)

    def reply(self, board, obj, evt, limit=0.2):
        msg, dt = self.request(board, obj, evt, max(0.6, limit + 0.1))
        self.check(msg is not None, "%s: %s -> %s" % (board.name, obj["cmd"], evt), msg.obj if msg else None)
        if msg is not None:
            self.check(dt <= limit, "%s: %s reply within %.0f ms" % (board.name, obj["cmd"], limit * 1000), round(dt * 1000, 1))
        return msg.obj if msg else {}

    def status(self, board):
        return self.reply(board, {"cmd": "status"}, "status")

    def config(self, board, **values):
        result = self.reply(board, dict(cmd="mesh_config", **values), "mesh_config")
        return result

    def peers(self, board):
        """The `peers` table of one board as {id: state} (all numbered parts of one reply), or None if incomplete."""
        start = len(board.messages)
        rid, _ = board.command({"cmd": "peers"})
        self.wait(lambda: any(m.obj.get("evt") == "peers" and m.obj.get("rid") == rid and m.obj.get("part") == m.obj.get("parts")
                              for m in board.messages[start:]), 0.8)
        lines = [m.obj for m in board.messages[start:] if m.obj.get("evt") == "peers" and m.obj.get("rid") == rid]
        parts = sorted(o.get("part") for o in lines)
        ok = bool(lines) and parts == list(range(1, len(lines) + 1)) and all(o.get("parts") == len(lines) for o in lines)
        if not ok:
            self.check(False, "%s: peers reply is a complete set of numbered parts" % board.name, parts)
            return None
        self.last_peers = [p for o in sorted(lines, key=lambda o: o["part"]) for p in o["peers"]]
        return {p["id"]: p["state"] for p in self.last_peers}

    def reset_board(self, board, wait_hello=True):
        """EN pulse through RTS; returns (time EN was released, time of `hello` or None)."""
        start = len(board.messages)
        board.reset_assert()
        self.run_for(0.1)
        t0 = board.reset_release()
        board.hellos += 1
        if not wait_hello:
            return t0, None
        hello = self.wait(lambda: self.find(board, start, "hello"), 3.5)
        self.check(hello is not None, "%s: hello after reset" % board.name)
        return t0, (hello.at if hello else None)

    # ------------------------------------------------------------------------------------------ one message exchange
    def exchange(self, src, dst, to, items, label, expect_ok=True):
        """Send each of `items` (data objects) src -> `to` ("*" or dst.id). Checks `sent` and the remote `rx`, field by field.
        Returns the list of per-message results; latencies are in ms."""
        results = []
        for n, data in enumerate(items):
            d0 = len(dst.messages)
            text = text_of(data)
            retries, deadline = 0, self.clock() + 2.0
            while True:
                # contract 8.1: a broadcast may answer queue_full while the board's own frame awaits its status; the Pi retries
                s0 = len(src.messages)
                rid, t_end = src.command({"cmd": "send", "to": to, "data": data})
                sent = self.wait(lambda: self.find(src, s0, "sent", rid=rid), 0.8)
                if not (sent and sent.obj.get("reason") == "queue_full" and expect_ok and self.clock() < deadline):
                    break
                retries += 1
                self.wait(lambda: False, 0.05)
            fin = 0.6 if expect_ok else 0.4
            rx = self.wait(lambda: next((m for m in dst.messages[d0:] if m.obj.get("evt") == "rx" and m.obj.get("from") == src.id
                                         and m.obj.get("data") == data), None), fin) if expect_ok else None
            res = dict(n=n, queue_full_retries=retries, sent=sent.obj if sent else None, sent_ms=(sent.at - t_end) * 1000 if sent else None,
                       rx_ms=(rx.at - t_end) * 1000 if rx else None, problems=[])
            if sent is None:
                res["problems"].append("no sent")
            else:
                o = sent.obj
                if set(o) != set(SENT_FIELDS):
                    res["problems"].append("sent fields %r" % list(o))
                if expect_ok and not (o.get("ok") is True and o.get("reason") is None and uint(o.get("seq"))):
                    res["problems"].append("sent %r" % o)
            if expect_ok and sent is not None and sent.obj.get("ok") is True:
                if rx is None:
                    res["problems"].append("sent ok but no rx at %s" % dst.name)
                else:
                    o = rx.obj
                    if list(o) != RX_FIELDS:
                        res["problems"].append("rx fields %r" % list(o))
                    if o.get("to") != ("*" if to == "*" else dst.id):
                        res["problems"].append("rx.to %r" % o.get("to"))
                    if o.get("mac") != src.mac:
                        res["problems"].append("rx.mac %r" % o.get("mac"))
                    if not (type(o.get("rssi")) is int and -127 <= o["rssi"] <= 0) or not uint(o.get("seq")):
                        res["problems"].append("rx rssi/seq %r/%r" % (o.get("rssi"), o.get("seq")))
                    if b'"data":' + text.encode("utf-8") + b"}" not in rx.raw:
                        res["problems"].append("data not forwarded as written")
                    res["rssi"] = o.get("rssi")
            if not expect_ok:
                self.wait(lambda: False, 0.4)
                if any(m.obj.get("evt") == "rx" and m.obj.get("from") == src.id for m in dst.messages[d0:]):
                    res["problems"].append("rx at %s for a rejected send" % dst.name)
            if res["problems"]:
                self.log("PROBLEM %s %s #%d: %s" % (label, src.name, n, "; ".join(res["problems"])))
            results.append(res)
            self.wait(lambda: False, self.args.gap)
        return results

    def summarize(self, key, results, label):
        bad = [r for r in results if r["problems"]]
        sent_ms = [r["sent_ms"] for r in results if r["sent_ms"] is not None]
        rx_ms = [r["rx_ms"] for r in results if r["rx_ms"] is not None]
        fails = [r for r in results if r["sent"] and r["sent"].get("ok") is False]
        self.m[key] = dict(count=len(results), problems=len(bad), tx_fail=len(fails),
                           queue_full_retries=sum(r["queue_full_retries"] for r in results), sent_ms=stats(sent_ms), rx_ms=stats(rx_ms),
                           rssi=stats([r["rssi"] for r in results if "rssi" in r]))
        self.log("MEASURE %s: %s" % (key, json.dumps(self.m[key])))
        self.check(not bad, "%s: all %d messages sent ok, received intact" % (label, len(results)),
                   None if not bad else "%d with problems, first: %s" % (len(bad), bad[0]["problems"]))
        self.check(not fails, "%s: no tx_fail against a reachable peer" % label, len(fails))
        if sent_ms:
            self.check(max(sent_ms) <= 100.0, "%s: `sent` within 100 ms of the send line (contract 6), host side" % label,
                       round(max(sent_ms), 1))

    def link_check(self, label, count=5):
        """A short two-way unicast exchange: the mesh works between the two boards right now."""
        ok = True
        for src, dst in ((self.a, self.b), (self.b, self.a)):
            res = self.exchange(src, dst, dst.id, [{"chk": label, "i": i} for i in range(count)], label)
            ok = ok and not any(r["problems"] for r in res)
        self.check(ok, "%s: unicast works both ways" % label)
        return ok

    # ------------------------------------------------------------------------------------------ phases
    def boot(self):
        """Reset both boards (hello timing), distinct ids, identity fields, both ports free of stray output."""
        for board, ident in ((self.a, ID_A), (self.b, ID_B)):
            t0, t_hello = self.reset_board(board)
            if t_hello is not None:
                self.m.setdefault("hello_s", {})[board.name] = round(t_hello - t0, 3)
                self.check(t_hello - t0 <= 3.0, "%s: hello within 3 s of the reset" % board.name, round(t_hello - t0, 3))
            info = self.reply(board, {"cmd": "info"}, "info", 0.5)
            self.check(info.get("proto") == 2 and info.get("caps") == ["ota", "mesh"], "%s: proto 2, caps [ota,mesh]" % board.name,
                       (info.get("proto"), info.get("caps")))
            self.check(MAC.fullmatch(str(info.get("mac"))) is not None, "%s: valid MAC" % board.name, info.get("mac"))
            board.mac = info.get("mac")
            self.log("INFO board %s mac %s fw %s partition %s" % (board.name, board.mac, info.get("fw"), info.get("partition")))
            if info.get("id") != ident:
                self.reply(board, {"cmd": "set_id", "id": ident}, "id", 0.5)
            board.id = ident
            self.config(board, **DEFAULTS)
        self.check(self.a.mac != self.b.mac, "the two boards have different MACs", (self.a.mac, self.b.mac))

    def discover(self):
        """Both boards restart, B 0.3 s after A (the second one starts): each must report the other `joined` within
        2 x announce_ms of B's start (EN released)."""
        times_a, times_b = [], []
        for trial in range(self.args.trials):
            self.reset_board(self.a, wait_hello=False)
            self.run_for(0.3)
            ma, mb = len(self.a.messages), len(self.b.messages)
            self.b.reset_assert()
            self.run_for(0.1)
            t0 = self.b.reset_release()
            self.b.hellos += 1
            ja = self.wait(lambda: self.find(self.a, ma, "peer", **{"from": ID_B, "state": "joined"}), 4.0)
            jb = self.wait(lambda: self.find(self.b, mb, "peer", **{"from": ID_A, "state": "joined"}), 4.0)
            ja = ja or self.find(self.a, ma, "peer", **{"from": ID_B, "state": "joined"})
            if ja:
                times_a.append((ja.at - t0) * 1000)
            if jb:
                times_b.append((jb.at - t0) * 1000)
            self.check(ja is not None and jb is not None, "trial %d: both boards report the other joined" % (trial + 1),
                       (ja and round((ja.at - t0) * 1000), jb and round((jb.at - t0) * 1000)))
            if ja:
                self.check(ja.obj.get("mac") == self.b.mac, "A's joined event carries B's MAC", ja.obj.get("mac"))
            self.run_for(1.5)
        self.m["discover_ms"] = dict(a_sees_b=stats(times_a), b_sees_a=stats(times_b))
        self.log("MEASURE discover (ms after B's EN release): " + json.dumps(self.m["discover_ms"]))
        worst = max(times_a + times_b) if times_a + times_b else None
        self.check(worst is not None and worst <= 2000, "discovery within 2 x announce_ms (2000 ms) after the second board starts",
                   worst and round(worst))
        for board in (self.a, self.b):
            table = self.peers(board)
            other = ID_B if board is self.a else ID_A
            self.check(table is not None and table.get(other) == "active", "%s: peers lists %s active" % (board.name, other), table)

    def unicast(self):
        for src, dst in ((self.a, self.b), (self.b, self.a)):
            items = [{"u": src.name, "i": i, "t": "ä€\\\"/ " + "x" * (i % 30)} for i in range(self.args.count)]
            self.summarize("unicast_%s_to_%s" % (src.name, dst.name),
                           self.exchange(src, dst, dst.id, items, "unicast"), "unicast %s->%s" % (src.name, dst.name))
        for board in (self.a, self.b):
            st = self.status(board)
            self.m.setdefault("status_after_unicast", {})[board.name] = st
            self.check(st.get("tx_fail") == 0 and st.get("uart_drops") == 0, "%s: status tx_fail 0, uart_drops 0" % board.name,
                       (st.get("tx_fail"), st.get("uart_drops")))

    def broadcast(self):
        for src, dst in ((self.a, self.b), (self.b, self.a)):
            items = [{"b": src.name, "i": i, "n": [1, 2.5, -3e2, True, None, {"k": []}]} for i in range(self.args.count)]
            s0 = len(src.messages)
            res = self.exchange(src, dst, "*", items, "broadcast")
            self.summarize("broadcast_%s" % src.name, res, "broadcast from %s" % src.name)
            self.check(not any(m.obj.get("evt") == "rx" and m.obj.get("from") == src.id for m in src.messages[s0:]),
                       "%s does not receive its own broadcast" % src.name)

    def sizes(self):
        d180 = {"v": "x" * 172}
        d181 = {"v": "x" * 173}
        self.check(len(text_of(d180)) == 180 and len(text_of(d181)) == 181, "test data are 180 and 181 bytes")
        for src, dst in ((self.a, self.b), (self.b, self.a)):
            for to in (dst.id, "*"):
                self.summarize("size180_%s_%s" % (src.name, "uni" if to != "*" else "bcast"),
                               self.exchange(src, dst, to, [d180] * 5, "180B"), "180-byte data %s->%s %s" % (src.name, dst.name, to))
                res = self.exchange(src, dst, to, [d181] * 3, "181B", expect_ok=False)
                self.check(all(r["sent"] and r["sent"].get("ok") is False and r["sent"].get("reason") == "too_big"
                               and not r["problems"] for r in res),
                           "181-byte data rejected too_big, nothing reaches %s (%s)" % (dst.name, to))

    def state_window(self, seconds, label, only_from=None, rx_hz=None):
        """Both boards set_state at 10 Hz; each receiver's peer_state stream from the other is measured.
        rx_hz: the receiver's own state_hz per board name (the gate); the senders broadcast at the default 5 Hz."""
        a, b = self.a, self.b
        rx_hz = dict({"A": self.args.state_hz, "B": self.args.state_hz}, **(rx_hz or {}))
        self.last_set = {}
        self.windows = getattr(self, "windows", 0) + 1                  # tags this window's states: a leftover of the previous one is ignored
        snaps0 = {x.name: self.status(x) for x in (a, b)}
        marks = {x.name: len(x.messages) for x in (a, b)}
        counters = {"A": 0, "B": 0}
        sent_n = {"A": [], "B": []}
        t0 = self.clock()
        next_set = {"A": t0, "B": t0}
        while self.clock() - t0 < seconds:
            self.pump()
            for x in (a, b):
                if only_from and x.name not in only_from:
                    continue
                if self.clock() >= next_set[x.name]:
                    counters[x.name] += 1
                    x.write({"cmd": "set_state", "data": {"n": counters[x.name], "s": x.name, "w": self.windows, "pad": "p" * 100}})
                    sent_n[x.name].append((self.clock(), counters[x.name]))
                    self.last_set[x.name] = self.clock()
                    next_set[x.name] += 0.1
            self.sleep(0.002)
        t1 = self.clock()
        snaps1 = {x.name: self.status(x) for x in (a, b)}
        out = {}
        for rx_board, tx_board in ((b, a), (a, b)):
            if only_from and tx_board.name not in only_from:
                continue
            ev = [m for m in rx_board.messages[marks[rx_board.name]:]
                  if m.obj.get("evt") == "peer_state" and m.obj.get("from") == tx_board.id and m.at <= t1
                  and isinstance(m.obj.get("data"), dict) and m.obj["data"].get("w") == self.windows]
            ns = [m.obj.get("data", {}).get("n") for m in ev]
            intervals = [(y.at - x.at) * 1000 for x, y in zip(ev, ev[1:])]
            lags = []
            for m in ev:
                latest = max([n for t, n in sent_n[tx_board.name] if t <= m.at] or [0])
                lags.append(latest - m.obj.get("data", {}).get("n", 0))
            bad_fields = [m.obj for m in ev if not (m.obj.get("mac") == tx_board.mac and type(m.obj.get("rssi")) is int
                                                    and uint(m.obj.get("age_ms")) and isinstance(m.obj.get("data"), dict))]
            d_tx = snaps1[tx_board.name]["tx_ok"] - snaps0[tx_board.name]["tx_ok"]
            d_rx = snaps1[rx_board.name]["rx"] - snaps0[rx_board.name]["rx"]
            key = "%s_%s_to_%s" % (label, tx_board.name, rx_board.name)
            out[key] = dict(seconds=round(t1 - t0, 1), count=len(ev), rate_hz=round(len(ev) / (t1 - t0), 2),
                            interval_ms=stats(intervals), rssi=stats([m.obj["rssi"] for m in ev if type(m.obj.get("rssi")) is int]),
                            age_ms=stats([m.obj["age_ms"] for m in ev if uint(m.obj.get("age_ms"))]),
                            lag_updates=stats(lags), sender_tx_ok_delta=d_tx, receiver_rx_delta=d_rx,
                            frame_loss_pct=round(100.0 * (1 - d_rx / d_tx), 2) if d_tx > 0 else None,
                            uart_drops_delta=snaps1[rx_board.name]["uart_drops"] - snaps0[rx_board.name]["uart_drops"],
                            tx_fail_delta=snaps1[tx_board.name]["tx_fail"] - snaps0[tx_board.name]["tx_fail"])
            self.log("MEASURE %s: %s" % (key, json.dumps(out[key])))
            want = min(self.args.state_hz, rx_hz[rx_board.name])        # the sender's rate and the receiver's gate
            self.check(len(ev) > 0 and not bad_fields, "%s: peer_state events well formed" % key, bad_fields[:1] or None)
            self.check(all(y > x for x, y in zip(ns, ns[1:])), "%s: newest wins, the held state never goes back in time" % key)
            self.check(len(ev) <= want * (t1 - t0) + 2, "%s: at most the receiver's state_hz (%d) per peer" % (key, rx_hz[rx_board.name]), len(ev))
            self.check(len(ev) >= 0.8 * want * (t1 - t0), "%s: rate within 20%% of %d Hz" % (key, want), out[key]["rate_hz"])
            self.check(max(lags or [99]) <= 6, "%s: delivered state at most 0.6 s behind the sender" % key, max(lags or [99]))
            self.check(out[key]["uart_drops_delta"] == 0, "%s: uart_drops stay 0" % key, out[key]["uart_drops_delta"])
        self.m.setdefault("state", {}).update(out)
        return out, counters

    def state(self):
        self.state_window(self.args.window, "window")

    def gate(self):
        """The gate is the receiver's own state_hz: B at 2 Hz receives about 2 per second from A, which sends 5."""
        self.config(self.b, state_hz=2)
        out, _ = self.state_window(20, "gate2hz", only_from=("A",), rx_hz={"B": 2})
        got = out["gate2hz_A_to_B"]["count"]
        self.check(30 <= got <= 42, "B with state_hz 2 receives about 2 states/s from A (20 s: 40)", got)
        self.config(self.b, state_hz=5)

    def staleness(self):
        a, b = self.a, self.b
        self.state_window(3, "stale_prep")
        t_last = self.last_set["A"]                              # when A's last set_state was written
        s0 = self.status(a).get("state_stale")
        mark = len(b.messages)
        self.run_for(2.5)
        seen = [m.at for m in b.messages[mark:] if m.obj.get("evt") == "peer_state" and m.obj.get("from") == ID_A]
        last = max(seen) - t_last if seen else 0
        self.m["staleness"] = dict(last_state_after_stop_ms=round(last * 1000))
        self.check(last <= 0.5 + 0.2 + 0.2, "A stops broadcasting state within state_max_age_ms of its last set_state", round(last, 3))
        s1 = self.status(a).get("state_stale")
        self.check(uint(s0) and uint(s1) and s1 > s0, "A counts the skipped broadcasts in status.state_stale", (s0, s1))
        table = self.peers(b)
        self.check(table is not None and table.get(ID_A) == "active", "B still sees A as active (announces continue)", table)
        mark = len(b.messages)
        a.write({"cmd": "set_state", "data": {"n": 1, "s": "A", "resumed": True}})
        got = self.wait(lambda: self.find(b, mark, "peer_state", **{"from": ID_A}), 1.0)
        self.check(got is not None, "state flows again after the next set_state")

    def set_both(self, **values):
        for board in (self.a, self.b):
            eff = self.config(board, **values)
            for key, want in values.items():
                if key == "tx_power_dbm":
                    self.check(type(eff.get(key)) is int and eff[key] <= want, "%s: tx_power read-back %s for request %s" % (board.name, eff.get(key), want))
                else:
                    self.check(eff.get(key) == want, "%s: %s read back %r" % (board.name, key, eff.get(key)), eff.get(key))
            st = self.status(board)
            for key in values:
                self.check(st.get(key) == eff.get(key), "%s: status.%s matches mesh_config" % (board.name, key), st.get(key))
        return {x.name: self.config(x) for x in (self.a, self.b)}

    def channel(self):
        for ch in (13, 1):
            eff = self.set_both(channel=ch)
            self.m.setdefault("channel_readback", {})[str(ch)] = {k: v.get("channel") for k, v in eff.items()}
            self.run_for(1.5)
            self.link_check("channel %d" % ch, count=10)
            self.state_window(20, "ch%d" % ch)
            self.check(all(v == "active" for v in (self.peers(self.a) or {}).values()), "channel %d: A's peers all active" % ch)

    def power(self):
        for want in (16, 8):
            eff = self.set_both(tx_power_dbm=want)
            self.m.setdefault("tx_power_readback", {})[str(want)] = {k: v.get("tx_power_dbm") for k, v in eff.items()}
            self.state_window(15, "txp%d" % want)

    def silent(self):
        """B moves to channel 13 alone: both lose each other after peer_timeout_ms; `lost` stays listed; back on 1: `joined`."""
        a, b = self.a, self.b
        ma, mb = len(a.messages), len(b.messages)
        msg, _ = self.request(b, {"cmd": "mesh_config", "channel": 13}, "mesh_config")
        t_move = msg.at if msg else self.clock()
        lost_a = self.wait(lambda: self.find(a, ma, "peer", **{"from": ID_B, "state": "lost"}), 6.0)
        lost_b = self.wait(lambda: self.find(b, mb, "peer", **{"from": ID_A, "state": "lost"}), 6.0)
        leave = {"a_sees_b_lost_s": lost_a and round(lost_a.at - t_move, 2), "b_sees_a_lost_s": lost_b and round(lost_b.at - t_move, 2)}
        self.check(lost_a is not None and lost_b is not None, "both boards report the other `lost`", leave)
        if lost_a:
            self.check(2.0 <= lost_a.at - t_move <= 4.0, "A reports B lost after peer_timeout_ms (3000) +- one announce period", leave["a_sees_b_lost_s"])
        self.run_for(1.5)
        self.check(len(self.findall(a, ma, "peer", **{"from": ID_B, "state": "lost"})) == 1, "`lost` is reported once")
        table = self.peers(a)
        self.check(table is not None and table.get(ID_B) == "lost", "the lost peer stays in `peers` with state lost", table)
        gone = self.reply(a, {"cmd": "send", "to": ID_B, "data": {}}, "sent", 0.1)
        self.check(gone.get("ok") is False and gone.get("reason") == "no_peer", "send to a lost peer -> no_peer", gone)
        ma, mb = len(a.messages), len(b.messages)
        msg, _ = self.request(b, {"cmd": "mesh_config", "channel": 1}, "mesh_config")
        t_back = msg.at if msg else self.clock()
        ja = self.wait(lambda: self.find(a, ma, "peer", **{"from": ID_B, "state": "joined"}), 4.0)
        jb = self.wait(lambda: self.find(b, mb, "peer", **{"from": ID_A, "state": "joined"}), 4.0)
        leave.update(a_sees_b_joined_s=ja and round(ja.at - t_back, 2), b_sees_a_joined_s=jb and round(jb.at - t_back, 2))
        self.m["leave_rejoin"] = leave
        self.log("MEASURE leave/re-join: " + json.dumps(leave))
        self.check(ja is not None and jb is not None, "restored channel: both boards report `joined` again", leave)
        self.run_for(1.0)
        self.link_check("after rejoin", count=5)

    def reset(self):
        """A quick reset of B: its air sequence numbers restart at 0, while A still has B in its table. B only announces and
        sends unicast to A (no state), so its sequence counters stay low. (i) B has been up for a long time: normal resync.
        (ii) a second reset about 2 s after the first, while B's sequence is still below 8 (README "known limit": A may
        treat B's first frames as late/duplicate and take them again only after a few seconds, even declare B lost)."""
        a, b = self.a, self.b
        out = {}
        for label in ("long_uptime", "seq_below_8"):
            ma = len(a.messages)
            t0, t_hello = self.reset_board(b)
            sent_n, first, deadline, next_send = 0, None, self.clock() + 14.0, self.clock()
            while self.clock() < deadline and not (first and sent_n >= 3):
                self.pump()
                if self.clock() >= next_send and t_hello is not None:
                    sent_n += 1
                    b.command({"cmd": "send", "to": ID_A, "data": {"after_reset": label, "k": sent_n}})
                    next_send += 0.3
                got = self.find(a, ma, "rx", **{"from": ID_B})
                if got and first is None:
                    first = got.at - t0
                self.sleep(0.002)
            if first is not None:
                self.run_for(0.6)
            events = [(m.obj.get("state"), round(m.at - t0, 2)) for m in a.messages[ma:] if m.obj.get("evt") == "peer"]
            out[label] = dict(b_hello_s=t_hello and round(t_hello - t0, 2), first_rx_at_a_s=first and round(first, 2),
                              a_peer_events=events, unicasts_sent=sent_n)
            self.log("MEASURE reset %s: %s" % (label, json.dumps(out[label])))
            self.check(first is not None, "reset (%s): A receives B's unicast again (sequence resynchronised)" % label, out[label])
            self.check(self.find(a, ma, "error", reason="dup_id") is None, "reset (%s): no duplicate-id report" % label)
        # (iii) the same with nothing but announces: a third reset when B has announced 3 times (sequence 0..2), so A's last sequence
        # number for B is 2 and the new boot's frames 0..2 are late/duplicate until sequence 3, about 3.5 s after the reset
        while self.clock() < t0 + 2.9:
            self.run_for(0.05)
        ma = len(a.messages)
        t0, t_hello = self.reset_board(b)
        seen, deadline, next_poll, recovered = [], self.clock() + 9.0, self.clock(), None
        while self.clock() < deadline:
            self.pump()
            if self.clock() >= next_poll:
                self.peers(a)
                entry = next((p for p in self.last_peers if p["id"] == ID_B), None)
                seen.append((round(self.clock() - t0, 2), entry and entry["state"], entry and entry["last_seen_ms"]))
                if recovered is None and entry and entry["state"] == "active" and entry["last_seen_ms"] < 600 and self.clock() - t0 > 0.8:
                    recovered = self.clock() - t0
                next_poll += 0.5
            self.sleep(0.002)
        events = [(m.obj.get("state"), round(m.at - t0, 2)) for m in a.messages[ma:] if m.obj.get("evt") == "peer"]
        out["announce_only_seq_below_8"] = dict(b_hello_s=t_hello and round(t_hello - t0, 2), a_heard_b_again_s=recovered and round(recovered, 2),
                                                a_peer_events=events, a_last_seen_ms_of_b=seen)
        self.log("MEASURE reset announce_only: " + json.dumps(out["announce_only_seq_below_8"]))
        self.check(recovered is not None, "reset (announces only): A hears B again", out["announce_only_seq_below_8"])
        self.m["reset"] = out
        self.run_for(3.0)
        table = self.peers(a)
        self.check(table is not None and table.get(ID_B) == "active", "after the resets A sees B active", table)
        self.link_check("after reset", count=3)

    def dupid(self):
        """B takes A's id: each board reports the conflict once; the original owner is untouched; unique ids restore it."""
        a, b = self.a, self.b
        ma, mb = len(a.messages), len(b.messages)
        self.reply(b, {"cmd": "set_id", "id": ID_A}, "id", 0.5)
        b.id = ID_A
        self.run_for(6.0)
        da = [m for m in a.messages[ma:] if m.obj.get("evt") == "error" and m.obj.get("reason") == "dup_id"]
        db = [m for m in b.messages[mb:] if m.obj.get("evt") == "error" and m.obj.get("reason") == "dup_id"]
        self.check(len(da) == 1 and da[0].obj.get("id") == ID_A and da[0].obj.get("mac") == b.mac,
                   "A reports dup_id once per (MAC,id), with B's MAC", [m.obj for m in da])
        self.check(len(db) == 1 and db[0].obj.get("id") == ID_A and db[0].obj.get("mac") == a.mac,
                   "B reports dup_id once for A's frames (A's id is B's own now)", [m.obj for m in db])
        self.check(not any(m.obj.get("evt") == "peer" and m.obj.get("from") == ID_A and m.obj.get("state") == "joined"
                           for m in a.messages[ma:]), "the conflicting board never became an active peer of A")
        table = self.peers(a)
        self.check(table is not None and table.get(ID_A) is None, "A's table has no entry for the duplicate id", table)
        ma, mb = len(a.messages), len(b.messages)
        self.reply(b, {"cmd": "set_id", "id": ID_B}, "id", 0.5)
        b.id = ID_B
        ja = self.wait(lambda: self.find(a, ma, "peer", **{"from": ID_B, "state": "joined"}), 5.0)
        self.check(ja is not None, "unique ids restored: A sees PAIR_B joined again", ja and ja.obj)
        self.run_for(1.5)
        self.link_check("after dup_id", count=3)

    def idchange(self):
        """The same MAC announces another id: the old id is lost, the new one joins (both ways), then back."""
        a, b = self.a, self.b
        for old, new in ((ID_B, ID_C), (ID_C, ID_B)):
            ma = len(a.messages)
            t0 = self.clock()
            self.reply(b, {"cmd": "set_id", "id": new}, "id", 0.5)
            b.id = new
            lost = self.wait(lambda: self.find(a, ma, "peer", **{"from": old, "state": "lost"}), 3.0)
            joined = self.wait(lambda: self.find(a, ma, "peer", **{"from": new, "state": "joined"}), 3.0)
            self.check(lost is not None and joined is not None, "id %s -> %s: A reports the old id lost and the new one joined" % (old, new),
                       (lost and round(lost.at - t0, 2), joined and round(joined.at - t0, 2)))
            self.run_for(1.0)
        self.link_check("after id change", count=3)

    # ------------------------------------------------------------------------------------------ B alone, and recovery
    def feed(self):
        """B alone, for --seconds: set_state at 10 Hz and a unicast to --to every 0.5 s, so that A (taking an OTA) has a
        transmitting peer. Reports what B saw."""
        b, seconds = self.b, self.args.seconds
        t0 = self.clock()
        n = 0
        next_state = next_send = t0
        while self.clock() - t0 < seconds:
            self.pump()
            if self.clock() >= next_state:
                n += 1
                b.write({"cmd": "set_state", "data": {"n": n, "s": "B", "feed": True}})
                next_state += 0.1
            if self.clock() >= next_send:
                b.command({"cmd": "send", "to": self.args.to, "data": {"feed": n}})
                next_send += 0.5
            self.sleep(0.002)
        self.run_for(0.5)
        sents = [m.obj for m in b.messages if m.obj.get("evt") == "sent"]
        events = [m.obj for m in b.messages if m.obj.get("evt") == "peer"]
        self.m["feed"] = dict(seconds=seconds, sent=len(sents), sent_ok=sum(1 for s in sents if s.get("ok")),
                              sent_reasons=sorted({str(s.get("reason")) for s in sents}), peer_events=events,
                              rx=sum(1 for m in b.messages if m.obj.get("evt") == "rx"),
                              peer_state=sum(1 for m in b.messages if m.obj.get("evt") == "peer_state"))
        self.log("MEASURE feed: " + json.dumps(self.m["feed"]))

    def recover(self):
        """After an OTA error/abort on A: A answers, sees B, and the mesh carries traffic both ways."""
        a, b = self.a, self.b
        for board in (a, b):
            board.mac = self.reply(board, {"cmd": "info"}, "info", 0.5).get("mac")
        table = self.wait(lambda: (self.peers(a) or {}).get(ID_B) == "active", 5.0)
        self.check(bool(table), "A sees B active after the OTA")
        self.link_check("after OTA", count=5)
        mark = len(a.messages)
        for i in range(20):
            b.write({"cmd": "set_state", "data": {"n": i, "s": "B"}})
            self.run_for(0.1)
        self.check(self.find(a, mark, "peer_state", **{"from": ID_B}) is not None, "B's state reaches A again")

    # ------------------------------------------------------------------------------------------ run
    def run(self, only):
        try:
            self.run_for(1.2)                                   # opening a port resets the board: let that boot (and its hello) finish
            for board in self.boards:
                board.hello_base = sum(1 for m in board.messages if m.obj.get("evt") == "hello")
                # the first bytes after the open can be lost or torn (the port is still at the kernel's default settings while the board
                # boots): what the open-reset window produced is not judged
                board.stream.errors.clear()
                board.stream.buf.clear()
                board.stream.discard = False
            for name in only:
                self.log("PHASE %s" % name)
                getattr(self, name)()
        finally:
            self.cleanup(only)
        return self.finish()

    def cleanup(self, only):
        if "feed" in only or "recover" in only:
            return
        try:
            for board in self.boards:
                if board.id is not None:
                    self.config(board, **DEFAULTS)
        except Exception as exc:                               # a failed cleanup must not hide the real failure
            self.log("cleanup failed: %r" % (exc,))

    def finish(self):
        self.run_for(0.2)
        for board in self.boards:
            board.stream.finish()
            hellos = sum(1 for m in board.messages if m.obj.get("evt") == "hello")
            self.check(hellos - board.hello_base == board.hellos, "%s: no reboot other than the %d this run caused" % (board.name, board.hellos),
                       hellos - board.hello_base)
            self.check(not board.stream.errors, "%s: every UART line is a strict JSON object <= 512 bytes" % board.name,
                       board.stream.errors[:3] or None)
        self.log("%d checks, %d failures" % (self.checks, self.failures))
        return 1 if self.failures else 0


def arguments(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--port", action="append", required=True, help="serial port; board A first, then board B (feed: B only)")
    p.add_argument("--only", help="comma list of phases: " + ",".join(PHASES + SPECIAL))
    p.add_argument("--window", type=int, default=60, help="seconds of the state window")
    p.add_argument("--count", type=int, default=50, help="messages per direction in the unicast / broadcast phases")
    p.add_argument("--trials", type=int, default=3, help="discovery trials")
    p.add_argument("--gap", type=float, default=0.1, help="seconds between two messages")
    p.add_argument("--state-hz", type=int, default=5, help="the boards' state_hz (the default of the firmware)")
    p.add_argument("--to", default=ID_A, help="feed: the id to send to")
    p.add_argument("--seconds", type=float, default=60.0, help="feed: duration")
    p.add_argument("--json", help="write the measurements here")
    return p.parse_args(argv)


def phases_of(args):
    only = args.only.split(",") if args.only else list(PHASES)
    for name in only:
        if name not in PHASES + SPECIAL:
            raise SystemExit("unknown phase %r" % name)
    if len(args.port) != (1 if only == ["feed"] else 2):
        raise SystemExit("this run needs exactly %d --port" % (1 if only == ["feed"] else 2))
    if set(only) & set(PHASES) and only[0] != "boot":
        only = ["boot"] + [p for p in only if p != "boot"]       # ids and MACs first, always
    return only


def main(argv=None):
    args = arguments(argv)
    only = phases_of(args)
    started = time.monotonic()

    def log(text):
        print("[%8.3f] %s" % (time.monotonic() - started, text), flush=True)

    sers = []
    try:
        for port in args.port:
            ser = serial.Serial()
            ser.port, ser.baudrate, ser.timeout = port, 115200, 0
            ser.dtr = ser.rts = False
            ser.open()
            sers.append(ser)
        boards = [Board(n, s, time.monotonic, log) for n, s in zip("AB" if len(sers) == 2 else "B", sers)]
        for board in boards:
            board.stream.reset_at = time.monotonic()                 # the open pulses EN: a ROM banner is expected now
        a, b = (boards[0], boards[1]) if len(boards) == 2 else (None, boards[0])
        if set(only) <= set(SPECIAL):
            for board in boards:
                board.id = ID_A if board.name == "A" else ID_B
        suite = Suite(a, b, args, log=log)
        code = suite.run(only)
        if args.json:
            with open(args.json, "w") as fh:
                json.dump(suite.m, fh, indent=1)
        return code
    except (OSError, serial.SerialException, ValueError) as exc:
        log("FAIL " + str(exc))
        return 1
    finally:
        for ser in sers:
            ser.close()


if __name__ == "__main__":
    sys.exit(main())
