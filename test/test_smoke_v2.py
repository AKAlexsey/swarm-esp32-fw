#!/usr/bin/env python3
"""Behavioral smoke-tool tests with a clocked fake UART; no device is opened."""
import contextlib
import io
import json
import os
import sys
import unittest
from types import SimpleNamespace

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "tools"))
import smoke_v2 as smoke  # noqa: E402


# Independent copy of the measured read-back in WHOLE dBm (F3b evidence 14_txpower_sweep_A.log, ESP-IDF 5.5.3), request -> effective
MEASURED_DBM = {2: 0, 3: 0, 4: 3, 5: 3, 6: 5, 7: 7, 8: 7, 9: 7, 10: 9, 11: 9, 12: 11, 13: 12, 14: 13, 15: 15, 16: 15, 17: 16,
                18: 18, 19: 18, 20: 18}


class Clock:
    def __init__(self):
        self.now = 0.0

    def __call__(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds


class FakeUART:
    """Independent protocol fixture with real virtual time and asynchronous status.

    It intentionally supports faults that make the complete tool fail, rather than
    asserting that the tool calls a mock implementation in a particular order.
    """
    def __init__(self, clock, fault=None, peers=False, no_mesh=False):
        self.clock, self.fault, self.sim_peers, self.no_mesh = clock, fault, peers, no_mesh
        self.pending = bytearray()
        self.id = ""
        self.cfg = dict(smoke.DEFAULTS, tx_power_dbm=7)
        self.stale = 0
        self.last_state = None
        self.next_state = 0.1
        self.next_status = 5.0
        self.seq = 0
        self.ota_at = None
        self.dtr = self.rts = False
        self.writes = []
        # a model of hostsim's two peers, driven by the same control lines (only used with sim_ctl)
        self.peer_state = {"SIM1": "active", "SIM2": "active"}
        self.noack = False
        self.timed = []
        self.dup_reported = False
        self.next_peer_state = 0.2
        self.n_state = 0
        self.lose_until = None                      # SIM1 is silent (a lost send status) until then

    def ctl(self, line):
        word = line.split()
        if word[0] == "silent":
            event = dict(evt="peer", **{"from": word[1]}, mac="02:00:00:00:00:5%s" % word[1][-1],
                         state="lost" if word[2] == "1" else "joined")
            self.timed.append((self.clock() + (1.0 if word[2] == "1" else 0.4), event, word[1], event["state"]))
        elif word[0] == "losestatus":
            if self.fault == "no-recovery":          # a firmware without the reclaim: SIM1 never transmits again, is `lost` after 3 s
                self.lose_until = float("inf")
                self.timed.append((self.clock() + 3.0, dict(evt="peer", **{"from": "SIM1"}, mac="02:00:00:00:00:51", state="lost"),
                                   "SIM1", "lost"))
            else:
                self.lose_until = self.clock() + 1.05
        elif word[0] == "noack":
            self.noack = word[1] == "1"
        elif word[0] in ("msg", "state"):
            hexa = word[3] if word[0] == "msg" else word[2]
            try:
                raw = bytes.fromhex(hexa)
                if len(raw) > 180:
                    return                                # over the contract's 180 bytes: dropped
                data = smoke.strict_object(raw)
            except (ValueError, UnicodeError):
                return                                    # dropped: never forwarded
            if word[0] == "msg":
                to = "*" if word[2] == "bcast" else self.id           # contract 8.2: our own id when sent to us alone
                if self.fault == "rx-wrong-to":
                    to = "*" if to != "*" else self.id
                fields = [("evt", "rx"), ("from", word[1]), ("to", to), ("mac", "02:00:00:00:00:5%s" % word[1][-1]), ("rssi", -55),
                          ("seq", 1), ("data", data)]
                if self.fault == "rx-no-to":
                    fields = [f for f in fields if f[0] != "to"]
                if self.fault == "rx-order":
                    fields.insert(1, fields.pop(2))                      # to before from
                self.emit(dict(fields))
        elif word[0] == "id":
            if word[2] == "SIM1" and self.peer_state["SIM1"] == "active":
                self.emit(dict(evt="error", reason="dup_id", id="SIM1", mac="02:00:00:00:00:52"))
            else:
                self.timed.append((self.clock() + 0.5, dict(evt="peer", **{"from": "SIM2"}, mac="02:00:00:00:00:52",
                                                           state="joined"), "SIM2", "joined"))

    def emit(self, obj):
        self.pending.extend((json.dumps(obj, separators=(",", ":"), ensure_ascii=False) + "\n").encode())

    def identity(self, evt, rid):
        self.emit(dict(evt=evt, rid=rid, proto=2, caps=["ota"] if self.no_mesh else ["ota", "mesh"], fw="fake-fixture",
                       sha256="", id=self.id, mac="02:00:00:00:00:01", partition="ota_0", ota_pending=False))

    def status(self, rid=None):
        obj = dict(evt="status", peers=2 if self.sim_peers else 0, tx_ok=self.seq, tx_fail=0, rx=0,
                   uart_drops=0, state_stale=self.stale, channel=self.cfg["channel"],
                   tx_power_dbm=self.cfg["tx_power_dbm"], uptime_ms=int(self.clock() * 1000))
        if rid is not None:
            obj["rid"] = rid
        self.emit(obj)

    def tick(self):
        now = self.clock()
        for item in [t for t in self.timed if t[0] <= now]:
            self.timed.remove(item)
            self.emit(item[1])
            self.peer_state[item[2]] = "lost" if item[3] == "lost" else "active"
        if self.sim_peers and self.ota_at is None and not self.no_mesh:
            while self.next_peer_state <= now:        # what hostsim's two peers broadcast: a state, 5 times a second
                for name in ("SIM1", "SIM2"):
                    silent = name == "SIM1" and self.lose_until is not None and self.next_peer_state < self.lose_until
                    if not silent and self.peer_state[name] == "active":
                        self.emit(dict(evt="peer_state", **{"from": name}, mac="02:00:00:00:00:5%s" % name[-1], rssi=-55,
                                       age_ms=3, data=dict(sim=name, n=self.n_state)))
                self.n_state += 1
                self.next_peer_state += 0.2
        else:
            self.next_peer_state = max(self.next_peer_state, now)
        if self.ota_at is not None and now - self.ota_at >= 10:
            self.ota_at = None
            self.emit(dict(evt="ota_error", reason="timeout"))
        if self.ota_at is None:
            while self.next_state <= now:
                if self.last_state is not None and self.next_state - self.last_state > self.cfg["state_max_age_ms"] / 1000:
                    self.stale += 1
                self.next_state += 1 / self.cfg["state_hz"]
        else:
            self.next_state = now + 1 / self.cfg["state_hz"]
        while self.next_status <= now:
            if self.ota_at is None or self.fault == "ota-event":
                if self.fault != "no-status":
                    self.status()
            self.next_status += 5

    def read(self, size):
        if size > 1 or not self.pending:              # Link.finish() drains the rest of a line byte by byte: that takes no virtual time
            self.clock.sleep(0.01)
            self.tick()
        # Fragment lines, including UTF-8 bytes, to exercise continuous framing.
        take = min(size, 37, len(self.pending))
        data = bytes(self.pending[:take])
        del self.pending[:take]
        return data

    def flush(self):
        pass

    def write(self, raw):
        self.writes.append(raw)
        try:
            obj = smoke.strict_object(raw)
        except (ValueError, UnicodeError):
            self.emit(dict(evt="error", reason="bad_json"))
            return len(raw)
        cmd, rid = obj["cmd"], obj.get("rid")
        if self.fault == "wrong-rid":
            rid = rid + 10000 if rid is not None else None
        if self.fault == "stray":
            self.pending.extend(b"I (123) rogue log\n")

        def error(reason, field=None):
            reply = dict(evt="error", reason=reason, cmd=cmd, rid=rid)
            if field:
                reply["field"] = field
            self.emit(reply)

        if (self.ota_at is not None or self.no_mesh) and cmd in ("mesh_config", "send", "set_state", "peers", "status"):
            error("busy")
        elif cmd == "info":
            self.identity("info", rid)
        elif cmd == "ping":
            self.emit(dict(evt="pong", rid=rid, uptime_ms=int(self.clock() * 1000)))
        elif cmd == "set_id":
            self.id = obj["id"]
            self.emit(dict(evt="id", rid=rid, id=self.id))
        elif cmd == "mesh_config":
            proposed = self.cfg.copy()
            for key, limits in smoke.RANGES.items():
                if key in obj:
                    value = obj[key]
                    if type(value) is not int or not limits[0] <= value <= limits[1]:
                        error("bad_arg", key)
                        return len(raw)
                    proposed[key] = value
            if proposed["peer_timeout_ms"] < 2 * proposed["announce_ms"]:
                error("bad_arg", "peer_timeout_ms")
            else:
                power = proposed["tx_power_dbm"]
                proposed["tx_power_dbm"] = MEASURED_DBM[power]
                self.cfg = proposed
                self.emit(dict(evt="mesh_config", rid=rid, **self.cfg))
        elif cmd == "status":
            self.status(rid)
        elif cmd == "peers":
            peers = [dict(id="SIM%d" % n, mac="02:00:00:00:00:5%d" % n, rssi=-50, last_seen_ms=1,
                          state=self.peer_state["SIM%d" % n]) for n in (1, 2)] if self.sim_peers else []
            peers.sort(key=lambda p: p["state"] != "active")
            # contract 8.1a: ALWAYS numbered, also one line (part 1 of 1); the faults are the ways a firmware could get it wrong
            if self.fault == "peers-gap":                   # a lost line: part 2 of 3 never arrives
                for part in (1, 3):
                    self.emit(dict(evt="peers", part=part, parts=3, peers=peers if part == 1 else [], rid=rid))
            elif self.fault == "peers-more":                 # the old shape
                self.emit(dict(evt="peers", peers=peers, more=False, rid=rid))
            elif self.fault == "peers-unnumbered":
                self.emit(dict(evt="peers", peers=peers, rid=rid))
            elif self.fault == "peers-dup":                  # a duplicated line
                self.emit(dict(evt="peers", part=1, parts=2, peers=peers, rid=rid))
                self.emit(dict(evt="peers", part=1, parts=2, peers=[], rid=rid))
            elif self.fault == "peers-surplus":              # a complete 1 of 1, then the same line again right behind it
                self.emit(dict(evt="peers", part=1, parts=1, peers=peers, rid=rid))
                self.emit(dict(evt="peers", part=1, parts=1, peers=peers, rid=rid))
            elif peers and self.sim_peers and self.fault == "peers-split":     # a good split: one entry per line
                for part, peer in enumerate(peers, 1):
                    self.emit(dict(evt="peers", part=part, parts=len(peers), peers=[peer], rid=rid))
            else:
                self.emit(dict(evt="peers", part=1, parts=1, peers=peers, rid=rid))
        elif cmd in ("send", "set_state"):
            data = obj.get("data")
            if not self.id:
                error("bad_arg", "id")
            elif cmd == "send" and (not isinstance(obj.get("to"), str) or
                                    not (obj["to"] == "*" or smoke.ID.fullmatch(obj["to"]))):
                error("bad_arg", "to")
            elif type(data) is not dict:
                error("bad_arg", "data")
            elif len(json.dumps(data, separators=(",", ":"), ensure_ascii=False).encode()) > 180:
                if cmd == "send":
                    self.emit(dict(evt="sent", rid=rid, seq=self.seq, ok=False, reason="too_big"))
                else:
                    error("too_big")
            elif cmd == "set_state":
                self.last_state = self.clock()
                if self.fault == "state-reply":
                    self.emit(dict(evt="state_set", rid=rid))
            else:
                self.seq += 1
                known = obj["to"] == "*" or self.sim_peers and self.peer_state.get(obj["to"]) == "active"
                full = self.fault == "queue-full" or self.fault == "transient-full" and self.seq == 1
                acked = known and not (self.noack and obj["to"] != "*")
                self.emit(dict(evt="sent", rid=rid, seq=self.seq, ok=acked and not full,
                               reason="queue_full" if full else None if acked else "tx_fail" if known else "no_peer"))
        elif cmd == "ota_begin":
            self.ota_at = self.clock()
            self.emit(dict(evt="ota_ready", rid=rid, baud=115200, chunk=256))
        elif cmd == "ota_abort":
            self.ota_at = None
            self.emit(dict(evt="ota_aborted", rid=rid))
        return len(raw)


def suite(fault=None, ota=False, peers=False, ctl=False, no_mesh=False):
    clock = Clock()
    uart = FakeUART(clock, fault, peers, no_mesh)
    output = []
    link = smoke.Link(uart, clock, clock.sleep, output.append)
    args = SimpleNamespace(reset="none", expect_empty_id=True, ota_pause=ota, sim_peers2=peers,
                           sim_ctl=uart.ctl if ctl else None, no_mesh=no_mesh)
    runner = smoke.Suite(link, args, output.append)
    return runner, uart, output


class PeersPartsTests(unittest.TestCase):
    """Contract 8.1a: the Pi's one rule for a `peers` reply, and what the tool does with a broken one."""
    def parts(self, *numbers, total=None, rows=1):
        total = total if total is not None else len(numbers)
        return [dict(evt="peers", part=n, parts=total, peers=[dict(id="P%d_%d" % (n, i)) for i in range(rows)]) for n in numbers]

    def test_complete_replies_are_assembled_in_order(self):
        table, why = smoke.assemble_peers(self.parts(3, 1, 2))          # arrival order does not matter, the numbers do
        self.assertIsNone(why)
        self.assertEqual([p["id"] for p in table], ["P1_0", "P2_0", "P3_0"])
        self.assertEqual(smoke.assemble_peers([dict(evt="peers", part=1, parts=1, peers=[])]), ([], None))   # an empty table: 1 of 1

    def test_every_incomplete_or_malformed_reply_is_rejected(self):
        bad = {
            "missing part": self.parts(1, 3, total=3),
            "all parts missing but the first": self.parts(1, total=4),
            "duplicated part": self.parts(1, 2, 2, total=2),
            "part beyond parts": self.parts(1, 4, total=3),
            "part 0": self.parts(0, 1, total=2),
            "parts 0": [dict(evt="peers", part=0, parts=0, peers=[])],
            "parts changes": self.parts(1, total=2) + self.parts(2, total=3),
            "no numbers (the old shape)": [dict(evt="peers", peers=[])],
            "more instead of numbers": [dict(evt="peers", peers=[], more=True)],
            "more next to numbers": [dict(evt="peers", part=1, parts=1, peers=[], more=False)],
            "boolean part": [dict(evt="peers", part=True, parts=1, peers=[])],
            "string parts": [dict(evt="peers", part=1, parts="1", peers=[])],
            "float part": [dict(evt="peers", part=1.0, parts=1, peers=[])],
            "peers is not an array": [dict(evt="peers", part=1, parts=1, peers={})],
            "nothing": [],
        }
        for what, objs in bad.items():
            with self.subTest(what):
                table, why = smoke.assemble_peers(objs)
                self.assertIsNone(table)
                self.assertTrue(why)

    def test_the_tool_fails_a_firmware_that_breaks_the_rule(self):
        for fault in ("peers-gap", "peers-more", "peers-unnumbered", "peers-dup", "peers-surplus"):
            with self.subTest(fault=fault):
                runner, uart, output = suite(fault, peers=True)
                self.assertEqual(runner.run(), 1)
                self.assertTrue(any(text.startswith("FAIL peers reply is one complete set") for text in output), fault)

    def test_the_tool_accepts_a_split_reply(self):
        runner, uart, output = suite("peers-split", peers=True, ctl=True)
        self.assertEqual(runner.run(), 0, "\n".join(text for text in output if text.startswith("FAIL")))
        self.assertTrue(any(text.startswith("PASS peers reply is one complete set of numbered parts (2 line(s))") for text in output))


class RxToTests(unittest.TestCase):
    """Contract 8.2: `rx.to` is "*" for a broadcast and our own id for a unicast, fields in the order evt, from, to, mac, rssi, seq, data."""
    def test_the_tool_fails_a_firmware_that_gets_rx_to_wrong(self):
        for fault, what in (("rx-no-to", "a unicast rx says to"), ("rx-wrong-to", "a unicast rx says to"), ("rx-order", "rx fields in the")):
            with self.subTest(fault=fault):
                runner, uart, output = suite(fault, peers=True, ctl=True)
                self.assertEqual(runner.run(), 1)
                self.assertTrue(any(text.startswith("FAIL " + what) for text in output), fault)

    def test_the_tool_accepts_the_right_rx(self):
        runner, uart, output = suite(None, peers=True, ctl=True)
        self.assertEqual(runner.run(), 0, "\n".join(text for text in output if text.startswith("FAIL")))
        self.assertTrue(any(text.startswith("PASS a unicast rx says to = our own id") for text in output))
        self.assertTrue(any(text.startswith('PASS a broadcast rx says to = "*"') for text in output))
        self.assertTrue(any(text.startswith("PASS rx fields in the contract's order (broadcast)") for text in output))


class FramingTests(unittest.TestCase):
    def stream(self):
        return smoke.Stream(lambda text: None)

    def test_fragmented_utf8_and_coalesced_messages(self):
        stream = self.stream()
        raw = '{"evt":"rx","data":{"x":"ä"}}\r\n{"evt":"status"}\n'.encode()
        for byte in raw:
            stream.feed(bytes([byte]), 2.0)
        self.assertEqual([m.obj["evt"] for m in stream.messages], ["rx", "status"])
        self.assertEqual(stream.messages[0].obj["data"], {"x": "ä"})
        self.assertEqual(stream.errors, [])

    def test_exact_512_including_crlf_allowed_513_rejected(self):
        stream = self.stream()
        body = b'{"x":"' + b"a" * 502 + b'"}'  # 510 byte body
        self.assertEqual(len(body + b"\r\n"), 512)
        stream.feed(body + b"\r\n", 2)
        stream.feed(body + b"a\r\n", 2)
        stream.feed(b'{"evt":"pong"}\n', 2)
        self.assertEqual(len(stream.messages), 2)
        self.assertEqual(len(stream.errors), 1)

    def test_overlong_unterminated_input_is_bounded_and_recovers(self):
        stream = self.stream()
        stream.feed(b"x" * 100000, 2)
        self.assertLessEqual(len(stream.buf), 512)
        stream.feed(b'\n{"evt":"pong"}\n', 2)
        self.assertEqual(len(stream.errors), 1)
        self.assertEqual(stream.messages[0].obj["evt"], "pong")

    def test_rejects_nonobject_nonfinite_unicode_and_physical_line_injection(self):
        invalid = [b'[]\n', b'{"x":NaN}\n', b'{"x":Infinity}\n', b'{"x":-Infinity}\n', b'{"x":1e999}\n',
                   b'{"x":"\xff"}\n', b'{"x":"\\ud800"}\n', b'{"\\udfff":0}\n', b'{"x":"\\u0000"}\n',
                   b'{"x":"a\nb"}\n', b'{"x":"a\rb"}\n', b'{"x":1}junk\n', b'\n']
        for raw in invalid:
            with self.subTest(raw=raw):
                stream = self.stream()
                stream.feed(raw, 2)
                self.assertTrue(stream.errors)
                self.assertEqual(stream.messages, [])

    def test_rom_banner_only_in_reset_window(self):
        stream = self.stream()
        stream.reset_at = 10
        stream.feed(b'\r\nets Jun  8 2016 00:22:57\r\n', 10.1)
        self.assertEqual(stream.errors, [])
        stream.feed(b'ets Jun  8 2016 00:22:57\n', 11.1)
        self.assertEqual(len(stream.errors), 1)
        stream.feed(b'I (0) log\n', 10.2)
        self.assertEqual(len(stream.errors), 2)

    def test_unterminated_fragment_is_failure_at_finish(self):
        stream = self.stream()
        stream.feed(b'{"evt":"status"}', 1)
        stream.finish()
        self.assertEqual(len(stream.errors), 1)


class CorrelationTests(unittest.TestCase):
    def test_async_status_and_wrong_rid_do_not_steal_reply_or_get_discarded(self):
        clock = Clock()
        uart = FakeUART(clock)
        # Feed these before the command: all must remain visible and be validated.
        uart.emit(dict(evt="status", tx_ok=0))
        uart.emit(dict(evt="pong", rid=999))
        link = smoke.Link(uart, clock, clock.sleep, lambda text: None)
        reply, delay = link.request({"cmd": "ping"}, "pong")
        self.assertEqual(reply["rid"], 101)
        self.assertLess(delay, 0.2)
        self.assertEqual([m.obj["evt"] for m in link.stream.messages], ["status", "pong", "pong"])

    def test_wrong_rid_times_out(self):
        clock = Clock()
        link = smoke.Link(FakeUART(clock, "wrong-rid"), clock, clock.sleep, lambda text: None)
        self.assertEqual(link.request({"cmd": "ping"}, "pong"), (None, None))
        self.assertEqual(len(link.stream.messages), 1)

    def test_cli_requires_explicit_port(self):
        with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit) as exc:
            smoke.arguments([])
        self.assertEqual(exc.exception.code, 2)

    def test_finish_drains_valid_fragment_instead_of_reporting_truncation(self):
        clock = Clock()
        uart = FakeUART(clock)
        link = smoke.Link(uart, clock, clock.sleep, lambda text: None)
        link.stream.feed(b'{"evt":"pong"', clock())
        uart.pending.extend(b'}\n{"evt":"status"}\n')
        link.finish()
        self.assertEqual(link.stream.errors, [])
        self.assertEqual([m.obj["evt"] for m in link.stream.messages], ["pong"])
        self.assertEqual(bytes(uart.pending), b'{"evt":"status"}\n')

    def test_finish_fails_when_partial_line_never_ends(self):
        clock = Clock()
        link = smoke.Link(FakeUART(clock), clock, clock.sleep, lambda text: None)
        link.stream.feed(b'{"evt":', clock())
        link.finish()
        self.assertEqual(len(link.stream.errors), 1)

    def test_transient_queue_full_retried_persistent_full_bounded(self):
        for fault, expected_ok in (("transient-full", True), ("queue-full", False)):
            runner, uart, output = suite(fault)
            uart.id = "TEST"
            result = runner.transmit({"cmd": "send", "to": "*", "data": {}})
            self.assertEqual(result["ok"], expected_ok)
            self.assertLess(runner.link.clock(), 2.2)
            rids = [json.loads(raw)["rid"] for raw in uart.writes]
            self.assertEqual(len(set(rids)), len(rids))
            self.assertGreater(len(rids), 1)


class TxPowerTable(unittest.TestCase):
    def test_the_measured_table_covers_the_contract_range_and_matches_the_sweep(self):
        lo, hi = smoke.RANGES["tx_power_dbm"]
        self.assertEqual(sorted(smoke.TX_POWER_READBACK_QDBM), list(range(lo, hi + 1)))
        for request in range(lo, hi + 1):
            self.assertEqual(smoke.tx_power_readback_dbm(request), MEASURED_DBM[request], request)

    def test_a_driver_that_quantises_otherwise_fails_the_tool(self):
        runner, uart, output = suite()
        original = dict(MEASURED_DBM)
        MEASURED_DBM[20] = 19                        # a driver that kept 19 dBm: not what was measured on IDF 5.5.3
        try:
            self.assertNotEqual(runner.run(), 0)
        finally:
            MEASURED_DBM.update(original)
        self.assertTrue(any(text.startswith("FAIL effective tx_power_dbm") for text in output))


class SuiteTests(unittest.TestCase):
    def test_common_single_board_checks_pass_and_restore_configuration(self):
        runner, uart, output = suite()
        result = runner.run()
        self.assertEqual(result, 0, "\n".join(text for text in output if text.startswith("FAIL")))
        self.assertEqual(uart.cfg, dict(smoke.DEFAULTS, tx_power_dbm=7))
        self.assertEqual(uart.id, "SMOKE_V2")
        self.assertGreater(runner.checks, 200)
        self.assertTrue(any("stale state increments" in text for text in output))

    def test_optional_ota_pause_abort_timeout_resume_pass(self):
        runner, uart, output = suite(ota=True)
        result = runner.run()
        self.assertEqual(result, 0, "\n".join(text for text in output if text.startswith("FAIL")))
        self.assertIsNone(uart.ota_at)
        self.assertTrue(any("OTA silence times out" in text for text in output))

    def test_failures_are_detected_by_entire_tool(self):
        for fault, expected in (("stray", "all UART lines"), ("no-status", "unsolicited statuses"),
                                ("state-reply", "set_state success"), ("ota-event", "no mesh UART events")):
            with self.subTest(fault=fault):
                runner, uart, output = suite(fault, ota=fault == "ota-event")
                self.assertEqual(runner.run(), 1)
                self.assertTrue(any(text.startswith("FAIL ") and expected in text for text in output))

    def test_simulated_peer_events_pass_and_a_leak_fails(self):
        runner, uart, output = suite(peers=True, ctl=True)
        self.assertEqual(runner.run(), 0, "\n".join(text for text in output if text.startswith("FAIL")))
        self.assertTrue(any("silent peer -> peer lost" in text and text.startswith("PASS") for text in output))
        self.assertTrue(any("dup_id is reported once" in text and text.startswith("PASS") for text in output))
        # a firmware that forwards a hostile payload must fail the tool
        leaky_runner, leaky, output = suite(peers=True, ctl=True)
        original = leaky.ctl

        def forward_everything(line):
            original(line)
            word = line.split()
            if word[0] == "msg" and b"pwn" in bytes.fromhex(word[3]):
                leaky.pending.extend(b'{"evt":"rx","from":"SIM1","mac":"02:00:00:00:00:51","rssi":-55,"seq":1,"data":{"a":1}}\n'
                                     b'{"evt":"pwn"}\n')
        leaky_runner.args.sim_ctl = forward_everything
        self.assertEqual(leaky_runner.run(), 1)
        self.assertTrue(any(text.startswith("FAIL ") and "hostile payload" in text for text in output))

    def test_lost_send_status_recovery_is_checked(self):
        # F2b 1b: a peer whose send status is lost must come back by itself, and not be reported lost
        runner, uart, output = suite(peers=True, ctl=True)
        self.assertEqual(runner.run(), 0, "\n".join(text for text in output if text.startswith("FAIL")))
        for what in ("the lost status silenced SIM1", "SIM1 recovered within", "SIM1's state flows again", "SIM2 is unaffected",
                     "no peer was reported lost"):
            self.assertTrue(any(text.startswith("PASS ") and what in text for text in output), what)
        # a firmware that never recovers (no reclaim): SIM1 stays silent and is reported lost: the tool must fail
        runner, uart, output = suite("no-recovery", peers=True, ctl=True)
        self.assertEqual(runner.run(), 1)
        for what in ("SIM1 recovered within", "SIM1's state flows again", "no peer was reported lost"):
            self.assertTrue(any(text.startswith("FAIL ") and what in text for text in output), what)
        # and the control line must be there: without it the silence check itself fails (nothing was lost, the test is vacuous)
        runner, uart, output = suite(peers=True, ctl=True)
        original = uart.ctl
        uart.ctl = lambda line: None if line.startswith("losestatus") else original(line)
        runner.args.sim_ctl = uart.ctl
        self.assertEqual(runner.run(), 1)
        self.assertTrue(any(text.startswith("FAIL ") and "the test is not vacuous" in text for text in output))

    def test_no_mesh_firmware_caps_ota_and_busy(self):
        runner, uart, output = suite(no_mesh=True)
        self.assertEqual(runner.run(), 0, "\n".join(text for text in output if text.startswith("FAIL")))
        self.assertTrue(any(text.startswith("PASS caps == [\"ota\"]") for text in output))
        self.assertTrue(any("send rejects busy" in text and text.startswith("PASS") for text in output))
        self.assertEqual(uart.id, "SMOKE_V2")                 # the v1 commands work without a mesh
        # a firmware that advertises "mesh" with a dead radio (or the reverse) must fail the tool
        for caps_mesh in (True, False):
            runner, uart, output = suite(no_mesh=caps_mesh)
            runner.no_mesh = not caps_mesh
            self.assertEqual(runner.run(), 1, "caps mismatch must fail")
            self.assertTrue(any(text.startswith("FAIL caps ==") for text in output))

    def test_nonempty_original_id_preserved(self):
        runner, uart, output = suite()
        runner.args.expect_empty_id = False
        uart.id = "ORIGINAL"
        self.assertEqual(runner.run(), 0, "\n".join(text for text in output if text.startswith("FAIL")))
        self.assertEqual(uart.id, "ORIGINAL")


if __name__ == "__main__":
    unittest.main()
