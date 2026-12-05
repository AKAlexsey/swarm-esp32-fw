#!/usr/bin/env python3
"""tools/ota_send.py wait_ready(): a freshly opened USB port resets the board, so the first `info` is lost and `hello` comes later.
A fake serial port behind real (wall-clock) time models the board: it ignores every byte written before its boot is over, says
`hello` at the end of it and answers `info` afterwards. No port is opened. The full transfer against a delayed hello runs in
test/sim_check.sh (hostsim --hello-delay-ms)."""
import contextlib
import io
import json
import os
import sys
import time
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "tools"))
import ota_send  # noqa: E402

BANNER = b"ets Jul 29 2019 12:21:46\r\n\r\nrst:0x1 (POWERON_RESET),boot:0x13 (SPI_FAST_FLASH_BOOT)\r\nentry 0x40080560\r\n"
INFO = {"evt": "info", "proto": 2, "caps": ["ota", "mesh"], "fw": "fake", "sha256": "", "id": "", "mac": "8C:94:DF:00:00:01",
        "partition": "ota_0", "ota_pending": False, "uptime_ms": 1000}


class FakeSerial:
    """The board behind a CH340. `boot_s` after the open it sends `hello`; None = it was NOT reset by the open (already up, no hello);
    `never` = it never comes up."""
    boot_s = 0.56
    never = False
    instances = []

    def __init__(self):
        self.port = None
        self.baudrate = 115200
        self.timeout = 0.02
        self.dtr = self.rts = False
        self.out = bytearray()
        self.written = []                                   # (seconds after the open, line)
        self.t_open = None
        self.hello_sent = False
        FakeSerial.instances.append(self)

    def open(self):
        self.t_open = time.monotonic()
        if self.boot_s is None:
            self.hello_sent = True                          # up long ago: nothing to wait for

    def _age(self):
        return time.monotonic() - self.t_open

    def _advance(self):
        if self.never or self.hello_sent or self.boot_s is None:
            return
        if self._age() >= self.boot_s:
            self.hello_sent = True
            self.out += (json.dumps({"evt": "hello", "proto": 2, "fw": "fake"}) + "\n").encode()
        elif self._age() >= 0.05 and not getattr(self, "banner_sent", False):
            self.banner_sent = True
            self.out += BANNER

    def read(self, size):
        self._advance()
        if not self.out:
            time.sleep(self.timeout)
            self._advance()
        data = bytes(self.out[:size])
        del self.out[:size]
        return data

    def write(self, raw):
        self._advance()
        self.written.append((self._age(), raw.decode().strip()))
        if self.hello_sent and not self.never:              # a byte written during the boot is lost
            for line in raw.splitlines():
                if json.loads(line).get("cmd") == "info":
                    self.out += (json.dumps(INFO) + "\n").encode()
        return len(raw)

    def flush(self):
        pass


@contextlib.contextmanager
def fake(boot_s=0.56, never=False):
    real = ota_send.serial.Serial
    FakeSerial.boot_s, FakeSerial.never, FakeSerial.instances = boot_s, never, []
    ota_send.serial.Serial = FakeSerial
    try:
        with contextlib.redirect_stdout(io.StringIO()) as out:
            yield out
    finally:
        ota_send.serial.Serial = real


class WaitReady(unittest.TestCase):
    def test_hello_after_the_open_then_info(self):
        with fake(boot_s=0.56):
            link = ota_send.Link("fake")
            t0 = time.monotonic()
            info = ota_send.wait_ready(link)
            took = time.monotonic() - t0
        self.assertEqual(info and info["evt"], "info")
        self.assertGreaterEqual(took, 0.5)                  # it really waited for the boot...
        self.assertLess(took, 1.5)                          # ...and went on as soon as it was over
        sent = [t for t, _ in FakeSerial.instances[0].written]
        self.assertLess(sent[0], 0.1)                       # an `info` at once, which the booting board loses
        self.assertTrue(all(b == json.dumps({"cmd": "info"}, separators=(",", ":")) for _, b in FakeSerial.instances[0].written))

    def test_info_retried_every_half_second(self):
        with fake(boot_s=1.3):
            link = ota_send.Link("fake")
            info = ota_send.wait_ready(link)
        self.assertIsNotNone(info)
        times = [t for t, _ in FakeSerial.instances[0].written]
        self.assertGreaterEqual(len([t for t in times if t < 1.3]), 3)    # 0, 0.5, 1.0 s: all lost, none fatal

    def test_hello_at_the_contract_limit(self):
        with fake(boot_s=2.8):
            link = ota_send.Link("fake")
            self.assertIsNotNone(ota_send.wait_ready(link))

    def test_board_not_reset_answers_the_first_info(self):
        with fake(boot_s=None):
            link = ota_send.Link("fake")
            t0 = time.monotonic()
            info = ota_send.wait_ready(link)
            self.assertLess(time.monotonic() - t0, 0.5)
        self.assertIsNotNone(info)
        self.assertEqual(len(FakeSerial.instances[0].written), 1)

    def test_nothing_answers(self):
        with fake(never=True):
            link = ota_send.Link("fake")
            t0 = time.monotonic()
            self.assertIsNone(ota_send.wait_ready(link, timeout=1.2))
            self.assertLess(time.monotonic() - t0, 2.0)

    def test_run_fails_cleanly_without_a_device(self):
        with fake(never=True):
            old = ota_send.HELLO_WAIT_S
            ota_send.HELLO_WAIT_S = 1.0
            try:
                args = ota_send.argparse.Namespace(port="fake", image=__file__, baud=460800, chunk=1024, fault="none",
                                                   no_confirm=False, rollback_wait=1.0)
                self.assertEqual(ota_send.run(args), 1)
            finally:
                ota_send.HELLO_WAIT_S = old


if __name__ == "__main__":
    unittest.main(verbosity=1)
