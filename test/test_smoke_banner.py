#!/usr/bin/env python3
"""Unit tests for tools/smoke.py's stray-output classifier (no serial port involved)."""
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "tools"))
import smoke  # noqa: E402

REAL_BOOT = [
    "ets Jun  8 2016 00:22:57",
    "rst:0x1 (POWERON_RESET),boot:0x13 (SPI_FAST_FLASH_BOOT)",
    "rst:0xc (SW_CPU_RESET),boot:0x13 (SPI_FAST_FLASH_BOOT)",
    "rst:0x10 (RTCWDT_RTC_RESET),boot:0x13 (SPI_FAST_FLASH_BOOT)",
    "rst:0x8 (TG1WDT_SYS_RESET),boot:0x13 (SPI_FAST_FLASH_BOOT)",
    "configsip: 0, SPIWP:0xee",
    "clk_drv:0x00,q_drv:0x00,d_drv:0x00,cs0_drv:0x00,hd_drv:0x00,wp_drv:0x00",
    "mode:DIO, clock div:2",
    "load:0x3fff0030,len:7176",
    "load:0x40078000,len:15564",
    "ho 0 tail 12 room 4",
    "entry 0x400805f8",
]
NOT_BANNER = [
    "E (123) boot: something",              # an ESP-IDF log line (the old regex accepted `E (123)`)
    "E (123)",
    "I (31) boot: ESP-IDF v5.5.3",
    "Brownout detector was triggered",
    "invalid header: 0xffffffff",
    "Falling back to built-in command interpreter.",
    "flash read err, 1000",
    "csum err",
    "ets",                                   # prefix only
    "rst:0x1",
    "entry 0x400805f8 trailing junk",
    "load:0x3fff0030,len:7176 x",
    "hello world",
    "\xff\xfe garbage",                      # non-ASCII is no longer banner by itself
    "ets Jun  8 2016 00:22:57 é",
    "",
]


class Classifier(unittest.TestCase):
    def test_real_rom_lines_right_after_a_reset(self):
        for line in REAL_BOOT:
            for t in (0.0, 0.2, 1.0):
                self.assertTrue(smoke.is_rom_banner(line, t), (line, t))

    def test_same_lines_outside_the_window_are_stray(self):
        for line in REAL_BOOT:
            for t in (1.01, 5.0, 100.0):
                self.assertFalse(smoke.is_rom_banner(line, t), (line, t))
            self.assertFalse(smoke.is_rom_banner(line, None), line)      # no reset caused: never banner
            self.assertFalse(smoke.is_rom_banner(line, -0.1), line)      # before the reset

    def test_log_and_garbage_lines_are_never_banner(self):
        for line in NOT_BANNER:
            for t in (0.0, 0.5, 1.0, None):
                self.assertFalse(smoke.is_rom_banner(line, t), (line, t))


if __name__ == "__main__":
    unittest.main()
