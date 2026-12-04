#!/usr/bin/env python3
"""tools/package.py must refuse the test-only meshtest image (never publish it, never flash it to a drone), and still
package a normal image. No serial port, no hardware. Uses synthetic images; the real one is checked in `make sim-check`
output by hand (see README)."""
import os
import struct
import subprocess
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
TOOLS = os.path.join(HERE, "..", "tools")
sys.path.insert(0, TOOLS)
import package  # noqa: E402
import pio_version  # noqa: E402

PACKAGE = os.path.join(TOOLS, "package.py")


def fake_app_image(version):
    """Smallest thing image_info.inspect() accepts: 0xE9 magic, hash_appended = 0, esp_app_desc at offset 32."""
    data = bytearray(32 + 256 + 64)
    data[0] = 0xE9
    struct.pack_into("<I", data, 32, 0xABCD5432)
    data[32 + 16:32 + 16 + len(version)] = version.encode("ascii")
    data[32 + 48:32 + 48 + 14] = b"swarm-esp32-fw"
    return bytes(data)


def make_build_dir(root, version):
    d = os.path.join(root, "build")
    os.makedirs(d)
    for name, content in (("bootloader.bin", b"\xe9" + bytes(63)), ("partitions.bin", bytes(64)),
                          ("firmware.bin", fake_app_image(version))):
        with open(os.path.join(d, name), "wb") as fh:
            fh.write(content)
    return d


def run(*args):
    r = subprocess.run([sys.executable, PACKAGE, *args], capture_output=True, text=True)
    return r.returncode, r.stdout + r.stderr


class RefuseMeshtest(unittest.TestCase):
    def test_function_by_env_name(self):
        with self.assertRaises(SystemExit) as cm:
            package.refuse_meshtest("esp32dev_meshtest")
        self.assertIn("test-only", str(cm.exception))

    def test_function_by_fw_string(self):
        with self.assertRaises(SystemExit):
            package.refuse_meshtest("esp32dev", "c3e5b1d-meshtest")
        with self.assertRaises(SystemExit):
            package.refuse_meshtest("esp32dev", "v1.2.3-4-gabcdef0-dirty-meshtest")

    def test_release_is_not_refused(self):
        package.refuse_meshtest("esp32dev")
        package.refuse_meshtest("esp32dev", "c3e5b1d")
        package.refuse_meshtest("esp32dev", "c3e5b1d-dirty")
        package.refuse_meshtest("esp32dev", "v0.2.0-meshtester")      # only the exact suffix counts

    def test_suffix_survives_the_31_character_cut(self):
        long_desc = "v10.20.30-1234-g0123456789abcdef-dirty"
        self.assertEqual(len(pio_version.shorten(long_desc + pio_version.MESHTEST_SUFFIX)), 31)
        self.assertTrue(pio_version.shorten(long_desc + pio_version.MESHTEST_SUFFIX).endswith(pio_version.MESHTEST_SUFFIX))


class CommandLine(unittest.TestCase):
    def test_env_meshtest_refused_before_anything_is_read(self):
        with tempfile.TemporaryDirectory() as t:
            code, out = run("--env", "esp32dev_meshtest", "--out", os.path.join(t, "out"))
            self.assertNotEqual(code, 0)
            self.assertIn("refusing to package env 'esp32dev_meshtest'", out)
            self.assertFalse(os.path.exists(os.path.join(t, "out")))

    def test_meshtest_image_refused_even_with_allow_stale(self):
        with tempfile.TemporaryDirectory() as t:
            b = make_build_dir(t, "c3e5b1d-meshtest")
            for extra in ([], ["--allow-stale"]):
                code, out = run("--build-dir", b, "--out", os.path.join(t, "out"), *extra)
                self.assertNotEqual(code, 0, out)
                self.assertIn("refusing to package a test-only image", out)
                self.assertFalse(os.path.exists(os.path.join(t, "out", "firmware.bin")))

    def test_the_real_meshtest_build_is_refused_when_present(self):
        real = os.path.join(HERE, "..", ".pio", "build", "esp32dev_meshtest")
        if not os.path.isfile(os.path.join(real, "firmware.bin")):
            self.skipTest("esp32dev_meshtest not built")
        with tempfile.TemporaryDirectory() as t:
            code, out = run("--build-dir", real, "--out", os.path.join(t, "out"), "--allow-stale")
            self.assertNotEqual(code, 0)
            self.assertIn("test-only image", out)
            self.assertFalse(os.path.exists(os.path.join(t, "out", "firmware.bin")))

    def test_a_release_image_still_packages(self):
        """Positive control: the refusal is not a blanket failure. A synthetic non-meshtest image gets through."""
        if not package.glob.glob(os.path.expanduser("~/.platformio/packages/tool-esptoolpy*/esptool.py")):
            self.skipTest("esptool not installed")
        with tempfile.TemporaryDirectory() as t:
            b = make_build_dir(t, "c3e5b1d")
            code, out = run("--build-dir", b, "--out", os.path.join(t, "out"), "--allow-stale")
            self.assertEqual(code, 0, out)
            self.assertTrue(os.path.isfile(os.path.join(t, "out", "firmware.bin")))
            with open(os.path.join(t, "out", "VERSION")) as fh:
                self.assertEqual(fh.read().strip(), "c3e5b1d")


if __name__ == "__main__":
    unittest.main(verbosity=2)
