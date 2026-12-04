#!/usr/bin/env python3
"""Package a finished build into dist/ (or --out DIR), ready to be published to swarm-coord/firmware/esp32/.

Writes:   firmware.bin          app image (what ota_begin sends; 0x10000 slot)
          firmware-merged.bin   bootloader@0x1000 + partitions@0x8000 + app@0x10000, padded from 0x0 (first USB flash: write_flash 0x0)
          VERSION               the `fw` string read OUT OF THE IMAGE (esp_app_desc.version)
          SHA256SUMS            `sha256sum -c` compatible
It only reads .pio/build/<env>/ ; it never touches a serial port and never publishes anything.
Refuses a stale build (image version != current git version) unless --allow-stale.
Refuses the test-only radio-test image (env esp32dev_meshtest, `fw` ending in "-meshtest"), ALWAYS: --allow-stale does
not lift that. Such an image must never reach swarm-coord/firmware/esp32/ or a drone.
"""
import argparse
import glob
import hashlib
import os
import shutil
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
import image_info  # noqa: E402
import pio_version  # noqa: E402


def refuse_meshtest(env, version=None):
    """SystemExit for the test-only image: judged by the env name first, then by the `fw` string read out of the image."""
    if env.endswith(pio_version.MESHTEST_ENV_SUFFIX):
        raise SystemExit("refusing to package env %r: it is the test-only mesh radio test build and must never be "
                         "published or flashed to a drone" % env)
    if version is not None and version.endswith(pio_version.MESHTEST_SUFFIX):
        raise SystemExit("refusing to package a test-only image (fw=%r ends in %r): it must never be published or "
                         "flashed to a drone" % (version, pio_version.MESHTEST_SUFFIX))


def find_esptool():
    cands = glob.glob(os.path.expanduser("~/.platformio/packages/tool-esptoolpy*/esptool.py"))
    if not cands:
        raise SystemExit("esptool.py not found in ~/.platformio/packages (run `pio run` once)")
    return sorted(cands)[-1]


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, "rb") as fh:
        for blk in iter(lambda: fh.read(1 << 20), b""):
            h.update(blk)
    return h.hexdigest()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--env", default="esp32dev")
    ap.add_argument("--out", default=os.path.join(ROOT, "dist"))
    ap.add_argument("--build-dir", help="default: .pio/build/<env>")
    ap.add_argument("--allow-stale", action="store_true")
    a = ap.parse_args()

    refuse_meshtest(a.env)
    build = a.build_dir or os.path.join(ROOT, ".pio", "build", a.env)
    parts = {
        "bootloader": os.path.join(build, "bootloader.bin"),
        "partitions": os.path.join(build, "partitions.bin"),
        "app": os.path.join(build, "firmware.bin"),
    }
    for k, p in parts.items():
        if not os.path.isfile(p):
            raise SystemExit("missing %s (%s): run `pio run` first" % (k, p))

    info = image_info.inspect(parts["app"])
    refuse_meshtest(a.env, info["version"])
    want = pio_version.compute_version(ROOT)
    if info["version"] != want and not a.allow_stale:
        raise SystemExit("stale build: image says fw=%r, git says %r. Run `pio run` again." % (info["version"], want))
    if "dirty" in info["version"] and not a.allow_stale:
        raise SystemExit("refusing to package a dirty build (fw=%r); commit first" % info["version"])

    os.makedirs(a.out, exist_ok=True)
    app_out = os.path.join(a.out, "firmware.bin")
    merged_out = os.path.join(a.out, "firmware-merged.bin")
    shutil.copyfile(parts["app"], app_out)
    subprocess.run([sys.executable, find_esptool(), "--chip", "esp32", "merge_bin", "-o", merged_out,
                    "--flash_mode", "keep", "--flash_freq", "keep", "--flash_size", "keep",
                    "0x1000", parts["bootloader"], "0x8000", parts["partitions"], "0x10000", parts["app"]],
                   check=True, stdout=subprocess.DEVNULL)
    with open(os.path.join(a.out, "VERSION"), "w", encoding="ascii") as fh:
        fh.write(info["version"] + "\n")
    with open(os.path.join(a.out, "SHA256SUMS"), "w", encoding="ascii") as fh:
        for name in ("firmware.bin", "firmware-merged.bin"):
            fh.write("%s  %s\n" % (sha256_file(os.path.join(a.out, name)), name))
    print("packaged fw=%s into %s" % (info["version"], a.out))
    print(open(os.path.join(a.out, "SHA256SUMS")).read(), end="")
    return 0


if __name__ == "__main__":
    sys.exit(main())
