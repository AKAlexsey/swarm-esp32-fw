#!/usr/bin/env python3
"""Firmware version string (`fw`) from git, refreshed on every build.

* `git describe --tags --dirty --always` -> e.g. "v0.1.0-3-ga1b2c3d-dirty", or just "a1b2c3d" without tags.
* Untracked files (not ignored) also count as dirty, so a new unstaged source file cannot masquerade as a clean build.
* No git / no commit yet: "nogit".
* esp_app_desc.version holds 31 usable characters: if the string is longer, the TAIL is kept, so the commit hash
  and the -dirty marker (what makes it unique) always survive.

PlatformIO runs this file as a `pre:` extra script on EVERY `pio run`. It writes `version.txt` (ESP-IDF's
PROJECT_VER source) and, when the content changed, deletes the CMake cache so PlatformIO re-runs the CMake
configure step: CMake itself would otherwise keep the version of the first configure.

CLI:  python3 tools/pio_version.py            print the version
      python3 tools/pio_version.py --write    also (re)write version.txt
"""
import os
import subprocess
import sys

MAX_LEN = 31
try:
    ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
except NameError:  # SCons executes extra scripts without __file__; _pio_pre_script passes the real root
    ROOT = os.getcwd()


def _git(root, *args):
    try:
        r = subprocess.run(["git", "-C", root, *args], capture_output=True, text=True, timeout=30)
    except (OSError, subprocess.SubprocessError):
        return None
    return r.stdout.strip() if r.returncode == 0 else None


def shorten(version, max_len=MAX_LEN):
    return version if len(version) <= max_len else version[-max_len:].lstrip("-.")


def compute_version(root=ROOT):
    desc = _git(root, "describe", "--tags", "--dirty", "--always")
    if not desc:
        return "nogit"
    status = _git(root, "status", "--porcelain", "--untracked-files=normal")
    if status and not desc.endswith("-dirty"):
        desc += "-dirty"
    return shorten(desc)


def write_version(root=ROOT):
    """Returns (version, changed)."""
    version = compute_version(root)
    path = os.path.join(root, "version.txt")
    try:
        with open(path, encoding="ascii") as fh:
            old = fh.read().strip()
    except OSError:
        old = None
    if old != version:
        with open(path, "w", encoding="ascii") as fh:
            fh.write(version + "\n")
    return version, old != version


def _pio_pre_script(env):  # pragma: no cover - runs inside SCons
    root = env.subst("$PROJECT_DIR")
    version, changed = write_version(root)
    if changed:
        cache = os.path.join(env.subst("$BUILD_DIR"), "CMakeCache.txt")
        if os.path.isfile(cache):
            os.remove(cache)
    print("swarm-esp32-fw version: %s%s" % (version, " (changed, CMake will reconfigure)" if changed else ""))


if "Import" in globals():  # executed by PlatformIO (SCons) as an extra script
    Import("env")  # type: ignore  # noqa: F821
    _pio_pre_script(env)  # type: ignore  # noqa: F821

if __name__ == "__main__":
    if "--write" in sys.argv:
        print(write_version()[0])
    else:
        print(compute_version())
