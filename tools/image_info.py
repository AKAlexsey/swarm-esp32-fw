#!/usr/bin/env python3
"""Inspect an ESP32 app image (firmware.bin) without any ESP tooling.

Prints the esp_app_desc version/project/IDF version, the size, and the three hashes that matter for the
contract section 5.6 question "is esp_partition_get_sha256() == sha256sum firmware.bin?":

  file_sha256      sha256 of the whole file                      (what the Pi sends in ota_begin / sha256sum)
  appended_digest  the last 32 bytes of the file (hash_appended) (what esp_partition_get_sha256() returns)
  body_sha256      sha256 of the file minus those 32 bytes       (the appended digest MUST equal this)

Usage: image_info.py FILE [--json] [--field version|file_sha256|...]
"""
import hashlib
import json
import struct
import sys

APP_DESC_MAGIC = 0xABCD5432
APP_DESC_OFFSET = 32          # 24 byte image header + 8 byte first segment header


def _cstr(b):
    return b.split(b"\0", 1)[0].decode("ascii", "replace")


def inspect(path):
    with open(path, "rb") as fh:
        data = fh.read()
    if len(data) < APP_DESC_OFFSET + 256 or data[0] != 0xE9:
        raise SystemExit("%s: not an ESP32 app image" % path)
    hash_appended = data[23]
    magic, = struct.unpack_from("<I", data, APP_DESC_OFFSET)
    if magic != APP_DESC_MAGIC:
        raise SystemExit("%s: esp_app_desc magic not found at 0x%x" % (path, APP_DESC_OFFSET))
    d = data[APP_DESC_OFFSET:APP_DESC_OFFSET + 256]
    info = {
        "file": path,
        "size": len(data),
        "version": _cstr(d[16:48]),
        "project_name": _cstr(d[48:80]),
        "idf_ver": _cstr(d[112:144]),
        "hash_appended": hash_appended,
        "file_sha256": hashlib.sha256(data).hexdigest(),
    }
    if hash_appended:
        info["appended_digest"] = data[-32:].hex()
        info["body_sha256"] = hashlib.sha256(data[:-32]).hexdigest()
        info["appended_digest_matches_body"] = info["appended_digest"] == info["body_sha256"]
        info["appended_digest_equals_file_sha256"] = info["appended_digest"] == info["file_sha256"]
    return info


def main(argv):
    args = [a for a in argv[1:] if not a.startswith("--")]
    if len(args) < 1:
        print(__doc__)
        return 2
    info = inspect(args[0])
    if "--field" in argv:
        print(info[argv[argv.index("--field") + 1]])
    elif "--json" in argv:
        print(json.dumps(info, indent=2))
    else:
        for k, v in info.items():
            print("%-36s %s" % (k, v))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
