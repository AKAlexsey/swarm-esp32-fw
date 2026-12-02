# swarm-esp32-fw

ESP32 gateway firmware for the swarm drones (Track C). A Raspberry Pi talks to it over UART0 with JSON lines and
updates it over the same UART (binary OTA frames, rollback). Wire contract: `esp32_uart_protocol.md` v1
(`Swarm_Intelligence/docs/contracts/`, architect-owned, never edited here).

Board: DOIT ESP32 DevKit V1 (ESP32-WROOM-32, 4 MB flash). Framework: PlatformIO + ESP-IDF 5.5.3
(`platform = espressif32@6.13.0`, gcc 14.2). **No Wi-Fi / ESP-NOW is initialised**; UART0 carries only contract
messages (plus the ROM boot banner, which cannot be silenced on an ESP32).

## Layout

| Path | What |
|---|---|
| `components/link/` | **Pure C**, no ESP-IDF: CRC-32, input splitter (`sw_lp`), strict JSON (`sw_mj`), command validation (`sw_cmd`), writers (`sw_fmt`), OTA decisions (`sw_otl`), protocol session (`sw_session`, hardware via a `sw_hal_t` vtable) |
| `components/identity/` | fw / MAC / reset reason, drone id in NVS, per-slot image hash |
| `components/ota/` | `esp_ota_*` backend, mbedTLS SHA-256, 30 s rollback deadline |
| `src/` | `app_main`, UART0 HAL |
| `test/` | host unit tests (gcc, ASan/UBSan) + a host simulator |
| `tools/` | `smoke.py`, `ota_send.py`, `package.py`, `image_info.py`, `pio_version.py` |
| `partitions.csv`, `sdkconfig.defaults` | 4 MB map, rollback, silent console |

## Toolchain (repo-local, nothing system-wide)

PlatformIO's ESP-IDF Python dependencies do not build on Python 3.14 (`pydantic-core`), so use Python 3.9-3.13:

```bash
python3.12 -m venv .venv && .venv/bin/pip install -r requirements.txt
# only have 3.14?  pip install --user uv && uv python install 3.12 && uv venv --python 3.12 .venv \
#                  && uv pip install --python .venv/bin/python -r requirements.txt
```
The first `pio run` downloads the toolchain and ESP-IDF into `~/.platformio` (about 1.5 GB).

## Build, test, package

```bash
.venv/bin/pio run            # or: make build   -> .pio/build/esp32dev/firmware.bin
make test                    # host unit tests (incl. ota_backend.c against fake ESP-IDF headers), ~3 s
make sim-check               # tools/smoke.py + tools/ota_send.py (all fault modes) against the host simulator
make package                 # dist/{firmware.bin,firmware-merged.bin,VERSION,SHA256SUMS}
```
`make package` reads the version out of the image, refuses a stale or `-dirty` build and never touches a serial
port. Publishing to `swarm-coord/firmware/esp32/` is a separate step, done only after the hardware milestones.

If you change `sdkconfig.defaults`, delete `sdkconfig.esp32dev` (the generated copy wins over the defaults).

### The `fw` version

`fw` = `git describe --tags --dirty --always` (no tag: just the abbreviated hash, `-dirty` if there are tracked
changes or untracked files; `nogit` without a repository), kept to the last 31 characters. `tools/pio_version.py`
is a PlatformIO `pre:` script: on **every** `pio run` it rewrites `version.txt` (ESP-IDF's `PROJECT_VER` source) and,
if the string changed, removes the CMake cache so PlatformIO reconfigures. No manual clean is ever needed.
Check any image with `python3 tools/image_info.py .pio/build/esp32dev/firmware.bin`.

## Design notes (what review should look at)

* **Partitions** (`partitions.csv`): nvs 0x9000/0x4000, otadata 0xd000/0x2000, phy_init 0xf000/0x1000,
  ota_0 0x10000/0x1F0000, ota_1 0x200000/0x1F0000, no factory app (the largest legal size: slots are 64 KB aligned).
* **Silence on UART0**: `ESP_CONSOLE_NONE` (ESP-IDF then removes the ROM `printf` channels), bootloader and app log
  level NONE with `LOG_MAXIMUM_EQUALS_DEFAULT` (log macros compile to nothing), `PANIC_SILENT_REBOOT`,
  silent assertions. A panic, the task watchdog (`ESP_TASK_WDT_PANIC`) and the interrupt watchdog all reboot.
* **UART**: driver on UART0, 16 KB RX ring, ISR in IRAM (`UART_ISR_IN_IRAM` + `ESP_INTR_FLAG_IRAM`) so reception
  survives flash writes, no TX ring (writes block until the bytes are in the FIFO, so `uart_wait_tx_done` is exact).
  One link task, 8 KB stack, every large buffer static.
* **OTA**: `esp_ota_begin(OTA_WITH_SEQUENTIAL_WRITES)`; frames are only written when `seq == expected`; the SHA-256
  is computed incrementally over exactly the written bytes. Commit order: `esp_ota_end` -> store hash in NVS ->
  `esp_ota_set_boot_partition` -> read the boot partition back; any failure restores the boot partition, drops the
  stored hash and answers `ota_error write`. Every failing path calls `esp_ota_abort`, waits for TX to drain and
  returns to 115200.
* **Reported sha256**: after an OTA the stored hash of the *file*. It is stored together with
  `esp_partition_get_sha256()` of that slot, so a later USB flash of the slot makes the entry stale and it is
  ignored. Read only through the running partition. Nothing stored: `""` (see "Open on hardware").
* **30 s rule**: an `esp_timer` armed at boot when the image is `PENDING_VERIFY`; it runs on the esp_timer task, not
  the link task, so UART activity or a wedged link loop cannot defer or block it. Note the bootloader also rolls
  back on *any* reset of an unconfirmed image (including the `reboot` command).

### Contract gaps and the choice made (each is also a `Q:` on the board)

| Situation | Choice |
|---|---|
| JSON that is valid but not an object (`[]`, `5`), or a line that is not JSON | `error` / `bad_json` |
| `cmd` missing or not a string | `error` / `bad_arg`, `field:"cmd"` (no `cmd` echoed) |
| `rid` present but not an integer 0..2^31-1 | `error` / `bad_arg`, `field:"rid"`; the command is **not** executed |
| `rid` handling | a valid `rid` is copied into every direct reply, error replies included; not into `ota_ack`/`ota_nak` or asynchronous events |
| Echoed unknown `cmd` name | JSON-escaped, cut at 64 input bytes on a UTF-8 boundary, so a reply never exceeds 512 B |
| Blank / whitespace-only line | ignored, no reply |
| `ota_begin` required fields | all four (`size`, `sha256`, `baud`, `chunk`); missing / wrong type -> `bad_arg` + field |
| `chunk` outside 256..4096 | `bad_arg`, `field:"chunk"`; `C' = C` (never raised) |
| `sha256` not 64 lower-case hex | `bad_arg`, `field:"sha256"` |
| `size` not in 1..slot size | `ota_error` / `size` (as the contract says) |
| `baud` < 115200 | `ota_error` / `baud`; otherwise `B'` = greatest of 115200/230400/460800/921600 that is <= `B` |
| `ota_begin` while the running image is still pending verify | `ota_error` / `begin` (`esp_ota_begin` would fail with `ESP_ERR_OTA_ROLLBACK_INVALID_STATE`) |
| `ota_begin` during an OTA | `ota_error` / `busy`, the running transfer is untouched |
| Frame with `seq == expected` but wrong length (short and not the last, or beyond `size`) | fatal: abort, `ota_error` / `size` |
| `ota_end` with nothing running | `ota_error` / `begin` |
| `ota_abort` with nothing running | `ota_aborted` (idempotent) |
| `ota_end`: image fails `esp_ota_end` validation although size and sha matched | `ota_error` / `write` |
| `ota_confirm` fails inside ESP-IDF | `ota_error` / `write` |
| `set_id` cannot be persisted (NVS unavailable) | `error` / `storage`, `cmd:"set_id"`; the id in memory is unchanged |
| `reboot` during an OTA | the OTA is aborted first, then `rebooting` |
| Invalid UTF-8, `\u0000`, lone surrogate in a JSON string | `bad_json` |

## Hardware procedure (run once on the laptop ESP32; repeat it exactly like this)

**Stop and get the user's confirmation first** that the ESP32 is disconnected from the Pi harness (VIN, TX/RX, EN, GND)
and powered only from the laptop USB (coordination section 7), and that nothing else holds the port
(`fuser /dev/ttyUSB0` prints nothing; no Arduino IDE / serial monitor). Always pass the port explicitly; no tool has a
default. `PORT=/dev/ttyUSB0` below is the port the user confirmed.

```bash
ESPTOOL=~/.platformio/packages/tool-esptoolpy/esptool.py     # ships with PlatformIO (esptool v4: flash_id)
.venv/bin/python $ESPTOOL --port $PORT flash_id              # chip, MAC, flash size (expect ESP32, 4MB) - stop if not
.venv/bin/pio run -t erase --upload-port $PORT               # erase once
.venv/bin/pio run -t upload --upload-port $PORT              # bootloader + partitions + blank otadata + app
# or: .venv/bin/python $ESPTOOL --port $PORT write_flash 0x0 dist/firmware-merged.bin   (also blanks nvs/otadata)
.venv/bin/python tools/smoke.py --port $PORT                 # C1: hello timing, every section-4 message, set_id persistence
.venv/bin/python tools/devinfo.py --port $PORT               # one-screen status: which image runs (fw, partition, ota_pending)
.venv/bin/python tools/ota_send.py --port $PORT --image <other>.bin --baud 460800          # C2 self-test (confirms)
.venv/bin/python tools/ota_send.py --port $PORT --image ... --baud 921600 --chunk 4096
.venv/bin/python tools/ota_send.py --port $PORT --image ... --fault corrupt|bad-crc|dup|skip|abort|silence
.venv/bin/python tools/ota_send.py --port $PORT --image ... --no-confirm        # expects rollback ~30 s later
```
**Re-flashing over USB: erase otadata first.** After an OTA the boot slot in `otadata` is usually `ota_1`. An app-only
USB write into `ota_0` (`esptool write_flash 0x10000 ...`) leaves `otadata` pointing at `ota_1`, so the OLD image
keeps booting and the new one never runs (checked on hardware: wrote `cd46ef2` to `ota_0`, `hello` still said
`fc57e91` / `ota_1`; `esptool erase_region 0xd000 0x2000` fixed it). `pio run -t upload` and the merged image rewrite
`otadata` blank themselves; for anything else erase `otadata` (or run `pio run -t erase`) first.

To test OTA you need a second image with a different `fw`: commit a trivial change and rebuild (keep the `firmware.bin`
of each).

**The USB-serial chip resets the board every time a port is opened** (DTR/RTS pulse EN, also when the tool sets both
lines low). Consequences: every tool run starts with a fresh boot (`uptime_ms` about 270 ms in the first `info`), and
**an unconfirmed OTA image is rolled back by any reset**: closing and re-opening the port between `hello` and
`ota_confirm` (or `reboot`, or an EN pulse) boots the old image again (measured, see below). Keep one process
connected from `ota_ok` to `ota_confirmed`, as `ota_send.py` does. On the Pi the reset is GPIO23, not the port open.

`smoke.py` resets the board through RTS/DTR (RTS=EN, DTR=GPIO0 kept high) the way the DOIT USB-serial circuit expects;
`--reset none` skips that (simulator, or a board that must not be reset). Only genuine ROM boot lines within 1 s after
a reset it caused count as banner, anything else on UART0 that is not a JSON object fails the run.

### Cable-pull test (spec acceptance d) - manual, needs a person at the board

Needs two images with different `fw` (X running, Y to be sent) and the ESP32 on laptop USB only.
```bash
PORT=/dev/ttyUSB0
.venv/bin/python tools/devinfo.py --port $PORT            # note fw / partition of the running image X
.venv/bin/python tools/ota_send.py --port $PORT --image Y.bin --baud 460800 | grep -E "ota_ack\",\"seq\":(8|9)[0-9]"
# the transfer takes ~13 s and prints one ota_ack per frame (190 frames); when seq 90..100 scrolls by, PULL THE USB CABLE.
# Wait 5 s, plug it back in, then:
.venv/bin/python tools/devinfo.py --port $PORT            # expect: fw/partition of X, ota_pending=False, reset=poweron
.venv/bin/python tools/ota_send.py --port $PORT --image Y.bin --baud 460800   # and a complete OTA must still work
```
Pass: after the re-plug the device boots X (`hello.fw`/`partition` unchanged, `ota_pending` false), `info` answers,
and the full OTA afterwards ends with `RESULT PASS`. Expected mechanism: `otadata` is only switched in
`ota_be_commit` after the whole image was validated, so a cut transfer never changes the boot slot.

### Host-only checks (no hardware at all)

`make sim-check` builds `test/hostsim.c` - the *real* `components/link` code behind a pseudo-terminal with two simulated
slots, NVS id, pending-verify and the rollback deadline - and runs the tools against it, so the tools are tested
against the actual parser/OTA logic. It cannot say anything about flash timing, UART overruns or the bootloader.

## Measured on hardware (ESP32-D0WD-V3 rev 3.1, MAC 8C:94:DF:60:CD:A4, 40 MHz crystal, 4 MB flash 5e/4016, 3.3 V)

1. **Contract 5.6, `esp_partition_get_sha256(running)` vs `sha256sum firmware.bin`: NOT equal.** For a USB-flashed image
   the partition digest is the image's *appended* digest (sha256 of the file minus its last 32 bytes):
   `7d668852...7126` vs `sha256sum` `28a365c6...b54e` (throwaway build with `IDENTITY_REPORT_PARTITION_SHA=1`, not
   committed). So an image without a stored hash reports `"sha256":""` (the default, `IDENTITY_REPORT_PARTITION_SHA 0`);
   after an OTA the reported value is the stored file hash and equals `sha256sum firmware.bin`.
   The bytes written by `pio run -t upload` are identical to `firmware.bin` (`esptool read_flash` + `cmp`).
2. Reset to `hello`: 0.19 s after releasing EN (0.29 s counted from asserting RTS). The ROM banner at 115200 is clean
   (`ets ... entry 0x40080560`, ends with a newline, no glue to `hello`), nothing else is printed. `smoke.py`: 68 checks,
   0 failures.
3. OTA (1 KB chunks at 460800: 190 frames, about 57 ms each, 12.8 s from `ota_begin` to `ota_end`; 4 KB chunks at
   921600: 6.4 s; no NAK or retry in either). `ota_ready` 49-89 ms after `ota_begin`; `ota_ok` 0.22 s after `ota_end`;
   `hello` 0.22 s after `ota_ok`; `ota_confirmed` 60 ms after `ota_confirm`. A confirmed OTA takes 13.8 s (460800) or 7.5 s
   (921600) in total, including the final `info`.
4. Rollback: an unconfirmed image is rolled back 30.0 s after its `hello` (30.2 s after the reset), also as the very
   first OTA on blank otadata (the bootloader wrote `otadata[0]=ota_0` VALID on first boot, so a previous image exists).
   Any reset of an unconfirmed image (reboot command or EN pulse) rolls back at once; `hello` then shows the old
   `partition`, `ota_pending:false`, `reset` = `sw` / `poweron`.
5. Reset reasons seen: `poweron` (EN pulse), `sw` (reboot command, OTA, rollback).

## Still open on hardware

1. That nothing but the ROM banner reaches UART0 on a panic / watchdog / brownout (configuration and source say so; no
   safe way to provoke it with this firmware).
2. The cable-pull during an OTA (spec acceptance d, procedure above) and conformance with Track B's `esp32ctl`.
