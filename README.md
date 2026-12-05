# swarm-esp32-fw

ESP32 gateway firmware for the swarm drones (Track C). A Raspberry Pi talks to it over UART0 with JSON lines and
updates it over the same UART (binary OTA frames, rollback). Since F2 it also speaks **protocol v2**: the ESP-NOW mesh
commands and events (`proto` 2, `caps` `["ota","mesh"]`). Wire contract: `esp32_uart_protocol.md` v1 + v2
(`Swarm_Intelligence/docs/contracts/`, architect-owned, never edited here).

Board: DOIT ESP32 DevKit V1 (ESP32-WROOM-32, 4 MB flash). Framework: PlatformIO + ESP-IDF 5.5.3
(`platform = espressif32@6.13.0`, gcc 14.2). The ESP-NOW mesh runs in its own task (`components/mesh_esp`, F3a); the
**release build (`env:esp32dev`) adds no UART0 output**: UART0 carries only contract messages (plus the ROM boot banner,
which cannot be silenced on an ESP32). `env:esp32dev_meshtest` is a TEST-ONLY image, see "Mesh test build".

## Layout

| Path | What |
|---|---|
| `components/link/` | **Pure C**, no ESP-IDF: CRC-32, input splitter (`sw_lp`), strict JSON (`sw_mj`), command validation (`sw_cmd`), writers (`sw_fmt`), OTA decisions (`sw_otl`), protocol session (`sw_session`, hardware via a `sw_hal_t` vtable), and the v2 UART/mesh adapter (`sw_mesh_uart`: command ring, line queues, validation of radio data, OTA pause) |
| `components/identity/` | fw / MAC / reset reason, drone id in NVS, per-slot image hash |
| `components/mesh/` | **Pure C**, no ESP-IDF, no Wi-Fi: ESP-NOW mesh core behind `sw_mesh_hal_t` / `sw_mesh_sink_t` vtables: air frame codec (`sw_air`), peer table (`sw_peers`), engine (`sw_mesh`), config (`sw_mesh_cfg`), time base (`sw_timebase`), empty ranging module (`sw_ranging`) |
| `components/mesh_esp/` | ESP-IDF glue that runs the engine on the ESP-NOW radio (bring-up, callbacks, the mesh task, the command API); `mesh_dbg.c` is the test-only UART0 reporter, compiled only with `SW_MESHTEST=1` |
| `components/ota/` | `esp_ota_*` backend, mbedTLS SHA-256, 30 s rollback deadline |
| `src/` | `app_main`, UART0 HAL, `mesh_link.c` (the adapter's lock and wiring to the mesh task and the link task) |
| `test/` | host unit tests (gcc, ASan/UBSan) + a host simulator |
| `tools/` | `smoke.py` (v1), `smoke_v2.py` (v2), `pair_v2.py` (two-board UART v2 acceptance, release image), `ota_send.py`, `package.py`, `image_info.py`, `pio_version.py`, `devinfo.py`, `meshtest.py` (two-board radio test) |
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
make test                    # host unit tests (link + mesh + UART v2, incl. ota_backend.c against fake ESP-IDF headers), ~6 s
make fuzz [FUZZ_ITER=n]      # only the fuzzers: mesh decoder / on_radio_rx (n each) and the UART v2 session+adapter (n/5), 1e6 by default
make -C test coverage        # gcov line/branch coverage of components/mesh/ (test/build_cov/*.gcov)
make -C test coverage-link   # the same for components/link/ (all host tests, test/build_cov_link/)
make sim-check               # tools/smoke.py, smoke_v2.py, ota_send.py (all fault modes) and esp32ctl against the host simulator, ~4 min
make build-meshtest          # the TEST-ONLY radio-test image, .pio/build/esp32dev_meshtest (never flash it to a drone)
make tools-test              # tools/package.py refuses the meshtest image; tools/meshtest.py against fake boards (~1 min); tools/smoke_v2.py against a fake UART
make package                 # dist/{firmware.bin,firmware-merged.bin,VERSION,SHA256SUMS}
```
`make package` reads the version out of the image, refuses a stale or `-dirty` build and never touches a serial
port. Publishing to `swarm-coord/firmware/esp32/` is a separate step, done only after the hardware milestones.

If you change `sdkconfig.defaults`, delete `sdkconfig.esp32dev` and `sdkconfig.esp32dev_meshtest` (the generated copies win over the defaults).

### The `fw` version

`fw` = `git describe --tags --dirty --always` (no tag: just the abbreviated hash, `-dirty` if there are tracked
changes or untracked files; `nogit` without a repository), kept to the last 31 characters. `tools/pio_version.py`
is a PlatformIO `pre:` script: on **every** `pio run` it rewrites `version.txt` (ESP-IDF's `PROJECT_VER` source) and,
if the string changed, removes the CMake cache so PlatformIO reconfigures. No manual clean is ever needed.
Check any image with `python3 tools/image_info.py .pio/build/esp32dev/firmware.bin`.
The test-only env writes its own `version.meshtest.txt` (the same string plus `-meshtest`, kept inside the 31
characters), so the two envs never rewrite each other's file and a test image can never report the `fw` of a release.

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

## Mesh core (`components/mesh/`, task F1)

Pure C11 behind two vtables, so the same code runs on the ESP32 (ESP-NOW glue, task F3) and in `make test`. Nothing here
initialises Wi-Fi or touches UART0, and nothing speaks the Pi contract: the mesh reports through `sw_mesh_sink_t`
callbacks and is driven by a C API (`sw_mesh_init`, `_on_radio_rx`, `_on_send_status`, `_tick`, `_set_id`,
`_set_state`, `_send`, `_broadcast`, the peer read API, `_counters`). The UART v2 JSON is task F2.
`sw_mesh_t` uses fixed storage for 16 peers, their held state blobs and 24 pending statuses (6744 bytes in the 64-bit host build).

### Air protocol (ESP-NOW payload, firmware to firmware; air version 2)

Little endian, written and read field by field (never a struct cast). Whole frame at most **250 bytes** (the ESP-NOW v1
limit). The sender is identified by the source MAC the radio reports, so the MAC is not in the frame.

| Offset | Len | Field | Meaning |
|---|---|---|---|
| 0 | 2 | `swarm_id` | u16, default `0x5357`. Another value: dropped, counted (`rx_bad_swarm`) |
| 2 | 1 | `version` | `2`. Anything else: dropped, counted (`rx_bad_version`) |
| 3 | 1 | `type` | see below. Unknown: dropped, counted (`rx_bad_type`) |
| 4 | 1 | `flags` | `0x01` UNICAST (MSG addressed to one peer), `0x02` TIME_VALID (ANNOUNCE: sender's mesh time is synchronised) |
| 5 | 2 | `seq` | u16 per sender, see below |
| 7 | 1 | `id_len` | 0..16 |
| 8 | `id_len` | sender id | `[A-Z0-9_]`, no NUL; present in every frame |
| `8 + id_len` | n | payload | n = frame length minus header; conservative max 226 (`SW_AIR_PAYLOAD_MAX`) |

| `type` | Name | Payload |
|---|---|---|
| `0x01` | ANNOUNCE | `mesh_time` u32 and `caps` u16, exactly 6 bytes; sender id is already in the header. Total 14..30 bytes |
| `0x02` | STATE | `age_ms` u16 followed by opaque blob, up to 224 bytes. With a 16-character id and the UART's 180-byte data limit: 24 + 2 + 180 = **206 bytes** |
| `0x03` | MSG | opaque, 0..226 bytes. Flag UNICAST set: one peer; clear: broadcast. The UART enforces 180 bytes |
| `0x10`..`0x1F` | reserved for ranging | opaque, handed to `sw_ranging`. Named: `0x10` RANGE_POLL, `0x11` RANGE_RESP, `0x12` RANGE_FINAL, `0x13` RANGE_REPORT, `0x14` RANGE_SCHED (schedule / slot frame); the rest count as "other" |

`seq`: ANNOUNCE, STATE and broadcast MSG share **one** per-sender counter (the broadcast stream), so a gap seen by a
receiver means lost frames. A unicast MSG carries a separate per-sender unicast counter (the MAC layer acknowledges and
retries unicast, `tx_ok` / `tx_fail` count the result). Ranging frames carry seq 0 and are not in the stream.
Receiver rules (`d = seq - last_seq` mod 2^16): `d == 0` duplicate, dropped; `1..64` accepted, `d-1` counted as lost;
up to 8 behind: a late frame (a frame never seen before is accepted, **un-counted as lost**, and only a broadcast MSG is
still delivered; late ANNOUNCE and STATE are dropped so stale data never overwrites newer data; one seen before is a
duplicate); anything else is a resync (the sender restarted), no loss counted.
Known limit: a sender that restarts while its seq is still below 8 has its first few frames treated as late/duplicate.

Examples (swarm `0x5357`): ANNOUNCE `DRONE_1`, seq 0x0102, mesh time 0x01020304, TIME_VALID, 21 bytes:
`57 53 02 01 02 02 01 07 44 52 4F 4E 45 5F 31 04 03 02 01 00 00`; STATE from id `A`, seq 3, age 40,
blob `AA BB CC`, 14 bytes: `57 53 02 02 00 03 00 01 41 28 00 AA BB CC`.
Decoding is total: any input of 0..250 bytes (and longer, rejected) gives a frame or an error code and never reads out
of bounds (fuzzed, below). `decode` then `encode` reproduces every valid input byte for byte.

### Mesh behaviour and defaults

Every tunable is in `sw_mesh_cfg_t`; the defaults and the valid ranges are macros at the top of
`components/mesh/include/sw_mesh_cfg.h` and nowhere else; `sw_mesh_cfg_validate()` returns the first bad field.
`channel` and `tx_power_dbm` are stored and validated; `mesh_esp` applies them to the radio (dBm × 4 at that boundary).

| Field | Default (range) | Why |
|---|---|---|
| `channel` | 1 (1..13) | Spec Appendix A: a fixed channel at a band edge (1 or 13). ELRS hops over the whole band, so no channel avoids it; the edge keeps ESP-NOW off the middle. F3 measures 1 against 13 |
| `tx_power_dbm` | 8 (2..20 dBm) | Reduced power for RF coexistence; the hardware driver quantises it (8 dBm reads back as 7; 2 and 3 read 0, 19 and 20 read 18: see "ESP32 glue", ESP-IDF 5.5.3) |
| `swarm_id` | `0x5357` ("SW") | Another swarm's frames are dropped |
| `announce_ms` | 1000 (200..5000) | Contract §8.1; discovery within two announce periods |
| `peer_timeout_ms` | 3000 (1000..10000, also `>= 2 x announce_ms`) | A peer becomes lost after MORE than this duration of silence; inconsistent settings are rejected atomically |
| `state_hz` | 5 (1..10) | State transmit frequency and the receiver's per-peer delivery gate |
| `state_max_age_ms` | 500 (100..5000) | Older Pi state stops broadcasting; announces continue |
| `tx_requires_id` | true | Empty id means complete radio silence and `send`/`broadcast`/`set_state` return `E_NO_ID` |
| `rssi_smooth_shift` | 2 (0..6) | `avg += (rssi - avg) / 4`; kept in 1/8 dB internally |
| `seq_gap_max` / `seq_reorder_win` | 64 / 8 (win 0..31) | A forward jump up to 64 is loss, beyond it a sender restart (resync). 8 frames of reordering is tolerated (the window is a 32-bit bitmap per peer) |
| `timebase_hold_ms` | 1000 (0..60000) | A cold-started lowest MAC waits one default announce period for a running swarm before it becomes the time origin |
| `timebase_jump_ms` / `timebase_smooth_shift` | 100 / 2 | An offset error above 100 ms is adopted at once, a smaller one is smoothed by 1/4 per announce |

Behaviour (all in `sw_mesh_tick`, safe at any cadence; at 100 ms or faster the rates are exact, a late tick sends at most
one frame per due item and re-anchors the schedule, with no catch-up burst):
* **announce** every `announce_ms` (the first tick announces), carrying the id, the mesh time and the TIME_VALID flag;
* **state** every `1/state_hz` while the last `set_state` is at most `state_max_age_ms` old; each `set_state`
  restarts the age; `set_state` with length 0 clears it;
* a **peer table** of 16 entries (`SW_PEERS_MAX`, below the ESP-NOW limit of 20 unencrypted peers) with MAC, id,
  first/last seen, last and smoothed RSSI, rx frames, stream frames, lost, duplicates, late, resyncs, unicast tx ok/fail;
* **join** on the first valid frame from a new MAC or a lost peer; **leave** after `peer_timeout_ms` of silence.
  Lost entries remain listed, with state `lost`, until their slot is reused. A full table reuses the oldest lost entry;
  active entries are never evicted;
* **id changed** when the same MAC carries another id; held state from the old identity is discarded. Late stream
  messages carrying an old identity are dropped, so a reordered packet cannot roll a peer's identity back;
* **dup id** from another MAC using an active peer's id or our own id: ignored and reported once per (MAC, id).
  A new MAC using a lost peer's id replaces that entry (board swap), with a join and no duplicate error;
* received state is gated per peer by our own `state_hz`; inside the gate the newest state replaces the held state;
* `send(dst)` rejects unknown/lost peers (`E_NO_PEER`), oversized blobs (`E_TOO_BIG`, above 226 bytes), missing own id
  (`E_NO_ID`), and a full/ambiguous pending destination (`E_QUEUE_FULL`). A rejected call uses no sequence number;
* every transmitted frame, including ANNOUNCE and STATE, occupies one of 24 static pending-status slots. Statuses
  resolve a FIFO per destination. Each destination allows only **one in-flight frame**; further API calls return
  `E_QUEUE_FULL` without transmitting. Internal ANNOUNCE/STATE collisions retry at the next tick, preserving their
  cadence (10 ms ticks recommended). API messages alone emit `on_sent`: unicast success means MAC ACK; broadcast success
  means transmitted. A failed status is reported at once; no status within `SW_CFG_SENT_TIMEOUT_MS` = 39 ms produces `tx_fail` at the next tick
  (see "The `sent` budget" below);
* **missing callback recovery is fail closed, and bounded (F2b 1b):** all outstanding frames to an ambiguous destination fail once,
  and their markers remain. New traffic to that destination returns `E_QUEUE_FULL` meanwhile; other destinations continue. A marker
  whose status is still missing `SW_CFG_STATUS_LOST_MS` = 1000 ms after its frame went to the radio is **removed** and counted
  (`tx_status_lost`), so one lost radio callback no longer silences a destination until a reboot (for the broadcast destination that
  was the whole node: no announce, no state, lost to every peer). Safe because the engine sent nothing to that destination while
  it was blocked, so no later status can belong to another frame; a status that turns up after the removal finds no marker and is
  only counted (`tx_status_nomatch`). 1000 ms: far above the radio's own timing (ESP-NOW reports within a few ms, the longest
  retry cycle is a few tens of ms) and short enough that a node that lost one status is out of the air for about one announce
  period, below the default `peer_timeout_ms` (3000). Markers never expire into a newer message's ACK;
* every dropped frame is counted by cause: own, bad length, swarm, version, type, payload, table full, duplicate, late.

**Time base** (`sw_timebase`, nothing schedules with it yet): mesh time = local ms + offset. The reference is the live
node with the lowest MAC (own MAC included); everyone else takes its offset from the reference's ANNOUNCE. A node with no
offset adopts the time of the first valid announce it hears (a new node, even one with the lowest MAC, joins the running
time instead of resetting it); with nobody heard it becomes the origin after `timebase_hold_ms`. When the reference
leaves, the next lowest MAC becomes reference and keeps its offset (no jump on that node), the others follow its next
announce, and everybody stays "synced" for one more timeout meanwhile. The offset is not corrected for the one-way
latency, so a follower lags its reference by that latency (in the simulator with a 1-2 ms air: 2 ms spread over 5 nodes);
the real figure is F3's measurement, and ranging needs hardware timestamps anyway. `sw_mesh_time_offset_ms()` exposes
the signed modular offset for UART status.

### Pin plan (UWB-ready; README only, no code)

Checked against the **DOIT ESP32 DevKit V1 (30-pin)** and the **ESP32-DevKitC V4** headers (ESP32-WROOM-32 modules; the
WROVER variants use GPIO16/17 for PSRAM). The firmware itself uses UART0 on GPIO1/3 and no other pin today.

| Signal | GPIO | Why |
|---|---|---|
| SPI SCK / MISO / MOSI (VSPI) | 18 / 19 / 23 | The native VSPI IO_MUX pins (full speed, not through the GPIO matrix); on both headers; none is a strapping pin |
| CS | 4 | VSPI's default CS is GPIO5, a strapping pin (SDIO timing at boot), so CS moves. GPIO4 is not a strapping pin, is on both headers, is an input at reset with no boot signal. (It is an ADC2 pin, irrelevant for a digital CS) |
| IRQ | 34 | Reserved in the approved contract and pin registry. Input only, no boot function, **no internal pull**: fit an external pull as required by the chosen UWB module |
| RST | 27 | A plain output, not a strapping pin, floats as an input at reset (no boot signal), on both headers. UWB reset lines are usually open-drain: drive low, then release (open-drain mode or switch to input) |
| UART2 TX / RX | 17 / 16 | The ESP-IDF default UART2 pins, free on WROOM (labelled TX2/RX2 on the DOIT board) |
| spare | 25, 26 | Left free for a module WAKEUP / EXTON line if it has one |

Never used: GPIO0, 2, 5, 12, 15 (strapping; GPIO12 selects the flash voltage and must stay unconnected), 6-11 (flash),
1 and 3 (UART0, the Pi link), 14 (outputs a PWM signal during boot), 34-39 as outputs (input only).

### Tests

`make test`: air codec (round trips of every type, the 250/251 limit, truncation, bad swarm/version/type/payload,
reserved block), peer table, engine, and a deterministic multi-node simulator (`test/mesh_sim.c`: N real engines on a
seeded air with clock offsets, loss, delay and jitter). Scenarios: 5 nodes discover each other within `2 x announce_ms`;
unicast reaches only its target; broadcast reaches everyone; 10 Hz state, +-1 over 10 s; stale state stops; a node reset
gives leave after the timeout, then a re-join; 20 % random loss measures 19.9 % (every link inside +-5 points); time base
convergence and reference handover, with clocks that wrap. `test/test_mesh_fuzz.c`: 250 000 decoder inputs and 250 000
`on_radio_rx` calls (random bytes, bit flips, truncation, extension) on exact-size heap blocks under ASan/UBSan, in about
1 s. `make -C test coverage`: 99.7–100 % of the lines in `components/mesh/` (the one uncovered line is the "cannot
encode our own frame" guard in `tx_frame`, unreachable by construction).

### Open items for F3

F1b (engine contract alignment): complete in code and host tests, including air v2, approved defaults/ranges,
empty-id silence, duplicate rejection/board swaps, persistent lost peers, state gate, send results and time offset.

F2 (UART protocol v2): complete on the laptop, see "UART protocol v2" below. Hardware (F3b) is pending.

F3a (ESP-IDF glue, code done; hardware measurements pending, see "ESP32 glue" below):
* done: Wi-Fi/ESP-NOW bring-up with channel and TX power applied, the receive/send-status queue and the mesh task that
  owns the engine, ESP-NOW peer add/remove, the command API, the real clock and own MAC;
* still to measure on two boards: channel 1 against 13, the lowest usable TX power, loss at distance, the real time base error;
* still to check on hardware: that UART0 stays silent with the radio on, and that OTA still works with the mesh running.

## UART protocol v2 (task F2)

`hello` and `info` carry `proto` 2 and `caps` `["ota","mesh"]` while the mesh runs, `["ota"]` when the radio bring-up failed (see "`caps` and the
bring-up order" below). Every v1 command answers exactly as before (`make sim-check`
and `tools/smoke.py` prove it; the only v1 test expectations that changed are those two fields of `hello`/`info`).
The commands of contract 8.1 (`mesh_config`, `send`, `set_state`, `peers`, `status`) are validated with the contract's
`bad_arg` field names and `rid` echo; the events of 8.2 (`rx`, `peer_state`, `peer`, `status`, `error` `dup_id`) come out of the
engine's sink. `range` is not sent.

### Who does what

```
 Pi --UART--> link task: sw_session parses ---------> sw_mesh_uart_submit() -> command ring (8) --+
                  ^  (v1 commands are answered here,                                              v
                  |   a mesh command during an OTA is answered `busy` here)        MESH TASK: sw_mesh_uart_cycle():
 UART0 <- ONE writer: link task polls the adapter  <--- reply queue (12 lines, 514 B) <-----------+  commands, sw_mesh_tick,
          (replies first, then events, 1 per loop)  <--- event queue (32 lines, 320 B) <--------+  5 s status; the engine's sink
                                                                                                      and sw_mesh_uart_radio_rx
```
`components/link/sw_mesh_uart.c` has all the logic and no ESP-IDF call, so `make test` runs the whole chain on a real engine.
`src/mesh_link.c` is the only platform part (a FreeRTOS mutex around queue operations, never taken in the Wi-Fi task or an ISR).
The link task is the **only** writer of UART0 and never writes mesh lines during an OTA.

### Queue sizes, drop policy and the budget (contract 9)

| Item | Size |
|---|---|
| event queue (`rx`, `peer_state`, `peer`, `status`, `dup_id`) | 32 slots x 324 B = 10 368 B; the slot holds the longest event line (301 B, `rx`) |
| reply queue (`sent`, `mesh_config`, `peers`, `status` reply, mesh `error` replies) | 12 slots x 514 B = 6 168 B |
| command ring (link task -> mesh task) | 8 x 224 B = 1 792 B |
| the whole adapter (`s_mu`, incl. scratch and the second JSON parser) | 21 144 B of RAM (release image RAM 57 788 -> 79 548 B) |

At 115200 baud the UART carries 11 520 B/s: 38 lines/s of the longest event (301 B), 44 lines/s of the contract's typical 260 B.
The contract budget is 4 peers x 5 Hz of `peer_state` (about 45 % of the link) plus messages, `status` and replies below 70 %,
that is at most 31 lines/s, so the queue sits near empty; it holds 0.8 s of the full line rate.
* **`peer_state` is the only droppable line.** Above 75 % (24 of 32 slots) the **oldest** `peer_state` line is dropped for each new one
  and counted in `uart_drops`; a new `peer_state` never takes a slot above that mark, so a flood of states cannot push out an `rx`.
* **`rx`, `sent`, `peer`, `error` and the 5 s `status` are never dropped once accepted.** They may use every slot (a queued state is
  evicted for them) and the reply queue reserves a slot for every send in flight (at most 6; a seventh answers `queue_full`).
  The 5 s `status` waits for room instead of being dropped.
* **Beyond the budget** the reliable lines are protected at the entrance: a radio frame is only handed to the engine when the event
  queue has room for what that frame can produce (3 reliable lines at most: peer lost + peer joined on an id change, and the
  `rx`); otherwise it is refused like an air loss and counted in `uart_drops` (the Pi cannot tell it from `peer_state`
  drops; it only knows the UART is overloaded). The engine tick waits while its `peer lost` lines would not fit. Nothing already
  accepted is lost. Commands wait in the ring (8 deep); a ninth is answered `busy`.
* Direct replies keep their v1 timing: v1 replies are written by the session as soon as the command is parsed, mesh replies come
  before events, and the link task writes at most one mesh line (28 ms at the longest) between two reads of the UART.

### The `sent` budget (contract 6: `sent` <= 100 ms after `send`, at the wire)

Contract 6 is measured at the Pi: from the last byte of the `send` line reaching the ESP32 to the last byte of the `sent` line leaving it
(for a unicast, `sent` follows the MAC ACK or its failure). F2a bounded only the part up to "queued"; F2b item 5 closes the rest. All the
numbers are in `components/mesh/include/sw_mesh_cfg.h`; the worst case, term by term, for a lost ACK (the radio never reports):

| Term | Worst case | Why |
|---|---|---|
| intake | 31 ms = 28 + 2 + 1 | the link task is writing a 320-byte line (`SW_CFG_WIRE_MS(320)` = 28 ms at 115200) when the last byte arrives; it then reads, and ESP-IDF's `uart_read_bytes()` **returns one read slice after the last byte it got** (it waits for more), then one loop pass |
| command | 10 ms | waits for the next cycle of the mesh task (`SW_CFG_TICK_MS`) |
| deadline | **39 ms** `SW_CFG_SENT_TIMEOUT_MS` | the engine's own deadline: no radio status after this long is `tx_fail` |
| tick | 10 ms (9 on a 1 ms clock) | the first tick at or after the deadline |
| wake | 3 ms = 2 + 1 | `sent` is queued; the link task is in a read slice (`SW_CFG_LINK_READ_MS` = 2) |
| write | 7 ms = `SW_CFG_WIRE_MS(77)` | the `sent` line itself, 77 bytes at most (limit `SW_CFG_SENT_LINE_MAX` = 80) |

Sum of the worst terms: 31 + 10 + 39 + 10 + 3 + 7 = **100 ms**; the part up to "queued" is `SW_CFG_SENT_QUEUE_BOUND_MS` = 59 (10 + 39 + 10).
A status that arrives is reported at once: with a MAC ACK 3 ms after the frame the whole `sent` is at the wire within about 50 ms in the model, link busy.
Before F2b: deadline 80 ms, 99 ms to "queued", and about 127 ms at the wire (the 20 ms read wait, 7 ms of writing, and a busy link on top).

**What had to change to make the sum true (src/main.c, `sw_mesh_uart.c`):**
* The link task's read slice is `SW_CFG_LINK_READ_MS` = 2 ms while the mesh runs (20 ms before; still 20 ms during an OTA and without a
  radio). It is the wake-up of the link task: a reply queued by the mesh task is written at the end of the slice, and a `send` arriving is
  fed at the end of its slice. A task notification cannot interrupt `uart_read_bytes()`, and an abort of the driver's wait would be
  untestable without hardware, so the slice is short instead. Cost: 500 passes/s of cheap work.
* The link loop writes **one** mesh line per pass (two before): a command that arrives meanwhile waits for at most one line.
* **While a `send` is on its way** (in the command ring, or sent and not yet answered by `sent`), `sw_mesh_uart_poll()` hands out replies only
  and holds the events back. The link task is then idle when `sent` is queued, so the line that was being written when the reply
  appeared (up to 28 ms) cannot add to the sum. The hold ends by itself when `sent` is queued (at most the deadline plus two ticks), and does
  not apply once the event queue is 75 % full (the UART is overloaded and `uart_drops` are counted: events must keep moving). Held
  events are not lost: they are written after `sent`.

**Not covered, by design** (the same list is in `sw_mesh_cfg.h`): a reply of another command queued ahead of `sent` (replies are FIFO: a Pi that
pipelines `peers` and `send` pays for the `peers` lines first, up to 4 x 39 ms), a v1 reply the session writes directly, the overloaded UART
above, and the scheduling of the link task itself (a task of higher priority running for longer than a read slice; F3b measures `loop_gap_ms_max`).

**Trade-off the deadline pays:** 39 ms instead of 80. A unicast whose MAC ACK arrives after 39 ms is reported `tx_fail` although it was
delivered (its late status is counted in `tx_status_nomatch`; a Pi that then resends gives the receiver the message twice). ESP-NOW reports
within a few ms, and its retry cycle against an absent peer is in the order of tens of ms, so the difference is small, but it is a
**hardware number F3b must read**: `tx_fail` for a peer that was in fact reachable would show it.

**Proof (`make test`):** `test_uart_v2.c` `adapter_sent_latency` pins the budget (41 ms link share, 59 queue bound, 39 deadline) and proves the
engine part in simulated time (every arrival phase, the adversarial cadence at exactly 58, 400 random cadences); `sent_at_the_wire` models the
two tasks around the **real adapter** in simulated milliseconds (38 640 trials: the link idle and busy with event lines of every length, every
phase of the link task against every phase of the mesh task, exact and short cycles, random cycles) and asserts the bound at the wire:
worst 95 ms with the link kept busy, none above 100, none before the deadline; `events_held_while_a_send_is_on_its_way` tests the hold. With the hold
disabled the same model reaches 119 ms with 511 trials over the bound.

### `caps` and the bring-up order (contract 3, 11)

The Pi treats a firmware without `"mesh"` in `caps` as degraded, so `caps` must tell the truth. `sw_session` asks the mesh link
(`sw_mesh_link_t.up`, on the ESP32 `mesh_esp_running()`) every time it writes `hello` or `info`: up gives `["ota","mesh"]`, down (or
no mesh link, as in the meshtest image) gives `["ota"]`, and then every mesh command answers `busy` as before.

`hello` is written once, so its `caps` needs the bring-up result first. **Order in `app_main`:** the link task is still created first and
the radio is still brought up in `app_main` in parallel, but the link task now waits for `mesh_esp_start_done()` (set when
`mesh_esp_start` has returned, success or failure) before it writes `hello`, polling every 10 ms for at most `HELLO_MESH_WAIT_MS` =
1500 ms (`src/main.c`). Why this order and not "bring-up first, then the link task": the wait has a hard cap, so a bring-up that hangs
cannot push `hello` past the contract's 3 s, which a synchronous start in front of the link task could not promise. The v1 timing is
kept in the sense that matters: nothing else changes (OTA, UART read loop, rollback deadline), and a board whose radio is fine
sends `hello` as soon as the radio is up. A bring-up still running at the cap is reported as no mesh (`["ota"]`: never claim what is not there); `info`
always shows the live state, so the Pi sees the mesh as soon as it is up.
Time to `hello`: boot to the link task (v1: `hello` 0.22 s after `ota_ok`, measured, which includes the reboot) plus the Wi-Fi/ESP-NOW
bring-up (computed, not measured: `esp_wifi_init` + start + `esp_now_init` are in the order of 0.2-0.4 s on an ESP32; F3b measures it) and
never more than 0.22 s + 1.5 s = about 1.7 s, against the 3 s limit. Host proof: `test_session.c` `caps_tests` (up, down, up later,
no hook, no link), `test_core.c` writers, `smoke_v2.py --no-mesh` against `hostsim --no-mesh` (`make sim-check`), and `smoke.py`
accepts proto 2 with `["ota"]`.

### Rules implemented

* **`data` is opaque and forwarded as written.** Pi -> air: the raw bytes of the `data` object are taken from the line (at most 180
  bytes serialized; more: `sent` `too_big` for `send`, `error` `too_big` for `set_state`; not an object: `bad_arg` `data`; a
  lone `\r` inside would break the line on the other drone, so it is `bad_arg` `data` too). Air -> Pi: **every** received `data` is
  validated again with the strict parser (one object, at most 180 bytes, no line break, valid UTF-8 and escapes) before it is
  embedded in a line; otherwise the frame is dropped and counted (`invalid_air`). The formatters also refuse to embed a `\n`, `\r`
  or NUL. A rogue frame cannot put a second line, or any text, into the Pi's stream (tests: hostile payloads in the unit tests, the
  fuzz and `smoke_v2.py --sim-ctl`).
* **`peers` in numbered parts** (contract 8.1, 8.1a; the user's decision of 2026-12-04, replacing `"more":true`): every `peers` line is
  `{"evt":"peers","part":P,"parts":N,"peers":[...][,"rid":R]}` with integer `part` 1..N and `parts` N, **also a table that fits in one
  line** (`"part":1,"parts":1`) and an empty one (`"peers":[]`), so the Pi has one rule: collect 1..N for the `rid`; a missing,
  duplicated or out-of-range part means the reply is incomplete and it asks again. A table of 16 peers of 107 bytes needs 4 lines.
  `sw_fmt_peers_begin()` takes **one snapshot** when the command is handled (the order, and every `last_seen_ms`, read once) and plans the
  cuts greedily (each line is filled as far as 512 bytes allow), so N is known before the first line is written and every part
  carries the same `rid`, ages and N; `sw_fmt_peers_line()` only writes what the plan says, and the adapter queues all the parts
  back-to-back (it reserves room for all of them before it runs the command). Active peers first, then lost ones, each group most recently heard
  first. `more` is gone. A buffer too small for one entry is refused by `begin` (no line, counted `fmt_failed`), never a cut line.
  `tools/smoke_v2.py` reassembles the parts (`assemble_peers`) and fails on a missing, duplicated, out-of-range, unnumbered or `more` reply
  and on a `parts` that changes inside a reply (tool tests: every one of those faults against a fake UART).
* **`rx.to`** (contract 8.2; the user's decision of 2026-12-04): `rx` is `{"evt":"rx","from":..,"to":..,"mac":..,"rssi":..,"seq":..,"data":{..}}`.
  `"to":"*"` for a broadcast, our own id for a message sent to this drone alone (same meaning as `send.to`); the adapter takes it from
  the air frame's UNICAST flag, which the engine already passes to the sink. `peer_state` has no `to`. The longest `rx` grew from 277 to 301
  bytes (the event slot is 320).
* **OTA pause** (contract 8.2a): from `ota_begin` (before `ota_ready` is written) until `ota_error` / `ota_aborted` / the 10 s timeout the
  adapter is paused: no tick (no announce, no state, nothing sent), received frames are dropped and counted (`paused_rx`),
  queued `peer_state` lines are dropped (counted), nothing is offered to the UART writer and every mesh command gets
  `{"evt":"error","reason":"busy","cmd":..}`. The queued replies and `peer`/`rx` lines are kept and come out after the resume. The
  OTA timing is the v1 timing: the mesh task never touches the UART and the link task does not write. Without a running mesh (radio
  bring-up failed) a mesh command is also `busy`, and `hello`/`info` say `caps` `["ota"]`.
* **Empty id = silence**: nothing is announced or sent; `send` and `set_state` give `bad_arg` `field:"id"`.
* **`set_state`** has no reply; the engine broadcasts it at `state_hz` and stops when it is older than `state_max_age_ms`
  (`status.state_stale` counts the skipped broadcasts).
* **`mesh_config`** is applied live and not stored. The reply carries the effective values; `tx_power_dbm` is the **driver
  read-back** in whole dBm (the driver quantises: 8 requested reads back as 7; 2 and 3 as 0, 19 and 20 as 18 on ESP-IDF 5.5.3), the same in `status`. A radio that refuses leaves
  everything unchanged (`bad_arg` `channel` / `tx_power_dbm`). `peer_timeout_ms < 2 x announce_ms` (also from one field alone against
  the running other one): `bad_arg` `peer_timeout_ms`, nothing changed.
* An **id change** of a known board produces `peer` `lost` for the old id and `peer` `joined` for the new one (an old id that is
  gone must not stay active on the Pi). A board swap onto a lost peer's id is a plain `joined` with the new MAC.

### Worst-case line sizes (proved by `make test`, which fails above the limit)

| Line | Worst case | Bytes |
|---|---|---|
| `rx` | 16-char `from` and `to` (own id), FF:... MAC, rssi -128, seq 65535, 180 bytes of data (a broadcast, `to` `*`: 286) | 301 |
| `peer_state` | the same with `age_ms` 65535 | 288 |
| `peer` joined / lost | 16-char id | 84 / 82 |
| `error` `dup_id` | 16-char id | 84 |
| `status` (event / reply with rid) | every counter 4294967295, offset -2^31, 16 peers | 216 / 233 |
| `sent` | seq 65535, `queue_full`, rid 2^31-1 | 77 |
| `mesh_config` | channel 13, 20 dBm, 10000 / 5000 ms, rid 2^31-1 | 151 |
| `peers` (numbered parts) | 16 entries, ids of 16 characters, ages of 10 digits, rid 2^31-1: 4 parts, the longest | 454 |
| `error` with a 64-byte `cmd` echo that needs `\u00xx` escapes | v1, unchanged | 475 |
| `error` `busy`, `hello`, `info` (longest fields) | | 69 / 289 / 302 |

A formatter that does not fit returns -1 and is counted (`fmt_failed`): the fuzz asserts it stays 0.

### Tests

`test/test_uart_v2.c` (in `make test`): command parsing and every `bad_arg` field name, every writer's exact output, the adapter on a
real engine behind a fake radio (join/lost/rx/state, `sent` with ACK, lost ACK, the 39 ms timeout and its 59 ms bound to the queue, `sent` at the wire at 100 ms, `no_peer`, `too_big`,
`queue_full`; `mesh_config` incl. the radio hook, refusal and cross-check; `status` every 5 s; empty id; `dup_id`; id change;
hostile air payloads), the queue policy (a stuck reader), the OTA pause through the session (begin, 15 s of traffic, abort,
timeout), `peers` with 0, 1, 5, 16 peers (every size 0..16 with 16-character ids, both rid extremes: 1 / 1 / 2 / 4 parts, numbered 1..N without a gap, every entry once, every line at most 512 bytes) and mixes, the worst-case sizes, and a fuzz (`make fuzz`: random v2 commands and v1
lines, random and mutated air frames incl. hostile payloads, OTA pauses, a reader that stalls; every line the Pi could see is checked:
one object, at most 512 bytes, no injected event; reliable-line loss and formatter failures must stay 0).
`make sim-check` also runs `tools/smoke_v2.py` against `test/hostsim.c`: the real session and adapter on a real engine with two
simulated peers (SIM1, SIM2: real engines on a simulated air) and controls on a FIFO (`silent`, `noack`, `id`, `msg`, `state`):
mesh_config, send to a peer and to `*`, `sent` incl. `no_peer`/`tx_fail`/`too_big`, set_state staleness, a lost peer that stays in
`peers` and comes back, `dup_id`, empty-id silence, hostile payloads, `status` every 5 s, the OTA pause and resume; then
`ota_send.py` with the mesh busy, and the Pi's own `esp32ctl` (unmodified, read-only use of the Pi repo) for `info`, `ping`,
`set-id`, `flash` with mesh traffic on. The simulator is plumbing evidence, never the two-board radio acceptance (F3b).

### The F3a test commands (`dbg_*`)

Kept, in the **test-only** `env:esp32dev_meshtest` image only (compiled out of the release; `package.py` refuses that image). It does
not install the v2 adapter (its UART0 belongs to the `dbg_*` reporter), so v2 commands answer `busy` there. F3b runs the v2 checks on
the release build with `tools/smoke_v2.py` and uses the meshtest image only for what UART v2 cannot show (heap and stack
telemetry, `mesh_esp_stats`).

## ESP32 glue (`components/mesh_esp/`, task F3a)

`mesh_esp.h` is the API (F2 calls it from the link task). Nothing in it prints, and nothing connects to an access point.

**Bring-up** (`mesh_esp_start`, called from `app_main` after the link task exists; since F2a `hello` waits for its result, at most 1.5 s, see "`caps` and the bring-up order"):
`esp_netif_init` + default event loop (no netif is created) -> `esp_wifi_init` -> `esp_wifi_set_storage(RAM)` ->
`WIFI_MODE_STA` -> `esp_wifi_start` -> `esp_wifi_set_ps(WIFI_PS_NONE)` -> `esp_wifi_set_country_code("DE", false)` (the "01"
world default allows channels 1..11 only; the country is `MESH_ESP_COUNTRY_DEF` / `mesh_esp_config_t.country`, and start
fails if it does not allow `cfg.channel`) -> `esp_wifi_set_channel(cfg.channel)` -> `esp_wifi_set_max_tx_power(...)` ->
`esp_now_init` -> callbacks -> the broadcast peer `FF:FF:FF:FF:FF:FF`. Channel, TX power, country and the allowed channel
range are read back (`mesh_esp_radio_info`). A failure at any step tears Wi-Fi down again and the v1 firmware keeps
running without a mesh (`mesh_esp_*` then return false); nothing aborts.
`tx_power_dbm` is passed through `tx_power_units()`, the single conversion point (x4: whole dBm in the config, the driver takes 0.25 dBm
units). The driver **quantises** the value, and **not** like the table in the IDF header. Measured on hardware (ESP32-D0WD-V3, **ESP-IDF 5.5.3**,
platform `espressif32@6.13.0`, F3b 2026-12-05; request x 4 -> `esp_wifi_get_max_tx_power()` read-back, both in 0.25 dBm):
`{8..12}->2, {16..20}->14, {24}->22, {28..36}->28, {40..44}->38, {48}->46, {52}->50, {56}->54, {60..64}->60, {68}->66, {72..84}->72`.
In whole dBm, as `mesh_config` and `status` report it (read-back / 4): requests 2 and 3 read back **0**, 4 and 5 -> 3, 6 -> 5, 7..9 -> 7, 10 and 11 -> 9,
12 -> 11, 13 -> 12, 14 -> 13, 15 and 16 -> 15, 17 -> 16, 18..20 -> **18**; the default 8 dBm reads back 7. The firmware does not change the accepted
range (2..20); the effective value is the one reported. `tools/smoke_v2.py` (`TX_POWER_READBACK_QDBM`) and hostsim use this table and
fail/differ on any other value: a new IDF version may quantise differently, so measure again (`tools/meshtest.py --only power`) before changing it.

**Threading.** The ESP-NOW receive and send-status callbacks (Wi-Fi task) only copy into static queues and return. Received frames
have one (16 slots; a full queue drops and counts `rx_q_drops`). **Send statuses have their own queue** (F2b 1b,
`MESH_ESP_TXS_Q_DEPTH` = 2 x `SW_CFG_PENDING_MAX` = 48, `_Static_assert`ed against the engine's 24 pending frames): the engine never has
more frames outstanding than it has slots, so a status can never be dropped by construction, whatever the receive load
(before, a burst of received frames could fill the shared queue, the status was dropped and the destination was silenced for ever).
`txs_q_drops` must stay 0 (it is in the meshtest telemetry), and the engine's reclaim above is the second line of defence.
The callbacks wake the mesh task with a task notification. One **mesh task** owns `sw_mesh_t`: it drains the status queue first (they free
destinations and complete `sent`), then the receive queue, calls `on_radio_rx` / `on_send_status`, executes commands, runs `sw_mesh_tick` and the optional `on_cycle` hook, and wakes
at least every `MESH_ESP_LOOP_MS` = `SW_CFG_TICK_MS` = 10 ms (the wait is the time left of the period, so ticks are at most 10 ms apart
plus the loop's own work; the measured worst gap is `loop_gap_ms_max`). Other tasks call `mesh_esp_set_id / _set_state / _send / _broadcast / _set_radio`: all but the first put a
command into a second static queue and return at once (true = queued, they never wait). The engine's verdict on a command (no such peer, ...) is
counted (`cmd_failed`), not returned. **The id is not a queued command** (F3c 1): `mesh_esp_set_id` records it in a one-slot mailbox
(`sw_idslot`, `components/mesh`) under the spinlock and wakes the mesh task, which empties the mailbox at the top of every loop, before the
statuses and commands. So an id stored while the radio is still coming up (the engine was started with the NVS id read before the bring-up), or
while the command queue is full, or whenever else, is never lost: the engine ends up with the id that was stored last. (Before F3c the post failed
while `s_running` was still false and the board stayed silent on the mesh until the next reboot.) `src/hal_esp.c` calls `mesh_esp_set_id` after
`identity_set_id` succeeded: the only link-layer hook. Counters and the radio read-back are copied out under a spinlock
(`mesh_esp_snapshot`, `mesh_esp_radio_info`).
Unicast peers: added when the engine reports a join, removed on leave, and added lazily on first send if the join-time
add failed. `peer_add_fail` / `peer_full` count a full list (ESP-NOW allows 20, the engine 16 + the broadcast peer = 17).
RSSI is `esp_now_recv_info_t->rx_ctrl->rssi`. The engine stamps frames when the mesh task processes them (queue delay,
normally under 10 ms), not at the interrupt: a hardware timestamp would need an engine API change.
The glue's own event counters (`ev_*` in `mesh_esp_stats_t`) stay; the release build forwards every event to the UART v2 adapter
through `mesh_esp_hooks_t` (`sink`, and since F2 `rx` and `tick`: the adapter filters radio frames and executes the UART
commands in the mesh task, see "UART protocol v2"). `mesh_esp_radio_apply()` (mesh task only) applies channel and TX power all
or nothing for `mesh_config`; `mesh_esp_tx_power_dbm()` is the driver read-back in whole dBm.

**Sizing** (static storage, so the numbers below are exact; the heap is Wi-Fi's own):

| Item | Size | Why |
|---|---|---|
| `sw_mesh_t` | 2004 B | the engine, 16 peers |
| rx queue | 16 x 264 B + 84 = 4308 B | one slot = a 250-byte frame + header. Worst case about 60 frames/s (5 drones x (2 Hz announce + 10 Hz state)); the mesh task empties it every 10 ms, so 16 slots are about 250 ms of backlog, enough for a flash-write stall during OTA; a full queue drops and counts |
| command queue | 8 x 256 B + 84 = 2132 B | commands are rare (a state at <= 20 Hz) and only the link task posts; `set_id` has its own 17-byte mailbox |
| mesh task stack | 5120 B (4096 until F2) + TCB 340 B | the chain `mesh_task` 96 + `sw_mesh_on_radio_rx` 144 + sink ~50 + `esp_now_send`/`add_peer` inside the driver (`-fstack-usage` of our code: under 400 B; the driver's depth is the unknown) leaves a wide margin; since F2 the UART adapter also runs here: `-fstack-usage` of the deepest chain in our code (`on_radio_rx` 144 -> `packet` 96 -> `sw_mj_parse` 96 + at most 8 levels of the nested-value skipper, about 0.4 KB; or `sw_fmt_peers_line` 256) is about 0.95 KB, hence +1 KB. The release image has no stack telemetry; the meshtest image does not run the adapter, so this is a computed margin, not a measurement |
| items on the callbacks' side | 2 x 264 B static + 264 + 256 in the task | kept off the task stacks |
| counters, snapshot, radio read-back | ~220 B | |
| **mesh_esp total** | **about 14.2 KB** | the Wi-Fi/PHY/netif statics add about 21.6 KB: release image RAM 17144 B (F1) -> 52932 B |

Priorities: Wi-Fi task 23 (ESP-IDF), link task 5, mesh task 4: UART/OTA is never delayed by the mesh. `app_main` stack
is raised to 4096 (the bring-up runs in it). `sdkconfig.defaults` adds only: soft-AP off, Wi-Fi NVS off, main stack 4096
(all commented there). **UART0 silence with the radio on**: the log level is NONE with `LOG_MAXIMUM_EQUALS_DEFAULT` and the
console is NONE (no ROM printf channel), `ESP_WIFI_DEBUG_PRINT` and `ESP_PHY_DEBUG` are off; the check on hardware is
`smoke.py`'s strict banner test with the radio on (spec 4.2.1).

Release image sizes (F1 -> F3a): RAM 17144 -> 52932 B, flash 194215 -> 631539 B (31.1 % of the 1.94 MB slot).

## Mesh test build (`env:esp32dev_meshtest`)

**TEST-ONLY. Never flash it to a drone. `tools/package.py` refuses it** (by env name and by the `-meshtest` suffix of the
`fw` string; `--allow-stale` does not lift that; `test/test_package.py`). Boards on the laptop's USB only. It is the
release firmware plus `SW_MESHTEST=1` (about +17.6 KB RAM, +7.6 KB flash): a reporter that writes **debug lines to UART0**,
all starting with `{"evt":"dbg_`, and three **test-only commands**. None of this is part of any contract. Build:
`make build-meshtest` (or `.venv/bin/pio run -e esp32dev_meshtest`).

Debug lines (JSON, one per line, not limited to 512 B): `dbg_join`, `dbg_leave` (with `silent_ms`), `dbg_id`, `dbg_dup`,
`dbg_msg` (every MSG received: `src`, `uni`, `seq`, `len`, `tag`, `rssi`), `dbg_ack` (answer to a command), and a 1 Hz
`dbg_status` with: `up_ms`, `id`, `mac`, `ch` / `txp` / `cc` / `schan` / `nchan` (read back from the driver), `t0` (engine start),
`cfg` (announce, timeout, state_hz ...), `heap`, `heap_min`, `stk_mesh` / `stk_wr` (minimum free stack bytes), `time`, `synced`,
`cnt` (the engine counters), `glue` (queue drops, send failures, `gap_max`, `out_drops`), `ev` (event counts) and `peers`
(MAC, id, RSSI last/avg, age, rx, stream, lost, dup, old, resync, txok, txfail, state_rx, msg_uni, msg_bc). The UART is written by
a separate low-priority task through a message buffer, so a slow UART never delays `tick()` (`out_drops` counts lines lost).

Commands (the v1 session still sees the same bytes and answers each of them with its usual `unknown_cmd` error: ignore it):

| Command | Effect |
|---|---|
| `{"cmd":"dbg_send","dst":"AA:BB:CC:DD:EE:FF"\|"bcast","len":16,"tag":0}` | queue one MSG of `len` bytes (0..243): bytes 0..3 = `tag` (u32 LE), then a fill. Answered by `dbg_ack` |
| `{"cmd":"dbg_state","len":32}` | set a state blob of `len` bytes (0..241) and **keep it fresh** (re-set every 100 ms) so it is broadcast at the configured rate; `len` 0 stops and clears |
| `{"cmd":"dbg_radio","ch":13,"txp":60}` | change channel and/or TX power at runtime (`ch`, `txp` optional; 0 = unchanged). The read-back shows in the next `dbg_status` |

(`dbg_radio` is a third command beyond the two the task allowed: the channel-13 and second-TX-power measurements need a
runtime switch, and the alternative is a rebuild and reflash per value.)

`tools/meshtest.py --port A --port B` drives both boards (phases: boot, discover, unicast, broadcast, window, leave,
channel, power, soak) and prints PASS/FAIL lines and the measurements; it refuses to run unless both `hello.fw` end in
`-meshtest`. `test/test_meshtest.py` runs it against two fake boards (plumbing only). The hardware run and the restore of
the release build are the commands in "Two-board radio test (F3a, spec 4.2)" below.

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

**`ota_send.py` right after the open (F3c 2):** the radio build says `hello` about 0.56 s after the reset, and anything written before
that is lost. So the tool does not send one `info` and give up: it sends `info` at once (a board that was not reset answers it), repeats it
every 0.5 s, and as soon as `hello` shows up (contract: at most 3 s after a reset) asks once more and starts. It fails only if neither
`hello` nor an `info` reply comes within 3 s. No `sleep` shim is needed any more. Tested by `test/test_ota_send.py` (fake UART with a
delayed `hello`, in `make tools-test`) and by `test/sim_check.sh` (hostsim `--hello-delay-ms 700`, which drops every byte written before
`hello`, as the board does).

`smoke.py` resets the board through RTS/DTR (RTS=EN, DTR=GPIO0 kept high) the way the DOIT USB-serial circuit expects;
`--reset none` skips that (simulator, or a board that must not be reset). Only genuine ROM boot lines within 1 s after
a reset it caused count as banner, anything else on UART0 that is not a JSON object fails the run.

### Two-board radio test (F3a, spec 4.2) - hardware, needs the user's two ports

**Stop first and get from the user** the two ports (`PORT_A`, `PORT_B`) and the confirmation that **neither board is on a
Pi/drone harness** (laptop USB only) and that nothing else holds them (`fuser $PORT_A $PORT_B` prints nothing). Boards at
about 1 m. The image sizes are now about 3 times the F1 ones (631 KB against 194 KB), so compare OTA **per frame**
(`ms/frame`, bytes/s), not the totals in "Measured on hardware"; `ota_ok` after `ota_end` also takes longer (the 631 KB
image is validated).

```bash
cd /home/akalexsey/AI_Projects/swarm-esp32-fw && git status --short          # clean tree: the images carry the commit hash
PORT_A=/dev/ttyUSB?; PORT_B=/dev/ttyUSB?                                      # as named by the user
ESPTOOL=~/.platformio/packages/tool-esptoolpy/esptool.py
fuser $PORT_A $PORT_B                                                         # must print nothing
for P in $PORT_A $PORT_B; do .venv/bin/python $ESPTOOL --port $P flash_id; done   # ESP32, 4MB, two different MACs

# images (X = clean, Y = the same sources with another fw: an untracked file makes the string end in -dirty)
.venv/bin/pio run -e esp32dev && cp .pio/build/esp32dev/firmware.bin /tmp/f3a_X.bin
touch zz_otatest.tmp && .venv/bin/pio run -e esp32dev && cp .pio/build/esp32dev/firmware.bin /tmp/f3a_Y.bin; rm zz_otatest.tmp
.venv/bin/pio run -e esp32dev && .venv/bin/pio run -e esp32dev_meshtest        # both envs rebuilt from the clean tree
python3 tools/image_info.py /tmp/f3a_X.bin --field version; python3 tools/image_info.py /tmp/f3a_Y.bin --field version

# 1. release build on board A: v1 regression with the radio on
.venv/bin/pio run -e esp32dev -t erase --upload-port $PORT_A && .venv/bin/pio run -e esp32dev -t upload --upload-port $PORT_A
.venv/bin/python tools/smoke.py --port $PORT_A            # all checks pass, incl. "no line other than JSON objects": UART0 silent
.venv/bin/python tools/devinfo.py --port $PORT_A          # fw = X

# 2. OTA with the radio on (alternate X and Y so every transfer changes the image), then the faults, then --no-confirm
for B in "460800 1024" "921600 4096"; do set -- $B
  .venv/bin/python tools/ota_send.py --port $PORT_A --image /tmp/f3a_Y.bin --baud $1 --chunk $2 | tee /tmp/ota_$1_Y.log | tail -4
  grep -E '"evt":"(ota_ready|ota_ok)"' /tmp/ota_$1_Y.log        # ota_ok - ota_ready = transfer time; / frames = ms per frame
  .venv/bin/python tools/ota_send.py --port $PORT_A --image /tmp/f3a_X.bin --baud $1 --chunk $2 | tee /tmp/ota_$1_X.log | tail -4
done
for F in corrupt bad-crc dup skip abort silence; do
  .venv/bin/python tools/ota_send.py --port $PORT_A --image /tmp/f3a_Y.bin --baud 460800 --fault $F | tail -3
done
.venv/bin/python tools/ota_send.py --port $PORT_A --image /tmp/f3a_Y.bin --baud 460800 --no-confirm | tail -4   # rolls back ~30 s later
.venv/bin/python tools/smoke.py --port $PORT_A            # still passes after all of that

# 3. the mesh: the meshtest image on both boards, then the measurements (about 17 min with the default 600 s soak)
for P in $PORT_A $PORT_B; do .venv/bin/pio run -e esp32dev_meshtest -t erase --upload-port $P \
  && .venv/bin/pio run -e esp32dev_meshtest -t upload --upload-port $P; done
.venv/bin/python tools/meshtest.py --port $PORT_A --port $PORT_B --window 60 --soak 600 --json /tmp/meshtest.json | tee /tmp/meshtest.log
# a second run with the heap/stack numbers after the soak is in the soak_A / soak_B part of /tmp/meshtest.json

# 4. put the release build back on BOTH boards, nothing meshtest may stay on a board
for P in $PORT_A $PORT_B; do .venv/bin/pio run -e esp32dev -t erase --upload-port $P \
  && .venv/bin/pio run -e esp32dev -t upload --upload-port $P && .venv/bin/python tools/smoke.py --port $P; done
```
`meshtest.py` stores the ids `MT_A` / `MT_B` on the two boards (NVS); the erase in step 4 removes them. In step 2, if a fault run
leaves the image Y pending, `ota_send.py` itself confirms or rolls back as documented above; run `devinfo.py` to see which
image is running before the next transfer.

### Two-board UART v2 acceptance (F3b section 2) - release image on both boards

Same safety rules as above (laptop USB only, `fuser` free, by-path ports). `tools/pair_v2.py` drives both boards at the same time with UART v2
only (no test build): discovery after the second board starts, unicast and broadcast both ways (`sent` against the remote `rx`, data forwarded as
written, 180 / 181 bytes), the state rate, RSSI and frame loss over a window, the receiver's gate, staleness, channels 1 / 13 and two TX powers
(read back), a silent peer (`lost` stays listed, `joined` again), a quick reset of one board, a duplicate id and an id change. The ids are set to
`PAIR_A` / `PAIR_B`; the mesh configuration is restored at the end. About 4 minutes with the default 60 s window. Opening a port resets the board,
so what the open itself produces is not judged. Its logic is tested against two cross-wired fake boards (`test/test_pair_v2.py`, in `make tools-test`).
```bash
.venv/bin/python tools/pair_v2.py --port $PORT_A --port $PORT_B --window 60 --json /tmp/pair.json
.venv/bin/python tools/pair_v2.py --port $PORT_B --only feed --to PAIR_A --seconds 120     # B alone: traffic for A while ota_send.py runs on A
.venv/bin/python tools/pair_v2.py --port $PORT_A --port $PORT_B --only recover            # afterwards: A answers, sees B, traffic both ways
```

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
against the actual parser/OTA logic. It cannot say anything about flash timing, UART overruns or the bootloader. Since F2 it
also runs the v2 adapter and engine with two simulated peers (`--no-peers`, `--id`, `--ctl FIFO` and `--release-slave` are its
options; see the header of `test/hostsim.c`) and writes the mesh lines at the pace of the UART. The simulated peers do not reboot with the device
(F2b 1): their frames in flight and their send statuses survive `air_device_reboot()`, only what involved the device is lost; before,
a reboot threw away a peer's send status and silenced that peer for ever. The control `losestatus SIMn N` loses N send statuses of a peer
(the engine's reclaim must bring it back), `msg SIMn uni|bcast HEX` makes `rx` with `to` = our id or `*`.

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
