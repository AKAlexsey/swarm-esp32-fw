# swarm-esp32-fw

ESP32 gateway firmware for the swarm drones (Track C). A Raspberry Pi talks to it over UART0 with JSON lines and
updates it over the same UART (binary OTA frames, rollback). Wire contract: `esp32_uart_protocol.md` v1
(`Swarm_Intelligence/docs/contracts/`, architect-owned, never edited here).

Board: DOIT ESP32 DevKit V1 (ESP32-WROOM-32, 4 MB flash). Framework: PlatformIO + ESP-IDF 5.5.3
(`platform = espressif32@6.13.0`, gcc 14.2). The ESP-NOW mesh runs in its own task (`components/mesh_esp`, F3a); the
**release build (`env:esp32dev`) adds no UART0 output**: UART0 carries only contract messages (plus the ROM boot banner,
which cannot be silenced on an ESP32). `env:esp32dev_meshtest` is a TEST-ONLY image, see "Mesh test build".

## Layout

| Path | What |
|---|---|
| `components/link/` | **Pure C**, no ESP-IDF: CRC-32, input splitter (`sw_lp`), strict JSON (`sw_mj`), command validation (`sw_cmd`), writers (`sw_fmt`), OTA decisions (`sw_otl`), protocol session (`sw_session`, hardware via a `sw_hal_t` vtable) |
| `components/identity/` | fw / MAC / reset reason, drone id in NVS, per-slot image hash |
| `components/mesh/` | **Pure C**, no ESP-IDF, no Wi-Fi: ESP-NOW mesh core behind `sw_mesh_hal_t` / `sw_mesh_sink_t` vtables: air frame codec (`sw_air`), peer table (`sw_peers`), engine (`sw_mesh`), config (`sw_mesh_cfg`), time base (`sw_timebase`), empty ranging module (`sw_ranging`) |
| `components/mesh_esp/` | ESP-IDF glue that runs the engine on the ESP-NOW radio (bring-up, callbacks, the mesh task, the command API); `mesh_dbg.c` is the test-only UART0 reporter, compiled only with `SW_MESHTEST=1` |
| `components/ota/` | `esp_ota_*` backend, mbedTLS SHA-256, 30 s rollback deadline |
| `src/` | `app_main`, UART0 HAL |
| `test/` | host unit tests (gcc, ASan/UBSan) + a host simulator |
| `tools/` | `smoke.py`, `ota_send.py`, `package.py`, `image_info.py`, `pio_version.py`, `devinfo.py`, `meshtest.py` (two-board radio test) |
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
make test                    # host unit tests (link + mesh, incl. ota_backend.c against fake ESP-IDF headers), ~4 s
make fuzz [FUZZ_ITER=n]      # only the mesh fuzzers (decoder, on_radio_rx), 1e6 iterations each by default
make -C test coverage        # gcov line/branch coverage of components/mesh/ (test/build_cov/*.gcov)
make sim-check               # tools/smoke.py + tools/ota_send.py (all fault modes) against the host simulator
make build-meshtest          # the TEST-ONLY radio-test image, .pio/build/esp32dev_meshtest (never flash it to a drone)
make tools-test              # tools/package.py refuses the meshtest image; tools/meshtest.py against fake boards (~1 min)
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
| `tx_power_dbm` | 8 (2..20 dBm) | Reduced power for RF coexistence; the hardware driver quantises it (configured 8 dBm reads back as 7 dBm) |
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
  means transmitted. A failed status or 100 ms without a status produces `tx_fail` (at the next tick);
* **missing callback recovery is fail closed:** all outstanding frames to an ambiguous destination fail once, and their
  markers remain until all callbacks arrive. New traffic to that destination returns `E_QUEUE_FULL`; other destinations
  continue. A permanently missing callback needs an engine/radio reset. Markers never expire into a newer message's ACK;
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

### Open items for F2 and F3

F1b (engine contract alignment): complete in code and host tests, including air v2, approved defaults/ranges,
empty-id silence, duplicate rejection/board swaps, persistent lost peers, state gate, send results and time offset.

F2 (UART protocol v2): map commands and sink events to the approved JSON contract with opaque JSON data objects,
≤512-byte lines, a single UART writer, priority queue, OTA mesh pause, and simulator/compatibility/fuzz checks.

F3a (ESP-IDF glue, code done; hardware measurements pending, see "ESP32 glue" below):
* done: Wi-Fi/ESP-NOW bring-up with channel and TX power applied, the receive/send-status queue and the mesh task that
  owns the engine, ESP-NOW peer add/remove, the command API, the real clock and own MAC;
* still to measure on two boards: channel 1 against 13, the lowest usable TX power, loss at distance, the real time base error;
* still to check on hardware: that UART0 stays silent with the radio on, and that OTA still works with the mesh running.

## ESP32 glue (`components/mesh_esp/`, task F3a)

`mesh_esp.h` is the API (F2 calls it from the link task). Nothing in it prints, and nothing connects to an access point.

**Bring-up** (`mesh_esp_start`, called from `app_main` after the link task exists, so `hello` is never delayed by the radio):
`esp_netif_init` + default event loop (no netif is created) -> `esp_wifi_init` -> `esp_wifi_set_storage(RAM)` ->
`WIFI_MODE_STA` -> `esp_wifi_start` -> `esp_wifi_set_ps(WIFI_PS_NONE)` -> `esp_wifi_set_country_code("DE", false)` (the "01"
world default allows channels 1..11 only; the country is `MESH_ESP_COUNTRY_DEF` / `mesh_esp_config_t.country`, and start
fails if it does not allow `cfg.channel`) -> `esp_wifi_set_channel(cfg.channel)` -> `esp_wifi_set_max_tx_power(...)` ->
`esp_now_init` -> callbacks -> the broadcast peer `FF:FF:FF:FF:FF:FF`. Channel, TX power, country and the allowed channel
range are read back (`mesh_esp_radio_info`). A failure at any step tears Wi-Fi down again and the v1 firmware keeps
running without a mesh (`mesh_esp_*` then return false); nothing aborts.
`tx_power_qdbm` is passed through `tx_power_units()`, the single conversion point (identity today: the field already is in
the driver's 0.25 dBm units; F1b moves it to dBm and only that function changes). The driver **quantises** the value
(`{8..19}->8, {20..27}->20, {28..33}->28, {34..43}->34, {44..51}->44, {52..55}->52, {56..59}->56, {60..65}->60, {66..71}->66,
{72..79}->72, {80..84}->80`), so the default 32 is read back as 28 (7 dBm), not 32 (8 dBm).

**Threading.** The ESP-NOW receive and send-status callbacks (Wi-Fi task) only copy into one static queue and return;
a full queue drops and counts (`rx_q_drops`, `txs_q_drops`). One **mesh task** owns `sw_mesh_t`: it drains the queue,
calls `on_radio_rx` / `on_send_status`, executes commands, runs `sw_mesh_tick` and the optional `on_cycle` hook, and wakes
at least every `MESH_ESP_LOOP_MS` = 10 ms (tick is therefore at most 10 ms apart, plus scheduling; the measured worst
gap is `loop_gap_ms_max`). Other tasks call `mesh_esp_set_id / _set_state / _send / _broadcast / _set_radio`: they put a
command into a second static queue and return at once (true = queued). `set_id` may wait up to 50 ms for a free slot
(losing it would desynchronise the id); the others never wait. The engine's verdict on a command (no such peer, ...) is
counted (`cmd_failed`), not returned. `src/hal_esp.c` calls `mesh_esp_set_id` after `identity_set_id` succeeded: the only
link-layer hook; the mesh starts with the NVS id. Counters and the radio read-back are copied out under a spinlock
(`mesh_esp_snapshot`, `mesh_esp_radio_info`).
Unicast peers: added when the engine reports a join, removed on leave, and added lazily on first send if the join-time
add failed. `peer_add_fail` / `peer_full` count a full list (ESP-NOW allows 20, the engine 16 + the broadcast peer = 17).
RSSI is `esp_now_recv_info_t->rx_ctrl->rssi`. The engine stamps frames when the mesh task processes them (queue delay,
normally under 10 ms), not at the interrupt: a hardware timestamp would need an engine API change.
The release event sink counts events (`ev_*` in `mesh_esp_stats_t`) and drops them; F2 replaces it through `mesh_esp_hooks_t`.

**Sizing** (static storage, so the numbers below are exact; the heap is Wi-Fi's own):

| Item | Size | Why |
|---|---|---|
| `sw_mesh_t` | 2004 B | the engine, 16 peers |
| rx queue | 16 x 264 B + 84 = 4308 B | one slot = a 250-byte frame + header. Worst case about 60 frames/s (5 drones x (2 Hz announce + 10 Hz state)); the mesh task empties it every 10 ms, so 16 slots are about 250 ms of backlog, enough for a flash-write stall during OTA; a full queue drops and counts |
| command queue | 8 x 256 B + 84 = 2132 B | commands are rare (set_id, a state at <= 20 Hz) and only the link task posts |
| mesh task stack | 4096 B + TCB 340 B | the chain `mesh_task` 96 + `sw_mesh_on_radio_rx` 144 + sink ~50 + `esp_now_send`/`add_peer` inside the driver (`-fstack-usage` of our code: under 400 B; the driver's depth is the unknown) leaves a wide margin; the hardware high-water mark (`task_stack_hwm`) confirms it |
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
