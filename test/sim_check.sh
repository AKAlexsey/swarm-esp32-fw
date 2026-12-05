#!/usr/bin/env bash
# Exercise tools/smoke.py and tools/ota_send.py against the host simulator (pty). Needs: make hostsim, pyserial.
# Never touches a real serial port.
set -u
cd "$(dirname "$0")/.."
PY=${PY:-.venv/bin/python}
SIM=test/build/hostsim
make -C test hostsim >/dev/null || exit 1
TMP=$(mktemp -d)
SIMPID=""
stop_sim() { if [ -n "$SIMPID" ]; then kill "$SIMPID" 2>/dev/null; wait "$SIMPID" 2>/dev/null; SIMPID=""; fi; }
trap 'stop_sim; rm -rf "$TMP"' EXIT
head -c 300000 /dev/urandom > "$TMP/image.bin"
mkfifo "$TMP/ctl"

start_sim() {
    stop_sim
    $SIM --deadline-ms "${1:-30000}" --ctl "$TMP/ctl" "${@:2}" > "$TMP/sim.out" 2> "$TMP/sim.err" &
    SIMPID=$!
    for _ in $(seq 50); do grep -q '^PTY ' "$TMP/sim.out" && break; sleep 0.1; done
    PORT=$(sed -n 's/^PTY //p' "$TMP/sim.out")
}

fail=0
run() { local name=$1; shift; if "$@" > "$TMP/out.txt" 2>&1; then echo "PASS  $name"; else echo "FAIL  $name"; sed 's/^/      /' "$TMP/out.txt" | tail -25; fail=1; fi; }

start_sim; run "smoke (all section-4 messages, set_id + reboot)" $PY tools/smoke.py --port "$PORT" --reset none --reboot-hello
# the stray-output rule: genuine ROM lines right after a reset pass, an injected log line must fail the run
start_sim 30000 --rom-banner; run "smoke accepts the ROM banner right after a reboot" $PY tools/smoke.py --port "$PORT" --reset none --reboot-hello
start_sim 30000 --stray "E (123) wifi: injected log line"
run_must_fail() { local name=$1; shift; if "$@" > "$TMP/out.txt" 2>&1; then echo "FAIL  $name (smoke passed but must fail)"; fail=1;
                  elif grep -q "FAIL no line other than JSON objects.*injected log line" "$TMP/out.txt"; then echo "PASS  $name"; grep -m1 'FAIL no line' "$TMP/out.txt" | sed 's/^/      /';
                  else echo "FAIL  $name (failed for another reason)"; tail -8 "$TMP/out.txt" | sed 's/^/      /'; fail=1; fi; }
run_must_fail "smoke FAILS on an injected log line" $PY tools/smoke.py --port "$PORT" --reset none --reboot-hello
run "smoke banner classifier (unit tests)" $PY test/test_smoke_banner.py
# From here on the device has an id: it announces and the two simulated peers (SIM1, SIM2) talk to it all the time, so every
# OTA below runs with the mesh busy (and is paused by it, contract 8.2a).
for f in none dup skip bad-crc; do
    start_sim 30000 --id DRONE_1; run "ota_send --fault $f @460800 chunk 1024" $PY tools/ota_send.py --port "$PORT" --image "$TMP/image.bin" --baud 460800 --chunk 1024 --fault $f
done
# a freshly opened USB port resets the board: `hello` comes late and a first `info` is lost (F3c 2). The tool must wait for it.
start_sim 30000 --id DRONE_1 --hello-delay-ms 700; run "ota_send right after the open, hello 700 ms later (the first info is lost)" \
    $PY tools/ota_send.py --port "$PORT" --image "$TMP/image.bin" --baud 460800 --chunk 1024
start_sim 30000 --id DRONE_1; run "ota_send good @921600 chunk 4096" $PY tools/ota_send.py --port "$PORT" --image "$TMP/image.bin" --baud 921600 --chunk 4096
start_sim 30000 --id DRONE_1; run "ota_send good @115200 chunk 256 (no baud switch)" $PY tools/ota_send.py --port "$PORT" --image "$TMP/image.bin" --baud 115200 --chunk 256
start_sim 30000 --id DRONE_1; run "ota_send --fault corrupt (sha256 reject, old fw keeps running)" $PY tools/ota_send.py --port "$PORT" --image "$TMP/image.bin" --fault corrupt
start_sim 30000 --id DRONE_1; run "ota_send --fault abort (mid-transfer)" $PY tools/ota_send.py --port "$PORT" --image "$TMP/image.bin" --fault abort
start_sim 30000 --id DRONE_1; run "ota_send --fault silence (10 s timeout, error sent at 115200)" $PY tools/ota_send.py --port "$PORT" --image "$TMP/image.bin" --fault silence
start_sim 4000 --id DRONE_1; run "ota_send --no-confirm (rollback after the deadline)" $PY tools/ota_send.py --port "$PORT" --image "$TMP/image.bin" --no-confirm --rollback-wait 8

# ---- protocol v2 (contract section 8): the real adapter and engine behind the pty, two simulated peers on a simulated air
run "smoke_v2 tool tests (fake UART)" $PY test/test_smoke_v2.py
start_sim 120000; run "smoke_v2: empty id, mesh_config, send/sent, set_state, peers, status, lost/joined, dup_id, hostile payloads" \
    $PY tools/smoke_v2.py --port "$PORT" --reset none --expect-empty-id --sim-peers2 --sim-ctl "$TMP/ctl"
start_sim 120000 --id DRONE_1; run "smoke_v2: OTA begin/abort/timeout pause the mesh and it resumes (peers talking)" \
    $PY tools/smoke_v2.py --port "$PORT" --reset none --sim-peers2 --ota-pause
# the full-image transfer again with the mesh running, then v1 and v2 checks on the same device after it
start_sim 120000 --id DRONE_1; run "ota_send then smoke + smoke_v2 on the same device (mesh resumes after a full OTA reboot)" \
    bash -c "$PY tools/ota_send.py --port $PORT --image $TMP/image.bin --baud 921600 --chunk 4096 && $PY tools/smoke.py --port $PORT --reset none && $PY tools/smoke_v2.py --port $PORT --reset none --sim-peers2"

# ---- the radio bring-up failed (contract 3, 11): caps ["ota"] in hello and info, mesh commands answer busy, v1 and OTA unaffected
start_sim 60000 --no-mesh; run "smoke: a firmware without mesh (caps [ota]) passes the v1 checks" $PY tools/smoke.py --port "$PORT" --reset none --reboot-hello
start_sim 60000 --no-mesh; run "smoke_v2 --no-mesh: caps [ota], every mesh command busy, no mesh event" \
    $PY tools/smoke_v2.py --port "$PORT" --reset none --expect-empty-id --no-mesh
start_sim 60000 --id DRONE_1 --no-mesh; run "ota_send with no mesh (v1 OTA unaffected)" $PY tools/ota_send.py --port "$PORT" --image "$TMP/image.bin" --baud 460800 --chunk 1024

# ---- the Pi-side tool, unmodified, against the same device with the mesh talking (read-only use of the Pi repo)
PIAPP=${PIAPP:-/home/akalexsey/AI_Projects/Swarm_Intelligence/app}
if [ -f "$PIAPP/swarm/esp32/cli.py" ]; then
    start_sim 120000 --id DRONE_1 --release-slave
    run "esp32ctl (Pi repo): info, ping, set-id, flash, info against hostsim with mesh traffic" bash -c "cd $PIAPP && export PYTHONDONTWRITEBYTECODE=1 \
        && python3 -m swarm.esp32.cli --port $PORT --no-gpio info && python3 -m swarm.esp32.cli --port $PORT --no-gpio ping \
        && python3 -m swarm.esp32.cli --port $PORT --no-gpio set-id DRONE_9 \
        && python3 -m swarm.esp32.cli --port $PORT --no-gpio flash $TMP/image.bin \
        && python3 -m swarm.esp32.cli --port $PORT --no-gpio info | grep -q 'id: *DRONE_9'"
else
    echo "SKIP  esp32ctl: $PIAPP not found (set PIAPP)"
fi
exit $fail
