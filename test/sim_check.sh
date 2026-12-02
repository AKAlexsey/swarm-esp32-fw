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

start_sim() {
    stop_sim
    $SIM --deadline-ms "${1:-30000}" "${@:2}" > "$TMP/sim.out" 2> "$TMP/sim.err" &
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
for f in none dup skip bad-crc; do
    start_sim; run "ota_send --fault $f @460800 chunk 1024" $PY tools/ota_send.py --port "$PORT" --image "$TMP/image.bin" --baud 460800 --chunk 1024 --fault $f
done
start_sim; run "ota_send good @921600 chunk 4096" $PY tools/ota_send.py --port "$PORT" --image "$TMP/image.bin" --baud 921600 --chunk 4096
start_sim; run "ota_send good @115200 chunk 256 (no baud switch)" $PY tools/ota_send.py --port "$PORT" --image "$TMP/image.bin" --baud 115200 --chunk 256
start_sim; run "ota_send --fault corrupt (sha256 reject, old fw keeps running)" $PY tools/ota_send.py --port "$PORT" --image "$TMP/image.bin" --fault corrupt
start_sim; run "ota_send --fault abort (mid-transfer)" $PY tools/ota_send.py --port "$PORT" --image "$TMP/image.bin" --fault abort
start_sim; run "ota_send --fault silence (10 s timeout, error sent at 115200)" $PY tools/ota_send.py --port "$PORT" --image "$TMP/image.bin" --fault silence
start_sim 4000; run "ota_send --no-confirm (rollback after the deadline)" $PY tools/ota_send.py --port "$PORT" --image "$TMP/image.bin" --no-confirm --rollback-wait 8
exit $fail
