# Convenience wrappers. Nothing here touches a serial port: flashing and the hardware tools are run by hand
# (see README, "Hardware procedure").
PIO ?= .venv/bin/pio
PY  ?= .venv/bin/python

.PHONY: build build-meshtest test fuzz sim-check tools-test package clean
build:
	$(PIO) run

build-meshtest:  ## the TEST-ONLY radio-test image (.pio/build/esp32dev_meshtest); never flash it to a drone, package.py refuses it
	$(PIO) run -e esp32dev_meshtest

test:            ## host unit tests (gcc + ASan/UBSan), no ESP-IDF needed
	$(MAKE) -C test test

fuzz:            ## mesh fuzzers only, 1e6 iterations each (make fuzz FUZZ_ITER=n)
	$(MAKE) -C test fuzz FUZZ_ITER=$(or $(FUZZ_ITER),1000000)

sim-check:       ## tools/smoke.py and tools/ota_send.py against the host simulator (pty)
	test/sim_check.sh

tools-test:      ## python tests of tools/package.py (meshtest refusal), tools/meshtest.py (fake boards, ~1 min), tools/smoke_v2.py, tools/pair_v2.py and tools/ota_send.py's wait for a booting board (fake UARTs)
	$(PY) test/test_package.py
	$(PY) test/test_meshtest.py
	$(PY) test/test_smoke_v2.py
	$(PY) test/test_pair_v2.py
	$(PY) test/test_ota_send.py

package: build   ## dist/{firmware.bin,firmware-merged.bin,VERSION,SHA256SUMS}; refuses stale or dirty builds
	$(PY) tools/package.py

clean:
	$(PIO) run -t fullclean
	rm -f sdkconfig.esp32dev sdkconfig.esp32dev_meshtest version.txt version.meshtest.txt
	$(MAKE) -C test clean
