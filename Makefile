# Convenience wrappers. Nothing here touches a serial port: flashing and the hardware tools are run by hand
# (see README, "Hardware procedure").
PIO ?= .venv/bin/pio
PY  ?= .venv/bin/python

.PHONY: build test fuzz sim-check package clean
build:
	$(PIO) run

test:            ## host unit tests (gcc + ASan/UBSan), no ESP-IDF needed
	$(MAKE) -C test test

fuzz:            ## mesh fuzzers only, 1e6 iterations each (make fuzz FUZZ_ITER=n)
	$(MAKE) -C test fuzz FUZZ_ITER=$(or $(FUZZ_ITER),1000000)

sim-check:       ## tools/smoke.py and tools/ota_send.py against the host simulator (pty)
	test/sim_check.sh

package: build   ## dist/{firmware.bin,firmware-merged.bin,VERSION,SHA256SUMS}; refuses stale or dirty builds
	$(PY) tools/package.py

clean:
	$(PIO) run -t fullclean
	rm -f sdkconfig.esp32dev version.txt
	$(MAKE) -C test clean
