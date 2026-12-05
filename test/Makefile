# Host unit tests (plain gcc; no ESP-IDF, no PlatformIO). Run: make -C test   (or: make test)
CC      ?= cc
SRC     := ../components/link
MESHDIR := ../components/mesh
SAN     := -fsanitize=address,undefined -fno-sanitize-recover=undefined
LIBFLAGS  := -std=c11 -g -O1 -Wall -Wextra -Werror -Wshadow -Wconversion -Wno-sign-conversion $(SAN) -I$(SRC)/include -I$(MESHDIR)/include
TESTFLAGS := -std=c11 -g -O1 -Wall -Wextra -Werror -Wno-sign-compare $(SAN) -I$(SRC)/include -I$(MESHDIR)/include -I. -Istubs -I../components/ota/include -I../components/identity/include
LIB     := $(wildcard $(SRC)/*.c)
LIBOBJ  := $(patsubst $(SRC)/%.c,build/lib_%.o,$(LIB))
MESHSRC := $(wildcard $(MESHDIR)/*.c)
MESHOBJ := $(patsubst $(MESHDIR)/%.c,build/mesh_%.o,$(MESHSRC))
TESTOBJ := $(patsubst %.c,build/t_%.o,test_main.c test_core.c test_session.c test_uart_v2.c test_ota_backend.c sha256.c test_mesh_air.c test_mesh_peers.c test_mesh_engine.c test_mesh_sim.c mesh_sim.c test_idslot.c test_mesh_fuzz.c)
OTA     := ../components/ota
IDENT   := ../components/identity
# ota_backend.c is ESP-IDF code: built here against the fake headers in stubs/ and checked by test_ota_backend.c
OTAOBJ  := build/ota_backend.o
HDRS    := $(wildcard $(SRC)/include/*.h) $(wildcard $(MESHDIR)/include/*.h) $(wildcard *.h)

build/lib_%.o: $(SRC)/%.c $(HDRS)
	@mkdir -p build
	$(CC) $(LIBFLAGS) -c $< -o $@

build/mesh_%.o: $(MESHDIR)/%.c $(HDRS)
	@mkdir -p build
	$(CC) $(LIBFLAGS) -c $< -o $@

build/t_%.o: %.c $(HDRS)
	@mkdir -p build
	$(CC) $(TESTFLAGS) -c $< -o $@

build/ota_backend.o: $(OTA)/ota_backend.c $(HDRS) $(OTA)/include/ota_backend.h $(IDENT)/include/identity.h
	@mkdir -p build
	$(CC) $(LIBFLAGS) -Istubs -I$(OTA)/include -I$(IDENT)/include -c $< -o $@

build/run_tests: $(LIBOBJ) $(MESHOBJ) $(OTAOBJ) $(TESTOBJ)
	$(CC) $(SAN) $^ -o $@

.PHONY: test fuzz clean
test: build/run_tests
	./build/run_tests

# only the mesh fuzzers, more iterations: make fuzz FUZZ_ITER=2000000
FUZZ_ITER ?= 1000000
fuzz: build/run_tests
	./build/run_tests fuzz $(FUZZ_ITER)

clean:
	rm -rf build

# Host simulator (real session code behind a pty) for exercising tools/smoke.py and tools/ota_send.py.
build/hostsim: hostsim.c sha256.c $(LIBOBJ) $(MESHOBJ) $(HDRS)
	@mkdir -p build
	$(CC) $(TESTFLAGS) hostsim.c sha256.c $(LIBOBJ) $(MESHOBJ) -o $@ $(SAN)

.PHONY: hostsim
hostsim: build/hostsim

# Line and branch coverage of components/mesh/ by the mesh tests (plain gcov, no sanitizers). Output: build_cov/*.gcov ('#####' marks an uncovered line)
.PHONY: coverage
COVSRC := $(wildcard $(MESHDIR)/*.c)
coverage:
	rm -rf build_cov && mkdir build_cov
	$(CC) -std=c11 -O0 -g --coverage -DMESH_ONLY -Wall -Wextra -Werror -Wno-sign-compare -I$(MESHDIR)/include -I. \
	    $(COVSRC) test_main.c test_mesh_air.c test_mesh_peers.c test_mesh_engine.c test_mesh_sim.c mesh_sim.c test_idslot.c \
	    test_mesh_fuzz.c -o build_cov/run_cov
	cd build_cov && ./run_cov | tail -3
	gcov -b -o build_cov build_cov/run_cov-sw_*.gcda | grep -A4 "File '.*components/mesh/sw_"; mv -f sw_*.gcov build_cov/ 2>/dev/null; true

# Line and branch coverage of components/link/ (and the mesh) by ALL the host tests, including the UART v2 ones. No sanitizers.
.PHONY: coverage-link
coverage-link:
	rm -rf build_cov_link && mkdir build_cov_link
	$(CC) -std=c11 -O0 -g --coverage -Wall -Wextra -Werror -Wno-sign-compare -I$(SRC)/include -I$(MESHDIR)/include -I. -Istubs \
	    -I$(OTA)/include -I$(IDENT)/include $(wildcard $(SRC)/*.c) $(wildcard $(MESHDIR)/*.c) $(OTA)/ota_backend.c sha256.c mesh_sim.c \
	    test_main.c test_core.c test_session.c test_uart_v2.c test_ota_backend.c test_mesh_air.c test_mesh_peers.c test_mesh_engine.c \
	    test_mesh_sim.c test_idslot.c test_mesh_fuzz.c -o build_cov_link/run_cov
	cd build_cov_link && ./run_cov | tail -2
	cd build_cov_link && gcov -b run_cov-sw_*.gcda | grep -A4 "File '.*components/link/sw_"
