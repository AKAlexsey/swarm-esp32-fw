# Host unit tests (plain gcc; no ESP-IDF, no PlatformIO). Run: make -C test   (or: make test)
CC      ?= cc
SRC     := ../components/link
SAN     := -fsanitize=address,undefined -fno-sanitize-recover=undefined
LIBFLAGS  := -std=c11 -g -O1 -Wall -Wextra -Werror -Wshadow -Wconversion -Wno-sign-conversion $(SAN) -I$(SRC)/include
TESTFLAGS := -std=c11 -g -O1 -Wall -Wextra -Werror -Wno-sign-compare $(SAN) -I$(SRC)/include -I. -Istubs -I../components/ota/include -I../components/identity/include
LIB     := $(wildcard $(SRC)/*.c)
LIBOBJ  := $(patsubst $(SRC)/%.c,build/lib_%.o,$(LIB))
TESTOBJ := $(patsubst %.c,build/t_%.o,test_main.c test_core.c test_session.c test_ota_backend.c sha256.c)
OTA     := ../components/ota
IDENT   := ../components/identity
# ota_backend.c is ESP-IDF code: built here against the fake headers in stubs/ and checked by test_ota_backend.c
OTAOBJ  := build/ota_backend.o
HDRS    := $(wildcard $(SRC)/include/*.h) $(wildcard *.h)

build/lib_%.o: $(SRC)/%.c $(HDRS)
	@mkdir -p build
	$(CC) $(LIBFLAGS) -c $< -o $@

build/t_%.o: %.c $(HDRS)
	@mkdir -p build
	$(CC) $(TESTFLAGS) -c $< -o $@

build/ota_backend.o: $(OTA)/ota_backend.c $(HDRS) $(OTA)/include/ota_backend.h $(IDENT)/include/identity.h
	@mkdir -p build
	$(CC) $(LIBFLAGS) -Istubs -I$(OTA)/include -I$(IDENT)/include -c $< -o $@

build/run_tests: $(LIBOBJ) $(OTAOBJ) $(TESTOBJ)
	$(CC) $(SAN) $^ -o $@

.PHONY: test clean
test: build/run_tests
	./build/run_tests

clean:
	rm -rf build

# Host simulator (real session code behind a pty) for exercising tools/smoke.py and tools/ota_send.py.
build/hostsim: hostsim.c sha256.c $(LIBOBJ) $(HDRS)
	@mkdir -p build
	$(CC) $(TESTFLAGS) hostsim.c sha256.c $(LIBOBJ) -o $@ $(SAN)

.PHONY: hostsim
hostsim: build/hostsim
