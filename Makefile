# Builds for QNX 8.0 on 64-bit ARM (aarch64le) with qcc. qMora runs this inside its Linux
# build container, where the QNX SDP lives.
CC       = qcc -Vgcc_ntoaarch64le
CFLAGS   = -Wall -O2 -g
LDLIBS   = -lm -lsocket
BUILD    = build/aarch64le
HEADERS  = $(wildcard src/*.h)
PROGRAMS = $(BUILD)/plant $(BUILD)/controller $(BUILD)/aiload

all: $(PROGRAMS) $(BUILD)/dashboard.html

$(BUILD)/%: src/%.c $(HEADERS) | $(BUILD)
	$(CC) $(CFLAGS) -o $@ $< $(LDLIBS)

# The plant serves the dashboard from the folder it runs in.
$(BUILD)/dashboard.html: web/dashboard.html | $(BUILD)
	cp $< $@

$(BUILD):
	mkdir -p $@

# Host test of the physics and balance law (any C compiler, no QNX needed).
test:
	mkdir -p build && cc -O2 -Wall -o build/sim_test tests/sim_test.c -lm && ./build/sim_test

clean:
	rm -rf build

.PHONY: all clean test
