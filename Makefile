# Builds for QNX 8.0 on 64-bit ARM (aarch64le) with qcc from the QNX SDP
# (source ~/qnx800/qnxsdp-env.sh first).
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

# Retrain the neural balance policy (about 2 minutes) and regenerate src/policy_weights.h.
policy:
	mkdir -p build && cc -O3 -Wall -o build/train_policy tools/train_policy.c -lm && ./build/train_policy

# Host test of the physics and balance law (any C compiler, no QNX needed).
test:
	mkdir -p build && cc -O2 -Wall -o build/sim_test tests/sim_test.c -lm && ./build/sim_test

# The online demo in docs/ (GitHub Pages): the dashboard with the robot ported to JavaScript and
# the recordings from QNX. Check the port against the C code with `make port-test`.
pages:
	cp web/dashboard.html docs/index.html && cp web/sim.js web/demo.js src/policy_weights.h docs/ && touch docs/.nojekyll

port-test:
	mkdir -p build && cc -O2 -Wall -o build/port_ref tests/port_ref.c -lm && node tests/port_test.mjs

clean:
	rm -rf build

# The real AI load: llama.cpp (the version and QNX patch from QNX's own port, qnx-ports/aports
# extra/llama.cpp), cross-compiled with CMake, linked into llmload. Needs curl and cmake.
LLAMA_TAG   = b9006
LLAMA_PATCH = https://raw.githubusercontent.com/qnx-ports/aports/9c752dc8ac0564343cb92ca3088e0d37078609ef/extra/llama.cpp/0003-qnx-platform-compat.patch
LLAMA       = build/llama.cpp-$(LLAMA_TAG)
LLAMA_BUILD = build/llama-aarch64le
CMAKE      ?= cmake
CXX         = q++ -Vgcc_ntoaarch64le_cxx
LLAMA_LIBS  = $(LLAMA_BUILD)/src/libllama.a $(LLAMA_BUILD)/ggml/src/libggml.a \
              $(LLAMA_BUILD)/ggml/src/libggml-cpu.a $(LLAMA_BUILD)/ggml/src/libggml-base.a

llm: all $(BUILD)/llmload

# Download and patch only (curl and patch, no SDP): run it where those tools are.
llama-src: $(LLAMA)/CMakeLists.txt

$(LLAMA)/CMakeLists.txt:
	mkdir -p build
	curl -fsSL https://github.com/ggml-org/llama.cpp/archive/refs/tags/$(LLAMA_TAG).tar.gz | tar xz -C build
	curl -fsSL $(LLAMA_PATCH) | patch -d $(LLAMA) -p1

$(LLAMA_BUILD)/built: $(LLAMA)/CMakeLists.txt qnx/aarch64le.cmake
	$(CMAKE) -S $(LLAMA) -B $(LLAMA_BUILD) -DCMAKE_TOOLCHAIN_FILE=$(CURDIR)/qnx/aarch64le.cmake \
	  -DCMAKE_BUILD_TYPE=Release -DBUILD_SHARED_LIBS=OFF -DGGML_NATIVE=OFF -DGGML_OPENMP=OFF \
	  -DLLAMA_CURL=OFF -DLLAMA_OPENSSL=OFF -DLLAMA_BUILD_TESTS=OFF -DLLAMA_BUILD_EXAMPLES=OFF \
	  -DLLAMA_BUILD_TOOLS=OFF -DLLAMA_BUILD_SERVER=OFF -DLLAMA_BUILD_COMMON=OFF
	$(CMAKE) --build $(LLAMA_BUILD) -j8 --target llama
	touch $@

# libc++ is not in the default QNX image: link it statically so llmload runs anywhere.
$(BUILD)/llmload: src/llmload.cpp src/protocol.h $(LLAMA_BUILD)/built | $(BUILD)
	$(CXX) -std=gnu++17 $(CFLAGS) -I$(LLAMA)/include -I$(LLAMA)/ggml/include -o $@ $< $(LLAMA_LIBS) \
	  -Wl,-Bstatic -lc++ -Wl,-Bdynamic -lm -lsocket

.PHONY: all clean test llm llama-src policy pages port-test
