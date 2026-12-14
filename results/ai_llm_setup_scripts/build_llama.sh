#!/bin/bash
# Clone llama.cpp at a release tag and build CPU-only (nice 15, -j6). Log: ~/rg_ai/build_llama.log
set -u
TAG=${1:-b12855}
log(){ echo "$(date -u +%FT%TZ) $*"; }
if [ ! -d ~/llama.cpp/.git ]; then
  log "clone $TAG"
  git clone --depth 1 --branch "$TAG" https://github.com/ggml-org/llama.cpp ~/llama.cpp || { log CLONE_FAIL; exit 1; }
fi
cd ~/llama.cpp || exit 1
log "commit $(git rev-parse HEAD) describe $(git describe --tags --always)"
T0=$(date +%s)
nice -n 15 cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DGGML_NATIVE=ON -DLLAMA_CURL=OFF \
  -DGGML_CUDA=OFF -DGGML_VULKAN=OFF -DGGML_METAL=OFF -DLLAMA_BUILD_TESTS=OFF || { log CONFIGURE_FAIL; exit 1; }
TARGETS=""
for t in llama-server llama-mtmd-cli llama-bench llama-cli; do
  if nice -n 15 cmake --build build --target help 2>/dev/null | grep -q -E "(^|[ .])$t(:|$| )"; then TARGETS="$TARGETS $t"; fi
done
log "targets:$TARGETS"
nice -n 15 cmake --build build --config Release -j 6 --target $TARGETS || { log BUILD_FAIL; exit 1; }
log "BUILD_OK in $(( $(date +%s) - T0 )) s"
ls -la build/bin | head -40
./build/bin/llama-server --version 2>&1 | tail -3
grep -E "GGML_NATIVE|CMAKE_BUILD_TYPE|LLAMA_CURL|GGML_AVX|GGML_CPU" build/CMakeCache.txt | head -30
