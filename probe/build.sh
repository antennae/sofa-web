#!/bin/bash
# Link probe.cpp against the SOFA objects compiled in ../build-wasm.
# SOFA's CMake forces SHARED libraries, which do not link for wasm, so the
# object files are bundled into one static archive instead.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
source "$ROOT/emsdk/emsdk_env.sh" >/dev/null 2>&1
cd "$ROOT/probe"

if [ ! -f libsofa_all.a ] || [ "${1:-}" = "--rearchive" ]; then
  rm -f libsofa_all.a
  (cd "$ROOT/build-wasm" && find Sofa external_directories/fetched/tight_inclusion-build \
      -name '*.o' ! -path '*Sofa.Testing*' ! -name 'SofaGTestMain*' | sed "s|^|$ROOT/build-wasm/|") > objs.rsp
  emar rcs libsofa_all.a @objs.rsp
fi

INC=()
while read -r d; do INC+=("-I$d"); done < <(
  find "$ROOT/sofa-src/Sofa" -type d -name src ! -path '*/GL/*' ! -path '*/GUI/*' \
       ! -path '*/framework/Simulation/src'
  find "$ROOT/build-wasm/include" -mindepth 1 -maxdepth 1 -type d ! -name Sofa.Simulation)

em++ -w -O2 -std=c++20 -fexceptions "${INC[@]}" \
  -I/usr/include/eigen3 -I"$ROOT/deps/include" \
  -I"$ROOT/build-wasm/external_directories/fetched/nlohmann_json/include" \
  probe.cpp -Wl,--whole-archive libsofa_all.a -Wl,--no-whole-archive "$ROOT/deps/prefix/lib/libtinyxml2.a" \
  -Wl,--allow-multiple-definition -sUSE_ZLIB=1 -sALLOW_MEMORY_GROWTH=1 -sEXIT_RUNTIME=1 \
  -o probe.js
