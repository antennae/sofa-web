#!/bin/bash
# Configure SOFA (sofa-src) for WebAssembly as one static, headless build.
# Extra arguments go to cmake. The published build uses the two plugins copied into plugins/:
#   ./configure-wasm.sh "-DSOFA_EXTERNAL_DIRECTORIES=$PWD/plugins/SoftRobots;$PWD/plugins/SoftRobots.Inverse" \
#       -DSOFTROBOTS_BUILD_TESTS=OFF -DSOFTROBOTSINVERSE_BUILD_TESTS=OFF -DSOFTROBOTSINVERSE_ENABLE_QPOASES=ON
# then: ninja -C build-wasm -k 0   (the shared-library link steps fail; only the objects are used)
#       web/build.sh --rearchive
set -euo pipefail
ROOT="$(cd "$(dirname "$0")" && pwd)"
source "$ROOT/emsdk/emsdk_env.sh" >/dev/null 2>&1
mkdir -p "$ROOT/build-wasm"
cd "$ROOT/build-wasm"
emcmake cmake -G Ninja "$ROOT/sofa-src" \
  -DCMAKE_BUILD_TYPE=Release -DBUILD_SHARED_LIBS=OFF \
  -DSOFA_WITH_OPENGL=OFF -DSOFA_BUILD_TESTS=OFF -DSOFA_ALLOW_FETCH_DEPENDENCIES=ON \
  -DAPPLICATION_RUNSOFA=OFF -DAPPLICATION_SCENECHECKING=OFF -DPLUGIN_MULTITHREADING=OFF \
  -DSOFA_INSTALL_RESOURCES_FILES=OFF \
  -DCMAKE_FIND_ROOT_PATH_MODE_PACKAGE=BOTH -DCMAKE_FIND_ROOT_PATH_MODE_INCLUDE=BOTH \
  -DCMAKE_PREFIX_PATH="$ROOT/deps/prefix" \
  -DEIGEN3_INCLUDE_DIR=/usr/include/eigen3 \
  -DBoost_INCLUDE_DIR="$ROOT/deps/include" -DBoost_NO_BOOST_CMAKE=ON \
  -DCMAKE_CXX_FLAGS="-fexceptions" -DCMAKE_C_FLAGS="-fexceptions" \
  "$@"
