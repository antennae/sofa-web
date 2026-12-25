#!/bin/bash
# Download SOFA and the SoftRobots plugin, and compile them for the web into web/dist/.
# Needs git, cmake, ninja, python3, and the Eigen and Boost headers
# (Ubuntu: apt install git cmake ninja-build python3 libeigen3-dev libboost-dev).
# Downloads are kept, so running it again only rebuilds what changed.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")" && pwd)"
cd "$ROOT"

EMSCRIPTEN=7.0.5
SOFA=c40c79f68e01c521f44d7bec6159231726bee4d6        # master, 2026-12-24
SOFTROBOTS=4e5345818ea7673f21cd5cc9bdf3d6c91820d7bf  # master, 2026-12-14
TINYXML2=10.0.0

# fetch <folder> <url> <version> [patch]: download one version, once
fetch() {
  [ -d "$1" ] && return
  echo "Downloading $1"
  rm -rf "$1.part"
  git init -q "$1.part"
  git -C "$1.part" fetch -q --depth 1 "$2" "$3"
  git -C "$1.part" checkout -q FETCH_HEAD
  if [ -n "${4:-}" ]; then git -C "$1.part" apply "$ROOT/$4"; fi
  mv "$1.part" "$1"
}
fetch emsdk https://github.com/emscripten-core/emsdk.git main
fetch sofa-src https://github.com/sofa-framework/sofa.git $SOFA patches/sofa.patch
fetch plugins/SoftRobots https://github.com/SofaDefrost/SoftRobots.git $SOFTROBOTS patches/softrobots.patch
fetch deps/tinyxml2 https://github.com/leethomason/tinyxml2.git $TINYXML2

if [ ! -f emsdk/.emscripten ]; then
  emsdk/emsdk install $EMSCRIPTEN
  emsdk/emsdk activate $EMSCRIPTEN
fi
source emsdk/emsdk_env.sh >/dev/null 2>&1

embuilder build zlib    # SOFA needs zlib; Emscripten ships it

# Only these system headers, not all of /usr/include
mkdir -p deps/include
ln -sfn /usr/include/boost deps/include/boost
ln -sfn /usr/include/eigen3 deps/include/eigen3

if [ ! -f deps/prefix/lib/libtinyxml2.a ]; then
  emcmake cmake -G Ninja -S deps/tinyxml2 -B deps/tinyxml2-build -DCMAKE_BUILD_TYPE=Release \
    -DBUILD_SHARED_LIBS=OFF -Dtinyxml2_BUILD_TESTING=OFF -DCMAKE_CXX_FLAGS=-fexceptions \
    -DCMAKE_INSTALL_PREFIX="$ROOT/deps/prefix"
  ninja -C deps/tinyxml2-build install
fi

emcmake cmake -G Ninja -S sofa-src -B build-wasm \
  -DCMAKE_BUILD_TYPE=Release -DBUILD_SHARED_LIBS=OFF \
  -DSOFA_WITH_OPENGL=OFF -DSOFA_BUILD_TESTS=OFF -DSOFA_ALLOW_FETCH_DEPENDENCIES=ON \
  -DAPPLICATION_RUNSOFA=OFF -DAPPLICATION_SCENECHECKING=OFF -DPLUGIN_MULTITHREADING=OFF \
  -DSOFA_INSTALL_RESOURCES_FILES=OFF \
  -DSOFA_EXTERNAL_DIRECTORIES="$ROOT/plugins/SoftRobots" -DSOFTROBOTS_BUILD_TESTS=OFF \
  -DCMAKE_FIND_ROOT_PATH_MODE_PACKAGE=BOTH -DCMAKE_FIND_ROOT_PATH_MODE_INCLUDE=BOTH \
  -DCMAKE_PREFIX_PATH="$ROOT/deps/prefix" \
  -DTinyXML2_LIBRARY="$ROOT/deps/prefix/lib/libtinyxml2.a" \
  -DEIGEN3_INCLUDE_DIR=/usr/include/eigen3 \
  -DBoost_INCLUDE_DIR="$ROOT/deps/include" -DBoost_NO_BOOST_CMAKE=ON \
  -DCMAKE_CXX_FLAGS="-fexceptions" -DCMAKE_C_FLAGS="-fexceptions"

# SOFA's CMake makes shared libraries, which do not link for the web. Compile the
# object files only; web/build.sh links them into one program.
ninja -C build-wasm -t targets all | sed -n 's/^\(.*\.o\): .*/\1/p' > build-wasm/objects.txt
xargs -s 2000000 ninja -C build-wasm < build-wasm/objects.txt

web/build.sh --rearchive
