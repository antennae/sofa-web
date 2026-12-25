# SOFA on the web

Live simulations of soft robots, made with [SOFA](https://www.sofa-framework.org) and WebAssembly.

**Demo: https://antennae.github.io/portfolio/sofa-demo/**

You can also open your own `.scn` file with its meshes. Python scenes are not supported.

## Build (Linux)

```
sudo apt install git cmake ninja-build python3 libeigen3-dev libboost-dev
./build.sh
```

This downloads SOFA and its SoftRobots plugin, and compiles them for the web. The examples use SoftRobots; other SOFA plugins can be added in `build.sh`.

## Run

```
cd web
python3 -m http.server 8765
```

Then open http://localhost:8765.

## Licence

MIT
