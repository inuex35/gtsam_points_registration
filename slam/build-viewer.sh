#!/bin/bash
set -eu
cd "$(dirname "$0")"
V=${V:-$PWD/../.pixi/envs/demo}
mkdir -p build
"$V/bin/c++" -O2 -std=c++17 -isystem "$V/include/iridescence" -isystem "$V/include/eigen3" viewer.cpp -L"$V/lib" -Wl,-rpath,"$V/lib" -liridescence -lglfw -o build/viewer
