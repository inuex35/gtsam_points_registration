#!/bin/bash
set -eu
cd "$(dirname "$0")/.."
cmake -S . -B build/graphics -DCMAKE_BUILD_TYPE=Release -DBUILD_SLAM_VIEWER=ON
cmake --build build/graphics --target slam_viewer --parallel 3
