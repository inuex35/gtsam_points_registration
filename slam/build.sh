#!/bin/bash
# Convenience entry point for the individual CMake targets.
set -eu
cd "$(dirname "$0")/.."
case "${1:-}" in
  map) targets=(scan_map) ;;
  test-smart) targets=(check_smart_geometry) ;;
  "") targets=(prepare_kitti slam) ;;
  *) echo "Usage: bash slam/build.sh [map|test-smart]" >&2; exit 2 ;;
esac
cmake -S . -B "${B:-build/cpu}" -DCMAKE_BUILD_TYPE=Release -DBUILD_SLAM=ON
cmake --build "${B:-build/cpu}" --parallel 4 --target "${targets[@]}"
