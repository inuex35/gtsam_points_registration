#!/bin/bash
set -eu
cd "$(dirname "$0")"
ROOT=${ROOT:-$(cd .. && pwd)}
P=${P:-$ROOT/.pixi/envs/default}
if [[ -z "${D:-}" && ! -f "$ROOT/include/gtsam_points/optimizers/registration_optimizer.hpp" ]]; then D="$ROOT/../gtsam_points_registration"; fi
D=${D:-$ROOT}
B=${B:-$ROOT/build/gp-registration}
if [[ ! -d "$B" && -d "$ROOT/build/cpu" ]]; then B="$ROOT/build/cpu"; fi
export PATH="$P/bin:$PATH"
mkdir -p build
flags=(-std=c++17 -O3 -DNDEBUG -fopenmp -I"$D/include" -I"$B/include" -I"$D/thirdparty/nanoflann/include" -isystem "$P/include/eigen3" -isystem "$P/include/gtsam/3rdparty/cephes" -I"$B/registration")
libs=(-L"$B" -Wl,-rpath,"$B" -lgtsam_points -lgtsam -ltbb -ltbbmalloc -lboost_serialization)
if [[ ${1:-} == test-smart ]]; then
  for dim in 2 3; do
    c++ "${flags[@]}" -DSMART_DIM="$dim" test_smart_geometry.cpp "${libs[@]}" -o "build/test_smart_$dim"
    "build/test_smart_$dim"
  done
  exit 0
fi
if [[ ${1:-} == map ]]; then
  c++ "${flags[@]}" -c lidar_ba.cpp -o build/lidar_ba.o
  c++ "${flags[@]}" scan_map.cpp build/lidar_ba.o "${libs[@]}" -o build/scan_map
  exit 0
fi
c++ "${flags[@]}" prepare_kitti.cpp "${libs[@]}" -o build/prepare_kitti
c++ "${flags[@]}" -c planes.cpp -o build/planes.o
c++ "${flags[@]}" main.cpp build/planes.o "${libs[@]}" -o build/slam
