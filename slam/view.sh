#!/bin/bash
set -eu
cd "$(dirname "$0")"
if [[ ! -x build/viewer || viewer.cpp -nt build/viewer || build-viewer.sh -nt build/viewer ]]; then
  bash build-viewer.sh
fi
cache=${CACHE:-$PWD/../build/kitti/cache}
results=${RESULTS:-$PWD/build/plain/replay}
cd build
exec ./viewer "$cache" "$results" "$@"
