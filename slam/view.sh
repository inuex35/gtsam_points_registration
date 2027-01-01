#!/bin/bash
set -eu
cd "$(dirname "$0")"
if [[ ! -x build/viewer || viewer.cpp -nt build/viewer || build-viewer.sh -nt build/viewer ]]; then
  bash build-viewer.sh
fi
results=${RESULTS:-$PWD/build/example-ba}
cd build
exec ./viewer "$results" "$@"
