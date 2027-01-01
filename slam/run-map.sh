#!/bin/bash
# Run from the slam directory with a Python environment containing kiss-icp.
set -eu
loss=()
joint=false
reference=(--kiss)
while [[ ${1:-} == --* ]]; do
  case "$1" in
    --joint) joint=true; reference=() ;;
    --cauchy) loss=(--cauchy) ;;
    *) echo "Unknown registration option: $1" >&2; exit 2 ;;
  esac
  shift
done
input=$1
result=$2
shift 2
mkdir -p "$result"
python prepare_map.py "$input" "$result" "${reference[@]}" "$@"
n=$(wc -l < "$result/reference.txt")
read -r neighbors ratio < "$result/model.txt"
if "$joint"; then
  build/scan_map "$result" "$n" gicp "$result/baseline" "$neighbors" "$ratio" "${loss[@]}"
  build/scan_map "$result" "$n" gicp "$result/joint" "$neighbors" "$ratio" --joint "${loss[@]}"
  python score_map.py "$result" --methods baseline joint_online joint --csv "$result/metrics.csv"
  exit 0
fi
build/scan_map "$result" "$n" icp "$result/icp" "${loss[@]}"
build/scan_map "$result" "$n" gicp "$result/gicp" "$neighbors" "$ratio" "${loss[@]}"
python score_map.py "$result" --csv "$result/metrics.csv"
