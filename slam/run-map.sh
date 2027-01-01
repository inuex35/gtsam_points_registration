#!/bin/bash
# Run from the slam directory with a Python environment containing kiss-icp.
set -eu
loss=()
while [[ ${1:-} == --* ]]; do
  case "$1" in
    --cauchy) loss=(--cauchy) ;;
    *) echo "Unknown registration option: $1" >&2; exit 2 ;;
  esac
  shift
done
input=$1
result=$2
shift 2
mkdir -p "$result"
python prepare_map.py "$input" "$result" --kiss "$@"
n=$(wc -l < "$result/reference.txt")
read -r neighbors ratio < "$result/model.txt"
build/scan_map "$result" "$n" icp "$result/icp" "${loss[@]}"
build/scan_map "$result" "$n" gicp "$result/gicp" "$neighbors" "$ratio" "${loss[@]}"
python score_map.py "$result" --csv "$result/metrics.csv"
