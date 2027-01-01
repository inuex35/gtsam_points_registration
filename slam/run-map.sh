#!/bin/bash
# Run from slam/ with the Pixi environment active.
set -eu
loss=()
ba=()
while [[ ${1:-} == --* ]]; do
  case "$1" in
    --ba)
      if (( $# < 6 )); then echo "Expected --ba WINDOW CELL_M SIGMA_M INPUT OUTPUT" >&2; exit 2; fi
      ba=("$1" "$2" "$3" "$4")
      shift 4 ;;
    --cauchy) loss=(--cauchy); shift ;;
    *) echo "Unknown registration option: $1" >&2; exit 2 ;;
  esac
done
input=$1
result=$2
shift 2
python prepare_map.py "$input" "$result" "$@"
n=$(wc -l < "$result/reference.txt")
read -r neighbors ratio < "$result/model.txt"
build/scan_map "$result" "$n" "$result/baseline" "$neighbors" "$ratio" "${loss[@]}"
methods=(baseline)
if (( ${#ba[@]} )); then
  methods+=(ba_online ba)
  build/scan_map "$result" "$n" "$result/ba" "$neighbors" "$ratio" "${ba[@]}" "${loss[@]}"
fi
python score_map.py "$result" --methods "${methods[@]}" --csv "$result/metrics.csv"
