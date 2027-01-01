#!/bin/bash
# Run from the slam directory with a Python environment containing kiss-icp.
set -eu
loss=()
backend=
options=()
reference=(--kiss)
while [[ ${1:-} == --* ]]; do
  case "$1" in
    --joint|--ba)
      if [[ -n "$backend" ]]; then echo "Choose one backend" >&2; exit 2; fi
      reference=()
      backend=${1#--}
      options=("$1")
      if [[ "$1" == --ba ]]; then
        if (( $# < 6 )); then echo "Expected --ba WINDOW CELL_M SIGMA_M INPUT OUTPUT" >&2; exit 2; fi
        options+=("$2" "$3" "$4")
        shift 3
      fi
      ;;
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
if [[ -n "$backend" ]]; then
  build/scan_map "$result" "$n" gicp "$result/baseline" "$neighbors" "$ratio" "${loss[@]}"
  build/scan_map "$result" "$n" gicp "$result/$backend" "$neighbors" "$ratio" "${options[@]}" "${loss[@]}"
  python score_map.py "$result" --methods baseline "${backend}_online" "$backend" --csv "$result/metrics.csv"
  exit 0
fi
build/scan_map "$result" "$n" icp "$result/icp" "${loss[@]}"
build/scan_map "$result" "$n" gicp "$result/gicp" "$neighbors" "$ratio" "${loss[@]}"
python score_map.py "$result" --csv "$result/metrics.csv"
