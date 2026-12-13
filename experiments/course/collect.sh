#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
source ../navigation/build/setup
out=${1:?new output directory}
start=${2:?first seed}
end=${3:?last seed}
mid=$(((start+end)/2))
mkdir "$out"
python3 run.py "$start" "$mid" "$out/a" "${SCHEDULE:-results/schedule.csv}" "${@:4}" >"$out/a.log" 2>&1 &
pid=$!
python3 run.py "$((mid+1))" "$end" "$out/b" "${SCHEDULE:-results/schedule.csv}" "${@:4}" >"$out/b.log" 2>&1
wait "$pid"
