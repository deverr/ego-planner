#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
source ../navigation/build/setup
out=${1:?new output directory}
mkdir "$out"
python3 run.py 2001 2100 "$out/a" results/narrow_delays.csv >"$out/a.log" 2>&1 &
pid=$!
python3 run.py 2101 2200 "$out/b" results/narrow_delays.csv >"$out/b.log" 2>&1
wait "$pid"
