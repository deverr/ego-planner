#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
source ../navigation/build/setup
out=${1:?new output directory}
mkdir "$out"
python3 run.py 2301 2400 "$out/a" results/confirm_delays.csv >"$out/a.log" 2>&1 &
pid=$!
python3 run.py 2401 2500 "$out/b" results/confirm_delays.csv >"$out/b.log" 2>&1
wait "$pid"
