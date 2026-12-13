#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
source ../navigation/build/setup
out=${1:?new output directory}
mkdir "$out"
python3 run.py 1301 1710 "$out/a" results/delays.csv >"$out/a.log" 2>&1 &
pid=$!
python3 run.py 1711 1900 "$out/b" results/delays.csv >"$out/b.log" 2>&1
wait "$pid"
