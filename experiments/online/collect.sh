#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
source ../navigation/build/setup
root=${1:?Supply a new directory for the runs}
mkdir "$root"
first=1001
if [[ ${2:-} == narrow ]]; then first=1101; fi
python3 run.py "$first" "$((first+29))" "$root/a" "${2:-main}" >"$root/a.log" 2>&1 &
p=$!
python3 run.py "$((first+30))" "$((first+59))" "$root/b" "${2:-main}" >"$root/b.log" 2>&1
wait "$p"
