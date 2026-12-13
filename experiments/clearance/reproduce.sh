#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
export OPENBLAS_NUM_THREADS=1
export MPLCONFIGDIR="$PWD/build/mpl"
make HEADERS="${HEADERS:-/usr/include}"
build/paired 1 400 >results/paired.csv
build/no_ka 301 400 >results/no_ka.csv
build/paired 401 500 mixed >results/mixed.csv
bash run_shift.sh
build/paired 1 400 match >results/matched.csv
python3 analyze.py
python3 matched.py
python3 fresh.py
python3 sensitivity.py
if [[ $# -gt 0 ]]; then python3 audit_logs.py "$1"; fi
python3 check.py
python3 plot.py
