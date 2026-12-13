#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
export OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 OMP_NUM_THREADS=1
export MPLCONFIGDIR="${MPLCONFIGDIR:-/tmp/links-mpl}" XDG_CACHE_HOME="${XDG_CACHE_HOME:-/tmp/links-cache}"
python3 data.py
python3 policies.py
python3 analysis.py
python3 calibration.py
python3 horizon.py
python3 ramp.py
python3 compare.py
python3 reserve.py
python3 recount.py
python3 plot.py
