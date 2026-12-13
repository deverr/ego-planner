#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
export OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 OMP_NUM_THREADS=1
export MPLCONFIGDIR="${MPLCONFIGDIR:-/tmp/recenter-mpl}" XDG_CACHE_HOME="${XDG_CACHE_HOME:-/tmp/recenter-cache}"
python3 fit.py
python3 analysis.py
python3 admission.py
python3 audit.py
python3 screen.py
python3 recount.py
python3 plot.py
