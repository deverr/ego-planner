#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
export MPLCONFIGDIR="${MPLCONFIGDIR:-/tmp/decision-mpl}" XDG_CACHE_HOME="${XDG_CACHE_HOME:-/tmp/decision-cache}"
python3 model.py
python3 bounds.py
python3 third.py
python3 analysis.py
python3 mechanism.py
python3 sensitivity.py
python3 audit.py
python3 audit.py --third
python3 recount.py
python3 plot.py
