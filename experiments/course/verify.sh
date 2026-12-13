#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
export OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 OMP_NUM_THREADS=1
export MPLCONFIGDIR="${MPLCONFIGDIR:-/tmp/course-mpl}" XDG_CACHE_HOME="${XDG_CACHE_HOME:-/tmp/course-cache}"
(
  cd third_party
  while read -r hash path;do test "$(git hash-object "$path")" = "$hash";done < blobs.txt
)
python3 schedules.py
python3 schedules.py --confirm
python3 analyze.py
python3 paired.py
python3 paired.py --confirm
python3 recount.py
python3 audit.py
python3 plot.py
