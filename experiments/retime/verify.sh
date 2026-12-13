#!/bin/bash
# Rebuild the analytical artifacts from saved simulation tables.
set -euo pipefail
cd "$(dirname "$0")"
export OPENBLAS_NUM_THREADS=1
python3 model.py
python3 evaluate.py
python3 rescue.py
python3 audit.py
python3 plot.py
