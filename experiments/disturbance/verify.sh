#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
export OPENBLAS_NUM_THREADS=1
python3 analyze.py
python3 analyze.py --variable
python3 analyze.py --holdout
python3 margin.py
python3 paired.py
python3 recount.py
python3 audit.py
python3 plot.py
