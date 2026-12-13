#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
make -j2 all build/linear_loop
make check
./fetch.sh build/euroc
(cd build/euroc && sha256sum -c ../../euroc.sha256)
dest=build/reproduction
mkdir -p "$dest"
build/replay build/euroc/*.csv > "$dest/replay.csv"
build/closed_loop 101 124 > "$dest/pilot.csv"
build/closed_loop 201 224 > "$dest/validation.csv"
build/closed_loop 301 324 residual > "$dest/residual.csv"
build/closed_loop 401 424 lowpass > "$dest/lowpass.csv"
build/closed_loop 501 524 alignment > "$dest/align.csv"
build/linear_loop 501 524 alignment > "$dest/linear.csv"
build/closed_loop 601 624 timing > "$dest/timing.csv"
python3 summarize.py "$dest"
