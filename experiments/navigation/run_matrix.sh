#!/usr/bin/env bash
# Run only on a simulation machine. Results must go in a new directory.
set -euo pipefail
out=${1:?usage: bash run_matrix.sh NEW_OUTPUT_DIRECTORY}
n=$(cd "$(dirname "$0")" && pwd)
mkdir "$out"
args=()
if [[ -f "$n/build/setup" ]]; then
  source "$n/build/setup"
  args=(--bin "$n/build/bin")
fi
for run in '1 50 raw' '1 50 kf10' '1 50 kf10+lp' '1 0 kf10+lp' '1 0 kf10' \
           '1 50 multi+lp' '1 50 cv' '2 50 kf10+lp' '2 50 kf10' '2 50 raw' \
           '2 50 multi+lp' '1 50 multi' '2 50 multi' '2 50 cv'; do
  read -r seed delay mode <<< "$run"
  timeout_s=65
  if [[ "$run" == '1 50 raw' ]]; then timeout_s=90; fi
  python3 "$n/run.py" "$out/s${seed}_d${delay}_${mode}" "${args[@]}" --mode "$mode" \
    --seed "$seed" --delay "$delay" --jitter "$((delay/2))" --jseed "$((400+seed))" --timeout "$timeout_s"
done
