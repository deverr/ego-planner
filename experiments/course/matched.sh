#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
root=${1:?new output directory}
mkdir "$root"
for extra in 0 50 100;do
  if [[ ${2:-} == confirm ]]; then
    SCHEDULE=results/confirm/matched.csv bash collect.sh "$root/$extra" 10001 10486 "$extra"
  else
    SCHEDULE=results/matched.csv bash collect.sh "$root/$extra" 9001 9240 "$extra"
  fi
done
