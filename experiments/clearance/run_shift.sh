#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
run_family() {
  local exe=$1
  "build/$exe" 501 700 > "results/${exe}_fresh.csv"
  "build/$exe" 501 700 mixed > "results/${exe}_fresh_mixed.csv"
}
run_family paired &
pid=$!
run_family no_ka
wait "$pid"
