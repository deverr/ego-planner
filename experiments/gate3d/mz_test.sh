#!/bin/bash
# M-aware runs on the 14 test conditions. usage: mz_test.sh <mode> <tau2z> <outprefix>
#   mode deadband (hybrid_db) or deadband_physics (modelf_twice_m); rho = 0.34, 0.88 (combined probes).
cd "$(dirname "$0")"
mode=$1; tau=$2; pre=$3
for f in none early late strong weak ramp gust soft perc5 perc10 perc20 shrink shrink10 jitter10; do
  o=${pre}$f; [ -e $o/done ] && continue; mkdir -p $o
  for k in 0 1 2 3 4 5 6 7 8 9; do a=$((7217+k*72)); b=$((a+71))
    if [ $f = none ]; then SIM3D_K=3 SIM3D_MAWARE=0.34,0.88 SIM3D_DB=0,0,0,$tau ./build/sim3d $mode $a $b $o/part$k.csv 2>$o/part$k.log &
    else SIM3D_OOD=$f SIM3D_K=3 SIM3D_MAWARE=0.34,0.88 SIM3D_DB=0,0,0,$tau ./build/sim3d $mode $a $b $o/part$k.csv 2>$o/part$k.log & fi
  done; wait; touch $o/done
done
echo done $pre
