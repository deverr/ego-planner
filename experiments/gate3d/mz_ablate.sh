#!/bin/bash
# Ablations on the test conditions: plain deadband at 0 (no M-centering, tau2z 3) and physics at theory tau 14.3.
cd "$(dirname "$0")"
for f in none early late strong weak ramp gust soft perc5 perc10 perc20 shrink shrink10 jitter10; do
  for v in db0 phys14; do
    o=data/mz${v}_$f; [ -e $o/done ] && continue; mkdir -p $o
    for k in 0 1 2 3 4 5 6 7 8 9; do a=$((7217+k*72)); b=$((a+71))
      ood=$f; [ $f = none ] && ood=
      if [ $v = db0 ]; then env ${ood:+SIM3D_OOD=$ood} SIM3D_K=3 SIM3D_DB=0,0,0,3 ./build/sim3d deadband $a $b $o/part$k.csv 2>$o/part$k.log &
      else env ${ood:+SIM3D_OOD=$ood} SIM3D_K=3 SIM3D_MAWARE=0.34,0.88 SIM3D_DB=0,0,0,14.3 ./build/sim3d deadband_physics $a $b $o/part$k.csv 2>$o/part$k.log & fi
    done; wait; touch $o/done
  done
done; echo done
