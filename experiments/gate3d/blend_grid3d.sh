#!/bin/bash
# 3-D weight grid for the blend rule: 15 conditions x 11 weights, 10 processes per run.
cd "$(dirname "$0")"
run(){ # name first last fam w parts
  local o=data/bl_$1_w$5; [ -e $o/done ] && return; mkdir -p $o
  local n=$(( ($3-$2+1) )); local step=$(( (n+9)/10 ))
  for k in 0 1 2 3 4 5 6 7 8 9; do a=$(($2+k*step)); b=$((a+step-1)); [ $b -gt $3 ] && b=$3; [ $a -gt $3 ] && continue
    if [ "$4" = none ]; then SIM3D_W=$5 SIM3D_K=3 ./build/sim3d blend $a $b $o/part$k.csv 2>$o/part$k.log &
    else SIM3D_OOD=$4 SIM3D_W=$5 SIM3D_K=3 ./build/sim3d blend $a $b $o/part$k.csv 2>$o/part$k.log & fi
  done; wait; touch $o/done; echo "$o"
}
for w in 0 0.1 0.2 0.3 0.4 0.5 0.6 0.7 0.8 0.9 1; do
  run train_none 7001 7216 none $w
  for f in none early late strong weak ramp gust soft perc5 perc10 perc20 shrink shrink10 jitter10; do run test_$f 7217 7936 $f $w; done
done
echo ALLDONE
