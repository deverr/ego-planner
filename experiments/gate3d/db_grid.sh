#!/bin/bash
# Deadband grid on training maps: tau_1z x tau_2z (tau_y = 0), plus the theoretical point.
cd "$(dirname "$0")"
one(){ local o=data/db_train/$1.csv; [ -s $o ] && return; SIM3D_K=3 SIM3D_DB=$2 ./build/sim3d deadband 7001 7216 $o.tmp 2>$o.log && mv $o.tmp $o; }
n=0
for t1 in 0 3 6 9 12 1000; do for t2 in 0 5 10 15 20 1000; do
  one "z${t1}_${t2}" "0,$t1,0,$t2" & n=$((n+1)); [ $((n%10)) -eq 0 ] && wait
done; done
one theory "0.37,4.47,1.21,8.76" &
one theory_z "0,4.47,0,8.76" &
wait; echo done
