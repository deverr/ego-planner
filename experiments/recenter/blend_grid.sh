#!/bin/bash
# Weight grid for the blend rule: 15 conditions x 11 weights, 5 runs at a time (2 processes each).
cd "$(dirname "$0")"
jobs=()
for w in 0 0.1 0.2 0.3 0.4 0.5 0.6 0.7 0.8 0.9 1; do
  jobs+=("none train $w 7001 7216")
  for f in none early late strong weak ramp gust soft perc5 perc10 perc20 shrink shrink10 jitter10; do jobs+=("$f test $w 7217 7936"); done
done
printf "%s\n" "${jobs[@]}" | xargs -P 5 -L 1 bash -c 'f=$0; set=$1; w=$2; a=$3; b=$4; o=build/bl_${set}_${f}_w$w; [ -e $o ] && exit 0; if [ $f = none ]; then fam=""; else fam=$f; fi; OOD=$fam BLEND_W=$w MODEL_K=6 LIVE=blend bash collect.sh $o $a $b >/dev/null 2>&1; echo "$o rc=$?"'
echo ALLDONE
