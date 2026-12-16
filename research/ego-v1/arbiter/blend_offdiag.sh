#!/bin/bash
# Off-diagonal stage weights (w1 != w2): exact runs for checking the stage-2 counterfactual.
cd "$(dirname "$0")"
jobs=()
for p in "0 1" "1 0" "0.3 1" "0.6 0.2"; do
  set -- $p
  jobs+=("none train $1 $2 7001 7216")
  for f in none early late strong weak ramp gust soft perc5 perc10 perc20 shrink shrink10 jitter10; do jobs+=("$f test $1 $2 7217 7936"); done
done
printf "%s\n" "${jobs[@]}" | xargs -P 5 -L 1 bash -c 'f=$0; set=$1; w1=$2; w2=$3; a=$4; b=$5; o=build/bl2_${set}_${f}_w${w1}_${w2}; [ -e $o ] && exit 0; if [ $f = none ]; then fam=""; else fam=$f; fi; OOD=$fam BLEND_W1=$w1 BLEND_W2=$w2 MODEL_K=6 LIVE=blend bash collect.sh $o $a $b >/dev/null 2>&1; echo "$o rc=$?"'
echo ALLDONE
