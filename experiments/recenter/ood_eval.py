"""Out-of-distribution families: learned rules vs model-based rules.

Usage (from experiments/recenter):
    python3 ood_eval.py build/model_test build/detect_test build/ood_early build/ood_late ...
The first two folders form the in-distribution reference ("train-like").
Writes build/ood_eval/{summary,contrasts,by_event}.csv.

Families (simulate.cpp, -DOOD, env OOD=...):
  early   switch at 800-1150 ms (training 1261-1579)
  late    switch at 1750-1950 ms
  strong  force 0.33-0.45 N (training 0.13-0.31; observer saturates at 0.35)
  weak    force 0.05-0.12 N
  ramp    500 ms linear ramp instead of a step
  gust    OU gust (std 0.08 N, 150 ms) added to every event
  soft    controller gains kx 4.0, kv 2.8 instead of 5.7, 3.4
"""
import sys
from pathlib import Path
import numpy as np
import pandas as pd

key = ["seed", "event"]
read = lambda d, n: pd.concat([pd.read_csv(d / p / n) for p in "ab"], ignore_index=True)
rules = ["center", "once", "twice", "model", "model_twice", "prior_detect"]
rng = np.random.default_rng(41)
res = Path("build/ood_eval"); res.mkdir(parents=True, exist_ok=True)

def table(samples):
    s = samples[samples.rule.isin(rules)].copy()
    s["gap"] = 1000 * np.minimum(s.g0, s.g1)
    ok = (s.crosses == 1) & (s.inside == 1) & (s.cross_ms > 0) & (s.zmin > 0)
    s["safe"] = 100. * (ok & (s.gap > 0))
    return s

folders = [Path(p) for p in sys.argv[1:]]
sets = {"in-distribution": table(pd.concat([read(folders[0], "samples.csv"),
                                             read(folders[1], "samples.csv").query("rule=='prior_detect'")]))}
for f in folders[2:]:
    sets[f.name.replace("ood_", "")] = table(read(f, "samples.csv"))

summary, contr, events = [], [], []
for fam, s in sets.items():
    wide = {v: s.pivot_table(index=key, columns="rule", values=v) for v in ("gap", "safe")}
    seeds = wide["gap"].index.get_level_values("seed").values
    useeds = np.unique(seeds)
    rows_of = {x: np.where(seeds == x)[0] for x in useeds}
    boots = [np.concatenate([rows_of[x] for x in rng.choice(useeds, len(useeds))]) for _ in range(4000)]
    rec = {"family": fam, "n": len(wide["gap"])}
    for r in rules:
        rec[f"gap_{r}"] = wide["gap"][r].mean()
        rec[f"safe_{r}"] = wide["safe"][r].mean()
    summary.append(rec)
    for r in ("once", "model", "model_twice", "prior_detect", "center"):
        for v in ("gap", "safe"):
            diff = (wide[v][r] - wide[v]["twice"]).values
            bs = [diff[i].mean() for i in boots]
            lo, hi = np.percentile(bs, [2.5, 97.5])
            contr.append(dict(family=fam, rule=r, metric=v, minus_twice=diff.mean(), lo=lo, hi=hi))
    e = wide["gap"].groupby(level="event").mean()
    e.insert(0, "family", fam)
    events.append(e.reset_index())

summary = pd.DataFrame(summary); summary.to_csv(res / "summary.csv", index=False)
contr = pd.DataFrame(contr); contr.to_csv(res / "contrasts.csv", index=False)
pd.concat(events).to_csv(res / "by_event.csv", index=False)

pd.set_option("display.width", 230)
print(summary[["family", "n"] + [f"gap_{r}" for r in rules]].round(2).to_string(index=False))
print(summary[["family"] + [f"safe_{r}" for r in rules]].round(2).to_string(index=False))
g = contr[contr.metric == "gap"]
print(g.assign(ci=g.apply(lambda x: f"{x.minus_twice:+.2f} [{x.lo:+.2f},{x.hi:+.2f}]", axis=1))
       .pivot(index="family", columns="rule", values="ci").reindex(list(sets)).to_string())
sf = contr[contr.metric == "safe"]
print(sf.assign(ci=sf.apply(lambda x: f"{x.minus_twice:+.2f} [{x.lo:+.2f},{x.hi:+.2f}]", axis=1))
        .pivot(index="family", columns="rule", values="ci").reindex(list(sets)).to_string())
