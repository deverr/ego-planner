"""Hybrid predictor (learned tracking term + exact geometric term) vs twice and
the model rollouts, under gate-estimate updates.

Usage (from experiments/recenter):
    python3 hybrid_eval.py build/hyb_none build/hyb_perc10 build/hyb_perc20 build/hyb_shrink build/hyb_shrink10 build/hyb_jitter10
The first folder (no perception error) is the paired reference.
Writes build/hybrid_eval/{summary,contrasts}.csv.
"""
import sys
from pathlib import Path
import numpy as np
import pandas as pd

key = ["seed", "event"]
read = lambda d, n: pd.concat([pd.read_csv(d / p / n) for p in "ab"], ignore_index=True)
rules = ["center", "twice", "model_twice", "prior_detect", "hybrid"]
rng = np.random.default_rng(67)
res = Path("build/hybrid_eval"); res.mkdir(parents=True, exist_ok=True)

def wide(d):
    s = read(d, "samples.csv")
    s = s[s.rule.isin(rules)].copy()
    s["gap"] = 1000 * np.minimum(s.g0, s.g1)
    ok = (s.crosses == 1) & (s.inside == 1) & (s.cross_ms > 0) & (s.zmin > 0)
    s["safe"] = 100. * (ok & (s.gap > 0))
    return {v: s.pivot_table(index=key, columns="rule", values=v) for v in ("gap", "safe")}

def ci(diff, seeds, n=4000):
    u = np.unique(seeds); rows = {x: np.where(seeds == x)[0] for x in u}
    bs = [diff[np.concatenate([rows[x] for x in rng.choice(u, len(u))])].mean() for _ in range(n)]
    return np.percentile(bs, [2.5, 97.5])

folders = [Path(p) for p in sys.argv[1:]]
ref = wide(folders[0])
summary, contr = [], []
for d in folders:
    fam = d.name.replace("hyb_", "")
    w = wide(d)
    idx = w["gap"].index
    seeds = idx.get_level_values("seed").values
    rec = dict(condition=fam, flights=len(idx), maps=len(np.unique(seeds)))
    for r in rules:
        rec[f"gap_{r}"] = w["gap"][r].mean()
        rec[f"safe_{r}"] = w["safe"][r].mean()
        rec[f"loss_{r}"] = (w["gap"][r] - ref["gap"][r].reindex(idx)).mean()
    summary.append(rec)
    for a, b in (("hybrid", "twice"), ("hybrid", "model_twice"), ("twice", "model_twice")):
        for v in ("gap", "safe"):
            diff = (w[v][a] - w[v][b]).values
            lo, hi = ci(diff, seeds)
            contr.append(dict(condition=fam, contrast=f"{a} - {b}", metric=v, value=diff.mean(), lo=lo, hi=hi))
summary = pd.DataFrame(summary); summary.to_csv(res / "summary.csv", index=False)
contr = pd.DataFrame(contr); contr.to_csv(res / "contrasts.csv", index=False)

pd.set_option("display.width", 240)
print(summary[["condition", "maps", "flights"] + [f"gap_{r}" for r in rules]].round(2).to_string(index=False))
print(summary[["condition"] + [f"safe_{r}" for r in rules]].round(2).to_string(index=False))
print(summary[["condition"] + [f"loss_{r}" for r in rules]].round(2).to_string(index=False))
t = contr.assign(ci=contr.apply(lambda x: f"{x.value:+.2f} [{x.lo:+.2f},{x.hi:+.2f}]", axis=1))
for v in ("gap", "safe"):
    print("---", v)
    print(t[t.metric == v].pivot(index="condition", columns="contrast", values="ci")
          .reindex([f.name.replace("hyb_", "") for f in folders]).to_string())
