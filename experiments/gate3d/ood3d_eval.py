"""3-D gate: out-of-distribution and perception families vs filtered physics.
Usage (from experiments/gate3d): python3 ood3d_eval.py
Reads data/ood_none and data/ood_<family>; writes data/ood_eval/{summary,contrasts}.csv.
"""
import glob
from pathlib import Path
import numpy as np
import pandas as pd

fams = ["none", "early", "late", "strong", "weak", "ramp", "gust", "soft",
        "perc5", "perc10", "perc20", "shrink", "shrink10", "jitter10"]
rules = ["center", "once", "twice", "hybrid", "model_twice", "modelf", "modelf_twice"]
key = ["seed", "event"]
res = Path("data/ood_eval"); res.mkdir(exist_ok=True)
rng = np.random.default_rng(97)

def load(f):
    d = pd.concat(pd.read_csv(p) for p in sorted(glob.glob(f"data/ood_{f}/part*.csv")))
    d["gap"] = 1000 * d[["d0", "d1", "dbot", "dtop"]].min(1)
    d["posts"] = 1000 * d[["d0", "d1"]].min(1)
    d["bars"] = 1000 * d[["dbot", "dtop"]].min(1)
    d["safe"] = 100. * ((d.crosses == 1) & (d.inside == 1) & (d.zmin > 0) & (d.gap > 0))
    return {m: d.pivot_table(index=key, columns="rule", values=m)[rules] for m in ("gap", "posts", "bars", "safe")}

ref = load("none")
summary, contr = [], []
for f in fams:
    W = load(f)
    idx = W["gap"].index
    rec = {"family": f, "maps": idx.get_level_values("seed").nunique(), "flights": len(idx)}
    for r in rules:
        for m in ("gap", "safe"):
            rec[f"{m}_{r}"] = W[m][r].mean()
        rec[f"loss_{r}"] = (W["gap"][r] - ref["gap"][r].reindex(idx)).mean()
    summary.append(rec)
    ev = idx.get_level_values("event"); seeds = idx.get_level_values("seed").values
    u = np.unique(seeds); rows = {x: np.where(seeds == x)[0] for x in u}
    boots = [np.concatenate([rows[x] for x in rng.choice(u, len(u))]) for _ in range(3000)]
    for world, q in (("training mix", None), ("q=0", 0.), ("q=1", 1.)):
        w = np.ones(len(ev)) if q is None else np.where(np.isin(ev, ["steady", "quiet"]), (1 - q) / 2, q / 4)
        for a, b in (("twice", "modelf_twice"), ("hybrid", "modelf_twice"), ("hybrid", "modelf"), ("hybrid", "twice")):
            for m in ("gap", "safe", "posts", "bars"):
                diff = (W[m][a] - W[m][b]).values
                bs = [np.average(diff[i], weights=w[i]) for i in boots]
                lo, hi = np.percentile(bs, [2.5, 97.5])
                contr.append(dict(family=f, world=world, contrast=f"{a} - {b}", metric=m,
                                  value=np.average(diff, weights=w), lo=lo, hi=hi))
summary = pd.DataFrame(summary); summary.to_csv(res / "summary.csv", index=False)
contr = pd.DataFrame(contr); contr.to_csv(res / "contrasts.csv", index=False)
pd.set_option("display.width", 250)
print(summary[["family", "maps"] + [f"gap_{r}" for r in rules]].round(2).to_string(index=False))
print(summary[["family"] + [f"safe_{r}" for r in rules]].round(2).to_string(index=False))
t = contr.assign(ci=contr.apply(lambda x: f"{x.value:+.2f} [{x.lo:+.2f},{x.hi:+.2f}]", axis=1))
for c in ("hybrid - modelf_twice", "hybrid - modelf", "hybrid - twice"):
    for m in ("gap", "safe"):
        print("---", c, m)
        print(t[(t.contrast == c) & (t.metric == m)].pivot(index="family", columns="world", values="ci").reindex(fams).to_string())
