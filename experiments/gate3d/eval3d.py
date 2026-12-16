"""Evaluate the 3-D gate test runs.
Usage: python3 eval3d.py data/test   -> data/test/eval/*.csv
"""
import sys, glob
from pathlib import Path
import numpy as np
import pandas as pd

src = Path(sys.argv[1]); res = src / "eval"; res.mkdir(exist_ok=True)
d = pd.concat(pd.read_csv(f) for f in sorted(glob.glob(str(src / "part*.csv"))))
key = ["seed", "event"]
rules = ["center", "once", "twice", "model", "model_twice"]
rng = np.random.default_rng(71)
d["gap"] = 1000 * d[["d0", "d1", "dbot", "dtop"]].min(1)
d["gap_posts"] = 1000 * d[["d0", "d1"]].min(1)
d["gap_bars"] = 1000 * d[["dbot", "dtop"]].min(1)
d["safe"] = 100. * ((d.crosses == 1) & (d.inside == 1) & (d.zmin > 0) & (d.gap > 0))
d["hit"] = 100. * (d.gap <= 0)
metrics = ["gap", "gap_posts", "gap_bars", "safe", "hit"]
summary = d.groupby("rule")[metrics].mean().reindex(rules)
summary.to_csv(res / "summary.csv")

W = {m: d.pivot_table(index=key, columns="rule", values=m) for m in metrics}
ev = W["gap"].index.get_level_values("event")
seeds = W["gap"].index.get_level_values("seed").values
u = np.unique(seeds); rows = {x: np.where(seeds == x)[0] for x in u}
boots = [np.concatenate([rows[x] for x in rng.choice(u, len(u))]) for _ in range(4000)]
contr = []
for q in (None, 0., 1.):
    w = np.ones(len(ev)) if q is None else np.where(np.isin(ev, ["steady", "quiet"]), (1 - q) / 2, q / 4)
    for a, b in (("twice", "model_twice"), ("once", "model"), ("twice", "once"), ("model_twice", "model"),
                 ("twice", "center"), ("model_twice", "center")):
        for m in ("gap", "gap_posts", "gap_bars", "safe"):
            diff = (W[m][a] - W[m][b]).values
            bs = [np.average(diff[i], weights=w[i]) for i in boots]
            lo, hi = np.percentile(bs, [2.5, 97.5])
            contr.append(dict(world="training mix" if q is None else f"q={q:g}", contrast=f"{a} - {b}",
                              metric=m, value=np.average(diff, weights=w), lo=lo, hi=hi))
contr = pd.DataFrame(contr); contr.to_csv(res / "contrasts.csv", index=False)

# prediction at 1.45 s on centre flights, per axis
c = d[d.rule == "center"].set_index(key)
o = d[d.rule == "once"].set_index(key)
pr = []
for ax, B, M, L, P in (("y (posts)", 500 * (c.d1 - c.d0), 500 * (c.d1 + c.d0), o.p1y, c.m1y),
                       ("z (bars)", 500 * (c.dtop - c.dbot), 500 * (c.dtop + c.dbot), o.p1z, c.m1z)):
    for name, p in (("zero", 0 * B), ("learned", L.reindex(B.index)), ("physics", P)):
        e = B - p
        pr.append(dict(axis=ax, predictor=name, rmse=np.sqrt((e ** 2).mean()),
                       r2=1 - (e ** 2).mean() / B.var(ddof=0), implied=(M - e.abs()).mean()))
pr = pd.DataFrame(pr); pr.to_csv(res / "prediction.csv", index=False)
by_event = d.pivot_table(index="event", columns="rule", values="gap")[rules]
by_event.to_csv(res / "by_event.csv")

pd.set_option("display.width", 220)
print(summary.round(2).to_string())
print(pr.round(3).to_string(index=False))
print(by_event.round(2).to_string())
t = contr.assign(ci=contr.apply(lambda x: f"{x.value:+.2f} [{x.lo:+.2f},{x.hi:+.2f}]", axis=1))
for m in ("gap", "gap_posts", "gap_bars", "safe"):
    print("---", m)
    print(t[t.metric == m].pivot(index="contrast", columns="world", values="ci").to_string())
