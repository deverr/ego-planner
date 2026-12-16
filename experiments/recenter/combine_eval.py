"""Combine the model, prior and detect runs into one comparison.

Usage (from experiments/recenter):
    python3 combine_eval.py build/model_test build/prior_test build/detect_test
Writes build/combined_eval/{audit,worlds,by_event,prediction}.csv.

Every run re-flies center and twice; the audit checks that shared rules agree
exactly across runs, so flights of different runs can be paired by map/event.
World reweighting as in prior_eval.py: q = share of force-changing events.
"""
import sys
from pathlib import Path
import numpy as np
import pandas as pd

runs = [Path(p) for p in sys.argv[1:]]
key = ["seed", "event"]
read = lambda d, n: pd.concat([pd.read_csv(d / p / n) for p in "ab"], ignore_index=True)
res = Path("build/combined_eval"); res.mkdir(parents=True, exist_ok=True)
rng = np.random.default_rng(31)

frames, models, audit = {}, [], []
for r in runs:
    s = read(r, "samples.csv")
    models.append(read(r, "model.csv"))
    for rule, g in s.groupby("rule"):
        g = g.set_index(key)[["g0", "g1", "crosses", "inside", "cross_ms", "zmin", "bias1"]]
        if rule in frames:
            j = frames[rule][["g0", "g1"]].join(g[["g0", "g1"]], rsuffix="_n", how="inner")
            audit.append(dict(rule=rule, run=str(r), n=len(j),
                              max_diff=float(np.abs(j[["g0", "g1"]].values - j[["g0_n", "g1_n"]].values).max())))
        else:
            frames[rule] = g
audit = pd.DataFrame(audit); audit.to_csv(res / "audit.csv", index=False)
print(audit.to_string(index=False))

rules = ["center", "once", "model", "twice", "model_twice", "model_search", "prior", "prior_search", "prior_detect"]
rules = [r for r in rules if r in frames]
gap = pd.DataFrame({r: 1000 * np.minimum(frames[r].g0, frames[r].g1) for r in rules})
ok = lambda f: (f.crosses == 1) & (f.inside == 1) & (f.cross_ms > 0) & (f.zmin > 0)
safe = pd.DataFrame({r: 100. * (ok(frames[r]) & (gap[r] > 0)) for r in rules})
idx = gap.dropna().index
gap, safe = gap.loc[idx], safe.loc[idx]
pd.concat({"gap": gap.groupby(level="event").mean(), "safe": safe.groupby(level="event").mean()}, axis=1) \
  .to_csv(res / "by_event.csv")

ev = idx.get_level_values("event")
seeds = idx.get_level_values("seed").values
useeds = np.unique(seeds)
rows_of = {x: np.where(seeds == x)[0] for x in useeds}
boots = [np.concatenate([rows_of[x] for x in rng.choice(useeds, len(useeds))]) for _ in range(4000)]
rows = []
for q in (0, 1 / 3, 2 / 3, 1):
    w = np.where(np.isin(ev, ["steady", "quiet"]), (1 - q) / 2, q / 4)
    for r in rules:
        rec = dict(q=round(q, 3), rule=r)
        for name, tab in (("gap", gap), ("safe", safe)):
            rec[name] = np.average(tab[r].values, weights=w)
            diff = (tab[r] - tab["twice"]).values
            bs = [np.average(diff[i], weights=w[i]) for i in boots]
            rec[f"{name}_vs_twice"] = np.average(diff, weights=w)
            rec[f"{name}_lo"], rec[f"{name}_hi"] = np.percentile(bs, [2.5, 97.5])
        rows.append(rec)
worlds = pd.DataFrame(rows); worlds.to_csv(res / "worlds.csv", index=False)

# prediction accuracy at 1.45 s on centre flights
m = pd.concat(models, ignore_index=True)
c = frames["center"]
B, M = (c.g1 - c.g0) * 500., (c.g1 + c.g0) * 500.
preds = {"learned": frames["twice"].bias1}
for name in ("center", "center_prior", "center_prior_detect"):
    sub = m[(m.rule == name) & (m.stage == 0)].drop_duplicates(key).set_index(key).bias_mm
    if len(sub): preds[{"center": "persist"}.get(name, name.replace("center_", ""))] = sub
pr = []
for name, p in preds.items():
    p = p.reindex(c.index); e = B - p
    pr.append(dict(predictor=name, rmse=np.sqrt((e ** 2).mean()), implied=(M - e.abs()).mean()))
pd.DataFrame(pr).to_csv(res / "prediction.csv", index=False)

pd.set_option("display.width", 220)
print(pd.DataFrame(pr).round(2).to_string(index=False))
print(gap.groupby(level="event").mean().round(2).to_string())
print(worlds.round(2).to_string(index=False))
