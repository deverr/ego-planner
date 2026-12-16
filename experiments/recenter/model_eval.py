"""Evaluate the model-based rules against the learned once / twice rules.

Usage (from experiments/recenter):
    python3 model_eval.py build/model_test            # folder made by collect.sh
Reads <folder>/{a,b}/samples.csv and model.csv. Writes <folder>/model_eval/*.csv.

1. Reproduction audit: center / once / twice must equal results/test_samples.csv.gz.
2. Prediction at 1.45 s on centre flights: model rollout vs the learned
   first-stage prediction (bias1 of the once flight, identical inputs).
3. Flown outcomes per rule, paired by map/event, bootstrap over maps.
"""
import sys
from pathlib import Path
import numpy as np
import pandas as pd

out = Path(sys.argv[1])
key = ["seed", "event"]
samples = pd.concat([pd.read_csv(out / p / "samples.csv") for p in "ab"], ignore_index=True)
model = pd.concat([pd.read_csv(out / p / "model.csv") for p in "ab"], ignore_index=True)
res = out / "model_eval"
res.mkdir(exist_ok=True)
rng = np.random.default_rng(11)

# 1. reproduction audit ---------------------------------------------------
ref = pd.read_csv(Path(__file__).resolve().parent / "results" / "test_samples.csv.gz")
common = sorted(set(samples.seed) & set(ref.seed))
a = samples[samples.rule.isin(["center", "once", "twice"]) & samples.seed.isin(common)].set_index(key + ["rule"])
b = ref[ref.rule.isin(["center", "once", "twice"]) & ref.seed.isin(common)].set_index(key + ["rule"])
j = a[["g0", "g1"]].join(b[["g0", "g1"]], rsuffix="_ref", how="inner")
audit = float(np.abs(j[["g0", "g1"]].values - j[["g0_ref", "g1_ref"]].values).max()) if len(j) else np.nan
print(f"reproduction: {len(j)} matched flights, max |clearance diff| = {audit:.3g} m")

# 2. prediction accuracy at the first decision ----------------------------
c = samples[samples.rule == "center"].set_index(key)
B = (c.g1 - c.g0) * 500.
M = (c.g1 + c.g0) * 500.
mp = model[(model.rule == "center") & (model.stage == 0)].set_index(key).bias_mm.reindex(c.index)
lp = samples[samples.rule == "once"].set_index(key).bias1.reindex(c.index)
pred_rows = []
for name, p in [("zero (centre)", pd.Series(0., index=c.index)), ("learned (repo model)", lp), ("model rollout", mp)]:
    e = B - p
    imp = M - (B - p).abs()
    pred_rows.append(dict(predictor=name, n=int(p.notna().sum()), rmse_mm=float(np.sqrt((e ** 2).mean())),
                          r2=float(1 - (e ** 2).mean() / B.var(ddof=0)),
                          implied_min_mm=float(imp.mean()), implied_contacts=int((imp <= 0).sum())))
pred = pd.DataFrame(pred_rows)
by_c = []
for C, g in c.groupby("C"):
    i = g.index
    by_c.append(dict(C=C, rmse_learned=float(np.sqrt(((B[i] - lp[i]) ** 2).mean())),
                     rmse_model=float(np.sqrt(((B[i] - mp[i]) ** 2).mean())), sd_B=float(B[i].std(ddof=0))))
pred.to_csv(res / "prediction.csv", index=False)
pd.DataFrame(by_c).to_csv(res / "prediction_by_delay.csv", index=False)

# 3. flown outcomes ----------------------------------------------------------
d = samples.copy()
d["gap"] = 1000 * np.minimum(d.g0, d.g1)
passed = (d.crosses == 1) & (d.inside == 1) & (d.cross_ms > 0) & (d.zmin > 0)
d["hit"] = 100 * (d.gap <= 0)
d["safe"] = 100 * (passed & (d.gap > 0))
rules = ["center", "once", "twice", "model", "model_twice", "model_search"]
summary = d.groupby("rule")[["gap", "hit", "safe"]].mean().reindex(rules)
summary["n"] = d.groupby("rule").size().reindex(rules)
summary.to_csv(res / "outcomes.csv")

wide = {m: d.pivot_table(index=key, columns="rule", values=m) for m in ("gap", "hit", "safe")}
seeds = wide["gap"].index.get_level_values("seed").values
useeds = np.unique(seeds)
rows_of = {s: np.where(seeds == s)[0] for s in useeds}
boots = [np.concatenate([rows_of[s] for s in rng.choice(useeds, len(useeds))]) for _ in range(10000)]
contr = []
for new in ["model", "model_twice", "model_search"]:
    for base in ["center", "once", "twice"]:
        for m in ("gap", "safe", "hit"):
            diff = (wide[m][new] - wide[m][base]).values
            bs = np.array([diff[i].mean() for i in boots])
            lo, hi = np.percentile(bs, [2.5, 97.5])
            contr.append(dict(rule=new, base=base, metric=m, diff=diff.mean(), lo=lo, hi=hi))
contr = pd.DataFrame(contr)
contr.to_csv(res / "contrasts.csv", index=False)

timing = model.groupby(["rule", "stage"]).us.describe(percentiles=[.5, .99])
timing.to_csv(res / "timing.csv")

pd.set_option("display.width", 200)
print(pred.round(3).to_string(index=False))
print(pd.DataFrame(by_c).round(2).to_string(index=False))
print(summary.round(3).to_string())
print(contr.round(3).to_string(index=False))
print(timing.round(1).to_string())
