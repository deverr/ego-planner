"""Re-evaluate the out-of-distribution and perception conditions against the
filtered physics rollout (modelf, modelf_twice; K = 6 chosen on training maps).

Usage (from experiments/recenter):  python3 refilt_eval.py
Reads build/of_<f> (new: center, twice, model, model_twice, modelf, modelf_twice),
build/ood_<f> or build/hyb_<f> (earlier runs: twice, hybrid, ...), and the
in-distribution runs build/filt_test and build/hyb_none.
Writes build/refilt_eval/{audit,summary,contrasts}.csv.
"""
from pathlib import Path
import numpy as np
import pandas as pd

key = ["seed", "event"]
B = Path("build")
read = lambda d: pd.concat([pd.read_csv(B / d / p / "samples.csv") for p in "ab"], ignore_index=True)
res = B / "refilt_eval"; res.mkdir(exist_ok=True)
rng = np.random.default_rng(83)

conditions = {"in-distribution": ("filt_test", ["hyb_none"])}
for f in ("early", "late", "strong", "weak", "ramp", "gust", "soft", "perc5"):
    conditions[f] = (f"of_{f}", [f"ood_{f}"])
for f in ("perc10", "perc20", "shrink", "shrink10", "jitter10"):
    earlier = [f"ood_{f}"] if (B / f"ood_{f}").exists() else []
    conditions[f] = (f"of_{f}", earlier + [f"hyb_{f}"])

audit, summary, contr = [], [], []
for name, (new, olds) in conditions.items():
    s = read(new)
    frames = {r: g.set_index(key) for r, g in s.groupby("rule")}
    for old in olds:
        o = read(old)
        for r, g in o.groupby("rule"):
            g = g.set_index(key)
            if r in frames:
                j = frames[r][["g0", "g1"]].join(g[["g0", "g1"]], rsuffix="_o", how="inner")
                audit.append(dict(condition=name, rule=r, run=old, n=len(j),
                                  max_diff=float(np.abs(j[["g0", "g1"]].values - j[["g0_o", "g1_o"]].values).max())))
            else:
                frames[r] = g
    if "hybrid" not in frames:            # static or no perception error: hybrid == twice exactly
        frames["hybrid"] = frames["twice"]
    rules = [r for r in ("center", "twice", "hybrid", "model_twice", "modelf", "modelf_twice") if r in frames]
    gap = pd.DataFrame({r: 1000 * np.minimum(frames[r].g0, frames[r].g1) for r in rules}).dropna()
    ok = lambda fr: (fr.crosses == 1) & (fr.inside == 1) & (fr.cross_ms > 0) & (fr.zmin > 0)
    safe = pd.DataFrame({r: 100. * (ok(frames[r]) & (1000 * np.minimum(frames[r].g0, frames[r].g1) > 0)) for r in rules}).loc[gap.index]
    rec = {"condition": name, "flights": len(gap)}
    for r in rules:
        rec[f"gap_{r}"] = gap[r].mean(); rec[f"safe_{r}"] = safe[r].mean()
    summary.append(rec)
    ev = gap.index.get_level_values("event")
    seeds = gap.index.get_level_values("seed").values
    u = np.unique(seeds); rows = {x: np.where(seeds == x)[0] for x in u}
    boots = [np.concatenate([rows[x] for x in rng.choice(u, len(u))]) for _ in range(3000)]
    for world, q in (("training mix", None), ("q=0", 0.), ("q=1", 1.)):
        w = np.ones(len(ev)) if q is None else np.where(np.isin(ev, ["steady", "quiet"]), (1 - q) / 2, q / 4)
        for a, b in (("twice", "modelf_twice"), ("twice", "modelf"), ("hybrid", "modelf_twice"), ("hybrid", "modelf"),
                     ("modelf_twice", "model_twice")):
            for v, tab in (("gap", gap), ("safe", safe)):
                diff = (tab[a] - tab[b]).values
                bs = [np.average(diff[i], weights=w[i]) for i in boots]
                lo, hi = np.percentile(bs, [2.5, 97.5])
                contr.append(dict(condition=name, world=world, contrast=f"{a} - {b}", metric=v,
                                  value=np.average(diff, weights=w), lo=lo, hi=hi))

audit = pd.DataFrame(audit); audit.to_csv(res / "audit.csv", index=False)
summary = pd.DataFrame(summary); summary.to_csv(res / "summary.csv", index=False)
contr = pd.DataFrame(contr); contr.to_csv(res / "contrasts.csv", index=False)

pd.set_option("display.width", 250)
print("audit max diff over", len(audit), "rule/run pairs:", audit.max_diff.max())
print(summary[["condition", "flights"] + [c for c in summary.columns if c.startswith("gap_")]].round(2).to_string(index=False))
t = contr.assign(ci=contr.apply(lambda x: f"{x.value:+.2f} [{x.lo:+.2f},{x.hi:+.2f}]", axis=1))
for c in ("twice - modelf_twice", "hybrid - modelf_twice", "hybrid - modelf"):
    for v in ("gap", "safe"):
        print("---", c, v)
        print(t[(t.contrast == c) & (t.metric == v)].pivot(index="condition", columns="world", values="ci")
              .reindex(list(conditions)).to_string())
