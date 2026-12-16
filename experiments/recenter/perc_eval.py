"""Gate perception error: compare rules, and the loss caused by the error.

Usage (from experiments/recenter):
    python3 perc_eval.py build/model_test build/detect_test build/ood_perc5 build/ood_perc10 build/ood_perc20 build/ood_shrink
Writes build/perc_eval/{summary,contrasts,refusals,by_shift}.csv.

The planner sees a gate whose posts are displaced laterally; clearance is
scored against the true gate. Maps where no route is feasible for the seen
gate are refused for all rules. The no-error reference is restricted to the
maps actually flown in each family, so the loss is paired by map/event.
"""
import sys
from pathlib import Path
import numpy as np
import pandas as pd

key = ["seed", "event"]
read = lambda d, n: pd.concat([pd.read_csv(d / p / n) for p in "ab"], ignore_index=True)
rules = ["center", "once", "twice", "model", "model_twice", "prior_detect"]
rng = np.random.default_rng(53)
res = Path("build/perc_eval"); res.mkdir(parents=True, exist_ok=True)

def prep(s):
    s = s[s.rule.isin(rules)].copy()
    s["gap"] = 1000 * np.minimum(s.g0, s.g1)
    ok = (s.crosses == 1) & (s.inside == 1) & (s.cross_ms > 0) & (s.zmin > 0)
    s["safe"] = 100. * (ok & (s.gap > 0))
    return s

f = [Path(p) for p in sys.argv[1:]]
ref = prep(pd.concat([read(f[0], "samples.csv"), read(f[1], "samples.csv").query("rule=='prior_detect'")]))
refw = {v: ref.pivot_table(index=key, columns="rule", values=v) for v in ("gap", "safe")}

def boot_ci(diff, seeds, n=4000):
    u = np.unique(seeds); rows = {x: np.where(seeds == x)[0] for x in u}
    bs = [diff[np.concatenate([rows[x] for x in rng.choice(u, len(u))])].mean() for _ in range(n)]
    return np.percentile(bs, [2.5, 97.5])

summary, contr, refusals, shift = [], [], [], []
for d in f[2:]:
    fam = d.name.replace("ood_", "")
    s = prep(read(d, "samples.csv"))
    per = read(d, "perception.csv")
    refusals.append(dict(family=fam, maps=len(per), refused=int(per.refused.sum()),
                         refused_pct=100 * per.refused.mean()))
    w = {v: s.pivot_table(index=key, columns="rule", values=v) for v in ("gap", "safe")}
    idx = w["gap"].index
    seeds = idx.get_level_values("seed").values
    rec = dict(family=fam, flights=len(idx))
    for r in rules:
        rec[f"gap_{r}"] = w["gap"][r].mean()
        rec[f"safe_{r}"] = w["safe"][r].mean()
        rec[f"gap_{r}_noerr"] = refw["gap"][r].reindex(idx).mean()
        rec[f"safe_{r}_noerr"] = refw["safe"][r].reindex(idx).mean()
    summary.append(rec)
    for r in rules:
        for v in ("gap", "safe"):
            if r != "twice":
                diff = (w[v][r] - w[v]["twice"]).values
                lo, hi = boot_ci(diff, seeds)
                contr.append(dict(family=fam, rule=r, metric=v, kind="minus_twice", value=diff.mean(), lo=lo, hi=hi))
            loss = (w[v][r] - refw[v][r].reindex(idx)).values
            lo, hi = boot_ci(loss, seeds)
            contr.append(dict(family=fam, rule=r, metric=v, kind="loss_vs_noerror", value=loss.mean(), lo=lo, hi=hi))
    # learned-vs-physics gap as a function of the seen gate-centre shift at preflight
    p = per.set_index("seed")
    sh = (1000 * 0.5 * (p.err0_pre + p.err1_pre)).abs()
    tab = pd.DataFrame({"shift_mm": sh.reindex(seeds).values,
                        "twice_minus_model_twice": (w["gap"]["twice"] - w["gap"]["model_twice"]).values,
                        "twice_loss": (w["gap"]["twice"] - refw["gap"]["twice"].reindex(idx)).values,
                        "model_twice_loss": (w["gap"]["model_twice"] - refw["gap"]["model_twice"].reindex(idx)).values})
    tab["bin"] = pd.cut(tab.shift_mm, [0, 2.5, 5, 10, 20, 100])
    g = tab.groupby("bin", observed=True).mean(numeric_only=True)
    g.insert(0, "family", fam); g["n"] = tab.groupby("bin", observed=True).size()
    shift.append(g.reset_index())

summary = pd.DataFrame(summary); summary.to_csv(res / "summary.csv", index=False)
contr = pd.DataFrame(contr); contr.to_csv(res / "contrasts.csv", index=False)
pd.DataFrame(refusals).to_csv(res / "refusals.csv", index=False)
shift = pd.concat(shift); shift.to_csv(res / "by_shift.csv", index=False)

pd.set_option("display.width", 240)
print(pd.DataFrame(refusals).round(2).to_string(index=False))
print(summary[["family", "flights"] + [f"gap_{r}" for r in rules]].round(2).to_string(index=False))
print(summary[["family"] + [f"gap_{r}_noerr" for r in rules]].round(2).to_string(index=False))
print(summary[["family"] + [f"safe_{r}" for r in rules]].round(2).to_string(index=False))
fmt = lambda x: f"{x.value:+.2f} [{x.lo:+.2f},{x.hi:+.2f}]"
for kind in ("minus_twice", "loss_vs_noerror"):
    for v in ("gap", "safe"):
        t = contr[(contr.kind == kind) & (contr.metric == v)]
        print(f"--- {v} {kind}")
        print(t.assign(ci=t.apply(fmt, axis=1)).pivot(index="family", columns="rule", values="ci").to_string())
print(shift.round(2).to_string(index=False))
