"""Evaluate the switching-prior rules and test robustness to a shift in the
disturbance-event mix.

Usage (from experiments/recenter):
    python3 prior_eval.py build/prior_test [build/model_test]
Writes <prior_test>/prior_eval/*.csv.

Distribution shift by reweighting: every flight's decisions depend only on
its own information, so a world with a different event mix is evaluated by
reweighting the six events of each map. q = share of events whose force
changes (flip, stop, onset, other; each q/4); no-change events (steady,
quiet) get (1-q)/2 each. The training mix is q = 2/3. All predictors are
frozen; only the test world changes.
"""
import sys
from pathlib import Path
import numpy as np
import pandas as pd

out = Path(sys.argv[1])
ref_dir = Path(sys.argv[2]) if len(sys.argv) > 2 else None
here = Path(__file__).resolve().parent
key = ["seed", "event"]
rng = np.random.default_rng(23)
res = out / "prior_eval"
res.mkdir(exist_ok=True)
read = lambda d, n: pd.concat([pd.read_csv(d / p / n) for p in "ab"], ignore_index=True)
s, m = read(out, "samples.csv"), read(out, "model.csv")

# 1. reproduction audit ---------------------------------------------------
ref = pd.read_csv(here / "results" / "test_samples.csv.gz")
lines = []
def audit(a, b, rules, name):
    a = a[a.rule.isin(rules)].set_index(key + ["rule"])[["g0", "g1"]]
    b = b[b.rule.isin(rules)].set_index(key + ["rule"])[["g0", "g1"]]
    j = a.join(b, rsuffix="_ref", how="inner")
    diff = float(np.abs(j[["g0", "g1"]].values - j[["g0_ref", "g1_ref"]].values).max()) if len(j) else np.nan
    lines.append(f"{name}: {len(j)} flights, max |diff| {diff:.3g} m")
audit(s, ref, ["center", "twice"], "center/twice vs results/test_samples")
if ref_dir:
    audit(s, read(ref_dir, "samples.csv"), ["model_twice"], "model_twice vs model run")
print("\n".join(lines))

# 2. prediction at 1.45 s on centre flights --------------------------------
maps = pd.read_csv(here / "results" / "test_maps.csv.gz").set_index("seed")
c = s[s.rule == "center"].set_index(key)
d = pd.DataFrame({"B": (c.g1 - c.g0) * 500., "M": (c.g1 + c.g0) * 500., "age": c.s1_0})
d["learned"] = s[s.rule == "twice"].set_index(key).bias1.reindex(d.index)
d["persist"] = m[(m.rule == "center") & (m.stage == 0)].set_index(key).bias_mm.reindex(d.index)
d["prior"] = m[(m.rule == "center_prior") & (m.stage == 0)].set_index(key).bias_mm.reindex(d.index)
d = d.reset_index()
changes = d.event.isin(["flip", "stop", "onset", "other"])
seen = (1450 - d.age) > d.seed.map(maps.change_ms)
d["group"] = np.where(~changes, "no change (" + d.event + ")",
                      np.where(seen, "change delivered", "change not yet delivered"))
def pstats(g):
    r = {}
    for p in ("learned", "persist", "prior"):
        e = g.B - g[p]
        r[f"rmse_{p}"] = np.sqrt((e ** 2).mean())
        r[f"implied_{p}"] = (g.M - e.abs()).mean()
    r["n"] = len(g)
    return pd.Series(r)
pred = pd.concat([d.groupby("group").apply(pstats, include_groups=False),
                  pstats(d).to_frame("all").T])
pred.to_csv(res / "prediction.csv")

# 3. flown outcomes by event and under reweighted worlds -------------------
s["gap"] = 1000 * np.minimum(s.g0, s.g1)
passed = (s.crosses == 1) & (s.inside == 1) & (s.cross_ms > 0) & (s.zmin > 0)
s["safe"] = 100 * (passed & (s.gap > 0))
rules = ["center", "twice", "model_twice", "prior", "prior_search"]
by_event = s.pivot_table(index="event", columns="rule", values=["gap", "safe"]).reindex(columns=rules, level=1)
by_event.to_csv(res / "by_event.csv")

wide = {v: s.pivot_table(index=key, columns="rule", values=v) for v in ("gap", "safe")}
ev = wide["gap"].index.get_level_values("event")
seeds = wide["gap"].index.get_level_values("seed").values
useeds = np.unique(seeds)
rows_of = {x: np.where(seeds == x)[0] for x in useeds}
boots = [np.concatenate([rows_of[x] for x in rng.choice(useeds, len(useeds))]) for _ in range(4000)]

def weights(q):
    w = np.where(np.isin(ev, ["steady", "quiet"]), (1 - q) / 2, q / 4)
    return w

world = []
for q in (0, 1 / 6, 1 / 3, 1 / 2, 2 / 3, 5 / 6, 1):
    w = weights(q)
    rec = {"q": round(q, 3)}
    for v in ("gap", "safe"):
        for r in rules:
            rec[f"{v}_{r}"] = np.average(wide[v][r].values, weights=w)
        for r in ("model_twice", "prior", "prior_search"):
            diff = (wide[v][r] - wide[v]["twice"]).values
            bs = [np.average(diff[i], weights=w[i]) for i in boots]
            lo, hi = np.percentile(bs, [2.5, 97.5])
            rec[f"{v}_{r}_minus_twice"] = np.average(diff, weights=w)
            rec[f"{v}_{r}_lo"], rec[f"{v}_{r}_hi"] = lo, hi
    world.append(rec)
world = pd.DataFrame(world)
world.to_csv(res / "worlds.csv", index=False)

timing = m.groupby(["rule", "stage"]).us.describe(percentiles=[.5, .99])
timing.to_csv(res / "timing.csv")

pd.set_option("display.width", 250); pd.set_option("display.max_columns", 40)
print(pred.round(2).to_string())
print(by_event.round(2).to_string())
cols = ["q"] + [f"gap_{r}" for r in rules] + [f"gap_{r}_minus_twice" for r in ("model_twice", "prior", "prior_search")]
print(world[cols].round(2).to_string(index=False))
for r in ("model_twice", "prior", "prior_search"):
    print(r, "gap vs twice:", "; ".join(f"q={a:.2f}: {b:+.2f} [{c:+.2f},{e:+.2f}]" for a, b, c, e in
          zip(world.q, world[f"gap_{r}_minus_twice"], world[f"gap_{r}_lo"], world[f"gap_{r}_hi"])))
    print(r, "safe vs twice:", "; ".join(f"q={a:.2f}: {b:+.2f} [{c:+.2f},{e:+.2f}]" for a, b, c, e in
          zip(world.q, world[f"safe_{r}_minus_twice"], world[f"safe_{r}_lo"], world[f"safe_{r}_hi"])))
print(timing.round(0).to_string())
