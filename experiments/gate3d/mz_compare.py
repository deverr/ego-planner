"""Paired contrasts (map bootstrap) among hybrid, modelf_twice and their M-aware versions, 14 test conditions,
under the training mix and q = 0 / 1 reweighting. Writes data/mz_compare.csv."""
import glob, numpy as np, pandas as pd
fams = ["none", "early", "late", "strong", "weak", "ramp", "gust", "soft",
        "perc5", "perc10", "perc20", "shrink", "shrink10", "jitter10"]
key = ["seed", "event"]
def load(path, rule=None):
    d = pd.concat(pd.read_csv(p) for p in sorted(glob.glob(f"{path}/part*.csv")))
    if rule: d = d[d.rule == rule]
    d["gap"] = 1000 * d[["d0", "d1", "dbot", "dtop"]].min(1)
    d["safe"] = 100. * ((d.crosses == 1) & (d.inside == 1) & (d.zmin > 0) & (d.gap > 0))
    return d.set_index(key)
pairs = [("hybrid_m", "hybrid"), ("modelf_twice_m", "modelf_twice"), ("hybrid_m", "modelf_twice_m"),
         ("hybrid", "modelf_twice"), ("hybrid_m_theory", "hybrid"), ("hybrid_m", "center")]
rng = np.random.default_rng(11)
out = []
for f in fams:
    R = {"hybrid": load(f"data/ood_{f}", "hybrid"), "modelf_twice": load(f"data/ood_{f}", "modelf_twice"),
         "center": load(f"data/ood_{f}", "center"),
         "hybrid_m": load(f"data/mz_{f}"), "modelf_twice_m": load(f"data/mzp_{f}"), "hybrid_m_theory": load(f"data/mzt_{f}")}
    idx = R["hybrid"].index
    for r in R: assert R[r].index.equals(idx) or set(R[r].index) == set(idx), (f, r)
    R = {r: v.loc[idx] for r, v in R.items()}
    ev = idx.get_level_values("event"); seeds = idx.get_level_values("seed").values
    u = np.unique(seeds); rows = {x: np.where(seeds == x)[0] for x in u}
    boots = [np.concatenate([rows[x] for x in rng.choice(u, len(u))]) for _ in range(2000)]
    for world, q in (("mix", None), ("q=0", 0.), ("q=1", 1.)):
        w = np.ones(len(ev)) if q is None else np.where(np.isin(ev, ["steady", "quiet"]), (1 - q) / 2, q / 4)
        rec = dict(family=f, world=world)
        for r in R: rec[f"gap_{r}"] = np.average(R[r].gap.values, weights=w); rec[f"safe_{r}"] = np.average(R[r].safe.values, weights=w)
        for a, b in pairs:
            for m in ("gap", "safe"):
                d = R[a][m].values - R[b][m].values
                bs = [np.average(d[i], weights=w[i]) for i in boots]
                k = f"{m}:{a}-{b}"
                rec[k] = np.average(d, weights=w); rec[k + "_lo"], rec[k + "_hi"] = np.percentile(bs, [2.5, 97.5])
        out.append(rec)
out = pd.DataFrame(out); out.to_csv("data/mz_compare.csv", index=False)
pd.set_option("display.width", 260)
show = out[["family", "world", "gap_hybrid", "gap_hybrid_m", "gap_modelf_twice", "gap_modelf_twice_m"]].copy()
for a, b in pairs[:5]:
    k = f"gap:{a}-{b}"
    show[k.replace("gap:", "")] = out.apply(lambda r, k=k: f"{r[k]:+.2f} [{r[k + '_lo']:+.2f},{r[k + '_hi']:+.2f}]", axis=1)
print(show.round(2).to_string(index=False))
for a, b in pairs:
    for m in ("gap", "safe"):
        k = f"{m}:{a}-{b}"
        line = []
        for world in ("mix", "q=0", "q=1"):
            s = out[out.world == world]
            line.append(f"{world}: +{(s[k + '_lo'] > 0).sum()}/{((s[k + '_lo'] <= 0) & (s[k + '_hi'] >= 0)).sum()}/-{(s[k + '_hi'] < 0).sum()} mean {s[k].mean():+.2f}")
        print(f"{k:32s}", " | ".join(line))
