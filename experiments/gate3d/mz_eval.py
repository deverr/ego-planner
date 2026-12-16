"""M-aware hybrid vs hybrid and modelf_twice on the 14 test conditions (paired, map bootstrap).
Usage: python3 mz_eval.py [prefix]   (default prefix data/mz_)"""
import sys, glob, numpy as np, pandas as pd
pre = sys.argv[1] if len(sys.argv) > 1 else "data/mz_"
fams = ["none", "early", "late", "strong", "weak", "ramp", "gust", "soft",
        "perc5", "perc10", "perc20", "shrink", "shrink10", "jitter10"]
key = ["seed", "event"]
def prep(d):
    d["gap"] = 1000 * d[["d0", "d1", "dbot", "dtop"]].min(1)
    d["bars"] = 1000 * d[["dbot", "dtop"]].min(1)
    d["safe"] = 100. * ((d.crosses == 1) & (d.inside == 1) & (d.zmin > 0) & (d.gap > 0))
    return d
rng = np.random.default_rng(5)
out = []
for f in fams:
    o = prep(pd.concat(pd.read_csv(p) for p in sorted(glob.glob(f"data/ood_{f}/part*.csv"))))
    m = prep(pd.concat(pd.read_csv(p) for p in sorted(glob.glob(f"{pre}{f}/part*.csv"))))
    W = {r: g.set_index(key) for r, g in o.groupby("rule")}
    M = m.set_index(key)
    idx = M.index.intersection(W["hybrid"].index)
    assert len(idx) == len(M) == len(W["hybrid"]), (f, len(idx), len(M), len(W["hybrid"]))
    ev = idx.get_level_values("event"); seeds = idx.get_level_values("seed").values
    u = np.unique(seeds); rows = {x: np.where(seeds == x)[0] for x in u}
    boots = [np.concatenate([rows[x] for x in rng.choice(u, len(u))]) for _ in range(2000)]
    for world, q in (("mix", None), ("q=0", 0.), ("q=1", 1.)):
        w = np.ones(len(ev)) if q is None else np.where(np.isin(ev, ["steady", "quiet"]), (1 - q) / 2, q / 4)
        rec = dict(family=f, world=world)
        for metric in ("gap", "bars", "safe"):
            a = M.loc[idx, metric].values
            for ref in ("hybrid", "modelf_twice", "center"):
                d = a - W[ref].loc[idx, metric].values
                est = np.average(d, weights=w)
                bs = [np.average(d[b], weights=w[b]) for b in boots[:1000 if metric != "gap" else 2000]]
                rec[f"{metric}:mz-{ref}"] = est
                rec[f"{metric}:mz-{ref}_lo"], rec[f"{metric}:mz-{ref}_hi"] = np.percentile(bs, [2.5, 97.5])
            rec[f"{metric}_mz"] = np.average(a, weights=w)
            rec[f"{metric}_hybrid"] = np.average(W["hybrid"].loc[idx, metric].values, weights=w)
        out.append(rec)
out = pd.DataFrame(out); out.to_csv(f"{pre}eval.csv", index=False)
show = out[["family", "world", "gap_mz", "gap_hybrid"]].copy()
for k in ("gap:mz-hybrid", "gap:mz-modelf_twice", "bars:mz-hybrid", "safe:mz-hybrid"):
    show[k] = out.apply(lambda r, k=k: f"{r[k]:+.2f} [{r[k + '_lo']:+.2f},{r[k + '_hi']:+.2f}]", axis=1)
pd.set_option("display.width", 250)
print(show.round(2).to_string(index=False))
for world in ("mix", "q=0", "q=1"):
    s = out[out.world == world]
    for k in ("gap:mz-hybrid", "gap:mz-modelf_twice"):
        print(world, k, "sig+ %d  ns %d  sig- %d  mean %+.2f" % ((s[k + "_lo"] > 0).sum(), ((s[k + "_lo"] <= 0) & (s[k + "_hi"] >= 0)).sum(), (s[k + "_hi"] < 0).sum(), s[k].mean()))
