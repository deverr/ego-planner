"""Online arbiter + M-aware second vertical correction (3-D), exact closed loop.

Runs config v2m (the frozen v2 arbiter, plus SIM3D_MAWARE with the online deadband) on the same test
sequences as arb3d_exact.py (data/arb/test/*.seq, made there), and compares per sequence, on the same flights:
  v2m vs v2 (arbiter alone), vs the M-aware single-forecast rules (hybrid_m at tau 3 and 9.45, modelf_twice_m
  at tau 20, each flown on the same seed/event in data/mz_*, data/mzt_*, data/mzp_*), and vs the better of them.
Usage (from experiments/gate3d, after arb3d_exact.py test):  python3 arb3d_maware.py
Writes data/arb/maware_runs.csv and data/arb/maware_summary.csv.
"""
import os, glob, json, subprocess
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import numpy as np, pandas as pd

ROOT = Path("data/arb"); D = ROOT / "test"; OUT = ROOT / "test_m"; OUT.mkdir(exist_ok=True)
R = int(os.getenv("ARB_R", "30"))
sel = json.load(open(ROOT / "selected.json"))
ENV = {"SIM3D_ARB_LAM": str(sel["lam"]), "SIM3D_ARB_N0": str(sel["n0"]), "SIM3D_MAWARE": "0.34,0.88", "SIM3D_K": "3"}

conds = ["none", "early", "late", "strong", "weak", "ramp", "gust", "soft",
         "perc5", "perc10", "perc20", "shrink", "shrink10", "jitter10"]
worlds = {}
for c in conds:
    for q in (0, 1 / 3, 2 / 3, 1):
        worlds[f"{c} q={q:.2f}"] = None
worlds["none q 1->0"] = 360; worlds["none q 0->1"] = 360
for fam in ("strong", "early", "late"):
    worlds[f"none->{fam}"] = 360; worlds[f"none->{fam} q=0"] = 360

jobs, meta = [], []
for wn, cut in worlds.items():
    tag = wn.replace(" ", "_").replace(">", "").replace("=", "")
    for r in range(R):
        f = D / f"{tag}_{r}.seq"; assert f.exists(), f
        jobs.append((f, OUT / f"{tag}_{r}_v2m.csv")); meta.append((wn, r, cut, f, OUT / f"{tag}_{r}_v2m.csv", D / f"{tag}_{r}_v2.csv"))


def one(j):
    seq, out = j
    if out.exists() and out.stat().st_size > 0: return 0
    e = dict(os.environ, **ENV); e.pop("SIM3D_OOD", None)
    with open(str(out) + ".log", "w") as log:
        r = subprocess.run(["./build/sim3d", "arb", str(seq), str(out) + ".tmp"], env=e, stderr=log)
    if r.returncode == 0: os.replace(str(out) + ".tmp", out)
    return r.returncode


with ThreadPoolExecutor(10) as ex:
    codes = list(ex.map(one, jobs))
assert not any(codes), sum(map(bool, codes))

# single-forecast M-aware references, keyed by (family, seed, event)
def ref(prefix):
    rows = []
    for c in conds:
        d = pd.concat(pd.read_csv(p, usecols=["seed", "event", "d0", "d1", "dbot", "dtop", "crosses", "inside", "zmin"])
                      for p in sorted(glob.glob(f"{prefix}{c}/part*.csv")))
        d["family"] = c
        d["gap"] = 1000 * d[["d0", "d1", "dbot", "dtop"]].min(1)
        d["safe"] = 100. * ((d.crosses == 1) & (d.inside == 1) & (d.zmin > 0) & (d.gap > 0))
        rows.append(d[["family", "seed", "event", "gap", "safe"]])
    return pd.concat(rows).set_index(["family", "seed", "event"])
REF = {"hybrid_m3": ref("data/mz_"), "hybrid_m9": ref("data/mzt_"), "physics_m20": ref("data/mzp_")}


def score(seqf, outf, seg):
    s = pd.read_csv(seqf, header=None, names=["family", "seed", "event", "set"])
    o = pd.read_csv(outf); assert len(o) == len(s) and (o.seed.values == s.seed.values).all()
    a, b = (0, len(s)) if seg is None else seg
    s, o = s.iloc[a:b], o.iloc[a:b]
    gap = 1000 * o[["d0", "d1", "dbot", "dtop"]].min(1).values
    safe = 100. * ((o.crosses == 1) & (o.inside == 1) & (o.zmin > 0) & (gap > 0)).values
    rec = dict(gap=gap.mean(), safe=safe.mean(), w1=o.wa1.mean(), w2=o.wa2.mean(), bz=o.bz.abs().mean())
    k = pd.MultiIndex.from_arrays([s.family.values, s.seed.values, s.event.values])
    for n, t in REF.items():
        v = t.loc[k]; rec[f"gap_{n}"] = v.gap.mean(); rec[f"safe_{n}"] = v.safe.mean()
    return rec


rows = []
for wn, r, cut, f, om, o2 in meta:
    for part, seg in (("all", None),) + ((("after switch", (cut, 720)),) if cut else ()):
        m = score(f, om, seg); v = score(f, o2, seg)
        rec = dict(world=wn, rep=r, part=part, gap_v2m=m["gap"], safe_v2m=m["safe"], gap_v2=v["gap"], safe_v2=v["safe"],
                   w1_v2m=m["w1"], w2_v2m=m["w2"], bz_v2m=m["bz"], bz_v2=v["bz"])
        for n in REF: rec[f"gap_{n}"] = m[f"gap_{n}"]; rec[f"safe_{n}"] = m[f"safe_{n}"]
        rows.append(rec)
t = pd.DataFrame(rows); t.to_csv(ROOT / "maware_runs.csv", index=False)


def ci(x):
    x = np.asarray(x); b = np.random.default_rng(7).choice(x, (10000, len(x))).mean(1)
    return x.mean(), np.percentile(b, 2.5), np.percentile(b, 97.5)


out = []
for (wn, part), g in t.groupby(["world", "part"], sort=False):
    rec = dict(world=wn, part=part, n=len(g))
    for c in ("gap_v2m", "gap_v2", "gap_hybrid_m3", "gap_hybrid_m9", "gap_physics_m20", "safe_v2m", "safe_v2", "w1_v2m", "w2_v2m"):
        rec[c] = g[c].mean()
    best_single = np.maximum.reduce([g.gap_hybrid_m3.values, g.gap_hybrid_m9.values, g.gap_physics_m20.values])
    better_hp = np.maximum(g.gap_hybrid_m9.values, g.gap_physics_m20.values)
    for name, val in (("v2m-v2", g.gap_v2m.values - g.gap_v2.values),
                      ("v2m-hybrid_m9", g.gap_v2m.values - g.gap_hybrid_m9.values),
                      ("v2m-physics_m20", g.gap_v2m.values - g.gap_physics_m20.values),
                      ("v2m-better_m", g.gap_v2m.values - better_hp),
                      ("v2m-best_of_3", g.gap_v2m.values - best_single),
                      ("safe:v2m-v2", g.safe_v2m.values - g.safe_v2.values)):
        m, lo, hi = ci(val); rec[name], rec[name + "_lo"], rec[name + "_hi"] = m, lo, hi
    out.append(rec)
out = pd.DataFrame(out); out.to_csv(ROOT / "maware_summary.csv", index=False)
pd.set_option("display.width", 250); pd.set_option("display.max_rows", 200)
show = out[["world", "part", "gap_v2", "gap_v2m", "gap_hybrid_m9", "gap_physics_m20"]].copy()
for k in ("v2m-v2", "v2m-better_m", "v2m-best_of_3"):
    show[k] = out.apply(lambda r, k=k: f"{r[k]:+.2f} [{r[k + '_lo']:+.2f},{r[k + '_hi']:+.2f}]", axis=1)
print(show.round(2).to_string(index=False))
st = out[(out.part == "all") & out.world.str.contains(r"q=\d")  & ~out.world.str.contains("->")]
for k in ("v2m-v2", "v2m-hybrid_m9", "v2m-physics_m20", "v2m-better_m", "v2m-best_of_3", "safe:v2m-v2"):
    print(f"{k:18s} stationary {len(st)}: +{(st[k + '_lo'] > 0).sum()} / {((st[k + '_lo'] <= 0) & (st[k + '_hi'] >= 0)).sum()} / -{(st[k + '_hi'] < 0).sum()}  mean {st[k].mean():+.2f}  min {st[k].min():+.2f}")
