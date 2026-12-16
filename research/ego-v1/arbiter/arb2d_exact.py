"""Exact closed-loop evaluation of the online arbiter in the 2-D (EGO) simulator.

The arbiter runs inside the blend binary (env ARB_SEQ): every flight of a sequence is flown with the
weights the arbiter holds at that moment, and the arbiter is updated from that flight's
hindsight errors before the next one. Nothing is approximated or rounded.

Usage (from experiments/recenter in the VM, after `source ../navigation/build/setup`):
    python3 arb2d_exact.py select     # hyperparameters on training maps (exact)
    python3 arb2d_exact.py test       # frozen hyperparameters, test worlds
Reads build/blend2d.csv.gz (weight grid: map keys and paired fixed-weight outcomes).
Writes build/arb/<phase>/... and build/arb/<phase>_summary.csv.
"""
import sys, os, json, subprocess
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import numpy as np, pandas as pd

phase = sys.argv[1]
ROOT = Path("build/arb"); ROOT.mkdir(parents=True, exist_ok=True)
CHANGE, STILL = ["flip", "onset", "stop", "other"], ["steady", "quiet"]
WG = np.round(np.arange(11) / 10, 1)
grid = pd.read_csv("build/blend2d.csv.gz", usecols=["set", "cond", "w1", "w2", "seed", "event", "gap", "safe"])
grid = grid[grid.w1.round(2) == grid.w2.round(2)].assign(w=lambda d: d.w1.round(1))
fixed = {k: g.pivot_table(index=["seed", "event"], columns="w", values=["gap", "safe"]) for k, g in grid.groupby(["set", "cond"])}
FX = grid.pivot_table(index=["set", "cond", "seed", "event"], columns="w", values=["gap", "safe"])
FX.columns = [f"{v}_w{w}" for v, w in FX.columns]


def keys(set_, cond):
    return fixed[(set_, cond)].index


def make_seq(rng, segments, T_total):
    """segments: list of (length, q, set, cond). Returns DataFrame family,seed,event,set."""
    rows = []
    for T, q, set_, cond in segments:
        k = keys(set_, cond)
        seeds = np.unique(k.get_level_values(0))
        have = set(k)
        for _ in range(T):
            ev = rng.choice(CHANGE) if rng.random() < q else rng.choice(STILL)
            s = rng.choice(seeds)
            while (s, ev) not in have: s = rng.choice(seeds)
            rows.append((cond, s, ev, set_))
    return pd.DataFrame(rows, columns=["family", "seed", "event", "set"])


def run_all(jobs):
    """jobs: list of (seqfile, outfile, env dict)."""
    def one(j):
        seq, out, env = j
        if Path(out).exists() and Path(out).stat().st_size > 0: return 0
        tmp = Path(str(out) + ".run")
        if tmp.exists(): subprocess.run(["rm", "-r", str(tmp)])
        e = dict(os.environ, MODEL_K="6", LIVE="blend", ARB_SEQ=str(seq), **env); e.pop("OOD", None)
        with open(str(out) + ".log", "w") as log:
            r = subprocess.run(["python3", "run.py", "0", "0", str(tmp), "results/delays.csv"], env=e, stderr=log, stdout=log)
        if r.returncode == 0:
            os.replace(tmp / "arbiter.csv", out); subprocess.run(["rm", "-r", str(tmp)])
        return r.returncode
    with ThreadPoolExecutor(10) as ex:
        codes = list(ex.map(one, jobs))
    bad = [j for j, c in zip(jobs, codes) if c]
    if bad: raise RuntimeError(f"{len(bad)} runs failed, e.g. {bad[0]}")


def score(world, seqfile, outfile, seg=None):
    """Per-sequence means: arbiter, fixed weights (paired: same flights), weights used."""
    s = pd.read_csv(seqfile, header=None, names=["family", "seed", "event", "set"])
    o = pd.read_csv(outfile)
    assert len(o) == len(s) and (o.seed.values == s.seed.values).all() and (o.event.values == s.event.values).all()
    a, b = (0, len(s)) if seg is None else seg
    s, o = s.iloc[a:b], o.iloc[a:b]
    gap = 1000 * o[["g0", "g1"]].min(1).values
    safe = 100. * ((o.crosses == 1) & (o.inside == 1) & (o.cross_ms > 0) & (o.zmin > 0) & (gap > 0)).values
    m = s.merge(FX, left_on=["set", "family", "seed", "event"], right_index=True, how="left")
    assert not m[[f"gap_w{w}" for w in WG]].isna().any().any()
    rec = dict(world=world, gap_arb=gap.mean(), safe_arb=safe.mean(), w1=o.w1.mean(), w2=o.w2.mean())
    for i, w in enumerate(WG):
        rec[f"gap_w{w}"] = m[f"gap_w{w}"].mean(); rec[f"safe_w{w}"] = m[f"safe_w{w}"].mean()
    return rec


def ci(x):
    """Mean and 95% bootstrap interval of the mean over sequences."""
    x = np.asarray(x)
    b = np.random.default_rng(7).choice(x, (10000, len(x))).mean(1)
    return x.mean(), np.percentile(b, 2.5), np.percentile(b, 97.5)


def spread(x):
    """2.5-97.5% quantiles of the per-sequence values (the interval used for R = 10)."""
    x = np.asarray(x); return np.percentile(x, 2.5), np.percentile(x, 97.5)


if phase == "select":
    rng = np.random.default_rng(31)
    worlds = {f"q={q:.2f}": [(720, q, "train", "none")] for q in (0, 1 / 3, 2 / 3, 1)}
    worlds["q 1->0"] = [(360, 1., "train", "none"), (360, 0., "train", "none")]
    worlds["q 0->1"] = [(360, 0., "train", "none"), (360, 1., "train", "none")]
    R = 5
    cands = [(lam, n0) for lam in (1., .98, .95, .9) for n0 in (2., 10.)]
    d = ROOT / "select"; d.mkdir(exist_ok=True)
    jobs, meta = [], []
    for wn, segs in worlds.items():
        for r in range(R):
            f = d / f"{wn.replace(' ', '').replace('>', '')}_{r}.seq"
            if not f.exists(): make_seq(rng, segs, 720).to_csv(f, index=False, header=False)
            for lam, n0 in cands:
                out = d / f"{f.stem}_lam{lam}_n{n0}.csv"
                jobs.append((f, out, {"ARB_LAM": str(lam), "ARB_N0": str(n0)}))
                meta.append((wn, r, lam, n0, f, out))
    run_all(jobs)
    rows = []
    for wn, r, lam, n0, f, out in meta:
        rec = score(wn, f, out); rec.update(rep=r, lam=lam, n0=n0); rows.append(rec)
    t = pd.DataFrame(rows); t.to_csv(ROOT / "select_runs.csv", index=False)
    s = t.groupby(["lam", "n0", "world"]).gap_arb.mean().unstack()
    s["mean"] = s.mean(1)
    print(s.round(2).sort_values("mean", ascending=False).to_string())
    best = s["mean"].idxmax()
    json.dump({"lam": best[0], "n0": best[1]}, open(ROOT / "selected.json", "w"))
    print("selected", best)

if phase in ("test", "noise"):
    sel = json.load(open(ROOT / "selected.json"))
    configs = {"v2": {"ARB_LAM": str(sel["lam"]), "ARB_N0": str(sel["n0"])},
               "v1": {"ARB_LAM": "0.995", "ARB_N0": "2", "ARB_SHARED": "1"}}   # v1 (shared, both stages) as selected on the grid
    # phase noise: v2 with an error on the hindsight target (post-pass gate measurement), same sequences
    NOISE = {f"n{v}": {"ARB_YNOISE": str(v)} for v in (3, 6, 10)}
    NOISE.update({f"b{v}": {"ARB_YBIAS": str(v)} for v in (5,)})
    if os.getenv("ARB_NOISE"):   # e.g. ARB_NOISE=n10,b5 runs only these
        NOISE = {k: v for k, v in NOISE.items() if k in os.getenv("ARB_NOISE").split(",")}
    for k in NOISE: NOISE[k] = dict(configs["v2"], **NOISE[k])
    if phase == "noise": configs.update(NOISE)
    rng = np.random.default_rng(32)
    conds = ["none", "early", "late", "strong", "weak", "ramp", "gust", "soft",
             "perc5", "perc10", "perc20", "shrink", "shrink10", "jitter10"]
    worlds = {}
    for c in conds:
        for q in (0, 1 / 3, 2 / 3, 1):
            worlds[f"{c} q={q:.2f}"] = ([(720, q, "test", c)], None)
    worlds["none q 1->0"] = ([(360, 1., "test", "none"), (360, 0., "test", "none")], 360)
    worlds["none q 0->1"] = ([(360, 0., "test", "none"), (360, 1., "test", "none")], 360)
    for fam in ("strong", "early", "late"):
        worlds[f"none->{fam}"] = ([(360, 2 / 3, "test", "none"), (360, 2 / 3, "test", fam)], 360)
        worlds[f"none->{fam} q=0"] = ([(360, 2 / 3, "test", "none"), (360, 0., "test", fam)], 360)
    R = int(os.getenv("ARB_R", "10"))
    d = ROOT / "test"; d.mkdir(exist_ok=True)
    if phase == "noise": NOISE["v2"] = configs["v2"]   # paired noise-free runs (already done in test)
    jobs, meta = [], []
    for wi, (wn, (segs, cut)) in enumerate(worlds.items()):
        for r in range(R):
            tag = wn.replace(" ", "_").replace(">", "").replace("=", "")
            f = d / f"{tag}_{r}.seq"
            # reps 0-9 exist from the first run (one shared stream); later reps get their own stream
            if not f.exists(): make_seq(np.random.default_rng([32, wi, r]), segs, 720).to_csv(f, index=False, header=False)
            for cn, env in configs.items():
                if phase == "noise" and cn not in NOISE: continue
                out = d / f"{tag}_{r}_{cn}.csv"
                jobs.append((f, out, env)); meta.append((wn, r, cn, f, out, cut))
    run_all(jobs)
    rows = []
    for wn, r, cn, f, out, cut in meta:
        rec = score(wn, f, out); rec.update(rep=r, config=cn, part="all"); rows.append(rec)
        if cut:
            rec = score(wn, f, out, (cut, 720)); rec.update(rep=r, config=cn, part="after switch"); rows.append(rec)
        if wn.startswith("none q=") and r < R:
            rec = score(wn, f, out, (0, 100)); rec.update(rep=r, config=cn, part="first 100"); rows.append(rec)
    t = pd.DataFrame(rows)
    if phase == "noise":
        t.to_csv(ROOT / "noise_runs.csv", index=False)
        base = t[t.config == "v2"].set_index(["world", "part", "rep"])
        out = []
        for (wn, part, cn), g in t[t.config != "v2"].groupby(["world", "part", "config"], sort=False):
            g = g.set_index(["world", "part", "rep"]); b = base.loc[g.index]
            better = np.maximum(b["gap_w1.0"].values, b["gap_w0.0"].values)
            rec = dict(world=wn, part=part, config=cn, n=len(g), gap_v2=b.gap_arb.mean(), gap_noisy=g.gap_arb.mean(),
                       w1_v2=b.w1.mean(), w2_v2=b.w2.mean(), w1_noisy=g.w1.mean(), w2_noisy=g.w2.mean())
            for name, val in (("noisy-v2", g.gap_arb.values - b.gap_arb.values),
                              ("noisy-better", g.gap_arb.values - better),
                              ("noisy-physics", g.gap_arb.values - b["gap_w0.0"].values)):
                m, lo, hi = ci(val); rec[name], rec[name + "_lo"], rec[name + "_hi"] = m, lo, hi
            out.append(rec)
        out = pd.DataFrame(out); out.to_csv(ROOT / "noise_summary.csv", index=False)
        print(out.groupby("config")[["noisy-v2", "noisy-better", "noisy-physics"]].describe().round(2).T.to_string())
        sys.exit(0)
    t.to_csv(ROOT / "test_runs.csv", index=False)
    out = []
    for (wn, part), g in t.groupby(["world", "part"], sort=False):
        v2 = g[g.config == "v2"].sort_values("rep"); v1 = g[g.config == "v1"].sort_values("rep")
        fg = v2[[f"gap_w{w}" for w in WG]].values
        rec = dict(world=wn, part=part, n=len(v2), gap_hybrid=v2["gap_w1.0"].mean(), gap_physics=v2["gap_w0.0"].mean(),
                   gap_v1=v1.gap_arb.mean(), gap_v2=v2.gap_arb.mean(), gap_best_fixed=fg.max(1).mean(),
                   safe_hybrid=v2["safe_w1.0"].mean(), safe_physics=v2["safe_w0.0"].mean(), safe_v2=v2.safe_arb.mean(),
                   w1_v2=v2.w1.mean(), w2_v2=v2.w2.mean(), w_v1=v1.w1.mean())
        for name, val in (("v2-hybrid", v2.gap_arb.values - v2["gap_w1.0"].values),
                          ("v2-physics", v2.gap_arb.values - v2["gap_w0.0"].values),
                          ("v2-better", v2.gap_arb.values - np.maximum(v2["gap_w1.0"].values, v2["gap_w0.0"].values)),
                          ("v2-best_fixed", v2.gap_arb.values - fg.max(1)),
                          ("v1-better", v1.gap_arb.values - np.maximum(v1["gap_w1.0"].values, v1["gap_w0.0"].values)),
                          ("v2-v1", v2.gap_arb.values - v1.gap_arb.values),
                          ("safe:v2-better", v2.safe_arb.values - np.maximum(v2["safe_w1.0"].values, v2["safe_w0.0"].values))):
            m, lo, hi = ci(val); rec[name], rec[name + "_lo"], rec[name + "_hi"] = m, lo, hi
            rec[name + "_slo"], rec[name + "_shi"] = spread(val)
        out.append(rec)
    out = pd.DataFrame(out); out.to_csv(ROOT / "test_summary.csv", index=False)
    pd.set_option("display.width", 260); pd.set_option("display.max_rows", 300)
    show = out.copy()
    for k in ("v2-hybrid", "v2-physics", "v2-better", "v2-best_fixed", "v1-better", "v2-v1"):
        show[k] = out.apply(lambda r, k=k: f"{r[k]:+.2f} [{r[k + '_lo']:+.2f},{r[k + '_hi']:+.2f}]", axis=1)
    print(show[["world", "part", "gap_hybrid", "gap_physics", "gap_v1", "gap_v2", "gap_best_fixed", "w1_v2", "w2_v2",
                "v2-hybrid", "v2-physics", "v2-better", "v2-best_fixed", "v1-better", "v2-v1"]].round(2).to_string(index=False))
