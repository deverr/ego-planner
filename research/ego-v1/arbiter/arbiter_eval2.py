"""Online arbitration, version 2: one weight per decision stage.

Usage:  python3 arbiter_eval2.py 2d data/blend2d.csv.gz out2d_v2
        python3 arbiter_eval2.py 3d data/blend3d.csv.gz out3d_v2

Why a second version. Version 1 (arbiter_eval.py) used one weight for both stages. In
2-D the physics forecast is the better one at the first decision (1.45 s) in several
worlds, while the learned forecast is better at the second (1.70 s) in all of them, so
a shared weight cannot follow both. Version 2 keeps the same estimator but runs it
separately per stage: w1 from the stage-1 hindsight errors, w2 from the stage-2 ones.

Outcomes for (w1, w2). The state at 1.70 s depends on w1 only, so every grid run with
w1 = w2 = w (w = 0, 0.1, ..., 1) already contains the stage-2 forecasts L2, P2 and the
target y2 for that w1. The outcome under another w2 follows from the stage-2 correction
alone: b' = clip(-(w2 L2 + (1 - w2) P2) / gain2, +-100 mm), B' = y2 + gain2 b', and the
clearance min over sides = M - |B'| (per axis in 3-D, minimum of the two axes), with the
passage flags of the run. On the diagonal (w2 = w1) the exact run is used. The
off-diagonal approximation is checked against exact runs (bl2_*: w1 != w2) below.
"""
import sys
from pathlib import Path
import numpy as np, pandas as pd

dim, src, outdir = sys.argv[1], sys.argv[2], Path(sys.argv[3])
outdir.mkdir(parents=True, exist_ok=True)
if dim == "2d":
    COMP, AX, GAIN2 = ["1", "2"], [""], {"": 0.089774455510751749}
else:
    COMP, AX = ["1y", "1z", "2y", "2z"], ["y", "z"]
    GAIN2 = {"y": 0.089163987066749995, "z": 0.30068617387993724}
STAGE = np.array([int(c[0]) for c in COMP])
WG = np.round(np.arange(11) / 10, 1)
CHANGE, STILL = ["flip", "onset", "stop", "other"], ["steady", "quiet"]
R = 300

raw = pd.read_csv(src)
raw["w1"] = raw.w1.round(2); raw["w2"] = raw.w2.round(2)
diag = raw[raw.w1 == raw.w2]
offd = raw[raw.w1 != raw.w2]


def load(set_, cond):
    d = diag[(diag.set == set_) & (diag.cond == cond)].dropna(subset=[f"{v}{c}" for v in "LPy" for c in COMP])
    assert sorted(d.w1.unique()) == list(WG), (set_, cond)
    keys = None
    for w, g in d.groupby("w1"):
        k = set(zip(g.seed, g.event)); keys = k if keys is None else keys & k
    idx = pd.MultiIndex.from_tuples(sorted(keys), names=["seed", "event"])
    T = {w: g.set_index(["seed", "event"]).loc[idx] for w, g in d.groupby("w1")}
    st = lambda col: np.stack([T[w][col].values for w in WG])
    A = {"keys": idx, "seed": idx.get_level_values(0).values, "event": idx.get_level_values(1).values}
    for v in "LPy":
        A[v] = np.stack([np.stack([T[w][v + c].values for c in COMP], 1) for w in WG])   # (11, F, K)
    gap, ok = st("gap"), st("ok").astype(bool)
    M = {a: st("M" + a) for a in AX}
    F = len(idx)
    # Outcome table for every (w1, w2) pair on the grid: OUT[i1, j2, f].
    OUT = np.empty((11, 11, F)); SAFE = np.empty((11, 11, F))
    for i in range(11):
        for j in range(11):
            if i == j:
                g = gap[i]
            else:
                parts = []
                for a in AX:
                    k = COMP.index("2" + a)
                    L2, P2, y2 = A["L"][i, :, k], A["P"][i, :, k], A["y"][i, :, k]
                    b = np.clip(-(WG[j] * L2 + (1 - WG[j]) * P2) / GAIN2[a], -100, 100)
                    parts.append(M[a][i] - np.abs(y2 + GAIN2[a] * b))
                g = np.min(parts, 0)
            OUT[i, j] = g; SAFE[i, j] = 100. * (ok[i] & (g > 0))
    A["OUT"], A["SAFE"] = OUT, SAFE
    return A


def validate(set_, cond, A):
    """Counterfactual vs exact off-diagonal runs, per flight."""
    rows = []
    o = offd[(offd.set == set_) & (offd.cond == cond)]
    pos = {k: n for n, k in enumerate(A["keys"])}
    for (w1, w2), g in o.groupby(["w1", "w2"]):
        i, j = int(round(w1 * 10)), int(round(w2 * 10))
        g = g[[k in pos for k in zip(g.seed, g.event)]]
        f = np.array([pos[k] for k in zip(g.seed, g.event)])
        pred, exact = A["OUT"][i, j, f], g.gap.values
        e = pred - exact
        rows.append(dict(set=set_, cond=cond, w1=w1, w2=w2, flights=len(f), exact_gap=exact.mean(), cf_gap=pred.mean(),
                         mean_err=e.mean(), mae=np.abs(e).mean(), p99_abs=np.percentile(np.abs(e), 99),
                         exact_safe=g.safe.mean(), cf_safe=A["SAFE"][i, j, f].mean()))
    return rows


def concat(A, B):
    C = {}
    for k in ("L", "P", "y"): C[k] = np.concatenate([A[k], B[k]], 1)
    for k in ("OUT", "SAFE"): C[k] = np.concatenate([A[k], B[k]], 2)
    for k in ("seed", "event"): C[k] = np.concatenate([A[k], B[k]])
    C["part"] = np.r_[np.zeros(len(A["seed"]), int), np.ones(len(B["seed"]), int)]
    return C


def sample(A, segments, rng):
    out = []
    for T, q, p in segments:
        mask = np.ones(len(A["seed"]), bool) if "part" not in A else A["part"] == p
        seeds = np.unique(A["seed"][mask])
        lut = {(s, e): i for i, (s, e) in enumerate(zip(A["seed"], A["event"])) if mask[i]}
        S = rng.choice(seeds, (R, T))
        E = np.where(rng.random((R, T)) < q, rng.choice(CHANGE, (R, T)), rng.choice(STILL, (R, T)))
        idx = np.empty((R, T), int)
        for r in range(R):
            for t in range(T):
                i = lut.get((S[r, t], E[r, t]))
                while i is None:
                    i = lut.get((rng.choice(seeds), E[r, t]))
                idx[r, t] = i
        out.append(idx)
    return np.concatenate(out, 1)


def arbiter(A, seq, per_stage=True, lam=1., n0=2., w0=.5, noise=0., rng=None):
    """per_stage=False is version 1 (one weight, both stages, all components)."""
    Rn, T = seq.shape
    groups = [STAGE == 1, STAGE == 2] if per_stage else [np.ones(len(COMP), bool)] * 2
    Sdd = np.zeros((2, Rn)); Sdr = np.zeros((2, Rn)); N = np.zeros(Rn)
    G = np.empty((Rn, T)); Sf = np.empty((Rn, T)); W = np.empty((2, Rn, T))
    for t in range(T):
        f = seq[:, t]
        w = np.empty((2, Rn))
        for s in range(2):
            m = Sdd[s] / np.maximum(N, 1e-12)
            w[s] = np.where(N > 0, (Sdr[s] + n0 * m * w0) / np.maximum(Sdd[s] + n0 * m, 1e-12), w0)
        ij = np.rint(np.clip(w, 0, 1) * 10).astype(int)
        W[:, :, t] = ij / 10
        G[:, t] = A["OUT"][ij[0], ij[1], f]; Sf[:, t] = A["SAFE"][ij[0], ij[1], f]
        L, P, y = A["L"][ij[0], f], A["P"][ij[0], f], A["y"][ij[0], f]   # stage-2 forecasts depend on w1 only
        if noise > 0: y = y + rng.normal(0, noise, y.shape)
        d, r = L - P, y - P
        for s, gmask in enumerate(groups):
            Sdd[s] = lam * Sdd[s] + (d[:, gmask] ** 2).sum(1)
            Sdr[s] = lam * Sdr[s] + (d[:, gmask] * r[:, gmask]).sum(1)
        N = lam * N + 1
    return G, Sf, W


def ci(x):
    return float(np.mean(x)), float(np.percentile(x, 2.5)), float(np.percentile(x, 97.5))


rng = np.random.default_rng(2028)
# ------------------------------------------------------------------ counterfactual check
conds = ["none", "early", "late", "strong", "weak", "ramp", "gust", "soft",
         "perc5", "perc10", "perc20", "shrink", "shrink10", "jitter10"]
TR = load("train", "none")
TE = {c: load("test", c) for c in conds}
val = validate("train", "none", TR)
for c in conds: val += validate("test", c, TE[c])
val = pd.DataFrame(val); val.to_csv(outdir / "counterfactual_check.csv", index=False)
pd.set_option("display.width", 260); pd.set_option("display.max_rows", 500)
if len(val):
    print("counterfactual vs exact off-diagonal runs (gap, mm):")
    print(val.groupby(["w1", "w2"])[["flights", "exact_gap", "cf_gap", "mean_err", "mae", "p99_abs"]]
          .agg({"flights": "sum", "exact_gap": "mean", "cf_gap": "mean", "mean_err": "mean", "mae": "mean", "p99_abs": "max"}).round(3))
    print("worst condition-level mean error: %.3f mm" % val.mean_err.abs().max())

# ------------------------------------------------------------------ selection (training maps)
sel_worlds = {f"q={q:.2f}": [(720, q, 0)] for q in (0, 1 / 3, 2 / 3, 1)}
sel_worlds["q 1->0"] = [(360, 1., 0), (360, 0., 0)]
sel_worlds["q 0->1"] = [(360, 0., 0), (360, 1., 0)]
sel_seqs = {k: sample(TR, v, rng) for k, v in sel_worlds.items()}
sel = []
for per in (True, False):
    for lam in (1., .995, .98, .95, .9):
        for n0 in (2., 10., 30.):
            rec = dict(version="v2 per-stage" if per else "v1 shared", lam=lam, n0=n0)
            for k, s in sel_seqs.items(): rec[k] = arbiter(TR, s, per, lam, n0)[0].mean()
            rec["mean"] = np.mean([rec[k] for k in sel_seqs]); sel.append(rec)
sel = pd.DataFrame(sel); sel.to_csv(outdir / "selection.csv", index=False)
b2 = sel[sel.version == "v2 per-stage"].sort_values("mean").iloc[-1]
b1 = sel[sel.version == "v1 shared"].sort_values("mean").iloc[-1]
P2 = dict(per_stage=True, lam=b2.lam, n0=b2.n0)
P1 = dict(per_stage=False, lam=b1.lam, n0=b1.n0)
print(f"selected on training maps: v2 lam={b2.lam} n0={b2.n0} (mean {b2['mean']:.2f}); "
      f"v1 lam={b1.lam} n0={b1.n0} (mean {b1['mean']:.2f})")

# ------------------------------------------------------------------ test worlds
rows, traj = [], []


def evaluate(world, A, seq, cond, seg=None):
    a, b = (0, seq.shape[1]) if seg is None else seg
    out = {}
    for name, p in (("v2", P2), ("v1", P1)):
        G, S, W = arbiter(A, seq, **p)
        out[name] = (G[:, a:b].mean(1), S[:, a:b].mean(1), W[0][:, a:b].mean(1), W[1][:, a:b].mean(1))
    FG = A["OUT"][:, :, seq][..., a:b].mean(-1)          # (11, 11, R)
    FS = A["SAFE"][:, :, seq][..., a:b].mean(-1)
    flat = FG.reshape(121, -1); k = flat.argmax(0)
    out["hybrid"] = (FG[10, 10], FS[10, 10], 1., 1.)
    out["physics"] = (FG[0, 0], FS[0, 0], 0., 0.)
    out["phys1_learn2"] = (FG[0, 10], FS[0, 10], 0., 1.)
    out["best_pair"] = (flat.max(0), FS.reshape(121, -1)[k, np.arange(R)], WG[k // 11], WG[k % 11])
    better = np.maximum(FG[10, 10], FG[0, 0])
    rec = dict(world=world, condition=cond)
    for n, (g, s, w1, w2) in out.items():
        rec[f"gap_{n}"] = np.mean(g); rec[f"safe_{n}"] = np.mean(s); rec[f"w1_{n}"] = np.mean(w1); rec[f"w2_{n}"] = np.mean(w2)
    for n in ("v2", "v1"):
        for ref, val_ in (("hybrid", FG[10, 10]), ("physics", FG[0, 0]), ("better", better),
                          ("phys1_learn2", FG[0, 10]), ("best_pair", flat.max(0))):
            m, lo, hi = ci(out[n][0] - val_)
            rec[f"{n}-{ref}"], rec[f"{n}-{ref}_lo"], rec[f"{n}-{ref}_hi"] = m, lo, hi
        for ref, val_ in (("hybrid", FS[10, 10]), ("physics", FS[0, 0])):
            m, lo, hi = ci(out[n][1] - val_)
            rec[f"safe:{n}-{ref}"], rec[f"safe:{n}-{ref}_lo"], rec[f"safe:{n}-{ref}_hi"] = m, lo, hi
    m, lo, hi = ci(out["v2"][0] - out["v1"][0]); rec["v2-v1"], rec["v2-v1_lo"], rec["v2-v1_hi"] = m, lo, hi
    rows.append(rec)


for c in conds:
    A = TE[c]
    for q in (0, 1 / 3, 2 / 3, 1):
        seq = sample(A, [(720, q, 0)], rng)
        evaluate(f"q={q:.2f}", A, seq, c)
        if c == "none": evaluate(f"q={q:.2f}, first 100", A, seq, c, (0, 100))
    print("done", c, flush=True)

A = TE["none"]
for name, segs in (("q 1->0", [(360, 1., 0), (360, 0., 0)]), ("q 0->1", [(360, 0., 0), (360, 1., 0)])):
    seq = sample(A, segs, rng)
    evaluate(name, A, seq, "none"); evaluate(name + ", after switch", A, seq, "none", (360, 720))
    G, S, W = arbiter(A, seq, **P2)
    traj.append(pd.DataFrame({"world": name, "t": np.arange(720), "w1": W[0].mean(0), "w2": W[1].mean(0)}))
for fam in ("strong", "early", "late"):
    C = concat(TE["none"], TE[fam])
    for q, tag in ((2 / 3, ""), (0., " q=0")):
        seq = sample(C, [(360, 2 / 3, 0), (360, q, 1)], rng)
        evaluate(f"none->{fam}{tag}", C, seq, f"none->{fam}")
        evaluate(f"none->{fam}{tag}, after switch", C, seq, f"none->{fam}", (360, 720))
        if tag:
            G, S, W = arbiter(C, seq, **P2)
            traj.append(pd.DataFrame({"world": f"none->{fam}{tag}", "t": np.arange(720), "w1": W[0].mean(0), "w2": W[1].mean(0)}))
for sd in (3., 6.):
    for q in (0, 2 / 3, 1):
        seq = sample(A, [(720, q, 0)], rng)
        G, S, W = arbiter(A, seq, **P2, noise=sd, rng=rng)
        FG = A["OUT"][:, :, seq].mean(-1)
        m, lo, hi = ci(G.mean(1) - np.maximum(FG[10, 10], FG[0, 0]))
        rows.append({"world": f"q={q:.2f}, target noise {sd:g} mm", "condition": "none", "gap_v2": G.mean(),
                     "gap_hybrid": FG[10, 10].mean(), "gap_physics": FG[0, 0].mean(),
                     "v2-better": m, "v2-better_lo": lo, "v2-better_hi": hi, "w1_v2": W[0].mean(), "w2_v2": W[1].mean()})

res = pd.DataFrame(rows); res.to_csv(outdir / "worlds.csv", index=False)
pd.concat(traj).to_csv(outdir / "trajectory.csv", index=False)
fmt = lambda r, k: f"{r[k]:+.2f} [{r[k + '_lo']:+.2f},{r[k + '_hi']:+.2f}]" if pd.notna(r.get(k)) else ""
show = res.copy()
for k in ("v2-hybrid", "v2-physics", "v2-better", "v2-best_pair", "v2-v1"):
    show[k] = res.apply(lambda r, k=k: fmt(r, k), axis=1)
cols = ["world", "condition", "gap_hybrid", "gap_physics", "gap_phys1_learn2", "gap_v1", "gap_v2", "gap_best_pair",
        "w1_v2", "w2_v2", "v2-hybrid", "v2-physics", "v2-better", "v2-best_pair", "v2-v1"]
print(show[cols].round(2).to_string(index=False))
