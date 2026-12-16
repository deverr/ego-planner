"""Online arbitration between the learned (hybrid) forecast and the filtered physics forecast.

Usage:  python3 arbiter_eval.py 2d data/blend2d.csv.gz out2d
        python3 arbiter_eval.py 3d data/blend3d.csv.gz out3d

Input: the blend weight grid (w = 0, 0.1, ..., 1) for every condition, one row per
flight and weight: outcome (gap, safe) and, per forecast component k (stage x axis),
the learned forecast L, the physics forecast P and the hindsight target y.

Method (one rule, both dimensions). Before flight t the arbiter applies
    forecast = w_t * L + (1 - w_t) * P        at both decision stages,
with w_t rounded to the 0.1 grid so that every flight is an exact closed-loop flight
from the grid. After the flight it observes, for every component, the hindsight
target y (realised imbalance minus the known linear effect of the corrections applied
later). Both forecasts are scored against y, including the one that was not applied.
  blend : discounted least squares for w with a prior of n0 pseudo-flights at w0,
          w = (S_dr + n0 m w0) / (S_dd + n0 m),  d = L - P, r = y - P,
          S_dd = sum lam^age d^2, S_dr = sum lam^age d r, m = S_dd / N (mean d^2).
  switch: w = 1 if the discounted squared error of L is below that of P, else 0.
Hyperparameters are chosen on training maps only (in-distribution), then frozen.

Worlds. A world is a condition (in-distribution, an out-of-distribution family or a
perception family) and an event mix q (share of disturbance changes inside the blind
window; training mix q = 2/3). One sequence = T flights; maps are drawn with
replacement from the condition's maps and events from q, in random order. Each
reported number is the mean over R sequences and its 2.5-97.5 % range across them
(a map bootstrap, since every sequence redraws maps).
"""
import sys, itertools
from pathlib import Path
import numpy as np, pandas as pd

dim, src, outdir = sys.argv[1], sys.argv[2], Path(sys.argv[3])
outdir.mkdir(parents=True, exist_ok=True)
COMP = ["1", "2"] if dim == "2d" else ["1y", "1z", "2y", "2z"]
STAGE = np.array([int(c[0]) for c in COMP])
WGRID = np.round(np.arange(11) / 10, 1)
CHANGE, STILL = ["flip", "onset", "stop", "other"], ["steady", "quiet"]
R = 300

raw = pd.read_csv(src)
raw["w"] = raw.w.round(1)


def load(set_, cond):
    d = raw[(raw.set == set_) & (raw.cond == cond)]
    assert sorted(d.w.unique()) == list(WGRID), (set_, cond, sorted(d.w.unique()))
    d = d.dropna()
    keys = None
    for w, g in d.groupby("w"):
        k = set(zip(g.seed, g.event))
        keys = k if keys is None else keys & k
    keys = sorted(keys)
    idx = pd.MultiIndex.from_tuples(keys, names=["seed", "event"])
    A = {"keys": idx}
    tabs = {w: g.set_index(["seed", "event"]).loc[idx] for w, g in d.groupby("w")}
    for v in ("gap", "safe"):
        A[v] = np.stack([tabs[w][v].values for w in WGRID])
    for v in ("L", "P", "y"):
        A[v] = np.stack([np.stack([tabs[w][v + c].values for c in COMP], 1) for w in WGRID])
    A["seed"] = idx.get_level_values("seed").values
    A["event"] = idx.get_level_values("event").values
    return A


def concat(A, B):
    """Stack two conditions' flight sets (for a world that changes condition mid-sequence)."""
    C = {k: np.concatenate([A[k], B[k]], axis=1 if A[k].ndim > 1 and k not in ("seed", "event") else 0)
         for k in ("gap", "safe", "L", "P", "y")}
    C["seed"] = np.concatenate([A["seed"], B["seed"]]); C["event"] = np.concatenate([A["event"], B["event"]])
    C["part"] = np.r_[np.zeros(len(A["seed"]), int), np.ones(len(B["seed"]), int)]
    return C


def sample(A, segments, rng, part=None):
    """segments: list of (length, q, part). Returns an R x T array of flight indices."""
    out = []
    for T, q, p in segments:
        mask = np.ones(len(A["seed"]), bool) if part is None and "part" not in A else (A["part"] == p)
        seeds = np.unique(A["seed"][mask])
        lut = {(s, e): i for i, (s, e) in enumerate(zip(A["seed"], A["event"])) if mask[i]}
        S = rng.choice(seeds, (R, T))
        ch = rng.random((R, T)) < q
        E = np.where(ch, rng.choice(CHANGE, (R, T)), rng.choice(STILL, (R, T)))
        idx = np.empty((R, T), int)
        for r in range(R):
            for t in range(T):
                i = lut.get((S[r, t], E[r, t]))
                while i is None:            # a map without this event (never happens in practice)
                    i = lut.get((rng.choice(seeds), E[r, t]))
                idx[r, t] = i
        out.append(idx)
    return np.concatenate(out, 1)


def arbiter(A, seq, mode, lam=1., n0=10., w0=.5, omega="both", noise=0., rng=None):
    """Run the online arbiter on R sequences at once. Returns (gap, safe, w) arrays R x T."""
    Rn, T = seq.shape
    om = np.ones(len(COMP)) if omega == "both" else (STAGE == 2).astype(float)
    Sdd = np.zeros(Rn); Sdr = np.zeros(Rn); N = np.zeros(Rn); eL = np.zeros(Rn); eP = np.zeros(Rn)
    G = np.empty((Rn, T)); Sf = np.empty((Rn, T)); Wt = np.empty((Rn, T))
    rows = np.arange(Rn)
    for t in range(T):
        f = seq[:, t]
        if mode == "blend":
            m = Sdd / np.maximum(N, 1e-12)
            w = np.where(N > 0, (Sdr + n0 * m * w0) / np.maximum(Sdd + n0 * m, 1e-12), w0)
        elif mode == "switch":
            w = np.where(N > 0, (eL <= eP).astype(float), w0)
        elif mode == "fixed":
            w = np.full(Rn, w0)
        w = np.clip(w, 0, 1)
        i = np.rint(w * 10).astype(int)
        Wt[:, t] = i / 10
        G[:, t] = A["gap"][i, f]; Sf[:, t] = A["safe"][i, f]
        L, P, y = A["L"][i, f], A["P"][i, f], A["y"][i, f]
        if noise > 0:
            y = y + rng.normal(0, noise, y.shape)
        d = L - P
        Sdd = lam * Sdd + (om * d * d).sum(1); Sdr = lam * Sdr + (om * d * (y - P)).sum(1); N = lam * N + 1
        eL = lam * eL + (om * (y - L) ** 2).sum(1); eP = lam * eP + (om * (y - P) ** 2).sum(1)
    return G, Sf, Wt


def fixed_all(A, seq):
    """Outcome of every fixed grid weight on the same sequences: (11, R, T)."""
    return A["gap"][:, seq], A["safe"][:, seq]


def ci(x):
    return float(np.mean(x)), float(np.percentile(x, 2.5)), float(np.percentile(x, 97.5))


# ------------------------------------------------------------------ selection (training maps)
rng = np.random.default_rng(2027)
TR = load("train", "none")
sel_worlds = {f"q={q:.2f}": [(720, q, 0)] for q in (0, 1 / 3, 2 / 3, 1)}
sel_worlds["q 1->0"] = [(360, 1., 0), (360, 0., 0)]
sel_worlds["q 0->1"] = [(360, 0., 0), (360, 1., 0)]
sel_seqs = {k: sample(TR, v, rng) for k, v in sel_worlds.items()}
cands = [("blend", lam, n0, om) for lam in (1., .995, .98, .95, .9) for n0 in (2., 10., 30.) for om in ("both", "stage2")]
cands += [("switch", lam, 0., om) for lam in (1., .995, .98, .95, .9) for om in ("both", "stage2")]
sel = []
for mode, lam, n0, om in cands:
    rec = dict(mode=mode, lam=lam, n0=n0, omega=om)
    for k, s in sel_seqs.items():
        rec[k] = arbiter(TR, s, mode, lam, n0, .5, om)[0].mean()
    rec["mean"] = np.mean([rec[k] for k in sel_seqs])
    sel.append(rec)
sel = pd.DataFrame(sel)
for k, s in sel_seqs.items():                   # fixed references on the same training sequences
    g = TR["gap"][:, s].mean((1, 2))
    sel.loc[len(sel), ["mode", k]] = ["(physics w=0)", g[0]]
sel.to_csv(outdir / "selection.csv", index=False)
best = {m: sel[sel["mode"] == m].sort_values("mean").iloc[-1] for m in ("blend", "switch")}
print("selected on training maps:")
for m, b in best.items():
    print(f"  {m}: lam={b.lam} n0={b.n0} omega={b.omega} (mean gap {b['mean']:.2f})")
P_BLEND = dict(mode="blend", lam=best["blend"].lam, n0=best["blend"].n0, omega=best["blend"].omega)
P_SWITCH = dict(mode="switch", lam=best["switch"].lam, n0=0., omega=best["switch"].omega)

# ------------------------------------------------------------------ test worlds
conds = ["none", "early", "late", "strong", "weak", "ramp", "gust", "soft",
         "perc5", "perc10", "perc20", "shrink", "shrink10", "jitter10"]
TE = {c: load("test", c) for c in conds}
rows, traj = [], []


def evaluate(world, A, seq, cond, seg=None):
    """seg: (start, end) flight slice to score (default: whole sequence)."""
    a, b = (0, seq.shape[1]) if seg is None else seg
    out = {}
    for name, p in (("blend", P_BLEND), ("switch", P_SWITCH)):
        G, S, W = arbiter(A, seq, **p)
        out[name] = (G[:, a:b].mean(1), S[:, a:b].mean(1), W[:, a:b].mean(1))
    FG, FS = fixed_all(A, seq)
    fg, fs = FG[:, :, a:b].mean(2), FS[:, :, a:b].mean(2)          # (11, R)
    out["hybrid"] = (fg[10], fs[10], np.ones(R))
    out["physics"] = (fg[0], fs[0], np.zeros(R))
    out["fixed0.5"] = (fg[5], fs[5], np.full(R, .5))
    out["best_fixed"] = (fg.max(0), fs[fg.argmax(0), np.arange(R)], WGRID[fg.argmax(0)])   # hindsight oracle
    better = np.maximum(fg[10], fg[0])
    rec = dict(world=world, condition=cond)
    for k, (g, s, w) in out.items():
        rec[f"gap_{k}"] = g.mean(); rec[f"safe_{k}"] = s.mean(); rec[f"w_{k}"] = w.mean()
    for k in ("blend", "switch"):
        for ref, val in (("hybrid", fg[10]), ("physics", fg[0]), ("better", better), ("best_fixed", fg.max(0))):
            m, lo, hi = ci(out[k][0] - val)
            rec[f"{k}-{ref}"] = m; rec[f"{k}-{ref}_lo"] = lo; rec[f"{k}-{ref}_hi"] = hi
        for ref, val in (("hybrid", fs[10]), ("physics", fs[0])):
            m, lo, hi = ci(out[k][1] - val)
            rec[f"safe:{k}-{ref}"] = m; rec[f"safe:{k}-{ref}_lo"] = lo; rec[f"safe:{k}-{ref}_hi"] = hi
    rows.append(rec)
    return rec


for c in conds:
    A = TE[c]
    for q in (0, 1 / 3, 2 / 3, 1):
        seq = sample(A, [(720, q, 0)], rng)
        evaluate(f"q={q:.2f}", A, seq, c)
        if c == "none":
            evaluate(f"q={q:.2f}, first 100", A, seq, c, (0, 100))
    print("done", c)

# Non-stationary worlds (test maps).
A = TE["none"]
for name, segs in (("q 1->0", [(360, 1., 0), (360, 0., 0)]), ("q 0->1", [(360, 0., 0), (360, 1., 0)])):
    seq = sample(A, segs, rng)
    evaluate(name, A, seq, "none")
    evaluate(name + ", after switch", A, seq, "none", (360, 720))
    G, S, W = arbiter(A, seq, **P_BLEND)
    traj.append(pd.DataFrame({"world": name, "t": np.arange(720), "w_blend": W.mean(0)}))
for fam in ("strong", "early", "late"):
    C = concat(TE["none"], TE[fam])
    seq = sample(C, [(360, 2 / 3, 0), (360, 2 / 3, 1)], rng)
    evaluate(f"none->{fam}", C, seq, f"none->{fam}")
    evaluate(f"none->{fam}, after switch", C, seq, f"none->{fam}", (360, 720))
    for q, tag in ((0., "q=0"),):
        seq = sample(C, [(360, 2 / 3, 0), (360, q, 1)], rng)
        evaluate(f"none->{fam} {tag}", C, seq, f"none->{fam}")
        evaluate(f"none->{fam} {tag}, after switch", C, seq, f"none->{fam}", (360, 720))

# Robustness: noisy hindsight targets (in-distribution, all four mixes).
for sd in (3., 6.):
    for q in (0, 2 / 3, 1):
        seq = sample(A, [(720, q, 0)], rng)
        G, S, W = arbiter(A, seq, **P_BLEND, noise=sd, rng=rng)
        g = A["gap"][:, seq].mean(2)
        m, lo, hi = ci(G.mean(1) - np.maximum(g[10], g[0]))
        rows.append({"world": f"q={q:.2f}, target noise {sd:g} mm", "condition": "none",
                     "gap_blend": G.mean(), "gap_hybrid": g[10].mean(), "gap_physics": g[0].mean(),
                     "blend-better": m, "blend-better_lo": lo, "blend-better_hi": hi, "w_blend": W.mean()})

res = pd.DataFrame(rows)
res.to_csv(outdir / "worlds.csv", index=False)
pd.concat(traj).to_csv(outdir / "trajectory.csv", index=False)
pd.set_option("display.width", 260); pd.set_option("display.max_rows", 400)
f = lambda r, k: f"{r[k]:+.2f} [{r[k + '_lo']:+.2f},{r[k + '_hi']:+.2f}]" if pd.notna(r.get(k)) else ""
show = res.assign(**{f"{k}-{ref}": res.apply(lambda r, k=k, ref=ref: f(r, f"{k}-{ref}"), axis=1)
                     for k in ("blend", "switch") for ref in ("hybrid", "physics", "better")})
cols = ["world", "condition", "gap_hybrid", "gap_physics", "gap_blend", "gap_switch", "gap_best_fixed", "w_blend",
        "blend-hybrid", "blend-physics", "blend-better", "switch-better"]
print(show[cols].round(2).to_string(index=False))
