"""E1 (offline): does predicting the signed clearance imbalance B add value over
predicting / compensating lateral position error?

Part A  (target validity, three-gate 100 Hz traces of experiments/course):
    Is  dB = B_actual - B_reference  just the lateral position error?
    e_s : lateral offset actual-vs-reference in the gate plane (spatial)
    e_t : lateral tracking error at the time the reference crosses the gate
    Signed toward post 0, B = (D1 - D0) / 2 as in recenter/Methods.md.

Part B  (information, single-gate recenter data, 216 train / 720 test maps):
    Predict B at the first decision (1.45 s) from different feature sets,
    train on train maps (centred anchor rows), test on held-out maps
    ('center' rule rows = same anchor, no correction).
    Offline outcome, using the paper's own identity min(D0,D1) = M - |B|:
        implied clearance after an ideal-gain correction = M - |B - B_hat|.
    Sanity check: for the frozen model the implied value is compared with the
    actually flown 'once' rule on the same map/event.

Usage: python3 e1_offline.py <repo>/experiments <outdir>
"""
import sys, os, json
import numpy as np
import pandas as pd

BODY = 0.33
rng = np.random.default_rng(7)


# ------------------------------------------------------------------ Part A
def seg_min(P, c):
    a, b = P[:-1], P[1:]
    ab = b - a
    t = np.clip(((c - a) * ab).sum(1) / np.maximum((ab * ab).sum(1), 1e-12), 0, 1)
    return np.sqrt(((a + t[:, None] * ab - c) ** 2).sum(1)).min()


def y_at_x(P, gx):
    x = P[:, 0]
    i = np.where((x[:-1] < gx) & (x[1:] >= gx))[0]
    if len(i) == 0:
        return None, None
    i = int(i[0])
    f = (gx - x[i]) / (x[i + 1] - x[i])
    return P[i, 1] + f * (P[i + 1, 1] - P[i, 1]), i + f


def part_a(exp):
    rows = []
    res = os.path.join(exp, "course", "results")
    for sub in ("", "confirm"):
        d = os.path.join(res, sub)
        tr = pd.read_csv(os.path.join(d, "matched_trace.csv.gz"))
        gates = pd.read_csv(os.path.join(d, "matched_gates.csv.gz")).drop_duplicates(["seed", "stage"]).set_index(["seed", "stage"])
        for (seed, rule, extra), run in tr.groupby(["seed", "rule", "extra"]):
            run = run.sort_values("ms")
            p = run[["x", "y"]].values
            r = run[["rx", "ry"]].values
            speed = gates.loc[(seed, 0)].speed
            for k in range(3):
                g = gates.loc[(seed, k)]
                gx = (4 * k + 2) * speed
                ya, ia = y_at_x(p, gx)
                yr, ir = y_at_x(r, gx)
                if ya is None or yr is None:
                    continue
                lo, hi = int(ia) - 60, int(ia) + 60
                if lo < 0 or hi > len(p):
                    continue
                posts = [(np.array([gx, g.y0]), g.r0), (np.array([gx, g.y1]), g.r1)]
                D = [seg_min(p[lo:hi], c) - BODY - rr for c, rr in posts]
                R = [seg_min(r[lo:hi], c) - BODY - rr for c, rr in posts]
                s0 = np.sign(g.y0 - g.y1)  # + toward post 0
                j = int(round(ir))
                e_t = s0 * (p[j, 1] - r[j, 1])
                rows.append(dict(seed=seed, rule=rule, extra=extra, gate=k,
                                 B=1e3 * (D[1] - D[0]) / 2, Bref=1e3 * (R[1] - R[0]) / 2,
                                 M=1e3 * (D[0] + D[1]) / 2, Dmin=1e3 * min(D),
                                 e_s=1e3 * s0 * (ya - yr), e_t=1e3 * e_t))
    a = pd.DataFrame(rows)
    a["dB"] = a.B - a.Bref
    out = []
    for rule, g in [("all", a)] + list(a.groupby("rule")):
        rec = dict(rule=rule, n=len(g), sd_dB=g.dB.std())
        for e in ("e_s", "e_t"):
            res_ = g.dB - g[e]
            rec[f"corr_{e}"] = np.corrcoef(g.dB, g[e])[0, 1]
            rec[f"rms_dB_minus_{e}"] = np.sqrt((res_ ** 2).mean())
            rec[f"mean_abs_{e}"] = res_.abs().mean()
            rec[f"p95_abs_{e}"] = res_.abs().quantile(.95)
        out.append(rec)
    return a, pd.DataFrame(out)


# ------------------------------------------------------------------ Part B
def canonical(x):
    return np.where(np.abs(x) < 1e-9, 0., x).astype(np.float32).astype(float)


def frozen_predict(model, X):
    X = canonical(X)
    y = np.full(len(X), model["offset"])
    for nodes in model["trees"]:
        for n, x in enumerate(X):
            i = 0
            while not nodes[i][4]:
                f, th, l, r = nodes[i][0], nodes[i][1], nodes[i][2], nodes[i][3]
                i = l if x[f] <= th else r
            y[n] += nodes[i][5]
    w = np.array(model["w"])
    age = (X[:, :3] - 100.) * .01
    design = np.column_stack([X] + [X[:, 8:] * age[:, [a]] for a in range(3)])
    z = model["intercept"] + design @ w
    return .7 * z + .3 * y


def ridge(Xtr, ytr, Xte, lam=35.):
    mu, sd = Xtr.mean(0), Xtr.std(0)
    sd[sd < 1e-7] = 1.
    U = (Xtr - mu) / sd
    w = np.linalg.solve(U.T @ U + lam * np.eye(U.shape[1]), U.T @ (ytr - ytr.mean()))
    return ytr.mean() + ((Xte - mu) / sd) @ w


def with_age_cross(X, cols):
    age = (X[:, :3] - 100.) * .01
    Z = X[:, cols]
    return np.column_stack([Z] + [Z * age[:, [a]] for a in range(3)] + [X[:, :3]])


def full_design(X):
    """Same design as recenter/fit.py expanded(): x plus x[8:] times each age."""
    age = (X[:, :3] - 100.) * .01
    return np.column_stack([X] + [X[:, 8:] * age[:, [a]] for a in range(3)])


# feature index map (recenter/simulate.cpp sense()):
AGES = [0, 1, 2]
GEOM = list(range(3, 23))          # width, plane, ref derivatives (anchor geometry)
TRACK = list(range(23, 39))        # position/velocity tracking residuals, 4 lags
DIST = list(range(39, 46))         # control-correction history + disturbance estimates
LAST = [24, 26]                    # latest lateral position / velocity residual


def part_b(exp):
    R = os.path.join(exp, "recenter", "results")
    tr = pd.read_csv(os.path.join(R, "train_samples.csv.gz"))
    te = pd.read_csv(os.path.join(R, "test_samples.csv.gz"))
    models = json.load(open(os.path.join(R, "models.json")))
    X1 = [f"s1_{i}" for i in range(46)]
    base = tr[(tr.action < 2) & (tr.a.abs() < 1e-7)]
    ytr = ((base.g1 - base.g0) * 500.).values
    Xtr = canonical(base[X1].values)
    c = te[te.rule == "center"].reset_index(drop=True)
    Xte = canonical(c[X1].values)
    B = ((c.g1 - c.g0) * 500.).values
    M = ((c.g1 + c.g0) * 500.).values

    preds = {
        "G  centre only (B_hat=0)": np.zeros(len(c)),
        "P0 latest lateral error (2 feats)": ridge(Xtr[:, LAST], ytr, Xte[:, LAST]),
        "P1 tracking + disturbance history": ridge(Xtr[:, TRACK + DIST], ytr, Xte[:, TRACK + DIST]),
        "P2 = P1 + message age": ridge(with_age_cross(Xtr, TRACK + DIST), ytr, with_age_cross(Xte, TRACK + DIST)),
        "F- full features, no age (ridge)": ridge(Xtr[:, GEOM + TRACK + DIST], ytr, Xte[:, GEOM + TRACK + DIST]),
        "F  full features + age (ridge)": ridge(full_design(Xtr), ytr, full_design(Xte)),
        "F* frozen repo model (ridge .7 + trees .3)": frozen_predict(models["first"], c[X1].values),
    }
    ref = "P1 tracking + disturbance history"
    seeds = c.seed.values
    useeds = np.unique(seeds)
    idx = {s: np.where(seeds == s)[0] for s in useeds}
    boot = [np.concatenate([idx[s] for s in rng.choice(useeds, len(useeds))]) for _ in range(2000)]

    def ci(v):
        b = [v[i].mean() for i in boot]
        return v.mean(), *np.percentile(b, [2.5, 97.5])

    rows = []
    imp = {k: M - np.abs(B - v) for k, v in preds.items()}
    for k, v in preds.items():
        err = B - v
        rec = dict(model=k, rmse_mm=np.sqrt((err ** 2).mean()), r2=1 - (err ** 2).mean() / B.var(),
                   implied_min_mm=imp[k].mean(), implied_contacts=int((imp[k] <= 0).sum()))
        d, lo, hi = ci(imp[k] - imp[ref])
        rec.update(vs_P1_mm=d, vs_P1_lo=lo, vs_P1_hi=hi)
        rows.append(rec)
    summary = pd.DataFrame(rows)
    summary.loc[len(summary)] = dict(model="no correction (actual centre flight)", rmse_mm=np.sqrt((B ** 2).mean()),
                                     r2=0., implied_min_mm=np.minimum(c.g0, c.g1).mean() * 1e3,
                                     implied_contacts=int((np.minimum(c.g0, c.g1) <= 0).sum()))

    # sanity: implied vs. actually flown 'once' with the frozen model
    once = te[te.rule == "once"].set_index(["seed", "event"])
    key = list(zip(c.seed, c.event))
    flown = np.array([1e3 * min(once.loc[k, "g0"], once.loc[k, "g1"]) for k in key])
    sanity = dict(implied_frozen_mean=imp["F* frozen repo model (ridge .7 + trees .3)"].mean(),
                  flown_once_mean=flown.mean(),
                  corr=np.corrcoef(imp["F* frozen repo model (ridge .7 + trees .3)"], flown)[0, 1],
                  flown_once_contacts=int((flown <= 0).sum()))

    # breakdown by event and by extra delay C
    br = []
    for col in ("event", "C"):
        for val, g in c.groupby(col):
            i = g.index.values
            rec = {"by": col, "value": val, "n": len(i), "sd_B": B[i].std()}
            for k in ("G  centre only (B_hat=0)", "P0 latest lateral error (2 feats)", ref,
                      "P2 = P1 + message age", "F  full features + age (ridge)",
                      "F* frozen repo model (ridge .7 + trees .3)"):
                rec[k.split()[0] + "_rmse"] = np.sqrt(((B[i] - preds[k][i]) ** 2).mean())
            br.append(rec)
    return summary, pd.DataFrame(br), sanity


def main(exp, outdir):
    os.makedirs(outdir, exist_ok=True)
    pd.set_option("display.width", 220)
    a, astat = part_a(exp)
    a.to_csv(os.path.join(outdir, "e1_partA_crossings.csv"), index=False)
    astat.to_csv(os.path.join(outdir, "e1_partA_summary.csv"), index=False)
    print("PART A  dB vs lateral position error (mm)")
    print(astat.round(3).to_string(index=False))
    s, br, sanity = part_b(exp)
    s.to_csv(os.path.join(outdir, "e1_partB_summary.csv"), index=False)
    br.to_csv(os.path.join(outdir, "e1_partB_breakdown.csv"), index=False)
    print("\nPART B  predicting B at 1.45 s on 720 held-out maps x 6 events")
    print(s.round(3).to_string(index=False))
    print("\nsanity:", {k: round(v, 3) for k, v in sanity.items()})
    print(br.round(2).to_string(index=False))


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
