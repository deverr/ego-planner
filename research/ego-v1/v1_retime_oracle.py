"""V1: offline upper bound for "pass the gate at the error null" (temporal correction).

Data: 100 Hz actual (x,y) and reference (rx,ry) traces saved by
experiments/course/simulate.cpp for maps with seed % 30 == 1
(exploratory matched set 9001-9240 and confirmation set 10001-10486),
each at 0/50/100 ms extra feedback delay.

Counterfactual (first-order): retiming the reference near the gate by dt
delays the passage by dt while the tracking error process e(t), driven by
lateral wind that is a function of absolute time, is assumed unchanged:
    p'(t) = r(t - dt) + e(t),   e(t) = p(t) - r(t).
The passage then happens with lateral error e(t_gate + dt).
Clearance = min distance of the polyline p'(t) to each post centre
minus body radius (0.33 m) minus post radius, exactly as simulate.cpp.

Usage: python3 v1_retime_oracle.py <repo>/experiments/course/results <outdir>
"""
import sys, os, json
import numpy as np
import pandas as pd

BODY = 0.33
STEP = 10  # ms per trace sample
WIN = 60   # samples (+-0.6 s) around the gate used for clearance
SHIFTS = np.arange(-15, 16)  # samples -> -150..150 ms
RULES = ["minco", "smooth", "smooth_twice", "twice"]


def load(res):
    tr, ga, ep = [], [], []
    for sub, tag in [("", "explore"), ("confirm", "confirm")]:
        d = os.path.join(res, sub)
        t = pd.read_csv(os.path.join(d, "matched_trace.csv.gz"))
        t["set"] = tag
        tr.append(t)
        g = pd.read_csv(os.path.join(d, "matched_gates.csv.gz"))
        ga.append(g.drop(columns=["extra"]).drop_duplicates(["seed", "stage"]))
        e = pd.read_csv(os.path.join(d, "matched_episodes.csv.gz"))
        ep.append(e)
    return pd.concat(tr), pd.concat(ga).set_index(["seed", "stage"]), pd.concat(ep)


def seg_min_dist(P, c):
    """Min distance from polyline P (n,2) to point c."""
    a, b = P[:-1], P[1:]
    ab = b - a
    t = np.clip(((c - a) * ab).sum(1) / np.maximum((ab * ab).sum(1), 1e-12), 0, 1)
    q = a + t[:, None] * ab
    return np.sqrt(((q - c) ** 2).sum(1)).min()


def clearance(P, posts):
    return min(seg_min_dist(P, c) - BODY - r for c, r in posts)


def crossings(run, gates, seed, speed):
    x = run.x.values
    out = []
    for k in range(3):
        gx = (4 * k + 2) * speed
        idx = np.where((x[:-1] < gx) & (x[1:] >= gx))[0]
        if len(idx) == 0:
            out.append(None)
            continue
        i = int(idx[0])
        g = gates.loc[(seed, k)]
        posts = [(np.array([gx, g.y0]), g.r0), (np.array([gx, g.y1]), g.r1)]
        out.append((i, posts))
    return out


def counterfactual(p, r, i, posts, s, e=None):
    """Clearance if passage is delayed by s samples. e overrides the error."""
    if e is None:
        e = p - r
    lo, hi = i - WIN, i + WIN
    idx = np.arange(lo, hi)
    P = r[idx - s] + e[idx]
    return clearance(P, posts)


# ---------- causal predictor: AR model on lateral error ----------
def fit_ar(series_list, order):
    X, Y = [], []
    for s in series_list:
        for t in range(order, len(s)):
            X.append(s[t - order:t][::-1])
            Y.append(s[t])
    X, Y = np.array(X), np.array(Y)
    X1 = np.hstack([X, np.ones((len(X), 1))])
    w, *_ = np.linalg.lstsq(X1, Y, rcond=None)
    return w


def forecast(w, hist, steps):
    order = len(w) - 1
    buf = list(hist[-order:])
    out = []
    for _ in range(steps):
        v = float(np.dot(w[:-1], buf[::-1][:order]) + w[-1])
        out.append(v)
        buf.append(v)
    return np.array(out)


def main(res, outdir):
    os.makedirs(outdir, exist_ok=True)
    tr, gates, ep = load(res)
    rows, series = [], {}
    for (seed, rule, extra), run in tr.groupby(["seed", "rule", "extra"]):
        if rule not in RULES:
            continue
        run = run.sort_values("ms")
        p = run[["x", "y"]].values
        r = run[["rx", "ry"]].values
        speed = gates.loc[(seed, 0)].speed
        series[(seed, rule, extra)] = (p, r)
        for k, cr in enumerate(crossings(run, gates, seed, speed)):
            if cr is None:
                continue
            i, posts = cr
            if i - WIN - SHIFTS.max() < 0 or i + WIN + 1 > len(p):
                continue
            c = {int(s * STEP): counterfactual(p, r, i, posts, s) for s in SHIFTS}
            ey = (p - r)[:, 1]
            sideways = ey[i - 15:i + 16]
            rows.append(dict(seed=seed, rule=rule, extra=extra, gate=k, i=i,
                             width=gates.loc[(seed, k)].width, base=c[0],
                             swing=sideways.max() - sideways.min(),
                             **{f"c{d}": v for d, v in c.items()}))
    df = pd.DataFrame(rows)

    # sanity: trace-based clearance vs. recorded 1 kHz clearance
    epi = ep.set_index(["seed", "rule", "extra"])
    chk = []
    for row in df.itertuples():
        key = (row.seed, row.rule, row.extra)
        if key in epi.index:
            chk.append(row.base - epi.loc[key, f"gap{row.gate}"])
    chk = np.abs(np.array(chk))

    summary = []
    for D in (50, 100, 150):
        cols = [f"c{d}" for d in range(-D, D + 1, STEP)]
        df[f"best{D}"] = df[cols].max(1)
        df[f"arg{D}"] = df[cols].idxmax(1).str[1:].astype(int)
    for (rule, extra), g in df.groupby(["rule", "extra"]):
        rec = dict(rule=rule, extra=extra, crossings=len(g), maps=g.seed.nunique(),
                   base_mm=1e3 * g.base.mean(), base_contacts=int((g.base <= 0).sum()),
                   swing_mm=1e3 * g.swing.mean())
        for D in (50, 100, 150):
            rec[f"oracle{D}_gain_mm"] = 1e3 * (g[f"best{D}"] - g.base).mean()
            rec[f"oracle{D}_contacts"] = int((g[f"best{D}"] <= 0).sum())
        summary.append(rec)
    summary = pd.DataFrame(summary)

    # ---------- causal test (leave-one-map-out AR forecast) ----------
    causal = []
    ORDER = 30
    for rule in ("minco", "smooth_twice"):
        for extra in (0, 50, 100):
            keys = [k for k in series if k[1] == rule and k[2] == extra]
            ey_all = {k: (series[k][0] - series[k][1])[:, 1] for k in keys}
            sub = df[(df.rule == rule) & (df.extra == extra)]
            for lead_ms in (550, 300):
                for D in (50, 100, 150):
                    gains, cont_base, cont_pol = [], 0, 0
                    for seed in sub.seed.unique():
                        train = [v for k, v in ey_all.items() if k[0] != seed]
                        w = fit_ar(train, ORDER)
                        p, r = series[(seed, rule, extra)]
                        e = p - r
                        for _, row in sub[sub.seed == seed].iterrows():
                            i = int(row.i)
                            lag = (extra + 10) // STEP  # information age at decision
                            td = i - lead_ms // STEP - lag
                            gk = gates.loc[(seed, int(row.gate))]
                            gx = (4 * row.gate + 2) * gates.loc[(seed, 0)].speed
                            posts = [(np.array([gx, gk.y0]), gk.r0), (np.array([gx, gk.y1]), gk.r1)]
                            steps = (i + WIN + 16) - td
                            fy = forecast(w, e[:td, 1], steps)
                            ehat = e.copy()
                            ehat[td:td + steps, 1] = fy
                            ehat[td:td + steps, 0] = e[td - 1, 0]
                            best, arg = -1e9, 0
                            for d in range(-D, D + 1, STEP):
                                v = counterfactual(p, r, i, posts, d // STEP, ehat)
                                if v > best:
                                    best, arg = v, d
                            got = row[f"c{arg}"]
                            gains.append(got - row["base"])
                            cont_base += row["base"] <= 0
                            cont_pol += got <= 0
                    gains = np.array(gains)
                    causal.append(dict(rule=rule, extra=extra, lead_ms=lead_ms, D=D, n=len(gains),
                                       causal_gain_mm=1e3 * gains.mean(),
                                       frac_improved=(gains > 0).mean(),
                                       contacts_base=cont_base, contacts_policy=cont_pol))
    causal = pd.DataFrame(causal)

    # ---------- oscillation structure of lateral error ----------
    osc = []
    for rule in ("minco", "smooth_twice"):
        for extra in (0, 50, 100):
            acs = []
            for k, (p, r) in series.items():
                if k[1] != rule or k[2] != extra:
                    continue
                ey = (p - r)[:, 1]
                ey = ey - ey.mean()
                ac = np.correlate(ey, ey, "full")[len(ey) - 1:][:150]
                acs.append(ac / ac[0])
            ac = np.mean(acs, 0)
            mins = [j for j in range(1, 149) if ac[j] < ac[j - 1] and ac[j] <= ac[j + 1]]
            first_min = mins[0] * STEP if mins else None
            osc.append(dict(rule=rule, extra=extra, ac_first_min_ms=first_min,
                            ac_at_first_min=float(ac[mins[0]]) if mins else None,
                            ac_100ms=float(ac[10]), ac_300ms=float(ac[30])))
    osc = pd.DataFrame(osc)

    df.to_csv(os.path.join(outdir, "v1_crossings.csv"), index=False)
    summary.to_csv(os.path.join(outdir, "v1_oracle_summary.csv"), index=False)
    causal.to_csv(os.path.join(outdir, "v1_causal.csv"), index=False)
    osc.to_csv(os.path.join(outdir, "v1_oscillation.csv"), index=False)
    pd.set_option("display.width", 200)
    print("sanity |trace - recorded| clearance (mm): median %.3f  p95 %.3f  max %.3f  n=%d"
          % (1e3 * np.median(chk), 1e3 * np.percentile(chk, 95), 1e3 * chk.max(), len(chk)))
    print(summary.round(2).to_string(index=False))
    print(causal.round(2).to_string(index=False))
    print(osc.round(3).to_string(index=False))


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
