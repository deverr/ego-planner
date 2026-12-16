"""Combined vertical probes (data/probe/a<az>_b<bz>.csv, rule probe on training maps): how the bars' mean
clearance Mz and imbalance Bz respond to the two vertical moves, and a fit of dM = -|r1 c1 + r2 c2|
(c = gain x move, the B change) against the additive model -(r1|c1| + r2|c2|)."""
import glob, re, numpy as np, pandas as pd
rows = []
for f in glob.glob("data/probe/*.csv"):
    a, b = map(int, re.findall(r"a(-?\d+)_b(-?\d+)", f)[0])
    t = pd.read_csv(f, usecols=["seed", "event", "az", "bz", "dbot", "dtop"]); t["A"] = a; t["Bp"] = b; rows.append(t)
t = pd.concat(rows); t["Mz"] = 500 * (t.dtop + t.dbot); t["Bz"] = 500 * (t.dtop - t.dbot)
base = t[(t.A == 0) & (t.Bp == 0)].set_index(["seed", "event"])[["Mz", "Bz"]]
t = t.join(base, on=["seed", "event"], rsuffix="0"); t["dM"] = t.Mz - t.Mz0; t["dB"] = t.Bz - t.Bz0
g1, g2 = 0.59910843658642321, 0.30068617387993724
t["c1"] = g1 * t.az; t["c2"] = g2 * t.bz
s = t.groupby(["A", "Bp"])[["az", "bz", "c1", "c2", "dB", "dM"]].mean()
s["model"] = -(0.34 * s.c1 + 0.88 * s.c2).abs(); s["additive"] = -(0.34 * s.c1.abs() + 0.88 * s.c2.abs())
print(s.round(2).to_string())
def fit(f):
    best = min(((((t.dM + f(r0, r1)) ** 2).mean(), r0, r1) for r0 in np.arange(.1, .6, .02) for r1 in np.arange(.3, 1.2, .02)))
    return np.sqrt(best[0]), best[1], best[2]
print("cancelling  -|r1 c1 + r2 c2|: rmse %.2f r1 %.2f r2 %.2f" % fit(lambda a, b: (a * t.c1 + b * t.c2).abs()))
print("additive -(r1|c1| + r2|c2|):  rmse %.2f r1 %.2f r2 %.2f" % fit(lambda a, b: a * t.c1.abs() + b * t.c2.abs()))
print("sd of dM %.2f, flights %d" % (t.dM.std(), len(t)))
