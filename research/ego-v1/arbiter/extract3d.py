"""Compact table of the 3-D blend weight grid (run from experiments/gate3d).
Components per flight: stage 1/2 x axis y/z, each with learned forecast L, filtered
physics forecast P and hindsight target y. Writes data/blend3d.csv.gz."""
import glob, re
import numpy as np, pandas as pd
G = {"1y": 0.62647830851943775, "1z": 0.59910843658642321, "2y": 0.089163987066749995, "2z": 0.30068617387993724}
out = []
for d in sorted(glob.glob("data/bl_*_w*") + glob.glob("data/bl2_*_w*")):
    m = re.fullmatch(r"data/bl_(train|test)_(\w+?)_w([\d.]+)", d) or \
        re.fullmatch(r"data/bl2_(train|test)_(\w+?)_w([\d.]+)_([\d.]+)", d)
    if not m: continue
    w1 = float(m[3]); w2 = float(m[4]) if m.lastindex == 4 else w1
    x = pd.concat(pd.read_csv(f, usecols=lambda c: re.fullmatch(r"s[12]_\d+", c) is None) for f in sorted(glob.glob(f"{d}/part*.csv")))
    x = x.set_index(["seed", "event"])
    gap = 1000 * x[["d0", "d1", "dbot", "dtop"]].min(1)
    ok = (x.crosses == 1) & (x.inside == 1) & (x.zmin > 0)   # passage, apart from clearance
    By, Bz = 500 * (x.d1 - x.d0), 500 * (x.dtop - x.dbot)
    t = pd.DataFrame({"set": m[1], "cond": m[2], "w1": w1, "w2": w2, "gap": gap, "safe": 100. * (ok & (gap > 0)),
                      "ok": ok.astype(int), "By": By, "Bz": Bz, "My": 500 * (x.d0 + x.d1), "Mz": 500 * (x.dbot + x.dtop),
                      "ay": x.ay, "az": x.az, "by": x.by, "bz": x.bz,
                      "L1y": x.l1y, "P1y": x.m1y, "y1y": By - G["2y"] * x.by - G["1y"] * x.ay,
                      "L1z": x.l1z, "P1z": x.m1z, "y1z": Bz - G["2z"] * x.bz - G["1z"] * x.az,
                      "L2y": x.l2y, "P2y": x.m2y, "y2y": By - G["2y"] * x.by,
                      "L2z": x.l2z, "P2z": x.m2z, "y2z": Bz - G["2z"] * x.bz})
    out.append(t.reset_index())
    print(d, len(t), int(t.isna().any(axis=1).sum()), "rows with missing values")
pd.concat(out).to_csv("data/blend3d.csv.gz", index=False)
