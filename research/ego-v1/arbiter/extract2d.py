"""Compact table of the 2-D blend weight grid (run from experiments/recenter in the VM).
For every run build/bl_<set>_<cond>_w<w>: per flight the outcome and, per stage, the
learned forecast L, the filtered-physics forecast P and the hindsight target y
(realised imbalance minus the linear effect of the corrections applied after that stage).
Diagonal runs bl_ (w1 = w2) and off-diagonal runs bl2_. Writes build/blend2d.csv.gz."""
import glob, re
from pathlib import Path
import numpy as np, pandas as pd
G1, G2 = 0.62212522673685089, 0.089774455510751749   # gain1, gain2 from build/recenter.inc
out = []
for d in sorted(glob.glob("build/bl_*_w*") + glob.glob("build/bl2_*_w*")):
    m = re.fullmatch(r"build/bl_(train|test)_(\w+?)_w([\d.]+)", d) or \
        re.fullmatch(r"build/bl2_(train|test)_(\w+?)_w([\d.]+)_([\d.]+)", d)
    if not m: continue
    w1 = float(m[3]); w2 = float(m[4]) if m.lastindex == 4 else w1
    s = pd.concat([pd.read_csv(f"{d}/{p}/samples.csv", usecols=range(25)) for p in "ab"])
    mo = pd.concat([pd.read_csv(f"{d}/{p}/model.csv") for p in "ab"])
    mo = mo[mo.rule == "blend"].pivot_table(index=["seed", "event"], columns="stage", values=["d0", "d1"])
    s = s.set_index(["seed", "event"])
    B = 500 * (s.g1 - s.g0)
    gap = 1000 * np.minimum(s.g0, s.g1)
    ok = (s.crosses == 1) & (s.inside == 1) & (s.cross_ms > 0) & (s.zmin > 0)   # passage, apart from clearance
    t = pd.DataFrame({"set": m[1], "cond": m[2], "w1": w1, "w2": w2, "gap": gap, "safe": 100. * (ok & (gap > 0)),
                      "ok": ok.astype(int), "B": B, "M": 500 * (s.g0 + s.g1), "a": s.a, "b": s.b,
                      "L1": mo[("d0", 0)], "P1": mo[("d1", 0)], "y1": B - G2 * s.b - G1 * s.a,
                      "L2": mo[("d0", 1)], "P2": mo[("d1", 1)], "y2": B - G2 * s.b})
    out.append(t.reset_index())
    print(d, len(t), int(t.isna().any(axis=1).sum()), "rows with missing values")
pd.concat(out).to_csv("build/blend2d.csv.gz", index=False)
