"""Summarize deadband runs: mean min clearance under the training mix and q=0 / q=1 reweighting."""
import sys, glob, numpy as np, pandas as pd
from pathlib import Path
d = sys.argv[1]
rows = []
for f in sorted(glob.glob(f"{d}/*.csv")):
    t = pd.read_csv(f, usecols=["seed", "event", "d0", "d1", "dbot", "dtop", "crosses", "inside", "zmin", "az", "bz"])
    t["gap"] = 1000 * t[["d0", "d1", "dbot", "dtop"]].min(1)
    t["bars"] = 1000 * t[["dbot", "dtop"]].min(1); t["posts"] = 1000 * t[["d0", "d1"]].min(1)
    t["safe"] = 100. * ((t.crosses == 1) & (t.inside == 1) & (t.zmin > 0) & (t.gap > 0))
    still = t.event.isin(["steady", "quiet"])
    rec = dict(cfg=Path(f).stem, n=len(t))
    for q in (None, 0., 1 / 3, 2 / 3, 1.):
        w = np.ones(len(t)) if q is None else np.where(still, (1 - q) / 2, q / 4)
        tag = "mix" if q is None else f"q{q:.2f}"
        rec[f"gap_{tag}"] = np.average(t.gap, weights=w)
    rec["bars"] = t.bars.mean(); rec["posts"] = t.posts.mean(); rec["safe"] = t.safe.mean()
    rec["|az|"] = t.az.abs().mean(); rec["|bz|"] = t.bz.abs().mean()
    rows.append(rec)
r = pd.DataFrame(rows).sort_values("gap_mix", ascending=False)
pd.set_option("display.width", 200)
print(r.round(2).to_string(index=False))
