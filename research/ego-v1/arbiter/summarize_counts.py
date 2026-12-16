"""Counts and key rows of an exact arbiter test summary (R = 30).
Usage: python3 summarize_counts.py <test_summary.csv> [<test_runs.csv> <test_runs_R10.csv>]"""
import sys
import pandas as pd

o = pd.read_csv(sys.argv[1])
pd.set_option("display.width", 250)
print("sequences per world:", o.n.unique())
st = o[(o.part == "all") & o.world.str.contains(r"q=\d") & ~o.world.str.contains("->")]
for k in ("v2-better", "v2-hybrid", "v2-physics", "v2-best_fixed", "v2-v1", "safe:v2-better"):
    b = (st[k + "_lo"] > 0).sum(); m = (st[k + "_hi"] < 0).sum()
    bs = (st[k + "_slo"] > 0).sum(); ms = (st[k + "_shi"] < 0).sum()
    print(f"{k:16s} bootstrap +{b}/{len(st) - b - m}/-{m}  spread +{bs}/{len(st) - bs - ms}/-{ms}  "
          f"mean {st[k].mean():+.2f} min {st[k].min():+.2f}")
print(st.nsmallest(6, "v2-better")[["world", "gap_hybrid", "gap_physics", "gap_v2", "v2-better", "v2-better_lo",
                                     "v2-better_hi", "w1_v2", "w2_v2"]].round(2).to_string())
f = lambda r, k: "%+.2f [%+.2f,%+.2f]" % (r[k], r[k + "_lo"], r[k + "_hi"])
for w in ("strong q=0.00", "early q=1.00", "none q=0.00", "none q=1.00"):
    r = o[(o.world == w) & (o.part == "all")].iloc[0]
    print(w, "hybrid %.2f physics %.2f v2 %.2f" % (r.gap_hybrid, r.gap_physics, r.gap_v2), "v2-better", f(r, "v2-better"))
ns = o[o.world.str.contains("->")]
print(ns[["world", "part", "v2-better", "v2-better_lo", "v2-better_hi", "v2-physics", "v2-hybrid"]].round(2).to_string())
st = st.copy(); st["q"] = st.world.str[-4:]
print(st.groupby("q")[["gap_hybrid", "gap_physics", "gap_v2", "safe_hybrid", "safe_physics", "safe_v2"]].mean().round(2))
if len(sys.argv) > 3:
    a = pd.read_csv(sys.argv[2]); b = pd.read_csv(sys.argv[3])
    m = a.merge(b, on=["world", "rep", "config", "part"], suffixes=("", "_o"))
    print("reproduction of the R = 10 runs:", len(m), "of", len(b), "rows, max |gap diff|", (m.gap_arb - m.gap_arb_o).abs().max())
