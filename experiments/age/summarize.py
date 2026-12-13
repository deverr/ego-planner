"""Python 3, numpy, pandas. Ratios of macro means, resampling paired units."""
from pathlib import Path
import sys
import numpy as np
import pandas as pd

root = Path(sys.argv[1]) if len(sys.argv) > 1 else Path("results")
basic = "raw cv ca5 ca20 ca50 ca100 kf1 kf10 kf100 single multi".split()
profiles = ["zero", "fixed20", "fixed50", "fifo20", "fifo50"]
summary, contrasts, details = [], [], []
for name in ("replay","pilot","validation","residual","lowpass"):
    suffix = {"residual":"+res", "lowpass":"+lp"}.get(name, "")
    methods = basic + ([m+suffix for m in basic] if suffix else [])
    frame = pd.read_csv(root / (name + ".csv"))
    sim = name != "replay"
    key = "seed" if sim else "sequence"
    ids = [key,"profile"] + (["noisy"] if sim else [])
    assert set(frame.method)==set(methods) and set(frame.profile)==set(profiles)
    assert len(frame)==(240 if sim else 55)*len(methods)
    assert frame[key].nunique()==(24 if sim else 11)
    assert frame.groupby(ids).size().eq(len(methods)).all()
    assert not frame.duplicated(ids+["method"]).any()
    assert np.isfinite(frame.select_dtypes("number")).all().all()
    assert frame.groupby(ids).age_ms.nunique().eq(1).all()
    assert frame.groupby(ids).n.nunique().eq(1).all()
    zero = frame[frame.profile=="zero"]
    assert zero.age_ms.eq(0).all()
    if sim:
        assert sorted(frame.noisy.unique())==[0,1]
        assert zero[zero.method.isin(basic)].drift_rmse_m.eq(0).all()
        assert frame.n.eq(2400).all()
        offset = {"pilot":101,"validation":201,"residual":301,"lowpass":401}[name]
        assert set(frame.seed)==set(range(offset,offset+24))
        print(name,"failure flags",frame.failure.sum(),"/",len(frame))
    else:
        assert zero.vel_rmse_mps.eq(0).all() and zero.pos_rmse_m.eq(0).all()
    fields = ["vel_rmse_mps","pos_rmse_m"] + (["track_rmse_m","track_p95_m","drift_rmse_m","delta_force_rms_N"] if sim else ["vel_p95_mps","pos_p95_m"])
    groups = ["profile","method"]+(["noisy"] if sim else [])
    details.append(frame.groupby(groups)[["age_ms"]+fields].mean().reset_index().assign(dataset=name))
    delayed=frame[frame.profile!="zero"]
    per=delayed.groupby([key,"method"])[fields].mean()
    mean=per.groupby("method").mean().loc[methods]
    summary.append(mean.reset_index().assign(dataset=name))
    print(name,mean.round(6).to_string(),sep="\n")
    rng=np.random.default_rng(20261212)
    n=frame[key].nunique()
    idx=rng.integers(0,n,size=(20000,n))
    for metric in fields:
        mat=per[metric].unstack()
        new=mat["multi"+suffix].to_numpy()
        for baseline in methods[:-1]:
            old=mat[baseline].to_numpy()
            values=100*(1-new[idx].mean(axis=1)/old[idx].mean(axis=1))
            low,high=np.quantile(values,[.025,.975])
            contrasts.append(dict(dataset=name,candidate="multi"+suffix,metric=metric,baseline=baseline,n=n,
                wins=int((new<old).sum()),improvement_pct=100*(1-new.mean()/old.mean()),ci_low=low,ci_high=high))
for rows,filename in [(summary,"macro"),(details,"profiles"),([pd.DataFrame(contrasts)],"paired")]:
    pd.concat(rows).to_csv(root/(filename+".csv"),index=False,float_format="%.9g")

rows=[]
for file in ["align","linear"]:
    data=pd.read_csv(root/(file+".csv"))
    assert set(data.seed)==set(range(501,525)) and len(data)==1680
    assert set(data.profile)==set(profiles) and set(data.noisy)=={0,1}
    assert set(data.method)==set("raw kf10 kf10+lp kf10+shift multi multi+lp multi+shift".split())
    assert not data.duplicated(["seed","noisy","profile","method"]).any()
    assert data.groupby(["seed","noisy","profile"]).age_ms.nunique().eq(1).all()
    assert data.n.eq(2400).all() and np.isfinite(data.select_dtypes("number")).all().all()
    print(file,"failure flags",data.failure.sum(),"/",len(data))
    zero=data[data.profile=="zero"].pivot(index=["seed","noisy"],columns="method",values="track_rmse_m")
    assert np.allclose(zero["multi+lp"],zero["multi+shift"])
    data=data[data.profile!="zero"]
    for metric in ["track_rmse_m","delta_force_rms_N"]:
        mat=data.groupby(["seed","method"])[metric].mean().unstack()
        idx=np.random.default_rng(20261212).integers(0,len(mat),size=(20000,len(mat)))
        for candidate in ["multi+lp","kf10+lp"]:
            for ref in mat.columns:
                if ref==candidate: continue
                new,old=mat[candidate].to_numpy(),mat[ref].to_numpy()
                lo,hi=np.quantile(100*(1-new[idx].mean(axis=1)/old[idx].mean(axis=1)),[.025,.975])
                rows.append(dict(dataset=file,metric=metric,method=candidate,baseline=ref,
                    mean=new.mean(),ref_mean=old.mean(),wins=(new<old).sum(),n=len(old),
                    improvement_pct=100*(1-new.mean()/old.mean()),ci_low=lo,ci_high=hi))
pd.DataFrame(rows).to_csv(root/"alignment_check.csv",index=False,float_format="%.9g")

timing=pd.read_csv(root/"timing.csv")
assert set(timing.seed)==set(range(601,625)) and len(timing)==2016
assert set(timing.profile)==set(profiles+["switch"]) and set(timing.noisy)=={0,1}
assert set(timing.method)==set("raw kf10+lp kf10+nom kf10+mean multi+lp multi+nom multi+mean".split())
assert not timing.duplicated(["seed","noisy","profile","method"]).any()
assert timing.groupby(["seed","noisy","profile"]).age_ms.nunique().eq(1).all()
assert timing.n.eq(2400).all() and np.isfinite(timing.select_dtypes("number")).all().all()
print("timing failure flags",timing.failure.sum(),"/",len(timing))
rows=[]
for profile,subset in timing.groupby("profile"):
    for metric in ["track_rmse_m","delta_force_rms_N"]:
        mat=subset.groupby(["seed","method"])[metric].mean().unstack()
        idx=np.random.default_rng(20261212).integers(0,len(mat),size=(20000,len(mat)))
        for learner in ["multi","kf10"]:
            candidate=learner+"+lp"
            for ref in (learner+"+nom",learner+"+mean"):
                new,old=mat[candidate].to_numpy(),mat[ref].to_numpy()
                if profile=="zero": assert np.allclose(new,old)
                lo,hi=np.quantile(100*(1-new[idx].mean(axis=1)/old[idx].mean(axis=1)),[.025,.975])
                rows.append(dict(profile=profile,metric=metric,method=candidate,baseline=ref,
                    mean=new.mean(),ref_mean=old.mean(),wins=(new<old).sum(),n=len(old),
                    improvement_pct=100*(1-new.mean()/old.mean()),ci_low=lo,ci_high=hi))
pd.DataFrame(rows).to_csv(root/"timing_check.csv",index=False,float_format="%.9g")

# Post hoc comparisons for the lower-command-variation configuration.
data=pd.read_csv(root/"lowpass.csv")
rows=[]
for label,block in [("delayed",data[data.profile!="zero"]),("zero",data[data.profile=="zero"])]:
    for metric in ["track_rmse_m","delta_force_rms_N"]:
        mat=block.groupby(["seed","method"])[metric].mean().unstack()
        idx=np.random.default_rng(20261212).integers(0,len(mat),size=(20000,len(mat)))
        for ref in ("kf10","ca20+lp","multi+lp"):
            new,old=mat["kf10+lp"].to_numpy(),mat[ref].to_numpy()
            lo,hi=np.quantile(100*(1-new[idx].mean(axis=1)/old[idx].mean(axis=1)),[.025,.975])
            rows.append(dict(conditions=label,metric=metric,candidate="kf10+lp",baseline=ref,
                mean=new.mean(),ref_mean=old.mean(),wins=int((new<old).sum()),n=len(old),
                improvement_pct=100*(1-new.mean()/old.mean()),ci_low=lo,ci_high=hi))
pd.DataFrame(rows).to_csv(root/"kf_comparison.csv",index=False,float_format="%.9g")
