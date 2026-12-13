"""Post-hoc repeated splits. Overlapping subsets are not independent tests."""
import json
import numpy as np
import pandas as pd
from analyze import save,out,load
from fresh import families
from margin import estimate
models=json.loads((out/'robust_models.json').read_text())
d=pd.concat([load(f,501,700).assign(family=f) for f in families],ignore_index=True)
rng=np.random.default_rng(38192)
perm=np.array([rng.permutation(200) for _ in range(1000)])
cal=perm[:,:100]; test=perm[:,100:]
rows=[]
for arm,group in d.groupby('arm'):
    g=group.sort_values(['seed','family','profile','side'])
    for name,m in models[arm].items():
        pred=estimate(m,g).reshape(200,48)
        loss=g.loss.to_numpy().reshape(200,48)
        residual=(loss-pred).max(axis=1)
        # margin = max(0, prediction + q), so negative losses are always
        # covered at test time. Calibration uses the original signed score.
        needed=np.where(loss>1e-12,loss-pred,-np.inf).max(axis=1)
        sorted_scores=np.sort(residual[cal],axis=1)
        for target in (.95,.99):
            rank=int(np.ceil(101*target))
            q=sorted_scores[:,rank-1]
            cover=100*(needed[test]<=q[:,None]+1e-12).mean(axis=1)
            size=100*np.maximum(0,pred[test]+q[:,None,None]).mean(axis=(1,2))
            # Original fixed split. Additional target is exploratory only.
            offset=np.sort(residual[:100])[rank-1]
            rows.append(dict(arm=arm,rule=name,target=target,rank=rank,
                original_cov_pct=100*(needed[100:]<=offset+1e-12).mean(),
                original_mean_cm=100*np.maximum(0,pred[100:]+offset).mean(),
                split_p05_cov_pct=np.quantile(cover,.05),split_median_cov_pct=np.median(cover),
                split_p95_cov_pct=np.quantile(cover,.95),split_mean_cm=size.mean(),
                split_p05_cm=np.quantile(size,.05),split_p95_cm=np.quantile(size,.95)))
r=pd.read_csv(out/'robust.csv').set_index(['arm','rule'])
for row in rows:
    if row['target']==.95:
        index=(row['arm'],row['rule'])
        assert np.isclose(row['original_cov_pct'],r.loc[index,'joint_cov_pct'])
        assert np.isclose(row['original_mean_cm'],r.loc[index,'mean_cm'])
save(rows,'sensitivity')
