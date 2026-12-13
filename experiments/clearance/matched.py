from analyze import out,ci,save,load
import pandas as pd
import numpy as np

x=load('paired',1,400)
y=pd.read_csv(out/'matched.csv')
assert set(y.profile)=={'fixed60'} and len(y)==1600
assert np.allclose(y.age_ms,60+5*400/801)
y['loss']=y.plan-y.actual
keys=['arm','seed','side']
j=x[x.profile=='fifo50'].merge(y,on=keys,validate='one_to_one',suffixes=('_fifo','_fixed'))
assert len(j)==1600 and np.allclose(j.plan_fifo,j.plan_fixed)
rng=np.random.default_rng(5184)
result=[]
for arm,group in j.groupby('arm'):
    g=group.groupby('seed').max(numeric_only=True)
    delta=100*(g.loss_fifo-g.loss_fixed)
    a,b=ci(delta,rng)
    result.append(dict(arm=arm,n=len(g),age_fifo=g.age_ms_fifo.mean(),age_fixed=g.age_ms_fixed.mean(),
                       p95_age_fifo=g.p95_ms_fifo.mean(),p95_age_fixed=g.p95_ms_fixed.mean(),
                       mean_diff_cm=delta.mean(),low_cm=a,high_cm=b,p95_abs_diff_cm=np.quantile(abs(delta),.95),
                       fail10_fifo_pct=100*(g.loss_fifo>=.1).mean(),fail10_fixed_pct=100*(g.loss_fixed>=.1).mean()))
save(result,'jitter')
