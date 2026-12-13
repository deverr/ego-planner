"""Exploratory robustness study with separate new calibration and test groups."""
import json
import numpy as np
import pandas as pd
from analyze import load,save,evaluate,ci,out
from margin import regress,calibrate,margin

families=['paired_fresh','paired_fresh_mixed','no_ka_fresh','no_ka_fresh_mixed']

def wilson(rate,n):
    z=1.95996398454
    a=1+z*z/n
    b=rate+z*z/(2*n)
    c=z*np.sqrt(rate*(1-rate)/n+z*z/(4*n*n))
    return 100*(b-c)/a,100*(b+c)/a

def fresh():
    records=pd.concat([load(f,501,700).assign(family=f) for f in families],ignore_index=True)
    nominal=load('paired',1,400).query('seed<=200')
    alt=load('no_ka',301,400)
    rows=[]; models={}; candidates=[]; contrasts=[]
    rng=np.random.default_rng(731)
    for arm,d in records.groupby('arm'):
        train=nominal[nominal.arm==arm]
        train2=alt[alt.arm==arm]
        cal=d[d.seed<=600]
        test=d[d.seed>600]
        assert len(test)==4800 and len(cal)==4800
        fitted={r:regress(r,train) for r in ('constant','speed_age','geometry','directed')}
        for r,name in [('geometry','envelope_geo'),('directed','envelope')]:
            fitted[name]=dict(rule=name,components=[fitted[r],regress(r,train2)])
        models[arm]={r:calibrate(m,cal) for r,m in fitted.items()}
        f=test[['seed','family','profile','side','arm','loss']].copy()
        for r,m in models[arm].items():
            f[r]=margin(m,test)
            metrics=evaluate(test,m,'fresh',arm)
            lo,hi=wilson(metrics['joint_cov_pct']/100.,100)
            metrics.update(ci_low_pct=lo,ci_high_pct=hi)
            # Compare with a symmetric two-sided gap, requiring both sides.
            gap=f.groupby(['seed','family','profile'])[[r,'loss']].max()
            metrics['gap_accept_pct']=100*np.maximum(0.,1.-gap[r]/.4).mean()
            metrics['gap_false_pct']=100*np.maximum(0.,np.minimum(.4,gap.loss)-gap[r]).mean()/.4
            rows.append(metrics)
        for b in ('constant','geometry','directed','envelope_geo'):
            diff=(f[b]-f.envelope).groupby(f.seed).mean()*100
            low,high=ci(diff,rng)
            contrasts.append(dict(arm=arm,baseline=b,saving_cm=diff.mean(),lo_cm=low,hi_cm=high))
        candidates.append(f)
    save(rows,'robust'); save(contrasts,'contrasts'); save(pd.concat(candidates),'robust_forecasts')
    (out/'robust_models.json').write_text(json.dumps(models,indent=2,allow_nan=False)+'\n')
if __name__=='__main__':
    fresh()
