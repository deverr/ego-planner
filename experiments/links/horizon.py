"""Paired tests for the 120 ms forecast horizon on the same fixed references."""
from data import read,save,geometry,R,controls,A,K
from analysis import summarize
from pathlib import Path
import numpy as np
import pandas as pd
import sys

def evaluate(folder=None):
    m,r,d,o=read()
    variants=['original','clip','coast','quadratic']
    if folder:
        def load(name):
            return pd.concat([pd.read_csv(Path(folder)/k/(name+'.csv')) for k in 'ab'],ignore_index=True)
        for name,ref in [('maps',m),('routes',r)]:
            pd.testing.assert_frame_equal(load(name),ref[ref.seed>6220].reset_index(drop=True),
                                          atol=1e-11,rtol=1e-11)
        y=load('samples')
        save(y,'horizon.csv.gz')
    y=pd.read_csv(R/'horizon.csv.gz')
    assert not y.duplicated(['variant']+K).any() and len(y)==180*6*3*4
    assert not y.isna().any().any() and y.groupby('seed').action.nunique().max()==1
    assert np.isfinite(y.select_dtypes('number')).all().all()
    assert set(y.variant)==set(variants)
    ref=pd.read_csv(R/'choices.csv.gz').query("seed>6220 and rule=='fixed' and P==0")[A]
    expected=d.merge(ref,on=A,validate='1:1').set_index(A).sort_index()
    original=y[y.variant=='original'].drop(columns='variant').set_index(A).sort_index()
    pd.testing.assert_frame_equal(original,expected[original.columns],rtol=1e-11,atol=1e-11)
    queues=pd.read_csv(R/'delays.csv')
    exposure=[]
    times=np.arange(800)*5
    for row in queues[queues.seed.between(6221,6400)].itertuples(index=False,name=None):
        for c in controls:
            release=np.array(row[4:])+c*(times>=600)
            idx=np.searchsorted(release,times,side='right')-1
            ages=times-5*idx
            mask=(idx>=0)&(ages>120)
            exposure.append(dict(seed=row[0],C=c,profile=row[1],
                     stale_ms=5*mask.sum(),stale_gate_ms=5*mask[(times>=1200)&(times<2200)].sum(),
                     max_age=ages[idx>=0].max()))
    ages=pd.DataFrame(exposure)
    save(ages,'exposure.csv')
    z=geometry(r,y)
    z['variant']=y.variant
    z=z.merge(ages,on=['seed','C'])
    assert z[z.stale_ms==0].groupby(K).actual.nunique().max()==1
    z['hit_pp']=100*z.touch
    z['loss']=z.reference-z.actual
    scores=['hit_pp','actual','loss','rmse','cross_ms','toward','side_shift','time_shift','tangent']
    rows=[]
    for c,g in z.groupby('C'):
        def select(v):
            return g[g.variant==v].set_index(['seed','event']).sort_index()
        base=select('original')
        for v in variants:
            w=select(v)
            assert w.index.equals(base.index)
            delta=w[scores]-base[scores]
            assert len(w)==1080
            rows.append(dict(C=c,variant=v,n=len(w),hits=w.touch.sum(),failed=w.failed.sum(),
                             maps_exposed=(w.stale_ms>0).sum()//6,
                             stale_ms=w.stale_ms.mean(),gate_ms=w.stale_gate_ms.mean(),
                             introduced=((w.touch==1)&(base.touch==0)).sum(),
                             prevented=((w.touch==0)&(base.touch==1)).sum(),
                             p05=w.actual.quantile(.05),**w[scores].mean().to_dict(),
                             **summarize(delta.add_prefix('delta_'))))
    save(pd.DataFrame(rows),'horizon_summary.csv')
    save(z.groupby(['profile','C','variant']).agg(n=('touch','size'),touches=('touch','sum'),
                failed=('failed','sum'),rmse=('rmse','mean'),gap=('actual','mean'),
                time_ms=('cross_ms','mean')).reset_index(),'horizon_by_profile.csv')
    print('Verified fixed-route replay',len(original),'and matched sensitivity trajectories',len(y))
if __name__=='__main__':evaluate(sys.argv[1] if len(sys.argv)>1 else None)
