"""Independent replay from frozen JSON and compressed tables."""
from analyze import R, A, K, MODELS, SYN
from narrow import predict
import pandas as pd
import numpy as np
import json
models=json.loads((R/'models.json').read_text())
s=pd.read_csv(R/'samples.csv.gz')
pred=pd.read_csv(R/'predictions.csv.gz')
choices=pd.read_csv(R/'choices.csv.gz')
for arm in models:
    u=s[s.arm==arm].reset_index(drop=True)
    for rule in MODELS:
        par=models[arm][rule]
        x=predict(u,rule,par)
        cal=u.seed.between(1601,1750)
        scores=(u.gap-u.actual-x)[cal].groupby(u.seed).max()
        assert np.isclose(np.sort(scores)[par['rank']-1],par['q'],rtol=0,atol=1e-10)
        test=u.seed>1750
        y=pred[(pred.arm==arm)&(pred.rule==rule)]
        assert np.allclose(y.prediction,x[test],rtol=0,atol=1e-10)
        allowed=u[test & (u.gap>np.maximum(0,x+par['q']))].groupby(A).size()
        pick=allowed[allowed==2].reset_index().groupby(K).action.min()
        emitted=choices[(choices.arm==arm)&(choices.rule==rule)].dropna(subset=['action'])
        assert emitted.set_index(K).action.sort_index().astype(int).equals(pick)
for prefix in ['','narrow_','confirm_']:
    d=pd.read_csv(R/(prefix+'samples.csv.gz'))
    assert d.crosses.eq(1).all()
    times=np.arange(800)*5
    plans=pd.read_csv(R/(prefix+'delays.csv'))
    obs=d.drop_duplicates(K).set_index(K)
    for row in plans.itertuples(index=False,name=None):
        seed,p=row[:2]
        releases=np.array(row[4:])
        assert np.all(np.diff(releases)>=0) and np.all(releases>=times)
        if (seed,p) not in obs.index:continue
        now=times[:251]
        ix=np.searchsorted(releases,now,side='right')-1
        age=now[ix>=0]-times[ix[ix>=0]]
        old=obs.loc[seed,p]
        assert np.allclose([age[-1],age.mean(),age[-40:].mean(),np.mean(age[-40:]>120)],
                           [old.age,old['mean'],old.recent,old.frac],rtol=0,atol=1e-9)
    print(prefix or 'main',len(d)//2,'rollouts verified')
print('Frozen decisions, quantiles, FIFO ages and crossings verified.')
# Replay the confirmatory gate policy without seeing actual clearances.
d=pd.read_csv(R/'confirm_samples.csv.gz')
emitted=pd.read_csv(R/'confirm_choices.csv.gz')
for arm in models:
    u=d[d.arm==arm].copy()
    for rule,model in [('screen','full'),('screen_history','history'),('direction','full')]:
        u['est']=u.gap-predict(u,model,models[arm][model])
        by=u.groupby(A)
        ok=by.ny.min()*by.ny.max()<0
        score=by.est.min()
        if rule!='direction':ok&=score>0
        expected=score[ok].unstack('action').idxmax(axis=1).sort_index()
        chosen=emitted[(emitted.arm==arm)&(emitted.rule==rule)].dropna(subset=['action'])
        assert chosen.set_index(K).action.sort_index().astype(int).equals(expected)
print('Confirmatory decisions replayed without outcome inputs.')
