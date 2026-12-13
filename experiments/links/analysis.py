"""Within-map contrasts. Queue profiles are balanced by design."""
import numpy as np
import pandas as pd
from data import R,Q,K,save,controls,planners

def resampling():
    rng=np.random.default_rng(4593901)
    # Odd/even seeds correspond to the balanced queue profile strata.
    w=np.empty((10000,180))
    for index in (0,1):
        w[:,index::2]=rng.multinomial(90,np.ones(90)/90,10000)/180
    return w
W=resampling()

def summarize(frame):
    m=frame.groupby(level='seed').mean()
    assert m.index.tolist()==list(range(6221,6401))
    a=m.to_numpy()
    lo,hi=np.quantile(W@a,[.025,.975],axis=0)
    return {k+s:v for j,k in enumerate(m.columns) for s,v in
           [('',a[:,j].mean()),('_lo',lo[j]),('_hi',hi[j])]}

def report():
    q=pd.read_csv(R/'choices.csv.gz').query('seed>6220').copy()
    assert not q.duplicated(['rule']+Q).any()
    q['hit_pp']=100*q.touch
    q['erosion']=q.reference-q.actual
    q['under10_pp']=100*(q.actual<=10)
    q['slow']=q.action>=4
    metrics=['hit_pp','actual','rmse','erosion','toward','tangent','time_shift','side_shift',
             'reference','cross_ms','under10_pp']
    summaries=[]
    tables={}
    for key,g in q.groupby(['rule','C','P']):
        name,c,p=key
        assert len(g)==1080
        summaries.append(dict(rule=name,C=c,P=p,n=len(g),hits=g.touch.sum(),
                    failed=g.failed.sum(),p05=g.actual.quantile(.05),slower=g.slow.sum(),
                    **g[metrics].mean().to_dict()))
        tables[key]=g.set_index(['seed','event'])[metrics].sort_index()
    save(pd.DataFrame(summaries),'summary.csv')
    rows=[]
    for name in q.rule.unique():
        base=tables[name,0,0]
        for c in controls:
            for p in planners:
                t=tables[name,c,p]
                if (c,p)!=(0,0):
                    rows.append(dict(rule=name,C=c,P=p,contrast='base',**summarize(t-base)))
                if c and p:
                    diff=t-tables[name,c,0]-tables[name,0,p]+base
                    rows.append(dict(rule=name,C=c,P=p,contrast='interaction',**summarize(diff)))
                if name=='both' and c==p and c:
                    diff=tables[name,c,0]-tables[name,0,p]
                    rows.append(dict(rule=name,C=c,P=p,contrast='control_minus_planner',**summarize(diff)))
                if name in ['both','tail']:
                    for ref in (['fixed','planner','oracle'] if name=='both' else ['both']):
                        rows.append(dict(rule=name,C=c,P=p,contrast='vs_'+ref,**summarize(t-tables[ref,c,p])))
    for a,b in [('both','planner'),('tail','both'),('both','fixed')]:
        v=q[q.rule==a].set_index(Q)[metrics].sort_index()-q[q.rule==b].set_index(Q)[metrics].sort_index()
        rows.append(dict(rule=a,C=-1,P=-1,contrast='vs_'+b,**summarize(v)))
    save(pd.DataFrame(rows),'contrasts.csv')
    # Fixed route is invariant to planner perturbations, including geometry diagnostics.
    for c in controls:
        for p in planners:
            assert tables['fixed',c,p].equals(tables['fixed',c,0])
    # Replaying the same policy decisions when only the planner queue changes
    # is an exact counterfactual. Count exactly which choices got better/worse.
    changes=[]
    for (rule,c),g in q.groupby(['rule','C']):
        base=g[g.P==0].set_index(['seed','event'])
        for p in planners[1:]:
            y=g[g.P==p].set_index(['seed','event']).loc[base.index]
            moved=y.action!=base.action
            assert np.allclose(y.actual[~moved],base.actual[~moved])
            changes.append(dict(rule=rule,C=c,P=p,switched=moved.sum(),n=len(y),
                  introduced=((y.touch==1)&(base.touch==0)).sum(),
                  prevented=((y.touch==0)&(base.touch==1)).sum(),
                  worse=((y.actual<base.actual-1e-7)&moved).sum(),
                  better=((y.actual>base.actual+1e-7)&moved).sum()))
    save(pd.DataFrame(changes),'reroutes.csv')

if __name__=='__main__':report()
