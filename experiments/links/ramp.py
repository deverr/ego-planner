"""Fresh-map validation of delay handling under a progressive latency ramp."""
from pathlib import Path
import sys
import numpy as np
import pandas as pd
from data import geometry,K,save,R,events,controls

def run(folder=None):
    def load(name):
        file='ramp_'+name+'.csv.gz'
        if folder:
            x=pd.concat([pd.read_csv(Path(folder)/k/(name+'.csv')) for k in 'ab'],ignore_index=True)
            save(x,file)
        return pd.read_csv(R/file)
    m,r,d=map(load,['maps','routes','samples'])
    assert m.seed.tolist()==list(range(6501,6621)) and m.branches.min()>0
    assert set(d.seed)==set(m.seed) and set(d.event)==set(events) and set(d.C)==set(controls)
    assert not d.duplicated(['variant']+K).any() and len(d)==8640
    assert np.isfinite(d.select_dtypes('number')).all().all()
    assert set(d.variant)=={'original','clip','coast','quadratic'}
    assert d.groupby('seed').action.nunique().max()==1
    assert d.prefix_gap.min()>0 and len(r)==m.branches.sum()*2
    fixed=r.groupby(['seed','action']).gap.min()
    expected=fixed[fixed>=fixed.groupby(level=0).transform('max')-1e-10].reset_index().groupby('seed').action.min()
    assert d.action.eq(d.seed.map(expected)).all()
    x=geometry(r,d)
    x['variant']=d.variant
    x['hit_pp']=100*x.touch
    x['loss']=x.reference-x.actual
    z=pd.read_csv(R/'delays.csv').query('seed>=6501')
    assert z.seed.tolist()==m.seed.tolist()
    stale=[]
    times=np.arange(800)*5
    for row in z.itertuples(index=False,name=None):
        for c in controls:
            release=np.array(row[4:])+(c*np.clip(np.arange(800)-120,0,100)+99)//100
            assert np.all(np.diff(release)>=0)
            idx=np.searchsorted(release,times,side='right')-1
            age=times-idx*5
            assert age[idx>=0].max()<=260
            stale.append([row[0],c,5*((age>120)&(idx>=0)).sum()])
    x=x.merge(pd.DataFrame(stale,columns=['seed','C','stale_ms']),on=['seed','C'])
    assert x[x.stale_ms==0].groupby(K).actual.nunique().max()==1
    rng=np.random.default_rng(65016620)
    w=np.empty((10000,120))
    for i in (0,1):
        w[:,i::2]=rng.multinomial(60,np.ones(60)/60,10000)/120
    rows=[]
    metrics=['hit_pp','actual','loss','rmse','cross_ms']
    for c,g in x.groupby('C'):
        for v,a in g.groupby('variant'):
            assert len(a)==720
            for baseline in ['original','coast','clip']:
                if v==baseline:continue
                b=g[g.variant==baseline]
                diff=a.groupby('seed')[metrics].mean()-b.groupby('seed')[metrics].mean()
                assert diff.index.tolist()==m.seed.tolist()
                lo,hi=np.quantile(w@diff.to_numpy(),[.025,.975],axis=0)
                effects={k+s:y for j,k in enumerate(metrics) for s,y in
                         [('_delta',diff[k].mean()),('_lo',lo[j]),('_hi',hi[j])]}
                rows.append(dict(C=c,variant=v,baseline=baseline,n=len(a),hits=a.touch.sum(),
                            failed=a.failed.sum(),base_hits=b.touch.sum(),p05=a.actual.quantile(.05),
                            **a[metrics].mean().to_dict(),**effects))
    save(pd.DataFrame(rows),'ramp_summary.csv')
    print('Ramp check:',len(x),'simulations,',len(m),'fresh maps')
if __name__=='__main__':run(sys.argv[1] if len(sys.argv)>1 else None)
