"""Assemble a paired action table and audit every source-time cutoff."""
from pathlib import Path
import sys
import numpy as np
import pandas as pd

R=Path('results')
T=[1250,1350,1400,1450,1500]
E=['steady','flip','quiet','onset']
PROFILES=['slow','burst']
K=['seed','profile','event']
AK=K+['action']
SPLITS={'train':range(5001,5181),'test':range(5181,5381),'shift':range(5381,5481)}
OBS='age mean recent frac ex ey evx evy mx my mvx mvy fast slow ctrl lag50 lag100 lag200'.split()
def save(d,name):
    d.to_csv(R/name,index=False,float_format='%.13g',
             compression=dict(method='gzip',compresslevel=5,mtime=0) if name.endswith('gz') else None)
def read(folder=None,extra=False,dense=False):
    prefix='dense_' if dense else ('third_' if extra else '')
    events=E+['stop','other'] if extra else E
    ids=range(5601,5761) if extra else range(5001,5481)
    per=2*len(events)
    if folder:
        def merge(k):
            return pd.concat([pd.read_csv(Path(folder)/x/(k+'.csv')) for x in 'ab'],ignore_index=True)
        m,r,d=map(merge,['maps','routes','samples'])
        cols=[k+str(t) for t in T for k in OBS]
        assert d.groupby(K)[cols+['fork_x','fork_y','prefix_gap']].nunique().max().max()==1
        o=d[K+cols].drop_duplicates(K).copy()
        d=d.drop(columns=cols)
    else:
        m,r,o,d=[pd.read_csv(R/(prefix+f)) for f in ('maps.csv','routes.csv.gz','observations.csv.gz','flights.csv.gz')]
    for z,keys in [(m,['seed']),(r,['seed','action','side']),(o,K),(d,AK)]:
        assert not z.isna().any().any() and not z.duplicated(keys).any()
    assert m.seed.tolist()==list(ids)
    assert m.branches.min()>0
    assert len(r)==2*m.branches.sum() and len(o)==len(m)*per and len(d)==per*len(r)//2
    assert r.groupby(['seed','action']).size().eq(2).all()
    assert set(r.side)=={0,1} and r.gap.min()>=.001
    assert d.prefix_gap.min()>0 and d.cross_ms.min()>1500 and d.zmin.min()>0
    assert d.crosses.eq(1).all() and d.inside.eq(1).all()
    assert set(d.event)==set(events) and set(d.profile)==set(PROFILES)
    assert d.groupby(['seed','action']).size().eq(per).all()
    assert len(d.merge(r,on=['seed','action']))==len(d)*2
    assert np.array_equal(m.branches,d.groupby('seed').action.nunique())
    queues=pd.read_csv(R/'delays.csv')
    queues=queues[queues.seed.isin(ids)]
    assert len(queues)==len(m)*2 and not queues.duplicated(['seed','profile']).any()
    stats=[]
    for z in queues.itertuples(index=False,name=None):
        times=np.arange(800)*5
        release=np.array(z[4:])
        assert np.all(release>=times) and np.all(np.diff(release)>=0)
        ix=np.searchsorted(release,times,side='right')-1
        smoke=dict(seed=z[0],profile=z[1])
        for t in T:
            use=(times<=t)&(ix>=0)
            age=times[use]-ix[use]*5
            for k,v in zip(OBS[:4],[age[-1],age.mean(),age[-40:].mean(),(age[-40:]>120).mean()]):
                smoke[k+str(t)]=v
        stats.append(smoke)
    clocks=o.merge(pd.DataFrame(stats),on=['seed','profile'],suffixes=('','_expected'))
    assert len(clocks)==len(o)
    for t in T:
        for k in OBS[:4]:
            key=k+str(t)
            assert np.allclose(clocks[key],clocks[key+'_expected'],rtol=0,atol=1e-8)
        # Hidden changes imply bit-identical policy inputs, including command history.
        z=o.join(m.set_index('seed').change_ms,on='seed')
        z=z[(t-z['age'+str(t)])<=z.change_ms]
        if len(z):
            g=z.groupby(['seed','profile',z.event.isin(['steady','flip','stop'])])
            assert g.size().eq(len(events)//2).all()
            assert g[[k+str(t) for k in OBS]].nunique().max().max()==1
    if folder:
        for z,n in zip((m,r,o,d),('maps.csv','routes.csv.gz','observations.csv.gz','flights.csv.gz')):
            save(z,prefix+n)
    print('verified maps, branches, flights, min clearance:',len(m),len(r)//2,len(d),d[['actual0','actual1']].min().min())
    return m,r,o,d
if __name__=='__main__':read(sys.argv[1] if len(sys.argv)>1 else None)
