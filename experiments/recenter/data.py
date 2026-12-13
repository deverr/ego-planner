from pathlib import Path
import numpy as np
import pandas as pd

R=Path('results')
X=lambda k:[f's{k}_{i}' for i in range(46)]
K=['seed','event']
rules=['fixed','tree','fasttree','center','once','twice']
events=['steady','flip','stop','quiet','onset','other']

def save(x,name):
    x.to_csv(R/name,index=False,float_format='%.13g',
             compression=dict(method='gzip',compresslevel=5,mtime=0) if name.endswith('.gz') else None)

def read(train=False,folder=None):
    tag='train' if train else 'test'
    def get(name):
        if folder:
            return pd.concat([pd.read_csv(Path(folder)/i/(name+'.csv')) for i in 'ab'],ignore_index=True)
        return pd.read_csv(R/f'{tag}_{name}.csv.gz')
    m,r,d=map(get,['maps','routes','samples'])
    expected=list(range(7001,7217) if train else range(7217,7937))
    assert m.seed.tolist()==expected and sorted(d.seed.unique())==expected
    for t,k in [(m,['seed']),(r,['seed','action','side']),(d,K+['action' if train else 'rule'])]:
        assert not t.duplicated(k).any() and not t.isna().any().any()
        assert np.isfinite(t.select_dtypes('number')).all().all()
    assert r.groupby(['seed','action']).size().eq(2).all()
    assert np.array_equal(m.branches,r.groupby('seed').action.nunique())
    assert set(d.event)==set(events) and d.C.eq(50*((d.seed-7001)%3)).all()
    assert d.groupby(K)[X(1)+['x1450','y1450','prefix']].nunique().max().max()==1
    assert d[['ref0','ref1']].min().min()>=.001-1e-9 and d.prefix.min()>0
    if train:
        assert (d.groupby(['seed','event']).size()==np.repeat(m.branches.values+2,6)).all()
        assert set(d.rule)=={'train'}
        assert d[(d.a.abs()<1e-7)&((d.action<2)|(d.action>=7))].groupby(K)[X(2)].nunique().max().max()==1
        assert len(d[d.action<7].merge(r,on=['seed','action']))==len(r)*6
    else:
        assert set(d.rule)==set(rules) and len(d)==len(m)*36
        a=d[d.rule.isin(['once','twice'])]
        assert a.groupby(K)[['a','bias1']+X(2)].nunique().max().max()==1
        assert d[d.rule!='twice'].b.eq(0).all()
    # Reconstruct the last source seen by both consumers using the raw FIFO.
    delays=pd.read_csv(R/'delays.csv')
    samples=d.groupby('seed').first()
    for row in delays[delays.seed.isin(expected)].itertuples(index=False,name=None):
        seed=row[0]
        shift=50*((seed-7001)%3)
        ticks=np.arange(800)*5
        offset=(shift*np.clip(np.arange(800)-120,0,100)+99)//100 if 7456<seed<=7576 else shift*(ticks>=600)
        release=np.array(row[4:])+offset
        assert np.all(np.diff(release)>=0) and np.all(release>=ticks)
        assert samples.at[seed,'profile']==row[1]
        for k,time in [(1,1450),(2,1700)]:
            ts=ticks[ticks<=time]
            ages=ts-5*(np.searchsorted(release,ts,side='right')-1)
            assert np.allclose(samples.loc[seed,X(k)[:3]].to_numpy(float),
                                 [ages[-1],ages[-40:].mean(),ages[-120:].mean()])
    for k,time in [(1,1450),(2,1700)]:
        hidden=d[time-d[X(k)[0]]<=d.seed.map(m.set_index('seed').change_ms)]
        names=X(k)+([] if train else ['a','id']+(['b'] if k==2 else []))
        if len(hidden):
            h=hidden.groupby(['seed','rule','action',hidden.event.isin(events[:3])])
            assert h.size().eq(3).all() and h[names].nunique().max().max()==1
    if folder:
        for name,frame in zip(['maps','routes','samples'],[m,r,d]):
            save(frame,f'{tag}_{name}.csv.gz')
    print(tag,len(m),'maps',len(r)//2,'routes',len(d),'flights',sum(m.primary==0),'fallback')
    return m,r,d
