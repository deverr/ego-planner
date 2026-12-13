"""Queue, matching, geometry, and completeness checks for two independent consumers."""
from pathlib import Path
import sys
import numpy as np
import pandas as pd

R=Path('results')
K=['seed','event','C']
Q=K+['P']
A=K+['action']
controls=[0,50,100]
planners=[0,25,50,100,200]
events=['steady','flip','stop','quiet','onset','other']
def save(frame,name):
    frame.to_csv(R/name,index=False,float_format='%.13g',
                 compression=dict(method='gzip',compresslevel=5,mtime=0) if name.endswith('.gz') else None)

def read(folder=None):
    def load(k):
        if folder:
            return pd.concat([pd.read_csv(Path(folder)/i/(k+'.csv')) for i in ('a','b')],ignore_index=True)
        return pd.read_csv(R/(k+'.csv.gz'))
    m,r,d,o=map(load,['maps','routes','samples','inputs'])
    for x,key in [(m,['seed']),(r,['seed','action','side']),(d,A),(o,Q)]:
        assert not x.duplicated(key).any() and not x.isna().any().any()
        assert np.isfinite(x.select_dtypes('number')).all().all()
    assert m.seed.tolist()==list(range(6001,6401)) and m.branches.min()>=1
    assert (r.groupby(['seed','action']).size()==2).all() and set(r.side)=={0,1}
    assert np.array_equal(r.groupby('seed').size().to_numpy(),2*m.branches)
    assert r.gap.min()>=.001 and len(r)==2*m.branches.sum()
    assert len(o)==len(m)*90 and set(o.seed)==set(m.seed)
    assert set(o.P)==set(planners) and set(o.C)==set(d.C)==set(controls)
    assert set(o.event)==set(d.event)==set(events)
    assert len(d)==18*m.branches.sum() and set(d.seed)==set(m.seed)
    assert len(d.merge(r,on=['seed','action']))==len(d)*2
    assert d.groupby(['seed','action']).size().eq(18).all()
    assert d.groupby(K)[['prefix_gap','x1450','y1450']].nunique().max().max()==1
    assert d.prefix_gap.min()>0
    queues=pd.read_csv(R/'delays.csv')
    queues=queues[queues.seed<=6400]
    assert queues.seed.tolist()==m.seed.tolist()
    assert (d.profile==d.seed.map(queues.set_index('seed').profile)).all()
    # Independently reconstruct both consumers from the raw FIFO.
    rows=[]
    for row in queues.itertuples(index=False,name=None):
        base=np.array(row[4:])
        stamps=5*np.arange(800)
        times=stamps[:291]
        assert (base>=stamps).all() and (np.diff(base)>=0).all()
        for delay in planners:
            delivery=base+delay*(stamps>=600)
            idx=np.searchsorted(delivery,times,side='right')-1
            ages=(times-5*idx)[idx>=0]
            rows.append([row[0],delay,ages[-1],ages.mean(),ages[-40:].mean()])
    for key in ('C','P'):
        t=o.merge(pd.DataFrame(rows,columns=['seed',key,'age','mean','recent']),on=['seed',key])
        assert len(t)==len(o)
        for name in ('age','mean','recent'):
            assert np.allclose(t[key.lower()+name],t[name],atol=1e-8,rtol=0)
    # If the freshest delivered planner sample predates the switched state,
    # the six futures split into two groups with identical policy inputs.
    hidden=1450-o.page<=o.seed.map(m.set_index('seed').change_ms)
    h=o[hidden]
    z=h.groupby(['seed','P','C',h.event.isin(events[:3])])
    assert z.size().eq(3).all() and z[list(o.columns[4:])].nunique().max().max()==1
    # Reconstruct the measured clearance from the logged tracking error.
    for j in '01':
        radius=.33+d.seed.map(m.set_index('seed')['r'+j])
        rho=d['g_at_min'+j]+radius
        projected=d['normal'+j]
        norm2=d['sqerr'+j]
        assert (norm2+1e-11>=projected**2).all()
        dist=np.sqrt(rho*rho-2*rho*projected+norm2)-radius
        assert np.allclose(dist,d['actual'+j],rtol=0,atol=1e-10)
    if folder:
        for k,x in zip(['maps','routes','samples','inputs'],[m,r,d,o]):
            save(x,k+'.csv.gz')
    print(len(m),'maps',len(r)//2,'routes',len(d),'integrations',len(o),'decisions',
          'min altitude',d.zmin.min(),'failed crossings',((d.inside!=1)|(d.crosses!=1)).sum())
    return m,r,d,o

def geometry(r,d):
    """Exact bottleneck decomposition based on actual closest side/time, in mm."""
    z=d.copy()
    ref=r.pivot(index=['seed','action'],columns='side',values='gap')
    ref.columns=['ref0','ref1']
    z=z.join(ref,on=['seed','action'])
    def at(col):
        return np.where(z.actual0<=z.actual1,z[col+'0'],z[col+'1'])
    z['actual']=at('actual')*1000
    z['reference']=1000*z[['ref0','ref1']].min(axis=1)
    z['toward']=1000*at('normal')
    z['side_shift']=1000*at('ref')-z.reference
    z['time_shift']=1000*(at('g_at_min')-at('ref'))
    z['tangent']=z.actual-1000*at('g_at_min')+z.toward
    assert z[['side_shift','time_shift','tangent']].min().min()>-1e-6
    assert np.allclose(z.reference-z.actual,z.toward-z.side_shift-z.time_shift-z.tangent)
    z['touch']=(z.actual<=0).astype(int)
    z['failed']=((z.touch>0)|(z.inside!=1)|(z.crosses!=1)|(z.zmin<=0)).astype(int)
    z.rmse*=1000
    return z[A+['actual','touch','failed','rmse','reference','toward','side_shift','time_shift','tangent','cross_ms']]

if __name__=='__main__':
    maps,r,d,o=read(sys.argv[1] if len(sys.argv)>1 else None)
    geometry(r,d)
