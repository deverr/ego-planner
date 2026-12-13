"""Whole-course outcomes with paired, stratified map-level resampling."""
from pathlib import Path
import sys
import numpy as np
import pandas as pd
R=Path('results')
METHODS=['ego','gcopter','gc_center','minco','fixed','tree','once','twice']
def save(x,name):
    x.to_csv(R/name,index=False,float_format='%.13g',compression=dict(method='gzip',mtime=0,compresslevel=5) if name.endswith('.gz') else None)

def load(folder):
    def take(name):
        if folder:
            x=pd.concat([pd.read_csv(Path(folder)/i/(name+'.csv')) for i in 'ab'],ignore_index=True)
            save(x,name+'.csv.gz')
        return pd.read_csv(R/(name+'.csv.gz'))
    g,d,e,t=map(take,['gates','decisions','episodes','trace'])
    for table,ids in [(g,['seed','stage']),(e,['seed','rule']),(d,['seed','rule','stage']),(t,['seed','rule','ms'])]:
        assert not table.duplicated(ids).any() and not table.isna().any().any()
        assert np.isfinite(table.select_dtypes('number')).all().all()
    assert sorted(e.seed.unique())==list(range(8101,8461)) and set(e.rule)==set(METHODS)
    assert len(e)==360*8 and len(g)==1080 and g.width.min()>.0249
    assert np.allclose(g.width,(g.y0-g.y1).abs()-g.r0-g.r1-.66)
    assert np.array_equal(d.groupby(['seed','rule']).duration.sum(),e.set_index(['seed','rule']).sort_index().ms)
    assert np.array_equal(d.groupby(['seed','rule']).ok.sum(),e.set_index(['seed','rule']).sort_index().done)
    assert ((d.start+d.duration)==d.groupby(['seed','rule']).duration.cumsum()).all()
    assert (e.done.eq(3)==e.status.eq('complete')).all()
    assert (e.extra==(((e.seed-8101)//3)%3)*50).all()
    # Rebuild both observation cutoffs from the 5 ms source and delivery clocks.
    bank={}
    with open(R/'schedule.csv') as f:
        for z in f:
            vec=z.strip().split(',')
            arr=np.asarray(vec[3:],dtype=int)
            assert len(arr)==4400 and np.all(np.diff(arr)>=0) and np.all(arr>=np.arange(4400)*5)
            bank[int(vec[0])]=arr
    adjustable=d[(d.ok==1)&d.rule.isin(['fixed','tree','once','twice'])]
    for row in adjustable.itertuples():
        for offset,age in [(1450,row.age1),(1700,row.age2)]:
            time=row.start+offset
            assert time-5*(np.searchsorted(bank[row.seed],time,side='right')-1)==age
    assert adjustable.groupby(['seed','stage'])[['age1','age2']].nunique().max().max()==1
    paired=d[d.rule.isin(['once','twice'])].pivot(index=['seed','stage'],columns='rule',values='a')
    first=paired.xs(0,level='stage')
    assert first.once.equals(first.twice)
    return g,d,e,t

def outcomes(e):
    x=e.copy()
    x['split']=np.where(e.seed<=8340,'main','shift')
    x['complete']=e.done==3
    x['through']=x.complete & (e.when0>0)&(e.when1>e.when0)&(e.when2>e.when1)
    for j in range(3):x['through']&=(e['inside'+str(j)]==1)&(e['crosses'+str(j)]==1)
    x['contact']=x[['gap0','gap1','gap2']].min(axis=1)<=0
    x['late']=x.complete&(x.ms>13000)
    x['miss']=x.complete&~x.through
    x['off_goal']=x.complete&(x.error>.5)
    x['safe']=x.through&~x.contact&~x.late&~x.off_goal&(x.minz>0)
    x['dynamic']=(x.violation==0)&(x['join']<1e-6)
    x['strict']=x.safe&x.dynamic
    x['gap_mm']=1000*x[['gap0','gap1','gap2']].min(axis=1).where(x.complete)
    x['ref_mm']=1000*x[['ref0','ref1','ref2']].min(axis=1).where(x.complete)
    x['seconds']=(x.ms*.001).where(x.complete)
    x['safe_12']=x.safe&(x.ms<=12000)
    return x

def weights(u):
    rng=np.random.default_rng(291883+len(u))
    w=np.zeros((10000,len(u)))
    for _,idx in u.groupby(['profile','extra']).indices.items():
        k=len(idx)
        w[:,idx]=rng.multinomial(k,np.ones(k)/k,10000)
    return w/len(u)

def main(folder=None):
    g,d,e,t=load(folder)
    x=outcomes(e)
    save(x,'missions.csv.gz')
    tables=[];effects=[];timing=[];legs=[]
    for split,part in x.groupby('split'):
        for by,group,sub in [('all','all',part)]+[(k,i,v) for k in ['extra','profile'] for i,v in part.groupby(k)]:
            for name,y in sub.groupby('rule'):
                tables.append(dict(split=split,by=by,group=group,rule=name,n=len(y),
                   plan_fail=(~y.complete).sum(),hits=y.contact.sum(),miss=y.miss.sum(),late=y.late.sum(),
                   goal_miss=y.off_goal.sum(),success=y.safe.sum(),success_pct=100*y.safe.mean(),
                   strict=y.strict.sum(),violating=(~y.dynamic&y.complete).sum(),
                   safe_12=y.safe_12.sum(),gap_mm=y.gap_mm.mean(),p05_mm=y.gap_mm.quantile(.05),
                   reference_mm=y.ref_mm.mean(),seconds=y.seconds.mean(),maxjoin=y['join'].max(),
                   vmax=y.maxv.max(),amax=y.maxa.max()))
        z={k:a.set_index('seed').sort_index() for k,a in part.groupby('rule')}
        m=z['twice']
        for rule,b in z.items():
            if rule=='twice':continue
            assert m.index.equals(b.index)
            row=dict(split=split,baseline=rule,n=len(b),gained=(m.safe&~b.safe).sum(),lost=(b.safe&~m.safe).sum())
            for subset,mask,cols in [('all',m.complete|~m.complete,['safe','strict','contact']),
                            ('paired',m.complete&b.complete,['safe','contact','gap_mm','seconds'])]:
                row[subset+'_n']=mask.sum()
                if mask.sum()==0:continue
                w=weights(m[mask])
                vals=np.column_stack([(m.loc[mask,col].astype(float)-b.loc[mask,col].astype(float)).to_numpy()*
                                    (1 if col in ['gap_mm','seconds'] else 100) for col in cols])
                lo,hi=np.quantile(w@vals,[.025,.975],axis=0)
                for j,key in enumerate(cols):
                    for tag,value in [('',vals[:,j].mean()),('_lo',lo[j]),('_hi',hi[j])]:
                        row[subset+'_'+key+tag]=value
            effects.append(row)
        for rule,y in z.items():
            sub=d[(d.rule==rule)&d.seed.isin(y.index)]
            timing.append(dict(split=split,rule=rule,attempts=len(sub),fallback=sub.fallback.sum(),
                median_ms=sub.solve_ms.median(),p99_ms=sub.solve_ms.quantile(.99),max_ms=sub.solve_ms.max(),
                update_p99_ms=sub[['us1','us2']].max(axis=1).quantile(.99)*.001,
                update_max_ms=sub[['us1','us2']].max(axis=1).max()*.001,
                over50=(sub[['us1','us2']].max(axis=1)>50000).sum()))
            for k in range(3):
                done=y[y.complete]
                v=1000*done['gap'+str(k)]
                legs.append(dict(split=split,rule=rule,gate=k+1,n=len(done),hits=(v<=0).sum(),
                   gap_mm=v.mean(),arrival=done['when'+str(k)].mean()))
    for table,file in [(tables,'summary'),(effects,'effects'),(timing,'timing'),(legs,'legs')]:
        save(pd.DataFrame(table),file+'.csv')
    print('validated',len(e),'missions',len(d),'replanning attempts',len(t),'trace samples')
if __name__=='__main__':main(sys.argv[1] if len(sys.argv)>1 else None)
