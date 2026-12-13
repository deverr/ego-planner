"""One observation per flight; paired inference resamples independent maps."""
from pathlib import Path
from functools import lru_cache
import json,sys
import numpy as np
import pandas as pd

R=Path('results')
KEY=['seed','arm','profile','event']
IDX=KEY+['method']
CONTROLS=['raw','kf10']
EVENTS=['quiet','steady','stop','flip','onset']
METHODS=['base','integral','current','source','locked']
SUITES={'both':['slow','burst'],'slow':['slow'],'burst':['burst']}

def save(d,path):
    d.to_csv(R/path,index=False,float_format='%.13g',
             compression=dict(method='gzip',compresslevel=4,mtime=0) if path.endswith('gz') else None)

def read(folder,variable=False,holdout=False):
    prefix='holdout_' if holdout else 'variable_' if variable else ''
    scope=range(4601,4721) if holdout else range(4401,4541)
    methods=['base','source','fast','fixed','lead'] if variable else METHODS
    if folder:
        def load(k):
            return pd.concat([pd.read_csv(Path(folder)/i/(k+'.csv')) for i in 'ab'],ignore_index=True)
        maps,s=load('maps'),load('samples')
    else:
        maps=pd.read_csv(R/(prefix+'maps.csv'))
        s=pd.read_csv(R/(prefix+'trials.csv.gz'))
    if 'change_ms' not in maps and not variable:maps['change_ms']=1350
    assert maps.seed.tolist()==list(scope if variable else range(4101,4341))
    assert maps.change_ms.between(1300,1650).all()
    assert maps.branches.gt(0).all(), 'Retain and account for any missing route sets before analysis'
    assert not s.isna().any().any() and not s.duplicated(IDX).any()
    assert s.action.between(0,6).all() and s.crosses.eq(1).all()
    assert s.prefix_gap.min()>0 and s.zmin.min()>0 and s.cross_ms.min()>1350
    assert s.gap.min()>=.001 and s.estimate.abs().max()<=.3500001
    for cols,seeds in ([(EVENTS,scope)] if variable else [(EVENTS,range(4101,4261)),(['quiet','steady','flip'],range(4261,4341))]):
        idx=pd.MultiIndex.from_product([seeds,CONTROLS,['slow','burst'],cols,methods],names=IDX)
        x=s[s.seed.isin(seeds)].set_index(IDX)
        assert len(x)==len(idx) and idx.difference(x.index).empty
    # Future force changes at 1.35 s must not affect the choice at 1.25 s.
    z=s.assign(active=s.event.isin(['steady','stop','flip']))
    pre='preferred action age mean_age ey evy estimate pre_mae fork_y prefix_gap'.split()
    assert z.groupby(['seed','arm','profile','method','active'])[pre].nunique().max().max()==1
    assert z.groupby(['seed','profile'])[['age','mean_age']].nunique().max().max()==1
    assert z.groupby(['seed','action']).gap.nunique().max()==1
    if not variable:
        tables={m:s[s.method==m].set_index(KEY).sort_index() for m in METHODS}
        assert tables['base'].action.equals(tables['locked'].action)
        assert tables['source'][[k for k in pre if k!='action']].equals(
               tables['locked'][[k for k in pre if k!='action']])
    assert s[s.method!='locked'].action.eq(s[s.method!='locked'].preferred).all()
    print('Maps, flights, lowest height, earliest crossing (ms)',len(maps),len(s),s.zmin.min(),s.cross_ms.min())
    if folder:
        save(maps,prefix+'maps.csv')
        save(s,prefix+'trials.csv.gz')
        tr=load('trace')
        # Keep all methods for selected examples, plus steady and reversal traces.
        tr=tr[tr.seed.isin([4121,4281,4401,4601])|((~tr.method.isin(['locked','integral']))&tr.event.isin(['flip','steady']))]
        save(tr,prefix+'trace.csv.gz')
    s=s.join(maps.set_index('seed')[['primary','sign']],on='seed')
    s['clearance']=s[['actual0','actual1']].min(axis=1)
    s['touch']=s.clearance<=0
    s['safe']=~s.touch&s.inside.eq(1)
    s['loss']=s.gap-s.clearance
    s['suite']='holdout' if holdout else 'variable' if variable else np.where(s.seed<=4260,'nominal','mismatch')
    return s

@lru_cache(maxsize=6)
def weights(n):
    return np.random.default_rng(743103).multinomial(n,np.ones(n)/n,size=10000)/n

def evaluate(s,variable=False,holdout=False):
    prefix="holdout_" if holdout else "variable_" if variable else ""
    rows,comparisons=[],[]
    for (suite,arm,event),u in s.groupby(['suite','arm','event']):
        for clock,profs in SUITES.items():
            info=dict(suite=suite,arm=arm,event=event,delay=clock)
            b=u[u.profile.isin(profs)]
            tbl={m:x.set_index(['seed','profile']).sort_index() for m,x in b.groupby('method')}
            for method,x in tbl.items():
                rows.append(dict(**info,method=method,maps=x.index.levels[0].size,n=len(x),
                    safe=x.safe.sum(),touch=x.touch.sum(),touch_pct=100*x.touch.mean(),
                    gap_mm=1000*x.gap.mean(),clearance_mm=1000*x.clearance.mean(),
                    p05_mm=1000*x.clearance.quantile(.05),rmse_mm=1000*x.rmse.mean(),
                    changed=(x.action!=tbl['base'].action).sum(),brake=x.action.ge(4).sum(),
                    cross_ms=x.cross_ms.mean(),pre_mae_N=x.pre_mae.mean(),post_mae_N=x.post_mae.mean()))
            pairs=[('source','base'),('source','current'),('source','integral'),
                                ('source','locked'),('locked','base')]
            if variable:pairs=[('lead',k) for k in ['source','fast','fixed','base']]+[('fast','base'),('fast','source'),('source','base')]
            for method,base in pairs:
                x,y=tbl[method],tbl[base]
                fields=['touch','clearance','cross_ms','post_mae']
                diff=(x[fields].astype(float)-y[fields].astype(float))*[100,1000,1,1]
                mat=diff.groupby(level='seed').mean().to_numpy()
                lo,hi=np.quantile(weights(len(mat))@mat,[.025,.975],axis=0)
                comparisons.append(dict(**info,method=method,baseline=base,maps=len(mat),
                    prevented=(~x.touch&y.touch).sum(),introduced=(x.touch&~y.touch).sum(),
                    **{k+suffix:v for k,i in zip(['touch_pp','clearance_mm','cross_ms','post_mae_N'],range(4))
                       for suffix,v in [('',mat[:,i].mean()),('_lo',lo[i]),('_hi',hi[i])]}))
    save(pd.DataFrame(rows),prefix+'summary.csv')
    save(pd.DataFrame(comparisons),prefix+'contrasts.csv')
    split=s.groupby(['suite','arm','event','method',s.primary.gt(0).rename('original')]).agg(
        n=('touch','size'),touch=('touch','sum'),safe=('safe','sum'),mean_clearance_m=('clearance','mean'))
    save(split.reset_index(),prefix+'by_route.csv')

if __name__=='__main__':
    holdout='--holdout' in sys.argv
    variable='--variable' in sys.argv
    if variable:sys.argv.remove('--variable')
    if holdout:sys.argv.remove("--holdout")
    evaluate(read(sys.argv[1] if len(sys.argv)>1 else None,variable or holdout,holdout),variable or holdout,holdout)
